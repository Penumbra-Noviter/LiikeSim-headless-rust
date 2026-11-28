//! 信号相位构型层：路网 → 交叉口（相位表 + 相位环 + 累计时刻表 + 灯映射）。
//!
//! 纯数据变换，**不依赖仿真内核**：给定一份已解析的 [`Network`]，一次性建出
//! 「节点 → 交叉口」，并回答「这个连接器当前是红/黄/绿」。
//!
//! 语义来源（原版 Java，反编译 + 主会话复核）：
//! `IntersectionDto:100-172` 的构型期（节点集合、相位环、`phaseTime`、`phaseConnLight`），
//! `IntesectionControl:34-56` 的时钟（本模块只存状态，推进在 `sim` 侧接线）。
//!
//! 三处**有意偏离**原版，均写入 [`IntersectionTable::warnings`] 而不 panic：
//! 相位环断裂、`state` 短于灯位号、`offset != 0`（不做对齐，仅存字段）。

// T-202 只建层、不接线：本模块的公开面在 T-203（`Simulator` 持表 + 时钟推进）
// 与 T-209/T-210（门控）之前没有任何生产消费者。写构建期死代码告警会把
// 「warning 数不得超过基线 19」这条门禁撑破，而压掉整模块的告警又会掩盖
// 后续真正的死代码 —— 故只对本模块临时放开，**T-203 接线后这行必须删除**。
#![allow(dead_code)]

use std::collections::{BTreeMap, BTreeSet};

use crate::network::{ConnKind, Connector, Network, SignalPhase};

/// 灯色。**没有 `Unknown` 变体**：查不到映射即 [`None`]（= 无信控 ⇒ 门控惰性），
/// 绝不把「不知道」当成红灯处理（否则默认路网会被误门控，破 G1）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Light {
    /// 红
    Red,
    /// 黄
    Yellow,
    /// 绿
    Green,
}

/// 单个相位（对应一条 `<signalTiming>`）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Phase {
    /// 相位号（= XML `phaseNo`，也是 `phases` 的键）
    pub no: i32,
    /// 相位名（XML `phaseName`）
    pub name: String,
    /// 逐字符灯色串（XML `phaseState`，字符位 = `link_index - 1`）
    pub state: String,
    /// 下一个相位号（XML `nxtPhaseState`）
    pub next: i32,
    /// 相位时长（秒）
    pub duration: i32,
}

/// 一个交叉口的信号构型与当前时钟状态。
#[derive(Debug, Clone, Default)]
pub struct Intersection {
    /// 节点号（= XML `<node num>`）
    pub id: i32,
    /// 相位表，键 = [`Phase::no`]
    pub phases: BTreeMap<i32, Phase>,
    /// 相位起点累计末时刻（秒），键 = [`Phase::no`]
    pub phase_time: BTreeMap<i32, i32>,
    /// 相位环：当前相位 → 下一相位
    pub now_to_next: BTreeMap<i32, i32>,
    /// 每个相位下「灯位号(1 基) → 灯」
    pub phase_light: BTreeMap<i32, BTreeMap<i32, Light>>,
    /// 当前相位下的「灯位号 → 灯」
    pub now_light: BTreeMap<i32, Light>,
    /// 环总时长（秒）
    pub cycle_time: i32,
    /// 当前相位号（0 = 无相位）
    pub now_phase: i32,
    /// 当前相位已过秒数
    pub now_cycle_time: i32,
    /// 相位偏移（秒，XML `offset`）；本实现只存不用于对齐
    pub offset: i32,
}

impl Intersection {
    /// 当前相位对象；空相位节点返回 [`None`]。
    pub fn current_phase(&self) -> Option<&Phase> {
        self.phases.get(&self.now_phase)
    }
}

/// 全部交叉口的信号表 + 建表期警告。
#[derive(Debug, Clone, Default)]
pub struct IntersectionTable {
    map: BTreeMap<i32, Intersection>,
    warnings: Vec<String>,
}

impl IntersectionTable {
    /// 按路网建表：节点集合 = 全部 `num > 0` 的 `<node>`（与原版 `Init` 一致，**与 `tl` 无关**）。
    ///
    /// 配置非法时该节点降级为「空相位」（`phases` 空 ⇒ 无灯 ⇒ 门控惰性）并记警告，
    /// 不 panic：`Simulator::new` 的签名不可失败，加载期报错会把整个服务拖挂。
    pub fn build(net: &Network) -> Self {
        let mut map = BTreeMap::new();
        let mut warnings = Vec::new();
        for &id in net.nodes.keys() {
            map.insert(id, Intersection { id, ..Default::default() });
        }
        for (node_id, inter) in map.iter_mut() {
            let phases_of_node: Vec<&SignalPhase> =
                net.signal_phases.iter().filter(|p| p.node_id == *node_id).collect();
            if phases_of_node.is_empty() {
                continue;
            }
            build_one(inter, &phases_of_node, net, &mut warnings);
        }
        Self { map, warnings }
    }

    /// 取某个节点的交叉口。
    pub fn intersection(&self, node_id: i32) -> Option<&Intersection> {
        self.map.get(&node_id)
    }

    /// 全部交叉口（键 = 节点号，有序）。
    pub fn intersections(&self) -> &BTreeMap<i32, Intersection> {
        &self.map
    }

    /// 建表期警告（降级原因）。
    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

    /// 查某个连接器**此刻**的灯色。
    ///
    /// 只有 [`ConnKind::Connection`] 参与信号判定（`RoadRdConnector` 走 `RdConnection`，
    /// 原版 `VehicleDto:302` / `:419` 对这类连接器一律跳过）。
    /// 节点不在表内、相位为空、灯位号 `<= 0`、该灯位没有映射 ⇒ 一律 [`None`]
    /// ——「查不到」与「绿灯」是两件事，`None` 表示**不门控**，绝不按红灯处理。
    pub fn light_of(&self, conn: &Connector) -> Option<Light> {
        if conn.kind != ConnKind::Connection || conn.link_index <= 0 {
            return None;
        }
        let inter = self.map.get(&conn.node_id)?;
        inter.now_light.get(&conn.link_index).copied()
    }
}

/// 单个字符 → 灯色。未知字符返回 [`None`]（该灯位视为无映射，不猜颜色）。
fn light_of_char(ch: char) -> Option<Light> {
    match ch {
        'R' => Some(Light::Red),
        'Y' => Some(Light::Yellow),
        'G' => Some(Light::Green),
        _ => None,
    }
}

/// 建一个节点的交叉口构型。配置非法时清空该交叉口并记警告，**不 panic、不死循环**。
fn build_one(
    inter: &mut Intersection,
    phases: &[&SignalPhase],
    net: &Network,
    warnings: &mut Vec<String>,
) {
    let node_id = inter.id;

    // phases 表：键 = XML `phaseNo`（R4：键必须等于 Phase.no，不按下标）
    let mut table: BTreeMap<i32, Phase> = BTreeMap::new();
    let mut offset: Option<i32> = None;
    for p in phases {
        if table.contains_key(&p.phase_no) {
            warnings.push(format!("路口 {node_id} 的相位 {0} 重复定义，已忽略后者", p.phase_no));
            continue;
        }
        // 同一节点的 offset 取首条；不一致时只是警告（本批不做对齐，字段仅存）
        match offset {
            None => offset = Some(p.offset),
            Some(o) if o != p.offset => warnings.push(format!(
                "路口 {node_id} 的相位 offset 不一致（{o} vs {}），取首条",
                p.offset
            )),
            Some(_) => {}
        }
        table.insert(
            p.phase_no,
            Phase {
                no: p.phase_no,
                name: p.phase_name.clone(),
                state: p.phase_state.clone(),
                next: p.next_phase,
                duration: p.duration,
            },
        );
    }
    let offset = offset.unwrap_or(0);
    if offset != 0 {
        // 本批明确不做 offset 对齐（共识 §2）；只警告，时钟仍从 min(phases) 起
        warnings.push(format!("路口 {node_id} 的 offset = {offset}，本实现不做相位对齐（按 0 处理）"));
    }

    // 走环：从 min(phases) 起沿 next 走回起点，边算累计秒边记相位环
    let Some(&first) = table.keys().next() else {
        return;
    };
    let mut order: Vec<i32> = Vec::with_capacity(table.len());
    let mut cur = first;
    loop {
        if order.contains(&cur) {
            // 回到起点 = 闭环；回到半路的其它相位 = 环有分支，按孤环处理
            if cur != first {
                warnings.push(format!("路口 {node_id} 的相位配置错误：相位环在 {cur} 处提前闭合"));
                return degrade(inter);
            }
            break;
        }
        let Some(phase) = table.get(&cur) else {
            // next 指向不存在的相位：原版加载期直接报错，我们降级
            warnings.push(format!(
                "路口 {node_id} 的相位配置错误，相位 {} 的下一个相位编号不存在",
                order.last().copied().unwrap_or(cur)
            ));
            return degrade(inter);
        };
        order.push(cur);
        cur = phase.next;
    }
    if order.len() != table.len() {
        // 只走回了一部分相位（其余相位不在环上）
        warnings.push(format!(
            "路口 {node_id} 的相位配置错误：相位环只覆盖 {} / {} 个相位",
            order.len(),
            table.len()
        ));
        return degrade(inter);
    }

    // phaseTime / nowToNext：累计末时刻
    let mut phase_time: BTreeMap<i32, i32> = BTreeMap::new();
    let mut now_to_next: BTreeMap<i32, i32> = BTreeMap::new();
    let mut acc = 0i32;
    for &no in &order {
        let phase = &table[&no];
        acc = acc.saturating_add(phase.duration.max(0));
        phase_time.insert(no, acc);
        now_to_next.insert(no, phase.next);
    }
    let cycle_time = acc;

    // phaseConnLight：state 逐字符按 1 基 linkIndex 对齐。
    // 只为本节点上游（kind == Connection）且灯位号为正的连接器建映射。
    let link_indices: BTreeSet<i32> = net.connectors.iter()
        .filter(|c| c.node_id == node_id && c.kind == ConnKind::Connection && c.link_index > 0)
        .map(|c| c.link_index)
        .collect();

    let mut phase_light: BTreeMap<i32, BTreeMap<i32, Light>> = BTreeMap::new();
    let mut short: BTreeMap<usize, usize> = BTreeMap::new(); // state 长度 → 越界灯位数
    let mut unknown: BTreeSet<char> = BTreeSet::new(); // 无法识别的灯色字符
    for (&no, phase) in &table {
        let chars: Vec<char> = phase.state.chars().collect();
        let mut lights = BTreeMap::new();
        for &link_index in &link_indices {
            let pos = (link_index - 1) as usize;
            match chars.get(pos) {
                None => { *short.entry(chars.len()).or_insert(0) += 1; }
                Some(&ch) => match light_of_char(ch) {
                    Some(light) => { lights.insert(link_index, light); }
                    // 有字符但认不出（如小写 'g'）：按「无映射」处理并留警告，
                    // 否则它与「该灯位根本没有映射」在数据上不可区分。
                    None => { unknown.insert(ch); }
                },
            }
        }
        phase_light.insert(no, lights);
    }
    if !unknown.is_empty() {
        warnings.push(format!(
            "路口 {node_id} 的相位状态含无法识别的灯色字符：{:?}",
            unknown.iter().collect::<Vec<_>>()
        ));
    }
    if !short.is_empty() {
        for (len, count) in short {
            warnings.push(format!(
                "路口 {node_id} 的状态字符串长度与连接器编号不匹配：状态长度 {len}，{count} 个灯位号越界"
            ));
        }
    }

    let now_light = phase_light.get(&first).cloned().unwrap_or_default();
    inter.phases = table;
    inter.phase_time = phase_time;
    inter.now_to_next = now_to_next;
    inter.phase_light = phase_light;
    inter.now_light = now_light;
    inter.cycle_time = cycle_time;
    inter.now_phase = first;
    inter.now_cycle_time = 0;
    inter.offset = offset;
}

/// 降级：清空该交叉口（空相位 ⇒ 无灯 ⇒ 门控惰性），保留 id 以便读面回答「存在但无相位」。
fn degrade(inter: &mut Intersection) {
    let id = inter.id;
    *inter = Intersection { id, ..Default::default() };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::ConnKind;

    fn phase(node_id: i32, no: i32, state: &str, next: i32, duration: i32, offset: i32) -> SignalPhase {
        SignalPhase {
            node_id,
            phase_no: no,
            phase_name: "东西".to_string(),
            phase_state: state.to_string(),
            next_phase: next,
            duration,
            offset,
        }
    }

    fn conn(node_id: i32, link_index: i32, kind: ConnKind) -> Connector {
        Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id,
            speed: 30.0,
            length: 20.0,
            link_index,
            kind,
        }
    }

    /// 空路网 + 指定节点号（`tl` 保持 0：节点集合与 `tl` 无关）。
    fn net_with_nodes(ids: &[i32]) -> Network {
        let mut net = Network::default();
        for &num in ids {
            net.nodes.insert(num, crate::network::Node { num, tl: 0, node_type: "priority".into() });
        }
        net
    }

    /// 本路网节点 1/2 的配时事实（T-201 已用真实 XML 逐字锁住；此处用其解析结果作输入）。
    fn real_network() -> Network {
        let mut net = net_with_nodes(&[1, 2]);
        net.signal_phases = vec![
            phase(1, 1, "GGG", 2, 20, 0),
            phase(1, 2, "GGG", 1, 20, 0),
            phase(2, 1, "GGG", 2, 20, 0),
            phase(2, 2, "GGG", 1, 20, 0),
        ];
        // 6 条 <connector>（(nodeId, linkIndex) 逐条取自 XML）+ 3 条 2→3 的 <rdConnector>
        net.connectors = vec![
            conn(2, 1, ConnKind::Connection),
            conn(2, 2, ConnKind::Connection),
            conn(2, 3, ConnKind::Connection),
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
            conn(2, 1, ConnKind::RdConnector),
            conn(2, 2, ConnKind::RdConnector),
            conn(2, 3, ConnKind::RdConnector),
        ];
        net
    }

    // ---------------- 构型（共识 §4.1） ----------------

    /// 本路网建表后每个交叉口的完整构型：相位键、环总时长、累计时刻、相位环、初始时钟。
    #[test]
    fn build_intersection_from_real_network() {
        let table = IntersectionTable::build(&real_network());

        let ids: Vec<i32> = table.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2], "节点集合 = 全部 num>0 的 <node>");
        assert!(table.warnings().is_empty(), "本路网配置合法，不该有警告：{:?}", table.warnings());

        for id in [1, 2] {
            let inter = table.intersection(id).expect("交叉口应存在");
            let keys: Vec<i32> = inter.phases.keys().copied().collect();
            assert_eq!(keys, vec![1, 2], "节点 {id} 的 phases 键");
            assert_eq!(inter.cycle_time, 40, "节点 {id} 环总时长 = 20 + 20");
            assert_eq!(
                inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                vec![(1, 20), (2, 40)],
                "节点 {id} 的 phaseTime（累计末时刻）"
            );
            assert_eq!(
                inter.now_to_next.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                vec![(1, 2), (2, 1)],
                "节点 {id} 的相位环"
            );
            assert_eq!(inter.now_phase, 1, "offset=0 ⇒ nowPhase = min(phases)");
            assert_eq!(inter.now_cycle_time, 0);
            assert_eq!(inter.offset, 0);
        }
    }

    /// 默认路网六个连接器恒绿；`RdConnector` 与不存在的灯位一律 `None`。
    ///
    /// 这条同时是「G1 为什么不变」的判据：`None` ⇒ 不门控。
    #[test]
    fn all_six_connectors_are_green_on_default_network() {
        let net = real_network();
        let table = IntersectionTable::build(&net);

        let connections: Vec<&Connector> =
            net.connectors.iter().filter(|c| c.kind == ConnKind::Connection).collect();
        assert_eq!(connections.len(), 6);
        for c in connections {
            assert_eq!(
                table.light_of(c),
                Some(Light::Green),
                "连接器 (node {}, link {}) 在 GGG 相位下应恒绿",
                c.node_id, c.link_index
            );
        }

        for c in net.connectors.iter().filter(|c| c.kind == ConnKind::RdConnector) {
            assert_eq!(table.light_of(c), None, "RdConnector 不参与信号判定");
        }
        assert_eq!(table.light_of(&conn(3, 1, ConnKind::Connection)), None, "不存在的节点");
        assert_eq!(table.light_of(&conn(1, 9, ConnKind::Connection)), None, "不存在的灯位号");
        assert_eq!(table.light_of(&conn(1, 0, ConnKind::Connection)), None, "灯位号 0 = 无灯位");
        assert_eq!(table.light_of(&conn(1, -2, ConnKind::Connection)), None, "负灯位号");
    }

    /// `phaseState` 逐字符按 **1 基** `linkIndex` 对齐：`"RGY"` ⇒ 1=红、2=绿、3=黄。
    ///
    /// 期望值直接取自字符串字面量的字符位置，不重算实现表达式。
    #[test]
    fn state_chars_map_by_one_based_link_index() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "RGY", 1, 30, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        let got: Vec<(i32, Light)> =
            inter.phase_light[&1].iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(got, vec![(1, Light::Red), (2, Light::Green), (3, Light::Yellow)]);
        // 单相位自环：now_light == phase_light[now_phase]
        assert_eq!(inter.now_light, inter.phase_light[&1]);
    }

    // ---------------- 降级（不 panic） ----------------

    /// `state` 短于灯位号：超出的灯位号**无映射**（`None` ⇒ 不门控），并留警告。
    ///
    /// 断言只看「该连接器无灯」+ 警告含关键短语，不重算实现的消息格式。
    #[test]
    fn state_shorter_than_link_index_degrades_with_warning() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "RR", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);

        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Red));
        assert_eq!(table.light_of(&conn(1, 3, ConnKind::Connection)), None, "越界灯位号无映射");
        assert!(
            table.warnings().iter().any(|w| w.contains("状态字符串长度与连接器编号不匹配")),
            "应有长度不匹配警告：{:?}",
            table.warnings()
        );
    }

    /// 相位环断裂（`next` 指向不存在的相位）：该节点降级为空相位，`build` 正常返回。
    #[test]
    fn broken_phase_chain_degrades_without_panic() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 99, 20, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);

        let inter = table.intersection(1).expect("降级后节点仍在表内");
        assert!(inter.phases.is_empty(), "降级为空相位");
        assert_eq!(inter.cycle_time, 0);
        assert!(inter.now_light.is_empty());
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None);
        assert!(!table.warnings().is_empty(), "降级必须留警告");
        assert!(
            table.warnings().iter().any(|w| w.contains("相位配置错误")),
            "警告应指明相位配置错误：{:?}",
            table.warnings()
        );
    }

    /// 自环缺失（`next` 指回自己以外、走不回起点）：同样降级，不死循环。
    #[test]
    fn open_phase_ring_without_return_degrades_without_hang() {
        let mut net = net_with_nodes(&[1]);
        // 1 → 2 → 2（2 指回自己之前先指向不存在的 2 的另一环）：1→2，2→1 才是闭合环；
        // 这里故意让 2 指向 1 的缺失兄弟 3，环走不回起点。
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "GGG", 3, 20, 0)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");
        assert!(inter.phases.is_empty(), "走不回起点 ⇒ 降级：{:?}", inter.phases);
        assert!(!table.warnings().is_empty());
    }

    /// R4：`phases` 的键**必须**是 XML `phaseNo`，不是数组下标 / 遍历序 / 1 基计数器。
    ///
    /// 本实现直接用 `phase_no` 作键，故「键 ≠ phase_no」在结构上不可达；
    /// 能证伪的是**三类错误取键法**，各用一个必然分叉的输入打：
    /// - 下标法：相位号 `{3, 7}` ⇒ 下标法会得 `{0, 1}`；
    /// - 1 基计数器：相位号从 2 起 ⇒ 计数器会得 `{1, 2}`；
    /// - 遍历序：第二条的 `phase_no` 更小 ⇒ 排序/未排序都能看出来。
    #[test]
    fn phase_key_must_equal_phase_no() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 3, "GGG", 7, 20, 0), phase(1, 7, "GGG", 3, 25, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection), conn(1, 2, ConnKind::Connection),
                              conn(1, 3, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        let keys: Vec<i32> = inter.phases.keys().copied().collect();
        assert_eq!(keys, vec![3, 7], "键 = XML phaseNo，不是数组下标");
        // R4 的核心不变式：键与 Phase.no 一一相等（任何取键法出错都会在这里断）
        for (k, p) in &inter.phases {
            assert_eq!(*k, p.no, "键必须等于 Phase.no（R4）");
        }
        assert_eq!(
            inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
            vec![(3, 20), (7, 45)],
            "phaseTime 同样按 phaseNo 归属，累计 20 → 45"
        );
        assert_eq!(inter.cycle_time, 45);
        assert_eq!(inter.now_phase, 3, "起点 = min(phases) = 3");
        // `now_to_next` / `phase_light` 的键同样必须是 phaseNo（否则相位环/灯映射错位）
        assert_eq!(inter.now_to_next.keys().copied().collect::<Vec<_>>(), vec![3, 7]);
        assert_eq!(inter.phase_light.keys().copied().collect::<Vec<_>>(), vec![3, 7]);

        // 第二例：相位号从 2 起（1 基计数器 / 「缺相位 1 就补 1」两类实现都会在此露馅）
        let mut net2 = net_with_nodes(&[1]);
        net2.signal_phases = vec![phase(1, 2, "GGG", 5, 15, 0), phase(1, 5, "GGG", 2, 10, 0)];
        net2.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table2 = IntersectionTable::build(&net2);
        let inter2 = table2.intersection(1).expect("交叉口");
        assert_eq!(inter2.phases.keys().copied().collect::<Vec<_>>(), vec![2, 5]);
        assert_eq!(inter2.now_phase, 2, "min(phases) = 2，不是 1");
        assert_eq!(inter2.cycle_time, 25);
    }

    /// `offset != 0`：字段存住、留警告、仍从 `min(phases)` 起步（本批不做相位对齐）。
    #[test]
    fn nonzero_offset_is_stored_with_warning_and_not_aligned() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 5), phase(1, 2, "GGG", 1, 20, 5)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        assert_eq!(inter.offset, 5, "offset 字段必须存住");
        assert_eq!(inter.now_phase, 1, "未对齐：仍取 min(phases)");
        assert_eq!(inter.now_cycle_time, 0, "未对齐：时钟从 0 起");
        assert!(
            table.warnings().iter().any(|w| w.contains("offset")),
            "非 0 offset 应留警告：{:?}",
            table.warnings()
        );
    }

    /// 无 `<signalTiming>` 的节点：在表内但空相位 ⇒ 该节点所有连接器都不门控。
    #[test]
    fn node_without_timings_has_empty_phases_and_no_lights() {
        let mut net = net_with_nodes(&[1, 2]);
        net.signal_phases = vec![phase(1, 1, "GGG", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(2, 1, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green));
        assert_eq!(table.light_of(&conn(2, 1, ConnKind::Connection)), None, "无配时 ⇒ 无灯");
        assert!(table.intersection(2).expect("节点 2").phases.is_empty());
    }

    /// 非 `R`/`Y`/`G` 的灯色字符（大小写/脏数据）：该灯位无映射 `None` + 留警告，
    /// 不与「该灯位根本没映射」混为一谈。
    #[test]
    fn unrecognized_state_char_is_none_with_warning() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "g?G", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None, "小写 g 不是绿灯");
        assert_eq!(table.light_of(&conn(1, 2, ConnKind::Connection)), None, "? 不是灯色");
        assert_eq!(table.light_of(&conn(1, 3, ConnKind::Connection)), Some(Light::Green));
        assert!(
            table.warnings().iter().any(|w| w.contains("无法识别的灯色字符")),
            "应留无法识别字符的警告：{:?}",
            table.warnings()
        );
    }

    /// 真实路网整盘解析后建表（**默认跳过**）：`NET_REAL_XML=<路网.xml>` 时执行。
    ///
    /// 上面用的 `real_network()` 是 T-201 已核对过的事实数据；这条走完整
    /// `load_network`（含 base64 解包）路径，保证中间没有手工转录误差。
    #[test]
    fn real_network_build_matches_embedded_facts() {
        let Ok(path) = std::env::var("NET_REAL_XML") else { return };
        let net = crate::network::load_network(std::path::Path::new(&path)).expect("路网可解析");
        let table = IntersectionTable::build(&net);

        let ids: Vec<i32> = table.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2]);
        for id in [1, 2] {
            let inter = table.intersection(id).expect("交叉口");
            assert_eq!(inter.cycle_time, 40);
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 20), (2, 40)]);
            assert_eq!(inter.now_phase, 1);
            assert_eq!(inter.now_cycle_time, 0);
        }
        assert!(table.warnings().is_empty(), "真实路网不该降级：{:?}", table.warnings());
        let greens = net.connectors.iter()
            .filter(|c| c.kind == ConnKind::Connection)
            .filter(|c| table.light_of(c) == Some(Light::Green))
            .count();
        assert_eq!(greens, 6, "六个连接器全绿");
        eprintln!("[signal] 真实路网：交叉口 {ids:?}，6 个连接器全绿");
    }
}
