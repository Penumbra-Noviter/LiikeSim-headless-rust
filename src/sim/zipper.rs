//! 合流门控（批次 125 / T-125E，C4：routing 与合流分家）。
//!
//! 本模块拥有**合流表**（[`MergePoint`] + [`build_merge_points`] + [`build_conn_index`]）
//! 与**合流准入**（[`Simulator::zipper_conn_admitted`] /
//! [`Simulator::connector_of_conn`] / [`Simulator::zipper_constraints`]）。
//! 它**不**拥有路径与下一跳 —— 那在 [`super::routing`]。
//!
//! 为什么分家（架构审查 C4 的实测前提）：合流表与消费它的 `cap_zip` 相隔约 1,100 行，
//! 而合流准入还要反查连接器本体。搬到这里后「表 + 索引 + 准入 + 约束生成」四件事相邻。
//!
//! 搬移约定：块内容逐字节原样搬入（缩进不变 ⇒ `--color-moved` 认得出），
//! 只把可见性改为 `pub(super)`（子模块的私有项父模块读不到，E0624）。
//!
//! **`MergeControl` 结构体（批次 126 / T-126C，TD-195）**：`merges` 与 `conn_index` 两张表
//! 从 `Simulator` 的平铺字段收为 [`MergeControl`] 一个子结构（与 `VslControl` 同型）；
//! 只改字段归属、不改任何算术或次序。

use std::collections::HashMap;

use crate::network::{Connector, Network};
use crate::signal::Light;

use super::{follow, Conn, SimStats, Simulator, SpeedChainCtx};


/// 一个合流点（多条进口车道汇入同一目标车道）
#[derive(Debug, Clone)]
pub(super) struct MergePoint {
    pub(super) to_edge: i32,
    pub(super) to_lane: i32,
    /// 参与该合流点的进口 (edge, lane)
    pub(super) approaches: Vec<(i32, i32)>,
}

/// 合流控制状态（批次 126 / T-126C，TD-195）：`merges` 与 `conn_index` 两张表的共同宿主。
///
/// 两字段都**只由 `net` 推导**：`Simulator::new_with_config` 调 [`MergeControl::new`] 建一次，
/// `reset()` 不重建（`reset` 全程不改 `net`）。字段私有 + 只读访问方法（批次 126 收尾评审）：
/// 外部（含 `sim::tests`）只能读，构造只有 [`MergeControl::new`] 一条路 ⇒ 不能凭空 `default()`
/// 出空表（`zipper_constraints` 会静默返回空、`connector_of_conn` 会恒 `None`）。
pub(super) struct MergeControl {
    /// 合流点：to_lane 由多条 from_lane 汇入 → (node_id, from_edge, from_lane, to_edge, to_lane, conn_len)
    merges: Vec<MergePoint>,
    /// 连接器四元组 `(from_edge, from_lane, to_edge, to_lane)` → `net.connectors` 下标（TD-46）。
    conn_index: HashMap<(i32, i32, i32, i32), usize>,
}

impl MergeControl {
    /// 从路网拓扑建齐两张表（纯 `net` 推导）。
    pub(super) fn new(net: &Network) -> Self {
        Self {
            merges: build_merge_points(net),
            conn_index: build_conn_index(net),
        }
    }

    /// 合流点表（只读）。
    pub(super) fn merges(&self) -> &[MergePoint] {
        &self.merges
    }

    /// 四元组 → 连接器下标（只读）。
    pub(super) fn conn_index_get(&self, key: &(i32, i32, i32, i32)) -> Option<usize> {
        self.conn_index.get(key).copied()
    }

    /// 索引条目数（只读；测试用它锁 first-wins 去重）。
    #[cfg(test)]
    pub(super) fn conn_index_len(&self) -> usize {
        self.conn_index.len()
    }
}

impl Simulator {

    // -------------------------------------------------------- zipper 合流

    /// 该连接器是否**允许进入合流组**（源码头：`VehicleFollower.zipperMergeVehicles:96-107`）。
    ///
    /// 原版字面：
    ///
    /// ```java
    /// if (!Objects.equals(connection.getType(), "Connection")) { zipperMergeConnections.add(connection); continue; }
    /// TrafficLight trafficLight = intersectionDto.getNowConnectionTrafficLight().get(connection.getLinkIndex());
    /// if (trafficLight != TrafficLight.green) continue;
    /// zipperMergeConnections.add(connection);
    /// ```
    ///
    /// 即：`type != "Connection"`（本项目 [`crate::network::ConnKind::RdConnector`]）**无条件收录**；
    /// 其余只收录**当前为绿灯**的。
    ///
    /// 本实现把这两条合成为一次判断：`None`（= 无信控，见 [`IntersectionTable::light_of`]）与
    /// `Some(Green)` 都放行，只有 `Some(Red | Yellow)` 剔除。
    /// **绝不把 `None` 当红灯**：`RdConnector`、未知节点、`link_index <= 0`、灯位无映射
    /// 一律走 `None`，若剔掉会改变默认路网行为、直接破 G1。
    fn zipper_conn_admitted(&self, conn: &Connector) -> bool {
        !matches!(self.signals.light_of(conn), Some(Light::Red | Light::Yellow))
    }
    /// **连接器上的车**所踩的那条连接器本体（[`Self::zipper_conn_admitted`] 的入参）。
    ///
    /// 该车已跨过节点，`v.edge`/`v.lane` 是**下游**（`to_edge`/`to_lane`），
    /// 故不能用 [`Self::next_conn`]（那会取再下一条连接器）。四元组
    /// `(from_edge, from_lane, to_edge, to_lane)` 在本项目数据里唯一确定一条连接器
    /// （`link_index` 是节点内的灯位号，不参与跨节点识别）。
    ///
    /// 查表而非线性扫描（TD-46）：下标来自构造时建好的 [`MergeControl::conn_index`]。
    /// 重复四元组的 winner 由 [`build_conn_index`] 的 first-wins 语义决定，与旧的
    /// 「首次命中」逐案一致。
    ///
    /// 查不到 ⇒ [`None`]（不剔除、按既有行为收录），与「无信控」同向 —— 宁可保留也不误剔。
    pub(super) fn connector_of_conn(&self, c: &Conn) -> Option<&Connector> {
        let key = (c.from_edge, c.from_lane, c.to_edge, c.to_lane);
        self.net.connectors.get(self.merge_control.conn_index_get(&key)?)
    }
    /// 合流控速：对每个合流点按「到达顺序」排序，后车以「前车 + 额外 5 m」为虚拟前车。
    ///
    /// **作用区口径（2026-11-25 源码核实，`VehicleFollower.zipperMergeVehicles:120`）**：
    /// 原版只把「到合流点（连接器末端）的剩余距离 < 30 m」的车纳入同一队列——
    /// `travelPosRe < 30.0 - connection.getLength()` 等价于
    /// `(路段长度 - pos) + 连接器长度 < 30`，即**以连接器末端为原点量 30 m**，
    /// 不是「以路段末端为原点量 30 m」。本实现此前用 `s <= conn_len + ZIP_ZONE`，
    /// 把进口车道的最后 30 m 也算进取，等效作用区被放大了整整一个连接器长度
    /// （本路网 3→4 的连接器 30.29 m → 原版该合流点的进口车道根本不在作用区内，
    /// 只有已经驶入连接器的车参与排序）。
    ///
    /// **T-210 绿灯过滤（同上源码 `:96-107`）**：两处收录点（进口车道候选 / 连接器内车）
    /// 都先过 [`Self::zipper_conn_admitted`] —— 非绿连接器整条剔除，剔除后组内 ≤1 辆
    /// 由下方 `windows(2)` 自然跳过。全绿时过滤逐元素不可观测（G1 前提）。
    pub(super) fn zipper_constraints(&self) -> HashMap<String, (f64, f64, f64)> {
        let mut out: HashMap<String, (f64, f64, f64)> = HashMap::new();
        for m in self.merge_control.merges() {
            // s = 到合流点（连接器末端）的剩余距离；已过合流点为负（= -pos）
            let mut entries: Vec<(f64, String)> = Vec::new();
            for v in self.vehicles.values() {
                let Some(conn) = self.next_conn(v.edge, v.lane, &v.route, v.params.type_id) else { continue };
                if v.conn.is_some() {
                    continue; // 连接器车单独在下面那一轮入队
                }
                let (to_edge, to_lane, conn_len) = (conn.to_edge, conn.to_lane, conn.length);
                if to_edge != m.to_edge || to_lane != m.to_lane {
                    continue;
                }
                if !m.approaches.iter().any(|&(e, l)| e == v.edge && l == v.lane) {
                    continue;
                }
                // 收录点 ①（进口车道候选）：非绿连接器整条进口不参与本合流组
                if !self.zipper_conn_admitted(conn) {
                    continue;
                }
                let road_len = self.net.roads.get(&v.edge).map(|r| r.length).unwrap_or(0.0);
                // 进口车仍在路段上：到合流点的距离 = 到路段末端的距离 + 连接器长度
                let s = (road_len - v.pos) + conn_len;
                if s <= self.cfg.zip_zone || (road_len - v.pos) <= self.cfg.zip_approach_zone {
                    entries.push((s, v.id.clone()));
                }
            }
            for v in self.vehicles.values() {
                // 合流点附近的队列成员。
                //
                // **偏离源码的标定项**：源码 `zipperMergeVehicles` 只把**还在节点上**的车
                // （`intersectionVehicleNum`）+ 进口车道尾部车纳入队列，已经落到下游车道的不进。
                // 本轮实测把下溢 30 m 的下游车也排除后（更忠于源码）：停车 384→425（更接近原版
                // 493），但 merge 速度 11.27→11.05 跌破护栏、lane_changes 2243→2251 出界。
                // 与第 4 轮「照抄 zipper 源码口径反而离原版更远」同方向，故保留旧口径。
                if v.edge == m.to_edge && v.lane == m.to_lane
                    && v.pos >= -self.cfg.zip_zone && v.pos <= self.cfg.zip_zone
                {
                    // 收录点 ②（连接器内车 / 合流点附近车）：与收录点 ① 同一判据。
                    //
                    // 只有**已在连接器上**的车才有「其所在连接器」这个概念
                    // （`v.conn`：原版 `intersectionVehicleNum` 里的 transfer 车）；
                    // 尚未过节点的下游车 `v.conn == None`（本实现标定口径允许它们入队，
                    // 见上方注释），它们没有可查的连接器 ⇒ 不做灯色判定、保持既有行为。
                    if let Some(c) = v.conn {
                        let admitted = self.connector_of_conn(&c)
                            .is_none_or(|conn| self.zipper_conn_admitted(conn));
                        if !admitted {
                            continue;
                        }
                    }
                    entries.push((-v.pos, v.id.clone()));
                }
            }
            entries.sort_by(|a, b| {
                a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then_with(|| a.1.cmp(&b.1))
            });
            for w in entries.windows(2) {
                let (s_pred, id_pred) = &w[0];
                let (s_cur, id_cur) = &w[1];
                if id_pred == id_cur {
                    continue;
                }
                let Some(cur) = self.vehicles.get(id_cur) else { continue };
                let Some(pred) = self.vehicles.get(id_pred) else { continue };
                // 受控车与冻结车不接收合流约束（原版 `zipperMergeVehicles` 的
                // `if (isControlled) continue`）。它们**仍留在队列里当前车**，否则后车
                // 会凭空失去前车 → 改变默认轨迹（违反 R1）。默认两者都不存在 ⇒ 零影响。
                if cur.inject_next_speed.is_some() || cur.frozen {
                    continue;
                }
                let spacing = s_cur - s_pred;
                let gap = spacing - 0.5 * (cur.params.length + pred.params.length) - self.cfg.zip_extra_gap;
                out.insert(id_cur.clone(), (gap, pred.speed, pred.params.max_decel));
            }
        }
        out
    }

    // ---------------------------------------------- 合流速度链两站（批次 126 / T-126B，TD-191）

    /// ④ **zipper merge（合流）**：把虚拟前车（两条汇入车道按到合流点距离排序）当约束。
    ///
    /// `zip_krauss_extra` 可覆盖间距余量（`None` = 沿用位置相关余量）。`cur` 仅用于
    /// 「这一站是否真的压低了速度」的绑定率计数。
    pub(super) fn cap_zip(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        let (gap, pred_speed, pred_decel) = ctx.zip?;
        let zipped = match self.cfg.zip_krauss_extra {
            Some(extra) => {
                follow::follow_speed_with_extra(self.dt, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params, extra)
            }
            None => follow::follow_speed_for(self.dt, self.cfg.min_gap_extra, self.cfg.entry_zone, self.cfg.entry_gap_extra,
                ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params),
        };
        // **合流站放行（`LS_ZIP_RELEASE_FRAMES`，默认 0 = 关 = 现行为，标定项）**：
        // 合流约束只负责把车停下、不负责把它一直按住。已连续停驶 `≥ N` 帧**且**虚拟前车
        // 当前速度 `> 0`（伙伴在动 ⇒ 不是真队列）时，本站不再输出合流跟驰值（常为 0），
        // 改输出 `min(链上当前速度, 虚拟前车速度)`；伙伴停着时行为不变。
        //
        // **标定项而非源码事实**：原版 `zipperMergeVehicles` 的合流约束没有帧数上限。
        // 依据 = `DEV_LOG.md`〈批次 50A〉：`≥20` 帧的停驶尾巴 `real_queue` 0.0%，
        // 直行道 3-1 本实现 46 段 / 原版 0 段。
        //
        // 停驶帧数**复用** `Vehicle::ped_stopped_frame_count`（原版停稳计时器），不新增逐车
        // 字段。读到的值是**上一帧结算后**的值 —— 计时器在本速度链之后才结算（`update_vehicles`
        // 末尾的 `update_pedestrian_stop_hold`），因此本帧判「已停 N 帧」实际用的是截至上一帧
        // 的连续停驶帧数。
        let release = self.cfg.zip_release_frames;
        let released = release > 0
            && ctx.v.ped_stopped_frame_count >= release
            && pred_speed > 0.0;
        if released {
            stats.zip_release_hit += 1;
        }
        let out = if released { cur.min(pred_speed) } else { zipped };
        if out < cur - 1e-9 {
            stats.zip_slow += 1;
            // dwell 深度诊断：触发后压到 < 0.5 m/s（明显减速）与停驶谓词口径（f32 收窄，
            // TD-171）的样本分别记一笔。只数不行为 ⇒ 默认轨迹逐字节不变。
            if out < 0.5 {
                stats.zip_cap_sub_half += 1;
            }
            if crate::halt::is_halted(out) {
                stats.zip_cap_sub_tenth += 1;
            }
        }
        Some(out)
    }

    /// ⑧ **连接器驻留实验**（`LS_CONN_HOLD`，默认 0 = 关）：命中则**直接置 0**，不是取 min。
    ///
    /// 原版实测：停驶恰 1.00 s、起点 `transferPos` 3.4–5.5 m、96% 的停车对应目标车道头车
    /// 总距 < 50 m（机理已由 `DEVLogger` §5.9 结案为 `zipperMergeVehicles`）。复刻实验的
    /// 形状不对（§5.6），故只保留为实验开关。
    pub(super) fn conn_hold_hit(&self, ctx: &SpeedChainCtx<'_>) -> bool {
        if !(self.cfg.conn_hold > 0.0) {
            return false;
        }
        let Some(c) = ctx.v.conn else { return false };
        let progress = Self::conn_progress(ctx.v.pos, c.len);
        let head_gap = self
            .leader_in_lane(ctx.index, c.to_edge, c.to_lane, 0.0, ctx.id)
            .map(|(g, _, _)| g + (c.len - progress))
            .unwrap_or(f64::INFINITY);
        (self.current_time() - ctx.v.conn_t0) < self.cfg.conn_hold
            && head_gap < self.cfg.conn_hold_gap
    }
}

/// 从连接器拓扑推导合流点：同一 (node, to_edge, to_lane) 由 ≥2 条不同 from_lane 汇入。
pub(super) fn build_merge_points(net: &Network) -> Vec<MergePoint> {
    let mut groups: HashMap<(i32, i32, i32), Vec<(i32, i32)>> = HashMap::new();
    for c in &net.connectors {
        let key = (c.node_id, c.to_edge, c.to_lane);
        let entry = groups.entry(key).or_default();
        if !entry.contains(&(c.from_edge, c.from_lane)) {
            entry.push((c.from_edge, c.from_lane));
        }
    }
    let mut out = Vec::new();
    for ((_node, to_edge, to_lane), approaches) in groups {
        if approaches.len() >= 2 {
            out.push(MergePoint { to_edge, to_lane, approaches });
        }
    }
    out.sort_by_key(|m| (m.to_edge, m.to_lane));
    out
}
/// 连接器四元组 `(from_edge, from_lane, to_edge, to_lane)` → `net.connectors` 下标（TD-46）。
///
/// 服务 [`Simulator::connector_of_conn`]：合流控速每步每车都要反查一次「这辆车踩的那条
/// 连接器本体」，此前是 `net.connectors` 的线性扫描，本索引把它变成一次哈希查找。
///
/// **为什么建在 `Simulator` 侧而不是 `Network` 侧**：大量测试直接用
/// `net.connectors.push(..)` 造 fixture，若索引在加载期构建就会**静默为空** ⇒
/// `connector_of_conn` 恒 `None` ⇒ 行为分叉且只在部分测试可见。所有 fixture 都经
/// `Simulator::new` ⇒ 索引永远与 `net.connectors` 一致。
///
/// **first-wins 去重**：四元组在真实路网里唯一（由
/// `tests::conn_index_matches_linear_scan_on_real_network` 的 `len` 相等断言背书），
/// 但 fixture 允许重复；旧实现是「线性扫描取首次命中」，故重复键**保留先出现的下标**，
/// 与旧语义逐案等价。**不对重复键断言**：fixture 合法，构建期 panic 会误伤既有测试。
pub(super) fn build_conn_index(net: &Network) -> HashMap<(i32, i32, i32, i32), usize> {
    let mut index: HashMap<(i32, i32, i32, i32), usize> =
        HashMap::with_capacity(net.connectors.len());
    for (i, c) in net.connectors.iter().enumerate() {
        index
            .entry((c.from_edge, c.from_lane, c.to_edge, c.to_lane))
            .or_insert(i);
    }
    index
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::ConnKind;
    use crate::sim::test_support::*;

    include!("tests/zipper.rs");
}
