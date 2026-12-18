//! 车道占用索引与前车查询（仿真核 `sim` 的后代模块，批次 125 / T-125C）。
//!
//! **为什么单独成模块**：`LaneIndex` 原本是 `update_vehicles` 的局部量，而「谁在本车道
//! 前方」是全内核最基础的查询（跟驰 / 换道 / 信号门控 / 合流都调它）。作为局部量时它
//! 只能靠跑完一整步才测得到；搬成模块后 `LaneIndex` 的构造与前车查询可以脱离
//! `update_vehicles` 单独驱动。
//!
//! **纯搬移**：没有改任何算术表达式、项序、阈值或计数器归属。判据是默认路径 G1 逐字节相同。
//!
//! **可见性**：父模块 `sim` 与 `sim::tests` 需要访问的项为 `pub(super)`——`LaneIndex` 的
//! 四个字段里只有 `ids`（`sim.rs` 的 `update_vehicles` 直接读）与 `lens`（`lane_change.rs`
//! 读）被外部用到，`lists` / `conns` 仅本模块内使用故保持私有（批次 125 收尾复核收紧）；
//! 不新增对外 `pub` API。本模块作为 `sim` 后代，可直接访问父模块的私有字段与私有函数
//! （`self.vehicles` / `self.cfg`）。

use std::collections::HashMap;

use super::{Conn, Other, Simulator, Vehicle};
use super::lane_change::LcVehicle;
use crate::network::Road;

/// 车道占用索引：每条车道按 `(pos, id)` 升序排列的车辆列表。
///
/// 批次 117（TD-183）：列表元素存 `(pos, rank)`，`rank` 是 `ids` 按字典序升序的下标；
/// `rank` 的大小顺序与 `id` 的字典序完全一致 ⇒ `(pos, rank)` 排序等价于 `(pos, id)`。
/// 旧实现每个占位都克隆一份 `String` id（每车每步 1–2 次堆分配），并另有一遍
/// `ids_collect_sort` 收集排序全部 id；现在 `ids` 只在此处收集一次（同时作为
/// `update_vehicles` 的遍历序），占位只存 4 字节下标。
#[derive(Default)]
pub(super) struct LaneIndex {
    lists: HashMap<(i32, i32), Vec<(f64, u32)>>,
    /// 连接器相位占位（批次 128 / T-128F）：按 `(from_edge, from_lane)` 分组、按
    /// `(progress, rank)` 升序；值是 `(progress, rank)`，`progress = conn_progress(pos, len)`。
    /// **只收录 `v.conn == Some(c)` 的车**（换道幽灵占位不属于连接器相位）。
    conn_lists: HashMap<(i32, i32), Vec<(f64, u32)>>,
    /// 按字典序升序的全部车辆 id（`rank` = 下标）。
    pub(super) ids: Vec<String>,
    /// 与 `ids` 同下标：车长（`leader_in_lane` / `follower_in_lane` 的自身车长回退用）。
    pub(super) lens: Vec<f64>,
    /// 与 `ids` 同下标：`conn` 快照（`LS_CONN_LEADER_SAME_CONN` / 前视同连接器判定）。
    conns: Vec<Option<Conn>>,
}

impl LaneIndex {
    pub(super) fn list(&self, edge: i32, lane: i32) -> Option<&[(f64, u32)]> {
        self.lists.get(&(edge, lane)).map(|v| v.as_slice())
    }

    /// 连接器相位占位：`(from_edge, from_lane)` 那条连接器上的车，按 `(progress, rank)` 升序。
    fn conn_list(&self, from_edge: i32, from_lane: i32) -> Option<&[(f64, u32)]> {
        self.conn_lists.get(&(from_edge, from_lane)).map(|v| v.as_slice())
    }

    pub(super) fn id(&self, rank: u32) -> &str {
        &self.ids[rank as usize]
    }

    /// 车辆 id → 字典序 rank（不在索引里返回 `None`；测试夹具可能传未入网的 `me`）。
    pub(super) fn rank(&self, id: &str) -> Option<u32> {
        self.ids
            .binary_search_by(|x| x.as_str().cmp(id))
            .ok()
            .map(|i| i as u32)
    }
}

impl Simulator {
    /// 构建车道索引（含「换道中」车辆在目标车道的幽灵占位）。
    ///
    /// 同时产出按字典序排序的 `index.ids`（批次 117 起取代独立的 `ids_collect_sort`：
    /// 直接作为 `update_vehicles` 的确定性遍历序；批次 124 起从上一拍 `step_ids`
    /// 回收仍存活车辆的 `String` 分配，只有新投放车辆克隆 id）。
    ///
    /// 批次 128 / T-128F：同时产出**连接器相位占位** `conn_lists`（按 `(from_edge, from_lane)`
    /// 分组、按 `(progress, rank)` 升序），供 [`Self::conn_tail_progress`] / [`Self::conn_leader`]
    /// 查询 —— 两者不再全表扫描 `self.vehicles`。
    #[cfg(test)]
    pub(super) fn build_lane_index(&self) -> LaneIndex {
        self.build_lane_index_with_ids(Vec::new())
    }

    /// 同 `build_lane_index`（测试包装），但从上一拍 `step_ids`（已按字典序）回收
    /// 仍存活车辆的 `String` 分配：命中则 `mem::take` 复用，只有新投放车辆克隆 id。
    /// 排序/比较口径与原来 `ids.push((*id).clone())` 逐字一致（TD-185 / 批次 124）。
    pub(super) fn build_lane_index_with_ids(&self, mut recycle: Vec<String>) -> LaneIndex {
        let mut entries: Vec<(&String, &Vehicle)> = self.vehicles.iter().collect();
        {
            let _g = crate::prof::guard(crate::prof::UV_IDS);
            entries.sort_by(|a, b| a.0.cmp(b.0));
        }
        let mut ids = Vec::with_capacity(entries.len());
        let mut lens = Vec::with_capacity(entries.len());
        let mut conns = Vec::with_capacity(entries.len());
        let mut lists: HashMap<(i32, i32), Vec<(f64, u32)>> = HashMap::new();
        let mut conn_lists: HashMap<(i32, i32), Vec<(f64, u32)>> = HashMap::new();
        let mut rp = 0usize;
        for (rank, (id, v)) in entries.iter().enumerate() {
            let r = rank as u32;
            // 两个有序表归并：旧 id 小于当前 id ⇒ 已退出，跳过；相等 ⇒ 取回旧 String 复用。
            while rp < recycle.len() && recycle[rp].as_str() < id.as_str() {
                rp += 1;
            }
            if rp < recycle.len() && recycle[rp].as_str() == id.as_str() {
                ids.push(std::mem::take(&mut recycle[rp]));
                rp += 1;
            } else {
                ids.push((*id).clone());
            }
            lens.push(v.params.length);
            conns.push(v.conn);
            lists.entry((v.edge, v.lane)).or_default().push((v.pos, r));
            if let Some(lc) = v.change {
                lists.entry((v.edge, lc.target)).or_default().push((v.pos, r));
            }
            // 连接器相位占位：只收录真在连接器上的车（`v.conn == Some(c)`；换道幽灵占位
            // 只是路段占位、不属于连接器相位）。进度口径与查询侧共用 `conn_progress`。
            if let Some(c) = v.conn {
                let progress = Self::conn_progress(v.pos, c.len);
                conn_lists.entry((c.from_edge, c.from_lane)).or_default().push((progress, r));
            }
        }
        let by_pos_rank = |a: &(f64, u32), b: &(f64, u32)| {
            a.0.partial_cmp(&b.0)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.1.cmp(&b.1))
        };
        for list in lists.values_mut() {
            list.sort_by(by_pos_rank);
        }
        for list in conn_lists.values_mut() {
            // 连接器占位按 `(progress, rank)` 升序：**相等进度按 rank 升序**是 T-128F 选定的
            // 平局语义（`conn_leader` 取第一个满足条件的条目 ⇒ 相等 p 取最低 rank = id 字典序最小）。
            list.sort_by(|a, b| {
                a.0.partial_cmp(&b.0)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.1.cmp(&b.1))
            });
        }
        LaneIndex { lists, conn_lists, ids, lens, conns }
    }

    /// 同车道前车：(gap, 前车速度, 前车 maxDecel)
    pub(super) fn leader_of<V: LcVehicle + ?Sized>(&self, index: &LaneIndex, v: &V) -> Option<(f64, f64, f64)> {
        self.leader_in_lane(index, v.edge(), v.lane(), v.pos(), v.id())
    }

    pub(super) fn leader_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        let pred = self.leader_vehicle_in_lane(index, edge, lane, pos, me)?;
        let length = pred.params.length;
        let my_len = index.rank(me).map(|r| index.lens[r as usize]).unwrap_or(5.0);
        let gap = (pred.pos - pos) - 0.5 * (my_len + length);
        Some((gap, pred.speed, pred.params.max_decel))
    }

    /// 同车道前车的**车辆本体**（[`Self::leader_in_lane`] 的「身份版」）。
    ///
    /// 搜索规则与 `leader_in_lane` 完全同一个实现（后者改为投影本函数的结果，
    /// 避免两处 `partition_point` 各自漂移）：车道索引按 `(pos, id)` 严格全序排序，
    /// 第一个 `(pos', id') > (pos, me)` 的元素即前车。
    ///
    /// 存在的理由（T-209）：信号门控的「队首」判定要看前车**是不是还在连接器上**
    /// （`VehicleDto.findStopLine:318/:324/:348` 的 `predVehicle.isTransfer`）
    /// 或**是不是在别的边**，这需要前车本体而不只是 `(gap, speed, decel)` 三元组。
    pub(super) fn leader_vehicle_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<&Vehicle> {
        let list = index.list(edge, lane)?;
        // 严格全序：第一个 (pos', id') > (pos, me) 的元素即前车
        // （逐字段比较，且条目只存字典序 rank，零分配）
        let mut idx = list.partition_point(|x| {
            x.0 < pos || (x.0 == pos && index.id(x.1) <= me)
        });
        // `LS_CONN_LEADER_SAME_CONN`（默认关）：连接器相只认同**一条**连接器的前车。
        // 源码依据：`VehicleDto.findPredVehicle:192-223` 对 transfer 车先按 `getNextConnection()`
        // 等值过滤，两股合流车在节点内互不可见（跨 lane 冲突只由 zipper 仲裁）；
        // 本实现按 `(edge,lane)` 建索引，两条 3→4 连接器都落在 `(4,2)` ⇒ 默认会把另一股车
        // 当成本车道前车（缺口少减 5 m）⇒ 跨 lane 冲突被双重计数。开关打开后跳过这些候选项。
        let same_conn = self.cfg.conn_leader_same_conn;
        let mine_conn = if same_conn {
            index.rank(me).and_then(|r| index.conns[r as usize])
        } else {
            None
        };
        loop {
            let (_, lrank) = list.get(idx)?;
            let lid = index.id(*lrank);
            if lid == me {
                return None;
            }
            let skip = match (same_conn, mine_conn) {
                (true, Some(mc)) => match index.conns[*lrank as usize] {
                    Some(oc) => (oc.from_edge, oc.from_lane) != (mc.from_edge, mc.from_lane),
                    // 下游路段车（`pos > 0`）按源码是**允许**的回落前车，不剔
                    None => false,
                },
                _ => false,
            };
            if !skip {
                return self.vehicles.get(lid);
            }
            idx += 1;
        }
    }

    /// 跨连接器前车：目标车道里 `pos > -conn_len` 的最近车辆（返回 `(gap, speed, decel)`）。
    ///
    /// **与「唯一读出点」的关系（票 17 措辞的边界，勿误读）**：本函数按**数值符号**
    /// （`*pos < 0.0`）过滤连接器上的车 —— 这与 `LaneIndex` 里 `pos < 0` 表示「在连接器上」
    /// 是**同一符号约定的两个使用点**，不是两套约定。而 [`Vehicle::on_road_phase`] 里
    /// 「里程为负 ⇒ 车在连接器相位」的「唯一**读出点**」指的是**相位构造**只有那一个具名入口
    /// （统计口径一律调它，别再各自写 `v.pos < 0.0` 重推相位），**不覆盖**本函数这种
    /// 「拿同一个符号做区间过滤」的用法 —— 两句话范围不同，不矛盾。
    ///
    /// 另两处按数值读 `pos` 的地方同理（都不是「第二套约定」）：[`Self::x_y`] 要负值的**大小**
    /// 做向后外推（除了相位还要位移量），`pos_within_road`（`road_length` 边界的区间校验）
    /// 只判「在不在 `[0, length]`」。台账 TD-102 记的就是这条：本函数读的是 `LaneIndex` 里
    /// **别的车**在**目标车道**上的进度，与相位谓词回答的「**本车**在不在路段相位」不同源，
    /// 故这几处**有意不收敛**到 `on_road_phase`；改动本函数的符号判据必须重跑 G1。
    pub(super) fn lookahead_leader(
        &self,
        index: &LaneIndex,
        v: &Vehicle,
        road: &Road,
        to_edge: i32,
        to_lane: i32,
        conn_len: f64,
    ) -> Option<(f64, f64, f64)> {
        let list = index.list(to_edge, to_lane)?;
        // 从最近的开始找第一个 pos > -conn_len 的车
        let skip_conn = !self.cfg.enable_conn_leader;
        let mut best: Option<(f64, u32)> = None;
        for (pos, rank) in list {
            let lid = index.id(*rank);
            if lid == v.id.as_str() {
                continue;
            }
            if skip_conn && *pos < 0.0 {
                continue;
            }
            // 原版 `findPredVehicle` 的跨节点前视只认**同一个 nextConnection** 上的车：
            // 3-2→4-2 与 3-3→4-2 两股车在连接器里互不可见（合流由 zipper 仲裁）。
            if *pos < 0.0 {
                let same_conn = index.conns[*rank as usize]
                    .map(|c| c.from_edge == v.edge && c.from_lane == v.lane)
                    .unwrap_or(false);
                if !same_conn {
                    continue;
                }
            }
            if *pos > -conn_len {
                match best {
                    Some((bp, _)) if bp <= *pos => {}
                    _ => best = Some((*pos, *rank)),
                }
            }
        }
        let (lpos, lrank) = best?;
        let Other { speed, decel, length } = self.other_info(index.id(lrank))?;
        let gap = (road.length - v.pos) + conn_len + lpos - 0.5 * (v.params.length + length);
        Some((gap, speed, decel))
    }

    // ---------------------------------------------- 连接器前车查询（批次 126 / T-126A，TD-190）
    //
    // 三个函数整块搬自 `sim.rs`（`conn_tail_progress` / `conn_leader`）与 `sim/zipper.rs`
    // （`conn_progress`）：它们与 `leader_*` 同属「谁在本车前方」的查询族，按 TD-190 归位
    // 到本模块。函数体逐字节未改，只把跨模块调用所需的可见性放宽到 `pub(super)`。

    /// 连接器相位下车辆的已推进里程（0 = 刚进连接器，`len` = 已驶出）。
    ///
    /// 记号提醒：连接器相位的 `pos` 存的是**到下游路段起点的负里程**
    /// （`pos = progress - len`），所以 `-pos` 是「距连接器末端还有多远」，
    /// 不是进度本身。`x_y` / `zipper_constraints` 里的 `-pos` 用的正是后者那个含义。
    pub(super) fn conn_progress(pos: f64, len: f64) -> f64 {
        // `f64::clamp` 的 std 前置条件是 `min <= max` 且两者均非 NaN，否则 **panic**。
        // 畸形路网可给出 `len < 0` 或 `len = NaN`（`network.rs` 的 connector 分支只校验
        // `from_edge > 0`，未校验 `length` 的符号/有限性）⇒ 直接 clamp 会让**整个服务进程**
        // 退出 101（期末四轴 C2 实测：`length="-5"` 的连接器 + `addVehicleXY` + 一步 = panic）。
        // 因此这里显式兜底：非法 `len` 视为「进度 0」——畸形输入不该能杀死服务。
        // 默认路网（真网 26 个 length 均 ≥ 0）不触发该分支 ⇒ 默认轨迹逐字节不变。
        if !len.is_finite() || len <= 0.0 {
            return 0.0;
        }
        (pos + len).clamp(0.0, len)
    }

    /// 同一条连接器上「最落后」那辆车的进度（无车返回 `f64::INFINITY`）。
    ///
    /// 对应原版节点车表 `intersectionVehicleNum` 的用途：一条连接器是一段单车宽物理空间，
    /// 出口处的准入要看到它当前的尾部。仅统计**同一 (from_edge, from_lane) 连接器**上的车
    /// （原版 transfer 分支只比同一个 `nextConnection`，两股匝道车在连接器内互不可见）。
    ///
    /// 批次 128 / T-128F：改走 `LaneIndex` 的连接器占位（`conn_list`：按 `(from_edge, from_lane)`
    /// 分组、按 `(progress, rank)` 升序）—— 不再遍历 `self.vehicles` 全表。比较口径保持旧式
    /// `progress < best`：NaN 进度被跳过（旧实现同样跳过），相等进度取到同一个值（最小进度）。
    pub(super) fn conn_tail_progress(
        &self,
        index: &LaneIndex,
        from_edge: i32,
        from_lane: i32,
        me: &str,
    ) -> f64 {
        let Some(list) = index.conn_list(from_edge, from_lane) else {
            return f64::INFINITY;
        };
        let mut best = f64::INFINITY;
        for &(progress, rank) in list {
            if index.id(rank) == me {
                continue;
            }
            if progress < best {
                best = progress;
            }
        }
        best
    }

    /// 同一连接器上的前车：(缺口, 前车速度, 前车 maxDecel)。
    ///
    /// 原版 `findPredVehicle`（transfer 分支）：在 `intersectionVehicleNum[nodeId]` 里找
    /// `nextConnection` 相同、`transferPos` 更大且最近的车；没有则退到下游车道的第一辆。
    ///
    /// 批次 128 / T-128F：改走 `LaneIndex` 的连接器占位（按 `(progress, rank)` 升序）——
    /// 不再遍历 `self.vehicles` 全表。索引升序 ⇒ 第一个 `p > progress` 且不是 `me` 的条目
    /// 就是「`p > progress` 的最小 p 者」；**相等进度**时按索引序取最低 rank（= id 字典序
    /// 最小者）确定性地打破平局（旧实现按 HashMap 迭代序、相等 p 保留先遇到者）。
    pub(super) fn conn_leader(
        &self,
        index: &LaneIndex,
        from_edge: i32,
        from_lane: i32,
        progress: f64,
        my_len: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        for &(p, rank) in index.conn_list(from_edge, from_lane)? {
            // `!(p > progress)` 同时跳过 `p <= progress` 与 NaN 进度（与旧比较方向一致）
            if !(p > progress) || index.id(rank) == me {
                continue;
            }
            let Some(pred) = self.vehicles.get(index.id(rank)) else {
                continue;
            };
            let gap = (p - progress) - 0.5 * (my_len + pred.params.length);
            return Some((gap, pred.speed, pred.params.max_decel));
        }
        None
    }
}
