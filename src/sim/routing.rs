//! 路径与下一跳选择（批次 125 / T-125E，C4：routing 与合流分家）。
//!
//! 本模块拥有**路径计划**（`route_for` / `route_between` / `plan_route` /
//! `refresh_route`）与**下一跳选择**（`next_hop` / `next_conn` / `lane_reaches`）。
//! 它**不**拥有合流门控 —— 那在 [`super::zipper`]。
//!
//! 为什么分家（架构审查 C4 的实测前提）：`next_conn` 的候选过滤里调了
//! [`super::Simulator::hop_admissible`]（开闭 + 限行），于是「我的路线走哪条连接器」与
//! 「那条车道是不是被关了」被绑在同一个函数上，调用方无法只问前者。函数体**本票不动**
//! （零行为变更），分家的收益是 locality：两个概念各自有文件。
//!
//! 搬移约定：函数体逐字节原样搬入（缩进不变 ⇒ `--color-moved` 认得出），
//! 只把可见性改为 `pub(super)`（子模块的私有项父模块读不到，E0624）。

use std::collections::{BTreeMap, BTreeSet};

use crate::network::Connector;

use super::{RouteEdge, Simulator};


impl Simulator {
    /// 路径（剩余路段，不含当前路段）。主链按 `net.edge_order`，匝道用 connector 跳进主链。
    pub(super) fn route_for(&self, road_no: i32) -> Vec<i32> {
        let order = &self.net.edge_order;
        if let Some(i) = order.iter().position(|&e| e == road_no) {
            return order[i + 1..].to_vec();
        }
        // 非主链（匝道）：沿 connector 走到主链上的第一条路，再续主链
        let mut route = Vec::new();
        let mut cur = road_no;
        for _ in 0..8 {
            let nexts: Vec<i32> = self.net.connectors.iter()
                .filter(|c| c.from_edge == cur)
                .map(|c| c.to_edge)
                .collect();
            if let Some(&n) = nexts.iter().min() {
                route.push(n);
                if let Some(i) = order.iter().position(|&e| e == n) {
                    route.extend_from_slice(&order[i + 1..]);
                    break;
                }
                cur = n;
            } else {
                break;
            }
        }
        route
    }
    // ------------------------------------------------- 路径计划（T-106 / 共识 §4.4）
    //
    // 源码依据：原版 `VehicleManagement.planVehicleNextRouteWhenRunning` 在**每次驶入新边**时用
    // `routeMap: HashMap<边, 目标边>` 重算下一跳，并把结果写进 `VehicleDto.routeEdgeId` 字段；
    // `ChangeVehicleState.setSingleVehicleRoute` 只写 `routeMap`，不直接改路径。
    // 实测细节（`spike-orig-online.md` §Q7，权威）：`n<2` token 完全 no-op、不校验边存在性、
    // 跨到 map 无 key 的边 ⇒ `routeEdgeId = −1` 而车辆**照常继续行驶**。

    /// 连接器表上 `from → to` 的**最少跳**路径（不含 `from`、含 `to`；`from == to` ⇒ 空）。
    /// 不可达 → `None`（不 panic）。
    ///
    /// 确定性：分层 BFS，层内与后继都按**边号升序**展开，首个到达者胜出 ⇒ 与 `HashMap`/插入序无关、
    /// **零 RNG**。原版 `searchRoute` 每层 `Collections.shuffle`（原版此处本身不确定），本实现取
    /// 「最少跳 + 同层边号最小」是项目 sd=0 方向的既有取舍（工单 §4 #1 已登记为偏差）。
    ///
    /// 边号**存在性不校验**：连接器表写什么就走什么（原版同，`"9 4"` 也成功）。
    pub(super) fn route_between(&self, from: i32, to: i32) -> Option<Vec<i32>> {
        if from == to {
            return Some(Vec::new());
        }
        // 邻接表：一边一行、后继升序（`BTreeSet`）⇒ 同层展开天然有序
        let mut succ: BTreeMap<i32, BTreeSet<i32>> = BTreeMap::new();
        for c in &self.net.connectors {
            succ.entry(c.from_edge).or_default().insert(c.to_edge);
        }
        let mut prev: BTreeMap<i32, i32> = BTreeMap::new();
        let mut seen: BTreeSet<i32> = BTreeSet::from([from]);
        let mut layer: Vec<i32> = vec![from];
        while !layer.is_empty() {
            let mut next: Vec<i32> = Vec::new();
            for e in &layer {
                let Some(list) = succ.get(e) else { continue };
                for &n in list {
                    if n == to {
                        // 回溯：`to ← 上一层 ← … ← from`，去掉 `from` 后返回
                        let mut path = vec![to];
                        let mut cur = *e;
                        loop {
                            path.push(cur);
                            if cur == from {
                                break;
                            }
                            match prev.get(&cur) {
                                Some(&p) => cur = p,
                                None => return None,
                            }
                        }
                        path.reverse();
                        path.remove(0);
                        return Some(path);
                    }
                    if seen.insert(n) {
                        prev.insert(n, *e);
                        next.push(n);
                    }
                }
            }
            next.sort_unstable();
            layer = next;
        }
        None
    }
    /// 把路径计划从 `from` 边**展开**成剩余路段序列（原版 `planVehicleNextRouteWhenRunning` 的重算）：
    /// 逐段 `route_between(cur, routeMap[cur])` 拼接，计划用尽后用**既有自然链** `route_for` 续行。
    ///
    /// 用 `route_for` 续行是实测要求而不是便利：spike §Q7(a) 的 step141 记录里，车跨到计划没有 key
    /// 的 edge3 后 `routeEdgeId` 已是 −1，**但仍驶入 edge4**（原版靠连接器/routeRate 自行续行）。
    /// 若在这里把 `route` 清空，车会在 edge3 末端提前消失，与该记录矛盾。
    ///
    /// `routeMap` 无 `from` 键、或任一段不可达 ⇒ `None`（调用方回落既有链，不静默清空 —— 工单 §4 #2）。
    /// 自环（`{2:2}`）与环状计划由 `map.len()` 轮数上限 + `next != cur` 判定兜住，不会死循环。
    pub(super) fn plan_route(&self, from: i32, map: &BTreeMap<i32, i32>) -> Option<Vec<i32>> {
        let mut target = *map.get(&from)?;
        let mut route: Vec<i32> = Vec::new();
        let mut cur = from;
        for _ in 0..map.len() {
            let seg = self.route_between(cur, target)?;
            route.extend_from_slice(&seg);
            cur = target;
            match map.get(&cur) {
                Some(&next) if next != cur => target = next,
                _ => break,
            }
        }
        route.extend_from_slice(&self.route_for(cur));
        Some(route)    }
    /// 路径命令的**即时重算**（`setSingleVehicleRoute` 写完 `route_map` 后调用）。
    ///
    /// 三条语义（共识 §4.4 + spike §Q7(b)）：
    /// 1. `route_map` **未命中当前边** ⇒ 完全不动（计划只登记未来转向：实测在 edge1 设 `"2 3"` 后
    ///    当场 `routeEdgeId` 仍是 4）；
    /// 2. 命中 ⇒ `route_edge = routeMap[当前边]`，`route` = 计划展开（命中即写字段，即使目标边不可达
    ///    —— 那时 `route` 保持现状，见 `plan_route`）；
    /// 3. 不存在的车 ⇒ 静默返回（命令层已先判存在性并报错）。
    pub fn refresh_route(&mut self, id: &str) {
        let Some(v) = self.vehicles.get(id) else { return };
        if v.route_map.is_empty() {
            return;
        }
        let edge = v.edge;
        let Some(target) = v.route_map.get(&edge).copied() else { return };
        let planned = self.plan_route(edge, &v.route_map);
        if let Some(v) = self.vehicles.get_mut(id) {
            v.set_route_edge(RouteEdge::Planned(target));
            if let Some(route) = planned {
                v.route = route;
            }
        }
    }

    /// **跨入新边时的路径计划应用**（原版 `planVehicleNextRouteWhenRunning` 的唯一触发点，
    /// 批次 131 / T-131A 从 `sim/motion.rs` 收回 routing）：先裁掉路径队首（刚进入的新边），
    /// 再按 `route_map` 决定 `route_edge` 并展开计划。
    ///
    /// 语义逐字保持：
    /// - `route_map` 为空 ⇒ 只裁队首，`route_edge` 原样返回（默认构建零行为，G1 护栏）；
    /// - 命中 `route_map[next_edge]` ⇒ `route_edge = Planned(target)`，且 `plan_route` 成功时
    ///   用展开结果替换 `route`；不可达/缺 key 时保留裁剪后的自然续行；
    /// - 未命中 ⇒ `route_edge = Exhausted`，`route` 仍保留裁剪后的自然续行（原版 `−1` 后照常行驶）。
    ///
    /// 纯读 `self`，不写任何字段：调用方 `sim/motion.rs` 在跨节点支取出结果后再统一写回车辆。
    pub(super) fn route_on_edge_entry(
        &self,
        route: &[i32],
        route_edge: RouteEdge,
        next_edge: i32,
        route_map: &BTreeMap<i32, i32>,
    ) -> (Vec<i32>, RouteEdge) {
        let mut route = if route.is_empty() {
            Vec::new()
        } else {
            route[1..].to_vec()
        };
        let mut route_edge = route_edge;
        if !route_map.is_empty() {
            route_edge = match route_map.get(&next_edge) {
                Some(t) => RouteEdge::Planned(*t),
                None => RouteEdge::Exhausted,
            };
            if let Some(planned) = self.plan_route(next_edge, route_map) {
                route = planned;
            }
        }
        (route, route_edge)
    }
    /// 下一跳：(to_edge, to_lane, conn_len)。车道无法直达时按目标路段兜底选最接近的车道。
    ///
    /// 选择逻辑全部收在 [`Self::next_conn`]（T-209：门控需要连接器本体来查灯色），
    /// 本函数只做投影，行为与原实现逐位相同。
    ///
    /// `type_id` 只服务 T-306 的下一跳闸门（[`Self::hop_admissible`] 的限行半部）；
    /// 默认路径（空覆盖层）该闸门恒 `true` ⇒ 与加参数前逐位相同。
    pub(super) fn next_hop(&self, edge: i32, lane: i32, route: &[i32], type_id: i32) -> Option<(i32, i32, f64)> {
        self.next_conn(edge, lane, route, type_id)
            .map(|c| (c.to_edge, c.to_lane, c.length))
    }
    /// 下一跳的**连接器本体**（`next_hop` 的选择逻辑的唯一实现处）。
    ///
    /// 与 `next_hop` 的三元组同源：先找「本车道直达下一路段」的那个连接器，
    /// 没有则按目标路段兜底选 `to_lane` 最接近的。信号门控需要 `Connector` 本体
    /// （`IntersectionTable::light_of` 的入参）与 `node_id`/`link_index`，故单列本函数。
    ///
    /// **T-306 消费点 ④**：两条分支都先过 [`Self::hop_admissible`]（开闭 + 限行）——
    /// 原版 `setLaneOpen` 会调 `Init.initConnection()`（`:212`）把通向关闭车道的连接器
    /// **整条从连接表剔除**，等价语义就是「选下一跳时该连接器不存在」。
    /// 落地点选在**选择处**而非建表处：本实现没有连接表缓存，选择处过滤即等价。
    ///
    /// 默认路径（空覆盖层）`hop_admissible` 恒 `true` ⇒ 过滤不删任何候选，
    /// 两条分支的遍历顺序与结果与加闸门前逐位相同（G1 逐字节护栏）。
    pub(super) fn next_conn(&self, edge: i32, lane: i32, route: &[i32], type_id: i32) -> Option<&Connector> {
        let ne = *route.first()?;
        if let Some(c) = self.net.connectors.iter()
            .find(|c| c.from_edge == edge && c.from_lane == lane && c.to_edge == ne
                && self.hop_admissible(c.to_edge, c.to_lane, type_id))
        {
            return Some(c);
        }
        self.net.connectors.iter()
            .filter(|c| c.from_edge == edge && c.to_edge == ne
                && self.hop_admissible(c.to_edge, c.to_lane, type_id))
            .min_by_key(|c| (c.to_lane - lane).abs())
    }
    /// 该车道能否直达下一路段（`LC2013ModelImpl.isRightLane`）
    pub(super) fn lane_reaches(&self, edge: i32, lane: i32, next_edge: i32) -> bool {
        self.net.connectors.iter()
            .any(|c| c.from_edge == edge && c.from_lane == lane && c.to_edge == next_edge)
    }

    // ---------------------------------------------- 下一跳可达性（批次 126 / T-126B，TD-191）

    /// 「能不能选这条车道作**下一跳**」—— 开闭 + 限行**都查**。
    ///
    /// 消费点：下一跳连接器过滤（[`Self::next_conn`] 的 `to_lane`）。
    ///
    /// 源码依据（两处语义叠加，故这里是前两个谓词的组合而非独立实现）：
    /// - `Init.initConnection:212`：`setLaneOpen` 重建连接表时把 `!isAvailable()`
    ///   **目标车道**的连接器整条剔除 ⇒ 关闭的车道不可达；
    /// - `VehicleManagement.randomRoute:459-494`：`isAvailableForVehicleWithType`
    ///   （`LaneDto:109-111` = `isAvailable() && !isEmergencyLane() && !disallowed.contains(id)`）
    ///   ⇒ 关闭与限行都拦。
    ///
    /// **硬约束**（票面 AC1）：必须是 [`Self::lane_open`] 与
    /// [`Self::change_target_admissible`] 的组合，不得在此重写任一判定。
    pub fn hop_admissible(&self, edge: i32, lane: i32, type_id: i32) -> bool {
        self.lane_open(edge, lane) && self.change_target_admissible(edge, lane, type_id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use crate::sim::test_support::*;

    include!("tests/routing.rs");
}
