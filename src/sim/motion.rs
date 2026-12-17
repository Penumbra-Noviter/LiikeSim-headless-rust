//! 运动转移（`update_vehicles` 第 4 阶段的位移循环）：路段相位内推 / 跨节点进连接器 /
//! 连接器相位推进与落地 / 一步走完连接器 / 驶出移除，以及位移段的采集点采样与进出边记账。
//!
//! 批次 128 / T-128B（TD-196 后半）从 `sim.rs::update_vehicles` 整块搬入：
//! - [`Simulator::apply_motion`] —— 位移循环整段（遍历 `ids` + `next_speed[idx]`）；
//! - [`Simulator::sample_capture_points`] —— 四个调用点共用的唯一调用形状（4 支，文档逐字保留）；
//! - [`Simulator::stat_enter_edge`] / [`Simulator::stat_leave_edge`] —— 仅被位移路径调用的
//!   进出边记账（`edgeEntranceTime` / `edgeTravelTime`）。
//!
//! **纯搬移**：分支条件（含 `!(new_progress < conn.len)` 的 NaN 同形写法）、`prof` guard
//! （`UV_DISPLACE_LOOP`）、`sample_capture_points` 的 4 个区间口径与末实参 `d`、
//! `route_map_nonempty` 闸门、`conn_kind == ConnKind::Connection` 的 `reset_hop`、
//! `exited` 的移除顺序、`arrived_tick` / `stat_*` 写入次序逐字未动；判据是默认路径 G1 逐字节相同。
//!
//! **不搬的**：编排（VSL switch、建索引、LC 决策、合流/让行表、速度链、`veh_stats` 第 4b 段、
//! `advance_lane_changes`、`step_ids` 移交）留在 `sim.rs::update_vehicles`；速度链在
//! `sim/chain.rs`。

use std::collections::BTreeMap;

use super::{has_moved, Conn, ConnKind, RouteEdge, Simulator};

impl Simulator {
    /// **应用位移**（`update_vehicles` 第 4 阶段的整段位移循环）。
    ///
    /// 入参由 [`Simulator::update_vehicles`] 的编排段备好：`ids`（本步字典序车辆表）与
    /// `next_speed`（与 `ids` 同下标的下一步速度；`None` = 本步无速度 ⇒ 跳过该车）。
    ///
    /// 两种相位（对应原版 `isTransfer`）：
    /// * **路段相位**（`conn == None`）：`pos` 是沿路段里程；走到 `pos + d > road_len`
    ///   就进入连接器相位，溢出量 `d - (road_len - pos)` 成为连接器进度。
    /// * **连接器相位**（`conn == Some`）：`pos = -(len - progress)`，进度只在本连接器内
    ///   推进；进度走满 `len` 才落到下游车道（溢出量成为下游车道里程）。
    ///
    /// 驶出车进 `exited` 表，循环结束后统一 `remove`（顺序与只搬一次与原实现一致）。
    pub(super) fn apply_motion(&mut self, ids: &[String], next_speed: &[Option<f64>]) {
        let mut exited: Vec<String> = Vec::new();
        {
        let _g = crate::prof::guard(crate::prof::UV_DISPLACE_LOOP);
        for (idx, id) in ids.iter().enumerate() {
            let Some(speed) = next_speed[idx] else { continue };
            // 只借字段快照，不再每车每步 `clone()` 整辆 `Vehicle`（批次 119 / TD-183）；
            // 跨节点支才需要 `route` / `route_map` 的克隆（与旧实现相同，且只在跨段那一步）。
            let Some(v) = self.vehicles.get(id) else { continue };
            let conn = v.conn;
            let v_edge = v.edge;
            let v_lane = v.lane;
            let v_pos = v.pos;
            let d = speed * self.dt;

            if let Some(conn) = conn {
                // ---- 连接器相位 ----
                let new_progress = Self::conn_progress(v_pos, conn.len) + d;
                // 分支条件与旧代码逐字同形（`!(x < len)` 等价于原来的 `else` 支），
                // 避免 NaN 时的分支选择与原实现不同。
                let landed = !(new_progress < conn.len);
                {
                    let Some(veh) = self.vehicles.get_mut(id) else { continue };
                    veh.last_speed = veh.speed;
                    veh.speed = speed;
                    veh.accel = (speed - veh.last_speed) / self.dt;
                    veh.distance += d;
                    if !landed {
                        veh.pos = new_progress - conn.len;
                    } else {
                        // 驶出连接器，落到下游车道
                        veh.pos = new_progress - conn.len;
                        veh.conn = None;
                        veh.edge_enter_time = self.time;
                    }
                }
                if landed {
                    // 真正「进入新边」是落地下游车道这一刻（不是进连接器那一刻），
                    // 与 `veh.edge_enter_time` 同一时点。
                    let now = self.current_time();
                    self.stat_enter_edge(id, conn.to_edge, now);
                }
                continue;
            }

            // ---- 路段相位 ----
            let Some(road_len) = self.net.roads.get(&v_edge).map(|r| r.length) else { continue };
            let remaining = road_len - v_pos;
            if d <= remaining {
                {
                    let Some(veh) = self.vehicles.get_mut(id) else { continue };
                    veh.last_speed = veh.speed;
                    veh.speed = speed;
                    veh.accel = (speed - veh.last_speed) / self.dt;
                    veh.distance += d;
                    veh.pos += d;
                }
                // 钩子①（road 相位内推支，`pos += d` 之后）：区间 `(pos_before, pos_before + d)`。
                // `v_pos` 是本步前的位置 ⇒ 就是 pos_before（上面的 `get_mut` 没有改这个局部值）。
                // 区间宽 = `pos_after − pos_before` = `d`（本步位移），**只有这一支两者相等**；
                // 末实参 `d` 是「本步位移」判据，不是区间宽。
                self.sample_capture_points(v_edge, v_lane, v_pos, v_pos + d, speed, d);
                continue;
            }
            // 跨节点：进入连接器相位（取连接器本体：分类 `Connection`/`RdConnector` 决定是否按
            // 源码 `initAllParameter` 清增益 —— TD-150 / `LS_NO_LC_RESET_HOP`）
            let reset_hop = self.cfg.lc_reset_hop;
            let Some(conn) = self.next_conn(v_edge, v_lane, &v.route, v.params.type_id)
            else {
                // 驶出路网（终点边走到头且无下一连接）：入「本步驶离」表后移除。
                // `remove_vehicle` 移除的车**不**走这支（共识 §4.6 / research §2.12）。
                //
                // 钩子③（驶出支，T-419 / C2 缺口 1）：这一步在**本路段上**已走完
                // `(pos_before, road_len)`，必须采样 —— 原版次序是**先** `throughLane`
                // （内部 `:404` 采样）**后**判 `getNextConnection() == null`
                // （`UpdateVehicleLocation.java:183-213`）⇒ 末段落在采样并集内。
                // 不走这支则路网末端附近的采集点被静默少计（评审探针 F1：`@999.5` 只记 1/20）。
                // 速度与 `d` 与钩子②同口径（`spec.md` §6.5「速度值」行）。
                // 区间宽 = `pos_after − pos_before` = `road_len − pos`，**与本步位移 `d` 不是同一个数**
                // （本支 `d > remaining` 才进来 ⇒ 区间宽恒 `< d`）；末实参 `d` 只作位移判据。
                self.sample_capture_points(v_edge, v_lane, v_pos, road_len, speed, d);
                let now = self.current_time();
                self.stat_leave_edge(id, v_edge, now);
                self.arrived_tick.push(id.clone());
                exited.push(id.clone());
                continue;
            };
            // 进入跨段写回前，把路径状态从 `v` 借出（默认 `route_map` 空 ⇒ 零分配）。
            let mut route = v.route.clone();
            if !route.is_empty() {
                route.remove(0);
            }
            let mut route_edge = v.route_edge;
            let route_map_nonempty = !v.route_map.is_empty();
            let route_map = if route_map_nonempty {
                v.route_map.clone()
            } else {
                BTreeMap::new()
            };
            let (to_edge, to_lane, conn_len, conn_kind) =
                (conn.to_edge, conn.to_lane, conn.length, conn.kind);
            // 离开当前边：写 `edgeTravelTime`（进连接器那一刻，原版同点）
            let now = self.current_time();
            self.stat_leave_edge(id, v_edge, now);
            // 跨进新边 ⇒ 路径计划此时生效（原版 `planVehicleNextRouteWhenRunning` 的唯一触发点）：
            // 命中 `routeMap[新边]` ⇒ `route_edge` = 该目标边且 `route` 换成计划展开；未命中 ⇒
            // `route_edge = −1`（spike §Q7(a) 的 edge3/edge4），`route` 保持现状（自然续行照旧，
            // 车不得因计划用尽而提前消失）。
            // **闸门**：`route_map` 为空 ⇒ 整段不进入（默认构建零行为，G1 逐字节护栏）。
            if route_map_nonempty {
                route_edge = match route_map.get(&to_edge) {
                    Some(t) => RouteEdge::Planned(*t),
                    None => RouteEdge::Exhausted,
                };
                if let Some(planned) = self.plan_route(to_edge, &route_map) {
                    route = planned;
                }
            }
            let progress = d - remaining;
            let mut landed = false;
            {
                let Some(veh) = self.vehicles.get_mut(id) else { continue };
                veh.last_speed = veh.speed;
                veh.speed = speed;
                veh.accel = (speed - veh.last_speed) / self.dt;
                veh.distance += d;
                veh.conn = Some(Conn {
                    from_edge: v_edge,
                    from_lane: v_lane,
                    to_edge,
                    to_lane,
                    len: conn_len,
                });
                veh.conn_t0 = self.time;
                if progress < conn_len {
                    veh.edge = to_edge;
                    veh.lane = to_lane;
                    veh.pos = progress - conn_len;
                    veh.route = route;
                    veh.route_edge = route_edge;
                } else {
                    // 一步走完整个连接器
                    veh.edge = to_edge;
                    veh.lane = to_lane;
                    veh.pos = progress - conn_len;
                    veh.conn = None;
                    veh.route = route;
                    veh.route_edge = route_edge;
                    veh.edge_enter_time = self.time;
                    landed = true;
                }
                // 跨路段后旧换道状态失效
                veh.change = None;
                // **TD-150（`LS_NO_LC_RESET_HOP`，默认开、`=1` 关）**：原版
                // `UpdateVehicleLocation:219-230` 在进入 **`Connection` 型**连接器时调
                // `initAllParameter`（清 4 个增益）；`RdConnection`（edge2→3）只清换道状态。
                // 批次 79 实测：默认开 ⇒ `lane_changes` 2338→2135（进带）、6/7；`=1` 关 ⇒ 旧默认
                // 逐字节复现（`DEV_LOG.md`〈批次 79〉）。
                if reset_hop && conn_kind == ConnKind::Connection {
                    veh.left_speed_gain = 0.0;
                    veh.left_space_gain = 0.0;
                    veh.right_speed_gain = 0.0;
                    veh.right_space_gain = 0.0;
                }
            }
            // 钩子②（跨节点支）：只采**本路段** `(pos_before, road_len)` 这一段；
            // 连接器上的里程不采样（`spec.md` §6.5「跨节点支」行，假设 A2）。
            // 区间宽 = `pos_after − pos_before` = `road_len − pos`，**与本步位移 `d` 不是同一个数**
            // （`d > remaining` 才进本支 ⇒ 区间宽恒 `< d`）；末实参 `d` 只作位移判据。
            self.sample_capture_points(v_edge, v_lane, v_pos, road_len, speed, d);
            // 一步走完连接器 ⇒ 本步就落到新边（进入时刻 = 当前时刻，与 `edge_enter_time` 同点）
            if landed {
                // 钩子④（落地支，T-419 / C2 缺口 2）：落地后剩余里程落在**新边**上，
                // 原版 `:104` 的 `while (dis > 0.01)` 在 `:195` 处不 break ⇒ 继续按新路段
                // 走一遍 `throughLane`（`:185`）⇒ 新边 `(0, overflow)` 上的采集点被采样。
                // 不采则每段落地的下游点静默少计（评审探针 F4：下游点 `num = 0`）。
                // `overflow = d − remaining − conn_len = progress − conn_len`
                // = 落地后的新边 `pos`；`dt = 0.1` 下需 > 200 m/s 才可达（`dt = 1.0` 可达）。
                let overflow = progress - conn_len;
                if overflow > 0.0 {
                    // 区间宽 = `pos_after − pos_before` = `overflow`（连接器溢出量
                    // `d − remaining − conn_len`），**与本步位移 `d` 不是同一个数**；
                    // 末实参 `d` 只作位移判据 —— 本支另有 `overflow > 0.0` 自己的一道区间非空判据。
                    self.sample_capture_points(to_edge, to_lane, 0.0, overflow, speed, d);
                }
                self.stat_enter_edge(id, to_edge, now);
            }
        }
        for id in exited {
            self.vehicles.remove(&id);
        }
        }
    }

    /// 位移段采集点采样 —— 四个调用点共用的**唯一调用形状**（T-419 起为 4 支）。
    ///
    /// 四个调用点（全部在 road 相位，连接器相位不采样 —— `spec.md` §6.5「跨节点支」行，假设 A2）：
    /// 1. 钩子① road 相位内推支：`(pos_before, pos_before + step_len)`；
    /// 2. 钩子② 跨节点支：`(pos_before, road_len)`；
    /// 3. 钩子③ 驶出支（`next_hop == None`）：`(pos_before, road_len)`，同钩子②口径
    ///    —— 原版先 `throughLane` 后判无连接（`UpdateVehicleLocation.java:183-213`）；
    /// 4. 钩子④ 落地支（一步走完连接器）：新边 `(0.0, overflow)`，
    ///    `overflow = step_len − remaining − conn_len` —— 原版剩余里程继续走新路段（`:185`）。
    ///
    /// **`step_len` 与区间宽是两个量**（TD-71）：形参 `step_len` 是**本步用于算位移的速度**
    /// `next_speed × dt`，不是 `v.speed` 旧值（`spec.md` §6.5「速度值」行），四支传同一个值；
    /// 而区间宽 `pos_after − pos_before` 逐支不同（见上列四支：`step_len` / `road_len − pos` /
    /// 连接器溢出量）。旧代码把守卫写成裸比较，读者得自己换算出「守卫判的不是区间宽」。
    ///
    /// 两道守卫，顺序即成本：
    /// 1. `!has_moved(step_len)` ⇒ 本步不产样本（谓词 = `step_len > MIN_MOVE_FOR_SAMPLE`，
    ///    常量 `0.01`）。判的**只有本步位移**，与区间宽无关。
    /// 2. 表空 ⇒ 立即返回：默认路网 0 个采集点，热路径成本 = 一个布尔判断
    ///    （G1 结构性护栏，`spec.md` §8.2「`is_empty()` 是 G1 护栏」）。
    ///
    /// **秒键取步后整秒** `self.time`：`step()` 的整秒自增发生在 `update_vehicles()` **之前**，
    /// 故此处读到的已是步后整秒，结构上天然满足 `spec.md` §6.5「秒键」行。
    pub(super) fn sample_capture_points(
        &mut self,
        edge: i32,
        lane: i32,
        pos_before: f64,
        pos_after: f64,
        speed: f64,
        step_len: f64,
    ) {
        if !has_moved(step_len) || self.detector.is_empty() {
            return;
        }
        let sec = self.time.round() as i32;
        self.detector.sample(edge, lane, pos_before, pos_after, speed, sec);
    }

    /// 记一次「进入某条边」：写该车该边的 `edgeEntranceTime`（原版 `setEdgeEntranceTime`）。
    pub(super) fn stat_enter_edge(&mut self, id: &str, edge: i32, t: f64) {
        self.veh_stats
            .entry(id.to_string())
            .or_default()
            .edges
            .entry(edge)
            .or_default()
            .entrance_t = Some(t);
    }

    /// 记一次「驶离某边」：`edgeTravelTime = 离开时刻 − 进入时刻`。
    /// 没有进入时刻（外部添加车辆的首条边）时不写，与原版一致。
    ///
    /// **T-303 追加**：同一时点、同一个 `travelTime` 也追加进
    /// `timeExitVehicleTravelTimeList` 的当前时间桶（源码 `UpdateVehicleLocation:191-201`
    /// 两件事写在同一段代码里：先写该车 `edgeTravelTime`，再往边的
    /// `timeExitVehicleTravelTimeList` 按其 `ArrayList.add` 追加）。
    pub(super) fn stat_leave_edge(&mut self, id: &str, edge: i32, t: f64) {
        let Some(stat) = self.veh_stats.get_mut(id).and_then(|s| s.edges.get_mut(&edge)) else { return };
        let Some(t0) = stat.entrance_t else { return };
        let travel = t - t0;
        stat.travel_t = Some(travel);
        let b = Self::time_bucket(t);
        self.edge_time_stats
            .entry(edge)
            .or_default()
            .exit_travel
            .entry(b)
            .or_default()
            .push(travel);
    }
}
