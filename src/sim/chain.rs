//! 单车速度链（`update_vehicles` 第 3 阶段的逐车部分）：⓪–⑧ 九站的固定次序、三类早退、记账与写回。
//!
//! 批次 128 / T-128A（TD-196 前半）从 `sim.rs::update_vehicles` 整块搬入：
//! - **站方法**：`speed_base` / `cap_lookahead` / `cap_lc_target` / `cap_lc_yield` /
//!   `cap_signal_stop` / `cap_conn_admission`（`impl Simulator`，各自保留文档注释与源码依据）；
//! - **逐车部分**：[`Simulator::evaluate_speed_chain`] —— 冻结 / 受控一步 / 启动保持期三类早退、
//!   hold cap、`lane_speed_cap`、`own_leader` 计算、⓪–⑧ 站按原次序取 min、连接器停驶诊断、
//!   hold cap 应用、`next_pedestrian_stop_hold` / `stop_hold` 覆写、速度链诊断计数、
//!   `next_speed[idx] = Some(final_speed)`、写回 `spawn_hold.decrement()` / `ped_stopped_frame_count`。
//!
//! **纯搬移**：算术表达式、比较方向、阈值、常量、统计字段含义、prof guard 名称与嵌套关系逐字未动（`SL_*` 随本段搬入本模块）；
//! 判据是默认路径 G1 逐字节相同。搬的只是「归属文件」——「单车一步速度链」现在有单一归处，
//! `sim.rs::update_vehicles` 只保留编排（遍历 `ids`、建表、调链、`merge_stats`）。
//!
//! **不搬的站**（各归原 owner 模块，本模块只调用）：④ 合流 `cap_zip` 与 ⑧ 驻留 `conn_hold_hit`
//! 住 `sim/zipper.rs`；⑤ 让行减速 `mandatory_slow_constraint` 住 `sim/lane_change.rs`。
//! 位移/运动转移住 `sim/motion.rs`（T-128B）。

use std::collections::HashMap;

use super::{follow, LaneIndex, SimStats, Simulator, SpeedChainCtx, Vehicle};

impl Simulator {
    /// **单车速度链一次求值**（`update_vehicles` 第 3 阶段的逐车部分，一项一辆车）。
    ///
    /// 入参全部由 [`Simulator::update_vehicles`] 的编排段备好：`id` 与 `idx`（`ids` 下标）、
    /// 本步建的三张表（`index` / `zip` / `lc_yield`）、增量统计 `stats_delta`、下一步速度表
    /// `next_speed`（本函数只写 `next_speed[idx]`）。
    ///
    /// 三条早退分支的**跳过位置**是行为契约（`wiki/constraints.md` §20）：
    /// 冻结车（`v.frozen`）、受控一步（`inject_next_speed`）、保持期 freeze（`spawn_hold_freeze`）
    /// 分别在链的不同位置 `return`；搬动任何一个 `return` 的位置都会改默认轨迹。
    pub(super) fn evaluate_speed_chain(
        &mut self,
        id: &str,
        idx: usize,
        index: &LaneIndex,
        zip: &HashMap<String, (f64, f64, f64)>,
        lc_yield: &HashMap<String, f64>,
        stats_delta: &mut SimStats,
        next_speed: &mut [Option<f64>],
    ) {
        // 直接借用 `&Vehicle` 快照，不再每车每步 `clone()` 整辆（`id`/`route` 堆分配）：
        // 本循环中所有速度链辅助方法都是 `&self`，只需把对 `vehicles` 的写回延迟到
        // 本车计算结束（`spawn_hold` 递减与 `ped_stopped_frame_count` 统一在尾部写）。
        // 批次 119（TD-183）。
        let Some(v) = self.vehicles.get(id) else { return };
        let params = v.params;
        let road = {
            let _g = crate::prof::guard(crate::prof::SL_ROAD_CLONE);
            match self.net.roads.get(&v.edge) {
                Some(r) => r,
                None => return,
            }
        };
        stats_delta.veh_steps += 1;
        // 保持期「不超当前速度」的 cap（源码语义，见下方保持期分支）；`None` = 无保持期。
        let mut hold_cap: Option<f64> = None;
        let mut decrement_spawn = false;
        if v.change.is_some() {
            stats_delta.dual_occupy += 1;
        }
        // 冻结车（原版 `moved`）：**不参与**速度计算/换道/合流，也不再位移——但**接受写入**：
        // 原版 `VehicleFollower.mainVehicleFollower` 的落地段（`lastSpeed = speed;
        // acceleration = (nextSpeed − lastSpeed)/dt; speed = nextSpeed`）对**所有** active 车
        // 执行，moved 车跳过的只有「算 nextSpeed」与「推进位移」两件事。
        // 在线实测（`.scratch/td-burndown/evidence/T-719-probe.md` §1/§4/§6，原始响应）：
        //   moved + setSingleVehicleSpeed(5.0) ⇒ step1 speed=5.0、acceleration=(5−30)/0.1=−250.0、
        //   **position 一字不动**；其后无新写入时 speed 黏在 5.0、acceleration 恒 0.0；
        //   不写任何值时 speed/lastSpeed 保持、acceleration 恒 0.0（`lastSpeed` 每步被刷成 speed）。
        // `nextSpeed` 黏在最后一次写入值（从未写过 ⇒ 黏住冻结前的速度），故无注入时等价于
        // 「速度保持、acceleration 归零」。默认构建无冻结车（只有 `moveSingleVehicle` 会置位）
        // ⇒ 本分支不进入（G1 逐字节护栏）。
        if v.frozen {
            let next = v.inject_next_speed.map_or(v.speed, |s| s.max(0.0));
            if let Some(veh) = self.vehicles.get_mut(id) {
                veh.last_speed = veh.speed;
                veh.speed = next;
                veh.accel = (next - veh.last_speed) / self.dt;
                veh.inject_next_speed = None;
            }
            return;
        }
        // 受控一步（`setSingleVehicleSpeed` / `setSingleVehicleAcceleration`）：
        // 原版 `controlled` 车的速度直接取注入值并跳过跟驰、自由流、换道礼让、合流、
        // 跨连接器前视全部分支；本步末清标记（原版 `if(!isMoved) setControlled(false)`）。
        if let Some(inject) = v.inject_next_speed {
            next_speed[idx] = Some(inject.max(0.0));
            if let Some(veh) = self.vehicles.get_mut(id) {
                veh.inject_next_speed = None;
            }
            return;
        }
        // 启动保持期（TD-16 外部注入车 + TD-78 自然投放车，**两侧共用同一分支与同一常量**）：
        // 源码 `PedestrianYieldAdvisorImpl:44-50` 返回**当前速度**，消费点
        // `VehicleFollower:83-84` 是 `if (cap < nextSpeed) nextSpeed = cap`
        // ⇒ **只禁加速、允许减速**（批次 88 审计 m5m6-A）。
        // 旧实现（`LS_SPAWN_HOLD_FREEZE=1` 可复现）直接 `next_speed = v.speed` 并把整条
        // 速度链短路 ⇒ 头 4 步连刹车都不允许；原版 4.94% 的车在这 4 步净减速（median −0.40 m/s）。
        // 自然投放车默认**也**进入本分支（`spawn_hold_steps` 默认 = `INJECT_SPAWN_HOLD_STEPS`）；
        // 只有 `LS_SPAWN_HOLD_STEPS=0` 的显式关闭跑法才会跳过。
        if v.spawn_hold.steps() > 0 {
            let (next_ped, stop_hold) =
                Vehicle::next_pedestrian_stop_hold(v.speed, v.ped_stopped_frame_count);
            if self.cfg.spawn_hold_freeze {
                next_speed[idx] = Some(if stop_hold { 0.0 } else { v.speed.max(0.0) });
                if let Some(veh) = self.vehicles.get_mut(id) {
                    veh.spawn_hold.decrement();
                    veh.ped_stopped_frame_count = next_ped;
                }
                return;
            }
            // 源码语义：照跑整条速度链，只在末尾把结果压到「不超过当前速度」。
            // 行人停稳计时器仍由下方链尾统一更新（此处不重复写回，避免用旧快照覆盖）。
            hold_cap = Some(v.speed.max(0.0));
            // 写回延迟到本车计算结束（此时 `v` 的不可变借用仍存活，不能提前 get_mut）。
            decrement_spawn = true;
        }
        let cap = self.lane_speed_cap(v.edge, v.lane, &params);
        // 前车：连接器相位与路段相位口径不同
        // * **连接器上**（`conn == Some`）：只跟**同一连接器**的前车（原版 transfer 分支），
        //   没有则看下游车道的第一辆车（原版 transfer 分支的第二段）。
        // * **路段上**：本车道前车；没有则跨连接器前视。
        let own_leader = {
            let _g = crate::prof::guard(crate::prof::SL_LEADER);
            if let Some(c) = v.conn {
                let progress = Self::conn_progress(v.pos, c.len);
                match self.conn_leader(index, c.from_edge, c.from_lane, progress, params.length, id) {
                    Some(l) => Some(l),
                    None => {
                        // 落到下游车道：缺口 = 连接器剩余 + 下游车道里程
                        let rest = c.len - progress;
                        self.leader_in_lane(index, c.to_edge, c.to_lane, 0.0, id)
                            .map(|(g, ps, pd)| (g + rest, ps, pd))
                    }
                }
            } else {
                self.leader_of(index, v)
            }
        };
        // ── 速度约束链（**次序即语义**，TD-45）────────────────────────────────────
        // 下面 9 站**按固定次序**依次对 `speed` 取 min（第 ⑨ 站直接置 0）。次序不是行文顺序，
        // 而是复刻原版调用链的产物：每一站都只能进一步**降低**速度，且某些站的输入依赖
        // 前面站的结果（例如 zipper 取 min 之后才轮到 adjustSpeed）。**改次序 = 改行为**，
        // 会让默认轨迹漂移（G1 会红）；因此这里把次序显式写死成契约，而不是留给行号暗示。
        //
        //   ⓪ 基准  跟驰（本车道/同连接器前车）或自由流（`free_speed_at`）
        //   ① 前视  跨连接器前车（`LS_NO_LOOKAHEAD=1` 可关；默认开）
        //   ② 换道  换道执行期「目标车道前车」约束
        //   ③ 让行  换道执行期「目标车道后车让行」上限（表由 `lane_change_yield_caps` 预建）
        //   ④ 合流  zipper merge 虚拟前车（表由 `zipper_constraints` 预建）——**保持最后一手**
        //   ⑤ 让行减速 adjustSpeed（[`Self::mandatory_slow_constraint`]，本次抽出为独立 seam）
        //   ⑥ 信号  信号停线（本路网全绿 ⇒ 恒 `None`）
        //   ⑦ 准入  连接器入口准入（`LS_CONN_GAP`，默认 0 = 关）
        //   ⑧ 驻留  连接器驻留实验（`LS_CONN_HOLD`，默认 0 = 关；直接置 0）
        // ─────────────────────────────────────────────────────────────────────────
        let ctx = SpeedChainCtx {
            id,
            v,
            road,
            params: &params,
            cap,
            own_leader,
            zip: zip.get(id).copied(),
            lc_yield: lc_yield.get(id).copied(),
            index,
        };
        // ⓪ 基准（唯一会抬高速度的一站）
        let mut speed = {
            let _g = crate::prof::guard(crate::prof::SL_SPEED_BASE);
            self.speed_base(&ctx, stats_delta)
        };
        let base_speed = speed;
        // ①→④、⑥→⑧：全部只能进一步降速；次序即语义（见函数头的 ⓪–⑧ 契约）
        {
            let _g = crate::prof::guard(crate::prof::SL_CHAIN);
            if let Some(c) = self.cap_lookahead(&ctx, stats_delta) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_lc_target(&ctx) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_lc_yield(&ctx, speed, stats_delta) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_zip(&ctx, speed, stats_delta) {
                speed = speed.min(c);
            }
            // ⑤ LC2013 adjustSpeed（见 [`Self::mandatory_slow_constraint`] 的契约）
            if let Some(cap) = self.mandatory_slow_constraint(id, v, road, &params, index) {
                stats_delta.mandatory_slow += 1;
                if let Some(c) = cap {
                    speed = speed.min(c);
                }
            }
            if let Some(c) = self.cap_signal_stop(&ctx) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_conn_admission(&ctx, speed, stats_delta) {
                speed = speed.min(c);
            }
            if self.conn_hold_hit(&ctx) {
                stats_delta.conn_hold_trigger += 1;
                speed = 0.0;
            }
        }
        // dwell 深度诊断（连接器内跟驰）：真在连接器内且速度链终值低于停驶谓词口径
        // （f32 收窄，TD-171）记一笔。只数不行为 ⇒ 默认轨迹逐字节不变。默认路径下 ⑦⑧ 两站都关，
        // 连接器内唯一会作用的速度约束是跟驰（own_leader 经 conn_leader 选缺口）。
        if v.conn.is_some() && crate::halt::is_halted(speed) {
            stats_delta.conn_follow_sub_tenth += 1;
        }
        // 原版 `yieldToPedestrians` 是 Krauss / zipper 之后的最后速度覆写：计数读取
        // 本步尚未提交的 `v.speed`，`1..9` 时即使前序各约束允许行驶也强制 nextSpeed=0。
        // 保持期（源码语义）的「不超当前速度」在行人覆写**之前**生效（源码里 cap 在
        // `followSpeed` 内部返回、`yieldToPedestrians` 在其后）。
        if let Some(c) = hold_cap {
            speed = speed.min(c);
        }
        let _commit_guard = crate::prof::guard(crate::prof::SL_POST);
        // 行人停稳计时器：用纯计算版代替 `v.clone()` 整辆克隆（批次 117 / TD-183）。
        let (next_ped, stop_hold) =
            Vehicle::next_pedestrian_stop_hold(v.speed, v.ped_stopped_frame_count);
        let final_speed = if stop_hold { 0.0 } else { speed.max(0.0) };
        // 速度链诊断（批次 57）：把「⓪ 基准」与「终值」分别累加，用来回答
        // 「0.67 m/s 的落差是链上某站压的，还是基准本身就不是这条公式」。
        // **纯计数、不参与任何分支** ⇒ 默认轨迹逐字节不变（G1 背书）；不是开关。
        stats_delta.chain_steps += 1;
        stats_delta.chain_base_centi += (base_speed * 100.0) as u64;
        stats_delta.chain_final_centi += (final_speed * 100.0) as u64;
        if final_speed < base_speed - 1e-9 {
            stats_delta.chain_cut_steps += 1;
        }
        next_speed[idx] = Some(final_speed);
        if let Some(veh) = self.vehicles.get_mut(id) {
            if decrement_spawn {
                veh.spawn_hold.decrement();
            }
            veh.ped_stopped_frame_count = next_ped;
        }
    }

    /// ⓪ **基准速度**：有前车走跟驰，否则自由流。
    ///
    /// 这是链上**唯一会抬高**速度的一站（`free_speed_at` 用 `min(车道限速, maxSpeed)`，
    /// 跟驰分支的上限则是 `maxSpeedCopy`），因此必须是链首——后面的每一站只能取 min。
    pub(super) fn speed_base(&self, ctx: &SpeedChainCtx<'_>, stats: &mut SimStats) -> f64 {
        match ctx.own_leader {
            Some((gap, pred_speed, pred_decel)) => {
                let v = follow::follow_speed_for(self.dt, self.cfg.min_gap_extra, self.cfg.entry_zone, self.cfg.entry_gap_extra, ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params);
                // `LS_FOLLOW_LANE_CAP`：原版 `CalculateSpeed:91` 把车道限速当 `desSpeed` 传入，
                // 再在 `:115` 用 `Math.min(kraussFollowSpeed, desSpeed)` 封顶。本实现的
                // `follow_speed_with_extra` 只夹 `maxSpeedCopy`（33.33），故此处补同源封顶。
                if self.cfg.follow_lane_cap {
                    v.min(ctx.cap)
                } else {
                    v
                }
            }
            None => {
                stats.free += 1;
                follow::free_speed_at(self.dt, ctx.v.speed, ctx.cap, ctx.params)
            }
        }
    }

    /// ① **跨连接器前视**：前方道路将尽时，把下一路段的车也当约束（`findPredVehicle` 跨连接器前车）。
    ///
    /// 只在「本车无前车、且不在连接器相位」时生效（`LS_NO_LOOKAHEAD=1` 可整体关闭）。
    /// 记账：`lookahead_lead`（只在真的找到跨连接器前车时 +1）。
    pub(super) fn cap_lookahead(&self, ctx: &SpeedChainCtx<'_>, stats: &mut SimStats) -> Option<f64> {
        if !(self.cfg.enable_lookahead && ctx.own_leader.is_none() && ctx.v.conn.is_none()) {
            return None;
        }
        let (to_edge, to_lane, conn_len) =
            self.next_hop(ctx.v.edge, ctx.v.lane, &ctx.v.route, ctx.params.type_id)?;
        let (gap, pred_speed, pred_decel) =
            self.lookahead_leader(ctx.index, ctx.v, ctx.road, to_edge, to_lane, conn_len)?;
        stats.lookahead_lead += 1;
        Some(follow::follow_speed_for(self.dt, self.cfg.min_gap_extra, self.cfg.entry_zone, self.cfg.entry_gap_extra,
            ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params))
    }

    /// ② **换道执行期：目标车道前车**约束（换道中同时受两条车道约束）。
    pub(super) fn cap_lc_target(&self, ctx: &SpeedChainCtx<'_>) -> Option<f64> {
        let lc = ctx.v.change?;
        let (gap, pred_speed, pred_decel) =
            self.leader_in_lane(ctx.index, ctx.v.edge, lc.target, ctx.v.pos, ctx.id)?;
        Some(follow::follow_speed_for(self.dt, self.cfg.min_gap_extra, self.cfg.entry_zone, self.cfg.entry_gap_extra,
            ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params))
    }

    /// ③ **换道执行期：目标车道后车让行**上限（`LS_LC_YIELD`，默认关）。
    ///
    /// 原版在 `CalculateSpeed` 末尾执行 `nextSpeed = min(nextSpeed, speedAdjustment)`，
    /// 而 zipper 合流是**全部车算完之后**再取一次 min ⇒ 这一站必须排在 zipper 之前，
    /// 让 zipper 保持最后一手。`cur` = 链上当前速度，仅用于绑定率计数。
    pub(super) fn cap_lc_yield(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        let cap = ctx.lc_yield?;
        if cap < cur - 1e-9 {
            stats.lc_yield += 1;
        }
        Some(cap)
    }

    /// ⑥ **信号停线**（T-209）。原版这条分支**整体取代**自由流/跟驰结果
    /// （`CalculateSpeed:83-85`：`haveStopLine` 时用 `stopSpeed` 顶替）；本实现取 `min`，
    /// 在本步速度上与「顶替」等价，但不会掩盖别的约束。
    ///
    /// **`stopSpeed` 的 headway 实参是 `dt` 而不是 `tau`**（`KraussModelImpl:50` 传
    /// `getTimeLength()`）。用 `tau` 会让停车点提前约 0.2 m 停住（`x < 0.1 ⇒ 0` 的截断），
    /// 与原版实测停位（`203.7325` = 几何长 − 2.5 − 3.0）不符。
    ///
    /// 本路网 4 条 `<signalTiming>` 全 `GGG` ⇒ `signal_stop_gap` 恒 `None` ⇒ 本站在默认下恒不生效。
    pub(super) fn cap_signal_stop(&self, ctx: &SpeedChainCtx<'_>) -> Option<f64> {
        let gap = self.signal_stop_gap(ctx.index, ctx.v)?;
        Some(follow::maximum_safe_stop_speed(self.dt, gap, ctx.params.max_decel, self.dt))
    }

    /// ⑦ **连接器入口准入**（`LS_CONN_GAP`，默认 0 = 关）。
    ///
    /// 原版把跨节点建成真实物理空间（`intersectionVehicleNum` 车表），同一条连接器上的车
    /// 必须按 `transferPos` 物理排队；本实现默认不做额外准入、只保留连接器内跟驰。
    /// 打开后：「连接器尾部车必须已推进 `<m>` 米才准驶入」。
    ///
    /// 与其它站的差别：本站在**够不到连接器**时把速度压到「刚好走到连接器前 0.05 m」，
    /// 因此它的返回值本身就 ≤ `cur`（仍按 min 施加，语义一致）。
    pub(super) fn cap_conn_admission(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        if !(self.cfg.conn_entry_clear > 0.0 && ctx.v.conn.is_none()) {
            return None;
        }
        let (_te, _tl, _conn_len) =
            self.next_hop(ctx.v.edge, ctx.v.lane, &ctx.v.route, ctx.params.type_id)?;
        let remaining = ctx.road.length - ctx.v.pos;
        if remaining > cur * self.dt + 1e-9 {
            return None;
        }
        let tail = self.conn_tail_progress(ctx.index, ctx.v.edge, ctx.v.lane, ctx.id);
        if tail >= self.cfg.conn_entry_clear {
            return None;
        }
        let capped = ((remaining - 0.05).max(0.0) / self.dt).min(cur);
        if capped < cur - 1e-9 {
            stats.conn_blocked += 1;
            // dwell 深度诊断：准入压到停驶谓词口径（f32 收窄，TD-171）记一笔。只数不行为。
            // 默认路径本站恒不触发（`conn_entry_clear` 默认 0）⇒ 本字段预期恒 0。
            if crate::halt::is_halted(capped) {
                stats.conn_adm_sub_tenth += 1;
            }
        }
        Some(capped)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{ConnKind, Connector, Network, Road};
    use crate::sim::test_support::*;
    use crate::sim::Conn;

    include!("tests/chain.rs");
    include!("tests/halt_counter.rs");
}
