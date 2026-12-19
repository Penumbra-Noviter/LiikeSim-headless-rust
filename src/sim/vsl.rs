//! RSU / VSL / BSM 子系统（仿真核 `sim` 的**后代模块**）：RSU 目标限速的提交与广播记账、
//! VSL 控制区的推导、车型共享限速表的「进区 apply / 出区 clear」开关、
//! BSM 的产生 / 游标读取 / 缓存淘汰。
//!
//! **为什么是子模块 + 子结构**：12 个状态字段原本平铺在仿真核字段表里，其中「共享车型限速表」
//! 被物理链高频读取（[`Simulator::lane_speed_cap`]），却与 VSL 广播状态、BSM 缓冲区挤在一起；
//! 协议层为读几个字段只能伸手改仿真核字段。现在字段收进 [`VslControl`]，仿真核持有
//! `pub(crate) vsl: VslControl`，外部模块一律经 `pub(crate)` 访问器或方法读写。
//!
//! 选子模块而非平铺 `pub mod`：仿真核 `Simulator` 的其余状态字段是私有的，外部模块读不到；
//! 但子模块是 `sim` 的**后代模块**，可直接访问父模块私有字段（`net` / `lanes` / `vehicles` /
//! `time_step` / `dt` / `current_time()` 均经父模块私有可见性访问）。
//! 因此 13 个方法搬进来后**调用点一个都没改名**，diff 面收到最小（后加 2 条 BSM 读面、T-112A 删 1 个死方法，现 14 个）。
//!
//! **搬移来源（TD-162 / T-110B）**：内容整块搬自 `src/sim.rs`，是纯搬移 ——
//! 没有改任何算术表达式、项序、调用次序、阈值，也没有改注释里的数字与口径。
//! 判据不是人工比对，而是 `traj_diag` 默认路径的 G1 逐字节相同（`tools/gate.py` 的 `g1` 段）。
//! 搬移带来的**唯一**非文本差异是字段访问路径：`self.<字段>` → `self.vsl.<字段>`。
//!
//! **可见性**：`VslControl` 的字段是 `pub(super)`（只有父模块 `sim` 及其后代 —— 即仿真核本体与
//! 它的 `mod tests` —— 读得到）；协议层（`legacy_api` / `server`）读不到字段，只能走
//! [`Simulator::rsu_status`] / [`Simulator::bsms_after`] / [`Simulator::has_vsl_zone`] 等方法，
//! 或本文件末尾的两条 `pub(crate)` 访问器。唯一新增的公开名字是 [`RsuStatus`]（T-111B 的
//! `rsu_status` 返回类型，见下），字段面仍全部是 `pub(super)`。
//!
//! **状态自持（TD-167 / TD-177 / T-112D）**：`VslControl` 状态的**构造**（[`VslControl::default`]）
//! 与 BSM 的**读面**（[`Simulator::last_bsm_sequence`] / [`Simulator::first_available_bsm_sequence`]，
//! 与写面 `emit_bsms` / `trim_bsms` 相邻）都已内聚在本文件；`src/sim.rs` 只剩「持有 `pub(crate) vsl`
//! 字段 + `new_with_config` 里 `VslControl::default()` + 调 `build_vsl_zone()` 重建派生字段」。
//! 加第 13 个字段时，编译器会在 `Default` 的结构体字面量处点名；`Simulator::reset()` 为重建式
//! （T-112D：`*self = Self::new_with_config(..)`）⇒ 自动复用同一默认值，新字段自动纳入复位，
//! 不再靠人肉记得清（派生 4 字段仍由 `build_vsl_zone()` 重建）。

use std::collections::{HashMap, VecDeque};

use super::{Bsm, Simulator, VehicleParams};
use crate::network::Network;

/// RSU / VSL / BSM 三个互锁子系统的状态（仿真核经 `pub(crate) vsl` 持有）。
///
/// 字段可见性一律 `pub(super)`：仿真核本体与 `sim::tests` 直接读，协议层读不到。
pub(crate) struct VslControl {
    /// VSL 目标限速（km/h）。`None` = 从未提交；`Some(0.0)` 是**合法目标**
    /// （原版 `RSUAppLayer.java:104-112` 允许 0，`setTargetSpeedLimitKmh` 只拒负数/非有限）。
    pub(super) rsu_speed_limit_kmh: Option<f64>,
    /// 是否已至少广播过一次（原版 `lastBroadcastSpeedLimitKmh != null`）。
    pub(super) rsu_has_broadcast: bool,
    /// 上一次广播的限速值（原版 `lastBroadcastSpeedLimitKmh`，`updateAndBroadcastVsl:128` 写）。
    pub(super) rsu_last_broadcast_kmh: Option<f64>,
    /// 上一次广播的仿真时刻。
    pub(super) last_broadcast_time: f64,
    /// RSU 收到的 BSM 缓存（10 Hz 每步一条，超出 [`BSM_CAP`] 淘汰最旧）。
    ///
    /// `VecDeque` 而非 `Vec`：缓存稳定在 10 万条时每步淘汰 `drop` 条，`Vec::drain(..drop)`
    /// 要搬移剩余 ~10 万条（实测占 `traj_diag` 总耗时约 74%），`VecDeque::drain` 是 O(drop)。
    pub(super) bsms: VecDeque<Bsm>,
    /// 已发出的最后一条 BSM 序号（原版 `lastSequence`）。
    pub(super) next_bsm_seq: u64,
    /// 仍可读取的最早 BSM 序号（更早的已被缓存淘汰，对应原版 truncated 语义）
    pub(super) bsm_first_seq: u64,
    /// VSL 控制区：含加速车道的路段
    pub(super) vsl_zone_edges: Vec<i32>,
    /// VSL 控制区：上游路段及其「末尾多少米算区内」
    pub(super) vsl_upstream: Vec<(i32, f64)>,
    /// 按车型共享的速度上限（对应 VehicleType.maxSpeed，VSL 的写入目标）
    pub(super) type_max_speed: HashMap<i32, f64>,
    /// 车型的原始上限（XML maxSpeed，clear 时恢复）
    pub(super) type_base_max_speed: HashMap<i32, f64>,
    /// 每辆车是否已 latch 住 VSL 限速（对应 OBU 的 currentVslLimit）
    pub(super) vsl_latched: HashMap<String, bool>,
}

/// 构造默认状态（TD-167）：**唯一的构造入口** —— `Simulator::new_with_config` 走 `Default::default()`，
/// 本文件之外不再有 `VslControl` 构造字面量。加第 13 个字段时只需改这里。
///
/// 取值**逐项**等于搬移前 `src/sim.rs` 的构造字面量（TD-162 / T-110B 搬移时的原样），
/// 每个字段的语义锚点见 [`VslControl`] 的字段注释。特别注意两处**非零**默认：
/// `bsm_first_seq = 1`（空缓存时仍可读取的最早序号 = `lastSequence + 1`）、
/// `last_broadcast_time = 0.0`（未广播过 ⇒ 时刻未推进）。
impl Default for VslControl {
    fn default() -> Self {
        Self {
            rsu_speed_limit_kmh: None,
            rsu_has_broadcast: false,
            rsu_last_broadcast_kmh: None,
            last_broadcast_time: 0.0,
            bsms: VecDeque::new(),
            next_bsm_seq: 0,
            bsm_first_seq: 1,
            vsl_zone_edges: Vec::new(),
            vsl_upstream: Vec::new(),
            type_max_speed: HashMap::new(),
            type_base_max_speed: HashMap::new(),
            vsl_latched: HashMap::new(),
        }
    }
}

/// RSU 目标限速与广播记账的**读面快照**（[`Simulator::rsu_status`] 的返回值）。
///
/// **为什么是具名结构体而不是 5 元组（TD-169）**：元组的第 0 位 `has_target` 与第 2 位
/// `has_broadcast` **都是 `bool`**，位置解构写反时类型检查照样通过 ⇒ 协议层的
/// `hasBroadcast` 会被静默错标。具名字段让编译器不再对这种交换保持沉默。
///
/// 源码锚点：目标限速见 `RSUAppLayer.java:104-112`（只写 `targetSpeedLimitKmh`）；
/// 广播记账见 `updateAndBroadcastVsl:122-131`（`:128` 写 `lastBroadcastSpeedLimitKmh`）。
pub struct RsuStatus {
    /// 是否已提交目标限速（原版 `targetSpeedLimitKmh != null`，`RSUAppLayer.java:104-112`）。
    ///
    /// 用 `Option::is_some` 判定 —— `0 km/h` 是**合法目标**，不能拿 `> 0.0` 当「未提交」。
    pub has_target: bool,
    /// 目标限速（km/h）；未提交时取 `0.0`（原版 `targetSpeedLimitKmh`，`RSUAppLayer.java:104-112`）。
    pub target_kmh: f64,
    /// 是否已至少广播过一次（原版 `lastBroadcastSpeedLimitKmh != null`，
    /// `updateAndBroadcastVsl:122-131`）。
    pub has_broadcast: bool,
    /// 上一次广播的限速值（km/h）；未广播过时取 `0.0`（原版 `lastBroadcastSpeedLimitKmh`，
    /// `updateAndBroadcastVsl:128`）。
    pub last_broadcast_kmh: f64,
    /// 上一次广播的仿真时刻（s）；未广播过时取 `0.0`（原版 `lastBroadcastTimeSeconds`，
    /// `updateAndBroadcastVsl:122-131`）。
    pub last_broadcast_time: f64,
}

/// BSM 缓存上限（原版 RSU 缓存 100000 条，docs/06）
const BSM_CAP: usize = 100_000;

/// VSL 控制区路段表（原版：带**加速车道**的路段整幅受控），按 `edge` 升序去重。
///
/// **全库唯一判据**：`build_vsl_zone`（运行期派生）与只读投影
/// （`sim::view::StaticView.rsu.has_vsl_zone`）都调本函数，判据只在这里维护一处 ——
/// 否则「投影说这个网没有 VSL 区、内核说车辆正在受控」这类分叉无从发现。
///
/// 返回 `Vec<i32>` 而非借用切片：调用方一个要存进状态、一个要直接比空，owned 更省事
/// （路网路段数是个位到百位量级，不是热路径）。
pub(crate) fn vsl_zone_edges(net: &Network) -> Vec<i32> {
    let mut zone_edges: Vec<i32> = Vec::new();
    for road in net.roads.values() {
        if road.lanes.iter().any(|l| l.acceleration) {
            zone_edges.push(road.edge);
        }
    }
    zone_edges.sort_unstable();
    zone_edges
}

impl Simulator {
    /// 推导 VSL 控制区（原版：加速车道所在路段整幅 + 上游 100 m 延伸）。
    pub(super) fn build_vsl_zone(&mut self) {
        let zone_edges = vsl_zone_edges(&self.net);
        let mut upstream: Vec<(i32, f64)> = Vec::new();
        for from in self.net.connectors.iter() {
            if zone_edges.contains(&from.to_edge) && from.from_edge > 0 {
                let len = self.net.roads.get(&from.from_edge).map(|r| r.length).unwrap_or(0.0);
                let tail = 100.0_f64.min(len);
                if !upstream.iter().any(|&(e, _)| e == from.from_edge) {
                    upstream.push((from.from_edge, tail));
                }
            }
        }
        upstream.sort_by_key(|&(e, _)| e);
        self.vsl.vsl_zone_edges = zone_edges;
        self.vsl.vsl_upstream = upstream;
        self.vsl.type_max_speed.clear();
        self.vsl.type_base_max_speed.clear();
        for inp in &self.net.car_inputs {
            for t in &inp.vehicle_types {
                self.vsl.type_max_speed.insert(t.id, t.max_speed);
                self.vsl.type_base_max_speed.insert(t.id, t.max_speed);
            }
        }
    }

    /// 车道限速上限（`CalculateSpeed`：目标速度 = min(车道限速, 车型 maxSpeed)）。
    ///
    /// **限速的读取面（T-309 / TD-48 修复）**：车道限速是**可变**的，必须走覆盖层
    /// [`LaneOverlay::speed_limit`]，XML 的 `lane.speed` 只作默认值。
    ///
    /// 源码依据：`CalculateSpeed.java:79`
    /// `double speedLimit = currentLane.getLane().getSpeed().floatValue();`
    /// 读的是**可变字段**（`entity/Lane.java:27 private Float speed`），
    /// 而协议侧 `ChangeEdgeState.java:31` 的 `lane.getLane().setSpeed(maxSpeed)`
    /// 写的正是同一字段 ⇒ 原版「写」与「动力学读」同源。
    ///
    /// **修前缺陷**：本函数曾只读 `net.roads[..].lanes[..].speed`（XML 静态值），
    /// 从不查覆盖层 ⇒ `setLaneSpeedLimit` 写进去的值对车辆速度**零影响**
    /// （M3 期末实测：写 `2.0` 后 180 个速度样本均值逐位不变、180/180 超限）。
    ///
    /// **默认路径零成本**：`LaneOverlay::speed_limit` 自带 `is_empty()` 快路径
    /// （`lane_state.rs:82-84`），空表直接返回 `default` ⇒ 不做 map 查找。
    /// 这是 G1 逐字节不变的前提。
    ///
    /// **VSL 语义（2026-11-25 实测 + 源码核实）**：限速写的是**按车型共享**的
    /// `VehicleType.maxSpeed`（`VehicleInterface.changeVehicleSpeedLimit`），只有
    /// `freeSpeed` 的 `min(车道限速, maxSpeed)` 用到它；跟驰分支的上限走
    /// `maxSpeedCopy`（构造时定值，VSL 不改）。且写入是「进区 apply / 出区 clear」的
    /// 共享开关，多车来回切 → 原版实测 40 km/h 限速下区内仍有 80% 样本超过 11.1 m/s。
    ///
    /// **M1：删掉末尾的 `.min(params.max_speed)`**（共识 §4.2）。原版
    /// `setSingleVehicleMaxSpeed` 写的就是这个共享值且**允许调高**，多一道
    /// `min(XML 常量)` 会让「调高限速」失效。默认构建下 `type_cap` 与
    /// `params.max_speed` 同源（都来自 XML 的 `maxSpeed`）⇒ 该 `.min` 是恒等，
    /// 删除由轨迹 hash（G1）+ 单测 `lane_speed_cap_follows_shared_type_cap` 双背书。
    pub(super) fn lane_speed_cap(&self, edge: i32, lane: i32, params: &VehicleParams) -> f64 {
        let default = self.net.roads.get(&edge)
            .and_then(|r| r.lane(lane))
            .map(|l| l.speed)
            .unwrap_or(30.0);
        // T-309 / TD-48：覆盖层优先，XML 仅作默认值
        let lane_speed = self.lanes.speed_limit(edge, lane, default);
        let type_cap = self.vsl.type_max_speed.get(&params.type_id).copied().unwrap_or(params.max_speed);
        lane_speed.min(type_cap)
    }

    /// VSL 控制区：加速车道所在路段整幅 + 上游 100 m 延伸
    /// （`VehicleInterface.getMergeAreas` + `createUpstreamExtension(..., 100.0)`）。
    fn in_vsl_zone(&self, edge: i32, pos: f64) -> bool {
        if self.vsl.vsl_zone_edges.contains(&edge) {
            return true;
        }
        if let Some(&(_, tail)) = self.vsl.vsl_upstream.iter().find(|&&(e, _)| e == edge) {
            let len = self.net.roads.get(&edge).map(|r| r.length).unwrap_or(0.0);
            return pos >= len - tail;
        }
        false
    }

    /// 复刻 VSL 的「进区 apply / 出区 clear」共享开关。
    ///
    /// 时序依据：RSU 每秒广播一次（`VSL.controlPeriodSeconds=1.0`，apply 只在收到广播时发生），
    /// 而 `OBUAppLayer.checkAndClearExpiredVsl` 挂在 10 Hz 的 BSM 定时器上（clear 机会是
    /// apply 的 10 倍）。这个不对称正是原版「限速只有约 20% 时间真正生效」的原因。
    pub(super) fn update_vsl_switch(&mut self) {
        // `None` = 从未提交目标（原版 `targetSpeedLimitKmh == null`）；`Some(0.0)` 是**合法目标**。
        let Some(target_kmh) = self.vsl.rsu_speed_limit_kmh else {
            return;
        };
        let limit_ms = target_kmh / 3.6;
        // 只借 keys 做字典序遍历，不每步克隆全部 id String（TD-185 / 批次 124）；
        // 真正需要落表 `vsl_latched` 的 id 才在 insert 时克隆。
        let mut ids: Vec<&str> = self.vehicles.keys().map(String::as_str).collect();
        ids.sort_unstable();
        // clear：每步（10 Hz）检查已在区外的车
        let mut clears: Vec<i32> = Vec::new();
        for id in &ids {
            let Some(v) = self.vehicles.get(*id) else { continue };
            if self.vsl.vsl_latched.get(*id).copied().unwrap_or(false) && !self.in_vsl_zone(v.edge, v.pos) {
                clears.push(v.params.type_id);
                self.vsl.vsl_latched.insert((*id).to_string(), false);
            }
        }
        for t in clears {
            if let Some(base) = self.vsl.type_base_max_speed.get(&t) {
                self.vsl.type_max_speed.insert(t, *base);
            }
        }
        // apply：整秒（1 Hz）检查刚进入区的车
        if (self.time_step / self.dt).round() as i64 != 0 {
            return;
        }
        let mut applies: Vec<i32> = Vec::new();
        for id in &ids {
            let Some(v) = self.vehicles.get(*id) else { continue };
            if !self.vsl.vsl_latched.get(*id).copied().unwrap_or(false) && self.in_vsl_zone(v.edge, v.pos) {
                applies.push(v.params.type_id);
                self.vsl.vsl_latched.insert((*id).to_string(), true);
            }
        }
        for t in applies {
            self.vsl.type_max_speed.insert(t, limit_ms);
        }
        // 广播记账（批次 91 / TD-152）：原版 `updateAndBroadcastVsl:122-131` **只在 1 s 广播相位**
        // 写 `lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`；提交本身不置位
        // ⇒ 训练侧「RSU 已广播本次限速 / 广播时间已推进」的自检有真实观测意义。
        self.vsl.rsu_has_broadcast = true;
        self.vsl.rsu_last_broadcast_kmh = Some(target_kmh);
        self.vsl.last_broadcast_time = self.current_time();
    }

    /// BSM 发射：RSU 圆内每步一条（docs/06：BSM 10 Hz，迟到 >0.1 s 丢弃；headless 不模拟丢包）
    ///
    /// 入参 `ids` = 本步 `update_vehicles` 产出的有序车队快照（同一步显式传值，
    /// TD-199 / 批次 129；**不读 `self.step_ids` 字段**）。
    pub(super) fn emit_bsms(&mut self, ids: &[String]) {
        let rsu = match self.net.rsu.clone() {
            Some(r) if r.enabled => r,
            _ => return,
        };
        let now = self.current_time();
        // 直接复用 `update_vehicles` 已按字典序收集好的有序快照（批次 117 / TD-183）：
        // 不再每步克隆 + 排序全部 `vehicles` keys；只有落在 RSU 圆内、真要入缓存的
        // 车才克隆一次 id 进 `Bsm.vehicle_id`。已驶出（本步被移除）的 id 按 get 跳过，
        // 与旧实现只遍历在网车同序等价。
        for id in ids {
            let Some(sample) = self.vehicle_sample(id) else { continue };
            let (x, y) = sample.x_y();
            let veh = sample.vehicle;
            let (speed, accel) = (veh.speed, veh.accel);
            let dx = x - rsu.x;
            let dy = y - rsu.y;
            if dx * dx + dy * dy <= rsu.radius * rsu.radius {
                // 航向 = 本车所在路段折线的纵向角（`geom::segment_longitudinal_radian`）。
                // 这在单段直线上与真实位移方向一致；多段折线在段交界处是**段角**而非位移角
                // （原版 `VehicleDto.setCurrentPoint` 用相邻帧坐标差 ⇒ 位移角）。
                // 本路网 5 条路全为单段直线 ⇒ 两口径不可判别（U1）；连接器内没有形状点，
                // 按首段方向兜底（U2）。见 `geom.rs::segment_longitudinal_radian` 的 U1/U2 注记。
                let heading = sample.heading_radian();
                self.vsl.next_bsm_seq += 1;
                self.vsl.bsms.push_back(Bsm {
                    sequence: self.vsl.next_bsm_seq,
                    vehicle_id: id.clone(),
                    generation_time: now,
                    receive_time: now,
                    x,
                    y,
                    speed_ms: speed,
                    vx: speed * heading.cos(),
                    vy: speed * heading.sin(),
                    heading,
                    accel,
                });
            }
        }
        self.trim_bsms();
    }

    pub fn bsms_after(&self, after: u64) -> Vec<&Bsm> {
        self.vsl.bsms.iter().filter(|b| b.sequence > after).collect()
    }

    /// 已发出的最后一条 BSM 序号（原版 `lastSequence`）；用于 `getRsuReceivedBsms` 的游标校验。
    ///
    /// 读面与写面（[`Self::emit_bsms`] 自增、[`Self::trim_bsms`] 淘汰后改 `bsm_first_seq`）
    /// 同在本文件（TD-177）。
    pub fn last_bsm_sequence(&self) -> u64 {
        self.vsl.next_bsm_seq
    }

    /// 仍可读取的最早 BSM 序号（原版 `firstAvailableSequence`；空缓存时 = `lastSequence + 1`）。
    pub fn first_available_bsm_sequence(&self) -> u64 {
        self.vsl.bsm_first_seq
    }

    /// 按上限淘汰最旧的 BSM（原版 RSU 缓存 100000 条，docs/06）。
    fn trim_bsms(&mut self) {
        if self.vsl.bsms.len() <= BSM_CAP {
            return;
        }
        let drop = self.vsl.bsms.len() - BSM_CAP;
        self.vsl.bsms.drain(..drop);
        if let Some(first) = self.vsl.bsms.front() {
            self.vsl.bsm_first_seq = first.sequence;
        }
    }

    /// 提交 VSL 目标限速（**只记目标，不记账广播**——原版 `RSUAppLayer.java:104-112` 只写
    /// `targetSpeedLimitKmh`，广播记账发生在 1 s 相位的 `updateAndBroadcastVsl:122-131`）。
    pub fn set_rsu_speed_limit(&mut self, kmh: f64) {
        self.vsl.rsu_speed_limit_kmh = Some(kmh);
    }

    /// 是否有 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）：无区时 `setRsuSpeedLimit` 必须失败。
    pub fn has_vsl_zone(&self) -> bool {
        !self.vsl.vsl_zone_edges.is_empty() || !self.vsl.vsl_upstream.is_empty()
    }

    /// 读 RSU 状态快照（[`RsuStatus`]）：目标是否已提交 / 目标值 / 是否已广播 /
    /// 上次广播值 / 上次广播时刻。
    ///
    /// `has_target` 用 `Option::is_some`（原版 `targetSpeedLimitKmh != null`）——`0 km/h` 是
    /// **合法目标**，不能像旧实现那样用 `> 0.0` 当「未提交」。
    pub fn rsu_status(&self) -> RsuStatus {
        RsuStatus {
            has_target: self.vsl.rsu_speed_limit_kmh.is_some(),
            target_kmh: self.vsl.rsu_speed_limit_kmh.unwrap_or(0.0),
            has_broadcast: self.vsl.rsu_has_broadcast,
            last_broadcast_kmh: self.vsl.rsu_last_broadcast_kmh.unwrap_or(0.0),
            last_broadcast_time: self.vsl.last_broadcast_time,
        }
    }

    /// 按车型共享的速度上限（**`maxSpeed` 属性的唯一读取口**）。
    ///
    /// 源码依据 `VehicleType.getMaxSpeed`：原版 `VehicleValueRetrieval` 的 `maxSpeed` 分支读的是
    /// **共享可变**的 `VehicleType.maxSpeed`（VSL 与 `setSingleVehicleMaxSpeed` 写同一张表），
    /// 不是逐车副本。表里没有该车型时返回 `None`，调用方回落到车型 XML 常量。
    pub fn type_max_speed(&self, type_id: i32) -> Option<f64> {
        self.vsl.type_max_speed.get(&type_id).copied()
    }

    /// 写按车型共享的速度上限（`setSingleVehicleMaxSpeed` / `setMultipleVehiclesMaxSpeed`
    /// 的**唯一写入口**，对应原版 `VehicleType.setMaxSpeed`）。**不返回旧值**：生产两处调用
    /// 均丢弃返回值（TD-25），需要旧值时用 [`Self::type_max_speed`] 先读。
    ///
    /// 副作用与原版一致：该车型**所有**车一起变；下一次 VSL「出区 clear」会用
    /// `type_base_max_speed` 覆盖回 XML 原值。只做表读写，不改动力学路径。
    pub fn set_type_max_speed(&mut self, type_id: i32, v: f64) {
        self.vsl.type_max_speed.insert(type_id, v);
    }
    /// 测试夹具：把 `messages` 整体灌成 BSM 缓存，并由缓冲区**派生**两个游标
    /// （TD-213 / T-138A）。
    ///
    /// - 非空：`next_bsm_seq`（已发出的最后一条序号）= 尾条序号，
    ///   `bsm_first_seq`（仍可读的最早序号）= 首条序号 ⇒ 生产不变量
    ///   `bsm_first_seq == bsms[0].sequence` 由本方法维护，夹具不再手写。
    /// - 空：`next_bsm_seq = 0`、`bsm_first_seq = 1`（= `lastSequence + 1`，与 `Default` 一致）。
    ///
    /// 生产路径不写本缓冲区：BSM 只由 [`Simulator::emit_bsms`] 追加、[`Simulator::trim_bsms`]
    /// 淘汰。`pub(crate)` 且 `#[cfg(test)]`：协议层生产代码没有灌缓存的入口。
    #[cfg(test)]
    pub(crate) fn seed_bsms(&mut self, messages: impl IntoIterator<Item = Bsm>) {
        self.vsl.bsms = messages.into_iter().collect();
        self.vsl.next_bsm_seq = self.vsl.bsms.back().map(|b| b.sequence).unwrap_or(0);
        self.vsl.bsm_first_seq = self
            .vsl
            .bsms
            .front()
            .map(|b| b.sequence)
            .unwrap_or(self.vsl.next_bsm_seq + 1);
    }

    /// 直接设定 BSM 游标对 `(lastSequence, firstAvailableSequence)`（**仅协议层淘汰模拟用**）。
    ///
    /// 唯一的调用点是 `src/server.rs::bsm_attribute_validation_and_empty_buffer_fields`：
    /// 空缓存上造 `firstAvailableSequence = 5 / lastSequence = 10` 的**不可达**观测态来判别
    /// `truncated` 口径（无需真灌满 10 万条）。其余夹具请用 [`Simulator::seed_bsms`] 让游标
    /// 从缓冲区派生。
    /// 语义与两个字段同义：`next_bsm_seq` = 已发出的最后一条序号、`bsm_first_seq` = 仍可读的最早序号。
    #[cfg(test)]
    pub(crate) fn set_bsm_seq_cursor(&mut self, next_seq: u64, first_seq: u64) {
        self.vsl.next_bsm_seq = next_seq;
        self.vsl.bsm_first_seq = first_seq;
    }
}

/// 验证用测试：`trim_bsms` 的**超容淘汰路径**（TD-173）+ `build_vsl_zone` 的
/// **上游 100 m 截断**（TD-174）。
///
/// 不写「恰满边界」的夹具：`bsms.len() == BSM_CAP` 时把 `<=` 改成 `<` 是**等价变异**
/// （生产不变量 `bsms` 非空 ⇒ `bsm_first_seq == bsms[0].sequence` 成立时，变异写回的正是原值），
/// 只有用 [`Simulator::set_bsm_seq_cursor`] 造不一致游标的**不可达**状态才能杀它 ——
/// 那就把不可达状态固化成了契约（`SPEC.md` §3 已定前提 8）。
#[cfg(test)]
mod tests {
    use super::{Simulator, VslControl, BSM_CAP};
    use crate::network::{CarInput, ConnKind, Connector, LaneInfo, Network, Road, VehicleType};
    use crate::sim::{Bsm, Landing, VehicleParams};

    fn bsm(sequence: u64) -> Bsm {
        Bsm {
            sequence,
            vehicle_id: String::new(),
            generation_time: 0.0,
            receive_time: 0.0,
            x: 0.0,
            y: 0.0,
            speed_ms: 0.0,
            vx: 0.0,
            vy: 0.0,
            heading: 0.0,
            accel: 0.0,
        }
    }

    /// 合成路：沿 +x 的直线段（`points` 长 = `len`，几何长口径同值），车道 `1..=lanes`、
    /// `node_id = 0`。
    fn road(edge: i32, len: f64, lanes: usize) -> Road {
        let lane_numbers: Vec<i32> = (1..=lanes as i32).collect();
        let lane_infos: Vec<LaneInfo> = lane_numbers
            .iter()
            .map(|&no| LaneInfo {
                no,
                width: 3.5,
                speed: 30.0,
                acceleration: false,
                solid_left: Vec::new(),
                solid_right: Vec::new(),
                node_id: 0,
            })
            .collect();
        Road {
            edge,
            length: len,
            lane_num: lanes,
            width: 3.5 * lanes as f64,
            points: vec![(0.0, 0.0), (len, 0.0)],
            lane_widths: vec![3.5; lanes],
            lane_numbers,
            lanes: lane_infos,
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// 与 `src/sim.rs` 的 `straight_road_t102` 同形：`lanes` 条 3.5 m 车道、`lanes` 表留空
    /// （`lane_speed_cap` 走「车道限速缺省 30」分支）—— T-112B 从 `sim.rs` 迁来的 4 条 VSL
    /// 契约测试的夹具随行，保持与原夹具逐字段一致。
    fn straight_road(edge: i32, len: f64, lanes: usize) -> Road {
        Road {
            edge,
            length: len,
            lane_num: lanes,
            width: 3.5 * lanes as f64,
            points: vec![(0.0, 0.0), (len, 0.0)],
            lane_widths: vec![3.5; lanes],
            lane_numbers: (1..=lanes as i32).collect(),
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// 合成路网：一条直线路 + 一条投放需求源（同 `sim.rs::straight_net` 夹具）。
    fn straight_net(edge: i32, len: f64, lanes: usize, volume: f64) -> Network {
        let mut net = Network::default();
        net.roads.insert(edge, straight_road(edge, len, lanes));
        net.car_inputs.push(CarInput {
            road_no: edge,
            start_time: 0.0,
            end_time: 10.0,
            volume,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net.edge_order = vec![edge];
        net
    }

    /// 合成网（TD-174）：路段 1（长 300 m）→ 连接器 → 路段 2（车道 2 是加速车道 ⇒
    /// 路段 2 进 `vsl_zone_edges`，其上游路段 1 进 `vsl_upstream`）。
    ///
    /// `car_inputs` 只带一条 `volume = 0` 的源：让 `type_max_speed` 表里有默认车型
    /// （id 3、`max_speed = 33.33`），同时不投放任何自然车。
    fn vsl_upstream_net() -> Network {
        vsl_upstream_net_with_len(300.0)
    }

    /// 同 [`vsl_upstream_net`]，上游路段 1 的长度可调（短路段判别 `min(100, len)` 的下界）。
    fn vsl_upstream_net_with_len(upstream_len: f64) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, road(1, upstream_len, 2));
        let mut r2 = road(2, 200.0, 2);
        r2.lanes[1].acceleration = true;
        net.roads.insert(2, r2);
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 10.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net
    }

    /// **超一条（`len == BSM_CAP + 1`）⇒ 淘汰最旧一条、游标推进到新的 `bsms[0]`**（TD-173）。
    ///
    /// 这是 `trim_bsms` 淘汰路径唯一的边界样本（既有测试**零覆盖**该路径）。
    /// 夹具只经测试专用 [`Simulator::seed_bsms`] 灌缓冲（`1..=CAP+1`）：游标由缓冲区派生
    /// （`first = bsms[0].sequence = 1`），生产不变量由 `seed_bsms` 维护。
    ///
    /// 可失败性：`drop = CAP - len` ⇒ usize 下溢 panic（本轮实测：编译不报、运行 panic ⇒ 红）；
    /// 漏写 `bsm_first_seq` ⇒ 游标停在 1 ⇒ 红。
    #[test]
    fn trim_bsms_drops_oldest_when_over_capacity() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        sim.seed_bsms((1..=BSM_CAP as u64 + 1).map(bsm));
        sim.trim_bsms();
        let buf = sim.bsms_after(0);
        assert_eq!(buf.len(), BSM_CAP, "超一条 ⇒ 恰好淘汰一条");
        assert_eq!(buf.first().map(|b| b.sequence), Some(2), "淘汰的是最旧的 1 号");
        assert_eq!(sim.first_available_bsm_sequence(), 2, "游标推进到新的最早序号");
    }

    /// **TD-174**：`build_vsl_zone` 的上游延伸是 `tail = 100.0.min(路段长)`（源码语义
    /// `createUpstreamExtension(..., 100.0)`）。
    ///
    /// 夹具：上游路段 1 长 300 m > 100 ⇒ 期望 `vsl_upstream == [(1, 100.0)]`；
    /// 活输出判别：车停在路段 1 的 `pos = 150`（距末端 150 m > 100 ⇒ **区外**）且提交了
    /// 60 km/h 的 RSU 目标，跑满 1 s 后 `type_max_speed` 仍须是默认上限 `33.33`。
    ///
    /// 可失败性（实测）：`min` → `max` ⇒ `tail = 300.0` ⇒ `vsl_upstream == [(1, 300.0)]`
    /// （第一条断言红）且 `pos = 150` 被判进区 ⇒ `type_max_speed` 掉到 `60/3.6 = 16.666…`
    /// （第二条断言红）。
    #[test]
    fn build_vsl_zone_tail_is_capped_at_100m() {
        let type_id = VehicleType::default().id;
        let mut sim = Simulator::new(vsl_upstream_net(), 0.1);
        assert_eq!(sim.vsl.vsl_zone_edges, vec![2], "路段 2 有加速车道 ⇒ 是控制区");
        assert_eq!(
            sim.vsl.vsl_upstream,
            vec![(1, 100.0)],
            "上游延伸 = min(100, 路段 1 长 300) = 100.0（max 口径会给 300.0）"
        );
        sim.set_rsu_speed_limit(60.0);
        sim.insert_external_vehicle("far", &VehicleParams::default(), Landing::on_road(1, 1, 150.0));
        // 冻结速度：1 s 相位（10 步）里不得前驶 50 m 以上跨进区内，判别点只落在 tail 上。
        sim.vehicles.get_mut("far").expect("刚插入的车必须在网").speed = 0.0;
        for _ in 0..10 {
            sim.step();
        }
        assert_eq!(
            sim.type_max_speed(type_id),
            Some(33.33),
            "区外车不得被限速（max 口径下 pos=150 已在『区内』⇒ 16.666…）"
        );
    }

    /// **TD-174 下界（期末四轴 Falsify 补）**：短上游路段（`len = 50 < 100`）⇒ `tail = min(100, 50) = 50`。
    ///
    /// 判别点：把 `min` 丢掉（`tail = 100.0` 常量）时既有 3 条 vsl 测试**全绿**（夹具固定
    /// len=300 只锁上限侧）；本用例断言 `vsl_upstream == [(1, 50.0)]` 并锁连接器相位车的
    /// 区界：`in_vsl_zone(1, -25.0)` 在 tail=50 时 `50-50=0 > -25` ⇒ **区外**；变异 tail=100
    /// 时 `50-100=-50 <= -25` ⇒ 误判**区内**（连接器内车会被 latch 上 VSL 限速）。
    #[test]
    fn build_vsl_zone_tail_is_clamped_to_a_short_upstream_road() {
        let sim = Simulator::new(vsl_upstream_net_with_len(50.0), 0.1);
        assert_eq!(sim.vsl.vsl_upstream, vec![(1, 50.0)], "上游延伸 = min(100, 路段 1 长 50) = 50.0");
        assert!(sim.in_vsl_zone(1, 0.0), "路段 1 起点距末端 50 m = tail ⇒ 区内（含边界）");
        assert!(!sim.in_vsl_zone(1, -25.0), "连接器相位车（距末端 75 m > 50）⇒ 区外；tail=100 常量会误判区内");
    }

    /// **TD-174 阳性对照**：同一合成网、同一 60 km/h 目标，车停在路段 1 的 `pos = 250`
    /// （距末端 50 m < 100 ⇒ **区内**）⇒ 1 s 广播相位内被限到 `60 / 3.6 = 16.666… m/s`。
    ///
    /// 作用：锁住上一条「区外不限速」不是空断言（若 apply 链路根本不生效，本条红）。
    /// `min`→`max` 下本条仍绿（两种口径下 `pos = 250` 都在区内）⇒ 判别力全在上一条。
    #[test]
    fn build_vsl_zone_limits_vehicle_inside_the_upstream_tail() {
        let type_id = VehicleType::default().id;
        let mut sim = Simulator::new(vsl_upstream_net(), 0.1);
        sim.set_rsu_speed_limit(60.0);
        sim.insert_external_vehicle("near", &VehicleParams::default(), Landing::on_road(1, 1, 250.0));
        sim.vehicles.get_mut("near").expect("刚插入的车必须在网").speed = 0.0;
        for _ in 0..10 {
            sim.step();
        }
        let expected_ms = 60.0 / 3.6; // 60 km/h 手算成 m/s = 16.666…
        assert_eq!(
            sim.type_max_speed(type_id),
            Some(expected_ms),
            "区内车被 VSL 限到 16.666… m/s（60/3.6）"
        );
    }

    /// **批次 90 / TD-151**：BSM 必须带全原版 11 项属性（`ReceivedBsmRecord.java:14`），
    /// 且 `hypot(vx,vy) == speedMs`（本实现 vx/vy 由链速 × 车道纵向角派生）。
    #[test]
    fn bsm_carries_source_attribute_set() {
        let mut net = straight_net(1, 300.0, 1, 0.0);
        net.rsu = Some(crate::network::Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 1.0e9,
            road_no: 1,
            enabled: true,
        });
        let mut sim = Simulator::new(net, 0.1);
        assert!(sim.try_spawn(0, 1), "前置：投放应成功");
        sim.step();
        let b = sim.vsl.bsms.back().expect("step 后应至少有一条 BSM");
        assert!(b.speed_ms > 0.0, "BSM speed 应 > 0，实得 {}", b.speed_ms);
        assert!(
            (b.vx.hypot(b.vy) - b.speed_ms).abs() < 1e-9,
            "vx/vy 必须与 speedMs 自洽：hypot={} speed={}",
            b.vx.hypot(b.vy),
            b.speed_ms
        );
        assert!(b.heading.is_finite(), "heading 必须有限");
        assert!(b.accel.is_finite(), "accel 必须有限");
        assert_eq!(sim.last_bsm_sequence(), b.sequence);
        assert_eq!(sim.first_available_bsm_sequence(), 1);
    }

    /// **TD-167 / T-111A**：`VslControl` 的构造与复位由它自己持有 —— `Default` 的 12 个取值
    /// 必须与搬移前 `sim.rs` 构造字面量**逐项相同**，`Simulator::reset()` 后 8 个有状态字段送回默认。
    ///
    /// 期望值来源：搬移前 `Simulator::new_with_config` 的 12 行构造字面量（本用例已把它整块
    /// 变成 `VslControl::default()`），以及 `Simulator::reset` 的 8 行逐字段清（T-111A 由
    /// `VslControl::reset` 复用同一默认值；T-112D 起 `Simulator::reset` 改为重建式
    /// `*self = Self::new_with_config(..)`，同样经 `VslControl::default()` ⇒ 复位仍回默认）。字段语义见
    /// `src/sim/vsl.rs` 的 `struct VslControl` 注释。另 4 个派生字段（`vsl_zone_edges` /
    /// `vsl_upstream` / `type_max_speed` / `type_base_max_speed`）由 `build_vsl_zone()` 重建，
    /// 故 `reset()` 后只断言 8 个有状态字段回到默认，不断言派生字段（它们在 `reset()` 内已归零、
    /// 随后由 `build_vsl_zone()` 填回）。
    ///
    /// 可失败性（实测）：把 `VslControl::default()` 的 `bsm_first_seq` 改成 `0`（或在 `reset()`
    /// 里显式把该字段写回 `0`）⇒ 本用例红；另把 `reset()` 改回只清 8 个有状态字段之外的部分
    /// 字段（漏 `vsl_latched`）⇒ 本用例红（构造侧 unaffected、复位侧被抓）。
    #[test]
    fn vsl_control_default_equals_a_fresh_round() {
        // ---- 1) 12 个字段的默认值（逐项对照搬移前的构造字面量）----
        let d = VslControl::default();
        assert_eq!(d.rsu_speed_limit_kmh, None, "从未提交目标（`Some(0.0)` 是合法目标，不是默认）");
        assert!(!d.rsu_has_broadcast, "未广播过");
        assert_eq!(d.rsu_last_broadcast_kmh, None, "上一次广播值：未广播即 None");
        assert_eq!(d.last_broadcast_time, 0.0, "上一次广播时刻归零");
        assert!(d.bsms.is_empty(), "BSM 缓存空");
        assert_eq!(d.next_bsm_seq, 0, "已发出条数 0");
        assert_eq!(
            d.bsm_first_seq, 1,
            "空缓存时仍可读取的最早序号是 1（不是 0：`firstAvailableSequence = lastSequence + 1`）"
        );
        assert!(d.vsl_zone_edges.is_empty(), "控制区路段表由 `build_vsl_zone()` 推导");
        assert!(d.vsl_upstream.is_empty(), "上游延伸表同理");
        assert!(d.type_max_speed.is_empty(), "按车型共享上限表由 `build_vsl_zone()` 填");
        assert!(d.type_base_max_speed.is_empty(), "车型原始上限表同理");
        assert!(d.vsl_latched.is_empty(), "latch 表空");

        // ---- 2) 造一个「跑过几步 + 提交过 VSL + 发过 BSM + latch 过」的脏回合 ----
        let mut net = straight_net(1, 300.0, 1, 0.0);
        net.rsu = Some(crate::network::Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 1.0e9,
            road_no: 1,
            enabled: true,
        });
        let mut sim = Simulator::new(net, 0.1);
        // 本合成网无加速车道 ⇒ 手工声明 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）
        sim.vsl.vsl_zone_edges = vec![1];
        assert!(sim.try_spawn(0, 1), "前置：投放应成功");
        sim.set_rsu_speed_limit(40.0);
        // 第 10 步跨整秒 ⇒ 广播记账 + apply 相位 latch 住区内的车
        for _ in 0..10 {
            sim.step();
        }
        // 前置断言：脏回合确实把 8 个有状态字段都推离了默认值（否则下面的断言无意义）
        assert!(sim.vsl.next_bsm_seq > 0, "前置：应已发出 BSM");
        assert!(!sim.vsl.bsms.is_empty(), "前置：BSM 缓存非空");
        assert_eq!(sim.vsl.rsu_speed_limit_kmh, Some(40.0), "前置：目标已提交");
        assert!(sim.vsl.rsu_has_broadcast, "前置：整秒相位应已记账广播");
        assert_eq!(sim.vsl.rsu_last_broadcast_kmh, Some(40.0), "前置：广播值已记");
        assert!(sim.vsl.last_broadcast_time > 0.0, "前置：广播时刻已推进");
        assert!(!sim.vsl.vsl_latched.is_empty(), "前置：区内车应已 latch 住 VSL 限速");

        // ---- 3) `reset()` 后 8 个有状态字段回到 `VslControl::default()` ----
        sim.reset();
        assert!(sim.vsl.bsms.is_empty(), "reset 后 BSM 缓存必须清空");
        assert_eq!(sim.vsl.next_bsm_seq, 0, "reset 后已发出条数归零");
        assert_eq!(sim.vsl.bsm_first_seq, 1, "reset 后首可读序号回到 1（不是 0）");
        assert_eq!(sim.vsl.rsu_speed_limit_kmh, None, "reset 后目标必须清空");
        assert!(!sim.vsl.rsu_has_broadcast, "reset 后广播标志必须清");
        assert_eq!(sim.vsl.rsu_last_broadcast_kmh, None, "reset 后上次广播值必须清");
        assert_eq!(sim.vsl.last_broadcast_time, 0.0, "reset 后广播时刻归零");
        assert!(
            sim.vsl.vsl_latched.is_empty(),
            "reset 后 latch 表必须清空：漏清会让第 2 回合沿用第 1 回合的 VSL 限速（M1 回归）"
        );
    }

    /// **批次 91 / TD-152**：`setRsuSpeedLimit` 只记目标，广播记账延到 1 s 相位（源码
    /// `RSUAppLayer.java:104-112` 只写 `targetSpeedLimitKmh`；`:122-131` 在周期任务里写
    /// `lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`），且 `0 km/h` 是**合法目标**。
    #[test]
    fn rsu_speed_limit_broadcast_is_deferred_to_whole_second_phase() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        // 本网没有加速车道 ⇒ 手工声明 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）
        sim.vsl.vsl_zone_edges = vec![1];
        assert_eq!(sim.rsu_status().has_target, false, "前置：未提交时 hasTarget=false");

        sim.set_rsu_speed_limit(60.0);
        let st = sim.rsu_status();
        assert!(st.has_target && (st.target_kmh - 60.0).abs() < 1e-12, "目标必须立即记下");
        assert!(
            !st.has_broadcast && st.last_broadcast_kmh == 0.0 && st.last_broadcast_time == 0.0,
            "提交本身**不得**置广播记账"
        );

        // 前 9 步（0.1–0.9 s）不得广播
        for _ in 0..9 {
            sim.step();
        }
        assert_eq!(sim.rsu_status().has_broadcast, false, "0.9 s 时仍未到广播相位");
        // 第 10 步跨整秒 ⇒ 广播记账
        sim.step();
        let st = sim.rsu_status();
        assert!(st.has_broadcast, "整秒相位必须广播");
        assert!(
            (st.last_broadcast_kmh - 60.0).abs() < 1e-12,
            "lastBroadcast 应为 60，实得 {}",
            st.last_broadcast_kmh
        );
        assert!(
            (st.last_broadcast_time - 1.0).abs() < 1e-9,
            "lastBroadcastTime 应为 1.0，实得 {}",
            st.last_broadcast_time
        );

        // 0 km/h 是合法目标（不是「未提交」）
        sim.set_rsu_speed_limit(0.0);
        let st = sim.rsu_status();
        assert!(st.has_target, "0 km/h 必须仍是「已提交」");
        assert_eq!(st.target_kmh, 0.0);

        // reset 清空目标与广播记账
        sim.reset();
        let st = sim.rsu_status();
        assert!(
            !st.has_target
                && st.target_kmh == 0.0
                && !st.has_broadcast
                && st.last_broadcast_kmh == 0.0
                && st.last_broadcast_time == 0.0,
            "reset 后 RSU 状态必须回到未提交"
        );
    }

    /// **TD-169**：`rsu_status()` 的读面是**具名字段**（[`RsuStatus`]），不是 5 元组。
    ///
    /// 为什么要有这条：5 元组的第 0 位 `has_target` 与第 2 位 `has_broadcast` **都是 `bool`**，
    /// 位置解构写反时类型检查照样通过 ⇒ `legacy_api` 的 `hasBroadcast` 会被静默错标。
    /// 断言口径 = 逐字段钉死源码态：提交 `Some(0.0)` 后跑过 1 s 相位，五个字段各有期望值，
    /// 且「已提交、未广播」这一中间态让两个 `bool` 取**相反值**（交换赋值即红）。
    #[test]
    fn rsu_status_struct_fields_follow_the_source_state() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        // 本网没有加速车道 ⇒ 手工声明 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）
        sim.vsl.vsl_zone_edges = vec![1];

        // 初始：未提交 / 未广播
        let st = sim.rsu_status();
        assert!(!st.has_target, "未提交时 hasTarget=false");
        assert_eq!(st.target_kmh, 0.0, "未提交时目标值取 0.0");
        assert!(!st.has_broadcast, "未广播时 hasBroadcast=false");
        assert_eq!(st.last_broadcast_kmh, 0.0, "未广播时广播值取 0.0");
        assert_eq!(st.last_broadcast_time, 0.0, "未广播时广播时刻取 0.0");

        // 提交 `Some(0.0)`：0 km/h 是**合法目标**（`RSUAppLayer.java:104-112`），且不置广播记账
        sim.set_rsu_speed_limit(0.0);
        let st = sim.rsu_status();
        assert!(st.has_target, "提交后 hasTarget=true（0 km/h 仍是合法目标）");
        assert_eq!(st.target_kmh, 0.0, "目标值逐位等于提交值");
        assert!(!st.has_broadcast, "提交本身不得置广播记账（TD-152）");
        assert_eq!(st.last_broadcast_kmh, 0.0, "未广播时广播值取 0.0");
        assert_eq!(st.last_broadcast_time, 0.0, "未广播时广播时刻取 0.0");

        // 跑过 1 s 相位（10 步 × 0.1 s）⇒ 广播记账（`updateAndBroadcastVsl:122-131`）
        for _ in 0..10 {
            sim.step();
        }
        let st = sim.rsu_status();
        assert!(st.has_target, "广播后目标仍在");
        assert_eq!(st.target_kmh, 0.0, "广播不改目标值");
        assert!(st.has_broadcast, "整秒相位后 hasBroadcast=true");
        assert_eq!(st.last_broadcast_kmh, 0.0, "上次广播值 = 目标 0.0");
        assert!(
            (st.last_broadcast_time - 1.0).abs() < 1e-9,
            "广播时刻应为 1.0，实得 {}",
            st.last_broadcast_time
        );
    }
}
