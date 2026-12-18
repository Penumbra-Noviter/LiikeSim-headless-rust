//! 车辆实体类型（批次 134 / T-134B，TD-207 自 `src/sim.rs` 整块搬入）。
//!
//! 本模块承接「实体」概念：`VehicleParams` / `LaneChange` / `Conn` / `Landing` /
//! `RouteEdge` / `SpawnHold` / `Vehicle` / `Bsm` 及其私有几何 helper
//! （`extrapolate_back` / `interpolate`）。`src/sim.rs` 只留 `mod vehicle;` 与 `pub use`
//! 重导出，既有 `crate::sim::{Vehicle, …}` 路径零改名。
//!
//! **搬移边界**：常量（`ZIP_*` / `GREEN_LOOKAHEAD_SECONDS` / `DEFAULT_ENTRY_*` 等）、
//! `BirthArgs`（编排侧差异入参）、`lcg` 与 `OBSTACLE_RNG_SEED` 留在 `sim.rs`；
//! `DEFAULT_SIM_SEED` / `parse_seed` 在 `sim/config.rs`（T-134A）。

use std::collections::BTreeMap;

use crate::geom::{lane_center_offset, seg_normal};
use crate::network::{Connector, Network, Road, VehicleType};

/// 车辆动力学参数（来自路网 XML <vehicleProperty>，默认取家用小轿车真实值）
#[derive(Debug, Clone, Copy)]
pub struct VehicleParams {
    /// 车型 id（VSL 写的是按车型共享的 VehicleType.maxSpeed，需要按此分组）
    pub type_id: i32,
    pub max_speed: f64,
    pub norm_speed: f64,
    pub desired_speed: f64,
    pub max_accel: f64,
    /// 舒适加速度（XML normAccel，自由流加速用）
    pub norm_accel: f64,
    pub max_decel: f64,
    /// 舒适减速度（XML normDecel）
    pub norm_decel: f64,
    pub emergency_decel: f64,
    pub length: f64,
    pub width: f64,
    pub min_gap: f64,
    pub tau: f64,
    pub load_obu: bool,
}

impl Default for VehicleParams {
    fn default() -> Self {
        Self::from_type(&VehicleType::default())
    }
}

impl VehicleParams {
    /// 从 XML 车型构造（docs/04 §3.5 真实样例值）。
    pub fn from_type(t: &VehicleType) -> Self {
        Self {
            type_id: t.id,
            max_speed: t.max_speed,
            norm_speed: t.norm_speed,
            desired_speed: t.desired_speed,
            max_accel: t.max_accel,
            norm_accel: t.norm_accel,
            max_decel: t.max_decel,
            norm_decel: t.norm_decel,
            emergency_decel: t.emergency_decel,
            length: t.length,
            width: t.width,
            min_gap: t.min_gap,
            tau: t.tau,
            load_obu: t.load_obu,
        }
    }
}

/// 换道进行中的状态（LC2013：横向偏移随时间推进，期间占用两条车道）。
#[derive(Debug, Clone, Copy)]
pub struct LaneChange {
    pub target: i32,
    /// 换道已执行时间（秒）
    pub exec_time: f64,
    /// 当前横向偏移（米）
    pub offset: f64,
}

/// 车辆当前所处的**节点连接器相位**（原版 `VehicleDto.isTransfer` + `transferPos`）。
///
/// 原版把跨节点过程建模成一段真实物理空间：车辆离开上游路段时 `travelPos` 归零、
/// 以 `transferPos ∈ [0, len]` 在连接器上推进、加入节点的 `intersectionVehicleNum` 车表，
/// 直到 `transferPos` 走满 `len` 才落到下游车道。本实现此前把整段压缩成一次跳跃
/// （`new_pos = d - remaining - conn_len`，负里程表示还在连接器里），缺少：
/// ① 连接器上「同一连接器的前车」这条约束（原版 `findPredVehicle` 的 transfer 分支只
///    比较**同一个** `nextConnection` 上的车，因此 3-2→4-2 与 3-3→4-2 两股车在连接器里
///    互不可见，只在合流点由 zipper 仲裁）；② 连接器入口的准入判定。
/// 这里把两件缺失信息显式记下来。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conn {
    pub from_edge: i32,
    pub from_lane: i32,
    pub to_edge: i32,
    pub to_lane: i32,
    /// 连接器长度（米）
    pub len: f64,
}

/// 车辆落位（外部投放 / 移动共用的**唯一**落位口径）。
///
/// 两种相位的表达方式与 [`Vehicle`] 的既有约定一致（见 `Vehicle::pos` 文档）：
/// * 路段上：`conn: None`，`pos` = 沿车道里程；
/// * 连接器上：`conn: Some`，`pos = progress - conn.len`（**负数**），与 `update_vehicles`
///   的 transfer 相位同口径 ⇒ 车辆下一步从连接器进度继续推进。
#[derive(Debug, Clone, Copy)]
pub struct Landing {
    pub edge: i32,
    pub lane: i32,
    pub pos: f64,
    pub conn: Option<Conn>,
}

impl Landing {
    /// 路段上的落位。`pos` **不夹**到 `[0, 路段长]`：原版 `addVehicle`/`moveVehicleToXY`
    /// 都不校验范围（越界车由下一步自行「驶出」，实测量到过 `position=290` 的车）。
    pub fn on_road(edge: i32, lane: i32, pos: f64) -> Self {
        Self { edge, lane, pos, conn: None }
    }

    /// 连接器上的落位（`progress` 是沿走廊的里程，夹在 `[0, conn.length]`）。
    ///
    /// **实际值域：`conn.is_some() ⇒ pos ∈ [-conn.length, 0.0]`** —— 上界是 `0.0`，**不是**
    /// 严格负。`progress >= conn.length` 时 `progress.min(conn.length) - conn.length == 0.0`，
    /// 而 `conn` 仍是 `Some` ⇒ **端点与下游车道起点重合**。也就是说本函数**不满足**
    /// 「`conn.is_some() ⇒ pos < 0`」这条 `sim` 的隐含不变量（[`Vehicle::on_road_phase`] 里
    /// 按该不变量论证过「合取 ≡ `pos >= 0.0`」，那段论证只在 `pos < 0` 那一侧成立）。
    /// 这是**已知的端点重合**、不是笔误：由
    /// `tests::landing_on_connector_endpoint_overlaps_conn_length` 锁成事实。**不要**顺手把
    /// 它改成严格负 —— 台账 TD-101 已判定这条路径在本路网不可达（见下段），改了不改变任何
    /// 可见行为，却会引入「改过但无法验证」的假安全感；真要改，先证明默认路径逐字节不变（G1）。
    ///
    /// **本路网为何走不到**：唯一生产调用方是 `landing_at_xy`（`vehicle_api.rs`），它**先试
    /// 车道**（`geom::project_to_lane`）、未命中才试连接器（`geom::project_to_connector`，反解
    /// 时已把 `progress` 夹到 `[0, length]`）。能落进夹紧区的位置带宽度 = 走廊几何长 − 声明
    /// `length`。实测本路网 9 条连接器只有 2 条为正：**`2/2→3/2` +0.000454 m**（最大）、
    /// **`3/2→4/2` +0.000173 m**（次大），其余 7 条为负（−0.001073 … −1.040456 m）。
    /// 0.000454 m ≪ 车道半宽 **1.75 m** ⇒ 那 0.000454 m 走廊尾巴整段落在**下游车道带内**
    /// ⇒ 车道分支先命中 ⇒ 「`pos = 0.0` 且 `conn = Some`」在本路网不可达。
    ///
    /// **什么时候会被触发（换路网前必须复核本条）**：`network.rs` 的 `connector` /
    /// `rdConnector` 分支对缺 `length` 属性落 `0.0`（`attr_f64(&attrs, "length").unwrap_or(0.0)`）
    /// ⇒ `progress.min(0.0) - 0.0 == 0.0`，此时任何 `progress >= 0.0` 的落位直接进端点重合。
    /// 上面两条余量是按**当前** `runs/highM_decoded.xml` 复算的，换路网须重算。
    pub fn on_connector(conn: &Connector, progress: f64) -> Self {
        Self {
            edge: conn.to_edge,
            lane: conn.to_lane,
            pos: progress.min(conn.length) - conn.length,
            conn: Some(Conn {
                from_edge: conn.from_edge,
                from_lane: conn.from_lane,
                to_edge: conn.to_edge,
                to_lane: conn.to_lane,
                len: conn.length,
            }),
        }
    }
}

/// `routeEdgeId` 字段的三态（原版 `VehicleDto.routeEdgeId` 是可变字段）。
///
/// 用枚举而非 `Option<i32>`：`Some(-1)` 与 `None` 语义完全不同
/// （前者是「计划命中但目标不可达」，后者是「从未被计划改写过」），
/// 用一个 `Option` 兼两义会让「无值」与「计划耗尽」混淆（技术债 TD-27）。
///
/// 与 `Option<i32>` 相比还有一处**能力**差异：`Planned(-1)` 与 `Exhausted` 现在可区分
/// （旧口径下两者都是 `Some(-1)`）。前者是「计划表明确把目标边登记成 `-1`」，
/// 后者是「计划命中当前边、但计划表里没有这一条」；协议出口两者都给 `-1`，语义不同。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RouteEdge {
    /// 从未被 `route_map` 改写过（协议口径回落到计划命中/自然终点边）
    #[default]
    Unset,
    /// 计划命中当前边，但计划里的目标边不可达（协议出口为 `-1`）
    Exhausted,
    /// 计划命中，值为目标边
    Planned(i32),
}

/// 「启动保持期」的**来源判别 + 剩余步数**（TD-120：把原先由一个 `u8` 字段兼任的两类语义
/// 折进一个枚举，让读点不再靠猜）。
///
/// 原版对**全体车**施加同一保持期机理（`PedestrianYieldAdvisorImpl.java:43-50` 的
/// `clearFrameCount < 5` 时返回当前速度），但两类车的**初值来源**不同：
/// - [`SpawnHold::NaturalSpawn`]：自然投放车（`try_spawn` / 直接摆车）取
///   [`SimConfig::spawn_hold_steps`]（默认 = `INJECT_SPAWN_HOLD_STEPS`；
///   `LS_SPAWN_HOLD_STEPS=0` 为显式关闭）。
/// - [`SpawnHold::Injected`]：外部协议注入车（`add_vehicle` 等）硬编码
///   `INJECT_SPAWN_HOLD_STEPS`。
///
/// 判别位只回答「这辆车属于哪一类」，**不改变保持期机理本身**：两类车共用
/// `update_vehicles` 的同一条保持期分支（`steps() > 0` ⇒ 本步**只禁加速、允许减速**，
/// 源码 `VehicleFollower:83-84` 的 `if (cap < nextSpeed)`；`LS_SPAWN_HOLD_FREEZE=1`
/// 可退回旧「速度冻结」语义）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpawnHold {
    /// 自然投放车（含 `road_api` / `signal_api` / `vehicle_api` 的「直接摆车」：
    /// 它们把剩余步数置 0、不进入保持期，但来源仍属自然投放一侧，非协议注入）。
    /// 元组值 = 剩余保持步数。
    NaturalSpawn(u8),
    /// 外部协议注入车（`add_vehicle` 等，硬编码 `INJECT_SPAWN_HOLD_STEPS`）。
    /// 元组值 = 剩余保持步数。
    Injected(u8),
}

impl Default for SpawnHold {
    /// 测试/兜底默认 = 自然投放车、剩余步数 0（不进保持期）。
    fn default() -> Self {
        SpawnHold::NaturalSpawn(0)
    }
}

impl SpawnHold {
    /// 剩余保持步数（两种来源同义，故共用读点）。
    #[inline]
    pub fn steps(self) -> u8 {
        match self {
            SpawnHold::NaturalSpawn(n) | SpawnHold::Injected(n) => n,
        }
    }

    /// 递减剩余保持步数（读点每跑一步保持期调一次）。
    #[inline]
    pub fn decrement(&mut self) {
        match self {
            SpawnHold::NaturalSpawn(n) | SpawnHold::Injected(n) => *n = n.saturating_sub(1),
        }
    }
}

/// 车辆运行时状态
#[derive(Debug, Clone)]
pub struct Vehicle {
    pub id: String,
    pub edge: i32,
    pub lane: i32,
    /// 沿车道的里程（**车中心**）。仍在连接器里时 == `-(conn.len - progress)`，
    /// 即负数表示「距下一路段起点还有多远」，保持 `x_y` / zipper / 跟驰索引的既有口径。
    pub pos: f64,
    /// 正在穿越的连接器；`None` = 在路段上
    pub conn: Option<Conn>,
    /// 进入连接器的仿真时刻（仅 `conn.is_some()` 时有意义；供连接器驻留实验用）
    pub conn_t0: f64,
    pub speed: f64,
    pub accel: f64,
    pub last_speed: f64,
    pub distance: f64,
    pub edge_enter_time: f64,
    /// 剩余路径（**不含**当前路段），`route[0]` 为下一条路
    pub route: Vec<i32>,
    pub params: VehicleParams,
    // ---- LC2013 状态 ----
    pub change: Option<LaneChange>,
    pub left_speed_gain: f64,
    pub left_space_gain: f64,
    pub right_speed_gain: f64,
    pub right_space_gain: f64,
    pub willing: bool,
    pub mandatory: bool,
    // ---- M1 车辆实体族状态（全部默认惰性 ⇒ 默认轨迹零影响，共识 §4.1）----
    /// 本步受控注入的下一步速度（`setSingleVehicleSpeed` / `setSingleVehicleAcceleration`）。
    ///
    /// 语义对齐原版 `controlled` + `nextSpeed`：**只影响下一个物理步**，应用后立即清空。
    /// 生效点见 `update_vehicles` 的速度循环开头（受控车跳过跟驰/自由流/礼让/合流/前视全部分支）。
    pub inject_next_speed: Option<f64>,
    /// 目标车道（`setSingleVehicleTargetLane` / `setMultipleVehiclesTargetLane`）。
    ///
    /// 对齐原版 `finalTargetLaneId`：**永不清空**（原版全仓只有一处写、无任何 reset 点），
    /// 跨路段后仍生效。**换道钩子已接线**（非「待接入」）：生产代码里本字段的唯一读者是
    /// `classify_forced_lc`，由 `lane_change_decisions` → `lc_forced_intent` 在换道决策
    /// 第 1 步调用；无目标时为 `None` ⇒ 默认路径一个字段都不多写、一条判定都不多走。
    pub final_target_lane: Option<i32>,
    /// 路径覆盖计划 `{边 → 该边上的目标边}`（`setSingleVehicleRoute` 的 `routeMap`）。
    /// 默认空 = 不覆盖，随车辆移除/`reset()` 消失。
    pub route_map: BTreeMap<i32, i32>,
    /// `routeEdgeId` 的**字段化状态**（原版 `VehicleDto.routeEdgeId` 是这个可变字段，不是纯函数）。
    ///
    /// 原版只有两处改写它：路径命令命中**当前边**时（`routeMap.get(currentEdgeId)`），以及每次
    /// 驶入新边时（`VehicleManagement.planVehicleNextRouteWhenRunning`：命中 → `routeMap[新边]`，
    /// **未命中 → −1**，见 `spike-orig-online.md` §Q7(a) 实测 edge3/edge4 均为 −1）。
    ///
    /// 因此它**不能**由 `route_map` + `route` 纯函数推出来：跨到无 key 的边时 `route` 里仍带着
    /// 自然续行（原版车辆照常继续行驶，实测 edge3 `nextEdgeId=4` 而 `routeEdgeId=−1`）。
    /// `Unset` = 从未被路径计划改写 ⇒ 属性口径沿用既有实现（`route.last()`，自然车 = 行程终点边）。
    pub route_edge: RouteEdge,
    /// `None` = 从未被路径计划改写 ⇒ 属性口径沿用既有实现（`route.last()`，自然车 = 行程终点边）。
    /// 「保持初速」剩余步数（**复刻原版行为，不是标定项**）。
    ///
    /// 原版对它 `addVehicle` / `addVehicleXY` 注入的车，**前 4 步 `speed` 恒等于注入初速**
    /// （`acceleration` 恒 `0.0`、`lastSpeed` 恒 `初速`），第 5 步才起加速；位置**照常**按当前速度
    /// 推进（不是停住）。`addVehicle` 后 8 步实测序列（`.scratch/td-burndown/evidence/probe-orig.md`
    /// §TD-16）：
    ///
    /// ```text
    /// step1..4: {"acceleration":0.0,"lastSpeed":16.67,"position":81.667→86.668,"speed":16.67}
    /// step5   : {"acceleration":7.0,"lastSpeed":16.67,"position":88.405,"speed":17.37}
    /// ```
    ///
    /// **恒为 4 步**：跨 4 个落位（pos 30/80/100/120）× 6 个车型 × 3 个 `dt`（0.05/0.1/0.2）
    /// 实测全部成立、都恰在第 5 步起步 ⇒ 是**步数**常数，不是时长/距离/标定参数，
    /// 故按源码事实入默认、不开 `LS_*` 开关。
    ///
    /// 生效点：`update_vehicles` 的速度循环（受控一步分支之后）——`> 0` 时本步不加速、只按
    /// 当前速度推进，随后递减。
    ///
    /// **TD-120 拆分**：本字段只承载「**还剩几步保持**」这一个语义，与「**初值来自哪一类**」
    /// （原由同一个 `u8` 字段兼任）合并为 [`Vehicle::spawn_hold`] 的一个枚举，读点据此既知
    /// 还剩几步、也知道来源，不再靠猜。
    pub spawn_hold: SpawnHold,
    /// 原版 `PedestrianYieldAdvisorImpl` 的停稳帧计数；`1..9` 时下一步速度保持为 0。
    /// 按车辆实体跨路段/连接器持续，非标定项，不配置开关。
    pub ped_stopped_frame_count: u8,
    /// 冻结为原地静止障碍（`moveSingleVehicle` / `moveMultipleVehicles` 的 `moved`）。
    ///
    /// **永不复位**（原版 `setMoved(true)` 只在 `moveVehicleToXY` 出现，无任何清除点）：
    /// 冻结车不参与速度计算与位移，但仍留在车道车表里作为后车的前车（静止障碍）。
    pub frozen: bool,
}

impl Vehicle {
    /// 更新原版 `PedestrianYieldAdvisorImpl` 的停稳帧计时器并返回是否保持停驶。
    ///
    /// advisor 在速度落位前读取当前速度：当前速度 `<= 1e-6` 时计数递增，否则清零；
    /// 计数 `1..9` 会让本步 `next_speed` 覆写为零，第 10 帧不再保持。
    #[cfg(test)]
    pub(super) fn update_pedestrian_stop_hold(&mut self) -> bool {
        let (next, hold) = Self::next_pedestrian_stop_hold(self.speed, self.ped_stopped_frame_count);
        self.ped_stopped_frame_count = next;
        hold
    }

    /// [`Self::update_pedestrian_stop_hold`] 的**无克隆**纯计算版：`(新计数, 是否停驶保持)`。
    ///
    /// 速度循环里旧实现为了算这一步而 `v.clone()` 整辆 `Vehicle`（含 `id` / `route` 堆分配）
    /// 每车每步一次（批次 117 / TD-183）。本函数只依赖 `speed` 与当前计数，结果逐位等价。
    pub(super) fn next_pedestrian_stop_hold(speed: f64, count: u8) -> (u8, bool) {
        let next = if speed <= 1.0e-6 { count.saturating_add(1) } else { 0 };
        (next, next > 0 && next < 10)
    }

    /// 该车此刻是否处于**路段相位**（在路段车道上，而不是还挂在上游连接器里）。
    ///
    /// **这是「里程为负 ⇒ 车在连接器相位」这一编码的唯一读出点。** 统计口径
    /// （结果文件的队列参与、`getAllLanesInfo` 的车道统计、`getAllRoadsInfo` 的路段统计、
    /// `timeVehicleAverageSpeed`）一律调它，**不要再写 `v.pos < 0.0` / `v.pos >= 0.0`**——
    /// 那等于让每个消费者各自重推一遍 `sim` 的内部编码。
    ///
    /// 判据是**合取**：结构化答案 `conn.is_none()`（`None` = 在路段上）**且** 里程
    /// `pos >= 0.0`。为什么不能只写 `conn.is_none()`——`addVehicle` 的 `position`
    /// **不校验范围**（原版同，见 [`Landing::on_road`] 与 `vehicle_api::add_vehicle`），
    /// 因此「`conn: None` 且 `pos < 0`」的路段相位车**可达**：实测
    /// `{"vehicleId":"NEG5","vehicleTypeId":3,"edgeId":1,"laneId":1,"position":-5.0}`
    /// ⇒ `添加车辆成功`，随后 `getSingleVehicleInfo` 回 `position: -5.0`（探针与原始输出见
    /// `.scratch/td-burnout/evidence/probe-17.py`）。这类车**当前**被三处统计按「连接器相位」
    /// 剔除（实测该车道 `vehicleNumber` 为 `0`），换成纯 `conn` 判据会把它算进车道统计
    /// ⇒ 协议面静默漂移。合取在 `sim` 现有不变量（`conn.is_some()` ⇒ `pos < 0`）下与
    /// `pos >= 0.0` **逐位等价**，由
    /// `tests::on_road_phase_agrees_with_pos_sign_for_both_phases` 锁住。
    ///
    /// **唯一例外是 NaN**（`NaN < 0.0` 与 `NaN >= 0.0` 都是 `false`）：旧数值判据把 NaN 车
    /// 当路段相位，合取把它剔除。NaN **不可经 socket 进入** `pos`（实测 `position:"NaN"`
    /// ⇒ `position不是数字类型`、`1e400` ⇒ `JSON 解析错误 number out of range`，见
    /// `.scratch/td-burnout/evidence/probe-17-falsify.py`），只有进程内构造才碰得到。
    ///
    /// **上述「只有进程内构造才碰得到」一度是错的（波次 B 审核 F2 实测）**：`pos` 的 NaN
    /// 有一个**非 socket** 的来源 —— 步长 `dt`。旧 `main.rs` 用
    /// `args[i + 1].parse().unwrap_or(0.1)` 读 `--dt`，而 `"NaN".parse::<f64>()` 返回 `Ok(NaN)`
    /// ⇒ `d = speed × NaN = NaN` ⇒ 落地支写出 `pos = NaN, conn = None`，接着本方法把该车
    /// 从车道统计剔除，`getSingleVehicleInfo` 却仍回 `position: 0.0`
    /// ⇒ 协议面「`position: 0.0` 却不在该车道」的矛盾读数（A/B 实测：`--dt 0.1` 该车道
    /// `1 → 1`，`--dt NaN` `1 → 0`）。现在 `dt` 经 [`validate_dt`] 堵在入口
    /// （CLI 的 `--dt` 与 `server::serve` 走同一道），该来源重新不可达；
    /// **残留的进程内构造路径**（测试直接摆 `pos = NaN`）仍按本例外处理，故合取保留。
    ///
    /// **语义边界**：本方法只回答「在不在路段相位」，**不回答**「连接器进度是多少」。
    /// 需要负里程**数值**的地方（[`Self::x_y`] 的向后外推、结果文件里连接器取段方向的兜底）
    /// 仍旧直接读 `pos`——那里的负值是位移量，不是相位标记，混用会让几何算错。
    pub fn on_road_phase(&self) -> bool {
        self.conn.is_none() && self.pos >= 0.0
    }

    /// 车辆当前坐标。
    ///
    /// **`pos < 0` 的语义**：车辆还停在上游连接器里（`update_vehicles` 的跨节点推进把
    /// 「已越过路段末端但未走完连接器」记成负里程）。此前这里直接 `clamp(0.0, ..)`，
    /// 把整条连接器上的车都画在路段起点，导致：
    /// ① 轨迹里看不出合流点的排队位置（原版停工位在「路段末端之后 3–6 m」，本实现全堆在
    ///   路段起点）；② `tools/flow_compare.py` 按几何分类时这些车落到下游路段，
    ///   RSU 圈内（edges 2–3）的停车统计整块丢失。
    /// 现改为沿路段首段方向**向后外推**，让连接器上的车落在真实位置附近。
    pub fn x_y(&self, net: &Network) -> (f64, f64) {
        match net.roads.get(&self.edge) {
            Some(road) => {
                if self.pos < 0.0 {
                    return extrapolate_back(road, -self.pos, self.lane);
                }
                interpolate(road, self.pos.clamp(0.0, road.length), self.lane)
            }
            None => (0.0, 0.0),
        }
    }

    // ---- M1 命令层写入口（TD-29）----
    //
    // 这 5 个字段此前被 `src/vehicle_api.rs` 的命令层**裸赋值**直接写，`reset()` 的清理项
    // 靠人工登记，历史上因此造成过真实的**跨回合污染**（第 1 回合 `setRsuSpeedLimit` 设的
    // 状态污染第 2 回合）。这里把命令层的写入点收成方法，语义与原裸赋值**逐字节等价**：
    // 只写字段，不改任何字段的读取方式与生命周期。
    //
    // **只封装命令层**：`sim.rs` 内核动力学段的字段直读/直写（跨边 `route_edge`、
    // `update_vehicles` 里清 `inject_next_speed` 等）保持原样 —— 那是内核实现细节，
    // 把 4700 行文件全面 setter 化会让 diff 与 G1 复核面失控。

    /// 设置「下一帧生效的速度」（`setSingleVehicleSpeed` / `setMultipleVehiclesSpeed`
    /// 及两条加速度命令的写入点）。
    ///
    /// 源码依据 `ChangeVehicleState.setVehicleSpeed` / `setVehicleAcceleration`：
    /// 置 `controlled` + `nextSpeed`，由内核在下一步施加并立即清空（见
    /// `update_vehicles` 的受控分支）。`0.0` 是合法的目标速度，不等于「取消控制」。
    pub fn set_inject_speed(&mut self, v: f64) {
        self.inject_next_speed = Some(v);
    }

    /// 设置目标车道（`setSingleVehicleTargetLane` / `setMultipleVehiclesTargetLane` 的写入点）。
    ///
    /// 源码依据 `ChangeVehicleState.setTargetLane`：写 `finalTargetLaneId`，
    /// **永不清空**（原版全仓只有一处写、无任何 reset 点），跨路段后仍生效。
    /// `None` 表示「无目标车道」，与「第 0 车道」不同——车道号从 1 起。
    pub fn set_final_target_lane(&mut self, lane: Option<i32>) {
        self.final_target_lane = lane;
    }

    /// 设置路径计划 `{边 → 该边上的目标边}`（`setSingleVehicleRoute` /
    /// `setMultipleVehiclesRoute` 的写入点，原版 `routeMap`）。
    ///
    /// 源码依据 `ChangeVehicleState.setSingleVehicleRoute`：只写 `routeMap`，真正生效在
    /// `planVehicleNextRouteWhenRunning`（每次驶入新边时重算）。命令层写完本方法后紧接
    /// 调 `Simulator::refresh_route` 做一次即时重算。
    ///
    /// **不触碰 `route_edge`**：实测（`spike-orig-online.md` §Q7(b)）先 `setRoute('1 2')`
    /// 使 `routeEdgeId` 4→2，再 `setRoute('3 4')`（map 无当前边 key）后 `routeEdgeId`
    /// **仍为 2**——写 plan 不重置该字段。空 map 合法（= 无覆盖计划）。
    pub fn set_route_plan(&mut self, map: BTreeMap<i32, i32>) {
        self.route_map = map;
    }

    /// 设置 `route_edge` 三态标记（内核 `refresh_route` / 跨边重算的写入点）。
    ///
    /// 源码依据 `VehicleDto.routeEdgeId` 是**可变字段**而非纯函数：原版只有两处改写它——
    /// 路径命令命中当前边时（`routeMap.get(currentEdgeId)`），以及每次驶入新边时
    /// （命中 → `routeMap[新边]`，**未命中 → −1**，见 `spike-orig-online.md` §Q7(a)）。
    ///
    /// 三态（`RouteEdge` 枚举，TD-27 起取代旧的 `Option<i32>`）：
    /// [`RouteEdge::Planned`] = 命中计划、值为目标边；[`RouteEdge::Exhausted`] = 跨到
    /// 计划无 key 的边（协议出口 `-1`）；[`RouteEdge::Unset`] = 从未被路径计划改写
    /// （属性口径回落到计划命中/自然终点边）。
    ///
    /// 注意 `Planned(-1)` 与 `Exhausted` 的**协议出口同为 `-1`**：枚举的区分只服务
    /// 状态层可读性，不改协议数值。
    pub fn set_route_edge(&mut self, e: RouteEdge) {
        self.route_edge = e;
    }

    /// 冻结为原地静止障碍（`moveSingleVehicle` / `moveMultipleVehicles` 落位后的写入点）。
    ///
    /// 源码依据 `ChangeVehicleState.moveVehicleToXY`：`setMoved(true)` 全仓唯一写入点就是
    /// 这里，且**没有任何清除点** ⇒ 此后该车**不再位移**，但仍留在车道车表里当**静止障碍**
    /// （后车会为它减速，且能被穿过）。
    ///
    /// **速度语义按 T-719 实测**：冻结车仍**接受**速度写入（`inject_next_speed` 会在下一步被
    /// 消费、`speed`/`last_speed`/`accel` 随之刷新），只是**位置永不动**——不是「跳过一切计算」。
    /// 本方法只负责置位，不消费注入、不清 `speed`（实测落位后 `speed` 保持原值）。
    ///
    /// 语义是**幂等置位**（不是计数）：重复调用不改变任何不变式。
    pub fn freeze(&mut self) {
        self.frozen = true;
    }
}

/// 从路段起点沿首段方向**向后**外推 `back` 米（用于连接器内的车）。
///
/// 唯一的调用点是 [`Vehicle::x_y`]：`pos < 0` 表示车还停在上游连接器里（跨节点推进把
/// 「已越过路段末端但未走完连接器」记成负里程），其语义与存在理由见那里的文档。
/// 外推取 `points[0] → points[1]` 的单位方向 `(ux, uy)`，沿 **−u** 退 `back` 米，再沿
/// 法向 `n = (-uy, ux)` 加车道偏移（法向与 [`interpolate`] / [`crate::geom::lane_point_at`]
/// 同向 = 车道号增大侧）。
///
/// TD-35：方向/法向算术改由 [`crate::geom::seg_normal`] 提供（本函数原先自带一份
/// 逐位同算术的副本：手算 `dx/seg_len` 后取法向的两个分量），两处不再存在漂移可能。
///
/// 退化：几何点 < 2 → 首点（无点则 `(0, 0)`）；首段零长或非有限（`seg_normal` 返回 `None`）
/// → 首点。零长一侧与原自算版本的 `seg_len <= 1e-9` 回退**同值**；非有限段（长度溢出成
/// `inf`）是委托后**唯一**的行为差异——旧代码在此走 `inf/inf = NaN`，现回退首点。
pub(super) fn extrapolate_back(road: &Road, back: f64, lane: i32) -> (f64, f64) {
    let points = &road.points;
    if points.len() < 2 {
        return (points.first().map(|p| p.0).unwrap_or(0.0), points.first().map(|p| p.1).unwrap_or(0.0));
    }
    let (ax, ay) = points[0];
    let Some((_, nx, ny)) = seg_normal(points[0], points[1]) else {
        return (ax, ay);
    };
    // 单位方向 = 法向顺时针转 90°（`n = (-uy, ux)` 的逆），故 `u = (ny, -nx)`。
    let (ux, uy) = (ny, -nx);
    let offset = lane_center_offset(road, lane);
    (ax - ux * back + nx * offset, ay - uy * back + ny * offset)
}

/// 在道路几何折线上插值车道中心点坐标——[`crate::geom::lane_point_at`] 的**薄封装**。
///
/// T-713 / TD-31：本函数原先自带一份「里程 → 车道中心点」实现（逐段累计里程 + `is_last`
/// 强制末段命中 + 自带法向计算），与 `geom::lane_point_at` 并行维护。现统一到 `geom`
/// （全库唯一实现点），本函数只保留**退化几何兜底**（无几何点 / 无可用段）。
///
/// 记录在案的唯一口径差异：旧实现的 `is_last` 判据是「段终点 == 折线末点」的**值相等**，
/// 末点坐标中途重现时（`(0,0),(10,0),(20,0),(10,0)` 这类回折）会提前命中，超长 `pos`
/// 于是沿**早段**外推——与真末段方向可能相反（T-713 诊断实测差 20 m、法向反号）。现按
/// 真末段外推。真实路网 5 条路全是单段折线 ⇒ 该差异不出现（G1 逐字节不变）。
///
/// 退化：几何点 < 2 或无可用段（全零长）→ 路段首点（无点则 `(0, 0)`）。
pub(super) fn interpolate(road: &Road, pos: f64, lane: i32) -> (f64, f64) {
    crate::geom::lane_point_at(road, lane, pos).unwrap_or_else(|| {
        (
            road.points.first().map(|p| p.0).unwrap_or(0.0),
            road.points.first().map(|p| p.1).unwrap_or(0.0),
        )
    })
}

/// RSU 收到的 BSM（字段集对齐原版 `ReceivedBsmRecord.java:14` 的 11 项属性，
/// 批次 90 / TD-151：`vx/vy/heading/accel` 由纵向链条派生，见 [`Self::emit_bsms`] 的注释）。
#[derive(Debug, Clone)]
pub struct Bsm {
    pub sequence: u64,
    pub vehicle_id: String,
    pub generation_time: f64,
    pub receive_time: f64,
    pub x: f64,
    pub y: f64,
    /// 纵向链速（原版是位移差分 `hypot(Δx,Δy)/dt`，本实现取链速——已知差异 #65）
    pub speed_ms: f64,
    /// 速度矢量 x 分量（`speed·cos(heading)`；heading 是**本车道纵向角**的近似，见 `emit_bsms`）
    pub vx: f64,
    /// 速度矢量 y 分量
    pub vy: f64,
    /// 航向角（弧度，`atan2(dy_seg, dx_seg)`，路段折线方向）
    pub heading: f64,
    /// 车辆加速度（`Vehicle::accel`，与 `getAllVehiclesInfo` 的 `acceleration` 同源）
    pub accel: f64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::test_support::*;
    use crate::sim::Simulator;

    include!("tests/vehicle.rs");
}
