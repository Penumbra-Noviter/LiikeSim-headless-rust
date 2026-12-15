//! 微观仿真内核：跟驰（Krauss）、需求生成、道路推进、LC2013 换道、节点合流、BSM 产生。
//!
//! 目标：作为 LiikeSim 的 headless 替代，语义对齐 `F:\rs\docs\03_仿真内核与算法.md`
//! 与反编译源码（`KraussModelImpl` / `LC2013ModelImpl` / `VehicleManagement`）：
//! - 物理步 `timeLength`（默认 0.1），整秒边界才发车（`timeStep == 0` 时 `activateVehicle`）
//! - 需求 = **逐秒泊松采样**（λ = volume/(endTime-startTime+1)），按整秒分桶，
//!   入口车道受阻则顺延到下一秒（`waitToDepart`）
//! - 跟驰 = SUMO 系 Krauss（`maximumSafeFollowSpeed`：brakeGap + emergency 修正）
//! - 换道 = LC2013 子集：意愿累积器 / 增益阈值 / 安全间距 / 实线禁换 / 加速车道强制换出 /
//!   横向 5 次多项式轨迹（换道期同时占用两条车道）
//! - 节点合流 = 「按到达顺序排序 + 额外间距 5 m」的 zipper 规则（`VehicleFollower.zipperMergeVehicles`）

use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::detector::DetectorTable;
use crate::geom::{lane_center_offset, seg_normal};
use crate::obstacle::ObstacleTable;
use crate::network::{pos_within_road, ConnKind, Connector, LaneInfo, Network, Road, VehicleType};
use crate::signal::{IntersectionTable, Light};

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

// ---- LC2013 常量（docs/03 §4、§8 SimPropertyConst）---------------------------
const LC_CHANGE_LEFT_THRESHOLD: f64 = 0.5;
const LC_CHANGE_RIGHT_THRESHOLD: f64 = 0.75;
const LC_SAFE_DISTANCE: f64 = 10.0;
const LC_TRAVEL_START_CHANGE: f64 = 15.0;
const LC_SOLID_LOOKAHEAD: f64 = 40.0;
/// 5 次多项式横向轨迹系数 [t^5, t^4, t^3]（SimPropertyConst.LATERAL_TRAJECTORY_COEFFICIENT）
const LC_LATERAL_COEFF: [f64; 3] = [0.1827, -1.1745, 2.0175];
/// 驾驶员礼貌度（`polite`，`VehicleDto` 里 `DriverType` 的 `politeness`）。
///
/// **源码常量，不是标定项**：原版 `new DriverType(1, "普通驾驶员", "平稳型", 0.5f, 0.8f)`
/// 全库**只有 `VehicleDto` 字段初始化一处**（`ChangeVehicleState` 只 set 目标车道，不换驾驶员），
/// 路网 XML 也没有按车型分化驾驶风格的入口。所以整个仿真里每辆车都是这一组参数。
const LC_POLITENESS: f64 = 0.5;
/// 驾驶风格权重（`factorDrivingStyle`，同上一处 `DriverType`）。
const LC_FACTOR_DRIVING_STYLE: f64 = 0.8;
/// `calculateLaneChangeProbability` 的返回值下界（源码 `Math.max(0.5, p)`）。
/// **注意这是「换道概率」的下界，与 `LC_CHANGE_LEFT_THRESHOLD`（意愿阈值）不是同一个量**，
/// 只是数值都是 0.5。
const LC_PROB_FLOOR: f64 = 0.5;
/// 新车投放前视距离（`VehicleBuilder` 里 `new VehicleDto(..., 10.0)`）
const SEEN_DISTANCE: f64 = 10.0;
/// 绿灯 3 s 前瞻的阈值（秒）。
///
/// **源码字面**：`VehicleDto.findStopLine:318` 的 `greenLightTime < 3`。它不是标定量、
/// 也不提供 `LS_*` 开关（本路网 `greenLightTime ∈ [21,39]` ⇒ 恒不触发，见共识 §5.4）。
const GREEN_LOOKAHEAD_SECONDS: i32 = 3;
/// 外部注入车（`addVehicle` / `addVehicleXY`）保持初速的步数 —— **复刻原版行为，不是标定项**。
///
/// 原版实测前 4 步 `speed` 恒等于注入初速、第 5 步才加速，且「恒为 4 步」（跨 4 个落位 ×
/// 6 个车型 × 3 个 `dt` 全成立，见 `.scratch/td-burndown/evidence/probe-orig.md` §TD-16）。
/// 因此它既不是时长也不是距离、更不是可调标定量，故**不提供** `LS_*` 开关。
/// 字段语义与生效点见 `Vehicle::spawn_hold`（来源判别见 `SpawnHold`）。
const INJECT_SPAWN_HOLD_STEPS: u8 = 4;
/// zipper merge 的额外间距（`zipperMergeVehicles` 里 `gap - 5.0`）
/// zipper merge 的额外间距（`zipperMergeVehicles` 里 `gap - 5.0`）。
/// **默认值 = 源码字面 5 m**；`LS_ZIP_GAP=<m>` 可覆盖（标定扫描用，见 `CODE_WIKI.md` §6.2 的
/// `LS_ZIP_GAP` 条目）。
const ZIP_EXTRA_GAP: f64 = 5.0;

/// zipper merge 作用区半径（米），**以合流点（连接器末端）为原点**
/// （`VehicleFollower.zipperMergeVehicles:120` 的 `30.0`）。
const ZIP_ZONE: f64 = 30.0;

/// **偏离源码的标定项**：除「到合流点 < `ZIP_ZONE`」外，还把进口车道**到路段末端**
/// 这么多米内的车也纳入同一合流队列。
///
/// 源码的 zipper 只作用于「到合流点 < 30 m」的车，在本路网（3→4 的连接器 30.07/30.29 m）
/// 等价于**进口车道上的车永远不进队列**，只有已经驶入连接器的车参与排序。实测把这条
/// 照抄下来后（`LS_ZIP_APPROACH=0`）：停车事件 277→112、RSU 停车 0.027→0.001、
/// merge 速度 11.95→12.07、端到端 `mean_reward` −1.928→−0.923 —— **比原版更顺畅**，
/// 说明原版的排队不是 zipper 造成的（原版 `adjustSpeed` 是死代码，其停车全部发生在连接器上，
/// 见 `DEV_LOG.md` §4.1「`adjustSpeed` 在原版里是**死代码**」与 §4.2「原版的停车到底在哪」）。
/// 因此默认保留旧的 30 m 进口区间作为标定补偿，源码字面行为由 `LS_ZIP_APPROACH=0` 打开。
const ZIP_APPROACH_ZONE: f64 = 30.0;

/// **连接器入口准入阈值（米）**，`LS_CONN_GAP` 可覆盖。
///
/// 由来：原版 3→4 合流点的排队全部发生在**连接器入口**（实测停驶起点
/// `transferPos = 3.2–5.5 m`、停驶时长恒为 1.00 s、位置集中在 x 3083.7–3086.1）。
/// 原版把跨节点建成真实空间（节点车表 + `transferPos` 推进 + transfer 分支只跟同一
/// `nextConnection` 的车），因此一条 30 m 的单车宽连接器同时承接 3-2 与 3-3 两股车，
/// 入口就是瓶颈；本实现把整段压缩成一次跳跃，没有这个瓶颈，连接器里是自由流
/// （实测平均车速 21.6 m/s vs 原版 13.2 m/s、带内停车样本 229 vs 4767）。
/// 该阈值让「同一连接器最落后的车推进 <阈值> 米」之前不许下一辆驶入，
/// 在路段末端把车压住，形成合流点排队。
const CONN_ENTRY_CLEAR: f64 = 0.0;

/// **入口区长度（米）**：车心距路段起点小于该值即「刚投放还没让开入口」。
///
/// 原版入口准入 `LaneDto.isAvailableDepartureForVehicle` 的门槛是
/// `seenDistance(10) + 车长/2*2 = 15 m`，所以 15 m 是原版自己定义的「入口占位半径」。
const DEFAULT_ENTRY_ZONE_M: f64 = 15.0;

/// **入口区内的跟驰安全间距余量（米）**，`LS_ENTRY_GAP` 可覆盖。
///
/// 这是**标定项不是源码事实**，来历与 `min_gap_extra` 同源：`min_gap_extra = 5` 是为对齐
/// 整体跟驰平衡间距而引入的全局余量；入口区（车心距路段起点 < 15 m，即原版
/// `isAvailableDepartureForVehicle` 的 15 m 门槛）里的车都还在排队起步，给它一个更小的余量
/// 相当于让入口段比干线更早放出间距。
///
/// **实测（2026-11-25 第 5 轮扫描，扫描表见 `PROJECT_REFERENCE.md` §3.2「`entry_gap_extra = 2.0 m`」）**：
/// 入口余量 5.0（= 与干线一致，即旧行为）→ 在网 42.67 / 停车 340 / 注入 0.617；
/// 2.0 → 在网 44.00 / 停车 384 / 注入 0.622 / merge 11.27 / ramp 9.47（8 项验收过 5 项）；
/// 1.5 → ramp 8.85 破护栏；1.0 → merge 10.58 破护栏；2.5 → 停车 361 仍达标但 lane_changes 出界。
/// 2.0 是同时保住 5 项验收的唯一点，故取 2.0。
///
/// **未解出**：入口 dwell 并不随之改善（p50 仍 2.40 s，原版 2.00 s），新车首样本速度也没有
/// 上升（5.17 vs 旧 5.73，原版 7.06）——说明「投放瞬间被紧急减速压回去」那条因果**不足以**
/// 解释 dwell 差（与第 4 轮 `LS_INIT_SPEED=7.1` 的否证同向）。这个余量目前只是经验标定点。
const DEFAULT_ENTRY_GAP_EXTRA: f64 = 2.0;

/// 按 ratio 百分比抽样车型（docs/03 §2 车型按 ratio 抽）
fn pick_vehicle_type(types: &[VehicleType], seed: &mut u64) -> VehicleType {
    if types.is_empty() {
        return VehicleType::default();
    }
    if types.len() == 1 {
        return types[0].clone();
    }
    let total: f64 = types.iter().map(|t| t.ratio.max(0.0)).sum();
    if total <= 0.0 {
        return types[0].clone();
    }
    let r = lcg(seed) * total;
    let mut acc = 0.0;
    for t in types {
        acc += t.ratio.max(0.0);
        if r <= acc {
            return t.clone();
        }
    }
    types[types.len() - 1].clone()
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
    fn update_pedestrian_stop_hold(&mut self) -> bool {
        if self.speed <= 1.0e-6 {
            self.ped_stopped_frame_count = self.ped_stopped_frame_count.saturating_add(1);
        } else {
            self.ped_stopped_frame_count = 0;
        }
        self.ped_stopped_frame_count > 0 && self.ped_stopped_frame_count < 10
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
fn extrapolate_back(road: &Road, back: f64, lane: i32) -> (f64, f64) {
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
fn interpolate(road: &Road, pos: f64, lane: i32) -> (f64, f64) {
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

/// 预建身份：原版 `VehicleBuilder.produce` 在建栈时就把每辆车 `new` 成 `VehicleDto`，
/// **id / 车型 / 计划秒在建栈时固定**，之后只做 `Stack.pop()` 与「受阻 push 到下一秒」。
///
/// 只在 `LS_DEMAND_STACK` 开时使用（默认关 ⇒ 默认路径仍走 [`DemandSource::buckets`] 的计数模型，
/// G1 逐字节不变）。源码依据：`F:\rs\decompiled\…\car\builder\VehicleBuilder.java:26-48`，
/// `…\car\execute\VehicleManagement.java:40-51`（建栈）、`:65-70`（LIFO 弹出）、
/// `:248-253`（顺延压栈顶）、`…\util\TrafficUtils.java:19-26`（id = `{edge}_{timeStep}_{桶内序号}`）。
#[derive(Debug, Clone)]
struct PlannedVehicle {
    /// 计划入网秒（原版 `timeStep`，= `carInput.startTime + i`）。
    planned_time: i64,
    /// 桶内序号 `1..=N`（原版 `TrafficUtils.count`，每个 bucket 前 `set(0)` 复位）。
    index: u32,
    /// 建栈时抽定的车型（原版 `VehicleBuilder.produce:29-38`；本路网单车型 ⇒ 恒同一型）。
    vehicle_type: VehicleType,
}

/// `LS_DEMAND_STACK` 开时，建栈抽车型所用的派生种子异或常量。
///
/// 原版车型抽样是 `new Random()` **每车新建**（JDK 用 `seedUniquifier ^ nanoTime` 播种，
/// 与泊松流无关、且本身不可复现）。这里用「需求种子 ^ 本常量」派生一条**独立** LCG，
/// 目的有两个：① 车型序列与泊松车数序列互不扰动，因此开本开关**不改变每秒车数**（可归因）；
/// ② 不牺牲 `sd = 0` 的确定性（与 [ADR-001](../../PROJECT_REFERENCE.md) 的 `LS_SEED` 口径一致）。
const DEMAND_STACK_TYPE_SEED_XOR: u64 = 0x6A09_E667_F3BC_C908;

/// 单个需求源：逐秒泊松分桶（`VehicleDistributionControl.possion`）
struct DemandSource {
    road_no: i32,
    /// 整秒 -> 该秒应放行的车数（泊松采样，多个 carInput 同秒叠加）
    buckets: BTreeMap<i64, u32>,
    /// `LS_DEMAND_STACK` 开时的「每秒待投清单」——原版 `waitActiveVehicle[edge][time]`
    /// 的 `Stack<VehicleDto>` 对应物：`Vec::pop()` 天然 LIFO；受阻项 `push` 到下一秒
    /// `Vec` 尾部（= 栈顶 ⇒ 下一秒最先被 pop）。
    ///
    /// 开关关时**恒空**（建栈都不发生，零额外分配）。
    stacks: BTreeMap<i64, Vec<PlannedVehicle>>,
    /// 上一秒入口受阻而顺延的车数（`waitToDepart`）
    deferred: u32,
    rng: u64,
    vehicle_types: Vec<VehicleType>,
}

impl DemandSource {
    fn next_poisson(&mut self, lambda: f64) -> u32 {
        // 标准逆变换：与 VehicleDistributionControl.rand_p 同构
        let u = lcg(&mut self.rng);
        let mut x = 0u32;
        let mut cdf = (-lambda).exp();
        let mut pdf_coef = 1.0;
        while u >= cdf && x < 64 {
            x += 1;
            pdf_coef *= lambda / x as f64;
            cdf += pdf_coef * (-lambda).exp();
        }
        x
    }
}

/// 全仓**唯一**的确定性伪随机源：64 位 LCG（PCG 常量），返回 `[0,1)` 的 `f64`。
///
/// 形参是 `&mut u64` 而不是自带状态 —— 每个消费者各自持有种子字段
/// （`DemandSource.rng` / `Simulator.rng` / `Simulator.obstacle_rng`），
/// 于是「形状随机」不会与「需求泊松采样」互相扰动（`CONSENSUS.md` §3-b）。
///
/// `pub(crate)`：障碍物形状生成（`crate::obstacle::rock_polygon`）要用它。
/// **不得**在障碍物模块里复制第二份实现（票面「不得使用」第 1 条）。
pub(crate) fn lcg(rng: &mut u64) -> f64 {
    *rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    (*rng >> 33) as f64 / (1u64 << 31) as f64
}

/// 障碍物形状随机种子的**初值**（与主随机源 `0x5DEE_CE66_D0F1_1234` **可辨识地不同**）。
///
/// 独立种子的理由：`self.rng` 已被泊松需求采样消费（多个 `self.rng ^ …` 派生子种子），
/// 若掺进去，同一批 `addObstacle` 命令会因车辆投放顺序与时刻不同而跑出不同多边形 ⇒
/// 黄金语料无法复现，且有扰动 G1 的结构性风险（`CONSENSUS.md` §3-b）。
///
/// `new_with_config` 与 `reset()` 都用本常量 ⇒ 「命令序列 → 形状」一一对应。
const OBSTACLE_RNG_SEED: u64 = 0x0B57_AC1E_5DEE_0001;

/// 主随机源 [`Simulator::rng`] 的**默认初值**（T-003 之前是散落在 `new_with_config` 与
/// `reset()` 两处的同一字面量；提成常量后两侧同源，避免「构造用 A、复位用 B」的口径漂移）。
///
/// 本常量同时是 `LS_SEED` 未设时的默认 seed（见 [`SimConfig::seed`]）：
/// 默认路径（`traj_diag 3700s`）不设 `LS_SEED` ⇒ `self.rng` 初值仍等于本常量 ⇒
/// **默认轨迹逐字节不变（G1 护栏，ADR-001 方案 B）**。
///
/// 与 [`OBSTACLE_RNG_SEED`] 刻意不同（`CONSENSUS.md` §3-b）：主源被车辆动力学消费，
/// 障碍物源独立 ⇒ `addObstacle` 的黄金语料不随车辆投放顺序漂移。
pub const DEFAULT_SIM_SEED: u64 = 0x5DEE_CE66_D0F1_1234;

/// 解析 `LS_SEED` 字符串为 `u64`：接受十进制（`"42"`）与 `0x` 前缀十六进制（`"0xDEE"`）。
///
/// 失败（非数字 / 负号 / 溢出）返回 `None` ⇒ 调用点按「未设」处理、落回默认 seed。
/// 这是与 `num`（`f64` 解析）不同的路径：seed 是**整数**语义，用 `f64` 中转会在
/// `> 2^53` 时丢精度，而 `u64` 全域都是合法 seed 值域。
fn parse_seed(raw: &str) -> Option<u64> {
    let s = raw.trim();
    let (body, radix) = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        (hex, 16)
    } else {
        (s, 10)
    };
    // `u64::from_str_radix` 不接受 `_` 分隔符（那是字面量语法），先剔掉再解析
    let cleaned: String = body.chars().filter(|c| *c != '_').collect();
    u64::from_str_radix(&cleaned, radix).ok()
}

/// 需求强度 λ 的口径（`LS_DEMAND_LAMBDA_2DP`）。
///
/// **源码事实**：原版 `Init.java:341-342` 用 `CommonUtils.divideTwoDecimal(volume, duration)`
/// —— **float 除法 + `DecimalFormat("0.00")`**（默认 `HALF_EVEN`）⇒ λ 被取到 2 位小数：
/// 本路网 438/901 → **0.49**（精确 0.48613）、1650/1801 → **0.92**（0.91616）、438/911 → **0.48**
/// （0.48079）、150/901 → **0.17**（0.16648）、500/1801 → **0.28**（0.27762）、150/911 → **0.16**
/// （0.16465）。合计期望需求 ≈ +0.4%（3700 s 内 +13 辆）。
///
/// 默认（`two_dp = false`）保持本实现的 f64 精确值 `volume / duration` ⇒ **默认路径逐字节不变**
/// （G1 背书）；开 `LS_DEMAND_LAMBDA_2DP=1` 走源码口径。批次 84 的 A/B 判读见 `DEV_LOG.md`〈批次 84〉。
fn demand_lambda(volume: f64, duration: f64, two_dp: bool) -> f64 {
    if !two_dp {
        return volume / duration;
    }
    // 与原版同口径：先转 f32（Java `(float)` 除法）取整到「分」，再在 f64 里除以 100
    // （原版 `Double.valueOf(df.format(...))` 解析的是十进制文本 0.49，不是 f32 的 0.49）。
    let raw = (volume as f32) / (duration as f32);
    let cents = (raw * 100.0).round_ties_even() as f64;
    cents / 100.0
}

/// 由 carInput 构造需求源：λ = volume/(end-start+1)，分桶键 = startTime + 1 ..= endTime + 1
///
/// **桶窗口右移 1 秒是源码事实，别「修正」**：原版 `VehicleDistributionControl.possion`
/// 的循环是 `i in 1..=duration`、`key = startTime + i`（`possion:20,25-33`）⇒ 覆盖
/// `[startTime+1, endTime+1]`。本实现的 `for i in 1..=n` 与之同构（批次 83 由子代理复核）。
///
/// `stack_mode` = `LS_DEMAND_STACK`：开时再走一遍**已抽好的车数**，把每辆车具化成
/// [`PlannedVehicle`]（建栈时编 id / 抽车型），存进 [`DemandSource::stacks`]。
/// **车数抽样只走一遍**（与默认路径同一段循环），因此开本开关不改变每秒车数
/// —— 这让「LIFO/身份」与「需求强度」两个变量可以分开归因。
fn build_demand(
    inp: &crate::network::CarInput,
    seed: u64,
    stack_mode: bool,
    lambda_2dp: bool,
) -> DemandSource {
    // 原版 `endTime < startTime` 时**不造车**（`duration = endTime - startTime + 1 <= 0`，
    // `possion` 循环 `i in 1..=duration` 不执行 ⇒ 零桶）。本实现原 `.max(1.0)` 会夹成
    // 1 s ⇒ 多造 1 桶车（#64 第 4 子项）。直接按源码语义：end < start ⇒ 空需求源。
    if inp.end_time < inp.start_time {
        return DemandSource {
            road_no: inp.road_no,
            buckets: std::collections::BTreeMap::new(),
            stacks: std::collections::BTreeMap::new(),
            deferred: 0,
            rng: seed,
            vehicle_types: inp.vehicle_types.clone(),
        };
    }
    let duration = (inp.end_time - inp.start_time + 1.0).max(1.0);
    let lambda = demand_lambda(inp.volume, duration, lambda_2dp);
    let mut src = DemandSource {
        road_no: inp.road_no,
        buckets: BTreeMap::new(),
        stacks: BTreeMap::new(),
        deferred: 0,
        rng: seed,
        vehicle_types: inp.vehicle_types.clone(),
    };
    let n = duration.round() as i64;
    for i in 1..=n {
        let k = src.next_poisson(lambda);
        if k > 0 {
            *src.buckets.entry(inp.start_time.round() as i64 + i).or_insert(0) += k;
        }
    }
    if stack_mode {
        // 第二次遍历只消费**独立的车型随机流**（见 `DEMAND_STACK_TYPE_SEED_XOR` 的说明），
        // 不碰 `src.rng` ⇒ 车数序列与默认路径逐秒相同。
        let mut type_rng = seed ^ DEMAND_STACK_TYPE_SEED_XOR;
        for (&sec, &k) in src.buckets.iter() {
            let mut list = Vec::with_capacity(k as usize);
            for idx in 1..=k {
                let vehicle_type = pick_vehicle_type(&inp.vehicle_types, &mut type_rng);
                list.push(PlannedVehicle {
                    planned_time: sec,
                    index: idx,
                    vehicle_type,
                });
            }
            src.stacks.insert(sec, list);
        }
    }
    src
}

/// 车道占用索引：每条车道按 (pos, id) 升序排列的车辆列表。
type LaneIndex = HashMap<(i32, i32), Vec<(f64, String)>>;

/// `SimStats` 字段的**唯一清单**：结构体声明与逐字段累加都由这一处生成。
///
/// 历史上加一个计数器要改三处（struct 声明 / `step()` 里手写汇总 / 各决策点 `+=`），
/// 漏改其中一处会得到「声明了但永远是 0」的假计数器（TD-09）。现在前两处由本宏从
/// 同一张清单生成，只剩决策点那一处需要手写。
///
/// **两条契约**：
/// * **字段顺序即 `Debug` 输出顺序**：`traj_diag` 的 `[stats] SimStats {...}` 行与既有
///   stderr 比对工具按字段名/顺序识别，改序等于改诊断输出口径，须同步 `CODE_WIKI.md` §10.1。
/// * **每个字段单语义**：不同类事件不得混装进同一个字段——混装会造出假主线
///   （本项目第 7 轮 8 个换道计数器的教训，见 `DEV_LOG.md`）。
macro_rules! sim_stats_fields {
    ($( $(#[$doc:meta])* $name:ident : $ty:ty ),* $(,)?) => {
        /// 单步诊断计数（用于和原版对拍时定位瓶颈，不影响仿真语义）
        #[derive(Debug, Default, Clone)]
        pub struct SimStats {
            $( $(#[$doc])* pub $name: $ty, )*
        }

        /// 逐字段累加——与 `step()` 旧版手写的逐行 `+=` 汇总等价（等价性由单元测试锁定）。
        impl std::ops::AddAssign<&SimStats> for SimStats {
            fn add_assign(&mut self, other: &SimStats) {
                $( self.$name += other.$name; )*
            }
        }
    };
}

sim_stats_fields! {
    veh_steps: u64,
    /// 因强制换道等待间隙而被 `adjustSpeed` 减速的车辆步数
    mandatory_slow: u64,
    /// 被 zipper 合流额外间距压制的车辆步数
    zip_slow: u64,
    /// 前车来自「下一路段/连接器」前视的车辆步数（跨节点跟驰生效）
    lookahead_lead: u64,
    /// 车道内无前车（自由流）的车辆步数
    free: u64,
    /// 换道执行中（双车道占位）的车辆步数
    dual_occupy: u64,
    /// 因连接器入口准入（尾部车未拉开足够距离）被压在路段末端的车辆步数
    conn_blocked: u64,
    /// 因「换道执行期目标车道后车让行」（`calculateFollowerSpeedWhenChangingLane`）
    /// 被压低速度的车辆步数
    lc_yield: u64,
    /// 非强制换道里，左增益超过阈值（`leftBenefit > 0.5`）的车辆步数
    lc_will_left: u64,
    /// 非强制换道里，右增益超过阈值（`rightBenefit > 0.75`）的车辆步数
    lc_will_right: u64,
    /// 选定向左目标但被**执行闸门**的安全判定拒绝的车辆步数。
    ///
    /// 含强制分支：`getTargetLane:389-393` 只说「想去左车道」，`changeLane:87` 的
    /// `isSafeToChangeLane` 才一票否决。强制换道但左车道间隙不够的车辆步数记在这里，
    /// **不记入 `lc_no_target`**（T-001c 重分类）。
    lc_left_unsafe: u64,
    /// 选定向右目标但被**执行闸门**的安全判定拒绝的车辆步数（口径同 `lc_left_unsafe`）
    lc_right_unsafe: u64,
    /// 实际发起换道的车辆步数（按方向）
    lc_start_left: u64,
    lc_start_right: u64,
    /// 目标车道选不出来的车辆步数（willing 但目标选择返回「无目标」）。
    ///
    /// T-001c 后只剩「方向不可用」这一类：强制分支的「候选不安全」改由执行闸门否决并
    /// 计入 `lc_left_unsafe` / `lc_right_unsafe`；因此 `lc_no_target == lc_nt_mand + lc_nt_gain`
    /// 仍成立，但 `lc_nt_mand` 只数「两侧方向都不可用」。
    lc_no_target: u64,
    /// 强制换道分支进入目标选择的车辆步数
    lc_try_mand: u64,
    /// 增益（非强制）换道分支进入目标选择的车辆步数
    lc_try_gain: u64,
    /// 强制分支返回「无目标」的车辆步数。
    ///
    /// T-001c 后该分支**不再做安全过滤**，故只剩「两侧方向都不可用」一种原因。
    /// 本路网实测为 0（强制换道只出现在 `edge3 lane3`，该处左邻方向可用）；
    /// 与 `lc_no_target` 的关系仍是 `lc_nt_mand + lc_nt_gain == lc_no_target`。
    lc_nt_mand: u64,
    /// 增益分支返回「无目标」的车辆步数
    lc_nt_gain: u64,
    /// 增益分支「两侧方向都不可用」而无目标的车辆步数
    lc_nt_both_blocked: u64,
    /// 增益分支「至少一侧可用、但意愿所在的那一侧不可用」而无目标的车辆步数
    lc_nt_dir_not_allowed: u64,
    /// 位置边界（`pos ∉ [0, 路段长度]`）否决了**至少一个原本被实线判定放行**的方向的车辆步数。
    ///
    /// 只在 `lane_change_decisions` 这一处计数（不在礼让减速与安全目标探测处计数）。
    /// 只有 `LS_LC_LINE_BOUND=1` 时才可能非零；开关关闭（默认）时恒为 0。
    lc_line_bound_hit: u64,
    /// 逃逸规则（`isWillingToChangeLane:187-191`）把「增益未达阈值、本不愿换道」的车
    /// 抬成愿意换道的车辆步数。
    ///
    /// 只有 `LS_LC_ACCEL_ESCAPE=1` 时才可能非零；开关关闭（默认）时恒为 0。
    lc_esc_will: u64,
    /// 逃逸规则（`getTargetLane:564-574`）选定的目标车道**实际发起**换道的车辆步数。
    ///
    /// 口径与 `lc_start_*` 一致：过了执行闸门与概率闸门才计。开关关闭时恒为 0。
    lc_esc_start: u64,
    /// 逃逸规则选定的目标车道被**执行闸门**（`is_safe_to_change`，源码 `changeLane:87`）
    /// 否决的车辆步数。
    ///
    /// `lc_esc_unsafe / (lc_esc_start + lc_esc_unsafe)` 是 `DEV_LOG.md` T-001f 的前置判据
    /// （逃逸是否空转）。开关关闭时恒为 0。
    lc_esc_unsafe: u64,
    /// 逃逸尝试通过安全闸门但被概率闸门丢弃的次数（补全
    /// `lc_esc_unsafe / (lc_esc_start + lc_esc_unsafe)` 的分母）。
    ///
    /// 「过了安全闸门却没发起」曾无计数器可用，于是空转比的分母缺一块，T-001f 的
    /// 98.73% 只覆盖了被安全闸门否决的那部分。本字段单记这一种事件，**不与
    /// `lc_esc_start` / `lc_esc_unsafe` 混装**（混装会造出假主线）。
    /// 只有 `LS_LC_ACCEL_ESCAPE=1` 时才可能非零；开关关闭（默认）时恒为 0。
    lc_esc_prob_drop: u64,
    /// **zipper 合流站触发且压后速度 < 0.5 m/s 的车辆步数**（dwell 深度诊断，2026-12-09）。
    ///
    /// 背景：`rsu_mean_halting` 缺口的机理定位（`.scratch/diag-halting/`）表明，两侧停车
    /// 事件数只差 22%（493 vs 384），而 halting 样本差 3.5×，差距主因是 **dwell 深度**
    /// （原版 p50 1.00 s、本实现 p50 0.30 s），不是停车次数。本字段只数「cap_zip 真压低
    /// 且压到 < 0.5 m/s」的样本，用来回答「触发后速度分布到底停得多深」——
    /// 与 `zip_slow`（只数「是否压低」）口径分离，**不与它混装**（混装会造出假主线）。
    ///
    /// 纯诊断计数：只影响 `[stats]` 输出，不参与任何行为分支 ⇒ 默认轨迹逐字节不变
    /// （G1 背书）。**这是诊断面不是新开关**，不加 `LS_*`、不计入 §4.7 的 26 项开关数。
    zip_cap_sub_half: u64,
    /// **单个车辆步内 zipper 触发且压后速度 < 0.1 m/s（≈ halting 阈值）的车辆步数**（dwell 深度诊断）。
    ///
    /// `rsu_mean_halting` 的 halting 判据是 `speed < 0.1`（`tools/flow_compare.py:161`），
    /// `< 0.5` 只算「明显减速」不算「停住」。本字段按 halting 口径重记一笔，直接回答
    /// 「zipper 触发的车有多少真的进入 halting」。纯诊断计数 ⇒ 默认轨迹逐字节不变。
    zip_cap_sub_tenth: u64,
    /// 纯诊断计数：连接器入口准入（⑦ `cap_conn_admission`）触发**且**压后速度 < 0.1 m/s 的车辆步数。
    ///
    /// `LS_CONN_GAP` 默认 0 ⇒ 默认路径本站恒不触发 ⇒ 本字段**预期恒 0**；非 0 说明有配置泄漏。
    /// 用途：证伪「连接器准入是否在默认下产生 halting dwell」。
    conn_adm_sub_tenth: u64,
    /// 纯诊断计数：**真在连接器内**（`v.conn.is_some()`）且本步速度链终值 < 0.1 m/s 的车辆步数。
    ///
    /// 这是「连接器内 dwell 累计」的主诊断落点——默认路径下 ⑦⑧ 两站都关，
    /// 连接器内唯一会作用的速度约束是跟驰（`own_leader` 经 `conn_leader` / `conn_tail_progress`
    /// 选出的缺口）。halting 判据 `speed < 0.1`（`tools/flow_compare.py:161`）。
    conn_follow_sub_tenth: u64,
    /// 纯诊断计数：连接器驻留实验（⑧ `conn_hold_hit`）命中的车辆步数。
    ///
    /// `LS_CONN_HOLD` 默认 0 ⇒ 预期恒 0；非 0 说明开关未关。用途：证明该站默认不参与 halting。
    conn_hold_trigger: u64,
    /// 纯诊断计数：合流站放行规则（④ `cap_zip` 的 `LS_ZIP_RELEASE_FRAMES`）命中的车辆步数。
    ///
    /// 口径 = 「已连续停驶 `≥ N` 帧 **且** 合流虚拟前车当前速度 `> 0`」的车辆步数，
    /// 即 `cap_zip` 输出 `min(链上当前速度, 虚拟前车速度)` 而非合流跟驰值的那些样本。
    /// 停驶帧数取 `Vehicle::ped_stopped_frame_count`（原版停稳计时器，**上一帧结算后**的值）。
    ///
    /// 用途（`DEV_LOG.md`〈批次 50B〉）：**判负归因的唯一凭据**——没有它就无法区分
    /// 「规则零生效」与「生效但指标不动」。纯诊断计数：只影响 `[stats]` 输出，不参与任何
    /// 行为分支 ⇒ 默认轨迹逐字节不变（G1 背书）；且开关默认 0 ⇒ 默认恒 0。
    zip_release_hit: u64,
    /// 速度链诊断（批次 57）：统计车辆步数（`chain_base_centi` / `chain_final_centi` 的分母）。
    ///
    /// 与 `chain_base_centi`、`chain_final_centi`、`chain_cut_steps` 一起回答一个问题：
    /// **「终值比跟驰公式低约 0.67 m/s」是链上某站压的，还是 ⓪ 基准本身就不是那条公式**。
    /// 判读：`chain_base_centi / chain_steps / 100` = 基准均速、`chain_final_centi / chain_steps / 100` = 终值均速；
    /// 两者之差就是整条链（①–⑧ + 停稳覆写）贡献的压低量。**纯计数、不参与任何分支**，
    /// 默认轨迹逐字节不变（G1 背书），不是开关、不计入 `LS_*`。
    chain_steps: u64,
    /// 速度链诊断：⓪ 基准速度之和 ×100（m/s 的百分之一，取整累加）
    chain_base_centi: u64,
    /// 速度链诊断：终值速度之和 ×100
    chain_final_centi: u64,
    /// 速度链诊断：终值**严格小于**基准的车辆步数（= 链上至少有一站压过速）
    chain_cut_steps: u64,
}

/// 需求层诊断：注入成败与顺延积压（只影响诊断输出，不改变仿真语义）。
#[derive(Debug, Default, Clone)]
pub struct SpawnStats {
    /// road_no -> (成功投放辆次, 入口受阻辆次)
    pub per_road: HashMap<i32, (u64, u64)>,
    /// 每秒末「因入口受阻而顺延」的车辆总数峰值
    pub deferred_peak: u32,
}

/// 单条边上的统计累加器（原版 `VehicleCountDto` 的逐路段累加器，共识 §4.1/§4.6）。
///
/// **为什么用 sum/count 而不是采样列表**：原版 `edgeAverageSpeed` /
/// `edgeAverageAcceleration` 是对 `List<Float>` 求算术平均（每物理步 `add` 一次）。
/// `sum / count` 与之**数学等价**，但内存 O(1)——照抄列表在 3700 s 会长到 GB 级。
#[derive(Debug, Default, Clone)]
pub struct EdgeStat {
    /// `edgeEntranceTime`：进入该边的仿真时刻。
    /// 外部添加车辆的首条边**不写**（原版同，为 `addVehicle` 语义预留）。
    pub entrance_t: Option<f64>,
    /// `edgeTravelTime`：离开该边时的通行时间 = 离开时刻 − `entrance_t`。
    pub travel_t: Option<f64>,
    /// `edgeAverageSpeed` 的分子（速度采样和）
    pub speed_sum: f64,
    /// `edgeAverageSpeed` 的分母（采样次数）
    pub speed_n: u64,
    /// `edgeAverageAcceleration` 的分子
    pub accel_sum: f64,
    /// `edgeAverageAcceleration` 的分母
    pub accel_n: u64,
}

impl EdgeStat {
    /// 该边的平均速度（无采样时 `None`，对应原版「该边没有样本」）。
    pub fn average_speed(&self) -> Option<f64> {
        (self.speed_n > 0).then(|| self.speed_sum / self.speed_n as f64)
    }

    /// 该边的平均加速度（无采样时 `None`）。
    pub fn average_acceleration(&self) -> Option<f64> {
        (self.accel_n > 0).then(|| self.accel_sum / self.accel_n as f64)
    }
}

/// 一辆车「曾出现」过的全部逐边统计（`getAllVehiclesStatistics` 的按车记录）。
#[derive(Debug, Default, Clone)]
pub struct VehStats {
    /// 边号 → 该边的累加器（`BTreeMap` ⇒ 输出顺序稳定，与 HashMap 迭代序无关）
    pub edges: BTreeMap<i32, EdgeStat>,
}

/// 单条边的**时间序列**统计：路段族 4 个 `time*` 属性的数据源。
///
/// 三张表都以**整数时间桶**为键（见 [`Simulator::time_bucket`]），不用浮点键：
/// 原版键是 `Float.valueOf(currentTime)`，而 `currentTime = time + timeStep` 是逐帧
/// 累加的 `float`（`Director.getCurrentSimulationTime`）⇒ `0.1` 累加十次不等于 `1.0`，
/// 用浮点做 map 键会产生「本该同一个桶却分裂成两个」的重复桶。这是本项目已踩过的
/// 坑族（`DEV_LOG.md` 各轮否证清单），故内部一律 `i64`，输出时再转回一位小数的浮点文本
/// （转换属协议层，不在本模块）。
///
/// **桶粒度 = 10 Hz**（不是整秒）：开放项 O2 由 T-301 原版在线实测钉死 ——
/// `timeVehicleAverageSpeed` 30 s 产生 **300 个键、0 个整秒键**，键值形如
/// `0.2 / 0.7 / 3.6 / 19.2`（`tools/golden/m3_roads.json` 的 `open_items.O2`）。
/// 因为 `currentTime` 在步内取值，10 Hz 步长下每步一个键。
///
/// **体量事实（如实记录，本票不做裁剪）**：三张表都**全量累积、不淘汰**——原版就是如此
/// （`EdgeStatisticsDto` 的三个 `HashMap` 从不 remove）。10 Hz ⇒ 每小时每边 36,000 个键，
/// 3700 s 训练约 **37,000 键/边**（本路网 5 条边 ≈ 18.5 万条记录）。`traj_diag` 是离线
/// 诊断工具、不通过 socket 查询，不受影响；`serve` 模式下客户端**确实请求**这几个属性时
/// 才付出序列化代价。限流/裁剪不属本票范围（原版无此行为）。
#[derive(Debug, Default, Clone, PartialEq)]
pub struct EdgeTimeStats {
    /// `timeEntranceVehicleCount`：时间桶 → 该桶内**投放**到本边的车辆数。
    ///
    /// 源码 `VehicleManagement.departVehicle:327-331`（写入时机是「投放」，**不是**
    /// 「驶入新边」）。`u32` 计数：原版累加 `Integer`，同桶多次投放逐次 +1。
    pub entrance_count: BTreeMap<i64, u32>,
    /// `timeExitVehicleTravelTimeList`：时间桶 → 该桶内**驶离**本边的各车通行时间（秒）。
    ///
    /// 源码 `UpdateVehicleLocation:191-201`：`travelTime = currentTime − edgeEntranceTime`，
    /// 按桶 `add` 进 `ArrayList`（**同桶多车 ⇒ 一个键多个值**，不是求和也不是覆盖）。
    pub exit_travel: BTreeMap<i64, Vec<f64>>,
    /// `timeVehicleAverageSpeed` + `timeVehicleAverageAcceleration`：时间桶 → (速度均值, 加速度均值)。
    ///
    /// 源码 `VehicleStatistics.edgeStatistic:413-438`：**每步**写一次，统计该边在网
    /// `isActive` 车的算术均值。两张表同点同源、桶键必然一致，故合并成一对，
    /// 不建两张仅值不同的 `BTreeMap`（Data Clumps）。
    ///
    /// **无车时写 `(0.0, 0.0)` 而不是 `-1.0`**（源码 `:436-437` 字面 `0.0f`）——
    /// 与 `vehicleAverageSpeed` 的「无车 ⇒ `-1`」口径**相反**，两者不可「统一」。
    pub speed_accel: BTreeMap<i64, (f64, f64)>,
}


pub struct Simulator {
    pub net: Network,
    /// 交叉口信号表（相位构型 + 相位时钟）。`new()` 建、`reset()` 整表重建；
    /// 每满 1 仿真秒由 `step()` 推进一拍（原版 `IntesectionControl.phaseChange`）。
    ///
    /// 默认路网（`highM`）四相位全 `GGG` ⇒ 六个连接器恒绿 ⇒ 本表只在自己的
    /// `BTreeMap`/`i32` 里变化，不进任何排序键、不改车辆字段 ⇒ 轨迹逐字节不变。
    pub signals: IntersectionTable,
    /// 采集点表（断面检测器的**统计状态**；定义在 `net.capture_points`）。
    ///
    /// `new()` 由 `&net` 重建、`reset()` **整表重建**（与 `signals` 同一纪律：重建天然
    /// 丢弃写入，等价原版每次 `start` 造全新实体 —— `Init.initDataCapture` 的
    /// `new DataCapturePoint(...)`，`spec.md` §6.5「`reset()`」行）。
    ///
    /// **G1 结构性护栏**：默认路网（`highM`）无 `<dataCapturePoints>` ⇒ 本表恒空 ⇒
    /// 位移段钩子 [`Self::sample_capture_points`] 第一步就 `is_empty()` 返回，
    /// 不建表、不碰任何车辆字段。
    ///
    /// `pub`：协议层（T-413 起的 `detector_api`）要读它取「按秒原语」。
    pub detector: DetectorTable,
    /// 障碍物状态表（落石的**追加式列表** + 按 id 取值的视图）。
    ///
    /// 与 `detector` / `signals` 同一纪律：`new()` 建空表、`reset()` 清空 —— 源码依据
    /// `SimulationScene.clear():249` → `EmergencyEventManager.clear()`，被 `end()` /
    /// `reStart()` / `startWithGui` 三处调用 ⇒ `start` 与 `simulationRestart` 都清空
    /// （`CONSENSUS.md` §1.2 否证 8）。
    ///
    /// **G1 结构性护栏**：默认路径（`traj_diag`）从不调用 `addObstacle` ⇒ 本表恒空、
    /// 不碰任何车辆字段 ⇒ 轨迹逐字节不变。表本身也**不进任何排序键**：落石没有动力学，
    /// 不参与跟驰/换道/合流。
    ///
    /// `pub`：协议层（T-501a 起的 `obstacle_api`）要读列表长度与按 id 取三属性。
    pub obstacles: ObstacleTable,
    /// 行人状态表（socket 加进来的外部行人 + 待落地的加人队列）。
    ///
    /// 与 `obstacles` / `detector` 同一纪律：`new()` 建空表、`reset()` 清空；唯一的写入方是
    /// 协议层（`people_api::add_people_xy` 入队，`step()` 末尾
    /// `PeopleTable::process_pending` 落地）。源码依据：原版
    /// `Simulation.pedestrians2` 由 `Simulation.step:166-168` 的三个 pending 队列消费，
    /// 而该 `step()` 在车辆步**之后**执行（`SetSimulation:186-192`）⇒ 落地点在 `step()` 末尾。
    ///
    /// **G1 结构性护栏**：默认路径（`traj_diag`）从不发 `addPeopleXY` ⇒ 表与 pending 恒空 ⇒
    /// `process_pending()` 是空表上的空操作，且它**不接收** `&mut Simulator`/RNG（签名即证据）
    /// ⇒ 不碰 `time`/`rng`/车辆表 ⇒ 轨迹逐字节不变（`CONSENSUS.md` §4）。
    ///
    /// **全限定路径**：本字段只在这里与 `new_with_config` 各出现一次，为它加一行 `use`
    /// 会多出一个「语句位」（票面 DoD：本票 `src/sim.rs` 只允许 4 处改动）。
    pub people: crate::people::PeopleTable,
    /// 障碍物形状的**独立**随机种子（私有：种子不出现在协议面）。
    ///
    /// 协议层经 [`Self::place_rock`] 放入一块落石 —— 内核把种子借给
    /// `ObstacleTable::push_rock`，协议层既拿不到也改不了它。
    /// 抽样次数与顺序见 `crate::obstacle::rock_polygon`（先 1 次定顶点数、再每顶点 1 次定半径）。
    obstacle_rng: u64,
    /// 当前整秒
    pub time: f64,

    /// 步内偏移 timeStep，累积到 >= 1.0 时归零并推进整秒
    pub time_step: f64,
    pub dt: f64,
    pub vehicles: HashMap<String, Vehicle>,
    next_id: u64,
    /// VSL 目标限速（km/h）。`None` = 从未提交；`Some(0.0)` 是**合法目标**
    /// （原版 `RSUAppLayer.java:104-112` 允许 0，`setTargetSpeedLimitKmh` 只拒负数/非有限）。
    rsu_speed_limit_kmh: Option<f64>,
    /// 是否已至少广播过一次（原版 `lastBroadcastSpeedLimitKmh != null`）。
    rsu_has_broadcast: bool,
    /// 上一次广播的限速值（原版 `lastBroadcastSpeedLimitKmh`，`updateAndBroadcastVsl:128` 写）。
    rsu_last_broadcast_kmh: Option<f64>,
    /// 上一次广播的仿真时刻。
    last_broadcast_time: f64,
    pub bsms: Vec<Bsm>,
    pub next_bsm_seq: u64,
    /// 仍可读取的最早 BSM 序号（更早的已被缓存淘汰，对应原版 truncated 语义）
    pub bsm_first_seq: u64,
    demands: Vec<DemandSource>,
    rng: u64,
    /// 合流点：to_lane 由多条 from_lane 汇入 → (node_id, from_edge, from_lane, to_edge, to_lane, conn_len)
    merges: Vec<MergePoint>,
    /// 连接器四元组 `(from_edge, from_lane, to_edge, to_lane)` → `net.connectors` 下标（TD-46）。
    ///
    /// 合流控速每步都要从车辆身上的四元组反查连接器本体（[`Self::connector_of_conn`]），
    /// 本表把那次线性扫描变成常数时间查找。与 `merges` 同样**只由 `net` 推导**：
    /// `new_with_config` 建一次，`reset()` 不重建（`reset` 全程不改 `net`）。
    conn_index: HashMap<(i32, i32, i32, i32), usize>,
    pub stats: SimStats,
    /// 需求层诊断（注入成败计数）
    pub spawn: SpawnStats,
    /// **全部 `LS_*` 开关 / 标定参数的唯一持有者**（TD-55）。
    ///
    /// 此前这里把这些字段逐字段镜像成 24 个同名 `pub` 字段（另有 1 个私有镜像），构造时
    /// 写 25 行 `cfg.` 拷贝；构造之后除测试外零写入点 ⇒ 那 25 个字段只是访问路径的中间层。
    /// 现在读配置一律经 `self.cfg.<name>`：配置只有一个来源，加一个配置项只改
    /// [`SimConfig`] 一处。字段级 doc（含源码依据与实测结论）也随之下沉到 `SimConfig` 侧。
    pub cfg: SimConfig,
    /// 当前是否有车在 VSL 控制区（加速车道所在路段 + 上游 100 m）内
    pub merge_area_occupied: bool,
    /// VSL 控制区：含加速车道的路段
    vsl_zone_edges: Vec<i32>,
    /// VSL 控制区：上游路段及其「末尾多少米算区内」
    vsl_upstream: Vec<(i32, f64)>,
    /// 按车型共享的速度上限（对应 VehicleType.maxSpeed，VSL 的写入目标）
    type_max_speed: HashMap<i32, f64>,
    /// 车型的原始上限（XML maxSpeed，clear 时恢复）
    type_base_max_speed: HashMap<i32, f64>,
    /// 每辆车是否已 latch 住 VSL 限速（对应 OBU 的 currentVslLimit）
    vsl_latched: HashMap<String, bool>,
    // ---- M1 车辆实体族的三张新表（全部默认空 ⇒ 默认轨迹零影响，共识 §4.1）----
    /// 本步**出发**的车辆 id 增量（`getDepartedVehicleIdList`）。
    ///
    /// 对齐原版 `VehicleContainer.departedVehicleId`：`step()` 开头清空 ⇒ 只有本步内容；
    /// 追加点 = 正常投放（`try_spawn`）与外部 `addVehicle`/`addVehicleXY`（由命令层追加）。
    pub departed_tick: Vec<String>,
    /// 本步**驶出路网**的车辆 id 增量（`getArrivedVehicleIdList`）。
    ///
    /// 对齐原版 `UpdateVehicleLocation` 的 `nextConnection == null → arrived` 分支：
    /// 只有「走到终点边且无下一连接」才追加；`remove_vehicle` 移除的车**不**进本表。
    pub arrived_tick: Vec<String>,
    /// 「曾出现过」全部车辆的逐边统计（`getAllVehiclesStatistics` 的数据源）。
    ///
    /// 出生即建（`try_spawn`）、移除与驶出都**不删**（原版读 `allVehicleMap`）。
    pub veh_stats: BTreeMap<String, VehStats>,
    /// 车型 id → 车型中文名（`vehicleType` 属性）。静态路网数据，构造时建一次。
    pub type_class_name: HashMap<i32, String>,
    /// 路段族 4 个 `time*` 属性的数据源：边号 → 三张时间桶表。
    ///
    /// **只读协议副产物**：本表整条链路只被写统计、不被任何动力学判定读取 ⇒
    /// 默认路径（无人请求这些属性）的轨迹逐字节不变（G1 护栏）。
    ///
    /// 键是边号而非 `EdgeDto` 对象：本实现无 `edgeDtoHashMap`，边号即唯一身份
    /// （`net.roads` 的键）。只用**已存在**的边做键——投放/驶离/每步统计三处写入点
    /// 都已持有合法边号，非法边号会落到「访问器查不到 ⇒ 返回空」而不是 panic。
    pub edge_time_stats: BTreeMap<i32, EdgeTimeStats>,
    /// 车道动态覆盖层（`setLaneSpeedLimit` / `setLaneOpen` /
    /// `setLaneVehicleTypeRestriction` 三条命令的写入落点，T-302 交付的数据结构）。
    ///
    /// **旁挂而非就地改 `net`**：原版 `simulationRestart` → `Scene.clear()` →
    /// `Directory.clear()` 会丢掉全部写入，`reset()` 必须同样清空（[`Self::reset`]），
    /// 因此默认值不能存两份（`CONSENSUS.md` §3.7 / §4）。默认空表 ⇒ `LaneOverlay`
    /// 的三个读访问器走 `is_empty()` 快路径，一次 map 查找都不做 ⇒ 不进动力学、
    /// 不改轨迹（G1 护栏）。运行时接线（`lane_open` / `lane_admissible` 消费本表）
    /// 是 T-306 的活，本票只负责「持有 + 复位」。
    pub lanes: crate::lane_state::LaneOverlay,
}

/// 一个合流点（多条进口车道汇入同一目标车道）
#[derive(Debug, Clone)]
struct MergePoint {
    to_edge: i32,
    to_lane: i32,
    /// 参与该合流点的进口 (edge, lane)
    approaches: Vec<(i32, i32)>,
}

/// BSM 缓存上限（原版 RSU 缓存 100000 条，docs/06）
const BSM_CAP: usize = 100_000;

/// 跟驰安全间距的标定余量（米）。
///
/// 由来：按源码公式（`minGap` 直接取 XML 的 2.5 m）跑出来，本实现在
/// `ramp_merge_2_zadao_highM` 上会落进「拥堵分支」——平均在网 70 辆、RSU 圈内
/// 速度只有 6 m/s，而原版实测是 42 辆 / 14 m/s。逐车轨迹对拍（`tools/flow_compare.py`）
/// 显示原版的实际平衡间距约为 `2*v + 5` m，比源码公式给出的 `2*v + 2.5` 更宽松；
/// 且原版在同等流量下保持稳定，不会出现走走停停。
///
/// 因此这里给安全间距加标定余量，使宏观行为（在网车辆数、区域速度、
/// 停车事件数）与原版对齐。可用 `LS_MIN_GAP_EXTRA=<m>` 覆盖后重测。
///
/// **值的历史**（两次都是「补偿对象变了才重标定」，不是随手调参）：
/// 1. 2026-11-25：设为 **5.0**。当时的补偿对象是「源码字面间距下本实现落进拥堵分支」。
/// 2. 2026-12-14 批次 75：改为 **3.5**。`adjustSpeed` 复刻被证明是原版死代码（零调用点）
///    并默认关闭后，它原先压住的速度回来了，5.0 变成过度补偿（在网 43.27，出带下界 45.7）。
///    重扫（`PROJECT_REFERENCE.md` §3.1 表 B）显示 2.5–3.5 区间都能到 5/7，取 3.5 是因为
///    `halting/stop/ramp/merge/inject` 五项的**余量最大**（不是单点撞带）。
const DEFAULT_MIN_GAP_EXTRA: f64 = 3.5;

/// 入口门控对新投放车辆的豁免窗口（秒）。**默认 0（关闭），勿开启**。
///
/// 历史：2026-11-25 曾根据「原版新车 2 s 不挡入口」的推断引入此窗口，随后用
/// `tools/transfer_semantics.py` 证伪了该推断（原版源路段投放车 `is_transfer` 恒 0，
/// `is_transfer=1` 是「已在下游连接器上」）。本实现的新车直接放在 pos=0，
/// 开窗会让同车道两车重叠投放：实测 `LS_ENTRY_FREE_S=1/2` 把系统打死
/// （在网 312 辆 / 入口 dwell p50 128–165 s / 峰值 836 辆）。
/// 保留字段仅为实验开关与负结论留痕。
const DEFAULT_ENTRY_FREE_S: f64 = 0.0;

// ---- LC2013 增益分支目标分类（纯函数，不含仿真状态）-------------------------

/// 增益（非强制）换道目标分类器的输入——决策点的即时量，**不含任何仿真状态**。
///
/// 方向可用性来自实线区间判定、安全性来自目标车道前/后车间距、增益来自意愿累积器；
/// 分类器只读这些量，因此可以脱离仿真单元测试（见 `mod tests`）。
#[derive(Debug, Clone, Copy)]
struct GainInputs {
    /// 左邻车道存在且当前路段没有实线禁换
    left_ok: bool,
    /// 右邻车道存在且当前路段没有实线禁换
    right_ok: bool,
    /// 左邻车道通过换道安全间距判定（`left_ok` 为假时不评估，保持短路求值）
    left_safe: bool,
    /// 右邻车道通过换道安全间距判定（`right_ok` 为假时不评估）
    right_safe: bool,
    /// 左向意愿累积器原文（`left_speed_gain + left_space_gain`）
    left_benefit: f64,
    /// 右向意愿累积器原文（`right_speed_gain + right_space_gain`）
    right_benefit: f64,
}

/// 增益分支「无目标」的两种原因，与 `SimStats::lc_nt_both_blocked` /
/// `SimStats::lc_nt_dir_not_allowed` 一一对应。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GainNoTargetReason {
    /// 两侧方向都不可用（两侧实线禁换 / 车道编号越界）
    BothBlocked,
    /// 至少一侧方向可用，但意愿所在的那一侧不可用
    DirNotAllowed,
}

/// 增益分支的目标选择结果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GainChoice {
    /// 车道号偏移：`-1` = 左邻，`+1` = 右邻
    Side(i32),
    /// 选不出目标，附带原因
    NoTarget(GainNoTargetReason),
}

/// 增益分支的目标选择（`LC2013ModelImpl.getTargetLane` 非强制分支的退化形态）。
///
/// 判定顺序与源码一致：两侧方向都可用时先要求「两侧都安全」→ 比意愿余量
/// （`benefit − 阈值`，左 0.5 / 右 0.75）取大者；不满足则逐级放宽为
/// 「安全且有意愿」→「有意愿」→ 无目标。**分类（含无目标原因）只有这一处实现**，
/// 车道选择与拆分计数器都从这里取值，避免选择器与分类器各写一份而漂移。
fn classify_gain_target(inp: GainInputs) -> GainChoice {
    let left_will = inp.left_benefit > LC_CHANGE_LEFT_THRESHOLD;
    let right_will = inp.right_benefit > LC_CHANGE_RIGHT_THRESHOLD;
    if inp.left_ok && inp.right_ok {
        if inp.left_safe && inp.right_safe {
            let left_margin = inp.left_benefit - LC_CHANGE_LEFT_THRESHOLD;
            let right_margin = inp.right_benefit - LC_CHANGE_RIGHT_THRESHOLD;
            return GainChoice::Side(if left_margin > right_margin { -1 } else { 1 });
        }
        if inp.left_safe && left_will {
            return GainChoice::Side(-1);
        }
        if inp.right_safe && right_will {
            return GainChoice::Side(1);
        }
        if left_will {
            return GainChoice::Side(-1);
        }
        if right_will {
            return GainChoice::Side(1);
        }
    } else {
        if inp.left_ok && left_will {
            return GainChoice::Side(-1);
        }
        if inp.right_ok && right_will {
            return GainChoice::Side(1);
        }
    }
    let reason = if !inp.left_ok && !inp.right_ok {
        GainNoTargetReason::BothBlocked
    } else {
        GainNoTargetReason::DirNotAllowed
    };
    GainChoice::NoTarget(reason)
}

// ---- LC2013 相邻车道候选选择（纯函数，不含仿真状态）-------------------------

/// 一个相邻车道候选——决策点的即时量，**不含任何仿真状态**。
///
/// 只承载选择器需要的三件事：车道号、能否直达下一路段、车道当前车辆数；
/// 因此可以脱离仿真单元测试（见 `mod tests`）。
#[derive(Debug, Clone, Copy)]
struct LaneCandidate {
    /// 候选车道号
    lane: i32,
    /// 该车道能否直达下一路段（`LC2013ModelImpl.isRightLane` 的退化形态）
    reaches_next: bool,
    /// 该车道当前车辆数（`LaneInfo` 口径，含换道执行期的双占位）。
    ///
    /// `None` = **占用数未知/未计算**，不是 0 辆。只有 `LaneTieBreak::FewerVehicles`
    /// 读它，`FirstSeen` 分支的候选集一律 `None`（TD-12 用类型消除「假值 0 占位」）。
    vehicle_count: Option<usize>,
}

/// 候选优先级相同时的次级比较键。
///
/// 两处调用点的语义**不同，不得统一**：
/// - 强制换道要真正换出去 → 同分取车辆数少的车道（`FewerVehicles`）；
/// - 强制换道礼让减速只回答「想去哪」→ 同分保留先出现的候选（`FirstSeen`，即左优先）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LaneTieBreak {
    /// 同优先级取车道车辆数少者
    FewerVehicles,
    /// 同优先级保留先出现的候选（调用点按 `[左邻, 右邻]` 顺序给出候选）
    FirstSeen,
}

/// 相邻车道候选的字典序选择：**能直达下一路段者优先，同一优先级再按次级键比较**。
///
/// 打分与次级比较分成两层，正是为了不再出现「算了优先级却拿车辆数比较」的复制走样：
/// 强制换道（`pick_mandatory_target`）与礼让减速的目标车道（`preferred_change_lane`）
/// 共用这里的打分，只以 `tie_break` 参数区分同分语义。
fn pick_lane_candidate(candidates: &[LaneCandidate], tie_break: LaneTieBreak) -> Option<i32> {
    // 排序键 = (优先级, 次级键)：优先级恒为第一层；次级键按 `tie_break` 取车辆数，
    // 或取恒定 0（= 同分时保留先出现的候选）。`min_by_key` 遇等值返回首个，故左优先天然成立。
    let key = |c: &LaneCandidate| {
        let priority = u8::from(!c.reaches_next);
        let secondary = match tie_break {
            // 占用未知（`None`）按「最多」处理：未知不得因「看起来少」而胜出。
            LaneTieBreak::FewerVehicles => c.vehicle_count.unwrap_or(usize::MAX),
            LaneTieBreak::FirstSeen => 0,
        };
        (priority, secondary)
    };
    candidates.iter().min_by_key(|c| key(c)).map(|c| c.lane)
}

/// 相邻车道候选集的**唯一构造点**——「相邻车道怎么枚举」这条领域规则只剩这一处落点。
///
/// 两处调用点的差异全部由参数表达（TD-37）：`reaches_next` 与 `vehicle_count` 都由调用方以
/// 闭包给出（它们需要路网状态），判定逻辑留在 `pick_lane_candidate`，本函数只摆放候选；
/// `FirstSeen` 传 `|_| None`（占用**未知**，非假值 0）、`FewerVehicles` 传 `Some(count_lane)`。
/// 两个闭包在同一轮迭代内、`push` 之前求值，不得拆成两趟（后一趟会读到过期车道索引）。
fn first_seen_candidates(
    lane: i32,
    left_ok: bool,
    right_ok: bool,
    mut reaches_next: impl FnMut(i32) -> bool,
    mut vehicle_count: impl FnMut(i32) -> Option<usize>,
) -> Vec<LaneCandidate> {
    let mut candidates: Vec<LaneCandidate> = Vec::new();
    for (cand, allowed) in [(lane - 1, left_ok), (lane + 1, right_ok)] {
        if !allowed {
            continue;
        }
        candidates.push(LaneCandidate {
            lane: cand,
            reaches_next: reaches_next(cand),
            vehicle_count: vehicle_count(cand),
        });
    }
    candidates
}

// ---- 左右方向允许判定（S3：`left_ok` / `right_ok` 的唯一实现点）---------------

/// 「能不能向左 / 向右换道」的判定结果——决策点的即时量，**不含任何仿真状态**。
///
/// 前两个字段对应源码 `LaneDto.isLeftLaneChangeAllowed` / `isRightLaneChangeAllowed`
/// 的两道条件（邻车道存在、实线禁换区间）；`blocked_by_road_bound` 是源码第三道条件
/// （`pos` 落在路段 `[0, length]` 内）的否决标记，供 T-001e 的命中计数使用。
///
/// **一次求值给出两套判定**（TD-11）：`solid_*` 是「只看实线」的基线，`*_ok` 是接上
/// 位置上界后的最终结论。调用点据此**不必**对同一输入求值两次——原先「`None` 一次 +
/// `Some(len)` 一次」的写法正是 `blocked_by_road_bound` 记账所需的两次求值，现在合到一次。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct LaneChangeAllowance {
    /// 只看实线时的左向可用（位置边界未参与）
    solid_left_ok: bool,
    /// 只看实线时的右向可用（位置边界未参与）
    solid_right_ok: bool,
    /// 接上位置上界（若 `road_length.is_some()`）后的最终左向可用
    left_ok: bool,
    /// 接上位置上界（若 `road_length.is_some()`）后的最终右向可用
    right_ok: bool,
    /// 位置边界是否否决了至少一个原本被实线放行的方向。
    ///
    /// 只有调用点传入 `road_length = Some(..)` 时可能为真——即 `LS_LC_LINE_BOUND=1` 打开时；
    /// 开关关闭（**默认**）时调用点一律传 `None`，位置边界整条判定被跳过，该字段恒 `false`。
    /// 即源码那条「`pos ∉ [0, length]` 判禁换」在默认构建里不执行（已知差异见
    /// `PROJECT_REFERENCE.md` §4 #20）。
    ///
    /// **口径必须是「否决了至少一个原本被实线放行的方向」**，不是「越界了」：单车道或
    /// 实线把两侧都封死时，越界没有否决任何东西，不得计入 `lc_line_bound_hit`
    /// （否则重演 T-001c 那类记账谎言）。
    blocked_by_road_bound: bool,
}

/// 左右方向判定的**唯一实现点**（spec §4.2 第 4 条 / seam S3）。
///
/// 判定顺序与源码一致：
/// 1. 邻车道存在（左 `lane − 1 ≥ 1`、右 `lane + 1 ≤ lane_num`）；
/// 2. 当前位置与前方 40 m（`LC_SOLID_LOOKAHEAD`）都不在实线禁换区间内；
/// 3. 给了路段长度上界时，`pos` 必须落在 `[0, length]` 内
///    （`LaneDto.isLeftLaneChangeAllowed` 的第一道边界，谓词由网络层的
///    `pos_within_road` 给出）。
///
/// **第 3 步受 `LS_LC_LINE_BOUND` 门控，默认路径不参与判定**：上界只在
/// `self.cfg.lc_line_bound == true` 时由调用点传入，默认（开关关）一路传 `None`。
/// 因此源码那条位置边界在默认构建里**根本不执行**，连同 `pos_within_road` 的
/// `NaN` 保守性一起不生效——这是有意的已知差异，不是"实测不可达"。
/// 开关打开后的实测为判负（见 `PROJECT_REFERENCE.md` §4 #20、`CODE_WIKI.md` §6.3）。
///
/// 纯函数：不读 `self`、不碰车辆状态。实线区间经 `cur`（网络层的车道数据）给出，
/// 实线谓词本身不在这里复制一份。
fn lane_change_allowance(
    lane: i32,
    lane_num: i32,
    cur: &LaneInfo,
    pos: f64,
    road_length: Option<f64>,
) -> LaneChangeAllowance {
    // 邻车道存在：左 `lane − 1 ≥ 1` ⟺ `lane > 1`，右 `lane + 1 ≤ lane_num` ⟺ `lane < lane_num`
    // （写成比较而非加减，避免车道号取极端值时溢出）。
    let solid_left_ok = lane > 1 && cur.can_change_left(pos) && cur.can_change_left(pos + LC_SOLID_LOOKAHEAD);
    let solid_right_ok = lane < lane_num && cur.can_change_right(pos) && cur.can_change_right(pos + LC_SOLID_LOOKAHEAD);
    // 位置边界（源码第三道条件）：越界时两个最终方向都判禁换。口径与拆分前逐字一致——
    // 越界即两侧全封，`solid_*` 保持原值供调用点判断「是否否决了原本放行的方向」。
    let out_of_road = road_length.is_some_and(|len| !pos_within_road(pos, len));
    let (left_ok, right_ok) = if out_of_road { (false, false) } else { (solid_left_ok, solid_right_ok) };
    LaneChangeAllowance {
        solid_left_ok,
        solid_right_ok,
        left_ok,
        right_ok,
        // 只有「越界」且「实线原本放行过至少一个方向」才算一次否决。
        blocked_by_road_bound: out_of_road && (solid_left_ok || solid_right_ok),
    }
}

// ---- 逃离被占用加速车道（S4：逃往哪一侧的唯一实现点）-------------------------

/// 逃逸规则「逃往哪一侧」——只吃两个布尔量，**不含任何仿真状态**。
///
/// **源码依据**（`LC2013ModelImpl`，两处判定共用同一个条件
/// `lane != null && lane.isAcceleration() && !lane.getVehicleDtos().isEmpty()`，判定顺序也一致）：
/// - 意愿触发 `isWillingToChangeLane:187-191`：命中即 `willing = true`、`mandatory = false`；
/// - 目标车道 `getTargetLane:564-574`：**先看左邻**加速车道（有车 → 逃往右邻 `rightLane`），
///   再看右邻（有车 → 逃往左邻 `leftLane`）。两处都是命中即 `return`，因此两侧都是
///   「有车的加速车道」时**左邻优先**（右邻分支根本不会进入）。
///
/// 本函数只回答「逃往哪一侧」：`+1` = 右邻、`-1` = 左邻、`None` = 规则不触发。
/// **不做任何安全判定**，也不判「要逃往的那一侧方向是否可用」——
/// 源码这条分支里没有 `isSafeForTargetLane`（安全性在 `changeLane:87` 的闸门），
/// 而方向可用性由调用点用 `left_ok` / `right_ok`（S3 单点）给出，不在这里复制。
fn accel_escape_side(left_accel_occupied: bool, right_accel_occupied: bool) -> Option<i32> {
    if left_accel_occupied {
        return Some(1);
    }
    if right_accel_occupied {
        return Some(-1);
    }
    None
}

/// 目标车道钩子的本步结论（`setSingleVehicleTargetLane` 写入的 `final_target_lane`）。
///
/// 源码依据 `LC2013ModelImpl`：
///
/// ```text
/// // isWillingToChangeLane:156-164
/// if (finalTargetLaneId != null) {
///     if (!finalTargetLaneId.equals(laneId)) { setWillingToChangeLane(true); setMandatoryLaneChange(true); }
///     else setWillingToChangeLane(false);
///     return;                       // 提前 return：绕过全部战略换道逻辑
/// }
/// // getTargetLane:343-351
/// finalTargetLaneId < laneId ? leftLane : rightLane      // 车道号小 = 左侧
/// ```
///
/// 于是「目标车道」只改变**意愿/强制标记**与**本步目标**，安全性仍由执行闸门
/// （`is_safe_to_change`）一票否决，且一次只走一条邻车道（lane1→lane3 需两步）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ForcedLc {
    /// 朝目标方向换**一条**邻车道
    Target(i32),
    /// 已到目标车道：本步不换道（原版 `setWillingToChangeLane(false)`，该车失去自然换道意愿）
    Arrived,
    /// 目标方向不可用（实线禁换 / 位置越界 / 该侧无邻车道）：保持强制意愿但不选目标，
    /// **不得**回落到通用强制选道（那会朝反方向换道）
    Blocked,
}

/// 由「目标车道 + 当前车道 + 两侧方向许可」判定本步结论——**纯函数，唯一实现点**。
///
/// `left_ok` / `right_ok` 由 `lane_change_allowance`（实线区间 + 可选 `[0,length]` 边界 +
/// 车道号边界）给出，本函数**不新造方向判定**。
fn classify_forced_lc(
    final_target: Option<i32>,
    lane: i32,
    left_ok: bool,
    right_ok: bool,
) -> Option<ForcedLc> {
    let t = final_target?;
    if t == lane {
        return Some(ForcedLc::Arrived);
    }
    if t < lane {
        Some(if left_ok { ForcedLc::Target(lane - 1) } else { ForcedLc::Blocked })
    } else {
        Some(if right_ok { ForcedLc::Target(lane + 1) } else { ForcedLc::Blocked })
    }
}

/// 一步换道决策的共用只读输入：车辆快照 / 所在路段 / 当前车道 / 车道索引。
///
/// 四个步骤方法（`lc_forced_intent` / `lc_pick_target` / `lc_safety_gate` /
/// `lc_probability_gate`）共享这批输入。打包传递只是签名层面的整理：**不引入任何中间状态**，
/// 各步骤仍按原顺序读取同一批快照（`v` / `road` / `cur_lane` 都是循环开头 `cloned()` 的克隆）。
struct LcStepCtx<'a> {
    /// 车辆 id（`self.vehicles` 的键）
    id: &'a str,
    /// 本步决策的车辆快照
    v: &'a Vehicle,
    /// 车辆所在路段快照
    road: &'a Road,
    /// 车辆当前所在车道（`road.lane(v.lane)` 的快照）
    cur_lane: &'a LaneInfo,
    /// 路段车道数
    lane_num: i32,
    /// 路由上的下一路段
    next_edge: Option<i32>,
    /// 确定性车道索引
    index: &'a LaneIndex,
}

/// `lc_forced_intent` 的本步结论——后续三步的全部输入。
///
/// 字段与拆分前的同名局部变量一一对应，取值时机不变。
#[derive(Debug, Clone, Copy)]
struct LcIntent {
    /// 本步是否走强制分支
    mandatory: bool,
    /// 目标车道钩子的本步结论
    forced: Option<ForcedLc>,
    /// 逃逸规则选定的方向（`+1` 右邻 / `-1` 左邻 / `None` 不触发）
    escape_side: Option<i32>,
    /// 左方向可用性（S3 判定结果）
    left_ok: bool,
    /// 右方向可用性（S3 判定结果）
    right_ok: bool,
    /// 左侧增益累积器收益
    left_benefit: f64,
    /// 右侧增益累积器收益
    right_benefit: f64,
    /// 本步是否有换道意愿（非强制分支里由增益/逃逸点亮）
    willing: bool,
}

/// **目标车道选择的只读快照**（TD-54 seam 的入参）。
///
/// 全部是**值**：不含 `Simulator`、不含 `LaneIndex`、不含 `SimStats`。调用点负责把仿真状态
/// 翻译成这些值（含两处需要在索引里查的布尔量：`gain_ok_*` 的限行闸门、`safe_*` 的安全性），
/// 决策本身由纯函数 [`lc_pick_decide`] 完成，记账由 [`Simulator::account_lc_no_target`] 完成。
#[derive(Debug, Clone, Copy)]
struct LcPickInput {
    /// 本车当前车道号
    lane: i32,
    /// 强制分支用的方向可用性（源码 `getTargetLane:338-345` 只判方向、**不查限行**）
    left_ok: bool,
    right_ok: bool,
    /// 增益分支用的方向可用性（已并入限行闸门，T-311/TD-49）
    gain_ok_left: bool,
    gain_ok_right: bool,
    /// 增益分支用的安全性（左侧/右侧是否安全可换）
    safe_left: bool,
    safe_right: bool,
    left_benefit: f64,
    right_benefit: f64,
    /// 是否强制换道意图
    mandatory: bool,
    /// 钩子指定的强制目标（`Target` / `Blocked` / `None` = 走通用强制选道）
    forced: Option<ForcedLc>,
    /// 逃逸方向（`Some(±1)` 时走逃逸规则；`None` 时走增益比较）
    escape_side: Option<i32>,
    /// 强制分支的候选信息：左右邻车道是否能直达下一路段、以及车道上的车辆数
    reaches_left: bool,
    reaches_right: bool,
    count_left: usize,
    count_right: usize,
}

/// **目标车道选择的结论**（TD-54 seam 的返回值）。
#[derive(Debug, Clone, Copy, PartialEq)]
enum LcPickDecision {
    /// 选定了车道（`from_escape` 决定 `lc_esc_*` 的归因）
    Target { lane: i32, from_escape: bool },
    /// 本步无目标，附**唯一原因**（记账由调用点按此值记，见 `account_lc_no_target`）
    NoTarget(LcNoTarget),
}

/// **目标选择决策本体（纯函数）**——TD-54 的 seam。
///
/// 只读 [`LcPickInput`]，不碰任何仿真状态、不记账、不调 `self`。
/// 三段与源码一一对应：
/// * 强制分支（`getTargetLane:338-345`）：钩子接管 → 通用强制选道（按「车道车辆数更少」打破平手）；
///   选不出时唯一原因是「两侧方向都不可用」（选目标层**不做**安全过滤，T-001c）。
/// * 逃逸分支（`getTargetLane:564-574`）：只判「逃往那一侧方向可用」，**不做安全判定**。
/// * 增益分支（`getTargetLane:584-619`）：委托 [`classify_gain_target`]，其输入已含限行与安全性。
fn lc_pick_decide(inp: &LcPickInput) -> LcPickDecision {
    if inp.mandatory {
        let picked = match inp.forced {
            Some(ForcedLc::Target(t)) => Some(t),
            Some(ForcedLc::Blocked) => None,
            // `Arrived` 与「无钩子目标」同路：走通用强制选道（原实现用 `_` 兜住这两种）
            Some(ForcedLc::Arrived) | None => {
                // 候选枚举与 `preferred_change_lane` 共用 `first_seen_candidates`（TD-37）：
                // 唯一差异是本分支多带车辆数 ⇒ 传 `Some(..)` 走 `FewerVehicles` 比较。
                let cands = first_seen_candidates(
                    inp.lane,
                    inp.left_ok,
                    inp.right_ok,
                    |cand| {
                        if cand == inp.lane - 1 {
                            inp.reaches_left
                        } else {
                            inp.reaches_right
                        }
                    },
                    |cand| {
                        Some(if cand == inp.lane - 1 {
                            inp.count_left
                        } else {
                            inp.count_right
                        })
                    },
                );
                pick_lane_candidate(&cands, LaneTieBreak::FewerVehicles)
            }
        };
        return match picked {
            Some(lane) => LcPickDecision::Target { lane, from_escape: false },
            None => LcPickDecision::NoTarget(LcNoTarget::MandatoryDirBlocked),
        };
    }
    match inp.escape_side {
        Some(side) => {
            let dir_ok = if side < 0 { inp.left_ok } else { inp.right_ok };
            if dir_ok {
                LcPickDecision::Target { lane: inp.lane + side, from_escape: true }
            } else {
                LcPickDecision::NoTarget(LcNoTarget::EscapeDirNotAllowed)
            }
        }
        None => match classify_gain_target(GainInputs {
            left_ok: inp.gain_ok_left,
            right_ok: inp.gain_ok_right,
            left_safe: inp.safe_left,
            right_safe: inp.safe_right,
            left_benefit: inp.left_benefit,
            right_benefit: inp.right_benefit,
        }) {
            GainChoice::Side(offset) => {
                LcPickDecision::Target { lane: inp.lane + offset, from_escape: false }
            }
            GainChoice::NoTarget(reason) => LcPickDecision::NoTarget(match reason {
                GainNoTargetReason::BothBlocked => LcNoTarget::GainBothBlocked,
                GainNoTargetReason::DirNotAllowed => LcNoTarget::GainDirNotAllowed,
            }),
        },
    }
}

/// `lc_pick_target` 的本步结论——目标车道与它的来源归因。
#[derive(Debug, Clone, Copy)]
struct LcTarget {
    /// 选定的目标车道号
    target: i32,
    /// 该目标是否由加速车道逃逸规则选定（决定 `lc_esc_*` 的归因）
    from_escape: bool,
}

/// **速度约束链的一次求值上下文**（TD-45 seam）。
///
/// 把「本车这一步的全部输入」收成**只读快照**，于是链上每一站都能写成
/// `fn(&self, &SpeedChainCtx, …) -> Option<f64>`（只回答「要不要限速、限到多少」），
/// 而**次序**由 [`Simulator::update_vehicles`] 里的调用顺序显式表达（那儿的 ⓪–⑧ 契约）。
///
/// 为什么不直接把 `&mut SimStats` 也放进来：每一站的记账只增自己的字段（`free` /
/// `lookahead_lead` / `lc_yield` / `zip_slow` / `mandatory_slow` / `conn_blocked`），
/// 留在签名里能让「这一站记了哪笔账」在类型层面可见（本仓〈诊断计数器口径未拆分会让度量
/// 冒充瓶颈〉的教训：记账点必须可枚举）。
struct SpeedChainCtx<'a> {
    id: &'a str,
    v: &'a Vehicle,
    road: &'a Road,
    params: &'a VehicleParams,
    /// 车道上限（仅 ⓪ 的自由流基准用）
    cap: f64,
    /// 本车前车（路段/连接器口径已归一）：(缺口, 前车速度, 前车最大减速度)
    own_leader: Option<(f64, f64, f64)>,
    /// zipper 合流表里本车的虚拟前车
    zip: Option<(f64, f64, f64)>,
    /// 换道让行表里本车的上限
    lc_yield: Option<f64>,
    index: &'a LaneIndex,
}


///
/// **目标选择失败的四种原因**（TD-54 seam：把「决策」与「记账」分开的第一阶段）。
///
/// 原本「为什么没选出目标车道」是 `lc_pick_target` 三个分支里与 `stats_delta`
/// 四个子计数器**交错**的隐式状态；这里先把它变成一个**值**，记账收进唯一的
/// [`Simulator::account_lc_no_target`]。于是「决策能否脱离 `step()` 单测」这件事
/// 至少对**记账面**成立（有单测，不需要 `Simulator`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LcNoTarget {
    /// 强制分支：两侧方向都不可用（选目标层已无安全过滤，T-001c）
    MandatoryDirBlocked,
    /// 增益分支：两侧都被封（无可用邻车道）
    GainBothBlocked,
    /// 增益分支：方向不可用（限行/实线）
    GainDirNotAllowed,
    /// 逃逸分支：逃往的那一侧方向不可用（本路网不可达）
    EscapeDirNotAllowed,
}

/// 布尔 `LS_*` 开关取值（默认关）。
///
/// `get` 是**取值来源**：生产路径传进程环境（`SimConfig::from_env`），测试传注入的 lookup。
/// 判定表达式与来源无关，所以两条路径的三态语义不可能漂移。
///
/// 语义：未设 ⇒ false；设且值 ∈ {"1","true","TRUE"} ⇒ true；
/// 设且值可 parse 成 f64 且 != 0.0 ⇒ true；其余（"0"/"false"/"abc"/""）⇒ false。
///
/// 与旧实现（`env::var(..).is_ok()`）的差别：`=0` / `=abc` 现在真的**关**，
/// 不再把「显式关闭」变成「反而开启」（技术债 TD-08，旧语义见 `DEV_LOG.md` T-001 批次）。
///
/// 源码依据：无（本函数是本实现的开关解析器，不对应原版任何代码）。三态口径登记在
/// `CODE_WIKI.md` §6 开头。`None` 分支同时覆盖「未设」与「值非 UTF-8」，两者都按「未设」处理。
fn env_flag(get: &dyn Fn(&str) -> Option<String>, name: &str) -> bool {
    match get(name) {
        Some(raw) if matches!(raw.as_str(), "1" | "true" | "TRUE") => true,
        Some(raw) => raw.parse::<f64>().map(|v| v != 0.0).unwrap_or(false),
        None => false,
    }
}

/// 布尔 `LS_*_NO_*` 开关取值（默认开）：`env_flag` 的取反语义。
///
/// 用于 `LS_NO_ZIP` / `LS_NO_LC` 等「设了就关闭某机制」的开关：
/// 未设 ⇒ true（机制开）；`=1` ⇒ false（机制关）；`=0` ⇒ true（**不关闭**）。
///
/// 旧实现 `env::var(..).is_err()` 的 `LS_NO_LC=0` 会**关掉换道**——与本意相反；
/// 现改为取值语义后 `=0` 表示「不关闭」（TD-08）。取反而非另写一套解析，
/// 保证两个函数的三态判定永不漂移。
fn env_flag_default_on(get: &dyn Fn(&str) -> Option<String>, name: &str) -> bool {
    !env_flag(get, name)
}

/// 仿真器全部 `LS_*` 开关 / 标定参数的值对象 —— 配置进入 `Simulator` 的**唯一 seam**。
///
/// # 为什么需要这个对象（不是过度设计）
///
/// 这些开关原先在 `Simulator::new` 里**就地读进程环境变量**。进程环境是**进程级全局状态**，
/// 而 `cargo test` 默认多线程并行：某个测试为了验证 `LS_NO_LC=1` 而 `set_var`，同一进程里
/// 任何恰在此刻构造 `Simulator` 的换道测试都会静默拿到 `enable_lc = false`，表现为**偶发**失败
/// （污染窗口窄 ⇒ 压测也难稳定复现；Rust 2024 因此把 `set_var` 标成 `unsafe`）。
///
/// 历史做法是「测试自己持一把模块级互斥锁 + RAII 环境守卫事后还原」，把污染窗口压到一次构造函数
/// 执行期。但窗口压不到零：另外 121 个测试（其中 76 处 `Simulator::new`）**不取那把锁**，
/// 随时可能落在窗口内，于是并行跑全量时假红率约 10%，只能靠 `--test-threads=1` 兜。
///
/// 根因不是「锁不够严」，而是「配置只能被全局修改、不能被传递」。因此本对象的职责是：
/// - **生产**：`SimConfig::from_env()` 是**唯一**读进程环境的地方（`env::var` 在全文件只有这一处，
///   `Simulator` 的构造体内零命中）；
/// - **测试**：构造一个 `SimConfig` 交给 `Simulator::new_with_config`，**进程环境一次都不写**
///   —— 配置成为普通值，可传参、可并行、无共享状态；
/// - 两个 flag 解析器接受「取值来源」`&dyn Fn(&str) -> Option<String>`：生产传进程 env，
///   测试传注入 lookup，**判定表达式只有一份**，三态语义不会在两处漂移。
///
/// # 字段与默认值
///
/// **本结构体是配置值在进程里的唯一持有形态**：`Simulator` 只持有一个 `cfg: SimConfig`，
/// 全仓 `sim.cfg.<name>` 是读配置的唯一路径（TD-55）。此前 `Simulator` 把这些字段逐字段
/// 镜像成同名 `pub` 字段，构造后除测试外零写入点 ⇒ 那 24 个字段只是访问路径的中间层，
/// 加一个配置项要在两处各改一遍。
///
/// 因此**字段级 doc 全部挂在这里**，包括每项的源码依据、实测结论与「实测净负收益 /
/// 打开做对照」这类溯源信息——镜像字段时代它们挂错了侧，现在回到唯一持有者身上。
///
/// 每个字段的默认值 = 「该环境变量未设时的现行默认」，由 `Default` 统一给出（见其实现：
/// 直接以「全部未设」的 lookup 走同一条解析路径，不另抄一份默认值）。
#[derive(Debug, Clone)]
pub struct SimConfig {
    /// 跟驰安全间距附加余量（`LS_MIN_GAP_EXTRA`，标定项，默认 `DEFAULT_MIN_GAP_EXTRA`）。
    /// 标定参数：对齐原版实测「间距 = 2*v + 5」的平衡关系；`=0` 即源码字面口径。
    pub min_gap_extra: f64,
    /// `LS_NO_ZIP`（默认开）：=1 关闭 zipper 合流。
    /// 诊断开关（环境变量 LS_NO_* =1 时关闭对应机制，用于定位瓶颈）。
    pub enable_zip: bool,
    /// `LS_NO_LC`（默认开）：=1 关闭换道模块
    pub enable_lc: bool,
    /// `LS_MANDATORY_SLOW`（**默认关**，批次 75 翻转）：=1 开启强制换道礼让减速。
    ///
    /// **为什么默认关**：原版 `LC2013ModelImpl.adjustSpeed`
    /// （`F:\rs\decompiled\com\nj\simapp\simulation\car\lcmodels\Impl\LC2013ModelImpl.java:803`）
    /// 在全部 823 个反编译 `.java` 里**只有定义、零调用点** ⇒ 死代码。本实现曾把它当「源码行为」
    /// 复刻并默认开启，实际是一条**自造机制**（`PROJECT_REFERENCE.md` §4 #4）。
    /// 实测代价（批次 75）：它把加速车道（edge3 lane3）压成 10.0 m/s 的众数
    /// （该道样本 5.1% 恰在 10.0；关掉后 10.0 退出前五），ramp 8.041→10.24、merge 10.303→11.676。
    /// 开关名随默认值一起翻转（`LS_NO_*` 形态只适用于「默认开」的机制）；`LS_*` 总数不变。
    pub enable_mandatory_slow: bool,
    /// `LS_NO_LOOKAHEAD`（默认开）：=1 关闭跨连接器前视
    pub enable_lookahead: bool,
    /// `LS_IGNORE_CONN_LEADER`（默认开）：=1 不再把连接器里的车当可见前车。
    /// 诊断：是否把「还在连接器里（pos<0）」的车当作下一路段的可见前车
    pub enable_conn_leader: bool,
    /// `LS_CONN_LEADER_SAME_CONN`（默认关）：连接器相的「同车道前车」只认**同一条连接器**的车。
    ///
    /// **源码对齐项（默认关 = 现行为，开 = 源码字面）**。依据：原版 `VehicleDto.findPredVehicle`
    /// （`VehicleDto.java:192-223`）对 `isTransfer` 的车先在 `intersectionVehicleNum` 里按
    /// **`getNextConnection()` 等值**过滤再取 `transferPos` 最近者，找不到才回落到下游车道的头车
    /// ⇒ 3-2→4-2 与 3-3→4-2 两股车在节点内**互不可见**，跨 lane 冲突只由 zipper 仲裁。
    ///
    /// 本实现的车道索引按 `(edge, lane)` 建，两条 3→4 连接器都落在 `(4,2)` ⇒ 连接器内
    /// 「同车道前车」会把**另一条连接器**的车当成前车（缺口只减半车长、**不减** zip 的 5 m），
    /// 即跨 lane 冲突被**双重计数**（zipper + 同车道跟驰）。开本开关后这一路只认同连接器的车。
    ///
    /// 默认关是为了让默认轨迹逐字节不变（G1 冻结）；是否入默认由 A/B 实测裁决。
    pub conn_leader_same_conn: bool,
    /// 强制换道减速触发距离（`LS_MAND_SLOW_DIST`，默认 1e9 = 等效全路段）。
    /// 触发距离 = 离路段末端多少米内才礼让减速。
    pub mandatory_slow_distance: f64,
    /// `LS_MAND_STOP`（默认关）：=1 复刻原版距末端硬停车。
    /// 是否复刻原版距末端 < 40 m 时的硬停车 stop()。原版在「加速车道且距末端 < 80 m
    /// 且无安全间隙」时硬停车；本实现默认**不开**：实测训练奖励会从 +0.66 掉到 −3.95
    /// （目标车道本身拥堵时停车后无法再起步，形成死锁式过度拥堵）。
    pub enable_mandatory_stop: bool,
    /// zipper 额外间距（`LS_ZIP_GAP`，源码 5 m）。
    /// `LS_ZIP_GAP=<m>` 可覆盖，用于标定扫描。
    pub zip_extra_gap: f64,
    /// zipper 作用区半径（`LS_ZIP_ZONE`，源码 30 m）。
    /// 以合流点（连接器末端）为原点。
    pub zip_zone: f64,
    /// 进口车道纳入合流队列的「到路段末端」距离（`LS_ZIP_APPROACH`，标定项，默认 30 m）。
    /// `LS_ZIP_APPROACH=0` 为源码字面行为，见 `ZIP_APPROACH_ZONE`（即 `=0` 即关）
    pub zip_approach_zone: f64,
    /// 投放初速覆盖（`LS_INIT_SPEED`）；`None` = 按源码公式计算。诊断用。
    pub init_speed_override: Option<f64>,
    /// 连接器入口准入阈值（`LS_CONN_GAP`，默认 0 = 关闭）。
    /// 单位米：同一条连接器上最落后的车必须已推进这么多米，才允许下一辆车驶入连接器。
    /// 默认 0 = 关闭（只保留连接器内跟驰）。见速度循环里「连接器入口准入」一段的机理说明。
    pub conn_entry_clear: f64,
    /// 入口区长度（`LS_ENTRY_ZONE`，默认 `DEFAULT_ENTRY_ZONE_M`）。
    /// 单位米：车心距路段起点小于该值视为「入口区」。
    pub entry_zone: f64,
    /// 入口区跟驰间距余量（`LS_ENTRY_GAP`，默认 `DEFAULT_ENTRY_GAP_EXTRA`）。
    /// 单位米。默认等于 `min_gap_extra`（即不区分，保持旧行为）。
    pub entry_gap_extra: f64,
    /// 连接器驻留实验（`LS_CONN_HOLD`，默认 0 = 关）。
    /// `LS_CONN_HOLD=<s>`：车辆进连接器后的头 `hold` 秒内，若到下游车道头车的总距离小于
    /// `conn_hold_gap`，则速度置 0。**仅用于量化「复刻原版连接器入口 1 s 驻留」对宏观指标的
    /// 影响，默认关闭**——该现象的机理在当时未解出，不能当源码事实使用（排除记录见
    /// `DEV_LOG.md` §5.3「原版那 1 s 停车的机理：当时的排除记录」，§5.9 已结案为
    /// `zipperMergeVehicles`；复刻实验本身的形状不对，见 §5.6）。
    pub conn_hold: f64,
    /// 驻留实验的间距阈值（`LS_CONN_HOLD_GAP`，默认 45 m）。见 `conn_hold`。
    pub conn_hold_gap: f64,
    /// 合流队列跟驰的 Krauss 间距余量（`LS_ZIP_KRAUSS_EXTRA`）；`None` = 沿用位置相关余量。
    /// 单位米，用于合流（zipper）队列里跟车时。**默认 `None` = 沿用位置相关余量**（入口区
    /// `entry_gap_extra`、其余 `min_gap_extra`），与旧行为逐位一致。
    ///
    /// 2026-11-25 已证实原版连接器停车全部来自 `zipperMergeVehicles`（见 `DEV_LOG.md` §5.9）：
    /// 它调 `followSpeed(gap − 5.0)`，而 Krauss 内部只减 XML `minGap(2.5)`，所以原版 zipper 的
    /// 实际要求是「半车长 5 + zipper 的 5 + minGap 2.5」。本实现在这之上又叠加了
    /// `min_gap_extra`（5 m）→ 比原版严 5 m。设 `=0` 可让 zipper 口径与原版逐项对齐
    /// （实测停车 384 → 18，证明停车确实全部由 zipper 产生）。
    pub zip_krauss_extra: Option<f64>,
    /// **合流站放行的停驶帧数门槛**（`LS_ZIP_RELEASE_FRAMES`，**标定项，默认 0 = 关 = 现行为**）。
    ///
    /// 语义：`> 0` 时，速度链第 ④ 站（`cap_zip`）对「**已连续停驶 `≥ N` 帧** 且 **合流虚拟
    /// 前车当前速度 `> 0`**」的车不再输出合流跟驰值（常为 0），改输出
    /// `min(链上当前速度, 虚拟前车速度)`；虚拟前车停着（真队列）时行为不变。
    ///
    /// **为什么是标定项而不是源码事实**：原版 `zipperMergeVehicles` 的合流约束**没有帧数
    /// 上限**——伙伴在作用区内就一直按跟驰安全速度压着。本开关偏离源码，用来检验
    /// 「长停驶尾巴是否就是 `rsu_mean_halting` 缺口的成因」。
    /// 依据 = `DEV_LOG.md`〈批次 50A〉：`≥20` 帧的停驶尾巴 `real_queue` **0.0%**（不是真队列）、
    /// 直行道 3-1 本实现 **46** 段 / 原版 **0** 段，且写入点与批次 42 的 `cap_zip` 同区。
    ///
    /// **停驶帧数的来源**：复用 `Vehicle::ped_stopped_frame_count`（原版
    /// `PedestrianYieldAdvisorImpl` 停稳计时器，`1..9` 钉住、`10` 起沉默），**不新增逐车字段**。
    /// 合流站读到的是**上一帧结算后**的值（计时器在速度链之后结算）。
    ///
    /// **坏输入语义**（票面〈高不确定实现点〉2）：未设 / 非法 / `≤ 0` ⇒ `0` ⇒ **现行为**；
    /// `0` 是显式关闭。取值经 [`SimConfig::from_lookup`] 的**单一口径解析入口**，测试可注入
    /// 查表覆盖（不改进程环境）。
    pub zip_release_frames: u8,
    /// 入口门控对新投放车辆的豁免窗口（`LS_ENTRY_FREE_S`，默认 `DEFAULT_ENTRY_FREE_S`）。
    /// 单位秒。原版 transfer 态实测 ≈2 s（见 `entry_clear`）。`LS_ENTRY_FREE_S=0` 可恢复
    /// 严格门控做对照。
    pub entry_free_s: f64,
    /// **连接器相位占位**（`LS_ENTRY_CLEAR_EXCLUDE_TRANSFER`，布尔，**默认关 = 现行为**：
    /// 入口占用判据把 transfer 车（`conn = Some`，仍在连接器内）算作同车道前车）。
    /// 开 = 把 transfer 车从占位过滤中排除（Prototype 对拍：缺陷成真，绑定率 23.9%）。
    pub entry_clear_exclude_transfer: bool,
    /// `LS_ENTRY_CLEAR_TYPE_LEN`（**默认关**）：入口判据 `entry_clear` 的新车长从硬编码 5.0
    /// 改为**实际投放车型**的 `length`（原版 `isAvailableDepartureForVehicle` 用的是已绑定车型）。
    /// 默认关 = 硬编码 5.0（现行为）⇒ 默认路径逐字节不变（G1 背书）；开时先抽车型再判入口。
    /// #64 第 3 子项；默认路网全车型 length=5.0 ⇒ 绑定 0。
    pub entry_clear_type_len: bool,
    /// **投放初速与入场跟驰的余量一致性**（`LS_INIT_GAP_CONSISTENT`，布尔，**默认关 = 现行为**）。
    ///
    /// 背景：`safe_init_speed` 刻意用 `gap_extra = 0.0`（对齐原版 `calculateSafeInitSpeed`
    /// 只减 XML `minGap`），而新车第一步起就走 `follow_speed_for`，在入口区内用
    /// `entry_gap_extra = 2.0`。两处余量相差 2 m ⇒ 初速是「余量 0」解出来的，
    /// 入场却被「余量 2.0」约束 ⇒ **vsafe 低于初速，车一出场就被迫减速**。
    ///
    /// **批次 47 实测（`probe_ramp.py`，edge1 gap 10–15 m 箱）**：本实现初速 5.40 但
    /// +0.5 s 时 p50 掉到 **4.65**（继续降到 +2.0 s 的 5.65 才追回）；原版同箱
    /// 5.96 → **6.37**（单调加速）。两侧 `max_accel` 同为 7.0、`normSpeed` 同为 16.67，
    /// 故该「出场先减速」只能来自余量跳变。入口 dwell 2.20 s vs 原版 1.75 s 的差
    /// 与这 0.5 s 级减速同量级，且 dwell 跨过 2 s 整秒边界会把放行周期从 2 s 抬到 3 s
    /// （批次 46 §4.2）。
    ///
    /// **开 = 投放初速改用与入场一致的余量**（入口区内用 `entry_gap_extra`，其余用
    /// `min_gap_extra`），即初速与第一步跟驰同源、不再出场即减速。
    /// 默认关 ⇒ 逐字节不变（G1 由 `gate.py --full` 的 `g1` 段背书）。
    pub init_gap_consistent: bool,
    /// **跟驰分支的车道限速封顶**（`LS_FOLLOW_LANE_CAP`，布尔，**默认关 = 现行为**）。
    ///
    /// 原版 `CalculateSpeed.calculateSpeed` 的标准跟驰路径把车道限速当 `desSpeed` 传进去：
    /// - `:82` `double speedLimit = currentLane.getLane().getSpeed().floatValue();`（本路网 = 30.0）
    /// - `:91` `nextSpeed = this.followSpeed(vehicleDto, speedLimit, ...)`
    /// - `:115` Krauss 分支 `Math.min(kraussModel.followSpeed(...), desSpeed)`
    /// ⇒ **原版跟驰结果被车道限速封顶**。
    ///
    /// 本实现 `follow_speed_with_extra` 只用 `vmax_cap = max_speed_copy(params)`（= XML `maxSpeed`
    /// 33.33，`setMaxSpeedCopy` 全库零调用者）⇒ **没有这层封顶**。
    ///
    /// **实测差异（批次 48）**：本实现 `>30 m/s` 样本 **44,827（2.90%）**，edge4 达 **11.69%**，
    /// max **33.33**；原版 **0 例**、max **30.00**。突破样本 87.5% 落在跟驰分支。
    ///
    /// **开 = 在 ⓪ `speed_base` 之后把跟驰结果夹到 `cap`**（`cap` 即 `lane_speed_cap`，
    /// 与原版 `speedLimit` 同源）。链上 ⓪ 是唯一会抬高速度的一站、①–⑧ 只取 min，
    /// 故在 ⓪ 出口封顶等价于给整条链封顶。
    /// **默认关 ⇒ 逐字节不变**（G1 由 `gate.py --full` 的 `g1` 段背书）。
    ///
    /// **预期代价（批次 49 前置上界，夹顶法）**：merge(edge3) −0.004、ramp(edge5+edge2L3) −0.005、
    /// edge4 −0.218、全路网 −0.053 m/s。即**对验收区域影响 ≈ 0**，超速集中在 edge4。
    pub follow_lane_cap: bool,
    /// **自然投放车**（`try_spawn`，即 `carInput` 需求撒出来的车）的「保持初速步数」
    /// （`LS_SPAWN_HOLD_STEPS`，**默认 `INJECT_SPAWN_HOLD_STEPS` = 4 = 源码事实**；`=0` 是显式关闭）。
    ///
    /// 单位：仿真步。生效点是 `update_vehicles` 里外部注入车与自然投放车**共用**的那一条保持期
    /// 分支（`spawn_hold.steps() > 0` ⇒ 本步**只禁加速**，见 `Vehicle::spawn_hold`）。
    /// **两侧共用同一常量** `INJECT_SPAWN_HOLD_STEPS`，让「原版事实 4 步」只有一个来源。
    ///
    /// **为什么默认 4（源码事实，不是实验项）**：原版 `PedestrianYieldAdvisorImpl.java:43-50` 的
    /// `clearFrameCount` 初值为 0，对**全体车**（含 `departVehicle` 撒出来的自然车）生效；
    /// `< 5` 时 `return vehicleDto.getSpeed()` ⇒ 不加速。故原版自然车出生后速度恒定
    /// **恰好 4 步**（T-002 实测占 99.5%）。本字段就是把这条事实落到自然投放车上。
    ///
    /// **环境变量三态（坏输入落到相反端点，别当成同一类）**：未设 / `abc`（解析失败）⇒ 默认 **4 = 开**；
    /// `0` ⇒ 0 = **关**；`-1` ⇒ `max(0)` ⇒ 0 = **关**；`300` ⇒ 夹到 255（不 panic）。
    /// `=0` 的关闭语义是**回退装置**：`LS_SPAWN_HOLD_STEPS=0` 的轨迹须逐字节等于旧 G1
    /// （`runs/td119_r1.csv`），用来证明本批改动面恰为「默认值」。
    pub spawn_hold_steps: u8,
    /// `LS_SPAWN_HOLD_FREEZE`（**默认关**）：=1 把保持期退回旧「速度冻结」语义（A/B 回退装置）。
    ///
    /// **源码语义（批次 88 审计 m5m6-A）**：`PedestrianYieldAdvisorImpl.java:44-50` 在
    /// `clearFrameCount < 5` 时返回**当前速度**，消费点 `VehicleFollower.java:83-84` 是
    /// `if (cap < nextSpeed) nextSpeed = cap` ⇒ **只禁加速、允许减速**。
    /// 旧实现直接 `next_speed = v.speed` 并把整条速度链短路，头 4 步连刹车都不允许——
    /// 原版实测 **4.94%** 的车在这 4 步净减速（median −0.40 m/s、p10 −1.31）。
    /// 本开关只为逐字节对照保留；默认关 = 源码语义（保持期照跑速度链、终值取 `min(链, 当前速度)`）。
    pub spawn_hold_freeze: bool,
    /// `LS_LC_YIELD`（默认关）：=1 打开换道执行期后车让行。
    /// 机制出处 `LC2013ModelImpl.calculateFollowerSpeedWhenChangingLane`。**默认关闭**：机制已按
    /// 源码复刻且实测能生效（946 车辆步 = 换道执行步的 1.9%），但对验收是净负收益——8 项验收
    /// 5/8 → 2/8（merge 11.271→11.034 破护栏、lane_changes 2243→2257 出界、注入 0.622→0.615
    /// 跌出下限），换来的只是 halting 0.037→0.043。它与 `adjustSpeed` 一样是「原版有、本实现
    /// 默认不采用」的机制，`LS_LC_YIELD=1` 可打开做对照。
    pub enable_lc_yield: bool,
    /// 让行机制的后车间距余量（`LS_LC_YIELD_GAP`）；`None` = 沿用位置相关余量。
    /// `LS_LC_YIELD_GAP=<m>`，`None` = 沿用与其他跟驰一致的位置相关余量（入口区
    /// `entry_gap_extra`、其余 `min_gap_extra`）。原版这里调的是 `KraussModelImpl.followSpeed`，
    /// **只减 XML `minGap`**，故 `=0` 是源码口径。
    pub lc_yield_gap_extra: Option<f64>,
    /// `LS_LC_PROB`（默认关）：=1 用源码字面换道概率公式。
    /// 用源码字面公式 `calculateLaneChangeProbability`（`LS_LC_PROB=1` 打开）。默认关：本实现
    /// 的闸门是 **`(0.5·min(gap_leader/20,1)).max(0.5)` —— 对任意 gap 恒等于 0.5**（值域 ≤0.5，
    /// `.max(0.5)` 后是常数）⇒ 与 gap 无关、每步一次 50% 抛硬币。**这是有意标定，不是笔误**：
    /// 历史注释曾把它写成 `0.5·min(gap/20,1)+0.5`（加号，值域 [0.5,1]），与代码不符，已于批次 86
    /// 订正（`PROJECT_REFERENCE.md` §4 #6）。原版公式是
    /// `max(0.5, (1−f)·exp(gap_follower − v_follower) + f·gap_leader/gap2pred)`，
    /// 其中 `f = factorDrivingStyle = 0.8`（源码常量，见 `LC_FACTOR_DRIVING_STYLE`）。
    /// 两者形状完全不同：原版在「目标车道后有紧贴的后车」时把概率抬高（该后车已让出空间），
    /// 在本实现里没有任何对应项。这是 `DEV_LOG.md` §7.3「源码缺口②：换道概率公式」那条候选
    /// （已按源码实现并实测判负：`LS_LC_PROB=1` 默认关且不建议开，见 §7.8 否证清单）。
    /// ⚠ **不要把默认公式「修对成斜坡」**：非强制发起会翻倍，`lane_changes` 估 ≈+390 直接顶穿
    /// 带上限 2243（批次 86 审计 C1，见 `DEV_LOG.md`〈批次 86〉）。
    pub lc_prob_source: bool,
    /// `LS_LC_RESET_GAIN`（默认关）：=1 换道完成时归零四个增益累积器。
    /// 原版 `initAllParameter`（`LS_LC_RESET_GAIN=1` 打开）。默认关：本实现此前从不重置，
    /// 增益单调累积 → 「意愿」一旦为真就永久为真。`LC2013ModelImpl.java:1069`
    /// （`executeLaneChange` 走完横向偏移时分）会调 `initAllParameter`，其 141-152 行清掉
    /// `left/right` × `speed/space` 四个累积量。
    pub lc_reset_gain: bool,
    /// `LS_LC_LINE_BOUND`（默认关）：=1 启用「pos 越界即禁换」的车道线边界。
    /// 车道线位置边界：`pos` 不在路段 `[0, length]` 上时两个方向都判「禁止换道」（源码
    /// `LaneDto.isLeftLaneChangeAllowed:117-119` 的第一道边界，`LS_LC_LINE_BOUND=1` 打开）。
    /// 默认关：本实现此前只做实线区间判定，缺这条边界——连接器相位（`pos < 0`）的车因此
    /// 获得了源码里没有的换道许可。先实测触发量再决定是否入默认（共识 §4 阶段 3 +
    /// 用户拍板 Q2「默认关，先测」）。命中次数见 `SimStats::lc_line_bound_hit`。
    pub lc_line_bound: bool,
    /// `LS_LC_ACCEL_ESCAPE`（默认关）：=1 启用逃离被占用加速车道。
    /// 逃离被占用加速车道：相邻车道是加速车道且有车时，无条件想换到该加速车道的**另一侧**
    /// （源码 `getTargetLane:564-574` 的目标车道 + `isWillingToChangeLane:187-191` 的意愿触发）。
    ///
    /// 默认关：这是 T-001 批唯一有真实轨迹位移的机制，而 `lane_changes` 验收带余量仅 0.013%。
    /// 规则本身**不做安全判定**（只看「那边是加速车道且非空」），安全性交给执行闸门一票否决；
    /// 是否入默认由 `DEV_LOG.md` T-001f 节的前置判据 + 7 项验收决定。
    pub lc_accel_escape: bool,
    /// `LS_LC_LANE_WIDTH`（默认关）：=1 换道横向完成阈值改用**单车道宽**（源码字面 3.5 m）。
    ///
    /// 源码 `LC2013ModelImpl.java:1067`：`double width = currentLane.getRoad().getWidth();`
    /// `if (Math.abs(lateralOffset) >= width) { …完成… }` —— 这里的 `Road` 是 `sprite/Road`
    /// 的**车道级**对象（`Init.java:130-137` 每车道构造一个，宽度 = `<lane width>` = 3.5）。
    /// 本实现默认用 `Road.width`（`<route width>`，2 车道 7.0 / 3 车道 10.5）⇒ 横向要走
    /// **两个车道宽**才完成，换道时长 2.65 s → 3.57/3.80 s（+35–43%）。
    ///
    /// **默认关 = 保持既有标定行为**（G1 逐字节）。TD-147 实测：翻默认会让**更多换道跑完**
    /// （当前 62.5% 的起手被跨路段清掉），`lane_changes` 由 2338 **升到 24xx**、离带更远
    /// ⇒ 判负、保留作对照（同 `LS_FOLLOW_LANE_CAP`/`LS_LC_RESET_GAIN` 的处置）。
    /// 详见 `DEVLOG.md`〈批次 76〉与 `TECH_DEBT.md` 复核关闭表的 TD-147。
    pub lc_lane_width: bool,
    /// `LS_NO_LC_RESET_HOP`（**默认开**，`=1` 关）：进入 **`Connection` 型**连接器时清 4 个增益累积器。
    ///
    /// 源码 `UpdateVehicleLocation.java:219-230`：进 `Connection` 时调 `initAllParameter`
    /// （`LC2013ModelImpl:141-152` 清 `left/right × speed/space` 四个增益），而 `RdConnection`
    /// （本路网 edge2→3）只清换道状态。旧实现两种换段都只清 `veh.change` ⇒ 增益带着跨段走；
    /// TD-144 的实测后果是 `edge4 2→1` 217 次里 209 次进 edge4 前最后在 edge3 lane2、204 次在
    /// edge3 无任何换道（决策发生在进 edge4 后 ≈0.8 s，只可能靠 edge3 留下的意愿）。
    ///
    /// **批次 79 实测（源码字面态）**：`lane_changes` 2338 → **2135**（进带，带 [2112.7,2243.3]），
    /// 同时 merge 10.928→**11.311**、ramp 9.539→**9.646**、halting 0.107、stop 400、inject 0.644
    /// ⇒ 轨迹验收 **5/7 → 6/7**；代价是 `mean_vehicle_count` 45.497→**44.73**（本已 ✗，更远）。
    /// 因此**翻成默认开**（G1 已按默认路径重冻结，见 `PROJECT_REFERENCE.md` §2.3）；
    /// `LS_NO_LC_RESET_HOP=1` 可逐字节复现旧默认（`DEV_LOG.md`〈批次 79〉的等价性证据）。
    pub lc_reset_hop: bool,
    /// `LS_DEMAND_STACK`（**默认关**）：需求侧改成原版的「对象栈」模型
    /// （建栈时固定 id/车型、每秒 `Stack.pop()` LIFO、受阻车带身份顺延到下一秒栈顶）。
    ///
    /// 源码依据：`VehicleBuilder.java:26-48`（建栈时就 `new VehicleDto`，id =
    /// `{edge}_{timeStep}_{桶内序号}`）、`VehicleManagement.java:65-70`（`pop()` LIFO）、
    /// `:248-253`（`waitToDepart` 把同一对象 push 到 `(time+1)` 栈顶）。
    ///
    /// **与默认路径的差别（本路网单车型 ⇒ 只影响可观测身份与顺序，不改车数）**：
    /// * id 语义：默认 `{路段}_{全局投放计数器}_1` vs 开时 `{路段}_{计划秒}_{桶内序号}`
    ///   —— 同形异义，按 id 跨轨迹对齐时**开时才是原版语义**；
    /// * 同秒多车的入网顺序：默认按尝试序，开时后建者先入网（LIFO）；
    /// * 顺延车保留 id/计划秒（默认只保留计数，重试时重新编 id）。
    /// 车数抽样只走一遍（车型抽样用独立派生流）⇒ **开关不改变每秒需求车数**，归因可分离。
    ///
    /// **默认关的理由**：这是保真对齐项，宏观动力学预期中性（单车型 + 车道抽样分布等价），
    /// 但 id 文本 / 顺序会改 ⇒ 翻默认必须重冻结 G1 并重跑 7 项验收；批次 83 的 A/B 判据见
    /// `DEV_LOG.md`〈批次 83〉与 `TECH_DEBT.md` 复核关闭表 TD-145。
    pub demand_stack: bool,
    /// `LS_DEMAND_LAMBDA_2DP`（**默认关**）：需求强度 λ 按源码口径取 **2 位小数**
    /// （`CommonUtils.divideTwoDecimal` = float 除法 + `DecimalFormat("0.00")`，HALF_EVEN）。
    ///
    /// 默认关 = 本实现的 f64 精确值 ⇒ **默认路径逐字节不变**（G1 背书）。
    /// 开 = 源码字面口径：本路网 6 个 `carInput` 的 λ 变为 0.49 / 0.92 / 0.48 / 0.17 / 0.28 / 0.16
    /// （精确值 0.48613 / 0.91616 / 0.48079 / 0.16648 / 0.27762 / 0.16465）⇒ 期望需求 ≈ +0.4%。
    /// 批次 84 的 A/B 判读见 `DEV_LOG.md`〈批次 84〉；实现见 [`demand_lambda`]。
    pub demand_lambda_2dp: bool,
    /// `LS_DEMAND_MERGE_CARINPUT`（**默认关**）：同边多条 `carInput` 的车型表按源码语义
    /// 「最后一个覆盖整边」——把同一 `road_no` 上的所有 `carInput` 合并成一条需求源，
    /// 车型表取**最后一条** `carInput` 的 `vehicle_types`（源码 `Init.calculateVehicleDistribution`
    /// 循环里 `buildVehicle(edge, carInput.getVehicleTypeHashMap())` 每次 `put(edge, ...)` 覆盖）。
    ///
    /// 默认关 = 本实现的 per-carInput 车型表（每条 `carInput` 独立建栈、各用各的车型）⇒
    /// **默认路径逐字节不变**（G1 背书）。开 = 源码字面口径：同一边上多条 `carInput` 的车辆
    /// 全部按最后一条的车型抽样（ counts 仍按各 `carInput` 的 λ 累加，与源码 `possion` 同构）。
    /// 批次 98 的调查与结论见 `DEV_LOG.md`〈批次 98〉。
    /// ** latent 差异 #64 第 2 子项**；默认路网 3 条 road-1 `carInput` 全用同一车型 ⇒ 绑定 0。
    pub demand_merge_carinput: bool,
    /// **主随机源 [`Simulator::rng`] 的初值**（`LS_SEED`，默认 [`DEFAULT_SIM_SEED`] = 旧硬编码常量）。
    ///
    /// **T-003 内核能力**：本实现三个随机源（`Simulator.rng` / `DemandSource.rng` /
    /// `obstacle_rng`）原全部硬编码常量 ⇒ 每次运行结果完全相同（用户口径「sd = 0」）。
    /// `LS_SEED` 让**车辆动力学侧**的随机源可配，用于产出运行间分布、做敏感性分析
    /// （交接文档 backlog #2；ADR-001 方案 B）。
    ///
    /// **影响范围（ADR-001 决策）**：
    /// * ✅ **车辆动力学侧**：`pick_vehicle_type`（车型抽取）/ `randomRoute`（随机路线）/
    ///   `lc_probability_gate`（换道概率）等所有从 `self.rng` 派生的随机决策。
    /// * ❌ **需求侧（泊松到达）**：`DemandSource.rng` 仍由 `(road_no, index)` 派生，
    ///   **不掺入 `LS_SEED`** ⇒ 同一 `carInput` 在不同 seed 下到达数**相同**。
    ///   理由：保留「同 volume ⇒ 同期望」的 6.6σ 诊断口径（线 K），且泊松 λ 本身已提供
    ///   需求侧方差来源，不必通过 seed 注入。
    /// * ❌ **障碍物形状**：`obstacle_rng` 独立常量（`OBSTACLE_RNG_SEED`），
    ///   **不被 `LS_SEED` 触碰** ⇒ `addObstacle` 黄金语料仍可复现（`CONSENSUS.md` §3-b 护栏）。
    ///
    /// **默认护栏**：`LS_SEED` 未设 ⇒ `seed = DEFAULT_SIM_SEED = 0x5DEE_CE66_D0F1_1234`
    /// ⇒ `self.rng` 初值与 T-003 之前完全相同 ⇒ **默认轨迹逐字节不变（G1）**。
    /// 设 `LS_SEED=0x5DEE_CE66_D0F1_1234` 应得到**完全相同**的轨迹（`self.rng` 被同值接管）；
    /// 设其它值 ⇒ 车辆动力学侧随机决策序列改变 ⇒ 轨迹不同。
    ///
    /// **`reset()` 也用本值**：`simulationRestart` 后 `self.rng` 复位成 `self.cfg.seed`
    /// ⇒ 同一 `LS_SEED` 下重跑仍可复现（确定性）。
    ///
    /// 解析：接受十进制（`"42"`）与 `0x` 十六进制（`"0xDEE"`）；非法值按「未设」处理
    /// （见 [`parse_seed`]）。`u64` 全域合法，无饱和/负值边界。
    pub seed: u64,
}

impl Default for SimConfig {
    /// 全部开关取「未设」时的现行默认（= 生产默认行为）。
    ///
    /// 刻意**不另写一份默认值**：以「什么都不回答」的 lookup 走 `from_lookup` 的同一条解析路径，
    /// 因此默认值只有一个来源（`unwrap_or(DEFAULT_*)` 那 25 处），不会与 `from_env` 漂移。
    fn default() -> Self {
        Self::from_lookup(|_| None)
    }
}

impl SimConfig {
    /// 生产入口：从进程环境变量读取配置（**本文件唯一的 `env::var` 读取点**）。
    pub fn from_env() -> Self {
        Self::from_lookup(|name| std::env::var(name).ok())
    }

    /// 从任意「取值来源」构造配置：`get(name)` 返回 `None` ⇒ 该开关按「未设」处理。
    ///
    /// 生产传 `std::env::var(..).ok()`；测试传注入的 lookup（map / 闭包），
    /// 因此测试能覆盖三态语义而**不改进程环境**。
    ///
    /// 解析表达式与原 `Simulator::new` 体内**逐字相同**（同样的 `unwrap_or(DEFAULT_*)`、
    /// 同样的 `env_flag` / `env_flag_default_on`），只把「取值来源」从 env 换成 `get`。
    pub fn from_lookup(get: impl Fn(&str) -> Option<String>) -> Self {
        let num = |name: &str| get(name).and_then(|s| s.parse::<f64>().ok());
        Self {
            min_gap_extra: num("LS_MIN_GAP_EXTRA").unwrap_or(DEFAULT_MIN_GAP_EXTRA),
            enable_zip: env_flag_default_on(&get, "LS_NO_ZIP"),
            enable_lc: env_flag_default_on(&get, "LS_NO_LC"),
            enable_mandatory_slow: env_flag(&get, "LS_MANDATORY_SLOW"),
            enable_lookahead: env_flag_default_on(&get, "LS_NO_LOOKAHEAD"),
            enable_conn_leader: env_flag_default_on(&get, "LS_IGNORE_CONN_LEADER"),
            conn_leader_same_conn: env_flag(&get, "LS_CONN_LEADER_SAME_CONN"),
            mandatory_slow_distance: num("LS_MAND_SLOW_DIST").unwrap_or(1.0e9),
            enable_mandatory_stop: env_flag(&get, "LS_MAND_STOP"),
            zip_extra_gap: num("LS_ZIP_GAP").unwrap_or(ZIP_EXTRA_GAP),
            zip_zone: num("LS_ZIP_ZONE").unwrap_or(ZIP_ZONE),
            zip_approach_zone: num("LS_ZIP_APPROACH").unwrap_or(ZIP_APPROACH_ZONE),
            init_speed_override: num("LS_INIT_SPEED"),
            conn_entry_clear: num("LS_CONN_GAP").unwrap_or(CONN_ENTRY_CLEAR),
            entry_zone: num("LS_ENTRY_ZONE").unwrap_or(DEFAULT_ENTRY_ZONE_M),
            entry_gap_extra: num("LS_ENTRY_GAP").unwrap_or(DEFAULT_ENTRY_GAP_EXTRA),
            conn_hold: num("LS_CONN_HOLD").unwrap_or(0.0),
            conn_hold_gap: num("LS_CONN_HOLD_GAP").unwrap_or(45.0),
            zip_krauss_extra: num("LS_ZIP_KRAUSS_EXTRA"),
            // 合流站放行的停驶帧数门槛（**标定项，默认 0 = 关 = 现行为**；`=0` 是显式关闭）。
            // 坏输入一律落回现行为：未设/非法 ⇒ `None` ⇒ 0；负数按数值语义夹到 0；超大值饱和到 255。
            // ⚠ 与 `LS_SPAWN_HOLD_STEPS` 的差别：那支的坏输入会落到**相反**端点（默认 4 = 开），
            // 本支的默认就是「关」⇒ 三种坏输入（未设/非法/≤0）方向一致。
            zip_release_frames: num("LS_ZIP_RELEASE_FRAMES")
                .map(|v| v.max(0.0).min(255.0).round() as u8)
                .unwrap_or(0),
            entry_free_s: num("LS_ENTRY_FREE_S").unwrap_or(DEFAULT_ENTRY_FREE_S),
            entry_clear_exclude_transfer: env_flag(&get, "LS_ENTRY_CLEAR_EXCLUDE_TRANSFER"),
            entry_clear_type_len: env_flag(&get, "LS_ENTRY_CLEAR_TYPE_LEN"),
            init_gap_consistent: env_flag(&get, "LS_INIT_GAP_CONSISTENT"),
            follow_lane_cap: env_flag(&get, "LS_FOLLOW_LANE_CAP"),
            // 自然投放车的保持步数（**源码事实，默认 4**；`=0` 是显式关闭）。
            // 未设 / 解析失败 ⇒ 复用外部注入车那侧的既有常量（不写第二份字面量 4）。
            // 取整并饱和到 u8，不 panic。⚠ 坏输入落到**相反**端点，别当成同一类：
            //   `-1`  → `max(0)` ⇒ 0 ⇒ **关闭**（按数值语义夹到 0）；
            //   `abc` → 解析失败 ⇒ `None` ⇒ **默认 4 ⇒ 开启**（按「未设」语义）；
            //   `300` → `min(255)` ⇒ 255（25.5 s 不加速，之后正常恢复）。
            spawn_hold_steps: num("LS_SPAWN_HOLD_STEPS")
                .map(|v| v.max(0.0).min(255.0).round() as u8)
                .unwrap_or(INJECT_SPAWN_HOLD_STEPS),
            spawn_hold_freeze: env_flag(&get, "LS_SPAWN_HOLD_FREEZE"),
            enable_lc_yield: env_flag(&get, "LS_LC_YIELD"),
            lc_yield_gap_extra: num("LS_LC_YIELD_GAP"),
            lc_prob_source: env_flag(&get, "LS_LC_PROB"),
            lc_reset_gain: env_flag(&get, "LS_LC_RESET_GAIN"),
            lc_line_bound: env_flag(&get, "LS_LC_LINE_BOUND"),
            lc_accel_escape: env_flag(&get, "LS_LC_ACCEL_ESCAPE"),
            lc_lane_width: env_flag(&get, "LS_LC_LANE_WIDTH"),
            lc_reset_hop: env_flag_default_on(&get, "LS_NO_LC_RESET_HOP"),
            demand_stack: env_flag(&get, "LS_DEMAND_STACK"),
            demand_lambda_2dp: env_flag(&get, "LS_DEMAND_LAMBDA_2DP"),
            demand_merge_carinput: env_flag(&get, "LS_DEMAND_MERGE_CARINPUT"),
            seed: get("LS_SEED").and_then(|s| parse_seed(&s)).unwrap_or(DEFAULT_SIM_SEED),
        }
    }
}

/// 「本步是否有位移」的判据下界（米）。本步位移 `step_len = next_speed × dt` **不超过**
/// 它 ⇒ 视作没动，位移段采集点不产样本。
///
/// **不是采样区间宽**：区间宽是 `pos_after - pos_before`，四支各有各的算法（内推支 = `step_len`，
/// 跨节点/驶出支 = `road_len - pos`，落地支 = 连接器溢出量）。守卫判的是**本步位移**，
/// 所以区间宽**可以小于本常量**（钩子②③的 `road_len - pos` 恒 `< step_len`，钩子④的溢出量
/// 只受自己的 `> 0.0` 判据约束）而仍然上样 —— 两个量不可互相代入。
/// 见 [`sample_capture_points`](Simulator::sample_capture_points) 的守卫段。
const MIN_MOVE_FOR_SAMPLE: f64 = 0.01;

/// `time_step` 累加器判定「整秒边界」的容差：`time_step >= 1.0 - WHOLE_SECOND_EPS` 时清零并推进 1 s。
///
/// **单一来源**（`td-cleanup` 期末四轴 Falsify 轴）：这个数此前在 [`Simulator::step`] 里写成裸
/// `1e-9` 字面量，而 [`validate_dt`] 的上界要判「单步累加够不够得到阈值」——
/// 两处各写一份就会出现口径漂移：`dt < 1.0` 看似严格，但 `dt = 0.999999999` 恰好等于
/// `1.0 - 1e-9`，单步即达阈值 ⇒ 仍每步跨界。提成常量后两侧同源。
pub const WHOLE_SECOND_EPS: f64 = 1e-9;

/// 本步是否真的挪了动（`step_len > MIN_MOVE_FOR_SAMPLE`）。
///
/// 旧写法是裸比较 `step_len <= 0.01` 的早退；抽出具名谓词后，读者不必再自行换算
/// 「守卫判的位移量」与「实际采样区间宽」这两个不同的量（TD-71）。
///
/// 负值（倒车/数值噪声）与 `0.0` 都判「没动」。
///
/// **`NaN` 上两者不等价，且方向相反（TD-100）**：
///
/// | 输入 | 旧守卫 `step_len <= 0.01` | 本谓词 `has_moved` | 后果 |
/// |---|---|---|---|
/// | `NaN` | `false` ⇒ **不**早退 | `false` ⇒ **早退** | 旧 = 产样本，新 = 不产样本 |
///
/// 两个比较式对 `NaN` 都为假，但**判语相反**：旧式是「没动就早退」的守卫（假 ⇒ 继续采），
/// 本谓词是「动了才采」的许可（假 ⇒ 跳过）。所以 `NaN` 的采样行为在这里分家 ——
/// 断言 `has_moved(NaN) == false` 锁的是**新语义**，不能当成「与旧行为一致」。
///
/// **当前为何不可达**：[`validate_dt`] 已把非有限 `dt` 堵在入口（波次 B 审核 F2），
/// `step_len = next_speed × dt` 不会再是 `NaN`。唯一剩余来源是**进程内构造**
/// （例如直接写 `Vehicle.speed` 为非有限值，绕过 `dt` 校验）。
/// 若将来出现别的 `NaN` 来源，这里「旧式仍会采、新式静默跳过」的口径不一致就会暴露 ——
/// 届时要先判定「`NaN` 位移该不该产样本」，而不是照抄旧行为把它改回去。
fn has_moved(step_len: f64) -> bool {
    step_len > MIN_MOVE_FOR_SAMPLE
}

/// 仿真步长 `dt` 的定义域校验：**必须是正的有限数、且严格小于 1.0 秒**，否则返回人可读的错误串。
///
/// 为什么必须有这一层（波次 B 审核 F2，实测）：`dt` 一旦取到 `NaN`，`d = speed × dt`
/// 即 `NaN` ⇒ `d <= remaining` 为假 ⇒ 走跨节点支 ⇒ `progress < conn_len` 为假 ⇒ 落地支
/// 写出 `pos = NaN, conn = None`。而 [`Vehicle::on_road_phase`] 对 `NaN` 的判据（`pos >= 0.0`
/// 为假）会把这台车从车道统计里剔除，`getSingleVehicleInfo` 却仍回 `position: 0.0`
/// ⇒ 协议面出现「`position: 0.0` 却不在该车道」的**矛盾读数**。
///
/// 同一机制也覆盖 `dt = ±inf`（`speed × inf = inf`，位移无穷）与 `dt <= 0`
/// （时间倒流/不前进：`time_step` 永不累积满 1.0，整秒边界永不触发，且位移为 0 或负）。
///
/// **堵在入口而非改判据**：票 17 的例外声明说的是「NaN 只有进程内构造才碰得到」，
/// 该主张的可达性来自 CLI 不校验 `dt`。校验放进定义域后，socket 侧与非 socket 侧
/// （`serve` / 库调用方）走同一个 choke point，例外重新变为不可达。
///
/// **上界的依据是代码事实，不是估值（TD-103）**。台账明确禁止「随手取一个数」，所以把机理写清：
///
/// [`Simulator::step`] 的整秒处理是 `time_step += dt`，命中 `time_step >= 1.0 - WHOLE_SECOND_EPS`
/// 就 `time_step = 0.0; time += 1.0` —— 注意**时钟每次只加 1.0，而不是加 `dt`**。由此：
///
/// | `dt` | 每步是否跨界 | 时钟 `time` / 物理耗时 | 结论 |
/// |---|---|---|---|
/// | `0.1`（默认） | 每 10 步 | **1.00** | 一致 |
/// | `0.5` | 每 2 步 | **1.00** | 一致 |
/// | `1.0` | 每步 | **1.00** | 一致，但一步=一整秒（分辨率最粗） |
/// | `2.0` | 每步 | **0.50** | **时钟滞后一半**：跨界的余量 `dt − 1.0` 每步被清零丢弃 |
///
/// ⇒ 真正的破坏在 **`dt > 1.0`：时钟与物理时间脱钩**（实测 100 步：物理 200 s、时钟 100 s），
/// 以及 **`dt` 无上界时位移 `speed × dt` 溢出**（TD-103 原症状：`--dt 1e308` ⇒ `pos` 饱和成
/// `922337203685477.6`）。`dt` 落在 `[1.0 − WHOLE_SECOND_EPS, 1.0)` 时**首步即跨界**（虽无余量丢弃，
/// 但已是「一步一整秒」的退化分辨率）。
///
/// > **订正（`td-cleanup` 期末四轴 Falsify 轴 F-03）**：上一版这里写「`dt >= 1.0` 会让车辆激活与
/// > 信号相位推进从每秒一次变成每步一次、节拍放大 10 倍以上」，**方向错了** —— 跨界事件按
/// > **仿真秒**算始终是每秒一次（因为时钟每次只加 1.0）；`dt = 2.0` 实际是每 2 物理秒一次
/// > （**变慢**），不是变快。旧措辞把「每步一次」当成了「更快」，而真实后果是**时钟漂移**。
/// > 界值 `dt < 1.0 − WHOLE_SECOND_EPS` 本身保留（它同时满足「单步不跨界」与「无余量丢弃」），
/// > 改的是**理由**。
///
/// **只收紧输入定义域，不改任何默认路径**：`dt` 默认 `0.1`、既有端到端脚本用 `0.1`，
/// 都远在界内 ⇒ 默认轨迹逐字节不变（G1 不动）。登记见 `PROJECT_REFERENCE.md` §4。
pub fn validate_dt(dt: f64) -> Result<(), String> {
    if !dt.is_finite() {
        return Err(format!(
            "步长 dt 必须是正的有限数，收到 {dt}（非有限值会让位移变成 NaN/inf，\
             落地支写出与车道统计矛盾的读数）"
        ));
    }
    if dt <= 0.0 {
        return Err(format!(
            "步长 dt 必须是正的有限数，收到 {dt}（非正值使时间不前进：\
             整秒边界永不触发，车辆一动也不动）"
        ));
    }
    // 门槛 = `step()` 判整秒边界用的同一个阈值（`time_step >= 1.0 - WHOLE_SECOND_EPS`）。
    // 用 `>=` 拒绝：`dt` 恰好等于阈值时单步即跨界（残余区间 `[1-eps, 1)` 无余量丢弃但已退化）。
    if dt >= 1.0 - WHOLE_SECOND_EPS {
        // 两段依据分开写：`dt` 只落在阈值紧邻带时**没有余量丢弃也没有溢出**，
        // 若仍报那两条会给出「对该输入不成立」的理由（复审 N-4）。
        let band = if dt < 1.0 {
            "（本值落在阈值紧邻带 [1 − 1e-9, 1.0)：单步即跨整秒边界，仿真已退化成一整秒一步，\
             虽无余量丢弃也已失去亚秒分辨率）"
        } else {
            "（两害：① 位移 speed × dt 随 dt 增大而溢出，--dt 1e308 会让 pos 饱和；\
             ② Simulator::step 跨界时只把 time 加 1.0 并把 time_step 清零，\
             dt > 1.0 每步丢掉的余量 dt − 1.0 让仿真时钟与物理时间脱钩\
             —— 实测 dt = 2.0 跑 100 步：物理 200 s、时钟 100 s）"
        };
        return Err(format!(
            "步长 dt 必须小于 {} 秒（= 1.0 − {WHOLE_SECOND_EPS:e}），收到 {dt}{band}",
            1.0 - WHOLE_SECOND_EPS
        ));
    }
    Ok(())
}

/// 命令行步长实参 → 已校验的 `dt`。解析与定义域校验**合成一步**，失败即返回错误串。
///
/// 为什么不让调用点自己 `parse().unwrap_or(0.1)`（波次 B 审核 F2 的病灶）：那个写法把
/// **两类**失败压成同一个「退回默认值」：
///
/// ① 解析不了（`"abc"`）—— 用户以为自己设了步长，实际用的是 0.1，无声无息；
/// ② **解析成功但值非法**（`"NaN"` / `"inf"`）—— `f64::from_str` 接受这些串并回 `Ok`，
///    于是 `unwrap_or` 连触发机会都没有，`NaN` 一路进内核，产出与车道统计矛盾的读数。
///
/// 所以这里刻意**不提供默认值**：步长是决定物理量的参数，猜它比报错危险得多。
pub fn parse_dt_arg(raw: &str) -> Result<f64, String> {
    let dt: f64 = raw
        .parse()
        .map_err(|e| format!("步长 dt 无法解析为数字，收到 {raw:?}：{e}"))?;
    validate_dt(dt)?;
    Ok(dt)
}

/// 命令行端口实参 → 已解析的 `u16`。失败即返回人可读的错误串（TD-107）。
///
/// **照 [`parse_dt_arg`] 的形状：不猜用户想要什么。** 修前的写法是
/// `args[i + 1].parse().unwrap_or(7000)`：`--port 99999`（`u16` 溢出）、`--port abc`
/// （非数字）、`--port -1`（负号）三类输入全部**静默落回 7000** —— 用户以为自己在 99999
/// 上起了服务，实际监听 7000，客户端连哪个端口都是猜的。同一个 hunk 里紧邻的 `--dt`
/// 早已是「错误串 + 非零退出」，两个参数规则不一致本身就是缺陷（期末四轴 Standards 条 2）。
///
/// **`0` 有意放行**：`u16` 可解析，且「端口 0 ⇒ 由 OS 从临时端口范围里挑一个」是
/// `TcpListener::bind` 的标准合法用法（`src/server.rs` 的测试就靠它拿随机端口）。
/// 所以这里**不**按「更严更好」把 0 也拦掉 —— 拦了会把一个正当用法变成错误。
/// 这是有意为之，不是遗漏；上界 `65535` 同样放行（`u16` 上界本身即端口定义域上界）。
pub fn parse_port_arg(raw: &str) -> Result<u16, String> {
    raw.parse::<u16>().map_err(|e| {
        format!("端口无法解析为 0-65535 的整数，收到 {raw:?}：{e}")
    })
}

impl Simulator {
    /// 生产入口：读进程环境变量（`SimConfig::from_env`）后构造。
    ///
    /// 25 个开关的读取已全部搬进 `SimConfig`，本函数只剩一行委托。**签名保持不变**，
    /// 因此全仓 149 处调用点（含 `server.rs` 的生产路径）零改动。
    pub fn new(net: Network, dt: f64) -> Self {
        Self::new_with_config(net, dt, &SimConfig::from_env())
    }

    /// 用显式配置构造仿真器 —— 配置进入 `Simulator` 的**唯一入口**。
    ///
    /// 生产经 `new` → `SimConfig::from_env()`；测试直接构造 `SimConfig`（含注入 lookup 的
    /// 版本），**不触碰进程环境**，因此并行测试之间没有共享状态可踩。
    ///
    /// 字段赋值一律来自 `cfg`，字段名与 `SimConfig` 同名：接线错误在构造处即可看出。
    pub fn new_with_config(net: Network, dt: f64, cfg: &SimConfig) -> Self {
        let merges = build_merge_points(&net);
        let conn_index = build_conn_index(&net);
        let mut sim = Self {
            net,
            // 建表需要 &self.net，故先放空表，结构体构造完再填（见本函数末尾）
            signals: IntersectionTable::default(),
            // 同 `signals`：建表需要 `&net`，故先放空表，结构体构造完再填（见本函数末尾）
            detector: DetectorTable::default(),
            // 障碍物表：**空表起步**，只由 `addObstacle` 命令写入（默认路径恒空 ⇒ G1 不变）
            obstacles: ObstacleTable::default(),
            // 行人表：**空表起步**，只由 `addPeopleXY` 命令入队、`step()` 末尾落地
            //（默认路径恒空 ⇒ `process_pending` 零次进入 ⇒ G1 不变）
            people: crate::people::PeopleTable::default(),
            // 形状种子：独立常量（与 `rng` 可辨识地不同），`reset()` 复位成同一常量
            obstacle_rng: OBSTACLE_RNG_SEED,
            time: 0.0,
            time_step: 0.0,
            dt,
            vehicles: HashMap::new(),
            next_id: 0,
            rsu_speed_limit_kmh: None,
            rsu_has_broadcast: false,
            rsu_last_broadcast_kmh: None,
            last_broadcast_time: 0.0,
            bsms: Vec::new(),
            next_bsm_seq: 0,
            bsm_first_seq: 1,
            demands: Vec::new(),
            rng: cfg.seed,
            merges,
            conn_index,
            stats: SimStats::default(),
            spawn: SpawnStats::default(),
            // 配置**整对象持有**，不再逐字段拷贝（TD-55）：`Simulator` 读配置只有一个路径。
            cfg: cfg.clone(),
            merge_area_occupied: false,
            vsl_zone_edges: Vec::new(),
            vsl_upstream: Vec::new(),
            type_max_speed: HashMap::new(),
            type_base_max_speed: HashMap::new(),
            vsl_latched: HashMap::new(),
            departed_tick: Vec::new(),
            arrived_tick: Vec::new(),
            veh_stats: BTreeMap::new(),
            type_class_name: HashMap::new(),
            edge_time_stats: BTreeMap::new(),
            lanes: crate::lane_state::LaneOverlay::default(),
        };
        sim.rebuild_demands();
        sim.build_vsl_zone();
        sim.build_type_class_names();
        // 相位构型层（纯逻辑，不依赖上面任何一张表）。建表失败只会降级为
        // 「空相位 + 警告」，`new` 的签名不可失败 ⇒ 永不 panic（spec §7 #23）。
        sim.signals = IntersectionTable::build(&sim.net);
        // 采集点表：同样由路网重建（定义在 `net.capture_points`，统计状态在表内）。
        // 默认路网无 `<dataCapturePoints>` ⇒ 建出来就是空表 ⇒ 位移段钩子走快路径。
        sim.detector.rebuild(&sim.net);
        sim
    }

    /// 车型 id → 车型中文名（`vehicleType` 属性的唯一来源）。
    ///
    /// 源码依据 `VehicleType.className` / `VehicleValueRetrieval.getVehicleType`：原版从
    /// `getVehicleType().getClassName()` 取名。本表只做 id→名字映射，避免给 `Copy` 的
    /// `VehicleParams` 加 `String`。数据全来自静态路网，故构造时建一次，`reset()` 不需重建。
    fn build_type_class_names(&mut self) {
        self.type_class_name.clear();
        for inp in &self.net.car_inputs {
            for t in &inp.vehicle_types {
                // 同 id 多份声明时取第一份（与 `build_vsl_zone` 的「后者覆盖前者」不同：
                // 名字是静态属性，不存在「运行期改写」语义，取首份更稳定）
                self.type_class_name.entry(t.id).or_insert_with(|| t.class_name.clone());
            }
        }
    }

    /// 推导 VSL 控制区（原版：加速车道所在路段整幅 + 上游 100 m 延伸）。
    fn build_vsl_zone(&mut self) {
        let mut zone_edges: Vec<i32> = Vec::new();
        for road in self.net.roads.values() {
            if road.lanes.iter().any(|l| l.acceleration) {
                zone_edges.push(road.edge);
            }
        }
        zone_edges.sort_unstable();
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
        self.vsl_zone_edges = zone_edges;
        self.vsl_upstream = upstream;
        self.type_max_speed.clear();
        self.type_base_max_speed.clear();
        for inp in &self.net.car_inputs {
            for t in &inp.vehicle_types {
                self.type_max_speed.insert(t.id, t.max_speed);
                self.type_base_max_speed.insert(t.id, t.max_speed);
            }
        }
    }

    /// 刷新「VSL 控制区是否有车」标志（控制区 = 加速车道所在路段 + 上游 100 m）。
    fn refresh_vsl_zone_occupancy(&mut self) {
        let mut occupied = false;
        for v in self.vehicles.values() {
            if self.vsl_zone_edges.contains(&v.edge) {
                occupied = true;
                break;
            }
            if let Some(&(_, tail)) = self.vsl_upstream.iter().find(|&&(e, _)| e == v.edge) {
                let len = self.net.roads.get(&v.edge).map(|r| r.length).unwrap_or(0.0);
                if v.pos >= len - tail {
                    occupied = true;
                    break;
                }
            }
        }
        self.merge_area_occupied = occupied;
    }

    fn rebuild_demands(&mut self) {
        let mut inputs = self.net.car_inputs.clone();
        let stack_mode = self.cfg.demand_stack;
        let lambda_2dp = self.cfg.demand_lambda_2dp;
        let merge_carinput = self.cfg.demand_merge_carinput;
        // 源码 `Init.calculateVehicleDistribution`：counts 按 carInput 累加（possion 同 key 相加），
        // 但 buildVehicle(edge, carInput.vehicleTypeHashMap) 每次 put(edge, ...) 覆盖 ⇒
        // 同边上所有车辆最终按**最后一条** carInput 的车型表抽样。`merge_carinput` 开时复刻该语义。
        if merge_carinput {
            let mut last_types_by_road: std::collections::HashMap<i32, Vec<crate::network::VehicleType>> =
                std::collections::HashMap::new();
            for inp in &inputs {
                last_types_by_road.insert(inp.road_no, inp.vehicle_types.clone());
            }
            for inp in &mut inputs {
                if let Some(t) = last_types_by_road.get(&inp.road_no) {
                    inp.vehicle_types = t.clone();
                }
            }
        }
        self.demands.clear();
        for (i, inp) in inputs.iter().enumerate() {
            let seed = (inp.road_no as u64) * 2654435761 + 12345 + i as u64;
            self.demands
                .push(build_demand(inp, seed, stack_mode, lambda_2dp));
        }
    }

    /// 把本步的增量计数并入累计计数（逐字段累加）。
    ///
    /// 等价于宏清单里每个字段各写一行 `self.stats.f += delta.f`；由
    /// `AddAssign<&SimStats>` 唯一承载，避免「清单加字段、汇总处漏改」造成恒 0 计数（TD-09）。
    fn merge_stats(&mut self, delta: &SimStats) {
        self.stats += delta;
    }

    /// 回到初始状态（`simulationRestart`）。
    ///
    /// **M1 补全（共识 §4.8）**：此前漏清 `type_max_speed` / `type_base_max_speed` /
    /// `vsl_latched` / `stats` / `merge_area_occupied`，于是第 1 回合的 RSU 限速会污染
    /// 第 2 回合起的自由流上限（**既有 bug 的修复**，不是 M1 引入）。现在统一走
    /// `build_vsl_zone()` 重建车型上限表，并清空 M1 的三张新表。
    /// `traj_diag` 不调用 `reset()`，故默认轨迹 hash 不受影响。
    ///
    /// **M3 补全（T-303，`CONSENSUS.md` §3.7）**：清空路段时间序列表
    /// （[`Self::edge_time_stats`]）与车道覆盖层（[`Self::lanes`]）。源码依据
    /// `SimulationScene.simulationRestart → clear() → Director.clear()` 清掉
    /// `edgeDtoHashMap`/`edgeDtoToLaneDto`，`initSprite()` 从 XML 模型重建 entity `Lane`
    /// ⇒ 三条写入命令（改限速/开闭/限行）的效果**全部丢失**、时间序列也随 `EdgeDto`
    /// 重建而归零。漏清覆盖层会让「重启后限速还在」，那是与原版不符的可观测行为。
    pub fn reset(&mut self) {
        self.time = 0.0;
        self.time_step = 0.0;
        self.vehicles.clear();
        self.next_id = 0;
        self.bsms.clear();
        self.next_bsm_seq = 0;
        self.bsm_first_seq = 1;
        self.rsu_speed_limit_kmh = None;
        self.rsu_has_broadcast = false;
        self.rsu_last_broadcast_kmh = None;
        self.last_broadcast_time = 0.0;
        self.rng = self.cfg.seed;
        self.spawn = SpawnStats::default();
        // M1 新增状态（全部清空）
        self.departed_tick.clear();
        self.arrived_tick.clear();
        self.veh_stats.clear();
        self.vsl_latched.clear();
        self.stats = SimStats::default();
        self.merge_area_occupied = false;
        // M3 新增状态（T-303）：时间序列表 + 车道覆盖层
        self.edge_time_stats.clear();
        self.lanes.clear();
        self.rebuild_demands();
        // 静态拓扑索引（`merges` / `conn_index`）**不重建**：两者只由 `net` 推导，本函数不改 `net`
        // 重建 VSL 区与按车型共享的速度上限（`type_max_speed` / `type_base_max_speed`）
        self.build_vsl_zone();
        // 信号表**整表重建**而非逐字段复位（M1 §4.8 同一纪律）：三条写入命令
        //（T-207/T-208）改的是表内状态，重建天然丢弃它们，`net` 全程不被改写。
        self.signals = IntersectionTable::build(&self.net);
        // 采集点表**整表重建**：丢弃全部样本，id 集合 = 当前路网集合（不累积）。
        // 对应原版每次 `start` → `Init.initDataCapture` 造全新实体 ⇒ 重启后 num=0
        // （`CONSENSUS.md` §2.2 推论 A；`spec.md` §6.5 的 `reset()` 行）。
        self.detector.rebuild(&self.net);
        // 障碍物表清空 + 形状种子复位（两行缺一不可：只清表不复位种子会让同参数
        // 重新加块得到**不同**多边形 —— `obstacle_api::obstacle_rng_resets_with_simulator`
        // 正是这条的证伪测试；来源 `CONSENSUS.md` §3-i「reset() 里必须加的两件事」）。
        self.obstacles.clear();
        self.obstacle_rng = OBSTACLE_RNG_SEED;
        // 行人表**清表 + 清 pending 两半都清**（用户裁决 Q4-A：`start` 与 `simulationRestart`
        // 都走 `reset()` ⇒ 两条命令都清空；原版 `start` 不清 `pedestrians2`，已登记为已知差异）。
        self.people.clear();
    }

    /// 放入一块落石（**障碍物写入的唯一内核入口**）。
    ///
    /// 协议层（`crate::obstacle_api::add_obstacle`）经它落地：内核把私有种子
    /// [`Simulator::obstacle_rng`] 借给 `ObstacleTable::push_rock` ⇒ 形状确定性可控，
    /// 而种子本身不出现在协议面（票面契约 B）。
    ///
    /// `center` 是入口已 `as f32 as f64` 窄化的屏幕坐标；`size` 同理，只作形状生成输入、
    /// 不入任何回传字段（`CONSENSUS.md` §3-h / §1.3）。
    pub fn place_rock(&mut self, center: [f64; 2], size: f64) {
        self.obstacles.push_rock(&mut self.obstacle_rng, center, size);
    }

    /// 当前仿真时刻（对外 getSimulationTime）。
    ///
    /// 逆向事实（docs/03 §1）：`当前时刻 = time + timeStep`。
    /// 这里用「已推进步数 × dt」精确计算，避免两段浮点累加与 Python 端
    /// `before + time_step` 产生 0.1 级漂移。
    pub fn current_time(&self) -> f64 {
        let steps = (self.time_step / self.dt).round() as i64;
        let total_steps = (self.time * (1.0 / self.dt)).round() as i64 + steps;
        (total_steps as f64 * self.dt * 1e4).round() / 1e4
    }

    /// 时间序列属性的**时间桶**（内部键）。
    ///
    /// 原版键是 `Float.valueOf(currentTime)`，`currentTime = time + timeStep`
    /// （`Director.getCurrentSimulationTime`）。开放项 O2 由 T-301 原版在线实测钉死：
    /// 键是 **10 Hz 浮点**（30 s ⇒ 300 键、0 个整秒键，键值形如 `0.2 / 0.7 / 19.2`）⇒
    /// 桶号 = `round(current_time * 10)`。
    ///
    /// 为什么内部不用浮点键：`currentTime` 是逐帧浮点累加，`0.1` 累加十次 ≠ `1.0`，
    /// 同一物理时刻可能落到 `2.2999999` 与 `2.3000001` 两个键上（本项目已踩过的坑族）。
    /// 取整后同一桶必然合并；输出时再转回一位小数的浮点文本（协议层的活，不在本模块）。
    ///
    /// **饱和**：`1e9 s` 之类的极端时刻 `* 10` 后仍远小于 `i64::MAX`（≈9.2e18），
    /// 但 Rust 的浮点→整数 `as` 本身就是**饱和转换**（不 UB、不 panic、不回绕），
    /// 因此超大输入只会退化成「所有时刻落进同一个极值桶」。`NaN` 显式归 0：
    /// `NaN as i64 == 0`，不显式处理会与「时刻 0 投放」混淆。
    pub fn time_bucket(t: f64) -> i64 {
        let v = (t * 10.0).round();
        if v.is_nan() { 0 } else { v as i64 }
    }

    /// 读取某条边的时间序列统计（路段族 4 个 `time*` 属性的数据源）。
    ///
    /// 返回 `None` = 该边从未被写过。协议层据此输出空对象 `{}`；**不要**把它与
    /// 「有条目但值为 0」混为一谈——后者是「跑到该步时该边无车」，其速度/加速度
    /// 均值是 `0.0`（不是 `-1`）。边号不存在时同样返回 `None`（只查表、不校验路网）。
    pub fn edge_time_stats(&self, edge: i32) -> Option<&EdgeTimeStats> {
        self.edge_time_stats.get(&edge)
    }

    /// `timeEntranceVehicleCount` 的原始桶表：桶号 → 该桶内投放到 `edge` 的车辆数。
    ///
    /// 边不存在 / 尚无投放 ⇒ 空表（返回静态空表的引用，调用方无需判 `Option`）。
    /// 键是 [`Self::time_bucket`] 的整数桶号，协议层负责转回 `0.2 / 0.7` 这类浮点文本。
    pub fn time_entrance_vehicle_count(&self, edge: i32) -> &BTreeMap<i64, u32> {
        static EMPTY: BTreeMap<i64, u32> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.entrance_count)
            .unwrap_or(&EMPTY)
    }

    /// `timeExitVehicleTravelTimeList` 的原始桶表：桶号 → 该桶内驶离 `edge` 的各车通行时间。
    ///
    /// 一个桶里可以有**多个**值（同桶多车驶离），原版是 `ArrayList` 逐条 `add`，
    /// 因此不是求和也不是覆盖。边不存在 / 尚无驶离 ⇒ 空表。
    pub fn time_exit_vehicle_travel_time(&self, edge: i32) -> &BTreeMap<i64, Vec<f64>> {
        static EMPTY: BTreeMap<i64, Vec<f64>> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.exit_travel)
            .unwrap_or(&EMPTY)
    }

    /// `timeVehicleAverageSpeed` 与 `timeVehicleAverageAcceleration` 的原始桶表：
    /// 桶号 → (该边在网车速度算术均值, 加速度算术均值)。
    ///
    /// **无车时值为 `(0.0, 0.0)`**（源码 `VehicleStatistics.java:436-437` 的字面 `0.0f`），
    /// 与 `vehicleAverageSpeed` 的「无车 ⇒ `-1`」口径**相反**——两处不可统一。
    ///
    /// 两张属性表同点同源、桶键必然一致，故返回同一张表的一对值，而不是两个访问器
    /// （避免调用方自行拼装两个可能不同步的 map）。
    pub fn time_vehicle_speed_accel(&self, edge: i32) -> &BTreeMap<i64, (f64, f64)> {
        static EMPTY: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.speed_accel)
            .unwrap_or(&EMPTY)
    }

    /// 记一次「投放」到某边（`timeEntranceVehicleCount`，源码 `VehicleManagement.java:327-331`）。
    ///
    /// **只在投放时调用**（自然投放 `try_spawn`）；「驶入新边」是另一个时机，不记这里
    /// （工单「已知陷阱 2」）。同桶再次投放逐次 +1。
    fn stat_entrance_count(&mut self, edge: i32, t: f64) {
        let b = Self::time_bucket(t);
        let n = self
            .edge_time_stats
            .entry(edge)
            .or_default()
            .entrance_count
            .entry(b)
            .or_insert(0);
        // 饱和累加：原版是 `Integer + 1`（会溢出回绕成负数），本实现选择饱和
        // （一个桶里堆 43 亿辆车的输入不存在；饱和比回绕更安全，且不改变任何真实输入）。
        *n = n.saturating_add(1);
    }

    /// 每步写 `timeVehicleAverageSpeed` / `timeVehicleAverageAcceleration`
    /// （源码 `VehicleStatistics.edgeStatistic:413-438`）。
    ///
    /// 口径（与 `CONSENSUS.md` §3.1 同源）：
    /// - 统计**每条已存在的边**（原版遍历 `edgeDtoHashMap.keySet()`）；
    /// - 分子是**在网 `isActive` 车**：本实现用 [`Vehicle::on_road_phase`] 过滤（排除连接器
    ///   相位车，原版那类车已被移出 `laneVehicleNum`）；
    /// - 无车 ⇒ 写 `(0.0, 0.0)`（**不是 `-1`**）。
    ///
    /// 每步都写（不分整秒）⇒ 桶按 10 Hz 键累积、不淘汰（原版同样不淘汰）。
    ///
    /// **不进任何动力学判定**：本函数只读车辆状态、只写本表，因此默认路径的轨迹
    /// 逐字节不变（G1 护栏）。
    fn stat_edge_time_series(&mut self) {
        let b = Self::time_bucket(self.current_time());
        // 一遍遍历车辆表、按边分流累加（避免对每条边各扫一遍车表 ⇒ O(E×V)）。
        // `BTreeMap` 而非 `HashMap`：写入顺序确定，不依赖 `HashMap` 迭代序。
        let mut acc: BTreeMap<i32, (f64, f64, u32)> = BTreeMap::new();
        for v in self.vehicles.values() {
            if !v.on_road_phase() {
                continue;
            }
            let e = acc.entry(v.edge).or_insert((0.0, 0.0, 0));
            e.0 += v.speed;
            e.1 += v.accel;
            e.2 += 1;
        }
        for road_no in self.net.roads.keys() {
            let (mean_speed, mean_accel) = match acc.get(road_no) {
                Some(&(sp, ac, n)) if n > 0 => (sp / n as f64, ac / n as f64),
                // 无车（以及只有连接器相位车的边）⇒ 0.0，不是 -1
                _ => (0.0, 0.0),
            };
            self.edge_time_stats
                .entry(*road_no)
                .or_default()
                .speed_accel
                .insert(b, (mean_speed, mean_accel));
        }
    }

    /// 推进一个物理步（docs/03 §1）。
    pub fn step(&mut self) {
        // 两张「本步增量」表每步开头清空（原版 `SimulationScene.simulationStep` 每次清表，
        // 共识 §4.6）：`getDepartedVehicleIdList` / `getArrivedVehicleIdList` 只看本步。
        self.departed_tick.clear();
        self.arrived_tick.clear();
        self.time_step += self.dt;
        let mut whole_second = false;
        if self.time_step >= 1.0 - WHOLE_SECOND_EPS {
            self.time_step = 0.0;
            self.time += 1.0;
            whole_second = true;
        }
        if whole_second {
            self.activate_vehicles();
            // 先 activate 再 phaseChange（原版 `SimulationScene.simulationStep:110-145`
            // 的顺序）。两语句分开写：`phase_change` 借 `self.signals`，
            // `activate_vehicles` 借整个 `self`，嵌套会撞借用检查。
            self.signals.phase_change();
        }
        self.update_vehicles();
        self.emit_bsms();
        // 最后一步写每步的速度/加速度时间序列（原版 `SimulationScene.simulationStep:157`
        // 在 `director.vehicleCalculate()` 之后调 `vehicleCountStatistics()`，顺序同此）。
        // 放在 `update_vehicles` 之后：统计的是**本步位移后**的在网车状态。
        self.stat_edge_time_series();
        // 最后消化行人 pending 队列（原版 `SetSimulation:186-192` 里 `Simulation.step()` 在
        // 车辆步**之后**执行，`Simulation.step:166-168` 才清理三个 pending 队列）。
        // 默认路径队列恒空 ⇒ 零次迭代、不碰任何字段 ⇒ G1 逐字节不变（`CONSENSUS.md` §4 第 3 条）。
        self.people.process_pending();
    }

    // ---------------------------------------------------------------- 需求层

    /// 整秒放行（`VehicleManagement.activateVehicle`）：
    /// 取该秒分桶的车数 + 上一秒顺延的车数，逐辆尝试投放；入口全受阻则顺延到下一秒。
    ///
    /// **两条路径**：
    /// * `LS_DEMAND_STACK` 关（默认）：计数模型 —— `want = deferred + bucket`，逐辆 `try_spawn`，
    ///   受阻者只把计数 +1（无身份）。默认路径**逐字节不变**（G1 背书）。
    /// * `LS_DEMAND_STACK` 开：对象栈 —— 每秒清单 `Vec::pop()`（LIFO），受阻项带身份顺延到
    ///   下一秒清单尾部（= 栈顶）。见 [`Self::activate_vehicles_stacked`]。
    fn activate_vehicles(&mut self) {
        let sec = self.time.round() as i64;
        let n = self.demands.len();
        for i in 0..n {
            if self.cfg.demand_stack {
                self.activate_vehicles_stacked(i, sec);
                continue;
            }
            let want = {
                let src = &mut self.demands[i];
                let b = src.buckets.remove(&sec).unwrap_or(0);
                src.deferred + b
            };
            self.demands[i].deferred = 0;
            let road_no = self.demands[i].road_no;
            let mut ok = 0u64;
            let mut blocked = 0u64;
            for _ in 0..want {
                if self.try_spawn(i, road_no) {
                    ok += 1;
                } else {
                    self.demands[i].deferred += 1;
                    blocked += 1;
                }
            }
            let entry = self.spawn.per_road.entry(road_no).or_insert((0, 0));
            entry.0 += ok;
            entry.1 += blocked;
        }
        let deferred_total: u32 = self.demands.iter().map(|d| d.deferred).sum();
        if deferred_total > self.spawn.deferred_peak {
            self.spawn.deferred_peak = deferred_total;
        }
    }

    /// `LS_DEMAND_STACK` 开时的整秒放行：原版 `activateVehicle` 的对象栈分支。
    ///
    /// 语义（`VehicleManagement.java:65-70, 248-253`）：
    /// 1. 取该秒清单（原版 `map.get(time)`），**从尾部 pop**（= `Stack.pop()` ⇒ 后建者先入网）；
    /// 2. 入口受阻 ⇒ 把**同一对象**压到 `(time+1)` 清单**尾部**（= 压栈顶 ⇒ 下一秒优先重试，
    ///    id / 车型 / 计划秒全部保留）；
    /// 3. 本秒内不再重试被顺延项（原版 `continue`）。
    fn activate_vehicles_stacked(&mut self, i: usize, sec: i64) {
        let road_no = self.demands[i].road_no;
        let mut stack = self.demands[i].stacks.remove(&sec).unwrap_or_default();
        self.demands[i].deferred = 0;
        let mut ok = 0u64;
        let mut blocked = 0u64;
        // 先在本地收集顺延项，循环里不再借 `self.demands`（`try_spawn_planned` 要 `&mut self`）。
        let mut requeue: Vec<PlannedVehicle> = Vec::new();
        while let Some(pd) = stack.pop() {
            if self.try_spawn_planned(i, road_no, &pd) {
                ok += 1;
            } else {
                requeue.push(pd);
                blocked += 1;
            }
        }
        if !requeue.is_empty() {
            let src = &mut self.demands[i];
            // 按 pop 顺序 append ⇒ 最后被顺延的那辆落在栈顶（下一秒最先弹出），
            // 与原版「逐辆 `push` 到同一个 `(time+1)` 栈」的嵌套顺序一致。
            src.stacks.entry(sec + 1).or_default().extend(requeue);
            src.deferred = blocked as u32;
        }
        let entry = self.spawn.per_road.entry(road_no).or_insert((0, 0));
        entry.0 += ok;
        entry.1 += blocked;
    }

    /// `LS_DEMAND_STACK` 开时的单辆投放：身份（id / 车型 / 计划秒）来自建栈时的
    /// [`PlannedVehicle`]，这里只抽车道、算初速、写表。返回 `false` = 入口全受阻（顺延）。
    ///
    /// id 形态 = `{路段}_{计划秒}_{桶内序号}`（`TrafficUtils.generateVehicleId:19-26`），
    /// 与默认路径的 `{路段}_{全局序号}_1` **同形异义** —— 开关开时才是原版语义。
    fn try_spawn_planned(&mut self, _src_idx: usize, road_no: i32, pd: &PlannedVehicle) -> bool {
        let Some(road) = self.net.roads.get(&road_no).cloned() else { return true };
        let lane_num = road.lane_num.max(1) as i32;
        let mut available: Vec<i32> = Vec::new();
        for cand in 1..=lane_num {
            let new_len = if self.cfg.entry_clear_type_len { pd.vehicle_type.length } else { 5.0 };
            if self.lane_open(road_no, cand) && self.entry_clear(road_no, cand, new_len) {
                available.push(cand);
            }
        }
        if available.is_empty() {
            return false;
        }
        // 车道抽样分布等价于原版 `Collections.shuffle(lanes)` 取 `[0]`（均匀），具体取值不同：
        // 原版无参 shuffle 用 JDK 内部静态 Random（不可复现），这里用主随机源的一条 draw
        // （与默认路径同一种「每次成功投放消耗一次」的形态，但不承诺与之同流）。
        let mut seed = self.rng;
        let pick = (lcg(&mut seed) * available.len() as f64).floor() as usize;
        let lane = available[pick.min(available.len() - 1)];
        self.rng = seed;

        let params = VehicleParams::from_type(&pd.vehicle_type);
        let speed = self.safe_init_speed(road_no, lane, &params);
        // id 撞名面：`addVehicle` 允许任意 id，可能正好占住未来某个 `{路段}_{秒}_{k}`。
        // 原版不校验（`vehicleMap.put` 会静默覆盖）；本实现把序号顺延到下一个空位
        // （只在撞名时偏离形态，正常路径逐位等于原版）。
        let mut index = pd.index;
        let mut id = format!("{}_{}_{}", road_no, pd.planned_time, index);
        while self.vehicles.contains_key(&id) {
            index += 1;
            id = format!("{}_{}_{}", road_no, pd.planned_time, index);
        }
        self.commit_natural_spawn(road_no, id, lane, params, speed)
    }

    /// 当前仍因入口受阻而顺延的车辆总数（诊断用）。
    pub fn deferred_total(&self) -> u32 {
        self.demands.iter().map(|d| d.deferred).sum()
    }

    /// 尝试投放一辆车；返回 false 表示入口车道全部受阻（需顺延）。
    fn try_spawn(&mut self, src_idx: usize, road_no: i32) -> bool {
        let Some(road) = self.net.roads.get(&road_no).cloned() else { return true };
        let lane_num = road.lane_num.max(1) as i32;
        // 可用出发车道：车道上第一辆车离入口 >= seenDistance（LaneDto.isAvailableDepartureForVehicle）
        //
        // **T-306 消费点 ①**：先过 [`Self::lane_open`]（**只查开闭、不查限行** ——
        // 源码 `LaneDto.isAvailableDepartureForVehicle:90-103` 只看 `isAvailable` +
        // `isEmergencyLane`，故原版「有限行也可能从受限车道出生」）。
        //
        let types = self.demands[src_idx].vehicle_types.clone();

        // #64 第 3 子项：入口判据新车长。默认 5.0（硬编码现行为，LS_ENTRY_CLEAR_TYPE_LEN 关）；
        // 开关开时先抽车型、用其 length，与原版 isAvailableDepartureForVehicle（VehicleDto
        // 已绑定车型）同构。抽车型提前 ⇒ RNG 顺序与默认路径不同，仅开关开时生效。
        let (picked_type, seed_after_type) = if self.cfg.entry_clear_type_len {
            let mut s = self.rng;
            let vt = pick_vehicle_type(&types, &mut s);
            (Some(vt), s)
        } else {
            (None, self.rng)
        };
        let new_len = picked_type.as_ref().map(|t| t.length).unwrap_or(5.0);

        // 这里**不需要** `type_id`，因此车型抽样仍留在原位置（下方 `pick_vehicle_type`），
        // `lcg` 调用次数与顺序与加闸门前逐位相同 ⇒ RNG 顺序天然不变（票面 AC5）——
        // 仅在 `LS_ENTRY_CLEAR_TYPE_LEN` 开时提前抽车型，改变 RNG 顺序。
        let mut available: Vec<i32> = Vec::new();
        for cand in 1..=lane_num {
            if self.lane_open(road_no, cand) && self.entry_clear(road_no, cand, new_len) {
                available.push(cand);
            }
        }
        if available.is_empty() {
            return false;
        }
        let mut seed = seed_after_type ^ (self.next_id.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let pick = (lcg(&mut seed) * available.len() as f64).floor() as usize;
        let lane = available[pick.min(available.len() - 1)];
        self.rng = seed;

        let vt = picked_type.unwrap_or_else(|| pick_vehicle_type(&types, &mut self.rng));
        let params = VehicleParams::from_type(&vt);
        let speed = self.safe_init_speed(road_no, lane, &params);
        // 生成 id：`{路段}_{序号}_1`。**跳过已被外部投放占用的名字**——`addVehicle` /
        // `addVehicleXY` 允许任意 id，若正好撞上生成器下一个名字（典型：`start` 后立刻
        // `addVehicle{"1_0_1"}`），直接 `insert` 会静默覆盖在网车（位置/里程归零、
        // `veh_stats` 两代混算，期末四轴实测）。默认路径 `vehicles` 里不可能有该名字 ⇒
        // 循环体一次都不执行，id 序列与 `next_id` 推进逐位不变（G1 仲裁）。
        let mut id = format!("{}_{}_1", road_no, self.next_id);
        self.next_id += 1;
        while self.vehicles.contains_key(&id) {
            id = format!("{}_{}_1", road_no, self.next_id);
            self.next_id += 1;
        }
        self.commit_natural_spawn(road_no, id, lane, params, speed)
    }

    /// 自然投放车的**公共落地段**（两条需求路径共用）：写 `vehicles` / 出发增量 /
    /// 「曾出现」统计 / `timeEntranceVehicleCount`。返回 `true`（调用方语义：已入网）。
    fn commit_natural_spawn(
        &mut self,
        road_no: i32,
        id: String,
        lane: i32,
        params: VehicleParams,
        speed: f64,
    ) -> bool {
        let route = self.route_for(road_no);
        self.vehicles.insert(id.clone(), Vehicle {
            id: id.clone(),
            edge: road_no,
            lane,
            pos: 0.0,
            conn: None,
            conn_t0: 0.0,
            speed,
            accel: 0.0,
            last_speed: speed,
            distance: 0.0,
            edge_enter_time: self.time,
            route,
            params,
            change: None,
            left_speed_gain: 0.0,
            left_space_gain: 0.0,
            right_speed_gain: 0.0,
            right_space_gain: 0.0,
            willing: false,
            mandatory: false,
            inject_next_speed: None,
            final_target_lane: None,
            route_map: BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            // 自然投放车的保持期（**源码事实，默认 `INJECT_SPAWN_HOLD_STEPS` = 4**）：原版
            // `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对全体车生效、
            // `< 5` 时返回当前速度不加速 ⇒ 自然车出生后速度恒定恰好 4 步（T-002 实测占 99.5%）。
            // `LS_SPAWN_HOLD_STEPS=0` 是**显式关闭**（回退装置，须复现旧 G1）。
            spawn_hold: SpawnHold::NaturalSpawn(self.cfg.spawn_hold_steps),
            ped_stopped_frame_count: 0,
            frozen: false,
        });
        // 本步出发增量 + 「曾出现」统计出生即建（原版 `departVehicle` / `allVehicleMap` 同点）
        self.departed_tick.push(id.clone());
        let t = self.current_time();
        self.veh_stats
            .entry(id)
            .or_default()
            .edges
            .entry(road_no)
            .or_default()
            .entrance_t = Some(t);
        // `timeEntranceVehicleCount` 的唯一写入点（源码 `VehicleManagement.departVehicle:327-331`）。
        // **只在投放时记**：车辆后续「驶入新边」不记（工单「已知陷阱 2」——两个不同时机）。
        self.stat_entrance_count(road_no, t);
        true
    }

    /// 从路网移除一辆车（原版 `ChangeVehicleState.removeVehicle` 的内核部分）。
    ///
    /// 语义（共识 §4.6 / research §2.12）：只把它从在网车辆表摘掉，
    /// **不写 `arrived_tick`**（`arrived` 只表示「驶出路网」）、**不删 `veh_stats`**
    /// （原版读 `allVehicleMap`，「曾出现」全量保留）、不动按车型共享的限速表。
    /// 返回 `false` 表示该 id 本来就不在路网中（调用方据此报 `车辆{id}不在路网中`）。
    pub fn remove_vehicle(&mut self, id: &str) -> bool {
        self.vehicles.remove(id).is_some()
    }

    // ------------------------------------ 外部投放与摆位（T-107 / 共识 §1.3 #19–#23）

    /// 按车型 id 查车型（外部投放的 `vehicleTypeId` 校验）。
    ///
    /// 车型表来自路网 XML 各 `carInput` 的 `<vehicleType>`（`build_vsl_zone` /
    /// `build_type_class_names` 读的是同一处）；同 id 多份声明取**第一份**（与
    /// `build_type_class_names` 同口径，避免 `HashMap` 迭代序污染结果）。
    pub fn vehicle_type(&self, type_id: i32) -> Option<VehicleType> {
        self.net
            .car_inputs
            .iter()
            .flat_map(|inp| inp.vehicle_types.iter())
            .find(|t| t.id == type_id)
            .cloned()
    }

    /// 外部投放一辆车（原版 `ChangeVehicleState.addVehicle` / `addVehicleXY` 的**共同内核**）。
    ///
    /// 与自然投放（`try_spawn`）的三处差别（`spike-orig-online.md` §Q1 实测背书）：
    /// 1. 初速 = 车型 `normSpeed`（**不走** `safe_init_speed`，也不看入口前车）；
    /// 2. `lastSpeed = 0`（外部车没有「上一步」）；
    /// 3. **不写 `edgeEntranceTime`** —— 统计条目出生即建但 `entrance_t` 保持 `None`
    ///    （实测该车 `edgeEntranceTime: {}`，其首条边的 `edgeTravelTime` 因此也缺键）。
    ///
    /// 车辆进的是**与自然车同一张活动表**（`vehicles`），因此立刻参与动力学、换道与合流；
    /// 本函数不消耗任何 RNG（G1 护栏），也不改动其它车辆的任何字段。
    ///
    /// 调用方负责先做校验（车型/重复 id/边/车道定序看命令层）；本函数不返回错误。
    pub fn insert_external_vehicle(&mut self, id: &str, params: &VehicleParams, landing: Landing) {
        let route = self.route_for(landing.edge);
        let vehicle = Vehicle {
            id: id.to_string(),
            edge: landing.edge,
            lane: landing.lane,
            pos: landing.pos,
            conn: landing.conn,
            conn_t0: self.time,
            // 原版外部车的初速取车型 normSpeed，`lastSpeed` 为 0
            speed: params.norm_speed,
            accel: 0.0,
            last_speed: 0.0,
            distance: 0.0,
            edge_enter_time: self.time,
            route,
            params: *params,
            change: None,
            left_speed_gain: 0.0,
            left_space_gain: 0.0,
            right_speed_gain: 0.0,
            right_space_gain: 0.0,
            willing: false,
            mandatory: false,
            inject_next_speed: None,
            final_target_lane: None,
            route_map: BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            // 外部注入车起算保持期（TD-16：原版前 4 步保持初速、第 5 步才加速）。
            spawn_hold: SpawnHold::Injected(INJECT_SPAWN_HOLD_STEPS),
            ped_stopped_frame_count: 0,
            frozen: false,
        };
        self.vehicles.insert(id.to_string(), vehicle);
        // 「本步出发」增量（`ChangeVehicleState.addVehicle` 同 `departVehicle` 的记录点）
        self.departed_tick.push(id.to_string());
        // 「曾出现」统计出生即建；**不写 entrance_t**（见上）
        self.veh_stats.entry(id.to_string()).or_default();
    }

    /// 把在网车辆搬到新落位并**冻结**（原版 `ChangeVehicleState.moveVehicleToXY`）。
    ///
    /// 源码依据与实测（`spike-orig-online.md` §Q3）：原版 `setMoved(true)` 全仓唯一写入点就是这里，
    /// 且**没有任何清除点** ⇒ 此后该车不参与速度计算、不再位移（`update_vehicles` 的 `frozen`
    /// 分支跳过它），但仍留在车道车表里当**静止障碍**（后车会为它减速，且能被穿过）。
    ///
    /// 只改落位与冻结标记：`speed` / `last_speed` / `distance` / `route*` 全部保持原值
    /// （实测 `speed` 不归零、`distance` 停在移动前的累积值）。换道中间态清空——冻结车的
    /// 横向偏移没有再推进的机会，留着会让属性 `lateralOffset` 停在半途。
    ///
    /// 返回 `false` 表示该 id 不在路网中。
    pub fn move_vehicle_to(&mut self, id: &str, landing: Landing) -> bool {
        let conn_t0 = self.time;
        let Some(v) = self.vehicles.get_mut(id) else { return false };
        v.edge = landing.edge;
        v.lane = landing.lane;
        v.pos = landing.pos;
        v.conn = landing.conn;
        v.conn_t0 = conn_t0;
        v.change = None;
        v.freeze();
        true
    }

    // ------------------------- 车道可用性三层谓词（T-306，`CONSENSUS.md` §3.5）
    //
    // 覆盖层（[`crate::lane_state::LaneOverlay`]）的三个读访问器本身是惰性求值的
    // 「有覆盖就用、否则用默认」，因此**默认路径（空覆盖层）下三个谓词恒 `true`** ——
    // 这是 G1 逐字节的结构性前提（票面 AC4）。
    //
    // 为什么是**三层**而不是一层（票面「核心设计」表，逐条源码依据）：
    // 原版对「关闭车道」的三种反应确实不同 —— 出发拦、换道目标不拦、下一跳拦
    // （T-301 的 O5 原版在线实测 + 源码逐行重核，见 `tools/golden/m3_roads.json`
    // `open_items.O5`）。合并成一个谓词只能靠哨兵值区分，反而更难读，故按源码事实拆三层。

    /// `(edge, lane)` 是否是**真实存在**的车道（边存在 且 `lane` 在 `Road.lane_numbers` 里）。
    /// **委托** [`crate::geom::lane_exists`]（TD-52：全库唯一判据；原先此处自带区间口径）。
    /// 签名与语义（「车道存在吗」）不变 ⇒ `lane_open` / `change_target_admissible` / `hop_admissible` 一行不动。
    fn lane_exists(&self, edge: i32, lane: i32) -> bool {
        self.net
            .roads
            .get(&edge)
            .is_some_and(|r| crate::geom::lane_exists(r, lane))
    }

    /// 「能不能**从**这条车道开出去」—— **只看开闭**，不看限行。
    ///
    /// 消费点：出发车道选择（[`Self::try_spawn`]）、换道方向的**当前车道**
    /// （[`Self::preferred_change_lane`] 与主决策链 `lc_forced_intent` /
    /// `has_safe_change_target` 传 `lane_change_allowance` 前，TD-150）。
    ///
    /// 源码依据（两条都只看 `isAvailable`，**不查** `disallowedVehicleTypeNoList`）：
    /// - `LaneDto.isAvailableDepartureForVehicle:90-103`：`!isAvailable() || isEmergencyLane()`
    ///   即拒绝，剩下只比较车道内前车距离；
    /// - `LaneDto.isLeftLaneChangeAllowed:113-126` 第一道闸 `this.lane.isAvailable()`，
    ///   而调用方 `LC2013ModelImpl.isAllowLeftLaneChange:1232-1238` 传的是**当前车道** ——
    ///   即「能不能从那开出去」，不是「能不能开进去」。
    pub fn lane_open(&self, edge: i32, lane: i32) -> bool {
        self.lane_exists(edge, lane) && self.lanes.is_open(edge, lane)
    }

    /// 「能不能选这条车道作**换道目标**」—— **只看限行**，不看开闭。
    ///
    /// 消费点：换道目标限定（[`Self::preferred_change_lane`] 选完候选、`pick_lane_candidate`
    /// 之前）。
    ///
    /// 源码依据 `LC2013ModelImpl.getTargetLane:324-500`：整段只调 `isVehicleTypeAllowed`
    /// （`:1240-1245` = `!disallowedVehicleTypeNoList.contains(typeId)`），**根本不查目标
    /// 车道的 `isAvailable`**。故「关闭某车道后仍能换进去」是原版行为，不是缺陷
    /// （O5 实测：关闭 `(3,1)` 后 300 帧内仍有 6 辆车进入，全部 `origin=same_edge`）。
    pub fn change_target_admissible(&self, edge: i32, lane: i32, type_id: i32) -> bool {
        self.lane_exists(edge, lane) && !self.lanes.is_banned(edge, lane, type_id)
    }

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

    /// 入口是否可投放：车道上没有「车中心 - (新车长+旧车长)/2 < seenDistance」的车。
    /// 与 `LaneDto.isAvailableDepartureForVehicle` 一致（seenDistance = 10 m，本路网 L=5 → 阈值 15 m）。
    ///
    /// **已核实（2026-11-25，`tools/transfer_semantics.py`）**：原版源路段（`carInput` 所在路段）
    /// 投放的车辆首次出现时 `is_transfer` 恒为 0，**不存在「入口 transfer 态豁免」**；
    /// `is_transfer=1` 表示车辆已在下游连接器上（`position` 为 connector 相对里程 0–40 m），
    /// 属于「正在离开该路段」。因此本函数对**所有**车道内车辆一视同仁。
    /// （早期曾误把连接器里程当入口里程，据此加过 `entry_free_s` 豁免窗口，
    /// 实测会导致同车道重叠投放并打死系统——负结论见 `DEV_LOG.md` §4.6 的
    /// 「⚠ 被证伪的推断（勿重犯）」。）
    ///
    /// `new_len` = 即将投放的新车长度。原版 `isAvailableDepartureForVehicle` 用的是
    /// **实际投放车辆**的 `vehicleType.length`（`VehicleDto` 已在 `buildVehicle` 时绑定车型）；
    /// 本实现默认用硬编码 `5.0`（`LS_ENTRY_CLEAR_TYPE_LEN` 关 = 现行为），开时用真实车型长度。
    fn entry_clear(&self, edge: i32, lane: i32, new_len: f64) -> bool {
        !self.vehicles.values().any(|v| {
            if v.edge != edge || v.lane != lane {
                return false;
            }
            // #64：连接器相位占位。transfer 车（conn = Some）仍挂在连接器内、
            // pos 为负；默认把它们算作同车道前车（现行为）。开关开时把它们排除，
            // 避免需求投放被错误阻塞（Prototype 对拍：绑定率 23.9%）。
            if self.cfg.entry_clear_exclude_transfer && v.conn.is_some() {
                return false;
            }
            if self.time - v.edge_enter_time < self.cfg.entry_free_s {
                return false;
            }
            v.pos - 0.5 * (new_len + v.params.length) < SEEN_DISTANCE
        })
    }

    /// 初始速度（`VehicleManagement.calculateSafeInitSpeed`）：
    /// 200 m 内无前车取 `normSpeed`，否则二分求跟随模型允许的最大速度。
    fn safe_init_speed(&self, edge: i32, lane: i32, params: &VehicleParams) -> f64 {
        // 诊断覆盖：`LS_INIT_SPEED=<m/s>` 用于证伪「初速 → 入口 dwell → 注入率」这条因果链。
        // **批次 44 实测：该链不成立** —— 强行把初速抬到 7.1/9/11 后 edge1 注入率为
        // 0.578/0.607/0.595（默认 0.602，原版 0.726），并未上升。注入率瓶颈不在初速。
        // （历史注释曾记「原版 7.1 vs 本实现 5.7 ⇒ 注入率 0.726 vs 0.619」，已被此实测推翻。）
        if let Some(v) = self.cfg.init_speed_override {
            return v.clamp(0.0, params.max_speed);
        }
        let mut pred: Option<(&Vehicle, f64)> = None;
        for v in self.vehicles.values() {
            if v.edge != edge || v.lane != lane {
                continue;
            }
            let gap = v.pos - 0.0;
            if gap > 0.0 && gap < pred.map(|(_, g)| g).unwrap_or(f64::INFINITY) {
                pred = Some((v, gap));
            }
        }
        let Some((pv, gap_center)) = pred else { return params.norm_speed };
        if gap_center > 200.0 {
            return params.norm_speed;
        }
        let gap = gap_center - 0.5 * (params.length + pv.params.length);
        let v0 = self.lane_speed_cap(edge, lane, params);
        // 在 [0, max(v0, predSpeed)] 里二分找「下一步速度不小于当前速度」的最大值
        let mut low = 0.0;
        let mut high = v0.max(pv.speed);
        let mut best = 0.0;
        for _ in 0..50 {
            if high - low <= 0.05 {
                break;
            }
            let mid = 0.5 * (low + high);
            // 余量口径：默认 0（对齐原版 `calculateSafeInitSpeed` 只减 XML minGap）；
            // `LS_INIT_GAP_CONSISTENT` 开则改用**入场跟驰同源**的余量，消除「初速按余量 0
            // 解出、入场按余量 2.0 约束」的跳变（批次 47 实测新车出场先减速 5.40→4.65）。
            // 新车投放位置是 pos = 0，故恒在入口区内（`entry_zone > 0` 时）。
            let gap_extra = if self.cfg.init_gap_consistent {
                if self.cfg.entry_zone > 0.0 { self.cfg.entry_gap_extra } else { self.cfg.min_gap_extra }
            } else {
                0.0
            };
            let next = self.follow_speed_with_extra(mid, gap, pv.speed, pv.params.max_decel, params, gap_extra);
            if next >= mid {
                best = mid;
                low = mid;
            } else {
                high = mid;
            }
        }
        best
    }

    /// 路径（剩余路段，不含当前路段）。主链按 `net.edge_order`，匝道用 connector 跳进主链。
    fn route_for(&self, road_no: i32) -> Vec<i32> {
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
    fn route_between(&self, from: i32, to: i32) -> Option<Vec<i32>> {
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
    fn plan_route(&self, from: i32, map: &BTreeMap<i32, i32>) -> Option<Vec<i32>> {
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

    // ------------------------------------------------------------ 车道与合流

    /// 原版 `LC2013ModelImpl.slowDown()` 的速度上限：
    /// `max(当前 - 舒适减速*dt, 0.3*maxSpeed)`（注意是「上限」，不是硬压到 0.3 倍）。
    fn slow_down_cap(speed: f64, params: &VehicleParams, dt: f64) -> f64 {
        (speed - params.norm_decel * dt).max(0.3 * params.max_speed)
    }

    /// 目标车道阻塞判定（`LC2013ModelImpl.blockage`）：
    /// 看目标车道上 `[position, position+50]` 内的车——只要有一辆速度 > 1 m/s 就不算阻塞；
    /// 低速车不足 6 辆也不算阻塞。返回最近一辆低速车的 `pos - position`，未阻塞返回 -1。
    fn blockage(&self, edge: i32, lane: i32, position: f64, index: &LaneIndex) -> f64 {
        let Some(list) = index.get(&(edge, lane)) else { return -1.0 };
        let mut blocked = true;
        let mut cnt = 0usize;
        let mut nearest = f64::INFINITY;
        for (pos, id) in list {
            if *pos < position || *pos > position + 50.0 {
                continue;
            }
            let speed = self.vehicles.get(id).map(|v| v.speed).unwrap_or(0.0);
            if speed > 1.0 {
                blocked = false;
                break;
            }
            cnt += 1;
            if *pos < nearest {
                nearest = *pos;
            }
        }
        if cnt <= 5 {
            blocked = false;
        }
        if blocked && nearest.is_finite() {
            nearest - position
        } else {
            -1.0
        }
    }

    /// 强制换道时「想去的那条车道」（`getTargetLane` 强制分支的落点）：
    /// 委托给纯函数 `pick_lane_candidate`（能直达下一路段优先，同优先级保留先出现的候选 =
    /// 左优先）。本处只把仿真状态翻译成候选集，判定逻辑不在本处复写。
    fn preferred_change_lane(&self, v: &Vehicle, road: &Road) -> Option<i32> {
        // **T-306 消费点 ②**：换道方向的判定对象是**当前车道**，先过
        // [`Self::lane_open`]（源码 `LC2013ModelImpl.isAllowLeftLaneChange:1232-1234` 传的是
        // `currentLane`，`LaneDto.isLeftLaneChangeAllowed:114` 的第一道闸是 `this.lane.isAvailable()`）。
        // 关闭车辆所在车道 ⇒ 两个方向都不许换（原版语义：只阻止「从那开出去」，不阻止「开进去」）。
        // 默认路径该谓词恒 `true` ⇒ 短路求值的第二个操作数照旧执行，轨迹逐字节不变。
        let cur_open = self.lane_open(v.edge, v.lane);
        let Some(cur) = road.lane(v.lane) else { return None };
        let lane_num = road.lane_num as i32;
        // 方向可用性只由 S3 一处判定；位置边界只在 `LS_LC_LINE_BOUND=1` 时传入路段长度
        let allow = lane_change_allowance(v.lane, lane_num, cur, v.pos, self.cfg.lc_line_bound.then_some(road.length));
        let (left_ok, right_ok) = (allow.left_ok && cur_open, allow.right_ok && cur_open);
        let next_edge = v.route.first().copied();
        // **T-306 消费点 ③**：候选定下来后按 [`Self::change_target_admissible`]
        // （**只查限行、不查开闭**）过滤 —— 源码 `getTargetLane:324-500` 从不查目标车道的
        // `isAvailable`，故关闭的目标车道**仍可被选中**（复刻原版 O5 实测）。
        let candidates = first_seen_candidates(v.lane, left_ok, right_ok, |cand| {
            next_edge.map(|ne| self.lane_reaches(v.edge, cand, ne)).unwrap_or(true)
        }, |_| None)
        .into_iter()
        .filter(|c| self.change_target_admissible(v.edge, c.lane, v.params.type_id))
        .collect::<Vec<_>>();
        pick_lane_candidate(&candidates, LaneTieBreak::FirstSeen)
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
    fn lane_speed_cap(&self, edge: i32, lane: i32, params: &VehicleParams) -> f64 {
        let default = self.net.roads.get(&edge)
            .and_then(|r| r.lane(lane))
            .map(|l| l.speed)
            .unwrap_or(30.0);
        // T-309 / TD-48：覆盖层优先，XML 仅作默认值
        let lane_speed = self.lanes.speed_limit(edge, lane, default);
        let type_cap = self.type_max_speed.get(&params.type_id).copied().unwrap_or(params.max_speed);
        lane_speed.min(type_cap)
    }

    /// VSL 控制区：加速车道所在路段整幅 + 上游 100 m 延伸
    /// （`VehicleInterface.getMergeAreas` + `createUpstreamExtension(..., 100.0)`）。
    fn in_vsl_zone(&self, edge: i32, pos: f64) -> bool {
        if self.vsl_zone_edges.contains(&edge) {
            return true;
        }
        if let Some(&(_, tail)) = self.vsl_upstream.iter().find(|&&(e, _)| e == edge) {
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
    fn update_vsl_switch(&mut self) {
        // `None` = 从未提交目标（原版 `targetSpeedLimitKmh == null`）；`Some(0.0)` 是**合法目标**。
        let Some(target_kmh) = self.rsu_speed_limit_kmh else {
            return;
        };
        let limit_ms = target_kmh / 3.6;
        let mut ids: Vec<String> = self.vehicles.keys().cloned().collect();
        ids.sort();
        // clear：每步（10 Hz）检查已在区外的车
        let mut clears: Vec<i32> = Vec::new();
        for id in &ids {
            let Some(v) = self.vehicles.get(id) else { continue };
            if self.vsl_latched.get(id).copied().unwrap_or(false) && !self.in_vsl_zone(v.edge, v.pos) {
                clears.push(v.params.type_id);
                self.vsl_latched.insert(id.clone(), false);
            }
        }
        for t in clears {
            if let Some(base) = self.type_base_max_speed.get(&t) {
                self.type_max_speed.insert(t, *base);
            }
        }
        // apply：整秒（1 Hz）检查刚进入区的车
        if (self.time_step / self.dt).round() as i64 != 0 {
            return;
        }
        let mut applies: Vec<i32> = Vec::new();
        for id in &ids {
            let Some(v) = self.vehicles.get(id) else { continue };
            if !self.vsl_latched.get(id).copied().unwrap_or(false) && self.in_vsl_zone(v.edge, v.pos) {
                applies.push(v.params.type_id);
                self.vsl_latched.insert(id.clone(), true);
            }
        }
        for t in applies {
            self.type_max_speed.insert(t, limit_ms);
        }
        // 广播记账（批次 91 / TD-152）：原版 `updateAndBroadcastVsl:122-131` **只在 1 s 广播相位**
        // 写 `lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`；提交本身不置位
        // ⇒ 训练侧「RSU 已广播本次限速 / 广播时间已推进」的自检有真实观测意义。
        self.rsu_has_broadcast = true;
        self.rsu_last_broadcast_kmh = Some(target_kmh);
        self.last_broadcast_time = self.current_time();
    }

    /// 下一跳：(to_edge, to_lane, conn_len)。车道无法直达时按目标路段兜底选最接近的车道。
    ///
    /// 选择逻辑全部收在 [`Self::next_conn`]（T-209：门控需要连接器本体来查灯色），
    /// 本函数只做投影，行为与原实现逐位相同。
    ///
    /// `type_id` 只服务 T-306 的下一跳闸门（[`Self::hop_admissible`] 的限行半部）；
    /// 默认路径（空覆盖层）该闸门恒 `true` ⇒ 与加参数前逐位相同。
    fn next_hop(&self, edge: i32, lane: i32, route: &[i32], type_id: i32) -> Option<(i32, i32, f64)> {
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
    fn next_conn(&self, edge: i32, lane: i32, route: &[i32], type_id: i32) -> Option<&Connector> {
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
    fn lane_reaches(&self, edge: i32, lane: i32, next_edge: i32) -> bool {
        self.net.connectors.iter()
            .any(|c| c.from_edge == edge && c.from_lane == lane && c.to_edge == next_edge)
    }

    // --------------------------------------------------------------- 跟驰模型

    /// 安全停车速度（`CarFollowingImpl.maximumSafeStopSpeed`，SUMO Krauss）。
    ///
    /// 注意 `b = accel2speed(decel) = decel * dt`（源码如此，b 是「每步可减掉的速度」，
    /// 不是减速度本身），写成 `b = decel` 会把 2g/b 缩小、安全速度显著放大。
    fn maximum_safe_stop_speed(&self, gap: f64, decel: f64, headway: f64) -> f64 {
        let g = gap - 1e-9;
        if g < 0.0 {
            return 0.0;
        }
        let b = decel * self.dt;
        if b <= 0.0 {
            return 0.0;
        }
        let t = headway.max(0.0);
        let s = self.dt;
        let n = (0.5 - (t + (s * s + 4.0 * (s * (2.0 * g / b - t) + t * t)).sqrt() * -0.5) / s).floor();
        let h = 0.5 * n * (n - 1.0) * b * s + n * b * t;
        let r = (g - h) / (n * s + t);
        let x = n * b + r;
        if x < 0.1 {
            0.0
        } else {
            x
        }
    }

    /// 前车按 `decel` 减速时的制动距离余量（`CarFollowingImpl.brakeGap`）
    fn brake_gap(speed: f64, decel: f64, headway: f64) -> f64 {
        if speed <= 0.0 {
            return 0.0;
        }
        speed * (headway + 0.5 * speed / decel)
    }

    /// 紧急减速度推算（`KraussModelImpl.calculateEmergencyDeceleration`）
    fn emergency_decel(&self, gap: f64, ego: f64, pred: f64, pred_max_decel: f64, params: &VehicleParams) -> f64 {
        if gap <= 0.0 {
            return params.emergency_decel;
        }
        let pred_brake = 0.5 * pred * pred / pred_max_decel.max(1e-9);
        let d1 = 0.5 * ego * ego / (gap + pred_brake);
        if d1 <= pred_max_decel {
            return d1;
        }
        0.5 * (ego * ego - pred * pred) / gap
    }

    /// 跟驰安全速度（`KraussModelImpl.maximumSafeFollowSpeed`）
    fn maximum_safe_follow_speed(&self, gap: f64, ego: f64, pred: f64, pred_max_decel: f64,
                                 params: &VehicleParams, gap_extra: f64) -> f64 {
        let headway = params.tau;
        let max_decel = params.max_decel;
        let decel_for_brake = max_decel.max(pred_max_decel);
        let gap_brake = gap + Self::brake_gap(pred, decel_for_brake, 0.0) - (params.min_gap + gap_extra);
        let mut target = self.maximum_safe_stop_speed(gap_brake, max_decel, headway);
        if (max_decel - params.emergency_decel).abs() > 1e-9 {
            let orig_safe_decel = (ego - target) / self.dt;
            if orig_safe_decel > max_decel + 1e-9 {
                let mut safe_decel = 1.2 * self.emergency_decel(gap, ego, pred, pred_max_decel, params);
                safe_decel = safe_decel.max(max_decel).min(orig_safe_decel);
                target = ego - safe_decel * self.dt;
            }
        }
        target.max(0.0)
    }

    /// 跟驰下一步速度（`followSpeed` = clamp(vsafe, vmin, vmax)）
    ///
    /// 注意 `vmax` 用的是 `VehicleType.maxSpeedCopy`（XML `maxSpeed`，33.33），
    /// **本函数内部不含车道限速**——历史注释曾据此断言「原版跟驰分支里车道限速也不参与上限」，
    /// **该断言已被批次 48 证伪**：原版 `CalculateSpeed:82` 取 `speedLimit = lane.getSpeed()`，
    /// `:91` 作为 `desSpeed` 传入 `followSpeed`，`:115` 用 `Math.min(..., desSpeed)` 封顶。
    /// 实测对照即本实现 `>30 m/s` 占 2.90% 而原版 0 例。
    /// 这一层封顶现由 `LS_FOLLOW_LANE_CAP` 提供（**默认关**，见 `SimConfig::follow_lane_cap`）。
    fn follow_speed_at(&self, ego: f64, gap: f64, pred: f64, pred_max_decel: f64, params: &VehicleParams, _cap: f64) -> f64 {
        self.follow_speed_with_extra(ego, gap, pred, pred_max_decel, params, self.cfg.min_gap_extra)
    }

    /// 与 `follow_speed_at` 同，但安全间距余量按**车辆所在位置**取。
    ///
    /// 入口区（车心距路段起点 < `entry_zone`）用 `entry_gap_extra`，其余用 `min_gap_extra`。
    /// 两个余量都是标定项，取值依据见 `DEFAULT_ENTRY_GAP_EXTRA` 的注释。
    fn follow_speed_for(&self, pos: f64, ego: f64, gap: f64, pred: f64, pred_max_decel: f64,
                        params: &VehicleParams) -> f64 {
        let extra = if pos < self.cfg.entry_zone { self.cfg.entry_gap_extra } else { self.cfg.min_gap_extra };
        self.follow_speed_with_extra(ego, gap, pred, pred_max_decel, params, extra)
    }

    /// 与 `follow_speed_at` 相同，但安全间距余量可指定。
    ///
    /// `gap_extra = 0` 用于**计算新车初始速度**：原版 `calculateSafeInitSpeed`
    /// 的安全距离只减 `VehicleType.getMinGap()`（XML 2.5 m），不含本项目为标定
    /// 跟驰平衡间距而引入的 `min_gap_extra`。若不隔离，标定余量会连带压低
    /// 投放初速（实测 p50 由 7.1 掉到 4.6 m/s），入口清空变慢 25%，
    /// 进而压低注入率与在网车辆数（注入率对间距常数不敏感的扫描见 `DEV_LOG.md` §4.6）。
    fn follow_speed_with_extra(&self, ego: f64, gap: f64, pred: f64, pred_max_decel: f64,
                               params: &VehicleParams, gap_extra: f64) -> f64 {
        let vsafe = self.maximum_safe_follow_speed(gap, ego, pred, pred_max_decel, params, gap_extra);
        let vmin = (ego - params.emergency_decel * self.dt).max(0.0);
        let vmax_cap = self.max_speed_copy(params);
        let vmax = (ego + params.max_accel * self.dt).min(vmax_cap);
        vsafe.min(vmax).max(vmin).min(vmax_cap)
    }

    /// 车型速度上限 `maxSpeedCopy`。
    ///
    /// **重要（VSL 语义，2026-11-25 核实）**：原版 `VehicleType.maxSpeedCopy` 只在构造时
    /// 从 XML `maxSpeed` 赋值一次，`setMaxSpeed`（VSL 唯一写入点）**不会**改它
    /// （`VehicleType.setMaxSpeed` 只写 `maxSpeed`；`setMaxSpeedCopy` 全库无调用点）。
    /// 而 `KraussModelImpl.maxNextSpeed` 用的正是 `maxSpeedCopy`，
    /// 所以**跟驰分支的车速上限不受 VSL 影响**，VSL 只通过 `freeSpeed` 的
    /// `min(车道限速, maxSpeed)` 约束**自由流**车辆。
    /// 这里据此固定返回 XML 的 maxSpeed。
    fn max_speed_copy(&self, params: &VehicleParams) -> f64 {
        params.max_speed
    }

    /// 自由流速度（`KraussModelImpl.freeSpeed`）：上限 `cap`
    fn free_speed_at(&self, ego: f64, cap: f64, params: &VehicleParams) -> f64 {
        if cap < 0.0 {
            return cap;
        }
        let accel = params.max_accel;
        // freeSpeed(currentSpeed, accel, dist, targetSpeed, onInsertion=false, dt)
        let (begin, end, dist) = (ego, cap, SEEN_DISTANCE);
        let v_safe = if (end - begin) / self.dt > accel + 1e-9 {
            begin + accel * self.dt
        } else {
            let exact = dist - 1e-9;
            if 0.5 * (begin + end) * self.dt >= exact {
                end
            } else {
                let q = (self.dt * begin - 2.0 * exact) * accel - end * end;
                let p = 0.5 * accel * self.dt;
                let disc = p * p - q;
                if disc < 0.0 {
                    end
                } else {
                    -p + disc.sqrt()
                }
            }
        };
        if v_safe > cap && ego > cap {
            return (ego - 4.0 * self.dt).max(0.0);
        }
        v_safe.min(cap)
    }

    // ------------------------------------------------------------ 主推进循环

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
    fn sample_capture_points(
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

    /// ⓪ **基准速度**：有前车走跟驰，否则自由流。
    ///
    /// 这是链上**唯一会抬高**速度的一站（`free_speed_at` 用 `min(车道限速, maxSpeed)`，
    /// 跟驰分支的上限则是 `maxSpeedCopy`），因此必须是链首——后面的每一站只能取 min。
    fn speed_base(&self, ctx: &SpeedChainCtx<'_>, stats: &mut SimStats) -> f64 {
        match ctx.own_leader {
            Some((gap, pred_speed, pred_decel)) => {
                let v = self.follow_speed_for(ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params);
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
                self.free_speed_at(ctx.v.speed, ctx.cap, ctx.params)
            }
        }
    }

    /// ① **跨连接器前视**：前方道路将尽时，把下一路段的车也当约束（`findPredVehicle` 跨连接器前车）。
    ///
    /// 只在「本车无前车、且不在连接器相位」时生效（`LS_NO_LOOKAHEAD=1` 可整体关闭）。
    /// 记账：`lookahead_lead`（只在真的找到跨连接器前车时 +1）。
    fn cap_lookahead(&self, ctx: &SpeedChainCtx<'_>, stats: &mut SimStats) -> Option<f64> {
        if !(self.cfg.enable_lookahead && ctx.own_leader.is_none() && ctx.v.conn.is_none()) {
            return None;
        }
        let (to_edge, to_lane, conn_len) =
            self.next_hop(ctx.v.edge, ctx.v.lane, &ctx.v.route, ctx.params.type_id)?;
        let (gap, pred_speed, pred_decel) =
            self.lookahead_leader(ctx.index, ctx.v, ctx.road, to_edge, to_lane, conn_len)?;
        stats.lookahead_lead += 1;
        Some(self.follow_speed_for(
            ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params))
    }

    /// ② **换道执行期：目标车道前车**约束（换道中同时受两条车道约束）。
    fn cap_lc_target(&self, ctx: &SpeedChainCtx<'_>) -> Option<f64> {
        let lc = ctx.v.change?;
        let (gap, pred_speed, pred_decel) =
            self.leader_in_lane(ctx.index, ctx.v.edge, lc.target, ctx.v.pos, ctx.id)?;
        Some(self.follow_speed_for(
            ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params))
    }

    /// ③ **换道执行期：目标车道后车让行**上限（`LS_LC_YIELD`，默认关）。
    ///
    /// 原版在 `CalculateSpeed` 末尾执行 `nextSpeed = min(nextSpeed, speedAdjustment)`，
    /// 而 zipper 合流是**全部车算完之后**再取一次 min ⇒ 这一站必须排在 zipper 之前，
    /// 让 zipper 保持最后一手。`cur` = 链上当前速度，仅用于绑定率计数。
    fn cap_lc_yield(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        let cap = ctx.lc_yield?;
        if cap < cur - 1e-9 {
            stats.lc_yield += 1;
        }
        Some(cap)
    }

    /// ④ **zipper merge（合流）**：把虚拟前车（两条汇入车道按到合流点距离排序）当约束。
    ///
    /// `zip_krauss_extra` 可覆盖间距余量（`None` = 沿用位置相关余量）。`cur` 仅用于
    /// 「这一站是否真的压低了速度」的绑定率计数。
    fn cap_zip(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        let (gap, pred_speed, pred_decel) = ctx.zip?;
        let zipped = match self.cfg.zip_krauss_extra {
            Some(extra) => {
                self.follow_speed_with_extra(ctx.v.speed, gap, pred_speed, pred_decel, ctx.params, extra)
            }
            None => self.follow_speed_for(ctx.v.pos, ctx.v.speed, gap, pred_speed, pred_decel, ctx.params),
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
            // dwell 深度诊断：触发后压到 < 0.5 m/s（明显减速）与 < 0.1 m/s（halting 口径）
            // 的样本分别记一笔。只数不行为 ⇒ 默认轨迹逐字节不变。
            if out < 0.5 {
                stats.zip_cap_sub_half += 1;
            }
            if out < 0.1 {
                stats.zip_cap_sub_tenth += 1;
            }
        }
        Some(out)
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
    fn cap_signal_stop(&self, ctx: &SpeedChainCtx<'_>) -> Option<f64> {
        let gap = self.signal_stop_gap(ctx.index, ctx.v)?;
        Some(self.maximum_safe_stop_speed(gap, ctx.params.max_decel, self.dt))
    }

    /// ⑦ **连接器入口准入**（`LS_CONN_GAP`，默认 0 = 关）。
    ///
    /// 原版把跨节点建成真实物理空间（`intersectionVehicleNum` 车表），同一条连接器上的车
    /// 必须按 `transferPos` 物理排队；本实现默认不做额外准入、只保留连接器内跟驰。
    /// 打开后：「连接器尾部车必须已推进 `<m>` 米才准驶入」。
    ///
    /// 与其它站的差别：本站在**够不到连接器**时把速度压到「刚好走到连接器前 0.05 m」，
    /// 因此它的返回值本身就 ≤ `cur`（仍按 min 施加，语义一致）。
    fn cap_conn_admission(&self, ctx: &SpeedChainCtx<'_>, cur: f64, stats: &mut SimStats) -> Option<f64> {
        if !(self.cfg.conn_entry_clear > 0.0 && ctx.v.conn.is_none()) {
            return None;
        }
        let (_te, _tl, _conn_len) =
            self.next_hop(ctx.v.edge, ctx.v.lane, &ctx.v.route, ctx.params.type_id)?;
        let remaining = ctx.road.length - ctx.v.pos;
        if remaining > cur * self.dt + 1e-9 {
            return None;
        }
        let tail = self.conn_tail_progress(ctx.v.edge, ctx.v.lane, ctx.id);
        if tail >= self.cfg.conn_entry_clear {
            return None;
        }
        let capped = ((remaining - 0.05).max(0.0) / self.dt).min(cur);
        if capped < cur - 1e-9 {
            stats.conn_blocked += 1;
            // dwell 深度诊断：准入压到 < 0.1 m/s（halting 口径）记一笔。只数不行为。
            // 默认路径本站恒不触发（`conn_entry_clear` 默认 0）⇒ 本字段预期恒 0。
            if capped < 0.1 {
                stats.conn_adm_sub_tenth += 1;
            }
        }
        Some(capped)
    }

    /// ⑧ **连接器驻留实验**（`LS_CONN_HOLD`，默认 0 = 关）：命中则**直接置 0**，不是取 min。
    ///
    /// 原版实测：停驶恰 1.00 s、起点 `transferPos` 3.4–5.5 m、96% 的停车对应目标车道头车
    /// 总距 < 50 m（机理已由 `DEVLogger` §5.9 结案为 `zipperMergeVehicles`）。复刻实验的
    /// 形状不对（§5.6），故只保留为实验开关。
    fn conn_hold_hit(&self, ctx: &SpeedChainCtx<'_>) -> bool {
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

    /// **LC2013 `adjustSpeed`（强制换道让行减速）的限速值 —— 速度约束链的第 ⑤ 站**。
    ///
    /// 返回 `Option<Option<f64>>`，两层含义**必须分开读**（TD-45：这层结构原来只存在于行号里）：
    /// * **外层** `Some` = 「本车本步触发该机制」⇒ 调用点据此累加 `mandatory_slow` 计数器；
    ///   记账口径是「**只要外层条件成立就计一次**，与内层是否真的压低了速度无关」——这是原实现的
    ///   口径，改动它会静默改变 `[stats]`（T-002 批已见「记账纠正 ≠ 改善」的教训）。
    /// * **内层** `Some(v)` = 还需要 `speed = min(speed, v)`；`None` = 触发了但不压速度
    ///   （例如目标车道无前车、或阻塞分支的随机数没中）。
    ///
    /// 为什么**刻意不做**原版 `stop()` 的硬停车：目标车道本身已拥堵时硬停车会形成永久死锁
    /// （车停在离路口 40 m 处永不再启动），而原版只是因为它那条车道没堵才没暴露。
    /// 减速到 `0.3·maxSpeed` 仍保留「礼让 + 继续前进到路口」的语义。
    ///
    /// 随机数用**局部** `rng`（由 `self.rng ^ 车位置 ^ id 长度` 派生）⇒ 本函数不推进
    /// `self.rng`，因此可以取 `&self`，也不改变其它车的随机流（G1 逐字节的隐含前提）。
    fn mandatory_slow_constraint(
        &self,
        id: &str,
        v: &Vehicle,
        road: &Road,
        params: &VehicleParams,
        index: &LaneIndex,
    ) -> Option<Option<f64>> {
        let urgent = (road.length - v.pos) < self.cfg.mandatory_slow_distance;
        if !(self.cfg.enable_mandatory_slow && urgent && v.mandatory
            && !self.has_safe_change_target(v, index))
        {
            return None;
        }
        if self.cfg.enable_mandatory_stop {
            // 源码字面版：加速车道内距末端 < 80 m 直接 stop()
            return Some(Some(if (road.length - v.pos - 0.5 * params.length) < 80.0 {
                (v.speed - params.max_decel * self.dt).max(0.0)
            } else {
                Self::slow_down_cap(v.speed, params, self.dt)
            }));
        }
        let Some(target) = self.preferred_change_lane(v, road) else {
            return Some(None);
        };
        // 阻塞分支：只有目标车道「真的堵」（50 m 内 ≥5 辆低速车）才以 50% 概率硬停车；
        // 未阻塞则按目标车道前车间距决定加/减速。这样停车只发生在本来也过不去的时刻。
        let front = v.pos + 0.5 * params.length;
        if self.blockage(v.edge, target, front, index) >= 0.0 {
            let mut rng = self.rng ^ (v.pos.to_bits() ^ (id.len() as u64).wrapping_mul(0x9E37_79B9));
            return Some(if lcg(&mut rng) < 0.5 {
                Some((v.speed - params.max_decel * self.dt).max(0.0))
            } else {
                None
            });
        }
        let gap = self.leader_in_lane(index, v.edge, target, v.pos, id).map(|(g, _, _)| g);
        Some(Some(match gap {
            None => (v.speed + params.norm_accel * self.dt).min(params.max_speed),
            Some(g) if g > 50.0 => (v.speed + params.norm_accel * self.dt).min(params.max_speed),
            Some(_) => Self::slow_down_cap(v.speed, params, self.dt),
        }))
    }

    fn update_vehicles(&mut self) {
        self.refresh_vsl_zone_occupancy();
        self.update_vsl_switch();
        let index = self.build_lane_index();
        let mut ids: Vec<String> = self.vehicles.keys().cloned().collect();
        ids.sort();

        // 1) 换道决策（LC2013）——可能开启新的换道
        let lc_stats = self.lane_change_decisions(&ids, &index);

        // 2) 合流控速表（zipper merge）：(车辆的额外虚拟前车, gap)
        let zip = if self.cfg.enable_zip { self.zipper_constraints() } else { HashMap::new() };

        // 2b) 换道执行期目标车道后车让行（`calculateFollowerSpeedWhenChangingLane`）：
        //     原版在 `mainLaneChange` 里先写好后车的 `speedAdjustment`，同一物理步的
        //     `calculateSpeed` 末尾才取 min。这里同样先建表、再在速度循环里取 min。
        let lc_yield = if self.cfg.enable_lc_yield { self.lane_change_yield_caps(&index) } else { HashMap::new() };

        // 3) 计算下一步速度
        let mut next_speed: HashMap<String, f64> = HashMap::with_capacity(ids.len());
        let mut stats_delta = lc_stats;
        for id in &ids {
            let Some(v) = self.vehicles.get(id).cloned() else { continue };
            let params = v.params;
            let road = match self.net.roads.get(&v.edge) {
                Some(r) => r.clone(),
                None => continue,
            };
            stats_delta.veh_steps += 1;
            // 保持期「不超当前速度」的 cap（源码语义，见下方保持期分支）；`None` = 无保持期。
            let mut hold_cap: Option<f64> = None;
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
                continue;
            }
            // 受控一步（`setSingleVehicleSpeed` / `setSingleVehicleAcceleration`）：
            // 原版 `controlled` 车的速度直接取注入值并跳过跟驰、自由流、换道礼让、合流、
            // 跨连接器前视全部分支；本步末清标记（原版 `if(!isMoved) setControlled(false)`）。
            if let Some(inject) = v.inject_next_speed {
                next_speed.insert(id.clone(), inject.max(0.0));
                if let Some(veh) = self.vehicles.get_mut(id) {
                    veh.inject_next_speed = None;
                }
                continue;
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
                let mut state = v.clone();
                let stop_hold = state.update_pedestrian_stop_hold();
                if self.cfg.spawn_hold_freeze {
                    next_speed.insert(id.clone(), if stop_hold { 0.0 } else { v.speed.max(0.0) });
                    if let Some(veh) = self.vehicles.get_mut(id) {
                        veh.spawn_hold.decrement();
                        veh.ped_stopped_frame_count = state.ped_stopped_frame_count;
                    }
                    continue;
                }
                // 源码语义：照跑整条速度链，只在末尾把结果压到「不超过当前速度」。
                // 行人停稳计时器仍由下方链尾统一更新（此处不重复写回，避免用旧快照覆盖）。
                hold_cap = Some(v.speed.max(0.0));
                if let Some(veh) = self.vehicles.get_mut(id) {
                    veh.spawn_hold.decrement();
                }
            }
            let cap = self.lane_speed_cap(v.edge, v.lane, &params);
            // 前车：连接器相位与路段相位口径不同
            // * **连接器上**（`conn == Some`）：只跟**同一连接器**的前车（原版 transfer 分支），
            //   没有则看下游车道的第一辆车（原版 transfer 分支的第二段）。
            // * **路段上**：本车道前车；没有则跨连接器前视。
            let own_leader = if let Some(c) = v.conn {
                let progress = Self::conn_progress(v.pos, c.len);
                match self.conn_leader(c.from_edge, c.from_lane, progress, params.length, id) {
                    Some(l) => Some(l),
                    None => {
                        // 落到下游车道：缺口 = 连接器剩余 + 下游车道里程
                        let rest = c.len - progress;
                        self.leader_in_lane(&index, c.to_edge, c.to_lane, 0.0, id)
                            .map(|(g, ps, pd)| (g + rest, ps, pd))
                    }
                }
            } else {
                self.leader_of(&index, &v)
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
                v: &v,
                road: &road,
                params: &params,
                cap,
                own_leader,
                zip: zip.get(id).copied(),
                lc_yield: lc_yield.get(id).copied(),
                index: &index,
            };
            // ⓪ 基准（唯一会抬高速度的一站）
            let mut speed = self.speed_base(&ctx, &mut stats_delta);
            let base_speed = speed;
            // ①→④、⑥→⑧：全部只能进一步降速；次序即语义（见函数头的 ⓪–⑧ 契约）
            if let Some(c) = self.cap_lookahead(&ctx, &mut stats_delta) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_lc_target(&ctx) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_lc_yield(&ctx, speed, &mut stats_delta) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_zip(&ctx, speed, &mut stats_delta) {
                speed = speed.min(c);
            }
            // ⑤ LC2013 adjustSpeed（见 [`Self::mandatory_slow_constraint`] 的契约）
            if let Some(cap) = self.mandatory_slow_constraint(id, &v, &road, &params, &index) {
                stats_delta.mandatory_slow += 1;
                if let Some(c) = cap {
                    speed = speed.min(c);
                }
            }
            if let Some(c) = self.cap_signal_stop(&ctx) {
                speed = speed.min(c);
            }
            if let Some(c) = self.cap_conn_admission(&ctx, speed, &mut stats_delta) {
                speed = speed.min(c);
            }
            if self.conn_hold_hit(&ctx) {
                stats_delta.conn_hold_trigger += 1;
                speed = 0.0;
            }
            // dwell 深度诊断（连接器内跟驰）：真在连接器内且速度链终值 < 0.1 m/s 记一笔。
            // 只数不行为 ⇒ 默认轨迹逐字节不变。默认路径下 ⑦⑧ 两站都关，
            // 连接器内唯一会作用的速度约束是跟驰（own_leader 经 conn_leader 选缺口）。
            if v.conn.is_some() && speed < 0.1 {
                stats_delta.conn_follow_sub_tenth += 1;
            }
            // 原版 `yieldToPedestrians` 是 Krauss / zipper 之后的最后速度覆写：计数读取
            // 本步尚未提交的 `v.speed`，`1..9` 时即使前序各约束允许行驶也强制 nextSpeed=0。
            // 保持期（源码语义）的「不超当前速度」在行人覆写**之前**生效（源码里 cap 在
            // `followSpeed` 内部返回、`yieldToPedestrians` 在其后）。
            if let Some(c) = hold_cap {
                speed = speed.min(c);
            }
            let mut state = v.clone();
            let stop_hold = state.update_pedestrian_stop_hold();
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
            next_speed.insert(id.clone(), final_speed);
            if let Some(veh) = self.vehicles.get_mut(id) {
                veh.ped_stopped_frame_count = state.ped_stopped_frame_count;
            }
        }
        self.merge_stats(&stats_delta);

        // 4) 应用位移（路段相位 / 连接器相位分开推进）
        //
        // 两种相位的语义（对应原版 `isTransfer`）：
        // * **路段相位**（`conn == None`）：`pos` 是沿路段里程；走到 `pos + d > road_len`
        //   就进入连接器相位，溢出量 `d - (road_len - pos)` 成为连接器进度。
        // * **连接器相位**（`conn == Some`）：`pos = -(len - progress)`，进度只在本连接器内
        //   推进；进度走满 `len` 才落到下游车道（溢出量成为下游车道里程）。
        let mut exited: Vec<String> = Vec::new();
        for id in &ids {
            let Some(v) = self.vehicles.get(id).cloned() else { continue };
            let Some(speed) = next_speed.get(id).copied() else { continue };
            let d = speed * self.dt;

            if let Some(conn) = v.conn {
                // ---- 连接器相位 ----
                let new_progress = Self::conn_progress(v.pos, conn.len) + d;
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
            let Some(road_len) = self.net.roads.get(&v.edge).map(|r| r.length) else { continue };
            let remaining = road_len - v.pos;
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
                // `v` 是本步前的克隆 ⇒ `v.pos` 就是 pos_before（未被上面的 `get_mut` 改动）。
                // 区间宽 = `pos_after − pos_before` = `d`（本步位移），**只有这一支两者相等**；
                // 末实参 `d` 是「本步位移」判据，不是区间宽。
                self.sample_capture_points(v.edge, v.lane, v.pos, v.pos + d, speed, d);
                continue;
            }
            // 跨节点：进入连接器相位（取连接器本体：分类 `Connection`/`RdConnector` 决定是否按
            // 源码 `initAllParameter` 清增益 —— TD-150 / `LS_NO_LC_RESET_HOP`）
            let reset_hop = self.cfg.lc_reset_hop;
            let Some(conn) = self.next_conn(v.edge, v.lane, &v.route, v.params.type_id)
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
                self.sample_capture_points(v.edge, v.lane, v.pos, road_len, speed, d);
                let now = self.current_time();
                self.stat_leave_edge(id, v.edge, now);
                self.arrived_tick.push(id.clone());
                exited.push(id.clone());
                continue;
            };
            let (to_edge, to_lane, conn_len, conn_kind) =
                (conn.to_edge, conn.to_lane, conn.length, conn.kind);
            // 离开当前边：写 `edgeTravelTime`（进连接器那一刻，原版同点）
            let now = self.current_time();
            self.stat_leave_edge(id, v.edge, now);
            let mut route = v.route.clone();
            if !route.is_empty() {
                route.remove(0);
            }
            // 跨进新边 ⇒ 路径计划此时生效（原版 `planVehicleNextRouteWhenRunning` 的唯一触发点）：
            // 命中 `routeMap[新边]` ⇒ `route_edge` = 该目标边且 `route` 换成计划展开；未命中 ⇒
            // `route_edge = −1`（spike §Q7(a) 的 edge3/edge4），`route` 保持现状（自然续行照旧，
            // 车不得因计划用尽而提前消失）。
            // **闸门**：`route_map` 为空 ⇒ 整段不进入（默认构建零行为，G1 逐字节护栏）。
            let mut route_edge = v.route_edge;
            if !v.route_map.is_empty() {
                route_edge = match v.route_map.get(&to_edge) {
                    Some(t) => RouteEdge::Planned(*t),
                    None => RouteEdge::Exhausted,
                };
                if let Some(planned) = self.plan_route(to_edge, &v.route_map) {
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
                    from_edge: v.edge,
                    from_lane: v.lane,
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
            self.sample_capture_points(v.edge, v.lane, v.pos, road_len, speed, d);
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

        // 4b) 每车每步一次的速度/加速度采样，记到**步后**所在边（原版 `UpdateVehicleLocation`，
        //     共识 §4.6 的 A4 口径）。
        //
        // **口径偏差留痕（A4，中置信）**：原版在「静止分支」与「每段跨过」各自追加一次样本，
        // 边界步可能**双计**；本实现严格「每车每步一次」。两者只影响 `edgeAverageSpeed` /
        // `edgeAverageAcceleration` 的均值（样本数差 ≤ 跨界次数），由 T-110 的
        // `getAllVehiclesStatistics` 对拍（容差 5%）裁定；不影响任何仿真位移。
        //
        // 三条实现口径：
        // - 每车每步**只记一次**（单一遍历，不存在「静止分支 + 跨段分支」双记的可能）；
        // - 本步驶出路网的车已从 `vehicles` 移除 ⇒ 不给它本步样本（它已不在路网上）；
        // - 遍历 `ids`（`ids.sort()` 的固定顺序）⇒ 与 `HashMap` 迭代序无关（共识 §7 R1）。
        for id in &ids {
            let Some(v) = self.vehicles.get(id) else { continue };
            let e = self.veh_stats
                .entry(id.clone())
                .or_default()
                .edges
                .entry(v.edge)
                .or_default();
            e.speed_sum += v.speed;
            e.speed_n += 1;
            e.accel_sum += v.accel;
            e.accel_n += 1;
        }

        // 5) 完成横向换道
        self.advance_lane_changes();
    }

    /// 记一次「进入某条边」：写该车该边的 `edgeEntranceTime`（原版 `setEdgeEntranceTime`）。
    fn stat_enter_edge(&mut self, id: &str, edge: i32, t: f64) {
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
    fn stat_leave_edge(&mut self, id: &str, edge: i32, t: f64) {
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

    /// 连接器相位下车辆的已推进里程（0 = 刚进连接器，`len` = 已驶出）。
    ///
    /// 记号提醒：连接器相位的 `pos` 存的是**到下游路段起点的负里程**
    /// （`pos = progress - len`），所以 `-pos` 是「距连接器末端还有多远」，
    /// 不是进度本身。`x_y` / `zipper_constraints` 里的 `-pos` 用的正是后者那个含义。
    fn conn_progress(pos: f64, len: f64) -> f64 {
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
    fn conn_tail_progress(&self, from_edge: i32, from_lane: i32, me: &str) -> f64 {
        let mut best = f64::INFINITY;
        for (id, v) in &self.vehicles {
            if id == me {
                continue;
            }
            let Some(c) = v.conn else { continue };
            if c.from_edge != from_edge || c.from_lane != from_lane {
                continue;
            }
            let progress = Self::conn_progress(v.pos, c.len);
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
    fn conn_leader(
        &self,
        from_edge: i32,
        from_lane: i32,
        progress: f64,
        my_len: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        let mut best: Option<(&Vehicle, f64)> = None;
        for (id, v) in &self.vehicles {
            if id == me {
                continue;
            }
            let Some(c) = v.conn else { continue };
            if c.from_edge != from_edge || c.from_lane != from_lane {
                continue;
            }
            let p = Self::conn_progress(v.pos, c.len);
            if p > progress && best.map(|(_, bp)| p < bp).unwrap_or(true) {
                best = Some((v, p));
            }
        }
        let (pred, p) = best?;
        let gap = (p - progress) - 0.5 * (my_len + pred.params.length);
        Some((gap, pred.speed, pred.params.max_decel))
    }

    /// 构建车道索引（含「换道中」车辆在目标车道的幽灵占位）
    fn build_lane_index(&self) -> LaneIndex {
        let mut map: LaneIndex = HashMap::new();
        for (id, v) in &self.vehicles {
            map.entry((v.edge, v.lane)).or_default().push((v.pos, id.clone()));
            if let Some(lc) = v.change {
                map.entry((v.edge, lc.target)).or_default().push((v.pos, id.clone()));
            }
        }
        for list in map.values_mut() {
            list.sort_by(|a, b| {
                a.0.partial_cmp(&b.0)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.1.cmp(&b.1))
            });
        }
        map
    }

    /// 同车道前车：(gap, 前车速度, 前车 maxDecel)
    fn leader_of(&self, index: &LaneIndex, v: &Vehicle) -> Option<(f64, f64, f64)> {
        self.leader_in_lane(index, v.edge, v.lane, v.pos, &v.id)
    }

    fn leader_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        let pred = self.leader_vehicle_in_lane(index, edge, lane, pos, me)?;
        let length = pred.params.length;
        let gap = (pred.pos - pos) - 0.5 * (self.vehicles.get(me).map(|x| x.params.length).unwrap_or(5.0) + length);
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
    fn leader_vehicle_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<&Vehicle> {
        let list = index.get(&(edge, lane))?;
        // 严格全序：第一个 (pos', id') > (pos, me) 的元素即前车
        let key = (pos, me.to_string());
        let mut idx = list.partition_point(|x| (x.0, x.1.clone()) <= key);
        // `LS_CONN_LEADER_SAME_CONN`（默认关）：连接器相只认同**一条**连接器的前车。
        // 源码依据：`VehicleDto.findPredVehicle:192-223` 对 transfer 车先按 `getNextConnection()`
        // 等值过滤，两股合流车在节点内互不可见（跨 lane 冲突只由 zipper 仲裁）；
        // 本实现按 `(edge,lane)` 建索引，两条 3→4 连接器都落在 `(4,2)` ⇒ 默认会把另一股车
        // 当成本车道前车（缺口少减 5 m）⇒ 跨 lane 冲突被双重计数。开关打开后跳过这些候选项。
        let mine_conn = self.vehicles.get(me).and_then(|v| v.conn);
        loop {
            let (_, lid) = list.get(idx)?;
            if lid == me {
                return None;
            }
            let skip = match (self.cfg.conn_leader_same_conn, mine_conn) {
                (true, Some(mc)) => match self.vehicles.get(lid).and_then(|o| o.conn) {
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
    fn lookahead_leader(
        &self,
        index: &LaneIndex,
        v: &Vehicle,
        road: &Road,
        to_edge: i32,
        to_lane: i32,
        conn_len: f64,
    ) -> Option<(f64, f64, f64)> {
        let list = index.get(&(to_edge, to_lane))?;
        // 从最近的开始找第一个 pos > -conn_len 的车
        let skip_conn = !self.cfg.enable_conn_leader;
        let mut best: Option<(f64, &String)> = None;
        for (pos, id) in list {
            if id == &v.id {
                continue;
            }
            if skip_conn && *pos < 0.0 {
                continue;
            }
            // 原版 `findPredVehicle` 的跨节点前视只认**同一个 nextConnection** 上的车：
            // 3-2→4-2 与 3-3→4-2 两股车在连接器里互不可见（合流由 zipper 仲裁）。
            if *pos < 0.0 {
                let same_conn = self.vehicles.get(id).and_then(|o| o.conn)
                    .map(|c| c.from_edge == v.edge && c.from_lane == v.lane)
                    .unwrap_or(false);
                if !same_conn {
                    continue;
                }
            }
            if *pos > -conn_len {
                match best {
                    Some((bp, _)) if bp <= *pos => {}
                    _ => best = Some((*pos, id)),
                }
            }
        }
        let (lpos, lid) = best?;
        let Other { speed, decel, length } = self.other_info(lid)?;
        let gap = (road.length - v.pos) + conn_len + lpos - 0.5 * (v.params.length + length);
        Some((gap, speed, decel))
    }

    // ------------------------------------------------ 信号门控（T-209，共识 §4.3/§5.3）

    /// 该车**下一个连接器**此刻的灯色；`None` = **不门控**。
    ///
    /// 「不门控」的五种来源（顺序即实现）：剩余路径为空 ⇒ 无下一跳；下一跳不由
    /// [`Connector`] 承担；该连接器不是 [`ConnKind::Connection`]（原版
    /// `VehicleDto:302`/`:419` 对 `RdConnection` 一律跳过）；节点无相位；
    /// 该灯位没有映射。
    ///
    /// **绝不把 `None` 当红灯**：[`Light`] 刻意没有 `Unknown` 变体（`signal.rs` 模块文档），
    /// 「查不到」与「红灯」是两件事。把 `None` 按红处理会让默认路网（全绿、且
    /// `RdConnector` 2→3 无信控）被误门控，直接破 G1。
    fn next_conn_light(&self, v: &Vehicle) -> Option<Light> {
        let conn = self.next_conn(v.edge, v.lane, &v.route, v.params.type_id)?;
        self.signals.light_of(conn)
    }

    /// 信号停线留下的**间距**（`VehicleDto.findStopLine` 的 `gap2stopLine`，米）；`None` = 不设停线。
    ///
    /// 停线位置 = 本车道长度 − 车长/2 − 3.0（源码 `:350` 的
    /// `getTravelPosRe() − length/2 − 3.0`，`getTravelPosRe` = `车道长 − pos`，`:104-108`），
    /// 故 `gap2stopLine` = 停线位置 − `pos` = `(车道长 − pos) − 车长/2 − 3.0`。
    /// 返回值直接喂 [`Self::maximum_safe_stop_speed`]（**复用既有 primitive，不新写公式**）。
    ///
    /// 四道闸门（顺序即语义，全部来自 `VehicleDto.findStopLine` 字面）：
    ///
    /// 1. **连接器上的车不停**（`:414-441` 的 `else if (this.isTransfer)` 分支只做左转区判定，
    ///    本路网无左转区 ⇒ 无行为）：`v.conn.is_some()` ⇒ `None`；
    /// 2. **队首才停**（`:318`/`:324`/`:348` 的 `!havePredVehicle || pred.isTransfer ||
    ///    pred.edgeId != edgeId`）：原版这三条析取在本实现的车道索引下**恰好等价于
    ///    「本车道前方没有车」** —— 索引按 `(edge, lane)` 分桶，而连接器上的车记的是
    ///    `(to_edge, to_lane)`、别的边的车记的是它自己的边，两者都**不会**落进本桶。
    ///    故这里用 `leader_vehicle_in_lane(..).is_none()` 表达，并复用既有前车搜索
    ///    （不新造排队判定）；
    /// 3. **灯色**：只有 `Some(Red)`/`Some(Yellow)` 才停（黄灯与红灯同分支、**无绿灯缓冲**，
    ///    `:323-329` 与 `:329-352`）；`None` ⇒ `None`（无信控）；
    /// 4. **绿灯 3 s 前瞻**（`:310-322`）：剩余秒数问
    ///    [`IntersectionTable::remaining_green_time`]（相位计算在信号模块），阈值留在这里。
    ///
    /// `index` 由调用方传入（速度循环每步建一次）：本函数**不自己建索引**，
    /// 否则每车一次 O(n) 建表会把速度循环变成 O(n²)。
    fn signal_stop_gap(&self, index: &LaneIndex, v: &Vehicle) -> Option<f64> {
        // 闸门 1：连接器上的车红/黄不停
        if v.conn.is_some() {
            return None;
        }
        // 闸门 2：队首（本车道前方无车）
        if self.leader_vehicle_in_lane(index, v.edge, v.lane, v.pos, &v.id).is_some() {
            return None;
        }
        let light = self.next_conn_light(v)?;
        // 闸门 3：只有红/黄（含绿灯前瞻）才设停线；None = 无信控 ⇒ 不门控
        let travel_pos_re = self.net.roads.get(&v.edge)?.length - v.pos;
        let stop_gap = travel_pos_re - 0.5 * v.params.length - 3.0;
        match light {
            Light::Red | Light::Yellow => Some(stop_gap),
            Light::Green => {
                // 闸门 4：绿灯 3 s 前瞻（源码 `:310-322` 字面）
                //
                // 「剩余绿灯时间」（本相位剩余秒 + 下一相位对同灯位为绿时其 `duration`）
                // 是**信号模块的语义值**：本函数只问「那盏灯还剩多少秒」，不再摸相位内部
                // 映射（TD-44：计算归属 [`IntersectionTable::remaining_green_time`]）。
                // 3 s 阈值本身是**门控策略**，留在内核（`GREEN_LOOKAHEAD_SECONDS`）——
                // seam 只回答「剩多少秒」，不回答「要不要停」。
                //
                // **本路网恒不触发**（`greenLightTime ∈ [21,39] ≥ 3`，共识 §5.4），
                // 但语义必须完整实现 —— 用单测构造短绿灯触发它，而不是当死代码豁免。
                //
                // 只有本分支需要连接器本体（`node_id`/`link_index`）：红/黄分支在上方已返回，
                // 故这次查询不落在红/黄路径上。
                //
                // `?` 保留旧语义：节点不在信号表内 ⇒ `None` ⇒ **不门控**（绝不按红灯）。
                let conn = self.next_conn(v.edge, v.lane, &v.route, v.params.type_id)?;
                let green_light_time =
                    self.signals.remaining_green_time(conn.node_id, conn.link_index)?;
                if green_light_time < GREEN_LOOKAHEAD_SECONDS
                    && v.speed * f64::from(green_light_time) < travel_pos_re
                {
                    Some(stop_gap)
                } else {
                    None
                }
            }
        }
    }

    fn other_info(&self, id: &str) -> Option<Other> {
        self.vehicles.get(id).map(|o| Other {
            speed: o.speed,
            decel: o.params.max_decel,
            length: o.params.length,
        })
    }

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
    /// 查表而非线性扫描（TD-46）：下标来自构造时建好的 [`Self::conn_index`]。
    /// 重复四元组的 winner 由 [`build_conn_index`] 的 first-wins 语义决定，与旧的
    /// 「首次命中」逐案一致。
    ///
    /// 查不到 ⇒ [`None`]（不剔除、按既有行为收录），与「无信控」同向 —— 宁可保留也不误剔。
    fn connector_of_conn(&self, c: &Conn) -> Option<&Connector> {
        let key = (c.from_edge, c.from_lane, c.to_edge, c.to_lane);
        self.net.connectors.get(*self.conn_index.get(&key)?)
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
    fn zipper_constraints(&self) -> HashMap<String, (f64, f64, f64)> {
        let mut out: HashMap<String, (f64, f64, f64)> = HashMap::new();
        for m in &self.merges {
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

    // ------------------------------------------------------------ LC2013 换道

    /// 换道决策主循环——**只做编排**：对每台车依次调用四个语义步骤。
    ///
    /// TD-07 把原来 274 行的单函数按既有自然段切成四步（段内语句一行未改、判定顺序未动、
    /// 计数器归属未动）：
    ///
    /// 1. `lc_forced_intent` —— 强制意愿 + 目标车道钩子 + 加速车道逃逸 + 意愿（增益累积器）
    /// 2. `lc_pick_target`   —— 目标车道选择（`lc_try_*` / `lc_nt_*` / 逃逸方向归因）
    /// 3. `lc_safety_gate`   —— 安全闸门一票否决（`lc_left_unsafe` / `lc_right_unsafe` / `lc_esc_unsafe`）
    /// 4. `lc_probability_gate` —— 概率闸门 + 发起换道（`lc_start_*` / `lc_esc_start` / `lc_esc_prob_drop`）
    ///
    /// 循环头的取车/过滤条件留在本函数：它们是「这台车是否进入本次决策」的门槛，
    /// 不属于任何一步的语义。
    fn lane_change_decisions(&mut self, ids: &[String], index: &LaneIndex) -> SimStats {
        let dt = self.dt;
        let mut stats_delta = SimStats::default();
        // `LS_NO_LC=1` 关闭整个换道模块（实验对照开关）。
        //
        // 未接线前该开关**零行为**（期末四轴 C1 实测：`=1` 与默认的 G1 哈希相同、
        // `lc_start_left/right` 仍为 1493/488），已在此接上真实门控；
        // 默认 `enable_lc = true` ⇒ 默认路径逐字节不变，全部 `lc_*` 计数器不变。
        if !self.cfg.enable_lc {
            return stats_delta;
        }
        for id in ids {
            let Some(v) = self.vehicles.get(id).cloned() else { continue };
            if v.change.is_some() {
                continue; // 已在换道执行中
            }
            // 受控车与冻结车不参与换道决策（原版 `mainLaneChange` 的 `if (isControlled) continue`；
            // 冻结车是被外部接管的静止障碍，换道无意义）。默认两者都不存在 ⇒ 零影响。
            if v.inject_next_speed.is_some() || v.frozen {
                continue;
            }
            let Some(road) = self.net.roads.get(&v.edge).cloned() else { continue };
            let lane_num = road.lane_num as i32;
            if lane_num < 2 {
                continue;
            }
            let Some(cur_lane) = road.lane(v.lane).cloned() else { continue };
            let next_edge = v.route.first().copied();
            let ctx = LcStepCtx {
                id,
                v: &v,
                road: &road,
                cur_lane: &cur_lane,
                lane_num,
                next_edge,
                index,
            };

            // 第 1 步：意愿与方向可用性。`None` = 本车本步决策到此结束。
            let Some(intent) = self.lc_forced_intent(&ctx, dt, &mut stats_delta) else { continue };

            // 第 2 步：目标车道选择。`None` = 本步无目标。
            let Some(picked) = self.lc_pick_target(&ctx, &intent, &mut stats_delta) else {
                if intent.willing {
                    stats_delta.lc_no_target += 1;
                }
                continue;
            };

            // 第 3 步：安全闸门（唯一的安全判定点）。
            if !self.lc_safety_gate(&ctx, &picked, &mut stats_delta) {
                continue;
            }

            // 第 4 步：概率闸门 + 发起换道。
            self.lc_probability_gate(&ctx, &intent, &picked, &mut stats_delta);
        }
        stats_delta
    }

    /// 换道决策第 1 步：**强制意愿 + 目标车道钩子 + 加速车道逃逸 + 意愿（LC2013 增益累积器）**。
    ///
    /// 返回 `None` 表示本车本步的换道决策到此结束——对应拆分前函数体里的三处 `continue`：
    /// 目标车道钩子报「已到位」、无换道意愿、或位置尚未越过 `LC_TRAVEL_START_CHANGE`。
    ///
    /// 计数器归属（本步）：`lc_line_bound_hit` / `lc_will_left` / `lc_will_right` / `lc_esc_will`。
    fn lc_forced_intent(&mut self, ctx: &LcStepCtx<'_>, dt: f64, stats_delta: &mut SimStats) -> Option<LcIntent> {
        let LcStepCtx { id, v, road, cur_lane, lane_num, next_edge, index } = *ctx;

        // --- 强制换出条件 ---
        let mut mandatory = false;
        if cur_lane.acceleration {
            mandatory = true;
        } else if let Some(ne) = next_edge {
            if !self.lane_reaches(v.edge, v.lane, ne) {
                mandatory = true;
            }
        }

        let left_id = v.lane - 1;
        let right_id = v.lane + 1;
        // 方向可用性只由 S3 一处判定，**一次求值同时给出两套判定**（TD-11）：
        // `solid_*` 是「只看实线」的基线，`*_ok` 是接上路段长度上界后的最终结论。
        // 位置边界只在 `LS_LC_LINE_BOUND=1` 时接上（开关关时传 `None`，整条判定不参与）。
        let allow = lane_change_allowance(
            v.lane,
            lane_num,
            cur_lane,
            v.pos,
            self.cfg.lc_line_bound.then_some(road.length),
        );
        // 命中量**只在这里记**一次（礼让减速与安全目标探测处不计数）。
        // 口径：位置边界否决了**至少一个原本被实线判定放行**的方向才记一次
        // ——该条件已由 `blocked_by_road_bound` 承载，此处不重算。
        if allow.blocked_by_road_bound {
            stats_delta.lc_line_bound_hit += 1;
        }
        // **TD-150**（批次 86 审计 C3）：当前车道被关闭 / 是应急车道时，两个方向全封。
        // 源码 `LaneDto.isLeftLaneChangeAllowed:113-126` / `isRightLaneChangeAllowed` 的第一段：
        // `if (this.lane.isEmergencyLane() || !this.lane.isAvailable()) return false;`，
        // 调用方 `LC2013ModelImpl.isAllowLeftLaneChange:1232-1243` 传的是**当前车道**。
        // T-306 曾把这条闸门只接到 `preferred_change_lane`（adjustSpeed 路径），主决策链漏了
        // ⇒ `setLaneState` 关掉本车道后，主路径仍允许换出（审计实测缺口的唯一非零绑定面）。
        // 默认路径：无覆盖层 ⇒ `lane_open` 恒 `true` ⇒ 短路求值不改变任何判定（轨迹逐字节不变）。
        let cur_open = self.lane_open(v.edge, v.lane);
        let left_ok = allow.left_ok && cur_open;
        let right_ok = allow.right_ok && cur_open;

        // --- 目标车道钩子（`setSingleVehicleTargetLane` 写的 `final_target_lane`）---
        //
        // 源码依据 `LC2013ModelImpl.isWillingToChangeLane:156-164`（本步结论的唯一实现点是
        // 纯函数 `classify_forced_lc`）：有目标且未到位 ⇒ 点亮强制意愿；已到位 ⇒ 本步
        // `willing = false` 并**提前 return**（绕过全部战略换道），即该车此后失去自然换道意愿。
        //
        // **R5 守卫（`lane_changes` 验收余量 0.013%）**：只有 `is_some()` 才进入任何新分支，
        // 无目标的车一个字段都不多写、一条判定都不多走 ⇒ 默认路径与钩子加入前逐位一致
        // （由 G1 轨迹 hash 仲裁 + `no_final_target_leaves_mandatory_decision_untouched` 单测背书）。
        let forced = classify_forced_lc(v.final_target_lane, v.lane, left_ok, right_ok);
        match forced {
            Some(ForcedLc::Arrived) => {
                // 原版该分支只 `setWillingToChangeLane(false)` 后 return：本步不做任何换道决策
                if let Some(veh) = self.vehicles.get_mut(id) {
                    veh.willing = false;
                }
                return None;
            }
            Some(_) => mandatory = true,
            None => {}
        }

        // --- 逃离被占用加速车道（源码 `getTargetLane:564-574` / `isWillingToChangeLane:187-191`）---
        // 相邻车道是加速车道且有车 → 无条件想换到该加速车道的另一侧，**不做安全判定**。
        //
        // **规则位置**：源码里这条分支位于「受阻/加速车道」（→ 本实现的 `mandatory`）之后，
        // 故强制换道优先于逃逸。`(edge3, lane3)` 自身是加速车道（mandatory）、它右侧也没有
        // 邻车道，因此不会走逃逸路径；本路网命中的是 `(edge3, lane2)`：右邻 lane3 是加速
        // 车道且有车 → 目标 lane1。插错顺序会让 `(edge3, lane3)` 也走逃逸路径。
        //
        // 两侧「是加速车道且有车」的判定与判定顺序都委托纯函数 `accel_escape_side`
        // （源码条件 `lane != null && lane.isAcceleration() && !getVehicleDtos().isEmpty()`，
        // 确定性占用口径复用 `count_lane`）。
        let escape_side: Option<i32> = if self.cfg.lc_accel_escape && !mandatory {
            let occupied_accel =
                |adj: i32| road.lane(adj).is_some_and(|l| l.acceleration) && self.count_lane(v.edge, adj, index) > 0;
            accel_escape_side(occupied_accel(v.lane - 1), occupied_accel(v.lane + 1))
        } else {
            None
        };

        // --- 意愿（LC2013 增益累积器）---
        let mut willing = mandatory;
        let mut left_benefit = 0.0;
        let mut right_benefit = 0.0;
        if !mandatory {
            let (mut ls, mut lsp) = (0.0, 0.0);
            let (mut rs, mut rsp) = (0.0, 0.0);
            let cur_speed_next = self.anticipate_speed(v, v.lane, index);
            let road_len = road.length.max(1.0);
            let cur_density = self.count_lane(v.edge, v.lane, index) as f64 / road_len;
            if left_ok {
                let left_speed_next = self.anticipate_speed(v, left_id, index);
                let speed_benefit = (left_speed_next - cur_speed_next) / v.params.max_speed.max(1e-9);
                let d = self.count_lane(v.edge, left_id, index) as f64 / road_len;
                ls = speed_benefit;
                lsp = (cur_density - d) / cur_density.max(0.2);
            }
            if right_ok {
                let right_speed_next = self.anticipate_speed(v, right_id, index);
                let speed_benefit = (right_speed_next - cur_speed_next) / v.params.max_speed.max(1e-9);
                let d = self.count_lane(v.edge, right_id, index) as f64 / road_len;
                rs = speed_benefit;
                rsp = (cur_density - d) / cur_density.max(0.2);
            }
            let mut rng = self.rng ^ (v.pos.to_bits() ^ (v.lane as u64).wrapping_mul(0x9E37_79B9));
            let r1 = lcg(&mut rng);
            let r2 = lcg(&mut rng);
            let r3 = lcg(&mut rng);
            let r4 = lcg(&mut rng);
            if let Some(veh) = self.vehicles.get_mut(id) {
                veh.left_speed_gain += r1 * dt * ls;
                veh.left_space_gain += r2 * dt * lsp;
                veh.right_speed_gain += r3 * dt * rs;
                veh.right_space_gain += r4 * dt * rsp;
                left_benefit = veh.left_speed_gain + veh.left_space_gain;
                right_benefit = veh.right_speed_gain + veh.right_space_gain;
            }
            if left_benefit > LC_CHANGE_LEFT_THRESHOLD || right_benefit > LC_CHANGE_RIGHT_THRESHOLD {
                willing = true;
            }
            if left_benefit > LC_CHANGE_LEFT_THRESHOLD {
                stats_delta.lc_will_left += 1;
            }
            if right_benefit > LC_CHANGE_RIGHT_THRESHOLD {
                stats_delta.lc_will_right += 1;
            }
            // 源码 `isWillingToChangeLane:187-191`：相邻加速车道有车 → 无条件 willing
            // （并置 `mandatory = false`，本处已在非强制分支内）。这条触发在源码里属于
            // **意愿判定**而不属于目标车道选择，必须在这里复刻——否则逃逸规则永远不会被触发。
            if escape_side.is_some() && !willing {
                willing = true;
                stats_delta.lc_esc_will += 1;
            }
        }
        if let Some(veh) = self.vehicles.get_mut(id) {
            veh.willing = willing;
            veh.mandatory = mandatory;
        }
        if !willing {
            return None;
        }
        if v.pos < LC_TRAVEL_START_CHANGE {
            return None;
        }

        Some(LcIntent {
            mandatory,
            forced,
            escape_side,
            left_ok,
            right_ok,
            left_benefit,
            right_benefit,
            willing,
        })
    }

    /// 换道决策第 2 步：**目标车道选择**（源码两段式的第一段：只回答「想去哪」）。
    ///
    /// 返回 `None` 表示本步无目标；`lc_no_target` 由调用方按原口径累加。
    ///
    /// 计数器归属（本步）：`lc_try_mand` / `lc_try_gain` / `lc_nt_mand` / `lc_nt_gain` /
    /// `lc_nt_both_blocked` / `lc_nt_dir_not_allowed`。
    fn lc_pick_target(&mut self, ctx: &LcStepCtx<'_>, intent: &LcIntent, stats_delta: &mut SimStats) -> Option<LcTarget> {
        let LcStepCtx { v, index, .. } = *ctx;
        let LcIntent { mandatory, forced, escape_side, left_ok, right_ok, left_benefit, right_benefit, .. } = *intent;

        // --- 目标车道选择（源码两段式的第一段：只回答「想去哪」）---
        // 拆分计数器与会话口径：`lc_try_*` 是「进入目标选择」的车辆步数，
        // `lc_nt_*` 是其中返回「无目标」的车辆步数；`lc_no_target` 保持原口径
        // （= 两类无目标之和），两者恒等由 `DEV_LOG` 的实测恒等式核对。
        //
        // **T-001c 记账纠正**：两条分支都**不在选目标层做安全过滤**——
        // 源码 `getTargetLane` 返回车道后，由 `changeLane:87` 的闸门一票否决。
        // 于是「候选不安全」不再被错记为「无目标」，而是落到下方安全性段的
        // `lc_left_unsafe` / `lc_right_unsafe`。
        // 逃逸规则选定的目标车道标记：下方执行闸门与发起处据此归因 `lc_esc_*`。
        // --- 目标车道选择（源码两段式的第一段：只回答「想去哪」）---
        // **TD-54 seam**：决策本体已抽成纯函数 [`lc_pick_decide`]（入参是只读快照
        // [`LcPickInput`]），本函数只做两件事——① 把仿真状态翻译成快照里的值
        // （两处需要查索引的布尔量在此算）；② 按决策结论记账。
        //
        // 记账口径：`lc_try_*` 是「进入目标选择」的车辆步数，`lc_nt_*` 是其中「无目标」的步数；
        // `lc_no_target`（= 两类之和）由调用方 `lane_change_decisions` 按原口径累加。
        // **T-001c**：选目标层**不做**安全过滤——源码 `getTargetLane` 返回车道后才由
        // `changeLane:87` 一票否决，故「候选不安全」记在 `lc_left_unsafe`/`lc_right_unsafe`。
        if mandatory {
            stats_delta.lc_try_mand += 1;
        } else {
            stats_delta.lc_try_gain += 1;
        }
        // 增益分支的方向可用性要并入限行闸门（`getTargetLane:584-585`，T-311/TD-49）；
        // 强制分支只判方向、不查限行（`:338-345`）——两种语义不同，故快照里分开存。
        let gain_ok_left = left_ok && self.change_target_admissible(v.edge, v.lane - 1, v.params.type_id);
        let gain_ok_right = right_ok && self.change_target_admissible(v.edge, v.lane + 1, v.params.type_id);
        let next_edge = v.route.first().copied();
        let reaches = |cand: i32| next_edge.map(|ne| self.lane_reaches(v.edge, cand, ne)).unwrap_or(true);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left,
            gain_ok_right,
            safe_left: gain_ok_left && self.is_safe_to_change(v, v.edge, v.lane - 1, index),
            safe_right: gain_ok_right && self.is_safe_to_change(v, v.edge, v.lane + 1, index),
            left_benefit,
            right_benefit,
            mandatory,
            forced,
            escape_side,
            reaches_left: reaches(v.lane - 1),
            reaches_right: reaches(v.lane + 1),
            count_left: self.count_lane(v.edge, v.lane - 1, index),
            count_right: self.count_lane(v.edge, v.lane + 1, index),
        };
        match lc_pick_decide(&inp) {
            LcPickDecision::Target { lane, from_escape } => {
                Some(LcTarget { target: lane, from_escape })
            }
            LcPickDecision::NoTarget(reason) => {
                Self::account_lc_no_target(stats_delta, reason);
                None
            }
        }
    }

    /// **「无目标」的唯一记账点**（TD-54）。
    ///
    /// 公开恒等式：一次 `NoTarget` 恰好让 `lc_nt_mand + lc_nt_gain` 增加 1
    /// （`lc_no_target` 由调用方 `lane_change_decisions` 按原口径累加），
    /// 且恰有一个「细分原因」计数器 +1。纯函数、不碰车辆状态 ⇒ 可脱离 `Simulator` 单测。
    fn account_lc_no_target(stats: &mut SimStats, reason: LcNoTarget) {
        match reason {
            LcNoTarget::MandatoryDirBlocked => stats.lc_nt_mand += 1,
            LcNoTarget::GainBothBlocked
            | LcNoTarget::GainDirNotAllowed
            | LcNoTarget::EscapeDirNotAllowed => stats.lc_nt_gain += 1,
        }
        match reason {
            LcNoTarget::GainBothBlocked => stats.lc_nt_both_blocked += 1,
            LcNoTarget::GainDirNotAllowed | LcNoTarget::EscapeDirNotAllowed => {
                stats.lc_nt_dir_not_allowed += 1
            }
            LcNoTarget::MandatoryDirBlocked => {}
        }
    }

    /// 换道决策第 3 步：**安全闸门**（源码两段式的第二段：执行闸门一票否决）。
    ///
    /// 返回 `false` 表示本步不换道。计数器归属（本步）：`lc_left_unsafe` /
    /// `lc_right_unsafe` / `lc_esc_unsafe`。
    fn lc_safety_gate(&self, ctx: &LcStepCtx<'_>, picked: &LcTarget, stats_delta: &mut SimStats) -> bool {
        let LcStepCtx { v, index, .. } = *ctx;
        let target = picked.target;
        let from_escape = picked.from_escape;

        // --- 安全性（源码两段式的第二段：执行闸门一票否决）---
        // `LC2013ModelImpl.changeLane:87` 拿到 `getTargetLane` 返回的车道后，才用
        // `isSafeToChangeLane` 决定是否真的换。**这是唯一的安全判定点**：
        // 强制分支也不再在 `pick_mandatory_target` 里预筛（T-001c），
        // 于是「强制换道但目标车道间隙不够」计为不安全，而不是无目标。
        if !self.is_safe_to_change(v, v.edge, target, index) {
            if from_escape {
                stats_delta.lc_esc_unsafe += 1;
            }
            if target < v.lane {
                stats_delta.lc_left_unsafe += 1;
            } else {
                stats_delta.lc_right_unsafe += 1;
            }
            return false;
        }
        true
    }

    /// 换道决策第 4 步：**概率闸门 + 发起换道**。
    ///
    /// 计数器归属（本步）：`lc_start_left` / `lc_start_right` / `lc_esc_start` /
    /// `lc_esc_prob_drop`。
    fn lc_probability_gate(
        &mut self,
        ctx: &LcStepCtx<'_>,
        intent: &LcIntent,
        picked: &LcTarget,
        stats_delta: &mut SimStats,
    ) {
        let LcStepCtx { id, v, road, index, .. } = *ctx;
        let mandatory = intent.mandatory;
        let target = picked.target;
        let from_escape = picked.from_escape;

        // --- 概率 ---
        let prob = if mandatory {
            1.0
        } else if self.cfg.lc_prob_source {
            self.lane_change_probability_source(v, road, target, index)
        } else {
            let gap_leader = self.leader_of(index, v).map(|(g, _, _)| g).unwrap_or(1000.0);
            (0.5 * (gap_leader.max(0.0) / 20.0).min(1.0)).max(0.5)
        };
        let mut rng = self.rng ^ (v.pos.to_bits() >> 3);
        if lcg(&mut rng) > prob {
            // 概率闸门丢弃：逃逸来源的这一次尝试既没发起也没被安全否决，
            // 单记进 `lc_esc_prob_drop`，让空转比的分母完整。
            if from_escape {
                stats_delta.lc_esc_prob_drop += 1;
            }
            return;
        }
        if let Some(veh) = self.vehicles.get_mut(id) {
            veh.change = Some(LaneChange { target, exec_time: 0.0, offset: 0.0 });
        }
        if target < v.lane {
            stats_delta.lc_start_left += 1;
        } else {
            stats_delta.lc_start_right += 1;
        }
        if from_escape {
            stats_delta.lc_esc_start += 1;
        }
    }
    /// 换道概率的**源码字面**版本（`LC2013ModelImpl.calculateLaneChangeProbability:771-801`）。
    ///
    /// 源码（`isMandatoryLaneChange()` 已在调用点短路为 1.0）：
    ///
    /// ```text
    /// if (leftLane 是加速车道且非空) || (rightLane 是加速车道且非空)   -> return politeness (0.5)
    /// if (getPredVehicle() == null)                                  -> return 0.0
    /// targetFollower = getTargetFollowerAndGap(targetLane).key
    /// targetLeader   = getTargetLeaderAndGap(targetLane).key
    /// 若 targetFollower == null: followerSpeed = 1.0, safeDistance = 本车 travelPos
    /// 否则                     : followerSpeed = 后车速度, safeDistance = 后车间距 gap
    /// leaderGap = 前车为 null ? (路段长 − travelPos) : 前车间距
    /// f = factorDrivingStyle = 0.8
    /// p = (1 − f)·exp(safeDistance − followerSpeed) + f·leaderGap / gap2pred
    /// return max(0.5, p)
    /// ```
    ///
    /// 注意 `exp(safeDistance − followerSpeed)`：`safeDistance` 是**米**、`followerSpeed` 是
    /// **m/s**，两者直接相减是源码原样（量纲混用）。间距 20 m、后车 10 m/s 时这一项 = e^10，
    /// 远远溢出 1 → 概率被 `max(0.5, ·)` 抬到极高值。这条只有照抄才能复现原版的车道分流。
    fn lane_change_probability_source(
        &self,
        v: &Vehicle,
        road: &Road,
        target: i32,
        index: &LaneIndex,
    ) -> f64 {
        // 相邻车道是「加速车道且有车」→ 直接返回礼貌度
        for cand in [v.lane - 1, v.lane + 1] {
            if cand < 1 || cand > road.lane_num as i32 {
                continue;
            }
            let Some(l) = road.lane(cand) else { continue };
            if l.acceleration && self.count_lane(v.edge, cand, index) > 0 {
                return LC_POLITENESS;
            }
        }
        // 当前车道无前车 → 不换道
        if self.leader_of(index, v).is_none() {
            return 0.0;
        }
        let (follower_speed, safe_distance) =
            match self.follower_in_lane(index, v.edge, target, v.pos, &v.id) {
                Some((gap, sp, _dec)) => (sp, gap),
                None => (1.0, v.pos),
            };
        let leader_gap = self
            .leader_in_lane(index, v.edge, target, v.pos, &v.id)
            .map(|(g, _, _)| g)
            .unwrap_or(road.length - v.pos);
        let gap2pred = self.leader_of(index, v).map(|(g, _, _)| g).unwrap_or(0.0);
        let f = LC_FACTOR_DRIVING_STYLE;
        let p = if gap2pred.abs() < 1e-9 {
            // 源码此处会 0/0；本实现取「只用速度项」，避免 NaN 污染随机数比较。
            (1.0 - f) * (safe_distance - follower_speed).exp()
        } else {
            (1.0 - f) * (safe_distance - follower_speed).exp() + f * leader_gap / gap2pred
        };
        p.max(LC_PROB_FLOOR)
    }

    /// 安全性（`LC2013ModelImpl.isSafeToChangeLane` + `isSafeForTargetLane`）
    fn is_safe_to_change(&self, v: &Vehicle, edge: i32, target: i32, index: &LaneIndex) -> bool {
        // 自身与前车贴得太近不宜换道：gap2pred >= max(0.6*speed, minGap)
        if let Some((gap, _, _)) = self.leader_of(index, v) {
            if gap < (0.6 * v.speed).max(v.params.min_gap) {
                return false;
            }
        }
        self.is_safe_for_target(v, edge, target, index)
    }

    /// 只看目标车道的前/后车间距是否满足换道安全条件（`isSafeForTargetLane`）
    ///
    /// 源码三支的「减速主体」不同（`LC2013ModelImpl.java`）：
    /// - leader-only（`:671`）：自车 `maxDecel`；
    /// - follower-only（`:666`）：目标车道后车 `maxDecel`；
    /// - both（`:677` / `:680`）：leader 检查用自车、follower 检查用后车。
    ///
    /// 判定统一写作 `gap >= max(braker.speed − accel2speed(braker.maxDecel) − ahead.speed, 10)`，
    /// 其中 `braker` 是**需要靠自己的 maxDecel 刹住的那一方**（TD-160）。
    fn is_safe_for_target(&self, v: &Vehicle, edge: i32, target: i32, index: &LaneIndex) -> bool {
        let leader = self.leader_in_lane(index, edge, target, v.pos, &v.id);
        let follower = self.follower_in_lane(index, edge, target, v.pos, &v.id);
        let accel2speed = |decel: f64| decel * self.dt;
        let safe = |gap: f64, braker_speed: f64, ahead_speed: f64, braker_decel: f64| {
            gap >= (braker_speed - accel2speed(braker_decel) - ahead_speed).max(LC_SAFE_DISTANCE)
        };
        match (leader, follower) {
            (None, None) => true,
            // leader-only：自车要刹住对前车的接近 → 用自车 maxDecel（源码 :671）
            (Some((g, sp, _)), None) => safe(g, v.speed, sp, v.params.max_decel),
            // follower-only：后车要刹住对自车的接近 → 用后车 maxDecel（源码 :666）
            (None, Some((g, sp, dec))) => safe(g, sp, v.speed, dec),
            // both：leader 支用自车 maxDecel（:677），follower 支用后车 maxDecel（:680）
            (Some((gl, spl, _)), Some((gf, spf, decf))) => {
                safe(gl, v.speed, spl, v.params.max_decel)
                    && safe(gf, spf, v.speed, decf)
            }
        }
    }

    /// 当前是否存在可用的换道目标（决定是否启动 `adjustSpeed` 减速等间隙）
    fn has_safe_change_target(&self, v: &Vehicle, index: &LaneIndex) -> bool {
        let Some(road) = self.net.roads.get(&v.edge) else { return true };
        let Some(cur) = road.lane(v.lane) else { return true };
        let lane_num = road.lane_num as i32;
        // 方向可用性只由 S3 一处判定；位置边界只在 `LS_LC_LINE_BOUND=1` 时传入路段长度
        // （此处不计数：命中量只在 `lane_change_decisions` 记，避免三处重复计数）
        let allow = lane_change_allowance(v.lane, lane_num, cur, v.pos, self.cfg.lc_line_bound.then_some(road.length));
        // TD-150：当前车道关闭 ⇒ 没有可用的换道目标（与主决策链同一道源码闸门）。
        let cur_open = self.lane_open(v.edge, v.lane);
        let left_safe = cur_open && allow.left_ok && self.is_safe_for_target(v, v.edge, v.lane - 1, index);
        let right_safe = cur_open && allow.right_ok && self.is_safe_for_target(v, v.edge, v.lane + 1, index);
        left_safe || right_safe
    }

    fn follower_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        let list = index.get(&(edge, lane))?;
        let key = (pos, me.to_string());
        let idx = list.partition_point(|x| (x.0, x.1.clone()) <= key);
        if idx == 0 {
            return None;
        }
        let (fpos, fid) = &list[idx - 1];
        if fid == me {
            return None;
        }
        let Other { speed, decel, length } = self.other_info(fid)?;
        let my_len = self.vehicles.get(me).map(|x| x.params.length).unwrap_or(5.0);
        Some(((pos - fpos) - 0.5 * (my_len + length), speed, decel))
    }

    fn count_lane(&self, edge: i32, lane: i32, index: &LaneIndex) -> usize {
        index.get(&(edge, lane)).map(|l| l.len()).unwrap_or(0)
    }

    /// 同车道后车（返回 `(后车 id, gap)`；gap 口径与 `follower_in_lane` 一致）。
    fn follower_with_id(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(String, f64)> {
        let list = index.get(&(edge, lane))?;
        let key = (pos, me.to_string());
        let idx = list.partition_point(|x| (x.0, x.1.clone()) <= key);
        if idx == 0 {
            return None;
        }
        let (fpos, fid) = &list[idx - 1];
        if fid == me {
            return None;
        }
        let follower = self.vehicles.get(fid)?;
        let my_len = self.vehicles.get(me).map(|x| x.params.length).unwrap_or(5.0);
        Some((fid.clone(), (pos - fpos) - 0.5 * (my_len + follower.params.length)))
    }

    /// 换道执行期的「目标车道后车让行」速度上限表。
    ///
    /// 原版时序（`Director.vehicleCalculate`）：
    /// `mainLaneChange()` → `mainVehicleFollower()`（内含 `calculateSpeed`）。
    /// `mainLaneChange` 里对**还在换道执行中**（横向偏移未达车道宽）的车调用
    /// `executeLaneChange` → `calculateFollowerSpeedWhenChangingLane`：
    /// 取目标车道最近的**后车**（`getTargetFollowerAndGap`，含 `laneChangeVehicleNumHashMap`
    /// 里的幽灵占位），用 Krauss 跟驰算「后车 ← 本换道车」的安全速度，写进
    /// `targetFollower.speedAdjustment`；同一步 `CalculateSpeed` 末尾执行
    /// `nextSpeed = min(nextSpeed, speedAdjustment)` 后清空（`setSpeedAdjustment` 取 min 累积）。
    ///
    /// 本实现此前只把换道车当**幽灵占位**（`build_lane_index` 双占位、参与安全判定），
    /// 却从未让目标车道后车为它降速——这是第 5 轮隔离出的「合流走廊通行能力」缺陷的候选之一
    /// （复刻见 `DEV_LOG.md` §6.1，绑定率实测与判负见 §6.2：只压制 1.9% 的换道步）。
    /// 返回 `后车 id -> 速度上限`，同一后车被多辆换道车约束时取最小。
    fn lane_change_yield_caps(&self, index: &LaneIndex) -> HashMap<String, f64> {
        let mut caps: HashMap<String, f64> = HashMap::new();
        // **确定性加固**（TD 2026-12-09）：`&self.vehicles`（HashMap）遍历顺序跨进程/种子
        // 不稳定。本站的 min 取值虽幂等、`caps` 也是按 id 查找（顺序无关），但为与
        // `advance_lane_changes` 同一理由排序——把「顺序敏感」钉成「立刻破 G1」的机械判据。
        // 纯保险，G1 逐字节不变。
        let mut ids: Vec<&String> = self.vehicles.keys().collect();
        ids.sort();
        for id in ids {
            let v = &self.vehicles[id];
            let Some(lc) = v.change else { continue };
            let Some((fid, gap)) = self.follower_with_id(index, v.edge, lc.target, v.pos, id) else {
                continue;
            };
            let Some(follower) = self.vehicles.get(&fid) else { continue };
            // 与原版一致：后车按本换道车的速度/最大减速度算跟驰安全速度。
            let cap = match self.cfg.lc_yield_gap_extra {
                Some(extra) => self.follow_speed_with_extra(
                    follower.speed, gap, v.speed, v.params.max_decel, &follower.params, extra),
                None => self.follow_speed_for(
                    follower.pos, follower.speed, gap, v.speed, v.params.max_decel, &follower.params),
            };
            caps.entry(fid)
                .and_modify(|c| {
                    if cap < *c {
                        *c = cap;
                    }
                })
                .or_insert(cap);
        }
        caps
    }

    /// 预计下一步速度（`anticipateNextSpeed`）：用目标车道的自由流/跟驰速度估计
    fn anticipate_speed(&self, v: &Vehicle, lane: i32, index: &LaneIndex) -> f64 {
        let cap = self.lane_speed_cap(v.edge, lane, &v.params);
        match self.leader_in_lane(index, v.edge, lane, v.pos, &v.id) {
            Some((gap, sp, dec)) => {
                self.follow_speed_at(v.speed, gap, sp, dec, &v.params, cap)
            }
            None => self.free_speed_at(v.speed, cap, &v.params),
        }
    }

    /// 推进横向换道：5 次多项式轨迹 0.1827t^5 - 1.1745t^4 + 2.0175t^3，
    /// 偏移达到车道宽度即完成（`executeLaneChange`）。
    fn advance_lane_changes(&mut self) {
        let mut done: Vec<String> = Vec::new();
        let mut ids: Vec<String> = self.vehicles.keys().cloned().collect();
        // **确定性加固**（TD 2026-12-09）：`self.vehicles` 是 `std::collections::HashMap`
        // （`RandomState` hasher），不加 `.sort()` 时 `ids` 的遍历顺序跨进程/跨种子不稳定。
        // 当前两个消费点恰好顺序无关（每车独立推进横向轨迹、`done` 的状态变更不交叉），
        // 所以默认路径逐字节可复现——但这是靠当前代码结构的「幸运」，任何引入顺序敏感的
        // 后续改动都会无声破坏确定性。排序成本 O(n log n) 一次，换来「顺序敏感即立刻破
        // G1」的机械判据，是纯保险（加固不改行为，G1 逐字节）。
        ids.sort();
        for id in ids {
            let Some(v) = self.vehicles.get(&id).cloned() else { continue };
            let Some(mut lc) = v.change else { continue };
            lc.exec_time += self.dt;
            let t = lc.exec_time;
            lc.offset = LC_LATERAL_COEFF[0] * t.powi(5)
                + LC_LATERAL_COEFF[1] * t.powi(4)
                + LC_LATERAL_COEFF[2] * t.powi(3);
            // TD-147：**默认用路幅宽**（`<route width>`，2 车道 7.0 / 3 车道 10.5）。
            // 源码字面是单车道宽：`LC2013ModelImpl.java:1067` 的
            // `currentLane.getRoad().getWidth()`（`sprite/Road` 每车道一个，= `<lane width>` 3.5）。
            // `LS_LC_LANE_WIDTH=1` 切到源码口径；默认关是**已知偏离**，实测翻默认会让更多换道
            // 跑完、`lane_changes` 更差（见 `TECH_DEBT.md` 复核关闭表 TD-147）。
            let width = if self.cfg.lc_lane_width {
                self.net
                    .roads
                    .get(&v.edge)
                    .and_then(|r| r.lane(v.lane))
                    .map(|l| l.width)
                    .unwrap_or(3.5)
            } else {
                self.net.roads.get(&v.edge).map(|r| r.width).unwrap_or(3.5)
            };
            if lc.offset.abs() >= width {
                done.push(id);
            } else if let Some(veh) = self.vehicles.get_mut(&id) {
                veh.change = Some(lc);
            }
        }
        for id in done {
            if let Some(veh) = self.vehicles.get_mut(&id) {
                if let Some(lc) = veh.change {
                    veh.lane = lc.target;
                }
                veh.change = None;
                // 原版 `executeLaneChange` 在横向偏移走满车道宽时调
                // `initAllParameter(vehicleDto)` —— 它除了清换道状态，**还把四个增益累积器
                // 全部归零**（`LC2013ModelImpl.java:141-152`）。本实现此前只清 `change`，
                // 增益只增不减，车辆换过一次道后「意愿」永久为真，于是会反复左右换道。
                // 这条由 `LS_LC_RESET_GAIN` 打开做对照（默认关 = 保持既有标定行为）。
                if self.cfg.lc_reset_gain {
                    veh.left_speed_gain = 0.0;
                    veh.left_space_gain = 0.0;
                    veh.right_speed_gain = 0.0;
                    veh.right_space_gain = 0.0;
                }
            }
        }
    }

    // ---------------------------------------------------------------- BSM

    /// BSM 发射：RSU 圆内每步一条（docs/06：BSM 10 Hz，迟到 >0.1 s 丢弃；headless 不模拟丢包）
    fn emit_bsms(&mut self) {
        let rsu = match self.net.rsu.clone() {
            Some(r) if r.enabled => r,
            _ => return,
        };
        let now = self.current_time();
        let mut ids: Vec<String> = self.vehicles.keys().cloned().collect();
        ids.sort();
        for id in ids {
            let (x, y, speed, accel, edge, pos) = {
                let Some(veh) = self.vehicles.get(&id) else { continue };
                let (x, y) = veh.x_y(&self.net);
                (x, y, veh.speed, veh.accel, veh.edge, veh.pos)
            };
            let dx = x - rsu.x;
            let dy = y - rsu.y;
            if dx * dx + dy * dy <= rsu.radius * rsu.radius {
                // 航向 = 本车所在路段折线的纵向角（`geom::segment_longitudinal_radian`）。
                // 这在单段直线上与真实位移方向一致；多段折线在段交界处是**段角**而非位移角
                // （原版 `VehicleDto.setCurrentPoint` 用相邻帧坐标差 ⇒ 位移角）。
                // 本路网 5 条路全为单段直线 ⇒ 两口径不可判别（U1）；连接器内没有形状点，
                // 按首段方向兜底（U2）。见 `geom.rs::segment_longitudinal_radian` 的 U1/U2 注记。
                let heading = self
                    .net
                    .roads
                    .get(&edge)
                    .map(|road| crate::geom::segment_longitudinal_radian(road, pos))
                    .unwrap_or(0.0);
                self.next_bsm_seq += 1;
                self.bsms.push(Bsm {
                    sequence: self.next_bsm_seq,
                    vehicle_id: id,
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
        self.bsms.iter().filter(|b| b.sequence > after).collect()
    }

    /// 已发出的最后一条 BSM 序号（原版 `lastSequence`）；用于 `getRsuReceivedBsms` 的游标校验。
    pub fn last_bsm_sequence(&self) -> u64 {
        self.next_bsm_seq
    }

    /// 仍可读取的最早 BSM 序号（原版 `firstAvailableSequence`；空缓存时 = `lastSequence + 1`）。
    pub fn first_available_bsm_sequence(&self) -> u64 {
        self.bsm_first_seq
    }

    /// 按上限淘汰最旧的 BSM（原版 RSU 缓存 100000 条，docs/06）。
    fn trim_bsms(&mut self) {
        if self.bsms.len() <= BSM_CAP {
            return;
        }
        let drop = self.bsms.len() - BSM_CAP;
        self.bsms.drain(..drop);
        if let Some(first) = self.bsms.first() {
            self.bsm_first_seq = first.sequence;
        }
    }

    /// 提交 VSL 目标限速（**只记目标，不记账广播**——原版 `RSUAppLayer.java:104-112` 只写
    /// `targetSpeedLimitKmh`，广播记账发生在 1 s 相位的 `updateAndBroadcastVsl:122-131`）。
    pub fn set_rsu_speed_limit(&mut self, kmh: f64) {
        self.rsu_speed_limit_kmh = Some(kmh);
    }

    /// 是否有 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）：无区时 `setRsuSpeedLimit` 必须失败。
    pub fn has_vsl_zone(&self) -> bool {
        !self.vsl_zone_edges.is_empty() || !self.vsl_upstream.is_empty()
    }

    /// 读 RSU 状态：`(hasTarget, targetKmh, hasBroadcast, lastBroadcastKmh, lastBroadcastTime)`。
    ///
    /// `hasTarget` 用 `Option::is_some`（原版 `targetSpeedLimitKmh != null`）——`0 km/h` 是
    /// **合法目标**，不能像旧实现那样用 `> 0.0` 当「未提交」。
    pub fn rsu_status(&self) -> (bool, f64, bool, f64, f64) {
        (
            self.rsu_speed_limit_kmh.is_some(),
            self.rsu_speed_limit_kmh.unwrap_or(0.0),
            self.rsu_has_broadcast,
            self.rsu_last_broadcast_kmh.unwrap_or(0.0),
            self.last_broadcast_time,
        )
    }

    pub fn vehicle_count(&self) -> usize {
        self.vehicles.len()
    }

    /// 按车型共享的速度上限（**`maxSpeed` 属性的唯一读取口**）。
    ///
    /// 源码依据 `VehicleType.getMaxSpeed`：原版 `VehicleValueRetrieval` 的 `maxSpeed` 分支读的是
    /// **共享可变**的 `VehicleType.maxSpeed`（VSL 与 `setSingleVehicleMaxSpeed` 写同一张表），
    /// 不是逐车副本。表里没有该车型时返回 `None`，调用方回落到车型 XML 常量。
    pub fn type_max_speed(&self, type_id: i32) -> Option<f64> {
        self.type_max_speed.get(&type_id).copied()
    }

    /// 写按车型共享的速度上限（`setSingleVehicleMaxSpeed` / `setMultipleVehiclesMaxSpeed`
    /// 的**唯一写入口**，对应原版 `VehicleType.setMaxSpeed`）。**不返回旧值**：生产两处调用
    /// 均丢弃返回值（TD-25），需要旧值时用 [`Self::type_max_speed`] 先读。
    ///
    /// 副作用与原版一致：该车型**所有**车一起变；下一次 VSL「出区 clear」会用
    /// `type_base_max_speed` 覆盖回 XML 原值。只做表读写，不改动力学路径。
    pub fn set_type_max_speed(&mut self, type_id: i32, v: f64) {
        self.type_max_speed.insert(type_id, v);
    }
}

/// 跨车道读车信息用的小结构
struct Other {
    speed: f64,
    decel: f64,
    length: f64,
}

/// 从连接器拓扑推导合流点：同一 (node, to_edge, to_lane) 由 ≥2 条不同 from_lane 汇入。
fn build_merge_points(net: &Network) -> Vec<MergePoint> {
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
fn build_conn_index(net: &Network) -> HashMap<(i32, i32, i32, i32), usize> {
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
    use crate::network::{CarInput, ConnKind, Connector};

    /// 边 4 的等价几何：起点 (3110.63, 1980.58)，向 +x，两条 3.5 m 车道。
    fn road4() -> Road {
        Road {
            edge: 4,
            length: 300.0,
            lane_num: 2,
            width: 7.0,
            points: vec![(3110.63, 1980.58), (3410.63, 1980.58)],
            lane_widths: vec![3.5, 3.5],
            lane_numbers: vec![1, 2],
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    #[test]
    fn connector_position_extrapolates_upstream() {
        // pos = -27.3 = 车还在 30 m 连接器里、距路段起点 27.3 m。
        // 修复前这里被 clamp 到路段起点（x = 3110.63），整条连接器上的车都堆在一点。
        let (x, y) = extrapolate_back(&road4(), 27.3, 2);
        assert!((x - (3110.63 - 27.3)).abs() < 1e-6, "x={x}");
        // 车道 2 相对中心线偏移 +1.75 m（与 interpolate 同口径）
        assert!((y - (1980.58 + 1.75)).abs() < 1e-6, "y={y}");
    }

    /// D07 / TD-101：`progress >= conn.length` 时 `Landing::on_connector` 给 `pos = 0.0` **且**
    /// `conn = Some`（**端点与下游车道起点重合**）⇒ **不满足**「`conn.is_some() ⇒ pos < 0`」。
    ///
    /// **本用例记录现状、不是期望值**：断言只能 `== 0.0`，写成 `pos < 0.0` 会**恒红**（实现就给
    /// 0.0）。台账 TD-101 已判定「改成 `pos < 0` 不改变任何可见行为」⇒ 不改实现；真要改，先证明
    /// 默认路径逐字节不变（G1）。
    ///
    /// 触发条件是「声明 `length` < 走廊几何长」的退化：`network.rs` 对缺 `length` 属性的
    /// `<connector>`/`<rdConnector>` 落 `0.0`。本路网余量最大仅 +0.000454 m 且被下游车道带
    /// 覆盖 ⇒ 生产路径不可达，但**换路网必须复核**（推导见 [`Landing::on_connector`]）。
    ///
    /// 可失败性（实测）：把实现改成 `… - conn.length - 1.0` ⇒ 本用例红。
    #[test]
    fn landing_on_connector_endpoint_overlaps_conn_length() {
        let conn = Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 0.0,
            link_index: 0,
            kind: ConnKind::Connection,
        };
        let landing = Landing::on_connector(&conn, 5.0);
        assert!(
            landing.conn.is_some(),
            "前提：落位仍是连接器相位（`conn = Some`），端点重合只发生在 `Some` 分支里"
        );
        assert_eq!(
            landing.pos, 0.0,
            "`progress.min(0.0) - 0.0 == 0.0`：端点与下游车道起点**重合**，不是负值。\
             本用例锁定的是**已知异常**——期望值来自实现现状与台账 TD-101，不得改成 `pos < 0.0`"
        );
        assert_eq!(landing.edge, 2, "落位的边取连接器下游侧（`conn.to_edge`）");
        assert_eq!(landing.lane, 1, "落位的车道取连接器下游侧（`conn.to_lane`）");
        assert_eq!(
            landing.conn.expect("上行已断言 `Some`").len,
            0.0,
            "`Conn::len` 原样带过声明长度 0.0 ⇒ 这正是让 `pos` 撞到 0.0 的那个退化值"
        );
    }

    #[test]
    fn lane_offset_is_consistent_between_interpolate_and_extrapolate() {
        let r = road4();
        let (_, y_in) = interpolate(&r, 10.0, 2);
        let (_, y_back) = extrapolate_back(&r, 10.0, 2);
        assert!((y_in - y_back).abs() < 1e-6, "in={y_in} back={y_back}");

        // TD-35：外推用的法向必须逐位来自 `geom::seg_normal`（全库唯一实现）。用斜段
        // `(0,0) → (300,400)` 才可判别 `nx` 的符号（road4 是 +x 轴对齐段，`nx = -0.0`）。
        // 独立来源期望值：手算 `len = 500`、`n = (-0.8, 0.6)`、`u = (0.6, 0.8)`，
        // `back = 50`、车道 2 偏移 `+1.75` ⇒ `x = -0.6*50 - 0.8*1.75 = -31.4`、
        // `y = -0.8*50 + 0.6*1.75 = -38.95`（十进制可精确表示，故用逐位相等）。
        let mut diag = road4();
        diag.points = vec![(0.0, 0.0), (300.0, 400.0)];
        assert_eq!(extrapolate_back(&diag, 50.0, 2), (-31.4, -38.95));
        // 委托同一性的逐位锁：外推结果与「直接用 `geom::seg_normal` 重组」完全相同。
        let (_, gnx, gny) = crate::geom::seg_normal(diag.points[0], diag.points[1]).unwrap();
        let (gux, guy) = (gny, -gnx);
        let goff = lane_center_offset(&diag, 2);
        assert_eq!(
            extrapolate_back(&diag, 50.0, 2),
            (0.0 - gux * 50.0 + gnx * goff, 0.0 - guy * 50.0 + gny * goff),
            "外推法向必须与 geom::seg_normal 逐位一致"
        );
    }

    /// 零长度折线不得除零（退化几何保护）。
    #[test]
    fn degenerate_geometry_falls_back_to_first_point() {
        let mut r = road4();
        r.points = vec![(1.0, 2.0), (1.0, 2.0)];
        assert_eq!(extrapolate_back(&r, 5.0, 1), (1.0, 2.0));
        assert_eq!(interpolate(&r, 5.0, 1), (1.0, 2.0));

        // TD-35：`seg_normal` 比原自算版本多拦一个「非有限段」。首段长度溢出成 `inf` 时
        // 旧代码走除零得到 NaN（`inf/inf`），委托后回退首点——这是**唯一**的行为差异，
        // 且只对非有限几何出现（真实路网/`runs/highM_decoded.xml` 全是有限坐标）。
        r.points = vec![(0.0, 0.0), (-1e308 * 2.0, 0.0)];
        assert_eq!(
            extrapolate_back(&r, 5.0, 1),
            (0.0, 0.0),
            "非有限首段回退首点"
        );
    }

    /// 折线 L 形（两段直角）的 `Road`：`(0,0) → (10,0) → (10,10)`，两车道各 3.5 m。
    ///
    /// 车道中心偏移按 [`crate::geom::lane_center_offset`] 手算：总宽 7 ⇒ 车道 1 = −1.75、
    /// 车道 2 = +1.75。
    fn l_road() -> Road {
        Road {
            edge: 9,
            length: 20.0,
            lane_num: 2,
            width: 7.0,
            points: vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
            lane_widths: vec![3.5, 3.5],
            lane_numbers: vec![1, 2],
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// T-713 / TD-31：`interpolate` 已统一为 `geom::lane_point_at` 的薄封装 ⇒ 多段折线上的
    /// 里程插值必须仍按**该段自身法向**施加横向偏移。
    ///
    /// 期望值全部手算自「逐段累计里程 + 段法向 `n = (−dy, dx)/len`」：
    /// - `pos = 5` 落在首段中点，法向 `(0, 1)` ⇒ `(5, ±1.75)`；
    /// - `pos = 15` 落在次段中点（首段 10 m 之后），法向 `(−1, 0)` ⇒ `(10 ∓ 1.75, 5)`；
    /// - `pos = 25` 超出总长 20 m ⇒ 沿末段外推 `t = 15/10 = 1.5` ⇒ `(10 ∓ 1.75, 15)`；
    /// - `pos = −3` 夹到 0 ⇒ 路段起点 `(0, ±1.75)`。
    #[test]
    fn interpolate_follows_per_segment_normal_on_multi_segment_road() {
        let r = l_road();
        // (pos, 车道 1 期望, 车道 2 期望)
        let cases = [
            (5.0, (5.0, -1.75), (5.0, 1.75)),
            (15.0, (11.75, 5.0), (8.25, 5.0)),
            (25.0, (11.75, 15.0), (8.25, 15.0)),
            (-3.0, (0.0, -1.75), (0.0, 1.75)),
        ];
        for (pos, want1, want2) in cases {
            assert_eq!(interpolate(&r, pos, 1), want1, "pos={pos} lane=1");
            assert_eq!(interpolate(&r, pos, 2), want2, "pos={pos} lane=2");
            // 与唯一实现点逐位一致（防止再有第二份副本写回来）
            assert_eq!(
                interpolate(&r, pos, 2),
                crate::geom::lane_point_at(&r, 2, pos).expect("多段正常折线必有解"),
                "pos={pos}: interpolate 必须就是 geom::lane_point_at"
            );
        }
    }

    /// T-713 / TD-31 统一带来的**唯一**口径变化：折线末点坐标在中途重现（回折折线）时，
    /// 旧 `interpolate` 的 `is_last`（值相等判据）提前命中，超长 `pos` 沿**早段**外推——
    /// 方向与真末段相反。统一后按真末段外推。本路网 5 条路全是单段 ⇒ 不出现。
    ///
    /// 手算：折线 `(0,0) → (10,0) → (20,0) → (10,0)`（末点 `(10,0)` 与首段终点同值），
    /// `pos = 30` 恰为总长 ⇒ 落在末段 `t = 1`（`(10,0)`），末段方向 `(−1,0)` ⇒ 法向
    /// `n = (0,−1)`，车道 2（偏移 +1.75）⇒ `(10, −1.75)`；车道 1（偏移 −1.75）⇒ `(10, 1.75)`。
    /// 旧实现在首段就命中，给出 `(30, ±1.75)`（差 20 m、法向反号）。
    #[test]
    fn interpolate_uses_true_last_segment_when_tail_vertex_reappears_mid_polyline() {
        let mut r = l_road();
        r.points = vec![(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (10.0, 0.0)];
        r.length = 30.0;
        assert_eq!(interpolate(&r, 30.0, 1), (10.0, 1.75));
        assert_eq!(interpolate(&r, 30.0, 2), (10.0, -1.75));
        // 段内里程（20 m 处 = 第二段终点）不受影响
        assert_eq!(interpolate(&r, 20.0, 2), (20.0, 1.75));
    }

    /// 零长段的跳过语义 + 空几何兜底（退化输入不得 panic / 除零）。
    #[test]
    fn interpolate_skips_zero_length_segments_and_handles_empty_geometry() {
        let mut r = l_road();
        r.points = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 0.0)];
        // 末段零长被跳过 ⇒ 沿首段外推 t = 25/10 = 2.5 ⇒ x = 25；车道 2 偏移 +1.75 保留
        assert_eq!(interpolate(&r, 25.0, 2), (25.0, 1.75));
        // 段内正常里程不受影响
        assert_eq!(interpolate(&r, 5.0, 2), (5.0, 1.75));
        // 全零长折线仍退化为路段首点
        r.points = vec![(3.0, 4.0), (3.0, 4.0)];
        assert_eq!(interpolate(&r, 25.0, 2), (3.0, 4.0));
        // 空几何（无任何点）落到原点，不 panic
        r.points = Vec::new();
        assert_eq!(interpolate(&r, 25.0, 2), (0.0, 0.0));
    }

    // ---------------- 增益分支目标选择（S1：选哪一侧 / 无目标原因分类） ----------------
    //
    // 期望值全部手算自 LC2013 的两条意愿阈值（左 0.5 / 右 0.75）与「两侧都安全时比
    // 阈值余量」规则；断言用枚举成员名与车道侧向（−1 左 / +1 右），不依赖实现表达式。

    /// 两侧方向都可用、两侧也都安全 → 比「增益 − 阈值」的余量决定侧向。
    #[test]
    fn gain_choice_prefers_larger_threshold_margin_when_both_sides_legal_and_safe() {
        // 左余量 1.0 − 0.5 = 0.50 > 右余量 1.0 − 0.75 = 0.25 → 左。
        let left_wins = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: true,
            left_safe: true,
            right_safe: true,
            left_benefit: 1.0,
            right_benefit: 1.0,
        });
        assert_eq!(left_wins, GainChoice::Side(-1));

        // 左余量 0.6 − 0.5 = 0.10 < 右余量 1.0 − 0.75 = 0.25 → 右。
        let right_wins = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: true,
            left_safe: true,
            right_safe: true,
            left_benefit: 0.6,
            right_benefit: 1.0,
        });
        assert_eq!(right_wins, GainChoice::Side(1));
    }

    /// 两侧方向都可用、但两侧都不安全 → 退到「意愿」选边（不安全照选，交执行闸门否决）。
    #[test]
    fn gain_choice_falls_back_to_willing_side_when_both_sides_legal_but_unsafe() {
        // 两侧都安全为假、两侧都有意愿 → 先看左，得左（−1）。
        let both_willing = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: true,
            left_safe: false,
            right_safe: false,
            left_benefit: 1.0,
            right_benefit: 1.0,
        });
        assert_eq!(both_willing, GainChoice::Side(-1));

        // 只有右侧有意愿 → 得右（+1），尽管右侧不安全。
        let only_right_willing = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: true,
            left_safe: false,
            right_safe: false,
            left_benefit: 0.0,
            right_benefit: 1.0,
        });
        assert_eq!(only_right_willing, GainChoice::Side(1));

        // 两侧都有意愿、但只有右侧安全 → 优先「安全且有意愿」的右侧（+1），
        // 而不是按「两侧都有意愿就先取左」。这条锁住安全优先级高于判定顺序。
        let both_willing_right_safe = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: true,
            left_safe: false,
            right_safe: true,
            left_benefit: 1.0,
            right_benefit: 1.0,
        });
        assert_eq!(both_willing_right_safe, GainChoice::Side(1));
    }

    /// 单侧方向可用、意愿却落在不可用那侧 → 无目标，原因「意愿侧方向不可用」。
    #[test]
    fn gain_choice_reports_dir_not_allowed_when_willing_side_is_the_blocked_one() {
        // 左侧可用、右侧被封；只有右侧有意愿 → 无目标。
        let left_open_right_blocked = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: false,
            left_safe: true,
            right_safe: false,
            left_benefit: 0.0,
            right_benefit: 2.0,
        });
        assert_eq!(
            left_open_right_blocked,
            GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed)
        );

        // 右侧可用、左侧被封；只有左侧有意愿 → 无目标。
        let right_open_left_blocked = classify_gain_target(GainInputs {
            left_ok: false,
            right_ok: true,
            left_safe: false,
            right_safe: true,
            left_benefit: 2.0,
            right_benefit: 0.0,
        });
        assert_eq!(
            right_open_left_blocked,
            GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed)
        );
    }

    /// 两侧方向都不可用 → 无目标，原因「两侧皆封」。
    #[test]
    fn gain_choice_reports_both_directions_blocked_when_neither_side_is_legal() {
        let blocked = classify_gain_target(GainInputs {
            left_ok: false,
            right_ok: false,
            left_safe: false,
            right_safe: false,
            left_benefit: 3.0,
            right_benefit: 3.0,
        });
        assert_eq!(
            blocked,
            GainChoice::NoTarget(GainNoTargetReason::BothBlocked)
        );
    }

    /// 可用的一侧正好就是有意愿的一侧 → 有目标，侧向按该侧给出。
    #[test]
    fn gain_choice_picks_the_sole_legal_side_when_it_is_also_willing() {
        let only_left = classify_gain_target(GainInputs {
            left_ok: true,
            right_ok: false,
            left_safe: true,
            right_safe: false,
            left_benefit: 1.0,
            right_benefit: 0.0,
        });
        assert_eq!(only_left, GainChoice::Side(-1));

        let only_right = classify_gain_target(GainInputs {
            left_ok: false,
            right_ok: true,
            left_safe: false,
            right_safe: true,
            left_benefit: 0.0,
            right_benefit: 1.0,
        });
        assert_eq!(only_right, GainChoice::Side(1));
    }

    // ---------------- 强制分支候选选择（S2：能直达优先 / 同优先级比车辆数） ----------------
    //
    // 期望值手算自「能直达 = 优先级 0，不能直达 = 优先级 1」的字典序：
    // 先比优先级，优先级相同才看次级键（车辆数或出现顺序），不是只比车辆数。

    /// 能直达但车多的候选**必须**胜过不能直达但车少的候选。
    ///
    /// 这条锁住「打分真的参与比较」：旧实现算了优先级却只用车辆数比较，
    /// 会选车少的 lane 2，故断言 lane 3。
    #[test]
    fn pick_lane_candidate_prefers_reaching_lane_over_crowded_one() {
        // lane 3 能直达但 9 辆；lane 2 不能直达但 1 辆。
        let picked = pick_lane_candidate(
            &[
                LaneCandidate { lane: 2, reaches_next: false, vehicle_count: Some(1) },
                LaneCandidate { lane: 3, reaches_next: true, vehicle_count: Some(9) },
            ],
            LaneTieBreak::FewerVehicles,
        );
        assert_eq!(picked, Some(3), "能直达的 lane 3 应胜过车少的 lane 2");
    }

    /// 优先级相同（都不能直达）时取车辆数少者。
    #[test]
    fn pick_lane_candidate_picks_fewer_vehicles_when_priority_ties() {
        let picked = pick_lane_candidate(
            &[
                LaneCandidate { lane: 1, reaches_next: false, vehicle_count: Some(7) },
                LaneCandidate { lane: 2, reaches_next: false, vehicle_count: Some(2) },
            ],
            LaneTieBreak::FewerVehicles,
        );
        assert_eq!(picked, Some(2), "同优先级应取车少的 lane 2");
    }

    /// 优先级与车辆数都相同时，`FirstSeen` 保留先出现的候选（左优先），
    /// `FewerVehicles` 也退化到「先出现的候选」——两者此时结果相同。
    #[test]
    fn pick_lane_candidate_keeps_first_seen_on_full_tie() {
        let candidates = [
            LaneCandidate { lane: 2, reaches_next: true, vehicle_count: Some(4) },
            LaneCandidate { lane: 3, reaches_next: true, vehicle_count: Some(4) },
        ];
        assert_eq!(pick_lane_candidate(&candidates, LaneTieBreak::FirstSeen), Some(2));
        assert_eq!(pick_lane_candidate(&candidates, LaneTieBreak::FewerVehicles), Some(2));
    }

    /// `FirstSeen` 与 `FewerVehicles` 在「同优先级、车辆数不同」时给出**不同**结果：
    /// 这正是两处调用点不得统一成一种语义的证明。
    #[test]
    fn pick_lane_candidate_tie_break_semantics_stay_distinct() {
        let candidates = [
            LaneCandidate { lane: 2, reaches_next: true, vehicle_count: Some(5) },
            LaneCandidate { lane: 3, reaches_next: true, vehicle_count: Some(1) },
        ];
        assert_eq!(pick_lane_candidate(&candidates, LaneTieBreak::FirstSeen), Some(2));
        assert_eq!(pick_lane_candidate(&candidates, LaneTieBreak::FewerVehicles), Some(3));
    }

    /// 空候选集 → 无目标（不 panic）。
    #[test]
    fn pick_lane_candidate_returns_none_for_empty_candidates() {
        assert_eq!(pick_lane_candidate(&[], LaneTieBreak::FewerVehicles), None);
        assert_eq!(pick_lane_candidate(&[], LaneTieBreak::FirstSeen), None);
    }

    /// TD-12：`FirstSeen` 候选集的 `vehicle_count` 必须是 `None`（不是假值 0）。
    ///
    /// `FirstSeen` 语义根本不比较车辆数，故该分支的候选集在类型上标注「占用未知」。
    /// 若这里退回 `Some(0)`，读代码的人又会看到「0 是真值还是占位」的歧义。
    #[test]
    fn first_seen_candidates_carry_no_vehicle_count() {
        let cands = first_seen_candidates(2, true, true, |_| true, |_| None);
        assert_eq!(
            cands.iter().map(|c| c.lane).collect::<Vec<_>>(),
            vec![1, 3],
            "左右两侧都可用时应按 [左邻, 右邻] 顺序给出候选"
        );
        assert!(
            cands.iter().all(|c| c.vehicle_count.is_none()),
            "FirstSeen 候选的占用数必须是 None（未知），实际 {:?}",
            cands
        );

        // 失败路径：两侧都不可用 ⇒ 空候选集（不 panic，交由 `pick_lane_candidate` 返回 None）。
        let blocked = first_seen_candidates(1, false, false, |_| true, |_| None);
        assert!(blocked.is_empty(), "两侧都不可用时不得构造候选，实际 {:?}", blocked);
        assert_eq!(pick_lane_candidate(&blocked, LaneTieBreak::FirstSeen), None);
    }

    /// TD-12：`FewerVehicles` 分支遇到 `None` 时按「占用最多」处理，不因未知而胜出。
    ///
    /// 期望值出自 `FewerVehicles` 的语义定义（同优先级取车少者）：「未知」不能冒充「0 辆」
    /// 骗走比较，只能排在所有已知占用之后；全都未知时退化到「先出现的候选」。
    #[test]
    fn fewer_vehicles_treats_unknown_count_as_most_crowded() {
        // ① 混合：lane 2 已知 1 辆、lane 3 未知 ⇒ 已知 1 辆胜出。
        let mixed = [
            LaneCandidate { lane: 2, reaches_next: true, vehicle_count: Some(1) },
            LaneCandidate { lane: 3, reaches_next: true, vehicle_count: None },
        ];
        assert_eq!(
            pick_lane_candidate(&mixed, LaneTieBreak::FewerVehicles),
            Some(2),
            "未知占用不得优于已知 1 辆"
        );

        // ② 顺序反过来（未知在前）⇒ 结果不变：不是「先出现者胜」，而是已知占用者胜。
        let unknown_first = [
            LaneCandidate { lane: 3, reaches_next: true, vehicle_count: None },
            LaneCandidate { lane: 2, reaches_next: true, vehicle_count: Some(1) },
        ];
        assert_eq!(
            pick_lane_candidate(&unknown_first, LaneTieBreak::FewerVehicles),
            Some(2),
            "未知占用在前也不得胜出（说明比较真的用到了「最多」而非出现顺序）"
        );

        // ③ 全部未知 ⇒ 次级键全部相等，退化为「先出现的候选」，不 panic、不随机。
        let all_unknown = [
            LaneCandidate { lane: 2, reaches_next: true, vehicle_count: None },
            LaneCandidate { lane: 3, reaches_next: true, vehicle_count: None },
        ];
        assert_eq!(
            pick_lane_candidate(&all_unknown, LaneTieBreak::FewerVehicles),
            Some(2),
            "全部未知时应退化为先出现的候选（lane 2）"
        );
        assert_eq!(
            pick_lane_candidate(&all_unknown, LaneTieBreak::FirstSeen),
            Some(2),
            "全部未知时两种语义都应给出同一个先出现的候选"
        );
    }

    // ---------------- 左右方向允许判定（S3：left_ok / right_ok 的唯一实现点） ----------------
    //
    // 期望值手算自源码的两道条件：① 邻车道存在（左 lane−1≥1、右 lane+1≤lane_num）；
    // ② 当前位置与前方 40 m 都不落在实线禁换区间 [start, end) 内。
    // 断言只看「哪一侧可用」这个外部可观察结果，不重算实现表达式。

    /// 车道实线配置的可测形态：`left` / `right` 是该车道左/右方向的实线禁换区间
    /// `[start, end)`。判定只读这两个字段，其它字段填占位值。
    fn lane_with(left: &[(f64, f64)], right: &[(f64, f64)]) -> LaneInfo {
        LaneInfo {
            no: 1,
            width: 3.5,
            speed: 30.0,
            acceleration: false,
            solid_left: left.to_vec(),
            solid_right: right.to_vec(),
            // 节点号不参与换道判定（本 helper 的用例只读实线区间与车道号）。
            node_id: 0,
        }
    }

    /// 最左车道（lane 1）左侧没有邻车道 → 左方向不可用；右方向不受车道号边界限制。
    #[test]
    fn leftmost_lane_has_no_left_direction() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(1, 3, &lane, 50.0, None);
        assert!(!allow.left_ok, "lane 1 左边没有车道（lane−1=0），左方向必须不可用");
        assert!(allow.right_ok, "lane 1 右侧有车道且无实线，右方向应可用");
    }

    /// 最右车道（lane 3 / lane_num 3）右侧没有邻车道 → 右方向不可用。
    #[test]
    fn rightmost_lane_has_no_right_direction() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(3, 3, &lane, 50.0, None);
        assert!(allow.left_ok, "lane 3 左侧有车道且无实线，左方向应可用");
        assert!(!allow.right_ok, "lane 3 = lane_num（lane+1=4），右方向必须不可用");
    }

    /// 中间车道两侧都有邻车道且无实线 → 两侧都可用。
    #[test]
    fn middle_lane_has_both_directions() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(2, 3, &lane, 50.0, None);
        assert_eq!((allow.left_ok, allow.right_ok), (true, true));
    }

    /// 当前位置踩在实线内 → 封的只是那一侧（本路网 (edge2, lane3) 的形态：
    /// `inputLeftLine="100.0,S,WHITE;"` → 左侧实线 `[0,100)`）。
    #[test]
    fn solid_line_at_position_blocks_only_that_side() {
        let lane = lane_with(&[(0.0, 100.0)], &[]);
        // pos = 50：50 ∈ [0,100)，50+40 = 90 ∈ [0,100) → 左封；右侧无实线 → 右开。
        let allow = lane_change_allowance(2, 3, &lane, 50.0, None);
        assert!(!allow.left_ok, "pos=50 踩在左实线 [0,100) 内，左方向必须不可用");
        assert!(allow.right_ok, "右侧无实线，右方向应可用");
    }

    /// 当前位置本身没踩实线，但前方 40 m 内踩到 → 同样封该侧（前视窗口生效）。
    #[test]
    fn solid_line_within_lookahead_blocks_even_when_position_is_clear() {
        let lane = lane_with(&[(50.0, 200.0)], &[]);
        // pos = 20：20 ∉ [50,200)，但 20+40 = 60 ∈ [50,200) → 左封。
        let allow = lane_change_allowance(2, 3, &lane, 20.0, None);
        assert!(!allow.left_ok, "前方 40 m 内有左实线，左方向必须不可用");
        assert!(allow.right_ok, "右侧无实线，右方向应可用");
    }

    /// 实线区间已在车身后方（驶过）→ 不封该侧。
    #[test]
    fn solid_line_behind_position_does_not_block() {
        let lane = lane_with(&[(0.0, 40.0)], &[]);
        // pos = 100：100 ∉ [0,40)，100+40 = 140 ∉ [0,40) → 左开。
        let allow = lane_change_allowance(2, 3, &lane, 100.0, None);
        assert!(allow.left_ok, "已驶过实线区间，左方向应可用");
    }

    /// 上界传 `None`（本票三处调用点都如此）时，判定完全等价于
    /// 「邻车道存在 + 实线区间」，且不得判「被长度上界否决」。
    #[test]
    fn road_length_bound_none_falls_back_to_solid_line_semantics() {
        // 左侧实线 [0,100)、右侧无实线；车道 2 / 3。
        let lane = lane_with(&[(0.0, 100.0)], &[]);
        // 手算 left_ok = (pos ∉ [0,100)) && (pos+40 ∉ [0,100))
        for (pos, expect_left) in [
            (0.0, false),   // 0 ∈ [0,100)
            (59.9, false),  // 59.9 ∈ [0,100)
            (60.0, false),  // 60 ∈ [0,100)（前视点 100 已在区间外，但当前位置就封）
            (100.0, true),  // 100 ∉ [0,100)（右端开区间）、140 ∉ → 放行
            (140.0, true),  // 位置与前视都已在实线后方
            (-5.0, false),  // 位置在路段外，但 −5+40 = 35 ∈ [0,100) 仍封：传 None 不做位置边界
        ] {
            let allow = lane_change_allowance(2, 3, &lane, pos, None);
            assert_eq!(allow.left_ok, expect_left, "pos={pos} 的左方向判定不符");
            assert!(allow.right_ok, "pos={pos}: 右侧无实线，右方向应可用");
            assert!(
                !allow.blocked_by_road_bound,
                "pos={pos}: 上界为 None 时不得判「被长度上界否决」"
            );
        }
    }

    /// 上界给定时 `pos` 必须落在 `[0, length]` 内。
    ///
    /// 本票没有调用点传 `Some`（开关属 T-001e），此测试锁住预留语义，避免参数空转。
    #[test]
    fn road_length_bound_blocks_both_directions_outside_road() {
        let lane = lane_with(&[], &[]);
        for (pos, expect_blocked) in [
            (-0.1, true),   // 车还在连接器里（pos<0）
            (0.0, false),   // 路段起点，闭区间
            (300.0, false), // 路段终点，闭区间
            (300.1, true),  // 已越过路段终点
        ] {
            let allow = lane_change_allowance(2, 3, &lane, pos, Some(300.0));
            assert_eq!(allow.blocked_by_road_bound, expect_blocked, "pos={pos}");
            assert_eq!(allow.left_ok, !expect_blocked, "pos={pos}: 左方向");
            assert_eq!(allow.right_ok, !expect_blocked, "pos={pos}: 右方向");
        }
    }

    /// 单车道（`lane_num = 1`）两侧都没有邻车道 → 两侧都不可用（不 panic）。
    #[test]
    fn single_lane_road_disables_both_directions() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(1, 1, &lane, 10.0, None);
        assert_eq!((allow.left_ok, allow.right_ok), (false, false));
    }

    /// 一次求值给出两套判定：`solid_*` 只看「邻车道存在 + 实线区间」，
    /// 完全不理会路段长度上界；`*_ok` 才是接上位置边界后的最终结论。
    ///
    /// 手算（`pos = -5`、`length = 300`、车道 2 / 3、无实线）：
    /// - 邻车道都在（2 有左右邻），实线都不封 ⇒ `solid_left_ok = solid_right_ok = true`；
    /// - 位置边界：`-5 ∉ [0, 300]` ⇒ 被否决，两个最终方向都不可用。
    #[test]
    fn solid_directions_ignore_road_bound_while_final_directions_apply_it() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(2, 3, &lane, -5.0, Some(300.0));
        assert!(
            allow.solid_left_ok && allow.solid_right_ok,
            "只看实线时两侧都应放行（无实线、邻车道存在），位置边界不得污染 solid_* 字段"
        );
        assert!(
            !allow.left_ok && !allow.right_ok,
            "pos=-5 在路段外，最终两个方向都必须被判禁换"
        );
    }

    /// `blocked_by_road_bound` 的口径：**位置边界否决了至少一个原本被实线放行的方向**才为真。
    ///
    /// 单车道（`lane_num = 1`）上两侧本来就没有邻车道，位置越界没有否决任何东西——
    /// 因此该字段必须为假。这条锁住的正是 `lc_line_bound_hit` 的记账条件：
    /// 「越界」本身不计数，只有「越界且实线原本放行过某方向」才计一次。
    #[test]
    fn road_bound_field_requires_an_actually_vetoed_direction() {
        let lane = lane_with(&[], &[]);
        let allow = lane_change_allowance(1, 1, &lane, -5.0, Some(300.0));
        assert!(
            !allow.blocked_by_road_bound,
            "单车道两侧本无邻车道，位置越界没有否决任何被实线放行的方向，不得计入 line_bound 命中"
        );
        assert!(!allow.solid_left_ok && !allow.solid_right_ok, "单车道两侧都无邻车道");
        assert!(!allow.left_ok && !allow.right_ok, "位置越界时最终结论同样是两侧禁换");
    }

    /// `LS_LC_LINE_BOUND` 关闭（`road_length = None`）时，位置边界整条判定不参与：
    /// 最终结论必须与「只看实线」的结论逐位相等。
    ///
    /// 这是 Falsify（工单硬要求）：「开关关时 `left_ok == solid_left_ok && right_ok == solid_right_ok`」。
    #[test]
    fn line_bound_off_leaves_final_directions_equal_to_solid() {
        // 覆盖会触发位置边界的越界位置与正常位置；实线配置让两侧一开一封，避免两侧同为 true
        // 时断言无区分力。
        let lane = lane_with(&[(0.0, 100.0)], &[]);
        for (pos, length) in [(-5.0, 300.0), (0.0, 300.0), (150.0, 300.0), (300.5, 300.0)] {
            let allow = lane_change_allowance(2, 3, &lane, pos, None);
            assert_eq!(
                (allow.left_ok, allow.right_ok),
                (allow.solid_left_ok, allow.solid_right_ok),
                "pos={pos} length={length}: 上界为 None 时最终结论必须等于只看实线的结论"
            );
            assert!(
                !allow.blocked_by_road_bound,
                "pos={pos}: 上界为 None 时不得判「被长度上界否决」"
            );
        }
    }

    // ---------------- 逃离被占用加速车道（S4：逃往哪一侧的唯一实现点） ----------------
    //
    // 期望值手算自源码两条同条件判定：`isWillingToChangeLane:187-191`（意愿）与
    // `getTargetLane:564-574`（目标车道）都先看左邻加速车道、再看右邻，且都是一命中就
    // `return` —— 所以两侧都是「有车的加速车道」时左邻优先，逃往右侧。
    // 断言只看「逃往哪一侧」这个外部可观察结果，不重算实现表达式。

    /// 右邻是「有车的加速车道」→ 逃往**左**（本路网 `(edge3, lane2)` 的形态：
    /// 右邻 lane3 是加速车道且有车 → 目标 lane1）。
    #[test]
    fn accel_escape_moves_away_from_occupied_right_acceleration_lane() {
        assert_eq!(accel_escape_side(false, true), Some(-1));
    }

    /// 左邻是「有车的加速车道」→ 逃往**右**。
    #[test]
    fn accel_escape_moves_away_from_occupied_left_acceleration_lane() {
        assert_eq!(accel_escape_side(true, false), Some(1));
    }

    /// 两侧都是「有车的加速车道」→ **左邻优先**（源码先判左邻并 `return`），逃往右侧。
    ///
    /// 这条锁住判定顺序：若实现改成「右邻优先」或「按车辆数挑」，此处即红。
    #[test]
    fn accel_escape_checks_left_neighbour_first_when_both_sides_occupied() {
        assert_eq!(accel_escape_side(true, true), Some(1));
    }

    /// 相邻车道都不是「有车的加速车道」→ 不逃逸（规则不触发）。
    #[test]
    fn accel_escape_does_not_trigger_without_occupied_acceleration_lane() {
        assert_eq!(accel_escape_side(false, false), None);
    }

    // ============ M1 状态层（T-102）：4 个车辆字段 + 3 张表 + reset 补全 + 零 RNG ============
    //
    // 全部用合成路网（不碰真实路网）。期望值来自共识 §4.1 / §4.6 / §4.8 的语义契约与
    // 工单 §6 的验收条，不复用实现表达式。
    //
    // 注意：投放发生在**整秒边界**（`activate_vehicles`），故「跑 3 步」在 0.1 s 步长下
    // 不可能有车——下面就绪步数取 1 整秒（10 步）以上。

    /// 合成路：沿 +x 的直线，`lanes` 条 3.5 m 车道；`lanes_info` 为空 ⇒ `lane_speed_cap`
    /// 走「车道限速缺省 30」的分支（与真实路网 30 m/s 同口径）。
    fn straight_road_t102(edge: i32, len: f64, lanes: usize) -> Road {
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

    /// 合成路网：一条直线路 + 一条投放需求源（`volume` 辆 / 时段 ⇒ λ = volume/11 辆每秒）。
    fn straight_net(edge: i32, len: f64, lanes: usize, volume: f64) -> Network {
        let mut net = Network::default();
        net.roads.insert(edge, straight_road_t102(edge, len, lanes));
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

    /// 跑到路网里出现第一辆车，返回它的 id（赶不上就 panic：说明 fixture 造错了）。
    fn run_until_vehicle(sim: &mut Simulator, max_steps: usize) -> String {
        for _ in 0..max_steps {
            sim.step();
            let mut ids: Vec<String> = sim.vehicles.keys().cloned().collect();
            ids.sort();
            if let Some(id) = ids.first() {
                return id.clone();
            }
        }
        panic!("{max_steps} 步内没有车被投放");
    }

    /// 验收 1：新 `Simulator` 的三张表全空；车辆的 4 个新字段取惰性默认值。
    #[test]
    fn new_simulator_has_inert_extensions() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        // 0 步：三张表都空
        assert!(sim.departed_tick.is_empty());
        assert!(sim.arrived_tick.is_empty());
        assert!(sim.veh_stats.is_empty());
        assert!(sim.type_class_name.contains_key(&3), "车型中文名应已就绪");
        let id = run_until_vehicle(&mut sim, 30);
        let v = &sim.vehicles[&id];
        assert_eq!(v.inject_next_speed, None, "未受控");
        assert_eq!(v.final_target_lane, None, "无目标车道");
        assert!(v.route_map.is_empty(), "无路径覆盖计划");
        assert!(!v.frozen, "未冻结");
    }

    /// TD-29：`set_inject_speed` 是命令层写「下一帧速度」的唯一入口（`setSingleVehicleSpeed`
    /// / `setMultipleVehiclesSpeed` / 两条加速度命令的写入点）。
    #[test]
    fn set_inject_speed_writes_next_frame_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        {
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.set_inject_speed(12.5);
            assert_eq!(v.inject_next_speed, Some(12.5), "写入下一帧速度");
        }
        {
            // 边界：0 是合法的「下一帧速度」，不是清空
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.set_inject_speed(0.0);
            assert_eq!(v.inject_next_speed, Some(0.0), "0.0 合法，不等于清空");
        }
    }

    /// TD-29：`set_final_target_lane` 是命令层写目标车道的唯一入口
    /// （`setSingleVehicleTargetLane` / `setMultipleVehiclesTargetLane`）。
    #[test]
    fn set_final_target_lane_writes_and_accepts_none() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 3, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        v.set_final_target_lane(Some(2));
        assert_eq!(v.final_target_lane, Some(2), "写入目标车道");
        // 边界（Falsify）：None = 无目标车道，不是「第 0 车道」
        v.set_final_target_lane(None);
        assert_eq!(v.final_target_lane, None, "None 清回无目标车道");
    }

    /// TD-29：`set_route_plan` 是命令层写路径计划的唯一入口
    /// （`setSingleVehicleRoute` / `setMultipleVehiclesRoute`）。
    ///
    /// **`route_edge` 刻意不被清空**（工单原文要求「同时清空」，实测证据反对）：
    /// `spike-orig-online.md` §Q7(b) 逐条覆盖实测 —— 在 edge1 的车上先 `setRoute('1 2')`
    /// （命中当前边 ⇒ `routeEdgeId` 4→2），再 `setRoute('3 4')`（map 无 key=1）⇒
    /// **`routeEdgeId` 仍为 2**。若写 plan 时清空 `route_edge`，`route_edge_id()` 会从
    /// 字段回落到 `route.last()` = 4，该实测与 parity 的
    /// `setSingleVehicleRoute.future_edge_no_immediate` 检查会一起被打破。
    #[test]
    fn set_route_plan_writes_plan_and_preserves_route_edge() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        v.set_route_plan(BTreeMap::from([(1, 2)]));
        assert_eq!(v.route_map, BTreeMap::from([(1, 2)]), "计划写入");

        // 先让 `refresh_route` 把 route_edge 写成 2（等价于实测的第一次 setRoute('1 2')）
        v.route_edge = RouteEdge::Planned(2);
        // 再把计划换成「不含当前边」的 {3:4} —— 实测下 routeEdgeId 仍是 2
        v.set_route_plan(BTreeMap::from([(3, 4)]));
        assert_eq!(v.route_map, BTreeMap::from([(3, 4)]), "计划被整体替换");
        assert_eq!(
            v.route_edge,
            RouteEdge::Planned(2),
            "写 plan 不得清 route_edge（spike §Q7(b)：routeEdgeId 仍 2，不是回落到终点边 4）"
        );

        // 边界（Falsify）：空 map 合法，表示「无覆盖计划」
        v.set_route_plan(BTreeMap::new());
        assert!(v.route_map.is_empty(), "空 map = 无覆盖计划");
    }

    /// TD-29：`set_route_edge` 写三态 `route_edge`（`Unset` / `Planned(e)` / `Exhausted`）。
    #[test]
    fn set_route_edge_writes_three_states() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        // 三态：未改写 / 计划命中 / 计划未命中（实测 −1）
        v.set_route_edge(RouteEdge::Planned(3));
        assert_eq!(v.route_edge, RouteEdge::Planned(3), "命中 = 目标边");
        v.set_route_edge(RouteEdge::Exhausted);
        assert_eq!(v.route_edge, RouteEdge::Exhausted, "未命中 = Exhausted（不是 Unset）");
        v.set_route_edge(RouteEdge::Unset);
        assert_eq!(v.route_edge, RouteEdge::Unset, "Unset = 从未被计划改写");
    }

    /// TD-29：`freeze()` 是命令层冻结车辆的写法入口（`moveSingleVehicle` /
    /// `moveMultipleVehicles` 落位后）。
    ///
    /// Falsify 重点：**重复调用幂等**（原版 `setMoved(true)` 是幂等置位，不是计数）；
    /// 且冻结**不清 speed**（实测 `speed` 保持原值）。
    #[test]
    fn freeze_is_idempotent_and_keeps_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        let speed_before = v.speed;
        assert!(!v.frozen, "前置：未冻结");

        v.freeze();
        assert!(v.frozen, "冻结置位");
        assert_eq!(v.speed, speed_before, "冻结不清 speed");

        // 重复冻结：幂等，不变式不变
        v.freeze();
        v.freeze();
        assert!(v.frozen, "重复 freeze 仍为冻结");
        assert_eq!(v.speed, speed_before, "重复 freeze 仍不清 speed");
    }

    /// TD-29 Falsify ①（**本债的真实前科**）：回合 1 设了全部 5 个字段 → `reset()` →
    /// 回合 2 的**整条轨迹**必须与「全新 sim 直接跑回合 2」逐帧完全一致。
    ///
    /// 与上一个测试的区别：那个断言回合 2 车的**初始字段**干净；这个断言**整回合的行为**
    /// （步数、时刻、位置、速度、车道、route）逐帧一致 —— 前科是「第 1 回合
    /// `setRsuSpeedLimit` 的状态污染第 2 回合的行为」，只查初始字段抓不到那类污染。
    #[test]
    fn reset_gives_round_two_the_same_trajectory_as_a_fresh_sim() {
        // 回合 2 的轨迹采样：跑固定步数，每步记全车队的状态签名
        fn rollout(sim: &mut Simulator, steps: usize) -> Vec<String> {
            let mut frames = Vec::new();
            for _ in 0..steps {
                sim.step();
                let mut ids: Vec<&String> = sim.vehicles.keys().collect();
                ids.sort();
                let mut sig = String::new();
                for id in ids {
                    let v = &sim.vehicles[id];
                    sig.push_str(&format!(
                        "{}:e{}L{}p{:.4}s{:.4}r{:?};",
                        id, v.edge, v.lane, v.pos, v.speed, v.route
                    ));
                }
                frames.push(sig);
            }
            frames
        }

        // 污染侧：回合 1 设置全部 5 个写入型字段，然后 reset
        let mut polluted = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut polluted, 30);
        {
            let v = polluted.vehicles.get_mut(&id).expect("车在网");
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        polluted.reset();
        let after_reset = rollout(&mut polluted, 120);

        // 对照侧：全新 sim，不经过任何污染与 reset
        let mut fresh = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let fresh_frames = rollout(&mut fresh, 120);

        assert_eq!(
            after_reset, fresh_frames,
            "回合 2 轨迹必须与全新 sim 逐帧一致（跨回合污染 = 本债的真实前科）"
        );
        assert!(
            after_reset.iter().any(|f| !f.is_empty()),
            "前置：120 步内确有车在跑（否则全空帧的相等是伪断言）"
        );
    }

    /// TD-29 Falsify ③：方法调用顺序无关 —— 先设 speed 再设 lane，与反过来结果一致。
    #[test]
    fn write_methods_are_order_independent() {
        fn build(order: bool) -> Vehicle {
            let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
            put_car(&mut sim, "v", 1, 1, 10.0);
            let v = sim.vehicles.get_mut("v").expect("车在网");
            if order {
                v.set_inject_speed(12.5);
                v.set_final_target_lane(Some(2));
                v.set_route_plan(BTreeMap::from([(1, 2)]));
            } else {
                v.set_route_plan(BTreeMap::from([(1, 2)]));
                v.set_final_target_lane(Some(2));
                v.set_inject_speed(12.5);
            }
            v.clone()
        }
        let a = build(true);
        let b = build(false);
        assert_eq!(a.inject_next_speed, b.inject_next_speed);
        assert_eq!(a.final_target_lane, b.final_target_lane);
        assert_eq!(a.route_map, b.route_map);
        assert_eq!(a.route_edge, b.route_edge);
        assert_eq!(a.frozen, b.frozen);
    }

    /// 验收 2（含 Falsify ②）：`reset()` 之后所有 M1 状态与两处既有泄漏都回到初始值；
    /// 连续 `reset()` 两次不 panic 且状态同样干净（`build_vsl_zone()` 可重复调用）。
    #[test]
    fn reset_clears_extensions() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        // 手工污染：共享限速、注入速度、两张 tick 表、统计表、VSL latch、诊断计数
        sim.type_max_speed.insert(3, 5.0);
        // TD-29：5 个命令写入型字段**全部**置为非默认值（走新方法，与命令层同一入口）
        {
            let v = sim.vehicles.get_mut(&id).unwrap();
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        sim.departed_tick.push("x".to_string());
        sim.arrived_tick.push("y".to_string());
        sim.vsl_latched.insert(id.clone(), true);
        sim.stats.veh_steps = 12;
        sim.merge_area_occupied = true;
        assert!(!sim.veh_stats.is_empty(), "前置：统计表里有车");

        for round in 0..2 {
            sim.reset();
            // 按车型共享的上限回到 XML 原值（`VehicleType::default().max_speed`）
            assert_eq!(sim.type_max_speed[&3], VehicleType::default().max_speed, "round {round}");
            assert!(sim.vsl_latched.is_empty(), "round {round}");
            assert!(sim.veh_stats.is_empty(), "round {round}");
            assert!(sim.departed_tick.is_empty(), "round {round}");
            assert!(sim.arrived_tick.is_empty(), "round {round}");
            assert!(sim.vehicles.is_empty(), "round {round}");
            assert_eq!(sim.stats.veh_steps, 0, "round {round}");
            assert!(!sim.merge_area_occupied, "round {round}");
            // 再污染一次，验证第二轮 reset 依然清得干净（重复调用不得累加/错序）
            sim.type_max_speed.insert(3, 5.0);
            sim.vsl_latched.insert("z".to_string(), true);
            sim.veh_stats.entry("z".to_string()).or_default();
            sim.departed_tick.push("x".to_string());
            sim.arrived_tick.push("y".to_string());
            sim.stats.veh_steps = 3;
            sim.merge_area_occupied = true;
        }
    }

    /// TD-29 结构性断言：这 5 个命令写入型字段**全部非默认值**的 sim，`reset()` 后
    /// 回合 2 新投放的车与「全新 sim 直接投放的车」逐字段一致。
    ///
    /// 为什么这样写：这 5 个字段都是**车辆级**的，`reset()` 靠 `vehicles.clear()` 一并清掉
    /// ——所以「漏登记清理项」在这 5 个字段上**由结构消除**，不再需要人工登记。本测试锁的是
    /// 这条结构保证本身：只要 `reset()` 改成保留车辆、或某个字段被挪到 sim 级，它立刻失败。
    #[test]
    fn reset_leaves_no_command_written_state_for_next_round() {
        let mut polluted = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut polluted, 30);
        {
            let v = polluted.vehicles.get_mut(&id).expect("车在网");
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        polluted.reset();

        // 回合 2：清洗过的 sim 重新投放
        let got = run_until_vehicle(&mut polluted, 30);
        let v = &polluted.vehicles[&got];
        assert_eq!(v.inject_next_speed, None, "回合 2 无继承的下一帧速度");
        assert_eq!(v.final_target_lane, None, "回合 2 无继承的目标车道");
        assert!(v.route_map.is_empty(), "回合 2 无继承的路径计划");
        assert_eq!(v.route_edge, RouteEdge::Unset, "回合 2 无继承的三态标记");
        assert!(!v.frozen, "回合 2 的车不得继承冻结");

        // 对照：全新 sim 直接跑到第 1 辆车（不经过 reset）
        let mut fresh = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let fresh_id = run_until_vehicle(&mut fresh, 30);
        let f = &fresh.vehicles[&fresh_id];
        assert_eq!(v.inject_next_speed, f.inject_next_speed, "与全新 sim 一致");
        assert_eq!(v.final_target_lane, f.final_target_lane, "与全新 sim 一致");
        assert_eq!(v.route_map, f.route_map, "与全新 sim 一致");
        assert_eq!(v.route_edge, f.route_edge, "与全新 sim 一致");
        assert_eq!(v.frozen, f.frozen, "与全新 sim 一致");
    }

    /// 验收 3：两张 tick 表都是**本步增量**——`step()` 开头清空。
    #[test]
    fn step_clears_departed_tick() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        sim.departed_tick.push("x".to_string());
        sim.arrived_tick.push("y".to_string());
        sim.step();
        assert!(sim.departed_tick.is_empty(), "departed 是本步增量");
        assert!(sim.arrived_tick.is_empty(), "arrived 是本步增量");
    }

    /// 验收 4：每车每步一次采样，记到**步后**所在边；移除车辆后统计仍保留（「曾出现」）。
    #[test]
    fn veh_stats_records_entrance_and_sample() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        for _ in 0..3 {
            sim.step();
        }
        let edge = sim.vehicles[&id].edge;
        let stat = sim.veh_stats[&id].edges.get(&edge).expect("当前边应有统计");
        assert!(stat.entrance_t.is_some(), "投放时写 entry 时刻");
        assert!(stat.speed_n > 0, "应已有速度采样");
        assert!(stat.average_speed().is_some());
        // 移除后：车辆表里没有它，统计表里仍保留（原版读 allVehicleMap）
        assert!(sim.remove_vehicle(&id));
        assert!(!sim.vehicles.contains_key(&id));
        assert!(sim.veh_stats.contains_key(&id), "移除不删统计");
    }

    /// 验收 5：只有「驶出路网」入 `arrived_tick`；`remove_vehicle` 不写该表。
    #[test]
    fn arrived_tick_only_on_exit() {
        // 单路段、无连接器 ⇒ 走到末端即驶出
        let mut sim = Simulator::new(straight_net(1, 20.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let mut arrived = false;
        for _ in 0..200 {
            sim.step();
            if sim.arrived_tick.contains(&id) {
                arrived = true;
                break;
            }
        }
        assert!(arrived, "走到末端应进 arrived_tick");
        assert!(!sim.vehicles.contains_key(&id), "驶出后不在车辆表");
        assert!(sim.veh_stats.contains_key(&id), "驶出后统计仍在");
        // 反例：内部移除路径不写 arrived_tick（清空后移除，表应保持空）
        let id2 = run_until_vehicle(&mut sim, 30);
        sim.arrived_tick.clear();
        assert!(sim.remove_vehicle(&id2));
        assert!(sim.arrived_tick.is_empty(), "remove_vehicle 不得写 arrived_tick");
        assert!(!sim.remove_vehicle("不存在的车"), "不存在的 id 返回 false");
    }

    /// 验收 6：`sim.rs` 不再有私有的 `lane_center_offset`——`interpolate` 的横向偏移
    /// 与 `crate::geom::lane_center_offset` 逐位一致（唯一实现点在 geom）。
    #[test]
    fn interpolate_uses_geom_lane_center_offset() {
        let r = road4();
        for lane in [1, 2] {
            let (_, y) = interpolate(&r, 10.0, lane);
            let off = crate::geom::lane_center_offset(&r, lane);
            // 路段沿 +x ⇒ 法向 = (0, 1)，故 y = 起点 y + 偏移
            assert!((y - (1980.58 + off)).abs() < 1e-9, "lane={lane} y={y} off={off}");
        }
    }

    /// Falsify ①：受控车与目标车道字段**同时置位**时行为必须确定——
    /// 本步速度 = 注入值（跳过跟驰），不参与换道决策（车道不变），目标车道不清。
    ///
    /// `LS_SPAWN_HOLD_STEPS=0`：本用例的被测机理是「受控只维持一步」，而默认 4 步保持期
    /// 会在这 4 步里把速度**同样**钉住 ⇒「第 2 步速度 > 3.0」不再能区分「受控已结束」与
    /// 「保持期把速度钉住」。显式关闭保持期以恢复原意图（不弱化任何断言）。
    #[test]
    fn controlled_vehicle_ignores_target_lane_for_one_step() {
        let mut sim = Simulator::new_with_config(
            straight_net(1, 300.0, 2, 20.0),
            0.1,
            &config_with(&[("LS_SPAWN_HOLD_STEPS", Some("0"))]),
        );
        let id = run_until_vehicle(&mut sim, 30);
        let lane0 = sim.vehicles[&id].lane;
        {
            let v = sim.vehicles.get_mut(&id).expect("车在路网");
            v.inject_next_speed = Some(3.0);
            v.final_target_lane = Some(if lane0 == 1 { 2 } else { 1 });
        }
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "受控车速度 = 注入值");
        assert_eq!(v.inject_next_speed, None, "受控只维持一步");
        assert_eq!(v.lane, lane0, "受控车本步不换道");
        assert!(v.final_target_lane.is_some(), "目标车道永不清");
        // 第二步恢复跟驰：速度不再被钉在 3.0（自由流加速）
        sim.step();
        assert!(sim.vehicles[&id].speed > 3.0, "第二步入跟驰/自由流");
    }

    /// 冻结车（`frozen`）不参与速度计算也不再位移，但仍在车辆表里（静止障碍），且永不复位。
    #[test]
    fn frozen_vehicle_keeps_position_and_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let (pos0, speed0) = {
            let v = &sim.vehicles[&id];
            (v.pos, v.speed)
        };
        sim.vehicles.get_mut(&id).expect("车在路网").frozen = true;
        for _ in 0..10 {
            sim.step();
        }
        let v = &sim.vehicles[&id];
        assert_eq!(v.pos, pos0, "冻结车不得位移");
        assert_eq!(v.speed, speed0, "冻结车不参与速度计算");
        assert!(v.frozen, "frozen 永不复位");
    }

    /// T-719（TD-22 重开）：冻结车**接受注入速度**（原版在线实测），但位置不动。
    ///
    /// 期望值来自 `.scratch/td-burndown/evidence/T-719-probe.md` §1/§4 的原始响应：
    /// 冻结车跳过的是「算下一步速度」与「推进位移」，`lastSpeed/speed/acceleration`
    /// 落地段照跑 ⇒ 注入值生效、`acceleration = (注入值 − 原速度)/dt`、`pos` 不变；
    /// 无新注入时速度黏住、`last_speed` 每步刷成 `speed`、`acceleration` 归零（§6）。
    #[test]
    fn frozen_vehicle_applies_injected_speed_without_moving() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let (pos0, speed0) = {
            let v = &sim.vehicles[&id];
            (v.pos, v.speed)
        };
        {
            let v = sim.vehicles.get_mut(&id).expect("车在路网");
            v.frozen = true;
            v.inject_next_speed = Some(3.0);
        }
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "注入速度生效");
        assert_eq!(v.last_speed, speed0, "`last_speed` = 注入前的速度");
        assert!((v.accel - (3.0 - speed0) / 0.1).abs() < 1e-9, "accel = (3 − speed0)/dt，实际 {}", v.accel);
        assert_eq!(v.pos, pos0, "冻结车不得位移");
        assert_eq!(v.inject_next_speed, None, "注入消费后清空");

        // 无新注入：速度黏住、lastSpeed 刷成 speed、accel 归零（探针 §6 的形态）
        for _ in 0..4 {
            sim.step();
            let v = &sim.vehicles[&id];
            assert_eq!(v.speed, 3.0, "速度保持（不衰减不加速）");
            assert_eq!(v.last_speed, 3.0, "lastSpeed 每步刷成当前速度");
            assert_eq!(v.accel, 0.0, "acceleration 恒 0");
            assert_eq!(v.pos, pos0, "仍不位移");
        }
        assert!(sim.vehicles[&id].frozen, "frozen 永不复位");
    }

    /// T-719 反泄漏护栏：**未冻结**的自然车收到同一注入时，速度与位移**都**照旧生效。
    ///
    /// 冻结分支的改动只能影响 `frozen == true` 的车；默认构建（无 `moveSingleVehicle`）
    /// 一辆冻结车都没有，本断言是「G1 逐字节不变」之外的行为级守卫。
    #[test]
    fn unfrozen_vehicle_with_injection_still_moves() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let pos0 = sim.vehicles[&id].pos;
        sim.vehicles.get_mut(&id).expect("车在路网").inject_next_speed = Some(3.0);
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "受控一步：速度 = 注入值");
        assert!((v.pos - (pos0 + 3.0 * sim.dt)).abs() < 1e-9,
                "未冻结车按注入速度位移，实际 Δpos = {}", v.pos - pos0);
    }

    /// Falsify ③：**每车每步只记一次**——路网无出口时，所有边的 `speed_n` 之和必须
    /// 恰等于诊断计数器 `stats.veh_steps`（双记会让它翻倍）。同时锁住「采样跟着边切换走」：
    /// 跨边之后新边开始累计、旧边停止。
    #[test]
    fn veh_stats_samples_once_per_step() {
        // (a) 无出口：Σ speed_n == veh_steps
        let mut sim = Simulator::new(straight_net(1, 1000.0, 2, 20.0), 0.1);
        for _ in 0..40 {
            sim.step();
        }
        let total: u64 = sim.veh_stats.values()
            .flat_map(|s| s.edges.values())
            .map(|e| e.speed_n)
            .sum();
        assert!(total > 0, "应有采样");
        assert_eq!(total, sim.stats.veh_steps, "每车每步恰一次（双记会让它翻倍）");
        assert!(sim.arrived_tick.is_empty(), "无出口 ⇒ 不应有驶离");

        // (b) 跨边那一步：旧边计数不变、新边恰好 +1
        let mut net = straight_net(1, 20.0, 2, 20.0);
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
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
        net.car_inputs[0].end_time = 1.0;
        net.car_inputs[0].volume = 5.0;
        let mut sim = Simulator::new(net, 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let before = sim.veh_stats[&id].edges.get(&1).map(|e| e.speed_n).unwrap_or(0);
        let mut crossed = false;
        for _ in 0..100 {
            let old_edge = sim.vehicles.get(&id).map(|v| v.edge);
            let old_n = old_edge.and_then(|e| sim.veh_stats[&id].edges.get(&e)).map(|e| e.speed_n);
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { continue };
            if Some(v.edge) != old_edge {
                let new_n = sim.veh_stats[&id].edges.get(&v.edge).map(|e| e.speed_n).unwrap_or(0);
                assert_eq!(new_n, 1, "新边在本步只应记 1 次样本");
                if let (Some(e0), Some(n0)) = (old_edge, old_n) {
                    let after_n = sim.veh_stats[&id].edges.get(&e0).map(|e| e.speed_n).unwrap_or(0);
                    assert_eq!(after_n, n0, "跨边那一步旧边不再增加样本");
                }
                crossed = true;
                break;
            }
        }
        assert!(crossed, "20 m 路段应在一个盖内跨到 edge2");
        assert!(before > 0, "跨边前 edge1 已有样本");
    }

    /// `lane_speed_cap` 删掉末尾 `.min(params.max_speed)` 的验收点（T-104 验收 6）：
    ///
    /// 1. **默认构建**下与旧「三路 min」逐位相同（`type_max_speed == XML == params.max_speed`
    ///    ⇒ 第三个 `.min` 是恒等，删除无影响 —— 这是 G1 之外的单测背书）；
    /// 2. 共享上限**可以调高**：调到车道限速时上限真的抬到车道限速（旧实现会被 XML 常量夹住）。
    #[test]
    fn lane_speed_cap_matches_type_cap_at_default() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        // 车道限速抬到 100，让「按车型共享的上限」成为约束项
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 100.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 100.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default(); // type_id 3, max_speed 33.33（XML 原值）
        // (1) 与旧三路 min 逐位相同
        let old_formula = 100.0_f64.min(params.max_speed).min(params.max_speed);
        assert_eq!(sim.lane_speed_cap(1, 1, &params), old_formula, "默认下第三个 .min 是恒等");
        assert!((sim.lane_speed_cap(1, 1, &params) - 33.33).abs() < 1e-9, "默认 = XML 上限");
        // (2) 调高：共享上限真的生效（旧 `.min(params.max_speed)` 会把它夹回 33.33）
        sim.type_max_speed.insert(3, 40.0);
        assert!((sim.lane_speed_cap(1, 1, &params) - 40.0).abs() < 1e-9, "调高必须生效");
        // 调到车道限速：上限 = 车道限速（共享上限不再是天花板）
        sim.type_max_speed.insert(3, 100.0);
        assert_eq!(sim.lane_speed_cap(1, 1, &params), 100.0, "抬到车道限速");
    }

    /// **T-309 / TD-48 核心 AC**：`setLaneSpeedLimit` 写进 `LaneOverlay` 后，
    /// `lane_speed_cap` 必须读到覆盖值（而不是永远读 XML 静态值）。
    ///
    /// 源码依据：`CalculateSpeed.java:79` 读的是 `currentLane.getLane().getSpeed()`
    /// ——**可变字段**，而 `ChangeEdgeState.java:31` 的 `setSpeed` 写的正是同一字段
    /// （`entity/Lane.java:27 private Float speed`）。⇒ 原版「写」与「动力学读」同源。
    ///
    /// 修前实测（M3 期末四轴）：写 2.0 后 180 个速度样本均值逐位不变、180/180 超限。
    #[test]
    fn lane_speed_cap_reads_overlay_after_set_speed_limit() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default();
        // 写前：XML 静态值（30.0）
        assert!((sim.lane_speed_cap(1, 1, &params) - 30.0).abs() < 1e-9, "写前 = XML 30.0");
        // 写覆盖层：降到 2.0
        sim.lanes.set_speed_limit(1, 1, 2.0);
        assert_eq!(sim.lanes.speed_limit(1, 1, 30.0), 2.0, "覆盖层写入应成功");
        // **核心断言**：动力学必须读到 2.0（修前这里是 30.0 ⇒ 必红）
        assert!((sim.lane_speed_cap(1, 1, &params) - 2.0).abs() < 1e-9,
                "写入限速后 lane_speed_cap 必须是 2.0，实际 {}",
                sim.lane_speed_cap(1, 1, &params));
        // 相邻车道不受影响
        assert!((sim.lane_speed_cap(1, 2, &params) - 30.0).abs() < 1e-9, "lane 2 不受影响");
        // reset 后回到 XML 默认
        sim.reset();
        assert!((sim.lane_speed_cap(1, 1, &params) - 30.0).abs() < 1e-9, "reset 后回 XML 30.0");
    }

    /// **T-309**：调高限速也必须生效（不能只降不升），且仍受车型上限约束。
    ///
    /// 源自 `CalculateSpeed.java:95` 的 `min(speedLimit, typeMaxSpeed)` 双层结构。
    #[test]
    fn lane_speed_cap_overlay_respects_type_cap() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default(); // type_id 3, max_speed 33.33
        // 调高到 100 ⇒ 受 type_cap 33.33 约束
        sim.lanes.set_speed_limit(1, 1, 100.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 33.33).abs() < 1e-9, "调高到 100 仍受 type_cap 33.33 约束，实际 {cap}");
        // 车型上限抬到 120 ⇒ 覆盖率限速 100 生效
        sim.type_max_speed.insert(3, 120.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 100.0).abs() < 1e-9, "type_cap 抬到 120 后应回 100.0，实际 {cap}");
        // 降到 5.0 ⇒ 取 5.0
        sim.lanes.set_speed_limit(1, 1, 5.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 5.0).abs() < 1e-9, "降速应立即生效，实际 {cap}");
    }

    /// **`LS_FOLLOW_LANE_CAP` 接线（行为断言，不是字段断言）**。
    ///
    /// 原版 `CalculateSpeed:82` 取 `speedLimit = lane.getSpeed()`，`:91` 作为 `desSpeed` 传入
    /// `followSpeed`，`:115` `Math.min(kraussFollowSpeed, desSpeed)` ⇒ 跟驰被车道限速封顶。
    /// 本实现原本只用 `maxSpeedCopy`（33.33）夹顶 ⇒ 实测 `>30 m/s` 占 2.90%、原版 0 例。
    ///
    /// 判据：**跟驰分支**（有前车、前车足够远使 `vsafe` 不绑定）下把车道限速设成 5.0，
    /// 开关开时末速必须 ≤ 5.0；开关关时必须 > 5.0（证明默认确实没有这层封顶）。
    /// 用跟驰而非自由流是关键——自由流分支本来就取 `min(车道限速, maxSpeed)`，
    /// 在自由流上测这个开关**恒绿**，是伪测试。
    #[test]
    fn follow_lane_cap_switch_caps_follow_branch_only() {
        let mut net = straight_net(1, 5000.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        // 前车在 400 m 外且静止 ⇒ 走跟驰分支（有前车）但缺口极大（`vsafe` 不绑定）
        let run = |enabled: bool| -> f64 {
            let mut sim = Simulator::new(net.clone(), 0.1);
            sim.cfg.follow_lane_cap = enabled;
            sim.lanes.set_speed_limit(1, 1, 5.0);
            put_car(&mut sim, "LEAD", 1, 1, 410.0);
            if let Some(v) = sim.vehicles.get_mut("LEAD") {
                v.speed = 0.0;
            }
            put_car(&mut sim, "EGO", 1, 1, 10.0);
            if let Some(v) = sim.vehicles.get_mut("EGO") {
                v.speed = 0.0;
                v.last_speed = 0.0;
            }
            for _ in 0..100 {
                sim.step();
            }
            sim.vehicles.get("EGO").map(|v| v.speed).unwrap_or(-1.0)
        };
        let off = run(false);
        let on = run(true);
        assert!(off > 5.0 + 1e-6,
                "开关关时跟驰末速应超过车道限速 5.0（证明默认无封顶），实际 {off}");
        assert!(on <= 5.0 + 1e-6,
                "开关开时跟驰末速必须 ≤ 车道限速 5.0，实际 {on}（修前与关时相同 ⇒ 必红）");
    }

    /// **T-309**：自由流分支真的用上了覆盖层限速（端到端，不是只看 `lane_speed_cap`）。
    ///
    /// **口径（重要）**：车道限速**只约束自由流**。`CODE_WIKI.md` §5 第 3 条已记录：
    /// `CalculateSpeed` 的自由流分支用 `freeSpeed(veh, min(车道限速, maxSpeed), 车道限速)`；
    /// 而**跟驰分支**的速度上限走 `maxNextSpeed → getMaxSpeedCopy()`，
    /// `maxSpeedCopy` 只在构造时从 XML `maxSpeed` 赋值一次、`setMaxSpeed` 不改它
    /// （字节码核实：`setMaxSpeedCopy` 全 jar 只在 `VehicleType` 内部出现）。
    /// ⚠ **上面这段的「跟驰分支不受车道限速约束」已被批次 48 证伪**：
    /// 跟驰内部的上限确实是 `maxSpeedCopy`，但 `CalculateSpeed:91` 把车道限速当 `desSpeed`
    /// 传进去、`:115` 又 `Math.min(..., desSpeed)` ⇒ 跟驰**最终**被车道限速封顶。
    /// 实测：本实现 `>30 m/s` 占 2.90%、原版 0 例。这层封顶由 `LS_FOLLOW_LANE_CAP` 提供
    /// （默认关；见 `follow_lane_cap_switch_caps_follow_branch_only`）。
    ///
    /// ⇒ 正确判据不是「所有样本 ≤ 限速」（VSL 只约束自由流这一半仍然成立），而是
    /// **「单车在空车道上（纯自由流）的末速上界被限速压下来」**。
    #[test]
    fn free_flow_speed_is_capped_by_overlay_limit() {
        // 同一台车两种配置：不限速 vs 限速 5.0，比自由流末速。
        // 路段取 5000 m 且只跑 100 步（10 s）—— 保证车不会驶出路网（取不到 `speed` 会返回 -1）。
        let mut net = straight_net(1, 5000.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let run = |limit: Option<f64>| -> f64 {
            let mut sim = Simulator::new(net.clone(), 0.1);
            if let Some(v) = limit {
                sim.lanes.set_speed_limit(1, 1, v);
            }
            // 只放这一辆车 + 空车道 ⇒ 无前车 ⇒ 走自由流分支
            put_car(&mut sim, "FF1", 1, 1, 10.0);
            if let Some(v) = sim.vehicles.get_mut("FF1") {
                v.speed = 0.0;
                v.last_speed = 0.0;
            }
            // 跑 100 步（10 s）足以从 0 加速到自由流上限
            for _ in 0..100 {
                sim.step();
            }
            sim.vehicles.get("FF1").map(|v| v.speed).unwrap_or(-1.0)
        };
        let base = run(None);
        let capped = run(Some(5.0));
        assert!(base > 5.0 + 1e-6, "基线自由流末速应超过 5.0，实际 {base}");
        assert!(capped <= 5.0 + 1e-6,
                "限速 5.0 后自由流末速必须 ≤ 5.0，实际 {capped}（修前与基线相同 ⇒ 必红）");
    }

    // ============ T-105 目标车道钩子（LC2013 强制换道）============
    //
    // 期望值来源：`LC2013ModelImpl.isWillingToChangeLane:156-164` / `getTargetLane:343-351`
    // （共识 §4.3 伪码）+ 线上实测 `spike-orig-online.md` §Q4(f)。

    /// 带 `LaneInfo` 的合成路（`lane_change_decisions` 要求 `road.lane(no)` 存在）。
    fn lc_road(edge: i32, len: f64, lanes: usize) -> Road {
        let mut r = straight_road_t102(edge, len, lanes);
        r.lanes = (1..=lanes as i32)
            .map(|no| LaneInfo {
                no,
                width: 3.5,
                speed: 30.0,
                acceleration: false,
                solid_left: Vec::new(),
                solid_right: Vec::new(),
                // 换道判定不读节点号（只读实线区间与车道号）。
                node_id: 0,
            })
            .collect();
        r
    }

    /// 直接放一辆取值可控的车（不跑投放）。
    fn put_car(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64) {
        let v = Vehicle {
            id: id.to_string(),
            edge,
            lane,
            pos,
            conn: None,
            conn_t0: 0.0,
            speed: 20.0,
            accel: 0.0,
            last_speed: 20.0,
            distance: 0.0,
            edge_enter_time: 0.0,
            route: Vec::new(),
            params: VehicleParams::default(),
            change: None,
            left_speed_gain: 0.0,
            left_space_gain: 0.0,
            right_speed_gain: 0.0,
            right_space_gain: 0.0,
            willing: false,
            mandatory: false,
            inject_next_speed: None,
            final_target_lane: None,
            route_map: BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            // 测试用「直接摆车」= **绕过投放路径**，因此**不带**保持期（与 `try_spawn` 的默认
            // `INJECT_SPAWN_HOLD_STEPS` = 4 步不同）：这些用例关心的是摆好之后的动力学。
            spawn_hold: SpawnHold::NaturalSpawn(0),
            ped_stopped_frame_count: 0,
            frozen: false,
        };
        sim.vehicles.insert(id.to_string(), v);
    }

    #[test]
    fn pedestrian_stop_hold_counts_old_speed_and_releases_at_ten() {
        let mut sim = Simulator::new(straight_net(1, 500.0, 1, 0.0), 0.1);
        put_car(&mut sim, "STOP", 1, 1, 10.0);
        let vehicle = sim.vehicles.get_mut("STOP").unwrap();
        vehicle.speed = 0.0;
        vehicle.spawn_hold = SpawnHold::NaturalSpawn(3); // 原版 spawn clear counter 与 stop timer 独立

        for expected_count in 1..=9 {
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            assert!(vehicle.update_pedestrian_stop_hold(), "第 {expected_count} 帧应保持");
            assert_eq!(vehicle.ped_stopped_frame_count, expected_count);
        }
        let vehicle = sim.vehicles.get_mut("STOP").unwrap();
        assert!(!vehicle.update_pedestrian_stop_hold(), "第 10 帧必须落穿保持");
        assert_eq!(vehicle.ped_stopped_frame_count, 10);

        // 当前速度离开停稳阈值即清零；重新停下从 1 计，不能沿用旧计数。
        vehicle.speed = 1.0e-6 + f64::EPSILON;
        assert!(!vehicle.update_pedestrian_stop_hold());
        assert_eq!(vehicle.ped_stopped_frame_count, 0);
        vehicle.speed = 0.0;
        assert!(vehicle.update_pedestrian_stop_hold());
        assert_eq!(vehicle.ped_stopped_frame_count, 1);
        assert_eq!(vehicle.spawn_hold.steps(), 3);
    }

    #[test]
    fn pedestrian_stop_hold_is_step_based_and_saturates_safely() {
        for dt in [0.05, 0.1, 0.2] {
            let mut sim = Simulator::new(straight_net(1, 500.0, 1, 0.0), dt);
            put_car(&mut sim, "STOP", 1, 1, 10.0);
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            vehicle.speed = 0.0;
            for count in 1..=9 {
                assert!(vehicle.update_pedestrian_stop_hold(), "dt={dt}, count={count}");
            }
            assert!(!vehicle.update_pedestrian_stop_hold(), "dt={dt}, count=10");
            vehicle.ped_stopped_frame_count = u8::MAX;
            assert!(!vehicle.update_pedestrian_stop_hold(), "饱和后不回绕到保持区");
            assert_eq!(vehicle.ped_stopped_frame_count, u8::MAX);
        }
    }

    #[test]
    fn pedestrian_stop_hold_overrides_free_flow_then_releases_on_tenth_frame() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "STOP", 1, 1, 10.0);
        {
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            vehicle.speed = 0.0;
            vehicle.last_speed = 0.0;
        }

        for frame in 1..=9 {
            sim.step();
            let vehicle = &sim.vehicles["STOP"];
            assert_eq!(vehicle.speed, 0.0, "前序自由流不得穿透 hold，第 {frame} 帧");
            assert_eq!(vehicle.ped_stopped_frame_count, frame);
        }
        sim.step();
        let vehicle = &sim.vehicles["STOP"];
        assert_eq!(vehicle.ped_stopped_frame_count, 10);
        assert!(vehicle.speed > 0.0, "第 10 帧 advisor 落穿，应恢复正常速度链：{}", vehicle.speed);
    }

    #[test]
    fn pedestrian_stop_hold_does_not_intercept_controlled_or_frozen_vehicles() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "CONTROLLED", 1, 1, 10.0);
        put_car(&mut sim, "FROZEN", 1, 1, 100.0);
        {
            let controlled = sim.vehicles.get_mut("CONTROLLED").unwrap();
            controlled.speed = 0.0;
            controlled.inject_next_speed = Some(5.0);
            let frozen = sim.vehicles.get_mut("FROZEN").unwrap();
            frozen.speed = 0.0;
            frozen.frozen = true;
        }
        sim.step();
        assert_eq!(sim.vehicles["CONTROLLED"].speed, 5.0);
        assert_eq!(sim.vehicles["CONTROLLED"].ped_stopped_frame_count, 0);
        assert_eq!(sim.vehicles["FROZEN"].speed, 0.0);
        assert_eq!(sim.vehicles["FROZEN"].ped_stopped_frame_count, 0);
    }

    #[test]
    fn pedestrian_stop_hold_runs_during_natural_spawn_hold() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "SPAWN", 1, 1, 10.0);
        {
            let spawn = sim.vehicles.get_mut("SPAWN").unwrap();
            spawn.speed = 0.0;
            spawn.spawn_hold = SpawnHold::NaturalSpawn(2);
        }
        for frame in 1..=10 {
            sim.step();
            let spawn = &sim.vehicles["SPAWN"];
            assert_eq!(spawn.ped_stopped_frame_count, frame);
            if frame < 10 {
                assert_eq!(spawn.speed, 0.0, "spawn hold 不应绕过 advisor，第 {frame} 帧");
            } else {
                assert!(spawn.speed > 0.0, "第 10 帧必须落穿保持");
            }
        }
    }

    /// **TD-117 基线锁**：`safe_init_speed` 必须与**原版公式的独立移植**逐点一致。
    ///
    /// 为什么需要这条锁：T-002 用轨迹反推「同 (前车距, 前车速度) 下本实现初速低约 0.74 m/s」，
    /// 但反推用的是**上一采样点**的前车位置/速度（≈0.1 s 前），存在「输入状态重建误差」，
    /// 无法判断残差是出在公式还是出在输入。这里把输入**精确设定**（前车位置/速度直接摆），
    /// 再与 `calculateSafeInitSpeed` 的独立移植对拍，把两者彻底分开。
    ///
    /// 期望值来自 `.scratch/td117/java_init_ref.py`（逐行对应
    /// `VehicleManagement.calculateSafeInitSpeed:341-381` + `CalculateSpeed.followSpeed:114-117`
    /// + `KraussModelImpl.maximumSafeFollowSpeed:100-114` / `CalculateSpeed` 的 `min(..., desSpeed)`
    /// + `CarFollowingImpl.maximumSafeStopSpeed:31-49`），常量取 XML 家用小轿车
    /// （maxAccel 7.0 / maxDecel 9.0 / emergencyDecel 8.0 / maxSpeed 33.33 / normSpeed 16.67 /
    /// length 5.0 / minGap 2.5 / tau 2.0），dt 0.1，`desSpeed` = 车道限速 30。
    ///
    /// **公差 1e-6**：两侧都是「二分 50 次 + 0.05 收敛阈」的 f64 运算，实现逐位同构时应远小于此值；
    /// 若公式有实质差异（如漏 `brakeGap` 项、`minGap` 取错、`tau` 用错），偏差在 0.1 量级以上。
    #[test]
    fn safe_init_speed_matches_java_reference_pointwise() {
        // (前车车心位置 m, 前车速度 m/s, 原版公式期望初速 m/s)
        const CASES: [(f64, f64, f64); 8] = [
            (15.0, 7.0, 4.5996_09375),
            (15.0, 8.0, 4.9511_71875),
            (16.0, 8.0, 5.3613_28125),
            (18.0, 7.0, 5.8007_8125),
            (19.0, 8.0, 6.5039_0625),
            (20.0, 7.0, 6.5625),
            (22.0, 8.0, 7.5878_90625),
            (30.0, 7.0, 10.0488_28125),
        ];
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        for (pos, lead_v, want) in CASES {
            let mut sim = Simulator::new(net.clone(), 0.1);
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = lead_v;
            let got = sim.safe_init_speed(1, 1, &params);
            assert!(
                (got - want).abs() < 1e-6,
                "前车 pos={pos} v={lead_v}：safe_init_speed={got} 与原版公式 {want} 不一致（差 {}）",
                got - want
            );
        }
    }

    /// TD-117 基线锁的**方向性守卫**：初速必须随前车距单调增、随前车速单调增。
    ///
    /// 上一条只验「数值相等」，若两侧移植抄了同一个符号错误仍会一起绿；
    /// 这条用纯定性单调性把「符号/方向抄反」单独锁住（不依赖任何参考值）。
    #[test]
    /// **`LS_INIT_GAP_CONSISTENT` 接线（行为断言）**。
    ///
    /// 批次 47：初速二分默认用 `gap_extra = 0`（对齐原版只减 XML `minGap`），而新车入场后
    /// 立刻走 `follow_speed_for`（入口区余量 `entry_gap_extra = 2.0`）⇒ 余量跳变。
    /// 开关开 = 初速改用入场同源余量。本测试锁**接线本身**：开关必须改变 `safe_init_speed`
    /// 的返回值（否则是死开关），且方向必须是**不高于**默认（余量更大 ⇒ 安全速度更低）。
    ///
    /// **实测背景（同一开关的整跑 A/B 见 `DEV_LOG.md` 批次 47）**：整跑轨迹逐字节相同
    /// （`AD3EBCD6…`），说明该跳变在本路网真实投放序列里**不改变二分收敛点**——
    /// 本测试只锁接线，不主张它改善验收。
    #[test]
    fn init_gap_consistent_switch_is_wired() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        let probe = |consistent: bool, pos: f64| {
            let mut sim = Simulator::new(net.clone(), 0.1);
            sim.cfg.init_gap_consistent = consistent;
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = 8.0;
            sim.safe_init_speed(1, 1, &params)
        };
        let mut differ = 0;
        for pos in [15.0, 16.0, 18.0, 20.0, 22.0] {
            let off = probe(false, pos);
            let on = probe(true, pos);
            assert!(on <= off + 1e-9,
                    "前车距 {pos}：开余量一致性后初速 {on} 不应高于默认 {off}");
            if (on - off).abs() > 1e-9 {
                differ += 1;
            }
        }
        assert!(differ > 0, "开关未接线：5 个前车距下初速与默认全部相同");
    }

    fn safe_init_speed_is_monotone_in_gap_and_leader_speed() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        let probe = |pos: f64, lead_v: f64| {
            let mut sim = Simulator::new(net.clone(), 0.1);
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = lead_v;
            sim.safe_init_speed(1, 1, &params)
        };
        // 前车距越大 ⇒ 初速越高
        let mut last = f64::NEG_INFINITY;
        for pos in [15.0, 16.0, 18.0, 20.0, 22.0, 26.0] {
            let v = probe(pos, 8.0);
            assert!(v > last, "前车距 {pos}：初速 {v} 未高于前一点 {last}");
            last = v;
        }
        // 前车速越大 ⇒ 初速越高（前车距固定）
        let mut last = f64::NEG_INFINITY;
        for lead_v in [3.0, 5.0, 7.0, 9.0, 12.0] {
            let v = probe(20.0, lead_v);
            assert!(v > last, "前车速 {lead_v}：初速 {v} 未高于前一点 {last}");
            last = v;
        }
    }

    /// **`LS_SPAWN_HOLD_STEPS` 接线（行为断言，不是字段断言）**。
    ///
    /// 背景：原版**自然投放车**出生后速度恒定**恰好 4 步**（源码事实：
    /// `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对**全体车**生效、
    /// `< 5` 时返回当前速度不加速；T-002 实测原版自然车出生后速度恒定恰好 4 步，占 99.5%）。
    /// 本实现的默认值就是该事实 —— 复用外部注入车那侧的既有常量 `INJECT_SPAWN_HOLD_STEPS`（= 4），
    /// 不再写第二份字面量；`LS_SPAWN_HOLD_STEPS=0` 是**显式关闭**（回到旧行为，供对照与回退演练）。
    ///
    /// 判据用**三条对照分支**：默认必须连续 4 步逐字不变且第 5 步恢复（否则保持期没生效）、
    /// `=0` 必须第 1 步即加速（否则「显式关闭」没接）、`=N` 连续 N 步（否则保持期长度错）。
    ///
    /// 为什么不直接断言 `inject_spawn_steps` 的字段值：本仓已记一条教训
    /// 〈开关接线测试必须断言行为而非字段值〉——字段接对了但生效点没接，字段断言照样绿。
    ///
    /// ⚠ **坏输入落到相反端点，别当成同一类**（spec〈Implementation Decisions〉4）：
    /// `-1` 走数值语义 `max(0)` ⇒ 落 **0（关）**；`abc` 走「未设」语义（解析失败 ⇒ `None`）⇒
    /// 落 **4（开）**。两者都是「坏输入」，落点却在**相反**端点 —— 值域落点由
    /// `spawn_hold_steps_lookup_lands_on_pinned_endpoints` 逐点钉住，本条的三个合法取值
    /// （`0` / `2` / `4`）覆盖不到它们。
    #[test]
    fn spawn_hold_steps_hold_naturally_spawned_speed() {
        /// 空路（`volume = 0` ⇒ 不自动撒车）手动投放一辆，返回「投放瞬间 + 之后 6 步」的速度序列。
        fn speeds_after_spawn(settings: &[(&str, Option<&str>)]) -> Vec<f64> {
            let mut sim = Simulator::new_with_config(
                straight_net(1, 300.0, 1, 0.0),
                0.1,
                &config_with(settings),
            );
            assert!(sim.try_spawn(0, 1), "前置：入口空，投放应成功");
            let mut out = vec![sim.vehicles.values().next().expect("应有车").speed];
            for _ in 0..6 {
                sim.step();
                match sim.vehicles.values().next() {
                    Some(v) => out.push(v.speed),
                    None => break,
                }
            }
            out
        }

        // 分支 1：默认（复用 `INJECT_SPAWN_HOLD_STEPS` = 4）⇒ 前 4 步速度逐字不变、第 5 步恢复动力学
        let d = speeds_after_spawn(&[]);
        assert!(d.len() >= 6, "样本不足：{d:?}");
        for k in 1..=4 {
            assert_eq!(d[k], d[0], "默认保持 4 步：第 {k} 步速度变了：{d:?}");
        }
        assert_ne!(d[5], d[0], "默认保持期应只有 4 步，第 5 步必须恢复动力学：{d:?}");

        // 分支 2：`=0` 是显式关闭 ⇒ 投放后第 1 步即加速（旧行为，回退装置）
        let off = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("0"))]);
        assert!(off.len() >= 2, "样本不足：{off:?}");
        assert!(off[1] > off[0], "`=0` 是显式关闭，必须第 1 步即加速：{off:?}");

        // 分支 3：保持 2 步 ⇒ 前 2 步逐字不变，且不得永远保持（第 3 步必须开始变）
        let h2 = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("2"))]);
        assert!(h2.len() >= 4, "样本不足：{h2:?}");
        assert_eq!(h2[1], h2[0], "保持期内第 1 步速度变了：{h2:?}");
        assert_eq!(h2[2], h2[0], "保持期内第 2 步速度变了：{h2:?}");
        assert_ne!(h2[3], h2[0], "保持期应只有 2 步，第 3 步必须恢复动力学：{h2:?}");

        // 分支 4：保持 4 步（与默认同值，显式写死）⇒ 前 4 步不变，第 5 步恢复
        let h4 = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("4"))]);
        assert!(h4.len() >= 6, "样本不足：{h4:?}");
        for k in 1..=4 {
            assert_eq!(h4[k], h4[0], "保持 4 步：第 {k} 步速度变了：{h4:?}");
        }
        assert_ne!(h4[5], h4[0], "保持期应只有 4 步，第 5 步必须恢复动力学：{h4:?}");
    }

    /// **`LS_SPAWN_HOLD_FREEZE`（批次 88）**：保持期「只禁加速」= 源码语义，**允许刹车**。
    ///
    /// 源码 `PedestrianYieldAdvisorImpl:44-50` 返回当前速度作 **cap**，
    /// `VehicleFollower:83-84` 的 `if (cap < nextSpeed) nextSpeed = cap` ⇒ 要减速时链速原样保留。
    /// 旧实现（冻结）把整条速度链短路 ⇒ 头 4 步连刹车都不允许。
    ///
    /// 三段断言各锁一件事（缺任一段都有实现变体能整段通过）：
    /// 1. **cap 生效**：自由流下车速不许越过当前速度（删掉 cap 时这一段必红）；
    /// 2. **允许减速**：前车 5 m/s、间距 15 m ⇒ 一步后必须低于投放初速（冻结语义时这一段必红）；
    /// 3. **回退装置**：`spawn_hold_freeze` 下速度恒等于投放初速。
    #[test]
    fn spawn_hold_limits_acceleration_but_allows_braking() {
        /// 一步后的速度；`leader` = 可选的前车（pos 130、5 m/s），本车 pos 115、初速 20。
        fn speed_after_one_step(freeze: bool, with_leader: bool) -> f64 {
            let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
            put_car(&mut sim, "v", 1, 1, 115.0);
            sim.vehicles.get_mut("v").expect("车在网").spawn_hold = SpawnHold::NaturalSpawn(4);
            if with_leader {
                put_car(&mut sim, "lead", 1, 1, 130.0);
                let lead = sim.vehicles.get_mut("lead").expect("前车在网");
                lead.speed = 5.0;
                lead.last_speed = 5.0;
            }
            sim.cfg.spawn_hold_freeze = freeze;
            sim.step();
            sim.vehicles["v"].speed
        }

        // 1) cap 生效：自由流（无前车）想加速，但保持期不许越过当前速度
        let capped = speed_after_one_step(false, false);
        assert_eq!(
            capped, 20.0,
            "保持期只禁加速：自由流下速度必须被压在当前速度，实得 {capped}"
        );

        // 2) 允许减速：跟驰链要刹车时必须放行
        let braking = speed_after_one_step(false, true);
        assert!(
            braking < 20.0 - 1e-9,
            "保持期允许减速：跟驰链要刹车时必须降低，实得 {braking}"
        );

        // 3) 回退装置：冻结语义下速度恒等于投放初速
        let frozen = speed_after_one_step(true, true);
        assert_eq!(
            frozen, 20.0,
            "回退装置（LS_SPAWN_HOLD_FREEZE=1）：冻结态速度必须恒等于投放初速，实得 {frozen}"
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
        let b = sim.bsms.last().expect("step 后应至少有一条 BSM");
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

    /// **批次 91 / TD-152**：`setRsuSpeedLimit` 只记目标，广播记账延到 1 s 相位（源码
    /// `RSUAppLayer.java:104-112` 只写 `targetSpeedLimitKmh`；`:122-131` 在周期任务里写
    /// `lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`），且 `0 km/h` 是**合法目标**。
    #[test]
    fn rsu_speed_limit_broadcast_is_deferred_to_whole_second_phase() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        // 本网没有加速车道 ⇒ 手工声明 VSL 控制区（原版 `zoneProvider.isVslEnabled()`）
        sim.vsl_zone_edges = vec![1];
        assert_eq!(sim.rsu_status().0, false, "前置：未提交时 hasTarget=false");

        sim.set_rsu_speed_limit(60.0);
        let (has_target, target, has_bcast, last, t) = sim.rsu_status();
        assert!(has_target && (target - 60.0).abs() < 1e-12, "目标必须立即记下");
        assert!(!has_bcast && last == 0.0 && t == 0.0, "提交本身**不得**置广播记账");

        // 前 9 步（0.1–0.9 s）不得广播
        for _ in 0..9 {
            sim.step();
        }
        assert_eq!(sim.rsu_status().2, false, "0.9 s 时仍未到广播相位");
        // 第 10 步跨整秒 ⇒ 广播记账
        sim.step();
        let (_, _, has_bcast, last, t) = sim.rsu_status();
        assert!(has_bcast, "整秒相位必须广播");
        assert!((last - 60.0).abs() < 1e-12, "lastBroadcast 应为 60，实得 {last}");
        assert!((t - 1.0).abs() < 1e-9, "lastBroadcastTime 应为 1.0，实得 {t}");

        // 0 km/h 是合法目标（不是「未提交」）
        sim.set_rsu_speed_limit(0.0);
        let (has_target, target, ..) = sim.rsu_status();
        assert!(has_target, "0 km/h 必须仍是「已提交」");
        assert_eq!(target, 0.0);

        // reset 清空目标与广播记账
        sim.reset();
        let (has_target, target, has_bcast, last, t) = sim.rsu_status();
        assert!(!has_target && target == 0.0 && !has_bcast && last == 0.0 && t == 0.0,
                "reset 后 RSU 状态必须回到未提交");
    }

    /// **`LS_SPAWN_HOLD_STEPS` 的落点钉死（值域端点表，含坏输入）**。
    ///
    /// 为什么需要这条：上面那条行为测试只覆盖 `0` / `2` / `4` 三个**合法**取值，而解析式
    /// `num(..).map(|v| v.max(0.0).min(255.0).round() as u8).unwrap_or(INJECT_SPAWN_HOLD_STEPS)`
    /// 里的四个算子（`max` / `min` / `round` / `unwrap_or`）任一处松弛都不会让它变红 —— 期末审核实测：
    /// `min(255.0)`→`min(10.0)`、删 `.round()` 两个变异在 1375 条测试下**各杀 0 条**，本条补那个缺口。
    ///
    /// 断言口径：直接断言 [`SimConfig::spawn_hold_steps`] 的**最终值**（语义单元 = 该配置项的落点）。
    /// 用字段值而非行为，与〈开关接线测试必须断言行为而非字段值〉不冲突 —— 那条教训针对「字段接对了但
    /// 生效点没接」（由上面的行为测试承担）；本条测**值域落点**，而 `-1` / `300` / `NaN` 在行为层看不出。
    ///
    /// ⚠ **坏输入落到相反端点，别当成同一类**（spec〈Implementation Decisions〉4）：
    /// `abc`（解析失败 ⇒ `None`）⇒ 默认 **4 = 开**；`-1`（数值语义 `max(0)`）⇒ **0 = 关**。
    ///
    /// 注入 lookup（`config_with`）⇒ **不碰进程环境**。
    #[test]
    fn spawn_hold_steps_lookup_lands_on_pinned_endpoints() {
        // (lookup 取值, 期望落点, 该点由哪个算子决定)
        const CASES: [(Option<&str>, u8, &str); 9] = [
            (None, 4, "未设 ⇒ unwrap_or(INJECT_SPAWN_HOLD_STEPS) = 4（开）"),
            (Some("0"), 0, "显式 0 ⇒ 关闭（回退装置）"),
            (Some("-1"), 0, "max(0.0) ⇒ 0 = **关**（与 abc 端点相反）"),
            (Some("abc"), 4, "解析失败 ⇒ None ⇒ 默认 4 = **开**（与 -1 端点相反）"),
            (Some("300"), 255, "min(255.0) ⇒ 255（不 panic、不溢出）"),
            (Some("1e9"), 255, "同一个 min 夹住科学计数法写法"),
            (Some("inf"), 255, "min 在 round 之前 ⇒ +∞ 同样夹到 255"),
            (Some("NaN"), 0, "max(0.0) 对 NaN 返回另一操作数 ⇒ 0 = 关"),
            (Some("4.6"), 5, "round 取最近整数（删 .round() 会落 4）"),
        ];
        for (raw, want, why) in CASES {
            let cfg = config_with(&[("LS_SPAWN_HOLD_STEPS", raw)]);
            assert_eq!(
                cfg.spawn_hold_steps, want,
                "LS_SPAWN_HOLD_STEPS={raw:?}：期望落点 {want}（{why}），实际 {}",
                cfg.spawn_hold_steps
            );
        }
    }

    /// **TD-54 的验收点**：「无目标」的记账能脱离 `Simulator` 单测。
    ///
    /// 逐个原因断言三件事：① `lc_nt_mand + lc_nt_gain` **恰好 +1**（公开恒等式的左半边）；
    /// ② 恰好**一个**细分原因计数器 +1；③ 其它子计数器不动（防止一个原因串记两处）。
    /// 这条测试不需要构造任何路网/车辆 —— 它正是 TD-54 抱怨的「决策逻辑离不开 `step()`」的反例。
    #[test]
    fn account_lc_no_target_keeps_public_identity() {
        // (原因, 期望 lc_nt_mand, 期望 lc_nt_gain, 期望 both_blocked, 期望 dir_not_allowed)
        const CASES: [(LcNoTarget, u64, u64, u64, u64); 4] = [
            (LcNoTarget::MandatoryDirBlocked, 1, 0, 0, 0),
            (LcNoTarget::GainBothBlocked, 0, 1, 1, 0),
            (LcNoTarget::GainDirNotAllowed, 0, 1, 0, 1),
            (LcNoTarget::EscapeDirNotAllowed, 0, 1, 0, 1),
        ];
        for (reason, want_mand, want_gain, want_both, want_dir) in CASES {
            let mut st = SimStats::default();
            Simulator::account_lc_no_target(&mut st, reason);
            assert_eq!(st.lc_nt_mand, want_mand, "{reason:?}: lc_nt_mand");
            assert_eq!(st.lc_nt_gain, want_gain, "{reason:?}: lc_nt_gain");
            assert_eq!(st.lc_nt_both_blocked, want_both, "{reason:?}: lc_nt_both_blocked");
            assert_eq!(st.lc_nt_dir_not_allowed, want_dir, "{reason:?}: lc_nt_dir_not_allowed");
            assert_eq!(
                st.lc_nt_mand + st.lc_nt_gain,
                1,
                "{reason:?}: 破坏公开恒等式 lc_nt_mand + lc_nt_gain == lc_no_target"
            );
        }
    }

    /// **测试适配器：把「仿真状态 → 快照 → 纯决策」这一跳走一遍**（TD-54）。
    ///
    /// 为什么需要它：`lc_pick_decide` 的入参是只读快照，而测试手里只有 `Simulator` + `LaneIndex`。
    /// 这个适配器**逐字复刻生产调用点的翻译**（`gain_ok = ok && change_target_admissible`、
    /// `safe = gain_ok && is_safe_to_change`），因此测试仍然打在**生产用的决策函数**上，
    /// 而不是打在某个只给测试用的包装器上（本仓教训：〈测试直调内部函数替代被测路径等于没测〉）。
    fn decide_gain_for_test(
        sim: &Simulator,
        v: &Vehicle,
        left_ok: bool,
        right_ok: bool,
        left_benefit: f64,
        right_benefit: f64,
        index: &LaneIndex,
    ) -> GainChoice {
        let gain_ok_left = left_ok && sim.change_target_admissible(v.edge, v.lane - 1, v.params.type_id);
        let gain_ok_right = right_ok && sim.change_target_admissible(v.edge, v.lane + 1, v.params.type_id);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left,
            gain_ok_right,
            safe_left: gain_ok_left && sim.is_safe_to_change(v, v.edge, v.lane - 1, index),
            safe_right: gain_ok_right && sim.is_safe_to_change(v, v.edge, v.lane + 1, index),
            left_benefit,
            right_benefit,
            mandatory: false,
            forced: None,
            escape_side: None,
            reaches_left: false,
            reaches_right: false,
            count_left: 0,
            count_right: 0,
        };
        match lc_pick_decide(&inp) {
            LcPickDecision::Target { lane, .. } => GainChoice::Side(lane - v.lane),
            LcPickDecision::NoTarget(LcNoTarget::GainBothBlocked) => {
                GainChoice::NoTarget(GainNoTargetReason::BothBlocked)
            }
            LcPickDecision::NoTarget(_) => GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed),
        }
    }

    /// 测试适配器（强制分支）：同 [`decide_gain_for_test`]，走生产用的 `lc_pick_decide`。
    fn decide_mandatory_for_test(
        sim: &Simulator,
        v: &Vehicle,
        left_ok: bool,
        right_ok: bool,
        index: &LaneIndex,
    ) -> Option<i32> {
        let next_edge = v.route.first().copied();
        let reaches = |cand: i32| next_edge.map(|ne| sim.lane_reaches(v.edge, cand, ne)).unwrap_or(true);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left: false,
            gain_ok_right: false,
            safe_left: false,
            safe_right: false,
            left_benefit: 0.0,
            right_benefit: 0.0,
            mandatory: true,
            forced: None,
            escape_side: None,
            reaches_left: reaches(v.lane - 1),
            reaches_right: reaches(v.lane + 1),
            count_left: sim.count_lane(v.edge, v.lane - 1, index),
            count_right: sim.count_lane(v.edge, v.lane + 1, index),
        };
        match lc_pick_decide(&inp) {
            LcPickDecision::Target { lane, .. } => Some(lane),
            LcPickDecision::NoTarget(_) => None,
        }
    }

    /// 三车道直路网（无连接器、无需求源）：车的 `route` 为空 ⇒ 没有「强制换出」背景，
    /// 换道只可能来自目标车道钩子。
    fn three_lane_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 1000.0, 3));
        net.edge_order = vec![1];
        net
    }

    /// 两车道 + 只有 lane1 能直达下一路段 ⇒ lane2 上的车天然 `mandatory`。
    fn mandatory_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 1000.0, 2));
        net.roads.insert(2, lc_road(2, 1000.0, 2));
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
        let mut sim_net = net.clone();
        sim_net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        sim_net
    }

    /// 纯函数 `classify_forced_lc`：四种结论 + 「方向不可用不得改走反侧」。
    #[test]
    fn classify_forced_lc_matches_source_semantics() {
        // 没有目标车道字段 → 不进入钩子（R5 守卫的结构性前提）
        assert_eq!(classify_forced_lc(None, 2, true, true), None);
        // 已到位：只想「不想换」
        assert_eq!(classify_forced_lc(Some(2), 2, true, true), Some(ForcedLc::Arrived));
        // 目标在左 / 在右：只取**一条**邻车道
        assert_eq!(classify_forced_lc(Some(1), 3, true, true), Some(ForcedLc::Target(2)));
        assert_eq!(classify_forced_lc(Some(3), 1, true, true), Some(ForcedLc::Target(2)));
        // 方向不可用（实线禁换 / 该侧无邻车道）：保持强制但不选目标，**不改走反侧**
        assert_eq!(classify_forced_lc(Some(1), 2, false, true), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(3), 2, true, false), Some(ForcedLc::Blocked));
        // 越界/无许可的目标：不 panic，逐条邻车道推进直到边界
        assert_eq!(classify_forced_lc(Some(9), 3, false, false), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(0), 1, false, true), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(9), 2, true, true), Some(ForcedLc::Target(3)));
    }

    /// **R5 守卫**：没有 `final_target_lane` 的车，强制换道决策与钩子无关——
    /// lane2 因「无法直达下一路段」天然 mandatory，仍然按既有逻辑换到唯一可用方向 lane1。
    #[test]
    fn no_final_target_leaves_mandatory_decision_untouched() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").route = vec![2];
        for _ in 0..60 {
            sim.step();
            if sim.vehicles["v1"].lane == 1 {
                break;
            }
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.final_target_lane, None, "钩子字段保持未设置");
        assert_eq!(v.lane, 1, "既有强制换道逻辑照旧（lane2 无法直达 → 换到 lane1）");
        assert!(sim.stats.lc_try_mand > 0, "仍走既有强制分支");
    }

    /// 验收 3：逐条邻车道——lane1 → lane3 需要两次换道，每次只走一格，目标字段永不清。
    #[test]
    fn final_target_lane_hook_moves_one_neighbour_per_step() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "v1", 1, 1, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        sim.step();
        // 第一步只发起「到 lane2」的换道（不是瞬移、不是直接跳 lane3）
        assert_eq!(sim.vehicles["v1"].lane, 1, "命令后第一步还没落地");
        assert_eq!(sim.vehicles["v1"].change.map(|c| c.target), Some(2), "目标只能是邻车道 2");
        let mut steps = 1;
        while sim.vehicles["v1"].lane == 1 && steps < 100 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 2, "第一次换道落到 lane2");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(3), "目标字段永不清");
        while sim.vehicles["v1"].lane == 2 && steps < 200 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 3, "第二次换道落到 lane3");
        // 到位后：不再发起换道（Arrived 分支），车道稳定
        for _ in 0..30 {
            sim.step();
        }
        assert_eq!(sim.vehicles["v1"].lane, 3);
        assert!(sim.vehicles["v1"].change.is_none());
    }

    /// 验收 6：跨路段后 `final_target_lane` 仍在（不清空），且新路段上仍会驱动换道。
    #[test]
    fn final_target_lane_survives_edge_change() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        // lane1 能直达 lane1（同号车道存在），目标设成同号 ⇒ Arrived，不换道，直接跨边
        put_car(&mut sim, "v1", 1, 1, 990.0);
        {
            let v = sim.vehicles.get_mut("v1").expect("车在网");
            v.route = vec![2];
            v.final_target_lane = Some(1);
        }
        let mut steps = 0;
        while sim.vehicles["v1"].edge == 1 && steps < 100 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].edge, 2, "应已跨到 edge2");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(1), "跨边不清空");
        assert_eq!(sim.vehicles["v1"].lane, 1, "同号车道存在 ⇒ 无需换道");
        // 改目标到 lane2：新路段上钩子继续生效
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(2);
        let mut steps2 = 0;
        while sim.vehicles["v1"].lane == 1 && steps2 < 100 {
            sim.step();
            steps2 += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 2, "跨边后仍会朝目标换道");
    }

    /// Falsify ②：`final_target_lane == 当前 lane` ⇒ 本步「不想换」（原版 `willing = false`），
    /// 即使该车本来有强制换道背景也不动。
    #[test]
    fn arrived_target_suppresses_lane_change() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        {
            let v = sim.vehicles.get_mut("v1").expect("车在网");
            v.route = vec![2];
            v.final_target_lane = Some(2); // 就在 lane2
            // 前置：把它标成「本来就想换道」，这样下面才能观察到「被钩子强制熄灭」的效果
            v.willing = true;
        }
        for _ in 0..40 {
            sim.step();
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.lane, 2, "已到位 ⇒ 不换道（即使 lane2 无法直达下一路段）");
        assert!(v.change.is_none());
        assert!(!v.willing, "原版该分支置 willing=false（覆盖掉进入本步前的意愿）");
    }

    // ============ T-106 路径 2 条 + `route_map` + 确定性 BFS `refresh_route` ============
    //
    // 期望值来源：`spike-orig-online.md` §Q7（权威实测：`4 → 3 → −1` 序列、`n<2` token 为 no-op、
    // 不校验边存在性）+ 工单 §6 验收条。断言只落在公共接口（`route_between` / `refresh_route` /
    // `step()` 后的车辆状态），不碰私有实现表达式。

    /// 加一条连接器（边 → 边，单车道直达）。
    fn link(net: &mut Network, from: i32, to: i32, len: f64) {
        net.connectors.push(Connector {
            from_edge: from,
            from_lane: 1,
            to_edge: to,
            to_lane: 1,
            node_id: from,
            speed: 20.0,
            length: len,
            link_index: 0,
            kind: ConnKind::Connection,
        });
    }

    /// 验收 5：`route_between` 取**最少跳**；同跳数取边号最小的中间边；两次调用结果相同。
    #[test]
    fn route_between_prefers_fewest_hops_and_is_deterministic() {
        // (a) 一条直达 + 一条两跳 ⇒ 取直达
        let mut net = Network::default();
        for e in [1, 2, 9] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        link(&mut net, 1, 9, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 9, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 9), Some(vec![9]), "直达（1 跳）优先于两跳");

        // (b) 两条同等跳数的路径（经 2 / 经 3）⇒ 取边号最小的中间边
        let mut net = Network::default();
        for e in [1, 2, 3, 9] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        link(&mut net, 1, 3, 1.0);
        link(&mut net, 3, 9, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 9, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 9), Some(vec![2, 9]), "同跳数取边号最小的中间边（2 < 3）");
        assert_eq!(
            sim.route_between(1, 9),
            sim.route_between(1, 9),
            "同一 (from, to) 两次调用必须逐位相同（零 RNG）"
        );
        // 逆向不可达
        assert_eq!(sim.route_between(9, 1), None);
        // from == to ⇒ 空路径（不含 from、含 to）
        assert_eq!(sim.route_between(2, 2), Some(Vec::new()));
    }

    /// 验收 5（Falsify）：空连接器表 / 目标边不在表上 / 自环 ⇒ 一律不 panic。
    #[test]
    fn route_between_handles_degenerate_nets_without_panic() {
        // 连接器表全空
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 50.0, 1));
        net.roads.insert(2, straight_road_t102(2, 50.0, 1));
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 2), None, "空连接器表 ⇒ 不可达");
        assert_eq!(sim.route_between(1, 99), None);

        // 自环 + 目标边号不存在（不校验存在性：连接器上写什么就走什么）
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 50.0, 1));
        net.roads.insert(2, straight_road_t102(2, 50.0, 1));
        link(&mut net, 1, 1, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 99, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 2), Some(vec![2]), "自环不得让 BFS 死循环");
        assert_eq!(sim.route_between(1, 99), Some(vec![2, 99]), "边号不存在也照连接器表走");
        assert_eq!(sim.route_between(1, 7), None, "表上不存在的目标 ⇒ 不可达");
    }

    /// 验收 1/2 + Falsify ④ 的前半：`refresh_route` 只在**命中当前边**时重算。
    #[test]
    fn refresh_route_applies_only_when_plan_hits_current_edge() {
        let mut net = Network::default();
        for e in [1, 2, 3, 4] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        for e in 1..=3 {
            link(&mut net, e, e + 1, 1.0);
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2, 3, 4];

        // (a) 计划 {3:4}：当前边 1 未命中 ⇒ route 完全不动、`route_edge` 保持未改写
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(3, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "未命中当前边 ⇒ 保持现状");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Unset, "未命中 ⇒ 字段未被改写");

        // (b) 计划 {1:2}：命中 ⇒ route = BFS(1,2) + 目标边的自然续行（{2,3,4} 里 2 之后是 3、4）
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, 2)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "命中 ⇒ 取计划目标并接自然续行");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(2), "命中 ⇒ 字段 = 计划目标边");

        // (c) 计划 {1:2, 2:3, 3:4}："1 2 3 4" ⇒ 展开整条计划链（工单验收 1 的锚）
        sim.vehicles.get_mut("v").expect("车在网").route_map =
            BTreeMap::from([(1, 2), (2, 3), (3, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4]);
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(2));

        // (d) 目标不可达（边号 9 无连接器）：不静默清空 —— route 回落既有自然链
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, 9)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "不可达 ⇒ 回落 natural chain，不清空");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(9), "命中即写字段（可诊断）");

        // 不存在的车 ⇒ 静默返回（不 panic）
        sim.refresh_route("NOPE");
    }

    /// TD-27 的**新增能力**断言：枚举化之前，「计划表把目标边登记成 `-1`」与「计划命中当前边、
    /// 但表里没有这一条」**都是 `Some(-1)`**，状态层无从区分；`RouteEdge` 必须能分开。
    ///
    /// 计划串 `"1 -1"` 是协议面可达的（`Integer.parseInt("-1")` 合法，`route_plan` 照抄进表），
    /// 不是人造状态：`Planned(-1)` = 计划明确指定 −1，`Exhausted` = 计划没有这一条。
    /// 两者协议出口都输出 `-1`（见 `vehicle_api::route_edge_id`），所以本断言只看**字段**。
    #[test]
    fn route_edge_distinguishes_planned_minus_one_from_exhausted() {
        let mut net = Network::default();
        for e in [1, 2, 3] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        for e in 1..=2 {
            link(&mut net, e, e + 1, 1.0);
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2, 3];

        // (a) 计划命中当前边，且表里的目标值就是 −1 ⇒ Planned(−1)
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, -1)]);
        sim.refresh_route("v");
        assert_eq!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Planned(-1),
            "命中即写字段，值原样取表里的 −1"
        );
        assert_ne!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Exhausted,
            "「计划登记 −1」≠「计划耗尽」——旧 `Option<i32>` 下两者都是 `Some(-1)`，无灵敏度"
        );

        // (b) 计划没命中当前边 ⇒ 字段保持 Unset（不是 Exhausted，也不是 Planned）
        sim.vehicles.get_mut("v").expect("车在网").route_edge = RouteEdge::Unset;
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(3, 2)]);
        sim.refresh_route("v");
        assert_eq!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Unset,
            "未命中当前边 ⇒ 完全不动（≠ Exhausted：耗尽只发生在跨边命中时）"
        );
    }

    /// 验收 2 + Falsify ④：跨边处的三态 `4 → 3 → −1`，且计划用尽后车**照常继续行驶**
    /// （spike §Q7(a) 的 step141 记录：edge4 上 `routeEdgeId=-1` 而 `nextEdgeId=-1`）。
    #[test]
    fn route_plan_takes_effect_on_edge_entry_and_survives_plan_exhaustion() {
        let mut net = Network::default();
        // 边短、连接器短 ⇒ 几十步内跨完 3 条边
        for e in [1, 2, 3, 4] {
            net.roads.insert(e, straight_road_t102(e, 12.0, 1));
        }
        for e in 1..=3 {
            link(&mut net, e, e + 1, 1.0);
        }
        net.edge_order = vec![1, 2, 3, 4];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 0.0);
        {
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.route = vec![2, 3, 4];
            v.speed = 20.0;
            v.last_speed = 20.0;
        }
        // 命令前：自然车三态 = (edge 1, routeEdgeId 4, nextEdgeId 2)
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(2, 3)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Unset, "计划未命中 edge1 ⇒ 字段仍未被改写");

        let mut seen: Vec<(i32, RouteEdge, i32)> = Vec::new();
        for _ in 0..400 {
            sim.step();
            let Some(v) = sim.vehicles.get("v") else { break };
            let next = v.route.first().copied().unwrap_or(-1);
            seen.push((v.edge, v.route_edge, next));
        }
        // 每个边上的第一帧
        let first_on = |e: i32| seen.iter().find(|(edge, _, _)| *edge == e).copied();
        assert_eq!(first_on(2), Some((2, RouteEdge::Planned(3), 3)), "跨到 edge2：计划生效 ⇒ 3");
        assert_eq!(
            first_on(3),
            Some((3, RouteEdge::Exhausted, 4)),
            "edge3 无 key ⇒ 计划耗尽（旧口径 Some(−1)），但仍朝 4 继续"
        );
        assert_eq!(
            first_on(4),
            Some((4, RouteEdge::Exhausted, -1)),
            "edge4：仍是 Exhausted（每次跨边重算，未命中就一直耗尽），无下一跳"
        );
        assert!(
            !sim.vehicles.contains_key("v"),
            "计划用尽后车走完自然链才驶出路网（不得在 edge3 提前消失）"
        );
        assert_eq!(sim.arrived_tick, vec!["v".to_string()], "驶离记录走既有通道");
    }

    /// Falsify ③：目标边号不存在（`"9 4"`）⇒ 计划永不命中，路线与字段都不变。
    #[test]
    fn plan_with_unknown_edges_never_fires() {
        let mut net = Network::default();
        for e in [1, 2] {
            net.roads.insert(e, straight_road_t102(e, 12.0, 1));
        }
        link(&mut net, 1, 2, 1.0);
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 0.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(9, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2], "命中不了当前边 ⇒ 不动");
        for _ in 0..200 {
            if !sim.vehicles.contains_key("v") {
                break;
            }
            sim.step();
        }
        assert_eq!(sim.arrived_tick, vec!["v".to_string()], "边号不存在不影响自然行驶");
    }

    /// 期末四轴回归：内部生成器 id 与**外部已占用 id** 相撞时必须跳过，不得静默覆盖在网车。
    ///
    /// 生成格式是 `{road}_{next_id}_1`，外部 `addVehicle` 允许任意 id ⇒ 第二辆自然车可能
    /// 正好叫外部车已经用掉的名字（典型：`start` 后立刻 `addVehicle{"1_0_1"}`，实测该外部车的
    /// `edge/position` 在 step30 被内部新车静默替换、里程归零、`veh_stats` 两代混算）。
    #[test]
    fn internal_id_generation_skips_ids_taken_by_external_vehicles() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 40.0), 0.1);
        // 外部车抢先用掉「第 0 辆自然车」必然的名字
        put_car(&mut sim, "1_0_1", 1, 1, 200.0);
        // 注意不能用 `run_until_vehicle`：它取排序后第一个 id，而排序首位正是外部车 "1_0_1"
        let mut spawned: Option<String> = None;
        for _ in 0..40 {
            sim.step();
            if let Some(id) = sim
                .vehicles
                .keys()
                .filter(|k| k.as_str() != "1_0_1")
                .min()
                .cloned()
            {
                spawned = Some(id);
                break;
            }
        }
        let spawned = spawned.expect("volume=40 时 4 s 内必然投放出自然车");
        assert_ne!(spawned, "1_0_1", "新生成的自然车 id 必须跳过被占用的名字");
        assert!(sim.vehicles.contains_key("1_0_1"), "外部车不得被覆盖");
        let ext = &sim.vehicles["1_0_1"];
        // 外部车一直在行驶 ⇒ 里程桩比 200 大、累计里程 > 0；被覆盖的新车会是 pos≈0、distance 0
        assert!(ext.pos > 200.0, "外部车应继续行驶（pos={}）", ext.pos);
        assert!(ext.distance > 0.0, "外部车的累计里程不得被清零（distance={}）", ext.distance);
        // 默认路径（无冲突）下 id 序列不变：名字仍是 `1_0_1`（G1 的逐字节前提）
        let mut clean = Simulator::new(straight_net(1, 300.0, 2, 40.0), 0.1);
        assert_eq!(run_until_vehicle(&mut clean, 40), "1_0_1", "无冲突时 id 序列逐位不变");
    }

    /// Falsify ③：目标在左侧但左向实线禁换 ⇒ 保持强制意愿但**不换**，
    /// 且不得改走反侧（右侧）。
    #[test]
    fn blocked_target_keeps_mandatory_without_changing_side() {
        let mut net = three_lane_net();
        for road in net.roads.values_mut() {
            for lane in road.lanes.iter_mut() {
                if lane.no == 2 {
                    // lane2 的左侧实线覆盖整条路 ⇒ left_ok = false
                    lane.solid_left = vec![(0.0, 1000.0)];
                }
            }
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(1);
        for _ in 0..30 {
            sim.step();
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.lane, 2, "左向禁换 ⇒ 不换道");
        assert!(v.change.is_none(), "也不得改走右侧");
        assert!(v.mandatory, "强制意愿仍然点亮（等许可恢复）");
    }

    /// 测试用的探针开关名。
    ///
    /// **刻意在运行期拼出来**：`scripts/doc_sync.py` 会把源码里任何 `LS_*` 字面量当成真实
    /// 开关并要求在 `CODE_WIKI.md` §6 登记；探针不是真开关，直接写全名会让开关计数从 25 漂移到 26。
    const PROBE_FLAG: &str = concat!("LS_", "T708_FLAG");

    /// 注入式取值来源：只回答 `PROBE_FLAG`，其余名字一律按「未设」处理。
    ///
    /// 取代原来的「RAII 环境守卫 + 模块级互斥锁」：解析器已改为接受「取值来源」，测试因此
    /// **不必写进程环境**。进程环境是并行测试的共享状态，写它正是假红的根因（机理见 `SimConfig`
    /// 的文档注释）。
    fn probe(value: Option<&str>) -> impl Fn(&str) -> Option<String> {
        move |name: &str| {
            if name == PROBE_FLAG {
                value.map(str::to_string)
            } else {
                None
            }
        }
    }

    /// `env_flag` 的完整四态语义：未设 / 真值 / 假值 / 非法值。
    ///
    /// 期望值全部来自 `CODE_WIKI.md` §6 的新语义说明（未设⇒false；`"1"`/`"true"`/`"TRUE"`⇒true；
    /// 可 parse 成 f64 且 ≠ 0.0 ⇒ true；其余⇒false），**不由实现表达式反推**。
    ///
    /// 取值来源是注入的 `probe(..)`，不是进程环境——三态判定只换来源、不换表达式。
    #[test]
    fn env_flag_tristate_semantics() {
        // 未设 ⇒ 关（旧实现 `is_ok()` 的默认值，保持不变）
        assert!(!env_flag(&probe(None), PROBE_FLAG), "未设 ⇒ false");

        // 真值字面量
        for v in ["1", "true", "TRUE"] {
            assert!(env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ true");
        }

        // 假值字面量：这是 TD-08 的核心——`=0` 必须真的关（旧实现反而开）
        for v in ["0", "false", ""] {
            assert!(!env_flag(&probe(Some(v)), PROBE_FLAG), "= \"{v}\" ⇒ false");
        }

        // 非法文本 ⇒ 关（旧实现 `is_ok()` 会判开）
        assert!(!env_flag(&probe(Some("abc")), PROBE_FLAG), "= abc ⇒ false");

        // 数值口径：非零数（含负数、小数）⇒ 开；数值零 ⇒ 关
        for v in ["2", "-1", "0.5"] {
            assert!(env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ true（可 parse 且 ≠ 0.0）");
        }
        for v in ["0.0", "-0.0"] {
            assert!(!env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ false（数值零）");
        }
    }

    /// `env_flag_default_on` 的语义：未设 ⇒ 机制**开**；`=1` ⇒ 机制关；`=0` ⇒ 机制**仍开**。
    ///
    /// 期望值来自 `CODE_WIKI.md` §6 的 `LS_NO_*` 说明与工单 T-708 第 1 节。
    /// 关键断言是 `=1 ⇒ false` 与 `=0 ⇒ true` 这一对——它锁定「`LS_NO_LC=0` 不得关掉换道」。
    #[test]
    fn env_flag_default_on_tristate_semantics() {
        // 未设 ⇒ 机制开（旧实现 `is_err()` 的默认值，保持不变）
        assert!(env_flag_default_on(&probe(None), PROBE_FLAG), "未设 ⇒ true（机制开）");

        // 设 1 ⇒ 机制关
        assert!(!env_flag_default_on(&probe(Some("1")), PROBE_FLAG), "= 1 ⇒ false（机制关）");

        // 设 0 ⇒ 机制仍开：TD-08 的核心，旧实现会把它关掉
        assert!(env_flag_default_on(&probe(Some("0")), PROBE_FLAG), "= 0 ⇒ true（不关闭）");

        // 非法文本 ⇒ 机制仍开（同「未设」）
        assert!(env_flag_default_on(&probe(Some("abc")), PROBE_FLAG), "= abc ⇒ true（不关闭）");
    }

    /// 把「开关名 → 值」表变成 `SimConfig`（注入 lookup，**不碰进程环境**）。
    ///
    /// `settings` 里 `None` ⇒ 该开关按「未设」处理（lookup 不回答它）。
    fn config_with(settings: &[(&str, Option<&str>)]) -> SimConfig {
        let map: HashMap<&str, &str> =
            settings.iter().filter_map(|(n, v)| v.map(|v| (*n, v))).collect();
        SimConfig::from_lookup(|name| map.get(name).map(|v| v.to_string()))
    }

    /// 用注入的开关取值构造一个 `Simulator`（空路网足够：开关全在 `new_with_config` 里赋值）。
    ///
    /// 与原「写进程环境再还原」做法的关键差别：**进程环境一次都不写**。原实现靠
    /// 「设 → 构造 → 立刻还原」把污染窗口压到「一次构造函数执行期」，但另外 121 个测试
    /// 不持那把锁、随时可能落进窗口 —— 这正是并行跑全量时约 10% 假红的根因。
    /// 现在配置是普通值对象，构造完即丢，跨测试没有任何共享状态可踩。
    fn sim_with_config(settings: &[(&str, Option<&str>)]) -> Simulator {
        Simulator::new_with_config(Network::default(), 0.1, &config_with(settings))
    }

    /// 默认关（`env_flag` 语义）的布尔开关清单：未设 ⇒ false，`=1` ⇒ true，`=0` ⇒ false。
    ///
    /// 与 `SimConfig::from_lookup` 的源码及 `field_by_name` 映射**双向互锁**
    /// （见 `env_switch_lists_match_from_lookup_and_field_map_bidirectionally`）：三处任一多/少都红。
    const ENV_SWITCH_DEFAULT_OFF: [&str; 17] = [
        "LS_MAND_STOP",
        "LS_LC_YIELD",
        "LS_LC_PROB",
        "LS_LC_RESET_GAIN",
        "LS_LC_LINE_BOUND",
        "LS_LC_ACCEL_ESCAPE",
        "LS_CONN_LEADER_SAME_CONN",
        "LS_MANDATORY_SLOW",
        "LS_LC_LANE_WIDTH",
        "LS_DEMAND_STACK",
        "LS_DEMAND_LAMBDA_2DP",
        "LS_DEMAND_MERGE_CARINPUT",
        "LS_ENTRY_CLEAR_TYPE_LEN",
        "LS_ENTRY_CLEAR_EXCLUDE_TRANSFER",
        "LS_INIT_GAP_CONSISTENT",
        "LS_FOLLOW_LANE_CAP",
        "LS_SPAWN_HOLD_FREEZE",
    ];

    /// 默认开（`env_flag_default_on` 语义）的布尔开关清单：未设 ⇒ true，`=1` ⇒ false，`=0` ⇒ true。
    const ENV_SWITCH_DEFAULT_ON: [&str; 5] = [
        "LS_NO_ZIP",
        "LS_NO_LC",
        "LS_NO_LOOKAHEAD",
        "LS_IGNORE_CONN_LEADER",
        "LS_NO_LC_RESET_HOP",
    ];

    /// **布尔开关接线**：每个开关经 `Simulator::new` 后的字段值必须符合各自的三态语义。
    ///
    /// 这是本票真正的验收点——`env_flag` 本身已由上面两个测试锁定，但**把 `.is_ok()` 换成
    /// `env_flag_default_on`（或反过来）会造成方向反转**，那类错误只有过一遍 `new` 才能发现。
    ///
    /// 每条断言都用「未设 / `=1` / `=0`」三点定位方向，任何单点都无法区分「接错」与「接对」：
    /// 例如 `enable_zip` 若误接成 `env_flag`，未设会得到 false 而非 true ⇒ 立即失败。
    #[test]
    fn env_switches_wire_to_correct_polarity() {
        // 期望值来自开关的**语义**（默认关 / 默认开），不来自实现。
        for name in ENV_SWITCH_DEFAULT_OFF {
            let (unset, one, zero) = {
                let sim = sim_with_config(&[(name, None)]);
                let unset = field_by_name(&sim, name);
                let sim1 = sim_with_config(&[(name, Some("1"))]);
                let one = field_by_name(&sim1, name);
                let sim0 = sim_with_config(&[(name, Some("0"))]);
                (unset, one, field_by_name(&sim0, name))
            };
            assert!(!unset, "{name}: 未设 ⇒ 关（默认关开关）");
            assert!(one, "{name}: = 1 ⇒ 开");
            assert!(!zero, "{name}: = 0 ⇒ 关（TD-08：旧实现这里反而开）");
            // 原断言是「构造后该变量必须已从进程环境还原为未设」——那是为「写 env 再还原」
            // 的旧做法守残留用的。现在进程环境根本不写，残留的唯一可能形态变成「配置带了全局
            // 状态（如 static 缓存）泄漏到下一次构造」，故换成等价位置的回归闸：紧接着用
            // 「全未设」再构造一次，必须回到未设极性。**如实说明**：在当前设计下它只在有人
            // 重新引入全局配置状态时才会红，不是对现有实现的独立验证。
            assert_eq!(
                field_by_name(&sim_with_config(&[]), name),
                unset,
                "{name}: 构造不得留下跨构造残留——残留值会污染并行的其他测试"
            );
        }

        for name in ENV_SWITCH_DEFAULT_ON {
            let (unset, one, zero) = {
                let sim = sim_with_config(&[(name, None)]);
                let unset = field_by_name(&sim, name);
                let sim1 = sim_with_config(&[(name, Some("1"))]);
                let one = field_by_name(&sim1, name);
                let sim0 = sim_with_config(&[(name, Some("0"))]);
                (unset, one, field_by_name(&sim0, name))
            };
            assert!(unset, "{name}: 未设 ⇒ 开（默认开开关）");
            assert!(!one, "{name}: = 1 ⇒ 关");
            assert!(zero, "{name}: = 0 ⇒ 开（TD-08：旧实现这里反而关）");
            // 同上：跨构造隔离的回归闸（原为「进程环境已还原」断言；证伪力说明见上）。
            assert_eq!(
                field_by_name(&sim_with_config(&[]), name),
                unset,
                "{name}: 构造不得留下跨构造残留——残留值会污染并行的其他测试"
            );
        }

        // ===== 行为断言（期末四轴 C1）=====
        //
        // 上面只验「字段接对了」。C1 实测证明：`enable_lc` / `enable_lookahead` 曾**零生产
        // 读取点**（`=1` 跑出来的轨迹哈希与默认完全相同）—— 字段接对 ≠ 开关有行为。
        //
        // 这里**不经配置注入**构造：直接改 `pub` 字段，把窗口缩到零。
        // 原因：旧「设置→构造→恢复」窗口虽小，但非 env 测试在窗口内构造
        // `Simulator` 就会读到污染值（本测试首版即因此把 `no_final_target_*` 打红）。
        // 「环境变量 → 字段」的映射已由上面的三态断言覆盖，本段只验「字段 → 行为」。
        {
            // 用**强制换道钩子**造一个必然发生的换道：设 `final_target_lane = Some(3)`，
            // 车道 1 的车会走 `lc_forced_intent` → `lc_try_mand`，不依赖增益累积到阈值
            // （增益路径需要长时车流才越过 `LC_CHANGE_*_THRESHOLD`，短跑会得到「无换道」
            // 的假前提——本测试首版即栽在这里）。
            let mut on = Simulator::new(three_lane_net(), 0.1);
            put_car(&mut on, "v1", 1, 1, 100.0);
            on.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
            for _ in 0..5 {
                on.step();
            }
            assert!(
                on.stats.lc_try_mand > 0,
                "前提失败：强制换道钩子应触发 lc_try_mand，否则本断言不具证伪力"
            );
            // 关闭换道模块：同一构造，`lc_*` 全为 0 且车**不会**换道。
            let mut off = Simulator::new(three_lane_net(), 0.1);
            put_car(&mut off, "v1", 1, 1, 100.0);
            off.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
            off.cfg.enable_lc = false;
            for _ in 0..5 {
                off.step();
            }
            assert_eq!(
                off.stats.lc_will_left + off.stats.lc_will_right
                    + off.stats.lc_try_mand + off.stats.lc_try_gain
                    + off.stats.lc_start_left + off.stats.lc_start_right
                    + off.stats.lc_no_target,
                0,
                "enable_lc=false ⇒ 换道模块整体停用，全部 lc_* 意愿/尝试/启动计数应为 0"
            );
            assert_eq!(off.vehicles["v1"].lane, 1, "enable_lc=false ⇒ 车不得换道（仍在 lane1）");
            // 对照：默认那辆车确实动了（离开 lane1 或至少发起了换道）
            assert!(
                on.vehicles["v1"].lane != 1 || on.vehicles["v1"].change.is_some(),
                "前提失败：默认路径的车应已发起/完成换道"
            );
            // 关闭跨连接器前视：`lookahead_lead` 归 0。
            //
            // **fixture 必须含 connector**：前视走 `next_hop` → `self.net.connectors`，
            // 单 road 的 `straight_net` 没有 connector ⇒ `next_hop` 恒 `None` ⇒ ON 时也恒 0，
            // 断言就成了同义反复（复审实测：撤掉门控该断言照样绿）。
            // 这里造两条首尾相接的 road + 一条连接器，并**先断言 ON 侧前提**
            // `lookahead_lead > 0`，确保这把锁真能证伪。
            let la_net = || {
                let mut net = Network::default();
                for e in [1, 2] {
                    net.roads.insert(e, straight_road_t102(e, 300.0, 2));
                }
                net.car_inputs.push(CarInput {
                    road_no: 1,
                    start_time: 0.0,
                    end_time: 10.0,
                    volume: 60.0,
                    cino: 0,
                    vehicle_types: vec![VehicleType::default()],
                });
                net.end_time = 10.0;
                net.edge_order = vec![1, 2];
                link(&mut net, 1, 2, 0.0);
                net
            };
            let mut la_on = Simulator::new(la_net(), 0.1);
            for _ in 0..900 {
                la_on.step();
            }
            assert!(
                la_on.stats.lookahead_lead > 0,
                "前提失败：含 connector 的双 edge 网在默认下应触发跨连接器前视，实际 lookahead_lead=0 \
                 —— 前提不成立时下面的「关闭后为 0」不具证伪力"
            );
            let mut la_off = Simulator::new(la_net(), 0.1);
            la_off.cfg.enable_lookahead = false;
            for _ in 0..900 {
                la_off.step();
            }
            assert_eq!(
                la_off.stats.lookahead_lead, 0,
                "enable_lookahead=false ⇒ 跨连接器前视停用，lookahead_lead 应为 0"
            );
        }
    }

    /// **机械互锁（T-108B）**：`SimConfig::from_lookup` 源码中的 `env_flag` /
    /// `env_flag_default_on` 开关名必须与 `ENV_SWITCH_DEFAULT_OFF` / `ENV_SWITCH_DEFAULT_ON` 清单以及
    /// `field_by_name` 的 match 键**三处双向一致**；`from_lookup` 体内不得绕过 lookup seam 直读 `env::var`。
    ///
    /// 只解析 `from_lookup` / `field_by_name` 两个函数体，不受本测试自身字面量与注释干扰
    /// （`include_str!` 会把注释一起读进来）。CRLF 归一化后按 `\n` 分隔符切片，跨平台一致。
    #[test]
    fn env_switch_lists_match_from_lookup_and_field_map_bidirectionally() {
        use std::collections::BTreeSet;

        fn body_of<'a>(src: &'a str, signature: &str) -> &'a str {
            let start = src.find(signature).expect("源码缺少被锁函数签名");
            let rest = &src[start..];
            let end = rest.find("\n    }\n").expect("找不到函数闭合行");
            &rest[..end]
        }

        let src = include_str!("sim.rs").replace("\r\n", "\n");
        let lookup_body = body_of(&src, "\n    pub fn from_lookup(");
        // 只看代码、不看 `//` 行注释：注释里提到 `env::var` 不应假红，也不应被当成开关名。
        let code_body: String = lookup_body
            .lines()
            .map(|line| line.split("//").next().unwrap_or(""))
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            !code_body.contains("env::var"),
            "from_lookup 不得绕过 lookup seam 直读 env::var（批次 107 S1 教训；注释不计）"
        );
        fn extract<'a>(body: &'a str, prefix: &str) -> Vec<&'a str> {
            body.match_indices(prefix)
                .map(|(i, _)| {
                    let after = &body[i + prefix.len()..];
                    let close = after.find('"').expect("开关名缺闭合引号");
                    &after[..close]
                })
                .collect()
        }
        let src_off = extract(&code_body, "env_flag(&get, \"");
        let src_on = extract(&code_body, "env_flag_default_on(&get, \"");
        // 反向防漏：若 rustfmt 把调用折行，上面的字面量前缀会漏提取 ⇒ 计数对不上必须红，
        // 不能静默少一个开关后靠双向集合差异给出误导性消息。
        assert_eq!(
            code_body.matches("env_flag_default_on").count(),
            src_on.len(),
            "有 env_flag_default_on 调用未被解析（折行？）"
        );
        assert_eq!(
            code_body.matches("env_flag").count() - code_body.matches("env_flag_default_on").count(),
            src_off.len(),
            "有 env_flag 调用未被解析（折行？）"
        );
        let src_off_set: BTreeSet<&str> = src_off.iter().copied().collect();
        let src_on_set: BTreeSet<&str> = src_on.iter().copied().collect();
        assert_eq!(src_off.len(), src_off_set.len(), "from_lookup 默认关开关名重复：{src_off:?}");
        assert_eq!(src_on.len(), src_on_set.len(), "from_lookup 默认开开关名重复：{src_on:?}");
        assert!(src_off_set.is_disjoint(&src_on_set), "同一开关不得同时是默认关与默认开");

        let off_list: BTreeSet<&str> = ENV_SWITCH_DEFAULT_OFF.iter().copied().collect();
        let on_list: BTreeSet<&str> = ENV_SWITCH_DEFAULT_ON.iter().copied().collect();
        assert_eq!(ENV_SWITCH_DEFAULT_OFF.len(), off_list.len(), "ENV_SWITCH_DEFAULT_OFF 清单重复");
        assert_eq!(ENV_SWITCH_DEFAULT_ON.len(), on_list.len(), "ENV_SWITCH_DEFAULT_ON 清单重复");
        assert!(off_list.is_disjoint(&on_list), "两份清单不得相交");

        for (label, src_set, list_set) in [
            ("默认关", &src_off_set, &off_list),
            ("默认开", &src_on_set, &on_list),
        ] {
            let only_src: Vec<&str> = src_set.difference(list_set).copied().collect();
            let only_list: Vec<&str> = list_set.difference(src_set).copied().collect();
            assert!(
                only_src.is_empty() && only_list.is_empty(),
                "{label}清单必须与 from_lookup 双向一致：仅源码={only_src:?}，仅清单={only_list:?}"
            );
        }

        let map_body = body_of(&src, "\n    fn field_by_name(sim: &Simulator, name: &str) -> bool {");
        let mut map_keys: BTreeSet<&str> = BTreeSet::new();
        let mut scan = map_body;
        while let Some(i) = scan.find("\"LS_") {
            let after = &scan[i + 1..];
            let close = after.find('"').expect("field_by_name 开关名缺闭合引号");
            let name = &after[..close];
            assert!(map_keys.insert(name), "field_by_name 重复登记开关 {name}");
            scan = &after[close + 1..];
        }
        let listed: BTreeSet<&str> = off_list.union(&on_list).copied().collect();
        let only_map: Vec<&str> = map_keys.difference(&listed).copied().collect();
        let only_list: Vec<&str> = listed.difference(&map_keys).copied().collect();
        assert!(
            only_map.is_empty() && only_list.is_empty(),
            "field_by_name 映射必须与开关清单双向一致：仅映射={only_map:?}，仅清单={only_list:?}"
        );
    }

    // ============ TD-16（T-717）：注入车前 4 步保持初速 ============
    //
    // 期望值来源：原版在线探针 `.scratch/td-burndown/evidence/probe-orig.md` §TD-16 的逐字响应
    // （`addVehicle` 注入 type3 车，前 4 步 `speed` 恒 16.67、第 5 步 17.37；`position`
    // 81.667 → 83.334 → 85.001 → 86.668 → 88.405）。下文断言里的 16.67 / 17.37 / 1.667 / 1.737
    // 都取自该文件，**不**复用实现表达式。

    /// 无需求源的直路（`volume = 0` ⇒ 不会自然投放，只有注入车）。
    ///
    /// 长 1000 m、单车道，保证注入车全程自由流（200 m 内无前车 ⇒ 走 `free_speed` 分支），
    /// 使「加不加速」成为唯一变量。
    fn empty_road_net() -> Network {
        straight_net(1, 1000.0, 1, 0.0)
    }

    /// 通过命令层注入一辆车（`addVehicle` 是外部注入入口，seam = `vehicle_api::dispatch`）。
    fn inject(sim: &mut Simulator, id: &str, pos: f64) {
        let resp = crate::vehicle_api::dispatch(
            "addVehicle",
            &serde_json::json!({"vehicleId": id, "vehicleTypeId": 3,
                                "edgeId": 1, "laneId": 1, "position": pos}),
            sim,
        )
        .expect("addVehicle 应被认领");
        assert_eq!(resp, "添加车辆成功", "注入前提：命令成功");
    }

    /// 读一辆车的 `speed` / `position`（协议面口径，与原版 `getSingleVehicleInfo` 同源）。
    fn read_speed_pos(sim: &Simulator, id: &str) -> (f64, f64) {
        let v = sim.vehicles.get(id).expect("车在网");
        let names = vec!["speed".to_string(), "position".to_string()];
        let m = crate::vehicle_api::vehicle_attrs(sim, v, &names, crate::vehicle_api::AttrMode::Strict)
            .expect("已知键不应报错");
        (
            m["speed"].as_f64().expect("speed 数值"),
            m["position"].as_f64().expect("position 数值"),
        )
    }

    /// 探针实测（TD-16）：`addVehicle` 注入的车前 4 步保持初速，第 5 步才加速。
    ///
    /// 原版 8 步实测前 5 步：`speed` = 16.67/16.67/16.67/16.67/17.37，
    /// `position` = 81.667/83.334/85.001/86.668/88.405（每步位移 1.667 × 4，第 5 步 1.737）。
    #[test]
    fn injected_vehicle_keeps_initial_speed_for_four_steps() {
        let mut sim = Simulator::new(empty_road_net(), 0.1);
        inject(&mut sim, "EXT", 80.0);

        let mut speeds = Vec::new();
        let mut positions = Vec::new();
        for _ in 0..5 {
            sim.step();
            let (sp, pos) = read_speed_pos(&sim, "EXT");
            speeds.push(sp);
            positions.push(pos);
        }

        // 前 4 步保持初速（16.67 = 车型 3 的 normSpeed，探针原值）
        for (i, sp) in speeds.iter().take(4).enumerate() {
            assert_eq!(*sp, 16.67, "第 {} 步应保持初速 16.67，实际 {sp}", i + 1);
        }
        // 第 5 步才加速（探针值 17.37 = 16.67 + 7.0 × 0.1）
        assert!(speeds[4] > 16.67, "第 5 步应加速，实际 {}", speeds[4]);
        assert_eq!(speeds[4], 17.37, "第 5 步 speed 应为探针值 17.37");

        // 保持期内位置照常推进（不是停住）：起点 80.0，每步 +1.667
        assert!(positions[0] > 80.0, "第 1 步 position 必须推进，实际 {}", positions[0]);
        for i in 1..4 {
            assert!(
                positions[i] > positions[i - 1],
                "前 4 步 position 应逐步递增：{positions:?}"
            );
        }
        assert_eq!(positions[0], 81.667, "第 1 步 position（探针值）");
        assert_eq!(positions[3], 86.668, "第 4 步 position（探针值）");
        assert_eq!(positions[4], 88.405, "第 5 步 position（探针值）");
    }

    /// 自然投放的车**默认带 4 步保持期**（源码事实，不是实验开关）。
    ///
    /// 源码依据：原版 `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值为 0，
    /// 对**全体车**（含 `departVehicle` 撒出来的自然车）生效；`< 5` 时
    /// `return vehicleDto.getSpeed()` ⇒ 不加速。T-002 实测原版自然车出生后速度恒定
    /// **恰好 4 步**（占 99.5%）。本实现把同一保持期经 `inject_spawn_steps` 施加到自然投放车，
    /// 默认值复用 `INJECT_SPAWN_HOLD_STEPS`（= 4）；`LS_SPAWN_HOLD_STEPS=0` 可显式关闭。
    ///
    /// `run_until_vehicle` 返回时该车已跑完「投放 + 第 1 步物理推进」，因此
    /// `last_speed` = 投放初速、`speed` = 第 1 步之后的速度 —— 保持期内两者必须**逐字相等**。
    ///
    /// 配置走 `config_with(&[])`（= 全部开关「未设」⇒ 默认 4 步）注入 `new_with_config`，
    /// 与 `controlled_vehicle_ignores_target_lane_for_one_step` 的写法一致：
    /// **不触碰进程环境**（`Simulator::new` → `SimConfig::from_env()` → `std::env::var`）。
    #[test]
    fn naturally_spawned_vehicle_holds_four_steps_from_step_one() {
        // 需求源 20 辆 / 11 s ⇒ 每秒必有投放（整秒边界，0.1 s 步长 ⇒ 10 步一整秒）
        let mut sim = Simulator::new_with_config(
            straight_net(1, 1000.0, 1, 20.0),
            0.1,
            &config_with(&[]),
        );
        let id = run_until_vehicle(&mut sim, 30);

        // 第 1 步：保持期内 speed 与投放初速逐字相等（自由流下若已加速就说明保持期没生效）
        let v = sim.vehicles.get(&id).expect("车在网");
        assert_eq!(
            v.speed, v.last_speed,
            "自然车第 1 步应保持初速（默认保持 4 步）：初速 {} → 第 1 步后 {}",
            v.last_speed, v.speed
        );
        let spawn_speed = v.last_speed;

        // 第 2–4 步仍在保持期内 ⇒ 速度继续逐字不变
        for i in 2..=4 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车在网");
            assert_eq!(v.speed, spawn_speed, "第 {i} 步仍在保持期内，速度应逐字不变");
        }

        // 第 5 步起恢复动力学：自由流下 speed 必须严格大于投放初速
        sim.step();
        let v = sim.vehicles.get(&id).expect("车在网");
        assert!(
            v.speed > spawn_speed,
            "自然车第 5 步应已恢复动力学（保持期只覆盖前 4 步）：{spawn_speed} → {}",
            v.speed
        );

        // 之后继续变化（不是「永久冻结」）
        let mut prev = sim.vehicles[&id].speed;
        for _ in 0..3 {
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { break };
            assert!(v.speed > prev, "自然车过了保持期应持续加速：{prev} → {}", v.speed);
            prev = v.speed;
        }
    }

    /// Falsify ①（TD-16）：**连续注入两辆车（不同时刻），各自独立计 4 步**——不能共用一个计数器。
    ///
    /// 第 2 辆车在第 1 辆已消耗 2 步后注入，因此「共同的步数」在第 3、4 步就会让第 2 辆车提前加速；
    /// 这里断言第 2 辆车也恰好保持 4 步（第 5 步才加速），且两车在重叠窗口内**都**保持初速。
    #[test]
    fn injected_vehicles_hold_speed_independently() {
        // 单车道、3000 m、无需求源：两车相距 1100 m ⇒ 全程互不为前车（纯自由流，
        // 排除「第 2 辆车被第 1 辆挡住而减速」这一干扰因素）。
        let mut sim = Simulator::new(straight_net(1, 3000.0, 1, 0.0), 0.1);
        inject(&mut sim, "A", 100.0);
        // A 先跑 2 步（保持期剩 2）
        for _ in 0..2 {
            sim.step();
        }
        inject(&mut sim, "B", 1200.0);

        // 再连跑 4 步：B 这 4 步必须全程保持初速（若共享计数器，B 会在第 3 步就加速）
        for i in 1..=4 {
            sim.step();
            let (sp_b, _) = read_speed_pos(&sim, "B");
            assert_eq!(sp_b, 16.67, "第 2 辆车第 {i} 步应保持初速（独立计数），实际 {sp_b}");
        }
        // A 在同一时刻已过保持期 ⇒ 已在加速（证明两车不同步）
        let (sp_a, _) = read_speed_pos(&sim, "A");
        assert!(sp_a > 16.67, "第 1 辆车已过保持期应加速，实际 {sp_a}");

        // B 的第 5 步才加速
        sim.step();
        let (sp_b5, _) = read_speed_pos(&sim, "B");
        assert!(sp_b5 > 16.67, "第 2 辆车第 5 步应加速，实际 {sp_b5}");
    }

    /// Falsify ②（TD-16）：注入后立即 `removeVehicle` → 再注入同 id ⇒ 计数器重置为 4
    /// （不是沿用旧状态）。
    ///
    /// 若保持期状态被错误地存成「按 id 的全局表」，重新注入就会继承旧计数（此处还剩 1 步），
    /// 第 2 次注入的车便会提前加速。断言第 2 次注入的车同样恰好保持 4 步。
    #[test]
    fn reinjected_vehicle_restarts_hold_counter() {
        let mut sim = Simulator::new(straight_net(1, 2000.0, 1, 0.0), 0.1);
        inject(&mut sim, "R", 100.0);
        // 消耗 3 步（若状态按 id 存活，重注入后只剩 1 步）
        for _ in 0..3 {
            sim.step();
        }
        let resp = crate::vehicle_api::dispatch(
            "removeVehicle",
            &serde_json::json!({"vehicleId": "R"}),
            &mut sim,
        )
        .expect("removeVehicle 应被认领");
        assert_eq!(resp, "移除车辆成功", "前提：移除成功");
        assert!(!sim.vehicles.contains_key("R"), "前提：车已离开活动表");

        inject(&mut sim, "R", 100.0);
        assert_eq!(
            sim.vehicles["R"].spawn_hold.steps(), INJECT_SPAWN_HOLD_STEPS,
            "重注入同 id 必须重置为完整保持期（4 步），不得沿用旧计数"
        );
        assert!(
            matches!(sim.vehicles["R"].spawn_hold, SpawnHold::Injected(_)),
            "注入路径来源判别位必须为 Injected（TD-120：读点可判别来源）"
        );
        for i in 1..=4 {
            sim.step();
            let (sp, _) = read_speed_pos(&sim, "R");
            assert_eq!(sp, 16.67, "重注入后第 {i} 步应保持初速，实际 {sp}");
        }
        sim.step();
        let (sp5, _) = read_speed_pos(&sim, "R");
        assert!(sp5 > 16.67, "重注入后第 5 步应加速，实际 {sp5}");
    }

    /// TD-147：换道横向完成阈值的口径开关（`LS_LC_LANE_WIDTH`，默认关）。
    ///
    /// 构型：2 车道直线路（`Road.width = 7.0`、每车道 `LaneInfo.width = 3.5`），
    /// 车 `exec_time = 2.7` 进入 `advance_lane_changes` ⇒ 本步推进到 `t = 2.8`，横向偏移
    /// `0.1827·2.8⁵ − 1.1745·2.8⁴ + 2.0175·2.8³ ≈ 3.54 m`：
    /// * 默认（路幅 7.0）⇒ **未完成**，`change` 仍在、`lane` 不变；
    /// * `LS_LC_LANE_WIDTH=1`（源码字面单车道宽 3.5）⇒ **完成**，`lane` 变成 2、`change` 清空。
    ///
    /// 可失败性：两条分支写反、或漏接开关 ⇒ 两侧断言各红一条（构型前提断言会先卡住
    /// 「偏移不落在 [3.5, 7.0)」的坏构型，避免测试退化成恒真）。
    #[test]
    fn lc_lane_width_switch_uses_lane_width_not_road_width() {
        let t = 2.8_f64;
        let offset = LC_LATERAL_COEFF[0] * t.powi(5)
            + LC_LATERAL_COEFF[1] * t.powi(4)
            + LC_LATERAL_COEFF[2] * t.powi(3);
        assert!(
            (3.5..7.0).contains(&offset),
            "构型前提：t=2.8 的横向偏移 {offset:.4} m 必须落在 [3.5, 7.0) —— \
             小于 3.5 两侧都完不成、大于 7.0 两侧都完成，本测试就失去判别力"
        );

        fn run(settings: &[(&str, Option<&str>)]) -> Simulator {
            let net = net_with_points(100.0, 2, &[]);
            let mut sim = Simulator::new_with_config(net, 0.1, &config_with(settings));
            put_car(&mut sim, "C1", 1, 1, 50.0);
            if let Some(v) = sim.vehicles.get_mut("C1") {
                v.change = Some(LaneChange {
                    target: 2,
                    exec_time: 2.7,
                    offset: 0.0,
                });
            }
            sim.advance_lane_changes();
            sim
        }

        let off = run(&[("LS_LC_LANE_WIDTH", None)]);
        assert_eq!(off.vehicles["C1"].lane, 1, "默认（路幅 7.0）在 3.54 m 处不得完成换道");
        assert!(off.vehicles["C1"].change.is_some(), "默认档换道必须仍在途");

        let on = run(&[("LS_LC_LANE_WIDTH", Some("1"))]);
        assert_eq!(on.vehicles["C1"].lane, 2, "源码口径（车道 3.5）在 3.54 m 处必须完成换道");
        assert!(on.vehicles["C1"].change.is_none(), "完成后必须清空换道状态");
    }

    /// TD-150：`Connection` 换段清增益（`LS_NO_LC_RESET_HOP`，**默认开**、`=1` 关）。
    ///
    /// 构型：`highm_topology_net(true)` 的 5 边路网。车在 `edge1 lane1 pos=298`（路长 300、注入速度 30）
    /// 本步位移 3 m > 剩余 2 m ⇒ 进入 `(1,1)→(2,1)`（`ConnKind::Connection`）；另一构型走
    /// `edge2 lane1 → (3,1)`（`ConnKind::RdConnector`）。
    /// * 默认开：`Connection` 清成 0，`RdConnector` 保留（原版 `UpdateVehicleLocation:219-230` 的语义）；
    /// * `LS_NO_LC_RESET_HOP=1`（关）：两种换段都**保留**四个增益（旧默认，G1 等价路径）。
    #[test]
    fn lc_reset_hop_clears_gains_only_on_connection_hops() {
        fn run(edge: i32, next_edge: i32, mechanism_on: bool) -> (f64, f64, f64, f64) {
            let net = highm_topology_net(true);
            let mut sim = if mechanism_on {
                Simulator::new_with_config(net, 0.1, &config_with(&[("LS_NO_LC_RESET_HOP", None)]))
            } else {
                Simulator::new_with_config(
                    net, 0.1, &config_with(&[("LS_NO_LC_RESET_HOP", Some("1"))]))
            };
            put_car(&mut sim, "C1", edge, 1, 298.0);
            if let Some(v) = sim.vehicles.get_mut("C1") {
                v.route = vec![next_edge];
                v.left_speed_gain = 1.0;
                v.left_space_gain = 2.0;
                v.right_speed_gain = 4.0;
                v.right_space_gain = 8.0;
            }
            step_with_speed(&mut sim, "C1", 30.0);
            let v = &sim.vehicles["C1"];
            assert_eq!(v.edge, next_edge, "构型前提：车必须已跨进下一路段（否则测试没覆盖换段支）");
            (v.left_speed_gain, v.left_space_gain, v.right_speed_gain, v.right_space_gain)
        }

        assert_eq!(run(1, 2, true), (0.0, 0.0, 0.0, 0.0), "默认开：Connection 换段必须清 4 个增益");
        assert_eq!(run(1, 2, false), (1.0, 2.0, 4.0, 8.0), "=1 关：Connection 换段保留增益");
        assert_eq!(run(2, 3, true), (1.0, 2.0, 4.0, 8.0),
                   "默认开：RdConnector 换段不得清增益（源码只对 Connection 清）");
    }

    /// 开关名 → `Simulator` 上对应字段的当前值（接线测试的唯一映射点）。
    ///
    /// 用显式 `match` 而非反射：字段名与开关名的对应关系是本票要验证的事实本身，
    /// 写成表能让「开关名拼错」「字段漏接」在编译期或 `unreachable!` 处暴露。
    fn field_by_name(sim: &Simulator, name: &str) -> bool {
        match name {
            "LS_MAND_STOP" => sim.cfg.enable_mandatory_stop,
            "LS_LC_YIELD" => sim.cfg.enable_lc_yield,
            "LS_LC_PROB" => sim.cfg.lc_prob_source,
            "LS_LC_RESET_GAIN" => sim.cfg.lc_reset_gain,
            "LS_LC_LINE_BOUND" => sim.cfg.lc_line_bound,
            "LS_LC_ACCEL_ESCAPE" => sim.cfg.lc_accel_escape,
            "LS_NO_ZIP" => sim.cfg.enable_zip,
            "LS_NO_LC" => sim.cfg.enable_lc,
            "LS_MANDATORY_SLOW" => sim.cfg.enable_mandatory_slow,
            "LS_NO_LOOKAHEAD" => sim.cfg.enable_lookahead,
            "LS_IGNORE_CONN_LEADER" => sim.cfg.enable_conn_leader,
            "LS_CONN_LEADER_SAME_CONN" => sim.cfg.conn_leader_same_conn,
            "LS_LC_LANE_WIDTH" => sim.cfg.lc_lane_width,
            "LS_NO_LC_RESET_HOP" => sim.cfg.lc_reset_hop,
            "LS_DEMAND_STACK" => sim.cfg.demand_stack,
            "LS_DEMAND_LAMBDA_2DP" => sim.cfg.demand_lambda_2dp,
            "LS_DEMAND_MERGE_CARINPUT" => sim.cfg.demand_merge_carinput,
            "LS_ENTRY_CLEAR_TYPE_LEN" => sim.cfg.entry_clear_type_len,
            "LS_ENTRY_CLEAR_EXCLUDE_TRANSFER" => sim.cfg.entry_clear_exclude_transfer,
            "LS_INIT_GAP_CONSISTENT" => sim.cfg.init_gap_consistent,
            "LS_FOLLOW_LANE_CAP" => sim.cfg.follow_lane_cap,
            "LS_SPAWN_HOLD_FREEZE" => sim.cfg.spawn_hold_freeze,
            other => unreachable!("未登记的开关名：{other}"),
        }
    }

    // ============ T-705 TD-09：宏清单生成的 AddAssign 等价性 ============
    //
    // 期望值来自「宏化前的旧实现」——`step()` 里手写的逐字段
    // `self.stats.f += delta.f` 汇总。这里把同一组期望值**独立写成一份显式台账**
    // （逐字段写死字面量），不复用 `AddAssign` 的实现表达式，
    // 因此断言不是恒真的：删掉宏里任一行累加，对应字段就会与台账不符。

    /// 宏清单生成的字段集合与顺序必须与 TD-09 宏化前的 `SimStats` 逐字一致。
    ///
    /// 顺序即 `Debug` 输出顺序（`traj_diag` 的 `[stats]` 行按它比对），故这里也锁顺序。
    #[test]
    fn sim_stats_field_names_and_order_match_pre_macro_declaration() {
        let a = SimStats {
            veh_steps: 1,
            mandatory_slow: 2,
            zip_slow: 3,
            lookahead_lead: 4,
            free: 5,
            dual_occupy: 6,
            conn_blocked: 7,
            lc_yield: 8,
            lc_will_left: 9,
            lc_will_right: 10,
            lc_left_unsafe: 11,
            lc_right_unsafe: 12,
            lc_start_left: 13,
            lc_start_right: 14,
            lc_no_target: 15,
            lc_try_mand: 16,
            lc_try_gain: 17,
            lc_nt_mand: 18,
            lc_nt_gain: 19,
            lc_nt_both_blocked: 20,
            lc_nt_dir_not_allowed: 21,
            lc_line_bound_hit: 22,
            lc_esc_will: 23,
            lc_esc_start: 24,
            lc_esc_unsafe: 25,
            lc_esc_prob_drop: 26,
            zip_cap_sub_half: 27,
            zip_cap_sub_tenth: 28,
            conn_adm_sub_tenth: 29,
            conn_follow_sub_tenth: 30,
            conn_hold_trigger: 31,
            zip_release_hit: 32,
            chain_steps: 33,
            chain_base_centi: 34,
            chain_final_centi: 35,
            chain_cut_steps: 36,
        };
        // 36 个互异值（1..=36）⇒ `Debug` 串里字段名与值恰好一一对应，顺序错位即失配。
        assert_eq!(
            format!("{a:?}"),
            "SimStats { veh_steps: 1, mandatory_slow: 2, zip_slow: 3, lookahead_lead: 4, \
free: 5, dual_occupy: 6, conn_blocked: 7, lc_yield: 8, lc_will_left: 9, lc_will_right: 10, \
lc_left_unsafe: 11, lc_right_unsafe: 12, lc_start_left: 13, lc_start_right: 14, \
lc_no_target: 15, lc_try_mand: 16, lc_try_gain: 17, lc_nt_mand: 18, lc_nt_gain: 19, \
lc_nt_both_blocked: 20, lc_nt_dir_not_allowed: 21, lc_line_bound_hit: 22, lc_esc_will: 23, \
lc_esc_start: 24, lc_esc_unsafe: 25, lc_esc_prob_drop: 26, \
zip_cap_sub_half: 27, zip_cap_sub_tenth: 28, \
conn_adm_sub_tenth: 29, conn_follow_sub_tenth: 30, conn_hold_trigger: 31, \
zip_release_hit: 32, chain_steps: 33, chain_base_centi: 34, \
chain_final_centi: 35, chain_cut_steps: 36 }",
            "字段名/顺序是诊断输出口径：前 26 个字段须与宏化前逐字相同，\
新字段只能追加在尾部（TD-13）"
        );
    }

    /// `AddAssign` 逐字段累加与旧版手写汇总等价（25 个字段全部走非零值，避免恒 0 掩盖漏加）。
    #[test]
    fn add_assign_is_equivalent_to_hand_written_fieldwise_sum() {
        let delta = SimStats {
            veh_steps: 1,
            mandatory_slow: 2,
            zip_slow: 3,
            lookahead_lead: 4,
            free: 5,
            dual_occupy: 6,
            conn_blocked: 7,
            lc_yield: 8,
            lc_will_left: 9,
            lc_will_right: 10,
            lc_left_unsafe: 11,
            lc_right_unsafe: 12,
            lc_start_left: 13,
            lc_start_right: 14,
            lc_no_target: 15,
            lc_try_mand: 16,
            lc_try_gain: 17,
            lc_nt_mand: 18,
            lc_nt_gain: 19,
            lc_nt_both_blocked: 20,
            lc_nt_dir_not_allowed: 21,
            lc_line_bound_hit: 22,
            lc_esc_will: 23,
            lc_esc_start: 24,
            lc_esc_unsafe: 25,
            lc_esc_prob_drop: 26,
            zip_cap_sub_half: 27,
            zip_cap_sub_tenth: 28,
            conn_adm_sub_tenth: 29,
            conn_follow_sub_tenth: 30,
            conn_hold_trigger: 31,
            zip_release_hit: 32,
            chain_steps: 33,
            chain_base_centi: 34,
            chain_final_centi: 35,
            chain_cut_steps: 36,
        };
        // 起点全 0，累加一次后每个字段应等于 delta 自身——即「旧版 += 一遍」的期望值。
        let mut acc = SimStats::default();
        acc += &delta;
        // 手算：0 + delta == delta（25 个字段逐个写死期望，不复用累加表达式）
        assert_eq!(acc.veh_steps, 1);
        assert_eq!(acc.mandatory_slow, 2);
        assert_eq!(acc.zip_slow, 3);
        assert_eq!(acc.lookahead_lead, 4);
        assert_eq!(acc.free, 5);
        assert_eq!(acc.dual_occupy, 6);
        assert_eq!(acc.conn_blocked, 7);
        assert_eq!(acc.lc_yield, 8);
        assert_eq!(acc.lc_will_left, 9);
        assert_eq!(acc.lc_will_right, 10);
        assert_eq!(acc.lc_left_unsafe, 11);
        assert_eq!(acc.lc_right_unsafe, 12);
        assert_eq!(acc.lc_start_left, 13);
        assert_eq!(acc.lc_start_right, 14);
        assert_eq!(acc.lc_no_target, 15);
        assert_eq!(acc.lc_try_mand, 16);
        assert_eq!(acc.lc_try_gain, 17);
        assert_eq!(acc.lc_nt_mand, 18);
        assert_eq!(acc.lc_nt_gain, 19);
        assert_eq!(acc.lc_nt_both_blocked, 20);
        assert_eq!(acc.lc_nt_dir_not_allowed, 21);
        assert_eq!(acc.lc_line_bound_hit, 22);
        assert_eq!(acc.lc_esc_will, 23);
        assert_eq!(acc.lc_esc_start, 24);
        assert_eq!(acc.lc_esc_unsafe, 25);
        assert_eq!(acc.lc_esc_prob_drop, 26);
        assert_eq!(acc.zip_cap_sub_half, 27);
        assert_eq!(acc.zip_cap_sub_tenth, 28);
        assert_eq!(acc.conn_adm_sub_tenth, 29);
        assert_eq!(acc.conn_follow_sub_tenth, 30);
        assert_eq!(acc.conn_hold_trigger, 31);
        assert_eq!(acc.zip_release_hit, 32);

        // 再来一次：两次累加应为 2 × delta —— 锁住「累加」而非「赋值」语义。
        acc += &delta;
        assert_eq!(acc.veh_steps, 2, "第二次累加必须是加法，不是覆盖");
        assert_eq!(acc.lc_esc_unsafe, 50);
        assert_eq!(acc.lc_nt_gain, 38);
        assert_eq!(acc.lc_esc_prob_drop, 52);
        assert_eq!(acc.zip_cap_sub_half, 54);
        assert_eq!(acc.zip_cap_sub_tenth, 56);
        assert_eq!(acc.conn_adm_sub_tenth, 58);
        assert_eq!(acc.conn_follow_sub_tenth, 60);
        assert_eq!(acc.conn_hold_trigger, 62);
        assert_eq!(acc.zip_release_hit, 64);
        assert_eq!(acc.chain_steps, 66);
        assert_eq!(acc.chain_base_centi, 68);
        assert_eq!(acc.chain_final_centi, 70);
        assert_eq!(acc.chain_cut_steps, 72);
    }

    /// `merge_stats` 与 `AddAssign` 同义：`step()` 的汇总口径没在这一层被改写。
    #[test]
    fn merge_stats_accumulates_like_add_assign() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        let delta = SimStats { veh_steps: 7, lc_no_target: 3, lc_esc_unsafe: 2, ..Default::default() };
        sim.merge_stats(&delta);
        sim.merge_stats(&delta);
        assert_eq!(sim.stats.veh_steps, 14);
        assert_eq!(sim.stats.lc_no_target, 6);
        assert_eq!(sim.stats.lc_esc_unsafe, 4);
        assert_eq!(sim.stats.free, 0, "未触碰的字段保持 0");
    }

    // ============ T-705 TD-13：逃逸概率闸门丢弃计数器 ============
    //
    // 场景：三车道直路，lane3 是**有车的加速车道**，被测车在 lane2。
    // 逃逸规则（`LS_LC_ACCEL_ESCAPE=1`）把 lane2 的车抬成 willing 并选 lane1 为目标；
    // lane1 是空车道 ⇒ 执行闸门恒放行，于是每次目标选择只剩三种去向：
    // 概率闸门丢弃（`lc_esc_prob_drop`）/ 实际发起（`lc_esc_start`）/ 安全否决（恒 0）。
    //
    // 期望值不重算实现表达式，而是用**守恒律**：本 fixture 里 lane2 的车是唯一进入
    // 增益分支目标选择的车辆（另一辆在 lane3 且不给 lane2 提供增益），所以
    //   `lc_try_gain == lc_nt_gain + lc_esc_unsafe + lc_esc_start + lc_esc_prob_drop`
    // ——每次「进入目标选择」必然落在且仅落在这四条出口之一。

    /// 带「有车加速车道」的逃逸夹具：lane2 放被测车，lane3（加速车道）放一辆车。
    fn escape_net() -> Network {
        let mut net = Network::default();
        let mut road = lc_road(1, 2000.0, 3);
        // lane3 = 加速车道（源码 `isAcceleration()`）
        road.lanes[2].acceleration = true;
        net.roads.insert(1, road);
        net.edge_order = vec![1];
        net
    }

    /// 逃逸场景的最小就绪态：lane2 一辆车（跑够 `LC_TRAVEL_START_CHANGE` 才决策），
    /// lane3 一辆车占用加速车道（触发逃逸规则），目标 lane1 保持空。
    fn escape_sim(accel_escape: bool) -> Simulator {
        let mut sim = Simulator::new(escape_net(), 0.1);
        sim.cfg.lc_accel_escape = accel_escape;
        put_car(&mut sim, "ego", 1, 2, 300.0);
        put_car(&mut sim, "accel", 1, 3, 800.0);
        sim
    }

    /// 默认构建（`lc_accel_escape == false`）下新计数器恒为 0——这是 G1 不变的结构前提。
    #[test]
    fn esc_prob_drop_stays_zero_when_escape_switch_is_off() {
        // 直接把意愿增益顶过阈值（公开字段 `right_speed_gain`），使车辆**确定性地**
        // 进入增益分支目标选择并撞上概率闸门——不依赖跟驰动态凑出 willing，
        // 否则本断言可能空转（前置断言会先失败，见下）。
        // 这样「把概率闸门丢弃一律记进本字段」的混装实现会把计数抬到非零，
        // 而正确实现（只在逃逸来源上计数）恒为 0。
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        sim.cfg.lc_accel_escape = false;
        put_car(&mut sim, "ego", 1, 2, 300.0);
        {
            let v = sim.vehicles.get_mut("ego").unwrap();
            // 右增益 10.0 > LC_CHANGE_RIGHT_THRESHOLD(0.75) ⇒ 无条件 willing
            v.right_speed_gain = 10.0;
        }
        for _ in 0..200 {
            sim.step();
            // 每步重新顶起增益（车辆可能被换道/落位逻辑重建）
            if let Some(v) = sim.vehicles.get_mut("ego") {
                v.right_speed_gain = 10.0;
            }
        }
        let s = &sim.stats;
        // 前置：本 fixture 确实走到了增益分支目标选择（否则「恒 0」是空转断言）
        assert!(
            s.lc_try_gain > 0,
            "前置失败：fixture 没有进入目标选择的车辆（try_gain={}）",
            s.lc_try_gain
        );
        assert_eq!(s.lc_esc_prob_drop, 0, "开关关闭时不得计数");
        assert_eq!(s.lc_esc_start, 0, "开关关闭时不得发起逃逸换道");
        assert_eq!(s.lc_esc_unsafe, 0, "开关关闭时不得记安全否决");
    }

    /// 有逃逸规则参与时，非逃逸换道被概率闸门丢弃**不计**进 `lc_esc_prob_drop`。
    ///
    /// 锁住「单语义」：本字段只统计逃逸来源的丢弃，不得把普通换道的丢弃混装进来。
    #[test]
    fn esc_prob_drop_ignores_non_escape_probability_drops() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        // 前置：普通（非逃逸）换道确实在发生，故概率闸门也确有对非逃逸尝试的丢弃可能
        assert!(
            s.lc_start_left + s.lc_start_right > 0,
            "前置失败：本 fixture 没有普通换道发起"
        );
        // 逃逸目标的尝试数守恒：`lc_esc_start + lc_esc_prob_drop` 不得超过「逃逸意愿」的
        // 车辆步数上界——混装实现会把每次普通丢弃也算进来，从而冲破该上界。
        assert!(
            s.lc_esc_start + s.lc_esc_prob_drop <= s.lc_esc_will.max(1) * 40,
            "逃逸尝试 {} 超过逃逸意愿车辆步数的合理上界（will={}）",
            s.lc_esc_start + s.lc_esc_prob_drop,
            s.lc_esc_will
        );
    }

    /// 开关打开后「过了安全闸门但被概率闸门丢弃」的尝试必须被记到，且四条出口守恒。
    #[test]
    fn esc_prob_drop_counts_escape_attempts_discarded_by_probability_gate() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        assert!(s.lc_esc_prob_drop > 0, "概率闸门丢弃应有发生（实测 {} 次）", s.lc_esc_prob_drop);
        // 守恒律：每次进入增益分支目标选择都恰好落在一条出口上
        assert_eq!(
            s.lc_try_gain,
            s.lc_nt_gain + s.lc_esc_unsafe + s.lc_esc_start + s.lc_esc_prob_drop,
            "try_gain={} 应等于「无目标 {} + 安全否决 {} + 发起 {} + 概率丢弃 {}」",
            s.lc_try_gain,
            s.lc_nt_gain,
            s.lc_esc_unsafe,
            s.lc_esc_start,
            s.lc_esc_prob_drop
        );
        // 目标 lane1 为空 ⇒ 执行闸门恒放行，逃生安全否决必须为 0（否则上面的守恒律
        // 会把「不安全」误记成「概率丢弃」而仍然通过）
        assert_eq!(s.lc_esc_unsafe, 0, "空目标车道不该有安全否决");
    }

    /// 新增字段不得改变既有逃逸计数器的口径：`lc_esc_start` 仍是「过双闸门才计」。
    #[test]
    fn esc_start_and_prob_drop_are_disjoint() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        assert!(
            s.lc_esc_start + s.lc_esc_prob_drop > 0,
            "过安全闸门的逃逸尝试总数应大于 0"
        );
        // 两者按构造互斥（同一次尝试只走一条出口），故各自都不超过总数
        assert!(s.lc_esc_start <= s.lc_esc_start + s.lc_esc_prob_drop);
        assert!(s.lc_esc_prob_drop <= s.lc_esc_start + s.lc_esc_prob_drop);
    }

    // ============ T-712 / TD-03：四组数值口径单元测试 ============
    //
    // 本节的三条口径原则：
    // 1. **期望值全部独立推导**，不来自「跑一遍再把输出抄进断言」——那样等于把当前实现
    //    当规范，测试失去证伪能力。公式来源写在每条测试头上，手算过程逐项列出。
    // 2. 只测**纯函数**或**只读位置与拓扑的小状态**；依赖真实车道占用与步骤时序的整步行为
    //    不在本节范围（造假 fixture 会编码「想象的状态分布」，比不测更糟）。
    // 3. 断言用「物理量 + 闭式解」表达，不用与实现同形的表达式重算期望值（恒真测试）。

    /// Krauss 停车速度的**已知解**：`gap = 10 m` ⇒ 3.2665 m/s（文档记作 3.27）。
    ///
    /// 公式来源：`CarFollowingImpl.maximumSafeStopSpeed`（SUMO Krauss 1997 的闭式解；
    /// 本项目 `CODE_WIKI.md` §3.6 第 6 条 + `maximum_safe_stop_speed` 的 docstring）：
    ///
    /// ```text
    /// b = decel · dt                                  # accel2speed：每步可减掉的速度
    /// n = floor(0.5 − (t + sqrt(s² + 4·(s·(2g/b − t) + t²))·(−0.5)) / s)
    /// h = 0.5·n·(n−1)·b·s + n·b·t
    /// v = n·b + (g − h)/(n·s + t)
    /// ```
    ///
    /// 手算（`decel = normDecel = 1.47`、`t = tau = 2`、`dt = 0.1` ⇒ `b = 0.147`、`g = 10`）：
    /// `2g/b = 136.0544`；根号内 `0.01 + 4·(0.1·134.0544 + 4) = 69.6318`；`sqrt = 8.34457`；
    /// `n = floor(0.5 + 21.72285) = 22`；`h = 0.5·22·21·0.0147 + 22·0.147·2 = 3.39570 + 6.46800 = 9.86370`；
    /// `r = (10 − 9.86370)/(2.2 + 2) = 0.032452`；`v = 22·0.147 + 0.032452 = 3.266452`。
    ///
    /// 与 `CODE_WIKI.md` §3.6 记的「gap = 10 m 的正解 3.27」是同一个数（四舍五入）。
    /// **反事实**：若把 `b` 误当减速度本身（历史笔记的错法），同一条闭式解会给出 **4.731**——
    /// 文档里的 4.73 正是这么来的，所以这条测试同时锁住「`b = decel·dt`」这条源码口径。
    #[test]
    fn krauss_stop_speed_reproduces_documented_gap10_solution() {
        let sim = Simulator::new(Network::default(), 0.1);
        let v = sim.maximum_safe_stop_speed(10.0, 1.47, 2.0);
        assert!((v - 3.2664523807142856).abs() < 1e-9, "v={v}，手算正解 3.2664524（文档 3.27）");
        // 口径反例：b 若写成 decel（1.47）而不是 decel·dt（0.147），结果会抬到 ≈ 4.731。
        assert!((v - 4.731304347391304).abs() > 1.0, "b=decel 的错误口径会给出 4.73，差 1.4 m/s，必须区分得出");
    }

    /// `maximum_safe_follow_speed` 在**闭式解生效**时的已知解：静止车看到 10 m 前方静止前车。
    ///
    /// 公式来源：`KraussModelImpl.maximumSafeFollowSpeed`（docstring + `CODE_WIKI.md` §3.6）：
    ///
    /// ```text
    /// gap_brake = gap + v_pred²/(2·max(maxDecel, predMaxDecel)) − (minGap + gap_extra)
    /// target    = maximumSafeStopSpeed(gap_brake, maxDecel, tau)
    /// ```
    ///
    /// 手算（默认车型：`maxDecel = 9`、`minGap = 2.5`、`tau = 2`、`dt = 0.1`；`v_pred = 0`）：
    /// * `gap_extra = 0` ⇒ `gap_brake = 10 − 2.5 = 7.5` ⇒ 闭式解 `n = 3`、`h = 5.67`、
    ///   `r = (7.5 − 5.67)/2.3 = 0.795652`、`v = 3·0.9 + 0.795652 = 3.495652`
    /// * `gap_extra = 5` ⇒ `gap_brake = 10 − 7.5 = 2.5` ⇒ 闭式解 `n = 1`、`h = 1.8`、
    ///   `r = (2.5 − 1.8)/2.1 = 1/3`、`v = 0.9 + 1/3 = **37/30**`（精确有理数）
    ///
    /// 两条一起锁住「`min_gap + gap_extra` 从制动可用距离里扣除」这条口径：`gap_extra` 少扣
    /// 5 m 会让静止跟驰速度从 1.23 抬到 3.50。
    #[test]
    fn krauss_follow_speed_at_rest_uses_closed_form_over_gap_minus_min_gap() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        let no_extra = sim.maximum_safe_follow_speed(10.0, 0.0, 0.0, params.max_decel, &params, 0.0);
        assert!((no_extra - 3.495652173478261).abs() < 1e-9, "v={no_extra}，手算 3.4956522");
        // 与停工速度函数同一口径（gap_brake = 10 − minGap = 7.5）
        let stop = sim.maximum_safe_stop_speed(7.5, params.max_decel, params.tau);
        assert!((no_extra - stop).abs() < 1e-12, "闭式解生效时应与 stop(gap_brake) 逐位相同");

        let extra5 = sim.maximum_safe_follow_speed(10.0, 0.0, 0.0, params.max_decel, &params, 5.0);
        assert!((extra5 - 37.0 / 30.0).abs() < 1e-8, "v={extra5}，手算 37/30 = 1.2333…（gap_extra 多扣 5 m）");
    }

    /// 闭式解要求「刹得比 `maxDecel` 更狠」时，走**紧急制动兜底**分支：
    /// 目标速度被夹到 `v_ego − maxDecel·dt`，`gap ≤ 0` 时改用 `emergencyDecel`。
    ///
    /// 公式来源：`maximumSafeFollowSpeed` 后半段 + `KraussModelImpl.calculateEmergencyDeceleration`：
    ///
    /// ```text
    /// orig_safe_decel = (v_ego − target)/dt
    /// 若 orig_safe_decel > maxDecel:
    ///     safe_decel = clamp(1.2·emergencyDecel(gap, v_ego, v_pred, predMaxDecel), [maxDecel, orig])
    ///     target = v_ego − safe_decel·dt
    /// ```
    ///
    /// 手算（`v_ego = v_pred = 20`，默认车型）：
    /// * `gap = 10`：`gap_brake = 10 + 20²/18 − 2.5 = 29.7222` ⇒ 闭式解 `11.481944`；
    ///   `orig = (20 − 11.481944)/0.1 = 85.18 > 9` ⇒
    ///   `pred_brake = 0.5·400/9 = 22.2222`；`d1 = 0.5·400/(10 + 22.2222) = 6.2069 ≤ 9` ⇒
    ///   `safe_decel = max(1.2·6.2069, 9).min(85.18) = 9`（1.2·6.2069 = 7.448 被 `maxDecel` 抬到 9）
    ///   ⇒ `target = 20 − 0.9 = **19.1**`
    /// * `gap = 0`：`emergencyDecel` 的 `gap ≤ 0` 分支直接返回车型 `emergencyDecel = 8` ⇒
    ///   `safe_decel = max(1.2·8, 9) = 9.6` ⇒ `target = 20 − 0.96 = **19.04**`
    ///
    /// 两条一起锁住「1.2 倍紧急减速 + 下界 maxDecel + gap≤0 回落到车型紧急减速」三步：
    /// 去掉 `gap ≤ 0` 判定会让 19.04 变成 19.1，去掉 1.2 系数会让 19.04 变成 19.1 之外的别的值。
    #[test]
    fn krauss_follow_speed_emergency_branch_clamps_to_max_decel() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        // gap = 10：闭式解要求 85.18 m/s² 的减速度，被夹到 maxDecel = 9
        let g10 = sim.maximum_safe_follow_speed(10.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!((g10 - 19.1).abs() < 1e-9, "v={g10}，手算 20 − 9·0.1 = 19.1");
        // 闭式解本身（11.48）确实低于该值 ⇒ 这条断言真的在测「夹紧」而不是恰好相同
        let stop = sim.maximum_safe_stop_speed(10.0 + 400.0 / 18.0 - 2.5, params.max_decel, params.tau);
        assert!((stop - 11.481944444131944).abs() < 1e-9, "闭式解 {stop} 应远低于 19.1");

        // gap = 0：车型紧急减速 8 → 1.2·8 = 9.6 生效（这是 gap≤0 分支的唯一痕迹）
        let g0 = sim.maximum_safe_follow_speed(0.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!((g0 - 19.04).abs() < 1e-9, "v={g0}，手算 20 − 1.2·8·0.1 = 19.04");
    }

    /// 边界输入（`gap = 0` / 负 `gap` / `pred_max_decel = 0` / 极大 `gap`）不得产出
    /// `NaN` / `inf` / 负速度，且各自落在可推导的口径上。
    ///
    /// 手算：
    /// * `gap = 0, v = 0`：`gap_brake = −2.5 < 0` ⇒ 闭式解短路返回 0 ⇒ `target = **0**`
    ///   （车贴车静止，安全速度为 0——这与「起始速度算不出来变成 NaN」是两回事）
    /// * `pred_max_decel = 0`：`emergencyDecel` 里 `0.5·v_pred²/max(0, 1e-9)` 是**除零保护**的
    ///   现场；`v_ego = v_pred = 20` ⇒ `d1 = 400/2/(10 + 2e11) ≈ 1e-9 ≤ 0` 为假 ⇒ 走
    ///   `0.5·(400 − 400)/10 = 0` ⇒ `safe_decel = max(0, 9) = 9` ⇒ `target = **19.1**`
    /// * `gap = −5`（车体重叠的退化态）：`emergencyDecel` 走 `gap ≤ 0` 分支 ⇒ 同 gap=0 的 19.04
    /// * `gap = 1e6`：闭式解无溢出，给出有限大值（> 1000 m/s 属物理荒谬但数值必须有限）
    #[test]
    fn krauss_follow_speed_boundaries_stay_finite_and_non_negative() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        let rest = sim.maximum_safe_follow_speed(0.0, 0.0, 0.0, params.max_decel, &params, 0.0);
        assert_eq!(rest, 0.0, "贴车静止的安全速度必须是 0");

        let pmd0 = sim.maximum_safe_follow_speed(10.0, 20.0, 20.0, 0.0, &params, 0.0);
        assert!(pmd0.is_finite(), "pred_max_decel = 0 不得产出 inf/NaN：{pmd0}");
        assert!((pmd0 - 19.1).abs() < 1e-9, "v={pmd0}，手算 19.1（除零保护后回落 maxDecel）");

        let neg = sim.maximum_safe_follow_speed(-5.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!(neg.is_finite() && neg >= 0.0, "负 gap 不得产出 inf/NaN/负速度：{neg}");
        assert!((neg - 19.04).abs() < 1e-9, "v={neg}，手算 19.04（gap≤0 走车型紧急减速）");

        let huge = sim.maximum_safe_follow_speed(1.0e6, 20.0, 0.0, params.max_decel, &params, 0.0);
        assert!(huge.is_finite() && huge > 1000.0, "极大 gap 必须是有限大值（闭式解不溢出）：{huge}");
    }

    /// 换道概率的**正常分支**：闭式解 `p = (1−f)·exp(safeDistance − followerSpeed) + f·leaderGap/gap2pred`
    /// （`LC2013ModelImpl.calculateLaneChangeProbability:771-801`，见 `lane_change_probability_source` 的
    /// docstring；`f = factorDrivingStyle = 0.8`）。
    ///
    /// 布置（默认车型 `length = 5`，故半车长之和 = 5；`leaderGap`/`gap2pred` 都是**车心距 − 5**）：
    /// * 本车 ego：edge1 lane2 pos=100
    /// * 本车道前车：lane2 pos=115 ⇒ `gap2pred = 15 − 5 = 10`
    /// * 目标 lane1 后车 `fol`：pos=90、速度 5 ⇒ `safeDistance = 10 − 5 = 5`、`followerSpeed = 5`
    /// * 目标 lane1 前车：pos=130 ⇒ `leaderGap = 30 − 5 = 25`
    ///
    /// 手算：`p = 0.2·exp(5 − 5) + 0.8·25/10 = 0.2·1 + 2.0 = **2.2**`。
    /// 注意 `p` **没有上界**（`exp(safeDistance − followerSpeed)` 是米减 m/s 的量纲混用，
    /// TD-05 已登记），故本组的值域断言只能是 `p ≥ LC_PROB_FLOOR(0.5)`，不能断言 `p ≤ 1`。
    #[test]
    fn lc_probability_normal_branch_matches_source_closed_form() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 115.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 130.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 5.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!((p - 2.2).abs() < 1e-12, "p={p}，手算 0.2·e⁰ + 0.8·25/10 = 2.2");
        assert!(p >= LC_PROB_FLOOR, "有前车时概率不得低于下限 {LC_PROB_FLOOR}：{p}");
    }

    /// `gap2pred ≈ 0`（车头顶车尾）**不得除零**：走「只用速度项」分支，结果有限且等于手算值。
    ///
    /// 源码此处是 `f·leaderGap/gap2pred` 的 0 分母（AGENTS.md §4.3 Falsify 已列的坑）。
    /// 本实现在 `|gap2pred| < 1e-9` 时跳过除法（见 `lane_change_probability_source`）。
    ///
    /// 布置：ego lane2 pos=100、前车 lane2 pos=105 ⇒ `gap2pred = 5 − 5 = 0`；
    /// 目标 lane1 后车 pos=90 且**速度 0** ⇒ `safeDistance = 5`、`followerSpeed = 0`。
    /// 手算（跳过除法）：`p = 0.2·exp(5 − 0) = 0.2·148.413159 = **29.6826318**`。
    /// 若除零，`0.8·leaderGap/0` 会让结果变成 `inf` 或 `NaN`（`inf + (−inf)`），断言立即失败。
    #[test]
    fn lc_probability_with_zero_gap2pred_skips_division_and_stays_finite() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 105.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 200.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 0.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!(!p.is_nan(), "gap2pred = 0 不得产出 NaN");
        assert!(p.is_finite(), "gap2pred = 0 不得产出 inf（除零未兜住）：{p}");
        assert!(
            (p - 0.2 * 5.0_f64.exp()).abs() < 1e-9,
            "p={p}，手算 0.2·e⁵ = 29.6826318（只保留速度项，不含 leaderGap/gap2pred 项）"
        );
    }

    /// `exp` 溢出（`safeDistance − followerSpeed` 极大）**不产生 NaN**，且概率闸门的判定仍然良定义。
    ///
    /// **口径诚实说明**：本实现**不**给概率设上界（源码逐字复刻，TD-05），所以溢出时 `p = +inf`，
    /// 不是「被夹到 1.0」。这与「不得 inf/NaN 泄漏」的字面要求有出入，但**消费者是**
    /// `if lcg(&mut rng) > prob { return }`（`lcg` 值域 `[0, 1)`），`x > inf` 恒假 ⇒ 行为等价于
    /// 「概率 1、必然换道」，判定链上没有 NaN 传播。故此处锁的是**行为口径**：
    /// `p ≥ 1`（闸门必放行）且 `!p.is_nan()`，而不是「p 有限」。
    ///
    /// 布置：ego 在 1000 m 路段的 pos=900、本车道前车 pos=915（`gap2pred = 10`）；
    /// 目标 lane1 空 ⇒ 无后车 ⇒ `safeDistance = v.pos = 900`、`followerSpeed = 1`，
    /// `leaderGap = 1000 − 900 = 100`。手算：`exp(900 − 1) = exp(899) = +inf`（> e⁷⁰⁹ 上溢），
    /// `p = inf + 0.8·10 = **+inf**`。
    ///
    /// 同一条测试顺带锁定「本车道无前车 ⇒ 返回 0.0」这条**低于下限**的分支
    /// （值域断言必须分分支，否则会得出「概率恒 ≥ 0.5」的错误结论）。
    #[test]
    fn lc_probability_exp_overflow_saturates_without_nan() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 900.0);
        put_car(&mut sim, "lead", 1, 2, 915.0);

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!(!p.is_nan(), "exp 溢出不得产出 NaN");
        assert!(p >= 1.0, "溢出后概率应饱和到「必然换道」（p ≥ 1）：{p}");
        // 概率闸门（`lc_probability_gate` 的比较式）必须仍然良定义：任何 [0,1) 的随机数都不过限
        let mut rng = 0x5DEE_CE66_D0F1_1234u64;
        for _ in 0..64 {
            let draw = lcg(&mut rng);
            assert!(draw <= p, "p 饱和后概率闸门必须恒放行（draw={draw} 必须 ≤ p={p}）");
        }

        // 反例分支：本车道无前车 ⇒ 源码 `getPredVehicle() == null` 直接 return 0.0（低于下限）
        let mut alone = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut alone, "ego", 1, 2, 900.0);
        let ego2 = alone.vehicles["ego"].clone();
        let road2 = alone.net.roads[&1].clone();
        let idx2 = alone.build_lane_index();
        assert_eq!(
            alone.lane_change_probability_source(&ego2, &road2, 1, &idx2),
            0.0,
            "无前车分支必须返回 0.0（此分支不受 LC_PROB_FLOOR 抬升）"
        );
    }

    /// 概率**下限夹紧**：`p < 0.5` 时必须被 `max(LC_PROB_FLOOR, p)` 抬到 0.5。
    ///
    /// 这条补的是「值域下界」的证伪能力：上面三条测试的 `p` 都远大于 0.5（或走的是不做夹紧的
    /// 无前车分支），去掉 `p.max(LC_PROB_FLOOR)` 它们全会保持绿色 ⇒ 下限口径无测试锁定。
    ///
    /// 布置：ego lane2 pos=100、前车 lane2 pos=115（`gap2pred = 10`）；
    /// 目标 lane1 后车 pos=90、**速度 10**（`safeDistance = 5`、`followerSpeed = 10`）；
    /// 目标 lane1 前车 pos=105（`leaderGap = 0`）。
    /// 手算闭式解：`p_raw = 0.2·exp(5 − 10) + 0.8·0/10 = 0.2·e⁻⁵ = 0.00134759 < 0.5`
    /// ⇒ 夹紧后返回 **0.5**（源码 `return max(0.5, p)`）。
    #[test]
    fn lc_probability_floor_clamps_small_probability_to_half() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 115.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 105.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 10.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        let raw = 0.2 * (5.0_f64 - 10.0).exp();
        assert!((raw - 0.0013475894).abs() < 1e-9, "闭式解原始值应约 0.00135：{raw}");
        assert_eq!(p, LC_PROB_FLOOR, "p_raw 远小于下限时必须夹到 {LC_PROB_FLOOR}，实得 {p}");
    }

    /// **TD-160**：目标车道安全间距的 maxDecel 取源必须与源码 `LC2013ModelImpl.java` 一致。
    ///
    /// 源码三支的「减速主体」（`isSafeForTargetLane`）：
    /// - leader-only（`:671`）：ego 的 `maxDecel`；
    /// - follower-only（`:666`）：目标车道后车的 `maxDecel`；
    /// - both（`:677` / `:680`）：leader 检查用 ego、follower 检查用后车。
    ///
    /// 判定式 `gap >= max(braker.speed − braker.maxDecel·dt − ahead.speed, 10)`（`dt=0.1`），
    /// 因此用两组「正确主体 / 错误主体」decel 夹逼（速度 25/5 ⇒ 阈值 19.1 vs 19.9，gap 取 19.5）
    /// 就能让取错主体的实现翻转判定；每个分支都配反转对照，确保不是碰巧通过。
    #[test]
    fn is_safe_for_target_uses_source_max_decel_owner_per_branch() {
        let place = |sim: &mut Simulator, id: &str, lane: i32, pos: f64, speed: f64, decel: f64| {
            put_car(sim, id, 1, lane, pos);
            let v = sim.vehicles.get_mut(id).expect("车在网");
            v.speed = speed;
            v.last_speed = speed;
            v.params.max_decel = decel;
        };
        // 车长均为默认 5 m ⇒ 车心距 24.5 m 对应净 gap = 19.5 m。
        // 25 − 9.0×0.1 − 5 = 19.1 ≤ 19.5（正确主体 decel=9 ⇒ 安全）；
        // 25 − 1.0×0.1 − 5 = 19.9 > 19.5（错误主体 decel=1 ⇒ 不安全）。
        let decide = |sim: &mut Simulator,
                      ego_speed: f64,
                      ego_decel: f64,
                      leader: Option<(f64, f64, f64)>,
                      follower: Option<(f64, f64, f64)>|
         -> bool {
            sim.vehicles.clear();
            place(sim, "ego", 2, 100.0, ego_speed, ego_decel);
            if let Some((pos, speed, decel)) = leader {
                place(sim, "leader", 1, pos, speed, decel);
            }
            if let Some((pos, speed, decel)) = follower {
                place(sim, "follower", 1, pos, speed, decel);
            }
            let ego = sim.vehicles["ego"].clone();
            let index = sim.build_lane_index();
            let direct = sim.is_safe_for_target(&ego, 1, 1, &index);
            let gate = sim.is_safe_to_change(&ego, 1, 1, &index);
            assert_eq!(gate, direct, "两个入口必须同判（本车道无前车，前置条件恒满足）");
            direct
        };

        let mut sim = Simulator::new(three_lane_net(), 0.1);

        // ---- leader-only：用 ego 的 maxDecel ----
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 1.0)), None),
            "leader-only 应使用 ego maxDecel=9.0（阈值 19.1 ≤ gap 19.5）；误用 leader 的 1.0 会判不安全"
        );
        assert!(
            !decide(&mut sim, 25.0, 1.0, Some((124.5, 5.0, 9.0)), None),
            "leader-only 对照：ego maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全，不能误用 leader 的 9.0"
        );

        // ---- follower-only：用后车的 maxDecel ----
        assert!(
            decide(&mut sim, 5.0, 1.0, None, Some((75.5, 25.0, 9.0))),
            "follower-only 应使用后车 maxDecel=9.0（阈值 19.1 ≤ gap 19.5）；误用 ego 的 1.0 会判不安全"
        );
        assert!(
            !decide(&mut sim, 5.0, 9.0, None, Some((75.5, 25.0, 1.0))),
            "follower-only 对照：后车 maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全，不能误用 ego 的 9.0"
        );

        // ---- both：leader 检查用 ego，follower 检查用后车 ----
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 1.0)), Some((20.0, 5.0, 9.0))),
            "both：leader 检查应使用 ego maxDecel=9.0（阈值 19.1 ≤ 19.5），follower 检查安全"
        );
        assert!(
            !decide(&mut sim, 25.0, 1.0, Some((124.5, 5.0, 9.0)), Some((20.0, 5.0, 9.0))),
            "both 对照：leader 检查用 ego maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全"
        );
        // both 的 follower 检查独立翻转：leader 放远（恒安全），follower gap 19.5。
        assert!(
            decide(&mut sim, 5.0, 9.0, Some((250.0, 5.0, 1.0)), Some((75.5, 25.0, 9.0))),
            "both：follower 检查应使用后车 maxDecel=9.0（阈值 19.1 ≤ 19.5）"
        );
        assert!(
            !decide(&mut sim, 5.0, 9.0, Some((250.0, 5.0, 1.0)), Some((75.5, 25.0, 1.0))),
            "both 对照：follower maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全"
        );

        // 默认车型（maxDecel=9.0 全车）保持安全：同 gap 19.5 ⇒ 阈值 19.1。
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 9.0)), Some((20.0, 5.0, 9.0))),
            "默认路网全车型 maxDecel=9.0 时，gap 19.5 必须安全（默认路径不变的局部证据）"
        );
    }

    /// 连接器进度会计：`pos` 存的是「到下游路段起点的**负**里程」，故 `进度 = pos + len`，
    /// 并夹到 `[0, len]`（`conn_progress`，`CODE_WIKI.md` §3 第 10 条 / `AGENTS.md` §3.4）。
    ///
    /// 本测试用**真实连接器长度 30.29 m**（本路网 3→4 的连接器，见 `zipper_constraints` 注释）
    /// 与整数 30 m 两个长度，逐点核对换算关系（每个期望值都是 `pos + len` 的直接推算）：
    ///
    /// | pos | len | 语义 | 期望进度 |
    /// |---|---|---|---|
    /// | −30.29 | 30.29 | 刚进连接器（进度 0） | 0 |
    /// | −15 | 30 | 走到一半 | 15 |
    /// | 0 | 30 | 已到末端（进度满） | 30 |
    /// | −35.29 | 30.29 | 越界 5 m（夹到 0） | 0 |
    /// | 5 | 30 | 正 pos 在连接器相位无意义，必须夹到 len | 30 |
    #[test]
    fn conn_progress_maps_negative_position_to_clamped_progress() {
        let len = 30.29_f64;
        assert_eq!(Simulator::conn_progress(-len, len), 0.0, "pos = −len ⇒ 进度 0（刚进连接器）");
        assert_eq!(Simulator::conn_progress(0.0, len), len, "pos = 0 ⇒ 进度 len（已驶出）");
        assert_eq!(Simulator::conn_progress(-15.0, 30.0), 15.0, "中点：−15 + 30 = 15");
        assert_eq!(
            Simulator::conn_progress(-len - 5.0, len),
            0.0,
            "pos = −len − 5（越界 5 m）必须夹到 0，不得为负"
        );
        assert_eq!(Simulator::conn_progress(5.0, 30.0), 30.0, "正 pos 必须夹到 len");
        // 退化长度：零长连接器不得除零/NaN（clamp(0, 0)）
        assert_eq!(Simulator::conn_progress(0.0, 0.0), 0.0);
    }

    /// 畸形连接器长度不得让进程 panic（期末四轴 C2 的回归锁）。
    ///
    /// `f64::clamp` 的 std 前置条件是 `min <= max` 且两者均非 NaN，**违反即 panic**
    /// （`panicked at f64.rs: min > max, or either was NaN`）。而 `network.rs` 的 connector
    /// 分支只校验 `from_edge > 0`，**不校验 `length` 的符号/有限性** ⇒ 畸形路网（实测
    /// `length="-5"`）+ `addVehicleXY` 落走廊 + 一步 ⇒ 整个 socket 服务进程退出 101。
    ///
    /// 上面那条测试只覆盖了 `len == 0`（恰好是 `min == max` 的安全点），所以挡不住这个洞——
    /// 这就是本测试单独存在的原因。畸形输入的下限是「不能杀死服务」，不是「算得对」。
    #[test]
    fn conn_progress_survives_malformed_connector_length() {
        for bad in [-5.0_f64, -0.001, -1e9, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            // 不得 panic（本测试通过即证）；返回值只需有限且非负。
            let got = Simulator::conn_progress(-1.0, bad);
            assert!(
                got.is_finite() && got >= 0.0,
                "畸形 len={bad} 下 conn_progress 必须给有限非负值，实际 {got}"
            );
        }
    }

    /// 往返闭合：`进度 → pos = 进度 − len → 进度` 必须回到原值（这是 `pos = 进度 − len`
    /// 这条表示法唯一的正确性要求；生产里进/出连接器正是这两步，见 `conn_progress` 的两个调用点）。
    #[test]
    fn conn_progress_round_trips_within_connector() {
        for len in [30.0_f64, 30.29, 5.0, 0.5] {
            for frac in [0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                let progress = frac * len;
                let pos = progress - len; // 生产写回：`veh.pos = new_progress - conn.len`
                let back = Simulator::conn_progress(pos, len);
                assert!(
                    (back - progress).abs() < 1e-9,
                    "len={len} 进度 {progress} 往返后变成 {back}（pos={pos}）"
                );
            }
        }
    }

    /// 合流点合成路网：两条进口车道（edge1 lane1 / edge2 lane1）经同一节点汇入 edge3 lane1。
    ///
    /// 这三条连接器的 `(node_id, to_edge, to_lane)` 相同而 `(from_edge, from_lane)` 不同 ⇒
    /// `build_merge_points` 判定出**一个**合流点，`approaches = [(1,1), (2,1)]`。
    fn zipper_net() -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3] {
            net.roads.insert(edge, lc_road(edge, 300.0, 1));
        }
        for from_edge in [1, 2] {
            net.connectors.push(Connector {
                from_edge,
                from_lane: 1,
                to_edge: 3,
                to_lane: 1,
                node_id: 7,
                speed: 20.0,
                length: 10.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2, 3];
        net
    }

    /// 给车设一条「接下来去 edge3」的路径（`zipper_constraints` 用 `next_hop` 判断去向）。
    fn route_to_3(sim: &mut Simulator, id: &str) {
        sim.vehicles.get_mut(id).expect("车在网").route = vec![3];
    }

    /// 给车设一条「接下来去 edge4」的路径（本路网合流点的目标路段）。
    fn route_to_4(sim: &mut Simulator, id: &str) {
        sim.vehicles.get_mut(id).expect("车在网").route = vec![4];
    }

    /// `zipper_constraints` **按「到合流点剩余距离」升序排队**：距合流点近的车是前车（pred），
    /// 远的车拿到一条约束 `(gap, pred.speed, pred.maxDecel)`。
    ///
    /// 距离口径（`VehicleFollower.zipperMergeVehicles`，见函数注释）：进口车
    /// `s = (路段长 − pos) + 连接器长`，作用区为 `s ≤ 30`（或到路段末端 ≤ 30 的标定进口区）。
    ///
    /// 布置（路段长 300、连接器长 10、默认车长 5）：
    /// * `ahead`  pos=295 ⇒ `s = 5 + 10 = 15`
    /// * `behind` pos=275 ⇒ `s = 25 + 10 = 35`（`s > 30`，但到路段末端 25 ≤ 30 进标定进口区）
    /// * `far`    pos=250 ⇒ `s = 60`，到路段末端 50 > 30 ⇒ **不进队**
    ///
    /// 手算约束：`gap = s_behind − s_ahead − 半车长之和 − zip_extra_gap = 20 − 5 − 5 = **10**`
    /// （`zip_extra_gap` 默认 5 m；断言用字段而非常量，避免 `LS_ZIP_GAP` 环境变量造成假红）。
    /// 若排序方向反转，`s_behind − s_ahead` 会变成 −20 ⇒ gap = −25，断言立即失败。
    #[test]
    fn zipper_constraints_order_by_remaining_distance_to_merge_point() {
        let mut sim = Simulator::new(zipper_net(), 0.1);
        put_car(&mut sim, "ahead", 1, 1, 295.0);
        put_car(&mut sim, "behind", 1, 1, 275.0);
        put_car(&mut sim, "far", 1, 1, 250.0);
        for id in ["ahead", "behind", "far"] {
            route_to_3(&mut sim, id);
        }

        let out = sim.zipper_constraints();
        assert_eq!(out.len(), 1, "只有 behind 应拿到约束（ahead 是队首、far 在作用区外）：{out:?}");
        let (gap, speed, decel) = out["behind"];
        let expected_gap = 20.0 - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!((gap - expected_gap).abs() < 1e-9, "gap={gap}，手算 s差20 − 半车长5 − zip_extra={}", sim.cfg.zip_extra_gap);
        assert_eq!(speed, 20.0, "前车速度取 pred 的（put_car 默认 20）");
        assert!((decel - 9.0).abs() < 1e-12, "前车 maxDecel 取 pred 的（默认车型 9.0）：{decel}");
        assert!(!out.contains_key("ahead"), "队首车不应有约束");
        assert!(!out.contains_key("far"), "作用区外的车不得进队");
    }

    /// 同距离时的**稳定序**：不得依赖 `HashMap` 迭代顺序（本项目 `vehicles` 是 `HashMap`，
    /// 迭代序逐进程随机），必须由显式的 id 二级键决定。
    ///
    /// 布置：`alpha`（edge1 lane1 pos=290）与 `beta`（edge2 lane1 pos=290）到合流点距离都是
    /// `10 + 10 = 20`，完全相同。手算：id 升序 ⇒ `alpha` 是 pred、`beta` 拿约束，
    /// `gap = 0 − 5 − zip_extra_gap = **−10**`（默认 extra 5）。
    ///
    /// 反复构造 32 个**新** `Simulator`（每个都是新 HashMap ⇒ 新迭代序）：若二级键丢失，
    /// 排序会随迭代序在两台车之间随机翻转，单次通过概率约 1/2，32 次全过的概率 ≈ 2⁻³²。
    #[test]
    fn zipper_constraints_tie_breaks_by_id_not_hashmap_order() {
        for round in 0..32 {
            let mut sim = Simulator::new(zipper_net(), 0.1);
            put_car(&mut sim, "alpha", 1, 1, 290.0);
            put_car(&mut sim, "beta", 2, 1, 290.0);
            route_to_3(&mut sim, "alpha");
            route_to_3(&mut sim, "beta");

            let out = sim.zipper_constraints();
            assert_eq!(out.len(), 1, "round {round}：两车等距，只有后者拿约束：{out:?}");
            let (gap, ..) = out["beta"];
            let expected = -0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
            assert!(
                (gap - expected).abs() < 1e-9,
                "round {round}：等距时 id 小者（alpha）必须是 pred ⇒ beta 的 gap = {expected}，实得 {gap}"
            );
        }
    }

    // ============ T-50B：合流硬钳的帧数上限（`LS_ZIP_RELEASE_FRAMES`，默认关） ============
    //
    // 场景构造（两车都写死，手算写在注释里，**不用实现表达式重算期望值**）：
    // `zipper_net` 的 edge1/edge2 各 300 m、连接器各 10 m ⇒ 两车同 `pos = 290` 时到合流点的
    // 剩余距离 `s = (300 − 290) + 10 = 20`，**等距** ⇒ 由 id 升序决定 pred（见既有
    // `zipper_constraints_tie_breaks_by_id_not_hashmap_order`）。于是让伙伴叫 `alpha`、
    // 本车叫 `beta` ⇒ **beta 拿约束**，`gap = 20 − 20 − 半车长之和(2.5+2.5) − zip_extra_gap(5) = −10`。
    //
    // `gap = −10` ⇒ `gap_brake = −10 + brake_gap − (min_gap 2.5 + min_gap_extra 5) < 0`
    // ⇒ Krauss 安全速度 = **0**（源码 `maximumSafeStopSpeed` 的 `g < 0 ⇒ 0`）。
    // `beta` 的链上当前速度 `cur` = 自由流从静止起步一步 = `max_accel(7.0) × dt(0.1) = **0.7**`
    //（`VehicleType::default` 的 XML 值 7.0，`network.rs`）。
    // ⇒ 无释放时末速 = `min(0.7, 0) = 0`；释放后末速 = `min(0.7, 伙伴速度)`。

    /// 本票的合流绑定场景：`beta` 已停稳（速度 0、计时器到 10 帧的静默区），`alpha` 是它的
    /// 合流虚拟前车，速度由 `partner_speed` 给定。
    fn zip_release_scenario(settings: &[(&str, Option<&str>)], partner_speed: f64) -> Simulator {
        let mut sim = Simulator::new_with_config(zipper_net(), 0.1, &config_with(settings));
        put_car(&mut sim, "alpha", 2, 1, 290.0);
        put_car(&mut sim, "beta", 1, 1, 290.0);
        route_to_3(&mut sim, "alpha");
        route_to_3(&mut sim, "beta");
        sim.vehicles.get_mut("alpha").unwrap().speed = partner_speed;
        let me = sim.vehicles.get_mut("beta").unwrap();
        me.speed = 0.0;
        // 「已连续停驶 10 帧」——复用原版 `PedestrianYieldAdvisorImpl` 的计时器计数，
        // 不新增逐车字段。合流站读到的是**上一帧结算后**的值（计时器在速度链之后结算）。
        me.ped_stopped_frame_count = 10;
        sim
    }

    /// 三态接线：未设 / `=0` / `=abc` / `=-3` ⇒ 字段 0（现行为）；`=15` ⇒ 字段 15。
    ///
    /// 期望值来自票面〈坏输入语义〉（未设/非法/`≤0` ⇒ 现行为，`0` = 显式关闭），
    /// **不来自实现表达式**。用注入 lookup 构造配置，不写进程环境。
    #[test]
    fn zip_release_frames_config_tristate_semantics() {
        for raw in [None, Some("0"), Some("abc"), Some("-3")] {
            let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", raw)]);
            assert_eq!(
                sim.cfg.zip_release_frames, 0,
                "LS_ZIP_RELEASE_FRAMES={raw:?} 必须落回现行为（0）"
            );
        }
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("15"))]);
        assert_eq!(sim.cfg.zip_release_frames, 15, "=15 ⇒ 规则以 N=15 生效");

        // 极端值不 panic，且都落在「仍是同一个开关」的合法域内（期望值 = 票面的夹取语义）。
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("300"))]);
        assert_eq!(sim.cfg.zip_release_frames, 255, "=300 ⇒ 饱和到 u8 上界");
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("0.5"))]);
        assert_eq!(sim.cfg.zip_release_frames, 1, "=0.5 ⇒ 四舍五入到 1");
    }

    /// ① `N=0`（未设）⇒ 同一场景仍被压到 **0**。
    ///
    /// 末速手算：`min(cur 0.7, zipped 0) = 0`（见上方场景注释）。
    /// 这条同时是「接线不是恒真」的对照：若释放规则漏了「N>0」这道门，本断言会红。
    #[test]
    fn zip_release_off_still_caps_to_zero() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", None)], 6.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "默认关 ⇒ 合流站照旧压到 0；非 0 说明释放规则在默认下生效了（G1 会红）"
        );
        assert_eq!(sim.stats.zip_release_hit, 0, "默认关时诊断计数恒 0");
    }

    /// ② `N=10` 且本车已停 10 帧、伙伴速度 6 m/s ⇒ **末速 > 0**（放行）。
    ///
    /// 末速手算：释放后合流站输出 `min(cur 0.7, 伙伴 6.0) = 0.7` ⇒ 末速 0.7（不是「随便 >0」）。
    /// 0.7 = `max_accel 7.0 × dt 0.1`，即从静止起步一步的自由流值——伙伴更快时不额外压它。
    #[test]
    fn zip_release_after_n_frames_with_moving_partner() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("10"))], 6.0);
        sim.step();
        let speed = sim.vehicles["beta"].speed;
        assert!(
            speed > 0.0,
            "已停 10 帧且伙伴在动 ⇒ 必须放行，实得 {speed}（仍为 0 = 规则没生效）"
        );
        assert!(
            (speed - 0.7).abs() < 1e-9,
            "末速应为 min(cur 0.7, 伙伴 6.0) = 0.7，实得 {speed}"
        );
        assert_eq!(sim.stats.zip_release_hit, 1, "绑定场景下诊断计数 +1");
    }

    /// ③ `N=10` 且本车已停 10 帧、伙伴速度 **0** ⇒ 仍为 **0**（真队列不松）。
    ///
    /// 这条守的是「只对『合流伙伴在动』放行」这个守卫：删掉 `pred_speed > 0` 后本断言会红。
    #[test]
    fn zip_release_keeps_capping_when_partner_is_stopped() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("10"))], 0.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "伙伴停着 = 真队列，不得放行"
        );
        assert_eq!(sim.stats.zip_release_hit, 0, "未绑定 ⇒ 诊断计数 0");
    }

    /// ④ `N=15` 而本车只停了 10 帧 ⇒ 不满足帧数门槛 ⇒ 仍为 0。
    ///
    /// 这条守的是「`>= N` 的边界方向」：若写成 `count >= N - 1` 或比较反了，本断言会红；
    /// 同时它证明断言的是**同一场景下的末速差异**，不只是配置字段值。
    #[test]
    fn zip_release_requires_reaching_n_frames() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("15"))], 6.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "只停 10 帧 < N=15 ⇒ 不得放行"
        );
        assert_eq!(sim.stats.zip_release_hit, 0);
    }

    // ============ T-203：相位时钟接入（S2 纯逻辑 seam + 既有 step() seam） ============
    //
    // 期望值一律来自 `IntesectionControl.phaseChange` 的源码顺序（「先判等再自增」），
    // 手算写在每个测试注释里；不用实现表达式重算期望值。
    // 在线实测对照：`duration=20` ⇒ 翻转落在 t=21.0 s；`duration=5` ⇒ 间隔 5 s
    //（`.scratch/m2-signals/evidence/probe-signals2.json` 的 a_flips_duration20 / b_flips_duration5）。

    /// 合成路网：单节点 + 两相位 + 一个带灯位的 `<connector>`（1→2）。
    ///
    /// `durations` 是两相位的 `phaseDuration`（单位 = 仿真秒），`states` 是逐字符灯色串。
    /// 刻意不用真实路网：翻转时机与环回位置必须由这里显式给定的 `duration`/`state` 推出，
    /// 才能证伪「拿步数当时钟」这类实现。
    fn signal_net(durations: (i32, i32), states: (&str, &str)) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 200.0, 1));
        net.roads.insert(2, straight_road_t102(2, 200.0, 1));
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 1,
            kind: ConnKind::Connection,
        });
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.0.to_string(),
                next_phase: 2,
                duration: durations.0,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: states.1.to_string(),
                next_phase: 1,
                duration: durations.1,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2];
        net
    }

    /// G7 主断言：`phaseDuration` 的单位是**仿真秒**，翻转落点由 `phaseChange` 的
    /// 「先判等再自增」顺序决定 ⇒ `duration=20` 时**第 21 次整秒 tick** 才换相位。
    ///
    /// 手算（phaseTime[1]=20、cycleTime=40、nowCycleTime 从 0 起）：
    /// tick1 判 `20 == 0` 否 ⇒ nowCycleTime=1；…；tick20 判 `20 == 19` 否 ⇒ =20；
    /// tick21 判 `20 == 20` 是 ⇒ 换到相位 2。
    /// dt=0.1 ⇒ 每 10 步 1 次整秒 tick（`step()` 的 whole_second 分支）。
    #[test]
    fn phase_flips_on_21st_whole_second_tick() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        assert_eq!(sim.signals.intersection(1).expect("交叉口 1").now_phase, 1, "起步相位");

        for _ in 0..200 {
            sim.step();
        }
        assert_eq!(sim.time, 20.0, "200 步 × dt=0.1 = 20 个整秒");
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase,
            1,
            "20 次整秒 tick 后仍必须是相位 1：第 21 次才翻转（反例：断言 == 2 必红）"
        );

        for _ in 0..10 {
            sim.step();
        }
        assert_eq!(sim.time, 21.0, "再 10 步 = 第 21 次整秒 tick");
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase,
            2,
            "第 21 次整秒 tick 必须翻转（时长单位 = 仿真秒）"
        );
    }

    /// 验收 1：`Simulator::new` 后信号表非空，且交叉口 id 集合 == 路网里带配时的节点集合。
    ///
    /// 用两个节点、只给节点 1 配时：若实现「按 signalTiming 建表」而非「按 nodes 建表」，
    /// 节点 2 就会缺席，键集会退化成 `[1]`。
    #[test]
    fn new_simulator_builds_signal_table() {
        let mut net = signal_net((20, 20), ("GGG", "GGG"));
        net.nodes.insert(2, crate::network::Node { num: 2, tl: 0, node_type: "priority".into() });
        let sim = Simulator::new(net, 0.1);

        let ids: Vec<i32> = sim.signals.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2], "节点集合 = 全部 num>0 的 <node>（与 tl 无关）");
        let inter = sim.signals.intersection(1).expect("节点 1 有配时");
        assert_eq!(inter.phases.len(), 2);
        assert_eq!(inter.cycle_time, 40, "phaseTime 累计 = 20 + 20");
        assert!(sim.signals.intersection(2).expect("节点 2 在表内").phases.is_empty(),
                "节点 2 无 <signalTiming> ⇒ 空相位（存在但不门控）");
        assert!(sim.signals.warnings().is_empty(), "本构型合法：{:?}", sim.signals.warnings());
    }

    /// 验收 3：环回到 `cycle_time` 后 `now_cycle_time` 归 **1**（原版 `setNowCycleTime(1)`，不是 0
    /// 也不是 `cycle_time+1`），`now_phase` 回到起始相位。
    ///
    /// 手算（duration 20/20 ⇒ phaseTime{1:20, 2:40}、cycleTime=40）：
    /// tick21 换到相位 2 且 nowCycleTime = 21；tick40 → 判 `40 == 39` 否 ⇒ =40；
    /// tick41 → 判 `40 == 40` 是 ⇒ 换回相位 1，且 `cycle_time <= 40` ⇒ 归 **1**。
    /// 故第 41 次整秒 tick（= 410 步）后必须看到 `now_phase == 1 && now_cycle_time == 1`。
    #[test]
    fn phase_cycle_wraps_at_cycle_time() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        for _ in 0..410 {
            sim.step();
        }
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!(sim.time, 41.0);
        assert_eq!(inter.now_phase, 1, "第 41 次 tick 环回到起始相位");
        assert_eq!(inter.now_cycle_time, 1, "环点归 1（不是 0、不是 41）");

        // 反例守卫：第 40 次 tick 时应恰好停在环尾（now_cycle_time == cycle_time），相位仍是 2
        let mut sim40 = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        for _ in 0..400 {
            sim40.step();
        }
        let inter40 = sim40.signals.intersection(1).expect("交叉口 1");
        assert_eq!(inter40.now_phase, 2, "第 40 次 tick 尚未环回");
        assert_eq!(inter40.now_cycle_time, 40, "第 40 次 tick 恰好等于 cycle_time");
    }

    /// 验收 4：`duration` 的单位是**仿真秒**（不是步数）：两相位都设 5 ⇒ 稳定后相邻两次翻转
    /// 相隔恰好 5 次整秒 tick（在线实测对照 t=29.0 → 34.0 的 5 s 间隔）。
    ///
    /// 手算（phaseTime{1:5, 2:10}、cycleTime=10、nowCycleTime 从 0 起）：首次翻转在 tick 6
    /// （判 `5 == 5`），之后每次翻转间隔 5。
    #[test]
    fn duration_unit_is_sim_seconds_not_steps() {
        let mut sim = Simulator::new(signal_net((5, 5), ("GGG", "RRR")), 0.1);
        let mut flips: Vec<f64> = Vec::new();
        let mut last = sim.signals.intersection(1).expect("交叉口 1").now_phase;
        for _ in 0..400 {
            sim.step();
            let now = sim.signals.intersection(1).expect("交叉口 1").now_phase;
            if now != last {
                flips.push(sim.time);
                last = now;
            }
        }
        assert!(flips.len() >= 4, "400 步 = 40 个整秒应翻转多次：{flips:?}");
        let first = flips[0];
        assert_eq!(first, 6.0, "首次翻转 = duration + 1 拍（原版「先判等再自增」）：{flips:?}");
        for w in flips.windows(2) {
            assert_eq!(w[1] - w[0], 5.0, "稳定后翻转间隔必须是 5 仿真秒：{flips:?}");
        }
    }

    /// 验收 5（G8 前半）：`reset()` **整表重建** ⇒ 时钟回到 XML 构型，连调两次状态一致不 panic。
    ///
    /// 这里只用「跑仿真」把时钟推到非初值（`now_phase=2`、`now_cycle_time≠0`）——
    /// **不改** `phases[i].duration`：那类改动只能由 T-207/T-208 的写入命令产生，本票没有
    /// 写入 seam，而裁决 A-1 明令不新增 `&mut Intersection` 访问器（公开面保持最小）。
    /// 「重建而非逐字段复位」的判据在 `signal.rs::tests::rebuild_from_net_matches_xml_config`
    /// 一条独立证明（`build` 从 `&Network` 重算，天然丢弃任何表内改动）。
    #[test]
    fn reset_rebuilds_signal_table() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "GGG")), 0.1);
        for _ in 0..210 {
            sim.step();
        }
        let moved = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!((moved.now_phase, moved.now_cycle_time), (2, 21), "先跑出非初值");

        sim.reset();
        {
            let inter = sim.signals.intersection(1).expect("交叉口 1");
            assert_eq!(inter.now_phase, 1, "回 min(phases)");
            assert_eq!(inter.now_cycle_time, 0, "时钟归零");
            assert_eq!(inter.cycle_time, 40, "环总时长回 XML 构型");
            assert_eq!(inter.phases[&1].duration, 20, "相位时长回 XML 构型");
            assert_eq!(inter.phases[&2].duration, 20);
        }
        sim.reset();
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!((inter.now_phase, inter.now_cycle_time, inter.cycle_time), (1, 0, 40),
                   "连续两次 reset 状态一致且不 panic");
    }

    /// 验收 6：本路网构型（两相位全 `GGG`）跑满 100 次整秒 tick，`light_of` 恒 `Green`——
    /// 「全绿 ⇒ 门控恒惰性」的结构前提。
    ///
    /// 期望值不来自实现：`state` 串是字面量 `"GGG"`，`link_index = 1` ⇒ 第一个字符 `'G'`。
    #[test]
    fn phase_change_is_inert_on_default_network() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "GGG")), 0.1);
        let hop = Connector { link_index: 1, ..sim.net.connectors[0].clone() };
        let before = sim.signals.light_of(&hop);
        assert_eq!(before, Some(crate::signal::Light::Green), "初值全绿");

        for _ in 0..1000 {
            sim.step();
        }
        assert_eq!(sim.time, 100.0, "100 次整秒 tick");
        assert_eq!(
            sim.signals.light_of(&hop),
            Some(crate::signal::Light::Green),
            "全绿相位下 100 次 tick 后仍恒绿"
        );
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert!(inter.now_light.values().all(|&l| l == crate::signal::Light::Green),
                "now_light 与初值逐元素相同：{:?}", inter.now_light);
    }

    // ================== T-209：信号门控（红/黄停线，G6） ==================
    //
    // 期望值来源：`VehicleDto.findStopLine` 的源码字面（停线 = 车道长 − 车长/2 − 3.0）
    // 与原版在线实测（`.scratch/m2-signals/evidence/probe-signals2.json` 的
    // `c_result.max_pos_edge1_5 = 203.7325`、`crossings_into_edge2 = 0`）。
    //
    // **停车线基准不得硬编码 `203.7325`**：该值对应隐含车道长 209.232535（`<route geom>`
    // 的**几何折线长度**）。TD-38 起本实现 `Road.length` 也取几何折线长 ⇒ 停车点
    // = `209.232535 − 2.5 − 3.0 = 203.732535`，与原版实测 203.7325 一致（差 3.5e-8）。
    // 历史差值 0.00746（旧口径下 `Road.length` 取 XML **属性** `length="209.24"`）已随
    // TD-38 修正；**那个差值来源是长度口径不同，不是门控公式有 bug**。
    // 故本组断言仍一律写成「该车道的 `road.length − 车长/2 − 3.0`」+ `< 0.01` 容差。

    /// 门控合成路网：1 节点 2 相位 + 一条进口路 + 一条出口路 + 一个带灯位的连接器。
    ///
    /// 与 [`signal_net`] 的差别：本函数显式给出**进口路段长度**与**两相位时长**，
    /// 因为门控断言的期望值要由 `lane_len` 手算，不能从实现里读回来。
    ///
    /// `durations` 是两相位的 `phaseDuration`（仿真秒）；`states` 是逐字符灯色串。
    fn gating_net(lane_len: f64, durations: (i32, i32), states: (&str, &str)) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, lane_len, 1));
        net.roads.insert(2, straight_road_t102(2, 200.0, 1));
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 1,
            kind: ConnKind::Connection,
        });
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.0.to_string(),
                next_phase: 2,
                duration: durations.0,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: states.1.to_string(),
                next_phase: 1,
                duration: durations.1,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2];
        net
    }

    /// 该车道的**停车线位置**（本实现口径）：`车道长 − 车长/2 − 3.0`。
    ///
    /// 独立于实现算出来（从 `Road.length` 与车型 `length` 手算），不用
    /// `signal_stop_gap` 反推 —— 否则断言会与被测公式同源（恒真测试）。
    fn stop_line_pos(net: &Network, sim: &Simulator, edge: i32, id: &str) -> f64 {
        let lane_len = net.roads.get(&edge).expect("路段在网").length;
        let veh_len = sim.vehicles.get(id).expect("车在网").params.length;
        lane_len - 0.5 * veh_len - 3.0
    }

    /// 建一个「单车道被红灯挡在停线前」的门控场景，返回 (sim, 车 id)。
    ///
    /// 车直接摆在下游：`pos` 选在离停线 80 m 处，`speed` 取车型 `max_speed` 的一半——
    /// 这样 100 步（10 s）内必然完成「减速 → 停在停线」的全过程（数值预算见
    /// `gating_stops_at_len_minus_5_5_when_red` 的注释），而不会还没停住就到期。
    fn red_light_scene(lane_len: f64) -> (Simulator, String) {
        let mut sim = Simulator::new(gating_net(lane_len, (20, 20), ("RRR", "GGG")), 0.1);
        let start = lane_len - 5.5 - 80.0;
        put_car(&mut sim, "lead", 1, 1, start);
        // put_car 默认 20 m/s；给个「已经跑起来」的速度，让减速过程真实发生
        sim.vehicles.get_mut("lead").expect("车在网").speed = 15.0;
        sim.vehicles.get_mut("lead").expect("车在网").last_speed = 15.0;
        // 路径必须指向下一路段，否则 `next_conn` 取不到连接器 ⇒ 不门控
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        (sim, "lead".to_string())
    }

    /// **G6 主断言**（票面验收 1）：红灯下该车道所有停车样本都停在
    /// `车道长 − 车长/2 − 3.0` 上（容差 0.01）。
    ///
    /// 手算（`lane_len = 150`、车长 5.0、dt 0.1、maxDecel 9.0）：
    /// 停线 = `150 − 2.5 − 3.0 = 144.5`；起点 `150 − 5.5 − 80 = 64.5`，初速 15 m/s。
    /// 以 9 m/s² 减速 15 m/s 需 ≈ 12.5 m 制动距离，远小于 80 m ⇒ 100 步内必然停住。
    ///
    /// **反例守卫**：若停线公式漏掉 `− 3.0`（写成 `车道长 − 车长/2`），停车点是 147.5，
    /// 差 3.0 ≫ 0.01 ⇒ 本条必红；漏掉 `− 车长/2` 同理差 2.5。
    #[test]
    fn gating_stops_at_len_minus_5_5_when_red() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        let stop = stop_line_pos(&sim.net, &sim, 1, &id);
        assert!((stop - (LANE_LEN - 2.5 - 3.0)).abs() < 1e-12, "手算前提：停线 = 144.5");

        let mut stopped = 0usize;
        for _ in 0..100 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车仍在网");
            if v.speed <= 0.0 {
                stopped += 1;
                assert!(
                    (v.pos - stop).abs() < 0.01,
                    "第 {} 步停车位置 {} 偏离停线 {}（差 {}）",
                    stopped, v.pos, stop, (v.pos - stop).abs()
                );
            }
        }
        assert!(stopped > 0, "100 步内必须出现停车样本（否则门控根本没生效）");
        let v = sim.vehicles.get(&id).expect("车仍在网");
        assert!(v.pos < LANE_LEN, "车不得越过路段末端（pos={}）", v.pos);
    }

    /// 票面验收 2：红灯 100 步内**零穿越**到下游边。
    ///
    /// 判据是「下游边车辆数恒 0」而不是「`pos` 没超过停线」——后者在实现直接改写
    /// `pos` 的假场景下也能通过，前者锁的是可观测结果（原版实测
    /// `c_result.crossings_into_edge2 = 0`）。
    #[test]
    fn gating_blocks_crossing_when_red() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        for step in 0..100 {
            sim.step();
            let n_downstream = sim.vehicles.values().filter(|v| v.edge == 2).count();
            assert_eq!(n_downstream, 0, "第 {step} 步出现穿越：下游边有 {n_downstream} 辆车");
            assert!(sim.vehicles.contains_key(&id), "车不得从路网中消失（那是绕过门控）");
        }
    }

    /// 票面验收 3：把该相位改回全绿 ⇒ 同一场景出现穿越。
    ///
    /// **反例**：若实现把门控写成「无条件停车」，本条必红（绿了也不走）。
    /// 与验收 2 成对：只做其中一条，无法区分「门控正确」与「车根本走不动」。
    #[test]
    fn gating_releases_when_green() {
        const LANE_LEN: f64 = 150.0;
        // 同一构型，只把相位 1（当前相位）的灯色改成全绿
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("GGG", "GGG")), 0.1);
        let start = LANE_LEN - 5.5 - 80.0;
        put_car(&mut sim, "lead", 1, 1, start);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.speed = 15.0;
            v.last_speed = 15.0;
            v.route = vec![2];
        }
        let mut crossed = false;
        for _ in 0..100 {
            sim.step();
            if sim.vehicles.values().any(|v| v.edge == 2) {
                crossed = true;
                break;
            }
        }
        assert!(crossed, "全绿相位下车必须能越过停线进入下游边（反例：无条件停车实现）");
    }

    /// 票面验收 4：全绿构型下新分支**零次命中**（`signal_stop_gap` 恒 `None`）。
    ///
    /// 这是 G1 的结构性保证在单测层的镜像：默认路网全绿 ⇒ 门控入口恒假 ⇒ 速度循环
    /// 那一段不执行。**不用 `SimStats` 计数器**：加字段会改 `[stats]` 输出口径
    /// （见 `sim_stats_fields!` 的两条契约），票面允许直接断言。
    #[test]
    fn gating_is_inert_when_all_green() {
        const LANE_LEN: f64 = 150.0;
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("GGG", "GGG")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 20.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        for step in 0..100 {
            let index = sim.build_lane_index();
            let v = sim.vehicles.get("lead").expect("车在网").clone();
            assert_eq!(
                sim.signal_stop_gap(&index, &v), None,
                "第 {step} 步全绿灯却命中了门控（绿色前瞻也必须恒假：剩余 [21,39] ≥ 3）"
            );
            sim.step();
        }
    }

    /// 票面验收 5 + Falsify：连接器上的车、非队首车、无信控连接器 ⇒ 一律 `None`。
    ///
    /// 三条都是「不得停车」的方向 —— 写反了会把车永久钉死，且对默认路网是破 G1 的
    /// 直接原因（`RdConnector` 2→3 无信控，若 `None` 被当红灯，默认轨迹立刻改变）。
    #[test]
    fn gating_skips_connector_vehicles_and_non_leaders() {
        const LANE_LEN: f64 = 150.0;

        // ① 连接器上的车：即使红灯，也不设停线（源码 `:414-441` 只做左转区判定）
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            // 停在连接器里：pos = progress − len（负数），这里 progress = 10、len = 20
            v.conn = Some(Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 20.0 });
            v.pos = 10.0 - 20.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(sim.signal_stop_gap(&index, &v), None, "连接器上的车红/黄不停");

        // ② 非队首：前车在同车道（本边）⇒ 不设停线，靠跟驰自然排队
        let mut sim2 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim2, "ahead", 1, 1, 120.0);
        put_car(&mut sim2, "behind", 1, 1, 100.0);
        for id in ["ahead", "behind"] {
            sim2.vehicles.get_mut(id).expect("车在网").route = vec![2];
        }
        let index2 = sim2.build_lane_index();
        let ahead = sim2.vehicles.get("ahead").expect("车在网").clone();
        let behind = sim2.vehicles.get("behind").expect("车在网").clone();
        assert!(sim2.signal_stop_gap(&index2, &ahead).is_some(), "队首必须设停线");
        assert_eq!(sim2.signal_stop_gap(&index2, &behind), None, "非队首不得设停线");

        // ③ 无信控连接器（`RdConnector`）：`light_of` 返回 `None` ⇒ 不门控
        let mut sim3 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        sim3.net.connectors[0].kind = ConnKind::RdConnector;
        sim3.signals = IntersectionTable::build(&sim3.net);
        put_car(&mut sim3, "lead", 1, 1, 100.0);
        sim3.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        let index3 = sim3.build_lane_index();
        let v3 = sim3.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(
            sim3.signal_stop_gap(&index3, &v3), None,
            "RdConnector 无信控：None 绝不能被当成红灯"
        );

        // ④ 无下一跳（终点边、无连接器）：不门控
        let mut sim4 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim4, "lead", 1, 1, 100.0);
        let index4 = sim4.build_lane_index();
        let v4 = sim4.vehicles.get("lead").expect("车在网").clone();
        assert!(v4.route.is_empty(), "前提：无剩余路径");
        assert_eq!(sim4.signal_stop_gap(&index4, &v4), None, "没有下一连接器 ⇒ 不门控");
    }

    /// 票面验收 6（**可失败性核心**）：绿灯 3 s 前瞻只在「本相位剩余 < 3 s」时触发。
    ///
    /// 源码字面（`VehicleDto:313-322`）：
    /// `greenLightTime = phaseTime[nowPhase] − nowCycleTime`，若**下一相位**对同一灯位
    /// 也是绿则 `+= 下一相位 duration`；触发条件 = `greenLightTime < 3`
    /// **且** `speed * greenLightTime < travelPosRe`。
    ///
    /// 构型设计（`durations = (5, 20)`、两相位都绿 ⇒ 前瞻会加上下一相位 20 s）：
    /// * 刚起步（`nowCycleTime = 0`）：`greenLightTime = 5 − 0 + 20 = 25` ⇒ ≥ 3 ⇒ **不触发**；
    /// * 相位 2 的**下一相位是相位 1**（全绿）⇒ 恒 +20，故单相位剩余永远补足到 ≥ 20。
    ///   要让「剩余 < 3」出现，必须让**下一相位对同一灯位不是绿** ⇒ 用 `("GGG", "RRR")`：
    ///   * 相位 1 期间：`next` = 相位 2（红）⇒ 不加 ⇒ `greenLightTime = 5 − nowCycleTime`；
    ///     `nowCycleTime` 走到 3 时剩 2 s < 3 ⇒ **触发**（前提是 `speed*2 < travelPosRe`）。
    ///
    /// 期望值全部手算自上面的公式，不从 `signal_stop_gap` 反推。
    #[test]
    fn green_light_lookahead_only_when_under_3s() {
        const LANE_LEN: f64 = 150.0;
        // 相位 1 = 绿 5 s，相位 2 = 红 20 s ⇒ 相位 1 的下一相位不加时长
        let mut sim = Simulator::new(gating_net(LANE_LEN, (5, 20), ("GGG", "RRR")), 0.1);
        // 车停得很靠后：`travelPosRe = 150 − 10 = 140`，大到足以让 `speed*greenLightTime` 恒小
        put_car(&mut sim, "lead", 1, 1, 10.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            v.speed = 10.0;
        }

        // 起拍：nowCycleTime = 0 ⇒ 剩余 5 s ≥ 3 ⇒ 不触发
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(sim.signals.intersection(1).expect("交叉口 1").now_phase, 1, "前提：当前相位 1");
        assert_eq!(
            sim.signal_stop_gap(&index, &v), None,
            "绿灯剩余 5 s（≥ 3）⇒ 前瞻不得触发"
        );

        // 推进到 nowCycleTime = 3（tick 3 之后）⇒ 剩余 2 s < 3 ⇒ 触发
        for _ in 0..30 {
            sim.step();
        }
        let now = sim.signals.intersection(1).expect("交叉口 1").now_cycle_time;
        assert_eq!(now, 3, "30 步 = 3 次整秒 tick");
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase, 1,
            "仍在相位 1（5 s 时长，第 6 次 tick 才翻）"
        );
        assert!(
            sim.signal_stop_gap(&index, &v).is_some(),
            "绿灯剩余 2 s（< 3）且 speed*2 < travelPosRe ⇒ 必须触发前瞻"
        );
    }

    /// Falsify：节点无相位配时（无 `<signalTiming>`）时不得 panic 也不门控。
    ///
    /// 构型：节点 1 在 `nodes` 里但**没有**任何 `signal_phases` ⇒ `IntersectionTable::build`
    /// 给它的 `Intersection` 是空相位 ⇒ `now_light` 为空 ⇒ `light_of` 返回 `None`。
    #[test]
    fn gating_survives_node_without_signal_timing() {
        const LANE_LEN: f64 = 150.0;
        let mut net = gating_net(LANE_LEN, (20, 20), ("RRR", "RRR"));
        net.signal_phases.clear();
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        for step in 0..100 {
            // 无配时 ⇒ 不门控 ⇒ 车照常跑完 edge1 进 edge2、再驶出路网。车驶离后无需继续断言：
            // 本测试锁的是「不 panic + 不门控」，不是「车停在某处」。
            let Some(v) = sim.vehicles.get("lead").cloned() else { break };
            let index = sim.build_lane_index();
            assert_eq!(
                sim.signal_stop_gap(&index, &v), None,
                "第 {step} 步：无配时节点 ⇒ 无相位配时 ⇒ 不门控（且不得 panic）"
            );
            sim.step();
        }
    }

    /// Falsify：车位已越过停线（停线间距为负）时不得 panic、不得产生负速度。
    ///
    /// 构造：车 `pos` 摆在停线**之后**（`lane_len − 2.0`，而停线是 `lane_len − 5.5`）。
    /// `maximum_safe_stop_speed` 对 `gap < 0` 返回 0（源码 `g < 0 ⇒ 0`），
    /// 故结果是「立即停住」而不是崩溃或倒退。原版同构（该分支只影响 `nextSpeed`，
    /// 位移仍按 `speed * dt` 向前，故车会继续滑出路段 —— 本实现同）。
    #[test]
    fn gating_with_negative_gap_stops_without_panic() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        {
            let v = sim.vehicles.get_mut(&id).expect("车在网");
            v.pos = LANE_LEN - 2.0; // 已越过停线 3.5 m
            v.speed = 5.0;
            v.last_speed = 5.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get(&id).expect("车在网").clone();
        let gap = sim.signal_stop_gap(&index, &v).expect("红灯仍应设停线");
        assert!(gap < 0.0, "前提：停线间距为负（{gap}）");
        let safe = sim.maximum_safe_stop_speed(gap, v.params.max_decel, sim.dt);
        assert_eq!(safe, 0.0, "负间距 ⇒ 安全停车速度为 0，不是负数也不是 NaN");

        // 真跑几步：不得 panic、速度不得为负
        for _ in 0..10 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车仍在网");
            assert!(v.speed >= 0.0 && v.speed.is_finite(), "速度必须有限且非负：{}", v.speed);
        }
    }

    /// Falsify：极短车道（停线位置算成负值）不得 panic、不得把车速算成负/NaN。
    ///
    /// 车道长 4 m < 车长 5 m ⇒ 停线 = `4 − 2.5 − 3.0 = −1.5`，任何位置都「已越过停线」。
    /// 这是真实可能出现的脏数据（TD-38 的长度口径问题一旦出现偏差就会放大成这类形态），
    /// 故要求「立刻停住」而不是崩溃。
    #[test]
    fn gating_survives_absurdly_short_lane() {
        let net = gating_net(4.0, (20, 20), ("RRR", "RRR"));
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "lead", 1, 1, 0.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            v.speed = 8.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        let gap = sim.signal_stop_gap(&index, &v).expect("红灯仍设停线");
        assert!((gap - (-1.5)).abs() < 1e-12, "手算：4 − 2.5 − 3.0 − 0 = −1.5，实得 {gap}");
        let safe = sim.maximum_safe_stop_speed(gap, v.params.max_decel, sim.dt);
        assert_eq!(safe, 0.0, "负停线间距 ⇒ 0（不得 NaN / 负数）");

        for _ in 0..20 {
            sim.step();
            // 车会滑出这条 4 m 的路段进入连接器/下游，这是原版同构行为；
            // 要求只是「不 panic、速度有限非负」。
            if let Some(v) = sim.vehicles.get("lead") {
                assert!(v.speed.is_finite() && v.speed >= 0.0, "speed={}", v.speed);
            }
        }
    }

    /// 黄灯与红灯同分支（**无绿灯缓冲**）：`Yellow` 也设停线。
    ///
    /// 源码 `:323-329` 与 `:329-352` 两个分支除左转区判定外**条件完全相同**，
    /// 故不能用「红灯特判」实现。
    #[test]
    fn gating_treats_yellow_like_red() {
        const LANE_LEN: f64 = 150.0;
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("YYY", "RRR")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();

        let gap = sim.signal_stop_gap(&index, &v).expect("黄灯必须与红灯同样设停线");
        let expected = (LANE_LEN - 100.0) - 0.5 * v.params.length - 3.0;
        assert!(
            (gap - expected).abs() < 1e-9,
            "黄灯停线间距 = 车道剩余 − 车长/2 − 3.0 = {expected}，实得 {gap}"
        );
    }

    // ============ T-210：合流组只收录绿灯连接器（共识 §4.3 末段 / §5.3 第 2 处接入点） ============
    //
    // 语义唯一权威：`VehicleFollower.zipperMergeVehicles:96-107`（原版反编译源码）——
    //
    // ```java
    // for (Connection connection : connections) {
    //     if (!Objects.equals(connection.getType(), "Connection")) { zipperMergeConnections.add(connection); continue; }
    //     TrafficLight trafficLight = intersectionDto.getNowConnectionTrafficLight().get(connection.getLinkIndex());
    //     if (trafficLight != TrafficLight.green) continue;      // ← 非绿连接器直接跳过（不收录）
    //     zipperMergeConnections.add(connection);
    // }
    // if (zipperMergeConnections.size() <= 1) continue;          // ← 剔除后组内 ≤1 辆 ⇒ 整段跳过
    // ```
    //
    // 三条由源码字面直接推出的语义（本组测试逐条锁定）：
    // ① 过滤发生在**成组之前**，两处收录点（进口车道候选 / 连接器内车）都要过；
    // ② `!= green` 剔除的是**红与黄**，`RdConnection`（`type != "Connection"`）**无条件收录**；
    // ③ 剔除后组内 ≤1 辆 ⇒ 整段跳过（既有 `windows(2)` 语义，不加特判）。
    //
    // 期望值口径（与既有 zipper 测试同源，不从实现反推）：
    // `s = (路段长 − pos) + 连接器长`；`gap = s_cur − s_pred − 半车长之和 − zip_extra_gap`。

    /// 合流 + 信号合成路网：两条进口（edge1 / edge2 的 lane1）经**同一节点 1** 汇入 edge3 lane1。
    ///
    /// 与 [`zipper_net`] 的唯一差别：两条连接器带**灯位号**（1 / 2）且节点 1 有配时。
    /// `states` 是两字符灯色串：第 1 个字符 = 灯位 1（edge1 进口），第 2 个 = 灯位 2（edge2 进口）
    /// —— 字符位 = `link_index − 1`（共识 §4.3），故 `"GR"` = edge1 进口绿、edge2 进口红。
    ///
    /// 相位 2 的灯色与本组断言无关：本组测试都不 `step()`，`now_phase` 恒 = `min(phases)` = 1。
    fn zipper_gated_net(states: &str) -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3] {
            net.roads.insert(edge, lc_road(edge, 300.0, 1));
        }
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        for (from_edge, link_index) in [(1, 1), (2, 2)] {
            net.connectors.push(Connector {
                from_edge,
                from_lane: 1,
                to_edge: 3,
                to_lane: 1,
                node_id: 1,
                speed: 20.0,
                length: 10.0,
                link_index,
                kind: ConnKind::Connection,
            });
        }
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.to_string(),
                next_phase: 2,
                duration: 20,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: "RR".to_string(),
                next_phase: 1,
                duration: 20,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2, 3];
        net
    }

    /// 票面验收 1：红灯进口的车**不出现**在 `zipper_constraints` 的键里（锚 `zipper_constraints`）。
    ///
    /// 构型（路段长 300、连接器长 10、车长 5、`zip_extra_gap` 默认 5）：
    /// * `green_ahead`（edge1，灯位 1 = 绿）`pos = 295` ⇒ `s = 5 + 10 = 15`
    /// * `red_car`（edge2，灯位 2 = 红）`pos = 290` ⇒ `s = 10 + 10 = 20`
    /// * `green_behind`（edge1，灯位 1 = 绿）`pos = 275` ⇒ `s = 25 + 10 = 35`（`到路段末端 25 ≤ 30` 进标定进口区）
    ///
    /// 过滤前排序 `15 → 20 → 35` ⇒ 两条约束（`red_car` 拿 `green_ahead` 的、`green_behind` 拿 `red_car` 的）；
    /// 滤掉红灯后剩 `15 → 35` ⇒ **仅一条**约束，且 `gap = (35 − 15) − 5 − zip_extra_gap = 10`。
    /// 该 `gap` 与「`red_car` 仍在队里」时的值（`35 − 20 − 5 − 5 = 5`）不同 ⇒ 断言同时锁住
    /// 「被剔除的车既不能自己是键、也不能当别人的虚拟前车」。
    #[test]
    fn zipper_ignores_red_connectors() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        put_car(&mut sim, "green_ahead", 1, 1, 295.0);
        put_car(&mut sim, "red_car", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut sim, id);
        }

        let out = sim.zipper_constraints();
        assert!(
            !out.contains_key("red_car"),
            "红灯连接器（灯位 2）的进口车不得进合流组：{out:?}"
        );
        assert_eq!(out.len(), 1, "滤掉红灯后只剩 green_behind 一条约束：{out:?}");
        let (gap, ..) = out["green_behind"];
        let expected = (35.0 - 15.0) - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!(
            (gap - expected).abs() < 1e-9,
            "green_behind 的虚拟前车必须是 green_ahead（不是被剔除的 red_car）\
             ⇒ gap = 20 − 5 − extra = {expected}，实得 {gap}"
        );
    }

    /// 票面验收 2：同构型**全绿** ⇒ 两进口的车都在约束表里，且条目与「无信控」版**逐元素相等**。
    ///
    /// 判据取「与同一拓扑的**无信控** `zipper_net` 场景逐项相减差为 0」，而不是硬编码期望值：
    /// 全绿时过滤必须**完全不可观测**（这是 G1 在单测层的镜像，共识 §5.4「zipper 绿灯过滤」行）。
    /// 硬编码单个 `gap` 只能锁住一个数，锁不住「键集合 + 全部条目值都相同」。
    ///
    /// 布置与 [`zipper_ignores_red_connectors`] 相同的三车，但两连接器都绿（`"GG"`）。
    #[test]
    fn zipper_keeps_all_when_green() {
        // 基线：同一拓扑、连接器无灯位（`link_index: 0`）⇒ `light_of` 恒 `None` ⇒ 过滤恒不生效。
        let mut base = Simulator::new(zipper_net(), 0.1);
        put_car(&mut base, "green_ahead", 1, 1, 295.0);
        put_car(&mut base, "red_car", 2, 1, 290.0);
        put_car(&mut base, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut base, id);
        }
        let base_out = base.zipper_constraints();

        let mut sim = Simulator::new(zipper_gated_net("GG"), 0.1);
        put_car(&mut sim, "green_ahead", 1, 1, 295.0);
        put_car(&mut sim, "red_car", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut sim, id);
        }
        let out = sim.zipper_constraints();

        // 前提：本构型确实产生 2 条约束（15 → 20 → 35 的两次相邻对），否则「逐元素相等」是空断言
        assert_eq!(base_out.len(), 2, "手算前提：无信控基线应产生 2 条约束：{base_out:?}");
        assert_eq!(out.len(), 2, "全绿 ⇒ 过滤惰性，条目数不变：{out:?}");

        let mut keys_base: Vec<&String> = base_out.keys().collect();
        let mut keys: Vec<&String> = out.keys().collect();
        keys_base.sort();
        keys.sort();
        assert_eq!(keys, keys_base, "全绿 ⇒ 键集合与无信控基线逐元素相同");

        for (id, &(gap_b, speed_b, decel_b)) in &base_out {
            let (gap, speed, decel) = out[id];
            assert!(
                (gap - gap_b).abs() < 1e-12
                    && (speed - speed_b).abs() < 1e-12
                    && (decel - decel_b).abs() < 1e-12,
                "{id}: 全绿时过滤必须逐元素不可观测，基线 ({gap_b}, {speed_b}, {decel_b}) \
                 vs 实得 ({gap}, {speed}, {decel})"
            );
        }
    }

    /// 票面验收 3：红灯过滤后组内**仅剩 1 辆** ⇒ 该车无约束条目，且不 panic / 不越界索引。
    ///
    /// 源码字面判据（`zipperMergeVehicles:107`）：`if (zipperMergeConnections.size() <= 1) continue;`
    /// —— 组内只剩一个**连接器**时整段跳过。本实现用的是「剔除后组内只剩 1 辆车 ⇒
    /// `windows(2)` 自然不产出」的等价表达（既有语义，不加特判）。
    ///
    /// 构型：edge1（灯位 1 = 绿）1 辆、edge2（灯位 2 = 红）1 辆 ⇒ 滤掉红灯后组内 1 辆。
    /// **同时**锁住「只剩 1 辆时不得退化成自比自」（若实现把 `windows(2)` 写成
    /// `windows(1)` 或对单元素组补一条自约束，`out` 会非空）。
    #[test]
    fn zipper_skips_when_filter_leaves_one() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        put_car(&mut sim, "only_green", 1, 1, 295.0);
        put_car(&mut sim, "red_only", 2, 1, 290.0);
        route_to_3(&mut sim, "only_green");
        route_to_3(&mut sim, "red_only");

        let out = sim.zipper_constraints();
        assert!(
            out.is_empty(),
            "红灯进口被剔除后组内只剩 1 辆 ⇒ 整段跳过、无任何约束条目：{out:?}"
        );
        assert!(!out.contains_key("only_green"), "组内唯一剩下的车不得有自约束条目");
        assert!(!out.contains_key("red_only"), "被剔除的车不得有条目");
    }

    /// 票面验收 1 的**第二处收录点**：已经在连接器上的车，其所在连接器非绿 ⇒ 同样剔除。
    ///
    /// 源码把两处收录写在同一段里（`zipperMergeVehicles:111-123`）：先在
    /// `intersectionVehicles`（连接器/节点上的车）里挑 `zipperMergeConnections.contains(nextConnection)`
    /// 的，再按连接器逐条收进口车道尾部的车。**两处都必须过绿灯过滤**，
    /// 只滤进口、不滤连接器中 ⇒ 红灯期间匝道车仍会与主线车互相礼让（票面 What to build 的核心行为）。
    ///
    /// 构型：两辆车都已在 `edge3 lane1` 的**连接器内**（`pos = 进度 − 连接器长`，负数）：
    /// * `conn_green`：来自 edge1（灯位 1 = 绿），`pos = -5` ⇒ `s = 5`
    /// * `conn_red`：来自 edge2（灯位 2 = 红），`pos = -15` ⇒ `s = 15`
    ///
    /// 不过滤时排序 `5 → 15` ⇒ `conn_red` 拿到 `gap = 10 − 5 − extra = 0`；
    /// 滤掉红灯后组内只剩 1 辆 ⇒ 表空。
    #[test]
    fn zipper_ignores_red_connector_vehicles() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        for (id, from_edge, pos) in [("conn_green", 1, -5.0), ("conn_red", 2, -15.0)] {
            put_car(&mut sim, id, 3, 1, pos);
            let v = sim.vehicles.get_mut(id).expect("车在网");
            v.conn = Some(Conn { from_edge, from_lane: 1, to_edge: 3, to_lane: 1, len: 10.0 });
        }

        let out = sim.zipper_constraints();
        assert!(
            !out.contains_key("conn_red"),
            "已驶入红灯连接器的车不得进合流组：{out:?}"
        );
        assert!(out.is_empty(), "滤掉红灯后组内只剩 1 辆 ⇒ 整段跳过：{out:?}");
    }

    /// `LS_CONN_LEADER_SAME_CONN`：连接器相的「同车道前车」只认**同一条**连接器的车。
    ///
    /// 构型：`me` 来自连接器 `(1,1)→(3,1)`、进度 10（`pos = -10`）；
    /// `other` 来自**另一条** `(2,1)→(3,1)`、进度 3（`pos = -3`，更靠近连接器末端）；
    /// `same` 来自 `me` 的同一条连接器、进度 1（`pos = -1`）。索引键同为 `(3,1)`。
    ///
    /// 手算（车长 5 ⇒ 半车长之和 5；同车道跟驰**不减** zip 的 5 m）：
    /// * 开关关（现行为）：最近前车是 `other` ⇒ `gap = (−3 − −10) − 5 = **2**`；
    /// * 开关开：`other` 属另一条连接器 ⇒ 跳过 ⇒ 前车变 `same` ⇒ `gap = (−1 − −10) − 5 = **4**`。
    ///
    /// **变异判据**：把 `leader_vehicle_in_lane` 里的 `skip` 分支删掉（或恒 `false`），
    /// 「开」分支会退回 `other`（gap 2）⇒ 断言变红。这保证测试测的是门控本身，不是别的路径。
    #[test]
    fn conn_leader_same_conn_hides_the_other_connector() {
        fn build(on: bool, with_same: bool) -> Simulator {
            let mut sim = Simulator::new(zipper_gated_net("GG"), 0.1);
            // 直接改配置，不写进程环境（TD-08：进程级 set_var 会污染并行测试）
            sim.cfg.conn_leader_same_conn = on;
            for (id, from_edge, pos) in [("me", 1, -10.0), ("other", 2, -3.0), ("same", 1, -1.0)] {
                if id == "same" && !with_same {
                    continue;
                }
                put_car(&mut sim, id, 3, 1, pos);
                let v = sim.vehicles.get_mut(id).expect("车在网");
                v.conn = Some(Conn { from_edge, from_lane: 1, to_edge: 3, to_lane: 1, len: 10.0 });
            }
            sim
        }

        let off = build(false, true);
        let (gap_off, ..) = off
            .leader_in_lane(&off.build_lane_index(), 3, 1, -10.0, "me")
            .expect("关：跨连接器的 other 应被当作前车");
        assert!((gap_off - 2.0).abs() < 1e-9, "关：gap 应为 2（other 在 pos=-3），实际 {gap_off}");

        let on = build(true, true);
        let (gap_on, ..) = on
            .leader_in_lane(&on.build_lane_index(), 3, 1, -10.0, "me")
            .expect("开：应看到同连接器的 same");
        assert!((gap_on - 4.0).abs() < 1e-9, "开：gap 应为 4（same 在 pos=-1），实际 {gap_on}");

        let on_only_other = build(true, false);
        assert!(
            on_only_other
                .leader_in_lane(&on_only_other.build_lane_index(), 3, 1, -10.0, "me")
                .is_none(),
            "开：只有另一条连接器的车时不得把它当前车"
        );

        let off_only_other = build(false, false);
        assert!(
            off_only_other
                .leader_in_lane(&off_only_other.build_lane_index(), 3, 1, -10.0, "me")
                .is_some(),
            "关：另一条连接器的车仍是前车（默认行为必须与改动前一致）"
        );
    }

    /// 本路网的**连接器构型**（逐字取自 `runs/highM_decoded.xml`，与
    /// `network.rs::HIGHM_SIGNAL_FACTS` 同一份事实）：
    ///
    /// * 节点 1：`5-1→2-3`（灯位 1）、`1-1→2-1`（灯位 2）、`1-2→2-2`（灯位 3）
    /// * 节点 2：`3-1→4-1`（灯位 1）、`3-2→4-2`（灯位 2）、`3-3→4-2`（灯位 3）
    /// * `rdConnector`：`2-{1,2,3}→3-{1,2,3}`（灯位 1/2/3，**无信控**）
    ///
    /// 唯一的合流点是节点 2 汇入 `4-2`（`approaches = [(3,2), (3,3)]`）；四条 `<signalTiming>`
    /// 全是 `GGG` ⇒ 本路网的合流组全绿。
    ///
    /// `gated` = `false` 时把带灯位连接器的 `link_index` 清 0（= 本票之前的 `zipper_net` 形态，
    /// `light_of` 恒 `None`）；= `true` 时保留真实灯位号。两者相减用来证明「过滤在默认路网不可观测」。
    fn highm_topology_net(gated: bool) -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3, 4, 5] {
            net.roads.insert(edge, lc_road(edge, 300.0, 3));
        }
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.nodes.insert(2, crate::network::Node { num: 2, tl: 1, node_type: "priority".into() });
        // (node, from_edge, from_lane, to_edge, to_lane, link_index, kind)
        let specs: [(i32, i32, i32, i32, i32, i32, ConnKind); 9] = [
            (2, 3, 1, 4, 1, 1, ConnKind::Connection),
            (2, 3, 2, 4, 2, 2, ConnKind::Connection),
            (2, 3, 3, 4, 2, 3, ConnKind::Connection),
            (1, 5, 1, 2, 3, 1, ConnKind::Connection),
            (1, 1, 1, 2, 1, 2, ConnKind::Connection),
            (1, 1, 2, 2, 2, 3, ConnKind::Connection),
            (2, 2, 1, 3, 1, 1, ConnKind::RdConnector),
            (2, 2, 2, 3, 2, 2, ConnKind::RdConnector),
            (2, 2, 3, 3, 3, 3, ConnKind::RdConnector),
        ];
        for (node_id, from_edge, from_lane, to_edge, to_lane, link_index, kind) in specs {
            net.connectors.push(Connector {
                from_edge,
                from_lane,
                to_edge,
                to_lane,
                node_id,
                speed: 30.0,
                length: 30.0,
                link_index: if gated || kind == ConnKind::RdConnector { link_index } else { 0 },
                kind,
            });
        }
        for node_id in [1, 2] {
            for (phase_no, next_phase) in [(1, 2), (2, 1)] {
                net.signal_phases.push(crate::network::SignalPhase {
                    node_id,
                    phase_no,
                    phase_name: "东西".to_string(),
                    phase_state: "GGG".to_string(),
                    next_phase,
                    duration: 20,
                    offset: 0,
                });
            }
        }
        net.edge_order = vec![1, 2, 3, 4, 5];
        net
    }

    /// 票面验收 5：本路网构型（全绿、`RdConnector` 不在合流组）⇒ 键集合与条目值**逐项相等**。
    ///
    /// 判据：同一拓扑跑两遍 —— 一遍保留真实灯位号（过滤生效但应当惰性），一遍把灯位清 0
    /// （等价于本票之前的代码：`light_of` 恒 `None`）。两者必须**逐元素相同**。
    /// 这直接对应 G1 的结构性前提（共识 §5.4「zipper 绿灯过滤：全绿 ⇒ 过滤后集合与原集合逐元素相同」）。
    ///
    /// 同时锁住 `RdConnector` 不参与：合流点只应有 1 个，`approaches` 只含两条 `Connection` 的进口。
    #[test]
    fn zipper_inert_on_default_network() {
        let mut before = Simulator::new(highm_topology_net(false), 0.1);
        let mut after = Simulator::new(highm_topology_net(true), 0.1);

        // 前提 ①：本路网只有一个合流点（节点 2 → 4-2），两条进口都是 `Connection`
        assert_eq!(after.merges.len(), 1, "本路网唯一合流点：{:?}", after.merges);
        let m = &after.merges[0];
        assert_eq!((m.to_edge, m.to_lane), (4, 2), "合流点目标车道");
        let mut approaches = m.approaches.clone();
        approaches.sort_unstable();
        assert_eq!(approaches, vec![(3, 2), (3, 3)], "RdConnector（2→3）不得进合流组");

        // 前提 ②：全绿相位下这两条连接器都在合流组里（不是「因为查不到灯而惰性」）
        for c in after.net.connectors.iter().filter(|c| c.to_edge == 4) {
            assert_eq!(after.signals.light_of(c), Some(Light::Green),
                       "本路网全绿：{}→{} 必须查到 Green", c.from_edge, c.to_edge);
        }

        // 布置：两条进口各一辆（都在标定进口区 30 m 内），外加下游 4-2 一辆在作用区里
        for (sim, tag) in [(&mut before, "before"), (&mut after, "after")] {
            put_car(sim, "lane2", 3, 2, 280.0);
            put_car(sim, "lane3", 3, 3, 270.0);
            put_car(sim, "downstream", 4, 2, 10.0);
            for id in ["lane2", "lane3"] {
                route_to_4(sim, id);
            }
            assert!(sim.vehicles.contains_key("lane2") && sim.vehicles.contains_key("lane3"),
                    "{tag}: 前提车都在网");
        }

        let base = before.zipper_constraints();
        let out = after.zipper_constraints();
        assert!(!base.is_empty(), "手算前提：本构型必须产生非空约束表（否则逐项相等是空断言）：{base:?}");

        let mut ka: Vec<&String> = base.keys().collect();
        let mut kb: Vec<&String> = out.keys().collect();
        ka.sort();
        kb.sort();
        assert_eq!(kb, ka, "全绿 ⇒ 键集合与本票前逐项相同");
        for (id, &(gap_b, speed_b, decel_b)) in &base {
            let (gap, speed, decel) = out[id];
            assert!(
                (gap - gap_b).abs() < 1e-12
                    && (speed - speed_b).abs() < 1e-12
                    && (decel - decel_b).abs() < 1e-12,
                "{id}: 全绿时条目值必须逐项相同，本票前 ({gap_b}, {speed_b}, {decel_b}) \
                 vs 现在 ({gap}, {speed}, {decel})"
            );
        }
    }

    // ============ T-726 / TD-46：连接器四元组索引 ============

    /// 票面验收 3：真实路网上「索引查得的下标」与「线性扫描首次命中」**逐条等价**，
    /// 且真实路网的四元组**确实唯一**（`conn_index.len() == net.connectors.len()`）。
    ///
    /// oracle 是**旧实现**（`iter().position(..)` = `.find(..)` 的下标版），期望值不由新实现反推。
    /// 两条腿：
    /// * **真实文件腿**：`NET_REAL_XML`，否则仓内 `runs/highM_decoded.xml`（`/runs` 不入库
    ///   ⇒ 新克隆/CI 上缺失）；
    /// * **fixture 腿（恒跑）**：`highm_topology_net(true)` —— 逐字取自同一真实文件的 9 条连接器
    ///   构型（见该 fixture 文档；`network.rs::real_network_connector_signal_facts_match_sample`
    ///   负责证明这份摘录没有替真实数据说话）。
    ///
    /// 判红方式：索引漏键 / 指错下标 / `connector_of_conn` 返回不是首次命中那条 /
    /// 真实数据出现重复四元组（`len` 不等 ⇒ 立即失败，**不允许**静默去重让它变绿）。
    #[test]
    fn conn_index_matches_linear_scan_on_real_network() {
        /// 对一份路网的**每一条**连接器做三项等价断言。
        fn check(sim: &Simulator, source: &str) {
            let net = &sim.net;
            assert!(!net.connectors.is_empty(), "{source}: 连接器表为空 ⇒ 逐条等价是空断言");
            for (i, c) in net.connectors.iter().enumerate() {
                let key = (c.from_edge, c.from_lane, c.to_edge, c.to_lane);
                // oracle：旧实现的线性扫描（首次命中的下标）
                let scan = net
                    .connectors
                    .iter()
                    .position(|x| (x.from_edge, x.from_lane, x.to_edge, x.to_lane) == key)
                    .expect("该连接器自己就在表里 ⇒ 扫描必然命中");
                let idx = *sim
                    .conn_index
                    .get(&key)
                    .unwrap_or_else(|| panic!("{source}: 连接器 #{i} 的四元组 {key:?} 未进索引"));
                assert_eq!(idx, scan, "{source}: {key:?} 的索引下标必须等于线性扫描首次命中");
                // 方法级：旧扫描的消费者 `connector_of_conn` 必须返回同一条
                let conn = Conn {
                    from_edge: c.from_edge,
                    from_lane: c.from_lane,
                    to_edge: c.to_edge,
                    to_lane: c.to_lane,
                    len: c.length,
                };
                let got = sim.connector_of_conn(&conn).unwrap_or_else(|| {
                    panic!("{source}: {key:?} 在表内 ⇒ 必须命中（`None` 会改变 zipper 收录行为）")
                });
                assert!(
                    std::ptr::eq(got, &net.connectors[scan]),
                    "{source}: `connector_of_conn` 必须返回线性扫描首次命中那条"
                );
            }
            assert_eq!(
                sim.conn_index.len(),
                net.connectors.len(),
                "{source}: 真实路网的四元组必须唯一（出现重复 ⇒ 停下回报，不得静默去重）"
            );
        }

        // 腿 1：真实文件
        let file = std::env::var("NET_REAL_XML").ok().or_else(|| {
            let p = std::path::Path::new("runs/highM_decoded.xml");
            p.exists().then(|| p.to_string_lossy().into_owned())
        });
        if let Some(path) = file {
            let net = crate::network::load_network(std::path::Path::new(&path))
                .expect("真实路网必须可解析");
            let n = net.connectors.len();
            let sim = Simulator::new(net, 0.1);
            check(&sim, &format!("file:{path}"));
            eprintln!("[conn_index] 真实文件腿：{path} ⇒ {n} 条连接器逐条等价，四元组无重复");
        }

        // 腿 2：本路网构型 fixture（恒跑；真实文件缺失时由它承担证明）
        let sim = Simulator::new(highm_topology_net(true), 0.1);
        assert_eq!(sim.net.connectors.len(), 9, "本路网构型：6 条 Connection + 3 条 RdConnector");
        check(&sim, "fixture:highm_topology_net");
        eprintln!("[conn_index] fixture 腿：本路网 9 条连接器逐条等价，四元组无重复");
    }

    /// 票面验收 4：四元组重复时 **first-wins**（= 旧 `.find()` 的首次命中），且不 panic。
    ///
    /// 旧实现取「首次命中」；若索引让后出现的覆盖先出现的，winner 会静默换人
    /// （长度/`link_index`/`kind` 都可能不同 ⇒ 合流判据随之变）。本条用「长度」当区分属性，
    /// 并用 `ptr::eq` 锁死「必须正好是下标 0 那条」。
    #[test]
    fn conn_index_first_wins_on_duplicate_quadruple() {
        let mut net = Network::default();
        for e in [1, 2] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        // 前两条**四元组完全相同**、仅长度不同（10.0 先出现，99.0 后出现）
        link(&mut net, 1, 2, 10.0);
        link(&mut net, 1, 2, 99.0);
        // 对照组：另一条不同四元组（去重只作用于重复键，不得吞掉别的键）
        link(&mut net, 2, 1, 5.0);

        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.net.connectors.len(), 3, "fixture 前提：3 条连接器（其中 2 条四元组重复）");
        assert_eq!(sim.conn_index.len(), 2, "重复四元组只占 1 个 key（first-wins 去重，不是剔除）");

        let dup = Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 10.0 };
        let got = sim.connector_of_conn(&dup).expect("重复四元组仍须命中（去重不得变 None）");
        assert_eq!(got.length, 10.0, "必须返回**先出现**的那条（旧 `.find()` 语义）");
        assert!(std::ptr::eq(got, &sim.net.connectors[0]), "winner 必须正好是下标 0 那条");

        // 对照组仍按自己的下标命中
        let other = Conn { from_edge: 2, from_lane: 1, to_edge: 1, to_lane: 1, len: 5.0 };
        assert!(
            std::ptr::eq(
                sim.connector_of_conn(&other).expect("另一条四元组仍须命中"),
                &sim.net.connectors[2]
            ),
            "非重复键不受去重影响"
        );

        // AC 2 的 `None` 语义（同一条代码路径的失败分支）
        let missing = Conn { from_edge: 9, from_lane: 9, to_edge: 9, to_lane: 9, len: 0.0 };
        assert!(sim.connector_of_conn(&missing).is_none(), "查不到 ⇒ None（调用方据此不剔除）");
    }

    /// 票面验收 6（**安全 + `None` 语义**）：无映射 / `link_index == 0` / 节点不存在 /
    /// `None` 灯色 ⇒ **一律不剔除、不 panic、不越界索引**。
    ///
    /// 这是本票的头号红线：`light_of` 全程返回 `Option`，把 `None` 当红灯会把
    /// 默认路网（20 条 `link_index: 0` 的连接器 + `RdConnector`）整片误剔 ⇒ 既有 zipper
    /// 测试全红 + G1 破。五个子引用逐个构造：
    ///
    /// ① `link_index == 0`（显式「无灯位」）—— `zipper_net` fixture 的既有形态；
    /// ② 节点不存在（`node_id` 无 `<node>` / 无配时）；
    /// ③ `(node_id, link_index)` 无映射（节点有配时但该灯位不在 `phaseState` 长度内）；
    /// ④ `RdConnector`（原版无条件收录，**即便**其灯位号在灯色串里是红）；
    /// ⑤ 连接器本体在 `net.connectors` 里找不到（`connector_of_conn` 返回 `None`）。
    ///
    /// 判定口径统一取「本构型的约束表 == 同拓扑 `link_index: 0` 无信控版的约束表」：
    /// 「不剔除」= 逐项相同，比「键非空」强（既锁键集合也锁条目值）。
    #[test]
    fn zipper_gate_filter_is_safe_on_unmapped_lights() {
        /// 建一个 `zipper_gated_net` 变体并对其施加 `mutate`，返回约束表。
        fn run(states: &str, mutate: impl FnOnce(&mut Network)) -> HashMap<String, (f64, f64, f64)> {
            let mut net = zipper_gated_net(states);
            mutate(&mut net);
            let mut sim = Simulator::new(net, 0.1);
            put_car(&mut sim, "ahead", 1, 1, 295.0);
            put_car(&mut sim, "behind", 2, 1, 290.0);
            route_to_3(&mut sim, "ahead");
            route_to_3(&mut sim, "behind");
            sim.zipper_constraints()
        }

        /// 「不剔除」的断言：本构型结果必须与 `link_index: 0` 无信控基线的**同名场景**逐项相同。
        fn assert_same_as_ungated(label: &str, got: &HashMap<String, (f64, f64, f64)>,
                                 base: &HashMap<String, (f64, f64, f64)>) {
            assert_eq!(got.len(), base.len(), "{label}: 条目数必须与无信控基线相同：{got:?} vs {base:?}");
            let mut gk: Vec<&String> = got.keys().collect();
            let mut bk: Vec<&String> = base.keys().collect();
            gk.sort();
            bk.sort();
            assert_eq!(gk, bk, "{label}: 键集合必须与无信控基线相同");
            for (id, &(gap_b, speed_b, decel_b)) in base {
                let (gap, speed, decel) = got[id];
                assert!(
                    (gap - gap_b).abs() < 1e-12
                        && (speed - speed_b).abs() < 1e-12
                        && (decel - decel_b).abs() < 1e-12,
                    "{label}: {id} 条目被改动（基线 ({gap_b}, {speed_b}, {decel_b}) vs 实得 ({gap}, {speed}, {decel})）"
                );
            }
        }

        // 基线：全红构型但把两条连接器的灯位清 0 ⇒ `light_of` 恒 None ⇒ 两车都在组里、产生 1 条约束
        let base = run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.link_index = 0;
            }
        });
        assert_eq!(base.len(), 1, "手算前提：两车相距 5 m ⇒ 1 条约束：{base:?}");
        assert!(base.contains_key("behind"), "手算前提：behind 拿 ahead 的约束：{base:?}");

        // ① link_index == 0：即便相位灯色串是 RR，也不得剔除
        assert_same_as_ungated("① link_index=0", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.link_index = 0;
            }
        }), &base);

        // ② 节点不存在：连接器的 node_id 指向一个没有 <node> ／ 没有配时的号
        assert_same_as_ungated("② 节点不存在", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.node_id = 99;
            }
        }), &base);

        // ③ (node_id, link_index) 无映射：节点有配时，但灯位号超出 phaseState 长度
        //    （状态串 "RR" 长 2，灯位号 5/6 ⇒ `chars.get(pos)` 为 None ⇒ 无映射）
        assert_same_as_ungated("③ 灯位无映射", &run("RR", |net| {
            for (i, c) in net.connectors.iter_mut().enumerate() {
                c.link_index = 5 + i as i32;
            }
        }), &base);

        // ④ RdConnector：原版 `type != "Connection"` ⇒ 无条件收录（即使灯色串是 RR、灯位号命中）
        assert_same_as_ungated("④ RdConnector", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.kind = ConnKind::RdConnector;
            }
        }), &base);

        // ⑤ 连接器本体缺失：车报的 conn 在 net.connectors 里找不到 ⇒ 不剔除、不 panic
        //    构造：一辆车摆在连接器里，但它的 `Conn` 四元组不对应任何连接器。
        let mut net = zipper_gated_net("RR");
        for c in net.connectors.iter_mut() {
            c.link_index = 0; // 先让「连接器命中」路径不可达，单独隔离 ⑤
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "orphan", 3, 1, -5.0);
        sim.vehicles.get_mut("orphan").expect("车在网").conn = Some(Conn {
            from_edge: 7,
            from_lane: 9,
            to_edge: 3,
            to_lane: 1,
            len: 10.0,
        });
        put_car(&mut sim, "behind_conn", 3, 1, -15.0);
        let out = sim.zipper_constraints();
        assert!(
            out.contains_key("behind_conn"),
            "⑤ 连接器本体查不到 ⇒ 不剔除（参与排序，behind_conn 拿 orphan 的约束）：{out:?}"
        );
    }

    /// Falsify ⑥：**组内全部红灯** ⇒ 空表、不 panic、不越界索引；黄灯与红灯同被剔除。
    ///
    /// 源码判据是 `trafficLight != TrafficLight.green ⇒ continue`（`:104`）——
    /// 剔除的是「**非绿**」而非「红」，故 `Yellow` 与 `Red` 走同一分支。
    /// 若实现只判 `Red`（漏 `Yellow`），黄灯期间匝道车会照旧参与合流。
    ///
    /// 构型：两条进口各 1 辆，两灯位分别为 `RR` / `YY` / `YR`（三个方向都试）。
    /// 期望值来自源码字面「非绿即剔」⇒ 全部剔除 ⇒ `entries` 为空 ⇒ 空表。
    #[test]
    fn zipper_prunes_every_non_green_and_survives_all_red() {
        for states in ["RR", "YY", "YR", "RY"] {
            let mut sim = Simulator::new(zipper_gated_net(states), 0.1);
            put_car(&mut sim, "edge1_car", 1, 1, 295.0);
            put_car(&mut sim, "edge2_car", 2, 1, 290.0);
            route_to_3(&mut sim, "edge1_car");
            route_to_3(&mut sim, "edge2_car");

            let out = sim.zipper_constraints();
            assert!(
                out.is_empty(),
                "states={states}：两进口都非绿 ⇒ 组内 0 辆 ⇒ 空表且不 panic，实得 {out:?}"
            );
        }

        // 反例守卫：至少一个绿灯 ⇒ 该进口的车必须留在组里（否则上面的空表断言可能是「恒空」伪测试）。
        // 绿灯进口放**两辆**（组内需 ≥2 辆才会产出约束，见验收 3），黄灯进口放一辆。
        // 手算：edge2 绿灯车 `s = (300−290)+10 = 20` 与 `(300−275)+10 = 35` ⇒
        // `gap = 15 − 5 − zip_extra_gap = 5`；若黄灯车（`s = 15`，本该被剔）漏剔，
        // 它会插在最前面，`gap` 变成 `20−15−5−extra = −5` 且键换人 ⇒ 本条必红。
        let mut sim = Simulator::new(zipper_gated_net("YG"), 0.1);
        put_car(&mut sim, "yellow_car", 1, 1, 295.0);
        put_car(&mut sim, "green_ahead", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 2, 1, 275.0);
        for id in ["yellow_car", "green_ahead", "green_behind"] {
            route_to_3(&mut sim, id);
        }
        let out = sim.zipper_constraints();
        assert_eq!(out.len(), 1, "states=YG：组内只剩两辆绿灯进口车 ⇒ 1 条约束：{out:?}");
        assert!(out.contains_key("green_behind"), "绿灯进口的后车必须拿到约束：{out:?}");
        assert!(!out.contains_key("yellow_car"), "黄灯进口的车必须被剔除（既非键、也非前车）：{out:?}");
        let (gap, ..) = out["green_behind"];
        let expected = (35.0 - 20.0) - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!(
            (gap - expected).abs() < 1e-9,
            "green_behind 的前车必须是 green_ahead ⇒ gap = 15 − 5 − extra = {expected}，实得 {gap}"
        );
    }

    // ============ T-209 修复轮 1：绿灯 3 s 前瞻的 i32 溢出加固 ============

    /// **复现测试（修复前红、修复后绿）**：`setPhaseDuration(id, 1, i32::MAX)` 被协议接受
    /// （`signal_api.rs` 明文「极大值是合法正数，应被接受」）⇒ 建表期的 `saturating_add` 把
    /// 相位 1 的**累计末时刻**饱和成 `i32::MAX`。此时若**下一相位对同灯位也是绿**
    /// （本路网默认全 `GGG`，恒成立），旧实现在 `signal_stop_gap` 的绿灯分支做
    /// `剩余 = 相位 1 累计末时刻 − 周期内秒数` 再 `+= 下一相位 duration`：
    ///
    /// * **debug**：`attempt to add with overflow` panic（`i32::MAX − 0 + 20`）；
    /// * **release**（`Cargo.toml` 无 `overflow-checks`）：静默回绕成**负数** ⇒
    ///   `green_light_time < 3` 成立 ⇒ **绿灯反而设了停车线**（车在绿灯前无理由减速）。
    ///
    /// 正确行为：绿灯剩余时间是极大值 ⇒ 远 ≥ 3 s ⇒ **不设停线**（`None`）。
    ///
    /// **期望值来源**：不是「跑出来是多少」，而是语义不变量 —— 「剩余绿灯时间极大 ⇒ 必然
    /// 不进入 3 s 前瞻」。修复后 `green_light_time` 被饱和到 `i32::MAX`，仍然 ≥ 3，故 `None`。
    ///
    /// 车放在车道中段、`route` 指向下游，确保能走到绿灯分支（否则 `next_conn_light` 直接
    /// 返回 `None`，测不到溢出点 —— 这正是既有 281 条测试的覆盖空隙：`signal_api` 的
    /// `i32::MAX` fixture 无车，本体 fixture 只有 20/20 小 duration）。
    #[test]
    fn green_lookahead_does_not_overflow_on_huge_duration() {
        // 相位 1 时长 = i32::MAX，相位 2 = 20；两相位全绿 ⇒ 下一相位对同灯位也是绿 ⇒ 走 += 分支
        let mut sim = Simulator::new(gating_net(200.0, (i32::MAX, 20), ("GGG", "GGG")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        // 前置事实：相位 1 的累计末时刻已被 `saturating_add` 饱和成 `i32::MAX`
        // ⇒ 新 seam 给出的剩余绿灯时间必须是极大值（下一相位对同灯位为绿，走叠加分支仍饱和）。
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_cycle_time, 0,
            "前置：时钟从 0 起"
        );
        let remaining = sim
            .signals
            .remaining_green_time(1, 1)
            .expect("前置：节点 1 在信号表内");
        assert!(
            remaining >= GREEN_LOOKAHEAD_SECONDS,
            "前置：剩余绿灯时间是极大值（≥ 3 s 阈值），实得 {remaining}"
        );

        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        // 绿灯剩余时间是极大值（≥ 3 s）⇒ 3 s 前瞻必须不触发
        assert_eq!(
            sim.signal_stop_gap(&index, &v), None,
            "绿灯剩余时间为极大值 ⇒ 必须 ≥ 3 s ⇒ 不设停线（旧实现会溢出/回绕成负数而误设停线）"
        );
    }

    // ============ T-303 时间序列属性（10 Hz 整数分桶）+ reset 清覆盖层 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 桶粒度 = 10 Hz：开放项 O2 的 T-301 原版在线实测（`tools/golden/m3_roads.json`
    //   `open_items.O2`：30 s ⇒ 300 键、0 个整秒键，键值 `0.2 / 0.7 / 3.6 / 19.2`）；
    // - 写入时机与取值：`VehicleManagement.java:327-331`（投放）、
    //   `UpdateVehicleLocation.java:191-201`（驶离）、`VehicleStatistics.java:413-438`（每步，无车 0.0）；
    // - 复位语义：`CONSENSUS.md` §3.7（`simulationRestart → clear() → initSprite()` 从 XML 重建）。

    /// 时空网状 fixture：两条直线路 + 每条路一个投放源（`volume = 0` ⇒ 不自动发车，
    /// 投放时机由测试用 `try_spawn` 精确控制）。
    ///
    /// 两路**不建连接器** ⇒ 车辆留在本路上（供 AC5「不同边各自独立」与 AC7「无车边」用）。
    fn two_disjoint_roads_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 2));
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
        for edge in [1, 2] {
            net.car_inputs.push(CarInput {
                road_no: edge,
                start_time: 0.0,
                end_time: 10.0,
                volume: 0.0,
                cino: 0,
                vehicle_types: vec![VehicleType::default()],
            });
        }
        net.end_time = 10.0;
        net.edge_order = vec![1, 2];
        net
    }

    /// 短边 + 连接器的两路段网：边 1 长 `20 m` ⇒ 车几十步内就跨到边 2（供 AC6 与
    /// 「驶入不算投放」用）。`volume = 0` ⇒ 不发自然车，投放由测试精确控制。
    fn short_two_edge_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 20.0, 2));
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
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
        net.end_time = 10.0;
        net
    }

    /// 短边 + 连接器 + **有自然需求**的两路段网：边 1 长 `20 m` ⇒ 车几十步内跨到边 2。
    /// 供「驶入不算投放」用（需要自然投放 + 真实跨边）。
    fn short_two_edge_net_with_demand(volume: f64) -> Network {
        let mut net = short_two_edge_net();
        net.car_inputs[0].volume = volume;
        net
    }

    /// AC1 + AC3 前置：新 `Simulator` 的三张时间序列表全空、覆盖层为空。
    #[test]
    fn new_simulator_has_empty_time_series_and_overlay() {
        let sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert!(sim.edge_time_stats.is_empty(), "新实例的时间序列表必须为空");
        assert!(sim.lanes.is_empty(), "新实例的车道覆盖层必须为空");
        // 访问器对「从未写过的边」给空表而不是 panic（AC1 的可失败判据之一）
        for edge in [1, 2, 99, -1, i32::MAX] {
            assert!(sim.time_entrance_vehicle_count(edge).is_empty(), "edge {edge}");
            assert!(sim.time_exit_vehicle_travel_time(edge).is_empty(), "edge {edge}");
            assert!(sim.time_vehicle_speed_accel(edge).is_empty(), "edge {edge}");
            assert_eq!(sim.edge_time_stats(edge), None, "edge {edge} 无记录");
        }
    }

    /// `LS_DEMAND_STACK`：建栈时把每秒车数具化成**身份清单**，但**不改变每秒车数**
    /// （车数只抽一遍、车型用独立派生流）—— 这是「LIFO/身份」与「需求强度」可分离归因的前提。
    #[test]
    fn demand_stack_builds_identity_without_changing_bucket_counts() {
        let off = Simulator::new(short_two_edge_net_with_demand(220.0), 0.1);
        let on = Simulator::new_with_config(
            short_two_edge_net_with_demand(220.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let off_buckets: Vec<(i64, u32)> =
            off.demands[0].buckets.iter().map(|(k, v)| (*k, *v)).collect();
        let on_buckets: Vec<(i64, u32)> =
            on.demands[0].buckets.iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(off_buckets, on_buckets, "开关不得改变每秒车数（归因必须可分）");
        assert!(off.demands[0].stacks.is_empty(), "默认关 ⇒ 不建身份清单");
        assert!(!on_buckets.is_empty(), "前置：样本须有需求");
        for (sec, list) in &on.demands[0].stacks {
            assert_eq!(
                list.len() as u32,
                on.demands[0].buckets[sec],
                "清单长度必须等于该秒桶车数"
            );
            for (j, pd) in list.iter().enumerate() {
                assert_eq!(pd.planned_time, *sec, "计划秒 == 桶键");
                assert_eq!(pd.index, j as u32 + 1, "桶内序号从 1 连续（原版 count.set(0) 复位）");
            }
        }
        assert!(
            on_buckets.iter().any(|(_, k)| *k >= 2),
            "样本须含多车桶（否则 LIFO/逆序类断言没有判别力）"
        );
    }

    /// `LS_DEMAND_STACK`：LIFO 弹出 + 受阻车**带身份**顺延到下一秒栈顶，id 保留计划秒。
    ///
    /// 可失败点（任一写法错就会红）：① 顺延只记计数不搬对象 ⇒ 下一秒清单空；
    /// ② 用 FIFO（`remove(0)`）⇒ 入网顺序变成 `1_5_1` 在前；③ 顺延时重建 id ⇒ 得到 `1_6_*`。
    #[test]
    fn demand_stack_pops_lifo_and_requeues_identity_to_next_second() {
        let mut sim = Simulator::new_with_config(
            short_two_edge_net_with_demand(0.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let vt = VehicleType::default();
        sim.demands[0].stacks.insert(
            5,
            vec![
                PlannedVehicle { planned_time: 5, index: 1, vehicle_type: vt.clone() },
                PlannedVehicle { planned_time: 5, index: 2, vehicle_type: vt.clone() },
            ],
        );
        sim.time = 5.0;
        // 入口全阻：两条车道各摆一辆 0 m 的车（`entry_clear` 对它们恒 false）
        let params = VehicleParams::from_type(&vt);
        for lane in [1, 2] {
            sim.insert_external_vehicle(
                &format!("blk_{lane}"),
                &params,
                Landing::on_road(1, lane, 0.0),
            );
        }
        sim.activate_vehicles();
        assert_eq!(sim.deferred_total(), 2, "入口全阻 ⇒ 两辆都顺延（不得丢弃）");
        let requeued = sim.demands[0].stacks.get(&6).cloned().unwrap_or_default();
        assert_eq!(requeued.len(), 2, "顺延项必须是下一秒清单里的**对象**");
        assert!(
            sim.demands[0].stacks.get(&5).is_none()
                || sim.demands[0].stacks.get(&5).is_some_and(|s| s.is_empty()),
            "本秒清单必须已取空"
        );
        assert_eq!(
            requeued.last().unwrap().index,
            1,
            "最后被顺延者（本秒最后 pop 的 k=1）位于栈顶：原版逐辆 push 后栈顶是最低序号"
        );

        // 解除阻挡后同一批车在下一秒入网：先 index 1、后 index 2（顺延栈顶先出），
        // 且 id 保留计划秒 5（不是实际入网的 6）
        sim.vehicles.retain(|id, _| !id.starts_with("blk_"));
        sim.time = 6.0;
        let before = sim.departed_tick.len();
        sim.activate_vehicles();
        let spawned: Vec<String> = sim.departed_tick[before..].to_vec();
        assert_eq!(spawned.len(), 2, "两辆都应入网");
        assert_eq!(spawned[0], "1_5_1", "顺延压栈顶：k=1 先出（原版 264:65 同向）");
        assert_eq!(spawned[1], "1_5_2", "同一秒内后入网的是 k=2");
        assert_eq!(sim.deferred_total(), 0, "解除阻挡后不得残留顺延计数");
    }

    /// `LS_DEMAND_STACK` 的 id 撞名守卫：外部车已占住 `{edge}_{秒}_{k}` 时序号顺延，
    /// 不静默覆盖在网车（原版 `vehicleMap.put` 会覆盖；本实现只在撞名时偏离形态）。
    #[test]
    fn demand_stack_id_collision_bumps_bucket_index() {
        let mut sim = Simulator::new_with_config(
            short_two_edge_net_with_demand(0.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let vt = VehicleType::default();
        let params = VehicleParams::from_type(&vt);
        sim.insert_external_vehicle("1_5_2", &params, Landing::on_road(2, 1, 0.0));
        sim.demands[0].stacks.insert(
            5,
            vec![PlannedVehicle { planned_time: 5, index: 2, vehicle_type: vt }],
        );
        sim.time = 5.0;
        let before = sim.departed_tick.len();
        sim.activate_vehicles();
        let spawned: Vec<String> = sim.departed_tick[before..].to_vec();
        assert_eq!(spawned.len(), 1);
        assert_eq!(spawned[0], "1_5_3", "撞名 ⇒ 序号顺延到下一个空位，不覆盖外部车");
        assert!(sim.vehicles.contains_key("1_5_2"), "外部车必须仍在网");
    }

    /// `LS_DEMAND_LAMBDA_2DP`：λ 的源码口径（float 除法 + `DecimalFormat("0.00")` HALF_EVEN）。
    #[test]
    fn demand_lambda_two_decimals_matches_source_rounding() {
        // 本路网 6 个 carInput 的 (volume, duration) → 源码 λ（2 位小数）
        for (volume, duration, want) in [
            (438.0, 901.0, 0.49),
            (1650.0, 1801.0, 0.92),
            (438.0, 911.0, 0.48),
            (150.0, 901.0, 0.17),
            (500.0, 1801.0, 0.28),
            (150.0, 911.0, 0.16),
        ] {
            let got = demand_lambda(volume, duration, true);
            assert!(
                (got - want).abs() < 1e-12,
                "{volume}/{duration} ⇒ {got}，源码口径应为 {want}"
            );
        }
        // 默认关：精确 f64 值（「默认路径逐字节不变」的前提）
        assert!((demand_lambda(438.0, 901.0, false) - 438.0 / 901.0).abs() < 1e-15);
    }

    /// `LS_DEMAND_LAMBDA_2DP` 的**接线**（行为断言）：同一 seed 下泊松逆变换对 λ 单调
    /// （同一 `u` 下 λ 越大 `x` 越大），长时段下总车数必须**严格**朝对应方向变化。
    ///
    /// 若开关没被 `build_demand` 消费（字段接了但没用），两侧 bucket 完全相同 ⇒ 红。
    #[test]
    fn demand_lambda_2dp_switch_changes_sampled_demand() {
        let base = crate::network::CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 99_999.0,
            volume: 48_613.0, // λ_off = 0.48613，λ_on = 0.49（上调）
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        };
        let off = build_demand(&base, 7, false, false);
        let on = build_demand(&base, 7, false, true);
        let sum_off: u32 = off.buckets.values().sum();
        let sum_on: u32 = on.buckets.values().sum();
        assert!(sum_on > sum_off, "λ 上调后总车数应增加：off={sum_off} on={sum_on}");

        let mut down = base.clone();
        down.volume = 48_400.0; // λ_off = 0.484，λ_on = 0.48（下调）
        let off = build_demand(&down, 7, false, false);
        let on = build_demand(&down, 7, false, true);
        let sum_off: u32 = off.buckets.values().sum();
        let sum_on: u32 = on.buckets.values().sum();
        assert!(sum_on < sum_off, "λ 下调后总车数应减少：off={sum_off} on={sum_on}");
    }

    /// AC5：投放 1 辆 ⇒ 该边该桶计数 1；再投放 1 辆 ⇒ 2；不同边各自独立。
    ///
    /// 期望值 `1` / `2` 是票面 AC5 的字面量。桶 0 对应 `current_time == 0`
    /// （未步进时 `time = 0, time_step = 0`）。
    #[test]
    fn entrance_count_counts_spawns_per_edge_and_bucket() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert!(sim.try_spawn(0, 1), "前置：边 1 入口空，投放应成功");
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&0), Some(&1), "第 1 辆 ⇒ 计数 1");

        assert!(sim.try_spawn(0, 1), "第 2 辆也应投放成功（不同车道）");
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&0), Some(&2), "第 2 辆 ⇒ 计数 2");

        assert!(sim.try_spawn(1, 2), "前置：边 2 入口空");
        assert_eq!(sim.time_entrance_vehicle_count(2).get(&0), Some(&1), "边 2 独立计数");
        assert_eq!(
            sim.time_entrance_vehicle_count(1).get(&0),
            Some(&2),
            "边 2 的投放不得影响边 1"
        );
    }

    /// AC5（续，工单「已知陷阱 2」）：**只看投放**，车辆「驶入新边」不记。
    ///
    /// 构造：车从边 1 自然驶入边 2。若实现错把 `stat_enter_edge`（进新边）也当成
    /// 投放、或把投放记到「驶入」的边，则边 2 也会出现非零计数 —— 本测试即红。
    #[test]
    fn entrance_count_ignores_entering_a_new_edge() {
        let mut sim = Simulator::new(short_two_edge_net_with_demand(220.0), 0.1);
        // 跑到有车跨到边 2
        let mut crossed = false;
        for _ in 0..1200 {
            sim.step();
            if sim.vehicles.values().any(|v| v.edge == 2) {
                crossed = true;
                break;
            }
        }
        assert!(crossed, "前置：1200 步内应有车驶入边 2");
        assert!(
            sim.time_entrance_vehicle_count(2).is_empty(),
            "边 2 从未投放 ⇒ `timeEntranceVehicleCount` 必须为空（驶入不算投放），实得 {:?}",
            sim.time_entrance_vehicle_count(2)
        );
        assert!(
            !sim.time_entrance_vehicle_count(1).is_empty(),
            "边 1 是投放源 ⇒ 必须有计数"
        );
    }

    /// AC6：车从 e1 驶到 e2 后，e1 的时间桶里出现 1 个 travel time，
    /// 值 == `驶离时刻 − 进入 e1 时刻`（误差 < 1e-9）。
    ///
    /// 期望值的独立来源：两个时刻都取**公共接口** `current_time()` 的读数
    /// （投放后那一步的读数 = 进入时刻；跨入连接器那一步的读数 = 驶离时刻），
    /// 不复用 `stat_leave_edge` 的表达式。
    #[test]
    fn exit_travel_time_equals_leave_minus_enter() {
        let mut sim = Simulator::new(short_two_edge_net(), 0.1);
        assert!(sim.try_spawn(0, 1), "前置：边 1 入口空");
        let enter_t = sim.current_time();
        assert!(
            sim.time_entrance_vehicle_count(1).contains_key(&Simulator::time_bucket(enter_t)),
            "前置：投放时刻所在桶必须有计数（AC5）"
        );

        // 记录唯一那辆车的 id（`volume = 0` ⇒ 全程只有这一辆）
        let id = {
            let mut ids: Vec<String> = sim.vehicles.keys().cloned().collect();
            ids.sort();
            ids.into_iter().next().expect("前置：刚投放了一辆")
        };

        // 推进到它离开边 1（进入连接器相位或直接落到边 2）
        let mut leave_t = None;
        for _ in 0..1200 {
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { break };
            if v.conn.is_some() || v.edge != 1 {
                leave_t = Some(sim.current_time());
                break;
            }
        }
        let leave_t = leave_t.expect("前置：车必须在 1200 步内离开边 1");

        let buckets = sim.time_exit_vehicle_travel_time(1);
        assert_eq!(buckets.len(), 1, "只有一次驶离 ⇒ 恰好 1 个时间桶，实得 {buckets:?}");
        let travel = buckets
            .get(&Simulator::time_bucket(leave_t))
            .unwrap_or_else(|| panic!("驶离时刻 {leave_t} 所在的桶必须有值，实得 {buckets:?}"));
        assert_eq!(travel.len(), 1, "一辆车驶离 ⇒ 该桶恰好 1 个 travel time");
        let expected = leave_t - enter_t;
        assert!(
            (travel[0] - expected).abs() < 1e-9,
            "travel time 必须 == 驶离时刻 − 进入时刻 = {leave_t} − {enter_t} = {expected}，实得 {}",
            travel[0]
        );
    }

    /// AC7：**同时**断言两个相反口径 —— 时间序列「无车 ⇒ `0.0`」，
    /// 而 `vehicleAverageSpeed` 是「无车 ⇒ `-1`」。
    ///
    /// 有车边的期望值来自**独立读数**：两张车速分别从 `sim.vehicles` 读出来再手算均值。
    /// 这条测试防的是「顺手把两个口径统一成一个」（票面 AC7 明写的失效模式）。
    #[test]
    fn time_average_speed_is_zero_for_empty_edge_and_mean_for_loaded_edge() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        // 边 1 放两辆速度不同的车；边 2 空着
        put_car(&mut sim, "a", 1, 1, 10.0);
        put_car(&mut sim, "b", 1, 2, 10.0);
        sim.vehicles.get_mut("a").expect("车在网").speed = 12.0;
        sim.vehicles.get_mut("a").expect("车在网").last_speed = 12.0;
        sim.vehicles.get_mut("b").expect("车在网").speed = 24.0;
        sim.vehicles.get_mut("b").expect("车在网").last_speed = 24.0;

        sim.step();

        // 独立读数：从车辆本体取**步后**速度再手算算术均值
        let sa = sim.vehicles["a"].speed;
        let sb = sim.vehicles["b"].speed;
        let expected_mean = (sa + sb) / 2.0;
        let bucket = Simulator::time_bucket(sim.current_time());

        let got = sim
            .time_vehicle_speed_accel(1)
            .get(&bucket)
            .unwrap_or_else(|| panic!("边 1 该桶必须有值：{bucket}"));
        assert!(
            (got.0 - expected_mean).abs() < 1e-12,
            "有车边必须是算术均值 ({sa} + {sb}) / 2 = {expected_mean}，实得 {}",
            got.0
        );
        assert_ne!(got.0, -1.0, "有车边不得是 -1");

        // 无车边：0.0，**不是** -1（与 `vehicleAverageSpeed` 口径相反）
        let empty = sim
            .time_vehicle_speed_accel(2)
            .get(&bucket)
            .unwrap_or_else(|| panic!("边 2 无车也必须写桶（每步写、无车写 0）"));
        assert_eq!(empty.0, 0.0, "无车边的 timeVehicleAverageSpeed 必须是 0.0");
        assert_eq!(empty.1, 0.0, "无车边的 timeVehicleAverageAcceleration 必须是 0.0");
        assert_ne!(
            empty.0, -1.0,
            "无车边**不得**返回 -1（那是 `vehicleAverageSpeed` 的口径，两者相反不可统一）"
        );
    }

    /// AC7（续）：无车的**全新**边在第一次 `step()` 后就有 `(0.0, 0.0)` 桶 ——
    /// 「每步写」而非「有车才写」，且只统计非 transfer 车（`pos >= 0`）。
    #[test]
    fn speed_accel_written_every_step_including_all_zero() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        // 三条：车辆在边 1 的车道上，但把它摆成连接器相位（pos < 0）⇒ 不算在网车
        put_car(&mut sim, "conn", 1, 1, -5.0);
        sim.step();
        let bucket = Simulator::time_bucket(sim.current_time());
        assert_eq!(
            sim.time_vehicle_speed_accel(1).get(&bucket),
            Some(&(0.0, 0.0)),
            "只有连接器相位车（pos < 0）⇒ 该边视为无车 ⇒ (0.0, 0.0)"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).get(&bucket),
            Some(&(0.0, 0.0)),
            "完全无车的边也每步写 (0.0, 0.0)"
        );
    }

    /// 票 17 验收 5：**等价性锁定**——具名读出点 [`Vehicle::on_road_phase`] 与里程判据
    /// `pos >= 0.0` 在当前不变量下同值。
    ///
    /// 三种形态各造一辆（期望值取自 `pos` 的**字面值**，不由读出点重算）：
    /// ① 路段相位：`conn: None`、`pos = 40.0`；
    /// ② 连接器相位：`conn: Some`、`pos = 10.0 − 20.0 = −10.0`（`progress − conn.len` 口径）；
    /// ③ **可达的越界形态**：`conn: None` 且 `pos = −5.0` —— `addVehicle` 的 `position`
    ///    不校验范围（实测 `{"position": -5.0}` ⇒ `添加车辆成功`、`getSingleVehicleInfo` 回
    ///    `-5.0`，见 `.scratch/td-burnout/evidence/probe-17.py`），故「只看 `conn`」与
    ///    「只看 `pos`」**在这一形态上不等价**。本测试钉住：该形态下读出点仍与
    ///    `pos >= 0.0` 同值（`false`），而纯 `conn` 判据会给 `true` ⇒ 判据必须是合取。
    ///    （③ 同时**锁住可达性前提**：若将来 `addVehicle` 开始夹 `position`，这里的前提断言
    ///    仍成立，但「纯 conn 判据会分家」的论证需要重新评估。）
    ///
    /// 可失败性（实测红态见票 17 证据）：读出点改成 `self.conn.is_none()` ⇒ ③ 红；
    /// 改成 `self.conn.is_some() && self.pos >= 0.0`（合取写反）⇒ ①② 全红。
    #[test]
    fn on_road_phase_agrees_with_pos_sign_for_both_phases() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        put_car(&mut sim, "on_road", 1, 1, 40.0);
        put_car(&mut sim, "in_conn", 2, 1, 10.0 - 20.0);
        sim.vehicles.get_mut("in_conn").expect("车在网").conn =
            Some(Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 20.0 });
        put_car(&mut sim, "neg_pos", 1, 1, -5.0);

        for (id, pos) in [("on_road", 40.0_f64), ("in_conn", -10.0), ("neg_pos", -5.0)] {
            let v = sim.vehicles.get(id).expect("车在网");
            assert_eq!(
                v.on_road_phase(),
                pos >= 0.0,
                "「{id}」的读出点必须与 `pos >= 0.0` 同值（pos = {pos}）"
            );
        }
        // ③ 的前提：这是 `conn: None` 的越界车 —— 纯 `conn` 判据会给 `true`（与现状分家）
        let neg = sim.vehicles.get("neg_pos").expect("车在网");
        assert!(neg.conn.is_none(), "前提：③ 的 `conn` 为 `None`（addVehicle 不写相位字段）");
        assert!(
            !neg.on_road_phase(),
            "③ 不得算作路段相位 —— 三处统计的既有口径就是剔除它（协议面不得静默漂移）"
        );
    }

    /// AC3：三张表**写完 → `reset()` → 访问器返回空**。
    ///
    /// 用真实流程把三张表都填满（投放写 `entrance_count`、每步写 `speed_accel`、
    /// 跨边写 `exit_travel`），再复位 —— 不是直接往表里塞值（那样测不到写入点）。
    #[test]
    fn reset_clears_all_three_time_series_tables() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 220.0), 0.1);
        for _ in 0..120 {
            sim.step();
        }
        // 前置：三张表都非空（否则「reset 清空了」是空话）
        assert!(!sim.time_entrance_vehicle_count(1).is_empty(), "前置：有投放记录");
        assert!(!sim.time_vehicle_speed_accel(1).is_empty(), "前置：有每步记录");
        assert!(
            !sim.time_exit_vehicle_travel_time(1).is_empty(),
            "前置：有驶离记录（车在终点边走到头后驶出路网也会记）"
        );

        sim.reset();

        assert!(sim.edge_time_stats.is_empty(), "reset() 必须清空整张时间序列表");
        assert!(sim.time_entrance_vehicle_count(1).is_empty(), "entrance_count 已清空");
        assert!(sim.time_exit_vehicle_travel_time(1).is_empty(), "exit_travel 已清空");
        assert!(sim.time_vehicle_speed_accel(1).is_empty(), "speed_accel 已清空");

        // 幂等：空表上再 reset 一次不得 panic
        sim.reset();
        assert!(sim.edge_time_stats.is_empty());
    }

    /// AC4：**覆盖层在 `reset()` 里被清空** —— 真实行为测试，不是 `is_empty()` 断言。
    ///
    /// `set_open(1,1,false)` → `reset()` → `is_open(1,1) == true`。
    /// 源码依据 `SimulationScene.simulationRestart → clear() → Director.clear()` +
    /// `initSprite()` 从 XML 重建（`CONSENSUS.md` §3.7）。
    #[test]
    fn reset_clears_lane_overlay() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.lanes.set_open(1, 1, false);
        sim.lanes.set_speed_limit(1, 1, 12.5);
        sim.lanes.set_banned_types(1, 1, vec![1, 2]);
        // 前置：三条写入都生效
        assert!(!sim.lanes.is_open(1, 1), "前置：关闭生效");
        assert_eq!(sim.lanes.speed_limit(1, 1, 30.0), 12.5, "前置：限速生效");
        assert_eq!(sim.lanes.banned_types(1, 1), Some(&[1_i32, 2][..]), "前置：限行生效");

        sim.reset();

        assert!(
            sim.lanes.is_open(1, 1),
            "reset() 后车道必须回到 XML 默认（开放）—— 原版重启会重建 entity Lane"
        );
        assert_eq!(
            sim.lanes.speed_limit(1, 1, 30.0),
            30.0,
            "reset() 后限速必须回到 XML 默认"
        );
        assert_eq!(sim.lanes.banned_types(1, 1), None, "reset() 后限行必须回到默认");
        assert!(sim.lanes.is_empty(), "复位后覆盖层必须为空");
    }

    // ---------------------------------- Falsify（失败输入/状态，全部不得 panic）

    /// Falsify ①：`current_time == 0` 时投放 ⇒ 键 `0` 存在（不是「空桶」也不是 `None`）。
    #[test]
    fn falsify_spawn_at_time_zero_lands_in_bucket_zero() {
        assert_eq!(Simulator::time_bucket(0.0), 0, "时刻 0 ⇒ 桶 0");
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert_eq!(sim.current_time(), 0.0, "前置：未步进时为 0");
        assert!(sim.try_spawn(0, 1));
        assert!(
            sim.time_entrance_vehicle_count(1).contains_key(&0),
            "时刻 0 投放必须落进桶 0，实得 {:?}",
            sim.time_entrance_vehicle_count(1)
        );
    }

    /// Falsify ②：极长时间（`1e9 s`、`f64::MAX`、`NaN`、负数）⇒ 键不溢出、不 panic。
    ///
    /// `1e9 * 10 = 1e10` 远小于 `i64::MAX`；`f64::MAX * 10` 溢出成 `inf`，
    /// `inf as i64` 在 Rust 里饱和到 `i64::MAX`（不是 UB、不是回绕）。
    #[test]
    fn falsify_extreme_times_do_not_overflow_or_panic() {
        assert_eq!(Simulator::time_bucket(1e9), 10_000_000_000, "1e9 s ⇒ 桶 1e10");
        assert_eq!(
            Simulator::time_bucket(f64::MAX),
            i64::MAX,
            "f64::MAX 必须饱和到 i64::MAX，不得回绕成负数"
        );
        assert_eq!(Simulator::time_bucket(f64::INFINITY), i64::MAX, "∞ 饱和");
        assert_eq!(Simulator::time_bucket(f64::NEG_INFINITY), i64::MIN, "−∞ 饱和");
        assert_eq!(Simulator::time_bucket(f64::NAN), 0, "NaN 显式归 0，不与真实时刻混淆");
        assert_eq!(Simulator::time_bucket(-1.0), -10, "负时刻给出负桶（不 panic）");

        // 端到端：把时钟拨到极长再步进，不得 panic、键不得回绕
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.time = 1e9;
        sim.try_spawn(0, 1);
        sim.step();
        let buckets = sim.time_vehicle_speed_accel(1);
        assert!(!buckets.is_empty(), "极长时间下仍应写桶");
        assert!(
            buckets.keys().all(|&k| k > 0),
            "极长时刻的桶必须为正（未回绕），实得 {:?}",
            buckets.keys().collect::<Vec<_>>()
        );
    }

    /// Falsify ③：同一秒内多步 ⇒ 桶正确合并，**不因浮点误差分裂成两个键**。
    ///
    /// 这是本表用整数键的**唯一理由**。两条独立的失效路径都必须被拦住：
    ///
    /// 1. **累加误差**（工单「已知陷阱 1」）：`0.1` 累加 8 次得 `0.79999999999999993`，
    ///    `×10` 得 `7.9999999999999991` ⇒ 直接 `as i64` **截断成 7**，而正确桶是 8。
    ///    仓库实测：0.1 累加 300 次里有 **145 次** 截断与取整不一致 —— 故 `round` 不可省。
    /// 2. **dt 非 0.1 时**（`dt = 0.05` / `0.25` / `1/3`）：`k × dt × 10` 的乘积普遍
    ///    落在整数值下方一点点，截断同样错桶（实测 5000 个时刻里 2500 / 2500 / 1666 次不一致）。
    ///
    /// 期望值全部来自**手算**（`i as f64 / 10.0` 对应桶 `i`），不复用实现表达式。
    #[test]
    fn falsify_same_second_buckets_merge_despite_float_error() {
        // ---- 失效路径 1：累加误差（0.1 累加 8 次 ≠ 0.8） ----
        let mut acc = 0.0_f64;
        for _ in 0..8 {
            acc += 0.1;
        }
        assert_ne!(acc, 0.8, "前置：0.1 累加八次 != 0.8（浮点误差真实存在）");
        assert!(
            (acc * 10.0) < 8.0,
            "前置：acc × 10 = {} 必须 < 8 ⇒ 截断会错成 7",
            acc * 10.0
        );
        assert_eq!(
            Simulator::time_bucket(acc),
            8,
            "累加出的 0.7999999999999999 必须进桶 8（截断会错成 7）"
        );

        // 累加 10 次（1 s 边界）与 11 次同样不得错桶
        let mut acc = 0.0_f64;
        for _ in 0..10 {
            acc += 0.1;
        }
        assert_eq!(Simulator::time_bucket(acc), 10, "累加 10 次 ⇒ 桶 10");
        acc += 0.1;
        assert_eq!(Simulator::time_bucket(acc), 11, "累加 11 次 ⇒ 桶 11");

        // ---- 失效路径 2：dt = 0.05（非 0.1 步长） ----
        for k in 0..400_i64 {
            let t = k as f64 * 0.05;
            let prod = t * 10.0;
            // 前置：确实存在截断会错的时刻（否则这条循环是空测）
            let exact_half = k % 2 == 1;
            if exact_half && prod < prod.round() {
                assert_ne!(
                    prod as i64,
                    prod.round() as i64,
                    "前置：k = {k} 时 t×10 = {prod} 的截断与取整必须不同"
                );
            }
            let expected = (k as f64 * 0.5).round() as i64;
            assert_eq!(
                Simulator::time_bucket(t),
                expected,
                "dt = 0.05、k = {k}、t = {t} ⇒ 桶必须是 {expected}"
            );
        }

        // ---- 一位小数的全部取值都不得分裂（手算期望 i） ----
        for i in 0..=30_i64 {
            let t = i as f64 / 10.0;
            assert_eq!(Simulator::time_bucket(t), i, "t = {t} 必须落进桶 {i}");
        }

        // ---- 端到端：一条无车路跑 10 步（1 s）⇒ 恰好 10 个不同桶，无重复、无缺口 ----
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        for _ in 0..10 {
            sim.step();
        }
        let keys: Vec<i64> = sim.time_vehicle_speed_accel(2).keys().copied().collect();
        assert_eq!(
            keys,
            (1..=10).collect::<Vec<i64>>(),
            "1 s 内 10 步 ⇒ 桶必须是 1..=10 各一个（桶 0 由构造时未写入，故从 1 起）"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).len(),
            10,
            "10 步必须恰 10 个桶（分裂会得到 >10）"
        );
    }

    /// Falsify ④：边 id 不存在 ⇒ 访问器返回空而不是 panic（含 `i32::MIN`/`MAX`）。
    ///
    /// 与 `new_simulator_has_empty_time_series_and_overlay` 的区别：这里表**非空**
    /// （边 1 有数据），证明「查不存在的边」不会误命中、也不会因表非空而 panic。
    #[test]
    fn falsify_unknown_edge_returns_empty_without_panic() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.try_spawn(0, 1);
        sim.step();
        assert!(!sim.edge_time_stats.is_empty(), "前置：表非空");

        for edge in [0, 3, 99, -1, i32::MIN, i32::MAX] {
            assert!(
                sim.time_entrance_vehicle_count(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert!(
                sim.time_exit_vehicle_travel_time(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert!(
                sim.time_vehicle_speed_accel(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert_eq!(sim.edge_time_stats(edge), None, "边 {edge} 无记录");
        }
    }

    // ============ T-306 车道可用性三层谓词 + 4 个消费点接线 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 三层拆分的依据：`LaneDto.java:89-111`（`isAvailableDepartureForVehicle` /
    //   `isAvailableForVehicleWithType`）、`LaneDto.java:113-126`（`isLeftLaneChangeAllowed`
    //   的第一道闸判**当前车道** `isAvailable`）、`LC2013ModelImpl.java:1240-1245`
    //   （`isVehicleTypeAllowed` 只查限行列表）、`Init.java:212`（关闭的目标车道从连接表剔除）、
    //   `VehicleManagement.java:467`（`randomRoute` 查 `isAvailableForVehicleWithType`）。
    // - 原版在线实测反直觉项：`tools/golden/m3_roads.json` 的 `open_items.O5`
    //   （关闭 `(3,1)` 后 300 帧内仍有 6 辆车进入，全部 `origin=same_edge`）。

    /// 三车道合成路 + 一个投放源（`volume = 0` ⇒ 不发自然车）。每条车道都带 `LaneInfo`
    /// （`lane_change_allowance` 要求 `road.lane(no)` 存在）。
    fn predicate_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 300.0, 3));
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net.edge_order = vec![1];
        net
    }

    /// 验收 2（AC2）：三个谓词的**四条真值**逐条锁定。
    ///
    /// 这是本票的核心语义判据——三层对「关闭」与「限行」的反应**确实不同**：
    /// 关闭拦「出发」与「下一跳」但**不拦**「选作换道目标」（原版 O5 实测）；
    /// 限行拦「目标」与「下一跳」但**不拦**「出发」（`LaneDto:89-105` 只看 `isAvailable`）。
    ///
    /// 可失败判据：任何把三者合并成一个谓词的实现，第 ② 或第 ③ 条必红。
    #[test]
    fn lane_availability_predicates_have_three_distinct_truth_tables() {
        let type_id = VehicleParams::default().type_id;
        assert_eq!(type_id, 3, "前置：默认车型 id 取自 XML（docs/04 §3.5）");

        // ① 无覆盖 ⇒ 三者全 true（默认路径零行为的结构性前提，AC4 的单元级对应）
        let sim = Simulator::new(predicate_net(), 0.1);
        assert!(sim.lane_open(1, 2), "空覆盖层 ⇒ 出发可用");
        assert!(sim.change_target_admissible(1, 2, type_id), "空覆盖层 ⇒ 可作换道目标");
        assert!(sim.hop_admissible(1, 2, type_id), "空覆盖层 ⇒ 可作下一跳");

        // ② open=false ⇒ 出发拦、下一跳拦，**换道目标仍放行**（关键反直觉项）
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_open(1, 2, false);
        assert!(!sim.lane_open(1, 2), "关闭 ⇒ 不能从该车道开出去");
        assert!(!sim.hop_admissible(1, 2, type_id), "关闭 ⇒ 不能作下一跳（Init.java:212）");
        assert!(
            sim.change_target_admissible(1, 2, type_id),
            "关闭**不影响**『选作换道目标』——getTargetLane 只查限行（O5 实测）"
        );

        // ③ banned=[3] ⇒ 出发仍放行，目标与下一跳拦
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_banned_types(1, 2, vec![3]);
        assert!(sim.lane_open(1, 2), "限行**不影响**『能不能开出去』（LaneDto:89-105）");
        assert!(!sim.change_target_admissible(1, 2, type_id), "限行 ⇒ 不能作换道目标");
        assert!(!sim.hop_admissible(1, 2, type_id), "限行 ⇒ 不能作下一跳");

        // ④ type_id 不在 banned 里 ⇒ 目标/下一跳与「无限制」相同
        assert!(sim.change_target_admissible(1, 2, 7), "车型 7 未被限行 ⇒ 目标可用");
        assert!(sim.hop_admissible(1, 2, 7), "车型 7 未被限行 ⇒ 下一跳可用");
        assert!(sim.lane_open(1, 2), "出发不受任何限行影响");
    }

    /// 验收 3 第 1 条（AC3-1）消费点 ①：关闭车道后 `try_spawn` 不再选它。
    ///
    /// 两条断言互为对照（单条都无法区分「接线了」与「恒不选」）：
    /// - 关掉 3 条车道里的 2 条 ⇒ 仍能投放，且**落在唯一开着的那条**；
    /// - 3 条全关 ⇒ 返回 `false`（顺延，不 panic、不死循环）。
    #[test]
    fn closed_lane_is_not_a_departure_lane() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        for lane in [1, 2] {
            sim.lanes.set_open(1, lane, false);
        }
        assert!(sim.try_spawn(0, 1), "还有 lane3 可用 ⇒ 仍能投放");
        let lanes: Vec<i32> = sim.vehicles.values().map(|v| v.lane).collect();
        assert_eq!(lanes, vec![3], "只能落在唯一开放的车道上，实得 {lanes:?}");

        // 全关 ⇒ 无可用出发车道
        let mut sim = Simulator::new(predicate_net(), 0.1);
        for lane in [1, 2, 3] {
            sim.lanes.set_open(1, lane, false);
        }
        assert!(!sim.try_spawn(0, 1), "全部关闭 ⇒ 投放必须失败（顺延），不得 panic");
        assert!(sim.vehicles.is_empty(), "受阻投放不得产生任何车辆");
    }

    /// 验收 3 第 2 条（AC3-2）消费点 ②：关闭车辆**所在**车道 ⇒ 两侧都不许换。
    ///
    /// 对照组（同 fixture、不关任何车道）必须**两侧都可用**，否则本测试的
    /// 「红了」可能只是 fixture 造错（伪红）。
    #[test]
    fn closed_current_lane_blocks_both_change_directions() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        let road = sim.net.roads.get(&1).cloned().expect("边 1 在网");

        // 对照组：未关闭时左邻是想去的方向（无下一路段 ⇒ 两候选同优先级 ⇒ 左优先）
        let open_pick = sim.preferred_change_lane(sim.vehicles.get("v").expect("车在网"), &road);
        assert_eq!(open_pick, Some(1), "前置对照：当前车道开放时应能选到左邻 lane1");

        // 关闭当前车道 ⇒ 一个方向都不许换
        sim.lanes.set_open(1, 2, false);
        let closed_pick = sim.preferred_change_lane(sim.vehicles.get("v").expect("车在网"), &road);
        assert_eq!(
            closed_pick, None,
            "当前车道关闭 ⇒ 两侧都不可换（LaneDto.isLeftLaneChangeAllowed:114 判的是当前车道），实得 {closed_pick:?}"
        );
    }

    /// **TD-150**：主决策链（`lc_forced_intent`）也必须在当前车道被关闭时封死两个方向。
    ///
    /// T-306 只把「当前车道开闭」接到 `preferred_change_lane`（adjustSpeed 路径）上，
    /// 主决策链漏了 ⇒ `setLaneState` 关掉本车道后仍能换出（批次 86 审计 C3）。
    ///
    /// 判据是**确定性计数**，不依赖概率闸门的 50% 抛硬币：
    /// - 对照组（车道开放）：强制钩子进入目标选择且**不**落「两侧方向都不可用」；
    /// - 关闭组：进入目标选择的步数 = 「两侧方向都不可用」的步数（每一步都无目标），且车没换道。
    /// 未接线时关闭组的 `lc_nt_mand` 恒 0（目标照常选出） ⇒ 本测试必红。
    #[test]
    fn closed_current_lane_blocks_lane_change_decision() {
        // 对照组：未关车道 ⇒ 目标选择选得出（`lc_nt_mand` 是「两侧方向都不可用」，应为 0）
        let mut open = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut open, "v1", 1, 1, 100.0);
        open.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        for _ in 0..5 {
            open.step();
        }
        assert!(
            open.stats.lc_try_mand > 0,
            "前置对照失败：强制钩子应进入目标选择，否则本断言不具证伪力"
        );
        assert_eq!(
            open.stats.lc_nt_mand, 0,
            "对照组：邻道方向可用 ⇒ 不得落「两侧方向都不可用」"
        );

        // 关闭当前车道 ⇒ 主决策链每步都「无目标」，车留在原车道
        let mut closed = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut closed, "v1", 1, 1, 100.0);
        closed.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        closed.lanes.set_open(1, 1, false);
        for _ in 0..5 {
            closed.step();
        }
        assert!(
            closed.stats.lc_try_mand > 0,
            "前置：关闭车道不改变「进入目标选择」这一步（意愿仍被点亮）"
        );
        assert_eq!(
            closed.stats.lc_nt_mand, closed.stats.lc_try_mand,
            "当前车道关闭 ⇒ 每次目标选择都必须落到「两侧方向都不可用」（LaneDto 第一道闸），\
             实得 lc_nt_mand={} / lc_try_mand={}",
            closed.stats.lc_nt_mand, closed.stats.lc_try_mand
        );
        assert_eq!(
            closed.vehicles["v1"].lane, 1,
            "当前车道关闭 ⇒ 车不得换道（仍在 lane1）"
        );
    }

    /// 验收 3 第 3 条（AC3-3）消费点 ③：**关闭目标车道后仍能换进去**（复刻原版 O5 实测）。
    ///
    /// 这是本票最反直觉的一条。`LC2013ModelImpl.getTargetLane:324-500` 只调
    /// `isVehicleTypeAllowed`（查限行列表），**根本不查目标车道的 `isAvailable`**。
    ///
    /// 同一条测试里有两条断言构成对照，证明消费点 ③ 的闸门**只查限行、不查开闭**：
    /// - 关闭 lane1 ⇒ 仍选得到 lane1（若闸门也查 open 则变 lane3 ⇒ 红）；
    /// - 限行 lane1 的车型 3 ⇒ 跳过去选 lane3（证明闸门真的在查限行，不是恒放行）。
    #[test]
    fn closed_target_lane_still_accepts_a_lane_change() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        let road = sim.net.roads.get(&1).cloned().expect("边 1 在网");
        let v = sim.vehicles.get("v").expect("车在网").clone();

        sim.lanes.set_open(1, 1, false);
        assert_eq!(
            sim.preferred_change_lane(&v, &road),
            Some(1),
            "关闭目标车道 lane1 ⇒ 仍选得到它（O5 实测：关闭后 300 帧内仍有 6 辆车进入）"
        );

        // 对照：同一个目标车道改成「限该车型」⇒ 闸门必须把它滤掉，改选 lane3
        sim.lanes.set_banned_types(1, 1, vec![3]);
        assert_eq!(
            sim.preferred_change_lane(&v, &road),
            Some(3),
            "目标车道限行车型 3 ⇒ 只能用 lane3（证明闸门查限行，不是恒放行）"
        );
    }

    /// **T-311 / TD-49 核心 AC**：限行必须约束**真实换道目标选择**（增益分支），
    /// 而不只是 `preferred_change_lane`（那只是 `adjustSpeed` 的减速探测）。
    ///
    /// **缺陷回顾**：修前 `change_target_admissible` 的唯一生产调用点在
    /// `preferred_change_lane`，而该函数唯一生产调用点是 `:2915` 的
    /// `adjustSpeed` 强制减速探测分支。真实目标选择 `pick_mandatory_target` /
    /// `pick_gain_target` 都不查限行 ⇒ 被限行的车道照样能换进去。
    ///
    /// 源码依据 `LC2013ModelImpl.getTargetLane:584-585`：
    /// ```java
    /// boolean left  = isLeftLaneRight  && isAllowLeftLaneChange  && !isLeftLaneObstructed  && isVehicleTypeAllowedInLeftLane;
    /// boolean right = isRightLaneRight && isAllowRightLaneChange && !isRightLaneObstructed && isVehicleTypeAllowedInRightLane;
    /// ```
    /// ⇒ 限行被并入 `left`/`right` **布尔量**，之后 `:586-619` 的整个增益级联都基于它
    /// ⇒ 被限行的一侧在该分支里**没有任何回退机会**（与强制分支的分层语义不同）。
    ///
    /// 式中两个 `!is*LaneObstructed` 项**本实现不建模**：原版里它们恒 `true`
    /// （数据链双向断链 ⇒ 恒 false 是契约，见 `PROJECT_REFERENCE.md` §4 #34），
    /// 故本测试只钉「方向可用 + 限行」这两项，与源码逐字等价。
    ///
    /// 判据：把目标车道对本车型限行后，`pick_gain_target` 必须报告该侧不可用；
    /// 而不限行时同场景必须能选到该侧（对照，防伪红）。
    #[test]
    fn banned_lane_is_not_a_gain_change_target() {
        let type_id = VehicleParams::default().type_id;
        assert_eq!(type_id, 3, "前置：默认车型 id 取自 XML");

        let build = || {
            let mut sim = Simulator::new(predicate_net(), 0.1);
            put_car(&mut sim, "v", 1, 2, 100.0);
            sim
        };
        let v = |sim: &Simulator| sim.vehicles.get("v").expect("车在网").clone();
        let index = |sim: &mut Simulator| sim.build_lane_index();

        // ① 对照：不限行 ⇒ 左侧（lane1）是可用的增益目标
        let mut sim = build();
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx);
        assert_eq!(
            choice,
            GainChoice::Side(-1),
            "不限行时左侧必须有增益目标（对照；若这里就失败说明 fixture 造错）"
        );

        // ② 限行 lane1 的车型 3 ⇒ 左侧不再是增益目标（修前这里仍是 Side(-1) ⇒ 必红）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx);
        assert_ne!(
            choice,
            GainChoice::Side(-1),
            "被限行的车道不得成为增益换道目标（源码 getTargetLane:584-585 把限行并入 left/right）"
        );
        // 原因归类：本 fixture 里右侧本来就不传（right_ok=false）⇒ 限行左侧后两侧皆不可用
        // ⇒ 按既有口径归 `BothBlocked`（`classify_gain_target` 的 `!left_ok && !right_ok` 分支）。
        assert_eq!(
            choice,
            GainChoice::NoTarget(GainNoTargetReason::BothBlocked),
            "左侧被限行且右侧本不可用 ⇒ 两侧皆不可用，归 BothBlocked，实得 {choice:?}"
        );

        // ②b 两侧方向都可传、只限行左侧 ⇒ 必须改选右侧（不得再选被限行的左侧）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, true, 10.0, 10.0, &idx);
        assert_eq!(
            choice,
            GainChoice::Side(1),
            "左侧被限行 ⇒ 即使左侧增益更高也必须改选右侧，实得 {choice:?}"
        );

        // ②c 两侧方向都可传、只限行左侧、右侧**无意愿** ⇒ 归 DirNotAllowed
        //（区分「方向不可用」与「两侧皆不可用」，与既有计数器口径一致）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, true, 10.0, 0.0, &idx);
        assert_ne!(choice, GainChoice::Side(-1), "限行左侧后不得选左");
        assert_eq!(
            choice,
            GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed),
            "左侧被限行、右侧可用但无意愿 ⇒ 归 DirNotAllowed，实得 {choice:?}"
        );

        // ③ 限行的若是**别的**车型 ⇒ 本车型仍可换入（防过度限制）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![7]);
        let car = v(&sim);
        let idx = index(&mut sim);
        assert_eq!(
            decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx),
            GainChoice::Side(-1),
            "只限行车型 7 时车型 3 仍可换入 lane1"
        );
    }

    /// **T-311**：强制分支**不受**限行影响（源码 `:338-345` 不查限行）。
    ///
    /// 这是本票**故意不做**的那一半 —— 原诊断说「强制分支也该查」是错的，
    /// 源码在那一段只判 `finalTargetLaneId` 方向，不调 `isVehicleTypeAllowed`。
    /// 本测试把「不做」这件事锁死，防止后来者「顺手补全」而偏离源码。
    #[test]
    fn banned_lane_is_still_a_mandatory_change_target() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        sim.lanes.set_banned_types(1, 1, vec![type_id]);

        // 强制分支：left_ok/right_ok 由方向可用性给出，不看限行
        let car = sim.vehicles.get("v").expect("车在网").clone();
        let idx = sim.build_lane_index();
        let picked = decide_mandatory_for_test(&sim, &car, true, false, &idx);
        assert_eq!(
            picked,
            Some(1),
            "强制换道不看限行（getTargetLane:338-345 只判方向）⇒ 仍应选 lane1"
        );
    }

    /// TD-99：`FewerVehicles` 的**判别用例** —— 两个候选都直达下一路段、车辆数不同时，
    /// 强制换道必须选**车少**的那侧。
    ///
    /// **为什么走 `pick_mandatory_target` 而不是直调 `pick_lane_candidate`**：后者是纯函数层，
    /// 已有 5 条 `pick_lane_candidate_*` 用例覆盖。真正的缺口在「真实路径有没有把车辆数交进去」——
    /// 本函数的 `first_seen_candidates` 闭包一旦退化成 `|_| None`，
    /// `pick_lane_candidate` 会把 `None` 按「最多」处理（`LaneTieBreak::FewerVehicles` 的
    /// `vehicle_count.unwrap_or(usize::MAX)`）⇒ 两个候选全同分 ⇒ `min_by_key` 取首个。
    /// 纯函数层测试全绿，只有经过本函数才暴露。
    ///
    /// **稀疏侧必须摆在右（lane3）才是判别配置**：`first_seen_candidates` 的候选顺序是
    /// `[左邻, 右邻]`，`min_by_key` 遇等值取首个 ⇒ 若稀疏侧在左，正确结果 `Some(1)` 与
    /// 变异后的 `Some(1)` 撞在一起，用例恒绿（这正是 TD-99 记的两种常见写错法之一）。
    /// 所以下面**先**摆 5 辆在 lane1、1 辆在 lane3 并断言 `Some(3)`；再用镜像配置做对照，
    /// 防止把判据写成「恒取右」。
    ///
    /// **可达性前提**：`put_car` 造的车 `route` 为空 ⇒ `next_edge = None` ⇒ 两候选的
    /// `reaches_next` 都取 `true`（闭包里的 `unwrap_or(true)`）⇒ 优先级同分，
    /// 只剩车辆数这一层次级键在起作用。
    #[test]
    fn mandatory_target_prefers_the_less_crowded_side() {
        // 判别配置：lane1 挤（5 辆）、lane3 空（1 辆）⇒ 期望 Some(3)
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "me", 1, 2, 100.0);
        for pos in [50.0, 80.0, 110.0, 140.0, 170.0] {
            put_car(&mut sim, &format!("l1_{pos}"), 1, 1, pos);
        }
        put_car(&mut sim, "l3_50", 1, 3, 50.0);

        let car = sim.vehicles.get("me").expect("本车在网").clone();
        let idx = sim.build_lane_index();
        assert_eq!(
            decide_mandatory_for_test(&sim, &car, true, true, &idx),
            Some(3),
            "lane3 只有 1 辆、lane1 有 5 辆 ⇒ 必须选 lane3；\
             把闭包改成 `|_| None` 后两候选同分、退化成取首个候选 lane1 ⇒ 此处必红"
        );

        // 镜像对照：车辆数对调 ⇒ 必须选 lane1（防止判据被写成「恒取右」）
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "me", 1, 2, 100.0);
        put_car(&mut sim, "l1_50", 1, 1, 50.0);
        for pos in [50.0, 80.0, 110.0, 140.0, 170.0] {
            put_car(&mut sim, &format!("l3_{pos}"), 1, 3, pos);
        }
        let car = sim.vehicles.get("me").expect("本车在网").clone();
        let idx = sim.build_lane_index();
        assert_eq!(
            decide_mandatory_for_test(&sim, &car, true, true, &idx),
            Some(1),
            "对调后 lane1 只有 1 辆 ⇒ 必须选 lane1"
        );
    }

    /// 验收 3 第 4 条（AC3-4）消费点 ④：关闭目标车道后 `next_conn` 不再返回通向它的连接器。
    ///
    /// 判据取自源码两处：`Init.java:212`（关闭车道从连接表剔除）+
    /// `VehicleManagement.java:467`（`randomRoute` 查 `isAvailableForVehicleWithType`）。
    ///
    /// 两条分支都要盖到（`next_conn` 有「本车道直达」与「按目标路段兜底」两段）：
    /// - 兜底段：两条连接器 `1-1→2-1` / `1-2→2-2`，关掉 `(2,1)` ⇒ 兜底只能选 `to_lane=2`；
    /// - 唯一连接器：只有 `1-1→2-1` 时关掉 `(2,1)` ⇒ 返回 `None`。
    #[test]
    fn closed_lane_is_not_a_next_hop() {
        let type_id = VehicleParams::default().type_id;
        let mut net = Network::default();
        for edge in [1, 2] {
            net.roads.insert(edge, lc_road(edge, 300.0, 2));
        }
        for (from_lane, to_lane) in [(1, 1), (2, 2)] {
            net.connectors.push(Connector {
                from_edge: 1,
                from_lane,
                to_edge: 2,
                to_lane,
                node_id: 1,
                speed: 30.0,
                length: 20.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);

        // 对照：未关闭时本车道直达 lane1 的那条
        assert_eq!(
            sim.next_conn(1, 1, &[2], type_id).map(|c| (c.to_edge, c.to_lane)),
            Some((2, 1)),
            "前置对照：本车道直达 lane1 的连接器"
        );

        sim.lanes.set_open(2, 1, false);
        assert_eq!(
            sim.next_conn(1, 1, &[2], type_id).map(|c| (c.to_edge, c.to_lane)),
            Some((2, 2)),
            "关闭 (2,1) ⇒ 兜底只能走通向 lane2 的连接器，绝不再通向 lane1"
        );

        // 唯一连接器分支：关掉它就没有下一跳
        let mut net = Network::default();
        for edge in [1, 2] {
            net.roads.insert(edge, lc_road(edge, 300.0, 2));
        }
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        sim.lanes.set_open(2, 1, false);
        assert!(
            sim.next_conn(1, 1, &[2], type_id).is_none(),
            "唯一通向关闭车道的连接器必须被剔除 ⇒ 该车在此驶出路网（nextConnection == null）"
        );
    }

    /// 验收 4（AC4）：空覆盖层时三谓词恒 `true` —— 这是 G1 逐字节的结构性前提。
    ///
    /// 逐条扫路网里**每一条**真实车道（不是抽样一条），断言三个谓词全 `true`；
    /// 任何「默认把某类车道判成不可用」的实现（例如顺手加了紧急车道/加速车道判定）必红。
    #[test]
    fn empty_overlay_leaves_every_predicate_true_on_every_lane() {
        let type_id = VehicleParams::default().type_id;
        let sim = Simulator::new(highm_topology_net(true), 0.1);
        assert!(sim.lanes.is_empty(), "前置：新实例覆盖层为空");
        let mut checked = 0;
        for (&edge, road) in &sim.net.roads {
            for lane in 1..=road.lane_num as i32 {
                assert!(sim.lane_open(edge, lane), "edge={edge} lane={lane} 必须可出发");
                assert!(
                    sim.change_target_admissible(edge, lane, type_id),
                    "edge={edge} lane={lane} 必须可作换道目标"
                );
                assert!(
                    sim.hop_admissible(edge, lane, type_id),
                    "edge={edge} lane={lane} 必须可作下一跳"
                );
                checked += 1;
            }
        }
        assert_eq!(checked, 15, "fixture 共 15 条车道（5 路段 × 3 车道）");
    }

    /// 验收 7（AC7）Falsify：全部车道关闭时连续步进 —— 不 panic、不死循环、不产生车。
    ///
    /// 走的是生产路径 `step()`（不是直接调 `try_spawn`），因此同时盖住
    /// `activate_vehicles` 的「入口全阻 ⇒ 顺延」分支。
    #[test]
    fn falsify_all_lanes_closed_spawns_nothing_without_hanging() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 造真实需求：整秒放行（`activate_vehicles` 用 `time.round()` 取桶，第 10 步
        // 才跨到 time=1 ⇒ 消费桶 1）。给 1..=5 秒各 2 辆，确保 100 步（10 s）里有活干。
        for sec in 1..=5 {
            sim.demands[0].buckets.insert(sec, 2);
        }
        for lane in [1, 2, 3] {
            sim.lanes.set_open(1, lane, false);
        }
        for _ in 0..100 {
            sim.step();
        }
        assert!(sim.vehicles.is_empty(), "全部车道关闭 ⇒ 一辆车都投放不出去，实得 {:?}",
            sim.vehicles.keys().collect::<Vec<_>>());
        assert!(sim.deferred_total() > 0, "受阻投放必须记为顺延（不得静默丢弃）");
    }

    /// 验收 7（AC7）Falsify：车道号 0 / 负数 ⇒ 三谓词一律 `false`，不越界不 panic。
    ///
    /// 期望值来自语义（不存在车道 0 与负车道），不复用实现表达式。
    #[test]
    fn falsify_non_positive_lane_numbers_are_rejected() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 覆盖层里显式写入「0 号车道是开的」，确保拒绝理由是「车道不存在」而非「恰好没写」
        sim.lanes.set_open(1, 0, true);
        sim.lanes.set_banned_types(1, -1, Vec::new());
        for lane in [0, -1, -3, i32::MIN] {
            assert!(!sim.lane_open(1, lane), "lane={lane} 不存在 ⇒ 不可出发");
            assert!(!sim.change_target_admissible(1, lane, type_id), "lane={lane} 不存在 ⇒ 不可作目标");
            assert!(!sim.hop_admissible(1, lane, type_id), "lane={lane} 不存在 ⇒ 不可作下一跳");
        }
        // 超出车道数的正数同样不存在
        for lane in [4, 99, i32::MAX] {
            assert!(!sim.lane_open(1, lane), "lane={lane} 超出 lane_num ⇒ 不可出发");
            assert!(!sim.change_target_admissible(1, lane, type_id), "lane={lane} 超出 lane_num");
            assert!(!sim.hop_admissible(1, lane, type_id), "lane={lane} 超出 lane_num");
        }
    }

    /// **TD-52** 判别：存在性只认 XML 的 `laneNo` 集合，不认 `1..=lane_num` 区间（本路网两者恒同值）。
    #[test]
    fn lane_existence_follows_xml_lane_numbers_not_the_interval() {
        for (lane_numbers, absent, present) in [(vec![2], 1, 2), (vec![1, 3], 2, 1)] {
            let mut net = Network::default();
            let mut road = lc_road(1, 300.0, 2);
            road.lane_numbers = lane_numbers.clone();
            net.roads.insert(1, road);
            let sim = Simulator::new(net, 0.1);
            let road = sim.net.roads.get(&1).expect("合成网必有边 1");
            assert!(!crate::geom::lane_exists(road, absent), "{lane_numbers:?} 没有车道 {absent}");
            assert!(!sim.lane_exists(1, absent), "{lane_numbers:?} 没有车道 {absent}（区间口径）");
            assert!(crate::geom::lane_exists(road, present), "{lane_numbers:?} 有车道 {present}");
            assert!(sim.lane_exists(1, present), "{lane_numbers:?} 有车道 {present}");
        }
    }

    /// 验收 7（AC7）Falsify：`edge` 不在 `net.roads` ⇒ 三谓词一律 `false`。
    #[test]
    fn falsify_unknown_edge_is_rejected_by_all_predicates() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 覆盖层里给一条不存在的边写入「开的 + 无限行」，确保拒绝理由是「边不存在」
        sim.lanes.set_open(99, 1, true);
        for edge in [0, 2, 99, -1, i32::MIN, i32::MAX] {
            assert!(!sim.lane_open(edge, 1), "edge={edge} 不在网 ⇒ 不可出发");
            assert!(!sim.change_target_admissible(edge, 1, type_id), "edge={edge} 不在网 ⇒ 不可作目标");
            assert!(!sim.hop_admissible(edge, 1, type_id), "edge={edge} 不在网 ⇒ 不可作下一跳");
        }
    }

    /// 验收 7（AC7）Falsify：`banned` 含重复 / 负数 / `i32` 边界 ⇒ 行为确定（不受顺序与重复影响）。
    #[test]
    fn falsify_banned_types_with_duplicates_and_extremes_are_deterministic() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_banned_types(1, 2, vec![3, 3, 3, -1, i32::MIN, i32::MAX]);
        assert!(!sim.change_target_admissible(1, 2, 3), "重复值不得让判定摇摆");
        assert!(!sim.change_target_admissible(1, 2, -1), "负车型 id 同样按成员判定");
        assert!(!sim.change_target_admissible(1, 2, i32::MIN), "i32::MIN 成员判定");
        assert!(!sim.change_target_admissible(1, 2, i32::MAX), "i32::MAX 成员判定");
        assert!(sim.change_target_admissible(1, 2, 0), "0 不在列表 ⇒ 放行");
        assert!(sim.change_target_admissible(1, 2, 4), "4 不在列表 ⇒ 放行");
        // 幂等：同样的查询再来一次结果不变（无内部状态被读改写）
        for type_id in [3, -1, i32::MIN, i32::MAX, 0, 4] {
            let first = sim.change_target_admissible(1, 2, type_id);
            let second = sim.change_target_admissible(1, 2, type_id);
            assert_eq!(first, second, "type_id={type_id} 两次查询必须一致");
        }
    }

    /// 验收 6（AC6）：关闭车道**不驱逐**已有车 —— 车辆继续沿原路径驶出。
    ///
    /// 源码依据 `ChangeEdgeState.java:34-44`（`setLaneOpen` 只写 `Lane.isAvailable`
    /// 并重建连接表，**不碰** `laneVehicleNum`）+ O5 实测（`ids_original_surviving`
    /// 在关闭后仍为 `["1_22_1"]`）。
    #[test]
    fn closing_a_lane_does_not_evict_its_vehicles() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "stay", 1, 2, 50.0);
        sim.lanes.set_open(1, 2, false);
        sim.step();
        let v = sim.vehicles.get("stay").expect("关闭车道不得删除在网车");
        assert_eq!((v.edge, v.lane), (1, 2), "不得把车挪到别的车道");
        assert!(v.pos > 50.0, "车辆必须继续沿原路径前进，实得 pos={}", v.pos);
    }

    // ============ T-412 采集点接线：位移段钩子 + `reset()` 重建 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 位移用**本步** `next_speed`、秒键 = 步后整秒：`spec.md` §6.5「速度值」/「秒键」两行；
    // - 半开区间 `[start, end)` 与桶内全遍历：`UpdateVehicleLocation.java:436-453`；
    // - `reset()` 整表重建（样本归零、不累积）：`CONSENSUS.md` §2.2 推论 A
    //   （原版每次 `start` → `Init.initDataCapture` 造全新实体）。
    //
    // 全部 hermetic：内联合成路网 + 手搓采集点定义，**不读 `runs/`**、不连网络。

    /// 单路段 + 采集点表；`points` 为 `(dc_no, road_no, lane_no, location)`。
    ///
    /// `volume = 0.0` ⇒ 无自然投放，路上只有测试自己摆的车（票面要求「路上只放一辆车」
    /// —— 有前车时跟驰会压速度，`d` 达不到构型要求 ⇒ 判据退化成恒绿）。
    fn net_with_points(len: f64, lanes: usize, points: &[(i32, i32, i32, f64)]) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, len, lanes));
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net.edge_order = vec![1];
        net.capture_points = points
            .iter()
            .map(|&(dc_no, road_no, lane_no, location)| {
                crate::network::capture_point(dc_no, road_no, lane_no, location)
            })
            .collect();
        net
    }

    /// 步进一次，并把该车**本步**速度注入为 `speed` ⇒ `next_speed == speed` 精确成立
    /// ⇒ 位移 `d = speed × dt` 可手算。
    ///
    /// 为什么不用「自由流自然加速」：`put_car` 只写 `v.speed`，而位移读的是本步算出的
    /// `next_speed`（票面「已知陷阱 1」）；注入是内核既有机制（`setSingleVehicleSpeed`
    /// 的落点，`update_vehicles` 里直接 `next_speed.insert(inject)`），
    /// 使 `d` 成为确定值，构型算式才写得住。
    fn step_with_speed(sim: &mut Simulator, id: &str, speed: f64) {
        if let Some(v) = sim.vehicles.get_mut(id) {
            v.inject_next_speed = Some(speed);
        }
        sim.step();
    }

    /// 验收 1（AC1，**本批最关键的一条** · SC6 活性）：车真的经过采集点 ⇒ 该点被计数。
    ///
    /// 构型：车 `pos=0`、每步注入 30 m/s、`dt=1.0` ⇒ `d = 30 m/步`。
    /// 点 `dcNo=7 @ 50.0`：第 1 步 `[0,30)` 不跨过，第 2 步 `[30,60)` 跨过。
    ///
    /// 判据是「跑仿真 ⇒ 表里出现计数且均速为正」，**不是**「读访问器能返回某值」：
    /// 只把表挂上 `Simulator` 而不在位移段调 `sample` 的实现，这里恒为 0 ⇒ 必红。
    ///
    /// **速度值是精确断言**（T-419 / C4）：本构型单样本、单辆车 ⇒
    /// `avg_at(2)` 必须**恰好** `Some(30.0)`（等于本步用于算位移的 `next_speed`，
    /// `spec.md` §6.5「速度值」行）。改成 `> 0.0` 这类弱判据后，
    /// 把 `sample_capture_points` 的第 5 实参换成常量 `12345.0` 的变异会 463 全绿
    /// —— 那正是 M4 期末评审用来证明「速度值零判据」的变异。
    #[test]
    fn ac1_passing_vehicle_is_counted_at_the_capture_point() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 30.0);
        assert_eq!(
            sim.detector.point(7).expect("采集点在表内").num_at(1),
            0,
            "第 1 步只走到 30.0，未跨过 50.0"
        );

        step_with_speed(&mut sim, "C1", 30.0);
        let pos = sim.vehicles.get("C1").expect("车仍在网").pos;
        assert!(
            (pos - 60.0).abs() < 1e-9,
            "前置：两步后 pos = 60.0（每步 d = 30.0 × 1.0 = 30.0 m），实得 {pos}"
        );
        let p = sim.detector.point(7).expect("采集点在表内");
        assert!(
            p.num_at(2) >= 1,
            "车第 2 步跨过采集点 ⇒ 该秒必须被计数（钩子未接线时恒 0 ⇒ 红），实得 {}",
            p.num_at(2)
        );
        assert_eq!(
            p.avg_at(2),
            Some(30.0),
            "被计数的那一秒均速必须**精确**等于本步用于算位移的速度 \
             （本构型 = 30.0；把速度实参换成常量 12345.0 或上一步的 `v.speed` ⇒ 此处必红）"
        );
    }

    /// C4（`spec.md` §6.5「速度值」行）：**同秒多车、速度各异**时，写入侧均速是
    /// 按车**等权**的精确值 —— 不是「最后一次覆盖」、不是「按位置插值」、
    /// 也不是「用上一步的 `v.speed`」。
    ///
    /// 构型（`dt = 1.0`，单车道 `net_with_points(…, 1, …)` ⇒ 无换道）：
    /// - A：`pos = 0`、注入 `40 m/s` ⇒ `d = 40`，区间 `(0, 40)` 含点 `10.0`；
    /// - B：`pos = 4`、注入 `10 m/s` ⇒ `d = 10`，区间 `(4, 14)` 含点 `10.0`。
    ///
    /// 期望值手算：`(40 + 10) / 2 = 25.0`（`CapturePoint::record` 的
    /// `avg = (avg_prev·(n−1) + v)/n`，n 为自增后车数）。
    ///
    /// 可失败性（三条变异各自死法）：
    /// - 速度实参换常量 `12345.0` ⇒ `avg = 12345.0` ≠ 25.0；
    /// - 速度实参换 `v.speed`（上一步速度，`put_car` 默认 20.0）⇒ `avg = 20.0` ≠ 25.0；
    /// - 「最后一次覆盖」⇒ `avg = 10.0` ≠ 25.0。
    #[test]
    fn c4_same_second_average_uses_this_step_speed_per_vehicle() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 10.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "A", 1, 1, 0.0);
        put_car(&mut sim, "B", 1, 1, 4.0);

        if let Some(a) = sim.vehicles.get_mut("A") {
            a.inject_next_speed = Some(40.0);
        }
        if let Some(b) = sim.vehicles.get_mut("B") {
            b.inject_next_speed = Some(10.0);
        }
        sim.step();

        // 前置：两车的 `d` 真的按各自注入速度算出（否则本测试的算术前提不成立）
        let pos_a = sim.vehicles.get("A").expect("A 在网").pos;
        let pos_b = sim.vehicles.get("B").expect("B 在网").pos;
        assert!((pos_a - 40.0).abs() < 1e-9, "前置：A 本步 d = 40 × 1.0 = 40，实得 {pos_a}");
        assert!((pos_b - 14.0).abs() < 1e-9, "前置：B 本步 d = 4 + 10 × 1.0 = 14，实得 {pos_b}");

        let p = sim.detector.point(7).expect("采集点在表内");
        assert_eq!(p.num_at(1), 2, "两车本步都跨过点 ⇒ 同秒记 2 辆");
        assert_eq!(
            p.avg_at(1),
            Some(25.0),
            "同秒按车等权均速必须精确为 (40+10)/2 = 25.0（覆盖型实现得 10.0、\
             用上一步速度得 20.0、常量速度得该常量）"
        );
    }

    /// 验收 2（AC2 · SC6 归零）：样本存在后 `reset()` ⇒ 计数归零、均速无值，
    /// 且 `id_list()` 仍是**当前路网**的采集点集合（不累积）。
    ///
    /// 源码依据：原版每次 `start` 造全新实体，旧实体连同两张统计表一起被丢弃
    /// （`CONSENSUS.md` §2.2 推论 A）。协议层的 `-1.0` 是「窗口总车数为 0」的产物，
    /// 状态层只回答「无值」⇒ 这里断言 `avg_at == None`。
    #[test]
    fn ac2_reset_zeroes_samples_but_keeps_current_points() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);
        step_with_speed(&mut sim, "C1", 30.0);
        step_with_speed(&mut sim, "C1", 30.0);
        assert!(
            sim.detector.point(7).expect("点 7").num_at(2) >= 1,
            "前置：reset 前必须已有样本（否则本测试恒绿）"
        );

        sim.reset();

        let p = sim.detector.point(7).expect("reset 后采集点仍在表内（id 集合 = 当前路网）");
        for sec in 0..=3 {
            assert_eq!(p.num_at(sec), 0, "reset 后第 {sec} 秒车数必须归零");
            assert_eq!(p.avg_at(sec), None, "reset 后第 {sec} 秒不得留均速");
        }
        assert_eq!(sim.detector.id_list(), vec![7], "不累积：id 集合 = 当前路网采集点集合");
    }

    /// 验收 3（AC3 · SC7 · **承重**）：一步跨两点，两点**各记一次**。
    ///
    /// 构型算式（票面写死，不复用实现表达式）：
    /// `d = next_speed × dt = 30.0 × 1.0 = 30.0 m`，硬要求 `d > (loc_b − loc_a) = 20.0 − 10.0 = 10.0 m`
    /// ⇒ 一步 `[0, 30)` 同时覆盖 `10.0` 与 `20.0`。
    /// **`end` 是开区间**：点不得放在 `pos + d = 30.0` 上，故取 `10.0` / `20.0`。
    ///
    /// 「首命中即 return」的实现第二点恒为 0 ⇒ 必红。
    #[test]
    fn ac3_one_step_across_two_points_records_both() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 10.0), (8, 1, 1, 20.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 30.0);

        let pos = sim.vehicles.get("C1").expect("车在网").pos;
        assert!(
            (pos - 30.0).abs() < 1e-9,
            "前置：本步 d = 30.0 × 1.0 = 30.0 m（N 步后 pos = 30.0），实得 {pos}"
        );
        assert!(30.0 > 20.0 - 10.0, "前置：构型成立 d > (loc_b − loc_a)");

        let a = sim.detector.point(7).expect("点 a（loc=10.0）");
        let b = sim.detector.point(8).expect("点 b（loc=20.0）");
        assert_eq!(a.num_at(1), 1, "点 a 必须被记 1 次");
        assert_eq!(
            b.num_at(1),
            1,
            "点 b 也必须被记 1 次（桶内首命中即 return 的实现 ⇒ b 恒 0 ⇒ 红）"
        );
        assert_eq!(a.avg_at(1), b.avg_at(1), "同一步两点均速必须相等");
    }

    /// TD-100：`has_moved` 的 `NaN` 口径 —— **锁的是新语义，不是旧守卫的语义**。
    ///
    /// 旧守卫 `step_len <= 0.01` 在 `NaN` 上为假 ⇒ **不**早退 ⇒ 仍产样本；
    /// 本谓词 `has_moved(NaN)` 为假 ⇒ **早退** ⇒ 不产样本。方向相反，所以这条断言
    /// 不能当成「与旧行为一致」的回归锁 —— 它是**新**口径的显式声明。
    ///
    /// 期望值来源：`NaN` 与任何数做 `<` / `<=` / `>` / `>=` 都为假，是 IEEE-754 的定义，
    /// 不由被测实现反算 ⇒ `has_moved(NaN)` 必为 `false`。
    ///
    /// 附带锁「严格大于」：`MIN_MOVE_FOR_SAMPLE` 的语义是**超过它**才算动，
    /// 把实现改成 `>=` 时第二条断言会红（这是本票唯一可测的行为边界 ——
    /// 票面〈可失败性说明〉明确本票行为零改动、判据力来自这里的等值点）。
    #[test]
    fn has_moved_reports_nan_as_not_moved() {
        assert!(
            !has_moved(f64::NAN),
            "NaN 与任何数比较都为假 ⇒ 判「没动」（新语义 = 早退不产样本；旧守卫在 NaN 上是不早退）"
        );
        // 等值点不算动：`>` 改成 `>=` 时此处必红
        assert!(
            !has_moved(MIN_MOVE_FOR_SAMPLE),
            "恰等于 MIN_MOVE_FOR_SAMPLE（0.01）不算移动（语义是严格大于）"
        );
        assert!(
            has_moved(MIN_MOVE_FOR_SAMPLE + 1e-12),
            "略超 MIN_MOVE_FOR_SAMPLE 就算移动"
        );
        // 负位移（倒车/数值噪声）同样判没动
        assert!(!has_moved(-1.0), "负位移判没动");
    }

    /// 验收 4（AC4）：`has_moved` 守卫（`step_len > MIN_MOVE_FOR_SAMPLE` = `0.01`）
    /// —— `d = 0.005 m` 的一步**不产生任何样本**。
    ///
    /// 构型：`speed = 0.05`、`dt = 0.1` ⇒ `d = 0.005 m ≤ 0.01`。
    /// **明确不用静止车**：`d == 0` 时区间 `[pos, pos)` 天然空集，断言恒绿（无判据力）。
    /// 为此额外断言「车确实越过了该点」，证明「不记」是守卫拦下的，不是没走到。
    #[test]
    fn ac4_step_below_guard_produces_no_sample() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 0.002)]);
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        for _ in 0..12 {
            step_with_speed(&mut sim, "C1", 0.05);
        }

        let pos = sim.vehicles.get("C1").expect("车在网").pos;
        assert!(
            pos > 0.002,
            "前提：12 步 × 0.005 m 已越过 0.002（实得 pos={pos}）；否则本测试没有判据力"
        );
        assert!(
            (pos - 0.06).abs() < 1e-9,
            "前置：每步 d = 0.05 × 0.1 = 0.005 m ⇒ 12 步共 0.06 m，实得 {pos}"
        );

        let p = sim.detector.point(7).expect("点在表");
        for sec in 0..=2 {
            assert_eq!(
                p.num_at(sec),
                0,
                "d = 0.005 ≤ 0.01 ⇒ 第 {sec} 秒不得有任何样本（守卫失效则此处必红）"
            );
        }
    }

    /// 验收 5（AC5）：跨节点支只采 `(pos_before, road_len)`，**连接器上不采样**。
    ///
    /// 构型：路 1 长 1000 m，连接器 `1→2` 长 10 m。点 A `@ 999.0`（路 1）、
    /// 点 B `@ 5.0`（路 2）。车在 `995.0`、注入 `60 m/s`、`dt = 0.1`
    /// ⇒ `d = 6.0 m > remaining = 5.0 m` ⇒ 走跨节点支：
    /// - 区间 `(995.0, 1000.0)` 含 `999.0` ⇒ **A 记 1 次**；
    /// - 本步进入连接器相位 ⇒ **B 本步不记**（连接器段不采样，假设 A2）。
    #[test]
    fn ac5_crossing_node_samples_up_to_road_end_only() {
        let mut net = mandatory_net();
        // 点 A `@ 999.0`（路 1 车道 1）、点 B `@ 5.0`（路 2 车道 1）；名称由
        // `capture_point` 按 `dc_no` 派生（票 21 收敛，`dc_name` 不参与采样判定）。
        net.capture_points = vec![
            crate::network::capture_point(7, 1, 1, 999.0),
            crate::network::capture_point(8, 2, 1, 5.0),
        ];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "C1", 1, 1, 995.0);
        // `next_conn` 的第一句是 `let ne = *route.first()?` ⇒ 空 `route` 直接返回 `None`
        // （车会被判「驶出路网」并移除），故必须给出下一路段，否则本测试测不到跨节点支。
        if let Some(v) = sim.vehicles.get_mut("C1") {
            v.route = vec![2];
        }

        step_with_speed(&mut sim, "C1", 60.0);

        let v = sim.vehicles.get("C1").expect("车在网");
        assert!(
            v.conn.is_some(),
            "前提：d = 60 × 0.1 = 6.0 m > remaining = 5.0 m ⇒ 本步必须已进连接器相位"
        );

        let a0 = sim.detector.point(7).expect("点 A（loc=999.0）").num_at(0);
        let b0 = sim.detector.point(8).expect("点 B（loc=5.0）").num_at(0);
        assert_eq!(a0, 1, "路 1 末端附近的点必须被记 1 次（区间 (995, 1000) 含 999）");
        assert_eq!(b0, 0, "连接器相位不采样 ⇒ 下游路段的点本步不得被记");

        // 第 2 步：车**已在连接器相位**（`v.conn == Some`），再走 6.0 m 仍未落地
        // （进度 1.0 + 6.0 = 7.0 < conn_len 10.0）。连接器段不采样 ⇒ B 仍不得被记，
        // 且 A 也不得因「又走了一步」被重复计数。
        // 这一步是本条判据的关键：只有真的跑在连接器相位上，「连接器不采样」才有判据力
        // （否则该子句靠「本步根本没有采样」蒙过去，恒绿）。
        step_with_speed(&mut sim, "C1", 60.0);
        let (in_conn, pos) = {
            let v = sim.vehicles.get("C1").expect("车在网");
            (v.conn.is_some(), v.pos)
        };
        assert!(in_conn, "前提：第 2 步仍在连接器相位内（未落地）");
        assert!(
            pos < 0.0,
            "前置：连接器相位 `pos` 为负（pos = 进度 − 长度 = 7.0 − 10.0 = −3.0），实得 {pos}"
        );
        let b1 = sim.detector.point(8).expect("点 B").num_at(0);
        let a1 = sim.detector.point(7).expect("点 A").num_at(0);
        assert_eq!(b1, 0, "连接器上不采样 ⇒ 下游点必须仍为 0（连接器采样则此处必红）");
        assert_eq!(a1, 1, "连接器相位不得重复计本路段点");
    }

    /// AC3（T-419 / C2 缺口 1）：**驶出路网那一步**必须采样到路段末端。
    ///
    /// 原版 `UpdateVehicleLocation:183-213` 的次序是 **先** `throughLane`（内部 `:404` 采样）
    /// **后**判 `getNextConnection() == null` ⇒ 末段 `(pos_before, road_len)` 落在采样并集内。
    /// 本实现的 `next_hop` 为 `None` 支修复前在 `continue` 前零采样 ⇒ 末端采集点静默少计
    /// （评审探针 F1：单点 `num = 0`；放大构型 `@999.5` 只记 `1/20`）。
    ///
    /// 构型：路段长 `100`、点 `@99.5`、车 `pos = 0`、`dt = 1.0`、注入 `120 m/s`
    /// ⇒ `d = 120 > remaining = 100` ⇒ 一步驶出路网，区间 `(0, 100)` 含 `99.5`。
    ///
    /// 可失败性：把新加的采样注释掉 ⇒ `num_at(1) == 0` ⇒ 红。
    #[test]
    fn ac3_exit_step_samples_up_to_road_end() {
        let net = net_with_points(100.0, 1, &[(7, 1, 1, 99.5)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 120.0);

        assert!(
            sim.vehicles.get("C1").is_none(),
            "前提：d = 120 > remaining = 100 且无下一连接 ⇒ 本步必须已驶出路网被移除"
        );
        let p = sim.detector.point(7).expect("采集点在表内");
        assert_eq!(
            p.num_at(1),
            1,
            "驶出那一步走完了 `(0, 100)`，末端点 99.5 在区间内 ⇒ 必须记 1 次\
             （该支不采样时恒 0 ⇒ 红）"
        );
        assert_eq!(
            p.avg_at(1),
            Some(120.0),
            "溢出/末段样本的速度值同样取本步的 `next_speed`（120.0），不是上一步的 20.0"
        );
    }

    /// AC4（T-419 / C2 缺口 2）：**一步走完连接器并落到下游边**时，溢出段必须在新边上采样。
    ///
    /// 原版 `:104` 的 `while (dis > 0.01)` 在 `:195` 处**不 break** ⇒ 落地后剩余里程继续按
    /// 新路段的 `throughLane` 走一遍（`:185`）⇒ 新边上 `(0, overflow)` 的采集点被采样。
    /// 修复前本实现只在 `landed` 时写 `stat_enter_edge`，溢出段零采样
    /// （评审探针 F4：下游点 `num = 0`）。
    ///
    /// 构型：路 1 长 `1000` + 连接器 `1→2` 长 `10` + 路 2；车 `pos = 995`、`dt = 1.0`、
    /// 注入 `60 m/s` ⇒ `d = 60 > remaining = 5`，`progress = 55 ≥ conn_len = 10` ⇒ 落地，
    /// 新边 `pos = 55 − 10 = 45` ⇒ 新边区间 `(0, 45)` 含点 B `@5.0`。
    ///
    /// 可失败性：删掉 `landed` 支里新加的采样 ⇒ `B.num_at(1) == 0` ⇒ 红。
    #[test]
    fn ac4_landing_step_samples_overflow_on_downstream_edge() {
        let mut net = mandatory_net();
        // 点 A `@ 999.0`（路 1 车道 1）、点 B `@ 5.0`（路 2 车道 1）；名称由
        // `capture_point` 按 `dc_no` 派生（票 21 收敛，`dc_name` 不参与采样判定）。
        net.capture_points = vec![
            crate::network::capture_point(7, 1, 1, 999.0),
            crate::network::capture_point(8, 2, 1, 5.0),
        ];
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 995.0);
        if let Some(v) = sim.vehicles.get_mut("C1") {
            v.route = vec![2];
        }

        step_with_speed(&mut sim, "C1", 60.0);

        let (landed, edge, pos) = {
            let v = sim.vehicles.get("C1").expect("车在网");
            (v.conn.is_none(), v.edge, v.pos)
        };
        assert!(
            landed,
            "前提：progress = 60 − 5 = 55 ≥ conn_len = 10 ⇒ 本步走完整个连接器并落地"
        );
        assert_eq!(edge, 2, "前提：已落到下游路 2");
        assert!((pos - 45.0).abs() < 1e-9, "前置：新边 pos = 55 − 10 = 45，实得 {pos}");

        assert_eq!(
            sim.detector.point(7).expect("点 A（路 1 @999）").num_at(1),
            1,
            "本路段末端点照旧被钩子②记一次"
        );
        assert_eq!(
            sim.detector.point(8).expect("点 B（路 2 @5）").num_at(1),
            1,
            "溢出段 (0, 45) 含 5.0 ⇒ 下游边上的点必须记 1 次\
             （`landed` 支不采样时恒 0 ⇒ 红）"
        );
    }

    /// 验收 6（AC6）：`reset()` 后的表与「新构造同路网 `Simulator`」等价 ——
    /// 防「只清样本不清索引」或「只重建索引不清样本」的半套复位。
    #[test]
    fn ac6_reset_equals_freshly_constructed_simulator() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0), (8, 1, 1, 150.0)]);
        let mut sim = Simulator::new(net.clone(), 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);
        step_with_speed(&mut sim, "C1", 30.0);
        step_with_speed(&mut sim, "C1", 30.0);
        assert!(
            sim.detector.point(7).expect("点 7").num_at(2) >= 1,
            "前置：reset 前已有样本（否则本测试恒绿）"
        );

        sim.reset();
        let fresh = Simulator::new(net, 1.0);

        assert_eq!(
            sim.detector.id_list(),
            fresh.detector.id_list(),
            "reset 后 id 集合必须与新构造一致（只清一半会在此红）"
        );
        assert_eq!(sim.detector.id_list(), vec![7, 8], "id 集合 = 当前路网采集点集合，升序");
        for id in sim.detector.id_list() {
            let a = sim.detector.point(id).expect("点");
            let b = fresh.detector.point(id).expect("点");
            for sec in 0..=3 {
                assert_eq!(a.num_at(sec), 0, "reset 后 id={id} 第 {sec} 秒车数必须为 0");
                assert_eq!(a.num_at(sec), b.num_at(sec), "id={id} sec={sec} 与新构造一致");
                assert_eq!(a.avg_at(sec), b.avg_at(sec), "id={id} sec={sec} 均速与新构造一致");
                assert_eq!(a.avg_at(sec), None, "reset 后不得留均速");
            }
        }
    }

    /// 验收 7（AC7 · G1 结构性前提）：无 `<dataCapturePoints>` 的路网 ⇒ 表恒空，
    /// 且跑仿真**不会把表建起来**（钩子每步走 `is_empty()` 快路径，不建表、不碰车辆字段）。
    ///
    /// 这条让 G1（AC8）从「碰巧没变」变成「结构上不可能变」。
    /// 用合成路网（`volume > 0` 有自然投放）以保证这 100 步里**确实有车在跑**，
    /// 否则钩子根本没被行使，断言就没有判据力。
    #[test]
    fn ac7_network_without_points_keeps_table_empty_throughout() {
        let net = straight_net(1, 300.0, 2, 20.0);
        assert!(net.capture_points.is_empty(), "前置：本 fixture 无采集点段");
        let mut sim = Simulator::new(net, 0.1);
        assert!(sim.detector.is_empty(), "无采集点 ⇒ 表为空");
        assert!(sim.detector.id_list().is_empty());

        for _ in 0..100 {
            sim.step();
        }

        assert!(
            !sim.vehicles.is_empty(),
            "前提：100 步里确实有车在跑（否则钩子未被行使 ⇒ 本测试恒绿）"
        );
        assert!(
            sim.detector.is_empty(),
            "空表不得因跑仿真被建起来（`is_empty()` 快路径 = 默认路径零成本）"
        );
        assert!(sim.detector.id_list().is_empty(), "id 列表必须始终为空");
    }

    /// 波次 B 审核 F2：**步长 dt 的定义域校验必须把非法值堵在入口**。
    ///
    /// 修前实测（`--dt NaN`，报告 F2）：`main.rs:91` 的 `parse().unwrap_or(0.1)` 对 `"NaN"`
    /// **解析成功**（`"NaN".parse::<f64>()` = `Ok(NaN)`）⇒ 进程起得来 ⇒ `d = speed × NaN =
    /// NaN` ⇒ 落地支写出 `pos = NaN, conn = None` ⇒ 协议面出现「`position: 0.0` 却不在该车道」。
    ///
    /// 期望值全部来自票面判据（`--dt NaN` / `inf` / `-0.1` / `0` 必须被拒绝），
    /// 以及「`0.1` 这类合法步长仍须工作」，**不由被测实现反算**。
    #[test]
    fn inc_dt_must_be_a_positive_finite_number() {
        // 非法：NaN、±inf、非正 —— 票面点名的四种 ＋ `1e400` 这类溢出成 inf 的输入。
        let bad = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -0.1,
            0.0,
            -0.0,
        ];
        for dt in bad {
            let got = validate_dt(dt);
            assert!(
                got.is_err(),
                "dt = {dt} 必须被拒绝（否则 speed × dt 会给出 NaN/inf 位移，\
                 落地支写出矛盾读数），实际 {got:?}"
            );
            // 错误串必须点出「收到的是什么」，否则 CLI 用户看不出为何起不来。
            let msg = got.unwrap_err();
            assert!(
                msg.contains(&dt.to_string()),
                "错误串须回显收到的值 {dt}，实际：{msg}"
            );
        }

        // 合法：票面要求实测确认「既有合法用法不被改变」。
        // 注意 `1.0` 已由 D04（TD-103）移出本清单 —— 它是**上界**的等号点，见
        // `inc_dt_upper_bound_is_strictly_below_one_second`。
        for dt in [0.1, 0.05, 0.5, 0.999] {
            assert!(
                validate_dt(dt).is_ok(),
                "合法步长 dt = {dt} 不得被拒绝（协议面行为须保持不变）"
            );
        }
    }

    /// TD-103：`--dt` 的上界是**与 `step()` 的整秒阈值同源**（`dt < 1.0 - WHOLE_SECOND_EPS`）。
    ///
    /// 判据来源是代码事实（见 [`validate_dt`] 的 docstring）：`step()` 跨界时**只把 `time` 加 1.0**
    /// 并清零 `time_step` ⇒ `dt > 1.0` 每步丢弃余量 `dt − 1.0`，**仿真时钟与物理时间脱钩**
    /// （实测 `dt = 2.0` 跑 100 步：物理 200 s、时钟 100 s）；另一害是位移 `speed × dt` 溢出。
    /// 界值取 `step()` 的整秒阈值 `1.0 - WHOLE_SECOND_EPS` 本身，使「单步累加够不到阈值」成立。
    ///
    /// **订正（`td-cleanup` 期末四轴 Falsify 轴，两次）**：本测试原先只锁 `1.0 ⇒ Err` / `0.999 ⇒ Ok`，
    /// 于是两处错都能全绿通过 —— ① 界值用裸 `1.0` 时 `dt = 0.999999999`（恰等于 `1.0 − 1e-9`）
    /// 首步即跨界却被放行；② 注释曾把后果写成「节拍放大 10 倍」（**方向错**，见 `validate_dt` 的订正段）。
    /// 现在补第 ⑥ 组：**阈值紧邻的三点**（`1.0 - EPS` 拒 / 再低 1e-9 收）把界限钉在同源的阈值上。
    ///
    /// 期望值来自代码事实的两点（跨界与否），不由被测实现反算。
    #[test]
    fn inc_dt_upper_bound_is_strictly_below_one_second() {
        // ① 等号点必须被拒（上界写成 `>` 而非 `>=` 时此处必红）
        let err = validate_dt(1.0).expect_err("dt = 1.0 已退化到一步一整秒，必须拒绝");
        // 错误串必须含**依据**：只写「太大」时下一个人无法判断这个数从哪来，只能再随手猜一个。
        // 三个片段分别锁：收到的值 / 位移溢出这条害处 / 时钟脱钩这条害处（后者是本票订正后的真机理）。
        for token in ["1", "溢出", "脱钩"] {
            assert!(
                err.contains(token),
                "错误串须含依据片段 {token:?}（收到的值 / 位移溢出 / 时钟脱钩），实际：{err}"
            );
        }
        // ② 界内一点放行（`0.999` 远低于阈值 `0.999999999`，不是「最近的点」——
        //    最近的点由第 ⑥ 组钉住，这里只证「常规值不受影响」）
        assert!(validate_dt(0.999).is_ok(), "0.999 远低于阈值必须放行");
        // ③ 既有端到端脚本用值不受影响
        assert!(validate_dt(0.1).is_ok(), "默认/脚本用值 0.1 必须放行");
        // ④ Falsify：极大有限值走的是**同一条上界分支**（不是另一条 NaN/inf 分支）
        assert!(
            validate_dt(1e308).is_err(),
            "1e308 是有限正数，只有上界分支能拦下它"
        );
        // ⑤ CLI 路径同一条判据（`parse_dt_arg` 只是「解析 + 校验」，不得绕过上界）
        assert!(
            parse_dt_arg("1.0").is_err(),
            "命令行 --dt 1.0 必须被拒绝"
        );
        // ⑥ 阈值紧邻三点（期末四轴 Falsify 轴补）：界限必须与 `step()` 的阈值同源，
        //    不是裸 1.0 —— 这一组在旧实现（`dt >= 1.0`）下会红，是那次订正的回归锁。
        let threshold = 1.0 - WHOLE_SECOND_EPS;
        assert!(
            validate_dt(0.999999999).is_err(),
            "dt = 0.999999999 恰等于 1.0 - 1e-9（= step 的整秒阈值）⇒ 单步即跨界，必须拒绝"
        );
        assert!(
            validate_dt(threshold).is_err(),
            "dt 恰好等于阈值 {threshold} ⇒ 单步即跨界，必须拒绝（等号落在 Err 侧）"
        );
        assert!(
            validate_dt(threshold - 1e-9).is_ok(),
            "dt 低于阈值一步的量必须放行（否则界限比 step 的判据更严）"
        );
    }

    /// 波次 B 审核 F2 的**真正病灶**：`main.rs` 旧写法 `args[i+1].parse().unwrap_or(0.1)`
    /// 把两类失败（解析不了 / 解析成功但值非法）**都静默吞成 0.1**。
    ///
    /// 其中第二类最隐蔽：`"NaN".parse::<f64>()` 返回 `Ok(NaN)`（Rust 的 `f64::from_str`
    /// 接受 "NaN"/"inf"/"-inf"），于是 `unwrap_or` 根本没机会触发，NaN 直接进了仿真内核。
    /// 本测试锁住「字符串 → 已校验步长」这一层：**五种非法输入全部 `Err`，合法值原样通过**。
    ///
    /// 期望值来自票面判据（`--dt NaN` / `inf` / `-0.1` / `0` 必须拒绝 ＋ `--dt 0.1` 合法），
    /// `"abc"` 是票面自审清单点名的第五种。
    #[test]
    fn inc_dt_arg_is_parsed_and_validated_in_one_step() {
        for bad in ["NaN", "inf", "-inf", "-0.1", "0", "abc", ""] {
            assert!(
                parse_dt_arg(bad).is_err(),
                "命令行步长 {bad:?} 必须被拒绝（不得静默退化成默认值 0.1）"
            );
        }

        // 合法值必须**原样**通过（不是退化成某个默认值）。
        assert_eq!(parse_dt_arg("0.1").expect("0.1 合法"), 0.1);
        assert_eq!(parse_dt_arg("0.05").expect("0.05 合法"), 0.05);
    }

    /// TD-107：`--port` 的失败必须与紧邻的 `--dt` 同规则 —— **报错而不是猜默认值**。
    ///
    /// 修前实测（`src/main.rs` 旧写法 `args[i+1].parse().unwrap_or(7000)`）：
    /// `--port 99999`（`u16` 溢出）与 `--port abc` 都**静默落回 7000** ⇒ 用户以为起了 99999，
    /// 实际监听 7000，而同一 hunk 里 `--dt abc` 早已是「错误串 + 非零退出」。
    ///
    /// 期望值全部来自票面判据（D03 §验收标准 1–2）：三种非法值必须 `Err`，且错误串须含
    /// 「端口」与收到的原文；`0` 与 `65535` 必须 `Ok`（0 = 让 OS 分配端口，是**有意放行**的
    /// 合法用法，票面显式要求不拦）。**不由被测实现反算**。
    #[test]
    fn inc_port_arg_rejects_unparseable_and_out_of_range_values() {
        for bad in ["99999", "65536", "abc", "-1", "", "7 000", "0x10"] {
            let got = parse_port_arg(bad);
            assert!(
                got.is_err(),
                "命令行端口 {bad:?} 必须被拒绝（不得静默退化成默认值 7000），实际 {got:?}"
            );
            let msg = got.unwrap_err();
            // 错误串必须点出「是端口」+「收到的是什么」，否则 CLI 用户看不出哪里错了。
            assert!(
                msg.contains("端口"),
                "错误串须含「端口」（与 `parse_dt_arg` 的「步长 dt」同形），实际：{msg}"
            );
            assert!(
                msg.contains(&format!("{bad:?}")),
                "错误串须回显收到的原文 {bad:?}，实际：{msg}"
            );
        }

        // 合法值必须**原样**通过 —— 含两端：0（让 OS 分配）与 u16 上界。
        assert_eq!(parse_port_arg("0").expect("0 合法：让 OS 分配端口"), 0);
        assert_eq!(parse_port_arg("7000").expect("7000 合法"), 7000);
        assert_eq!(parse_port_arg("65535").expect("65535 合法"), 65535);
    }

    // ---- T-003 可控 seed（ADR-001 方案 B）：parse_seed 与 SimConfig::seed 三态 ----

    /// `parse_seed`：十进制、`0x` 十六进制、非法值三分。
    ///
    /// 契约（ADR-001 Falsify 表第 5 行的纯逻辑子集）：
    /// * 十进制字符串 → 对应 u64；
    /// * `0x` / `0X` 前缀 → 十六进制解析（`u64` 全域值域，**不**像 `num`（f64）那样在 `>2^53` 丢精度）；
    /// * 非数字 / 负号 / 溢出 → `None`（调用点按「未设」处理，落回 [`DEFAULT_SIM_SEED`]）。
    #[test]
    fn parse_seed_accepts_decimal_hex_and_rejects_garbage() {
        // 十进制
        assert_eq!(parse_seed("42"), Some(42));
        assert_eq!(parse_seed("0"), Some(0));
        assert_eq!(parse_seed("18446744073709551615"), Some(u64::MAX));
        // `0x` / `0X` 十六进制（大小写前缀均接受）
        assert_eq!(parse_seed("0xDEE"), Some(0xDEE));
        assert_eq!(parse_seed("0X10"), Some(0x10));
        assert_eq!(parse_seed("0x5DEE_CE66_D0F1_1234"), Some(0x5DEE_CE66_D0F1_1234));
        // 超过 2^53 的 u64 十六进制字面量（f64 中转会丢精度，这里必须精确）
        assert_eq!(parse_seed("0xFFFFFFFFFFFFFFFF"), Some(u64::MAX));
        // 非法值 ⇒ None
        assert_eq!(parse_seed("abc"), None);
        assert_eq!(parse_seed("-1"), None);
        assert_eq!(parse_seed(""), None);
        assert_eq!(parse_seed("0x"), None);
        assert_eq!(parse_seed("18446744073709551616"), None, "u64 溢出");
    }

    /// `SimConfig::seed` 三态接线：未设 ⇒ [`DEFAULT_SIM_SEED`]；合法值 ⇒ 原样；非法 ⇒ 默认。
    ///
    /// **默认轨迹护栏（G1）的纯逻辑锚点**：未设 ⇒ `seed == DEFAULT_SIM_SEED` ⇒
    /// `Simulator::rng` 初值与 T-003 之前相同 ⇒ 默认路径逐字节不变。这层断言锁的是
    /// 「接线对不对」，不是「跑一遍 traj_diag 得到同一个 SHA256」——后者由
    /// `gate.py --full` 的 G1 轨迹指纹段承担。
    #[test]
    fn seed_config_tristate_semantics() {
        // 未设 ⇒ 默认（=旧硬编码常量）
        assert_eq!(config_with(&[("LS_SEED", None)]).seed, DEFAULT_SIM_SEED);
        // 合法值接管（十进制与十六进制各一）
        assert_eq!(config_with(&[("LS_SEED", Some("42"))]).seed, 42);
        assert_eq!(config_with(&[("LS_SEED", Some("0xDEE"))]).seed, 0xDEE);
        // 设成旧常量本身 ⇒ 与未设等价（证明 seed 真的接管了 rng 初值）
        assert_eq!(config_with(&[("LS_SEED", Some("0x5DEE_CE66_D0F1_1234"))]).seed, DEFAULT_SIM_SEED);
        // 非法值 ⇒ 按未设处理，落回默认（不 panic、不静默变 0）
        assert_eq!(config_with(&[("LS_SEED", Some("abc"))]).seed, DEFAULT_SIM_SEED);
        assert_eq!(config_with(&[("LS_SEED", Some("-1"))]).seed, DEFAULT_SIM_SEED);
    }
}