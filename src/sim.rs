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

use self::demand::DemandSource;
use self::vsl::VslControl;

/// 需求/投放子系统（`src/sim/demand.rs`，TD-161 / T-110A 整块搬入的子模块；详见该文件头）。
mod demand;

/// RSU / VSL / BSM 子系统（`src/sim/vsl.rs`，TD-162 / T-110B 整块搬入的子模块；详见该文件头）。
mod vsl;

/// LC2013 换道子系统（`src/sim/lane_change.rs`，TD-186 整块搬入的后代模块；详见该文件头）。
mod lane_change;

/// 内核协议视图 / 命令 seam（`src/sim/protocol.rs`，TD-187 整块收口；详见该文件头）。
mod protocol;

/// 步观察者快照 seam（`src/sim/observer.rs`，TD-189 统一 x_y/方向角/排序；详见该文件头）。
mod observer;

use self::lane_change::{
    first_seen_candidates, lane_change_allowance, pick_lane_candidate, LaneTieBreak, LcVehicle,
};

/// [`Simulator::rsu_status`] 的返回类型（TD-169）：子模块是私有的，但公共方法的返回类型必须能命名。
pub use self::vsl::RsuStatus;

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
    fn update_pedestrian_stop_hold(&mut self) -> bool {
        let (next, hold) = Self::next_pedestrian_stop_hold(self.speed, self.ped_stopped_frame_count);
        self.ped_stopped_frame_count = next;
        hold
    }

    /// [`Self::update_pedestrian_stop_hold`] 的**无克隆**纯计算版：`(新计数, 是否停驶保持)`。
    ///
    /// 速度循环里旧实现为了算这一步而 `v.clone()` 整辆 `Vehicle`（含 `id` / `route` 堆分配）
    /// 每车每步一次（批次 117 / TD-183）。本函数只依赖 `speed` 与当前计数，结果逐位等价。
    fn next_pedestrian_stop_hold(speed: f64, count: u8) -> (u8, bool) {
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

/// 车道占用索引：每条车道按 `(pos, id)` 升序排列的车辆列表。
///
/// 批次 117（TD-183）：列表元素存 `(pos, rank)`，`rank` 是 `ids` 按字典序升序的下标；
/// `rank` 的大小顺序与 `id` 的字典序完全一致 ⇒ `(pos, rank)` 排序等价于 `(pos, id)`。
/// 旧实现每个占位都克隆一份 `String` id（每车每步 1–2 次堆分配），并另有一遍
/// `ids_collect_sort` 收集排序全部 id；现在 `ids` 只在此处收集一次（同时作为
/// `update_vehicles` 的遍历序），占位只存 4 字节下标。
#[derive(Default)]
struct LaneIndex {
    lists: HashMap<(i32, i32), Vec<(f64, u32)>>,
    /// 按字典序升序的全部车辆 id（`rank` = 下标）。
    ids: Vec<String>,
    /// 与 `ids` 同下标：车长（`leader_in_lane` / `follower_in_lane` 的自身车长回退用）。
    lens: Vec<f64>,
    /// 与 `ids` 同下标：`conn` 快照（`LS_CONN_LEADER_SAME_CONN` / 前视同连接器判定）。
    conns: Vec<Option<Conn>>,
}

impl LaneIndex {
    fn list(&self, edge: i32, lane: i32) -> Option<&[(f64, u32)]> {
        self.lists.get(&(edge, lane)).map(|v| v.as_slice())
    }

    fn id(&self, rank: u32) -> &str {
        &self.ids[rank as usize]
    }

    /// 车辆 id → 字典序 rank（不在索引里返回 `None`；测试夹具可能传未入网的 `me`）。
    fn rank(&self, id: &str) -> Option<u32> {
        self.ids
            .binary_search_by(|x| x.as_str().cmp(id))
            .ok()
            .map(|i| i as u32)
    }
}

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
    ///
    /// **判据口径（TD-171）**：停驶谓词（f32 收窄 + 严格小于，唯一实现在 `crate::halt`），
    /// 不再是旧的内联 f64 `< 0.1`；两者在 `(0.09999999776, 0.1)` 窗内不同义（见 `halt.rs` 文档）。
    zip_cap_sub_tenth: u64,
    /// 纯诊断计数：连接器入口准入（⑦ `cap_conn_admission`）触发**且**压后速度低于停驶阈值的车辆步数。
    ///
    /// `LS_CONN_GAP` 默认 0 ⇒ 默认路径本站恒不触发 ⇒ 本字段**预期恒 0**；非 0 说明有配置泄漏。
    /// 用途：证伪「连接器准入是否在默认下产生 halting dwell」。
    /// 判据口径同 `zip_cap_sub_tenth`：停驶谓词（f32 收窄，TD-171）。
    conn_adm_sub_tenth: u64,
    /// 纯诊断计数：**真在连接器内**（`v.conn.is_some()`）且本步速度链终值低于停驶阈值的车辆步数。
    ///
    /// 这是「连接器内 dwell 累计」的主诊断落点——默认路径下 ⑦⑧ 两站都关，
    /// 连接器内唯一会作用的速度约束是跟驰（`own_leader` 经 `conn_leader` / `conn_tail_progress`
    /// 选出的缺口）。halting 判据 `speed < 0.1`（`tools/flow_compare.py:161`）。
    /// 判据口径同 `zip_cap_sub_tenth`：停驶谓词（f32 收窄，TD-171）。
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
    // 字段可见性（T-112B / TD-180）：`pub` 只留给 bin（`src/bin/*`）直接读的 6 个字段
    // （`net` / `time` / `dt` / `vehicles` / `spawn` / `stats`）；其余一律 `pub(crate)`
    // （crate 内协议模块照旧可读；外部只剩方法面）。
    pub net: Network,
    /// 交叉口信号表（相位构型 + 相位时钟）。`new()` 建、`reset()` 整表重建；
    /// 每满 1 仿真秒由 `step()` 推进一拍（原版 `IntesectionControl.phaseChange`）。
    ///
    /// 默认路网（`highM`）四相位全 `GGG` ⇒ 六个连接器恒绿 ⇒ 本表只在自己的
    /// `BTreeMap`/`i32` 里变化，不进任何排序键、不改车辆字段 ⇒ 轨迹逐字节不变。
    pub(crate) signals: IntersectionTable,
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
    /// `pub(crate)`：协议层（T-413 起的 `detector_api`）要读它取「按秒原语」（crate 内可见即可）。
    pub(crate) detector: DetectorTable,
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
    /// `pub(crate)`：协议层（T-501a 起的 `obstacle_api`）要读列表长度与按 id 取三属性。
    pub(crate) obstacles: ObstacleTable,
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
    pub(crate) people: crate::people::PeopleTable,
    /// 障碍物形状的**独立**随机种子（私有：种子不出现在协议面）。
    ///
    /// 协议层经 [`Self::place_rock`] 放入一块落石 —— 内核把种子借给
    /// `ObstacleTable::push_rock`，协议层既拿不到也改不了它。
    /// 抽样次数与顺序见 `crate::obstacle::rock_polygon`（先 1 次定顶点数、再每顶点 1 次定半径）。
    obstacle_rng: u64,
    /// 当前整秒
    pub time: f64,

    /// 步内偏移 timeStep，累积到 >= 1.0 时归零并推进整秒
    pub(crate) time_step: f64,
    pub dt: f64,
    pub vehicles: HashMap<String, Vehicle>,
    /// 本步 `update_vehicles` 开头收集的按字典序排列的车辆 id（`LaneIndex::ids` 移入这里）。
    ///
    /// 供同一步的 `emit_bsms` 复用，免掉每步再克隆排序一遍 `HashMap` keys（TD-183）。
    /// `emit_bsms` 只在 `step()` 内、紧接 `update_vehicles` 调用；其中已驶出的 id 仍在表里，
    /// 消费方按 `self.vehicles.get(id)` 跳过即可（与旧实现只遍历在网车逐项等价）。
    step_ids: Vec<String>,
    next_id: u64,
    /// **RSU / VSL / BSM 三个互锁子系统的全部状态**（TD-162 / T-110B）。
    ///
    /// 12 个字段（RSU 目标限速 / 是否广播 / 末次广播值 / 末次广播时刻、BSM 缓冲区 / 末序号 /
    /// 首可读序号、VSL 区间边界 / 上游表、车型共享限速表 / 车型基础限速表 / VSL 锁存表）
    /// 收进 [`VslControl`]（定义在 `src/sim/vsl.rs`），14 个方法（13 个原搬移方法 + 2 条 BSM 读面
    /// − T-112A 删 1 个死方法）也在那个文件的 `impl Simulator` 块里。
    ///
    /// `pub(crate)` 而非 `pub`：协议层只经 [`Self::rsu_status`] / [`Self::bsms_after`] /
    /// [`Self::has_vsl_zone`] / [`Self::type_max_speed`] 等方法读写，**不伸手改字段**
    /// （`VslControl` 的字段是 `pub(super)`，协议层读不到）。子结构本身不新开 `pub` 面。
    pub(crate) vsl: VslControl,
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
    pub(crate) cfg: SimConfig,
    // ---- M1 车辆实体族的三张新表（全部默认空 ⇒ 默认轨迹零影响，共识 §4.1）----
    /// 本步**出发**的车辆 id 增量（`getDepartedVehicleIdList`）。
    ///
    /// 对齐原版 `VehicleContainer.departedVehicleId`：`step()` 开头清空 ⇒ 只有本步内容；
    /// 追加点 = 正常投放（`try_spawn`）与外部 `addVehicle`/`addVehicleXY`（由命令层追加）。
    pub(crate) departed_tick: Vec<String>,
    /// 本步**驶出路网**的车辆 id 增量（`getArrivedVehicleIdList`）。
    ///
    /// 对齐原版 `UpdateVehicleLocation` 的 `nextConnection == null → arrived` 分支：
    /// 只有「走到终点边且无下一连接」才追加；`remove_vehicle` 移除的车**不**进本表。
    pub(crate) arrived_tick: Vec<String>,
    /// 「曾出现过」全部车辆的逐边统计（`getAllVehiclesStatistics` 的数据源）。
    ///
    /// 出生即建（`try_spawn`）、移除与驶出都**不删**（原版读 `allVehicleMap`）。
    pub(crate) veh_stats: BTreeMap<String, VehStats>,
    /// 车型 id → 车型中文名（`vehicleType` 属性）。静态路网数据，构造时建一次。
    pub(crate) type_class_name: HashMap<i32, String>,
    /// 路段族 4 个 `time*` 属性的数据源：边号 → 三张时间桶表。
    ///
    /// **只读协议副产物**：本表整条链路只被写统计、不被任何动力学判定读取 ⇒
    /// 默认路径（无人请求这些属性）的轨迹逐字节不变（G1 护栏）。
    ///
    /// 键是边号而非 `EdgeDto` 对象：本实现无 `edgeDtoHashMap`，边号即唯一身份
    /// （`net.roads` 的键）。只用**已存在**的边做键——投放/驶离/每步统计三处写入点
    /// 都已持有合法边号，非法边号会落到「访问器查不到 ⇒ 返回空」而不是 panic。
    pub(crate) edge_time_stats: BTreeMap<i32, EdgeTimeStats>,
    /// 车道动态覆盖层（`setLaneSpeedLimit` / `setLaneOpen` /
    /// `setLaneVehicleTypeRestriction` 三条命令的写入落点，T-302 交付的数据结构）。
    ///
    /// **旁挂而非就地改 `net`**：原版 `simulationRestart` → `Scene.clear()` →
    /// `Directory.clear()` 会丢掉全部写入，`reset()` 必须同样清空（[`Self::reset`]），
    /// 因此默认值不能存两份（`CONSENSUS.md` §3.7 / §4）。默认空表 ⇒ `LaneOverlay`
    /// 的三个读访问器走 `is_empty()` 快路径，一次 map 查找都不做 ⇒ 不进动力学、
    /// 不改轨迹（G1 护栏）。运行时接线（`lane_open` / `lane_admissible` 消费本表）
    /// 是 T-306 的活，本票只负责「持有 + 复位」。
    pub(crate) lanes: crate::lane_state::LaneOverlay,
}

/// 一个合流点（多条进口车道汇入同一目标车道）
#[derive(Debug, Clone)]
struct MergePoint {
    to_edge: i32,
    to_lane: i32,
    /// 参与该合流点的进口 (edge, lane)
    approaches: Vec<(i32, i32)>,
}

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
    /// 批次 84 的 A/B 判读见 `DEV_LOG.md`〈批次 84〉；实现见 [`demand::demand_lambda`]。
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
        crate::prof::init_from_env();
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
            step_ids: Vec::new(),
            next_id: 0,
            // RSU / VSL / BSM 状态整块交给子结构（TD-162 / T-110B）：12 个默认值由
            // `VslControl::default()` 唯一持有（TD-167）—— 取值与搬移时的构造字面量逐项相同
            //（含 `bsm_first_seq: 1` 而非 0 —— 空缓存时首可读序号是 1）。
            vsl: VslControl::default(),
            demands: Vec::new(),
            rng: cfg.seed,
            merges,
            conn_index,
            stats: SimStats::default(),
            spawn: SpawnStats::default(),
            // 配置**整对象持有**，不再逐字段拷贝（TD-55）：`Simulator` 读配置只有一个路径。
            cfg: cfg.clone(),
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

    /// 把本步的增量计数并入累计计数（逐字段累加）。
    ///
    /// 等价于宏清单里每个字段各写一行 `self.stats.f += delta.f`；由
    /// `AddAssign<&SimStats>` 唯一承载，避免「清单加字段、汇总处漏改」造成恒 0 计数（TD-09）。
    fn merge_stats(&mut self, delta: &SimStats) {
        self.stats += delta;
    }

    /// 回到初始状态（`simulationRestart`）。
    ///
    /// **单源重建（T-112D / TD-165）**：`reset()` 不再手工逐项复位字段，而是用同一份
    /// `net` / `dt` / `cfg` 重建一个全新的 `Simulator`（[`Self::new_with_config`]）整体替换自己 ——
    /// 「回合初态」只有一个定义处：**新增回合态字段只改 `new_with_config`，这里自动覆盖**
    /// （TD-167 把 `VslControl` 收成 `Default` + `reset()`，本票把整机收成同一纪律）。
    /// 旧实现手工清约 20 项（历史上 M1 漏 5 字段、M3 漏 4 项），漏登记即跨回合污染。
    ///
    /// 等价性：本函数不改 `net` ⇒ `type_class_name` / `merges` / `conn_index` 由静态 `net` 推导、
    /// 重建同值；`rng = cfg.seed`、`obstacle_rng = OBSTACLE_RNG_SEED`、`vsl = VslControl::default()`、
    /// 信号表 / 采集点表由 `new_with_config` 整表重建、时间序列表 / 车道覆盖层 / 障碍物表 /
    /// 行人表（含 3 个 pending 队列）取 `Default` = 空 ⇒ 终态逐项等于旧手写复位
    /// （8 条 reset 回归测试 + G1 逐字节背书）。
    ///
    /// **M1 补全（共识 §4.8）**：此前漏清 `type_max_speed` / `type_base_max_speed` /
    /// `vsl_latched` / `stats`，于是第 1 回合的 RSU 限速会污染
    /// 第 2 回合起的自由流上限（**既有 bug 的修复**，不是 M1 引入）。现在由重建自动覆盖：
    /// `build_vsl_zone()` 重建车型上限表，M1 的三张新表默认为空。
    /// `traj_diag` 不调用 `reset()`，故默认轨迹 hash 不受影响。
    ///
    /// **M3 补全（T-303，`CONSENSUS.md` §3.7）**：清空路段时间序列表
    /// （[`Self::edge_time_stats`]）与车道覆盖层（[`Self::lanes`]）。源码依据
    /// `SimulationScene.simulationRestart → clear() → Director.clear()` 清掉
    /// `edgeDtoHashMap`/`edgeDtoToLaneDto`，`initSprite()` 从 XML 模型重建 entity `Lane`
    /// ⇒ 三条写入命令（改限速/开闭/限行）的效果**全部丢失**、时间序列也随 `EdgeDto`
    /// 重建而归零。漏清覆盖层会让「重启后限速还在」，那是与原版不符的可观测行为。
    pub fn reset(&mut self) {
        let net = self.net.clone();
        let dt = self.dt;
        let cfg = self.cfg.clone();
        *self = Self::new_with_config(net, dt, &cfg);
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

    /// **停驶/数量统计的候选集（按路段）—— 唯一候选集定义（TD-178）**：该边上的路段相位车。
    ///
    /// 判据 = `v.edge == edge && v.on_road_phase()`（相位判据的唯一读出点是
    /// [`Vehicle::on_road_phase`]）。对应原版 `VehicleContainer.laneVehicleNum[edge]`：
    /// 车辆进连接器即被 `remove` ⇒ 只算路段相位车。`road_api` 的路段三项属性
    /// （`haltingNumber` / `vehicleNumber` / `vehicleAverageSpeed`）由此取车。
    ///
    /// **不得把 `lane` 过滤并进本函数**（也不得让路段统计改用 [`Self::cars_on_lane`]）：
    /// 越界 `lane` 可达（`move_vehicle_to` 不校验 `lane`），并进 lane 会让这类车被**静默漏计**
    /// —— 那是比重复一份判据更坏的回归（见 TD-178 的独立验证证据）。
    pub(crate) fn cars_on_edge(&self, edge: i32) -> impl Iterator<Item = &Vehicle> {
        self.vehicles
            .values()
            .filter(move |v| v.edge == edge && v.on_road_phase())
    }

    /// **停驶/数量统计的候选集（按边 + 车道）—— 唯一候选集定义（TD-178）**：
    /// 等于 [`Self::cars_on_edge`] 再加 `lane` 过滤（`cars_on_lane ⊂ cars_on_edge`）。
    ///
    /// 判据 = `v.edge == edge && v.lane == lane && v.on_road_phase()`，与收敛前
    /// `lane_api::lane_vehicle_stats` / `queue_stat::record_queue` 各自 inline 的
    /// `v.edge != edge || v.lane != lane || !v.on_road_phase()` **逐条件等价**（短路次序
    /// 不同，但 `on_road_phase` 纯读、无副作用 ⇒ 无可观测差异）。
    ///
    /// **车道级闸门不进本函数**：`queue_stat` 的 `road.lane(lane).node_id != 0` 是
    /// 「该车道参不参与统计」，与「车参不参与统计」正交。
    pub(crate) fn cars_on_lane(&self, edge: i32, lane: i32) -> impl Iterator<Item = &Vehicle> {
        self.cars_on_edge(edge).filter(move |v| v.lane == lane)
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
        for sample in self.vehicle_samples_from_step_ids() {
            let v = sample.vehicle;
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
            {
                let _g = crate::prof::guard(crate::prof::ACTIVATE);
                self.activate_vehicles();
            }
            // 先 activate 再 phaseChange（原版 `SimulationScene.simulationStep:110-145`
            // 的顺序）。两语句分开写：`phase_change` 借 `self.signals`，
            // `activate_vehicles` 借整个 `self`，嵌套会撞借用检查。
            self.signals.phase_change();
        }
        {
            let _g = crate::prof::guard(crate::prof::UPDATE_VEHICLES);
            self.update_vehicles();
        }
        {
            let _g = crate::prof::guard(crate::prof::EMIT_BSMS);
            self.emit_bsms();
        }
        // 最后一步写每步的速度/加速度时间序列（原版 `SimulationScene.simulationStep:157`
        // 在 `director.vehicleCalculate()` 之后调 `vehicleCountStatistics()`，顺序同此）。
        // 放在 `update_vehicles` 之后：统计的是**本步位移后**的在网车状态。
        {
            let _g = crate::prof::guard(crate::prof::STAT_EDGE_SERIES);
            self.stat_edge_time_series();
        }
        // 最后消化行人 pending 队列（原版 `SetSimulation:186-192` 里 `Simulation.step()` 在
        // 车辆步**之后**执行，`Simulation.step:166-168` 才清理三个 pending 队列）。
        // 默认路径队列恒空 ⇒ 零次迭代、不碰任何字段 ⇒ G1 逐字节不变（`CONSENSUS.md` §4 第 3 条）。
        {
            let _g = crate::prof::guard(crate::prof::STEP_OTHER);
            self.people.process_pending();
        }
    }

    // ---------------------------------------------------------------- 需求层

    /// 当前仍因入口受阻而顺延的车辆总数（诊断用）。
    pub fn deferred_total(&self) -> u32 {
        self.demands.iter().map(|d| d.deferred).sum()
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
        let Some(list) = index.list(edge, lane) else { return -1.0 };
        let mut blocked = true;
        let mut cnt = 0usize;
        let mut nearest = f64::INFINITY;
        for (pos, rank) in list {
            if *pos < position || *pos > position + 50.0 {
                continue;
            }
            let speed = self.vehicles.get(index.id(*rank)).map(|v| v.speed).unwrap_or(0.0);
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
        // **这不是停驶（halting）判定**（TD-171）：它是 Krauss `maximumSafeStopSpeed` 的公式
        // 收尾，逐字照抄反编译源 `CarFollowingImpl.maximumSafeStopSpeed` 的
        // `if (x < 0.1) { return 0.0; }`（源码用 `double x` 比 `0.1` ⇒ f64 口径才是对的）。
        // 作用是截断 1e-9 级蠕行，且**在行为路径上**（返回值直接进速度链）⇒ 保留字面量，
        // 不得替换成停驶谓词（那会把「公式截断」伪装成「停驶判定」）。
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
            // dwell 深度诊断：准入压到停驶谓词口径（f32 收窄，TD-171）记一笔。只数不行为。
            // 默认路径本站恒不触发（`conn_entry_clear` 默认 0）⇒ 本字段预期恒 0。
            if crate::halt::is_halted(capped) {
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
        {
            let _g = crate::prof::guard(crate::prof::UV_VSL_SWITCH);
            self.update_vsl_switch();
        }
        let recycle = std::mem::take(&mut self.step_ids);
        let index = {
            let _g = crate::prof::guard(crate::prof::UV_BUILD_INDEX);
            self.build_lane_index_with_ids(recycle)
        };
        // `build_lane_index` 已按字典序产出 `ids`（并作为每条车道占位的 rank 空间），
        // 直接借用即可 —— 不再每步另做一次 keys 克隆 + 排序（批次 117 / TD-183）。
        let ids = &index.ids;

        // 1) 换道决策（LC2013）——可能开启新的换道
        let lc_stats = {
            let _g = crate::prof::guard(crate::prof::UV_LC_DECISIONS);
            self.lane_change_decisions(ids, &index)
        };

        // 2) 合流控速表（zipper merge）：(车辆的额外虚拟前车, gap)
        let zip = {
            let _g = crate::prof::guard(crate::prof::UV_ZIPPER);
            if self.cfg.enable_zip { self.zipper_constraints() } else { HashMap::new() }
        };

        // 2b) 换道执行期目标车道后车让行（`calculateFollowerSpeedWhenChangingLane`）：
        //     原版在 `mainLaneChange` 里先写好后车的 `speedAdjustment`，同一物理步的
        //     `calculateSpeed` 末尾才取 min。这里同样先建表、再在速度循环里取 min。
        let lc_yield = {
            let _g = crate::prof::guard(crate::prof::UV_LC_YIELD);
            if self.cfg.enable_lc_yield { self.lane_change_yield_caps(&index) } else { HashMap::new() }
        };

        // 3) 计算下一步速度
        // `Vec<Option<f64>>` 按 `ids` 下标存取（速度循环与位移循环遍历同一 `ids`）：
        // 免掉每车步一次 `String` 克隆 + 哈希插入/查找（批次 115）。
        let mut next_speed: Vec<Option<f64>> = vec![None; ids.len()];
        let mut stats_delta = lc_stats;
        {
        let _g = crate::prof::guard(crate::prof::UV_SPEED_LOOP);
        for (idx, id) in ids.iter().enumerate() {
            // 直接借用 `&Vehicle` 快照，不再每车每步 `clone()` 整辆（`id`/`route` 堆分配）：
            // 本循环中所有速度链辅助方法都是 `&self`，只需把对 `vehicles` 的写回延迟到
            // 本车计算结束（`spawn_hold` 递减与 `ped_stopped_frame_count` 统一在尾部写）。
            // 批次 119（TD-183）。
            let Some(v) = self.vehicles.get(id) else { continue };
            let params = v.params;
            let road = {
                let _g = crate::prof::guard(crate::prof::SL_ROAD_CLONE);
                match self.net.roads.get(&v.edge) {
                    Some(r) => r,
                    None => continue,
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
                continue;
            }
            // 受控一步（`setSingleVehicleSpeed` / `setSingleVehicleAcceleration`）：
            // 原版 `controlled` 车的速度直接取注入值并跳过跟驰、自由流、换道礼让、合流、
            // 跨连接器前视全部分支；本步末清标记（原版 `if(!isMoved) setControlled(false)`）。
            if let Some(inject) = v.inject_next_speed {
                next_speed[idx] = Some(inject.max(0.0));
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
                let (next_ped, stop_hold) =
                    Vehicle::next_pedestrian_stop_hold(v.speed, v.ped_stopped_frame_count);
                if self.cfg.spawn_hold_freeze {
                    next_speed[idx] = Some(if stop_hold { 0.0 } else { v.speed.max(0.0) });
                    if let Some(veh) = self.vehicles.get_mut(id) {
                        veh.spawn_hold.decrement();
                        veh.ped_stopped_frame_count = next_ped;
                    }
                    continue;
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
                    self.leader_of(&index, v)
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
                v: &v,
                road,
                params: &params,
                cap,
                own_leader,
                zip: zip.get(id).copied(),
                lc_yield: lc_yield.get(id).copied(),
                index: &index,
            };
            // ⓪ 基准（唯一会抬高速度的一站）
            let mut speed = {
                let _g = crate::prof::guard(crate::prof::SL_SPEED_BASE);
                self.speed_base(&ctx, &mut stats_delta)
            };
            let base_speed = speed;
            // ①→④、⑥→⑧：全部只能进一步降速；次序即语义（见函数头的 ⓪–⑧ 契约）
            {
                let _g = crate::prof::guard(crate::prof::SL_CHAIN);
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
                if let Some(cap) = self.mandatory_slow_constraint(id, &v, road, &params, &index) {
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
        self.merge_stats(&stats_delta);
        }

        // 4) 应用位移（路段相位 / 连接器相位分开推进）
        //
        // 两种相位的语义（对应原版 `isTransfer`）：
        // * **路段相位**（`conn == None`）：`pos` 是沿路段里程；走到 `pos + d > road_len`
        //   就进入连接器相位，溢出量 `d - (road_len - pos)` 成为连接器进度。
        // * **连接器相位**（`conn == Some`）：`pos = -(len - progress)`，进度只在本连接器内
        //   推进；进度走满 `len` 才落到下游车道（溢出量成为下游车道里程）。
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
        {
        let _g = crate::prof::guard(crate::prof::UV_VEH_STATS);
        for id in ids {
            let Some(v) = self.vehicles.get(id) else { continue };
            let e = if let Some(stat) = self.veh_stats.get_mut(id) {
                stat.edges.entry(v.edge).or_default()
            } else {
                self.veh_stats
                    .entry(id.clone())
                    .or_default()
                    .edges
                    .entry(v.edge)
                    .or_default()
            };
            e.speed_sum += v.speed;
            e.speed_n += 1;
            e.accel_sum += v.accel;
            e.accel_n += 1;
        }
        }

        // 5) 完成横向换道
        {
            let _g = crate::prof::guard(crate::prof::UV_ADVANCE_LC);
            self.advance_lane_changes();
        }
        // `LaneIndex::ids` 移交给同一步的 `emit_bsms` 复用（批次 117 / TD-183）。
        self.step_ids = index.ids;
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

    /// 构建车道索引（含「换道中」车辆在目标车道的幽灵占位）。
    ///
    /// 同时产出按字典序排序的 `index.ids`（批次 117 起取代独立的 `ids_collect_sort`：
    /// 直接作为 `update_vehicles` 的确定性遍历序；批次 124 起从上一拍 `step_ids`
    /// 回收仍存活车辆的 `String` 分配，只有新投放车辆克隆 id）。
    #[cfg(test)]
    fn build_lane_index(&self) -> LaneIndex {
        self.build_lane_index_with_ids(Vec::new())
    }

    /// 同 `build_lane_index`（测试包装），但从上一拍 `step_ids`（已按字典序）回收
    /// 仍存活车辆的 `String` 分配：命中则 `mem::take` 复用，只有新投放车辆克隆 id。
    /// 排序/比较口径与原来 `ids.push((*id).clone())` 逐字一致（TD-185 / 批次 124）。
    fn build_lane_index_with_ids(&self, mut recycle: Vec<String>) -> LaneIndex {
        let mut entries: Vec<(&String, &Vehicle)> = self.vehicles.iter().collect();
        {
            let _g = crate::prof::guard(crate::prof::UV_IDS);
            entries.sort_by(|a, b| a.0.cmp(b.0));
        }
        let mut ids = Vec::with_capacity(entries.len());
        let mut lens = Vec::with_capacity(entries.len());
        let mut conns = Vec::with_capacity(entries.len());
        let mut lists: HashMap<(i32, i32), Vec<(f64, u32)>> = HashMap::new();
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
        }
        for list in lists.values_mut() {
            list.sort_by(|a, b| {
                a.0.partial_cmp(&b.0)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.1.cmp(&b.1))
            });
        }
        LaneIndex { lists, ids, lens, conns }
    }

    /// 同车道前车：(gap, 前车速度, 前车 maxDecel)
    fn leader_of<V: LcVehicle + ?Sized>(&self, index: &LaneIndex, v: &V) -> Option<(f64, f64, f64)> {
        self.leader_in_lane(index, v.edge(), v.lane(), v.pos(), v.id())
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
    fn leader_vehicle_in_lane(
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
    fn lookahead_leader(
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


    // BSM 读面（`last_bsm_sequence` / `first_available_bsm_sequence`）已移入
    // `src/sim/vsl.rs` 的 `impl Simulator`，与写面（`emit_bsms` / `trim_bsms`）相邻（TD-177）。

    pub fn vehicle_count(&self) -> usize {
        self.vehicles.len()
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
    include!("sim/tests.rs");
}