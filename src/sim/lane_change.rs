//! LC2013 换道子系统（仿真核 `sim` 的后代模块）：换道决策纯函数、四步决策链、
//! 安全/概率闸门、索引查询与横向换道推进。
//!
//! **搬移来源（TD-186 / T-186A）**：内容整块搬自 `src/sim.rs`，是纯搬移 ——
//! 没有改任何算术表达式、项序、调用次序、阈值或计数器归属。判据是 `traj_diag`
//! 默认路径的 G1 逐字节相同。
//!
//! **可见性**：父模块 `sim` 与 `sim::tests` 需要访问的项为 `pub(super)`；
//! 不新增任何对外 `pub` API。`LaneIndex` 及通用前车/后车/路线查询仍留在父模块，
//! 本模块作为 `sim` 后代可直接访问其私有字段与函数。

use std::collections::HashMap;

use crate::network::{pos_within_road, LaneInfo, Road};

use super::{
    follow, lcg, LaneChange, LaneIndex, Other, SimStats, Simulator, Vehicle, VehicleParams,
};

// ---- LC2013 常量（docs/03 §4、§8 SimPropertyConst）---------------------------
//
// 批次 128 / T-128C（TD-198）从 `src/sim.rs` 整块移入：生产读点 9/9 全在本模块
// （`src/sim/tests.rs` 经 `pub(super)` 可见性读其中几个）。字面量、类型、注释逐字未动；
// 只把私有 `const` 放宽成 `pub(super)`（`sim` 与其后代可见，不新增对外 `pub` 项）。
pub(super) const LC_CHANGE_LEFT_THRESHOLD: f64 = 0.5;
pub(super) const LC_CHANGE_RIGHT_THRESHOLD: f64 = 0.75;
pub(super) const LC_SAFE_DISTANCE: f64 = 10.0;
pub(super) const LC_TRAVEL_START_CHANGE: f64 = 15.0;
pub(super) const LC_SOLID_LOOKAHEAD: f64 = 40.0;
/// 5 次多项式横向轨迹系数 [t^5, t^4, t^3]（SimPropertyConst.LATERAL_TRAJECTORY_COEFFICIENT）
pub(super) const LC_LATERAL_COEFF: [f64; 3] = [0.1827, -1.1745, 2.0175];
/// 驾驶员礼貌度（`polite`，`VehicleDto` 里 `DriverType` 的 `politeness`）。
///
/// **源码常量，不是标定项**：原版 `new DriverType(1, "普通驾驶员", "平稳型", 0.5f, 0.8f)`
/// 全库**只有 `VehicleDto` 字段初始化一处**（`ChangeVehicleState` 只 set 目标车道，不换驾驶员），
/// 路网 XML 也没有按车型分化驾驶风格的入口。所以整个仿真里每辆车都是这一组参数。
pub(super) const LC_POLITENESS: f64 = 0.5;
/// 驾驶风格权重（`factorDrivingStyle`，同上一处 `DriverType`）。
pub(super) const LC_FACTOR_DRIVING_STYLE: f64 = 0.8;
/// `calculateLaneChangeProbability` 的返回值下界（源码 `Math.max(0.5, p)`）。
/// **注意这是「换道概率」的下界，与 `LC_CHANGE_LEFT_THRESHOLD`（意愿阈值）不是同一个量**，
/// 只是数值都是 0.5。
pub(super) const LC_PROB_FLOOR: f64 = 0.5;

// ---- LC2013 增益分支目标分类（纯函数，不含仿真状态）-------------------------

/// 增益（非强制）换道目标分类器的输入——决策点的即时量，**不含任何仿真状态**。
///
/// 方向可用性来自实线区间判定、安全性来自目标车道前/后车间距、增益来自意愿累积器；
/// 分类器只读这些量，因此可以脱离仿真单元测试（见 `mod tests`）。
#[derive(Debug, Clone, Copy)]
pub(super) struct GainInputs {
    /// 左邻车道存在且当前路段没有实线禁换
    pub(super) left_ok: bool,
    /// 右邻车道存在且当前路段没有实线禁换
    pub(super) right_ok: bool,
    /// 左邻车道通过换道安全间距判定（`left_ok` 为假时不评估，保持短路求值）
    pub(super) left_safe: bool,
    /// 右邻车道通过换道安全间距判定（`right_ok` 为假时不评估）
    pub(super) right_safe: bool,
    /// 左向意愿累积器原文（`left_speed_gain + left_space_gain`）
    pub(super) left_benefit: f64,
    /// 右向意愿累积器原文（`right_speed_gain + right_space_gain`）
    pub(super) right_benefit: f64,
}

/// 增益分支「无目标」的两种原因，与 `SimStats::lc_nt_both_blocked` /
/// `SimStats::lc_nt_dir_not_allowed` 一一对应。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum GainNoTargetReason {
    /// 两侧方向都不可用（两侧实线禁换 / 车道编号越界）
    BothBlocked,
    /// 至少一侧方向可用，但意愿所在的那一侧不可用
    DirNotAllowed,
}

/// 增益分支的目标选择结果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum GainChoice {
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
pub(super) fn classify_gain_target(inp: GainInputs) -> GainChoice {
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
pub(super) struct LaneCandidate {
    /// 候选车道号
    pub(super) lane: i32,
    /// 该车道能否直达下一路段（`LC2013ModelImpl.isRightLane` 的退化形态）
    pub(super) reaches_next: bool,
    /// 该车道当前车辆数（`LaneInfo` 口径，含换道执行期的双占位）。
    ///
    /// `None` = **占用数未知/未计算**，不是 0 辆。只有 `LaneTieBreak::FewerVehicles`
    /// 读它，`FirstSeen` 分支的候选集一律 `None`（TD-12 用类型消除「假值 0 占位」）。
    pub(super) vehicle_count: Option<usize>,
}

/// 候选优先级相同时的次级比较键。
///
/// 两处调用点的语义**不同，不得统一**：
/// - 强制换道要真正换出去 → 同分取车辆数少的车道（`FewerVehicles`）；
/// - 强制换道礼让减速只回答「想去哪」→ 同分保留先出现的候选（`FirstSeen`，即左优先）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum LaneTieBreak {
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
pub(super) fn pick_lane_candidate(candidates: &[LaneCandidate], tie_break: LaneTieBreak) -> Option<i32> {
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
pub(super) fn first_seen_candidates(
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
pub(super) struct LaneChangeAllowance {
    /// 只看实线时的左向可用（位置边界未参与）
    pub(super) solid_left_ok: bool,
    /// 只看实线时的右向可用（位置边界未参与）
    pub(super) solid_right_ok: bool,
    /// 接上位置上界（若 `road_length.is_some()`）后的最终左向可用
    pub(super) left_ok: bool,
    /// 接上位置上界（若 `road_length.is_some()`）后的最终右向可用
    pub(super) right_ok: bool,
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
    pub(super) blocked_by_road_bound: bool,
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
pub(super) fn lane_change_allowance(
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
pub(super) fn accel_escape_side(left_accel_occupied: bool, right_accel_occupied: bool) -> Option<i32> {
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
pub(super) enum ForcedLc {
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
pub(super) fn classify_forced_lc(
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

/// 换道决策读取的车辆字段集合（**轻量值快照**，不克隆 `Vehicle` 本体）。
///
/// TD-185 / 批次 124：旧实现对每辆车 `self.vehicles.get(id).cloned()`，深克隆
/// `id` String / `route` Vec / `route_map` BTreeMap，只为了绕开 `LcStepCtx.v: &Vehicle`
/// 与四步方法 `&mut self`（写回 `willing`/`mandatory`/增益/`change`）的借用冲突。
/// 这里改为只复制决策实际读取的标量字段，写回仍按 `id` 走 `self.vehicles.get_mut(id)`。
#[derive(Clone, Copy)]
pub(super) struct LcVehicleView<'a> {
    id: &'a str,
    edge: i32,
    lane: i32,
    pos: f64,
    speed: f64,
    params: VehicleParams,
    final_target_lane: Option<i32>,
}

/// 换道辅助函数所需的车辆只读视图：同时覆盖 `Vehicle` 本体与 [`LcVehicleView`]。
///
/// 让 `leader_of` / `is_safe_to_change` / `anticipate_speed` 等既有方法在热路径
/// （决策循环用值快照）与非热路径（速度循环/测试用 `&Vehicle`）间共享同一实现。
pub(super) trait LcVehicle {
    fn id(&self) -> &str;
    fn edge(&self) -> i32;
    fn lane(&self) -> i32;
    fn pos(&self) -> f64;
    fn speed(&self) -> f64;
    fn params(&self) -> VehicleParams;
}

impl LcVehicle for Vehicle {
    fn id(&self) -> &str {
        &self.id
    }
    fn edge(&self) -> i32 {
        self.edge
    }
    fn lane(&self) -> i32 {
        self.lane
    }
    fn pos(&self) -> f64 {
        self.pos
    }
    fn speed(&self) -> f64 {
        self.speed
    }
    fn params(&self) -> VehicleParams {
        self.params
    }
}

impl LcVehicle for LcVehicleView<'_> {
    fn id(&self) -> &str {
        self.id
    }
    fn edge(&self) -> i32 {
        self.edge
    }
    fn lane(&self) -> i32 {
        self.lane
    }
    fn pos(&self) -> f64 {
        self.pos
    }
    fn speed(&self) -> f64 {
        self.speed
    }
    fn params(&self) -> VehicleParams {
        self.params
    }
}

/// 一步换道决策的共用只读输入：车辆快照 / 所在路段 / 当前车道 / 车道索引。
///
/// 四个步骤方法（`lc_forced_intent` / `lc_pick_target` / `lc_safety_gate` /
/// `lc_probability_gate`）共享这批输入。打包传递只是签名层面的整理：**不引入任何中间状态**，
/// 各步骤仍按原顺序读取同一批快照。
#[derive(Clone, Copy)]
pub(super) struct LcStepCtx<'a> {
    /// 车辆 id（`self.vehicles` 的键）
    id: &'a str,
    /// 本步决策的车辆值快照（只含决策读取的标量字段）
    v: LcVehicleView<'a>,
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
pub(super) struct LcIntent {
    /// 本步是否走强制分支
    pub(super) mandatory: bool,
    /// 目标车道钩子的本步结论
    pub(super) forced: Option<ForcedLc>,
    /// 逃逸规则选定的方向（`+1` 右邻 / `-1` 左邻 / `None` 不触发）
    pub(super) escape_side: Option<i32>,
    /// 左方向可用性（S3 判定结果）
    pub(super) left_ok: bool,
    /// 右方向可用性（S3 判定结果）
    pub(super) right_ok: bool,
    /// 左侧增益累积器收益
    pub(super) left_benefit: f64,
    /// 右侧增益累积器收益
    pub(super) right_benefit: f64,
    /// 本步是否有换道意愿（非强制分支里由增益/逃逸点亮）
    pub(super) willing: bool,
}

/// **目标车道选择的只读快照**（TD-54 seam 的入参）。
///
/// 全部是**值**：不含 `Simulator`、不含 `LaneIndex`、不含 `SimStats`。调用点负责把仿真状态
/// 翻译成这些值（含两处需要在索引里查的布尔量：`gain_ok_*` 的限行闸门、`safe_*` 的安全性），
/// 决策本身由纯函数 [`lc_pick_decide`] 完成，记账由 [`Simulator::account_lc_no_target`] 完成。
#[derive(Debug, Clone, Copy)]
pub(super) struct LcPickInput {
    /// 本车当前车道号
    pub(super) lane: i32,
    /// 强制分支用的方向可用性（源码 `getTargetLane:338-345` 只判方向、**不查限行**）
    pub(super) left_ok: bool,
    pub(super) right_ok: bool,
    /// 增益分支用的方向可用性（已并入限行闸门，T-311/TD-49）
    pub(super) gain_ok_left: bool,
    pub(super) gain_ok_right: bool,
    /// 增益分支用的安全性（左侧/右侧是否安全可换）
    pub(super) safe_left: bool,
    pub(super) safe_right: bool,
    pub(super) left_benefit: f64,
    pub(super) right_benefit: f64,
    /// 是否强制换道意图
    pub(super) mandatory: bool,
    /// 钩子指定的强制目标（`Target` / `Blocked` / `None` = 走通用强制选道）
    pub(super) forced: Option<ForcedLc>,
    /// 逃逸方向（`Some(±1)` 时走逃逸规则；`None` 时走增益比较）
    pub(super) escape_side: Option<i32>,
    /// 强制分支的候选信息：左右邻车道是否能直达下一路段、以及车道上的车辆数
    pub(super) reaches_left: bool,
    pub(super) reaches_right: bool,
    pub(super) count_left: usize,
    pub(super) count_right: usize,
}

/// **目标车道选择的结论**（TD-54 seam 的返回值）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum LcPickDecision {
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
pub(super) fn lc_pick_decide(inp: &LcPickInput) -> LcPickDecision {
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
pub(super) struct LcTarget {
    /// 选定的目标车道号
    pub(super) target: i32,
    /// 该目标是否由加速车道逃逸规则选定（决定 `lc_esc_*` 的归因）
    pub(super) from_escape: bool,
}

///
/// **目标选择失败的四种原因**（TD-54 seam：把「决策」与「记账」分开的第一阶段）。
///
/// 原本「为什么没选出目标车道」是 `lc_pick_target` 三个分支里与 `stats_delta`
/// 四个子计数器**交错**的隐式状态；这里先把它变成一个**值**，记账收进唯一的
/// [`Simulator::account_lc_no_target`]。于是「决策能否脱离 `step()` 单测」这件事
/// 至少对**记账面**成立（有单测，不需要 `Simulator`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum LcNoTarget {
    /// 强制分支：两侧方向都不可用（选目标层已无安全过滤，T-001c）
    MandatoryDirBlocked,
    /// 增益分支：两侧都被封（无可用邻车道）
    GainBothBlocked,
    /// 增益分支：方向不可用（限行/实线）
    GainDirNotAllowed,
    /// 逃逸分支：逃往的那一侧方向不可用（本路网不可达）
    EscapeDirNotAllowed,
}

impl Simulator {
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
    pub(super) fn lane_change_decisions(&mut self, ids: &[String], index: &LaneIndex) -> SimStats {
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
        // 每条路段每步只深克隆一次（局部表），而不是每辆车克隆一次——`road`/`cur_lane`
        // 的引用来自本地表，不占用 `&mut self`，故四个 `lc_*` 可继续取 `&mut self`（批次 115）。
        // 车辆侧不再 `clone()` 整辆 `Vehicle`：只拷贝决策读取的标量字段到 `LcVehicleView`
        //（TD-185 / 批次 124）。注意 `view.id` 借用的是 `ids` 里的 id，与 `self.vehicles` 无关。
        let roads: HashMap<i32, Road> = self.net.roads.iter().map(|(&k, v)| (k, v.clone())).collect();
        for id in ids {
            let Some(veh) = self.vehicles.get(id) else { continue };
            if veh.change.is_some() {
                continue; // 已在换道执行中
            }
            // 受控车与冻结车不参与换道决策（原版 `mainLaneChange` 的 `if (isControlled) continue`；
            // 冻结车是被外部接管的静止障碍，换道无意义）。默认两者都不存在 ⇒ 零影响。
            if veh.inject_next_speed.is_some() || veh.frozen {
                continue;
            }
            let Some(road) = roads.get(&veh.edge) else { continue };
            let lane_num = road.lane_num as i32;
            if lane_num < 2 {
                continue;
            }
            let Some(cur_lane) = road.lane(veh.lane) else { continue };
            let next_edge = veh.route.first().copied();
            let view = LcVehicleView {
                id: id.as_str(),
                edge: veh.edge,
                lane: veh.lane,
                pos: veh.pos,
                speed: veh.speed,
                params: veh.params,
                final_target_lane: veh.final_target_lane,
            };
            let ctx = LcStepCtx {
                id,
                v: view,
                road,
                cur_lane,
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
    pub(super) fn lc_forced_intent(&mut self, ctx: &LcStepCtx<'_>, dt: f64, stats_delta: &mut SimStats) -> Option<LcIntent> {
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
            let cur_speed_next = self.anticipate_speed(&v, v.lane, index);
            let road_len = road.length.max(1.0);
            let cur_density = self.count_lane(v.edge, v.lane, index) as f64 / road_len;
            if left_ok {
                let left_speed_next = self.anticipate_speed(&v, left_id, index);
                let speed_benefit = (left_speed_next - cur_speed_next) / v.params.max_speed.max(1e-9);
                let d = self.count_lane(v.edge, left_id, index) as f64 / road_len;
                ls = speed_benefit;
                lsp = (cur_density - d) / cur_density.max(0.2);
            }
            if right_ok {
                let right_speed_next = self.anticipate_speed(&v, right_id, index);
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
    pub(super) fn lc_pick_target(&mut self, ctx: &LcStepCtx<'_>, intent: &LcIntent, stats_delta: &mut SimStats) -> Option<LcTarget> {
        let LcStepCtx { v, index, next_edge, .. } = *ctx;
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
        let reaches = |cand: i32| next_edge.map(|ne| self.lane_reaches(v.edge, cand, ne)).unwrap_or(true);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left,
            gain_ok_right,
            safe_left: gain_ok_left && self.is_safe_to_change(&v, v.edge, v.lane - 1, index),
            safe_right: gain_ok_right && self.is_safe_to_change(&v, v.edge, v.lane + 1, index),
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
    pub(super) fn account_lc_no_target(stats: &mut SimStats, reason: LcNoTarget) {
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
    pub(super) fn lc_safety_gate(&self, ctx: &LcStepCtx<'_>, picked: &LcTarget, stats_delta: &mut SimStats) -> bool {
        let LcStepCtx { v, index, .. } = *ctx;
        let target = picked.target;
        let from_escape = picked.from_escape;

        // --- 安全性（源码两段式的第二段：执行闸门一票否决）---
        // `LC2013ModelImpl.changeLane:87` 拿到 `getTargetLane` 返回的车道后，才用
        // `isSafeToChangeLane` 决定是否真的换。**这是唯一的安全判定点**：
        // 强制分支也不再在 `pick_mandatory_target` 里预筛（T-001c），
        // 于是「强制换道但目标车道间隙不够」计为不安全，而不是无目标。
        if !self.is_safe_to_change(&v, v.edge, target, index) {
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
    pub(super) fn lc_probability_gate(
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
            self.lane_change_probability_source(&v, road, target, index)
        } else {
            let gap_leader = self.leader_of(index, &v).map(|(g, _, _)| g).unwrap_or(1000.0);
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
    pub(super) fn lane_change_probability_source<V: LcVehicle + ?Sized>(
        &self,
        v: &V,
        road: &Road,
        target: i32,
        index: &LaneIndex,
    ) -> f64 {
        // 相邻车道是「加速车道且有车」→ 直接返回礼貌度
        for cand in [v.lane() - 1, v.lane() + 1] {
            if cand < 1 || cand > road.lane_num as i32 {
                continue;
            }
            let Some(l) = road.lane(cand) else { continue };
            if l.acceleration && self.count_lane(v.edge(), cand, index) > 0 {
                return LC_POLITENESS;
            }
        }
        // 当前车道无前车 → 不换道
        if self.leader_of(index, v).is_none() {
            return 0.0;
        }
        let (follower_speed, safe_distance) =
            match self.follower_in_lane(index, v.edge(), target, v.pos(), v.id()) {
                Some((gap, sp, _dec)) => (sp, gap),
                None => (1.0, v.pos()),
            };
        let leader_gap = self
            .leader_in_lane(index, v.edge(), target, v.pos(), v.id())
            .map(|(g, _, _)| g)
            .unwrap_or(road.length - v.pos());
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
    pub(super) fn is_safe_to_change<V: LcVehicle + ?Sized>(
        &self,
        v: &V,
        edge: i32,
        target: i32,
        index: &LaneIndex,
    ) -> bool {
        // 自身与前车贴得太近不宜换道：gap2pred >= max(0.6*speed, minGap)
        if let Some((gap, _, _)) = self.leader_of(index, v) {
            if gap < (0.6 * v.speed()).max(v.params().min_gap) {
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
    pub(super) fn is_safe_for_target<V: LcVehicle + ?Sized>(
        &self,
        v: &V,
        edge: i32,
        target: i32,
        index: &LaneIndex,
    ) -> bool {
        let leader = self.leader_in_lane(index, edge, target, v.pos(), v.id());
        let follower = self.follower_in_lane(index, edge, target, v.pos(), v.id());
        let accel2speed = |decel: f64| decel * self.dt;
        let safe = |gap: f64, braker_speed: f64, ahead_speed: f64, braker_decel: f64| {
            gap >= (braker_speed - accel2speed(braker_decel) - ahead_speed).max(LC_SAFE_DISTANCE)
        };
        match (leader, follower) {
            (None, None) => true,
            // leader-only：自车要刹住对前车的接近 → 用自车 maxDecel（源码 :671）
            (Some((g, sp, _)), None) => safe(g, v.speed(), sp, v.params().max_decel),
            // follower-only：后车要刹住对自车的接近 → 用后车 maxDecel（源码 :666）
            (None, Some((g, sp, dec))) => safe(g, sp, v.speed(), dec),
            // both：leader 支用自车 maxDecel（:677），follower 支用后车 maxDecel（:680）
            (Some((gl, spl, _)), Some((gf, spf, decf))) => {
                safe(gl, v.speed(), spl, v.params().max_decel)
                    && safe(gf, spf, v.speed(), decf)
            }
        }
    }

    /// 当前是否存在可用的换道目标（决定是否启动 `adjustSpeed` 减速等间隙）
    pub(super) fn has_safe_change_target<V: LcVehicle + ?Sized>(&self, v: &V, index: &LaneIndex) -> bool {
        let Some(road) = self.net.roads.get(&v.edge()) else { return true };
        let Some(cur) = road.lane(v.lane()) else { return true };
        let lane_num = road.lane_num as i32;
        // 方向可用性只由 S3 一处判定；位置边界只在 `LS_LC_LINE_BOUND=1` 时传入路段长度
        // （此处不计数：命中量只在 `lane_change_decisions` 记，避免三处重复计数）
        let allow = lane_change_allowance(v.lane(), lane_num, cur, v.pos(), self.cfg.lc_line_bound.then_some(road.length));
        // TD-150：当前车道关闭 ⇒ 没有可用的换道目标（与主决策链同一道源码闸门）。
        let cur_open = self.lane_open(v.edge(), v.lane());
        let left_safe = cur_open && allow.left_ok && self.is_safe_for_target(v, v.edge(), v.lane() - 1, index);
        let right_safe = cur_open && allow.right_ok && self.is_safe_for_target(v, v.edge(), v.lane() + 1, index);
        left_safe || right_safe
    }

    pub(super) fn follower_in_lane(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(f64, f64, f64)> {
        let list = index.list(edge, lane)?;
        let idx = list.partition_point(|x| {
            x.0 < pos || (x.0 == pos && index.id(x.1) <= me)
        });
        if idx == 0 {
            return None;
        }
        let (fpos, frank) = list[idx - 1];
        let fid = index.id(frank);
        if fid == me {
            return None;
        }
        let Other { speed, decel, length } = self.other_info(fid)?;
        let my_len = index.rank(me).map(|r| index.lens[r as usize]).unwrap_or(5.0);
        Some(((pos - fpos) - 0.5 * (my_len + length), speed, decel))
    }

    pub(super) fn count_lane(&self, edge: i32, lane: i32, index: &LaneIndex) -> usize {
        index.list(edge, lane).map(|l| l.len()).unwrap_or(0)
    }

    /// 同车道后车（返回 `(后车 id, gap)`；gap 口径与 `follower_in_lane` 一致）。
    pub(super) fn follower_with_id(
        &self,
        index: &LaneIndex,
        edge: i32,
        lane: i32,
        pos: f64,
        me: &str,
    ) -> Option<(String, f64)> {
        let list = index.list(edge, lane)?;
        let idx = list.partition_point(|x| {
            x.0 < pos || (x.0 == pos && index.id(x.1) <= me)
        });
        if idx == 0 {
            return None;
        }
        let (fpos, frank) = list[idx - 1];
        let fid = index.id(frank);
        if fid == me {
            return None;
        }
        let follower = self.vehicles.get(fid)?;
        let my_len = index.rank(me).map(|r| index.lens[r as usize]).unwrap_or(5.0);
        Some((fid.to_string(), (pos - fpos) - 0.5 * (my_len + follower.params.length)))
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
    pub(super) fn lane_change_yield_caps(&self, index: &LaneIndex) -> HashMap<String, f64> {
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
                Some(extra) => follow::follow_speed_with_extra(self.dt,
                    follower.speed, gap, v.speed, v.params.max_decel, &follower.params, extra),
                None => follow::follow_speed_for(self.dt, self.cfg.min_gap_extra, self.cfg.entry_zone, self.cfg.entry_gap_extra,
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
    pub(super) fn anticipate_speed<V: LcVehicle + ?Sized>(&self, v: &V, lane: i32, index: &LaneIndex) -> f64 {
        let cap = self.lane_speed_cap(v.edge(), lane, &v.params());
        match self.leader_in_lane(index, v.edge(), lane, v.pos(), v.id()) {
            Some((gap, sp, dec)) => {
                follow::follow_speed_at(self.dt, self.cfg.min_gap_extra, v.speed(), gap, sp, dec, &v.params())
            }
            None => follow::free_speed_at(self.dt, v.speed(), cap, &v.params()),
        }
    }

    /// 推进横向换道：5 次多项式轨迹 0.1827t^5 - 1.1745t^4 + 2.0175t^3，
    /// 偏移达到车道宽度即完成（`executeLaneChange`）。
    pub(super) fn advance_lane_changes(&mut self) {
        let mut done: Vec<String> = Vec::new();
        // 只处理正在换道的车：旧实现每步克隆全部车辆 id 并排序、再逐车 `v.clone()` 整辆
        // `Vehicle`（明知 `v.change == None` 直接跳过）—— 批次 117（TD-183）改为先筛出
        // `change.is_some()` 的 id（通常十几辆）排序，循环内只读 `change/edge/lane` 字段，
        // 不再克隆车辆本体。遍历序仍是字典序（确定性加固，见下），行为逐字节等价。
        let mut ids: Vec<String> = self
            .vehicles
            .iter()
            .filter(|(_, v)| v.change.is_some())
            .map(|(id, _)| id.clone())
            .collect();
        // **确定性加固**（TD 2026-12-09）：`self.vehicles` 是 `std::collections::HashMap`
        // （`RandomState` hasher），不加 `.sort()` 时 `ids` 的遍历顺序跨进程/跨种子不稳定。
        // 排序成本 O(n log n) 一次，换来「顺序敏感即立刻破 G1」的机械判据（G1 逐字节）。
        ids.sort();
        for id in ids {
            let Some(v) = self.vehicles.get(&id) else { continue };
            let Some(mut lc) = v.change else { continue };
            let (edge, lane) = (v.edge, v.lane);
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
                    .get(&edge)
                    .and_then(|r| r.lane(lane))
                    .map(|l| l.width)
                    .unwrap_or(3.5)
            } else {
                self.net.roads.get(&edge).map(|r| r.width).unwrap_or(3.5)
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
    pub(super) fn preferred_change_lane(&self, v: &Vehicle, road: &Road) -> Option<i32> {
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
    pub(super) fn mandatory_slow_constraint(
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

}


// ---------------------------------------------------------------- 测试

/// S1–S4：换道决策的纯函数层（方向可用性 / 增益分支 / 强制候选 / 加速车道逃逸）。
///
/// 从 `src/sim/tests.rs` 整块搬入（批次 125 / T-125B）：这些测试只读纯函数的入参与
/// 返回值，不构造 `Simulator`，所以归属本模块而非内核测试套件。
#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::test_support::*;

    include!("tests/lane_change.rs");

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

}
