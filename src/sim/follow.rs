//! Krauss 跟驰原语（`CarFollowingImpl` / `KraussModelImpl` 的公式层）。
//!
//! 批次 125 / T-125G（C7）从 `sim.rs` 整块搬入，**逐字节搬移、零行为变更**：
//! `sim.rs` 3,522 → 3,361 行（搬走 154 行、删掉 10 行已空的分节头与空行、加 3 行 `mod`
//! 声明），本文件 = 模块头 + `impl Simulator {` 包裹 + 154 行原样代码。
//!
//! **为什么单独成文件**：这 9 个方法是「给定几何与参数、算出速度」的公式层，
//! 与主推进循环、换道、合流、路由的**状态机**职责不同类。它们的调用者跨三处
//! （投放初速二分、主推进循环的速度链、`lane_change` 的让行），此前散在 3,500 行
//! 的 `sim.rs` 中部，改一条公式要在 3,500 行里翻找 ⇒ locality 差。
//!
//! **它们不是纯函数**（与架构报告的「无状态原语」表述有别，此处以实测为准）：
//! `maximum_safe_stop_speed` / `maximum_safe_follow_speed` / `follow_speed_at` /
//! `follow_speed_for` / `follow_speed_with_extra` / `free_speed_at` 六个读 `self.dt`
//! （`follow_speed_at` / `follow_speed_for` 还读 `self.cfg` 的间距余量），故整组留在
//! `impl Simulator` 上、搬移时**签名零改名**（这是本票零行为变更的前提）。
//! 另外两个 `emergency_decel` 与 `max_speed_copy` 虽收 `&self` 却不读任何 `self` 字段
//! （只读 `params`），`brake_gap` 则是无 `self` 的关联函数 —— 它们保留在同一 impl 里是
//! 为了让「Krauss 公式族」不被人为切成两半（改成自由函数属于签名变更，不是本票的纯搬移）。
//!
//! **源码锚点**（原版类 → 方法）：`CarFollowingImpl.maximumSafeStopSpeed` / `.brakeGap`、
//! `KraussModelImpl.calculateEmergencyDeceleration` / `.maximumSafeFollowSpeed` /
//! `.followSpeed` / `.freeSpeed`。公式逐字对应关系与「哪些是标定项」的说明保留在
//! 各方法自己的文档注释里（搬移时一并带走，未改写）。

use super::*;

impl Simulator {
    // --------------------------------------------------------------- 跟驰模型

    /// 安全停车速度（`CarFollowingImpl.maximumSafeStopSpeed`，SUMO Krauss）。
    ///
    /// 注意 `b = accel2speed(decel) = decel * dt`（源码如此，b 是「每步可减掉的速度」，
    /// 不是减速度本身），写成 `b = decel` 会把 2g/b 缩小、安全速度显著放大。
    pub(super) fn maximum_safe_stop_speed(&self, gap: f64, decel: f64, headway: f64) -> f64 {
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
    pub(super) fn maximum_safe_follow_speed(&self, gap: f64, ego: f64, pred: f64, pred_max_decel: f64,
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
    pub(super) fn follow_speed_at(&self, ego: f64, gap: f64, pred: f64, pred_max_decel: f64, params: &VehicleParams, _cap: f64) -> f64 {
        self.follow_speed_with_extra(ego, gap, pred, pred_max_decel, params, self.cfg.min_gap_extra)
    }

    /// 与 `follow_speed_at` 同，但安全间距余量按**车辆所在位置**取。
    ///
    /// 入口区（车心距路段起点 < `entry_zone`）用 `entry_gap_extra`，其余用 `min_gap_extra`。
    /// 两个余量都是标定项，取值依据见 `DEFAULT_ENTRY_GAP_EXTRA` 的注释。
    pub(super) fn follow_speed_for(&self, pos: f64, ego: f64, gap: f64, pred: f64, pred_max_decel: f64,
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
    pub(super) fn follow_speed_with_extra(&self, ego: f64, gap: f64, pred: f64, pred_max_decel: f64,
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
    pub(super) fn max_speed_copy(&self, params: &VehicleParams) -> f64 {
        params.max_speed
    }

    /// 自由流速度（`KraussModelImpl.freeSpeed`）：上限 `cap`
    pub(super) fn free_speed_at(&self, ego: f64, cap: f64, params: &VehicleParams) -> f64 {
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
}
