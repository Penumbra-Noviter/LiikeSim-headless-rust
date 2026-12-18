//! 仿真内核的**诊断计数**口径（批次 133 / T-133B 自 `sim.rs` 抽出）。
//!
//! 五个类型 + 一张字段清单宏：`SimStats`（单步计数，字段由 `sim_stats_fields!` 生成）、
//! `SpawnStats`（投放成败）、`EdgeStat` / `VehStats`（逐边 / 逐车累加）、
//! `EdgeTimeStats`（10 Hz 时间序列）。`SimStats` / `SpawnStats` 只服务诊断输出；
//! `EdgeStat` / `VehStats` / `EdgeTimeStats` 同时是协议 `time*` 查询与历史统计的数据源
//! （见 `sim/protocol.rs` 的 `protocol_veh_stats_iter`、`sim/history.rs`、`road_api.rs`），
//! 改动会牵动 `proto_smoke` 与 5 份 golden 语料 —— **不是纯诊断面**。
//!
//! **为什么是独立 module**：`sim.rs` 原本把「仿真编排」与「诊断口径」混在一个 2489 行的
//! 模块里，接口 56 项；诊断口径的改动（加一个计数器、改一个字段语义）与编排逻辑的改动
//! 互不相干，却共用同一份 `pub` 面。拆出后 locality 落在本文件：新增计数器只动这里 +
//! 决策点那一处 `+=`，`Simulator` 的接口与全部调用点零改名（`sim` 用 `pub use` 重导出）。
//!
//! **两条不变量（原样继承）**：字段顺序即 `Debug` 输出顺序（`traj_diag` 的
//! `[stats] SimStats {...}` 按字段名/顺序比对）；每个字段单语义，不同类事件不得混装。

use std::collections::{BTreeMap, HashMap};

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

#[cfg(test)]
mod tests {
    use super::*;

    /// **重导出契约**（T-133B）：五个类型经 `crate::sim::*` 仍可解析 —— 搬走 module 后
    /// 全仓既有路径零改名。这里按**绝对路径**构造，路径一旦断掉就是编译错误而非运行失败。
    #[test]
    fn types_resolve_through_the_sim_reexport() {
        let _: crate::sim::SimStats = crate::sim::SimStats::default();
        let _: crate::sim::SpawnStats = crate::sim::SpawnStats::default();
        let _: crate::sim::EdgeStat = crate::sim::EdgeStat::default();
        let _: crate::sim::VehStats = crate::sim::VehStats::default();
        let _: crate::sim::EdgeTimeStats = crate::sim::EdgeTimeStats::default();
    }

    /// **字段顺序抽检（本 module 内）**：`sim_stats_fields!` 的清单顺序即 `Debug` 输出顺序，
    /// `traj_diag` 的 `[stats] SimStats {...}` 行按字段顺序被既有 stderr 比对工具识别。
    ///
    /// 这里只断「首字段是 `veh_steps`」与前四字段的相对序（局部可失败：改首项/前四项次序即红）。
    /// **全部字段**的名字与顺序由既有
    /// `src/sim/tests.rs::sim_stats_field_names_and_order_match_pre_macro_declaration` 的
    /// 全量 Debug 串字面量锁住 —— 本测试不声称「调换任意两字段都会红」。
    #[test]
    fn debug_field_order_starts_with_the_first_listed_field() {
        let s = SimStats::default();
        let text = format!("{s:?}");
        assert!(
            text.starts_with("SimStats { veh_steps: 0"),
            "Debug 首字段应为清单首项 veh_steps，实际：{text}"
        );
        // 前四个字段的**相对顺序**与清单一致（只查位置关系，不查取值）
        let pos = |name: &str| text.find(name).unwrap_or_else(|| panic!("缺字段 {name}：{text}"));
        assert!(pos("veh_steps") < pos("mandatory_slow"));
        assert!(pos("mandatory_slow") < pos("zip_slow"));
        assert!(pos("zip_slow") < pos("lookahead_lead"));
    }

    /// `EdgeStat::average_speed` / `average_acceleration` 的两态：无采样 `None`，
    /// 有采样 `sum / n`。**无采样不能给 0.0** —— 0.0 会被上层误当成「均速为零」。
    #[test]
    fn edge_stat_averages_are_none_without_samples() {
        let empty = EdgeStat::default();
        assert_eq!(empty.average_speed(), None);
        assert_eq!(empty.average_acceleration(), None);

        let mut e = EdgeStat::default();
        e.speed_sum = 30.0;
        e.speed_n = 2;
        e.accel_sum = -4.0;
        e.accel_n = 4;
        assert_eq!(e.average_speed(), Some(15.0));
        assert_eq!(e.average_acceleration(), Some(-1.0));
    }

    /// `AddAssign<&SimStats>` 由 `sim_stats_fields!` 宏生成；这里只抽检 4 个代表字段的累加
    /// （本 module 的轻量自检）。**全部字段**的逐字段等价由既有
    /// `src/sim/tests.rs::add_assign_is_equivalent_to_hand_written_fieldwise_sum`（T-705）锁住。
    #[test]
    fn add_assign_touches_every_field() {
        let mut acc = SimStats::default();
        let delta = SimStats {
            veh_steps: 1,
            mandatory_slow: 2,
            zip_slow: 3,
            lookahead_lead: 4,
            ..Default::default()
        };
        acc += &delta;
        assert_eq!(acc.veh_steps, 1);
        assert_eq!(acc.mandatory_slow, 2);
        assert_eq!(acc.zip_slow, 3);
        assert_eq!(acc.lookahead_lead, 4);
    }
}
