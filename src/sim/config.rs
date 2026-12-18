//! 仿真器的**配置值对象与环境变量解析**（批次 133 / T-133C 自 `sim.rs` 抽出）。
//!
//! 三件事，都是「配置」而不是「仿真」：
//! 1. `SimConfig`：全部 `LS_*` 开关 / 标定参数的**唯一持有形态**（字段级 doc 含源码依据与
//!    实测结论），配 `impl Default`（= 全部未设时的现行默认）与 `impl SimConfig`
//!    （`from_env` / `from_lookup` 两条取值路径，判定表达式只有一份）。
//! 2. `env_flag` / `env_flag_default_on`：布尔开关的三态解析（TD-08：`=0` 真的关）。
//! 3. `validate_dt` / `parse_dt_arg` / `parse_port_arg`：CLI 实参的定义域校验
//!    （`dt` 上界依据 `WHOLE_SECOND_EPS`，见 [`crate::sim::WHOLE_SECOND_EPS`]）。
//!
//! **为什么是独立 module**：`sim.rs` 原本把「仿真编排」与「配置解析」混在一个 2231 行的模块里，
//! 接口里 20 多个 `DEFAULT_*` 常量与 `SimConfig` 同框。拆出后 locality 落在本文件：
//! 加一个开关只动这里（字段 + doc + `from_lookup` 一行）与决策点，`Simulator` 的接口零改名。
//!
//! **搬移边界（有意留下不搬的）**：`MIN_MOVE_FOR_SAMPLE` / `WHOLE_SECOND_EPS` / `has_moved`
//! 留在 `sim.rs` —— 前两者被 `step()` 与采样守卫直接消费，属编排侧常量，不属配置。
//! `LS_SEED` 的整数解析器 [`parse_seed`] 与默认种子 [`DEFAULT_SIM_SEED`] 随本模块同住
//! （批次 134 / T-134A，TD-210）：`SimConfig::seed` 的解析概念不再跨两文件。

use super::{
    CONN_ENTRY_CLEAR, DEFAULT_ENTRY_FREE_S, DEFAULT_ENTRY_GAP_EXTRA, DEFAULT_ENTRY_ZONE_M,
    DEFAULT_MIN_GAP_EXTRA, INJECT_SPAWN_HOLD_STEPS, WHOLE_SECOND_EPS, ZIP_APPROACH_ZONE,
    ZIP_EXTRA_GAP, ZIP_ZONE,
};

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
pub(crate) fn parse_seed(raw: &str) -> Option<u64> {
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
pub(crate) fn env_flag(get: &dyn Fn(&str) -> Option<String>, name: &str) -> bool {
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
pub(crate) fn env_flag_default_on(get: &dyn Fn(&str) -> Option<String>, name: &str) -> bool {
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
    /// 其中 `f = factorDrivingStyle = 0.8`（源码常量，见 `src/sim/lane_change.rs` 的 `LC_FACTOR_DRIVING_STYLE`）。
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
    /// 详见 `DEV_LOG.md`〈批次 76〉与 `TECH_DEBT.md` 复核关闭表的 TD-147。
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{CarInput, Network, VehicleType};
    use crate::sim::test_support::*;
    use crate::sim::Simulator;

    include!("tests/config.rs");
}
