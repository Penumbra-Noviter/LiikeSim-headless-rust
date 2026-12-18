//! **Java 数值语义的唯一入口**（TD-53）：舍入两套 + float 文本一套，别再写第 N 份副本。
//!
//! 原版 `Interface/Utils.java` 里是**三个不同的 Java 函数**，各自返回类型不同
//! ⇒ 三套语义必须同时保留，**合并任何两套都是造错**：
//!
//! | 具名入口 | 复刻的原版函数 | 算术精度 | `Math.round` 返回 | 饱和点 | `1e9` 的结果 |
//! |---|---|---|---|---|---|
//! | [`round_double`] | `Utils.roundDouble(x, dp)`（`:15-21`） | 全程 `f64` | `long` | `±2^63` | **`1000000000.0`** |
//! | [`round_float`] | `Utils.roundFloat(x, dp)`（`:7-13`） | 全程 `f32` | `int` | `±2^31` | **`214748.36`** |
//! | [`float_text`] | `Float.toString()` | — | — | — | 文本 `"214748.36"` |
//!
//! ## 为什么收成一个模块（本票的存在理由）
//!
//! 收敛前这套语义在协议层散成 **6 份副本**（其中两份同名不同义：`vehicle_api::round4`
//! 是 long 饱和、`lane_api::round4_f32` 是 int 饱和），后来者极易把一份当成另一份用
//! —— `1e9` 上两者差 4 个数量级。本模块把这 6 份副本收成 3 个具名入口。
//! （**判据命令不写在这里**：注释里出现判据字面量会给命令本身制造假阳性 —— 见
//! `crate::proto_util` 模块头同一处注记。副本名的清单见 `TECH_DEBT.md` 的 TD-53 条目。）
//!
//! ## 谁还在用旧名字
//!
//! 批次 127 / T-127E 起 `crate::proto_util` 不再保留三个**同名再导出**；调用方
//! （`detector_api` / `obstacle_api` / `people_api` / `result`）直接
//! `use crate::java_number::…`。**定义处只有本模块**：改语义只能改这里。
//!
//! ## 不过已经不是本模块的
//!
//! `java_double_text`（`Double.toString` 的常规量级形态）**仍留在 `proto_util`**：
//! 它与本模块的 [`float_text`] 在极端量级上有**已登记的已知差异**
//! （`|v| >= 1e7` 本仓出定点、Java 出 `1.0E7`），统一它会改变 double 入口的输出文本
//! ⇒ 属非零行为变化，不是 TD-53 的搬迁范围。两者共用的**非有限值文本**规则在
//! 本模块的 [`special_text`] 里只有一份实现。

/// Java `Integer.MAX_VALUE` 的 `f64` 值（`Math.round(float)` 的饱和上界）。
const JAVA_INT_MAX_AS_F64: f64 = 2_147_483_647.0;
/// Java `Integer.MIN_VALUE` 的 `f64` 值。
const JAVA_INT_MIN_AS_F64: f64 = -2_147_483_648.0;

/// Java `Long.MAX_VALUE` 的 `f64` 值（`Math.round(double)` 的饱和上界）。
///
/// `2^63` 在 `f64` 里可精确表示（是 2 的幂）；`Long.MAX_VALUE = 2^63 - 1` 本身
/// 不能精确表示，最接近的 `f64` 就是 `2^63` ⇒ 用该值表达上界。
/// 与 [`round_float`] 用的 `JAVA_INT_MAX_AS_F64`（`2^31`）**差 32 个数量级**，
/// 这是两个原版函数的根本区别。
const JAVA_LONG_MAX_AS_F64: f64 = 9_223_372_036_854_775_808.0; // 2^63
/// Java `Long.MIN_VALUE` 的 `f64` 值（`-2^63`，可精确表示）。
const JAVA_LONG_MIN_AS_F64: f64 = -9_223_372_036_854_775_808.0;

/// 复刻 `Utils.roundFloat(value, decimalPlaces)`（`…/Interface/Utils.java:7-13`）。
///
/// ```java
/// float scale = (float)Math.pow(10.0, decimalPlaces);
/// return Float.valueOf((float)Math.round(value.floatValue() * scale) / scale);
/// ```
///
/// 三个必须照抄的点（`spec.md` §5.4）：
/// 1. **先转 `f32`**：`value.floatValue()` 之后算术都在 `float` 里；
/// 2. **乘法也在 `f32`**：`(value as f32) * scale`，**不得**提到 `f64` 做
///    （T-312 犯过这个错：`1e9f * 1e4f` 会先舍到 f32）；
/// 3. **`Math.round(float)` 返回 `int`** ⇒ 饱和到 `±2^31`，不是 `long`。
///
/// 返回值另有一步**文本口径**：把 `f32` 结果按 Rust 的 `f32` 最短往返串
/// （与 Java `Float.toString` 在常规量级一致）解析回 `f64`，于是 `serde_json` 的输出
/// 与 Gson 逐字相同。理由：`29.1293f` 的二进制值是 `29.12929916…`，直接把 `f32` 宽化成
/// `f64` 会让 `serde_json` 写出 17 位有效数字，而原版发的是 `29.1293`——**文本是契约**。
///
/// 需要 `f32` 值时取 `round_float(x, 4) as f32`（十进制串回落到 `f32` 是正确舍入 ⇒
/// 得到的就是 `roundFloat` 的 `float` 结果，两个方向可逆）。
///
/// 只以 `decimal_places = 4` 调用；原版对 `decimal_places < 0` 抛
/// `小数位数不能为负数`，本模块不暴露该路径（无调用方 ⇒ 不实现，避免投机面）。
///
/// ## 精确复刻 `Utils.roundFloat`（T-312 / TD-50，随实现从 `road_api` 迁入）
///
/// 源码 `Utils.java:11-12`：
/// ```java
/// float scale = (float)Math.pow(10.0, decimalPlaces);            // 10000.0f
/// return Float.valueOf((float)Math.round(value.floatValue() * scale) / scale);
/// ```
///
/// 三处必须逐一对上，缺一即偏：
///
/// | 步骤 | Java 事实 | 易错实现 |
/// |---|---|---|
/// | **乘法** | `value.floatValue() * scale`，两侧都是 `float` ⇒ **f32 乘法**，结果舍入到 f32 | 在 f64 里乘（会保留 f32 无的精度 ⇒ `0.00045` 退化成 `0.0004`） |
/// | **`+0.5`** | `Math.round(float)` 的规范等价式是 `(int)Math.floor(f + 0.5d)` —— **`0.5d` 是 double** | 在 f32 里 `+0.5f`（带内 ulp ≥ 1 时被吸收 ⇒ 少进 1） |
/// | **除法** | `(float)int / scale`，两侧 `float` ⇒ **f32 除法** | 在 f64 里除 |
///
/// 旧实现把 `+0.5` 放在 f32：当 `scaled = x * 1e4f` 落在 `[2^23, 2^24)`
/// （即 `x ∈ [838.8608, 1677.7216]`）时 f32 的 ulp 已 ≥ 1，`scaled + 0.5f`
/// 被舍入到相邻偶数 ⇒ 少进 1（`838.8609` → `838.861`）。
///
/// 分歧实测（`.scratch/m3-roads/check_round4.py`）：带内 200k 点采样 **45.66%**；
/// 真实值域：速度 0..40 为 0.885%、加速度 −5..5 为 0.109%、行程时间 0..400 为 8.198%。
/// 原版 jar 实测 7 组输入与「f32 乘 + f64 加」版本**逐字相同**。
///
/// **时间桶键不受影响**：`bucket*1000` 是整数且在 2^24 内，`+0.5` 在 f32 里精确
/// ⇒ 逐一遍历桶号 1..37000 两种加法分叉 **0 个**
/// （由 `crate::road_api` 的 `bucket_key_format_is_stable_across_precision_fix` 锁定）。
pub fn round_float(value: f64, decimal_places: i32) -> f64 {
    let scale = 10f64.powi(decimal_places) as f32; // (float)Math.pow(10.0, dp)
    let scaled = (value as f32) * scale; // f32 乘 f32 = f32
    // `Math.round(float)`：`(int)Math.floor(a + 0.5f)`，NaN ⇒ 0，越界饱和到 int 极值
    let rounded: f64 = if scaled.is_nan() {
        0.0
    } else {
        (f64::from(scaled) + 0.5)
            .floor()
            .clamp(JAVA_INT_MIN_AS_F64, JAVA_INT_MAX_AS_F64)
    };
    let v = rounded as f32 / scale; // (float)rounded / scale == f32 除法
    if !v.is_finite() {
        return f64::from(v);
    }
    format!("{v}").parse::<f64>().unwrap_or(f64::from(v))
}

/// 复刻 `Utils.roundDouble(value, decimalPlaces)`（`…/Interface/Utils.java:15-21`）。
///
/// ```java
/// double scale = Math.pow(10.0, decimalPlaces);
/// return Double.valueOf(Math.round(value * scale) / scale);
/// ```
///
/// ## ⚠ 它不是 [`round_float`]（本批第一号 Critical 风险）
///
/// 两者是**原版的两个不同函数**，不可互换：
///
/// | | 本函数 `round_double` | [`round_float`] |
/// |---|---|---|
/// | 原版 | `Utils.roundDouble`（`:15-21`） | `Utils.roundFloat`（`:7-13`） |
/// | 算术精度 | 全程 `f64`（`double`） | 全程 `f32`（`float`） |
/// | `Math.round` 返回 | `long`（饱和 `±2^63`） | `int`（饱和 `±2^31`） |
/// | `1e9` 的结果 | **`1000000000.0`** | **`214748.36`**（差 4 个数量级） |
///
/// 实测分歧率（本仓 `cargo test` 内的 `round_double_is_not_round_float` 附带统计口径，
/// 上半 `.scratch/m5-obstacles/_roundcheck.py` 的纯公式口径）：坐标 ∈ `[-1000,1000]`
/// 时约 **13.8%~16.8%**（区间上界随是否计入 `round_float` 的 f32 文本收敛而略变）、
/// `[-1e5,1e5]` 时 **87.35%**、`≥1e6` 时 **99.82%**。
///
/// **为什么必须写这条警告**：原版在线实测（P9）的 6 个坐标（`104.6015` / `200.0` /
/// `205.0002` / `102.3191` …）恰好全部落在两函数的**无分歧带**里 ⇒ 照 P9 抄测试会
/// 「全绿却抓不到错」。唯一一眼可辨的判别点是**大坐标**（`1e9`）。判别对由
/// `round_double_is_not_round_float` 钉在测试里。
///
/// ## 三个必须照抄的语义点
///
/// 1. **乘法在 `f64`**：`value * scale`，不得降到 `f32`；
/// 2. **`Math.round(double)` 返回 `long`** ⇒ 饱和到 `±2^63`（不是 `±2^31`）；
///    `Math.round` 的规范值：`NaN ⇒ 0`、`+∞ ⇒ Long.MAX_VALUE`、`-∞ ⇒ Long.MIN_VALUE`；
/// 3. **除法在 `f64`**：`rounded / scale`。
///
/// 饱和用的是 `clamp(±2^63)`（不是「`scaled` 越界提前返回」那种写法）；两种写法在
/// **整个 `f64` 域同值**，由 `round_double_saturation_forms_coincide_across_band` 钉住
/// —— 原因是 `2^63` 处 ulp = 2048，`scaled + 0.5` 在饱和带内被吸收。
///
/// 返回值是 `f64` 数值：`serde_json` 对 4 位小数的文本在 `|v| ∈ [1e-3, 1e7)` 内与
/// Gson `Double.toString` 逐字相同（`fmtprobe` 实跑验证）。该区间外的科学计数分叉
/// 是**已登记的已知差异 ③**，本模块不修（`CONSENSUS.md` §3-h）。
///
/// 只以 `decimal_places = 4` 调用（本批唯一消费者是三属性回读）；不实现
/// `decimal_places < 0` 的抛错路径（无调用方 ⇒ 不造投机面）。
pub fn round_double(value: f64, decimal_places: i32) -> f64 {
    // `double scale = Math.pow(10.0, decimalPlaces);` —— 全程 f64（**不得**降到 f32）
    let scale = 10f64.powi(decimal_places);
    // `Math.round(value * scale)`：返回 **long**。
    // 规范值：NaN ⇒ 0、+∞ ⇒ Long.MAX_VALUE、-∞ ⇒ Long.MIN_VALUE；
    // 其余等价于 `(long)Math.floor(x + 0.5)`，超 long 范围时饱和。
    let scaled = value * scale;
    let rounded: f64 = if scaled.is_nan() {
        0.0
    } else {
        (scaled + 0.5)
            .floor()
            .clamp(JAVA_LONG_MIN_AS_F64, JAVA_LONG_MAX_AS_F64)
    };
    // `Math.round(..) / scale` —— long 转回 double 后再除，仍在 f64
    rounded / scale
}

/// 非有限值的 Java 文本（`NaN` / `Infinity` / `-Infinity`）；有限值 ⇒ `None`。
///
/// 两个文本入口共用这一份（[`float_text`] 与 `crate::proto_util::java_double_text`），
/// 避免「float 侧写 `Infinity`、double 侧写 `inf`」这类分叉。
/// 形态来源：[`crate::geom::java_float`]（本仓已确立的非有限值先例）。
/// 参数取 `f64` 是安全的：`f32` 的 `NaN` / `±∞` 拓宽成 `f64` 后分类不变。
pub(crate) fn special_text(x: f64) -> Option<&'static str> {
    if x.is_nan() {
        return Some("NaN");
    }
    if x.is_infinite() {
        return Some(if x > 0.0 { "Infinity" } else { "-Infinity" });
    }
    None
}

/// `f32` 的 Java `Float.toString()` 文本：最短可回读表示，**整数值必须带 `.0`**。
///
/// 本函数是**全库唯一的 float 文本入口**（T-801-02 升格，T-801-11 随 TD-53 迁入本模块）：
/// 原 `road_api::f32_text` 私有副本已删除；结果文件（T-801-04/05 的 `simTime` / `speed` /
/// `排队长度`）也走这里，**不得**再写出第 3 份副本（TD-51/53/82 同族债）。
/// 调用方（`result.rs` 的本地别名 `java_float_text` 等）直接引用本函数。
///
/// ## 语义
///
/// | 输入 | 本函数 | Java `Float.toString` |
/// |---|---|---|
/// | `11.0` | `11.0` | `11.0` |
/// | `-1.0` | `-1.0` | `-1.0` |
/// | `28.828125` | `28.828125` | `28.828125` |
/// | `214748.359375` | `214748.36` | `214748.36` |
/// | `0.00042` | `0.00042` | `4.2E-4` ⚠ |
///
/// ## 已知差异（**不复刻**：`spec.md` §4.5 / §6 第 8 条 / U6）
///
/// 1. **科学计数法阈值**：Java `Float.toString` 在 `|v| >= 1e7` 或 `|v| < 1e-3` 时切科学计数法
///    （`1.0E20` / `4.2E-4`），本实现恒给定点形态（`100000000000000000000` / `0.00042`）。
///    本仓全部调用点的值域都不进该区间：协议 float 属性 ≤ `214748.36`、时间桶键 `0.1`–`3700.0`，
///    结果文件的 `simTime` ≤ 3700 / `speed` ≤ 车型上限 / 排队长度是整数。
/// 2. **不做 `replaceAll`**：原版整数参数路径是
///    `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`（见
///    `crate::proto_util::int_param`），即**主**动剥掉 `.0` 尾巴。本入口的契约正相反
///    —— `.0` 是**必须保留**的文本形态，调用方不得对它再跑 `replaceAll`。
/// 3. **算法版本未实测**：JDK 19 起 `Float/Double.toString` 换成了严格最短表示算法，
///    更早的 JDK 不保证输出最短串。本仓对拍语料的观测值（`28.828125` / `20.3` / `-1.0`）
///    在两侧一致，但不是全域实测 ⇒ 若将来发现某值分叉，按 §6 登记为已知差异。
///
/// ## 非有限值
///
/// `NaN` / `Infinity` / `-Infinity`（与 [`crate::geom::java_float`] 的非有限值形态一致），
/// 且**不带** `.0` 尾巴 —— 不得输出 `NaN.0`，也不得输出 Rust 专有的 `inf`。
///
/// **可达性按调用点分别登记**：
/// 1. **协议面** —— `road_api::float_attr` 与 `road_api::bucket_key` 都先过
///    [`round_float`]，它把 `NaN ⇒ 0`、`±∞ ⇒ ±214748.359375` 饱和成有限值
///    （`src/road_api.rs` 的 `float_attr_matches_java_math_round_semantics` 逐条锁着）
///    ⇒ 该路径不可达。
/// 2. **结果文件面** —— `crate::result::trajectory_csv_text` 送进来的 `sim_time` / `speed`
///    与 `queue_csv_text` 送进来的 `sim_time` / `queue_length` 来自 `Simulator` 的 f32 状态，
///    **不经过** [`round_float`] ⇒ 本入口在结果文件面上是**真实出口**，不是「防畸形输出」的
///    死分支。非有限值到底会不会出现取决于仿真的数值域 —— 本注释**不**声称它不会发生
///    （要这么声称得先有实测，T-801-11 没做这个实验）。
///
/// ## 与 `geom::java_float` 的关系（批次 131 / T-131C 收口）
///
/// [`crate::geom::java_float`] 已改为调用本模块的 [`round_float`] + [`float_text`]
/// （仅保留非有限值可读分支 [`special_text`]）；原先 f64 四舍五入副本已删除。
/// 因此原版 `Utils.roundFloat` 的舍入与文本只在本模块维护一份，`1e9` 等极限值统一
/// 饱和到 `214748.36`，负半值也按原版 `Math.round`（向 +∞ 取整）而非 Rust `f64::round`。
pub fn float_text(x: f32) -> String {
    if let Some(special) = special_text(f64::from(x)) {
        return special.to_string();
    }
    let mut text = format!("{x}");
    // Rust 的 `Display` 对 `f32` 恒为定点、恒最短往返；`e`/`E` 判据是从原私有副本
    // **逐字搬来**的防御（`Display` 不可能产出指数形态），故行为与原实现完全一致。
    if !text.contains(['.', 'e', 'E']) {
        text.push_str(".0");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    // ============ round_float：`Utils.roundFloat`（f32 算术 + int 饱和 + f32 文本） ============

    /// 验收 3 的序列化前提（T-414）：`round_float` 的**文本**必须与 Java
    /// `Float.toString` 一致 —— `-1.0` 带 `.0`，其余按 f32 最短往返串。
    ///
    /// 可失败性：
    /// - 直接把 `f32` 结果宽化成 `f64`（不做文本收敛）⇒ `29.12931234` 会得到
    ///   `29.12929916381836` ⇒ 红；
    /// - 把乘法提到 `f64`（T-312 的错误）⇒ `1e9` 用例的饱和路径不再一致；
    /// - 返回整数（`-1`）⇒ 红。
    #[test]
    fn round_float_uses_f32_arithmetic_and_f32_text() {
        // -1.0 的哨兵：数值是 -1.0，`serde_json` 必须写成 `-1.0`（含 `.0`）
        assert_eq!(round_float(-1.0, 4), -1.0, "-1.0 原样");
        assert_eq!(
            serde_json::to_string(&round_float(-1.0, 4)).expect("序列化"),
            "-1.0",
            "哨兵必须序列化成 -1.0（不是 -1）"
        );

        // f32 最短往返文本：29.12931234 → 29.1293（f32 乘 → round → f32 除）
        assert_eq!(
            serde_json::to_string(&round_float(29.12931234, 4)).expect("序列化"),
            "29.1293",
            "必须与 Java Float.toString(29.1293f) 逐字一致（宽化 f64 会给 29.12929916381836）"
        );

        // 常规量级：整数结果仍带 `.0`
        assert_eq!(serde_json::to_string(&round_float(25.0, 4)).expect("序列化"), "25.0");
        assert_eq!(serde_json::to_string(&round_float(24.0, 4)).expect("序列化"), "24.0");

        // int 饱和：`Math.round(float)` 返回 int ⇒ 上界 2147483647 / 10000 = 214748.359375，
        // 其 Java 文本是 214748.36（golden O4 同一现象；`lane_api` 的
        // `speed_limit_one_billion_reads_back_as_214748_36` 是它的端到端断言）
        assert_eq!(
            serde_json::to_string(&round_float(1e9, 4)).expect("序列化"),
            "214748.36",
            "int 饱和（long 饱和会得到 1000000000.0）"
        );

        // NaN ⇒ Math.round 规范值 0 ⇒ 0.0；不会产出非法 JSON
        assert_eq!(round_float(f64::NAN, 4), 0.0, "NaN ⇒ 0.0（Math.round 规范值）");
        // ±∞ ⇒ 饱和到 int 极值
        assert_eq!(round_float(f64::INFINITY, 4), 214_748.36, "+∞ 饱和到 i32::MAX/1e4");
        assert_eq!(round_float(f64::NEG_INFINITY, 4), -214_748.36, "-∞ 饱和到 i32::MIN/1e4");
    }

    /// `round_float` 的 **int 饱和**：`1e9 ⇒ 214748.359375 (f32) / 214748.36 (文本)`。
    ///
    /// 本测试自 `lane_api::round4_f32_saturates_at_java_int_max` **迁入**（TD-53：副本删除，
    /// 断言随实现走）。期望值来源是**独立复算**（不是拿实现反推）：
    /// `f32(1e9) * f32(1e4) = 9999999827968.0` → `Math.round` → 饱和 i32 `2147483647`
    /// → `/10000f` = `214748.359375`。golden O4 的回读 `214748.36` 就是这个 float 的
    /// `Float.toString`。
    ///
    /// 判据可失败性：若换成 [`round_double`]（long 饱和）会得 `1000000000.0` ⇒ 红。
    #[test]
    fn round_float_saturates_at_java_int_max() {
        // 数值层（已过 f32 文本收敛 ⇒ 协议面看到的十进制）
        assert_eq!(round_float(1e9, 4), 214_748.36, "int 饱和（O4 实测文本值）");
        assert_eq!(round_float(-1.0, 4), -1.0, "负值原样");
        assert_eq!(round_float(0.0, 4), 0.0, "0 原样");
        assert_eq!(round_float(22.5, 4), 22.5, "常规值原样");
        assert_eq!(round_float(30.0, 4), 30.0, "XML 默认限速原样");
        // f32 层：`as f32` 回落到 `roundFloat` 的 float 结果，逐位对齐 Java
        assert_eq!(
            round_float(1e9, 4) as f32,
            214_748.359_375_f32,
            "i32::MAX/1e4 舍到 f32 = 214748.359375"
        );
        // float 精度损失的必然结果：28.57 存不进 f32 ⇒ 28.56999969482422
        // （独立复算：Python `struct` 强制 f32 + `floor(x+0.5)` 复刻 Java `Math.round`）
        assert_eq!(
            round_float(28.57, 4) as f32,
            28.569_999_694_824_22_f32,
            "f32 精度（对照 golden 28.57）"
        );
        // 打印到文本时回到 "28.57"（与 golden 的 raw 逐字相同）
        assert_eq!(format!("{}", round_float(28.57, 4)), "28.57");
    }

    // ============ round_double：`Utils.roundDouble`（f64 算术 + long 饱和） ============
    //
    // 期望值来源：`…/Interface/Utils.java:15-21` 的逐行字面 + **独立 Python 复算**
    //（`.scratch/m5-obstacles/_roundcheck.py`，与 Rust 实现无共享代码）。
    // 全部是**写死的十进制字面量**，不由实现表达式重算。

    /// 验收 1（AC1）：`round_double(1e9, 4)` == **`1000000000.0`**（f64 + **long** 饱和）。
    ///
    /// 这是本批第一号 Critical 风险（R1）的**正面判据**：`1e9 * 1e4 = 1e13` 已超 `i32`
    /// 范围（`2.1e9`），故 `Math.round(float)` 的 int 饱和会把它压到 `214748.36`
    /// （差 4 个数量级）；`Math.round(double)` 返回 `long`（`±9.2e18`）⇒ 原样保留。
    ///
    /// 可失败性：实现误用 `round_float`（f32 + int 饱和）⇒ 得 `214748.36` ⇒ 红。
    #[test]
    fn round_double_matches_java_math_round_long_saturation() {
        assert_eq!(
            round_double(1e9, 4),
            1_000_000_000.0,
            "1e9 必须原样保留（long 饱和）；int 饱和会给 214748.36"
        );
        // 文本层复核（AC1 的报串形态：整数补 `.0`）
        assert_eq!(
            serde_json::to_string(&round_double(1e9, 4)).expect("序列化"),
            "1000000000.0",
            "序列化文本必须是 1000000000.0（不是 214748.36）"
        );

        // 常规量级：4 位小数的舍入必须精确（期望值手算：104.6015 * 1e4 = 1046015 整）
        assert_eq!(round_double(104.6015, 4), 104.6015, "已在 4 位内的值原样");
        assert_eq!(round_double(205.0002, 4), 205.0002, "P9 的另一实测值");
        assert_eq!(round_double(100.0, 4), 100.0, "整数原样");
        assert_eq!(round_double(-12.5, 4), -12.5, "负坐标原样");

        // 真的在舍入（不是恒等函数）：第 5 位起进位/截断
        assert_eq!(round_double(1.234_54, 4), 1.2345, "第 5 位 4 ⇒ 舍");
        assert_eq!(round_double(1.234_56, 4), 1.2346, "第 5 位 6 ⇒ 进");

        // Java `Math.round` 的规范值：NaN ⇒ 0、±∞ ⇒ long 极值再除
        assert_eq!(round_double(f64::NAN, 4), 0.0, "NaN ⇒ Math.round 规范值 0");
        assert_eq!(
            round_double(f64::INFINITY, 4),
            9_223_372_036_854_775_808.0 / 10_000.0,
            "+∞ ⇒ 饱和到 Long.MAX_VALUE 再除 1e4"
        );
        assert_eq!(
            round_double(f64::NEG_INFINITY, 4),
            -9_223_372_036_854_775_808.0 / 10_000.0,
            "-∞ ⇒ 饱和到 Long.MIN_VALUE 再除 1e4"
        );
    }

    /// 验收 1 补（M5 期末评审 M3，**变异存活修复**）：`Math.round` 的半值方向是
    /// **向 +∞**（`floor(x+0.5)`），不是 Rust `f64::round()` 的「远离零」。
    /// 两者**只在负数精确 `.5` 上分叉**，而既有断言全落在正数/零/整数/非半值上
    /// ⇒ 评审实测把 `.floor()` 换成 `.round()` 后 **529 全绿（变异存活）**。
    ///
    /// 本测试专锁该分支。期望值来自**独立 oracle**（`.scratch/m5-obstacles/oracle_round.py`，
    /// 按 Java 规范 `(long)Math.floor(s+0.5)` 手写，与 Rust 实现无共享代码），
    /// 全部是**写死的十进制字面量**，不由实现表达式重算。
    ///
    /// 可达路径（评审实测过的端到端形态）：`addObstacle{x:-0.03125}` ⇒ `scaled=-312.5`
    /// 是 **f64 精确值** ⇒ 正确 `-0.0312`、`.round()` 给 `-0.0313`。
    ///
    /// 可失败性：`.floor()` → `.round()` ⇒ 本测试红（5 条断言里至少 4 条炸）；还原后绿。
    #[test]
    fn round_double_half_values_go_toward_positive_infinity() {
        // ① `-0.03125 * 1e4 = -312.5`（精确）⇒ Java 给 `-312` ⇒ `-0.0312`
        //    （`.round()` 走「远离零」⇒ `-313` ⇒ `-0.0313`）
        assert_eq!(
            round_double(-0.03125, 4),
            -0.0312,
            "负数精确半值必须向 +∞：Java floor(-312.5+0.5) = -312 ⇒ -0.0312（.round() 会给 -0.0313）"
        );
        // ② 同族另两个 f64 精确半值（`-2.5` / `-3.5`）
        assert_eq!(
            round_double(-0.00025, 4),
            -0.0002,
            "scaled=-2.5 ⇒ floor(-2.0) = -2 ⇒ -0.0002（.round() 会给 -0.0003）"
        );
        assert_eq!(
            round_double(-0.00035, 4),
            -0.0003,
            "scaled=-3.5 ⇒ floor(-3.0) = -3 ⇒ -0.0003（.round() 会给 -0.0004）"
        );
        // ③ `decimal_places = 0` 的最直白形态：`-1.5 → -1`、`-2.5 → -2`、`-3.5 → -3`
        //    （Java `Math.round(-1.5) == -1`；Rust `(-1.5f64).round() == -2.0`）
        assert_eq!(round_double(-1.5, 0), -1.0, "Java Math.round(-1.5) = -1（不是 -2）");
        assert_eq!(round_double(-2.5, 0), -2.0, "Java Math.round(-2.5) = -2（不是 -3）");
        assert_eq!(round_double(-3.5, 0), -3.0, "Java Math.round(-3.5) = -3（不是 -4）");
        // ④ 对照组（两函数同值，证明上面对比的是同一个半值方向问题）：
        //    正数半值 `+2.5 ⇒ +3` —— 这条**不**区分 `.floor()` 与 `.round()`
        //    （两者都给 3），写出来是为了钉住「向 +∞ 在正数上表现为进位」这一半语义
        assert_eq!(round_double(2.5, 0), 3.0, "正数半值向 +∞ ⇒ 3（两种实现同值，无判别力）");
        // ⑤ 序列化形态复核：`-0.0312` 的四位小数文本（不是整数、不带多余位数）
        assert_eq!(
            serde_json::to_string(&round_double(-0.03125, 4)).expect("序列化"),
            "-0.0312",
            "文本必须是 -0.0312（-0.0313 是 .round() 的错值）"
        );
    }

    /// 验收 2（AC2，**判别对**）：`round_double` 与 [`round_float`] 在 `1e9` 上**不等**，
    /// 且后者的值是写死的 `214748.36`。
    ///
    /// 这条把「原版 `roundDouble` 与 `roundFloat` 是两个不同函数」这个**事实**钉在测试里，
    /// 而不只是写在文档注释里 —— 把 `round_double` 实现成 `round_float` 的别名或复制
    /// ⇒ 第一条断言红（T-501b 的 TDD 第一轮就是这么演示的）。
    ///
    /// `214748.36` 的来源：`Math.round(float)` 返回 `int` ⇒ `1e9*1e4` 溢出饱和到
    /// `Integer.MAX_VALUE = 2147483647`，再 `/1e4` 得 `214748.3647`，f32 除法舍到最近的
    /// f32（二进制值 `214748.359375`），`round_float` 末尾的 f32 文本收敛把它写回
    /// `214748.36`（同一函数对 `+∞` 也返回该值）。
    ///
    /// **本票（TD-53）以此测试为「三套语义不许合并」的第一道闸**：迁移只搬位置与名字，
    /// 语义一字不改 —— 若把两套并成一套，它必红。
    #[test]
    fn round_double_is_not_round_float() {
        let d = round_double(1e9, 4);
        let f = round_float(1e9, 4);
        assert_ne!(
            d, f,
            "两个原版函数在 1e9 上必须不等（round_double={d}, round_float={f}）\
             —— 若相等说明 round_double 被实现成了 round_float 的别名"
        );
        assert_eq!(d, 1_000_000_000.0, "正确的一侧：round_double 保留原值");
        assert_eq!(f, 214_748.36, "错误的一侧：round_float 的 int 饱和值（写死字面量）");
        assert_eq!(
            serde_json::to_string(&f).expect("序列化"),
            "214748.36",
            "round_float 的文本形态（与 1000000000.0 差 4 个数量级）"
        );

        // **无分歧带确实存在**：P9 实测的 6 个坐标全是 f32-精确数或低精度可容 ⇒ 两侧相同。
        // 这正是「照 P9 抄测试会全绿却抓不到错」的成因，写出来防将来有人以为可以互换。
        for same in [100.0, 200.0, -12.5, 34.25, 104.6015, 205.0002, 102.3191] {
            assert_eq!(
                round_double(same, 4),
                round_float(same, 4),
                "{same} 落在两函数的无分歧带 ⇒ 对它零判别力（R1 的成因）"
            );
        }
        // 反向：一旦离开无分歧带就立刻分叉 —— 中量级 `301.868946`（f32 精度不足以保住
        // 第 4 位小数）：正确的 4 位结果是 `301.8689`，f32 路径给 `301.869`（少一位）。
        assert_ne!(
            round_double(301.868_946, 4),
            round_float(301.868_946, 4),
            "中量级坐标上两函数已分叉（f32 保不住第 4 位小数）"
        );
        assert_eq!(round_double(301.868_946, 4), 301.8689, "正确侧：4 位小数");
    }

    /// **TD-53 AC3 的契约断言**：`Math.round(x*1e4)/1e4` 的两种写法在**全域同值**，
    /// 饱和带**没有**分歧点 —— 「提前返回版」与「clamp 版」可互换不是侥幸，是算术事实。
    ///
    /// ## 票面的说法与实测
    ///
    /// 票面（`.scratch/td-burnout/issues/11-java-number-single-entry.md` AC3）称
    /// 「`round4` 对 `scaled >= 2^63` 提前返回、而 `round_double` 是对 `floor(scaled+0.5)`
    /// 做 `clamp` —— **仅在 `|x| ≲ 9e14` 同值**」，即暗示 `9e14` 以上会分叉。
    /// **实测否证**（`round_double_saturation_forms_coincide_across_band` 携带的扫描 +
    /// 证据文件 §2 的独立性扫描，38 万点 0 分叉）：
    ///
    /// 1. `2^63` 在 `f64` 里**精确可表示**，而该量级的 ulp 是 `2^(63-52) = 2048`；
    /// 2. 因此 `scaled + 0.5` 在 `scaled >= 2^63` 时**被吸收**（`+0.5 ≪ ulp/2`）
    ///    ⇒ `floor(scaled + 0.5) == scaled`；
    /// 3. clamp 的上界就是 `2^63` ⇒ 饱和带内 `clamp(scaled) / 1e4 == 2^63 / 1e4`，
    ///    与提前返回版的返回值**逐位相同**；
    /// 4. 带下界同理（`-2^63` 处 `scaled + 0.5` 同样被吸收）。
    ///
    /// ⇒ 结论（写死为断言，而不是留在注释里）：**两种写法在全域等价**；
    /// 「`|x| ≲ 9e14` 同值」这个说法把等价域说小了。这里锁的是**等价**这一事实 ——
    /// 它同样是本票「删副本不算裸替换」的依据：删掉提前返回版不会改变任何输入的结果。
    ///
    /// ## 可失败性（这是本测试的判别力所在）
    ///
    /// - 把 `round_double` 的 clamp 上界换成 `2^31`（即误用 int 饱和）⇒
    ///   `9e14` / `9.3e14` 两档立刻与 oracle 分叉（`214748.36` vs `9e14`）⇒ 红；
    /// - 删掉 clamp 分支（放任 `floor(scaled+0.5)` 溢出到 `f64` 域）⇒ 巨大档位分叉 ⇒ 红；
    /// - 只保留「提前返回」而不比对 clamp 版 ⇒ 本测试证明的就不再是两种写法的等价 ⇒
    ///   恒绿（**故两版必须同时在场**）。
    #[test]
    fn round_double_saturation_forms_coincide_across_band() {
        /// 已删除的 `vehicle_api::round4` / `lane_api::round4_f64` 的**逐字算术**
        /// （`Interface/Utils.java:15-21` 的「提前返回」写法）：搬迁前的实现即本测试的
        /// **独立 oracle** —— 断言它与新入口全域同值。
        fn retired_early_return_form(x: f64) -> f64 {
            const LONG_MAX: f64 = 9_223_372_036_854_775_808.0;
            let scaled = x * 1e4;
            if scaled.is_nan() {
                return 0.0;
            }
            if scaled >= LONG_MAX {
                return LONG_MAX / 1e4;
            }
            if scaled <= -LONG_MAX {
                return -LONG_MAX / 1e4;
            }
            (scaled + 0.5).floor() / 1e4
        }

        /// 饱和上界 `2^63 / 1e4`（`x` 的阈值），写死为字面量以免与实现同源。
        const SATURATION: f64 = 9.223_372_036_854_776e14;

        // ① 饱和阈值两侧的**写死真值**（不经过 oracle，直接对 Java 语义）
        assert_eq!(round_double(9e14, 4), 9e14, "阈值内：long 不饱和，原值保留");
        assert_eq!(
            round_double(9.3e14, 4),
            SATURATION,
            "阈值外：饱和到 Long.MAX_VALUE/1e4（探针实测同点，`probe-orig.md` §TD-30）"
        );
        assert_eq!(round_double(1e308, 4), SATURATION, "极大有限值同样饱和");
        assert_eq!(round_double(f64::INFINITY, 4), SATURATION, "+∞ ⇒ 饱和（Math.round 规范）");
        assert_eq!(round_double(f64::NEG_INFINITY, 4), -SATURATION, "-∞ ⇒ 负侧饱和");
        assert_eq!(round_double(f64::NAN, 4), 0.0, "NaN ⇒ Math.round 规范值 0");
        // 判别：这**不是** int 饱和（若误用 round_float，9e14 会落到 214748.36）
        assert_ne!(
            round_double(9e14, 4),
            214_748.36,
            "long 与 int 的饱和带在这里分家（差 10 个数量级）"
        );

        // ② 全域等价：oracle（提前返回版）== 新入口（clamp 版）—— 含阈值内部/边界/外部
        let mut cases: Vec<f64> = vec![
            0.0,
            -0.0,
            1.0,
            -1.0,
            1e9,
            -1e9,
            104.6015,
            -0.03125,
            9e14,
            -9e14,
            9.3e14,
            -9.3e14,
            SATURATION,
            -SATURATION,
            1e308,
            -1e308,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
        ];
        // 阈值附近逐 ulp 走一遍（`2^63/1e4` 上下各 512 个 ulp）：这是票据声称的「差异带」
        for k in -512..=512 {
            let base = SATURATION;
            let step = f64::from(k) * (base / 1e4).abs().max(1.0) * 1e-9;
            cases.push(base + step);
            cases.push(-base - step);
        }
        // 量级扫描：每档 4 个基数，覆盖 `1e-8 .. 1e308`
        let mut mag = 1e-8_f64;
        while mag < 1e308 {
            for base in [1.0_f64, 9.22, 2.0, 1.000_000_1] {
                let v = base * mag;
                if v.is_finite() {
                    cases.push(v);
                    cases.push(-v);
                }
            }
            mag *= 10.0;
        }
        for x in cases {
            let want = retired_early_return_form(x);
            let got = round_double(x, 4);
            assert_eq!(
                got, want,
                "x={x}：两种写法必须逐位同值（got={got}, retired={want}）\
                 —— 分叉说明饱和语义被改动"
            );
        }
    }

    // ============ float_text：`Float.toString` 文本 ============

    /// AC2/AC4：`float_text` 是 Java `Float.toString()` 形态 —— 整数值必须带 `.0`，
    /// 其余按 `f32` 最短往返串。
    ///
    /// 本测试自 `road_api::f32_text_keeps_java_float_to_string_shape` **迁入**
    /// `proto_util`（T-801-02），本票（TD-53）随实现再迁入本模块。期望值全是
    /// **写死的字面量**，来源两路：① 既有协议语料（`vehicleAverageSpeed:-1.0`、
    /// 时间键 `"9.0"`、`20.3`、O4 实测的 `214748.36`）；② T-801 原版在线探针
    /// （`CONSENSUS.md` F2 的轨迹首行：`simTime=11.0`、`speed=28.828125`）。
    ///
    /// 可失败性（突变 ①）：删掉「整值补 `.0`」⇒ `11.0` / `9.0` / `-1.0` 三条必红。
    #[test]
    fn float_text_keeps_java_float_to_string_shape() {
        for (raw, want) in [
            // 整值必须带 `.0`（Java 与 Rust `Display` 的**唯一**分歧点）
            (-1.0_f32, "-1.0"),
            (9.0, "9.0"),
            (0.0, "0.0"),
            (11.0, "11.0"),
            // 非整值：f32 最短往返串原样
            (11.2, "11.2"),
            (20.3, "20.3"),
            (28.57, "28.57"),
            // F2 实测的轨迹 `speed` 列（f32 精确数：28 + 53/64）
            (28.828125, "28.828125"),
            // O4 实测：int 饱和后的 f32 值 214748.359375 的 toString
            (214_748.359_375, "214748.36"),
        ] {
            assert_eq!(float_text(raw), want, "float_text({raw})");
        }

        // 非有限值：Java 的 `NaN` / `Infinity` / `-Infinity`（**不是** Rust 的 `inf`），
        // 且不带 `.0` 尾巴。本组断言的判别力经突变实测：删掉 `special_text` 分支 ⇒
        // 本测试与 `crate::proto_util` 的 `java_number_text_non_finite_forms` 同时变红
        // （`format!("{}", f32::INFINITY)` 给 `inf`）。
        for (raw, want) in [
            (f32::NAN, "NaN"),
            (f32::INFINITY, "Infinity"),
            (f32::NEG_INFINITY, "-Infinity"),
        ] {
            let text = float_text(raw);
            assert_eq!(text, want, "float_text({raw})");
            assert!(!text.contains("inf"), "{text} 不得含 Rust 专有的 `inf`");
            assert!(!text.ends_with(".0"), "{text} 不得带 `.0` 尾巴");
        }
    }
}
