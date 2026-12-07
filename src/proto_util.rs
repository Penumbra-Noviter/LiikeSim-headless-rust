//! TD-51 迁移进度：下表 helper 已全部与其首个消费者同票落地。**T-801-09a 起**
//! `fail_with` / `string_list` / `java_list`（两型）/ `请求失败：` 常量在 `src/` 下**只剩本模块
//! 这一处定义**：`lane_api` / `road_api` / `vehicle_api` 的私有副本已删，四族 `mod prefix`
//! 的 `REQUEST` 副本已改为 `pub use`。
//!
//! **T-801-09b 起 `int_param` 也收敛到本模块**（另一件是 `java_int_value` 升格为公开入口，
//! 见 TD-82）：`lane_api` / `road_api` / `signal_api` / `vehicle_api` 四份私有副本已删。
//! 该票**同时把接受面按 TD-79 收窄到 `|v| < 1e7`**（原版 `Integer.parseInt` 的真实面，
//! 真 JRE 1.8.0_421 实测背书）——这是全票**唯一**改变协议面的地方。
//!
//! 仍待迁的只有 `int_list`（4 份）。**它在 09b 裁决后仍不合并**，理由已变：
//! 不是「语义未裁决」，而是**两份都不是错的、且合并会改协议面**——
//! 原版三处 `getMultiple*Info` 全是 `((Number)x).intValue()`（饱和面，与
//! [`java_int_value`] 一致），而 `road`/`signal` 的「拒绝面」是**偏离 Java 的那一侧**；
//! 把它们并进 [`int_list`] 会把 `edgeIdList` / `trafficLightIdList` 的接受面
//! 从「拒绝 `1e300`/`1.5`」放宽成「饱和/截断」，超出本票「唯一允许变化的协议面」授权。
//! ⇒ 该偏离由后续票单独裁决，本模块**不要**顺手合并。
//! 复核进度一律用 TD-51 展开段末列出的那六条**带左括号**的判据命令
//! （此处不重复写出它们：注释里出现判据字面量会给命令本身制造假阳性）。
//!
//! **T-801-11（TD-53）起舍入两套 + float 文本搬出本模块**：`round_float` / `round_double` /
//! `java_float_text` 的**函数体逐字搬到 [`crate::java_number`]**，本模块保留三个**同名再导出**
//! （`pub use`，不是副本）—— 本票文件范围不含 `detector_api` / `obstacle_api` / `people_api` /
//! `result`，那些调用点因此零改动。**定义只有一份**；新调用一律直接
//! `use crate::java_number::…`。
//!
//! **本模块现 9 个 `pub fn`（+ 3 个 `pub use` 再导出），下表即全量清单**
//! （`git grep -c '^pub fn ' -- src/proto_util.rs` ⇒ 9）；
//! 每个 helper 都与它的首个消费者同票落地（`spec.md` §8.5「每个 helper 与它的首个消费者同票落地」）：
//!
//! | helper | 首个消费者 | 落地票 |
//! |---|---|---|
//! | [`java_list`] | `detector_api::get_data_capture_id_list` | T-413 |
//! | [`int_param`] / [`string_list`] / [`fail_with`] | `detector_api::get_single_data_capture_info` | T-414 |
//! | `int_list` | `detector_api` 的 `getMultipleDataCapturesInfo` | T-415 |
//! | [`finite_f32_param`] | `people_api::add_people_xy` 的 `x`/`y`/`z`/`angle`（`obstacle_api::add_obstacle` 的私有副本同时迁入） | T-601b1 |
//! | [`java_double_text`] | `vehicle_api::coord_error`（原 `java_double`，私有副本同票删除） | T-801-02 |
//! | [`java_string_list`] | `lane_api::get_lane_id_list`（原 `java_list(&[String])`）/ `vehicle_api` 三条 id 列表，三份私有副本同票删除 | T-801-09a |
//! | [`java_int_value`] | `proto_util::int_list` 的元素转换（原私有 `java_number_int_value`）；`nmv_api::int_value` 收成薄包装 | T-801-09b |
//!
//! 再导出（**不是** `pub fn`，不入上表计数，定义在 `java_number`）：
//! `round_float`（原 T-414 落地）/ `round_double`（原 T-501b 落地）/
//! `java_float_text`（原 T-801-02 落地）—— 三者随 TD-53 迁出。
//!
//! 另有 `pub const` [`REQUEST`]（`请求失败：`）—— **不是** `pub fn`，不入上表计数：
//! T-801-09a 起四族 `mod prefix` 的 4 份副本改为 `pub use crate::proto_util::REQUEST`。
//!
//! **为什么不一次落全**：任何 helper 若先于它的消费者落地，它就是 `dead_code`，
//! 直接破 `^warning: ≤ 18`（当前基线 16），而 `#[allow(dead_code)]` 在
//! `proto_util` 上**不属 D1 授权**（D1 只限 `main.rs` 的那 1 处）。
//! ⇒ 每个 helper 必须与首个消费者同票落地。

use serde_json::Value;

/// Java `ArrayList.toString()` 文本：`[1, 2]` —— 逗号 + **一个空格**、元素**无引号**；
/// 空列表为 `[]`。
///
/// 源码依据：原版 `getDataCaptureIdList` 直接把 `new ArrayList<>(keySet())` 交给
/// socket 层输出（`…/Interface/ValueRetrieval/Impl/DataCaptureRetrieval.java:75-78`），
/// 客户端拿到的是 Java `AbstractCollection.toString()` 的文本，**不是** JSON 序列化结果。
///
/// **元素是整数时该文本恰好也是合法 JSON**（`[1, 2]` 与 Python `json.dumps([1, 2])`
/// 逐字相同），所以「不能是 JSON」这条判据只在**字符串**列表上成立
/// （`tools/proto_smoke.py:679` 的 `_check_java_list` 校验的是**整值**响应：
/// `^\[.*\]$` 且不含引号，并且**只在非空时**要求 `json.loads` 失败 ——
/// 该附加判据只有字符串元素能满足，整数元素的 `[1, 2]` 会被 `json.loads` 吃掉）。
/// 对整数列表有判据力的是：**不带引号**、逗号后恰好一个空格、空表就是 `[]`
/// （见本模块的 `java_list_matches_java_arraylist_to_string`）。
pub fn java_list(ids: &[i32]) -> String {
    let items: Vec<String> = ids.iter().map(|v| v.to_string()).collect();
    format!("[{}]", items.join(", "))
}

/// Java `List.toString()` 文本的**字符串元素**形态：`[a, b]` —— 逗号 + **一个空格**、
/// 元素**无引号**；空列表为 `[]`。
///
/// ## 为什么是独立具名入口（不是 `java_list` 的重载）
///
/// Rust **没有同名不同参的重载**，而这两型在语义上是两个东西：
///
/// | 入口 | 元素类型 | 谁在用 | 判据性质 |
/// |---|---|---|---|
/// | [`java_list`] | `&[i32]` | 边/车道/检测点 id 列表 | 整数文本，**恰好也是合法 JSON** |
/// | `java_string_list` | `&[String]` | 车牌式裸 token（`EXT_A`）/ 前推点子列表 | **必须**让 `json.loads` 失败 |
///
/// 两者的**共同契约**只有三条（无引号 / 逗号后恰好一个空格 / 空表 `[]`），
/// 实现恰好都是 `format!("[{}]", items.join(", "))`。合并成一个泛型入口虽可行，
/// 但那会让「元素是否加引号」这件事从**函数名**退化成运行时类型魔法
/// （`String` 元素若走 `Display` 会得到与整数同形的串，一旦有人给 `String` 元素
/// 包了引号就静默改变协议）。具名分离让「哪一型该出现在哪条命令上」是一眼可读的事实。
///
/// ## 契约（与 [`java_list`] 同）
///
/// 训练端 `interface_socket` 用 `strip("[]").split(",")` 解析这类响应，**带引号即错**。
/// 形态必须**显式拼**：旧实现用 `format!("{:?}", items)`（Rust `Debug`）在本例上恰好同形，
/// 那是巧合而不是契约（`road_api` 的 AC4）。
///
/// ## 迁移来源（T-801-09a，TD-51 第二阶段）
///
/// 原为 **2 份逐字副本**：`lane_api::java_list`（`:148`）与 `vehicle_api::java_list`
/// （`:1115`），两份函数体逐 token 完全相同（`format!("[{}]", items.join(", "))`）。
/// 两份已删，调用点改 `java_string_list`。协议面零漂移（既有测试一字不改全绿即证）。
///
/// # 例
///
/// ```text
/// java_string_list(&[])                      ⇒  "[]"
/// java_string_list(&["EXT".into(), "A".into()])  ⇒  "[EXT, A]"   ← 无引号
/// ```
pub fn java_string_list(items: &[String]) -> String {
    format!("[{}]", items.join(", "))
}

// ---------------------------------------------------------------- 参数与序列化小工具（T-414）

/// **参数解析失败**的协议前缀：`请求失败：`（**全角**冒号，不带族前缀）。
///
/// 契约三处同句（`spec.md` §3.2 第 3 行 · `CONSENSUS.md` §1.2 / §7 G6 ·
/// `PROJECT_REFERENCE.md` §4 #22 用户裁决 D3）：缺必填键 / 键值不可转 ⇒
/// `请求失败：<键名>不是数字类型`。与 `server.rs` 的兜底 `请求失败：未实现 <func>`
/// 同前缀（同一句法、不同正文）—— 两处**同前缀不同源**是既有事实，本常量只是把
/// 四族的**副本**收敛成一处，不合并 `server.rs` 那一处（它不带族、归封帧层所有）。
///
/// **为什么是 `pub const` 而不是函数**：它是纯文本契约，没有逻辑；`fail_with` 负责拼装。
/// 全角冒号是契约的一部分（半角会静默改协议文本，`vehicle_api` 的
/// `protocol_prefixes_are_locked_verbatim` 对族前缀锁了同一性质）。
///
/// ## 迁移来源（T-801-09a，TD-51 第二阶段）
///
/// 本常量原为 **4 份逐字副本**，分别在 `detector_api` / `obstacle_api` / `people_api` /
/// `nmv_api` 各自的 `mod prefix` 里。现四族统一改为
/// `pub use crate::proto_util::REQUEST;`（仍在各自的 `mod prefix` 内，故调用点
/// `prefix::REQUEST` **一字不改**）。协议面**零漂移**：四条串逐字相同，本次是纯搬移。
///
/// 每新增一个协议族都要再复制一份的历史到此结束 —— 新族只需 `pub use`。
///
/// 拼装例（`text` 围栏而非 `rust`：本仓 `src/` 零 doctest，加一条会改 `cargo test` 的
/// 目标计数，而本票的硬门是测试数 +0）：
///
/// ```text
/// fail_with(REQUEST, "edgeId不是数字类型")  ⇒  "请求失败：edgeId不是数字类型"
/// ```
pub const REQUEST: &str = "请求失败：";

/// 命令失败串的唯一构造点：`{前缀}{正文}`（不加分隔符、不做消毒）。
///
/// T-801-09a 起本函数是 `src/` 下**唯一实现**：`lane_api::fail_with`（`:109`）与
/// `vehicle_api::fail_with`（`:400`）两份逐字副本已删除，两族改
/// `use crate::proto_util::fail_with`。
///
/// **不做 `\r`/`\n` 消毒**是有意的：封帧层（`server::frame_response`）负责把响应压成
/// 一行，本层若也消毒就会造成两处职责重叠、且与既有 4 族不一致。
pub fn fail_with(prefix: &str, body: impl std::fmt::Display) -> String {
    format!("{prefix}{body}")
}

/// `Double.toString` 切科学计数法的量级门槛 —— **`int_param` 的真接受面**。
///
/// 不是 `i32` 范围：`2147483647` 本身完全在 `i32` 内，但它的 Java 文本是
/// `"2.147483647E9"`，`Integer.parseInt` 在**数值溢出之前**就已因形态失败。
/// 见 [`int_param`] 的机理说明与 `int_param_accepts_only_below_1e7_like_java_parse_int`。
const JAVA_DOUBLE_PLAIN_TEXT_LIMIT: f64 = 10_000_000.0; // 1e7

/// 取一个 `i32` 参数，语义**逐条对齐**原版 `Integer.parseInt(x.toString().replaceAll("\\.0*$",""))`：
/// `2.0` ⇒ `2`；`2.5` / 非有限 / **`|v| >= 1e7`** / 非数字 / 缺失 ⇒ `Err("{key}不是数字类型")`。
///
/// ## 上界是 `|v| < 1e7`，不是 `|v| <= i32::MAX`（TD-79 收窄）
///
/// 原版 `x` 是 `Map<String,Object>` 里的值（`ClientRequest` 用
/// `TypeToken<Map<String,Object>>` 反序列化 ⇒ JSON 数字**恒为 `Double`**），文本由
/// `Double.toString` 决定，它在 **`|v| >= 1e7`** 切科学计数法；`replaceAll("\\.0*$","")`
/// **不动** `"1.0E7"`（`.0` 后面还跟着 `E7`）⇒ `parseInt` 抛。真 JRE 1.8.0_421 实测：
///
/// | 值 | `Double.toString` | `parseInt` |
/// |---|---|---|
/// | `9999999` | `"9999999.0"` | 通过 |
/// | `10000000` | `"1.0E7"` | **抛** |
/// | `-10000000` | `"-1.0E7"` | **抛** |
/// | `2147483647` | `"2.147483647E9"` | **抛**（不是 i32 溢出） |
/// | `-2147483648` | `"-2.147483648E9"` | **抛** |
///
/// `ClientRequest.java` 的 30 处 `Integer.parseInt` 无例外，5 族（`detector`/`lane`/`road`/
/// `signal`/`vehicle`）的同类键全在这条面上 ⇒ 本函数的收窄对它们一致生效，不是为某一族特设。
/// `peopleTypeId`（`ClientRequest.java:1685`）同面，故 `people_api` 的窄修可收回本臂。
///
/// ## 判据形态
///
/// 整数形态（`Value::as_i64` 成功）与浮点形态**必须同结论** —— 旧实现两侧都错
/// （整数形态走 `i32::try_from` 放行 `2147483647`、浮点形态走 `abs() <= i32::MAX` 也放行）。
/// 原版两种 JSON 形态经 Gson 后都是 `Double`，不存在第二条路。故这里把整数形态也先
/// 归一到 `f64` 再判界，判据只有一条。
///
/// `i32` 范围检查仍然**保留**（`|v| < 1e7` 已在 `i32` 内，但显式写出是为了在将来门槛
/// 变动时不静默失守）。
pub fn int_param(params: &Value, key: &str) -> Result<i32, String> {
    let err = || format!("{key}不是数字类型");
    let Some(v) = params.get(key) else { return Err(err()) };
    // 整数形态与浮点形态归一到同一个 f64 判据：Gson 两侧都是 `Double`，无第二条接受路径。
    let Some(f) = v.as_f64() else { return Err(err()) };
    if !f.is_finite() || f.fract() != 0.0 {
        return Err(err());
    }
    // `Double.toString` 在 |v| >= 1e7 切科学计数法 ⇒ 原版 parseInt 在数值溢出前就已失败
    if f.abs() >= JAVA_DOUBLE_PLAIN_TEXT_LIMIT {
        return Err(err());
    }
    // 防御：门槛若将来放宽，仍不得静默 `as` 截断
    if f < f64::from(i32::MIN) || f > f64::from(i32::MAX) {
        return Err(err());
    }
    Ok(f as i32)
}

/// 取一个**有限 JSON 数字**参数并 `as f32 as f64` 窄化；否则 `Err("{key}不是数字类型")`。
///
/// 接受面的四条边界（`CONSENSUS.md` §1.2 / §3.4 + 用户裁决 D3 的项目口径）：
///
/// | 输入 | 结果 | 理由 |
/// |---|---|---|
/// | 有限 `Number`，且 `as f32` 仍有限 | 窄化后接受 | 复刻原版 `Float.parseFloat` 后形参是 `float` 的窄化（`ClientRequest:1663` / `:1686-1689`） |
/// | 缺失 / 字符串 / 字符串数字 `"22.5"` / `null` / 数组 / 对象 / 布尔 | `Err` | 只接受 JSON 数字（与 `vehicle_api::coord_param`、`lane_api::set_lane_speed_limit` 同口径） |
/// | `NaN` / `±∞` | `Err` | **防御性 / 参数 JSON 路径结构不可达** —— 拦截发生在入口值那条 `!is_finite`，见下节；`NaN`/`∞` 进状态后 Gson 序列化会抛（不可复刻） |
/// | **超 f32 范围**（如 `1e300`，是有限 `Number`） | `Err` | **真正的拦截点**在窄化后那条 `!is_finite` —— 窄化后成 `±∞`，必须在此拒，不得静默存 `inf` |
///
/// ## 两条 `!is_finite` 的分工（**别往错的那条加断言**）
///
/// - **入口值那条（`if !value.is_finite()`）是防御分支，从协议路径结构不可达**：
///   `Value::as_f64` 只对 `Value::Number` 成功，而 `serde_json::Number` **无法表示非有限值**
///   （`Number::from_f64` 对 `NaN`/`±∞` 返回 `None`；`json!(f64::NAN)` 到本层已是 `null`）。
///   `NaN`/`±∞` 被挡在这里靠的是**结构**（它们根本进不了 `Value::Number`），不是这个判断。
/// - **窄化后那条（`if !narrowed.is_finite()`）才是真正的拦截点**：`1e300` 是**有限**
///   `Value::Number`，能过前一条，但 `as f32` 溢出成 `±∞` ⇒ 必须在此拒。判据力全在这一条
///   （`obstacle_api` / `people_api` 的 `1e300` 用例都靠它）。
///
/// ⚠ **判别样本必须是 `1e300`**：不要改用「指数 999」那种超 f64 范围的写法 —— 那个量级
/// 在 `serde_json::from_str` 层就 `Err(NumberOutOfRange)`（本仓 `serde_json` 1.0.154 的
/// `de.rs`：`f64_from_parts` 一判出 `is_infinite` 即报错），测的是 JSON 解析器、
/// 对本函数**零判据力**（`1e300` 则是合法 `Number`，能一路走到窄化后那条判断）。
///
/// ## ⚠ 它**不做舍入**，也不是 [`round_float`]
///
/// 本函数只做一次 `as f32 as f64`（**窄化**：换成 f32 能表示的最近值），不乘 `10^4`、
/// 不做 `Math.round`。判别点 `x = 1000000.05 ⇒ 1000000.0625`：
/// 该量级 f32 的间距是 `2^-4 = 0.0625`，最近可表示值就是 `1000000.0625`；
/// 若漏掉 `as f32` 会得原值 `1000000.05`，若误用 [`round_float`] 会得 `1000000.0625`
/// 但**量级一大就散**（`1e9` 的 `round_float` 是 `214748.36`，见
/// `round_double_is_not_round_float`）。判别对由 `finite_f32_param_narrows_at_1e6` 钉住。
///
/// **`as f32 as f64` 不可省**：不窄化时坐标的第 4 位小数分歧率实测 10.06%（`_narrowcheck.py`），
/// 而既有大量实测样本（`100.0`/`200.0`/`-12.5`/`34.25`）都是 f32-精确数 ⇒ 黄金语料
/// 对它**零判别力**（`CONSENSUS.md` §7.1 探针 P8 专为大坐标而设）。
///
/// 首个消费者是 `people_api::add_people_xy`（T-601b1）；同票把 `obstacle_api` 的私有副本
/// 迁到这里（**零行为变化**：既有 obstacle 测试一字不改全绿即证，`CONSENSUS.md` §3.4）。
pub fn finite_f32_param(params: &Value, key: &str) -> Result<f64, String> {
    let err = || format!("{key}不是数字类型");
    // `as_f64` 只对 `Value::Number` 成功 ⇒ 字符串/布尔/null/数组/对象一律到这里就 Err。
    let Some(value) = params.get(key).and_then(Value::as_f64) else {
        return Err(err());
    };
    if !value.is_finite() {
        return Err(err());
    }
    let narrowed = value as f32;
    // 超 f32 范围会窄化成 ±∞：那不是「原版 float 能表示的数」，按类型错误拒
    if !narrowed.is_finite() {
        return Err(err());
    }
    Ok(f64::from(narrowed))
}

/// 取参数里的字符串列表（`attributes`）：
/// `Err` 是原版内层消息（`{key}不是列表类型` / `{key}中包含非字符串类型`）。
///
/// **两段校验都在**：先「是不是数组」、再把**全部**元素预检为字符串
/// ——后者正是 `DataCaptureRetrieval.getSingleDataCaptureInfo:89` 的
/// `attributeRaw.stream().allMatch(String.class::isInstance)`，它发生在**遍历之前**
/// （所以非字符串类型的报错先于任何属性求值，AC1③ 的命门）。
///
/// T-801-09a 起本函数是 `src/` 下**唯一实现**：`lane_api::string_list`（`:340`）与
/// `vehicle_api::string_list`（`:299`）两份逐字副本已删除，两族改
/// `use crate::proto_util::string_list`。协议面零漂移（两条内层串与两段校验顺序均未变）。
///
/// ⚠ 与 [`java_string_list`] 不是一回事：那个是**输出**装配（`Vec<String>` → Java 文本），
/// 这个是**输入**解析（JSON `Value` → `Vec<String>`）。名字相近，方向相反。
pub fn string_list(params: &Value, key: &str) -> Result<Vec<String>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{key}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match item.as_str() {
            Some(s) => out.push(s.to_string()),
            None => return Err(format!("{key}中包含非字符串类型")),
        }
    }
    Ok(out)
}

/// 取参数里的**数字**列表（`dataCaptureIdList`）：
/// `Err` 是原版内层消息（`{key}不是列表类型` / `{key}中包含非数字类型`）。
///
/// 与 [`string_list`] 同构，但第二段判据换成 `Number`：
/// `DataCaptureRetrieval.getMultipleDataCapturesInfo:126` 的
/// `dataCaptureIdsRaw.stream().allMatch(Number.class::isInstance)`（同样在遍历之前）。
///
/// **元素转换走 `((Number) x).intValue()`**（`:131`），与 [`int_param`] 的「整值浮点才接受」
/// 不同：`intValue()` 是**截断向零**（`7.5 ⇒ 7`、`-7.9 ⇒ -7`），
/// `NaN ⇒ 0`，超界饱和到 `i32` 极值。这个差别是源码事实（两个不同的原版入口），
/// 不是笔误：`[7.0, 8.0]` 因此输出 `[7, 8]`（MC5），而不是回显 `[7.0, 8.0]`。
pub fn int_list(params: &Value, key: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{key}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match java_int_value(item) {
            Some(v) => out.push(v),
            None => return Err(format!("{key}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// Java `((Number) x).intValue()` 的**唯一实现**（TD-82 升格为公开入口）：
/// 非 `Number` ⇒ `None`；`Number` ⇒ **向零截断**并**饱和**到 `i32` 极值。
///
/// ## 与 [`int_param`] 的区别是源码事实，不是笔误
///
/// | | [`java_int_value`] | [`int_param`] |
/// |---|---|---|
/// | 原版入口 | `((Number) x).intValue()`（`DataCaptureRetrieval:131` / `EdgeValueRetrieval:254` / `TrafficLightsValueRetrieval:132`） | `Integer.parseInt(x.toString().replaceAll("\\.0*$",""))` |
/// | `7.5` | `7`（向零截断） | `Err`（文本 `"7.5"` 抛） |
/// | `1e300` | `i32::MAX`（饱和） | `Err`（文本 `"1e+300"` 抛） |
/// | `2147483647` | `i32::MAX` | `Err`（`"2.147483647E9"` 抛） |
///
/// 两个原版入口不同 ⇒ 两个 Rust 入口必须不同。**不要**「统一简化」成一者。
///
/// ## 语义来源（Java 规范，非本实现发明）
///
/// `Number.intValue()` 在 `Double` 上的实现是 `(int) doubleValue()`；JLS §5.1.3 的
/// `double → int` 窄化规定：向零截断、`NaN ⇒ 0`、超范围饱和到 `Integer.MIN/MAX_VALUE`。
/// 整数形态走 `i64` 分支再 clamp —— 与「先转 `f64` 再截断」在 `|v| > 2^53` 上数值不同
/// （`f64` 损失低位），但**饱和结论一致**，而饱和后的值才是本函数的输出（`i32`），
/// 故两条路径在所有输入上输出相同。保留 `i64` 分支是为了不做无谓的精度损失。
///
/// ## `NaN ⇒ 0` 分支结构上不可达（如实注记，不造假样本）
///
/// `f.is_nan()` 那条永远不会命中：本函数只接受 `&Value`，而 `serde_json::Number`
/// **无法表示非有限值**（`Number::from_f64(NaN)` 返回 `None`，`json!(f64::NAN)` 到本层
/// 已是 `null` ⇒ 走 `as_f64() == None` ⇒ `None`，不是 `Some(0)`）。
/// 该分支保留为对 Java 语义的**完整记录**（`(int)NaN == 0` 是规范值），
/// 但**没有测试覆盖它、也不应该为它编造样本**——能给 `&Value` 的"NaN 样本"只可能是
/// `Value::Null` 或字符串，而它们按 Java 也不是 `Number`。
///
/// ## 消费者
///
/// [`int_list`]（检测器族 `dataCaptureIdList`）与 `nmv_api::int_value` 的算术核心
/// （后者在本票收成薄包装，只保留它自己的参数层语义：缺失/null/错误串）。
pub fn java_int_value(v: &Value) -> Option<i32> {
    if let Some(i) = v.as_i64() {
        return Some(i.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32);
    }
    if let Some(f) = v.as_f64() {
        // Java 的 `(int)` 窄化：NaN ⇒ 0，超界饱和到 Integer.MIN/MAX_VALUE
        if f.is_nan() {
            return Some(0);
        }
        return Some(f.trunc().clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32);
    }
    // 字符串 / 布尔 / null / 对象 / 数组都不是 `Number`
    None
}

// ---------------------------------------------------------------- Java 数值语义（TD-53 收口）

// 舍入两套的**唯一实现处是 [`crate::java_number`]**（TD-53）：
// - [`crate::java_number::round_float`] = `Utils.roundFloat`（f32 算术 + **int** 饱和 +
//   f32 文本收敛）—— 本模块原 `round_float` 的函数体**逐字搬迁**；
// - [`crate::java_number::round_double`] = `Utils.roundDouble`（f64 算术 + **long** 饱和）
//   —— 本模块原 `round_double` 的函数体**逐字搬迁**。
//
// 两者**不可互换**：`1e9` 上差 4 个数量级（`1000000000.0` vs `214748.36`），判别对见
// `java_number::tests::round_double_is_not_round_float`。
//
// 下面三个 `pub use` 是**同名再导出**，不是副本：本票（TD-53）的文件范围不含
// `detector_api` / `obstacle_api` / `people_api` / `result`，那些调用点原样不动。
// **定义只有一份**，判据：`git grep -c '^pub fn round_float\|^pub fn round_double' -- src`
// ⇒ 各 1（都在 `java_number.rs`）。新调用一律直接 `use crate::java_number::…`，
// **不要在这里加第 4 个名字**。
pub use crate::java_number::{round_double, round_float};
/// `f32` 的 Java `Float.toString()` 文本（历史名；定义处 = [`crate::java_number::float_text`]）。
pub use crate::java_number::float_text as java_float_text;

// ---------------------------------------------------------------- Java 数值文本（T-801-02）

// 非有限值文本（`NaN` / `Infinity` / `-Infinity`）的唯一实现是
// [`crate::java_number::special_text`]（TD-53 迁出）：本模块原 `java_special_text` 已删除，
// 下面的 [`java_double_text`] 直接调那一份 —— **不得**再写第 2 份
// （「float 侧写 `Infinity`、double 侧写 `inf`」这类分叉正是它防的东西）。
//
// `f32` 的 `Float.toString` 入口（`java_float_text`）同样已随 TD-53 迁入
// [`crate::java_number::float_text`]（本模块保留同名再导出，见上）：语义表、
// 已知差异（`|v| >= 1e7` 或 `|v| < 1e-3` 起 Java 切科学计数法、本仓恒定点）与
// 非有限值的**可达性登记**都记在那一处的表头上，此处不复制。

/// `f64` 的 Java `Double.toString()` 文本（**常规量级**）：最短可回读表示，整数值带 `.0`。
///
/// 本函数是**全库唯一的 double 文本入口**（T-801-02 升格）：原 `vehicle_api::java_double`
/// 私有副本已删除并改为调用本函数；结果文件（T-801-04/05 的 `x` / `y` / `radian`）也走这里，
/// **不得**再写出第 4 份副本（TD-51/53/82 同族债）。
///
/// ## 语义
///
/// | 输入 | 本函数 | Java `Double.toString` |
/// |---|---|---|
/// | `0.0` | `0.0` | `0.0` |
/// | `-0.0` | `-0.0` | `-0.0` |
/// | `1980.045829831799` | `1980.045829831799` | `1980.045829831799` |
/// | `-0.004922772450190918` | `-0.004922772450190918` | `-0.004922772450190918` |
/// | `1e20` | `1e20` | `1.0E20` ⚠ |
/// | `1e-7` | `1e-7` | `1.0E-7` ⚠ |
///
/// ## 已知差异（**不复刻**：`spec.md` §4.5 / §6 第 8 条 / U6）
///
/// 1. **科学计数法形态与阈值都不一致**：Java 的指数段恒写 `E` 且尾数带小数点
///    （`1.0E20` / `1.0E-7`），本实现沿用 Rust `Debug` 的形态（`1e20` / `1e-7`）。
///    两侧的**切换阈值**也不同（本票用 rustc 1.97.1 的 `Debug` 实测）：
///
///    | 量级 | Java `Double.toString` | 本函数 |
///    |---|---|---|
///    | `|v| < 1e-4` | 指数（`1.0E-5`） | 指数（`1e-5`）⇒ 形态差 |
///    | `1e-4 <= |v| < 1e-3` | 指数（`4.2E-4`） | **定点**（`0.00042`） |
///    | `1e-3 <= |v| < 1e7` | 定点 | 定点（一致） |
///    | `1e7 <= |v| < 1e16` | 指数（`1.0E7`） | **定点**（`10000000.0`） |
///    | `|v| >= 1e16` | 指数（`1.0E16`） | 指数（`1e16`）⇒ 形态差 |
///
///    本仓调用点的值域不进入任何不一致带（坐标量级 1e3、`radian` 量级 1e-3–1e0、`simTime`
///    ≤ 3700）。**给 T-801-04/05 的提醒**：轨迹的 `radian` 若出现 `< 1e-4`（近乎轴向的路段段），
///    两侧就会分叉 —— 属 `spec.md` §6 第 8 条已登记差异，不要在结果票里临时打补丁。
///    与 [`java_float_text`] 的差异也要记一笔：float 入口用 `Display`（**恒定点**），
///    double 入口用 `Debug`（极端量级出指数）—— 这是两处既有实现的原样差别，
///    T-801-02 是纯搬迁，**不**在本票统一（统一会改变 double 入口的输出文本 = 非零行为变化）。
/// 2. **不做 `replaceAll`**：同 [`java_float_text`] 第 2 条 —— `.0` 是契约的一部分，
///    调用方不得再跑 `Integer.parseInt(..replaceAll("\\.0*$", ""))` 那条整数路径。
///
/// ## 非有限值
///
/// `NaN` / `Infinity` / `-Infinity`（与 [`crate::geom::java_float`] 的非有限值形态一致），
/// 不带 `.0` 尾巴。
///
/// **可达性按调用点分别登记**（T-801-11 订正：旧版写「本入口的 double 值全部来自 JSON
/// 参数」—— 事实错误，本入口的**两条**消费路径只有一条走 JSON）：
/// 1. **协议面** —— `vehicle_api::coord_error`（`坐标[x,y,z]不在路网上`）的 x/y/z 由
///    `coord_param` 从 JSON 数字读出，而 `serde_json::Number` 无法表示非有限值
///    （`1e400` 在反序列化层即被拒）⇒ 该路径不可达。
/// 2. **结果文件面** —— `crate::result::trajectory_csv_text` 的 `x` / `y` / `z` / `radian`
///    来自 `Vehicle::x_y()`（路网几何插值 / 后退外推）与
///    `geom::segment_longitudinal_radian`，既**不是** JSON 参数、也**不**经过
///    [`crate::java_number::round_float`] ⇒ 本入口在这条路径上是**真实出口**，
///    不再是「防畸形输出」的死分支。
///    非有限值到底会不会出现取决于路网几何与仿真的数值域 —— 本注释**不**声称它不会发生
///    （要这么声称得先有实测，T-801-11 没做这个实验）。
pub fn java_double_text(x: f64) -> String {
    if let Some(special) = crate::java_number::special_text(x) {
        return special.to_string();
    }
    // `Debug` 与 Java 一致的两点：最短往返、整数值带 `.0`（`Display` 会丢掉 `.0`）。
    format!("{x:?}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// 验收 6（AC6）：`java_list` 的三组**字面量逐字**契约。
    ///
    /// 期望值取自协议契约文本（Java `ArrayList.toString()`），**不是**实现重算：
    /// 空表 `[]`、单元素 `[1]`、两元素 `[1, 2]`（逗号 + **一个**空格、**无引号**）。
    /// 可失败性：返回 JSON 序列化形态（`["1", "2"]`、`[1,2]` 无空格）⇒ 红。
    #[test]
    fn java_list_matches_java_arraylist_to_string() {
        assert_eq!(java_list(&[]), "[]", "空列表必须是两个方括号");
        assert_eq!(java_list(&[1]), "[1]", "单元素无分隔符");
        assert_eq!(java_list(&[1, 2]), "[1, 2]", "逗号 + 恰好一个空格");
        assert_eq!(
            java_list(&[7, 8, 9]),
            "[7, 8, 9]",
            "AC1 的三点构型必须逐字如此"
        );

        // 无引号：这是「Java List 文本 vs JSON 字符串数组」的**判别点**。
        for case in [vec![1, 2], vec![], vec![-1, i32::MAX, i32::MIN]] {
            let s = java_list(&case);
            assert!(
                !s.contains('"'),
                "{s} 不得含引号（含引号即变成 JSON 字符串数组，客户端会错解）"
            );
        }

        // 「元素不是字符串」的机器判据：把它当 `Vec<String>` 反序列化必须失败。
        // （注意：整数列表**本身是合法 JSON**，`json.loads("[1, 2]") == [1, 2]`，
        //  故票面 AC6 的「该串让 json.loads 失败」对整数列表不成立——见证据文件 §7。）
        assert!(
            serde_json::from_str::<Vec<String>>(&java_list(&[1, 2])).is_err(),
            "元素不得是带引号的字符串"
        );
        // 负数/极值同样按十进制原样输出（不做 f64 提升，不带 `.0`）
        assert_eq!(
            java_list(&[-1, i32::MAX, i32::MIN]),
            "[-1, 2147483647, -2147483648]",
            "i32 边界按十进制原样输出"
        );
    }

    // `round_float` 的两条断言已随实现**迁入** `crate::java_number`（TD-53：副本删除，
    // 断言随实现走，测试与实现同文件）。本模块只保留「协议面怎么用这些入口」的断言。

    /// `int_param` 的取值面（T-414 的新消费者用它取 `dataCaptureId` / `interval`）。
    ///
    /// 期望值取自原版 `Integer.parseInt` 语义，不复用实现表达式。
    #[test]
    fn int_param_matches_java_parse_int_surface() {
        let p = json!({"a": 7, "b": 7.0, "c": 7.5, "d": "7", "e": 1e300, "f": null});
        assert_eq!(int_param(&p, "a"), Ok(7), "整数");
        assert_eq!(int_param(&p, "b"), Ok(7), "7.0 ⇒ 7（整值浮点可接受）");
        assert_eq!(int_param(&p, "c"), Err("c不是数字类型".to_string()), "7.5 ⇒ 类型错误");
        assert_eq!(int_param(&p, "d"), Err("d不是数字类型".to_string()), "字符串 \"7\" 不转");
        assert_eq!(int_param(&p, "e"), Err("e不是数字类型".to_string()), "1e300 超 i32 范围");
        assert_eq!(int_param(&p, "f"), Err("f不是数字类型".to_string()), "null 不是数字");
        assert_eq!(int_param(&p, "缺"), Err("缺不是数字类型".to_string()), "缺失键");
    }

    /// TD-79 的**接受面收窄**：`int_param` 的上界是 **`|v| < 1e7`**，不是 `|v| <= i32::MAX`。
    ///
    /// ## 为什么上界是 1e7 而不是 i32::MAX（机理，不是 i32 溢出）
    ///
    /// 原版解析是 `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`，而 `x` 在
    /// `TypeToken<Map<String,Object>>` 反序列化后**恒为 `Double`** ⇒ 文本由 `Double.toString` 定，
    /// 它在 **`|v| >= 1e7`** 时切**科学计数法**（`1.0E7`）；`replaceAll("\\.0*$","")` 对 `"1.0E7"`
    /// **不动**（`\.0*$` 要求 `.0` 之后即串尾，而这里跟着 `E7`）⇒ `parseInt` 抛
    /// `NumberFormatException`。故 `2147483647` 这个**完全在 i32 范围内的数**在 `parseInt`
    /// **之前**就已失败。判据写成 `> i32::MAX` 等于没修（TD-79 原判据不完整之处）。
    ///
    /// ## 期望值来源（**实测**，非推演、非实现重算）
    ///
    /// 用原版运行时真 JRE `jjs`（`java version "1.8.0_421"`）跑
    /// `Double.toString` + `replaceAll` + `Integer.parseInt`，逐条打印：
    ///
    /// ```text
    /// 9999999       | toString=9999999.0      | stripped=9999999      | parseInt=OK 9999999
    /// 10000000      | toString=1.0E7          | stripped=1.0E7        | parseInt=NFE
    /// -10000000     | toString=-1.0E7         | stripped=-1.0E7       | parseInt=NFE
    /// 2147483647    | toString=2.147483647E9  | stripped=2.147483647E9| parseInt=NFE
    /// -2147483648   | toString=-2.147483648E9 | stripped=-2.147483648E9| parseInt=NFE
    /// 9999999.5     | toString=9999999.5      | stripped=9999999.5    | parseInt=NFE
    /// ```
    ///
    /// ## 可失败性（三条互相独立）
    ///
    /// - 判据漏收窄（仍是 `|v| <= i32::MAX`）⇒ ①②③④ 四条超界断言全红；
    /// - 判据写成 `> 1e7`（漏等号）⇒ `10000000` / `-10000000` 两条仍回 `Ok` ⇒ 红；
    /// - 只判正侧（不取 `abs`）⇒ 负数侧两条红；
    /// - 收得**过窄**（连 `9999999` 也拒）⇒ ⑤ 两条界内断言红。
    #[test]
    fn int_param_accepts_only_below_1e7_like_java_parse_int() {
        // ① 边界外侧：`Double.toString` 切科学计数法 ⇒ 原版 `parseInt` 抛 ⇒ 必须 `Err`
        for bad in [
            10_000_000_i64,
            -10_000_000,
            2_147_483_647,  // 完全在 i32 内，但文本是 "2.147483647E9"
            -2_147_483_648, // i32::MIN 本身，文本 "-2.147483648E9"
            12_345_678,
        ] {
            assert_eq!(
                int_param(&json!({ "v": bad }), "v"),
                Err("v不是数字类型".to_string()),
                "{bad}：Java 侧 Double.toString 是科学计数法 ⇒ parseInt 抛 ⇒ 必须拒"
            );
        }
        // 整数形态与浮点形态**同结论**（这正是 TD-79 指出的原分叉：旧实现整数形态走
        // `i64::try_from` 回 Ok，浮点形态走 `abs() <= i32::MAX` 也回 Ok —— 两侧都错）
        assert_eq!(
            int_param(&json!({ "v": 10_000_000_i64 }), "v"),
            Err("v不是数字类型".to_string()),
            "整数形态 JSON（Gson 侧仍是 Double）"
        );
        assert_eq!(
            int_param(&json!({ "v": 10_000_000.0 }), "v"),
            Err("v不是数字类型".to_string()),
            "浮点形态 JSON"
        );

        // ② 界内侧：`9999999` 的文本是 `"9999999.0"` ⇒ `replaceAll` 剥成 `"9999999"` ⇒ 通过。
        //    这条是防「收得过头」的反向判据（改成 `> 1e6` 之类会红）。
        assert_eq!(
            int_param(&json!({ "v": 9_999_999_i64 }), "v"),
            Ok(9_999_999),
            "9999999 的 Java 文本是 9999999.0 ⇒ 剥 .0 后 parseInt 通过"
        );
        assert_eq!(
            int_param(&json!({ "v": -9_999_999_i64 }), "v"),
            Ok(-9_999_999),
            "负数侧同样按绝对值判界"
        );
        // ③ 半整值仍拒（`"9999999.5"` 的 parseInt 抛，与上界无关的那条既有语义不得被改动波及）
        assert_eq!(
            int_param(&json!({ "v": 9_999_999.5 }), "v"),
            Err("v不是数字类型".to_string()),
            "非整值 ⇒ 类型错误（与 1e7 收窄无关，防收窄顺手放松这条）"
        );
    }

    /// `java_int_value`（TD-82）：Java `((Number) x).intValue()` 的**唯一算术核心**。
    ///
    /// ## 语义（与原版三个站点逐条对齐）
    ///
    /// `DataCaptureRetrieval.getMultipleDataCapturesInfo:131` / `EdgeValueRetrieval
    /// .getMultipleEdgesInfo:254` / `TrafficLightsValueRetrieval.getMultipleTrafficLightsInfo:132`
    /// 三处都是 `((Number) x).intValue()`：**向零截断**（不是 `Math.round`、不是 `floor`）
    /// + **饱和到 `i32` 极值**（不是拒绝）。这与 [`int_param`] 的 `parseInt` 面**相反**
    /// （那边非整值/超界一律拒），两个原版入口不同是源码事实。
    ///
    /// ## 期望值来源（**独立来源**，不由实现重算）
    ///
    /// Java `Number.intValue()` 是接口方法、`Double.intValue()` 的定义即
    /// `(int) doubleValue()`，而 JLS §5.1.3 的 `double → int` 窄化规定：
    /// 向零截断、`NaN ⇒ 0`、超出范围饱和到 `Integer.MIN/MAX_VALUE`。
    /// 本测试的期望值是**手算符合写死的十进制字面量**。
    ///
    /// ## 可失败性
    ///
    /// 改用 `round()` ⇒ `-7.9` 得 `-8` ⇒ 红；改用 `floor()` ⇒ `-7.9` 得 `-8` ⇒ 红；
    /// 不饱和（改成 `try_from(x).ok()`，即 road/signal 的拒绝面）⇒ `1e300` / `1e20` 例红；
    /// 把 `i64` 分支改成 `i32::try_from(i).ok()` ⇒ `9999999999` 例红。
    #[test]
    fn java_int_value_truncates_and_saturates_like_java_number_int_value() {
        // ① 向零截断（四个方向各取一例：正超、负超、正整、负小数）
        for (input, want) in [(7.5_f64, 7), (-7.9, -7), (7.0, 7), (-0.9, 0)] {
            assert_eq!(
                java_int_value(&json!(input)),
                Some(want),
                "{input} 必须向零截断成 {want}（round 会给 -8，floor 也会给 -8）"
            );
        }
        // ② 整数形态直接原样（不经过 f64，避免 2^53 以上的精度损失）
        assert_eq!(java_int_value(&json!(7)), Some(7), "整数");
        assert_eq!(
            java_int_value(&json!(9_007_199_254_740_993_i64)),
            Some(i32::MAX),
            "2^53+1：走 i64 分支饱和（若先转 f64 会损失精度，但饱和结论不变）"
        );
        // ③ 饱和到 i32 极值（**不是**拒绝 —— 这正是它与 `int_param` 的分界线）
        assert_eq!(java_int_value(&json!(1e300)), Some(i32::MAX), "1e300 ⇒ 饱和 MAX");
        assert_eq!(java_int_value(&json!(-1e300)), Some(i32::MIN), "−1e300 ⇒ 饱和 MIN");
        assert_eq!(java_int_value(&json!(9_999_999_999_i64)), Some(i32::MAX), "超 i32 的整数 ⇒ MAX");
        assert_eq!(
            java_int_value(&json!(-9_999_999_999_i64)),
            Some(i32::MIN),
            "超 i32 的负整数 ⇒ MIN"
        );
        // ④ 与 int_param 的**判别对**：同一个 1e300 两入口结论相反（源码事实，不是笔误）
        assert_eq!(
            int_param(&json!({"v": 1e300}), "v"),
            Err("v不是数字类型".to_string()),
            "int_param 侧拒（parseInt 面）"
        );
        assert_eq!(
            java_int_value(&json!(1e300)),
            Some(i32::MAX),
            "java_int_value 侧饱和（intValue 面）—— 两入口必须不同"
        );
        // ⑤ 非 Number ⇒ None（字符串/布尔/null/数组/对象都不是 `Number`）
        for not_number in [json!("7"), json!(true), json!(null), json!([7]), json!({"a": 7})] {
            assert_eq!(java_int_value(&not_number), None, "{not_number} 不是 Number");
        }
        // ⑥ `-0.0` ⇒ 0（不是 -1，也不是 None）
        assert_eq!(java_int_value(&json!(-0.0)), Some(0), "-0.0 ⇒ 0");
    }

    /// `string_list` 的两段校验（T-414 的 `attributes`）：
    /// 非数组 ⇒ `{key}不是列表类型`；数组里含非字符串 ⇒ `{key}中包含非字符串类型`。
    ///
    /// 第二条是**全量预检**：`[7]` 与 `["edgeId", 7]` 都必须报同一个串
    /// （`DataCaptureRetrieval:89` 的 `allMatch` 在遍历之前）。
    #[test]
    fn string_list_pre_checks_all_elements() {
        assert_eq!(
            string_list(&json!({"a": "edgeId"}), "a"),
            Err("a不是列表类型".to_string()),
            "非数组"
        );
        assert_eq!(
            string_list(&json!({"a": null}), "a"),
            Err("a不是列表类型".to_string()),
            "null 不是列表"
        );
        assert_eq!(
            string_list(&json!({"a": []}), "a"),
            Ok(Vec::<String>::new()),
            "空数组合法"
        );
        assert_eq!(
            string_list(&json!({"a": ["edgeId"]}), "a"),
            Ok(vec!["edgeId".to_string()])
        );
        assert_eq!(
            string_list(&json!({"a": [7]}), "a"),
            Err("a中包含非字符串类型".to_string()),
            "首元素即非字符串"
        );
        assert_eq!(
            string_list(&json!({"a": ["edgeId", 7]}), "a"),
            Err("a中包含非字符串类型".to_string()),
            "尾部非字符串也必须被预检抓到"
        );
    }

    /// `int_list`（T-415 的 `dataCaptureIdList`）：
    /// 非数组 ⇒ `{key}不是列表类型`；含非 `Number` ⇒ `{key}中包含非数字类型`；
    /// 元素按 Java `Number.intValue()`（向零截断、饱和）转 `i32`。
    ///
    /// MC5 的判据在这里落地：`[7.0, 8.0]` ⇒ `[7, 8]`（**不是** `[7.0, 8.0]`）。
    #[test]
    fn int_list_converts_numbers_via_java_int_value() {
        assert_eq!(
            int_list(&json!({"a": "7"}), "a"),
            Err("a不是列表类型".to_string()),
            "字符串不是列表"
        );
        assert_eq!(int_list(&json!({"a": []}), "a"), Ok(Vec::<i32>::new()), "空数组合法");
        assert_eq!(
            int_list(&json!({"a": ["a"]}), "a"),
            Err("a中包含非数字类型".to_string()),
            "含字符串 ⇒ 非数字类型"
        );
        assert_eq!(
            int_list(&json!({"a": [7, "8"]}), "a"),
            Err("a中包含非数字类型".to_string()),
            "尾部非数字也必须被预检抓到"
        );
        // MC5：整值浮点 → int（输出形态 `[7, 8]` 而不是 `[7.0, 8.0]`）
        assert_eq!(int_list(&json!({"a": [7.0, 8.0]}), "a"), Ok(vec![7, 8]));
        // Java `Number.intValue()` 是**向零截断**，与 int_param 的「整值浮点才接受」不同
        assert_eq!(int_list(&json!({"a": [7.5, -7.9]}), "a"), Ok(vec![7, -7]));
        // 边界：i32 饱和
        assert_eq!(
            int_list(&json!({"a": [1e300, -1e300]}), "a"),
            Ok(vec![i32::MAX, i32::MIN]),
            "超界饱和到 i32 极值（Java (int) 窄化）"
        );
    }

    // T-501b 的三条 `round_double` 断言（long 饱和 / 半值向 +∞ / **不是** `round_float`）
    // 已随实现**迁入** `crate::java_number`（TD-53）。其中 `round_double_is_not_round_float`
    // 是「三套语义不许合并」的第一道闸：原样搬走，语义一字未改。

    // ============ T-601b1：finite_f32_param（`Float.parseFloat` 的 f32 窄化面） ============

    /// 验收 7（AC7，T-601b1）：`finite_f32_param` 只做 `as f32 as f64` **窄化** ——
    /// 既不是舍入，也不是 [`round_float`]。
    ///
    /// 四个判别点各有独立来源（期望值是**写死的十进制字面量**，不由实现表达式重算）：
    ///
    /// | 输入 | 期望 | 手算依据 |
    /// |---|---|---|
    /// | `1000000.05` | `1000000.0625` | 该量级（`∈[2^19,2^20)`）f32 间距 `2^(19-23)=0.0625`；`1000000.05/0.0625 = 16000000.8` ⇒ 最近 `16000001` 档 |
    /// | `1e9` | `1000000000.0` | `1e9 = 15625000 × 64` 精确可表示（`round_float` 会给 `214748.36`） |
    /// | `"22.5"` / `null` | `Err` | 只收 JSON 数字（不复刻 `Float.parseFloat` 的宽容面） |
    /// | `1e300` | `Err` | 窄化后成 `+∞` ⇒ 必须在入口拒，不得静默存 `inf` |
    ///
    /// 可失败性：漏 `as f32` ⇒ 第一例得 `1000000.05` ⇒ 红；用 `round_float`/加舍入
    /// ⇒ 第二例得 `214748.36` ⇒ 红；把 `1e300` 收下 ⇒ 第四例红。
    #[test]
    fn finite_f32_param_narrows_at_1e6() {
        let p = json!({
            "narrow": 1000000.05,
            "big": 1e9,
            "str_num": "22.5",
            "huge": 1e300,
            "exact": 22.5,
            "f32max": f32::MAX as f64,
            "null": null,
        });

        // ① f32 窄化判别点：1000000.05 ⇒ 1000000.0625
        let narrowed = finite_f32_param(&p, "narrow").expect("合法有限数字必须接受");
        assert_eq!(narrowed, 1000000.0625, "f32 最近值必须是 1000000.0625（间距 0.0625）");
        assert_ne!(
            narrowed, 1000000.05,
            "等于原值说明漏了 `as f32` 窄化（f32 窄化判别点，SPEC R5 指定）"
        );

        // ② f32 可表示的大数原样保留（同时是「不是 round_float」的判别点：后者给 214748.36）
        assert_eq!(finite_f32_param(&p, "big"), Ok(1_000_000_000.0), "1e9 可精确表示");
        assert_ne!(finite_f32_param(&p, "big"), Ok(round_float(1e9, 4)), "不得退化成 round_float");

        // ③ f32-精确数窄化前后不变（对照组：证明窄化不是乱改）
        assert_eq!(finite_f32_param(&p, "exact"), Ok(22.5), "22.5 是 f32 精确数");
        assert_eq!(
            finite_f32_param(&p, "f32max"),
            Ok(f64::from(f32::MAX)),
            "f32::MAX 可表示 ⇒ 必须接受（否则「拒大数」退化成一律拒）"
        );

        // ④ 拒绝面：字符串数字 / null / 缺失 / 超 f32 范围
        assert_eq!(
            finite_f32_param(&p, "str_num"),
            Err("str_num不是数字类型".to_string()),
            "字符串数字不转（不复刻 parseFloat 的宽容面）"
        );
        assert_eq!(
            finite_f32_param(&p, "null"),
            Err("null不是数字类型".to_string()),
            "null 不是数字"
        );
        assert_eq!(
            finite_f32_param(&p, "缺"),
            Err("缺不是数字类型".to_string()),
            "缺失键"
        );
        assert_eq!(
            finite_f32_param(&p, "huge"),
            Err("huge不是数字类型".to_string()),
            "1e300 超出 f32 范围 ⇒ 窄化成 inf ⇒ 必须拒"
        );
        // `NaN`/`±∞` 走的是「非 `Value::Number` ⇒ 拒」这条结构性路径：`serde_json` 的
        // `Number` 无法表示它们，`json!(f64::NAN)` 到本层已是 `null`（诚实注记，同
        // `obstacle_api::nan_and_infinite_are_rejected_as_type_errors`）。
        assert_eq!(
            finite_f32_param(&json!({"nan": f64::NAN}), "nan"),
            Err("nan不是数字类型".to_string()),
            "NaN 在 JSON 层即不可表示 ⇒ 结构性拒"
        );
    }

    // ============ T-801-02：Java 数值文本双入口（float / double 不可互换） ============

    // `java_float_text_keeps_java_float_to_string_shape` 已随实现迁入
    // `crate::java_number`（TD-53）。下面两条是**双入口对照**（float vs double），
    // 仍属本模块协议面（`java_float_text` 是再导出名）的契约。

    /// AC3/AC4：`java_double_text` 是 Java `Double.toString()` 的**常规量级**形态 ——
    /// 最短可回读表示，整数值带 `.0`（`format!("{x:?}")` 的既有口径，逐字搬迁）。
    ///
    /// 期望值来源：`spike-orig-online.md` §Q2(b) 的实测错误串 `坐标[0.0,0.0,0.0]不在路网上`
    /// + `CONSENSUS.md` F2 轨迹首行的 `x` / `y` / `radian` 三列（原版原文照抄）。
    ///
    /// 可失败性（突变 ②）：换成普通 `{}`（`Display`）⇒ `0.0` 变 `0` ⇒ 红。
    #[test]
    fn java_double_text_keeps_java_double_to_string_shape() {
        for (raw, want) in [
            (0.0_f64, "0.0"),
            (-0.0, "-0.0"),
            (11.0, "11.0"),
            // F2 轨迹首行三列（原版 `Double.toString` 原文）
            (2615.0041627524874, "2615.0041627524874"),
            (1980.045829831799, "1980.045829831799"),
            (-0.004922772450190918, "-0.004922772450190918"),
        ] {
            assert_eq!(java_double_text(raw), want, "java_double_text({raw})");
        }
    }

    /// AC4（**判别对**）：两入口不是同一个函数的两件马甲。
    ///
    /// 三条证据，方向各不相同：
    /// 1. **整值同形**：两者都带 `.0`（`11.0` / `11.0`）—— 证明不是「一个带 `.0`、一个不带」；
    /// 2. **非整值分叉**：同一个 `f64` 值经 float 入口先窄化到 `f32` ⇒ 位数必然变少
    ///    （`1980.045829831799` ⇒ `"1980.0458"`，而 double 入口给 16 位有效数字）；
    /// 3. **窄化不可逆**：`f32(1980.045829831799) = 1980.0457763671875`，
    ///    其最短 `f32` 串是 `1980.0458` —— 与 double 入口的串长度不同即判别成功。
    ///
    /// 期望值来源：`1980.0458` 是 `f32` 的**独立**换算结果（`1980.0457763671875` 的
    /// 最短 f32 往返串），不是从实现表达式反推；`1980.045829831799` 是 F2 原版原文。
    ///
    /// 可失败性（突变 ② 的强形态）：把两入口合并成同一实现（任一侧的别名）⇒
    /// 第 2 条断言必红（同输入必得同串）。
    #[test]
    fn java_number_text_entries_are_not_interchangeable() {
        // ① 整值：两入口同形（`.0` 尾巴不是 float 入口独有的）
        assert_eq!(java_float_text(11.0), "11.0", "float 入口的整值形态");
        assert_eq!(java_double_text(11.0), "11.0", "double 入口的整值形态");

        // ② 非整值：两入口必须给**不同**串（同一个 f64 输入）
        let v = 1980.045829831799_f64;
        let as_float = java_float_text(v as f32);
        let as_double = java_double_text(v);
        assert_ne!(
            as_float, as_double,
            "同一输入下两入口必须分叉（as_float={as_float}, as_double={as_double}）\
             —— 相等说明其中一个是另一个的别名"
        );
        assert_eq!(as_float, "1980.0458", "f32 窄化后的最短往返串");
        assert_eq!(as_double, "1980.045829831799", "f64 最短往返串（原始位数）");

        // ③ 位数差异是结构性的（不是巧合字符差）：double 侧的小数位严格更多
        let frac = |s: &str| s.split_once('.').map_or(0, |(_, f)| f.len());
        assert!(
            frac(&as_double) > frac(&as_float),
            "double 侧小数位必须更多（{} vs {}）",
            frac(&as_double),
            frac(&as_float)
        );
    }

    /// AC5：两入口对非有限值给**Java 文本**（`NaN` / `Infinity` / `-Infinity`），
    /// 不含 Rust 专有的 `inf`、不带 `.0` 尾巴（不得出现 `NaN.0` / `Infinity.0`）、不 panic。
    ///
    /// 形态与 `geom::java_float` 的非有限值分支一致（本仓已确立的先例）。
    ///
    /// **可达性（诚实注记，T-801-11 订正）**：不可达的结论**只对协议面成立** ——
    /// float 侧协议路径的值面经 [`crate::java_number::round_float`] 饱和
    /// （`NaN ⇒ 0`、`±∞ ⇒ 214748.359375`），
    /// double 侧协议路径的值来自 JSON 参数，而 `serde_json::Number` 无法表示非有限值
    /// （`1e400` 在反序列化层即报 `number out of range`，见
    /// `finite_f32_param_narrows_at_1e6` 的同类注记）。**结果文件面不成立**：
    /// `crate::result` 的 `x`/`y`/`z`/`radian` 来自几何计算、`sim_time`/`speed`/`queue_length`
    /// 来自 f32 状态，都不经 `round_float`，也都不是 JSON 参数 ⇒ 那两个入口在结果文件侧是
    /// 真实出口。给出可读串是**行为**（原版 `Double.toString` 同形），不是死分支。
    ///
    /// 可失败性：删掉任一入口的非有限分支 ⇒ `format!` 给 `inf` ⇒ 第 2 组断言红。
    #[test]
    fn java_number_text_non_finite_forms() {
        // float 入口
        assert_eq!(java_float_text(f32::NAN), "NaN", "f32 NaN ⇒ Java `NaN`");
        assert_eq!(java_float_text(f32::INFINITY), "Infinity", "f32 +∞ ⇒ Java `Infinity`");
        assert_eq!(
            java_float_text(f32::NEG_INFINITY),
            "-Infinity",
            "f32 -∞ ⇒ Java `-Infinity`"
        );
        // double 入口
        assert_eq!(java_double_text(f64::NAN), "NaN", "f64 NaN ⇒ Java `NaN`");
        assert_eq!(
            java_double_text(f64::INFINITY),
            "Infinity",
            "f64 +∞ ⇒ Java `Infinity`"
        );
        assert_eq!(
            java_double_text(f64::NEG_INFINITY),
            "-Infinity",
            "f64 -∞ ⇒ Java `-Infinity`"
        );

        // 形态判据（对两个入口同时成立）：无 Rust 专有 `inf`、无 `.0` 尾巴
        for text in [
            java_float_text(f32::NAN),
            java_float_text(f32::INFINITY),
            java_float_text(f32::NEG_INFINITY),
            java_double_text(f64::NAN),
            java_double_text(f64::INFINITY),
            java_double_text(f64::NEG_INFINITY),
        ] {
            assert!(
                !text.contains("inf"),
                "{text} 不得含 Rust 专有的 `inf`（Java 用 `Infinity`）"
            );
            assert!(
                !text.ends_with(".0"),
                "{text} 不得带 `.0` 尾巴（`NaN.0` / `Infinity.0` 都是畸形串）"
            );
        }
    }
}
