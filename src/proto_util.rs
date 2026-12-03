//! TD-51 第一阶段：本模块当前只有 detector_api 一个消费者，4 个既有协议 module 仍持各自副本（迁移清单见 TECH_DEBT.md TD-51）。删除本模块前先跑 git grep -c 'fn int_param'。
//!
//! **本票只落 1 个 helper**（`spec.md` §8.5「每个 helper 与它的首个消费者同票落地」）：
//!
//! | helper | 首个消费者 | 落地票 |
//! |---|---|---|
//! | [`java_list`] | `detector_api::get_data_capture_id_list` | T-413 |
//! | [`int_param`] / [`string_list`] / [`round_float`] / [`fail_with`] | `detector_api::get_single_data_capture_info` | T-414（本票） |
//! | `int_list` | `detector_api` 的 `getMultipleDataCapturesInfo` | T-415 |
//!
//! **为什么不一次落全**：任何 helper 若先于它的消费者落地，它就是 `dead_code`，
//! 直接破 `^warning: ≤ 18`（当前基线 18 已顶格），而 `#[allow(dead_code)]` 在
//! `proto_util` 上**不属 D1 授权**（D1 只限 `main.rs` 的那 1 处）。
//! ⇒ 每个 helper 必须与首个消费者同票落地。
//!
//! **4 个既有协议 module 仍持各自私有副本**（`lane_api` / `road_api` / `signal_api` /
//! `vehicle_api` 各有一份 `java_list` 或等价实现）。本票**不改它们任何一行**
//! （TD-51 `(a-lite)` 边界）：迁移是独立一件事，触发条件见 `TECH_DEBT.md` TD-51 的 T3。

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

// ---------------------------------------------------------------- 参数与序列化小工具（T-414）

/// 命令失败串的唯一构造点：`{前缀}{正文}`（不加分隔符、不做消毒）。
///
/// 与 `lane_api::fail_with` 同形同义（该函数私有，故本模块各留一份，见 TD-51）。
/// **不做 `\r`/`\n` 消毒**是有意的：封帧层（`server::frame_response`）负责把响应压成
/// 一行，本层若也消毒就会造成两处职责重叠、且与既有 4 族不一致。
pub fn fail_with(prefix: &str, body: impl std::fmt::Display) -> String {
    format!("{prefix}{body}")
}

/// 取一个 `i32` 参数，语义**逐条对齐**原版的 `Integer.parseInt` 面：
/// `2.0` ⇒ `2`；`2.5` / 非有限 / 超 `i32` 范围 / 非数字 / 缺失 ⇒ `Err("{key}不是数字类型")`。
///
/// 与 `lane_api::int_param` 逐字同形（TD-51：迁移统一属独立事项，本票只新建副本）。
pub fn int_param(params: &Value, key: &str) -> Result<i32, String> {
    let err = || format!("{key}不是数字类型");
    let Some(v) = params.get(key) else { return Err(err()) };
    if let Some(i) = v.as_i64() {
        return i32::try_from(i).map_err(|_| err());
    }
    if let Some(f) = v.as_f64() {
        // `2.0` → 2；`2.5` / 非有限 / 超范围 → 类型错误（原版 `Integer.parseInt` 抛异常）
        if f.is_finite() && f.fract() == 0.0 && f.abs() <= i32::MAX as f64 {
            return Ok(f as i32);
        }
    }
    Err(err())
}

/// 取参数里的字符串列表（`attributes`）：
/// `Err` 是原版内层消息（`{key}不是列表类型` / `{key}中包含非字符串类型`）。
///
/// **两段校验都在**：先「是不是数组」、再把**全部**元素预检为字符串
/// ——后者正是 `DataCaptureRetrieval.getSingleDataCaptureInfo:89` 的
/// `attributeRaw.stream().allMatch(String.class::isInstance)`，它发生在**遍历之前**
/// （所以非字符串类型的报错先于任何属性求值，AC1③ 的命门）。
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
        match java_number_int_value(item) {
            Some(v) => out.push(v),
            None => return Err(format!("{key}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// Java `((Number) x).intValue()`：非 `Number` ⇒ `None`；`Number` ⇒ 向零截断并饱和到 `i32`。
fn java_number_int_value(v: &Value) -> Option<i32> {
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

/// Java `Integer.MAX_VALUE` 的 `f64` 值（`Math.round(float)` 的饱和上界）。
const JAVA_INT_MAX_AS_F64: f64 = 2_147_483_647.0;
/// Java `Integer.MIN_VALUE` 的 `f64` 值。
const JAVA_INT_MIN_AS_F64: f64 = -2_147_483_648.0;

/// 复刻 `Utils.roundFloat(value, decimalPlaces)`（`…/Interface/Utils.java:7-13`）：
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
/// 与 `lane_api::narrow_via_f32_text` 同一处分（TD-53 待统一）。
///
/// 只以 `decimalPlaces = 4` 调用；原版对 `decimalPlaces < 0` 抛
/// `小数位数不能为负数`，本模块不暴露该路径（无调用方 ⇒ 不实现，避免投机面）。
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
        // 其 Java 文本是 214748.36（golden O4 同一现象，`lane_api::round4_f32` 有同款断言）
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
}
