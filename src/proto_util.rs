//! TD-51 第一阶段：本模块当前只有 detector_api 一个消费者，4 个既有协议 module 仍持各自副本（迁移清单见 TECH_DEBT.md TD-51）。删除本模块前先跑 git grep -c 'fn int_param'。
//!
//! **本票只落 1 个 helper**（`spec.md` §8.5「每个 helper 与它的首个消费者同票落地」）：
//!
//! | helper | 首个消费者 | 落地票 |
//! |---|---|---|
//! | [`java_list`] | `detector_api::get_data_capture_id_list` | T-413（本票） |
//! | `int_param` / `string_list` / `round_float` / `fail_with` | `detector_api` 的 `getSingleDataCaptureInfo` | T-414 |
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

/// Java `ArrayList.toString()` 文本：`[1, 2]` —— 逗号 + **一个空格**、元素**无引号**；
/// 空列表为 `[]`。
///
/// 源码依据：原版 `getDataCaptureIdList` 直接把 `new ArrayList<>(keySet())` 交给
/// socket 层输出（`…/Interface/ValueRetrieval/Impl/DataCaptureRetrieval.java:75-78`），
/// 客户端拿到的是 Java `AbstractCollection.toString()` 的文本，**不是** JSON 序列化结果。
///
/// **元素是整数时该文本恰好也是合法 JSON**（`[1, 2]` 与 Python `json.dumps([1, 2])`
/// 逐字相同），所以「不能是 JSON」这条判据只在**字符串**列表上成立
/// （`proto_smoke.py:644` 的 `_is_java_list_text` 就是给字符串列表用的）。
/// 对整数列表有判据力的是：**不带引号**、逗号后恰好一个空格、空表就是 `[]`
/// （见本模块的 `java_list_matches_java_arraylist_to_string`）。
pub fn java_list(ids: &[i32]) -> String {
    let items: Vec<String> = ids.iter().map(|v| v.to_string()).collect();
    format!("[{}]", items.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
