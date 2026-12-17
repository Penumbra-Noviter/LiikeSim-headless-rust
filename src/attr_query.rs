//! 协议层 `attributes` 查询契约的唯一实现（批次 127 / T-127A）。
//!
//! 7 个命令族此前各自重写「形态校验 + 全量字符串预检 + 白名单 + 未知属性消息」。
//! 本模块只拥有这一份契约，族模块保留自己的白名单数据与属性投影：
//!
//! - **形态 + 全量预检**复用 [`crate::proto_util::string_list`]：
//!   `attributes不是列表类型` / `attributes中包含非字符串类型`。
//! - **未知属性消息**唯一实现为 [`unknown_attr`]：`未知{实体}参数请求: {attr}`
//!   （冒号后恰好一个空格）。
//! - **策略显式**：[`UnknownPolicy::Eager`] 在全量预检后立刻按请求顺序查白名单
//!   （road / signal / vehicle strict / vehicle stats）；[`UnknownPolicy::Lazy`] 只做
//!   形态与全量预检，白名单在族内投影时按既有顺序报错
//!   （detector / obstacle / people / lane）。
//!
//! 源码锚点：七个 `*ValueRetrieval` 的 Impl 均先 `instanceof List` 再
//! `stream().allMatch(String.class::isInstance)`，最后才进入各自 `switch`；
//! 例如 `TrafficLightsValueRetrieval.java:91-103`（T-127A 实测）。

use serde_json::Value;

/// 未知属性的报错时机（策略由调用族显式声明，不靠注释约定）。
#[derive(Debug, Clone, Copy)]
pub(crate) enum UnknownPolicy<'a> {
    /// 全量字符串预检后立即查白名单；首个未知键返回错误。
    Eager {
        allowed: &'a [&'a str],
        entity: &'a str,
    },
    /// 只做形态与全量预检；白名单由族内投影按原有顺序检查。
    Lazy,
}

/// 解析 `attributes` 参数并按策略处理白名单。
///
/// 返回的属性名保持请求顺序、不去重；形态/预检阶段与原 `string_list("attributes")`
/// 逐字一致。`Eager` 的未知键消息来自 [`unknown_attr`]。
pub(crate) fn attr_names(
    params: &Value,
    policy: UnknownPolicy<'_>,
) -> Result<Vec<String>, String> {
    let names = crate::proto_util::string_list(params, "attributes")?;
    if let UnknownPolicy::Eager { allowed, entity } = policy {
        check_known(&names, allowed, entity)?;
    }
    Ok(names)
}

/// 对已解析的属性名列表做白名单检查（供 `vehicle_api::vehicle_attrs` 这类
/// 已经持有 `&[String]` 的接口复用）。
pub(crate) fn check_known(
    names: &[String],
    allowed: &[&str],
    entity: &str,
) -> Result<(), String> {
    if let Some(bad) = names.iter().find(|n| !allowed.contains(&n.as_str())) {
        return Err(unknown_attr(entity, bad));
    }
    Ok(())
}

/// 未知属性消息的唯一构造点：`未知{entity}参数请求: {attr}`。
pub(crate) fn unknown_attr(entity: &str, attr: &str) -> String {
    format!("未知{entity}参数请求: {attr}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn eager_checks_non_string_before_unknown() {
        let params = json!({"attributes": ["bogus", 1]});
        let err = attr_names(
            &params,
            UnknownPolicy::Eager { allowed: &["ok"], entity: "路段" },
        )
        .unwrap_err();
        assert_eq!(err, "attributes中包含非字符串类型");
    }

    #[test]
    fn eager_reports_first_unknown_in_request_order_with_entity() {
        let params = json!({"attributes": ["ok", "bad", "alsoBad"]});
        let err = attr_names(
            &params,
            UnknownPolicy::Eager { allowed: &["ok"], entity: "车道" },
        )
        .unwrap_err();
        assert_eq!(err, "未知车道参数请求: bad");
    }

    #[test]
    fn missing_or_non_list_attributes_is_a_shape_error() {
        for params in [json!({}), json!({"attributes": null}), json!({"attributes": "x"})] {
            let err = attr_names(
                &params,
                UnknownPolicy::Eager { allowed: &["ok"], entity: "行人" },
            )
            .unwrap_err();
            assert_eq!(err, "attributes不是列表类型");
        }
    }

    #[test]
    fn lazy_returns_names_preserving_order_and_whitelist_is_checked_by_projection() {
        let params = json!({"attributes": ["b", "a", "b", "unknown"]});
        let names = attr_names(&params, UnknownPolicy::Lazy).unwrap();
        assert_eq!(names, ["b", "a", "b", "unknown"]);
        assert_eq!(unknown_attr("障碍物", "unknown"), "未知障碍物参数请求: unknown");
    }

    #[test]
    fn check_known_reuses_the_same_message() {
        let names = vec!["ok".to_string(), "nope".to_string()];
        let err = check_known(&names, &["ok"], "车辆统计").unwrap_err();
        assert_eq!(err, "未知车辆统计参数请求: nope");
    }
}
