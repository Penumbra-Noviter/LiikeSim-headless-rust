//! 检测器族（数据采集点）的协议层。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` / `road_api::dispatch` /
//! `lane_api::dispatch` 同签名同语义：`None` = 这条命令不归本模块，
//! 交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//!
//! ## 认领集合（随票递增 1 → 2 → 4，`spec.md` §13）
//!
//! | 票 | 命令 | 本票状态 |
//! |---|---|---|
//! | T-413（本票） | [`getDataCaptureIdList`] | **认领** |
//! | T-414 | `getSingleDataCaptureInfo` | 不认领（仍回 `未实现`） |
//! | T-415 | `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo` | 不认领（仍回 `未实现`） |
//!
//! ## 本票特意**不**做的事
//!
//! - **不声明失败前缀常量**：`getDataCaptureIdList` 无参数、无异常路径
//!   （原版 `…/ValueRetrieval/Impl/DataCaptureRetrieval.java:75-78` 只是
//!   `new ArrayList<>(keySet())`）⇒ 声明了就是零写入点 + 破 `^warning: ≤ 18`。
//!   `获取数据采集点信息失败：` 归 T-414 与它的**首个写入点**同票声明。
//! - **不实现跨 `start` 累积**：`id_list()` 的数据源是当前路网的采集点集合
//!   （`CONSENSUS.md` §2.2：累积是原版 `Director.clear()` 漏清的副作用，本架构不可达）。
//! - **不组装 JSON**：本命令返回的是 Java `ArrayList.toString()` 文本，由
//!   `crate::proto_util::java_list` 唯一构造（逗号 + 一个空格、无引号）。

use serde_json::Value;

use crate::proto_util::java_list;
use crate::sim::Simulator;

/// 检测器族协议入口：认领则返回响应文本，不认领返回 `None`。
///
/// 形状与 4 个既有协议 module **逐字同构**（`server.rs` 的 `.or_else` 链直接用）。
pub fn dispatch(func: &str, _params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        // 本票唯一认领的命令。T-414 / T-415 在这里各追加自己的命令。
        "getDataCaptureIdList" => Some(get_data_capture_id_list(sim)),
        // 未认领的命令交回 `server::dispatch` 的既有兜底（`请求失败：未实现 <func>`）。
        _ => None,
    }
}

/// `getDataCaptureIdList`：全部采集点编号，Java List 文本，**升序**。
///
/// 源码依据 `DataCaptureRetrieval.java:75-78`：
/// ```java
/// public static ArrayList<Integer> getDataCaptureIdList() {
///     return new ArrayList<>(Director.getInstance().getDataCapturePointIdMap().keySet());
/// }
/// ```
/// 原版迭代 `HashMap.keySet()` 的**桶序不是稳定契约**（容量随点数扩容重排，
/// `CONSENSUS.md` §2.3 独立复算已证）⇒ 本实现裁定**升序**，与
/// `road_api` 的 `getEdgeIdList` 同一处分。数据源 `DetectorTable::id_list()` 已是升序。
///
/// **无失败路径**：无参数可校验、表空也返回 `[]`（原版同上，无异常分支）。
fn get_data_capture_id_list(sim: &Simulator) -> String {
    java_list(&sim.detector.id_list())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{CapturePointSpec, Network};
    use crate::sim::Simulator;
    use serde_json::json;
    use std::collections::BTreeSet;

    /// 只有采集点、没有任何路段与需求源的路网（本票的命令只读采集点表）。
    fn net_with_points(points: &[(i32, i32, i32, f64)]) -> Network {
        let mut net = Network::default();
        net.capture_points = points
            .iter()
            .map(|&(dc_no, road_no, lane_no, location)| CapturePointSpec {
                dc_no,
                dc_name: format!("cp{dc_no}"),
                location,
                node_id: 1,
                road_no,
                lane_no,
            })
            .collect();
        net
    }

    fn sim_with_points(points: &[(i32, i32, i32, f64)]) -> Simulator {
        Simulator::new(net_with_points(points), 0.1)
    }

    /// 把 Java List 文本解析成 id 集合（**不复用实现**：这里是从输出串反解，
    /// 只用于「集合相等」判据，不用于逐字判据——逐字判据见 AC1）。
    fn parse_id_set(text: &str) -> BTreeSet<i32> {
        let inner = text
            .strip_prefix('[')
            .and_then(|s| s.strip_suffix(']'))
            .unwrap_or_else(|| panic!("Java List 文本必须形如 [..]，实得 {text:?}"));
        if inner.is_empty() {
            return BTreeSet::new();
        }
        inner
            .split(", ")
            .map(|tok| tok.parse::<i32>().unwrap_or_else(|_| panic!("非整数 token {tok:?}")))
            .collect()
    }

    /// AC1 的三点构型（dcNo 7/8/9）。
    fn three_points() -> Vec<(i32, i32, i32, f64)> {
        vec![(7, 1, 1, 50.0), (8, 1, 1, 150.0), (9, 1, 2, 100.0)]
    }

    /// 验收 1（AC1 / IC1）：三点路网 ⇒ **逐字** `[7, 8, 9]`。
    ///
    /// 期望值是协议契约字面量（Java `ArrayList.toString()`），不是实现重算。
    /// 可失败性：返回 JSON 数组 `[7,8,9]`（无空格）或带引号 `["7", "8", "9"]` ⇒ 红。
    #[test]
    fn get_data_capture_id_list_returns_java_list_text() {
        let mut sim = sim_with_points(&three_points());
        let resp = dispatch("getDataCaptureIdList", &json!(null), &mut sim)
            .expect("本票必须认领 getDataCaptureIdList");
        assert_eq!(resp, "[7, 8, 9]", "逗号 + 一个空格、无引号、升序");

        // 本命令无参数、无失败路径：换成任意 params 形态输出必须不变
        // （若实现里偷偷依赖某个参数、或加了原版没有的校验，这里会红）。
        for params in [json!({}), json!({"interval": 0}), json!({"dataCaptureIdList": []})] {
            assert_eq!(
                dispatch("getDataCaptureIdList", &params, &mut sim).expect("仍须认领"),
                "[7, 8, 9]",
                "params = {params} 时输出不得变化（原版该命令不吃参数）"
            );
        }
    }

    /// 验收 2（AC2 / IC2a）：`{17, 5}` 两点路网 ⇒ 解析为集合后 == `{5, 17}`。
    ///
    /// 本测试**只断言集合**（不缺、不多、不重复）。序的判据归 AC3：若在这里再断言升序，
    /// 两个 AC 会因同一个性质一起变红，就无法区分「漏 id」与「序不稳」两种失效。
    ///
    /// 只断言集合还有一个必须的理由：本实现不实现跨 `start` 累积（`CONSENSUS.md` §2.2），
    /// 故**不得**断言原版那种累积残留（`[17, 5, 7, 8, 9, 30]`）。
    #[test]
    fn id_list_parses_to_the_expected_id_set() {
        let mut sim = sim_with_points(&[(17, 1, 1, 10.0), (5, 1, 1, 20.0)]);
        let resp = dispatch("getDataCaptureIdList", &json!(null), &mut sim).expect("须认领");
        assert_eq!(parse_id_set(&resp), BTreeSet::from([5, 17]), "不缺、不多、不重复");
    }

    /// 验收 3（AC3 / IC2c）：同一 id 集合、**两种 XML 插入序** ⇒ 输出串**逐字相同**。
    ///
    /// 可失败性：「按插入序输出」的实现在这两份样本上必然给出不同串 ⇒ 红。
    /// 这是**不依赖 HashMap 容量假设**的序断言（`CONSENSUS.md` §2.3 (b′)）。
    #[test]
    fn id_list_output_is_independent_of_xml_insertion_order() {
        let mut sim_17_first = sim_with_points(&[(17, 1, 1, 10.0), (5, 1, 1, 20.0)]);
        let mut sim_5_first = sim_with_points(&[(5, 1, 1, 20.0), (17, 1, 1, 10.0)]);

        let a = dispatch("getDataCaptureIdList", &json!(null), &mut sim_17_first).expect("须认领");
        let b = dispatch("getDataCaptureIdList", &json!(null), &mut sim_5_first).expect("须认领");
        assert_eq!(a, b, "两种插入序必须给出逐字相同的输出串");
    }

    /// 验收 4（AC4 / IC3）：无采集点 ⇒ `[]`；`reset()` 后仍 `[]`（不累积、不残留）。
    #[test]
    fn empty_network_returns_empty_list_and_reset_keeps_it_empty() {
        let mut sim = sim_with_points(&[]);
        assert_eq!(
            dispatch("getDataCaptureIdList", &json!(null), &mut sim).expect("须认领"),
            "[]",
            "无采集点 ⇒ 空 Java List 文本"
        );

        sim.reset();
        assert_eq!(
            dispatch("getDataCaptureIdList", &json!(null), &mut sim).expect("须认领"),
            "[]",
            "reset 后必须仍为空（不累积）"
        );

        // 对照组：有点的路网 reset 后是「仍有点、但无样本」——本命令只看 id 集合。
        let mut sim = sim_with_points(&three_points());
        assert_eq!(
            dispatch("getDataCaptureIdList", &json!(null), &mut sim).expect("须认领"),
            "[7, 8, 9]"
        );
        sim.reset();
        assert_eq!(
            dispatch("getDataCaptureIdList", &json!(null), &mut sim).expect("须认领"),
            "[7, 8, 9]",
            "reset 只清样本、id 集合=当前路网集合（`CONSENSUS.md` §2.2 推论 A）"
        );
    }

    /// 检测器族 4 条命令的名字（本票认领 **1** 条，随票递增到 4）。
    const DETECTOR_COMMANDS: [&str; 4] = [
        "getDataCaptureIdList",
        "getSingleDataCaptureInfo",
        "getMultipleDataCapturesInfo",
        "getAllDataCapturesInfo",
    ];

    /// 验收 5（AC5，认领边界·正例）：本票恰好认领 1 条。
    ///
    /// 形状照 `lane_api::dispatch_claims_all_six_lane_commands`：认领的必须给出
    /// **非兜底串**；本票阶段另外 3 条必须 `None`（仍回 `未实现`）。
    #[test]
    fn dispatch_claims_exactly_one_detector_command_in_this_ticket() {
        let mut sim = sim_with_points(&three_points());

        let claimed: Vec<&str> = DETECTOR_COMMANDS
            .iter()
            .copied()
            .filter(|f| dispatch(f, &json!({}), &mut sim).is_some())
            .collect();
        assert_eq!(
            claimed,
            vec!["getDataCaptureIdList"],
            "本票认领集合必须恰好是这 1 条（T-414/T-415 各追加自己的命令后同步扩本断言）"
        );

        // 认领的那条不得落回兜底串（落了就说明其实没认领）
        let resp = dispatch("getDataCaptureIdList", &json!({}), &mut sim).expect("须认领");
        assert_ne!(resp, "请求失败：未实现 getDataCaptureIdList");
        assert_eq!(resp, "[7, 8, 9]");
    }

    /// 验收 5（AC5，认领边界·负例）：其它族命令与未知命令一律 `None`。
    #[test]
    fn dispatch_does_not_claim_other_families_or_unknown_commands() {
        let mut sim = sim_with_points(&three_points());
        for func in [
            // 路段族（road_api）
            "getEdgeIdList",
            "getSingleEdgeInfo",
            "getAllEdgesInfo",
            // 车道族（lane_api）
            "getLaneIdList",
            "setLaneOpen",
            // 车辆/信号族
            "getAllVehiclesInfo",
            "getSingleVehicleInfo",
            "getSimulationTime",
            "start",
            "simulationStep",
            // 本票**不认领**的 3 条检测器族命令（T-414 / T-415 接管）
            "getSingleDataCaptureInfo",
            "getMultipleDataCapturesInfo",
            "getAllDataCapturesInfo",
            // 未知命令
            "不存在的命令",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }
}
