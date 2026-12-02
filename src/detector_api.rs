//! 检测器族（数据采集点）的协议层。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` / `road_api::dispatch` /
//! `lane_api::dispatch` 同签名同语义：`None` = 这条命令不归本模块，
//! 交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//!
//! ## 认领集合（随票递增 1 → 2 → 4，`spec.md` §13）
//!
//! | 票 | 命令 | 状态 |
//! |---|---|---|
//! | T-413 | `getDataCaptureIdList` | 已认领 |
//! | T-414（本票） | `getSingleDataCaptureInfo` | **新认领（合计 2 条）** |
//! | T-415 | `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo` | 不认领（仍回 `未实现`） |
//!
//! ## 本票特意**不**做的事
//!
//! - **不实现跨 `start` 累积**：`id_list()` 的数据源是当前路网的采集点集合
//!   （`CONSENSUS.md` §2.2：累积是原版 `Director.clear()` 漏清的副作用，本架构不可达）。
//! - **`getDataCaptureIdList` 不组装 JSON**：它返回 Java `ArrayList.toString()` 文本，
//!   由 `crate::proto_util::java_list` 唯一构造（逗号 + 一个空格、无引号）。
//! - **不把窗口聚合与采样侧合并**：`getSingleDataCaptureInfo` 的 `vehicleAverageSpeed`
//!   是**按车数加权**（`Σ(avg×num)/Σnum`，`DataCaptureRetrieval:62-72`），
//!   采样侧是**按车等权**（`avg_n = (avg_{n-1}(n-1)+v_n)/n`）。两者口径不同，
//!   `spec.md` §6.2 明确要求**不得合并实现**（`detector::CapturePoint::record` 是写侧，
//!   本模块的 `window_average_speed` 是读侧）。

use serde_json::{json, Value};

use crate::detector::CapturePoint;
use crate::proto_util::{fail_with, int_param, java_list, round_float, string_list};
use crate::sim::Simulator;

/// 检测器族失败串前缀的**唯一声明点**（`spec.md` §6.2 修订日志 R-a：全族只有 1 个前缀）。
///
/// 本票首次声明 —— 因为本票是它的**首个写入点**（`getSingleDataCaptureInfo` 的 5 段校验）。
/// `getDataCaptureIdList` 无失败路径，不使用它。
mod prefix {
    /// `getSingleDataCaptureInfo` / `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo`
    /// 的统一失败前缀（`获取数据采集点信息失败：`，全角冒号）。
    pub const DC_INFO: &str = "获取数据采集点信息失败：";
}

/// 检测器族协议入口：认领则返回响应文本，不认领返回 `None`。
///
/// 形状与 4 个既有协议 module **逐字同构**（`server.rs` 的 `.or_else` 链直接用）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getDataCaptureIdList" => Some(get_data_capture_id_list(sim)),
        "getSingleDataCaptureInfo" => Some(get_single_data_capture_info(params, sim)),
        // 未认领的命令交回 `server::dispatch` 的既有兜底（`请求失败：未实现 <func>`）。
        // T-415 在这里追加 `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo`。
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

// ---------------------------------------------------------------- 读 2：getSingleDataCaptureInfo

/// `getSingleDataCaptureInfo`（`DataCaptureRetrieval.getSingleDataCaptureInfo:80-119`）。
///
/// **校验顺序 5 段，不可换**（源码逐行）：
///
/// | 段 | 源码 | 条件 | 内层消息 |
/// |---|---|---|---|
/// | 1 | `:82-84` | id 不在采集点表 | `数据采集点{id}不存在` |
/// | 2 | `:85-87` | `attributes` 不是 `List` | `attributes不是列表类型` |
/// | 3 | `:89-91` | **任一**元素不是 `String` | `attributes中包含非字符串类型` |
/// | 4 | `:32-34`（经 `:108`/`:112`） | 求值统计属性时 `interval <= 0` | `时间间隔{interval}非正整数` |
/// | 5 | `:35-37` | 同上，`interval > time` | `时间间隔{interval}大于当前仿真时间{time}，数据尚未统计` |
///
/// **段 3 是「全量预检」**（`attributeRaw.stream().allMatch(String.class::isInstance)`，
/// 发生在遍历之前）⇒ 只要数组里**任一**元素不是字符串，就一定报
/// `attributes中包含非字符串类型`，**哪怕**前面还有会触发 interval 报错的统计属性。
/// 这是 AC1③ 判别对钉住的唯一性质。
///
/// **段 4/5 是惰性的**：只写在两个统计属性的求值分支里 ⇒
/// `edgeId` / `laneId` 在 `time = 0` 且 `interval = 1` 时**照常返回**（AC2），
/// 而 `vehicleNumber` / `vehicleAverageSpeed` 各自查一次（AC1③ 对照组）。
///
/// **未知属性**在遍历到它时才报 `未知数据采集点参数请求: {attr}`（冒号 + 一个空格）；
/// 因此若统计属性排在未知属性之前，interval 的错会先出（票面「不得使用」第 4 条）。
fn get_single_data_capture_info(params: &Value, sim: &Simulator) -> String {
    // 段 1：id 必须存在（先于 attributes 与 interval）
    let id = match int_param(params, "dataCaptureId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::DC_INFO, e),
    };
    let Some(point) = sim.detector.point(id) else {
        return fail_with(prefix::DC_INFO, format_args!("数据采集点{id}不存在"));
    };
    // 段 2 + 段 3：是不是数组、且**全部**元素是字符串（全量预检）
    let attributes = match string_list(params, "attributes") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::DC_INFO, e),
    };

    let time = sim.time.round() as i32;
    let mut result = serde_json::Map::new();
    for attribute in attributes {
        match attribute.as_str() {
            // 位置属性：**不查 interval**（源码 :99-106 直接 put 字段）
            "edgeId" => {
                result.insert("edgeId".to_string(), json!(point.road_no()));
            }
            "laneId" => {
                result.insert("laneId".to_string(), json!(point.lane_no()));
            }
            // 统计属性：各自查 interval（段 4 段 5 在这里才发生）
            "vehicleNumber" | "vehicleAverageSpeed" => {
                let interval = match int_param(params, "interval") {
                    Ok(v) => v,
                    Err(e) => return fail_with(prefix::DC_INFO, e),
                };
                if let Err(e) = check_interval(interval, time) {
                    return fail_with(prefix::DC_INFO, e);
                }
                if attribute == "vehicleNumber" {
                    result.insert(
                        "vehicleNumber".to_string(),
                        json!(window_vehicle_number(point, interval, time)),
                    );
                } else {
                    result.insert(
                        "vehicleAverageSpeed".to_string(),
                        json!(window_average_speed(point, interval, time)),
                    );
                }
            }
            other => {
                return fail_with(
                    prefix::DC_INFO,
                    format_args!("未知数据采集点参数请求: {other}"),
                );
            }
        }
    }
    // `serde_json::Map` 是 BTreeMap（字典序）；原版是 HashMap 的桶序 —— **两者都不是契约**
    //（`CONSENSUS.md` §2.3 (b′)：不锁键序，对拍按 json_semantic 比）。
    Value::Object(result).to_string()}

/// 段 4 + 段 5：`interval` 的两道校验（`DataCaptureRetrieval:32-37` / `:55-60`）。
fn check_interval(interval: i32, time: i32) -> Result<(), String> {
    if interval <= 0 {
        return Err(format!("时间间隔{interval}非正整数"));
    }
    if interval > time {
        return Err(format!(
            "时间间隔{interval}大于当前仿真时间{time}，数据尚未统计"
        ));
    }
    Ok(())
}

/// `interval` 窗口内的车数求和（`DataCaptureRetrieval.getDataCaptureVehicleNumber:38-44`）。
///
/// 窗口 = `time-interval+1 ..= time`（`for (i = interval-1; i >= 0; --i)` ⇒ `time-i`），
/// **缺键跳过** —— 本实现用 `num_at` 的「未记录 ⇒ 0」，与 `containsKey` 跳过等价
/// （已记录秒的计数恒 `>= 1`）。
fn window_vehicle_number(point: &CapturePoint, interval: i32, time: i32) -> i32 {
    let mut sum = 0;
    for i in (0..interval).rev() {
        sum += point.num_at(time - i);
    }
    sum
}

/// `interval` 窗口内的**按车数加权**均速（`DataCaptureRetrieval.getDataCaptureVehicleAverageSpeed:61-73`）：
///
/// ```java
/// float sumSpeed = 0.0f;
/// for (i = interval-1; i >= 0; --i) {
///     if (!avg.containsKey(time - i)) continue;
///     sum += num.get(time - i);
///     sumSpeed += (float)(avg.get(time - i) * (double)num.get(time - i));   // 乘积 f64 → f32 累加
/// }
/// if (sum == 0) return roundFloat(-1.0f, 4);
/// return roundFloat(sumSpeed / (float)sum, 4);
/// ```
///
/// ⚠ **与采样侧不是同一口径**：这里是 `Σ(avg×num)/Σnum`（按车数加权），
/// 采样侧 `CapturePoint::record` 是 `(avg(n-1)+v)/n`（按车等权）。**不得合并实现**
/// （`spec.md` §6.2 的 ⚠ 行）：手算 `sec2=3×30、sec3=1×10` ⇒ 这里得 `25.0`，
/// 若误用「逐秒均值再平均」会得 `20.0`。
fn window_average_speed(point: &CapturePoint, interval: i32, time: i32) -> f64 {
    let mut sum: i32 = 0;
    let mut sum_speed: f32 = 0.0;
    for i in (0..interval).rev() {
        let sec = time - i;
        // 原版只对「均速表里有该秒」的秒累加（`containsKey` 在累加之前）
        if let Some(avg) = point.avg_at(sec) {
            let num = point.num_at(sec);
            sum += num;
            // 乘积在 f64（`avg` 是 Double、`num` 被 `(double)` 提升），再转 f32 累加到 f32
            sum_speed += (avg * f64::from(num)) as f32;
        }
    }
    if sum == 0 {
        return round_float(-1.0, 4);
    }
    // `sumSpeed / (float)sum` —— f32 除法
    round_float(f64::from(sum_speed / sum as f32), 4)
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

    /// 验收 5（AC5，认领边界·正例）：本票阶段恰好认领 **2** 条（T-413 的 1 条 + 本票 1 条）。
    ///
    /// 形状照 `lane_api::dispatch_claims_all_six_lane_commands`：认领的必须给出
    /// **非兜底串**；T-415 的两条必须仍 `None`（仍回 `未实现`）。
    /// 认领集合随票递增 2 → 4，每票同步扩本断言（AC8）。
    #[test]
    fn dispatch_claims_exactly_two_detector_commands_in_this_ticket() {
        let mut sim = sim_with_points(&three_points());

        let claimed: Vec<&str> = DETECTOR_COMMANDS
            .iter()
            .copied()
            .filter(|f| dispatch(f, &json!({}), &mut sim).is_some())
            .collect();
        assert_eq!(
            claimed,
            vec!["getDataCaptureIdList", "getSingleDataCaptureInfo"],
            "本票认领集合必须恰好是这 2 条（T-415 接管剩下 2 条后同步扩本断言）"
        );

        // 认领的两条都不得落回兜底串（落了就说明其实没认领）
        for func in claimed {
            let resp = dispatch(func, &json!({}), &mut sim).expect("须认领");
            assert_ne!(resp, format!("请求失败：未实现 {func}"));
        }
        assert_eq!(
            dispatch("getDataCaptureIdList", &json!({}), &mut sim).expect("须认领"),
            "[7, 8, 9]"
        );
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
            // 本票**不认领**的 2 条检测器族命令（T-415 接管）
            "getMultipleDataCapturesInfo",
            "getAllDataCapturesInfo",
            // 未知命令
            "不存在的命令",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }

    // ============ T-414：getSingleDataCaptureInfo 的 5 段校验 / 惰性求值 / 窗口聚合 ============
    //
    // 期望值来源：源码 `DataCaptureRetrieval.getSingleDataCaptureInfo:80-119` 与
    // `getDataCaptureVehicleNumber:38-44` / `…AverageSpeed:61-73` 的**逐行字面**
    //（错误串逐字、窗口 `time-interval+1..=time`、加权口径 `Σ(avg×num)/Σnum`），
    // 以及 lead 实跑原版 jar 的补测（AC1③ 判别对，`evidence/probe-findings.md` §2.2）。
    // 全部 hermetic：内存构造 `Network` + 内存写样本，不读 `runs/`、不连网络。

    /// 单点构型：`dcNo=7 @ road1/lane1/loc 50.0`（AC1–AC7 共用）。
    fn sim_one_point() -> Simulator {
        sim_with_points(&[(7, 1, 1, 50.0)])
    }

    /// 发一条 `getSingleDataCaptureInfo` 并取回响应文本（未被认领即 panic）。
    fn single(sim: &mut Simulator, params: Value) -> String {
        dispatch("getSingleDataCaptureInfo", &params, sim)
            .expect("本票必须认领 getSingleDataCaptureInfo")
    }

    /// 把响应解析成 JSON（顺带断言它**是**合法 JSON）。
    fn parse(resp: &str) -> Value {
        serde_json::from_str(resp)
            .unwrap_or_else(|e| panic!("响应必须是合法 JSON，实得 {resp:?}（{e}）"))
    }

    /// 验收 1（AC1 / SC1）：**5 段校验顺序**逐段锁定，顺序不可换。
    ///
    /// 每条断言都配了「若顺序反了会得到什么」的理由；③ 的判别对是本票命门。
    #[test]
    fn ac1_validation_order_matches_source() {
        let pf = prefix::DC_INFO;
        let mut sim = sim_one_point();

        // ① 段1（id）先于段4（interval）：坏 id + 坏 interval ⇒ 报 id
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 999, "interval": -5, "attributes": ["edgeId"]})),
            format!("{pf}数据采集点999不存在"),
            "段1 必须先用；否则会先报 interval"
        );

        // ② 段2（attributes 是不是列表）先于段4：非列表 + 坏 interval ⇒ 报类型
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": -5, "attributes": "edgeId"})),
            format!("{pf}attributes不是列表类型"),
            "段2 必须在前；否则会先报 interval"
        );

        // ③ 判别对（两条都要 —— 缺一条就退化成恒绿）
        // ③a 数组含非字符串 ⇒ **全量预检先报**（尽管 vehicleNumber 会触发 interval 错）
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": -5, "attributes": ["vehicleNumber", 7]})),
            format!("{pf}attributes中包含非字符串类型"),
            "段3 的 allMatch 在遍历之前 ⇒ 非字符串先报（逐元素惰性实现会报 interval ⇒ 红）"
        );
        // ③b 全字符串 + 同坏 interval ⇒ 这时才轮到 interval
        //     证明 ③a 不是「无条件先报非字符串」（那就是把段3 写成了段1.5）
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": -5, "attributes": ["vehicleNumber", "edgeId"]})),
            format!("{pf}时间间隔-5非正整数"),
            "全字符串时才轮到段4；若这里报非字符串，说明段3 被写成了无条件"
        );

        // ③ 附加实测样本（原两个实测串相同，区分不出两条路径 —— 故必须配 ③a/③b）
        for attrs in [json!([7]), json!(["edgeId", 7])] {
            assert_eq!(
                single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": attrs.clone()})),
                format!("{pf}attributes中包含非字符串类型"),
                "attributes={attrs} ⇒ 非字符串类型"
            );
        }

        // ④ 段4：interval <= 0（time >= 1，确保不是段5 拦的）
        sim.time = 1.0;
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 0, "attributes": ["vehicleNumber"]})),
            format!("{pf}时间间隔0非正整数"),
            "段4：非正整数"
        );
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": -5, "attributes": ["vehicleAverageSpeed"]})),
            format!("{pf}时间间隔-5非正整数"),
            "段4 对两个统计属性都生效"
        );

        // ⑤ 段5：interval > time（time = 0 时 interval = 1）
        let mut sim0 = sim_one_point();
        assert_eq!(
            single(&mut sim0, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["vehicleNumber"]})),
            format!("{pf}时间间隔1大于当前仿真时间0，数据尚未统计"),
            "段5：窗口还没攒够"
        );
    }

    /// 验收 2（AC2 / SC2）：统计量才查 interval，**位置属性不查**（懒求值）。
    ///
    /// `time = 0`、`interval = 1` 时：`["edgeId"]` 正常返回，`["vehicleNumber"]` 报段5。
    /// 「先校验 interval 再遍历属性」的实现在第一条上必红。
    #[test]
    fn ac2_statistical_attributes_validate_interval_lazily() {
        let mut sim = sim_one_point(); // time = 0
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId"]})),
            r#"{"edgeId":1}"#,
            "位置属性在 time=0 时必须正常返回（源码 :99-102 不查 interval）"
        );
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["laneId"]})),
            r#"{"laneId":1}"#,
            "laneId 同样不查 interval"
        );
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["vehicleNumber"]})),
            format!("{}时间间隔1大于当前仿真时间0，数据尚未统计", prefix::DC_INFO),
            "统计属性在同样入参下必须报段5"
        );
        // 同一请求里位置属性在前：报错来自后面的统计属性（顺序遍历）
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", "vehicleNumber"]})),
            format!("{}时间间隔1大于当前仿真时间0，数据尚未统计", prefix::DC_INFO),
        );
    }

    /// 验收 3（AC3 / SC3）：无样本 ⇒ `vehicleAverageSpeed` 是 **`-1.0`（含 `.0`）**、`vehicleNumber` 是 `0`。
    #[test]
    fn ac3_average_speed_sentinel_is_minus_one_float() {
        let mut sim = sim_one_point();
        sim.time = 1.0;
        let resp = single(
            &mut sim,
            json!({"dataCaptureId": 7, "interval": 1,
                   "attributes": ["vehicleNumber", "vehicleAverageSpeed"]}),
        );
        assert!(
            resp.contains(r#""vehicleAverageSpeed":-1.0"#),
            "哨兵必须带 `.0`（输出 -1 即红），实得 {resp}"
        );
        assert!(
            !resp.contains(r#""vehicleAverageSpeed":-1,"#),
            "不得输出整数 -1，实得 {resp}"
        );
        assert!(
            resp.contains(r#""vehicleNumber":0"#),
            "无车 ⇒ 整数 0，实得 {resp}"
        );
    }

    /// 验收 4（AC4 / SC4）：`time = 40`、无车、4 个属性全取 ⇒ 键集合与值/类型精确。
    ///
    /// **不比键序**（`serde_json::Map` 是字典序、原版是桶序，两者都不是契约）。
    #[test]
    fn ac4_full_attribute_set_has_exact_keys_values_and_types() {
        let mut sim = sim_one_point();
        sim.time = 40.0;
        let params = json!({"dataCaptureId": 7, "interval": 1,
                            "attributes": ["edgeId", "laneId", "vehicleNumber", "vehicleAverageSpeed"]});
        let text = single(&mut sim, params);
        let v = parse(&text);
        let obj = v.as_object().expect("单层 JSON 对象");

        let keys: BTreeSet<&str> = obj.keys().map(|k| k.as_str()).collect();
        assert_eq!(
            keys,
            BTreeSet::from(["edgeId", "laneId", "vehicleNumber", "vehicleAverageSpeed"]),
            "键集合必须恰好这 4 个（不比键序）"
        );
        assert_eq!(obj["edgeId"], json!(1), "edgeId ← road_no");
        assert_eq!(obj["laneId"], json!(1), "laneId ← lane_no");
        assert_eq!(obj["vehicleNumber"], json!(0), "无车 ⇒ 0");
        assert_eq!(obj["vehicleAverageSpeed"], json!(-1.0), "无车 ⇒ -1.0");

        // 类型判别（AC4 明确要求）：avg 浮点、num 整数
        assert!(obj["vehicleAverageSpeed"].is_f64(), "vehicleAverageSpeed 必须是浮点");
        assert!(obj["vehicleNumber"].is_i64(), "vehicleNumber 必须是整数");
        assert!(!obj["vehicleNumber"].is_f64(), "vehicleNumber 不得是浮点");
        // 文本层复核（`-1` 会在此红）
        assert!(text.contains(r#""vehicleAverageSpeed":-1.0"#), "文本必须是 -1.0，实得 {text}");
    }

    /// 验收 5（AC5 / SC5）：未知属性 ⇒ `未知数据采集点参数请求: {attr}`（冒号后**一个空格**）。
    #[test]
    fn ac5_unknown_attribute_reports_with_one_space_after_colon() {
        let mut sim = sim_one_point();
        sim.time = 1.0;
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", "nope"]})),
            format!("{}未知数据采集点参数请求: nope", prefix::DC_INFO),
            "冒号后必须恰好一个空格"
        );
    }

    /// 验收 6（AC6）：`interval` 窗口是**按车数加权**（`Σ(avg×num)/Σnum`），手算期望值。
    ///
    /// 样本（采集点表的写入入口手工造）：`sec1` 1 辆 20、`sec2` **3 辆 30**、`sec3` 1 辆 10，`time = 3`。
    /// - `interval=1` ⇒ 窗口 `{3}` ⇒ num=1、avg=10.0
    /// - `interval=2` ⇒ 窗口 `{2,3}` ⇒ num=4、avg=(30×3+10×1)/4 = **25.0**
    /// - `interval=3` ⇒ 窗口 `{1,2,3}` ⇒ num=5、avg=(20×1+30×3+10×1)/5 = **24.0**
    ///
    /// 区分力：**按秒等权**会得 `(30+10)/2 = 20.0` ⇒ 红；把采样侧的按车等权照搬也会红。
    #[test]
    fn ac6_window_average_is_weighted_by_vehicle_count() {
        let mut sim = sim_one_point();
        for (sec, speed, times) in [(1, 20.0, 1), (2, 30.0, 3), (3, 10.0, 1)] {
            for _ in 0..times {
                // `DetectorTable::sample` 是采样侧的唯一写入入口（与仿真钩子共用）
                sim.detector.sample(1, 1, 0.0, 100.0, speed, sec);
            }
        }
        sim.time = 3.0;

        let at = |sim: &mut Simulator, interval: i32| -> (i64, f64) {
            let v = parse(&single(
                sim,
                json!({"dataCaptureId": 7, "interval": interval,
                       "attributes": ["vehicleNumber", "vehicleAverageSpeed"]}),
            ));
            (
                v["vehicleNumber"].as_i64().expect("num 是整数"),
                v["vehicleAverageSpeed"].as_f64().expect("avg 是浮点"),
            )
        };
        assert_eq!(at(&mut sim, 1), (1, 10.0), "interval=1 ⇒ 窗口 {{3}}：1 辆 10 m/s");
        assert_eq!(
            at(&mut sim, 2),
            (4, 25.0),
            "interval=2 ⇒ (30×3 + 10×1)/4 = 25.0（按秒等权会得 20.0 ⇒ 红）"
        );
        assert_eq!(
            at(&mut sim, 3),
            (5, 24.0),
            "interval=3 ⇒ (20×1 + 30×3 + 10×1)/5 = 24.0"
        );
    }

    /// 验收 7（AC7，帧消毒 falsify）：失败消息**原样回显**用户可控内容（含裸换行）。
    ///
    /// 消毒是**封帧层**的职责，本层不得预先替换（否则与既有 4 族行为不一致、且丢信息）：
    /// 1. 本层：`a\nb` 必须原样出现在响应里（下面断言）；
    /// 2. 封帧层：`server::tests::frame_response_is_exactly_one_line` 已断言 `\r`/`\n`
    ///    被换成空格 ⇒ 一条响应只带帧尾一个换行。
    ///
    /// 两半合起来才是 AC7 的「仍是一行」；真 socket 端到端复核见证据文件。
    #[test]
    fn ac7_failure_message_echoes_user_content_verbatim() {
        let mut sim = sim_one_point();
        sim.time = 1.0;
        let resp = single(
            &mut sim,
            json!({"dataCaptureId": 7, "interval": 1, "attributes": ["a\nb"]}),
        );
        assert!(
            resp.contains("a\nb"),
            "本层不得预先消毒（消毒归 server::frame_response），实得 {resp:?}"
        );        assert_eq!(
            resp,
            format!("{}未知数据采集点参数请求: a\nb", prefix::DC_INFO),
            "失败串其余部分逐字"
        );
    }
}
