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
//! | T-414 | `getSingleDataCaptureInfo` | 已认领 |
//! | T-415 | `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo` | **认领 ⇒ 认领集合满 4 条** |
//!
//! ## 两条退化命令（**看起来像 bug 的契约**）
//!
//! `getMultipleDataCapturesInfo` 传空列表得 `{}`、传非空列表得
//! `数据采集点[7, 8]不存在`（**哪怕这些采集点真实存在**）；`getAllDataCapturesInfo`
//! **永远**返回 `{}`。这不是没写完，而是忠实复刻：两条命令查的是 `DataCapture` 的
//! 「速度样本表」，该表在原版**恒空**（唯一写入点零调用点）。
//! 结构解释见 [`speed_sample_table`]；「修好」它们会让训练端拿到与预期不符的响应。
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

use std::collections::BTreeMap;

use serde_json::{json, Value};

use crate::attr_query::{attr_names, unknown_attr, UnknownPolicy};
use crate::detector::CapturePoint;
use crate::java_number::round_float;
use crate::proto_util::{fail_with, int_list, int_param, java_list};
use crate::sim::Simulator;

/// 检测器族失败串前缀的**唯一声明点**（`spec.md` §6.2 修订日志 R-a：全族只有 1 个前缀）。
///
/// 本票首次声明 —— 因为本票是它的**首个写入点**（`getSingleDataCaptureInfo` 的 5 段校验）。
/// `getDataCaptureIdList` 无失败路径，不使用它。
mod prefix {
    /// `getSingleDataCaptureInfo` / `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo`
    /// 的**域内**失败前缀（`获取数据采集点信息失败：`，全角冒号）。
    ///
    /// 只用于域内错误（点不存在 / `attributes` 形态 / `interval` 取值 / 未知属性）。
    /// **参数解析失败不走这里** —— 见 [`REQUEST`]。
    pub const DC_INFO: &str = "获取数据采集点信息失败：";

    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；**不带**族前缀）。
    ///
    /// 契约三处同句（`spec.md` §3.2 第 3 行 · `CONSENSUS.md` §1.2 / §7 G6 ·
    /// `PROJECT_REFERENCE.md` §4 #22 用户裁决 D3）：缺必填键 / 键值不可转 ⇒
    /// `请求失败：<键名>不是数字类型`。与 `server.rs` 的既有兜底
    /// `请求失败：未实现 <func>` 同前缀（同一句法、不同正文）。
    ///
    /// **T-801-09a 起改为 `pub use`**（原为 4 份逐字副本之一，TD-51 第二阶段收敛）：
    /// 常量本体已上提到 [`crate::proto_util::REQUEST`]，本行只做再导出 ⇒
    /// 调用点 `prefix::REQUEST` **一字未改**（本文件 + 另三族共 4 处引用面）。
    pub use crate::proto_util::REQUEST;
}

/// 内层错误的**类别** —— 决定外层加哪个前缀（`spec.md` §3.2 第 3 行 / D3 裁决）。
///
/// - [`InfoError::Param`] = **外层派发器的前置解析失败** ⇒ 外层加 `请求失败：`，**不带**族前缀；
/// - [`InfoError::Domain`] = **`FutureTask` 内部抛出的 `IllegalArgumentException`**（含键值形态校验）
///   ⇒ 外层加族前缀 `获取数据采集点信息失败：`。
///
/// **分界线由源码结构决定，不由「哪个 helper」决定**（`socket/ClientRequest.java:1429-1490`）：
///
/// | 键 | 原版形态 | 失败点 | 前缀 |
/// |---|---|---|---|
/// | `dataCaptureId` | `Integer.parseInt(p.get(..).toString()…)` | 派发器**外层**（`FutureTask` 之前） | `请求失败：` |
/// | `interval` | 同上（三条命令外层各解析一次） | 派发器**外层** | `请求失败：` |
/// | `dataCaptureIdList` | `Object x = p.get(..)`，**外层零校验**；`instanceof List` 在 Impl 内 | `FutureTask` **内部** | 族前缀 |
/// | `attributes` | `Object x = p.get(..)`，**外层零校验**；`instanceof List` 在 Impl 内 | `FutureTask` **内部** | 族前缀 |
///
/// 佐证：`DataCaptureRetrieval` 的 4 处抛错**全是同一种** `IllegalArgumentException`（`数据采集点…不存在`
/// / `attributes不是列表类型` / `attributes中包含非字符串类型` / `未知数据采集点参数请求` /
/// `dataCaptureIdList不是列表类型` / `dataCaptureIdList中包含非数字类型`），
/// 由派发器内层 `catch (IllegalArgumentException e)` 统一加族前缀 —— 其中就包含
/// **列表形态两类**。故 `dataCaptureIdList不是列表类型` 必须走族前缀
/// （`spec.md` §6.3 表首行逐字如此，`tools/proto_smoke.py:1638` 亦如此断言）。
///
/// 为什么 `Integer` 两键不同：派发器在 `FutureTask` **之前**就 `Integer.parseInt`，其
/// `NullPointerException` / `NumberFormatException` 逃出族前缀的 `catch` ⇒ 原版关连接；
/// D3 只把**这一类**改写成错误串（并因此指定了它自己的前缀）。
/// `signal_api` 有同一分法的先例：`:372` 的 `请求失败：trafficLightId不是数字类型`
/// 与 `:293` 的 `获取信号灯信息失败：attributes不是列表类型` 并存。
#[derive(Debug)]
enum InfoError {
    /// 派发器外层前置解析失败（`dataCaptureId` / `interval`）⇒ `请求失败：<键名>…`。
    Param(String),
    /// `FutureTask` 内部抛错（含 `dataCaptureIdList` / `attributes` 的列表形态）⇒ 族前缀。
    Domain(String),
}

impl InfoError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Domain(inner) => fail_with(prefix::DC_INFO, inner),
        }
    }
}

/// 本族命令处理函数的统一签名：`(参数对象, 仿真器) -> 响应文本`。
pub(crate) type Handler = fn(&Value, &mut Simulator) -> String;

/// `getDataCaptureIdList` 的表内 handler：实现只读 `&Simulator`，适配统一 `Handler` 签名。
fn get_data_capture_id_list_handler(_params: &Value, sim: &mut Simulator) -> String {
    get_data_capture_id_list(sim)
}

/// `getSingleDataCaptureInfo` 的表内 handler：实现只读 `&Simulator`，适配统一 `Handler` 签名。
fn get_single_data_capture_info_handler(params: &Value, sim: &mut Simulator) -> String {
    get_single_data_capture_info(params, sim)
}

/// `getMultipleDataCapturesInfo` 的表内 handler：实现只读 `&Simulator`，适配统一 `Handler` 签名。
fn get_multiple_data_captures_info_handler(params: &Value, sim: &mut Simulator) -> String {
    get_multiple_data_captures_info(params, sim)
}

/// `getAllDataCapturesInfo` 的表内 handler：实现只读 `&Simulator`，适配统一 `Handler` 签名。
fn get_all_data_captures_info_handler(params: &Value, sim: &mut Simulator) -> String {
    get_all_data_captures_info(params, sim)
}

/// 本族**命令表**：`命令名 → 处理函数`，[`dispatch`] 的唯一分派来源（T-128G）。
///
/// 表内 4 条即本族认领集合（T-413/T-414/T-415 全部落地）。
pub(crate) const COMMANDS: &[(&str, Handler)] = &[
    ("getDataCaptureIdList", get_data_capture_id_list_handler),
    ("getSingleDataCaptureInfo", get_single_data_capture_info_handler),
    ("getMultipleDataCapturesInfo", get_multiple_data_captures_info_handler),
    ("getAllDataCapturesInfo", get_all_data_captures_info_handler),
];

/// 检测器族协议入口：查 [`COMMANDS`] 表，命中则调该条 handler 返回 `Some(响应文本)`。
///
/// 不认领返回 `None`，交回 `server::dispatch` 的既有兜底（`请求失败：未实现 <func>`）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    let (_, handler) = COMMANDS.iter().find(|(name, _)| *name == func)?;
    Some(handler(params, sim))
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
    java_list(&sim.protocol_detector_ids())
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
///
/// **两类前缀，不可混**（`spec.md` §3.2 第 3 行 · `CONSENSUS.md` §7 G6 ·
/// `PROJECT_REFERENCE.md` §4 #22 裁决 D3）：
/// - 上表 5 段的**域内**错误 ⇒ `获取数据采集点信息失败：{内层消息}`（族前缀）；
/// - `dataCaptureId` / `interval` **取不到或不可转**（原版 `Integer.parseInt` 抛异常）⇒
///   `请求失败：{键名}不是数字类型`，**不带**族前缀。分类逻辑见 [`InfoError`]。
fn get_single_data_capture_info(params: &Value, sim: &Simulator) -> String {
    match single_info_for_param(params, sim) {
        Ok(value) => value.to_string(),
        Err(e) => e.render(),
    }
}

/// 派发器**外层**对 `interval` 的前置解析（三条采集点命令各一次）。
///
/// 源码依据：`socket/ClientRequest.java:1431`（`getSingleDataCaptureInfo`）/
/// `:1455`（`getMultipleDataCapturesInfo`）/ `:1478`（`getAllDataCapturesInfo`）三处都在
/// **派发器外层、`FutureTask` 构造之前**无条件 `Integer.parseInt(p.get("interval")…)`。
/// 因此缺键 / 非数字会直接抛 `NullPointerException` / `NumberFormatException`，逃出 Impl 内的
/// `catch (IllegalArgumentException)` ⇒ 原版**关连接**；按 D3 裁决改写成
/// `请求失败：interval不是数字类型`（由 [`InfoError::Param`] 渲染，不带族前缀）。
///
/// **位置先于一切形态校验**：`dataCaptureId` 之后（同 :1430-1431 的先后）、`attributes` 与
/// `dataCaptureIdList` 的 `instanceof` 之前 —— 故 `attributes=["edgeId"]` 这种「根本用不到
/// `interval`」的请求也照报（判据见 `ac1_validation_order_matches_source` 的段 0）。
///
/// **只解析、不校验取值**：`<= 0` 与 `> time` 仍只归 [`check_interval`]（段 4 / 段 5），
/// 而 `getMultiple` / `getAll` **永不**做那两道 —— 否则 `getAll` 的 `interval=0` 会从 `{}`
/// 变成错误串，与源码 `:149-156` 相反（`spec.md` §8.4 第 2 条理由）。
fn precheck_interval(params: &Value) -> Result<(), InfoError> {
    int_param(params, "interval")
        .map(|_| ())
        .map_err(InfoError::Param)
}

/// `getSingleDataCaptureInfo` 的内层形态：从 `params` 取 id 与 `interval`，再交给 [`single_info`]。
///
/// **外层两步解析的顺序即源码顺序**（`socket/ClientRequest.java:1430-1431`）：
/// `dataCaptureId` 先、`interval` 后。两者都属 [`InfoError::Param`]（`请求失败：`，
/// **不带**族前缀）—— 它们在原版是 `Integer` 形参、在 `FutureTask` 之前就 `parseInt`。
///
/// 返回**未加前缀**的分类错误（见 [`InfoError`]）；前缀只由 [`InfoError::render`] 加一次。
fn single_info_for_param(params: &Value, sim: &Simulator) -> Result<Value, InfoError> {
    let id = int_param(params, "dataCaptureId").map_err(InfoError::Param)?;
    precheck_interval(params)?;
    single_info(id, params, sim)
}

/// 按给定 id 装配单点信息（**两条退化命令的存活分支也走这里**，保证只有一份装配逻辑）。
///
/// 5 段校验顺序与惰性求值见调用方 [`get_single_data_capture_info`] 的文档；
/// 本函数把内层消息按 [`InfoError`] 分类后向上传，不做任何包装。
fn single_info(id: i32, params: &Value, sim: &Simulator) -> Result<Value, InfoError> {
    // 段 1：id 必须存在（先于 attributes 与 interval）
    let Some(point) = sim.protocol_detector_point(id) else {
        return Err(InfoError::Domain(format!("数据采集点{id}不存在")));
    };
    // 段 2 + 段 3：是不是数组、且**全部**元素是字符串（全量预检）
    let attributes = attr_names(params, UnknownPolicy::Lazy).map_err(InfoError::Domain)?;

    let time = sim.protocol_time().round() as i32;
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
            // 统计属性：各自查 interval 的**取值**（段 4 段 5 在这里才发生）。
            // 键本身的解析已由入口 [`precheck_interval`] 做过（票 25）⇒ 这里的 `?` 结构上
            // 不可达；保留它是为了不让「取值校验」与「键解析」在两处各写一份。
            "vehicleNumber" | "vehicleAverageSpeed" => {
                let interval = int_param(params, "interval").map_err(InfoError::Param)?;
                check_interval(interval, time).map_err(InfoError::Domain)?;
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
            other => return Err(InfoError::Domain(unknown_attr("数据采集点", other))),
        }
    }
    // `serde_json::Map` 是 BTreeMap（字典序）；原版是 HashMap 的桶序 —— **两者都不是契约**
    //（`CONSENSUS.md` §2.3 (b′)：不锁键序，对拍按 json_semantic 比）。
    Ok(Value::Object(result))
}

// ---------------------------------------------------------------- 两条退化命令

/// 「恒空的速度样本表」的**唯一**定义点 —— 两条退化命令的唯一数据源。
///
/// 源码依据：`DataCapture.vehicleSpeedDataCaptureHashMap`
/// （`…/simulation/car/dataCapture/DataCapture.java:15`）只在 `initDataCapturePoint()`
/// （`:24`）里被 `put`，而该方法在全 jar **零调用点** ⇒ 表恒空。
///
/// **一个结构同时解释两种输出**（`spec.md` §8.4）：
/// - `getMultiple` 逐 id 查本表（`:136`）⇒ 每个 id 都进 `fail` ⇒ 非空列表报
///   `数据采集点[7, 8]不存在`；空列表 ⇒ `fail` 空、`result` 空 ⇒ **`{}`**；
/// - `getAll` 遍历本表的 `keySet`（`:151`）⇒ 恒空 ⇒ **`{}`**，且循环前不校验
///   `attributes` 与 `interval` 的**取值**（`interval` 的**解析**仍在外层，见
///   [`get_all_data_captures_info`]）。
///
/// ⇒ **不得**写成「列表为空就返回 `{}`、否则报错」这种**二分支**：那样 AC1/AC2 仍全绿但结构已错
///（硬编码常量在结构上无法同时满足这两条 —— `spec.md` §8.4 第 1 条理由）。
/// 判据由 `degenerate_commands_share_exactly_one_empty_speed_table` 用源码计数钉住。
///
/// **不建字段、不建开关**：本仓没有任何写入方，建 `HashMap` 字段只会造出零消费者的发布面
///（TD-56 同类）。故用 `static` 表达「恒空」，两条命令经 [`speed_sample_table`] 唯一读取。
static SPEED_SAMPLE_TABLE: BTreeMap<i32, ()> = BTreeMap::new();

/// 读「恒空的速度样本表」的**唯一入口**（`getMultiple` 与 `getAll` 共用）。
fn speed_sample_table() -> &'static BTreeMap<i32, ()> {
    &SPEED_SAMPLE_TABLE
}

/// `getMultipleDataCapturesInfo`（`DataCaptureRetrieval:121-147`）。
///
/// 三段输入校验（`:122-131`）与 `getSingle` 不同：列表类型 ⇒ 全量 `Number` 预检 ⇒
/// `Number.intValue()` 逐个转 `int`（`[7.0, 8.0]` ⇒ `[7, 8]`，MC5）。
///
/// 之后**逐 id 查 [`speed_sample_table`]**（`:135-142`）：表恒空 ⇒ 每个 id 都进 `fail`；
/// `fail` 非空才抛（`:143-145`）⇒ 空列表自然落到 `return result`（即 `{}`）。
/// 「存活分支」（表里有该 id 才走 `getSingle`）保持存在但**结构上不可达**——这是忠实复刻，
/// 不是死代码残留（变异实验 B 的结论就建立在这点上）。
///
/// **票 25 追加的入口解析**：`interval` 在派发器外层就被 `parseInt`（`:1455`），**先于**
/// [`int_list`] 的 `instanceof List` / `allMatch(Number)`（那两道在 Impl 内、`:122-131`）。
/// 故「缺 `interval` + `dataCaptureIdList` 形态也坏」时报 `请求失败：interval不是数字类型`。
fn get_multiple_data_captures_info(params: &Value, sim: &Simulator) -> String {
    if let Err(e) = precheck_interval(params) {
        return e.render();
    }
    let ids = match int_list(params, "dataCaptureIdList") {
        Ok(v) => v,
        // 族前缀，**不是** `请求失败：` —— `dataCaptureIdList` 在原版是 `Object` 形参，
        // 派发器外层零校验，`instanceof List` / `allMatch(Number)` 两道都在 Impl 内，
        // 抛出的是被内层 `catch (IllegalArgumentException)` 统一加族前缀的那一类。
        // （`dataCaptureId` / `interval` 是 `Integer` 形参，才在派发器外层 `parseInt`。）
        Err(inner) => return InfoError::Domain(inner).render(),
    };
    let table = speed_sample_table();
    let mut result = serde_json::Map::new();
    let mut fail: Vec<i32> = Vec::new();
    for id in ids {
        if !table.contains_key(&id) {
            fail.push(id);
            continue;
        }
        match single_info(id, params, sim) {
            Ok(info) => {
                result.insert(id.to_string(), info);
            }
            Err(e) => return e.render(),
        }
    }
    if !fail.is_empty() {
        // `fail` 是 Java `ArrayList<Integer>` ⇒ `toString()` 出 `[7, 8]`（逗号 + 空格、无引号）。
        // 整串 = `数据采集点` + fail + `不存在`（源码 `:144`），**后缀不能漏**。
        return InfoError::Domain(format!("数据采集点{}不存在", java_list(&fail))).render();
    }
    Value::Object(result).to_string()
}

/// `getAllDataCapturesInfo`（`DataCaptureRetrieval:149-156`）。
///
/// **循环前零「取值」校验**：本函数从不读 `attributes`、也从不查 `interval` 的取值
/// （源码 `:150-155` 就是直接进循环）⇒ `interval=0`、`interval=-5`、`attributes="edgeId"`
/// 一律返回 `{}`。若复用 `getSingle` 的校验链，这几条会与原版**相反**（`spec.md` §8.4 第 2 条理由）。
///
/// **但 `interval` 的「解析」不在此列**（票 25）：派发器外层已在 `:1478` 对 `interval` 做
/// `Integer.parseInt`，先于 `FutureTask` 里的一切 ⇒ 缺键 / 非数字仍报
/// `请求失败：interval不是数字类型`。`ac7_get_all_has_zero_validation_before_the_loop`
/// 钉住这条分界：**取值**零校验、**解析**不零校验。
fn get_all_data_captures_info(params: &Value, sim: &Simulator) -> String {
    if let Err(e) = precheck_interval(params) {
        return e.render();
    }
    let mut result = serde_json::Map::new();
    for &id in speed_sample_table().keys() {
        match single_info(id, params, sim) {
            Ok(info) => {
                result.insert(id.to_string(), info);
            }
            Err(e) => return e.render(),
        }
    }
    Value::Object(result).to_string()
}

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
    use crate::network::{capture_point, Network};
    use crate::sim::Simulator;
    use serde_json::json;
    use std::collections::BTreeSet;

    /// 只有采集点、没有任何路段与需求源的路网（本票的命令只读采集点表）。
    ///
    /// 四元组布局 `(dc_no, road_no, lane_no, location)` 逐字对应
    /// [`capture_point`] 的形参顺序（票 21 收敛：字面量归 `crate::network`）。
    fn net_with_points(points: &[(i32, i32, i32, f64)]) -> Network {
        let mut net = Network::default();
        net.capture_points = points
            .iter()
            .map(|&(dc_no, road_no, lane_no, location)| {
                capture_point(dc_no, road_no, lane_no, location)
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

    /// 验收 8（AC8，认领边界·正例）：**4 条检测器族命令全部认领**。
    ///
    /// 形状照 `lane_api::dispatch_claims_all_six_lane_commands`：认领的必须给出
    /// **非兜底串**；且集合恰好 4 条（T-128G 起命令表 [`COMMANDS`] 是唯一认领处）。
    #[test]
    fn dispatch_claims_all_four_detector_commands() {
        let mut sim = sim_with_points(&three_points());

        assert_eq!(COMMANDS.len(), 4, "认领集合必须恰好 4 条（表内无遗漏）");
        let claimed: Vec<&str> = COMMANDS
            .iter()
            .map(|(name, _)| *name)
            .filter(|f| dispatch(f, &json!({}), &mut sim).is_some())
            .collect();
        assert_eq!(
            claimed,
            COMMANDS.iter().map(|(name, _)| *name).collect::<Vec<_>>(),
            "认领集合必须恰好是这 4 条（本票起 4 条全认领，不再有 `未实现`）"
        );

        for func in claimed {
            let resp = dispatch(func, &json!({}), &mut sim).expect("须认领");
            assert_ne!(resp, format!("请求失败：未实现 {func}"), "{func} 不得落回兜底串");
        }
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

    /// 验收 1（AC1 / SC1）：**段 0（外层解析）+ 5 段校验**的顺序逐段锁定，顺序不可换。
    ///
    /// 每条断言都配了「若顺序反了会得到什么」的理由；③ 的判别对是本票命门。
    ///
    /// 段 0（票 25 新增）：派发器外层对 `interval` 的**前置解析**先于一切形态校验 ——
    /// 这是三条命令共有的入口行为，故本测试同时覆盖 `getSingle` / `getMultiple` / `getAll`。
    #[test]
    fn ac1_validation_order_matches_source() {
        let pf = prefix::DC_INFO;
        let mut sim = sim_one_point();

        // ⓪ 段 0：`interval` 的外层解析（`ClientRequest.java:1431` / `:1455` / `:1478`）
        //    先于 Impl 内的一切形态校验 ⇒「缺键 / 非数字」时三条命令都报同一句，
        //    与本请求本会触发的形态错误无关。
        let mut sim40 = sim_one_point();
        sim40.time = 40.0;
        // 单点：属性全是位置属性（**用不到** interval）也照报 ⇒ 证明是入口解析而非惰性求值
        assert_eq!(
            single(&mut sim40, json!({"dataCaptureId": 7, "attributes": ["edgeId"]})),
            "请求失败：interval不是数字类型",
            "段 0 先于 attributes 形态与惰性求值；若返回 {{\"edgeId\":1}} 则红"
        );
        assert_eq!(
            single(&mut sim40, json!({"dataCaptureId": 7, "interval": "abc", "attributes": ["edgeId"]})),
            "请求失败：interval不是数字类型",
            "非数字 interval 与缺键同一句（原版 parseInt 抛异常同源）"
        );
        // 批量：`dataCaptureIdList` 形态也坏时仍先报 interval（外层 :1455 先于 Impl 内 instanceof）
        assert_eq!(
            multiple(&mut sim40, json!({})),
            "请求失败：interval不是数字类型",
            "getMultiple 缺 interval ⇒ 段 0 先报；若报 `dataCaptureIdList不是列表类型` 则红"
        );
        assert_eq!(
            multiple(&mut sim40, json!({"dataCaptureIdList": "7"})),
            "请求失败：interval不是数字类型",
            "两处都坏时仍先报 interval（外层解析先于 Impl 内形态校验）"
        );
        // 全量：`{}` 不再返回 `{}` —— 票面验收 1 的可判据
        assert_eq!(
            get_all(&mut sim40, json!({})),
            "请求失败：interval不是数字类型",
            "getAll 缺 interval ⇒ 段 0 先报；若返回 `{{}}` 则红"
        );
        assert_eq!(
            get_all(&mut sim40, json!({"interval": "abc"})),
            "请求失败：interval不是数字类型",
            "getAll 非数字 interval ⇒ 段 0 先报"
        );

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

        // ⑥ 票 25：**未知属性 vs interval 取值**的先后（此前成立但零判据）。
        //    判据由**遍历顺序**决定：未知属性排在统计属性之前 ⇒ 先报未知属性。
        //    （段 0 已把「interval 缺键/非数字」提前，故这里用**可解析但取值非法**的 -5
        //     才能观察到段 4 与未知属性谁先出。）
        let mut sim1 = sim_one_point();
        sim1.time = 1.0;
        assert_eq!(
            single(&mut sim1, json!({"dataCaptureId": 7, "interval": -5,
                                     "attributes": ["nope", "vehicleNumber"]})),
            format!("{pf}未知数据采集点参数请求: nope"),
            "未知属性在统计属性之前 ⇒ 必须先报未知属性；若先报 `时间间隔-5非正整数` 则红"
        );
        // 反向对照：同一组属性换顺序（统计属性在前）⇒ 必须先报段 4。
        // 缺这一条，上一条对「把所有未知属性检查提到遍历之前」的实现就是恒绿的。
        assert_eq!(
            single(&mut sim1, json!({"dataCaptureId": 7, "interval": -5,
                                     "attributes": ["vehicleNumber", "nope"]})),
            format!("{pf}时间间隔-5非正整数"),
            "统计属性在前 ⇒ 先报段 4；若报未知属性，说明取值校验被挪到了遍历之后"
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

    // ============ T-419：参数解析失败的**前缀**（D3 裁决 vs 族前缀） ============
    //
    // 契约三处同源、逐字一致：`spec.md:86`（§3.2 第 3 行）· `CONSENSUS.md` §1.2 第 3 行 / §7 G6 ·
    // `PROJECT_REFERENCE.md` §4 #22（用户裁决 D3）⇒「缺必填键不关连接」的统一落点是
    // **`请求失败：<键名>不是数字类型`**，**不带**族前缀 `获取数据采集点信息失败：`。
    //
    // 与之相对，域内错误（点不存在 / `attributes` 与 `dataCaptureIdList` 形态 /
    // `interval` 取值 / 未知属性）**保持**族前缀 —— 这些在原版是 `FutureTask` 内部
    // `IllegalArgumentException`，被内层 `catch` 统一加族前缀，不是「`Integer` 形参外层 parseInt 失败」：
    // `signal_api` 的既有形状同此（`:372` 的 `请求失败：trafficLightId…`
    // vs `:293` 的 `获取信号灯信息失败：attributes不是列表类型`），是 D3 的落地先例。

    /// C1 / AC1：**`Integer` 形参外层解析失败** ⇒ `请求失败：<键名>…`，且**不含**族前缀。
    ///
    /// 只有两个键属于这一类（`dataCaptureId` / `interval`）—— 原版派发器
    /// `socket/ClientRequest.java:1430-1431` 在 `FutureTask` **之前**就 `Integer.parseInt`。
    /// `dataCaptureIdList` / `attributes` 是 `Object` 形参，不在此列（见
    /// [`c1_domain_errors_keep_the_family_prefix`]）。
    ///
    /// 可失败性：套族前缀的实现（修复前的形态）⇒ 三条全红；
    /// 只改 `dataCaptureId` 而漏 `interval` ⇒ 第二条红；只改「缺键」而漏「不可转」⇒ 第三条红。
    #[test]
    fn c1_param_parse_errors_use_request_failed_prefix() {
        let mut sim = sim_sampled_points(); // time = 1.0，点 7/8 已有样本

        // ① getSingle 缺 dataCaptureId（`int_param`）
        assert_eq!(
            single(&mut sim, json!({"interval": 1, "attributes": ["edgeId"]})),
            "请求失败：dataCaptureId不是数字类型",
            "缺 dataCaptureId ⇒ D3 的 `请求失败：` 前缀"
        );

        // ② getSingle 缺 interval（入口 `precheck_interval`，与 attributes 内容无关；
        //    票 25 之前是「统计属性惰性求值时才解析」，同一句、同一前缀）
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "attributes": ["vehicleNumber"]})),
            "请求失败：interval不是数字类型",
            "缺 interval ⇒ D3 的 `请求失败：` 前缀"
        );

        // ③ `dataCaptureIdList` **不在此组**：它是 `Object` 形参，原版派发器外层零校验，
        //    `instanceof List` 在 Impl 内抛 `IllegalArgumentException` ⇒ 族前缀。
        //    该断言在 [`c1_domain_errors_keep_the_family_prefix`] 里。

        // ③ 类型不可转（不是「缺键」）同样属参数解析失败：`dataCaptureId = "abc"`
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": "abc", "interval": 1, "attributes": ["edgeId"]})),
            "请求失败：dataCaptureId不是数字类型",
            "不可转的键值与原版 parseInt 抛异常同源 ⇒ 同一前缀"
        );
    }

    /// C1 / AC2（**不回归**）：域内错误**仍带**族前缀，逐字不变。
    ///
    /// 四个探针各代表一族域内错误：点不存在（段 1）· `attributes` 形态（段 2）·
    /// `dataCaptureIdList` 形态（`getMultiple` 段）· 未知属性（遍历）。
    /// 后两者虽分别由 `string_list` / `int_list` 产出，但它们对应的原版形参都是 **`Object`**，
    /// 形态校验发生在 `FutureTask` 内的 `instanceof` / `allMatch`，抛的是被内层
    /// `catch (IllegalArgumentException)` 统一加族前缀的那一类 —— **不属于** D3 的
    /// 「`Integer` 形参外层 `parseInt` 失败」⇒ 族前缀不动（`spec.md` §6.3 表首行逐字如此）。
    #[test]
    fn c1_domain_errors_keep_the_family_prefix() {
        let pf = prefix::DC_INFO;
        let mut sim = sim_sampled_points();

        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": "edgeId"})),
            format!("{pf}attributes不是列表类型"),
            "段2 形态校验 ⇒ 族前缀（D3 只管键解析）"
        );
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 999, "interval": 1, "attributes": ["edgeId"]})),
            format!("{pf}数据采集点999不存在"),
            "段1 点不存在 ⇒ 族前缀"
        );
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": ["nope"]})),
            format!("{pf}未知数据采集点参数请求: nope"),
            "未知属性 ⇒ 族前缀"
        );
        // getMultiple 的两类域内错误：`dataCaptureIdList` 形态、`fail` 非空 —— 都不动。
        // 入参必须带**合法** `interval`：票 25 起外层先解析它，缺键会先报 `请求失败：…`
        // 而盖住这三条要断的域内错误（那不是本测试的题目，见 `c1_param_parse_errors_…`）。
        assert_eq!(
            multiple(&mut sim, json!({"interval": 1})),
            format!("{pf}dataCaptureIdList不是列表类型"),
            "缺/非列表 dataCaptureIdList ⇒ 族前缀（原版 Object 形参，Impl 内 instanceof）"
        );
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": "7", "interval": 1})),
            format!("{pf}dataCaptureIdList不是列表类型"),
            "非列表 dataCaptureIdList ⇒ 族前缀（同上）"
        );
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": [7], "interval": 1})),
            format!("{pf}数据采集点[7]不存在"),
            "getMultiple 的「不存在」错误 ⇒ 族前缀"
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
        );
        assert_eq!(
            resp,
            format!("{}未知数据采集点参数请求: a\nb", prefix::DC_INFO),
            "失败串其余部分逐字"
        );
    }

    // ============ T-415：两条退化命令（`getMultiple` / `getAll`）============
    //
    // 期望值来源：源码 `DataCaptureRetrieval.getMultipleDataCapturesInfo:121-147` 与
    // `getAllDataCapturesInfo:149-156` 的逐行字面，以及 `CONSENSUS.md` §2.1 / `spec.md` §8.4
    // 的裁决（忠实复刻「恒空速度样本表」这一**结构**，不硬编码结果）。
    // 全部 hermetic：内存构造路网 + 内存写样本。

    fn multiple(sim: &mut Simulator, params: Value) -> String {
        dispatch("getMultipleDataCapturesInfo", &params, sim)
            .expect("本票必须认领 getMultipleDataCapturesInfo")
    }

    fn get_all(sim: &mut Simulator, params: Value) -> String {
        dispatch("getAllDataCapturesInfo", &params, sim)
            .expect("本票必须认领 getAllDataCapturesInfo")
    }

    /// 3 点路网 + **点 7/8 真实存在且已采样**（AC1 的区分力前提）。
    ///
    /// 若点不存在，「查对表也报同样的错」⇒ AC1 就退化成恒绿；若点没样本，
    /// 「修好成返回数据」的实现也可能返回空——两头都要堵。
    fn sim_sampled_points() -> Simulator {
        let mut sim = sim_with_points(&three_points()); // 7@(1,1,50) 8@(1,1,150) 9@(1,2,100)
        sim.detector.sample(1, 1, 0.0, 100.0, 20.0, 1); // 命中点 7
        sim.detector.sample(1, 1, 100.0, 200.0, 25.0, 1); // 命中点 8
        sim.time = 1.0;
        sim
    }

    /// 验收 1 + 2（MC1 / MC2）：**同一条路径、两种输出**。
    ///
    /// - 非空 `[7, 8]` ⇒ `数据采集点[7, 8]不存在`（哪怕 7/8 真实存在且已有样本）；
    /// - 空 `[]` ⇒ **`{}`**（`fail` 为空 ⇒ 不抛 ⇒ 返回空 result）。
    ///
    /// 这两条合起来才是结构判据：**硬编码常量无法同时满足**（`spec.md` §8.4 第 1 条理由）。
    #[test]
    fn mc1_mc2_multiple_reports_missing_but_empty_list_yields_empty_object() {
        let mut sim = sim_sampled_points();

        // 前提（区分力）：7/8 真实存在**且**已采样 ⇒ 「查对表」本会返回数据
        for id in [7, 8] {
            let p = sim.detector.point(id).expect("采集点必须真实存在");
            assert_eq!(p.num_at(1), 1, "id={id} 必须已有样本（否则本测试没有区分力）");
        }

        // AC1（MC1）
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": [7, 8], "interval": 1})),
            format!("{}数据采集点[7, 8]不存在", prefix::DC_INFO),
            "非空列表 ⇒ 全部报不存在（逗号 + 一个空格、无外层空格）"
        );
        // 单元素形态（证 `fail` 的 toString 不是特例拼出来的）
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": [7], "interval": 1})),
            format!("{}数据采集点[7]不存在", prefix::DC_INFO)
        );

        // AC2（MC2）
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": [], "interval": 1})),
            "{}",
            "空列表 ⇒ fail 为空 ⇒ 不抛 ⇒ 空对象"
        );
    }

    /// 验收 3（MC3）：`dataCaptureIdList="7"` ⇒ `获取数据采集点信息失败：dataCaptureIdList不是列表类型`。
    ///
    /// **前缀**（T-419 / C1 复核纠正）：`dataCaptureIdList` 在原版是 **`Object`** 形参，
    /// 派发器外层零校验，`instanceof List` 在 `DataCaptureRetrieval:122` 内抛
    /// `IllegalArgumentException` ⇒ 被内层 `catch` 统一加**族前缀**。
    /// 只有 `Integer` 形参（`dataCaptureId` / `interval`）才在派发器外层 `parseInt`、走 `请求失败：`。
    /// 与 `spec.md` §6.3 表首行、`tools/proto_smoke.py:1638` 的既有断言一致。
    #[test]
    fn mc3_multiple_rejects_non_list() {
        let mut sim = sim_sampled_points();
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": "7", "interval": 1})),
            format!("{}dataCaptureIdList不是列表类型", prefix::DC_INFO)
        );
    }

    /// 验收 4（MC4）：`dataCaptureIdList=["a"]` ⇒ `dataCaptureIdList中包含非数字类型`。
    ///
    /// **前缀**（T-419 / C1 复核纠正）：同属 `FutureTask` 内的 `IllegalArgumentException`
    /// （`:126` 的 `allMatch(Number.class::isInstance)`）⇒ **族前缀**，不是 `请求失败：`。
    #[test]
    fn mc4_multiple_rejects_non_number_elements() {
        let mut sim = sim_sampled_points();
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": ["a"], "interval": 1})),
            format!("{}dataCaptureIdList中包含非数字类型", prefix::DC_INFO)
        );
        // 尾部非数字同样被抓（全量预检，`:126` 的 allMatch 在遍历之前）
        assert_eq!(
            multiple(&mut sim, json!({"dataCaptureIdList": [7, "8"], "interval": 1})),
            format!("{}dataCaptureIdList中包含非数字类型", prefix::DC_INFO)
        );
    }

    /// 验收 5（MC5）：`[7.0, 8.0]` ⇒ 与 AC1 **逐字相同**（`Number→int` 后拼串 ⇒ `[7, 8]`）。
    ///
    /// 可失败性：直接回显原始 JSON 数字 ⇒ 得到 `[7.0, 8.0]` ⇒ 红。
    #[test]
    fn mc5_multiple_normalises_float_ids_to_int_text() {
        let mut sim = sim_sampled_points();
        let float_form = multiple(&mut sim, json!({"dataCaptureIdList": [7.0, 8.0], "interval": 1}));
        assert_eq!(
            float_form,
            format!("{}数据采集点[7, 8]不存在", prefix::DC_INFO),
            "必须输出 [7, 8]，不是 [7.0, 8.0]"
        );
        assert!(!float_form.contains("7.0"), "不得回显浮点字面量，实得 {float_form}");
        // 与整数形态逐字相同（同一路径）
        assert_eq!(
            float_form,
            multiple(&mut sim, json!({"dataCaptureIdList": [7, 8], "interval": 1}))
        );
    }

    /// 验收 6（AC1）：3 点、`time=40`、4 个属性全取 ⇒ **`{}`**（`getAll` 遍历恒空表）。
    #[test]
    fn ac6_get_all_returns_empty_object() {
        let mut sim = sim_sampled_points();
        sim.time = 40.0;
        assert_eq!(
            get_all(
                &mut sim,
                json!({"interval": 1,
                       "attributes": ["edgeId", "laneId", "vehicleNumber", "vehicleAverageSpeed"]})
            ),
            "{}",
            "getAll 遍历恒空表 ⇒ 空对象（与路网有几个采集点无关）"
        );
    }

    /// 验收 7（AC2 + AC3 · **「0 段校验」的边界**）：循环前**不查取值**，但**解析**照做。
    ///
    /// 票 25 前的旧版把口径写成「一律 `{}`」，那在票 25 之后**只对 `attributes` 形态与
    /// 点存在性成立**，对 `interval` 不成立 —— 源码 `:1478` 在派发器外层就 `parseInt`，
    /// 缺失/非数字在进入 `FutureTask` 之前就抛。故本条分三组：
    ///
    /// ① `attributes` 形态：仍 0 段（`:150-155` 从不读它）⇒ `interval` 合法时回 `{}`；
    /// ② `interval` **取值**：仍 0 段（`getAll` 永不调 `check_interval`）⇒ `0` / `-5` 都回 `{}`；
    /// ③ `interval` **解析**：**不再** 0 段 ⇒ 缺键 / 非数字报 `请求失败：interval不是数字类型`。
    ///
    /// 可失败性：把入口 [`precheck_interval`] 删掉 ⇒ ③ 的两条变回 `{}` ⇒ 红；
    /// 反过来若把 `check_interval` 也接到 `getAll` 上 ⇒ ② 的两条变错误串 ⇒ 红。
    #[test]
    fn ac7_get_all_has_zero_validation_before_the_loop() {
        let mut sim = sim_sampled_points();
        sim.time = 40.0;

        // ① `attributes` 形态：0 段校验（含点不存在，遍历恒空表根本到不了段 1）
        assert_eq!(
            get_all(&mut sim, json!({"interval": 1, "attributes": "edgeId"})),
            "{}",
            "attributes 非列表不得报错"
        );
        assert_eq!(
            get_all(&mut sim, json!({"interval": 1, "dataCaptureId": 999, "attributes": ["nope"]})),
            "{}",
            "点不存在 / 未知属性也不得报错（getAll 遍历恒空表）"
        );

        // ② `interval` **取值**：0 段校验 ⇒ 只解析不校验范围
        assert_eq!(get_all(&mut sim, json!({"interval": 0})), "{}", "interval=0 不得报错");
        assert_eq!(get_all(&mut sim, json!({"interval": -5})), "{}", "interval<0 不得报错");

        // ③ `interval` **解析**：**不**是 0 段 —— 派发器外层先解析（票 25 的变化点）
        assert_eq!(
            get_all(&mut sim, json!({})),
            "请求失败：interval不是数字类型",
            "缺 interval ⇒ 外层解析先报；旧口径「两个参数都缺也不得报错」对 interval 已不成立"
        );
        assert_eq!(
            get_all(&mut sim, json!({"interval": "abc"})),
            "请求失败：interval不是数字类型",
            "非数字 interval ⇒ 同句（原版 parseInt 抛异常，D3 改写）"
        );
        assert_eq!(
            multiple(&mut sim, json!({})),
            "请求失败：interval不是数字类型",
            "对照：getMultiple 同样在 Impl 形态校验之前先解析 interval"
        );

        // 对照：同一组坏形态在 getSingle 上**必须**报域内错（证明本测试不是恒真）
        assert_eq!(
            single(&mut sim, json!({"dataCaptureId": 7, "interval": 1, "attributes": "edgeId"})),
            format!("{}attributes不是列表类型", prefix::DC_INFO),
            "对照：getSingle 对非列表 attributes 必须报错"
        );
    }

    /// 验收 8（AC8，**结构判据**）：两条退化命令共用**一个**「恒空速度样本表」定义点。
    ///
    /// 这是 AC 抓不到的那一类错误（「列表为空就返回 `{}`、否则报错」这种**二分支**写法，
    /// 能让 mc1/mc2 全绿但结构已错）⇒ 只能靠源码计数钉住。
    ///
    /// needle 全部用 `concat!` 拼，且**本注释不得出现那条判据的完整字面量** ——
    /// `include_str!` 会把注释也读进来，否则测试会匹配到自己（自数 ⇒ 假红）。
    #[test]
    fn degenerate_commands_share_exactly_one_empty_speed_table() {
        let src = include_str!("detector_api.rs");
        assert_eq!(
            src.matches(concat!("static SPEED_SAMPLE", "_TABLE: BTreeMap")).count(),
            1,
            "「恒空速度样本表」必须只有一个定义点"
        );
        assert_eq!(
            src.matches(concat!("fn speed_sample", "_table()")).count(),
            1,
            "唯一读入口也只能有一处定义"
        );
        assert_eq!(
            src.matches(concat!("let table = speed_sample", "_table();")).count(),
            1,
            "getMultiple 必须经唯一入口读一次"
        );
        assert_eq!(
            src.matches(concat!("speed_sample", "_table().keys()")).count(),
            1,
            "getAll 必须经唯一入口读一次"
        );
        // 反向判据：不得用「列表空否」直接分支（那正是票面点名的错误形态）。
        // needle 同样用 `concat!` 拼 —— 否则本测试会匹配到**自己源码里的这个字面量**（自数）。
        assert!(
            !src.contains(concat!("if list", ".is_empty()")),
            "不得用「列表是否为空」直接分支实现两条退化命令"
        );
        // 也不得为它建 HashMap 字段（零消费者发布面，TD-56 同类）
        assert!(
            !src.contains(concat!("speed_sample_table: ", "HashMap")),
            "不得为恒空表建字段"
        );
    }
}
