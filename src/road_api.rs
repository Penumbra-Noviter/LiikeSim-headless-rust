//! 路段族的协议层：4 条命令的**唯一入口**（M3 T-304）。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` 同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的 `请求失败：未实现 <func>`。
//!
//! 四条不变量：
//! 1. **只读命令不写状态**：本模块 4 条全是读命令，绝不回写 `Simulator`。
//! 2. **默认路径零影响**：不调用即零行为 ⇒ `traj_diag` 的 CSV 逐字节不变。
//! 3. **失败只回错误串**：缺键 / 坏类型 / 越界 id ⇒ 错误串，不 panic、不越界索引、不断连接。
//! 4. **串逐字照抄原版**：`spec.md` §6 错误串全表，含 `未知路段参数请求: x` 的**冒号 + 空格**。
//!
//! ## 与信号族相反的语义（不许抽公共 helper 抹平）
//!
//! `getMultipleEdgesInfo` 对不存在的 id **收集全部后统一报错**（`路段[99, 98]不存在`，
//! **不做部分成功**），与 M2 `getMultipleTrafficLightsInfo` 的静默跳过**相反**
//! （`CONSENSUS.md` §3.4；`tools/golden/m3_roads.json` 的 `negatives.multiple_edges_edge99`）。

use serde_json::{Map, Value};

use crate::attr_query::{attr_names, UnknownPolicy};
use crate::command_table::{dispatch as command_dispatch, CommandHandler};
use crate::network::Road;
use crate::java_number::{float_text, round_float};
use crate::proto_util::{fail_with, int_param, java_int_value, java_list};
use crate::sim::Simulator;

/// 本族**命令表**：`命令名 → (效果, 处理函数)`（`spec.md` §5.1 前两类），[`dispatch`] 的唯一分派来源（T-128G / T-130A）。
///
/// 表内 4 条即本族认领集合；4 条全是读命令，均登记为 [`CommandHandler::Read`]
/// （实现只拿 `&Simulator`，类型上不可能写内核）。
pub(crate) const COMMANDS: &[(&str, CommandHandler)] = &[
    ("getEdgeIdList", CommandHandler::Read(get_edge_id_list)),
    ("getSingleEdgeInfo", CommandHandler::Read(get_single_edge_info)),
    ("getMultipleEdgesInfo", CommandHandler::Read(get_multiple_edges_info)),
    ("getAllEdgesInfo", CommandHandler::Read(get_all_edges_info)),
];

// ---------------------------------------------------------------- 失败串（TD-214）

/// 本族失败前缀的唯一组织点，正文由 [`fail_with`] 拼接（TD-214 / 批次 140）。
///
/// 前缀文本是**契约文本**：`tools/golden/m3_roads.json` 与 `proto_smoke.py` 的断言会把
/// 它们与实际输出逐字节对齐，改动任何一个字都是行为差异。本次只把「前缀放哪」从模块级
/// `const PREFIX_GET` 换成 `mod prefix`（与 `lane_api` / `vehicle_api` 同形态），**文本一字未改**。
pub(crate) mod prefix {
    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；不带族前缀）。
    ///
    /// 常量本体在 [`crate::proto_util::REQUEST`]，本行只做再导出（与
    /// `people_api` / `obstacle_api` / `detector_api` / `nmv_api` 同处置）。
    pub use crate::proto_util::REQUEST;

    /// 三条读取命令的族内失败前缀（`spec.md` §6：`获取路段信息失败：` + 内层串）。
    pub const GET: &str = "获取路段信息失败：";

    /// **全族前缀表**：`(名字, 文本)`。协议层 `protocol.rs` 的契约审计从这里枚举
    /// （TD-214 / 批次 140）。新增前缀必须同时登记到此表与协议层中央契约清单。
    /// 表内**只放族内前缀**，不含 `REQUEST`（共享前缀由协议层单独断言一次）。
    ///
    /// `#[cfg_attr(not(test), allow(dead_code))]`：本票内唯一消费者是测试，
    /// 而 `^warning:` 的硬门是 0 —— 与 `obstacle.rs:183` / `people.rs:236` / `signal_api.rs` 同处置。
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) const PREFIXES: &[(&str, &str)] = &[("GET", GET)];
}

/// 路段属性白名单：**恰好 9 项**（`EdgeValueRetrieval.java:176-240` 的 switch 全集）。
///
/// 与车辆族 `AttrMode::Legacy`「空 = 全量、未知静默」相反：本族**未知键报错**，
/// 且空数组不是全量（票面 AC1：`attributes: []` ⇒ `{}`）。
const ROAD_ATTRS: [&str; 9] = [
    "name",
    "haltingNumber",
    "vehicleNumber",
    "vehicleAverageSpeed",
    "laneNumber",
    "timeEntranceVehicleCount",
    "timeExitVehicleTravelTimeList",
    "timeVehicleAverageSpeed",
    "timeVehicleAverageAcceleration",
];

/// 路段族命令的**唯一入口**：查 [`COMMANDS`] 表，命中则调该条 handler 返回 `Some(响应文本)`。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    command_dispatch(COMMANDS, func, params, sim)
}

// ---------------------------------------------------------------- 4 条读取命令

/// `getEdgeIdList`：路网全部路段 id，**Java `List.toString()` 文本**（`[1, 2, 3, 4, 5]`）。
///
/// 两个口径（`spec.md` §5.1、票面 AC4）：
/// - **无引号、逗号 + 一个空格**分隔，空路网 ⇒ 恰好 `[]`（训练端用 `strip("[]").split(",")`
///   解析，带引号即脏）；
/// - 键序：原版 `HashMap.keySet()` 无序，本实现给**升序**（确定可复现，对拍按集合比）。
///
/// 源码依据 `EdgeValueRetrieval.java:157-159` + `ClientRequest.java:1168-1187`。
fn get_edge_id_list(_params: &Value, sim: &Simulator) -> String {
    let ids = sim.protocol_road_ids();
    java_list(&ids)
}

/// `getSingleEdgeInfo`：查一个路段，只返回请求的属性。
///
/// **校验顺序即语义**（顺序写错就回错的串，票面 AC5）：
/// ① `edgeId` 解析（数字类）⇒ 坏则 `请求失败：edgeId不是数字类型`
///    （原版此处 `Integer.parseInt` 抛异常关连接，本实现不断连接 —— 同 M2 用户裁决 D3）
/// → ② 路段存在 ⇒ `获取路段信息失败：路段{id}不存在`（**优先于 attributes 校验**）
/// → ③ `attributes` 是列表 / 元素全字符串 / 逐个查白名单（[`road_attr_names`]）。
///
/// 源码依据 `EdgeValueRetrieval.java:161-242`（`edgeDto == null` 在最前）。
fn get_single_edge_info(params: &Value, sim: &Simulator) -> String {
    let edge = match int_param(params, "edgeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::REQUEST, e),
    };
    let Some(road) = sim.protocol_road(edge) else {
        return fail(format_args!("路段{edge}不存在"));
    };
    let names = match road_attr_names(params) {
        Ok(n) => n,
        Err(e) => return fail(e),
    };
    to_json(edge_attrs(sim, road, &names))
}

/// `getMultipleEdgesInfo`：`{edgeId: {attrs}}`，**任一 id 不存在 ⇒ 整体失败**。
///
/// 三段校验 + 「不做部分成功」（`EdgeValueRetrieval.java:244-270`）：
/// ① `edgeIdList` 是列表 ⇒ 否则 `edgeIdList不是列表类型`；
/// ② 元素全是 `Number` ⇒ 否则 `edgeIdList中包含非数字类型`；`Number` 元素按原版
///    `((Number) edgeId).intValue()` **向零截断 + 超界饱和**（`1e300 ⇒ i32::MAX`），
///    见 [`int_list`]；
/// ③ 逐个 id：不存在 ⇒ 收入 `missing`；存在 ⇒ **就地装配**（原版就是循环里调
///    `getSingleEdgeInfo`，因此坏 `attributes` 会在循环内先于「路段[x]不存在」报出来 ——
///    `tools/golden/m3_roads.json` 的 `extra_probes.multiple_edges_both_missing` 实测坐实）；
/// ④ `missing` 非空 ⇒ `路段[a, b]不存在`（Java `ArrayList.toString()` 形态，顺序保持请求序），
///    此前装配的结果**全部丢弃**。
///
/// 与 M2 `getMultipleTrafficLightsInfo` 的静默跳过**相反**（`CONSENSUS.md` §3.4）：
/// 同一「batch」词两种语义，不许抽公共 helper 抹平。
fn get_multiple_edges_info(params: &Value, sim: &Simulator) -> String {
    let ids = match int_list(params, "edgeIdList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    let mut out = Map::new();
    let mut missing: Vec<i32> = Vec::new();
    for id in ids {
        let Some(road) = sim.protocol_road(id) else {
            missing.push(id);
            continue;
        };
        let names = match road_attr_names(params) {
            Ok(n) => n,
            Err(e) => return fail(e),
        };
        out.insert(id.to_string(), Value::Object(edge_attrs(sim, road, &names)));
    }
    if !missing.is_empty() {
        return fail(format_args!("路段{}不存在", java_list(&missing)));
    }
    to_json(out)
}

/// `getAllEdgesInfo`：`{edgeId: {attrs}}`，键全来自路网表（无「不存在」分支）。
///
/// `attributes` 的三段校验**发生在循环内**（原版同，见 [`get_multiple_edges_info`] ③ 的同一理由）：
/// 空路网时循环不执行 ⇒ 坏 `attributes` 不报错、直接回 `{}`。这是源码事实
/// （`EdgeValueRetrieval.java:272-279`）；已有路网时等价于「缺失即报错」
/// （`extra_probes.all_edges_missing_attributes` 实测 `attributes不是列表类型`）。
///
/// 键序取**升序**：原版 `HashMap.keySet()` 无序，本实现给确定序（同 `getEdgeIdList`）。
fn get_all_edges_info(params: &Value, sim: &Simulator) -> String {
    let ids = sim.protocol_road_ids();
    let mut out = Map::new();
    for id in ids {
        let Some(road) = sim.protocol_road(id) else {
            continue;
        };
        let names = match road_attr_names(params) {
            Ok(n) => n,
            Err(e) => return fail(e),
        };
        out.insert(id.to_string(), Value::Object(edge_attrs(sim, road, &names)));
    }
    to_json(out)
}

// ---------------------------------------------------------------- 属性装配
/// `attributes` 参数的三段校验，返回**保持请求顺序**的属性名。
///
/// 顺序照抄原版（`EdgeValueRetrieval.java:166-173`），**两遍扫描**：
/// ① 不是数组 ⇒ `attributes不是列表类型`；
/// ② **先**整表查「有没有非字符串元素」⇒ `attributes中包含非字符串类型`；
/// ③ **再**逐个查白名单 ⇒ `未知路段参数请求: <attr>`（末尾**冒号 + 空格**）。
///
/// ②③ 的先后是语义：`["bogus", 1]` 必须报「包含非字符串」（原版 `allMatch` 在 `switch` 之前），
/// 合并成一遍就会错报成 `未知路段参数请求: bogus`。
fn road_attr_names(params: &Value) -> Result<Vec<String>, String> {
    attr_names(
        params,
        UnknownPolicy::Eager { allowed: &ROAD_ATTRS, entity: "路段" },
    )
}

/// 一个路段的属性装配（3 条读取命令共用**唯一实现点**）。
///
/// 9 项逐条对齐 `EdgeValueRetrieval.getSingleEdgeInfo` 的 switch：
/// - `name` = XML `<route name="...">` 原样（原版 `RdSection.name = route.getName()`）。
///   本路网五个 `<route name="">` 恰好全为空串（T-301 开放项 O3：
///   `open_items.O3.name_raw` = `{"name":""}`），但实现取 [`Road::name`] 的真实解析值，
///   非空 `name` 的路网同样正确。
/// - `haltingNumber` / `vehicleNumber` / `vehicleAverageSpeed` 的车源口径见
///   [`Simulator::cars_on_edge`]（TD-178 的候选集唯一实现点）。
/// - `laneNumber` 见 [`lane_number`]；4 个时间序列属性见 [`time_series_attr`]。
fn edge_attrs(sim: &Simulator, road: &Road, names: &[String]) -> Map<String, Value> {
    let mut out = Map::new();
    for name in names {
        let value = match name.as_str() {
            "name" => Value::from(road.name.clone()),
            "haltingNumber" => Value::from(edge_halting_number(sim, road.edge)),
            "vehicleNumber" => Value::from(edge_vehicle_number(sim, road.edge)),
            "vehicleAverageSpeed" => float_attr(edge_average_speed(sim, road.edge)),
            "laneNumber" => Value::from(lane_number(road)),
            // 白名单已在 `road_attr_names` 挡住其它键，剩下的都是 4 个时间序列属性。
            other => time_series_attr(sim, road.edge, other),
        };
        out.insert(name.clone(), value);
    }
    out
}

// 车源口径（`CONSENSUS.md` §3.1）：原版三项统计都取
// `VehicleContainer.laneVehicleNum[edge]`，而车辆进入连接器时 `UpdateVehicleLocation:213`
// 会把它从该表 `remove` 并移入 `intersectionVehicleNum`。本实现没有这张表，候选集由
// [`Simulator::cars_on_edge`]（TD-178 的唯一候选集定义）给出：`v.edge == edge` 且路段相位。
// 相位判据的唯一读出点在 `sim.rs` 的 `Vehicle` 上（见 `CODE_WIKI.md` §2.6）。

/// `haltingNumber`：该边非 transfer 车中 `speed < 0.1` 的数量（**严格小于**）。
///
/// 判据本身（含 `f32` 比较口径）在 [`crate::halt::is_halted`]（TD-163）：原版
/// `vehicleDto.getSpeed().floatValue() < 0.1`（`EdgeValueRetrieval.java:38`）。
fn edge_halting_number(sim: &Simulator, edge: i32) -> i32 {
    sim.cars_on_edge(edge)
        .filter(|v| crate::halt::is_halted(v.speed))
        .count() as i32
}

/// `vehicleNumber`：该边非 transfer 车的数量。
fn edge_vehicle_number(sim: &Simulator, edge: i32) -> i32 {
    sim.cars_on_edge(edge).count() as i32
}

/// `vehicleAverageSpeed`：算术均值，**无车 ⇒ `-1`**（不是 0，`EdgeValueRetrieval.java:107-110`）。
///
/// 累加按 `f32` 做：原版 `float speed = 0.0f; speed += getSpeed().floatValue()`，
/// 用 `f64` 累加会在大样本上偏离原版末位。除法也在 `f32` 下做（`speed / (float)num`）。
///
/// 与 `timeVehicleAverageSpeed` 的**无车 ⇒ `0.0`** 是**相反口径**（后者是时间序列的单点
/// 采样值，`VehicleStatistics.edgeStatistic` 明确写 0），不许统一（票面语义要点 8）。
fn edge_average_speed(sim: &Simulator, edge: i32) -> f32 {
    let mut sum = 0.0_f32;
    let mut n = 0_u32;
    for v in sim.cars_on_edge(edge) {
        sum += v.speed as f32;
        n += 1;
    }
    if n == 0 {
        -1.0
    } else {
        sum / n as f32
    }
}

/// `laneNumber` = **车道表大小**（`edgeDtoToLaneDto.get(e).size()`），不是 XML `laneNum` 属性。
///
/// 回退分支的必要性：测试 fixture 常只填 `lane_num` 而留空 `lanes`（原版不可能出现——
/// `Init.initEdgeDto` 必然建表）。真实路网经 `network.rs` 解析后两者一致，故回退只为
/// fixture 可测，不影响生产口径；由 `lane_number_is_lane_table_size_with_fixture_fallback` 锁。
fn lane_number(road: &Road) -> i32 {
    if road.lanes.is_empty() {
        road.lane_num as i32
    } else {
        road.lanes.len() as i32
    }
}

// ---------------------------------------------------------------- 时间序列（T-303 数据源）

/// 4 个时间序列属性的装配（唯一实现点）。
///
/// 数据源是 T-303 交付的四个访问器（[`Simulator::time_entrance_vehicle_count`] /
/// [`Simulator::time_exit_vehicle_travel_time`] / [`Simulator::time_vehicle_speed_accel`]）。
/// 键与值都过 `roundFloat`（`EdgeValueRetrieval.java:199-237` 的 4 个 case 全部
/// `Utils.roundFloat(.., 4)`，**含键**——故内部桶 `112` 折成键 `"11.2"`）。
///
/// **无车口径与 `vehicleAverageSpeed` 相反**（票面语义要点 8）：时间序列的空指标是
/// 「该桶没有采样」，原版那 4 张表在没有车的时候**根本不写键** ⇒ 空表序列化成 `{}`；
/// 而 `timeVehicleAverageSpeed` 一旦有键，其值就是 `VehicleStatistics` 写入的
/// **`0.0`**（无车时明确写 0，见 `sim/stats.rs::EdgeTimeStats::speed_accel` 的文档）。
fn time_series_attr(sim: &Simulator, edge: i32, name: &str) -> Value {
    match name {
        "timeEntranceVehicleCount" => {
            let mut out = Map::new();
            for (bucket, n) in sim.time_entrance_vehicle_count(edge) {
                out.insert(bucket_key(*bucket), Value::from(*n));
            }
            Value::Object(out)
        }
        "timeExitVehicleTravelTimeList" => {
            let mut out = Map::new();
            for (bucket, list) in sim.time_exit_vehicle_travel_time(edge) {
                let arr: Vec<Value> = list.iter().map(|v| float_attr(*v as f32)).collect();
                out.insert(bucket_key(*bucket), Value::Array(arr));
            }
            Value::Object(out)
        }
        "timeVehicleAverageSpeed" => speed_or_accel(sim, edge, |(s, _)| *s),
        "timeVehicleAverageAcceleration" => speed_or_accel(sim, edge, |(_, a)| *a),
        // 白名单已在 `road_attr_names` 挡住其它键，这里只是防御性兜底（不会出现在响应里）。
        _ => Value::Object(Map::new()),
    }
}

/// `timeVehicleAverageSpeed` / `timeVehicleAverageAcceleration`：同一张表的两个投影。
///
/// T-303 把两者合并成 `BTreeMap<i64, (f64, f64)>`（同点同源、桶键必然一致，
/// 见 `sim/stats.rs::EdgeTimeStats::speed_accel`），本函数按 `pick` 取其中一列。
fn speed_or_accel(
    sim: &Simulator,
    edge: i32,
    pick: impl Fn(&(f64, f64)) -> f64,
) -> Value {
    let mut out = Map::new();
    for (bucket, pair) in sim.time_vehicle_speed_accel(edge) {
        out.insert(bucket_key(*bucket), float_attr(pick(pair) as f32));
    }
    Value::Object(out)
}

/// 时间序列的 JSON 键：T-303 的 10 Hz 整数桶号 → `roundFloat(秒)` 的 Java `Float.toString()` 文本。
///
/// 桶号 `i64` 先转回秒（`bucket / 10`，**按 f64 做除法**），再走
/// [`crate::java_number::round_float`]（内部先折到 `f32`）与 [`float_text`]。
/// 例：桶 `90` ⇒ `9.0` ⇒ 键 `"9.0"`；桶 `112` ⇒ `11.2` ⇒ 键 `"11.2"`
/// （与 `open_items.O2` 实测的 300 个键形态逐字一致）。
///
/// **`roundFloat` 的 int 饱和**在这里是安全边界：桶号最大 `i64::MAX/10`（`time_bucket`
/// 对 `f64::MAX` 饱和到 `i64::MAX`），转 `f32` 后远超 `2^31` ⇒ 键被折成
/// `"214748.36"`，不会溢出、也不会 panic。
fn bucket_key(bucket: i64) -> String {
    float_text(round_float(bucket as f64 / 10.0, 4) as f32)
}

// ---------------------------------------------------------------- 舍入与数值格式

/// 协议侧的 `Float` 数值 → JSON 数字（`Utils.roundFloat(x, 4)` + Java `Float.toString()` 形态）。
///
/// 与 `vehicle_api` 的 double 口径**两处都不同**，缺一即偏：
/// 1. **舍入**：`Math.round(float)` ⇒ **int 饱和**，`1e9 ⇒ 214748.36`；
///    long 饱和（`round_double`）会把 `1e9` 原样返回（差 4 个数量级）。
/// 2. **输出文本**：原版这些字段是 `Float`，Gson 用 `Float.toString` 打「能回读成同一
///    float 的最短十进制」（`20.3`、`214748.36`）；若把 `f32` 拓宽成 `f64` 直接序列化
///    会打成 `20.299999237060547`，与实测语料不符。
///
/// 两套语义的唯一实现都在 [`crate::java_number`]（TD-53 收口）：
/// [`crate::java_number::round_float`] 承担舍入（4 位四舍五入 + `NaN ⇒ 0` + `±∞` 饱和
/// + f32 文本收敛），[`float_text`] 承担 `Float.toString` 形态。本文件的私有副本
/// `round4_f32` 与更早的 `f32_text` 均已删除，**不许再写第 3 份**。
///
/// `round_float(..) as f32` 的 `as f32` 是**无损**的：`round_float` 的返回值是它那个
/// `f32` 结果的最短往返十进制 ⇒ 舍回 `f32` 必得同一个 `f32`（Rust 的十进制解析与
/// float 转换都是正确舍入）。
fn float_attr(x: f32) -> Value {
    let rounded = round_float(f64::from(x), 4) as f32;
    // `round_float` 的输出恒为有限值（`NaN` / `±∞` 都被折成饱和整数），
    // 故 `unwrap_or` 的 `null` 分支不可达。
    serde_json::from_str(&float_text(rounded)).unwrap_or(Value::Null)
}

// ---------------------------------------------------------------- 参数解析 / 文本形态

/// 整数参数（原版 `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`）。
///
/// `1` 与 `1.0` 都接受（原版吃掉 `.0` 尾巴）；缺键 / 非数字 / 非整数 / **`|v| >= 1e7`**
/// ⇒ `Err`。
///
/// ## 上界是 `|v| < 1e7` 而不是 `i32::MAX`（T-801-09b / TD-79）
///
/// 原版在该键上的文本由 `Double.toString` 决定（`ClientRequest` 用
/// `TypeToken<Map<String,Object>>` ⇒ JSON 数字恒 `Double`），它在 `|v| >= 1e7` 切科学
/// 计数法 ⇒ `replaceAll("\\.0*$","")` 不改 `"1.0E7"` ⇒ `parseInt` 抛。真 JRE 实测：
/// `1_000_000` 过、`10_000_000` 拒、`2147483647` **拒**（不是 i32 溢出）。
///
/// 越界**一律按类型错误**（不是静默截断）。**实现唯一**：语义本体在
/// [`crate::proto_util::int_param`]，本处只是 `use` 导入（定义数用 TD-51 展开段末那条
/// 带左括号的判据命令复核）。

/// 整数列表参数：列表类型 → 元素类型两段校验（`edgeIdList` 用）。
///
/// 元素走 [`crate::proto_util::java_int_value`] —— **与 `proto_util::int_list` 同一实现**，
/// 原版站点 `EdgeValueRetrieval.java:254` 的 `((Number) edgeId).intValue()`：
/// 向零截断（`7.5 ⇒ 7`）+ 超界饱和（`1e300 ⇒ i32::MAX`），非 `Number`（字符串 / 布尔 /
/// null / 数组 / 对象）才是 `None`。
///
/// ## TD-104 收敛历史（本票 D02）
///
/// 旧实现走本地 `number_as_i32`：越界**按类型错误**处理、小数也走 `f as i32`。
/// 那与源码不符 —— 原版 `intValue()` 对超范围值**饱和**而不是抛异常
///（JLS §5.1.3 的 `double → int` 窄化），故 `edgeIdList: [1e300]` 在原版成功、
/// 在本实现曾报 `edgeIdList中包含非数字类型`。本票把该偏离收敛到唯一实现。
///
/// **`int_param`（单值 `edgeId`）保持拒绝面不变**：它的原版入口是
/// `Integer.parseInt(x.toString().replaceAll("\\.0*$",""))`，与列表元素的原版写法本来就不同
/// ⇒ 两条路径**不许**「统一简化」成一者（判别对见
/// `proto_util::tests::java_int_value_truncates_and_saturates_like_java` 的 ④ 段）。
fn int_list(params: &Value, key: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{key}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match java_int_value(item) {
            Some(i) => out.push(i),
            None => return Err(format!("{key}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// 失败串的唯一构造点：`获取路段信息失败：` + 内层串。
fn fail(body: impl std::fmt::Display) -> String {
    fail_with(prefix::GET, body)
}

/// JSON 对象 → 响应串（`serde_json` 失败时回 `{}`：顶层只有字符串键与 JSON 值，不会失败）。
fn to_json(obj: Map<String, Value>) -> String {
    serde_json::to_string(&Value::Object(obj)).unwrap_or_else(|_| "{}".to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{LaneInfo, Network, Road};
    use crate::sim::{RouteEdge, SpawnHold, Vehicle, VehicleParams};
    use serde_json::json;

    // ============ 测试夹具 ============
    //
    // 期望值来源分三类，各自在用例注释里标注：
    //  `tools/golden/m3_roads.json`（原版在线实测语料）、
    //  `EdgeValueRetrieval.java` / `Utils.java`（源码字面）、
    //  手算示例（合成路网上的期望值，与实现表达式无关）。

    /// 一条多车道的路段（`lanes` 与 `lane_num` 都有值，等价真实路网的解析结果）。
    fn road(edge: i32, lanes: usize) -> Road {
        Road {
            edge,
            length: 300.0,
            lane_num: lanes,
            width: 3.5,
            points: vec![(0.0, 0.0), (300.0, 0.0)],
            lane_widths: vec![3.5; lanes],
            lane_numbers: (1..=lanes as i32).collect(),
            lanes: (1..=lanes as i32)
                .map(|no| LaneInfo {
                    no,
                    width: 3.5,
                    speed: 30.0,
                    acceleration: false,
                    solid_left: Vec::new(),
                    solid_right: Vec::new(),
                    // 节点号不参与 `getAllRoadsInfo` / `getSingleRoadInfo` 的响应。
                    node_id: 0,
                })
                .collect(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// 同 [`road`]，但 XML 路线名非空（锁 `name` 属性取自 `Road::name` 而非定值）。
    fn road_named(edge: i32, lanes: usize, name: &str) -> Road {
        Road {
            name: name.to_string(),
            ..road(edge, lanes)
        }
    }

    /// 只填 `lane_num`、`lanes` 留空的 fixture（锁 `lane_number` 的回退分支）。
    fn road_without_lanes(edge: i32, lane_num: usize) -> Road {
        Road {
            lanes: Vec::new(),
            ..road(edge, lane_num)
        }
    }

    fn net_with(roads: Vec<Road>) -> Network {
        let mut net = Network::default();
        for r in roads {
            net.edge_order.push(r.edge);
            net.roads.insert(r.edge, r);
        }
        net
    }

    fn sim_with(net: Network) -> Simulator {
        Simulator::new(net, 0.1)
    }

    /// 摆一辆车（口径同 `sim.rs` 测试：直接摆车等价自然车，不延迟加速）。
    fn put_car(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64, speed: f64) {
        let v = Vehicle {
            id: id.to_string(),
            edge,
            lane,
            pos,
            conn: None,
            conn_t0: 0.0,
            speed,
            accel: 0.0,
            last_speed: speed,
            distance: 0.0,
            edge_enter_time: 0.0,
            route: Vec::new(),
            params: VehicleParams::default(),
            change: None,
            left_speed_gain: 0.0,
            left_space_gain: 0.0,
            right_speed_gain: 0.0,
            right_space_gain: 0.0,
            willing: false,
            mandatory: false,
            inject_next_speed: None,
            final_target_lane: None,
            route_map: Default::default(),
            route_edge: RouteEdge::Unset,
            // 直接摆车：剩余步数 0 ⇒ 不进保持期；来源归自然投放一侧（非协议注入）。
            spawn_hold: SpawnHold::NaturalSpawn(0),
            ped_stopped_frame_count: 0,
            frozen: false,
        };
        sim.test_vehicles_mut().insert(id.to_string(), v);
    }

    /// 9 属性名（保持白名单原序）。
    fn all_attrs() -> Vec<&'static str> {
        ROAD_ATTRS.to_vec()
    }

    /// `1e9` 的 `f32` 常量（手算基线），仅用于「int 饱和必然改变量级」的判别式。
    const ONE_GIGA_F32: f32 = 1.0e9;

    /// 走 `dispatch` 这条**公共 seam**，`None` 视为失败（4 条命令必须全部认领）。
    fn ask(func: &str, params: &Value, sim: &mut Simulator) -> String {
        dispatch(func, params, sim).unwrap_or_else(|| panic!("{func} 必须被本模块认领"))
    }

    // ============ AC4：getEdgeIdList（Java List 文本） ============

    /// AC4 主断言：**逐字** `[1, 2, 3, 4, 5]`（期望串取自 `commands.getEdgeIdList` 实测语料）。
    ///
    /// 同时锁三个形态性质：`[` 开头 / `]` 结尾 / 分隔符恰好 `", "`。
    #[test]
    fn edge_id_list_is_java_list_text_verbatim() {
        let mut sim = sim_with(net_with((1..=5).map(|e| road(e, 2)).collect()));
        let resp = ask("getEdgeIdList", &json!({}), &mut sim);
        assert_eq!(resp, "[1, 2, 3, 4, 5]", "期望串取自 tools/golden/m3_roads.json");
        assert!(resp.starts_with('[') && resp.ends_with(']'));
        assert_eq!(resp.split(", ").count(), 5, "分隔符必须是 `, `（不是 `,`）");
        assert!(!resp.contains('"'), "Java List 文本无引号：{resp}");
    }

    /// AC4 空路网 ⇒ **恰好** `[]`（不是错误串、不是 `null`）。
    #[test]
    fn edge_id_list_empty_network_is_exactly_empty_brackets() {
        let mut sim = sim_with(Network::default());
        assert_eq!(ask("getEdgeIdList", &json!({}), &mut sim), "[]");
    }

    /// 键序：与插入序无关的**升序**（原版 `HashMap.keySet()` 无序，本实现取确定序）。
    ///
    /// 反例守卫：按插入序输出会得到 `[5, 3, 1]` ⇒ 本用例红。
    #[test]
    fn edge_id_list_is_sorted_ascending_regardless_of_insertion_order() {
        let mut sim = sim_with(net_with(vec![road(5, 1), road(3, 1), road(1, 1)]));
        assert_eq!(ask("getEdgeIdList", &json!({}), &mut sim), "[1, 3, 5]");
    }

    /// 无参数命令：附带任何非法参数都不得改变结果、不得 panic。
    #[test]
    fn edge_id_list_ignores_extra_params() {
        let mut sim = sim_with(net_with(vec![road(1, 2), road(2, 2)]));
        for params in [
            json!({"edgeId": "x"}),
            json!({"attributes": "not-a-list"}),
            json!({"edgeIdList": null}),
            json!(null),
            json!([1, 2]),
            json!("a string"),
        ] {
            assert_eq!(
                ask("getEdgeIdList", &params, &mut sim),
                "[1, 2]",
                "参数 {params} 不得影响 id 列表"
            );
        }
    }

    // ============ AC1 / AC2 / AC5：getSingleEdgeInfo 的校验链 ============

    /// AC1：`attributes: []` ⇒ 响应 **`{}`**（空对象）。
    ///
    /// 期望值来源：票面 AC1 的判据 + 源码 `EdgeValueRetrieval.java:174-241` 的 `switch` 循环
    /// （空列表 ⇒ 循环体不执行 ⇒ 原版 `HashMap` 经 Gson 序列化成 `{}`）。
    /// 反例守卫：任何「空 = 全量」的实现会给出 9 键 ⇒ 本用例红。
    #[test]
    fn single_edge_info_empty_attributes_yields_empty_object() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": []}),
                &mut sim
            ),
            "{}"
        );
    }

    /// AC2：三条 attributes 错误串**逐字**（期望串取自 `tools/golden/m3_roads.json`：
    /// `negatives.single_edge_missing_attributes` 与 `extra_probes.single_edge_unknown_attr_full`）。
    ///
    /// `attributes` 缺失与非列表给同一条串——原版 `!(attributes instanceof List)` 一个分支。
    #[test]
    fn single_edge_info_attribute_errors_verbatim() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for (params, want) in [
            // negatives.single_edge_missing_attributes（缺键）
            (json!({"edgeId": 1}), "获取路段信息失败：attributes不是列表类型"),
            // 同一条串：显式 null 与对象都不是 List
            (
                json!({"edgeId": 1, "attributes": null}),
                "获取路段信息失败：attributes不是列表类型",
            ),
            (
                json!({"edgeId": 1, "attributes": {"name": true}}),
                "获取路段信息失败：attributes不是列表类型",
            ),
            (
                json!({"edgeId": 1, "attributes": "name"}),
                "获取路段信息失败：attributes不是列表类型",
            ),
            // 元素含非字符串（null 也算非字符串：Java `String.class::isInstance` 对 null 为 false）
            (
                json!({"edgeId": 1, "attributes": [null]}),
                "获取路段信息失败：attributes中包含非字符串类型",
            ),
            (
                json!({"edgeId": 1, "attributes": [123]}),
                "获取路段信息失败：attributes中包含非字符串类型",
            ),
            // extra_probes.single_edge_unknown_attr_full（**冒号 + 空格**）
            (
                json!({"edgeId": 1, "attributes": ["bogus"]}),
                "获取路段信息失败：未知路段参数请求: bogus",
            ),
        ] {
            assert_eq!(
                ask("getSingleEdgeInfo", &params, &mut sim),
                want,
                "参数 {params}"
            );
        }
    }

    /// AC2 补：**先**判「含非字符串」**再**查白名单（原版 `allMatch` 在 `switch` 之前）。
    ///
    /// 反例守卫：合并成一遍扫描的实现会把 `["bogus", 1]` 报成 `未知路段参数请求: bogus`。
    #[test]
    fn single_edge_info_checks_all_strings_before_whitelist() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["bogus", 1]}),
                &mut sim
            ),
            "获取路段信息失败：attributes中包含非字符串类型"
        );
    }

    /// AC5：**路段存在性校验优先于 attributes 校验**（校验顺序即语义）。
    ///
    /// `{"edgeId": 99}`（无 attributes）⇒ `路段99不存在`，**不是** attributes 错误。
    /// 期望串取自 `negatives.single_edge_edge99`（原版实测该串带 `attributes: []`，
    /// 缺键时同样先撞 `edgeDto == null`，见 `EdgeValueRetrieval.java:162-165` 的语句顺序）。
    #[test]
    fn single_edge_info_missing_edge_precedes_attribute_errors() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for params in [
            json!({"edgeId": 99}),
            json!({"edgeId": 99, "attributes": []}),
            json!({"edgeId": 99, "attributes": "not-a-list"}),
            json!({"edgeId": 99, "attributes": ["bogus"]}),
        ] {
            assert_eq!(
                ask("getSingleEdgeInfo", &params, &mut sim),
                "获取路段信息失败：路段99不存在",
                "参数 {params}：路段校验必须在 attributes 之前"
            );
        }
    }

    /// `edgeId` 缺键 / 非数字 / 超 i32 范围 ⇒ **参数层**错误串（不带 `获取路段信息失败：` 前缀）。
    ///
    /// 原版此处 `Integer.parseInt` 抛 `NumberFormatException` 直接关连接（无串可抄，
    /// `negatives` 里三条 `socket_closed: true` 就是这么来的）；本实现按 M2 用户裁决
    /// D3/D4 回 `请求失败：<键名>不是数字类型`，不断连接。
    #[test]
    fn single_edge_info_bad_edge_id_is_request_level_error() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for (params, want) in [
            (json!({"attributes": ["name"]}), "请求失败：edgeId不是数字类型"),
            (
                json!({"edgeId": "1", "attributes": ["name"]}),
                "请求失败：edgeId不是数字类型",
            ),
            (
                json!({"edgeId": 1.5, "attributes": ["name"]}),
                "请求失败：edgeId不是数字类型",
            ),
            (
                json!({"edgeId": 3_000_000_000_i64, "attributes": ["name"]}),
                "请求失败：edgeId不是数字类型",
            ),
            (
                json!({"edgeId": null, "attributes": ["name"]}),
                "请求失败：edgeId不是数字类型",
            ),
        ] {
            assert_eq!(
                ask("getSingleEdgeInfo", &params, &mut sim),
                want,
                "参数 {params}"
            );
        }
    }

    /// `edgeId` 接受 `1` 与 `1.0`（原版 `replaceAll("\\.0*$", "")` 吃掉 `.0` 尾巴）。
    #[test]
    fn single_edge_info_accepts_integral_float_edge_id() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        let want = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": ["laneNumber"]}),
            &mut sim,
        );
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1.0, "attributes": ["laneNumber"]}),
                &mut sim
            ),
            want,
            "`1.0` 必须与 `1` 等价"
        );
    }

    /// O3（`open_items.O3.name_raw` = `{"name":""}`）：本路网 `name` 是**空串**。
    ///
    /// 本路网五个 `<route name="">` 全为空（XML 事实）⇒ 解析出的 [`Road::name`] 是空串
    /// ⇒ 属性回 `""`。这条锁的是「空 name 原样回空串」，与下面的非空用例合起来
    /// 才能区分「透传 `Road::name`」与「恒回 `""`」。
    #[test]
    fn name_is_empty_string_verbatim() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["name"]}),
                &mut sim
            ),
            r#"{"name":""}"#
        );
    }

    /// `name` 属性**透传** [`Road::name`]（原版 `RdSection.name = route.getName()`）。
    ///
    /// 修复前该属性硬编码 `""`，任何 `name` 非空的路网都会答错；本路网恰好全空串，
    /// 所以旧测试是绿的。期望值 `"主路A"` 是 fixture 的字面量 —— 独立于实现。
    #[test]
    fn name_is_passthrough_of_route_name_attribute() {
        let mut sim = sim_with(net_with(vec![road_named(1, 2, "主路A")]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["name"]}),
                &mut sim
            ),
            r#"{"name":"主路A"}"#
        );
    }

    /// `getMultipleEdgesInfo` / `getAllEdgesInfo` 的 `name` 同样是逐路段透传，
    /// 不是全局定值 —— 两条路取**不同** name 才能区分。
    #[test]
    fn name_is_per_edge_in_multiple_and_all_queries() {
        let mut sim = sim_with(net_with(vec![
            road_named(1, 2, "主路A"),
            road_named(2, 2, "主路B"),
        ]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [1, 2], "attributes": ["name"]}),
                &mut sim
            ),
            r#"{"1":{"name":"主路A"},"2":{"name":"主路B"}}"#,
            "逐路段各自的 name"
        );
        assert_eq!(
            ask(
                "getAllEdgesInfo",
                &json!({"attributes": ["name"]}),
                &mut sim
            ),
            r#"{"1":{"name":"主路A"},"2":{"name":"主路B"}}"#,
            "All 查询同样逐路段透传"
        );
    }

    // ============ AC1：统计三项的车源口径与 laneNumber ============

    /// Falsify：`name` 含 JSON 元字符时响应仍必须是**合法 JSON**，且解析回来逐字相等。
    ///
    /// `Road::name` 现在来自 XML 外部数据（任意 UTF-8），装配路径若用字符串拼接而非
    /// 序列化器，引号/反斜杠/换行会直接产出坏 JSON 或注入额外键。这条同时覆盖
    /// 「转义正确」与「值未被改写」两面：先断言响应可被 `serde_json` 解析，再断言
    /// 解析出的值等于 fixture 的字面量（独立于实现的期望值）。
    #[test]
    fn name_with_json_metacharacters_stays_valid_and_verbatim() {
        // 引号、反斜杠、换行、制表符、非 ASCII —— 足以打坏任何拼接式序列化。
        let raw = "主\"路\\A\nB\tC";
        let mut sim = sim_with(net_with(vec![road_named(1, 2, raw)]));
        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": ["name"]}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("响应必须是合法 JSON");
        assert_eq!(v["name"], Value::from(raw), "值须逐字保留，不得被转义吞掉");
        assert_eq!(
            v.as_object().expect("顶层是对象").len(),
            1,
            "元字符不得撑出额外的键：{resp}"
        );
    }

    /// Falsify：极端 `name`（空串 / 超长 / 纯空白）都不 panic 且逐字回传。
    ///
    /// 空白名尤其要锁 —— 若某处用 `trim` 或 `is_empty` 判空改写值，这里会红。
    #[test]
    fn name_edge_values_are_not_trimmed_or_dropped() {
        let long = "路".repeat(2000);
        for raw in ["", "   ", "\u{3000}", long.as_str()] {
            let mut sim = sim_with(net_with(vec![road_named(1, 2, raw)]));
            let resp = ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["name"]}),
                &mut sim,
            );
            let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
            assert_eq!(v["name"], Value::from(raw), "name={raw:?} 必须逐字回传");
        }
    }

    /// `laneNumber` = **车道表大小**（`lanes.len()`），**不是** XML `lane_num` 属性。
    ///
    /// 期望值 2 来自 fixture 的 2 条车道（手算）。
    /// ⚠️ 本用例的 fixture 里 `lane_num == lanes.len()`，**无法**区分两种实现
    /// （突变实验 M3 在此条件下存活）；真正锁口径的是下一条
    /// `lane_number_prefers_lane_table_over_lane_num_attr`。
    #[test]
    fn lane_number_is_lane_table_size() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"laneNumber":2}"#
        );
    }

    /// `laneNumber` **优先取车道表**：`lane_num` 与 `lanes.len()` 不一致时必须前者赢。
    ///
    /// 源码依据 `EdgeValueRetrieval.getLaneNumber:139-145`：返回
    /// `laneVehicleNum.get(edgeId).size()`（车道表大小），与 XML `laneNum` 属性无关。
    ///
    /// fixture：`lane_num = 5` 但 `lanes` 只有 2 条 ⇒ 期望 `2`。
    /// **反例守卫**：读 `lane_num` 的实现会给 `5` ⇒ 红（突变实验 M3 的判据）。
    #[test]
    fn lane_number_prefers_lane_table_over_lane_num_attr() {
        let mut sim = sim_with(net_with(vec![Road {
            lane_num: 5,
            ..road(1, 2)
        }]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"laneNumber":2}"#,
            "车道表 2 条 vs lane_num 5 ⇒ 取车道表 2"
        );
    }

    /// `laneNumber` 的 **fixture 回退**：`lanes` 为空 ⇒ 回 `lane_num`（票面语义要点 7）。
    ///
    /// 原版不可能出现这个状态（`Init.initEdgeDto` 必然建表），本回退只为测试 fixture 可测。
    #[test]
    fn lane_number_is_lane_table_size_with_fixture_fallback() {
        let mut sim = sim_with(net_with(vec![road_without_lanes(1, 3)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"laneNumber":3}"#,
            "lanes 为空时必须回退到 lane_num"
        );
    }

    /// `haltingNumber` 阈值是 **`speed < 0.1`（严格小于）**，`speed == 0.1` **不计入**。
    ///
    /// 手算：三辆车 speed = 0.0 / 0.0999 / 0.1 ⇒ 停驶 2 辆（第 3 辆恰在阈值上不计）。
    /// 反例守卫：把比较写成 `<=` 的实现会给 3 ⇒ 红。
    #[test]
    fn halting_number_is_strictly_less_than_threshold() {
        let mut sim = sim_with(net_with(vec![road(1, 3)]));
        put_car(&mut sim, "a", 1, 1, 10.0, 0.0);
        put_car(&mut sim, "b", 1, 2, 10.0, 0.0999);
        put_car(&mut sim, "c", 1, 3, 10.0, 0.1);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["haltingNumber", "vehicleNumber"]}),
                &mut sim
            ),
            r#"{"haltingNumber":2,"vehicleNumber":3}"#
        );
    }

    /// 车源口径：**只算 `edge` 匹配且 `pos >= 0` 的车**（连接器相位车 `pos < 0` 排除）。
    ///
    /// 手算：边 1 上有 2 辆正常车 + 1 辆 `pos = -5`（连接器相位）+ 边 2 上 1 辆
    /// ⇒ `vehicleNumber(1)` = 2（不是 3、也不是 4）。
    /// 源码依据 `UpdateVehicleLocation:213`（车进连接器即从 `laneVehicleNum` 移除，
    /// `CONSENSUS.md` §3.1）。
    #[test]
    fn vehicle_number_excludes_connector_phase_and_other_edges() {
        let mut sim = sim_with(net_with(vec![road(1, 2), road(2, 2)]));
        put_car(&mut sim, "on1", 1, 1, 10.0, 20.0);
        put_car(&mut sim, "on1b", 1, 2, 10.0, 20.0);
        put_car(&mut sim, "conn", 1, 1, -5.0, 20.0);
        put_car(&mut sim, "on2", 2, 1, 10.0, 20.0);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["vehicleNumber", "haltingNumber"]}),
                &mut sim
            ),
            r#"{"haltingNumber":0,"vehicleNumber":2}"#
        );
    }

    /// AC6 前半：**`vehicleAverageSpeed` 无车 ⇒ `-1`**（不是 0）。
    ///
    /// 期望串 `-1.0` 取自实测语料（`open_items.O1.evidence_all_attrs` 的
    /// `"vehicleAverageSpeed":-1.0`）——Java `Float.toString(-1.0f)` 带 `.0` 尾巴。
    #[test]
    fn vehicle_average_speed_without_cars_is_minus_one() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["vehicleAverageSpeed"]}),
                &mut sim
            ),
            r#"{"vehicleAverageSpeed":-1.0}"#
        );
        // 反例守卫：有连接器相位车也算「无车」（车源口径同 vehicleNumber）
        put_car(&mut sim, "conn", 1, 1, -5.0, 20.0);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["vehicleAverageSpeed"]}),
                &mut sim
            ),
            r#"{"vehicleAverageSpeed":-1.0}"#,
            "连接器相位车不算该边的车"
        );
    }

    /// `vehicleAverageSpeed` 是**算术均值**，且输出用 Java `Float.toString` 的最短形态。
    ///
    /// 手算：(20 + 30) / 2 = **25.0** ⇒ `"25.0"`（不是 `25`、不是 `25.0_f64` 的长尾）。
    /// 另一手算：(10 + 20 + 33) / 3 = 21.0 ⇒ 边界外的用例保证均值不是整数时形态也对：
    /// (20 + 30 + 30) / 3 = 26.666666... ⇒ `roundFloat(..,4)` ⇒ `26.6667`。
    #[test]
    fn vehicle_average_speed_is_mean_and_uses_float_shortest_form() {
        let mut sim = sim_with(net_with(vec![road(1, 3)]));
        put_car(&mut sim, "a", 1, 1, 10.0, 20.0);
        put_car(&mut sim, "b", 1, 2, 10.0, 30.0);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["vehicleAverageSpeed"]}),
                &mut sim
            ),
            r#"{"vehicleAverageSpeed":25.0}"#
        );

        put_car(&mut sim, "c", 1, 3, 10.0, 30.0);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": ["vehicleAverageSpeed"]}),
                &mut sim
            ),
            r#"{"vehicleAverageSpeed":26.6667}"#,
            "(20+30+30)/3 = 26.666… ⇒ 4 位舍入"
        );
    }

    // ============ AC1：4 个时间序列属性（T-303 数据源接线） ============

    /// 4 个时间序列属性的**键形态与值形态**（`open_items.O2` / `commands.getSingleEdgeInfo`）。
    ///
    /// 期望值来源是实测语料的结构（非重算实现）：
    /// - `O2` 键是 10 Hz 浮点键，`"9.0"` / `"11.2"` 各是一个键；
    /// - `commands.getSingleEdgeInfo.raw` 里 `timeEntranceVehicleCount` 是 `{时间: int}`、
    ///   `timeExitVehicleTravelTimeList` 是 `{时间: [float]}`、另两项是 `{时间: float}`。
    ///
    /// 桶号直接写进 `edge_time_stats`（T-303 的写入点，`pub` 字段）；桶 90 ⇒ 9.0 s。
    #[test]
    fn time_series_attrs_shape_matches_golden() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        {
            let stats = sim.test_edge_time_stats_mut().entry(1).or_default();
            stats.entrance_count.insert(90, 1);
            stats.entrance_count.insert(112, 2);
            stats.exit_travel.insert(90, vec![8.4]);
            stats.speed_accel.insert(90, (20.3, 0.0));
            stats.speed_accel.insert(112, (0.0, 4.666_666_7));
        }
        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": [
                "timeEntranceVehicleCount",
                "timeExitVehicleTravelTimeList",
                "timeVehicleAverageSpeed",
                "timeVehicleAverageAcceleration",
            ]}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(
            v["timeEntranceVehicleCount"],
            json!({"9.0": 1, "11.2": 2}),
            "`{{时间: int}}`，键是带一位小数的浮点文本"
        );
        assert_eq!(
            v["timeExitVehicleTravelTimeList"],
            json!({"9.0": [8.4]}),
            "`{{时间: [float]}}`，元素 4 位舍入"
        );
        assert_eq!(
            v["timeVehicleAverageSpeed"],
            json!({"9.0": 20.3, "11.2": 0.0}),
            "`{{时间: float}}` 两个键都舍入"
        );
        assert_eq!(
            v["timeVehicleAverageAcceleration"],
            json!({"9.0": 0.0, "11.2": 4.6667}),
            "加速度侧同一张表的另一列，4 位舍入"
        );
        // 键必须**恰好**是上面这些（不允许出现 `"90"` 这类原始桶号）
        assert_eq!(
            v["timeEntranceVehicleCount"].as_object().expect("对象").len(),
            2,
            "不得出现重复键或原始桶号键：{resp}"
        );
    }

    /// AC6 后半：**`timeVehicleAverageSpeed` 无车是 `0.0`**（与 `vehicleAverageSpeed` 的 `-1` 相反）。
    ///
    /// 两半必须**同时**被断言（票面 AC6 要求「两条测试断言」，此处两条互相独立：
    /// `vehicle_average_speed_without_cars_is_minus_one` 与这一条）。
    /// 期望值 `0.0` 来源：源码 `VehicleStatistics.edgeStatistic` 无车时写 `0.0f` 字面量
    /// （`sim/stats.rs::EdgeTimeStats::speed_accel` 注释与 T-303 的测试同一出处）。
    #[test]
    fn time_average_speed_without_cars_is_zero_not_minus_one() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        {
            let stats = sim.test_edge_time_stats_mut().entry(1).or_default();
            stats.speed_accel.insert(90, (0.0, 0.0));
        }
        let v: Value = serde_json::from_str(&ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": [
                "timeVehicleAverageSpeed",
                "vehicleAverageSpeed",
            ]}),
            &mut sim,
        ))
        .expect("合法 JSON");
        assert_eq!(
            v["timeVehicleAverageSpeed"],
            json!({"9.0": 0.0}),
            "时间序列无车 ⇒ 0.0"
        );
        assert_eq!(
            v["vehicleAverageSpeed"],
            json!(-1.0),
            "边均值无车 ⇒ -1.0（两个口径相反，不许统一）"
        );
    }

    /// 空时间序列表 ⇒ 4 个属性都是 `{}`（**不是**错误、**不是** `null`、**不是** `-1`）。
    ///
    /// 源码依据：原版这 4 个键一定存在（空 `HashMap` 经 `Gson.toJson` 给 `{}`）；
    /// 实测语料里 `open_items.O3.name_raw` 的单键响应同样走「键必须出现」。
    ///
    /// 比较用**解析后的值**而不是原始文本：JSON 对象的键序不属于契约
    /// （原版是 `HashMap` 迭代序，本实现是 `BTreeMap` 序，实测语料里两者都是乱序）。
    #[test]
    fn time_series_attrs_are_empty_objects_when_no_data() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": [
                "timeEntranceVehicleCount",
                "timeExitVehicleTravelTimeList",
                "timeVehicleAverageSpeed",
                "timeVehicleAverageAcceleration",
            ]}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层对象");
        assert_eq!(obj.len(), 4, "4 个键必须全部出现：{resp}");
        for key in [
            "timeEntranceVehicleCount",
            "timeExitVehicleTravelTimeList",
            "timeVehicleAverageSpeed",
            "timeVehicleAverageAcceleration",
        ] {
            assert_eq!(
                obj[key],
                json!({}),
                "{key} 无数据时必须是空对象（不是 null / 不是 -1）：{resp}"
            );
        }
    }

    /// 时间序列的值走 **`roundFloat`（int 饱和）**：`1e9` ⇒ `214748.36` 而非 `1e9`。
    ///
    /// 这是 §5.4 的第二处落点——与桶键同一路径（`time*` 的键值在原版都是 `Float`）。
    /// 期望值来源：`open_items.O4` 实测的原版 `Float.toString` 输出 `214748.36`。
    #[test]
    fn time_series_values_use_int_saturating_rounding() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        {
            let stats = sim.test_edge_time_stats_mut().entry(1).or_default();
            stats.speed_accel.insert(90, (1e9, -1e9));
        }
        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": [
                "timeVehicleAverageSpeed",
                "timeVehicleAverageAcceleration",
            ]}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        // 判别式：long 饱和会给 1e9 原值 ⇒ 下面两条都会红
        assert_eq!(
            v["timeVehicleAverageSpeed"]["9.0"],
            json!(214_748.36),
            "int 饱和：{resp}"
        );
        assert_eq!(
            v["timeVehicleAverageAcceleration"]["9.0"],
            json!(-214_748.36),
            "负侧同样 int 饱和：{resp}"
        );
    }

    /// Falsify：桶号取极值（`i64::MAX` / `i64::MIN` / 0 / 负数）⇒ 键不 panic、不溢出。
    ///
    /// `i64::MAX` 是 T-303 对 `f64::MAX` 的饱和值（`time_bucket` 的饱和语义），本层必须接住。
    #[test]
    fn falsify_extreme_bucket_keys_do_not_panic() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        {
            let stats = sim.test_edge_time_stats_mut().entry(1).or_default();
            for (i, bucket) in [0_i64, -10, i64::MAX, i64::MIN, 1].iter().enumerate() {
                stats.entrance_count.insert(*bucket, i as u32);
            }
        }
        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": ["timeEntranceVehicleCount"]}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v["timeEntranceVehicleCount"].as_object().expect("对象");
        assert_eq!(obj.len(), 5, "5 个不同桶 ⇒ 5 个键（无 panic、无丢弃）：{resp}");
        assert!(obj.contains_key("0.0"), "桶 0 ⇒ `0.0`");
        assert!(obj.contains_key("-1.0"), "桶 -10 ⇒ `-1.0`");
        // int 饱和把极大的桶号折成同一个键 ⇒ 键会相互覆盖（这是原版饱和语义的必然结果，
        // 不是 bug：原版 `Float` 同样装不下这么大的秒数）
        assert!(
            obj.keys().any(|k| k == "214748.36"),
            "极大桶号饱和后的键形态：{resp}"
        );
    }

    // ============ AC3：getMultipleEdgesInfo（不做部分成功） ============

    /// AC3 主断言：`[1, 99]` ⇒ **逐字** `路段[99]不存在`，且响应**不含** `"1"` 键。
    ///
    /// 期望串取自 `negatives.multiple_edges_edge99` 的实测 `raw`。
    /// 「不含 `"1"` 键」是「不做部分成功」的可失败判据——静默跳过式实现（M2 信号族那种）
    /// 会返回 `{"1": {...}}` ⇒ 本用例红。
    #[test]
    fn multiple_edges_missing_id_fails_whole_command() {
        let mut sim = sim_with(net_with(vec![road(1, 2), road(2, 2)]));
        put_car(&mut sim, "a", 1, 1, 10.0, 20.0);
        let resp = ask(
            "getMultipleEdgesInfo",
            &json!({"edgeIdList": [1, 99], "attributes": ["vehicleNumber"]}),
            &mut sim,
        );
        assert_eq!(resp, "获取路段信息失败：路段[99]不存在");
        assert!(!resp.contains("\"1\""), "不做部分成功：不得含已成功装配的边 1：{resp}");
        assert!(!resp.contains("vehicleNumber"), "整体失败时不得泄漏任何属性：{resp}");
    }

    /// AC3 续：多个不存在的 id ⇒ **顺序保持请求序**、Java `ArrayList.toString()` 形态。
    ///
    /// 票面给的判据是 `[99, 98]` ⇒ `路段[99, 98]不存在`（请求序，不是升序）。
    #[test]
    fn multiple_edges_missing_ids_keep_request_order() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [99, 98], "attributes": []}),
                &mut sim
            ),
            "获取路段信息失败：路段[99, 98]不存在"
        );
        // 反例守卫：排序过的实现会给 `[98, 99]`
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [98, 99, 100], "attributes": []}),
                &mut sim
            ),
            "获取路段信息失败：路段[98, 99, 100]不存在"
        );
    }

    /// 全部 id 存在 ⇒ `{edgeId: {attrs}}`，每个 id 都只含请求的属性。
    ///
    /// 手算：边 1 / 边 2 各 2 车道、各 1 辆车 ⇒ `laneNumber` 都是 2。
    #[test]
    fn multiple_edges_all_present_returns_each_requested_attr() {
        let mut sim = sim_with(net_with(vec![road(1, 2), road(2, 2), road(3, 1)]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [3, 1], "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"1":{"laneNumber":2},"3":{"laneNumber":1}}"#,
            "顶层是 `{{edgeId: {{attrs}}}}`，键序取升序（原版 HashMap 无序）"
        );
    }

    /// `edgeIdList` 的两条类型错误串（`negatives.multiple_edges_string_list` 实测）。
    ///
    /// 非列表 ⇒ `edgeIdList不是列表类型`；含非数字 ⇒ `edgeIdList中包含非数字类型`。
    ///
    /// **`Number` 但越界的元素不属这两条**：原版 `((Number) x).intValue()` 饱和，见
    /// [`Self::multiple_edges_saturates_huge_edge_id_like_java`]（D02 / TD-104 收敛点）。
    #[test]
    fn multiple_edges_rejects_bad_edge_id_list() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for (params, want) in [
            // 实测：negatives.multiple_edges_string_list
            (
                json!({"edgeIdList": "1,2", "attributes": []}),
                "获取路段信息失败：edgeIdList不是列表类型",
            ),
            (
                json!({"attributes": []}),
                "获取路段信息失败：edgeIdList不是列表类型",
            ),
            (
                json!({"edgeIdList": null, "attributes": []}),
                "获取路段信息失败：edgeIdList不是列表类型",
            ),
            (
                json!({"edgeIdList": 1, "attributes": []}),
                "获取路段信息失败：edgeIdList不是列表类型",
            ),
            (
                json!({"edgeIdList": [1, "2"], "attributes": []}),
                "获取路段信息失败：edgeIdList中包含非数字类型",
            ),
            (
                json!({"edgeIdList": [null], "attributes": []}),
                "获取路段信息失败：edgeIdList中包含非数字类型",
            ),
            (
                json!({"edgeIdList": [true], "attributes": []}),
                "获取路段信息失败：edgeIdList中包含非数字类型",
            ),
            // 越 `i32` 范围**不在此列**：原版 `intValue()` 饱和而不是抛
            //（JLS §5.1.3）。饱和面由
            // `multiple_edges_saturates_huge_edge_id_like_java` 锁死（D02 / TD-104）。
        ] {
            assert_eq!(
                ask("getMultipleEdgesInfo", &params, &mut sim),
                want,
                "参数 {params}"
            );
        }
    }

    /// `edgeIdList` 接受 `1` 与 `1.0`（原版 `Number.intValue()`），`1.5` 向零截断成 `1`。
    ///
    /// 这是**原版语义的忠实复刻**（`((Number) edgeId).intValue()`），不是本实现的发挥；
    /// 与 `int_param`（`edgeId` 单值）的「非整数即类型错误」**不同**——两条路径的
    /// 原版写法本来就不同（单值走 `Integer.parseInt`，列表元素走 `Number.intValue()`）。
    #[test]
    fn multiple_edges_accepts_integral_and_truncates_fractional_numbers() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [1.0, 1.5], "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"1":{"laneNumber":2}}"#,
            "`1.0` 与 `1.5` 都落到边 1（`intValue()` 向零截断）"
        );
    }

    /// **饱和组判别用例（D02 验收 2 第 1 条）**：`edgeIdList: [1e300]` ⇒ **成功**且 id = `i32::MAX`。
    ///
    /// 期望值来源（不重算实现表达式）：`F:\rs\decompiled` 的
    /// `ValueRetrieval/Impl/EdgeValueRetrieval.java:254` 是 `((Number) edgeId).intValue()`，
    /// 而 JLS §5.1.3 规定 `double → int` 窄化对超范围值**饱和**到 `Integer.MAX_VALUE`
    /// （不是抛异常、不是截成某个「就近」值）。
    ///
    /// 为什么 fixture 里真放一条 `edge = i32::MAX` 的路段：只有该 id 在表内时响应才是
    /// **成功**形态（`{id: {attrs}}`）并逐字回显那个 id；否则只能靠错误串里的数字间接判读，
    /// 「转换对了」与「转换错了」会共用同一个错误串外壳。本用例因此同时锁两件事：
    /// 转换结果 = `2147483647`，且这条路径**成功**而不是报类型错。
    ///
    /// 改前必须红：旧实现走 `number_as_i32`，`1e300` 有限但超 `i32` 范围 ⇒ `None`
    /// ⇒ `获取路段信息失败：edgeIdList中包含非数字类型`（拒绝面）。
    #[test]
    fn multiple_edges_saturates_huge_edge_id_like_java() {
        let mut sim = sim_with(net_with(vec![road(i32::MAX, 2)]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [1e300], "attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"2147483647":{"laneNumber":2}}"#,
            "`((Number) 1e300).intValue()` = Integer.MAX_VALUE ⇒ 命中 edge 2147483647"
        );
    }

    /// **契约差异组防腐用例（D02 验收 2 第 3 条）**：`lane_api` / `vehicle_api` 的
    /// `int_list` 对 `7.5` **仍报错**。
    ///
    /// ## 这不是「行为变更证据」，是防腐用例
    ///
    /// 两侧**改动前后都绿**（`lane_api` / `vehicle_api` 本来就不接受 `7.5`），
    /// 本票也**有意不改**它们（`CONSENSUS.md` §3.3 的「有意偏离组」）。它唯一的作用是
    /// **防止后来者顺手把 5 份 `int_list` 统一成 1 份**：一旦有人「统一简化」，本用例立刻变红，
    /// 并把下面两条源码依据顶到脸上。
    ///
    /// 源码依据（两处不同不是笔误，原版本来就分叉）：
    /// - `StateChanging/Impl/ChangeEdgeState.java:62-63`：`vehicleTypeRestriction` 被**原样**存进
    ///   `ArrayList`，**零转换**；消费侧拿 `Double` 比 `Integer` 车型 id ⇒ 非整数值在原版里
    ///   永远匹配不上、等于「白写」。Rust 侧覆盖层是 `Vec<i32>`，必须在这里转 ⇒ 截断会造出
    ///   原版**没有**的限行行为（`[7.5]` 变成「限行车型 7」）⇒ 取拒绝侧。
    /// - `StateChanging/Impl/ChangeVehicleState.java:661`：`(Integer) targetLanes.get(i)` 强转
    ///   Gson 的 `Double` ⇒ 原版**恒 `ClassCastException`**（`spike-orig-online.md` §Q4(f) 实测）；
    ///   本实现按意图实现，对非整数取拒绝而不是替原版补一个截断语义。
    ///
    /// 为什么这条用例写在 `road_api.rs`：本票文件范围把 `lane_api.rs` / `vehicle_api.rs`
    /// 锁成**零 diff**（验收 4），防腐断言只能挂在同票可写的文件上。
    #[test]
    fn lane_and_vehicle_int_list_still_reject_fractional_values() {
        // lane_api：覆盖层是 Vec<i32>，截断会造出原版没有的「限行车型 7」
        let mut lane_sim = sim_with(net_with(vec![road(3, 1)]));
        assert_eq!(
            crate::lane_api::dispatch(
                "setLaneVehicleTypeRestriction",
                &json!({"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [7.5]}),
                &mut lane_sim
            ),
            Some("设置车道限行类型失败：vehicleTypeRestriction中包含非数字类型".to_string()),
            "lane_api 必须继续拒绝 7.5（零转换语义在 Rust 侧的落法）"
        );
        // vehicle_api：原版此命令恒 CCE，本实现按意图实现并拒绝非整数
        let mut veh_sim = sim_with(net_with(vec![road(1, 3)]));
        assert_eq!(
            crate::vehicle_api::dispatch(
                "setMultipleVehiclesTargetLane",
                &json!({"vehicleIdList": ["a"], "laneIdList": [7.5]}),
                &mut veh_sim
            ),
            Some("设置车辆目标车道失败：targetLaneList中包含非数字类型".to_string()),
            "vehicle_api 必须继续拒绝 7.5（恒 CCE 组在 Rust 侧的落法）"
        );
    }

    /// Falsify（票面 AC8 第 3 条）：`edgeIdList: []` ⇒ **`{}`**（空对象）。
    ///
    /// 依据是源码事实而不是猜测：`EdgeValueRetrieval.getMultipleEdgesInfo:254-270` 的循环
    /// 对空列表不执行 ⇒ `result` 空、`fail` 空 ⇒ 返回空 `HashMap` ⇒ Gson 给 `{}`。
    /// T-301 在线探针未单独跑这一条（`negatives` 里没有），故以源码语句顺序为唯一依据；
    /// 该假设已在证据文件里显式登记。
    #[test]
    fn falsify_empty_edge_id_list_never_errors() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for attrs in [json!([]), json!(["laneNumber"])] {
            assert_eq!(
                ask(
                    "getMultipleEdgesInfo",
                    &json!({"edgeIdList": [], "attributes": attrs}),
                    &mut sim
                ),
                "{}",
                "空 id 列表 ⇒ 空对象（不是 `路段[]不存在`、不是报错）"
            );
        }
    }

    /// 校验顺序：**`attributes` 错误先于「路段[x]不存在」**（`extra_probes.multiple_edges_both_missing`）。
    ///
    /// 实测：`{"edgeIdList": [1, 99]}`（缺 attributes）⇒ `attributes不是列表类型`，
    /// **不是** `路段[99]不存在`。原因：原版在循环内先对存在的边 1 调
    /// `getSingleEdgeInfo`，那一步先撞 `attributes` 校验。
    #[test]
    fn multiple_edges_attribute_error_wins_over_missing_id() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [1, 99]}),
                &mut sim
            ),
            "获取路段信息失败：attributes不是列表类型"
        );
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [1, 99], "attributes": ["bogus"]}),
                &mut sim
            ),
            "获取路段信息失败：未知路段参数请求: bogus"
        );
        // 边界：**所有** id 都不存在 ⇒ 循环里从不调 `getSingleEdgeInfo` ⇒
        // 走不到 attributes 校验，直接报 missing（源码语句顺序的必然结论）。
        assert_eq!(
            ask(
                "getMultipleEdgesInfo",
                &json!({"edgeIdList": [99]}),
                &mut sim
            ),
            "获取路段信息失败：路段[99]不存在",
            "全部 id 不存在时不会触到 attributes 校验"
        );
    }

    // ============ AC7：路由认领（4 条全 `Some`） ============

    /// AC7：4 条路段命令全部 `Some(..)`，且**不是** `server::dispatch` 的兜底串。
    ///
    /// 判别式用「不等于兜底串 `请求失败：未实现 {func}`」+「是合法 JSON 或 Java List 文本」，
    /// 而不是断言具体内容：内容正确性由上面各条单测覆盖，这条只锁**路由**。
    /// 命令集合来自 [`COMMANDS`] 表（T-128G 起表是唯一认领处）：
    /// 表条数 4 + 逐条有应答 + 表内命令名与 4 个期望名集合相等。
    #[test]
    fn dispatch_claims_exactly_the_four_road_commands() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        let cases = [
            ("getEdgeIdList", json!({}), "[1]".to_string()),
            (
                "getSingleEdgeInfo",
                json!({"edgeId": 1, "attributes": []}),
                "{}".to_string(),
            ),
            (
                "getMultipleEdgesInfo",
                json!({"edgeIdList": [], "attributes": []}),
                "{}".to_string(),
            ),
            ("getAllEdgesInfo", json!({"attributes": []}), r#"{"1":{}}"#.to_string()),
        ];
        assert_eq!(COMMANDS.len(), 4, "认领集合必须恰好 4 条");
        let mut table_names: Vec<&str> = COMMANDS.iter().map(|(name, _)| *name).collect();
        table_names.sort_unstable();
        let mut case_names: Vec<&str> = cases.iter().map(|(func, _, _)| *func).collect();
        case_names.sort_unstable();
        assert_eq!(table_names, case_names, "表内命令名必须恰好是这 4 条");
        for (func, params, want) in cases {
            assert_eq!(ask(func, &params, &mut sim), want, "{func}");
        }
        // 反向断言：**不**认领车道族与既有命令（那些归 lane_api / signal_api / vehicle_api）
        for func in [
            "getLaneIdList",
            "getSingleLaneInfo",
            "getAllLanesInfo",
            "setLaneSpeedLimit",
            "setLaneOpen",
            "setLaneVehicleTypeRestriction",
            "getAllVehiclesInfo",
            "getTrafficLightIdList",
            "getSimulationTime",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }

    // ============ AC1 / AC8：all-9 属性全量与 Falsify ============

    /// AC1 主断言：9 属性全量请求 ⇒ 键集合恰好 9 项，且**每项值都是预期形态**。
    ///
    /// 手算（不重算实现）：边 1 有 2 车道、两辆车 speed 20 / 30 ⇒
    /// - `vehicleNumber` = 2、`haltingNumber` = 0（都 ≥ 0.1）
    /// - `vehicleAverageSpeed` = (20+30)/2 = **25.0**
    /// - `laneNumber` = 2、`name` = `""`（O3 实测）
    /// - 4 个时间序列无数据 ⇒ `{}`（原版空 `HashMap`）
    #[test]
    fn single_edge_info_all_nine_attrs() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        put_car(&mut sim, "a", 1, 1, 10.0, 20.0);
        put_car(&mut sim, "b", 1, 2, 90.0, 30.0);

        let resp = ask(
            "getSingleEdgeInfo",
            &json!({"edgeId": 1, "attributes": all_attrs()}),
            &mut sim,
        );
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层是对象");
        assert_eq!(obj.len(), 9, "9 属性全部出现：{resp}");
        for key in all_attrs() {
            assert!(obj.contains_key(key), "{key} 必须出现：{resp}");
        }
        assert_eq!(obj["name"], json!(""), "O3 实测空串");
        assert_eq!(obj["haltingNumber"], json!(0));
        assert_eq!(obj["vehicleNumber"], json!(2));
        assert_eq!(obj["vehicleAverageSpeed"], json!(25.0), "(20+30)/2");
        assert_eq!(obj["laneNumber"], json!(2), "车道表大小");
    }

    /// AC8 Falsify ①：`attributes: null` ⇒ attributes 错误串，**不 panic**。
    ///
    /// 已并入 `single_edge_info_attribute_errors_verbatim`，此处保留独立用例是为了让
    /// 「票面 AC8 的 3 条手写失败输入」在测试名上可逐条核对（AC8 是本票的验收条）。
    #[test]
    fn falsify_attributes_null_and_null_element() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": null}),
                &mut sim
            ),
            "获取路段信息失败：attributes不是列表类型",
            "null 不是 List"
        );
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": [null]}),
                &mut sim
            ),
            "获取路段信息失败：attributes中包含非字符串类型",
            "null 元素不是 String"
        );
    }

    /// AC8 Falsify ②：`edgeId` 负数 / 极大值 / 极小值 ⇒ 错误串，**不 panic、不越界**。
    ///
    /// ## ⚠ 本测试的期望在 T-801-09b（TD-79）被**纠正过一次**，依据是真 JRE 实测
    ///
    /// 改前这条测试断言 `i32::MIN` / `i32::MAX` 走「路段x不存在」分支（即 `int_param` **接受**
    /// 它们）。那与 Java 相反：原版文本是 `Double.toString` 产物，
    /// `2147483647.0 → "2.147483647E9"`、`-2147483648.0 → "-2.147483648E9"`，
    /// `replaceAll("\\.0*$","")` 不动它们 ⇒ `Integer.parseInt` **抛**
    /// （真 JRE 1.8.0_421 实测）。故两值必须走**参数层**错误串。
    ///
    /// 负数侧仍走「路段不存在」（`-1` 的文本 `"-1.0"` 剥成 `"-1"` ⇒ `parseInt` 通过）。
    ///
    /// **可失败性**：`int_param` 若回到 `|v| <= i32::MAX` 旧面 ⇒ 本测试后两条立刻红。
    #[test]
    fn falsify_bad_edge_id_is_an_error_string() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        // ① 界内（`|v| < 1e7`）：解析成功 ⇒ 走「路段不存在」
        for (edge, want) in [
            (-1_i64, "获取路段信息失败：路段-1不存在"),
            (0, "获取路段信息失败：路段0不存在"),
            (9_999_999, "获取路段信息失败：路段9999999不存在"),
            (-9_999_999, "获取路段信息失败：路段-9999999不存在"),
        ] {
            assert_eq!(
                ask(
                    "getSingleEdgeInfo",
                    &json!({"edgeId": edge, "attributes": []}),
                    &mut sim
                ),
                want,
                "edgeId = {edge}"
            );
        }
        // ② 界外（`|v| >= 1e7`）⇒ 参数层错误串。**注意 `i32::MIN`/`i32::MAX` 也在这里**：
        //    它们完全在 i32 范围内，但 Java 侧文本是科学计数法 ⇒ `parseInt` 抛。
        for edge in [
            i32::MIN as i64,
            i32::MAX as i64,
            10_000_000,
            -10_000_000,
            i64::MAX,
        ] {
            assert_eq!(
                ask(
                    "getSingleEdgeInfo",
                    &json!({"edgeId": edge, "attributes": []}),
                    &mut sim
                ),
                "请求失败：edgeId不是数字类型",
                "edgeId = {edge}：Java Double.toString 切科学计数法 ⇒ parseInt 抛 ⇒ 参数层"
            );
        }
    }

    /// AC8 Falsify ③：极长属性名 / 空字符串属性名 ⇒ 未知参数错误串（不 panic）。
    ///
    /// 空串不是白名单成员 ⇒ `未知路段参数请求: `（**冒号+空格后为空**）。
    /// 这是原版的真实形态（`"..." + attribute`，`attribute` 为空串时尾部只有那个空格）。
    #[test]
    fn falsify_weird_attribute_names_still_report_unknown() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": [""]}),
                &mut sim
            ),
            "获取路段信息失败：未知路段参数请求: ",
            "空串属性名 ⇒ 尾部只有一个空格"
        );
        let long = "x".repeat(10_000);
        assert_eq!(
            ask(
                "getSingleEdgeInfo",
                &json!({"edgeId": 1, "attributes": [long.clone()]}),
                &mut sim
            ),
            format!("获取路段信息失败：未知路段参数请求: {long}"),
            "超长属性名不 panic、原样回显"
        );
    }

    // ============ getAlLEdgesInfo ============

    /// `getAllEdgesInfo`：`{edgeId: {attrs}}`，键 = 路网全部路段（升序）。
    ///
    /// 手算：三条边 1/2/3，车道数 2/2/1 ⇒ `laneNumber` 依次 2/2/1。
    #[test]
    fn all_edges_info_returns_every_edge() {
        let mut sim = sim_with(net_with(vec![road(3, 1), road(1, 2), road(2, 2)]));
        assert_eq!(
            ask(
                "getAllEdgesInfo",
                &json!({"attributes": ["laneNumber"]}),
                &mut sim
            ),
            r#"{"1":{"laneNumber":2},"2":{"laneNumber":2},"3":{"laneNumber":1}}"#
        );
    }

    /// `getAllEdgesInfo` 的 attributes 校验：**缺失即报错**
    /// （`extra_probes.all_edges_missing_attributes` 实测 `attributes不是列表类型`）。
    ///
    /// 与 `getAllVehiclesInfo` 的「缺失 = 全量」**相反**（票面语义要点 1）。
    #[test]
    fn all_edges_info_requires_attribute_list() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        for (params, want) in [
            (json!({}), "获取路段信息失败：attributes不是列表类型"),
            (
                json!({"attributes": null}),
                "获取路段信息失败：attributes不是列表类型",
            ),
            (
                json!({"attributes": [1]}),
                "获取路段信息失败：attributes中包含非字符串类型",
            ),
            (
                json!({"attributes": ["bogus"]}),
                "获取路段信息失败：未知路段参数请求: bogus",
            ),
        ] {
            assert_eq!(ask("getAllEdgesInfo", &params, &mut sim), want, "参数 {params}");
        }
    }

    /// 空路网 ⇒ `{}`（无键可装配；**不是**报错）。
    ///
    /// 注意：空路网 + 坏 attributes 也回 `{}` —— 源码 `EdgeValueRetrieval.java:272-279`
    /// 的校验在循环内，循环不执行就碰不到。这是**源码事实**，已在证据文件登记。
    #[test]
    fn all_edges_info_empty_network_is_empty_object() {
        let mut sim = sim_with(Network::default());
        assert_eq!(
            ask("getAllEdgesInfo", &json!({"attributes": ["name"]}), &mut sim),
            "{}"
        );
        assert_eq!(
            ask("getAllEdgesInfo", &json!({}), &mut sim),
            "{}",
            "空路网时循环体不执行 ⇒ 触不到 attributes 校验（源码语句顺序）"
        );
    }

    // ============ AC2 交叉：read 命令不写状态 ============

    /// 4 条命令全部**只读**：调用前后 `Simulator` 的时间序列表、车表、`time` 均不变。
    ///
    /// 这是「默认路径零影响」在协议层的直接判据（G1 逐字节的最强前置）。
    #[test]
    fn read_commands_do_not_mutate_state() {
        let mut sim = sim_with(net_with(vec![road(1, 2)]));
        put_car(&mut sim, "a", 1, 1, 10.0, 20.0);
        {
            let stats = sim.test_edge_time_stats_mut().entry(1).or_default();
            stats.entrance_count.insert(0, 3);
        }
        let before_vehicles = sim.vehicles().len();
        let before_time = sim.time();
        let before_entrance = sim.time_entrance_vehicle_count(1).clone();
        for (func, params) in [
            ("getEdgeIdList", json!({})),
            (
                "getSingleEdgeInfo",
                json!({"edgeId": 1, "attributes": all_attrs()}),
            ),
            (
                "getMultipleEdgesInfo",
                json!({"edgeIdList": [1], "attributes": all_attrs()}),
            ),
            (
                "getAllEdgesInfo",
                json!({"attributes": all_attrs()}),
            ),
        ] {
            let _ = ask(func, &params, &mut sim);
        }
        assert_eq!(sim.vehicles().len(), before_vehicles, "车表不得变化");
        assert_eq!(sim.time(), before_time, "时钟不得推进");
        assert_eq!(
            sim.time_entrance_vehicle_count(1).clone(),
            before_entrance,
            "时间序列表不得变化"
        );
    }


    /// **锁死两条饱和点不同的舍入路径**（`spec.md` §5.4）。
    ///
    /// 期望值来源是 **O4 原版实测**（`open_items.O4.results` 第 3 条：
    /// 输入 `1e9` ⇒ 回读 `{"speedLimit":214748.36}`）：
    /// `1e9_f32 * 1e4 = 9999999827968.0`（f32 乘积）⇒ `Math.round(float)` 饱和到
    /// `i32::MAX = 2147483647` ⇒ `/1e4 = 214748.359375` ⇒ `Float.toString` = `214748.36`。
    ///
    /// 语义本体已迁到 [`crate::java_number::round_float`]（TD-53），本测试锁的是
    /// **本模块的出口** [`float_attr`]：JSON 数值必须逐字是 `214748.36`。
    ///
    /// **反例守卫**：若误用 long 饱和（`round_double`），`1e9` 会原样返回 ⇒ 红。
    #[test]
    fn float_attr_saturates_at_java_int_max_not_long_max() {
        let saturated = round_float(1e9, 4) as f32;
        assert_eq!(saturated, 214_748.359_375_f32, "int 饱和点（O4 实测）");
        assert_eq!(
            round_float(-1e9, 4) as f32,
            -214_748.359_375_f32,
            "负侧同样 int 饱和"
        );
        assert_eq!(
            float_text(saturated),
            "214748.36",
            "原版输出串（O4 实测 214748.36）"
        );
        assert_eq!(
            float_attr(1e9).as_f64(),
            Some(214_748.36_f64),
            "float_attr 的 JSON 数值必须是 int 饱和值"
        );
        // 判别式：int 饱和必然**改变**量级（1e9 → 2.1e5）；long 饱和会原样返回 1e9。
        // 这条断言把「饱和」与「4 位舍入恰好等于原值」区分开，防止误用 long 饱和实现。
        assert!(
            saturated < ONE_GIGA_F32,
            "int 饱和必须把 1e9 压到 2.1e5 量级，实得 {saturated}"
        );
    }

    /// [`crate::java_number::round_float`]（原 `round4_f32`）复刻 Java `Math.round` 的
    /// **半值向 +∞**（不是 Rust `f32::round` 的远离零）。
    ///
    /// 期望值**独立来源**：numpy 按 IEEE-754 单精度逐位算出的 `Utils.java:12` 结果
    /// （`(float)Math.round(x * 1e4f) / 1e4f`，`Math.round(float)` 返回 `int`）。
    /// 手算示例（`0.00045_f32 * 1e4f` 恰为 `4.5`）：
    /// - `0.00045` ⇒ `4.5` ⇒ `floor(5.0)` ⇒ `5` ⇒ **`0.0005`**（半值向 +∞）
    /// - `-0.00045` ⇒ `-4.5` ⇒ `floor(-4.0)` ⇒ `-4` ⇒ **`-0.0004`**（向 +∞，即向零靠）
    /// - `0.00025` ⇒ `2.5` ⇒ `3` ⇒ `0.0003`
    ///
    /// ⚠️ 不要用 `0.00035` 当半值样例：`0.00035_f32` 的实际值是 `0.0003499999875`，
    /// 乘 `1e4f` 得 `3.4999998`（不是 `3.5`）⇒ 舍入到 `0.0003`。这是 f32 表示误差，
    /// 不是「远离零」语义（本文件曾把这条写成 `0.0004`，被真实算术推翻）。
    #[test]
    fn float_round_matches_java_math_round_semantics() {
        for (raw, want) in [
            (0.0_f32, 0.0_f32),
            (5.0, 5.0),
            (28.57, 28.57),
            (1.234_567_9, 1.2346),
            (-1.234_567_9, -1.2346),
            // 半值向 +∞（正负两侧）
            (0.00045, 0.0005),
            (-0.00045, -0.0004),
            (0.00025, 0.0003),
            (0.00125, 0.0013),
            // f32 表示误差导致 scaled 略小于 .5 的情形（**不进位**）
            (0.00035, 0.0003),
            (-0.00035, -0.0003),
            (f32::NAN, 0.0),
            (f32::INFINITY, 214_748.359_38),
            (f32::NEG_INFINITY, -214_748.359_38),
        ] {
            assert_eq!(
                round_float(f64::from(raw), 4) as f32,
                want,
                "round_float({raw}, 4) as f32"
            );
        }
    }

    /// **T-312 / TD-50 核心 AC**：`+0.5` 必须落在 f64，否则在 `[838.89, 1677.58]`
    /// 带内与 Java `Math.round(float)` 不等价。
    ///
    /// **成因**：旧实现 `((x * 1e4f32) + 0.5f32).floor()` 的加法在 f32 里做。
    /// 当 `scaled = x * 1e4` 落在 `[2^23, 2^24)`（即 `x ∈ [838.8608, 1677.7216]`）时，
    /// f32 的 ulp 已 ≥ 1，`scaled + 0.5` 会被舍入到相邻偶数 ⇒ 结果比真值高 1 ulp；
    /// 之后 `floor` 若恰好跨过整数边界，就多进 1。
    ///
    /// **期望值来源（独立于实现）**：Java `Math.round(float)` 规范是
    /// `(int)Math.floor(a + 0.5f)`（`a` 为 float 乘积），但 `+0.5` 在**规范值**层面
    /// 对 Java 而言也是在 float 内完成的 —— **关键区别在 `Math.round` 的语义等价于
    /// `floor(x + 0.5)` 在 double 里求值**（`Math.round(float)` 的 JLS 定义为
    /// `(int)Math.floor(f + 0.5d)`，`+0.5d` 是 **double**）。
    /// 原版 jar 实测（M3 期末四轴，7 组输入）与 f64 加法版本**逐字相同**，
    /// 与 f32 加法版本在带内分叉 ⇒ 以 f64 加法为准。
    ///
    /// 分叉实测（主会话 `check_round4.py`）：带内 200k 点采样 **45.66%** 分叉；
    /// 真实值域：速度 0..40 为 0.885%、加速度 −5..5 为 0.109%、行程时间 0..400 为 8.198%。
    ///
    /// **注意**：`bucket_key`（时间桶键）**不受影响** —— 逐一遍历桶号 1..37000，
    /// 两种加法分叉 **0 个**（`bucket*1000` 是整数且在 2^24 内，`+0.5` 精确）。
    #[test]
    fn float_round_uses_f64_addition_in_precision_band() {
        for (raw, want) in [
            // 带内四点：旧 f32 加法给 838.861023 / 838.861572 / 900.000183 / 1024.003174
            (838.8609_f32, 838.8609_f32),
            (838.8615, 838.8615),
            (900.0001, 900.0001),
            (1024.003, 1024.003),
            // 带外对照：必须不变（防改出新偏差）
            (30.0, 30.0),
            (22.5, 22.5),
            (28.57, 28.57),
            (1666.6666, 1666.6666),
            (2000.0, 2000.0),
        ] {
            assert_eq!(
                round_float(f64::from(raw), 4) as f32,
                want,
                "round_float({raw}, 4) as f32 必须等于原值（f64 加法）"
            );
        }
        // 显式证明旧 f32 加法会给出不同答案（这是本测试的判别力）
        let scaled_f32 = 838.8609_f32 * 1e4_f32;
        let old_style = ((scaled_f32 + 0.5_f32).floor() as i32 as f32) / 1e4_f32;
        assert_ne!(old_style, 838.8609_f32, "旧 f32 加法确实分叉（否则本测试无判别力）");
        assert_eq!(
            round_float(838.8609, 4) as f32,
            838.8609_f32,
            "新实现必须与原值一致"
        );
    }

    /// **T-312**：时间桶键必须是 10 Hz 分桶文本，且 1..37000 全域不受 f32/f64 分叉影响。
    ///
    /// 这是「修 T-312 不会改变任何键集合」的证据 —— 若哪天有人把 `bucket_key` 改成
    /// 别的舍入口径，这条会红。
    #[test]
    fn bucket_key_format_is_stable_across_precision_fix() {
        // 形态：恰好一位小数（`9.0` / `11.2` / `3700.0`），不是整数文本也不是多位小数
        for bucket in [1_i64, 10, 112, 900, 1024, 3700, 37000] {
            let k = bucket_key(bucket);
            let dot = k.find('.').unwrap_or_else(|| panic!("bucket {bucket} 的键 {k:?} 缺少小数点"));
            assert_eq!(
                k.len() - dot - 1,
                1,
                "bucket {bucket} 的键 {k:?} 必须恰好一位小数"
            );
        }
        // 1..37000 抽样：键恒等于 `bucket/10` 的最短 f32 表示
        for bucket in (1..=37000_i64).step_by(37) {
            let want = float_text((bucket as f64 / 10.0) as f32);
            assert_eq!(
                bucket_key(bucket),
                want,
                "bucket {bucket} 的键应恒为 bucket/10 的最短表示"
            );
        }
    }

    // T-801-02：原 `f32_text_keeps_java_float_to_string_shape` 随实现迁入
    // `proto_util`；TD-53 又随实现迁入 `java_number::tests::float_text_keeps_java_float_to_string_shape`
    // （每轮都是「测试与实现同文件」）。
}
