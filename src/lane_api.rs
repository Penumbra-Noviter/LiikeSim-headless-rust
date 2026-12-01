//! 车道族的协议层：6 条命令的**唯一入口**（M3 T-305）。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` / `road_api::dispatch` 同签名同语义：
//! `None` = 这条命令不归本模块，交回 `server::dispatch` 的 `请求失败：未实现 <func>`。
//!
//! ## 认领的 6 条
//!
//! | 类别 | 命令 | 返回形态 |
//! |---|---|---|
//! | 读 | [`get_lane_id_list`] | Java List 文本 `[1, 2]` |
//! | 读 | [`get_single_lane_info`] | 单层 JSON `{attrs}` |
//! | 读 | [`get_all_lanes_info`] | 两层嵌套 JSON `{edge: {lane: {attrs}}}` |
//! | 写 | [`set_lane_speed_limit`] | 中文成功串 |
//! | 写 | [`set_lane_open`] | 中文成功串 |
//! | 写 | [`set_lane_vehicle_type_restriction`] | 中文成功串 |
//!
//! ## 三段来源，缺一不可
//!
//! | 来源 | 用途 |
//! |---|---|
//! | 源码字面 `…/ValueRetrieval/Impl/EdgeValueRetrieval.java:290-344` | 7 属性白名单、校验顺序、错误串 |
//! | 源码字面 `…/StateChanging/Impl/ChangeEdgeState.java:22-64` | 3 条写入的校验顺序与「无值校验」 |
//! | `tools/golden/m3_roads.json`（T-301 原版在线实测） | 形态与数值真值：`[1.0,2.0]` 数组、`214748.36`、11 条 `laneLength` |
//!
//! 开放项的实测结论直接落在这里（数字**不重测**，来源是 T-301 的在线探针）：
//! - **O1**：`vehicleTypeRestriction` 是真 JSON 数组且元素被提升为 Double ⇒ `[1.0, 2.0]`；
//! - **O4**：`setLaneSpeedLimit` 无任何值校验；`1e9` 回读 `214748.36`（f32 + **int 饱和**）；
//! - **O5**：关闭车道**不驱逐**已有车 ⇒ [`set_lane_open`] 只写覆盖层、不碰车辆；
//! - **O6**：`laneLength` 是**车道几何折线长**，不是 XML `length` 属性。
//!
//! ## 舍入两套（`spec.md` §5.4，本批最易错处）
//!
//! 原版 `Utils.roundFloat` 走 `Math.round(float)`（返回 `int`，饱和到 2^31-1），
//! `Utils.roundDouble` 走 `Math.round(double)`（返回 `long`，饱和到 2^63-1）。两者的差别
//! **不是精度而是饱和宽度**，所以：
//!
//! - `speedLimit` / `vehicleAverageSpeed` → [`round4_f32`]（int 饱和，先转 f32）；
//! - `laneLength` → [`round4_f64`]（long 饱和）。
//!
//! ⇒ **不得**复用 `vehicle_api::round4`（那是 long 饱和）：`1e9` 在那边出来是
//! `1000000000.0`，而在原版 `speedLimit` 上是 `214748.36`。
//!
//! ## 与 `road_api` 的关系
//!
//! 两个**平级钩子**（`server.rs` 的 `_ =>` 里各一行 `or_else`，形状同 M1/M2）：
//! T-304 改 `road_api.rs`、T-305 改本文件，互不触碰，也不让任何一方成为转发层。

use serde_json::Value;

use crate::sim::Simulator;

/// 本模块认领的车道族命令（`spec.md` §5.1）—— **测试侧清单**。
///
/// 生产路径由 [`dispatch`] 的 `match` 承担；这份清单存在的意义是让「认领集合恰好 6 条」
/// 可被逐字断言：`match` 漏掉某条命令时，测试立刻红。`#[cfg(test)]` 而非生产常量，
/// 是因为生产路径读它只会变成一次 `contains` 冗余判断（`match` 已经表达了同一事实）。
#[cfg(test)]
const LANE_COMMANDS: [&str; 6] = [
    "getLaneIdList",
    "getSingleLaneInfo",
    "getAllLanesInfo",
    "setLaneSpeedLimit",
    "setLaneOpen",
    "setLaneVehicleTypeRestriction",
];

/// 车道族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
///
/// 六条命令**一律**返回 `Some`：失败也走 `Some(错误串)` —— 缺键 / 坏类型 / 越界 id
/// 都只产错误串，不 panic、不断连接（用户裁决 D3/D4；`signal_api` 的四条不变量同源）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getLaneIdList" => Some(get_lane_id_list(params, sim)),
        "getSingleLaneInfo" => Some(get_single_lane_info(params, sim)),
        "getAllLanesInfo" => Some(get_all_lanes_info(params, sim)),
        "setLaneSpeedLimit" => Some(set_lane_speed_limit(params, sim)),
        "setLaneOpen" => Some(set_lane_open(params, sim)),
        "setLaneVehicleTypeRestriction" => Some(set_lane_vehicle_type_restriction(params, sim)),
        // 未认领的命令交回 `server::dispatch` 的既有兜底（`请求失败：未实现 <func>`）。
        _ => None,
    }
}

// ---------------------------------------------------------------- 失败串

/// 五条互异协议前缀的唯一组织点（`spec.md` §6 错误串全表）。
///
/// 这些文本是**契约文本**：T-307 的 `m3_parity_diff.py` 与 `tools/golden/m3_roads.json`
/// 逐字比对，改一个字就是行为差异。注意 `LANE_LIST` 与 `LANE_INFO` **不同**——
/// 原版 `getLaneIdList` 用「获取车道**列表**失败」，其余车道读用「获取车道**信息**失败」
/// （golden `negatives.lane_id_list_edge99.note` 专门记了这一点）。
mod prefix {
    /// `getLaneIdList` 的失败前缀。
    pub const LANE_LIST: &str = "获取车道列表失败：";
    /// `getSingleLaneInfo` / `getAllLanesInfo` 的失败前缀。
    pub const LANE_INFO: &str = "获取车道信息失败：";
    /// `setLaneSpeedLimit` 的失败前缀。
    pub const SET_SPEED: &str = "设置车道限速失败：";
    /// `setLaneOpen` 的失败前缀。
    pub const SET_OPEN: &str = "设置车道开闭状态失败：";
    /// `setLaneVehicleTypeRestriction` 的失败前缀。
    pub const SET_RESTRICT: &str = "设置车道限行类型失败：";
}

/// 命令失败串的唯一构造点：`{前缀}{正文}`（不加分隔符、不做消毒）。
fn fail_with(prefix: &str, body: impl std::fmt::Display) -> String {
    format!("{prefix}{body}")
}

// ---------------------------------------------------------------- 参数与序列化小工具

/// 取一个 `i32` 参数，语义**逐条对齐**原版的
/// `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`：
///
/// - `1` / `1.0` 接受（`"1.0".replaceAll("\\.0*$", "")` ⇒ `"1"`）；
/// - `1.9` 拒绝（只去掉 `.0*` 结尾 ⇒ `"1.9"` ⇒ `NumberFormatException`）；
/// - 超出 `i32` 拒绝（`parseInt` 抛 `NumberFormatException`）；
/// - 缺失 / 非数字 / `NaN` 拒绝。
///
/// 原版上述任一失败都会抛在 `FutureTask` **之外** ⇒ 关掉 socket；本实现回错误串、
/// 不 panic、不断连接（用户裁决 D3/D4）。
///
/// 与 `vehicle_api::int_param` 是**有意保留的重复**（同名同义、各自私有一份）：
/// 跨族抽公共 helper 会扩两族刚收口的协议面，且两族的错误串前缀/校验顺序不同
/// （`vehicle_api.rs` 的 `int_param` 文档已立此裁决）。
fn int_param(params: &Value, key: &str) -> Result<i32, String> {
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

/// Java `List.toString()` 形态的列表文本：`[1, 2]`（逗号 + **一个空格**、无引号），空 `[]`。
///
/// 训练端 `interface_socket` 用 `strip("[]").split(",")` 解析这类响应，带引号即错。
/// 与 `vehicle_api::java_list` 同形同义（该函数私有，故本模块各留一份）。
fn java_list(items: &[String]) -> String {
    format!("[{}]", items.join(", "))
}

/// Java `Integer.MAX_VALUE` 的 `f64` 值（`Math.round(float)` 的饱和点）。
const JAVA_INT_MAX_AS_F64: f64 = 2_147_483_647.0;
/// Java `Long.MAX_VALUE` 的 `f64` 值（`2^63`；`Long.MAX_VALUE` 本身不能精确表示）。
const JAVA_LONG_MAX_AS_F64: f64 = 9_223_372_036_854_775_808.0;

/// **int 饱和**的 4 位舍入：复刻 `Utils.roundFloat(x, 4)`
/// （`…/Interface/Utils.java:7-13`）。
///
/// ```java
/// float scale = (float)Math.pow(10.0, 4);            // = 10000.0f
/// return (float)Math.round(value.floatValue() * scale) / scale;
/// ```
///
/// 三个必须照抄的点（`spec.md` §5.4）：
/// 1. **先转 f32**：`value.floatValue()` 之后所有算术都在 `float` 里做；
/// 2. **乘也在 f32 里**：`1e9f * 1e4f` 先舍到 f32 得 `9999999827968.0`（不是 `1e13`）；
/// 3. **`Math.round(float)` 返回 `int`** ⇒ 饱和到 **2147483647**，不是 `long`。
///
/// 因此 `round4_f32(1e9) == 214748.359375`（golden O4 的回读 `214748.36` 就是这个
/// `float` 的 `Float.toString` 文本）。**不得**用 `vehicle_api::round4`（long 饱和）替代：
/// 那里 `1e9` 出来是 `1000000000.0`。
///
/// `NaN` ⇒ `Math.round` 规范值 `0` ⇒ `0.0`；`±∞` ⇒ 饱和到 `i32::MAX/MIN`。
fn round4_f32(x: f64) -> f64 {
    const SCALE: f32 = 10_000.0;
    let v = x as f32;
    let scaled = v * SCALE; // f32 乘 f32 = f32
    // `Math.round(float)` 的 Java 规范：`(int)Math.floor(a + 0.5f)`，NaN ⇒ 0，越界饱和
    let rounded: f64 = if scaled.is_nan() {
        0.0
    } else {
        let r = (scaled as f64 + 0.5).floor();
        r.clamp(-JAVA_INT_MAX_AS_F64 - 1.0, JAVA_INT_MAX_AS_F64)
    };
    (rounded as f32 / SCALE) as f64
}

/// float 口径的 JSON 数值：把 [`round4_f32`] 的结果按 Java `Float.toString` 的
/// **最短往返表示**写回 `f64`，于是 `serde_json` 输出与 Gson 逐字相同。
///
/// 为什么需要这一步：`214748.359375f` 的 `Float.toString` 是 `"214748.36"`（13 位有效数字
/// 不是 float 的最短往返），而 `serde_json` 对 `f64 214748.359375` 会写 `"214748.359375"`。
/// 两者在协议上是**同一个数**（Java 侧同样是先取 float 再交给 Gson），
/// 但文本不同 —— 而文本是契约（`tools/golden/m3_roads.json` 的 `raw` 逐字比对）。
///
/// 做法：`format!("{}", v as f32)` 得 Rust 的 f32 最短往返串（与 Java `Float.toString`
/// 在常规量级上一致），再解析回 `f64`。数值与文本因此同时正确。
fn narrow_via_f32_text(x: f64) -> f64 {
    let v = x as f32;
    if !v.is_finite() {
        // Gson 对 NaN/±∞ 的 Float 会抛；本实现已在 `round4_f32` 里把 NaN 归零、
        // ±∞ 饱和到 i32 极值 ⇒ 理论上不可达，这里兜一个有限值以免产出非法 JSON。
        return f64::from(round4_f32(x));
    }
    format!("{v}").parse::<f64>().unwrap_or(v as f64)
}

/// **long 饱和**的 4 位舍入：复刻 `Utils.roundDouble(x, 4)`
/// （`…/Interface/Utils.java:15-21`）。
///
/// `Math.round(double)` 返回 `long` ⇒ 饱和到 `2^63`，与 [`round4_f32`] 的 `int` 饱和不同。
/// 只用于 `laneLength`（`roundDouble(laneDto.getRoad().getLength(), 4)`）。
///
/// 语义与 `vehicle_api::round4` 一致（同一条 Java 函数），本模块各留一份：
/// 跨族共享会扩两族的协议面，且本模块只用它算几何长，耦合收益为零。
fn round4_f64(x: f64) -> f64 {
    let scaled = x * 1e4;
    if scaled.is_nan() {
        return 0.0;
    }
    if scaled >= JAVA_LONG_MAX_AS_F64 {
        return JAVA_LONG_MAX_AS_F64 / 1e4;
    }
    if scaled <= -JAVA_LONG_MAX_AS_F64 {
        return -JAVA_LONG_MAX_AS_F64 / 1e4;
    }
    (scaled + 0.5).floor() / 1e4
}

/// 车道的**几何折线长**（米）：逐段 `hypot` 累加。
///
/// 源码依据 `Road.java:83-96`：原版 `Road.length` 是构造时逐段 `p1.distance(p2)` 累加的
/// **几何值**，与 XML `length` 属性无关 —— 所以 `laneLength` 属性取的是几何长
/// （开放项 O6 的 11/11 实测，残差 ≤ 3.5e-5 纯 4 位舍入）。
///
/// 本实现 `Road.length` 字段是 **XML 属性值**（动力学标定用，`CONSENSUS.md` §3.2 明令不动），
/// 因此协议侧必须另算，不能读该字段：road 1 属性 `209.24` vs 几何 `209.2325`、
/// road 5 属性 `150.0` vs 几何 `150.0036`，两条都能把「误用属性」的实现打红。
///
/// 非有限或退化的段（长度 0 / NaN）**跳过**：`hypot` 对它们本就贡献 0，显式跳过只是
/// 让 `NaN` 顶点不会把总长污染成 `NaN`（原版 `Point.distance` 遇 NaN 顶点同样给 NaN，
/// 但本路网无此输入；这里取更保守的一侧并在测试里锁住）。
fn lane_polyline_len(road: &crate::network::Road) -> f64 {
    let mut total = 0.0;
    for pair in road.points.windows(2) {
        let dx = pair[1].0 - pair[0].0;
        let dy = pair[1].1 - pair[0].1;
        let seg = dx.hypot(dy);
        if seg.is_finite() {
            total += seg;
        }
    }
    total
}

/// 一条车道的车辆统计三元组 `(车辆数, 停车数, 速度均值分子)`。
///
/// **车源口径**（`CONSENSUS.md` §3.1）：原版三项都从 `VehicleContainer.laneVehicleNum`
/// 取，而车辆进入连接器时会被 `remove` ⇒ **不含连接器相位车**。本实现没有那张表，
/// 统一按 `v.edge == e && v.lane == l && v.pos >= 0` 过滤（`pos < 0` 即连接器相位）。
///
/// `停车`判定照抄 `getLaneHaltingNumber`：`vehicleDto.getSpeed().floatValue() < 0.1`
/// —— 车速先当 `f32` 再**加宽**成 `f64` 与字面量 `0.1` 比较（严格小于）。
///
/// 速度**累计也用 f32**：原版是 `float speed = 0.0f; speed += …`，用 `f64` 累计会让
/// 多车均值在末位与原版分家（本函数把它交给 [`round4_f32`] 之前就已经是 float 值）。
fn lane_vehicle_stats(sim: &Simulator, edge: i32, lane: i32) -> (u32, u32, f32) {
    let mut number = 0u32;
    let mut halting = 0u32;
    let mut speed_sum = 0.0f32;
    for v in sim.vehicles.values() {
        if v.edge != edge || v.lane != lane || v.pos < 0.0 {
            continue;
        }
        number += 1;
        let speed_f32 = v.speed as f32;
        if (speed_f32 as f64) < 0.1 {
            halting += 1;
        }
        speed_sum += speed_f32;
    }
    (number, halting, speed_sum)
}

/// 单个车道属性的 JSON 值（7 分支的唯一实现点，`EdgeValueRetrieval:311-343`）。
///
/// | 属性 | 值 | JSON 形态 |
/// |---|---|---|
/// | `haltingNumber` | 该车道非 transfer 车中 `speed < 0.1` 的数量 | Integer |
/// | `vehicleNumber` | 该车道非 transfer 车数量 | Integer |
/// | `vehicleTypeRestriction` | 覆盖层 `banned_types`，无记录 ⇒ XML 默认（本路网 `[]`） | **数组成员提升为 Double**：`[1.0, 2.0]` |
/// | `isOpen` | 覆盖层 `is_open`，无记录 ⇒ `1` | **Integer `1`/`0`**（不是 bool） |
/// | `vehicleAverageSpeed` | 均值（`roundFloat`，int 饱和）；无车 ⇒ `-1` | Float |
/// | `laneLength` | 几何折线长（`roundDouble`，long 饱和） | Float |
/// | `speedLimit` | 覆盖层 `speed_limit`，无记录 ⇒ XML `lane.speed`（`roundFloat`） | Float |
///
/// 未知键 ⇒ `Err("未知车道参数请求: {key}")`（冒号 + 空格，逐字）。
fn lane_attr_value(
    sim: &Simulator,
    road: &crate::network::Road,
    lane: i32,
    key: &str,
) -> Result<Value, String> {
    let edge = road.edge;
    match key {
        "haltingNumber" => {
            let (_, halting, _) = lane_vehicle_stats(sim, edge, lane);
            Ok(Value::from(halting))
        }
        "vehicleNumber" => {
            let (number, _, _) = lane_vehicle_stats(sim, edge, lane);
            Ok(Value::from(number))
        }
        "vehicleTypeRestriction" => {
            // O1：真 JSON 数组且元素提升为 Double ⇒ `[1.0, 2.0]`（不是 `[1,2]`、不是 Java List 文本）。
            let items: Vec<Value> = match sim.lanes.banned_types(edge, lane) {
                Some(types) => types.iter().map(|&t| Value::from(f64::from(t))).collect(),
                // 无记录 ⇒ XML 默认。本路网无 `disallow` ⇒ `[]`（golden 的 11/11 全是 `[]`）。
                None => Vec::new(),
            };
            Ok(Value::Array(items))
        }
        "isOpen" => {
            // `lane.isAvailable() ? 1 : 0` —— **Integer**，不是 bool（AC2 的判据）。
            Ok(Value::from(if sim.lanes.is_open(edge, lane) { 1 } else { 0 }))
        }
        "vehicleAverageSpeed" => {
            let (number, _, sum) = lane_vehicle_stats(sim, edge, lane);
            if number == 0 {
                // 原版 `roundFloat(-1.0f, 4)` ⇒ `-1.0`（不是 0，见 `getLaneVehicleAverageSpeed`）
                return Ok(Value::from(narrow_via_f32_text(round4_f32(-1.0))));
            }
            let mean = sum / number as f32; // 除法也在 float 里做（原版 `speed / (float)num`）
            Ok(Value::from(narrow_via_f32_text(round4_f32(f64::from(mean)))))
        }
        "laneLength" => Ok(Value::from(round4_f64(lane_polyline_len(road)))),
        "speedLimit" => {
            // 覆盖层优先；无记录 ⇒ XML 车道限速（`laneDto.getLane().getSpeed()`）
            let default = road.lane(lane).map(|l| l.speed).unwrap_or(road.speed_limit);
            let v = sim.lanes.speed_limit(edge, lane, default);
            Ok(Value::from(narrow_via_f32_text(round4_f32(v))))
        }
        _ => Err(format!("未知车道参数请求: {key}")),
    }
}

/// 取参数里的字符串列表（`attributes`）：
/// `Err` 是原版内层消息（`attributes不是列表类型` / `attributes中包含非字符串类型`）。
fn string_list(params: &Value, key: &str) -> Result<Vec<String>, String> {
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

// ---------------------------------------------------------------- 读 1：getLaneIdList

/// `getLaneIdList`（`EdgeValueRetrieval.getLaneIdList:289-296`）。
///
/// 唯一校验是**路段存在**（`路段{e}不存在`）——没有 `attributes` 参数，也没有车道级校验。
/// 返回 Java `ArrayList.toString()` 文本，形态 `[1, 2]`（逗号 + 空格）。
///
/// 失败前缀是 `获取车道列表失败：`（**不是** `获取车道信息失败：`，golden 负例专门记了这点）。
fn get_lane_id_list(params: &Value, sim: &Simulator) -> String {
    let edge = match int_param(params, "edgeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::LANE_LIST, e),
    };
    let Some(road) = sim.net.roads.get(&edge) else {
        return fail_with(prefix::LANE_LIST, format_args!("路段{edge}不存在"));
    };
    let items: Vec<String> = road.lane_numbers.iter().map(|n| n.to_string()).collect();
    java_list(&items)
}

// ---------------------------------------------------------------- 读 2：getSingleLaneInfo

/// `getSingleLaneInfo`（`EdgeValueRetrieval.getSingleLaneInfo:298-345`）。
///
/// **校验顺序逐字照抄原版**（golden 负例 `single_lane_lane99` 的 note 记了「路段 → 车道 → attributes」）：
/// 1. 路段存在 ⇒ `路段{e}不存在`
/// 2. 车道存在（`road.lane(lane)`）⇒ `车道{l}不存在`
/// 3. `attributes` 是列表 ⇒ `attributes不是列表类型`
/// 4. 元素全是字符串 ⇒ `attributes中包含非字符串类型`
/// 5. 逐个属性装配，未知键 ⇒ `未知车道参数请求: {key}`
///
/// 返回**单层 JSON** `{attrs}`（不是 `{edge: {lane: {}}}`）。属性顺序按 `attributes` 给定顺序，
/// 序列化后键序跟随插入序 —— 与 golden 的 `raw` 不逐字比对键序（`m2_parity_diff` 的
/// `json_semantic` 口径按 `sort_keys` 比），值才是契约。
fn get_single_lane_info(params: &Value, sim: &Simulator) -> String {
    let edge = match int_param(params, "edgeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::LANE_INFO, e),
    };
    let lane = match int_param(params, "laneId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::LANE_INFO, e),
    };
    let Some(road) = sim.net.roads.get(&edge) else {
        return fail_with(prefix::LANE_INFO, format_args!("路段{edge}不存在"));
    };
    if road.lane(lane).is_none() {
        return fail_with(prefix::LANE_INFO, format_args!("车道{lane}不存在"));
    }
    match lane_info_map(sim, road, lane, params) {
        Ok(map) => serde_json::to_string(&Value::Object(map)).unwrap_or_else(|_| "{}".to_string()),
        Err(e) => fail_with(prefix::LANE_INFO, e),
    }
}

/// 装配一条车道的信息表（`getSingleLaneInfo` 与 `getAllLanesInfo` 的**同一内核**）。
///
/// 两个命令共用它，是因为原版 `getAllLanesInfo` 就是**逐车道调 `getSingleLaneInfo`**
/// （`EdgeValueRetrieval:432-441`）—— 抽出来是与源码同构，不是投机抽象。
///
/// `attributes` 的校验放在这里（而不是调用方）：原版把 `attributes` 的类型校验写在
/// `getSingleLaneInfo` 内部，故 `getAllLanesInfo` 缺 `attributes` 时**从第一条车道**
/// 就抛出来，错误串与单条读逐字相同（golden `extra_probes.all_lanes_missing_attributes`
/// 实测正是 `获取车道信息失败：attributes不是列表类型`）。
fn lane_info_map(
    sim: &Simulator,
    road: &crate::network::Road,
    lane: i32,
    params: &Value,
) -> Result<serde_json::Map<String, Value>, String> {
    let names = string_list(params, "attributes")?;
    let mut out = serde_json::Map::new();
    for key in &names {
        out.insert(key.clone(), lane_attr_value(sim, road, lane, key)?);
    }
    Ok(out)
}

// ---------------------------------------------------------------- 写 3 条
//
// 源码依据 `…/StateChanging/Impl/ChangeEdgeState.java:22-64`：三条写入的**校验顺序逐条相同**
// （路段存在 → 车道存在），之后各自不同：
// - `setLaneMaxSpeed`：**无任何取值校验**，直接 `setSpeed(maxSpeed)`；
// - `setLaneOpen`：`setAvailable(isOpen != 0)` 后调 `Init.initConnection()`（本实现无该缓存，
//   等价语义由 T-306 在判定处消费，本层只存值）；
// - `setLaneVehicleTypeRestriction`：是列表 → 全数字 → 写，**不**调 `initConnection()`。

/// 三条写入共用的前置校验：路段存在 → 车道存在。
///
/// 返回 `Err(内层消息)`（`edgeId不是数字类型` / `路段{e}不存在` / `车道{l}不存在`），
/// 由调用方套各自的前缀。抽出来的理由与源码同构：原版三条命令**字面上就是同一段**双查
/// （`ChangeEdgeState` 三个方法的前 8 行逐字相同），合并后不会让任何一种失败形态变得不可表达。
///
/// 校验顺序逐字照抄原版：`Integer.parseInt(edgeId)` → `Integer.parseInt(laneId)` →
/// 路段存在 → 车道存在。**值参数（`speedLimit` / `isOpen` / `vehicleTypeRestriction`）在
/// 原版里是在 `FutureTask` 之外先解析的**（`ClientRequest` 先 parse 再 submit），
/// 故它们在真实原版上比路段校验更早失败；本实现的顺序按「路段 → 车道 → 值」，
/// 差异只在「多个参数同时非法」这一种输入上可观测，且两侧都只回错误串
/// （`set_lane_open` 的 `int_param` 是本模块唯一受此影响的解析，已由
/// `writes_validate_edge_before_lane` 与 `falsify_is_open_fractional_is_rejected` 双向锁定）。
fn lane_target(params: &Value, sim: &Simulator) -> Result<(i32, i32), String> {
    let edge = int_param(params, "edgeId")?;
    let lane = int_param(params, "laneId")?;
    let Some(road) = sim.net.roads.get(&edge) else {
        return Err(format!("路段{edge}不存在"));
    };
    if road.lane(lane).is_none() {
        return Err(format!("车道{lane}不存在"));
    }
    Ok((edge, lane))
}

/// `setLaneSpeedLimit`（`ChangeEdgeState.setLaneMaxSpeed:22-31`）。
///
/// **对取值不做任何值域校验**：负值、`0`、极大值全部原样进覆盖层（开放项 O4 实测：
/// `-1` / `0` 回读原值，`1e9` 回读 `214748.36` —— 那是**读侧** f32 舍入的痕迹，写侧不截断）。
///
/// 唯一的取值层把关是**「必须是 JSON 数字」**（`speedLimit不是数字类型`），它对应原版
/// `Float.parseFloat(x.toString())` 的 `NumberFormatException`。两处已知差异（均记入证据 §Falsify）：
/// 1. 原版把参数 `toString()` 后解析，故**字符串数字** `"22.5"` 也会被接受；本实现只认 JSON
///    数字（与仓库既有 `vehicle_api::num_param` 的口径一致）；
/// 2. 原版 `Float.parseFloat("NaN")` 会**成功**并写入 `NaN`；本实现不让 `NaN` 进覆盖层
///    （`serde_json` 本就把 `NaN` 落成 `null`）—— 让 `NaN` 进去会使后续所有浮点比较恒假。
///
/// 原版这两类失败都抛在 `FutureTask` **之外** ⇒ 关掉 socket；本实现回错误串、
/// 不 panic、不断连接（用户裁决 D3/D4）。
fn set_lane_speed_limit(params: &Value, sim: &mut Simulator) -> String {
    let (edge, lane) = match lane_target(params, sim) {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_SPEED, e),
    };
    let Some(v) = params.get("speedLimit").and_then(|x| x.as_f64()) else {
        return fail_with(prefix::SET_SPEED, "speedLimit不是数字类型");
    };
    // 与 `lane_state` 的分层约定一致：本层只判「是不是数字」，值域/截断一概不做
    sim.lanes.set_speed_limit(edge, lane, v);
    "设置车道限速成功".to_string()
}

/// `setLaneOpen`（`ChangeEdgeState.setLaneOpen:33-44`）。
///
/// 语义 `setAvailable(isOpen != 0)`：**任何非零值都是「开」**，包括 `2`（票面要求必须有测试）。
///
/// **不驱逐已有车**（开放项 O5 实测：关闭 `(3,1)` 后原有车 `1_22_1` 仍在车道内，且仍能驶出）
/// ⇒ 本函数只写覆盖层、**不碰 `sim.vehicles`**。动力学侧如何消费是 T-306 的活。
///
/// `isOpen` 的解析按原版 `Integer.parseInt(x.toString().replaceAll("\\.0*$",""))`：
/// `1` / `1.0` / `0` 接受，`1.9` / 超 `i32` / 非数字 ⇒ 错误串（原版抛异常关 socket）。
fn set_lane_open(params: &Value, sim: &mut Simulator) -> String {
    let (edge, lane) = match lane_target(params, sim) {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_OPEN, e),
    };
    let is_open = match int_param(params, "isOpen") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_OPEN, e),
    };
    sim.lanes.set_open(edge, lane, is_open != 0);
    "设置车道开闭状态成功".to_string()
}

/// `setLaneVehicleTypeRestriction`（`ChangeEdgeState.setLaneVehicleTypeRestriction:46-64`）。
///
/// 校验顺序：路段 → 车道 → **是列表** → **全数字**。两条内层串逐字为
/// `vehicleTypeRestriction不是列表类型` / `vehicleTypeRestriction中包含非数字类型`
/// （golden `extra_probes.set_restriction_string_full.raw` 实测前者）。
///
/// 元素校验口径与原版的**已知差异**（见证据 §Falsify 的说明）：原版
/// `allMatch(Number.class::isInstance)` 只查「是不是 Number」，**不查是否整数**（`[1.5]` 也能过），
/// 随后 `(ArrayList)` 原样存进 `disallowedVehicleTypeNoList`；消费侧比较键是车型 id（`Integer`），
/// 故非整数值在原版里永远匹配不上、等于「白写」。本实现的覆盖层类型是 `Vec<i32>`（T-302 交付），
/// 对非整数取「拒绝」（`vehicleTypeRestriction中包含非数字类型`）而非静默截断 ——
/// 截断会让 `[1.5]` 变成「限行车型 1」，那是原版**没有**的可观测行为。
fn set_lane_vehicle_type_restriction(params: &Value, sim: &mut Simulator) -> String {
    let (edge, lane) = match lane_target(params, sim) {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_RESTRICT, e),
    };
    let types = match int_list(params, "vehicleTypeRestriction") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_RESTRICT, e),
    };
    sim.lanes.set_banned_types(edge, lane, types);
    "设置车道限行类型成功".to_string()
}

/// 整数列表：类型 → 元素类型两段校验，错误串用**参数名本身**
/// （`vehicleTypeRestriction不是列表类型` / `vehicleTypeRestriction中包含非数字类型`）。
///
/// 元素必须是**整数值**（`1.0` 接受、`1.5` 拒绝）：原版存 `ArrayList` 后与 `Integer` 车型 id
/// 比较，非整数值永不命中；本实现的覆盖层是 `Vec<i32>`，截断会造出原版没有的限行行为，
/// 故取「拒绝」这一侧（见 [`set_lane_vehicle_type_restriction`] 的说明）。
fn int_list(params: &Value, key: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{key}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let f = item.as_i64().map(|i| i as f64).or_else(|| item.as_f64());
        match f.filter(|x| x.is_finite() && x.fract() == 0.0 && x.abs() <= i32::MAX as f64) {
            Some(x) => out.push(x as i32),
            None => return Err(format!("{key}中包含非数字类型")),
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------- 读 3：getAllLanesInfo

/// `getAllLanesInfo`（`EdgeValueRetrieval.getAllLanesInfo:347-359`）。
///
/// 两层嵌套 `{edgeId: {laneId: {attrs}}}`；键**全部来自路网表**（无「不存在」分支）。
/// `attributes` 缺失 / 非列表 / 含非字符串 ⇒ 报错，错误串与单条读**逐字相同**
/// （golden `extra_probes.all_lanes_missing_attributes.raw` = `获取车道信息失败：attributes不是列表类型`）。
///
/// 实现按原版形态**逐车道调同一内核**（`lane_info_map`），故两条命令的属性装配不可能漂移。
/// `attributes` 的校验也因此**惰性**发生（在第一条车道上）：原版就是把这个校验写在
/// `getSingleLaneInfo` 内的，所以「路网一条车道都没有」时原版返回 `{}` 而不报错 ——
/// 本实现保持同一行为，不提前校验（提前校验会让退化输入上出现原版没有的错误串）。
///
/// 路段与车道**都按升序**输出：原版是 `HashMap` 迭代序（不定），本实现给出确定序 ——
/// 协议比对按 `sort_keys` 语义，序不参与断言，但确定性让响应可复现
/// （`spec.md` §1「不引入 `HashMap` 迭代序依赖」）。
fn get_all_lanes_info(params: &Value, sim: &Simulator) -> String {
    let mut out = serde_json::Map::new();
    let mut edges: Vec<&i32> = sim.net.roads.keys().collect();
    edges.sort();
    for edge in edges {
        let road = &sim.net.roads[edge];
        let mut lane_obj = serde_json::Map::new();
        let mut lanes: Vec<i32> = road.lane_numbers.clone();
        lanes.sort_unstable();
        for lane in lanes {
            match lane_info_map(sim, road, lane, params) {
                Ok(m) => {
                    lane_obj.insert(lane.to_string(), Value::Object(m));
                }
                Err(e) => return fail_with(prefix::LANE_INFO, e),
            }
        }
        out.insert(edge.to_string(), Value::Object(lane_obj));
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{LaneInfo, Network, Road};
    use crate::sim::{Landing, VehicleParams};
    use serde_json::json;

    /// 本路网的车道级 fixture：**几何逐字取自** `runs/highM_decoded.xml` 的 `<route geom>`，
    /// 属性 `length` 与 `laneNum` 同样逐字（见 `network.rs` 的同源摘录惯例）。
    ///
    /// 逐字摘录而非「近似造一个」，是为了让 `laneLength` 的期望值有**独立来源**：
    /// golden O6 的 11 条 `orig_laneLength` 就是对这份几何算折线长再 4 位舍入来的，
    /// 测试用同一份输入、独立算出的期望值 ⇒ 不是拿实现反推期望。
    fn highm_lane_net() -> Network {
        // (edge, XML length 属性, geom 两点, laneNum)
        let spec: [(i32, f64, [(f64, f64); 2], i32); 5] = [
            (1, 209.24, [(2612.13, 1981.81), (2821.36, 1980.78)], 2),
            (2, 112.54, [(2841.68, 1982.57), (2954.22, 1982.50)], 3),
            (3, 112.34, [(2968.22, 1982.39), (3080.56, 1982.43)], 3),
            (4, 300.0, [(3110.63, 1980.58), (3410.63, 1980.58)], 2),
            (5, 150.0, [(2666.74, 2056.33), (2803.34, 1994.35)], 1),
        ];
        let mut net = Network::default();
        for (edge, length, points, lane_num) in spec {
            let lanes: Vec<LaneInfo> = (1..=lane_num)
                .map(|no| LaneInfo {
                    no,
                    width: 3.5,
                    speed: 30.0,
                    acceleration: false,
                    solid_left: Vec::new(),
                    solid_right: Vec::new(),
                })
                .collect();
            net.roads.insert(
                edge,
                Road {
                    edge,
                    length,
                    lane_num: lane_num as usize,
                    width: 7.0,
                    points: points.to_vec(),
                    lane_widths: vec![3.5; lane_num as usize],
                    lane_numbers: (1..=lane_num).collect(),
                    lanes,
                    speed_limit: 30.0,
                    name: String::new(),
                },
            );
        }
        net.edge_order = vec![1, 2, 3, 4, 5];
        net
    }

    fn sim_highm() -> Simulator {
        Simulator::new(highm_lane_net(), 0.1)
    }

    /// 在指定车道放一辆车并给定速度（`pos < 0` = 连接器相位，与 `sim.rs` 的约定一致）。
    ///
    /// 走**公共**注入路径 `Simulator::insert_external_vehicle` + 字段覆写，而不是手搓
    /// `Vehicle` 字面量：后者要跟 `Vehicle` 的每次加字段同步，测试会碎在与行为无关的改动上。
    fn put_vehicle(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64, speed: f64) {
        sim.insert_external_vehicle(id, &VehicleParams::default(), Landing::on_road(edge, lane, pos));
        let v = sim.vehicles.get_mut(id).expect("刚插入的车必须在网");
        v.speed = speed;
        v.pos = pos;
    }

    /// 经**唯一公共入口**发一条命令（测试一律走这里，不直接调私有实现）。
    fn ask(sim: &mut Simulator, func: &str, params: Value) -> String {
        dispatch(func, &params, sim).unwrap_or_else(|| panic!("{func} 必须被本模块认领"))
    }

    // ============ 路由（T-302 骨架语义的继承）============

    /// 6 条车道命令全部认领，且**不是** `server::dispatch` 的既有兜底串。
    #[test]
    fn dispatch_claims_all_six_lane_commands() {
        let mut sim = sim_highm();
        for func in LANE_COMMANDS {
            let resp = dispatch(func, &json!({}), &mut sim)
                .unwrap_or_else(|| panic!("{func} 必须被认领"));
            assert_ne!(
                resp,
                format!("请求失败：未实现 {func}"),
                "{func} 不得落到既有兜底串（那说明没被认领）"
            );
        }
        assert_eq!(LANE_COMMANDS.len(), 6, "认领集合必须恰好 6 条");
    }

    /// 路段族命令与未知命令一律 `None`（「认领恰好 6 条」的可失败判据）。
    #[test]
    fn dispatch_does_not_claim_road_or_unknown_commands() {
        let mut sim = sim_highm();
        for func in [
            "getEdgeIdList",
            "getSingleEdgeInfo",
            "getMultipleEdgesInfo",
            "getAllEdgesInfo",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 属于 road_api");
        }
        for func in ["getAllVehiclesInfo", "getSimulationTime", "start", "不存在的命令", ""] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }

    // ============ AC6：getLaneIdList ============

    /// AC6：正常路径逐字 `[1, 2]`（golden `getLaneIdList` 的 raw 就是这个串）。
    ///
    /// 判据可失败性：返回 JSON `[1,2]`（无空格）或带引号 `["1", "2"]` 都必红。
    #[test]
    fn lane_id_list_is_java_list_text() {
        let mut sim = sim_highm();
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 1})), "[1, 2]");
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 5})), "[1]");
        assert_eq!(
            ask(&mut sim, "getLaneIdList", json!({"edgeId": 2})),
            "[1, 2, 3]",
            "三车道路段"
        );
    }

    /// AC6：失败前缀是 `获取车道列表失败：`，**不是** `获取车道信息失败：`。
    ///
    /// 期望串逐字取自 golden `negatives.lane_id_list_edge99.raw`。
    #[test]
    fn lane_id_list_uses_its_own_prefix() {
        let mut sim = sim_highm();
        let resp = ask(&mut sim, "getLaneIdList", json!({"edgeId": 99}));
        assert_eq!(resp, "获取车道列表失败：路段99不存在");
        assert!(
            !resp.starts_with("获取车道信息失败："),
            "两条命令的前缀不同（golden 专门记了这点）：{resp:?}"
        );
    }

    /// AC6：空车道表 ⇒ `[]`；`edgeId` 接受 `1.0`（原版 `replaceAll("\\.0*$","")` 语义）。
    #[test]
    fn lane_id_list_handles_empty_table_and_float_edge_id() {
        let mut net = Network::default();
        net.roads.insert(
            7,
            Road {
                edge: 7,
                length: 10.0,
                lane_num: 0,
                width: 0.0,
                points: vec![(0.0, 0.0), (10.0, 0.0)],
                lane_widths: Vec::new(),
                lane_numbers: Vec::new(),
                lanes: Vec::new(),
                speed_limit: 30.0,
                name: String::new(),
            },
        );
        let mut sim = Simulator::new(net, 0.1);
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 7})), "[]");

        let mut sim2 = sim_highm();
        assert_eq!(
            ask(&mut sim2, "getLaneIdList", json!({"edgeId": 1.0})),
            "[1, 2]",
            "`1.0` 与原版 `replaceAll` 后等价于 1"
        );
    }

    /// AC6 + Falsify：`edgeId` 缺失 / 坏类型 / 非整数 / 越界 ⇒ **各自**一条错误串，
    /// 不 panic、不断连接（后续合法请求仍正常，末条断言证明「连接未坏」）。
    #[test]
    fn lane_id_list_rejects_bad_edge_ids_without_panicking() {
        let mut sim = sim_highm();
        for (params, why) in [
            (json!({}), "缺键"),
            (json!({"edgeId": "abc"}), "非数字串"),
            (json!({"edgeId": null}), "null"),
            (json!({"edgeId": 1.9}), "非整数（原版 `1.9` ⇒ parseInt 抛）"),
            (json!({"edgeId": 4294967296_i64}), "超 i32"),
            (json!({"edgeId": [1]}), "列表"),
        ] {
            let resp = ask(&mut sim, "getLaneIdList", params.clone());
            assert_eq!(
                resp, "获取车道列表失败：edgeId不是数字类型",
                "{why} ⇒ 应回类型错误串，params={params}"
            );
        }
        // 未 panic、未坏状态：同一 sim 上合法请求照常
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 3})), "[1, 2, 3]");
    }

    /// fixture 自检：车道数与本路网一致（5 路段 / 11 车道），否则后续逐条断言会假通过。
    #[test]
    fn fixture_matches_real_lane_counts() {
        let net = highm_lane_net();
        let total: usize = net.roads.values().map(|r| r.lane_num).sum();
        assert_eq!(total, 11, "本路网共 11 条车道（O6 的样本数）");
        assert_eq!(net.roads.len(), 5, "本路网共 5 个路段");
    }

    // ============ 舍入两套（spec §5.4）：各自一条锁死 ============

    /// `round4_f32` 的 **int 饱和**：`1e9 ⇒ 214748.359375`。
    ///
    /// 期望值来源是**独立复算**（不是拿实现反推）：`f32(1e9) * f32(1e4) = 9999999827968.0`
    /// → `Math.round` → 饱和 i32 `2147483647` → `/10000f` = `214748.359375`。
    /// golden O4 的回读 `214748.36` 就是这个 float 的 `Float.toString`。
    ///
    /// 判据可失败性：若换成 `vehicle_api::round4`（long 饱和）会得 `1000000000.0` ⇒ 红。
    #[test]
    fn round4_f32_saturates_at_java_int_max() {
        assert_eq!(round4_f32(1e9), 214_748.359_375, "int 饱和（O4 实测）");
        assert_eq!(round4_f32(-1.0), -1.0, "负值原样");
        assert_eq!(round4_f32(0.0), 0.0, "0 原样");
        assert_eq!(round4_f32(22.5), 22.5, "常规值原样");
        assert_eq!(round4_f32(30.0), 30.0, "XML 默认限速原样");
        // float 精度损失的必然结果：28.57 存不进 f32 ⇒ 28.56999969482422
        // （独立复算：Python `struct` 强制 f32 + `floor(x+0.5)` 复刻 Java `Math.round`）
        assert_eq!(round4_f32(28.57), 28.569_999_694_824_22, "f32 精度（对照 golden 28.57）");
        // 打印到文本时回到 "28.57"（与 golden 的 raw 逐字相同）
        assert_eq!(format!("{}", narrow_via_f32_text(round4_f32(28.57))), "28.57");
    }

    /// `round4_f64` 的 **long 饱和**：极大值不落到 `214748` 那一档。
    ///
    /// 与上一条对照：`1e9` 在这里是 `1000000000.0`（long 不饱和），证明两套舍入确实不同。
    #[test]
    fn round4_f64_saturates_at_java_long_max() {
        assert_eq!(round4_f64(1e9), 1_000_000_000.0, "long 不饱和（与 round4_f32 的分水岭）");
        assert_eq!(round4_f64(209.232535), 209.2325, "road 1 几何长");
        assert_eq!(round4_f64(150.003601), 150.0036, "road 5 几何长");
        assert_eq!(round4_f64(f64::NAN), 0.0, "NaN ⇒ 0（Math.round 规范）");
    }

    /// `getSingleLaneInfo` 的 `speedLimit` 走 **f32 文本**：`1e9` 回读逐字 `214748.36`。
    ///
    /// 这是 O4 的端到端锁死：写入走裸 `1e9`（覆盖层存 f64），读回必须还原成原版的输出文本。
    /// 期望串逐字取自 golden `open_items.O4.results[2].readback`。
    #[test]
    fn speed_limit_one_billion_reads_back_as_214748_36() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 1e9})),
            "设置车道限速成功"
        );
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 3, "laneId": 1, "attributes": ["speedLimit"]
            })),
            r#"{"speedLimit":214748.36}"#,
            "O4：f32 + int 饱和，逐字"
        );
    }

    // ============ AC1 / AC4：7 属性装配 + laneLength ============

    /// AC1：`attributes: []` ⇒ `{}`（空列表合法，不是「全量」语义）。
    #[test]
    fn empty_attributes_yield_empty_object() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({"edgeId": 1, "laneId": 1, "attributes": []})),
            "{}"
        );
    }

    /// AC4：**11 条车道**的 `laneLength` 逐条断言（容差 1e-4）。
    ///
    /// 期望值来源：`runs/highM_decoded.xml` 的 `<route geom>` **独立算折线长再 4 位舍入**
    /// （已用 PowerShell 独立重算：209.232535 / 112.540022 / 112.340007 / 300.0 / 150.003601），
    /// 与 golden `open_items.O6.lanes` 的 `orig_laneLength` 11/11 吻合。
    ///
    /// **判据可失败性**：若实现改成读 `Road.length` 属性，road 1（209.24）与 road 5（150.0）
    /// 立刻红 —— 见下一条对照测试。
    #[test]
    fn lane_length_is_geometry_for_all_eleven_lanes() {
        let mut sim = sim_highm();
        // (edge, lane, 期望 laneLength) —— 逐条来自 O6
        let expected: [(i32, i32, f64); 11] = [
            (1, 1, 209.2325),
            (1, 2, 209.2325),
            (2, 1, 112.54),
            (2, 2, 112.54),
            (2, 3, 112.54),
            (3, 1, 112.34),
            (3, 2, 112.34),
            (3, 3, 112.34),
            (4, 1, 300.0),
            (4, 2, 300.0),
            (5, 1, 150.0036),
        ];
        for (edge, lane, want) in expected {
            let resp = ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": edge, "laneId": lane, "attributes": ["laneLength"]
            }));
            let v: Value = serde_json::from_str(&resp)
                .unwrap_or_else(|e| panic!("edge{edge} lane{lane} 不是合法 JSON（{resp:?}）：{e}"));
            let got = v["laneLength"]
                .as_f64()
                .unwrap_or_else(|| panic!("edge{edge} lane{lane} 缺 laneLength：{resp:?}"));
            assert!(
                (got - want).abs() < 1e-4,
                "edge{edge} lane{lane}: 期望 {want}，实际 {got}（resp={resp:?}）"
            );
        }
    }

    /// AC4（关键判据）：`laneLength` **不是** `Road.length` 属性。
    ///
    /// road 1 属性 `209.24` vs 几何 `209.2325`；road 5 属性 `150.0` vs 几何 `150.0036`。
    /// 两条相差都 > 1e-2 ⇒ 任何「读 `road.length`」的实现必红。
    ///
    /// 期望值来自 XML 的 `length=` 与 `geom=` 两列（`runs/highM_decoded.xml`），
    /// 不是从本实现反推的。
    #[test]
    fn lane_length_differs_from_road_length_attribute() {
        let mut sim = sim_highm();
        for (edge, attr_len, geom_len) in [(1, 209.24_f64, 209.2325_f64), (5, 150.0, 150.0036)] {
            // 前置：fixture 里的属性值确实是 XML 那个数（否则本测试在比空气）
            assert_eq!(sim.net.roads[&edge].length, attr_len, "fixture 属性值");
            assert!(
                (attr_len - geom_len).abs() > 1e-3,
                "road {edge}: 属性与几何必须差得够远（> 1e-3，即大于断言容差 1e-4 一个数量级），\
                 判据才有意义：attr={attr_len} geom={geom_len}"
            );
            let resp = ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": edge, "laneId": 1, "attributes": ["laneLength"]
            }));
            let got: f64 = serde_json::from_str::<Value>(&resp).unwrap()["laneLength"]
                .as_f64()
                .unwrap();
            assert!(
                (got - geom_len).abs() < 1e-4,
                "road {edge}: 必须是几何长 {geom_len}，不是属性 {attr_len}，实际 {got}"
            );
            assert!(
                (got - attr_len).abs() > 1e-4,
                "road {edge}: 不得等于属性值 {attr_len}（那是 TD-38 的口径陷阱），实际 {got}"
            );
        }
    }

    /// AC1：7 属性一次全要 ⇒ 键集合恰好是那 7 个，且各自的形态正确。
    ///
    /// 这是「7 属性全部实现」的正面锁：少一条即缺键，多一条即多键。
    #[test]
    fn all_seven_lane_attributes_are_present() {
        let mut sim = sim_highm();
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 1, "laneId": 1,
            "attributes": [
                "haltingNumber", "vehicleNumber", "vehicleTypeRestriction", "isOpen",
                "vehicleAverageSpeed", "laneLength", "speedLimit"
            ]
        }));
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("是 JSON 对象（单层，不是嵌套）");
        let mut keys: Vec<&String> = obj.keys().collect();
        keys.sort();
        assert_eq!(
            keys,
            vec![
                "haltingNumber", "isOpen", "laneLength", "speedLimit", "vehicleAverageSpeed",
                "vehicleNumber", "vehicleTypeRestriction"
            ],
            "7 属性恰好齐全，resp={resp:?}"
        );
    }

    // ============ AC2：isOpen 是 Integer 1/0 ============

    /// AC2：`isOpen` 输出**恰好**是 `1` 或 `0`（Integer），**不是** `true`/`false`。
    ///
    /// 判据用 `assert_eq!(v, json!(1))` —— **不是** `v.as_bool() == Some(true)`：
    /// 后者对 `1` 会失败但对 `true` 会通过，判据不够强。
    /// 可失败性：把实现改成 `Value::Bool(..)`，本条必红。
    #[test]
    fn is_open_is_integer_not_bool() {
        let mut sim = sim_highm();
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 1, "laneId": 1, "attributes": ["isOpen"]
        }));
        let v: Value = serde_json::from_str(&resp).unwrap();
        assert_eq!(v["isOpen"], json!(1), "默认开启 ⇒ 整数 1，resp={resp:?}");
        assert!(v["isOpen"].is_number(), "必须是数字类型：{resp:?}");
        assert!(!v["isOpen"].is_boolean(), "不得是 bool：{resp:?}");

        // 关闭后必须恰好是 0
        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 1, "laneId": 1, "isOpen": 0})),
            "设置车道开闭状态成功"
        );
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 1, "laneId": 1, "attributes": ["isOpen"]
        }));
        let v: Value = serde_json::from_str(&resp).unwrap();
        assert_eq!(v["isOpen"], json!(0), "关闭 ⇒ 整数 0，resp={resp:?}");
        assert!(!v["isOpen"].is_boolean(), "不得是 bool：{resp:?}");
    }

    // ============ AC3：vehicleTypeRestriction 形态（O1）============

    /// AC3 / O1：`vehicleTypeRestriction` 是**真 JSON 数组且元素提升为 Double**。
    ///
    /// 三种取值逐字断言（golden 的实测串）：
    /// - 默认（XML 无 `disallow`）⇒ `[]`；
    /// - 写 `[1,2]` 后 ⇒ `[1.0, 2.0]`（**不是** `[1,2]`、**不是** Java List 文本、**不是**字符串）；
    /// - 写 `[]` 后（显式清空）⇒ `[]`。
    ///
    /// 判据可失败性：输出 `[1,2]`（整数）会因 `1 != 1.0` 在 serde_json 的 `Value` 比较上红
    /// （`json!(1)` 与 `json!(1.0)` 在 `Value::eq` 上不等）；输出 `"[1.0, 2.0]"` 字符串也会红。
    #[test]
    fn vehicle_type_restriction_is_double_array() {
        let mut sim = sim_highm();
        let read = |sim: &mut Simulator| -> Value {
            let resp = ask(sim, "getSingleLaneInfo", json!({
                "edgeId": 3, "laneId": 1, "attributes": ["vehicleTypeRestriction"]
            }));
            serde_json::from_str(&resp).expect("合法 JSON")
        };

        // ① 默认：XML 无 disallow ⇒ []
        let v = read(&mut sim);
        assert_eq!(v["vehicleTypeRestriction"], json!([]), "默认空数组");

        // ② 写 [1,2] ⇒ [1.0, 2.0]（元素提升为 Double，O1 逐字）
        assert_eq!(
            ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [1, 2]
            })),
            "设置车道限行类型成功"
        );
        let v = read(&mut sim);
        assert_eq!(
            v["vehicleTypeRestriction"],
            json!([1.0, 2.0]),
            "O1：真 JSON 数组 + 元素 Double，resp={v}"
        );
        assert!(
            v["vehicleTypeRestriction"].as_array().unwrap()[0].is_f64(),
            "元素必须是 Double 形态（不是整数）：{v}"
        );

        // ③ 写 []（显式清空）⇒ []
        assert_eq!(
            ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": []
            })),
            "设置车道限行类型成功"
        );
        assert_eq!(read(&mut sim)["vehicleTypeRestriction"], json!([]), "显式清空 ⇒ []");
    }

    // ============ AC1：车辆统计三项 ============

    /// AC1：`vehicleNumber` / `haltingNumber` / `vehicleAverageSpeed` 的**非 transfer 口径**。
    ///
    /// 布置（期望值手算，不从实现反推）：
    /// - `a` 在 (1,1) `pos=10, speed=20.0` → 计入、不停车
    /// - `b` 在 (1,1) `pos=50, speed=0.05` → 计入、停车（`0.05 < 0.1` 严格小于）
    /// - `c` 在 (1,1) **连接器相位**（`pos<0`）→ **不计入**
    /// - `d` 在 (1,2) `pos=10` → 另一车道，不影响 (1,1)
    ///
    /// ⇒ `vehicleNumber=2`、`haltingNumber=1`、均值 `(20.0+0.05)/2 = 10.025`。
    ///
    /// 阈值边界另测：`speed = 0.1` **不算**停车（严格小于），`0.0999` 算。
    #[test]
    fn vehicle_stats_exclude_transfer_and_use_strict_threshold() {
        let mut sim = sim_highm();
        put_vehicle(&mut sim, "a", 1, 1, 10.0, 20.0);
        put_vehicle(&mut sim, "b", 1, 1, 50.0, 0.05);
        put_vehicle(&mut sim, "c_conn", 1, 1, -5.0, 30.0); // 连接器相位
        put_vehicle(&mut sim, "d", 1, 2, 10.0, 10.0); // 另一车道
        put_vehicle(&mut sim, "edge01", 1, 1, 60.0, 0.1); // 边界：恰好 0.1 不算
        put_vehicle(&mut sim, "edge00999", 1, 1, 70.0, 0.0999); // 边界：算

        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 1, "laneId": 1,
            "attributes": ["vehicleNumber", "haltingNumber", "vehicleAverageSpeed"]
        }));
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");

        // 计入的是 a / b / edge01 / edge00999 共 4 辆（c_conn 是连接器相位被排除）
        assert_eq!(v["vehicleNumber"], json!(4), "非 transfer 车数，resp={resp:?}");
        // 停车的只有 b(0.05) 与 edge00999(0.0999)；edge01 恰好 0.1 不算
        assert_eq!(v["haltingNumber"], json!(2), "严格小于 0.1，resp={resp:?}");
        // 均值 = (20.0 + 0.05 + 0.1 + 0.0999)/4 = 5.062475 ⇒ 4 位 = 5.0625
        let mean = v["vehicleAverageSpeed"].as_f64().unwrap();
        assert!(
            (mean - 5.0625).abs() < 1e-4,
            "手算 (20+0.05+0.1+0.0999)/4=5.062475 → 4 位 5.0625，实际 {mean}（resp={resp:?}）"
        );
    }

    /// AC1：无车 ⇒ `vehicleAverageSpeed` 是 **`-1`**（不是 0），`vehicleNumber=0`、`haltingNumber=0`。
    ///
    /// 期望值来源：`EdgeValueRetrieval.getLaneVehicleAverageSpeed:128-132`
    /// （`num == 0 → roundFloat(-1.0f, 4)`）+ golden 的 11 条空车道全是 `-1.0`。
    #[test]
    fn empty_lane_reports_minus_one_average_speed() {
        let mut sim = sim_highm();
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 5, "laneId": 1,
            "attributes": ["vehicleNumber", "haltingNumber", "vehicleAverageSpeed"]
        }));
        let v: Value = serde_json::from_str(&resp).unwrap();
        assert_eq!(v["vehicleNumber"], json!(0));
        assert_eq!(v["haltingNumber"], json!(0));
        assert_eq!(v["vehicleAverageSpeed"], json!(-1.0), "无车 ⇒ -1.0，不是 0，resp={resp:?}");
    }

    // ============ AC5：错误串逐字 ============

    /// AC5：三条 `attributes` 错误串 + 未知属性串**逐字**相等（`获取车道信息失败：` 前缀）。
    ///
    /// 期望串逐字取自 golden：`extra_probes.single_lane_attr_non_string_full.raw`、
    /// `extra_probes.single_lane_missing_attributes.raw`、`negatives.single_lane_lane99.raw`。
    #[test]
    fn error_strings_match_golden_verbatim() {
        let mut sim = sim_highm();
        // ① 缺 attributes
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({"edgeId": 1, "laneId": 1})),
            "获取车道信息失败：attributes不是列表类型"
        );
        // ② attributes 非列表（字符串）
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 1, "laneId": 1, "attributes": "haltingNumber"
            })),
            "获取车道信息失败：attributes不是列表类型"
        );
        // ③ attributes 含非字符串（123）
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 1, "laneId": 1, "attributes": [123]
            })),
            "获取车道信息失败：attributes中包含非字符串类型"
        );
        // ④ 未知属性（冒号 + 空格）
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 1, "laneId": 1, "attributes": ["bogus"]
            })),
            "获取车道信息失败：未知车道参数请求: bogus"
        );
        // ⑤ 车道不存在
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 1, "laneId": 99, "attributes": []
            })),
            "获取车道信息失败：车道99不存在"
        );
        // ⑥ 路段不存在（先于车道校验）
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 99, "laneId": 1, "attributes": []
            })),
            "获取车道信息失败：路段99不存在"
        );
    }

    /// AC5 补：**校验顺序**是「路段 → 车道 → attributes」（golden 负例 note 明示）。
    ///
    /// 用「车道 99 + 缺 attributes」区分：必须先报车道不存在，而不是 attributes 类型错。
    /// 判据可失败性：把 attributes 校验提前一行，本条立刻红。
    #[test]
    fn validation_order_is_edge_then_lane_then_attributes() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({"edgeId": 1, "laneId": 99})),
            "获取车道信息失败：车道99不存在",
            "车道校验先于 attributes"
        );
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({"edgeId": 99, "laneId": 99})),
            "获取车道信息失败：路段99不存在",
            "路段校验先于车道"
        );
    }

    // ============ getAllLanesInfo ============

    /// `getAllLanesInfo` 是**两层嵌套** `{edge: {lane: {attrs}}}`，且覆盖全部 5 路段 11 车道。
    ///
    /// 期望形态来自 golden `getAllLanesInfo.raw`（`{"1": {"1": {...}, "2": {...}}, …}`）。
    /// 判据可失败性：返回单层 `{lane: attrs}` 或漏掉某路段，本条立刻红。
    #[test]
    fn all_lanes_info_is_two_level_nested() {
        let mut sim = sim_highm();
        let resp = ask(&mut sim, "getAllLanesInfo", json!({"attributes": ["laneLength"]}));
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层是对象");

        let mut edge_keys: Vec<&String> = obj.keys().collect();
        edge_keys.sort();
        assert_eq!(edge_keys, vec!["1", "2", "3", "4", "5"], "5 个路段全在，resp={resp:?}");

        // 逐路段的车道数与 laneLength（与 AC4 的 11 条同一份期望值）
        let expected: [(i32, Vec<i32>, f64); 5] = [
            (1, vec![1, 2], 209.2325),
            (2, vec![1, 2, 3], 112.54),
            (3, vec![1, 2, 3], 112.34),
            (4, vec![1, 2], 300.0),
            (5, vec![1], 150.0036),
        ];
        let mut total_lanes = 0;
        for (edge, lanes, want_len) in expected {
            let lane_obj = obj[&edge.to_string()]
                .as_object()
                .unwrap_or_else(|| panic!("路段 {edge} 的内层必须是对象：{resp:?}"));
            let mut got: Vec<i32> = lane_obj.keys().map(|k| k.parse().unwrap()).collect();
            got.sort_unstable();
            assert_eq!(got, lanes, "路段 {edge} 的车道集合");
            total_lanes += lanes.len();
            for lane in lanes {
                let cell = &lane_obj[&lane.to_string()];
                let got_len = cell["laneLength"]
                    .as_f64()
                    .unwrap_or_else(|| panic!("edge{edge} lane{lane} 缺 laneLength：{cell}"));
                assert!(
                    (got_len - want_len).abs() < 1e-4,
                    "edge{edge} lane{lane} laneLength 期望 {want_len} 实际 {got_len}"
                );
            }
        }
        assert_eq!(total_lanes, 11, "本路网共 11 条车道");
    }

    /// `getAllLanesInfo`：`attributes` 缺失 / 非列表 / 含非字符串 ⇒ 三条错误串逐字
    /// （与单条读**同一前缀同一内层串**，golden `extra_probes.all_lanes_missing_attributes`）。
    #[test]
    fn all_lanes_info_error_strings() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({})),
            "获取车道信息失败：attributes不是列表类型",
            "缺 attributes（golden 实测串）"
        );
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({"attributes": "laneLength"})),
            "获取车道信息失败：attributes不是列表类型"
        );
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({"attributes": [1]})),
            "获取车道信息失败：attributes中包含非字符串类型"
        );
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({"attributes": ["nope"]})),
            "获取车道信息失败：未知车道参数请求: nope"
        );
    }

    /// `getAllLanesInfo` 的 `attributes` 校验是**惰性**的（原版写在 `getSingleLaneInfo` 内部）。
    ///
    /// 空路网 ⇒ 一条车道都不存在 ⇒ 校验从未发生 ⇒ 返回 `{}`，**不报错**。
    /// 这是原版行为（`getAllLanesInfo` 的双层 for 循环体为空），提前校验会让此输入出现
    /// 原版没有的错误串。
    ///
    /// 判据可失败性：把 `string_list` 提到遍历之前，本条立刻红。
    #[test]
    fn all_lanes_info_attributes_error_is_lazy() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({})),
            "{}",
            "空路网 ⇒ 无车道 ⇒ attributes 校验不触发（原版惰性校验）"
        );

        // 反证：一旦有车道，同样的坏输入立刻报错
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "getAllLanesInfo", json!({})),
            "获取车道信息失败：attributes不是列表类型"
        );
    }

    // ============ AC7：三条写入 ============

    /// AC7：三条写入的成功串逐字（golden 的 `raw` 三行）。
    #[test]
    fn write_success_strings_match_golden() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 22.5})),
            "设置车道限速成功"
        );
        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 0})),
            "设置车道开闭状态成功"
        );
        assert_eq!(
            ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [1, 2]
            })),
            "设置车道限行类型成功"
        );
    }

    /// AC7：三条写入的失败前缀逐字（golden `extra_probes` 的实测串）。
    ///
    /// `set_speed_edge99` / `set_open_lane99` / `set_restriction_string_full` 三条。
    #[test]
    fn write_failure_prefixes_match_golden() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 99, "laneId": 1, "speedLimit": 22.5})),
            "设置车道限速失败：路段99不存在"
        );
        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 99, "isOpen": 0})),
            "设置车道开闭状态失败：车道99不存在"
        );
        assert_eq!(
            ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": "1,2"
            })),
            "设置车道限行类型失败：vehicleTypeRestriction不是列表类型",
            "golden extra_probes.set_restriction_string_full.raw"
        );
    }

    /// AC7：三条写入的**校验顺序都是「路段 → 车道」**（`ChangeEdgeState` 三个方法逐字相同）。
    ///
    /// 判据可失败性：把车道校验放到路段校验之前，路段 99 那条会报 `车道1不存在` ⇒ 红。
    #[test]
    fn writes_validate_edge_before_lane() {
        let mut sim = sim_highm();
        for (func, params) in [
            ("setLaneSpeedLimit", json!({"edgeId": 99, "laneId": 99, "speedLimit": 1.0})),
            ("setLaneOpen", json!({"edgeId": 99, "laneId": 99, "isOpen": 1})),
            ("setLaneVehicleTypeRestriction", json!({
                "edgeId": 99, "laneId": 99, "vehicleTypeRestriction": []
            })),
        ] {
            let resp = ask(&mut sim, func, params);
            assert!(
                resp.ends_with("路段99不存在"),
                "{func}: 路段校验必须在车道之前，实际 {resp:?}"
            );
        }
    }

    /// AC7：`isOpen` 接受 `1` / `1.0` / `0`（原版 `replaceAll("\\.0*$","")` 语义）。
    #[test]
    fn set_lane_open_accepts_int_and_float_forms() {
        let mut sim = sim_highm();
        for (value, want) in [(json!(0), 0), (json!(1), 1), (json!(1.0), 1), (json!(0.0), 0)] {
            assert_eq!(
                ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": value})),
                "设置车道开闭状态成功",
                "isOpen={value}"
            );
            let resp = ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 3, "laneId": 1, "attributes": ["isOpen"]
            }));
            let v: Value = serde_json::from_str(&resp).unwrap();
            assert_eq!(v["isOpen"], json!(want), "isOpen={value} 回读应为 {want}");
        }
    }

    /// AC7：`vehicleTypeRestriction` 拒绝**含非数字**（第二段校验）。
    ///
    /// 期望串按 spec §6 全表：`vehicleTypeRestriction中包含非数字类型`。
    #[test]
    fn restriction_rejects_non_numeric_elements() {
        let mut sim = sim_highm();
        for bad in [json!(["1"]), json!([1, "2"]), json!([null]), json!([{}]), json!([true])] {
            let resp = ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": bad
            }));
            assert_eq!(
                resp, "设置车道限行类型失败：vehicleTypeRestriction中包含非数字类型",
                "bad={bad}"
            );
        }
        // 校验顺序：非列表先于含非数字
        assert_eq!(
            ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
                "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": 123
            })),
            "设置车道限行类型失败：vehicleTypeRestriction不是列表类型"
        );
    }

    /// AC7：写入的**效果可回读**（覆盖层真的被写了，不是空实现）。
    ///
    /// 三条写入各读回一次：限速 22.5、关闭 ⇒ 0、限行 `[1.0, 2.0]`。
    #[test]
    fn writes_round_trip_through_the_overlay() {
        let mut sim = sim_highm();
        let read = |sim: &mut Simulator, attr: &str| -> Value {
            let resp = ask(sim, "getSingleLaneInfo", json!({
                "edgeId": 3, "laneId": 1, "attributes": [attr]
            }));
            serde_json::from_str(&resp).expect("合法 JSON")
        };

        ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 22.5}));
        assert_eq!(read(&mut sim, "speedLimit")["speedLimit"], json!(22.5));

        ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 0}));
        assert_eq!(read(&mut sim, "isOpen")["isOpen"], json!(0));

        ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
            "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": [1, 2]
        }));
        assert_eq!(read(&mut sim, "vehicleTypeRestriction")["vehicleTypeRestriction"], json!([1.0, 2.0]));

        // 复原（golden 的 notes 要求写完能复原）
        ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 30.0}));
        ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 1}));
        ask(&mut sim, "setLaneVehicleTypeRestriction", json!({
            "edgeId": 3, "laneId": 1, "vehicleTypeRestriction": []
        }));
        assert_eq!(read(&mut sim, "speedLimit")["speedLimit"], json!(30.0), "复原限速");
        assert_eq!(read(&mut sim, "isOpen")["isOpen"], json!(1), "复原开闭");
        assert_eq!(
            read(&mut sim, "vehicleTypeRestriction")["vehicleTypeRestriction"],
            json!([]),
            "复原限行"
        );
    }

    // ============ AC8：Falsify（≥ 4 条，全部不 panic、不断连接）============

    /// AC8-①：`setLaneSpeedLimit` 传 `-1` / `0` / `1e9` / `NaN`，各给结论，对照 O4。
    ///
    /// O4 实测：`-1` / `0` 成功且**原值回读**；`1e9` 成功但回读 `214748.36`（f32 + int 饱和）。
    /// `NaN` 无法用 JSON 数字表达（`serde_json` 落 `null`）⇒ 回错误串（原版的
    /// `Float.parseFloat("NaN")` 其实会成功并写入 NaN，差异见证据 §Falsify；本实现不让
    /// `NaN` 进覆盖层，因为那会让后续所有浮点比较恒假）。
    #[test]
    fn falsify_speed_limit_hostile_values() {
        let mut sim = sim_highm();
        let read = |sim: &mut Simulator| -> f64 {
            let resp = ask(sim, "getSingleLaneInfo", json!({
                "edgeId": 3, "laneId": 1, "attributes": ["speedLimit"]
            }));
            serde_json::from_str::<Value>(&resp).unwrap()["speedLimit"]
                .as_f64()
                .unwrap()
        };

        // -1：成功、原值回读（O4 第 1 行）
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": -1})),
            "设置车道限速成功"
        );
        assert_eq!(read(&mut sim), -1.0, "O4：负值原样回读");

        // 0：成功、原值回读（O4 第 2 行）
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 0})),
            "设置车道限速成功"
        );
        assert_eq!(read(&mut sim), 0.0, "O4：0 原样回读");

        // 1e9：成功，回读被 f32+int 饱和成 214748.359375 的 float 文本 214748.36（O4 第 3 行）
        assert_eq!(
            ask(&mut sim, "setLaneSpeedLimit", json!({"edgeId": 3, "laneId": 1, "speedLimit": 1e9})),
            "设置车道限速成功"
        );
        assert_eq!(read(&mut sim), 214_748.36, "O4：214748.36（f32 + int 饱和）");

        // NaN：JSON 里只能写 null 或不传 ⇒ 两侧都回错误串，不 panic、不写覆盖层
        for params in [
            json!({"edgeId": 3, "laneId": 1, "speedLimit": null}),
            json!({"edgeId": 3, "laneId": 1}),
            json!({"edgeId": 3, "laneId": 1, "speedLimit": "NaN"}),
        ] {
            assert_eq!(
                ask(&mut sim, "setLaneSpeedLimit", params.clone()),
                "设置车道限速失败：speedLimit不是数字类型",
                "params={params}"
            );
        }
        // 前一次成功写入仍在（失败的请求不得改动状态）
        assert_eq!(read(&mut sim), 214_748.36, "失败的写入不得动状态");
    }

    /// AC8-②：`setLaneOpen` 传 `isOpen: 2` ⇒ 语义 `2 != 0` ⇒ **开**（票面明确要求有测试）。
    ///
    /// 判据可失败性：把实现写成 `is_open == 1`，本条必红。
    #[test]
    fn falsify_is_open_two_means_open() {
        let mut sim = sim_highm();
        // 先关，再传 2 ⇒ 必须回到「开」
        ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 0}));
        let closed = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 3, "laneId": 1, "attributes": ["isOpen"]
        }));
        assert_eq!(serde_json::from_str::<Value>(&closed).unwrap()["isOpen"], json!(0));

        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 2})),
            "设置车道开闭状态成功",
            "任何非零值都是合法输入（原版 `isOpen != 0`）"
        );
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 3, "laneId": 1, "attributes": ["isOpen"]
        }));
        assert_eq!(
            serde_json::from_str::<Value>(&resp).unwrap()["isOpen"],
            json!(1),
            "isOpen=2 ⇒ 2 != 0 ⇒ 开"
        );

        // 负数同样非零 ⇒ 开
        ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": -7}));
        let resp = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 3, "laneId": 1, "attributes": ["isOpen"]
        }));
        assert_eq!(serde_json::from_str::<Value>(&resp).unwrap()["isOpen"], json!(1), "-7 也是开");
    }

    /// AC8-③：`isOpen: 1.9` ⇒ 原版 `replaceAll("\\.0*$","")` 只去 `.0*` 结尾 ⇒ `"1.9"`
    /// ⇒ `parseInt` 抛 ⇒ 本实现回错误串（不 panic、不断连接）。
    ///
    /// 边界对照：`2.0` 接受（去 `.0` 后是 `"2"`）、`1.90` 也接受（去 `.0*$` 后是 `"1.9"`？——
    /// 不，`"1.90".replaceAll("\\.0*$","")` = `"1.9"` ⇒ 仍抛），故 `1.90` 同样拒绝。
    #[test]
    fn falsify_is_open_fractional_is_rejected() {
        let mut sim = sim_highm();
        for (value, note) in [
            (json!(1.9), "1.9 ⇒ \"1.9\" ⇒ parseInt 抛"),
            (json!(1.90), "1.90 ⇒ \"1.9\" ⇒ 仍抛"),
            (json!(0.5), "0.5 ⇒ \"0.5\" ⇒ 抛"),
        ] {
            assert_eq!(
                ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": value})),
                "设置车道开闭状态失败：isOpen不是数字类型",
                "{note}"
            );
        }
        // 对照：整数形式照常
        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 2.0})),
            "设置车道开闭状态成功",
            "`2.0` ⇒ \"2\" ⇒ 接受"
        );
        // 未 panic / 未坏状态
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 3})), "[1, 2, 3]");
    }

    /// AC8-④：`attributes: [123]` ⇒ `获取车道信息失败：attributes中包含非字符串类型`
    /// （golden `extra_probes.single_lane_attr_non_string_full.raw` 逐字）。
    #[test]
    fn falsify_non_string_attribute_element() {
        let mut sim = sim_highm();
        assert_eq!(
            ask(&mut sim, "getSingleLaneInfo", json!({
                "edgeId": 1, "laneId": 1, "attributes": [123]
            })),
            "获取车道信息失败：attributes中包含非字符串类型"
        );
    }

    /// AC8-⑤（补充）：**关闭车道不驱逐已有车**（O5 实测）——`setLaneOpen(.., 0)` 后
    /// 该车道的车仍在网、`vehicleNumber` 不变。
    ///
    /// 这是「本票只做协议层」的可失败判据：若有人在 `setLaneOpen` 里顺手清车，本条必红。
    #[test]
    fn falsify_closing_lane_does_not_evict_vehicles() {
        let mut sim = sim_highm();
        put_vehicle(&mut sim, "stay", 3, 1, 50.0, 20.0);
        let before = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 3, "laneId": 1, "attributes": ["vehicleNumber"]
        }));
        assert_eq!(serde_json::from_str::<Value>(&before).unwrap()["vehicleNumber"], json!(1));

        assert_eq!(
            ask(&mut sim, "setLaneOpen", json!({"edgeId": 3, "laneId": 1, "isOpen": 0})),
            "设置车道开闭状态成功"
        );
        let after = ask(&mut sim, "getSingleLaneInfo", json!({
            "edgeId": 3, "laneId": 1, "attributes": ["vehicleNumber", "isOpen"]
        }));
        let after: Value = serde_json::from_str(&after).unwrap();
        assert_eq!(after["vehicleNumber"], json!(1), "O5：关闭车道不驱逐已有车");
        assert_eq!(after["isOpen"], json!(0), "但标志位确实变了");
        assert!(sim.vehicles.contains_key("stay"), "车必须在网");
    }

    /// AC8-⑥（补充）：**写入与路网无关的车道号必须先被拒**，且三类坏参数（缺键 / 坏类型 /
    /// 越界）在各命令上都不 panic。
    ///
    /// 收尾用一次合法请求证明「连接与状态都没坏」。
    #[test]
    fn falsify_hostile_params_never_panic() {
        let mut sim = sim_highm();
        let cases: [(&str, Value); 8] = [
            ("setLaneSpeedLimit", json!({})),
            ("setLaneSpeedLimit", json!({"edgeId": "x", "laneId": 1, "speedLimit": 1})),
            ("setLaneOpen", json!({"edgeId": 1, "laneId": 1})),
            ("setLaneOpen", json!({"edgeId": 1, "laneId": "1", "isOpen": 1})),
            ("setLaneVehicleTypeRestriction", json!({"edgeId": 1, "laneId": 1})),
            ("setLaneVehicleTypeRestriction", json!({"edgeId": 1, "laneId": 1, "vehicleTypeRestriction": {}})),
            ("getSingleLaneInfo", json!({"edgeId": null, "laneId": 1, "attributes": []})),
            ("getAllLanesInfo", json!({"attributes": [null]})),
        ];
        for (func, params) in cases {
            let resp = ask(&mut sim, func, params.clone());
            assert!(
                resp.starts_with("设置车道") || resp.starts_with("获取车道"),
                "{func} 应回车道族错误串，实际 {resp:?}（params={params}）"
            );
        }
        // 未 panic、未坏状态
        assert_eq!(ask(&mut sim, "getLaneIdList", json!({"edgeId": 1})), "[1, 2]");
    }
}
