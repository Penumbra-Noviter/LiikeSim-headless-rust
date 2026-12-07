//! 车辆实体族的协议层：22 属性**单一装配** + 23 条命令的**唯一入口**（M1 平价）。
//!
//! 两条职责，都是「协议面」而不是「仿真面」：
//!
//! 1. [`vehicle_attrs`]：22 个车辆属性的唯一实现。`getSingleVehicleInfo` /
//!    `getMultipleVehiclesInfo` / `getAllVehiclesInfo` 共用它（收敛既有两处复制粘贴），
//!    于是「同一属性在所有命令里同义」由结构保证，不靠人工同步。
//! 2. [`dispatch`]：23 条车辆命令的唯一入口。`None` = 这条命令不归本模块（交回
//!    `server::dispatch` 的 `请求失败：未实现 <func>`），后续票（写入/读取/增删摆位）
//!    的增量全部落在本文件内部，`src/server.rs` 不再被逐条命令触碰（spec「协议口只开一个钩子」）。
//!
//! **两条不变量**：
//! 1. **只读命令不写状态**：`vehicle_attrs` 只在**序列化时**做 4 位四舍五入（原版
//!    `Utils.roundFloat`），绝不回写 `Simulator`/`Vehicle` 字段；写入只发生在 `set*` 命令
//!    （T-104 起）且只写 `Vehicle`/`Simulator` 上已声明的字段。
//! 2. **默认路径零影响**：所有写入/重算都由协议命令触发，不调用即无行为 ⇒ `traj_diag` 的 CSV
//!    逐字节不变（该 CSV 也不经过本模块）。

use std::collections::BTreeMap;

use serde_json::{Map, Value};

use crate::geom::{
    forward_path_points, java_float, lane_boundary_distance, lane_exists, project_to_connector,
    project_to_lane, LaneBoundary,
};
use crate::network::Network;
use crate::proto_util::java_double_text;
use crate::proto_util::{fail_with, int_param, string_list};
use crate::proto_util::java_string_list as java_list;
use crate::sim::{Landing, RouteEdge, Simulator, Vehicle, VehicleParams};

/// 22 个车辆属性的键名，**名称照抄**原版（共识 §1.4 / research §2.11 的 switch case 全集）。
///
/// 顺序即装配时逐键判定的顺序；输出 map 用 `BTreeMap`（serde_json 默认）⇒ 键序字母序，
/// 与收敛前 `getAllVehiclesInfo` 的键序一致。
const VEHICLE_ATTRS: [&str; 22] = [
    "speed",
    "lastSpeed",
    "acceleration",
    "isTransfer",
    "edgeId",
    "laneId",
    "position",
    "lateralOffset",
    "xCoordinate",
    "yCoordinate",
    "zCoordinate",
    "angle",
    "routeEdgeId",
    "nextEdgeId",
    "targetLaneIdList",
    "distance",
    "length",
    "width",
    "maxSpeed",
    "maxAccel",
    "maxDecel",
    "vehicleType",
];

/// 属性请求的两种调用口径——**同一份装配、不同的「空列表 / 未知键」语义**。
///
/// 源码依据：原版 `VehicleValueRetrieval` 的 switch 对未知键 `throw
/// new IllegalArgumentException("未知车辆参数请求: " + attr)`；而**既有**命令
/// （`getAllVehiclesInfo` / `getSingleVehicleInfo`）在 `attributes` 为空时发全量、未知键被
/// 静默跳过。后者属 Q-A 的 **B 半**（spec Out of Scope），本批不改，故用两个显式口径区分，
/// 不把两种语义混进条件表达式里。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttrMode {
    /// 既有命令：`names` 为空 ⇒ 全量 22 项；未知键**静默忽略**（B 半现状）。
    Legacy,
    /// 新命令（`getMultipleVehiclesInfo`）：只输出显式请求的键（空 ⇒ 空 map）；
    /// 未知键 `Err("未知车辆参数请求: {a}")`。
    Strict,
}

/// 车辆在**协议口径**下的落位四元组（共识 §4.7 的伪码）。
///
/// 源码依据 `VehicleValueRetrieval.getSingleVehicleInfo`：连接器相位（原版 `isTransfer`）
/// 保留**上游** `edgeId`/`laneId`、`position` 取连接器进度；路段相位反之取自身。
struct Placement {
    edge: i32,
    lane: i32,
    pos: f64,
    is_transfer: bool,
}

/// 由车辆状态求协议口径落位（唯一实现点）。
fn placement(v: &Vehicle) -> Placement {
    match v.conn {
        Some(c) => Placement {
            edge: c.from_edge,
            lane: c.from_lane,
            pos: v.pos + c.len,
            is_transfer: true,
        },
        None => Placement {
            edge: v.edge,
            lane: v.lane,
            pos: v.pos,
            is_transfer: false,
        },
    }
}

/// Java `Long.MAX_VALUE` 的 `double` 值（`2^63`；`Long.MAX_VALUE` 本身不能精确表示）。
///
/// 用于复刻 `Math.round(double)` 的饱和边界：`(double)Math.round(x) / 1e4` 里那个 long
/// 一旦饱和成 `Long.MAX_VALUE`，转回 `double` 就是 `2^63`。
const JAVA_LONG_MAX_AS_F64: f64 = 9_223_372_036_854_775_808.0;

/// 4 位四舍五入（复刻原版 `Utils.roundDouble(x, 4)`：`(double)Math.round(x*1e4)/1e4`）。
///
/// **只用于序列化**：不回写 `Vehicle`/`Simulator` 的任何字段，也不进 `traj_diag` 的 CSV。
///
/// 语义按 Java `Math.round(double)` 的规范逐条对齐（反编译依据 `Interface/Utils.java:15-19`
/// 的 `roundDouble`）：
/// - 有限值 ⇒ 四舍五入到最近 long，即 `floor(x*1e4 + 0.5)`（**半值向 +∞**，不是 Rust
///   `f64::round` 的「远离零」）；
/// - `NaN` ⇒ `0`；
/// - `+∞` 或 `x*1e4 ≥ Long.MAX_VALUE` ⇒ `Long.MAX_VALUE` ⇒ 输出 **`9.223372036854776E14`**；
/// - `-∞` 或 `x*1e4 ≤ Long.MIN_VALUE` ⇒ `Long.MIN_VALUE` ⇒ 输出 **`-9.223372036854776E14`**。
///
/// **这是原版的真实行为，不是本实现的权宜之计**：原版在线探针实测 `speed:1e308` 一步后
/// `{"acceleration":9.223372036854776E14,...,"speed":9.223372036854776E14}`——有限大数
/// （`.scratch/td-burndown/evidence/probe-orig.md` §TD-30；钳制阈值落在 `9e14` 不钳 /
/// `9.3e14` 钳之间，与 `Long.MAX_VALUE/1e4` 的预测一致）。
/// 旧注释称「原版 Gson 输出 `Infinity` 字面量、与本实现 `null` 同属不可用态」——**该记载已被
/// 实测推翻（两半都错）**，不要再据此把溢出值放回 `null`。
fn round4(x: f64) -> f64 {
    let scaled = x * 1e4;
    // `Math.round(NaN)` 的 Java 规范值是 0（`(long) NaN` ⇒ 0）
    if scaled.is_nan() {
        return 0.0;
    }
    // 饱和：`(long)` 强转对「≥ Long.MAX_VALUE」与「±∞」都给 Long.MAX_VALUE
    if scaled >= JAVA_LONG_MAX_AS_F64 {
        return JAVA_LONG_MAX_AS_F64 / 1e4;
    }
    if scaled <= -JAVA_LONG_MAX_AS_F64 {
        return -JAVA_LONG_MAX_AS_F64 / 1e4;
    }
    // `floor(x + 0.5)` 与 `Math.round` 等价（含半值向 +∞；也顺带把 `-0.0` 归一成 `0.0`，
    // 与 Java 的 `0L / 1e4` 一致）
    (scaled + 0.5).floor() / 1e4
}

/// 数值属性的 JSON 值（统一走 [`round4`]）。
///
/// 有限性与饱和都由 [`round4`] 兜住：本函数**永远不会**产出 `null`，因此「值本身无法用
/// JSON 表达」不再是任何属性的终态（原版 `Math.round` 钳制已在此复刻）。
fn num(x: f64) -> Value {
    Value::from(round4(x))
}

/// `routeEdgeId` 属性（原版 `getRouteEdgeId`）——**字段 + 双口径**，见 `spike-orig-online.md` §Q7。
///
/// 三级取值，依次是「字段 → 计划命中当前边 → 自然路径」：
/// 1. `route_edge`：跨边处被 `sim::Simulator::refresh_route` / `plan_route` 改写过的**字段值**
///    （原版 `VehicleDto.routeEdgeId` 就是可变字段）——命中计划为 `routeMap[边]`，未命中为 `-1`；
/// 2. `route_map[当前边]`：计划命中但尚未经过跨边的读法（例如手工构造的状态）；
/// 3. 未命中 → 当前路径的终点边（自然车 = 行程终点边；路径走完 ⇒ `-1`）。
///
/// 第 1 级不能省：跨到「计划里没有 key 的边」时 `route` 仍带着自然续行（车辆照常继续行驶），
/// 此时只有字段能表达实测的 `-1`。
///
/// 三态映射（`RouteEdge`，TD-27）：`Planned(e)` ⇒ `e`；`Exhausted` ⇒ `-1`（协议出口，与旧口径
/// `Some(-1)` 逐值相同）；`Unset` ⇒ 继续第 2/3 级。注意 `Planned(-1)` 与 `Exhausted` 在这里
/// **都输出 `-1`**——枚举的区分只服务状态层可读性，不改协议数值。
fn route_edge_id(v: &Vehicle) -> i32 {
    match v.route_edge {
        RouteEdge::Planned(e) => e,
        RouteEdge::Exhausted => -1,
        RouteEdge::Unset => v
            .route_map
            .get(&v.edge)
            .copied()
            .or_else(|| v.route.last().copied())
            .unwrap_or(-1),
    }
}

/// `nextEdgeId` 属性（原版 `getNextEdgeId`）：下一跳，无则 `-1`。
fn next_edge_id(v: &Vehicle) -> i32 {
    v.route.first().copied().unwrap_or(-1)
}

/// 车辆所在段的方位角（度，`atan2(dy, dx).to_degrees()`），源码依据 `VehicleDto.getAngle`。
///
/// 分段口径与 `sim.rs::interpolate` 同折叠方式：沿几何累计里程，`pos` 落在哪段就取哪段；
/// `pos < 0`（连接器相位）与超过几何总长都落到首/末段（原版取 `currentPoint` 的当前朝向，
/// 本路网连接器与相邻路段近似同向，差异交 T-110 对拍）。
fn segment_angle_deg(net: &Network, edge: i32, pos: f64) -> f64 {
    let Some(road) = net.roads.get(&edge) else { return 0.0 };
    let mut best: Option<(f64, f64)> = None; // (dy, dx) of 最后一段可用几何
    let mut cum = 0.0;
    let want = pos.max(0.0);
    for pair in road.points.windows(2) {
        let (dx, dy) = (pair[1].0 - pair[0].0, pair[1].1 - pair[0].1);
        let len = (dx * dx + dy * dy).sqrt();
        if !len.is_finite() || len <= 1e-9 {
            continue;
        }
        best = Some((dy, dx));
        if want <= cum + len {
            return dy.atan2(dx).to_degrees();
        }
        cum += len;
    }
    best.map(|(dy, dx)| dy.atan2(dx).to_degrees()).unwrap_or(0.0)
}

/// 单个属性的 JSON 值（22 分支的唯一实现点）。
///
/// 数值一律 [`round4`]；`isTransfer` 是**整数 0/1**（原版是 `Integer`，不是 bool）。
fn attr_value(sim: &Simulator, v: &Vehicle, p: &Placement, key: &str) -> Value {
    match key {
        "speed" => num(v.speed),
        "lastSpeed" => num(v.last_speed),
        // 原版 `acceleration = (speed - lastSpeed) / timeLength`，即步内加速度 —— **读取时现算**。
        //
        // 为什么不读 `Vehicle.accel` 缓存：那个字段只在 `update_vehicles` 步进时写，
        // 外部注入车（`addVehicle` / `addVehicleXY`）**尚未步进**时它还是初值 0.0，
        // 而原版对同一时刻现算给 `(16.67 − 0)/0.1 = 166.7`（T-110 在线对拍实测）。
        // 自然车两侧本来就一致（步进写的就是这同一个式子），故改成现算不改变已一致的部分。
        // `dt <= 0` 是退化配置（构造时给正步长），退回缓存值以免除零产出 `NaN`/`inf`。
        "acceleration" => num(if sim.dt > 0.0 {
            (v.speed - v.last_speed) / sim.dt
        } else {
            v.accel
        }),
        "isTransfer" => Value::from(if p.is_transfer { 1 } else { 0 }),
        "edgeId" => Value::from(p.edge),
        "laneId" => Value::from(p.lane),
        "position" => num(p.pos),
        // 换道横向偏移（不在换道中 = 0.0）
        "lateralOffset" => num(v.change.map(|c| c.offset).unwrap_or(0.0)),
        "xCoordinate" => {
            let (x, _) = v.x_y(&sim.net);
            num(x)
        }
        "yCoordinate" => {
            let (_, y) = v.x_y(&sim.net);
            num(y)
        }
        // 本路网 `startHeight = endHeight = 0`，且 `network.rs` 不解析高度
        "zCoordinate" => num(0.0),
        "angle" => num(segment_angle_deg(&sim.net, v.edge, v.pos)),
        "routeEdgeId" => Value::from(route_edge_id(v)),
        "nextEdgeId" => Value::from(next_edge_id(v)),
        // 假设 A2（已由 spike 在线验证）：本路网恒为空数组，按原版 Gson 语义发 JSON `[]`
        "targetLaneIdList" => Value::Array(Vec::new()),
        "distance" => num(v.distance),
        "length" => num(v.params.length),
        "width" => num(v.params.width),
        // **共享可变值**（VSL / `setSingleVehicleMaxSpeed` 写同一张表）；表里没有则回落 XML 常量
        "maxSpeed" => num(sim.type_max_speed(v.params.type_id).unwrap_or(v.params.max_speed)),
        "maxAccel" => num(v.params.max_accel),
        "maxDecel" => num(v.params.max_decel),
        "vehicleType" => Value::from(
            sim.type_class_name.get(&v.params.type_id).cloned().unwrap_or_default(),
        ),
        // VEHICLE_ATTRS 是唯一入口，未知键在上游拦截；此处只做兜底（不 panic）
        _ => Value::Null,
    }
}

/// 装配一辆车的属性 map  —— **22 属性的唯一实现**。
///
/// `names` 是调用方请求的键名列表；`mode` 决定「空列表 / 未知键」的语义（见 [`AttrMode`]）。
/// 返回 `Err` 时是**内层消息**（`未知车辆参数请求: {a}`），前缀由调用方按原版契约补
/// （`获取车辆信息失败：…`）。
pub fn vehicle_attrs(
    sim: &Simulator,
    v: &Vehicle,
    names: &[String],
    mode: AttrMode,
) -> Result<Map<String, Value>, String> {
    // 未知键先判（新命令报错；既有命令静默忽略 = B 半现状）
    if mode == AttrMode::Strict
        && let Some(bad) = names.iter().find(|n| !VEHICLE_ATTRS.contains(&n.as_str()))
    {
        return Err(format!("未知车辆参数请求: {bad}"));
    }
    let p = placement(v);
    let mut out = Map::new();
    for key in VEHICLE_ATTRS {
        let include = match mode {
            AttrMode::Legacy => names.is_empty() || names.iter().any(|n| n == key),
            AttrMode::Strict => names.iter().any(|n| n == key),
        };
        if include {
            out.insert(key.to_string(), attr_value(sim, v, &p, key));
        }
    }
    Ok(out)
}

// T-801-09a（TD-51 第二阶段）：本段原有的私有 `string_list` 已删，改调
// `proto_util::string_list`（逐字同实现，含「先判数组 → 再全量预检字符串」的顺序）。
// 本模块是它的第 2 个消费者（第 1 个是 `detector_api`）。

/// `getMultipleVehiclesInfo`（research §1 #11）：`{id: {attr: value}}`。
///
/// 与既有两个读取命令的差别（原版同）：**任一 id 不存在 ⇒ 整体失败**（不返回部分结果），
/// `attributes` 必须是列表、空列表给空 map、未知键报错。失败串统一
/// `获取车辆信息失败：{内层消息}`。
fn get_multiple_vehicles_info(params: &Value, sim: &Simulator) -> String {
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    let names = match string_list(params, "attributes") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    // 原版先做存在性检查（`failed` 列表），再逐车装配
    let missing: Vec<&str> = ids
        .iter()
        .filter(|id| !sim.vehicles.contains_key(id.as_str()))
        .map(|s| s.as_str())
        .collect();
    if !missing.is_empty() {
        // Java `List.toString()` 形态：`[a, b]`
        return fail_with(prefix::GET_INFO, format_args!("车辆[{}]不在路网中", missing.join(", ")));
    }
    let mut out = Map::new();
    for id in &ids {
        let Some(v) = sim.vehicles.get(id) else { continue };
        match vehicle_attrs(sim, v, &names, AttrMode::Strict) {
            Ok(m) => {
                out.insert(id.clone(), Value::Object(m));
            }
            Err(e) => return fail_with(prefix::GET_INFO, e),
        }
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

// ---------------------------------------------------------------- 失败串（TD-32）

/// 命令失败串的**唯一组织点**：11 条互异协议前缀收在这里，正文由 [`fail_with`] 拼接。
///
/// 前缀文本是**契约文本**：`tools/m1_parity_diff.py` 的黄金响应逐字比对（`checks` 的 `text`
/// 类别）会把它们与本实现的实际输出逐字节对齐，改动任何一个字都会让对拍失败。
/// 因此这些字符串**只是集中到这里**，文本一字未改（技术债 TD-32）。
///
/// 同一前缀被多条命令共用时只声明**一次**（`ADD` 供 3 条添加命令、`GET` 供 3 条垂距命令 +
/// 前推点命令、`SET_TARGET_LANE` / `SET_ROUTE` / `MOVE` 各供单/多车两条命令），于是
/// 「加一条同族命令」只需要新增命令本身，不必再动前缀表。
mod prefix {
    /// `getMultipleVehiclesInfo` 的失败前缀。
    pub const GET_INFO: &str = "获取车辆信息失败：";
    /// `setSingle|MultipleVehiclesSpeed` 的失败前缀。
    pub const SET_SPEED: &str = "设置车辆速度失败：";
    /// `setSingle|MultipleVehiclesAcceleration` 的失败前缀。
    pub const SET_ACCEL: &str = "设置车辆加速度失败：";
    /// `setSingle|MultipleVehiclesMaxSpeed` 的失败前缀。
    pub const SET_MAX_SPEED: &str = "设置车辆最大速度失败：";
    /// `setSingle|MultipleVehiclesTargetLane` 的失败前缀。
    pub const SET_TARGET_LANE: &str = "设置车辆目标车道失败：";
    /// `setSingle|MultipleVehiclesRoute` 的失败前缀。
    pub const SET_ROUTE: &str = "设置车辆路径失败：";
    /// `addVehicle` / `addVehicleXY` 及其前置校验的失败前缀。
    pub const ADD: &str = "添加车辆失败：";
    /// `moveSingleVehicle` / `moveMultipleVehicles` 的失败前缀。
    pub const MOVE: &str = "移动车辆失败：";
    /// `removeVehicle` 的失败前缀。
    pub const REMOVE: &str = "移除车辆失败：";
    /// `getAllVehiclesStatistics` 的失败前缀。
    pub const GET_STATS: &str = "获取车辆统计信息失败：";
    /// 三条垂距命令与 `getSingleVehicleForwardPathPoints` 的失败前缀。
    pub const GET: &str = "获取失败：";
}

/// 命令失败串的唯一构造点：`{前缀}{正文}`。
///
/// 语义与收敛前逐字相同：仅做拼接，不加分隔符、不做消毒（`\r`/`\n` 的替换在
/// `server::frame_response` 的写帧层一处完成）——否则同一失败串在不同命令里就会有两种形态。
///
/// **文本是协议契约**（`tools/m1_parity_diff.py` 逐字比对），此处只为消除「加一条命令动两处」
/// 的样板（技术债 TD-32）。
///
/// **T-801-09a（TD-51 第二阶段）起本私有副本已删**：改调 `proto_util::fail_with`
/// （逐字同实现 `format!("{prefix}{body}")`）。收敛的是 TD-32 之后的**跨模块**重复
/// —— TD-32 只把本模块内的 11 条前缀收成一处，没消掉 `lane_api` 那份同形副本。
/// 本模块 `mod tests` 的 12 条 `fail_with` 断言**一字未改**仍在跑（测试随实现走：
/// 它们经 `use crate::proto_util::fail_with` 覆盖的是同一份实现）。
///
/// # 参数
/// - `prefix`：协议前缀，取 [`prefix`] 模块里的常量。
/// - `body`：正文，任意 [`Display`]；`&str` / `String` / 数字 / `format_args!` 均可。
///
/// # 返回
/// 拼接结果，不额外分配前缀（`prefix` 为 `&str`，`format!` 只分配一次最终 `String`）。

// ---------------------------------------------------------------- 写入 6 条
//
// speed / acceleration / maxSpeed × 单/多。三条单车主各一条前缀串，多条主共用同一套
// 「列表校验 → 逐项执行 → 收集失败」内核（`run_multi`），不写 3 份几乎相同的校验链。
//
// 源码依据：`ClientRequest` 的 6 个 case → `ChangeVehicleState.setVehicleSpeed` /
// `setVehicleAcceleration` / `setVehicleMaxSpeed`；批量版在原版是「逐项循环调用同一门面」。

/// 取一个**有限**数字参数；缺失/非数字/`NaN`/`±∞` 都算「不是数字类型」。
///
/// 非有限值无法用 JSON 数字表达（`serde_json` 把 `NaN`/`±∞` 落成 `null`），此处再显式拦截
/// 一次，避免任何路径把 `NaN` 写进 `inject_next_speed`/共享上限（那会让后续浮点比较全假）。
/// 原版对应 `Float.parseFloat(param.get(k).toString())` 的 `NumberFormatException`，
/// 内层文案本实现自定（前缀逐字保留）。
fn num_param(params: &Value, key: &str) -> Result<f64, String> {
    params
        .get(key)
        .and_then(|v| v.as_f64())
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("{key}不是数字类型"))
}

/// 取 `vehicleId`（缺失/非字符串 → 空 id，于是报「车辆不在路网中」；原版此处 NPE，
/// 本实现不复刻异常）。
fn id_param(params: &Value) -> String {
    params.get("vehicleId").and_then(|v| v.as_str()).unwrap_or("").to_string()
}

/// 数字列表（批量命令的价值列）：列表类型 → 元素类型（含有限性）两段校验。
fn number_list(params: &Value, key: &str) -> Result<Vec<f64>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{key}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match item.as_f64().filter(|x| x.is_finite()) {
            Some(x) => out.push(x),
            None => return Err(format!("{key}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// 批量命令的规格（每条命令的串文案与「空列表是否算错」各不相同，实测见
/// `spike-orig-online.md` §9.1）。
struct BatchSpec {
    /// 价值列表的键名（`speedList` / `accelerationList` / `maxSpeedList`）
    value_key: &'static str,
    /// 空列表是否算错：`speed`/`acceleration` 算错（串带「或为空」），`maxSpeed` **不算**（实测成功）
    empty_is_error: bool,
    /// 长度校验失败串（各命令逐字不同）
    length_msg: &'static str,
    /// 失败前缀（`设置车辆速度失败：` 等）
    prefix: &'static str,
    /// 成功串
    success: &'static str,
}

/// 批量命令的**唯一执行内核**：列表校验 → 长度校验 → 逐项执行并收集失败 id。
///
/// 三条原版语义在此落地：
/// 1. 校验顺序 = 列表类型 → 元素类型 → 长度（共识 §1.1 #2 的六种失败串顺序）；
/// 2. **部分失败不回滚**（已生效的车保持生效）；
/// 3. 错误串**只列不存在的 id**（Java `List.toString()` 形态 `[a, b]`，`", "` 分隔）。
fn run_multi(
    params: &Value,
    sim: &mut Simulator,
    spec: &BatchSpec,
    mut apply: impl FnMut(&mut Simulator, &str, f64),
) -> String {
    let fail = |e: String| fail_with(spec.prefix, e);
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    let vals = match number_list(params, spec.value_key) {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    if ids.len() != vals.len() || (spec.empty_is_error && ids.is_empty()) {
        return fail(spec.length_msg.to_string());
    }
    let mut failed: Vec<&str> = Vec::new();
    for (id, value) in ids.iter().zip(vals.iter()) {
        if !sim.vehicles.contains_key(id.as_str()) {
            failed.push(id.as_str());
            continue;
        }
        apply(sim, id, *value);
    }
    if failed.is_empty() {
        spec.success.to_string()
    } else {
        fail(format!("车辆[{}]不在路网中", failed.join(", ")))
    }
}

/// `setSingleVehicleSpeed`（#1）：写「本步受控」的下一步速度。
///
/// 源码依据 `ChangeVehicleState.setVehicleSpeed`：只写 `nextSpeed` 并置 `controlled`，
/// **不做任何范围校验**（负速度/超限都接受），故这里也不夹 `maxSpeed`；`max(0, ·)`
/// 由仿真内核在应用时施加（`update_vehicles` 的受控分支）。
fn set_single_vehicle_speed(params: &Value, sim: &mut Simulator) -> String {
    let speed = match num_param(params, "speed") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_SPEED, e),
    };
    let id = id_param(params);
    let Some(v) = sim.vehicles.get_mut(&id) else {
        return fail_with(prefix::SET_SPEED, format_args!("车辆{id}不在路网中"));
    };
    v.set_inject_speed(speed);
    "设置车辆速度成功".to_string()
}

/// `setSingleVehicleAcceleration`（#3）：`nextSpeed = max(0, speed + a·dt)`，同样只影响下一步。
///
/// 源码依据 `ChangeVehicleState.setVehicleAcceleration`：指令时刻就用**当前速度**算出
/// 下一步速度并置受控（不是把加速度交给跟驰模型）。
fn set_single_vehicle_acceleration(params: &Value, sim: &mut Simulator) -> String {
    let accel = match num_param(params, "acceleration") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_ACCEL, e),
    };
    let id = id_param(params);
    let dt = sim.dt;
    let Some(v) = sim.vehicles.get_mut(&id) else {
        return fail_with(prefix::SET_ACCEL, format_args!("车辆{id}不在路网中"));
    };
    v.set_inject_speed((v.speed + accel * dt).max(0.0));
    "设置车辆加速度成功".to_string()
}

/// `setSingleVehicleMaxSpeed`（#5）：写**按车型共享**的速度上限，**即时生效**。
///
/// 源码依据 `ChangeVehicleState.setVehicleMaxSpeed`：`vehicleDto.getVehicleType().setMaxSpeed(v)`
/// ——写的是共享的 `VehicleType.maxSpeed`（与 VSL 同一张表），故同型所有车一起变；
/// 它**不置受控**（不接管该车速度），也不做范围校验。
fn set_single_vehicle_max_speed(params: &Value, sim: &mut Simulator) -> String {
    let max_speed = match num_param(params, "maxSpeed") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_MAX_SPEED, e),
    };
    let id = id_param(params);
    let Some(type_id) = sim.vehicles.get(&id).map(|v| v.params.type_id) else {
        return fail_with(prefix::SET_MAX_SPEED, format_args!("车辆{id}不在路网中"));
    };
    sim.set_type_max_speed(type_id, max_speed);
    "设置车辆最大速度成功".to_string()
}

/// `setMultipleVehiclesSpeed`（#2）：逐车写 `inject_next_speed`，**部分失败不回滚**。
fn set_multiple_vehicles_speed(params: &Value, sim: &mut Simulator) -> String {
    run_multi(
        params,
        sim,
        &BatchSpec {
            value_key: "speedList",
            empty_is_error: true,
            length_msg: "车辆ID列表和速度列表长度不一致或为空",
            prefix: prefix::SET_SPEED,
            success: "设置车辆速度成功",
        },
        |sim, id, value| {
            if let Some(v) = sim.vehicles.get_mut(id) {
                v.set_inject_speed(value);
            }
        },
    )
}

/// `setMultipleVehiclesAcceleration`（#4）：逐车按**各自当前速度**算 `max(0, speed + a·dt)`。
fn set_multiple_vehicles_acceleration(params: &Value, sim: &mut Simulator) -> String {
    let dt = sim.dt;
    run_multi(
        params,
        sim,
        &BatchSpec {
            value_key: "accelerationList",
            empty_is_error: true,
            length_msg: "车辆ID列表和加速度列表长度不一致或为空",
            prefix: prefix::SET_ACCEL,
            success: "设置车辆加速度成功",
        },
        |sim, id, value| {
            if let Some(v) = sim.vehicles.get_mut(id) {
                v.set_inject_speed((v.speed + value * dt).max(0.0));
            }
        },
    )
}

/// `setMultipleVehiclesMaxSpeed`（#6）：逐车写共享上限，即时生效；**空列表返回成功**（实测）。
fn set_multiple_vehicles_max_speed(params: &Value, sim: &mut Simulator) -> String {
    run_multi(
        params,
        sim,
        &BatchSpec {
            value_key: "maxSpeedList",
            empty_is_error: false,
            length_msg: "车辆ID列表和最大速度列表长度不一致",
            prefix: prefix::SET_MAX_SPEED,
            success: "设置车辆最大速度成功",
        },
        |sim, id, value| {
            if let Some(type_id) = sim.vehicles.get(id).map(|v| v.params.type_id) {
                sim.set_type_max_speed(type_id, value);
            }
        },
    )
}

// ---------------------------------------------------------------- 目标车道 2 条
//
// 源码依据：`ClientRequest` 的 #9/#10 → `ChangeVehicleState.setSingleVehicleTargetLane`
// （只写 `finalTargetLaneId`，不搬车）；语义细节见共识 §4.3 与 `spike-orig-online.md` §Q4(f)。

/// 取整数参数（`laneId` / `edgeId` / `vehicleTypeId`）：JSON 整数直接取；`2.0` 也接受
/// （原版用 `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))` 吃掉 Gson 的 `.0` 尾巴）。
///
/// **越界一律按类型错误**（返回 `{key}不是数字类型`），不得用 `as` **静默截断** ——
/// 波末审核实测 `vehicleTypeId: 4294967299`（2³²+3）被截成 3 并返回「添加车辆成功」，
/// `4294967301` 的错误串还会引用客户端从未发过的 5。
///
/// ## 上界是 `|v| < 1e7` 而不是 `i32::MAX`（T-801-09b / TD-79）
///
/// 原版文本由 `Double.toString` 决定（`ClientRequest` 用 `TypeToken<Map<String,Object>>`
/// ⇒ JSON 数字**恒为 `Double`**），它在 `|v| >= 1e7` 切科学计数法；`replaceAll("\\.0*$","")`
/// 不动 `"1.0E7"` ⇒ `parseInt` 抛。真 JRE 1.8.0_421 实测：`9999999` 过、
/// `10000000`/`-10000000`/`2147483647`/`-2147483648` 全抛。
/// ⇒ **`edgeId: 2147483647` 在本实现也是类型错误**，不再走「路段不存在」。
///
/// ## 裁决锚的结局（TD-41 / M2 T-205 → 本票）
///
/// 旧注释称本份与 `signal_api` 的同名函数属「有意保留的重复」，并写明「跨族共享若确需
/// 应新建 `proto_util` 模块承载（本批不做，需独立设计两族的错误串前缀/校验顺序差异）」。
/// 那个前提已被实测否证（四份函数体逐 token 全等，错误串都是 `{key}不是数字类型`），
/// **T-801-09b 走的就是它指的路**：语义本体在 [`crate::proto_util::int_param`]，
/// 本处只是 `use` 导入。

/// 整数列表（批量目标车道用）；`display` 是错误串里用的名字（原版变量叫 `targetLanes`，
/// 实测错误串写的是 `targetLaneList`，见 `spike-orig-online.md` §Q4(f)）。
fn int_list(params: &Value, key: &str, display: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{display}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let f = item.as_i64().map(|i| i as f64).or_else(|| item.as_f64());
        match f.filter(|x| x.is_finite() && x.fract() == 0.0 && x.abs() <= i32::MAX as f64) {
            Some(x) => out.push(x as i32),
            None => return Err(format!("{display}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// 车道号是否存在于**该车当前路段**（原版 `setSingleVehicleTargetLane` 的校验）。
fn lane_on_road(sim: &Simulator, edge: i32, lane: i32) -> bool {
    sim.net.roads.get(&edge).is_some_and(|r| lane_exists(r, lane))
}

/// `setSingleVehicleTargetLane`（#9）：只写 `final_target_lane`（**永不清**），不搬车。
///
/// 源码依据 `ChangeVehicleState.setSingleVehicleTargetLane`：`vehicleDto.setFinalTargetLaneId(target)`
/// 是**唯一**写入点且没有任何 reset 点（research §2.9），生效时机是下一步的换道决策
/// （`sim.rs` 的目标车道钩子）。校验顺序：车存在 → 本路段有该车道。
///
/// 失败串按实测（`spike-orig-online.md` §Q4 的批量/合法池实验 +
/// `runs/orig_cmds/setSingleVehicleTargetLane.json` 的 `bad_lane` 检查项：
/// `设置车辆目标车道失败：车辆所在路段不存在车道99`）：`车辆所在路段不存在车道{lane}`
/// —— **不带 edge 编号**，与共识 §1.1 #9 的 `车辆所在路段{e}中不存在车道{l}` 写法不同，以实测为准。
fn set_single_vehicle_target_lane(params: &Value, sim: &mut Simulator) -> String {
    let lane = match int_param(params, "laneId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::SET_TARGET_LANE, e),
    };
    let id = id_param(params);
    let Some(edge) = sim.vehicles.get(&id).map(|v| v.edge) else {
        return fail_with(prefix::SET_TARGET_LANE, format_args!("车辆{id}不在路网中"));
    };
    if !lane_on_road(sim, edge, lane) {
        return fail_with(prefix::SET_TARGET_LANE, format_args!("车辆所在路段不存在车道{lane}"));
    }
    if let Some(v) = sim.vehicles.get_mut(&id) {
        v.set_final_target_lane(Some(lane));
    }
    "设置车辆目标车道成功".to_string()
}

/// `setMultipleVehiclesTargetLane`（#10）：**有意偏差** —— 按意图实现并成功返回。
///
/// 原版 `ChangeVehicleState` 用 `(Integer) targetLanes.get(i)` 强转 Gson 的 `Double`，该强转在
/// `try` 之外 ⇒ **任何 ≥1 个数字元素的请求都抛 `ClassCastException`**（单元素也抛，
/// `spike-orig-online.md` §Q4(f)/§9.2 实测复核）；空列表成功。复刻一个「功能性为 0 的崩溃」
/// 无收益且无客户端依赖，故本实现按意图实现（共识 §4.3 末段 / spec Out of Scope，记为已知差异）。
///
/// 校验顺序沿用家族口径：列表类型/元素类型 → 长度 → id 存在性 → 车道存在性（首个不合法者报错）；
/// 部分成功不回滚。
fn set_multiple_vehicles_target_lane(params: &Value, sim: &mut Simulator) -> String {
    let fail = |e: String| fail_with(prefix::SET_TARGET_LANE, e);
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    let lanes = match int_list(params, "laneIdList", "targetLaneList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    if ids.len() != lanes.len() {
        return fail("车辆ID列表和目标车道列表长度不一致".to_string());
    }
    let mut failed: Vec<&str> = Vec::new();
    for (id, lane) in ids.iter().zip(lanes.iter()) {
        match sim.vehicles.get(id.as_str()) {
            None => failed.push(id.as_str()),
            Some(v) if !lane_on_road(sim, v.edge, *lane) => {
                // 批量面在原版不存在（恒崩），故这里沿用单车的串，取**首个**不合法车道即返回
                return fail(format!("车辆所在路段不存在车道{lane}"));
            }
            Some(_) => {}
        }
    }
    if !failed.is_empty() {
        return fail(format!("车辆[{}]不在路网中", failed.join(", ")));
    }
    for (id, lane) in ids.iter().zip(lanes.iter()) {
        if let Some(v) = sim.vehicles.get_mut(id) {
            v.set_final_target_lane(Some(*lane));
        }
    }
    "设置车辆目标车道成功".to_string()
}

// ---------------------------------------------------------------- 路径 2 条
//
// 源码依据：`ChangeVehicleState.setSingleVehicleRoute` / `setMultipleVehiclesRoute` 只写
// `routeMap: {边 → 该边上的目标边}`；真正生效在原版 `VehicleManagement.planVehicleNextRouteWhenRunning`
// （每次驶入新边时重算）。本实现的命令面只负责「查车 → 解析 → 写 `route_map` → 立即重算一次」
// （`Simulator::refresh_route`），跨边重算点在 `sim.rs::update_vehicles`。
// 实测细节（`spike-orig-online.md` §Q7 权威优先于反编译；幽灵 id 的顺序由 TD-20 在线探针补测，
// 见 `.scratch/td-burndown/evidence/probe-orig.md`）：**车存在时** `n<2` token 完全 no-op、
// 不校验边存在性、跨到 map 无 key 的边 ⇒ `routeEdgeId = −1`；而**车不存在**时一律先报
// 「车辆{id}不在路网中」，与 token 数无关（两条命令同构）。

/// 单个边号 token → `i32`；失败串照抄 Java `Integer.parseInt` 的 `NumberFormatException`
/// （`For input string: "2.0"`，实测原文）。
fn edge_no(tok: &str) -> Result<i32, String> {
    tok.parse::<i32>()
        .map_err(|_| format!("For input string: \"{tok}\""))
}

/// 空格分隔的边号串 → `routeMap`（相邻边对表）；`Ok(None)` = **不足 2 个 token（完全 no-op）**。
///
/// 三条实测口径（`spike-orig-online.md` §Q7(b)）：
/// 1. 分词照抄 Java `String.split(" ")` 并去掉**尾部**空 token（`""` / `" "` / `"2 "` 都只剩
///    1 个 token）⇒ 这些输入**成功且什么都不做**，不是解析失败；
/// 2. 只有 **≥2 token 且含非整数** 才报 `For input string: "…"`；
/// 3. **不校验边是否存在**（`"9 4"` 成功进表，只在跨边后按表取值）。
///
/// 重复左值后写覆盖（`"2 2 3"` → `{2: 3}`），与 Java `HashMap.put` 同。
fn route_plan(text: &str) -> Result<Option<BTreeMap<i32, i32>>, String> {
    let mut tokens: Vec<&str> = text.split(' ').collect();
    while tokens.last().is_some_and(|t| t.is_empty()) {
        tokens.pop();
    }
    if tokens.len() < 2 {
        return Ok(None);
    }
    let mut plan = BTreeMap::new();
    for pair in tokens.windows(2) {
        plan.insert(edge_no(pair[0])?, edge_no(pair[1])?);
    }
    Ok(Some(plan))
}

/// `setSingleVehicleRoute`（#7）：写 `route_map` 并**立即重算一次**（未命中当前边则不改路径）。
///
/// 校验顺序：**车辆存在性 → 分词/解析 → 写入 + 重算**，与原版
/// `ChangeVehicleState.setVehicleRoute` 同构（先查车，`vehicleDto == null` 即抛异常，与 `route`
/// 的内容无关）。于是幽灵 id 无论配几 token（含 0 token、非法 2 token、缺 `route` 键）一律报
/// 「车辆{id}不在路网中」；只有**车存在**时 `n<2` token 才是成功 no-op。
///
/// 依据：原版在线探针实测 `.scratch/td-burndown/evidence/probe-orig.md` §TD-20（幽灵 id +
/// `["abc"]` 与 `[]` 都报同一句失败，真实 id + 同组输入都成功）。旧实现把解析放到查车之前，
/// 是「spike 未覆盖该组合、按完全 no-op 口径取最简」的假设；该假设已被实测**证伪**（TD-20）。
fn set_single_vehicle_route(params: &Value, sim: &mut Simulator) -> String {
    let fail = |e: String| fail_with(prefix::SET_ROUTE, e);
    let id = id_param(params);
    if !sim.vehicles.contains_key(&id) {
        return fail(format!("车辆{id}不在路网中"));
    }
    let text = params.get("route").and_then(|v| v.as_str()).unwrap_or("");
    let plan = match route_plan(text) {
        Ok(p) => p,
        Err(e) => return fail(e),
    };
    let Some(plan) = plan else {
        // 车已确认存在 + `n < 2` token ⇒ 成功且完全 no-op（缺 `route` 键也落此支：不复刻原版的
        // 缺键 NPE，与 `id_param` 同口径）
        return "设置车辆路径成功".to_string();
    };
    if let Some(v) = sim.vehicles.get_mut(&id) {
        v.set_route_plan(plan);
    }
    sim.refresh_route(&id);
    "设置车辆路径成功".to_string()
}

/// `setMultipleVehiclesRoute`（#8）：逐车同语义；**空列表成功**（实测，与 speed/accel 不同）。
///
/// 校验顺序沿用家族口径：`vehicleIdList` → `routeList`（列表类型 → 元素类型）→ 长度不相等
/// （串里**没有**「或为空」）→ 逐车 id 存在性 + 解析 + 写入。**部分失败不回滚**，错误串只列
/// 不存在的 id（Java `List.toString()` 形态）。
///
/// 未复用 [`run_multi`]：那个内核的价值列是**数字**列表（`number_list` + `f64` 闭包），
/// 路径的价值列是字符串列表且需要逐项 `route_plan` 解析，套壳会把它变成两套分支的实现；
/// 这里只复用 [`string_list`] 与同样的「先校验、再逐项、收集失败 id」结构。
fn set_multiple_vehicles_route(params: &Value, sim: &mut Simulator) -> String {
    let fail = |e: String| fail_with(prefix::SET_ROUTE, e);
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    let routes = match string_list(params, "routeList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    if ids.len() != routes.len() {
        return fail("车辆ID列表和路线列表长度不一致".to_string());
    }
    let mut failed: Vec<&str> = Vec::new();
    for (id, text) in ids.iter().zip(routes.iter()) {
        if !sim.vehicles.contains_key(id.as_str()) {
            failed.push(id.as_str());
            continue;
        }
        let plan = match route_plan(text) {
            Ok(Some(p)) => p,
            // 该车 `n<2` token ⇒ 它是 no-op（不是错误）
            Ok(None) => continue,
            Err(e) => return fail(e),
        };
        if let Some(v) = sim.vehicles.get_mut(id.as_str()) {
            v.set_route_plan(plan);
        }
        sim.refresh_route(id);
    }
    if failed.is_empty() {
        "设置车辆路径成功".to_string()
    } else {
        fail(format!("车辆[{}]不在路网中", failed.join(", ")))
    }
}

// ---------------------------------------------------------------- 增删摆位 5 条
//
// 源码依据：`ChangeVehicleState.addVehicle` / `addVehicleXY` / `moveVehicleToXY` /
// `moveMultipleVehicles` / `removeVehicle`。实测口径见 `spike-orig-online.md` §Q1（存活与字段）、
// §Q2（XY 判据：横向距离 < 车道宽/2、分界点归低号车道、`z`/`angle` 不入状态）、
// §Q3（冻结：`moved` 永不复位、`speed` 不清零、仍在活动表）。

/// XY → 落位（原版 `Road.isPointOnLane` 全线未命中 → 试路口多边形）。
///
/// 调用顺序与源码一致：先 [`project_to_lane`]（车道带），未命中再 [`project_to_connector`]
/// （连接器走廊）；本路网无节点多边形，落在路口的输入由走廊分支覆盖（共识 §4.5）。
/// 两处反解都在 `geom.rs`（T-101 已交付），本函数只做「选哪个分支 + 换算成落位」。
fn landing_at_xy(net: &Network, x: f64, y: f64) -> Option<Landing> {
    if let Some((edge, lane, pos)) = project_to_lane(net, x, y) {
        return Some(Landing::on_road(edge, lane, pos));
    }
    project_to_connector(net, x, y).map(|(conn, progress)| Landing::on_connector(conn, progress))
}

/// 坐标错误串（`坐标[x,y,z]不在路网上`）：`z` 只参与文案，不参与判定。
///
/// 数值文本走 [`java_double_text`]（T-801-02 升格为公共入口，本文件的私有副本
/// `java_double` 已删除）。实测原文的分隔符是**无空格**逗号
/// （`spike-orig-online.md` §Q2(b)：`坐标[0.0,0.0,0.0]不在路网上`）。
fn coord_error(x: f64, y: f64, z: f64) -> String {
    format!(
        "坐标[{},{},{}]不在路网上",
        java_double_text(x),
        java_double_text(y),
        java_double_text(z)
    )
}

/// 取参数里的一个浮点数（**不校验有限性**：坐标是原样进错误串的，`NaN`/`±∞` 由
/// `landing_at_xy` 判为「不在路网上」，不是类型错误）。
fn coord_param(params: &Value, key: &str) -> Result<f64, String> {
    params
        .get(key)
        .and_then(|v| v.as_f64())
        .ok_or_else(|| format!("{key}不是数字类型"))
}

/// 取 `(x, y, z)`：`x`/`y` 必须是数字（否则 `…不是数字类型`），`z` 缺省 `0.0`。
///
/// `z` **不参与判定、也不入状态**，只用于错误串文案（实测 `z=-1`/`z=5` 与合法 xy 组合都成功）。
fn xy_param(params: &Value) -> Result<(f64, f64, f64), String> {
    let x = coord_param(params, "x")?;
    let y = coord_param(params, "y")?;
    let z = params.get("z").and_then(|v| v.as_f64()).unwrap_or(0.0);
    Ok((x, y, z))
}

/// 外部投放的**前置校验**（定序的第一、二级）：车型必须识别 → id 必须非空且未被占用。
///
/// 返回 `Some(失败串)` 表示被拦下；两级顺序即共识 §1.3 #19 的定序前两位
/// （实测反例：坏车型 + 重复 id 同时成立时报车型，见工单验收 2）。
///
/// **空 id 必须拒绝**（期末四轴实测）：缺 `vehicleId` 时原实现会造出一辆 id 为 `""` 的车，
/// 它出现在 `getVehicleIdList` 里却无法被任何按 id 的命令寻址（原版此路径是 NPE 关连接，
/// 不复刻异常，按「车不在路网中」拒绝）。空 id 校验放在车型之后，保持「车型优先」的定序。
fn add_precheck(sim: &Simulator, id: &str, type_id: i32) -> Option<String> {
    if sim.vehicle_type(type_id).is_none() {
        return Some(fail_with(prefix::ADD, format_args!("未识别车辆类型：{type_id}")));
    }
    if id.is_empty() {
        return Some(fail_with(prefix::ADD, "车辆不在路网中"));
    }
    if sim.vehicles.contains_key(id) {
        return Some(fail_with(prefix::ADD, format_args!("车辆{id}已存在于路网中")));
    }
    None
}

/// `addVehicle` / `addVehicleXY` 共用的**落位后内核**：写入活动表。
///
/// 定序由调用方逐级把关（两条命令都是 **车型 → 重复 id → 边/车道（或坐标反解）**，
/// 见共识 §1.3 #19 与工单验收 2，前两级由 [`add_precheck`] 统一实现）；本函数只复算
/// 车型参数并写入，避免两个入口各写一份构造逻辑。
///
/// **车型已由 `add_precheck` 校验过**，故此处 `.expect(...)` 是不可达断言而非校验：
/// 「未识别车辆类型：{type_id}」这条错误串**只在 `add_precheck` 一处产出**
/// （TD-26：两处同义判断日后易漂移，删重复保留单点）。
fn add_vehicle_core(sim: &mut Simulator, id: &str, type_id: i32, landing: Landing) -> String {
    let vt = sim
        .vehicle_type(type_id)
        .expect("add_precheck 已校验车型存在，内核不可达");
    let params = VehicleParams::from_type(&vt);
    sim.insert_external_vehicle(id, &params, landing);
    "添加车辆成功".to_string()
}

/// `addVehicle`（#19）：按 `(车型, 边, 车道, 里程)` 外部投放。
///
/// 校验定序：车型 → 重复 id → 边 → 车道（每一级独立报错，前一级不通过不查后一级）。
/// `position` **不校验范围**：原版同（实测可加在 `position=290` 的越界处，车下一步自行驶出）。
fn add_vehicle(params: &Value, sim: &mut Simulator) -> String {
    let id = id_param(params);
    let type_id = match int_param(params, "vehicleTypeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    if let Some(err) = add_precheck(sim, &id, type_id) {
        return err;
    }
    let edge = match int_param(params, "edgeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    let Some(road) = sim.net.roads.get(&edge) else {
        return fail_with(prefix::ADD, format_args!("路段{edge}不存在"));
    };
    let lane = match int_param(params, "laneId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    // TD-52：判据走唯一实现点（`road` 已借出，直接用它而不是再查一次 `sim`）。
    if !lane_exists(road, lane) {
        return fail_with(prefix::ADD, format_args!("路段{edge}的车道{lane}不存在"));
    }
    let pos = match coord_param(params, "position") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    add_vehicle_core(sim, &id, type_id, Landing::on_road(edge, lane, pos))
}

/// `addVehicleXY`（#20）：按 `(x, y)` 反解落位后外部投放。
///
/// `z` / `angle` **不参与判定、也不入状态**（实测：`z=-1`/`z=5`/`angle=±90` 全成功，
/// 且 `zCoordinate` 恒 `0.0`、`angle` 取所在段方位角）。
///
/// **有意偏差**：同 id 时本实现报 `车辆{id}已存在于路网中`，原版实测是**静默覆盖并返回成功**
/// （`spike-orig-online.md` §Q2(b)）——按 spec「id 冲突是硬错误」执行，已登记已知差异。
fn add_vehicle_xy(params: &Value, sim: &mut Simulator) -> String {
    let id = id_param(params);
    let type_id = match int_param(params, "vehicleTypeId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    if let Some(err) = add_precheck(sim, &id, type_id) {
        return err;
    }
    let (x, y, z) = match xy_param(params) {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::ADD, e),
    };
    let Some(landing) = landing_at_xy(&sim.net, x, y) else {
        return fail_with(prefix::ADD, coord_error(x, y, z));
    };
    add_vehicle_core(sim, &id, type_id, landing)
}

/// `moveSingleVehicle`（#21）：把车搬到 XY 反解出的落位并**冻结**（Q-B：`moved` 永不复位）。
///
/// 冻结不是「瞬移到某处继续开」：实测该车此后 `position/x/y/distance` 全不变、`speed` 保持原值
/// （不清零）、仍在 `getVehicleIdList`；后车会为它减速但**能被穿过**（软障碍，详见
/// `spike-orig-online.md` §Q3）。
fn move_single_vehicle(params: &Value, sim: &mut Simulator) -> String {
    let id = id_param(params);
    if !sim.vehicles.contains_key(&id) {
        return fail_with(prefix::MOVE, format_args!("车辆{id}不在路网中"));
    }
    let (x, y, z) = match xy_param(params) {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::MOVE, e),
    };
    let Some(landing) = landing_at_xy(&sim.net, x, y) else {
        return fail_with(prefix::MOVE, coord_error(x, y, z));
    };
    sim.move_vehicle_to(&id, landing);
    "移动车辆成功".to_string()
}

/// `moveMultipleVehicles`（#22）：逐车同 `moveSingleVehicle`；**校验全部 5 个列表**。
///
/// 原版长度校验漏检 `zList`（会 `IndexOutOfBoundsException`），本实现按意图校验全部 5 个列表
/// —— 工单 §4 #3 已登记的偏差，不复刻缺陷。
///
/// 逐车失败（车不在网 / 坐标不可落位）**不中断**：收集失败 id，最后统一报
/// `车辆[a, b]移动失败，可能车辆不在路网中或坐标不在路网上`（部分成功保留）。
fn move_multiple_vehicles(params: &Value, sim: &mut Simulator) -> String {
    let fail = |e: String| fail_with(prefix::MOVE, e);
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return fail(e),
    };
    let mut columns: [Vec<f64>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
    for (slot, key) in columns.iter_mut().zip(["xList", "yList", "zList", "angleList"]) {
        match number_list(params, key) {
            Ok(v) => *slot = v,
            Err(e) => return fail(e),
        }
    }
    let n = ids.len();
    if columns.iter().any(|c| c.len() != n) {
        return fail("车辆列表和坐标列表长度不一致".to_string());
    }
    let mut failed: Vec<&str> = Vec::new();
    for (i, id) in ids.iter().enumerate() {
        let Some(landing) = landing_at_xy(&sim.net, columns[0][i], columns[1][i]) else {
            failed.push(id.as_str());
            continue;
        };
        if !sim.move_vehicle_to(id, landing) {
            failed.push(id.as_str());
        }
    }
    if failed.is_empty() {
        "移动车辆成功".to_string()
    } else {
        fail(format!(
            "车辆[{}]移动失败，可能车辆不在路网中或坐标不在路网上",
            failed.join(", ")
        ))
    }
}

/// `removeVehicle`（#23）：从活动表移除，**不计入 arrived**、**不删**「曾出现」统计。
///
/// 源码依据 `ChangeVehicleState.removeVehicle`（`vehicleMap.remove`；`allVehicleMap` 是另一张表，
/// 不受影响）。三表语义分叉是这三个命令的核心契约，见共识 §4.6。
fn remove_vehicle(params: &Value, sim: &mut Simulator) -> String {
    let id = id_param(params);
    if sim.remove_vehicle(&id) {
        "移除车辆成功".to_string()
    } else {
        fail_with(prefix::REMOVE, format_args!("车辆{id}不在路网中"))
    }
}

// ---------------------------------------------------------------- 读取补充 8 条
//
// 源码依据：`VehicleValueRetrieval` 的 `getDepartedVehicleIdList` / `getArrivedVehicleIdList` /
// `getAllVehiclesStatistics` / `getSingleVehicleDistanceToLane{Left,Right,Center}` /
// `getSingleVehicleForwardPathPoints`。返回形态分四类（**不可混用**）：
// JSON（多车属性 / 统计）、Java `List` 文本（出发 / 驶离 / 前推点）、Float 文本（三个距离）。

/// 4 个统计属性名（`VehicleValueRetrieval.getAllVehiclesStatistics` 的 switch case 全集）。
///
/// 顺序即装配顺序；键序不影响 JSON 输出（`serde_json::Map` 默认按字母序）。
const VEHICLE_STAT_ATTRS: [&str; 4] = [
    "edgeTravelTime",
    "edgeEntranceTime",
    "edgeAverageSpeed",
    "edgeAverageAcceleration",
];

/// `getDepartedVehicleIdList`（#12）：**本步**出发的增量（`step()` 开头清表）。
///
/// 源码依据 `VehicleValueRetrieval.getDepartedVehicleIdList` 读 `departed` 表；外部
/// `addVehicle` 后**未 step** 即可见（实测 `spike §Q1(c)`：`departed=[1_10_1, EXT_A]`）。
fn get_departed_vehicle_id_list(sim: &Simulator) -> String {
    java_list(&sim.departed_tick)
}

/// `getArrivedVehicleIdList`（#13）：**本步**驶出路网的增量。
///
/// 只有「终点边走到头且无下一连接」才入表（`update_vehicles` 的 `next_hop == None` 分支）；
/// `removeVehicle` 移除的车**不在**此表（共识 §4.6 / research §2.12）。
fn get_arrived_vehicle_id_list(sim: &Simulator) -> String {
    java_list(&sim.arrived_tick)
}

/// `getAllVehiclesStatistics`（#14）：`{id: {attr: {edge: value}}}`，覆盖**曾出现过**的全部车辆。
///
/// 三个口径（共识 §1.5 + research §2.14）：
/// 1. 只有 4 个属性，未知键报 `未知车辆统计参数请求: {a}`；`attributes` 非列表报
///    `attributes不是列表类型`；**空列表 ⇒ 每车空 map**（不是全量）；
/// 2. 值都是「该车在该边上的**全生命周期**均值/记录值」，**没有 60 s 聚合窗口**；
/// 3. **缺键 ≠ 0**：`edgeEntranceTime` / `edgeTravelTime` 在没有记录时**该边不出现在 map 里**
///    —— 外部 `addVehicle` 的车就是这种形态（实测 `edgeEntranceTime: {}` 而
///    `edgeAverageSpeed: {"4": …}`，`spike §Q1(b)`）；「边条目存在但值是 `None`」与
///    「压根没有这条边的条目」在输出上等价（都是缺键），因此序列化按 `Option` 过滤。
fn get_all_vehicles_statistics(params: &Value, sim: &Simulator) -> String {
    let names = match string_list(params, "attributes") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET_STATS, e),
    };
    if let Some(bad) = names.iter().find(|n| !VEHICLE_STAT_ATTRS.contains(&n.as_str())) {
        return fail_with(prefix::GET_STATS, format_args!("未知车辆统计参数请求: {bad}"));
    }
    let mut out = Map::new();
    for (id, stats) in &sim.veh_stats {
        let mut per_car = Map::new();
        for key in VEHICLE_STAT_ATTRS {
            if !names.iter().any(|n| n == key) {
                continue;
            }
            let mut per_edge = Map::new();
            for (edge, e) in &stats.edges {
                let value = match key {
                    "edgeTravelTime" => e.travel_t,
                    "edgeEntranceTime" => e.entrance_t,
                    "edgeAverageSpeed" => e.average_speed(),
                    _ => e.average_acceleration(),
                };
                if let Some(value) = value {
                    per_edge.insert(edge.to_string(), num(value));
                }
            }
            per_car.insert(key.to_string(), Value::Object(per_edge));
        }
        out.insert(id.clone(), Value::Object(per_car));
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 三条「车辆到某车道边界线垂距」命令的**共用实现**（#15/#16/#17）。
///
/// 源码依据 `VehicleValueRetrieval.getSingleVehicleDistanceToLane{Left,Right,Center}` →
/// `Road.getLeft|Right|CenterSegmentPointsByPosition*` + `Road.distanceToLine`：
/// 分段位置用**本车**的纵向里程（不是目标车道上某辆车的坐标），三个口径互相独立
/// （research §2.15–§2.17 的三条连带含义）。
///
/// 三条语义：
/// 1. `laneId` 可以是**本路段任意车道**（不要求是本车道）；
/// 2. 连接器相位（`isTransfer`）返回 `-1.0`（换道中/路口内不适用）；
/// 3. 车道不在车辆当前路段 ⇒ `车辆所在路段{edge}中不存在车道{lane}`（**带边号**，
///    与 `setSingleVehicleTargetLane` 的 `车辆所在路段不存在车道{lane}`（不带边号）不同）。
fn vehicle_lane_distance(params: &Value, sim: &Simulator, boundary: LaneBoundary) -> String {
    let id = id_param(params);
    let Some(v) = sim.vehicles.get(&id) else {
        return fail_with(prefix::GET, format_args!("车辆{id}不在路网中"));
    };
    // 连接器相位先判：此时「当前路段」在协议口径上是上游边，垂距无定义
    if v.conn.is_some() {
        return java_float(-1.0);
    }
    let lane = match int_param(params, "laneId") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET, e),
    };
    let Some(road) = sim.net.roads.get(&v.edge) else {
        return fail_with(prefix::GET, format_args!("车辆所在路段{}中不存在车道{lane}", v.edge));
    };
    let (x, y) = v.x_y(&sim.net);
    match lane_boundary_distance(road, lane, v.pos, x, y, boundary) {
        Some(d) => java_float(d),
        None if !lane_exists(road, lane) => {
            fail_with(prefix::GET, format_args!("车辆所在路段{}中不存在车道{lane}", v.edge))
        }
        // 防御：车道存在但入参非有限（几何上游一律拒绝，这里不 panic）
        None => fail_with(prefix::GET, format_args!("车辆{id}不在车道上")),
    }
}

/// `getSingleVehicleForwardPathPoints`（#18）：车辆前方 `distance` 内**既有折线顶点**。
///
/// 源码依据 `Road.getSegment3DPointsByPositionInterval`（research §2.18）：只收「段起点 ≥
/// 车辆位置」的段起点顶点，**不按 distance 重采样、不跨路段、不含车辆自身**。
///
/// 校验顺序（工单验收 6 明示）：`distance <= 0` **先于**车辆存在性 —— 用不存在的 id +
/// `distance=0` 必须命中的是 `前瞻距离必须大于0`。
/// 连接器相位 ⇒ `[]`（不跨路段）；车的车道不在本路段 ⇒ `车辆{id}不在车道上`。
///
/// 返回 Java 嵌套 `ArrayList` 文本 `[[x, y, z], …]`（无引号、每值 4 位小数）。
fn get_single_vehicle_forward_path_points(params: &Value, sim: &Simulator) -> String {
    let distance = match num_param(params, "distance") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET, e),
    };
    if distance <= 0.0 {
        return fail_with(prefix::GET, "前瞻距离必须大于0");
    }
    let id = id_param(params);
    let Some(v) = sim.vehicles.get(&id) else {
        return fail_with(prefix::GET, format_args!("车辆{id}不在路网中"));
    };
    if v.conn.is_some() {
        return "[]".to_string();
    }
    let Some(road) = sim.net.roads.get(&v.edge) else {
        return fail_with(prefix::GET, format_args!("车辆{id}不在车道上"));
    };
    if road.lane(v.lane).is_none() {
        return fail_with(prefix::GET, format_args!("车辆{id}不在车道上"));
    }
    let points = forward_path_points(road, v.lane, v.pos, distance);
    let inner: Vec<String> = points
        .iter()
        .map(|p| java_list(&p.iter().map(|c| java_float(*c)).collect::<Vec<_>>()))
        .collect();
    java_list(&inner)
}

/// 车辆实体族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。**M1 的 23 条已全部认领**：T-103 的多车属性、
/// T-104 的 6 条写入、T-105 的 2 条目标车道、T-106 的 2 条路径、T-107 的 5 条增删摆位、
/// T-108 的 7 条读取补充（本票）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getMultipleVehiclesInfo" => Some(get_multiple_vehicles_info(params, sim)),
        "setSingleVehicleSpeed" => Some(set_single_vehicle_speed(params, sim)),
        "setMultipleVehiclesSpeed" => Some(set_multiple_vehicles_speed(params, sim)),
        "setSingleVehicleAcceleration" => Some(set_single_vehicle_acceleration(params, sim)),
        "setMultipleVehiclesAcceleration" => Some(set_multiple_vehicles_acceleration(params, sim)),
        "setSingleVehicleMaxSpeed" => Some(set_single_vehicle_max_speed(params, sim)),
        "setMultipleVehiclesMaxSpeed" => Some(set_multiple_vehicles_max_speed(params, sim)),
        "setSingleVehicleRoute" => Some(set_single_vehicle_route(params, sim)),
        "setMultipleVehiclesRoute" => Some(set_multiple_vehicles_route(params, sim)),
        "addVehicle" => Some(add_vehicle(params, sim)),
        "addVehicleXY" => Some(add_vehicle_xy(params, sim)),
        "moveSingleVehicle" => Some(move_single_vehicle(params, sim)),
        "moveMultipleVehicles" => Some(move_multiple_vehicles(params, sim)),
        "removeVehicle" => Some(remove_vehicle(params, sim)),
        "getDepartedVehicleIdList" => Some(get_departed_vehicle_id_list(sim)),
        "getArrivedVehicleIdList" => Some(get_arrived_vehicle_id_list(sim)),
        "getAllVehiclesStatistics" => Some(get_all_vehicles_statistics(params, sim)),
        "getSingleVehicleDistanceToLaneLeft" => {
            Some(vehicle_lane_distance(params, sim, LaneBoundary::Left))
        }
        "getSingleVehicleDistanceToLaneRight" => {
            Some(vehicle_lane_distance(params, sim, LaneBoundary::Right))
        }
        "getSingleVehicleDistanceToLaneCenter" => {
            Some(vehicle_lane_distance(params, sim, LaneBoundary::Center))
        }
        "getSingleVehicleForwardPathPoints" => {
            Some(get_single_vehicle_forward_path_points(params, sim))
        }
        "setSingleVehicleTargetLane" => Some(set_single_vehicle_target_lane(params, sim)),
        "setMultipleVehiclesTargetLane" => Some(set_multiple_vehicles_target_lane(params, sim)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::network::{CarInput, ConnKind, Connector, Road, VehicleType};
    use crate::sim::{Conn, LaneChange, VehicleParams};

    /// 合成路网：一条沿 +x 的直线路（`lanes` 条 3.5 m 车道）+ 一条投放需求源。
    /// 车型取 `VehicleType::default()`（id=3、家用小轿车、maxSpeed 33.33）。
    fn straight_net(edge: i32, len: f64, lanes: usize) -> Network {
        let mut net = Network::default();
        net.roads.insert(edge, Road {
            edge,
            length: len,
            lane_num: lanes,
            width: 3.5 * lanes as f64,
            points: vec![(0.0, 0.0), (len, 0.0)],
            lane_widths: vec![3.5; lanes],
            lane_numbers: (1..=lanes as i32).collect(),
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        });
        net.car_inputs.push(CarInput {
            road_no: edge,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.edge_order = vec![edge];
        net
    }

    /// 在 `sim` 里放一辆**取值完全可控**的车（不跑投放，便于逐字节断言）。
    fn put_vehicle(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64) -> Vehicle {
        let v = Vehicle {
            id: id.to_string(),
            edge,
            lane,
            pos,
            conn: None,
            conn_t0: 0.0,
            speed: 7.0,
            accel: 50.0,
            last_speed: 6.5,
            distance: 12.5,
            edge_enter_time: 0.0,
            route: vec![2, 3, 4],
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
            route_map: BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            // 测试用「直接摆车」等价自然车：不延迟加速（注入保持期见 TD-16）。
            inject_spawn_steps: 0,
            frozen: false,
        };
        sim.vehicles.insert(id.to_string(), v.clone());
        v
    }

    /// 装配一辆车的属性（`Strict` 口径，测试直用）。
    fn attrs(sim: &Simulator, v: &Vehicle, keys: &[&str]) -> Map<String, Value> {
        let names: Vec<String> = keys.iter().map(|s| s.to_string()).collect();
        vehicle_attrs(sim, v, &names, AttrMode::Strict).expect("已知键不应报错")
    }

    fn all_keys() -> Vec<String> {
        VEHICLE_ATTRS.iter().map(|s| s.to_string()).collect()
    }

    /// 验收 1：请求全部 22 个属性名 → 恰 22 键，且键集合 == 共识 §1.4 的名单。
    #[test]
    fn all_22_attributes_present() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        let m = attrs(&sim, &v, &VEHICLE_ATTRS);
        assert_eq!(m.len(), 22, "keys={:?}", m.keys().collect::<Vec<_>>());
        for key in VEHICLE_ATTRS {
            assert!(m.contains_key(key), "缺 {key}");
        }
        // Legacy 口径下「空请求 = 全量」也应是同一 22 项（收敛前 getAll 只有 14 项）
        let legacy = vehicle_attrs(&sim, &v, &[], AttrMode::Legacy).expect("Legacy 不报错");
        assert_eq!(legacy.len(), 22);
    }

    /// 验收 2：`isTransfer` 是**整数** 0/1（原版 `Integer`），不是 `true/false`。
    #[test]
    fn is_transfer_is_integer() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        let street = attrs(&sim, &v, &["isTransfer"]);
        assert_eq!(street["isTransfer"], Value::from(0), "路段相位");
        assert!(!street["isTransfer"].is_boolean(), "不得是 bool");
        v.conn = Some(Conn { from_edge: 1, from_lane: 2, to_edge: 2, to_lane: 2, len: 10.0 });
        v.pos = -4.0;
        let transfer = attrs(&sim, &v, &["isTransfer"]);
        assert_eq!(transfer["isTransfer"], Value::from(1), "连接器相位");
    }

    /// 验收 3（含 Falsify ①）：transfer 相位取**上游** edge/lane + 连接器进度（正数、∈(0,len)）；
    /// 反例：路段相位必须给自身 edge/lane/pos（防止把两套口径写死成一套）。
    #[test]
    fn transfer_edge_is_upstream() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 2, 3, 5.0);
        // 路段相位：自身
        let street = attrs(&sim, &v, &["edgeId", "laneId", "position"]);
        assert_eq!(street["edgeId"], Value::from(2));
        assert_eq!(street["laneId"], Value::from(3));
        assert_eq!(street["position"], Value::from(5.0));
        // 连接器相位：上游 edge1/lane2，pos = -4 + 10 = 6（∈ (0,10)）
        v.conn = Some(Conn { from_edge: 1, from_lane: 2, to_edge: 2, to_lane: 3, len: 10.0 });
        v.pos = -4.0;
        let transfer = attrs(&sim, &v, &["edgeId", "laneId", "position"]);
        assert_eq!(transfer["edgeId"], Value::from(1), "上游 edge");
        assert_eq!(transfer["laneId"], Value::from(2), "上游 lane");
        let pos = transfer["position"].as_f64().expect("数字");
        assert!(pos > 0.0 && pos < 10.0, "position 必须是连接器进度，实际 {pos}");
        assert_eq!(transfer["position"], Value::from(6.0));
    }

    /// 验收 4：`maxSpeed` 读**按车型共享的可变值**（写一车 ⇒ 同型全部车的属性一起变）。
    #[test]
    fn max_speed_reads_shared_type_value() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let a = put_vehicle(&mut sim, "a", 1, 1, 10.0);
        let b = put_vehicle(&mut sim, "b", 1, 2, 20.0);
        let base = attrs(&sim, &a, &["maxSpeed"])["maxSpeed"].as_f64().expect("数字");
        assert!((base - 33.33).abs() < 1e-9, "默认 = XML maxSpeed，实际 {base}");
        // 共享写入（T-104 的唯一写入口）：同型两辆车一起变
        // TD-25：`set_type_max_speed` 不再返回旧值，写前写后各读一次表来锁定语义
        assert_eq!(sim.type_max_speed(3), Some(base), "写前表值 = XML maxSpeed");
        sim.set_type_max_speed(3, 5.0);
        assert_eq!(sim.type_max_speed(3), Some(5.0), "写后表值 = 新值");
        for v in [&a, &b] {
            assert_eq!(attrs(&sim, v, &["maxSpeed"])["maxSpeed"], Value::from(5.0));
        }
        // 复原
        sim.set_type_max_speed(3, base);
        assert_eq!(sim.type_max_speed(3), Some(base), "复原后表值 = XML maxSpeed");
        assert_eq!(attrs(&sim, &a, &["maxSpeed"])["maxSpeed"], Value::from(base));
    }

    /// 验收 5：`routeEdgeId` 三情形（spike §Q7(a) 实测序列）+ `nextEdgeId == route[0]`。
    #[test]
    fn route_edge_id_vs_next_edge_id() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        // (a) 自然车：行程终点边 4，下一跳 2
        let natural = put_vehicle(&mut sim, "n", 1, 1, 10.0);
        let m = attrs(&sim, &natural, &["routeEdgeId", "nextEdgeId"]);
        assert_eq!(m["routeEdgeId"], Value::from(4));
        assert_eq!(m["nextEdgeId"], Value::from(2));

        // (b) route_map 命中当前边 → 取 map 值（不管 route 里的序列末边）
        let mut hit = natural.clone();
        hit.id = "h".to_string();
        hit.edge = 2;
        hit.route = vec![3, 4];
        hit.set_route_plan(BTreeMap::from([(2, 3)]));
        let m = attrs(&sim, &hit, &["routeEdgeId", "nextEdgeId"]);
        assert_eq!(m["routeEdgeId"], Value::from(3), "map 命中走 map 值");
        assert_eq!(m["nextEdgeId"], Value::from(3));

        // (c) map 未命中当前边 → 行程终点边（spike：edge1 上设 '2 3' 后 routeEdgeId 仍 4）
        let mut miss = natural.clone();
        miss.id = "m".to_string();
        miss.edge = 1;
        miss.route = vec![2, 3, 4];
        miss.set_route_plan(BTreeMap::from([(2, 3)]));
        assert_eq!(attrs(&sim, &miss, &["routeEdgeId"])["routeEdgeId"], Value::from(4));

        // (d) 路径已走完 → -1（spike：跨到 map 无 key 的边后为 −1）
        let mut done = natural.clone();
        done.id = "d".to_string();
        done.edge = 3;
        done.route = Vec::new();
        done.set_route_plan(BTreeMap::from([(2, 3)]));
        let m = attrs(&sim, &done, &["routeEdgeId", "nextEdgeId"]);
        assert_eq!(m["routeEdgeId"], Value::from(-1));
        assert_eq!(m["nextEdgeId"], Value::from(-1));
    }

    /// 验收 6 + Falsify ③：未知键在**新命令**报错、在**既有命令**静默忽略；空 `attributes` 给空 map。
    #[test]
    fn unknown_attribute_errors_on_new_command() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let v = put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        // 既有命令口径（Legacy）：静默忽略，不报错、不出现该键
        let legacy = vehicle_attrs(&sim, &v, &["foo".to_string()], AttrMode::Legacy)
            .expect("Legacy 不报错");
        assert!(legacy.is_empty(), "未知键静默忽略 → 空 map");
        // 新命令口径（Strict）：报内层消息
        let err = vehicle_attrs(&sim, &v, &["foo".to_string()], AttrMode::Strict).unwrap_err();
        assert_eq!(err, "未知车辆参数请求: foo");
        // 新命令整体串：前缀 + 内层（§1.0 的「前缀：内层消息」契约）
        let resp = dispatch(
            "getMultipleVehiclesInfo",
            &serde_json::json!({"vehicleIdList": ["v1"], "attributes": ["foo"]}),
            &mut sim,
        )
        .expect("本模块认领该命令");
        assert_eq!(resp, "获取车辆信息失败：未知车辆参数请求: foo");
        // 空 attributes → {"v1": {}}
        let resp = dispatch(
            "getMultipleVehiclesInfo",
            &serde_json::json!({"vehicleIdList": ["v1"], "attributes": []}),
            &mut sim,
        )
        .expect("本模块认领该命令");
        assert_eq!(resp, r#"{"v1":{}}"#);
    }

    /// 验收 6 补充：任一 id 不存在 ⇒ 整体失败（不返回部分结果），串形 `车辆[a, b]不在路网中`。
    #[test]
    fn get_multiple_vehicles_info_fails_whole_on_missing_id() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        let resp = dispatch(
            "getMultipleVehiclesInfo",
            &serde_json::json!({"vehicleIdList": ["v1", "NOPE"], "attributes": ["speed"]}),
            &mut sim,
        )
        .expect("认领");
        assert_eq!(resp, "获取车辆信息失败：车辆[NOPE]不在路网中");
        // 类型错误面
        let resp = dispatch(
            "getMultipleVehiclesInfo",
            &serde_json::json!({"vehicleIdList": "v1", "attributes": []}),
            &mut sim,
        )
        .expect("认领");
        assert!(resp.ends_with("vehicleIdList不是列表类型"), "{resp}");
        let resp = dispatch(
            "getMultipleVehiclesInfo",
            &serde_json::json!({"vehicleIdList": [1], "attributes": []}),
            &mut sim,
        )
        .expect("认领");
        assert!(resp.ends_with("vehicleIdList中包含非字符串类型"), "{resp}");
        // 不认领的命令 → None（保持既有「请求失败：未实现 <func>」）。
        // 用一个**不存在**的命令名做锚：不随后续票的实现进度漂移。
        assert!(dispatch("noSuchVehicleCommand", &serde_json::json!({}), &mut sim).is_none());
    }

    /// 验收 7：既有 8 键子集（旧 14 项去掉 A 半 6 项）在**4 位小数可精确表示**的 fixture 上
    /// 逐字节等于收敛前的输出（期望串 = 旧实现的同值输出，键序 = serde_json 默认字母序）。
    #[test]
    fn legacy_attributes_unchanged_except_a_half() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        let legacy8 = [
            "speed", "lastSpeed", "acceleration", "xCoordinate", "yCoordinate",
            "length", "width", "distance",
        ];
        let m = vehicle_attrs(&sim, &v, &legacy8.map(|s| s.to_string()), AttrMode::Legacy)
            .expect("Legacy 不报错");
        let got = serde_json::to_string(&Value::Object(m)).expect("序列化");
        // 车在 (12.5, −1.75)：路段沿 +x、车道 1 中心 y = −1.75（3.5 m 车道）
        //
        // `acceleration` 自 T-110 起是**读取侧现算** `(speed − lastSpeed)/dt`
        // = (7.0 − 6.5)/0.1 = 5.0。本 fixture 的 `accel` 缓存字段是 50.0（与自己的
        // speed/lastSpeed 不自洽），旧断言锁的是那个缓存值；现按属性定义取 5.0。
        assert_eq!(
            got,
            r#"{"acceleration":5.0,"distance":12.5,"lastSpeed":6.5,"length":5.0,"speed":7.0,"width":1.8,"xCoordinate":12.5,"yCoordinate":-1.75}"#
        );
    }

    /// Falsify ② + ④：`acceleration` 走 `(speed − lastSpeed)/dt` **现算**，溢出时同样被钳制
    /// （不是 `null`）；钳制阈值落在 `9e14`（不钳）与 `9.3e14`（钳）之间。
    ///
    /// 阈值点与原版探针同源（`probe-orig.md` §TD-30 的 `1e14 / 9e14 / 9.3e14 / 1e15 / 1e18` 五行）：
    /// `Long.MAX_VALUE/1e4 = 9.223372036854776E14` ⇒ `9e14 < 阈值 < 9.3e14`。
    #[test]
    fn acceleration_overflow_is_clamped_not_null() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 5.0);
        sim.vehicles.get_mut("v").expect("车在网").speed = 1e308;
        sim.vehicles.get_mut("v").expect("车在网").last_speed = 30.0;
        // `(1e308 − 30.0)/0.1` 数学溢出成 +∞ —— 前提断言，防止将来 dt/speed 改动让本测试空转
        let raw = (1e308_f64 - 30.0) / 0.1;
        assert!(!raw.is_finite(), "前提：现算加速度本身溢出，实际 {raw}");
        let a = car_attrs(&sim, "v", &["acceleration"])["acceleration"].clone();
        assert!(a.is_number(), "溢出 acceleration 不得是 null：{a:?}");
        assert_eq!(a.as_f64().expect("数值"), 9.223_372_036_854_776e14);

        // 负向溢出（`(-1e308 − 30.0)/0.1 ⇒ -∞`）⇒ 负钳制值
        sim.vehicles.get_mut("v").expect("车在网").speed = -1e308;
        let a = car_attrs(&sim, "v", &["acceleration"])["acceleration"].clone();
        assert_eq!(a.as_f64().expect("数值"), -9.223_372_036_854_776e14, "负向钳制");

        // ---- 阈值边界（Falsify ④）：与探针实测同点 ----
        // 用 speed 直接观测 round4 的边界（acceleration 现算会被 dt 除法放大，改走 speed 更清晰）
        let mut v = sim.vehicles["v"].clone();
        for (raw, want, note) in [
            (1e14_f64, 1e14_f64, "1e14 不钳（探针同点：speed 未钳）"),
            (9e14_f64, 9e14_f64, "9e14 不钳（探针同点）"),
            (9.3e14_f64, 9.223_372_036_854_776e14_f64, "9.3e14 已钳（探针同点）"),
            (9.223_372_036_854_776e14_f64, 9.223_372_036_854_776e14_f64, "恰在阈值：不越界"),
            (-9e14_f64, -9e14_f64, "负侧 9e14 不钳"),
            (-9.3e14_f64, -9.223_372_036_854_776e14_f64, "负侧 9.3e14 已钳"),
        ] {
            v.speed = raw;
            sim.vehicles.insert("v".to_string(), v.clone());
            let got = attrs(&sim, &v, &["speed"])["speed"].as_f64().expect("数值");
            assert_eq!(got, want, "{note}: round4({raw})");
        }
    }

    /// 工单要求 3：4 位小数已无意义的**大数**（但仍在钳制阈值内）不得丢精度——
    /// 原值原样返回，不得被四舍五入或钳制改动。
    ///
    /// 分界说明（易误读，故写清）：钳制由**`Math.round` 的 long 域**决定，阈值是
    /// `Long.MAX_VALUE/1e4 ≈ 9.22e14`，**不是** `f64` 溢出点（`x*1e4 > 1.8e308`）。
    /// 因此 `1e300` 这类「有限但极大」的值**也会钳制**（原版探针 `1e300` 行亦如此），
    /// 保精度区间是 `|x| ≲ 9.22e14`。旧实现「非有限才放行」的口径在 `1e15…1e308` 区间
    /// 与原版不一致，正是 T-716 修正的部分。
    #[test]
    fn round4_large_finite_values_keep_precision() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        for raw in [1e7_f64, 1e10, 1e14, 9e14, -1e10, -9e14] {
            // 前提：落在钳制阈值以内，且 `x*1e4` 仍是有限数
            assert!((raw * 1e4).is_finite(), "前提：{raw}*1e4 应有限");
            assert!((raw * 1e4).abs() < 9.223_372_036_854_776e18, "前提：{raw} 应在阈值内");
            v.speed = raw;
            sim.vehicles.insert("v1".to_string(), v.clone());
            let got = attrs(&sim, &v, &["speed"])["speed"].as_f64().expect("数值");
            assert_eq!(got, raw, "round4({raw}) 应原值返回（4 位小数在此量级无意义）");
            assert!(got.is_finite(), "不得变成无穷/NaN");
        }
    }

    /// Falsify：**正常值不得被钳制逻辑误伤**——4 位四舍五入在常规量级上逐档成立，
    /// 且半值方向按 Java `Math.round`（`floor(x+0.5)`，**向 +∞**）而不是 Rust `f64::round`
    /// （远离零）。
    ///
    /// 期望值来源：Java 语义手算（`Interface/Utils.java:15-19`），不由本实现重算——
    /// 例如 `0.00035 ⇒ 3.5 ⇒ floor(4.0) ⇒ 0.0004`，而 `-0.00035 ⇒ -3.5 ⇒ floor(-3.0) ⇒ -0.0003`
    /// （若误用 `f64::round` 会得到 `-0.0004`，本测试即失败）。
    #[test]
    fn round4_regular_values_keep_four_decimals() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        // (输入, 期望) —— 期望全部手算自 Java `(double)Math.round(x*1e4)/1e4`
        let cases: [(f64, f64); 9] = [
            (5.0, 5.0),               // 整数原样
            (28.57, 28.57),           // 4 位内值原样（探针 §TD-30 E/M5 行）
            (33.33, 33.33),           // maxSpeed 常量
            (105.6409, 105.6409),     // 探针 M1 的 position
            (1.23456789, 1.2346),     // 第 5 位进位
            (-1.23456789, -1.2346),   // 负向同样被 round4 处理（不是被钳制）
            (0.00035, 0.0004),        // 半值向 +∞
            (-0.00035, -0.0003),      // 半值向 +∞（负侧向零靠）
            (0.0, 0.0),               // 零
        ];
        for (raw, want) in cases {
            v.speed = raw;
            sim.vehicles.insert("v1".to_string(), v.clone());
            let got = attrs(&sim, &v, &["speed"])["speed"].as_f64().expect("数值");
            assert_eq!(got, want, "round4({raw})");
        }
        // `-0.0` 归一成 `0.0`（Java 的 `0L / 1e4`），且 JSON 上不出现 `-0.0`
        v.speed = -0.0;
        sim.vehicles.insert("v1".to_string(), v.clone());
        let neg_zero = attrs(&sim, &v, &["speed"])["speed"].clone();
        assert_eq!(neg_zero.as_f64().expect("数值"), 0.0);
        assert_eq!(serde_json::to_string(&neg_zero).expect("序列化"), "0.0", "-0.0 应归一");
    }

    /// TD-30 复刻：溢出值走原版 `Utils.roundDouble` 的 `Math.round` 钳制，**不是 `null`**。
    ///
    /// 反编译依据 `Interface/Utils.java:15-19`（`(double)Math.round(value * 1e4) / 1e4`）：
    /// `Math.round(±∞) = ±Long.MAX_VALUE` ⇒ `9223372036854775807 / 1e4` = **`±9.223372036854776E14`**。
    /// 原版在线探针实测同一值（`.scratch/td-burndown/evidence/probe-orig.md` §TD-30）。
    #[test]
    fn round4_clamps_overflow_like_java_math_round() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 12.5);
        for (raw, want) in [
            (1e308_f64, 9.223_372_036_854_776e14_f64),
            (-1e308_f64, -9.223_372_036_854_776e14_f64),
            (f64::INFINITY, 9.223_372_036_854_776e14_f64),
            (f64::NEG_INFINITY, -9.223_372_036_854_776e14_f64),
            // `Math.round(NaN)` 的 Java 规范值是 0；探针未构造出可达 NaN 路径
            // （probe-orig.md §TD-30 末条），此处按 Java 规格锁定
            (f64::NAN, 0.0_f64),
        ] {
            v.speed = raw;
            sim.vehicles.insert("v1".to_string(), v.clone());
            let got = attrs(&sim, &v, &["speed"])["speed"].clone();
            assert!(got.is_number(), "speed={raw} 不得落 null，实际 {got:?}");
            assert_eq!(got.as_f64().expect("数值"), want, "speed={raw} 的 4 位钳制值");
        }
    }

    /// Falsify：`round4` 只作用于**序列化值**——属性被四舍五入，源字段保持原值
    /// （否则 `traj_diag` 的 CSV 会漂、默认轨迹不再逐字节相同）。
    #[test]
    fn round4_applies_to_protocol_values_only() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 12.3456789);
        v.speed = 1.23456789;
        sim.vehicles.insert("v1".to_string(), v.clone());
        let m = attrs(&sim, &v, &["speed", "position"]);
        assert_eq!(m["speed"], Value::from(1.2346), "4 位四舍五入");
        assert_eq!(m["position"], Value::from(12.3457));
        // 源字段未被改写
        assert_eq!(sim.vehicles["v1"].speed, 1.23456789);
        assert_eq!(sim.vehicles["v1"].pos, 12.3456789);
    }

    /// Falsify：`zCoordinate` 恒 0.0、`targetLaneIdList` 恒 JSON 空数组（假设 A2 已被 spike 验证）、
    /// `angle` 取所在段方位角（沿 +x ⇒ 0°）。
    #[test]
    fn constant_and_derived_attributes() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let v = put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        let m = attrs(&sim, &v, &["zCoordinate", "targetLaneIdList", "angle", "vehicleType",
                                   "lateralOffset", "maxAccel", "maxDecel"]);
        assert_eq!(m["zCoordinate"], Value::from(0.0));
        assert_eq!(m["targetLaneIdList"], serde_json::json!([]));
        assert_eq!(m["angle"], Value::from(0.0), "沿 +x");
        assert_eq!(m["vehicleType"], Value::from("家用小轿车"));
        assert_eq!(m["lateralOffset"], Value::from(0.0));
        assert_eq!(m["maxAccel"], Value::from(7.0));
        assert_eq!(m["maxDecel"], Value::from(9.0));
        // 换道中：横向偏移取 change.offset
        let mut changing = v.clone();
        changing.change = Some(LaneChange { target: 2, exec_time: 0.2, offset: 1.23456789 });
        assert_eq!(attrs(&sim, &changing, &["lateralOffset"])["lateralOffset"], Value::from(1.2346));
    }

    /// 连接器走廊/下游边不存在的稳健性：`angle` 对未知边不得 panic（返回 0）。
    #[test]
    fn segment_angle_handles_unknown_edge() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 99, 1, 10.0);
        v.edge = 99;
        assert_eq!(attrs(&sim, &v, &["angle"])["angle"], Value::from(0.0));
        // 连接器引用不存在的下游边时构造 Conn 也不得 panic（angle 走 edge=99 → 0）
        v.conn = Some(Conn { from_edge: 1, from_lane: 1, to_edge: 99, to_lane: 1, len: 5.0 });
        v.pos = -1.0;
        let m = attrs(&sim, &v, &["angle", "edgeId", "isTransfer"]);
        assert_eq!(m["edgeId"], Value::from(1));
        assert_eq!(m["isTransfer"], Value::from(1));
        assert_eq!(m["angle"], Value::from(0.0));
    }

    // ============ T-104 写入 6 条（speed / acceleration / maxSpeed × 单/多）============
    //
    // 期望值来源：共识 §1.1 #1–#6 的串文案 + `spike-orig-online.md` §Q4（多车命令实测）
    // 与 §Q6（maxSpeed 共享/VSL 两段）。

    /// 只建一条路（无需求源），供需要多条路的 fixture 复用。
    fn road_only(edge: i32, len: f64, lanes: usize) -> Road {
        Road {
            edge,
            length: len,
            lane_num: lanes,
            width: 3.5 * lanes as f64,
            points: vec![(0.0, 0.0), (len, 0.0)],
            lane_widths: vec![3.5; lanes],
            lane_numbers: (1..=lanes as i32).collect(),
            // `lane_change_decisions` 需要 `road.lane(no)` 存在才会评估换道
            lanes: (1..=lanes as i32)
                .map(|no| crate::network::LaneInfo {
                    no,
                    width: 3.5,
                    speed: 30.0,
                    acceleration: false,
                    solid_left: Vec::new(),
                    solid_right: Vec::new(),
                })
                .collect(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// 「紧贴前车 + 需要强制换道」的热 fixture：2 车道，只有 lane1 能直达 edge2。
    /// 于是 lane2 上的车若无受控标记，必然 `mandatory = true` 且被前车压到近 0 速。
    fn hot_sim(with_leader: bool) -> (Simulator, Vec<String>) {
        let mut net = Network::default();
        net.roads.insert(1, road_only(1, 100.0, 2));
        net.roads.insert(2, road_only(2, 300.0, 1));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 10.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        let mut sim = Simulator::new(net, 0.1);
        let mut ids = Vec::new();
        if with_leader {
            ids.push(put_vehicle(&mut sim, "lead", 1, 2, 98.0).id);
        }
        let mut subject = put_vehicle(&mut sim, "subj", 1, 2, 93.0);
        subject.route = vec![2];
        sim.vehicles.insert(subject.id.clone(), subject.clone());
        ids.push(subject.id);
        (sim, ids)
    }

    /// 合流热 fixture：lane1/lane2 都汇入 edge2 lane1（构成 merge point），
    /// 于是 `zipper_constraints` 会把两车道近末端的车排成一队。
    fn merge_sim() -> Simulator {
        let mut net = Network::default();
        net.roads.insert(1, road_only(1, 100.0, 2));
        net.roads.insert(2, road_only(2, 300.0, 1));
        for lane in [1, 2] {
            net.connectors.push(Connector {
                from_edge: 1,
                from_lane: lane,
                to_edge: 2,
                to_lane: 1,
                node_id: 1,
                speed: 20.0,
                length: 10.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        // 另一条进口上的前车（合流队列里排在前面），本车道没有前车
        put_vehicle(&mut sim, "pred", 1, 2, 96.0);
        let mut subj = put_vehicle(&mut sim, "subj", 1, 1, 95.0);
        subj.route = vec![2];
        sim.vehicles.insert(subj.id.clone(), subj);
        sim
    }

    /// 验收 1：单车速度只影响**下一个物理步**；`inject_next_speed` 是唯一的中间态锚。
    #[test]
    fn set_single_vehicle_speed_one_step_semantics() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let v = put_vehicle(&mut sim, "v1", 1, 1, 10.0); // speed = 7.0
        let resp = dispatch("setSingleVehicleSpeed", &serde_json::json!({"vehicleId": "v1", "speed": 12.0}), &mut sim)
            .expect("本模块认领");
        assert_eq!(resp, "设置车辆速度成功");
        assert_eq!(sim.vehicles["v1"].inject_next_speed, Some(12.0), "只写中间态");
        assert_eq!(sim.vehicles["v1"].speed, v.speed, "命令本身不改当前速度");
        sim.step();
        assert_eq!(sim.vehicles["v1"].speed, 12.0, "下一步 = 注入值");
        assert_eq!(sim.vehicles["v1"].inject_next_speed, None, "应用后清空");
        sim.step();
        assert!(sim.vehicles["v1"].speed > 12.0, "第二步恢复跟驰/自由流（加速）");
    }

    /// 验收 2：不存在的 id → 失败串；负速度**接受**，`max(0, ·)` 由内核施加。
    #[test]
    fn set_single_vehicle_speed_rejects_unknown_id_and_clamps_at_application() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        let resp = dispatch("setSingleVehicleSpeed", &serde_json::json!({"vehicleId": "NOPE", "speed": 5.0}), &mut sim)
            .expect("认领");
        assert_eq!(resp, "设置车辆速度失败：车辆NOPE不在路网中");
        // 负速度：原版无范围校验 ⇒ 成功；应用时 max(0, ·)
        let resp = dispatch("setSingleVehicleSpeed", &serde_json::json!({"vehicleId": "v1", "speed": -3.0}), &mut sim)
            .expect("认领");
        assert_eq!(resp, "设置车辆速度成功");
        assert_eq!(sim.vehicles["v1"].inject_next_speed, Some(-3.0), "写的是原值（不夹 maxSpeed）");
        sim.step();
        assert_eq!(sim.vehicles["v1"].speed, 0.0, "应用时 max(0, ·)");
    }

    /// 验收 3 + Falsify ①③：多车 speed 的校验顺序、空列表失败、坏 id **只列失败者**、
    /// 部分成功**不回滚**。
    #[test]
    fn set_multiple_vehicles_speed_validation_and_no_rollback() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        put_vehicle(&mut sim, "a", 1, 1, 10.0);
        put_vehicle(&mut sim, "b", 1, 2, 20.0);
        let call = |sim: &mut Simulator, p: serde_json::Value| {
            dispatch("setMultipleVehiclesSpeed", &p, sim).expect("认领")
        };
        // 空列表 / 长度不等 → 「长度不一致或为空」
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": [], "speedList": []})),
                   "设置车辆速度失败：车辆ID列表和速度列表长度不一致或为空");
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": ["a", "b"], "speedList": [1.0]})),
                   "设置车辆速度失败：车辆ID列表和速度列表长度不一致或为空");
        // 类型错误面
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": "a", "speedList": [1.0]})),
                   "设置车辆速度失败：vehicleIdList不是列表类型");
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": [1], "speedList": [1.0]})),
                   "设置车辆速度失败：vehicleIdList中包含非字符串类型");
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": ["a"], "speedList": "1"})),
                   "设置车辆速度失败：speedList不是列表类型");
        assert_eq!(call(&mut sim, serde_json::json!({"vehicleIdList": ["a"], "speedList": ["1"]})),
                   "设置车辆速度失败：speedList中包含非数字类型");
        // 坏 id：错误串只列失败者；同批存在的车**已生效且不回滚**
        let resp = call(&mut sim, serde_json::json!({"vehicleIdList": ["a", "NOPE"], "speedList": [3.0, 4.0]}));
        assert_eq!(resp, "设置车辆速度失败：车辆[NOPE]不在路网中");
        assert_eq!(sim.vehicles["a"].inject_next_speed, Some(3.0), "不回滚：a 已生效");
        assert_eq!(sim.vehicles["b"].inject_next_speed, None, "未参与的车不受影响");
        // 全成功
        let resp = call(&mut sim, serde_json::json!({"vehicleIdList": ["a", "b"], "speedList": [5.0, 6.0]}));
        assert_eq!(resp, "设置车辆速度成功");
        assert_eq!(sim.vehicles["a"].inject_next_speed, Some(5.0));
        assert_eq!(sim.vehicles["b"].inject_next_speed, Some(6.0));
    }

    /// 验收 4：单车加速度 `max(0, speed + a·dt)`，同样只影响一步。
    #[test]
    fn set_single_vehicle_acceleration_adds_a_dt() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let mut v = put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        v.speed = 10.0;
        sim.vehicles.insert("v1".to_string(), v);
        let resp = dispatch(
            "setSingleVehicleAcceleration",
            &serde_json::json!({"vehicleId": "v1", "acceleration": 1.0}),
            &mut sim,
        )
        .expect("认领");
        assert_eq!(resp, "设置车辆加速度成功");
        assert!((sim.vehicles["v1"].inject_next_speed.expect("已注入") - 10.1).abs() < 1e-9);
        sim.step();
        assert!((sim.vehicles["v1"].speed - 10.1).abs() < 1e-9, "speed={}", sim.vehicles["v1"].speed);
        assert_eq!(sim.vehicles["v1"].inject_next_speed, None, "只影响一步");
        // 不存在的车
        assert_eq!(
            dispatch("setSingleVehicleAcceleration", &serde_json::json!({"vehicleId": "NOPE", "acceleration": 1.0}), &mut sim).expect("认领"),
            "设置车辆加速度失败：车辆NOPE不在路网中");
    }

    /// 验收 5：`maxSpeed` 写共享表（同型车一起变、即时生效）；多车版**空列表成功**、
    /// 长度不等串**不带「或为空」**。
    #[test]
    fn set_single_vehicle_max_speed_is_shared() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let a = put_vehicle(&mut sim, "a", 1, 1, 10.0);
        let b = put_vehicle(&mut sim, "b", 1, 2, 20.0);
        let resp = dispatch("setSingleVehicleMaxSpeed", &serde_json::json!({"vehicleId": "a", "maxSpeed": 5.0}), &mut sim)
            .expect("认领");
        assert_eq!(resp, "设置车辆最大速度成功");
        assert_eq!(sim.type_max_speed(3), Some(5.0), "锚共享表");
        // 即时生效：不等下一步，同型另一辆车的属性一起变
        for v in [&a, &b] {
            assert_eq!(attrs(&sim, v, &["maxSpeed"])["maxSpeed"], Value::from(5.0));
        }
        // 多车版：空列表 → 成功；长度不等 → 不带「或为空」
        assert_eq!(
            dispatch("setMultipleVehiclesMaxSpeed", &serde_json::json!({"vehicleIdList": [], "maxSpeedList": []}), &mut sim).expect("认领"),
            "设置车辆最大速度成功");
        assert_eq!(
            dispatch("setMultipleVehiclesMaxSpeed", &serde_json::json!({"vehicleIds": [], "vehicleIdList": ["a"], "maxSpeedList": [1.0, 2.0]}), &mut sim).expect("认领"),
            "设置车辆最大速度失败：车辆ID列表和最大速度列表长度不一致");
        // 坏 id：只列失败者，成功的已写入
        assert_eq!(
            dispatch("setMultipleVehiclesMaxSpeed", &serde_json::json!({"vehicleIdList": ["a", "NOPE"], "maxSpeedList": [7.0, 8.0]}), &mut sim).expect("认领"),
            "设置车辆最大速度失败：车辆[NOPE]不在路网中");
        assert_eq!(sim.type_max_speed(3), Some(7.0));
        // 不存在的车（单车）
        assert_eq!(
            dispatch("setSingleVehicleMaxSpeed", &serde_json::json!({"vehicleId": "NOPE", "maxSpeed": 5.0}), &mut sim).expect("认领"),
            "设置车辆最大速度失败：车辆NOPE不在路网中");
    }

    /// Falsify ①：**空列表三条命令语义各不同**（实测 §9.1），逐条锁定。
    #[test]
    fn empty_list_semantics_differ_per_command() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        let empty = serde_json::json!({"vehicleIdList": [], "speedList": [],
                                       "accelerationList": [], "maxSpeedList": []});
        assert_eq!(
            dispatch("setMultipleVehiclesSpeed", &empty, &mut sim).expect("认领"),
            "设置车辆速度失败：车辆ID列表和速度列表长度不一致或为空");
        assert_eq!(
            dispatch("setMultipleVehiclesAcceleration", &empty, &mut sim).expect("认领"),
            "设置车辆加速度失败：车辆ID列表和加速度列表长度不一致或为空");
        assert_eq!(
            dispatch("setMultipleVehiclesMaxSpeed", &empty, &mut sim).expect("认领"),
            "设置车辆最大速度成功");
    }

    /// 验收 7a：受控车不产生换道决策（原版 `mainLaneChange` 的 `if (isControlled) continue`）。
    /// 同一 fixture：不控制 → 强制换道分支被评估（`lc_try_mand` 增），控制 → 完全不评估。
    #[test]
    fn controlled_vehicle_skips_lane_change_decisions() {
        let run = |controlled: bool| {
            let (mut sim, _) = hot_sim(false);
            if controlled {
                sim.vehicles.get_mut("subj").expect("车在网").set_inject_speed(30.0);
            }
            sim.step();
            (sim.stats.lc_try_mand, sim.vehicles["subj"].mandatory)
        };
        let (mand_uncontrolled, flag_uncontrolled) = run(false);
        assert!(mand_uncontrolled > 0, "热 fixture 应让非受控车进入强制换道分支");
        assert!(flag_uncontrolled, "非受控车应被置 mandatory");
        let (mand_controlled, flag_controlled) = run(true);
        assert_eq!(mand_controlled, 0, "受控车不进入换道决策");
        assert!(!flag_controlled, "受控车 mandatory 保持 false");
    }

    /// 验收 7b：受控车同时跳过跟驰与合流约束（合流队列里前方 1 m 有跨车道前车）。
    #[test]
    fn controlled_vehicle_skips_zip_and_following() {
        let run = |controlled: bool| {
            let mut sim = merge_sim();
            if controlled {
                sim.vehicles.get_mut("subj").expect("车在网").set_inject_speed(30.0);
            }
            sim.step();
            (sim.vehicles["subj"].speed, sim.stats.zip_slow)
        };
        let (speed_uncontrolled, zip_uncontrolled) = run(false);
        // 本 fixture 实测：非受控车被压到 ~6.2 m/s（远低于注入的 30），且计一次 zip_slow
        assert!(speed_uncontrolled < 10.0, "非受控车应被合流/跟驰压住，实际 {speed_uncontrolled}");
        assert_eq!(zip_uncontrolled, 1, "非受控车应被计一次 zip_slow");
        let (speed_controlled, zip_controlled) = run(true);
        assert_eq!(speed_controlled, 30.0, "受控车速度 = 注入值（跳过跟驰/合流）");
        assert_eq!(zip_controlled, 0, "受控车不接收合流约束");
    }

    /// Falsify ④：`NaN`/`±∞` 一律拒绝（`serde_json` 把它们落成 `null`）；负值与极大有限值
    /// **接受**（原版无范围校验）——两个方向都锁死。
    #[test]
    fn write_commands_reject_non_finite_values() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        put_vehicle(&mut sim, "v1", 1, 1, 10.0);
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let resp = dispatch("setSingleVehicleSpeed", &serde_json::json!({"vehicleId": "v1", "speed": bad}), &mut sim)
                .expect("认领");
            assert_eq!(resp, "设置车辆速度失败：speed不是数字类型", "bad={bad}");
        }
        assert_eq!(sim.vehicles["v1"].inject_next_speed, None, "拒绝时不写中间态");
        // 极大有限值：接受（会算出 1e307 m/s，车一步飞出网，属调用方责任）
        let resp = dispatch("setSingleVehicleAcceleration",
                            &serde_json::json!({"vehicleId": "v1", "acceleration": 1e308}), &mut sim).expect("认领");
        assert_eq!(resp, "设置车辆加速度成功");
        let injected = sim.vehicles["v1"].inject_next_speed.expect("已注入");
        assert!(injected.is_finite() && injected > 1e306, "injected={injected}");
        // 负的 maxSpeed：接受（原版不校验），写进共享表
        let resp = dispatch("setSingleVehicleMaxSpeed",
                            &serde_json::json!({"vehicleId": "v1", "maxSpeed": -5.0}), &mut sim).expect("认领");
        assert_eq!(resp, "设置车辆最大速度成功");
        assert_eq!(sim.type_max_speed(3), Some(-5.0));
    }

    // ============ T-105 目标车道 2 条 ============

    /// 验收 1：单车目标车道只写字段（`final_target_lane`），**命令返回后车道不变**（不是瞬移）。
    /// 验收 3 的「逐条邻车道」在 `sim.rs` 的 `final_target_lane_hook_moves_one_neighbour_per_step`。
    #[test]
    fn set_single_vehicle_target_lane_writes_field_without_teleport() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 3), 0.1);
        put_vehicle(&mut sim, "v1", 1, 1, 50.0);
        let resp = dispatch("setSingleVehicleTargetLane",
                            &serde_json::json!({"vehicleId": "v1", "laneId": 2}), &mut sim).expect("认领");
        assert_eq!(resp, "设置车辆目标车道成功");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(2));
        assert_eq!(sim.vehicles["v1"].lane, 1, "命令不得瞬移");
        assert!(sim.vehicles["v1"].change.is_none(), "也不得在同一条命令里直接起换道");
        // `laneId` 允许 Gson 的 `.0` 尾巴（原版 `replaceAll("\\.0*$","")`）
        assert_eq!(dispatch("setSingleVehicleTargetLane",
                            &serde_json::json!({"vehicleId": "v1", "laneId": 3.0}), &mut sim).expect("认领"),
                   "设置车辆目标车道成功");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(3), "后写覆盖先写");
    }

    /// 验收 2 + Falsify ①/④：车道不在当前路段、车不存在、非数字车道号；
    /// 以及「先左后右」的后写覆盖。
    #[test]
    fn set_single_vehicle_target_lane_rejects_bad_lane_and_missing_id() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2), 0.1);
        put_vehicle(&mut sim, "v1", 1, 1, 50.0);
        // 本路段只有车道 1/2
        assert_eq!(
            dispatch("setSingleVehicleTargetLane", &serde_json::json!({"vehicleId": "v1", "laneId": 9}), &mut sim).expect("认领"),
            // 实测串**不带 edge 编号**（`spike-orig-online.md` §Q4 +
            // `runs/orig_cmds/setSingleVehicleTargetLane.json` 的 `bad_lane`；
            // 取实测优先于共识 §1.1 #9 的写法）
            "设置车辆目标车道失败：车辆所在路段不存在车道9");
        assert_eq!(
            dispatch("setSingleVehicleTargetLane", &serde_json::json!({"vehicleId": "NOPE", "laneId": 2}), &mut sim).expect("认领"),
            "设置车辆目标车道失败：车辆NOPE不在路网中");
        assert_eq!(
            dispatch("setSingleVehicleTargetLane", &serde_json::json!({"vehicleId": "v1", "laneId": "2"}), &mut sim).expect("认领"),
            "设置车辆目标车道失败：laneId不是数字类型");
        // 失败不得留下脏写入
        assert_eq!(sim.vehicles["v1"].final_target_lane, None);
        // 先左后右：后写覆盖（Falsify ④）
        assert_eq!(dispatch("setSingleVehicleTargetLane",
                            &serde_json::json!({"vehicleId": "v1", "laneId": 1}), &mut sim).expect("认领"),
                   "设置车辆目标车道成功");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(1));
        assert_eq!(dispatch("setSingleVehicleTargetLane",
                            &serde_json::json!({"vehicleId": "v1", "laneId": 2}), &mut sim).expect("认领"),
                   "设置车辆目标车道成功");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(2), "后写覆盖先写");
    }

    /// 验收 4：批量按**意图**实现并成功返回（有意偏差）——原版对任何 ≥1 个数字元素恒抛
    /// `class java.lang.Double cannot be cast to class java.lang.Integer`（spike §Q4(f)/§9.2 实测）。
    /// 依据：共识 §4.3 末段 + spec Out of Scope（复刻功能性为 0 的崩溃无收益）。
    #[test]
    fn set_multiple_vehicles_target_lane_implements_intent() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 3), 0.1);
        put_vehicle(&mut sim, "a", 1, 1, 20.0);
        put_vehicle(&mut sim, "b", 1, 2, 40.0);
        // 空列表：原版也成功
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": [], "laneIdList": []}), &mut sim).expect("认领"),
                   "设置车辆目标车道成功");
        // 正常：两车都写入
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": ["a", "b"], "laneIdList": [3, 1]}), &mut sim).expect("认领"),
                   "设置车辆目标车道成功");
        assert_eq!(sim.vehicles["a"].final_target_lane, Some(3));
        assert_eq!(sim.vehicles["b"].final_target_lane, Some(1));
        // 元素类型：错误串用原版的变量名 `targetLaneList`
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": ["a"], "laneIdList": ["2"]}), &mut sim).expect("认领"),
                   "设置车辆目标车道失败：targetLaneList中包含非数字类型");
        // 长度不等 / 坏 id / 坏车道
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": ["a"], "laneIdList": [2, 3]}), &mut sim).expect("认领"),
                   "设置车辆目标车道失败：车辆ID列表和目标车道列表长度不一致");
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": ["a", "NOPE"], "laneIdList": [2, 3]}), &mut sim).expect("认领"),
                   "设置车辆目标车道失败：车辆[NOPE]不在路网中");
        assert_eq!(dispatch("setMultipleVehiclesTargetLane",
                            &serde_json::json!({"vehicleIdList": ["a"], "laneIdList": [9]}), &mut sim).expect("认领"),
                   "设置车辆目标车道失败：车辆所在路段不存在车道9");
    }

    // ============ T-106 路径 2 条（`route_map` + 即时重算）============
    //
    // 期望值来源：`spike-orig-online.md` §Q7(b) 的逐条实测响应串（`n<2` token 成功、`"9 4"` 成功、
    // 只有 ≥2 token 且非整数才报 `For input string`）+ 工单 §6 验收条。
    // 断言全部走协议面（`dispatch` / `vehicle_attrs`），不碰内部实现表达式。

    /// 4 边直链（1→2→3→4，单车道，边与连接器都很短）——跨边时序的最小 fixture。
    fn chain4_net(len: f64, conn_len: f64) -> Network {
        let mut net = Network::default();
        for e in 1..=4 {
            net.roads.insert(e, road_only(e, len, 1));
        }
        for e in 1..=3 {
            net.connectors.push(Connector {
                from_edge: e,
                from_lane: 1,
                to_edge: e + 1,
                to_lane: 1,
                node_id: e,
                speed: 20.0,
                length: conn_len,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2, 3, 4];
        net
    }

    /// 读一个整数属性（走 `vehicle_attrs` 的 `Strict` 口径，即协议面口径）。
    fn attr_i(sim: &Simulator, id: &str, key: &str) -> i64 {
        let v = sim.vehicles.get(id).expect("车在网");
        attrs(sim, v, &[key])[key].as_i64().expect("整数属性")
    }

    /// 带**捷径**的 4 边网：`1→2→3→4` 之外再加一条 `1→3` 直达连接器。
    ///
    /// 用途：让「计划展开」与「自然链」在同一条边上给出**不同**结果，从而让断言对
    /// 「命令写完 map 却不做即时重算」这类等价突变敏感（chain4 上两者恰好相同，会假绿）。
    fn bypass_net(len: f64, conn_len: f64) -> Network {
        let mut net = chain4_net(len, conn_len);
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 3,
            to_lane: 1,
            node_id: 9,
            speed: 20.0,
            length: conn_len,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net
    }

    /// 验收 1：`"1 2 3 4"` → 成功串逐字 + `route_map == {1:2, 2:3, 3:4}` + 立即重算
    /// （`route == [2, 3, 4]`、`routeEdgeId == 2`、`nextEdgeId == route[0]`）。
    #[test]
    fn set_single_vehicle_route_writes_plan_and_refreshes_on_hit() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0); // 自然 route = [2,3,4]，行程终点边 4
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 4, "命令前 = 行程终点边");
        assert_eq!(attr_i(&sim, "v", "nextEdgeId"), 2);

        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "1 2 3 4"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(
            sim.vehicles["v"].route_map,
            BTreeMap::from([(1, 2), (2, 3), (3, 4)]),
            "route_map = 相邻边对表");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "重算后 route 锚住 route_map");
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 2, "命中当前边 ⇒ 新目标边");
        assert_eq!(attr_i(&sim, "v", "nextEdgeId"), 2, "重算后 nextEdgeId == route[0]");
    }

    /// 验收 1 的**灵敏度对照**：捷径网 + 计划 `"1 3"` ⇒ 即时重算必须给出 `[3, 4]`（`1→3` 直达 1 跳
    /// 胜过两跳，其后接自然续行 4），`routeEdgeId` 必须是计划目标 3（自然车是 4）。
    ///
    /// 这条专门杀「写了 `route_map` 但没调 `refresh_route`」的突变：在 i直链网上计划展开与自然链
    /// 恰好相同（都是 `[2,3,4]`），只靠上一条会假绿。
    #[test]
    fn set_single_vehicle_route_refresh_uses_plan_shortcut() {
        let mut sim = Simulator::new(bypass_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 2.0);
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 4, "命令前 = 自然行程终点边");
        assert_eq!(attr_i(&sim, "v", "nextEdgeId"), 2);
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "1 3"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(sim.vehicles["v"].route_map, BTreeMap::from([(1, 3)]));
        assert_eq!(sim.vehicles["v"].route, vec![3, 4], "走捷径 1→3（1 跳），其后接自然续行 4");
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 3, "命中当前边 ⇒ 计划目标边");
        assert_eq!(attr_i(&sim, "v", "nextEdgeId"), 3, "nextEdgeId == route[0]");
    }

    /// Falsify ①：`n < 2` token ⇒ **成功且完全 no-op**（`"abc"` / `""` / `" "` / `"4"` / `"2"`），    /// 已有计划不得被改写（spike §Q7(b)：原版此支不解析、不报错）。
    #[test]
    fn set_single_vehicle_route_no_ops_below_two_tokens() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0);
        // 先登记一个有效计划
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "1 2"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        let plan_before = sim.vehicles["v"].route_map.clone();
        let route_before = sim.vehicles["v"].route.clone();
        for text in ["abc", "", " ", "4", "2"] {
            assert_eq!(
                dispatch("setSingleVehicleRoute",
                         &serde_json::json!({"vehicleId": "v", "route": text}), &mut sim).expect("认领"),
                "设置车辆路径成功",
                "输入 {text:?} 必须成功（n<2 token 不解析、不报错）");
            assert_eq!(sim.vehicles["v"].route_map, plan_before, "输入 {text:?} 不得改计划");
            assert_eq!(sim.vehicles["v"].route, route_before, "输入 {text:?} 不得改路径");
        }
        // `route` 键缺失同属「0 token」支（不复刻原版缺键 NPE，与 T-104 的 `id_param` 同口径）
        assert_eq!(
            dispatch("setSingleVehicleRoute", &serde_json::json!({"vehicleId": "v"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
    }

    /// 探针实测（TD-20）：幽灵 id 时原版**先报车辆不存在**，与 token 数无关。
    ///
    /// 依据 `.scratch/td-burndown/evidence/probe-orig.md` §TD-20（4 组主例 + 2 条字符串形旁证）：
    /// 幽灵 id + `["abc"]` / `[]` **都**报 `设置车辆路径失败：车辆不存在的车XYZ不在路网中`，
    /// 真实 id + 同一组输入都报 `设置车辆路径成功`。原版顺序是
    /// `ChangeVehicleState.setVehicleRoute`：**先查车**（`vehicleDto == null ⇒ throw`）**后解析 route**。
    ///
    /// 本条锁定「查车先于分词」：0 / 1 token 走不到 `route_plan` 的 `Ok(None)` 成功支，
    /// 2 token 与非法 2 token 也不得先冒出解析错。
    #[test]
    fn set_single_vehicle_route_checks_vehicle_before_parsing() {
        // 用探针同一幽灵 id，便于与 evidence 逐字对照
        const GHOST: &str = "不存在的车XYZ";
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0);

        // —— 幽灵 id：0 token / 1 token / 2 token / 非法 2 token ⇒ 一律「不在路网中」——
        for text in ["", "abc", "1 2", "2.0 3"] {
            assert_eq!(
                dispatch("setSingleVehicleRoute",
                         &serde_json::json!({"vehicleId": GHOST, "route": text}), &mut sim).expect("认领"),
                format!("设置车辆路径失败：车辆{GHOST}不在路网中"),
                "幽灵 id + {text:?} 必须先报车辆不存在（原版：先查车、后解析，与 token 数无关）");
        }
        // 缺 `route` 键同属「0 token」：仍先报车辆不存在（旧实现在此支返回成功，是本票证伪的假设）
        assert_eq!(
            dispatch("setSingleVehicleRoute", &serde_json::json!({"vehicleId": GHOST}), &mut sim)
                .expect("认领"),
            format!("设置车辆路径失败：车辆{GHOST}不在路网中"),
            "幽灵 id + 缺 route 键 ⇒ 仍是车辆不存在");
        // 缺 `vehicleId` 键 / 空 id ⇒ `id_param` 给空串 ⇒ 同样落「不在路网中」
        // （原版此处 NPE，两侧不可比；本实现不复刻异常，见 `id_param` 文档与 T-104 口径）
        for params in [serde_json::json!({"route": ""}), serde_json::json!({"vehicleId": "", "route": ""})] {
            assert_eq!(
                dispatch("setSingleVehicleRoute", &params, &mut sim).expect("认领"),
                "设置车辆路径失败：车辆不在路网中",
                "空 id + 0 token ⇒ 先查车（{params}）");
        }
        assert!(sim.vehicles["v"].route_map.is_empty(), "被拒的调用不得留下脏计划");

        // —— 真实 id 对照组：顺序改动不得影响「车存在」后的语义 ——
        for text in ["", "abc"] {
            assert_eq!(
                dispatch("setSingleVehicleRoute",
                         &serde_json::json!({"vehicleId": "v", "route": text}), &mut sim).expect("认领"),
                "设置车辆路径成功",
                "真实 id + {text:?} ⇒ 仍是成功 no-op");
            assert!(sim.vehicles["v"].route_map.is_empty(), "n<2 token 不得写计划（{text:?}）");
        }
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "2.0 3"}), &mut sim).expect("认领"),
            "设置车辆路径失败：For input string: \"2.0\"",
            "真实 id + 非法 2 token ⇒ 仍报解析错（顺序改动不影响该支）");
        assert!(sim.vehicles["v"].route_map.is_empty(), "解析失败不得留下脏计划");
    }

    /// Falsify ②：`≥2 token` 且含非整数 ⇒ `设置车辆路径失败：For input string: "2.0"`
    /// （前缀逐字 + 内层照抄 Java `NumberFormatException`），且不写任何状态。
    #[test]
    fn set_single_vehicle_route_reports_java_parse_message() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0);
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "2.0 3"}), &mut sim).expect("认领"),
            "设置车辆路径失败：For input string: \"2.0\"");
        assert!(sim.vehicles["v"].route_map.is_empty(), "解析失败不得留下脏计划");
        // 尾部空 token 被 Java `split(" ")` 吃掉 ⇒ 仍只有 1 个 token ⇒ 成功
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "2 "}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        // 工单验收 3：单元素路线（`"4"`）⇒ 成功且 `route_map` 为空
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "4"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert!(sim.vehicles["v"].route_map.is_empty(), "单元素路线 ⇒ route_map 为空");
        // 不存在的车（计划合法）⇒ 失败串
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "NO_SUCH", "route": "1 2"}), &mut sim).expect("认领"),
            "设置车辆路径失败：车辆NO_SUCH不在路网中");
    }

    /// Falsify ③：**不校验边是否存在** —— `"9 4"` 成功进表，但不命中当前边 ⇒ 路径与
    /// `routeEdgeId` 都不变（spike §Q7(b) 实测）。
    #[test]
    fn set_single_vehicle_route_accepts_unknown_edges_without_effect() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0);
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "9 4"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(sim.vehicles["v"].route_map, BTreeMap::from([(9, 4)]), "边号照抄进表");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "未命中当前边 ⇒ 路径不变");
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 4, "未命中 ⇒ 仍是行程终点边");
    }

    /// Falsify（T-709 ①）：`route_map` **有**当前边的 key 但目标边不存在（`"1 9"`）。
    ///
    /// 这是 `Planned(不存在的边)` 分支的协议面锚：原版不校验边存在性，字段照抄表值，
    /// `routeEdgeId` **原样输出 9**（不是 −1、也不是回落到自然终点边 4）。与上一条 Falsify
    /// 的区别是本条 **key 命中当前边**（`"9 4"` 是 key 不命中），走的是 `refresh_route` 的写字段
    /// 分支，因此必须观察「字段值被计划污染后协议如何出口」。`route` 不展开（目标不可达），
    /// 车照常沿自然链行驶 —— 计划不能让车提前消失。
    #[test]
    fn route_hit_with_unknown_target_echoes_the_planned_edge() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 10.0);
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "1 9"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(9), "字段 = 表里的目标边 9");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "目标不可达 ⇒ 路径保持自然链");
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 9, "协议原样输出该边号（不校验存在性）");
        assert_eq!(attr_i(&sim, "v", "nextEdgeId"), 2, "nextEdgeId 不受不可达计划影响");

        // 跨到 edge2：`route_map` 里没有 edge2 这条 ⇒ 计划耗尽（旧口径 Some(−1)）
        for _ in 0..400 {
            sim.step();
            let Some(cur) = sim.vehicles.get("v") else { break };
            if cur.edge == 2 {
                break;
            }
        }
        assert_eq!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Exhausted,
            "边 2 无 key ⇒ 计划耗尽，不是 Planned(9) 延续"
        );
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), -1, "耗尽 ⇒ 协议出口 −1");
    }

    /// 验收 2：**提前登记语义** —— 计划 `"3 4"` 在 edge1 上不生效（`route` 不变），
    /// 驶入 edge3 后才变成 `[4]`；跨过无 key 的 edge2 时 `routeEdgeId` 已是 −1（spike §Q7(a)）。
    #[test]
    fn route_plan_fires_only_after_entering_the_planned_edge() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        let mut v = put_vehicle(&mut sim, "v", 1, 1, 0.0);
        v.route = vec![2, 3, 4];
        sim.vehicles.insert("v".to_string(), v);
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "3 4"}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "尚未走到计划里的边 ⇒ 路径不变");
        assert_eq!(attr_i(&sim, "v", "routeEdgeId"), 4);

        let mut on_edge3: Option<(Vec<i32>, i64, i64)> = None;
        let mut on_edge2: Option<i64> = None;
        for _ in 0..400 {
            sim.step();
            let Some(cur) = sim.vehicles.get("v") else { break };
            match cur.edge {
                2 if on_edge2.is_none() => on_edge2 = Some(attr_i(&sim, "v", "routeEdgeId")),
                3 if on_edge3.is_none() => {
                    on_edge3 = Some((cur.route.clone(), attr_i(&sim, "v", "routeEdgeId"),
                                     attr_i(&sim, "v", "nextEdgeId")));
                }
                _ => {}
            }
        }
        assert_eq!(on_edge2, Some(-1), "edge2 不在计划里 ⇒ routeEdgeId = −1（实测同）");
        assert_eq!(
            on_edge3,
            Some((vec![4], 4, 4)),
            "驶入 edge3（计划命中）后才重算成 [4]，routeEdgeId/nextEdgeId 均为 4");
    }

    /// 验收 3/4：批量语义 —— 空列表成功、长度不等（**无「或为空」**）、元素类型、部分失败不回滚。
    #[test]
    fn set_multiple_vehicles_route_batch_semantics() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "a", 1, 1, 10.0);
        put_vehicle(&mut sim, "b", 1, 1, 30.0);
        // 空列表 ⇒ 成功（spike §Q7 修订：route 的空列表不算错）
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": [], "routeList": []}), &mut sim).expect("认领"),
            "设置车辆路径成功");
        // 全合法 ⇒ 两车 route_map 均写入并各按自身当前边重算
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": ["a", "b"], "routeList": ["1 2", "1 2"]}),
                     &mut sim).expect("认领"),
            "设置车辆路径成功");
        assert_eq!(sim.vehicles["a"].route_map, BTreeMap::from([(1, 2)]));
        assert_eq!(sim.vehicles["b"].route_map, BTreeMap::from([(1, 2)]));
        assert_eq!(sim.vehicles["a"].route, vec![2, 3, 4], "命中 edge1 ⇒ 2 之后接自然续行");
        assert_eq!(attr_i(&sim, "a", "routeEdgeId"), 2);
        // 长度不等：串里**没有**「或为空」（与 speed/accel 不同）
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": ["a"], "routeList": ["1 2", "2 3"]}),
                     &mut sim).expect("认领"),
            "设置车辆路径失败：车辆ID列表和路线列表长度不一致");
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": ["a"], "routeList": "1 2"}),
                     &mut sim).expect("认领"),
            "设置车辆路径失败：routeList不是列表类型");
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": ["a"], "routeList": [1, 2]}),
                     &mut sim).expect("认领"),
            "设置车辆路径失败：routeList中包含非字符串类型");
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": "a", "routeList": []}), &mut sim).expect("认领"),
            "设置车辆路径失败：vehicleIdList不是列表类型");
        // 部分失败不回滚：坏 id 只列进错误串，合法车照常写入
        assert_eq!(
            dispatch("setMultipleVehiclesRoute",
                     &serde_json::json!({"vehicleIdList": ["a", "NOPE"], "routeList": ["1 3", "1 2"]}),
                     &mut sim).expect("认领"),
            "设置车辆路径失败：车辆[NOPE]不在路网中");
        assert_eq!(sim.vehicles["a"].route_map, BTreeMap::from([(1, 3)]), "部分失败不回滚");
    }

    // ============ T-107 增删摆位 5 条（add / addXY / move×2 / remove）============
    //
    // 期望值来源：`spike-orig-online.md` §Q1（存活与字段）、§Q2（XY 判据）、§Q3（冻结细节）
    // + 共识 §1.3 #19–#23 的逐字串文案。断言走协议面（`dispatch` / `vehicle_attrs`）与
    // `Simulator` 的三张表（`departed_tick` / `arrived_tick` / `veh_stats`）。

    /// 给合成路网补一条「车型表」需求源：`vehicleTypeId` 的车型查表来自 `car_inputs[].vehicle_types`。
    /// `volume = 0` ⇒ 不产生任何自然车。
    fn with_vehicle_types(mut net: Network, road_no: i32) -> Network {
        net.car_inputs.push(CarInput {
            road_no,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net
    }

    /// 读取一辆在网车辆的若干属性（`Strict` 口径）。
    fn car_attrs(sim: &Simulator, id: &str, keys: &[&str]) -> Map<String, Value> {
        let v = sim.vehicles.get(id).expect("车在网");
        attrs(sim, v, keys)
    }

    /// 验收 1：`addVehicle` 进**活动表**、初速 = 车型 `normSpeed`、`lastSpeed/distance = 0`、
    /// 路径取当前路径（终点边加车时两者 `-1`）、入 `departed_tick`、且**参与动力学**。
    #[test]
    fn add_vehicle_places_car_in_active_table() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(60.0, 1.0), 1), 0.1);
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 42.5}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        assert!(sim.departed_tick.contains(&"EXT".to_string()), "入「本步出发」增量表");
        let m = car_attrs(&sim, "EXT",
                          &["edgeId", "laneId", "position", "speed", "lastSpeed", "distance",
                            "routeEdgeId", "nextEdgeId"]);
        assert_eq!(m["edgeId"], Value::from(1));
        assert_eq!(m["laneId"], Value::from(1));
        assert_eq!(m["position"], Value::from(42.5));
        // 初速 = 车型 normSpeed（16.67），**不是** safe_init_speed 的结果
        assert_eq!(m["speed"], Value::from(16.67), "初速 = normSpeed");
        assert_eq!(m["lastSpeed"], Value::from(0.0));
        assert_eq!(m["distance"], Value::from(0.0));
        assert_eq!(m["routeEdgeId"], Value::from(4), "取当前路径的行程终点边（T-103 口径）");
        assert_eq!(m["nextEdgeId"], Value::from(2));

        // 终点边加车 ⇒ 两者都是 -1（spike §Q1(b) 实测）
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "TAIL", "vehicleTypeId": 3,
                                         "edgeId": 4, "laneId": 1, "position": 10.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        let tail = car_attrs(&sim, "TAIL", &["routeEdgeId", "nextEdgeId"]);
        assert_eq!(tail["routeEdgeId"], Value::from(-1));
        assert_eq!(tail["nextEdgeId"], Value::from(-1));

        // 参与动力学：一步 ≈ 1.667 m（初速 16.67 m/s × 0.1 s）
        sim.step();
        let after = car_attrs(&sim, "EXT", &["position"])["position"].as_f64().expect("数字");
        assert!(after > 42.5 + 1.5 && after < 42.5 + 1.9, "一步应前进约 1.67 m，实际到 {after}");
    }

    /// 验收 2（Falsify ①）：校验**定序** —— 车型 → 重复 id → 边 → 车道。
    ///
    /// 每级都带上「后面几级的错误」，只有定序正确才会报出预期的那一条。
    #[test]
    fn add_vehicle_validation_order_is_type_id_edge_lane() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(60.0, 1.0), 1), 0.1);
        put_vehicle(&mut sim, "DUP", 1, 1, 5.0);
        // ① 车型错（同时 id 重复 + 边错 + 车道错）⇒ 只报车型
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "DUP", "vehicleTypeId": 9,
                                         "edgeId": 9, "laneId": 9, "position": 10.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：未识别车辆类型：9");
        // ② 车型对、id 重复（同时边错 + 车道错）⇒ 报重复 id
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "DUP", "vehicleTypeId": 3,
                                         "edgeId": 9, "laneId": 9, "position": 10.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：车辆DUP已存在于路网中");
        // ③ id 新、边错（同时车道错）⇒ 报边
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "NEW1", "vehicleTypeId": 3,
                                         "edgeId": 9, "laneId": 9, "position": 10.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：路段9不存在");
        // ④ 只剩车道错
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "NEW1", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 9, "position": 10.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：路段1的车道9不存在");
        // 失败不得留下半成品
        assert!(!sim.vehicles.contains_key("NEW1"));
        // ⑤ 全合法 ⇒ 成功；`position` **不校验范围**（负数 / 超长都接受）
        for pos in [-5.0, 0.0, 10_000.0] {
            let id = format!("OK{pos}");
            assert_eq!(
                dispatch("addVehicle",
                         &serde_json::json!({"vehicleId": id, "vehicleTypeId": 3,
                                             "edgeId": 1, "laneId": 1, "position": pos}),
                         &mut sim).expect("认领"),
                "添加车辆成功",
                "position={pos} 不校验范围");
        }
    }

    /// 验收 3（Falsify ⑤）：外部车**不写首边进入时刻**（`edgeEntranceTime` 缺键），
    /// 与自然投放车（`entrance_t == Some(..)`）形成对照（spike §Q1(b) 实测）。
    #[test]
    fn add_vehicle_does_not_write_edge_entrance_time() {
        let mut net = with_vehicle_types(chain4_net(60.0, 1.0), 1);
        if let Some(ci) = net.car_inputs.last_mut() {
            ci.volume = 40.0;
            ci.end_time = 20.0;
        }
        let mut sim = Simulator::new(net, 0.1);
        let natural = {
            let mut id = None;
            for _ in 0..40 {
                sim.step();
                if let Some(first) = sim.vehicles.keys().min().cloned() {
                    id = Some(first);
                    break;
                }
            }
            id.expect("volume=40 时 4 s 内必然投放出自然车")
        };
        let natural_edge = sim.vehicles[&natural].edge;
        assert!(
            sim.veh_stats[&natural].edges[&natural_edge].entrance_t.is_some(),
            "自然车写 `edgeEntranceTime`（对照基线）");

        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        assert!(sim.veh_stats.contains_key("EXT"), "「曾出现」统计出生即建");
        assert!(
            sim.veh_stats["EXT"].edges.values().all(|e| e.entrance_t.is_none()),
            "外部车不写 `edgeEntranceTime`（实测该车 `edgeEntranceTime: {{}}`）");
        // 走几步后仍然没有（速度采样会建边条目，但进入时刻一直是 None）
        for _ in 0..10 {
            sim.step();
        }
        assert!(
            sim.veh_stats["EXT"].edges.values().all(|e| e.entrance_t.is_none()),
            "走过之后 `edgeEntranceTime` 仍缺键");
        let e = &sim.veh_stats["EXT"].edges[&1];
        assert!(e.speed_n > 0, "但 `edgeAverageSpeed` 有采样（实测只有这一个属性）");
    }

    /// 两段**带间隙**的直路（edge1 x∈[0,100]、edge2 x∈[110,210]）+ 两条 10 m 连接器。
    ///
    /// 间隙 `x∈(100,110)` 只有连接器走廊覆盖 ⇒ 用来测 XY 反解的「连接器落位」分支；
    /// 车道横向中心 = 中心线 ±1.75（lane1 −1.75 / lane2 +1.75，见 `spike §Q2(c)` 实测）。
    fn gap_net() -> Network {
        let mut net = Network::default();
        let mut r1 = road_only(1, 100.0, 2);
        r1.points = vec![(0.0, 0.0), (100.0, 0.0)];
        let mut r2 = road_only(2, 100.0, 2);
        r2.points = vec![(110.0, 0.0), (210.0, 0.0)];
        net.roads.insert(1, r1);
        net.roads.insert(2, r2);
        for lane in [1, 2] {
            net.connectors.push(Connector {
                from_edge: 1,
                from_lane: lane,
                to_edge: 2,
                to_lane: lane,
                node_id: 1,
                speed: 20.0,
                length: 10.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2];
        with_vehicle_types(net, 1)
    }

    /// 验收 4（Falsify ②）：`addVehicleXY` 的几何判据 —— 车道带内落位、分界点归低号车道、
    /// 连接器走廊落 transfer 态、路网外报坐标错误。
    #[test]
    fn add_vehicle_xy_resolves_geometry() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        // 车道带内：y=+1.75 是 lane2 中心、x=50 是里程 50（几何：edge1 从 x=0 起）
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "A", "vehicleTypeId": 3,
                                         "x": 50.0, "y": 1.75, "z": 0.0, "angle": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        let a = car_attrs(&sim, "A", &["edgeId", "laneId", "position", "speed", "lastSpeed"]);
        assert_eq!(a["edgeId"], Value::from(1));
        assert_eq!(a["laneId"], Value::from(2), "y=+1.75 = lane2 中心");
        assert!((a["position"].as_f64().expect("数字") - 50.0).abs() < 1e-6, "pos = 几何投影");
        assert_eq!(a["speed"], Value::from(16.67), "与 addVehicle 同一内核");
        assert_eq!(a["lastSpeed"], Value::from(0.0));

        // 横向判据是**开区间**（严格小于半宽）：本 fixture 的两车道中心在 y=∓1.75（lane1 −1.75、
        // lane2 +1.75），因此 y=0 恰是两车道公共边界 ⇒ 不归属任何车道（原版实测同：
        // `spike §Q2(a)` 在横向距离恰为 1.75 m 处返回「不在路网上」）；偏离边界 0.1 m 即落到
        // 对应车道（低号 = 负 y 侧）。
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "B0", "vehicleTypeId": 3, "x": 20.0, "y": 0.0, "z": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：坐标[20.0,0.0,0.0]不在路网上",
            "公共边界点不归属任何车道");
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "B", "vehicleTypeId": 3, "x": 20.0, "y": -0.1, "z": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        assert_eq!(car_attrs(&sim, "B", &["laneId"])["laneId"], Value::from(1), "负 y 侧 = 低号车道");

        // 车道带外（y=5.0 距 lane2 中心 3.25 m > 半宽 1.75）⇒ 坐标错误
        let outside = dispatch("addVehicleXY",
                               &serde_json::json!({"vehicleId": "C", "vehicleTypeId": 3,
                                                   "x": 20.0, "y": 5.0, "z": 0.0}),
                               &mut sim).expect("认领");
        assert_eq!(outside, "添加车辆失败：坐标[20.0,5.0,0.0]不在路网上");

        // 连接器走廊（x=105 落在两段路的间隙里）⇒ transfer 落位：edge=下游、pos 为负、isTransfer=1
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "D", "vehicleTypeId": 3, "x": 105.0, "y": 1.75, "z": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        let d = car_attrs(&sim, "D", &["isTransfer", "position", "edgeId", "laneId"]);
        assert_eq!(d["isTransfer"], Value::from(1), "连接器相位");
        assert_eq!(d["edgeId"], Value::from(1), "协议口径记上游边");
        assert_eq!(d["laneId"], Value::from(2));
        let progress = d["position"].as_f64().expect("数字");
        assert!(progress > 0.0 && progress < 10.0, "position ∈ (0, len)，实际 {progress}");
        assert!((progress - 5.0).abs() < 1e-6, "走廊中点 ⇒ 进度 5，实际 {progress}");
        assert_eq!(sim.vehicles["D"].pos, -5.0, "内部 pos = progress - len（既有 transfer 口径）");

        // 路网外 ⇒ 坐标错误串（`z` 只进文案）。注：本 fixture 的路从原点起，故「路网外」
        // 取远点而不是 (0,0)——(0,0) 恰好落在 lane1 带内（原版路网整体在 (2600,1980) 附近，
        // 那里的 (0,0) 才是路网外；`spike §Q2(b)` 的实测也是那个语境）。
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "E", "vehicleTypeId": 3,
                                         "x": -500.0, "y": -500.0, "z": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：坐标[-500.0,-500.0,0.0]不在路网上");
        let far = dispatch("addVehicleXY",
                           &serde_json::json!({"vehicleId": "F", "vehicleTypeId": 3, "x": 3800.0, "y": 1991.0}),
                           &mut sim).expect("认领");
        assert_eq!(far, "添加车辆失败：坐标[3800.0,1991.0,0.0]不在路网上");
        // `z` / `angle` 不参与判定：同一个合法点带任意 z/angle 都成功
        for (z, angle) in [(-1.0, 0.0), (5.0, 0.0), (0.0, 90.0), (0.0, -90.0)] {
            let id = format!("Z{z}A{angle}");
            assert_eq!(
                dispatch("addVehicleXY",
                         &serde_json::json!({"vehicleId": id, "vehicleTypeId": 3,
                                             "x": 60.0, "y": 1.75, "z": z, "angle": angle}),
                         &mut sim).expect("认领"),
                "添加车辆成功",
                "z={z} angle={angle} 不参与判定");
            assert_eq!(car_attrs(&sim, &format!("Z{z}A{angle}"), &["zCoordinate"])["zCoordinate"],
                       Value::from(0.0), "zCoordinate 恒 0（不入状态）");
        }
        // 车型 / 重复 id 的校验与 addVehicle 同序
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "G", "vehicleTypeId": 99, "x": 50.0, "y": 1.75}),
                     &mut sim).expect("认领"),
            "添加车辆失败：未识别车辆类型：99");
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleId": "A", "vehicleTypeId": 3, "x": 50.0, "y": 1.75}),
                     &mut sim).expect("认领"),
            "添加车辆失败：车辆A已存在于路网中",
            "有意偏差：原版静默覆盖，本实现按 id 冲突报错");
    }

    /// 验收 5（Falsify ③）：`moveSingleVehicle` 冻结 —— 响应逐字、`frozen` 置位、
    /// 10 步后 `pos`/`x_y`/`speed` 全不变，且仍在活动表；无车时报串。
    #[test]
    fn move_single_vehicle_freezes_at_target() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        put_vehicle(&mut sim, "M", 1, 1, 20.0); // speed 7.0
        let before_speed = sim.vehicles["M"].speed;
        // 挪到 lane2 的 x=70（同一路段内换车道 + 换里程）
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "M", "x": 70.0, "y": 1.75, "z": 0.0, "angle": 0.0}),
                     &mut sim).expect("认领"),
            "移动车辆成功");
        let m = car_attrs(&sim, "M", &["position", "laneId", "speed", "distance"]);
        assert!((m["position"].as_f64().expect("数字") - 70.0).abs() < 1e-6);
        assert_eq!(m["laneId"], Value::from(2));
        assert!(sim.vehicles["M"].frozen, "`moved` 永不复位");
        assert_eq!(m["speed"], Value::from(before_speed), "speed 保持原值、不归零");
        let pos_before = sim.vehicles["M"].pos;
        let xy_before = sim.vehicles["M"].x_y(&sim.net);
        let dist_before = sim.vehicles["M"].distance;
        for _ in 0..10 {
            sim.step();
        }
        assert!(sim.vehicles.contains_key("M"), "冻结车仍在活动表");
        assert_eq!(sim.vehicles["M"].pos, pos_before, "位移不再发生");
        assert_eq!(sim.vehicles["M"].x_y(&sim.net), xy_before, "坐标不再变化");
        assert_eq!(sim.vehicles["M"].speed, before_speed, "速度保持不变");
        assert_eq!(sim.vehicles["M"].distance, dist_before, "里程不再累积");
        // 移到连接器走廊 ⇒ transfer 落位（同一套 XY 反解 + `Landing::on_connector`）
        put_vehicle(&mut sim, "N", 1, 1, 10.0);
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "N", "x": 105.0, "y": 1.75, "z": 0.0}),
                     &mut sim).expect("认领"),
            "移动车辆成功");
        let n = car_attrs(&sim, "N", &["isTransfer", "position", "edgeId"]);
        assert_eq!(n["isTransfer"], Value::from(1), "连接器相位");
        assert_eq!(n["edgeId"], Value::from(1), "协议口径记上游边");
        let progress = n["position"].as_f64().expect("数字");
        assert!(progress > 0.0 && progress < 10.0, "position ∈ (0, len)，实际 {progress}");
        assert!(sim.vehicles["N"].frozen, "连接器上的落位同样冻结");
        // 反例：不存在的 id / 路网外坐标
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "NOPE", "x": 70.0, "y": 1.75}),
                     &mut sim).expect("认领"),
            "移动车辆失败：车辆NOPE不在路网中");
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "M", "x": -500.0, "y": -500.0, "z": 0.0}),
                     &mut sim).expect("认领"),
            "移动车辆失败：坐标[-500.0,-500.0,0.0]不在路网上");
        assert!(sim.vehicles["M"].frozen, "失败不得解冻");
    }

    /// T-719（TD-22 重开）：**moved 车接受速度写入，但位置不动**。
    ///
    /// 期望值全部来自原版在线探针的原始响应（`.scratch/td-burndown/evidence/T-719-probe.md`
    /// §1/§6），不是用实现式子重算：
    /// - 写入后未步进时 `speed` 仍是旧值（写的是 `nextSpeed`，探针 `after_set` 同形）；
    /// - `step1`：`speed` 变成注入值、`lastSpeed` = 写入前速度、`acceleration` = 两者差/dt
    ///   （探针 30.0→5.0 给 `-250.0`；本 fixture 7.0→5.0 应为 `-20.0`）、**`position` 一字不动**；
    /// - 之后 4 步：`speed` 黏在 5.0（不衰减不加速）、`acceleration` 恒 `0.0`、`position` 仍不动；
    /// - 再写 8.0 仍生效（探针 `step6`：`acceleration = (8.0−5.0)/0.1 = 30.0`）。
    ///
    /// 改前红：冻结分支在消费 `inject_next_speed` 之前 `continue` ⇒ `step1` 的 `speed` 停在 7.0。
    #[test]
    fn moved_vehicle_accepts_speed_write_without_displacing() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        put_vehicle(&mut sim, "M", 1, 1, 20.0); // speed 7.0 / lastSpeed 6.5
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "M", "x": 70.0, "y": 1.75, "z": 0.0, "angle": 0.0}),
                     &mut sim).expect("认领"),
            "移动车辆成功");
        let pos0 = sim.vehicles["M"].pos;
        let xy0 = sim.vehicles["M"].x_y(&sim.net);
        assert!((pos0 - 70.0).abs() < 1e-6, "前提：落位 = 指定坐标，实际 {pos0}");

        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "M", "speed": 5.0}), &mut sim).expect("认领"),
            "设置车辆速度成功");
        assert_eq!(car_attrs(&sim, "M", &["speed"])["speed"], Value::from(7.0),
                   "写入只落 `nextSpeed`，未步进时 `speed` 不变");

        sim.step();
        let m = car_attrs(&sim, "M", &["speed", "lastSpeed", "acceleration", "position"]);
        assert_eq!(m["speed"], Value::from(5.0), "step1 起注入值生效");
        assert_eq!(m["lastSpeed"], Value::from(7.0), "`lastSpeed` = 写入前速度");
        assert_eq!(m["acceleration"], Value::from(-20.0), "acceleration = (5.0 − 7.0)/0.1");
        assert_eq!(m["position"], Value::from(70.0), "冻结车不得位移");
        assert_eq!(sim.vehicles["M"].pos, pos0, "`pos` 不变");
        assert_eq!(sim.vehicles["M"].x_y(&sim.net), xy0, "坐标不变");

        for k in 2..=5 {
            sim.step();
            let m = car_attrs(&sim, "M", &["speed", "lastSpeed", "acceleration", "position"]);
            assert_eq!(m["speed"], Value::from(5.0), "第 {k} 步 speed 保持（不衰减不加速）");
            assert_eq!(m["lastSpeed"], Value::from(5.0), "第 {k} 步 lastSpeed 刷成当前速度");
            assert_eq!(m["acceleration"], Value::from(0.0), "第 {k} 步 accel 恒 0");
            assert_eq!(m["position"], Value::from(70.0), "第 {k} 步仍不位移");
        }

        // 再写一次：已冻结、已消费过一次注入的车，写入仍然生效（探针 §1 step6）
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "M", "speed": 8.0}), &mut sim).expect("认领"),
            "设置车辆速度成功");
        sim.step();
        let m = car_attrs(&sim, "M", &["speed", "lastSpeed", "acceleration", "position"]);
        assert_eq!(m["speed"], Value::from(8.0), "第二次写入同样生效");
        assert_eq!(m["lastSpeed"], Value::from(5.0));
        assert_eq!(m["acceleration"], Value::from(30.0), "acceleration = (8.0 − 5.0)/0.1");
        assert_eq!(m["position"], Value::from(70.0), "仍不位移");
        assert_eq!(sim.vehicles["M"].inject_next_speed, None, "注入消费后清空");
    }

    /// T-719 Falsify：moved 车的**极端写入**。
    ///
    /// 三组期望值各有独立来源，不重算实现式子：
    /// - 负值：原版探针 §3 原始响应 `speed:-1.0` ⇒ `step1 speed = 0.0`（`max(0,·)` 夹）；
    /// - `1e308`：字段保留原值，**读取侧**按 TD-30/T-716 的钳制口径给 `9.223372036854776e14`；
    /// - 非有限值：走 `num_param` 的「不是数字类型」拒绝（既有契约），**状态一个字节都不变**。
    /// 三组共同的硬不变量：`position` 全程不动（冻结的本质）。
    #[test]
    fn moved_vehicle_extreme_speed_writes_stay_pinned() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        put_vehicle(&mut sim, "M", 1, 1, 20.0); // speed 7.0
        assert_eq!(
            dispatch("moveSingleVehicle",
                     &serde_json::json!({"vehicleId": "M", "x": 70.0, "y": 1.75, "z": 0.0, "angle": 0.0}),
                     &mut sim).expect("认领"),
            "移动车辆成功");
        let pos0 = sim.vehicles["M"].pos;

        // (a) 负值 ⇒ 夹成 0.0（探针 §3）
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "M", "speed": -1.0}), &mut sim).expect("认领"),
            "设置车辆速度成功");
        sim.step();
        let m = car_attrs(&sim, "M", &["speed", "lastSpeed", "acceleration", "position"]);
        assert_eq!(m["speed"], Value::from(0.0), "负速度被夹成 0.0");
        assert_eq!(m["lastSpeed"], Value::from(7.0));
        assert_eq!(m["acceleration"], Value::from(-70.0), "acceleration = (0.0 − 7.0)/0.1");
        assert_eq!(m["position"], Value::from(70.0), "负值写入同样不位移");

        // (b) 1e308 ⇒ 字段原值（内核无钳制），读取侧钳到 Java `Math.round` 上界
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "M", "speed": 1e308}), &mut sim).expect("认领"),
            "设置车辆速度成功");
        sim.step();
        assert_eq!(sim.vehicles["M"].speed, 1e308, "内核字段保留原值");
        let m = car_attrs(&sim, "M", &["speed", "acceleration", "position"]);
        assert_eq!(m["speed"].as_f64().expect("数值"), 9.223_372_036_854_776e14,
                   "读取侧钳制（T-716 口径）");
        assert_eq!(m["acceleration"].as_f64().expect("数值"), 9.223_372_036_854_776e14,
                   "(1e308 − 0.0)/0.1 = +∞ ⇒ 正向钳制");
        assert_eq!(m["position"], Value::from(70.0), "1e308 也不位移（这是冻结的核心）");
        assert_eq!(sim.vehicles["M"].pos, pos0);

        // (c) 非有限值 ⇒ 拒绝，不写中间态、不解冻、不改速度
        let speed_before = sim.vehicles["M"].speed;
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "M", "speed": f64::NAN}), &mut sim).expect("认领"),
            "设置车辆速度失败：speed不是数字类型");
        assert_eq!(sim.vehicles["M"].inject_next_speed, None, "拒绝时不写中间态");
        sim.step();
        assert_eq!(sim.vehicles["M"].speed, speed_before, "拒绝后状态不变");
        assert!(sim.vehicles["M"].frozen, "拒绝不得解冻");
        assert_eq!(sim.vehicles["M"].pos, pos0, "位置不动");
    }

    /// 验收 6：`moveMultipleVehicles` 校验**全部 5 个列表**（原版漏检 `zList` 是缺陷，不复刻）。
    #[test]
    fn move_multiple_vehicles_validates_all_lists() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        put_vehicle(&mut sim, "a", 1, 1, 20.0);
        put_vehicle(&mut sim, "b", 1, 1, 40.0);
        let ok = serde_json::json!({
            "vehicleIdList": ["a", "b"],
            "xList": [30.0, 60.0], "yList": [1.75, 1.75],
            "zList": [0.0, 0.0], "angleList": [0.0, 0.0],
        });
        // 只有 zList 短（原版会 IndexOutOfBounds ⇒ 本实现按意图报长度不一致）
        let mut short_z = ok.clone();
        short_z["zList"] = serde_json::json!([0.0]);
        assert_eq!(
            dispatch("moveMultipleVehicles", &short_z, &mut sim).expect("认领"),
            "移动车辆失败：车辆列表和坐标列表长度不一致");
        // 元素类型 / 列表类型
        let mut bad_x = ok.clone();
        bad_x["xList"] = serde_json::json!(["30"]);
        assert_eq!(
            dispatch("moveMultipleVehicles", &bad_x, &mut sim).expect("认领"),
            "移动车辆失败：xList中包含非数字类型");
        let mut bad_ids = ok.clone();
        bad_ids["vehicleIdList"] = serde_json::json!("a");
        assert_eq!(
            dispatch("moveMultipleVehicles", &bad_ids, &mut sim).expect("认领"),
            "移动车辆失败：vehicleIdList不是列表类型");
        let mut bad_angle = ok.clone();
        bad_angle["angleList"] = serde_json::json!(0.0);
        assert_eq!(
            dispatch("moveMultipleVehicles", &bad_angle, &mut sim).expect("认领"),
            "移动车辆失败：angleList不是列表类型");
        // 全合法 ⇒ 成功且两车都冻结
        assert_eq!(
            dispatch("moveMultipleVehicles", &ok, &mut sim).expect("认领"),
            "移动车辆成功");
        assert!(sim.vehicles["a"].frozen && sim.vehicles["b"].frozen);
        // 部分失败：不存在的 id 与路网外坐标都进失败列表（原版同串）
        let partial = serde_json::json!({
            "vehicleIdList": ["a", "NOPE", "b"],
            "xList": [30.0, 40.0, -500.0], "yList": [1.75, 1.75, -500.0],
            "zList": [0.0, 0.0, 0.0], "angleList": [0.0, 0.0, 0.0],
        });
        assert_eq!(
            dispatch("moveMultipleVehicles", &partial, &mut sim).expect("认领"),
            "移动车辆失败：车辆[NOPE, b]移动失败，可能车辆不在路网中或坐标不在路网上");
    }

    /// 验收 7（Falsify ④）：`removeVehicle` 三表语义分叉 —— 出活动表、**不进** `arrived`、
    /// 统计表**仍保留**；无车时报串。
    #[test]
    fn remove_vehicle_keeps_stats_but_not_arrived() {
        let mut sim = Simulator::new(gap_net(), 0.1);
        put_vehicle(&mut sim, "R", 1, 1, 20.0);
        // `put_vehicle` 是直插（不走投放），统计条目手工补上以模拟「曾出现」
        sim.veh_stats.entry("R".to_string()).or_default();
        assert_eq!(
            dispatch("removeVehicle", &serde_json::json!({"vehicleId": "R"}), &mut sim).expect("认领"),
            "移除车辆成功");
        assert!(!sim.vehicles.contains_key("R"), "出活动表");
        assert!(!sim.arrived_tick.contains(&"R".to_string()), "移除**不计入**驶离");
        assert!(sim.veh_stats.contains_key("R"), "「曾出现」统计保留");
        assert_eq!(
            dispatch("removeVehicle", &serde_json::json!({"vehicleId": "R"}), &mut sim).expect("认领"),
            "移除车辆失败：车辆R不在路网中");
    }

    // ============ T-108 读取补充 8 条 ============
    //
    // 期望值来源：共识 §1.2 #11–#18（逐字串与返回形态）+ §1.5（4 个统计属性）+ §4.6（记录点）
    // + `research-protocol-semantics.md` §2.14/§2.15–§2.18（统计窗口、距离三条连带含义、前推点算法）。
    // 断言落在协议面：JSON 类解析后用键值断言，文本类断言原始串形态（**不得**经 serde_json）。

    /// 验收 2/3 + Falsify ②③：两张「本步增量」表 —— `addVehicle` 未 step 可见、step 后清空；
    /// `removeVehicle` 的车**不进** arrived，驶出路网的车才进。
    #[test]
    fn tick_lists_are_step_deltas() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(12.0, 1.0), 1), 0.1);
        // 外部加车 ⇒ 本步出发可见（未 step）
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        assert_eq!(
            dispatch("getDepartedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领"),
            "[EXT]",
            "本步增量：未 step 即含该 id（Java List 文本、无引号）");
        // step 之后清表（原版 `simulationStep` 开头清）
        sim.step();
        assert_eq!(
            dispatch("getDepartedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领"),
            "[]");
        assert_eq!(
            dispatch("getArrivedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领"),
            "[]",
            "没有车驶出 ⇒ 空");

        // 驶出路网的车进 arrived：终点边走到头且无下一连接
        put_vehicle(&mut sim, "TAIL", 4, 1, 11.0);
        sim.vehicles.get_mut("TAIL").expect("车在网").speed = 30.0;
        sim.step();
        assert!(!sim.vehicles.contains_key("TAIL"), "已驶出活动表");
        assert_eq!(
            dispatch("getArrivedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领"),
            "[TAIL]");

        // `removeVehicle` 的车**不进** arrived（三表分叉）
        put_vehicle(&mut sim, "GONE", 1, 1, 5.0);
        assert_eq!(
            dispatch("removeVehicle", &serde_json::json!({"vehicleId": "GONE"}), &mut sim).expect("认领"),
            "移除车辆成功");
        sim.step();
        let arrived = dispatch("getArrivedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领");
        assert_eq!(arrived, "[]", "移除不是驶离");
    }

    /// 验收 4 + CO4：统计结构 `{id: {attr: {edge: v}}}`；外部车 `edgeEntranceTime` **缺键**
    /// 而 `edgeAverageSpeed` 有值；被移除的车仍在键集合里（「曾出现」口径）。
    #[test]
    fn statistics_cover_every_seen_vehicle() {
        let mut net = with_vehicle_types(chain4_net(60.0, 1.0), 1);
        if let Some(ci) = net.car_inputs.last_mut() {
            ci.volume = 40.0;
            ci.end_time = 20.0;
        }
        let mut sim = Simulator::new(net, 0.1);
        // 一辆自然车（走 try_spawn：有 entrance_t）+ 一辆外部车（无 entrance_t）
        let mut natural = None;
        for _ in 0..40 {
            sim.step();
            if let Some(id) = sim.vehicles.keys().min().cloned() {
                natural = Some(id);
                break;
            }
        }
        let natural = natural.expect("volume=40 时必然投放出自然车");
        let natural_edge = sim.vehicles[&natural].edge;
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        for _ in 0..5 {
            sim.step();
        }
        let resp = dispatch("getAllVehiclesStatistics",
                            &serde_json::json!({"attributes": ["edgeTravelTime", "edgeEntranceTime",
                                                               "edgeAverageSpeed", "edgeAverageAcceleration"]}),
                            &mut sim).expect("认领");
        let stats: Value = serde_json::from_str(&resp).expect("必须是 JSON");
        let obj = stats.as_object().expect("顶层是对象");
        assert!(obj.contains_key(natural.as_str()), "自然车在键集合里");
        assert!(obj.contains_key("EXT"), "外部车在键集合里");

        // 自然车：`edgeEntranceTime` 有该边；外部车：该属性**空对象**（缺键，不是 0）
        let nat = &obj[natural.as_str()];
        assert!(nat["edgeEntranceTime"].get(natural_edge.to_string()).is_some(),
                "自然车写了进入时刻：{nat}");
        let ext = &obj["EXT"];
        assert_eq!(ext["edgeEntranceTime"], serde_json::json!({}),
                   "外部车 `edgeEntranceTime` 缺键（CO4 关键区分点）");
        let speed_map = ext["edgeAverageSpeed"].as_object().expect("边→均值");
        assert!(speed_map.contains_key("1"), "`edgeAverageSpeed` 有该边的采样：{ext}");
        let avg = speed_map["1"].as_f64().expect("数值");
        assert!(avg > 10.0 && avg < 20.0, "均值量级不合理：{avg}");
        // 四个属性的值都是「边号 → 数」
        for key in ["edgeTravelTime", "edgeEntranceTime", "edgeAverageSpeed", "edgeAverageAcceleration"] {
            assert!(ext[key].is_object(), "{key} 必须是 {{edge: v}} 形态：{ext}");
        }

        // 「曾出现」口径：移除后仍在键集合里
        assert_eq!(
            dispatch("removeVehicle", &serde_json::json!({"vehicleId": "EXT"}), &mut sim).expect("认领"),
            "移除车辆成功");
        let resp = dispatch("getAllVehiclesStatistics",
                            &serde_json::json!({"attributes": ["edgeAverageSpeed"]}),
                            &mut sim).expect("认领");
        let stats: Value = serde_json::from_str(&resp).expect("JSON");
        assert!(stats.get("EXT").is_some(), "移除的车仍在统计键集合里");

        // 未知属性 / 非列表 / 空列表（空 ⇒ 每车空 map）
        assert_eq!(
            dispatch("getAllVehiclesStatistics",
                     &serde_json::json!({"attributes": ["foo"]}), &mut sim).expect("认领"),
            "获取车辆统计信息失败：未知车辆统计参数请求: foo");
        assert_eq!(
            dispatch("getAllVehiclesStatistics",
                     &serde_json::json!({"attributes": "edgeAverageSpeed"}), &mut sim).expect("认领"),
            "获取车辆统计信息失败：attributes不是列表类型");
        let resp = dispatch("getAllVehiclesStatistics",
                            &serde_json::json!({"attributes": []}), &mut sim).expect("认领");
        let stats: Value = serde_json::from_str(&resp).expect("JSON");
        assert!(
            stats.as_object().expect("对象").values().all(|v| v.as_object().is_some_and(|m| m.is_empty())),
            "空 attributes ⇒ 每车空 map：{resp}");
    }

    /// 三条车道的直路网（lane 中心 −3.5 / 0.0 / +3.5，半宽 1.75）：距离命令的最小 fixture。
    fn three_lane_road_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, road_only(1, 200.0, 3));
        net.edge_order = vec![1];
        net
    }

    /// 验收 5 + Falsify ④：三个距离 —— 三车道上居中车 `Center == 0.0` / `Left == Right == 1.75`；
    /// 连接器上全 `-1.0`；车道不在车辆当前路段要报**带边号**的串；无车报无车串。
    #[test]
    fn lane_boundary_distances_three_flavors() {
        let mut sim = Simulator::new(with_vehicle_types(three_lane_road_net(), 1), 0.1);
        put_vehicle(&mut sim, "v", 1, 2, 50.0); // 三车道路的 lane2 居中 ⇒ y = 0
        let read = |sim: &mut Simulator, cmd: &str, lane: i64| {
            dispatch(cmd, &serde_json::json!({"vehicleId": "v", "laneId": lane}), sim).expect("认领")
        };
        // 车道中心 = lane2 中心 ⇒ 中心距离 0.0；左右各半宽 1.75
        assert_eq!(read(&mut sim, "getSingleVehicleDistanceToLaneCenter", 2), "0.0");
        assert_eq!(read(&mut sim, "getSingleVehicleDistanceToLaneLeft", 2), "1.75");
        assert_eq!(read(&mut sim, "getSingleVehicleDistanceToLaneRight", 2), "1.75");
        // 查**任意**车道都行（不要求是本车道）：到 lane1 中心 3.5
        assert_eq!(read(&mut sim, "getSingleVehicleDistanceToLaneCenter", 1), "3.5");
        // 4 位小数文本（无引号、整数值带 `.0`）
        assert!(!read(&mut sim, "getSingleVehicleDistanceToLaneCenter", 2).contains('"'));
        // 连接器相位（isTransfer）⇒ 三条都是 -1.0
        sim.vehicles.get_mut("v").expect("车在网").conn =
            Some(Conn { from_edge: 1, from_lane: 2, to_edge: 2, to_lane: 2, len: 10.0 });
        sim.vehicles.get_mut("v").expect("车在网").pos = -4.0;
        for cmd in ["getSingleVehicleDistanceToLaneLeft", "getSingleVehicleDistanceToLaneRight",
                    "getSingleVehicleDistanceToLaneCenter"] {
            assert_eq!(read(&mut sim, cmd, 2), "-1.0", "{cmd} 在连接器上必须 -1.0");
        }
        // 车道不在车辆当前路段 ⇒ **带边号**的串（与 setSingleVehicleTargetLane 的写法不同）
        // 先回到路段相位（连接器相位一律 -1.0，与车道号无关）
        sim.vehicles.get_mut("v").expect("车在网").conn = None;
        sim.vehicles.get_mut("v").expect("车在网").pos = 50.0;
        assert_eq!(read(&mut sim, "getSingleVehicleDistanceToLaneCenter", 9),
                   "获取失败：车辆所在路段1中不存在车道9");
        // 无车
        assert_eq!(
            dispatch("getSingleVehicleDistanceToLaneLeft",
                     &serde_json::json!({"vehicleId": "NOPE", "laneId": 1}), &mut sim).expect("认领"),
            "获取失败：车辆NOPE不在路网中");
    }

    /// 两车道单段直路（lane 中心 −1.75 / +1.75）：前推点要断言**横向偏移真的施加了**。
    fn two_lane_road_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, road_only(1, 200.0, 2));
        net.edge_order = vec![1];
        net
    }

    /// 验收 6 + Falsify ⑤：前推点 —— `distance <= 0` **先于**车辆存在性；单段路 `pos > 0` ⇒ `[]`；
    /// `pos <= 0` 且 `distance >= 路段长` ⇒ 恰 1 个点；连接器上 ⇒ `[]`。
    #[test]
    fn forward_path_points_semantics() {
        let mut sim = Simulator::new(with_vehicle_types(two_lane_road_net(), 1), 0.1);
        // 优先级：不存在的车 + distance=0 ⇒ 报的是距离错误（不是「不在路网中」）
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "NOPE", "distance": 0.0}), &mut sim).expect("认领"),
            "获取失败：前瞻距离必须大于0");
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "NOPE", "distance": -5.0}), &mut sim).expect("认领"),
            "获取失败：前瞻距离必须大于0");
        // 车辆存在性次之
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "NOPE", "distance": 20.0}), &mut sim).expect("认领"),
            "获取失败：车辆NOPE不在路网中");

        // 单段路 + pos > 0 ⇒ 恒空（假设 A1 的真结论：段起点 0 >= pos 不成立）
        put_vehicle(&mut sim, "v", 1, 2, 30.0);
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "v", "distance": 50.0}), &mut sim).expect("认领"),
            "[]");
        // pos = 0 且窗口覆盖整段 ⇒ 恰 1 个顶点 = 车道中心线起点（lane2 偏移 +1.75）
        sim.vehicles.get_mut("v").expect("车在网").pos = 0.0;
        let resp = dispatch("getSingleVehicleForwardPathPoints",
                            &serde_json::json!({"vehicleId": "v", "distance": 200.0}), &mut sim).expect("认领");
        assert_eq!(resp, "[[0.0, 1.75, 0.0]]", "嵌套 Java List 文本、每值 4 位小数");
        // 窗口不够长 ⇒ 只有「跨过窗口末端」的那 1 个点（`getSegment3DPointsByPositionInterval`
        // 的补点分支：段 [0,200] 跨过 end=10 ⇒ 补 10 m 处的点后 break，research §2.18）
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "v", "distance": 10.0}), &mut sim).expect("认领"),
            "[[10.0, 1.75, 0.0]]");
        // 连接器相位 ⇒ 空（不跨路段、不拼 route）
        sim.vehicles.get_mut("v").expect("车在网").conn =
            Some(Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 10.0 });
        sim.vehicles.get_mut("v").expect("车在网").pos = -4.0;
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "v", "distance": 50.0}), &mut sim).expect("认领"),
            "[]");
        // 车的车道不在本路段 ⇒ 车辆不在车道上
        sim.vehicles.get_mut("v").expect("车在网").conn = None;
        sim.vehicles.get_mut("v").expect("车在网").lane = 9;
        assert_eq!(
            dispatch("getSingleVehicleForwardPathPoints",
                     &serde_json::json!({"vehicleId": "v", "distance": 50.0}), &mut sim).expect("认领"),
            "获取失败：车辆v不在车道上");
    }

    /// 验收 7：文本形态契约 —— 三类文本响应 `^\[.*\]$` 且**不含 `"`**，且不是合法 JSON
    /// （Python 侧 `json.loads` 必须失败，见证据 §4 的冒烟探针）。
    #[test]
    fn text_replies_are_java_lists_not_json() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(100.0, 1.0), 1), 0.1);
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 1.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        let departed = dispatch("getDepartedVehicleIdList", &serde_json::json!({}), &mut sim).expect("认领");
        assert_eq!(departed, "[EXT]");
        assert!(departed.starts_with('[') && departed.ends_with(']'), "{departed}");
        assert!(!departed.contains('"'), "Java List 文本不得带引号：{departed}");
        assert!(
            serde_json::from_str::<Value>(&departed).is_err(),
            "裸 token 不是合法 JSON ⇒ Python 的 json.loads 必须失败：{departed}");

        sim.vehicles.get_mut("EXT").expect("车在网").pos = 0.0;
        let points = dispatch("getSingleVehicleForwardPathPoints",
                              &serde_json::json!({"vehicleId": "EXT", "distance": 200.0}),
                              &mut sim).expect("认领");
        // 单车道网（chain4 每边 1 条车道）⇒ 车道中心偏移 0 ⇒ 顶点 = (0, 0, 0)
        assert_eq!(points, "[[0.0, 0.0, 0.0]]");
        assert!(!points.contains('"'), "前推点不得带引号：{points}");
        // 注：纯数字的嵌套表**恰好**也是合法 JSON，因此这条命令与 departed 的区别不在
        // 「JSON 解析失败」，而在**无引号 + 4 位小数文本**（departed 的裸 token 才会让
        // `json.loads` 失败，见上一条断言）。

        // 距离是 Float 文本（不是 JSON 数字对象）
        let dist = dispatch("getSingleVehicleDistanceToLaneCenter",
                            &serde_json::json!({"vehicleId": "EXT", "laneId": 1}), &mut sim).expect("认领");
        assert_eq!(dist, "0.0");
        assert!(serde_json::from_str::<Value>(&dist).is_ok(), "单个数字本身也是合法 JSON，这里只锁文本形态");
    }

    // ============ 波末增量审核回归（Critical：i32 越界截断 / Recommended：round4 溢出）============
    //
    // 来源：波末审核的 6 轮真 socket 探针（审核者已复现）。两条都是「静默错误」：
    // 前者把客户端没发过的数字当成合法 id，后者把有限值序列化成 JSON `null`。

    /// 期末四轴回归：缺 `vehicleId`（空 id）**不得**造出一辆「无名车」。
    ///
    /// 修复前：`addVehicle{vehicleTypeId:3, edgeId:2, laneId:2, position:20}`（无 id）返回
    /// `添加车辆成功`，`getVehicleIdList` 里出现 `""` —— 该车的属性/删除命令全部无法寻址。
    /// 原版此路径是 NPE 关连接（不复刻），本实现按「车不在路网中」拒绝。
    #[test]
    fn empty_vehicle_id_is_rejected() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(60.0, 1.0), 1), 0.1);
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleTypeId": 3, "edgeId": 1, "laneId": 1, "position": 20.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：车辆不在路网中");
        assert_eq!(
            dispatch("addVehicleXY",
                     &serde_json::json!({"vehicleTypeId": 3, "x": 10.0, "y": 0.0, "z": 0.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：车辆不在路网中");
        assert!(!sim.vehicles.contains_key(""), "空 id 不得进活动表");
        assert!(sim.vehicles.is_empty(), "两条命令都不得落车");
        // 空字符串显式传入同样拒绝
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 20.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：车辆不在路网中");
    }

    /// T-110 回归：`acceleration` 必须**读取侧现算** `(speed − lastSpeed) / dt`。
    ///
    /// 原版 `VehicleValueRetrieval.getAcceleration` 就是对两个字段现算（`timeLength = dt`）；
    /// 未 step 的注入车（`addVehicle` 后立刻回读）原版给 `(16.67 − 0)/0.1 = 166.7`。
    /// 修复前我们读的是步进缓存 `Vehicle.accel`（注入车初值 0.0）⇒ 返回 0.0。
    #[test]
    fn acceleration_is_computed_on_read() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(12.0, 1.0), 1), 0.1);
        // 注入车：`addVehicle` 后**未 step**
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "EXT", "vehicleTypeId": 3,
                                         "edgeId": 1, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆成功");
        let a = car_attrs(&sim, "EXT", &["acceleration", "speed", "lastSpeed"]);
        assert_eq!(a["speed"], Value::from(16.67), "前提：初速 = 车型 normSpeed");
        assert_eq!(a["lastSpeed"], Value::from(0.0), "前提：外部车 lastSpeed = 0");
        // 期望值来自定义式手算：(16.67 − 0)/0.1 = 166.7（字面量，不复用实现表达式）
        let accel = a["acceleration"].as_f64().expect("数值");
        assert!((accel - 166.7).abs() < 1e-9, "未步进的注入车应为 166.7，实际 {accel}");
    }

    /// T-110 回归的**对侧守卫**：自然车（每步都刷缓存的那些车）读取值必须与内核缓存一致
    /// —— 两边同一式子，改成读取侧现算不得动到已经一致的项目。
    #[test]
    fn acceleration_of_natural_vehicle_matches_kernel_cache() {
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "N", 1, 1, 30.0);
        sim.step();
        let cached = sim.vehicles["N"].accel;
        let got = car_attrs(&sim, "N", &["acceleration"])["acceleration"]
            .as_f64()
            .expect("数值");
        assert_eq!(got, round4(cached), "自然车读取值 == 内核缓存（取整后逐位相等）");
    }

    /// Critical 回归：`int_param` 必须拒绝 **i32 越界**输入，且错误串里**不得**出现截断后的数字。
    ///
    /// 修复前实测（审核者 7033 端口复现）：`vehicleTypeId: 4294967299` → `添加车辆成功`（截断成 3）、
    /// `edgeId: 4294967297` → 成功（落在 edge 1）、`laneId: 4294967298` → `设置车辆目标车道成功`。
    #[test]
    fn integer_params_reject_out_of_range_values() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(12.0, 1.0), 1), 0.1);
        // ① vehicleTypeId = 2^32 + 3（截断会变成 3 ⇒ 修复前「添加车辆成功」）
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "BIG", "vehicleTypeId": 4_294_967_299i64,
                                         "edgeId": 1, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：vehicleTypeId不是数字类型");
        assert!(!sim.vehicles.contains_key("BIG"), "越界输入不得落车");
        // ② edgeId = 2^32 + 1（截断会变成 1 ⇒ 修复前落在 edge 1）
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "BIG", "vehicleTypeId": 3,
                                         "edgeId": 4_294_967_297i64, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：edgeId不是数字类型");
        // 负向越界同样拒绝（截断会变成 −1 之类的小数）
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "BIG", "vehicleTypeId": 3,
                                         "edgeId": -4_294_967_297i64, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：edgeId不是数字类型");
        // ③ setSingleVehicleTargetLane 的 laneId = 2^32 + 2（截断会变成 2 ⇒ 修复前「成功」）
        put_vehicle(&mut sim, "v", 1, 1, 5.0);
        assert_eq!(
            dispatch("setSingleVehicleTargetLane",
                     &serde_json::json!({"vehicleId": "v", "laneId": 4_294_967_298i64}),
                     &mut sim).expect("认领"),
            "设置车辆目标车道失败：laneId不是数字类型");
        assert_eq!(sim.vehicles["v"].final_target_lane, None, "越界不得写字段");
        // 同族入口（审核者的第四条实测）：距离命令的 laneId
        assert_eq!(
            dispatch("getSingleVehicleDistanceToLaneLeft",
                     &serde_json::json!({"vehicleId": "v", "laneId": 4_294_967_299i64}),
                     &mut sim).expect("认领"),
            "获取失败：laneId不是数字类型");
        // **T-801-09b（TD-79）纠正**：`i32::MAX` **不是**合法值 —— 它完全在 i32 范围内，
        // 但原版 `Double.toString(2147483647.0)` = `"2.147483647E9"` ⇒ `parseInt` 抛
        // （真 JRE 1.8.0_421 实测）。改前这条断言「只拒绝越界，不拒绝大数」与 Java 相反。
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "MAXI", "vehicleTypeId": 3,
                                         "edgeId": i32::MAX as i64, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：edgeId不是数字类型");
        assert!(!sim.vehicles.contains_key("MAXI"), "i32::MAX 已超 parseInt 面，不得落车");
        // 接受面内的极大值仍然合法（走「路段不存在」而不是类型错误）——这是「收窄不等于
        // 一律拒绝大数」的反向判据
        assert_eq!(
            dispatch("addVehicle",
                     &serde_json::json!({"vehicleId": "MAXI", "vehicleTypeId": 3,
                                         "edgeId": 9_999_999, "laneId": 1, "position": 5.0}),
                     &mut sim).expect("认领"),
            "添加车辆失败：路段9999999不存在");
    }

    /// 同族数值入口的越界复核：`int_list`（批量车道）/ `edge_no`（路径边号，`parse::<i32>`）/
    /// `num_param`（浮点）都**不得**静默截断或放行非有限值。
    ///
    /// 三处实现本来就带守卫（`int_list` 有 `|x| <= i32::MAX`、`edge_no` 走 `parse`、`num_param`
    /// 过滤 `is_finite`），本测试把它们锁住，防止将来「统一简化」时退化成 `as` 截断。
    #[test]
    fn other_numeric_entries_do_not_truncate() {
        let mut sim = Simulator::new(with_vehicle_types(chain4_net(12.0, 1.0), 1), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 5.0);
        // int_list：2^32+3 的元素 ⇒ 元素类型错误（不截断成 3 去写 final_target_lane）
        assert_eq!(
            dispatch("setMultipleVehiclesTargetLane",
                     &serde_json::json!({"vehicleIdList": ["v"], "laneIdList": [4_294_967_299i64]}),
                     &mut sim).expect("认领"),
            "设置车辆目标车道失败：targetLaneList中包含非数字类型");
        assert_eq!(sim.vehicles["v"].final_target_lane, None);
        // edge_no：超范围边号 ⇒ `NumberFormatException` 文本（不截断成合法边号）
        assert_eq!(
            dispatch("setSingleVehicleRoute",
                     &serde_json::json!({"vehicleId": "v", "route": "4294967299 1"}),
                     &mut sim).expect("认领"),
            "设置车辆路径失败：For input string: \"4294967299\"");
        assert!(sim.vehicles["v"].route_map.is_empty(), "解析失败不得写计划");
        // num_param：非有限值 ⇒ 类型错误（不写进 inject_next_speed / 共享上限）
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "v", "speed": f64::INFINITY}), &mut sim).expect("认领"),
            "设置车辆速度失败：speed不是数字类型");
        assert_eq!(sim.vehicles["v"].inject_next_speed, None);
    }

    /// Recommended（强）回归：溢出值序列化后**必须仍是数值**（不得落 `null`），且数值等于
    /// 原版 `Math.round` 钳制值 `±9.223372036854776E14`（TD-30 / T-716）。
    ///
    /// **本测试的断言在 T-716 被更新过一次，原因是行为按实测纠正，不是弱化**：
    /// - 改前锁定「`speed:1e308` ⇒ `speed` 仍 ≥ 1e300（保原值）」+「`acceleration` 为 `null`」。
    ///   那两条记录的是"非有限值原样返回"的旧口径。
    /// - 改后锁定「`speed` **恰等于** `9.223372036854776E14`」+「`acceleration` 也恰等于
    ///   同一值」。原版在线探针实测 `speed:1e308` 一步后正是
    ///   `{"acceleration":9.223372036854776E14,...,"speed":9.223372036854776E14}`
    ///   （`.scratch/td-burndown/evidence/probe-orig.md` §TD-30），旧口径两半都错。
    /// - **核心不变量「不得落 `null`」原样保留并加强**：从 `is_number()` 提升为「`is_number()`
    ///   + 精确值相等」，`null` 依然会失败。
    #[test]
    fn round4_overflow_keeps_a_number() {
        // 原版 `Long.MAX_VALUE / 1e4`，与 `probe-orig.md` §TD-30 的实测字面量一致
        const CLAMP: f64 = 9.223_372_036_854_776e14;
        let mut sim = Simulator::new(chain4_net(12.0, 1.0), 0.1);
        put_vehicle(&mut sim, "v", 1, 1, 5.0);
        assert_eq!(
            dispatch("setSingleVehicleSpeed",
                     &serde_json::json!({"vehicleId": "v", "speed": 1e308}), &mut sim).expect("认领"),
            "设置车辆速度成功");
        sim.step();
        let m = car_attrs(&sim, "v", &["speed", "acceleration"]);
        assert!(m["speed"].is_number(), "1e308 的 speed 必须仍是数值，实际 {:?}", m["speed"]);
        assert_eq!(m["speed"].as_f64().expect("数值"), CLAMP, "溢出 ⇒ 钳制到 Long.MAX_VALUE/1e4");
        // `acceleration` 的值是**真无穷**（(1e308−16.67)/0.1 溢出），经 `round4` 钳制后同样是
        // 有限大数——原版同一场景给的就是这个数（探针 M1），不再是 `null`。
        assert!(!sim.vehicles["v"].accel.is_finite(), "前提：加速度值本身溢出成无穷");
        assert!(m["acceleration"].is_number(), "无穷值 ⇒ 钳制，**不是** null：{:?}", m["acceleration"]);
        assert_eq!(m["acceleration"].as_f64().expect("数值"), CLAMP, "无穷 ⇒ 钳制值");

        // `maxSpeed` 走同一条序列化路径
        assert_eq!(
            dispatch("setSingleVehicleMaxSpeed",
                     &serde_json::json!({"vehicleId": "v", "maxSpeed": 1e305}), &mut sim).expect("认领"),
            "设置车辆最大速度成功");
        let m = car_attrs(&sim, "v", &["maxSpeed"]);
        assert!(m["maxSpeed"].is_number(), "1e305 的 maxSpeed 必须仍是数值：{:?}", m["maxSpeed"]);
        assert_eq!(m["maxSpeed"].as_f64().expect("数值"), CLAMP, "1e305 同走钳制");

        // 统计均值同路径：`edgeAverageSpeed` 不得出 null
        let resp = dispatch("getAllVehiclesStatistics",
                            &serde_json::json!({"attributes": ["edgeAverageSpeed"]}), &mut sim).expect("认领");
        let stats: Value = serde_json::from_str(&resp).expect("JSON");
        let per_edge = stats["v"]["edgeAverageSpeed"].as_object().expect("边→值");
        assert!(!per_edge.is_empty(), "应有采样：{resp}");
        assert!(per_edge.values().all(|v| v.is_number()), "统计值不得是 null：{resp}");
    }

    // ------------------------------------------------ TD-32 失败串样板收敛（T-703）

    /// 拼接契约：`{前缀}{正文}`，**逐字**，不加分隔符、不加空白（TD-32）。
    ///
    /// 期望值取**字面量**（协议契约原文），不由 `fail_with` 重算，否则是恒真测试。
    #[test]
    fn fail_with_joins_prefix_and_body_verbatim() {
        assert_eq!(fail_with("添加车辆失败：", "路段9不存在"), "添加车辆失败：路段9不存在");
        assert_eq!(
            fail_with("设置车辆速度失败：", "车辆[1, 2]不在路网中"),
            "设置车辆速度失败：车辆[1, 2]不在路网中"
        );
        // 纯英文 / 纯数字 / 混排口径一致（前缀不动、正文不动）
        assert_eq!(fail_with("获取失败：", "For input string: \"2.0\""), "获取失败：For input string: \"2.0\"");
        assert_eq!(fail_with("", "body"), "body", "空前缀 ⇒ 只剩正文");
        assert_eq!(fail_with("prefix", ""), "prefix", "空正文 ⇒ 只剩前缀");
        assert_eq!(fail_with("", ""), "", "两者皆空 ⇒ 空串（不 panic）");
    }

    /// 任意 `Display` 都能作正文且**不改变文本**：数字沿用 `Display` 的既有写法。
    #[test]
    fn fail_with_accepts_any_display_body() {
        assert_eq!(fail_with("添加车辆失败：", 9), "添加车辆失败：9");
        assert_eq!(fail_with("添加车辆失败：", "路段9不存在"), "添加车辆失败：路段9不存在");
        let owned = String::from("车辆NOPE不在路网中");
        assert_eq!(fail_with("移除车辆失败：", &owned), "移除车辆失败：车辆NOPE不在路网中");
        assert_eq!(
            fail_with("添加车辆失败：", format_args!("路段{}不存在", i32::MAX)),
            "添加车辆失败：路段2147483647不存在"
        );
    }

    /// Falsify ③：空输入 / 超长输入 / 含换行与特殊字符 ⇒ 不得 panic，且**内容原样保留**
    /// （消毒是写帧层的职责，见 `server::frame_response`；helper 不做二次加工）。
    ///
    /// 期望值一律写成**字面量**（含显式转义），不由 `format!("{{prefix}}{{body}}")` 重算
    /// —— `fail_with` 的实现就是那次拼接，重算即恒真。
    #[test]
    fn fail_with_survives_hostile_bodies() {
        // 换行/制表/引号/emoji/裸 NUL：逐字保留
        assert_eq!(
            fail_with("移除车辆失败：", "a\nb\tc\"d🚗\u{0}end"),
            "移除车辆失败：a\nb\tc\"d🚗\u{0}end"
        );
        // 超长正文：长度用独立算式核对（前缀 7 个全角字符 = 21 字节）
        let long = "x".repeat(4096);
        let got = fail_with("移除车辆失败：", &long);
        assert_eq!(got.len(), 21 + 4096, "字节数 = 前缀字节 + 正文字节，未插入任何分隔符");
        assert_eq!(got.chars().count(), 7 + 4096, "字符数同理");
        assert!(got.starts_with("移除车辆失败：") && got.ends_with(&long), "首尾即前缀与正文");
    }

    /// 11 条前缀的**逐字黄金锁**：期望值照抄协议契约原文（对拍黄金响应里出现过的字符串）。
    ///
    /// 这是 TD-32 收敛的**不变量**：收敛只许搬位置，不许改字。任何一处措辞漂移
    /// （含把全角「：」换成半角）都会在这里失败，而不是等 `m1_parity_diff.py` 的
    /// 端到端对拍才发现。
    #[test]
    fn protocol_prefixes_are_locked_verbatim() {
        assert_eq!(prefix::GET_INFO, "获取车辆信息失败：");
        assert_eq!(prefix::SET_SPEED, "设置车辆速度失败：");
        assert_eq!(prefix::SET_ACCEL, "设置车辆加速度失败：");
        assert_eq!(prefix::SET_MAX_SPEED, "设置车辆最大速度失败：");
        assert_eq!(prefix::SET_TARGET_LANE, "设置车辆目标车道失败：");
        assert_eq!(prefix::SET_ROUTE, "设置车辆路径失败：");
        assert_eq!(prefix::ADD, "添加车辆失败：");
        assert_eq!(prefix::MOVE, "移动车辆失败：");
        assert_eq!(prefix::REMOVE, "移除车辆失败：");
        assert_eq!(prefix::GET_STATS, "获取车辆统计信息失败：");
        assert_eq!(prefix::GET, "获取失败：");

        // 前缀一律以**全角冒号**收尾（原版契约的形态）：半角会静默改变协议文本
        for (name, p) in [
            ("GET_INFO", prefix::GET_INFO),
            ("SET_SPEED", prefix::SET_SPEED),
            ("SET_ACCEL", prefix::SET_ACCEL),
            ("SET_MAX_SPEED", prefix::SET_MAX_SPEED),
            ("SET_TARGET_LANE", prefix::SET_TARGET_LANE),
            ("SET_ROUTE", prefix::SET_ROUTE),
            ("ADD", prefix::ADD),
            ("MOVE", prefix::MOVE),
            ("REMOVE", prefix::REMOVE),
            ("GET_STATS", prefix::GET_STATS),
            ("GET", prefix::GET),
        ] {
            assert!(p.ends_with('：'), "{name} 必须以全角冒号收尾，实际 {p:?}");
            assert!(!p.contains(':'), "{name} 不得含半角冒号，实际 {p:?}");
        }
    }
}
