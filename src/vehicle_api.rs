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
//! **不变量**：本模块只读 `Simulator` / `Vehicle` / `Network`，不写任何状态；
//! 数值只在**序列化时**做 4 位四舍五入（原版 `Utils.roundFloat`），绝不回写状态字段，
//! 因此默认轨迹逐字节不变（`traj_diag` 的 CSV 也不经过本模块）。

use serde_json::{Map, Value};

use crate::network::Network;
use crate::sim::{Simulator, Vehicle};

/// 22 个车辆属性的键名，**名称照抄**原版（共识 §1.4 / research §2.11 的 switch case 全集）。
///
/// 顺序即装配时逐键判定的顺序；输出 map 用 `BTreeMap`（serde_json 默认）⇒ 键序字母序，
/// 与收敛前 `getAllVehiclesInfo` 的键序一致。
pub const VEHICLE_ATTRS: [&str; 22] = [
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

/// 4 位四舍五入（原版 `Utils.roundFloat(x, 4)`：`Math.round(x*1e4)/1e4`）。
///
/// **只用于序列化**：不回写 `Vehicle`/`Simulator` 的任何字段，也不进 `traj_diag` 的 CSV。
/// 非有限值原样返回（几何上不可达；避免 `NaN*1e4` 传播出畸形串）。
fn round4(x: f64) -> f64 {
    if !x.is_finite() {
        return x;
    }
    (x * 1e4).round() / 1e4
}

/// 数值属性的 JSON 值（统一走 [`round4`]）。
fn num(x: f64) -> Value {
    Value::from(round4(x))
}

/// `routeEdgeId` 属性（原版 `getRouteEdgeId`）——**双口径**，见 `spike-orig-online.md` §Q7(a)。
///
/// - `route_map` 命中**当前边** → 该边的目标边（原版 `routeMap[current]`）；
/// - 未命中 → 当前路径的终点边（自然车 = 行程终点边；原版在 map 无 key 时保留此值，
///   spike 实测「edge1 上设 `2 3` 后 `routeEdgeId` 仍是 4」）；
/// - 路径已走完（`route` 空）→ `-1`（spike 实测跨到 map 无 key 的边后为 −1）。
///
/// 与前一条的关系：跨边时由路径票（T-106）按 `routeMap[新边]` 重算 `route`，
/// 因此「map 未命中」时 `route.last()` 正是原版此刻保留的那个值。
fn route_edge_id(v: &Vehicle) -> i32 {
    if let Some(t) = v.route_map.get(&v.edge) {
        return *t;
    }
    v.route.last().copied().unwrap_or(-1)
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
        // 原版 `acceleration = (speed - lastSpeed) / timeLength`，即步内加速度
        "acceleration" => num(v.accel),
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

/// 取参数里的字符串列表；`Err` 是原版内层消息（`{key}不是列表类型` / `{key}中包含非字符串类型`）。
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

/// `getMultipleVehiclesInfo`（research §1 #11）：`{id: {attr: value}}`。
///
/// 与既有两个读取命令的差别（原版同）：**任一 id 不存在 ⇒ 整体失败**（不返回部分结果），
/// `attributes` 必须是列表、空列表给空 map、未知键报错。失败串统一
/// `获取车辆信息失败：{内层消息}`。
fn get_multiple_vehicles_info(params: &Value, sim: &Simulator) -> String {
    const PREFIX: &str = "获取车辆信息失败：";
    let ids = match string_list(params, "vehicleIdList") {
        Ok(v) => v,
        Err(e) => return format!("{PREFIX}{e}"),
    };
    let names = match string_list(params, "attributes") {
        Ok(v) => v,
        Err(e) => return format!("{PREFIX}{e}"),
    };
    // 原版先做存在性检查（`failed` 列表），再逐车装配
    let missing: Vec<&str> = ids
        .iter()
        .filter(|id| !sim.vehicles.contains_key(id.as_str()))
        .map(|s| s.as_str())
        .collect();
    if !missing.is_empty() {
        // Java `List.toString()` 形态：`[a, b]`
        return format!("{PREFIX}车辆[{}]不在路网中", missing.join(", "));
    }
    let mut out = Map::new();
    for id in &ids {
        let Some(v) = sim.vehicles.get(id) else { continue };
        match vehicle_attrs(sim, v, &names, AttrMode::Strict) {
            Ok(m) => {
                out.insert(id.clone(), Value::Object(m));
            }
            Err(e) => return format!("{PREFIX}{e}"),
        }
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 车辆实体族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。T-103 只认领 `getMultipleVehiclesInfo`；
/// 其余 22 条由后续票在**本文件内部**登记。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getMultipleVehiclesInfo" => Some(get_multiple_vehicles_info(params, sim)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::network::{CarInput, Road, VehicleType};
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
        assert_eq!(sim.set_type_max_speed(3, 5.0), Some(base));
        for v in [&a, &b] {
            assert_eq!(attrs(&sim, v, &["maxSpeed"])["maxSpeed"], Value::from(5.0));
        }
        // 复原
        sim.set_type_max_speed(3, base);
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
        hit.route_map = BTreeMap::from([(2, 3)]);
        let m = attrs(&sim, &hit, &["routeEdgeId", "nextEdgeId"]);
        assert_eq!(m["routeEdgeId"], Value::from(3), "map 命中走 map 值");
        assert_eq!(m["nextEdgeId"], Value::from(3));

        // (c) map 未命中当前边 → 行程终点边（spike：edge1 上设 '2 3' 后 routeEdgeId 仍 4）
        let mut miss = natural.clone();
        miss.id = "m".to_string();
        miss.edge = 1;
        miss.route = vec![2, 3, 4];
        miss.route_map = BTreeMap::from([(2, 3)]);
        assert_eq!(attrs(&sim, &miss, &["routeEdgeId"])["routeEdgeId"], Value::from(4));

        // (d) 路径已走完 → -1（spike：跨到 map 无 key 的边后为 −1）
        let mut done = natural.clone();
        done.id = "d".to_string();
        done.edge = 3;
        done.route = Vec::new();
        done.route_map = BTreeMap::from([(2, 3)]);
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
        // 不认领的命令 → None（保持既有「请求失败：未实现 <func>」）
        assert!(dispatch("setSingleVehicleSpeed", &serde_json::json!({}), &mut sim).is_none());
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
        assert_eq!(
            got,
            r#"{"acceleration":50.0,"distance":12.5,"lastSpeed":6.5,"length":5.0,"speed":7.0,"width":1.8,"xCoordinate":12.5,"yCoordinate":-1.75}"#
        );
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

}
