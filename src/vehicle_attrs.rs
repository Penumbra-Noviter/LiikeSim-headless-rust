//! 车辆**属性投影**的唯一实现（批次 133 / T-133A 自 `vehicle_api.rs` 抽出）。
//!
//! 只做一件事：把一辆车的当前状态投影成协议口径的 22 个属性（`VEHICLE_ATTRS`），
//! 以及它们的请求语义（`AttrMode`：空列表 / 未知键）。**不含任何命令解析、不含 dispatch**。
//!
//! 为什么它是独立 module（而不是 `vehicle_api` 的私有段）：
//! 22 个属性的口径是**两个 adapter 共用**的一份契约 —— `vehicle_api` 的 23 条命令与
//! `legacy_api` 的 11 条命令都调 [`vehicle_attrs`]（后者经 `vehicle_api::vehicle_attrs`
//! 重导出）。按「一个 adapter 是假 seam、两个 adapter 才是真 seam」，这里是一个真实 seam：
//! 它的 interface 就是 `vehicle_attrs(sim, v, names, mode)`，测试直接打它，不经过 dispatch。
//!
//! **两条不变量（原样继承）**：
//! 1. **只读**：只在序列化时做 4 位四舍五入（原版 `Utils.roundFloat`），绝不回写
//!    `Simulator` / `Vehicle` 字段；写入只发生在 `set*` 命令（T-104 起）。
//! 2. **默认路径零影响**：不调用即无行为 ⇒ `traj_diag` 的 CSV 逐字节不变。

use serde_json::{Map, Value};

use crate::attr_query::check_known;
use crate::java_number::round_double;
use crate::sim::{RouteEdge, Simulator, Vehicle};

/// 22 个车辆属性的键名，**名称照抄**原版（共识 §1.4 / research §2.11 的 switch case 全集）。
///
/// 顺序即装配时逐键判定的顺序；输出 map 用 `BTreeMap`（serde_json 默认）⇒ 键序字母序，
/// 与收敛前 `getAllVehiclesInfo` 的键序一致。
///
/// `pub(crate)`：`vehicle_api` 的测试按同一张清单断言「恰 22 键」，避免在测试里另抄一份名单。
pub(crate) const VEHICLE_ATTRS: [&str; 22] = [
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

// 4 位四舍五入（`Utils.roundDouble(x, 4)`）的**唯一实现处是
// [`crate::java_number::round_double`]**（TD-53）。本模块原有的私有副本 `round4`
// （连同它专用的 `JAVA_LONG_MAX_AS_F64` 常量）已删除 —— 它与 `lane_api` 的 `laneLength`
// 副本、`proto_util` 的第三个副本是同一条 Java 函数的三份拷贝，本票把三份收成一份。
//
// 该入口的语义**逐条**记在 `java_number::round_double` 的表头上（`Math.round(double)`
// 返回 `long` ⇒ 饱和 `±2^63`；`NaN ⇒ 0`；半值向 +∞），此处不重复 —— 重复的语义描述
// 正是本票要消灭的东西。仍留在本文件的两条**本模块**事实：
// - **只用于序列化**：不回写 `Vehicle`/`Simulator` 的任何字段，也不进 `traj_diag` 的 CSV；
// - **溢出是可观测的协议行为**：原版在线探针实测 `speed:1e308` 一步后
//   `{"acceleration":9.223372036854776E14,...,"speed":9.223372036854776E14}`
//   （`.scratch/td-burndown/evidence/probe-orig.md` §TD-30；钳制阈值落在 `9e14` 不钳 /
//   `9.3e14` 钳之间，与 `Long.MAX_VALUE/1e4` 的预测一致）。旧注释称「原版 Gson 输出
//   `Infinity` 字面量、与本实现 `null` 同属不可用态」——**该记载已被实测推翻（两半都错）**，
//   不要再据此把溢出值放回 `null`。

/// 数值属性的 JSON 值（统一走 [`round_double`]，long 饱和）。
///
/// 有限性与饱和都由 [`round_double`] 兜住：本函数**永远不会**产出 `null`，因此「值本身无法用
/// JSON 表达」不再是任何属性的终态（原版 `Math.round` 钳制已在此复刻）。
///
/// `pub(crate)`：`vehicle_api` 的统计类命令（`getAllVehiclesStatistics`）也按同一口径做
/// 4 位舍入 + long 饱和，复用这一处实现，避免第二份舍入口径。
pub(crate) fn num(x: f64) -> Value {
    Value::from(round_double(x, 4))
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

/// 单个属性的 JSON 值（22 分支的唯一实现点）。
///
/// 数值一律 [`round_double`]（`decimal_places = 4`）；`isTransfer` 是**整数 0/1**（原版是 `Integer`，不是 bool）。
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
        "acceleration" => num(sim.protocol_vehicle_acceleration(v)),
        "isTransfer" => Value::from(if p.is_transfer { 1 } else { 0 }),
        "edgeId" => Value::from(p.edge),
        "laneId" => Value::from(p.lane),
        "position" => num(p.pos),
        // 换道横向偏移（不在换道中 = 0.0）
        "lateralOffset" => num(v.change.map(|c| c.offset).unwrap_or(0.0)),
        "xCoordinate" => num(sim.protocol_vehicle_xy(v).0),
        "yCoordinate" => num(sim.protocol_vehicle_xy(v).1),
        // 本路网 `startHeight = endHeight = 0`，且 `network.rs` 不解析高度
        "zCoordinate" => num(0.0),
        // 段方向角唯一实现点在 `geom`（TD-31 同族收敛）：未知边回落 0.0。
        "angle" => num(sim.protocol_vehicle_angle_deg(v)),
        "routeEdgeId" => Value::from(route_edge_id(v)),
        "nextEdgeId" => Value::from(next_edge_id(v)),
        // 假设 A2（已由 spike 在线验证）：本路网恒为空数组，按原版 Gson 语义发 JSON `[]`
        "targetLaneIdList" => Value::Array(Vec::new()),
        "distance" => num(v.distance),
        "length" => num(v.params.length),
        "width" => num(v.params.width),
        // **共享可变值**（VSL / `setSingleVehicleMaxSpeed` 写同一张表）；表里没有则回落 XML 常量
        "maxSpeed" => num(sim.protocol_vehicle_max_speed(v)),
        "maxAccel" => num(v.params.max_accel),
        "maxDecel" => num(v.params.max_decel),
        "vehicleType" => Value::from(sim.protocol_vehicle_type_class_name(v.params.type_id)),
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
    if mode == AttrMode::Strict {
        check_known(names, &VEHICLE_ATTRS, "车辆")?;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;

    /// 测试用「直接摆车」：与 `vehicle_api` 测试里的 `put_vehicle` 同一套字面量口径
    /// （自然车来源、不延迟加速、无换道/路径计划）。
    fn vehicle_at(edge: i32, lane: i32, pos: f64) -> Vehicle {
        use crate::sim::{SpawnHold, VehicleParams};
        Vehicle {
            id: "v".to_string(),
            edge,
            lane,
            pos,
            conn: None,
            conn_t0: 0.0,
            speed: 7.0,
            accel: 0.0,
            last_speed: 7.0,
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
            route_map: std::collections::BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            spawn_hold: SpawnHold::NaturalSpawn(0),
            ped_stopped_frame_count: 0,
            frozen: false,
        }
    }

    /// **直测 seam（不经 dispatch）**：22 属性的键集合与顺序契约由清单本身给出；
    /// 这里断言「清单 22 项 + 无重复 + **直呼 `vehicle_attrs` 的装配结果**与清单键集合一致」。
    #[test]
    fn vehicle_attrs_keys_match_the_declared_list() {
        assert_eq!(VEHICLE_ATTRS.len(), 22, "22 属性清单长度");
        let mut uniq: Vec<&str> = VEHICLE_ATTRS.to_vec();
        uniq.sort_unstable();
        uniq.dedup();
        assert_eq!(uniq.len(), 22, "清单内不得有重复键");

        // 直呼 seam（不经 dispatch）：Legacy + 空列表 = 全量 22 键。
        let sim = Simulator::new(Network::default(), 0.1);
        let v = vehicle_at(1, 1, 0.0);
        let all =
            vehicle_attrs(&sim, &v, &[], AttrMode::Legacy).expect("Legacy 空列表应装全量");
        let mut got: Vec<&str> = all.keys().map(String::as_str).collect();
        got.sort_unstable();
        assert_eq!(got, uniq, "装配键集合必须与 22 属性清单逐键一致");

        // Strict 只装配被请求的键；未知键 → Err（内层消息，前缀由调用方补）。
        let one = vehicle_attrs(&sim, &v, &["speed".to_string()], AttrMode::Strict)
            .expect("Strict 已知键应成功");
        assert_eq!(
            one.keys().map(String::as_str).collect::<Vec<_>>(),
            vec!["speed"],
            "Strict 只装配请求的键"
        );
        assert!(
            vehicle_attrs(&sim, &v, &["nope".to_string()], AttrMode::Strict).is_err(),
            "Strict 未知键必须报错"
        );
    }

    /// `placement` 的两种相位口径：连接器相位保留上游 edge/lane 且 `isTransfer = 1`。
    #[test]
    fn placement_keeps_upstream_edge_on_connector_phase() {
        use crate::sim::Conn;
        let mut v = vehicle_at(7, 2, -3.5);
        v.conn = Some(Conn {
            from_edge: 5,
            from_lane: 1,
            to_edge: 7,
            to_lane: 2,
            len: 10.0,
        });
        let p = placement(&v);
        assert_eq!((p.edge, p.lane), (5, 1), "连接器相位取上游 edge/lane");
        assert!(p.is_transfer);
        assert!((p.pos - 6.5).abs() < 1e-9, "pos = -3.5 + 10.0");

        v.conn = None;
        v.pos = 3.5;
        let p = placement(&v);
        assert_eq!((p.edge, p.lane), (7, 2), "路段相位取自身 edge/lane");
        assert!(!p.is_transfer);
        assert!((p.pos - 3.5).abs() < 1e-9);
    }

    /// `nextEdgeId` 无下一跳 ⇒ `-1`；有 ⇒ `route[0]`。
    #[test]
    fn next_edge_id_falls_back_to_minus_one() {
        let mut v = vehicle_at(1, 1, 0.0);
        assert_eq!(next_edge_id(&v), -1);
        v.route = vec![9, 10];
        assert_eq!(next_edge_id(&v), 9);
    }
}
