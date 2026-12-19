//! Legacy socket 命令族（11 条回合/时钟/RSU/车辆快照命令）的协议语义实现。
//!
//! 传输（accept loop / 行时限 / 写帧）留在 `server.rs`；本模块只做参数解析、
//! 状态操作与响应文本装配，经 `legacy_api::dispatch` 由 `protocol::Family::Legacy` 调用。

use serde_json::Value;

use crate::proto_util::fail_with;
use crate::server_state::ServerState;
use crate::vehicle_api;

// ---------------------------------------------------------------- 失败串（TD-214）

/// 本族失败前缀的唯一组织点，正文由 [`fail_with`] 拼接（TD-214 / 批次 140）。
///
/// 前缀文本是**契约文本**：`proto_smoke.py` 的 211 项断言会逐字节对齐实际输出，
/// 改动任何一个字都是行为差异。本次只把「前缀放哪」从闭包/内联字面量换成 `mod prefix`，
/// **文本一字未改**。
pub(crate) mod prefix {
    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；不带族前缀）。
    ///
    /// 常量本体在 [`crate::proto_util::REQUEST`]，本行只做再导出（与
    /// `people_api` / `obstacle_api` / `detector_api` / `nmv_api` 同处置）。
    pub use crate::proto_util::REQUEST;

    /// `setRsuSpeedLimit` 的族内失败前缀（`legacy_api.rs` 的 `fail` 闭包里内联的文本）。
    pub const RSU_SET_SPEED: &str = "设置RSU目标限速失败：";

    /// **全族前缀表**：`(名字, 文本)`。协议层 `protocol.rs` 的契约审计从这里枚举
    /// （TD-214 / 批次 140）。新增前缀必须同时登记到此表与协议层中央契约清单。
    /// 表内**只放族内前缀**，不含 `REQUEST`（共享前缀由协议层单独断言一次）。
    ///
    /// `#[cfg_attr(not(test), allow(dead_code))]`：本票内唯一消费者是测试，
    /// 而 `^warning:` 的硬门是 0 —— 与 `obstacle.rs:183` / `people.rs:236` / `signal_api.rs` 同处置。
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) const PREFIXES: &[(&str, &str)] = &[("RSU_SET_SPEED", RSU_SET_SPEED)];
}

/// 本族命令处理函数的统一签名：`(参数对象, 服务端共享状态) -> 响应文本`。
pub(crate) type Handler = fn(&Value, &ServerState) -> String;

/// `start`：重置并回「开启仿真成功」。
///
/// 同一臂必须**同时**清空结果记账（spec §4.2「清零」）：上一局的轨迹不得出现在这一局的
/// 结果文件里（原版 clear() 不清 carTrajectoryMap 的泄漏不复刻，CONSENSUS D7(a)）。
fn start(_params: &Value, state: &ServerState) -> String {
    state.reset_round();
    "开启仿真成功".to_string()
}

/// `simulationStep`：推进一步并记录该步采样，回「仿真步进成功」。
///
/// 每步**无条件**记账（`CONSENSUS.md` D3b / `spec.md` §4.2）：采样点在本步 `step()` 返回之后
/// （原版顺序：`vehicleCalculate` → 统计 → 轨迹）。记账是**只读观察**：
/// `ResultRecorder::record_step` 只读 `&Simulator`，不写仿真器任何字段
/// （`src/sim.rs` 全批零 diff）。锁序固定 sim → recorder（全文件同序 ⇒ 不会死锁）。
fn simulation_step(_params: &Value, state: &ServerState) -> String {
    state.step_and_record();
    "仿真步进成功".to_string()
}

/// `simulationRestart`：重置并回「重启仿真成功」。
///
/// 与 `start` 是**两个不同的处理函数**，各自清账（M5 修复轮 M2 的教训：只接一条命令的缺陷
/// 会被另一条的绿灯掩盖 ⇒ 两条都要有自己的断言）。
fn simulation_restart(_params: &Value, state: &ServerState) -> String {
    state.reset_round();
    "重启仿真成功".to_string()
}

/// `getSimulationTime`：返回 time + timeStep，保留 4 位小数（逆向事实，docs/02 §1.5）。
fn get_simulation_time(_params: &Value, state: &ServerState) -> String {
    let t = state.with_sim(|sim| sim.current_time());
    format!("{t:.4}")
}

/// `getSimulationSpeed`：返回 simulationSpeedChange/60（逆向事实，docs/02 §1.5）；
/// 1 倍速 = 1/60 = 0.0166667（Python 端再用它 × time_step 作 sleep）。
fn get_simulation_speed(_params: &Value, _state: &ServerState) -> String {
    "0.016666666666666666".to_string()
}

/// `setRsuSpeedLimit`：协议保真（批次 91 / TD-152，源码 `ClientRequest.java:298-321` +
/// `CommunicationInterface.java:27-37` + `RSUAppLayer.java:104-112`）：
/// 成功串 `设置RSU目标限速成功`；失败串 `设置RSU目标限速失败：{原因}`，原因三条：
/// `RSU does not exist or is inactive: {id}` / `speedLimitKmh must be finite and non-negative`
/// / `RSU has no VSL control zone: {id}`。**提交只记目标**，广播记账在 1 s 相位。
fn set_rsu_speed_limit(params: &Value, state: &ServerState) -> String {
    let rsu_id = params.get("rsuId").and_then(|v| v.as_str()).unwrap_or("");
    let kmh = params.get("speedLimitKmh").and_then(|v| v.as_f64());
    let fail = |msg: String| fail_with(prefix::RSU_SET_SPEED, msg);
    let Some(kmh) = kmh else {
        return fail("speedLimitKmh must be finite and non-negative".to_string());
    };
    if !kmh.is_finite() || kmh < 0.0 {
        return fail("speedLimitKmh must be finite and non-negative".to_string());
    }
    state.with_sim(|sim| {
        if !sim.protocol_rsu_active(&rsu_id) {
            return fail(format!("RSU does not exist or is inactive: {rsu_id}"));
        }
        if !sim.has_vsl_zone() {
            return fail(format!("RSU has no VSL control zone: {rsu_id}"));
        }
        sim.set_rsu_speed_limit(kmh);
        "设置RSU目标限速成功".to_string()
    })
}

/// `getVehicleCount`：当前活动车辆数。
fn get_vehicle_count(_params: &Value, state: &ServerState) -> String {
    let c = state.with_sim(|sim| sim.vehicle_count());
    format!("{c}")
}

/// `getVehicleIdList`：当前活动车辆 id 的 JSON 数组文本。
fn get_vehicle_id_list(_params: &Value, state: &ServerState) -> String {
    state.with_sim(|sim| {
        let ids = sim.protocol_vehicle_ids();
        serde_json::to_string(&ids).unwrap_or_else(|_| "[]".to_string())
    })
}

/// 本族**命令表**：`命令名 → 处理函数`（11 条回合/时钟/RSU/车辆快照命令），
/// [`dispatch`] 的唯一分派来源（T-128H）。
pub(crate) const COMMANDS: &[(&str, Handler)] = &[
    ("start", start),
    ("simulationStep", simulation_step),
    ("simulationRestart", simulation_restart),
    ("getSimulationTime", get_simulation_time),
    ("getSimulationSpeed", get_simulation_speed),
    ("setRsuSpeedLimit", set_rsu_speed_limit),
    ("getRsuReceivedBsms", handle_get_bsms),
    ("getAllVehiclesInfo", handle_get_all_vehicles),
    ("getVehicleCount", get_vehicle_count),
    ("getVehicleIdList", get_vehicle_id_list),
    ("getSingleVehicleInfo", handle_get_single_vehicle),
];

/// 认领 11 条 legacy 命令并返回响应文本；不认领返回 `None`（查 [`COMMANDS`] 表）。
pub fn dispatch(func: &str, params: &Value, state: &ServerState) -> Option<String> {
    let (_, handler) = COMMANDS.iter().find(|(name, _)| *name == func)?;
    Some(handler(params, state))
}

const MAX_BSM_PER_RESPONSE: usize = 2000;

/// getRsuReceivedBsms：返回符合 Python 端契约的 dict。
/// 需要的字段：rsuId, lastEventTimeSeconds, firstAvailableSequence, nextSequence,
/// truncated, messages[list of {sequence,vehicleId,generationTimeSeconds,receiveTimeSeconds,x,y,
/// vxMs,vyMs,speedMs,headingRad,accelerationMs2}],
/// hasTargetSpeedLimit, targetSpeedLimitKmh, hasBroadcast, lastBroadcastSpeedLimitKmh, lastBroadcastTimeSeconds
///
/// **协议保真（批次 90 / TD-151，源码 `CommunicationInterface.java:31-37` +
/// `RSUAppLayer.java:67-102` + `ReceivedBsmRecord.java:14,41-56`）**：
/// - `rsuId` 未知/停用 ⇒ 原版错误串 `RSU does not exist or is inactive: {id}`；
/// - `afterSequence` 越界（> 已发出的最后一条）⇒ 原版错误串
///   `Invalid BSM cursor; reset afterSequence to 0 for a new simulation`；
/// - `attributes` 非列表 ⇒ `attributes不是列表类型`；未知属性 ⇒ `未知BSM属性：{a}`；
/// - `firstAvailableSequence` / `truncated` 按缓存头算（不再恒 1 / 恒 false）。
/// BSM 的 11 项属性：名字与取值函数同一张表（批次 127 / T-127D）。
///
/// 原版属性集是 `ReceivedBsmRecord.java:14` 的 11 个字段；白名单与消息投影
/// 共用本表 ⇒ 加字段不会出现「校验通过但投影忘写、客户端静默缺键」。
const BSM_FIELDS: [(&str, fn(&crate::sim::Bsm) -> Value); 11] = [
    ("sequence", |b| Value::from(b.sequence)),
    ("vehicleId", |b| Value::from(b.vehicle_id.clone())),
    ("generationTimeSeconds", |b| Value::from(b.generation_time)),
    ("receiveTimeSeconds", |b| Value::from(b.receive_time)),
    ("x", |b| Value::from(b.x)),
    ("y", |b| Value::from(b.y)),
    ("vxMs", |b| Value::from(b.vx)),
    ("vyMs", |b| Value::from(b.vy)),
    ("speedMs", |b| Value::from(b.speed_ms)),
    ("headingRad", |b| Value::from(b.heading)),
    ("accelerationMs2", |b| Value::from(b.accel)),
];

fn handle_get_bsms(params: &serde_json::Value, state: &ServerState) -> String {
    let rsu_id = params.get("rsuId").and_then(|v| v.as_str()).unwrap_or("RSU_1").to_string();
    state.with_sim(|sim| {
    if !sim.protocol_rsu_active(&rsu_id) {
        return format!("RSU does not exist or is inactive: {rsu_id}");
    }
    let after = params.get("afterSequence").and_then(|v| v.as_u64()).unwrap_or(0);
    if after > sim.last_bsm_sequence() {
        return "Invalid BSM cursor; reset afterSequence to 0 for a new simulation".to_string();
    }
    let attributes: Vec<String> = match params.get("attributes") {
        None => Vec::new(),
        Some(v) => match v.as_array() {
            None => return "attributes不是列表类型".to_string(),
            Some(arr) => arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect(),
        },
    };
    if let Some(bad) = attributes
        .iter()
        .find(|a| !BSM_FIELDS.iter().any(|(name, _)| name == &a.as_str()))
    {
        return format!("未知BSM属性：{bad}");
    }
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let first_available = sim.first_available_bsm_sequence();
    let mut msgs: Vec<serde_json::Value> = Vec::new();
    let mut last_seq = after;
    for b in sim.bsms_after(after) {
        let mut m = serde_json::Map::new();
        for (field, value_of) in BSM_FIELDS {
            if wants(field) {
                m.insert(field.into(), value_of(b));
            }
        }
        last_seq = b.sequence;
        msgs.push(serde_json::Value::Object(m));
        if msgs.len() >= MAX_BSM_PER_RESPONSE {
            break;
        }
    }
    // nextSequence == 最后一条的 sequence（Python 端强校验）；无新消息时保持 cursor
    let next_seq = last_seq;
    let rsu = sim.rsu_status();

    let mut out = serde_json::Map::new();
    out.insert("rsuId".into(), rsu_id.into());
    out.insert("lastEventTimeSeconds".into(), sim.current_time().into());
    out.insert("firstAvailableSequence".into(), first_available.into());
    out.insert("nextSequence".into(), next_seq.into());
    // truncated = 请求起点之前的记录已被缓存淘汰（原版 `afterSequence < firstSequence - 1`）
    out.insert("truncated".into(), (after + 1 < first_available).into());
    out.insert("messages".into(), serde_json::Value::Array(msgs));
    out.insert("hasTargetSpeedLimit".into(), rsu.has_target.into());
    if rsu.has_target {
        out.insert("targetSpeedLimitKmh".into(), rsu.target_kmh.into());
    }
    out.insert("hasBroadcast".into(), rsu.has_broadcast.into());
    if rsu.has_broadcast {
        out.insert("lastBroadcastSpeedLimitKmh".into(), rsu.last_broadcast_kmh.into());
        out.insert("lastBroadcastTimeSeconds".into(), rsu.last_broadcast_time.into());
    }
    serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
    })
}

/// getAllVehiclesInfo：返回 {vehicleId: {attributes...}} dict
///
/// 属性装配走 `vehicle_api::vehicle_attrs`（22 属性唯一实现）；`attributes` 为空 = 全量、
/// 未知键静默忽略（既有命令口径，属 Q-A 的 B 半，本批不改）。
fn handle_get_all_vehicles(params: &serde_json::Value, state: &ServerState) -> String {
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();

    state.with_sim(|sim| {
        let mut out = serde_json::Map::new();
        for (id, v) in sim.protocol_vehicles() {
            let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
                .unwrap_or_default();
            out.insert(id.clone(), serde_json::Value::Object(m));
        }
        serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
    })
}

/// getSingleVehicleInfo：返回单辆车 dict
///
/// 属性装配走 `vehicle_api::vehicle_attrs`（22 属性唯一实现，与
/// `getAllVehiclesInfo` / `getMultipleVehiclesInfo` 同一份）；未知键静默忽略、
/// `attributes` 为空 = 全量（既有命令口径）。「车不存在」的旧串保持原样（B 半不改）。
fn handle_get_single_vehicle(params: &serde_json::Value, state: &ServerState) -> String {
    let vid = params.get("vehicleId").and_then(|v| v.as_str()).unwrap_or("").to_string();
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();

    state.with_sim(|sim| {
        let Some(v) = sim.protocol_vehicle(&vid) else {
            return fail_with(prefix::REQUEST, "车辆不存在");
        };
        let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
            .unwrap_or_default();
        serde_json::to_string(&serde_json::Value::Object(m)).unwrap_or_else(|_| "{}".to_string())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{LaneInfo, Network, Road, Rsu};
    use crate::result_api::test_support::TempDir;
    use crate::sim::{Bsm, Simulator};

    fn net_with_rsu_and_accel_lane() -> Network {
        let mut net = Network::default();
        net.rsu = Some(Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 1000.0,
            road_no: 3,
            enabled: true,
        });
        net.roads.insert(
            3,
            Road {
                edge: 3,
                length: 100.0,
                lane_num: 1,
                width: 3.5,
                points: vec![(0.0, 0.0), (100.0, 0.0)],
                lane_widths: vec![3.5],
                lane_numbers: vec![1],
                lanes: vec![LaneInfo {
                    no: 1,
                    width: 3.5,
                    speed: 30.0,
                    acceleration: true,
                    solid_left: Vec::new(),
                    solid_right: Vec::new(),
                    node_id: 0,
                }],
                speed_limit: 30.0,
                name: String::new(),
            },
        );
        net.edge_order = vec![3];
        net
    }

    fn state_and_dir(net: Network) -> (std::sync::Arc<ServerState>, TempDir) {
        let tmp = TempDir::new("legacy");
        let state = std::sync::Arc::new(ServerState::new(Simulator::new(net, 0.1), tmp.path()));
        (state, tmp)
    }

    fn ask(state: &ServerState, func: &str, params: &str) -> Option<String> {
        let req = format!(r#"{{"clientRequestFunction":"{func}","clientRequestParameter":{params}}}"#);
        let v: Value = serde_json::from_str(&req).expect("valid test json");
        dispatch(
            v["clientRequestFunction"].as_str().unwrap(),
            &v["clientRequestParameter"],
            state,
        )
    }

    #[test]
    fn simulation_speed_and_time_texts_are_locked() {
        let (state, _tmp) = state_and_dir(Network::default());
        assert_eq!(
            ask(&state, "getSimulationSpeed", "{}").as_deref(),
            Some("0.016666666666666666"),
            "getSimulationSpeed 逐字契约（Python 端 sleep 依赖）"
        );
        assert_eq!(
            ask(&state, "getSimulationTime", "{}").as_deref(),
            Some("0.0000"),
            "初始仿真时刻 4 位文本"
        );
    }

    #[test]
    fn get_single_vehicle_info_missing_vehicle_returns_legacy_error() {
        let (state, _tmp) = state_and_dir(Network::default());
        assert_eq!(
            ask(&state, "getSingleVehicleInfo", r#"{"vehicleId":"nope"}"#).as_deref(),
            Some("请求失败：车辆不存在"),
            "getSingleVehicleInfo 缺失车的旧串"
        );
    }

    #[test]
    fn set_rsu_speed_limit_success_submits_target() {
        let (state, _tmp) = state_and_dir(net_with_rsu_and_accel_lane());
        assert_eq!(
            ask(&state, "setRsuSpeedLimit", r#"{"rsuId":"RSU_1","speedLimitKmh":60}"#).as_deref(),
            Some("设置RSU目标限速成功"),
            "合法提交必须返回成功串"
        );
        let status = state.test_sim().rsu_status();
        assert!(status.has_target, "提交后 hasTargetSpeedLimit 必须为真");
        assert_eq!(status.target_kmh, 60.0, "提交只记目标值");
        assert!(!status.has_broadcast, "广播记账必须留到 1 s 相位（TD-152）");
    }

    #[test]
    fn get_rsu_received_bsms_projects_messages_attributes_and_status() {
        let (state, _tmp) = state_and_dir(net_with_rsu_and_accel_lane());
        {
            let mut sim = state.test_sim();
            sim.seed_bsms([Bsm {
                sequence: 1,
                vehicle_id: "v1".to_string(),
                generation_time: 0.1,
                receive_time: 0.2,
                x: 1.5,
                y: 2.5,
                speed_ms: 3.0,
                vx: 4.0,
                vy: 5.0,
                heading: 6.0,
                accel: 7.0,
            }]);
            sim.set_rsu_speed_limit(45.0);
            for _ in 0..10 {
                sim.step();
            }
        }
        let resp = ask(
            &state,
            "getRsuReceivedBsms",
            r#"{"rsuId":"RSU_1","afterSequence":0,"attributes":["sequence","vehicleId","vxMs"]}"#,
        )
        .expect("legacy 认领");
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(v["firstAvailableSequence"], 1);
        assert_eq!(v["nextSequence"], 1);
        assert_eq!(v["truncated"], false);
        assert_eq!(v["hasTargetSpeedLimit"], true);
        assert_eq!(v["targetSpeedLimitKmh"], 45.0);
        assert_eq!(v["hasBroadcast"], true);
        assert_eq!(v["lastBroadcastSpeedLimitKmh"], 45.0);
        let msg = &v["messages"][0];
        let obj = msg.as_object().expect("消息对象");
        assert_eq!(obj.len(), 3, "attributes 子集只投影请求的 3 个键：{obj:?}");
        assert_eq!(obj["sequence"], 1);
        assert_eq!(obj["vehicleId"], "v1");
        assert_eq!(obj["vxMs"], 4.0);

        let all = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":0}"#)
            .expect("legacy 认领");
        let all_v: Value = serde_json::from_str(&all).expect("合法 JSON");
        let all_obj = all_v["messages"][0].as_object().expect("全量消息对象");
        assert_eq!(all_obj.len(), 11, "全量投影恰好 11 项属性：{all_obj:?}");
        assert_eq!(all_obj["generationTimeSeconds"], 0.1);
        assert_eq!(all_obj["headingRad"], 6.0);
        assert_eq!(all_obj["accelerationMs2"], 7.0);
    }

    /// `afterSequence` 是**排他游标**（原版 `ReceivedBsmRecord.sequence > afterSequence`）。
    ///
    /// 回归背景（批次 110 / T-110B）：把 `bsms_after` 的比较从 `>` 改成 `>=` 后
    /// **全部既有测试仍绿** —— 既有 BSM 测试只放 1 条消息、且只从 `afterSequence=0` 读，
    /// 游标的「排他」语义从未被任何断言碰到。本测试用 3 条消息 + 三个游标位置把语义钉死：
    /// 把 `>` 改成 `>=` ⇒ 第一条断言（只应剩 1 条）变红；把 `nextSequence` 的
    /// 「无新消息时保持 cursor」改掉 ⇒ 第二条断言变红。
    #[test]
    fn bsm_cursor_is_exclusive_and_next_sequence_holds_when_no_new_messages() {
        let (state, _tmp) = state_and_dir(net_with_rsu_and_accel_lane());
        {
            let mut sim = state.test_sim();
            sim.seed_bsms((1..=3u64).map(|seq| Bsm {
                sequence: seq,
                vehicle_id: format!("v{seq}"),
                generation_time: seq as f64 / 10.0,
                receive_time: seq as f64 / 10.0,
                x: seq as f64,
                y: 0.0,
                speed_ms: 10.0,
                vx: 10.0,
                vy: 0.0,
                heading: 0.0,
                accel: 0.0,
            }));
        }

        // 游标 = 2 ⇒ 只应返回第 3 条（排他：不含 2）。
        let mid = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":2}"#)
            .expect("legacy 认领");
        let mid_v: Value = serde_json::from_str(&mid).expect("合法 JSON");
        let seqs: Vec<u64> = mid_v["messages"]
            .as_array()
            .expect("messages 是列表")
            .iter()
            .map(|m| m["sequence"].as_u64().expect("sequence 是整数"))
            .collect();
        assert_eq!(seqs, vec![3], "afterSequence 必须排他：只返回严格大于游标的记录");
        assert_eq!(mid_v["nextSequence"], 3, "有消息时 nextSequence = 最后一条的 sequence");

        // 游标 = 3（已读到末尾）⇒ 无新消息，nextSequence 保持 cursor。
        let end = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":3}"#)
            .expect("legacy 认领");
        let end_v: Value = serde_json::from_str(&end).expect("合法 JSON");
        assert_eq!(end_v["messages"].as_array().map(|a| a.len()), Some(0), "末尾之后无消息");
        assert_eq!(end_v["nextSequence"], 3, "无新消息时 nextSequence 保持请求游标");
    }
}
