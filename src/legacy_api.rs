//! Legacy socket 命令族（11 条回合/时钟/RSU/车辆快照命令）的协议语义实现。
//!
//! 传输（accept loop / 行时限 / 写帧）留在 `server.rs`；本模块只做参数解析、
//! 状态操作与响应文本装配，经 `legacy_api::dispatch` 由 `protocol::Family::Legacy` 调用。

use serde_json::Value;

use crate::server_state::ServerState;
use crate::vehicle_api;

/// 认领 11 条 legacy 命令并返回响应文本；不认领返回 `None`。
pub fn dispatch(func: &str, params: &Value, state: &ServerState) -> Option<String> {
    Some(match func {
        "start" => {
            // 重置并回 "开启仿真成功"。同一臂必须**同时**清空结果记账（spec §4.2「清零」）：
            // 上一局的轨迹不得出现在这一局的结果文件里（原版 clear() 不清 carTrajectoryMap 的
            // 泄漏不复刻，CONSENSUS D7(a)）。
            state.sim.lock().unwrap().reset();
            state.recorder.lock().unwrap().clear();
            "开启仿真成功".to_string()
        }
        "simulationStep" => {
            // 每步**无条件**记账（`CONSENSUS.md` D3b / `spec.md` §4.2）：采样点在本步
            // `step()` 返回之后（原版顺序：`vehicleCalculate` → 统计 → 轨迹）。
            // 记账是**只读观察**：`ResultRecorder::record_step` 只读 `&Simulator`，
            // 不写仿真器任何字段（`src/sim.rs` 全批零 diff）。
            // 锁序固定 sim → recorder（全文件同序 ⇒ 不会死锁）。
            let mut sim = state.sim.lock().unwrap();
            sim.step();
            state.recorder.lock().unwrap().record_step(&sim);
            drop(sim);
            "仿真步进成功".to_string()
        }
        "simulationRestart" => {
            // 与 `start` 是**两个不同的匹配臂**，各自清账（M5 修复轮 M2 的教训：
            // 只接一条臂的缺陷会被另一条的绿灯掩盖 ⇒ 两条都要有自己的断言）。
            state.sim.lock().unwrap().reset();
            state.recorder.lock().unwrap().clear();
            "重启仿真成功".to_string()
        }
        "getSimulationTime" => {
            // 逆向事实（docs/02 §1.5）：返回 time + timeStep，保留 4 位小数
            let t = state.sim.lock().unwrap().current_time();
            format!("{t:.4}")
        }
        "getSimulationSpeed" => {
            // 逆向事实（docs/02 §1.5）：返回 simulationSpeedChange/60，
            // 1 倍速 = 1/60 = 0.0166667（Python 端再用它 × time_step 作 sleep）
            "0.016666666666666666".to_string()
        }
        "setRsuSpeedLimit" => {
            // 协议保真（批次 91 / TD-152，源码 `ClientRequest.java:298-321` +
            // `CommunicationInterface.java:27-37` + `RSUAppLayer.java:104-112`）：
            // 成功串 `设置RSU目标限速成功`；失败串 `设置RSU目标限速失败：{原因}`，原因三条：
            //   `RSU does not exist or is inactive: {id}` / `speedLimitKmh must be finite and non-negative`
            //   / `RSU has no VSL control zone: {id}`。**提交只记目标**，广播记账在 1 s 相位。
            let rsu_id = params.get("rsuId").and_then(|v| v.as_str()).unwrap_or("");
            let kmh = params.get("speedLimitKmh").and_then(|v| v.as_f64());
            let fail = |msg: String| format!("设置RSU目标限速失败：{msg}");
            let Some(kmh) = kmh else {
                return Some(fail("speedLimitKmh must be finite and non-negative".to_string()));
            };
            if !kmh.is_finite() || kmh < 0.0 {
                return Some(fail("speedLimitKmh must be finite and non-negative".to_string()));
            }
            let mut sim = state.sim.lock().unwrap();
            let rsu_ok = sim
                .net
                .rsu
                .as_ref()
                .map(|r| r.enabled && r.name == rsu_id)
                .unwrap_or(false);
            if !rsu_ok {
                return Some(fail(format!("RSU does not exist or is inactive: {rsu_id}")));
            }
            if !sim.has_vsl_zone() {
                return Some(fail(format!("RSU has no VSL control zone: {rsu_id}")));
            }
            sim.set_rsu_speed_limit(kmh);
            "设置RSU目标限速成功".to_string()
        }
        "getRsuReceivedBsms" => handle_get_bsms(params, state),
        "getAllVehiclesInfo" => handle_get_all_vehicles(params, state),
        "getVehicleCount" => {
            let c = state.sim.lock().unwrap().vehicle_count();
            format!("{c}")
        }
        "getVehicleIdList" => {
            let ids: Vec<String> = state.sim.lock().unwrap().vehicles.keys().cloned().collect();
            serde_json::to_string(&ids).unwrap_or_else(|_| "[]".to_string())
        }
        "getSingleVehicleInfo" => handle_get_single_vehicle(params, state),
        _ => return None,
    })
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
fn handle_get_bsms(params: &serde_json::Value, state: &ServerState) -> String {
    // 原版 11 项属性（`ReceivedBsmRecord.java:14`）。
    const BSM_ATTRS: [&str; 11] = [
        "sequence", "vehicleId", "generationTimeSeconds", "receiveTimeSeconds", "x", "y",
        "vxMs", "vyMs", "speedMs", "headingRad", "accelerationMs2",
    ];
    let rsu_id = params.get("rsuId").and_then(|v| v.as_str()).unwrap_or("RSU_1").to_string();
    let sim = state.sim.lock().unwrap();
    let rsu_ok = sim
        .net
        .rsu
        .as_ref()
        .map(|r| r.enabled && r.name == rsu_id)
        .unwrap_or(false);
    if !rsu_ok {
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
    if let Some(bad) = attributes.iter().find(|a| !BSM_ATTRS.contains(&a.as_str())) {
        return format!("未知BSM属性：{bad}");
    }
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let first_available = sim.first_available_bsm_sequence();
    let mut msgs: Vec<serde_json::Value> = Vec::new();
    let mut last_seq = after;
    for b in sim.bsms_after(after) {
        let mut m = serde_json::Map::new();
        if wants("sequence") { m.insert("sequence".into(), b.sequence.into()); }
        if wants("vehicleId") { m.insert("vehicleId".into(), b.vehicle_id.clone().into()); }
        if wants("generationTimeSeconds") { m.insert("generationTimeSeconds".into(), b.generation_time.into()); }
        if wants("receiveTimeSeconds") { m.insert("receiveTimeSeconds".into(), b.receive_time.into()); }
        if wants("x") { m.insert("x".into(), b.x.into()); }
        if wants("y") { m.insert("y".into(), b.y.into()); }
        if wants("vxMs") { m.insert("vxMs".into(), b.vx.into()); }
        if wants("vyMs") { m.insert("vyMs".into(), b.vy.into()); }
        if wants("speedMs") { m.insert("speedMs".into(), b.speed_ms.into()); }
        if wants("headingRad") { m.insert("headingRad".into(), b.heading.into()); }
        if wants("accelerationMs2") { m.insert("accelerationMs2".into(), b.accel.into()); }
        last_seq = b.sequence;
        msgs.push(serde_json::Value::Object(m));
        if msgs.len() >= MAX_BSM_PER_RESPONSE {
            break;
        }
    }
    // nextSequence == 最后一条的 sequence（Python 端强校验）；无新消息时保持 cursor
    let next_seq = last_seq;
    let (has_target, target_kmh, has_bcast, last_bcast_kmh, last_bcast_time) = sim.rsu_status();

    let mut out = serde_json::Map::new();
    out.insert("rsuId".into(), rsu_id.into());
    out.insert("lastEventTimeSeconds".into(), sim.current_time().into());
    out.insert("firstAvailableSequence".into(), first_available.into());
    out.insert("nextSequence".into(), next_seq.into());
    // truncated = 请求起点之前的记录已被缓存淘汰（原版 `afterSequence < firstSequence - 1`）
    out.insert("truncated".into(), (after + 1 < first_available).into());
    out.insert("messages".into(), serde_json::Value::Array(msgs));
    out.insert("hasTargetSpeedLimit".into(), has_target.into());
    if has_target {
        out.insert("targetSpeedLimitKmh".into(), target_kmh.into());
    }
    out.insert("hasBroadcast".into(), has_bcast.into());
    if has_bcast {
        out.insert("lastBroadcastSpeedLimitKmh".into(), last_bcast_kmh.into());
        out.insert("lastBroadcastTimeSeconds".into(), last_bcast_time.into());
    }
    serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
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

    let sim = state.sim.lock().unwrap();
    let mut out = serde_json::Map::new();
    for (id, v) in &sim.vehicles {
        let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
            .unwrap_or_default();
        out.insert(id.clone(), serde_json::Value::Object(m));
    }
    serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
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

    let sim = state.sim.lock().unwrap();
    let Some(v) = sim.vehicles.get(&vid) else {
        return "请求失败：车辆不存在".to_string();
    };
    let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
        .unwrap_or_default();
    serde_json::to_string(&serde_json::Value::Object(m)).unwrap_or_else(|_| "{}".to_string())
}
