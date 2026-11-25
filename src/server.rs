//! Socket 兼容层：模拟 LiikeSim 的教学 Socket 接口，使现有 Python 训练程序
//! 零改动接入 headless 仿真内核。
//!
//! 协议：TCP, JSON 单行
//!   req: {"clientRequestFunction": "...", "clientRequestParameter": {...}}\n
//!   resp: 纯文本（如 "仿真步进成功"）或 JSON 单行（如 getRsuReceivedBsms 返回 dict）

use std::collections::HashMap;
use std::fs::OpenOptions;
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;
use std::sync::{Arc, Mutex};

use crate::network::load_network;
use crate::sim::Simulator;

type SharedSim = Arc<Mutex<Simulator>>;

/// 落盘请求日志（调试用，默认关闭）。设置环境变量 `LIIKESIM_LOG_REQ=1` 开启。
fn log_req(req: &str, resp: &str) {
    if std::env::var("LIIKESIM_LOG_REQ").map(|v| v != "1").unwrap_or(true) {
        return;
    }
    let path = Path::new(r"D:\Desktop\ai-course\liikesim-rs\_req.log");
    if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(f, "REQ {} => RESPLEN {} RESP {}", req.chars().take(80).collect::<String>(),
                         resp.len(), resp.chars().take(80).collect::<String>());
        let _ = f.flush();
    }
}

/// 启动 socket 服务并阻塞（单客户端）。net_path 为路网 XML，dt 为仿真步长。
pub fn serve(net_path: &Path, dt: f64, port: u16) -> Result<(), String> {
    let net = load_network(net_path)?;
    let sim = Arc::new(Mutex::new(Simulator::new(net, dt)));
    let listener = TcpListener::bind(("127.0.0.1", port)).map_err(|e| format!("bind {port}: {e}"))?;
    println!("[liikesim-rs] listening on 127.0.0.1:{port}");
    for stream in listener.incoming() {
        match stream {
            Ok(s) => {
                println!("[liikesim-rs] client connected");
                let _ = handle_client(s, sim.clone());
                println!("[liikesim-rs] client disconnected");
            }
            Err(e) => eprintln!("[liikesim-rs] accept error: {e}"),
        }
    }
    Ok(())
}

fn handle_client(mut stream: TcpStream, sim: SharedSim) -> std::io::Result<()> {
    // 关键：关闭 Nagle 算法。否则内核会把小响应攒包合并发送，
    // 客户端 `recv()` 可能一次拿到多条响应，与「一请求一响应」假设冲突。
    // 原版 Java 侧每条 flush 即发（OutputStreamWriter + newLine + flush 的默认行为下，
    // 小包通常单独发送），这里显式 set_nodelay 对齐。
    stream.set_nodelay(true)?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    loop {
        line.clear();
        let n = match reader.read_line(&mut line) {
            Ok(n) => n,
            Err(e) => {
                eprintln!("[liikesim-rs] read error: {e}");
                return Err(e);
            }
        };
        if n == 0 {
            break; // EOF
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let resp = dispatch(trimmed, &sim);
        if resp.trim().is_empty() {
            eprintln!("[liikesim-rs] EMPTY RESPONSE for req: {trimmed}");
        }
        log_req(trimmed, &resp);
        // 必须把「内容 + 换行」在一次 write 中写出：
        // 分两次 write_all 会出现客户端在两次之间读到半条响应（无换行）的竞态，
        // 导致裸 recv(MAX_BYTE) 拿到不完整数据、后续请求全部错位。
        let mut payload = resp.into_bytes();
        payload.push(b'\n');
        stream.write_all(&payload)?;
        stream.flush()?;
    }
    Ok(())
}

fn dispatch(req: &str, sim: &SharedSim) -> String {
    let parsed: serde_json::Value = match serde_json::from_str(req) {
        Ok(v) => v,
        Err(e) => return format!("请求失败：JSON 解析错误 {e}"),
    };
    let func = parsed.get("clientRequestFunction").and_then(|v| v.as_str()).unwrap_or("");
    let params = parsed.get("clientRequestParameter").cloned().unwrap_or(serde_json::Value::Null);

    match func {
        "start" => {
            // 重置并回 "开启仿真成功"
            sim.lock().unwrap().reset();
            "开启仿真成功".to_string()
        }
        "simulationStep" => {
            sim.lock().unwrap().step();
            "仿真步进成功".to_string()
        }
        "simulationRestart" => {
            sim.lock().unwrap().reset();
            "重启仿真成功".to_string()
        }
        "getSimulationTime" => {
            // 逆向事实（docs/02 §1.5）：返回 time + timeStep，保留 4 位小数
            let t = sim.lock().unwrap().current_time();
            format!("{t:.4}")
        }
        "getSimulationSpeed" => {
            // 逆向事实（docs/02 §1.5）：返回 simulationSpeedChange/60，
            // 1 倍速 = 1/60 = 0.0166667（Python 端再用它 × time_step 作 sleep）
            "0.016666666666666666".to_string()
        }
        "setRsuSpeedLimit" => {
            let kmh = params.get("speedLimitKmh").and_then(|v| v.as_f64()).unwrap_or(0.0);
            sim.lock().unwrap().set_rsu_speed_limit(kmh);
            "设置RSU目标限速成功".to_string()
        }
        "getRsuReceivedBsms" => handle_get_bsms(&params, sim),
        "getAllVehiclesInfo" => handle_get_all_vehicles(&params, sim),
        "getVehicleCount" => {
            let c = sim.lock().unwrap().vehicle_count();
            format!("{c}")
        }
        "getVehicleIdList" => {
            let ids: Vec<String> = sim.lock().unwrap().vehicles.keys().cloned().collect();
            serde_json::to_string(&ids).unwrap_or_else(|_| "[]".to_string())
        }
        "getEdgeIdList" => {
            let edges: Vec<i32> = sim.lock().unwrap().net.roads.keys().copied().collect();
            format!("{:?}", edges)
        }
        "getSingleEdgeInfo" => handle_get_single_edge(&params, sim),
        "getSingleVehicleInfo" => handle_get_single_vehicle(&params, sim),
        _ => format!("请求失败：未实现 {func}"),
    }
}

/// getRsuReceivedBsms 单次最多返回条数（安全上限，避免超长响应被 Python 端截断）。
/// 说明：Python `poll` 要求 messages 序号**连续**且 `nextSequence == 最后一条 sequence`，
/// 因此不能静默截断；正常训练下每次 poll 只累积 sample_interval 内的增量，远小于此上限。
/// 仅在异常情况下（如客户端 cursor 长期不推进）触发，以保护连接。
const MAX_BSM_PER_RESPONSE: usize = 2000;

/// getRsuReceivedBsms：返回符合 Python 端契约的 dict。
/// 需要的字段：rsuId, lastEventTimeSeconds, firstAvailableSequence, nextSequence,
/// truncated, messages[list of {sequence,vehicleId,generationTimeSeconds,receiveTimeSeconds,x,y,speedMs}],
/// hasTargetSpeedLimit, targetSpeedLimitKmh, hasBroadcast, lastBroadcastSpeedLimitKmh, lastBroadcastTimeSeconds
fn handle_get_bsms(params: &serde_json::Value, sim: &SharedSim) -> String {
    let rsu_id = params.get("rsuId").and_then(|v| v.as_str()).unwrap_or("RSU_1").to_string();
    let after = params.get("afterSequence").and_then(|v| v.as_u64()).unwrap_or(0);
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let sim = sim.lock().unwrap();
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
        if wants("speedMs") { m.insert("speedMs".into(), b.speed_ms.into()); }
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
    out.insert("firstAvailableSequence".into(), 1.into());
    out.insert("nextSequence".into(), next_seq.into());
    // truncated = 未读 BSM 已被缓存淘汰（Python 端遇 true 直接报错）。
    // 这里不做淘汰，始终 false。
    out.insert("truncated".into(), false.into());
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
fn handle_get_all_vehicles(params: &serde_json::Value, sim: &SharedSim) -> String {
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let sim = sim.lock().unwrap();
    let mut out = serde_json::Map::new();
    for (id, v) in &sim.vehicles {
        let (x, y) = v_xy(v, &sim.net);
        let mut m = serde_json::Map::new();
        if wants("speed") { m.insert("speed".into(), v.speed.into()); }
        if wants("lastSpeed") { m.insert("lastSpeed".into(), v.last_speed.into()); }
        if wants("acceleration") { m.insert("acceleration".into(), v.accel.into()); }
        if wants("isTransfer") { m.insert("isTransfer".into(), false.into()); }
        if wants("edgeId") { m.insert("edgeId".into(), v.edge.into()); }
        if wants("laneId") { m.insert("laneId".into(), v.lane.into()); }
        if wants("position") { m.insert("position".into(), v.pos.into()); }
        if wants("xCoordinate") { m.insert("xCoordinate".into(), x.into()); }
        if wants("yCoordinate") { m.insert("yCoordinate".into(), y.into()); }
        if wants("length") { m.insert("length".into(), v.params.length.into()); }
        if wants("width") { m.insert("width".into(), v.params.width.into()); }
        if wants("maxSpeed") { m.insert("maxSpeed".into(), v.params.max_speed.into()); }
        if wants("routeEdgeId") { m.insert("routeEdgeId".into(), v.route.get(0).copied().unwrap_or(-1).into()); }
        if wants("distance") { m.insert("distance".into(), v.distance.into()); }
        out.insert(id.clone(), serde_json::Value::Object(m));
    }
    serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// getSingleEdgeInfo：返回 Edge dict；重点支持 throughput_edge 的
/// timeExitVehicleTravelTimeList（当前返回空 dict {time exit}，与训练起点一致）
fn handle_get_single_edge(params: &serde_json::Value, sim: &SharedSim) -> String {
    let edge_id = params.get("edgeId").and_then(|v| v.as_i64()).unwrap_or(0) as i32;
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let sim = sim.lock().unwrap();
    let mut out = serde_json::Map::new();
    if wants("name") { out.insert("name".into(), format!("edge{edge_id}").into()); }
    if wants("laneNumber") {
        let lanes = sim.net.roads.get(&edge_id).map(|r| r.lane_num).unwrap_or(0);
        out.insert("laneNumber".into(), lanes.into());
    }
    if wants("vehicleNumber") {
        let n = sim.vehicles.values().filter(|v| v.edge == edge_id).count();
        out.insert("vehicleNumber".into(), n.into());
    }
    if wants("vehicleAverageSpeed") {
        let speeds: Vec<f64> = sim.vehicles.values().filter(|v| v.edge == edge_id).map(|v| v.speed).collect();
        let avg = if speeds.is_empty() { -1.0 } else { speeds.iter().sum::<f64>() / speeds.len() as f64 };
        out.insert("vehicleAverageSpeed".into(), avg.into());
    }
    if wants("haltingNumber") {
        let h = sim.vehicles.values().filter(|v| v.edge == edge_id && v.speed < 0.1).count() as i64;
        out.insert("haltingNumber".into(), h.into());
    }
    if wants("timeExitVehicleTravelTimeList") {
        // 出口历史：当前无出口记录，返回空 dict（与训练未过 throughput 时一致）
        out.insert("timeExitVehicleTravelTimeList".into(), serde_json::json!({}).into());
    }
    serde_json::to_string(&serde_json::Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// getSingleVehicleInfo：返回单辆车 dict
fn handle_get_single_vehicle(params: &serde_json::Value, sim: &SharedSim) -> String {
    let vid = params.get("vehicleId").and_then(|v| v.as_str()).unwrap_or("").to_string();
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();
    let wants = |field: &str| attributes.is_empty() || attributes.iter().any(|a| a == field);

    let sim = sim.lock().unwrap();
    let Some(v) = sim.vehicles.get(&vid) else {
        return "请求失败：车辆不存在".to_string();
    };
    let (x, y) = v_xy(v, &sim.net);
    let mut m = serde_json::Map::new();
    if wants("speed") { m.insert("speed".into(), v.speed.into()); }
    if wants("lastSpeed") { m.insert("lastSpeed".into(), v.last_speed.into()); }
    if wants("acceleration") { m.insert("acceleration".into(), v.accel.into()); }
    if wants("isTransfer") { m.insert("isTransfer".into(), false.into()); }
    if wants("edgeId") { m.insert("edgeId".into(), v.edge.into()); }
    if wants("laneId") { m.insert("laneId".into(), v.lane.into()); }
    if wants("position") { m.insert("position".into(), v.pos.into()); }
    if wants("xCoordinate") { m.insert("xCoordinate".into(), x.into()); }
    if wants("yCoordinate") { m.insert("yCoordinate".into(), y.into()); }
    if wants("length") { m.insert("length".into(), v.params.length.into()); }
    if wants("width") { m.insert("width".into(), v.params.width.into()); }
    serde_json::to_string(&serde_json::Value::Object(m)).unwrap_or_else(|_| "{}".to_string())
}

fn v_xy(v: &crate::sim::Vehicle, net: &crate::network::Network) -> (f64, f64) {
    v.x_y(net)
}

/// 供 main 调用的端口参数解析辅助
pub fn parse_port(args: &[String]) -> u16 {
    let mut port = 7000;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--port" && i + 1 < args.len() {
            port = args[i + 1].parse().unwrap_or(7000);
        }
        i += 1;
    }
    port
}