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
use crate::vehicle_api;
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
        stream.write_all(&frame_response(&resp))?;
        stream.flush()?;
    }
    Ok(())
}

/// 把一条响应封成**恰好一行**的帧（内容 + 单个 `\n`）。
///
/// 协议是「一请求一响应、以换行分帧」（`BufRead::read_line` 对侧）。若响应体里带裸换行，
/// 客户端会把**一条**响应读成两条 ⇒ 此后每条响应都错一格且无任何报错（期末四轴 Critical 实测：
/// `removeVehicle{vehicleId:"a\nb"}` 之后 `getVehicleCount` 读到 `b不在路网中`、
/// `getSimulationTime` 读到 `0`）。
///
/// 换行只可能来自**原样回显用户串的失败串**（`车辆{id}不在路网中` 这类）——合法 JSON 响应里的
/// 换行由 `serde_json` 转义成 `\\n` 两个字符，不含裸换行。因此这里在写帧层把所有 `\r`/`\n`
/// 替换成空格：一处覆盖全部 handler，不必在每个命令里逐个消毒。
fn frame_response(resp: &str) -> Vec<u8> {
    let mut payload: Vec<u8> = resp
        .chars()
        .map(|c| if c == '\r' || c == '\n' { ' ' } else { c })
        .collect::<String>()
        .into_bytes();
    payload.push(b'\n');
    payload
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
        _ => {
            // 车辆实体族命令的唯一钩子（spec「协议口只开一个钩子」）：认领则返回，
            // 否则保持既有「未实现 <func>」行为。后续票的 22 条命令都在
            // `vehicle_api::dispatch` 内部登记，这张分派表不再被逐条命令触碰。
            let handled = {
                let mut guard = sim.lock().unwrap();
                crate::vehicle_api::dispatch(func, &params, &mut guard)
            };
            handled.unwrap_or_else(|| format!("请求失败：未实现 {func}"))
        }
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
///
/// 属性装配走 `vehicle_api::vehicle_attrs`（22 属性唯一实现）；`attributes` 为空 = 全量、
/// 未知键静默忽略（既有命令口径，属 Q-A 的 B 半，本批不改）。
fn handle_get_all_vehicles(params: &serde_json::Value, sim: &SharedSim) -> String {
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();

    let sim = sim.lock().unwrap();
    let mut out = serde_json::Map::new();
    for (id, v) in &sim.vehicles {
        let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
            .unwrap_or_default();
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
///
/// 属性装配走 `vehicle_api::vehicle_attrs`（22 属性唯一实现，与
/// `getAllVehiclesInfo` / `getMultipleVehiclesInfo` 同一份）；未知键静默忽略、
/// `attributes` 为空 = 全量（既有命令口径）。「车不存在」的旧串保持原样（B 半不改）。
fn handle_get_single_vehicle(params: &serde_json::Value, sim: &SharedSim) -> String {
    let vid = params.get("vehicleId").and_then(|v| v.as_str()).unwrap_or("").to_string();
    let attributes: Vec<String> = params.get("attributes")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();

    let sim = sim.lock().unwrap();
    let Some(v) = sim.vehicles.get(&vid) else {
        return "请求失败：车辆不存在".to_string();
    };
    let m = vehicle_api::vehicle_attrs(&sim, v, &attributes, vehicle_api::AttrMode::Legacy)
        .unwrap_or_default();
    serde_json::to_string(&serde_json::Value::Object(m)).unwrap_or_else(|_| "{}".to_string())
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;

    fn empty_sim() -> SharedSim {
        Arc::new(Mutex::new(Simulator::new(Network::default(), 0.1)))
    }

    fn ask(sim: &SharedSim, func: &str, params: &str) -> String {
        dispatch(
            &format!(r#"{{"clientRequestFunction":"{func}","clientRequestParameter":{params}}}"#),
            sim,
        )
    }

    /// 期末四轴 Critical 回归：**响应体里的裸换行不得把帧拆开**。
    ///
    /// 复现：同一连接依次发 `removeVehicle{vehicleId:"a\nb"}` → `getVehicleCount` →
    /// `getSimulationTime`。修复前（写帧不做消毒）第 2 个请求读到 `b不在路网中`、
    /// 第 3 个读到 `0`——每条响应此后固定错一格且无任何报错。
    /// 这里把三条响应按真实顺序封帧再按换行切分，等价于客户端逐条 `read_line`。
    #[test]
    fn response_newlines_do_not_break_framing() {
        let sim = empty_sim();
        let first = ask(&sim, "removeVehicle", r#"{"vehicleId":"a\nb"}"#);
        assert!(first.contains('\n'), "前提：失败串原样回显了含换行的 id：{first:?}");
        let second = ask(&sim, "getVehicleCount", "{}");
        let third = ask(&sim, "getSimulationTime", "{}");

        let stream: Vec<u8> = [frame_response(&first), frame_response(&second), frame_response(&third)]
            .concat();
        let text = String::from_utf8(stream).expect("utf8");
        let lines: Vec<&str> = text.split('\n').collect();
        assert_eq!(lines.len(), 4, "3 条响应 + 末尾空串，实际 {lines:?}");
        assert_eq!(lines[0], "移除车辆失败：车辆a b不在路网中", "换行被替换成空格");
        assert_eq!(lines[1], "0", "第 2 帧必须是车辆数（修复前读到的是 `b不在路网中`）");
        assert_eq!(lines[2], "0.0000", "第 3 帧必须是仿真时刻");
        assert_eq!(lines[3], "", "帧尾空串");
    }

    /// 封帧的两条不变量：一条响应只带**帧尾**一个换行；`\r` 同样被替换；
    /// 合法 JSON（换行已由 `serde_json` 转义成 `\\n` 两个字符）逐字节不变。
    #[test]
    fn frame_response_is_exactly_one_line() {
        let escaped = r#"{"a":"x\ny"}"#; // 反斜杠 + n 两个字符，不含裸换行
        let framed = frame_response(escaped);
        assert_eq!(
            framed.iter().filter(|b| **b == b'\n').count(),
            1,
            "只允许帧尾一个换行：{framed:?}"
        );
        assert_eq!(String::from_utf8(framed).expect("utf8"), "{\"a\":\"x\\ny\"}\n", "JSON 原样保留");
        assert_eq!(String::from_utf8(frame_response("a\r\nb")).expect("utf8"), "a  b\n");
    }
}