//! liikesim-rs：LiikeSim 教学仿真器的 Rust headless 重写（最小原型）。
//!
//! 当前位置：路网解析 + IDM 微观仿真 + Socket 兼容层（start/simulationStep/
//! simulationRestart/setRsuSpeedLimit/getRsuReceivedBsms/getAllVehiclesInfo/
//! getEdgeIdList/getSingleEdgeInfo 等），使 `训练程序/main.py` 可零改动接入。
//!
//! 用法：
//!   liikesim-rs serve --net <路网.xml> --dt 0.1 --port 7000

use std::path::Path;

// 采集点表只被 `sim.rs` 用到重建/采样四件套；`id_list` / `point` / `num_at` / `avg_at`
// 的消费者是 T-413 起的 `detector_api`（尚未落地），故 bin target 侧先按 `lane_state`
// 既有做法标注（lib target 侧是 `pub mod`，无此问题）。
#[allow(dead_code)]
mod detector;
mod detector_api;
mod geom;
mod lane_api;
// bin target 目前只经 `sim.lanes` 用到 `clear()`；读访问器（`speed_limit` /
// `is_open` / `banned_types` / `is_empty`）的消费点是 T-306 的 `lane_open` /
// `lane_admissible`，尚未接线。lib target 侧 `lane_state` 是 `pub mod`，故只有
// bin target 会报 dead_code —— 这里显式标注（与 `signal.rs` 既有做法同型）。
#[allow(dead_code)]
mod lane_state;
mod network;
// 非机动车族协议层：**零状态**、5 条命令全认领（用户裁决 Q1-A 的忠实退化复刻）。
// 全部条目在本 target 内都有消费者（`server.rs` 的第 8 钩子 + 族内四个参数助手），
// 故**不加** `#[allow(dead_code)]`（与 `people` 的时点性 allow 不同）。
mod nmv_api;
// 障碍物状态表：bin target 经 `sim.rs` 用到 `clear()` / `push_rock()`，读访问器
// `iter()` 由 `obstacle_api::get_all_obstacles_info` 消费 ⇒ 已有消费者。
//
// **T-501b 已回收 T-501a 留下的模块级 `#[allow(dead_code)]`**：读侧落地后 bin 树内
// 只剩 `ObstacleTable::len` / `view` 两个方法无消费者（它们的判据由单测承载），
// 故改成 `src/obstacle.rs` 里的**方法级** `#[cfg_attr(not(test), allow(dead_code))]`。
// 回收前后 `^warning:` 都是 **18**（模块级 allow → 两个方法级 allow，净增 0）。
mod obstacle;
mod obstacle_api;
// 行人状态表：bin target 经 `sim.rs` 用 `clear()` / `process_pending()`，经 `people_api` 用
// `has_id()` / `push_add()` / `push_move()` / `push_remove()` / `ids()` / `get()`。
// **`T-601c` 读侧（`getPeopleIdList` / `getSinglePeopleInfo`）落地 ⇒ 本处的模块级
// `#[allow(dead_code)]` 已按回收条件删除**（回收条件见 `T-601f` 的注释版本：读访问器获得
// 生产消费者即删）。回收前后 `^warning:` 都是 **18**：模块级 allow 换成了 `src/people.rs`
// 里 `len()` / `pending_counts()` 两处**方法级** `#[cfg_attr(not(test), allow(dead_code))]`
// —— 这两个访问器只有单测在读（`len()` 的消费者是 `server.rs` / `people_api.rs` 的断言，
// `pending_counts()` 的唯一存在理由是 `clear()` 的可观测性），净警告增量 0。
// 处置同型先例：`T-501b` 回收 `obstacle` 模块级 allow 后给 `len` / `view` 挂方法级 allow。
// **本仓的模块级 `#[allow(dead_code)]` 现有两处**：`detector`（本文件上方）、`lane_state`（同）。
// 别再写成「唯一」—— `T-601f` 的 F-01 已证伪过这个断言。
mod people;
mod people_api;
mod proto_util;
// 结果记账容器：本票（T-801-03）只落地**表头**，容器 API（`push_*` / `is_empty` / 计数）
// 与两个采样结构的字段在 bin target 内还没有生产消费者 —— 它们的调用点是 T-801-04
// （轨迹采样）与 T-801-05 （队列聚合），且清零/写盘断言由单测承载。
// 按 `detector` / `lane_state` 的既有做法先给模块级 allow（`^warning:` ≤ 18 是硬门，
// 本批零余量）。**回收条件**：04/05 接线后删除本行 allow，改为方法级
// `#[cfg_attr(not(test), allow(dead_code))]`（同 `obstacle.rs` / `people.rs` 的处置）。
#[allow(dead_code)]
mod result;
// 结果族协议入口 + 落盘器：`dispatch` 由 `server.rs` 的第 9 族调用，
// `DEFAULT_RESULT_DIR` 由 `serve()` 使用 ⇒ 全部有生产消费者，**不加** allow。
mod result_api;
mod road_api;
mod server;
mod signal;
mod signal_api;
mod sim;
mod vehicle_api;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("");
    match cmd {
        "serve" => {
            let mut net = String::new();
            let mut dt = 0.1;
            let mut port = 7000u16;
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--net" if i + 1 < args.len() => { net = args[i + 1].clone(); i += 2; }
                    "--dt" if i + 1 < args.len() => { dt = args[i + 1].parse().unwrap_or(0.1); i += 2; }
                    "--port" if i + 1 < args.len() => { port = args[i + 1].parse().unwrap_or(7000); i += 2; }
                    _ => i += 1,
                }
            }
            if net.is_empty() {
                eprintln!("用法: liikesim-rs serve --net <路网.xml> [--dt 0.1] [--port 7000]");
                std::process::exit(2);
            }
            if let Err(e) = server::serve(Path::new(&net), dt, port) {
                eprintln!("启动失败: {e}");
                std::process::exit(1);
            }
        }
        "diag" => {
            // 简易诊断：解析并打印路网
            let path = args.get(2).map(|s| s.as_str()).unwrap_or("");
            if path.is_empty() {
                eprintln!("用法: liikesim-rs diag <路网.xml>");
                std::process::exit(2);
            }
            match network::load_network(Path::new(path)) {
                Ok(net) => {
                    println!("roads={} connectors={} car_inputs={} edge_order={:?}",
                        net.roads.len(), net.connectors.len(), net.car_inputs.len(), net.edge_order);
                    if let Some(r) = &net.rsu {
                        println!("rsu={} @ ({:.1},{:.1}) r={:.1}", r.name, r.x, r.y, r.radius);
                    }
                    // 采集点定义（`<dataCapturePoints>` 下的 `<capturePoint>`）：默认路网
                    // 无该段 ⇒ 0 条。六个字段全部打印 —— 既是解析诊断，也是本票的
                    // 真实运行核对口径（统计状态在 `detector` 侧，不在路网里）。
                    println!("capture_points={}", net.capture_points.len());
                    for cp in &net.capture_points {
                        println!(
                            "capturePoint dcNo={} name={} roadNo={} laneNo={} location={:.3} nodeId={}",
                            cp.dc_no, cp.dc_name, cp.road_no, cp.lane_no, cp.location, cp.node_id
                        );
                    }
                }
                Err(e) => { eprintln!("解析失败: {e}"); std::process::exit(1); }
            }
        }
        _ => {
            println!("liikesim-rs 0.1.0 — LiikeSim headless 原型");
            println!("子命令:");
            println!("  serve --net <路网.xml> [--dt 0.1] [--port 7000]   启动 socket 服务");
            println!("  diag  <路网.xml>                                  解析诊断");
        }
    }
}