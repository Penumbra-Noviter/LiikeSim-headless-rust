//! liikesim-rs：LiikeSim 教学仿真器的 Rust headless 重写（最小原型）。
//!
//! 当前位置：路网解析 + IDM 微观仿真 + Socket 兼容层（start/simulationStep/
//! simulationRestart/setRsuSpeedLimit/getRsuReceivedBsms/getAllVehiclesInfo/
//! getEdgeIdList/getSingleEdgeInfo 等），使 `训练程序/main.py` 可零改动接入。
//!
//! 用法：
//!   liikesim-rs serve --net <路网.xml> --dt 0.1 --port 7000 [--result-dir <落盘根>]
//!
//! `--result-dir`（可选，TD-96）覆盖结果文件落盘根：不传写生产默认值 `C:\simfiles\`
//! （`spec.md` §4.6），传了写该目录。它只影响**本进程**，客户端请求参数永远改不了落盘位置
//! （威胁模型 R3）—— 用途是让第三方断言工具（`tools/proto_smoke.py`）指向自己的目录。

use std::path::Path;

// 采集点表：`rebuild` / `sample` / `is_empty` 由 `sim.rs` 消费，`id_list` / `point` / `num_at` / `avg_at` 由 `detector_api`（T-413 起）消费 ⇒ 已有消费者，不加 `#[allow(dead_code)]`（lib target 侧是 `pub mod`，本无此问题）。
mod detector;
mod detector_api;
mod geom;
// Java 数值语义（舍入两套 + float 文本）的唯一实现：**bin target 是独立编译单元**，
// 必须在 lib 之外再声明一次（否则 `crate::java_number` 在本 target 里不存在）。
// 判定见 `src/java_number.rs` 模块头；本行随 TD-53（T-801-11）新增。
mod java_number;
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
// **本仓的模块级 `#[allow(dead_code)]` 现有两处**：`lane_state` 与 `result`（各自都在自己 `mod` 的**上一行**；不写行号以免随注释漂移）。
// 数它用 `git grep -c '^#\[allow(dead_code)\]' -- src/main.rs`（行首锚点区分模块级与方法级）。
// 历史上数错过两次：`T-601f` 的 F-01 已证伪「唯一」；另一版是 `T-801-03`
// 新增 `result` 后没同步的旧数（`T-801-11` 订正）。
mod people;
mod people_api;
mod proto_util;
// 结果记账容器：容器 API 与两个采样结构的字段**已有生产消费者** —— T-801-04 轨迹采样 /
// T-801-05 队列聚合接线后，`ResultRecorder::record_step` 由 `server.rs:425` 每步调用，
// 落盘在 `result_api::show_simulation_result`。T-801-03 的「本票只落地表头 ⇒ 还没有
// 生产消费者」已过期（T-801-11 订正）。
//
// **allow 为什么还不能直接删（实测，非推测）**：`ResultRecorder::is_empty`
// （`src/result.rs:221`）与 `queue_row_count`（`:231`）在 bin target 内仍只有单测消费者
// ⇒ 删掉本行 allow，`^warning:` **18 → 19**（rustc 1.97.1 实测；多出的唯一一条是
// 「methods `is_empty` and `queue_row_count` are never used」—— 同一 impl 的两个未用
// 方法由 rustc 并进**一条** warning）。评审报告与 T-801-11 票面写的「18 → 20」不成立，
// 按实测的 19 记（见 `.scratch/t801-simresult/evidence/T-801-11.md`）。
// **回收前置**：给这两个访问器找到 bin target 的生产消费者；或按 `obstacle.rs` /
// `people.rs` 的先例改成方法级 `#[cfg_attr(not(test), allow(dead_code))]`
// （后者要动 `src/result.rs`，不在本注释票范围）。
// 队列聚合口径（TD-91，从 `result.rs` 切出的独立变化原因）：**bin target 是独立编译单元**，
// 故与 `lib.rs` 各声明一次（同 `java_number` 的判据）。消费者是 `result::record_step` ⇒ 不加 allow。
mod queue_stat;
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
            // TD-96（票 26）：落盘根的 CLI 覆盖，空 = 不覆盖（沿用 `C:\simfiles\`）。走 CLI 而非 `LS_*`：它是进程实例属性而非行为标定开关，且 `LS_*` 计数是硬常量 25。
            let mut result_dir = String::new();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--net" if i + 1 < args.len() => { net = args[i + 1].clone(); i += 2; }
                    // 旧写法是 `args[i + 1].parse().unwrap_or(0.1)`：它对 `"NaN"` / `"inf"`
                    // **解析成功**（`f64::from_str` 接受这些串），于是 `unwrap_or` 不触发，
                    // NaN 一路进内核 ⇒ `d = speed × NaN` ⇒ 落地支写出 `pos = NaN, conn = None`
                    // ⇒ 协议面「`position: 0.0` 却不在该车道」（波次 B 审核 F2 实测）。
                    // 现在改为显式拒绝：非法步长给出错误串并以非零码退出，不猜用户想要什么。
                    "--dt" if i + 1 < args.len() => {
                        match sim::parse_dt_arg(&args[i + 1]) {
                            Ok(v) => dt = v,
                            Err(e) => {
                                eprintln!("参数错误: {e}");
                                eprintln!("用法: liikesim-rs serve --net <路网.xml> [--dt 0.1] [--port 7000] [--result-dir <落盘根>]");
                                std::process::exit(2);
                            }
                        }
                        i += 2;
                    }
                    "--port" if i + 1 < args.len() => { port = args[i + 1].parse().unwrap_or(7000); i += 2; }
                    "--result-dir" if i + 1 < args.len() => { result_dir = args[i + 1].clone(); i += 2; }
                    _ => i += 1,
                }
            }
            if net.is_empty() {
                eprintln!("用法: liikesim-rs serve --net <路网.xml> [--dt 0.1] [--port 7000] [--result-dir <落盘根>]");
                std::process::exit(2);
            }
            // 不传 `--result-dir` ⇒ `None` ⇒ 落生产默认值 `C:\simfiles\`（行为与今天一致）。
            let result_dir = if result_dir.is_empty() { None } else { Some(Path::new(&result_dir)) };
            if let Err(e) = server::serve(Path::new(&net), dt, port, result_dir) {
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
            println!("  serve --net <路网.xml> [--dt 0.1] [--port 7000] [--result-dir <落盘根>]");
            println!("                                                    启动 socket 服务");
            println!("  diag  <路网.xml>                                  解析诊断");
        }
    }
}