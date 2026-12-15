//! liikesim-rs：LiikeSim 教学仿真器的 Rust headless 重写（socket 兼容服务）。
//!
//! 当前状态（权威见 `PROJECT_REFERENCE.md`）：验收轨迹 7 项 6/7、八项口径 6/8
//! （唯一 ✗ = `mean_vehicle_count`；e2e 第 8 项 `mean_reward` 已由 ADR-11 冻结，不重开）。
//! 默认构建确定性（sd = 0），基线轨迹 G1 指纹与字节数以 `PROJECT_REFERENCE.md` §2.3 为准。
//!
//! 能力范围：
//! - 路网解析（`network.rs`，base64 包装的 XML）+ 仿真内核（`sim.rs`：Krauss 跟驰、
//!   LC2013 换道、zipper 合流、信号相位、VSL、BSM）。
//! - Socket 服务（`server.rs`，TCP 单行 JSON，端口默认 7000）：68 条命令全部实现
//!   （车辆 / 信号 / 路段 / 车道 / 检测器 / 障碍物 / 行人 / 非机动车 / 结果族），
//!   使 `训练程序/main.py` 零改动接入；`serve` 子命令即服务入口。
//! - 诊断：`diag` 子命令打印路网解析摘要；`src/bin/` 另有轨迹导出等诊断二进制。
//!
//! 不在此范围：原版 JavaFX GUI；e2e 第 8 项已冻结（ADR-11）。
//!
//! 用法：
//!   liikesim-rs serve --net <路网.xml> --dt 0.1 --port 7000 [--result-dir <落盘根>]
//!   liikesim-rs diag <路网.xml>
//!
//! `--result-dir`（可选，TD-96）覆盖结果文件落盘根：不传写生产默认值 `C:\simfiles\`
//! （`spec.md` §4.6），传了写该目录。它只影响**本进程**，客户端请求参数永远改不了落盘位置
//! （威胁模型 R3）—— 用途是让第三方断言工具（`tools/proto_smoke.py`）指向自己的目录。

use std::path::Path;

// 采集点表：`rebuild` / `sample` / `is_empty` 由 `sim.rs` 消费，`id_list` / `point` / `num_at` / `avg_at` 由 `detector_api`（T-413 起）消费 ⇒ 已有消费者，不加 `#[allow(dead_code)]`（lib target 侧是 `pub mod`，本无此问题）。
mod detector;
mod detector_api;
mod geom;
// 停驶判定的唯一谓词（TD-163）：bin target 是独立编译单元 ⇒ 与 `java_number` 同型再声明一次。
mod halt;
// Java 数值语义（舍入两套 + float 文本）的唯一实现：**bin target 是独立编译单元**，
// 必须在 lib 之外再声明一次（否则 `crate::java_number` 在本 target 里不存在）。
// 判定见 `src/java_number.rs` 模块头；本行随 TD-53（T-801-11）新增。
mod java_number;
mod lane_api;
mod legacy_api;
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
mod protocol;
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
mod server_state;
mod signal;
mod signal_api;
mod sim;
mod vehicle_api;

/// `serve` 子命令的已校验参数（[`parse_serve_args`] 的产物）。
///
/// 只放「解析完就能直接用」的值：`dt` / `port` 已经过定义域校验，`result_dir` 已区分
/// 「没传」与「传了空串」（后者是错误，不是 `None`）。
///
/// `Debug` 仅供单测的 `expect_err` 打印失败态；不是对外协议面（本结构体是私有类型）。
#[derive(Debug)]
struct ServeArgs {
    /// 路网 XML 路径（空串 = 没传，由 [`main`] 拦）。
    net: String,
    /// 已校验的步长（[`sim::validate_dt`]）。
    dt: f64,
    /// 端口（已校验可解析为 `u16`；`0` = 让 OS 分配，有意放行）。
    port: u16,
    /// 落盘根覆盖（`None` = 沿用生产默认值 `C:\simfiles\`）。
    result_dir: Option<String>,
}

/// `serve` 子命令的用法串。三处（解析失败 / 缺 `--net` / 帮助）必须逐字一致，
/// 故只写一次 —— 旧实现把它在两处内联复制，改一处忘另一处就会出现两套用法提示。
const SERVE_USAGE: &str =
    "用法: liikesim-rs serve --net <路网.xml> [--dt 0.1] [--port 7000] [--result-dir <落盘根>]";

/// 从 `serve` 之后的 argv 里解析并**校验**全部参数；失败返回人可读的错误串。
///
/// 三个带值参数（`--dt` / `--port` / `--result-dir`）走**同一条**路径：先无条件匹配参数名，
/// **再在分支内**检查有没有下一个 token。这是 TD-108 的要害 —— 旧写法把它们写成
/// `"--x" if i + 1 < args.len()`，缺 token 时该分支根本不匹配，于是静默落到
/// `_ => i += 1`，用户以为设了、实际用的是默认值。**守卫本身**就是缺陷成因，
/// 所以这里不允许把「有没有下一个 token」写成 match 守卫。
///
/// 两类「以为设了其实没设」的输入被**显式拒绝**（TD-110 + TD-111，同一函数同一形态）：
///
/// 1. **带值参数的值不得以 `--` 开头**：`--result-dir --dt 0.5` 旧行为把 `--dt` 吃成落盘根、
///    `0.5` 当未知 token 丢掉 ⇒ 服务照起、`dt` 静默留 0.1。校验落在 `next_value` 这个
///    **统一入口**里（一处改，`--net` / `--dt` / `--port` / `--result-dir` 全覆盖）——
///    加在任一分支里都会漏掉其余三个。
/// 2. **等号形式 `--name=value` 显式报错**：旧行为把它当未知 token ⇒ 静默沿用默认值
///    （`--port=8000` 实际监听 7000）。为什么不支持等号形式：本仓原则是「不猜用户想要什么」
///    —— 要么按写的形式生效、要么明确报错，**不允许静默用另一个值**。支持 `=` 等于新增一条
///    解析面（要与 `--k v` 共存、还要处理空值 `--k=`），收益只是省一个空格，而**报错**已经
///    完全消除「静默用错值」这个真实危害（Ponytail 阶梯：YAGNI）。
///
/// 判据用**双**横线（`--`）而不是 `starts_with('-')`：`--result-dir -out` 与 `--net -x.xml`
/// 是合法用法，单横线判值会误伤。等号识别锚在 `^--[A-Za-z0-9_-]+=` 上（见
/// [`split_equals_form`]），而不是「含 `=` 就拒」——后者会把 `--result-dir a=b` 这种合法
/// 路径误伤。
///
/// 未知 token 的其余部分仍按旧行为忽略（`_ => i += 1`，例如 `-h` 或孤立的 `--`）。
/// **已知残余**：**拼错的 flag 名**（如 `--prot 8000`）仍被静默忽略 —— 它与旧行为一致，
/// 本票只收紧「带值参数给不出合法值」与「等号形式」两类。若将来要治，形态是「白名单校验
/// 未知 `--xxx` token」，但那会把第三方脚本里可能存在的无害附加 token 也变成硬错误，
/// 需要先确认没有这样的调用方。
fn parse_serve_args(args: &[String]) -> Result<ServeArgs, String> {
    let mut parsed = ServeArgs {
        net: String::new(),
        dt: 0.1,
        port: 7000,
        result_dir: None,
    };
    let mut i = 0;
    while i < args.len() {
        // 分支内取下一个 token 的统一入口：缺了就返回该参数专属的错误串。
        //
        // TD-111：**值不能是另一个参数**（`--result-dir --dt 0.5` 旧行为把 `--dt` 当成落盘根）。
        // 判据是双横线前缀而不是 `starts_with('-')`：`-out` / `-x.xml` 是合法值，单横线判会误伤。
        // 放在这里（而非任一分支内）是票面 AC2 的要害 —— `--net --dt` 只有在统一入口才拦得住。
        let next_value = |flag: &str| -> Result<&String, String> {
            let raw = args.get(i + 1).ok_or_else(|| format!("{flag} 缺少参数值"))?;
            if raw.starts_with("--") {
                return Err(format!(
                    "{flag} 的值不能是另一个参数（以 -- 开头）：{raw:?}（是否漏了值？）"
                ));
            }
            Ok(raw)
        };
        match args[i].as_str() {
            "--net" => {
                parsed.net = next_value("--net")?.clone();
                i += 2;
            }
            // 非法步长给错误串并以非零码退出，不猜用户想要什么（波次 B 审核 F2）。
            "--dt" => {
                parsed.dt = sim::parse_dt_arg(next_value("--dt")?)?;
                i += 2;
            }
            // TD-107：与 `--dt` 同规则 —— 不静默落回 7000。
            "--port" => {
                parsed.port = sim::parse_port_arg(next_value("--port")?)?;
                i += 2;
            }
            // TD-108：token 存在但为空串同样是「没给值」（否则静默落 `C:\simfiles\`）。
            "--result-dir" => {
                let raw = next_value("--result-dir")?;
                if raw.is_empty() {
                    return Err("--result-dir 缺少参数值".to_string());
                }
                parsed.result_dir = Some(raw.clone());
                i += 2;
            }
            // TD-110：等号形式（`--port=8000`）显式拒绝，**不**静默当未知 token 忽略。
            // 其余未知 token（拼错的 flag 名、`-h`、孤立的 `--`）保持旧行为 `i += 1`。
            _ => {
                if let Some((name, value)) = split_equals_form(&args[i]) {
                    let spaced = if value.is_empty() {
                        format!("{name} <值>")
                    } else {
                        format!("{name} {value}")
                    };
                    return Err(format!(
                        "不支持 {} 这种等号形式，请用空格分隔参数与值，写成 {spaced}",
                        args[i]
                    ));
                }
                i += 1;
            }
        }
    }
    Ok(parsed)
}

/// 识别 `--<name>=<value>` 等号形式（对应票面的 `^--[A-Za-z0-9_-]+=`），返回
/// `(参数名, 值原文)`；不是等号形式返回 `None`。
///
/// 不用正则库（零新增依赖硬门），逐字节判 ASCII 标识符字符。**锚点必须包含
/// `--` 与 `=`**：用「含 `=` 就拒」会把 `--result-dir a=b` 这种合法路径误伤；
/// 只认 `--` 前缀则保证孤立 token `--`（无参数名）仍按旧行为忽略。
fn split_equals_form(token: &str) -> Option<(&str, &str)> {
    let rest = token.strip_prefix("--")?;
    let (name, value) = rest.split_once('=')?;
    let is_flag_name = !name.is_empty()
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-');
    // `name` 已确认全为 ASCII ⇒ `2 + name.len()` 落在字符边界上，切片安全。
    is_flag_name.then(|| (&token[..2 + name.len()], value))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("");
    match cmd {
        "serve" => {
            // TD-107 / TD-108：解析与校验收进 `parse_serve_args`（可单测），`main` 只负责
            // 「失败 ⇒ 错误串 + exit 2」这条出口。旧实现在这里内联 `unwrap_or(7000)`，
            // 把「缺 token / 解析不了 / 越界」三类失败都吞成默认值。
            let ServeArgs { net, dt, port, result_dir } = match parse_serve_args(&args[2..]) {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("参数错误: {e}");
                    eprintln!("{SERVE_USAGE}");
                    std::process::exit(2);
                }
            };
            if net.is_empty() {
                eprintln!("{SERVE_USAGE}");
                std::process::exit(2);
            }
            // 不传 `--result-dir` ⇒ `None` ⇒ 落生产默认值 `C:\simfiles\`（行为与今天一致）。
            let result_dir = result_dir.as_deref().map(Path::new);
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

#[cfg(test)]
mod tests {
    use super::*;

    /// `&["--net", "x.xml"]` → `Vec<String>`（被测函数的入参形状）。
    fn argv(xs: &[&str]) -> Vec<String> {
        xs.iter().map(|s| s.to_string()).collect()
    }

    /// TD-108：**缺 token 与空串必须报错，不得静默沿用默认值**。
    ///
    /// 修前实测（`src/main.rs` 旧 hunk）：三个参数都写成 `"--x" if i + 1 < args.len()`
    /// ⇒ 缺 token 时该分支**根本不匹配**，直接落到 `_ => i += 1` ⇒ 静默保留默认值
    /// （`--dt` 留 0.1、`--port` 留 7000 ≈ 落到 `unwrap_or(7000)`）；
    /// `--result-dir ""` 则因为是**另一个** `result_dir.is_empty()` 判断而静默落
    /// `C:\simfiles\`。三类都是「用户以为设了，实际没设」。
    ///
    /// 期望值来自票面判据（D03 §验收标准 3–5）的逐字错误串，不由被测实现反算。
    #[test]
    fn serve_args_missing_value_is_rejected_for_every_valued_flag() {
        // 三个带值参数同构：尾随无 token ⇒ 该参数专属的错误串（逐字）。
        for (flag, want) in [
            ("--port", "--port 缺少参数值"),
            ("--result-dir", "--result-dir 缺少参数值"),
            ("--dt", "--dt 缺少参数值"),
        ] {
            let got = parse_serve_args(&argv(&["--net", "x.xml", flag]));
            let msg = got.expect_err(&format!("`{flag}` 后无 token 必须报错（不得静默保留默认值）"));
            assert_eq!(msg, want, "`{flag}` 缺 token 的错误串须逐字相等");
        }

        // `--result-dir ""`：token 存在但是空串 ⇒ 同样是「没给值」（票面 AC4 显式点名）。
        let got = parse_serve_args(&argv(&["--net", "x.xml", "--result-dir", ""]));
        assert_eq!(
            got.expect_err("`--result-dir \"\"` 必须报错（否则静默落 C:\\simfiles\\）"),
            "--result-dir 缺少参数值"
        );

        // `--net` 也走同一条路径（本票虽只点名三个参数，但抽出来的分支是同构的；
        // 锁住它可防将来有人只给三个参数加守卫、又把 `--net` 落回静默忽略）。
        let got = parse_serve_args(&argv(&["--net"]));
        assert_eq!(
            got.expect_err("`--net` 后无 token 必须报错"),
            "--net 缺少参数值"
        );
    }

    /// 用法串只有一处定义：三处出口（解析失败 / 缺 `--net` / 帮助）必须逐字一致。
    ///
    /// 这条是修「重复字面量」时加的**防回退**断言：旧实现把同一个用法串内联复制两遍，
    /// 改一处忘另一处就会出现两套互相矛盾的提示。断言值取自票面/`--help` 的既有文本
    /// （**不由 `SERVE_USAGE` 自己反算**，否则恒真）。
    #[test]
    fn serve_usage_text_is_the_documented_one() {
        assert_eq!(
            SERVE_USAGE,
            "用法: liikesim-rs serve --net <路网.xml> [--dt 0.1] [--port 7000] [--result-dir <落盘根>]",
            "用法串须与 `main.rs` 模块头 docstring 及既有 CLI 输出逐字一致"
        );
    }

    /// TD-107：`--port` 的非法值必须**贯穿到 CLI 参数解析层**就失败。
    ///
    /// 只加 `parse_port_arg` 是不够的 —— 旧 hunk 的 `if i + 1 < args.len()` 守卫会把
    /// 「缺 token」过滤掉，所以本测试同时锁住「解析层真的调用了 `parse_port_arg`」：
    /// 三种非法值都必须在 `parse_serve_args` 这一层就拿到 `Err`。
    #[test]
    fn serve_args_rejects_invalid_port_values() {
        for bad in ["99999", "65536", "abc", "-1"] {
            let got = parse_serve_args(&argv(&["--net", "x.xml", "--port", bad]));
            let msg = got.expect_err(&format!(
                "`--port {bad}` 必须在参数解析层报错（不得静默落回 7000）"
            ));
            // 错误串须含「端口」+ 收到的原文（`parse_port_arg` 的形状，票面 AC1）。
            assert!(
                msg.contains("端口") && msg.contains(&format!("{bad:?}")),
                "`--port {bad}` 的错误串须含「端口」与原文，实际：{msg}"
            );
        }
    }

    /// TD-110：`--port=8000` 这类**等号形式**必须显式拒绝，不得静默落回默认值。
    ///
    /// 修前实测（`target\release\liikesim-rs.exe serve --net nope.xml --port=8000`）：
    /// `--port=8000` 是**一个**未知 token ⇒ 落 `_ => i += 1` 被忽略 ⇒ 解析层放行，
    /// 输出是 `启动失败: 读取路网失败 …` 且 **exit 1**（不是 `参数错误` / exit 2）；
    /// 换成真实路网就会在 **7000** 上起服务、exit 0 —— 用户以为改了端口。
    ///
    /// 四个带值参数同构（错误串形态来自票面 P01 §修法 2 的示例，期望值是字面量、
    /// 不由实现反算）：错误串必须同时含「等号」「空格」两个提示词与**收到的原文**。
    #[test]
    fn serve_args_rejects_equals_form_for_every_valued_flag() {
        for raw in ["--port=8000", "--dt=0.5", "--result-dir=out", "--net=x.xml"] {
            let a = argv(&["--net", "x.xml", raw]);
            let msg = parse_serve_args(&a).expect_err(&format!(
                "`{raw}` 必须以非零码拒绝（不得静默沿用默认值）"
            ));
            assert!(
                msg.contains("等号") && msg.contains("空格") && msg.contains(raw),
                "`{raw}` 的错误串须含「等号」「空格」与原文 {raw:?}，实际：{msg}"
            );
            // 指引里要给出空格分隔后的写法：`--port=8000` ⇒ `--port 8000`。
            let (name, value) = raw.split_once('=').expect("样本自带 =");
            assert!(
                msg.contains(&format!("{name} {value}")),
                "`{raw}` 的错误串须给出 `{name} {value}` 这种空格写法，实际：{msg}"
            );
        }
    }

    /// TD-111：带值参数的**值不得以 `--` 开头**（否则下一个 flag 被当成值）。
    ///
    /// 修前实测（`serve --net nope.xml --result-dir --dt 0.5`）：`result_dir = "--dt"`、
    /// `0.5` 成未知 token ⇒ 解析层放行 ⇒ **exit 1**（而非 exit 2）。`--port` / `--dt`
    /// 之所以没暴露只是因为它们各自的解析器会先失败，`--result-dir` 接受任意串才漏过。
    ///
    /// 校验必须加在 `next_value` 这个**统一入口**上：若只加在 `--result-dir` 分支里，
    /// 本测试里 `--net --dt` 那一条就会漏（票面〈可失败性说明〉第一条）。
    #[test]
    fn serve_args_rejects_flag_like_values_for_every_valued_flag() {
        // (flag, 后随的 flag 型「值」)——四个带值参数全覆盖。
        for (flag, bad_value) in [
            ("--net", "--dt"),
            ("--dt", "--port"),
            ("--port", "--result-dir"),
            ("--result-dir", "--dt"),
        ] {
            // 尾随再给一个合法 token，模拟真实命令行（`--result-dir --dt 0.5`）：
            // 若实现把 `--dt` 吃成值，`0.5` 就成未知 token ⇒ 静默忽略 ⇒ 假绿。
            let a = argv(&["--net", "x.xml", flag, bad_value, "0.5"]);
            let msg = parse_serve_args(&a).expect_err(&format!(
                "`{flag} {bad_value}`：值以 -- 开头时必须报错"
            ));
            assert!(
                msg.contains("值不能是另一个参数") && msg.contains(bad_value),
                "`{flag} {bad_value}` 的错误串须指明「值不能是另一个参数」并含原文，实际：{msg}"
            );
        }
    }

    /// 收紧不得误伤：**单**横线开头的值与值里含 `=` 的路径都必须照旧放行。
    ///
    /// 票面〈可失败性说明〉点名的两种易错写法：① 用 `starts_with('-')`（单横线）判值
    /// ⇒ `-out` 这种合法相对路径被误伤；② 用「含 `=` 就拒」判等号 ⇒ `a=b` 这种合法
    /// 路径被误伤。等号检查必须锚在 `^--name=` 上。
    #[test]
    fn serve_args_keeps_single_dash_values_and_equals_inside_values() {
        // ② 值里含 `=`：合法路径，不得被判成等号形式。
        let a = parse_serve_args(&argv(&["--net", "x.xml", "--result-dir", "a=b"]))
            .expect("值里的 = 不是等号形式（锚点必须是 ^--name=）");
        assert_eq!(a.result_dir.as_deref(), Some("a=b"));

        // ① 值以**单**横线开头：合法（负 dt 交给 `parse_dt_arg` 报错、`-out` 是合法相对路径）。
        let a = parse_serve_args(&argv(&["--net", "x.xml", "--result-dir", "-out"]))
            .expect("单横线开头的值不得被当成参数（只拦双横线）");
        assert_eq!(a.result_dir.as_deref(), Some("-out"));

        let a = parse_serve_args(&argv(&["--net", "-x.xml"]))
            .expect("`--net` 的值可以以单横线开头");
        assert_eq!(a.net, "-x.xml");

        // `--dt` 的负值仍走既有的定义域校验（错误串来自 `validate_dt`，不是本票的新错误串）。
        let msg = parse_serve_args(&argv(&["--net", "x.xml", "--dt", "-1"]))
            .expect_err("负 dt 仍必须报错");
        assert!(msg.contains("步长 dt"), "负 dt 的错误串应来自 validate_dt，实际：{msg}");

        // `--` 恰好是两个横线（无参数名）：不是 `^--name=` ⇒ 仍按旧行为忽略。
        let a = parse_serve_args(&argv(&["--net", "x.xml", "--", "junk"]))
            .expect("`--` 本身既不是等号形式也不是带值参数");
        assert_eq!(a.net, "x.xml");
    }

    /// 合法用法必须**原样**通过：默认值不变、`--port 0` 有意放行、路径原样保留。
    #[test]
    fn serve_args_keeps_defaults_and_accepts_port_zero() {
        // 不传任何可选参数 ⇒ 生产默认值（`--dt 0.1` / `--port 7000` / 无 result-dir）。
        let a = parse_serve_args(&argv(&["--net", "x.xml"])).expect("只给 --net 必须合法");
        assert_eq!(a.net, "x.xml");
        assert_eq!(a.dt, 0.1);
        assert_eq!(a.port, 7000);
        assert_eq!(a.result_dir, None, "不传 --result-dir ⇒ None（落生产默认值）");

        // `--port 0` = 让 OS 分配端口，是**有意放行**的合法用法（票面 AC2）。
        let a = parse_serve_args(&argv(&["--net", "x.xml", "--port", "0"]))
            .expect("--port 0 必须被放行（0 = 让 OS 分配）");
        assert_eq!(a.port, 0);

        // 全参数显式给全（`proto_smoke.py` 的生产调用形状）。
        let a = parse_serve_args(&argv(&[
            "--net", "x.xml", "--dt", "0.05", "--port", "7033", "--result-dir", "runs/out",
        ]))
        .expect("全参数合法");
        assert_eq!((a.net.as_str(), a.dt, a.port, a.result_dir.as_deref()),
                   ("x.xml", 0.05, 7033, Some("runs/out")));
    }
}
