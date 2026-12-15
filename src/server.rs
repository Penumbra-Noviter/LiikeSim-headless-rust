//! Socket 兼容层：模拟 LiikeSim 的教学 Socket 接口，使现有 Python 训练程序
//! 零改动接入 headless 仿真内核。
//!
//! 协议：TCP, JSON 单行
//!   req: {"clientRequestFunction": "...", "clientRequestParameter": {...}}\n
//!   resp: 纯文本（如 "仿真步进成功"）或 JSON 单行（如 getRsuReceivedBsms 返回 dict）

use std::fs::OpenOptions;
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::network::load_network;
use crate::result::ResultRecorder;
use crate::result_api;
use crate::vehicle_api;
use crate::sim::Simulator;

/// 服务端共享状态（`Arc` 只为跨连接共享，语义上是**单实例**）。
type SharedState = Arc<ServerState>;

/// 服务端状态：**仿真内核 + 结果记账观察者 + 结果文件落盘目录**，三者全部由构造期决定。
///
/// 为什么记账不放进仿真器（`spec.md` §4.2 / §8.1）：`src/sim.rs` 全批零 diff 是本批 G1 的
/// **结构性**护栏 —— 诊断导出路径（`traj_diag`）根本不构造 `ServerState`，记账字段连存在都
/// 谈不上，比「靠一个 `Option::None` 关掉」更不容易随重构漂移；`Simulator::new` 的既有调用点
/// 也一个都不动。
///
/// `result_dir` 是构造期值：生产是 [`result_api::DEFAULT_RESULT_DIR`]，测试注入临时目录。
/// 它**不是**环境变量、**不是**协议参数 ⇒ 客户端参数里的任何路径键都不生效（威胁模型 R3：
/// 写入路径只由服务端决定）。
pub struct ServerState {
    /// 仿真内核。单锁形态不变（既有命令全走这一把锁）。
    sim: Mutex<Simulator>,
    /// 结果记账的只读观察者（每步无条件入账；入账调用点在 T-801-04/05 接线）。
    recorder: Mutex<ResultRecorder>,
    /// 结果文件落盘目录（构造期决定，见类型文档）。
    result_dir: PathBuf,
}

impl ServerState {
    /// 构造服务端状态：`sim` 是仿真内核，`result_dir` 是结果文件落盘目录。
    ///
    /// 观察者随本结构体一起构造（`spec.md` §4.2「由服务端在构造期持有并开启」）；
    /// `start` / `simulationRestart` 只清空它的内容、不重建它（见 `dispatch` 的两个复位臂）。
    pub fn new(sim: Simulator, result_dir: impl Into<PathBuf>) -> Self {
        ServerState {
            sim: Mutex::new(sim),
            recorder: Mutex::new(ResultRecorder::default()),
            result_dir: result_dir.into(),
        }
    }
}

/// 单行请求长度上限（字节，**不含**帧尾换行）。
///
/// `BufRead::read_line` 自身无长度限制：一个只发字节、不发换行、也永不断开的客户端
/// 会让它把内存吃到 OOM。上限取 64 KiB——正常请求（`addVehicle` 带 22 属性、
/// `moveMultipleVehicles` 带车辆 id 列表）远小于此。
const LINE_LIMIT: usize = 64 * 1024;

/// 单连接读超时。
///
/// 语义为**等待下一条请求首字节**的空闲上限（连接空闲、两请求之间）。接受循环是
/// 单线程串行的（`accept_loop` 一次只处理一个连接），连接空闲到点即断连、服务继续监听。
const READ_TIMEOUT: Duration = Duration::from_secs(300);

/// 一条请求行从**首字节到换行**的总完成期限（T-105B）。
///
/// `READ_TIMEOUT` 是单次读的空闲超时：慢速分段（每段间隔都小于空闲超时、始终不发换行）
/// 会不断重置它。这里用单调钟给整行加总期限，超期即关闭该连接、继续接受新连接。
const LINE_COMPLETION_DEADLINE: Duration = Duration::from_secs(10);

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

/// 解析本次进程的**结果文件落盘根**：CLI 覆盖优先，否则生产默认值。
///
/// `None` ⇒ [`result_api::DEFAULT_RESULT_DIR`]（`spec.md` §4.6）。`Some(dir)` ⇒ 逐字采用 —— 给第三方断言工具（`tools/proto_smoke.py`）的注入口：它得真读回落盘文件，而并发跑多个工具会互相看见对方的新文件 ⇒ 假红（TD-96）。走 CLI 而非 `LS_*`：落盘根是**进程实例**属性，且 `LS_*` 是硬常量 25。R3 不变 —— 本函数只在启动时调用一次，之后 `result_dir` 是 [`ServerState`] 的构造期字段，客户端参数碰不到。
pub fn resolve_result_dir(override_dir: Option<&Path>) -> PathBuf {
    match override_dir {
        Some(dir) => dir.to_path_buf(),
        None => PathBuf::from(result_api::DEFAULT_RESULT_DIR),
    }
}

/// 启动 socket 服务并阻塞（单客户端）。net_path 为路网 XML，dt 为仿真步长。
///
/// 落盘目录由 `result_dir` 决定：`None` ⇒ 生产默认值，`Some` ⇒ 该目录（CLI `--result-dir`）。
///
/// **非法步长在此拒绝**（[`sim::validate_dt`]）：这是库级 choke point，`main.rs` 的 CLI
/// 校验只是让用户早点看到提示；直接调用本函数的库/测试代码同样走这一道，
/// 因此 `dt = NaN` 一类值无法绕过入口溜进仿真内核（波次 B 审核 F2）。
pub fn serve(net_path: &Path, dt: f64, port: u16, result_dir: Option<&Path>) -> Result<(), String> {
    crate::sim::validate_dt(dt)?;
    let net = load_network(net_path)?;
    let state = Arc::new(ServerState::new(
        Simulator::new(net, dt),
        resolve_result_dir(result_dir),
    ));
    let listener = TcpListener::bind(("127.0.0.1", port)).map_err(|e| format!("bind {port}: {e}"))?;
    println!("[liikesim-rs] listening on 127.0.0.1:{port}");
    accept_loop(&listener, state).map_err(|e| format!("accept loop: {e}"))?;
    Ok(())
}

/// 串行接受循环（一次只服务一个连接，与原版「单仿真端」语义一致）。
///
/// 单连接失败（读错误 / 超长行 / 读超时）一律只记日志并**继续接受新连接**——
/// 服务本身不退出。抽成函数是为了让测试能驱动真实接受循环，而不是复制一份它的逻辑。
fn accept_loop(listener: &TcpListener, state: SharedState) -> std::io::Result<()> {
    accept_loop_with(listener, state, handle_client)
}

/// 打印「请求行完成期限超时」日志（两处超时退出共用同一格式）。
fn log_line_completion_timeout(line_deadline: Duration) {
    eprintln!(
        "[liikesim-rs] 请求行完成期限超时：{} 秒内未完成一行，断开该连接",
        line_deadline.as_secs_f64()
    );
}

/// 打印「请求行超过长度上限」日志（两处超限退出共用同一格式）。
fn log_line_too_long() {
    eprintln!("[liikesim-rs] 请求行超过 {LINE_LIMIT} 字节上限，断开连接");
}

/// `accept_loop` 的可注入时限版本（测试用真实 socket 驱动同一接受循环体）。
#[cfg(test)]
fn accept_loop_with_limits(
    listener: &TcpListener,
    state: SharedState,
    read_timeout: Duration,
    line_deadline: Duration,
) -> std::io::Result<()> {
    accept_loop_with(listener, state, move |stream, st| {
        handle_client_with_limits(stream, st, read_timeout, line_deadline)
    })
}

/// 接受循环的单一实现：把单连接处理器作为 seam，测试与生产共用同一 `incoming()` 循环。
fn accept_loop_with<F>(
    listener: &TcpListener,
    state: SharedState,
    mut handle: F,
) -> std::io::Result<()>
where
    F: FnMut(TcpStream, SharedState) -> std::io::Result<()>,
{
    for stream in listener.incoming() {
        match stream {
            Ok(s) => {
                println!("[liikesim-rs] client connected");
                let _ = handle(s, state.clone());
                println!("[liikesim-rs] client disconnected");
            }
            Err(e) => eprintln!("[liikesim-rs] accept error: {e}"),
        }
    }
    Ok(())
}

/// 处理一个客户端连接，直到 EOF、读超时或请求超限。
fn handle_client(stream: TcpStream, state: SharedState) -> std::io::Result<()> {
    handle_client_with(stream, state, READ_TIMEOUT)
}

/// `handle_client` 的可注入超时版本（超时值作参数，测试才能不真等 300 s）。
fn handle_client_with(
    stream: TcpStream,
    state: SharedState,
    read_timeout: Duration,
) -> std::io::Result<()> {
    handle_client_with_limits(stream, state, read_timeout, LINE_COMPLETION_DEADLINE)
}

/// 处理单个客户端连接：首字节前空闲受 `read_timeout` 约束，一条请求行从首字节到换行
/// 受 `line_deadline` 总期限约束（T-105B；超期/超限/超时只断该连接并返回 `Ok(())`）。
fn handle_client_with_limits(
    stream: TcpStream,
    state: SharedState,
    read_timeout: Duration,
    line_deadline: Duration,
) -> std::io::Result<()> {
    // 关键：关闭 Nagle 算法。否则内核会把小响应攒包合并发送，
    // 客户端 `recv()` 可能一次拿到多条响应，与「一请求一响应」假设冲突。
    // 原版 Java 侧每条 flush 即发（OutputStreamWriter + newLine + flush 的默认行为下，
    // 小包通常单独发送），这里显式 set_nodelay 对齐。
    stream.set_nodelay(true)?;
    // 首字节前用 `read_timeout`；首字节后每次读超时取 `min(剩余行期限, read_timeout)`，
    // 由 `Instant` 单调钟判定总期限（不依赖系统调用超时精度）。
    stream.set_read_timeout(Some(read_timeout))?;
    // 读写共用同一个 TcpStream（不 `try_clone`）：Windows 上克隆句柄的读超时更新不会
    // 稳定传播给已克隆的读者；`BufReader` 持有的就是原句柄，超时改一处即全链路生效。
    let mut reader = BufReader::new(stream);
    let mut line: Vec<u8> = Vec::new();
    loop {
        line.clear();
        let mut deadline: Option<Instant> = None;
        let mut eof = false;
        loop {
            let effective_timeout = match deadline {
                Some(d) => {
                    let now = Instant::now();
                    if now >= d {
                        log_line_completion_timeout(line_deadline);
                        return Ok(());
                    }
                    let remaining = d.saturating_duration_since(now);
                    remaining.min(read_timeout)
                }
                None => read_timeout,
            };
            reader.get_ref().set_read_timeout(Some(effective_timeout))?;
            let buf = match reader.fill_buf() {
                Ok(buf) => buf,
                Err(e) if is_timeout(&e) => {
                    let now = Instant::now();
                    if let Some(d) = deadline {
                        if now >= d {
                            log_line_completion_timeout(line_deadline);
                            return Ok(());
                        }
                        // 定时器早于 `Instant` 期限返回（计时粒度）⇒ 继续等到期限。
                        if d.saturating_duration_since(now) <= read_timeout {
                            continue;
                        }
                    }
                    eprintln!(
                        "[liikesim-rs] 读超时：{} 秒内未收到完整一行，断开该连接",
                        read_timeout.as_secs()
                    );
                    return Ok(());
                }
                Err(e) => {
                    eprintln!("[liikesim-rs] read error: {e}");
                    return Err(e);
                }
            };
            if buf.is_empty() {
                eof = true;
                break;
            }
            let newline_pos = buf.iter().position(|&b| b == b'\n');
            let take = newline_pos.map(|i| i + 1).unwrap_or(buf.len());
            if deadline.is_none() && take > 0 {
                deadline = Some(Instant::now() + line_deadline);
            }
            line.extend_from_slice(&buf[..take]);
            reader.consume(take);
            if newline_pos.is_some() {
                break;
            }
            if line.len() > LINE_LIMIT {
                log_line_too_long();
                return Ok(());
            }
        }
        if eof && line.is_empty() {
            break;
        }
        // 长度判定用「内容字节数」（不含帧尾换行）：恰好 64 KiB 的请求仍算合法。
        let has_newline = line.ends_with(b"\n");
        let content_len = if has_newline { line.len() - 1 } else { line.len() };
        if content_len > LINE_LIMIT {
            log_line_too_long();
            return Ok(());
        }
        // 走到这里说明「未超限」。未见换行 = 对端在半个请求上断开（或刚好用尽上限而未超），
        // 保持旧行为照旧处理这半行，下一轮读取会拿到 EOF。
        let line = match String::from_utf8(std::mem::take(&mut line)) {
            Ok(s) => s,
            Err(_) => {
                eprintln!("[liikesim-rs] read error: 请求行不是合法 UTF-8，断开连接");
                return Ok(());
            }
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let resp = dispatch(trimmed, &state);
        if resp.trim().is_empty() {
            eprintln!("[liikesim-rs] EMPTY RESPONSE for req: {trimmed}");
        }
        log_req(trimmed, &resp);
        // 必须把「内容 + 换行」在一次 write 中写出：
        // 分两次 write_all 会出现客户端在两次之间读到半条响应（无换行）的竞态，
        // 导致裸 recv(MAX_BYTE) 拿到不完整数据、后续请求全部错位。
        reader.get_mut().write_all(&frame_response(&resp))?;
        reader.get_mut().flush()?;
    }
    Ok(())
}

/// 读错误是否属于「读超时」。
///
/// Windows 上 `set_read_timeout` 到点常报 `TimedOut`，Unix 报 `WouldBlock`（`EAGAIN`），
/// 两者必须都认，否则超时会被当成普通读错误。
fn is_timeout(e: &std::io::Error) -> bool {
    matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut)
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

// ============ 命令族规范表（TD-84 / T-801-01）============

/// 8 个**同形**实体族臂的唯一展开点：加锁 → 调该族入口（TD-93 / 票 24）。
///
/// 存在理由：8 个实体族的臂除模块名外**逐行相同**（锁 `state.sim` → 调 `<族>_api::dispatch`），
/// 加一族要复制 8 行样板；宏化后「加一族」= 枚举加一个变体 + 本宏调用里加一行声明。
///
/// # 分界（这条宏管到哪里为止）
///
/// **实体族（持有同一把仿真锁）用宏；非仿真锁族手写。** 第 9 族（结果族）锁的是
/// `state.recorder`，且入口签名多一个落盘目录参数（实体族是
/// `fn(&str, &Value, &mut Simulator)`，结果族是 `fn(&str, &Value, &mut ResultRecorder, &Path)`）
/// —— 锁与签名**都**不同，把它的臂也塞进宏就得给宏加一个形态完全不同的参数分支，
/// 恰好把这个结构性差异藏进参数里。故结果族的臂以 `$special` **原样写在调用点**。
///
/// # 调用形态
///
/// ```text
/// family_dispatch!(self, func, params, state;
///     Vehicle => vehicle_api,
///     …（8 个实体族，一行一族）…;
///     Result => { …结果族手写臂… })
/// ```
///
/// 展开与逐臂手写**语义逐字等价**：同样的 `match self`、同样的加锁先后、同样的 `dispatch`
/// 调用参数顺序。两条结构不变量由编译器兜住，不靠测试数一遍：
/// 缺任一族 ⇒ 展开的 `match` 不穷尽 ⇒ **编译期**失败；同一族写两遍 ⇒ `unreachable_patterns`
/// 告警（本仓 `^warning:` 硬门会红）。
///
/// 本宏只在 `Family::entry` 内使用，模块内可见，**不导出**。
macro_rules! family_dispatch {
    (
        $slf:expr, $func:ident, $params:ident, $state:ident;
        $($family:ident => $module:ident),+ $(,)?;
        $special:ident => $special_body:block
    ) => {
        match $slf {
            $(
                Family::$family => {
                    let mut sim = $state.sim.lock().unwrap();
                    crate::$module::dispatch($func, $params, &mut sim)
                }
            )+
            Family::$special => $special_body,
        }
    };
}

/// 一条 socket 命令所属的**命令族**。
///
/// 9 个族各有一个自有协议入口（8 个实体族的签名是
/// `fn(&str, &Value, &mut Simulator) -> Option<String>`，结果族是
/// `fn(&str, &Value, &mut ResultRecorder, &Path) -> Option<String>`）；族内命令的实现全在
/// 各自模块里，本文件只保留「命令名 → 族」这一层路由，不再逐条命令写分支。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Family {
    /// 车辆族（`vehicle_api`，23 条）
    Vehicle,
    /// 信号族（`signal_api`，7 条）
    Signal,
    /// 路段族（`road_api`，4 条）
    Road,
    /// 车道族（`lane_api`，6 条）
    Lane,
    /// 检测器族（`detector_api`，4 条）
    Detector,
    /// 障碍物族（`obstacle_api`，2 条）
    Obstacle,
    /// 行人族（`people_api`，5 条）
    People,
    /// 非机动车族（`nmv_api`，5 条）
    Nmv,
    /// 结果族（`result_api`，1 条；T-801-03 新增的第 9 族）
    Result,
}

impl Family {
    /// 调本族的协议入口：认领 `func` ⇒ `Some(响应文本)`；不认领 ⇒ `None`。
    ///
    /// 接线**只有这一处**：8 个实体族的「族 → 模块」声明全部写在下面 `family_dispatch!` 的
    /// 调用里，结果族手写（分界理由见 `family_dispatch!` 的文档）。既有 5 条
    /// `*_family_entry_appears_exactly_once*` 测试直接扫本函数：4 个实体族断言「宏内声明恰好
    /// 1 处 + 宏外直调 0 处」（票 24 起，判据见 `assert_family_wired_once`），结果族仍按字面
    /// 直调计数（它没被宏化 ⇒ 其入口调用在本文件仍恰好 1 处，见
    /// `result_family_entry_appears_exactly_once_this_file`）。
    ///
    /// 锁的边界也在这里：实体族锁 `sim`，结果族锁 `recorder`（它只读记账、不读仿真状态
    /// ⇒ 两个文件写出期间**不占用**仿真锁，长写盘不会卡住 `simulationStep`）。
    /// 顶层 `dispatch` 因此**不**预取任何锁，避免「同线程二次加锁」死锁。
    fn entry(self, func: &str, params: &serde_json::Value, state: &ServerState) -> Option<String> {
        family_dispatch!(self, func, params, state;
            Vehicle => vehicle_api,
            Signal => signal_api,
            Road => road_api,
            Lane => lane_api,
            Detector => detector_api,
            Obstacle => obstacle_api,
            People => people_api,
            Nmv => nmv_api;
            Result => {
                let mut recorder = state.recorder.lock().unwrap();
                crate::result_api::dispatch(func, params, &mut recorder, &state.result_dir)
            }
        )
    }
}

/// **命令族规范表**：`命令名 → 族` 的唯一登记处（TD-84，T-801-01 消费）。
///
/// 为什么存在：8 个族原先以平级 `.or_else` 钩子串在 `dispatch` 的兜底分支里，「一条命令
/// 只属一个族」没有任何断言——一条复制粘贴写重名的命令会被前位钩子静默吞掉，**成死代码
/// 且全部测试仍然绿**。改成表驱动后，`dispatch` 先查这张表定位族再调族入口，
/// 「一条命令恰好属一个族」变成可机器校验的断言（见本文件 `tests` 里 6 条 T-801-01 断言，
/// 对应票面 AC1–AC6）。
///
/// 登记纪律：新增命令 = ① 在族模块内实现并加进该族 `dispatch` 的 match 臂；
/// ② **在本表的对应族段里加一行**。只做 ① 不做 ② ⇒ 该命令永远走不到（`dispatch` 查不到表项
/// 即落兜底串），是一个**静默**的失效。
///
/// # 残留风险（如实登记，不假装已覆盖）
///
/// 这条结构性缺口**已由双向断言覆盖**（T-801-10 消费，2026-12-05）：测试
/// `every_family_dispatch_arms_equal_its_claim_list_and_table_entries` 用 `include_str!` 把 9 个族模块的源码
/// 嵌进来、抽出各自 `dispatch` 的 match 臂，再与「手写字面量清单」和「本表的该族条目」**两向集合相等**比对。
/// ⇒「只实现、不登记本表」现在**会红**（实测：给 `vehicle_api::dispatch` 插一条表外臂 ⇒ 2 条断言 FAILED；
/// 同一变异在 T-801-10 之前是 611/611 全绿、命令成死代码）。旧版注释这里写的「本文件的断言抓不到它」已过期。
///
/// **仍存的盲区（结构上抓不到，不是「已覆盖」）**：match 臂的三种写法 —— ① `"a" | "b" => …`（多模式一臂）、
/// ② 带 guard 的臂（`if … =>`）、③ 命令名先存常量再匹配。提取器只认「行首为 `"` 且闭合引号紧跟 `=>`」的形状；
/// 当前 9 个族入口**一个都不属**这类。另：`tools/proto_smoke.py` 是另一层独立护栏，但它只在恰好调用了
/// 这条新命令时才红 —— 所以「实现臂 / 手写清单 / 本表」三处的双向断言才是主判据。
///
/// 表内 57 条 + `dispatch` 里 11 条内联命令（`start` / `simulationStep` / … ）= 协议面 68 条。
/// 内联命令**不进本表**（它们直接操作 `Simulator` 的回合/时钟/RSU 状态，不属任何实体族）。
const COMMAND_FAMILY_TABLE: &[(&str, Family)] = &[
    // ---- 车辆族 23 条 ----
    ("getMultipleVehiclesInfo", Family::Vehicle),
    ("setSingleVehicleSpeed", Family::Vehicle),
    ("setMultipleVehiclesSpeed", Family::Vehicle),
    ("setSingleVehicleAcceleration", Family::Vehicle),
    ("setMultipleVehiclesAcceleration", Family::Vehicle),
    ("setSingleVehicleMaxSpeed", Family::Vehicle),
    ("setMultipleVehiclesMaxSpeed", Family::Vehicle),
    ("setSingleVehicleRoute", Family::Vehicle),
    ("setMultipleVehiclesRoute", Family::Vehicle),
    ("addVehicle", Family::Vehicle),
    ("addVehicleXY", Family::Vehicle),
    ("moveSingleVehicle", Family::Vehicle),
    ("moveMultipleVehicles", Family::Vehicle),
    ("removeVehicle", Family::Vehicle),
    ("getDepartedVehicleIdList", Family::Vehicle),
    ("getArrivedVehicleIdList", Family::Vehicle),
    ("getAllVehiclesStatistics", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneLeft", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneRight", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneCenter", Family::Vehicle),
    ("getSingleVehicleForwardPathPoints", Family::Vehicle),
    ("setSingleVehicleTargetLane", Family::Vehicle),
    ("setMultipleVehiclesTargetLane", Family::Vehicle),
    // ---- 信号族 7 条 ----
    ("getTrafficLightIdList", Family::Signal),
    ("getSingleTrafficLightInfo", Family::Signal),
    ("getMultipleTrafficLightsInfo", Family::Signal),
    ("getAllTrafficLightsInfo", Family::Signal),
    ("setCurrentPhaseId", Family::Signal),
    ("setPhaseState", Family::Signal),
    ("setPhaseDuration", Family::Signal),
    // ---- 路段族 4 条 ----
    ("getEdgeIdList", Family::Road),
    ("getSingleEdgeInfo", Family::Road),
    ("getMultipleEdgesInfo", Family::Road),
    ("getAllEdgesInfo", Family::Road),
    // ---- 车道族 6 条（与路段族合计 10 条，对应 M3 的「路段+车道」口径）----
    ("getLaneIdList", Family::Lane),
    ("getSingleLaneInfo", Family::Lane),
    ("getAllLanesInfo", Family::Lane),
    ("setLaneSpeedLimit", Family::Lane),
    ("setLaneOpen", Family::Lane),
    ("setLaneVehicleTypeRestriction", Family::Lane),
    // ---- 检测器族 4 条 ----
    ("getDataCaptureIdList", Family::Detector),
    ("getSingleDataCaptureInfo", Family::Detector),
    ("getMultipleDataCapturesInfo", Family::Detector),
    ("getAllDataCapturesInfo", Family::Detector),
    // ---- 障碍物族 2 条 ----
    ("addObstacle", Family::Obstacle),
    ("getAllObstaclesInfo", Family::Obstacle),
    // ---- 行人族 5 条 ----
    ("addPeopleXY", Family::People),
    ("moveSinglePeople", Family::People),
    ("removePeople", Family::People),
    ("getPeopleIdList", Family::People),
    ("getSinglePeopleInfo", Family::People),
    // ---- 非机动车族 5 条 ----
    ("getNonMotorIdList", Family::Nmv),
    ("getSingleNonMotorInfo", Family::Nmv),
    ("addNonMotorXY", Family::Nmv),
    ("moveSingleNonMotor", Family::Nmv),
    ("removeNonMotor", Family::Nmv),
    // ---- 结果族 1 条（T-801-03 新增的第 9 族；`spec.md` §4.8 的「表内 57 条」）----
    ("showSimulationResult", Family::Result),
];

fn dispatch(req: &str, state: &ServerState) -> String {
    let parsed: serde_json::Value = match serde_json::from_str(req) {
        Ok(v) => v,
        Err(e) => return format!("请求失败：JSON 解析错误 {e}"),
    };
    let func = parsed.get("clientRequestFunction").and_then(|v| v.as_str()).unwrap_or("");
    let params = parsed.get("clientRequestParameter").cloned().unwrap_or(serde_json::Value::Null);

    match func {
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
                return fail("speedLimitKmh must be finite and non-negative".to_string());
            };
            if !kmh.is_finite() || kmh < 0.0 {
                return fail("speedLimitKmh must be finite and non-negative".to_string());
            }
            let mut sim = state.sim.lock().unwrap();
            let rsu_ok = sim
                .net
                .rsu
                .as_ref()
                .map(|r| r.enabled && r.name == rsu_id)
                .unwrap_or(false);
            if !rsu_ok {
                return fail(format!("RSU does not exist or is inactive: {rsu_id}"));
            }
            if !sim.has_vsl_zone() {
                return fail(format!("RSU has no VSL control zone: {rsu_id}"));
            }
            sim.set_rsu_speed_limit(kmh);
            "设置RSU目标限速成功".to_string()
        }
        "getRsuReceivedBsms" => handle_get_bsms(&params, state),
        "getAllVehiclesInfo" => handle_get_all_vehicles(&params, state),
        "getVehicleCount" => {
            let c = state.sim.lock().unwrap().vehicle_count();
            format!("{c}")
        }
        "getVehicleIdList" => {
            let ids: Vec<String> = state.sim.lock().unwrap().vehicles.keys().cloned().collect();
            serde_json::to_string(&ids).unwrap_or_else(|_| "[]".to_string())
        }
        "getSingleVehicleInfo" => handle_get_single_vehicle(&params, state),
        _ => {
            // 9 个族共用**一个**入口（spec「协议口只开一个钩子」）：先查规范表定位族，
            // 再调该族入口。表是「命令名 → 族」的唯一登记处（TD-84 / T-801-01）——
            // 后续票新增命令只需在 `COMMAND_FAMILY_TABLE` 的对应族段里加一行 + 在族模块内
            // 实现，不再逐条触碰本函数（取代原先 8 个平级 `.or_else` 钩子的串联：
            // 那条链上一条重名命令会被前位钩子静默吞掉，成死代码且全绿）。
            //
            // M3 T-302：路段族（4 条）与车道族（6 条）在 M3 首票就被全部迁出本文件——
            // 其中 `getEdgeIdList` / `getSingleEdgeInfo` 原是本文件的逐条分支，且旧口径
            // 与要复刻的原版口径不符（`preflight.md` §8.1），故连旧实现一并删除，
            // 由 T-304 在 `road_api.rs` 内重写。
            let Some((_, family)) = COMMAND_FAMILY_TABLE.iter().find(|(name, _)| *name == func)
            else {
                return format!("请求失败：未实现 {func}");
            };
            // 锁由 `Family::entry` 各臂自行获取（实体族锁 `sim`、结果族锁 `recorder`）——
            // 顶层**不**预取锁，否则结果族在写盘期间会白占仿真锁，且同线程二次加锁会死锁。
            // 表说这条命令归 `family`，入口却回 `None` ⇒ 表与族内认领集合已经不一致。
            // 这正是 T-801-01 的可失败性设计点：删掉族入口里的一条 match 臂而表不动时，
            // 该命令落在这个兜底串上，`every_table_command_is_dispatchable` 当场红。
            family
                .entry(func, &params, state)
                .unwrap_or_else(|| format!("请求失败：未实现 {func}"))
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use crate::result_api::test_support::TempDir;
    use std::io::Read;

    /// 测试用服务端状态：仿真内核是**空路网**，结果落盘目录是**新建的临时目录**。
    ///
    /// 返回 `(状态, 目录守卫)`：守卫析构即递归删除目录，故临时目录不跨用例残留。
    /// 绑定务必用 `_tmp`（带下划线前缀但**不是** `_` —— 后者会当场析构，目录在用例中途消失）。
    /// 本批所有落盘断言都跑在这个注入目录上，**绝不**往生产的 `C:\simfiles\` 写测试垃圾。
    fn state_and_dir() -> (SharedState, TempDir) {
        state_and_dir_with(Network::default())
    }

    /// `state_and_dir` 的可指定路网版本（检测器/障碍物等用例要自带路网）。
    fn state_and_dir_with(net: Network) -> (SharedState, TempDir) {
        let tmp = TempDir::new("server");
        let state = Arc::new(ServerState::new(Simulator::new(net, 0.1), tmp.path()));
        (state, tmp)
    }

    fn ask(state: &SharedState, func: &str, params: &str) -> String {
        dispatch(
            &format!(r#"{{"clientRequestFunction":"{func}","clientRequestParameter":{params}}}"#),
            state,
        )
    }

    /// 带一个 RSU 的空路网（RSU 命令不需要车流即可验证协议面）。
    fn net_with_rsu() -> Network {
        let mut net = Network::default();
        net.rsu = Some(crate::network::Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 1000.0,
            road_no: 1,
            enabled: true,
        });
        net
    }

    /// **批次 91 / TD-152**：`setRsuSpeedLimit` 的三条失败串（源码 `ClientRequest.java:298-321` 把
    /// `IllegalArgumentException/IllegalStateException` 包成 `设置RSU目标限速失败：{msg}`）。
    #[test]
    fn set_rsu_speed_limit_validates_parameters_and_rsu() {
        let (state, _tmp) = state_and_dir_with(net_with_rsu());
        // ① 缺 speedLimitKmh / 负数 ⇒ 同一条原版文案
        for params in [r#"{"rsuId":"RSU_1"}"#, r#"{"rsuId":"RSU_1","speedLimitKmh":-1}"#] {
            let resp = ask(&state, "setRsuSpeedLimit", params);
            assert_eq!(
                resp, "设置RSU目标限速失败：speedLimitKmh must be finite and non-negative",
                "非法限速必须回原版文案（参数 {params}），实得 {resp}"
            );
        }
        // ② 未知/停用 RSU
        let resp = ask(&state, "setRsuSpeedLimit", r#"{"rsuId":"RSU_9","speedLimitKmh":60}"#);
        assert_eq!(
            resp, "设置RSU目标限速失败：RSU does not exist or is inactive: RSU_9",
            "未知 RSU 必须回原版文案，实得 {resp}"
        );
        // ③ 无 VSL 控制区（本测试网只有 RSU、没有加速车道）
        let resp = ask(&state, "setRsuSpeedLimit", r#"{"rsuId":"RSU_1","speedLimitKmh":60}"#);
        assert_eq!(
            resp, "设置RSU目标限速失败：RSU has no VSL control zone: RSU_1",
            "无 VSL 区必须回原版文案，实得 {resp}"
        );
    }

    /// **批次 90 / TD-151**：`getRsuReceivedBsms` 的 id 校验（源码 `CommunicationInterface.java:31-37`）。
    #[test]
    fn bsm_unknown_rsu_id_reports_original_error() {
        let (state, _tmp) = state_and_dir_with(net_with_rsu());
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_9","afterSequence":0}"#);
        assert_eq!(
            resp, "RSU does not exist or is inactive: RSU_9",
            "未知 RSU id 必须回原版错误串，实得 {resp}"
        );
    }

    /// **批次 90 / TD-151**：游标越界（源码 `RSUAppLayer.java:67-102`）。
    #[test]
    fn bsm_cursor_beyond_last_sequence_reports_invalid_cursor() {
        let (state, _tmp) = state_and_dir_with(net_with_rsu());
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":5}"#);
        assert_eq!(
            resp, "Invalid BSM cursor; reset afterSequence to 0 for a new simulation",
            "越界游标必须回原版错误串，实得 {resp}"
        );
    }

    /// **批次 90 / TD-151**：`attributes` 非列表 / 未知属性的两条错误串
    /// （源码 `ReceivedBsmRecord.java:41-56`），以及 `firstAvailableSequence` / `truncated` 的真实口径。
    #[test]
    fn bsm_attribute_validation_and_empty_buffer_fields() {
        let (state, _tmp) = state_and_dir_with(net_with_rsu());
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","attributes":"x"}"#);
        assert_eq!(resp, "attributes不是列表类型", "非列表 attributes，实得 {resp}");
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","attributes":["nope"]}"#);
        assert_eq!(resp, "未知BSM属性：nope", "未知属性，实得 {resp}");

        // 空缓存：firstAvailableSequence = lastSequence + 1 = 1，truncated = false
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":0}"#);
        let v: serde_json::Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(v["firstAvailableSequence"], 1, "空缓存 firstAvailableSequence，实得 {resp}");
        assert_eq!(v["truncated"], false, "空缓存 truncated 必须 false，实得 {resp}");
        assert_eq!(v["messages"].as_array().map(|a| a.len()), Some(0), "空缓存无消息，实得 {resp}");

        // 缓存已淘汰到序号 5（模拟：已发出 10 条、前 4 条被淘汰）⇒ firstAvailableSequence=5，
        // truncated = (after + 1 < 5)
        {
            let mut sim = state.sim.lock().unwrap();
            sim.next_bsm_seq = 10;
            sim.bsm_first_seq = 5;
        }
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":2}"#);
        let v: serde_json::Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(v["firstAvailableSequence"], 5, "淘汰后 firstAvailableSequence，实得 {resp}");
        assert_eq!(v["truncated"], true, "after=2 < first-1 ⇒ truncated 必须 true，实得 {resp}");
        let resp = ask(&state, "getRsuReceivedBsms", r#"{"rsuId":"RSU_1","afterSequence":4}"#);
        let v: serde_json::Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(v["truncated"], false, "after=4 = first-1 ⇒ truncated 必须 false，实得 {resp}");
    }

    /// T-204 验收 5：`getTrafficLightIdList` 经 `server::dispatch` 端到端可答，
    /// 且既有命令的响应**一字不变**（不因新增钩子而改变去向）。
    ///
    /// 判别式用「**不是** `请求失败：未实现 …`」而不是断言 id 列表内容：
    /// 本测试只证明**路由**通了（内容正确性归 `signal_api` 的单测），
    /// 这样将来 id 列表算法变化不会碎掉这条路由测试。
    #[test]
    fn server_routes_signal_command_to_signal_api() {
        let (state, _tmp) = state_and_dir();
        let resp = ask(&state, "getTrafficLightIdList", "{}");
        assert!(
            !resp.contains("未实现"),
            "信号族命令必须已被认领，实际得到 {resp:?}"
        );
        assert!(resp.starts_with('[') && resp.ends_with(']'),
                "Java List 文本形态：{resp:?}");

        // 既有命令不受影响：内核命令 + 车辆族命令 + 未知命令三条各锁一条
        assert_eq!(ask(&state, "getSimulationTime", "{}"), "0.0000");
        assert_eq!(ask(&state, "getVehicleCount", "{}"), "0");
        let unknown = ask(&state, "不存在的命令", "{}");
        assert_eq!(unknown, "请求失败：未实现 不存在的命令",
                   "未知命令仍落到既有兜底：{unknown:?}");
    }

    /// T-302 验收 7（AC7）：**10 条**路段/车道命令经 `server::dispatch` 全部**不落**
    /// 既有兜底 `请求失败：未实现 <func>`。
    ///
    /// 判别式用「不等于兜底串」而非「不含『未实现』子串」：T-302 的占位串按票面 §2
    /// 形态是 `请求失败：T-30x 未实现 {func}`，字面上含「未实现」——两者对子串的要求
    /// 互相矛盾，故取整串判等这个可同时满足的口径（本票 concern，见证据文件）。
    ///
    /// 本测试只证明**路由**通了（内容正确性归 `road_api` / `lane_api` 的单测与 T-304/T-305），
    /// 于是实体实现变化不会碎掉这条路由测试。
    #[test]
    fn server_routes_road_and_lane_commands_to_their_modules() {
        let (state, _tmp) = state_and_dir();
        let commands = [
            // 路段族 4 条
            "getEdgeIdList",
            "getSingleEdgeInfo",
            "getMultipleEdgesInfo",
            "getAllEdgesInfo",
            // 车道族 6 条
            "getLaneIdList",
            "getSingleLaneInfo",
            "getAllLanesInfo",
            "setLaneSpeedLimit",
            "setLaneOpen",
            "setLaneVehicleTypeRestriction",
        ];
        assert_eq!(commands.len(), 10, "本批恰好 10 条命令");
        for func in commands {
            let resp = ask(&state, func, "{}");
            assert_ne!(
                resp,
                format!("请求失败：未实现 {func}"),
                "{func} 必须已被 road_api/lane_api 认领，实际 {resp:?}"
            );
        }
        // 反向断言：兜底分支仍对**真未知**命令生效（证明上面对比的是同一个兜底串）
        assert_eq!(ask(&state, "不存在的命令", "{}"), "请求失败：未实现 不存在的命令");
    }

    /// 期末四轴 Critical 回归：**响应体里的裸换行不得把帧拆开**。
    /// 复现：同一连接依次发 `removeVehicle{vehicleId:"a\nb"}` → `getVehicleCount` →
    /// `getSimulationTime`。修复前（写帧不做消毒）第 2 个请求读到 `b不在路网中`、
    /// 第 3 个读到 `0`——每条响应此后固定错一格且无任何报错。
    /// 这里把三条响应按真实顺序封帧再按换行切分，等价于客户端逐条 `read_line`。
    #[test]
    fn response_newlines_do_not_break_framing() {
        let (state, _tmp) = state_and_dir();
        let first = ask(&state, "removeVehicle", r#"{"vehicleId":"a\nb"}"#);
        assert!(first.contains('\n'), "前提：失败串原样回显了含换行的 id：{first:?}");
        let second = ask(&state, "getVehicleCount", "{}");
        let third = ask(&state, "getSimulationTime", "{}");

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

    /// TD-28：**只发字节不发换行**的客户端必须被断开，且**服务仍在监听**。
    ///
    /// 复现：连上去连发 100 KiB 不含 `\n` 的字节。修复前 `read_line` 无上限 ⇒ 该连接无限吃内存，
    /// 而接受循环是单线程串行 ⇒ 后续客户端全部连不上。
    /// 断言三件事：① 该连接被服务端关闭；② 新连接仍可建立；③ 新连接上的正常请求照常应答。
    #[test]
    fn oversized_request_line_disconnects_and_service_keeps_accepting() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        {
            let state = state.clone();
            std::thread::spawn(move || accept_loop(&listener, state));
        }

        // ① 100 KiB 不含换行：服务端应在越过 64 KiB 上限时断开
        let mut flooder = TcpStream::connect(addr).expect("connect flooder");
        flooder.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        let chunk = vec![b'a'; 1024];
        let mut sent = 0usize;
        for _ in 0..100 {
            if flooder.write_all(&chunk).is_err() {
                break; // 对端断开 => write 失败，也是「连接被关闭」的证据
            }
            sent += chunk.len();
        }
        assert!(
            sent > LINE_LIMIT,
            "客户端须先越过 {LINE_LIMIT} 字节上限才可能触发防护，实际只发出 {sent} 字节"
        );
        let mut sink: Vec<u8> = Vec::new();
        match flooder.read_to_end(&mut sink) {
            Ok(n) => assert_eq!(n, 0, "超限请求不得得到任何响应字节，实际读到 {sink:?}"),
            Err(e) => assert!(
                e.kind() != std::io::ErrorKind::WouldBlock && e.kind() != std::io::ErrorKind::TimedOut,
                "连接必须被服务端关闭，而不是让客户端干等：{e}"
            ),
        }

        // ②③ 服务仍在线：新连接 + 正常请求照常应答
        let mut client = TcpStream::connect(addr).expect("超限断连后服务必须仍可接受新连接");
        client.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        client
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("write");
        let mut reply = [0u8; 7];
        client.read_exact(&mut reply).expect("read_exact");
        assert_eq!(&reply, b"0.0000\n", "服务仍应对正常请求作答");
    }

    /// TD-28：**读超时必须断连且不报错上抛**。
    ///
    /// 复现：连上后只发 `abc`（无换行）就静默。修复前无 `set_read_timeout` ⇒ `read_line` 永久阻塞，
    /// 单线程接受循环被冻死。断言：① 服务端在超时后关闭连接（客户端读到 EOF）；
    /// ② `handle_client` 返回 `Ok(())`——超时属**该连接的正常终结**，不能把错误抛给接受循环
    /// （工单要求：不要让整个服务退出）。
    ///
    /// 超时值经 `handle_client_with` 注入 200 ms，测试不必真等 300 s；
    /// 走的是与生产同一条读取路径，只换超时参数。
    #[test]
    fn idle_client_is_disconnected_by_read_timeout_without_failing_the_server() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let handler = std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            handle_client_with(stream, state, Duration::from_millis(200))
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        client.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        client.write_all(b"abc").expect("write 半行（无换行）");

        let mut buf = [0u8; 16];
        match client.read(&mut buf) {
            Ok(0) => {} // EOF：服务端主动断开，符合预期
            Ok(n) => panic!("半行请求不得得到任何响应字节，实际读到 {n} 字节: {:?}", &buf[..n]),
            Err(e) => panic!(
                "超时后服务端必须关闭连接、让客户端读到 EOF，而不是干等：{e}"
            ),
        }

        let result = handler.join().expect("handler 线程不应 panic");
        assert!(result.is_ok(), "读超时不是连接错误，必须返回 Ok(())，实际 {result:?}");
    }

    /// TD-28 的正向护栏：加读侧防护**不得**改变正常请求的响应字节。
    ///
    /// 断言逐字节相等（含帧尾 `\n`），期望值来自协议契约本身：
    /// `getSimulationTime` 在 `start` 之前返回 `0.0000`（`Simulator::new` 未推进）。
    /// 走真实 socket（而非直调 `dispatch`），才能覆盖「读侧防护 + 写帧」的整条链。
    #[test]
    fn well_formed_request_still_gets_its_exact_bytes_over_the_socket() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            let _ = handle_client_with(stream, state, Duration::from_secs(5));
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        client.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        client
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("write");

        let mut got: Vec<u8> = Vec::new();
        let mut buf = [0u8; 64];
        while !got.ends_with(b"\n") {
            let n = client.read(&mut buf).expect("read");
            assert!(n > 0, "响应未以换行收尾就断流，已读到 {got:?}");
            got.extend_from_slice(&buf[..n]);
        }
        assert_eq!(got, b"0.0000\n", "正常请求的响应必须逐字节不变");
    }

    /// 边界的**两侧**都要锁：恰好 64 KiB 的请求行必须仍被接受，多 1 字节才断。
    ///
    /// 这条防的是上限比较符的 off-by-one（`>` 写成 `>=`）：症状是「恰好满额的正常请求莫名断连」，
    /// 而不是超限告警——不会有任何日志提示，排查成本极高。
    #[test]
    fn line_limit_boundary_accepts_exactly_at_limit_and_rejects_one_byte_more() {
        let at_limit = |pad: usize| {
            // 一条合法 JSON 请求，用空白填充到目标长度（空白在 `trim` 后不影响解析）。
            let prefix = r#"{"clientRequestFunction":"getSimulationTime","clientRequestParameter":{}}"#;
            assert!(prefix.len() < LINE_LIMIT);
            let mut s = String::from(prefix);
            s.push_str(&" ".repeat(LINE_LIMIT - pad - prefix.len()));
            assert_eq!(s.len(), LINE_LIMIT - pad, "构造失败：填充长度不对");
            s
        };

        let run = |body: &str| -> Vec<u8> {
            let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
            let addr = listener.local_addr().expect("local_addr");
            let (state, _tmp) = state_and_dir();
            std::thread::spawn(move || {
                let (stream, _peer) = listener.accept().expect("accept");
                let _ = handle_client_with(stream, state, Duration::from_secs(5));
            });
            let mut client = TcpStream::connect(addr).expect("connect");
            client.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
            let mut payload = body.as_bytes().to_vec();
            payload.push(b'\n');
            client.write_all(&payload).expect("write");
            let mut got: Vec<u8> = Vec::new();
            let mut buf = [0u8; 64];
            loop {
                match client.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        got.extend_from_slice(&buf[..n]);
                        if got.ends_with(b"\n") {
                            break;
                        }
                    }
                    Err(_) => break,
                }
            }
            got
        };

        // 恰好 LINE_LIMIT 字节内容 + 换行 ⇒ 合法，仍得到正常响应
        assert_eq!(run(&at_limit(0)), b"0.0000\n", "恰好 64 KiB 的请求行必须仍被接受");
        // 多 1 字节 ⇒ 超限，断连且无任何响应字节
        let one_over = { let mut s = at_limit(0); s.push(' '); s };
        assert_eq!(run(&one_over), b"", "超过 64 KiB 1 字节即应断连且不应答");
    }

    fn read_line_bytes(stream: &mut TcpStream, timeout: Duration) -> Vec<u8> {
        stream.set_read_timeout(Some(timeout)).expect("set client read timeout");
        let mut got = Vec::new();
        let mut buf = [0u8; 64];
        loop {
            let n = stream.read(&mut buf).expect("read response");
            assert!(n > 0, "响应未以换行收尾就断流，已读到 {got:?}");
            got.extend_from_slice(&buf[..n]);
            if got.ends_with(b"\n") {
                return got;
            }
        }
    }

    fn assert_closed_without_bytes(stream: &mut TcpStream, timeout: Duration) {
        stream.set_read_timeout(Some(timeout)).expect("set client read timeout");
        let mut buf = [0u8; 16];
        match stream.read(&mut buf) {
            Ok(0) => {}
            Ok(n) => panic!("超时/超限连接不得得到响应字节，实际读到 {n}: {:?}", &buf[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::ConnectionReset | std::io::ErrorKind::ConnectionAborted
                ) => {}
            Err(e) => panic!("应读到服务端关闭连接（EOF/连接重置），而不是读超时等错误：{e}"),
        }
    }

    /// T-105B AC3/AC2：慢速分段（段间隔 < read_timeout、总时长跨过 line_deadline）必须被
    /// 断连、零响应；接受循环继续运行，新客户端正常得到逐字节响应（服务恢复）。
    #[test]
    fn slow_segmented_request_exceeding_line_deadline_disconnects_and_service_recovers() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let line_deadline = Duration::from_millis(500);
        let read_timeout = Duration::from_secs(5);
        std::thread::spawn(move || {
            let _ = accept_loop_with_limits(&listener, state, read_timeout, line_deadline);
        });

        let mut slow = TcpStream::connect(addr).expect("connect slow");
        slow.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        // 每 80ms 发 1 字节、持续约 1.2s（> 500ms 总期限）；每段间隔 80ms << 5s 空闲超时。
        // 总期限实现应在 ~500ms 关连接；若实现按每段重置期限，则会等到停止发送后 500ms
        // 才关，末尾 300ms 的读断言会超时失败。
        for byte in b"{\"clientRequestF".iter().take(15) {
            if slow.write_all(&[*byte]).is_err() {
                break;
            }
            std::thread::sleep(Duration::from_millis(80));
        }
        assert_closed_without_bytes(&mut slow, Duration::from_millis(300));

        // 接受循环继续：新客户端正常拿到逐字节响应。
        let mut fresh = TcpStream::connect(addr).expect("connect fresh");
        fresh
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("fresh write");
        assert_eq!(read_line_bytes(&mut fresh, Duration::from_secs(5)), b"0.0000\n");
    }

    /// T-105B AC4/AC6（期限内侧）：分段发送但总时长远小于 line_deadline ⇒ 正常应答，
    /// 不误杀分段请求，响应逐字节不变。
    #[test]
    fn segmented_request_within_line_deadline_gets_exact_response() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        std::thread::spawn(move || {
            let _ = accept_loop_with_limits(
                &listener,
                state,
                Duration::from_secs(5),
                Duration::from_millis(500),
            );
        });

        let payload = b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n";
        let split = payload.len() / 2;
        let mut client = TcpStream::connect(addr).expect("connect");
        client.write_all(&payload[..split]).expect("write part 1");
        std::thread::sleep(Duration::from_millis(50));
        client.write_all(&payload[split..]).expect("write part 2");
        assert_eq!(read_line_bytes(&mut client, Duration::from_secs(5)), b"0.0000\n");
    }

    /// T-105B AC4：长连接每行期限独立重置——两请求各在期限内完成，但累计时间跨过期限，
    /// 两请求都必须成功（期限不是连接级累计）。
    #[test]
    fn line_deadline_resets_for_each_request_on_long_connection() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        std::thread::spawn(move || {
            let _ = accept_loop_with_limits(
                &listener,
                state,
                Duration::from_secs(5),
                Duration::from_millis(500),
            );
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        client
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("write req1");
        assert_eq!(read_line_bytes(&mut client, Duration::from_secs(5)), b"0.0000\n");
        // 超过 line_deadline 但小于 read_timeout 的空闲间隔：下一行重新起算期限。
        std::thread::sleep(Duration::from_millis(750));
        client
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("write req2");
        assert_eq!(read_line_bytes(&mut client, Duration::from_secs(5)), b"0.0000\n");
    }

    /// T-105B AC5：首字节后静默的半行由 line_deadline 断连、返回 Ok(())（不让服务退出）。
    #[test]
    fn idle_half_line_is_disconnected_by_line_deadline_without_failing_the_server() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let handler = std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            handle_client_with_limits(
                stream,
                state,
                Duration::from_secs(5),
                Duration::from_millis(250),
            )
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        client.write_all(b"abc").expect("write 半行（无换行）");
        assert_closed_without_bytes(&mut client, Duration::from_secs(3));
        let result = handler.join().expect("handler 线程不应 panic");
        assert!(result.is_ok(), "行期限超时返回 Ok(())，实际 {result:?}");
    }

    /// T-105B AC5：首字节前空闲由注入的 read_timeout 断连，不被 line_deadline 抢跑。
    #[test]
    fn idle_before_first_byte_is_disconnected_by_read_timeout_not_line_deadline() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let handler = std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            handle_client_with_limits(
                stream,
                state,
                Duration::from_millis(250),
                Duration::from_secs(5),
            )
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        assert_closed_without_bytes(&mut client, Duration::from_secs(3));
        let result = handler.join().expect("handler 线程不应 panic");
        assert!(result.is_ok(), "空闲读超时返回 Ok(())，实际 {result:?}");
    }

    /// T-105B AC7：对端在半个请求上断开（EOF 无换行）时，未超限未超期的半行照旧处理。
    #[test]
    fn partial_request_without_newline_at_eof_is_still_processed() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let handler = std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            handle_client_with(stream, state, Duration::from_secs(5))
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        client
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}")
            .expect("write 半行");
        client.shutdown(std::net::Shutdown::Write).expect("shutdown write");
        assert_eq!(read_line_bytes(&mut client, Duration::from_secs(5)), b"0.0000\n");
        let result = handler.join().expect("handler 线程不应 panic");
        assert!(result.is_ok(), "EOF 半行正常终结，实际 {result:?}");
    }

    /// **T-108C**：请求行是非法 UTF-8 时必须断开该连接且零响应；接受循环继续服务新连接。
    ///
    /// 断言三层：① 非法字节连接被关闭且无任何响应字节；② 接受循环未退出；③ 新客户端合法请求
    /// 逐字得到 `0.0000\n`（协议契约，与 `well_formed_request_still_gets_its_exact_bytes_over_the_socket` 同源）。
    #[test]
    fn invalid_utf8_request_line_disconnects_and_server_keeps_accepting() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        std::thread::spawn(move || {
            let _ = accept_loop_with_limits(
                &listener,
                state,
                Duration::from_secs(5),
                Duration::from_secs(5),
            );
        });

        for bad in [&b"\xff\xfe\n"[..], &b"\xc3\x28\n"[..]] {
            let mut client = TcpStream::connect(addr).expect("connect invalid");
            client.write_all(bad).expect("write invalid utf8");
            assert_closed_without_bytes(&mut client, Duration::from_secs(3));
        }

        let mut fresh = TcpStream::connect(addr).expect("connect fresh");
        fresh
            .write_all(b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n")
            .expect("fresh write");
        assert_eq!(read_line_bytes(&mut fresh, Duration::from_secs(5)), b"0.0000\n");
    }

    /// **T-108C**：空行与纯空白行被跳过且不产生响应；同连接后续合法请求照常得到逐字响应。
    #[test]
    fn blank_lines_are_skipped_without_response() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind 随机端口");
        let addr = listener.local_addr().expect("local_addr");
        let (state, _tmp) = state_and_dir();
        let handler = std::thread::spawn(move || {
            let (stream, _peer) = listener.accept().expect("accept");
            handle_client_with_limits(stream, state, Duration::from_secs(5), Duration::from_secs(5))
        });

        let mut client = TcpStream::connect(addr).expect("connect");
        let req = b"{\"clientRequestFunction\":\"getSimulationTime\",\"clientRequestParameter\":{}}\n";
        // 空行 + 空白行 + 合法请求：前两行必须被跳过（零响应），首条响应来自合法请求。
        client.write_all(b"\n   \r\n").expect("write blank lines");
        client.write_all(req).expect("write req1");
        assert_eq!(
            read_line_bytes(&mut client, Duration::from_secs(5)),
            b"0.0000\n",
            "空行不得产生响应；首条响应必须来自随后的合法请求"
        );
        // 连接仍可用：再发一条合法请求仍得到逐字响应（空行没有破坏协议状态）。
        client.write_all(req).expect("write req2");
        assert_eq!(read_line_bytes(&mut client, Duration::from_secs(5)), b"0.0000\n");

        // 关闭写侧让服务端读到 EOF 并正常结束；handler 返回 Ok(()) 而不是 panic。
        client.shutdown(std::net::Shutdown::Write).expect("shutdown write");
        let result = handler.join().expect("handler 线程不应 panic");
        assert!(result.is_ok(), "空行跳过 / 正常请求后 EOF 返回 Ok(())，实际 {result:?}");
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

    // ============ T-413：第 5 个钩子（检测器族）============

    /// T-413 验收 7（AC7）第 1 条：检测器族命令经 `server::dispatch` **端到端可达**。
    ///
    /// 判别式两层（缺一不可）：
    /// 1. **不是**兜底串 `请求失败：未实现 …` —— 证明被检测器族入口认领（接线生效；
    ///    T-801-01 前这里写的是「第 5 个钩子」，改表驱动分派后钩子序号已不存在）；
    /// 2. **逐字等于 `[7, 8, 9]`** —— 证明路由到的是**检测器族**，而不是被别的族误认领
    ///    后给出了形态碰巧相似的响应（例如 `getEdgeIdList` 也返回 Java List 文本）。
    ///
    /// 内容正确性归 `detector_api` 的单测；这条只锁**路由**，故用逐字断言而非「非空」。
    #[test]
    fn server_routes_detector_command_to_detector_api() {
        let mut net = Network::default();
        net.capture_points = [(7, 1, 1, 50.0), (8, 1, 1, 150.0), (9, 1, 2, 100.0)]
            .into_iter()
            .map(|(dc_no, road_no, lane_no, location)| {
                crate::network::capture_point(dc_no, road_no, lane_no, location)
            })
            .collect();
        let (state, _tmp) = state_and_dir_with(net);

        let resp = ask(&state, "getDataCaptureIdList", "null");
        assert!(
            !resp.contains("未实现"),
            "检测器族命令必须已被第 5 个钩子认领，实际得到 {resp:?}"
        );
        assert_eq!(resp, "[7, 8, 9]", "必须路由到检测器族并返回采集点 id 列表");
    }

    // ============ 票 24（TD-93）：族臂宏化后的接线判据 ============
    //
    // 8 个实体族臂收进 `family_dispatch!` 之后，「本文件对某族入口的字面命中数」这一判据
    // **必然恒 0**：模块名与 `::dispatch` 在源码里不再相邻（拼接发生在宏展开期）。
    // 判据因此改扫**声明层**，并把断言拆成两向（见 `assert_family_wired_once`）：
    // ① 宏外直调必须为 0（唯一接线途径是宏调用里的声明）；② 宏内对本族的声明恰好 1 处且
    // 指向对的模块。合起来比旧判据更严（旧判据容忍「1 处直调」，新判据要求「0 处直调」）。
    // 结果族（第 9 族）没被宏化 ⇒ 它的旧判据原样保留（结果族入口的直调仍恰好 1 处）。

    /// 从 `Family::entry` 的**源码**里抽出 `family_dispatch!` 调用声明的「族 → 模块」接线对。
    ///
    /// 扫描口径（两条，目的是宁可漏报也不误报）：
    /// 1. 只扫 `fn entry(self` 起、到该函数体那个四空格缩进的 `}` 之间的行 —— 接线声明只可能
    ///    在这一处（顶层 `dispatch` 不直接调族入口）；
    /// 2. 只认「`族名 => 模块名`」形状且**模块名以 `_api` 结尾**的行 —— 结果族那一行是
    ///    `Result => {`（右值是块而不是模块名）⇒ 跳过它，这正是「非仿真锁族手写」的形态。
    ///
    /// 返回顺序 = 调用点顺序，**不去重**（同族写两遍由 `assert_family_wired_once` 的
    /// 「恰好 1 处」断言红，且 `unreachable_patterns` 会同时抬高 `^warning:` 计数）。
    fn family_dispatch_wiring() -> Vec<(&'static str, &'static str)> {
        let src = include_str!("server.rs");
        let head = src.find("fn entry(self").expect("本文件里必须有一个 fn entry(self 定义");
        let body = &src[head..];
        let end = body
            .find("\n}")
            .expect("entry 之后必须有 impl 块的顶格收尾 }（用它当扫描边界）");
        let body = &body[..end];
        assert!(
            body.contains("family_dispatch!("),
            "entry 必须经 family_dispatch! 接线（8 个实体族臂已宏化；把臂抄回去 = 回退成 8 行样板）"
        );
        let mut wiring: Vec<(&'static str, &'static str)> = Vec::new();
        for line in body.lines() {
            let line = line.trim();
            let Some((family, module)) = line.split_once(" => ") else {
                continue;
            };
            if !matches!(family.chars().next(), Some(c) if c.is_ascii_uppercase()) {
                continue;
            }
            let module = module.trim_end_matches(|c| c == ',' || c == ';').trim();
            if !module.ends_with("_api") {
                continue;
            }
            wiring.push((family, module));
        }
        wiring
    }

    /// 单族接线点的**双向**判据（票 24 起取代旧的「字面命中数 == 1」）。
    ///
    /// ① 本文件对该族入口的**直调**必须恰好 0 处 —— 8 个实体族的唯一接线途径是宏调用里的
    ///    声明；出现直调 = 绕开宏的第二条接线路径，正是旧测试要防的「同族入口两处并存」；
    /// ② 宏调用里对该族的声明必须**恰好 1 处**，且模块名逐字等于 `module` —— 接错模块会让
    ///    该族全部命令落兜底串（行为侧另由 `every_table_command_is_claimed_by_exactly_one_family`
    ///    与 `every_table_command_is_dispatchable_and_unknown_commands_fall_back` 独立兜住）。
    ///
    /// needle 用 `format!` 在**运行期**拼出 ⇒ 源码里不出现 `<module>::dispatch` 全字面量，
    /// 本测试不会把自己数进去（旧版用 `concat!` 是同一目的）。
    fn assert_family_wired_once(family: &str, module: &str) {
        let src = include_str!("server.rs");
        let direct = format!("{module}::dispatch");
        assert_eq!(
            src.matches(direct.as_str()).count(),
            0,
            "{module} 入口在本文件里不得再有直调：实体族的接线只经 family_dispatch! 声明一处"
        );
        let hits: Vec<&str> = family_dispatch_wiring()
            .into_iter()
            .filter(|(f, _)| *f == family)
            .map(|(_, m)| m)
            .collect();
        assert_eq!(
            hits,
            [module],
            "{family} 族在本文件的接线声明必须恰好 1 处且指向 {module}，实际 {hits:?}"
        );
    }

    /// T-413 验收 7（AC7）第 2 条：本文件对检测器族入口的接线点**恰好 1 处**。
    ///
    /// 口径同 M2 T-204（「本文件对信号族入口的字面命中数必须恰好为 1」）：防有人为了
    /// 「确保生效」再补一个钩子/分支，导致同族入口两处并存。
    ///
    /// **票 24 判据变更**：族臂宏化后模块名与 `::dispatch` 不再相邻，字面计数恒 0 ⇒ 判据改扫
    /// 声明层（宏外直调 0 处 + 宏内声明恰好 1 处），详见 `assert_family_wired_once`。
    /// 判据未被削弱：旧判据容忍 1 处直调，新判据要求 0 处直调 + 1 处声明。
    #[test]
    fn detector_family_entry_appears_exactly_once_in_this_file() {
        assert_family_wired_once("Detector", "detector_api");
    }

    // ============ T-501a：第 6 个钩子（障碍物族）============

    /// T-501a 验收 1（AC1）后半：障碍物族命令经 `server::dispatch` **端到端可达**。
    ///
    /// 判别式两层（缺一不可，口径同 `server_routes_detector_command_to_detector_api`）：
    /// 1. **不含** `未实现` —— 证明被障碍物族入口认领（接线生效；T-801-01 前写「第 6 个钩子」）；
    /// 2. **逐字等于 `添加障碍物成功`** —— 证明路由到的是**障碍物族**，而不是被别的族
    ///    误认领后给出了形态碰巧相似的响应。
    ///
    /// 内容正确性（形状/表/前缀分类）归 `obstacle_api` 的单测；这条只锁**路由**。
    #[test]
    fn server_routes_obstacle_command_to_obstacle_api() {
        let (state, _tmp) = state_and_dir();

        let resp = ask(
            &state,
            "addObstacle",
            r#"{"type":"落石","size":5,"x":100,"y":200}"#,
        );
        assert!(
            !resp.contains("未实现"),
            "障碍物族命令必须已被第 6 个钩子认领，实际得到 {resp:?}"
        );
        assert_eq!(resp, "添加障碍物成功", "必须路由到障碍物族并返回逐字成功串");
        // 读侧同样经**同一个**第 6 钩子可达（T-501b 起认领；T-501a 时点此断言是
        // 「仍回兜底」，本票把时点推进到「双命令」—— 钩子本身没变，只是族内多认领一条）。
        assert!(
            !ask(&state, "getAllObstaclesInfo", r#"{"attributes":["obstacleType"]}"#)
                .contains("未实现"),
            "读侧也必须经第 6 钩子认领（T-501b）"
        );
        // 且真未知命令的兜底串未被改动（同一匹配臂 —— 这条才是「兜底串确实存在」的判据）
        assert_eq!(ask(&state, "不存在的命令", "{}"), "请求失败：未实现 不存在的命令");
    }

    /// M5 期末评审 M2（变异存活修复）：`start` 分支的**清空契约**必须由**服务层分派**
    /// 直接锁住，而不是由 `obstacle_api` 侧直调 `Simulator::reset()` 冒充
    /// （评审实测：把本文件 `"start"` 臂的 `reset()` 换成空语句后，旧的
    /// `obstacle_api::start_path_clears_obstacles` 仍绿 ⇒ 529 全绿，契约零覆盖）。
    ///
    /// 本测试经 `dispatch` 的 `"start"` 臂真正走一遍，故**唯一**依赖
    /// `src/server.rs` 的 `"start" => { …; state.sim.lock().unwrap().reset(); … }` 那一行。
    /// 变异验证：把该行换成空语句 ⇒ 本测试必红（证据 `T-501-fix1.md` §M2）。
    ///
    /// 断言分两层：
    /// 1. 响应串逐字等于 `开启仿真成功`（证明确实走了 `start` 臂，不是别的臂/兜底）；
    /// 2. 障碍物表与读侧视图**都**回空（证明 `reset()` 真被执行，且清的是同一份状态）。
    #[test]
    fn server_start_clears_obstacles() {
        let (state, _tmp) = state_and_dir();
        assert_eq!(
            ask(&state, "addObstacle", r#"{"type":"落石","size":5,"x":100,"y":200}"#),
            "添加障碍物成功",
            "前置：放一块落石"
        );
        // 前置非空断言：否则「清零后为空」恒真，本测试没有区分力
        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(guard.obstacles.len(), 1, "前置：加 1 块后表里必须 1 项");
        }
        assert_ne!(
            ask(&state, "getAllObstaclesInfo", r#"{"attributes":["obstacleType"]}"#),
            "{}",
            "前置：start 之前读侧必须非空（否则本测试没有区分力）"
        );

        assert_eq!(
            ask(&state, "start", "{}"),
            "开启仿真成功",
            "必须走 dispatch 的 \"start\" 臂"
        );

        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(
                guard.obstacles.len(),
                0,
                "start 分支必须清空障碍物表（server.rs 的 \"start\" 臂漏接 reset 时此处红）"
            );
        }
        assert_eq!(
            ask(&state, "getAllObstaclesInfo", r#"{"attributes":["obstacleType"]}"#),
            "{}",
            "start 之后读侧必须回空对象（同一份状态被清）"
        );
    }

    /// T-501a 验收 1（AC1）第 2 条：本文件对障碍物族入口的接线点**恰好 1 处**。
    ///
    /// 同 `detector_family_entry_appears_exactly_once_in_this_file` 口径（票 24 起改扫声明层：
    /// 宏外直调 0 处 + 宏内声明 1 处，理由见 `assert_family_wired_once`）。
    #[test]
    fn obstacle_family_entry_appears_exactly_once_in_this_file() {
        assert_family_wired_once("Obstacle", "obstacle_api");
    }

    // ============ T-601b1：第 7 个钩子（行人族）============

    /// 一条合法的 `addPeopleXY` 参数（六个必填键；形态 = 官方客户端
    /// `interface_socket.py:2951-2956`：`peopleId` 是字符串、坐标是 `float`）。
    const LEGAL_ADD_PEOPLE: &str =
        r#"{"peopleId":"1","peopleTypeId":1,"x":10.5,"y":20.25,"z":0,"angle":0}"#;

    /// T-601b1 验收 8（AC8）第 1 条：行人族命令经 `server::dispatch` **端到端可达**。
    ///
    /// 判别式两层（缺一不可，口径同 `server_routes_obstacle_command_to_obstacle_api`）：
    /// 1. **不含** `未实现` —— 证明被行人族入口认领（接线生效；T-801-01 前写「第 7 个钩子」）；
    /// 2. **逐字等于** `添加行人成功` —— 证明路由到的是**行人族**，而不是被别的族
    ///    误认领后给出了形态碰巧相似的响应。
    ///
    /// 内容正确性（解析顺序 / pending 边界 / 族内错串）归 `people_api` 的单测；这条只锁**路由**。
    #[test]
    fn server_routes_people_command_to_people_api() {
        let (state, _tmp) = state_and_dir();
        let resp = ask(&state, "addPeopleXY", LEGAL_ADD_PEOPLE);
        assert!(
            !resp.contains("未实现"),
            "行人族命令必须已被第 7 个钩子认领，实际得到 {resp:?}"
        );
        assert_eq!(resp, "添加行人成功", "必须路由到行人族并返回逐字成功串");

        // T-601b2：写侧另两条也经**同一个**第 7 钩子可达（钩子本身没变，只是族内多认领两条）。
        // 判别式同上层：先证明「不落兜底」，再证明「回的是本族专属串」。
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功", "前置：让 id=1 落地");
        let moved = ask(
            &state,
            "moveSinglePeople",
            r#"{"peopleId":"1","x":30.5,"y":40.5,"z":0,"angle":270}"#,
        );
        assert!(!moved.contains("未实现"), "moveSinglePeople 必须已被认领，实际得到 {moved:?}");
        assert_eq!(moved, "移动行人成功", "必须路由到行人族并返回逐字成功串");

        let removed = ask(&state, "removePeople", r#"{"peopleId":"1"}"#);
        assert!(!removed.contains("未实现"), "removePeople 必须已被认领，实际得到 {removed:?}");
        assert_eq!(removed, "移除行人成功", "必须路由到行人族并返回逐字成功串");

        // 且真未知命令的兜底串未被改动（同一匹配臂 —— 这条才是「兜底串确实存在」的判据）
        assert_eq!(ask(&state, "不存在的命令", "{}"), "请求失败：未实现 不存在的命令");
    }

    /// T-601b1 验收 8（AC8）第 2 条：本文件对行人族入口的接线点**恰好 1 处**。
    ///
    /// 同检测器族/障碍物族口径（M2 T-204 起）：防有人为了「确保生效」再补一个钩子，
    /// 导致同族入口两处并存。票 24 起改扫声明层（宏外直调 0 处 + 宏内声明 1 处，理由见
    /// `assert_family_wired_once`）。
    #[test]
    fn people_family_entry_appears_exactly_once_this_file() {
        assert_family_wired_once("People", "people_api");
    }

    /// T-601b1 验收 8（AC8）第 3 条 / 用户裁决 Q4-A：`start` 臂经 `reset()` **同时**清
    /// 已落地的表与**未落地的 pending**。
    ///
    /// 为什么必须锁「pending 也清」：本票的 `addPeopleXY` **不立即落地**，所以
    /// 「清表」与「清 pending」是两件事 —— 只清表时，`start` 之后的第一次 `simulationStep`
    /// 会把早先入队的行人在新一局里「复活」。这条断言是本票唯一能抓到该形态的地方。
    ///
    /// 可失败性：把 `src/sim.rs` 的 `reset()` 里 `self.people.clear()` 换成
    /// `self.people` 的「只清表」形态、或把 `server.rs` 的 `"start"` 臂 `reset()` 换成空语句
    /// ⇒ 对应断言红（与 M5 的 `server_start_clears_obstacles` 同型）。
    #[test]
    fn server_start_clears_people() {
        let (state, _tmp) = state_and_dir();
        // 前置 1：一条**已落地**的行人（add → step）
        assert_eq!(ask(&state, "addPeopleXY", LEGAL_ADD_PEOPLE), "添加行人成功");
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        // 前置 2：一条**只入队未落地**的 pending
        assert_eq!(
            ask(
                &state,
                "addPeopleXY",
                r#"{"peopleId":"2","peopleTypeId":1,"x":1,"y":2,"z":0,"angle":0}"#
            ),
            "添加行人成功"
        );
        // 前置非空断言：否则「清零后为空」恒真，本测试没有区分力
        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(guard.people.ids(), vec![1], "前置：id=1 已落地");
        }

        assert_eq!(ask(&state, "start", "{}"), "开启仿真成功", "必须走 dispatch 的 \"start\" 臂");
        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(guard.people.len(), 0, "start 分支必须清空行人表（漏接 reset 时此处红）");
        }

        // 关键一步：再走一步 —— pending 若没被清，id=2 会在新一局里复活
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        {
            let guard = state.sim.lock().unwrap();
            assert!(
                guard.people.ids().is_empty(),
                "start 之后 pending 不得复活（只清表、不清 pending 的写法会在这里红），实得 {:?}",
                guard.people.ids()
            );
        }
    }

    /// 验收 AC7（T-601b2）第 3 条 / 用户裁决 Q4-A：`simulationRestart` 臂**也**清空行人表与
    /// **三个** pending 队列，且与 `"start"` 臂**分开断言**（不得合并成一条）。
    ///
    /// 为什么分开：两条复位命令在 `src/server.rs` 是**两个不同的匹配臂**，各自调 `reset()`。
    /// 合并写成一个测试时，「只接了一条臂」的缺陷会被另一条臂的绿灯掩盖 —— 这正是
    /// M5 修复轮 M2 抓到的伪测试形态。
    ///
    /// 可失败性：把 `"simulationRestart"` 臂的 `reset()` 换成空语句 ⇒ 三条断言全红。
    #[test]
    fn server_simulation_restart_clears_people() {
        let (state, _tmp) = state_and_dir();
        assert_eq!(ask(&state, "addPeopleXY", LEGAL_ADD_PEOPLE), "添加行人成功");
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        // 三条未消化的 pending 各一条：adds（新 id）/ moves / removals
        assert_eq!(
            ask(
                &state,
                "addPeopleXY",
                r#"{"peopleId":"2","peopleTypeId":1,"x":1,"y":2,"z":0,"angle":0}"#
            ),
            "添加行人成功",
            "前置：pending_adds 有 1 条"
        );
        assert_eq!(
            ask(
                &state,
                "moveSinglePeople",
                r#"{"peopleId":"1","x":5,"y":6,"z":0,"angle":90}"#
            ),
            "移动行人成功",
            "前置：pending_moves 有 1 条"
        );
        assert_eq!(
            ask(&state, "removePeople", r#"{"peopleId":"1"}"#),
            "移除行人成功",
            "前置：pending_removals 有 1 条"
        );
        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(guard.people.ids(), vec![1], "前置：id=1 已落地");
            assert_eq!(guard.people.pending_counts(), (1, 1, 1), "前置：三队列各 1 条");
        }

        assert_eq!(
            ask(&state, "simulationRestart", "{}"),
            "重启仿真成功",
            "必须走 dispatch 的 \"simulationRestart\" 臂"
        );
        {
            let guard = state.sim.lock().unwrap();
            assert_eq!(guard.people.len(), 0, "simulationRestart 必须清空行人表");
            assert_eq!(
                guard.people.pending_counts(),
                (0, 0, 0),
                "simulationRestart 必须清空三个 pending 队列"
            );
        }

        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        {
            let guard = state.sim.lock().unwrap();
            assert!(
                guard.people.ids().is_empty(),
                "simulationRestart 之后 pending 不得复活，实得 {:?}",
                guard.people.ids()
            );
        }
    }

    // ============ T-602a：第 8 个钩子（非机动车族）============

    /// 验收 AC1（T-602a）第 3 条：非机动车族命令经 `server::dispatch` **端到端可达**，
    /// 且返回的是**未绑定**串（不是兜底 `未实现`）。
    ///
    /// 判别式两层（缺一不可，口径同前七个钩子）：
    /// 1. **不含** `未实现` —— 证明被非机动车族入口认领（接线生效；T-801-01 前写「第 8 个钩子」）；
    /// 2. **逐字等于** `请求失败：非机动车运行管理器尚未绑定` —— 证明路由到的是**非机动车族**，
    ///    而不是被别的族误认领后给了形态相似的响应。
    ///
    /// 内容正确性（5 条命令的校验顺序 / 别名 / 零状态）归 `nmv_api` 的单测；这条只锁**路由**。
    #[test]
    fn server_routes_nmv_command_to_nmv_api() {
        let (state, _tmp) = state_and_dir();
        let resp = ask(&state, "removeNonMotor", r#"{"nonMotorId":"1"}"#);
        assert!(
            !resp.contains("未实现"),
            "非机动车族命令必须已被第 8 个钩子认领，实际得到 {resp:?}"
        );
        assert_eq!(
            resp, "请求失败：非机动车运行管理器尚未绑定",
            "必须路由到非机动车族并返回逐字未绑定串"
        );
        // 5 条命令全部经同一个钩子可达（任一漏接就会落兜底）
        for (func, params) in [
            ("getNonMotorIdList", "{}"),
            ("getSingleNonMotorInfo", r#"{"nonMotorId":"1","attributes":[]}"#),
            (
                "addNonMotorXY",
                r#"{"nonMotorId":"1","nonMotorTypeId":1,"x":1,"y":2,"z":0,"angle":0}"#,
            ),
            ("moveSingleNonMotor", r#"{"nonMotorId":"1","x":1,"y":2,"z":0,"angle":0}"#),
        ] {
            let r = ask(&state, func, params);
            assert!(!r.contains("未实现"), "{func} 必须经第 8 钩子认领，实际 {r:?}");
            assert_eq!(r, "请求失败：非机动车运行管理器尚未绑定", "{func} 的终态应答");
        }
        // 且真未知命令的兜底串未被改动（同一匹配臂 —— 这条才是「兜底串确实存在」的判据）
        assert_eq!(ask(&state, "不存在的命令", "{}"), "请求失败：未实现 不存在的命令");
    }

    /// 验收 AC1（T-602a）第 4 条：本文件对非机动车族入口的接线点**恰好 1 处**。
    ///
    /// 同前七族口径；票 24 起改扫声明层（宏外直调 0 处 + 宏内声明 1 处，理由见
    /// `assert_family_wired_once`）。
    #[test]
    fn nmv_family_entry_appears_exactly_once_this_file() {
        assert_family_wired_once("Nmv", "nmv_api");
    }

    // ============ T-801-01：命令族规范表（TD-84）============
    //
    // 断言分工：AC1/AC2 是**结构**断言（表的形状），AC3/AC4 是**行为**断言（族入口与顶层分派
    // 的真实应答），AC5/AC6 是**架构**断言（链已消失、表未被内联命令污染）。
    //
    // 期望值来源（防恒真）：下面 8 份命令清单是**独立于 `COMMAND_FAMILY_TABLE` 的第二来源**——
    // 出处 = 8 个族入口（`*_api` 的 dispatch）的 match 臂 + `tools/proto_smoke.py` 逐条真实调用的
    // 56 条命令（第三方断言，`AGENTS.md` §4 第 6 条）。若只改表不改清单（或反之），
    // AC1 的名字级比较与 AC3/AC4 必红；若表与清单一起改错，`proto_smoke` 会红。

    /// 全部 9 个族（AC3 要「逐个探测族入口」，故需要一份枚举值清单）。
    ///
    /// 不放进生产代码（`impl Family` 里）是有意的：那个常量只在测试里用，留在生产侧
    /// 会多一行 `dead_code` warning，而 `^warning:` ≤ 18 是本仓硬门。
    ///
    /// T-801-03 把第 9 族（结果族）加进来：新增一族**必须**同步本清单，否则
    /// `every_table_command_is_claimed_by_exactly_one_family` 的「恰好一族认领」仍只覆盖 8 族
    /// —— 一条被结果族偷偷认领的重复命令会漏检。
    const ALL_FAMILIES: [Family; 9] = [
        Family::Vehicle,
        Family::Signal,
        Family::Road,
        Family::Lane,
        Family::Detector,
        Family::Obstacle,
        Family::People,
        Family::Nmv,
        Family::Result,
    ];

    /// 车辆族 23 条（`vehicle_api` 的 dispatch 认领集合，M1 全量）。
    const VEHICLE_COMMANDS: [&str; 23] = [
        "getMultipleVehiclesInfo",
        "setSingleVehicleSpeed",
        "setMultipleVehiclesSpeed",
        "setSingleVehicleAcceleration",
        "setMultipleVehiclesAcceleration",
        "setSingleVehicleMaxSpeed",
        "setMultipleVehiclesMaxSpeed",
        "setSingleVehicleRoute",
        "setMultipleVehiclesRoute",
        "addVehicle",
        "addVehicleXY",
        "moveSingleVehicle",
        "moveMultipleVehicles",
        "removeVehicle",
        "getDepartedVehicleIdList",
        "getArrivedVehicleIdList",
        "getAllVehiclesStatistics",
        "getSingleVehicleDistanceToLaneLeft",
        "getSingleVehicleDistanceToLaneRight",
        "getSingleVehicleDistanceToLaneCenter",
        "getSingleVehicleForwardPathPoints",
        "setSingleVehicleTargetLane",
        "setMultipleVehiclesTargetLane",
    ];

    /// 信号族 7 条（`signal_api` 的 dispatch 认领集合）。
    const SIGNAL_COMMANDS: [&str; 7] = [
        "getTrafficLightIdList",
        "getSingleTrafficLightInfo",
        "getMultipleTrafficLightsInfo",
        "getAllTrafficLightsInfo",
        "setCurrentPhaseId",
        "setPhaseState",
        "setPhaseDuration",
    ];

    /// 路段族 4 条（`road_api` 的 dispatch 认领集合）。
    const ROAD_COMMANDS: [&str; 4] = [
        "getEdgeIdList",
        "getSingleEdgeInfo",
        "getMultipleEdgesInfo",
        "getAllEdgesInfo",
    ];

    /// 车道族 6 条（`lane_api` 的 dispatch 认领集合；与路段族合计 10 条 = 票面 AC1 的「路段+车道」）。
    const LANE_COMMANDS: [&str; 6] = [
        "getLaneIdList",
        "getSingleLaneInfo",
        "getAllLanesInfo",
        "setLaneSpeedLimit",
        "setLaneOpen",
        "setLaneVehicleTypeRestriction",
    ];

    /// 检测器族 4 条（`detector_api` 的 dispatch 认领集合）。
    const DETECTOR_COMMANDS: [&str; 4] = [
        "getDataCaptureIdList",
        "getSingleDataCaptureInfo",
        "getMultipleDataCapturesInfo",
        "getAllDataCapturesInfo",
    ];

    /// 障碍物族 2 条（`obstacle_api` 的 dispatch 认领集合）。
    const OBSTACLE_COMMANDS: [&str; 2] = ["addObstacle", "getAllObstaclesInfo"];

    /// 行人族 5 条（`people_api` 的 dispatch 认领集合）。
    const PEOPLE_COMMANDS: [&str; 5] = [
        "addPeopleXY",
        "moveSinglePeople",
        "removePeople",
        "getPeopleIdList",
        "getSinglePeopleInfo",
    ];

    /// 非机动车族 5 条（`nmv_api` 的 dispatch 认领集合）。
    const NMV_COMMANDS: [&str; 5] = [
        "getNonMotorIdList",
        "getSingleNonMotorInfo",
        "addNonMotorXY",
        "moveSingleNonMotor",
        "removeNonMotor",
    ];

    /// 结果族 1 条（`result_api` 的 dispatch 认领集合；T-801-03 新增的第 9 族）。
    ///
    /// 独立来源：`socket/ClientRequest.java:213` 的 `case "showSimulationResult"` ——
    /// 这是 68 条协议面里本批之前唯一未实现的那一条。
    const RESULT_COMMANDS: [&str; 1] = ["showSimulationResult"];

    /// `dispatch` 里**内联**处理的 11 条命令（回合/时钟/RSU/整车快照）。
    ///
    /// 它们直接操作 `Simulator` 的回合与时钟状态，不属任何实体族 ⇒ 不得进规范表；
    /// 它们是「68 = 57 + 11」的另一半（`AC6`）。
    const INLINE_COMMANDS: [&str; 11] = [
        "start",
        "simulationStep",
        "simulationRestart",
        "getSimulationTime",
        "getSimulationSpeed",
        "setRsuSpeedLimit",
        "getRsuReceivedBsms",
        "getAllVehiclesInfo",
        "getVehicleCount",
        "getVehicleIdList",
        "getSingleVehicleInfo",
    ];

    /// 57 条「命令 → 族」期望对，**全部**由上面 9 份独立清单拼出。
    ///
    /// 关键：不迭代 `COMMAND_FAMILY_TABLE` 自己（那是「用实现重算期望值」的恒真写法）。
    /// 证伪记录（T-801-03）：T-801-01 时代这里写「7 份」，实际当时已是 8 份 —— 属文档笔误，
    /// 本票随第 9 族一并订正为「9 份」。
    fn expected_command_families() -> Vec<(&'static str, Family)> {
        let mut out: Vec<(&'static str, Family)> = Vec::new();
        for name in VEHICLE_COMMANDS {
            out.push((name, Family::Vehicle));
        }
        for name in SIGNAL_COMMANDS {
            out.push((name, Family::Signal));
        }
        for name in ROAD_COMMANDS {
            out.push((name, Family::Road));
        }
        for name in LANE_COMMANDS {
            out.push((name, Family::Lane));
        }
        for name in DETECTOR_COMMANDS {
            out.push((name, Family::Detector));
        }
        for name in OBSTACLE_COMMANDS {
            out.push((name, Family::Obstacle));
        }
        for name in PEOPLE_COMMANDS {
            out.push((name, Family::People));
        }
        for name in NMV_COMMANDS {
            out.push((name, Family::Nmv));
        }
        for name in RESULT_COMMANDS {
            out.push((name, Family::Result));
        }
        out
    }

    /// 升序去重前的「排序副本」：用于按名字集合（而非顺序）比较。
    fn sorted_names(names: &[&'static str]) -> Vec<&'static str> {
        let mut v: Vec<&'static str> = names.to_vec();
        v.sort_unstable();
        v
    }

    /// 表内某族的命令名（按名字升序）。
    fn table_names_of(family: Family) -> Vec<&'static str> {
        let mut v: Vec<&'static str> = COMMAND_FAMILY_TABLE
            .iter()
            .filter(|(_, f)| *f == family)
            .map(|(n, _)| *n)
            .collect();
        v.sort_unstable();
        v
    }

    /// AC1：表存在、总条数 **57**，且**按族**的条数与名字集合都等于独立清单。
    ///
    /// 可失败性：① 把车辆族的某条命令改登记成别的族 ⇒ 车辆 22 / 该族 +1，条数断言红；
    /// ② 删掉表里一条命令 ⇒ 总条数 56，且该族名字集合少一个 ⇒ 红；
    /// ③ 把某条命令**改名**（表里写错一个字）⇒ 名字集合比较红（条数仍对，这条更严）；
    /// ④ 漏登记 `showSimulationResult` ⇒ 结果族条数 0 ≠ 1 ⇒ 红（T-801-03 的 AC2）。
    #[test]
    fn command_family_table_has_57_entries_grouped_23_7_10_4_2_5_5_1() {
        let count = |family: Family| {
            COMMAND_FAMILY_TABLE
                .iter()
                .filter(|(_, f)| *f == family)
                .count()
        };
        assert_eq!(
            COMMAND_FAMILY_TABLE.len(),
            57,
            "规范表必须恰好 57 条（协议面 68 = 表内 57 + 内联 11；漏一条即「命令落兜底串」）"
        );
        assert_eq!(count(Family::Vehicle), 23, "车辆族条数");
        assert_eq!(count(Family::Signal), 7, "信号族条数");
        assert_eq!(
            count(Family::Road) + count(Family::Lane),
            10,
            "路段+车道合计 10 条（票面 AC1 的分组口径）"
        );
        assert_eq!(count(Family::Road), 4, "路段族条数");
        assert_eq!(count(Family::Lane), 6, "车道族条数");
        assert_eq!(count(Family::Detector), 4, "检测器族条数");
        assert_eq!(count(Family::Obstacle), 2, "障碍物族条数");
        assert_eq!(count(Family::People), 5, "行人族条数");
        assert_eq!(count(Family::Nmv), 5, "非机动车族条数");
        assert_eq!(count(Family::Result), 1, "结果族条数（第 9 族，只含 showSimulationResult）");

        // 名字级（比条数更严）：每族的表内名字集合 == 独立清单的名字集合
        assert_eq!(table_names_of(Family::Vehicle), sorted_names(&VEHICLE_COMMANDS), "车辆族名字集合");
        assert_eq!(table_names_of(Family::Signal), sorted_names(&SIGNAL_COMMANDS), "信号族名字集合");
        assert_eq!(table_names_of(Family::Road), sorted_names(&ROAD_COMMANDS), "路段族名字集合");
        assert_eq!(table_names_of(Family::Lane), sorted_names(&LANE_COMMANDS), "车道族名字集合");
        assert_eq!(
            table_names_of(Family::Detector),
            sorted_names(&DETECTOR_COMMANDS),
            "检测器族名字集合"
        );
        assert_eq!(
            table_names_of(Family::Obstacle),
            sorted_names(&OBSTACLE_COMMANDS),
            "障碍物族名字集合"
        );
        assert_eq!(table_names_of(Family::People), sorted_names(&PEOPLE_COMMANDS), "行人族名字集合");
        assert_eq!(table_names_of(Family::Nmv), sorted_names(&NMV_COMMANDS), "非机动车族名字集合");
        assert_eq!(table_names_of(Family::Result), sorted_names(&RESULT_COMMANDS), "结果族名字集合");
    }

    /// AC2：表内命令名**两两不重**（去重后大小 == 表长）。
    ///
    /// 可失败性：把 `getEdgeIdList` 再登记一行到车辆族 ⇒ 去重后 55 ≠ 57 ⇒ 红。
    /// 为什么需要它（AC3 抓不到的一面）：同一条命令在**同一个**族里登记两次时，
    /// 「恰好一族认领」仍只数出 1 个族 ⇒ 只有本断言能红。
    #[test]
    fn command_family_table_has_no_duplicate_command_names() {
        let mut names: Vec<&str> = COMMAND_FAMILY_TABLE.iter().map(|(n, _)| *n).collect();
        let total = names.len();
        names.sort_unstable();
        names.dedup();
        assert_eq!(
            names.len(),
            total,
            "表内命令名去重后必须与表长相等；不等 ⇒ 有命令被登记了两次（其中一处是死登记）"
        );
    }

    /// AC3：表内每条命令**恰好被 1 个族入口认领**，其余 8 个族必须回 `None`。
    ///
    /// 探测方式：直接调 `Family::entry`（族入口的真实认领语义），参数用空对象 `{}`
    /// ——认领判定只看命令名，与参数内容无关；所有族入口在缺参数时只回错误串、不改状态。
    /// 结果族是个例外：真被认领时会**落盘**（两次写盘到本用例的临时目录），故本用例
    /// 也顺带证明「认领判定本身不 panic」——但它不把「写了几个文件」当断言（那是
    /// `result_api` 单测的职责）。
    ///
    /// 可失败性：① 让车辆族入口也认领 `getLaneIdList`（在 `vehicle_api::dispatch` 里加一条臂）
    /// ⇒ 该命令被 2 个族认领 ⇒ 红；② 把表里某条命令改登记成别的族 ⇒ 那个族回 `None`、
    /// 真族回 `Some` ⇒ 认领集合变成「另一个族」或空 ⇒ 红。
    #[test]
    fn every_table_command_is_claimed_by_exactly_one_family() {
        let (state, _tmp) = state_and_dir();
        let no_params = serde_json::Value::Object(serde_json::Map::new());
        for (name, owner) in expected_command_families() {
            let mut claiming: Vec<Family> = Vec::new();
            for family in ALL_FAMILIES {
                if family.entry(name, &no_params, &state).is_some() {
                    claiming.push(family);
                }
            }
            assert_eq!(
                claiming,
                vec![owner],
                "{name} 必须恰好被 1 个族认领（期望 {owner:?}，实际 {claiming:?}）"
            );
        }

        // 反方向（0 认领）：表外命令必须**没有**任何族认领，否则「表未登记」的命令
        // 会被某个族偷偷处理，`dispatch` 的兜底就永远不可达（AC4 的反向断言）。
        for stranger in ["不存在的命令", "getUnknownCommand"] {
            for family in ALL_FAMILIES {
                assert!(
                    family.entry(stranger, &no_params, &state).is_none(),
                    "{stranger} 不在表内，{family:?} 不得认领它"
                );
            }
        }
    }

    /// AC4：表内每条命令经**顶层分派**都不得落兜底串；表外命令必须落兜底串。
    ///
    /// 可失败性：① 从表里删掉一条命令（族入口仍认领）⇒ `dispatch` 查不到表项 ⇒ 该命令落
    /// 兜底串 ⇒ 红（这条正是「漏登记表 = 静默死代码」的守卫）；② 从族入口删掉一条 match 臂
    /// （表不动）⇒ 表内说有族管、入口却回 `None` ⇒ 落兜底串 ⇒ 红。
    #[test]
    fn every_table_command_is_dispatchable_and_unknown_commands_fall_back() {
        let (state, _tmp) = state_and_dir();
        for (name, _) in expected_command_families() {
            let resp = ask(&state, name, "{}");
            assert_ne!(
                resp,
                format!("请求失败：未实现 {name}"),
                "{name} 已在规范表内，必经族入口应答；落兜底串 = 表与族入口不一致"
            );
        }
        for stranger in ["不存在的命令", "getUnknownCommand"] {
            assert_eq!(
                ask(&state, stranger, "{}"),
                format!("请求失败：未实现 {stranger}"),
                "表外命令必须落既有兜底串（证明上面对比的是同一个兜底串）"
            );
        }
        // 对抗性输入（Falsify）：形近命令必须落兜底，不得被某个族「差不多就收」。
        // 判别力边界（实测登记）：这条锁的是**端到端可观察**结果，不是表的匹配规则本身——
        // 把查表改成 `eq_ignore_ascii_case` 后本断言仍绿，因为族入口自身也是逐字匹配
        // （表放行、族入口回 `None`、仍是同一句兜底串）⇒ 该变异属**等价变异**。
        // 尾随空格的变体同理，且 `handle_client` 的 `trim` 本就不在 `dispatch` 责任内。
        for near_miss in ["GetLaneIdList", "getLaneIdList "] {
            assert_eq!(
                ask(&state, near_miss, "{}"),
                format!("请求失败：未实现 {near_miss}"),
                "形近命令不得被任何族认领，实得兜底串才算对：{near_miss:?}"
            );
        }
        // 坏 JSON 仍在解析层被拦下（表驱动改造不碰这条路径）
        let broken = dispatch("{\"clientRequestFunction\":", &state);
        assert!(
            broken.starts_with("请求失败：JSON 解析错误"),
            "坏 JSON 必须仍在解析层被拦下，实得 {broken:?}"
        );
    }

    /// AC5：顶层分派**不再**用平级 `or_else` 钩子链，且函数体内真的查了规范表。
    ///
    /// 结构锚（口径修正，见证据文件「证伪票面」）：票面写的是 `Select-String 'or_else'`
    /// 计数 == 0，但那**永远不可能为 0** —— 本文件既有 6 处 `unwrap_or_else`（`serde_json`
    /// 序列化兜底 + 本函数兜底）字面上都含 `or_else`。真正标示「平级钩子链」的形态是
    /// `.or_else` 后面紧跟左括号（方法调用形态），其计数在改造前是 7（8 个族链出 7 个连接）。
    ///
    /// needle 用 `concat!` 在编译期拼出 ⇒ 源码里不出现该完整字面量，本测试不会数到自己
    /// （本段注释同样刻意不写出完整形态，否则 `include_str!` 会把注释数进去）。
    ///
    /// 可失败性：把 `dispatch` 的兜底臂恢复成 7 个 `.or_else` 连接 ⇒ 计数 7 ≠ 0 ⇒ 红；
    /// 把查表换成别的实现（表常量不再出现在函数体内）⇒ 第二条断言红。
    #[test]
    fn dispatch_uses_the_command_family_table_and_has_no_or_else_chain() {
        let src = include_str!("server.rs");
        let chain_marker = concat!(".or", "_else(");
        assert_eq!(
            src.matches(chain_marker).count(),
            0,
            "顶层分派不得再用平级 or_else 钩子链（表驱动分派取代它）"
        );

        let head = concat!("fn dispatch(", "req: &str");
        let start = src.find(head).expect("本文件里找不到顶层 dispatch 定义");
        let end = start + src[start..].find("\nfn ").expect("dispatch 之后没有下一个顶层 fn");
        let body = &src[start..end];
        assert!(
            body.contains("COMMAND_FAMILY_TABLE"),
            "dispatch 函数体必须查 COMMAND_FAMILY_TABLE（表不能是摆设常量）"
        );
    }

    /// AC6：11 条内联命令**不在**表内，且 `57 + 11 == 68`（协议面算术）。
    ///
    /// 可失败性：把 `start` 塞进规范表 ⇒ 表长 58 且 `start` 命中「内联命令不得进表」⇒ 红
    /// （同时 AC1 的总条数也红 —— 两处独立报红，不是同一条断言）。
    #[test]
    fn inline_commands_are_not_in_the_table_and_the_total_is_68() {
        for name in INLINE_COMMANDS {
            assert!(
                !COMMAND_FAMILY_TABLE.iter().any(|(n, _)| *n == name),
                "{name} 是 dispatch 的内联命令，不得进规范表"
            );
        }
        assert_eq!(
            COMMAND_FAMILY_TABLE.len() + INLINE_COMMANDS.len(),
            68,
            "协议面 = 规范表 57 + 内联 11"
        );

        // 行为侧：11 条内联命令都必须由内联臂应答（不得落兜底串）
        let (state, _tmp) = state_and_dir();
        for name in INLINE_COMMANDS {
            let resp = ask(&state, name, "{}");
            assert_ne!(
                resp,
                format!("请求失败：未实现 {name}"),
                "{name} 必须由 dispatch 的内联臂应答"
            );
        }
    }

    // ============ T-801-10：实现侧认领集合的双向一致性（复核 A-4）============
    //
    // 缺口原状（`evidence/CODE-REVIEW-W1W2.md` A-4 实测）：上面 9 份清单是**人手抄来的**
    // 第二来源，与 `COMMAND_FAMILY_TABLE` 比对只回答「表与清单是否一致」这一个问题。
    // 往某族 `dispatch` 里加一条臂、既不登记表也不进清单 ⇒ 表与清单两侧都没变 ⇒ 全绿，
    // 而客户端收到 `请求失败：未实现 <新命令>`、实现在族里躺着（实测 611/611 全绿）。
    // ⇒ 断言里必须引入**第三个来源：实现源码本身**（`match` 臂是「这条命令真的会被应答」
    // 的唯一事实源）。三方两两比较后，「实现加了臂但表没登记」与「表登记了但实现没有」
    // 两侧都会红。

    /// 从某族模块的**源码**里抽出其 `dispatch` 的 `match` 臂命令名 —— 实现侧的「声称认领集合」。
    ///
    /// 为什么扫源码：本仓无可反射枚举 `match` 分支的机制，而 `match` 臂是唯一决定
    /// 「该命令真的会被本族应答」的地方。源码即断言对象在本文件已有先例（T-413 的
    /// `*_family_entry_appears_exactly_once*`、T-801-01 的 `dispatch_uses_the_command_family_table…`）。
    ///
    /// 扫描口径（三条，目的是**宁可漏报也不误报**）：
    /// 1. 只扫 `pub fn dispatch(` 起、到该函数体那个**顶格** `}`（第 0 列）之间的行；
    /// 2. 只认「去掉缩进后以 `"` 开头、且闭合引号后紧跟 `=>`」的行 —— 即标准 match 臂；
    /// 3. 升序返回，**不去重**（重复臂由调用方单独断言，免得把「写了两次」静默折成一条）。
    ///
    /// 已知盲区（如实登记，不假装已覆盖）：`"a" | "b" => …`、带 guard 的臂、或把命令名
    /// 放进常量/变量再匹配时抓不到。这 9 个族入口当前的写法一个都不属这类，但它是**结构上**
    /// 抓不到，不是「已验证永不发生」—— 将来改写法前先看这里。
    fn dispatch_arm_names(file_src: &'static str) -> Vec<&'static str> {
        let head = "pub fn dispatch(";
        let mut heads = file_src.match_indices(head);
        let start = heads
            .next()
            .map(|(i, _)| i)
            .expect("族模块里必须有一个 pub fn dispatch( 定义");
        assert!(
            heads.next().is_none(),
            "族模块里的族入口必须恰好定义一次（多于一个 ⇒ 本扫描的口径失效）"
        );
        let rest = &file_src[start..];
        let end = rest
            .find("\n}")
            .expect("族入口的函数体必须有一个顶格收尾括号");
        let mut names: Vec<&'static str> = Vec::new();
        for line in rest[..end].lines() {
            let Some(tail) = line.trim_start().strip_prefix('"') else {
                continue;
            };
            let Some(close) = tail.find('"') else {
                continue;
            };
            if !tail[close + 1..].trim_start().starts_with("=>") {
                continue;
            }
            names.push(&tail[..close]);
        }
        names.sort_unstable();
        names
    }

    /// `a` 里不在 `b` 里的元素（两表都升序 ⇒ 差集也升序）。断言失败信息用它直接指出差集。
    fn only_in<'a>(a: &[&'a str], b: &[&str]) -> Vec<&'a str> {
        a.iter().copied().filter(|n| !b.contains(n)).collect()
    }

    /// 升序 **+ 去重**的清单副本（`:sorted_names` 的集合化版本）。
    fn sorted_unique(names: &[&'static str]) -> Vec<&'static str> {
        let mut v = sorted_names(names);
        v.dedup();
        v
    }

    /// 9 族的（族, 该族模块源码, 字面量认领清单）三元组 —— 三方比较的两个「非表」来源。
    ///
    /// 清单侧仍取上面 9 份字面量（**不**从 `COMMAND_FAMILY_TABLE` 反算，否则又是自洽）；
    /// 源码侧用 `include_str!` 把族模块原文嵌进测试二进制（编译期取，与运行时文件系统无关）。
    fn family_source_triples() -> [(Family, &'static str, &'static [&'static str]); 9] {
        [
            (Family::Vehicle, include_str!("vehicle_api.rs"), &VEHICLE_COMMANDS[..]),
            (Family::Signal, include_str!("signal_api.rs"), &SIGNAL_COMMANDS[..]),
            (Family::Road, include_str!("road_api.rs"), &ROAD_COMMANDS[..]),
            (Family::Lane, include_str!("lane_api.rs"), &LANE_COMMANDS[..]),
            (Family::Detector, include_str!("detector_api.rs"), &DETECTOR_COMMANDS[..]),
            (Family::Obstacle, include_str!("obstacle_api.rs"), &OBSTACLE_COMMANDS[..]),
            (Family::People, include_str!("people_api.rs"), &PEOPLE_COMMANDS[..]),
            (Family::Nmv, include_str!("nmv_api.rs"), &NMV_COMMANDS[..]),
            (Family::Result, include_str!("result_api.rs"), &RESULT_COMMANDS[..]),
        ]
    }

    /// AC1/AC2/AC3（T-801-10）：**9 个族逐个**做两向集合相等比较 ——
    /// ① `实现侧 match 臂 == 该族字面量认领清单`（第二来源，防扫描器自己漂）；
    /// ② `实现侧 match 臂 == COMMAND_FAMILY_TABLE 里该族的条目`（这才是「加臂不登记」的判据）。
    ///
    /// 为什么必须是**集合相等**而不是子集：只查「清单里的都在实现里」漏掉第 ① 向（多一条臂），
    /// 只查「实现里的都在表里」漏掉第 ② 向（表多登记、实现没有 ⇒ 客户端稳收「未实现」）。
    ///
    /// 可失败性（三条都实测过，原文见 `evidence/T-801-10.md` 突变①/②/③）：
    /// - 在 `vehicle_api::dispatch` 里加一条**表外**臂（如 `"t801_probe_cmd"`）⇒ 该族实现侧多一条
    ///   ⇒ 两条断言同时红，信息里带族名与差集（这正是 A-4 那 611/611 全绿场景，本票起会红）；
    /// - 从规范表删掉某族一条命令（实现不动）⇒ 「表 vs 实现」红（`实现多出 [...]`）；
    /// - 从族 `dispatch` 删掉一条臂（表与清单不动）⇒ 同样红（`表多出 [...]`）。
    #[test]
    fn every_family_dispatch_arms_equal_its_claim_list_and_table_entries() {
        for (family, file_src, claim_list) in family_source_triples() {
            let mut arms = dispatch_arm_names(file_src);
            let raw_len = arms.len();
            arms.dedup();
            assert_eq!(
                arms.len(),
                raw_len,
                "{family:?}：实现侧有重复的 match 臂（同一命令写了两遍 ⇒ 后一条是死代码）"
            );

            let claimed = sorted_unique(claim_list);
            let tabled = table_names_of(family);

            let impl_only = only_in(&arms, &claimed);
            let list_only = only_in(&claimed, &arms);
            assert!(
                impl_only.is_empty() && list_only.is_empty(),
                "{family:?}：实现 vs 认领清单不一致 —— 实现多出 {impl_only:?}（加了臂没进清单）/ \
                 清单多出 {list_only:?}（清单写了但实现没有）；期望 {claimed:?} 实际 {arms:?}"
            );

            let impl_only_table = only_in(&arms, &tabled);
            let table_only = only_in(&tabled, &arms);
            assert!(
                impl_only_table.is_empty() && table_only.is_empty(),
                "{family:?}：实现 vs COMMAND_FAMILY_TABLE 不一致 —— 实现多出 {impl_only_table:?}\
                 （未登记规范表 ⇒ 客户端只会收到「请求失败：未实现 …」，实现在族里躺成死代码）/ \
                 表多出 {table_only:?}（表登记了但实现没有）；期望 {tabled:?} 实际 {arms:?}"
            );
        }
    }

    /// AC1（T-801-10）：车辆族（最大的族，23 条）的认领集合由**三条独立来源**共同锁定。
    ///
    /// 评审 A-4 说「vehicle 族是 7 个族里唯一没有认领集合测试的」—— 就 `src/vehicle_api.rs`
    /// 这个文件而言成立（该文件的单测只有零散单条 `dispatch(..).expect("本模块认领该命令")`，
    /// 没有整集合断言）；就**仓库**而言不成立：车辆族 23 条的字面量清单
    /// [`VEHICLE_COMMANDS`] 与「逐条经族入口探测」都在 T-801-01 就落地了（下面三条断言
    /// 各自指向它们）。本票补的是第三条腿（实现源码扫描），并把三条腿显式绑在一个用例里，
    /// 让「车辆族认领集合」这件事不再需要跨三个测试拼图。
    ///
    /// 可失败性：清单少一条 ⇒ 第 1 条红；实现里摘掉一条臂 ⇒ 第 2 条红；表少登记一条 ⇒
    /// 第 3 条红。
    #[test]
    fn vehicle_family_claim_set_is_pinned_by_three_independent_sources() {
        // ① 字面量清单恰好 23 条，且与表内车辆族条目逐名相等（T-801-01 已立，此处显式复核）
        assert_eq!(
            VEHICLE_COMMANDS.len(),
            23,
            "车辆族认领集合必须恰好 23 条（M1 全量；改数必须同时改表与实现）"
        );
        assert_eq!(
            table_names_of(Family::Vehicle),
            sorted_unique(&VEHICLE_COMMANDS),
            "车辆族：规范表条目 vs 字面量清单"
        );

        // ② 23 条逐条经**族入口**探测：认领者是车辆族，且不是兜底串（真实行为可答）
        let (state, _tmp) = state_and_dir();
        let no_params = serde_json::Value::Object(serde_json::Map::new());
        for name in VEHICLE_COMMANDS {
            assert!(
                Family::Vehicle.entry(name, &no_params, &state).is_some(),
                "车辆族必须认领 {name}（族入口回 None ⇒ 客户端收「未实现」）"
            );
            let resp = ask(&state, name, "{}");
            assert_ne!(
                resp,
                format!("请求失败：未实现 {name}"),
                "{name} 经顶层分派必须落到车辆族入口，实际得到兜底串 {resp:?}"
            );
        }

        // ③ 实现侧（`vehicle_api::dispatch` 的 match 臂）与清单逐名相等
        assert_eq!(
            dispatch_arm_names(include_str!("vehicle_api.rs")),
            sorted_unique(&VEHICLE_COMMANDS),
            "车辆族：实现侧 match 臂 vs 字面量清单"
        );
    }

    // ============ T-801-03：第 9 族（结果族，1 条命令）============

    /// 一条最小轨迹采样（值取自原版实测首行，见
    /// `evidence/orig_show_result_probe.json` 的 `files[...].head_text[1]`）。
    fn sample_trajectory() -> crate::result::TrajectorySample {
        crate::result::TrajectorySample {
            sim_time: 11.0,
            x: 2615.0041627524874,
            y: 1980.045829831799,
            z: 0.0,
            radian: -0.004922772450190918,
            speed: 28.828125,
        }
    }

    /// AC1（响应串 + 存活）：顶层分派连续两条请求 —— 本命令 + 既有读命令 ——
    /// 第一条逐字 `显示仿真结果成功`，第二条返回其正常结果。
    ///
    /// 判别式三层（缺一不可）：
    /// 1. **逐字**等于成功串 —— 证明命令被第 9 族认领并走到了命令本体（不是兜底串）；
    /// 2. 紧随其后的 `getSimulationTime` / `getVehicleCount` 回到**它们自己的**正常值 ——
    ///    证明命令没有把分派状态/锁弄坏（R1 的「连接仍可用」在 `dispatch` 层的等价形态；
    ///    真 socket 层的存活由 T-801-06 的协议冒烟断言）；
    /// 3. 副作用落在这个用例的构造期目录里、恰好 2 个文件。
    ///
    /// 可失败性：返回失败串 / 返回兜底串 ⇒ 第 1 条红；命令内部提前 return 或 panic ⇒
    /// 第 2 条红（panic 会直接打死测试进程）；落盘目录取错 ⇒ 第 3 条红。
    #[test]
    fn server_routes_result_command_to_result_api() {
        let (state, tmp) = state_and_dir();
        // T-801-04 收窄了 03 的恒写：轨迹**没有采样就不建文件** ⇒ 先放一条采样，
        // 这样「一次调用恰 2 个文件」仍是本测试要锁的副作用（空场景语义由
        // `empty_scene_does_not_create_a_trajectory_file` 单独锁）。
        state.recorder.lock().unwrap().push_trajectory("1_1_1", sample_trajectory());

        assert_eq!(
            ask(&state, "showSimulationResult", "{}"),
            "显示仿真结果成功",
            "结果族命令必须逐字回成功串（落兜底串 = 未登记进规范表）"
        );
        // 连接仍可用（同一 state 上的后续请求照常应答）
        assert_eq!(ask(&state, "getSimulationTime", "{}"), "0.0000", "后续读命令必须照常应答");
        assert_eq!(ask(&state, "getVehicleCount", "{}"), "0", "后续读命令必须照常应答");
        // 兜底串本身未被改动（同一匹配臂 —— 这条才是「兜底确实还在」的判据）
        assert_eq!(ask(&state, "不存在的命令", "{}"), "请求失败：未实现 不存在的命令");
        // 副作用：两份结果文件落在**构造期**目录
        assert_eq!(
            tmp.file_names().len(),
            2,
            "一次调用必须在构造期目录里新增 2 个文件，实际 {:?}",
            tmp.file_names()
        );
    }

    /// AC2 第 2 条：本文件对结果族入口的**字面命中数必须恰好为 1**。
    ///
    /// 口径同前 8 个族（M2 T-204 起）：防有人为了「确保生效」再补一个钩子/分支。
    /// needle 用 `concat!` 在编译期拼出来 ⇒ 源码里**不出现**该完整字面量，
    /// 否则本测试会把自己数成第 2 处（假命中）。
    #[test]
    fn result_family_entry_appears_exactly_once_this_file() {
        let needle = concat!("result_api", "::dispatch");
        let src = include_str!("server.rs");
        assert_eq!(
            src.matches(needle).count(),
            1,
            "本文件对结果族入口的字面命中数必须恰好为 1（与前 8 族同口径）"
        );
    }

    /// AC6（威胁模型 R3）：客户端参数里的路径键**不生效** —— 五次不同参数的调用
    /// 全部落在构造期目录，响应串一致。
    ///
    /// 五个变体覆盖「参数对象整体忽略」的三类形态：含路径键的对象（`path` / `dir`）、
    /// 非对象（`null` / 数组 / 裸字符串）。走的是**顶层分派**（真协议入口），
    /// 因此证明的是「从 JSON 到落盘位置」整条链与参数无关。
    ///
    /// 可失败性：`dispatch` 或命令本体从参数里读路径 ⇒ 文件落别处、构造期目录计数不增 ⇒ 红；
    /// 参数形态非法时报错 ⇒ 响应串断言红。
    #[test]
    fn client_params_never_change_where_result_files_land() {
        let (state, tmp) = state_and_dir();
        // 同 `server_routes_result_command_to_result_api`：先放一条轨迹采样，
        // 让每次调用都真的写 2 个文件（T-801-04 起「无采样不建轨迹文件」）。
        state.recorder.lock().unwrap().push_trajectory("1_1_1", sample_trajectory());
        let variants = [
            r#"{"path":"D:\\tmp"}"#,
            r#"{"dir":".."}"#,
            "null",
            "[]",
            "\"x\"",
        ];
        for (i, params) in variants.iter().enumerate() {
            assert_eq!(
                ask(&state, "showSimulationResult", params),
                "显示仿真结果成功",
                "参数 {params} 下的响应串必须与空参数一致"
            );
            assert_eq!(
                tmp.file_names().len(),
                2 * (i + 1),
                "第 {} 次调用后构造期目录必须累计 {} 个文件（参数 {params} 不得改变落盘位置），实际 {:?}",
                i + 1,
                2 * (i + 1),
                tmp.file_names()
            );
        }
    }

    /// `start` 臂必须**同时**清空结果记账（spec §4.2「清零」；原版泄漏不复刻）。
    ///
    /// 与 M5 的 `server_start_clears_obstacles` 同型：经 `dispatch` 的 `"start"` 臂真跑一遍，
    /// 故**唯一**依赖 `"start" => { …; state.recorder.lock().unwrap().clear(); … }` 那一行。
    ///
    /// 可失败性：把该行的 `clear()` 换成空语句 ⇒ 第二条断言红；
    /// 前置非空断言保证「清零后为空」不是恒真。
    #[test]
    fn server_start_clears_result_recorder() {
        let (state, _tmp) = state_and_dir();
        {
            let mut rec = state.recorder.lock().unwrap();
            rec.push_trajectory("1_1_1", sample_trajectory());
            rec.push_queue_row(crate::result::QueueRow {
                sim_time: 0.1,
                edge_id: 1,
                lane_id: 1,
                queue_length: 0.0,
            });
            assert_eq!(
                (rec.trajectory_row_count(), rec.queue_row_count()),
                (1, 1),
                "前置：两张表各 1 条（否则清零断言没有区分力）"
            );
        }

        assert_eq!(ask(&state, "start", "{}"), "开启仿真成功", "必须走 dispatch 的 \"start\" 臂");

        let rec = state.recorder.lock().unwrap();
        assert!(rec.is_empty(), "start 必须清空结果记账（漏接 clear() 时此处红）");
        assert_eq!((rec.trajectory_row_count(), rec.queue_row_count()), (0, 0));
    }

    /// `simulationRestart` 臂**也**清空结果记账，且与 `"start"` **分开断言**。
    ///
    /// 为什么分开：两条复位命令在 `dispatch` 是**两个不同的匹配臂**，各自清账。
    /// 合并成一条时，「只接了一条臂」的缺陷会被另一条臂的绿灯掩盖 —— 这正是 M5 修复轮 M2
    /// 抓到的伪测试形态。
    ///
    /// 可失败性：把 `"simulationRestart"` 臂的 `clear()` 换成空语句 ⇒ 红。
    #[test]
    fn server_simulation_restart_clears_result_recorder() {
        let (state, _tmp) = state_and_dir();
        {
            let mut rec = state.recorder.lock().unwrap();
            rec.push_trajectory("1_1_1", sample_trajectory());
            rec.push_queue_row(crate::result::QueueRow {
                sim_time: 0.1,
                edge_id: 1,
                lane_id: 1,
                queue_length: 0.0,
            });
            assert_eq!(
                (rec.trajectory_row_count(), rec.queue_row_count()),
                (1, 1),
                "前置：两张表各 1 条"
            );
        }

        assert_eq!(
            ask(&state, "simulationRestart", "{}"),
            "重启仿真成功",
            "必须走 dispatch 的 \"simulationRestart\" 臂"
        );

        let rec = state.recorder.lock().unwrap();
        assert!(rec.is_empty(), "simulationRestart 必须清空结果记账");
        assert_eq!((rec.trajectory_row_count(), rec.queue_row_count()), (0, 0));
    }

    // ============ T-801-04：轨迹行（每步每车采样 + 序列化）============

    /// 合成路网：沿 +x 的两点直线（`(0,0) → (100,0)`），2 条 3.5 m 车道。
    /// 车道中心 y = −1.75 / +1.75（手算期望坐标用，不复用实现表达式）。
    fn row_test_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(
            1,
            crate::network::Road {
                edge: 1,
                length: 100.0,
                lane_num: 2,
                width: 7.0,
                points: vec![(0.0, 0.0), (100.0, 0.0)],
                lane_widths: vec![3.5, 3.5],
                lane_numbers: vec![1, 2],
                lanes: Vec::new(),
                speed_limit: 30.0,
                name: String::new(),
            },
        );
        net.edge_order = vec![1];
        net
    }

    /// 在服务端状态里插一辆**静止**车（速度 0 ⇒ 采样值只由落位决定）。
    fn put_vehicle(state: &SharedState, id: &str, lane: i32, pos: f64) {
        let mut sim = state.sim.lock().unwrap();
        sim.insert_external_vehicle(
            id,
            &crate::sim::VehicleParams::default(),
            crate::sim::Landing::on_road(1, lane, pos),
        );
        let v = sim.vehicles.get_mut(id).expect("刚插入的车必须在网");
        v.speed = 0.0;
        v.pos = pos;
    }

    /// 目录里指定后缀的文件名（升序）。
    fn files_with(tmp: &TempDir, suffix: &str) -> Vec<String> {
        tmp.file_names().into_iter().filter(|n| n.ends_with(suffix)).collect()
    }

    /// 读一个结果文件并按 CRLF 切行（去掉末尾空段）。
    fn lines_of(tmp: &TempDir, name: &str) -> Vec<Vec<String>> {
        std::fs::read_to_string(tmp.path().join(name))
            .expect("结果文件必须可读")
            .split("\r\n")
            .filter(|l| !l.is_empty())
            .map(|l| l.split(',').map(str::to_string).collect())
            .collect()
    }

    /// AC1 + AC6（形态）：2 辆车站稳后跑 3 步调用 ⇒ 轨迹文件行数 == `1 + 3×2`，
    /// 同一编号的行**连续**；队列文件（05 之前只有表头）仍**恒写**。
    ///
    /// 可失败性：只在调用时刻采一次 ⇒ 行数 3 ⇒ 红；按时间交错（不分车）⇒ 连续性断言红；
    /// 未接线 `record_step`（不采样）⇒ 轨迹文件不存在 ⇒ 红。
    #[test]
    fn trajectory_file_has_one_row_per_vehicle_per_step() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        put_vehicle(&state, "a", 1, 30.0);
        put_vehicle(&state, "b", 2, 60.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");

        let traj = files_with(&tmp, "-simTrajectory.csv");
        assert_eq!(traj.len(), 1, "必须写出 1 份轨迹文件：{:?}", tmp.file_names());
        let lines = lines_of(&tmp, &traj[0]);
        assert_eq!(lines.len(), 1 + 3 * 2, "表头 + 3 步 × 2 车 = 7 行，实际 {lines:?}");
        assert_eq!(lines[0], vec!["simTime", "vehicleId", "x", "y", "z", "radian", "speed"]);
        let ids: Vec<&str> = lines[1..].iter().map(|l| l[1].as_str()).collect();
        assert_eq!(ids, vec!["a", "a", "a", "b", "b", "b"], "同编号的行必须连续（字典序分组）");

        // 队列文件恒写（无数据时只有表头）——05 会在表头下补数据行
        let queue = files_with(&tmp, "-simQueue.csv");
        assert_eq!(queue.len(), 1, "队列文件必须恒写：{:?}", tmp.file_names());
    }

    /// AC2：编号 `b` / `a` / `10` / `9` 四辆车 ⇒ 文件里首次出现顺序为 `10`, `9`, `a`, `b`。
    ///
    /// 字典序 `10 < 9 < a < b` 与数值序（`9 < 10`）、插入序（`b,a,10,9`）都不同 ⇒
    /// 任何非字典序实现都会被这条判红。依据 `SimResultUtilsV3.java:167`。
    ///
    /// 可失败性：按插入序 ⇒ 首现顺序 `b,a,10,9` ⇒ 红；按数值序 ⇒ `9,10,a,b` ⇒ 红。
    #[test]
    fn trajectory_groups_are_lexicographic_by_vehicle_id() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        put_vehicle(&state, "b", 1, 10.0);
        put_vehicle(&state, "a", 1, 20.0);
        put_vehicle(&state, "10", 2, 30.0);
        put_vehicle(&state, "9", 2, 40.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");

        let traj = files_with(&tmp, "-simTrajectory.csv");
        let lines = lines_of(&tmp, &traj[0]);
        let mut first_seen: Vec<&str> = Vec::new();
        for l in &lines[1..] {
            let id = l[1].as_str();
            if !first_seen.contains(&id) {
                first_seen.push(id);
            }
        }
        assert_eq!(first_seen, vec!["10", "9", "a", "b"], "分组序必须是 vehicleId 字典序");
    }

    /// AC4：连续 5 步**不调用命令**，第 6 步后调用 ⇒ 文件含第 1–6 步的全部时刻（6 个不同时刻）。
    ///
    /// 与 AC1 的区别：AC1 只要求「每步每车一行」，这条专门打死「把采样挪进命令里
    /// （调用时快照）」的实现 —— 那种实现只有 1 个时刻。
    ///
    /// 可失败性：采样挪进命令 ⇒ 时刻集合只有 1 个 ⇒ 红。
    #[test]
    fn every_step_is_recorded_without_any_command_call() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        put_vehicle(&state, "a", 1, 10.0);
        put_vehicle(&state, "b", 2, 20.0);
        for _ in 0..6 {
            assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        }
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");

        let traj = files_with(&tmp, "-simTrajectory.csv");
        let lines = lines_of(&tmp, &traj[0]);
        assert_eq!(lines.len(), 1 + 6 * 2, "表头 + 6 步 × 2 车，实际 {lines:?}");
        let mut times: Vec<&str> = Vec::new();
        for l in &lines[1..] {
            if !times.contains(&l[0].as_str()) {
                times.push(l[0].as_str());
            }
        }
        assert_eq!(times.len(), 6, "必须留下 6 个不同时刻，实际 {times:?}");
        assert_eq!(times, vec!["0.1", "0.2", "0.3", "0.4", "0.5", "0.6"], "时刻是 float 文本");
    }

    /// AC3（服务层，逐列）：`simTime` 是 float 文本、`z` 恒 `0.0`、`x`/`y`/`radian`
    /// 与本实现**同一口径**（全精度 double，不是 4 位舍入），且直线段上同一辆车的 `radian` 恒定。
    ///
    /// 做法：只跑 1 步 ⇒ 文件里每车恰好 1 行 ⇒ 该行必须等于「当前在网车状态」按同一路径算出的
    /// 期望值（`x_y` + 段方向角），同时**逐字**锁 `z == "0.0"` 与 `speed == "0.0"`。
    ///
    /// 可失败性：`z` 写成 0 / 用 `v.pos` 代替 `z` ⇒ 第 2 条断言红；`x`/`y` 走 4 位舍入口径 ⇒
    /// 首车坐标断言红（`30.0` 恰好不变，故另用 radian≠0 的折线路网在 `result.rs` 单测里锁全精度）；
    /// 采样在 `step()` **之前**（读到上一步的状态）⇒ x 差 1 步位移 ⇒ 红。
    #[test]
    fn trajectory_columns_match_the_current_vehicle_state() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        put_vehicle(&state, "a", 1, 30.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");

        let traj = files_with(&tmp, "-simTrajectory.csv");
        let lines = lines_of(&tmp, &traj[0]);
        assert_eq!(lines.len(), 2, "1 车 1 步 ⇒ 表头 + 1 行，实际 {lines:?}");
        let row = &lines[1];

        // 期望值：本步之后仍在网的那辆车的当前状态（同一实现路径，全精度）
        let sim = state.sim.lock().unwrap();
        let v = sim.vehicles.get("a").expect("车仍在网");
        let (x, y) = v.x_y(&sim.net);
        assert_eq!(row[0], "0.1", "simTime 是 float 文本（0.1 而不是 0 或 0.1000）");
        assert_eq!(row[1], "a", "vehicleId 原样");
        assert_eq!(row[2], crate::proto_util::java_double_text(x), "x 必须是全精度 double 文本");
        assert_eq!(row[3], crate::proto_util::java_double_text(y), "y 必须是全精度 double 文本");
        assert_eq!(row[4], "0.0", "z 恒 0.0（原版 Point4D 的 z 由常量 0 构造）");
        assert_eq!(row[6], "0.0", "speed 是 float 文本（0.0 而不是 0）");
        assert_eq!(row.len(), 7, "7 列");
        // 直线段上 radian 恒定（沿 +x ⇒ atan2(0, 100) = 0）
        assert_eq!(row[5], "0.0", "沿 +x 段的段方向角必须逐字 0.0");
        // 车道 1 中心 y = −1.75（手算，与 lane_center_offset 的既有约定同口径）
        assert_eq!(row[3], "-1.75", "车道 1 中心线 y = −1.75（手算期望）");
    }

    /// AC5（清空语义）：`start` → 3 步 → 调用（文件 A）→ `start` → 1 步 → 调用（文件 B）
    /// ⇒ B 的采样行数 == `1 + 1×N`，且 B 的 `simTime` 集合不含 A 独有的时刻。
    ///
    /// 可失败性：`start` 不清记账 ⇒ B 里出现 0.1/0.2/0.3 ⇒ 红（原版 `clear()` 不清
    /// `carTrajectoryMap` 的泄漏 **不复刻**，`CONSENSUS.md` D7(a)）。
    #[test]
    fn start_clears_trajectory_samples_between_rounds() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        put_vehicle(&state, "a", 1, 10.0);
        for _ in 0..3 {
            assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        }
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");
        let first = files_with(&tmp, "-simTrajectory.csv");
        assert_eq!(lines_of(&tmp, &first[0]).len(), 1 + 3, "A：表头 + 3 步 × 1 车");

        // 第二局：start 清空（原版这里的轨迹表**不会**被 clear() 清掉 ⇒ 泄漏未复刻）
        assert_eq!(ask(&state, "start", "{}"), "开启仿真成功");
        put_vehicle(&state, "a", 1, 10.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");
        let all = files_with(&tmp, "-simTrajectory.csv");
        assert_eq!(all.len(), 2, "两局各 1 份轨迹文件");
        let second = all.iter().find(|n| **n != first[0]).expect("第二份文件");
        let lines = lines_of(&tmp, second);
        assert_eq!(lines.len(), 1 + 1, "B：表头 + 1 步 × 1 车（旧采样不得残留）");
        let times: Vec<&str> = lines[1..].iter().map(|l| l[0].as_str()).collect();
        assert_eq!(times, vec!["0.1"], "B 的时刻集合不得含 A 独有的 0.2 / 0.3");
    }

    /// AC6（泄漏不复刻 + 无采样不建文件）：`start` 后**不步进**直接调用 ⇒ 目标目录只新增
    /// **1** 个文件（队列，表头），**没有** `-simTrajectory.csv`；同一进程里先跑一局、
    /// 再 `start` 不步进再调用 ⇒ 轨迹文件依然**不出现**。
    ///
    /// 可失败性：无条件建轨迹文件（03 的恒写）⇒ 计数 2 ⇒ 红；复刻 `clear()` 泄漏 ⇒
    /// 第二次调用出现上一局的轨迹文件（此时它非空）⇒ 红。
    #[test]
    fn empty_scene_does_not_create_a_trajectory_file() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        assert_eq!(ask(&state, "start", "{}"), "开启仿真成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");
        assert_eq!(tmp.file_names().len(), 1, "空场景只该有队列文件，实际 {:?}", tmp.file_names());
        assert_eq!(files_with(&tmp, "-simQueue.csv").len(), 1, "队列文件恒写");
        assert!(files_with(&tmp, "-simTrajectory.csv").is_empty(), "无采样 ⇒ 不建轨迹文件");

        // 先跑一局（产生轨迹），再 start 清空、不步进就调用
        put_vehicle(&state, "a", 1, 10.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");
        assert_eq!(files_with(&tmp, "-simTrajectory.csv").len(), 1, "第一局必须留下 1 份轨迹");
        assert_eq!(ask(&state, "start", "{}"), "开启仿真成功");
        let before = tmp.file_names().len();
        assert_eq!(ask(&state, "showSimulationResult", "{}"), "显示仿真结果成功");
        assert_eq!(
            tmp.file_names().len(),
            before + 1,
            "重启后空场景只新增队列文件，实际 {:?}",
            tmp.file_names()
        );
        assert_eq!(
            files_with(&tmp, "-simTrajectory.csv").len(),
            1,
            "轨迹文件只能有第一局那一份（重启后的旧数据不得写出）"
        );
    }

    /// AC7（威胁模型 R4）：`vehicleId` 含 `\n` / `,` / `"` ⇒ 命令仍回成功串、进程不 panic、
    /// 文件仍生成，且文件内容**原样**写入（不消毒、不转义 —— 与原版同构，行结构会破，
    /// 这条如实登记为已知行为）。
    ///
    /// 可失败性：对 id 做解析并 `unwrap` ⇒ panic ⇒ 测试进程直接失败；id 被消毒（去掉 `\n`）
    /// ⇒ 最后一条断言红。
    #[test]
    fn vehicle_id_with_newline_or_comma_does_not_break_the_command() {
        let (state, tmp) = state_and_dir_with(row_test_net());
        let nasty = "a\nb,c\"d";
        put_vehicle(&state, nasty, 1, 10.0);
        assert_eq!(ask(&state, "simulationStep", "{}"), "仿真步进成功");
        assert_eq!(
            ask(&state, "showSimulationResult", "{}"),
            "显示仿真结果成功",
            "含换行/逗号的 id 不得让命令回到失败串或 panic"
        );
        let traj = files_with(&tmp, "-simTrajectory.csv");
        assert_eq!(traj.len(), 1, "文件仍必须生成");
        let body = std::fs::read_to_string(tmp.path().join(&traj[0])).expect("读文件");
        assert!(body.contains(nasty), "id 必须**原样**写入（不消毒、不转义）：{body:?}");
        // 命令之后连接仍可用（同一 state 上的后续请求照常应答）
        assert_eq!(ask(&state, "getSimulationTime", "{}"), "0.1000");
    }

    /// TD-96（票 26 AC1/AC3）：落盘根的两路来源 —— 无覆盖取生产常量，有覆盖逐字采用。期望值来自**独立**事实：`None` 支取 `spec.md` §4.6 的路径字面量（**不**引用 `DEFAULT_RESULT_DIR`，用常量算期望会掩盖「常量本身被改」的变异）；`Some` 支取本测试自建的临时目录 —— 它不等于 `C:\simfiles\`，故忽略入参就必然红。
    #[test]
    fn serve_result_dir_uses_override_or_production_default() {
        assert_eq!(
            resolve_result_dir(None),
            PathBuf::from(r"C:\simfiles\"),
            "无 CLI 覆盖时必须落生产常量（不传参的启动行为与今天完全一致）"
        );
        let tmp = TempDir::new("serve_result_dir");
        assert_eq!(
            resolve_result_dir(Some(tmp.path())),
            tmp.path(),
            "CLI 覆盖必须逐字采用（第三方断言层的并发隔离靠这一支）"
        );
    }

    /// 波次 B 审核 F2：`serve` 是**库级**的 choke point —— 非法步长必须在
    /// 「读路网 / 绑端口」之前就返回 `Err`，不能先起服务再让矛盾读数暴露给客户端。
    ///
    /// 判据取法：故意给**不存在的路网路径**。若校验发生在 `load_network` 之后，
    /// 拿到的是路网读取错误 ⇒ 断言「错误串提到 dt」会红，本测试因此能区分
    /// 「dt 被拒」与「恰好因为路径不存在而失败」这两种不同原因。
    #[test]
    fn inc_serve_rejects_invalid_dt_before_touching_the_network() {
        let missing = Path::new("no-such-network-file.xml");
        for dt in [f64::NAN, f64::INFINITY, -0.1, 0.0] {
            let got = serve(missing, dt, 0, None);
            let msg = got.expect_err("非法 dt 必须让 serve 返回 Err（不得起服务）");
            assert!(
                msg.contains("dt") && msg.contains(&dt.to_string()),
                "错误串须指明是 dt 的问题并回显收到的值 {dt}，实际：{msg}"
            );
        }
    }
}
