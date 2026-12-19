//! 结果族（第 9 族）协议入口 + 两份结果文件的落盘器（T-801-03 建族；T-801-04/05
//! 接线后写的是**全量行**：队列表表头 + 每步每信控车道一行，轨迹表表头 + 每车每步一行）。
//!
//! # 源码依据（反编译源 `F:\rs\decompiled\com\nj\simapp\`）
//!
//! | 事实 | 出处 |
//! |---|---|
//! | 命令名 `showSimulationResult`，**无参数** | `socket/ClientRequest.java:213`（`case` 直接调无参函数） |
//! | 成功串 `显示仿真结果成功` | 同上 `:1513` |
//! | 失败串 `显示仿真结果失败` 只由内层抛异常产生 | 同上 `:1506` / `:1516`；内层消息 `仿真结果展示失败` 见 `Interface/Simulation/Impl/SetSimulation.java:214` |
//! | 落盘根目录 `C:\simfiles\`（硬编码静态字段） | `simulation/result/SimResultUtilsV3.java:870` |
//! | 文件名 `<millis>-simQueue.csv` / `<millis>-simTrajectory.csv` | 同上 `:616` / `:165`（各取一次 `System.currentTimeMillis()`） |
//! | 队列写盘失败只 `printStackTrace` 后继续 | 同上 `:218-221`（`catch (IOException e)`） |
//! | 轨迹写盘失败同样只 `printStackTrace` | 同上 `:188-190` |
//!
//! # 安全需求（`threat-model.md` §4）
//!
//! - **R1** 写盘失败仍回成功串：本模块的落盘函数只记 stderr、不改变返回值。
//! - **R2** 不 panic / 不泄漏句柄：落盘路径上**没有** `unwrap` / `expect`（有专门的检索断言），
//!   文件句柄全靠作用域释放（含每一条错误返回分支）。
//! - **R3** 写入路径恒定：落盘目录是**构造期值**（`server::ServerState` 持有并传入），
//!   协议参数对象整体忽略 ⇒ 客户端无法影响写入位置。
//!
//! # 与原版的已知差异（B 档裁决，`CONSENSUS.md` D2 / `spec.md` §6）
//!
//! 1. 队列文件是**文本 CSV**，原版是 HSSF/BIFF8 二进制（零新增依赖硬门 ⇒ 不写 OLE2）。
//! 2. 建目录统一用 `create_dir_all`；原版队列侧是 `mkdir()`（只建一级）、轨迹侧是 `mkdirs()`
//!    —— 超集行为，只影响「父目录也不存在」这种原版会失败的场景。
//! 3. 撞名去重（见 [`fresh_file_path`]）：原版靠 HSSF 写盘耗时天然避撞（实测两文件相差
//!    412 ms），本实现写盘是微秒级 ⇒ 同毫秒内重复调用必须显式让位，否则违反
//!    `spec.md` §4.6「每次调用必然生成新名字 ⇒ 永不覆盖」。

use std::fs::File;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::Value;

use crate::result::ResultRecorder;

/// 生产环境的落盘根目录（`SimResultUtilsV3.java:870` 的 `path` 静态字段，逐字）。
///
/// 它不是环境变量、也不是协议参数：`CONSENSUS.md` P1（命令即触发面、不设 `LS_*`）+
/// 威胁模型 R3（写入路径只由服务端决定）。注入入口是 `server::ServerState::new` 的构造期参数
/// （CLI 覆盖经 [`resolve_result_dir`] 解析后走同一注入点；测试亦从该参数注入临时目录）。
pub const DEFAULT_RESULT_DIR: &str = r"C:\simfiles\";

/// 解析本次进程的**结果文件落盘根**：CLI 覆盖优先，否则生产默认值（[`DEFAULT_RESULT_DIR`]）。
///
/// `None` ⇒ [`DEFAULT_RESULT_DIR`]（`spec.md` §4.6）。`Some(dir)` ⇒ 逐字采用 —— 给第三方断言工具
/// （`tools/proto_smoke.py`）的注入口：它得真读回落盘文件，而并发跑多个工具会互相看见对方的新文件
/// ⇒ 假红（TD-96）。走 CLI 而非 `LS_*`：落盘根是**进程实例**属性，且 `LS_*` 的计数是硬门。
/// R3 不变 —— 本函数只在启动时调用一次，之后 `result_dir` 是 `ServerState` 的构造期字段，
/// 客户端参数碰不到。**落盘根概念的唯一 owner**：默认常量与本解析同在本文件（批次 144 / TD-218）。
pub fn resolve_result_dir(override_dir: Option<&Path>) -> PathBuf {
    match override_dir {
        Some(dir) => dir.to_path_buf(),
        None => PathBuf::from(DEFAULT_RESULT_DIR),
    }
}

/// 命令成功串（`socket/ClientRequest.java:1513`，逐字）。
///
/// 失败串 `显示仿真结果失败` **不物化**：它只在内层 `SetSimulation.showSimulationResult`
/// 抛异常时产生（`:1506`/`:1516`），而本实现的落盘错误一律吞掉（R1）⇒ 该分支不可达
/// （`spec.md` §4.1）。
pub const SUCCESS_TEXT: &str = "显示仿真结果成功";

/// 撞名让位的上界（毫秒）。1000 次足够覆盖「同一毫秒里连打 1000 次」的极端情况；
/// 有界是为了不在异常文件系统上死循环。
const MAX_NAME_BUMP: u128 = 1000;

/// 一份结果文件的种类：决定**文件名后缀**、**内容来源**与**该不该写**。
///
/// 三个「逐个属性」都不再靠按变体分派（一个例外见 [`Self::text`]）：后缀 / 标签 /
/// 写盘策略统一登记在 [`SPECS`] 里 ⇒ **加第三类文件只改表**（TD-94）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResultFileKind {
    /// `<millis>-simQueue.csv`（`SimResultUtilsV3.java:616`）
    Queue,
    /// `<millis>-simTrajectory.csv`（`SimResultUtilsV3.java:165`）
    Trajectory,
}

/// 「这类文件该不该写」这条**策略**的取值（TD-94：策略回到种类自身，不再散在调用方）。
#[derive(Debug, Clone, Copy)]
enum WriteGate {
    /// 无条件写：空数据也产出只有表头的文件（队列，`spec.md` §4.6）。
    Always,
    /// 轨迹表非空才写：把「`clear()` 不清轨迹表 ⇒ 重启后写出上一局旧数据」的泄漏
    /// **结构性地**变成不可观测（表空 ⇒ 没有文件可写，`CONSENSUS.md` D7(a)）。
    OnceTrajectoryHasRows,
}

impl WriteGate {
    /// 在 `recorder` 当前状态下是否放行本种类。
    ///
    /// 刻意不用按变体分派：本文件有一条机械判据「按变体分派的表达式只留 1 处」
    /// （TD-94 / AC4），而这两个分支的差别恰好就是「命中 [`WriteGate::Always`] 直接放行，
    /// 否则看轨迹行数」。短路顺序不能反 —— `Always` 的种类不该去数行数。
    fn allows(self, recorder: &ResultRecorder) -> bool {
        matches!(self, WriteGate::Always) || recorder.trajectory_row_count() > 0
    }
}

/// 一类结果文件的**逐个属性**：种类、文件名后缀、stderr 提示名、写盘策略。
///
/// 表驱动（见 [`SPECS`]）是 TD-94 的核心：加第三类文件时，「后缀 / 标签 / 该不该写」
/// 三项**只在表里加一行**，取值处（[`ResultFileKind::suffix`] / [`ResultFileKind::label`] /
/// [`ResultFileKind::should_write`]）与调用方 [`show_simulation_result`] 都不必改。
struct ResultFileSpec {
    /// 本行对应的种类 —— 查表键，同时锁住「表里每一行都指向一个真实变体」。
    kind: ResultFileKind,
    /// 文件名后缀，逐字照抄反编译源（`SimResultUtilsV3.java:616` / `:165`）。
    suffix: &'static str,
    /// stderr 提示用的名字（原版只 `printStackTrace`，本实现多给一个可读标签）。
    label: &'static str,
    /// 该不该写本文件（策略**数据**，判定唯一实现点是 [`ResultFileKind::should_write`]）。
    gate: WriteGate,
}

/// 每个种类一行的静态属性表 —— 枚举变体的登记处（另一处是 [`ALL_KINDS`]）。
///
/// 两表靠 [`ResultFileSpec::kind`] 这个查表键对应，长度都写死 `2`：万一漏登记一行，
/// [`ResultFileKind::spec`] 的兜底会让它退化成「少写一份 / 后缀为空」而不是 panic
/// （威胁模型 R2：写盘路径不 panic）。
const SPECS: [ResultFileSpec; 2] = [
    ResultFileSpec {
        kind: ResultFileKind::Queue,
        suffix: "-simQueue.csv",
        label: "队列",
        gate: WriteGate::Always,
    },
    ResultFileSpec {
        kind: ResultFileKind::Trajectory,
        suffix: "-simTrajectory.csv",
        label: "轨迹",
        gate: WriteGate::OnceTrajectoryHasRows,
    },
];

/// 写盘顺序表：**定长数组**，首元素必须是 [`ResultFileKind::Queue`]、次元素是
/// [`ResultFileKind::Trajectory`]。
///
/// 顺序是用户可见契约（同一次调用先落队列文件、再落轨迹文件，`spec.md` §4.6），
/// 故刻意用数组而**不是**任何无序容器：`std::collections` 里的集合都会丢掉次序，
/// 那等于把这条契约变成实现细节，加第三类文件时顺序就不可控了。
const ALL_KINDS: [ResultFileKind; 2] = [ResultFileKind::Queue, ResultFileKind::Trajectory];

impl ResultFileKind {
    /// 本种类在 [`SPECS`] 里的那一行。
    ///
    /// 回 `Option` 而不是直接索引或 `unwrap()`：落盘路径上不许 panic（威胁模型 R2，
    /// 另有检索断言 `write_path_contains_no_panicking_error_handling` 兜底）。
    /// 「表覆盖每个变体」这个不变式由 [`ALL_KINDS`] / [`SPECS`] 的定长与测试共同维持。
    fn spec(self) -> Option<&'static ResultFileSpec> {
        SPECS.iter().find(|spec| spec.kind == self)
    }

    /// 文件名后缀（逐字照抄反编译源）。
    ///
    /// 查表不中时回 `""`（只有 [`SPECS`] 漏登记才会发生）：宁可写出一个名字怪异的产物，
    /// 也不在写盘路径上 panic。
    fn suffix(self) -> &'static str {
        self.spec().map_or("", |spec| spec.suffix)
    }

    /// 本文件要写的**全文**：队列表 = 表头 + 每步每条信控车道一行（`queue_csv_text`），
    /// 轨迹表 = 表头 + 每车每步一行（`trajectory_csv_text`）—— T-801-04/05 接线后即全量行，
    /// T-801-03 阶段性的「只有表头」描述已过期（T-801-11 订正）。
    ///
    /// 这是**唯一**保留按变体分派的方法：两类的正文来自 `ResultRecorder` 的两个不同
    /// 方法（签名不同、返回 String），没法压成表里的静态数据（TD-94 / AC4）。
    fn text(self, recorder: &ResultRecorder) -> String {
        match self {
            ResultFileKind::Queue => recorder.queue_csv_text(),
            ResultFileKind::Trajectory => recorder.trajectory_csv_text(),
        }
    }

    /// stderr 提示用的名字（查表不中时回「未知」，理由同 [`Self::suffix`]）。
    fn label(self) -> &'static str {
        self.spec().map_or("未知", |spec| spec.label)
    }

    /// 本种类**该不该写**（TD-94 / AC1：这条策略的唯一实现点）。
    ///
    /// - 队列：**恒写**（空数据也产出只有表头的文件，`spec.md` §4.6）；
    /// - 轨迹：**没有任何采样时不建文件**（`CONSENSUS.md` D7(a)）。
    ///
    /// 判据来自 [`WriteGate`] 这条策略数据，故这里也没有针对具体种类的分支。
    /// 查表不中 ⇒ 不写：坏表时宁可少一份产物，也不写一份后缀为空的怪文件。
    fn should_write(&self, recorder: &ResultRecorder) -> bool {
        self.spec().is_some_and(|spec| spec.gate.allows(recorder))
    }
}

/// 本族命令处理函数的统一签名：`(参数对象, 结果记账器, 落盘根) -> 响应文本`。
pub(crate) type Handler = fn(&Value, &mut ResultRecorder, &Path) -> String;

/// `showSimulationResult` 的表内 handler：协议参数整体忽略，调 [`show_simulation_result`]。
fn show_simulation_result_handler(
    _params: &Value,
    recorder: &mut ResultRecorder,
    result_dir: &Path,
) -> String {
    show_simulation_result(recorder, result_dir)
}

/// 本族**命令表**：`命令名 → 处理函数`（第 9 族只含 1 条命令），[`dispatch`] 的唯一分派来源（T-128H）。
pub(crate) const COMMANDS: &[(&str, Handler)] = &[
    ("showSimulationResult", show_simulation_result_handler),
];

/// 结果族协议入口（第 9 族，只含 1 条命令）：查 [`COMMANDS`] 表，命中则调该条 handler。
///
/// 认领 `showSimulationResult` ⇒ `Some(成功串)`；其余命令一律 `None`
/// （交回 `server::dispatch` 的既有兜底串）。
///
/// `_params` 是**协议参数对象，整体忽略**：原版的 `case "showSimulationResult"` 直接调
/// 无参函数（`ClientRequest.java:213-214`），任何键（含 `path` / `dir`）都不参与落盘位置
/// —— 这是威胁模型 R3 的结构保证，不是「读了但不用」。
pub fn dispatch(
    func: &str,
    _params: &Value,
    recorder: &mut ResultRecorder,
    result_dir: &Path,
) -> Option<String> {
    let (_, handler) = COMMANDS.iter().find(|(name, _)| *name == func)?;
    Some(handler(_params, recorder, result_dir))
}

/// 命令本体：把各结果文件各落一份，然后回成功串。
///
/// **本函数不认识任何具体文件种类**（TD-94 / AC2）：写哪几份、按什么顺序，由
/// [`ALL_KINDS`] 的定长顺序给出；某一份该不该写，由种类自己的
/// [`ResultFileKind::should_write`] 给出 ⇒ 加第三类文件不必改这里。
///
/// 多次落盘**各自独立容错**（`spec.md` §4.7）：一份失败不影响另一份，也不用 `?` 串联
/// —— 任何 `?` 都会把错误漏出命令边界（那就是 R1 的违例形态）。
///
/// **空数据语义**（`spec.md` §4.6，T-801-04 收窄 03 的恒写）：队列**恒写**（可只有表头），
/// 轨迹**没有任何采样时不建文件**。这不是「省一次 IO」，而是把「`clear()` 不清轨迹表
/// 导致重启后写出上一局旧数据」的泄漏**结构性地**变成不可观测：表为空 ⇒ 没有文件可写。
/// 该判据住在 [`WriteGate`]（种类自己的策略），不再是本函数里的一个 `if`。
///
/// 返回值恒为 [`SUCCESS_TEXT`]：这是 R1 的直接实现（写盘失败仍回成功串），
/// 也是「失败串不可达」的结构原因（本函数没有任何 early return 分支）。
fn show_simulation_result(recorder: &ResultRecorder, result_dir: &Path) -> String {
    for kind in ALL_KINDS {
        if kind.should_write(recorder) {
            let _ = write_result_file(kind, recorder, result_dir);
        }
    }
    SUCCESS_TEXT.to_string()
}

/// 把一份结果文件写到 `dir` 下。成功回 `Some(路径)`，**任何** IO 失败回 `None`。
///
/// 错误处理口径（R1/R2，`spec.md` §4.7）：
/// - 建目录 / 创建 / 写入失败 ⇒ 只往 stderr 记一行（原版是 `e.printStackTrace()`），
///   不 panic、不向上传播。
/// - 句柄释放靠作用域：`file` 在 `return None` 与正常返回两条路径上都被 drop。
fn write_result_file(
    kind: ResultFileKind,
    recorder: &ResultRecorder,
    dir: &Path,
) -> Option<PathBuf> {
    if let Err(e) = std::fs::create_dir_all(dir) {
        eprintln!("[liikesim-rs] 结果目录不可用（{}）：{e}", dir.display());
        return None;
    }
    let path = fresh_file_path(dir, kind);
    let mut file = match File::create(&path) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("[liikesim-rs] 创建{}结果文件失败：{e}", kind.label());
            return None;
        }
    };
    // 写入中途失败（磁盘满 / 句柄被外部关闭 / 介质掉线）**可以在测试里构造**（T-801-11 订正：
    // T-801-10 把这一支登记成「测试环境造不出把柄」，那是错的）：`write_all` 需要一个
    // **已打开但写不进**的句柄，用「占满让位窗口 + 把兜底名做成被 `File::lock()` 拿住的空文件」
    // 就能确定性地造出来 —— 见 `write_failure_still_returns_success_and_leaves_an_empty_file`：
    // 空文件的 `CREATE_ALWAYS` 截断是 no-op ⇒ `create` 成功，随后的写入必然
    // `ERROR_LOCK_VIOLATION`（实测 `os error 33`，原文见
    // `.scratch/t801-simresult/evidence/T-801-11.md`）。
    // 失败语义（R1/R2 不变）：错误只进 stderr、返回值仍是成功串；副作用是**留下一个
    // 0 字节、命名合法的产物**（原版 `printStackTrace` 后同样留下未写完的文件）。
    if let Err(e) = file.write_all(kind.text(recorder).as_bytes()) {
        eprintln!("[liikesim-rs] 写{}结果文件失败：{e}", kind.label());
        return None;
    }
    Some(path)
}

/// 取一个**未被占用**的 `<millis><suffix>` 路径。
///
/// 为什么需要让位：原版每份文件各取一次 `System.currentTimeMillis()`，靠 HSSF 写盘的
/// 百毫秒级耗时天然错开（实测同一对文件相差 412 ms，见
/// `evidence/orig_show_result_probe.json`）；本实现写盘是微秒级，同一毫秒内连打两次会
/// **撞名并覆盖**，与 `spec.md` §4.6「永不覆盖」冲突。故：撞名就把戳 +1 ms 再试。
///
/// 三条纪律：① 文件名形态不变（仍 13 位毫秒戳 ⇒ 客户端脚本的匹配规则不受影响）；
/// ② 不引入随机源（同一毫秒的调用序列可复现）；③ 先试 [`MAX_NAME_BUMP`] 个连号候选，
/// 全被占用时退回 `base + MAX_NAME_BUMP` 那个确定的名字，让 `File::create` 自己决定成败
/// （等价于原版「慢到不会撞、但真撞了就覆盖」的行为）。
fn fresh_file_path(dir: &Path, kind: ResultFileKind) -> PathBuf {
    fresh_file_path_from(dir, kind, now_millis())
}

/// [`fresh_file_path`] 的可注入基准毫秒版本（`base_ms` 由调用方给 ⇒ 撞名分支可**确定**复现）。
fn fresh_file_path_from(dir: &Path, kind: ResultFileKind, base_ms: u128) -> PathBuf {
    for bump in 0..MAX_NAME_BUMP {
        let candidate = dir.join(format!("{}{}", base_ms + bump, kind.suffix()));
        if !candidate.exists() {
            return candidate;
        }
    }
    dir.join(format!("{}{}", base_ms + MAX_NAME_BUMP, kind.suffix()))
}

/// 当前 Unix 毫秒时间戳（`System.currentTimeMillis()` 同义）。
///
/// **每份文件各取一次**（原版实测同一次调用两个文件名相差 412 ms ⇒ 两者允许不同，
/// `spec.md` §4.6）。系统时钟早于 Unix 纪元时回 0（`unwrap_or(0)` 不会 panic，
/// 也不产生 `?`/`unwrap` 这类违反 R2 的写法）。
fn now_millis() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0)
}

#[cfg(test)]
pub(crate) mod test_support {
    //! 测试专用的临时落盘目录。
    //!
    //! 存在的唯一理由：本批所有落盘断言都必须在**注入目录**里证伪，
    //! **绝不**往生产的 `C:\simfiles\` 写测试垃圾，也不新增 `tempfile` 依赖
    //! （零新增依赖硬门）。

    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicU64, Ordering};

    use super::now_millis;

    /// 进程内自增序号：多用例、多线程同时建目录也不会撞名。
    static SEQ: AtomicU64 = AtomicU64::new(0);

    /// 一次性临时目录：`new()` 建目录，`Drop` 递归删除。
    ///
    /// 放在 `%TEMP%` 下（`std::env::temp_dir()`），与本仓的 `runs/`、`C:\simfiles\` 都无关。
    pub(crate) struct TempDir {
        path: PathBuf,
    }

    impl TempDir {
        /// 建一个带 `tag` 前缀的临时目录（残留同名目录先删掉，保证用例起点干净）。
        pub(crate) fn new(tag: &str) -> Self {
            let seq = SEQ.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!(
                "liikesim-t801-03-{tag}-{}-{seq}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&path);
            std::fs::create_dir_all(&path).expect("建临时目录失败（%TEMP% 不可写？）");
            TempDir { path }
        }

        /// 目录路径（落盘目标）。
        pub(crate) fn path(&self) -> &Path {
            &self.path
        }

        /// 目录里**文件**的名字（升序）。目录本身不存在时回空表（写失败路径的观察口）。
        pub(crate) fn file_names(&self) -> Vec<String> {
            let mut names: Vec<String> = match std::fs::read_dir(&self.path) {
                Ok(rd) => rd
                    .filter_map(|e| e.ok())
                    .filter(|e| e.path().is_file())
                    .filter_map(|e| e.file_name().into_string().ok())
                    .collect(),
                Err(_) => Vec::new(),
            };
            names.sort();
            names
        }
    }

    /// 清理失败时**必须**报到 stderr（TD-106）。
    ///
    /// 本仓禁止 `except: pass` 式静默吞错，Rust 的对应物就是 `let _ =`：子目录上千时
    /// `remove_dir_all` 会失败，旧写法把失败连路径一起丢掉 ⇒ `%TEMP%` 里悄悄累积
    /// `liikesim-t801-03-*` 残留（实测存量 19 个），而残留抬高「建占位目录」的耗时 ⇒
    /// 反过来**放大** [`create_failure_still_returns_success_and_writes_no_queue_file`]
    /// 撞上长调度的概率（TD-105 的上游因素）。
    ///
    /// 通道与生产段的 IO 失败一致：一行 stderr（含路径与 error），不 panic、不传播 ——
    /// `Drop` 里 panic 会在 unwind 中直接 abort。可失败注入见
    /// `temp_dir_drop_reports_cleanup_failure`。
    impl Drop for TempDir {
        fn drop(&mut self) {
            if let Err(e) = std::fs::remove_dir_all(&self.path) {
                eprintln!(
                    "[result_api-test] 临时目录清理失败（{}）：{e}",
                    self.path.display()
                );
            }
        }
    }

    /// 文件名是否形如 `<13 位毫秒戳><suffix>`（AC3 的命名形态判据）。
    ///
    /// 不用正则库（零新增依赖）：13 位 ASCII 数字 + 精确后缀，逐字节判即可。
    pub(crate) fn is_millis_name(name: &str, suffix: &str) -> bool {
        match name.strip_suffix(suffix) {
            Some(stem) => stem.len() == 13 && stem.bytes().all(|b| b.is_ascii_digit()),
            None => false,
        }
    }

    /// 量一次「建 `window` 个占位条目」的耗时（毫秒），**就在 `dir` 里量**（TD-113，方案 A）。
    ///
    /// 存在理由：两条概率性用例（`create_failure_...` / `write_failure_...`）原先用硬编码
    /// `LEAD = 1500 ms` 等「将来窗口」到位。那个数字是按**本机** `%TEMP%`（`D:\tmp`）建 1701 个
    /// 目录实测 **322 ms** 反推的 ×4.6；换到慢介质（机械盘 / 杀软扫描 / CI 容器）上就不够，
    /// 于是重试 3 次耗尽 ⇒ 假红。本函数把「这台机器建一个窗口要多久」变成运行期实测值，
    /// 让常量退化为**下限**而不是绝对值。
    ///
    /// 为什么必须在**同一个 `dir`** 里量（票面〈可失败性说明〉第一条）：建目录的开销取决于
    /// **该目录所在的文件系统与卷**（杀软会按路径策略扫描）。在 `temp_dir()` 根下另建一处测出来的
    /// 数字与占位窗口不可比。
    ///
    /// 探针目录量完立刻删掉：占位窗口的守恒断言用的是**调用前后快照**（对目录数绝对值不敏感），
    /// 探针残留不会让它假红，但会在 `%TEMP%` 里多出千余条目、拖慢 `Drop` 的递归清理。
    pub(crate) fn measure_dir_setup_ms(dir: &Path, window: u128, tag: &str) -> u128 {
        let start = now_millis();
        for index in 0..window {
            let _ = std::fs::create_dir(dir.join(format!("probe-{tag}-{index}")));
        }
        let elapsed = now_millis().saturating_sub(start);
        for index in 0..window {
            let _ = std::fs::remove_dir(dir.join(format!("probe-{tag}-{index}")));
        }
        elapsed
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::{is_millis_name, measure_dir_setup_ms, TempDir};
    use super::*;
    use crate::result::{ResultRecorder, TrajectorySample, CRLF, QUEUE_HEADER, TRAJECTORY_HEADER};
    use serde_json::json;

    /// 期望的成功串**字面量**（独立来源：`socket/ClientRequest.java:1513` 的 `\uXXXX` 串）。
    ///
    /// 刻意**不**在每个断言里引用 [`SUCCESS_TEXT`]：拿被测常量当期望值就是「改一个字两边
    /// 一起变」的恒真写法。T-801-03 的突变实验①实测过这一点 —— 早期版本用
    /// `assert_eq!(resp, SUCCESS_TEXT)`，把常量改成「成攻」后那条断言**照样绿**，
    /// 只有拿字面量比较的断言才红。故此处留一份字面量副本作为独立期望源。
    const WANT_SUCCESS: &str = "显示仿真结果成功";

    /// 调一次本族入口并返回（响应串, 目录里当前的文件名）。
    ///
    /// 文件清单复用 [`TempDir::file_names`]（测试侧唯一实现点），不在这里再抄一份 `read_dir`。
    fn call(rec: &mut ResultRecorder, dir: &TempDir, params: &Value) -> (String, Vec<String>) {
        let resp = dispatch("showSimulationResult", params, rec, dir.path())
            .expect("本族必须认领该命令");
        (resp, dir.file_names())
    }

    /// 放一条轨迹采样：T-801-04 起「无采样不建轨迹文件」（`spec.md` §4.6），
    /// 故凡是要断言「一次调用 2 个文件」的用例都必须先有采样，否则只有队列文件。
    fn seed_trajectory(rec: &mut ResultRecorder) {
        rec.push_trajectory(
            "1_11_1",
            TrajectorySample {
                sim_time: 11.0,
                x: 2615.0041627524874,
                y: 1980.045829831799,
                z: 0.0,
                radian: -0.004922772450190918,
                speed: 28.828125,
            },
        );
    }

    /// AC3：一次调用在目标目录**恰好新增 2 个文件**，名字形如
    /// `<13 位毫秒戳>-simQueue.csv` / `<13 位毫秒戳>-simTrajectory.csv`，且两文件非空；
    /// 写盘顺序仍是**队列在前、轨迹在后**。
    ///
    /// 期望值的独立来源：反编译源 `SimResultUtilsV3.java:616` / `:165` 的文件名拼法
    /// （`path + currentTimeMillis() + "-simQueue.csv"`），以及原版实测产物
    /// `1796470440285-simQueue.csv` / `1796470440697-simTrajectory.csv`。
    ///
    /// 可失败性：文件名不带时间戳（固定名）⇒ 命名形态断言红；只写一个文件 ⇒ 计数红；
    /// 写空文件 ⇒ 非空断言红；写盘顺序表反成 `[Trajectory, Queue]` ⇒ 末尾的位置断言红
    /// （实测 MUT5，`evidence/04.md`）。
    #[test]
    fn one_call_creates_exactly_two_correctly_named_non_empty_files() {
        let tmp = TempDir::new("ac3");
        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);
        let (resp, names) = call(&mut rec, &tmp, &json!({}));

        assert_eq!(resp, WANT_SUCCESS, "成功串必须逐字");
        assert_eq!(names.len(), 2, "一次调用必须新增恰好 2 个文件，实际 {names:?}");

        let (queue, traj): (Vec<&String>, Vec<&String>) =
            names.iter().partition(|n| n.ends_with("-simQueue.csv"));
        assert_eq!(queue.len(), 1, "必须恰好 1 个队列文件：{names:?}");
        assert_eq!(traj.len(), 1, "必须恰好 1 个轨迹文件：{names:?}");
        assert!(
            is_millis_name(queue[0], "-simQueue.csv"),
            "队列文件名必须是 13 位毫秒戳 + -simQueue.csv，实际 {queue:?}"
        );
        assert!(
            is_millis_name(traj[0], "-simTrajectory.csv"),
            "轨迹文件名必须是 13 位毫秒戳 + -simTrajectory.csv，实际 {traj:?}"
        );

        for name in [queue[0], traj[0]] {
            let len = std::fs::metadata(tmp.path().join(name)).expect("stat").len();
            assert!(len > 0, "{name} 不得是空文件");
        }

        // 写盘顺序（队列在前、轨迹在后）**没法从产物反推**：两个文件落在同一目录、后缀不同，
        // 只有毫秒戳的先后可能体现它，而同一毫秒内先后相等 ⇒ 只能直接锁顺序表（TD-94 / AC3）。
        // 只锁相对位置、不锁全长：将来加第三类文件时这条不会假红。
        let queue_pos = ALL_KINDS
            .iter()
            .position(|k| *k == ResultFileKind::Queue)
            .expect("ALL_KINDS 必须登记队列文件");
        let traj_pos = ALL_KINDS
            .iter()
            .position(|k| *k == ResultFileKind::Trajectory)
            .expect("ALL_KINDS 必须登记轨迹文件");
        assert!(
            queue_pos < traj_pos,
            "写盘顺序契约：队列必须在轨迹之前（实际位置队列 {queue_pos} / 轨迹 {traj_pos}）"
        );
    }

    /// AC4（字节级）：两份文件的**真实字节**等于「表头 + 数据行（若有）+ `0x0D 0x0A`」。
    ///
    /// 与 `result.rs` 的同名断言分工：那条锁字符串层（容器产出），这条锁**写盘层**
    /// （文件里到底落了什么字节）—— 中间任何一步（编码、换行转换、多写一行、
    /// 把 CRLF 换成 LF）都能被它抓到。轨迹侧的期望行是原版实测首行的**字面量**
    /// （`evidence/orig_show_result_probe.json` 的 `head_text[1]`），不是实现重算。
    ///
    /// 可失败性：写盘时用 `\n`（`writeln!` 在 Rust 里就是 `\n`）⇒ 字节断言红；
    /// 表头改一个字 ⇒ 红；文件末尾多一个空行 ⇒ 红；行里少一列 ⇒ 红。
    #[test]
    fn on_disk_bytes_are_header_plus_crlf_for_both_files() {
        let tmp = TempDir::new("ac4");
        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);
        let _ = call(&mut rec, &tmp, &json!({}));

        let mut want_queue = QUEUE_HEADER.as_bytes().to_vec();
        want_queue.extend_from_slice(&[0x0D, 0x0A]);
        let want_traj_text = concat!(
            "simTime,vehicleId,x,y,z,radian,speed\r\n",
            "11.0,1_11_1,2615.0041627524874,1980.045829831799,0.0,-0.004922772450190918,28.828125\r\n",
        );
        let want_traj = want_traj_text.as_bytes().to_vec();
        assert!(
            want_traj.starts_with(TRAJECTORY_HEADER.as_bytes()),
            "期望字节必须以逐字表头开头（防期望值写错后恒真）"
        );

        let queue_name = tmp
            .file_names()
            .into_iter()
            .find(|n| n.ends_with("-simQueue.csv"))
            .expect("必须写出队列文件");
        let traj_name = tmp
            .file_names()
            .into_iter()
            .find(|n| n.ends_with("-simTrajectory.csv"))
            .expect("必须写出轨迹文件");

        assert_eq!(
            std::fs::read(tmp.path().join(&queue_name)).expect("读队列文件"),
            want_queue,
            "队列文件字节必须恰好 == `{QUEUE_HEADER}` + CRLF"
        );
        assert_eq!(
            std::fs::read(tmp.path().join(&traj_name)).expect("读轨迹文件"),
            want_traj,
            "轨迹文件字节必须恰好 == 表头 + 实测首行 + CRLF"
        );
    }

    /// AC5：连续两次调用 ⇒ 累计 **4** 个文件、**4** 个名字互不相同，
    /// 且第一次的两个文件在第二次之后**字节不变**（不覆盖）。
    ///
    /// 可失败性：固定文件名（不取毫秒戳、也不让位）⇒ 累计仍 2 个 ⇒ 红；
    /// 第二次写到同一路径（覆盖）⇒ 文件名集合去重后 2 个 / 首次内容变化 ⇒ 红。
    #[test]
    fn two_calls_produce_four_distinct_names_and_never_overwrite() {
        let tmp = TempDir::new("ac5");
        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);

        let (r1, first) = call(&mut rec, &tmp, &json!({}));
        assert_eq!(r1, WANT_SUCCESS);
        assert_eq!(first.len(), 2);
        let first_bytes: Vec<Vec<u8>> = first
            .iter()
            .map(|n| std::fs::read(tmp.path().join(n)).expect("读首份文件"))
            .collect();

        let (r2, second) = call(&mut rec, &tmp, &json!({}));
        assert_eq!(r2, WANT_SUCCESS);

        assert_eq!(second.len(), 4, "两次调用必须累计 4 个文件，实际 {second:?}");
        let mut unique = second.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), 4, "4 个文件名必须互不相同，实际 {second:?}");
        for name in &first {
            assert!(second.contains(name), "首份文件不得消失：{name}");
        }

        // 前一份**字节不变**（含尺寸）：覆盖写会让队列/轨迹文件的内容与原内容重合（表头相同），
        // 故这里同时锁「路径仍在」与「内容逐字节相同」——配合上面的 4 个不同名字，
        // 「同毫秒撞名后覆盖」这种实现会被名字去重计数直接判红。
        for (name, before) in first.iter().zip(first_bytes) {
            let after = std::fs::read(tmp.path().join(name)).expect("复读首份文件");
            assert_eq!(after, before, "第一次调用写下的 {name} 在第二次调用后字节必须不变");
        }
    }

    /// AC6（威胁模型 R3）：协议参数里塞任何路径键，写入位置都**不变**。
    ///
    /// 五个变体 = `spec.md` §4.1 的「参数对象整体忽略」：含 `path` 键、含 `dir` 键、
    /// `null`、数组、裸字符串。每次调用都必须在**构造期注入的目录**里新增 2 个文件，
    /// 且响应串逐字相同。
    ///
    /// 可失败性：从参数里读路径（`params.get("path")`）⇒ 文件落到别处、注入目录计数不增 ⇒ 红；
    /// 参数非法时报错/panic ⇒ 响应串断言红。
    #[test]
    fn client_params_never_change_where_files_land() {
        let tmp = TempDir::new("ac6");
        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);

        let variants = [
            json!({"path": "D:\\tmp"}),
            json!({"dir": ".."}),
            Value::Null,
            json!([]),
            json!("x"),
        ];
        for (i, params) in variants.iter().enumerate() {
            let (resp, names) = call(&mut rec, &tmp, params);
            assert_eq!(resp, WANT_SUCCESS, "参数 {params} 下的响应串必须与大成功串一致");
            assert_eq!(
                names.len(),
                2 * (i + 1),
                "第 {} 次调用后注入目录必须累计 {} 个文件（参数 {params} 不得改变落盘位置），实际 {names:?}",
                i + 1,
                2 * (i + 1)
            );
            for name in &names {
                assert!(
                    is_millis_name(name, "-simQueue.csv") || is_millis_name(name, "-simTrajectory.csv"),
                    "落盘文件名形态必须恒定，实际 {name}"
                );
            }
        }
    }

    /// AC7（威胁模型 R1/R2）：目标目录**不可用**时命令仍回成功串、不自增状态、
    /// 下一次（目录可用后）照常工作。
    ///
    /// 构造：把注入目录设成「父路径是一个普通文件」的非法路径（`blocker.txt/sub`）
    /// ⇒ `create_dir_all` 必然失败（Windows 上是 `NotADirectory`）。
    ///
    /// 断言四件事：
    /// 1. 两次调用**都**回逐字成功串（写失败不改变返回值）；
    /// 2. 没有 panic（能走到断言就说明没崩，进程也没退出）；
    /// 3. 上一次失败**没有留下**不可恢复的句柄/锁 —— 换成合法目录后第三次调用能正常写出 2 个文件；
    /// 4. 那个 blocker 文件本身不被破坏（没被当成目录用、也没被覆盖）。
    ///
    /// 可失败性：落盘错误用 `?`/`unwrap()` 往上传 ⇒ 本次测试 panic（红）；
    /// 失败后残留打开的句柄致后续写入失败 ⇒ 第 3 条红。
    #[test]
    fn unwritable_target_still_returns_success_and_recovers_afterwards() {
        let tmp = TempDir::new("ac7");
        let blocker = tmp.path().join("blocker.txt");
        std::fs::write(&blocker, b"not a directory").expect("写 blocker 文件");
        let bad_dir = blocker.join("sub");
        assert!(!bad_dir.exists(), "前提：非法目录此时不存在");

        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);
        let first = dispatch("showSimulationResult", &json!({}), &mut rec, &bad_dir)
            .expect("本族必须认领该命令");
        assert_eq!(first, WANT_SUCCESS, "写盘失败仍必须回成功串（R1）");
        let second = dispatch("showSimulationResult", &json!({}), &mut rec, &bad_dir)
            .expect("本族必须认领该命令");
        assert_eq!(second, WANT_SUCCESS, "第二次调用仍必须回同一成功串（无残留句柄/锁）");

        assert_eq!(
            std::fs::read(&blocker).expect("blocker 必须仍在"),
            b"not a directory",
            "作为父路径的普通文件不得被覆盖或改写"
        );
        assert!(!bad_dir.exists(), "非法目录不得被凭空创建");

        // 恢复：换成合法目录后照常写出（证明上面两次失败没有污染任何状态）
        let good = tmp.path().join("good");
        let third = dispatch("showSimulationResult", &json!({}), &mut rec, &good)
            .expect("本族必须认领该命令");
        assert_eq!(third, WANT_SUCCESS);
        assert_eq!(
            std::fs::read_dir(&good).expect("合法目录必须存在").count(),
            2,
            "失败之后换到合法目录必须仍能写出 2 个文件"
        );
    }

    /// AC4（T-801-10，复核 A-2）：`File::create` 失败分支 —— 目标**文件名被同名目录占住**。
    ///
    /// 为什么这样构造（票面 U3 选型）：落盘函数内部先 `fresh_file_path` 让位、再 `File::create`，
    /// 只占住**一个**候选名只会让它让位到下一个空闲名、反而写成功 —— 那测的不是失败分支。
    /// 故把整段候选毫秒戳 `[base, base + MAX_NAME_BUMP]`（共 `MAX_NAME_BUMP + 1` 个）
    /// 都建成**同名目录**：无论让位多少次、还是退回兜底的 `base + MAX_NAME_BUMP`，取到的路径
    /// 都必定是一个已存在的目录，而 `File::create(<已存在目录>)` 在 Windows 上是
    /// `ERROR_ACCESS_DENIED`、在类 Unix 上是 `EISDIR` —— **两种平台都必然 `Err`**。
    /// 刻意不用「只读目录 / 拒绝写 ACL」那条路：Windows 下 ACL 语义不稳定（票面 U3 已否）。
    /// 实际建出 `MAX_NAME_BUMP + SLACK + 1`（= 1701）个：调用起点允许比 `base` 晚 `SLACK`
    /// ⇒ 窗口右端要多让出 `SLACK` 毫秒的候选名。
    ///
    /// 时序：候选起点来自 `now_millis()`（真实时钟，无法注入），故窗口开在**将来**的
    /// `base = now + lead`，建完占位目录后自旋等到 `now >= base` 再调用；`lead` 不够就放大重试。
    ///
    /// # 动态 `lead`（TD-113 方案 A）
    /// 首轮 `lead` **不再是硬编码绝对值**，而是进入循环前实测「在本用例的 `tmp` 目录里建
    /// `placeholders` 个目录要多久」，取 `max(LEAD_BASE, 实测 × 4)` 并打进日志。理由见
    /// `evidence/TD-113`：绝对值的 4.6× 余量只在**本机** `%TEMP%`（`D:\tmp`，322 ms）上成立，
    /// 慢介质（机械盘 / 杀软 / CI 容器）上重试 3 次仍可能耗尽 ⇒ 概率性假红。
    /// **上限刻意不设**：某次异常慢的建目录只会把 `lead` 推大（用例多等几百毫秒），
    /// 而「等得久」只会**多等**、不会让失败分支假绿（窗口盖不住时是 `continue` 重试，不是放行）。
    ///
    /// # Probabilistic（TD-113，**不得据此宣称「已修复」**）
    /// 本用例靠**真实时钟**对齐占位窗口（`now_millis()` 无法注入），是概率性判据：
    /// 40 次连续全绿只说明「本机在本轮没有撞见假红」，**不构成「宿主依赖已消除」的证明** ——
    /// 慢介质（机械盘 / 杀软扫描 / CI 容器）上的行为只能在那些机器上验证。
    /// 动态 `lead` 能做的是两件事：① 把常量退化成**下限**，慢机上自动放大；
    /// ② 万一重试耗尽，断言会写明「**环境太慢**（实测 X ms、已放大到 Y ms 仍不够）」，
    /// 而不是让人在判据里找 bug（TD-112 同族的误诊）。
    ///
    /// # 判据口径（TD-105 订正，本用例原先量错了对象）
    /// 旧写法在**自旋之前**判 `now > base + SLACK`，量的是「**窗口建立完成时**是否还在窗口内」；
    /// 真正要紧的是「`dispatch` **调用起点**是否还在窗口内」。两者之间隔着
    /// `while now_millis() < base { spin_loop() }` —— 自旋退出后若发生一次长调度，
    /// `fresh_file_path` 取 `now_millis()` 时窗口已滑出 ⇒ 让位找到空闲名 ⇒ 写成功 ⇒ 撞上
    /// 假的「create 失败分支没被走到」。故改成兄弟用例
    /// ``write_failure_still_returns_success_and_leaves_an_empty_file`` 的同构形态：
    /// **调用实际发生之后**立即取 `now_millis()`，超窗则 `continue` 重试。
    /// （那个用例是 `#[cfg(windows)]`，此处刻意不用 `[...]` 文档内链接 —— 非 Windows 上
    /// 它不存在，rustdoc 会报失效链接。）
    ///
    /// 断言四件事：① 命令仍回**逐字**成功串（R1）；② 不 panic（能走到断言即证明）；
    /// ③ 该次调用**不产生**任何文件 —— 口径是「**调用前后的文件名快照相同**」（快照而非
    /// 「目录必须为空」，是为了对重试不敏感：上一轮滑窗真写出的文件不该算到本轮账上）；
    /// ④ 占位窗口没被写坏 —— 口径是「**调用前后目录数不变**」，不是「等于 `placeholders`」
    /// （重试不清上一轮的占位目录 ⇒ 拿常量比必然假红，详见 `before` 处注释）。
    ///
    /// 可失败性：把 `create` 的 `Err` 分支改成 `unwrap` ⇒ `dispatch` 当场 panic ⇒ 本用例红
    /// （实测原文见 `evidence/T-801-10.md` 突变③）。
    #[test]
    fn create_failure_still_returns_success_and_writes_no_queue_file() {
        /// 调用起点的允许余量（毫秒）：**不参与**「窗口建好了没」的判定，只界定
        /// 「`dispatch` 调用起点允许比 `base` 晚多少」⇒ 占位窗口要覆盖
        /// `[base, base + SLACK + MAX_NAME_BUMP]`（见 `placeholders`）。与兄弟用例
        /// `write_failure_...` 同为 700：旧值 64 是**偏紧**的，它当时被当成「建窗口耗时」的
        /// 容忍度，而这里要覆盖「自旋退出 → `fresh_file_path` 取 `now_millis()`」的一次长调度。
        const SLACK: u128 = 700;
        /// 首轮提前量**下限**（毫秒）：须大于「建 `MAX_NAME_BUMP + SLACK + 1` 个占位目录」的耗时
        /// —— 本机实测 **322 ms / 1701 个**，取 1.5 s 留 4.6× 余量。**它只是下限**（TD-113 方案 A）：
        /// 运行期还会用本机实测耗时 ×4 与它取 `max`，慢机上 `lead` 会自动变大。
        const LEAD_BASE: u128 = 1_500;

        let tmp = TempDir::new("create-fail");
        // 不放轨迹采样 ⇒ 一次调用只尝试写**队列**这一份，失败分支单一。
        let mut rec = ResultRecorder::default();

        let placeholders = MAX_NAME_BUMP + SLACK + 1;
        // 动态 lead（TD-113 方案 A）：先在本用例的 `tmp` 里量一次「建 placeholders 个目录」的耗时。
        let setup_ms = measure_dir_setup_ms(tmp.path(), placeholders, "create-fail");
        let mut lead = LEAD_BASE.max(setup_ms * 4);
        eprintln!(
            "[result_api] create 分支：实测建 {placeholders} 个目录 {setup_ms} ms ⇒ \
             首轮 LEAD {lead} ms（下限 {LEAD_BASE}，上限不设：等不到窗口只会重试，不会假绿）"
        );
        let mut attempt = 0u8;
        loop {
            attempt += 1;
            let base = now_millis() + lead;
            for bump in 0..placeholders {
                // 重试时可能撞上上一轮已建的窗口 ⇒ `AlreadyExists` 是预期结果，忽略。
                let _ = std::fs::create_dir(
                    tmp.path()
                        .join(format!("{}{}", base + bump, ResultFileKind::Queue.suffix())),
                );
            }

            // 建目录太慢（**窗口建立完成时**起点已过期）⇒ 放大 LEAD 重试。
            // 注意这条只管「窗口还盖不盖得住候选名」，判不了「调用起点」—— 后者由下面
            // `after_command` 的判据负责（TD-105：两条判据分别管「建立完成时」与「调用时」）。
            if now_millis() > base + SLACK {
                // TD-113：耗尽时的断言必须如实指向**环境**，否则下一个人会在判据里找 bug。
                assert!(
                    attempt < 4,
                    "环境太慢（不是判据失效，也不是 create 分支没被走到）：占位窗口连续 3 次没赶上 —— \
                     本机实测建 {placeholders} 个目录 {setup_ms} ms，LEAD 已放大到 {lead} ms 仍不够，\
                     第 {attempt} 次窗口在 {base}..{} 已过期 %TEMP% 建目录异常慢？",
                    base + SLACK
                );
                lead *= 4;
                continue;
            }
            while now_millis() < base {
                std::hint::spin_loop();
            }

            // 守恒基线：**调用前**快照目录数，重试轮次无关。
            //
            // 为什么不拿 `placeholders` 当期望值（T-FIXRA 的根因）：重试会在**同一个**
            // 临时目录里留下上一轮的整窗占位 —— 每轮 `base` 不同 ⇒ 旧目录既不复用也不清理，
            // 于是「重试 1 次 = 2×placeholders」。拿常量比就等于让「为防止假红而加的重试」
            // 自己把守恒断言判红（负载下实测 `left: 2130 / right: 1065`），
            // 那是**假红**：见红就改的反射会因此去改本来正确的代码。
            // 快照式断言对重试次数不敏感，且不比常量弱 —— 它同时禁止「多建」与「少建」。
            let before = std::fs::read_dir(tmp.path()).expect("读目录").count() as u128;
            assert!(
                before >= placeholders,
                "前提：本轮占位窗口必须真的建出来（≥{placeholders} 个条目，含历轮遗留），\
                 实际 {before} 个 —— 窗口没盖满时让位会找到空闲名、本用例测不到失败分支"
            );

            // 文件名基线：**调用前**快照（只数文件、不数占位目录）。快照式对重试不敏感 ——
            // 上一轮滑窗时真写出的文件不算到本轮账上，等价于「本轮不得新增任何文件」。
            let files_before = tmp.file_names();
            let resp = dispatch("showSimulationResult", &json!({}), &mut rec, tmp.path())
                .expect("本族必须认领该命令");
            // ★ TD-105 核心：**调用实际发生之后**才取时刻。旧写法在自旋之前判窗口，
            //   量的是「窗口建立完成时」；`after_command` 才是「调用起点」的上界
            //   （`fresh_file_path` 读到的 `now_millis()` 必落在 `[base, after_command]` 内）。
            let after_command = now_millis();
            eprintln!(
                "[result_api] create 分支：调用返回于 base+{} ms（窗口 base..base+{SLACK}）",
                after_command.saturating_sub(base)
            );
            // 调用起点滑出窗口 ⇒ 本轮结论不可信（窗口盖不住候选名 ⇒ 写入本会成功）
            // ⇒ 放大 LEAD 重试，**不**让断言假红。这是本用例唯一的重试原因。
            if after_command > base + SLACK {
                assert!(
                    attempt < 4,
                    "环境太慢（不是判据失效，也不是 create 分支没被走到）：create 调用起点连续 3 次\
                     滑出占位窗口 —— 本机实测建 {placeholders} 个目录 {setup_ms} ms，LEAD 已放大到 \
                     {lead} ms，第 {attempt} 次调用返回于 base+{} ms（窗口 base..base+{SLACK}）",
                    after_command.saturating_sub(base)
                );
                lead *= 4;
                continue;
            }

            let files = tmp.file_names();
            assert_eq!(
                files, files_before,
                "create 失败分支没被走到：已建 {placeholders} 个同名目录占位，本次调用仍写出\
                 （调用前 {files_before:?} → 调用后 {files:?}，窗口毫秒 {base}..{}，响应 {resp:?}）",
                base + placeholders - 1
            );
            assert_eq!(resp, WANT_SUCCESS, "创建结果文件失败仍必须回逐字成功串（R1）");
            let after = std::fs::read_dir(tmp.path()).expect("读目录").count() as u128;
            assert_eq!(
                after, before,
                "占位目录数必须守恒（本次调用不得额外建出/删掉条目；\
                 快照 {before} → {after}，重试留下的旧窗口不回退、只比调用前后）"
            );
            return;
        }
    }

    /// 写入失败分支（T-801-11，评审 Falsify 🟡 的机器佐证）：**已打开但写不进**的句柄
    /// ⇒ 命令仍回成功串，只留下 0 字节产物。
    ///
    /// # 注入手法（为什么在 Windows 上确定）
    /// `write_all` 的 `Err` 需要一个「已经打开成功、但写不进」的目标，故不能靠「目标不可创建」
    /// （那是上一条 `create_failure_...` 测的 `File::create` 分支）。唯一同时满足
    /// 「可打开」+「写不进」的构造是**字节范围锁**：
    /// 1. 用一个**空**文件接 `std::fs::File::lock()`（std 1.89+，Windows 落 `LockFileEx`）
    ///    —— 空文件的 `CREATE_ALWAYS` 截断是 no-op ⇒ 别人 `File::create` 仍成功，
    ///    但写入必然 `ERROR_LOCK_VIOLATION`（本机实测 `Os { code: 33, .. }`）；
    /// 2. `fresh_file_path` 会先让位找空闲毫秒戳，故还要占满整段候选窗口
    ///    `[t, t + MAX_NAME_BUMP]`（`t` = 调用瞬间的毫秒戳）。`t` 取真实时钟、无法注入 ⇒
    ///    开**将来**窗口再自旋等到期，并留 `SLACK` 毫秒余量覆盖「自旋退出 → 最后一次
    ///    生产调用」的全部耗时（一次调用要扫 1000 个候选名，实测百毫秒级）⇒ 占位范围取
    ///    `[base, base + SLACK + MAX_NAME_BUMP]`；
    /// 3. 这些占位名全部 `hard_link` 到**少数几个**被锁文件 ⇒ 无论让位落到哪个名字，
    ///    拿到的都是被锁的空文件（千余个真文件会拖垮用例清理，硬链接只花目录项）。
    ///    NTFS 单个文件的硬链接上限是 **1024**（实测 `New-Item -ItemType HardLink` 超限即
    ///    「试图在文件上创建超过文件系统支持的链接数」）⇒ 每 1000 个名字换一个锚文件，
    ///    每个锚都锁住；`hard_link` 失败必须 panic 而非忽略 —— 窗口有洞就会退化成
    ///    「写入其实成功了」，那是**假绿**。
    ///
    /// **前置自检**（防「测错分支」）：先在同一个锁下用 std 复演 `create` + `write_all`，
    /// 断言 create 成功、write 失败 —— 平台行为若变，红点落在机制上而不是生产分支上。
    ///
    /// # Probabilistic（TD-113，**不得据此宣称「已修复」**）
    /// 与兄弟用例同构：真实时钟对齐占位窗口 ⇒ 概率性判据。40 次连续全绿只说明「本机没撞见
    /// 假红」，**不构成「宿主依赖已消除」的证明**；重试耗尽时断言会写明「**环境太慢**」。
    ///
    /// # 断言
    /// ① `write_result_file` 回 `None` —— **只有** `Err` 分支会这样返回（把分支改成
    ///    `let _ = file.write_all(...)` 就变 `Some(..)` ⇒ 红；改成 `unwrap()` ⇒ panic ⇒ 红）；
    /// ② 命令层仍回**逐字**成功串（威胁模型 R1）；
    /// ③ 目录里没有任何**非空**文件（失败只留 0 字节产物，不留半份数据）；
    /// ④ 不 panic（能走到断言即证明）。
    ///
    /// 时序纪律：任何一次「窗口已滑出」都走 `continue` 重试（放大 `LEAD`），**不**让断言假红；
    /// 相反，若让位真的写出文件，`dirty` 断言会红 —— 失败方向是「红」，不是「假绿」。
    ///
    /// # 动态 `lead`（TD-113 方案 A）
    /// 与兄弟用例 `create_failure_...` 同构：进入循环前在本用例的 `tmp` 里实测「建
    /// `window` 个占位条目」的耗时，取 `max(LEAD_BASE, 实测 × 4)`。这里量的是**建目录**（与票面
    /// 方案 A 同一手法）—— 它是「同一卷上的目录项操作有多贵」的代理指标；本用例**自己**的
    /// 建链耗时另外由下面的 `[result_api] 占位窗口：… 建链耗时 X ms` 日志打出，两者都可查。
    /// 上限刻意不设：等不到窗口只会重试，不会假绿。
    /// # 平台门（2026-12-16 补，CI 红点实测）
    /// 本用例的注入手法**只在 Windows 上成立**：`File::lock()` 在 Windows 落 `LockFileEx`
    /// = **强制**字节范围锁 ⇒ 别人 `write_all` 必 `ERROR_LOCK_VIOLATION`；在 Linux/macOS 上
    /// std 落 `flock`，那是**劝告式**锁，对另一句柄的 `write()` 毫无约束 ⇒ `write_all` 照常成功、
    /// 前置自检当场 panic（GitHub Actions `ubuntu-latest` 实测：本文件第 970 行
    /// `expect_err("被锁区写入必须失败…")` 失败，756 passed / 1 failed）。
    /// 故加 `#[cfg(windows)]`：非 Windows 上它**不存在**，而不是「跑一半静默放行」——
    /// 后者正是本仓反复拒绝的假绿（「没判成」必须与「判了且合格」分开）。
    /// **代价**（如实记账）：Linux/macOS 上 `write` 失败分支无机器覆盖，由 CI 的
    /// `windows-latest` job 承担；本仓 `cargo test` 的 lib 地板 757 仍在 Windows 上成立。
    #[cfg(windows)]
    #[test]
    fn write_failure_still_returns_success_and_leaves_an_empty_file() {
        /// 余量（毫秒）：覆盖「自旋退出 → 最后一次生产调用」的全部耗时（含 2 次千名扫描；
        /// 实测本机单次 `fresh_file_path` 千名 `exists()` ≈ 100–150 ms）。
        const SLACK: u128 = 700;
        /// 首轮窗口起点相对现在的提前量**下限**（毫秒）：须大于「建 2 个锚 + 千余硬链接」耗时
        /// （实测约 550 ms）。**它只是下限**（TD-113 方案 A）：运行期用本机实测耗时 ×4 与它取 `max`。
        const LEAD_BASE: u128 = 1_500;
        /// 每个锚文件挂多少个占位名（NTFS 硬链接上限 1024，留余量）。
        const CHUNK: u128 = 1_000;

        let tmp = TempDir::new("write-fail");
        let mut rec = ResultRecorder::default();

        let window = SLACK + MAX_NAME_BUMP + 1;
        let setup_ms = measure_dir_setup_ms(tmp.path(), window, "write-fail");
        let mut lead = LEAD_BASE.max(setup_ms * 4);
        eprintln!(
            "[result_api] write 分支：实测建 {window} 个目录 {setup_ms} ms ⇒ \
             首轮 LEAD {lead} ms（下限 {LEAD_BASE}，上限不设：等不到窗口只会重试，不会假绿）"
        );
        let mut attempt = 0u8;
        loop {
            attempt += 1;
            let base = now_millis() + lead;
            // ① 被锁的空文件（占位名的硬链接目标；每 1000 个名字一个锚）。
            // 锚名带 `attempt`：重试必须换新锚，否则同一文件再挂 1000 个链接会超 NTFS 上限
            // （os error 1142 ERROR_TOO_MANY_LINKS）。
            let mut anchors: Vec<(PathBuf, File)> = Vec::new();
            let setup_start = now_millis();
            for bump in 0..window {
                let idx = (bump / CHUNK) as usize;
                while anchors.len() <= idx {
                    let path = tmp
                        .path()
                        .join(format!("locked-anchor-{attempt}-{}", anchors.len()));
                    let file = File::create(&path).expect("建锚文件");
                    file.lock().expect("File::lock 失败（std < 1.89 或平台不支持？）");
                    anchors.push((path, file));
                }
                let name = format!("{}{}", base + bump, ResultFileKind::Queue.suffix());
                let target = tmp.path().join(&name);
                match std::fs::hard_link(&anchors[idx].0, &target) {
                    Ok(()) => {}
                    // 重试时可能撞上上一轮已建的窗口 ⇒ 已存在是预期结果
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                    Err(e) => panic!(
                        "占位硬链接失败（{name}）：{e}（窗口出洞 ⇒ 让位会找到空闲名 ⇒ 本用例假绿）"
                    ),
                }
            }
            eprintln!(
                "[result_api] 占位窗口：{} 个名字 / {} 个锚，建链耗时 {} ms",
                window,
                anchors.len(),
                now_millis().saturating_sub(setup_start)
            );

            // 前置自检：锁只挡写入、不挡打开 —— 否则本用例测的是 create 分支
            let mut probe = File::create(&anchors[0].0).expect("create 必须成功（否则测的是 create 分支）");
            let probe_err = probe
                .write_all(b"x")
                .expect_err("被锁区写入必须失败（锁没生效 ⇒ 本用例测不到 write 分支）");
            eprintln!("[result_api] 注入自检：write_all 的失败原样 = {probe_err:?}");

            // 建链接太慢（窗口起点已过期）⇒ 放大 LEAD 重试，而不是让断言假红。
            if now_millis() > base + SLACK {
                // TD-113：耗尽时的断言必须如实指向**环境**（宿主/介质慢），
                // 不得说成「判据失效」或「write 分支没被走到」。
                assert!(
                    attempt < 4,
                    "环境太慢（不是判据失效，也不是 write 分支没被走到）：占位窗口连续 3 次没赶上 —— \
                     实测建 {window} 个条目 {setup_ms} ms，LEAD 已放大到 {lead} ms 仍不够，\
                     第 {attempt} 次窗口在 {base}..{} 已过期（%TEMP% 建硬链接异常慢？）",
                    base + SLACK
                );
                lead *= 4;
                continue;
            }
            while now_millis() < base {
                std::hint::spin_loop();
            }

            // 断言①：落盘函数必须回 None（`Err` 分支独有的返回形态）
            let direct = write_result_file(ResultFileKind::Queue, &rec, tmp.path());
            let after_direct = now_millis();
            // 断言②：命令层仍回成功串
            let resp = dispatch("showSimulationResult", &json!({}), &mut rec, tmp.path())
                .expect("本族必须认领该命令");
            let after_command = now_millis();
            eprintln!(
                "[result_api] 两次落盘耗时：{} ms / {} ms（窗口 {}..{}）",
                after_direct.saturating_sub(base),
                after_command.saturating_sub(base),
                base,
                base + SLACK
            );

            // 两次调用都必须落在覆盖窗口内；否则本轮结论不可信 ⇒ 重试（不假红、更不假绿）。
            if after_direct > base + SLACK || after_command > base + SLACK {
                assert!(
                    attempt < 4,
                    "环境太慢（不是判据失效，也不是 write 分支没被走到）：两轮落盘调用超出占位窗口 —— \
                     实测建 {window} 个条目 {setup_ms} ms，LEAD 已放大到 {lead} ms，第 {attempt} 次\
                     返回于 base+{} / base+{} ms（窗口 base..base+{SLACK}）",
                    after_direct.saturating_sub(base),
                    after_command.saturating_sub(base)
                );
                lead *= 4;
                continue;
            }

            assert!(
                direct.is_none(),
                "写入失败必须回 None（回 Some(..) 说明 Err 分支被绕过）"
            );
            assert_eq!(resp, WANT_SUCCESS, "写盘失败仍必须回逐字成功串（R1）");

            // 断言③：目录里没有任何非空文件 ⇒ 失败只留 0 字节产物
            let mut dirty: Vec<(String, u64)> = Vec::new();
            let mut queue_files = 0u128;
            for entry in std::fs::read_dir(tmp.path()).expect("读目录") {
                let entry = entry.expect("目录项");
                if !entry.path().is_file() {
                    continue;
                }
                let len = entry.metadata().expect("stat").len();
                let name = entry.file_name().into_string().unwrap_or_default();
                if name.ends_with("-simQueue.csv") {
                    queue_files += 1;
                }
                if len > 0 {
                    dirty.push((name, len));
                }
            }
            assert!(
                queue_files >= window,
                "占位窗口必须被覆盖（≥{window} 个候选名），实际 {queue_files} 个 —— \
                 窗口没盖满时让位会找到空闲名、写入成功，本用例就测不到失败分支"
            );
            assert!(dirty.is_empty(), "写入失败不得留下非空文件，实际 {dirty:?}");
            return;
        }
    }

    /// AC7（评审项的机器佐证 / R2）：落盘路径上**不得**出现会 panic 的错误处理写法。
    ///
    /// 口径（刻意收窄，避免恒真）：只查 `#[cfg(test)]` 之前的**生产段**，
    /// 且 needle 取 `.unwrap()` / `.expect(` 这两个**会 panic** 的形态 ——
    /// `unwrap_or(...)` 这类不可能 panic 的形态不在范围内（本文件的 `now_millis` 用它兜底）。
    ///
    /// 为什么这条能在 `?` 之外兜住：把落盘错误改成 `?` 上抛必须改函数签名（返回 `Result`），
    /// 而 `show_simulation_result` 的返回值形态（恒成功串）本身已由上面两条行为断言锁住；
    /// `unwrap`/`expect` 是同一意图（把 IO 错误变成 panic）在本签名下唯一可行的写法。
    ///
    /// 可失败性：在 `write_result_file` 里写一句 `.unwrap()` ⇒ 红。
    #[test]
    fn write_path_contains_no_panicking_error_handling() {
        let src = include_str!("result_api.rs");
        let prod = src
            .split("#[cfg(test)]")
            .next()
            .expect("本文件必须有测试段（split 至少给出一段）");
        assert!(
            prod.contains("fn write_result_file"),
            "切分口径失效：生产段里必须含落盘函数，否则本断言恒真"
        );
        for needle in [".unwrap()", ".expect("] {
            assert!(
                !prod.contains(needle),
                "落盘路径不得出现 {needle}（威胁模型 R2：任何 IO 错误都不得 panic）"
            );
        }
    }

    /// TD-106 的可失败注入（票面验收第 3 条）：`TempDir::drop` 清理失败时**必须**往
    /// stderr 报一行（含路径与 error）。
    ///
    /// # 为什么必须换进程取证
    /// `eprintln!` 写的是**整个进程**的 stderr；libtest 在捕获态下把 stdout/stderr 都收进
    /// 测试输出（`--nocapture` 只改「是否即时转发」）⇒ 同进程内读不到自己刚写的那行
    /// （`set_output_capture` 是 unstable API，零新增依赖下不可用）。故用 `current_exe()`
    /// **自调用**、子串过滤只跑它自己：子进程带 `--nocapture` 时那行落到 OS 级 stderr ⇒
    /// 父进程 `Command::output()` 取证。
    ///
    /// # 注入手法（为什么确定）
    /// 把目录**换成同名普通文件**：`remove_dir_all(<普通文件>)` 在 Windows 上是
    /// `ERROR_DIRECTORY`、类 Unix 上是 `ENOTDIR`，**两平台都必然 `Err`**；既不依赖只读位
    /// （现代 std 会主动清 `FILE_ATTRIBUTE_READONLY`）也不依赖 ACL 语义。真实诱因「上千子目录
    /// 删到一半失败」只能做成**概率性**判据、且会真的往 `%TEMP%` 留残留 ⇒ 这里只注入
    /// **错误通道本身**：`if let Err(e)` 是同一个分支，通道与诱因无关。**前置自检**：先自己调
    /// 一次 `remove_dir_all` 断言确实 `Err` —— 平台行为若变，红点落在注入手法上，而不是被
    /// 误判成「drop 没打印」。
    ///
    /// 可失败性：删掉 `Drop` 里那段 `eprintln!`（或改回修前的 `let _ =`）⇒ 父进程断言红
    /// （实测原文见 `.scratch/td-cleanup/evidence/D09.md`）。
    #[test]
    fn temp_dir_drop_reports_cleanup_failure() {
        /// 子进程标记：父进程设它，子进程据此走注入分支（不再当父进程）。
        const CHILD_ENV: &str = "LIIKESIM_TEST_TEMPDIR_DROP_FAIL_CHILD";
        /// 那行 stderr 的期望前缀（父进程据此确认通道形态未漂移）。
        const REPORT_HEAD: &str = "[result_api-test] 临时目录清理失败（";

        if std::env::var(CHILD_ENV).is_ok() {
            // ── 子进程分支：注入一次 drop 失败，让那行 stderr 落到 OS 级 stderr。
            let tmp = TempDir::new("dropfail");
            let path = tmp.path().to_path_buf();
            std::fs::remove_dir_all(&path).expect("注入第一步：先清空目录");
            File::create(&path).expect("注入第二步：把目录换成同名普通文件");
            assert!(
                std::fs::remove_dir_all(&path).is_err(),
                "注入失效：`remove_dir_all(<普通文件>)` 居然成功 —— 平台行为变了？\
                 （此时本用例根本走不到 drop 的 Err 分支）"
            );
            drop(tmp); // ⇒ Drop 走 `if let Err(e)` ⇒ eprintln
            let _ = std::fs::remove_file(&path); // 手工收尾：别在 %TEMP% 留同名文件
            return;
        }

        // ── 父进程分支：自调用 + 取证。
        let exe = std::env::current_exe().expect("取测试二进制路径");
        let out = std::process::Command::new(&exe)
            .args(["temp_dir_drop_reports_cleanup_failure", "--nocapture", "--test-threads=1"])
            .env(CHILD_ENV, "1")
            .output()
            .expect("自调用测试二进制失败（子进程 spawn 被拦？）");
        let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
        assert!(out.status.success(), "子进程必须绿（它只跑本用例的子进程分支）：{stderr}");
        let line = stderr.lines().find(|l| l.contains(REPORT_HEAD)).unwrap_or_else(|| {
            panic!("drop 失败必须往 stderr 报一行（含路径与 error），实际 stderr:\n{stderr}")
        });
        assert!(
            line.contains("liikesim-t801-03-dropfail"),
            "那行必须含被清理的**路径**（否则 `%TEMP%` 残留无从定位）：{line}"
        );
        let (_, detail) = line
            .split_once("）：")
            .unwrap_or_else(|| panic!("那行必须形如「…（<路径>）：<error>」，实际：{line}"));
        assert!(!detail.trim().is_empty(), "那行必须含 error 文本，实际：{line}");
        eprintln!("[result_api] TD-106 注入实测（子进程 stderr 原样）= {line}");
    }

    /// 本族认领集合**恰好 1 条**命令，其余命令一律 `None`（交回顶层兜底串）。
    ///
    /// 可失败性：把 `_ => None` 改成 `_ => Some(...)`（认领全部命令）⇒ 红；
    /// 把命令名写错一个字 ⇒ 第一条断言红。
    #[test]
    fn family_claims_exactly_show_simulation_result() {
        let tmp = TempDir::new("claim");
        let mut rec = ResultRecorder::default();
        seed_trajectory(&mut rec);
        assert!(dispatch("showSimulationResult", &json!({}), &mut rec, tmp.path()).is_some());
        for other in ["showSimulationResults", "ShowSimulationResult", "不存在的命令", ""] {
            assert!(
                dispatch(other, &json!({}), &mut rec, tmp.path()).is_none(),
                "{other:?} 不归结果族认领"
            );
        }
        // 认领集合测试本身**不得**触碰落盘：上面 4 个 None 调用没有写文件
        assert_eq!(tmp.file_names().len(), 2, "只有一次真实命令调用写出了 2 个文件");
    }

    /// AC6（T-801-04，收窄 03 的恒写）：**没有轨迹采样时不建轨迹文件**，队列文件仍恒写。
    ///
    /// 这是「原版 `clear()` 不清 `carTrajectoryMap` 导致重启后写出上一局轨迹」这条泄漏
    /// （`CONSENSUS.md` D7(a)）在落盘层的**结构性**不可达：表空 ⇒ 没有文件可产出。
    ///
    /// 可失败性：恢复「无条件写两份」⇒ 文件数 2 ⇒ 红；连队列文件也跳过 ⇒ 队列断言红
    /// （`spec.md` §4.6 明确「队列恒产出文件」）。
    #[test]
    fn no_samples_means_no_trajectory_file_but_queue_is_always_written() {
        let tmp = TempDir::new("empty");
        let mut rec = ResultRecorder::default();
        let (resp, names) = call(&mut rec, &tmp, &json!({}));
        assert_eq!(resp, WANT_SUCCESS, "空数据仍必须回成功串");
        assert_eq!(names.len(), 1, "空数据只写队列文件，实际 {names:?}");
        assert!(names[0].ends_with("-simQueue.csv"), "唯一文件必须是队列文件：{names:?}");
        assert_eq!(
            std::fs::read(tmp.path().join(&names[0])).expect("读队列文件"),
            {
                let mut want = QUEUE_HEADER.as_bytes().to_vec();
                want.extend_from_slice(&[0x0D, 0x0A]);
                want
            },
            "空队列文件必须恰好是表头 + CRLF"
        );

        // 有采样之后才出现轨迹文件（证明上面的「不写」不是因为落盘路径坏了）
        seed_trajectory(&mut rec);
        let (_, names2) = call(&mut rec, &tmp, &json!({}));
        assert_eq!(names2.len(), 3, "第二次调用必须新增队列 + 轨迹两份，实际 {names2:?}");
    }

    /// TD-94 / AC1：「该类文件**该不该写**」这条策略住在枚举自己身上，两个分界各一断言。
    ///
    /// 为什么单独一条：上面 `no_samples_...` 是从**落盘结果**（文件数）反推策略，
    /// 走的是 `dispatch` 全链；这条直接问策略本身 ⇒ 把「策略」与「写盘」解耦，
    /// 将来加第三类文件时新策略有直接的落点，不必再靠文件计数间接验证。
    ///
    /// 期望值的独立来源：`spec.md` §4.6「队列恒产出文件 / 无采样不建轨迹文件」+
    /// `CONSENSUS.md` D7(a)（`clear()` 不清 `carTrajectoryMap` ⇒ 空表不得产出文件）。
    /// 断言里**不**出现任何「按被测代码重算期望」的写法：分界由上面的规范原文给出。
    ///
    /// 可失败性：把 `should_write` 写成恒 `true` ⇒ 空轨迹那条红（正是修复前散在调用方
    /// 的那个 `if` 被删掉的形态）；写成恒 `false` ⇒ 队列那条红；把队列也挂上「看行数」
    /// ⇒ 第一条队列断言红。
    #[test]
    fn should_write_gates_queue_always_and_trajectory_by_rows() {
        let mut rec = ResultRecorder::default();
        assert_eq!(rec.trajectory_row_count(), 0, "前提：新建的记账器没有轨迹行");
        assert!(
            ResultFileKind::Queue.should_write(&rec),
            "队列必须恒写：空数据也要产出只有表头的文件（spec.md §4.6）"
        );
        assert!(
            !ResultFileKind::Trajectory.should_write(&rec),
            "空轨迹不得写轨迹文件（CONSENSUS.md D7(a)：上一局旧轨迹必须结构性不可观测）"
        );

        seed_trajectory(&mut rec);
        assert!(rec.trajectory_row_count() > 0, "前提：放一条采样后轨迹表非空");
        assert!(
            ResultFileKind::Trajectory.should_write(&rec),
            "有采样就必须写轨迹文件"
        );
        assert!(
            ResultFileKind::Queue.should_write(&rec),
            "队列恒写：不受轨迹行数影响"
        );
    }

    /// 撞名让位分支的**确定性**复现（`two_calls_...` 只在真撞上毫秒时才走到这条分支 ⇒ 概率性覆盖）。
    ///
    /// 做法：把基准毫秒 `base` 注入进来，先在 `base` 与 `base+1` 各放一个同名文件，再问一次
    /// —— 必须跳过这两个、给出 `base+2`。第二次调用同一个函数再问 ⇒ `base+3`（说明它只看磁盘、
    /// 不看内存里的调用次数）。
    ///
    /// 可失败性：去掉 `exists()` 判断（总回 `base`）⇒ 两条断言都红；把 `+1` 步进写成 `+0`
    /// （原地重试）⇒ 红；把后缀按 kind 混用 ⇒ 文件名断言红。
    #[test]
    fn name_collision_bumps_the_millisecond_until_free() {
        let tmp = TempDir::new("bump");
        let base: u128 = 1_700_000_000_000; // 固定值 ⇒ 用例完全确定（不依赖当前时钟）
        for bump in 0..2u128 {
            std::fs::write(tmp.path().join(format!("{}{}", base + bump, "-simQueue.csv")), b"x")
                .expect("预置占位文件");
        }

        let first = fresh_file_path_from(tmp.path(), ResultFileKind::Queue, base);
        assert_eq!(
            first.file_name().and_then(|n| n.to_str()),
            Some(format!("{}-simQueue.csv", base + 2).as_str()),
            "已占用的毫秒戳必须逐个让位（连续 2 个被占 ⇒ 取 base+2）"
        );
        std::fs::write(&first, b"x").expect("占住 base+2");

        let second = fresh_file_path_from(tmp.path(), ResultFileKind::Queue, base);
        assert_eq!(
            second.file_name().and_then(|n| n.to_str()),
            Some(format!("{}-simQueue.csv", base + 3).as_str()),
            "让位只看磁盘占用，与调用次数无关"
        );
        // 轨迹后缀不受队列占位影响（两种 kind 的命名空间独立）
        let traj = fresh_file_path_from(tmp.path(), ResultFileKind::Trajectory, base);
        assert_eq!(
            traj.file_name().and_then(|n| n.to_str()),
            Some(format!("{}-simTrajectory.csv", base).as_str()),
            "轨迹文件不受队列文件占用影响"
        );
    }

    /// 生产路径常量逐字（`SimResultUtilsV3.java:870`）。
    ///
    /// 可失败性：改成 `C:/simfiles/` 或加尾随空格 ⇒ 红。
    #[test]
    fn default_result_dir_is_the_hardcoded_windows_path() {
        assert_eq!(DEFAULT_RESULT_DIR, r"C:\simfiles\", "落盘根目录必须逐字照抄原版静态字段");
        assert_eq!(SUCCESS_TEXT, "显示仿真结果成功", "成功串必须逐字");
        assert!(!SUCCESS_TEXT.contains(CRLF), "响应串不得带换行（帧层契约）");
    }

    /// TD-96（票 26 AC1/AC3）：落盘根的两路来源 —— 无覆盖取生产常量，有覆盖逐字采用（批次 144 从
    /// `server.rs` 搬到概念 owner 本文件）。期望值来自**独立**事实：`None` 支取 `spec.md` §4.6 的
    /// 路径字面量（**不**引用 `DEFAULT_RESULT_DIR`，用常量算期望会掩盖「常量本身被改」的变异）；
    /// `Some` 支取本测试自建的临时目录 —— 它不等于 `C:\simfiles\`，故忽略入参就必然红。
    ///
    /// 可失败性：`None` 支改成 `C:/simfiles/` ⇒ 红；`Some` 支忽略入参 ⇒ 红。
    #[test]
    fn resolve_result_dir_uses_override_or_production_default() {
        assert_eq!(
            resolve_result_dir(None),
            PathBuf::from(r"C:\simfiles\"),
            "无 CLI 覆盖时必须落生产常量（不传参的启动行为与今天完全一致）"
        );
        let tmp = TempDir::new("resolve_result_dir");
        assert_eq!(
            resolve_result_dir(Some(tmp.path())),
            tmp.path(),
            "CLI 覆盖必须逐字采用（第三方断言层的并发隔离靠这一支）"
        );
    }
}
