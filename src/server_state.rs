//! 服务端共享状态：仿真内核 + 结果记账观察者 + 结果文件落盘目录。
//!
//! 本模块只持有共享状态与构造期注入，不承载协议语义（语义在 `protocol.rs` /
//! `legacy_api.rs` 与各 `*_api.rs`，传输在 `server.rs`）。

use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use crate::result::ResultRecorder;
use crate::sim::Simulator;

/// 服务端共享状态（`Arc` 只为跨连接共享，语义上是**单实例**）。
pub(crate) type SharedState = Arc<ServerState>;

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
    pub(crate) sim: Mutex<Simulator>,
    /// 结果记账的只读观察者（每步无条件入账；入账调用点在 T-801-04/05 接线）。
    pub(crate) recorder: Mutex<ResultRecorder>,
    /// 结果文件落盘目录（构造期决定，见类型文档）。
    pub(crate) result_dir: PathBuf,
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
