//! 服务端共享状态：仿真内核 + 结果记账观察者 + 结果文件落盘目录。
//!
//! 本模块只持有共享状态与构造期注入，不承载协议语义（语义在 `protocol.rs` /
//! `legacy_api.rs` 与各 `*_api.rs`，传输在 `server.rs`）。

use std::path::{Path, PathBuf};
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
    /// 仿真内核。单锁形态不变（既有命令全走这一把锁）；锁只经本模块方法获取。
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

    /// 作用域访问仿真内核（所有实体族/legacy 读写的统一入口）。
    ///
    /// 锁守卫只在本方法内存在，调用方拿不到 `MutexGuard`，无法带着锁跨层再取
    /// recorder 锁 ⇒ 跨锁顺序由本模块集中持有。
    pub(crate) fn with_sim<R>(&self, f: impl FnOnce(&mut Simulator) -> R) -> R {
        let mut sim = self.sim.lock().unwrap();
        f(&mut sim)
    }

    /// 作用域访问结果记账器（结果族命令的统一入口）。
    pub(crate) fn with_recorder<R>(&self, f: impl FnOnce(&mut ResultRecorder) -> R) -> R {
        let mut recorder = self.recorder.lock().unwrap();
        f(&mut recorder)
    }

    /// 作用域访问结果记账器 + 落盘目录（结果族 dispatch 的统一入口）。
    pub(crate) fn with_recorder_dir<R>(
        &self,
        f: impl FnOnce(&mut ResultRecorder, &Path) -> R,
    ) -> R {
        let mut recorder = self.recorder.lock().unwrap();
        f(&mut recorder, &self.result_dir)
    }

    /// 回合复位：清空仿真内核与结果记账（`start` / `simulationRestart` 唯一实现）。
    ///
    /// 两把锁不嵌套持有：先取 sim 复位并释放，再取 recorder 清空。
    pub(crate) fn reset_round(&self) {
        self.with_sim(|sim| sim.reset());
        self.with_recorder(|rec| rec.clear());
    }

    /// 推进一步并记账（`simulationStep` 唯一实现）。
    ///
    /// 锁序固定 **sim → recorder**：持有 sim 守卫期间取 recorder 记一步只读样本，
    /// 与 [`Self::reset_round`] 及两个 scoped access 一起保证本模块再无第二处跨锁顺序。
    pub(crate) fn step_and_record(&self) {
        let mut sim = self.sim.lock().unwrap();
        sim.step();
        self.recorder.lock().unwrap().record_step(&sim);
    }

    /// 仅测试：夹具需要持有守卫跨断言断言内部字段；生产代码不可用。
    #[cfg(test)]
    pub(crate) fn test_sim(&self) -> std::sync::MutexGuard<'_, Simulator> {
        self.sim.lock().unwrap()
    }

    /// 仅测试：夹具直接检查记账器内容；生产代码不可用。
    #[cfg(test)]
    pub(crate) fn test_recorder(&self) -> std::sync::MutexGuard<'_, ResultRecorder> {
        self.recorder.lock().unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use crate::result::TrajectorySample;

    #[test]
    fn reset_round_clears_sim_and_recorder() {
        let state = ServerState::new(Simulator::new(Network::default(), 0.1), "tmp");
        state.with_sim(|sim| sim.step());
        assert!(state.with_sim(|sim| sim.current_time()) > 0.0);
        state.with_recorder(|r| {
            r.push_trajectory(
                "v1",
                TrajectorySample {
                    sim_time: 0.1,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    radian: 0.0,
                    speed: 0.0,
                },
            )
        });
        assert_eq!(state.with_recorder(|r| r.trajectory_row_count()), 1);

        state.reset_round();
        assert_eq!(state.with_sim(|sim| sim.current_time()), 0.0);
        assert_eq!(state.with_recorder(|r| r.trajectory_row_count()), 0);
    }

    #[test]
    fn step_and_record_advances_sim_once() {
        let state = ServerState::new(Simulator::new(Network::default(), 0.1), "tmp");
        state.step_and_record();
        let t = state.with_sim(|sim| sim.current_time());
        assert!((t - 0.1).abs() < 1e-9, "一步后时刻应为 0.1，实得 {t}");
    }
}
