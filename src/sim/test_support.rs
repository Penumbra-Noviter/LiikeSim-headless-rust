//! 仿真内核的**共享测试夹具**（批次 133 / T-133D 自 `sim/tests.rs` 抽出）。
//!
//! 只放「造路网 / 摆车」这类夹具，**不含断言、不含 `#[test]`**：
//! - [`straight_road_t102`]：沿 +x 的合成路（`lanes` 条 3.5 m 车道、限速 30）；
//! - [`straight_net`]：一条直线路 + 一条投放需求源（λ = volume/11 辆每秒）；
//! - [`put_car`]：直接摆一辆取值可控的车（不跑投放，`speed = last_speed = 20.0`）。
//!
//! **为什么是独立 module**：`sim/tests.rs` 是八千行的文本片段，夹具与用例同框；
//! `sim/chain.rs` / `sim/motion.rs` 的站点直测也要用同一套夹具。夹具单列后，
//! 新站点测试直接 `use crate::sim::test_support::*;`，不必把夹具复制进每个文件。
//! `sim::tests` 经 `sim.rs` 的 `mod tests { use super::test_support::*; … }` 维持原调用点。
//!
//! 批次 134 / T-134E 把其余 owner 片段（lane_change / vehicle / demand / routing / zipper /
//! config / capture_points / halt_counter）共用的 17 个夹具从 `sim/tests.rs` 迁入本模块的
//! `fixtures` 子模块（`src/sim/tests/fixtures.rs`，整块搬移）；批次 134 / T-134D 另加
//! `#[cfg(test)] pub(crate)` 字段访问器（见文件末 `impl Simulator`），供 `sim.rs` 之外的
//! 仓内测试模块在字段私有化后读写测试夹具。

use std::collections::{BTreeMap, HashMap};

use super::{EdgeTimeStats, RouteEdge, Simulator, SpawnHold, VehStats, Vehicle, VehicleParams};
use crate::detector::DetectorTable;
use crate::network::{CarInput, Network, Road, VehicleType};
use crate::obstacle::ObstacleTable;
use crate::signal::IntersectionTable;

/// 合成路：沿 +x 的直线，`lanes` 条 3.5 m 车道；`lanes_info` 为空 ⇒ `lane_speed_cap`
/// 走「车道限速缺省 30」的分支（与真实路网 30 m/s 同口径）。
pub(super) fn straight_road_t102(edge: i32, len: f64, lanes: usize) -> Road {
    Road {
        edge,
        length: len,
        lane_num: lanes,
        width: 3.5 * lanes as f64,
        points: vec![(0.0, 0.0), (len, 0.0)],
        lane_widths: vec![3.5; lanes],
        lane_numbers: (1..=lanes as i32).collect(),
        lanes: Vec::new(),
        speed_limit: 30.0,
        name: String::new(),
    }
}

/// 合成路网：一条直线路 + 一条投放需求源（`volume` 辆 / 时段 ⇒ λ = volume/11 辆每秒）。
pub(super) fn straight_net(edge: i32, len: f64, lanes: usize, volume: f64) -> Network {
    let mut net = Network::default();
    net.roads.insert(edge, straight_road_t102(edge, len, lanes));
    net.car_inputs.push(CarInput {
        road_no: edge,
        start_time: 0.0,
        end_time: 10.0,
        volume,
        cino: 0,
        vehicle_types: vec![VehicleType::default()],
    });
    net.end_time = 10.0;
    net.edge_order = vec![edge];
    net
}

/// 直接放一辆取值可控的车（不跑投放）。
pub(super) fn put_car(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64) {
    let v = Vehicle {
        id: id.to_string(),
        edge,
        lane,
        pos,
        conn: None,
        conn_t0: 0.0,
        speed: 20.0,
        accel: 0.0,
        last_speed: 20.0,
        distance: 0.0,
        edge_enter_time: 0.0,
        route: Vec::new(),
        params: VehicleParams::default(),
        change: None,
        left_speed_gain: 0.0,
        left_space_gain: 0.0,
        right_speed_gain: 0.0,
        right_space_gain: 0.0,
        willing: false,
        mandatory: false,
        inject_next_speed: None,
        final_target_lane: None,
        route_map: BTreeMap::new(),
        route_edge: RouteEdge::Unset,
        // 测试用「直接摆车」= **绕过投放路径**，因此**不带**保持期（与 `try_spawn` 的默认
        // `INJECT_SPAWN_HOLD_STEPS` = 4 步不同）：这些用例关心的是摆好之后的动力学。
        spawn_hold: SpawnHold::NaturalSpawn(0),
        ped_stopped_frame_count: 0,
        frozen: false,
    };
    sim.vehicles.insert(id.to_string(), v);
}

/// 测试专用的只读/可变访问器（批次 134 / T-134D，TD-208）。
///
/// 内核字段私有化后，`sim.rs` 之外的同 crate 测试模块（`*_api.rs` / `result.rs` /
/// `queue_stat.rs` / `server.rs`）经这些 `#[cfg(test)] pub(crate)` 方法读写**测试夹具**，
/// 生产路径只能走 `Simulator` 的公开读取器与 `protocol_*` seam。
impl Simulator {
    /// 测试夹具：可写路网（例：`signal_api` 测试重置节点配时）。
    pub(crate) fn test_net_mut(&mut self) -> &mut Network {
        &mut self.net
    }

    /// 测试夹具：在网车辆表可写视图（摆车/改字段）。
    pub(crate) fn test_vehicles_mut(&mut self) -> &mut HashMap<String, Vehicle> {
        &mut self.vehicles
    }

    /// 测试夹具：直接设置整秒时刻（原 `sim.time = t`）。
    pub(crate) fn set_test_time(&mut self, t: f64) {
        self.time = t;
    }

    /// 测试夹具：信号表白读（`signal_api` 测试断言）。
    pub(crate) fn test_signals(&self) -> &IntersectionTable {
        &self.signals
    }

    /// 测试夹具：信号表可写（`signal_api` 测试的 `break_phase_chain_for_test`）。
    pub(crate) fn test_signals_mut(&mut self) -> &mut IntersectionTable {
        &mut self.signals
    }

    /// 测试夹具：采集点表只读（`detector_api` 测试断言）。
    pub(crate) fn test_detector(&self) -> &DetectorTable {
        &self.detector
    }

    /// 测试夹具：采集点表可写（`detector_api` 测试注样）。
    pub(crate) fn test_detector_mut(&mut self) -> &mut DetectorTable {
        &mut self.detector
    }

    /// 测试夹具：障碍物表只读（`obstacle_api` 测试断言）。
    pub(crate) fn test_obstacles(&self) -> &ObstacleTable {
        &self.obstacles
    }

    /// 测试夹具：行人表只读（`people_api` 测试断言）。
    pub(crate) fn test_people(&self) -> &crate::people::PeopleTable {
        &self.people
    }

    /// 测试夹具：10 Hz 边时间序列表可写（`road_api` 测试注样）。
    pub(crate) fn test_edge_time_stats_mut(&mut self) -> &mut BTreeMap<i32, EdgeTimeStats> {
        &mut self.edge_time_stats
    }

    /// 测试夹具：车辆历史统计表只读。
    pub(crate) fn test_veh_stats(&self) -> &BTreeMap<String, VehStats> {
        &self.veh_stats
    }

    /// 测试夹具：车辆历史统计表可写（`vehicle_api` 测试造条目）。
    pub(crate) fn test_veh_stats_mut(&mut self) -> &mut BTreeMap<String, VehStats> {
        &mut self.veh_stats
    }

    /// 测试夹具：本步出发 id 增量表只读。
    pub(crate) fn test_departed_tick(&self) -> &[String] {
        &self.departed_tick
    }

    /// 测试夹具：本步驶出 id 增量表只读。
    pub(crate) fn test_arrived_tick(&self) -> &[String] {
        &self.arrived_tick
    }
}

/// 共享夹具（`src/sim/tests/fixtures.rs` 片段，保留 4 空格缩进的原搬移块）。
mod fixtures {
    include!("tests/fixtures.rs");
}

pub(super) use self::fixtures::*;
