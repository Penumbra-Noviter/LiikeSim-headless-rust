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

use std::collections::BTreeMap;

use super::{RouteEdge, Simulator, SpawnHold, Vehicle, VehicleParams};
use crate::network::{CarInput, Network, Road, VehicleType};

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
