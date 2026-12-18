    use super::*;
    use std::collections::HashMap;
    use crate::network::{CarInput, ConnKind, Connector, LaneInfo, Network, Road, VehicleType};
    use crate::sim::{SimConfig, Simulator};

    /// 带 `LaneInfo` 的合成路（`lane_change_decisions` 要求 `road.lane(no)` 存在）。
    pub(crate) fn lc_road(edge: i32, len: f64, lanes: usize) -> Road {
        let mut r = straight_road_t102(edge, len, lanes);
        r.lanes = (1..=lanes as i32)
            .map(|no| LaneInfo {
                no,
                width: 3.5,
                speed: 30.0,
                acceleration: false,
                solid_left: Vec::new(),
                solid_right: Vec::new(),
                // 换道判定不读节点号（只读实线区间与车道号）。
                node_id: 0,
            })
            .collect();
        r
    }

    /// 三车道直路网（无连接器、无需求源）：车的 `route` 为空 ⇒ 没有「强制换出」背景，
    /// 换道只可能来自目标车道钩子。
    pub(crate) fn three_lane_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 1000.0, 3));
        net.edge_order = vec![1];
        net
    }

    /// 两车道 + 只有 lane1 能直达下一路段 ⇒ lane2 上的车天然 `mandatory`。
    pub(crate) fn mandatory_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 1000.0, 2));
        net.roads.insert(2, lc_road(2, 1000.0, 2));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 10.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        let mut sim_net = net.clone();
        sim_net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        sim_net
    }

    /// 把「开关名 → 值」表变成 `SimConfig`（注入 lookup，**不碰进程环境**）。
    ///
    /// `settings` 里 `None` ⇒ 该开关按「未设」处理（lookup 不回答它）。
    pub(crate) fn config_with(settings: &[(&str, Option<&str>)]) -> SimConfig {
        let map: HashMap<&str, &str> =
            settings.iter().filter_map(|(n, v)| v.map(|v| (*n, v))).collect();
        SimConfig::from_lookup(|name| map.get(name).map(|v| v.to_string()))
    }

    /// 用注入的开关取值构造一个 `Simulator`（空路网足够：开关全在 `new_with_config` 里赋值）。
    ///
    /// 与原「写进程环境再还原」做法的关键差别：**进程环境一次都不写**。原实现靠
    /// 「设 → 构造 → 立刻还原」把污染窗口压到「一次构造函数执行期」，但另外 121 个测试
    /// 不持那把锁、随时可能落进窗口 —— 这正是并行跑全量时约 10% 假红的根因。
    /// 现在配置是普通值对象，构造完即丢，跨测试没有任何共享状态可踩。
    pub(crate) fn sim_with_config(settings: &[(&str, Option<&str>)]) -> Simulator {
        Simulator::new_with_config(Network::default(), 0.1, &config_with(settings))
    }

    /// 带「有车加速车道」的逃逸夹具：lane2 放被测车，lane3（加速车道）放一辆车。
    pub(crate) fn escape_net() -> Network {
        let mut net = Network::default();
        let mut road = lc_road(1, 2000.0, 3);
        // lane3 = 加速车道（源码 `isAcceleration()`）
        road.lanes[2].acceleration = true;
        net.roads.insert(1, road);
        net.edge_order = vec![1];
        net
    }

    /// 逃逸场景的最小就绪态：lane2 一辆车（跑够 `LC_TRAVEL_START_CHANGE` 才决策），
    /// lane3 一辆车占用加速车道（触发逃逸规则），目标 lane1 保持空。
    pub(crate) fn escape_sim(accel_escape: bool) -> Simulator {
        let mut sim = Simulator::new(escape_net(), 0.1);
        sim.cfg.lc_accel_escape = accel_escape;
        put_car(&mut sim, "ego", 1, 2, 300.0);
        put_car(&mut sim, "accel", 1, 3, 800.0);
        sim
    }

    /// 合流点合成路网：两条进口车道（edge1 lane1 / edge2 lane1）经同一节点汇入 edge3 lane1。
    ///
    /// 这三条连接器的 `(node_id, to_edge, to_lane)` 相同而 `(from_edge, from_lane)` 不同 ⇒
    /// `build_merge_points` 判定出**一个**合流点，`approaches = [(1,1), (2,1)]`。
    pub(crate) fn zipper_net() -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3] {
            net.roads.insert(edge, lc_road(edge, 300.0, 1));
        }
        for from_edge in [1, 2] {
            net.connectors.push(Connector {
                from_edge,
                from_lane: 1,
                to_edge: 3,
                to_lane: 1,
                node_id: 7,
                speed: 20.0,
                length: 10.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2, 3];
        net
    }

    /// 给车设一条「接下来去 edge3」的路径（`zipper_constraints` 用 `next_hop` 判断去向）。
    pub(crate) fn route_to_3(sim: &mut Simulator, id: &str) {
        sim.vehicles.get_mut(id).expect("车在网").route = vec![3];
    }

    /// 给车设一条「接下来去 edge4」的路径（本路网合流点的目标路段）。
    pub(crate) fn route_to_4(sim: &mut Simulator, id: &str) {
        sim.vehicles.get_mut(id).expect("车在网").route = vec![4];
    }

    /// 本票的合流绑定场景：`beta` 已停稳（速度 0、计时器到 10 帧的静默区），`alpha` 是它的
    /// 合流虚拟前车，速度由 `partner_speed` 给定。
    pub(crate) fn zip_release_scenario(settings: &[(&str, Option<&str>)], partner_speed: f64) -> Simulator {
        let mut sim = Simulator::new_with_config(zipper_net(), 0.1, &config_with(settings));
        put_car(&mut sim, "alpha", 2, 1, 290.0);
        put_car(&mut sim, "beta", 1, 1, 290.0);
        route_to_3(&mut sim, "alpha");
        route_to_3(&mut sim, "beta");
        sim.vehicles.get_mut("alpha").unwrap().speed = partner_speed;
        let me = sim.vehicles.get_mut("beta").unwrap();
        me.speed = 0.0;
        // 「已连续停驶 10 帧」——复用原版 `PedestrianYieldAdvisorImpl` 的计时器计数，
        // 不新增逐车字段。合流站读到的是**上一帧结算后**的值（计时器在速度链之后结算）。
        me.ped_stopped_frame_count = 10;
        sim
    }

    /// 合流 + 信号合成路网：两条进口（edge1 / edge2 的 lane1）经**同一节点 1** 汇入 edge3 lane1。
    ///
    /// 与 [`zipper_net`] 的唯一差别：两条连接器带**灯位号**（1 / 2）且节点 1 有配时。
    /// `states` 是两字符灯色串：第 1 个字符 = 灯位 1（edge1 进口），第 2 个 = 灯位 2（edge2 进口）
    /// —— 字符位 = `link_index − 1`（共识 §4.3），故 `"GR"` = edge1 进口绿、edge2 进口红。
    ///
    /// 相位 2 的灯色与本组断言无关：本组测试都不 `step()`，`now_phase` 恒 = `min(phases)` = 1。
    pub(crate) fn zipper_gated_net(states: &str) -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3] {
            net.roads.insert(edge, lc_road(edge, 300.0, 1));
        }
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        for (from_edge, link_index) in [(1, 1), (2, 2)] {
            net.connectors.push(Connector {
                from_edge,
                from_lane: 1,
                to_edge: 3,
                to_lane: 1,
                node_id: 1,
                speed: 20.0,
                length: 10.0,
                link_index,
                kind: ConnKind::Connection,
            });
        }
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.to_string(),
                next_phase: 2,
                duration: 20,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: "RR".to_string(),
                next_phase: 1,
                duration: 20,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2, 3];
        net
    }

    /// 本路网的**连接器构型**（逐字取自 `runs/highM_decoded.xml`，与
    /// `network.rs::HIGHM_SIGNAL_FACTS` 同一份事实）：
    ///
    /// * 节点 1：`5-1→2-3`（灯位 1）、`1-1→2-1`（灯位 2）、`1-2→2-2`（灯位 3）
    /// * 节点 2：`3-1→4-1`（灯位 1）、`3-2→4-2`（灯位 2）、`3-3→4-2`（灯位 3）
    /// * `rdConnector`：`2-{1,2,3}→3-{1,2,3}`（灯位 1/2/3，**无信控**）
    ///
    /// 唯一的合流点是节点 2 汇入 `4-2`（`approaches = [(3,2), (3,3)]`）；四条 `<signalTiming>`
    /// 全是 `GGG` ⇒ 本路网的合流组全绿。
    ///
    /// `gated` = `false` 时把带灯位连接器的 `link_index` 清 0（= 本票之前的 `zipper_net` 形态，
    /// `light_of` 恒 `None`）；= `true` 时保留真实灯位号。两者相减用来证明「过滤在默认路网不可观测」。
    pub(crate) fn highm_topology_net(gated: bool) -> Network {
        let mut net = Network::default();
        for edge in [1, 2, 3, 4, 5] {
            net.roads.insert(edge, lc_road(edge, 300.0, 3));
        }
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.nodes.insert(2, crate::network::Node { num: 2, tl: 1, node_type: "priority".into() });
        // (node, from_edge, from_lane, to_edge, to_lane, link_index, kind)
        let specs: [(i32, i32, i32, i32, i32, i32, ConnKind); 9] = [
            (2, 3, 1, 4, 1, 1, ConnKind::Connection),
            (2, 3, 2, 4, 2, 2, ConnKind::Connection),
            (2, 3, 3, 4, 2, 3, ConnKind::Connection),
            (1, 5, 1, 2, 3, 1, ConnKind::Connection),
            (1, 1, 1, 2, 1, 2, ConnKind::Connection),
            (1, 1, 2, 2, 2, 3, ConnKind::Connection),
            (2, 2, 1, 3, 1, 1, ConnKind::RdConnector),
            (2, 2, 2, 3, 2, 2, ConnKind::RdConnector),
            (2, 2, 3, 3, 3, 3, ConnKind::RdConnector),
        ];
        for (node_id, from_edge, from_lane, to_edge, to_lane, link_index, kind) in specs {
            net.connectors.push(Connector {
                from_edge,
                from_lane,
                to_edge,
                to_lane,
                node_id,
                speed: 30.0,
                length: 30.0,
                link_index: if gated || kind == ConnKind::RdConnector { link_index } else { 0 },
                kind,
            });
        }
        for node_id in [1, 2] {
            for (phase_no, next_phase) in [(1, 2), (2, 1)] {
                net.signal_phases.push(crate::network::SignalPhase {
                    node_id,
                    phase_no,
                    phase_name: "东西".to_string(),
                    phase_state: "GGG".to_string(),
                    next_phase,
                    duration: 20,
                    offset: 0,
                });
            }
        }
        net.edge_order = vec![1, 2, 3, 4, 5];
        net
    }

    /// 单路段 + 采集点表；`points` 为 `(dc_no, road_no, lane_no, location)`。
    ///
    /// `volume = 0.0` ⇒ 无自然投放，路上只有测试自己摆的车（票面要求「路上只放一辆车」
    /// —— 有前车时跟驰会压速度，`d` 达不到构型要求 ⇒ 判据退化成恒绿）。
    pub(crate) fn net_with_points(len: f64, lanes: usize, points: &[(i32, i32, i32, f64)]) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, len, lanes));
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net.edge_order = vec![1];
        net.capture_points = points
            .iter()
            .map(|&(dc_no, road_no, lane_no, location)| {
                crate::network::capture_point(dc_no, road_no, lane_no, location)
            })
            .collect();
        net
    }

    /// 步进一次，并把该车**本步**速度注入为 `speed` ⇒ `next_speed == speed` 精确成立
    /// ⇒ 位移 `d = speed × dt` 可手算。
    ///
    /// 为什么不用「自由流自然加速」：`put_car` 只写 `v.speed`，而位移读的是本步算出的
    /// `next_speed`（票面「已知陷阱 1」）；注入是内核既有机制（`setSingleVehicleSpeed`
    /// 的落点，`update_vehicles` 里直接 `next_speed.insert(inject)`），
    /// 使 `d` 成为确定值，构型算式才写得住。
    pub(crate) fn step_with_speed(sim: &mut Simulator, id: &str, speed: f64) {
        if let Some(v) = sim.vehicles.get_mut(id) {
            v.inject_next_speed = Some(speed);
        }
        sim.step();
    }

    /// 加一条连接器（边 → 边，单车道直达）。
    pub(crate) fn link(net: &mut Network, from: i32, to: i32, len: f64) {
        net.connectors.push(Connector {
            from_edge: from,
            from_lane: 1,
            to_edge: to,
            to_lane: 1,
            node_id: from,
            speed: 20.0,
            length: len,
            link_index: 0,
            kind: ConnKind::Connection,
        });
    }

    /// 跑到路网里出现第一辆车，返回它的 id（赶不上就 panic：说明 fixture 造错了）。
    pub(crate) fn run_until_vehicle(sim: &mut Simulator, max_steps: usize) -> String {
        for _ in 0..max_steps {
            sim.step();
            let mut ids: Vec<String> = sim.vehicles.keys().cloned().collect();
            ids.sort();
            if let Some(id) = ids.first() {
                return id.clone();
            }
        }
        panic!("{max_steps} 步内没有车被投放");
    }

