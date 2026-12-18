    // ============ T-128B：运动转移（`src/sim/motion.rs` 的 `apply_motion`） ============
    //
    // 三条直接驱动位移循环的测试（期望值全部手算）：路段相位内推（含 `accel` / `distance`）、
    // 跨节点进连接器相位、一步落地 / 驶出移除。

    /// **路段相位内推**：`pos += d`、`speed` 取下一步速度、`last_speed` 留旧值、`accel` 反算、`distance` 累加。
    ///
    /// 布置：`v` 在边 1（长 300 m）`pos = 10.0`、`speed = last_speed = 20.0`、`distance = 0.0`；
    /// 传入 `next_speed = Some(5.0)`、`dt = 0.1` ⇒ `d = 0.5`（手算）。
    /// - `pos = 10.0 + 0.5 = 10.5`；
    /// - `accel = (5.0 − 20.0)/0.1 = −150.0`（手算：旧 `speed` 先落回 `last_speed` 再算差）；
    /// - `distance = 0.5`；`conn` 仍 `None`。
    ///
    /// **可失败性**：把 `veh.accel = (speed − veh.last_speed)/self.dt` 改成
    /// `(speed − speed)/dt`（恒 0）⇒ 断言红；把 `veh.pos += d` 删掉 ⇒ 位置断言红。
    #[test]
    fn motion_road_phase_advance_sets_speed_accel_distance_and_position() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let ids = vec!["v".to_string()];
        let next_speed = vec![Some(5.0)];
        sim.apply_motion(&ids, &next_speed);

        let v = sim.vehicles.get("v").expect("车在网");
        assert_eq!(v.pos, 10.5, "pos += d = 0.5（手算）");
        assert_eq!(v.speed, 5.0, "speed 取本步下一步速度");
        assert_eq!(v.last_speed, 20.0, "last_speed 记得是步前速度");
        assert!(
            (v.accel - (-150.0)).abs() < 1e-9,
            "(5.0 − 20.0)/0.1 = −150.0（手算），实际 {}",
            v.accel
        );
        assert_eq!(v.distance, 0.5, "distance += d（手算 0.5）");
        assert!(v.conn.is_none(), "路段相位内推不进连接器");
    }

    /// **跨节点进连接器相位**：`d > remaining` 且没走完连接器 ⇒ 挂 `conn`、落到下游边、
    /// `pos = d − remaining − conn_len`（负里程），且**不**写 `edgeEntranceTime`（那是落地才写）。
    ///
    /// 布置：边 1 长 10.0 m（→ 20 m 连接器 → 边 2），`v` 在 `pos = 9.8`（`remaining = 0.2`）、
    /// `route = [2]`、`next_speed = Some(5.0)`、`dt = 0.1` ⇒ `d = 0.5`。
    /// 手算：`progress = 0.5 − 0.2 = 0.3 < 20` ⇒ `pos = 0.3 − 20 = −19.7`；
    /// `edge = 2`、`lane = 1`、`conn = Some(from 1/1, to 2/1, len 20)`、`route` 剥掉首项 ⇒ 空。
    #[test]
    fn motion_cross_node_enters_connector_phase_with_negative_position() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 10.0, 1));
        net.roads.insert(2, straight_road_t102(2, 100.0, 1));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 0,
            speed: 10.0,
            length: 20.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 9.8);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];

        let ids = vec!["v".to_string()];
        let next_speed = vec![Some(5.0)];
        sim.apply_motion(&ids, &next_speed);

        let v = sim.vehicles.get("v").expect("车在网");
        let conn = v.conn.expect("跨节点后挂连接器相位");
        assert_eq!((conn.from_edge, conn.from_lane), (1, 1));
        assert_eq!((conn.to_edge, conn.to_lane), (2, 1));
        assert_eq!(conn.len, 20.0);
        assert_eq!((v.edge, v.lane), (2, 1), "落到下游边/车道");
        assert!(
            (v.pos - (-19.7)).abs() < 1e-9,
            "pos = d − remaining − conn_len = 0.5 − 0.2 − 20 = −19.7（手算），实际 {}",
            v.pos
        );
        assert!(v.route.is_empty(), "跨节点剥掉已走完的首项");
        assert!(
            sim.veh_stats
                .get("v")
                .and_then(|s| s.edges.get(&2))
                .and_then(|e| e.entrance_t)
                .is_none(),
            "未落地 ⇒ 不写新边 edgeEntranceTime"
        );
    }

    /// **一步走完连接器（落地）与驶出移除**：
    /// - 落地组：`v` 在边 1 `pos = 9.9`、速度 300（`dt = 0.1` ⇒ `d = 30`），
    ///   手算 `progress = 30 − 0.1 = 29.9 ≥ 20`（连接器长）⇒ `edge = 2`、`conn = None`、
    ///   `pos = 29.9 − 20 = 9.9`，并写 `edgeEntranceTime`（`edge == 2` 有 `entrance_t`）；
    /// - 驶出组：同一路段但**无连接器** ⇒ 进 `arrived_tick` 并从 `vehicles` 移除。
    #[test]
    fn motion_one_step_landing_sets_entrance_time_and_exit_removes_vehicle() {
        // 落地组
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 10.0, 1));
        net.roads.insert(2, straight_road_t102(2, 100.0, 1));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 0,
            speed: 10.0,
            length: 20.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 9.9);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];
        let ids = vec!["v".to_string()];
        sim.apply_motion(&ids, &[Some(300.0)]);

        let v = sim.vehicles.get("v").expect("车在网");
        assert_eq!((v.edge, v.lane), (2, 1), "一步走完连接器 ⇒ 直接落新边");
        assert!(v.conn.is_none(), "落到下游车道 ⇒ 已脱离连接器相位");
        assert!(
            (v.pos - 9.9).abs() < 1e-9,
            "pos = d − remaining − conn_len = 30 − 0.1 − 20 = 9.9（手算），实际 {}",
            v.pos
        );
        assert!(
            sim.veh_stats
                .get("v")
                .and_then(|s| s.edges.get(&2))
                .and_then(|e| e.entrance_t)
                .is_some(),
            "落地即写新边 edgeEntranceTime（原版 setEdgeEntranceTime 同点）"
        );

        // 驶出组：无连接器 ⇒ 本步驶离并移除
        let mut sim2 = Simulator::new(straight_net(1, 10.0, 1, 0.0), 0.1);
        put_car(&mut sim2, "out", 1, 1, 9.9);
        sim2.apply_motion(&["out".to_string()], &[Some(5.0)]);
        assert!(sim2.vehicles.get("out").is_none(), "无下一跳且走到末端的车本步移除");
        assert_eq!(sim2.arrived_tick, vec!["out".to_string()], "驶离车进 arrived_tick");
    }
