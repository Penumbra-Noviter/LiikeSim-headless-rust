    // ============ T-128A：速度链站点的直接锁定（`src/sim/chain.rs`） ============
    //
    // 批次 128 之前，⓪① ②③⑥⑦ 六站里的大部分只有 `update_vehicles` 的**间接**覆盖；
    // 下面三条直接驱动站点本身，期望值全部手算（不从实现表达式反推）。

    /// ⑦ **`cap_conn_admission`**：`LS_CONN_GAP` 闸门、可达性闸门、连接器尾部闸门与 capped 公式。
    ///
    /// 布置（合成路网：边 1 长 1.0 m → 20 m 连接器 → 边 2 长 100 m）：
    /// - `tail`：连接器上进度 1.0 m 的车（`conn_tail_progress = 1.0`）；
    /// - `v`：边 1 lane 1 上 `pos = 0.75` ⇒ `remaining = 1.0 − 0.75 = 0.25 m`。
    ///
    /// 四个判据（手算，可从源码字面复核）：
    /// 1. `conn_entry_clear = 0`（默认关，`LS_CONN_GAP` 未设）⇒ `None`，`conn_blocked` 不增；
    /// 2. `= 5.0`、`cur = 0.2` ⇒ `remaining 0.25 > cur·dt 0.02` ⇒ 够不到连接器 ⇒ `None`；
    /// 3. `= 5.0`、`cur = 3.0` ⇒ `capped = (0.25 − 0.05)/0.1 = 2.0`（手算）⇒ `Some(2.0)`，
    ///    `conn_blocked += 1`；`2.0 ≥ 0.1` ⇒ `conn_adm_sub_tenth` 不增；
    /// 4. 尾部车进度改到 5.5（≥ 5.0）⇒ 准入已放开 ⇒ `None`。
    #[test]
    fn chain_cap_conn_admission_gates_on_entry_clear_reach_and_connector_tail() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 1.0, 1));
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
        // 连接器上进度 1.0 的尾部车（pos = 进度 − len = 1.0 − 20.0）
        put_car(&mut sim, "tail", 2, 1, 1.0 - 20.0);
        sim.vehicles.get_mut("tail").expect("车在网").conn = Some(Conn {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            len: 20.0,
        });
        put_car(&mut sim, "v", 1, 1, 0.75);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];

        let road: Road = sim.net.roads.get(&1).expect("路 1").clone();
        let params = sim.vehicles.get("v").expect("车在网").params;
        let mut stats = SimStats::default();
        let call = |sim: &Simulator, stats: &mut SimStats, cur: f64| -> Option<f64> {
            let v = sim.vehicles.get("v").expect("车在网");
            // T-128F：`conn_tail_progress` 走 `LaneIndex` 的连接器占位 ⇒ 每次按当前车表重建索引
            // （判据 4 会改尾部车位置；旧实现每次全表扫描，天然看到最新位置）。
            let index = sim.build_lane_index();
            let ctx = SpeedChainCtx {
                id: "v",
                v,
                road: &road,
                params: &params,
                cap: 30.0,
                own_leader: None,
                zip: None,
                lc_yield: None,
                index: &index,
            };
            sim.cap_conn_admission(&ctx, cur, stats)
        };

        // 判据 1：默认关（conn_entry_clear == 0.0）⇒ 本站恒不生效
        assert_eq!(call(&sim, &mut stats, 3.0), None, "conn_entry_clear=0 ⇒ 整站不生效");
        assert_eq!(stats.conn_blocked, 0, "关站时不得记账");

        // 判据 2：够不到连接器（remaining 0.25 > cur·dt = 0.02）⇒ 不干预
        sim.cfg.conn_entry_clear = 5.0;
        assert_eq!(call(&sim, &mut stats, 0.2), None, "够不到连接器 ⇒ 本站不生效");
        assert_eq!(stats.conn_blocked, 0);

        // 判据 3：可达且尾部未拉开 ⇒ 压到「刚好走到连接器前 0.05 m」
        assert_eq!(
            call(&sim, &mut stats, 3.0),
            Some(2.0),
            "capped = (0.25 − 0.05)/dt = 2.0（手算）"
        );
        assert_eq!(stats.conn_blocked, 1, "capped < cur ⇒ 记一笔");
        assert_eq!(stats.conn_adm_sub_tenth, 0, "2.0 ≥ 0.1 ⇒ 不是停驶诊断");

        // 判据 4：尾部车进度 5.5 ≥ 阈值 5.0 ⇒ 准入放开
        sim.vehicles.get_mut("tail").expect("车在网").pos = 5.5 - 20.0;
        assert_eq!(call(&sim, &mut stats, 3.0), None, "tail 5.5 ≥ 5.0 ⇒ 不阻塞");
        assert_eq!(stats.conn_blocked, 1, "放开后不再记账");
    }

    /// ③ **`cap_lc_yield`**：返回上限本身，且只在 `cap < cur − 1e-9` 时记 `lc_yield` 一笔。
    ///
    /// 期望值：表值原样返回（`Some(cap)`）；记账判据的边界取 `cur = 5.0`：
    /// `2.0 < 5.0 − 1e-9` ⇒ 记；`5.0`（等于 cur）⇒ 不记；`5.0 − 5e-10`（差 < 1e-9）⇒ 不记。
    #[test]
    fn chain_cap_lc_yield_returns_cap_and_counts_only_when_binding() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let road: Road = sim.net.roads.get(&1).expect("路 1").clone();
        let params = sim.vehicles.get("v").expect("车在网").params;
        let index = sim.build_lane_index();
        let mut stats = SimStats::default();
        let call = |sim: &Simulator, stats: &mut SimStats, cap: Option<f64>, cur: f64| -> Option<f64> {
            let v = sim.vehicles.get("v").expect("车在网");
            let ctx = SpeedChainCtx {
                id: "v",
                v,
                road: &road,
                params: &params,
                cap: 30.0,
                own_leader: None,
                zip: None,
                lc_yield: cap,
                index: &index,
            };
            sim.cap_lc_yield(&ctx, cur, stats)
        };

        assert_eq!(call(&sim, &mut stats, None, 5.0), None, "表里没有本车 ⇒ 不设上限");
        assert_eq!(stats.lc_yield, 0, "无上限时不记账");

        assert_eq!(call(&sim, &mut stats, Some(2.0), 5.0), Some(2.0), "上限原样返回");
        assert_eq!(stats.lc_yield, 1, "2.0 < 5.0 − 1e-9 ⇒ 绑定，记一笔");

        assert_eq!(call(&sim, &mut stats, Some(5.0), 5.0), Some(5.0), "等于 cur 仍返回上限");
        assert_eq!(stats.lc_yield, 1, "cap == cur ⇒ 不压速度 ⇒ 不记");

        let near = 5.0 - 5e-10;
        assert_eq!(call(&sim, &mut stats, Some(near), 5.0), Some(near), "差在 1e-9 内仍返回上限");
        assert_eq!(stats.lc_yield, 1, "差值 < 1e-9 ⇒ 不记");
    }

    /// ① **`cap_lookahead`**：跨连接器前车只在「开启 + 无本车道前车 + 不在连接器相位」时生效。
    ///
    /// 布置（边 1 长 1.0 m → 20 m 连接器 → 边 2 长 100 m，`v` 在边 1 起点、下一跳边 2）：
    /// - `ahead` 在边 2 lane 1 的 `pos = 10.0`，`v` 的 `route = [2]` ⇒ 前视缺口手算 =
    ///   `(1.0 − 0.0) + 20.0 + 10.0 − 0.5·(5 + 5) = 26.0 m` ⇒ 跟驰速度为正、记 `lookahead_lead` 一笔；
    /// - `enable_lookahead = false`（`LS_NO_LOOKAHEAD=1`）⇒ `None` 且不记账；
    /// - 本车已有前车（`own_leader` 非 `None`）⇒ 本站不生效（不重复约束）。
    ///
    /// **可失败性**：把站内三条闸门的任一条去掉（如忽略 `enable_lookahead`）⇒ ② 变红；
    /// 把 `lookahead_leader` 的调用换成恒 `None`（如漏传 `to_edge`）⇒ ① 的 `expect` 变红。
    #[test]
    fn chain_cap_lookahead_reads_downstream_lane_only_when_enabled() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 1.0, 1));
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
        put_car(&mut sim, "v", 1, 1, 0.0);
        put_car(&mut sim, "ahead", 2, 1, 10.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];

        let road: Road = sim.net.roads.get(&1).expect("路 1").clone();
        let params = sim.vehicles.get("v").expect("车在网").params;
        let index = sim.build_lane_index();
        let mut stats = SimStats::default();
        let call = |sim: &Simulator,
                    stats: &mut SimStats,
                    own_leader: Option<(f64, f64, f64)>|
         -> Option<f64> {
            let v = sim.vehicles.get("v").expect("车在网");
            let ctx = SpeedChainCtx {
                id: "v",
                v,
                road: &road,
                params: &params,
                cap: 30.0,
                own_leader,
                zip: None,
                lc_yield: None,
                index: &index,
            };
            sim.cap_lookahead(&ctx, stats)
        };

        // ① 默认开：找到下游前车（缺口 26 m）⇒ 正的前视速度 + 记一笔
        let out = call(&sim, &mut stats, None).expect("默认开 ⇒ 应找到跨连接器前车");
        assert!(out.is_finite() && out > 0.0, "前视跟驰速度必须有限且为正，实际 {out}");
        assert_eq!(stats.lookahead_lead, 1, "找到跨连接器前车 ⇒ 记一笔");

        // ② 关闭前视 ⇒ 整站不生效、不记账
        sim.cfg.enable_lookahead = false;
        assert_eq!(call(&sim, &mut stats, None), None, "enable_lookahead=false ⇒ 不生效");
        assert_eq!(stats.lookahead_lead, 1, "关闭后不得再记账");
        sim.cfg.enable_lookahead = true;

        // ③ 本车道已有前车 ⇒ 前视退出（避免与 ⓪ 站重复约束）
        assert_eq!(
            call(&sim, &mut stats, Some((50.0, 20.0, 4.0))),
            None,
            "own_leader 已有值 ⇒ 本站不生效"
        );
        assert_eq!(stats.lookahead_lead, 1, "未走到记账分支");
    }

    /// **调用点锁定**：`update_vehicles` 的编排必须真的把 ⑦ 站接进链里。
    ///
    /// 布置与 `chain_cap_conn_admission_…` 同（边 1 长 1.0 m → 20 m 连接器 → 边 2，`v` 在
    /// `pos = 0.75` ⇒ `remaining = 0.25 m`，`tail` 在连接器上进度 1.0），但**走 `step()`**
    /// 从 `update_vehicles` 进链，看可观测速度：
    /// - 关闭前视（`enable_lookahead = false`）——否则连接器内的 `tail` 会经 ① 站成为前视前车；
    /// - `conn_entry_clear = 5.0`：⓪ 自由流（20 + 7·0.1 = 20.7）被 ⑦ 压到
    ///   `(0.25 − 0.05)/0.1 = 2.0`（手算）⇒ 一步后 `speed == 2.0`；
    /// - `conn_entry_clear = 0`（默认关，对照组）：⑦ 不生效 ⇒ 一步后 `speed = 20.7`（> 2.0）。
    ///
    /// **可失败性**：删掉 `evaluate_speed_chain` 里 `cap_conn_admission` 那一站的调用 ⇒
    /// 开组速度变回 20.7 ⇒ 第一条断言红。
    #[test]
    fn chain_call_from_update_vehicles_applies_conn_admission_cap() {
        let build = |conn_entry_clear: f64| -> Simulator {
            let mut net = Network::default();
            net.roads.insert(1, straight_road_t102(1, 1.0, 1));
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
            sim.cfg.enable_lookahead = false;
            sim.cfg.conn_entry_clear = conn_entry_clear;
            put_car(&mut sim, "tail", 2, 1, 1.0 - 20.0);
            sim.vehicles.get_mut("tail").expect("车在网").conn = Some(Conn {
                from_edge: 1,
                from_lane: 1,
                to_edge: 2,
                to_lane: 1,
                len: 20.0,
            });
            put_car(&mut sim, "v", 1, 1, 0.75);
            sim.vehicles.get_mut("v").expect("车在网").route = vec![2];
            sim
        };

        let mut on = build(5.0);
        on.step();
        assert_eq!(
            on.vehicles.get("v").expect("车在网").speed,
            2.0,
            "⑦ 准入把自由流 20.7 压到 (0.25 − 0.05)/0.1 = 2.0（手算）"
        );

        let mut off = build(0.0);
        off.step();
        assert_eq!(
            off.vehicles.get("v").expect("车在网").speed,
            20.7,
            "默认关 ⇒ ⑦ 不生效（自由流一步 = 20 + 7·0.1 = 20.7，手算）"
        );
    }
