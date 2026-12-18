    /// 验收 5：`route_between` 取**最少跳**；同跳数取边号最小的中间边；两次调用结果相同。
    #[test]
    fn route_between_prefers_fewest_hops_and_is_deterministic() {
        // (a) 一条直达 + 一条两跳 ⇒ 取直达
        let mut net = Network::default();
        for e in [1, 2, 9] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        link(&mut net, 1, 9, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 9, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 9), Some(vec![9]), "直达（1 跳）优先于两跳");

        // (b) 两条同等跳数的路径（经 2 / 经 3）⇒ 取边号最小的中间边
        let mut net = Network::default();
        for e in [1, 2, 3, 9] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        link(&mut net, 1, 3, 1.0);
        link(&mut net, 3, 9, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 9, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 9), Some(vec![2, 9]), "同跳数取边号最小的中间边（2 < 3）");
        assert_eq!(
            sim.route_between(1, 9),
            sim.route_between(1, 9),
            "同一 (from, to) 两次调用必须逐位相同（零 RNG）"
        );
        // 逆向不可达
        assert_eq!(sim.route_between(9, 1), None);
        // from == to ⇒ 空路径（不含 from、含 to）
        assert_eq!(sim.route_between(2, 2), Some(Vec::new()));
    }

    /// 验收 5（Falsify）：空连接器表 / 目标边不在表上 / 自环 ⇒ 一律不 panic。
    #[test]
    fn route_between_handles_degenerate_nets_without_panic() {
        // 连接器表全空
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 50.0, 1));
        net.roads.insert(2, straight_road_t102(2, 50.0, 1));
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 2), None, "空连接器表 ⇒ 不可达");
        assert_eq!(sim.route_between(1, 99), None);

        // 自环 + 目标边号不存在（不校验存在性：连接器上写什么就走什么）
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 50.0, 1));
        net.roads.insert(2, straight_road_t102(2, 50.0, 1));
        link(&mut net, 1, 1, 1.0);
        link(&mut net, 1, 2, 1.0);
        link(&mut net, 2, 99, 1.0);
        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.route_between(1, 2), Some(vec![2]), "自环不得让 BFS 死循环");
        assert_eq!(sim.route_between(1, 99), Some(vec![2, 99]), "边号不存在也照连接器表走");
        assert_eq!(sim.route_between(1, 7), None, "表上不存在的目标 ⇒ 不可达");
    }

    /// 验收 1/2 + Falsify ④ 的前半：`refresh_route` 只在**命中当前边**时重算。
    #[test]
    fn refresh_route_applies_only_when_plan_hits_current_edge() {
        let mut net = Network::default();
        for e in [1, 2, 3, 4] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        for e in 1..=3 {
            link(&mut net, e, e + 1, 1.0);
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2, 3, 4];

        // (a) 计划 {3:4}：当前边 1 未命中 ⇒ route 完全不动、`route_edge` 保持未改写
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(3, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "未命中当前边 ⇒ 保持现状");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Unset, "未命中 ⇒ 字段未被改写");

        // (b) 计划 {1:2}：命中 ⇒ route = BFS(1,2) + 目标边的自然续行（{2,3,4} 里 2 之后是 3、4）
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, 2)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "命中 ⇒ 取计划目标并接自然续行");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(2), "命中 ⇒ 字段 = 计划目标边");

        // (c) 计划 {1:2, 2:3, 3:4}："1 2 3 4" ⇒ 展开整条计划链（工单验收 1 的锚）
        sim.vehicles.get_mut("v").expect("车在网").route_map =
            BTreeMap::from([(1, 2), (2, 3), (3, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4]);
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(2));

        // (d) 目标不可达（边号 9 无连接器）：不静默清空 —— route 回落既有自然链
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, 9)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2, 3, 4], "不可达 ⇒ 回落 natural chain，不清空");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Planned(9), "命中即写字段（可诊断）");

        // 不存在的车 ⇒ 静默返回（不 panic）
        sim.refresh_route("NOPE");
    }

    /// TD-27 的**新增能力**断言：枚举化之前，「计划表把目标边登记成 `-1`」与「计划命中当前边、
    /// 但表里没有这一条」**都是 `Some(-1)`**，状态层无从区分；`RouteEdge` 必须能分开。
    ///
    /// 计划串 `"1 -1"` 是协议面可达的（`Integer.parseInt("-1")` 合法，`route_plan` 照抄进表），
    /// 不是人造状态：`Planned(-1)` = 计划明确指定 −1，`Exhausted` = 计划没有这一条。
    /// 两者协议出口都输出 `-1`（见 `vehicle_api::route_edge_id`），所以本断言只看**字段**。
    #[test]
    fn route_edge_distinguishes_planned_minus_one_from_exhausted() {
        let mut net = Network::default();
        for e in [1, 2, 3] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        for e in 1..=2 {
            link(&mut net, e, e + 1, 1.0);
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2, 3];

        // (a) 计划命中当前边，且表里的目标值就是 −1 ⇒ Planned(−1)
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(1, -1)]);
        sim.refresh_route("v");
        assert_eq!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Planned(-1),
            "命中即写字段，值原样取表里的 −1"
        );
        assert_ne!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Exhausted,
            "「计划登记 −1」≠「计划耗尽」——旧 `Option<i32>` 下两者都是 `Some(-1)`，无灵敏度"
        );

        // (b) 计划没命中当前边 ⇒ 字段保持 Unset（不是 Exhausted，也不是 Planned）
        sim.vehicles.get_mut("v").expect("车在网").route_edge = RouteEdge::Unset;
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(3, 2)]);
        sim.refresh_route("v");
        assert_eq!(
            sim.vehicles["v"].route_edge,
            RouteEdge::Unset,
            "未命中当前边 ⇒ 完全不动（≠ Exhausted：耗尽只发生在跨边命中时）"
        );
    }

    /// 验收 2 + Falsify ④：跨边处的三态 `4 → 3 → −1`，且计划用尽后车**照常继续行驶**
    /// （spike §Q7(a) 的 step141 记录：edge4 上 `routeEdgeId=-1` 而 `nextEdgeId=-1`）。
    #[test]
    fn route_plan_takes_effect_on_edge_entry_and_survives_plan_exhaustion() {
        let mut net = Network::default();
        // 边短、连接器短 ⇒ 几十步内跨完 3 条边
        for e in [1, 2, 3, 4] {
            net.roads.insert(e, straight_road_t102(e, 12.0, 1));
        }
        for e in 1..=3 {
            link(&mut net, e, e + 1, 1.0);
        }
        net.edge_order = vec![1, 2, 3, 4];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 0.0);
        {
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.route = vec![2, 3, 4];
            v.speed = 20.0;
            v.last_speed = 20.0;
        }
        // 命令前：自然车三态 = (edge 1, routeEdgeId 4, nextEdgeId 2)
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(2, 3)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route_edge, RouteEdge::Unset, "计划未命中 edge1 ⇒ 字段仍未被改写");

        let mut seen: Vec<(i32, RouteEdge, i32)> = Vec::new();
        for _ in 0..400 {
            sim.step();
            let Some(v) = sim.vehicles.get("v") else { break };
            let next = v.route.first().copied().unwrap_or(-1);
            seen.push((v.edge, v.route_edge, next));
        }
        // 每个边上的第一帧
        let first_on = |e: i32| seen.iter().find(|(edge, _, _)| *edge == e).copied();
        assert_eq!(first_on(2), Some((2, RouteEdge::Planned(3), 3)), "跨到 edge2：计划生效 ⇒ 3");
        assert_eq!(
            first_on(3),
            Some((3, RouteEdge::Exhausted, 4)),
            "edge3 无 key ⇒ 计划耗尽（旧口径 Some(−1)），但仍朝 4 继续"
        );
        assert_eq!(
            first_on(4),
            Some((4, RouteEdge::Exhausted, -1)),
            "edge4：仍是 Exhausted（每次跨边重算，未命中就一直耗尽），无下一跳"
        );
        assert!(
            !sim.vehicles.contains_key("v"),
            "计划用尽后车走完自然链才驶出路网（不得在 edge3 提前消失）"
        );
        assert_eq!(sim.arrived_tick, vec!["v".to_string()], "驶离记录走既有通道");
    }

    /// Falsify ③：目标边号不存在（`"9 4"`）⇒ 计划永不命中，路线与字段都不变。
    #[test]
    fn plan_with_unknown_edges_never_fires() {
        let mut net = Network::default();
        for e in [1, 2] {
            net.roads.insert(e, straight_road_t102(e, 12.0, 1));
        }
        link(&mut net, 1, 2, 1.0);
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v", 1, 1, 0.0);
        sim.vehicles.get_mut("v").expect("车在网").route = vec![2];
        sim.vehicles.get_mut("v").expect("车在网").route_map = BTreeMap::from([(9, 4)]);
        sim.refresh_route("v");
        assert_eq!(sim.vehicles["v"].route, vec![2], "命中不了当前边 ⇒ 不动");
        for _ in 0..200 {
            if !sim.vehicles.contains_key("v") {
                break;
            }
            sim.step();
        }
        assert_eq!(sim.arrived_tick, vec!["v".to_string()], "边号不存在不影响自然行驶");
    }

    /// T-131A：跨边路径计划 seam 直接锁定三件事 —— 空计划只裁队首且 `route_edge` 原样、
    /// 命中计划时 `route` 换成展开结果且 `route_edge = Planned`、未命中时 `route_edge = Exhausted`。
    #[test]
    fn route_on_edge_entry_seam_keeps_trim_plan_and_exhaustion_semantics() {
        let mut net = Network::default();
        for e in [1, 2, 3, 4] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        for e in 1..=3 {
            link(&mut net, e, e + 1, 1.0);
        }
        net.edge_order = vec![1, 2, 3, 4];
        let sim = Simulator::new(net, 0.1);

        // 空 route_map：只裁队首，不碰 route_edge（默认构建路径，G1 护栏）
        let (route, edge) = sim.route_on_edge_entry(
            &[2, 4, 5],
            RouteEdge::Planned(9),
            2,
            &BTreeMap::new(),
        );
        assert_eq!(route, vec![4, 5], "空计划只裁掉刚进入的新边");
        assert_eq!(edge, RouteEdge::Planned(9), "空计划不重写 route_edge");

        // 命中 {2:4}：plan_route(2) 展开为 [3,4]，覆盖原队尾的 [4,5]
        let (route, edge) = sim.route_on_edge_entry(
            &[2, 4, 5],
            RouteEdge::Unset,
            2,
            &BTreeMap::from([(2, 4)]),
        );
        assert_eq!(route, vec![3, 4], "命中计划 ⇒ 用 plan_route 展开覆盖自然续行");
        assert_eq!(edge, RouteEdge::Planned(4), "命中 ⇒ route_edge = 目标边");

        // 非空但未命中新边：route 保留裁剪后的自然续行，route_edge = Exhausted
        let (route, edge) = sim.route_on_edge_entry(
            &[2, 4, 5],
            RouteEdge::Unset,
            4,
            &BTreeMap::from([(2, 4)]),
        );
        assert_eq!(route, vec![4, 5], "未命中 ⇒ route 保持自然续行");
        assert_eq!(edge, RouteEdge::Exhausted, "非空计划未命中 ⇒ Exhausted（不是 Unset）");
    }

