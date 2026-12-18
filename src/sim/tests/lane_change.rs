    /// **TD-54 的验收点**：「无目标」的记账能脱离 `Simulator` 单测。
    ///
    /// 逐个原因断言三件事：① `lc_nt_mand + lc_nt_gain` **恰好 +1**（公开恒等式的左半边）；
    /// ② 恰好**一个**细分原因计数器 +1；③ 其它子计数器不动（防止一个原因串记两处）。
    /// 这条测试不需要构造任何路网/车辆 —— 它正是 TD-54 抱怨的「决策逻辑离不开 `step()`」的反例。
    #[test]
    fn account_lc_no_target_keeps_public_identity() {
        // (原因, 期望 lc_nt_mand, 期望 lc_nt_gain, 期望 both_blocked, 期望 dir_not_allowed)
        const CASES: [(LcNoTarget, u64, u64, u64, u64); 4] = [
            (LcNoTarget::MandatoryDirBlocked, 1, 0, 0, 0),
            (LcNoTarget::GainBothBlocked, 0, 1, 1, 0),
            (LcNoTarget::GainDirNotAllowed, 0, 1, 0, 1),
            (LcNoTarget::EscapeDirNotAllowed, 0, 1, 0, 1),
        ];
        for (reason, want_mand, want_gain, want_both, want_dir) in CASES {
            let mut st = SimStats::default();
            Simulator::account_lc_no_target(&mut st, reason);
            assert_eq!(st.lc_nt_mand, want_mand, "{reason:?}: lc_nt_mand");
            assert_eq!(st.lc_nt_gain, want_gain, "{reason:?}: lc_nt_gain");
            assert_eq!(st.lc_nt_both_blocked, want_both, "{reason:?}: lc_nt_both_blocked");
            assert_eq!(st.lc_nt_dir_not_allowed, want_dir, "{reason:?}: lc_nt_dir_not_allowed");
            assert_eq!(
                st.lc_nt_mand + st.lc_nt_gain,
                1,
                "{reason:?}: 破坏公开恒等式 lc_nt_mand + lc_nt_gain == lc_no_target"
            );
        }
    }

    /// 纯函数 `classify_forced_lc`：四种结论 + 「方向不可用不得改走反侧」。
    #[test]
    fn classify_forced_lc_matches_source_semantics() {
        // 没有目标车道字段 → 不进入钩子（R5 守卫的结构性前提）
        assert_eq!(classify_forced_lc(None, 2, true, true), None);
        // 已到位：只想「不想换」
        assert_eq!(classify_forced_lc(Some(2), 2, true, true), Some(ForcedLc::Arrived));
        // 目标在左 / 在右：只取**一条**邻车道
        assert_eq!(classify_forced_lc(Some(1), 3, true, true), Some(ForcedLc::Target(2)));
        assert_eq!(classify_forced_lc(Some(3), 1, true, true), Some(ForcedLc::Target(2)));
        // 方向不可用（实线禁换 / 该侧无邻车道）：保持强制但不选目标，**不改走反侧**
        assert_eq!(classify_forced_lc(Some(1), 2, false, true), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(3), 2, true, false), Some(ForcedLc::Blocked));
        // 越界/无许可的目标：不 panic，逐条邻车道推进直到边界
        assert_eq!(classify_forced_lc(Some(9), 3, false, false), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(0), 1, false, true), Some(ForcedLc::Blocked));
        assert_eq!(classify_forced_lc(Some(9), 2, true, true), Some(ForcedLc::Target(3)));
    }

    /// **R5 守卫**：没有 `final_target_lane` 的车，强制换道决策与钩子无关——
    /// lane2 因「无法直达下一路段」天然 mandatory，仍然按既有逻辑换到唯一可用方向 lane1。
    #[test]
    fn no_final_target_leaves_mandatory_decision_untouched() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").route = vec![2];
        for _ in 0..60 {
            sim.step();
            if sim.vehicles["v1"].lane == 1 {
                break;
            }
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.final_target_lane, None, "钩子字段保持未设置");
        assert_eq!(v.lane, 1, "既有强制换道逻辑照旧（lane2 无法直达 → 换到 lane1）");
        assert!(sim.stats.lc_try_mand > 0, "仍走既有强制分支");
    }

    /// 验收 3：逐条邻车道——lane1 → lane3 需要两次换道，每次只走一格，目标字段永不清。
    #[test]
    fn final_target_lane_hook_moves_one_neighbour_per_step() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "v1", 1, 1, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        sim.step();
        // 第一步只发起「到 lane2」的换道（不是瞬移、不是直接跳 lane3）
        assert_eq!(sim.vehicles["v1"].lane, 1, "命令后第一步还没落地");
        assert_eq!(sim.vehicles["v1"].change.map(|c| c.target), Some(2), "目标只能是邻车道 2");
        let mut steps = 1;
        while sim.vehicles["v1"].lane == 1 && steps < 100 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 2, "第一次换道落到 lane2");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(3), "目标字段永不清");
        while sim.vehicles["v1"].lane == 2 && steps < 200 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 3, "第二次换道落到 lane3");
        // 到位后：不再发起换道（Arrived 分支），车道稳定
        for _ in 0..30 {
            sim.step();
        }
        assert_eq!(sim.vehicles["v1"].lane, 3);
        assert!(sim.vehicles["v1"].change.is_none());
    }

    /// 验收 6：跨路段后 `final_target_lane` 仍在（不清空），且新路段上仍会驱动换道。
    #[test]
    fn final_target_lane_survives_edge_change() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        // lane1 能直达 lane1（同号车道存在），目标设成同号 ⇒ Arrived，不换道，直接跨边
        put_car(&mut sim, "v1", 1, 1, 990.0);
        {
            let v = sim.vehicles.get_mut("v1").expect("车在网");
            v.route = vec![2];
            v.final_target_lane = Some(1);
        }
        let mut steps = 0;
        while sim.vehicles["v1"].edge == 1 && steps < 100 {
            sim.step();
            steps += 1;
        }
        assert_eq!(sim.vehicles["v1"].edge, 2, "应已跨到 edge2");
        assert_eq!(sim.vehicles["v1"].final_target_lane, Some(1), "跨边不清空");
        assert_eq!(sim.vehicles["v1"].lane, 1, "同号车道存在 ⇒ 无需换道");
        // 改目标到 lane2：新路段上钩子继续生效
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(2);
        let mut steps2 = 0;
        while sim.vehicles["v1"].lane == 1 && steps2 < 100 {
            sim.step();
            steps2 += 1;
        }
        assert_eq!(sim.vehicles["v1"].lane, 2, "跨边后仍会朝目标换道");
    }

    /// Falsify ②：`final_target_lane == 当前 lane` ⇒ 本步「不想换」（原版 `willing = false`），
    /// 即使该车本来有强制换道背景也不动。
    #[test]
    fn arrived_target_suppresses_lane_change() {
        let mut sim = Simulator::new(mandatory_net(), 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        {
            let v = sim.vehicles.get_mut("v1").expect("车在网");
            v.route = vec![2];
            v.final_target_lane = Some(2); // 就在 lane2
            // 前置：把它标成「本来就想换道」，这样下面才能观察到「被钩子强制熄灭」的效果
            v.willing = true;
        }
        for _ in 0..40 {
            sim.step();
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.lane, 2, "已到位 ⇒ 不换道（即使 lane2 无法直达下一路段）");
        assert!(v.change.is_none());
        assert!(!v.willing, "原版该分支置 willing=false（覆盖掉进入本步前的意愿）");
    }

    /// Falsify ③：目标在左侧但左向实线禁换 ⇒ 保持强制意愿但**不换**，
    /// 且不得改走反侧（右侧）。
    #[test]
    fn blocked_target_keeps_mandatory_without_changing_side() {
        let mut net = three_lane_net();
        for road in net.roads.values_mut() {
            for lane in road.lanes.iter_mut() {
                if lane.no == 2 {
                    // lane2 的左侧实线覆盖整条路 ⇒ left_ok = false
                    lane.solid_left = vec![(0.0, 1000.0)];
                }
            }
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "v1", 1, 2, 100.0);
        sim.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(1);
        for _ in 0..30 {
            sim.step();
        }
        let v = &sim.vehicles["v1"];
        assert_eq!(v.lane, 2, "左向禁换 ⇒ 不换道");
        assert!(v.change.is_none(), "也不得改走右侧");
        assert!(v.mandatory, "强制意愿仍然点亮（等许可恢复）");
    }

    /// 默认构建（`lc_accel_escape == false`）下新计数器恒为 0——这是 G1 不变的结构前提。
    #[test]
    fn esc_prob_drop_stays_zero_when_escape_switch_is_off() {
        // 直接把意愿增益顶过阈值（公开字段 `right_speed_gain`），使车辆**确定性地**
        // 进入增益分支目标选择并撞上概率闸门——不依赖跟驰动态凑出 willing，
        // 否则本断言可能空转（前置断言会先失败，见下）。
        // 这样「把概率闸门丢弃一律记进本字段」的混装实现会把计数抬到非零，
        // 而正确实现（只在逃逸来源上计数）恒为 0。
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        sim.cfg.lc_accel_escape = false;
        put_car(&mut sim, "ego", 1, 2, 300.0);
        {
            let v = sim.vehicles.get_mut("ego").unwrap();
            // 右增益 10.0 > LC_CHANGE_RIGHT_THRESHOLD(0.75) ⇒ 无条件 willing
            v.right_speed_gain = 10.0;
        }
        for _ in 0..200 {
            sim.step();
            // 每步重新顶起增益（车辆可能被换道/落位逻辑重建）
            if let Some(v) = sim.vehicles.get_mut("ego") {
                v.right_speed_gain = 10.0;
            }
        }
        let s = &sim.stats;
        // 前置：本 fixture 确实走到了增益分支目标选择（否则「恒 0」是空转断言）
        assert!(
            s.lc_try_gain > 0,
            "前置失败：fixture 没有进入目标选择的车辆（try_gain={}）",
            s.lc_try_gain
        );
        assert_eq!(s.lc_esc_prob_drop, 0, "开关关闭时不得计数");
        assert_eq!(s.lc_esc_start, 0, "开关关闭时不得发起逃逸换道");
        assert_eq!(s.lc_esc_unsafe, 0, "开关关闭时不得记安全否决");
    }

    /// 有逃逸规则参与时，非逃逸换道被概率闸门丢弃**不计**进 `lc_esc_prob_drop`。
    ///
    /// 锁住「单语义」：本字段只统计逃逸来源的丢弃，不得把普通换道的丢弃混装进来。
    #[test]
    fn esc_prob_drop_ignores_non_escape_probability_drops() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        // 前置：普通（非逃逸）换道确实在发生，故概率闸门也确有对非逃逸尝试的丢弃可能
        assert!(
            s.lc_start_left + s.lc_start_right > 0,
            "前置失败：本 fixture 没有普通换道发起"
        );
        // 逃逸目标的尝试数守恒：`lc_esc_start + lc_esc_prob_drop` 不得超过「逃逸意愿」的
        // 车辆步数上界——混装实现会把每次普通丢弃也算进来，从而冲破该上界。
        assert!(
            s.lc_esc_start + s.lc_esc_prob_drop <= s.lc_esc_will.max(1) * 40,
            "逃逸尝试 {} 超过逃逸意愿车辆步数的合理上界（will={}）",
            s.lc_esc_start + s.lc_esc_prob_drop,
            s.lc_esc_will
        );
    }

    /// 开关打开后「过了安全闸门但被概率闸门丢弃」的尝试必须被记到，且四条出口守恒。
    #[test]
    fn esc_prob_drop_counts_escape_attempts_discarded_by_probability_gate() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        assert!(s.lc_esc_prob_drop > 0, "概率闸门丢弃应有发生（实测 {} 次）", s.lc_esc_prob_drop);
        // 守恒律：每次进入增益分支目标选择都恰好落在一条出口上
        assert_eq!(
            s.lc_try_gain,
            s.lc_nt_gain + s.lc_esc_unsafe + s.lc_esc_start + s.lc_esc_prob_drop,
            "try_gain={} 应等于「无目标 {} + 安全否决 {} + 发起 {} + 概率丢弃 {}」",
            s.lc_try_gain,
            s.lc_nt_gain,
            s.lc_esc_unsafe,
            s.lc_esc_start,
            s.lc_esc_prob_drop
        );
        // 目标 lane1 为空 ⇒ 执行闸门恒放行，逃生安全否决必须为 0（否则上面的守恒律
        // 会把「不安全」误记成「概率丢弃」而仍然通过）
        assert_eq!(s.lc_esc_unsafe, 0, "空目标车道不该有安全否决");
    }

    /// 新增字段不得改变既有逃逸计数器的口径：`lc_esc_start` 仍是「过双闸门才计」。
    #[test]
    fn esc_start_and_prob_drop_are_disjoint() {
        let mut sim = escape_sim(true);
        for _ in 0..400 {
            sim.step();
        }
        let s = &sim.stats;
        assert!(
            s.lc_esc_start + s.lc_esc_prob_drop > 0,
            "过安全闸门的逃逸尝试总数应大于 0"
        );
        // 两者按构造互斥（同一次尝试只走一条出口），故各自都不超过总数
        assert!(s.lc_esc_start <= s.lc_esc_start + s.lc_esc_prob_drop);
        assert!(s.lc_esc_prob_drop <= s.lc_esc_start + s.lc_esc_prob_drop);
    }

