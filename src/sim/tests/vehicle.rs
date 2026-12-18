    #[test]
    fn pedestrian_stop_hold_counts_old_speed_and_releases_at_ten() {
        let mut sim = Simulator::new(straight_net(1, 500.0, 1, 0.0), 0.1);
        put_car(&mut sim, "STOP", 1, 1, 10.0);
        let vehicle = sim.vehicles.get_mut("STOP").unwrap();
        vehicle.speed = 0.0;
        vehicle.spawn_hold = SpawnHold::NaturalSpawn(3); // 原版 spawn clear counter 与 stop timer 独立

        for expected_count in 1..=9 {
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            assert!(vehicle.update_pedestrian_stop_hold(), "第 {expected_count} 帧应保持");
            assert_eq!(vehicle.ped_stopped_frame_count, expected_count);
        }
        let vehicle = sim.vehicles.get_mut("STOP").unwrap();
        assert!(!vehicle.update_pedestrian_stop_hold(), "第 10 帧必须落穿保持");
        assert_eq!(vehicle.ped_stopped_frame_count, 10);

        // 当前速度离开停稳阈值即清零；重新停下从 1 计，不能沿用旧计数。
        vehicle.speed = 1.0e-6 + f64::EPSILON;
        assert!(!vehicle.update_pedestrian_stop_hold());
        assert_eq!(vehicle.ped_stopped_frame_count, 0);
        vehicle.speed = 0.0;
        assert!(vehicle.update_pedestrian_stop_hold());
        assert_eq!(vehicle.ped_stopped_frame_count, 1);
        assert_eq!(vehicle.spawn_hold.steps(), 3);
    }

    #[test]
    fn pedestrian_stop_hold_is_step_based_and_saturates_safely() {
        for dt in [0.05, 0.1, 0.2] {
            let mut sim = Simulator::new(straight_net(1, 500.0, 1, 0.0), dt);
            put_car(&mut sim, "STOP", 1, 1, 10.0);
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            vehicle.speed = 0.0;
            for count in 1..=9 {
                assert!(vehicle.update_pedestrian_stop_hold(), "dt={dt}, count={count}");
            }
            assert!(!vehicle.update_pedestrian_stop_hold(), "dt={dt}, count=10");
            vehicle.ped_stopped_frame_count = u8::MAX;
            assert!(!vehicle.update_pedestrian_stop_hold(), "饱和后不回绕到保持区");
            assert_eq!(vehicle.ped_stopped_frame_count, u8::MAX);
        }
    }

    #[test]
    fn next_pedestrian_stop_hold_matches_stateful_helper() {
        let mut sim = Simulator::new(straight_net(1, 500.0, 1, 0.0), 0.1);
        put_car(&mut sim, "STOP", 1, 1, 10.0);
        for speed in [0.0, 1.0e-6, 1.0e-6 + f64::EPSILON, 10.0] {
            for count in [0u8, 1, 8, 9, 10, 42, u8::MAX] {
                let v = sim.vehicles.get_mut("STOP").unwrap();
                v.speed = speed;
                v.ped_stopped_frame_count = count;
                let mut stateful = v.clone();
                let stateful_hold = stateful.update_pedestrian_stop_hold();
                let (next, hold) = Vehicle::next_pedestrian_stop_hold(speed, count);
                assert_eq!(stateful.ped_stopped_frame_count, next, "speed={speed}, count={count}");
                assert_eq!(stateful_hold, hold, "speed={speed}, count={count}");
            }
        }
    }

    #[test]
    fn pedestrian_stop_hold_overrides_free_flow_then_releases_on_tenth_frame() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "STOP", 1, 1, 10.0);
        {
            let vehicle = sim.vehicles.get_mut("STOP").unwrap();
            vehicle.speed = 0.0;
            vehicle.last_speed = 0.0;
        }

        for frame in 1..=9 {
            sim.step();
            let vehicle = &sim.vehicles["STOP"];
            assert_eq!(vehicle.speed, 0.0, "前序自由流不得穿透 hold，第 {frame} 帧");
            assert_eq!(vehicle.ped_stopped_frame_count, frame);
        }
        sim.step();
        let vehicle = &sim.vehicles["STOP"];
        assert_eq!(vehicle.ped_stopped_frame_count, 10);
        assert!(vehicle.speed > 0.0, "第 10 帧 advisor 落穿，应恢复正常速度链：{}", vehicle.speed);
    }

    #[test]
    fn pedestrian_stop_hold_does_not_intercept_controlled_or_frozen_vehicles() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "CONTROLLED", 1, 1, 10.0);
        put_car(&mut sim, "FROZEN", 1, 1, 100.0);
        {
            let controlled = sim.vehicles.get_mut("CONTROLLED").unwrap();
            controlled.speed = 0.0;
            controlled.inject_next_speed = Some(5.0);
            let frozen = sim.vehicles.get_mut("FROZEN").unwrap();
            frozen.speed = 0.0;
            frozen.frozen = true;
        }
        sim.step();
        assert_eq!(sim.vehicles["CONTROLLED"].speed, 5.0);
        assert_eq!(sim.vehicles["CONTROLLED"].ped_stopped_frame_count, 0);
        assert_eq!(sim.vehicles["FROZEN"].speed, 0.0);
        assert_eq!(sim.vehicles["FROZEN"].ped_stopped_frame_count, 0);
    }

    #[test]
    fn pedestrian_stop_hold_runs_during_natural_spawn_hold() {
        let mut sim = Simulator::new(straight_net(1, 1000.0, 1, 0.0), 0.1);
        put_car(&mut sim, "SPAWN", 1, 1, 10.0);
        {
            let spawn = sim.vehicles.get_mut("SPAWN").unwrap();
            spawn.speed = 0.0;
            spawn.spawn_hold = SpawnHold::NaturalSpawn(2);
        }
        for frame in 1..=10 {
            sim.step();
            let spawn = &sim.vehicles["SPAWN"];
            assert_eq!(spawn.ped_stopped_frame_count, frame);
            if frame < 10 {
                assert_eq!(spawn.speed, 0.0, "spawn hold 不应绕过 advisor，第 {frame} 帧");
            } else {
                assert!(spawn.speed > 0.0, "第 10 帧必须落穿保持");
            }
        }
    }

    /// **`LS_SPAWN_HOLD_STEPS` 接线（行为断言，不是字段断言）**。
    ///
    /// 背景：原版**自然投放车**出生后速度恒定**恰好 4 步**（源码事实：
    /// `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对**全体车**生效、
    /// `< 5` 时返回当前速度不加速；T-002 实测原版自然车出生后速度恒定恰好 4 步，占 99.5%）。
    /// 本实现的默认值就是该事实 —— 复用外部注入车那侧的既有常量 `INJECT_SPAWN_HOLD_STEPS`（= 4），
    /// 不再写第二份字面量；`LS_SPAWN_HOLD_STEPS=0` 是**显式关闭**（回到旧行为，供对照与回退演练）。
    ///
    /// 判据用**三条对照分支**：默认必须连续 4 步逐字不变且第 5 步恢复（否则保持期没生效）、
    /// `=0` 必须第 1 步即加速（否则「显式关闭」没接）、`=N` 连续 N 步（否则保持期长度错）。
    ///
    /// 为什么不直接断言 `inject_spawn_steps` 的字段值：本仓已记一条教训
    /// 〈开关接线测试必须断言行为而非字段值〉——字段接对了但生效点没接，字段断言照样绿。
    ///
    /// ⚠ **坏输入落到相反端点，别当成同一类**（spec〈Implementation Decisions〉4）：
    /// `-1` 走数值语义 `max(0)` ⇒ 落 **0（关）**；`abc` 走「未设」语义（解析失败 ⇒ `None`）⇒
    /// 落 **4（开）**。两者都是「坏输入」，落点却在**相反**端点 —— 值域落点由
    /// `spawn_hold_steps_lookup_lands_on_pinned_endpoints` 逐点钉住，本条的三个合法取值
    /// （`0` / `2` / `4`）覆盖不到它们。
    #[test]
    fn spawn_hold_steps_hold_naturally_spawned_speed() {
        /// 空路（`volume = 0` ⇒ 不自动撒车）手动投放一辆，返回「投放瞬间 + 之后 6 步」的速度序列。
        fn speeds_after_spawn(settings: &[(&str, Option<&str>)]) -> Vec<f64> {
            let mut sim = Simulator::new_with_config(
                straight_net(1, 300.0, 1, 0.0),
                0.1,
                &config_with(settings),
            );
            assert!(sim.try_spawn(0, 1), "前置：入口空，投放应成功");
            let mut out = vec![sim.vehicles.values().next().expect("应有车").speed];
            for _ in 0..6 {
                sim.step();
                match sim.vehicles.values().next() {
                    Some(v) => out.push(v.speed),
                    None => break,
                }
            }
            out
        }

        // 分支 1：默认（复用 `INJECT_SPAWN_HOLD_STEPS` = 4）⇒ 前 4 步速度逐字不变、第 5 步恢复动力学
        let d = speeds_after_spawn(&[]);
        assert!(d.len() >= 6, "样本不足：{d:?}");
        for k in 1..=4 {
            assert_eq!(d[k], d[0], "默认保持 4 步：第 {k} 步速度变了：{d:?}");
        }
        assert_ne!(d[5], d[0], "默认保持期应只有 4 步，第 5 步必须恢复动力学：{d:?}");

        // 分支 2：`=0` 是显式关闭 ⇒ 投放后第 1 步即加速（旧行为，回退装置）
        let off = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("0"))]);
        assert!(off.len() >= 2, "样本不足：{off:?}");
        assert!(off[1] > off[0], "`=0` 是显式关闭，必须第 1 步即加速：{off:?}");

        // 分支 3：保持 2 步 ⇒ 前 2 步逐字不变，且不得永远保持（第 3 步必须开始变）
        let h2 = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("2"))]);
        assert!(h2.len() >= 4, "样本不足：{h2:?}");
        assert_eq!(h2[1], h2[0], "保持期内第 1 步速度变了：{h2:?}");
        assert_eq!(h2[2], h2[0], "保持期内第 2 步速度变了：{h2:?}");
        assert_ne!(h2[3], h2[0], "保持期应只有 2 步，第 3 步必须恢复动力学：{h2:?}");

        // 分支 4：保持 4 步（与默认同值，显式写死）⇒ 前 4 步不变，第 5 步恢复
        let h4 = speeds_after_spawn(&[("LS_SPAWN_HOLD_STEPS", Some("4"))]);
        assert!(h4.len() >= 6, "样本不足：{h4:?}");
        for k in 1..=4 {
            assert_eq!(h4[k], h4[0], "保持 4 步：第 {k} 步速度变了：{h4:?}");
        }
        assert_ne!(h4[5], h4[0], "保持期应只有 4 步，第 5 步必须恢复动力学：{h4:?}");
    }

    /// **`LS_SPAWN_HOLD_FREEZE`（批次 88）**：保持期「只禁加速」= 源码语义，**允许刹车**。
    ///
    /// 源码 `PedestrianYieldAdvisorImpl:44-50` 返回当前速度作 **cap**，
    /// `VehicleFollower:83-84` 的 `if (cap < nextSpeed) nextSpeed = cap` ⇒ 要减速时链速原样保留。
    /// 旧实现（冻结）把整条速度链短路 ⇒ 头 4 步连刹车都不允许。
    ///
    /// 三段断言各锁一件事（缺任一段都有实现变体能整段通过）：
    /// 1. **cap 生效**：自由流下车速不许越过当前速度（删掉 cap 时这一段必红）；
    /// 2. **允许减速**：前车 5 m/s、间距 15 m ⇒ 一步后必须低于投放初速（冻结语义时这一段必红）；
    /// 3. **回退装置**：`spawn_hold_freeze` 下速度恒等于投放初速。
    #[test]
    fn spawn_hold_limits_acceleration_but_allows_braking() {
        /// 一步后的速度；`leader` = 可选的前车（pos 130、5 m/s），本车 pos 115、初速 20。
        fn speed_after_one_step(freeze: bool, with_leader: bool) -> f64 {
            let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
            put_car(&mut sim, "v", 1, 1, 115.0);
            sim.vehicles.get_mut("v").expect("车在网").spawn_hold = SpawnHold::NaturalSpawn(4);
            if with_leader {
                put_car(&mut sim, "lead", 1, 1, 130.0);
                let lead = sim.vehicles.get_mut("lead").expect("前车在网");
                lead.speed = 5.0;
                lead.last_speed = 5.0;
            }
            sim.cfg.spawn_hold_freeze = freeze;
            sim.step();
            sim.vehicles["v"].speed
        }

        // 1) cap 生效：自由流（无前车）想加速，但保持期不许越过当前速度
        let capped = speed_after_one_step(false, false);
        assert_eq!(
            capped, 20.0,
            "保持期只禁加速：自由流下速度必须被压在当前速度，实得 {capped}"
        );

        // 2) 允许减速：跟驰链要刹车时必须放行
        let braking = speed_after_one_step(false, true);
        assert!(
            braking < 20.0 - 1e-9,
            "保持期允许减速：跟驰链要刹车时必须降低，实得 {braking}"
        );

        // 3) 回退装置：冻结语义下速度恒等于投放初速
        let frozen = speed_after_one_step(true, true);
        assert_eq!(
            frozen, 20.0,
            "回退装置（LS_SPAWN_HOLD_FREEZE=1）：冻结态速度必须恒等于投放初速，实得 {frozen}"
        );
    }

