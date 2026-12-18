    /// **TD-117 基线锁**：`safe_init_speed` 必须与**原版公式的独立移植**逐点一致。
    ///
    /// 为什么需要这条锁：T-002 用轨迹反推「同 (前车距, 前车速度) 下本实现初速低约 0.74 m/s」，
    /// 但反推用的是**上一采样点**的前车位置/速度（≈0.1 s 前），存在「输入状态重建误差」，
    /// 无法判断残差是出在公式还是出在输入。这里把输入**精确设定**（前车位置/速度直接摆），
    /// 再与 `calculateSafeInitSpeed` 的独立移植对拍，把两者彻底分开。
    ///
    /// 期望值来自 `.scratch/td117/java_init_ref.py`（逐行对应
    /// `VehicleManagement.calculateSafeInitSpeed:341-381` + `CalculateSpeed.followSpeed:114-117`
    /// + `KraussModelImpl.maximumSafeFollowSpeed:100-114` / `CalculateSpeed` 的 `min(..., desSpeed)`
    /// + `CarFollowingImpl.maximumSafeStopSpeed:31-49`），常量取 XML 家用小轿车
    /// （maxAccel 7.0 / maxDecel 9.0 / emergencyDecel 8.0 / maxSpeed 33.33 / normSpeed 16.67 /
    /// length 5.0 / minGap 2.5 / tau 2.0），dt 0.1，`desSpeed` = 车道限速 30。
    ///
    /// **公差 1e-6**：两侧都是「二分 50 次 + 0.05 收敛阈」的 f64 运算，实现逐位同构时应远小于此值；
    /// 若公式有实质差异（如漏 `brakeGap` 项、`minGap` 取错、`tau` 用错），偏差在 0.1 量级以上。
    #[test]
    fn safe_init_speed_matches_java_reference_pointwise() {
        // (前车车心位置 m, 前车速度 m/s, 原版公式期望初速 m/s)
        const CASES: [(f64, f64, f64); 8] = [
            (15.0, 7.0, 4.5996_09375),
            (15.0, 8.0, 4.9511_71875),
            (16.0, 8.0, 5.3613_28125),
            (18.0, 7.0, 5.8007_8125),
            (19.0, 8.0, 6.5039_0625),
            (20.0, 7.0, 6.5625),
            (22.0, 8.0, 7.5878_90625),
            (30.0, 7.0, 10.0488_28125),
        ];
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        for (pos, lead_v, want) in CASES {
            let mut sim = Simulator::new(net.clone(), 0.1);
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = lead_v;
            let got = sim.safe_init_speed(1, 1, &params);
            assert!(
                (got - want).abs() < 1e-6,
                "前车 pos={pos} v={lead_v}：safe_init_speed={got} 与原版公式 {want} 不一致（差 {}）",
                got - want
            );
        }
    }

    /// **`LS_INIT_GAP_CONSISTENT` 接线（行为断言）**。
    ///
    /// 批次 47：初速二分默认用 `gap_extra = 0`（对齐原版只减 XML `minGap`），而新车入场后
    /// 立刻走 `follow_speed_for`（入口区余量 `entry_gap_extra = 2.0`）⇒ 余量跳变。
    /// 开关开 = 初速改用入场同源余量。本测试锁**接线本身**：开关必须改变 `safe_init_speed`
    /// 的返回值（否则是死开关），且方向必须是**不高于**默认（余量更大 ⇒ 安全速度更低）。
    ///
    /// **实测背景（同一开关的整跑 A/B 见 `DEV_LOG.md` 批次 47）**：整跑轨迹逐字节相同
    /// （`AD3EBCD6…`），说明该跳变在本路网真实投放序列里**不改变二分收敛点**——
    /// 本测试只锁接线，不主张它改善验收。
    #[test]
    fn init_gap_consistent_switch_is_wired() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        let probe = |consistent: bool, pos: f64| {
            let mut sim = Simulator::new(net.clone(), 0.1);
            sim.cfg.init_gap_consistent = consistent;
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = 8.0;
            sim.safe_init_speed(1, 1, &params)
        };
        let mut differ = 0;
        for pos in [15.0, 16.0, 18.0, 20.0, 22.0] {
            let off = probe(false, pos);
            let on = probe(true, pos);
            assert!(on <= off + 1e-9,
                    "前车距 {pos}：开余量一致性后初速 {on} 不应高于默认 {off}");
            if (on - off).abs() > 1e-9 {
                differ += 1;
            }
        }
        assert!(differ > 0, "开关未接线：5 个前车距下初速与默认全部相同");
    }

    /// TD-117 基线锁的**方向性守卫**：初速必须随前车距单调增、随前车速单调增。
    ///
    /// 上一条只验「数值相等」，若两侧移植抄了同一个符号错误仍会一起绿；
    /// 这条用纯定性单调性把「符号/方向抄反」单独锁住（不依赖任何参考值）。
    #[test]
    fn safe_init_speed_is_monotone_in_gap_and_leader_speed() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 1));
        net.edge_order = vec![1];
        let params = VehicleParams::default();
        let probe = |pos: f64, lead_v: f64| {
            let mut sim = Simulator::new(net.clone(), 0.1);
            put_car(&mut sim, "lead", 1, 1, pos);
            sim.vehicles.get_mut("lead").unwrap().speed = lead_v;
            sim.safe_init_speed(1, 1, &params)
        };
        // 前车距越大 ⇒ 初速越高
        let mut last = f64::NEG_INFINITY;
        for pos in [15.0, 16.0, 18.0, 20.0, 22.0, 26.0] {
            let v = probe(pos, 8.0);
            assert!(v > last, "前车距 {pos}：初速 {v} 未高于前一点 {last}");
            last = v;
        }
        // 前车速越大 ⇒ 初速越高（前车距固定）
        let mut last = f64::NEG_INFINITY;
        for lead_v in [3.0, 5.0, 7.0, 9.0, 12.0] {
            let v = probe(20.0, lead_v);
            assert!(v > last, "前车速 {lead_v}：初速 {v} 未高于前一点 {last}");
            last = v;
        }
    }

    /// 期末四轴回归：内部生成器 id 与**外部已占用 id** 相撞时必须跳过，不得静默覆盖在网车。
    ///
    /// 生成格式是 `{road}_{next_id}_1`，外部 `addVehicle` 允许任意 id ⇒ 第二辆自然车可能
    /// 正好叫外部车已经用掉的名字（典型：`start` 后立刻 `addVehicle{"1_0_1"}`，实测该外部车的
    /// `edge/position` 在 step30 被内部新车静默替换、里程归零、`veh_stats` 两代混算）。
    #[test]
    fn internal_id_generation_skips_ids_taken_by_external_vehicles() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 40.0), 0.1);
        // 外部车抢先用掉「第 0 辆自然车」必然的名字
        put_car(&mut sim, "1_0_1", 1, 1, 200.0);
        // 注意不能用 `run_until_vehicle`：它取排序后第一个 id，而排序首位正是外部车 "1_0_1"
        let mut spawned: Option<String> = None;
        for _ in 0..40 {
            sim.step();
            if let Some(id) = sim
                .vehicles
                .keys()
                .filter(|k| k.as_str() != "1_0_1")
                .min()
                .cloned()
            {
                spawned = Some(id);
                break;
            }
        }
        let spawned = spawned.expect("volume=40 时 4 s 内必然投放出自然车");
        assert_ne!(spawned, "1_0_1", "新生成的自然车 id 必须跳过被占用的名字");
        assert!(sim.vehicles.contains_key("1_0_1"), "外部车不得被覆盖");
        let ext = &sim.vehicles["1_0_1"];
        // 外部车一直在行驶 ⇒ 里程桩比 200 大、累计里程 > 0；被覆盖的新车会是 pos≈0、distance 0
        assert!(ext.pos > 200.0, "外部车应继续行驶（pos={}）", ext.pos);
        assert!(ext.distance > 0.0, "外部车的累计里程不得被清零（distance={}）", ext.distance);
        // 默认路径（无冲突）下 id 序列不变：名字仍是 `1_0_1`（G1 的逐字节前提）
        let mut clean = Simulator::new(straight_net(1, 300.0, 2, 40.0), 0.1);
        assert_eq!(run_until_vehicle(&mut clean, 40), "1_0_1", "无冲突时 id 序列逐位不变");
    }

