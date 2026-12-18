    /// 验收 1（AC1，**本批最关键的一条** · SC6 活性）：车真的经过采集点 ⇒ 该点被计数。
    ///
    /// 构型：车 `pos=0`、每步注入 30 m/s、`dt=1.0` ⇒ `d = 30 m/步`。
    /// 点 `dcNo=7 @ 50.0`：第 1 步 `[0,30)` 不跨过，第 2 步 `[30,60)` 跨过。
    ///
    /// 判据是「跑仿真 ⇒ 表里出现计数且均速为正」，**不是**「读访问器能返回某值」：
    /// 只把表挂上 `Simulator` 而不在位移段调 `sample` 的实现，这里恒为 0 ⇒ 必红。
    ///
    /// **速度值是精确断言**（T-419 / C4）：本构型单样本、单辆车 ⇒
    /// `avg_at(2)` 必须**恰好** `Some(30.0)`（等于本步用于算位移的 `next_speed`，
    /// `spec.md` §6.5「速度值」行）。改成 `> 0.0` 这类弱判据后，
    /// 把 `sample_capture_points` 的第 5 实参换成常量 `12345.0` 的变异会 463 全绿
    /// —— 那正是 M4 期末评审用来证明「速度值零判据」的变异。
    #[test]
    fn ac1_passing_vehicle_is_counted_at_the_capture_point() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 30.0);
        assert_eq!(
            sim.detector.point(7).expect("采集点在表内").num_at(1),
            0,
            "第 1 步只走到 30.0，未跨过 50.0"
        );

        step_with_speed(&mut sim, "C1", 30.0);
        let pos = sim.vehicles.get("C1").expect("车仍在网").pos;
        assert!(
            (pos - 60.0).abs() < 1e-9,
            "前置：两步后 pos = 60.0（每步 d = 30.0 × 1.0 = 30.0 m），实得 {pos}"
        );
        let p = sim.detector.point(7).expect("采集点在表内");
        assert!(
            p.num_at(2) >= 1,
            "车第 2 步跨过采集点 ⇒ 该秒必须被计数（钩子未接线时恒 0 ⇒ 红），实得 {}",
            p.num_at(2)
        );
        assert_eq!(
            p.avg_at(2),
            Some(30.0),
            "被计数的那一秒均速必须**精确**等于本步用于算位移的速度 \
             （本构型 = 30.0；把速度实参换成常量 12345.0 或上一步的 `v.speed` ⇒ 此处必红）"
        );
    }

    /// C4（`spec.md` §6.5「速度值」行）：**同秒多车、速度各异**时，写入侧均速是
    /// 按车**等权**的精确值 —— 不是「最后一次覆盖」、不是「按位置插值」、
    /// 也不是「用上一步的 `v.speed`」。
    ///
    /// 构型（`dt = 1.0`，单车道 `net_with_points(…, 1, …)` ⇒ 无换道）：
    /// - A：`pos = 0`、注入 `40 m/s` ⇒ `d = 40`，区间 `(0, 40)` 含点 `10.0`；
    /// - B：`pos = 4`、注入 `10 m/s` ⇒ `d = 10`，区间 `(4, 14)` 含点 `10.0`。
    ///
    /// 期望值手算：`(40 + 10) / 2 = 25.0`（`CapturePoint::record` 的
    /// `avg = (avg_prev·(n−1) + v)/n`，n 为自增后车数）。
    ///
    /// 可失败性（三条变异各自死法）：
    /// - 速度实参换常量 `12345.0` ⇒ `avg = 12345.0` ≠ 25.0；
    /// - 速度实参换 `v.speed`（上一步速度，`put_car` 默认 20.0）⇒ `avg = 20.0` ≠ 25.0；
    /// - 「最后一次覆盖」⇒ `avg = 10.0` ≠ 25.0。
    #[test]
    fn c4_same_second_average_uses_this_step_speed_per_vehicle() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 10.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "A", 1, 1, 0.0);
        put_car(&mut sim, "B", 1, 1, 4.0);

        if let Some(a) = sim.vehicles.get_mut("A") {
            a.inject_next_speed = Some(40.0);
        }
        if let Some(b) = sim.vehicles.get_mut("B") {
            b.inject_next_speed = Some(10.0);
        }
        sim.step();

        // 前置：两车的 `d` 真的按各自注入速度算出（否则本测试的算术前提不成立）
        let pos_a = sim.vehicles.get("A").expect("A 在网").pos;
        let pos_b = sim.vehicles.get("B").expect("B 在网").pos;
        assert!((pos_a - 40.0).abs() < 1e-9, "前置：A 本步 d = 40 × 1.0 = 40，实得 {pos_a}");
        assert!((pos_b - 14.0).abs() < 1e-9, "前置：B 本步 d = 4 + 10 × 1.0 = 14，实得 {pos_b}");

        let p = sim.detector.point(7).expect("采集点在表内");
        assert_eq!(p.num_at(1), 2, "两车本步都跨过点 ⇒ 同秒记 2 辆");
        assert_eq!(
            p.avg_at(1),
            Some(25.0),
            "同秒按车等权均速必须精确为 (40+10)/2 = 25.0（覆盖型实现得 10.0、\
             用上一步速度得 20.0、常量速度得该常量）"
        );
    }

    /// 验收 2（AC2 · SC6 归零）：样本存在后 `reset()` ⇒ 计数归零、均速无值，
    /// 且 `id_list()` 仍是**当前路网**的采集点集合（不累积）。
    ///
    /// 源码依据：原版每次 `start` 造全新实体，旧实体连同两张统计表一起被丢弃
    /// （`CONSENSUS.md` §2.2 推论 A）。协议层的 `-1.0` 是「窗口总车数为 0」的产物，
    /// 状态层只回答「无值」⇒ 这里断言 `avg_at == None`。
    #[test]
    fn ac2_reset_zeroes_samples_but_keeps_current_points() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);
        step_with_speed(&mut sim, "C1", 30.0);
        step_with_speed(&mut sim, "C1", 30.0);
        assert!(
            sim.detector.point(7).expect("点 7").num_at(2) >= 1,
            "前置：reset 前必须已有样本（否则本测试恒绿）"
        );

        sim.reset();

        let p = sim.detector.point(7).expect("reset 后采集点仍在表内（id 集合 = 当前路网）");
        for sec in 0..=3 {
            assert_eq!(p.num_at(sec), 0, "reset 后第 {sec} 秒车数必须归零");
            assert_eq!(p.avg_at(sec), None, "reset 后第 {sec} 秒不得留均速");
        }
        assert_eq!(sim.detector.id_list(), vec![7], "不累积：id 集合 = 当前路网采集点集合");
    }

    /// 验收 3（AC3 · SC7 · **承重**）：一步跨两点，两点**各记一次**。
    ///
    /// 构型算式（票面写死，不复用实现表达式）：
    /// `d = next_speed × dt = 30.0 × 1.0 = 30.0 m`，硬要求 `d > (loc_b − loc_a) = 20.0 − 10.0 = 10.0 m`
    /// ⇒ 一步 `[0, 30)` 同时覆盖 `10.0` 与 `20.0`。
    /// **`end` 是开区间**：点不得放在 `pos + d = 30.0` 上，故取 `10.0` / `20.0`。
    ///
    /// 「首命中即 return」的实现第二点恒为 0 ⇒ 必红。
    #[test]
    fn ac3_one_step_across_two_points_records_both() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 10.0), (8, 1, 1, 20.0)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 30.0);

        let pos = sim.vehicles.get("C1").expect("车在网").pos;
        assert!(
            (pos - 30.0).abs() < 1e-9,
            "前置：本步 d = 30.0 × 1.0 = 30.0 m（N 步后 pos = 30.0），实得 {pos}"
        );
        assert!(30.0 > 20.0 - 10.0, "前置：构型成立 d > (loc_b − loc_a)");

        let a = sim.detector.point(7).expect("点 a（loc=10.0）");
        let b = sim.detector.point(8).expect("点 b（loc=20.0）");
        assert_eq!(a.num_at(1), 1, "点 a 必须被记 1 次");
        assert_eq!(
            b.num_at(1),
            1,
            "点 b 也必须被记 1 次（桶内首命中即 return 的实现 ⇒ b 恒 0 ⇒ 红）"
        );
        assert_eq!(a.avg_at(1), b.avg_at(1), "同一步两点均速必须相等");
    }

    /// TD-100：`has_moved` 的 `NaN` 口径 —— **锁的是新语义，不是旧守卫的语义**。
    ///
    /// 旧守卫 `step_len <= 0.01` 在 `NaN` 上为假 ⇒ **不**早退 ⇒ 仍产样本；
    /// 本谓词 `has_moved(NaN)` 为假 ⇒ **早退** ⇒ 不产样本。方向相反，所以这条断言
    /// 不能当成「与旧行为一致」的回归锁 —— 它是**新**口径的显式声明。
    ///
    /// 期望值来源：`NaN` 与任何数做 `<` / `<=` / `>` / `>=` 都为假，是 IEEE-754 的定义，
    /// 不由被测实现反算 ⇒ `has_moved(NaN)` 必为 `false`。
    ///
    /// 附带锁「严格大于」：`MIN_MOVE_FOR_SAMPLE` 的语义是**超过它**才算动，
    /// 把实现改成 `>=` 时第二条断言会红（这是本票唯一可测的行为边界 ——
    /// 票面〈可失败性说明〉明确本票行为零改动、判据力来自这里的等值点）。
    #[test]
    fn has_moved_reports_nan_as_not_moved() {
        assert!(
            !has_moved(f64::NAN),
            "NaN 与任何数比较都为假 ⇒ 判「没动」（新语义 = 早退不产样本；旧守卫在 NaN 上是不早退）"
        );
        // 等值点不算动：`>` 改成 `>=` 时此处必红
        assert!(
            !has_moved(MIN_MOVE_FOR_SAMPLE),
            "恰等于 MIN_MOVE_FOR_SAMPLE（0.01）不算移动（语义是严格大于）"
        );
        assert!(
            has_moved(MIN_MOVE_FOR_SAMPLE + 1e-12),
            "略超 MIN_MOVE_FOR_SAMPLE 就算移动"
        );
        // 负位移（倒车/数值噪声）同样判没动
        assert!(!has_moved(-1.0), "负位移判没动");
    }

    /// 验收 4（AC4）：`has_moved` 守卫（`step_len > MIN_MOVE_FOR_SAMPLE` = `0.01`）
    /// —— `d = 0.005 m` 的一步**不产生任何样本**。
    ///
    /// 构型：`speed = 0.05`、`dt = 0.1` ⇒ `d = 0.005 m ≤ 0.01`。
    /// **明确不用静止车**：`d == 0` 时区间 `[pos, pos)` 天然空集，断言恒绿（无判据力）。
    /// 为此额外断言「车确实越过了该点」，证明「不记」是守卫拦下的，不是没走到。
    #[test]
    fn ac4_step_below_guard_produces_no_sample() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 0.002)]);
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        for _ in 0..12 {
            step_with_speed(&mut sim, "C1", 0.05);
        }

        let pos = sim.vehicles.get("C1").expect("车在网").pos;
        assert!(
            pos > 0.002,
            "前提：12 步 × 0.005 m 已越过 0.002（实得 pos={pos}）；否则本测试没有判据力"
        );
        assert!(
            (pos - 0.06).abs() < 1e-9,
            "前置：每步 d = 0.05 × 0.1 = 0.005 m ⇒ 12 步共 0.06 m，实得 {pos}"
        );

        let p = sim.detector.point(7).expect("点在表");
        for sec in 0..=2 {
            assert_eq!(
                p.num_at(sec),
                0,
                "d = 0.005 ≤ 0.01 ⇒ 第 {sec} 秒不得有任何样本（守卫失效则此处必红）"
            );
        }
    }

    /// 验收 5（AC5）：跨节点支只采 `(pos_before, road_len)`，**连接器上不采样**。
    ///
    /// 构型：路 1 长 1000 m，连接器 `1→2` 长 10 m。点 A `@ 999.0`（路 1）、
    /// 点 B `@ 5.0`（路 2）。车在 `995.0`、注入 `60 m/s`、`dt = 0.1`
    /// ⇒ `d = 6.0 m > remaining = 5.0 m` ⇒ 走跨节点支：
    /// - 区间 `(995.0, 1000.0)` 含 `999.0` ⇒ **A 记 1 次**；
    /// - 本步进入连接器相位 ⇒ **B 本步不记**（连接器段不采样，假设 A2）。
    #[test]
    fn ac5_crossing_node_samples_up_to_road_end_only() {
        let mut net = mandatory_net();
        // 点 A `@ 999.0`（路 1 车道 1）、点 B `@ 5.0`（路 2 车道 1）；名称由
        // `capture_point` 按 `dc_no` 派生（票 21 收敛，`dc_name` 不参与采样判定）。
        net.capture_points = vec![
            crate::network::capture_point(7, 1, 1, 999.0),
            crate::network::capture_point(8, 2, 1, 5.0),
        ];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "C1", 1, 1, 995.0);
        // `next_conn` 的第一句是 `let ne = *route.first()?` ⇒ 空 `route` 直接返回 `None`
        // （车会被判「驶出路网」并移除），故必须给出下一路段，否则本测试测不到跨节点支。
        if let Some(v) = sim.vehicles.get_mut("C1") {
            v.route = vec![2];
        }

        step_with_speed(&mut sim, "C1", 60.0);

        let v = sim.vehicles.get("C1").expect("车在网");
        assert!(
            v.conn.is_some(),
            "前提：d = 60 × 0.1 = 6.0 m > remaining = 5.0 m ⇒ 本步必须已进连接器相位"
        );

        let a0 = sim.detector.point(7).expect("点 A（loc=999.0）").num_at(0);
        let b0 = sim.detector.point(8).expect("点 B（loc=5.0）").num_at(0);
        assert_eq!(a0, 1, "路 1 末端附近的点必须被记 1 次（区间 (995, 1000) 含 999）");
        assert_eq!(b0, 0, "连接器相位不采样 ⇒ 下游路段的点本步不得被记");

        // 第 2 步：车**已在连接器相位**（`v.conn == Some`），再走 6.0 m 仍未落地
        // （进度 1.0 + 6.0 = 7.0 < conn_len 10.0）。连接器段不采样 ⇒ B 仍不得被记，
        // 且 A 也不得因「又走了一步」被重复计数。
        // 这一步是本条判据的关键：只有真的跑在连接器相位上，「连接器不采样」才有判据力
        // （否则该子句靠「本步根本没有采样」蒙过去，恒绿）。
        step_with_speed(&mut sim, "C1", 60.0);
        let (in_conn, pos) = {
            let v = sim.vehicles.get("C1").expect("车在网");
            (v.conn.is_some(), v.pos)
        };
        assert!(in_conn, "前提：第 2 步仍在连接器相位内（未落地）");
        assert!(
            pos < 0.0,
            "前置：连接器相位 `pos` 为负（pos = 进度 − 长度 = 7.0 − 10.0 = −3.0），实得 {pos}"
        );
        let b1 = sim.detector.point(8).expect("点 B").num_at(0);
        let a1 = sim.detector.point(7).expect("点 A").num_at(0);
        assert_eq!(b1, 0, "连接器上不采样 ⇒ 下游点必须仍为 0（连接器采样则此处必红）");
        assert_eq!(a1, 1, "连接器相位不得重复计本路段点");
    }

    /// AC3（T-419 / C2 缺口 1）：**驶出路网那一步**必须采样到路段末端。
    ///
    /// 原版 `UpdateVehicleLocation:183-213` 的次序是 **先** `throughLane`（内部 `:404` 采样）
    /// **后**判 `getNextConnection() == null` ⇒ 末段 `(pos_before, road_len)` 落在采样并集内。
    /// 本实现的 `next_hop` 为 `None` 支修复前在 `continue` 前零采样 ⇒ 末端采集点静默少计
    /// （评审探针 F1：单点 `num = 0`；放大构型 `@999.5` 只记 `1/20`）。
    ///
    /// 构型：路段长 `100`、点 `@99.5`、车 `pos = 0`、`dt = 1.0`、注入 `120 m/s`
    /// ⇒ `d = 120 > remaining = 100` ⇒ 一步驶出路网，区间 `(0, 100)` 含 `99.5`。
    ///
    /// 可失败性：把新加的采样注释掉 ⇒ `num_at(1) == 0` ⇒ 红。
    #[test]
    fn ac3_exit_step_samples_up_to_road_end() {
        let net = net_with_points(100.0, 1, &[(7, 1, 1, 99.5)]);
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);

        step_with_speed(&mut sim, "C1", 120.0);

        assert!(
            sim.vehicles.get("C1").is_none(),
            "前提：d = 120 > remaining = 100 且无下一连接 ⇒ 本步必须已驶出路网被移除"
        );
        let p = sim.detector.point(7).expect("采集点在表内");
        assert_eq!(
            p.num_at(1),
            1,
            "驶出那一步走完了 `(0, 100)`，末端点 99.5 在区间内 ⇒ 必须记 1 次\
             （该支不采样时恒 0 ⇒ 红）"
        );
        assert_eq!(
            p.avg_at(1),
            Some(120.0),
            "溢出/末段样本的速度值同样取本步的 `next_speed`（120.0），不是上一步的 20.0"
        );
    }

    /// AC4（T-419 / C2 缺口 2）：**一步走完连接器并落到下游边**时，溢出段必须在新边上采样。
    ///
    /// 原版 `:104` 的 `while (dis > 0.01)` 在 `:195` 处**不 break** ⇒ 落地后剩余里程继续按
    /// 新路段的 `throughLane` 走一遍（`:185`）⇒ 新边上 `(0, overflow)` 的采集点被采样。
    /// 修复前本实现只在 `landed` 时写 `stat_enter_edge`，溢出段零采样
    /// （评审探针 F4：下游点 `num = 0`）。
    ///
    /// 构型：路 1 长 `1000` + 连接器 `1→2` 长 `10` + 路 2；车 `pos = 995`、`dt = 1.0`、
    /// 注入 `60 m/s` ⇒ `d = 60 > remaining = 5`，`progress = 55 ≥ conn_len = 10` ⇒ 落地，
    /// 新边 `pos = 55 − 10 = 45` ⇒ 新边区间 `(0, 45)` 含点 B `@5.0`。
    ///
    /// 可失败性：删掉 `landed` 支里新加的采样 ⇒ `B.num_at(1) == 0` ⇒ 红。
    #[test]
    fn ac4_landing_step_samples_overflow_on_downstream_edge() {
        let mut net = mandatory_net();
        // 点 A `@ 999.0`（路 1 车道 1）、点 B `@ 5.0`（路 2 车道 1）；名称由
        // `capture_point` 按 `dc_no` 派生（票 21 收敛，`dc_name` 不参与采样判定）。
        net.capture_points = vec![
            crate::network::capture_point(7, 1, 1, 999.0),
            crate::network::capture_point(8, 2, 1, 5.0),
        ];
        let mut sim = Simulator::new(net, 1.0);
        put_car(&mut sim, "C1", 1, 1, 995.0);
        if let Some(v) = sim.vehicles.get_mut("C1") {
            v.route = vec![2];
        }

        step_with_speed(&mut sim, "C1", 60.0);

        let (landed, edge, pos) = {
            let v = sim.vehicles.get("C1").expect("车在网");
            (v.conn.is_none(), v.edge, v.pos)
        };
        assert!(
            landed,
            "前提：progress = 60 − 5 = 55 ≥ conn_len = 10 ⇒ 本步走完整个连接器并落地"
        );
        assert_eq!(edge, 2, "前提：已落到下游路 2");
        assert!((pos - 45.0).abs() < 1e-9, "前置：新边 pos = 55 − 10 = 45，实得 {pos}");

        assert_eq!(
            sim.detector.point(7).expect("点 A（路 1 @999）").num_at(1),
            1,
            "本路段末端点照旧被钩子②记一次"
        );
        assert_eq!(
            sim.detector.point(8).expect("点 B（路 2 @5）").num_at(1),
            1,
            "溢出段 (0, 45) 含 5.0 ⇒ 下游边上的点必须记 1 次\
             （`landed` 支不采样时恒 0 ⇒ 红）"
        );
    }

    /// 验收 6（AC6）：`reset()` 后的表与「新构造同路网 `Simulator`」等价 ——
    /// 防「只清样本不清索引」或「只重建索引不清样本」的半套复位。
    #[test]
    fn ac6_reset_equals_freshly_constructed_simulator() {
        let net = net_with_points(1000.0, 1, &[(7, 1, 1, 50.0), (8, 1, 1, 150.0)]);
        let mut sim = Simulator::new(net.clone(), 1.0);
        put_car(&mut sim, "C1", 1, 1, 0.0);
        step_with_speed(&mut sim, "C1", 30.0);
        step_with_speed(&mut sim, "C1", 30.0);
        assert!(
            sim.detector.point(7).expect("点 7").num_at(2) >= 1,
            "前置：reset 前已有样本（否则本测试恒绿）"
        );

        sim.reset();
        let fresh = Simulator::new(net, 1.0);

        assert_eq!(
            sim.detector.id_list(),
            fresh.detector.id_list(),
            "reset 后 id 集合必须与新构造一致（只清一半会在此红）"
        );
        assert_eq!(sim.detector.id_list(), vec![7, 8], "id 集合 = 当前路网采集点集合，升序");
        for id in sim.detector.id_list() {
            let a = sim.detector.point(id).expect("点");
            let b = fresh.detector.point(id).expect("点");
            for sec in 0..=3 {
                assert_eq!(a.num_at(sec), 0, "reset 后 id={id} 第 {sec} 秒车数必须为 0");
                assert_eq!(a.num_at(sec), b.num_at(sec), "id={id} sec={sec} 与新构造一致");
                assert_eq!(a.avg_at(sec), b.avg_at(sec), "id={id} sec={sec} 均速与新构造一致");
                assert_eq!(a.avg_at(sec), None, "reset 后不得留均速");
            }
        }
    }

    /// 验收 7（AC7 · G1 结构性前提）：无 `<dataCapturePoints>` 的路网 ⇒ 表恒空，
    /// 且跑仿真**不会把表建起来**（钩子每步走 `is_empty()` 快路径，不建表、不碰车辆字段）。
    ///
    /// 这条让 G1（AC8）从「碰巧没变」变成「结构上不可能变」。
    /// 用合成路网（`volume > 0` 有自然投放）以保证这 100 步里**确实有车在跑**，
    /// 否则钩子根本没被行使，断言就没有判据力。
    #[test]
    fn ac7_network_without_points_keeps_table_empty_throughout() {
        let net = straight_net(1, 300.0, 2, 20.0);
        assert!(net.capture_points.is_empty(), "前置：本 fixture 无采集点段");
        let mut sim = Simulator::new(net, 0.1);
        assert!(sim.detector.is_empty(), "无采集点 ⇒ 表为空");
        assert!(sim.detector.id_list().is_empty());

        for _ in 0..100 {
            sim.step();
        }

        assert!(
            !sim.vehicles.is_empty(),
            "前提：100 步里确实有车在跑（否则钩子未被行使 ⇒ 本测试恒绿）"
        );
        assert!(
            sim.detector.is_empty(),
            "空表不得因跑仿真被建起来（`is_empty()` 快路径 = 默认路径零成本）"
        );
        assert!(sim.detector.id_list().is_empty(), "id 列表必须始终为空");
    }

