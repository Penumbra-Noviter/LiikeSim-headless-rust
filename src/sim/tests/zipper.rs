    /// 三态接线：未设 / `=0` / `=abc` / `=-3` ⇒ 字段 0（现行为）；`=15` ⇒ 字段 15。
    ///
    /// 期望值来自票面〈坏输入语义〉（未设/非法/`≤0` ⇒ 现行为，`0` = 显式关闭），
    /// **不来自实现表达式**。用注入 lookup 构造配置，不写进程环境。
    #[test]
    fn zip_release_frames_config_tristate_semantics() {
        for raw in [None, Some("0"), Some("abc"), Some("-3")] {
            let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", raw)]);
            assert_eq!(
                sim.cfg.zip_release_frames, 0,
                "LS_ZIP_RELEASE_FRAMES={raw:?} 必须落回现行为（0）"
            );
        }
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("15"))]);
        assert_eq!(sim.cfg.zip_release_frames, 15, "=15 ⇒ 规则以 N=15 生效");

        // 极端值不 panic，且都落在「仍是同一个开关」的合法域内（期望值 = 票面的夹取语义）。
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("300"))]);
        assert_eq!(sim.cfg.zip_release_frames, 255, "=300 ⇒ 饱和到 u8 上界");
        let sim = sim_with_config(&[("LS_ZIP_RELEASE_FRAMES", Some("0.5"))]);
        assert_eq!(sim.cfg.zip_release_frames, 1, "=0.5 ⇒ 四舍五入到 1");
    }

    /// ① `N=0`（未设）⇒ 同一场景仍被压到 **0**。
    ///
    /// 末速手算：`min(cur 0.7, zipped 0) = 0`（见上方场景注释）。
    /// 这条同时是「接线不是恒真」的对照：若释放规则漏了「N>0」这道门，本断言会红。
    #[test]
    fn zip_release_off_still_caps_to_zero() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", None)], 6.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "默认关 ⇒ 合流站照旧压到 0；非 0 说明释放规则在默认下生效了（G1 会红）"
        );
        assert_eq!(sim.stats.zip_release_hit, 0, "默认关时诊断计数恒 0");
    }

    /// ② `N=10` 且本车已停 10 帧、伙伴速度 6 m/s ⇒ **末速 > 0**（放行）。
    ///
    /// 末速手算：释放后合流站输出 `min(cur 0.7, 伙伴 6.0) = 0.7` ⇒ 末速 0.7（不是「随便 >0」）。
    /// 0.7 = `max_accel 7.0 × dt 0.1`，即从静止起步一步的自由流值——伙伴更快时不额外压它。
    #[test]
    fn zip_release_after_n_frames_with_moving_partner() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("10"))], 6.0);
        sim.step();
        let speed = sim.vehicles["beta"].speed;
        assert!(
            speed > 0.0,
            "已停 10 帧且伙伴在动 ⇒ 必须放行，实得 {speed}（仍为 0 = 规则没生效）"
        );
        assert!(
            (speed - 0.7).abs() < 1e-9,
            "末速应为 min(cur 0.7, 伙伴 6.0) = 0.7，实得 {speed}"
        );
        assert_eq!(sim.stats.zip_release_hit, 1, "绑定场景下诊断计数 +1");
    }

    /// ③ `N=10` 且本车已停 10 帧、伙伴速度 **0** ⇒ 仍为 **0**（真队列不松）。
    ///
    /// 这条守的是「只对『合流伙伴在动』放行」这个守卫：删掉 `pred_speed > 0` 后本断言会红。
    #[test]
    fn zip_release_keeps_capping_when_partner_is_stopped() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("10"))], 0.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "伙伴停着 = 真队列，不得放行"
        );
        assert_eq!(sim.stats.zip_release_hit, 0, "未绑定 ⇒ 诊断计数 0");
    }

    /// ④ `N=15` 而本车只停了 10 帧 ⇒ 不满足帧数门槛 ⇒ 仍为 0。
    ///
    /// 这条守的是「`>= N` 的边界方向」：若写成 `count >= N - 1` 或比较反了，本断言会红；
    /// 同时它证明断言的是**同一场景下的末速差异**，不只是配置字段值。
    #[test]
    fn zip_release_requires_reaching_n_frames() {
        let mut sim = zip_release_scenario(&[("LS_ZIP_RELEASE_FRAMES", Some("15"))], 6.0);
        sim.step();
        assert_eq!(
            sim.vehicles["beta"].speed, 0.0,
            "只停 10 帧 < N=15 ⇒ 不得放行"
        );
        assert_eq!(sim.stats.zip_release_hit, 0);
    }

    /// 票面验收 1：红灯进口的车**不出现**在 `zipper_constraints` 的键里（锚 `zipper_constraints`）。
    ///
    /// 构型（路段长 300、连接器长 10、车长 5、`zip_extra_gap` 默认 5）：
    /// * `green_ahead`（edge1，灯位 1 = 绿）`pos = 295` ⇒ `s = 5 + 10 = 15`
    /// * `red_car`（edge2，灯位 2 = 红）`pos = 290` ⇒ `s = 10 + 10 = 20`
    /// * `green_behind`（edge1，灯位 1 = 绿）`pos = 275` ⇒ `s = 25 + 10 = 35`（`到路段末端 25 ≤ 30` 进标定进口区）
    ///
    /// 过滤前排序 `15 → 20 → 35` ⇒ 两条约束（`red_car` 拿 `green_ahead` 的、`green_behind` 拿 `red_car` 的）；
    /// 滤掉红灯后剩 `15 → 35` ⇒ **仅一条**约束，且 `gap = (35 − 15) − 5 − zip_extra_gap = 10`。
    /// 该 `gap` 与「`red_car` 仍在队里」时的值（`35 − 20 − 5 − 5 = 5`）不同 ⇒ 断言同时锁住
    /// 「被剔除的车既不能自己是键、也不能当别人的虚拟前车」。
    #[test]
    fn zipper_ignores_red_connectors() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        put_car(&mut sim, "green_ahead", 1, 1, 295.0);
        put_car(&mut sim, "red_car", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut sim, id);
        }

        let out = sim.zipper_constraints();
        assert!(
            !out.contains_key("red_car"),
            "红灯连接器（灯位 2）的进口车不得进合流组：{out:?}"
        );
        assert_eq!(out.len(), 1, "滤掉红灯后只剩 green_behind 一条约束：{out:?}");
        let (gap, ..) = out["green_behind"];
        let expected = (35.0 - 15.0) - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!(
            (gap - expected).abs() < 1e-9,
            "green_behind 的虚拟前车必须是 green_ahead（不是被剔除的 red_car）\
             ⇒ gap = 20 − 5 − extra = {expected}，实得 {gap}"
        );
    }

    /// 票面验收 2：同构型**全绿** ⇒ 两进口的车都在约束表里，且条目与「无信控」版**逐元素相等**。
    ///
    /// 判据取「与同一拓扑的**无信控** `zipper_net` 场景逐项相减差为 0」，而不是硬编码期望值：
    /// 全绿时过滤必须**完全不可观测**（这是 G1 在单测层的镜像，共识 §5.4「zipper 绿灯过滤」行）。
    /// 硬编码单个 `gap` 只能锁住一个数，锁不住「键集合 + 全部条目值都相同」。
    ///
    /// 布置与 [`zipper_ignores_red_connectors`] 相同的三车，但两连接器都绿（`"GG"`）。
    #[test]
    fn zipper_keeps_all_when_green() {
        // 基线：同一拓扑、连接器无灯位（`link_index: 0`）⇒ `light_of` 恒 `None` ⇒ 过滤恒不生效。
        let mut base = Simulator::new(zipper_net(), 0.1);
        put_car(&mut base, "green_ahead", 1, 1, 295.0);
        put_car(&mut base, "red_car", 2, 1, 290.0);
        put_car(&mut base, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut base, id);
        }
        let base_out = base.zipper_constraints();

        let mut sim = Simulator::new(zipper_gated_net("GG"), 0.1);
        put_car(&mut sim, "green_ahead", 1, 1, 295.0);
        put_car(&mut sim, "red_car", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 1, 1, 275.0);
        for id in ["green_ahead", "red_car", "green_behind"] {
            route_to_3(&mut sim, id);
        }
        let out = sim.zipper_constraints();

        // 前提：本构型确实产生 2 条约束（15 → 20 → 35 的两次相邻对），否则「逐元素相等」是空断言
        assert_eq!(base_out.len(), 2, "手算前提：无信控基线应产生 2 条约束：{base_out:?}");
        assert_eq!(out.len(), 2, "全绿 ⇒ 过滤惰性，条目数不变：{out:?}");

        let mut keys_base: Vec<&String> = base_out.keys().collect();
        let mut keys: Vec<&String> = out.keys().collect();
        keys_base.sort();
        keys.sort();
        assert_eq!(keys, keys_base, "全绿 ⇒ 键集合与无信控基线逐元素相同");

        for (id, &(gap_b, speed_b, decel_b)) in &base_out {
            let (gap, speed, decel) = out[id];
            assert!(
                (gap - gap_b).abs() < 1e-12
                    && (speed - speed_b).abs() < 1e-12
                    && (decel - decel_b).abs() < 1e-12,
                "{id}: 全绿时过滤必须逐元素不可观测，基线 ({gap_b}, {speed_b}, {decel_b}) \
                 vs 实得 ({gap}, {speed}, {decel})"
            );
        }
    }

    /// 票面验收 3：红灯过滤后组内**仅剩 1 辆** ⇒ 该车无约束条目，且不 panic / 不越界索引。
    ///
    /// 源码字面判据（`zipperMergeVehicles:107`）：`if (zipperMergeConnections.size() <= 1) continue;`
    /// —— 组内只剩一个**连接器**时整段跳过。本实现用的是「剔除后组内只剩 1 辆车 ⇒
    /// `windows(2)` 自然不产出」的等价表达（既有语义，不加特判）。
    ///
    /// 构型：edge1（灯位 1 = 绿）1 辆、edge2（灯位 2 = 红）1 辆 ⇒ 滤掉红灯后组内 1 辆。
    /// **同时**锁住「只剩 1 辆时不得退化成自比自」（若实现把 `windows(2)` 写成
    /// `windows(1)` 或对单元素组补一条自约束，`out` 会非空）。
    #[test]
    fn zipper_skips_when_filter_leaves_one() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        put_car(&mut sim, "only_green", 1, 1, 295.0);
        put_car(&mut sim, "red_only", 2, 1, 290.0);
        route_to_3(&mut sim, "only_green");
        route_to_3(&mut sim, "red_only");

        let out = sim.zipper_constraints();
        assert!(
            out.is_empty(),
            "红灯进口被剔除后组内只剩 1 辆 ⇒ 整段跳过、无任何约束条目：{out:?}"
        );
        assert!(!out.contains_key("only_green"), "组内唯一剩下的车不得有自约束条目");
        assert!(!out.contains_key("red_only"), "被剔除的车不得有条目");
    }

    /// 票面验收 1 的**第二处收录点**：已经在连接器上的车，其所在连接器非绿 ⇒ 同样剔除。
    ///
    /// 源码把两处收录写在同一段里（`zipperMergeVehicles:111-123`）：先在
    /// `intersectionVehicles`（连接器/节点上的车）里挑 `zipperMergeConnections.contains(nextConnection)`
    /// 的，再按连接器逐条收进口车道尾部的车。**两处都必须过绿灯过滤**，
    /// 只滤进口、不滤连接器中 ⇒ 红灯期间匝道车仍会与主线车互相礼让（票面 What to build 的核心行为）。
    ///
    /// 构型：两辆车都已在 `edge3 lane1` 的**连接器内**（`pos = 进度 − 连接器长`，负数）：
    /// * `conn_green`：来自 edge1（灯位 1 = 绿），`pos = -5` ⇒ `s = 5`
    /// * `conn_red`：来自 edge2（灯位 2 = 红），`pos = -15` ⇒ `s = 15`
    ///
    /// 不过滤时排序 `5 → 15` ⇒ `conn_red` 拿到 `gap = 10 − 5 − extra = 0`；
    /// 滤掉红灯后组内只剩 1 辆 ⇒ 表空。
    #[test]
    fn zipper_ignores_red_connector_vehicles() {
        let mut sim = Simulator::new(zipper_gated_net("GR"), 0.1);
        for (id, from_edge, pos) in [("conn_green", 1, -5.0), ("conn_red", 2, -15.0)] {
            put_car(&mut sim, id, 3, 1, pos);
            let v = sim.vehicles.get_mut(id).expect("车在网");
            v.conn = Some(Conn { from_edge, from_lane: 1, to_edge: 3, to_lane: 1, len: 10.0 });
        }

        let out = sim.zipper_constraints();
        assert!(
            !out.contains_key("conn_red"),
            "已驶入红灯连接器的车不得进合流组：{out:?}"
        );
        assert!(out.is_empty(), "滤掉红灯后组内只剩 1 辆 ⇒ 整段跳过：{out:?}");
    }

    /// `LS_CONN_LEADER_SAME_CONN`：连接器相的「同车道前车」只认**同一条**连接器的车。
    ///
    /// 构型：`me` 来自连接器 `(1,1)→(3,1)`、进度 10（`pos = -10`）；
    /// `other` 来自**另一条** `(2,1)→(3,1)`、进度 3（`pos = -3`，更靠近连接器末端）；
    /// `same` 来自 `me` 的同一条连接器、进度 1（`pos = -1`）。索引键同为 `(3,1)`。
    ///
    /// 手算（车长 5 ⇒ 半车长之和 5；同车道跟驰**不减** zip 的 5 m）：
    /// * 开关关（现行为）：最近前车是 `other` ⇒ `gap = (−3 − −10) − 5 = **2**`；
    /// * 开关开：`other` 属另一条连接器 ⇒ 跳过 ⇒ 前车变 `same` ⇒ `gap = (−1 − −10) − 5 = **4**`。
    ///
    /// **变异判据**：把 `leader_vehicle_in_lane` 里的 `skip` 分支删掉（或恒 `false`），
    /// 「开」分支会退回 `other`（gap 2）⇒ 断言变红。这保证测试测的是门控本身，不是别的路径。
    #[test]
    fn conn_leader_same_conn_hides_the_other_connector() {
        fn build(on: bool, with_same: bool) -> Simulator {
            let mut sim = Simulator::new(zipper_gated_net("GG"), 0.1);
            // 直接改配置，不写进程环境（TD-08：进程级 set_var 会污染并行测试）
            sim.cfg.conn_leader_same_conn = on;
            for (id, from_edge, pos) in [("me", 1, -10.0), ("other", 2, -3.0), ("same", 1, -1.0)] {
                if id == "same" && !with_same {
                    continue;
                }
                put_car(&mut sim, id, 3, 1, pos);
                let v = sim.vehicles.get_mut(id).expect("车在网");
                v.conn = Some(Conn { from_edge, from_lane: 1, to_edge: 3, to_lane: 1, len: 10.0 });
            }
            sim
        }

        let off = build(false, true);
        let (gap_off, ..) = off
            .leader_in_lane(&off.build_lane_index(), 3, 1, -10.0, "me")
            .expect("关：跨连接器的 other 应被当作前车");
        assert!((gap_off - 2.0).abs() < 1e-9, "关：gap 应为 2（other 在 pos=-3），实际 {gap_off}");

        let on = build(true, true);
        let (gap_on, ..) = on
            .leader_in_lane(&on.build_lane_index(), 3, 1, -10.0, "me")
            .expect("开：应看到同连接器的 same");
        assert!((gap_on - 4.0).abs() < 1e-9, "开：gap 应为 4（same 在 pos=-1），实际 {gap_on}");

        let on_only_other = build(true, false);
        assert!(
            on_only_other
                .leader_in_lane(&on_only_other.build_lane_index(), 3, 1, -10.0, "me")
                .is_none(),
            "开：只有另一条连接器的车时不得把它当前车"
        );

        let off_only_other = build(false, false);
        assert!(
            off_only_other
                .leader_in_lane(&off_only_other.build_lane_index(), 3, 1, -10.0, "me")
                .is_some(),
            "关：另一条连接器的车仍是前车（默认行为必须与改动前一致）"
        );
    }

    /// 票面验收 5：本路网构型（全绿、`RdConnector` 不在合流组）⇒ 键集合与条目值**逐项相等**。
    ///
    /// 判据：同一拓扑跑两遍 —— 一遍保留真实灯位号（过滤生效但应当惰性），一遍把灯位清 0
    /// （等价于本票之前的代码：`light_of` 恒 `None`）。两者必须**逐元素相同**。
    /// 这直接对应 G1 的结构性前提（共识 §5.4「zipper 绿灯过滤：全绿 ⇒ 过滤后集合与原集合逐元素相同」）。
    ///
    /// 同时锁住 `RdConnector` 不参与：合流点只应有 1 个，`approaches` 只含两条 `Connection` 的进口。
    #[test]
    fn zipper_inert_on_default_network() {
        let mut before = Simulator::new(highm_topology_net(false), 0.1);
        let mut after = Simulator::new(highm_topology_net(true), 0.1);

        // 前提 ①：本路网只有一个合流点（节点 2 → 4-2），两条进口都是 `Connection`
        assert_eq!(after.merge_control.merges().len(), 1, "本路网唯一合流点：{:?}", after.merge_control.merges());
        let m = &after.merge_control.merges()[0];
        assert_eq!((m.to_edge, m.to_lane), (4, 2), "合流点目标车道");
        let mut approaches = m.approaches.clone();
        approaches.sort_unstable();
        assert_eq!(approaches, vec![(3, 2), (3, 3)], "RdConnector（2→3）不得进合流组");

        // 前提 ②：全绿相位下这两条连接器都在合流组里（不是「因为查不到灯而惰性」）
        for c in after.net.connectors.iter().filter(|c| c.to_edge == 4) {
            assert_eq!(after.signals.light_of(c), Some(Light::Green),
                       "本路网全绿：{}→{} 必须查到 Green", c.from_edge, c.to_edge);
        }

        // 布置：两条进口各一辆（都在标定进口区 30 m 内），外加下游 4-2 一辆在作用区里
        for (sim, tag) in [(&mut before, "before"), (&mut after, "after")] {
            put_car(sim, "lane2", 3, 2, 280.0);
            put_car(sim, "lane3", 3, 3, 270.0);
            put_car(sim, "downstream", 4, 2, 10.0);
            for id in ["lane2", "lane3"] {
                route_to_4(sim, id);
            }
            assert!(sim.vehicles.contains_key("lane2") && sim.vehicles.contains_key("lane3"),
                    "{tag}: 前提车都在网");
        }

        let base = before.zipper_constraints();
        let out = after.zipper_constraints();
        assert!(!base.is_empty(), "手算前提：本构型必须产生非空约束表（否则逐项相等是空断言）：{base:?}");

        let mut ka: Vec<&String> = base.keys().collect();
        let mut kb: Vec<&String> = out.keys().collect();
        ka.sort();
        kb.sort();
        assert_eq!(kb, ka, "全绿 ⇒ 键集合与本票前逐项相同");
        for (id, &(gap_b, speed_b, decel_b)) in &base {
            let (gap, speed, decel) = out[id];
            assert!(
                (gap - gap_b).abs() < 1e-12
                    && (speed - speed_b).abs() < 1e-12
                    && (decel - decel_b).abs() < 1e-12,
                "{id}: 全绿时条目值必须逐项相同，本票前 ({gap_b}, {speed_b}, {decel_b}) \
                 vs 现在 ({gap}, {speed}, {decel})"
            );
        }
    }

    /// 票面验收 3：真实路网上「索引查得的下标」与「线性扫描首次命中」**逐条等价**，
    /// 且真实路网的四元组**确实唯一**（`conn_index.len() == net.connectors.len()`）。
    ///
    /// oracle 是**旧实现**（`iter().position(..)` = `.find(..)` 的下标版），期望值不由新实现反推。
    /// 两条腿：
    /// * **真实文件腿**：`NET_REAL_XML`，否则仓内 `runs/highM_decoded.xml`（`/runs` 不入库
    ///   ⇒ 新克隆/CI 上缺失）；
    /// * **fixture 腿（恒跑）**：`highm_topology_net(true)` —— 逐字取自同一真实文件的 9 条连接器
    ///   构型（见该 fixture 文档；`network.rs::real_network_connector_signal_facts_match_sample`
    ///   负责证明这份摘录没有替真实数据说话）。
    ///
    /// 判红方式：索引漏键 / 指错下标 / `connector_of_conn` 返回不是首次命中那条 /
    /// 真实数据出现重复四元组（`len` 不等 ⇒ 立即失败，**不允许**静默去重让它变绿）。
    #[test]
    fn conn_index_matches_linear_scan_on_real_network() {
        /// 对一份路网的**每一条**连接器做三项等价断言。
        fn check(sim: &Simulator, source: &str) {
            let net = &sim.net;
            assert!(!net.connectors.is_empty(), "{source}: 连接器表为空 ⇒ 逐条等价是空断言");
            for (i, c) in net.connectors.iter().enumerate() {
                let key = (c.from_edge, c.from_lane, c.to_edge, c.to_lane);
                // oracle：旧实现的线性扫描（首次命中的下标）
                let scan = net
                    .connectors
                    .iter()
                    .position(|x| (x.from_edge, x.from_lane, x.to_edge, x.to_lane) == key)
                    .expect("该连接器自己就在表里 ⇒ 扫描必然命中");
                let idx = sim
                    .merge_control
                    .conn_index_get(&key)
                    .unwrap_or_else(|| panic!("{source}: 连接器 #{i} 的四元组 {key:?} 未进索引"));
                assert_eq!(idx, scan, "{source}: {key:?} 的索引下标必须等于线性扫描首次命中");
                // 方法级：旧扫描的消费者 `connector_of_conn` 必须返回同一条
                let conn = Conn {
                    from_edge: c.from_edge,
                    from_lane: c.from_lane,
                    to_edge: c.to_edge,
                    to_lane: c.to_lane,
                    len: c.length,
                };
                let got = sim.connector_of_conn(&conn).unwrap_or_else(|| {
                    panic!("{source}: {key:?} 在表内 ⇒ 必须命中（`None` 会改变 zipper 收录行为）")
                });
                assert!(
                    std::ptr::eq(got, &net.connectors[scan]),
                    "{source}: `connector_of_conn` 必须返回线性扫描首次命中那条"
                );
            }
            assert_eq!(
                sim.merge_control.conn_index_len(),
                net.connectors.len(),
                "{source}: 真实路网的四元组必须唯一（出现重复 ⇒ 停下回报，不得静默去重）"
            );
        }

        // 腿 1：真实文件
        let file = std::env::var("NET_REAL_XML").ok().or_else(|| {
            let p = std::path::Path::new("runs/highM_decoded.xml");
            p.exists().then(|| p.to_string_lossy().into_owned())
        });
        if let Some(path) = file {
            let text = std::fs::read_to_string(&path).expect("真实路网文件可读");
            let net = crate::network::parse_network_text(&text)
                .expect("真实路网必须可解析");
            let n = net.connectors.len();
            let sim = Simulator::new(net, 0.1);
            check(&sim, &format!("file:{path}"));
            eprintln!("[conn_index] 真实文件腿：{path} ⇒ {n} 条连接器逐条等价，四元组无重复");
        }

        // 腿 2：本路网构型 fixture（恒跑；真实文件缺失时由它承担证明）
        let sim = Simulator::new(highm_topology_net(true), 0.1);
        assert_eq!(sim.net.connectors.len(), 9, "本路网构型：6 条 Connection + 3 条 RdConnector");
        check(&sim, "fixture:highm_topology_net");
        eprintln!("[conn_index] fixture 腿：本路网 9 条连接器逐条等价，四元组无重复");
    }

    /// 票面验收 4：四元组重复时 **first-wins**（= 旧 `.find()` 的首次命中），且不 panic。
    ///
    /// 旧实现取「首次命中」；若索引让后出现的覆盖先出现的，winner 会静默换人
    /// （长度/`link_index`/`kind` 都可能不同 ⇒ 合流判据随之变）。本条用「长度」当区分属性，
    /// 并用 `ptr::eq` 锁死「必须正好是下标 0 那条」。
    #[test]
    fn conn_index_first_wins_on_duplicate_quadruple() {
        let mut net = Network::default();
        for e in [1, 2] {
            net.roads.insert(e, straight_road_t102(e, 50.0, 1));
        }
        // 前两条**四元组完全相同**、仅长度不同（10.0 先出现，99.0 后出现）
        link(&mut net, 1, 2, 10.0);
        link(&mut net, 1, 2, 99.0);
        // 对照组：另一条不同四元组（去重只作用于重复键，不得吞掉别的键）
        link(&mut net, 2, 1, 5.0);

        let sim = Simulator::new(net, 0.1);
        assert_eq!(sim.net.connectors.len(), 3, "fixture 前提：3 条连接器（其中 2 条四元组重复）");
        assert_eq!(sim.merge_control.conn_index_len(), 2, "重复四元组只占 1 个 key（first-wins 去重，不是剔除）");

        let dup = Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 10.0 };
        let got = sim.connector_of_conn(&dup).expect("重复四元组仍须命中（去重不得变 None）");
        assert_eq!(got.length, 10.0, "必须返回**先出现**的那条（旧 `.find()` 语义）");
        assert!(std::ptr::eq(got, &sim.net.connectors[0]), "winner 必须正好是下标 0 那条");

        // 对照组仍按自己的下标命中
        let other = Conn { from_edge: 2, from_lane: 1, to_edge: 1, to_lane: 1, len: 5.0 };
        assert!(
            std::ptr::eq(
                sim.connector_of_conn(&other).expect("另一条四元组仍须命中"),
                &sim.net.connectors[2]
            ),
            "非重复键不受去重影响"
        );

        // AC 2 的 `None` 语义（同一条代码路径的失败分支）
        let missing = Conn { from_edge: 9, from_lane: 9, to_edge: 9, to_lane: 9, len: 0.0 };
        assert!(sim.connector_of_conn(&missing).is_none(), "查不到 ⇒ None（调用方据此不剔除）");
    }

    /// 票面验收 6（**安全 + `None` 语义**）：无映射 / `link_index == 0` / 节点不存在 /
    /// `None` 灯色 ⇒ **一律不剔除、不 panic、不越界索引**。
    ///
    /// 这是本票的头号红线：`light_of` 全程返回 `Option`，把 `None` 当红灯会把
    /// 默认路网（20 条 `link_index: 0` 的连接器 + `RdConnector`）整片误剔 ⇒ 既有 zipper
    /// 测试全红 + G1 破。五个子引用逐个构造：
    ///
    /// ① `link_index == 0`（显式「无灯位」）—— `zipper_net` fixture 的既有形态；
    /// ② 节点不存在（`node_id` 无 `<node>` / 无配时）；
    /// ③ `(node_id, link_index)` 无映射（节点有配时但该灯位不在 `phaseState` 长度内）；
    /// ④ `RdConnector`（原版无条件收录，**即便**其灯位号在灯色串里是红）；
    /// ⑤ 连接器本体在 `net.connectors` 里找不到（`connector_of_conn` 返回 `None`）。
    ///
    /// 判定口径统一取「本构型的约束表 == 同拓扑 `link_index: 0` 无信控版的约束表」：
    /// 「不剔除」= 逐项相同，比「键非空」强（既锁键集合也锁条目值）。
    #[test]
    fn zipper_gate_filter_is_safe_on_unmapped_lights() {
        /// 建一个 `zipper_gated_net` 变体并对其施加 `mutate`，返回约束表。
        fn run(states: &str, mutate: impl FnOnce(&mut Network)) -> HashMap<String, (f64, f64, f64)> {
            let mut net = zipper_gated_net(states);
            mutate(&mut net);
            let mut sim = Simulator::new(net, 0.1);
            put_car(&mut sim, "ahead", 1, 1, 295.0);
            put_car(&mut sim, "behind", 2, 1, 290.0);
            route_to_3(&mut sim, "ahead");
            route_to_3(&mut sim, "behind");
            sim.zipper_constraints()
        }

        /// 「不剔除」的断言：本构型结果必须与 `link_index: 0` 无信控基线的**同名场景**逐项相同。
        fn assert_same_as_ungated(label: &str, got: &HashMap<String, (f64, f64, f64)>,
                                 base: &HashMap<String, (f64, f64, f64)>) {
            assert_eq!(got.len(), base.len(), "{label}: 条目数必须与无信控基线相同：{got:?} vs {base:?}");
            let mut gk: Vec<&String> = got.keys().collect();
            let mut bk: Vec<&String> = base.keys().collect();
            gk.sort();
            bk.sort();
            assert_eq!(gk, bk, "{label}: 键集合必须与无信控基线相同");
            for (id, &(gap_b, speed_b, decel_b)) in base {
                let (gap, speed, decel) = got[id];
                assert!(
                    (gap - gap_b).abs() < 1e-12
                        && (speed - speed_b).abs() < 1e-12
                        && (decel - decel_b).abs() < 1e-12,
                    "{label}: {id} 条目被改动（基线 ({gap_b}, {speed_b}, {decel_b}) vs 实得 ({gap}, {speed}, {decel})）"
                );
            }
        }

        // 基线：全红构型但把两条连接器的灯位清 0 ⇒ `light_of` 恒 None ⇒ 两车都在组里、产生 1 条约束
        let base = run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.link_index = 0;
            }
        });
        assert_eq!(base.len(), 1, "手算前提：两车相距 5 m ⇒ 1 条约束：{base:?}");
        assert!(base.contains_key("behind"), "手算前提：behind 拿 ahead 的约束：{base:?}");

        // ① link_index == 0：即便相位灯色串是 RR，也不得剔除
        assert_same_as_ungated("① link_index=0", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.link_index = 0;
            }
        }), &base);

        // ② 节点不存在：连接器的 node_id 指向一个没有 <node> ／ 没有配时的号
        assert_same_as_ungated("② 节点不存在", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.node_id = 99;
            }
        }), &base);

        // ③ (node_id, link_index) 无映射：节点有配时，但灯位号超出 phaseState 长度
        //    （状态串 "RR" 长 2，灯位号 5/6 ⇒ `chars.get(pos)` 为 None ⇒ 无映射）
        assert_same_as_ungated("③ 灯位无映射", &run("RR", |net| {
            for (i, c) in net.connectors.iter_mut().enumerate() {
                c.link_index = 5 + i as i32;
            }
        }), &base);

        // ④ RdConnector：原版 `type != "Connection"` ⇒ 无条件收录（即使灯色串是 RR、灯位号命中）
        assert_same_as_ungated("④ RdConnector", &run("RR", |net| {
            for c in net.connectors.iter_mut() {
                c.kind = ConnKind::RdConnector;
            }
        }), &base);

        // ⑤ 连接器本体缺失：车报的 conn 在 net.connectors 里找不到 ⇒ 不剔除、不 panic
        //    构造：一辆车摆在连接器里，但它的 `Conn` 四元组不对应任何连接器。
        let mut net = zipper_gated_net("RR");
        for c in net.connectors.iter_mut() {
            c.link_index = 0; // 先让「连接器命中」路径不可达，单独隔离 ⑤
        }
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "orphan", 3, 1, -5.0);
        sim.vehicles.get_mut("orphan").expect("车在网").conn = Some(Conn {
            from_edge: 7,
            from_lane: 9,
            to_edge: 3,
            to_lane: 1,
            len: 10.0,
        });
        put_car(&mut sim, "behind_conn", 3, 1, -15.0);
        let out = sim.zipper_constraints();
        assert!(
            out.contains_key("behind_conn"),
            "⑤ 连接器本体查不到 ⇒ 不剔除（参与排序，behind_conn 拿 orphan 的约束）：{out:?}"
        );
    }

    /// Falsify ⑥：**组内全部红灯** ⇒ 空表、不 panic、不越界索引；黄灯与红灯同被剔除。
    ///
    /// 源码判据是 `trafficLight != TrafficLight.green ⇒ continue`（`:104`）——
    /// 剔除的是「**非绿**」而非「红」，故 `Yellow` 与 `Red` 走同一分支。
    /// 若实现只判 `Red`（漏 `Yellow`），黄灯期间匝道车会照旧参与合流。
    ///
    /// 构型：两条进口各 1 辆，两灯位分别为 `RR` / `YY` / `YR`（三个方向都试）。
    /// 期望值来自源码字面「非绿即剔」⇒ 全部剔除 ⇒ `entries` 为空 ⇒ 空表。
    #[test]
    fn zipper_prunes_every_non_green_and_survives_all_red() {
        for states in ["RR", "YY", "YR", "RY"] {
            let mut sim = Simulator::new(zipper_gated_net(states), 0.1);
            put_car(&mut sim, "edge1_car", 1, 1, 295.0);
            put_car(&mut sim, "edge2_car", 2, 1, 290.0);
            route_to_3(&mut sim, "edge1_car");
            route_to_3(&mut sim, "edge2_car");

            let out = sim.zipper_constraints();
            assert!(
                out.is_empty(),
                "states={states}：两进口都非绿 ⇒ 组内 0 辆 ⇒ 空表且不 panic，实得 {out:?}"
            );
        }

        // 反例守卫：至少一个绿灯 ⇒ 该进口的车必须留在组里（否则上面的空表断言可能是「恒空」伪测试）。
        // 绿灯进口放**两辆**（组内需 ≥2 辆才会产出约束，见验收 3），黄灯进口放一辆。
        // 手算：edge2 绿灯车 `s = (300−290)+10 = 20` 与 `(300−275)+10 = 35` ⇒
        // `gap = 15 − 5 − zip_extra_gap = 5`；若黄灯车（`s = 15`，本该被剔）漏剔，
        // 它会插在最前面，`gap` 变成 `20−15−5−extra = −5` 且键换人 ⇒ 本条必红。
        let mut sim = Simulator::new(zipper_gated_net("YG"), 0.1);
        put_car(&mut sim, "yellow_car", 1, 1, 295.0);
        put_car(&mut sim, "green_ahead", 2, 1, 290.0);
        put_car(&mut sim, "green_behind", 2, 1, 275.0);
        for id in ["yellow_car", "green_ahead", "green_behind"] {
            route_to_3(&mut sim, id);
        }
        let out = sim.zipper_constraints();
        assert_eq!(out.len(), 1, "states=YG：组内只剩两辆绿灯进口车 ⇒ 1 条约束：{out:?}");
        assert!(out.contains_key("green_behind"), "绿灯进口的后车必须拿到约束：{out:?}");
        assert!(!out.contains_key("yellow_car"), "黄灯进口的车必须被剔除（既非键、也非前车）：{out:?}");
        let (gap, ..) = out["green_behind"];
        let expected = (35.0 - 20.0) - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!(
            (gap - expected).abs() < 1e-9,
            "green_behind 的前车必须是 green_ahead ⇒ gap = 15 − 5 − extra = {expected}，实得 {gap}"
        );
    }

