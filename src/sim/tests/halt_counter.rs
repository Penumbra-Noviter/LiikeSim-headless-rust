    /// **TD-171 口径锁**：三处诊断计数（`zip_cap_sub_tenth` / `conn_adm_sub_tenth` /
    /// `conn_follow_sub_tenth`）的「已停驶」判据统一到停驶谓词（f32 收窄口径）。
    ///
    /// 分歧窗 = `(0.09999999776, 0.1)`：旧写法 `x < 0.1`（f64 字面量）在半开窗内判「停驶」，
    /// 而 `0.0999999999_f64` 收窄成 `f32` 后恰等于 `0.1f32` ⇒ 谓词判「未停驶」。
    /// 三处计数一律不得把窗内车速计入；每组都带**对照组**（真正低于阈值 ⇒ 必须计入），
    /// 否则「不计入」的断言可能只是分支没走到的空话。
    ///
    /// 可失败性（逐处实测红）：任一处改回 `< 0.1` ⇒ 对应的「= 0」断言变红。
    #[test]
    fn diagnostic_halt_counters_use_the_predicate_caliber() {
        /// 分歧窗内的车速（f64 `< 0.1` 为真、收窄成 f32 恰等于 `0.1f32`）。
        const IN_WINDOW: f64 = 0.099_999_999_9;

        // 前提自检：窗坐标就是这个数，否则下面的判据失去意义。
        assert!(IN_WINDOW < 0.1_f64, "前提：f64 内联口径判它停驶");
        assert_eq!(IN_WINDOW as f32, 0.1_f32, "前提：收窄成 f32 恰等于阈值 ⇒ 谓词判未停驶");

        // ── ① zip_cap_sub_tenth（速度链 ④ `cap_zip`）
        {
            let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
            // 借「合流站放行」分支把 `out` 精确设成虚拟前车速度：
            // 已停 ≥1 帧 ∧ 虚拟前车速度 > 0 ⇒ `out = min(cur, pred_speed)`。
            sim.cfg.zip_release_frames = 1;
            put_car(&mut sim, "v", 1, 1, 10.0);
            {
                let v = sim.vehicles.get_mut("v").expect("车在网");
                v.ped_stopped_frame_count = 1;
                v.speed = 1.0;
            }
            let road: Road = sim.net.roads.get(&1).expect("路 1").clone();
            let params = sim.vehicles.get("v").expect("车在网").params;
            let index = LaneIndex::default();
            let mut stats = SimStats::default();
            {
                let v = sim.vehicles.get("v").expect("车在网");
                let ctx = SpeedChainCtx {
                    id: "v",
                    v,
                    road: &road,
                    params: &params,
                    cap: 30.0,
                    own_leader: None,
                    zip: Some((100.0, IN_WINDOW, 4.0)),
                    lc_yield: None,
                    index: &index,
                };
                let out = sim.cap_zip(&ctx, 1.0, &mut stats).expect("zip 表命中");
                assert_eq!(out, IN_WINDOW, "放行分支 out = min(cur, pred_speed)");
            }
            assert_eq!(stats.zip_slow, 1, "分支确已走到（out < cur）");
            assert_eq!(stats.zip_cap_sub_half, 1, "out < 0.5 成立 ⇒ 已走到阈值判断");
            assert_eq!(stats.zip_cap_sub_tenth, 0, "窗内车速不得计入 halting 诊断");
            // 对照组：真正低于阈值（0.05）⇒ 必须计入（证明上面的 0 不是分支没走到）
            {
                let v = sim.vehicles.get("v").expect("车在网");
                let ctx = SpeedChainCtx {
                    id: "v",
                    v,
                    road: &road,
                    params: &params,
                    cap: 30.0,
                    own_leader: None,
                    zip: Some((100.0, 0.05, 4.0)),
                    lc_yield: None,
                    index: &index,
                };
                let _ = sim.cap_zip(&ctx, 1.0, &mut stats).expect("zip 表命中");
            }
            assert_eq!(stats.zip_cap_sub_tenth, 1, "对照组：0.05 必须计入");
        }

        // ── ② conn_adm_sub_tenth（速度链 ⑦ `cap_conn_admission`）
        {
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
            sim.cfg.conn_entry_clear = 5.0;
            // 连接器尾部车：进度 1.0 < 5.0 ⇒ 不被 `tail >= conn_entry_clear` 闸门挡回
            put_car(&mut sim, "tail", 2, 1, 1.0 - 20.0);
            sim.vehicles.get_mut("tail").expect("车在网").conn = Some(Conn {
                from_edge: 1,
                from_lane: 1,
                to_edge: 2,
                to_lane: 1,
                len: 20.0,
            });
            // 待判定车：距路段末端 0.0599999999 m ⇒ capped = (remaining − 0.05)/dt ∈ 分歧窗
            put_car(&mut sim, "v", 1, 1, 0.940_000_000_1);
            sim.vehicles.get_mut("v").expect("车在网").route = vec![2];

            let road: Road = sim.net.roads.get(&1).expect("路 1").clone();
            let params = sim.vehicles.get("v").expect("车在网").params;
            // T-128F：`conn_tail_progress` 走 `LaneIndex` 的连接器占位 ⇒ 必须先按当前车表建索引
            let index = sim.build_lane_index();
            let expected_capped = {
                let v = sim.vehicles.get("v").expect("车在网");
                let remaining = road.length - v.pos;
                ((remaining - 0.05).max(0.0) / sim.dt).min(1.0)
            };
            assert!(
                0.1_f64 > expected_capped,
                "前提：f64 内联口径（`x < 0.1_f64`）判它停驶"
            );
            assert_eq!(expected_capped as f32, 0.1_f32, "前提：收窄后恰等于阈值");
            let mut stats = SimStats::default();
            {
                let v = sim.vehicles.get("v").expect("车在网");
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
                let out = sim.cap_conn_admission(&ctx, 1.0, &mut stats).expect("准入触发");
                assert_eq!(out, expected_capped, "capped = ((remaining − 0.05)/dt).min(cur)");
            }
            assert_eq!(stats.conn_blocked, 1, "分支确已走到（capped < cur）");
            assert_eq!(stats.conn_adm_sub_tenth, 0, "窗内车速不得计入 halting 诊断");
            // 对照组：remaining < 0.05 ⇒ capped = 0.0 ⇒ 必须计入
            sim.vehicles.get_mut("v").expect("车在网").pos = 0.97;
            {
                let v = sim.vehicles.get("v").expect("车在网");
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
                let out = sim.cap_conn_admission(&ctx, 1.0, &mut stats).expect("准入触发");
                assert_eq!(out, 0.0, "remaining < 0.05 ⇒ capped = 0");
            }
            assert_eq!(stats.conn_blocked, 2, "对照组也走到了分支");
            assert_eq!(stats.conn_adm_sub_tenth, 1, "对照组：0.0 必须计入");
        }

        // ── ③ conn_follow_sub_tenth（`update_vehicles` 速度链终值后的阈值）
        {
            let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
            put_car(&mut sim, "v", 1, 1, 10.0 - 20.0);
            {
                let v = sim.vehicles.get_mut("v").expect("车在网");
                v.conn = Some(Conn {
                    from_edge: 1,
                    from_lane: 1,
                    to_edge: 1,
                    to_lane: 1,
                    len: 20.0,
                });
                v.speed = IN_WINDOW;
                v.last_speed = IN_WINDOW;
            }
            // 自由流基准 = 车道限速上限；把它设成分歧窗车速 ⇒ 速度链终值恰为 IN_WINDOW。
            sim.lanes.set_speed_limit(1, 1, IN_WINDOW);
            sim.step();
            assert_eq!(
                sim.vehicles.get("v").expect("车在网").speed,
                IN_WINDOW,
                "速度链终值确为窗内车速（证明断言打在正确输入上）"
            );
            assert_eq!(sim.stats.conn_follow_sub_tenth, 0, "窗内车速不得计入 halting 诊断");
        }
    }

