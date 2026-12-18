    /// 测试用的探针开关名。
    ///
    /// **刻意在运行期拼出来**：`scripts/doc_sync.py` 会把源码里任何 `LS_*` 字面量当成真实
    /// 开关并要求在 `CODE_WIKI.md` §6 登记；探针不是真开关，直接写全名会让开关计数从 25 漂移到 26。
    const PROBE_FLAG: &str = concat!("LS_", "T708_FLAG");

    /// 注入式取值来源：只回答 `PROBE_FLAG`，其余名字一律按「未设」处理。
    ///
    /// 取代原来的「RAII 环境守卫 + 模块级互斥锁」：解析器已改为接受「取值来源」，测试因此
    /// **不必写进程环境**。进程环境是并行测试的共享状态，写它正是假红的根因（机理见 `SimConfig`
    /// 的文档注释）。
    fn probe(value: Option<&str>) -> impl Fn(&str) -> Option<String> {
        move |name: &str| {
            if name == PROBE_FLAG {
                value.map(str::to_string)
            } else {
                None
            }
        }
    }

    /// `env_flag` 的完整四态语义：未设 / 真值 / 假值 / 非法值。
    ///
    /// 期望值全部来自 `CODE_WIKI.md` §6 的新语义说明（未设⇒false；`"1"`/`"true"`/`"TRUE"`⇒true；
    /// 可 parse 成 f64 且 ≠ 0.0 ⇒ true；其余⇒false），**不由实现表达式反推**。
    ///
    /// 取值来源是注入的 `probe(..)`，不是进程环境——三态判定只换来源、不换表达式。
    #[test]
    fn env_flag_tristate_semantics() {
        // 未设 ⇒ 关（旧实现 `is_ok()` 的默认值，保持不变）
        assert!(!env_flag(&probe(None), PROBE_FLAG), "未设 ⇒ false");

        // 真值字面量
        for v in ["1", "true", "TRUE"] {
            assert!(env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ true");
        }

        // 假值字面量：这是 TD-08 的核心——`=0` 必须真的关（旧实现反而开）
        for v in ["0", "false", ""] {
            assert!(!env_flag(&probe(Some(v)), PROBE_FLAG), "= \"{v}\" ⇒ false");
        }

        // 非法文本 ⇒ 关（旧实现 `is_ok()` 会判开）
        assert!(!env_flag(&probe(Some("abc")), PROBE_FLAG), "= abc ⇒ false");

        // 数值口径：非零数（含负数、小数）⇒ 开；数值零 ⇒ 关
        for v in ["2", "-1", "0.5"] {
            assert!(env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ true（可 parse 且 ≠ 0.0）");
        }
        for v in ["0.0", "-0.0"] {
            assert!(!env_flag(&probe(Some(v)), PROBE_FLAG), "= {v} ⇒ false（数值零）");
        }
    }

    /// `env_flag_default_on` 的语义：未设 ⇒ 机制**开**；`=1` ⇒ 机制关；`=0` ⇒ 机制**仍开**。
    ///
    /// 期望值来自 `CODE_WIKI.md` §6 的 `LS_NO_*` 说明与工单 T-708 第 1 节。
    /// 关键断言是 `=1 ⇒ false` 与 `=0 ⇒ true` 这一对——它锁定「`LS_NO_LC=0` 不得关掉换道」。
    #[test]
    fn env_flag_default_on_tristate_semantics() {
        // 未设 ⇒ 机制开（旧实现 `is_err()` 的默认值，保持不变）
        assert!(env_flag_default_on(&probe(None), PROBE_FLAG), "未设 ⇒ true（机制开）");

        // 设 1 ⇒ 机制关
        assert!(!env_flag_default_on(&probe(Some("1")), PROBE_FLAG), "= 1 ⇒ false（机制关）");

        // 设 0 ⇒ 机制仍开：TD-08 的核心，旧实现会把它关掉
        assert!(env_flag_default_on(&probe(Some("0")), PROBE_FLAG), "= 0 ⇒ true（不关闭）");

        // 非法文本 ⇒ 机制仍开（同「未设」）
        assert!(env_flag_default_on(&probe(Some("abc")), PROBE_FLAG), "= abc ⇒ true（不关闭）");
    }

    /// 默认关（`env_flag` 语义）的布尔开关清单：未设 ⇒ false，`=1` ⇒ true，`=0` ⇒ false。
    ///
    /// 与 `SimConfig::from_lookup` 的源码及 `field_by_name` 映射**双向互锁**
    /// （见 `env_switch_lists_match_from_lookup_and_field_map_bidirectionally`）：三处任一多/少都红。
    const ENV_SWITCH_DEFAULT_OFF: [&str; 17] = [
        "LS_MAND_STOP",
        "LS_LC_YIELD",
        "LS_LC_PROB",
        "LS_LC_RESET_GAIN",
        "LS_LC_LINE_BOUND",
        "LS_LC_ACCEL_ESCAPE",
        "LS_CONN_LEADER_SAME_CONN",
        "LS_MANDATORY_SLOW",
        "LS_LC_LANE_WIDTH",
        "LS_DEMAND_STACK",
        "LS_DEMAND_LAMBDA_2DP",
        "LS_DEMAND_MERGE_CARINPUT",
        "LS_ENTRY_CLEAR_TYPE_LEN",
        "LS_ENTRY_CLEAR_EXCLUDE_TRANSFER",
        "LS_INIT_GAP_CONSISTENT",
        "LS_FOLLOW_LANE_CAP",
        "LS_SPAWN_HOLD_FREEZE",
    ];

    /// 默认开（`env_flag_default_on` 语义）的布尔开关清单：未设 ⇒ true，`=1` ⇒ false，`=0` ⇒ true。
    const ENV_SWITCH_DEFAULT_ON: [&str; 5] = [
        "LS_NO_ZIP",
        "LS_NO_LC",
        "LS_NO_LOOKAHEAD",
        "LS_IGNORE_CONN_LEADER",
        "LS_NO_LC_RESET_HOP",
    ];

    /// **布尔开关接线**：每个开关经 `Simulator::new` 后的字段值必须符合各自的三态语义。
    ///
    /// 这是本票真正的验收点——`env_flag` 本身已由上面两个测试锁定，但**把 `.is_ok()` 换成
    /// `env_flag_default_on`（或反过来）会造成方向反转**，那类错误只有过一遍 `new` 才能发现。
    ///
    /// 每条断言都用「未设 / `=1` / `=0`」三点定位方向，任何单点都无法区分「接错」与「接对」：
    /// 例如 `enable_zip` 若误接成 `env_flag`，未设会得到 false 而非 true ⇒ 立即失败。
    #[test]
    fn env_switches_wire_to_correct_polarity() {
        // 期望值来自开关的**语义**（默认关 / 默认开），不来自实现。
        for name in ENV_SWITCH_DEFAULT_OFF {
            let (unset, one, zero) = {
                let sim = sim_with_config(&[(name, None)]);
                let unset = field_by_name(&sim, name);
                let sim1 = sim_with_config(&[(name, Some("1"))]);
                let one = field_by_name(&sim1, name);
                let sim0 = sim_with_config(&[(name, Some("0"))]);
                (unset, one, field_by_name(&sim0, name))
            };
            assert!(!unset, "{name}: 未设 ⇒ 关（默认关开关）");
            assert!(one, "{name}: = 1 ⇒ 开");
            assert!(!zero, "{name}: = 0 ⇒ 关（TD-08：旧实现这里反而开）");
            // 原断言是「构造后该变量必须已从进程环境还原为未设」——那是为「写 env 再还原」
            // 的旧做法守残留用的。现在进程环境根本不写，残留的唯一可能形态变成「配置带了全局
            // 状态（如 static 缓存）泄漏到下一次构造」，故换成等价位置的回归闸：紧接着用
            // 「全未设」再构造一次，必须回到未设极性。**如实说明**：在当前设计下它只在有人
            // 重新引入全局配置状态时才会红，不是对现有实现的独立验证。
            assert_eq!(
                field_by_name(&sim_with_config(&[]), name),
                unset,
                "{name}: 构造不得留下跨构造残留——残留值会污染并行的其他测试"
            );
        }

        for name in ENV_SWITCH_DEFAULT_ON {
            let (unset, one, zero) = {
                let sim = sim_with_config(&[(name, None)]);
                let unset = field_by_name(&sim, name);
                let sim1 = sim_with_config(&[(name, Some("1"))]);
                let one = field_by_name(&sim1, name);
                let sim0 = sim_with_config(&[(name, Some("0"))]);
                (unset, one, field_by_name(&sim0, name))
            };
            assert!(unset, "{name}: 未设 ⇒ 开（默认开开关）");
            assert!(!one, "{name}: = 1 ⇒ 关");
            assert!(zero, "{name}: = 0 ⇒ 开（TD-08：旧实现这里反而关）");
            // 同上：跨构造隔离的回归闸（原为「进程环境已还原」断言；证伪力说明见上）。
            assert_eq!(
                field_by_name(&sim_with_config(&[]), name),
                unset,
                "{name}: 构造不得留下跨构造残留——残留值会污染并行的其他测试"
            );
        }

        // ===== 行为断言（期末四轴 C1）=====
        //
        // 上面只验「字段接对了」。C1 实测证明：`enable_lc` / `enable_lookahead` 曾**零生产
        // 读取点**（`=1` 跑出来的轨迹哈希与默认完全相同）—— 字段接对 ≠ 开关有行为。
        //
        // 这里**不经配置注入**构造：直接改 `pub` 字段，把窗口缩到零。
        // 原因：旧「设置→构造→恢复」窗口虽小，但非 env 测试在窗口内构造
        // `Simulator` 就会读到污染值（本测试首版即因此把 `no_final_target_*` 打红）。
        // 「环境变量 → 字段」的映射已由上面的三态断言覆盖，本段只验「字段 → 行为」。
        {
            // 用**强制换道钩子**造一个必然发生的换道：设 `final_target_lane = Some(3)`，
            // 车道 1 的车会走 `lc_forced_intent` → `lc_try_mand`，不依赖增益累积到阈值
            // （增益路径需要长时车流才越过 `LC_CHANGE_*_THRESHOLD`，短跑会得到「无换道」
            // 的假前提——本测试首版即栽在这里）。
            let mut on = Simulator::new(three_lane_net(), 0.1);
            put_car(&mut on, "v1", 1, 1, 100.0);
            on.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
            for _ in 0..5 {
                on.step();
            }
            assert!(
                on.stats.lc_try_mand > 0,
                "前提失败：强制换道钩子应触发 lc_try_mand，否则本断言不具证伪力"
            );
            // 关闭换道模块：同一构造，`lc_*` 全为 0 且车**不会**换道。
            let mut off = Simulator::new(three_lane_net(), 0.1);
            put_car(&mut off, "v1", 1, 1, 100.0);
            off.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
            off.cfg.enable_lc = false;
            for _ in 0..5 {
                off.step();
            }
            assert_eq!(
                off.stats.lc_will_left + off.stats.lc_will_right
                    + off.stats.lc_try_mand + off.stats.lc_try_gain
                    + off.stats.lc_start_left + off.stats.lc_start_right
                    + off.stats.lc_no_target,
                0,
                "enable_lc=false ⇒ 换道模块整体停用，全部 lc_* 意愿/尝试/启动计数应为 0"
            );
            assert_eq!(off.vehicles["v1"].lane, 1, "enable_lc=false ⇒ 车不得换道（仍在 lane1）");
            // 对照：默认那辆车确实动了（离开 lane1 或至少发起了换道）
            assert!(
                on.vehicles["v1"].lane != 1 || on.vehicles["v1"].change.is_some(),
                "前提失败：默认路径的车应已发起/完成换道"
            );
            // 关闭跨连接器前视：`lookahead_lead` 归 0。
            //
            // **fixture 必须含 connector**：前视走 `next_hop` → `self.net.connectors`，
            // 单 road 的 `straight_net` 没有 connector ⇒ `next_hop` 恒 `None` ⇒ ON 时也恒 0，
            // 断言就成了同义反复（复审实测：撤掉门控该断言照样绿）。
            // 这里造两条首尾相接的 road + 一条连接器，并**先断言 ON 侧前提**
            // `lookahead_lead > 0`，确保这把锁真能证伪。
            let la_net = || {
                let mut net = Network::default();
                for e in [1, 2] {
                    net.roads.insert(e, straight_road_t102(e, 300.0, 2));
                }
                net.car_inputs.push(CarInput {
                    road_no: 1,
                    start_time: 0.0,
                    end_time: 10.0,
                    volume: 60.0,
                    cino: 0,
                    vehicle_types: vec![VehicleType::default()],
                });
                net.end_time = 10.0;
                net.edge_order = vec![1, 2];
                link(&mut net, 1, 2, 0.0);
                net
            };
            let mut la_on = Simulator::new(la_net(), 0.1);
            for _ in 0..900 {
                la_on.step();
            }
            assert!(
                la_on.stats.lookahead_lead > 0,
                "前提失败：含 connector 的双 edge 网在默认下应触发跨连接器前视，实际 lookahead_lead=0 \
                 —— 前提不成立时下面的「关闭后为 0」不具证伪力"
            );
            let mut la_off = Simulator::new(la_net(), 0.1);
            la_off.cfg.enable_lookahead = false;
            for _ in 0..900 {
                la_off.step();
            }
            assert_eq!(
                la_off.stats.lookahead_lead, 0,
                "enable_lookahead=false ⇒ 跨连接器前视停用，lookahead_lead 应为 0"
            );
        }
    }

    /// **机械互锁（T-108B）**：`SimConfig::from_lookup` 源码中的 `env_flag` /
    /// `env_flag_default_on` 开关名必须与 `ENV_SWITCH_DEFAULT_OFF` / `ENV_SWITCH_DEFAULT_ON` 清单以及
    /// `field_by_name` 的 match 键**三处双向一致**；`from_lookup` 体内不得绕过 lookup seam 直读 `env::var`。
    ///
    /// 只解析 `from_lookup` / `field_by_name` 两个函数体，不受本测试自身字面量与注释干扰
    /// （`include_str!` 会把注释一起读进来）。CRLF 归一化后按 `\n` 分隔符切片，跨平台一致。
    #[test]
    fn env_switch_lists_match_from_lookup_and_field_map_bidirectionally() {
        use std::collections::BTreeSet;

        fn body_of<'a>(src: &'a str, signature: &str) -> &'a str {
            let start = src.find(signature).expect("源码缺少被锁函数签名");
            let rest = &src[start..];
            let end = rest.find("\n    }\n").expect("找不到函数闭合行");
            &rest[..end]
        }

        // 两处被锁对象现在分居两个文件（批次 125 / T-125A 把测试体搬出 `sim.rs`；
        // 批次 133 / T-133C 又把 `from_lookup` 与整个 `SimConfig` 搬到 `sim/config.rs`）：
        // * `from_lookup` 是**生产段**函数 ⇒ 读 `config.rs`；
        // * `field_by_name` 是**测试模块内**的开关名映射表 ⇒ 读本文件自身。
        // 读自身时锚点带行首缩进 `\n    fn `，避免先命中本函数里的同名字符串字面量
        // （教训见 KB〈源码结构锁的切片锚点要带缩进防自匹配〉）。
        let src = include_str!("../config.rs").replace("\r\n", "\n");
        let self_src = include_str!("config.rs").replace("\r\n", "\n");
        let lookup_body = body_of(&src, "\n    pub fn from_lookup(");
        // 只看代码、不看 `//` 行注释：注释里提到 `env::var` 不应假红，也不应被当成开关名。
        let code_body: String = lookup_body
            .lines()
            .map(|line| line.split("//").next().unwrap_or(""))
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            !code_body.contains("env::var"),
            "from_lookup 不得绕过 lookup seam 直读 env::var（批次 107 S1 教训；注释不计）"
        );
        fn extract<'a>(body: &'a str, prefix: &str) -> Vec<&'a str> {
            body.match_indices(prefix)
                .map(|(i, _)| {
                    let after = &body[i + prefix.len()..];
                    let close = after.find('"').expect("开关名缺闭合引号");
                    &after[..close]
                })
                .collect()
        }
        let src_off = extract(&code_body, "env_flag(&get, \"");
        let src_on = extract(&code_body, "env_flag_default_on(&get, \"");
        // 反向防漏：若 rustfmt 把调用折行，上面的字面量前缀会漏提取 ⇒ 计数对不上必须红，
        // 不能静默少一个开关后靠双向集合差异给出误导性消息。
        assert_eq!(
            code_body.matches("env_flag_default_on").count(),
            src_on.len(),
            "有 env_flag_default_on 调用未被解析（折行？）"
        );
        assert_eq!(
            code_body.matches("env_flag").count() - code_body.matches("env_flag_default_on").count(),
            src_off.len(),
            "有 env_flag 调用未被解析（折行？）"
        );
        let src_off_set: BTreeSet<&str> = src_off.iter().copied().collect();
        let src_on_set: BTreeSet<&str> = src_on.iter().copied().collect();
        assert_eq!(src_off.len(), src_off_set.len(), "from_lookup 默认关开关名重复：{src_off:?}");
        assert_eq!(src_on.len(), src_on_set.len(), "from_lookup 默认开开关名重复：{src_on:?}");
        assert!(src_off_set.is_disjoint(&src_on_set), "同一开关不得同时是默认关与默认开");

        let off_list: BTreeSet<&str> = ENV_SWITCH_DEFAULT_OFF.iter().copied().collect();
        let on_list: BTreeSet<&str> = ENV_SWITCH_DEFAULT_ON.iter().copied().collect();
        assert_eq!(ENV_SWITCH_DEFAULT_OFF.len(), off_list.len(), "ENV_SWITCH_DEFAULT_OFF 清单重复");
        assert_eq!(ENV_SWITCH_DEFAULT_ON.len(), on_list.len(), "ENV_SWITCH_DEFAULT_ON 清单重复");
        assert!(off_list.is_disjoint(&on_list), "两份清单不得相交");

        for (label, src_set, list_set) in [
            ("默认关", &src_off_set, &off_list),
            ("默认开", &src_on_set, &on_list),
        ] {
            let only_src: Vec<&str> = src_set.difference(list_set).copied().collect();
            let only_list: Vec<&str> = list_set.difference(src_set).copied().collect();
            assert!(
                only_src.is_empty() && only_list.is_empty(),
                "{label}清单必须与 from_lookup 双向一致：仅源码={only_src:?}，仅清单={only_list:?}"
            );
        }

        let map_body = body_of(&self_src, "\n    fn field_by_name(sim: &Simulator, name: &str) -> bool {");
        let mut map_keys: BTreeSet<&str> = BTreeSet::new();
        let mut scan = map_body;
        while let Some(i) = scan.find("\"LS_") {
            let after = &scan[i + 1..];
            let close = after.find('"').expect("field_by_name 开关名缺闭合引号");
            let name = &after[..close];
            assert!(map_keys.insert(name), "field_by_name 重复登记开关 {name}");
            scan = &after[close + 1..];
        }
        let listed: BTreeSet<&str> = off_list.union(&on_list).copied().collect();
        let only_map: Vec<&str> = map_keys.difference(&listed).copied().collect();
        let only_list: Vec<&str> = listed.difference(&map_keys).copied().collect();
        assert!(
            only_map.is_empty() && only_list.is_empty(),
            "field_by_name 映射必须与开关清单双向一致：仅映射={only_map:?}，仅清单={only_list:?}"
        );
    }

    /// 开关名 → `Simulator` 上对应字段的当前值（接线测试的唯一映射点）。
    ///
    /// 用显式 `match` 而非反射：字段名与开关名的对应关系是本票要验证的事实本身，
    /// 写成表能让「开关名拼错」「字段漏接」在编译期或 `unreachable!` 处暴露。
    fn field_by_name(sim: &Simulator, name: &str) -> bool {
        match name {
            "LS_MAND_STOP" => sim.cfg.enable_mandatory_stop,
            "LS_LC_YIELD" => sim.cfg.enable_lc_yield,
            "LS_LC_PROB" => sim.cfg.lc_prob_source,
            "LS_LC_RESET_GAIN" => sim.cfg.lc_reset_gain,
            "LS_LC_LINE_BOUND" => sim.cfg.lc_line_bound,
            "LS_LC_ACCEL_ESCAPE" => sim.cfg.lc_accel_escape,
            "LS_NO_ZIP" => sim.cfg.enable_zip,
            "LS_NO_LC" => sim.cfg.enable_lc,
            "LS_MANDATORY_SLOW" => sim.cfg.enable_mandatory_slow,
            "LS_NO_LOOKAHEAD" => sim.cfg.enable_lookahead,
            "LS_IGNORE_CONN_LEADER" => sim.cfg.enable_conn_leader,
            "LS_CONN_LEADER_SAME_CONN" => sim.cfg.conn_leader_same_conn,
            "LS_LC_LANE_WIDTH" => sim.cfg.lc_lane_width,
            "LS_NO_LC_RESET_HOP" => sim.cfg.lc_reset_hop,
            "LS_DEMAND_STACK" => sim.cfg.demand_stack,
            "LS_DEMAND_LAMBDA_2DP" => sim.cfg.demand_lambda_2dp,
            "LS_DEMAND_MERGE_CARINPUT" => sim.cfg.demand_merge_carinput,
            "LS_ENTRY_CLEAR_TYPE_LEN" => sim.cfg.entry_clear_type_len,
            "LS_ENTRY_CLEAR_EXCLUDE_TRANSFER" => sim.cfg.entry_clear_exclude_transfer,
            "LS_INIT_GAP_CONSISTENT" => sim.cfg.init_gap_consistent,
            "LS_FOLLOW_LANE_CAP" => sim.cfg.follow_lane_cap,
            "LS_SPAWN_HOLD_FREEZE" => sim.cfg.spawn_hold_freeze,
            other => unreachable!("未登记的开关名：{other}"),
        }
    }

    /// **`LS_SPAWN_HOLD_STEPS` 的落点钉死（值域端点表，含坏输入）**。
    ///
    /// 为什么需要这条：上面那条行为测试只覆盖 `0` / `2` / `4` 三个**合法**取值，而解析式
    /// `num(..).map(|v| v.max(0.0).min(255.0).round() as u8).unwrap_or(INJECT_SPAWN_HOLD_STEPS)`
    /// 里的四个算子（`max` / `min` / `round` / `unwrap_or`）任一处松弛都不会让它变红 —— 期末审核实测：
    /// `min(255.0)`→`min(10.0)`、删 `.round()` 两个变异在 1375 条测试下**各杀 0 条**，本条补那个缺口。
    ///
    /// 断言口径：直接断言 [`SimConfig::spawn_hold_steps`] 的**最终值**（语义单元 = 该配置项的落点）。
    /// 用字段值而非行为，与〈开关接线测试必须断言行为而非字段值〉不冲突 —— 那条教训针对「字段接对了但
    /// 生效点没接」（由上面的行为测试承担）；本条测**值域落点**，而 `-1` / `300` / `NaN` 在行为层看不出。
    ///
    /// ⚠ **坏输入落到相反端点，别当成同一类**（spec〈Implementation Decisions〉4）：
    /// `abc`（解析失败 ⇒ `None`）⇒ 默认 **4 = 开**；`-1`（数值语义 `max(0)`）⇒ **0 = 关**。
    ///
    /// 注入 lookup（`config_with`）⇒ **不碰进程环境**。
    #[test]
    fn spawn_hold_steps_lookup_lands_on_pinned_endpoints() {
        // (lookup 取值, 期望落点, 该点由哪个算子决定)
        const CASES: [(Option<&str>, u8, &str); 9] = [
            (None, 4, "未设 ⇒ unwrap_or(INJECT_SPAWN_HOLD_STEPS) = 4（开）"),
            (Some("0"), 0, "显式 0 ⇒ 关闭（回退装置）"),
            (Some("-1"), 0, "max(0.0) ⇒ 0 = **关**（与 abc 端点相反）"),
            (Some("abc"), 4, "解析失败 ⇒ None ⇒ 默认 4 = **开**（与 -1 端点相反）"),
            (Some("300"), 255, "min(255.0) ⇒ 255（不 panic、不溢出）"),
            (Some("1e9"), 255, "同一个 min 夹住科学计数法写法"),
            (Some("inf"), 255, "min 在 round 之前 ⇒ +∞ 同样夹到 255"),
            (Some("NaN"), 0, "max(0.0) 对 NaN 返回另一操作数 ⇒ 0 = 关"),
            (Some("4.6"), 5, "round 取最近整数（删 .round() 会落 4）"),
        ];
        for (raw, want, why) in CASES {
            let cfg = config_with(&[("LS_SPAWN_HOLD_STEPS", raw)]);
            assert_eq!(
                cfg.spawn_hold_steps, want,
                "LS_SPAWN_HOLD_STEPS={raw:?}：期望落点 {want}（{why}），实际 {}",
                cfg.spawn_hold_steps
            );
        }
    }

    /// 波次 B 审核 F2：**步长 dt 的定义域校验必须把非法值堵在入口**。
    ///
    /// 修前实测（`--dt NaN`，报告 F2）：`main.rs:91` 的 `parse().unwrap_or(0.1)` 对 `"NaN"`
    /// **解析成功**（`"NaN".parse::<f64>()` = `Ok(NaN)`）⇒ 进程起得来 ⇒ `d = speed × NaN =
    /// NaN` ⇒ 落地支写出 `pos = NaN, conn = None` ⇒ 协议面出现「`position: 0.0` 却不在该车道」。
    ///
    /// 期望值全部来自票面判据（`--dt NaN` / `inf` / `-0.1` / `0` 必须被拒绝），
    /// 以及「`0.1` 这类合法步长仍须工作」，**不由被测实现反算**。
    #[test]
    fn inc_dt_must_be_a_positive_finite_number() {
        // 非法：NaN、±inf、非正 —— 票面点名的四种 ＋ `1e400` 这类溢出成 inf 的输入。
        let bad = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -0.1,
            0.0,
            -0.0,
        ];
        for dt in bad {
            let got = validate_dt(dt);
            assert!(
                got.is_err(),
                "dt = {dt} 必须被拒绝（否则 speed × dt 会给出 NaN/inf 位移，\
                 落地支写出矛盾读数），实际 {got:?}"
            );
            // 错误串必须点出「收到的是什么」，否则 CLI 用户看不出为何起不来。
            let msg = got.unwrap_err();
            assert!(
                msg.contains(&dt.to_string()),
                "错误串须回显收到的值 {dt}，实际：{msg}"
            );
        }

        // 合法：票面要求实测确认「既有合法用法不被改变」。
        // 注意 `1.0` 已由 D04（TD-103）移出本清单 —— 它是**上界**的等号点，见
        // `inc_dt_upper_bound_is_strictly_below_one_second`。
        for dt in [0.1, 0.05, 0.5, 0.999] {
            assert!(
                validate_dt(dt).is_ok(),
                "合法步长 dt = {dt} 不得被拒绝（协议面行为须保持不变）"
            );
        }
    }

    /// TD-103：`--dt` 的上界是**与 `step()` 的整秒阈值同源**（`dt < 1.0 - WHOLE_SECOND_EPS`）。
    ///
    /// 判据来源是代码事实（见 [`validate_dt`] 的 docstring）：`step()` 跨界时**只把 `time` 加 1.0**
    /// 并清零 `time_step` ⇒ `dt > 1.0` 每步丢弃余量 `dt − 1.0`，**仿真时钟与物理时间脱钩**
    /// （实测 `dt = 2.0` 跑 100 步：物理 200 s、时钟 100 s）；另一害是位移 `speed × dt` 溢出。
    /// 界值取 `step()` 的整秒阈值 `1.0 - WHOLE_SECOND_EPS` 本身，使「单步累加够不到阈值」成立。
    ///
    /// **订正（`td-cleanup` 期末四轴 Falsify 轴，两次）**：本测试原先只锁 `1.0 ⇒ Err` / `0.999 ⇒ Ok`，
    /// 于是两处错都能全绿通过 —— ① 界值用裸 `1.0` 时 `dt = 0.999999999`（恰等于 `1.0 − 1e-9`）
    /// 首步即跨界却被放行；② 注释曾把后果写成「节拍放大 10 倍」（**方向错**，见 `validate_dt` 的订正段）。
    /// 现在补第 ⑥ 组：**阈值紧邻的三点**（`1.0 - EPS` 拒 / 再低 1e-9 收）把界限钉在同源的阈值上。
    ///
    /// 期望值来自代码事实的两点（跨界与否），不由被测实现反算。
    #[test]
    fn inc_dt_upper_bound_is_strictly_below_one_second() {
        // ① 等号点必须被拒（上界写成 `>` 而非 `>=` 时此处必红）
        let err = validate_dt(1.0).expect_err("dt = 1.0 已退化到一步一整秒，必须拒绝");
        // 错误串必须含**依据**：只写「太大」时下一个人无法判断这个数从哪来，只能再随手猜一个。
        // 三个片段分别锁：收到的值 / 位移溢出这条害处 / 时钟脱钩这条害处（后者是本票订正后的真机理）。
        for token in ["1", "溢出", "脱钩"] {
            assert!(
                err.contains(token),
                "错误串须含依据片段 {token:?}（收到的值 / 位移溢出 / 时钟脱钩），实际：{err}"
            );
        }
        // ② 界内一点放行（`0.999` 远低于阈值 `0.999999999`，不是「最近的点」——
        //    最近的点由第 ⑥ 组钉住，这里只证「常规值不受影响」）
        assert!(validate_dt(0.999).is_ok(), "0.999 远低于阈值必须放行");
        // ③ 既有端到端脚本用值不受影响
        assert!(validate_dt(0.1).is_ok(), "默认/脚本用值 0.1 必须放行");
        // ④ Falsify：极大有限值走的是**同一条上界分支**（不是另一条 NaN/inf 分支）
        assert!(
            validate_dt(1e308).is_err(),
            "1e308 是有限正数，只有上界分支能拦下它"
        );
        // ⑤ CLI 路径同一条判据（`parse_dt_arg` 只是「解析 + 校验」，不得绕过上界）
        assert!(
            parse_dt_arg("1.0").is_err(),
            "命令行 --dt 1.0 必须被拒绝"
        );
        // ⑥ 阈值紧邻三点（期末四轴 Falsify 轴补）：界限必须与 `step()` 的阈值同源，
        //    不是裸 1.0 —— 这一组在旧实现（`dt >= 1.0`）下会红，是那次订正的回归锁。
        let threshold = 1.0 - WHOLE_SECOND_EPS;
        assert!(
            validate_dt(0.999999999).is_err(),
            "dt = 0.999999999 恰等于 1.0 - 1e-9（= step 的整秒阈值）⇒ 单步即跨界，必须拒绝"
        );
        assert!(
            validate_dt(threshold).is_err(),
            "dt 恰好等于阈值 {threshold} ⇒ 单步即跨界，必须拒绝（等号落在 Err 侧）"
        );
        assert!(
            validate_dt(threshold - 1e-9).is_ok(),
            "dt 低于阈值一步的量必须放行（否则界限比 step 的判据更严）"
        );
    }

    /// 波次 B 审核 F2 的**真正病灶**：`main.rs` 旧写法 `args[i+1].parse().unwrap_or(0.1)`
    /// 把两类失败（解析不了 / 解析成功但值非法）**都静默吞成 0.1**。
    ///
    /// 其中第二类最隐蔽：`"NaN".parse::<f64>()` 返回 `Ok(NaN)`（Rust 的 `f64::from_str`
    /// 接受 "NaN"/"inf"/"-inf"），于是 `unwrap_or` 根本没机会触发，NaN 直接进了仿真内核。
    /// 本测试锁住「字符串 → 已校验步长」这一层：**五种非法输入全部 `Err`，合法值原样通过**。
    ///
    /// 期望值来自票面判据（`--dt NaN` / `inf` / `-0.1` / `0` 必须拒绝 ＋ `--dt 0.1` 合法），
    /// `"abc"` 是票面自审清单点名的第五种。
    #[test]
    fn inc_dt_arg_is_parsed_and_validated_in_one_step() {
        for bad in ["NaN", "inf", "-inf", "-0.1", "0", "abc", ""] {
            assert!(
                parse_dt_arg(bad).is_err(),
                "命令行步长 {bad:?} 必须被拒绝（不得静默退化成默认值 0.1）"
            );
        }

        // 合法值必须**原样**通过（不是退化成某个默认值）。
        assert_eq!(parse_dt_arg("0.1").expect("0.1 合法"), 0.1);
        assert_eq!(parse_dt_arg("0.05").expect("0.05 合法"), 0.05);
    }

    /// TD-107：`--port` 的失败必须与紧邻的 `--dt` 同规则 —— **报错而不是猜默认值**。
    ///
    /// 修前实测（`src/main.rs` 旧写法 `args[i+1].parse().unwrap_or(7000)`）：
    /// `--port 99999`（`u16` 溢出）与 `--port abc` 都**静默落回 7000** ⇒ 用户以为起了 99999，
    /// 实际监听 7000，而同一 hunk 里 `--dt abc` 早已是「错误串 + 非零退出」。
    ///
    /// 期望值全部来自票面判据（D03 §验收标准 1–2）：三种非法值必须 `Err`，且错误串须含
    /// 「端口」与收到的原文；`0` 与 `65535` 必须 `Ok`（0 = 让 OS 分配端口，是**有意放行**的
    /// 合法用法，票面显式要求不拦）。**不由被测实现反算**。
    #[test]
    fn inc_port_arg_rejects_unparseable_and_out_of_range_values() {
        for bad in ["99999", "65536", "abc", "-1", "", "7 000", "0x10"] {
            let got = parse_port_arg(bad);
            assert!(
                got.is_err(),
                "命令行端口 {bad:?} 必须被拒绝（不得静默退化成默认值 7000），实际 {got:?}"
            );
            let msg = got.unwrap_err();
            // 错误串必须点出「是端口」+「收到的是什么」，否则 CLI 用户看不出哪里错了。
            assert!(
                msg.contains("端口"),
                "错误串须含「端口」（与 `parse_dt_arg` 的「步长 dt」同形），实际：{msg}"
            );
            assert!(
                msg.contains(&format!("{bad:?}")),
                "错误串须回显收到的原文 {bad:?}，实际：{msg}"
            );
        }

        // 合法值必须**原样**通过 —— 含两端：0（让 OS 分配）与 u16 上界。
        assert_eq!(parse_port_arg("0").expect("0 合法：让 OS 分配端口"), 0);
        assert_eq!(parse_port_arg("7000").expect("7000 合法"), 7000);
        assert_eq!(parse_port_arg("65535").expect("65535 合法"), 65535);
    }

    /// `parse_seed`：十进制、`0x` 十六进制、非法值三分。
    ///
    /// 契约（ADR-001 Falsify 表第 5 行的纯逻辑子集）：
    /// * 十进制字符串 → 对应 u64；
    /// * `0x` / `0X` 前缀 → 十六进制解析（`u64` 全域值域，**不**像 `num`（f64）那样在 `>2^53` 丢精度）；
    /// * 非数字 / 负号 / 溢出 → `None`（调用点按「未设」处理，落回 [`DEFAULT_SIM_SEED`]）。
    #[test]
    fn parse_seed_accepts_decimal_hex_and_rejects_garbage() {
        // 十进制
        assert_eq!(parse_seed("42"), Some(42));
        assert_eq!(parse_seed("0"), Some(0));
        assert_eq!(parse_seed("18446744073709551615"), Some(u64::MAX));
        // `0x` / `0X` 十六进制（大小写前缀均接受）
        assert_eq!(parse_seed("0xDEE"), Some(0xDEE));
        assert_eq!(parse_seed("0X10"), Some(0x10));
        assert_eq!(parse_seed("0x5DEE_CE66_D0F1_1234"), Some(0x5DEE_CE66_D0F1_1234));
        // 超过 2^53 的 u64 十六进制字面量（f64 中转会丢精度，这里必须精确）
        assert_eq!(parse_seed("0xFFFFFFFFFFFFFFFF"), Some(u64::MAX));
        // 非法值 ⇒ None
        assert_eq!(parse_seed("abc"), None);
        assert_eq!(parse_seed("-1"), None);
        assert_eq!(parse_seed(""), None);
        assert_eq!(parse_seed("0x"), None);
        assert_eq!(parse_seed("18446744073709551616"), None, "u64 溢出");
    }

    /// `SimConfig::seed` 三态接线：未设 ⇒ [`DEFAULT_SIM_SEED`]；合法值 ⇒ 原样；非法 ⇒ 默认。
    ///
    /// **默认轨迹护栏（G1）的纯逻辑锚点**：未设 ⇒ `seed == DEFAULT_SIM_SEED` ⇒
    /// `Simulator::rng` 初值与 T-003 之前相同 ⇒ 默认路径逐字节不变。这层断言锁的是
    /// 「接线对不对」，不是「跑一遍 traj_diag 得到同一个 SHA256」——后者由
    /// `gate.py --full` 的 G1 轨迹指纹段承担。
    #[test]
    fn seed_config_tristate_semantics() {
        // 未设 ⇒ 默认（=旧硬编码常量）
        assert_eq!(config_with(&[("LS_SEED", None)]).seed, DEFAULT_SIM_SEED);
        // 合法值接管（十进制与十六进制各一）
        assert_eq!(config_with(&[("LS_SEED", Some("42"))]).seed, 42);
        assert_eq!(config_with(&[("LS_SEED", Some("0xDEE"))]).seed, 0xDEE);
        // 设成旧常量本身 ⇒ 与未设等价（证明 seed 真的接管了 rng 初值）
        assert_eq!(config_with(&[("LS_SEED", Some("0x5DEE_CE66_D0F1_1234"))]).seed, DEFAULT_SIM_SEED);
        // 非法值 ⇒ 按未设处理，落回默认（不 panic、不静默变 0）
        assert_eq!(config_with(&[("LS_SEED", Some("abc"))]).seed, DEFAULT_SIM_SEED);
        assert_eq!(config_with(&[("LS_SEED", Some("-1"))]).seed, DEFAULT_SIM_SEED);
    }

