// 内核测试套件（从 `src/sim.rs` 整块搬出，批次 125 / T-125A；批次 134 / T-134E 后只剩
// `sim` 核核心用例 115 条——lane_change / vehicle / demand / routing / zipper / config /
// motion(capture_points) / chain(halt_counter) 的 owner 片段已搬到 `src/sim/tests/<owner>.rs`，
// 由各 owner 模块的 `#[cfg(test)] mod tests` 原样 include）。
//
// **这是文本片段，不是模块**：由 `src/sim.rs` 的 `mod tests { include!("sim/tests.rs"); }`
// 原样插入。为什么用 `include!` 而不是 `#[path] mod tests;`：搬移行必须**逐字节相同**
// （缩进不变），否则 `git --color-moved=blocks` 认不出搬移、churn 段会把这 7.7k 行
// 算成人写行并判 FAIL。顺带保住 `sim::tests::<name>` 路径不变（`wiki/test-list.md` 稳定）。
//
// `include_str!("sim.rs")` 之类结构锁的路径以**本文件所在目录**（`src/sim/`）为基准，
// 故一律写 `"../sim.rs"`。

    use super::*;
    use super::vehicle::{extrapolate_back, interpolate};
    use super::lane_change::*;
    // 需求/投放子系统已搬进 `sim::demand`（TD-161 / T-110A）；这里只改 `use` 路径，
    // 断言与测试函数名一律不动。
    use super::demand::{build_demand, demand_lambda, PlannedVehicle};
    use crate::network::{CarInput, ConnKind, Connector, LaneInfo};

    /// 边 4 的等价几何：起点 (3110.63, 1980.58)，向 +x，两条 3.5 m 车道。
    fn road4() -> Road {
        Road {
            edge: 4,
            length: 300.0,
            lane_num: 2,
            width: 7.0,
            points: vec![(3110.63, 1980.58), (3410.63, 1980.58)],
            lane_widths: vec![3.5, 3.5],
            lane_numbers: vec![1, 2],
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    #[test]
    fn connector_position_extrapolates_upstream() {
        // pos = -27.3 = 车还在 30 m 连接器里、距路段起点 27.3 m。
        // 修复前这里被 clamp 到路段起点（x = 3110.63），整条连接器上的车都堆在一点。
        let (x, y) = extrapolate_back(&road4(), 27.3, 2);
        assert!((x - (3110.63 - 27.3)).abs() < 1e-6, "x={x}");
        // 车道 2 相对中心线偏移 +1.75 m（与 interpolate 同口径）
        assert!((y - (1980.58 + 1.75)).abs() < 1e-6, "y={y}");
    }

    /// D07 / TD-101：`progress >= conn.length` 时 `Landing::on_connector` 给 `pos = 0.0` **且**
    /// `conn = Some`（**端点与下游车道起点重合**）⇒ **不满足**「`conn.is_some() ⇒ pos < 0`」。
    ///
    /// **本用例记录现状、不是期望值**：断言只能 `== 0.0`，写成 `pos < 0.0` 会**恒红**（实现就给
    /// 0.0）。台账 TD-101 已判定「改成 `pos < 0` 不改变任何可见行为」⇒ 不改实现；真要改，先证明
    /// 默认路径逐字节不变（G1）。
    ///
    /// 触发条件是「声明 `length` < 走廊几何长」的退化：`network.rs` 对缺 `length` 属性的
    /// `<connector>`/`<rdConnector>` 落 `0.0`。本路网余量最大仅 +0.000454 m 且被下游车道带
    /// 覆盖 ⇒ 生产路径不可达，但**换路网必须复核**（推导见 [`Landing::on_connector`]）。
    ///
    /// 可失败性（实测）：把实现改成 `… - conn.length - 1.0` ⇒ 本用例红。
    #[test]
    fn landing_on_connector_endpoint_overlaps_conn_length() {
        let conn = Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 0.0,
            link_index: 0,
            kind: ConnKind::Connection,
        };
        let landing = Landing::on_connector(&conn, 5.0);
        assert!(
            landing.conn.is_some(),
            "前提：落位仍是连接器相位（`conn = Some`），端点重合只发生在 `Some` 分支里"
        );
        assert_eq!(
            landing.pos, 0.0,
            "`progress.min(0.0) - 0.0 == 0.0`：端点与下游车道起点**重合**，不是负值。\
             本用例锁定的是**已知异常**——期望值来自实现现状与台账 TD-101，不得改成 `pos < 0.0`"
        );
        assert_eq!(landing.edge, 2, "落位的边取连接器下游侧（`conn.to_edge`）");
        assert_eq!(landing.lane, 1, "落位的车道取连接器下游侧（`conn.to_lane`）");
        assert_eq!(
            landing.conn.expect("上行已断言 `Some`").len,
            0.0,
            "`Conn::len` 原样带过声明长度 0.0 ⇒ 这正是让 `pos` 撞到 0.0 的那个退化值"
        );
    }

    #[test]
    fn lane_offset_is_consistent_between_interpolate_and_extrapolate() {
        let r = road4();
        let (_, y_in) = interpolate(&r, 10.0, 2);
        let (_, y_back) = extrapolate_back(&r, 10.0, 2);
        assert!((y_in - y_back).abs() < 1e-6, "in={y_in} back={y_back}");

        // TD-35：外推用的法向必须逐位来自 `geom::seg_normal`（全库唯一实现）。用斜段
        // `(0,0) → (300,400)` 才可判别 `nx` 的符号（road4 是 +x 轴对齐段，`nx = -0.0`）。
        // 独立来源期望值：手算 `len = 500`、`n = (-0.8, 0.6)`、`u = (0.6, 0.8)`，
        // `back = 50`、车道 2 偏移 `+1.75` ⇒ `x = -0.6*50 - 0.8*1.75 = -31.4`、
        // `y = -0.8*50 + 0.6*1.75 = -38.95`（十进制可精确表示，故用逐位相等）。
        let mut diag = road4();
        diag.points = vec![(0.0, 0.0), (300.0, 400.0)];
        assert_eq!(extrapolate_back(&diag, 50.0, 2), (-31.4, -38.95));
        // 委托同一性的逐位锁：外推结果与「直接用 `geom::seg_normal` 重组」完全相同。
        let (_, gnx, gny) = crate::geom::seg_normal(diag.points[0], diag.points[1]).unwrap();
        let (gux, guy) = (gny, -gnx);
        let goff = crate::geom::lane_center_offset(&diag, 2);
        assert_eq!(
            extrapolate_back(&diag, 50.0, 2),
            (0.0 - gux * 50.0 + gnx * goff, 0.0 - guy * 50.0 + gny * goff),
            "外推法向必须与 geom::seg_normal 逐位一致"
        );
    }

    /// 零长度折线不得除零（退化几何保护）。
    #[test]
    fn degenerate_geometry_falls_back_to_first_point() {
        let mut r = road4();
        r.points = vec![(1.0, 2.0), (1.0, 2.0)];
        assert_eq!(extrapolate_back(&r, 5.0, 1), (1.0, 2.0));
        assert_eq!(interpolate(&r, 5.0, 1), (1.0, 2.0));

        // TD-35：`seg_normal` 比原自算版本多拦一个「非有限段」。首段长度溢出成 `inf` 时
        // 旧代码走除零得到 NaN（`inf/inf`），委托后回退首点——这是**唯一**的行为差异，
        // 且只对非有限几何出现（真实路网/`runs/highM_decoded.xml` 全是有限坐标）。
        r.points = vec![(0.0, 0.0), (-1e308 * 2.0, 0.0)];
        assert_eq!(
            extrapolate_back(&r, 5.0, 1),
            (0.0, 0.0),
            "非有限首段回退首点"
        );
    }

    /// 折线 L 形（两段直角）的 `Road`：`(0,0) → (10,0) → (10,10)`，两车道各 3.5 m。
    ///
    /// 车道中心偏移按 [`crate::geom::lane_center_offset`] 手算：总宽 7 ⇒ 车道 1 = −1.75、
    /// 车道 2 = +1.75。
    fn l_road() -> Road {
        Road {
            edge: 9,
            length: 20.0,
            lane_num: 2,
            width: 7.0,
            points: vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
            lane_widths: vec![3.5, 3.5],
            lane_numbers: vec![1, 2],
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// T-713 / TD-31：`interpolate` 已统一为 `geom::lane_point_at` 的薄封装 ⇒ 多段折线上的
    /// 里程插值必须仍按**该段自身法向**施加横向偏移。
    ///
    /// 期望值全部手算自「逐段累计里程 + 段法向 `n = (−dy, dx)/len`」：
    /// - `pos = 5` 落在首段中点，法向 `(0, 1)` ⇒ `(5, ±1.75)`；
    /// - `pos = 15` 落在次段中点（首段 10 m 之后），法向 `(−1, 0)` ⇒ `(10 ∓ 1.75, 5)`；
    /// - `pos = 25` 超出总长 20 m ⇒ 沿末段外推 `t = 15/10 = 1.5` ⇒ `(10 ∓ 1.75, 15)`；
    /// - `pos = −3` 夹到 0 ⇒ 路段起点 `(0, ±1.75)`。
    #[test]
    fn interpolate_follows_per_segment_normal_on_multi_segment_road() {
        let r = l_road();
        // (pos, 车道 1 期望, 车道 2 期望)
        let cases = [
            (5.0, (5.0, -1.75), (5.0, 1.75)),
            (15.0, (11.75, 5.0), (8.25, 5.0)),
            (25.0, (11.75, 15.0), (8.25, 15.0)),
            (-3.0, (0.0, -1.75), (0.0, 1.75)),
        ];
        for (pos, want1, want2) in cases {
            assert_eq!(interpolate(&r, pos, 1), want1, "pos={pos} lane=1");
            assert_eq!(interpolate(&r, pos, 2), want2, "pos={pos} lane=2");
            // 与唯一实现点逐位一致（防止再有第二份副本写回来）
            assert_eq!(
                interpolate(&r, pos, 2),
                crate::geom::lane_point_at(&r, 2, pos).expect("多段正常折线必有解"),
                "pos={pos}: interpolate 必须就是 geom::lane_point_at"
            );
        }
    }

    /// T-713 / TD-31 统一带来的**唯一**口径变化：折线末点坐标在中途重现（回折折线）时，
    /// 旧 `interpolate` 的 `is_last`（值相等判据）提前命中，超长 `pos` 沿**早段**外推——
    /// 方向与真末段相反。统一后按真末段外推。本路网 5 条路全是单段 ⇒ 不出现。
    ///
    /// 手算：折线 `(0,0) → (10,0) → (20,0) → (10,0)`（末点 `(10,0)` 与首段终点同值），
    /// `pos = 30` 恰为总长 ⇒ 落在末段 `t = 1`（`(10,0)`），末段方向 `(−1,0)` ⇒ 法向
    /// `n = (0,−1)`，车道 2（偏移 +1.75）⇒ `(10, −1.75)`；车道 1（偏移 −1.75）⇒ `(10, 1.75)`。
    /// 旧实现在首段就命中，给出 `(30, ±1.75)`（差 20 m、法向反号）。
    #[test]
    fn interpolate_uses_true_last_segment_when_tail_vertex_reappears_mid_polyline() {
        let mut r = l_road();
        r.points = vec![(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (10.0, 0.0)];
        r.length = 30.0;
        assert_eq!(interpolate(&r, 30.0, 1), (10.0, 1.75));
        assert_eq!(interpolate(&r, 30.0, 2), (10.0, -1.75));
        // 段内里程（20 m 处 = 第二段终点）不受影响
        assert_eq!(interpolate(&r, 20.0, 2), (20.0, 1.75));
    }

    /// 零长段的跳过语义 + 空几何兜底（退化输入不得 panic / 除零）。
    #[test]
    fn interpolate_skips_zero_length_segments_and_handles_empty_geometry() {
        let mut r = l_road();
        r.points = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 0.0)];
        // 末段零长被跳过 ⇒ 沿首段外推 t = 25/10 = 2.5 ⇒ x = 25；车道 2 偏移 +1.75 保留
        assert_eq!(interpolate(&r, 25.0, 2), (25.0, 1.75));
        // 段内正常里程不受影响
        assert_eq!(interpolate(&r, 5.0, 2), (5.0, 1.75));
        // 全零长折线仍退化为路段首点
        r.points = vec![(3.0, 4.0), (3.0, 4.0)];
        assert_eq!(interpolate(&r, 25.0, 2), (3.0, 4.0));
        // 空几何（无任何点）落到原点，不 panic
        r.points = Vec::new();
        assert_eq!(interpolate(&r, 25.0, 2), (0.0, 0.0));
    }

    // ============ M1 状态层（T-102）：4 个车辆字段 + 3 张表 + reset 补全 + 零 RNG ============
    //
    // 全部用合成路网（不碰真实路网）。期望值来自共识 §4.1 / §4.6 / §4.8 的语义契约与
    // 工单 §6 的验收条，不复用实现表达式。
    //
    // 注意：投放发生在**整秒边界**（`activate_vehicles`），故「跑 3 步」在 0.1 s 步长下
    // 不可能有车——下面就绪步数取 1 整秒（10 步）以上。

    /// 验收 1：新 `Simulator` 的三张表全空；车辆的 4 个新字段取惰性默认值。
    #[test]
    fn new_simulator_has_inert_extensions() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        // 0 步：三张表都空
        assert!(sim.departed_tick.is_empty());
        assert!(sim.arrived_tick.is_empty());
        assert!(sim.veh_stats.is_empty());
        assert!(sim.type_class_name.contains_key(&3), "车型中文名应已就绪");
        let id = run_until_vehicle(&mut sim, 30);
        let v = &sim.vehicles[&id];
        assert_eq!(v.inject_next_speed, None, "未受控");
        assert_eq!(v.final_target_lane, None, "无目标车道");
        assert!(v.route_map.is_empty(), "无路径覆盖计划");
        assert!(!v.frozen, "未冻结");
    }

    /// TD-29：`set_inject_speed` 是命令层写「下一帧速度」的唯一入口（`setSingleVehicleSpeed`
    /// / `setMultipleVehiclesSpeed` / 两条加速度命令的写入点）。
    #[test]
    fn set_inject_speed_writes_next_frame_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        {
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.set_inject_speed(12.5);
            assert_eq!(v.inject_next_speed, Some(12.5), "写入下一帧速度");
        }
        {
            // 边界：0 是合法的「下一帧速度」，不是清空
            let v = sim.vehicles.get_mut("v").expect("车在网");
            v.set_inject_speed(0.0);
            assert_eq!(v.inject_next_speed, Some(0.0), "0.0 合法，不等于清空");
        }
    }

    /// TD-29：`set_final_target_lane` 是命令层写目标车道的唯一入口
    /// （`setSingleVehicleTargetLane` / `setMultipleVehiclesTargetLane`）。
    #[test]
    fn set_final_target_lane_writes_and_accepts_none() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 3, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        v.set_final_target_lane(Some(2));
        assert_eq!(v.final_target_lane, Some(2), "写入目标车道");
        // 边界（Falsify）：None = 无目标车道，不是「第 0 车道」
        v.set_final_target_lane(None);
        assert_eq!(v.final_target_lane, None, "None 清回无目标车道");
    }

    /// TD-29：`set_route_plan` 是命令层写路径计划的唯一入口
    /// （`setSingleVehicleRoute` / `setMultipleVehiclesRoute`）。
    ///
    /// **`route_edge` 刻意不被清空**（工单原文要求「同时清空」，实测证据反对）：
    /// `spike-orig-online.md` §Q7(b) 逐条覆盖实测 —— 在 edge1 的车上先 `setRoute('1 2')`
    /// （命中当前边 ⇒ `routeEdgeId` 4→2），再 `setRoute('3 4')`（map 无 key=1）⇒
    /// **`routeEdgeId` 仍为 2**。若写 plan 时清空 `route_edge`，`route_edge_id()` 会从
    /// 字段回落到 `route.last()` = 4，该实测与 parity 的
    /// `setSingleVehicleRoute.future_edge_no_immediate` 检查会一起被打破。
    #[test]
    fn set_route_plan_writes_plan_and_preserves_route_edge() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        v.set_route_plan(BTreeMap::from([(1, 2)]));
        assert_eq!(v.route_map, BTreeMap::from([(1, 2)]), "计划写入");

        // 先让 `refresh_route` 把 route_edge 写成 2（等价于实测的第一次 setRoute('1 2')）
        v.route_edge = RouteEdge::Planned(2);
        // 再把计划换成「不含当前边」的 {3:4} —— 实测下 routeEdgeId 仍是 2
        v.set_route_plan(BTreeMap::from([(3, 4)]));
        assert_eq!(v.route_map, BTreeMap::from([(3, 4)]), "计划被整体替换");
        assert_eq!(
            v.route_edge,
            RouteEdge::Planned(2),
            "写 plan 不得清 route_edge（spike §Q7(b)：routeEdgeId 仍 2，不是回落到终点边 4）"
        );

        // 边界（Falsify）：空 map 合法，表示「无覆盖计划」
        v.set_route_plan(BTreeMap::new());
        assert!(v.route_map.is_empty(), "空 map = 无覆盖计划");
    }

    /// TD-29：`set_route_edge` 写三态 `route_edge`（`Unset` / `Planned(e)` / `Exhausted`）。
    #[test]
    fn set_route_edge_writes_three_states() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        // 三态：未改写 / 计划命中 / 计划未命中（实测 −1）
        v.set_route_edge(RouteEdge::Planned(3));
        assert_eq!(v.route_edge, RouteEdge::Planned(3), "命中 = 目标边");
        v.set_route_edge(RouteEdge::Exhausted);
        assert_eq!(v.route_edge, RouteEdge::Exhausted, "未命中 = Exhausted（不是 Unset）");
        v.set_route_edge(RouteEdge::Unset);
        assert_eq!(v.route_edge, RouteEdge::Unset, "Unset = 从未被计划改写");
    }

    /// TD-29：`freeze()` 是命令层冻结车辆的写法入口（`moveSingleVehicle` /
    /// `moveMultipleVehicles` 落位后）。
    ///
    /// Falsify 重点：**重复调用幂等**（原版 `setMoved(true)` 是幂等置位，不是计数）；
    /// 且冻结**不清 speed**（实测 `speed` 保持原值）。
    #[test]
    fn freeze_is_idempotent_and_keeps_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "v", 1, 1, 10.0);
        let v = sim.vehicles.get_mut("v").expect("车在网");
        let speed_before = v.speed;
        assert!(!v.frozen, "前置：未冻结");

        v.freeze();
        assert!(v.frozen, "冻结置位");
        assert_eq!(v.speed, speed_before, "冻结不清 speed");

        // 重复冻结：幂等，不变式不变
        v.freeze();
        v.freeze();
        assert!(v.frozen, "重复 freeze 仍为冻结");
        assert_eq!(v.speed, speed_before, "重复 freeze 仍不清 speed");
    }

    /// TD-29 Falsify ①（**本债的真实前科**）：回合 1 设了全部 5 个字段 → `reset()` →
    /// 回合 2 的**整条轨迹**必须与「全新 sim 直接跑回合 2」逐帧完全一致。
    ///
    /// 与上一个测试的区别：那个断言回合 2 车的**初始字段**干净；这个断言**整回合的行为**
    /// （步数、时刻、位置、速度、车道、route）逐帧一致 —— 前科是「第 1 回合
    /// `setRsuSpeedLimit` 的状态污染第 2 回合的行为」，只查初始字段抓不到那类污染。
    #[test]
    fn reset_gives_round_two_the_same_trajectory_as_a_fresh_sim() {
        // 回合 2 的轨迹采样：跑固定步数，每步记全车队的状态签名
        fn rollout(sim: &mut Simulator, steps: usize) -> Vec<String> {
            let mut frames = Vec::new();
            for _ in 0..steps {
                sim.step();
                let mut ids: Vec<&String> = sim.vehicles.keys().collect();
                ids.sort();
                let mut sig = String::new();
                for id in ids {
                    let v = &sim.vehicles[id];
                    sig.push_str(&format!(
                        "{}:e{}L{}p{:.4}s{:.4}r{:?};",
                        id, v.edge, v.lane, v.pos, v.speed, v.route
                    ));
                }
                frames.push(sig);
            }
            frames
        }

        // 污染侧：回合 1 设置全部 5 个写入型字段，然后 reset
        let mut polluted = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut polluted, 30);
        {
            let v = polluted.vehicles.get_mut(&id).expect("车在网");
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        polluted.reset();
        let after_reset = rollout(&mut polluted, 120);

        // 对照侧：全新 sim，不经过任何污染与 reset
        let mut fresh = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let fresh_frames = rollout(&mut fresh, 120);

        assert_eq!(
            after_reset, fresh_frames,
            "回合 2 轨迹必须与全新 sim 逐帧一致（跨回合污染 = 本债的真实前科）"
        );
        assert!(
            after_reset.iter().any(|f| !f.is_empty()),
            "前置：120 步内确有车在跑（否则全空帧的相等是伪断言）"
        );
    }

    /// TD-29 Falsify ③：方法调用顺序无关 —— 先设 speed 再设 lane，与反过来结果一致。
    #[test]
    fn write_methods_are_order_independent() {
        fn build(order: bool) -> Vehicle {
            let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
            put_car(&mut sim, "v", 1, 1, 10.0);
            let v = sim.vehicles.get_mut("v").expect("车在网");
            if order {
                v.set_inject_speed(12.5);
                v.set_final_target_lane(Some(2));
                v.set_route_plan(BTreeMap::from([(1, 2)]));
            } else {
                v.set_route_plan(BTreeMap::from([(1, 2)]));
                v.set_final_target_lane(Some(2));
                v.set_inject_speed(12.5);
            }
            v.clone()
        }
        let a = build(true);
        let b = build(false);
        assert_eq!(a.inject_next_speed, b.inject_next_speed);
        assert_eq!(a.final_target_lane, b.final_target_lane);
        assert_eq!(a.route_map, b.route_map);
        assert_eq!(a.route_edge, b.route_edge);
        assert_eq!(a.frozen, b.frozen);
    }

    /// 验收 2（含 Falsify ②）：`reset()` 之后所有 M1 状态与两处既有泄漏都回到初始值；
    /// 连续 `reset()` 两次不 panic 且状态同样干净（`build_vsl_zone()` 可重复调用）。
    #[test]
    fn reset_clears_extensions() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        // 手工污染：共享限速、注入速度、两张 tick 表、统计表、VSL latch、诊断计数
        sim.vsl.type_max_speed.insert(3, 5.0);
        // TD-29：5 个命令写入型字段**全部**置为非默认值（走新方法，与命令层同一入口）
        {
            let v = sim.vehicles.get_mut(&id).unwrap();
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        sim.departed_tick.push("x".to_string());
        sim.arrived_tick.push("y".to_string());
        sim.vsl.vsl_latched.insert(id.clone(), true);
        sim.stats.veh_steps = 12;
        assert!(!sim.veh_stats.is_empty(), "前置：统计表里有车");

        for round in 0..2 {
            sim.reset();
            // 按车型共享的上限回到 XML 原值（`VehicleType::default().max_speed`）
            assert_eq!(sim.vsl.type_max_speed[&3], VehicleType::default().max_speed, "round {round}");
            assert!(sim.vsl.vsl_latched.is_empty(), "round {round}");
            assert!(sim.veh_stats.is_empty(), "round {round}");
            assert!(sim.departed_tick.is_empty(), "round {round}");
            assert!(sim.arrived_tick.is_empty(), "round {round}");
            assert!(sim.vehicles.is_empty(), "round {round}");
            assert_eq!(sim.stats.veh_steps, 0, "round {round}");
            // 再污染一次，验证第二轮 reset 依然清得干净（重复调用不得累加/错序）
            sim.vsl.type_max_speed.insert(3, 5.0);
            sim.vsl.vsl_latched.insert("z".to_string(), true);
            sim.veh_stats.entry("z".to_string()).or_default();
            sim.departed_tick.push("x".to_string());
            sim.arrived_tick.push("y".to_string());
            sim.stats.veh_steps = 3;
        }
    }

    /// TD-29 结构性断言：这 5 个命令写入型字段**全部非默认值**的 sim，`reset()` 后
    /// 回合 2 新投放的车与「全新 sim 直接投放的车」逐字段一致。
    ///
    /// 为什么这样写：这 5 个字段都是**车辆级**的，`reset()` 靠 `vehicles.clear()` 一并清掉
    /// ——所以「漏登记清理项」在这 5 个字段上**由结构消除**，不再需要人工登记。本测试锁的是
    /// 这条结构保证本身：只要 `reset()` 改成保留车辆、或某个字段被挪到 sim 级，它立刻失败。
    #[test]
    fn reset_leaves_no_command_written_state_for_next_round() {
        let mut polluted = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut polluted, 30);
        {
            let v = polluted.vehicles.get_mut(&id).expect("车在网");
            v.set_inject_speed(7.0);
            v.set_final_target_lane(Some(2));
            v.set_route_plan(BTreeMap::from([(1, 2)]));
            v.set_route_edge(RouteEdge::Exhausted);
            v.freeze();
        }
        polluted.reset();

        // 回合 2：清洗过的 sim 重新投放
        let got = run_until_vehicle(&mut polluted, 30);
        let v = &polluted.vehicles[&got];
        assert_eq!(v.inject_next_speed, None, "回合 2 无继承的下一帧速度");
        assert_eq!(v.final_target_lane, None, "回合 2 无继承的目标车道");
        assert!(v.route_map.is_empty(), "回合 2 无继承的路径计划");
        assert_eq!(v.route_edge, RouteEdge::Unset, "回合 2 无继承的三态标记");
        assert!(!v.frozen, "回合 2 的车不得继承冻结");

        // 对照：全新 sim 直接跑到第 1 辆车（不经过 reset）
        let mut fresh = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let fresh_id = run_until_vehicle(&mut fresh, 30);
        let f = &fresh.vehicles[&fresh_id];
        assert_eq!(v.inject_next_speed, f.inject_next_speed, "与全新 sim 一致");
        assert_eq!(v.final_target_lane, f.final_target_lane, "与全新 sim 一致");
        assert_eq!(v.route_map, f.route_map, "与全新 sim 一致");
        assert_eq!(v.route_edge, f.route_edge, "与全新 sim 一致");
        assert_eq!(v.frozen, f.frozen, "与全新 sim 一致");
    }

    /// 验收 3：两张 tick 表都是**本步增量**——`step()` 开头清空。
    #[test]
    fn step_clears_departed_tick() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        sim.departed_tick.push("x".to_string());
        sim.arrived_tick.push("y".to_string());
        sim.step();
        assert!(sim.departed_tick.is_empty(), "departed 是本步增量");
        assert!(sim.arrived_tick.is_empty(), "arrived 是本步增量");
    }

    /// 验收 4：每车每步一次采样，记到**步后**所在边；移除车辆后统计仍保留（「曾出现」）。
    #[test]
    fn veh_stats_records_entrance_and_sample() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        for _ in 0..3 {
            sim.step();
        }
        let edge = sim.vehicles[&id].edge;
        let stat = sim.veh_stats[&id].edges.get(&edge).expect("当前边应有统计");
        assert!(stat.entrance_t.is_some(), "投放时写 entry 时刻");
        assert!(stat.speed_n > 0, "应已有速度采样");
        assert!(stat.average_speed().is_some());
        // 移除后：车辆表里没有它，统计表里仍保留（原版读 allVehicleMap）
        assert!(sim.remove_vehicle(&id));
        assert!(!sim.vehicles.contains_key(&id));
        assert!(sim.veh_stats.contains_key(&id), "移除不删统计");
    }

    /// 验收 5：只有「驶出路网」入 `arrived_tick`；`remove_vehicle` 不写该表。
    #[test]
    fn arrived_tick_only_on_exit() {
        // 单路段、无连接器 ⇒ 走到末端即驶出
        let mut sim = Simulator::new(straight_net(1, 20.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let mut arrived = false;
        for _ in 0..200 {
            sim.step();
            if sim.arrived_tick.contains(&id) {
                arrived = true;
                break;
            }
        }
        assert!(arrived, "走到末端应进 arrived_tick");
        assert!(!sim.vehicles.contains_key(&id), "驶出后不在车辆表");
        assert!(sim.veh_stats.contains_key(&id), "驶出后统计仍在");
        // 反例：内部移除路径不写 arrived_tick（清空后移除，表应保持空）
        let id2 = run_until_vehicle(&mut sim, 30);
        sim.arrived_tick.clear();
        assert!(sim.remove_vehicle(&id2));
        assert!(sim.arrived_tick.is_empty(), "remove_vehicle 不得写 arrived_tick");
        assert!(!sim.remove_vehicle("不存在的车"), "不存在的 id 返回 false");
    }

    /// 验收 6：`sim.rs` 不再有私有的 `lane_center_offset`——`interpolate` 的横向偏移
    /// 与 `crate::geom::lane_center_offset` 逐位一致（唯一实现点在 geom）。
    #[test]
    fn interpolate_uses_geom_lane_center_offset() {
        let r = road4();
        for lane in [1, 2] {
            let (_, y) = interpolate(&r, 10.0, lane);
            let off = crate::geom::lane_center_offset(&r, lane);
            // 路段沿 +x ⇒ 法向 = (0, 1)，故 y = 起点 y + 偏移
            assert!((y - (1980.58 + off)).abs() < 1e-9, "lane={lane} y={y} off={off}");
        }
    }

    /// Falsify ①：受控车与目标车道字段**同时置位**时行为必须确定——
    /// 本步速度 = 注入值（跳过跟驰），不参与换道决策（车道不变），目标车道不清。
    ///
    /// `LS_SPAWN_HOLD_STEPS=0`：本用例的被测机理是「受控只维持一步」，而默认 4 步保持期
    /// 会在这 4 步里把速度**同样**钉住 ⇒「第 2 步速度 > 3.0」不再能区分「受控已结束」与
    /// 「保持期把速度钉住」。显式关闭保持期以恢复原意图（不弱化任何断言）。
    #[test]
    fn controlled_vehicle_ignores_target_lane_for_one_step() {
        let mut sim = Simulator::new_with_config(
            straight_net(1, 300.0, 2, 20.0),
            0.1,
            &config_with(&[("LS_SPAWN_HOLD_STEPS", Some("0"))]),
        );
        let id = run_until_vehicle(&mut sim, 30);
        let lane0 = sim.vehicles[&id].lane;
        {
            let v = sim.vehicles.get_mut(&id).expect("车在路网");
            v.inject_next_speed = Some(3.0);
            v.final_target_lane = Some(if lane0 == 1 { 2 } else { 1 });
        }
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "受控车速度 = 注入值");
        assert_eq!(v.inject_next_speed, None, "受控只维持一步");
        assert_eq!(v.lane, lane0, "受控车本步不换道");
        assert!(v.final_target_lane.is_some(), "目标车道永不清");
        // 第二步恢复跟驰：速度不再被钉在 3.0（自由流加速）
        sim.step();
        assert!(sim.vehicles[&id].speed > 3.0, "第二步入跟驰/自由流");
    }

    /// 冻结车（`frozen`）不参与速度计算也不再位移，但仍在车辆表里（静止障碍），且永不复位。
    #[test]
    fn frozen_vehicle_keeps_position_and_speed() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let (pos0, speed0) = {
            let v = &sim.vehicles[&id];
            (v.pos, v.speed)
        };
        sim.vehicles.get_mut(&id).expect("车在路网").frozen = true;
        for _ in 0..10 {
            sim.step();
        }
        let v = &sim.vehicles[&id];
        assert_eq!(v.pos, pos0, "冻结车不得位移");
        assert_eq!(v.speed, speed0, "冻结车不参与速度计算");
        assert!(v.frozen, "frozen 永不复位");
    }

    /// T-719（TD-22 重开）：冻结车**接受注入速度**（原版在线实测），但位置不动。
    ///
    /// 期望值来自 `.scratch/td-burndown/evidence/T-719-probe.md` §1/§4 的原始响应：
    /// 冻结车跳过的是「算下一步速度」与「推进位移」，`lastSpeed/speed/acceleration`
    /// 落地段照跑 ⇒ 注入值生效、`acceleration = (注入值 − 原速度)/dt`、`pos` 不变；
    /// 无新注入时速度黏住、`last_speed` 每步刷成 `speed`、`acceleration` 归零（§6）。
    #[test]
    fn frozen_vehicle_applies_injected_speed_without_moving() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let (pos0, speed0) = {
            let v = &sim.vehicles[&id];
            (v.pos, v.speed)
        };
        {
            let v = sim.vehicles.get_mut(&id).expect("车在路网");
            v.frozen = true;
            v.inject_next_speed = Some(3.0);
        }
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "注入速度生效");
        assert_eq!(v.last_speed, speed0, "`last_speed` = 注入前的速度");
        assert!((v.accel - (3.0 - speed0) / 0.1).abs() < 1e-9, "accel = (3 − speed0)/dt，实际 {}", v.accel);
        assert_eq!(v.pos, pos0, "冻结车不得位移");
        assert_eq!(v.inject_next_speed, None, "注入消费后清空");

        // 无新注入：速度黏住、lastSpeed 刷成 speed、accel 归零（探针 §6 的形态）
        for _ in 0..4 {
            sim.step();
            let v = &sim.vehicles[&id];
            assert_eq!(v.speed, 3.0, "速度保持（不衰减不加速）");
            assert_eq!(v.last_speed, 3.0, "lastSpeed 每步刷成当前速度");
            assert_eq!(v.accel, 0.0, "acceleration 恒 0");
            assert_eq!(v.pos, pos0, "仍不位移");
        }
        assert!(sim.vehicles[&id].frozen, "frozen 永不复位");
    }

    /// T-719 反泄漏护栏：**未冻结**的自然车收到同一注入时，速度与位移**都**照旧生效。
    ///
    /// 冻结分支的改动只能影响 `frozen == true` 的车；默认构建（无 `moveSingleVehicle`）
    /// 一辆冻结车都没有，本断言是「G1 逐字节不变」之外的行为级守卫。
    #[test]
    fn unfrozen_vehicle_with_injection_still_moves() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 20.0), 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let pos0 = sim.vehicles[&id].pos;
        sim.vehicles.get_mut(&id).expect("车在路网").inject_next_speed = Some(3.0);
        sim.step();
        let v = &sim.vehicles[&id];
        assert_eq!(v.speed, 3.0, "受控一步：速度 = 注入值");
        assert!((v.pos - (pos0 + 3.0 * sim.dt)).abs() < 1e-9,
                "未冻结车按注入速度位移，实际 Δpos = {}", v.pos - pos0);
    }

    /// Falsify ③：**每车每步只记一次**——路网无出口时，所有边的 `speed_n` 之和必须
    /// 恰等于诊断计数器 `stats.veh_steps`（双记会让它翻倍）。同时锁住「采样跟着边切换走」：
    /// 跨边之后新边开始累计、旧边停止。
    #[test]
    fn veh_stats_samples_once_per_step() {
        // (a) 无出口：Σ speed_n == veh_steps
        let mut sim = Simulator::new(straight_net(1, 1000.0, 2, 20.0), 0.1);
        for _ in 0..40 {
            sim.step();
        }
        let total: u64 = sim.veh_stats.values()
            .flat_map(|s| s.edges.values())
            .map(|e| e.speed_n)
            .sum();
        assert!(total > 0, "应有采样");
        assert_eq!(total, sim.stats.veh_steps, "每车每步恰一次（双记会让它翻倍）");
        assert!(sim.arrived_tick.is_empty(), "无出口 ⇒ 不应有驶离");

        // (b) 跨边那一步：旧边计数不变、新边恰好 +1
        let mut net = straight_net(1, 20.0, 2, 20.0);
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 10.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        net.car_inputs[0].end_time = 1.0;
        net.car_inputs[0].volume = 5.0;
        let mut sim = Simulator::new(net, 0.1);
        let id = run_until_vehicle(&mut sim, 30);
        let before = sim.veh_stats[&id].edges.get(&1).map(|e| e.speed_n).unwrap_or(0);
        let mut crossed = false;
        for _ in 0..100 {
            let old_edge = sim.vehicles.get(&id).map(|v| v.edge);
            let old_n = old_edge.and_then(|e| sim.veh_stats[&id].edges.get(&e)).map(|e| e.speed_n);
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { continue };
            if Some(v.edge) != old_edge {
                let new_n = sim.veh_stats[&id].edges.get(&v.edge).map(|e| e.speed_n).unwrap_or(0);
                assert_eq!(new_n, 1, "新边在本步只应记 1 次样本");
                if let (Some(e0), Some(n0)) = (old_edge, old_n) {
                    let after_n = sim.veh_stats[&id].edges.get(&e0).map(|e| e.speed_n).unwrap_or(0);
                    assert_eq!(after_n, n0, "跨边那一步旧边不再增加样本");
                }
                crossed = true;
                break;
            }
        }
        assert!(crossed, "20 m 路段应在一个盖内跨到 edge2");
        assert!(before > 0, "跨边前 edge1 已有样本");
    }

    /// `lane_speed_cap` 删掉末尾 `.min(params.max_speed)` 的验收点（T-104 验收 6）：
    ///
    /// 1. **默认构建**下与旧「三路 min」逐位相同（`type_max_speed == XML == params.max_speed`
    ///    ⇒ 第三个 `.min` 是恒等，删除无影响 —— 这是 G1 之外的单测背书）；
    /// 2. 共享上限**可以调高**：调到车道限速时上限真的抬到车道限速（旧实现会被 XML 常量夹住）。
    #[test]
    fn lane_speed_cap_matches_type_cap_at_default() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        // 车道限速抬到 100，让「按车型共享的上限」成为约束项
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 100.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 100.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default(); // type_id 3, max_speed 33.33（XML 原值）
        // (1) 与旧三路 min 逐位相同
        let old_formula = 100.0_f64.min(params.max_speed).min(params.max_speed);
        assert_eq!(sim.lane_speed_cap(1, 1, &params), old_formula, "默认下第三个 .min 是恒等");
        assert!((sim.lane_speed_cap(1, 1, &params) - 33.33).abs() < 1e-9, "默认 = XML 上限");
        // (2) 调高：共享上限真的生效（旧 `.min(params.max_speed)` 会把它夹回 33.33）
        sim.vsl.type_max_speed.insert(3, 40.0);
        assert!((sim.lane_speed_cap(1, 1, &params) - 40.0).abs() < 1e-9, "调高必须生效");
        // 调到车道限速：上限 = 车道限速（共享上限不再是天花板）
        sim.vsl.type_max_speed.insert(3, 100.0);
        assert_eq!(sim.lane_speed_cap(1, 1, &params), 100.0, "抬到车道限速");
    }

    /// **T-309 / TD-48 核心 AC**：`setLaneSpeedLimit` 写进 `LaneOverlay` 后，
    /// `lane_speed_cap` 必须读到覆盖值（而不是永远读 XML 静态值）。
    ///
    /// 源码依据：`CalculateSpeed.java:79` 读的是 `currentLane.getLane().getSpeed()`
    /// ——**可变字段**，而 `ChangeEdgeState.java:31` 的 `setSpeed` 写的正是同一字段
    /// （`entity/Lane.java:27 private Float speed`）。⇒ 原版「写」与「动力学读」同源。
    ///
    /// 修前实测（M3 期末四轴）：写 2.0 后 180 个速度样本均值逐位不变、180/180 超限。
    #[test]
    fn lane_speed_cap_reads_overlay_after_set_speed_limit() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default();
        // 写前：XML 静态值（30.0）
        assert!((sim.lane_speed_cap(1, 1, &params) - 30.0).abs() < 1e-9, "写前 = XML 30.0");
        // 写覆盖层：降到 2.0
        sim.lanes.set_speed_limit(1, 1, 2.0);
        assert_eq!(sim.lanes.speed_limit(1, 1, 30.0), 2.0, "覆盖层写入应成功");
        // **核心断言**：动力学必须读到 2.0（修前这里是 30.0 ⇒ 必红）
        assert!((sim.lane_speed_cap(1, 1, &params) - 2.0).abs() < 1e-9,
                "写入限速后 lane_speed_cap 必须是 2.0，实际 {}",
                sim.lane_speed_cap(1, 1, &params));
        // 相邻车道不受影响
        assert!((sim.lane_speed_cap(1, 2, &params) - 30.0).abs() < 1e-9, "lane 2 不受影响");
        // reset 后回到 XML 默认
        sim.reset();
        assert!((sim.lane_speed_cap(1, 1, &params) - 30.0).abs() < 1e-9, "reset 后回 XML 30.0");
    }

    /// **T-309**：调高限速也必须生效（不能只降不升），且仍受车型上限约束。
    ///
    /// 源自 `CalculateSpeed.java:95` 的 `min(speedLimit, typeMaxSpeed)` 双层结构。
    #[test]
    fn lane_speed_cap_overlay_respects_type_cap() {
        let mut net = straight_net(1, 300.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let mut sim = Simulator::new(net, 0.1);
        let params = VehicleParams::default(); // type_id 3, max_speed 33.33
        // 调高到 100 ⇒ 受 type_cap 33.33 约束
        sim.lanes.set_speed_limit(1, 1, 100.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 33.33).abs() < 1e-9, "调高到 100 仍受 type_cap 33.33 约束，实际 {cap}");
        // 车型上限抬到 120 ⇒ 覆盖率限速 100 生效
        sim.vsl.type_max_speed.insert(3, 120.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 100.0).abs() < 1e-9, "type_cap 抬到 120 后应回 100.0，实际 {cap}");
        // 降到 5.0 ⇒ 取 5.0
        sim.lanes.set_speed_limit(1, 1, 5.0);
        let cap = sim.lane_speed_cap(1, 1, &params);
        assert!((cap - 5.0).abs() < 1e-9, "降速应立即生效，实际 {cap}");
    }

    /// **`LS_FOLLOW_LANE_CAP` 接线（行为断言，不是字段断言）**。
    ///
    /// 原版 `CalculateSpeed:82` 取 `speedLimit = lane.getSpeed()`，`:91` 作为 `desSpeed` 传入
    /// `followSpeed`，`:115` `Math.min(kraussFollowSpeed, desSpeed)` ⇒ 跟驰被车道限速封顶。
    /// 本实现原本只用 `maxSpeedCopy`（33.33）夹顶 ⇒ 实测 `>30 m/s` 占 2.90%、原版 0 例。
    ///
    /// 判据：**跟驰分支**（有前车、前车足够远使 `vsafe` 不绑定）下把车道限速设成 5.0，
    /// 开关开时末速必须 ≤ 5.0；开关关时必须 > 5.0（证明默认确实没有这层封顶）。
    /// 用跟驰而非自由流是关键——自由流分支本来就取 `min(车道限速, maxSpeed)`，
    /// 在自由流上测这个开关**恒绿**，是伪测试。
    #[test]
    fn follow_lane_cap_switch_caps_follow_branch_only() {
        let mut net = straight_net(1, 5000.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        // 前车在 400 m 外且静止 ⇒ 走跟驰分支（有前车）但缺口极大（`vsafe` 不绑定）
        let run = |enabled: bool| -> f64 {
            let mut sim = Simulator::new(net.clone(), 0.1);
            sim.cfg.follow_lane_cap = enabled;
            sim.lanes.set_speed_limit(1, 1, 5.0);
            put_car(&mut sim, "LEAD", 1, 1, 410.0);
            if let Some(v) = sim.vehicles.get_mut("LEAD") {
                v.speed = 0.0;
            }
            put_car(&mut sim, "EGO", 1, 1, 10.0);
            if let Some(v) = sim.vehicles.get_mut("EGO") {
                v.speed = 0.0;
                v.last_speed = 0.0;
            }
            for _ in 0..100 {
                sim.step();
            }
            sim.vehicles.get("EGO").map(|v| v.speed).unwrap_or(-1.0)
        };
        let off = run(false);
        let on = run(true);
        assert!(off > 5.0 + 1e-6,
                "开关关时跟驰末速应超过车道限速 5.0（证明默认无封顶），实际 {off}");
        assert!(on <= 5.0 + 1e-6,
                "开关开时跟驰末速必须 ≤ 车道限速 5.0，实际 {on}（修前与关时相同 ⇒ 必红）");
    }

    /// **T-309**：自由流分支真的用上了覆盖层限速（端到端，不是只看 `lane_speed_cap`）。
    ///
    /// **口径（重要）**：车道限速**只约束自由流**。`CODE_WIKI.md` §5 第 3 条已记录：
    /// `CalculateSpeed` 的自由流分支用 `freeSpeed(veh, min(车道限速, maxSpeed), 车道限速)`；
    /// 而**跟驰分支**的速度上限走 `maxNextSpeed → getMaxSpeedCopy()`，
    /// `maxSpeedCopy` 只在构造时从 XML `maxSpeed` 赋值一次、`setMaxSpeed` 不改它
    /// （字节码核实：`setMaxSpeedCopy` 全 jar 只在 `VehicleType` 内部出现）。
    /// ⚠ **上面这段的「跟驰分支不受车道限速约束」已被批次 48 证伪**：
    /// 跟驰内部的上限确实是 `maxSpeedCopy`，但 `CalculateSpeed:91` 把车道限速当 `desSpeed`
    /// 传进去、`:115` 又 `Math.min(..., desSpeed)` ⇒ 跟驰**最终**被车道限速封顶。
    /// 实测：本实现 `>30 m/s` 占 2.90%、原版 0 例。这层封顶由 `LS_FOLLOW_LANE_CAP` 提供
    /// （默认关；见 `follow_lane_cap_switch_caps_follow_branch_only`）。
    ///
    /// ⇒ 正确判据不是「所有样本 ≤ 限速」（VSL 只约束自由流这一半仍然成立），而是
    /// **「单车在空车道上（纯自由流）的末速上界被限速压下来」**。
    #[test]
    fn free_flow_speed_is_capped_by_overlay_limit() {
        // 同一台车两种配置：不限速 vs 限速 5.0，比自由流末速。
        // 路段取 5000 m 且只跑 100 步（10 s）—— 保证车不会驶出路网（取不到 `speed` 会返回 -1）。
        let mut net = straight_net(1, 5000.0, 2, 0.0);
        for road in net.roads.values_mut() {
            road.lanes = vec![
                LaneInfo { no: 1, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
                LaneInfo { no: 2, width: 3.5, speed: 30.0, acceleration: false,
                           solid_left: Vec::new(), solid_right: Vec::new(), node_id: 0 },
            ];
        }
        let run = |limit: Option<f64>| -> f64 {
            let mut sim = Simulator::new(net.clone(), 0.1);
            if let Some(v) = limit {
                sim.lanes.set_speed_limit(1, 1, v);
            }
            // 只放这一辆车 + 空车道 ⇒ 无前车 ⇒ 走自由流分支
            put_car(&mut sim, "FF1", 1, 1, 10.0);
            if let Some(v) = sim.vehicles.get_mut("FF1") {
                v.speed = 0.0;
                v.last_speed = 0.0;
            }
            // 跑 100 步（10 s）足以从 0 加速到自由流上限
            for _ in 0..100 {
                sim.step();
            }
            sim.vehicles.get("FF1").map(|v| v.speed).unwrap_or(-1.0)
        };
        let base = run(None);
        let capped = run(Some(5.0));
        assert!(base > 5.0 + 1e-6, "基线自由流末速应超过 5.0，实际 {base}");
        assert!(capped <= 5.0 + 1e-6,
                "限速 5.0 后自由流末速必须 ≤ 5.0，实际 {capped}（修前与基线相同 ⇒ 必红）");
    }

    // ============ T-105 目标车道钩子（LC2013 强制换道）============
    //
    // 期望值来源：`LC2013ModelImpl.isWillingToChangeLane:156-164` / `getTargetLane:343-351`
    // （共识 §4.3 伪码）+ 线上实测 `spike-orig-online.md` §Q4(f)。

    /// **测试适配器：把「仿真状态 → 快照 → 纯决策」这一跳走一遍**（TD-54）。
    ///
    /// 为什么需要它：`lc_pick_decide` 的入参是只读快照，而测试手里只有 `Simulator` + `LaneIndex`。
    /// 这个适配器**逐字复刻生产调用点的翻译**（`gain_ok = ok && change_target_admissible`、
    /// `safe = gain_ok && is_safe_to_change`），因此测试仍然打在**生产用的决策函数**上，
    /// 而不是打在某个只给测试用的包装器上（本仓教训：〈测试直调内部函数替代被测路径等于没测〉）。
    fn decide_gain_for_test(
        sim: &Simulator,
        v: &Vehicle,
        left_ok: bool,
        right_ok: bool,
        left_benefit: f64,
        right_benefit: f64,
        index: &LaneIndex,
    ) -> GainChoice {
        let gain_ok_left = left_ok && sim.change_target_admissible(v.edge, v.lane - 1, v.params.type_id);
        let gain_ok_right = right_ok && sim.change_target_admissible(v.edge, v.lane + 1, v.params.type_id);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left,
            gain_ok_right,
            safe_left: gain_ok_left && sim.is_safe_to_change(v, v.edge, v.lane - 1, index),
            safe_right: gain_ok_right && sim.is_safe_to_change(v, v.edge, v.lane + 1, index),
            left_benefit,
            right_benefit,
            mandatory: false,
            forced: None,
            escape_side: None,
            reaches_left: false,
            reaches_right: false,
            count_left: 0,
            count_right: 0,
        };
        match lc_pick_decide(&inp) {
            LcPickDecision::Target { lane, .. } => GainChoice::Side(lane - v.lane),
            LcPickDecision::NoTarget(LcNoTarget::GainBothBlocked) => {
                GainChoice::NoTarget(GainNoTargetReason::BothBlocked)
            }
            LcPickDecision::NoTarget(_) => GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed),
        }
    }

    /// 测试适配器（强制分支）：同 [`decide_gain_for_test`]，走生产用的 `lc_pick_decide`。
    fn decide_mandatory_for_test(
        sim: &Simulator,
        v: &Vehicle,
        left_ok: bool,
        right_ok: bool,
        index: &LaneIndex,
    ) -> Option<i32> {
        let next_edge = v.route.first().copied();
        let reaches = |cand: i32| next_edge.map(|ne| sim.lane_reaches(v.edge, cand, ne)).unwrap_or(true);
        let inp = LcPickInput {
            lane: v.lane,
            left_ok,
            right_ok,
            gain_ok_left: false,
            gain_ok_right: false,
            safe_left: false,
            safe_right: false,
            left_benefit: 0.0,
            right_benefit: 0.0,
            mandatory: true,
            forced: None,
            escape_side: None,
            reaches_left: reaches(v.lane - 1),
            reaches_right: reaches(v.lane + 1),
            count_left: sim.count_lane(v.edge, v.lane - 1, index),
            count_right: sim.count_lane(v.edge, v.lane + 1, index),
        };
        match lc_pick_decide(&inp) {
            LcPickDecision::Target { lane, .. } => Some(lane),
            LcPickDecision::NoTarget(_) => None,
        }
    }

    // ============ T-106 路径 2 条 + `route_map` + 确定性 BFS `refresh_route` ============
    //
    // 期望值来源：`spike-orig-online.md` §Q7（权威实测：`4 → 3 → −1` 序列、`n<2` token 为 no-op、
    // 不校验边存在性）+ 工单 §6 验收条。断言只落在公共接口（`route_between` / `refresh_route` /
    // `step()` 后的车辆状态），不碰私有实现表达式。

    // ============ TD-16（T-717）：注入车前 4 步保持初速 ============
    //
    // 期望值来源：原版在线探针 `.scratch/td-burndown/evidence/probe-orig.md` §TD-16 的逐字响应
    // （`addVehicle` 注入 type3 车，前 4 步 `speed` 恒 16.67、第 5 步 17.37；`position`
    // 81.667 → 83.334 → 85.001 → 86.668 → 88.405）。下文断言里的 16.67 / 17.37 / 1.667 / 1.737
    // 都取自该文件，**不**复用实现表达式。

    /// 无需求源的直路（`volume = 0` ⇒ 不会自然投放，只有注入车）。
    ///
    /// 长 1000 m、单车道，保证注入车全程自由流（200 m 内无前车 ⇒ 走 `free_speed` 分支），
    /// 使「加不加速」成为唯一变量。
    fn empty_road_net() -> Network {
        straight_net(1, 1000.0, 1, 0.0)
    }

    /// 通过命令层注入一辆车（`addVehicle` 是外部注入入口，seam = `vehicle_api::dispatch`）。
    fn inject(sim: &mut Simulator, id: &str, pos: f64) {
        let resp = crate::vehicle_api::dispatch(
            "addVehicle",
            &serde_json::json!({"vehicleId": id, "vehicleTypeId": 3,
                                "edgeId": 1, "laneId": 1, "position": pos}),
            sim,
        )
        .expect("addVehicle 应被认领");
        assert_eq!(resp, "添加车辆成功", "注入前提：命令成功");
    }

    /// 读一辆车的 `speed` / `position`（协议面口径，与原版 `getSingleVehicleInfo` 同源）。
    fn read_speed_pos(sim: &Simulator, id: &str) -> (f64, f64) {
        let v = sim.vehicles.get(id).expect("车在网");
        let names = vec!["speed".to_string(), "position".to_string()];
        let m = crate::vehicle_api::vehicle_attrs(sim, v, &names, crate::vehicle_api::AttrMode::Strict)
            .expect("已知键不应报错");
        (
            m["speed"].as_f64().expect("speed 数值"),
            m["position"].as_f64().expect("position 数值"),
        )
    }

    /// 探针实测（TD-16）：`addVehicle` 注入的车前 4 步保持初速，第 5 步才加速。
    ///
    /// 原版 8 步实测前 5 步：`speed` = 16.67/16.67/16.67/16.67/17.37，
    /// `position` = 81.667/83.334/85.001/86.668/88.405（每步位移 1.667 × 4，第 5 步 1.737）。
    #[test]
    fn injected_vehicle_keeps_initial_speed_for_four_steps() {
        let mut sim = Simulator::new(empty_road_net(), 0.1);
        inject(&mut sim, "EXT", 80.0);

        let mut speeds = Vec::new();
        let mut positions = Vec::new();
        for _ in 0..5 {
            sim.step();
            let (sp, pos) = read_speed_pos(&sim, "EXT");
            speeds.push(sp);
            positions.push(pos);
        }

        // 前 4 步保持初速（16.67 = 车型 3 的 normSpeed，探针原值）
        for (i, sp) in speeds.iter().take(4).enumerate() {
            assert_eq!(*sp, 16.67, "第 {} 步应保持初速 16.67，实际 {sp}", i + 1);
        }
        // 第 5 步才加速（探针值 17.37 = 16.67 + 7.0 × 0.1）
        assert!(speeds[4] > 16.67, "第 5 步应加速，实际 {}", speeds[4]);
        assert_eq!(speeds[4], 17.37, "第 5 步 speed 应为探针值 17.37");

        // 保持期内位置照常推进（不是停住）：起点 80.0，每步 +1.667
        assert!(positions[0] > 80.0, "第 1 步 position 必须推进，实际 {}", positions[0]);
        for i in 1..4 {
            assert!(
                positions[i] > positions[i - 1],
                "前 4 步 position 应逐步递增：{positions:?}"
            );
        }
        assert_eq!(positions[0], 81.667, "第 1 步 position（探针值）");
        assert_eq!(positions[3], 86.668, "第 4 步 position（探针值）");
        assert_eq!(positions[4], 88.405, "第 5 步 position（探针值）");
    }

    /// 自然投放的车**默认带 4 步保持期**（源码事实，不是实验开关）。
    ///
    /// 源码依据：原版 `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值为 0，
    /// 对**全体车**（含 `departVehicle` 撒出来的自然车）生效；`< 5` 时
    /// `return vehicleDto.getSpeed()` ⇒ 不加速。T-002 实测原版自然车出生后速度恒定
    /// **恰好 4 步**（占 99.5%）。本实现把同一保持期经 `inject_spawn_steps` 施加到自然投放车，
    /// 默认值复用 `INJECT_SPAWN_HOLD_STEPS`（= 4）；`LS_SPAWN_HOLD_STEPS=0` 可显式关闭。
    ///
    /// `run_until_vehicle` 返回时该车已跑完「投放 + 第 1 步物理推进」，因此
    /// `last_speed` = 投放初速、`speed` = 第 1 步之后的速度 —— 保持期内两者必须**逐字相等**。
    ///
    /// 配置走 `config_with(&[])`（= 全部开关「未设」⇒ 默认 4 步）注入 `new_with_config`，
    /// 与 `controlled_vehicle_ignores_target_lane_for_one_step` 的写法一致：
    /// **不触碰进程环境**（`Simulator::new` → `SimConfig::from_env()` → `std::env::var`）。
    #[test]
    fn naturally_spawned_vehicle_holds_four_steps_from_step_one() {
        // 需求源 20 辆 / 11 s ⇒ 每秒必有投放（整秒边界，0.1 s 步长 ⇒ 10 步一整秒）
        let mut sim = Simulator::new_with_config(
            straight_net(1, 1000.0, 1, 20.0),
            0.1,
            &config_with(&[]),
        );
        let id = run_until_vehicle(&mut sim, 30);

        // 第 1 步：保持期内 speed 与投放初速逐字相等（自由流下若已加速就说明保持期没生效）
        let v = sim.vehicles.get(&id).expect("车在网");
        assert_eq!(
            v.speed, v.last_speed,
            "自然车第 1 步应保持初速（默认保持 4 步）：初速 {} → 第 1 步后 {}",
            v.last_speed, v.speed
        );
        let spawn_speed = v.last_speed;

        // 第 2–4 步仍在保持期内 ⇒ 速度继续逐字不变
        for i in 2..=4 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车在网");
            assert_eq!(v.speed, spawn_speed, "第 {i} 步仍在保持期内，速度应逐字不变");
        }

        // 第 5 步起恢复动力学：自由流下 speed 必须严格大于投放初速
        sim.step();
        let v = sim.vehicles.get(&id).expect("车在网");
        assert!(
            v.speed > spawn_speed,
            "自然车第 5 步应已恢复动力学（保持期只覆盖前 4 步）：{spawn_speed} → {}",
            v.speed
        );

        // 之后继续变化（不是「永久冻结」）
        let mut prev = sim.vehicles[&id].speed;
        for _ in 0..3 {
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { break };
            assert!(v.speed > prev, "自然车过了保持期应持续加速：{prev} → {}", v.speed);
            prev = v.speed;
        }
    }

    /// Falsify ①（TD-16）：**连续注入两辆车（不同时刻），各自独立计 4 步**——不能共用一个计数器。
    ///
    /// 第 2 辆车在第 1 辆已消耗 2 步后注入，因此「共同的步数」在第 3、4 步就会让第 2 辆车提前加速；
    /// 这里断言第 2 辆车也恰好保持 4 步（第 5 步才加速），且两车在重叠窗口内**都**保持初速。
    #[test]
    fn injected_vehicles_hold_speed_independently() {
        // 单车道、3000 m、无需求源：两车相距 1100 m ⇒ 全程互不为前车（纯自由流，
        // 排除「第 2 辆车被第 1 辆挡住而减速」这一干扰因素）。
        let mut sim = Simulator::new(straight_net(1, 3000.0, 1, 0.0), 0.1);
        inject(&mut sim, "A", 100.0);
        // A 先跑 2 步（保持期剩 2）
        for _ in 0..2 {
            sim.step();
        }
        inject(&mut sim, "B", 1200.0);

        // 再连跑 4 步：B 这 4 步必须全程保持初速（若共享计数器，B 会在第 3 步就加速）
        for i in 1..=4 {
            sim.step();
            let (sp_b, _) = read_speed_pos(&sim, "B");
            assert_eq!(sp_b, 16.67, "第 2 辆车第 {i} 步应保持初速（独立计数），实际 {sp_b}");
        }
        // A 在同一时刻已过保持期 ⇒ 已在加速（证明两车不同步）
        let (sp_a, _) = read_speed_pos(&sim, "A");
        assert!(sp_a > 16.67, "第 1 辆车已过保持期应加速，实际 {sp_a}");

        // B 的第 5 步才加速
        sim.step();
        let (sp_b5, _) = read_speed_pos(&sim, "B");
        assert!(sp_b5 > 16.67, "第 2 辆车第 5 步应加速，实际 {sp_b5}");
    }

    /// Falsify ②（TD-16）：注入后立即 `removeVehicle` → 再注入同 id ⇒ 计数器重置为 4
    /// （不是沿用旧状态）。
    ///
    /// 若保持期状态被错误地存成「按 id 的全局表」，重新注入就会继承旧计数（此处还剩 1 步），
    /// 第 2 次注入的车便会提前加速。断言第 2 次注入的车同样恰好保持 4 步。
    #[test]
    fn reinjected_vehicle_restarts_hold_counter() {
        let mut sim = Simulator::new(straight_net(1, 2000.0, 1, 0.0), 0.1);
        inject(&mut sim, "R", 100.0);
        // 消耗 3 步（若状态按 id 存活，重注入后只剩 1 步）
        for _ in 0..3 {
            sim.step();
        }
        let resp = crate::vehicle_api::dispatch(
            "removeVehicle",
            &serde_json::json!({"vehicleId": "R"}),
            &mut sim,
        )
        .expect("removeVehicle 应被认领");
        assert_eq!(resp, "移除车辆成功", "前提：移除成功");
        assert!(!sim.vehicles.contains_key("R"), "前提：车已离开活动表");

        inject(&mut sim, "R", 100.0);
        assert_eq!(
            sim.vehicles["R"].spawn_hold.steps(), INJECT_SPAWN_HOLD_STEPS,
            "重注入同 id 必须重置为完整保持期（4 步），不得沿用旧计数"
        );
        assert!(
            matches!(sim.vehicles["R"].spawn_hold, SpawnHold::Injected(_)),
            "注入路径来源判别位必须为 Injected（TD-120：读点可判别来源）"
        );
        for i in 1..=4 {
            sim.step();
            let (sp, _) = read_speed_pos(&sim, "R");
            assert_eq!(sp, 16.67, "重注入后第 {i} 步应保持初速，实际 {sp}");
        }
        sim.step();
        let (sp5, _) = read_speed_pos(&sim, "R");
        assert!(sp5 > 16.67, "重注入后第 5 步应加速，实际 {sp5}");
    }

    /// TD-147：换道横向完成阈值的口径开关（`LS_LC_LANE_WIDTH`，默认关）。
    ///
    /// 构型：2 车道直线路（`Road.width = 7.0`、每车道 `LaneInfo.width = 3.5`），
    /// 车 `exec_time = 2.7` 进入 `advance_lane_changes` ⇒ 本步推进到 `t = 2.8`，横向偏移
    /// `0.1827·2.8⁵ − 1.1745·2.8⁴ + 2.0175·2.8³ ≈ 3.54 m`：
    /// * 默认（路幅 7.0）⇒ **未完成**，`change` 仍在、`lane` 不变；
    /// * `LS_LC_LANE_WIDTH=1`（源码字面单车道宽 3.5）⇒ **完成**，`lane` 变成 2、`change` 清空。
    ///
    /// 可失败性：两条分支写反、或漏接开关 ⇒ 两侧断言各红一条（构型前提断言会先卡住
    /// 「偏移不落在 [3.5, 7.0)」的坏构型，避免测试退化成恒真）。
    #[test]
    fn lc_lane_width_switch_uses_lane_width_not_road_width() {
        let t = 2.8_f64;
        let offset = LC_LATERAL_COEFF[0] * t.powi(5)
            + LC_LATERAL_COEFF[1] * t.powi(4)
            + LC_LATERAL_COEFF[2] * t.powi(3);
        assert!(
            (3.5..7.0).contains(&offset),
            "构型前提：t=2.8 的横向偏移 {offset:.4} m 必须落在 [3.5, 7.0) —— \
             小于 3.5 两侧都完不成、大于 7.0 两侧都完成，本测试就失去判别力"
        );

        fn run(settings: &[(&str, Option<&str>)]) -> Simulator {
            let net = net_with_points(100.0, 2, &[]);
            let mut sim = Simulator::new_with_config(net, 0.1, &config_with(settings));
            put_car(&mut sim, "C1", 1, 1, 50.0);
            if let Some(v) = sim.vehicles.get_mut("C1") {
                v.change = Some(LaneChange {
                    target: 2,
                    exec_time: 2.7,
                    offset: 0.0,
                });
            }
            sim.advance_lane_changes();
            sim
        }

        let off = run(&[("LS_LC_LANE_WIDTH", None)]);
        assert_eq!(off.vehicles["C1"].lane, 1, "默认（路幅 7.0）在 3.54 m 处不得完成换道");
        assert!(off.vehicles["C1"].change.is_some(), "默认档换道必须仍在途");

        let on = run(&[("LS_LC_LANE_WIDTH", Some("1"))]);
        assert_eq!(on.vehicles["C1"].lane, 2, "源码口径（车道 3.5）在 3.54 m 处必须完成换道");
        assert!(on.vehicles["C1"].change.is_none(), "完成后必须清空换道状态");
    }

    /// TD-150：`Connection` 换段清增益（`LS_NO_LC_RESET_HOP`，**默认开**、`=1` 关）。
    ///
    /// 构型：`highm_topology_net(true)` 的 5 边路网。车在 `edge1 lane1 pos=298`（路长 300、注入速度 30）
    /// 本步位移 3 m > 剩余 2 m ⇒ 进入 `(1,1)→(2,1)`（`ConnKind::Connection`）；另一构型走
    /// `edge2 lane1 → (3,1)`（`ConnKind::RdConnector`）。
    /// * 默认开：`Connection` 清成 0，`RdConnector` 保留（原版 `UpdateVehicleLocation:219-230` 的语义）；
    /// * `LS_NO_LC_RESET_HOP=1`（关）：两种换段都**保留**四个增益（旧默认，G1 等价路径）。
    #[test]
    fn lc_reset_hop_clears_gains_only_on_connection_hops() {
        fn run(edge: i32, next_edge: i32, mechanism_on: bool) -> (f64, f64, f64, f64) {
            let net = highm_topology_net(true);
            let mut sim = if mechanism_on {
                Simulator::new_with_config(net, 0.1, &config_with(&[("LS_NO_LC_RESET_HOP", None)]))
            } else {
                Simulator::new_with_config(
                    net, 0.1, &config_with(&[("LS_NO_LC_RESET_HOP", Some("1"))]))
            };
            put_car(&mut sim, "C1", edge, 1, 298.0);
            if let Some(v) = sim.vehicles.get_mut("C1") {
                v.route = vec![next_edge];
                v.left_speed_gain = 1.0;
                v.left_space_gain = 2.0;
                v.right_speed_gain = 4.0;
                v.right_space_gain = 8.0;
            }
            step_with_speed(&mut sim, "C1", 30.0);
            let v = &sim.vehicles["C1"];
            assert_eq!(v.edge, next_edge, "构型前提：车必须已跨进下一路段（否则测试没覆盖换段支）");
            (v.left_speed_gain, v.left_space_gain, v.right_speed_gain, v.right_space_gain)
        }

        assert_eq!(run(1, 2, true), (0.0, 0.0, 0.0, 0.0), "默认开：Connection 换段必须清 4 个增益");
        assert_eq!(run(1, 2, false), (1.0, 2.0, 4.0, 8.0), "=1 关：Connection 换段保留增益");
        assert_eq!(run(2, 3, true), (1.0, 2.0, 4.0, 8.0),
                   "默认开：RdConnector 换段不得清增益（源码只对 Connection 清）");
    }

    // ============ T-705 TD-09：宏清单生成的 AddAssign 等价性 ============
    //
    // 期望值来自「宏化前的旧实现」——`step()` 里手写的逐字段
    // `self.stats.f += delta.f` 汇总。这里把同一组期望值**独立写成一份显式台账**
    // （逐字段写死字面量），不复用 `AddAssign` 的实现表达式，
    // 因此断言不是恒真的：删掉宏里任一行累加，对应字段就会与台账不符。

    /// 宏清单生成的字段集合与顺序必须与 TD-09 宏化前的 `SimStats` 逐字一致。
    ///
    /// 顺序即 `Debug` 输出顺序（`traj_diag` 的 `[stats]` 行按它比对），故这里也锁顺序。
    #[test]
    fn sim_stats_field_names_and_order_match_pre_macro_declaration() {
        let a = SimStats {
            veh_steps: 1,
            mandatory_slow: 2,
            zip_slow: 3,
            lookahead_lead: 4,
            free: 5,
            dual_occupy: 6,
            conn_blocked: 7,
            lc_yield: 8,
            lc_will_left: 9,
            lc_will_right: 10,
            lc_left_unsafe: 11,
            lc_right_unsafe: 12,
            lc_start_left: 13,
            lc_start_right: 14,
            lc_no_target: 15,
            lc_try_mand: 16,
            lc_try_gain: 17,
            lc_nt_mand: 18,
            lc_nt_gain: 19,
            lc_nt_both_blocked: 20,
            lc_nt_dir_not_allowed: 21,
            lc_line_bound_hit: 22,
            lc_esc_will: 23,
            lc_esc_start: 24,
            lc_esc_unsafe: 25,
            lc_esc_prob_drop: 26,
            zip_cap_sub_half: 27,
            zip_cap_sub_tenth: 28,
            conn_adm_sub_tenth: 29,
            conn_follow_sub_tenth: 30,
            conn_hold_trigger: 31,
            zip_release_hit: 32,
            chain_steps: 33,
            chain_base_centi: 34,
            chain_final_centi: 35,
            chain_cut_steps: 36,
        };
        // 36 个互异值（1..=36）⇒ `Debug` 串里字段名与值恰好一一对应，顺序错位即失配。
        assert_eq!(
            format!("{a:?}"),
            "SimStats { veh_steps: 1, mandatory_slow: 2, zip_slow: 3, lookahead_lead: 4, \
free: 5, dual_occupy: 6, conn_blocked: 7, lc_yield: 8, lc_will_left: 9, lc_will_right: 10, \
lc_left_unsafe: 11, lc_right_unsafe: 12, lc_start_left: 13, lc_start_right: 14, \
lc_no_target: 15, lc_try_mand: 16, lc_try_gain: 17, lc_nt_mand: 18, lc_nt_gain: 19, \
lc_nt_both_blocked: 20, lc_nt_dir_not_allowed: 21, lc_line_bound_hit: 22, lc_esc_will: 23, \
lc_esc_start: 24, lc_esc_unsafe: 25, lc_esc_prob_drop: 26, \
zip_cap_sub_half: 27, zip_cap_sub_tenth: 28, \
conn_adm_sub_tenth: 29, conn_follow_sub_tenth: 30, conn_hold_trigger: 31, \
zip_release_hit: 32, chain_steps: 33, chain_base_centi: 34, \
chain_final_centi: 35, chain_cut_steps: 36 }",
            "字段名/顺序是诊断输出口径：前 26 个字段须与宏化前逐字相同，\
新字段只能追加在尾部（TD-13）"
        );
    }

    /// `AddAssign` 逐字段累加与旧版手写汇总等价（25 个字段全部走非零值，避免恒 0 掩盖漏加）。
    #[test]
    fn add_assign_is_equivalent_to_hand_written_fieldwise_sum() {
        let delta = SimStats {
            veh_steps: 1,
            mandatory_slow: 2,
            zip_slow: 3,
            lookahead_lead: 4,
            free: 5,
            dual_occupy: 6,
            conn_blocked: 7,
            lc_yield: 8,
            lc_will_left: 9,
            lc_will_right: 10,
            lc_left_unsafe: 11,
            lc_right_unsafe: 12,
            lc_start_left: 13,
            lc_start_right: 14,
            lc_no_target: 15,
            lc_try_mand: 16,
            lc_try_gain: 17,
            lc_nt_mand: 18,
            lc_nt_gain: 19,
            lc_nt_both_blocked: 20,
            lc_nt_dir_not_allowed: 21,
            lc_line_bound_hit: 22,
            lc_esc_will: 23,
            lc_esc_start: 24,
            lc_esc_unsafe: 25,
            lc_esc_prob_drop: 26,
            zip_cap_sub_half: 27,
            zip_cap_sub_tenth: 28,
            conn_adm_sub_tenth: 29,
            conn_follow_sub_tenth: 30,
            conn_hold_trigger: 31,
            zip_release_hit: 32,
            chain_steps: 33,
            chain_base_centi: 34,
            chain_final_centi: 35,
            chain_cut_steps: 36,
        };
        // 起点全 0，累加一次后每个字段应等于 delta 自身——即「旧版 += 一遍」的期望值。
        let mut acc = SimStats::default();
        acc += &delta;
        // 手算：0 + delta == delta（25 个字段逐个写死期望，不复用累加表达式）
        assert_eq!(acc.veh_steps, 1);
        assert_eq!(acc.mandatory_slow, 2);
        assert_eq!(acc.zip_slow, 3);
        assert_eq!(acc.lookahead_lead, 4);
        assert_eq!(acc.free, 5);
        assert_eq!(acc.dual_occupy, 6);
        assert_eq!(acc.conn_blocked, 7);
        assert_eq!(acc.lc_yield, 8);
        assert_eq!(acc.lc_will_left, 9);
        assert_eq!(acc.lc_will_right, 10);
        assert_eq!(acc.lc_left_unsafe, 11);
        assert_eq!(acc.lc_right_unsafe, 12);
        assert_eq!(acc.lc_start_left, 13);
        assert_eq!(acc.lc_start_right, 14);
        assert_eq!(acc.lc_no_target, 15);
        assert_eq!(acc.lc_try_mand, 16);
        assert_eq!(acc.lc_try_gain, 17);
        assert_eq!(acc.lc_nt_mand, 18);
        assert_eq!(acc.lc_nt_gain, 19);
        assert_eq!(acc.lc_nt_both_blocked, 20);
        assert_eq!(acc.lc_nt_dir_not_allowed, 21);
        assert_eq!(acc.lc_line_bound_hit, 22);
        assert_eq!(acc.lc_esc_will, 23);
        assert_eq!(acc.lc_esc_start, 24);
        assert_eq!(acc.lc_esc_unsafe, 25);
        assert_eq!(acc.lc_esc_prob_drop, 26);
        assert_eq!(acc.zip_cap_sub_half, 27);
        assert_eq!(acc.zip_cap_sub_tenth, 28);
        assert_eq!(acc.conn_adm_sub_tenth, 29);
        assert_eq!(acc.conn_follow_sub_tenth, 30);
        assert_eq!(acc.conn_hold_trigger, 31);
        assert_eq!(acc.zip_release_hit, 32);

        // 再来一次：两次累加应为 2 × delta —— 锁住「累加」而非「赋值」语义。
        acc += &delta;
        assert_eq!(acc.veh_steps, 2, "第二次累加必须是加法，不是覆盖");
        assert_eq!(acc.lc_esc_unsafe, 50);
        assert_eq!(acc.lc_nt_gain, 38);
        assert_eq!(acc.lc_esc_prob_drop, 52);
        assert_eq!(acc.zip_cap_sub_half, 54);
        assert_eq!(acc.zip_cap_sub_tenth, 56);
        assert_eq!(acc.conn_adm_sub_tenth, 58);
        assert_eq!(acc.conn_follow_sub_tenth, 60);
        assert_eq!(acc.conn_hold_trigger, 62);
        assert_eq!(acc.zip_release_hit, 64);
        assert_eq!(acc.chain_steps, 66);
        assert_eq!(acc.chain_base_centi, 68);
        assert_eq!(acc.chain_final_centi, 70);
        assert_eq!(acc.chain_cut_steps, 72);
    }

    /// `merge_stats` 与 `AddAssign` 同义：`step()` 的汇总口径没在这一层被改写。
    #[test]
    fn merge_stats_accumulates_like_add_assign() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        let delta = SimStats { veh_steps: 7, lc_no_target: 3, lc_esc_unsafe: 2, ..Default::default() };
        sim.merge_stats(&delta);
        sim.merge_stats(&delta);
        assert_eq!(sim.stats.veh_steps, 14);
        assert_eq!(sim.stats.lc_no_target, 6);
        assert_eq!(sim.stats.lc_esc_unsafe, 4);
        assert_eq!(sim.stats.free, 0, "未触碰的字段保持 0");
    }

    // ============ T-705 TD-13：逃逸概率闸门丢弃计数器 ============
    //
    // 场景：三车道直路，lane3 是**有车的加速车道**，被测车在 lane2。
    // 逃逸规则（`LS_LC_ACCEL_ESCAPE=1`）把 lane2 的车抬成 willing 并选 lane1 为目标；
    // lane1 是空车道 ⇒ 执行闸门恒放行，于是每次目标选择只剩三种去向：
    // 概率闸门丢弃（`lc_esc_prob_drop`）/ 实际发起（`lc_esc_start`）/ 安全否决（恒 0）。
    //
    // 期望值不重算实现表达式，而是用**守恒律**：本 fixture 里 lane2 的车是唯一进入
    // 增益分支目标选择的车辆（另一辆在 lane3 且不给 lane2 提供增益），所以
    //   `lc_try_gain == lc_nt_gain + lc_esc_unsafe + lc_esc_start + lc_esc_prob_drop`
    // ——每次「进入目标选择」必然落在且仅落在这四条出口之一。

    // ============ T-712 / TD-03：四组数值口径单元测试 ============
    //
    // 本节的三条口径原则：
    // 1. **期望值全部独立推导**，不来自「跑一遍再把输出抄进断言」——那样等于把当前实现
    //    当规范，测试失去证伪能力。公式来源写在每条测试头上，手算过程逐项列出。
    // 2. 只测**纯函数**或**只读位置与拓扑的小状态**；依赖真实车道占用与步骤时序的整步行为
    //    不在本节范围（造假 fixture 会编码「想象的状态分布」，比不测更糟）。
    // 3. 断言用「物理量 + 闭式解」表达，不用与实现同形的表达式重算期望值（恒真测试）。

    /// Krauss 停车速度的**已知解**：`gap = 10 m` ⇒ 3.2665 m/s（文档记作 3.27）。
    ///
    /// 公式来源：`CarFollowingImpl.maximumSafeStopSpeed`（SUMO Krauss 1997 的闭式解；
    /// 本项目 `CODE_WIKI.md` §3.6 第 6 条 + `maximum_safe_stop_speed` 的 docstring）：
    ///
    /// ```text
    /// b = decel · dt                                  # accel2speed：每步可减掉的速度
    /// n = floor(0.5 − (t + sqrt(s² + 4·(s·(2g/b − t) + t²))·(−0.5)) / s)
    /// h = 0.5·n·(n−1)·b·s + n·b·t
    /// v = n·b + (g − h)/(n·s + t)
    /// ```
    ///
    /// 手算（`decel = normDecel = 1.47`、`t = tau = 2`、`dt = 0.1` ⇒ `b = 0.147`、`g = 10`）：
    /// `2g/b = 136.0544`；根号内 `0.01 + 4·(0.1·134.0544 + 4) = 69.6318`；`sqrt = 8.34457`；
    /// `n = floor(0.5 + 21.72285) = 22`；`h = 0.5·22·21·0.0147 + 22·0.147·2 = 3.39570 + 6.46800 = 9.86370`；
    /// `r = (10 − 9.86370)/(2.2 + 2) = 0.032452`；`v = 22·0.147 + 0.032452 = 3.266452`。
    ///
    /// 与 `CODE_WIKI.md` §3.6 记的「gap = 10 m 的正解 3.27」是同一个数（四舍五入）。
    /// **反事实**：若把 `b` 误当减速度本身（历史笔记的错法），同一条闭式解会给出 **4.731**——
    /// 文档里的 4.73 正是这么来的，所以这条测试同时锁住「`b = decel·dt`」这条源码口径。
    #[test]
    fn krauss_stop_speed_reproduces_documented_gap10_solution() {
        let sim = Simulator::new(Network::default(), 0.1);
        let v = follow::maximum_safe_stop_speed(sim.dt, 10.0, 1.47, 2.0);
        assert!((v - 3.2664523807142856).abs() < 1e-9, "v={v}，手算正解 3.2664524（文档 3.27）");
        // 口径反例：b 若写成 decel（1.47）而不是 decel·dt（0.147），结果会抬到 ≈ 4.731。
        assert!((v - 4.731304347391304).abs() > 1.0, "b=decel 的错误口径会给出 4.73，差 1.4 m/s，必须区分得出");
    }

    /// `maximum_safe_follow_speed` 在**闭式解生效**时的已知解：静止车看到 10 m 前方静止前车。
    ///
    /// 公式来源：`KraussModelImpl.maximumSafeFollowSpeed`（docstring + `CODE_WIKI.md` §3.6）：
    ///
    /// ```text
    /// gap_brake = gap + v_pred²/(2·max(maxDecel, predMaxDecel)) − (minGap + gap_extra)
    /// target    = maximumSafeStopSpeed(gap_brake, maxDecel, tau)
    /// ```
    ///
    /// 手算（默认车型：`maxDecel = 9`、`minGap = 2.5`、`tau = 2`、`dt = 0.1`；`v_pred = 0`）：
    /// * `gap_extra = 0` ⇒ `gap_brake = 10 − 2.5 = 7.5` ⇒ 闭式解 `n = 3`、`h = 5.67`、
    ///   `r = (7.5 − 5.67)/2.3 = 0.795652`、`v = 3·0.9 + 0.795652 = 3.495652`
    /// * `gap_extra = 5` ⇒ `gap_brake = 10 − 7.5 = 2.5` ⇒ 闭式解 `n = 1`、`h = 1.8`、
    ///   `r = (2.5 − 1.8)/2.1 = 1/3`、`v = 0.9 + 1/3 = **37/30**`（精确有理数）
    ///
    /// 两条一起锁住「`min_gap + gap_extra` 从制动可用距离里扣除」这条口径：`gap_extra` 少扣
    /// 5 m 会让静止跟驰速度从 1.23 抬到 3.50。
    #[test]
    fn krauss_follow_speed_at_rest_uses_closed_form_over_gap_minus_min_gap() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        let no_extra = follow::maximum_safe_follow_speed(sim.dt, 10.0, 0.0, 0.0, params.max_decel, &params, 0.0);
        assert!((no_extra - 3.495652173478261).abs() < 1e-9, "v={no_extra}，手算 3.4956522");
        // 与停工速度函数同一口径（gap_brake = 10 − minGap = 7.5）
        let stop = follow::maximum_safe_stop_speed(sim.dt, 7.5, params.max_decel, params.tau);
        assert!((no_extra - stop).abs() < 1e-12, "闭式解生效时应与 stop(gap_brake) 逐位相同");

        let extra5 = follow::maximum_safe_follow_speed(sim.dt, 10.0, 0.0, 0.0, params.max_decel, &params, 5.0);
        assert!((extra5 - 37.0 / 30.0).abs() < 1e-8, "v={extra5}，手算 37/30 = 1.2333…（gap_extra 多扣 5 m）");
    }

    /// 闭式解要求「刹得比 `maxDecel` 更狠」时，走**紧急制动兜底**分支：
    /// 目标速度被夹到 `v_ego − maxDecel·dt`，`gap ≤ 0` 时改用 `emergencyDecel`。
    ///
    /// 公式来源：`maximumSafeFollowSpeed` 后半段 + `KraussModelImpl.calculateEmergencyDeceleration`：
    ///
    /// ```text
    /// orig_safe_decel = (v_ego − target)/dt
    /// 若 orig_safe_decel > maxDecel:
    ///     safe_decel = clamp(1.2·emergencyDecel(gap, v_ego, v_pred, predMaxDecel), [maxDecel, orig])
    ///     target = v_ego − safe_decel·dt
    /// ```
    ///
    /// 手算（`v_ego = v_pred = 20`，默认车型）：
    /// * `gap = 10`：`gap_brake = 10 + 20²/18 − 2.5 = 29.7222` ⇒ 闭式解 `11.481944`；
    ///   `orig = (20 − 11.481944)/0.1 = 85.18 > 9` ⇒
    ///   `pred_brake = 0.5·400/9 = 22.2222`；`d1 = 0.5·400/(10 + 22.2222) = 6.2069 ≤ 9` ⇒
    ///   `safe_decel = max(1.2·6.2069, 9).min(85.18) = 9`（1.2·6.2069 = 7.448 被 `maxDecel` 抬到 9）
    ///   ⇒ `target = 20 − 0.9 = **19.1**`
    /// * `gap = 0`：`emergencyDecel` 的 `gap ≤ 0` 分支直接返回车型 `emergencyDecel = 8` ⇒
    ///   `safe_decel = max(1.2·8, 9) = 9.6` ⇒ `target = 20 − 0.96 = **19.04**`
    ///
    /// 两条一起锁住「1.2 倍紧急减速 + 下界 maxDecel + gap≤0 回落到车型紧急减速」三步：
    /// 去掉 `gap ≤ 0` 判定会让 19.04 变成 19.1，去掉 1.2 系数会让 19.04 变成 19.1 之外的别的值。
    #[test]
    fn krauss_follow_speed_emergency_branch_clamps_to_max_decel() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        // gap = 10：闭式解要求 85.18 m/s² 的减速度，被夹到 maxDecel = 9
        let g10 = follow::maximum_safe_follow_speed(sim.dt, 10.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!((g10 - 19.1).abs() < 1e-9, "v={g10}，手算 20 − 9·0.1 = 19.1");
        // 闭式解本身（11.48）确实低于该值 ⇒ 这条断言真的在测「夹紧」而不是恰好相同
        let stop = follow::maximum_safe_stop_speed(sim.dt, 10.0 + 400.0 / 18.0 - 2.5, params.max_decel, params.tau);
        assert!((stop - 11.481944444131944).abs() < 1e-9, "闭式解 {stop} 应远低于 19.1");

        // gap = 0：车型紧急减速 8 → 1.2·8 = 9.6 生效（这是 gap≤0 分支的唯一痕迹）
        let g0 = follow::maximum_safe_follow_speed(sim.dt, 0.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!((g0 - 19.04).abs() < 1e-9, "v={g0}，手算 20 − 1.2·8·0.1 = 19.04");
    }

    /// 边界输入（`gap = 0` / 负 `gap` / `pred_max_decel = 0` / 极大 `gap`）不得产出
    /// `NaN` / `inf` / 负速度，且各自落在可推导的口径上。
    ///
    /// 手算：
    /// * `gap = 0, v = 0`：`gap_brake = −2.5 < 0` ⇒ 闭式解短路返回 0 ⇒ `target = **0**`
    ///   （车贴车静止，安全速度为 0——这与「起始速度算不出来变成 NaN」是两回事）
    /// * `pred_max_decel = 0`：`emergencyDecel` 里 `0.5·v_pred²/max(0, 1e-9)` 是**除零保护**的
    ///   现场；`v_ego = v_pred = 20` ⇒ `d1 = 400/2/(10 + 2e11) ≈ 1e-9 ≤ 0` 为假 ⇒ 走
    ///   `0.5·(400 − 400)/10 = 0` ⇒ `safe_decel = max(0, 9) = 9` ⇒ `target = **19.1**`
    /// * `gap = −5`（车体重叠的退化态）：`emergencyDecel` 走 `gap ≤ 0` 分支 ⇒ 同 gap=0 的 19.04
    /// * `gap = 1e6`：闭式解无溢出，给出有限大值（> 1000 m/s 属物理荒谬但数值必须有限）
    #[test]
    fn krauss_follow_speed_boundaries_stay_finite_and_non_negative() {
        let sim = Simulator::new(Network::default(), 0.1);
        let params = VehicleParams::default();

        let rest = follow::maximum_safe_follow_speed(sim.dt, 0.0, 0.0, 0.0, params.max_decel, &params, 0.0);
        assert_eq!(rest, 0.0, "贴车静止的安全速度必须是 0");

        let pmd0 = follow::maximum_safe_follow_speed(sim.dt, 10.0, 20.0, 20.0, 0.0, &params, 0.0);
        assert!(pmd0.is_finite(), "pred_max_decel = 0 不得产出 inf/NaN：{pmd0}");
        assert!((pmd0 - 19.1).abs() < 1e-9, "v={pmd0}，手算 19.1（除零保护后回落 maxDecel）");

        let neg = follow::maximum_safe_follow_speed(sim.dt, -5.0, 20.0, 20.0, params.max_decel, &params, 0.0);
        assert!(neg.is_finite() && neg >= 0.0, "负 gap 不得产出 inf/NaN/负速度：{neg}");
        assert!((neg - 19.04).abs() < 1e-9, "v={neg}，手算 19.04（gap≤0 走车型紧急减速）");

        let huge = follow::maximum_safe_follow_speed(sim.dt, 1.0e6, 20.0, 0.0, params.max_decel, &params, 0.0);
        assert!(huge.is_finite() && huge > 1000.0, "极大 gap 必须是有限大值（闭式解不溢出）：{huge}");
    }

    /// 换道概率的**正常分支**：闭式解 `p = (1−f)·exp(safeDistance − followerSpeed) + f·leaderGap/gap2pred`
    /// （`LC2013ModelImpl.calculateLaneChangeProbability:771-801`，见 `lane_change_probability_source` 的
    /// docstring；`f = factorDrivingStyle = 0.8`）。
    ///
    /// 布置（默认车型 `length = 5`，故半车长之和 = 5；`leaderGap`/`gap2pred` 都是**车心距 − 5**）：
    /// * 本车 ego：edge1 lane2 pos=100
    /// * 本车道前车：lane2 pos=115 ⇒ `gap2pred = 15 − 5 = 10`
    /// * 目标 lane1 后车 `fol`：pos=90、速度 5 ⇒ `safeDistance = 10 − 5 = 5`、`followerSpeed = 5`
    /// * 目标 lane1 前车：pos=130 ⇒ `leaderGap = 30 − 5 = 25`
    ///
    /// 手算：`p = 0.2·exp(5 − 5) + 0.8·25/10 = 0.2·1 + 2.0 = **2.2**`。
    /// 注意 `p` **没有上界**（`exp(safeDistance − followerSpeed)` 是米减 m/s 的量纲混用，
    /// TD-05 已登记），故本组的值域断言只能是 `p ≥ LC_PROB_FLOOR(0.5)`，不能断言 `p ≤ 1`。
    #[test]
    fn lc_probability_normal_branch_matches_source_closed_form() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 115.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 130.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 5.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!((p - 2.2).abs() < 1e-12, "p={p}，手算 0.2·e⁰ + 0.8·25/10 = 2.2");
        assert!(p >= LC_PROB_FLOOR, "有前车时概率不得低于下限 {LC_PROB_FLOOR}：{p}");
    }

    /// `gap2pred ≈ 0`（车头顶车尾）**不得除零**：走「只用速度项」分支，结果有限且等于手算值。
    ///
    /// 源码此处是 `f·leaderGap/gap2pred` 的 0 分母（AGENTS.md §4.3 Falsify 已列的坑）。
    /// 本实现在 `|gap2pred| < 1e-9` 时跳过除法（见 `lane_change_probability_source`）。
    ///
    /// 布置：ego lane2 pos=100、前车 lane2 pos=105 ⇒ `gap2pred = 5 − 5 = 0`；
    /// 目标 lane1 后车 pos=90 且**速度 0** ⇒ `safeDistance = 5`、`followerSpeed = 0`。
    /// 手算（跳过除法）：`p = 0.2·exp(5 − 0) = 0.2·148.413159 = **29.6826318**`。
    /// 若除零，`0.8·leaderGap/0` 会让结果变成 `inf` 或 `NaN`（`inf + (−inf)`），断言立即失败。
    #[test]
    fn lc_probability_with_zero_gap2pred_skips_division_and_stays_finite() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 105.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 200.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 0.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!(!p.is_nan(), "gap2pred = 0 不得产出 NaN");
        assert!(p.is_finite(), "gap2pred = 0 不得产出 inf（除零未兜住）：{p}");
        assert!(
            (p - 0.2 * 5.0_f64.exp()).abs() < 1e-9,
            "p={p}，手算 0.2·e⁵ = 29.6826318（只保留速度项，不含 leaderGap/gap2pred 项）"
        );
    }

    /// `exp` 溢出（`safeDistance − followerSpeed` 极大）**不产生 NaN**，且概率闸门的判定仍然良定义。
    ///
    /// **口径诚实说明**：本实现**不**给概率设上界（源码逐字复刻，TD-05），所以溢出时 `p = +inf`，
    /// 不是「被夹到 1.0」。这与「不得 inf/NaN 泄漏」的字面要求有出入，但**消费者是**
    /// `if lcg(&mut rng) > prob { return }`（`lcg` 值域 `[0, 1)`），`x > inf` 恒假 ⇒ 行为等价于
    /// 「概率 1、必然换道」，判定链上没有 NaN 传播。故此处锁的是**行为口径**：
    /// `p ≥ 1`（闸门必放行）且 `!p.is_nan()`，而不是「p 有限」。
    ///
    /// 布置：ego 在 1000 m 路段的 pos=900、本车道前车 pos=915（`gap2pred = 10`）；
    /// 目标 lane1 空 ⇒ 无后车 ⇒ `safeDistance = v.pos = 900`、`followerSpeed = 1`，
    /// `leaderGap = 1000 − 900 = 100`。手算：`exp(900 − 1) = exp(899) = +inf`（> e⁷⁰⁹ 上溢），
    /// `p = inf + 0.8·10 = **+inf**`。
    ///
    /// 同一条测试顺带锁定「本车道无前车 ⇒ 返回 0.0」这条**低于下限**的分支
    /// （值域断言必须分分支，否则会得出「概率恒 ≥ 0.5」的错误结论）。
    #[test]
    fn lc_probability_exp_overflow_saturates_without_nan() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 900.0);
        put_car(&mut sim, "lead", 1, 2, 915.0);

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        assert!(!p.is_nan(), "exp 溢出不得产出 NaN");
        assert!(p >= 1.0, "溢出后概率应饱和到「必然换道」（p ≥ 1）：{p}");
        // 概率闸门（`lc_probability_gate` 的比较式）必须仍然良定义：任何 [0,1) 的随机数都不过限
        let mut rng = 0x5DEE_CE66_D0F1_1234u64;
        for _ in 0..64 {
            let draw = lcg(&mut rng);
            assert!(draw <= p, "p 饱和后概率闸门必须恒放行（draw={draw} 必须 ≤ p={p}）");
        }

        // 反例分支：本车道无前车 ⇒ 源码 `getPredVehicle() == null` 直接 return 0.0（低于下限）
        let mut alone = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut alone, "ego", 1, 2, 900.0);
        let ego2 = alone.vehicles["ego"].clone();
        let road2 = alone.net.roads[&1].clone();
        let idx2 = alone.build_lane_index();
        assert_eq!(
            alone.lane_change_probability_source(&ego2, &road2, 1, &idx2),
            0.0,
            "无前车分支必须返回 0.0（此分支不受 LC_PROB_FLOOR 抬升）"
        );
    }

    /// 概率**下限夹紧**：`p < 0.5` 时必须被 `max(LC_PROB_FLOOR, p)` 抬到 0.5。
    ///
    /// 这条补的是「值域下界」的证伪能力：上面三条测试的 `p` 都远大于 0.5（或走的是不做夹紧的
    /// 无前车分支），去掉 `p.max(LC_PROB_FLOOR)` 它们全会保持绿色 ⇒ 下限口径无测试锁定。
    ///
    /// 布置：ego lane2 pos=100、前车 lane2 pos=115（`gap2pred = 10`）；
    /// 目标 lane1 后车 pos=90、**速度 10**（`safeDistance = 5`、`followerSpeed = 10`）；
    /// 目标 lane1 前车 pos=105（`leaderGap = 0`）。
    /// 手算闭式解：`p_raw = 0.2·exp(5 − 10) + 0.8·0/10 = 0.2·e⁻⁵ = 0.00134759 < 0.5`
    /// ⇒ 夹紧后返回 **0.5**（源码 `return max(0.5, p)`）。
    #[test]
    fn lc_probability_floor_clamps_small_probability_to_half() {
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "ego", 1, 2, 100.0);
        put_car(&mut sim, "lead", 1, 2, 115.0);
        put_car(&mut sim, "fol", 1, 1, 90.0);
        put_car(&mut sim, "tlead", 1, 1, 105.0);
        sim.vehicles.get_mut("fol").unwrap().speed = 10.0;

        let ego = sim.vehicles["ego"].clone();
        let road = sim.net.roads[&1].clone();
        let index = sim.build_lane_index();
        let p = sim.lane_change_probability_source(&ego, &road, 1, &index);

        let raw = 0.2 * (5.0_f64 - 10.0).exp();
        assert!((raw - 0.0013475894).abs() < 1e-9, "闭式解原始值应约 0.00135：{raw}");
        assert_eq!(p, LC_PROB_FLOOR, "p_raw 远小于下限时必须夹到 {LC_PROB_FLOOR}，实得 {p}");
    }

    /// **TD-160**：目标车道安全间距的 maxDecel 取源必须与源码 `LC2013ModelImpl.java` 一致。
    ///
    /// 源码三支的「减速主体」（`isSafeForTargetLane`）：
    /// - leader-only（`:671`）：ego 的 `maxDecel`；
    /// - follower-only（`:666`）：目标车道后车的 `maxDecel`；
    /// - both（`:677` / `:680`）：leader 检查用 ego、follower 检查用后车。
    ///
    /// 判定式 `gap >= max(braker.speed − braker.maxDecel·dt − ahead.speed, 10)`（`dt=0.1`），
    /// 因此用两组「正确主体 / 错误主体」decel 夹逼（速度 25/5 ⇒ 阈值 19.1 vs 19.9，gap 取 19.5）
    /// 就能让取错主体的实现翻转判定；每个分支都配反转对照，确保不是碰巧通过。
    #[test]
    fn is_safe_for_target_uses_source_max_decel_owner_per_branch() {
        let place = |sim: &mut Simulator, id: &str, lane: i32, pos: f64, speed: f64, decel: f64| {
            put_car(sim, id, 1, lane, pos);
            let v = sim.vehicles.get_mut(id).expect("车在网");
            v.speed = speed;
            v.last_speed = speed;
            v.params.max_decel = decel;
        };
        // 车长均为默认 5 m ⇒ 车心距 24.5 m 对应净 gap = 19.5 m。
        // 25 − 9.0×0.1 − 5 = 19.1 ≤ 19.5（正确主体 decel=9 ⇒ 安全）；
        // 25 − 1.0×0.1 − 5 = 19.9 > 19.5（错误主体 decel=1 ⇒ 不安全）。
        let decide = |sim: &mut Simulator,
                      ego_speed: f64,
                      ego_decel: f64,
                      leader: Option<(f64, f64, f64)>,
                      follower: Option<(f64, f64, f64)>|
         -> bool {
            sim.vehicles.clear();
            place(sim, "ego", 2, 100.0, ego_speed, ego_decel);
            if let Some((pos, speed, decel)) = leader {
                place(sim, "leader", 1, pos, speed, decel);
            }
            if let Some((pos, speed, decel)) = follower {
                place(sim, "follower", 1, pos, speed, decel);
            }
            let ego = sim.vehicles["ego"].clone();
            let index = sim.build_lane_index();
            let direct = sim.is_safe_for_target(&ego, 1, 1, &index);
            let gate = sim.is_safe_to_change(&ego, 1, 1, &index);
            assert_eq!(gate, direct, "两个入口必须同判（本车道无前车，前置条件恒满足）");
            direct
        };

        let mut sim = Simulator::new(three_lane_net(), 0.1);

        // ---- leader-only：用 ego 的 maxDecel ----
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 1.0)), None),
            "leader-only 应使用 ego maxDecel=9.0（阈值 19.1 ≤ gap 19.5）；误用 leader 的 1.0 会判不安全"
        );
        assert!(
            !decide(&mut sim, 25.0, 1.0, Some((124.5, 5.0, 9.0)), None),
            "leader-only 对照：ego maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全，不能误用 leader 的 9.0"
        );

        // ---- follower-only：用后车的 maxDecel ----
        assert!(
            decide(&mut sim, 5.0, 1.0, None, Some((75.5, 25.0, 9.0))),
            "follower-only 应使用后车 maxDecel=9.0（阈值 19.1 ≤ gap 19.5）；误用 ego 的 1.0 会判不安全"
        );
        assert!(
            !decide(&mut sim, 5.0, 9.0, None, Some((75.5, 25.0, 1.0))),
            "follower-only 对照：后车 maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全，不能误用 ego 的 9.0"
        );

        // ---- both：leader 检查用 ego，follower 检查用后车 ----
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 1.0)), Some((20.0, 5.0, 9.0))),
            "both：leader 检查应使用 ego maxDecel=9.0（阈值 19.1 ≤ 19.5），follower 检查安全"
        );
        assert!(
            !decide(&mut sim, 25.0, 1.0, Some((124.5, 5.0, 9.0)), Some((20.0, 5.0, 9.0))),
            "both 对照：leader 检查用 ego maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全"
        );
        // both 的 follower 检查独立翻转：leader 放远（恒安全），follower gap 19.5。
        assert!(
            decide(&mut sim, 5.0, 9.0, Some((250.0, 5.0, 1.0)), Some((75.5, 25.0, 9.0))),
            "both：follower 检查应使用后车 maxDecel=9.0（阈值 19.1 ≤ 19.5）"
        );
        assert!(
            !decide(&mut sim, 5.0, 9.0, Some((250.0, 5.0, 1.0)), Some((75.5, 25.0, 1.0))),
            "both 对照：follower maxDecel=1.0（阈值 19.9 > 19.5）必须判不安全"
        );

        // 默认车型（maxDecel=9.0 全车）保持安全：同 gap 19.5 ⇒ 阈值 19.1。
        assert!(
            decide(&mut sim, 25.0, 9.0, Some((124.5, 5.0, 9.0)), Some((20.0, 5.0, 9.0))),
            "默认路网全车型 maxDecel=9.0 时，gap 19.5 必须安全（默认路径不变的局部证据）"
        );
    }

    /// 连接器进度会计：`pos` 存的是「到下游路段起点的**负**里程」，故 `进度 = pos + len`，
    /// 并夹到 `[0, len]`（`conn_progress`，`CODE_WIKI.md` §3 第 10 条 / `AGENTS.md` §3.4）。
    ///
    /// 本测试用**真实连接器长度 30.29 m**（本路网 3→4 的连接器，见 `zipper_constraints` 注释）
    /// 与整数 30 m 两个长度，逐点核对换算关系（每个期望值都是 `pos + len` 的直接推算）：
    ///
    /// | pos | len | 语义 | 期望进度 |
    /// |---|---|---|---|
    /// | −30.29 | 30.29 | 刚进连接器（进度 0） | 0 |
    /// | −15 | 30 | 走到一半 | 15 |
    /// | 0 | 30 | 已到末端（进度满） | 30 |
    /// | −35.29 | 30.29 | 越界 5 m（夹到 0） | 0 |
    /// | 5 | 30 | 正 pos 在连接器相位无意义，必须夹到 len | 30 |
    #[test]
    fn conn_progress_maps_negative_position_to_clamped_progress() {
        let len = 30.29_f64;
        assert_eq!(Simulator::conn_progress(-len, len), 0.0, "pos = −len ⇒ 进度 0（刚进连接器）");
        assert_eq!(Simulator::conn_progress(0.0, len), len, "pos = 0 ⇒ 进度 len（已驶出）");
        assert_eq!(Simulator::conn_progress(-15.0, 30.0), 15.0, "中点：−15 + 30 = 15");
        assert_eq!(
            Simulator::conn_progress(-len - 5.0, len),
            0.0,
            "pos = −len − 5（越界 5 m）必须夹到 0，不得为负"
        );
        assert_eq!(Simulator::conn_progress(5.0, 30.0), 30.0, "正 pos 必须夹到 len");
        // 退化长度：零长连接器不得除零/NaN（clamp(0, 0)）
        assert_eq!(Simulator::conn_progress(0.0, 0.0), 0.0);
    }

    /// 畸形连接器长度不得让进程 panic（期末四轴 C2 的回归锁）。
    ///
    /// `f64::clamp` 的 std 前置条件是 `min <= max` 且两者均非 NaN，**违反即 panic**
    /// （`panicked at f64.rs: min > max, or either was NaN`）。而 `network.rs` 的 connector
    /// 分支只校验 `from_edge > 0`，**不校验 `length` 的符号/有限性** ⇒ 畸形路网（实测
    /// `length="-5"`）+ `addVehicleXY` 落走廊 + 一步 ⇒ 整个 socket 服务进程退出 101。
    ///
    /// 上面那条测试只覆盖了 `len == 0`（恰好是 `min == max` 的安全点），所以挡不住这个洞——
    /// 这就是本测试单独存在的原因。畸形输入的下限是「不能杀死服务」，不是「算得对」。
    #[test]
    fn conn_progress_survives_malformed_connector_length() {
        for bad in [-5.0_f64, -0.001, -1e9, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            // 不得 panic（本测试通过即证）；返回值只需有限且非负。
            let got = Simulator::conn_progress(-1.0, bad);
            assert!(
                got.is_finite() && got >= 0.0,
                "畸形 len={bad} 下 conn_progress 必须给有限非负值，实际 {got}"
            );
        }
    }

    /// 往返闭合：`进度 → pos = 进度 − len → 进度` 必须回到原值（这是 `pos = 进度 − len`
    /// 这条表示法唯一的正确性要求；生产里进/出连接器正是这两步，见 `conn_progress` 的两个调用点）。
    #[test]
    fn conn_progress_round_trips_within_connector() {
        for len in [30.0_f64, 30.29, 5.0, 0.5] {
            for frac in [0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                let progress = frac * len;
                let pos = progress - len; // 生产写回：`veh.pos = new_progress - conn.len`
                let back = Simulator::conn_progress(pos, len);
                assert!(
                    (back - progress).abs() < 1e-9,
                    "len={len} 进度 {progress} 往返后变成 {back}（pos={pos}）"
                );
            }
        }
    }

    /// `zipper_constraints` **按「到合流点剩余距离」升序排队**：距合流点近的车是前车（pred），
    /// 远的车拿到一条约束 `(gap, pred.speed, pred.maxDecel)`。
    ///
    /// 距离口径（`VehicleFollower.zipperMergeVehicles`，见函数注释）：进口车
    /// `s = (路段长 − pos) + 连接器长`，作用区为 `s ≤ 30`（或到路段末端 ≤ 30 的标定进口区）。
    ///
    /// 布置（路段长 300、连接器长 10、默认车长 5）：
    /// * `ahead`  pos=295 ⇒ `s = 5 + 10 = 15`
    /// * `behind` pos=275 ⇒ `s = 25 + 10 = 35`（`s > 30`，但到路段末端 25 ≤ 30 进标定进口区）
    /// * `far`    pos=250 ⇒ `s = 60`，到路段末端 50 > 30 ⇒ **不进队**
    ///
    /// 手算约束：`gap = s_behind − s_ahead − 半车长之和 − zip_extra_gap = 20 − 5 − 5 = **10**`
    /// （`zip_extra_gap` 默认 5 m；断言用字段而非常量，避免 `LS_ZIP_GAP` 环境变量造成假红）。
    /// 若排序方向反转，`s_behind − s_ahead` 会变成 −20 ⇒ gap = −25，断言立即失败。
    #[test]
    fn zipper_constraints_order_by_remaining_distance_to_merge_point() {
        let mut sim = Simulator::new(zipper_net(), 0.1);
        put_car(&mut sim, "ahead", 1, 1, 295.0);
        put_car(&mut sim, "behind", 1, 1, 275.0);
        put_car(&mut sim, "far", 1, 1, 250.0);
        for id in ["ahead", "behind", "far"] {
            route_to_3(&mut sim, id);
        }

        let out = sim.zipper_constraints();
        assert_eq!(out.len(), 1, "只有 behind 应拿到约束（ahead 是队首、far 在作用区外）：{out:?}");
        let (gap, speed, decel) = out["behind"];
        let expected_gap = 20.0 - 0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
        assert!((gap - expected_gap).abs() < 1e-9, "gap={gap}，手算 s差20 − 半车长5 − zip_extra={}", sim.cfg.zip_extra_gap);
        assert_eq!(speed, 20.0, "前车速度取 pred 的（put_car 默认 20）");
        assert!((decel - 9.0).abs() < 1e-12, "前车 maxDecel 取 pred 的（默认车型 9.0）：{decel}");
        assert!(!out.contains_key("ahead"), "队首车不应有约束");
        assert!(!out.contains_key("far"), "作用区外的车不得进队");
    }

    /// 同距离时的**稳定序**：不得依赖 `HashMap` 迭代顺序（本项目 `vehicles` 是 `HashMap`，
    /// 迭代序逐进程随机），必须由显式的 id 二级键决定。
    ///
    /// 布置：`alpha`（edge1 lane1 pos=290）与 `beta`（edge2 lane1 pos=290）到合流点距离都是
    /// `10 + 10 = 20`，完全相同。手算：id 升序 ⇒ `alpha` 是 pred、`beta` 拿约束，
    /// `gap = 0 − 5 − zip_extra_gap = **−10**`（默认 extra 5）。
    ///
    /// 反复构造 32 个**新** `Simulator`（每个都是新 HashMap ⇒ 新迭代序）：若二级键丢失，
    /// 排序会随迭代序在两台车之间随机翻转，单次通过概率约 1/2，32 次全过的概率 ≈ 2⁻³²。
    #[test]
    fn zipper_constraints_tie_breaks_by_id_not_hashmap_order() {
        for round in 0..32 {
            let mut sim = Simulator::new(zipper_net(), 0.1);
            put_car(&mut sim, "alpha", 1, 1, 290.0);
            put_car(&mut sim, "beta", 2, 1, 290.0);
            route_to_3(&mut sim, "alpha");
            route_to_3(&mut sim, "beta");

            let out = sim.zipper_constraints();
            assert_eq!(out.len(), 1, "round {round}：两车等距，只有后者拿约束：{out:?}");
            let (gap, ..) = out["beta"];
            let expected = -0.5 * (5.0 + 5.0) - sim.cfg.zip_extra_gap;
            assert!(
                (gap - expected).abs() < 1e-9,
                "round {round}：等距时 id 小者（alpha）必须是 pred ⇒ beta 的 gap = {expected}，实得 {gap}"
            );
        }
    }

    // ============ T-50B：合流硬钳的帧数上限（`LS_ZIP_RELEASE_FRAMES`，默认关） ============
    //
    // 场景构造（两车都写死，手算写在注释里，**不用实现表达式重算期望值**）：
    // `zipper_net` 的 edge1/edge2 各 300 m、连接器各 10 m ⇒ 两车同 `pos = 290` 时到合流点的
    // 剩余距离 `s = (300 − 290) + 10 = 20`，**等距** ⇒ 由 id 升序决定 pred（见既有
    // `zipper_constraints_tie_breaks_by_id_not_hashmap_order`）。于是让伙伴叫 `alpha`、
    // 本车叫 `beta` ⇒ **beta 拿约束**，`gap = 20 − 20 − 半车长之和(2.5+2.5) − zip_extra_gap(5) = −10`。
    //
    // `gap = −10` ⇒ `gap_brake = −10 + brake_gap − (min_gap 2.5 + min_gap_extra 5) < 0`
    // ⇒ Krauss 安全速度 = **0**（源码 `maximumSafeStopSpeed` 的 `g < 0 ⇒ 0`）。
    // `beta` 的链上当前速度 `cur` = 自由流从静止起步一步 = `max_accel(7.0) × dt(0.1) = **0.7**`
    //（`VehicleType::default` 的 XML 值 7.0，`network.rs`）。
    // ⇒ 无释放时末速 = `min(0.7, 0) = 0`；释放后末速 = `min(0.7, 伙伴速度)`。

    // ============ T-203：相位时钟接入（S2 纯逻辑 seam + 既有 step() seam） ============
    //
    // 期望值一律来自 `IntesectionControl.phaseChange` 的源码顺序（「先判等再自增」），
    // 手算写在每个测试注释里；不用实现表达式重算期望值。
    // 在线实测对照：`duration=20` ⇒ 翻转落在 t=21.0 s；`duration=5` ⇒ 间隔 5 s
    //（`.scratch/m2-signals/evidence/probe-signals2.json` 的 a_flips_duration20 / b_flips_duration5）。

    /// 合成路网：单节点 + 两相位 + 一个带灯位的 `<connector>`（1→2）。
    ///
    /// `durations` 是两相位的 `phaseDuration`（单位 = 仿真秒），`states` 是逐字符灯色串。
    /// 刻意不用真实路网：翻转时机与环回位置必须由这里显式给定的 `duration`/`state` 推出，
    /// 才能证伪「拿步数当时钟」这类实现。
    fn signal_net(durations: (i32, i32), states: (&str, &str)) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 200.0, 1));
        net.roads.insert(2, straight_road_t102(2, 200.0, 1));
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 1,
            kind: ConnKind::Connection,
        });
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.0.to_string(),
                next_phase: 2,
                duration: durations.0,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: states.1.to_string(),
                next_phase: 1,
                duration: durations.1,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2];
        net
    }

    /// G7 主断言：`phaseDuration` 的单位是**仿真秒**，翻转落点由 `phaseChange` 的
    /// 「先判等再自增」顺序决定 ⇒ `duration=20` 时**第 21 次整秒 tick** 才换相位。
    ///
    /// 手算（phaseTime[1]=20、cycleTime=40、nowCycleTime 从 0 起）：
    /// tick1 判 `20 == 0` 否 ⇒ nowCycleTime=1；…；tick20 判 `20 == 19` 否 ⇒ =20；
    /// tick21 判 `20 == 20` 是 ⇒ 换到相位 2。
    /// dt=0.1 ⇒ 每 10 步 1 次整秒 tick（`step()` 的 whole_second 分支）。
    #[test]
    fn phase_flips_on_21st_whole_second_tick() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        assert_eq!(sim.signals.intersection(1).expect("交叉口 1").now_phase(), 1, "起步相位");

        for _ in 0..200 {
            sim.step();
        }
        assert_eq!(sim.time, 20.0, "200 步 × dt=0.1 = 20 个整秒");
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase(),
            1,
            "20 次整秒 tick 后仍必须是相位 1：第 21 次才翻转（反例：断言 == 2 必红）"
        );

        for _ in 0..10 {
            sim.step();
        }
        assert_eq!(sim.time, 21.0, "再 10 步 = 第 21 次整秒 tick");
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase(),
            2,
            "第 21 次整秒 tick 必须翻转（时长单位 = 仿真秒）"
        );
    }

    /// 验收 1：`Simulator::new` 后信号表非空，且交叉口 id 集合 == 路网里带配时的节点集合。
    ///
    /// 用两个节点、只给节点 1 配时：若实现「按 signalTiming 建表」而非「按 nodes 建表」，
    /// 节点 2 就会缺席，键集会退化成 `[1]`。
    #[test]
    fn new_simulator_builds_signal_table() {
        let mut net = signal_net((20, 20), ("GGG", "GGG"));
        net.nodes.insert(2, crate::network::Node { num: 2, tl: 0, node_type: "priority".into() });
        let sim = Simulator::new(net, 0.1);

        let ids: Vec<i32> = sim.signals.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2], "节点集合 = 全部 num>0 的 <node>（与 tl 无关）");
        let inter = sim.signals.intersection(1).expect("节点 1 有配时");
        assert_eq!(inter.phases_in_order().count(), 2);
        assert_eq!(inter.cycle_time(), 40, "phaseTime 累计 = 20 + 20");
        assert!(!sim.signals.intersection(2).expect("节点 2 在表内").has_phases(),
                "节点 2 无 <signalTiming> ⇒ 空相位（存在但不门控）");
        assert!(sim.signals.warnings().is_empty(), "本构型合法：{:?}", sim.signals.warnings());
    }

    /// 验收 3：环回到 `cycle_time` 后 `now_cycle_time` 归 **1**（原版 `setNowCycleTime(1)`，不是 0
    /// 也不是 `cycle_time+1`），`now_phase` 回到起始相位。
    ///
    /// 手算（duration 20/20 ⇒ phaseTime{1:20, 2:40}、cycleTime=40）：
    /// tick21 换到相位 2 且 nowCycleTime = 21；tick40 → 判 `40 == 39` 否 ⇒ =40；
    /// tick41 → 判 `40 == 40` 是 ⇒ 换回相位 1，且 `cycle_time <= 40` ⇒ 归 **1**。
    /// 故第 41 次整秒 tick（= 410 步）后必须看到 `now_phase == 1 && now_cycle_time == 1`。
    #[test]
    fn phase_cycle_wraps_at_cycle_time() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        for _ in 0..410 {
            sim.step();
        }
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!(sim.time, 41.0);
        assert_eq!(inter.now_phase(), 1, "第 41 次 tick 环回到起始相位");
        assert_eq!(inter.now_cycle_time(), 1, "环点归 1（不是 0、不是 41）");

        // 反例守卫：第 40 次 tick 时应恰好停在环尾（now_cycle_time == cycle_time），相位仍是 2
        let mut sim40 = Simulator::new(signal_net((20, 20), ("GGG", "RRR")), 0.1);
        for _ in 0..400 {
            sim40.step();
        }
        let inter40 = sim40.signals.intersection(1).expect("交叉口 1");
        assert_eq!(inter40.now_phase(), 2, "第 40 次 tick 尚未环回");
        assert_eq!(inter40.now_cycle_time(), 40, "第 40 次 tick 恰好等于 cycle_time");
    }

    /// 验收 4：`duration` 的单位是**仿真秒**（不是步数）：两相位都设 5 ⇒ 稳定后相邻两次翻转
    /// 相隔恰好 5 次整秒 tick（在线实测对照 t=29.0 → 34.0 的 5 s 间隔）。
    ///
    /// 手算（phaseTime{1:5, 2:10}、cycleTime=10、nowCycleTime 从 0 起）：首次翻转在 tick 6
    /// （判 `5 == 5`），之后每次翻转间隔 5。
    #[test]
    fn duration_unit_is_sim_seconds_not_steps() {
        let mut sim = Simulator::new(signal_net((5, 5), ("GGG", "RRR")), 0.1);
        let mut flips: Vec<f64> = Vec::new();
        let mut last = sim.signals.intersection(1).expect("交叉口 1").now_phase();
        for _ in 0..400 {
            sim.step();
            let now = sim.signals.intersection(1).expect("交叉口 1").now_phase();
            if now != last {
                flips.push(sim.time);
                last = now;
            }
        }
        assert!(flips.len() >= 4, "400 步 = 40 个整秒应翻转多次：{flips:?}");
        let first = flips[0];
        assert_eq!(first, 6.0, "首次翻转 = duration + 1 拍（原版「先判等再自增」）：{flips:?}");
        for w in flips.windows(2) {
            assert_eq!(w[1] - w[0], 5.0, "稳定后翻转间隔必须是 5 仿真秒：{flips:?}");
        }
    }

    /// 验收 5（G8 前半）：`reset()` **整表重建** ⇒ 时钟回到 XML 构型，连调两次状态一致不 panic。
    ///
    /// 这里只用「跑仿真」把时钟推到非初值（`now_phase=2`、`now_cycle_time≠0`）——
    /// **不改** `phases[i].duration`：那类改动只能由 T-207/T-208 的写入命令产生，本票没有
    /// 写入 seam，而裁决 A-1 明令不新增 `&mut Intersection` 访问器（公开面保持最小）。
    /// 「重建而非逐字段复位」的判据在 `signal.rs::tests::rebuild_from_net_matches_xml_config`
    /// 一条独立证明（`build` 从 `&Network` 重算，天然丢弃任何表内改动）。
    #[test]
    fn reset_rebuilds_signal_table() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "GGG")), 0.1);
        for _ in 0..210 {
            sim.step();
        }
        let moved = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!((moved.now_phase(), moved.now_cycle_time()), (2, 21), "先跑出非初值");

        sim.reset();
        {
            let inter = sim.signals.intersection(1).expect("交叉口 1");
            assert_eq!(inter.now_phase(), 1, "回 min(phases)");
            assert_eq!(inter.now_cycle_time(), 0, "时钟归零");
            assert_eq!(inter.cycle_time(), 40, "环总时长回 XML 构型");
            assert_eq!(inter.phase(1).expect("相位 1 在表内").duration, 20, "相位时长回 XML 构型");
            assert_eq!(inter.phase(2).expect("相位 2 在表内").duration, 20);
        }
        sim.reset();
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert_eq!((inter.now_phase(), inter.now_cycle_time(), inter.cycle_time()), (1, 0, 40),
                   "连续两次 reset 状态一致且不 panic");
    }

    /// 验收 6：本路网构型（两相位全 `GGG`）跑满 100 次整秒 tick，`light_of` 恒 `Green`——
    /// 「全绿 ⇒ 门控恒惰性」的结构前提。
    ///
    /// 期望值不来自实现：`state` 串是字面量 `"GGG"`，`link_index = 1` ⇒ 第一个字符 `'G'`。
    #[test]
    fn phase_change_is_inert_on_default_network() {
        let mut sim = Simulator::new(signal_net((20, 20), ("GGG", "GGG")), 0.1);
        let hop = Connector { link_index: 1, ..sim.net.connectors[0].clone() };
        let before = sim.signals.light_of(&hop);
        assert_eq!(before, Some(crate::signal::Light::Green), "初值全绿");

        for _ in 0..1000 {
            sim.step();
        }
        assert_eq!(sim.time, 100.0, "100 次整秒 tick");
        assert_eq!(
            sim.signals.light_of(&hop),
            Some(crate::signal::Light::Green),
            "全绿相位下 100 次 tick 后仍恒绿"
        );
        let inter = sim.signals.intersection(1).expect("交叉口 1");
        assert!(inter.now_lights().all(|(_, l)| l == crate::signal::Light::Green),
                "now_lights 与初值逐元素相同：{:?}", inter.now_lights().collect::<Vec<_>>());
    }

    // ================== T-209：信号门控（红/黄停线，G6） ==================
    //
    // 期望值来源：`VehicleDto.findStopLine` 的源码字面（停线 = 车道长 − 车长/2 − 3.0）
    // 与原版在线实测（`.scratch/m2-signals/evidence/probe-signals2.json` 的
    // `c_result.max_pos_edge1_5 = 203.7325`、`crossings_into_edge2 = 0`）。
    //
    // **停车线基准不得硬编码 `203.7325`**：该值对应隐含车道长 209.232535（`<route geom>`
    // 的**几何折线长度**）。TD-38 起本实现 `Road.length` 也取几何折线长 ⇒ 停车点
    // = `209.232535 − 2.5 − 3.0 = 203.732535`，与原版实测 203.7325 一致（差 3.5e-8）。
    // 历史差值 0.00746（旧口径下 `Road.length` 取 XML **属性** `length="209.24"`）已随
    // TD-38 修正；**那个差值来源是长度口径不同，不是门控公式有 bug**。
    // 故本组断言仍一律写成「该车道的 `road.length − 车长/2 − 3.0`」+ `< 0.01` 容差。

    /// 门控合成路网：1 节点 2 相位 + 一条进口路 + 一条出口路 + 一个带灯位的连接器。
    ///
    /// 与 [`signal_net`] 的差别：本函数显式给出**进口路段长度**与**两相位时长**，
    /// 因为门控断言的期望值要由 `lane_len` 手算，不能从实现里读回来。
    ///
    /// `durations` 是两相位的 `phaseDuration`（仿真秒）；`states` 是逐字符灯色串。
    fn gating_net(lane_len: f64, durations: (i32, i32), states: (&str, &str)) -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, lane_len, 1));
        net.roads.insert(2, straight_road_t102(2, 200.0, 1));
        net.nodes.insert(1, crate::network::Node { num: 1, tl: 1, node_type: "priority".into() });
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 1,
            kind: ConnKind::Connection,
        });
        net.signal_phases = vec![
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 1,
                phase_name: "东西".to_string(),
                phase_state: states.0.to_string(),
                next_phase: 2,
                duration: durations.0,
                offset: 0,
            },
            crate::network::SignalPhase {
                node_id: 1,
                phase_no: 2,
                phase_name: "南北".to_string(),
                phase_state: states.1.to_string(),
                next_phase: 1,
                duration: durations.1,
                offset: 0,
            },
        ];
        net.edge_order = vec![1, 2];
        net
    }

    /// 该车道的**停车线位置**（本实现口径）：`车道长 − 车长/2 − 3.0`。
    ///
    /// 独立于实现算出来（从 `Road.length` 与车型 `length` 手算），不用
    /// `signal_stop_gap` 反推 —— 否则断言会与被测公式同源（恒真测试）。
    fn stop_line_pos(net: &Network, sim: &Simulator, edge: i32, id: &str) -> f64 {
        let lane_len = net.roads.get(&edge).expect("路段在网").length;
        let veh_len = sim.vehicles.get(id).expect("车在网").params.length;
        lane_len - 0.5 * veh_len - 3.0
    }

    /// 建一个「单车道被红灯挡在停线前」的门控场景，返回 (sim, 车 id)。
    ///
    /// 车直接摆在下游：`pos` 选在离停线 80 m 处，`speed` 取车型 `max_speed` 的一半——
    /// 这样 100 步（10 s）内必然完成「减速 → 停在停线」的全过程（数值预算见
    /// `gating_stops_at_len_minus_5_5_when_red` 的注释），而不会还没停住就到期。
    fn red_light_scene(lane_len: f64) -> (Simulator, String) {
        let mut sim = Simulator::new(gating_net(lane_len, (20, 20), ("RRR", "GGG")), 0.1);
        let start = lane_len - 5.5 - 80.0;
        put_car(&mut sim, "lead", 1, 1, start);
        // put_car 默认 20 m/s；给个「已经跑起来」的速度，让减速过程真实发生
        sim.vehicles.get_mut("lead").expect("车在网").speed = 15.0;
        sim.vehicles.get_mut("lead").expect("车在网").last_speed = 15.0;
        // 路径必须指向下一路段，否则 `next_conn` 取不到连接器 ⇒ 不门控
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        (sim, "lead".to_string())
    }

    /// **G6 主断言**（票面验收 1）：红灯下该车道所有停车样本都停在
    /// `车道长 − 车长/2 − 3.0` 上（容差 0.01）。
    ///
    /// 手算（`lane_len = 150`、车长 5.0、dt 0.1、maxDecel 9.0）：
    /// 停线 = `150 − 2.5 − 3.0 = 144.5`；起点 `150 − 5.5 − 80 = 64.5`，初速 15 m/s。
    /// 以 9 m/s² 减速 15 m/s 需 ≈ 12.5 m 制动距离，远小于 80 m ⇒ 100 步内必然停住。
    ///
    /// **反例守卫**：若停线公式漏掉 `− 3.0`（写成 `车道长 − 车长/2`），停车点是 147.5，
    /// 差 3.0 ≫ 0.01 ⇒ 本条必红；漏掉 `− 车长/2` 同理差 2.5。
    #[test]
    fn gating_stops_at_len_minus_5_5_when_red() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        let stop = stop_line_pos(&sim.net, &sim, 1, &id);
        assert!((stop - (LANE_LEN - 2.5 - 3.0)).abs() < 1e-12, "手算前提：停线 = 144.5");

        let mut stopped = 0usize;
        for _ in 0..100 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车仍在网");
            if v.speed <= 0.0 {
                stopped += 1;
                assert!(
                    (v.pos - stop).abs() < 0.01,
                    "第 {} 步停车位置 {} 偏离停线 {}（差 {}）",
                    stopped, v.pos, stop, (v.pos - stop).abs()
                );
            }
        }
        assert!(stopped > 0, "100 步内必须出现停车样本（否则门控根本没生效）");
        let v = sim.vehicles.get(&id).expect("车仍在网");
        assert!(v.pos < LANE_LEN, "车不得越过路段末端（pos={}）", v.pos);
    }

    /// 票面验收 2：红灯 100 步内**零穿越**到下游边。
    ///
    /// 判据是「下游边车辆数恒 0」而不是「`pos` 没超过停线」——后者在实现直接改写
    /// `pos` 的假场景下也能通过，前者锁的是可观测结果（原版实测
    /// `c_result.crossings_into_edge2 = 0`）。
    #[test]
    fn gating_blocks_crossing_when_red() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        for step in 0..100 {
            sim.step();
            let n_downstream = sim.vehicles.values().filter(|v| v.edge == 2).count();
            assert_eq!(n_downstream, 0, "第 {step} 步出现穿越：下游边有 {n_downstream} 辆车");
            assert!(sim.vehicles.contains_key(&id), "车不得从路网中消失（那是绕过门控）");
        }
    }

    /// 票面验收 3：把该相位改回全绿 ⇒ 同一场景出现穿越。
    ///
    /// **反例**：若实现把门控写成「无条件停车」，本条必红（绿了也不走）。
    /// 与验收 2 成对：只做其中一条，无法区分「门控正确」与「车根本走不动」。
    #[test]
    fn gating_releases_when_green() {
        const LANE_LEN: f64 = 150.0;
        // 同一构型，只把相位 1（当前相位）的灯色改成全绿
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("GGG", "GGG")), 0.1);
        let start = LANE_LEN - 5.5 - 80.0;
        put_car(&mut sim, "lead", 1, 1, start);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.speed = 15.0;
            v.last_speed = 15.0;
            v.route = vec![2];
        }
        let mut crossed = false;
        for _ in 0..100 {
            sim.step();
            if sim.vehicles.values().any(|v| v.edge == 2) {
                crossed = true;
                break;
            }
        }
        assert!(crossed, "全绿相位下车必须能越过停线进入下游边（反例：无条件停车实现）");
    }

    /// 票面验收 4：全绿构型下新分支**零次命中**（`signal_stop_gap` 恒 `None`）。
    ///
    /// 这是 G1 的结构性保证在单测层的镜像：默认路网全绿 ⇒ 门控入口恒假 ⇒ 速度循环
    /// 那一段不执行。**不用 `SimStats` 计数器**：加字段会改 `[stats]` 输出口径
    /// （见 `sim_stats_fields!` 的两条契约），票面允许直接断言。
    #[test]
    fn gating_is_inert_when_all_green() {
        const LANE_LEN: f64 = 150.0;
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("GGG", "GGG")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 20.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        for step in 0..100 {
            let index = sim.build_lane_index();
            let v = sim.vehicles.get("lead").expect("车在网").clone();
            assert_eq!(
                sim.signal_stop_gap(&index, &v), None,
                "第 {step} 步全绿灯却命中了门控（绿色前瞻也必须恒假：剩余 [21,39] ≥ 3）"
            );
            sim.step();
        }
    }

    /// 票面验收 5 + Falsify：连接器上的车、非队首车、无信控连接器 ⇒ 一律 `None`。
    ///
    /// 三条都是「不得停车」的方向 —— 写反了会把车永久钉死，且对默认路网是破 G1 的
    /// 直接原因（`RdConnector` 2→3 无信控，若 `None` 被当红灯，默认轨迹立刻改变）。
    #[test]
    fn gating_skips_connector_vehicles_and_non_leaders() {
        const LANE_LEN: f64 = 150.0;

        // ① 连接器上的车：即使红灯，也不设停线（源码 `:414-441` 只做左转区判定）
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            // 停在连接器里：pos = progress − len（负数），这里 progress = 10、len = 20
            v.conn = Some(Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 20.0 });
            v.pos = 10.0 - 20.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(sim.signal_stop_gap(&index, &v), None, "连接器上的车红/黄不停");

        // ② 非队首：前车在同车道（本边）⇒ 不设停线，靠跟驰自然排队
        let mut sim2 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim2, "ahead", 1, 1, 120.0);
        put_car(&mut sim2, "behind", 1, 1, 100.0);
        for id in ["ahead", "behind"] {
            sim2.vehicles.get_mut(id).expect("车在网").route = vec![2];
        }
        let index2 = sim2.build_lane_index();
        let ahead = sim2.vehicles.get("ahead").expect("车在网").clone();
        let behind = sim2.vehicles.get("behind").expect("车在网").clone();
        assert!(sim2.signal_stop_gap(&index2, &ahead).is_some(), "队首必须设停线");
        assert_eq!(sim2.signal_stop_gap(&index2, &behind), None, "非队首不得设停线");

        // ③ 无信控连接器（`RdConnector`）：`light_of` 返回 `None` ⇒ 不门控
        let mut sim3 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        sim3.net.connectors[0].kind = ConnKind::RdConnector;
        sim3.signals = IntersectionTable::build(&sim3.net);
        put_car(&mut sim3, "lead", 1, 1, 100.0);
        sim3.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        let index3 = sim3.build_lane_index();
        let v3 = sim3.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(
            sim3.signal_stop_gap(&index3, &v3), None,
            "RdConnector 无信控：None 绝不能被当成红灯"
        );

        // ④ 无下一跳（终点边、无连接器）：不门控
        let mut sim4 = Simulator::new(gating_net(LANE_LEN, (20, 20), ("RRR", "RRR")), 0.1);
        put_car(&mut sim4, "lead", 1, 1, 100.0);
        let index4 = sim4.build_lane_index();
        let v4 = sim4.vehicles.get("lead").expect("车在网").clone();
        assert!(v4.route.is_empty(), "前提：无剩余路径");
        assert_eq!(sim4.signal_stop_gap(&index4, &v4), None, "没有下一连接器 ⇒ 不门控");
    }

    /// 票面验收 6（**可失败性核心**）：绿灯 3 s 前瞻只在「本相位剩余 < 3 s」时触发。
    ///
    /// 源码字面（`VehicleDto:313-322`）：
    /// `greenLightTime = phaseTime[nowPhase] − nowCycleTime`，若**下一相位**对同一灯位
    /// 也是绿则 `+= 下一相位 duration`；触发条件 = `greenLightTime < 3`
    /// **且** `speed * greenLightTime < travelPosRe`。
    ///
    /// 构型设计（`durations = (5, 20)`、两相位都绿 ⇒ 前瞻会加上下一相位 20 s）：
    /// * 刚起步（`nowCycleTime = 0`）：`greenLightTime = 5 − 0 + 20 = 25` ⇒ ≥ 3 ⇒ **不触发**；
    /// * 相位 2 的**下一相位是相位 1**（全绿）⇒ 恒 +20，故单相位剩余永远补足到 ≥ 20。
    ///   要让「剩余 < 3」出现，必须让**下一相位对同一灯位不是绿** ⇒ 用 `("GGG", "RRR")`：
    ///   * 相位 1 期间：`next` = 相位 2（红）⇒ 不加 ⇒ `greenLightTime = 5 − nowCycleTime`；
    ///     `nowCycleTime` 走到 3 时剩 2 s < 3 ⇒ **触发**（前提是 `speed*2 < travelPosRe`）。
    ///
    /// 期望值全部手算自上面的公式，不从 `signal_stop_gap` 反推。
    #[test]
    fn green_light_lookahead_only_when_under_3s() {
        const LANE_LEN: f64 = 150.0;
        // 相位 1 = 绿 5 s，相位 2 = 红 20 s ⇒ 相位 1 的下一相位不加时长
        let mut sim = Simulator::new(gating_net(LANE_LEN, (5, 20), ("GGG", "RRR")), 0.1);
        // 车停得很靠后：`travelPosRe = 150 − 10 = 140`，大到足以让 `speed*greenLightTime` 恒小
        put_car(&mut sim, "lead", 1, 1, 10.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            v.speed = 10.0;
        }

        // 起拍：nowCycleTime = 0 ⇒ 剩余 5 s ≥ 3 ⇒ 不触发
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(sim.signals.intersection(1).expect("交叉口 1").now_phase(), 1, "前提：当前相位 1");
        assert_eq!(
            sim.signal_stop_gap(&index, &v), None,
            "绿灯剩余 5 s（≥ 3）⇒ 前瞻不得触发"
        );

        // 推进到 nowCycleTime = 3（tick 3 之后）⇒ 剩余 2 s < 3 ⇒ 触发
        for _ in 0..30 {
            sim.step();
        }
        let now = sim.signals.intersection(1).expect("交叉口 1").now_cycle_time();
        assert_eq!(now, 3, "30 步 = 3 次整秒 tick");
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_phase(), 1,
            "仍在相位 1（5 s 时长，第 6 次 tick 才翻）"
        );
        assert!(
            sim.signal_stop_gap(&index, &v).is_some(),
            "绿灯剩余 2 s（< 3）且 speed*2 < travelPosRe ⇒ 必须触发前瞻"
        );
    }

    /// Falsify：节点无相位配时（无 `<signalTiming>`）时不得 panic 也不门控。
    ///
    /// 构型：节点 1 在 `nodes` 里但**没有**任何 `signal_phases` ⇒ `IntersectionTable::build`
    /// 给它的 `Intersection` 是空相位 ⇒ `now_light` 为空 ⇒ `light_of` 返回 `None`。
    #[test]
    fn gating_survives_node_without_signal_timing() {
        const LANE_LEN: f64 = 150.0;
        let mut net = gating_net(LANE_LEN, (20, 20), ("RRR", "RRR"));
        net.signal_phases.clear();
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        for step in 0..100 {
            // 无配时 ⇒ 不门控 ⇒ 车照常跑完 edge1 进 edge2、再驶出路网。车驶离后无需继续断言：
            // 本测试锁的是「不 panic + 不门控」，不是「车停在某处」。
            let Some(v) = sim.vehicles.get("lead").cloned() else { break };
            let index = sim.build_lane_index();
            assert_eq!(
                sim.signal_stop_gap(&index, &v), None,
                "第 {step} 步：无配时节点 ⇒ 无相位配时 ⇒ 不门控（且不得 panic）"
            );
            sim.step();
        }
    }

    /// Falsify：车位已越过停线（停线间距为负）时不得 panic、不得产生负速度。
    ///
    /// 构造：车 `pos` 摆在停线**之后**（`lane_len − 2.0`，而停线是 `lane_len − 5.5`）。
    /// `maximum_safe_stop_speed` 对 `gap < 0` 返回 0（源码 `g < 0 ⇒ 0`），
    /// 故结果是「立即停住」而不是崩溃或倒退。原版同构（该分支只影响 `nextSpeed`，
    /// 位移仍按 `speed * dt` 向前，故车会继续滑出路段 —— 本实现同）。
    #[test]
    fn gating_with_negative_gap_stops_without_panic() {
        const LANE_LEN: f64 = 150.0;
        let (mut sim, id) = red_light_scene(LANE_LEN);
        {
            let v = sim.vehicles.get_mut(&id).expect("车在网");
            v.pos = LANE_LEN - 2.0; // 已越过停线 3.5 m
            v.speed = 5.0;
            v.last_speed = 5.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get(&id).expect("车在网").clone();
        let gap = sim.signal_stop_gap(&index, &v).expect("红灯仍应设停线");
        assert!(gap < 0.0, "前提：停线间距为负（{gap}）");
        let safe = follow::maximum_safe_stop_speed(sim.dt, gap, v.params.max_decel, sim.dt);
        assert_eq!(safe, 0.0, "负间距 ⇒ 安全停车速度为 0，不是负数也不是 NaN");

        // 真跑几步：不得 panic、速度不得为负
        for _ in 0..10 {
            sim.step();
            let v = sim.vehicles.get(&id).expect("车仍在网");
            assert!(v.speed >= 0.0 && v.speed.is_finite(), "速度必须有限且非负：{}", v.speed);
        }
    }

    /// Falsify：极短车道（停线位置算成负值）不得 panic、不得把车速算成负/NaN。
    ///
    /// 车道长 4 m < 车长 5 m ⇒ 停线 = `4 − 2.5 − 3.0 = −1.5`，任何位置都「已越过停线」。
    /// 这是真实可能出现的脏数据（TD-38 的长度口径问题一旦出现偏差就会放大成这类形态），
    /// 故要求「立刻停住」而不是崩溃。
    #[test]
    fn gating_survives_absurdly_short_lane() {
        let net = gating_net(4.0, (20, 20), ("RRR", "RRR"));
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "lead", 1, 1, 0.0);
        {
            let v = sim.vehicles.get_mut("lead").expect("车在网");
            v.route = vec![2];
            v.speed = 8.0;
        }
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        let gap = sim.signal_stop_gap(&index, &v).expect("红灯仍设停线");
        assert!((gap - (-1.5)).abs() < 1e-12, "手算：4 − 2.5 − 3.0 − 0 = −1.5，实得 {gap}");
        let safe = follow::maximum_safe_stop_speed(sim.dt, gap, v.params.max_decel, sim.dt);
        assert_eq!(safe, 0.0, "负停线间距 ⇒ 0（不得 NaN / 负数）");

        for _ in 0..20 {
            sim.step();
            // 车会滑出这条 4 m 的路段进入连接器/下游，这是原版同构行为；
            // 要求只是「不 panic、速度有限非负」。
            if let Some(v) = sim.vehicles.get("lead") {
                assert!(v.speed.is_finite() && v.speed >= 0.0, "speed={}", v.speed);
            }
        }
    }

    /// 黄灯与红灯同分支（**无绿灯缓冲**）：`Yellow` 也设停线。
    ///
    /// 源码 `:323-329` 与 `:329-352` 两个分支除左转区判定外**条件完全相同**，
    /// 故不能用「红灯特判」实现。
    #[test]
    fn gating_treats_yellow_like_red() {
        const LANE_LEN: f64 = 150.0;
        let mut sim = Simulator::new(gating_net(LANE_LEN, (20, 20), ("YYY", "RRR")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];
        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();

        let gap = sim.signal_stop_gap(&index, &v).expect("黄灯必须与红灯同样设停线");
        let expected = (LANE_LEN - 100.0) - 0.5 * v.params.length - 3.0;
        assert!(
            (gap - expected).abs() < 1e-9,
            "黄灯停线间距 = 车道剩余 − 车长/2 − 3.0 = {expected}，实得 {gap}"
        );
    }

    // ============ T-210：合流组只收录绿灯连接器（共识 §4.3 末段 / §5.3 第 2 处接入点） ============
    //
    // 语义唯一权威：`VehicleFollower.zipperMergeVehicles:96-107`（原版反编译源码）——
    //
    // ```java
    // for (Connection connection : connections) {
    //     if (!Objects.equals(connection.getType(), "Connection")) { zipperMergeConnections.add(connection); continue; }
    //     TrafficLight trafficLight = intersectionDto.getNowConnectionTrafficLight().get(connection.getLinkIndex());
    //     if (trafficLight != TrafficLight.green) continue;      // ← 非绿连接器直接跳过（不收录）
    //     zipperMergeConnections.add(connection);
    // }
    // if (zipperMergeConnections.size() <= 1) continue;          // ← 剔除后组内 ≤1 辆 ⇒ 整段跳过
    // ```
    //
    // 三条由源码字面直接推出的语义（本组测试逐条锁定）：
    // ① 过滤发生在**成组之前**，两处收录点（进口车道候选 / 连接器内车）都要过；
    // ② `!= green` 剔除的是**红与黄**，`RdConnection`（`type != "Connection"`）**无条件收录**；
    // ③ 剔除后组内 ≤1 辆 ⇒ 整段跳过（既有 `windows(2)` 语义，不加特判）。
    //
    // 期望值口径（与既有 zipper 测试同源，不从实现反推）：
    // `s = (路段长 − pos) + 连接器长`；`gap = s_cur − s_pred − 半车长之和 − zip_extra_gap`。

    // ============ T-726 / TD-46：连接器四元组索引 ============

    // ============ T-209 修复轮 1：绿灯 3 s 前瞻的 i32 溢出加固 ============

    /// **复现测试（修复前红、修复后绿）**：`setPhaseDuration(id, 1, i32::MAX)` 被协议接受
    /// （`signal_api.rs` 明文「极大值是合法正数，应被接受」）⇒ 建表期的 `saturating_add` 把
    /// 相位 1 的**累计末时刻**饱和成 `i32::MAX`。此时若**下一相位对同灯位也是绿**
    /// （本路网默认全 `GGG`，恒成立），旧实现在 `signal_stop_gap` 的绿灯分支做
    /// `剩余 = 相位 1 累计末时刻 − 周期内秒数` 再 `+= 下一相位 duration`：
    ///
    /// * **debug**：`attempt to add with overflow` panic（`i32::MAX − 0 + 20`）；
    /// * **release**（`Cargo.toml` 无 `overflow-checks`）：静默回绕成**负数** ⇒
    ///   `green_light_time < 3` 成立 ⇒ **绿灯反而设了停车线**（车在绿灯前无理由减速）。
    ///
    /// 正确行为：绿灯剩余时间是极大值 ⇒ 远 ≥ 3 s ⇒ **不设停线**（`None`）。
    ///
    /// **期望值来源**：不是「跑出来是多少」，而是语义不变量 —— 「剩余绿灯时间极大 ⇒ 必然
    /// 不进入 3 s 前瞻」。修复后 `green_light_time` 被饱和到 `i32::MAX`，仍然 ≥ 3，故 `None`。
    ///
    /// 车放在车道中段、`route` 指向下游，确保能走到绿灯分支（否则 `next_conn_light` 直接
    /// 返回 `None`，测不到溢出点 —— 这正是既有 281 条测试的覆盖空隙：`signal_api` 的
    /// `i32::MAX` fixture 无车，本体 fixture 只有 20/20 小 duration）。
    #[test]
    fn green_lookahead_does_not_overflow_on_huge_duration() {
        // 相位 1 时长 = i32::MAX，相位 2 = 20；两相位全绿 ⇒ 下一相位对同灯位也是绿 ⇒ 走 += 分支
        let mut sim = Simulator::new(gating_net(200.0, (i32::MAX, 20), ("GGG", "GGG")), 0.1);
        put_car(&mut sim, "lead", 1, 1, 100.0);
        sim.vehicles.get_mut("lead").expect("车在网").route = vec![2];

        // 前置事实：相位 1 的累计末时刻已被 `saturating_add` 饱和成 `i32::MAX`
        // ⇒ 新 seam 给出的剩余绿灯时间必须是极大值（下一相位对同灯位为绿，走叠加分支仍饱和）。
        assert_eq!(
            sim.signals.intersection(1).expect("交叉口 1").now_cycle_time(), 0,
            "前置：时钟从 0 起"
        );
        let remaining = sim
            .signals
            .remaining_green_time(1, 1)
            .expect("前置：节点 1 在信号表内");
        assert!(
            remaining >= GREEN_LOOKAHEAD_SECONDS,
            "前置：剩余绿灯时间是极大值（≥ 3 s 阈值），实得 {remaining}"
        );

        let index = sim.build_lane_index();
        let v = sim.vehicles.get("lead").expect("车在网").clone();
        // 绿灯剩余时间是极大值（≥ 3 s）⇒ 3 s 前瞻必须不触发
        assert_eq!(
            sim.signal_stop_gap(&index, &v), None,
            "绿灯剩余时间为极大值 ⇒ 必须 ≥ 3 s ⇒ 不设停线（旧实现会溢出/回绕成负数而误设停线）"
        );
    }

    // ============ T-303 时间序列属性（10 Hz 整数分桶）+ reset 清覆盖层 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 桶粒度 = 10 Hz：开放项 O2 的 T-301 原版在线实测（`tools/golden/m3_roads.json`
    //   `open_items.O2`：30 s ⇒ 300 键、0 个整秒键，键值 `0.2 / 0.7 / 3.6 / 19.2`）；
    // - 写入时机与取值：`VehicleManagement.java:327-331`（投放）、
    //   `UpdateVehicleLocation.java:191-201`（驶离）、`VehicleStatistics.java:413-438`（每步，无车 0.0）；
    // - 复位语义：`CONSENSUS.md` §3.7（`simulationRestart → clear() → initSprite()` 从 XML 重建）。

    /// 时空网状 fixture：两条直线路 + 每条路一个投放源（`volume = 0` ⇒ 不自动发车，
    /// 投放时机由测试用 `try_spawn` 精确控制）。
    ///
    /// 两路**不建连接器** ⇒ 车辆留在本路上（供 AC5「不同边各自独立」与 AC7「无车边」用）。
    fn two_disjoint_roads_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 300.0, 2));
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
        for edge in [1, 2] {
            net.car_inputs.push(CarInput {
                road_no: edge,
                start_time: 0.0,
                end_time: 10.0,
                volume: 0.0,
                cino: 0,
                vehicle_types: vec![VehicleType::default()],
            });
        }
        net.end_time = 10.0;
        net.edge_order = vec![1, 2];
        net
    }

    /// 短边 + 连接器的两路段网：边 1 长 `20 m` ⇒ 车几十步内就跨到边 2（供 AC6 与
    /// 「驶入不算投放」用）。`volume = 0` ⇒ 不发自然车，投放由测试精确控制。
    fn short_two_edge_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 20.0, 2));
        net.roads.insert(2, straight_road_t102(2, 300.0, 2));
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 10.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net
    }

    /// 短边 + 连接器 + **有自然需求**的两路段网：边 1 长 `20 m` ⇒ 车几十步内跨到边 2。
    /// 供「驶入不算投放」用（需要自然投放 + 真实跨边）。
    fn short_two_edge_net_with_demand(volume: f64) -> Network {
        let mut net = short_two_edge_net();
        net.car_inputs[0].volume = volume;
        net
    }

    /// AC1 + AC3 前置：新 `Simulator` 的三张时间序列表全空、覆盖层为空。
    #[test]
    fn new_simulator_has_empty_time_series_and_overlay() {
        let sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert!(sim.edge_time_stats.is_empty(), "新实例的时间序列表必须为空");
        assert!(sim.lanes.is_empty(), "新实例的车道覆盖层必须为空");
        // 访问器对「从未写过的边」给空表而不是 panic（AC1 的可失败判据之一）
        for edge in [1, 2, 99, -1, i32::MAX] {
            assert!(sim.time_entrance_vehicle_count(edge).is_empty(), "edge {edge}");
            assert!(sim.time_exit_vehicle_travel_time(edge).is_empty(), "edge {edge}");
            assert!(sim.time_vehicle_speed_accel(edge).is_empty(), "edge {edge}");
            assert_eq!(sim.edge_time_stats(edge), None, "edge {edge} 无记录");
        }
    }

    /// `LS_DEMAND_STACK`：建栈时把每秒车数具化成**身份清单**，但**不改变每秒车数**
    /// （车数只抽一遍、车型用独立派生流）—— 这是「LIFO/身份」与「需求强度」可分离归因的前提。
    #[test]
    fn demand_stack_builds_identity_without_changing_bucket_counts() {
        let off = Simulator::new(short_two_edge_net_with_demand(220.0), 0.1);
        let on = Simulator::new_with_config(
            short_two_edge_net_with_demand(220.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let off_buckets: Vec<(i64, u32)> =
            off.demands[0].buckets.iter().map(|(k, v)| (*k, *v)).collect();
        let on_buckets: Vec<(i64, u32)> =
            on.demands[0].buckets.iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(off_buckets, on_buckets, "开关不得改变每秒车数（归因必须可分）");
        assert!(off.demands[0].stacks.is_empty(), "默认关 ⇒ 不建身份清单");
        assert!(!on_buckets.is_empty(), "前置：样本须有需求");
        for (sec, list) in &on.demands[0].stacks {
            assert_eq!(
                list.len() as u32,
                on.demands[0].buckets[sec],
                "清单长度必须等于该秒桶车数"
            );
            for (j, pd) in list.iter().enumerate() {
                assert_eq!(pd.planned_time, *sec, "计划秒 == 桶键");
                assert_eq!(pd.index, j as u32 + 1, "桶内序号从 1 连续（原版 count.set(0) 复位）");
            }
        }
        assert!(
            on_buckets.iter().any(|(_, k)| *k >= 2),
            "样本须含多车桶（否则 LIFO/逆序类断言没有判别力）"
        );
    }

    /// `LS_DEMAND_STACK`：LIFO 弹出 + 受阻车**带身份**顺延到下一秒栈顶，id 保留计划秒。
    ///
    /// 可失败点（任一写法错就会红）：① 顺延只记计数不搬对象 ⇒ 下一秒清单空；
    /// ② 用 FIFO（`remove(0)`）⇒ 入网顺序变成 `1_5_1` 在前；③ 顺延时重建 id ⇒ 得到 `1_6_*`。
    #[test]
    fn demand_stack_pops_lifo_and_requeues_identity_to_next_second() {
        let mut sim = Simulator::new_with_config(
            short_two_edge_net_with_demand(0.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let vt = VehicleType::default();
        sim.demands[0].stacks.insert(
            5,
            vec![
                PlannedVehicle { planned_time: 5, index: 1, vehicle_type: vt.clone() },
                PlannedVehicle { planned_time: 5, index: 2, vehicle_type: vt.clone() },
            ],
        );
        sim.time = 5.0;
        // 入口全阻：两条车道各摆一辆 0 m 的车（`entry_clear` 对它们恒 false）
        let params = VehicleParams::from_type(&vt);
        for lane in [1, 2] {
            sim.insert_external_vehicle(
                &format!("blk_{lane}"),
                &params,
                Landing::on_road(1, lane, 0.0),
            );
        }
        sim.activate_vehicles();
        assert_eq!(sim.deferred_total(), 2, "入口全阻 ⇒ 两辆都顺延（不得丢弃）");
        let requeued = sim.demands[0].stacks.get(&6).cloned().unwrap_or_default();
        assert_eq!(requeued.len(), 2, "顺延项必须是下一秒清单里的**对象**");
        assert!(
            sim.demands[0].stacks.get(&5).is_none()
                || sim.demands[0].stacks.get(&5).is_some_and(|s| s.is_empty()),
            "本秒清单必须已取空"
        );
        assert_eq!(
            requeued.last().unwrap().index,
            1,
            "最后被顺延者（本秒最后 pop 的 k=1）位于栈顶：原版逐辆 push 后栈顶是最低序号"
        );

        // 解除阻挡后同一批车在下一秒入网：先 index 1、后 index 2（顺延栈顶先出），
        // 且 id 保留计划秒 5（不是实际入网的 6）
        sim.vehicles.retain(|id, _| !id.starts_with("blk_"));
        sim.time = 6.0;
        let before = sim.departed_tick.len();
        sim.activate_vehicles();
        let spawned: Vec<String> = sim.departed_tick[before..].to_vec();
        assert_eq!(spawned.len(), 2, "两辆都应入网");
        assert_eq!(spawned[0], "1_5_1", "顺延压栈顶：k=1 先出（原版 264:65 同向）");
        assert_eq!(spawned[1], "1_5_2", "同一秒内后入网的是 k=2");
        assert_eq!(sim.deferred_total(), 0, "解除阻挡后不得残留顺延计数");
    }

    /// `LS_DEMAND_STACK` 的 id 撞名守卫：外部车已占住 `{edge}_{秒}_{k}` 时序号顺延，
    /// 不静默覆盖在网车（原版 `vehicleMap.put` 会覆盖；本实现只在撞名时偏离形态）。
    #[test]
    fn demand_stack_id_collision_bumps_bucket_index() {
        let mut sim = Simulator::new_with_config(
            short_two_edge_net_with_demand(0.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        let vt = VehicleType::default();
        let params = VehicleParams::from_type(&vt);
        sim.insert_external_vehicle("1_5_2", &params, Landing::on_road(2, 1, 0.0));
        sim.demands[0].stacks.insert(
            5,
            vec![PlannedVehicle { planned_time: 5, index: 2, vehicle_type: vt }],
        );
        sim.time = 5.0;
        let before = sim.departed_tick.len();
        sim.activate_vehicles();
        let spawned: Vec<String> = sim.departed_tick[before..].to_vec();
        assert_eq!(spawned.len(), 1);
        assert_eq!(spawned[0], "1_5_3", "撞名 ⇒ 序号顺延到下一个空位，不覆盖外部车");
        assert!(sim.vehicles.contains_key("1_5_2"), "外部车必须仍在网");
    }

    /// `LS_DEMAND_LAMBDA_2DP`：λ 的源码口径（float 除法 + `DecimalFormat("0.00")` HALF_EVEN）。
    #[test]
    fn demand_lambda_two_decimals_matches_source_rounding() {
        // 本路网 6 个 carInput 的 (volume, duration) → 源码 λ（2 位小数）
        for (volume, duration, want) in [
            (438.0, 901.0, 0.49),
            (1650.0, 1801.0, 0.92),
            (438.0, 911.0, 0.48),
            (150.0, 901.0, 0.17),
            (500.0, 1801.0, 0.28),
            (150.0, 911.0, 0.16),
        ] {
            let got = demand_lambda(volume, duration, true);
            assert!(
                (got - want).abs() < 1e-12,
                "{volume}/{duration} ⇒ {got}，源码口径应为 {want}"
            );
        }
        // 默认关：精确 f64 值（「默认路径逐字节不变」的前提）
        assert!((demand_lambda(438.0, 901.0, false) - 438.0 / 901.0).abs() < 1e-15);
    }

    /// `LS_DEMAND_LAMBDA_2DP` 的**接线**（行为断言）：同一 seed 下泊松逆变换对 λ 单调
    /// （同一 `u` 下 λ 越大 `x` 越大），长时段下总车数必须**严格**朝对应方向变化。
    ///
    /// 若开关没被 `build_demand` 消费（字段接了但没用），两侧 bucket 完全相同 ⇒ 红。
    #[test]
    fn demand_lambda_2dp_switch_changes_sampled_demand() {
        let base = crate::network::CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 99_999.0,
            volume: 48_613.0, // λ_off = 0.48613，λ_on = 0.49（上调）
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        };
        let off = build_demand(&base, 7, false, false);
        let on = build_demand(&base, 7, false, true);
        let sum_off: u32 = off.buckets.values().sum();
        let sum_on: u32 = on.buckets.values().sum();
        assert!(sum_on > sum_off, "λ 上调后总车数应增加：off={sum_off} on={sum_on}");

        let mut down = base.clone();
        down.volume = 48_400.0; // λ_off = 0.484，λ_on = 0.48（下调）
        let off = build_demand(&down, 7, false, false);
        let on = build_demand(&down, 7, false, true);
        let sum_off: u32 = off.buckets.values().sum();
        let sum_on: u32 = on.buckets.values().sum();
        assert!(sum_on < sum_off, "λ 下调后总车数应减少：off={sum_off} on={sum_on}");
    }

    /// AC5：投放 1 辆 ⇒ 该边该桶计数 1；再投放 1 辆 ⇒ 2；不同边各自独立。
    ///
    /// 期望值 `1` / `2` 是票面 AC5 的字面量。桶 0 对应 `current_time == 0`
    /// （未步进时 `time = 0, time_step = 0`）。
    #[test]
    fn entrance_count_counts_spawns_per_edge_and_bucket() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert!(sim.try_spawn(0, 1), "前置：边 1 入口空，投放应成功");
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&0), Some(&1), "第 1 辆 ⇒ 计数 1");

        assert!(sim.try_spawn(0, 1), "第 2 辆也应投放成功（不同车道）");
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&0), Some(&2), "第 2 辆 ⇒ 计数 2");

        assert!(sim.try_spawn(1, 2), "前置：边 2 入口空");
        assert_eq!(sim.time_entrance_vehicle_count(2).get(&0), Some(&1), "边 2 独立计数");
        assert_eq!(
            sim.time_entrance_vehicle_count(1).get(&0),
            Some(&2),
            "边 2 的投放不得影响边 1"
        );
    }

    /// AC5（续，工单「已知陷阱 2」）：**只看投放**，车辆「驶入新边」不记。
    ///
    /// 构造：车从边 1 自然驶入边 2。若实现错把 `stat_enter_edge`（进新边）也当成
    /// 投放、或把投放记到「驶入」的边，则边 2 也会出现非零计数 —— 本测试即红。
    #[test]
    fn entrance_count_ignores_entering_a_new_edge() {
        let mut sim = Simulator::new(short_two_edge_net_with_demand(220.0), 0.1);
        // 跑到有车跨到边 2
        let mut crossed = false;
        for _ in 0..1200 {
            sim.step();
            if sim.vehicles.values().any(|v| v.edge == 2) {
                crossed = true;
                break;
            }
        }
        assert!(crossed, "前置：1200 步内应有车驶入边 2");
        assert!(
            sim.time_entrance_vehicle_count(2).is_empty(),
            "边 2 从未投放 ⇒ `timeEntranceVehicleCount` 必须为空（驶入不算投放），实得 {:?}",
            sim.time_entrance_vehicle_count(2)
        );
        assert!(
            !sim.time_entrance_vehicle_count(1).is_empty(),
            "边 1 是投放源 ⇒ 必须有计数"
        );
    }

    /// AC6：车从 e1 驶到 e2 后，e1 的时间桶里出现 1 个 travel time，
    /// 值 == `驶离时刻 − 进入 e1 时刻`（误差 < 1e-9）。
    ///
    /// 期望值的独立来源：两个时刻都取**公共接口** `current_time()` 的读数
    /// （投放后那一步的读数 = 进入时刻；跨入连接器那一步的读数 = 驶离时刻），
    /// 不复用 `stat_leave_edge` 的表达式。
    #[test]
    fn exit_travel_time_equals_leave_minus_enter() {
        let mut sim = Simulator::new(short_two_edge_net(), 0.1);
        assert!(sim.try_spawn(0, 1), "前置：边 1 入口空");
        let enter_t = sim.current_time();
        assert!(
            sim.time_entrance_vehicle_count(1).contains_key(&Simulator::time_bucket(enter_t)),
            "前置：投放时刻所在桶必须有计数（AC5）"
        );

        // 记录唯一那辆车的 id（`volume = 0` ⇒ 全程只有这一辆）
        let id = {
            let mut ids: Vec<String> = sim.vehicles.keys().cloned().collect();
            ids.sort();
            ids.into_iter().next().expect("前置：刚投放了一辆")
        };

        // 推进到它离开边 1（进入连接器相位或直接落到边 2）
        let mut leave_t = None;
        for _ in 0..1200 {
            sim.step();
            let Some(v) = sim.vehicles.get(&id) else { break };
            if v.conn.is_some() || v.edge != 1 {
                leave_t = Some(sim.current_time());
                break;
            }
        }
        let leave_t = leave_t.expect("前置：车必须在 1200 步内离开边 1");

        let buckets = sim.time_exit_vehicle_travel_time(1);
        assert_eq!(buckets.len(), 1, "只有一次驶离 ⇒ 恰好 1 个时间桶，实得 {buckets:?}");
        let travel = buckets
            .get(&Simulator::time_bucket(leave_t))
            .unwrap_or_else(|| panic!("驶离时刻 {leave_t} 所在的桶必须有值，实得 {buckets:?}"));
        assert_eq!(travel.len(), 1, "一辆车驶离 ⇒ 该桶恰好 1 个 travel time");
        let expected = leave_t - enter_t;
        assert!(
            (travel[0] - expected).abs() < 1e-9,
            "travel time 必须 == 驶离时刻 − 进入时刻 = {leave_t} − {enter_t} = {expected}，实得 {}",
            travel[0]
        );
    }

    /// AC7：**同时**断言两个相反口径 —— 时间序列「无车 ⇒ `0.0`」，
    /// 而 `vehicleAverageSpeed` 是「无车 ⇒ `-1`」。
    ///
    /// 有车边的期望值来自**独立读数**：两张车速分别从 `sim.vehicles` 读出来再手算均值。
    /// 这条测试防的是「顺手把两个口径统一成一个」（票面 AC7 明写的失效模式）。
    #[test]
    fn time_average_speed_is_zero_for_empty_edge_and_mean_for_loaded_edge() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        // 边 1 放两辆速度不同的车；边 2 空着
        put_car(&mut sim, "a", 1, 1, 10.0);
        put_car(&mut sim, "b", 1, 2, 10.0);
        sim.vehicles.get_mut("a").expect("车在网").speed = 12.0;
        sim.vehicles.get_mut("a").expect("车在网").last_speed = 12.0;
        sim.vehicles.get_mut("b").expect("车在网").speed = 24.0;
        sim.vehicles.get_mut("b").expect("车在网").last_speed = 24.0;

        sim.step();

        // 独立读数：从车辆本体取**步后**速度再手算算术均值
        let sa = sim.vehicles["a"].speed;
        let sb = sim.vehicles["b"].speed;
        let expected_mean = (sa + sb) / 2.0;
        let bucket = Simulator::time_bucket(sim.current_time());

        let got = sim
            .time_vehicle_speed_accel(1)
            .get(&bucket)
            .unwrap_or_else(|| panic!("边 1 该桶必须有值：{bucket}"));
        assert!(
            (got.0 - expected_mean).abs() < 1e-12,
            "有车边必须是算术均值 ({sa} + {sb}) / 2 = {expected_mean}，实得 {}",
            got.0
        );
        assert_ne!(got.0, -1.0, "有车边不得是 -1");

        // 无车边：0.0，**不是** -1（与 `vehicleAverageSpeed` 口径相反）
        let empty = sim
            .time_vehicle_speed_accel(2)
            .get(&bucket)
            .unwrap_or_else(|| panic!("边 2 无车也必须写桶（每步写、无车写 0）"));
        assert_eq!(empty.0, 0.0, "无车边的 timeVehicleAverageSpeed 必须是 0.0");
        assert_eq!(empty.1, 0.0, "无车边的 timeVehicleAverageAcceleration 必须是 0.0");
        assert_ne!(
            empty.0, -1.0,
            "无车边**不得**返回 -1（那是 `vehicleAverageSpeed` 的口径，两者相反不可统一）"
        );
    }

    /// AC7（续）：无车的**全新**边在第一次 `step()` 后就有 `(0.0, 0.0)` 桶 ——
    /// 「每步写」而非「有车才写」，且只统计非 transfer 车（`pos >= 0`）。
    #[test]
    fn speed_accel_written_every_step_including_all_zero() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        // 三条：车辆在边 1 的车道上，但把它摆成连接器相位（pos < 0）⇒ 不算在网车
        put_car(&mut sim, "conn", 1, 1, -5.0);
        sim.step();
        let bucket = Simulator::time_bucket(sim.current_time());
        assert_eq!(
            sim.time_vehicle_speed_accel(1).get(&bucket),
            Some(&(0.0, 0.0)),
            "只有连接器相位车（pos < 0）⇒ 该边视为无车 ⇒ (0.0, 0.0)"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).get(&bucket),
            Some(&(0.0, 0.0)),
            "完全无车的边也每步写 (0.0, 0.0)"
        );
    }

    /// 票 17 验收 5：**等价性锁定**——具名读出点 [`Vehicle::on_road_phase`] 与里程判据
    /// `pos >= 0.0` 在当前不变量下同值。
    ///
    /// 三种形态各造一辆（期望值取自 `pos` 的**字面值**，不由读出点重算）：
    /// ① 路段相位：`conn: None`、`pos = 40.0`；
    /// ② 连接器相位：`conn: Some`、`pos = 10.0 − 20.0 = −10.0`（`progress − conn.len` 口径）；
    /// ③ **可达的越界形态**：`conn: None` 且 `pos = −5.0` —— `addVehicle` 的 `position`
    ///    不校验范围（实测 `{"position": -5.0}` ⇒ `添加车辆成功`、`getSingleVehicleInfo` 回
    ///    `-5.0`，见 `.scratch/td-burnout/evidence/probe-17.py`），故「只看 `conn`」与
    ///    「只看 `pos`」**在这一形态上不等价**。本测试钉住：该形态下读出点仍与
    ///    `pos >= 0.0` 同值（`false`），而纯 `conn` 判据会给 `true` ⇒ 判据必须是合取。
    ///    （③ 同时**锁住可达性前提**：若将来 `addVehicle` 开始夹 `position`，这里的前提断言
    ///    仍成立，但「纯 conn 判据会分家」的论证需要重新评估。）
    ///
    /// 可失败性（实测红态见票 17 证据）：读出点改成 `self.conn.is_none()` ⇒ ③ 红；
    /// 改成 `self.conn.is_some() && self.pos >= 0.0`（合取写反）⇒ ①② 全红。
    #[test]
    fn on_road_phase_agrees_with_pos_sign_for_both_phases() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        put_car(&mut sim, "on_road", 1, 1, 40.0);
        put_car(&mut sim, "in_conn", 2, 1, 10.0 - 20.0);
        sim.vehicles.get_mut("in_conn").expect("车在网").conn =
            Some(Conn { from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1, len: 20.0 });
        put_car(&mut sim, "neg_pos", 1, 1, -5.0);

        for (id, pos) in [("on_road", 40.0_f64), ("in_conn", -10.0), ("neg_pos", -5.0)] {
            let v = sim.vehicles.get(id).expect("车在网");
            assert_eq!(
                v.on_road_phase(),
                pos >= 0.0,
                "「{id}」的读出点必须与 `pos >= 0.0` 同值（pos = {pos}）"
            );
        }
        // ③ 的前提：这是 `conn: None` 的越界车 —— 纯 `conn` 判据会给 `true`（与现状分家）
        let neg = sim.vehicles.get("neg_pos").expect("车在网");
        assert!(neg.conn.is_none(), "前提：③ 的 `conn` 为 `None`（addVehicle 不写相位字段）");
        assert!(
            !neg.on_road_phase(),
            "③ 不得算作路段相位 —— 三处统计的既有口径就是剔除它（协议面不得静默漂移）"
        );
    }

    /// AC3：三张表**写完 → `reset()` → 访问器返回空**。
    ///
    /// 用真实流程把三张表都填满（投放写 `entrance_count`、每步写 `speed_accel`、
    /// 跨边写 `exit_travel`），再复位 —— 不是直接往表里塞值（那样测不到写入点）。
    #[test]
    fn reset_clears_all_three_time_series_tables() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 220.0), 0.1);
        for _ in 0..120 {
            sim.step();
        }
        // 前置：三张表都非空（否则「reset 清空了」是空话）
        assert!(!sim.time_entrance_vehicle_count(1).is_empty(), "前置：有投放记录");
        assert!(!sim.time_vehicle_speed_accel(1).is_empty(), "前置：有每步记录");
        assert!(
            !sim.time_exit_vehicle_travel_time(1).is_empty(),
            "前置：有驶离记录（车在终点边走到头后驶出路网也会记）"
        );

        sim.reset();

        assert!(sim.edge_time_stats.is_empty(), "reset() 必须清空整张时间序列表");
        assert!(sim.time_entrance_vehicle_count(1).is_empty(), "entrance_count 已清空");
        assert!(sim.time_exit_vehicle_travel_time(1).is_empty(), "exit_travel 已清空");
        assert!(sim.time_vehicle_speed_accel(1).is_empty(), "speed_accel 已清空");

        // 幂等：空表上再 reset 一次不得 panic
        sim.reset();
        assert!(sim.edge_time_stats.is_empty());
    }

    /// AC4：**覆盖层在 `reset()` 里被清空** —— 真实行为测试，不是 `is_empty()` 断言。
    ///
    /// `set_open(1,1,false)` → `reset()` → `is_open(1,1) == true`。
    /// 源码依据 `SimulationScene.simulationRestart → clear() → Director.clear()` +
    /// `initSprite()` 从 XML 重建（`CONSENSUS.md` §3.7）。
    #[test]
    fn reset_clears_lane_overlay() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.lanes.set_open(1, 1, false);
        sim.lanes.set_speed_limit(1, 1, 12.5);
        sim.lanes.set_banned_types(1, 1, vec![1, 2]);
        // 前置：三条写入都生效
        assert!(!sim.lanes.is_open(1, 1), "前置：关闭生效");
        assert_eq!(sim.lanes.speed_limit(1, 1, 30.0), 12.5, "前置：限速生效");
        assert_eq!(sim.lanes.banned_types(1, 1), Some(&[1_i32, 2][..]), "前置：限行生效");

        sim.reset();

        assert!(
            sim.lanes.is_open(1, 1),
            "reset() 后车道必须回到 XML 默认（开放）—— 原版重启会重建 entity Lane"
        );
        assert_eq!(
            sim.lanes.speed_limit(1, 1, 30.0),
            30.0,
            "reset() 后限速必须回到 XML 默认"
        );
        assert_eq!(sim.lanes.banned_types(1, 1), None, "reset() 后限行必须回到默认");
        assert!(sim.lanes.is_empty(), "复位后覆盖层必须为空");
    }

    // ---------------------------------- Falsify（失败输入/状态，全部不得 panic）

    /// Falsify ①：`current_time == 0` 时投放 ⇒ 键 `0` 存在（不是「空桶」也不是 `None`）。
    #[test]
    fn falsify_spawn_at_time_zero_lands_in_bucket_zero() {
        assert_eq!(Simulator::time_bucket(0.0), 0, "时刻 0 ⇒ 桶 0");
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        assert_eq!(sim.current_time(), 0.0, "前置：未步进时为 0");
        assert!(sim.try_spawn(0, 1));
        assert!(
            sim.time_entrance_vehicle_count(1).contains_key(&0),
            "时刻 0 投放必须落进桶 0，实得 {:?}",
            sim.time_entrance_vehicle_count(1)
        );
    }

    /// Falsify ②：极长时间（`1e9 s`、`f64::MAX`、`NaN`、负数）⇒ 键不溢出、不 panic。
    ///
    /// `1e9 * 10 = 1e10` 远小于 `i64::MAX`；`f64::MAX * 10` 溢出成 `inf`，
    /// `inf as i64` 在 Rust 里饱和到 `i64::MAX`（不是 UB、不是回绕）。
    #[test]
    fn falsify_extreme_times_do_not_overflow_or_panic() {
        assert_eq!(Simulator::time_bucket(1e9), 10_000_000_000, "1e9 s ⇒ 桶 1e10");
        assert_eq!(
            Simulator::time_bucket(f64::MAX),
            i64::MAX,
            "f64::MAX 必须饱和到 i64::MAX，不得回绕成负数"
        );
        assert_eq!(Simulator::time_bucket(f64::INFINITY), i64::MAX, "∞ 饱和");
        assert_eq!(Simulator::time_bucket(f64::NEG_INFINITY), i64::MIN, "−∞ 饱和");
        assert_eq!(Simulator::time_bucket(f64::NAN), 0, "NaN 显式归 0，不与真实时刻混淆");
        assert_eq!(Simulator::time_bucket(-1.0), -10, "负时刻给出负桶（不 panic）");

        // 端到端：把时钟拨到极长再步进，不得 panic、键不得回绕
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.time = 1e9;
        sim.try_spawn(0, 1);
        sim.step();
        let buckets = sim.time_vehicle_speed_accel(1);
        assert!(!buckets.is_empty(), "极长时间下仍应写桶");
        assert!(
            buckets.keys().all(|&k| k > 0),
            "极长时刻的桶必须为正（未回绕），实得 {:?}",
            buckets.keys().collect::<Vec<_>>()
        );
    }

    /// Falsify ③：同一秒内多步 ⇒ 桶正确合并，**不因浮点误差分裂成两个键**。
    ///
    /// 这是本表用整数键的**唯一理由**。两条独立的失效路径都必须被拦住：
    ///
    /// 1. **累加误差**（工单「已知陷阱 1」）：`0.1` 累加 8 次得 `0.79999999999999993`，
    ///    `×10` 得 `7.9999999999999991` ⇒ 直接 `as i64` **截断成 7**，而正确桶是 8。
    ///    仓库实测：0.1 累加 300 次里有 **145 次** 截断与取整不一致 —— 故 `round` 不可省。
    /// 2. **dt 非 0.1 时**（`dt = 0.05` / `0.25` / `1/3`）：`k × dt × 10` 的乘积普遍
    ///    落在整数值下方一点点，截断同样错桶（实测 5000 个时刻里 2500 / 2500 / 1666 次不一致）。
    ///
    /// 期望值全部来自**手算**（`i as f64 / 10.0` 对应桶 `i`），不复用实现表达式。
    #[test]
    fn falsify_same_second_buckets_merge_despite_float_error() {
        // ---- 失效路径 1：累加误差（0.1 累加 8 次 ≠ 0.8） ----
        let mut acc = 0.0_f64;
        for _ in 0..8 {
            acc += 0.1;
        }
        assert_ne!(acc, 0.8, "前置：0.1 累加八次 != 0.8（浮点误差真实存在）");
        assert!(
            (acc * 10.0) < 8.0,
            "前置：acc × 10 = {} 必须 < 8 ⇒ 截断会错成 7",
            acc * 10.0
        );
        assert_eq!(
            Simulator::time_bucket(acc),
            8,
            "累加出的 0.7999999999999999 必须进桶 8（截断会错成 7）"
        );

        // 累加 10 次（1 s 边界）与 11 次同样不得错桶
        let mut acc = 0.0_f64;
        for _ in 0..10 {
            acc += 0.1;
        }
        assert_eq!(Simulator::time_bucket(acc), 10, "累加 10 次 ⇒ 桶 10");
        acc += 0.1;
        assert_eq!(Simulator::time_bucket(acc), 11, "累加 11 次 ⇒ 桶 11");

        // ---- 失效路径 2：dt = 0.05（非 0.1 步长） ----
        for k in 0..400_i64 {
            let t = k as f64 * 0.05;
            let prod = t * 10.0;
            // 前置：确实存在截断会错的时刻（否则这条循环是空测）
            let exact_half = k % 2 == 1;
            if exact_half && prod < prod.round() {
                assert_ne!(
                    prod as i64,
                    prod.round() as i64,
                    "前置：k = {k} 时 t×10 = {prod} 的截断与取整必须不同"
                );
            }
            let expected = (k as f64 * 0.5).round() as i64;
            assert_eq!(
                Simulator::time_bucket(t),
                expected,
                "dt = 0.05、k = {k}、t = {t} ⇒ 桶必须是 {expected}"
            );
        }

        // ---- 一位小数的全部取值都不得分裂（手算期望 i） ----
        for i in 0..=30_i64 {
            let t = i as f64 / 10.0;
            assert_eq!(Simulator::time_bucket(t), i, "t = {t} 必须落进桶 {i}");
        }

        // ---- 端到端：一条无车路跑 10 步（1 s）⇒ 恰好 10 个不同桶，无重复、无缺口 ----
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        for _ in 0..10 {
            sim.step();
        }
        let keys: Vec<i64> = sim.time_vehicle_speed_accel(2).keys().copied().collect();
        assert_eq!(
            keys,
            (1..=10).collect::<Vec<i64>>(),
            "1 s 内 10 步 ⇒ 桶必须是 1..=10 各一个（桶 0 由构造时未写入，故从 1 起）"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).len(),
            10,
            "10 步必须恰 10 个桶（分裂会得到 >10）"
        );
    }

    /// Falsify ④：边 id 不存在 ⇒ 访问器返回空而不是 panic（含 `i32::MIN`/`MAX`）。
    ///
    /// 与 `new_simulator_has_empty_time_series_and_overlay` 的区别：这里表**非空**
    /// （边 1 有数据），证明「查不存在的边」不会误命中、也不会因表非空而 panic。
    #[test]
    fn falsify_unknown_edge_returns_empty_without_panic() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        sim.try_spawn(0, 1);
        sim.step();
        assert!(!sim.edge_time_stats.is_empty(), "前置：表非空");

        for edge in [0, 3, 99, -1, i32::MIN, i32::MAX] {
            assert!(
                sim.time_entrance_vehicle_count(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert!(
                sim.time_exit_vehicle_travel_time(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert!(
                sim.time_vehicle_speed_accel(edge).is_empty(),
                "边 {edge} 不存在 ⇒ 空表"
            );
            assert_eq!(sim.edge_time_stats(edge), None, "边 {edge} 无记录");
        }
    }

    // ============ T-306 车道可用性三层谓词 + 4 个消费点接线 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 三层拆分的依据：`LaneDto.java:89-111`（`isAvailableDepartureForVehicle` /
    //   `isAvailableForVehicleWithType`）、`LaneDto.java:113-126`（`isLeftLaneChangeAllowed`
    //   的第一道闸判**当前车道** `isAvailable`）、`LC2013ModelImpl.java:1240-1245`
    //   （`isVehicleTypeAllowed` 只查限行列表）、`Init.java:212`（关闭的目标车道从连接表剔除）、
    //   `VehicleManagement.java:467`（`randomRoute` 查 `isAvailableForVehicleWithType`）。
    // - 原版在线实测反直觉项：`tools/golden/m3_roads.json` 的 `open_items.O5`
    //   （关闭 `(3,1)` 后 300 帧内仍有 6 辆车进入，全部 `origin=same_edge`）。

    /// 三车道合成路 + 一个投放源（`volume = 0` ⇒ 不发自然车）。每条车道都带 `LaneInfo`
    /// （`lane_change_allowance` 要求 `road.lane(no)` 存在）。
    fn predicate_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(1, lc_road(1, 300.0, 3));
        net.car_inputs.push(CarInput {
            road_no: 1,
            start_time: 0.0,
            end_time: 10.0,
            volume: 0.0,
            cino: 0,
            vehicle_types: vec![VehicleType::default()],
        });
        net.end_time = 10.0;
        net.edge_order = vec![1];
        net
    }

    /// 验收 2（AC2）：三个谓词的**四条真值**逐条锁定。
    ///
    /// 这是本票的核心语义判据——三层对「关闭」与「限行」的反应**确实不同**：
    /// 关闭拦「出发」与「下一跳」但**不拦**「选作换道目标」（原版 O5 实测）；
    /// 限行拦「目标」与「下一跳」但**不拦**「出发」（`LaneDto:89-105` 只看 `isAvailable`）。
    ///
    /// 可失败判据：任何把三者合并成一个谓词的实现，第 ② 或第 ③ 条必红。
    #[test]
    fn lane_availability_predicates_have_three_distinct_truth_tables() {
        let type_id = VehicleParams::default().type_id;
        assert_eq!(type_id, 3, "前置：默认车型 id 取自 XML（docs/04 §3.5）");

        // ① 无覆盖 ⇒ 三者全 true（默认路径零行为的结构性前提，AC4 的单元级对应）
        let sim = Simulator::new(predicate_net(), 0.1);
        assert!(sim.lane_open(1, 2), "空覆盖层 ⇒ 出发可用");
        assert!(sim.change_target_admissible(1, 2, type_id), "空覆盖层 ⇒ 可作换道目标");
        assert!(sim.hop_admissible(1, 2, type_id), "空覆盖层 ⇒ 可作下一跳");

        // ② open=false ⇒ 出发拦、下一跳拦，**换道目标仍放行**（关键反直觉项）
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_open(1, 2, false);
        assert!(!sim.lane_open(1, 2), "关闭 ⇒ 不能从该车道开出去");
        assert!(!sim.hop_admissible(1, 2, type_id), "关闭 ⇒ 不能作下一跳（Init.java:212）");
        assert!(
            sim.change_target_admissible(1, 2, type_id),
            "关闭**不影响**『选作换道目标』——getTargetLane 只查限行（O5 实测）"
        );

        // ③ banned=[3] ⇒ 出发仍放行，目标与下一跳拦
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_banned_types(1, 2, vec![3]);
        assert!(sim.lane_open(1, 2), "限行**不影响**『能不能开出去』（LaneDto:89-105）");
        assert!(!sim.change_target_admissible(1, 2, type_id), "限行 ⇒ 不能作换道目标");
        assert!(!sim.hop_admissible(1, 2, type_id), "限行 ⇒ 不能作下一跳");

        // ④ type_id 不在 banned 里 ⇒ 目标/下一跳与「无限制」相同
        assert!(sim.change_target_admissible(1, 2, 7), "车型 7 未被限行 ⇒ 目标可用");
        assert!(sim.hop_admissible(1, 2, 7), "车型 7 未被限行 ⇒ 下一跳可用");
        assert!(sim.lane_open(1, 2), "出发不受任何限行影响");
    }

    /// 验收 3 第 1 条（AC3-1）消费点 ①：关闭车道后 `try_spawn` 不再选它。
    ///
    /// 两条断言互为对照（单条都无法区分「接线了」与「恒不选」）：
    /// - 关掉 3 条车道里的 2 条 ⇒ 仍能投放，且**落在唯一开着的那条**；
    /// - 3 条全关 ⇒ 返回 `false`（顺延，不 panic、不死循环）。
    #[test]
    fn closed_lane_is_not_a_departure_lane() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        for lane in [1, 2] {
            sim.lanes.set_open(1, lane, false);
        }
        assert!(sim.try_spawn(0, 1), "还有 lane3 可用 ⇒ 仍能投放");
        let lanes: Vec<i32> = sim.vehicles.values().map(|v| v.lane).collect();
        assert_eq!(lanes, vec![3], "只能落在唯一开放的车道上，实得 {lanes:?}");

        // 全关 ⇒ 无可用出发车道
        let mut sim = Simulator::new(predicate_net(), 0.1);
        for lane in [1, 2, 3] {
            sim.lanes.set_open(1, lane, false);
        }
        assert!(!sim.try_spawn(0, 1), "全部关闭 ⇒ 投放必须失败（顺延），不得 panic");
        assert!(sim.vehicles.is_empty(), "受阻投放不得产生任何车辆");
    }

    /// 验收 3 第 2 条（AC3-2）消费点 ②：关闭车辆**所在**车道 ⇒ 两侧都不许换。
    ///
    /// 对照组（同 fixture、不关任何车道）必须**两侧都可用**，否则本测试的
    /// 「红了」可能只是 fixture 造错（伪红）。
    #[test]
    fn closed_current_lane_blocks_both_change_directions() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        let road = sim.net.roads.get(&1).cloned().expect("边 1 在网");

        // 对照组：未关闭时左邻是想去的方向（无下一路段 ⇒ 两候选同优先级 ⇒ 左优先）
        let open_pick = sim.preferred_change_lane(sim.vehicles.get("v").expect("车在网"), &road);
        assert_eq!(open_pick, Some(1), "前置对照：当前车道开放时应能选到左邻 lane1");

        // 关闭当前车道 ⇒ 一个方向都不许换
        sim.lanes.set_open(1, 2, false);
        let closed_pick = sim.preferred_change_lane(sim.vehicles.get("v").expect("车在网"), &road);
        assert_eq!(
            closed_pick, None,
            "当前车道关闭 ⇒ 两侧都不可换（LaneDto.isLeftLaneChangeAllowed:114 判的是当前车道），实得 {closed_pick:?}"
        );
    }

    /// **TD-150**：主决策链（`lc_forced_intent`）也必须在当前车道被关闭时封死两个方向。
    ///
    /// T-306 只把「当前车道开闭」接到 `preferred_change_lane`（adjustSpeed 路径）上，
    /// 主决策链漏了 ⇒ `setLaneState` 关掉本车道后仍能换出（批次 86 审计 C3）。
    ///
    /// 判据是**确定性计数**，不依赖概率闸门的 50% 抛硬币：
    /// - 对照组（车道开放）：强制钩子进入目标选择且**不**落「两侧方向都不可用」；
    /// - 关闭组：进入目标选择的步数 = 「两侧方向都不可用」的步数（每一步都无目标），且车没换道。
    /// 未接线时关闭组的 `lc_nt_mand` 恒 0（目标照常选出） ⇒ 本测试必红。
    #[test]
    fn closed_current_lane_blocks_lane_change_decision() {
        // 对照组：未关车道 ⇒ 目标选择选得出（`lc_nt_mand` 是「两侧方向都不可用」，应为 0）
        let mut open = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut open, "v1", 1, 1, 100.0);
        open.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        for _ in 0..5 {
            open.step();
        }
        assert!(
            open.stats.lc_try_mand > 0,
            "前置对照失败：强制钩子应进入目标选择，否则本断言不具证伪力"
        );
        assert_eq!(
            open.stats.lc_nt_mand, 0,
            "对照组：邻道方向可用 ⇒ 不得落「两侧方向都不可用」"
        );

        // 关闭当前车道 ⇒ 主决策链每步都「无目标」，车留在原车道
        let mut closed = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut closed, "v1", 1, 1, 100.0);
        closed.vehicles.get_mut("v1").expect("车在网").final_target_lane = Some(3);
        closed.lanes.set_open(1, 1, false);
        for _ in 0..5 {
            closed.step();
        }
        assert!(
            closed.stats.lc_try_mand > 0,
            "前置：关闭车道不改变「进入目标选择」这一步（意愿仍被点亮）"
        );
        assert_eq!(
            closed.stats.lc_nt_mand, closed.stats.lc_try_mand,
            "当前车道关闭 ⇒ 每次目标选择都必须落到「两侧方向都不可用」（LaneDto 第一道闸），\
             实得 lc_nt_mand={} / lc_try_mand={}",
            closed.stats.lc_nt_mand, closed.stats.lc_try_mand
        );
        assert_eq!(
            closed.vehicles["v1"].lane, 1,
            "当前车道关闭 ⇒ 车不得换道（仍在 lane1）"
        );
    }

    /// 验收 3 第 3 条（AC3-3）消费点 ③：**关闭目标车道后仍能换进去**（复刻原版 O5 实测）。
    ///
    /// 这是本票最反直觉的一条。`LC2013ModelImpl.getTargetLane:324-500` 只调
    /// `isVehicleTypeAllowed`（查限行列表），**根本不查目标车道的 `isAvailable`**。
    ///
    /// 同一条测试里有两条断言构成对照，证明消费点 ③ 的闸门**只查限行、不查开闭**：
    /// - 关闭 lane1 ⇒ 仍选得到 lane1（若闸门也查 open 则变 lane3 ⇒ 红）；
    /// - 限行 lane1 的车型 3 ⇒ 跳过去选 lane3（证明闸门真的在查限行，不是恒放行）。
    #[test]
    fn closed_target_lane_still_accepts_a_lane_change() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        let road = sim.net.roads.get(&1).cloned().expect("边 1 在网");
        let v = sim.vehicles.get("v").expect("车在网").clone();

        sim.lanes.set_open(1, 1, false);
        assert_eq!(
            sim.preferred_change_lane(&v, &road),
            Some(1),
            "关闭目标车道 lane1 ⇒ 仍选得到它（O5 实测：关闭后 300 帧内仍有 6 辆车进入）"
        );

        // 对照：同一个目标车道改成「限该车型」⇒ 闸门必须把它滤掉，改选 lane3
        sim.lanes.set_banned_types(1, 1, vec![3]);
        assert_eq!(
            sim.preferred_change_lane(&v, &road),
            Some(3),
            "目标车道限行车型 3 ⇒ 只能用 lane3（证明闸门查限行，不是恒放行）"
        );
    }

    /// **T-311 / TD-49 核心 AC**：限行必须约束**真实换道目标选择**（增益分支），
    /// 而不只是 `preferred_change_lane`（那只是 `adjustSpeed` 的减速探测）。
    ///
    /// **缺陷回顾**：修前 `change_target_admissible` 的唯一生产调用点在
    /// `preferred_change_lane`，而该函数唯一生产调用点是 `:2915` 的
    /// `adjustSpeed` 强制减速探测分支。真实目标选择 `pick_mandatory_target` /
    /// `pick_gain_target` 都不查限行 ⇒ 被限行的车道照样能换进去。
    ///
    /// 源码依据 `LC2013ModelImpl.getTargetLane:584-585`：
    /// ```java
    /// boolean left  = isLeftLaneRight  && isAllowLeftLaneChange  && !isLeftLaneObstructed  && isVehicleTypeAllowedInLeftLane;
    /// boolean right = isRightLaneRight && isAllowRightLaneChange && !isRightLaneObstructed && isVehicleTypeAllowedInRightLane;
    /// ```
    /// ⇒ 限行被并入 `left`/`right` **布尔量**，之后 `:586-619` 的整个增益级联都基于它
    /// ⇒ 被限行的一侧在该分支里**没有任何回退机会**（与强制分支的分层语义不同）。
    ///
    /// 式中两个 `!is*LaneObstructed` 项**本实现不建模**：原版里它们恒 `true`
    /// （数据链双向断链 ⇒ 恒 false 是契约，见 `PROJECT_REFERENCE.md` §4 #34），
    /// 故本测试只钉「方向可用 + 限行」这两项，与源码逐字等价。
    ///
    /// 判据：把目标车道对本车型限行后，`pick_gain_target` 必须报告该侧不可用；
    /// 而不限行时同场景必须能选到该侧（对照，防伪红）。
    #[test]
    fn banned_lane_is_not_a_gain_change_target() {
        let type_id = VehicleParams::default().type_id;
        assert_eq!(type_id, 3, "前置：默认车型 id 取自 XML");

        let build = || {
            let mut sim = Simulator::new(predicate_net(), 0.1);
            put_car(&mut sim, "v", 1, 2, 100.0);
            sim
        };
        let v = |sim: &Simulator| sim.vehicles.get("v").expect("车在网").clone();
        let index = |sim: &mut Simulator| sim.build_lane_index();

        // ① 对照：不限行 ⇒ 左侧（lane1）是可用的增益目标
        let mut sim = build();
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx);
        assert_eq!(
            choice,
            GainChoice::Side(-1),
            "不限行时左侧必须有增益目标（对照；若这里就失败说明 fixture 造错）"
        );

        // ② 限行 lane1 的车型 3 ⇒ 左侧不再是增益目标（修前这里仍是 Side(-1) ⇒ 必红）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx);
        assert_ne!(
            choice,
            GainChoice::Side(-1),
            "被限行的车道不得成为增益换道目标（源码 getTargetLane:584-585 把限行并入 left/right）"
        );
        // 原因归类：本 fixture 里右侧本来就不传（right_ok=false）⇒ 限行左侧后两侧皆不可用
        // ⇒ 按既有口径归 `BothBlocked`（`classify_gain_target` 的 `!left_ok && !right_ok` 分支）。
        assert_eq!(
            choice,
            GainChoice::NoTarget(GainNoTargetReason::BothBlocked),
            "左侧被限行且右侧本不可用 ⇒ 两侧皆不可用，归 BothBlocked，实得 {choice:?}"
        );

        // ②b 两侧方向都可传、只限行左侧 ⇒ 必须改选右侧（不得再选被限行的左侧）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, true, 10.0, 10.0, &idx);
        assert_eq!(
            choice,
            GainChoice::Side(1),
            "左侧被限行 ⇒ 即使左侧增益更高也必须改选右侧，实得 {choice:?}"
        );

        // ②c 两侧方向都可传、只限行左侧、右侧**无意愿** ⇒ 归 DirNotAllowed
        //（区分「方向不可用」与「两侧皆不可用」，与既有计数器口径一致）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![type_id]);
        let car = v(&sim);
        let idx = index(&mut sim);
        let choice = decide_gain_for_test(&sim, &car, true, true, 10.0, 0.0, &idx);
        assert_ne!(choice, GainChoice::Side(-1), "限行左侧后不得选左");
        assert_eq!(
            choice,
            GainChoice::NoTarget(GainNoTargetReason::DirNotAllowed),
            "左侧被限行、右侧可用但无意愿 ⇒ 归 DirNotAllowed，实得 {choice:?}"
        );

        // ③ 限行的若是**别的**车型 ⇒ 本车型仍可换入（防过度限制）
        let mut sim = build();
        sim.lanes.set_banned_types(1, 1, vec![7]);
        let car = v(&sim);
        let idx = index(&mut sim);
        assert_eq!(
            decide_gain_for_test(&sim, &car, true, false, 10.0, 0.0, &idx),
            GainChoice::Side(-1),
            "只限行车型 7 时车型 3 仍可换入 lane1"
        );
    }

    /// **T-311**：强制分支**不受**限行影响（源码 `:338-345` 不查限行）。
    ///
    /// 这是本票**故意不做**的那一半 —— 原诊断说「强制分支也该查」是错的，
    /// 源码在那一段只判 `finalTargetLaneId` 方向，不调 `isVehicleTypeAllowed`。
    /// 本测试把「不做」这件事锁死，防止后来者「顺手补全」而偏离源码。
    #[test]
    fn banned_lane_is_still_a_mandatory_change_target() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "v", 1, 2, 100.0);
        sim.lanes.set_banned_types(1, 1, vec![type_id]);

        // 强制分支：left_ok/right_ok 由方向可用性给出，不看限行
        let car = sim.vehicles.get("v").expect("车在网").clone();
        let idx = sim.build_lane_index();
        let picked = decide_mandatory_for_test(&sim, &car, true, false, &idx);
        assert_eq!(
            picked,
            Some(1),
            "强制换道不看限行（getTargetLane:338-345 只判方向）⇒ 仍应选 lane1"
        );
    }

    /// TD-99：`FewerVehicles` 的**判别用例** —— 两个候选都直达下一路段、车辆数不同时，
    /// 强制换道必须选**车少**的那侧。
    ///
    /// **为什么走 `pick_mandatory_target` 而不是直调 `pick_lane_candidate`**：后者是纯函数层，
    /// 已有 5 条 `pick_lane_candidate_*` 用例覆盖。真正的缺口在「真实路径有没有把车辆数交进去」——
    /// 本函数的 `first_seen_candidates` 闭包一旦退化成 `|_| None`，
    /// `pick_lane_candidate` 会把 `None` 按「最多」处理（`LaneTieBreak::FewerVehicles` 的
    /// `vehicle_count.unwrap_or(usize::MAX)`）⇒ 两个候选全同分 ⇒ `min_by_key` 取首个。
    /// 纯函数层测试全绿，只有经过本函数才暴露。
    ///
    /// **稀疏侧必须摆在右（lane3）才是判别配置**：`first_seen_candidates` 的候选顺序是
    /// `[左邻, 右邻]`，`min_by_key` 遇等值取首个 ⇒ 若稀疏侧在左，正确结果 `Some(1)` 与
    /// 变异后的 `Some(1)` 撞在一起，用例恒绿（这正是 TD-99 记的两种常见写错法之一）。
    /// 所以下面**先**摆 5 辆在 lane1、1 辆在 lane3 并断言 `Some(3)`；再用镜像配置做对照，
    /// 防止把判据写成「恒取右」。
    ///
    /// **可达性前提**：`put_car` 造的车 `route` 为空 ⇒ `next_edge = None` ⇒ 两候选的
    /// `reaches_next` 都取 `true`（闭包里的 `unwrap_or(true)`）⇒ 优先级同分，
    /// 只剩车辆数这一层次级键在起作用。
    #[test]
    fn mandatory_target_prefers_the_less_crowded_side() {
        // 判别配置：lane1 挤（5 辆）、lane3 空（1 辆）⇒ 期望 Some(3)
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "me", 1, 2, 100.0);
        for pos in [50.0, 80.0, 110.0, 140.0, 170.0] {
            put_car(&mut sim, &format!("l1_{pos}"), 1, 1, pos);
        }
        put_car(&mut sim, "l3_50", 1, 3, 50.0);

        let car = sim.vehicles.get("me").expect("本车在网").clone();
        let idx = sim.build_lane_index();
        assert_eq!(
            decide_mandatory_for_test(&sim, &car, true, true, &idx),
            Some(3),
            "lane3 只有 1 辆、lane1 有 5 辆 ⇒ 必须选 lane3；\
             把闭包改成 `|_| None` 后两候选同分、退化成取首个候选 lane1 ⇒ 此处必红"
        );

        // 镜像对照：车辆数对调 ⇒ 必须选 lane1（防止判据被写成「恒取右」）
        let mut sim = Simulator::new(three_lane_net(), 0.1);
        put_car(&mut sim, "me", 1, 2, 100.0);
        put_car(&mut sim, "l1_50", 1, 1, 50.0);
        for pos in [50.0, 80.0, 110.0, 140.0, 170.0] {
            put_car(&mut sim, &format!("l3_{pos}"), 1, 3, pos);
        }
        let car = sim.vehicles.get("me").expect("本车在网").clone();
        let idx = sim.build_lane_index();
        assert_eq!(
            decide_mandatory_for_test(&sim, &car, true, true, &idx),
            Some(1),
            "对调后 lane1 只有 1 辆 ⇒ 必须选 lane1"
        );
    }

    /// 验收 3 第 4 条（AC3-4）消费点 ④：关闭目标车道后 `next_conn` 不再返回通向它的连接器。
    ///
    /// 判据取自源码两处：`Init.java:212`（关闭车道从连接表剔除）+
    /// `VehicleManagement.java:467`（`randomRoute` 查 `isAvailableForVehicleWithType`）。
    ///
    /// 两条分支都要盖到（`next_conn` 有「本车道直达」与「按目标路段兜底」两段）：
    /// - 兜底段：两条连接器 `1-1→2-1` / `1-2→2-2`，关掉 `(2,1)` ⇒ 兜底只能选 `to_lane=2`；
    /// - 唯一连接器：只有 `1-1→2-1` 时关掉 `(2,1)` ⇒ 返回 `None`。
    #[test]
    fn closed_lane_is_not_a_next_hop() {
        let type_id = VehicleParams::default().type_id;
        let mut net = Network::default();
        for edge in [1, 2] {
            net.roads.insert(edge, lc_road(edge, 300.0, 2));
        }
        for (from_lane, to_lane) in [(1, 1), (2, 2)] {
            net.connectors.push(Connector {
                from_edge: 1,
                from_lane,
                to_edge: 2,
                to_lane,
                node_id: 1,
                speed: 30.0,
                length: 20.0,
                link_index: 0,
                kind: ConnKind::Connection,
            });
        }
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);

        // 对照：未关闭时本车道直达 lane1 的那条
        assert_eq!(
            sim.next_conn(1, 1, &[2], type_id).map(|c| (c.to_edge, c.to_lane)),
            Some((2, 1)),
            "前置对照：本车道直达 lane1 的连接器"
        );

        sim.lanes.set_open(2, 1, false);
        assert_eq!(
            sim.next_conn(1, 1, &[2], type_id).map(|c| (c.to_edge, c.to_lane)),
            Some((2, 2)),
            "关闭 (2,1) ⇒ 兜底只能走通向 lane2 的连接器，绝不再通向 lane1"
        );

        // 唯一连接器分支：关掉它就没有下一跳
        let mut net = Network::default();
        for edge in [1, 2] {
            net.roads.insert(edge, lc_road(edge, 300.0, 2));
        }
        net.connectors.push(Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 30.0,
            length: 20.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        sim.lanes.set_open(2, 1, false);
        assert!(
            sim.next_conn(1, 1, &[2], type_id).is_none(),
            "唯一通向关闭车道的连接器必须被剔除 ⇒ 该车在此驶出路网（nextConnection == null）"
        );
    }

    /// 验收 4（AC4）：空覆盖层时三谓词恒 `true` —— 这是 G1 逐字节的结构性前提。
    ///
    /// 逐条扫路网里**每一条**真实车道（不是抽样一条），断言三个谓词全 `true`；
    /// 任何「默认把某类车道判成不可用」的实现（例如顺手加了紧急车道/加速车道判定）必红。
    #[test]
    fn empty_overlay_leaves_every_predicate_true_on_every_lane() {
        let type_id = VehicleParams::default().type_id;
        let sim = Simulator::new(highm_topology_net(true), 0.1);
        assert!(sim.lanes.is_empty(), "前置：新实例覆盖层为空");
        let mut checked = 0;
        for (&edge, road) in &sim.net.roads {
            for lane in 1..=road.lane_num as i32 {
                assert!(sim.lane_open(edge, lane), "edge={edge} lane={lane} 必须可出发");
                assert!(
                    sim.change_target_admissible(edge, lane, type_id),
                    "edge={edge} lane={lane} 必须可作换道目标"
                );
                assert!(
                    sim.hop_admissible(edge, lane, type_id),
                    "edge={edge} lane={lane} 必须可作下一跳"
                );
                checked += 1;
            }
        }
        assert_eq!(checked, 15, "fixture 共 15 条车道（5 路段 × 3 车道）");
    }

    /// 验收 7（AC7）Falsify：全部车道关闭时连续步进 —— 不 panic、不死循环、不产生车。
    ///
    /// 走的是生产路径 `step()`（不是直接调 `try_spawn`），因此同时盖住
    /// `activate_vehicles` 的「入口全阻 ⇒ 顺延」分支。
    #[test]
    fn falsify_all_lanes_closed_spawns_nothing_without_hanging() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 造真实需求：整秒放行（`activate_vehicles` 用 `time.round()` 取桶，第 10 步
        // 才跨到 time=1 ⇒ 消费桶 1）。给 1..=5 秒各 2 辆，确保 100 步（10 s）里有活干。
        for sec in 1..=5 {
            sim.demands[0].buckets.insert(sec, 2);
        }
        for lane in [1, 2, 3] {
            sim.lanes.set_open(1, lane, false);
        }
        for _ in 0..100 {
            sim.step();
        }
        assert!(sim.vehicles.is_empty(), "全部车道关闭 ⇒ 一辆车都投放不出去，实得 {:?}",
            sim.vehicles.keys().collect::<Vec<_>>());
        assert!(sim.deferred_total() > 0, "受阻投放必须记为顺延（不得静默丢弃）");
    }

    /// 验收 7（AC7）Falsify：车道号 0 / 负数 ⇒ 三谓词一律 `false`，不越界不 panic。
    ///
    /// 期望值来自语义（不存在车道 0 与负车道），不复用实现表达式。
    #[test]
    fn falsify_non_positive_lane_numbers_are_rejected() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 覆盖层里显式写入「0 号车道是开的」，确保拒绝理由是「车道不存在」而非「恰好没写」
        sim.lanes.set_open(1, 0, true);
        sim.lanes.set_banned_types(1, -1, Vec::new());
        for lane in [0, -1, -3, i32::MIN] {
            assert!(!sim.lane_open(1, lane), "lane={lane} 不存在 ⇒ 不可出发");
            assert!(!sim.change_target_admissible(1, lane, type_id), "lane={lane} 不存在 ⇒ 不可作目标");
            assert!(!sim.hop_admissible(1, lane, type_id), "lane={lane} 不存在 ⇒ 不可作下一跳");
        }
        // 超出车道数的正数同样不存在
        for lane in [4, 99, i32::MAX] {
            assert!(!sim.lane_open(1, lane), "lane={lane} 超出 lane_num ⇒ 不可出发");
            assert!(!sim.change_target_admissible(1, lane, type_id), "lane={lane} 超出 lane_num");
            assert!(!sim.hop_admissible(1, lane, type_id), "lane={lane} 超出 lane_num");
        }
    }

    /// **TD-52** 判别：存在性只认 XML 的 `laneNo` 集合，不认 `1..=lane_num` 区间（本路网两者恒同值）。
    #[test]
    fn lane_existence_follows_xml_lane_numbers_not_the_interval() {
        for (lane_numbers, absent, present) in [(vec![2], 1, 2), (vec![1, 3], 2, 1)] {
            let mut net = Network::default();
            let mut road = lc_road(1, 300.0, 2);
            road.lane_numbers = lane_numbers.clone();
            net.roads.insert(1, road);
            let sim = Simulator::new(net, 0.1);
            let road = sim.net.roads.get(&1).expect("合成网必有边 1");
            assert!(!crate::geom::lane_exists(road, absent), "{lane_numbers:?} 没有车道 {absent}");
            assert!(!sim.lane_exists(1, absent), "{lane_numbers:?} 没有车道 {absent}（区间口径）");
            assert!(crate::geom::lane_exists(road, present), "{lane_numbers:?} 有车道 {present}");
            assert!(sim.lane_exists(1, present), "{lane_numbers:?} 有车道 {present}");
        }
    }

    /// 验收 7（AC7）Falsify：`edge` 不在 `net.roads` ⇒ 三谓词一律 `false`。
    #[test]
    fn falsify_unknown_edge_is_rejected_by_all_predicates() {
        let type_id = VehicleParams::default().type_id;
        let mut sim = Simulator::new(predicate_net(), 0.1);
        // 覆盖层里给一条不存在的边写入「开的 + 无限行」，确保拒绝理由是「边不存在」
        sim.lanes.set_open(99, 1, true);
        for edge in [0, 2, 99, -1, i32::MIN, i32::MAX] {
            assert!(!sim.lane_open(edge, 1), "edge={edge} 不在网 ⇒ 不可出发");
            assert!(!sim.change_target_admissible(edge, 1, type_id), "edge={edge} 不在网 ⇒ 不可作目标");
            assert!(!sim.hop_admissible(edge, 1, type_id), "edge={edge} 不在网 ⇒ 不可作下一跳");
        }
    }

    /// 验收 7（AC7）Falsify：`banned` 含重复 / 负数 / `i32` 边界 ⇒ 行为确定（不受顺序与重复影响）。
    #[test]
    fn falsify_banned_types_with_duplicates_and_extremes_are_deterministic() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        sim.lanes.set_banned_types(1, 2, vec![3, 3, 3, -1, i32::MIN, i32::MAX]);
        assert!(!sim.change_target_admissible(1, 2, 3), "重复值不得让判定摇摆");
        assert!(!sim.change_target_admissible(1, 2, -1), "负车型 id 同样按成员判定");
        assert!(!sim.change_target_admissible(1, 2, i32::MIN), "i32::MIN 成员判定");
        assert!(!sim.change_target_admissible(1, 2, i32::MAX), "i32::MAX 成员判定");
        assert!(sim.change_target_admissible(1, 2, 0), "0 不在列表 ⇒ 放行");
        assert!(sim.change_target_admissible(1, 2, 4), "4 不在列表 ⇒ 放行");
        // 幂等：同样的查询再来一次结果不变（无内部状态被读改写）
        for type_id in [3, -1, i32::MIN, i32::MAX, 0, 4] {
            let first = sim.change_target_admissible(1, 2, type_id);
            let second = sim.change_target_admissible(1, 2, type_id);
            assert_eq!(first, second, "type_id={type_id} 两次查询必须一致");
        }
    }

    /// 验收 6（AC6）：关闭车道**不驱逐**已有车 —— 车辆继续沿原路径驶出。
    ///
    /// 源码依据 `ChangeEdgeState.java:34-44`（`setLaneOpen` 只写 `Lane.isAvailable`
    /// 并重建连接表，**不碰** `laneVehicleNum`）+ O5 实测（`ids_original_surviving`
    /// 在关闭后仍为 `["1_22_1"]`）。
    #[test]
    fn closing_a_lane_does_not_evict_its_vehicles() {
        let mut sim = Simulator::new(predicate_net(), 0.1);
        put_car(&mut sim, "stay", 1, 2, 50.0);
        sim.lanes.set_open(1, 2, false);
        sim.step();
        let v = sim.vehicles.get("stay").expect("关闭车道不得删除在网车");
        assert_eq!((v.edge, v.lane), (1, 2), "不得把车挪到别的车道");
        assert!(v.pos > 50.0, "车辆必须继续沿原路径前进，实得 pos={}", v.pos);
    }

    // ============ T-412 采集点接线：位移段钩子 + `reset()` 重建 ============
    //
    // 期望值来源（不复用实现表达式）：
    // - 位移用**本步** `next_speed`、秒键 = 步后整秒：`spec.md` §6.5「速度值」/「秒键」两行；
    // - 半开区间 `[start, end)` 与桶内全遍历：`UpdateVehicleLocation.java:436-453`；
    // - `reset()` 整表重建（样本归零、不累积）：`CONSENSUS.md` §2.2 推论 A
    //   （原版每次 `start` → `Init.initDataCapture` 造全新实体）。
    //
    // 全部 hermetic：内联合成路网 + 手搓采集点定义，**不读 `runs/`**、不连网络。

    // ---- T-003 可控 seed（ADR-001 方案 B）：parse_seed 与 SimConfig::seed 三态 ----

    /// **TD-178 候选集锁**：`cars_on_edge` / `cars_on_lane` 是路段/车道停驶与数量统计的
    /// **唯一候选集定义**，且 `cars_on_lane` 必须**严格是** `cars_on_edge` 里同 lane 的子集。
    ///
    /// 布置（合成两路网，4 辆车）：
    /// - `a`：(edge 1, lane 1) 路段相位；
    /// - `b`：(edge 1, lane 2) 路段相位（同边不同 lane）；
    /// - `c`：(edge 2, lane 1) 路段相位（不同边）；
    /// - `conn`：(edge 1, lane 1) **连接器相位**（`conn: Some`、`pos < 0`）⇒ 不计入任何候选集。
    ///
    /// 手算：`cars_on_edge(1)` = {a, b}（2 辆）；`cars_on_lane(1, 1)` = {a}（1 辆）。
    /// **可失败性**：`cars_on_lane` 漏掉 lane 过滤 ⇒ 得 2 ⇒ 红；候选集漏掉 `on_road_phase`
    /// 过滤 ⇒ `cars_on_edge(1)` 得 3 ⇒ 红。
    #[test]
    fn cars_on_lane_is_subset_of_cars_on_edge() {
        let mut net = Network::default();
        net.roads.insert(1, straight_road_t102(1, 100.0, 2));
        net.roads.insert(2, straight_road_t102(2, 100.0, 2));
        net.edge_order = vec![1, 2];
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "a", 1, 1, 10.0);
        put_car(&mut sim, "b", 1, 2, 10.0);
        put_car(&mut sim, "c", 2, 1, 10.0);
        put_car(&mut sim, "conn", 1, 1, -5.0);
        sim.vehicles.get_mut("conn").expect("车在网").conn = Some(Conn {
            from_edge: 1,
            from_lane: 1,
            to_edge: 1,
            to_lane: 1,
            len: 20.0,
        });

        let mut on_edge: Vec<&str> = sim.cars_on_edge(1).map(|v| v.id.as_str()).collect();
        on_edge.sort_unstable();
        assert_eq!(
            on_edge,
            vec!["a", "b"],
            "edge 1 的路段相位车 = {{a, b}}（连接器相位车不计入）"
        );
        assert_eq!(sim.cars_on_edge(1).count(), 2);
        let mut on_lane: Vec<&str> = sim.cars_on_lane(1, 1).map(|v| v.id.as_str()).collect();
        on_lane.sort_unstable();
        assert_eq!(on_lane, vec!["a"], "lane (1,1) 的路段相位车 = {{a}}");
        assert_eq!(sim.cars_on_lane(1, 1).count(), 1);
        // 另一 lane / 另一 edge 各 1 辆（证明过滤不是恒空或恒满）
        assert_eq!(sim.cars_on_lane(1, 2).count(), 1);
        assert_eq!(sim.cars_on_edge(2).count(), 1);
    }

    /// **T-128D**：投放流水线的选道段 —— 两条路径**共用同一条选道公式**，但
    /// **seed 派生有意不同**（默认路径混入 `next_id`，栈路径直接取 `self.rng`）。
    ///
    /// 夹具：两车道直线路、入口全空（可用车道 = `[1, 2]`，`pick = floor(u × 2)`）。
    /// 两条路径都把 `sim.rng` / `sim.next_id` 设成同一初值（`next_id = 1` 取「已投放过
    /// 一辆」的常态；`next_id = 0` 时两路 seed 恰相等，无判别力）。
    ///
    /// 期望值来自**测试内独立复刻**的 `lcg` 三行算术并手算到字面量（不用被测函数反算）：
    /// - `rng = 0x1234_5678_9ABC_DEF0` 的一跳 draw `u = 0.6323331450112164` ⇒ `floor(u×2) = 1`
    ///   ⇒ **栈路径选 lane 2**，写回 rng `= 0xA1E0_95C2_DEE3_C17F`；
    /// - 默认路径 seed `= rng ^ (1 × 0x9E37_79B9_7F4A_7C15)` 的 draw `u = 0.38855033041909337`
    ///   ⇒ `floor(u×2) = 0` ⇒ **选 lane 1**，写回 rng `= 0x6378_08D3_89DA_BE90`。
    ///
    /// 可失败性：默认路径去掉 `next_id` 混入（`let seed = seed_after_type;`）⇒ 默认路径落到
    /// lane 2 且 rng 写回 `0xA1E0…` ⇒ 本条红。
    #[test]
    fn spawn_pipeline_lane_pick_shares_formula_but_seeds_differ_by_path() {
        const RNG: u64 = 0x1234_5678_9ABC_DEF0;
        const RNG_AFTER_DEFAULT: u64 = 0x6378_08D3_89DA_BE90;
        const RNG_AFTER_PLANNED: u64 = 0xA1E0_95C2_DEE3_C17F;

        // 默认路径（计数模型）：`try_spawn`
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        sim.rng = RNG;
        sim.next_id = 1;
        assert!(sim.try_spawn(0, 1), "前置：入口空");
        let (id, v) = sim.vehicles.iter().next().expect("应有 1 辆");
        assert_eq!(id, "1_1_1", "id = {{路段}}_{{next_id}}_1（next_id 初值 1）");
        assert_eq!(v.lane, 1, "默认路径 seed 混入 next_id ⇒ 抽到 lane 1（手算）");
        assert_eq!(sim.rng, RNG_AFTER_DEFAULT, "选道消费一跳后写回 self.rng");

        // 栈路径（`LS_DEMAND_STACK`）：`try_spawn_planned` 经 `activate_vehicles` 驱动
        let mut sim = Simulator::new_with_config(
            straight_net(1, 300.0, 2, 0.0),
            0.1,
            &config_with(&[("LS_DEMAND_STACK", Some("1"))]),
        );
        sim.rng = RNG;
        sim.next_id = 1;
        sim.demands[0].stacks.insert(
            5,
            vec![PlannedVehicle {
                planned_time: 5,
                index: 1,
                vehicle_type: VehicleType::default(),
            }],
        );
        sim.time = 5.0;
        sim.activate_vehicles();
        let (id, v) = sim.vehicles.iter().next().expect("应有 1 辆");
        assert_eq!(id, "1_5_1", "id = {{路段}}_{{计划秒}}_{{桶内序号}}");
        assert_eq!(v.lane, 2, "栈路径 seed 直接取 self.rng ⇒ 抽到 lane 2（手算）");
        assert_eq!(sim.rng, RNG_AFTER_PLANNED, "选道消费一跳后写回 self.rng");
    }

    /// **T-128E**：车辆出生入口的两来源差异锁（`insert_external_vehicle` vs 自然投放）。
    ///
    /// 两者共用同一张 `vehicles` 表与同一套公共默认值（`accel`/`distance`/换道增益全 0、
    /// `willing`/`mandatory` false、`inject_next_speed`/`final_target_lane` None、`route_map` 空、
    /// `route_edge = Unset`、`ped_stopped_frame_count` 0、`frozen` false、`edge_enter_time = self.time`），
    /// 但 4 组字段**有意不同**：
    ///
    /// | 字段 | 外部注入 | 自然投放 |
    /// |---|---|---|
    /// | `conn_t0` | `self.time`（= 3.0） | 0.0 |
    /// | `speed` / `last_speed` | `normSpeed` / 0.0 | 初速（< normSpeed）/ 同初速 |
    /// | `spawn_hold` | `Injected(INJECT_SPAWN_HOLD_STEPS)` | `NaturalSpawn(cfg.spawn_hold_steps)` |
    /// | `veh_stats` / `entrance_t` / 入场计数 | 条目建、`edges` 空、不计数 | 写 `edges[1].entrance_t = Some(3.0)` 且计数 +1 |
    ///
    /// 期望值来源：`VehicleParams::default().norm_speed`（XML 家用小轿车 `normSpeed`）、
    /// `INJECT_SPAWN_HOLD_STEPS`（= 4）、`cfg.spawn_hold_steps` 默认值（同一常量）；
    /// 「初速 < normSpeed」是定性方向（入口前车 15 m / 7 m/s 时二分解 ≈ 4.60 m/s，
    /// 逐点数值由 `safe_init_speed_matches_java_reference_pointwise` 独立锁）。
    ///
    /// 可失败性：`birth_vehicle` 里 `last_speed: args.last_speed` → `last_speed: args.speed`
    /// 或 `conn_t0: args.conn_t0` → `conn_t0: 0.0` ⇒ 外部车的对应断言红。
    #[test]
    fn birth_sources_share_defaults_but_keep_documented_differences() {
        let params = VehicleParams::default();
        let mut sim = Simulator::new(straight_net(1, 300.0, 1, 0.0), 0.1);
        sim.time = 3.0;
        // 入口前车：pos 15 ⇒ `entry_clear` 仍放行（15 − 0.5×(5+5) = 10，不 < SEEN_DISTANCE 10）；
        // `safe_init_speed` 看到它 ⇒ 自然投放初速 < normSpeed。
        put_car(&mut sim, "lead", 1, 1, 15.0);
        sim.vehicles.get_mut("lead").expect("前车在网").speed = 7.0;

        // 自然投放（`try_spawn` → `commit_natural_spawn` → `birth_vehicle`）
        assert!(sim.try_spawn(0, 1), "前置：入口可投放");
        // 外部注入（`insert_external_vehicle` → `birth_vehicle`）
        sim.insert_external_vehicle("ext", &params, Landing::on_road(1, 1, 100.0));

        let nat = sim.vehicles.get("1_0_1").expect("自然车 id = {路段}_{next_id}_1");
        let ext = sim.vehicles.get("ext").expect("外部车在网");

        // —— 差异组 ——
        assert_eq!(nat.conn_t0, 0.0, "自然投放 conn_t0 = 0.0");
        assert_eq!(ext.conn_t0, 3.0, "外部注入 conn_t0 = self.time");
        assert_eq!(ext.speed, params.norm_speed, "外部注入初速 = normSpeed（不走 safe_init_speed）");
        assert_eq!(ext.last_speed, 0.0, "外部注入 lastSpeed = 0");
        assert!(
            nat.speed < params.norm_speed,
            "自然投放初速走 safe_init_speed（入口有前车 15 m / 7 m/s）⇒ {} 应 < {}",
            nat.speed,
            params.norm_speed
        );
        assert_eq!(nat.last_speed, nat.speed, "自然投放 lastSpeed = 初速");
        assert_eq!(
            nat.spawn_hold,
            SpawnHold::NaturalSpawn(sim.cfg.spawn_hold_steps),
            "自然投放：NaturalSpawn(cfg.spawn_hold_steps)"
        );
        assert_eq!(
            ext.spawn_hold,
            SpawnHold::Injected(INJECT_SPAWN_HOLD_STEPS),
            "外部注入：Injected(INJECT_SPAWN_HOLD_STEPS)"
        );

        // veh_stats / entrance_t / 入场计数
        let nat_stat = sim.veh_stats.get("1_0_1").expect("自然车统计条目出生即建");
        assert_eq!(
            nat_stat.edges.get(&1).and_then(|e| e.entrance_t),
            Some(3.0),
            "自然投放写 edges[1].entrance_t = Some(current_time)"
        );
        assert_eq!(
            sim.time_entrance_vehicle_count(1).values().sum::<u32>(),
            1,
            "自然投放记一次入场计数"
        );
        let ext_stat = sim.veh_stats.get("ext").expect("外部车统计条目出生即建");
        assert!(ext_stat.edges.is_empty(), "外部注入不写 entrance_t（edges 为空）");
        assert_eq!(
            sim.time_entrance_vehicle_count(1).values().sum::<u32>(),
            1,
            "外部注入不记入场计数"
        );

        // —— 相同默认组（两来源逐字段一致）——
        for (tag, v) in [("natural", nat), ("external", ext)] {
            assert_eq!(v.accel, 0.0, "{tag}: accel 默认 0");
            assert_eq!(v.distance, 0.0, "{tag}: distance 默认 0");
            assert_eq!(
                (v.left_speed_gain, v.left_space_gain, v.right_speed_gain, v.right_space_gain),
                (0.0, 0.0, 0.0, 0.0),
                "{tag}: 换道增益四项默认 0"
            );
            assert!(!v.willing && !v.mandatory, "{tag}: 意愿/强制默认 false");
            assert_eq!(v.inject_next_speed, None, "{tag}: 无注入速度");
            assert_eq!(v.final_target_lane, None, "{tag}: 无目标车道");
            assert!(v.route_map.is_empty(), "{tag}: 无路径计划覆盖");
            assert_eq!(v.route_edge, RouteEdge::Unset, "{tag}: routeEdge 未改写");
            assert_eq!(v.ped_stopped_frame_count, 0, "{tag}: 行人停驶计数默认 0");
            assert!(!v.frozen, "{tag}: 未冻结");
            assert_eq!(v.edge_enter_time, 3.0, "{tag}: edge_enter_time = self.time");
            assert_eq!(v.route, Vec::<i32>::new(), "{tag}: route = route_for(1) = []");
            assert_eq!(v.params.type_id, params.type_id, "{tag}: 车型参数同源");
        }
        assert!(sim.departed_tick.contains(&"1_0_1".to_string()), "自然车进 departed_tick");
        assert!(sim.departed_tick.contains(&"ext".to_string()), "外部车进 departed_tick");
    }

    /// 连接器查询测试用三路段网（边 1/2/3，各 2 车道，300 m）。
    fn conn_query_net() -> Network {
        let mut net = Network::default();
        for e in [1, 2, 3] {
            net.roads.insert(e, straight_road_t102(e, 300.0, 2));
        }
        net.edge_order = vec![1, 2, 3];
        net
    }

    /// 摆一辆在连接器上的车：从 `(from_edge, from_lane)` 到 `(to_edge, to_lane)`，连接器长
    /// `len`、已推进 `progress`（`pos = progress − len`，与生产口径一致）。
    fn put_conn_car(
        sim: &mut Simulator,
        id: &str,
        from_edge: i32,
        from_lane: i32,
        to_edge: i32,
        to_lane: i32,
        len: f64,
        progress: f64,
    ) {
        put_car(sim, id, to_edge, to_lane, progress - len);
        let v = sim.vehicles.get_mut(id).expect("车在网");
        v.conn = Some(Conn { from_edge, from_lane, to_edge, to_lane, len });
    }

    /// **T-128F**：`conn_leader` 走 `LaneIndex` 连接器占位后的三条口径。
    ///
    /// 构型（连接器长 10，车长默认 5 ⇒ 半车长之和 5）：
    /// - `me` 在 `(1,1)→(3,1)` 进度 6（`pos = −4`）；
    /// - `front` 同连接器进度 8（`pos = −2`，speed 9.0）⇒ `gap = (8−6) − 5 = −3`；
    /// - `behind` 同连接器进度 2（`pos = −8`）；
    /// - `other` **另一条**连接器 `(2,1)→(3,1)` 进度 9（`pos = −1`，speed 13.0）⇒ 必须被过滤；
    /// - `down` 下游车道 `(3,1)` 的路段车（`conn = None`，pos 20，speed 11.0）⇒ 不在连接器占位里。
    ///
    /// 判据：① 只取同连接器、`p > progress` 的最近者（`other` 更靠前但被滤掉，且「换到 `other`
    /// 自己的连接器查它」能命中作对照）；② 排除 `me`（进度 4 查询时 `me` 是最近的 `p > 4` 者，
    /// 必须跳过后取 `front`）；③ 无同连接器前车（进度 10）⇒ `None`，回落输入 `leader_in_lane`
    /// 仍读下游车（`gap = 20 − 0 − 5 = 15`，`rest = 10 − 10 = 0`）。
    #[test]
    fn conn_leader_index_filters_same_connector_excludes_me_and_leaves_downstream_to_fallback() {
        let mut sim = Simulator::new(conn_query_net(), 0.1);
        put_conn_car(&mut sim, "me", 1, 1, 3, 1, 10.0, 6.0);
        put_conn_car(&mut sim, "front", 1, 1, 3, 1, 10.0, 8.0);
        put_conn_car(&mut sim, "behind", 1, 1, 3, 1, 10.0, 2.0);
        put_conn_car(&mut sim, "other", 2, 1, 3, 1, 10.0, 9.0);
        put_car(&mut sim, "down", 3, 1, 20.0);
        sim.vehicles.get_mut("front").expect("车在网").speed = 9.0;
        sim.vehicles.get_mut("other").expect("车在网").speed = 13.0;
        sim.vehicles.get_mut("down").expect("车在网").speed = 11.0;
        let index = sim.build_lane_index();
        let my_len = 5.0;

        // ① 同连接器、`p > progress` 的最小 p 者 = `front`（`other` 在另一条连接器上被滤掉）
        let (gap, speed, pred_decel) =
            sim.conn_leader(&index, 1, 1, 6.0, my_len, "me").expect("同连接器前车 front 应命中");
        assert!((gap - (-3.0)).abs() < 1e-9, "gap = (8−6) − 0.5×(5+5) = −3，实际 {gap}");
        assert_eq!(speed, 9.0, "前车速度取 front 的 9.0（不是 other 的 13.0）");
        assert_eq!(pred_decel, VehicleParams::default().max_decel, "前车 maxDecel 取默认车型值");

        // 对照：换到 `other` 自己的连接器 `(2,1)` 查 ⇒ 命中 `other`（证明 ① 不是索引里没有它）
        let (gap_o, speed_o, _) =
            sim.conn_leader(&index, 2, 1, 0.0, my_len, "me").expect("(2,1) 上应有 other");
        assert!((gap_o - 4.0).abs() < 1e-9, "gap = (9−0) − 0.5×(5+5) = 4，实际 {gap_o}");
        assert_eq!(speed_o, 13.0, "前车速度取 other 的 13.0");

        // ② 排除 me：进度 4 查询时 `me`(6) 是最近的 p>4 者，必须跳过 ⇒ 取 `front`(8)
        let (gap2, speed2, _) =
            sim.conn_leader(&index, 1, 1, 4.0, my_len, "me").expect("排除 me 后应取 front");
        assert!((gap2 - (-1.0)).abs() < 1e-9, "gap = (8−4) − 5 = −1，实际 {gap2}");
        assert_eq!(speed2, 9.0, "跳过 me（默认 speed 20.0）后取 front 的 9.0");

        // ③ 无同连接器前车（同连接器最前 `front` 在 8 ≤ 10）⇒ None，调用方回落下游车道
        assert!(
            sim.conn_leader(&index, 1, 1, 10.0, my_len, "me").is_none(),
            "进度 10 之后同连接器无车 ⇒ None（不得把下游路段车当同连接器前车）"
        );
        let (g, s, _) = sim.leader_in_lane(&index, 3, 1, 0.0, "me").expect("回落：下游车道应有车");
        let rest = 10.0 - 10.0;
        assert!((g + rest - 15.0).abs() < 1e-9, "回落 gap = 20 − 0 − 5 + 0 = 15，实际 {}", g + rest);
        assert_eq!(s, 11.0, "回落前车速度取 down 的 11.0");
    }

    /// **T-128F**：`conn_tail_progress` 走 `LaneIndex` 连接器占位后的口径：
    /// 同连接器最小进度、排除 `me`、异连接器不计、无车 `INFINITY`、非法 `len` 兜底 0。
    ///
    /// 构型：`(1,1)` 上 `a`=2.0 / `b`=5.0 / `me`=0.0；`(2,1)` 上 `other`=0.1；
    /// `(4,1)` 上 `bad` 的 `len = −5`、`pos = 3.0`（`conn_progress` 非法 len 兜底为 0）。
    #[test]
    fn conn_tail_progress_index_takes_min_same_connector_skips_me_and_handles_illegal_len() {
        let mut sim = Simulator::new(conn_query_net(), 0.1);
        put_conn_car(&mut sim, "a", 1, 1, 3, 1, 10.0, 2.0);
        put_conn_car(&mut sim, "b", 1, 1, 3, 1, 10.0, 5.0);
        put_conn_car(&mut sim, "me", 1, 1, 3, 1, 10.0, 0.0);
        put_conn_car(&mut sim, "other", 2, 1, 3, 1, 10.0, 0.1);
        put_conn_car(&mut sim, "bad", 4, 1, 3, 1, -5.0, 3.0);
        let index = sim.build_lane_index();

        assert_eq!(
            sim.conn_tail_progress(&index, 1, 1, "me"),
            2.0,
            "同连接器最小进度 = a(2.0)；other 在另一连接器、bad 在 (4,1) 都不计"
        );
        assert_eq!(
            sim.conn_tail_progress(&index, 1, 1, "nobody"),
            0.0,
            "me 不再被排除时，最小进度是 me 自己的 0.0"
        );
        let other_tail = sim.conn_tail_progress(&index, 2, 1, "nobody");
        assert!(
            (other_tail - 0.1).abs() < 1e-9,
            "异连接器独立统计（other = 0.1，经 pos=−9.9 往返有 3.6e-16 舍入），实际 {other_tail}"
        );
        let empty = sim.conn_tail_progress(&index, 9, 9, "me");
        assert_eq!(empty, f64::INFINITY, "无车连接器 ⇒ INFINITY");
        assert_eq!(
            sim.conn_tail_progress(&index, 4, 1, "me"),
            0.0,
            "非法 len（−5）兜底为进度 0（不 panic、不出 NaN）"
        );
        assert_eq!(Simulator::conn_progress(3.0, -5.0), 0.0, "口径自检：conn_progress 非法 len ⇒ 0");
    }

    /// **T-128F**：相等进度平局按**索引序（rank = id 字典序）**确定性打破。
    ///
    /// 夹具：同连接器 `(1,1)→(3,1)`、进度同为 2 的两辆车，只有 speed / 车长不同（让「选中谁」
    /// 可观察）：
    /// - `aa`：speed 3.0、length 4.0 ⇒ 若选中，`gap = (2−0) − 0.5×(5+4) = −2.5`；
    /// - `bb`：speed 7.0、length 5.0 ⇒ 若选中，`gap = (2−0) − 0.5×(5+5) = −3.0。
    ///
    /// 判据：两车都在时选 `aa`（rank 最小）；只摆 `bb` 时选 `bb`（证明选择随车表变化，
    /// 不是恒取 `aa` 或恒取先插入者）。
    ///
    /// 可失败性：把 `conn_lists` 排序的 `a.1.cmp(&b.1)` 改成 `b.1.cmp(&a.1)` ⇒ 两车都在时
    /// 选 `bb`（speed 7.0、gap −3.0）⇒ 第一条断言红。
    #[test]
    fn conn_leader_tie_at_equal_progress_resolves_by_rank() {
        let build = |with_aa: bool| -> (Simulator, LaneIndex) {
            let mut sim = Simulator::new(conn_query_net(), 0.1);
            put_conn_car(&mut sim, "me", 1, 1, 3, 1, 10.0, 0.0);
            if with_aa {
                put_conn_car(&mut sim, "aa", 1, 1, 3, 1, 10.0, 2.0);
                let v = sim.vehicles.get_mut("aa").expect("车在网");
                v.speed = 3.0;
                v.params.length = 4.0;
            }
            put_conn_car(&mut sim, "bb", 1, 1, 3, 1, 10.0, 2.0);
            sim.vehicles.get_mut("bb").expect("车在网").speed = 7.0;
            let index = sim.build_lane_index();
            (sim, index)
        };

        let (sim, index) = build(true);
        let (gap, speed, _) =
            sim.conn_leader(&index, 1, 1, 0.0, 5.0, "me").expect("两车同进度 ⇒ 应选中 aa");
        assert!((gap - (-2.5)).abs() < 1e-9, "选 aa：gap = 2 − 0.5×(5+4) = −2.5，实际 {gap}");
        assert_eq!(speed, 3.0, "相等进度取 rank 最小者 aa（speed 3.0），不是 bb（7.0）");

        let (sim_bb, index_bb) = build(false);
        let (gap_b, speed_b, _) =
            sim_bb.conn_leader(&index_bb, 1, 1, 0.0, 5.0, "me").expect("只有 bb ⇒ 应选中 bb");
        assert!((gap_b - (-3.0)).abs() < 1e-9, "选 bb：gap = 2 − 0.5×(5+5) = −3.0，实际 {gap_b}");
        assert_eq!(speed_b, 7.0, "只摆 bb 时选 bb");
    }

    // ============ T-129A（TD-199）：步内快照显式传值 + `step_ids` 只作步后外读/回收 ============

    /// **T-129A ①（BSM 消费者）**：`emit_bsms` 按**显式传入的 id 切片**发射，不读 `step_ids` 字段。
    ///
    /// 夹具：单条 300 m 直线路 + 启用 RSU（圆心取 `a` 的车表几何坐标、半径 100 m ⇒ 两车都在圆内）；
    /// 两车 `a`(10 m) 与 `b`(40 m) 同车道。**未跑 `step()`** ⇒ `step_ids` 字段为空。
    ///
    /// 期望值来源：`ids` 参数的字面量本身（手算：传 `["a"]` ⇒ 1 条、`vehicle_id == "a"`；
    /// 传 `["b", "a"]` ⇒ 再发 2 条且**按传入序**（非字典序，可判别「排序后发射」））。
    /// 可失败性：若实现忽略参数改读空的 `self.step_ids` ⇒ 第一次调用 0 条 ⇒ 首条断言红。
    #[test]
    fn emit_bsms_uses_explicit_ids_slice_not_step_ids_field() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        put_car(&mut sim, "a", 1, 1, 10.0);
        put_car(&mut sim, "b", 1, 1, 40.0);
        let (ax, ay) = sim.vehicle_sample("a").expect("a 在网").x_y();
        sim.net.rsu = Some(crate::network::Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: ax,
            y: ay,
            radius: 100.0,
            road_no: 1,
            enabled: true,
        });
        assert!(sim.step_ids.is_empty(), "前置：未跑 step() ⇒ 字段为空");

        // 空输入：空切片 ⇒ 一条都不发（不发散、不 panic）。
        sim.emit_bsms(&[]);
        assert!(sim.bsms_after(0).is_empty(), "空 id 切片 ⇒ 0 条 BSM");

        sim.emit_bsms(&["a".to_string()]);
        let sent: Vec<&str> = sim.bsms_after(0).iter().map(|b| b.vehicle_id.as_str()).collect();
        assert_eq!(sent, vec!["a"], "只传 a ⇒ 只发 a（忽略参数读空字段会得 0 条）");

        sim.emit_bsms(&["b".to_string(), "a".to_string()]);
        let more: Vec<&str> = sim.bsms_after(1).iter().map(|b| b.vehicle_id.as_str()).collect();
        assert_eq!(more, vec!["b", "a"], "传 [b, a] ⇒ 按传入序发两条（区别于排序后发射）");
    }

    /// **T-129A ①（边统计消费者）**：`stat_edge_time_series` 按**显式传入的 id 切片**统计，
    /// 不读 `step_ids` 字段。
    ///
    /// 夹具：两条互不相连的 300 m 直线路（边 1 / 边 2），`a` 在边 1、`b` 在边 2；
    /// 手工设 `a: speed 4.0 / accel 0.5`、`b: speed 9.0 / accel 2.0`。**未跑 `step()`**
    /// ⇒ `step_ids` 字段为空。只传 `["a"]`。
    ///
    /// 期望值（手算，单样本 ⇒ 均值即该样本）：边 1 = `(4.0, 0.5)`；边 2 未传入任何车 ⇒
    /// 无车口径 `(0.0, 0.0)`（不是 `-1`）。桶号 = `time_bucket(0.0)` = `0`。
    /// 可失败性：若实现忽略参数改读空的 `self.step_ids` ⇒ 边 1 落 `(0.0, 0.0)` ⇒ 断言红。
    #[test]
    fn stat_edge_time_series_uses_explicit_ids_slice_not_step_ids_field() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        put_car(&mut sim, "a", 1, 1, 10.0);
        put_car(&mut sim, "b", 2, 1, 10.0);
        {
            let a = sim.vehicles.get_mut("a").expect("a 在网");
            a.speed = 4.0;
            a.accel = 0.5;
            let b = sim.vehicles.get_mut("b").expect("b 在网");
            b.speed = 9.0;
            b.accel = 2.0;
        }
        assert!(sim.step_ids.is_empty(), "前置：未跑 step() ⇒ 字段为空");
        let bucket = Simulator::time_bucket(sim.current_time());
        assert_eq!(bucket, 0, "前置：时刻 0.0 ⇒ 桶 0");

        // 空输入：空切片 ⇒ 两边都按无车口径 `(0.0, 0.0)`（不是 `-1`、不 panic）。
        sim.stat_edge_time_series(&[]);
        assert_eq!(
            sim.time_vehicle_speed_accel(1).get(&bucket).copied(),
            Some((0.0, 0.0)),
            "空 id 切片 ⇒ 边 1 无车口径"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).get(&bucket).copied(),
            Some((0.0, 0.0)),
            "空 id 切片 ⇒ 边 2 无车口径"
        );

        sim.stat_edge_time_series(&["a".to_string()]);
        assert_eq!(
            sim.time_vehicle_speed_accel(1).get(&bucket).copied(),
            Some((4.0, 0.5)),
            "边 1 只统计传入的 a（均值 = 4.0 / 0.5）"
        );
        assert_eq!(
            sim.time_vehicle_speed_accel(2).get(&bucket).copied(),
            Some((0.0, 0.0)),
            "边 2 的 b 未传入 ⇒ 无车口径 (0.0, 0.0)"
        );
    }

    /// **T-129A ②（步后外读契约）**：经真实 `sim.step()` 后 `vehicle_samples_from_step_ids()`
    /// 按 **id 字典序**返回样本，且 `step_ids` 里已不在 `vehicles` 的 id 被跳过。
    ///
    /// 夹具：两条互不相连的 300 m 直线路；**先插 `b`（边 1, 40 m）再插 `a`（边 2, 60 m）**
    /// ⇒ 字典序 `["a", "b"]` 与插入序相反，能区分「有序」与「插入序」。
    ///
    /// 期望值来源：字典序字面量；步后把 `a` 从 `vehicles` 摘掉（模拟本步已驶出、字段未同步）
    /// ⇒ 外读只余 `b`。可失败性：若 `step()` 未写回字段（如 `update_vehicles` 返回空快照）
    /// ⇒ 步后列表为空 ⇒ 断言红。
    #[test]
    fn step_publishes_sorted_snapshot_for_post_step_reads_and_skips_removed_ids() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        put_car(&mut sim, "b", 1, 1, 40.0);
        put_car(&mut sim, "a", 2, 1, 60.0);
        assert!(sim.step_ids.is_empty(), "步前：字段为空（构造清空）");
        assert!(sim.vehicle_samples_from_step_ids().next().is_none(), "步前：外读入口为空");

        sim.step();

        assert_eq!(
            sim.step_ids,
            vec!["a".to_string(), "b".to_string()],
            "步末写回按字典序的有序快照"
        );
        let ids: Vec<String> =
            sim.vehicle_samples_from_step_ids().map(|s| s.id.to_string()).collect();
        assert_eq!(ids, vec!["a".to_string(), "b".to_string()], "外读按字典序（非插入序 b,a）");

        // 幽灵 id：`a` 被摘出 `vehicles` 而 `step_ids` 未变 ⇒ 外读必须跳过它。
        assert!(sim.remove_vehicle("a"), "前置：a 在网");
        let after: Vec<String> =
            sim.vehicle_samples_from_step_ids().map(|s| s.id.to_string()).collect();
        assert_eq!(after, vec!["b".to_string()], "已不在网的 id 被跳过");
    }

    /// **T-129A ② 补（生产端契约）**：`update_vehicles` 直接返回按字典序的有序快照，
    /// 且**自己不再写** `step_ids` 字段（字段写点收敛到 `step()` 末尾）。
    ///
    /// 期望值来源：字典序字面量（插入序为 `b, a`）；字段在 `update_vehicles` 返回后仍空。
    #[test]
    fn update_vehicles_returns_sorted_snapshot_and_leaves_step_ids_to_step() {
        let mut sim = Simulator::new(two_disjoint_roads_net(), 0.1);
        put_car(&mut sim, "b", 1, 1, 40.0);
        put_car(&mut sim, "a", 2, 1, 60.0);
        let snapshot = sim.update_vehicles();
        assert_eq!(snapshot, vec!["a".to_string(), "b".to_string()], "返回按字典序的快照");
        assert!(
            sim.step_ids.is_empty(),
            "update_vehicles 不再写字段（步末才由 step() 写回）"
        );
    }
