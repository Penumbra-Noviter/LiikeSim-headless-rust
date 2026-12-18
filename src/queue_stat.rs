//! **队列聚合口径的唯一实现**（TD-91）：哪些车参与排队、每车道怎么算、每步产几行。
//!
//! ## 为什么单独成模块（本票的存在理由）
//!
//! `crate::result` 的一个类型上原本挂着**四种互不相干的变更原因**：运行时表形态
//! （`TrajectorySample` / `QueueRow` 两个结构体）、每步采样口径、**队列聚合口径**、
//! 文本序列化。四种原因挤在同一个 `impl` 里 ⇒ 队列口径一变就要改与轨迹同处的那一大坨
//! （Divergent Change）。本模块只切走**队列聚合口径**这一种原因；`ResultRecorder::record_step`
//! 因此收成「采样轨迹 + 调本模块」两段。
//!
//! ## 刻意**不搬**的部分（分工理由）
//!
//! **序列化留在 `crate::result`**：队列 CSV 的文本形态（`QUEUE_HEADER`、`CRLF`、
//! `SimResultUtilsV3.java:619` 的列序、`java_float_text` 入口）不搬过来。理由：队列 CSV 与
//! 轨迹 CSV **共享同一种变化原因 —— 数值文本契约**（`Float.toString` 口径一改，两份文件同时
//! 变）。把它拆到本模块，等于让「数值文本」这一种原因**分裂成两处**，改一次要动两个文件 ——
//! 那正是本票要消除的 Divergent Change，拆开反而更糟。故本模块**不碰任何文本拼装**，只产出
//! [`QueueRow`] 结构体（表形态与 `TrajectorySample` 同处 `crate::result`，也是一种原因）。
//!
//! 同样留在 `crate::result` 的：运行时表形态（两个结构体）、每步采样口径（轨迹七列）、
//! 容器行为（`clear` / 计数 / `push_*` 构件）。
//!
//! # 源码依据（反编译源 `F:\rs\decompiled\com\nj\simapp\`）
//!
//! | 事实 | 出处 |
//! |---|---|
//! | 队列只统计 `lane.getNodeId() != 0` 的车道 | `simulation/car/statistics/VehicleStatistics.java:386-399`（`vehicleCountStatistics`） |
//! | 排队长度 = `floor(max(车道长 − 车里程))`，仅 `active && speed < 0.1` | 同上 `:577-587`（`vehicleQueueLengthStatistics`） |
//!
//! # 排队长度口径（`spec.md` §4.3，源码 `VehicleStatistics.java:386-399` + `:577-587`）
//!
//! `queue = floor(max over 参与车 (几何折线长 − 车里程))`，起点 `0.0`（只增不减 ⇒ 里程越过
//! 末端时结果仍是 0 而非负数）。四项逐条照抄源码：
//! 1. **只覆盖 `lane.nodeId != 0` 的车道**（`if (laneDto.getLane().getNodeId() != 0)`）；
//! 2. **长度用几何折线长**（`getTravelPosRe` 读原版 `Road.length`，那是逐段累加的几何值）
//!    ⇒ 走 [`crate::geom::lane_polyline_len`]。TD-38 起本实现的 `Road.length` 与它同值，
//!    这里仍**直接算折线长**的理由从「口径不同」变成「与本函数唯一的几何输入
//!    （`road.points`）同源 + 不依赖『解析层一定用了几何长』这一上游不变量」
//!    （旧口径下两者不同值，这段代码因此从未读过该字段）；
//! 3. 参与条件 = `isActive() && getSpeed().floatValue() < 0.1` —— 本实现的等价判据是
//!    「在路段相位 + 速度低于停驶阈值」：候选集由 [`crate::sim::Simulator::cars_on_lane`]
//!    （TD-178 的唯一候选集定义，相位判据的唯一读出点是 `Vehicle::on_road_phase`），
//!    停驶判据是 [`crate::halt::is_halted`]（TD-163）。不在路段相位 = 连接器相位（原版已移出车道表）；
//! 4. 每步**每车道一行**（含无车的车道，值为 `0.0`）。
//!
//! 只读观察：不写 `Simulator` 的任何字段（`src/sim.rs` 全批零 diff 的结构性护栏）。
//!
//! 未实测点：U4「已驶离车辆是否继续产冻结行」——本实现的车辆驶离即移出 `vehicles` ⇒
//! 不产生这类行（原版只置非活动、仍留在表里）。按票面要求标注为**未实测**，
//! 判别样本：跑到有车驶离后看该车编号的最后一行时刻是否等于驶离时刻。
//!
//! ## 口径常量为什么仍是内联字面量
//!
//! 节点号 `0`、起点 `0.0_f32`、`floor()` 都留在表达式里**逐字不动**：本模块是纯搬移
//! （口径表达式零改写），把字面量提成 `const` 会改写表达式本身，既让
//! `git diff --color-moved=blocks` 不再显示纯移动，也给「行为逐字不变」多一次不必要的复核成本。
//! 上表就是这些常量唯一的文字登记处。
//!
//! **例外：速度阈值 `0.1` 已不在本模块**（TD-163）：三处「车是否停驶」收敛到 [`crate::halt::is_halted`]。

use crate::result::QueueRow;
use crate::sim::Simulator;

/// 队列聚合（[`crate::result::ResultRecorder::record_step`] 的第二张表）：
/// 往 `rows`（`ResultRecorder` 的队列表）追加本步的行，`(时刻, 路段号, 车道号)` 升序产行。
///
/// 具名入口的**三项输入**就是口径的全部外部依赖：队列表（输出）、仿真器（车与路网）、
/// 仿真时间（时刻列的来源，由调用方按 `current_time()` 收窄成 `f32` 后传入 ⇒ 与轨迹
/// 采样共用同一个时刻口径）。
///
/// 路号取自 `BTreeMap` 的键序、车道号显式排序 ⇒ 行序与 `HashMap` 迭代序、路网登记顺序
/// 都无关（原版来自哈希遍历序、无契约；确定化才能 diff）。行序的最终严格保证仍在
/// `crate::result::ResultRecorder::queue_csv_text`（按 `(时刻, 路段, 车道)` 排序）。
pub fn record_queue(rows: &mut Vec<QueueRow>, sim: &Simulator, sim_time: f32) {
    for (edge, road) in sim.protocol_roads() {
        // 几何折线长与车道无关 ⇒ 提到车道循环外（每步每路只算一次）。
        let lane_len = crate::geom::lane_polyline_len(&road.points);
        let mut lanes = road.lane_numbers.clone();
        lanes.sort_unstable();
        for lane in lanes {
            // 原版：`lane.getNodeId() != 0` 才统计。节点号是车道自己的字段（TD-98），
            // 找不到该车道 ⇒ 无节点号可言 ⇒ 0（与旧侧表缺键兜底同义）。
            if road.lane(lane).map_or(0, |l| l.node_id) == 0 {
                continue;
            }
            let mut max = 0.0_f32;
            // 候选集 = 该 (edge, lane) 上的路段相位车（TD-178 的唯一候选集定义；
            // 车道级闸门 `node_id != 0` 在上一层，与车辆候选集正交，不进候选集）。
            for v in sim.cars_on_lane(*edge, lane) {
                // 原版：`(double) speed.floatValue() < 0.1` ⇒ 本判据是停驶谓词的**否定**
                if !crate::halt::is_halted(v.speed) {
                    continue;
                }
                let left = (lane_len - v.pos) as f32;
                if left > max {
                    max = left;
                }
            }
            rows.push(QueueRow {
                sim_time,
                edge_id: *edge,
                lane_id: lane,
                queue_length: max.floor(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::network::{Network, Road};
    use crate::result::{ResultRecorder, CRLF, QUEUE_HEADER};
    use crate::sim::{Landing, Simulator, VehicleParams};

    /// 排队文件的数据行（把 `queue_csv_text()` 的正文按 CRLF 切开，每行再按 `,` 切成列）。
    fn qrows(rec: &ResultRecorder) -> Vec<Vec<String>> {
        rec.queue_csv_text()
            .split(CRLF)
            .skip(1)
            .filter(|l| !l.is_empty())
            .map(|l| l.split(',').map(str::to_string).collect())
            .collect()
    }

    /// 合成路网：每条路沿 +x、`geom` 是**几何长**、`attr` 是 XML `length` 属性值（两者可不同），
    /// `node` 非 0 时写进该路每条车道的 `node_id`（= 参与队列统计的信控车道；TD-98 起是
    /// `LaneInfo` 字段，不再是 `Network` 上的侧表）。
    ///
    /// `spec` 的每项 = `(edge, 几何长, 属性长, 车道数, 节点编号)`。
    fn queue_net(spec: &[(i32, f64, f64, usize, i32)]) -> Network {
        let mut net = Network::default();
        for &(edge, geom, attr, lanes, node) in spec {
            let lane_numbers: Vec<i32> = (1..=lanes as i32).collect();
            let lane_infos: Vec<crate::network::LaneInfo> = lane_numbers
                .iter()
                .map(|&no| crate::network::LaneInfo {
                    no,
                    width: 3.5,
                    speed: 30.0,
                    acceleration: false,
                    solid_left: Vec::new(),
                    solid_right: Vec::new(),
                    node_id: node,
                })
                .collect();
            net.roads.insert(
                edge,
                Road {
                    edge,
                    length: attr,
                    lane_num: lanes,
                    width: 3.5 * lanes as f64,
                    points: vec![(0.0, 0.0), (geom, 0.0)],
                    lane_widths: vec![3.5; lanes],
                    lane_numbers,
                    lanes: lane_infos,
                    speed_limit: 30.0,
                    name: String::new(),
                },
            );
        }
        net.edge_order = spec.iter().map(|s| s.0).collect();
        net
    }

    /// 在指定 `(edge, lane, pos)` 放一辆给定速度的车（`pos < 0` = 连接器相位）。
    fn put(sim: &mut Simulator, id: &str, edge: i32, lane: i32, pos: f64, speed: f64) {
        sim.insert_external_vehicle(id, &VehicleParams::default(), Landing::on_road(edge, lane, pos));
        let v = sim.test_vehicles_mut().get_mut(id).expect("刚插入的车必须在网");
        v.pos = pos;
        v.speed = speed;
    }

    // ============ 队列行（`record_step` 的第二张表，T-801-05）============
    //
    // 口径（`spec.md` §4.3，源码 `VehicleStatistics.java:386-399` + `:577-587`）：
    // 只覆盖 `lane.nodeId != 0` 的车道；`queue = floor(max(几何折线长 − 车里程))`，
    // 参与车 = 在车道上（`pos >= 0`，即不含连接器相位）且 `speed < 0.1`；无车 ⇒ 0.0。

    /// AC1 + AC6 + AC7：只有 `node_id != 0` 的车道产行，无车车道逐字 `0.0`，
    /// 列形态是「float 文本时刻 + 整数路段/车道 + float 文本排队长度」。
    ///
    /// fixture：road1 两条车道 node=1（产行）、road2 两条车道 node=0（**不**产行）。
    ///
    /// 可失败性：忽略节点编号筛选 ⇒ 出现 4 条 ⇒ 红；排队长度走整数入口 ⇒ `0` ⇒ 红；
    /// 路段号走 float 入口 ⇒ `1.0` ⇒ 红；跳过空车道 ⇒ 行数红。
    #[test]
    fn queue_rows_only_cover_signalized_lanes_and_render_float_text() {
        let net = queue_net(&[(1, 100.0, 100.0, 2, 1), (2, 50.0, 50.0, 2, 0)]);
        let sim = Simulator::new(net, 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);

        assert_eq!(rec.queue_row_count(), 2, "只有 road1 的两条信控车道产行（road2 node=0）");
        assert_eq!(
            qrows(&rec),
            vec![
                vec!["0.0", "1", "1", "0.0"],
                vec!["0.0", "1", "2", "0.0"],
            ],
            "空车道也逐行产出、排队长度是 `0.0`、路段/车道是整数文本"
        );
        // 表头逐字（`SimResultUtilsV3.java:619`）
        assert!(rec.queue_csv_text().starts_with(&format!("{QUEUE_HEADER}{CRLF}")));
    }

    /// AC2：跑 5 步 ⇒ 行数 == `1 + 5 × 信控车道数`，时刻非降、同一步内 `(路段, 车道)` 升序。
    ///
    /// fixture：road 2 与 road 1 故意**倒序**登记（`queue_net` 的 spec 顺序影响 `edge_order`，
    /// 但 `record_step` 必须按 `BTreeMap` 的路号升序产行）⇒ 若按 HashMap 迭代序或 spec 顺序，
    /// 行序断言红。
    ///
    /// 可失败性：每车道只写一行（快照式）⇒ 行数红；用哈希序 ⇒ 行序红。
    #[test]
    fn queue_rows_are_one_per_lane_per_step_in_ascending_order() {
        let net = queue_net(&[(2, 80.0, 80.0, 2, 2), (1, 100.0, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "a", 1, 1, 90.0, 0.0);
        let mut rec = ResultRecorder::default();
        for _ in 0..5 {
            sim.step();
            rec.record_step(&sim);
        }
        let rows = qrows(&rec);
        assert_eq!(rows.len(), 5 * 3, "5 步 × 3 条信控车道 = 15 行");
        let mut last_key: Option<(f32, i32, i32)> = None;
        for r in &rows {
            let key = (
                r[0].parse::<f32>().expect("时刻可解析"),
                r[1].parse::<i32>().expect("路段号是整数文本"),
                r[2].parse::<i32>().expect("车道号是整数文本"),
            );
            if let Some(prev) = last_key {
                assert!(prev <= key, "行序必须按 (时刻, 路段, 车道) 升序：{prev:?} 后出现 {key:?}");
            }
            last_key = Some(key);
        }
        // 同一步内路段升序（1 在 2 之前，尽管 spec 里 2 先登记）
        let step1: Vec<&str> = rows.iter().take(3).map(|r| r[1].as_str()).collect();
        assert_eq!(step1, vec!["1", "2", "2"], "同一步内按路段号升序，与登记顺序无关");
    }

    /// AC3（阈值判据，**必须让「漏掉阈值」能红**）：几何长 100 的车道上放 3 辆车 ——
    /// 里程 92 速度 0、里程 85 速度 0.05、里程 **70 速度 5.0**（快车在上游更远处）。
    ///
    /// 期望 = `floor(max(100−92, 100−85)) = floor(15) = 15`；若把快车也算进来会得
    /// `floor(30) = 30`。样本刻意让快车在上游更远处，否则两种实现同值、判据无判别力。
    ///
    /// 可失败性（两条都实测过）：**删掉阈值整段** ⇒ 快车被算入 ⇒ 得 30.0 ⇒ 红；
    /// 阈值写成 `narrowed > 5.0` ⇒ 速度恰 5.0 的快车被算入 ⇒ 红。
    ///
    /// **两个刻意记在此处的不红写法**（都实测过，是**等价变异**、不是漏测）：
    /// - 停驶谓词的 `>= 0.1` 改 `> 0.1`：旧实现在本模块内把车速收窄成 `f32` 再升宽成 `f64`
    ///   （局部量 `narrowed`，TD-163 收敛后已删、判定改调 `crate::halt::is_halted`），而任何
    ///   `f32` 升宽后都不等于 `f64` 的 `0.1`（`0.1f32 as f64 = 0.100000001490116…`）⇒ 两种写法
    ///   对**所有有序**输入同义（`NaN` 除外，见 `halt.rs` 模块文档的「例外」节）；
    /// - 阈值改成 `>= 5.0`（即「只算速度 < 5.0 的车」）：速度恰 5.0 的快车 `5.0 >= 5.0` 仍被跳过。
    #[test]
    fn queue_length_ignores_vehicles_at_or_above_the_speed_threshold() {
        let net = queue_net(&[(1, 100.0, 100.0, 1, 7)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "stopped", 1, 1, 92.0, 0.0);
        put(&mut sim, "slow", 1, 1, 85.0, 0.05);
        put(&mut sim, "fast", 1, 1, 70.0, 5.0);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(qrows(&rec), vec![vec!["0.0", "1", "1", "15.0"]], "只算两辆低速车 ⇒ floor(15) = 15.0");
    }

    /// AC4（几何长度口径）：几何长 `100.0075`、属性长 `100.0`（本路网同款 0.0075 m 差），
    /// 车在里程 `97.004` ⇒
    /// - 几何口径：`100.0075 − 97.004 = 3.0035` ⇒ `floor = 3`；
    /// - 属性口径：`100.0 − 97.004 = 2.996` ⇒ `floor = 2`。
    ///
    /// 这一对里程是**刻意跨整数边界**的（票面 U5 的判别样本形态）。
    ///
    /// 可失败性：改用 `Road::length` 属性长 ⇒ 得 `2.0` ⇒ 红。
    #[test]
    fn queue_length_uses_the_geometric_lane_length_not_the_xml_attribute() {
        let net = queue_net(&[(1, 100.0075, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "a", 1, 1, 97.004, 0.0);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(
            qrows(&rec),
            vec![vec!["0.0", "1", "1", "3.0"]],
            "几何长口径给 3.0；属性长口径会给 2.0"
        );
    }

    /// AC5（连接器相位排除）：一辆车在连接器里（本实现用**负里程**表示）且速度为 0
    /// ⇒ 该车道的排队长度 == 不含它时的值（这里是 0.0）。
    ///
    /// 若把连接器相位车当参与车：长度 −(−5) = 105 ⇒ `floor = 105` ⇒ 明显变大。
    ///
    /// 可失败性：漏掉 `pos >= 0` 判据 ⇒ 105.0 ⇒ 红。
    #[test]
    fn queue_length_excludes_vehicles_in_the_connector_phase() {
        let net = queue_net(&[(1, 100.0, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "in_connector", 1, 1, -5.0, 0.0);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(
            qrows(&rec),
            vec![vec!["0.0", "1", "1", "0.0"]],
            "连接器相位的车不计入 ⇒ 与不含它时同值"
        );

        // 反例（证明上面的 0.0 不是因为「车队根本找不到」）：同一车道放一辆真停着的车 ⇒ 有值
        put(&mut sim, "stopped", 1, 1, 60.0, 0.0);
        let mut rec2 = ResultRecorder::default();
        rec2.record_step(&sim);
        assert_eq!(qrows(&rec2), vec![vec!["0.0", "1", "1", "40.0"]], "在车道上的停驶车计入 ⇒ 40.0");
    }

    /// AC7（数值文本）：时刻与排队长度都是 float 文本（`N.0`），路段/车道是整数文本。
    ///
    /// 用 10 步 ⇒ 时刻 `1.0`（整数值必须带 `.0`，不是 `1`）；排队长度同为整数值。
    ///
    /// 可失败性：排队长度走整数入口 ⇒ `40` ⇒ 红；时刻走整数步数 ⇒ `1` ⇒ 红；
    /// 路段号走 float 入口 ⇒ `1.0` ⇒ 红。
    #[test]
    fn queue_columns_use_float_text_for_time_and_length() {
        let net = queue_net(&[(1, 100.0, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "a", 1, 1, 60.0, 0.0);
        let mut rec = ResultRecorder::default();
        for _ in 0..10 {
            sim.step();
            rec.record_step(&sim);
        }
        let rows = qrows(&rec);
        assert_eq!(rows.len(), 10);
        let last = rows.last().expect("至少一行");
        assert_eq!(last[0], "1.0", "时刻必须是 float 文本（1.0 而不是 1）");
        assert_eq!(last[1], "1", "路段号是整数文本（无 `.0`）");
        assert_eq!(last[2], "1", "车道号是整数文本（无 `.0`）");
        assert!(
            last[3].ends_with(".0") && !last[3].contains('e'),
            "排队长度必须是 float 文本形态：{}",
            last[3]
        );
    }

    /// Falsify（队列侧）：`lane_numbers` 为空的路段 ⇒ 不产行且不 panic；车里程 `NaN` ⇒
    /// 不参与（不得让排队长度变 `NaN`）；速度**恰为 0.1** ⇒ 不计入（判据是严格小于）。
    ///
    /// 可失败性（两条都实测过）：车道遍历源从 `lane_numbers` 换成「车道对象表」⇒ (a) 产行 ⇒ 红；
    /// **删掉速度阈值整段** ⇒ 速度恰 0.1 的车被计入 ⇒ 最后一条断言红。
    ///
    /// **不构成可失败性的一条**（实测为**等价变异**、不是漏测）：把 `if left > max { max = left; }`
    /// 改写成 `max = left.max(max);` —— Rust 的 `f32::max` **忽略 NaN**（返回另一个操作数），
    /// 所以它根本不是「NaN 传导」形态，NaN 断言照旧绿。
    #[test]
    fn queue_aggregation_survives_degenerate_lanes_and_threshold_edges() {
        // (a) 空车道编号表：车道对象与节点号都在，也不得产行（`lane_numbers` 是遍历源）
        let mut net = queue_net(&[(1, 100.0, 100.0, 1, 1)]);
        net.roads.get_mut(&1).expect("路 1").lane_numbers.clear();
        let sim = Simulator::new(net, 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(rec.queue_row_count(), 0, "没有车道编号 ⇒ 不产行（不 panic）");

        // (b) 里程 NaN ⇒ 该车不参与；速度恰 0.1 ⇒ 不计入 ⇒ 队列仍 0.0
        let net = queue_net(&[(1, 100.0, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "nan", 1, 1, 10.0, 0.0);
        sim.test_vehicles_mut().get_mut("nan").expect("在网").pos = f64::NAN;
        put(&mut sim, "edge_speed", 1, 1, 50.0, 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(
            qrows(&rec),
            vec![vec!["0.0", "1", "1", "0.0"]],
            "NaN 里程不参与、速度恰 0.1 不计入（严格小于）⇒ 0.0，且不得是 NaN"
        );
    }

    /// **`NaN` 车速不参与排队**（TD-172 的队列侧极性断言）。
    ///
    /// 判据是**否定形式** `!is_halted(v.speed)`（早退 = 跳过），而 `is_halted(NaN) == false`
    /// ⇒ `NaN` 车速车被跳过。旧写法（肯定形式 `narrowed >= 0.1` 早退）在 `NaN` 上不早退
    /// ⇒ 会参与 —— 这是 TD-163 收敛引入的**唯一**行为偏移，且更贴原版
    /// （`getSpeed().floatValue() < 0.1` 对 `NaN` 为假 ⇒ 不参与）。
    ///
    /// 夹具：车在里程 70 / 车道几何长 100，速度 `NaN`；若被计入 ⇒ `floor(30) = 30.0`。
    /// 可失败性（实测）：把 `if !crate::halt::is_halted(v.speed)` 改写成等价的肯定形式
    /// （`v.speed as f32 >= 0.1f32`）⇒ `NaN` 不早退 ⇒ 得 `30.0` ⇒ 红。
    #[test]
    fn queue_ignores_nan_speed_vehicles() {
        let net = queue_net(&[(1, 100.0, 100.0, 1, 1)]);
        let mut sim = Simulator::new(net, 0.1);
        put(&mut sim, "nan_speed", 1, 1, 70.0, f64::NAN);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(
            qrows(&rec),
            vec![vec!["0.0", "1", "1", "0.0"]],
            "NaN 车速判「不停驶」⇒ 不参与排队（计入会得 30.0）"
        );
    }

    /// 真实路网（**默认跳过**，设 `NET_REAL_NET=<路网.xml>` 时执行）：AC1 的「恰 9 条」。    ///
    /// 期望集合是 `runs/highM_decoded.xml` 的 `<lane nodeId>` 属性逐字摘录
    /// （road1=1 / road2=2 / road3=2 / road4=0 / road5=1）：
    /// `(1,1)(1,2)(2,1)(2,2)(2,3)(3,1)(3,2)(3,3)(5,1)`，`road4` 两条**不**出现。
    #[test]
    fn real_network_queue_rows_cover_exactly_nine_lanes() {
        let Ok(path) = std::env::var("NET_REAL_NET") else { return };
        let text = std::fs::read_to_string(&path).expect("读路网文件");
        let net = crate::network::parse_network_text(&text).expect("路网可解析");
        let sim = Simulator::new(net, 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        let mut lanes: Vec<(i32, i32)> = qrows(&rec)
            .iter()
            .map(|r| (r[1].parse().expect("路段号"), r[2].parse().expect("车道号")))
            .collect();
        lanes.sort_unstable();
        assert_eq!(
            lanes,
            vec![(1, 1), (1, 2), (2, 1), (2, 2), (2, 3), (3, 1), (3, 2), (3, 3), (5, 1)],
            "队列行必须恰覆盖 9 条信控车道"
        );
        assert!(!lanes.contains(&(4, 1)) && !lanes.contains(&(4, 2)), "road4 的 nodeId=0 ⇒ 不产行");
    }
}
