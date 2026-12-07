//! 结果记账容器与两份文本序列化（T-801-03 骨架 → T-801-04 轨迹行 → T-801-05 队列行）。
//!
//! 分工：本模块只管**数据形态**（两张表）、**入账**（`record_step` 的只读观察）与
//! **文本形态**（表头逐字 + CRLF + 数值文本入口），完全不碰 IO —— 建目录/创建/写入/
//! 错误吞掉在 `crate::result_api`。
//!
//! # 源码依据（反编译源 `F:\rs\decompiled\com\nj\simapp\`）
//!
//! | 事实 | 出处 |
//! |---|---|
//! | 队列文件表头 `时间,路段编号,车道编号,排队长度` | `simulation/result/SimResultUtilsV3.java:619`（四个 `\uXXXX` 串） |
//! | 队列文件名 `<millis>-simQueue.csv` | 同上 `:616` |
//! | 轨迹文件表头 `simTime,vehicleId,x,y,z,radian,speed` | 同上 `:169` |
//! | 轨迹文件名 `<millis>-simTrajectory.csv` | 同上 `:165` |
//! | 行尾 CRLF（`BufferedWriter.newLine()` 在 Windows 上恒 CRLF） | 同上 `:170`（轨迹）/ `:178` 行内 `write` 后同法 |
//! | 轨迹按 `vehicleId` **字典序**分组 | 同上 `:167`（`Collections.sort(vehicleIds)`） |
//! | 落盘根目录 `C:\simfiles\` | 同上 `:870`（`static { path = ... }`） |
//! | 轨迹列取自 `CarTrajectory` + `Point4D`（`z` 由常量 0 构造） | `simulation/car/execute/UpdateVehicleLocation.java:346-372`（`throughLane`） |
//! | 队列只覆盖 `lane.getNodeId() != 0` 的车道 | `simulation/car/statistics/VehicleStatistics.java:386-399`（`vehicleCountStatistics`） |
//! | 排队长度 = `floor(max(车道长 − 车里程))`，仅 `active && speed < 0.1` | 同上 `:577-587`（`vehicleQueueLengthStatistics`） |
//!
//! 数据行的数值文本一律走 `crate::proto_util::{java_float_text, java_double_text}`
//! （T-801-02 升格的两个全库唯一入口），**不得**在本模块新写第 N 份数值格式。
//!
//! 为什么容器放在这里而不是仿真器里：`src/sim.rs` 全批零 diff 是 G1 结构性护栏
//! （`spec.md` §4.2 / §8.1）—— 记账是**服务端构造期持有的只读观察者**，
//! 仿真器的字段、构造函数、`step()` 一个字都不动。

use std::collections::BTreeMap;

use crate::proto_util::{java_double_text, java_float_text};
use crate::sim::Simulator;

/// 队列结果文件的表头（逐字，`SimResultUtilsV3.java:619`）。
///
/// 原版把它写进 HSSF 工作簿的首行（`datas[0]`）；本实现按 B 档裁决（`CONSENSUS.md` D2）
/// 落**文本 CSV**，故直接作为首行文本，列序与文案逐一照抄。
pub const QUEUE_HEADER: &str = "时间,路段编号,车道编号,排队长度";

/// 轨迹结果文件的表头（逐字，`SimResultUtilsV3.java:169`）。
pub const TRAJECTORY_HEADER: &str = "simTime,vehicleId,x,y,z,radian,speed";

/// 行尾。原版用 `BufferedWriter.newLine()`，Windows 上恒 `\r\n`；
/// 实测证据 `evidence/orig_show_result_probe.json` 的 `head_hex` 里
/// `...73706565640d0a31312e30...`（`speed` 后紧跟 `0d 0a`）。
pub const CRLF: &str = "\r\n";

/// 一条轨迹采样（原版 `CarTrajectory` + `Point4D` 的 7 列投影）。
///
/// 字段类型刻意区分 `f32` / `f64`：原版的 `simTime` / `speed` 是 `Float`（`Float.toString` 文本），
/// `x` / `y` / `z` / `radian` 是 `double`（`Double.toString` 文本）。类型分开写，
/// T-801-04 拼行时才不会把两种 Java 文本口径混成一份（`proto_util` 的两个入口签名也不同）。
pub struct TrajectorySample {
    /// 仿真时刻（`CarTrajectory.getSimTime()`，`Float`）。
    pub sim_time: f32,
    /// 车中心 x（全精度 `double`；实测 `2615.0041627524874`）。
    pub x: f64,
    /// 车中心 y（全精度 `double`；实测 `1980.045829831799`）。
    pub y: f64,
    /// 竖坐标。原版 `Point4D` 的 z 由常量 0 构造 ⇒ 文件里恒 `0.0`。
    pub z: f64,
    /// 车头方向角（`Point4D.getRadian()`，`double`）。
    pub radian: f64,
    /// 速度（`CarTrajectory.getSpeed()`，`Float`）。
    pub speed: f32,
}

/// 一条队列结果行（原版 `QueueDataDto` 的 4 列投影，`SimResultUtilsV3.java:622`）。
pub struct QueueRow {
    /// 仿真时刻（`getSimTimeStep()`，`Float`）。
    pub sim_time: f32,
    /// 路段编号（`getEdgeId()`）。
    pub edge_id: i32,
    /// 车道编号（`getLaneId()`）。
    pub lane_id: i32,
    /// 排队长度（`getQueueLength()`，`Float`；`spec.md` §4.3 的 `floor` 结果）。
    pub queue_length: f32,
}

/// 结果记账的**只读观察者**（spec §4.2）：两张表，按步无条件入账。
///
/// 生命周期由服务端状态（`server::ServerState`）持有；每次 `start` / `simulationRestart`
/// 都清空（`spec.md` §4.2「清零」）。原版的泄漏（`clear()` 不清 `carTrajectoryMap`）
/// **不复刻**（`CONSENSUS.md` D7(a)）。
///
/// 入账的唯一生产入口是 [`ResultRecorder::record_step`]（`server::dispatch` 的
/// `simulationStep` 臂每步调用一次）；`push_*` 是它的构件，也是单测的注入口。
#[derive(Default)]
pub struct ResultRecorder {
    /// 轨迹表：`车辆编号 → 该车的有序采样序列`（原版 `carTrajectoryMap`）。
    ///
    /// 用 `BTreeMap` 的唯一理由是**字典序分组**（原版 `Collections.sort(vehicleIds)`，
    /// `SimResultUtilsV3.java:167`）—— 实测末行是最后插入车辆的样本、不是最后时刻的样本，
    /// 所以排序键必须取车辆编号而不能靠插入序。不是为了查找性能。
    trajectories: BTreeMap<String, Vec<TrajectorySample>>,
    /// 队列表：按步追加的行（原版 `VehicleStatistics.getQueueDataDtoList()`）。
    queue_rows: Vec<QueueRow>,
}

impl ResultRecorder {
    /// 追加一条轨迹采样到 `vehicle_id` 名下（同一辆车的采样保持**追加顺序**）。
    ///
    /// 原版 `carTrajectoryMap.get(id).add(...)` 同构：分组靠 map、组内靠 list 的追加序。
    pub fn push_trajectory(&mut self, vehicle_id: &str, sample: TrajectorySample) {
        self.trajectories
            .entry(vehicle_id.to_string())
            .or_default()
            .push(sample);
    }

    /// 追加一条队列行（按入账顺序，即仿真步顺序）。
    pub fn push_queue_row(&mut self, row: QueueRow) {
        self.queue_rows.push(row);
    }

    /// 清空两张表。`start` 与 `simulationRestart` 共用这一份语义（spec §4.2）。
    pub fn clear(&mut self) {
        self.trajectories.clear();
        self.queue_rows.clear();
    }

    /// **每步记账**：把这一步的在网车辆全部采样进轨迹表、把每条信控车道的排队长度
    /// 追加进队列表。调用点是 socket 路径的 `simulationStep` 臂（`server::dispatch`），
    /// **每步无条件调用** —— 而不是「命令调用时才快照」（`CONSENSUS.md` D3b / `spec.md` §4.2）。
    /// 原版顺序是「每步 `vehicleCalculate` → 统计 → 轨迹」（`SimulationScene.simulationStep:157`），
    /// 故这里取的是**本步位移之后**的在网车状态。
    ///
    /// # 轨迹各列的来源（逐列对应源码事实）
    ///
    /// | 列 | 取值 | 依据 |
    /// |---|---|---|
    /// | `simTime` | `Simulator::current_time()` 收窄成 `f32` | `CarTrajectory.simTime` 是 `Float`；时刻口径与 `getSimulationTime` 同一个（`docs/03 §1`：`time + timeStep`） |
    /// | `vehicleId` | `sim.vehicles` 的键，原样 | 威胁模型 R4：不消毒、不转义（原版同构） |
    /// | `x`/`y` | `Vehicle::x_y(&sim.net)` | 与 `xCoordinate`/`yCoordinate` 同源（车道中心线上的点，含横向偏移）；`pos < 0` 时沿首段向后外推 |
    /// | `z` | 恒 `0.0` | 原版 `new Point4D(x, y, 0.0, radian)`（`UpdateVehicleLocation.throughLane`） |
    /// | `radian` | `geom::segment_longitudinal_radian(路段, v.pos)` | `road.getSegmentLongitudinalRadianMap().get(segment)` |
    /// | `speed` | `v.speed` 收窄成 `f32` | `CarTrajectory.speed` 是 `Float` |
    ///
    /// 分组靠 `BTreeMap`（字典序），故这里的遍历顺序（`HashMap` 迭代序）**不影响文件行序**。
    ///
    /// # 排队长度（`spec.md` §4.3，源码 `VehicleStatistics.java:386-399` + `:577-587`）
    ///
    /// `queue = floor(max over 参与车 (几何折线长 − 车里程))`，起点 `0.0`（只增不减 ⇒ 里程越过
    /// 末端时结果仍是 0 而非负数）。四项逐条照抄源码：
    /// 1. **只覆盖 `lane.nodeId != 0` 的车道**（`if (laneDto.getLane().getNodeId() != 0)`）；
    /// 2. **长度用几何折线长**（`getTravelPosRe` 读原版 `Road.length`，那是逐段累加的几何值）
    ///    ⇒ 走 [`crate::geom::lane_polyline_len`]，**不**读 `Road::length`（那是 XML 属性值）；
    /// 3. 参与条件 = `isActive() && getSpeed().floatValue() < 0.1` —— 本实现的等价判据是
    ///    「在路段相位（[`crate::sim::Vehicle::on_road_phase`]，唯一读出点）+ 速度 < 0.1」。
    ///    不在路段相位 = 连接器相位（原版那类车已被移出车道表）；
    /// 4. 每步**每车道一行**（含无车的车道，值为 `0.0`）。
    ///
    /// 只读观察：不写 `Simulator` 的任何字段（`src/sim.rs` 全批零 diff 的结构性护栏）。
    ///
    /// 未实测点：U4「已驶离车辆是否继续产冻结行」——本实现的车辆驶离即移出 `vehicles` ⇒
    /// 不产生这类行（原版只置非活动、仍留在表里）。按票面要求标注为**未实测**，
    /// 判别样本：跑到有车驶离后看该车编号的最后一行时刻是否等于驶离时刻。
    pub fn record_step(&mut self, sim: &Simulator) {
        let sim_time = sim.current_time() as f32;
        for (id, v) in &sim.vehicles {
            let (x, y) = v.x_y(&sim.net);
            // `pos < 0` = 连接器相位：取该路**首段**方向，与 `x_y` 的向后外推所用段一致（U2 兜底）。
            // 注意这里读的是 `pos` **本身**（负值有意义），不是「是否在路段相位」——
            // 后者一律走 `Vehicle::on_road_phase`（唯一读出点），两者是不同的问题。
            let radian = match sim.net.roads.get(&v.edge) {
                Some(road) => crate::geom::segment_longitudinal_radian(road, v.pos),
                None => 0.0,
            };
            self.push_trajectory(
                id,
                TrajectorySample {
                    sim_time,
                    x,
                    y,
                    z: 0.0,
                    radian,
                    speed: v.speed as f32,
                },
            );
        }
        self.record_queue(sim, sim_time);
    }

    /// 队列聚合（[`Self::record_step`] 的第二张表）：`(时刻, 路段号, 车道号)` 升序产行。
    ///
    /// 路号取自 `BTreeMap` 的键序、车道号显式排序 ⇒ 行序与 `HashMap` 迭代序、路网登记顺序
    /// 都无关（原版来自哈希遍历序、无契约；确定化才能 diff）。
    fn record_queue(&mut self, sim: &Simulator, sim_time: f32) {
        for (edge, road) in &sim.net.roads {
            // 几何折线长与车道无关 ⇒ 提到车道循环外（每步每路只算一次）。
            let lane_len = crate::geom::lane_polyline_len(road);
            let mut lanes = road.lane_numbers.clone();
            lanes.sort_unstable();
            for lane in lanes {
                // 原版：`lane.getNodeId() != 0` 才统计。节点号是车道自己的字段（TD-98），
                // 找不到该车道 ⇒ 无节点号可言 ⇒ 0（与旧侧表缺键兜底同义）。
                if road.lane(lane).map_or(0, |l| l.node_id) == 0 {
                    continue;
                }
                let mut max = 0.0_f32;
                for v in sim.vehicles.values() {
                    if v.edge != *edge || v.lane != lane || !v.on_road_phase() {
                        continue; // 不在该车道 / 连接器相位
                    }
                    // 原版：`(double) speed.floatValue() < 0.1`（f32 收窄再与 double 字面量比）
                    let narrowed = f64::from(v.speed as f32);
                    if narrowed >= 0.1 {
                        continue;
                    }
                    let left = (lane_len - v.pos) as f32;
                    if left > max {
                        max = left;
                    }
                }
                self.push_queue_row(QueueRow {
                    sim_time,
                    edge_id: *edge,
                    lane_id: lane,
                    queue_length: max.floor(),
                });
            }
        }
    }

    /// 两张表是否都为空（`start` 清空的断言口径）。
    pub fn is_empty(&self) -> bool {
        self.trajectories.is_empty() && self.queue_rows.is_empty()
    }

    /// 轨迹表里的采样**总条数**（跨车累加；不是车辆数）。
    pub fn trajectory_row_count(&self) -> usize {
        self.trajectories.values().map(Vec::len).sum()
    }

    /// 队列表里的行数。
    pub fn queue_row_count(&self) -> usize {
        self.queue_rows.len()
    }

    /// 队列结果文件的全文：表头 + 数据行（每步每信控车道一行，CRLF 结尾）。
    ///
    /// 行序按 `(时刻, 路段编号, 车道编号)` 升序 —— 这是**本实现确定化的选择**（原版来自
    /// `edgeDtoToLaneDto` / `laneVehicleNum` 两个 `HashMap` 的遍历序，无契约；确定化才能 diff）。
    /// 数值文本：时刻与排队长度走 `java_float_text`（`11.0`/`3.0` 不是 `11`/`3`），
    /// 路段号与车道号是**整数文本**（`getEdgeId()` / `getLaneId()` 都是 `int`）。
    pub fn queue_csv_text(&self) -> String {
        let mut out = String::with_capacity(
            QUEUE_HEADER.len() + CRLF.len() + self.queue_rows.len() * 24,
        );
        out.push_str(QUEUE_HEADER);
        out.push_str(CRLF);
        let mut rows: Vec<&QueueRow> = self.queue_rows.iter().collect();
        rows.sort_by(|a, b| {
            a.sim_time
                .total_cmp(&b.sim_time)
                .then(a.edge_id.cmp(&b.edge_id))
                .then(a.lane_id.cmp(&b.lane_id))
        });
        for r in rows {
            out.push_str(&java_float_text(r.sim_time));
            out.push(',');
            out.push_str(&r.edge_id.to_string());
            out.push(',');
            out.push_str(&r.lane_id.to_string());
            out.push(',');
            out.push_str(&java_float_text(r.queue_length));
            out.push_str(CRLF);
        }
        out
    }

    /// 轨迹结果文件的全文：表头 + 按 `vehicleId` 字典序分组的采样行（CRLF 结尾）。
    ///
    /// 行序 = `SimResultUtilsV3.java:167` 的 `Collections.sort(vehicleIds)`（**字典序**分组，
    /// 不是时间序）＋组内追加序（`carTrajectoryMap.get(id).add(...)` 的 list 顺序）。
    /// 列序与数值文本（`spec.md` §4.5）：
    /// `simTime`/`speed` 走 `java_float_text`（`11.0` 不是 `11`）、`x`/`y`/`z`/`radian` 走
    /// `java_double_text`（全精度，不是 4 位舍入）、`vehicleId` 原样（**不消毒、不转义**，
    /// 威胁模型 R4：原版同构）。
    ///
    /// 无采样 ⇒ 只回表头一行；**是否建文件**由落盘层决定（`spec.md` §4.6「轨迹为空不建文件」）。
    pub fn trajectory_csv_text(&self) -> String {
        let mut out = String::with_capacity(
            TRAJECTORY_HEADER.len() + CRLF.len() + self.trajectory_row_count() * 96,
        );
        out.push_str(TRAJECTORY_HEADER);
        out.push_str(CRLF);
        for (vehicle_id, samples) in &self.trajectories {
            for s in samples {
                out.push_str(&java_float_text(s.sim_time));
                out.push(',');
                out.push_str(vehicle_id);
                out.push(',');
                out.push_str(&java_double_text(s.x));
                out.push(',');
                out.push_str(&java_double_text(s.y));
                out.push(',');
                out.push_str(&java_double_text(s.z));
                out.push(',');
                out.push_str(&java_double_text(s.radian));
                out.push(',');
                out.push_str(&java_float_text(s.speed));
                out.push_str(CRLF);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{Network, Road};
    use crate::sim::{Landing, Simulator, VehicleParams};

    /// 合成路网：沿 +x 的两点直线（`(0,0) → (100,0)`），2 条 3.5 m 车道 ⇒ 车道中心
    /// y = −1.75 / +1.75（与 `geom::lane_center_offset` 的既有约定同口径，测试里按此**手算**期望坐标）。
    fn straight_net() -> Network {
        let mut net = Network::default();
        net.roads.insert(
            1,
            Road {
                edge: 1,
                length: 100.0,
                lane_num: 2,
                width: 7.0,
                points: vec![(0.0, 0.0), (100.0, 0.0)],
                lane_widths: vec![3.5, 3.5],
                lane_numbers: vec![1, 2],
                lanes: Vec::new(),
                speed_limit: 30.0,
                name: String::new(),
            },
        );
        // 第二条路沿 +y（只为让 `radian` 有一条**非零**的段方向角可断言：
        // `atan2(100 - 0, 0 - 0) = π/2`）。沿 +y 段的法向 = (−1, 0) ⇒ 车道 1（偏移 −1.75）
        // 的中心在 x = +1.75、车道 2 在 x = −1.75。
        net.roads.insert(
            2,
            Road {
                edge: 2,
                length: 100.0,
                lane_num: 2,
                width: 7.0,
                points: vec![(0.0, 0.0), (0.0, 100.0)],
                lane_widths: vec![3.5, 3.5],
                lane_numbers: vec![1, 2],
                lanes: Vec::new(),
                speed_limit: 30.0,
                name: String::new(),
            },
        );
        net.edge_order = vec![1, 2];
        net
    }

    /// 在合成路网上放一辆**静止**车（`pos` 手定，速度 0 ⇒ 采样值不与位移耦合）。
    fn sim_with_vehicles(vehicles: &[(i32, i32, f64)]) -> Simulator {
        let mut sim = Simulator::new(straight_net(), 0.1);
        for (i, (edge, lane, pos)) in vehicles.iter().enumerate() {
            let id = format!("v{i}");
            sim.insert_external_vehicle(&id, &VehicleParams::default(), Landing::on_road(*edge, *lane, *pos));
            let v = sim.vehicles.get_mut(&id).expect("刚插入的车必须在网");
            v.speed = 0.0;
            v.pos = *pos;
        }
        sim
    }

    /// 把轨迹文件的正文按 CRLF 切成的数据行（每行再按 `,` 切成列）。
    fn rows(rec: &ResultRecorder) -> Vec<Vec<String>> {
        rec.trajectory_csv_text()
            .split(CRLF)
            .skip(1)
            .filter(|l| !l.is_empty())
            .map(|l| l.split(',').map(str::to_string).collect())
            .collect()
    }

    /// 排队文件的数据行（口径同 [`rows`]，另一份表）。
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
        let v = sim.vehicles.get_mut(id).expect("刚插入的车必须在网");
        v.pos = pos;
        v.speed = speed;
    }

    /// 采集一条最小合法采样（值全部来自原版实测首行，见
    /// `evidence/orig_show_result_probe.json` 的 `files[...].head_text[1]`）。
    fn sample() -> TrajectorySample {
        TrajectorySample {
            sim_time: 11.0,
            x: 2615.0041627524874,
            y: 1980.045829831799,
            z: 0.0,
            radian: -0.004922772450190918,
            speed: 28.828125,
        }
    }

    /// AC4（表头逐字）：两个表头必须与反编译源逐字相等，且行尾是 CRLF。
    ///
    /// 期望值来自**反编译源原文**（`SimResultUtilsV3.java:619` 的四个 `\uXXXX` 串、
    /// `:169` 的 ASCII 串），不是实现重算 —— 任何「改一个字 / 换个分隔符 / 多一个空格」
    /// 都会在这里红。
    ///
    /// 可失败性：表头写成英文列名、用 `;` 分隔、或末尾多一个空格 ⇒ 红。
    #[test]
    fn headers_are_the_verbatim_source_text() {
        assert_eq!(QUEUE_HEADER, "时间,路段编号,车道编号,排队长度", "队列表头必须逐字照抄 :619");
        assert_eq!(
            TRAJECTORY_HEADER, "simTime,vehicleId,x,y,z,radian,speed",
            "轨迹表头必须逐字照抄 :169"
        );
        assert_eq!(CRLF, "\r\n", "行尾必须是 CRLF（BufferedWriter.newLine() 在 Windows 上的形态）");
    }

    /// AC4（字节级）：两份文件的全文**恰好**是「表头 + `0x0D 0x0A`」。
    ///
    /// 用字节断言而不是字符串断言，是为了同时锁住三件事：① 表头逐字；② `\r\n` 而非裸 `\n`；
    /// ③ 本票**没有**数据行、文件末尾也没有多余空行（`spec.md` §4.5）。
    ///
    /// 可失败性：用 `\n` 结尾 ⇒ 字节不等 ⇒ 红；末尾多一个 CRLF（空行）⇒ 红；
    /// 表头改一个字 ⇒ 红。
    #[test]
    fn both_files_are_exactly_header_plus_crlf() {
        let rec = ResultRecorder::default();

        let mut want_queue = QUEUE_HEADER.as_bytes().to_vec();
        want_queue.extend_from_slice(&[0x0D, 0x0A]);
        assert_eq!(rec.queue_csv_text().into_bytes(), want_queue, "队列文件全文必须 == 表头 + CRLF");

        let mut want_traj = TRAJECTORY_HEADER.as_bytes().to_vec();
        want_traj.extend_from_slice(&[0x0D, 0x0A]);
        assert_eq!(
            rec.trajectory_csv_text().into_bytes(),
            want_traj,
            "轨迹文件全文必须 == 表头 + CRLF"
        );

        // 裸 LF 计数：两个文件各恰好 1 个 `\n`（且都已由上面的字节断言证明前缀是 0x0D）
        for text in [rec.queue_csv_text(), rec.trajectory_csv_text()] {
            assert_eq!(text.bytes().filter(|b| *b == b'\n').count(), 1, "只允许行尾一个换行");
            assert_eq!(text.bytes().filter(|b| *b == b'\r').count(), 1, "换行必须是 CRLF");
        }
    }

    /// 容器行为：入账累加、`clear()` 清零（`start` 清空断言的唯一依赖）。
    ///
    /// 可失败性：`clear()` 只清其中一张表 ⇒ 第二条断言红；
    /// `push_trajectory` 覆盖而不是追加 ⇒ 采样总数红。
    #[test]
    fn recorder_accumulates_then_clear_empties_both_tables() {
        let mut rec = ResultRecorder::default();
        assert!(rec.is_empty(), "新建的容器必须是空的");
        assert_eq!((rec.trajectory_row_count(), rec.queue_row_count()), (0, 0));

        rec.push_trajectory("1_11_1", sample());
        rec.push_trajectory("1_11_1", sample());
        rec.push_trajectory("2_3_1", sample());
        rec.push_queue_row(QueueRow { sim_time: 0.1, edge_id: 1, lane_id: 1, queue_length: 0.0 });
        assert_eq!(rec.trajectory_row_count(), 3, "同一辆车的两次采样必须都留下（追加而非覆盖）");
        assert_eq!(rec.queue_row_count(), 1);
        assert!(!rec.is_empty());

        rec.clear();
        assert!(rec.is_empty(), "clear() 必须清空两张表");
        assert_eq!((rec.trajectory_row_count(), rec.queue_row_count()), (0, 0));
    }

    /// 轨迹数据行的**逐字**形态（列序 + 两种数值文本入口 + CRLF）。
    ///
    /// 期望值是**原版实测首行**逐字（`evidence/orig_show_result_probe.json` 的
    /// `files["…-simTrajectory.csv"].head_text[1]`），不是拿实现重算：
    /// `11.0,1_11_1,2615.0041627524874,1980.045829831799,0.0,-0.004922772450190918,28.828125`。
    ///
    /// 可失败性：`simTime` 走整数文本 ⇒ `11` ⇒ 红；`simTime` 走 4 位舍入（`11.0000`）⇒ 红；
    /// `x`/`y`/`radian` 走 4 位舍入口径（`2615.0042`）⇒ 红；`speed` 走整数 ⇒ `28.828125`
    /// 变成 `28` 或 `28.0` ⇒ 红；列序错（`z` 与 `radian` 互换）⇒ 红；行尾用 `\n` ⇒ 红。
    #[test]
    fn trajectory_row_is_the_probed_original_line_verbatim() {
        let mut rec = ResultRecorder::default();
        rec.push_trajectory("1_11_1", sample());
        let want = concat!(
            "simTime,vehicleId,x,y,z,radian,speed\r\n",
            "11.0,1_11_1,2615.0041627524874,1980.045829831799,0.0,-0.004922772450190918,28.828125\r\n",
        );
        assert_eq!(rec.trajectory_csv_text(), want);
    }

    /// 整数形态的 `simTime` / `speed` 必须带 `.0`（`spec.md` §4.5「整数值必须带 `.0`」）。
    ///
    /// 判别样本：`sim_time = 1.0f32`、`speed = 0.0f32` ⇒ 文本必须是 `1.0` / `0.0`，
    /// 不是 `1` / `0`，也不是 `1.0000`（4 位舍入口径）。
    ///
    /// 可失败性：`simTime` 走整数入口 ⇒ `1` ⇒ 红；`speed` 走整数入口 ⇒ `0` ⇒ 红。
    #[test]
    fn integral_sim_time_and_speed_keep_a_single_dot_zero() {
        let mut rec = ResultRecorder::default();
        rec.push_trajectory(
            "a",
            TrajectorySample { sim_time: 1.0, x: 0.0, y: 0.0, z: 0.0, radian: 0.0, speed: 0.0 },
        );
        let text = rec.trajectory_csv_text();
        let row = text.split(CRLF).nth(1).expect("数据行必须存在");
        assert_eq!(row, "1.0,a,0.0,0.0,0.0,0.0,0.0", "整数数值列必须是 `N.0` 形态");
    }

    /// 行序：按 `vehicleId` **字典序**分组（组内按采样先后），不是插入序、不是时间序。
    ///
    /// 判别样本 `b` / `a` / `10` / `9`：字典序为 `10 < 9 < a < b`（与数值序 `9 < 10`、
    /// 插入序 `b,a,10,9` 都不相同）。依据 `SimResultUtilsV3.java:167` 的 `Collections.sort`。
    ///
    /// 可失败性：换成插入序 / 数值序 / 按时间排序 ⇒ 首现顺序断言红。
    #[test]
    fn trajectory_rows_are_grouped_by_vehicle_id_lexicographically() {
        let mut rec = ResultRecorder::default();
        for id in ["b", "a", "10", "9"] {
            // 每车两条：组内必须连续（同 id 的两行之间不得插入别的车）
            rec.push_trajectory(id, sample());
            rec.push_trajectory(id, sample());
        }
        let text = rec.trajectory_csv_text();
        let ids: Vec<&str> = text
            .split(CRLF)
            .skip(1)
            .filter(|l| !l.is_empty())
            .map(|l| l.split(',').nth(1).expect("第 2 列是 vehicleId"))
            .collect();
        assert_eq!(ids, vec!["10", "10", "9", "9", "a", "a", "b", "b"], "分组序必须是 vehicleId 字典序且组内连续");
    }

    /// 分组键必须是**车辆编号**且按**字典序**（原版 `Collections.sort`）——
    /// 这条只锁容器层的排序契约，真正的「文件里按 id 分组」断言归 T-801-04。
    ///
    /// 判别样本：`10_x` 与 `9_x` —— 字典序（`"10" < "9"`）与「自然数字序」给出相反顺序，
    /// 用插入序 `9` 在前更能区分「BTreeMap 真的按 key 排」与「碰巧按插入序」。
    ///
    /// 可失败性：把 `trajectories` 换成 `Vec<(String, Vec<_>)>`（插入序）⇒ 红。
    #[test]
    fn trajectory_groups_are_keyed_by_vehicle_id_in_lexicographic_order() {
        let mut rec = ResultRecorder::default();
        rec.push_trajectory("9_a", sample());
        rec.push_trajectory("10_b", sample());

        let keys: Vec<&str> = rec.trajectories.keys().map(String::as_str).collect();
        assert_eq!(keys, vec!["10_b", "9_a"], "分组序必须是 vehicleId 字典序，不是插入序");
    }

    // ============ 每步记账（`record_step`，AC1/AC3 的容器层口径）============

    /// 每步每车**恰好一条**采样，且同一步的所有车共用同一个时刻（AC1/AC4 的记账语义）。
    ///
    /// 期望值来源：AC1「2 车 × 3 步 ⇒ 1 + 6 行」。可失败性：只在调用时刻采一次 ⇒ 2 行 ⇒ 红；
    /// 按时间交错（不分车）⇒ 分组断言红。
    #[test]
    fn record_step_samples_every_vehicle_once_per_call() {
        let mut sim = sim_with_vehicles(&[(1, 1, 50.0), (1, 2, 20.0)]);
        let mut rec = ResultRecorder::default();
        assert!(rec.is_empty(), "步进前不得有任何采样");
        for _ in 0..3 {
            sim.step();
            rec.record_step(&sim);
        }
        let rows = rows(&rec);
        assert_eq!(rows.len(), 6, "2 车 × 3 步 = 6 条采样");
        // 组内连续 + 字典序（v0 在 v1 前）
        let ids: Vec<&str> = rows.iter().map(|r| r[1].as_str()).collect();
        assert_eq!(ids, vec!["v0", "v0", "v0", "v1", "v1", "v1"]);
        // 3 个不同时刻，且每辆车的时刻序列相同（同一时刻口径）
        let t0: Vec<&str> = rows[..3].iter().map(|r| r[0].as_str()).collect();
        let t1: Vec<&str> = rows[3..].iter().map(|r| r[0].as_str()).collect();
        assert_eq!(t0, t1, "同一步内所有车必须共用同一时刻");
        assert_eq!(t0, vec!["0.1", "0.2", "0.3"], "时刻是 float 文本且逐步递增");
    }

    /// 列语义（AC3）：`z` 恒 `0.0`、`x`/`y` 是车道中心坐标、`radian` 是**段方向角**。
    ///
    /// 期望值**手算**自合成几何（不复用实现表达式）：
    /// - 沿 +x 的路 1 车道 2（偏移 +1.75）、里程 50 ⇒ `(50.0, 1.75)`，段方向角 `atan2(0, 100) = 0`；
    /// - 沿 +y 的路 2 车道 1（法向 (−1,0)、偏移 −1.75）、里程 50 ⇒ `(1.75, 50.0)`，
    ///   段方向角 `atan2(100, 0) = π/2 = 1.5707963267948966`。
    ///
    /// 可失败性：`x`/`y` 走 4 位舍入口径（`1.75`→`1.75` 不变，但 `radian` 的 π/2 会变成
    /// `1.5708`）⇒ 第二条行断言红；`radian` 恒 0 ⇒ 第二条红；`z` 写成 0（整数文本）⇒ 红；
    /// 时刻用整数步数 ⇒ `0` ⇒ 红。
    #[test]
    fn record_step_row_columns_follow_the_probed_semantics() {
        let sim = sim_with_vehicles(&[(1, 2, 50.0), (2, 1, 50.0)]);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        let rows = rows(&rec);
        assert_eq!(
            rows[0],
            vec!["0.0", "v0", "50.0", "1.75", "0.0", "0.0", "0.0"],
            "沿 +x 的车：simTime,vehicleId,x,y,z,radian,speed"
        );
        assert_eq!(
            rows[1],
            vec!["0.0", "v1", "1.75", "50.0", "0.0", "1.5707963267948966", "0.0"],
            "沿 +y 的车：radian 必须是 π/2 的全精度 double 文本"
        );
    }

    /// 空仿真（无车）⇒ **轨迹表**一条采样都不产生（AC6「无采样不建文件」的容器层前提）。
    ///
    /// 队列侧是另一条契约（「恒写」）：本 fixture 的车道 `node_id` 全 0 ⇒ 队列也不产行；
    /// 有信控车道时空场景仍逐行产 `0.0`，由
    /// `queue_rows_only_cover_signalized_lanes_and_render_float_text` 锁住。
    ///
    /// 可失败性：为「每步固定写 N 条」之类的实现 ⇒ 行数红。
    #[test]
    fn record_step_without_vehicles_produces_no_samples() {
        let sim = Simulator::new(straight_net(), 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(rec.trajectory_row_count(), 0);
        assert!(rec.is_empty(), "无车 ⇒ 两张表都空（队列在 05 才接入）");
    }

    /// Falsify：车所在**路段不存在** / 里程是 `NaN` / 里程极负 —— 采样不得 panic，
    /// 也不得产出 `NaN` 文本。
    ///
    /// 为什么要有这条：`record_step` 里 `sim.net.roads.get(&v.edge)` 与
    /// `segment_longitudinal_radian` 都吃外部数据（路网/车辆字段），任一为坏值时
    /// 若直接 `unwrap` 会打死整个 socket 服务（威胁模型 R2 的同族风险）。
    ///
    /// 可失败性：把 `None => 0.0` 换成 `unwrap()` ⇒ 本条 panic ⇒ 红。
    #[test]
    fn record_step_survives_missing_road_and_non_finite_position() {
        let mut sim = Simulator::new(straight_net(), 0.1);
        // (a) 路段不在路网里：`x_y` 退化为 (0,0)、`radian` 退化为 0.0
        sim.insert_external_vehicle("ghost", &VehicleParams::default(), Landing::on_road(99, 1, 10.0));
        // (b) 里程为 NaN：几何路径不得 panic、不得产出 NaN 文本
        sim.insert_external_vehicle("nan", &VehicleParams::default(), Landing::on_road(1, 1, 10.0));
        sim.vehicles.get_mut("nan").expect("在网").pos = f64::NAN;
        // (c) 连接器相位的极负里程（负里程 = 连接器）：取首段方向，不 panic
        sim.insert_external_vehicle("conn", &VehicleParams::default(), Landing::on_road(1, 1, 10.0));
        sim.vehicles.get_mut("conn").expect("在网").pos = -1.0e9;

        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(rec.trajectory_row_count(), 3, "三辆车都必须留下一条采样");
        let text = rec.trajectory_csv_text();
        assert!(!text.contains("NaN"), "不得产出 NaN 文本：{text}");
        // (c) 连接器相位：沿**首段**向后外推 1e9 米（`extrapolate_back` 的既有口径），
        //     角取首段方向（0.0）⇒ 与坐标自洽。speed 是默认车型的 normSpeed（16.67）。
        assert_eq!(
            rows(&rec)[0],
            vec!["0.0", "conn", "-1000000000.0", "-1.75", "0.0", "0.0", "16.67"]
        );
        // (a) 路段不存在：坐标退化 (0,0)、角 0.0（不 panic、不产出 NaN）
        assert_eq!(rows(&rec)[1], vec!["0.0", "ghost", "0.0", "0.0", "0.0", "0.0", "16.67"]);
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
    /// 可失败性：漏掉 `speed < 0.1` ⇒ 30.0 ⇒ 红；用 `<=` 而非 `<`（0.05 仍算）⇒ 不影响本条，
    /// 但把阈值写成 `speed < 5.0` ⇒ 快车被算入 ⇒ 红。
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
    /// 可失败性：把 `left > max` 写成 `max = left.max(max)` 的 NaN 传导形态 ⇒ NaN 断言红；
    /// 把 `>= 0.1` 写成 `> 0.1` ⇒ 速度 0.1 的车被计入 ⇒ 最后一条断言红。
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
        sim.vehicles.get_mut("nan").expect("在网").pos = f64::NAN;
        put(&mut sim, "edge_speed", 1, 1, 50.0, 0.1);
        let mut rec = ResultRecorder::default();
        rec.record_step(&sim);
        assert_eq!(
            qrows(&rec),
            vec![vec!["0.0", "1", "1", "0.0"]],
            "NaN 里程不参与、速度恰 0.1 不计入（严格小于）⇒ 0.0，且不得是 NaN"
        );
    }

    /// 真实路网（**默认跳过**，设 `NET_REAL_NET=<路网.xml>` 时执行）：AC1 的「恰 9 条」。    ///
    /// 期望集合是 `runs/highM_decoded.xml` 的 `<lane nodeId>` 属性逐字摘录
    /// （road1=1 / road2=2 / road3=2 / road4=0 / road5=1）：
    /// `(1,1)(1,2)(2,1)(2,2)(2,3)(3,1)(3,2)(3,3)(5,1)`，`road4` 两条**不**出现。
    #[test]
    fn real_network_queue_rows_cover_exactly_nine_lanes() {
        let Ok(path) = std::env::var("NET_REAL_NET") else { return };
        let net = crate::network::load_network(std::path::Path::new(&path)).expect("路网可解析");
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
