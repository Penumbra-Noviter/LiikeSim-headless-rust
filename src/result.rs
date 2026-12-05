//! 结果文件记账容器与两份文本序列化骨架（T-801-03）。
//!
//! 分工：本模块只管**数据形态**（两张表）与**文本形态**（表头逐字 + CRLF），
//! 完全不碰 IO —— 建目录/创建/写入/错误吞掉在 `crate::result_api`。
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
//!
//! # 本票的范围（骨架，不是完成态）
//!
//! 文件内容**只有表头**：轨迹采样在 T-801-04 落地、队列聚合在 T-801-05 落地。
//! 数据行的数值文本一律走 `crate::proto_util::{java_float_text, java_double_text}`
//! （T-801-02 升格的两个全库唯一入口），**不得**在本模块新写第 N 份数值格式。
//!
//! 为什么容器放在这里而不是仿真器里：`src/sim.rs` 全批零 diff 是 G1 结构性护栏
//! （`spec.md` §4.2 / §8.1）—— 记账是**服务端构造期持有的只读观察者**，
//! 仿真器的字段、构造函数、`step()` 一个字都不动。

use std::collections::BTreeMap;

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
/// 本票只建立容器与文本骨架：入账的**调用点**（轨迹采样 T-801-04、队列聚合 T-801-05）
/// 尚未接线，故 `push_*` 目前只有单测消费者。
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

    /// 队列结果文件的全文：表头 + CRLF（**本票只有表头**）。
    ///
    /// T-801-05 会在表头之后接上数据行（列序 `时间,路段编号,车道编号,排队长度`，
    /// 数值文本走 `proto_util::java_float_text`）。这个函数签名已经是终态，
    /// 05 只需在中间插入行循环，不必改调用方。
    pub fn queue_csv_text(&self) -> String {
        let mut out = String::with_capacity(QUEUE_HEADER.len() + CRLF.len());
        out.push_str(QUEUE_HEADER);
        out.push_str(CRLF);
        out
    }

    /// 轨迹结果文件的全文：表头 + CRLF（**本票只有表头**）。
    ///
    /// T-801-04 会在表头之后按 `vehicleId` 字典序接上分组数据行。
    /// 注意 `z` 列恒 `0.0`、`x`/`y`/`radian` 走 double 文本、`simTime`/`speed` 走 float 文本。
    pub fn trajectory_csv_text(&self) -> String {
        let mut out = String::with_capacity(TRAJECTORY_HEADER.len() + CRLF.len());
        out.push_str(TRAJECTORY_HEADER);
        out.push_str(CRLF);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
