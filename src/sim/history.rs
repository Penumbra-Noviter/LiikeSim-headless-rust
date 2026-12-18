//! 车辆与路段历史统计的唯一 owner（`sim` 的后代模块，批次 130 / T-130C）。
//!
//! 本模块承接 `Simulator` 上两张**历史表**的全部写入与读面：
//! - 车辆逐边统计 `veh_stats`：出生建条目（`record_birth`）、每步每车一次采样
//!   （`record_vehicle_samples`）、进出边的时间记号（`stat_enter_edge` / `stat_leave_edge`）；
//! - 路段时间序列表 `edge_time_stats`：进入计数（`stat_entrance_count`）、驶离通行时间桶
//!   （`stat_leave_edge`）、逐边 10 Hz 速度/加速度均值（`stat_edge_time_series`）与读访问器
//!   （`time_bucket` / `edge_time_stats` / `time_entrance_vehicle_count` /
//!   `time_exit_vehicle_travel_time` / `time_vehicle_speed_accel`）。
//!
//! **为什么单独成模块**：此前这两个表由 `sim.rs`（出生/step 4b/进入计数/时间序列）、
//! `sim/motion.rs`（进出边）三处写入，同一个「10 Hz 桶、按边归属、无车写 `(0.0, 0.0)`」
//! 口径没有单一归处。现在写入点只经本模块方法；`birth_vehicle` / `update_vehicles` /
//! `step` / `apply_motion` 只负责在既有次序调用它们。
//!
//! **行为保持**：表达式、桶键算法、饱和累加、写入次序、无车 `(0.0, 0.0)` 口径逐字保留；
//! 判据 = 既有统计/重置/移除测试 + 默认路径 G1 逐字节。
//!
//! **可见性**：方法按原调用面保持 `pub(super)` 或 `pub`；类型与 `Simulator` 字段仍归
//! `sim.rs`，不新增对外 `pub` 项。

use std::collections::BTreeMap;

use super::{EdgeTimeStats, Simulator};

impl Simulator {
    /// 出生统计登记：`veh_stats` 条目在出生即建；有 `entrance_t` 时写该边进入时刻并记
    /// `timeEntranceVehicleCount`，`None`（外部注入车）两处都不写。
    pub(super) fn record_birth(&mut self, id: &str, edge: i32, entrance_t: Option<f64>) {
        {
            let stats = self.veh_stats.entry(id.to_string()).or_default();
            if let Some(t) = entrance_t {
                stats.edges.entry(edge).or_default().entrance_t = Some(t);
            }
        }
        if let Some(t) = entrance_t {
            self.stat_entrance_count(edge, t);
        }
    }

    /// 每车每步一次的速度/加速度采样，记到**步后**所在边（原版 `UpdateVehicleLocation`，
    /// 共识 §4.6 的 A4 口径）。
    ///
    /// **口径偏差留痕（A4，中置信）**：原版在「静止分支」与「每段跨过」各自追加一次样本，
    /// 边界步可能**双计**；本实现严格「每车每步一次」。两者只影响 `edgeAverageSpeed` /
    /// `edgeAverageAcceleration` 的均值（样本数差 ≤ 跨界次数），由 T-110 的
    /// `getAllVehiclesStatistics` 对拍（容差 5%）裁定；不影响任何仿真位移。
    ///
    /// 三条实现口径：
    /// - 每车每步**只记一次**（单一遍历，不存在「静止分支 + 跨段分支」双记的可能）；
    /// - 本步驶出路网的车已从 `vehicles` 移除 ⇒ 不给它本步样本（它已不在路网上）；
    /// - 遍历 `ids`（`ids.sort()` 的固定顺序）⇒ 与 `HashMap` 迭代序无关（共识 §7 R1）。
    pub(super) fn record_vehicle_samples(&mut self, ids: &[String]) {
        let _g = crate::prof::guard(crate::prof::UV_VEH_STATS);
        for id in ids {
            let Some(v) = self.vehicles.get(id) else { continue };
            let e = if let Some(stat) = self.veh_stats.get_mut(id) {
                stat.edges.entry(v.edge).or_default()
            } else {
                self.veh_stats
                    .entry(id.clone())
                    .or_default()
                    .edges
                    .entry(v.edge)
                    .or_default()
            };
            e.speed_sum += v.speed;
            e.speed_n += 1;
            e.accel_sum += v.accel;
            e.accel_n += 1;
        }
    }

    /// 记一次「进入某条边」：写该车该边的 `edgeEntranceTime`（原版 `setEdgeEntranceTime`）。
    pub(super) fn stat_enter_edge(&mut self, id: &str, edge: i32, t: f64) {
        self.veh_stats
            .entry(id.to_string())
            .or_default()
            .edges
            .entry(edge)
            .or_default()
            .entrance_t = Some(t);
    }

    /// 记一次「驶离某边」：`edgeTravelTime = 离开时刻 − 进入时刻`。
    /// 没有进入时刻（外部添加车辆的首条边）时不写，与原版一致。
    ///
    /// **T-303 追加**：同一时点、同一个 `travelTime` 也追加进
    /// `timeExitVehicleTravelTimeList` 的当前时间桶（源码 `UpdateVehicleLocation:191-201`
    /// 两件事写在同一段代码里：先写该车 `edgeTravelTime`，再往边的
    /// `timeExitVehicleTravelTimeList` 按其 `ArrayList.add` 追加）。
    pub(super) fn stat_leave_edge(&mut self, id: &str, edge: i32, t: f64) {
        let Some(stat) = self.veh_stats.get_mut(id).and_then(|s| s.edges.get_mut(&edge)) else { return };
        let Some(t0) = stat.entrance_t else { return };
        let travel = t - t0;
        stat.travel_t = Some(travel);
        let b = Self::time_bucket(t);
        self.edge_time_stats
            .entry(edge)
            .or_default()
            .exit_travel
            .entry(b)
            .or_default()
            .push(travel);
    }

    /// 时间桶键：`round(t × 10)` 的 10 Hz 整数键。
    ///
    /// 键是 **10 Hz 浮点**（30 s ⇒ 300 键、0 个整秒键，键值形如 `0.2 / 0.7 / 19.2`）⇒
    /// 桶号 = `round(current_time * 10)`。
    ///
    /// 为什么内部不用浮点键：`currentTime` 是逐帧浮点累加，`0.1` 累加十次 ≠ `1.0`，
    /// 同一物理时刻可能落到 `2.2999999` 与 `2.3000001` 两个键上（本项目已踩过的坑族）。
    /// 取整后同一桶必然合并；输出时再转回一位小数的浮点文本（协议层的活，不在本模块）。
    ///
    /// **饱和**：`1e9 s` 之类的极端时刻 `* 10` 后仍远小于 `i64::MAX`（≈9.2e18），
    /// 但 Rust 的浮点→整数 `as` 本身就是**饱和转换**（不 UB、不 panic、不回绕），
    /// 因此超大输入只会退化成「所有时刻落进同一个极值桶」。`NaN` 显式归 0：
    /// `NaN as i64 == 0`，不显式处理会与「时刻 0 投放」混淆。
    pub fn time_bucket(t: f64) -> i64 {
        let v = (t * 10.0).round();
        if v.is_nan() { 0 } else { v as i64 }
    }

    /// 读取某条边的时间序列统计（路段族 4 个 `time*` 属性的数据源）。
    ///
    /// 返回 `None` = 该边从未被写过。协议层据此输出空对象 `{}`；**不要**把它与
    /// 「有条目但值为 0」混为一谈——后者是「跑到该步时该边无车」，其速度/加速度
    /// 均值是 `0.0`（不是 `-1`）。边号不存在时同样返回 `None`（只查表、不校验路网）。
    pub fn edge_time_stats(&self, edge: i32) -> Option<&EdgeTimeStats> {
        self.edge_time_stats.get(&edge)
    }

    /// `timeEntranceVehicleCount` 的原始桶表：桶号 → 该桶内投放到 `edge` 的车辆数。
    ///
    /// 边不存在 / 尚无投放 ⇒ 空表（返回静态空表的引用，调用方无需判 `Option`）。
    /// 键是 [`Self::time_bucket`] 的整数桶号，协议层负责转回 `0.2 / 0.7` 这类浮点文本。
    pub fn time_entrance_vehicle_count(&self, edge: i32) -> &BTreeMap<i64, u32> {
        static EMPTY: BTreeMap<i64, u32> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.entrance_count)
            .unwrap_or(&EMPTY)
    }

    /// `timeExitVehicleTravelTimeList` 的原始桶表：桶号 → 该桶内驶离 `edge` 的各车通行时间。
    ///
    /// 一个桶里可以有**多个**值（同桶多车驶离），原版是 `ArrayList` 逐条 `add`，
    /// 因此不是求和也不是覆盖。边不存在 / 尚无驶离 ⇒ 空表。
    pub fn time_exit_vehicle_travel_time(&self, edge: i32) -> &BTreeMap<i64, Vec<f64>> {
        static EMPTY: BTreeMap<i64, Vec<f64>> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.exit_travel)
            .unwrap_or(&EMPTY)
    }

    /// `timeVehicleAverageSpeed` 与 `timeVehicleAverageAcceleration` 的原始桶表：
    /// 桶号 → (该边在网车速度算术均值, 加速度算术均值)。
    ///
    /// **无车时值为 `(0.0, 0.0)`**（源码 `VehicleStatistics.java:436-437` 的字面 `0.0f`），
    /// 与 `vehicleAverageSpeed` 的「无车 ⇒ `-1`」口径**相反**——两处不可统一。
    ///
    /// 两张属性表同点同源、桶键必然一致，故返回同一张表的一对值，而不是两个访问器
    /// （避免调用方自行拼装两个可能不同步的 map）。
    pub fn time_vehicle_speed_accel(&self, edge: i32) -> &BTreeMap<i64, (f64, f64)> {
        static EMPTY: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
        self.edge_time_stats
            .get(&edge)
            .map(|s| &s.speed_accel)
            .unwrap_or(&EMPTY)
    }

    /// 记一次「投放」到某边（`timeEntranceVehicleCount`，源码 `VehicleManagement.java:327-331`）。
    ///
    /// **只在投放时调用**（自然投放 `try_spawn`）；「驶入新边」是另一个时机，不记这里
    /// （工单「已知陷阱 2」）。同桶再次投放逐次 +1。
    fn stat_entrance_count(&mut self, edge: i32, t: f64) {
        let b = Self::time_bucket(t);
        let n = self
            .edge_time_stats
            .entry(edge)
            .or_default()
            .entrance_count
            .entry(b)
            .or_insert(0);
        // 饱和累加：原版是 `Integer + 1`（会溢出回绕成负数），本实现选择饱和
        // （一个桶里堆 43 亿辆车的输入不存在；饱和比回绕更安全，且不改变任何真实输入）。
        *n = n.saturating_add(1);
    }

    /// 每步写 `timeVehicleAverageSpeed` / `timeVehicleAverageAcceleration`
    /// （源码 `VehicleStatistics.edgeStatistic:413-438`）。
    ///
    /// 口径（与 `CONSENSUS.md` §3.1 同源）：
    /// - 统计**每条已存在的边**（原版遍历 `edgeDtoHashMap.keySet()`）；
    /// - 分子是**在网 `isActive` 车**：本实现用 [`Vehicle::on_road_phase`] 过滤（排除连接器
    ///   相位车，原版那类车已被移出 `laneVehicleNum`）；
    /// - 无车 ⇒ 写 `(0.0, 0.0)`（**不是 `-1`**）。
    ///
    /// 每步都写（不分整秒）⇒ 桶按 10 Hz 键累积、不淘汰（原版同样不淘汰）。
    ///
    /// **不进任何动力学判定**：本函数只读车辆状态、只写本表，因此默认路径的轨迹
    /// 逐字节不变（G1 护栏）。
    ///
    /// 入参 `ids` = 本步 `update_vehicles` 产出的有序车队快照（同一步显式传值，
    /// TD-199 / 批次 129；不再读 `self.step_ids` 字段）。
    pub(super) fn stat_edge_time_series(&mut self, ids: &[String]) {
        let b = Self::time_bucket(self.current_time());
        // 一遍遍历车辆表、按边分流累加（避免对每条边各扫一遍车表 ⇒ O(E×V)）。
        // `BTreeMap` 而非 `HashMap`：写入顺序确定，不依赖 `HashMap` 迭代序。
        let mut acc: BTreeMap<i32, (f64, f64, u32)> = BTreeMap::new();
        for sample in self.vehicle_samples_for_ids(ids) {
            let v = sample.vehicle;
            if !v.on_road_phase() {
                continue;
            }
            let e = acc.entry(v.edge).or_insert((0.0, 0.0, 0));
            e.0 += v.speed;
            e.1 += v.accel;
            e.2 += 1;
        }
        for road_no in self.net.roads.keys() {
            let (mean_speed, mean_accel) = match acc.get(road_no) {
                Some(&(sp, ac, n)) if n > 0 => (sp / n as f64, ac / n as f64),
                // 无车（以及只有连接器相位车的边）⇒ 0.0，不是 -1
                _ => (0.0, 0.0),
            };
            self.edge_time_stats
                .entry(*road_no)
                .or_default()
                .speed_accel
                .insert(b, (mean_speed, mean_accel));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use crate::sim::test_support::*;
    use crate::sim::{Landing, VehicleParams};

    include!("tests/history.rs");
}
