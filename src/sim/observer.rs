//! 步观察者快照 seam（TD-189 / T-123A）：统一外部观察者与步内统计读取车辆状态的入口。
//!
//! **为什么需要这层**：`ResultRecorder::record_step`、`traj_diag`、`stat_edge_time_series`
//! 与 `emit_bsms` 各自遍历 `sim.vehicles` 并各自重算 `x_y` / 方向角 / 排序；同一辆车
//! 在一处按字典序、另一处按 `HashMap` 迭代序，既重复又难保确定性。
//!
//! `VehicleSample` 只持有 `id + &Vehicle + &Network`，几何量（`x_y` / `heading_radian`）
//! 按需计算且算法与原各处逐字相同；`vehicle_samples()` 返回**按 id 字典序**的确定性
//! 快照（供低频外部观察者），`vehicle_samples_from_step_ids()` 复用 `update_vehicles`
//! 已排好序的 `step_ids`（步内热路径零排序、零克隆）。
//!
//! **默认路径不变**：几何公式未改；`traj_diag` 仍按同一字典序、同一数值范围输出；
//! G1 逐字节是硬判据。

use super::{Simulator, Vehicle};
use crate::network::Network;

/// 一辆车在观察者视角下的只读样本（几何量惰性计算，避免未使用时付代价）。
#[derive(Clone, Copy)]
pub struct VehicleSample<'a> {
    /// 车辆 id（`vehicles` 表的键）。
    pub id: &'a str,
    /// 内核车辆状态视图。
    pub vehicle: &'a Vehicle,
    net: &'a Network,
}

impl<'a> VehicleSample<'a> {
    /// 车辆中心坐标投影（与 `Vehicle::x_y` 同一实现）。
    pub fn x_y(&self) -> (f64, f64) {
        self.vehicle.x_y(self.net)
    }

    /// 车头方向角（弧度）：所在路段折线的纵向角，未知边回落 0.0。
    pub fn heading_radian(&self) -> f64 {
        self.net
            .roads
            .get(&self.vehicle.edge)
            .map(|road| crate::geom::segment_longitudinal_radian(road, self.vehicle.pos))
            .unwrap_or(0.0)
    }
}

impl Simulator {
    /// 单 id 车辆样本（缺失返回 `None`）；不排他、不分配。
    pub(super) fn vehicle_sample<'a>(&'a self, id: &'a str) -> Option<VehicleSample<'a>> {
        let vehicle = self.vehicles.get(id)?;
        Some(VehicleSample {
            id,
            vehicle,
            net: &self.net,
        })
    }

    /// 全车确定性快照：按 id 字典序（低频外部观察者使用；会分配一个 Vec）。
    pub fn vehicle_samples(&self) -> Vec<VehicleSample<'_>> {
        let mut ids: Vec<&str> = self.vehicles.keys().map(String::as_str).collect();
        ids.sort_unstable();
        ids.into_iter()
            .filter_map(|id| self.vehicle_sample(id))
            .collect()
    }

    /// 步内热路径：复用 `update_vehicles` 已按字典序收集好的 `step_ids`（零排序）。
    ///
    /// 已在本步被移除的 id 由 `vehicle_sample` 的 `get` 跳过，与旧实现「只遍历在网车」
    /// 同序等价。`traj_diag` 等逐步全量观察者同样直接复用该顺序（TD-185 / 批次 124），
    /// 不再每步 `keys()` 收集 + 排序。
    pub fn vehicle_samples_from_step_ids(
        &self,
    ) -> impl Iterator<Item = VehicleSample<'_>> + '_ {
        self.step_ids
            .iter()
            .filter_map(move |id| self.vehicle_sample(id))
    }
}
