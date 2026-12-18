//! 步观察者快照 seam（TD-189 / T-123A）：统一外部观察者与步内统计读取车辆状态的入口。
//!
//! **为什么需要这层**：`ResultRecorder::record_step`、`traj_diag`、`stat_edge_time_series`
//! 与 `emit_bsms` 各自遍历 `sim.vehicles` 并各自重算 `x_y` / 方向角 / 排序；同一辆车
//! 在一处按字典序、另一处按 `HashMap` 迭代序，既重复又难保确定性。
//!
//! `VehicleSample` 只持有 `id + &Vehicle + &Network`，几何量（`x_y` / `heading_radian`）
//! 按需计算且算法与原各处逐字相同；`vehicle_samples()` 返回**按 id 字典序**的确定性
//! 快照（供低频外部观察者）；`vehicle_samples_for_ids(ids)` 按**显式 id 切片**取样本
//! （`stat_edge_time_series` 与 `step_ids` 外读共用；`emit_bsms` 因借用约束逐 id 直接调
//! [`Simulator::vehicle_sample`] —— 同一底层原语；步内热路径零排序、零克隆）；
//! 公开的 `vehicle_samples_from_step_ids()` 只是它在 `step_ids` 字段上的委托
//! （步后外读契约，TD-199 / 批次 129）。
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

    /// 按给定有序 id 切片取车辆样本（`stat_edge_time_series` 与 `step_ids` 外读共用；
    /// `emit_bsms` 因借用约束逐 id 直接调 [`Self::vehicle_sample`]——同一底层原语）。
    ///
    /// **契约**：`ids` 须是 `update_vehicles` 产出的按字典序有序车队快照（`LaneIndex::ids`
    /// 或步末写回的 `step_ids`）；本方法**不排序、不分配、不克隆**（保留 TD-183/185/189 的
    /// `String` 回收路径）。其中不在 `vehicles` 表里的 id（本步已驶出）由
    /// [`Self::vehicle_sample`] 的 `get` 跳过，与旧实现「只遍历在网车」逐项等价。
    pub(super) fn vehicle_samples_for_ids<'a>(
        &'a self,
        ids: &'a [String],
    ) -> impl Iterator<Item = VehicleSample<'a>> + 'a {
        ids.iter().filter_map(move |id| self.vehicle_sample(id))
    }

    /// 步后外读契约：按 `step_ids`（`step()` 末尾写回的有序快照）返回车辆样本（零排序）。
    ///
    /// 供 `traj_diag` 等逐步全量观察者在 `step()` **之后**调用（TD-185 / 批次 124），
    /// 不再每步 `keys()` 收集 + 排序；本方法只是 [`Self::vehicle_samples_for_ids`] 在
    /// `self.step_ids` 上的委托（TD-199 / 批次 129），公开签名与语义不变。
    pub fn vehicle_samples_from_step_ids(
        &self,
    ) -> impl Iterator<Item = VehicleSample<'_>> + '_ {
        self.vehicle_samples_for_ids(&self.step_ids)
    }
}
