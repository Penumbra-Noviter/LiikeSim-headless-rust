//! 内核协议视图 / 命令 seam（TD-187 / T-120B）：车辆、行人、信号三个协议族只做
//! 参数解析与响应格式化，对 `Simulator` 状态的读写一律经本模块的方法。
//!
//! **为什么需要这层**：协议族模块此前直接伸手读写 `sim.vehicles` / `sim.people` /
//! `sim.signals` / `sim.net` / `sim.dt` / `sim.veh_stats` 等内核字段，响应装配与
//! 内核表示耦合；字段一旦调整就要在多个协议族里同步改。本模块把「协议需要的投影
//! 与命令」收回 `sim` 的后代模块：属性装配只表达要什么（坐标、加速度、车型名、
//! 最大速度），命令只表达做什么（注入速度、写目标车道、写路线并重算）。
//!
//! **可见性**：全部方法 `pub(crate)`，不新增对外 `pub` API。批次 134 / T-134D（TD-208）起
//! `Simulator` 的全部字段已私有 ⇒ 同 crate 的协议族/`queue_stat`/`result`/bin 无法直读字段，
//! **编译器就是 seam**。批次 135 / T-135A 删除了原 source-scan 词法扫描器与其 8 条自测
//! （私有化后已无守护对象）；本文件只保留 production seam 与 1 条行为测试。
//!
//! **默认路径零影响**：只有调用相应协议命令才会进入这些方法；`traj_diag` 不经过
//! 协议层 ⇒ G1 逐字节不变。

use std::collections::BTreeMap;

use crate::geom::{project_to_connector, project_to_lane};
use crate::network::Road;
use crate::people::Person;
use crate::signal::{DurationError, Intersection, RejectReason};

use super::{Landing, Simulator, VehStats, Vehicle};

impl Simulator {
    // ------------------------------------------------------------ 车辆协议视图

    /// 车是否存在（替代 `sim.vehicles.contains_key(id)`）。
    pub(crate) fn protocol_has_vehicle(&self, id: &str) -> bool {
        self.vehicles.contains_key(id)
    }

    /// 只读车辆视图（替代 `sim.vehicles.get(id)`）。
    pub(crate) fn protocol_vehicle(&self, id: &str) -> Option<&Vehicle> {
        self.vehicles.get(id)
    }

    /// 车辆所在路段（替代 `sim.vehicles.get(id).map(|v| v.edge)`）。
    pub(crate) fn protocol_vehicle_edge(&self, id: &str) -> Option<i32> {
        self.vehicles.get(id).map(|v| v.edge)
    }

    /// 车辆车型 id（替代 `sim.vehicles.get(id).map(|v| v.params.type_id)`）。
    pub(crate) fn protocol_vehicle_type_id(&self, id: &str) -> Option<i32> {
        self.vehicles.get(id).map(|v| v.params.type_id)
    }

    /// 协议口径的步内加速度：`(speed − lastSpeed) / dt`，`dt <= 0` 回落缓存值。
    pub(crate) fn protocol_vehicle_acceleration(&self, v: &Vehicle) -> f64 {
        if self.dt > 0.0 {
            (v.speed - v.last_speed) / self.dt
        } else {
            v.accel
        }
    }

    /// 车辆当前位置的 `(x, y)` 投影（内核负责几何表示）。
    pub(crate) fn protocol_vehicle_xy(&self, v: &Vehicle) -> (f64, f64) {
        v.x_y(&self.net)
    }

    /// 车辆所在路段的段方向角（度）；未知边回落 0.0。
    pub(crate) fn protocol_vehicle_angle_deg(&self, v: &Vehicle) -> f64 {
        self.net.roads.get(&v.edge).map_or(0.0, |road| {
            crate::geom::segment_longitudinal_radian(road, v.pos).to_degrees()
        })
    }

    /// 共享车型最大速度（VSL / setSingleVehicleMaxSpeed 写同一张表），缺失回落车辆常量。
    pub(crate) fn protocol_vehicle_max_speed(&self, v: &Vehicle) -> f64 {
        self.type_max_speed(v.params.type_id).unwrap_or(v.params.max_speed)
    }

    /// 车型中文名（`vehicleType` 属性）；缺失返回空串。
    pub(crate) fn protocol_vehicle_type_class_name(&self, type_id: i32) -> String {
        self.type_class_name.get(&type_id).cloned().unwrap_or_default()
    }

    /// 路段视图（替代 `sim.net.roads.get(&edge)`）。
    pub(crate) fn protocol_road(&self, edge: i32) -> Option<&Road> {
        self.net.roads.get(&edge)
    }

    /// 全部路段只读迭代（`queue_stat::record_queue` 的读面；替代 `sim.net.roads` 直读；
    /// 批次 134 / T-134D，TD-208）。
    pub(crate) fn protocol_roads(&self) -> impl Iterator<Item = (&i32, &Road)> {
        self.net.roads.iter()
    }

    /// RSU 是否存在且处于启用状态（协议层只读判定；替代 `sim.net.rsu` 直读）。
    ///
    /// 只读 `net.rsu` 的 `enabled` 与 `name` 两个字段：`rsuId` 未知、停用或路网无 RSU
    /// 都返回 `false`。判定本体收在内核侧，协议层不再知道 `Network.rsu` 的字段形状。
    pub(crate) fn protocol_rsu_active(&self, id: &str) -> bool {
        self.net
            .rsu
            .as_ref()
            .is_some_and(|r| r.enabled && r.name == id)
    }

    /// 全部路段号，**升序**（替代 `sim.net.roads.keys()` + 就地排序，批次 125 / T-125F）。
    ///
    /// 排序放在这里而不是调用方：`getEdgeIdList` / `getAllEdgesInfo` / `getAllLanesInfo`
    /// 三处都要「升序」，各排一次就把同一口径复制三份。
    pub(crate) fn protocol_road_ids(&self) -> Vec<i32> {
        let mut ids: Vec<i32> = self.net.roads.keys().copied().collect();
        ids.sort_unstable();
        ids
    }

    /// 内核时钟（替代 `sim.time` 的读，批次 125 / T-125F）。
    pub(crate) fn protocol_time(&self) -> f64 {
        self.time
    }

    /// 全部车辆 id（替代 `sim.vehicles.keys().cloned()`，批次 125 / T-125F）。
    pub(crate) fn protocol_vehicle_ids(&self) -> Vec<String> {
        self.vehicles.keys().cloned().collect()
    }

    /// 车表全量只读迭代（替代 `&sim.vehicles`，批次 125 / T-125F）。
    pub(crate) fn protocol_vehicles(&self) -> impl Iterator<Item = (&String, &Vehicle)> {
        self.vehicles.iter()
    }

    /// 障碍物全量只读迭代（替代 `sim.obstacles.iter()`，批次 125 / T-125F）。
    pub(crate) fn protocol_obstacles(&self) -> impl Iterator<Item = &crate::obstacle::Obstacle> {
        self.obstacles.iter()
    }

    /// 数据采集点 id 表（替代 `sim.detector.id_list()`，批次 125 / T-125F）。
    pub(crate) fn protocol_detector_ids(&self) -> Vec<i32> {
        self.detector.id_list()
    }

    /// 单个数据采集点视图（替代 `sim.detector.point(id)`，批次 125 / T-125F）。
    pub(crate) fn protocol_detector_point(&self, id: i32) -> Option<&crate::detector::CapturePoint> {
        self.detector.point(id)
    }

    // ------------------------------------------------------------ 车道覆盖层视图（批次 125 收尾补漏）
    //
    // C6 的守护清单原先只列了 `sim.vehicles`…`sim.stats` 十一个名字，**漏了
    // `sim.lanes` / `sim.obstacles` / `sim.detector`** 三个字段：扩到 8 族时
    // `lane_api.rs` 的 6 处 `sim.lanes.*` 直读因此一直没被扫出来（守门测试仍绿）。
    // 收尾把三个字段名补进清单，并给这 6 处补上访问器 —— 否则「8 族生产段零直接
    // 字段访问」这句宣称对 `lane_api` 是假的。

    /// 车道覆盖层：限速（替代 `sim.lanes.speed_limit(edge, lane, default)`）。
    pub(crate) fn protocol_lane_speed_limit(&self, edge: i32, lane: i32, default: f64) -> f64 {
        self.lanes.speed_limit(edge, lane, default)
    }

    /// 车道覆盖层：该车道是否开放（替代 `sim.lanes.is_open(edge, lane)`）。
    pub(crate) fn protocol_lane_is_open(&self, edge: i32, lane: i32) -> bool {
        self.lanes.is_open(edge, lane)
    }

    /// 车道覆盖层：限行车型号表（替代 `sim.lanes.banned_types(edge, lane)`）。
    pub(crate) fn protocol_lane_banned_types(&self, edge: i32, lane: i32) -> Option<&[i32]> {
        self.lanes.banned_types(edge, lane)
    }

    /// 写覆盖层：车道限速（替代 `sim.lanes.set_speed_limit(edge, lane, v)`）。
    pub(crate) fn protocol_set_lane_speed_limit(&mut self, edge: i32, lane: i32, v: f64) {
        self.lanes.set_speed_limit(edge, lane, v);
    }

    /// 写覆盖层：车道开闭（替代 `sim.lanes.set_open(edge, lane, open)`）。
    pub(crate) fn protocol_set_lane_open(&mut self, edge: i32, lane: i32, open: bool) {
        self.lanes.set_open(edge, lane, open);
    }

    /// 写覆盖层：车道限行车型（替代 `sim.lanes.set_banned_types(edge, lane, types)`）。
    pub(crate) fn protocol_set_lane_banned_types(&mut self, edge: i32, lane: i32, types: Vec<i32>) {
        self.lanes.set_banned_types(edge, lane, types);
    }

    /// 路段上是否存在指定车道（内核唯一判据）。
    pub(crate) fn protocol_lane_exists(&self, edge: i32, lane: i32) -> bool {
        self.lane_exists(edge, lane)
    }

    /// XY → 协议落位（车道带优先，未命中再试连接器走廊）。
    pub(crate) fn protocol_landing_at_xy(&self, x: f64, y: f64) -> Option<Landing> {
        if let Some((edge, lane, pos)) = project_to_lane(&self.net, x, y) {
            return Some(Landing::on_road(edge, lane, pos));
        }
        project_to_connector(&self.net, x, y).map(|(conn, progress)| Landing::on_connector(conn, progress))
    }

    // ------------------------------------------------------------ 车辆协议命令

    /// 写「本步受控」的下一步速度（不夹范围；应用时由内核施加 `max(0, ·)`）。
    pub(crate) fn protocol_set_vehicle_inject_speed(&mut self, id: &str, speed: f64) -> bool {
        let Some(v) = self.vehicles.get_mut(id) else { return false };
        v.set_inject_speed(speed);
        true
    }

    /// 按当前速度与 `dt` 计算并写下一步速度：`max(0, speed + a·dt)`。
    pub(crate) fn protocol_set_vehicle_inject_accel(&mut self, id: &str, accel: f64) -> bool {
        let dt = self.dt;
        let Some(v) = self.vehicles.get_mut(id) else { return false };
        v.set_inject_speed((v.speed + accel * dt).max(0.0));
        true
    }

    /// 写「按车型共享」的速度上限（即时生效）；仅当车辆存在时写入。
    pub(crate) fn protocol_set_vehicle_type_max_speed(&mut self, id: &str, max_speed: f64) -> bool {
        let Some(type_id) = self.protocol_vehicle_type_id(id) else { return false };
        self.set_type_max_speed(type_id, max_speed);
        true
    }

    /// 写目标车道钩子（不搬车）。
    pub(crate) fn protocol_set_vehicle_target_lane(&mut self, id: &str, lane: i32) -> bool {
        let Some(v) = self.vehicles.get_mut(id) else { return false };
        v.set_final_target_lane(Some(lane));
        true
    }

    /// 写 `route_map` 并立即重算一次当前路径（未命中当前边则不改路径）。
    pub(crate) fn protocol_set_vehicle_route_plan(
        &mut self,
        id: &str,
        plan: BTreeMap<i32, i32>,
    ) -> bool {
        let Some(v) = self.vehicles.get_mut(id) else { return false };
        v.set_route_plan(plan);
        self.refresh_route(id);
        true
    }

    /// 车辆本步出发 id 增量（只读）。
    pub(crate) fn protocol_departed_ids(&self) -> &[String] {
        &self.departed_tick
    }

    /// 车辆本步驶离 id 增量（只读）。
    pub(crate) fn protocol_arrived_ids(&self) -> &[String] {
        &self.arrived_tick
    }

    /// 「曾出现过」车辆的逐边统计（只读迭代）。
    pub(crate) fn protocol_veh_stats_iter(&self) -> impl Iterator<Item = (&String, &VehStats)> {
        self.veh_stats.iter()
    }

    // ------------------------------------------------------------ 行人协议命令

    pub(crate) fn protocol_people_has_id(&self, id: i32) -> bool {
        self.people.has_id(id)
    }

    pub(crate) fn protocol_people_push_add(&mut self, id: i32, x: f64, y: f64) {
        self.people.push_add(id, x, y);
    }

    pub(crate) fn protocol_people_push_move(&mut self, id: i32, x: f64, y: f64, angle: f64) {
        self.people.push_move(id, x, y, angle);
    }

    pub(crate) fn protocol_people_push_remove(&mut self, raw: String) {
        self.people.push_remove(raw);
    }

    pub(crate) fn protocol_people_ids(&self) -> Vec<i32> {
        self.people.ids()
    }

    pub(crate) fn protocol_people_get(&self, id: i32) -> Option<&Person> {
        self.people.get(id)
    }

    // ------------------------------------------------------------ 信号协议视图 / 命令

    pub(crate) fn protocol_signal_intersection(&self, id: i32) -> Option<&Intersection> {
        self.signals.intersection(id)
    }

    pub(crate) fn protocol_signal_intersections(&self) -> &BTreeMap<i32, Intersection> {
        self.signals.intersections()
    }

    pub(crate) fn protocol_signal_apply_phase(
        &mut self,
        id: i32,
        phase_id: i32,
    ) -> Result<(), RejectReason> {
        self.signals.apply_phase(id, phase_id)
    }

    pub(crate) fn protocol_signal_apply_state(
        &mut self,
        id: i32,
        phase_id: i32,
        state: &str,
    ) -> Result<(), RejectReason> {
        self.signals.apply_state(id, phase_id, state)
    }

    pub(crate) fn protocol_signal_apply_duration(
        &mut self,
        id: i32,
        phase_id: i32,
        duration: i32,
    ) -> Result<(), DurationError> {
        self.signals.apply_duration(id, phase_id, duration)
    }
}

#[cfg(test)]
mod tests {
    use super::Simulator;
    use crate::network::{Network, Rsu};

    /// `protocol_rsu_active` 只取决于 `net.rsu` 的存在、启用位与名字。
    #[test]
    fn protocol_rsu_active_matches_enabled_name_only() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        assert!(!sim.protocol_rsu_active("RSU_1"));
        sim.net.rsu = Some(Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 100.0,
            road_no: 1,
            enabled: true,
        });
        assert!(sim.protocol_rsu_active("RSU_1"));
        assert!(!sim.protocol_rsu_active("RSU_2"));
        if let Some(rsu) = sim.net.rsu.as_mut() {
            rsu.enabled = false;
        }
        assert!(!sim.protocol_rsu_active("RSU_1"));
    }
}
