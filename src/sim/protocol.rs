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
//! **编译器就是 seam**；本文件末尾的 source-scan 不变量测试降级为**文档性检查**（保留作
//! 显式清单与回归说明，不再承担正确性）。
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
    /// 从 `pub struct Simulator` 的源码派生全部字段名（批次 127 / T-127B）。
    ///
    /// 旧实现手写 14 个 needle 守 25 个字段，新增字段自动落盲区；批次 125 已因漏名
    /// 让 6 处直读静默通过。派生后新增字段在存在的那一刻就进入检查集合。
    fn strip_visibility(rest: &str) -> &str {
        if let Some(after) = rest.strip_prefix("pub") {
            if after.starts_with(' ') {
                return after.trim_start();
            }
            if after.starts_with('(')
                && let Some(close) = after.find(')')
            {
                let tail = after[close + 1..].trim_start();
                if !tail.is_empty() {
                    return tail;
                }
            }
        }
        rest
    }

    fn looks_like_field_start(text: &str) -> bool {
        let text = text.trim_start();
        if text.starts_with("pub ") || text.starts_with("pub(") {
            return true;
        }
        let Some((name, tail)) = text.split_once(':') else {
            return false;
        };
        let name = name.trim();
        !name.is_empty()
            && !tail.starts_with(':')
            && name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_')
    }

    fn simulator_fields(src: &str) -> Vec<String> {
        let normalized = src.replace("\r\n", "\n");
        let header = "pub struct Simulator {";
        let start = normalized
            .find(header)
            .expect("sim.rs 必须定义 pub struct Simulator")
            + header.len();
        let rest = &normalized[start..];
        let end = rest.find("\n}").expect("Simulator 结构体缺少顶格 }");
        let mut fields = Vec::new();
        for line in rest[..end].lines() {
            let rest = line.strip_prefix("    ").unwrap_or(line).trim();
            if rest.is_empty() || rest.starts_with("//") {
                continue;
            }
            if rest.starts_with("#[") {
                if rest.ends_with(']') {
                    continue;
                }
                panic!("Simulator 字段行无法解析（同行属性？）: {line}");
            }
            let rest = strip_visibility(rest);
            let Some((name, tail)) = rest.split_once(':') else {
                panic!("Simulator 字段行无法解析（缺少冒号）: {line}");
            };
            let name = name.trim();
            if name.is_empty()
                || !name
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || c == '_')
            {
                panic!("Simulator 字段名非法（同行多个字段？）: {line}");
            }
            // 同一行出现第二个字段（如 `a: u32, b: u32,`）时，逗号后的后缀会再次
            // 呈现字段形状；类型里的逗号（`HashMap<String, Vehicle>`）不会。
            let mut scan = tail;
            while let Some(idx) = scan.find(',') {
                let after = scan[idx + 1..].trim_start();
                if looks_like_field_start(after) {
                    panic!("Simulator 同一行多个字段（解析器不支持）: {line}");
                }
                scan = &scan[idx + 1..];
            }
            fields.push(name.to_string());
        }
        fields
    }

    fn simulator_field_needles() -> Vec<String> {
        let fields = simulator_fields(include_str!("../sim.rs"));
        // canary：解析失败（空集合/切错块）时必须当场红，不能空跑守卫测试。
        for required in ["net", "vehicles", "vsl", "rng", "edge_time_stats", "obstacle_rng"] {
            assert!(
                fields.iter().any(|f| f == required),
                "字段派生漏掉 `{required}`（解析边界变了？）；实际 {fields:?}"
            );
        }
        fields.into_iter().map(|f| format!("sim.{f}")).collect()
    }

    /// 把注释/字符串字面量（含嵌套块注释、普通/字节字符串、raw string、char literal）替换成
    /// 等长空格（保留换行）；行号与字节偏移不变，返回合法 UTF-8。
    ///
    /// 批次 131 / T-131D：字段守护只看代码字形，不能被注释/字符串里的 `sim.net` 触发器，
    /// 也不能把注释中的假 `#[cfg(test)]` 当作测试段起点。
    fn blank_range(out: &mut [u8], start: usize, end: usize) {
        for b in &mut out[start..end] {
            if *b != b'\n' && *b != b'\r' {
                *b = b' ';
            }
        }
    }

    fn utf8_char_len(b: u8) -> usize {
        if b < 0x80 {
            1
        } else if b >> 5 == 0b110 {
            2
        } else if b >> 4 == 0b1110 {
            3
        } else if b >> 3 == 0b11110 {
            4
        } else {
            1
        }
    }

    /// 若 `i` 处是 char literal（不是 lifetime），返回其结束字节下标（闭引号之后）。
    fn char_literal_end(b: &[u8], i: usize) -> Option<usize> {
        let mut j = i + 1;
        if j >= b.len() {
            return None;
        }
        if b[j] == b'\\' {
            j += 1;
            if j >= b.len() {
                return None;
            }
            match b[j] {
                b'x' => {
                    j += 3; // x + 两个十六进制位
                }
                b'u' => {
                    j += 1;
                    if b.get(j) != Some(&b'{') {
                        return None;
                    }
                    j += 1;
                    while j < b.len() && b[j] != b'}' {
                        j += 1;
                    }
                    if j >= b.len() {
                        return None;
                    }
                    j += 1;
                }
                _ => j += 1,
            }
            if b.get(j) == Some(&b'\'') {
                Some(j + 1)
            } else {
                None
            }
        } else {
            let clen = utf8_char_len(b[j]);
            if j + clen < b.len() && b[j + clen] == b'\'' {
                Some(j + clen + 1)
            } else {
                None
            }
        }
    }

    /// 若 `i` 处开始 raw string（`r"..."` / `r#"..."#` / `br"..."` / `br##"..."##`），
    /// 返回（开引号下标, 井号数）；不是 raw string 返回 `None`。
    fn raw_string_open(b: &[u8], i: usize) -> Option<(usize, usize)> {
        if i > 0 && is_ident_byte(b[i - 1]) {
            return None;
        }
        let mut j = i;
        if b.get(j) == Some(&b'b') {
            j += 1;
        }
        if b.get(j) != Some(&b'r') {
            return None;
        }
        j += 1;
        let mut hashes = 0;
        while b.get(j) == Some(&b'#') {
            hashes += 1;
            j += 1;
        }
        (b.get(j) == Some(&b'"')).then_some((j, hashes))
    }

    fn mask_non_code(src: &str) -> String {
        let bytes = src.as_bytes();
        let mut out = bytes.to_vec();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'/') {
                let start = i;
                i += 2;
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
                blank_range(&mut out, start, i);
                continue;
            }
            if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'*') {
                let start = i;
                i += 2;
                let mut depth = 1usize;
                while i < bytes.len() && depth > 0 {
                    if bytes.get(i) == Some(&b'/') && bytes.get(i + 1) == Some(&b'*') {
                        depth += 1;
                        i += 2;
                    } else if bytes.get(i) == Some(&b'*') && bytes.get(i + 1) == Some(&b'/') {
                        depth -= 1;
                        i += 2;
                    } else {
                        i += 1;
                    }
                }
                blank_range(&mut out, start, i.min(bytes.len()));
                continue;
            }
            if let Some((quote, hashes)) = raw_string_open(bytes, i) {
                let start = i;
                i = quote + 1;
                while i < bytes.len() {
                    if bytes[i] == b'"' {
                        let mut k = i + 1;
                        let mut seen = 0usize;
                        while seen < hashes && bytes.get(k) == Some(&b'#') {
                            seen += 1;
                            k += 1;
                        }
                        if seen == hashes {
                            i = k;
                            break;
                        }
                    }
                    i += 1;
                }
                blank_range(&mut out, start, i.min(bytes.len()));
                continue;
            }
            if bytes[i] == b'"' {
                let start = i;
                i += 1;
                while i < bytes.len() {
                    if bytes[i] == b'\\' {
                        i = (i + 2).min(bytes.len());
                    } else if bytes[i] == b'"' {
                        i += 1;
                        break;
                    } else {
                        i += 1;
                    }
                }
                blank_range(&mut out, start, i.min(bytes.len()));
                continue;
            }
            if bytes[i] == b'\'' {
                if let Some(end) = char_literal_end(bytes, i) {
                    blank_range(&mut out, i, end);
                    i = end;
                    continue;
                }
            }
            i += 1;
        }
        String::from_utf8(out).expect("mask_non_code 保持 UTF-8")
    }

    fn production_part(src: &str) -> String {
        let normalized = src.replace("\r\n", "\n");
        let masked = mask_non_code(&normalized);
        let pos = masked
            .find("\n#[cfg(test)]\nmod tests")
            .expect("源文件缺少测试模块分隔");
        normalized[..pos].to_string()
    }

    /// 命中数：**按 token / 标识符边界匹配**，不是裸子串；先屏蔽注释与字符串。
    ///
    /// 批次 131 / T-131D 收紧：
    /// - 注释（`//`、嵌套 `/* */`）与字符串/char 字面量先替换为空格，再按 token 扫描；
    /// - 非 ASCII 字节也算标识符字节（`sim.neté` 是字段 `neté`，不算访问 `net`）；
    /// - 直接形式 `sim . field`、括号 place `(sim)` / `(&sim)` / `(&mut sim)` / `(*sim)`、
    ///   原始标识符 `sim.r#field`、以及简单 `let s = sim; s.field` 别名（含 `&mut *sim` RHS）
    ///   都计入（T-132A / TD-204 补齐括号与原始标识符两项）；
    /// - **文本级边界**：任意经函数参数 / 闭包 / 重绑定（非 `let` 的再次赋值）传递的别名
    ///   不在检查能力内（`TD-204` 已登记，需编译器级分析才能覆盖）。
    fn is_ident_byte(b: u8) -> bool {
        b.is_ascii_alphanumeric() || b == b'_' || b >= 0x80
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Tok<'a> {
        Ident(&'a str),
        Punct(u8),
    }

    fn lex_code(code: &str) -> Vec<Tok<'_>> {
        let bytes = code.as_bytes();
        let mut toks = Vec::new();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i].is_ascii_whitespace() {
                i += 1;
            } else if is_ident_byte(bytes[i]) {
                // 原始标识符 `r#name` 与 `name` 是同一个标识符（`sim.r#net` 就是字段 `net`）：
                // 只在标识符边界处吞掉 `r#` 前缀，`r"…"` 这类 raw string 已被 mask_non_code 屏蔽。
                if bytes[i] == b'r'
                    && bytes.get(i + 1) == Some(&b'#')
                    && bytes.get(i + 2).is_some_and(|b| is_ident_byte(*b))
                    && (i == 0 || !is_ident_byte(bytes[i - 1]))
                {
                    i += 2;
                    continue;
                }
                let start = i;
                while i < bytes.len() && is_ident_byte(bytes[i]) {
                    i += 1;
                }
                toks.push(Tok::Ident(&code[start..i]));
            } else {
                toks.push(Tok::Punct(bytes[i]));
                i += 1;
            }
        }
        toks
    }

    /// 括号 place：`(sim).field` / `(&sim).field` / `(&mut sim).field` / `(*sim).field`。
    ///
    /// 括号内只有 `&` / `*` / `mut` 限定符时，`sim` 仍是**同一个 place**——自动解引用链照旧
    /// 落回字段访问（T-132A 补：旧实现只认括号里带 `*` 的形式，`(&sim)` / `(&mut sim)` 漏计）。
    /// 调用或索引的返回值（`foo(sim).field` / `v[sim].field` / `f::<X>(sim).field`）不是同一
    /// place，必须排除：判据是左括号前一个 token 不是标识符（表达式关键字 `if` / `while` /
    /// `match` / `return` / `else` / `in` / `loop` / `break` 除外）或 `)` / `]` / `>`。
    fn is_parenthesized_place(toks: &[Tok<'_>], i: usize) -> bool {
        if toks.get(i + 1) != Some(&Tok::Punct(b')')) {
            return false;
        }
        let mut j = i;
        while j > 0 {
            match toks.get(j - 1) {
                Some(Tok::Punct(b'*')) | Some(Tok::Punct(b'&')) | Some(Tok::Ident("mut")) => j -= 1,
                Some(Tok::Punct(b'(')) => {
                    return match j.checked_sub(2).and_then(|k| toks.get(k)) {
                        Some(Tok::Ident(word)) => is_expr_keyword(word),
                        // `foo(sim)` / `v[sim]` / `f::<X>(sim)`：括号前是调用/索引尾部。
                        Some(Tok::Punct(b')'))
                        | Some(Tok::Punct(b']'))
                        | Some(Tok::Punct(b'>')) => false,
                        _ => true,
                    };
                }
                _ => return false,
            }
        }
        false
    }

    /// 能在表达式位置后紧跟括号的关键字（`if (x).y` 是条件而非调用）。
    fn is_expr_keyword(word: &str) -> bool {
        matches!(
            word,
            "if" | "while" | "match" | "return" | "else" | "in" | "loop" | "break" | "yield"
        )
    }

    /// 简单直接别名：`let [mut] alias = [&] [mut] [*] object ;` ⇒ 返回 (alias, 分号之后下标)。
    fn parse_simple_alias<'a>(
        toks: &[Tok<'a>],
        i: usize,
        object: &str,
    ) -> Option<(&'a str, usize)> {
        let mut j = i + 1;
        if toks.get(j) == Some(&Tok::Ident("mut")) {
            j += 1;
        }
        let Tok::Ident(alias) = *toks.get(j)? else {
            return None;
        };
        j += 1;
        if toks.get(j) == Some(&Tok::Punct(b':')) {
            j += 1;
            while j < toks.len()
                && toks[j] != Tok::Punct(b'=')
                && toks[j] != Tok::Punct(b';')
            {
                j += 1;
            }
        }
        if toks.get(j) != Some(&Tok::Punct(b'=')) {
            return None;
        }
        j += 1;
        while matches!(
            toks.get(j),
            Some(Tok::Punct(b'&')) | Some(Tok::Punct(b'*')) | Some(Tok::Ident("mut"))
        ) {
            j += 1;
        }
        if toks.get(j) == Some(&Tok::Ident(object))
            && toks.get(j + 1) == Some(&Tok::Punct(b';'))
        {
            Some((alias, j + 2))
        } else {
            None
        }
    }

    fn field_hits_in_code(code: &str, object: &str, field: &str) -> usize {
        let toks = lex_code(code);
        let mut aliases: Vec<&str> = Vec::new();
        let mut hits = 0;
        let mut i = 0;
        while i < toks.len() {
            if toks[i] == Tok::Ident("let") {
                if let Some((alias, next)) = parse_simple_alias(&toks, i, object) {
                    aliases.push(alias);
                    i = next;
                    continue;
                }
            }
            if let Tok::Ident(name) = toks[i] {
                let is_object = name == object || aliases.iter().any(|a| *a == name);
                if is_object {
                    let field_at = if toks.get(i + 1) == Some(&Tok::Punct(b'.')) {
                        Some(i + 2)
                    } else if toks.get(i + 1) == Some(&Tok::Punct(b')'))
                        && is_parenthesized_place(&toks, i)
                    {
                        (toks.get(i + 2) == Some(&Tok::Punct(b'.'))).then_some(i + 3)
                    } else {
                        None
                    };
                    if let Some(at) = field_at {
                        if let Some(Tok::Ident(got)) = toks.get(at) {
                            if *got == field {
                                hits += 1;
                            }
                        }
                    }
                }
            }
            i += 1;
        }
        hits
    }

    fn field_hits(haystack: &str, needle: &str) -> usize {
        let (object, field) = needle
            .split_once('.')
            .expect("needle 必须形如 object.field");
        let code = mask_non_code(haystack);
        field_hits_in_code(&code, object, field)
    }

    #[test]
    fn protocol_families_do_not_touch_simulator_fields_in_production() {
        // **文档性检查**（批次 134 / T-134D）：`Simulator` 字段已私有，编译器 E0616 是唯一强制门；
        // 本清单保留 11 个消费模块的显式零直读契约。全部 10 个命令族模块 + `vehicle_attrs`：
        // result_api 当前不接收 Simulator（只收 ResultRecorder/落盘目录），仍纳入清单
        // 以防未来签名扩张时静默绕过；nmv_api 曾因「零状态」被漏列，现补回。
        let files = [
            // 批次 133 / T-133A：22 属性投影自 vehicle_api.rs 搬进 vehicle_attrs.rs，
            // 它改走 `protocol_vehicle_*` seam ⇒ 随同纳入守护（否则搬移会让覆盖面静默缩水）。
            ("vehicle_attrs.rs", include_str!("../vehicle_attrs.rs")),
            ("vehicle_api.rs", include_str!("../vehicle_api.rs")),
            ("people_api.rs", include_str!("../people_api.rs")),
            ("signal_api.rs", include_str!("../signal_api.rs")),
            ("road_api.rs", include_str!("../road_api.rs")),
            ("lane_api.rs", include_str!("../lane_api.rs")),
            ("obstacle_api.rs", include_str!("../obstacle_api.rs")),
            ("detector_api.rs", include_str!("../detector_api.rs")),
            ("nmv_api.rs", include_str!("../nmv_api.rs")),
            ("result_api.rs", include_str!("../result_api.rs")),
            ("legacy_api.rs", include_str!("../legacy_api.rs")),
        ];
        let needles = simulator_field_needles();
        for (name, src) in files {
            let prod = production_part(src);
            for needle in &needles {
                assert_eq!(
                    field_hits(&prod, needle),
                    0,
                    "{name} 生产段仍直接访问内核字段 `{needle}`，应改走 Simulator::protocol_*"
                );
            }
        }
    }

    /// 派生器自检：新增字段必须自动进入集合（T-127B 的 Falsify 面）。
    #[test]
    fn simulator_field_derivation_picks_up_a_new_field() {
        let src = "\npub struct Simulator {\n    // comment\n    pub net: Network,\n    pub(crate) lanes: X,\n    obstacle_rng: u64,\n}\n";
        let fields = simulator_fields(src);
        assert_eq!(fields, ["net", "lanes", "obstacle_rng"]);
    }

    /// 所有可见性形态（`pub(super)` / `pub(in path)` / `pub`）都必须剥掉。
    #[test]
    fn simulator_field_derivation_strips_all_pub_visibility_forms() {
        let src = "\npub struct Simulator {\n    #[allow(dead_code)]\n    pub(super) ghost: u32,\n    pub(in crate::sim) phantom: u8,\n    pub plain: bool,\n}\n";
        assert_eq!(
            simulator_fields(src),
            ["ghost", "phantom", "plain"]
        );
    }

    /// 同行属性不能被静默跳过（否则参数字段会逃出守护）。
    #[test]
    #[should_panic(expected = "同行属性")]
    fn simulator_field_derivation_rejects_same_line_attribute() {
        let src = "\npub struct Simulator {\n    #[cfg(feature = \"x\")] pub ghost: u32,\n}\n";
        let _ = simulator_fields(src);
    }

    /// 同一行两个字段不能被只取第一个（否则第二个字段静默逃出守护）。
    #[test]
    #[should_panic(expected = "同一行多个字段")]
    fn simulator_field_derivation_rejects_multiple_fields_on_one_line() {
        let src = "\npub struct Simulator {\n    pub a: u32, pub b: u32,\n}\n";
        let _ = simulator_fields(src);
    }

    /// 匹配器自检：换行与空白围绕 `.` 等价；前后标识符边界仍收紧；
    /// 批次 131 / T-131D 加注释屏蔽、括号解引用、简单别名与 Unicode 边界。
    #[test]
    fn field_matcher_sees_line_breaks_and_spaces() {
        assert_eq!(field_hits("let rsu = sim\n        .net\n        .rsu;", "sim.net"), 1);
        assert_eq!(field_hits("let t = sim . time;", "sim.time"), 1);
        assert_eq!(field_hits("let t = sim\n. time;", "sim.time"), 1);
        assert_eq!(field_hits("let t = mysim.net;", "sim.net"), 0);
        assert_eq!(field_hits("let t = xsim.time;", "sim.time"), 0);
        assert_eq!(field_hits("let t = sim.net_extra;", "sim.net"), 0);
        assert_eq!(field_hits("let r = sim /* c */ . net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim\n// c\n.net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim\n/* c */\n.net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim /* /* nested */ */ .net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (*sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (&mut *sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let s = sim; s.net;", "sim.net"), 1);
        assert_eq!(field_hits("let s = &mut *sim; s.net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim.neté;", "sim.net"), 0);
        assert_eq!(field_hits("let r = \"sim.net\";", "sim.net"), 0);
        assert_eq!(field_hits("let r = r#\"sim.net\"#;", "sim.net"), 0);
    }

    /// T-132A（TD-204）：括号 place 与原始标识符字段名都必须计入。
    ///
    /// 括号内**无** `*` 时 `sim` 仍是同一 place（`(&sim).net` / `(&mut sim).net` 自动解引用
    /// 链照样落回字段），原始标识符 `sim.r#net` 就是字段 `net`；而函数调用/索引的返回值
    /// （`foo(sim)` / `v[sim]`）不是同一 place，不得误报。
    #[test]
    fn field_matcher_sees_bare_parens_and_raw_identifiers() {
        assert_eq!(field_hits("let r = (sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (&sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (&mut sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = ( & mut sim ) . net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (&&*sim).net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim.r#net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = (&sim).r#net;", "sim.net"), 1);
        assert_eq!(field_hits("let r = foo(sim).net;", "sim.net"), 0);
        assert_eq!(field_hits("let r = v[sim].net;", "sim.net"), 0);
        assert_eq!(field_hits("let r = f::<X>(sim).net;", "sim.net"), 0);
        assert_eq!(field_hits("if (sim).net > 0.0 {}", "sim.net"), 1);
        assert_eq!(field_hits("let r = sim.r#net_extra;", "sim.net"), 0);
        assert_eq!(field_hits("let r = mysim.r#net;", "sim.net"), 0);
    }

    /// T-131D：字符串/块注释里出现测试标记字面行不得截断生产段；真正测试段仍被切掉。
    #[test]
    fn production_part_ignores_test_marker_inside_string_and_comment() {
        let src = "fn prod() {\n    let _ = \"\n#[cfg(test)]\nmod tests\";\n    /*\n#[cfg(test)]\nmod tests\n*/\n    let r = sim.net;\n}\n#[cfg(test)]\nmod tests {\n    fn t() {}\n}\n";
        let prod = production_part(src);
        assert!(prod.contains("let r = sim.net;"), "假标记不得截断生产段");
        assert!(prod.contains("fn prod()"));
        assert!(!prod.contains("fn t()"));
    }

    /// `protocol_rsu_active` 只取决于 `net.rsu` 的存在、启用位与名字。
    #[test]
    fn protocol_rsu_active_matches_enabled_name_only() {
        use super::Simulator;
        use crate::network::Rsu;
        let mut sim = Simulator::new(crate::network::Network::default(), 0.1);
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

    /// 边界匹配器的自检：既不能漏（`sim.net.roads` 必须命中），也不能误报
    /// （`sim.time_entrance_vehicle_count` 不算访问 `sim.time`）。
    #[test]
    fn field_matcher_respects_identifier_boundaries() {
        assert_eq!(field_hits("let r = sim.net.roads;", "sim.net"), 1);
        assert_eq!(field_hits("let t = sim.time;", "sim.time"), 1);
        assert_eq!(field_hits("let t = sim.time.round();", "sim.time"), 1);
        assert_eq!(field_hits("sim.time = 1.0;", "sim.time"), 1);
        assert_eq!(field_hits("for b in sim.time_entrance_vehicle_count(e) {}", "sim.time"), 0);
        assert_eq!(field_hits("for b in sim.time_exit_vehicle_travel_time(e) {}", "sim.time"), 0);
        assert_eq!(field_hits("let s = sim.stats_x;", "sim.stats"), 0);
        assert_eq!(field_hits("let s = sim.stats;", "sim.stats"), 1);
        assert_eq!(field_hits("let v = sim.vehicles_x;", "sim.vehicles"), 0);
        assert_eq!(field_hits("let v = sim.vehicles.len();", "sim.vehicles"), 1);
    }
}
