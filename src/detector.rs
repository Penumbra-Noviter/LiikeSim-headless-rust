//! 采集点表：路网采集点**定义** + 逐秒**统计状态**的写入/读取面。
//!
//! **两层分工**（`spec.md` §8.1）：路网侧只存静态定义 [`CapturePointSpec`]
//! （`crate::network::CapturePointSpec`，是 `Network` 的纯数据字段），统计状态
//! （逐秒 `vehicleNum` / `vehicleAverageSpeed`）只在本模块的 [`CapturePoint`] 里。
//! 混在一起会让同一份 `Network`（`Clone` + 多处共享读）在不同 `Simulator` 实例间串味。
//!
//! **本层只回答「第 sec 秒这个点记了几辆 / 均速多少」**，窗口求和、`sum == 0 → -1.0`、
//! `roundFloat` 一律归协议装配层（`spec.md` §8.3）——所以每个方法都能脱离协议单测。
//!
//! 源码依据（反编译源 `F:\rs\decompiled`）：
//!
//! | 语义 | 位置 |
//! |---|---|
//! | 实体字段（6 个定义字段 + 两张逐秒表） | `…/simulation/car/entity/DataCapturePoint.java:11-18` |
//! | 双索引：`dcNo → 点` + `roadNo → laneNo → ArrayList<点>` | `…/simulation/car/main/Init.java:295-309` |
//! | 同 `dcNo` 后写覆盖 / 同桶追加（`put` 与 `ArrayList.add`） | `Init.java:308`、`Init.java:309` |
//! | 采样方法签名 `(int time, int edgeId, int laneId, float start, float end, double speed)` | `…/simulation/car/execute/UpdateVehicleLocation.java:414` |
//! | 采样谓词（半开区间）+ 桶内**全遍历** | `UpdateVehicleLocation.java:436-439` |
//! | 先 `num += 1` **再**算均值；首次直接 `put(speed)` | `UpdateVehicleLocation.java:440-451` |

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use crate::network::{CapturePointSpec, Network};

/// 单个采集点的**统计状态**：定义字段 + 两张逐秒表。
///
/// 逐秒表的键是**步后整秒**（`UpdateVehicleLocation.java:414` 的 `int time`，
/// 调用点 `:404` 传的是 `step()` 自增后的整秒），值是「该秒记了几辆」与「该秒均速」。
///
/// 两张表都用 `BTreeMap`（确定序，测试可逐字断言），与 `lane_state.rs` 同一处分。
#[derive(Debug, Clone)]
pub struct CapturePoint {
    spec: CapturePointSpec,
    /// 逐秒车数，对应 `DataCapturePoint.vehicleNum`（`entity/DataCapturePoint.java:17`）。
    vehicle_num: BTreeMap<i32, i32>,
    /// 逐秒均速，对应 `DataCapturePoint.vehicleAverageSpeed`（`entity/DataCapturePoint.java:18`）。
    vehicle_average_speed: BTreeMap<i32, f64>,
}

impl CapturePoint {
    /// 由路网侧定义造一个**统计状态全空**的点。
    ///
    /// 对应 `Init.initDataCapture` 每次 `new DataCapturePoint(dataCapturePoint)`
    /// 造全新实体（`Init.java:307`）⇒ 两张逐秒表天然为空。
    fn new(spec: CapturePointSpec) -> Self {
        Self {
            spec,
            vehicle_num: BTreeMap::new(),
            vehicle_average_speed: BTreeMap::new(),
        }
    }

    /// 所属路段编号（协议属性 `edgeId` 的取值面，见 `spec.md` §6.2 白名单）。
    pub fn road_no(&self) -> i32 {
        self.spec.road_no
    }

    /// 所属车道编号（协议属性 `laneId` 的取值面，见 `spec.md` §6.2 白名单）。
    pub fn lane_no(&self) -> i32 {
        self.spec.lane_no
    }

    /// 第 `sec` 秒记了几辆车；**未记录 ⇒ `0`**。
    ///
    /// 等价原版 `getVehicleNum().get(time)` 在「缺键跳过」处的 `containsKey` 判定
    /// （`UpdateVehicleLocation.java:440`；协议侧窗口求和同样跳过缺键）：已记录秒的计数
    /// 恒 `>= 1`，故 `0` 与「未记录」在求和口径下等价。
    pub fn num_at(&self, sec: i32) -> i32 {
        self.vehicle_num.get(&sec).copied().unwrap_or(0)
    }

    /// 第 `sec` 秒的**按车等权**均速；**未记录 ⇒ `None`**。
    ///
    /// 返回 `Option` 而不是哨兵值：原版缺键时 `get(time)` 是 `null`，而协议层的
    /// `-1.0` 是「窗口内总车数为 0」的产物（`spec.md` §6.2 的 `sum == 0` 分支），
    /// 不是单点缺键的产物 ⇒ 哨兵若下沉到本层会制造第二个真相（`spec.md` §8.3）。
    pub fn avg_at(&self, sec: i32) -> Option<f64> {
        self.vehicle_average_speed.get(&sec).copied()
    }

    /// 对一个已判定命中的采集点记一次样本（区间判定在调用方，见 [`DetectorTable::sample`]）。
    ///
    /// 逐行对应 `UpdateVehicleLocation.java:440-451`：
    ///
    /// ```text
    /// if (!vehicleNum.containsKey(time)) vehicleNum.put(time, 1);
    /// else vehicleNum.put(time, vehicleNum.get(time) + 1);        // 先自增
    /// if (!vehicleAverageSpeed.containsKey(time)) vehicleAverageSpeed.put(time, speed);
    /// else averageSpeed = (avg * (num - 1) + speed) / num;        // num 是**自增后**的值
    /// ```
    ///
    /// 等权语义：每辆车对均值的权重相同，**不是**按位置插值、也不是「最后一次覆盖」。
    fn record(&mut self, speed: f64, sec: i32) {
        let count = self.vehicle_num.entry(sec).or_insert(0);
        *count += 1;
        let num = *count;
        match self.vehicle_average_speed.entry(sec) {
            // 首次：`avg = speed`（原版 `containsKey == false` 分支，不经公式）
            Entry::Vacant(slot) => {
                slot.insert(speed);
            }
            // 其后：`avg = (avg_prev * (num - 1) + speed) / num`
            Entry::Occupied(mut slot) => {
                let prev = *slot.get();
                slot.insert((prev * f64::from(num - 1) + speed) / f64::from(num));
            }
        }
    }
}

/// 采集点表：`dcNo → 点` 与 `(roadNo, laneNo) → 点列表` 两个索引。
///
/// 两个索引同源于一次 [`Self::rebuild`]，对应 `Init.initDataCapture` 的两张表
/// （`Init.java:295-309`）：`dataCapturePointIdMap`（按 id 取单点）与
/// `dataCapturePointHashMap`（按 `(roadNo, laneNo)` 取桶用于采样）。
///
/// **空表快路径**：[`Self::is_empty`] 为真时 [`Self::sample`] 立即返回，
/// 热路径成本 = 一个布尔判断。默认路网 0 个采集点，这是 G1 逐字节护栏。
#[derive(Debug, Clone, Default)]
pub struct DetectorTable {
    /// 按 `dcNo` 索引（原版 `Director.dataCapturePointIdMap`）。同 `dcNo` 后写覆盖
    /// （`Init.java:308` 的 `put`）。
    by_id: BTreeMap<i32, CapturePoint>,
    /// 按 `(roadNo, laneNo)` 分桶（原版 `Director.dataCapturePointHashMap` + 内层
    /// `ArrayList`）。**同桶可多点**、顺序即 XML 顺序（`Init.java:309` 的 `add`）。
    by_edge_lane: BTreeMap<(i32, i32), Vec<i32>>,
}

impl DetectorTable {
    /// 按当前路网**整表重建**：两份索引全部丢弃后从 `net.capture_points` 重灌。
    ///
    /// 供 `Simulator` 构造与 `reset()` 调用（`spec.md` §8.6）：重建天然丢弃全部写入，
    /// 等价原版每次 `start` 造全新实体（`Init.java:307`）⇒ 重启后 `num = 0`。
    ///
    /// 同一 `dcNo` 出现两次时：`by_id` 后写覆盖（`Init.java:308`）、
    /// 桶里**两条都在**（`Init.java:309`）——原版两张表就是这么各走各的，如实复刻。
    ///
    /// **已知差异（退化输入，票面未规定、无测试覆盖，如实记录不假装对齐）**：原版桶里存的是
    /// **两个各自独立的实体**（`:307` 每次都 `new DataCapturePoint(...)`），采样时两个实体
    /// 各 `num += 1`，而 `idMap` 只指向后一个；本实现桶里存的是 **id**，两次解析到同一个
    /// `CapturePoint` ⇒ 一次采样会让该点 `num += 2`。差别只在「同一路网里出现重复 `dcNo`」
    /// 这种退化输入上可观测（正常路网 `dcNo` 唯一，两者等价）。若要严格对齐，需让桶持有
    /// 独立实体快照——那会引入「同一 id 两份状态」的第二份真相，与 `spec.md` §8.1 的
    /// 两层分工相悖，故本票不实现。
    ///
    /// **已按 `AGENTS.md` §3.1 登记为标定项**：`PROJECT_REFERENCE.md` §4 **#49**
    /// （本注释与 §4 #49 是同一处偏离的双向登记：一处描述、一处可查，改一处必须同步另一处）。
    pub fn rebuild(&mut self, net: &Network) {
        self.by_id.clear();
        self.by_edge_lane.clear();
        for spec in &net.capture_points {
            let key = (spec.road_no, spec.lane_no);
            self.by_id.insert(spec.dc_no, CapturePoint::new(spec.clone()));
            self.by_edge_lane.entry(key).or_default().push(spec.dc_no);
        }
    }

    /// 表是否为空（一个采集点都没有）。
    ///
    /// 默认路网（无 `<dataCapturePoints>`）恒真 ⇒ [`Self::sample`] 走快路径。
    pub fn is_empty(&self) -> bool {
        self.by_id.is_empty()
    }

    /// 记一次「某车本步从 `start` 走到 `end`」的采样（半开区间 `[start, end)`）。
    ///
    /// 逐行对应 `UpdateVehicleLocation.java:436-453`：
    ///
    /// ```text
    /// if (!map.containsKey(edgeId) || !map.get(edgeId).containsKey(laneId)) return;  // 无桶 ⇒ 什么都不做
    /// for (DataCapturePoint p : map.get(edgeId).get(laneId)) {        // 遍历**全部**点
    ///     if (!(p.location >= (double)start) || !(p.location < (double)end)) continue;
    ///     ...计数与均值（见 CapturePoint::record）...
    /// }
    /// ```
    ///
    /// - **半开区间**：`location >= start && location < end`。
    /// - **`f32` 收窄只作用于 `start`/`end`**：源码形参是 `float start, float end`
    ///   （`:414`），谓词里再 `(double)start` 宽化（`:439`）⇒ 本实现取 `f64` 入参后
    ///   显式 `start as f32` 再宽化，复刻同一口径。**`location` 是 `Double`，不收窄**
    ///   ——两侧口径不对称是源码事实，不是笔误。
    /// - **遍历全部命中点，不首命中即返回**（`CONSENSUS.md` §2.7）：一步跨两点时
    ///   两点各记一次（原版 `:438` 是 `for` 循环 + `continue`）。
    /// - 无桶 / 桶空 ⇒ 什么都不做（不 panic、不建桶）。
    pub fn sample(&mut self, edge: i32, lane: i32, start: f64, end: f64, speed: f64, sec: i32) {
        if self.by_id.is_empty() {
            return;
        }
        // 拆开两字段的借用：桶只读、点可变，互不相交（避免每次采样克隆 id 列表）。
        let by_edge_lane = &self.by_edge_lane;
        let by_id = &mut self.by_id;
        let Some(ids) = by_edge_lane.get(&(edge, lane)) else {
            return;
        };
        // 源码 `(double)(float)`：先按 f32 收窄，再宽化回 f64 比较。
        let (start, end) = (f64::from(start as f32), f64::from(end as f32));
        for id in ids {
            let Some(point) = by_id.get_mut(id) else { continue };
            if point.spec.location >= start && point.spec.location < end {
                point.record(speed, sec);
            }
        }
    }

    /// 全部采集点编号，**升序**。
    ///
    /// 原版 `getDataCaptureIdList` 迭代 `HashMap.keySet()` 的桶序**不是稳定契约**
    /// （容量 ≈ 点数，超过 12 个点就扩容重排，`CONSENSUS.md` §2.3）⇒ 本实现裁定升序，
    /// 与 `road_api` 的 `getEdgeIdList` 同一处分。`BTreeMap` 的键迭代序天然升序。
    pub fn id_list(&self) -> Vec<i32> {
        self.by_id.keys().copied().collect()
    }

    /// 按编号取采集点；**不存在 ⇒ `None`**（原版 `idMap.get(dcNo)` 回 `null`）。
    pub fn point(&self, id: i32) -> Option<&CapturePoint> {
        self.by_id.get(&id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 手搓一条采集点定义，保留原名 `spec`（票 21）。
    ///
    /// 构造路径归 [`crate::network::capture_point`]（收敛八处夹具，加字段只改一处）。
    /// 用**别名**而非包装函数 ⇒ 14 处调用点零改动、本模块字面量计数归零
    /// （`spec.md` §8.7：下游一律手搓结构，不重跑解析）。
    use crate::network::capture_point as spec;

    /// 只带采集点、其余字段全默认的路网。
    fn net_of(specs: Vec<CapturePointSpec>) -> Network {
        Network { capture_points: specs, ..Network::default() }
    }

    /// AC3 构型：`(7, road1, lane1, 50.0)` / `(8, road1, lane1, 150.0)` / `(9, road1, lane2, 100.0)`。
    fn table_ac3() -> DetectorTable {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![
            spec(7, 1, 1, 50.0),
            spec(8, 1, 1, 150.0),
            spec(9, 1, 2, 100.0),
        ]));
        t
    }

    /// 验收 3（AC3）：`rebuild` 后**双索引自洽**。
    ///
    /// 三条判据（都不碰私有字段）：
    /// 1. `point(id)` 取得到，且自报的 `(road_no, lane_no)` 就是它的分桶键
    ///    —— 这样「`(1,1)` 桶含 7/8、`(1,2)` 桶含 9」可在不暴露内部 map 的前提下判定。
    /// 2. 在 `(1,1)` 上采一次 ⇒ **7、8 各记 1 次、9 一次都不记**（桶边界正确）。
    /// 3. 不存在的 id ⇒ `None`；不存在的 `(edge, lane)` ⇒ 空桶（采样是 no-op）。
    #[test]
    fn rebuild_builds_both_indexes_consistently() {
        let mut t = table_ac3();

        assert_eq!(t.point(7).map(|p| (p.road_no(), p.lane_no())), Some((1, 1)));
        assert_eq!(t.point(8).map(|p| (p.road_no(), p.lane_no())), Some((1, 1)));
        assert_eq!(t.point(9).map(|p| (p.road_no(), p.lane_no())), Some((1, 2)));

        // (road1, lane1) 桶 = {7, 8}：一次采样两点都命中
        t.sample(1, 1, 0.0, 1000.0, 30.0, 1);
        assert_eq!(t.point(7).expect("id 7").num_at(1), 1, "(1,1) 桶内的 7 被记");
        assert_eq!(t.point(8).expect("id 8").num_at(1), 1, "(1,1) 桶内的 8 被记");
        assert_eq!(
            t.point(9).expect("id 9").num_at(1),
            0,
            "(1,2) 的点不在 (1,1) 桶内 ⇒ 不被记"
        );

        // (road1, lane2) 桶 = {9}
        t.sample(1, 2, 0.0, 1000.0, 30.0, 1);
        assert_eq!(t.point(9).expect("id 9").num_at(1), 1, "(1,2) 桶内的 9 被记");
        assert_eq!(t.point(7).expect("id 7").num_at(1), 1, "7 不被第二次采样翻倍");

        assert!(t.point(999).is_none(), "不存在的 id ⇒ None");

        // 不存在的 (edge, lane) ⇒ 空桶：no-op，且不 panic、不影响已有计数
        t.sample(999, 999, 0.0, 1000.0, 30.0, 2);
        t.sample(1, 999, 0.0, 1000.0, 30.0, 2);
        t.sample(999, 1, 0.0, 1000.0, 30.0, 2);
        for id in [7, 8, 9] {
            assert_eq!(t.point(id).expect("点存在").num_at(2), 0, "空桶采样不得写到 id {id}");
        }
    }

    /// 验收 4（AC4）：空表 `is_empty()` 为真；空表上 `sample()` 是 **no-op**；
    /// `rebuild` 带点路网后 `is_empty()` 为假。
    #[test]
    fn empty_table_samples_without_effect() {
        let mut t = DetectorTable::default();
        assert!(t.is_empty(), "新建表必须为空");

        // 空表上采样：不 panic、不建表、不产生 id
        t.sample(1, 1, 0.0, 100.0, 30.0, 1);
        t.sample(0, 0, -1.0, 1.0, 30.0, 1);
        assert!(t.is_empty(), "空表采样后仍为空（G1 快路径不得留痕）");
        assert!(t.id_list().is_empty(), "空表 id_list() 为空");
        assert!(t.point(1).is_none(), "空表按 id 取 ⇒ None");

        t.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));
        assert!(!t.is_empty(), "rebuild 带点路网后不得仍为空");
        assert_eq!(t.id_list(), vec![7]);
    }

    /// 验收 5（AC5）：**半开区间 `[start, end)`**。
    ///
    /// 期望值来自源码谓词 `location >= start && location < end`
    /// （`UpdateVehicleLocation.java:439`），不是实现表达式重算：
    /// `50.0 >= 50.0` 真 ⇒ 记；`50.0 < 50.0` 假 ⇒ **不记**；`50.0 < 50.0001` 真 ⇒ 记。
    #[test]
    fn interval_is_half_open_at_the_end() {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));

        t.sample(1, 1, 50.0, 60.0, 30.0, 1);
        assert_eq!(
            t.point(7).expect("id 7").num_at(1),
            1,
            "location == start ⇒ 记（区间左闭）"
        );

        t.sample(1, 1, 40.0, 50.0, 30.0, 2);
        assert_eq!(
            t.point(7).expect("id 7").num_at(2),
            0,
            "location == end ⇒ 不记（区间右开）"
        );

        t.sample(1, 1, 40.0, 50.0001, 30.0, 3);
        assert_eq!(
            t.point(7).expect("id 7").num_at(3),
            1,
            "end 稍大于 location ⇒ 记"
        );
    }

    /// 验收 5 的**收窄判别样本**（票面三组样本区分不出 f32 收窄，补这一条）。
    ///
    /// 源码形参是 `float start`（`UpdateVehicleLocation.java:414`），谓词里
    /// `(double)start` 宽化（`:439`）⇒ `start = 50.0000001` 收窄成 f32 后**恰好等于**
    /// `50.0`，于是 `location >= start` 成立 ⇒ **命中**。
    ///
    /// 若实现拿 f64 直接比较（漏掉收窄），`50.0 >= 50.0000001` 为假 ⇒ 漏记 ⇒ 本断言红。
    /// `50.0f32` 是 f32 可精确表示值且 f32 在 50 附近的间距约 `3.8e-6`，故
    /// `50.0000001f32 == 50.0f32` 成立（判别有效，不是恒真）。
    #[test]
    fn start_and_end_are_narrowed_to_f32_like_the_source() {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));

        t.sample(1, 1, 50.0000001, 60.0, 30.0, 1);
        assert_eq!(
            t.point(7).expect("id 7").num_at(1),
            1,
            "start 收窄到 f32 后等于 50.0 ⇒ 必须命中（纯 f64 比较会漏记）"
        );

        // 反方向：`end` 同样收窄。`end = 50.0000001` ⇒ f32 后等于 50.0 ⇒ 区间右开 ⇒ 不记。
        t.sample(1, 1, 40.0, 50.0000001, 30.0, 2);
        assert_eq!(
            t.point(7).expect("id 7").num_at(2),
            0,
            "end 收窄到 f32 后等于 50.0 ⇒ 右开 ⇒ 不记"
        );
    }

    /// 验收 6（AC6）：**按车等权**增量均值，且与样本到达顺序无关。
    ///
    /// `(20 + 30) / 2 = 25`：期望值 `25.0` 是手算字面量。
    /// 可失败性：「按最后一次速度覆盖」得 `30.0`、「按位置插值」得非 `25.0` ⇒ 红。
    #[test]
    fn average_speed_is_equal_weighted_and_order_independent() {
        let mut t20_first = DetectorTable::default();
        t20_first.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));
        t20_first.sample(1, 1, 0.0, 100.0, 20.0, 1);
        t20_first.sample(1, 1, 0.0, 100.0, 30.0, 1);
        let p = t20_first.point(7).expect("id 7");
        assert_eq!(p.num_at(1), 2, "同秒两次采样 ⇒ 车数 2");
        assert!(
            (p.avg_at(1).expect("已记录") - 25.0).abs() < 1e-9,
            "20 与 30 的等权均值必须是 25.0，实际 {:?}",
            p.avg_at(1)
        );

        let mut t30_first = DetectorTable::default();
        t30_first.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));
        t30_first.sample(1, 1, 0.0, 100.0, 30.0, 1);
        t30_first.sample(1, 1, 0.0, 100.0, 20.0, 1);
        let q = t30_first.point(7).expect("id 7");
        assert_eq!(q.num_at(1), 2);
        assert!(
            (q.avg_at(1).expect("已记录") - 25.0).abs() < 1e-9,
            "先 30 后 20 仍为 25.0（顺序无关），实际 {:?}",
            q.avg_at(1)
        );

        // 第三辆车：avg = (25 * 2 + 40) / 3 = 30.0（num 是**自增后**的 3）
        t20_first.sample(1, 1, 0.0, 100.0, 40.0, 1);
        let r = t20_first.point(7).expect("id 7");
        assert_eq!(r.num_at(1), 3);
        assert!(
            (r.avg_at(1).expect("已记录") - 30.0).abs() < 1e-9,
            "三车 (20+30+40)/3 = 30.0，实际 {:?}",
            r.avg_at(1)
        );
    }

    /// 验收 7（AC7）：**遍历桶内全部命中点，不首命中即 return**。
    ///
    /// 同 `(road1, lane1)` 放 `loc = 0.5` 与 `loc = 1.0`，一次
    /// `sample(0.0, 3.0, speed = 30.0, sec = 1)` ⇒ 两点 `num_at(1)` **各为 1**，
    /// 且两点 `avg_at(1)` 相等。
    #[test]
    fn sample_records_every_point_in_bucket_not_just_the_first() {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![spec(7, 1, 1, 0.5), spec(8, 1, 1, 1.0)]));

        t.sample(1, 1, 0.0, 3.0, 30.0, 1);

        let a = t.point(7).expect("id 7");
        let b = t.point(8).expect("id 8");
        assert_eq!(a.num_at(1), 1, "桶内第 1 个点被记");
        assert_eq!(b.num_at(1), 1, "桶内第 2 个点也必须被记（不得首命中即 return）");
        assert_eq!(a.avg_at(1), Some(30.0), "第 1 个点均速 = 本步速度");
        assert_eq!(b.avg_at(1), Some(30.0), "第 2 个点均速 = 本步速度");
        assert_eq!(a.avg_at(1), b.avg_at(1), "同一步两点均速必须相等");
    }

    /// 证伪：`start > end` 的倒置区间、零宽区间 ⇒ 一律不记、不 panic。
    ///
    /// 源码谓词在倒置区间上恒假（`location >= start && location < end` 不可能同时成立），
    /// 本实现不得「顺手修好」成 `min/max` 归一化——那会凭空造出原版没有的样本。
    #[test]
    fn inverted_or_zero_width_interval_records_nothing() {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![spec(7, 1, 1, 50.0)]));

        t.sample(1, 1, 60.0, 40.0, 30.0, 1);
        assert_eq!(t.point(7).expect("id 7").num_at(1), 0, "倒置区间 ⇒ 不记");

        t.sample(1, 1, 50.0, 50.0, 30.0, 2);
        assert_eq!(t.point(7).expect("id 7").num_at(2), 0, "零宽区间 ⇒ 不记");

        t.sample(1, 1, 50.0, 50.001, 30.0, 3);
        assert_eq!(
            t.point(7).expect("id 7").num_at(3),
            1,
            "start 含、end 略大 ⇒ 记（左闭语义）"
        );
    }

    /// 证伪：`location` / `speed` 为 `NaN` 或 `∞` 时不 panic，且不凭空产生判定。
    ///
    /// 原版对两个字段都无校验（`location` 走 `Double.parseDouble`，`speed` 原样入表）。
    /// `NaN` 位置与任何区间比较恒假 ⇒ 永不命中；`NaN` 速度原样入表（不做合理性钳制）。
    #[test]
    fn hostile_nan_and_infinite_values_do_not_panic() {
        let mut t = DetectorTable::default();
        t.rebuild(&net_of(vec![
            spec(7, 1, 1, f64::NAN),
            spec(8, 1, 1, f64::INFINITY),
            spec(9, 1, 1, 50.0),
        ]));

        t.sample(1, 1, f64::NEG_INFINITY, f64::INFINITY, f64::NAN, 1);

        assert_eq!(t.point(7).expect("id 7").num_at(1), 0, "NaN 位置永不命中");
        assert_eq!(t.point(8).expect("id 8").num_at(1), 0, "∞ 位置不落在有限区间内");
        let p = t.point(9).expect("id 9");
        assert_eq!(p.num_at(1), 1, "同一桶的有限位置点照常记");
        assert!(p.avg_at(1).expect("已记录").is_nan(), "NaN 速度原样入表（无校验）");
    }
}
