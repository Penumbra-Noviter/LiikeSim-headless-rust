//! 车道动态覆盖层：`setLaneSpeedLimit` / `setLaneOpen` / `setLaneVehicleTypeRestriction`
//! 三条命令的写入落点。
//!
//! **旁挂而非就地改 `Network`**：原版 `simulationRestart` → `SimulationScene.clear()` →
//! `Director.clear()` 会丢掉全部写入（`initSprite()` 从 XML 模型重建 entity `Lane`），
//! 本实现 `Simulator::reset()` 必须同构 ⇒ 默认值不能丢。落在 `Network.roads[].lanes[]`
//! 会与「XML 默认」形成两份真相。见 `.scratch/m3-roads/CONSENSUS.md` §4。
//!
//! 源码依据（反编译源 `F:\rs\decompiled_cfr_fullcp`）：
//!
//! | 语义 | 位置 |
//! |---|---|
//! | `Lane.speed` 字段与 `setSpeed` | `…/simulation/car/entity/Lane.java:27`、`:85-87` |
//! | `Lane.speed` 读面 `getSpeed` | `…/entity/Lane.java:81-83` |
//! | `Lane.isAvailable` 字段与 `setAvailable` | `…/entity/Lane.java:38`、`:109-115` |
//! | `Lane.disallowedVehicleTypeNoList` 字段与 `setDisallowedVehicleTypeNoList` | `…/entity/Lane.java:40`、`:125-127` |
//! | 三条写入的写入点 | `…/Interface/StateChanging/Impl/ChangeEdgeState.java:22-31`、`:34-44`、`:47-64` |
//! | 覆盖层的消费面（出发/下一跳/换道） | `…/simulation/car/dto/LaneDto.java:90-91`、`:105-110`、`:114`、`:131` |
//! | 重启后覆盖层被重置（XML 默认） | `…/simulation/car/scene/SimulationScene.java:222-251` |

use std::collections::BTreeMap;

/// 单条车道的**动态覆盖值**：三个字段全 `Option`，`None` = 用 XML 默认。
///
/// 为什么不是「复制默认值进来」：`reset()` 必须恢复到「XML 默认」，而默认值只有
/// `Network` 一处是权威。三字段全 `None` 表示「这条车道没有任何运行期写入」，
/// 于是复位只需丢掉整条记录（[`LaneOverlay::clear`]）——不存在第二份默认值。
///
/// 字段语义与原版 entity `Lane` 一一对应：
/// - [`Self::speed_limit`] ← `Lane.speed`（`entity/Lane.java:27`）
/// - [`Self::open`] ← `Lane.isAvailable`（`entity/Lane.java:38`）
/// - [`Self::banned_types`] ← `Lane.disallowedVehicleTypeNoList`（`entity/Lane.java:40`）
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaneState {
    /// 车道限速覆盖值；`None` = 用调用方传入的 XML 默认值。
    ///
    /// 对应 `Lane.speed`（`entity/Lane.java:27`），由 `setLaneMaxSpeed` 写入
    /// （`ChangeEdgeState.java:31`，**原版无任何取值校验**：不校验正负、不校验 `NaN`）。
    pub speed_limit: Option<f64>,
    /// 车道开闭覆盖值；`None` = 默认开启（`true`）。
    ///
    /// 对应 `Lane.isAvailable`（`entity/Lane.java:38`），由 `setLaneOpen` 写入
    /// （`ChangeEdgeState.java:43` 的 `setAvailable(isOpen != 0)`）。
    pub open: Option<bool>,
    /// 限行车型 id 列表覆盖值；`None` = 无限制（XML 无 `disallow`）。
    ///
    /// 对应 `Lane.disallowedVehicleTypeNoList`（`entity/Lane.java:40`），由
    /// `setLaneVehicleTypeRestriction` 写入（`ChangeEdgeState.java:64`）。
    /// 存 `Vec<i32>` 而非 `Vec<f64>`：消费侧比较键是车型 id
    /// （`LaneDto.java:110` 的 `isAvailableForVehicleWithType`）。
    pub banned_types: Option<Vec<i32>>,
}

/// 车道动态覆盖层：`(edge, lane)` → [`LaneState`]。
///
/// 用 `BTreeMap` 而非 `HashMap`：迭代序确定，测试可逐字断言
/// （`spec.md` §1「不引入 `HashMap` 迭代序依赖」）。
///
/// **空表快路径**：默认路径（3700 s 训练里一次写入都没有）下 [`Self::is_empty`] 为真，
/// 三个读访问器直接返回调用方给的默认值，**一次 map 查找都不做**——把热路径成本压到
/// 一个布尔判断（`CONSENSUS.md` §4「代价」段）。
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LaneOverlay {
    map: BTreeMap<(i32, i32), LaneState>,
}

impl LaneOverlay {
    /// 覆盖层是否为空（**没有任何**运行期写入）。
    ///
    /// 这是热路径快路径的开关：为真时三个读访问器不查 map。
    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    /// 读车道限速：有覆盖值则返回覆盖值，否则返回 `default`（调用方给的 XML 默认）。
    ///
    /// 对应原版读面 `Lane.getSpeed()`（`entity/Lane.java:81`），与写面
    /// `ChangeEdgeState.java:31` 的 `setSpeed` 同源同一字段（`entity/Lane.java:27`）。
    ///
    /// **快路径**：表为空时直接返回 `default`，不做 map 查找（默认路径预热成本为零，
    /// 即票面 §1「3700 s × 每车步一次查找压到零」）。
    pub fn speed_limit(&self, edge: i32, lane: i32, default: f64) -> f64 {
        if self.map.is_empty() {
            return default;
        }
        match self.map.get(&(edge, lane)) {
            Some(st) => st.speed_limit.unwrap_or(default),
            None => default,
        }
    }

    /// 读车道是否开放：无记录或记录为 `None` ⇒ `true`（原版 `Lane.isAvailable` 初始为真）。
    ///
    /// **快路径**：表为空时直接返回 `true`，不做 map 查找。
    pub fn is_open(&self, edge: i32, lane: i32) -> bool {
        if self.map.is_empty() {
            return true;
        }
        match self.map.get(&(edge, lane)) {
            Some(st) => st.open.unwrap_or(true),
            None => true,
        }
    }

    /// 读限行车型列表：无记录或记录为 `None` ⇒ `None`（= 无限制）。
    ///
    /// 返回 `Some(&[])` 与 `None` **语义不同**：前者是「命令显式设成空列表」，
    /// 后者是「从未被写入」。`lane_api` 的 `vehicleTypeRestriction` 属性要把前者序列化
    /// 成 `[]`，后者序列化 XML 默认（本路网也是 `[]`，但两处来源不同）。
    ///
    /// **快路径**：表为空时直接返回 `None`，不做 map 查找。
    pub fn banned_types(&self, edge: i32, lane: i32) -> Option<&[i32]> {
        if self.map.is_empty() {
            return None;
        }
        match self.map.get(&(edge, lane)) {
            Some(st) => st.banned_types.as_deref(),
            None => None,
        }
    }

    /// 写车道限速覆盖值（`setLaneSpeedLimit` 的落点）。
    ///
    /// 对应 `ChangeEdgeState.java:31` 的 `lane.getLane().setSpeed(maxSpeed)`：
    /// **原版不做任何取值校验**（负值、`0`、`NaN`、`1e9` 全部原样存下，
    /// `preflight.md` §8.2 第 14 条与开放项 O4）。本层同样不校验、不截断——
    /// 截断/拒绝若要做，是协议层的决定，不是这一层的。
    pub fn set_speed_limit(&mut self, edge: i32, lane: i32, v: f64) {
        self.state_mut(edge, lane).speed_limit = Some(v);
    }

    /// 写车道开闭覆盖值（`setLaneOpen` 的落点）。
    ///
    /// 对应 `ChangeEdgeState.java:43` 的 `setAvailable(isOpen != 0)`。
    /// 原版写完立刻调 `Init.initConnection()` 重建连接表；本实现无该缓存，
    /// 等价语义是在判定处跳过关闭车道（`CONSENSUS.md` §3.5，由 T-306 接线），
    /// **本层只存值**。
    pub fn set_open(&mut self, edge: i32, lane: i32, open: bool) {
        self.state_mut(edge, lane).open = Some(open);
    }

    /// 写车道限行车型列表覆盖值（`setLaneVehicleTypeRestriction` 的落点）。
    ///
    /// 对应 `ChangeEdgeState.java:64` 的 `setDisallowedVehicleTypeNoList(...)`。
    /// 与 `setLaneOpen` 不同，原版这条**不**触发 `initConnection()`（`CONSENSUS.md` §3.6）。
    ///
    /// 传空 `Vec` 表示「显式设为无限制」，与「从未写入」（[`Self::banned_types`] 回 `None`）
    /// 是两种不同状态，本层如实区分。
    pub fn set_banned_types(&mut self, edge: i32, lane: i32, types: Vec<i32>) {
        self.state_mut(edge, lane).banned_types = Some(types);
    }

    /// 便利判定：车型 `type_id` 是否被该车道限行（供 T-306 的 `lane_usable` 消费）。
    ///
    /// 对应原版消费点 `LaneDto.java:110` 的
    /// `!lane.getDisallowedVehicleTypeNoList().contains(vehicleDto.getTypeNo())`：
    /// 比较键是**车型 id**（`VehicleParams.type_id`）。
    ///
    /// 无记录 / 记录为 `None` / 列表为空 ⇒ 一律 `false`（不限行）。
    pub fn is_banned(&self, edge: i32, lane: i32, type_id: i32) -> bool {
        match self.banned_types(edge, lane) {
            Some(types) => types.contains(&type_id),
            None => false,
        }
    }

    /// 清空全部覆盖值，使三条命令的效果**全部丢失**。
    ///
    /// 对应原版 `simulationRestart` → `SimulationScene.clear()` → `Director.clear()` →
    /// `initSprite()` 从 XML 模型重建 entity `Lane`（`CONSENSUS.md` §3.7）。本实现
    /// `Simulator::reset()` 必须调用本方法（T-303 接线），否则「重启后限速还在」——
    /// 那是与原版不符的可观测行为。
    ///
    /// 这是**唯一**复位手段：没有任何「逐字段恢复默认」的路径，因为默认值不在本层
    /// （三字段全 `None` = 用 `Network` 的 XML 值）。
    pub fn clear(&mut self) {
        self.map.clear();
    }

    /// 取 `(edge, lane)` 的可变记录，不存在则插入**全 `None`** 的空记录。
    ///
    /// 用 `LaneState::default()`（三字段全 `None`）而不是复制任何默认值：
    /// 未写入的字段继续走调用方默认值 ⇒ 与 `reset()` 语义同构（`CONSENSUS.md` §4）。
    fn state_mut(&mut self, edge: i32, lane: i32) -> &mut LaneState {
        self.map.entry((edge, lane)).or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 验收 2（AC2）：空表上三个读访问器**全部**返回调用方给的默认值。
    ///
    /// 断言直接调用三个访问器（只断言 `is_empty()` 是恒真判据，不算通过）。
    #[test]
    fn empty_overlay_returns_caller_defaults() {
        let ov = LaneOverlay::default();
        assert!(ov.is_empty(), "新建覆盖层必须为空");
        assert_eq!(ov.speed_limit(1, 1, 30.0), 30.0, "空表 ⇒ 用调用方默认限速");
        assert_eq!(ov.is_open(1, 1), true, "空表 ⇒ 车道开放");
        assert_eq!(ov.banned_types(1, 1), None, "空表 ⇒ 无限制");
    }

    /// 验收 3（AC3，限速分支）：`set_speed_limit` 写入后读回新值，且**跨车道互不干扰**。
    ///
    /// 期望值 `22.5` 是票面给定的字面量，不从实现重算。
    #[test]
    fn set_speed_limit_round_trips_and_isolates_lanes() {
        let mut ov = LaneOverlay::default();
        ov.set_speed_limit(1, 1, 22.5);
        assert_eq!(ov.speed_limit(1, 1, 30.0), 22.5, "写入后读回覆盖值");
        assert_eq!(ov.speed_limit(1, 2, 30.0), 30.0, "同路段另一车道不受影响");
        assert_eq!(ov.speed_limit(2, 1, 30.0), 30.0, "同车道号另一路段不受影响");
        assert!(!ov.is_empty(), "写入后不得仍为空");
    }

    /// 验收 3（AC3，开闭分支）：`set_open(false)` 后 `is_open` 回 `false`；
    /// 未写入的车道仍 `true`。
    #[test]
    fn set_open_round_trips_and_isolates_lanes() {
        let mut ov = LaneOverlay::default();
        ov.set_open(1, 1, false);
        assert!(!ov.is_open(1, 1), "写入 false 后读回 false");
        assert!(ov.is_open(1, 2), "同路段另一车道仍开放");
        ov.set_open(1, 1, true);
        assert!(ov.is_open(1, 1), "显式写回 true 即恢复开放");
    }

    /// 验收 6（AC4 的 reset 语义）：`set_open(1,1,false)` 后 `clear()` ⇒ `is_open(1,1) == true`。
    ///
    /// `clear()` 是唯一复位手段 —— 对应原版 `simulationRestart`/`start` 的重建
    /// （`CONSENSUS.md` §3.7）。本测试锁「复位后回默认」这条语义。
    #[test]
    fn clear_restores_default_after_set_open() {
        let mut ov = LaneOverlay::default();
        ov.set_open(1, 1, false);
        assert!(!ov.is_open(1, 1), "前置：关闭生效");
        ov.clear();
        assert!(ov.is_open(1, 1), "clear() 后必须回到默认开放");
        assert!(ov.is_empty(), "clear() 后覆盖层必须为空");
    }

    /// 验收 5（限行语义，`CONSENSUS.md` §3.6）：写 `[1,2]` 后 `is_banned(..,1) == true`、
    /// `is_banned(..,3) == false`；写 `[]` 后全部 `false` 且 `banned_types() == Some(&[])`。
    ///
    /// `Some(&[])` 与 `None` 必须区分：前者是「命令显式设成空列表」，后者是「从未写入」。
    #[test]
    fn banned_types_and_is_banned_semantics() {
        let mut ov = LaneOverlay::default();
        ov.set_banned_types(1, 1, vec![1, 2]);
        assert_eq!(ov.banned_types(1, 1), Some(&[1_i32, 2][..]), "读回写入的列表");
        assert!(ov.is_banned(1, 1, 1), "车型 1 在列表内 ⇒ 限行");
        assert!(ov.is_banned(1, 1, 2), "车型 2 在列表内 ⇒ 限行");
        assert!(!ov.is_banned(1, 1, 3), "车型 3 不在列表内 ⇒ 不限行");
        assert!(!ov.is_banned(1, 2, 1), "未写入的车道 ⇒ 不限行");

        ov.set_banned_types(1, 1, vec![]);
        assert_eq!(ov.banned_types(1, 1), Some(&[][..]), "显式空列表 != 从未写入");
        for type_id in [1, 2, 3, 0, -1] {
            assert!(!ov.is_banned(1, 1, type_id), "空列表 ⇒ 车型 {type_id} 不限行");
        }
    }

    /// 验收 7（**Falsify**，`CONSENSUS.md` 开放项 O4）：`speed_limit` 传 `-1.0` / `NaN` /
    /// `1e9` 都能原样存、原样取 —— 原版无校验，本层也不校验；截断若要做在协议层，不在这里。
    ///
    /// 证伪的反方向：任何「顺手做合理性钳制」的实现（`max(0.0)` / `is_finite()` 检查 /
    /// 上界截断）都会在这三条断言上红。`NaN` 用 `is_nan()` 判等（`NaN != NaN`）。
    #[test]
    fn speed_limit_stores_hostile_values_verbatim() {
        let mut ov = LaneOverlay::default();
        ov.set_speed_limit(1, 1, -1.0);
        assert_eq!(ov.speed_limit(1, 1, 30.0), -1.0, "负值原样存取（原版无校验）");

        ov.set_speed_limit(1, 2, f64::NAN);
        assert!(ov.speed_limit(1, 2, 30.0).is_nan(), "NaN 原样存取，不得被替换成默认值");

        ov.set_speed_limit(1, 3, 1e9);
        assert_eq!(ov.speed_limit(1, 3, 30.0), 1e9, "极大值原样存取，不得截断");

        // 极值两侧：`0.0` 与 `土∞` 同样原样（`is_finite` 一旦被引入即红）
        ov.set_speed_limit(1, 4, 0.0);
        assert_eq!(ov.speed_limit(1, 4, 30.0), 0.0, "0 是合法覆盖值，不得被当成「未设置」");
        ov.set_speed_limit(1, 5, f64::INFINITY);
        assert_eq!(ov.speed_limit(1, 5, 30.0), f64::INFINITY, "∞ 原样存取");
    }

    /// 验收 4（AC4）：`clear()` 后**三者**全部回默认（不只是 `open`）。
    #[test]
    fn clear_restores_all_three_fields() {
        let mut ov = LaneOverlay::default();
        ov.set_speed_limit(1, 1, 22.5);
        ov.set_open(1, 1, false);
        ov.set_banned_types(1, 1, vec![1, 2]);
        assert!(!ov.is_empty(), "前置：三条写入都在");

        ov.clear();
        assert!(ov.is_empty());
        assert_eq!(ov.speed_limit(1, 1, 30.0), 30.0, "限速回默认");
        assert!(ov.is_open(1, 1), "开闭回默认");
        assert_eq!(ov.banned_types(1, 1), None, "限行回默认");

        // 幂等：空表上再 clear 一次不得 panic
        ov.clear();
        assert!(ov.is_empty());
    }

    /// 部分写入：只写一个字段时，另两个字段仍走调用方默认值。
    ///
    /// 这条防的是「插入记录时顺手把另两个字段填成默认副本」——那会制造第二份真相
    /// （`CONSENSUS.md` §4 要避免的坑）。
    #[test]
    fn partial_write_keeps_other_fields_on_caller_defaults() {
        let mut ov = LaneOverlay::default();
        ov.set_speed_limit(1, 1, 22.5);
        assert_eq!(ov.speed_limit(1, 1, 30.0), 22.5);
        assert!(ov.is_open(1, 1), "未写的 open 仍为默认 true");
        assert_eq!(ov.banned_types(1, 1), None, "未写的 banned 仍为默认 None");

        // 调用方换一个默认值，未覆盖字段必须跟着换（证明没存副本）
        assert_eq!(ov.speed_limit(1, 1, 50.0), 22.5, "已覆盖字段不受新默认值影响");
        let ov2 = LaneOverlay::default();
        assert_eq!(ov2.speed_limit(1, 1, 50.0), 50.0, "默认值是调用方给的，本层不缓存");
    }

    /// Falsify 补充：**负边/负车道号**（原版 `Integer` 可为负）与**极端 i32 边界**
    /// 都必须能存能取，且不与相邻键串味。
    ///
    /// 本项目历史上 `pos < 0` / 负数输入多次踩坑（`AGENTS.md` §4 第 3 条的坑清单）；
    /// 本层是纯 map 读写、无符号语义，但仍要证明「负数键不会撞到已有键」。
    #[test]
    fn hostile_keys_do_not_collide() {
        let mut ov = LaneOverlay::default();
        ov.set_speed_limit(-1, -1, 11.0);
        ov.set_speed_limit(1, 1, 22.0);
        ov.set_speed_limit(i32::MAX, i32::MIN, 33.0);
        assert_eq!(ov.speed_limit(-1, -1, 30.0), 11.0, "负键独立");
        assert_eq!(ov.speed_limit(1, 1, 30.0), 22.0, "正键不受负键影响");
        assert_eq!(ov.banned_types(1, 1), None, "只写了 speed，另两个字段仍默认");
        // 交叉组合 `(-1, 1)` / `(1, -1)` 与 `(-1,-1)` / `(1,1)` 均不同键
        assert_eq!(ov.speed_limit(-1, 1, 30.0), 30.0, "(-1,1) 与 (-1,-1) 不是同一个键");
        assert_eq!(ov.speed_limit(1, -1, 30.0), 30.0, "(1,-1) 与 (1,1) 不是同一个键");
        // map peek 侧写：`is_open` 对未写字段回默认（不因记录存在而回 false）
        assert!(ov.is_open(-1, -1), "记录存在但 open=None ⇒ 仍默认开放");
        assert_eq!(ov.speed_limit(i32::MAX, i32::MIN, 30.0), 33.0, "i32 极值键可用");
    }
}
