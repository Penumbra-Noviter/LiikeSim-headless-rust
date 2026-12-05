//! 行人**状态表**（纯数据层，不依赖内核任何类型）。
//!
//! 本模块只回答两件事：**socket 加进来的行人存在哪**、**什么时候从 pending 落地**。
//! 协议解析（前缀分类 / 参数校验 / 命令分派）一律归 `crate::people_api`，
//! 生命周期（`new` / `reset`）归 `crate::sim` —— 与 `obstacle.rs` / `obstacle_api.rs`
//! 的两层切分同构（`CONSENSUS.md` §3.1）。
//!
//! ## 为什么只要一张表（`externalControlled` 不物化）
//!
//! 原版 `Simulation.pedestrians2` 里既有 GUI 需求生成的内部门人、也有 socket 加的外部行人，
//! 靠 `externalControlled` 每步把它们摘开（`Simulation.step:208-219`）。本路网
//! （`runs/highM_decoded.xml`）的 `<pedAreas/> <zebraCrossings/> <pedInputs/>` 三者全空
//! ⇒ 内部行人恒不存在 ⇒ **单表即等价**；而本实现不做行人推进 ⇒ 该标志没有消费者，
//! 物化它就是 `dead_code`（直接破 `^warning: ≤ 18`，`CONSENSUS.md` §2.3）。
//!
//! ## 源码依据（反编译源 `F:\rs\decompiled`）
//!
//! | 语义 | 位置 |
//! |---|---|
//! | pending 三队列在 `Simulation.step()` 开头处理，顺序 adds → removals → moves | `…/simulation/car/Simulation.java:165-168` |
//! | 同一 id 的重复加人查的是**表**、不是 pending（⇒ 同窗口两次 add 都入队） | `…/Interface/StateChanging/Impl/ChangePedestrianState.java:35` |
//! | 落地后 `x`/`y` 由 `setCurrentPos(startX, startY)` 写入，`z`/`angle`/`peopleTypeId` 全部未使用 | `ChangePedestrianState.java:88-92` |
//! | 外部行人位置只由 `moveSinglePeople` 改（永不自走） | `Simulation.java:208-219` + `:90-92` |
//!
//! ## 本票的**最小面**（票面契约 A）
//!
//! 只建 `people` + `pending_adds`。`pending_removals` / `pending_moves` 与
//! 「按 id 找首个匹配」全部留给 `T-601b2` —— 没有消费者的字段在这里就是 `dead_code`。

/// 一名行人：本票只有 **id + 落地坐标**（票面契约 A 的最小字段集）：
///
/// - `z`（原版 `zCoordinate`）恒 `0.0`，是**读侧**的常量而不是状态 ⇒ 不存（`PedestrianValueRetrieval.java:98`）；
/// - `angle` 由 `moveSinglePeople` 写 velocity 后反算（`T-601c`），本票无 move；
/// - `speed = 1.14` / velocity 全零同属 b2/c 的读取面。
///
/// ⇒ 本票存多余字段就是「发明状态」+ 无消费者的 `dead_code`（票面「高不确定实现点」#5）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Person {
    /// 解析后的整数 id（`peopleId` 的**原始字符串**不入表：比较键是 i32，
    /// 回显用的是命令时刻的原始串，见 `people_api::add_people_xy`）。
    pub id: i32,
    /// 落地时的 `x`（入口已 `as f32 as f64` 窄化）。
    pub x: f64,
    /// 落地时的 `y`（同上）。
    pub y: f64,
}

/// 一条待落地的「加人」请求：`{id, x, y}`（票面契约 A）。
///
/// **不存 `peopleTypeId` / `z` / `angle`**：原版 `processPendingAdds` 只用 `data[2]/data[3]`
/// （= `x`/`y`），其余三个字段在源码里被丢弃 ⇒ 存下来就是发明行为。
#[derive(Debug, Clone, Copy)]
struct PendingAdd {
    id: i32,
    x: f64,
    y: f64,
}

/// 行人状态表：**已落地**的行人 + **待落地**的加人队列（票面契约 A）。
///
/// 顺序即契约：`people` 是 `Vec`（插入序），`pending_adds` 同理 —— 落地后
/// `ids()` 的顺序就是入队序（`getPeopleIdList` 的顺序是契约，`T-601c` 断言；
/// 理由：原版是 `ArrayList` 且本路网零内部行人 ⇒ `Simulation.step:208-219` 的重排保持插入序）。
#[derive(Debug, Default)]
pub struct PeopleTable {
    /// 已落地的行人（插入序）。
    people: Vec<Person>,
    /// 待落地的加人队列（`addPeopleXY` 命令时刻入队，`step()` 末尾统一落地）。
    pending_adds: Vec<PendingAdd>,
}

impl PeopleTable {
    /// 清空**表与全部 pending 队列**（`reset()` 的唯一调用点）。
    ///
    /// 两半都必须清：只清表会让 pending 里的加人在下一次 `step()` 里「复活」，
    /// 用户裁决 Q4-A（`start` 与 `simulationRestart` 都清空）就不成立。
    pub fn clear(&mut self) {
        self.people.clear();
        self.pending_adds.clear();
    }

    /// 表内是否已有该 id（**只查表，不查 pending**）。
    ///
    /// 源码依据 `ChangePedestrianState.java:35`：`findPedestrianById(id)` 遍历的是
    /// `Simulation.pedestrians2`，pending 队列对它不可见 ⇒ **同一窗口两次 `add(1)` 都成功**
    /// （落地后表里两个 id=1）。这是源码的结构后果，不得「顺手去重」（票面 AC3）。
    pub fn has_id(&self, id: i32) -> bool {
        self.people.iter().any(|p| p.id == id)
    }

    /// 把一条加人请求**入队**（不落地）。
    ///
    /// `x`/`y` 是入口已 `as f32 as f64` 窄化的值（`people_api::add_people_xy` 负责）；
    /// `id` 是入口已早失败校验过的解析值（Q3-A）。
    pub fn push_add(&mut self, id: i32, x: f64, y: f64) {
        self.pending_adds.push(PendingAdd { id, x, y });
    }

    /// 消化 pending 队列（**`Simulator::step()` 末尾的唯一调用点**）。
    ///
    /// 顺序：adds → removals → moves（源码 `Simulation.java:165-168`）；本票只有 adds，
    /// b2 再在其后追加另外两个队列 —— **不得**把 adds 挪到后面。
    ///
    /// ## 签名就是「零影响」的类型级证据
    ///
    /// 本函数**不接收** `&mut Simulator`、**不接收** RNG（票面契约 A）。于是
    /// 「`step()` 里加这一行不会改变默认轨迹」不靠人读代码确认：它物理上碰不到
    /// `time` / `rng` / 车辆表。函数体内只有 `for` 与 `Vec::clear`（`CONSENSUS.md` §4 第 3/5 条）。
    pub fn process_pending(&mut self) {
        // 段 1：adds —— 新建 Person 并按入队序 push（源码 `processPendingAdds:88-92`）
        for add in self.pending_adds.iter() {
            self.people.push(Person {
                id: add.id,
                x: add.x,
                y: add.y,
            });
        }
        // 段 2：清空已消化的队列（原版是 `pendingAdds.clear()`）
        self.pending_adds.clear();
    }

    /// 已落地行人的条数（**不是**「表 + pending」）。
    ///
    /// bin target 内本票没有消费者（写侧只入队，读侧归 `T-601c`）⇒ 由
    /// `src/main.rs` 的 `mod people` 临时 `#[allow(dead_code)]` 兜住（票面「高不确定实现点」#1）。
    pub fn len(&self) -> usize {
        self.people.len()
    }

    /// 已落地行人的 id 列表（**插入序**）。
    ///
    /// `getPeopleIdList` 的返回形态（Java List 文本）归 `T-601c`，但**顺序契约**
    /// 从本票起就成立（票面契约 A 末条），故这里直接给插入序的 `Vec<i32>`。
    pub fn ids(&self) -> Vec<i32> {
        self.people.iter().map(|p| p.id).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 验收 AC1 的状态层一半：`push_add` 之后**不落地**，`process_pending` 之后才可见。
    ///
    /// 可失败性：把 `push_add` 写成「直接 push 进表」⇒ 第一条断言红
    /// （这正是变异 B 的 b1 版在状态层的对应点）。
    #[test]
    fn push_add_pends_until_process_pending() {
        let mut table = PeopleTable::default();
        table.push_add(1, 10.5, 20.25);
        assert_eq!(table.len(), 0, "入队后表必须仍为空（pending 不可见）");
        assert!(table.ids().is_empty(), "入队后 id 列表必须为空");

        table.process_pending();
        assert_eq!(table.len(), 1, "消化 pending 后表里必须 1 人");
        assert_eq!(table.ids(), vec![1], "id 必须按入队值落地");
    }

    /// 验收 AC3 的状态层一半：`has_id` 只查表、不查 pending ⇒ 同窗口入队两条同 id 都保住。
    ///
    /// 源码依据 `ChangePedestrianState.java:35`（`findPedestrianById` 遍历的是表）。
    /// 可失败性：把 `has_id` 写成「表 + pending 都查」，或在 `process_pending` 里按 id 去重
    /// ⇒ 后半条断言红（`ids()` 只剩 `[1]`）。
    #[test]
    fn has_id_ignores_pending_and_landing_keeps_duplicates() {
        let mut table = PeopleTable::default();
        table.push_add(1, 0.0, 0.0);
        assert!(!table.has_id(1), "pending 里的 id 对 has_id 不可见（源码只查表）");

        table.push_add(1, 5.0, 6.0);
        table.process_pending();
        assert!(table.has_id(1), "落地后 has_id 必须为真");
        assert_eq!(table.ids(), vec![1, 1], "同 id 两条都必须落地（不得去重）");
    }

    /// 契约 A 末条：落地顺序 = **入队序**（不是排序、不是哈希桶序）。
    ///
    /// 可失败性：`process_pending` 里排序或改成 `BTreeMap` 取值 ⇒ 红。
    #[test]
    fn landing_preserves_insertion_order() {
        let mut table = PeopleTable::default();
        table.push_add(3, 1.0, 1.0);
        table.push_add(1, 2.0, 2.0);
        table.process_pending();
        assert_eq!(table.ids(), vec![3, 1], "顺序必须是入队序 [3, 1]");
    }

    /// 验收 AC8 的状态层（Q4-A 的一半）：`clear()` **同时**清表与 pending。
    ///
    /// 可失败性：只 `people.clear()` ⇒ 最后一条断言红（pending 在下次 `process_pending`
    /// 里复活）。`src/server.rs` 的 `server_start_clears_people` 锁入口接线，
    /// 本测试锁 `clear()` 自身 —— 两者缺一不可（M5 修复轮 M2 的伪测试教训）。
    #[test]
    fn clear_clears_table_and_pending() {
        let mut table = PeopleTable::default();
        table.push_add(1, 0.0, 0.0);
        table.process_pending();
        table.push_add(2, 0.0, 0.0);
        assert_eq!(table.len(), 1, "前置：1 人已落地 + 1 条 pending");

        table.clear();
        assert_eq!(table.len(), 0, "清空后表必须空");
        assert!(!table.has_id(1), "清空后按 id 也查不到");
        table.process_pending();
        assert_eq!(table.len(), 0, "清空后 pending 不得复活（只清表的写法会在这里红）");
    }
}
