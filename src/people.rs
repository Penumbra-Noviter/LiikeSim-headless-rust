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
//! | `move`/`remove` 的存在性校验在**命令时刻**查表（不查 pending） | `ChangePedestrianState.java:42-58` |
//! | `remove` 对已在 `pendingRemovals` 的 id 去重（`List<String>.contains`） | `ChangePedestrianState.java:55-57` |
//! | moves 落地：`setX/setY` + `setVelocity(cos(rad)·speed, sin(rad)·speed)`，`speed = 1.14` | `ChangePedestrianState.java:114-138` + `Pedestrian.java:142` |
//!
//! ## 三个 pending 队列的形状与**落地顺序**（契约，不可换）
//!
//! `T-601b1` 建了表 + `pending_adds`；`T-601b2` 补齐 `pending_removals` / `pending_moves`
//! 并把 [`PeopleTable::process_pending`] 扩成三段，顺序恒为 **adds → removals → moves**
//! （原版三条语句的次序，见上表首行）。三个队列的语义**互不相同，不可「统一」**：
//!
//! - `adds`：**不去重**（同窗口两次 `add(1)` 落地成两条同 id，见 `has_id` 的注释）；
//! - `removals`：按**原始字符串**去重（`pendingRemovals` 是 `List<String>` +
//!   `contains(peopleId)`，`:55-57`）⇒ `"1"` 与 `"01"` 是两条；
//! - `moves`：不存 `z`（源码读了 `data[4]` 但不用）。
//!
//! 落地顺序为什么是契约：`move(1)`+`remove(1)` 同窗口时，removals 先删人 ⇒ moves
//! **静默跳过**；`remove(1)`+`add(1)` 同窗口时，adds 先落地 ⇒ 下一步表里是「删掉的那条」
//! 而不是「刚加的那条」（判别点由 `removals_land_before_moves_so_moves_hit_the_survivor`
//! 与 `adds_land_before_removals_in_same_window` 两条状态层测试钉住）。

/// 行人构造参数里的**唯一数值常量**：`speed = 1.14`
/// （`Pedestrian.java:142` 的构造实参 / `ChangePedestrianState.java:87` 的第 5 实参）。
///
/// **写死 `1.14`，不用近似值**：`moveSinglePeople` 只写 `x/y` 与 velocity，而读侧 `angle`
/// 属性是从 velocity **反算**的（`atan2` → `toDegrees` → `roundDouble(·, 4)`，
/// `PedestrianValueRetrieval.java:102-116`）⇒ 这个常量直接决定回读角度的幅度。
/// `1.1`/`1.15` 会让返回向量与 `1.14` 不同（`hypot` 差几个百分点），
/// 「命令给 `angle=270`、查询得 `-90.0`」这条契约就断了（票面契约 D 末条）。
const PEDESTRIAN_SPEED: f64 = 1.14;

/// 一名行人：id + 坐标 + **速度状态**（`T-601b2` 起齐全；读侧归 `T-601c`）。
///
/// 字段对应 `Pedestrian.java:61-107`：`x`/`y`（`setCurrentPos` 与 `setX/setY` 写）、
/// `speed`（构造后永不改）、`vx`/`vy`（只在 moves 落地时写成 `cos/sin(rad)·speed`，
/// 加人后恒 `(0,0)`）、`dvx`/`dvy`（`desiredVelocity`，外部行人恒 `(0,0)`，读取方在 c 票）。
///
/// **`dvx`/`dvy` 的读取点是 `people_api::person_angle` 的第二档回退分支**（`T-601c`）：
/// 外部行人的 `desiredVelocity` 恒 `(0,0)` ⇒ 该分支不可观测，但结构必须写全
/// （源码 `PedestrianValueRetrieval.java:108-113`）。`T-601c` 起这两个字段有读取方，
/// 模块级 `#[allow(dead_code)]` 已回收（回收后仍无生产消费者的 `len()` /
/// `pending_counts()` 改挂方法级 allow，见各自文档）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Person {
    /// 解析后的整数 id（`peopleId` 的**原始字符串**不入表：比较键是 i32，
    /// 回显用的是命令时刻的原始串，见 `people_api::add_people_xy`）。
    pub id: i32,
    /// 落地时的 `x`（入口已 `as f32 as f64` 窄化）。
    pub x: f64,
    /// 落地时的 `y`（同上）。
    pub y: f64,
    /// 构造时写死的 [`PEDESTRIAN_SPEED`]；velocity 的幅度就是它。
    pub speed: f64,
    /// velocity 的 x 分量（`getVelocity()`）。
    pub vx: f64,
    /// velocity 的 y 分量。
    pub vy: f64,
    /// desiredVelocity 的 x 分量（外部行人恒 `0.0`；读取方在 `T-601c`）。
    pub dvx: f64,
    /// desiredVelocity 的 y 分量（同上）。
    pub dvy: f64,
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

/// 一条待落地的「移人」请求：`{id, x, y, angle}`（票面契约 C 的四元）。
///
/// **不存 `z`**：源码 `ClientRequest.java:1714-1717` 解析了它（缺失/坏值 ⇒ 关连接），
/// 但 `processPendingMoves` 只读 `data[1..4]`（`ChangePedestrianState.java:114-138`）
/// ⇒ `z` 在命令层解析后丢弃（票面「高不确定实现点」#5）。
#[derive(Debug, Clone, Copy)]
struct PendingMove {
    id: i32,
    x: f64,
    y: f64,
    /// 弧度换算的**输入**（度）。落地时用 Java 原式 `angle / 180.0 * PI` 换成弧度。
    angle: f64,
}

/// 行人状态表：**已落地**的行人 + **待落地**的三个队列（票面契约 A/C）。
///
/// 顺序即契约：`people` 是 `Vec`（插入序），`pending_adds` 同理 —— 落地后
/// `ids()` 的顺序就是入队序（`getPeopleIdList` 的顺序是契约，`T-601c` 断言；
/// 理由：原版是 `ArrayList` 且本路网零内部行人 ⇒ `Simulation.step:208-219` 的重排保持插入序）。
#[derive(Debug, Default)]
pub struct PeopleTable {
    /// 已落地的行人（插入序）。
    people: Vec<Person>,
    /// 待落地的加人队列（`addPeopleXY` 命令时刻入队，`step()` 末尾统一落地）。
    /// **不去重**（同窗口两次 `add(1)` 落地成两条）。
    pending_adds: Vec<PendingAdd>,
    /// 待落地的移人队列：**原始字符串**的 id（`ArrayList<String>`，按 `==` 去重）。
    pending_removals: Vec<String>,
    /// 待落地的移动队列：`{id, x, y, angle}`（`z` 已丢弃）。
    pending_moves: Vec<PendingMove>,
}

impl PeopleTable {
    /// 清空**表与全部 pending 队列**（`reset()` 的唯一调用点）。
    ///
    /// 四半都必须清：只清表会让 pending 里的加/移/移人在下一次 `step()` 里「复活」，
    /// 用户裁决 Q4-A（`start` 与 `simulationRestart` 都清空）就不成立。
    /// `T-601b2` 把 b1 的两半扩到**四个容器**：漏掉任一个 pending 队列都会被
    /// `people_api::clear_clears_table_and_all_pending` 的 `pending_counts()` 断言抓到。
    pub fn clear(&mut self) {
        self.people.clear();
        self.pending_adds.clear();
        self.pending_removals.clear();
        self.pending_moves.clear();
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

    /// 把一条移人请求**入队**（不落地）。
    ///
    /// `angle` 是**度**（入口已 `as f32 as f64` 窄化）；弧度换算发生在落地时
    /// （Java 原式 `angle / 180.0 * PI`，见 [`Self::process_pending`] 段 3）。
    pub fn push_move(&mut self, id: i32, x: f64, y: f64, angle: f64) {
        self.pending_moves.push(PendingMove { id, x, y, angle });
    }

    /// 把一条移除请求**入队**：`raw` 是 `peopleId` 的**原始字符串**。
    ///
    /// 去重键就是这条原始串（不是解析后的 id）：原版 `pendingRemovals` 是
    /// `List<String>`、用 `contains(peopleId)` 判重（`ChangePedestrianState.java:55-57`）
    /// ⇒ `"1"` 与 `"01"` 算两条（表内若有两个 id=1 的行人，两次移除各删一个）。
    /// **重复入队不报错**：命令层照旧回 `移除行人成功`，只是不再入队第二次。
    pub fn push_remove(&mut self, raw: String) {
        if !self.pending_removals.contains(&raw) {
            self.pending_removals.push(raw);
        }
    }

    /// 消化 pending 队列（**`Simulator::step()` 末尾的唯一调用点**）。
    ///
    /// 顺序：adds → removals → moves（源码 `Simulation.java:166-168` 的三条语句），
    /// 三段之间**不得插入任何其它语句**（票面契约 C）。这个顺序是可观测契约：
    /// removals 先于 moves ⇒ 同窗口 `move(1)` + `remove(1)` 的 moves **静默跳过**
    /// （人已删；源码 `find==null ⇒ continue`，不产生第二个响应）；adds 先于 removals
    /// ⇒ 同窗口 `remove(1)` + `add(1)` 落地后表空（add 在命令时刻就已报 `已存在`）。
    ///
    /// 落地动作都在 `Person` 上就地完成，**不调任何内核函数**。
    ///
    /// ## 签名就是「零影响」的类型级证据
    ///
    /// 本函数**不接收** `&mut Simulator`、**不接收** RNG（票面契约 D）⇒ 它物理上碰不到
    /// `time` / `rng` / 车辆表，「`step()` 里加这一行不会改变默认轨迹」不靠人读代码确认
    /// （`CONSENSUS.md` §4 第 3/5 条）。
    pub fn process_pending(&mut self) {
        // 段 1：adds —— 新建 Person 并按入队序 push（源码 `processPendingAdds:88-92`）
        for add in self.pending_adds.iter() {
            self.people.push(Person {
                id: add.id,
                x: add.x,
                y: add.y,
                speed: PEDESTRIAN_SPEED,
                vx: 0.0,
                vy: 0.0,
                dvx: 0.0,
                dvy: 0.0,
            });
        }
        self.pending_adds.clear();
        // 段 2：removals —— 按**原始串**解析后删**首个**同 id（重复 id 时删首个）；
        // 解析不出整数或表里没有 ⇒ 静默跳过（原版 `findPedestrianById` 回 null 就 continue，
        // `ChangePedestrianState.java:60-75`：响应早在命令时刻给出，落地期不再报错）。
        for raw in self.pending_removals.iter() {
            let Ok(id) = raw.parse::<i32>() else {
                continue;
            };
            if let Some(i) = self.people.iter().position(|p| p.id == id) {
                self.people.remove(i);
            }
        }
        self.pending_removals.clear();
        // 段 3：moves —— 写坐标 + 写 velocity（源码 `processPendingMoves:114-138`）。
        // 表里找不到 ⇒ 静默跳过（同上；`move` + `remove` 同窗口就是这个分支）。
        // 弧度用 **Java 原式** `angle / 180.0 * PI`，不用 `f64::to_radians()`
        // （后者是 `angle * (PI/180)`，运算次序不同会差 1 ulp，见 `CONSENSUS.md` §1.1）。
        for mv in self.pending_moves.iter() {
            let Some(p) = self.people.iter_mut().find(|p| p.id == mv.id) else {
                continue;
            };
            p.x = mv.x;
            p.y = mv.y;
            let rad = mv.angle / 180.0 * std::f64::consts::PI;
            p.vx = rad.cos() * p.speed;
            p.vy = rad.sin() * p.speed;
        }
        self.pending_moves.clear();
    }

    /// 已落地行人的条数（**不是**「表 + pending」）。
    ///
    /// **bin target 内没有生产消费者**（`getPeopleIdList` 用的是 [`Self::ids`]，
    /// `getSinglePeopleInfo` 用的是 [`Self::get`]）⇒ 本方法的判据由单测承载
    /// （`src/server.rs` 的 `server_start_clears_people` /
    /// `server_simulation_restart_clears_people` 与 `people_api` 的落地断言都在读它）。
    ///
    /// `T-601c` 回收了 `src/main.rs` 的模块级 `#[allow(dead_code)]`，故本方法与
    /// [`Self::pending_counts`] 改挂**方法级** `#[cfg_attr(not(test), allow(dead_code))]`
    /// —— 与 `obstacle.rs` 的 `len` / `view` 的 `T-501b` 处置同型（净警告增量 0）。
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn len(&self) -> usize {
        self.people.len()
    }

    /// 已落地行人的 id 列表（**插入序**）。
    ///
    /// `getPeopleIdList` 的**唯一数据来源**（`T-601c`）：返回形态（Java List 文本 `[1, 2]`）
    /// 由 `people_api::get_people_id_list` + `proto_util::java_list` 决定，本方法只保证
    /// **顺序契约**（插入序，重复 id 保留）。
    pub fn ids(&self) -> Vec<i32> {
        self.people.iter().map(|p| p.id).collect()
    }

    /// 按 id 取**首个**匹配的行人（重复 id 时取最先落地那条）。
    ///
    /// 与 `has_id` 同口径（只查表）。`T-601c` 起有三类生产消费者：
    /// `getSinglePeopleInfo` 的四属性回读（`people_api::single_people_info_for`）
    /// 与 `move` / `remove` 的「命令时刻存在性校验」（`people_api::move_person` /
    /// `remove_person`，它们走 `has_id`）。
    pub fn get(&self, id: i32) -> Option<&Person> {
        self.people.iter().find(|p| p.id == id)
    }

    /// 三个 pending 队列的长度 `(adds, removals, moves)`。
    ///
    /// 存在的唯一理由是**可观测性**：`clear()` 的 `Q4-A` 契约要求「表空 + 三队列空」，
    /// 而 `len()` 只看表。没有这个访问器，「漏清某个 pending 队列」只能在下一个
    /// `step()` 之后才间接暴露（且 `moves` 漏清时**完全不可观测**——它不新建任何行）。
    ///
    /// **读者只有单测**（`people.rs` / `people_api.rs` / `server.rs` 的复位断言）⇒
    /// 与 [`Self::len`] 同款方法级 allow（`T-601c` 回收模块级 allow 后的同型处置）。
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn pending_counts(&self) -> (usize, usize, usize) {
        (
            self.pending_adds.len(),
            self.pending_removals.len(),
            self.pending_moves.len(),
        )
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

    /// 验收 AC8 的状态层（Q4-A 的一半）：`clear()` **同时**清表与**三个** pending 队列。
    ///
    /// 可失败性：只 `people.clear()` ⇒ 倒数第二条断言红（三队列长度不为 0）；
    /// 只清 adds ⇒ `pending_counts()` 的另外两个分量非 0 ⇒ 红。`src/server.rs` 的
    /// `server_start_clears_people` / `server_simulation_restart_clears_people` 锁入口接线，
    /// 本测试锁 `clear()` 自身 —— 两者缺一不可（M5 修复轮 M2 的伪测试教训）。
    #[test]
    fn clear_clears_table_and_pending_queues() {
        let mut table = PeopleTable::default();
        table.push_add(1, 0.0, 0.0);
        table.process_pending();
        // 三个队列各留一条未消化的（此时表里 1 人）
        table.push_add(2, 0.0, 0.0);
        table.push_remove("1".to_string());
        table.push_move(1, 5.0, 6.0, 0.0);
        assert_eq!(table.len(), 1, "前置：1 人已落地");
        assert_eq!(table.pending_counts(), (1, 1, 1), "前置：三队列各 1 条");

        table.clear();
        assert_eq!(table.len(), 0, "清空后表必须空");
        assert!(!table.has_id(1), "清空后按 id 也查不到");
        assert_eq!(table.pending_counts(), (0, 0, 0), "三个 pending 队列都必须清空");
        table.process_pending();
        assert_eq!(table.len(), 0, "清空后 pending 不得复活（只清表的写法会在这里红）");
    }

    // ============ T-601b2：moves / removals 的状态层 ============

    /// 验收 AC1 的状态层：`push_move` 之后**不落地**，`process_pending` 之后才写 `x`/`y`
    /// 与 velocity。
    ///
    /// 可失败性：`push_move` 写成「立即写表」⇒ 第一条位置断言红；漏乘 `speed` ⇒ 幅度红。
    #[test]
    fn push_move_pends_until_process_pending() {
        let mut table = PeopleTable::default();
        table.push_add(1, 10.5, 20.25);
        table.process_pending();
        let before = *table.get(1).expect("id=1 已落地");

        table.push_move(1, 30.5, 40.5, 0.0);
        let pending = table.get(1).expect("表内仍有 id=1");
        assert_eq!((pending.x, pending.y), (10.5, 20.25), "入队后位置不得改变（pending 不可见）");
        assert_eq!((pending.vx, pending.vy), (0.0, 0.0), "入队后 velocity 仍为零");
        assert_eq!(table.pending_counts(), (0, 0, 1), "moves 队列必须有 1 条");

        table.process_pending();
        let after = *table.get(1).expect("落地后仍在表内");
        assert_eq!((after.x, after.y), (30.5, 40.5), "落地后 x/y 必须写成命令值");
        assert_eq!(after.id, before.id, "落地不得改 id");
        assert_eq!(after.speed, before.speed, "落地不得改 speed（外部行人恒 1.14）");
        assert!((after.vx - 1.14).abs() < 1e-15, "angle=0 ⇒ vx = speed = 1.14，实得 {}", after.vx);
        assert_eq!(after.vy, 0.0, "angle=0 ⇒ vy 必须逐位为 0");
        assert_eq!(table.pending_counts(), (0, 0, 0), "落地后 moves 队列必须清空");
    }

    /// 验收 AC5 的**状态层判别点**：removals 必须**先于** moves（票面契约 C 的顺序）。
    ///
    /// 构造使两种顺序**结果不同**的输入：表里两个 id=1（`x` = 1 和 2），同窗口再
    /// `push_remove("1")` + `push_move(1, x=99)`：正确顺序删首个、moves 写**幸存者**
    /// ⇒ 留下的是 x=99；颠倒顺序则 moves 先写首个、removals 再删首个 ⇒ 幸存者仍是 x=2。
    /// 判据是「留下的那人的 x」而不是「表空」—— 两种顺序在「表空」上不可区分。
    ///
    /// 可失败性：段 2/段 3 对调 ⇒ 最后一条断言得 `2.0` ⇒ 红（变异 A 的状态层判据）。
    #[test]
    fn removals_land_before_moves_so_moves_hit_the_survivor() {
        let mut table = PeopleTable::default();
        table.push_add(1, 1.0, 0.0);
        table.push_add(1, 2.0, 0.0);
        table.process_pending();
        assert_eq!(table.ids(), vec![1, 1], "前置：两个同 id 行人");

        table.push_remove("1".to_string());
        table.push_move(1, 99.0, 0.0, 0.0);
        table.process_pending();

        assert_eq!(table.ids(), vec![1], "删掉首个后剩一个");
        assert_eq!(
            table.get(1).expect("幸存者").x,
            99.0,
            "moves 必须落在**幸存者**上（颠倒 removals/moves ⇒ 幸存者仍是 2.0）"
        );
    }

    /// 验收 AC5② 的状态层判别点：adds 必须**先于** removals。
    ///
    /// 同窗口 `push_remove("1")` + `push_add(1, …)`：
    ///
    /// - 正确顺序（adds → removals）：先落地 1，再删掉它 ⇒ **表空**；
    /// - 颠倒顺序（removals → adds）：removals 找不到任何东西（静默跳过），add 落地 ⇒ 表里 1 人。
    ///
    /// 可失败性：把段 1 挪到段 2 之后 ⇒ 最后断言得 `[1]` ⇒ 红。
    #[test]
    fn adds_land_before_removals_in_same_window() {
        let mut table = PeopleTable::default();
        table.push_remove("1".to_string());
        table.push_add(1, 0.0, 0.0);
        table.process_pending();
        assert!(
            table.ids().is_empty(),
            "同窗口 remove(1)+add(1) 落地后必须为空（adds 先落地、紧跟 removals 删掉），实得 {:?}",
            table.ids()
        );
    }
}
