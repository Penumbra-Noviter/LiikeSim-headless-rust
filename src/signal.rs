//! 信号相位构型层：路网 → 交叉口（相位表 + 相位环 + 累计时刻表 + 灯映射）。
//!
//! 纯数据变换，**不依赖仿真内核**：给定一份已解析的 [`Network`]，一次性建出
//! 「节点 → 交叉口」，并回答「这个连接器当前是红/黄/绿」。
//!
//! 语义来源（原版 Java，反编译 + 主会话复核）：
//! `IntersectionDto:100-172` 的构型期（节点集合、相位环、`phaseTime`、`phaseConnLight`），
//! `IntesectionControl:34-56` 的时钟（本模块只存状态，推进在 `sim` 侧接线）。
//!
//! 三处**有意偏离**原版，均写入 [`IntersectionTable::warnings`] 而不 panic：
//! 相位环断裂、`state` 短于灯位号、`offset != 0`（不做对齐，仅存字段）。


use std::collections::{BTreeMap, BTreeSet};

use crate::network::{ConnKind, Connector, Network, SignalPhase};

/// 灯色。**没有 `Unknown` 变体**：查不到映射即 [`None`]（= 无信控 ⇒ 门控惰性），
/// 绝不把「不知道」当成红灯处理（否则默认路网会被误门控，破 G1）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Light {
    /// 红
    Red,
    /// 黄
    Yellow,
    /// 绿
    Green,
}

/// 单个相位（对应一条 `<signalTiming>`）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Phase {
    /// 相位号（= XML `phaseNo`，也是 `phases` 的键）
    pub no: i32,
    /// 相位名（XML `phaseName`）
    pub name: String,
    /// 逐字符灯色串（XML `phaseState`，字符位 = `link_index - 1`）
    pub state: String,
    /// 下一个相位号（XML `nxtPhaseState`）
    pub next: i32,
    /// 相位时长（秒）
    pub duration: i32,
}

/// 一个交叉口的信号构型与当前时钟状态。
///
/// **写面只走 [`Intersection::apply_state`] / [`Intersection::apply_duration`] /
/// [`Intersection::apply_phase`]**：相位表、灯色映射与时钟字段都是私有的，
/// 外部只经只读访问器读取（批次 134 / T-134C，TD-209）。
#[derive(Debug, Clone, Default)]
pub struct Intersection {
    /// 节点号（= XML `<node num>`）
    pub id: i32,
    /// 相位表，键 = [`Phase::no`]
    phases: BTreeMap<i32, Phase>,
    /// 相位起点累计末时刻（秒），键 = [`Phase::no`]
    phase_time: BTreeMap<i32, i32>,
    /// 相位环：当前相位 → 下一相位。
    ///
    /// **私有**（TD-44 / T-724）：环只有两个内部读者 —— 本模块的
    /// [`Intersection::remaining_green_time`] 与 [`IntersectionTable::phase_change`]。
    /// 「剩余绿灯时间」的计算搬回本模块后，本字段失去唯一外部读者（仿真内核），故撤 `pub`。
    /// 相位号/灯色/时钟的对外读面仍走只读访问器。
    now_to_next: BTreeMap<i32, i32>,
    /// 每个相位下「灯位号(1 基) → 灯」
    phase_light: BTreeMap<i32, BTreeMap<i32, Light>>,
    /// 当前相位下的「灯位号 → 灯」
    now_light: BTreeMap<i32, Light>,
    /// 环总时长（秒）
    cycle_time: i32,
    /// 当前相位号（0 = 无相位）
    now_phase: i32,
    /// 当前相位已过秒数
    now_cycle_time: i32,
    /// 相位偏移（秒，XML `offset`）；本实现只存不用于对齐
    offset: i32,
    /// 本节点**全部**参与信号判定的灯位号（1 基），= 原版 `connectionHashMap.keySet()`。
    ///
    /// 写入侧（`apply_state`）重建某个相位的灯映射时，必须遍历**这个集合**而不是
    /// 「旧映射里已有的键」：旧映射只含「旧 `state` 里能识别的字符」对应的灯位，
    /// 若某个灯位在旧串里是脏字符（本实现自定的降级，原版会加载期报错），
    /// 按旧键集重建就会永久丢掉该灯位。私有字段：协议层不需要它。
    link_indices: BTreeSet<i32>,
}

impl Intersection {
    /// 本节点是否配置了相位（相位表非空）。
    pub fn has_phases(&self) -> bool {
        !self.phases.is_empty()
    }

    /// 按相位号取一个相位（键即 [`Phase::no`]；不存在 ⇒ `None`）。
    pub fn phase(&self, no: i32) -> Option<&Phase> {
        self.phases.get(&no)
    }

    /// 相位号**升序**枚举全部相位（不外露内部 `BTreeMap`；相位号取 [`Phase::no`]）。
    pub fn phases_in_order(&self) -> impl Iterator<Item = &Phase> + '_ {
        self.phases.values()
    }

    /// 相位号升序枚举 `(相位号, 该相位起点累计末时刻秒)`。
    pub fn phase_deadlines(&self) -> impl Iterator<Item = (i32, i32)> + '_ {
        self.phase_time.iter().map(|(no, t)| (*no, *t))
    }

    /// 某相位下各灯位 `(灯位号, 灯)`，按灯位号升序；该相位不存在 ⇒ 空迭代。
    pub fn phase_lights(&self, phase_no: i32) -> impl Iterator<Item = (i32, Light)> + '_ {
        self.phase_light
            .get(&phase_no)
            .into_iter()
            .flat_map(|m| m.iter().map(|(link, light)| (*link, *light)))
    }

    /// 当前相位下某灯位的灯色（该灯位没有映射 ⇒ `None`）。
    ///
    /// 单点灯色查询的**唯一**实现：仿真内核 [`IntersectionTable::light_of`] 经它
    /// （视图读面经 [`Self::now_lights`]；两者都不再外露/直读私有 `now_light` 表）。
    pub fn light_at(&self, link_index: i32) -> Option<Light> {
        self.now_light.get(&link_index).copied()
    }

    /// 当前相位下全部灯位 `(灯位号, 灯)`，按灯位号升序。
    pub fn now_lights(&self) -> impl Iterator<Item = (i32, Light)> + '_ {
        self.now_light.iter().map(|(link, light)| (*link, *light))
    }

    /// 环总时长（秒）。
    pub fn cycle_time(&self) -> i32 {
        self.cycle_time
    }

    /// 当前相位号（0 = 无相位）。
    pub fn now_phase(&self) -> i32 {
        self.now_phase
    }

    /// 当前相位已过秒数。
    pub fn now_cycle_time(&self) -> i32 {
        self.now_cycle_time
    }

    /// 相位偏移（秒，XML `offset`；本实现只存不用于对齐）。
    pub fn offset(&self) -> i32 {
        self.offset
    }
}

/// 写入被拒的原因。
///
/// **只回答「哪一类拒因」，不含任何数字**。原因是原版两条写入命令的「交叉口不存在」串
/// **冒号不对称**（`ChangeTrafficLightsState.java:25` = `交叉口{id}不存在` 无冒号，
/// `:49` = `交叉口:{id}不存在` 有冒号），这是原版缺陷但**必须逐字复刻**。
/// 把数字与前缀留在协议层由两条独立分支各自装配，就在结构上杜绝了
/// 「用一个格式化函数同时服务两条命令」这个 bug（票面点名的最易写错处 #1）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RejectReason {
    /// 交叉口不存在（`ChangeTrafficLightsState:24-26` / `:48-50`）
    NoIntersection,
    /// 相位不存在（`:27-30` / `:51-54`）
    NoPhase,
    /// 相位状态长度不匹配（`:55-57`）
    LengthMismatch,
    /// 相位状态含 `G`/`R`/`Y` 以外的字符（`:58-62`）
    BadChar,
}

/// `setPhaseDuration` 的拒因（**自包含，不复用 [`RejectReason`]**）。
///
/// 为什么不复用：`RejectReason` 是 `setCurrentPhaseId` / `setPhaseState` 共用的四条拒因，
/// 那两条**没有**「时长非正」这一支。把 `NonPositiveDuration` 塞进 `RejectReason` 会强迫
/// 那两个 match 各加一个不可达分支（编译器会要求穷尽），等于为了第三条命令污染前两条的
/// 类型面。本命令的拒因自成一枚举，前两条代码一字不动。
///
/// 为什么不直接让内核返回 `String`（票面第 19 行的签名）：T-207 已把三条写入命令的
/// 错误串装配**统一收在协议层**，内核只回「哪一类拒因」，这让「交叉口不存在」的冒号
/// 不对称（`setCurrentPhaseId` 无冒号 / 另两条有冒号）在结构上不可能被抹平。沿用该分工。
///
/// 带数据的只有 [`Self::BrokenChain`]：D2 的内层串
/// `相位配置错误：相位{id}的下一相位不存在` 必须写出**哪一环断了**。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DurationError {
    /// 交叉口不存在（`ChangeTrafficLightsState:85-88`，本命令的串**有冒号**）
    NoIntersection,
    /// 相位不存在（`:89-92`）
    NoPhase,
    /// 相位时长非正（`:93-95`，`duration <= 0` 含 0 与负数）
    NonPositiveDuration,
    /// 相位环断裂，`phase_id` = **命令传入的**相位号（不是断链处）。
    ///
    /// **本实现自定，非源码事实**：原版 `ChangeTrafficLightsState:104-116` 的 `while`
    /// 无环长度守卫 —— `next` 断裂时 `phaseHashMap.get` 返回 `null` ⇒ NPE，
    /// 自环时**死循环**把 GUI 线程拖死。按用户裁决 D2（`CONSENSUS.md` §5.5 / §12）
    /// 我们不复刻挂死，改为在有限步内返回该拒因。
    BrokenChain {
        /// **命令传入的**相位号（不是断链处那个相位号）。
        ///
        /// 由 [`Intersection::apply_duration`] 在整环重算失败时回填：协议层的拒因串写的是
        /// 「相位{id}的下一相位不存在」，那个 `{id}` 是**用户指定的那一环**，不是实际断裂点。
        /// 断裂点的具体位置（`next` 缺失 / 提前闭合 / 只覆盖部分）由 `RingBreak` 承载，
        /// 不跨过模块边界。
        phase_id: i32,
    },
}

impl Intersection {
    /// 切到指定相位并**立刻**刷新灯色（原版 `ChangeTrafficLightsState.setCurrentPhaseId:22-43`）。
    ///
    /// 逐条照抄源码的三处写入：
    /// 1. `now_phase = phase_id`（`:31`）；
    /// 2. `now_cycle_time = phase_time[phase_id] − duration[phase_id]`（`:32-34`）——
    ///    **该相位起点的周期内秒数**，不是 0、不是 `min`、不是 `cycle_time`。
    ///    手算示例（节点 1，`phase_time{1:20, 2:40}`、两相位 `duration=20`）：
    ///    切相位 2 ⇒ `40 − 20 = 20`；切相位 1 ⇒ `20 − 20 = 0`。
    /// 3. **命令内**调 `connectionSignalChange(phaseId, dto)`（`:37`）⇒ `now_light` 立即换成
    ///    该相位的映射；`lampChange()`（`:38`）只改 JavaFX 画笔，当前无 GUI 渲染消费者未实现（GUI 不再排除，后续按原版补齐）。
    ///
    /// 与 [`Self::apply_state`] 的关键差异：**本方法立刻对车辆生效**，`apply_state` 不。
    ///
    /// `phase_time` 缺该相位键时按 **0** 处理（票面高不确定点 #1 的处置：照源码字面
    /// 直接取 `getPhaseTime().get(phaseId)`，缺失即 NPE，本实现降级为 0 而不 panic）。
    pub fn apply_phase(&mut self, phase_id: i32) -> Result<(), RejectReason> {
        let Some(phase) = self.phases.get(&phase_id) else {
            return Err(RejectReason::NoPhase);
        };
        let duration = phase.duration;
        let phase_time = self.phase_time.get(&phase_id).copied().unwrap_or(0);
        self.now_phase = phase_id;
        // 饱和减法：构型合法时 phase_time ≥ duration 恒成立（后者含在前者的累计里），
        // 两者相等即相位 1 的 `20 − 20 = 0`；只在降级数据上才可能反向。
        self.now_cycle_time = phase_time.saturating_sub(duration);
        // `connectionSignalChange` 的等价物：立刻换当前灯映射。
        self.now_light = self.phase_light.get(&phase_id).cloned().unwrap_or_default();
        Ok(())
    }

    /// 改写某个相位的灯色串并重建该相位的灯映射，
    /// **不**刷新 `now_light`（原版 `setPhaseState:46-81`）。
    ///
    /// 校验顺序**即语义**（票面验收 2 的反例：长度错且字符也错时必须先报长度）：
    /// ① 相位存在（`:51-54`）；② 长度相等（`:55-57`）；③ 逐字符 ∈ `{G,R,Y}`（`:58-62`）；
    /// ④ 写 `phase.state`（`:63`）；⑤ 重建 `{linkIndex → 灯}`（`:64-80`）。
    ///
    /// 第 ⑤ 步之后**不调** `connectionSignalChange` ⇒ 新串要等下一次
    /// [`IntersectionTable::phase_change`] 才被车辆看到（**可失败断言**，票面要求显式锁住）。
    ///
    /// 字符位用 `chars()`（**字符**索引）而非字节索引：`link_index` 是 1 基，
    /// 故取 `chars()[link_index − 1]`；`link_index <= 0` 与「`state` 短于灯位号」两种越界
    /// 都只跳过该灯位（无映射 ⇒ 门控惰性），**不 panic、不越界索引**。
    ///
    /// 遍历的灯位集合是本节点**全部**参与信号判定的灯位（= 原版 `connectionHashMap.keySet()`），
    /// 不是「旧映射已有的键」—— 后者会把旧串里的脏字符灯位永久丢掉。
    pub fn apply_state(&mut self, phase_id: i32, state: &str) -> Result<(), RejectReason> {
        let Some(phase) = self.phases.get(&phase_id) else {
            return Err(RejectReason::NoPhase);
        };
        // ② 长度**先于**字符（原版 `:55` 在 `:58` 之前）
        if state.chars().count() != phase.state.chars().count() {
            return Err(RejectReason::LengthMismatch);
        }
        // ③ 逐字符门禁
        if state.chars().any(|c| light_of_char(c).is_none()) {
            return Err(RejectReason::BadChar);
        }
        // ④ 写串（`:63`，在校验之后：任一校验失败都不得留下半改状态）
        if let Some(p) = self.phases.get_mut(&phase_id) {
            p.state = state.to_string();
        }
        // ⑤ 重建该相位的灯映射（`:64-80`，1 基字符位 + 两种越界守卫）
        let chars: Vec<char> = state.chars().collect();
        let mut lights: BTreeMap<i32, Light> = BTreeMap::new();
        for &link_index in &self.link_indices {
            if link_index <= 0 {
                continue; // 灯位号 0/负数 = 无灯位（既有 `build_one` 同口径）
            }
            if let Some(&ch) = chars.get((link_index - 1) as usize) {
                if let Some(light) = light_of_char(ch) {
                    lights.insert(link_index, light);
                }
            }
        }
        self.phase_light.insert(phase_id, lights);
        // 刻意**不**刷 `now_light`：原版此处没有 connectionSignalChange。
        Ok(())
    }

    /// 改写某相位的时长，**从起点沿 `next` 重走整环**重建 `phase_time`/`cycle_time`，
    /// 并按位移公式平移当前周期时钟。**不**刷新灯色。
    ///
    /// 来源 `ChangeTrafficLightsState.setPhaseDuration:83-122`。校验顺序**即语义**：
    /// ① 相位存在（`:89-92`）→ ② `duration <= 0` 拒（`:93-95`）
    /// → ③ 记旧 `phase_time[pid]` 与旧 `duration`（`:96-97`）→ ④ 写新时长（`:98`）
    /// → ⑤ 重走整环重建 `phase_time`/`cycle_time`（`:99-118`）→ ⑥ 平移 `now_cycle_time`（`:119-121`）。
    ///
    /// ## 环重走（`:104-116`）
    ///
    /// 从 `min(phases)`（源码写死 `phaseHashMap.get(1)`，本实现取最小键，二者在本路网等价
    /// —— 建表期已断言 `phases` 键 == `Phase.no`）起，沿 `next` 走回起点为止，边累计时长
    /// 边写 `phase_time[phaseNo] = 累计末时刻`。
    ///
    /// ## 时钟平移（`:119-121`）
    ///
    /// ```text
    /// now_cycle_time' = now_cycle_time − (旧 phase_time[pid] − 旧 duration)
    ///                                 + (新 phase_time[pid] − 新 duration)
    ///                 = now_cycle_time − 被改相位的【旧起点】+ 被改相位的【新起点】
    /// ```
    ///
    /// 语义是「把当前时刻挪到**等价的新位置**」，不是重置、不是按比例缩放。
    /// 值得注意的**数学性质**（本票推导并写进测试注释，不是实现取巧）：相位的「起点」=
    /// 环上它**之前**各相位时长之和，而改某相位自己的时长**不改变它自己的起点**
    /// ⇒ 位移量恒为 **0** ⇒ 合法构型下「照抄公式」与「不动 `now_cycle_time`」**数学等价**。
    /// 公式本身的可观测面只在「`phase_time` 与原始 `duration` 已分叉」的降级构型上出现
    /// （如 XML 给负时长时 `build_one` 用 `max(0)` 累计），见测试
    /// `apply_duration_shift_formula_is_source_faithful`。
    ///
    /// ## 两处**本实现自定，非源码事实**
    ///
    /// 1. **环断裂不挂死**（用户裁决 D2）：原版 `while` 无环守卫，`next` 断裂 ⇒ NPE、
    ///    自环 ⇒ 死循环。合并后走查在 `ring_order` 内完成（与建表期**同一份**实现），
    ///    步数超过 `phases.len() + 1` 即中止；其四个变体一律收敛为
    ///    [`DurationError::BrokenChain`]（不细化拒因，见该步的注释）。
    /// 2. **防越界守卫**：平移结果落在 `1..=cycle_time` 之外（`<= 0` 或 `> cycle_time`）时
    ///    钳到 `max(1)` 再对区间归一。这是**防御性偏离**，不改写公式本身。
    pub fn apply_duration(
        &mut self,
        phase_id: i32,
        duration: i32,
    ) -> Result<(), DurationError> {
        // ① 相位存在（`:89-92`）
        let Some(phase) = self.phases.get(&phase_id) else {
            return Err(DurationError::NoPhase);
        };
        // ② duration 必须为正（`:93-95`）
        if duration <= 0 {
            return Err(DurationError::NonPositiveDuration);
        }
        // ③ 记旧值（`:96-97`）。**必须在写新时长之前取**，否则旧起点项会算成新值。
        // `phase_time` 缺键 ⇒ 按 0 处理（原版此处直接 `get(...)` 得 null 即 NPE，我们降级不 panic）。
        let pre_phase_time = self.phase_time.get(&phase_id).copied().unwrap_or(0);
        let pre_duration = phase.duration;
        // ④ 写新时长（`:98`）
        if let Some(p) = self.phases.get_mut(&phase_id) {
            p.duration = duration;
        }
        // ⑤ 重走整环（`:99-118`）：环走查与建表期**共用** [`ring_order`]（TD-43）。
        let rebuilt = ring_order(&self.phases).map(|order| ring_times(&self.phases, &order));
        let (phase_time, cycle_time) = match rebuilt {
            Ok(rebuilt) => rebuilt,
            // 四个变体**逐一列出**（不写 `_ =>` 兜底）：新增变体时这里编译失败，
            // 逼着作者显式决定它的运行期出口。运行期不细分拒因 —— 协议面已定（D2 只说
            // 「哪一环断了」），把建表期的三条降级原因搬进 `DurationError` 属协议变更。
            Err(RingBreak::Empty)
            | Err(RingBreak::MissingNext { .. })
            | Err(RingBreak::EarlyClosure { .. })
            | Err(RingBreak::Partial { .. }) => {
                // 环断裂：**必须回滚时长**，否则命令报错却已改了状态（半改状态不可接受）。
                if let Some(p) = self.phases.get_mut(&phase_id) {
                    p.duration = pre_duration;
                }
                return Err(DurationError::BrokenChain { phase_id });
            }
        };
        self.phase_time = phase_time;
        self.cycle_time = cycle_time;
        // ⑥ 平移当前周期时钟（`:119-121`），照抄公式
        let now_phase_time = self.phase_time.get(&phase_id).copied().unwrap_or(0);
        let shifted = self
            .now_cycle_time
            .saturating_sub(pre_phase_time.saturating_sub(pre_duration))
            .saturating_add(now_phase_time.saturating_sub(duration));
        // 防越界守卫（**本实现自定，非源码事实**）：原版此处直接 set，越界值会带进下一拍
        // `phaseChange` 的判等（表现为该相位永远不翻）。这里钳进合法区间，宁可偏一拍也不卡死。
        self.now_cycle_time = clamp_cycle_clock(shifted, self.cycle_time);
        // 刻意**不**刷 `now_light`（同 `setPhaseState`：原版此处无 connectionSignalChange）。
        Ok(())
    }

    /// 本相位**剩余绿灯时间**（秒，原版 `greenLightTime` 的口径）。
    ///
    /// 语义逐语句同构于原版 `VehicleDto:310-322`：
    /// 剩余 = `phase_time[now_phase] − now_cycle_time`（缺键按 **0**）；
    /// 若**下一相位**对**同一灯位**也是 [`Light::Green`]，再 `+=` 下一相位的 `duration`
    /// （缺相位按 **0**）。
    ///
    /// `link_index` 只用于判定「下一相位该灯位是否绿」：本相位剩余秒数与灯位无关
    /// （同相位下所有灯位共享同一时钟），但下一相位的配色逐灯位不同，故必须传入。
    /// 灯位无映射（`link_index <= 0` / `state` 短于灯位号 / 脏字符）⇒ 视为「下一相位不绿」，
    /// **不叠加、也不当红灯**（与 [`IntersectionTable::light_of`] 的 `None` 口径同源）。
    ///
    /// **饱和算术 = 防溢出守卫，非源码事实。**
    ///
    /// 原版 Java `int` 无溢出检查（`phaseTime[nowPhase] − nowCycleTime` 与 `+= duration`
    /// 都是裸 `int` 运算），极端配时会静默回绕；我们**不复刻该缺陷**
    /// （同 CONSENSUS §12-D2「不复刻挂死/缺陷」纪律）。攻击面：协议接受
    /// `setPhaseDuration(id, 1, i32::MAX)`（`signal_api.rs` 明文「极大值是合法正数」）
    /// ⇒ 建表期/环重走的 `saturating_add` 把该相位的累计末时刻饱和成 `i32::MAX`；
    /// 若下一相位对同灯位也是绿（本路网默认全绿，恒成立），旧实现的
    /// `i32::MAX − 0 + 20` 会 debug panic / release 回绕成负数 ⇒ 绿灯反而设停线。
    /// 饱和后结果停在 `i32::MAX`（≥ 3 s）⇒ 内核的前瞻不触发，语义正确。
    /// 减法与加法同源，一并加固（防止 `now_cycle_time > phase_time` 的降级构型下溢）。
    ///
    /// 本方法**只回答「还剩多少秒」，不回答「要不要停」**：3 s 前瞻阈值属门控策略，
    /// 留在仿真内核（`sim.rs` 的 `GREEN_LOOKAHEAD_SECONDS`），不随相位数据搬入本模块。
    pub fn remaining_green_time(&self, link_index: i32) -> i32 {
        let now_phase = self.now_phase;
        let mut green_light_time = self
            .phase_time
            .get(&now_phase)
            .copied()
            .unwrap_or(0)
            .saturating_sub(self.now_cycle_time);
        if let Some(&next_phase) = self.now_to_next.get(&now_phase) {
            let next_green = self
                .phase_light
                .get(&next_phase)
                .and_then(|m| m.get(&link_index))
                .is_some_and(|l| *l == Light::Green);
            if next_green {
                green_light_time = green_light_time.saturating_add(
                    self.phases.get(&next_phase).map(|p| p.duration).unwrap_or(0),
                );
            }
        }
        green_light_time
    }
}

/// 把周期时钟钳进 `1..=cycle_time`（**防越界守卫，非源码事实**）。
///
/// `cycle_time <= 0` 时无可归一区间，回 0（该交叉口即「无有效周期」，时钟不再有意义）。
fn clamp_cycle_clock(value: i32, cycle_time: i32) -> i32 {
    if cycle_time <= 0 {
        return 0;
    }
    value.clamp(1, cycle_time)
}

/// 全部交叉口的信号表 + 建表期警告。
#[derive(Debug, Clone, Default)]
pub struct IntersectionTable {
    map: BTreeMap<i32, Intersection>,
    /// 到期：T-213 判定是否保留为排障面（唯一读者是 `warnings()` 访问器，而它自身尚无
    /// 生产消费者）。判定后删除本字段与访问器上的两处 allow。
    #[allow(dead_code)]
    warnings: Vec<String>,
}

impl IntersectionTable {
    /// 按路网建表：节点集合 = 全部 `num > 0` 的 `<node>`（与原版 `Init` 一致，**与 `tl` 无关**）。
    ///
    /// 配置非法时该节点降级为「空相位」（`phases` 空 ⇒ 无灯 ⇒ 门控惰性）并记警告，
    /// 不 panic：`Simulator::new` 的签名不可失败，加载期报错会把整个服务拖挂。
    pub fn build(net: &Network) -> Self {
        let mut map = BTreeMap::new();
        let mut warnings = Vec::new();
        for &id in net.nodes.keys() {
            map.insert(id, Intersection { id, ..Default::default() });
        }
        for (node_id, inter) in map.iter_mut() {
            let phases_of_node: Vec<&SignalPhase> =
                net.signal_phases.iter().filter(|p| p.node_id == *node_id).collect();
            if phases_of_node.is_empty() {
                continue;
            }
            build_one(inter, &phases_of_node, net, &mut warnings);
        }
        Self { map, warnings }
    }

    /// 取某个节点的交叉口。
    pub fn intersection(&self, node_id: i32) -> Option<&Intersection> {
        self.map.get(&node_id)
    }

    /// 全部交叉口（键 = 节点号，有序）。
    pub fn intersections(&self) -> &BTreeMap<i32, Intersection> {
        &self.map
    }

    /// 建表期警告（降级原因）。
    ///
    /// 到期：T-213 判定（见 `warnings` 字段注释）后删除下面这行。
    #[allow(dead_code)]
    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }

    /// **仅测试用**：把某相位在环上的 `next` 改坏，以模拟运行期数据被改。
    ///
    /// 存在的理由：`build_one` 在**建表期**就会把断裂构型降级为空相位，因此从公开接口
    /// 无法建出「有相位但环断裂」的交叉口 —— 而 D2 攻击面恰恰是**运行期**（原版这里
    /// 没有环守卫，运行期数据一旦断裂就挂死）。本方法只在 `#[cfg(test)]` 下编译，
    /// 不进生产二进制。
    #[cfg(test)]
    pub fn break_phase_chain_for_test(&mut self, node_id: i32, from_phase: i32, to_phase: i32) {
        if let Some(inter) = self.map.get_mut(&node_id) {
            if let Some(p) = inter.phases.get_mut(&from_phase) {
                p.next = to_phase;
            }
        }
    }

    /// 切相位（**整表转发**，仿 [`Self::phase_change`] 的「整表操作、不暴露
    /// `&mut Intersection`」风格）。
    ///
    /// 交叉口不存在 ⇒ [`RejectReason::NoIntersection`]；相位不存在 ⇒
    /// [`RejectReason::NoPhase`]。成功时该交叉口**立刻**换相位、时钟归到新相位起点、
    /// `now_light` 就地刷新（语义见 [`Intersection::apply_phase`]）。
    ///
    /// 为什么不在 `IntersectionTable` 上开 `pub fn intersection_mut()`：那会把内部
    /// `Intersection` 整个暴露给协议层，协议层就能绕过这两条命令的校验顺序直接改表
    /// （深模块：协议表面小、实现丰富）。
    pub fn apply_phase(&mut self, node_id: i32, phase_id: i32) -> Result<(), RejectReason> {
        let Some(inter) = self.map.get_mut(&node_id) else {
            return Err(RejectReason::NoIntersection);
        };
        inter.apply_phase(phase_id)
    }

    /// 改相位灯色串 + 重建该相位映射，**不**刷新 `now_light`（**整表转发**，
    /// 语义见 [`Intersection::apply_state`]）。
    ///
    /// 校验顺序（顺序即语义）：交叉口存在 → 相位存在 → 长度 → 字符。
    /// 与 [`Self::apply_phase`] 的生效时机差异是本票的核心：
    /// 本方法返回后**车辆看到的灯没变**，要到下一次 [`Self::phase_change`] 才变。
    pub fn apply_state(
        &mut self,
        node_id: i32,
        phase_id: i32,
        state: &str,
    ) -> Result<(), RejectReason> {
        let Some(inter) = self.map.get_mut(&node_id) else {
            return Err(RejectReason::NoIntersection);
        };
        inter.apply_state(phase_id, state)
    }

    /// 改相位时长：重走整环重建 `phase_time`/`cycle_time` + 平移周期时钟，
    /// **不**刷新灯色（**整表转发**，语义见 [`Intersection::apply_duration`]）。
    ///
    /// 校验顺序（顺序即语义）：交叉口存在 → 相位存在 → `duration > 0` → 环重走。
    /// 与另两条写入命令的差异：本命令的「交叉口不存在」串**有冒号**
    /// （`ChangeTrafficLightsState:87`），与 `setPhaseState` 同侧、与 `setCurrentPhaseId` 反侧
    /// —— 协议层各自装配，不经手本层。
    pub fn apply_duration(
        &mut self,
        node_id: i32,
        phase_id: i32,
        duration: i32,
    ) -> Result<(), DurationError> {
        let Some(inter) = self.map.get_mut(&node_id) else {
            return Err(DurationError::NoIntersection);
        };
        inter.apply_duration(phase_id, duration)
    }

    /// 查某个连接器**此刻**的灯色。
    ///
    /// 只有 [`ConnKind::Connection`] 参与信号判定（`RoadRdConnector` 走 `RdConnection`，
    /// 原版 `VehicleDto:302` / `:419` 对这类连接器一律跳过）。
    /// 节点不在表内、相位为空、灯位号 `<= 0`、该灯位没有映射 ⇒ 一律 [`None`]
    /// ——「查不到」与「绿灯」是两件事，`None` 表示**不门控**，绝不按红灯处理。
    pub fn light_of(&self, conn: &Connector) -> Option<Light> {
        if conn.kind != ConnKind::Connection || conn.link_index <= 0 {
            return None;
        }
        let inter = self.map.get(&conn.node_id)?;
        inter.light_at(conn.link_index)
    }

    /// 某灯位**此刻的剩余绿灯时间**（秒）；[`None`] = 该节点不在表内。
    ///
    /// **`None` 的语义与 [`Self::light_of`] 同风格：不门控，绝不按红灯处理。**
    /// 实现即 `self.map.get(&node_id)?` + [`Intersection::remaining_green_time`]，
    /// 与仿真内核原先的 `intersection(node_id)?` 短路**逐案等价**：节点不存在 ⇒ 内核拿到
    /// `None` ⇒ 不设停线（而不是「剩余 0 秒 ⇒ 立刻停」）。
    ///
    /// 节点在表内但无相位配时（无 `<signalTiming>`）⇒ `Some(0)`（与旧实现「缺键按 0」一致）；
    /// 这类节点的灯色查询本身返回 [`None`]，内核走不到本方法。
    pub fn remaining_green_time(&self, node_id: i32, link_index: i32) -> Option<i32> {
        let inter = self.map.get(&node_id)?;
        Some(inter.remaining_green_time(link_index))
    }

    /// 推进整张表的相位时钟**一步**（原版 `IntesectionControl.phaseChange`，每满 1 仿真秒调一次）。
    ///
    /// 这是 spec §4「S2 纯逻辑 seam」的一员：只改本模块内部的 `Intersection` 状态，
    /// 不碰车辆、不碰 RNG、不进任何排序键 ⇒ 调用与否都不影响默认轨迹的其它字段。
    ///
    /// 逐交叉口复刻原版四条语句的**顺序**（顺序即语义，见
    /// `IntesectionControl.phaseChange` 源码）：
    ///
    /// 1. `phase_time` 空 ⇒ 跳过该交叉口（无配时 = 无信号，绝不推进）；
    /// 2. **先判等**：`phase_time[now_phase] == now_cycle_time` ⇒ `now_phase = now_to_next[now_phase]`
    ///    （相等即「本相位恰好走完」，故翻转比 `duration` 晚一次 tick —— 这是原版固有一拍偏移，
    ///    在线实测 `duration=20` 的翻转落在 t=21.0 s，见 `.scratch/m2-signals/evidence/probe-signals2.json`）；
    /// 3. 刷新 `now_light`（= `phase_light[now_phase]`，对应原版 `connectionSignalChange`）；
    /// 4. **再自增**：`cycle_time <= now_cycle_time` ⇒ 归 **1**（不是 0），否则 `+= 1`。
    ///
    /// 降级路径一律不 panic：`now_phase` 不在 `phase_time` 里 ⇒ 只自增不翻转；
    /// `now_to_next` 缺键或指向不存在的相位 ⇒ 保持原相位。
    pub fn phase_change(&mut self) {
        for inter in self.map.values_mut() {
            if inter.phase_time.is_empty() {
                continue;
            }
            let now_cycle_time = inter.now_cycle_time;
            let now_phase = inter.now_phase;
            // ② 先判等再换相位（相等 = 当前相位恰好走完）
            if inter.phase_time.get(&now_phase).copied() == Some(now_cycle_time) {
                if let Some(&next) = inter.now_to_next.get(&now_phase) {
                    if inter.phases.contains_key(&next) {
                        inter.now_phase = next;
                    }
                }
            }
            // ③ 刷新当前相位下的灯色映射
            inter.now_light = inter
                .phase_light
                .get(&inter.now_phase)
                .cloned()
                .unwrap_or_default();
            // ④ 再自增；环尾归 1（原版 `setNowCycleTime(1)`，不是 0）
            if inter.cycle_time <= now_cycle_time {
                inter.now_cycle_time = 1;
            } else {
                inter.now_cycle_time = now_cycle_time.saturating_add(1);
            }
        }
    }
}

/// 单个字符 → 灯色。未知字符返回 [`None`]（该灯位视为无映射，不猜颜色）。
fn light_of_char(ch: char) -> Option<Light> {
    match ch {
        'R' => Some(Light::Red),
        'Y' => Some(Light::Yellow),
        'G' => Some(Light::Green),
        _ => None,
    }
}

/// 相位环走查的失败原因（**两侧语义差异的唯一显式载体**，TD-43）。
///
/// 合并前有两份走查实现：建表期（[`build_one`]）用「已访问集合」区分三种降级原因并给三条
/// 不同警告；运行期（改时长时的整环重算）只靠步数上限，一律收敛为单一拒因。
/// 合并后走查只有 [`ring_order`] 一份，差异**全部落在本枚举的四个变体上**：
///
/// | 变体 | 建表期出口 | 运行期出口 |
/// |---|---|---|
/// | [`Self::Empty`] | 静默返回（不降级、不告警） | `BrokenChain`（协议面不可达，语义诚实） |
/// | [`Self::MissingNext`] | `degrade()` + 警告（含「下一个相位编号不存在」） | `BrokenChain` |
/// | [`Self::EarlyClosure`] | `degrade()` + 警告（含「提前闭合」） | `BrokenChain` |
/// | [`Self::Partial`] | `degrade()` + 警告（含「只覆盖」） | `BrokenChain` |
///
/// 两侧都用**穷尽** `match` 消费它（不写 `_ =>` 兜底）：新增变体时两处都编译失败，
/// 逼着作者显式决定它走哪个出口 —— 这正是「一份实现 + 两张错误映射表」要买到的东西。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RingBreak {
    /// 相位表为空（该节点没有任何 `<signalTiming>`）。
    Empty,
    /// `from` 这个相位的 `next` 指向了不存在的相位号。
    ///
    /// `from` = **那个 `next` 缺失的相位号**（建表期警告里写的 `order.last()`），
    /// 不是它指向的不存在目标号。
    MissingNext { from: i32 },
    /// 环回到起点以外的某个已访问相位（= 环有分支 / 走不回起点）。
    ///
    /// `at` = 首个被重复访问的相位号（合并前建表期警告里的 `cur`）。
    EarlyClosure { at: i32 },
    /// 环闭合了，但只覆盖 `covered` / `total` 个相位（其余相位不在环上）。
    Partial { covered: usize, total: usize },
}

/// 相位环走查的**唯一**实现：从 `min(phases)` 起沿 [`Phase::next`] 走回起点，
/// 返回环上相位号的顺序；时间重建交给 [`ring_times`]。
///
/// 建表期（[`build_one`]）与运行期（[`Intersection::apply_duration`] 的整环重算）
/// **共用这一个循环**，两侧语义差异由 [`RingBreak`] 显式承载。
///
/// # 步数上限是唯一的「非闭合终止」条件（**不要换成「已访问集合」**）
///
/// 合法环恰好 `phases.len()` 步闭合，上限取 `phases.len() + 1`，超出即断链/原地打转。
/// 这份口径与合并前的运行期实现**逐字一致**，是「自环不挂死」的唯一守卫：
/// `1→2→2→2…` 这种构型每一步 `phases.get` 都成功、`cur` 也永不等于起点，
/// **只有**步数上限能停住它（既有测试 `apply_duration_hangs_without_step_guard` 锁的就是这条）。
///
/// 因此下面的 `seen` 集合**只做归类**（`EarlyClosure` 的 `at` 取首个被重复访问的相位号），
/// **不参与循环终止**：若改成「集合一命中就退出」，`1→2→2` 会由集合提前决定结局，
/// 判定路径与原实现不同（票面高不确定点 #4 明令禁止）。
fn ring_order(phases: &BTreeMap<i32, Phase>) -> Result<Vec<i32>, RingBreak> {
    let Some(&first) = phases.keys().next() else {
        return Err(RingBreak::Empty);
    };
    let mut order: Vec<i32> = Vec::with_capacity(phases.len());
    let mut seen: BTreeSet<i32> = BTreeSet::new();
    let mut first_repeated: Option<i32> = None;
    let mut cur = first;
    let mut steps = 0usize;
    loop {
        // ① 步数上限（先于一切判定）：超出 = 在回不到起点的环里打转（断链 / 自环）
        if steps > phases.len() {
            // 走到这里必然已经重复访问过某个相位（相位号有限且未闭合），`at` 取首个重复者
            return Err(RingBreak::EarlyClosure { at: first_repeated.unwrap_or(cur) });
        }
        // ② 查表：`next` 指向不存在的相位。`from` = 那个 next 缺失的相位号
        let Some(phase) = phases.get(&cur) else {
            return Err(RingBreak::MissingNext { from: order.last().copied().unwrap_or(cur) });
        };
        // ③ 记录（`seen` 只归类，不做终止；`order` 在异常构型下可能含重复项，仅在 `Ok` 时使用）
        if !seen.insert(cur) && first_repeated.is_none() {
            first_repeated = Some(cur);
        }
        order.push(cur);
        steps += 1;
        cur = phase.next;
        // ④ 环闭合：再检查覆盖度（只走回一部分相位 ⇒ 其余相位不在环上）
        if cur == first {
            if order.len() != phases.len() {
                return Err(RingBreak::Partial { covered: order.len(), total: phases.len() });
            }
            return Ok(order);
        }
    }
}

/// 由走环顺序重建 `(phase_time, cycle_time)`：边沿环累计秒，边写每个相位的累计末时刻。
///
/// 与合并前两份实现的累计式**逐字同构**：`acc = acc.saturating_add(duration.max(0))`
/// （饱和 = 防溢出守卫，`max(0)` = 负时长降级，两者都是既有行为，不是本票引入）。
///
/// `order` 必须来自 [`ring_order`] 的 `Ok`（其中每个相位号都能在 `phases` 里查到）。
fn ring_times(
    phases: &BTreeMap<i32, Phase>,
    order: &[i32],
) -> (BTreeMap<i32, i32>, i32) {
    let mut phase_time: BTreeMap<i32, i32> = BTreeMap::new();
    let mut acc = 0i32;
    for &no in order {
        let phase = &phases[&no];
        acc = acc.saturating_add(phase.duration.max(0));
        phase_time.insert(no, acc);
    }
    (phase_time, acc)
}

/// 建一个节点的交叉口构型。配置非法时清空该交叉口并记警告，**不 panic、不死循环**。
fn build_one(
    inter: &mut Intersection,
    phases: &[&SignalPhase],
    net: &Network,
    warnings: &mut Vec<String>,
) {
    let node_id = inter.id;

    // phases 表：键 = XML `phaseNo`（R4：键必须等于 Phase.no，不按下标）
    let mut table: BTreeMap<i32, Phase> = BTreeMap::new();
    let mut offset: Option<i32> = None;
    for p in phases {
        if table.contains_key(&p.phase_no) {
            warnings.push(format!("路口 {node_id} 的相位 {0} 重复定义，已忽略后者", p.phase_no));
            continue;
        }
        // 同一节点的 offset 取首条；不一致时只是警告（本批不做对齐，字段仅存）
        match offset {
            None => offset = Some(p.offset),
            Some(o) if o != p.offset => warnings.push(format!(
                "路口 {node_id} 的相位 offset 不一致（{o} vs {}），取首条",
                p.offset
            )),
            Some(_) => {}
        }
        table.insert(
            p.phase_no,
            Phase {
                no: p.phase_no,
                name: p.phase_name.clone(),
                state: p.phase_state.clone(),
                next: p.next_phase,
                duration: p.duration,
            },
        );
    }
    let offset = offset.unwrap_or(0);
    if offset != 0 {
        // 本批明确不做 offset 对齐（共识 §2）；只警告，时钟仍从 min(phases) 起
        warnings.push(format!("路口 {node_id} 的 offset = {offset}，本实现不做相位对齐（按 0 处理）"));
    }

    // 走环：从 min(phases) 起沿 next 走回起点，边算累计秒边记相位环。
    //
    // **TD-43**：环走查只有 [`ring_order`] 一份实现（建表期/运行期共用），两侧语义差异由
    // [`RingBreak`] 的四个变体显式承载。三条警告模板**逐字取自合并前的实现**（既有测试断言
    // 其子串、`PROJECT_REFERENCE` §4 #23 依赖其语义），任何一条都不许改写。
    let order = match ring_order(&table) {
        Ok(order) => order,
        // 空相位表：静默返回（不降级、不告警），保留默认空交叉口
        Err(RingBreak::Empty) => return,
        // next 指向不存在的相位：原版加载期直接报错，我们降级
        Err(RingBreak::MissingNext { from }) => {
            warnings.push(format!(
                "路口 {node_id} 的相位配置错误，相位 {} 的下一个相位编号不存在",
                from
            ));
            return degrade(inter);
        }
        // 回到起点 = 闭环；回到半路的其它相位 = 环有分支，按孤环处理。
        // 绑定名沿用 `cur`：警告模板里的 `{cur}` 必须逐字不变。
        Err(RingBreak::EarlyClosure { at: cur }) => {
            warnings.push(format!("路口 {node_id} 的相位配置错误：相位环在 {cur} 处提前闭合"));
            return degrade(inter);
        }
        // 只走回了一部分相位（其余相位不在环上）
        Err(RingBreak::Partial { covered, total }) => {
            warnings.push(format!(
                "路口 {node_id} 的相位配置错误：相位环只覆盖 {} / {} 个相位",
                covered,
                total
            ));
            return degrade(inter);
        }
    };

    // 走环成功 ⇒ table 非空，`order[0]` 就是起点 min(phases)
    let first = order[0];

    // phaseTime / nowToNext：累计末时刻
    let (phase_time, cycle_time) = ring_times(&table, &order);
    let now_to_next: BTreeMap<i32, i32> =
        order.iter().map(|&no| (no, table[&no].next)).collect();

    // phaseConnLight：state 逐字符按 1 基 linkIndex 对齐。
    // 只为本节点上游（kind == Connection）且灯位号为正的连接器建映射。
    let link_indices: BTreeSet<i32> = net.connectors.iter()
        .filter(|c| c.node_id == node_id && c.kind == ConnKind::Connection && c.link_index > 0)
        .map(|c| c.link_index)
        .collect();

    let mut phase_light: BTreeMap<i32, BTreeMap<i32, Light>> = BTreeMap::new();
    let mut short: BTreeMap<usize, usize> = BTreeMap::new(); // state 长度 → 越界灯位数
    let mut unknown: BTreeSet<char> = BTreeSet::new(); // 无法识别的灯色字符
    for (&no, phase) in &table {
        let chars: Vec<char> = phase.state.chars().collect();
        let mut lights = BTreeMap::new();
        for &link_index in &link_indices {
            let pos = (link_index - 1) as usize;
            match chars.get(pos) {
                None => { *short.entry(chars.len()).or_insert(0) += 1; }
                Some(&ch) => match light_of_char(ch) {
                    Some(light) => { lights.insert(link_index, light); }
                    // 有字符但认不出（如小写 'g'）：按「无映射」处理并留警告，
                    // 否则它与「该灯位根本没有映射」在数据上不可区分。
                    None => { unknown.insert(ch); }
                },
            }
        }
        phase_light.insert(no, lights);
    }
    if !unknown.is_empty() {
        warnings.push(format!(
            "路口 {node_id} 的相位状态含无法识别的灯色字符：{:?}",
            unknown.iter().collect::<Vec<_>>()
        ));
    }
    if !short.is_empty() {
        for (len, count) in short {
            warnings.push(format!(
                "路口 {node_id} 的状态字符串长度与连接器编号不匹配：状态长度 {len}，{count} 个灯位号越界"
            ));
        }
    }

    let now_light = phase_light.get(&first).cloned().unwrap_or_default();
    inter.phases = table;
    inter.phase_time = phase_time;
    inter.now_to_next = now_to_next;
    inter.phase_light = phase_light;
    inter.now_light = now_light;
    inter.cycle_time = cycle_time;
    inter.now_phase = first;
    inter.now_cycle_time = 0;
    inter.offset = offset;
    // 写入侧（`apply_state`）重建映射时遍历的灯位全集，= 原版 `connectionHashMap.keySet()`。
    inter.link_indices = link_indices;
}

/// 降级：清空该交叉口（空相位 ⇒ 无灯 ⇒ 门控惰性），保留 id 以便读面回答「存在但无相位」。
fn degrade(inter: &mut Intersection) {
    let id = inter.id;
    *inter = Intersection { id, ..Default::default() };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::ConnKind;

    fn phase(node_id: i32, no: i32, state: &str, next: i32, duration: i32, offset: i32) -> SignalPhase {
        SignalPhase {
            node_id,
            phase_no: no,
            phase_name: "东西".to_string(),
            phase_state: state.to_string(),
            next_phase: next,
            duration,
            offset,
        }
    }

    fn conn(node_id: i32, link_index: i32, kind: ConnKind) -> Connector {
        Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id,
            speed: 30.0,
            length: 20.0,
            link_index,
            kind,
        }
    }

    /// 空路网 + 指定节点号（`tl` 保持 0：节点集合与 `tl` 无关）。
    fn net_with_nodes(ids: &[i32]) -> Network {
        let mut net = Network::default();
        for &num in ids {
            net.nodes.insert(num, crate::network::Node { num, tl: 0, node_type: "priority".into() });
        }
        net
    }

    /// 本路网节点 1/2 的配时事实（T-201 已用真实 XML 逐字锁住；此处用其解析结果作输入）。
    fn real_network() -> Network {
        let mut net = net_with_nodes(&[1, 2]);
        net.signal_phases = vec![
            phase(1, 1, "GGG", 2, 20, 0),
            phase(1, 2, "GGG", 1, 20, 0),
            phase(2, 1, "GGG", 2, 20, 0),
            phase(2, 2, "GGG", 1, 20, 0),
        ];
        // 6 条 <connector>（(nodeId, linkIndex) 逐条取自 XML）+ 3 条 2→3 的 <rdConnector>
        net.connectors = vec![
            conn(2, 1, ConnKind::Connection),
            conn(2, 2, ConnKind::Connection),
            conn(2, 3, ConnKind::Connection),
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
            conn(2, 1, ConnKind::RdConnector),
            conn(2, 2, ConnKind::RdConnector),
            conn(2, 3, ConnKind::RdConnector),
        ];
        net
    }

    // ---------------- 构型（共识 §4.1） ----------------

    /// 本路网建表后每个交叉口的完整构型：相位键、环总时长、累计时刻、相位环、初始时钟。
    #[test]
    fn build_intersection_from_real_network() {
        let table = IntersectionTable::build(&real_network());

        let ids: Vec<i32> = table.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2], "节点集合 = 全部 num>0 的 <node>");
        assert!(table.warnings().is_empty(), "本路网配置合法，不该有警告：{:?}", table.warnings());

        for id in [1, 2] {
            let inter = table.intersection(id).expect("交叉口应存在");
            let keys: Vec<i32> = inter.phases.keys().copied().collect();
            assert_eq!(keys, vec![1, 2], "节点 {id} 的 phases 键");
            assert_eq!(inter.cycle_time, 40, "节点 {id} 环总时长 = 20 + 20");
            assert_eq!(
                inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                vec![(1, 20), (2, 40)],
                "节点 {id} 的 phaseTime（累计末时刻）"
            );
            assert_eq!(
                inter.now_to_next.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                vec![(1, 2), (2, 1)],
                "节点 {id} 的相位环"
            );
            assert_eq!(inter.now_phase, 1, "offset=0 ⇒ nowPhase = min(phases)");
            assert_eq!(inter.now_cycle_time, 0);
            assert_eq!(inter.offset, 0);
        }
    }

    /// 默认路网六个连接器恒绿；`RdConnector` 与不存在的灯位一律 `None`。
    ///
    /// 这条同时是「G1 为什么不变」的判据：`None` ⇒ 不门控。
    #[test]
    fn all_six_connectors_are_green_on_default_network() {
        let net = real_network();
        let table = IntersectionTable::build(&net);

        let connections: Vec<&Connector> =
            net.connectors.iter().filter(|c| c.kind == ConnKind::Connection).collect();
        assert_eq!(connections.len(), 6);
        for c in connections {
            assert_eq!(
                table.light_of(c),
                Some(Light::Green),
                "连接器 (node {}, link {}) 在 GGG 相位下应恒绿",
                c.node_id, c.link_index
            );
        }

        for c in net.connectors.iter().filter(|c| c.kind == ConnKind::RdConnector) {
            assert_eq!(table.light_of(c), None, "RdConnector 不参与信号判定");
        }
        assert_eq!(table.light_of(&conn(3, 1, ConnKind::Connection)), None, "不存在的节点");
        assert_eq!(table.light_of(&conn(1, 9, ConnKind::Connection)), None, "不存在的灯位号");
        assert_eq!(table.light_of(&conn(1, 0, ConnKind::Connection)), None, "灯位号 0 = 无灯位");
        assert_eq!(table.light_of(&conn(1, -2, ConnKind::Connection)), None, "负灯位号");
    }

    /// 语义读面的顺序与限定契约（TD-217 / 批次 143）：相位按相位号升序、灯位按灯位号升序，
    /// `phase_lights(no)` 只给该相位自己的灯映射（无该相位 ⇒ 空迭代）。
    ///
    /// 可失败性：`phases_in_order` 改成逆序 / `now_lights`/`phase_lights` 逆序 / `now_lights`
    /// 取错相位 / `phase_deadlines` 的秒数改错 / `light_at` 对未知灯位返回 `Some` 都会红。
    #[test]
    fn semantic_readers_keep_phase_and_link_order() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![
            phase(1, 2, "GG", 1, 30, 0),
            phase(1, 1, "RG", 2, 20, 0),
        ];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口 1");

        assert!(inter.has_phases());
        assert_eq!(
            inter.phases_in_order().map(|p| p.no).collect::<Vec<_>>(),
            vec![1, 2],
            "相位按相位号升序"
        );
        assert_eq!(inter.phase(1).map(|p| p.duration), Some(20));
        assert_eq!(inter.phase(2).map(|p| p.duration), Some(30));
        assert_eq!(inter.phase(3), None, "不存在的相位号 ⇒ None");

        // 相位 1 = "RG"（1→红、2→绿），相位 2 = "GG"（全绿）
        assert_eq!(
            inter.phase_lights(1).collect::<Vec<_>>(),
            vec![(1, Light::Red), (2, Light::Green)]
        );
        assert_eq!(
            inter.phase_lights(2).collect::<Vec<_>>(),
            vec![(1, Light::Green), (2, Light::Green)]
        );
        assert_eq!(inter.phase_lights(9).count(), 0, "不存在的相位 ⇒ 空迭代");

        assert_eq!(inter.phase_deadlines().collect::<Vec<_>>(), vec![(1, 20), (2, 50)]);
        // 当前相位 = min(phases) = 1 ⇒ now_lights 是相位 1 的灯映射
        assert_eq!(
            inter.now_lights().collect::<Vec<_>>(),
            vec![(1, Light::Red), (2, Light::Green)]
        );
        assert_eq!(inter.light_at(1), Some(Light::Red));
        assert_eq!(inter.light_at(2), Some(Light::Green));
        assert_eq!(inter.light_at(9), None, "不存在的灯位 ⇒ None");
    }

    /// `phaseState` 逐字符按 **1 基** `linkIndex` 对齐：`"RGY"` ⇒ 1=红、2=绿、3=黄。
    ///
    /// 期望值直接取自字符串字面量的字符位置，不重算实现表达式。
    #[test]
    fn state_chars_map_by_one_based_link_index() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "RGY", 1, 30, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        let got: Vec<(i32, Light)> =
            inter.phase_light[&1].iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(got, vec![(1, Light::Red), (2, Light::Green), (3, Light::Yellow)]);
        // 单相位自环：now_light == phase_light[now_phase]
        assert_eq!(inter.now_light, inter.phase_light[&1]);
    }

    // ---------------- 剩余绿灯时间（TD-44 / T-724） ----------------

    /// 剩余绿灯时间 = **本相位累计末时刻 − 周期内秒数**；下一相位对同一灯位**不是绿**
    /// 时不叠加。
    ///
    /// 期望值**手算**（不重算实现表达式）：两相位 `duration = 20 / 25` ⇒ 相位 1 的累计末
    /// 时刻 = **20**；推进 7 次整秒 tick 后周期内秒数 = **7** ⇒ 剩余 = 20 − 7 = **13**。
    /// 相位 2 的灯串是 `RRR` ⇒ 下一相位对灯位 1 不是绿 ⇒ 不叠加它的 25。
    #[test]
    fn remaining_green_time_equals_phase_time_minus_clock() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "RRR", 1, 25, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let mut table = IntersectionTable::build(&net);

        // 起拍：时钟 0 ⇒ 剩余 = 20 − 0
        assert_eq!(table.remaining_green_time(1, 1), Some(20), "前置：累计末时刻 20 − 时钟 0");
        for _ in 0..7 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (1, 7), "前置：7 次 tick 仍在相位 1");
        }

        assert_eq!(
            table.remaining_green_time(1, 1),
            Some(13),
            "手算：累计末时刻 20 − 周期内秒数 7 = 13（下一相位 RRR ⇒ 不叠加 25）"
        );
        // 实例方法与表级方法必须同值（表级只是转发 + 节点存在性判定）
        assert_eq!(
            table.intersection(1).expect("交叉口").remaining_green_time(1),
            13,
            "实例方法：20 − 7 = 13"
        );
    }

    /// 下一相位对**同一灯位**是绿 ⇒ 叠加其 `duration`；不是绿 ⇒ 不叠加。
    ///
    /// 期望值**手算**：相位 1 的累计末时刻 = 20、时钟 = 0；相位 2 的 `duration` = 25。
    /// 全绿构型 ⇒ 20 − 0 + 25 = **45**；相位 2 对灯位 1 红 ⇒ 仍 **20**。
    /// 逐灯位差异用相位 2 = `"RRG"` 验证：灯位 3 叠加（45）、灯位 1 不叠加（20）。
    #[test]
    fn remaining_green_time_adds_next_phase_when_next_green() {
        // ① 两相位全绿：叠加下一相位时长
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "GGG", 1, 25, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);
        assert_eq!(table.remaining_green_time(1, 1), Some(45), "手算：20 − 0 + 25 = 45");

        // ② 下一相位对灯位 1 是红：不叠加
        let mut net_red = net_with_nodes(&[1]);
        net_red.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "RRR", 1, 25, 0)];
        net_red.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table_red = IntersectionTable::build(&net_red);
        assert_eq!(table_red.remaining_green_time(1, 1), Some(20), "下一相位红 ⇒ 不叠加");

        // ③ 逐灯位：相位 2 = "RRG" ⇒ 灯位 1/2 不叠加（20），灯位 3 叠加（45）
        let mut net_mixed = net_with_nodes(&[1]);
        net_mixed.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "RRG", 1, 25, 0)];
        net_mixed.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table_mixed = IntersectionTable::build(&net_mixed);
        assert_eq!(table_mixed.remaining_green_time(1, 1), Some(20), "灯位 1：下一相位红 ⇒ 20");
        assert_eq!(table_mixed.remaining_green_time(1, 3), Some(45), "灯位 3：下一相位绿 ⇒ 20 + 25");
        assert_eq!(table_mixed.remaining_green_time(1, 9), Some(20), "无映射灯位 ⇒ 视为不绿 ⇒ 不叠加");
    }

    /// `i32::MAX` 构型：饱和算术把剩余时间钉在极大值 —— 不 panic、不回绕成负数，
    /// 且仍 **≥ 内核的 3 s 前瞻阈值**（内核只在 `remaining < 3` 时才设停线）。
    ///
    /// 构型：相位 1 时长 `i32::MAX`、相位 2 = 20，两相位全绿 ⇒ 走 `+= duration` 的加法分支
    /// （这正是 T-209 修复轮 1 的攻击面）。累计末时刻饱和成 `i32::MAX`，再加 20 仍饱和。
    #[test]
    fn remaining_green_time_saturates_on_huge_duration() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![
            phase(1, 1, "GGG", 2, i32::MAX, 0),
            phase(1, 2, "GGG", 1, 20, 0),
        ];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);

        let remaining = table.remaining_green_time(1, 1).expect("节点 1 在表内");
        assert!(
            remaining >= 3,
            "极大时长 ⇒ 剩余远大于内核 3 s 前瞻阈值，不得为负（实得 {remaining}）"
        );
        assert_eq!(remaining, i32::MAX, "饱和加法钉在 i32::MAX，不得回绕成负数");
    }

    /// 未知节点 ⇒ [`None`]：**不是** `Some(0)`（`Some(0)` 会被内核读成「剩余 0 秒 ⇒ 立刻停」）。
    ///
    /// 与 [`IntersectionTable::light_of`] 的 `None` 口径同源：查不到 = 不门控，绝不按红灯。
    #[test]
    fn remaining_green_time_none_for_unknown_node() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "RRR", 1, 20, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);

        assert_eq!(table.remaining_green_time(1, 1), Some(20), "前置：已知节点有值");
        assert_eq!(table.remaining_green_time(2, 1), None, "节点不在表内 ⇒ None（不门控）");
        assert_eq!(table.remaining_green_time(99, 1), None, "完全不存在的节点 ⇒ None");
    }

    // ---------------- 降级（不 panic） ----------------

    /// `state` 短于灯位号：超出的灯位号**无映射**（`None` ⇒ 不门控），并留警告。
    ///
    /// 断言只看「该连接器无灯」+ 警告含关键短语，不重算实现的消息格式。
    #[test]
    fn state_shorter_than_link_index_degrades_with_warning() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "RR", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);

        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Red));
        assert_eq!(table.light_of(&conn(1, 3, ConnKind::Connection)), None, "越界灯位号无映射");
        assert!(
            table.warnings().iter().any(|w| w.contains("状态字符串长度与连接器编号不匹配")),
            "应有长度不匹配警告：{:?}",
            table.warnings()
        );
    }

    /// 相位环断裂（`next` 指向不存在的相位）：该节点降级为空相位，`build` 正常返回。
    #[test]
    fn broken_phase_chain_degrades_without_panic() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 99, 20, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);

        let inter = table.intersection(1).expect("降级后节点仍在表内");
        assert!(inter.phases.is_empty(), "降级为空相位");
        assert_eq!(inter.cycle_time, 0);
        assert!(inter.now_light.is_empty());
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None);
        assert!(!table.warnings().is_empty(), "降级必须留警告");
        assert!(
            table.warnings().iter().any(|w| w.contains("相位配置错误")),
            "警告应指明相位配置错误：{:?}",
            table.warnings()
        );
    }

    /// 自环缺失（`next` 指回自己以外、走不回起点）：同样降级，不死循环。
    #[test]
    fn open_phase_ring_without_return_degrades_without_hang() {
        let mut net = net_with_nodes(&[1]);
        // 1 → 2 → 2（2 指回自己之前先指向不存在的 2 的另一环）：1→2，2→1 才是闭合环；
        // 这里故意让 2 指向 1 的缺失兄弟 3，环走不回起点。
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "GGG", 3, 20, 0)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");
        assert!(inter.phases.is_empty(), "走不回起点 ⇒ 降级：{:?}", inter.phases);
        assert!(!table.warnings().is_empty());
    }

    /// R4：`phases` 的键**必须**是 XML `phaseNo`，不是数组下标 / 遍历序 / 1 基计数器。
    ///
    /// 本实现直接用 `phase_no` 作键，故「键 ≠ phase_no」在结构上不可达；
    /// 能证伪的是**三类错误取键法**，各用一个必然分叉的输入打：
    /// - 下标法：相位号 `{3, 7}` ⇒ 下标法会得 `{0, 1}`；
    /// - 1 基计数器：相位号从 2 起 ⇒ 计数器会得 `{1, 2}`；
    /// - 遍历序：第二条的 `phase_no` 更小 ⇒ 排序/未排序都能看出来。
    #[test]
    fn phase_key_must_equal_phase_no() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 3, "GGG", 7, 20, 0), phase(1, 7, "GGG", 3, 25, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection), conn(1, 2, ConnKind::Connection),
                              conn(1, 3, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        let keys: Vec<i32> = inter.phases.keys().copied().collect();
        assert_eq!(keys, vec![3, 7], "键 = XML phaseNo，不是数组下标");
        // R4 的核心不变式：键与 Phase.no 一一相等（任何取键法出错都会在这里断）
        for (k, p) in &inter.phases {
            assert_eq!(*k, p.no, "键必须等于 Phase.no（R4）");
        }
        assert_eq!(
            inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
            vec![(3, 20), (7, 45)],
            "phaseTime 同样按 phaseNo 归属，累计 20 → 45"
        );
        assert_eq!(inter.cycle_time, 45);
        assert_eq!(inter.now_phase, 3, "起点 = min(phases) = 3");
        // `now_to_next` / `phase_light` 的键同样必须是 phaseNo（否则相位环/灯映射错位）
        assert_eq!(inter.now_to_next.keys().copied().collect::<Vec<_>>(), vec![3, 7]);
        assert_eq!(inter.phase_light.keys().copied().collect::<Vec<_>>(), vec![3, 7]);

        // 第二例：相位号从 2 起（1 基计数器 / 「缺相位 1 就补 1」两类实现都会在此露馅）
        let mut net2 = net_with_nodes(&[1]);
        net2.signal_phases = vec![phase(1, 2, "GGG", 5, 15, 0), phase(1, 5, "GGG", 2, 10, 0)];
        net2.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table2 = IntersectionTable::build(&net2);
        let inter2 = table2.intersection(1).expect("交叉口");
        assert_eq!(inter2.phases.keys().copied().collect::<Vec<_>>(), vec![2, 5]);
        assert_eq!(inter2.now_phase, 2, "min(phases) = 2，不是 1");
        assert_eq!(inter2.cycle_time, 25);
    }

    /// `offset != 0`：字段存住、留警告、仍从 `min(phases)` 起步（本批不做相位对齐）。
    #[test]
    fn nonzero_offset_is_stored_with_warning_and_not_aligned() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 5), phase(1, 2, "GGG", 1, 20, 5)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let table = IntersectionTable::build(&net);
        let inter = table.intersection(1).expect("交叉口");

        assert_eq!(inter.offset, 5, "offset 字段必须存住");
        assert_eq!(inter.now_phase, 1, "未对齐：仍取 min(phases)");
        assert_eq!(inter.now_cycle_time, 0, "未对齐：时钟从 0 起");
        assert!(
            table.warnings().iter().any(|w| w.contains("offset")),
            "非 0 offset 应留警告：{:?}",
            table.warnings()
        );
    }

    /// 无 `<signalTiming>` 的节点：在表内但空相位 ⇒ 该节点所有连接器都不门控。
    #[test]
    fn node_without_timings_has_empty_phases_and_no_lights() {
        let mut net = net_with_nodes(&[1, 2]);
        net.signal_phases = vec![phase(1, 1, "GGG", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(2, 1, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green));
        assert_eq!(table.light_of(&conn(2, 1, ConnKind::Connection)), None, "无配时 ⇒ 无灯");
        assert!(table.intersection(2).expect("节点 2").phases.is_empty());
    }

    /// 非 `R`/`Y`/`G` 的灯色字符（大小写/脏数据）：该灯位无映射 `None` + 留警告，
    /// 不与「该灯位根本没映射」混为一谈。
    #[test]
    fn unrecognized_state_char_is_none_with_warning() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "g?G", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let table = IntersectionTable::build(&net);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None, "小写 g 不是绿灯");
        assert_eq!(table.light_of(&conn(1, 2, ConnKind::Connection)), None, "? 不是灯色");
        assert_eq!(table.light_of(&conn(1, 3, ConnKind::Connection)), Some(Light::Green));
        assert!(
            table.warnings().iter().any(|w| w.contains("无法识别的灯色字符")),
            "应留无法识别字符的警告：{:?}",
            table.warnings()
        );
    }

    // ---------------- 时钟推进 `phase_change`（S2 纯逻辑 seam） ----------------
    //
    // 期望值来自 `IntesectionControl.phaseChange` 的源码顺序（先判等 → 刷灯 → 再自增），
    // 手算写在注释里；在线实测对照见 `.scratch/m2-signals/evidence/probe-signals2.json`。

    /// `phase_change` 按源码顺序推进一拍：`duration=20` ⇒ 第 21 拍才换相位。
    ///
    /// 手算：拍 1..20 判 `20 == now_cycle_time`（0..19）恒否 ⇒ now_cycle_time 递增到 20；
    /// 拍 21 判 `20 == 20` 成立 ⇒ now_phase 1→2，之后 now_cycle_time 变 21。
    #[test]
    fn phase_change_flips_on_the_tick_that_reaches_phase_time() {
        let net = real_network();
        let mut table = IntersectionTable::build(&net);
        for tick in 1..=20 {
            table.phase_change();
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_phase, 1, "第 {tick} 拍不得翻转");
            assert_eq!(inter.now_cycle_time, tick, "第 {tick} 拍的 nowCycleTime");
        }
        table.phase_change();
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.now_phase, 2, "第 21 拍翻转");
        assert_eq!(inter.now_cycle_time, 21);
    }

    /// 换相位后 `now_light` 随之刷新（原版 `connectionSignalChange`）：相位 2 为 `RRR` 时，
    /// 三个连接器的灯必须由全绿变全红。
    ///
    /// 期望值取自输入串字面量 `"RRR"` 的三个字符，不重算实现表达式。
    #[test]
    fn phase_change_refreshes_now_light_from_the_new_phase() {
        let mut net = real_network();
        net.signal_phases[1].phase_state = "RRR".to_string(); // 节点 1 的相位 2
        let mut table = IntersectionTable::build(&net);
        for _ in 0..20 {
            table.phase_change();
        }
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green),
                   "相位 1 尚未走完 ⇒ 仍绿");
        table.phase_change();
        for link in 1..=3 {
            assert_eq!(table.light_of(&conn(1, link, ConnKind::Connection)), Some(Light::Red),
                       "相位 2 的 state 是 RRR ⇒ 灯位 {link} 变红");
        }
        // 未被本节点覆盖的灯位号仍无映射（不误判为红/绿）
        assert_eq!(table.light_of(&conn(1, 9, ConnKind::Connection)), None);
    }

    /// 环回点：`now_cycle_time` 触及 `cycle_time` 后归 **1**（不是 0、不是 cycle_time+1）。
    ///
    /// 手算（cycleTime=40）：拍 21 换相位且 =21，拍 40 判 `40 == 39` 否 ⇒ =40，
    /// 拍 41 判 `40 == 40` 是 ⇒ 换回相位 1 且归 1。
    #[test]
    fn phase_change_wraps_now_cycle_time_to_one() {
        let mut table = IntersectionTable::build(&real_network());
        for _ in 0..40 {
            table.phase_change();
        }
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!((inter.now_phase, inter.now_cycle_time), (2, 40), "拍 40：环尾");
        table.phase_change();
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.now_phase, 1, "拍 41 环回起始相位");
        assert_eq!(inter.now_cycle_time, 1, "环点归 1");
    }

    /// 空相位节点（无 `<signalTiming>`）：`phase_change` 跳过它，字段一位不动、不 panic。
    ///
    /// 这是「无配时 ⇒ 无信号 ⇒ 门控惰性」的时钟侧保证；若实现漏了 `phase_time.is_empty()`
    /// 守卫，`now_cycle_time` 会一路自增（在空表上执行 `cycle_time <= 0` 分支归 1 后又增）。
    #[test]
    fn phase_change_skips_intersections_without_timings() {
        let mut net = real_network();
        net.signal_phases.retain(|p| p.node_id == 1); // 节点 2 变空相位
        let mut table = IntersectionTable::build(&net);
        for _ in 0..50 {
            table.phase_change();
        }
        let empty = table.intersection(2).expect("节点 2 在表内");
        assert!(empty.phases.is_empty());
        assert_eq!(empty.now_cycle_time, 0, "空相位节点不得被时钟推进");
        assert_eq!(empty.now_phase, 0, "空相位节点不得被换相位");
        assert!(empty.now_light.is_empty());
    }

    /// `build` 是**纯函数**：同一份 `Network` 连建两次，状态逐字段相同 —— 这正是
    /// `Simulator::reset()` 用「整表重建」而不是「逐字段复位」所依赖的性质。
    ///
    /// 先把第一张表跑出非初值（21 拍），再建第二张：若 `build` 有任何残留状态
    ///（静态可变、缓存），两次结果会分叉。
    #[test]
    fn rebuild_from_net_matches_xml_config() {
        let net = real_network();
        let mut first = IntersectionTable::build(&net);
        for _ in 0..21 {
            first.phase_change();
        }
        let a = first.intersection(1).expect("交叉口");
        assert_eq!((a.now_phase, a.now_cycle_time), (2, 21), "第一张表已离开初值");

        let second = IntersectionTable::build(&net);
        let b = second.intersection(1).expect("交叉口");
        assert_eq!((b.now_phase, b.now_cycle_time, b.cycle_time), (1, 0, 40),
                   "第二次 build 回到 XML 构型初值");
        assert_eq!(b.phase_time, a.phase_time, "累计时刻表与时钟无关");
        assert_eq!(b.phases, a.phases, "相位表与时钟无关");
    }

    // ---------------- 写入入口 `apply_phase` / `apply_state`（T-207） ----------------
    //
    // 源码依据 `ChangeTrafficLightsState.java:22-43`（setCurrentPhaseId）与 `:46-81`（setPhaseState）。
    // 两条命令的**生效时机不同**是本票的核心：
    // ① `setCurrentPhaseId` 调 `connectionSignalChange(phaseId, dto)` ⇒ 命令内立刻刷 `now_light`；
    // ② `setPhaseState` **不调** ⇒ 新灯串只在下一次 `phaseChange()` 才被车辆看到（延迟一拍）。

    /// 验收 3（内核侧，**可失败断言**）：`apply_state` 返回后 `now_light` **一位不动**；
    /// 要到下一次 `phase_change()` 才换成新灯。
    ///
    /// 这条锁的是「不顺手刷新」这件**照抄原版缺陷**的事（票面点名最易写错处 #2）：
    /// 原版 `setPhaseState:64-80` 只 `replace` 该相位的映射，**不调** `connectionSignalChange`
    /// ⇒ 车辆看到的变化被推迟到下一次 `phaseChange()`（≤1 s）。
    /// 若实现在 `apply_state` 里顺手刷了 `now_light`，本条的第一组断言即红。
    #[test]
    fn apply_state_does_not_refresh_now_light_until_next_tick() {
        let mut table = IntersectionTable::build(&real_network());
        // 前提：相位 1 当前生效，六个灯位全绿（两个节点的 state 都是 GGG）
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green));
        assert_eq!(table.intersection(1).expect("交叉口").now_phase, 1);

        assert_eq!(table.apply_state(1, 1, "RRR"), Ok(()), "长度 3 == 3、字符全合法");

        // ① 返回后 now_light **必须仍全绿**
        for link in 1..=3 {
            assert_eq!(
                table.light_of(&conn(1, link, ConnKind::Connection)),
                Some(Light::Green),
                "灯位 {link}：apply_state 不得顺手刷新 now_light（原版不调 connectionSignalChange）"
            );
        }
        // ② 但相位表里的串**立刻**变了（读面 `phaseState` 立刻可见，实测 after_setstate.phases）
        assert_eq!(table.intersection(1).expect("交叉口").phases[&1].state, "RRR");
        // ③ 新映射也已经建好（只是还没被 now_light 引用）
        let mapped: Vec<(i32, Light)> =
            table.intersection(1).expect("交叉口").phase_light[&1].iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(mapped, vec![(1, Light::Red), (2, Light::Red), (3, Light::Red)]);

        // ④ 一次整秒 tick（= 10 步 dt=0.1 的等价）后才生效。
        // 注意：此刻 now_cycle_time=0、phase_time[1]=20 ⇒ 不会翻转相位，只刷灯。
        table.phase_change();
        for link in 1..=3 {
            assert_eq!(
                table.light_of(&conn(1, link, ConnKind::Connection)),
                Some(Light::Red),
                "灯位 {link}：下一次 phase_change 后必须变红"
            );
        }
    }

    /// 验收 2（内核侧）：**长度校验先于字符校验**，且两种拒因各自可辨。
    ///
    /// 期望的拒因来自源码行序（`ChangeTrafficLightsState.java:55` 在 `:58` 之前），
    /// 串字面量取自实测 `err.state_len` / `err.state_char`。
    ///
    /// 反例构型（票面点名）：长度错**且**字符也错的输入（如 `"XX"`，长度 2 ≠ 3 且有非法字符）
    /// ⇒ 必须报**长度**。若实现先查字符，本条第一步即红。
    /// 同一断言同时否掉「先校验后拒因不分」这类实现。
    #[test]
    fn apply_state_checks_length_before_chars() {
        let mut table = IntersectionTable::build(&real_network());

        // 长度错（2 vs 3），字符本身合法
        assert_eq!(table.apply_state(1, 1, "RR"), Err(RejectReason::LengthMismatch),
                   "state=\"RR\" ⇒ 相位状态长度不匹配（实测 err.state_len）");
        // 长度对（3），字符非法
        assert_eq!(table.apply_state(1, 1, "XXX"), Err(RejectReason::BadChar),
                   "state=\"XXX\" ⇒ 相位状态包含G、R、Y以外的字符（实测 err.state_char）");
        // **反例：长度错且字符也错** ⇒ 必须先报长度（顺序断言）
        for bad in ["XX", "RRRR", "", "? ", "1000"] {
            assert_eq!(
                table.apply_state(1, 1, bad),
                Err(RejectReason::LengthMismatch),
                "{bad:?} 长度 != 3 且含非法字符 ⇒ 必须报长度（长度校验在字符校验之前）"
            );
        }
        // 长度正确但混入一个非法字符（大小写敏感：小写 g 不是绿）
        for bad in ["RRg", "GG?", "rGG", "G1G"] {
            assert_eq!(table.apply_state(1, 1, bad), Err(RejectReason::BadChar),
                       "{bad:?} 长度 3 正确 ⇒ 落到字符校验");
        }
        // 相位不存在（原版 `:51-54`）：先于长度校验
        assert_eq!(table.apply_state(1, 99, "RR"), Err(RejectReason::NoPhase),
                   "相位 99 不存在 ⇒ 先报相位（相位存在性在长度之前）");
        // 交叉口不存在（原版 `:48-50`）：先于相位校验
        assert_eq!(table.apply_state(99, 1, "GGG"), Err(RejectReason::NoIntersection));
        assert_eq!(table.apply_state(99, 99, "X"), Err(RejectReason::NoIntersection),
                   "交叉口存在性在最前");
    }

    /// **Falsify：`now_cycle_time > phase_time[now_phase]` 之后连跑大量 tick** ——
    /// 不得 panic、不得 `saturating_add` 溢出、不得越界索引。
    ///
    /// 这是本票唯一「时钟处于不该出现的值」的状态入口（由零时长相位 + 环回归产生）。
    /// 长跑 500 拍（远超 `cycle_time`）后仍要求：相位始终是表内存在的号、
    /// `now_cycle_time >= 1`（环尾归 1 的语义）、`now_light` 键集始终 ⊆ 灯位全集。
    #[test]
    fn overshot_clock_survives_many_ticks_without_panic() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 0, 0), phase(1, 2, "RRR", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let mut table = IntersectionTable::build(&net);
        // 先制造超冲状态
        for _ in 0..21 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert!(inter.now_cycle_time > inter.phase_time[&1], "前提：超冲状态");
        }
        for tick in 22..=521 {
            table.phase_change();
            let inter = table.intersection(1).expect("交叉口");
            assert!(inter.phases.contains_key(&inter.now_phase),
                    "tick {tick}：now_phase {} 必须在相位表内", inter.now_phase);
            assert!(inter.now_cycle_time >= 1,
                    "tick {tick}：now_cycle_time 必须 >= 1（环尾归 1），实得 {}", inter.now_cycle_time);
            assert!(inter.now_cycle_time <= inter.cycle_time + 1,
                    "tick {tick}：now_cycle_time 不得无限增长，实得 {}", inter.now_cycle_time);
            // now_light 的键集必须 ⊆ 本节点灯位全集（不得凭空造出灯位号）
            for k in inter.now_light.keys() {
                assert!(inter.link_indices.contains(k), "tick {tick}：灯位号 {k} 不在全集内");
            }
            // 每个灯位都能被查询到（有映射或无映射，二者都不 panic）
            for link in 1..=3 {
                let _ = table.light_of(&conn(1, link, ConnKind::Connection));
            }
        }
    }

    /// **Falsify：`link_index <= 0` / 越界灯位号 ⇒ 不被建进全集、不被索引。**
    ///
    /// 灯位号 0 与负数在 `build_one` 就被过滤（`c.link_index > 0`），因此 `apply_state`
    /// 的 `link_index <= 0` 守卫在公开接口上**不可达**（故该守卫是纯防御，等价突变测不出来 ——
    /// 见证据文件突变表 M9）。本测试锁的是**行为**：脏灯位号既不建映射也不 panic。
    #[test]
    fn nonpositive_link_index_is_never_mapped() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "RRR", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 0, ConnKind::Connection),
            conn(1, -2, ConnKind::Connection),
            conn(1, 1, ConnKind::Connection),
        ];
        let mut table = IntersectionTable::build(&net);
        assert_eq!(table.intersection(1).expect("交叉口").link_indices.iter().copied().collect::<Vec<_>>(),
                   vec![1], "灯位全集只含正灯位号");
        assert_eq!(table.apply_state(1, 1, "GGG"), Ok(()));
        let mapped: Vec<(i32, Light)> =
            table.intersection(1).expect("交叉口").phase_light[&1]
                .iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(mapped, vec![(1, Light::Green)], "只有灯位 1 被建映射");
        // 灯位 0 / 负号查询一律 None，不 panic、不越界。
        // 注意：灯位 1 此刻仍是**构建期**的红（`apply_state` 不刷 `now_light`，见
        // `apply_state_does_not_refresh_now_light_until_next_tick`）；一次 tick 后才变绿。
        assert_eq!(table.light_of(&conn(1, 0, ConnKind::Connection)), None);
        assert_eq!(table.light_of(&conn(1, -2, ConnKind::Connection)), None);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Red),
                   "新建映射尚未生效（apply_state 不刷 now_light）");
        table.phase_change();
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green),
                   "tick 后才换成新串的绿");
    }

    /// 重建灯映射必须遍历**本节点全部灯位号**（= 原版 `connectionHashMap.keySet()`），
    /// 而不是「旧映射里已有的键」。
    ///
    /// 判别构型（本票「极端突变抽查」抓出的**第二个伪测试修正**）：旧 `state` 含脏字符
    /// （`"g?G"` ⇒ 灯位 1、2 无映射，只有灯位 3 有），再写入合法 `"RRR"`：
    /// - 遍历全集（正确）：三个灯位全部映射为红；
    /// - 遍历旧键（突变）：只有灯位 3 变红，灯位 1、2 **永久**失去映射
    ///   （原版不会出这情形 —— 它在加载期就为脏字符报错；本实现选择降级，故写入侧必须
    ///   有能力把丢掉的灯位补回来，否则一次脏数据就永久关掉该连接器的门控）。
    #[test]
    fn apply_state_rebuilds_all_link_indices_not_just_old_keys() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "g?G", 1, 20, 0)];
        net.connectors = vec![
            conn(1, 1, ConnKind::Connection),
            conn(1, 2, ConnKind::Connection),
            conn(1, 3, ConnKind::Connection),
        ];
        let mut table = IntersectionTable::build(&net);
        // 前提：脏字符 ⇒ 只有灯位 3 有映射
        assert_eq!(table.intersection(1).expect("交叉口").phase_light[&1].len(), 1);
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None);
        assert_eq!(table.light_of(&conn(1, 3, ConnKind::Connection)), Some(Light::Green));

        // 写入合法串：三个灯位都必须建好映射
        assert_eq!(table.apply_state(1, 1, "RRR"), Ok(()));
        let mapped: Vec<(i32, Light)> =
            table.intersection(1).expect("交叉口").phase_light[&1]
                .iter().map(|(k, v)| (*k, *v)).collect();
        assert_eq!(
            mapped,
            vec![(1, Light::Red), (2, Light::Red), (3, Light::Red)],
            "必须按**全部**灯位号重建（按旧键重建会永久丢掉灯位 1、2）"
        );
        // 且此刻 now_light 仍是旧的（不刷新的纪律不变）
        assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), None,
                   "apply_state 不刷新 now_light，只有 phase_change 才换");
        table.phase_change();
        for link in 1..=3 {
            assert_eq!(table.light_of(&conn(1, link, ConnKind::Connection)), Some(Light::Red),
                       "下一次 tick 后灯位 {link} 必须变红（此前它连映射都没有）");
        }
    }

    /// 长度必须是**字符数**（`state.length()` / `chars().count()`），不是**字节数**。
    ///
    /// 判别构型：`phase.state` 是 3 个 ASCII 字符（3 字节）；给一个**3 字符但多于 3 字节**
    /// 的串（含中文 ⇒ 每字 3 字节）。此时两种口径必然分叉：
    /// - 字符口径（正确）：长度 3 == 3 ⇒ 过长度校验，落到**字符非法**；
    /// - 字节口径（突变）：字节 5 != 3 ⇒ 直接报**长度不匹配**。
    ///
    /// 这是本票「极端突变抽查」抓出的**伪测试修正**：原先只用 `"东"×1e5` 断言长度不匹配，
    /// 那种构型在两种口径下都报长度，无法区分（把 `chars().count()` 改成 `len()` 仍全绿）。
    #[test]
    fn apply_state_counts_chars_not_bytes() {
        let mut table = IntersectionTable::build(&real_network());
        // "东GG" = 3 字符 / 5 字节；相位 1 的 state "GGG" = 3 字符
        assert_eq!(
            table.apply_state(1, 1, "东GG"),
            Err(RejectReason::BadChar),
            "3 字符（5 字节）⇒ 长度按**字符**数算，3 == 3 通过，落到字符非法。\
             若用字节数，这里会错报 LengthMismatch"
        );
        // 对称反证：2 字符 ASCII（2 字节）必须报长度（若用某种奇怪的「宽字符折扣」会漏）
        assert_eq!(table.apply_state(1, 1, "GG"), Err(RejectReason::LengthMismatch));
        // 4 字符全 ASCII（4 字节）也必须报长度
        assert_eq!(table.apply_state(1, 1, "GGGG"), Err(RejectReason::LengthMismatch));
    }

    /// 失败**不得留下半改状态**：任一校验被拒后，`phases` / `phase_light` / `now_light`
    /// 都必须与调用前逐字段相同。
    ///
    /// 这是「先校验后写」的结构保证；若实现边写边校验（先 `setState` 再查长度），
    /// 被拒后 `state` 已被改写，本测试即红。
    #[test]
    fn rejected_writes_leave_state_untouched() {
        let mut net = real_network();
        net.signal_phases[1].phase_state = "RRR".to_string();
        let mut table = IntersectionTable::build(&net);
        let before_phases = table.intersection(1).expect("交叉口").phases.clone();
        let before_light = table.intersection(1).expect("交叉口").phase_light.clone();

        for (phase, state) in [(1, "RR"), (1, "XXX"), (1, ""), (99, "GGG")] {
            assert!(table.apply_state(1, phase, state).is_err(), "{state:?} 应被拒");
            assert!(table.apply_phase(1, phase).is_err() || phase == 1, "相位不存在应被拒");
        }
        assert!(table.apply_state(99, 1, "GGG").is_err());
        assert!(table.apply_phase(99, 1).is_err());

        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phases, before_phases, "被拒后相位表逐字段不变");
        assert_eq!(inter.phase_light, before_light, "被拒后灯映射逐字段不变");
        assert_eq!((inter.now_phase, inter.now_cycle_time), (1, 0), "时钟不变");
    }

    /// **移交 1：消灭 `phase_change` 的 `==` / `<=` 等价突变盲点。**
    ///
    /// 唯一能区分 `phase_time[now_phase] == now_cycle_time` 与 `<=` 的状态是
    /// **`now_cycle_time > phase_time[now_phase]`**；本测试构造出该状态并断言其行为，
    /// 于是把判据改成 `<=` 后本测试必红（主会话实测：仅改这一处，改造前 231 条全绿）。
    ///
    /// ## 构型推导（本票实测结论，**订正票面/分配 prompt 给出的示例**）
    ///
    /// 分配 prompt 给的构型（两相位各 20 s，`phase_time={1:20,2:40}`，「先 tick 到 25 再切到
    /// 更早相位」）**不可能**产出该状态，证明如下：
    ///
    /// - `build_one` 里 `phase_time[pid] = Σ duration.max(0)`（到 `pid` 为止），
    /// - `apply_phase` 里 `now_cycle_time = phase_time[pid] − duration[pid]`，
    /// - 故 **`duration >= 0` ⇒ `now_cycle_time <= phase_time[pid]` 恒成立**，
    ///   即「切完相位立刻 `now_cycle_time > phase_time[新相位]`」在合法配时下**不可达**。
    ///   代入 prompt 自己的数：切到相位 2 ⇒ `40−20=20`，而 `phase_time[2]=40`，`20 > 40` 为假；
    ///   切到相位 1 ⇒ `20−20=0`，而 `phase_time[1]=20`，`0 > 20` 也为假。
    ///   相位时长不对称（40/20 ⇒ `phase_time={1:40,2:60}`）同样为假：`60−20=40 <= 60`。
    ///
    /// 真正可达的路径是**零时长相位 + 环回归 1**（源码字面，非标定）：
    ///
    /// - 构型 `phase1.duration = 0`、`phase2.duration = 20` ⇒
    ///   `phase_time = {1: 0, 2: 20}`、`cycle_time = 20`（`build_one` 的 `max(0)` 对 0 是恒等，
    ///   故此处与 Java `IntersectionDto:114-130` 的累计**逐值相同**，不是偏离）；
    /// - 起步 `(now_phase, now_cycle_time) = (1, 0)`；
    /// - tick 1：判 `phase_time[1] == 0` ⇒ **成立**（相位 1 零时长，走完即翻）⇒ `now_phase = 2`；
    ///   再判 `cycle_time(20) <= 0` 否 ⇒ `now_cycle_time = 1`；
    /// - tick 2..21：`now_cycle_time` 递增到 20 且 `phase_time[2] = 20` 相等 ⇒ tick 21 翻回相位 1，
    ///   随后 `cycle_time(20) <= 20` 成立 ⇒ `now_cycle_time` 归 **1**；
    /// - **此刻 `now_cycle_time = 1 > phase_time[1] = 0` —— 目标状态达成。**
    /// - tick 22 即分叉点：`==` 判 `0 == 1` **假** ⇒ 留在相位 1；
    ///   `<=` 判 `0 <= 1` **真** ⇒ 翻到相位 2。**突变在此必死。**
    ///
    /// 断言用「留在相位 1」这一可观测行为，而不是复述实现表达式。
    #[test]
    fn phase_change_equality_mutation_is_killed_by_now_cycle_time_overshoot() {
        let mut net = net_with_nodes(&[1]);
        // 相位 1 零时长 ⇒ 环回归 1 后 now_cycle_time(1) > phase_time[1](0)
        net.signal_phases = vec![phase(1, 1, "GGG", 2, 0, 0), phase(1, 2, "RRR", 1, 20, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let mut table = IntersectionTable::build(&net);

        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.cycle_time, 20, "环总时长 = 0 + 20");
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 0), (2, 20)], "phaseTime 累计末时刻");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (1, 0), "起步");
        }

        // tick 1：相位 1 零时长 ⇒ 走完即翻到相位 2，时钟 = 1
        table.phase_change();
        assert_eq!(
            (table.intersection(1).expect("交叉口").now_phase,
             table.intersection(1).expect("交叉口").now_cycle_time),
            (2, 1),
            "零时长相位一拍即翻"
        );

        // tick 2..20：累加到 20；tick 21 翻回相位 1 并把时钟归 1
        for _ in 0..19 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (2, 20),
                       "tick 20：相位 2 恰好走完（phase_time[2] = 20）");
        }
        table.phase_change();
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_phase, 1, "tick 21 环回相位 1");
            assert_eq!(inter.now_cycle_time, 1, "环点归 1（不是 0）");
            // === 目标状态 ===
            assert!(
                inter.now_cycle_time > inter.phase_time[&1],
                "关键状态：now_cycle_time({}) 必须 > phase_time[1]({}) —— \
                 这是唯一能区分 `==` 与 `<=` 的状态",
                inter.now_cycle_time, inter.phase_time[&1]
            );
        }

        // tick 22 分叉点：等号判等为假 ⇒ **不得**翻相位。改成 `<=` 的实现会翻到相位 2，本断言即红。
        table.phase_change();
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(
                inter.now_phase, 1,
                "now_cycle_time(1) > phase_time[1](0) ⇒ `==` 不成立 ⇒ 必须留在相位 1。\
                 把判据改成 `<=` 的实现会在此翻到相位 2（突变判别点）"
            );
            assert_eq!(inter.now_cycle_time, 2, "仍走环内自增分支");
        }
        // 再连跑两拍确认没有「晚一拍翻」的漂移
        table.phase_change();
        table.phase_change();
        assert_eq!(table.intersection(1).expect("交叉口").now_phase, 1,
                   "连续两拍不得翻转（`<=` 实现会翻）");
    }

    /// 验收 2（**核心难点**）：改时长后当前时刻挪到**等价的新位置** —— 不是重置、不是按比例缩放。
    ///
    /// 手算依据（源码 `ChangeTrafficLightsState:119-121`，公式见
    /// [`Intersection::apply_duration`] 的文档）：
    /// 位移量 = −被改相位的旧起点 + 被改相位的新起点，而「起点」= 环上它**之前**各相位
    /// 时长之和 ⇒ 改某相位**自己**的时长不改它自己的起点 ⇒ 位移恒 0 ⇒ 时钟保持不变。
    ///
    /// 本测试同时锁住票面点名的两个反例：
    /// - **写 0** 的实现：第一步断言 `now_cycle_time == 5` 即红；
    /// - **按比例缩放**（如 `5 × 50/40` ≈ 6.25 或 `5 × 30/20` = 7.5）的实现：同样即红。
    #[test]
    fn apply_duration_preserves_cycle_clock() {
        let mut table = IntersectionTable::build(&real_network());
        // 时钟先推到 5（不是 0，才能区分「保持」与「归零」两种实现）
        for _ in 0..5 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (1, 5), "前置：时钟在 5");
        }

        // 20 → 30：旧起点 20−20=0，新起点 30−30=0，位移 0 ⇒ 时钟仍 5
        assert_eq!(table.apply_duration(1, 1, 30), Ok(()));
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_cycle_time, 5,
                       "时钟必须**保持**在 5（写 0 或按比例缩放都会在此红）");
            assert_eq!(inter.now_phase, 1, "相位不变");
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 30), (2, 50)], "phase_time 重建");
            assert_eq!(inter.cycle_time, 50);
        }

        // 再 30 → 40：旧起点 30−30=0，新起点 40−40=0 ⇒ 时钟仍 5
        assert_eq!(table.apply_duration(1, 1, 40), Ok(()));
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_cycle_time, 5, "连续改时长也不得漂移");
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 40), (2, 60)], "phase_time[2] 50 → 60");
            assert_eq!(inter.cycle_time, 60);
            // 相位 2 的起点 = phase_time[2] − duration[2] 恒为 40（只被**更早**相位的时长改变）
            assert_eq!(inter.phase_time[&2] - inter.phases[&2].duration, 40,
                       "相位 2 起点 = 40（相位 1 从 20 变 40 的结果）");
        }

        // 反向：改**相位 2** 的时长 ⇒ 相位 2 自己的起点不变（= 40），时钟仍 5
        assert_eq!(table.apply_duration(1, 2, 100), Ok(()));
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_cycle_time, 5, "改相位 2 也不得动时钟");
            assert_eq!(inter.phase_time[&2] - inter.phases[&2].duration, 40,
                       "相位 2 起点仍 40：改它自己的时长不改变它自己的起点");
            assert_eq!(inter.cycle_time, 140, "40 + 100");
        }
    }

    /// **平移公式本身的可观测面**：`phase_time` 与原始 `duration` 分叉时，位移量非 0。
    ///
    /// 合法构型下位移恒 0（见 `apply_duration_preserves_cycle_clock`），故「照抄公式」
    /// 与「不动时钟」在那里数学等价、测不出差别。要证明实现**真的在算公式**而不是
    /// 直接跳过，必须造一个「旧起点 ≠ 新起点」的构型。可达路径：XML 给**负** `phaseDuration`
    /// （`build_one` 用 `duration.max(0)` 累计 ⇒ `phase_time[1]=0`，而原始 `duration=-20`）。
    ///
    /// 手算：`phase1.duration=-20, phase2.duration=20` ⇒ `phase_time={1:0, 2:20}`、`cycle_time=20`。
    /// 改相位 1 为 30 ⇒ 旧起点 `0 − (−20) = 20`、新起点 `30 − 30 = 0` ⇒ 位移 **−20**。
    /// 时钟从 15 ⇒ `15 − 20 = −5` ⇒ 防越界守卫钳到 1。
    /// 若实现直接「不动时钟」，会得 15 —— 本断言即红。
    #[test]
    fn apply_duration_shift_formula_is_source_faithful() {
        let mut net = net_with_nodes(&[1]);
        net.signal_phases = vec![phase(1, 1, "GGG", 2, -20, 0), phase(1, 2, "GGG", 1, 20, 0)];
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let mut table = IntersectionTable::build(&net);
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 0), (2, 20)], "前置：负时长按 max(0) 累计");
            assert_eq!(inter.cycle_time, 20);
            assert_eq!(inter.phases[&1].duration, -20, "前置：原始 duration 是 -20");
        }
        // 把时钟推到 15
        for _ in 0..15 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (2, 15), "前置：时钟在 15");
        }

        assert_eq!(table.apply_duration(1, 1, 30), Ok(()));
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                   vec![(1, 30), (2, 50)], "重建：30，再 +20 = 50");
        assert_eq!(inter.cycle_time, 50);
        // 位移 = −(0 − (−20)) + (30 − 30) = −20 ⇒ 15 − 20 = −5 ⇒ 防越界钳到 1
        assert_eq!(
            inter.now_cycle_time, 1,
            "必须体现公式位移 −20（钳到合法下界 1）；「不动时钟」的实现会得 15"
        );
    }

    /// 验收 5（**D2 核心断言，可失败性所在**）：相位环断裂时**有限步内返回错误**，不挂死、不 panic。
    ///
    /// 原版 `ChangeTrafficLightsState:104-116` 的 `while` **无环长度守卫**，三种断裂形态的
    /// 原版后果各不相同（本票实测推导，逐一对应下面的构型）：
    ///
    /// | 构型 | 原版后果 | 本实现靠哪一层拦住 |
    /// |---|---|---|
    /// | `next` 指向不存在的相位 | `phaseHashMap.get` 得 `null` ⇒ 下一轮 NPE | `walk_phase_ring` 的 `?`（查表即返回 `None`） |
    /// | 自环 `1→1` | `cycleTime` 累加一次后回到起点，**恰好**能退出 | 环闭合后 `phase_time.len() != phases.len()` 检查 |
    /// | 环不闭合但点仍在表内（如 `1→2→2→…`） | **真死循环**（`cur` 永不等于起点） | `steps > phases.len()` 上限 |
    ///
    /// 第三行才是「删掉守卫必然挂死」的那一构型，故单列 [`Self::apply_duration_hangs_without_step_guard`]。
    ///
    /// 用户裁决 D2（`CONSENSUS.md` §5.5 / §12）明确**不复刻挂死**。
    ///
    /// 注意：`build_one` 建表期已对断裂构型降级为空相位，故攻击面要**绕过建表期校验**：
    /// 先建**合法**环，再把 `next` 改坏（模拟运行期数据被改）。
    #[test]
    fn apply_duration_does_not_hang_on_broken_chain() {
        // 构型 A：合法建表后把相位 2 的 next 改成不存在的 99 ⇒ 环走不回起点
        let mut table = IntersectionTable::build(&real_network());
        {
            let inter = table.intersection(1).expect("交叉口");
            assert!(inter.phases.contains_key(&2), "前置：合法环");
        }
        table.break_phase_chain_for_test(1, 2, 99);
        assert_eq!(
            table.apply_duration(1, 1, 30),
            Err(DurationError::BrokenChain { phase_id: 1 }),
            "next 指向不存在的相位 ⇒ 必须回 BrokenChain（不得挂死）"
        );

        // 构型 B：自环 1→1
        let mut table2 = IntersectionTable::build(&real_network());
        table2.break_phase_chain_for_test(1, 1, 1);
        assert_eq!(
            table2.apply_duration(1, 1, 30),
            Err(DurationError::BrokenChain { phase_id: 1 }),
            "自环 ⇒ 必须回 BrokenChain"
        );

        // 构型 C：环只覆盖部分相位（2 的 next 指回 2 自己，相位 1 被绕开）
        let mut table3 = IntersectionTable::build(&real_network());
        table3.break_phase_chain_for_test(1, 2, 2);
        assert_eq!(
            table3.apply_duration(1, 1, 30),
            Err(DurationError::BrokenChain { phase_id: 1 }),
            "环只覆盖部分相位 ⇒ 同样视为断链"
        );
    }

    /// **D2 的真死循环构型**：`1→2→2→2…`（`cur` 永不回到起点）—— 唯一「删掉 `steps` 上限
    /// 就会无限转」的形态，故单独成测试，使该守卫有**专属**的可失败断言。
    ///
    /// 与其他三种断裂形态的区别（见 [`Self::apply_duration_does_not_hang_on_broken_chain`]）：
    /// - `next` 指向表外 ⇒ 查表 `?` 就返回 `None`，**不需要**步数守卫；
    /// - 自环 `1→1` ⇒ 立即 `break`，靠 `len` 检查兜住，**也不需要**步数守卫；
    /// - 本构型的每一步 `phases.get` 都成功、`cur` 也永不等于 `first` ⇒ **只有**步数上限能停住它。
    ///
    /// 若删掉 `steps > self.phases.len()` 守卫，本条会**无限循环直至测试超时**（证据文件
    /// 记录该突变：在隔离子进程里跑并带硬超时，避免主工作树卡死）。
    #[test]
    fn apply_duration_hangs_without_step_guard() {
        let mut table = IntersectionTable::build(&real_network());
        // 相位 2 指回自己：first=1 → 2 → 2 → 2 → …，永远回不到 1
        table.break_phase_chain_for_test(1, 2, 2);
        assert_eq!(
            table.apply_duration(1, 1, 30),
            Err(DurationError::BrokenChain { phase_id: 1 }),
            "1→2→2→… 必须被步数上限拦下（删该守卫则会无限循环）"
        );
    }

    /// 环断裂时**必须回滚已写入的时长**：命令报了错，状态就不能留下半改痕迹。
    ///
    /// 这条防的是「先 `setDuration` 再走环、走失败就直接 return」的实现 ——
    /// 那样命令回 `Err` 但 `phases[pid].duration` 已被改，读面会看到一次「未报错却变了」。
    #[test]
    fn apply_duration_rolls_back_duration_when_chain_broken() {
        let mut table = IntersectionTable::build(&real_network());
        table.break_phase_chain_for_test(1, 2, 99);
        let before_dur = table.intersection(1).expect("交叉口").phases[&1].duration;
        let before_pt = table.intersection(1).expect("交叉口").phase_time.clone();
        let before_cyc = table.intersection(1).expect("交叉口").cycle_time;

        assert!(table.apply_duration(1, 1, 30).is_err());
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phases[&1].duration, before_dur, "被拒后时长必须回滚");
        assert_eq!(inter.phase_time, before_pt, "phase_time 不得被改");
        assert_eq!(inter.cycle_time, before_cyc, "cycle_time 不得被改");
    }

    /// 验收 6（内核侧）：改 duration 后 `now_light` **逐元素相同**（灯色不刷新）。
    ///
    /// 原版 `setPhaseDuration:96-121` 全程无 `connectionSignalChange` ⇒ 与 `setPhaseState`
    /// 同样「延迟到下一次 `phaseChange`」。
    ///
    /// ## 构型必须让「刷」与「不刷」**必然分叉**（本票突变抽查抓出的伪测试修正）
    ///
    /// 朴素写法（「改 duration 后比 `now_light` 前后是否相同」）**零灵敏度**：
    /// 合法构型下 `now_light` 恒等于 `phase_light[now_phase]`，「重刷一次同样的映射」
    /// 结果不变 ⇒ 把实现改成顺手刷 `now_light` 仍然全绿（实测确认，见证据文件 M4 第一次跑）。
    ///
    /// 要造出分叉必须先**人为打破**该不变量：用 `apply_state` 改写**当前生效相位**的灯串
    /// —— 它按设计**不**刷 `now_light` ⇒ 此刻 `phase_light[now_phase]`（新）与
    /// `now_light`（旧）**不同**。此时再调 `apply_duration`：
    /// - 正确实现（不刷）⇒ `now_light` 仍是旧的全绿；
    /// - 突变实现（顺手刷）⇒ `now_light` 变成新映射的全红，**本断言即红**。
    #[test]
    fn apply_duration_keeps_lights() {
        let mut table = IntersectionTable::build(&real_network());
        // 先制造分叉：改当前相位（1）的灯串为 RRR，apply_state 不刷 now_light
        assert_eq!(table.apply_state(1, 1, "RRR"), Ok(()));
        {
            let inter = table.intersection(1).expect("交叉口");
            assert!(inter.now_light.values().all(|l| *l == Light::Green),
                    "前置：now_light 仍是旧的全绿（apply_state 不刷）");
            assert!(inter.phase_light[&1].values().all(|l| *l == Light::Red),
                    "前置：phase_light[1] 已是新的全红 —— 两者此刻**不同**，分叉已建立");
        }
        let before = table.intersection(1).expect("交叉口").now_light.clone();
        assert_eq!(before.len(), 3, "前置：三个灯位都有映射");

        assert_eq!(table.apply_duration(1, 1, 30), Ok(()));
        let after = table.intersection(1).expect("交叉口").now_light.clone();
        assert_eq!(
            after, before,
            "now_light 必须逐元素不变。**顺手刷 now_light 的实现会在此红**\
             （它会把 now_light 换成 phase_light[1] 的全红）"
        );
        // 直接锁住「仍是绿」，不只看相等
        assert!(after.values().all(|l| *l == Light::Green), "灯色仍是旧的全绿");

        // 反向断言：时长确实写进去了（否则上一条是「什么都没做」的恒真断言）
        assert_eq!(table.intersection(1).expect("交叉口").phases[&1].duration, 30);
        assert_eq!(table.intersection(1).expect("交叉口").cycle_time, 50);

        // 下一次 phaseChange 才让新灯生效（与 apply_state 的延迟纪律一致）
        table.phase_change();
        assert_eq!(table.intersection(1).expect("交叉口").now_phase, 1, "仍相位 1（未到翻转点）");
        assert!(table.intersection(1).expect("交叉口").now_light.values().all(|l| *l == Light::Red),
                "tick 之后新串才生效");
    }

    /// 验收 7（内核，安全红线）：`duration = i32::MAX` **不得**让 `phase_time` 累加溢出 panic。
    ///
    /// 源码 `:108-112` 是 `cycleTime += duration`（Java `int` 溢出静默回绕）。
    /// 本实现用 `saturating_add`（**本实现自定，非源码事实**）：回绕会产生负的 `cycle_time`
    /// （时钟区间失效），饱和更安全且可判定。断言只锁「不 panic + 时钟仍在合法区间」，
    /// 不锁具体饱和值（那是实现细节，且不同展宽策略都能满足安全要求）。
    #[test]
    fn apply_duration_huge_duration_does_not_overflow() {
        let mut table = IntersectionTable::build(&real_network());
        assert_eq!(table.apply_duration(1, 1, i32::MAX), Ok(()));
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phases[&1].duration, i32::MAX, "时长照写");
        assert!(inter.cycle_time > 0, "cycle_time 不得溢出成负数，实得 {}", inter.cycle_time);
        assert!(inter.phase_time[&1] > 0, "phase_time[1] 不得溢出成负数");
        assert!(
            inter.now_cycle_time >= 1 && inter.now_cycle_time <= inter.cycle_time,
            "时钟必须留在合法区间 [1, cycle_time]，实得 {}（cycle_time {}）",
            inter.now_cycle_time, inter.cycle_time
        );
        // 再跑若干拍不得 panic、不得越界
        for _ in 0..50 {
            table.phase_change();
        }
        let inter = table.intersection(1).expect("交叉口");
        assert!(inter.phases.contains_key(&inter.now_phase), "相位恒在表内");
    }

    /// 验收 1（内核侧）：改写某相位时长后**从起点沿 `next` 重走整环**，重建
    /// `phase_time`（累计末时刻）与 `cycle_time`，且**只动被改相位的 `duration`**。
    ///
    /// 来源 `ChangeTrafficLightsState.setPhaseDuration:96-118`。
    /// 期望值全部手算（不重算实现表达式）：节点 1 两相位各 20 s ⇒ 起点 `phase_time={1:20, 2:40}`、
    /// `cycle_time=40`；把相位 1 改成 30 ⇒ `{1:30, 2:50}`、`cycle_time=50`；
    /// `phases[2].duration` 必须**仍是 20**（原版只 `phase.setDuration` 一个）。
    #[test]
    fn apply_duration_rebuilds_phase_time_and_cycle() {
        let mut table = IntersectionTable::build(&real_network());
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.cycle_time, 40, "前置：20 + 20");
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 20), (2, 40)], "前置");
            assert_eq!(inter.phases[&2].duration, 20, "前置：相位 2 时长");
        }

        assert_eq!(table.apply_duration(1, 1, 30), Ok(()), "duration=30 > 0");

        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phases[&1].duration, 30, "被改相位时长写入");
        assert_eq!(
            inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
            vec![(1, 30), (2, 50)],
            "重走整环后的累计末时刻：30，再 +20 = 50"
        );
        assert_eq!(inter.cycle_time, 50, "环总时长 = 30 + 20");
        assert_eq!(inter.phases[&2].duration, 20, "**未改**的相位时长必须不变");
    }

    /// 验收 1（内核侧）：`apply_phase` 把 `now_cycle_time` 写成**该相位的精确起点值**
    /// `phase_time[phase_id] − duration[phase_id]`，并**立刻**刷新 `now_light`。
    ///
    /// 期望值全靠手算（不重算实现表达式）：节点 1 的 `phase_time{1:20, 2:40}`、两相位
    /// `duration=20` ⇒ 切到相位 2 的起点 = 40 − 20 = **20**；切回相位 1 = 20 − 20 = **0**。
    /// 实现若写成 0 / `min` / `cycle_time`，第一条断言即红。
    #[test]
    fn apply_phase_moves_clock_to_exact_phase_start() {
        let mut net = real_network();
        net.signal_phases[1].phase_state = "RRR".to_string(); // 节点 1 的相位 2（下标 1）
        let mut table = IntersectionTable::build(&net);

        // 先离开初值：25 次 tick ⇒ (now_phase, now_cycle_time) = (2, 25)
        // 手算：tick 1..20 无翻转且累加到 20；tick 21 判 `20 == 20` ⇒ 换相位 2 且 =21；
        // tick 22..25 ⇒ =25。
        for _ in 0..25 {
            table.phase_change();
        }
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase, inter.now_cycle_time), (2, 25), "前置状态");
            assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Red),
                       "前置：相位 2 的灯串是 RRR");
        }

        // 切到更早的相位 1：起点 = 20 − 20 = 0，且灯回到相位 1 的 GGG
        assert_eq!(table.apply_phase(1, 1), Ok(()), "相位 1 存在");
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_phase, 1);
            assert_eq!(inter.now_cycle_time, 0, "相位 1 起点 = 20 − 20");
            assert_eq!(table.light_of(&conn(1, 1, ConnKind::Connection)), Some(Light::Green),
                       "立刻刷 now_light（原版 connectionSignalChange 在命令内就被调用）");
        }

        // 切到相位 2：起点 = 40 − 20 = 20（不是 0、不是 min、不是 cycle_time=40）
        assert_eq!(table.apply_phase(1, 2), Ok(()));
        {
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.now_phase, 2);
            assert_eq!(inter.now_cycle_time, 20, "相位 2 起点 = phase_time[2] − duration[2]");
            for link in 1..=3 {
                assert_eq!(table.light_of(&conn(1, link, ConnKind::Connection)), Some(Light::Red),
                           "灯位 {link} 立刻变红");
            }
        }
    }

    /// 真实路网整盘解析后建表（**默认跳过**）：`NET_REAL_XML=<路网.xml>` 时执行。
    ///
    /// 上面用的 `real_network()` 是 T-201 已核对过的事实数据；这条走完整
    /// `load_network`（含 base64 解包）路径，保证中间没有手工转录误差。
    #[test]
    fn real_network_build_matches_embedded_facts() {
        let Ok(path) = std::env::var("NET_REAL_XML") else { return };
        let text = std::fs::read_to_string(&path).expect("读路网文件");
        let net = crate::network::parse_network_text(&text).expect("路网可解析");
        let table = IntersectionTable::build(&net);

        let ids: Vec<i32> = table.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1, 2]);
        for id in [1, 2] {
            let inter = table.intersection(id).expect("交叉口");
            assert_eq!(inter.cycle_time, 40);
            assert_eq!(inter.phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                       vec![(1, 20), (2, 40)]);
            assert_eq!(inter.now_phase, 1);
            assert_eq!(inter.now_cycle_time, 0);
        }
        assert!(table.warnings().is_empty(), "真实路网不该降级：{:?}", table.warnings());
        let greens = net.connectors.iter()
            .filter(|c| c.kind == ConnKind::Connection)
            .filter(|c| table.light_of(c) == Some(Light::Green))
            .count();
        assert_eq!(greens, 6, "六个连接器全绿");
        eprintln!("[signal] 真实路网：交叉口 {ids:?}，6 个连接器全绿");
    }

    /// C8 字符串 seam 的**跨模块采用**（批次 126 / T-126E，TD-193）：**不依赖磁盘**地经
    /// `crate::network::parse_network_text` 喂一段内联路网 XML 建表。
    ///
    /// 与上面的 `real_network_build_matches_embedded_facts` 的区别：那条按 `NET_REAL_XML`
    /// 门控（真实数据只在磁盘上）；这条**恒跑**，证明字符串入口从 `signal` 模块也可用，
    /// 且建表结果与 XML 字面量一致。XML 是合成的最小路网（节点 1 + 3 条 connector +
    /// 两条相位 1↔2、各 20 s），期望值取自字面量、不重算实现表达式。
    #[test]
    fn signal_table_builds_from_an_inline_network_text_string() {
        let xml = r#"<root>
  <nodes>
    <node num="1" tl="1" type="priority"/>
  </nodes>
  <connectors>
    <connector nodeId="1" num="0" fromEdge="1" fromLane="1" toEdge="2" toLane="1" length="20.0" speed="30.0" linkIndex="1"/>
    <connector nodeId="1" num="0" fromEdge="1" fromLane="2" toEdge="2" toLane="2" length="20.0" speed="30.0" linkIndex="2"/>
    <connector nodeId="1" num="0" fromEdge="1" fromLane="3" toEdge="2" toLane="3" length="20.0" speed="30.0" linkIndex="3"/>
  </connectors>
  <signalTimings>
    <signalTiming nodeId="1" phaseNo="1" phaseState="GGG" nxtPhaseState="2" phaseDuration="20" offset="0"/>
    <signalTiming nodeId="1" phaseNo="2" phaseState="GGG" nxtPhaseState="1" phaseDuration="20" offset="0"/>
  </signalTimings>
</root>"#;
        let net = crate::network::parse_network_text(xml).expect("内联路网文本应能解析");
        let table = IntersectionTable::build(&net);
        let ids: Vec<i32> = table.intersections().keys().copied().collect();
        assert_eq!(ids, vec![1], "只有节点 1");
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.cycle_time, 40, "两相位各 20 秒");
        assert_eq!(inter.now_phase, 1);
        assert_eq!(inter.now_cycle_time, 0);
        assert!(table.warnings().is_empty(), "合法内联路网不该降级：{:?}", table.warnings());
        let greens = net.connectors.iter()
            .filter(|c| c.kind == ConnKind::Connection)
            .filter(|c| table.light_of(c) == Some(Light::Green))
            .count();
        assert_eq!(greens, 3, "3 个连接器全绿（phaseState=GGG）");
    }

    // ---------------- 相位环走查合一（TD-43 / T-725） ----------------

    /// 直接构造 [`Phase`] 表：`(相位号, next)` 列表 + 统一时长。
    ///
    /// 走查不依赖 `Network`/`Simulator`（S3 seam 的意义），故纯函数测试直接用这个 fixture。
    fn phase_map(items: &[(i32, i32)], duration: i32) -> BTreeMap<i32, Phase> {
        items
            .iter()
            .map(|&(no, next)| {
                (
                    no,
                    Phase {
                        no,
                        name: "东西".to_string(),
                        state: "GGG".to_string(),
                        next,
                        duration,
                    },
                )
            })
            .collect()
    }

    /// 纯函数层：`Ok` 与 [`RingBreak`] 的**四个变体**各由一条构型钉死。
    ///
    /// 期望值全是**手算**的相位号（不重算实现表达式）：
    /// - 合法 `1↔2` ⇒ `Ok([1, 2])`；单相位自环 `1→1` ⇒ `Ok([1])`（长度恰为 1，闭合即覆盖全部）；
    /// - 空表 ⇒ `Empty`；
    /// - `1→2`、`2→99` ⇒ `MissingNext { from: 2 }`（**`from` 是 `next` 缺失的那个相位，不是 99**）；
    /// - `1→2`、`2→2` ⇒ `EarlyClosure { at: 2 }`（2 指回自己，永远走不回起点 1）；
    /// - `1→1`、`2→1` ⇒ `Partial { covered: 1, total: 2 }`（在起点闭合，但相位 2 不在环上）。
    ///
    /// 最后一行的构型同时是「步数上限」那条守卫的形态：`2→2` 的每一步 `phases.get` 都成功、
    /// `cur` 也永不等于起点，只有步数上限能停住它（若把上限换成「已访问集合即退出」，
    /// 判定路径就变了 —— 票面高不确定点 #4 明令禁止）。
    #[test]
    fn ring_order_classifies_four_outcomes() {
        assert_eq!(ring_order(&phase_map(&[(1, 2), (2, 1)], 20)), Ok(vec![1, 2]), "合法两相位环");
        assert_eq!(ring_order(&phase_map(&[(1, 1)], 20)), Ok(vec![1]), "单相位自环 = 合法");
        assert_eq!(ring_order(&BTreeMap::new()), Err(RingBreak::Empty), "空相位表");

        assert_eq!(
            ring_order(&phase_map(&[(1, 2), (2, 99)], 20)),
            Err(RingBreak::MissingNext { from: 2 }),
            "from = next 缺失的相位号（2），不是它指向的 99"
        );
        assert_eq!(
            ring_order(&phase_map(&[(1, 2), (2, 2)], 20)),
            Err(RingBreak::EarlyClosure { at: 2 }),
            "自环 2→2 走不回起点 1 ⇒ at = 2"
        );
        assert_eq!(
            ring_order(&phase_map(&[(1, 1), (2, 1)], 20)),
            Err(RingBreak::Partial { covered: 1, total: 2 }),
            "1→1 在起点闭合，但相位 2 不在环上"
        );
    }

    /// 时间重建：期望值手算 `20 / 20+25=45`；负时长按 `max(0)` 不计入累计
    /// （与合并前建表期/运行期的累计式同口径，不是本票引入的语义）。
    #[test]
    fn ring_times_accumulates_end_times_with_floor_at_zero() {
        let (phase_time, cycle_time) = ring_times(&phase_map(&[(1, 2), (2, 1)], 20), &[1, 2]);
        assert_eq!(
            phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
            vec![(1, 20), (2, 40)],
            "累计末时刻 20、40"
        );
        assert_eq!(cycle_time, 40, "环总时长 20 + 20");

        let mut phases = phase_map(&[(1, 2), (2, 1)], 20);
        phases.get_mut(&2).expect("相位 2 存在").duration = -5;
        let (phase_time, cycle_time) = ring_times(&phases, &[1, 2]);
        assert_eq!(
            phase_time.iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
            vec![(1, 20), (2, 20)],
            "负时长按 0 计 ⇒ 相位 2 的累计末时刻仍是 20"
        );
        assert_eq!(cycle_time, 20);
    }

    /// **AC3 的可失败断言**：三构型在建表侧的警告**互相可区分**。
    ///
    /// 每条都同时断言「命中自己的关键短语」+「不含另外两条的关键短语」：
    /// 任一变体被映射到错误分支（例如把 `EarlyClosure` 塞进 `Partial` 的格式串），
    /// 立刻有一条断言变红 —— 只查「有警告」是不够的（三构型都会留警告）。
    #[test]
    fn build_warnings_distinguish_three_ring_breaks() {
        // 构型 A：提前闭合（相位 2 的 next 指回 2 自己，永远走不回起点 1）
        let mut net_a = net_with_nodes(&[1]);
        net_a.signal_phases = vec![phase(1, 1, "GGG", 2, 20, 0), phase(1, 2, "GGG", 2, 20, 0)];
        let table_a = IntersectionTable::build(&net_a);
        let w_a = table_a.warnings().join(" | ");
        assert!(w_a.contains("提前闭合"), "提前闭合 ⇒ 警告须含「提前闭合」：{w_a}");
        assert!(!w_a.contains("下一个相位编号不存在"), "不得混入 MissingNext 文案：{w_a}");
        assert!(!w_a.contains("只覆盖"), "不得混入 Partial 文案：{w_a}");
        assert!(
            table_a.intersection(1).expect("交叉口").phases.is_empty(),
            "提前闭合 ⇒ 降级为空相位"
        );

        // 构型 B：next 缺失（相位 1 的 next 指向不存在的 99）
        let mut net_b = net_with_nodes(&[1]);
        net_b.signal_phases = vec![phase(1, 1, "GGG", 99, 20, 0)];
        let table_b = IntersectionTable::build(&net_b);
        let w_b = table_b.warnings().join(" | ");
        assert!(w_b.contains("下一个相位编号不存在"), "next 缺失 ⇒ 警告须含该短语：{w_b}");
        assert!(!w_b.contains("提前闭合"), "不得混入 EarlyClosure 文案：{w_b}");
        assert!(!w_b.contains("只覆盖"), "不得混入 Partial 文案：{w_b}");
        assert!(
            table_b.intersection(1).expect("交叉口").phases.is_empty(),
            "next 缺失 ⇒ 降级为空相位"
        );

        // 构型 C：只覆盖部分相位（1→1 在起点闭合，相位 2 被绕开）
        let mut net_c = net_with_nodes(&[1]);
        net_c.signal_phases = vec![phase(1, 1, "GGG", 1, 20, 0), phase(1, 2, "GGG", 1, 20, 0)];
        let table_c = IntersectionTable::build(&net_c);
        let w_c = table_c.warnings().join(" | ");
        assert!(w_c.contains("只覆盖"), "部分覆盖 ⇒ 警告须含「只覆盖」：{w_c}");
        assert!(!w_c.contains("提前闭合"), "不得混入 EarlyClosure 文案：{w_c}");
        assert!(!w_c.contains("下一个相位编号不存在"), "不得混入 MissingNext 文案：{w_c}");
        assert!(
            table_c.intersection(1).expect("交叉口").phases.is_empty(),
            "部分覆盖 ⇒ 降级为空相位"
        );
    }

    /// **AC4 + AC5**：同一三构型经 `break_phase_chain_for_test` 注入后调 `apply_duration` ⇒
    /// 均回 [`DurationError::BrokenChain`]，且「拒因 + 零半改状态」**双断言同时成立**：
    /// 时长回到旧值（20），`phase_time` / `cycle_time` 一字未动。
    ///
    /// 三构型与 `ring_order` 的三个 `Err` 变体一一对应：
    /// - 相位 2 的 next → 99 ⇒ `MissingNext`；
    /// - 相位 2 的 next → 2 ⇒ `EarlyClosure`（自环，走不回起点）；
    /// - 相位 1 的 next → 1 ⇒ `Partial`（环只覆盖 1 个相位）。
    #[test]
    fn apply_duration_rejects_all_three_ring_breaks_with_zero_state_change() {
        for (from_phase, to_phase, why) in
            [(2, 99, "next 缺失"), (2, 2, "提前闭合/自环"), (1, 1, "只覆盖部分相位")]
        {
            let mut table = IntersectionTable::build(&real_network());
            table.break_phase_chain_for_test(1, from_phase, to_phase);
            let (before_pt, before_cyc) = {
                let inter = table.intersection(1).expect("交叉口");
                assert_eq!(inter.phases[&1].duration, 20, "{why}：前置时长 20");
                (inter.phase_time.clone(), inter.cycle_time)
            };

            assert_eq!(
                table.apply_duration(1, 1, 30),
                Err(DurationError::BrokenChain { phase_id: 1 }),
                "{why} ⇒ 必须回 BrokenChain"
            );
            let inter = table.intersection(1).expect("交叉口");
            assert_eq!(inter.phases[&1].duration, 20, "{why} ⇒ 时长必须回滚到旧值");
            assert_eq!(inter.phase_time, before_pt, "{why} ⇒ phase_time 不得被改");
            assert_eq!(inter.cycle_time, before_cyc, "{why} ⇒ cycle_time 不得被改");
        }
    }

    /// `BrokenChain.phase_id` 必须是**命令传入的**相位号，不是断链处的相位号。
    ///
    /// 构型：把**相位 1** 的 next 改坏成 1（环只覆盖 1 个相位 = `Partial`），
    /// 然后命令改**相位 2** 的时长 —— 断链处是相位 1、命令相位是 2，
    /// 正确实现回 `BrokenChain { phase_id: 2 }`；若写成「断链处相位号」本条即红。
    #[test]
    fn broken_chain_reports_command_phase_not_break_site() {
        let mut table = IntersectionTable::build(&real_network());
        table.break_phase_chain_for_test(1, 1, 1);
        assert_eq!(
            table.apply_duration(1, 2, 30),
            Err(DurationError::BrokenChain { phase_id: 2 }),
            "phase_id = 命令传入的 2（断链发生在相位 1 的 next 上）"
        );
        let inter = table.intersection(1).expect("交叉口");
        assert_eq!(inter.phases[&2].duration, 20, "被命令的相位时长必须回滚");
        assert_eq!(inter.phases[&1].duration, 20, "未被命令的相位时长不变");
    }

    /// 运行期 [`RingBreak::Empty`] **不可达**：相位表为空时，`apply_duration` 的
    /// ①「相位存在」校验先返回 `NoPhase`，走不到环走查。
    ///
    /// 这条锁的是「`Empty` 在运行期映射为 `BrokenChain` 是**语义诚实但不可达**」这个事实：
    /// 若哪天 ① 校验被挪到环走查之后，本条立刻红。
    #[test]
    fn apply_duration_on_empty_phases_returns_no_phase() {
        let mut net = net_with_nodes(&[1]); // 无 <signalTiming> ⇒ 空相位交叉口
        net.connectors = vec![conn(1, 1, ConnKind::Connection)];
        let mut table = IntersectionTable::build(&net);
        assert!(
            table.intersection(1).expect("交叉口").phases.is_empty(),
            "前置：空相位交叉口"
        );
        assert_eq!(
            table.apply_duration(1, 1, 30),
            Err(DurationError::NoPhase),
            "空相位 ⇒ ① 相位存在性校验先拦，永不抵达 RingBreak::Empty"
        );
    }
}
