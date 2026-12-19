//! 行人族的协议层：**五条命令全部认领**（3 条写命令 + 2 条读命令）。
//!
//! 与 `obstacle_api::dispatch` / `vehicle_api::dispatch` 等同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//! 认领集合：写侧三条（入 `pending_adds` / `pending_moves` / `pending_removals`，`T-601b1/b2`）；
//! 读侧两条（`getPeopleIdList` 返 **Java List 文本** / `getSinglePeopleInfo` 返 **Gson JSON**，
//! `T-601c`）。前缀声明 **5 个**（[`prefix::REQUEST`] / [`prefix::ADD`] / [`prefix::MOVE`] /
//! [`prefix::REMOVE`] / [`prefix::INFO`]）—— 终态齐全，每个都有写入点 ⇒ 无 `dead_code`。
//!
//! ## 三条写命令的**控制流差异**（逐条照抄，不可「统一」）
//!
//! ```text
//! addPeopleXY     : peopleId(字符串+i32 早失败) → peopleTypeId → x→y→z→angle
//!                   → 族内「已存在」校验（只查表）→ 入队
//! moveSinglePeople: peopleId(字符串，**不早失败**) → x→y→z→angle
//!                   → parse::<i32> 失败 **或** 表内无 ⇒ `行人 {原始串} 不在路网中`
//! removePeople    : peopleId(字符串，**不早失败**)
//!                   → parse 失败 **或** 表内无 ⇒ `行人 {原始串} 不在路网中，无法移除`
//! ```
//!
//! 关键不对称（票面「高不确定实现点」#2）：`add` 对非整数 id **早失败**（Q3-A，原版会把
//! 毒化的 pending 带进每一步 `step`）；`move`/`remove` 对同一输入**不早失败**，而是走
//! 「不在路网中」分支并回显原始串 —— 原版 `findPedestrianById` 回 null 就报不存在
//! （`ChangePedestrianState.java:42-58`），两条路在协议面上不可区分。
//!
//! 注意三条内层串都是 `行人 {id} …`（**id 两侧各一个空格**），而读侧
//! `PedestrianValueRetrieval` 是 `行人{id}不在路网中`（无空格）—— 两者**不同族**，
//! 不要互相「修正」（`CONSENSUS.md` §1.1 的「空格不对称」）。

use serde_json::Value;

use crate::attr_query::{attr_names, unknown_attr, UnknownPolicy};
use crate::command_table::{dispatch as command_dispatch, CommandHandler};
use crate::java_number::round_double;
use crate::people::Person;
use crate::proto_util::{fail_with, finite_f32_param, int_param, java_list};
use crate::sim::Simulator;

/// 行人族失败串前缀的**唯一声明点**。
///
/// 终态 5 个（`T-601c` 补齐读侧那一个）；每个都有写入点 ⇒ 无 `dead_code`。
pub(crate) mod prefix {
    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；**不带**族前缀）。
    ///
    /// 与 `server.rs` 的兜底、`obstacle_api::prefix::REQUEST`、`detector_api::prefix::REQUEST`
    /// 同前缀（同一句法、不同正文）。契约：`spec.md` §4.1 的「解析顺序」表 +
    /// `PROJECT_REFERENCE.md` §4 #22（用户裁决 D3：缺必填键**不关连接**）。
    ///
    /// **T-801-09a 起改为 `pub use`**（原为 4 份逐字副本之一，TD-51 第二阶段收敛）：
    /// 常量本体在 [`crate::proto_util::REQUEST`]，本行只做再导出 ⇒ 调用点
    /// `prefix::REQUEST` **一字未改**。
    pub use crate::proto_util::REQUEST;

    /// `addPeopleXY` 的**族内**失败前缀（`添加行人失败：`，全角冒号）。
    ///
    /// 源码 `ClientRequest.java:1695` 的 `catch (IllegalArgumentException e) → new Exception(前缀 + e.getMessage())`；
    /// 内层串在 `ChangePedestrianState.java:36`。注意 `行人 {id} ` **两侧各一个空格**。
    pub const ADD: &str = "添加行人失败：";

    /// `moveSinglePeople` 的族内失败前缀（`移动行人失败：`，`:1723`）。
    /// 内层串 `行人 {id} 不在路网中`（`ChangePedestrianState.java:45`，id 两侧各一个空格）。
    pub const MOVE: &str = "移动行人失败：";

    /// `removePeople` 的族内失败前缀（`移除行人失败：`，`:1747`）。
    /// 内层串 `行人 {id} 不在路网中，无法移除`（`ChangePedestrianState.java:53`，**全角逗号**）。
    pub const REMOVE: &str = "移除行人失败：";

    /// `getSinglePeopleInfo` 的族内失败前缀（`获取行人信息失败：`，全角冒号）。
    ///
    /// `T-601c` 是它的**首个写入点**。源码 `ClientRequest.java:1793`：五段校验（存在性 /
    /// 列表形态 / 全量预检 / 未知属性）全在 `FutureTask` **之内**抛 `IllegalArgumentException`
    /// ⇒ 一律带本前缀（`CONSENSUS.md` §1.1 的「五段校验顺序」表）。
    ///
    /// **`getPeopleIdList` 没有对应前缀**：`获取行人列表失败：`（`:1770`）不可达
    /// —— 实现只是遍历 `ArrayList` 拼 `String.valueOf(Integer)`，抛不出异常
    /// （`CONSENSUS.md` §1.3 第 1 行）⇒ 不声明、不实现，避免造投机面。
    pub const INFO: &str = "获取行人信息失败：";

    /// **全族前缀表**：`(名字, 文本)`。协议层 `protocol.rs` 的契约审计从这里枚举
    /// （TD-214 / 批次 140）。新增前缀必须同时登记到此表与协议层中央契约清单。
    /// 表内**只放族内前缀**，不含 `REQUEST`（共享前缀由协议层单独断言一次）。
    ///
    /// `#[cfg_attr(not(test), allow(dead_code))]`：本票内唯一消费者是测试，
    /// 而 `^warning:` 的硬门是 0 —— 与 `obstacle.rs:183` / `people.rs:236` / `signal_api.rs` 同处置。
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) const PREFIXES: &[(&str, &str)] = &[
        ("ADD", ADD),
        ("MOVE", MOVE),
        ("REMOVE", REMOVE),
        ("INFO", INFO),
    ];
}

/// 内层错误的**类别** —— 决定外层加哪个前缀（与 `obstacle_api::ObstacleError` 同构）。
///
/// 分界线由源码结构决定：在 `FutureTask` **之前**抛的 ⇒ 原版关连接 ⇒ 本仓按 D3 改写成
/// [`PeopleError::Param`]；在 `FutureTask` **之内**抛的 ⇒ 原版有串可抄 ⇒ 三条族前缀各一个变体。
#[derive(Debug)]
enum PeopleError {
    /// 外层前置解析失败（`peopleId` / `peopleTypeId` / `x` / `y` / `z` / `angle`）⇒ `请求失败：…`。
    Param(String),
    /// `addPeopleXY` 的族内校验失败（重复 id）⇒ `添加行人失败：`。
    Add(String),
    /// `moveSinglePeople` 的族内校验失败（不在路网中）⇒ `移动行人失败：`。
    Move(String),
    /// `removePeople` 的族内校验失败（不在路网中）⇒ `移除行人失败：`。
    Remove(String),
    /// `getSinglePeopleInfo` 的族内校验失败（存在性 / `attributes` 形态 / 未知属性）
    /// ⇒ `获取行人信息失败：`。`T-601c` 新增：该命令的五段**全在** `FutureTask` 之内
    /// （源码 `PedestrianValueRetrieval.java:35-71`），故没有 `请求失败：` 分支
    /// 覆盖这四段（只有 `peopleId` 的外层类型校验走 [`Self::Param`]）。
    Info(String),
}

impl PeopleError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Add(inner) => fail_with(prefix::ADD, inner),
            Self::Move(inner) => fail_with(prefix::MOVE, inner),
            Self::Remove(inner) => fail_with(prefix::REMOVE, inner),
            Self::Info(inner) => fail_with(prefix::INFO, inner),
        }
    }
}

/// 本族**命令表**：`命令名 → (效果, 处理函数)`，[`dispatch`] 的唯一分派来源（T-128G / T-130A）。
///
/// `T-601c` 起表内**五条**（3 写 + 2 读）；写侧三条写待落地队列（[`CommandHandler::Write`]），
/// 读侧两条只读表并登记为 [`CommandHandler::Read`]。
pub(crate) const COMMANDS: &[(&str, CommandHandler)] = &[
    ("addPeopleXY", CommandHandler::Write(add_people_xy)),
    ("moveSinglePeople", CommandHandler::Write(move_single_people)),
    ("removePeople", CommandHandler::Write(remove_people)),
    ("getPeopleIdList", CommandHandler::Read(get_people_id_list)),
    ("getSinglePeopleInfo", CommandHandler::Read(get_single_people_info)),
];

/// 行人族协议入口：查 [`COMMANDS`] 表，命中则调该条 handler 返回 `Some(响应文本)`。
///
/// 其余命令一律 `None`，交回 `server::dispatch` 的兜底串。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    command_dispatch(COMMANDS, func, params, sim)
}

/// `addPeopleXY`（`socket/ClientRequest.java:1683-1699` + `ChangePedestrianState.java:31-39`）。
///
/// 成功 ⇒ 逐字 `添加行人成功`，且**只在待落地队列里多一条**（表不变）——
/// 原版是 `pendingAdds.add(...)`，落地发生在下一次 `Simulation.step()`（`Simulation.java:165-168`）。
///
/// 失败分两类（见 [`PeopleError`]）：外层解析 ⇒ `请求失败：<键名>…`（原版关连接，D3 改写）；
/// 族内重复 id ⇒ `添加行人失败：行人 {原始串} 已存在，无法重复生成`。
fn add_people_xy(params: &Value, sim: &mut Simulator) -> String {
    match place_person(params, sim) {
        Ok(()) => "添加行人成功".to_string(),
        Err(e) => e.render(),
    }
}

/// [`add_people_xy`] 的内层形态：先六个外层解析，再族内校验，最后入队。
///
/// 返回**未加前缀**的分类错误（见 [`PeopleError`]）；前缀只由 [`PeopleError::render`] 加一次。
///
/// ## 两个「解析后丢弃」的强制要求（票面「高不确定实现点」#4/#5）
///
/// - `peopleTypeId`：源码 `ClientRequest.java:1685` 解析该值，但 `processPendingAdds`
///   完全不使用它 ⇒ 本实现用 `int_param` **只做校验**、值丢弃。**不得**写进 `Person`。
/// - `z` / `angle`：源码 `:1688-1689` 解析（缺失/坏值 ⇒ 原版关连接），但 `processPendingAdds`
///   只用 `data[2]/data[3]`（= `x`/`y`）⇒ 加人后 `zCoordinate` 恒 `0.0`、`angle` 恒 `0.0`。
///   本实现同样只解析、丢弃。**不得**存进 `Person`（那是发明状态 + 无消费者的字段）。
fn place_person(params: &Value, sim: &mut Simulator) -> Result<(), PeopleError> {
    // 段 1：`peopleId` —— 只接受 JSON **字符串**（用户裁决 Q3-A：官方客户端恒发 `str(...)`），
    // 并在此处**早失败**地把字符串解析成 i32。原版对 `"p1"` 是入队后毒化每一步
    // `simulationStep`（`ChangePedestrianState.java:88` 的 `Integer.parseInt` 在 step 线程抛），
    // 本实现改成命令时刻报错 —— 免得一条手误永久毁掉该进程的行人子系统。
    let Some(raw_id) = params.get("peopleId").and_then(Value::as_str) else {
        return Err(PeopleError::Param("peopleId不是字符串类型".to_string()));
    };
    let Ok(id) = raw_id.parse::<i32>() else {
        return Err(PeopleError::Param("peopleId不是整数".to_string()));
    };
    // 段 2：`peopleTypeId` —— 解析面同 `Integer.parseInt(replaceAll("\\.0*$",""))`（`:1685`），
    // 值**丢弃**（源码不使用）。放在坐标之前：源码实参求值自左向右。
    //
    // 直调公共臂 [`int_param`]（**票 10 AC6**：原先那个只剩一行转发的私有包装是
    // Middle Man —— 1 个调用点、0 行为增量，已删）。本族的键名就是 `peopleTypeId`，
    // 错误串由公共臂按 key 拼成 `{key}不是数字类型` ⇒ 报文与转发层还在时**逐字相同**。
    //
    // ## 为什么本键与另五族同面（不是巧合）
    //
    // 原版是 `Integer.parseInt(clientRequestParameter.get("peopleTypeId").toString()
    // .replaceAll("\\.0*$",""))`（`socket/ClientRequest.java:1685`），而
    // `ClientRequest` 用 `TypeToken<Map<String,Object>>` 反序列化 ⇒ JSON 数字**恒为 `Double`**
    // ⇒ 文本由 `Double.toString` 定 ⇒ 它在 **`|v| >= 1e7`** 切科学计数法
    // （`1.0E7`），`replaceAll("\\.0*$","")` 对 `"1.0E7"` **不动**（`.0` 后面还跟着 `E7`）
    // ⇒ `parseInt` 抛。**另 30 处 `Integer.parseInt` 无例外**，同一个面
    // ⇒ 收窄必须落在公共 `int_param` 上，而不是各族各加一档。
    //
    // 窄修历史：M6 修复轮 1 / F1 曾在本族加一档私有收窄（判 `|v| >= 1e7`），因为当时公共臂的
    // 接受面是 `|v| <= i32::MAX`；**票 09b** 把公共语义按 TD-79 收窄到 `|v| < 1e7` 之后两者
    // 逐条重合 ⇒ 私有判据成了「窄修化石」（TD-51/64 同族），先降为一行转发、**票 10** 再删掉。
    //
    // 期望值来源（真 JRE 1.8.0_421 实测，非推演）：`9999999.0 → "9999999.0"` ⇒ 剥成
    // `"9999999"` ⇒ **通过**；`10000000.0 → "1.0E7"` ⇒ **抛**（切换点正是 `|v| = 1e7`，
    // 负数侧同理）。本族的边界回归由
    // `people_type_id_rejects_double_to_string_scientific_notation` 锁住（该测试未改一字，
    // 删掉转发层后仍全绿 —— 这就是「那一层零行为增量」的证据）。
    //
    // 该语句在原版位于 `FutureTask` **之前**（`:1690`），`addPeopleXY` 与
    // `handleClientRequest` 整段都无 try/catch ⇒ 异常逃出 ⇒ `ClientHandler` 只捕
    // `IOException` ⇒ **关连接、零响应**。按 D3 契约改写为 `请求失败：peopleTypeId不是数字类型`。
    let _people_type_id = int_param(params, "peopleTypeId").map_err(PeopleError::Param)?;
    // 段 3：四个坐标/角度参数，顺序 x → y → z → angle（源码 `:1686-1689`）。
    // `finite_f32_param` 复刻 `Float.parseFloat → float 形参 → 宽化 double` 的 **f32 窄化**，
    // 只对 `x`/`y` 保留结果，`z`/`angle` 解析后丢弃（见本函数文档）。
    let x = finite_f32_param(params, "x").map_err(PeopleError::Param)?;
    let y = finite_f32_param(params, "y").map_err(PeopleError::Param)?;
    let _z = finite_f32_param(params, "z").map_err(PeopleError::Param)?;
    let _angle = finite_f32_param(params, "angle").map_err(PeopleError::Param)?;

    // 段 4：族内校验 —— **只查已落地的表**，不查 pending（`ChangePedestrianState.java:35`
    // 的 `findPedestrianById` 遍历 `Simulation.pedestrians2`）⇒ 同一窗口两次 add(1) 都通过。
    // 回显用**原始字符串**（源码是字符串拼接 `"行人 " + peopleId + " 已存在…"`）：
    // 传 `"01"` 时报的是 `行人 01 已存在…`，而比较键是解析后的 i32。
    if sim.protocol_people_has_id(id) {
        return Err(PeopleError::Add(format!(
            "行人 {raw_id} 已存在，无法重复生成"
        )));
    }
    // 段 5：入队（**不落地**）。落地归 `Simulator::step()` 末尾的
    // `PeopleTable::process_pending`（原版 `Simulation.step:166`）。
    sim.protocol_people_push_add(id, x, y);
    Ok(())
}

/// `moveSinglePeople`（`socket/ClientRequest.java:1712-1728` + `ChangePedestrianState.java:41-49`）。
///
/// 成功 ⇒ 逐字 `移动行人成功`，且**只在 `pending_moves` 里多一条**（表不变）——
/// 位置与 velocity 在下一个 `simulationStep` 的末尾才写（`Simulation.step:168`）。
///
/// 失败分两类（见 [`PeopleError`]）：外层解析 ⇒ `请求失败：<键名>…`（原版关连接，D3 改写）；
/// 族内「不在路网中」⇒ `移动行人失败：行人 {原始串} 不在路网中`。
fn move_single_people(params: &Value, sim: &mut Simulator) -> String {
    match move_person(params, sim) {
        Ok(()) => "移动行人成功".to_string(),
        Err(e) => e.render(),
    }
}

/// [`move_single_people`] 的内层形态：先五个外层解析，再族内存在性校验，最后入队。
///
/// ## 与 `add` 的**三处不同**（不可复制粘贴改了就用）
///
/// 1. **没有 `peopleTypeId`**（原版形参表就没有这一项，`:1713-1717`）；
/// 2. **非整数 id 不早失败**（票面「高不确定实现点」#2）：`parse::<i32>` 失败与
///    「表内无该 id」走**同一个**分支，回显**原始串**（所以 `move("p1")` 报
///    `行人 p1 不在路网中` 而不是 `peopleId不是整数`）。原版的 `findPedestrianById`
///    对不可解析的串同样回 null ⇒ 报「不在路网中」；两条路在协议面上不可区分。
/// 3. `z` **解析后丢弃**（`:1716` 读了，但 moves 落地不用它，票面「高不确定实现点」#5）。
fn move_person(params: &Value, sim: &mut Simulator) -> Result<(), PeopleError> {
    // 段 1：`peopleId` —— 只接受 JSON **字符串**（Q3-A 的项目口径）；此处**不解析**。
    let Some(raw_id) = params.get("peopleId").and_then(Value::as_str) else {
        return Err(PeopleError::Param("peopleId不是字符串类型".to_string()));
    };
    // 段 2：`x` → `y` → `z` → `angle`，顺序同源码实参自左向右求值（`:1714-1717`）。
    // `x`/`y`/`angle` 保留（`angle` 落地时合成 velocity），`z` 丢弃。
    let x = finite_f32_param(params, "x").map_err(PeopleError::Param)?;
    let y = finite_f32_param(params, "y").map_err(PeopleError::Param)?;
    let _z = finite_f32_param(params, "z").map_err(PeopleError::Param)?;
    let angle = finite_f32_param(params, "angle").map_err(PeopleError::Param)?;

    // 段 3：族内存在性校验（**命令时刻**查已落地的表，pending 不可见）。
    // 解析失败与查不到合并成同一个分支（见本函数文档第 2 条）—— 回显**原始串**。
    let Ok(id) = raw_id.parse::<i32>() else {
        return Err(PeopleError::Move(format!("行人 {raw_id} 不在路网中")));
    };
    if !sim.protocol_people_has_id(id) {
        return Err(PeopleError::Move(format!("行人 {raw_id} 不在路网中")));
    }
    // 段 4：入队（不落地）。
    sim.protocol_people_push_move(id, x, y, angle);
    Ok(())
}

/// `removePeople`（`socket/ClientRequest.java:1740-1753` + `ChangePedestrianState.java:51-75`）。
///
/// 成功 ⇒ 逐字 `移除行人成功`，且**只在 `pending_removals` 里多一条**（表不变）。
///
/// **重复移除不报错**：源码只在 `pendingRemovals.contains(peopleId)` 为假时才入队
/// （`ChangePedestrianState.java:55-57`），第二次调用照旧返回成功串、只是不入队 ——
/// 本实现的去重在 [`PeopleTable::push_remove`] 内（按**原始字符串**判等，票面契约 B）。
fn remove_people(params: &Value, sim: &mut Simulator) -> String {
    match remove_person(params, sim) {
        Ok(()) => "移除行人成功".to_string(),
        Err(e) => e.render(),
    }
}

/// [`remove_people`] 的内层形态：一个字符串参数 + 族内存在性校验 + 入队（按原始串去重）。
///
/// 与 [`move_person`] 同款不对称：非整数 id **不早失败**，走「不在路网中」分支并回显原始串。
/// 内层串带**全角逗号**后缀 `，无法移除`（`ChangePedestrianState.java:53`）—— 与本族
/// 另两条（无后缀）不同，漏掉后缀或换成半角逗号都会被 AC4 抓到。
fn remove_person(params: &Value, sim: &mut Simulator) -> Result<(), PeopleError> {
    let Some(raw_id) = params.get("peopleId").and_then(Value::as_str) else {
        return Err(PeopleError::Param("peopleId不是字符串类型".to_string()));
    };
    let Ok(id) = raw_id.parse::<i32>() else {
        return Err(PeopleError::Remove(format!("行人 {raw_id} 不在路网中，无法移除")));
    };
    if !sim.protocol_people_has_id(id) {
        return Err(PeopleError::Remove(format!("行人 {raw_id} 不在路网中，无法移除")));
    }
    // 去重在状态层：**原始串**判等（`"1"` 与 `"01"` 是两条），重复入队静默忽略。
    sim.protocol_people_push_remove(raw_id.to_string());
    Ok(())
}

// ================================================================ 读侧（T-601c）

/// `getPeopleIdList`（`socket/ClientRequest.java:1764-1783` +
/// `…/ValueRetrieval/Impl/PedestrianValueRetrieval.java:24-31`）。
///
/// ## 返回 **Java `ArrayList.toString()` 文本**，不是 JSON
///
/// 源码 `return task.get().toString()`（`:1775`）—— `task.get()` 是 `ArrayList<String>`，
/// `.toString()` 就是 `AbstractCollection.toString()` ⇒ `[1, 2]`：元素**无引号**、
/// 分隔符是「逗号 + **恰好一个空格**」、空表 `[]`。本实现直接复用
/// [`proto_util::java_list`]（与 `detector_api::get_data_capture_id_list` 同一处口径）。
///
/// **判别力**：若误写成 `serde_json::to_string`（`["1","2"]` 带引号 / `[1,2]` 无空格）、
/// 或误用 `BTreeMap` 排序（`[1, 3]` 而非插入序 `[3, 1]`）、或空表写 `null` ⇒
/// `get_people_id_list_returns_java_list_text` 逐条红。
///
/// ## 顺序 = **插入序**
///
/// `Simulation.pedestrians2` 是 `ArrayList` 且本路网零内部行人（`<pedInputs/>` 等三者全空，
/// `CONSENSUS.md` §2.3）⇒ 落地序即入队序，`ids()` 直接就是这个顺序。
/// 重复 id **保留**（同一窗口两次 `add(1)` 落地成两条 ⇒ `[1, 1]`，源码不查 pending）。
///
/// ## 零解析：**没有** `获取行人列表失败：` 分支
///
/// 源码形参表为空（`:1764`），实现只遍历 `ArrayList` + `String.valueOf(Integer)`、
/// **抛不出异常** ⇒ `获取行人列表失败：`（`:1770`）不可达（`CONSENSUS.md` §1.3 第 1 行）。
/// 本函数因此**不读任何参数**（`_params` 仅占位以纳入统一 Read 表）—— 不拿 `&mut Simulator`
/// 即「只读」的类型级证据。
fn get_people_id_list(_params: &Value, sim: &Simulator) -> String {
    java_list(&sim.protocol_people_ids())
}

/// `getSinglePeopleInfo`（`ClientRequest.java:1785-1806` +
/// `PedestrianValueRetrieval.java:35-71`）。
///
/// 成功 ⇒ **Gson JSON**（`new Gson().toJson(task.get())`，`:1798`）；
/// 失败 ⇒ 分类错误经 [`PeopleError::render`] 加族前缀。
fn get_single_people_info(params: &Value, sim: &Simulator) -> String {
    match single_people_info_for(params, sim) {
        Ok(value) => value.to_string(),
        Err(e) => e.render(),
    }
}

/// [`get_single_people_info`] 的内层形态：**五段，顺序不可换**。
///
/// ```text
/// 1. peopleId：JSON 字符串？                        否 ⇒ 请求失败：peopleId不是字符串类型   (D3)
/// 2. parse::<i32>() 成功 且 表内找到首个同 id？      否 ⇒ 获取行人信息失败：行人{原始串}不在路网中
/// 3. attributes：是数组？（proto_util::string_list） 否 ⇒ 获取行人信息失败：attributes不是列表类型
///    全部元素是字符串？（同一函数内的全量预检）      否 ⇒ 获取行人信息失败：attributes中包含非字符串类型
/// 4. 逐属性 match 四白名单                         未知 ⇒ 获取行人信息失败：未知行人参数请求: {attr}
/// 5. 装配 serde_json 对象（空 attributes ⇒ {}）
/// ```
///
/// ## ⚠ 段 1 先于段 2 —— **与非机动车族正好相反**
///
/// `nmv_api` 的 `getSingleNonMotorInfo` 是「先 `nonMotorId` 缺失 → 再 `attributes` 形态」，
/// 而本族源码把**存在性**放在最前（`PedestrianValueRetrieval.java:35-38` 的
/// `findPedestrianById == null` 抛在 `:39` 的 `instanceof List` 之前）。
/// ⇒ `{peopleId:"9", attributes:"x"}` 报的是 `行人9不在路网中`，**不是** `attributes不是列表类型`。
/// 别照抄 nmv 的顺序。
///
/// ## 三个空格细节（逐字，全部有出处）
///
/// 1. 存在性串是 `行人{id}不在路网中` —— **id 两侧无空格**（`:37`），
///    与写侧三条 `行人 {id} …`（**两侧各一个空格**）不同族，不要互相「修正」；
/// 2. 回显的是 `peopleId` 的**原始字符串**（`"p1"` ⇒ `行人p1不在路网中`），
///    比较键才是解析后的 `i32`（`findPedestrianById:118-130` 的 `Integer.parseInt`）；
/// 3. 未知属性是 `未知行人参数请求: {attr}` —— **半角冒号 + 恰好一个空格**（`:69`）。
///
/// ## 四属性取值（`CONSENSUS.md` §1.1 表）
///
/// - `xCoordinate` / `yCoordinate` = [`round_double`]`(x, 4)` —— `Utils.roundDouble`，
///   **f64 + long 饱和**，不是 `round_float`（判别点 `1e9`：正确 `1000000000.0`，
///   误用给 `214748.36`）；
/// - `zCoordinate` 恒 `0.0`（`:98` 直接 `return 0.0`）；
/// - `angle` = 三态，见 [`person_angle`]。
///
/// ## 不实现的面（不可达，`CONSENSUS.md` §1.3）
///
/// 四个取值函数里的 `-Math.pow(2.0, 30.0)` 缺省坐标（`:78` / `:87` / `:96` / `:105`）
/// **不可达**：它们只被本函数调用，而本函数段 2 已做存在性校验 ⇒ 不实现、不造投机面。
fn single_people_info_for(params: &Value, sim: &Simulator) -> Result<Value, PeopleError> {
    // 段 1：`peopleId` 只接受 JSON 字符串（用户裁决 Q3-A 的项目口径；原版
    // `clientRequestParameter.get("peopleId").toString()` 对缺键是 NPE ⇒ 关连接，本仓 D3 改写）。
    let Some(raw_id) = params.get("peopleId").and_then(Value::as_str) else {
        return Err(PeopleError::Param("peopleId不是字符串类型".to_string()));
    };
    // 段 2：存在性 —— **先于** attributes 的任何形态校验。解析失败与查不到合并成同一个
    // 分支（源码 `findPedestrianById` 对不可解析串返回 null ⇒ 报「不在路网中」）。
    let person = match raw_id.parse::<i32>() {
        Ok(id) => sim.protocol_people_get(id),
        Err(_) => None,
    };
    let Some(person) = person else {
        return Err(PeopleError::Info(format!("行人{raw_id}不在路网中")));
    };
    // 段 3：`attributes` 两段（形态 → 全量预检）都由 attr_query 一处承担，
    // 且预检先于下面的属性装配（源码 `:43-45` 的 `allMatch` 在 `:51` 的迭代之前）。
    let attributes = attr_names(params, UnknownPolicy::Lazy).map_err(PeopleError::Info)?;
    // 段 4 + 段 5：逐属性装配。**不去重、不排序**（源码按给定顺序遍历；
    // 键序由 `serde_json::Map`（BTreeMap）决定 ⇒ 升序，属拒绝复刻 Gson 桶序的实现细节）。
    let mut result = serde_json::Map::new();
    for attribute in &attributes {
        let key = attribute.as_str();
        let value = match key {
            "xCoordinate" => round_double(person.x, 4),
            "yCoordinate" => round_double(person.y, 4),
            "zCoordinate" => 0.0,
            "angle" => person_angle(person),
            // 源码 `:69`：`"未知行人参数请求: " + attribute` —— 冒号后**恰好一个空格**。
            // 本族与原版其它族相反：未知属性**报错**，不得静默忽略。
            other => {
                return Err(PeopleError::Info(unknown_attr("行人", other)));
            }
        };
        result.insert(key.to_string(), Value::from(value));
    }
    Ok(Value::Object(result))
}

/// `getPeopleAngle`（`PedestrianValueRetrieval.java:102-116`）的**三态**回算。
///
/// ```text
/// velocity 非零（vx != 0 || vy != 0）        ⇒ atan2(vy, vx)
/// 否则 desiredVelocity 非零（dvx/dvy 同式）  ⇒ atan2(dvy, dvx)
/// 否则                                       ⇒ 0.0
/// ```
///
/// ## 必须写 Java 原式
///
/// `Math.atan2(y, x)` ⇒ Rust 的 `y.atan2(x)`（**参数顺序同 Java**，不是 `(x, y)`）；
/// `Math.toDegrees(r) = r * 180.0 / PI` ⇒ 手写该式，**不用** `f64::to_degrees()`
/// （后者是 `r * (180/PI)`，运算次序不同会差 1 ulp；`CONSENSUS.md` §1.1 的 ⚠）。
/// 最后 `Utils.roundDouble(·, 4)`。
///
/// ## 角度是**环绕**的（值域 `(-180, 180]`）
///
/// `moveSinglePeople{angle:270}` ⇒ velocity = `(cos270°·1.14, sin270°·1.14)` ⇒ 回读 `-90.0`，
/// **不是** `270.0`。这条由 `angle_is_recovered_by_atan2_and_wraps` 端到端锁住。
///
/// ## `dvx`/`dvy` 分支在这里**首次被读取**
///
/// 外部行人的 `desiredVelocity` 恒 `(0,0)`（`T-601b1/b2` 不写它）⇒ 该分支当前不可观测，
/// 但**结构必须写全**：它既是源码事实（`:108-113`），也是 `Person::dvx/dvy` 两个字段的
/// 唯一读取点 —— 少了它，这两个字段就是 `dead_code`，回收模块级 allow 会立刻被
/// `^warning:` 抓到来（票面「高不确定实现点」#5）。
fn person_angle(person: &Person) -> f64 {
    let (dx, dy) = if person.vx != 0.0 || person.vy != 0.0 {
        (person.vx, person.vy)
    } else if person.dvx != 0.0 || person.dvy != 0.0 {
        (person.dvx, person.dvy)
    } else {
        // 两路 velocity 都为零 ⇒ 0.0（`add` 之后、`move` 之前就是这个状态）
        return 0.0;
    };
    // `Math.toDegrees(Math.atan2(dy, dx))`，全程 `f64`（Java 的 `double`）
    let angle_rad = dy.atan2(dx);
    round_double(angle_rad * 180.0 / std::f64::consts::PI, 4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use serde_json::json;

    /// 空路网仿真器：本模块的命令只碰行人表，不需要任何路段/需求源。
    fn new_sim() -> Simulator {
        Simulator::new(Network::default(), 0.1)
    }

    /// 发一条命令并取回响应文本（未被认领即 panic，附命令名便于定位）。
    fn ask(sim: &mut Simulator, func: &str, params: Value) -> String {
        dispatch(func, &params, sim).unwrap_or_else(|| panic!("本票必须认领 {func}"))
    }

    /// 一条合法的 `addPeopleXY` 参数（六个必填键，形态 = 官方客户端
    /// `interface_socket.py:2951-2956`：`peopleId` 是字符串、坐标是 `float`）。
    fn legal_params() -> Value {
        json!({"peopleId": "1", "peopleTypeId": 1, "x": 10.5, "y": 20.25, "z": 0, "angle": 0})
    }

    /// 发一条 `addPeopleXY` 并返回响应串（简写，测试里高频）。
    fn add(sim: &mut Simulator, params: Value) -> String {
        ask(sim, "addPeopleXY", params)
    }

    /// 把合法参数里的某个键替换成给定值（`None` = 删掉该键）。
    fn with(sim: &mut Simulator, params: &Value, key: &str, value: Option<Value>) -> String {
        let mut p = params.clone();
        match value {
            Some(v) => {
                p[key] = v;
            }
            None => {
                p.as_object_mut().expect("对象").remove(key);
            }
        }
        add(sim, p)
    }

    // ---------------- T-601b2 的简写：移动 / 移除 ----------------

    /// 一条合法的 `moveSinglePeople` 参数（**五个**必填键：没有 `peopleTypeId`；
    /// 形态 = 官方客户端 `interface_socket.py:2960-2964`）。
    fn legal_move(id: &str) -> Value {
        json!({"peopleId": id, "x": 30.5, "y": 40.5, "z": 0, "angle": 270})
    }

    /// 发一条 `moveSinglePeople` 并返回响应串。
    fn mv(sim: &mut Simulator, params: Value) -> String {
        ask(sim, "moveSinglePeople", params)
    }

    /// 发一条 `removePeople`（唯一参数 `peopleId`）并返回响应串。
    fn rm(sim: &mut Simulator, id: &str) -> String {
        ask(sim, "removePeople", json!({"peopleId": id}))
    }

    /// 前置：`add(id, x, y)` + 一次 `step()`，使该人**已落地**（后续命令才看得到它）。
    fn land(sim: &mut Simulator, id: &str, x: f64, y: f64) {
        let p = json!({"peopleId": id, "peopleTypeId": 1, "x": x, "y": y, "z": 0, "angle": 0});
        assert_eq!(add(sim, p), "添加行人成功", "前置：{id} 必须加人成功");
        sim.step();
        assert!(sim.test_people().has_id(id.parse::<i32>().expect("前置 id 必须可解析")), "前置：{id} 必须已落地");
    }

    // ================================================================ AC1

    /// 验收 1（AC1）：`addPeopleXY` 返回**逐字** `添加行人成功`，且**命令时刻不落地**；
    /// 一次 `sim.step()` 之后表里恰好 1 人、id 为 1。
    ///
    /// 可失败性（两个方向都红，故这条同时是变异 B 与变异 H 的判据）：
    /// - 改成立即落地 ⇒ `len() == 0`（step 前）红；
    /// - 漏 `step()` 接线 ⇒ `len() == 1`（step 后）红。
    #[test]
    fn add_people_xy_returns_success_and_pends() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "成功串必须逐字如此");
        assert_eq!(sim.test_people().len(), 0, "命令时刻不得落地（原版只 push 进 pendingAdds）");
        assert!(sim.test_people().ids().is_empty(), "命令时刻 id 列表必须为空");

        sim.step();
        assert_eq!(sim.test_people().len(), 1, "一次 step 后必须落地 1 人");
        assert_eq!(sim.test_people().ids(), vec![1], "落地的 id 必须是解析后的 1");
    }

    // ================================================================ AC2

    /// 验收 2（AC2）：重复 id 的族内错串，**回显原始字符串**。
    ///
    /// `add("1")` → step → `add("1")` ⇒ `添加行人失败：行人 1 已存在，无法重复生成`；
    /// 再 `add("01")` ⇒ 同一形态但回显 `行人 01 `（**原始串**，比较键是 i32 的 1）。
    ///
    /// 可失败性：用解析后的 `1` 回显 ⇒ 第二条红；漏 `行人 {id} ` 两侧空格 ⇒ 两条都红；
    /// 把比较键写成字符串（`"01" != "1"`）⇒ 第二条回成功串 ⇒ 红。
    #[test]
    fn duplicate_after_landing_reports_exists() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "首次加人必须成功");
        sim.step();

        assert_eq!(
            add(&mut sim, legal_params()),
            "添加行人失败：行人 1 已存在，无法重复生成",
            "落地后的重复 id 必须报族内错串（id 两侧各一个空格）"
        );

        let mut p = legal_params();
        p["peopleId"] = json!("01");
        assert_eq!(
            add(&mut sim, p),
            "添加行人失败：行人 01 已存在，无法重复生成",
            "回显必须是**原始字符串** `01`（比较键仍是解析后的 1）"
        );
        assert_eq!(sim.test_people().ids(), vec![1], "两次失败都不得写入表");
    }

    // ================================================================ AC3

    /// 验收 3（AC3）：同一窗口两次 `add("1")` **都成功**，落地后表里两条 id=1。
    ///
    /// 源码结构后果：族内校验只查已落地的表（`ChangePedestrianState.java:35`），
    /// pending 不可见 ⇒ 第二次照旧入队。
    /// 可失败性：在 `push_add` 或族内校验处「顺手去重」⇒ `len()` 为 1 ⇒ 红。
    #[test]
    fn same_window_double_add_enqueues_both() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "第一次");
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "第二次也必须成功（pending 不可见）");
        sim.step();
        assert_eq!(sim.test_people().len(), 2, "两条都必须落地（不得去重）");
        assert_eq!(sim.test_people().ids(), vec![1, 1], "id 列表必须是 [1, 1]");
    }

    // ================================================================ AC4

    /// 验收 4（AC4）：外层解析失败一律 `请求失败：<键名>…`（D3 改写面），
    /// 且**会话存活**（末尾合法请求仍成功）。
    ///
    /// 期望值来源：`spec.md` §4.1 的解析顺序表（逐键逐形态列出）+ Q3-A 的两条自定串。
    /// 可失败性：缺键时 `unwrap` panic、漏掉某键（报出别人的键名）、
    /// 或把 `1e300` 静默存成 `inf` ⇒ 对应条红。
    #[test]
    fn outer_parse_errors_use_request_failed_prefix() {
        let mut sim = new_sim();
        let legal = legal_params();

        // peopleId：缺失 / 数字 / null / 布尔 / 数组 —— 都不是 JSON 字符串
        for bad in [None, Some(json!(1)), Some(json!(null)), Some(json!(true)), Some(json!(["1"]))] {
            assert_eq!(
                with(&mut sim, &legal, "peopleId", bad.clone()),
                "请求失败：peopleId不是字符串类型",
                "peopleId={bad:?} 必须报类型错"
            );
        }

        // peopleTypeId：缺失 / 字符串 / 半整值（`int_param` 的接受面：整值浮点才收）
        for bad in [None, Some(json!("abc")), Some(json!(1.5))] {
            assert_eq!(
                with(&mut sim, &legal, "peopleTypeId", bad.clone()),
                "请求失败：peopleTypeId不是数字类型",
                "peopleTypeId={bad:?} 必须报数字类型错"
            );
        }

        // x / y / z / angle：四键逐个，缺失与坏值各一
        for key in ["x", "y", "z", "angle"] {
            let want = format!("请求失败：{key}不是数字类型");
            assert_eq!(with(&mut sim, &legal, key, None), want, "{key} 缺失");
            assert_eq!(with(&mut sim, &legal, key, Some(json!("abc"))), want, "{key} 是字符串");
        }

        // 超 f32 范围（合法 JSON 数字，窄化后成 ±∞ ⇒ 必须在入口拒）
        assert_eq!(
            with(&mut sim, &legal, "x", Some(json!(1e300))),
            "请求失败：x不是数字类型",
            "1e300 窄化后是 inf ⇒ 必须按类型错误拒（不得静默存 inf）"
        );

        // D3 的**可失败性判据**：坏输入不毒化会话 ⇒ 末尾合法请求仍成功且落地
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "坏输入之后合法请求必须照常生效");
        sim.step();
        assert_eq!(sim.test_people().ids(), vec![1], "只有合法那一条落地");
    }

    /// AC4 的**接受面窄修**（M6 期末评审修复轮 1 / F1）：`peopleTypeId` 的 `|v| >= 1e7` 分叉。
    ///
    /// ## 分叉机理（**不是** i32 溢出，是 `Double.toString` 的科学计数法边界）
    ///
    /// 原版解析是
    /// `Integer.parseInt(clientRequestParameter.get("peopleTypeId").toString().replaceAll("\\.0*$",""))`
    /// （`socket/ClientRequest.java:1685`）；JSON 数字经 Gson 反序列化成 **`Double`** ⇒
    /// `Double.toString` 对 **`|v| >= 1e7`** 切科学计数法（`1.0E7`），`replaceAll("\\.0*$","")`
    /// 对 `"1.0E7"` **不动**（`\.0*$` 要求 `.0` 之后就是串尾，而这里跟着 `E7`）⇒
    /// `Integer.parseInt("1.0E7")` 抛 `NumberFormatException`。
    ///
    /// 该语句在 `FutureTask` **之前**（`:1690`），`addPeopleXY` 自身无 try/catch；
    /// `handleClientRequest` 整个方法体（`:54-272`）也没有 try/catch ⇒ 异常逃出 ⇒
    /// `ClientHandler` 只捕 `IOException` ⇒ **关连接、零响应**（不 return 成功串）。
    /// 按 D3 契约「原版关连接 ⇒ 本实现回 `请求失败：…`」⇒ 必须报数字类型错且**不得**入队。
    ///
    /// ## 期望值来源（实测，非推演）
    ///
    /// 用**原版运行时** JDK 8 实跑 `Double.toString` + `replaceAll` + `parseInt`：
    /// `9999999.0 → "9999999.0"`（通过）/ `10000000.0 → "1.0E7"`（抛）—— 切换点正是 `|v| = 1e7`，
    /// 负数侧按绝对值（`-10000000.0 → "-1.0E7"` 同样抛）。
    ///
    /// ## 可失败性
    ///
    /// 判据写成 `> 1e7`（边界侧漏）⇒ ① 的 `10_000_000` 条红；
    /// 只判正侧（负数侧漏）⇒ ① 的两条负数红；
    /// 判成 `abs() > i32::MAX as f64` 或干脆不判（= 窄修缺失）⇒ ① 五条全红；
    /// 误把界内 `9999999` 也拒（过窄）⇒ ② 两条红。
    #[test]
    fn people_type_id_rejects_double_to_string_scientific_notation() {
        // ① 超界侧：|v| >= 1e7 ⇒ 原版 parseInt 抛 ⇒ D3 改写为 `请求失败：`，且不得入队/进表
        for bad in [
            json!(10_000_000_i64),
            json!(12_345_678_i64),
            json!(2_147_483_647_i64),
            json!(-10_000_000_i64),
            json!(-2_147_483_648_i64),
        ] {
            let mut sim = new_sim();
            assert_eq!(
                with(&mut sim, &legal_params(), "peopleTypeId", Some(bad.clone())),
                "请求失败：peopleTypeId不是数字类型",
                "peopleTypeId={bad}：原版 Double.toString 是科学计数法 ⇒ parseInt 抛 ⇒ 关连接（D3: 请求失败）"
            );
            assert_eq!(sim.test_people().pending_counts(), (0, 0, 0), "peopleTypeId={bad} 不得入待落地队列");
            assert_eq!(sim.test_people().len(), 0, "peopleTypeId={bad} 不得进表");
            assert_eq!(id_list(&mut sim), "[]", "peopleTypeId={bad} 之后 getPeopleIdList 必须仍为空");
            sim.step();
            assert_eq!(sim.test_people().len(), 0, "peopleTypeId={bad}：step 落地之后也必须仍为空");
            assert_eq!(id_list(&mut sim), "[]", "peopleTypeId={bad}：落地之后列表仍必须为空");
        }

        // ② 界内侧：`9999999`（正负两侧）在原版是 `"9999999.0"`/`"-9999999.0"` ⇒ parseInt 通过
        //    ⇒ 必须**仍然成功**（防这次窄修把接受面改得过窄）
        for ok in [json!(9_999_999_i64), json!(-9_999_999_i64)] {
            let mut sim = new_sim();
            assert_eq!(
                with(&mut sim, &legal_params(), "peopleTypeId", Some(ok.clone())),
                "添加行人成功",
                "peopleTypeId={ok}：原版 toString 是 \"9999999.0\" ⇒ parseInt 通过 ⇒ 必须仍成功"
            );
            sim.step();
            assert_eq!(sim.test_people().len(), 1, "peopleTypeId={ok} 必须真的落地一人");
        }
    }

    // ================================================================ AC5

    /// 验收 5（AC5）：解析顺序 = `peopleId → peopleTypeId → x → y → z → angle`（**顺序判别**）。
    ///
    /// 每条都构造成「前一步坏、后一步也坏」：只有顺序正确才能报出前面那个键的错。
    /// 可失败性：把 `peopleTypeId` 提到 `peopleId` 之前、或把坐标解析挪到族内校验之后
    /// ⇒ 对应条红（不是「碰巧」——每组都同时缺/坏两个键）。
    #[test]
    fn parse_order_is_id_then_type_then_coords() {
        let mut sim = new_sim();

        // ① peopleId 缺 且 peopleTypeId 坏 ⇒ 报 peopleId
        assert_eq!(
            add(&mut sim, json!({"peopleTypeId": "abc"})),
            "请求失败：peopleId不是字符串类型",
            "peopleId 必须最先校验"
        );
        // ② peopleTypeId 缺 且 x 坏 ⇒ 报 peopleTypeId
        assert_eq!(
            add(&mut sim, json!({"peopleId": "1", "x": "abc"})),
            "请求失败：peopleTypeId不是数字类型",
            "peopleTypeId 必须紧接 peopleId，先于坐标"
        );
        // ③ x 缺 且 y 坏 ⇒ 报 x
        assert_eq!(
            add(&mut sim, json!({"peopleId": "1", "peopleTypeId": 1, "y": "bad"})),
            "请求失败：x不是数字类型",
            "x 必须最先于 y"
        );
        // ④ y 缺 且 z 坏 ⇒ 报 y
        assert_eq!(
            add(&mut sim, json!({"peopleId": "1", "peopleTypeId": 1, "x": 1, "z": "bad"})),
            "请求失败：y不是数字类型",
            "y 必须最先于 z"
        );
        // ⑤ z 缺 且 angle 坏 ⇒ 报 z
        assert_eq!(
            add(
                &mut sim,
                json!({"peopleId": "1", "peopleTypeId": 1, "x": 1, "y": 2, "angle": "bad"})
            ),
            "请求失败：z不是数字类型",
            "z 必须最先于 angle"
        );
        // ⑥ 六个全坏 ⇒ 恰好报第一个（peopleId）
        assert_eq!(
            add(&mut sim, json!({"peopleId": 9, "peopleTypeId": "x", "x": "x", "y": "x", "z": "x", "angle": "x"})),
            "请求失败：peopleId不是字符串类型",
            "全坏时必须只报第一个"
        );
    }

    // ================================================================ AC6

    /// 验收 6（AC6，Q3-A）：`peopleId` 非整数**早失败**；可解析串（含前导零、负号）放行。
    ///
    /// 可失败性：走「照抄毒化」（入队后在 step 里 `parse`）⇒ 前四例返回成功串 ⇒ 红；
    /// 把 `"01"` / `"-3"` 也拒掉 ⇒ 后两例红。
    #[test]
    fn non_integer_people_id_is_early_failure() {
        let mut sim = new_sim();
        for bad in ["p1", "", "1.0", " 1"] {
            let mut p = legal_params();
            p["peopleId"] = json!(bad);
            assert_eq!(
                add(&mut sim, p),
                "请求失败：peopleId不是整数",
                "peopleId={bad:?} 必须在命令时刻早失败（原版是入队后毒化每一步 step）"
            );
        }
        assert_eq!(sim.test_people().len(), 0, "四个坏 id 都不得入队");
        sim.step();
        assert_eq!(sim.test_people().len(), 0, "毒化的 pending 不得存在（step 后仍空）");

        // `"01"` ⇒ 1（前导零不是另一种 id）
        let mut p = legal_params();
        p["peopleId"] = json!("01");
        assert_eq!(add(&mut sim, p), "添加行人成功", "\"01\" 必须放行");
        sim.step();
        assert_eq!(sim.test_people().ids(), vec![1], "\"01\" 落地后是 1");

        // `"-3"` ⇒ -3（负 id 也合法：原版 `Integer.parseInt` 面）
        let mut p = legal_params();
        p["peopleId"] = json!("-3");
        assert_eq!(add(&mut sim, p), "添加行人成功", "\"-3\" 必须放行");
        sim.step();
        assert_eq!(sim.test_people().ids(), vec![1, -3], "负 id 原样落地");
    }

    // ================================================================ AC1（b2：move 成功 + 落地时机）

    /// 验收 AC1（T-601b2）：`moveSinglePeople` 返回逐字 `移动行人成功`，**命令时刻不改表**，
    /// 一次 `sim.step()` 之后 `x/y` 才变成命令值。
    ///
    /// 可失败性：立即写位置 ⇒ `step 前仍 10.5/20.25` 红；漏 moves 段 ⇒ 最后一条红。
    #[test]
    fn move_returns_success_and_applies_after_step() {
        let mut sim = new_sim();
        land(&mut sim, "1", 10.5, 20.25);

        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功", "成功串必须逐字如此");
        {
            let p = sim.test_people().get(1).expect("id=1 在表内");
            assert_eq!(
                (p.x, p.y),
                (10.5, 20.25),
                "命令时刻不得改表（原版只 push 进 pendingMoves）"
            );
            assert_eq!(sim.test_people().pending_counts(), (0, 0, 1), "moves 队列必须多一条");
        }

        sim.step();
        let p = sim.test_people().get(1).expect("id=1 仍在表内");
        assert_eq!((p.x, p.y), (30.5, 40.5), "一次 step 后坐标必须变成命令值");
    }

    // ================================================================ AC2（b2：move 错串）

    /// 验收 AC2（T-601b2）：`moveSinglePeople` 的族内错串 —— **两侧空格** 且回显**原始串**；
    /// 非整数 id **不早失败**（与 `add` 不同）；`"01"` 能命中表内 id=1。
    ///
    /// 可失败性：复用 `add` 的 `peopleId不是整数` 早失败 ⇒ 第二条红；漏两侧空格 ⇒ 第一条红。
    #[test]
    fn move_missing_person_reports_spaces_and_raw_id() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        assert_eq!(
            mv(&mut sim, legal_move("9")),
            "移动行人失败：行人 9 不在路网中",
            "id 不存在：id 两侧各一个空格"
        );
        assert_eq!(
            mv(&mut sim, legal_move("p1")),
            "移动行人失败：行人 p1 不在路网中",
            "非整数 id **不早失败**，按「不在路网中」并回显原始串"
        );
        // 前导零能命中表内 id=1（比较键是解析后的 i32）
        assert_eq!(mv(&mut sim, legal_move("01")), "移动行人成功", "\"01\" 必须命中 id=1");
        sim.step();
        assert_eq!(
            sim.test_people().get(1).expect("id=1").x,
            30.5,
            "\"01\" 的移动必须真的落到 id=1 上"
        );
        // `peopleId` 非字符串 ⇒ D3 的解析错（不是族内错）
        let mut p = legal_move("1");
        p["peopleId"] = json!(1);
        assert_eq!(mv(&mut sim, p), "请求失败：peopleId不是字符串类型", "非字符串 id 走解析错");
    }

    // ================================================================ AC3（b2：remove 成功 + 串去重）

    /// 验收 AC3（T-601b2）：`removePeople` 成功串 + **按原始字符串**去重。
    ///
    /// 场景 1：同窗口两次 `remove("1")` ⇒ 两次都回成功串、队列只有 1 条（源码只不入队第二次）；
    /// 场景 2：表内两个 id=1 时 `remove("1")` + `remove("01")` ⇒ 队列 2 条（原始串判等）。
    ///
    /// 可失败性：按**解析 id** 去重 ⇒ 场景 2 队列变 1 ⇒ 红（变异 I）。
    #[test]
    fn remove_returns_success_and_string_dedupes() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        // 场景 1：同窗口重复移除同一原始串
        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "首次移除");
        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "重复移除也必须回成功串（源码不报错）");
        assert_eq!(
            sim.test_people().pending_counts(),
            (0, 1, 0),
            "两次 remove(\"1\") 只能入队 1 条（按原始串去重）"
        );
        sim.step();
        assert_eq!(sim.test_people().len(), 0, "落地后该人被删");

        // 场景 2：表内两个 id=1（同窗口两次 add 才能都成功 —— 落地一次后第二次会被挡下）
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "同窗口第一次 add(1)");
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "同窗口第二次 add(1) 也成功");
        sim.step();
        assert_eq!(sim.test_people().ids(), vec![1, 1], "前置：两个 id=1 已落地");

        assert_eq!(rm(&mut sim, "1"), "移除行人成功");
        assert_eq!(rm(&mut sim, "01"), "移除行人成功", "\"01\" 也命中 id=1");
        assert_eq!(
            sim.test_people().pending_counts(),
            (0, 2, 0),
            "\"1\" 与 \"01\" 是两条（按原始字符串判等，不是按解析后的 id）"
        );
        sim.step();
        assert!(sim.test_people().ids().is_empty(), "两条移除各删掉一个 ⇒ 表空");
    }

    // ================================================================ AC4（b2：remove 错串）

    /// 验收 AC4（T-601b2）：`removePeople` 的族内错串带**全角逗号 + `无法移除`**后缀；
    /// 非整数 id 与 move 同款（不早失败、回显原始串）。
    ///
    /// 可失败性：漏 `，无法移除` 后缀 / 用半角逗号 ⇒ 两条都红。
    #[test]
    fn remove_missing_person_reports_cannot_remove() {
        let mut sim = new_sim();
        assert_eq!(rm(&mut sim, "9"), "移除行人失败：行人 9 不在路网中，无法移除");
        assert_eq!(rm(&mut sim, "p1"), "移除行人失败：行人 p1 不在路网中，无法移除");
        assert_eq!(sim.test_people().pending_counts(), (0, 0, 0), "两条失败都不得入队");

        let mut p = json!({"peopleId": 1});
        p["peopleId"] = json!(1);
        assert_eq!(
            ask(&mut sim, "removePeople", p),
            "请求失败：peopleId不是字符串类型",
            "非字符串 id 走解析错"
        );
    }

    // ================================================================ AC5（b2：三队列时序三对照）

    /// 验收 AC5①（T-601b2）：同窗口 `move(1)` + `remove(1)` ⇒ 两个响应都是成功串
    /// （move 在**命令时刻**人还在），下一步 removals 先删人 ⇒ moves **静默跳过**、表空。
    ///
    /// 可失败性：`move` 改成「查 pending」⇒ 第一个响应变成 `不在路网中` ⇒ 红
    /// （这条锁的是**命令时刻校验只看表**，与队列落地顺序无关 —— 后者由
    /// `people.rs::removals_land_before_moves_so_moves_hit_the_survivor` 锁）。
    #[test]
    fn move_then_remove_in_same_window_moves_are_skipped() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        // 同一窗口：先 move 再 remove（两条命令之间**不** step）
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功", "move 时刻人还在表内");
        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "remove 时刻人还在表内");
        assert_eq!(sim.test_people().pending_counts(), (0, 1, 1), "前置：两队列各 1 条");

        sim.step();
        assert_eq!(
            sim.test_people().len(),
            0,
            "removals 先落地删人 ⇒ moves 找不到人、静默跳过；表必须空"
        );
        assert_eq!(sim.test_people().pending_counts(), (0, 0, 0), "两队列都被消化");
    }

    /// 验收 AC5②（T-601b2）：同窗口 `remove(1)` + `add(1)` ⇒ `add` 报 `已存在`
    /// （remove 尚未落地 ⇒ 表里人还在）。
    ///
    /// 可失败性：让 `add` 的族内校验查 pending（把 remove 算作「已不存在」）⇒ 返回成功串 ⇒ 红。
    #[test]
    fn remove_then_add_in_same_window_add_reports_exists() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        assert_eq!(rm(&mut sim, "1"), "移除行人成功");
        assert_eq!(
            add(&mut sim, legal_params()),
            "添加行人失败：行人 1 已存在，无法重复生成",
            "remove 未落地 ⇒ add 仍看到表里的人（命令时刻只查表）"
        );

        sim.step();
        assert_eq!(sim.test_people().len(), 0, "remove 落地、add 未入队 ⇒ 表空");
    }

    /// 验收 AC5③（T-601b2）：同窗口 `add(1)` + `move(1)` ⇒ `move` 报 `不在路网中`
    /// （add 未落地 ⇒ 表里还没有人）。
    ///
    /// 可失败性：让 move 的存在性校验查 pending ⇒ 返回成功串 ⇒ 红。
    #[test]
    fn add_then_move_in_same_window_move_reports_missing() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功");
        assert_eq!(
            mv(&mut sim, legal_move("1")),
            "移动行人失败：行人 1 不在路网中",
            "add 未落地 ⇒ move 看不到人（pending 不可见）"
        );

        sim.step();
        let p = sim.test_people().get(1).expect("add 已落地");
        assert_eq!((p.x, p.y), (10.5, 20.25), "move 未入队 ⇒ 坐标仍是 add 的落地值");
    }

    // ================================================================ AC6（b2：velocity 三角）

    /// 验收 AC6（T-601b2）：moves 落地的 velocity 用 **Java 三角原式**、幅度 = `speed=1.14`。
    ///
    /// 期望值来自**独立 oracle**（Python `math.cos/sin/hypot`，与 Rust 无共享代码）：
    /// `angle=0 ⇒ (1.14, 0.0)`（逐位）；`angle=270 ⇒ (-2.0941460265419738e-16, -1.14)`、
    /// `hypot = 1.14`（1e-12 容差）。`angle=270` 的 `vx` **不是**恰好 0 —— `270/180*PI`
    /// 在 f64 里不是精确的 `3π/2`，故 `cos` 给 1e-16 量级小量（正是「原式被照抄」的痕迹）。
    ///
    /// 可失败性：漏乘 `speed` ⇒ `hypot` 得 1.0 ⇒ 红；`sin`/`cos` 写反 ⇒ `angle=0` 的 `vx` 红。
    #[test]
    fn move_sets_velocity_with_java_trig() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        // ① angle = 0 ⇒ (1.14, 0.0) 逐位
        let mut p = legal_move("1");
        p["angle"] = json!(0);
        assert_eq!(mv(&mut sim, p), "移动行人成功");
        sim.step();
        {
            let person = sim.test_people().get(1).expect("id=1");
            assert_eq!(person.vx, 1.14, "angle=0 ⇒ vx 必须**逐位**等于 speed（漏乘 speed 会给 1.0）");
            assert_eq!(person.vy, 0.0, "angle=0 ⇒ vy 必须逐位为 0（sin/cos 写反会给 -1.14）");
            assert_eq!(person.speed, 1.14, "speed 必须恒 1.14（Pedestrian.java:142）");
        }

        // ② angle = 270 ⇒ 独立 oracle 值（容差 1e-12）
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功");
        sim.step();
        {
            let person = sim.test_people().get(1).expect("id=1");
            assert!(
                (person.vx - (-2.0941460265419738e-16)).abs() < 1e-12,
                "angle=270 ⇒ vx ≈ -2.0941460265419738e-16（cos 的 1e-16 量级小量），实得 {}",
                person.vx
            );
            assert!(
                (person.vy - (-1.14)).abs() < 1e-12,
                "angle=270 ⇒ vy ≈ -1.14，实得 {}",
                person.vy
            );
            let magnitude = person.vx.hypot(person.vy);
            assert!(
                (magnitude - 1.14).abs() < 1e-12,
                "幅度必须等于 speed=1.14（漏乘 speed 会给 1.0），实得 {magnitude}"
            );
        }
    }

    // ================================================================ AC7（b2：复位三队列）

    /// 验收 AC7（T-601b2，Q4-A）：混合 `add`/`step`/`move`/`remove` 之后 `sim.reset()`
    /// ⇒ 表空 **且三个 pending 队列全空**。
    ///
    /// 可失败性：`reset()` 的整对象重建只复位部分字段、漏掉某个 pending 队列 ⇒
    /// `pending_counts()` 非 `(0,0,0)` ⇒ 红（尤其 `moves` 漏清时没有第二处可观测 ——
    /// 它不新建任何行）。
    ///
    /// **命名（T-125D）**：原名 `clear_clears_table_and_all_pending`——`PeopleTable::clear()`
    /// 已随本票删除（零生产调用点），名字里的 `clear` 会指向不存在的方法。本测试一直走的是
    /// `sim.reset()`，改名后名实一致。
    #[test]
    fn reset_clears_table_and_all_pending() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);
        // 三队列各留一条未消化的（`add` 用新 id=2，否则会被「已存在」挡下）
        let mut p2 = legal_params();
        p2["peopleId"] = json!("2");
        assert_eq!(add(&mut sim, p2), "添加行人成功", "前置：pending_adds 有 1 条");
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功", "前置：pending_moves 有 1 条");
        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "前置：pending_removals 有 1 条");
        assert_eq!(sim.test_people().pending_counts(), (1, 1, 1), "前置：三队列各 1 条");

        sim.reset();
        assert_eq!(sim.test_people().len(), 0, "reset 后表必须空");
        assert!(!sim.test_people().has_id(1), "reset 后按 id 也查不到");
        assert_eq!(sim.test_people().pending_counts(), (0, 0, 0), "reset 后三个 pending 队列必须全空");

        // 关键一步：再走一步 —— 任何漏清的队列都会在这里露出（add 复活 / remove 误删）
        sim.step();
        assert_eq!(sim.test_people().len(), 0, "reset 之后 pending 不得复活");
    }

    // ================================================================ AC2/AC4 补（解析顺序）

    /// 契约 A/B 的**解析顺序**：`move`/`remove` 与 `add` 不同（无 `peopleTypeId`），且
    /// `peopleId` 永远最先校验；每组都构造成「前一步坏、后一步也坏」，只有顺序正确才报得出。
    ///
    /// 可失败性：`peopleId` 挪到坐标之后 ⇒ ①红；`x`/`y` 对调 ⇒ ②红；给 `move` 加
    /// `peopleTypeId` 校验 ⇒ ④红（源码形参表里没有它）。
    #[test]
    fn move_and_remove_parse_order() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        // ① peopleId 缺 且 x 坏 ⇒ 报 peopleId
        assert_eq!(
            ask(&mut sim, "moveSinglePeople", json!({"x": "bad"})),
            "请求失败：peopleId不是字符串类型",
            "peopleId 必须最先校验"
        );
        // ② x 缺 且 y 坏 ⇒ 报 x
        assert_eq!(
            mv(&mut sim, json!({"peopleId": "1", "y": "bad"})),
            "请求失败：x不是数字类型",
            "x 必须先于 y"
        );
        // ③ z 缺 且 angle 坏 ⇒ 报 z
        assert_eq!(
            mv(&mut sim, json!({"peopleId": "1", "x": 1, "y": 2, "angle": "bad"})),
            "请求失败：z不是数字类型",
            "z 必须先于 angle"
        );
        // ④ angle 缺失（其余全给）⇒ 报 angle；且**没有** peopleTypeId 校验
        assert_eq!(
            mv(&mut sim, json!({"peopleId": "1", "x": 1, "y": 2, "z": 0})),
            "请求失败：angle不是数字类型",
            "move 只有五个参数（无 peopleTypeId）"
        );
        // ⑤ 超 f32 范围 ⇒ 类型错（与 add 同口径）
        assert_eq!(
            mv(&mut sim, json!({"peopleId": "1", "x": 1e300, "y": 2, "z": 0, "angle": 0})),
            "请求失败：x不是数字类型",
            "1e300 窄化成 inf ⇒ 必须拒"
        );
        // ⑥ remove 只需要 peopleId：多余参数不影响
        assert_eq!(
            ask(&mut sim, "removePeople", json!({"peopleId": "1", "x": "bad"})),
            "移除行人成功",
            "remove 只读 peopleId（其余键忽略）"
        );
    }

    // ================================================================ AC8（认领边界）
    /// 验收 8（AC8·1/3，T-601b2）：三条**写**命令全部认领；其它族一律 `None`。
    ///
    /// 可失败性：漏认领 `move`/`remove` ⇒ 走 `server::dispatch` 的 `请求失败：未实现 …` 兜底
    /// ⇒ 第一段红。
    ///
    /// > `T-601c` 起读侧两条**也**被认领（见 `dispatch_claims_all_five_people_commands`）
    /// > ⇒ 本测试的 `None` 清单里已删掉 `getPeopleIdList` / `getSinglePeopleInfo`。
    #[test]
    fn dispatch_claims_all_three_people_write_commands() {
        let mut sim = new_sim();
        assert_eq!(
            dispatch("addPeopleXY", &legal_params(), &mut sim),
            Some("添加行人成功".to_string()),
            "addPeopleXY 必须认领"
        );
        // 三条写命令的认领：move / remove 需先有人（族内存在性校验在命令时刻）
        sim.step();
        assert_eq!(
            dispatch("moveSinglePeople", &legal_move("1"), &mut sim),
            Some("移动行人成功".to_string()),
            "moveSinglePeople 必须认领"
        );
        assert_eq!(
            dispatch("removePeople", &json!({"peopleId": "1"}), &mut sim),
            Some("移除行人成功".to_string()),
            "removePeople 必须认领"
        );

        for func in [
            // 其它族
            "addObstacle",
            "getEdgeIdList",
            "getSimulationTime",
            "removeNonMotor",
            // 未知 / 空
            "addPeopleXYX",
            "removePeopleX",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本族");
        }
    }

    // ================================================== T-601c 读侧：简写与 oracle

    /// 发一条 `getPeopleIdList` 并返回**原始响应文本**（零参数：源码形参表为空）。
    fn id_list(sim: &mut Simulator) -> String {
        ask(sim, "getPeopleIdList", json!({}))
    }

    /// 发一条 `getSinglePeopleInfo` 并返回**原始响应文本**（JSON 或族内错串）。
    fn info(sim: &mut Simulator, id: &str, attributes: Value) -> String {
        ask(
            sim,
            "getSinglePeopleInfo",
            json!({"peopleId": id, "attributes": attributes}),
        )
    }

    /// 把一条读响应解析成 `serde_json::Value`（期望是对象）。
    fn info_object(sim: &mut Simulator, id: &str, attributes: Value) -> Value {
        let resp = info(sim, id, attributes);
        serde_json::from_str(&resp).unwrap_or_else(|e| panic!("必须是 JSON（得到 {resp:?}）：{e}"))
    }

    // ================================================================ AC1

    /// 验收 AC1（T-601c）：`getPeopleIdList` 返回 **Java `ArrayList.toString()` 文本**，
    /// 且顺序 = **插入序**、重复 id 保留。
    ///
    /// 期望值取自协议契约（`AbstractCollection.toString()`），**不由实现重算**：
    /// 空表 `[]`；`add(3)`+`add(1)` ⇒ `[3, 1]`（**不是**升序 `[1, 3]`）；同窗口双 `add(1)`
    /// ⇒ `[1, 1]`（**不是** `[1]`）。元素无引号、分隔符是「逗号 + 恰好一个空格」。
    ///
    /// 可失败性：用 `serde_json` 序列化 ⇒ `["3","1"]`（带引号）⇒ 红；用 `BTreeMap` /
    /// 排序 ⇒ `[1, 3]` ⇒ 红；空表写 `null` ⇒ 红；对重复 id 去重 ⇒ `[1]` ⇒ 红。
    #[test]
    fn get_people_id_list_returns_java_list_text() {
        let mut sim = new_sim();
        assert_eq!(id_list(&mut sim), "[]", "空表必须是 `[]`（不是 `null`、不是 `[] ` 带空格）");

        // 插入序 ≠ 升序：先 add("3")、后 add("1")
        let mut p3 = legal_params();
        p3["peopleId"] = json!("3");
        assert_eq!(add(&mut sim, p3), "添加行人成功", "前置：加 3");
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "前置：加 1");
        sim.step();

        let resp = id_list(&mut sim);
        assert_eq!(resp, "[3, 1]", "必须是**插入序** [3, 1]（排序实现会给 [1, 3]）");
        assert!(!resp.contains('"'), "元素不得带引号（带引号即 JSON 字符串数组）：{resp}");
        // 机器判据：把它当 `Vec<String>` 反序列化必须失败（`["3","1"]` 会成功）
        assert!(
            serde_json::from_str::<Vec<String>>(&resp).is_err(),
            "不得是 JSON 字符串数组：{resp}"
        );
        // 逗号后恰好一个空格：`[3, 1]` 的 `, ` 出现 1 次且不存在 `,` 后跟两个空格
        assert_eq!(resp.matches(", ").count(), 1, "分隔符必须是「逗号 + 一个空格」：{resp}");
        assert!(!resp.contains(",  "), "不得有两个空格：{resp}");

        // 同窗口双 add("1") ⇒ 落地两条同 id ⇒ `[1, 1]`（读侧只读表、不去重）
        let mut sim2 = new_sim();
        assert_eq!(add(&mut sim2, legal_params()), "添加行人成功");
        assert_eq!(add(&mut sim2, legal_params()), "添加行人成功", "同窗口第二次也成功（pending 不可见）");
        sim2.step();
        assert_eq!(id_list(&mut sim2), "[1, 1]", "重复 id 必须保留（[1, 1]，不是 [1]）");
    }

    // ================================================================ AC2

    /// 验收 AC2（T-601c）：**pending 边界**在列表上端到端可观测。
    ///
    /// 时序：`add` ⇒ 列表仍空（命令时刻不落地）→ `step` ⇒ 可见 → `remove` ⇒ 仍可见
    /// （remove 也没落地）→ `step` ⇒ 消失。
    ///
    /// > **口径说明**：票面写「socket 层」。`src/server.rs` 在本票文件范围内是**只读**，
    /// > 其 `dispatch(req, &SharedSim)` 是私有函数、无法从本模块测试调用 ⇒ 本测试落在
    /// > **`people_api::dispatch` 层**，即 `server::dispatch:246` 的那一行
    /// > `.or_else(|| crate::people_api::dispatch(...))` 直接委托到的同一函数。
    /// > 「路由通」由既有 `server::routes_people_command_to_people_api` 承担，
    /// > 「真 TCP 端到端」由 `tools/proto_smoke.py`（独立第三方断言）承担。
    ///
    /// 可失败性：`add` 立即落地 ⇒ 第 2 条红；`remove` 在命令时刻就删 ⇒ 第 5 条红；
    /// 读侧去看 pending ⇒ 第 2 条红。
    #[test]
    fn pending_boundary_add_then_list() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "前置：加人入队");
        assert_eq!(id_list(&mut sim), "[]", "add 命令时刻未落地 ⇒ 列表必须仍空（读侧只读表）");

        sim.step();
        assert_eq!(id_list(&mut sim), "[1]", "step 落地后才可见");

        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "前置：移除入队");
        assert_eq!(id_list(&mut sim), "[1]", "remove 命令时刻未落地 ⇒ 列表必须仍可见");
        assert_eq!(sim.test_people().pending_counts(), (0, 1, 0), "前置：removals 队列 1 条");

        sim.step();
        assert_eq!(id_list(&mut sim), "[]", "step 后移除落地 ⇒ 列表空");
    }

    // ================================================================ AC3

    /// 验收 AC3（T-601c，**Critical**）：四属性 + **双数值判别点**。
    ///
    /// 两个判别点都刻意落在「correct/wrong 两侧分歧带」上：
    ///
    /// | 属性 | 输入 | 正确（`round_double` + f32 窄化） | 错误实现给 |
    /// |---|---|---|---|
    /// | `xCoordinate` | `1000000.05` | **`1000000.0625`** | 漏 `as f32` 窄化 ⇒ `1000000.05` |
    /// | `yCoordinate` | `1e9` | **`1000000000.0`** | 误用 `round_float` ⇒ `214748.36` |
    ///
    /// 期望值来自**独立 oracle**（Python `math.floor(x+0.5)` 复算 Java `Utils.roundDouble`，
    /// `.scratch/m6-people-nmv/tmp/oracle_T-601c_round.py`，与 Rust 无共享代码）：
    /// `1000000.05 ⇒ f32 1000000.0625 ⇒ round_double 1000000.0625`、
    /// `1e9 ⇒ f32 1000000000.0 ⇒ round_double 1000000000.0 / round_float 214748.359375`。
    ///
    /// `zCoordinate` 恒 `0.0`；`add` 之后 velocity 与 desiredVelocity 都为零 ⇒ `angle == 0.0`。
    ///
    /// 可失败性：`y` 用 `round_float` ⇒ 第 2 断言红；`x` 漏窄化 ⇒ 第 1 断言红；
    /// `z` 断言用**非零入参** `z=12345` ⇒ 若实现把入参 `z` 存进状态、`zCoordinate` 回读它，
    /// 第 3 断言红（`add`/`move` 都是「解析 `z` 后丢弃」，见 `place_person` / `move_person`）；
    /// 键集合多/少一个 ⇒ 键断言红。
    #[test]
    fn four_attributes_use_round_double_and_f32_narrowing() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p["x"] = json!(1_000_000.05);
        p["y"] = json!(1e9);
        // `z` 给一个**非零**值：`zCoordinate` 恒 0.0 才因此有判别力
        // （入参保真则 0.0 与 12345.0 可分；见本测试的「可失败性」条）。
        p["z"] = json!(12345);
        assert_eq!(add(&mut sim, p), "添加行人成功", "前置：加人（大坐标不得被拒，`CONSENSUS.md` §1.3 第 3 行）");
        sim.step();

        let resp = info(
            &mut sim,
            "1",
            json!(["xCoordinate", "yCoordinate", "zCoordinate", "angle"]),
        );
        let v: Value = serde_json::from_str(&resp).unwrap_or_else(|e| panic!("必须是 JSON：{e}，得到 {resp:?}"));
        let obj = v.as_object().expect("必须是 JSON 对象");

        // 键集合恰四属性（`serde_json::Map` 是 BTreeMap ⇒ 升序，但**键序非契约**，这里排序后比集合）
        let mut keys: Vec<&str> = obj.keys().map(String::as_str).collect();
        keys.sort_unstable();
        assert_eq!(
            keys,
            vec!["angle", "xCoordinate", "yCoordinate", "zCoordinate"],
            "键集合必须恰为四属性，实得 {resp}"
        );

        assert_eq!(
            obj["xCoordinate"].as_f64(),
            Some(1_000_000.0625),
            "xCoordinate 必须是 f32 窄化后的 1000000.0625（漏 `as f32` 会给 1000000.05）：{resp}"
        );
        assert_eq!(
            obj["yCoordinate"].as_f64(),
            Some(1_000_000_000.0),
            "yCoordinate 必须是 round_double 的 1e9（误用 round_float 会给 214748.36）：{resp}"
        );
        assert_eq!(obj["zCoordinate"].as_f64(), Some(0.0), "zCoordinate 恒 0.0（源码 `:98` 直接 return 0.0）");
        assert_eq!(
            obj["angle"].as_f64(),
            Some(0.0),
            "add 之后两路 velocity 都为零 ⇒ angle 必须 0.0"
        );
        // 文本层复核：serde_json 与 Gson 在 |v| ∈ [1e-3, 1e7) 之外允许文本分叉，
        // 但 `1e9` 这一档两者同形 ⇒ 直接钉 `1000000000.0`（不是 `1.0E9`、不是 214748.36）
        assert!(
            resp.contains("\"yCoordinate\":1000000000.0"),
            "yCoordinate 文本必须是 1000000000.0，实得 {resp}"
        );
    }

    // ================================================================ AC4

    /// 验收 AC4（T-601c）：`angle` 由 **`atan2` 反算**且**环绕**到 `(-180, 180]`。
    ///
    /// 时序：`add("1")` → `step` → `move{angle:270, x:30.5, y:40.5}` → `step` ⇒
    /// `xCoordinate == 30.5`、`yCoordinate == 40.5`、`angle == -90.0`（**不是** `270.0`）。
    ///
    /// 独立 oracle（同上 Python 脚本）：`270/180*PI` ⇒ `vx = -2.0941460265419738e-16`、
    /// `vy = -1.14` ⇒ `atan2(vy,vx)*180/PI = -90.00000000000001` ⇒ `round_double → -90.0`
    /// （文本 `-90.0`，不是 `-90`）。
    ///
    /// 可失败性：`atan2(vx,vy)` 参数写反 ⇒ 得 `180.0` 或 `-0.0` 量级 ⇒ 红；
    /// 不做 `round_double`（直接吐 `-90.00000000000001`）⇒ 文本断言红。
    ///
    /// ⚠ 已知局限（诚实注记）：本测试**不**负责区分 `f64::to_degrees()` 与 Java 原式
    /// `r * 180.0 / PI` —— 两者差 1 ulp，被 4 位舍入吸收（票面「高不确定实现点」#4 已预告）。
    #[test]
    fn angle_is_recovered_by_atan2_and_wraps() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);

        // `legal_move` 就是 `{x:30.5, y:40.5, z:0, angle:270}`
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功", "前置：angle=270 的移动");
        sim.step();

        let resp = info(&mut sim, "1", json!(["xCoordinate", "yCoordinate", "angle"]));
        let v: Value = serde_json::from_str(&resp).unwrap_or_else(|e| panic!("必须是 JSON：{e}"));
        assert_eq!(v["xCoordinate"].as_f64(), Some(30.5), "x 必须回读命令值（30.5 是 f32 精确数）");
        assert_eq!(v["yCoordinate"].as_f64(), Some(40.5), "y 必须回读命令值");
        assert_eq!(
            v["angle"].as_f64(),
            Some(-90.0),
            "atan2 值域 (-180,180] ⇒ 270° 必须环绕成 -90.0（不是 270.0）：{resp}"
        );
        assert!(resp.contains("\"angle\":-90.0"), "angle 文本必须是 -90.0，实得 {resp}");
    }

    // ================================================================ AC5

    /// 验收 AC5（T-601c）：**段 1（存在性）先于段 2（`attributes` 形态）** —— 与非机动车族相反。
    ///
    /// 两组输入都刻意让「id 不存在」与「attributes 不是列表」**同时成立**：
    /// 只有顺序正确才报得出 id 错。期望串是 `行人{id}不在路网中`（**id 两侧无空格**），
    /// 且回显 `peopleId` 的**原始字符串**。
    ///
    /// 可失败性（变异 C）：把 `string_list` 提到存在性校验之前 ⇒ 两条都变
    /// `获取行人信息失败：attributes不是列表类型` ⇒ 红。照抄 `nmv_api` 的顺序也会红。
    #[test]
    fn segment1_precedes_shape_checks() {
        let mut sim = new_sim();
        assert_eq!(
            ask(
                &mut sim,
                "getSinglePeopleInfo",
                json!({"peopleId": "9", "attributes": "x"})
            ),
            "获取行人信息失败：行人9不在路网中",
            "段 1 必须先于段 2：两个错同时成立时报 id 错（且 id 两侧**无空格**）"
        );
        // 回显原始串：`"p1"` 解析不出整数 ⇒ 走同一个「不在路网中」分支（不早失败成 D3 串）
        assert_eq!(
            ask(
                &mut sim,
                "getSinglePeopleInfo",
                json!({"peopleId": "p1", "attributes": "x"})
            ),
            "获取行人信息失败：行人p1不在路网中",
            "必须回显 peopleId 的**原始字符串**"
        );
        // 反向对照：id 存在时，形态错才浮出水面（证明上两条不是「一律报 id 错」）
        land(&mut sim, "1", 0.0, 0.0);
        assert_eq!(
            info(&mut sim, "1", json!("x")),
            "获取行人信息失败：attributes不是列表类型",
            "id 存在后才轮到段 2"
        );
    }

    // ================================================================ AC6

    /// 验收 AC6（T-601c）：`attributes` 形态两段 + 空列表 ⇒ `{}`。
    ///
    /// 四个形态：缺键 / 标量 / 含非字符串元素（**全量预检**，尾部也算）/ 空数组。
    ///
    /// 可失败性：缺键当空数组 ⇒ 第 1 条红（返回 `{}` 而非报错）；边遍历边校验 ⇒
    /// 第 3 条可能先装配 `xCoordinate` 再报错 ⇒ 红。
    ///
    /// ## ⚠ `attributes: null` 与**非机动车族相反**（W3-fix1 已验证）
    ///
    /// 两个族都对 `attributes` 做形态校验，但**上游路径不同**：
    ///
    /// | 族 | `attributes: null` | 出处 |
    /// |---|---|---|
    /// | 非机动车 | `请求失败：缺少attributes参数` | `ClientRequest.listValue:1853-1855` 首行就判 `v == null` |
    /// | **行人** | `获取行人信息失败：attributes不是列表类型` | `PedestrianValueRetrieval:39-41` 的 `instanceof List` **对 null 为假**，**无 null 特判** |
    ///
    /// ⇒ 行人族的**缺键与 `null` 给同一个串**（`attributes不是列表类型`），
    /// **不存在** `缺少attributes参数` 这条串。别照抄 `nmv_api` 的 null 特判。
    #[test]
    fn attributes_shape_and_precheck() {
        let mut sim = new_sim();
        land(&mut sim, "1", 10.5, 20.25);

        // ① 缺 `attributes` 键 ⇒ 不是列表类型（源码 `((List)null) instanceof` 为假）
        assert_eq!(
            ask(&mut sim, "getSinglePeopleInfo", json!({"peopleId": "1"})),
            "获取行人信息失败：attributes不是列表类型",
            "缺键必须报形态错（当成空数组会返回 {{}}）"
        );
        // ①' **显式 `attributes: null`** —— 与非机动车族相反：行人族**没有** null 特判，
        // 走的是同一个 `instanceof List == false` 分支 ⇒ 与「缺键」**同一串**。
        assert_eq!(
            info(&mut sim, "1", Value::Null),
            "获取行人信息失败：attributes不是列表类型",
            "显式 null 也必须回族内串 `…attributes不是列表类型`；\
             行人族不存在 `缺少attributes参数`（那是非机动车族 ClientRequest.listValue 的 null 特判）"
        );
        assert!(
            !info(&mut sim, "1", Value::Null).contains("缺少attributes参数"),
            "行人族不得出现非机动车族的 null 特判串"
        );
        // ② 标量
        assert_eq!(
            info(&mut sim, "1", json!(1)),
            "获取行人信息失败：attributes不是列表类型",
            "标量不是列表"
        );
        // ③ 非字符串元素 —— **全量预检**先于任何属性装配（尾部元素也必须被抓到）
        assert_eq!(
            info(&mut sim, "1", json!(["xCoordinate", 7])),
            "获取行人信息失败：attributes中包含非字符串类型",
            "尾部非字符串也必须被预检抓到（边遍历边校验会先装配 xCoordinate）"
        );
        assert_eq!(
            info(&mut sim, "1", json!([7])),
            "获取行人信息失败：attributes中包含非字符串类型",
            "首元素即非字符串"
        );
        // ④ 空数组 ⇒ 空对象（不是 null、不是空串）
        assert_eq!(info(&mut sim, "1", json!([])), "{}", "空 attributes ⇒ {{}}");
        assert_eq!(
            info_object(&mut sim, "1", json!([])),
            Value::Object(serde_json::Map::new()),
            "解析后必须是空对象"
        );
    }

    // ================================================================ AC7

    /// 验收 AC7（T-601c）：未知属性 ⇒ `未知行人参数请求: {attr}`（**半角冒号 + 恰好一个空格**）。
    ///
    /// 本族与原版其它族**相反**：未知属性**报错**，不得静默忽略。
    ///
    /// 可失败性：全角冒号 / 两个空格 / 无空格 / 静默忽略 ⇒ 各自红。
    #[test]
    fn unknown_attribute_reports_one_space_after_colon() {
        let mut sim = new_sim();
        land(&mut sim, "1", 10.5, 20.25);

        let resp = info(&mut sim, "1", json!(["nope"]));
        assert_eq!(
            resp,
            "获取行人信息失败：未知行人参数请求: nope",
            "半角冒号 + 恰好一个空格（全角/两空格/无空格都是错）"
        );
        assert!(resp.contains("请求: nope"), "冒号后必须恰好一个空格：{resp}");
        assert!(!resp.contains("请求："), "不得是**全角**冒号：{resp}");
        assert!(!resp.contains("请求:  "), "不得是两个空格：{resp}");
        assert!(!resp.starts_with('{'), "未知属性不得静默忽略（必须报错）：{resp}");

        // 空串属性名也走未知分支（源码 switch 落空 ⇒ 抛）
        assert_eq!(
            info(&mut sim, "1", json!([""])),
            "获取行人信息失败：未知行人参数请求: ",
            "空属性名同样报未知（冒号后仍是一个空格）"
        );
        // 已知属性在未知属性**之前**也不得掩盖后者（按给定顺序遍历，遇到未知即抛）
        assert_eq!(
            info(&mut sim, "1", json!(["xCoordinate", "nope"])),
            "获取行人信息失败：未知行人参数请求: nope",
            "xCoordinate 正常装配后遇到 nope 仍必须报错"
        );
        // 三个已知属性 + 无未知 ⇒ 正常返回（对照组：证明上面不是「一律报未知」）
        let ok = info_object(&mut sim, "1", json!(["xCoordinate"]));
        assert_eq!(ok["xCoordinate"].as_f64(), Some(10.5), "对照组：已知属性必须正常");
    }

    // ================================================================ AC8

    /// 验收 AC8（T-601c）：行人族**五条全部认领**（3 写 + 2 读），其它族 / 未知 / 空串一律 `None`。
    ///
    /// 可失败性：漏认领任一条读命令 ⇒ 走 `server::dispatch` 的 `请求失败：未实现 …` 兜底
    /// ⇒ 对应 `Some(...)` 断言红；把其它族的命令也认领了 ⇒ `None` 段红。
    #[test]
    fn dispatch_claims_all_five_people_commands() {
        let mut sim = new_sim();
        // 读侧两条：零前置即可答（`getSinglePeopleInfo` 对不存在的人也回族内错串、不是 None）
        assert_eq!(
            dispatch("getPeopleIdList", &json!({}), &mut sim),
            Some("[]".to_string()),
            "getPeopleIdList 必须认领（空表 ⇒ `[]`）"
        );
        assert_eq!(
            dispatch(
                "getSinglePeopleInfo",
                &json!({"peopleId": "9", "attributes": []}),
                &mut sim
            ),
            Some("获取行人信息失败：行人9不在路网中".to_string()),
            "getSinglePeopleInfo 必须认领（族内错串也是响应，不是 None）"
        );
        // 写侧三条
        assert_eq!(
            dispatch("addPeopleXY", &legal_params(), &mut sim),
            Some("添加行人成功".to_string()),
            "addPeopleXY 必须认领"
        );
        sim.step();
        assert_eq!(
            dispatch("moveSinglePeople", &legal_move("1"), &mut sim),
            Some("移动行人成功".to_string()),
            "moveSinglePeople 必须认领"
        );
        assert_eq!(
            dispatch("removePeople", &json!({"peopleId": "1"}), &mut sim),
            Some("移除行人成功".to_string()),
            "removePeople 必须认领"
        );

        for func in [
            // 其它族
            "addObstacle",
            "getAllObstaclesInfo",
            "getEdgeIdList",
            "getSimulationTime",
            "getNonMotorIdList",
            "getSingleNonMotorInfo",
            "removeNonMotor",
            // 未知 / 空
            "getPeopleIdListX",
            "getSinglePeopleInfoX",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归行人族");
        }
    }
}
