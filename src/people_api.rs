//! 行人族的协议层：认领**三条写命令**（`addPeopleXY` / `moveSinglePeople` / `removePeople`）。
//!
//! 与 `obstacle_api::dispatch` / `vehicle_api::dispatch` 等同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//! 认领集合：上表三条（入 `pending_adds` / `pending_moves` / `pending_removals`）；
//! 读侧两条（`getPeopleIdList` / `getSinglePeopleInfo`）仍 `None`，归 `T-601c`。
//! 前缀声明 4 个（[`prefix::REQUEST`] / [`prefix::ADD`] / [`prefix::MOVE`] / [`prefix::REMOVE`]）；
//! 读侧 `获取行人信息失败：` 仍不声明（无消费者即 `dead_code` ⇒ 破 `^warning: ≤ 18`）。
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

use crate::proto_util::{fail_with, finite_f32_param, int_param};
use crate::sim::Simulator;

/// 行人族失败串前缀的**唯一声明点**。
///
/// 终态 5 个（读侧落地后才齐全）；本票起写侧 4 个都有写入点。
mod prefix {
    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；**不带**族前缀）。
    ///
    /// 与 `server.rs` 的兜底、`obstacle_api::prefix::REQUEST`、`detector_api::prefix::REQUEST`
    /// 同前缀（同一句法、不同正文）。契约：`spec.md` §4.1 的「解析顺序」表 +
    /// `PROJECT_REFERENCE.md` §4 #22（用户裁决 D3：缺必填键**不关连接**）。
    pub const REQUEST: &str = "请求失败：";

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
}

impl PeopleError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Add(inner) => fail_with(prefix::ADD, inner),
            Self::Move(inner) => fail_with(prefix::MOVE, inner),
            Self::Remove(inner) => fail_with(prefix::REMOVE, inner),
        }
    }
}

/// 行人族协议入口：认领则返回响应文本，不认领返回 `None`。
///
/// 本票起认领**三条写命令**。读侧两条（`getPeopleIdList` / `getSinglePeopleInfo`）
/// 与其它全部命令一律 `None`，交回 `server::dispatch` 的兜底串 —— `T-601c` 才扩这张表。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "addPeopleXY" => Some(add_people_xy(params, sim)),
        "moveSinglePeople" => Some(move_single_people(params, sim)),
        "removePeople" => Some(remove_people(params, sim)),
        // 其余命令（含本族读侧 2 条）一律交回 `server::dispatch` 的兜底 `请求失败：未实现 <func>`。
        _ => None,
    }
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
    if sim.people.has_id(id) {
        return Err(PeopleError::Add(format!(
            "行人 {raw_id} 已存在，无法重复生成"
        )));
    }
    // 段 5：入队（**不落地**）。落地归 `Simulator::step()` 末尾的
    // `PeopleTable::process_pending`（原版 `Simulation.step:166`）。
    sim.people.push_add(id, x, y);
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
    if !sim.people.has_id(id) {
        return Err(PeopleError::Move(format!("行人 {raw_id} 不在路网中")));
    }
    // 段 4：入队（不落地）。
    sim.people.push_move(id, x, y, angle);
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
    if !sim.people.has_id(id) {
        return Err(PeopleError::Remove(format!("行人 {raw_id} 不在路网中，无法移除")));
    }
    // 去重在状态层：**原始串**判等（`"1"` 与 `"01"` 是两条），重复入队静默忽略。
    sim.people.push_remove(raw_id.to_string());
    Ok(())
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
        assert!(sim.people.has_id(id.parse::<i32>().expect("前置 id 必须可解析")), "前置：{id} 必须已落地");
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
        assert_eq!(sim.people.len(), 0, "命令时刻不得落地（原版只 push 进 pendingAdds）");
        assert!(sim.people.ids().is_empty(), "命令时刻 id 列表必须为空");

        sim.step();
        assert_eq!(sim.people.len(), 1, "一次 step 后必须落地 1 人");
        assert_eq!(sim.people.ids(), vec![1], "落地的 id 必须是解析后的 1");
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
        assert_eq!(sim.people.ids(), vec![1], "两次失败都不得写入表");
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
        assert_eq!(sim.people.len(), 2, "两条都必须落地（不得去重）");
        assert_eq!(sim.people.ids(), vec![1, 1], "id 列表必须是 [1, 1]");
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
        assert_eq!(sim.people.ids(), vec![1], "只有合法那一条落地");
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
        assert_eq!(sim.people.len(), 0, "四个坏 id 都不得入队");
        sim.step();
        assert_eq!(sim.people.len(), 0, "毒化的 pending 不得存在（step 后仍空）");

        // `"01"` ⇒ 1（前导零不是另一种 id）
        let mut p = legal_params();
        p["peopleId"] = json!("01");
        assert_eq!(add(&mut sim, p), "添加行人成功", "\"01\" 必须放行");
        sim.step();
        assert_eq!(sim.people.ids(), vec![1], "\"01\" 落地后是 1");

        // `"-3"` ⇒ -3（负 id 也合法：原版 `Integer.parseInt` 面）
        let mut p = legal_params();
        p["peopleId"] = json!("-3");
        assert_eq!(add(&mut sim, p), "添加行人成功", "\"-3\" 必须放行");
        sim.step();
        assert_eq!(sim.people.ids(), vec![1, -3], "负 id 原样落地");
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
            let p = sim.people.get(1).expect("id=1 在表内");
            assert_eq!(
                (p.x, p.y),
                (10.5, 20.25),
                "命令时刻不得改表（原版只 push 进 pendingMoves）"
            );
            assert_eq!(sim.people.pending_counts(), (0, 0, 1), "moves 队列必须多一条");
        }

        sim.step();
        let p = sim.people.get(1).expect("id=1 仍在表内");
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
            sim.people.get(1).expect("id=1").x,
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
            sim.people.pending_counts(),
            (0, 1, 0),
            "两次 remove(\"1\") 只能入队 1 条（按原始串去重）"
        );
        sim.step();
        assert_eq!(sim.people.len(), 0, "落地后该人被删");

        // 场景 2：表内两个 id=1（同窗口两次 add 才能都成功 —— 落地一次后第二次会被挡下）
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "同窗口第一次 add(1)");
        assert_eq!(add(&mut sim, legal_params()), "添加行人成功", "同窗口第二次 add(1) 也成功");
        sim.step();
        assert_eq!(sim.people.ids(), vec![1, 1], "前置：两个 id=1 已落地");

        assert_eq!(rm(&mut sim, "1"), "移除行人成功");
        assert_eq!(rm(&mut sim, "01"), "移除行人成功", "\"01\" 也命中 id=1");
        assert_eq!(
            sim.people.pending_counts(),
            (0, 2, 0),
            "\"1\" 与 \"01\" 是两条（按原始字符串判等，不是按解析后的 id）"
        );
        sim.step();
        assert!(sim.people.ids().is_empty(), "两条移除各删掉一个 ⇒ 表空");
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
        assert_eq!(sim.people.pending_counts(), (0, 0, 0), "两条失败都不得入队");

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
        assert_eq!(sim.people.pending_counts(), (0, 1, 1), "前置：两队列各 1 条");

        sim.step();
        assert_eq!(
            sim.people.len(),
            0,
            "removals 先落地删人 ⇒ moves 找不到人、静默跳过；表必须空"
        );
        assert_eq!(sim.people.pending_counts(), (0, 0, 0), "两队列都被消化");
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
        assert_eq!(sim.people.len(), 0, "remove 落地、add 未入队 ⇒ 表空");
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
        let p = sim.people.get(1).expect("add 已落地");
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
            let person = sim.people.get(1).expect("id=1");
            assert_eq!(person.vx, 1.14, "angle=0 ⇒ vx 必须**逐位**等于 speed（漏乘 speed 会给 1.0）");
            assert_eq!(person.vy, 0.0, "angle=0 ⇒ vy 必须逐位为 0（sin/cos 写反会给 -1.14）");
            assert_eq!(person.speed, 1.14, "speed 必须恒 1.14（Pedestrian.java:142）");
        }

        // ② angle = 270 ⇒ 独立 oracle 值（容差 1e-12）
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功");
        sim.step();
        {
            let person = sim.people.get(1).expect("id=1");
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
    /// 可失败性：`clear()` 只清表或漏清某个队列 ⇒ `pending_counts()` 非 `(0,0,0)` ⇒ 红
    /// （尤其 `moves` 漏清时没有第二处可观测 —— 它不新建任何行）。
    #[test]
    fn clear_clears_table_and_all_pending() {
        let mut sim = new_sim();
        land(&mut sim, "1", 0.0, 0.0);
        // 三队列各留一条未消化的（`add` 用新 id=2，否则会被「已存在」挡下）
        let mut p2 = legal_params();
        p2["peopleId"] = json!("2");
        assert_eq!(add(&mut sim, p2), "添加行人成功", "前置：pending_adds 有 1 条");
        assert_eq!(mv(&mut sim, legal_move("1")), "移动行人成功", "前置：pending_moves 有 1 条");
        assert_eq!(rm(&mut sim, "1"), "移除行人成功", "前置：pending_removals 有 1 条");
        assert_eq!(sim.people.pending_counts(), (1, 1, 1), "前置：三队列各 1 条");

        sim.reset();
        assert_eq!(sim.people.len(), 0, "reset 后表必须空");
        assert!(!sim.people.has_id(1), "reset 后按 id 也查不到");
        assert_eq!(sim.people.pending_counts(), (0, 0, 0), "reset 后三个 pending 队列必须全空");

        // 关键一步：再走一步 —— 任何漏清的队列都会在这里露出（add 复活 / remove 误删）
        sim.step();
        assert_eq!(sim.people.len(), 0, "reset 之后 pending 不得复活");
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
    /// 验收 8（AC8·1/3，T-601b2）：三条**写**命令全部认领；读侧两条与其它族一律 `None`。
    ///
    /// 可失败性：漏认领 `move`/`remove` ⇒ 走 `server::dispatch` 的 `请求失败：未实现 …` 兜底
    /// ⇒ 第一段红；顺手把读侧也认领了（`T-601c` 才做）⇒ 第二段红。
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
            // 本族读侧 2 条（T-601c 才认领）
            "getPeopleIdList",
            "getSinglePeopleInfo",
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
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本票");
        }
    }
}
