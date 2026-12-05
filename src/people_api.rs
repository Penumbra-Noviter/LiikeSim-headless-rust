//! 行人族的协议层：本票**只认领 `addPeopleXY`** 一条写命令（`T-601b1` 纵向切片）。
//!
//! 与 `obstacle_api::dispatch` / `vehicle_api::dispatch` 等同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//!
//! ## 认领集合：1 条（本票的边界，`CONSENSUS.md` §11.1 + `spec.md` §10）
//!
//! | 命令 | 状态 | 归属票 |
//! |---|---|---|
//! | `addPeopleXY` | **本票认领** | T-601b1 |
//! | `moveSinglePeople` / `removePeople` | 写侧补齐 | T-601b2 |
//! | `getPeopleIdList` / `getSinglePeopleInfo` | 读侧 | T-601c |
//!
//! ## 前缀：2 个（都有写入点，故都可声明）
//!
//! [`prefix::REQUEST`]（外层参数解析）/ [`prefix::ADD`]（`addPeopleXY` 族内校验）。
//! 本票**不声明**另外三个族前缀（`移动行人失败：` / `移除行人失败：` / `获取行人信息失败：`）：
//! 无消费者即 `dead_code` ⇒ 破 `^warning: ≤ 18`（与 M5 `OBSTACLE_INFO` 的时点约束同型）。
//!
//! ## 解析顺序**不可换**（本票最易写错的一处，票面契约 C）
//!
//! ```text
//! peopleId（字符串 → i32，早失败）
//!   → peopleTypeId（int_param，值丢弃）
//!     → x → y → z → angle（finite_f32_param）
//!       → 族内 has_id 校验（只查表）
//!         → push_add（入队，不落地）
//! ```
//!
//! 源码 `socket/ClientRequest.java:1684-1689` 的六个外层解析**全部在 `FutureTask` 之前**
//! （从左到右求值），族内 `IllegalArgumentException`（`行人 {id} 已存在…`）只在前六个都成功后才可达。
//!
//! ```text
//! addPeopleXY{peopleTypeId:"abc"}                        → 请求失败：peopleId不是字符串类型
//! addPeopleXY{peopleId:"1", x:"abc"}                     → 请求失败：peopleTypeId不是数字类型
//! addPeopleXY{peopleId:"1", peopleTypeId:1, y:"bad"}     → 请求失败：x不是数字类型
//! ```

use serde_json::Value;

use crate::proto_util::{fail_with, finite_f32_param, int_param};
use crate::sim::Simulator;

/// 行人族失败串前缀的**唯一声明点**。
///
/// 终态 5 个（读侧与 b2 落地后才齐全）；本票只有前 2 个有写入点。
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
}

/// 内层错误的**类别** —— 决定外层加哪个前缀（与 `obstacle_api::ObstacleError` 同构）。
///
/// 分界线由源码结构决定：在 `FutureTask` **之前**抛的 ⇒ 原版关连接 ⇒ 本仓按 D3 改写成
/// [`PeopleError::Param`]；在 `FutureTask` **之内**抛的 ⇒ 原版有串可抄 ⇒ 族前缀 [`PeopleError::Add`]。
#[derive(Debug)]
enum PeopleError {
    /// 外层前置解析失败（`peopleId` / `peopleTypeId` / `x` / `y` / `z` / `angle`）⇒ `请求失败：…`。
    Param(String),
    /// `addPeopleXY` 的族内校验失败（重复 id）⇒ `添加行人失败：`。
    Add(String),
}

impl PeopleError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Add(inner) => fail_with(prefix::ADD, inner),
        }
    }
}

/// 行人族协议入口：认领则返回响应文本，不认领返回 `None`。
///
/// 本票只认领 `addPeopleXY`。其余命令（含本族另外 4 条与其它族）一律 `None`，
/// 交回 `server::dispatch` 的兜底串 —— b2/c 才扩这张表。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "addPeopleXY" => Some(add_people_xy(params, sim)),
        // 其余命令一律交回 `server::dispatch` 的既有兜底 `请求失败：未实现 <func>`。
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

    // ================================================================ AC8（认领边界）

    /// 验收 8（AC8·1/3）：本票只认领 `addPeopleXY`，其余命令（含本族 4 条）一律 `None`。
    ///
    /// 可失败性：顺手把 `moveSinglePeople` / `removePeople` 也认领（b2 才做）⇒ 红；
    /// 把归别的族的命令认领了（钩子越界）⇒ 红。
    #[test]
    fn dispatch_claims_add_people_xy_only() {
        let mut sim = new_sim();
        assert_eq!(
            dispatch("addPeopleXY", &legal_params(), &mut sim),
            Some("添加行人成功".to_string()),
            "addPeopleXY 必须认领"
        );
        for func in [
            // 本族其余 4 条（b2 / c 才认领）
            "moveSinglePeople",
            "removePeople",
            "getPeopleIdList",
            "getSinglePeopleInfo",
            // 其它族
            "addObstacle",
            "getEdgeIdList",
            "getSimulationTime",
            // 未知 / 空
            "addPeopleXYX",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本票");
        }
    }
}
