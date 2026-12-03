//! 障碍物族的协议层（`addObstacle` / `getAllObstaclesInfo`）。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` / `road_api::dispatch` /
//! `lane_api::dispatch` / `detector_api::dispatch` 同签名同语义：`None` = 这条命令不归本模块，
//! 交回 `server::dispatch` 的既有兜底串 `请求失败：未实现 <func>`。
//!
//! ## 认领集合（随票递增 1 → 2，`CONSENSUS.md` §1）
//!
//! | 票 | 命令 | 状态 |
//! |---|---|---|
//! | T-501a（本票） | `addObstacle`（写侧） | 已认领 |
//! | T-501b | `getAllObstaclesInfo`（读侧） | **未认领** ⇒ 仍回 `请求失败：未实现 getAllObstaclesInfo` |
//!
//! ## 前缀只有两个（多一个就破 `^warning: ≤ 18`）
//!
//! 本票的写入点只有 `addObstacle` 一个，故只声明 [`prefix::REQUEST`]（外层参数解析）
//! 与 [`prefix::ADD`]（族内分派）。**不得**提前声明 `获取障碍物信息失败：` ——
//! 读侧命令不在本票，声明了就是零消费者的 `pub const` ⇒ `dead_code` ⇒ 破 warning 门
//! （票面「不得使用」第 2 条）。
//!
//! ## 解析顺序（本批最易写错的一处）
//!
//! 源码 `socket/ClientRequest.java:1657-1660` 的四个外层解析**全部在 `FutureTask` 之前**，
//! 顺序是 `type` → `size` → `x` → `y`；两条族内错误串
//! （`塌方事件尚未实现` / `未知的障碍物类型: X`）在 `ChangeObstacleState.java:25-36` 的
//! `switch` 里，即**只有四个外层解析全部成功后才可达**（`CONSENSUS.md` §3-d-2、否证 9）。
//!
//! ```text
//! addObstacle{type:"塌方"}                       → 请求失败：size不是数字类型  （不是「塌方尚未实现」）
//! addObstacle{size:"abc"}                        → 请求失败：type不是字符串类型（不是 size 的错）
//! addObstacle{type:"陨石", size:"abc", x:1, y:2}  → 请求失败：size不是数字类型  （不是「未知类型」）
//! addObstacle{type:"落石", size:5, x:1, y:2}      → 添加障碍物成功
//! ```

use serde_json::Value;

use crate::proto_util::fail_with;
use crate::sim::Simulator;

/// 障碍物族失败串前缀的**唯一声明点**。
///
/// 本票只落两个：外层解析（[`REQUEST`]）与族内分派（[`ADD`]）。
mod prefix {
    /// **参数解析失败**的前缀（`请求失败：`，全角冒号；**不带**族前缀）。
    ///
    /// 与 `server.rs` 的兜底 `请求失败：未实现 <func>`、`detector_api::prefix::REQUEST`
    /// 同前缀（同一句法、不同正文）。契约：`CONSENSUS.md` §3-d-2 第 1–6 行 +
    /// `PROJECT_REFERENCE.md` §4 #22（用户裁决 D3：缺必填键**不关连接**）。
    pub const REQUEST: &str = "请求失败：";

    /// `addObstacle` 的**族内**失败前缀（`添加障碍物失败：`，全角冒号）。
    ///
    /// 只用于 `ChangeObstacleState` 的两条 `IllegalArgumentException`
    /// （`塌方事件尚未实现` / `未知的障碍物类型: X`）—— 它们在原版位于 `FutureTask` 之内，
    /// 被 `ClientRequest.java:1666` 的 `catch` 加上本前缀。
    pub const ADD: &str = "添加障碍物失败：";
}

/// 内层错误的**类别** —— 决定外层加哪个前缀（与 `detector_api::InfoError` 同构）。
///
/// 分界线由源码结构决定（`CONSENSUS.md` §3-d 的判定规则）：在 `FutureTask` **之前**抛的
/// ⇒ 原版关连接 ⇒ 本仓按 D3 改写成 [`ObstacleError::Param`]；在 `FutureTask` **之内**抛的
/// ⇒ 原版有串可抄 ⇒ [`ObstacleError::Domain`]。
#[derive(Debug)]
enum ObstacleError {
    /// 派发器外层前置解析失败（`type` / `size` / `x` / `y`）⇒ `请求失败：<键名>…`。
    Param(String),
    /// `FutureTask` 内部抛错（`塌方` / 未知类型）⇒ 族前缀 `添加障碍物失败：`。
    Domain(String),
}

impl ObstacleError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Domain(inner) => fail_with(prefix::ADD, inner),
        }
    }
}

/// 障碍物族协议入口：认领则返回响应文本，不认领返回 `None`。
///
/// 本票只认领 `addObstacle`；`getAllObstaclesInfo` **显式不认领**（读侧归 T-501b），
/// 因此它继续落到 `server::dispatch` 的兜底串 `请求失败：未实现 getAllObstaclesInfo`。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "addObstacle" => Some(add_obstacle(params, sim)),
        // `getAllObstaclesInfo`（读侧）**故意不在此列**：归 T-501b。
        // 其余命令一律交回 `server::dispatch` 的既有兜底 `请求失败：未实现 <func>`。
        _ => None,
    }
}

/// 取一个**有限 JSON 数字**参数并 `as f32 as f64` 窄化；否则 `Err("{key}不是数字类型")`。
///
/// 接受面的三条边界（`CONSENSUS.md` §7 Q3 的用户裁决 + §3-h）：
///
/// | 输入 | 结果 | 理由 |
/// |---|---|---|
/// | 有限 `Number`，且 `as f32` 仍有限 | 窄化后接受 | 复刻原版 `x.floatValue()` 再宽化（`ClientRequest:1663`） |
/// | 缺失 / 字符串 / 字符串数字 `"22.5"` / `null` / 数组 / 对象 / 布尔 | `Err` | 只接受 JSON 数字（与 `vehicle_api::coord_param`、`lane_api::set_lane_speed_limit` 同口径） |
/// | `NaN` / `±∞` / **超 f32 范围**（`1e300`） | `Err` | `NaN`/`∞` 进状态后 Gson 序列化会抛（不可复刻）；超 f32 范围窄化后成 `±∞`，必须在此拒，不得静默存 `inf` |
///
/// **`as f32 as f64` 不可省**：原版形参是 `float`（`Float.parseFloat` 之后再
/// `.floatValue()`），不窄化时坐标的第 4 位小数分歧率实测 10.06%（`_narrowcheck.py`），
/// 而既有全部实测样本（`100.0`/`200.0`/`-12.5`/`34.25`）都是 f32-精确数 ⇒ 黄金语料
/// 对它**零判别力**（`CONSENSUS.md` §5.4 R2）。窄化判别样本见
/// `f32_narrowing_changes_the_stored_value`。
///
/// 不复刻原版 `Float.parseFloat` 的宽容面（接受 `"22.5"` 与 `"NaN"`）：那会让非字符串
/// JSON 数字之外的输入也能进状态，而客户端从不发这种形态。
fn finite_f32_param(params: &Value, key: &str) -> Result<f64, String> {
    let err = || format!("{key}不是数字类型");
    // `as_f64` 只对 `Value::Number` 成功 ⇒ 字符串/布尔/null/数组/对象一律到这里就 Err。
    let Some(value) = params.get(key).and_then(Value::as_f64) else {
        return Err(err());
    };
    if !value.is_finite() {
        return Err(err());
    }
    let narrowed = value as f32;
    // 超 f32 范围会窄化成 ±∞：那不是「原版 float 能表示的数」，按类型错误拒
    if !narrowed.is_finite() {
        return Err(err());
    }
    Ok(f64::from(narrowed))
}

/// `addObstacle`（`socket/ClientRequest.java:1656-1681`）。
///
/// **四个外层解析全部先于族内分派，顺序不可换**（`:1657-1660`）：
/// `type`（必须是字符串）→ `size` → `x` → `y`。四个都成功后才进
/// `ChangeObstacleState` 的 `switch`（`落石` / `塌方` / 其它）。
///
/// 两个前缀、两类错误（见 [`ObstacleError`]）：
/// - 外层解析失败 ⇒ [`prefix::REQUEST`] 的 `请求失败：<键名>不是数字类型` /
///   `请求失败：type不是字符串类型`（原版对缺键一律**关连接**，本仓按 D3 改写，已登记为已知差异）；
/// - 族内分派失败 ⇒ [`prefix::ADD`] 的 `塌方事件尚未实现` / `未知的障碍物类型: X`。
///
/// 成功 ⇒ 逐字 `添加障碍物成功`，且状态表恰好多 1 项（形状在此时**固化**，
/// 读侧（T-501b）读两次必须逐位相同，不得惰性重算）。
///
/// 坐标系：`x`/`y` 是**屏幕坐标原样**，不做任何投影 / 合法性校验（那属 `addVehicleXY`，
/// `CONSENSUS.md` §3-f）。负坐标、离路网很远的坐标都必须成功。
fn add_obstacle(params: &Value, sim: &mut Simulator) -> String {
    match place_obstacle(params, sim) {
        Ok(()) => "添加障碍物成功".to_string(),
        Err(e) => e.render(),
    }
}

/// [`add_obstacle`] 的内层形态：先四个外层解析，再族内分派，最后落表。
///
/// 返回**未加前缀**的分类错误（见 [`ObstacleError`]）；前缀只由
/// [`ObstacleError::render`] 加一次。
fn place_obstacle(params: &Value, sim: &mut Simulator) -> Result<(), ObstacleError> {
    // 段 1：`type` 必须是字符串（源码 `:1657` 的 `p.get("type").toString()` 面）
    let Some(kind) = params.get("type").and_then(Value::as_str) else {
        return Err(ObstacleError::Param("type不是字符串类型".to_string()));
    };
    // 段 2-4：`size` → `x` → `y`（顺序即源码 `:1658-1660`，三者互不干扰但报错键名要准）
    let size = finite_f32_param(params, "size").map_err(ObstacleError::Param)?;
    let x = finite_f32_param(params, "x").map_err(ObstacleError::Param)?;
    let y = finite_f32_param(params, "y").map_err(ObstacleError::Param)?;

    // 到这里四个外层解析全部成功 ⇒ 才轮到族内分派（`ChangeObstacleState:25-36` 的 switch）
    match kind {
        "落石" => {
            // 形状由内核私有种子确定性生成；`x`/`y` 只作中心点原样存储
            sim.place_rock([x, y], size);
            Ok(())
        }
        // 源码 `:30-32`：`throw new IllegalArgumentException("塌方事件尚未实现")`，
        // **不生成任何对象**。这是「教育版限制」本身（`CollapseEvent` 构造点为零 ⇒ 不可达），
        // 照抄而非真正实现（`CONSENSUS.md` §3-e）。
        "塌方" => Err(ObstacleError::Domain("塌方事件尚未实现".to_string())),
        // 源码 `:33-35`：`"未知的障碍物类型: " + type` —— 冒号后**恰好一个空格**
        other => Err(ObstacleError::Domain(format!("未知的障碍物类型: {other}"))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use crate::obstacle::{ROCK_ID, ROCK_TYPE};
    use serde_json::json;

    /// 空路网仿真器：本模块的命令只碰障碍物表，不需要任何路段/需求源。
    fn new_sim() -> Simulator {
        Simulator::new(Network::default(), 0.1)
    }

    /// 发一条命令并取回响应文本（未被认领即 panic，附命令名便于定位）。
    fn ask(sim: &mut Simulator, func: &str, params: Value) -> String {
        dispatch(func, &params, sim).unwrap_or_else(|| panic!("本票必须认领 {func}"))
    }

    /// 一条合法的 `addObstacle` 参数（AC1）。
    fn legal_params() -> Value {
        json!({"type": "落石", "size": 5, "x": 100, "y": 200})
    }

    // ================================================================ AC1

    /// 验收 1（AC1）：`addObstacle{type:"落石",size:5,x:100,y:200}` ⇒ **逐字** `添加障碍物成功`。
    ///
    /// 期望值来自在线实测 P5/P10/P12（原版逐字回这条串），不是实现重算。
    /// 可失败性：多一个空格、改成 JSON、改成英文 ⇒ 红。
    #[test]
    fn add_rock_returns_success_string() {
        let mut sim = new_sim();
        assert_eq!(
            ask(&mut sim, "addObstacle", legal_params()),
            "添加障碍物成功",
            "成功串必须逐字如此（在线 P5/P10/P12 实测值）"
        );
    }

    // ================================================================ AC5

    /// 验收 5（AC5）：四个必填键缺失/坏值 ⇒ `请求失败：<键名>不是数字类型`。
    ///
    /// 原版对这四个一律**关连接**（实测 P8a–P8d 4/4），本仓按 D3 改写成错误串
    /// ⇒ 会话必须存活（末尾合法请求仍成功）。
    /// 可失败性：照抄「关连接」、或回显别的键名 ⇒ 红。
    #[test]
    fn missing_size_is_request_failure() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p.as_object_mut().expect("对象").remove("size");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：size不是数字类型");
    }

    /// 验收 5（AC5）：`size` 非数字（字符串 `"abc"`）⇒ 同一个串。
    #[test]
    fn non_numeric_size_is_request_failure() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p["size"] = json!("abc");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：size不是数字类型");
    }

    /// 验收 5（AC5）：缺 `x` ⇒ `请求失败：x不是数字类型`。
    #[test]
    fn missing_x_is_request_failure() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p.as_object_mut().expect("对象").remove("x");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：x不是数字类型");
    }

    /// 验收 5（AC5）：缺 `y` ⇒ `请求失败：y不是数字类型`。
    #[test]
    fn missing_y_is_request_failure() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p.as_object_mut().expect("对象").remove("y");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：y不是数字类型");
    }

    /// 验收 5（AC5）：**字符串数字** `"22.5"` 必须被拒（不复刻 `Float.parseFloat` 的宽容面）。
    ///
    /// 依据 `CONSENSUS.md` §7 Q3：与仓内既有两处口径一致
    /// （`vehicle_api::coord_param`、`lane_api::set_lane_speed_limit`）。
    /// 可失败性：接受 `"22.5"`（复刻 `parseFloat`）⇒ 红。
    #[test]
    fn string_number_is_rejected_as_type_error() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p["size"] = json!("22.5");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：size不是数字类型");
    }

    /// 验收 5（AC5）：`NaN` / `±Infinity` / **超 f32 范围** 一律按类型错误拒。
    ///
    /// 三条各有来源：
    /// 1. `NaN` 进状态后 Gson 序列化会抛（不可复刻）⇒ 必须在入口拒；
    /// 2. `±∞` 同理；
    /// 3. **超 f32 范围**（`1e300`）：入口要做 `as f32 as f64` 窄化（`CONSENSUS.md` §3-h），
    ///    而换版本后 `1e300f32` 会是 `inf` ⇒ 必须在窄化处拒，不能静默存 `inf`。
    ///
    /// 诚实注记：`serde_json` 的 `Number` **无法表示** `NaN`/`±∞`
    /// （`Number::from_f64` 对它们返回 `None`），所以 `json!(f64::NAN)` 到本层时是 `null`。
    /// 这两条走的是「非 `Value::Number` ⇒ 拒」这条**结构性**路径，不是因为本实现特判了
    /// `is_finite`；`is_finite` 的判据力由第三条（`1e300`，是合法 `Number`）提供。
    #[test]
    fn nan_and_infinite_are_rejected_as_type_errors() {
        let mut sim = new_sim();
        for bad in [json!(f64::NAN), json!(f64::INFINITY), json!(f64::NEG_INFINITY)] {
            let mut p = legal_params();
            p["size"] = bad.clone();
            assert_eq!(
                ask(&mut sim, "addObstacle", p),
                "请求失败：size不是数字类型",
                "size={bad} 必须按类型错误拒（NaN/∞ 进状态会造出不可序列化的响应）"
            );
        }

        // 第三条：f64 内合法但超出 f32 范围 ⇒ 窄化后是 inf ⇒ 必须拒
        for huge in [json!(1e300), json!(-1e300), json!(1e39)] {
            let mut p = legal_params();
            p["size"] = huge.clone();
            assert_eq!(
                ask(&mut sim, "addObstacle", p),
                "请求失败：size不是数字类型",
                "size={huge} 超出 f32 范围 ⇒ 窄化后为 inf ⇒ 必须拒"
            );
        }

        // 反向对照：f32 可表示的极值必须**接受**（证明上面拒的不是「大数」而是「不可表示」）
        let mut p = legal_params();
        p["size"] = json!(f32::MAX as f64);
        assert_eq!(
            ask(&mut sim, "addObstacle", p),
            "添加障碍物成功",
            "f32::MAX 可表示 ⇒ 必须接受（否则上面三条退了「一律拒大数」）"
        );
    }

    // ================================================================ AC6

    /// 验收 6（AC6）：缺 `type` ⇒ `请求失败：type不是字符串类型`。
    ///
    /// 原版是 `p.get("type").toString()` 的 NPE ⇒ 关连接（未实测，源码 `:1657`）；
    /// 本仓按 D3 同一串（`CONSENSUS.md` §7 Q2）。
    #[test]
    fn missing_type_is_request_failure() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p.as_object_mut().expect("对象").remove("type");
        assert_eq!(ask(&mut sim, "addObstacle", p), "请求失败：type不是字符串类型");
    }

    /// 验收 6（AC6）：`type` 非字符串（数字/数组/对象/布尔/`null`）⇒ 同一个串。
    ///
    /// 原版 `toString()` 对这些**会成功**（落到 `未知的障碍物类型: 5.0`）；本仓自定为类型错误，
    /// 偏离已登记（`CONSENSUS.md` §3-d-2 第 2 行）。
    /// 可失败性：对非字符串 `type` 走「未知类型」分支 ⇒ 红。
    #[test]
    fn non_string_type_is_request_failure() {
        let mut sim = new_sim();
        for bad in [json!(5), json!(["落石"]), json!({"a": 1}), json!(true), json!(null)] {
            let mut p = legal_params();
            p["type"] = bad.clone();
            assert_eq!(
                ask(&mut sim, "addObstacle", p),
                "请求失败：type不是字符串类型",
                "type={bad} 不是字符串 ⇒ 类型错误"
            );
        }
    }

    /// 验收 6（AC6）：`type="塌方"` ⇒ 逐字 `添加障碍物失败：塌方事件尚未实现`。
    ///
    /// 期望值来自在线实测 P6（原版逐字）+ `ChangeObstacleState.java:31`。
    /// 注意这是**族内**错误（`FutureTask` 之内）⇒ 必须带 `添加障碍物失败：` 前缀。
    /// 可失败性：前缀写错、串里多空格 ⇒ 红。
    #[test]
    fn collapse_type_reports_not_implemented() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p["type"] = json!("塌方");
        assert_eq!(
            ask(&mut sim, "addObstacle", p),
            "添加障碍物失败：塌方事件尚未实现",
            "塌方串必须逐字（在线 P6）"
        );
        assert_eq!(sim.obstacles.len(), 0, "塌方不得生成任何对象（源码 :30-32 throw）");
    }

    /// 验收 6（AC6）：未知 `type` ⇒ 逐字 `添加障碍物失败：未知的障碍物类型: 陨石`（**冒号后一个空格**）。
    ///
    /// 期望值来自在线实测 P7。可失败性：冒号后无空格、丢类型名 ⇒ 红。
    #[test]
    fn unknown_type_reports_type_name_with_space_after_colon() {
        let mut sim = new_sim();
        let mut p = legal_params();
        p["type"] = json!("陨石");
        assert_eq!(
            ask(&mut sim, "addObstacle", p),
            "添加障碍物失败：未知的障碍物类型: 陨石",
            "冒号后必须恰好一个空格（在线 P7 逐字）"
        );
        assert_eq!(sim.obstacles.len(), 0, "未知类型不得生成任何对象");
    }

    /// 验收 6（AC6）：8 组**敌意参数**逐条回错误串且**不 panic**，末尾合法请求仍成功。
    ///
    /// 原版对其中多数会**关连接**（P8a–P8d 4/4 实测）—— 本仓按 D3 的整个目的就是
    /// 「坏输入不毒化会话」。可失败性：某条坏输入 panic、或把会话置成不可用
    /// （后续合法请求失败）⇒ 红。
    #[test]
    fn hostile_params_never_panic_and_connection_survives() {
        let mut sim = new_sim();
        // 8 组坏输入（缺键 4 组 + 非字符串 type 1 组 + 非数字 3 组）
        let hostile: Vec<Value> = vec![
            json!({"type": "落石", "x": 1, "y": 2}),                     // 缺 size
            json!({"type": "落石", "size": 5, "y": 2}),                  // 缺 x
            json!({"type": "落石", "size": 5, "x": 1}),                  // 缺 y
            json!({"size": 5, "x": 1, "y": 2}),                          // 缺 type
            json!({"type": 5, "size": 5, "x": 1, "y": 2}),               // type 非字符串
            json!({"type": "落石", "size": "abc", "x": 1, "y": 2}),      // size 非数字
            json!({"type": "落石", "size": 5, "x": [], "y": 2}),         // x 是数组
            json!({"type": "落石", "size": 5, "x": 1, "y": {"z": 2}}),   // y 是对象
        ];
        for (i, params) in hostile.iter().enumerate() {
            let resp = ask(&mut sim, "addObstacle", params.clone());
            assert!(
                resp.starts_with("请求失败：") || resp.starts_with("添加障碍物失败："),
                "第 {i} 组坏输入必须回错误串（不得 ok、不得 panic），实得 {resp:?}"
            );
        }
        assert_eq!(sim.obstacles.len(), 0, "8 组坏输入都不得写入状态表");

        // 会话存活：末尾一条合法请求仍成功，且表里恰好 1 块
        assert_eq!(ask(&mut sim, "addObstacle", legal_params()), "添加障碍物成功");
        assert_eq!(sim.obstacles.len(), 1, "坏输入之后合法请求必须照常生效（D3 续活）");
    }

    // ================================================================ AC7

    /// 验收 7（AC7·1/3）：**`type` 的校验先于 `size`**。
    ///
    /// 源码 `:1657` 先 `p.get("type").toString()`、`:1658` 才 `Float.parseFloat(size)`
    /// ⇒ `{size:"abc"}` 必须先报 `type` 的错。
    /// 可失败性：把 `size` 的校验提到 `type` 之前 ⇒ 红。
    #[test]
    fn type_checked_before_size() {
        let mut sim = new_sim();
        assert_eq!(
            ask(&mut sim, "addObstacle", json!({"size": "abc"})),
            "请求失败：type不是字符串类型",
            "必须报 type 的错，不是 size 的错"
        );
    }

    /// 验收 7（AC7·2/3）：**外层四个解析先于族内错误**。
    ///
    /// `{type:"塌方"}` 缺 `size` ⇒ 报 `size` 的错，**不是**「塌方尚未实现」。
    /// 依据 `CONSENSUS.md` 否证 9：四个外层解析全在 `FutureTask` 之前 ⇒ 族前缀两条串
    /// **有前置条件**（size/x/y 全部可解析）。
    /// 可失败性：把族内 `switch` 提到外层解析之前（直觉写法「先看 type 是不是支持」）⇒ 红。
    #[test]
    fn outer_parses_precede_family_errors() {
        let mut sim = new_sim();
        assert_eq!(
            ask(&mut sim, "addObstacle", json!({"type": "塌方"})),
            "请求失败：size不是数字类型",
            "缺 size 时必须报 size 的错，不是「塌方尚未实现」"
        );
    }

    /// 验收 7（AC7·3/3）：**外层参数错先于未知类型错**。
    ///
    /// `{type:"陨石", size:"abc", x:1, y:2}` ⇒ `请求失败：size不是数字类型`，
    /// **不是** `添加障碍物失败：未知的障碍物类型: 陨石`。
    ///
    /// 这一条正是 M4 C1 被打回的形态：按「同类项」批量推断前缀（type 看着像族内，
    /// 就把族内错误提前）⇒ 红。
    #[test]
    fn outer_parses_precede_unknown_type_error() {
        let mut sim = new_sim();
        assert_eq!(
            ask(
                &mut sim,
                "addObstacle",
                json!({"type": "陨石", "size": "abc", "x": 1, "y": 2})
            ),
            "请求失败：size不是数字类型",
            "size 不可转时不得先报「未知的障碍物类型」"
        );
    }

    /// 验收 5 的**窄化判别**：入口必须 `as f32 as f64` 再存（`CONSENSUS.md` §3-h / R2）。
    ///
    /// `x = 10.00005`：f32 窄化后是 `10.000049591…`，4 位小数差在 5 的边界上 —— 用
    /// **f32 与 f64 的实际二进制差**作判据而不是手算十进制：窄化与否得到**不同**的 `f64`。
    ///
    /// 判别式（不写死十进制字面量，避免押注舍入方向）：
    /// `stored_x` 必须**恰好等于** `(10.00005f64 as f32) as f64`，且**不等于** `10.00005f64`。
    /// 可失败性：漏掉 `as f32` ⇒ 第二条断言红（存的是原始 f64）。
    #[test]
    fn f32_narrowing_changes_the_stored_value() {
        let mut sim = new_sim();
        let size = 5.0;
        assert_eq!(
            ask(
                &mut sim,
                "addObstacle",
                json!({"type": "落石", "size": size, "x": 10.00005, "y": 200.0})
            ),
            "添加障碍物成功"
        );
        let center = sim.obstacles.view(ROCK_ID).expect("Rock_0 存在").center();

        let narrowed = f64::from(10.00005_f64 as f32);
        assert_eq!(center[0], narrowed, "x 必须先窄化成 f32 再宽化回 f64（源码 :1663）");
        assert_ne!(
            center[0], 10.00005_f64,
            "x 若等于原始 f64，说明漏了 `as f32` 窄化（第 4 位小数分歧率 10.06%）"
        );
        // `y` 与 `size` 走同一路径；`y = 200.0` 是 f32-精确数 ⇒ 窄化前后相同（对照组）
        assert_eq!(center[1], 200.0, "f32-精确数窄化后必须不变（证明窄化不是乱改）");
    }

    /// 验收 4 的协议面复核：**中心点原样**（零坐标变换、零合法性校验）。
    ///
    /// 用在线 P12 的负坐标 `(-12.5, 34.25)` 与一个离路网极远的点：都必须成功且原样存储。
    /// 可失败性：顺手复用 `vehicle_api::landing_at_xy` 投影到路网 ⇒ 负坐标/远点被拒 ⇒ 红。
    #[test]
    fn center_point_is_stored_verbatim_without_projection() {
        let mut sim = new_sim();
        for (x, y) in [(-12.5, 34.25), (1e6, -1e6), (0.0, 0.0)] {
            assert_eq!(
                ask(
                    &mut sim,
                    "addObstacle",
                    json!({"type": "落石", "size": 1, "x": x, "y": y})
                ),
                "添加障碍物成功",
                "坐标 ({x}, {y}) 不得被投影/校验（屏幕坐标原样，CONSENSUS §3-f）"
            );
            let center = sim.obstacles.view(ROCK_ID).expect("Rock_0 存在").center();
            assert_eq!(center, [x, y], "中心点必须原样存储（负坐标与远点同样）");
        }
    }

    // ================================================================ AC8

    /// 验收 8（AC8·1/3）：本票**恰好只认领** `addObstacle` 一条。
    ///
    /// `getAllObstaclesInfo` 必须仍是 `None`（读侧归 T-501b），其它族命令与未知命令也 `None`。
    /// 可失败性：顺带认领读侧 ⇒ 第一条红。
    #[test]
    fn dispatch_claims_add_obstacle_only() {
        let mut sim = new_sim();
        assert!(
            dispatch("addObstacle", &legal_params(), &mut sim).is_some(),
            "addObstacle 必须认领"
        );
        assert_eq!(
            dispatch("getAllObstaclesInfo", &json!({"attributes": ["obstacleType"]}), &mut sim),
            None,
            "读侧本票不认领（仍回兜底 `请求失败：未实现 getAllObstaclesInfo`）"
        );
        for func in [
            // 检测器族
            "getDataCaptureIdList",
            "getSingleDataCaptureInfo",
            // 路段族 / 车道族 / 车辆族 / 信号族
            "getEdgeIdList",
            "setLaneOpen",
            "getAllVehiclesInfo",
            "getSimulationTime",
            // 未知
            "addObstacleX",
            "",
        ] {
            assert_eq!(
                dispatch(func, &json!({}), &mut sim),
                None,
                "{func} 不归本模块"
            );
        }
    }

    /// 验收 8（AC8·2/3）：加 1 块 → `reset()` ⇒ 列表长度 0。
    ///
    /// 源码依据 `SimulationScene.clear():249` → `EmergencyEventManager.clear()`，
    /// 被 `end()`/`reStart()`/`startWithGui` 三处调用 ⇒ `start` 与 `simulationRestart` 都清空。
    #[test]
    fn reset_clears_obstacles() {
        let mut sim = new_sim();
        assert_eq!(ask(&mut sim, "addObstacle", legal_params()), "添加障碍物成功");
        assert_eq!(sim.obstacles.len(), 1, "加 1 块后表里必须 1 项");

        sim.reset();
        assert_eq!(sim.obstacles.len(), 0, "reset() 之后列表必须清空");
        assert!(
            sim.obstacles.view(ROCK_ID).is_none(),
            "reset() 之后按 id 取值也必须为空"
        );
    }

    /// 验收 8（AC8·3/3）：`reset()` **复位形状种子** ⇒ 同参数重新加块，多边形逐位相同。
    ///
    /// 这是「清表」的**证伪对**（票面「高不确定实现点」第 4 条）：只清列表但不复位种子，
    /// 本测试红而 `reset_clears_obstacles` 仍绿 —— 两条互相掩护不了。
    /// 可失败性：漏写 `self.obstacle_rng = OBSTACLE_RNG_SEED` ⇒ 红。
    #[test]
    fn obstacle_rng_resets_with_simulator() {
        let mut sim = new_sim();
        assert_eq!(ask(&mut sim, "addObstacle", legal_params()), "添加障碍物成功");
        let first = sim
            .obstacles
            .view(ROCK_ID)
            .expect("第 1 块存在")
            .points()
            .to_vec();
        let first_center = sim.obstacles.view(ROCK_ID).expect("第 1 块存在").center();

        sim.reset();
        assert_eq!(ask(&mut sim, "addObstacle", legal_params()), "添加障碍物成功");
        let second = sim
            .obstacles
            .view(ROCK_ID)
            .expect("第 2 块存在")
            .points()
            .to_vec();
        let second_center = sim.obstacles.view(ROCK_ID).expect("第 2 块存在").center();

        assert_eq!(first_center, second_center, "同参数 ⇒ 中心点逐位相同（入口 f32 窄化）");
        assert_eq!(
            first, second,
            "reset() 必须复位形状种子 ⇒ 同参数多边形逐位相同（漏复位会红）"
        );
    }

    /// AC2 的协议面复核：经 `dispatch` 加两块后，编号与类型仍是恒量。
    ///
    /// 与 `obstacle.rs` 的同名断言分层：那边锁**状态层**的构造，这边锁**协议层**的落点
    /// （「顺手把 `type` 参数回显到记录里」这种错误只在协议层可观测）。
    #[test]
    fn protocol_writes_constant_id_and_type_regardless_of_input() {
        let mut sim = new_sim();
        for ty in ["落石"] {
            for (size, x, y) in [(5.0, 100.0, 200.0), (3.0, -12.5, 34.25)] {
                let mut p = legal_params();
                p["type"] = json!(ty);
                p["size"] = json!(size);
                p["x"] = json!(x);
                p["y"] = json!(y);
                assert_eq!(ask(&mut sim, "addObstacle", p), "添加障碍物成功");
            }
        }
        assert_eq!(sim.obstacles.len(), 2, "追加式列表必须 2 项");
        let rock = sim.obstacles.view(ROCK_ID).expect("Rock_0 存在");
        assert_eq!(rock.id(), "Rock_0", "编号恒 Rock_0");
        assert_eq!(rock.obstacle_type(), "落石", "类型恒 落石，不回显入参");
        // 视图取最后一块：第 2 块中心点是负坐标，原样存储（零坐标变换）
        assert_eq!(rock.center(), [-12.5, 34.25], "中心点原样（负坐标不得被投影/校验）");
        let _ = ROCK_TYPE;
    }
}
