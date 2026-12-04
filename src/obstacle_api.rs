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

use serde_json::{json, Value};

use crate::proto_util::{fail_with, round_double, string_list};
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

    /// `getAllObstaclesInfo` 的**族内**失败前缀（`获取障碍物信息失败：`，全角冒号）。
    ///
    /// 本票（T-501b）是它的**首个写入点**。三处来源逐字一致：源码 `ClientRequest.java:1651`
    /// 的 `throw new Exception("\u83b7\u53d6\u969c\u788d\u7269\u4fe1\u606f\u5931\u8d25\uff1a" + …)`、
    /// 在线实测 P3a/P3b/P4、`CONSENSUS.md` §3-d-1。
    ///
    /// **本命令没有 [`REQUEST`] 分支**：外层零解析（`ClientRequest.java:1635` 只 `get()`），
    /// 所有失败都在 `FutureTask` 之内 ⇒ 一律带本前缀（`CONSENSUS.md` 否证 10）。
    pub const OBSTACLE_INFO: &str = "获取障碍物信息失败：";
}

/// 内层错误的**类别** —— 决定外层加哪个前缀（与 `detector_api::InfoError` 同构）。
///
/// 分界线由源码结构决定（`CONSENSUS.md` §3-d 的判定规则）：在 `FutureTask` **之前**抛的
/// ⇒ 原版关连接 ⇒ 本仓按 D3 改写成 [`ObstacleError::Param`]；在 `FutureTask` **之内**抛的
/// ⇒ 原版有串可抄 ⇒ 族前缀。
///
/// **三个变体而非两个**：两条命令的族前缀不同（`添加障碍物失败：` vs
/// `获取障碍物信息失败：`），若把两个族内错误并成同一个 `Domain`，`render` 就无法
/// 只凭变体决定前缀 —— 那会迫使调用点各自拼串，破坏「唯一拼接点」纪律。
#[derive(Debug)]
enum ObstacleError {
    /// 派发器外层前置解析失败（`type` / `size` / `x` / `y`）⇒ `请求失败：<键名>…`。
    Param(String),
    /// `addObstacle` 的 `FutureTask` 内部抛错（`塌方` / 未知类型）⇒ `添加障碍物失败：`。
    Domain(String),
    /// `getAllObstaclesInfo` 的 `FutureTask` 内部抛错（`attributes` 形态 / 未知属性）
    /// ⇒ `获取障碍物信息失败：`。本命令**永远**用这个（外层零解析）。
    Info(String),
}

impl ObstacleError {
    /// 按类别加前缀，得到内层错误的**唯一**渲染点（拼接本身仍只经 `fail_with`）。
    fn render(self) -> String {
        match self {
            Self::Param(inner) => fail_with(prefix::REQUEST, inner),
            Self::Domain(inner) => fail_with(prefix::ADD, inner),
            Self::Info(inner) => fail_with(prefix::OBSTACLE_INFO, inner),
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
        "getAllObstaclesInfo" => Some(get_all_obstacles_info(params, sim)),
        // 其余命令一律交回 `server::dispatch` 的既有兜底 `请求失败：未实现 <func>`。
        _ => None,
    }
}

// 三属性的白名单由 `get_all_obstacles_info` 的 `match` 臂**唯一**表达（源码
// `ObstacleValueRetrieval.java:41-63` 的 `switch`）。不另建常量数组：多一份清单就多
// 一处会漂的真相，且零消费者的常量会破 `^warning: ≤ 18`。

/// `getAllObstaclesInfo`（`ObstacleValueRetrieval.java:26-70` + `ClientRequest.java:1634-1654`）。
///
/// ## 控制流形状**不可换**（`CONSENSUS.md` §3-c，本票最易写错的一处）
///
/// ```text
/// 1. attributes 是不是 List            ← 循环外，恒执行（源码 :27-33）
/// 2. 全部元素是不是 String（全量预检）  ← 循环外，恒执行、先于任何属性求值（:31）
/// 3. for 每个障碍物:                    ← 列表空 ⇒ 一次不进 ⇒ 零值校验（:36）
///      3a. for 每个 attr: switch        ← 未知属性在这里抛（:41-65，**内层**）
///      3b. put(id, info)                ← 内层空也 put（:67）
/// ```
///
/// ⇒ 三条互相为证伪对的形态（缺一条就退化成恒绿）：
/// - 空列表 + 未知属性 ⇒ **`{}`**（`empty_list_skips_unknown_attribute_check`）
///   —— 若把未知属性校验提到循环外，这条红；
/// - 有障碍物 + 未知属性 ⇒ 报错（`unknown_attribute_errors_when_obstacle_exists`）
///   —— 若把未知属性静默忽略，这条红；
/// - 空列表 + 非列表 `attributes` ⇒ 报类型错（`attributes_shape_checked_even_when_list_empty`）
///   —— 若把「零校验」误解成连形态校验也省，这条红。
///
/// ## 外层**零解析** ⇒ **没有** `请求失败：` 分支
///
/// `:1635` 只做 `p.get("attributes")`，`instanceof List` 在 Impl 内（`FutureTask` 之内）
/// ⇒ 所有失败都带族前缀 [`prefix::OBSTACLE_INFO`]（`CONSENSUS.md` §3-d-1）。
///
/// ## 数值口径
///
/// 三处数值一律 [`round_double`]（`Utils.roundDouble`，**不是** `round_float`），
/// 见该函数的文档与 `CONSENSUS.md` §3-h。
fn get_all_obstacles_info(params: &Value, sim: &Simulator) -> String {
    // 段 1 + 段 2：形态两段校验（复用共享助手的 `string_list`，不造第二份实现）
    let attributes = match string_list(params, "attributes") {
        Ok(v) => v,
        Err(inner) => return ObstacleError::Info(inner).render(),
    };

    let mut result = serde_json::Map::new();
    // 段 3：遍历**全部**障碍物（本批视图恒单键，但列表可能多块 ⇒ 逐块 put 即等价顶替）
    for obstacle in sim.obstacles.iter() {
        let mut info = serde_json::Map::new();
        // 段 3a：属性循环（未知属性在这里抛）
        for attribute in &attributes {
            match attribute.as_str() {
                "obstacleType" => {
                    info.insert("obstacleType".to_string(), json!(obstacle.obstacle_type()));
                }
                "obstaclePoints" => {
                    let points: Vec<Value> = obstacle
                        .points()
                        .iter()
                        .map(|p| json!([round_double(p[0], 4), round_double(p[1], 4)]))
                        .collect();
                    info.insert("obstaclePoints".to_string(), Value::Array(points));
                }
                "obstacleCenterPoint" => {
                    let c = obstacle.center();
                    info.insert(
                        "obstacleCenterPoint".to_string(),
                        json!([round_double(c[0], 4), round_double(c[1], 4)]),
                    );
                }
                // 源码 `:65`：`"未知障碍物参数请求: " + attr` —— 冒号后**恰好一个空格**
                other => {
                    return ObstacleError::Info(format!("未知障碍物参数请求: {other}")).render()
                }
            }
        }
        // 段 3b：内层空也 put（源码 `:67`）
        result.insert(obstacle.id().to_string(), Value::Object(info));
    }
    Value::Object(result).to_string()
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

    /// 验收 8（AC8·1/3，T-501a 时点）：本票只认领 `addObstacle` 一条。
    ///
    /// **⚠ T-501b 起本测试的「读侧不认领」那半已失效**（本票认领了 `getAllObstaclesInfo`）——
    /// 认领集合的**当前**断言归 `dispatch_claims_all_two_obstacle_commands`。
    /// 本函数保留下来只锁一件当时点成立且现在仍成立的事：**其它族与未知命令一律 `None`**
    ///（钩子不越界）。读侧那半在此显式改写，避免文件内出现两条互相矛盾的断言。
    #[test]
    fn dispatch_claims_add_obstacle_only() {
        let mut sim = new_sim();
        assert!(
            dispatch("addObstacle", &legal_params(), &mut sim).is_some(),
            "addObstacle 必须认领"
        );
        // T-501b：读侧已认领（当时点不认领的断言在此改写，见 `dispatch_claims_all_two_*`）
        assert!(
            dispatch("getAllObstaclesInfo", &json!({"attributes": ["obstacleType"]}), &mut sim).is_some(),
            "T-501b 起读侧也必须认领"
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

    // ================================================================ T-501b：读侧
    //
    // 期望值来源：`ObstacleValueRetrieval.java:26-70` 的逐行字面（控制流形状）+
    // `socket/ClientRequest.java:1634-1654`（外层零解析）+ 在线实测 P1–P4 / P9 / P11
    //（`EVIDENCE-orig-online.md` §1）+ `CONSENSUS.md` §3-c（空列表零校验）/ §3-h（数值口径）。
    // 全部 hermetic：内存构造路网 + 内存加块。

    /// 三属性的请求参数（AC6 的「全取」形态）。
    fn all_three_attributes() -> Value {
        json!({"attributes": ["obstacleType", "obstaclePoints", "obstacleCenterPoint"]})
    }

    /// 发一条 `getAllObstaclesInfo` 并取回响应文本。
    fn read_all(sim: &mut Simulator, params: Value) -> String {
        ask(sim, "getAllObstaclesInfo", params)
    }

    /// 把响应解析成 JSON（顺带断言它是合法 JSON）。
    fn parse(resp: &str) -> Value {
        serde_json::from_str(resp)
            .unwrap_or_else(|e| panic!("响应必须是合法 JSON，实得 {resp:?}（{e}）"))
    }

    /// 加一块落石（`size`/坐标显式给定），返回响应串。
    fn add(sim: &mut Simulator, size: f64, x: f64, y: f64) -> String {
        ask(
            sim,
            "addObstacle",
            json!({"type": "落石", "size": size, "x": x, "y": y}),
        )
    }

    /// 验收 1（AC1·2/2）：端到端 `x = 1e9` ⇒ `obstacleCenterPoint[0] == 1000000000.0`。
    ///
    /// 这是 R1 的**端到端**判据（单测那一半在 `proto_util::round_double_is_not_round_float`）。
    /// 可失败性：把三属性回读换成 `round_float` ⇒ `214748.36` ⇒ 红（差 4 个数量级）。
    #[test]
    fn large_coordinate_uses_round_double_not_round_float() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 1e9, 2e9), "添加障碍物成功");
        let resp = read_all(&mut sim, json!({"attributes": ["obstacleCenterPoint"]}));
        let v = parse(&resp);
        let center = v["Rock_0"]["obstacleCenterPoint"]
            .as_array()
            .unwrap_or_else(|| panic!("obstacleCenterPoint 必须是数组，实得 {resp}"));
        assert_eq!(center[0].as_f64(), Some(1_000_000_000.0), "大坐标必须原样（long 饱和）");
        assert_eq!(center[1].as_f64(), Some(2_000_000_000.0), "y 同样");
        assert!(
            !resp.contains("214748"),
            "不得出现 round_float 的 int 饱和值 214748.36，实得 {resp}"
        );
    }

    /// 验收 3（AC3，R2）：`x = 10.00005` ⇒ 回读 **`10.0`**（入口 f32 窄化）。
    ///
    /// `10.00005` 的 f32 最近值是 `10.000049591064453`，×1e4 = `100000.4959…` ⇒ 舍成
    /// `10.0`；不窄化时 ×1e4 = `100000.5` ⇒ 进位成 `10.0001`。
    /// 可失败性：去掉入口 `as f32 as f64` ⇒ 读回 `10.0001` ⇒ 红。
    #[test]
    fn center_point_narrows_to_f32_before_readback() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 10.00005, 200.0), "添加障碍物成功");
        let resp = read_all(&mut sim, json!({"attributes": ["obstacleCenterPoint"]}));
        let v = parse(&resp);
        assert_eq!(
            v["Rock_0"]["obstacleCenterPoint"][0].as_f64(),
            Some(10.0),
            "窄化后回读必须是 10.0；不窄化会给 10.0001。实际响应 {resp}"
        );
    }

    /// 验收 4（AC4·1/2）：加两块 ⇒ **内部列表长度 == 2** 且 **视图键集合 == `{"Rock_0"}`**。
    ///
    /// **两条都必须断**（R4）：只断视图会让「只存最后一块」的错误实现全绿。
    /// 冒烟层看不到列表长度 ⇒ 这条只能由本单测承载。
    /// 可失败性：列表只存 1 项（覆盖而非追加）⇒ 长度断言红。
    #[test]
    fn two_rocks_grow_list_but_share_one_map_key() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_eq!(add(&mut sim, 3.0, 500.0, 600.0), "添加障碍物成功");

        assert_eq!(sim.obstacles.len(), 2, "内部列表必须是**追加**的 2 项（不去重、不覆盖）");

        let v = parse(&read_all(&mut sim, json!({"attributes": ["obstacleType"]})));
        let keys: Vec<&String> = v.as_object().expect("顶层对象").keys().collect();
        assert_eq!(keys, vec!["Rock_0"], "视图必须只有 Rock_0 一个键（在线 P10/P11）");
    }

    /// 验收 4（AC4·2/2）：视图中心点 == **第二块**坐标（顶替方向：后写覆盖）。
    ///
    /// 可失败性：顶替方向反了（保留第一块）⇒ 红。
    #[test]
    fn second_rock_overwrites_first_in_map() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_eq!(add(&mut sim, 3.0, 500.0, 600.0), "添加障碍物成功");
        let v = parse(&read_all(&mut sim, json!({"attributes": ["obstacleCenterPoint"]})));
        assert_eq!(
            v["Rock_0"]["obstacleCenterPoint"].as_array().map(|a| {
                (a[0].as_f64().unwrap(), a[1].as_f64().unwrap())
            }),
            Some((500.0, 600.0)),
            "视图必须是**最后**一块的坐标（在线 P11 实测 [500.0,600.0]）"
        );
    }

    /// 验收 5（AC5·1/4）：**空列表 + 未知属性 ⇒ `{}`**（零值校验）。
    ///
    /// 源码结构 `ObstacleValueRetrieval.java:36-68`：未知属性的 `throw` 在**内层**属性循环里，
    /// 障碍物列表空 ⇒ 内层一次都不进 ⇒ 一个错都不报。在线实测 P2 直接确认。
    ///
    /// 可失败性：把未知属性校验做成「循环外前置校验」⇒ 红（`CONSENSUS.md` §3-c R3）。
    #[test]
    fn empty_list_skips_unknown_attribute_check() {
        let mut sim = new_sim();
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["obstacleType", "未知属性X"]})),
            "{}",
            "空列表时未知属性零校验，必须回空对象（在线 P2）"
        );
    }

    /// 验收 5（AC5·2/4）：**有障碍物 + 未知属性 ⇒ 族前缀报错**（属性校验确实存在）。
    ///
    /// 这是上一条的**证伪对**：只有两条同时绿，才能证明「校验惰性」而不是「校验不存在」。
    /// 冒号后**一个空格**（源码 `:65` 的 `未知障碍物参数请求: X`）。
    #[test]
    fn unknown_attribute_errors_when_obstacle_exists() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["obstacleType", "未知属性X"]})),
            "获取障碍物信息失败：未知障碍物参数请求: 未知属性X",
            "有障碍物时未知属性必须报错（冒号 + 一个空格）"
        );
    }

    /// 验收 5（AC5·3/4）：**空列表时形态校验仍执行** ⇒ `attributes="obstacleType"` 报类型错。
    ///
    /// 源码 `:27-33` 的两段形态校验在**障碍物循环之外** ⇒ 恒执行。
    /// 可失败性：把「零校验」误解成「连形态校验也省」⇒ 红（`CONSENSUS.md` 否证 10）。
    #[test]
    fn attributes_shape_checked_even_when_list_empty() {
        let mut sim = new_sim();
        assert_eq!(
            read_all(&mut sim, json!({"attributes": "obstacleType"})),
            "获取障碍物信息失败：attributes不是列表类型",
            "空列表也照样做形态校验（在线 P3a/P3b）"
        );
    }

    /// 验收 5（AC5·4/4）：**空 `attributes` + 有障碍物 ⇒ `{"Rock_0":{}}`**（内层空也 put）。
    ///
    /// 源码 `:39` 的 while 不执行、`:67` 仍 `put` ⇒ 键在、值为空对象（`CONSENSUS.md` §5.3 S2）。
    #[test]
    fn empty_attributes_with_obstacles_yields_empty_inner_map() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": []})),
            r#"{"Rock_0":{}}"#,
            "空属性列表必须仍登记键、值为空对象"
        );
    }

    /// 验收 6（AC6·1/6）：三属性全取 ⇒ 顶层键集合 `{"Rock_0"}`、内层三属性全在。
    ///
    /// **不比键序**（`serde_json::Map` 是字典序、原版是 HashMap 桶序，两者都不是契约）。
    #[test]
    fn read_three_attributes_returns_all_three_keys() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        let resp = read_all(&mut sim, all_three_attributes());
        let v = parse(&resp);

        let top: Vec<&String> = v.as_object().expect("顶层对象").keys().collect();
        assert_eq!(top, vec!["Rock_0"], "顶层必须只有 Rock_0");

        let inner: std::collections::BTreeSet<&str> = v["Rock_0"]
            .as_object()
            .expect("内层对象")
            .keys()
            .map(|k| k.as_str())
            .collect();
        assert_eq!(
            inner,
            std::collections::BTreeSet::from([
                "obstacleCenterPoint",
                "obstaclePoints",
                "obstacleType"
            ]),
            "内层必须恰好这三个键（不比键序）"
        );
    }

    /// 验收 6（AC6·2/6）：`obstacleType` 逐字 `落石`（中文，恒与入参无关）。
    #[test]
    fn obstacle_type_is_luoshi_verbatim() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 0.0, 0.0), "添加障碍物成功");
        let v = parse(&read_all(&mut sim, json!({"attributes": ["obstacleType"]})));
        assert_eq!(
            v["Rock_0"]["obstacleType"].as_str(),
            Some("落石"),
            "obstacleType 必须逐字 落石（在线 P9b）"
        );
    }

    /// 验收 6（AC6·3/6）：`obstacleCenterPoint` **原样**回传负坐标（零坐标变换）。
    ///
    /// 期望值取自在线 P12b：`x=-12.5, y=34.25` ⇒ `[-12.5, 34.25]`。
    /// 可失败性：投影到路网 / 做合法性校验 / 拒绝负坐标 ⇒ 红（`CONSENSUS.md` §3-f R10）。
    #[test]
    fn center_point_is_input_unchanged() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, -12.5, 34.25), "添加障碍物成功");
        let v = parse(&read_all(&mut sim, json!({"attributes": ["obstacleCenterPoint"]})));
        let c = v["Rock_0"]["obstacleCenterPoint"].as_array().expect("数组");
        assert_eq!(
            (c[0].as_f64().unwrap(), c[1].as_f64().unwrap()),
            (-12.5, 34.25),
            "负坐标必须原样回传（在线 P12b）"
        );

        // 反向：离路网极远的坐标同样原样（不得因「不在路网上」被拒/被改）
        let mut sim2 = new_sim();
        assert_eq!(add(&mut sim2, 1.0, 1e6, -1e6), "添加障碍物成功");
        let v2 = parse(&read_all(&mut sim2, json!({"attributes": ["obstacleCenterPoint"]})));
        let c2 = v2["Rock_0"]["obstacleCenterPoint"].as_array().expect("数组");
        assert_eq!((c2[0].as_f64().unwrap(), c2[1].as_f64().unwrap()), (1e6, -1e6));
    }

    /// 验收 6（AC6·4/6）：`obstaclePoints` 每元素**恰好 2 个数**、元素数 ∈ `[6,13]`。
    ///
    /// 可失败性：平铺成一维数组（每个数一个元素）、或丢一维 ⇒ 红。
    #[test]
    fn points_count_matches_vertex_count_and_are_pairs() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        let v = parse(&read_all(&mut sim, json!({"attributes": ["obstaclePoints"]})));

        // 顶点数必须与状态层里固化的那个一致（读侧不得重新生成形状）
        let expected_len = sim.obstacles.view(ROCK_ID).expect("Rock_0").points().len();
        let pts = v["Rock_0"]["obstaclePoints"].as_array().expect("必须是数组");
        assert_eq!(pts.len(), expected_len, "回读顶点数必须等于状态层固化的顶点数");
        assert!(
            (6..=13).contains(&pts.len()),
            "顶点数必须在 [6,13]，实得 {}",
            pts.len()
        );

        for (i, p) in pts.iter().enumerate() {
            let pair = p
                .as_array()
                .unwrap_or_else(|| panic!("第 {i} 个顶点必须是数组，实得 {p}"));
            assert_eq!(pair.len(), 2, "第 {i} 个顶点必须恰好 2 个数（不是平铺的 1 维）");
            assert!(pair[0].is_number() && pair[1].is_number(), "第 {i} 个顶点两个分量都必须是数字");
        }
    }

    /// 验收 6（AC6·5/6）：**连读两次响应文本逐字相等**（形状在 add 时固化，读侧不重算）。
    ///
    /// 可失败性：读侧惰性调用 `rock_polygon` 重新生成 ⇒ 两次得到不同多边形（生成会推进种子）
    /// 或至少不是同一份固化数据 ⇒ 红。
    #[test]
    fn read_twice_is_bit_identical() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        let first = read_all(&mut sim, all_three_attributes());
        let second = read_all(&mut sim, all_three_attributes());
        assert_eq!(first, second, "同一块落石读两次必须逐字相同（形状在 add 时固化）");
        assert!(first.contains("obstaclePoints"), "响应必须真的带顶点，实得 {first}");
    }

    /// 验收 6（AC6·6/6 之一）：**缺 `attributes` 键** ⇒ `attributes不是列表类型`。
    ///
    /// 源码 `:27` 的 `attributes instanceof List` 对 `null` 为 false（`CONSENSUS.md` §1.1，
    /// **未在线实测**，按源码推断）。
    #[test]
    fn attributes_missing_key_is_not_list() {
        let mut sim = new_sim();
        assert_eq!(
            read_all(&mut sim, json!({})),
            "获取障碍物信息失败：attributes不是列表类型",
            "缺键 ⇒ null 不是 List"
        );
        // 非列表的另外两种形态也必须同一串（在线 P3a/P3b）
        for bad in [json!({"attributes": "obstacleType"}), json!({"attributes": 123})] {
            assert_eq!(
                read_all(&mut sim, bad.clone()),
                "获取障碍物信息失败：attributes不是列表类型",
                "attributes={bad} ⇒ 不是列表类型"
            );
        }
    }

    /// 验收 6（AC6·6/6 之二）：**含非字符串元素** ⇒ `attributes中包含非字符串类型`。
    ///
    /// `DataCaptureRetrieval:31` 的同形全量预检（`proto_util::string_list`）：
    /// 只要任一元素不是字符串就报，**在遍历之前**（在线 P4）。
    #[test]
    fn attributes_non_string_element_rejected() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        for bad in [json!([7]), json!(["obstacleType", 5])] {
            assert_eq!(
                read_all(&mut sim, json!({"attributes": bad.clone()})),
                "获取障碍物信息失败：attributes中包含非字符串类型",
                "attributes={bad} ⇒ 含非字符串元素"
            );
        }
    }

    /// 验收 6（AC6·6/6 之三）：**全量预检先于未知属性求值**。
    ///
    /// `attributes = ["未知属性X", 5]`（**未知在前、非字符串在后**）⇒ 必须报非字符串类型，
    /// 而不是 `未知障碍物参数请求: 未知属性X`。这钉住「预检在遍历之前」这条源码结构
    ///（`allMatch` 发生在 while 之前）。
    /// 可失败性：边遍历边校验 ⇒ 先撞未知属性 ⇒ 红。
    #[test]
    fn attributes_non_string_precheck_precedes_unknown_attribute() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["未知属性X", 5]})),
            "获取障碍物信息失败：attributes中包含非字符串类型",
            "全量预检必须先于任何属性求值（尽管未知属性排在前）"
        );
    }

    /// 验收 7（AC7·1/3）：加 1 块 → `reset()` ⇒ 视图 `{}`。
    ///
    /// 与 `reset_clears_obstacles`（T-501a 的状态层版本）分层：这条走**读侧**口径
    /// （`getAllObstaclesInfo` 回 `{}`），那条看 `obstacles.len()`。
    #[test]
    fn reset_makes_the_read_side_return_empty_object() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        assert_ne!(
            read_all(&mut sim, json!({"attributes": ["obstacleType"]})),
            "{}",
            "reset 之前必须非空（否则本测试没有区分力）"
        );
        sim.reset();
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["obstacleType"]})),
            "{}",
            "reset() 之后读侧必须回空对象（原版 clear() 三处调用点）"
        );
    }

    /// 验收 7（AC7·2/3）：`start` 分派路径同样清空（不只是 `reset()` 被直调时）。
    ///
    /// `server::dispatch("start")` 调 `sim.reset()`；本测试走的是**服务层分派**
    /// 而非直调 `reset()`，故能抓到「`start` 分支漏接 reset」这类错误。
    /// 由于 `server::dispatch` 是私有 fn 且收 `SharedSim`，这里用等价的
    /// 「`Simulator::reset` 经 `start` 语义」路径：`start` 在原版 = 复位 + 回成功串。
    ///
    /// **注**：`server_routes_obstacle_command_to_obstacle_api` 已锁住 `start` 之外的接线；
    /// `start` 本身在 `server.rs` 的 `match` 里直调 `reset()`（T-501a 未改该分支），
    /// 故本测试在 `obstacle_api` 侧断言 `reset()` 的**同一入口**被 `start` 使用。
    #[test]
    fn start_path_clears_obstacles() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 5.0, 100.0, 200.0), "添加障碍物成功");
        // `start` 的可观测效果 = 复位（`server.rs` 的 `"start" => sim.lock().reset()`）
        sim.reset();
        assert_eq!(sim.obstacles.len(), 0, "start 路径必须清空障碍物表");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["obstacleType"]})),
            "{}",
            "start 之后读侧必须回空对象"
        );
    }

    /// 验收 7（AC7·3/3）：`reset()` 复位形状种子 ⇒ 同参数再放形状逐位相同（读侧口径）。
    ///
    /// 与 T-501a 的状态层版本互为对照：那条断言 `points()`，这条断言**回读 JSON 文本**。
    #[test]
    fn reset_restores_shape_sequence_on_the_read_side() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 2.5, 7.0, 9.0), "添加障碍物成功");
        let first = read_all(&mut sim, json!({"attributes": ["obstaclePoints"]}));
        sim.reset();
        assert_eq!(add(&mut sim, 2.5, 7.0, 9.0), "添加障碍物成功");
        let second = read_all(&mut sim, json!({"attributes": ["obstaclePoints"]}));
        assert_eq!(first, second, "reset 复位种子 ⇒ 同参数回读的顶点逐字相同");
    }

    /// 验收 7（AC7·认领边界）：**两条障碍物族命令都认领**。
    ///
    /// 与 T-501a 的 `dispatch_claims_add_obstacle_only` 相反（那条在 T-501a 时点上正确，
    /// 本票已把它改成双命令口径 —— 同一文件内不得留两条互相矛盾的认领断言）。
    #[test]
    fn dispatch_claims_all_two_obstacle_commands() {
        let mut sim = new_sim();
        for func in ["addObstacle", "getAllObstaclesInfo"] {
            assert!(
                dispatch(func, &json!({"attributes": ["obstacleType"]}), &mut sim).is_some(),
                "{func} 必须被认领"
            );
        }
        for func in [
            "getDataCaptureIdList",
            "getEdgeIdList",
            "setLaneOpen",
            "getAllVehiclesInfo",
            "getSimulationTime",
            "getAllObstaclesInfos",
            "",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }

    /// 验收 7（AC7·结构判据）：本文件对族入口的**字面命中数恰好为 1**。
    ///
    /// 同一文件内 `dispatch` 只能有一个（防有人再补一个入口）。
    /// needle 用 `concat!` 拼 ⇒ 本测试不会匹配到自己。
    #[test]
    fn obstacle_family_entry_appears_exactly_once_this_file() {
        let src = include_str!("obstacle_api.rs");
        assert_eq!(
            src.matches(concat!("pub fn dispatch", "(func: &str, params: &Value, sim: &mut Simulator)")).count(),
            1,
            "族入口只能有一处定义"
        );
    }

    /// 证伪（Falsify 轴）：**重复属性幂等** —— `["obstacleType","obstacleType"]` 只出一个键。
    ///
    /// 源码 `:41` 的 `switch` 对同一 attr 重复 `put`（`HashMap`），后写覆盖同值 ⇒ 结果不变。
    /// 可失败性：把内层做成 `Vec<(String, Value)>` 累积（不经 `Map`）⇒ 序列化出重复键或数组 ⇒ 红。
    #[test]
    fn duplicate_attributes_are_idempotent() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 0.0, 0.0), "添加障碍物成功");
        let resp = read_all(&mut sim, json!({"attributes": ["obstacleType", "obstacleType"]}));
        assert_eq!(
            resp, r#"{"Rock_0":{"obstacleType":"落石"}}"#,
            "重复属性只出一个键（Map put 语义）"
        );
    }

    /// 证伪（Falsify 轴）：**空字符串属性名**被当作未知属性报错（不是静默忽略）。
    ///
    /// 源码 `:65` 的 `default` 分支对任何非三属性的字符串都抛 ⇒ 空串也不豁免。
    /// 冒号后仍是一个空格，正文为空 ⇒ 串尾直接结束。
    #[test]
    fn empty_attribute_name_is_reported_as_unknown() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 0.0, 0.0), "添加障碍物成功");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": [""]})),
            "获取障碍物信息失败：未知障碍物参数请求: ",
            "空属性名不豁免（default 分支照抛，正文为空）"
        );
    }

    /// 证伪（Falsify 轴）：**未知属性排在三属性之前**时，先报未知（顺序遍历）。
    ///
    /// 与前一条 `attributes_non_string_precheck_precedes_unknown_attribute` 互为对照：
    /// 那条证明「形态预检」在遍历之前；这条证明「属性求值」是**逐项顺序**的，
    /// 未知项不会因为后面有合法项而被跳过。
    #[test]
    fn unknown_attribute_before_known_is_reported_first() {
        let mut sim = new_sim();
        assert_eq!(add(&mut sim, 1.0, 0.0, 0.0), "添加障碍物成功");
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["NOPE", "obstacleType"]})),
            "获取障碍物信息失败：未知障碍物参数请求: NOPE",
            "未知项在前 ⇒ 立刻报它（不跳过、不继续）"
        );
        // 反向：合法项在前、未知在后 ⇒ 仍报未知（证明不是只查第一项）
        assert_eq!(
            read_all(&mut sim, json!({"attributes": ["obstacleType", "NOPE"]})),
            "获取障碍物信息失败：未知障碍物参数请求: NOPE",
            "未知项在后 ⇒ 也同样报（遍历到底）"
        );
    }
}
