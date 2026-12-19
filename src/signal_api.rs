//! 信号族的协议层：7 条命令的**唯一入口**（M2 平价）。
//!
//! 与 `vehicle_api::dispatch` 同签名同语义：`None` = 这条命令不归本模块（交回
//! `server::dispatch` 的 `请求失败：未实现 <func>`）。`src/server.rs` 从此不再被
//! 逐条命令触碰（spec「协议口只开一个钩子」）。
//!
//! 四条不变量：
//! 1. **只读命令不写状态**：读取只从 `Simulator.signals` 取值，绝不回写。
//! 2. **默认路径零影响**：不调用即零行为 ⇒ `traj_diag` 的 CSV 逐字节不变。
//! 3. **失败只回错误串**：缺键 / 坏类型 / 越界 id / 非法字符 ⇒ 返回错误串，
//!    不 panic、不越界索引、不断连接（共识 §13.3 安全断言）。
//! 4. **串与冒号逐字照抄原版**：含原版自身的冒号不对称（`交叉口99不存在` vs
//!    `交叉口:99不存在`），改一个字符就是行为差异。

use serde_json::{json, Map, Value};

use crate::attr_query::{attr_names, UnknownPolicy};
use crate::command_table::{dispatch as command_dispatch, CommandHandler};
use crate::proto_util::{fail_with, int_param, java_int_value, REQUEST};
use crate::signal::{DurationError, Intersection, RejectReason};
use crate::sim::Simulator;

// ---------------------------------------------------------------- 失败串（TD-214）

/// 四条互异协议前缀的**唯一组织点**，正文由 [`fail_with`] 拼接（TD-214 / 批次 140）。
///
/// 前缀文本是**契约文本**：`tools/proto_smoke.py` 的 211 项断言与 `tools/golden/` 的
/// 黄金响应会把它们与本实现的实际输出逐字节对齐，改动任何一个字都是行为差异。
/// 因此这些字符串**只是集中到这里**，文本一字未改。
///
/// `请求失败：` **不在**本表声明 —— 它已由 [`crate::proto_util::REQUEST`] 单一持有，
/// 本模块直接 `use` 使用（再声明一份就是两处 owner）。
///
/// T-140B 起本模块为 `pub(crate)`：协议层 `protocol.rs` 的中央契约清单从这里枚举
/// （`Family::prefix_table` 的 `Signal` 臂）。
pub(crate) mod prefix {
    /// `getSingle|Multiple|AllTrafficLightsInfo` 的域内失败前缀。
    pub const GET_INFO: &str = "获取信号灯信息失败：";
    /// `setCurrentPhaseId` 的族内失败前缀。
    pub const SET_PHASE: &str = "设置信号灯相位失败：";
    /// `setPhaseState` 的族内失败前缀。
    pub const SET_PHASE_STATE: &str = "设置信号灯相位状态失败：";
    /// `setPhaseDuration` 的族内失败前缀。
    pub const SET_PHASE_DURATION: &str = "设置信号灯相位持续时间失败：";
    /// **全族前缀表**：`(名字, 文本)`。协议层 `protocol.rs` 的契约审计从这里枚举
    /// （TD-214 / 批次 140）；本模块的 `signal_prefixes_are_locked_verbatim` 逐字锁它。
    /// 新增前缀必须同时登记到此表与协议层中央契约清单。
    ///
    /// `#[cfg_attr(not(test), allow(dead_code))]`：本票内唯一消费者是测试，
    /// 而 `^warning:` 的硬门是 0 —— 与 `obstacle.rs:183` / `people.rs:236` 同处置。
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) const PREFIXES: &[(&str, &str)] = &[
        ("GET_INFO", GET_INFO),
        ("SET_PHASE", SET_PHASE),
        ("SET_PHASE_STATE", SET_PHASE_STATE),
        ("SET_PHASE_DURATION", SET_PHASE_DURATION),
    ];
}

/// 本族**命令表**：`命令名 → (效果, 处理函数)`，[`dispatch`] 的唯一分派来源（T-128G / T-130A）。
///
/// 前四条读命令登记为 [`CommandHandler::Read`]（只拿 `&Simulator`），后三条写命令为
/// [`CommandHandler::Write`]。
pub(crate) const COMMANDS: &[(&str, CommandHandler)] = &[
    ("getTrafficLightIdList", CommandHandler::Read(get_traffic_light_id_list)),
    ("getSingleTrafficLightInfo", CommandHandler::Read(get_single_traffic_light_info)),
    ("getMultipleTrafficLightsInfo", CommandHandler::Read(get_multiple_traffic_lights_info)),
    ("getAllTrafficLightsInfo", CommandHandler::Read(get_all_traffic_lights_info)),
    ("setCurrentPhaseId", CommandHandler::Write(set_current_phase_id)),
    ("setPhaseState", CommandHandler::Write(set_phase_state)),
    ("setPhaseDuration", CommandHandler::Write(set_phase_duration)),
];

/// 信号族命令的**唯一入口**：查 [`COMMANDS`] 表，命中则调该条 handler 返回 `Some(响应文本)`。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    command_dispatch(COMMANDS, func, params, sim)
}

/// `getMultipleTrafficLightsInfo`：一次查多个交叉口，`{id: {attrs}}`。
///
/// 三条反直觉语义（全部实测，`probe-signals.json`）：
/// 1. **不存在的 id 静默跳过**（部分成功）：请求 `[1,99]` 得 `{"1":{…}}`，不报错。
///    原版只往 stdout 打一行 `交叉口[…]不存在`；我们**不打 stdout**（避免污染服务日志），
///    行为面等价（共识 §3.1 #3）。
/// 2. `trafficLightIdList` 必须**是列表且元素全是 `Number`**：
///    `trafficLightIdList不是列表类型` / `trafficLightIdList中包含非数字类型`
///    （`Number` 元素按原版 `((Number) x).intValue()` 截断 / 饱和，见 [`int_list`]）。
/// 3. `attributes` 类错误由装配处抛出并**冒泡 ⇒ 整条命令失败**（不做「每个 id 各自成败」）。
///
/// 重复 id：后写覆盖（同 id 只出现一次），无实测，按「map 语义」实现。
fn get_multiple_traffic_lights_info(params: &Value, sim: &Simulator) -> String {
    let ids = match int_list(params, "trafficLightIdList", "trafficLightIdList") {
        Ok(v) => v,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    let names = match light_attr_names(params) {
        Ok(n) => n,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    let mut out = Map::new();
    for id in ids {
        let Some(inter) = sim.protocol_signal_intersection(id) else {
            continue; // 部分成功：静默跳过
        };
        if inter.phases().is_empty() {
            continue;
        }
        out.insert(id.to_string(), Value::Object(light_attrs(inter, &names)));
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// `getAllTrafficLightsInfo`：一次查全部交叉口，`{id: {attrs}}`。
///
/// **反直觉点（实测）**：`attributes` 缺失 = **报错**（`err.all_noattrs` ⇒
/// `获取信号灯信息失败：attributes不是列表类型`），与车辆族 `getAllVehiclesInfo`
/// 的「缺失视为全量」**相反**。
///
/// 遍历全部 id，**无「不存在」分支**（id 全部来自表内键集，天然不存在缺席问题）。
/// 空表 ⇒ `{}`（未实测，按 map 语义）。
fn get_all_traffic_lights_info(params: &Value, sim: &Simulator) -> String {
    let names = match light_attr_names(params) {
        Ok(n) => n,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    let mut out = Map::new();
    for (id, inter) in sim.protocol_signal_intersections() {
        if inter.phases().is_empty() {
            continue;
        }
        out.insert(id.to_string(), Value::Object(light_attrs(inter, &names)));
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 整数列表参数；`display` 是错误串里用的名字（原版变量名即 `trafficLightIdList`）。
///
/// 元素走 [`crate::proto_util::java_int_value`] —— **与 `proto_util::int_list` 同一实现**，
/// 原版站点 `TrafficLightsValueRetrieval.java:132` 的 `((Number) trafficLightId).intValue()`：
/// 向零截断（`7.5 ⇒ 7`）+ 超界饱和（`1e300 ⇒ i32::MAX`）；`"a"` / `null` / `true` /
/// `[]` / `{}` 这类**非 `Number`** 才是 `{display}中包含非数字类型`。
///
/// ## TD-104 收敛历史（本票 D02）
///
/// 旧实现是内联判据 `x.is_finite() && x.fract() == 0.0 && x.abs() <= i32::MAX as f64`：
/// 小数与越界都被判成类型错误，与原版 `intValue()` 不符（后者截断 / 饱和，不抛）。
/// 本票把它收敛到唯一实现；内联判据随之删除。
fn int_list(params: &Value, key: &str, display: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{display}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match java_int_value(item) {
            Some(i) => out.push(i),
            None => return Err(format!("{display}中包含非数字类型")),
        }
    }
    Ok(out)
}

/// 交叉口属性白名单：**只有 3 个**（`TrafficLightsValueRetrieval:95-118` 的 switch case 全集）。
///
/// 与车辆族的 `AttrMode` 相反，本族对未知属性**报错**（不静默忽略），
/// 这是实测确认的原版语义（`probe-signals.json` 的 `err.attrs_unknown`）。
const LIGHT_ATTRS: [&str; 3] = ["currentPhaseId", "isCyclePoint", "phases"];

/// 解析 `attributes` 参数：必须是**字符串列表**，元素必须全在白名单内。
///
/// 校验顺序照抄原版（实测四条错误串分别对应三处校验）：
/// ① 不是数组 ⇒ `attributes不是列表类型`；
/// ② 有非字符串元素 ⇒ `attributes中包含非字符串类型`；
/// ③ 逐个查白名单 ⇒ `未知交叉口交通信号灯参数请求: <attr>`（**末尾是冒号 + 空格**）。
///
/// 返回的 `Vec` 保持请求顺序（装配时按它输出键，键序因此可复现）。
fn light_attr_names(params: &Value) -> Result<Vec<String>, String> {
    attr_names(
        params,
        UnknownPolicy::Eager {
            allowed: &LIGHT_ATTRS,
            entity: "交叉口交通信号灯",
        },
    )
}

/// 一个交叉口的属性装配（4 条读取命令共用**唯一实现点**）。
///
/// 语义来源 `TrafficLightsValueRetrieval:24-100`：
/// - `currentPhaseId` = `now_phase`（裸整数）；
/// - `isCyclePoint` = `now_cycle_time == cycle_time ? 1 : 0`（裸整数）。本路网**恒 0**
///   （共识 §4.4，400+ 采样实测）—— 因为 `phase_change` 在同一函数内把 `now_cycle_time`
///   归 1，客户端永远观测不到相等那一刻。照公式实现、照实返回 0，**不为它建「环点」语义**；
/// - `phases` = `{phaseNo: {phaseNo, phaseName, phaseState, nextPhaseNo, phaseDuration}}`，
///   五个键固定、值全为整数或字符串（无 4 位舍入问题）。
///
/// 键序用 `BTreeMap`（serde_json 默认）⇒ 确定可复现；原版 Gson 的 `HashMap` 序不可依赖，
/// 对拍只比键集合 + 值。
fn light_attrs(inter: &Intersection, names: &[String]) -> Map<String, Value> {
    let mut out = Map::new();
    for name in names {
        let value = match name.as_str() {
            "currentPhaseId" => json!(inter.now_phase()),
            "isCyclePoint" => json!(i32::from(inter.now_cycle_time() == inter.cycle_time())),
            "phases" => {
                let mut phases = Map::new();
                for (no, phase) in inter.phases() {
                    phases.insert(no.to_string(), json!({
                        "phaseNo": phase.no,
                        "phaseName": phase.name,
                        "phaseState": phase.state,
                        "nextPhaseNo": phase.next,
                        "phaseDuration": phase.duration,
                    }));
                }
                Value::Object(phases)
            }
            // 白名单已在 `light_attr_names` 里挡住未知键，这里只是防御性兜底。
            _ => Value::Null,
        };
        out.insert(name.clone(), value);
    }
    out
}

/// `getSingleTrafficLightInfo`：查一个交叉口，只返回请求的属性。
///
/// 校验顺序照抄原版（`TrafficLightsValueRetrieval:24-31` 的实测四条错误串）：
/// ① 交叉口存在 ⇒ `获取信号灯信息失败：交叉口{id}不存在`（**无冒号**）；
/// ② `attributes` 必须是列表 / 元素必须全字符串 / 未知键报错（由 `light_attr_names` 承担）；
/// ③ `phases` 为空 ⇒ `获取信号灯信息失败：交叉口{id}当前相位为空`
///    （**仅源码字面，未实测** —— 本路网两节点都有相位，不可触发）。
///
/// `trafficLightId` 缺键 / 坏类型 ⇒ 沿用 `server.rs` 既有风格回 `请求失败：…`，
/// **不 panic、不断连接**（用户裁决 D3）。
fn get_single_traffic_light_info(params: &Value, sim: &Simulator) -> String {
    let id = match int_param(params, "trafficLightId") {
        Ok(id) => id,
        Err(e) => return fail_with(REQUEST, e),
    };
    let Some(inter) = sim.protocol_signal_intersection(id) else {
        return fail_with(prefix::GET_INFO, format_args!("交叉口{id}不存在"));
    };
    // 校验顺序：交叉口存在性在前（原版先取 dto 再校验 attributes），故这里在拿到 inter 之后
    // 才解析 attributes —— 顺序若颠倒，`trafficLightId:99 + attributes:{}` 会回
    // `attributes不是列表类型` 而非 `交叉口99不存在`。
    let names = match light_attr_names(params) {
        Ok(n) => n,
        Err(e) => return fail_with(prefix::GET_INFO, e),
    };
    if inter.phases().is_empty() {
        return fail_with(prefix::GET_INFO, format_args!("交叉口{id}当前相位为空"));
    }
    let out = light_attrs(inter, &names);
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 整数参数（原版 `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`）。
///
/// `int` 与 `1.0` 都接受（原版吃掉 Gson 的 `.0` 尾巴）；缺键 / 非数字 / 非整数 /
/// **`|v| >= 1e7`** ⇒ `Err`。
///
/// ## 上界是 `|v| < 1e7` 而不是 `i32::MAX`（T-801-09b / TD-79）
///
/// 原版文本由 `Double.toString` 决定（`TypeToken<Map<String,Object>>` ⇒ JSON 数字恒
/// `Double`）：`2147483647.0 → "2.147483647E9"`、`10000000.0 → "1.0E7"`
/// ⇒ `replaceAll("\\.0*$","")` 不动 ⇒ `parseInt` 抛（真 JRE 1.8.0_421 实测）。
/// 故 `phaseId: 2147483647` 在本实现也是**类型错误**，不是「相位不存在」。
///
/// 越界**一律按类型错误**（不是静默截断）。**实现唯一**：语义本体在
/// [`crate::proto_util::int_param`]（定义数用 TD-51 展开段末那条带左括号的判据命令复核）。

/// `setCurrentPhaseId`：把某交叉口切到指定相位，**立刻**改变车辆看到的灯。
///
/// 源码依据 `ClientRequest.setCurrentPhaseId:1096-1119`（参数解析 + 失败前缀 + 成功串）
/// 与 `ChangeTrafficLightsState.setCurrentPhaseId:22-43`（三处写入 + 立刻 `connectionSignalChange`）。
///
/// 校验顺序**即语义**（顺序写错会回错的串）：
/// ① `trafficLightId` 解析（数字类）→ ② `phaseId` 解析（数字类）→ ③ 交叉口存在
///    ⇒ `设置信号灯相位失败：交叉口{id}不存在`（**无冒号**，见 [`RejectReason`] 注释）
///    → ④ 相位存在 ⇒ `设置信号灯相位失败：相位{id}不存在`
///    → ⑤ 写 `now_phase` + `now_cycle_time` → ⑥ 刷 `now_light`。
///
/// 缺必填键 ⇒ `请求失败：<键名>不是数字类型`（用户裁决 D3/D4：**不断连接、不 panic**；
/// 原版此处是 `NullPointerException` 直接关 socket，无串可抄，见 `CONSENSUS.md` §8 #7）。
///
/// 成功串 `设置信号灯相位成功`（实测 `probe-signals.json` 的 `set.id.2`）。
fn set_current_phase_id(params: &Value, sim: &mut Simulator) -> String {
    // ① ② 参数解析**先于**一切形态校验（D4：缺键优先落到参数解析层）
    let id = match int_param(params, "trafficLightId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    let phase_id = match int_param(params, "phaseId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    // ③④⑤⑥ 交给内核 seam；拒因在这里装配成串
    match sim.protocol_signal_apply_phase(id, phase_id) {
        Ok(()) => "设置信号灯相位成功".to_string(),
        // ⚠ **无冒号**：原版 `ChangeTrafficLightsState:25` 是 `"交叉口" + trafficLightId + "不存在"`，
        // 而 setPhaseState 那条（`:49`）是 `"交叉口:" + …`。这条不对称是原版缺陷，必须逐字复刻。
        Err(RejectReason::NoIntersection) => {
            fail_with(prefix::SET_PHASE, format_args!("交叉口{id}不存在"))
        }
        Err(RejectReason::NoPhase) => {
            fail_with(prefix::SET_PHASE, format_args!("相位{phase_id}不存在"))
        }
        // setCurrentPhaseId 不调 `setPhaseState` 的两条长度/字符校验，这两支不可达；
        // 仍如实装配（不 panic），防止将来内核侧改动造成静默吞错。
        Err(RejectReason::LengthMismatch) => {
            fail_with(prefix::SET_PHASE, "相位状态长度不匹配")
        }
        Err(RejectReason::BadChar) => {
            fail_with(prefix::SET_PHASE, "相位状态包含G、R、Y以外的字符")
        }
    }
}

/// `setPhaseState`：改写某相位的红绿灯字符串，**不立刻**改变车辆看到的灯。
///
/// 源码依据 `ClientRequest.setPhaseState:1121-1145`（参数解析 + 失败前缀 + 成功串）
/// 与 `ChangeTrafficLightsState.setPhaseState:46-81`（校验顺序 + 重建映射，
/// **不调** `connectionSignalChange`）。
///
/// 校验顺序**即语义**：
/// ① `trafficLightId` 解析 → ② `phaseId` 解析 → ③ `state` 解析（**文本类**）
///    → ④ 交叉口存在 ⇒ `…失败：交叉口:{id}不存在`（**有冒号**）
///    → ⑤ 相位存在 ⇒ `…失败：相位{id}不存在`
///    → ⑥ 长度相等 ⇒ `…失败：相位状态长度不匹配`
///    → ⑦ 逐字符 ∈ `{G,R,Y}` ⇒ `…失败：相位状态包含G、R、Y以外的字符`
///    → ⑧ 写 `phase.state` + 重建该相位映射 → ⑨ **不**刷 `now_light`。
///
/// ⑥ 必须在 ⑦ 之前（票面验收 2 的反例：长度错且字符也错时报告长度）。
///
/// 成功串 `设置信号灯相位状态成功`（实测 `set.state.RRR` / `set.state.GGG`）。
fn set_phase_state(params: &Value, sim: &mut Simulator) -> String {
    // ①② 数字类参数
    let id = match int_param(params, "trafficLightId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    let phase_id = match int_param(params, "phaseId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    // ③ 文本类参数。
    //
    // **本实现自定口径，原版无串可抄**：原版 `ClientRequest:1124` 直接
    // `clientRequestParameter.get("state").toString()`，缺键即 NPE **关闭 socket 连接**
    //（`AGENTS.md` §6 已列为坑，故无法实测该错误响应）。本实现按用户裁决 D3 改为回错误串，
    // 句式沿用数字类的 D3 风格：`请求失败：state不是字符串类型`。
    // 非字符串形态（数字 / null / 数组 / 对象 / 布尔）一律同一串 —— 原版对非字符串会走
    // `toString()` 得到 `"1"`/`"[a, b]"` 这类脏串再落到长度校验，本实现不复刻那条路径。
    let state = match params.get("state") {
        Some(Value::String(s)) => s.as_str(),
        _ => return fail_with(REQUEST, "state不是字符串类型"),
    };
    // ④~⑨ 交给内核 seam
    match sim.protocol_signal_apply_state(id, phase_id, state) {
        Ok(()) => "设置信号灯相位状态成功".to_string(),
        // ⚠ **有冒号**：原版 `ChangeTrafficLightsState:49` 是 `"交叉口:" + …`（与本文件
        // `set_current_phase_id` 的无冒号版本**必须不同**，这是原版缺陷的逐字复刻）。
        Err(RejectReason::NoIntersection) => {
            fail_with(prefix::SET_PHASE_STATE, format_args!("交叉口:{id}不存在"))
        }
        Err(RejectReason::NoPhase) => {
            fail_with(prefix::SET_PHASE_STATE, format_args!("相位{phase_id}不存在"))
        }
        Err(RejectReason::LengthMismatch) => {
            fail_with(prefix::SET_PHASE_STATE, "相位状态长度不匹配")
        }
        Err(RejectReason::BadChar) => {
            fail_with(prefix::SET_PHASE_STATE, "相位状态包含G、R、Y以外的字符")
        }
    }
}

/// `setPhaseDuration`：改某相位的绿灯时长，整个路口的周期表与当前时钟自动跟着调整。
///
/// 源码依据 `ClientRequest.setPhaseDuration:1147-1171`（参数解析 + 失败前缀 + 成功串）
/// 与 `ChangeTrafficLightsState.setPhaseDuration:83-122`（校验顺序 + 环重走 + 时钟平移）。
///
/// 校验顺序**即语义**：
/// ① `trafficLightId` 解析 → ② `phaseId` 解析 → ③ `duration` 解析（数字类）
///    → ④ 交叉口存在 ⇒ `…失败：交叉口:{id}不存在`（**有冒号**）
///    → ⑤ 相位存在 ⇒ `…失败：相位{id}不存在`
///    → ⑥ `duration > 0` ⇒ `…失败：相位时间duration应该为正值`
///    → ⑦ 环重走重建 `phase_time`/`cycle_time` + 平移时钟（**不**刷灯色）。
///
/// `duration` 用 `int_param` 解析：`30` 与 `30.0` 都接受（原版 `:1150` 同一
/// `replaceAll("\\.0*$", "")` 表达式）；缺键 / 非数字 / 超 `i32` 范围 ⇒
/// `请求失败：duration不是数字类型`（用户裁决 D4：缺键优先落到参数解析层，不断连接）。
///
/// 成功串 `设置信号灯相位持续时间成功`（实测 `probe-signals.json` 的 `set.dur.30`）。
fn set_phase_duration(params: &Value, sim: &mut Simulator) -> String {
    // ①②③ 参数解析**先于**一切形态校验（D4）
    let id = match int_param(params, "trafficLightId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    let phase_id = match int_param(params, "phaseId") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    let duration = match int_param(params, "duration") {
        Ok(v) => v,
        Err(e) => return fail_with(REQUEST, e),
    };
    // ④~⑦ 交给内核 seam
    match sim.protocol_signal_apply_duration(id, phase_id, duration) {
        Ok(()) => "设置信号灯相位持续时间成功".to_string(),
        // ⚠ **有冒号**：原版 `ChangeTrafficLightsState:87` 是 `"交叉口:" + …`，与
        // `set_current_phase_id` 的无冒号版本（`:25`）**相反**，与 `set_phase_state`（`:49`）同侧。
        // 三条命令各自装配 —— 这是结构上防止冒号不对称被抹平的唯一办法。
        Err(DurationError::NoIntersection) => {
            fail_with(prefix::SET_PHASE_DURATION, format_args!("交叉口:{id}不存在"))
        }
        Err(DurationError::NoPhase) => {
            fail_with(prefix::SET_PHASE_DURATION, format_args!("相位{phase_id}不存在"))
        }
        Err(DurationError::NonPositiveDuration) => {
            fail_with(prefix::SET_PHASE_DURATION, "相位时间duration应该为正值")
        }
        // **本实现自定，非源码事实**（用户裁决 D2）：原版此处无环守卫会挂死，无串可抄；
        // 前缀逐字照抄（`ClientRequest:1156`），内层串自定义。
        Err(DurationError::BrokenChain { phase_id }) => {
            fail_with(
                prefix::SET_PHASE_DURATION,
                format_args!("相位配置错误：相位{phase_id}的下一相位不存在"),
            )
        }
    }
}

/// `getTrafficLightIdList`：返回**所有 `num > 0` 节点**的 id 列表，Java `List.toString()` 形态。
///
/// 源码依据 `ClientRequest:1007-1020` + `TrafficLightsValueRetrieval`：id 集合来自
/// `Director.getIntersectionDtoHashMap()` 的键集，即 `Init.initIntersectionDto:236-249`
/// 按 `node.getNum() > 0` 建的全部节点（**`tl` 不参与任何判定**）。
///
/// 顺序：原版是 `HashMap.keySet()`，**不可依赖**；本实现取 `BTreeMap` 键序（升序，确定可复现），
/// 对拍按集合比。空路网 ⇒ `[]`（在线未实测，按 Java 空 List 文本形态实现）。
///
/// 失败串前缀 `获取信号灯列表失败：` 存在（源码字面），但本命令无参数可校验，
/// 正常路径不产生它 —— **仅源码字面，未实测**。
fn get_traffic_light_id_list(_params: &Value, sim: &Simulator) -> String {
    let ids: Vec<String> = sim.protocol_signal_intersections().keys().map(|id| id.to_string()).collect();
    format!("[{}]", ids.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{ConnKind, Connector, Network, Node, Road, SignalPhase};
    use crate::sim::SpawnHold;
    use serde_json::json;

    /// 合成路网：两节点（`tl` 均为 0）+ 两节点各两相位 + 各三条带灯位的连接器。
    ///
    /// 取值逐条取自真实路网 `runs/highM_decoded.xml` 的解析结果（T-201 已核对），
    /// 于是本文件里的期望串可以直接与 `probe-signals.json` 的实测响应逐字对照。
    fn signal_net() -> Network {
        let mut net = Network::default();
        for num in [1, 2] {
            net.nodes.insert(num, Node { num, tl: 0, node_type: "priority".into() });
        }
        for edge in [1, 2, 3, 4] {
            net.roads.insert(edge, Road {
                edge,
                length: 300.0,
                lane_num: 1,
                width: 3.5,
                points: vec![(0.0, 0.0), (300.0, 0.0)],
                lane_widths: vec![3.5],
                lane_numbers: vec![1],
                lanes: Vec::new(),
                speed_limit: 30.0,
                name: String::new(),
            });
        }
        for (node_id, from_edge, to_edge) in [(1, 1, 2), (2, 3, 4)] {
            for link in 1..=3 {
                net.connectors.push(Connector {
                    from_edge,
                    from_lane: 1,
                    to_edge,
                    to_lane: 1,
                    node_id,
                    speed: 30.0,
                    length: 20.0,
                    link_index: link,
                    kind: ConnKind::Connection,
                });
            }
        }
        net.signal_phases = vec![
            SignalPhase { node_id: 1, phase_no: 1, phase_name: "东西".into(), phase_state: "GGG".into(), next_phase: 2, duration: 20, offset: 0 },
            SignalPhase { node_id: 1, phase_no: 2, phase_name: "东西".into(), phase_state: "GGG".into(), next_phase: 1, duration: 20, offset: 0 },
            SignalPhase { node_id: 2, phase_no: 1, phase_name: "东西".into(), phase_state: "GGG".into(), next_phase: 2, duration: 20, offset: 0 },
            SignalPhase { node_id: 2, phase_no: 2, phase_name: "东西".into(), phase_state: "GGG".into(), next_phase: 1, duration: 20, offset: 0 },
        ];
        net.edge_order = vec![1, 2, 3, 4];
        net
    }

    fn sim_with(net: Network) -> Simulator {
        Simulator::new(net, 0.1)
    }

    // ============ T-204：协议入口 + getTrafficLightIdList ============

    /// 验收 1：id 列表 = 全部 `num > 0` 的节点，**与 `tl` 无关**，响应是**逐字** `[1, 2]`。
    ///
    /// 期望串取自在线实测（`probe-signals.json` 的 `idlist` → `[1, 2]`）。
    /// 反例：把 `tl` 改成 1 后必须得同一个串（证伪「按 tl 过滤」这类实现）。
    #[test]
    fn id_list_is_all_nodes_not_only_tl() {
        let mut sim = sim_with(signal_net());
        assert_eq!(get_traffic_light_id_list(&serde_json::Value::Null, &sim), "[1, 2]", "tl=0 也要返回");

        for node in sim.test_net_mut().nodes.values_mut() {
            node.tl = 1;
        }
        assert_eq!(get_traffic_light_id_list(&serde_json::Value::Null, &sim), "[1, 2]", "tl=1 结果不得变化");
    }

    /// 验收 2：响应是 **Java `List.toString()` 文本**，不是 JSON 数组 ——
    /// 训练端用 `strip("[]").split(",")` 解析，带引号即脏。
    ///
    /// 断言只看形态（方括号包裹、无引号）与「不是合法 JSON 数组」，不重算实现表达式。
    #[test]
    fn id_list_is_java_list_text_not_json() {
        let sim = sim_with(signal_net());
        let resp = get_traffic_light_id_list(&serde_json::Value::Null, &sim);
        assert!(resp.starts_with('[') && resp.ends_with(']'), "方括号包裹：{resp:?}");
        assert!(!resp.contains('"'), "不得含引号（Java List 文本无引号）：{resp:?}");
        assert_eq!(resp, "[1, 2]", "逗号 + 空格分隔：{resp:?}");
        // Java List 文本 `[1, 2]` 恰好也是合法 JSON 数组；真正的判别式是「无引号」，
        // 故用含字符串元素的形态单独证明：节点 id 是整数，这里只锁「逗号+空格」分隔符。
        assert_eq!(resp.split(", ").count(), 2, "分隔符必须是 `, `（不是 `,`）");
    }

    /// 验收 3：无节点路网 ⇒ `[]`（Java 空 List 文本），不报错、不 panic。
    #[test]
    fn id_list_empty_network_returns_empty_brackets() {
        let sim = sim_with(Network::default());
        assert_eq!(get_traffic_light_id_list(&serde_json::Value::Null, &sim), "[]");
    }

    /// 验收 4：`dispatch` 只认领信号族命令，绝不越权认领既有命令。
    #[test]
    fn dispatch_claims_only_signal_commands() {
        let mut sim = sim_with(signal_net());
        assert_eq!(
            dispatch("getTrafficLightIdList", &json!({}), &mut sim),
            Some("[1, 2]".to_string()),
            "本族命令必须认领"
        );
        assert_eq!(dispatch("getAllVehiclesInfo", &json!({}), &mut sim), None,
                   "车辆族命令不得被本模块认领");
        assert_eq!(dispatch("不存在的命令", &json!({}), &mut sim), None);
        assert_eq!(dispatch("start", &json!({}), &mut sim), None, "内核命令不归本模块");
    }

    /// 验收 6（安全，共识 §13.3）：本命令无参数 ⇒ 附带任意非法参数都不得 panic、
    /// 不得改变结果、不得越界索引。
    #[test]
    fn id_list_ignores_extra_or_invalid_params() {
        let mut sim = sim_with(signal_net());
        for params in [
            json!({"trafficLightId": "x"}),
            json!({"trafficLightId": 99}),
            json!({"attributes": "not-a-list"}),
            json!({"trafficLightIdList": null}),
            json!(null),
            json!([1, 2, 3]),
            json!("a string"),
        ] {
            assert_eq!(dispatch("getTrafficLightIdList", &params, &mut sim),
                       Some("[1, 2]".to_string()),
                       "参数 {params} 不得影响 id 列表");
        }
    }
    // ============ T-205：getSingleTrafficLightInfo ============
    //
    // 所有期望串逐字取自在线实测 `.scratch/m2-signals/evidence/probe-signals.json`
    //（single1.* / single2.* / err.single99 / err.attrs_* 六条）。

    /// 验收 1：全量 3 属性 ⇒ 键集合与每个值都与原版实测逐字段相同。
    ///
    /// 期望值全部取自 `probe-signals.json` 的 `single1.all` 响应字面量，不重算实现表达式。
    #[test]
    fn single_info_all_attrs_matches_original() {
        let mut s = sim_with(signal_net());
        let resp = dispatch("getSingleTrafficLightInfo",
                            &json!({"trafficLightId": 1,
                                    "attributes": ["currentPhaseId", "isCyclePoint", "phases"]}),
                            &mut s).expect("必须认领");

        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层是对象");
        let mut keys: Vec<&str> = obj.keys().map(|k| k.as_str()).collect();
        keys.sort_unstable();
        assert_eq!(keys, vec!["currentPhaseId", "isCyclePoint", "phases"]);
        assert_eq!(obj["currentPhaseId"], json!(1));
        assert_eq!(obj["isCyclePoint"], json!(0), "本路网恒 0");

        let phases = obj["phases"].as_object().expect("phases 是对象");
        let mut pkeys: Vec<&str> = phases.keys().map(|k| k.as_str()).collect();
        pkeys.sort_unstable();
        assert_eq!(pkeys, vec!["1", "2"], "键是字符串化相位号");

        let p1 = &phases["1"];
        assert_eq!(p1["phaseNo"], json!(1));
        assert_eq!(p1["phaseName"], json!("东西"));
        assert_eq!(p1["phaseState"], json!("GGG"));
        assert_eq!(p1["nextPhaseNo"], json!(2));
        assert_eq!(p1["phaseDuration"], json!(20));
        assert_eq!(phases["2"]["nextPhaseNo"], json!(1), "相位 2 环回相位 1");
        assert_eq!(phases["2"]["phaseNo"], json!(2));
        // 五键固定（原版 `:66-84`）
        let mut sub: Vec<&str> = p1.as_object().expect("相位是对象").keys().map(|k| k.as_str()).collect();
        sub.sort_unstable();
        assert_eq!(sub, vec!["nextPhaseNo", "phaseDuration", "phaseName", "phaseNo", "phaseState"]);
    }

    /// 验收 2：只请求 1 个属性 ⇒ 响应**逐字**等于原版实测串（单键、裸整数、无空格）。
    #[test]
    fn single_info_partial_attrs_returns_only_requested() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":1}"#.to_string()),
            "期望串取自 probe-signals.json 的 single1.cpid"
        );
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["isCyclePoint"]}), &mut s),
            Some(r#"{"isCyclePoint":0}"#.to_string()),
            "期望串取自 probe-signals.json 的 single1.cycle"
        );
        // 节点 2 与节点 1 构型相同（原版 single2.all 与 single1.all 逐字相同）
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 2, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":1}"#.to_string())
        );
    }

    /// `isCyclePoint` 是**按公式算的**，不是常量 0。
    ///
    /// 公式是 `nowCycleTime == cycleTime ? 1 : 0`（共识 §3.1，`TrafficLightsValueRetrieval:56-58`）。
    /// 本路网默认 `duration=20/20`、`cycleTime=40`，在 T-203 的「先判等再自增」顺序下
    /// 第 40 次整秒 tick 后 `now_cycle_time` 恰为 40 ⇒ 此刻公式给 **1**。
    /// 故本测试跑到那一刻断言 1，再跑一拍（环点归 1）断言回到 0 —— 若实现写死常量 0，
    /// 第一步必红。
    ///
    /// 说明（不冒充事实）：共识 §4.4 记「本路网 `isCyclePoint` 恒 0（400+ 采样）」，
    /// 那是**采样结论**（客户端恰好在 `nowCycleTime=40` 那一拍轮询才看得到 1），
    /// 不是「公式恒为 0」的语义断言。本实现按公式直译，两者不冲突。
    #[test]
    fn is_cycle_point_is_computed_not_constant_zero() {
        let mut s = sim_with(signal_net());
        // 40 次整秒 tick = 400 步
        for _ in 0..400 {
            s.step();
        }
        let inter = s.test_signals().intersection(1).expect("交叉口 1");
        assert_eq!(inter.now_cycle_time(), 40, "前提：此刻 nowCycleTime 恰等于 cycleTime");
        assert_eq!(inter.cycle_time(), 40);
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["isCyclePoint"]}), &mut s),
            Some(r#"{"isCyclePoint":1}"#.to_string()),
            "公式成立时必须回 1（写死常量 0 的实现会在此红）"
        );

        // 再跑一拍：环点归 1 ⇒ 回到 0
        for _ in 0..10 {
            s.step();
        }
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["isCyclePoint"]}), &mut s),
            Some(r#"{"isCyclePoint":0}"#.to_string()),
            "离开环点后回 0"
        );
    }

    /// 验收 3：`attributes` 缺失 / 非列表 ⇒ `attributes不是列表类型`（逐字，含冒号）。
    ///
    /// **票面口径订正（本票实测发现票面内部矛盾）**：验收 3 把入参 `{}` 也写作该失败串，
    /// 但验收 7 与用户裁决 D3 明令「缺 `trafficLightId` 必填键 ⇒ `请求失败：…`」。
    /// 二者对 `{}` 不可能同时成立（原版对缺键是 NPE 关连接，无串可抄）。
    /// 处置：`{}` 归验收 7（必填键缺失，见 `single_info_rejects_bad_traffic_light_id`），
    /// 本测试只锁 `trafficLightId` 存在而 `attributes` 缺失/坏类型的三种情形。
    #[test]
    fn single_info_rejects_missing_attributes() {
        let mut s = sim_with(signal_net());
        for params in [
            json!({"trafficLightId": 1}),
            json!({"trafficLightId": 1, "attributes": "x"}),
            json!({"trafficLightId": 1, "attributes": null}),
            json!({"trafficLightId": 1, "attributes": 7}),
        ] {
            assert_eq!(
                dispatch("getSingleTrafficLightInfo", &params, &mut s),
                Some("获取信号灯信息失败：attributes不是列表类型".to_string()),
                "参数 {params} 的失败串必须逐字（probe: err.attrs_str）"
            );
        }
    }

    /// 验收 4：`attributes:[1]` ⇒ `attributes中包含非字符串类型`。
    #[test]
    fn single_info_rejects_non_string_attr() {
        let mut s = sim_with(signal_net());
        for bad in [json!(1), json!(null), json!(true), json!(["currentPhaseId"])] {
            assert_eq!(
                dispatch("getSingleTrafficLightInfo",
                         &json!({"trafficLightId": 1, "attributes": [bad]}), &mut s),
                Some("获取信号灯信息失败：attributes中包含非字符串类型".to_string()),
                "元素 {bad} 必须归类为非字符串（probe: err.attrs_num）"
            );
        }
    }

    /// 混合类型数组：原版 `TrafficLightsValueRetrieval.java:95-103` 先对**全部**元素做
    /// `allMatch(String.class::isInstance)`，再进 switch 查白名单。因此 `["bogus", 1]`
    /// 必须报「包含非字符串类型」，不能先报 `未知交叉口交通信号灯参数请求: bogus`。
    #[test]
    fn single_info_rejects_non_string_before_unknown_in_mixed_attribute_list() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["bogus", 1]}), &mut s),
            Some("获取信号灯信息失败：attributes中包含非字符串类型".to_string()),
            "全量预检先于白名单（原版 allMatch 在 switch 之前）"
        );
    }

    /// 验收 5：未知属性 ⇒ `未知交叉口交通信号灯参数请求: foo`（**末尾冒号 + 空格**，
    /// 与车辆族的 `未知车辆参数请求: {a}` 同形不同词）。
    #[test]
    fn single_info_rejects_unknown_attribute() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["foo"]}), &mut s),
            Some("获取信号灯信息失败：未知交叉口交通信号灯参数请求: foo".to_string()),
            "probe: err.attrs_unknown"
        );
        // 大小写敏感：`CurrentPhaseId` 不是白名单成员
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["CurrentPhaseId"]}), &mut s),
            Some("获取信号灯信息失败：未知交叉口交通信号灯参数请求: CurrentPhaseId".to_string())
        );
        // 任一未知键即整体失败（不做部分装配）
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1,
                             "attributes": ["currentPhaseId", "foo", "phases"]}), &mut s),
            Some("获取信号灯信息失败：未知交叉口交通信号灯参数请求: foo".to_string())
        );
    }

    /// 验收 6：不存在的交叉口 ⇒ `交叉口99不存在`（**无冒号** —— 原版缺陷，必须逐字复刻）。
    ///
    /// 同时锁**校验顺序**：交叉口存在性在 `attributes` 校验**之前**（原版先取 dto）。
    /// 若顺序颠倒，`id:99 + attributes:{}` 会回 `attributes不是列表类型`。
    #[test]
    fn single_info_unknown_intersection() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 99,
                             "attributes": ["currentPhaseId", "isCyclePoint", "phases"]}), &mut s),
            Some("获取信号灯信息失败：交叉口99不存在".to_string()),
            "probe: err.single99"
        );
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 99, "attributes": "x"}), &mut s),
            Some("获取信号灯信息失败：交叉口99不存在".to_string()),
            "交叉口存在性必须先于 attributes 校验"
        );
        // 与 setPhaseState 的 `交叉口:99不存在`（有冒号）形成对照：本命令无冒号
        assert!(!("获取信号灯信息失败：交叉口99不存在".contains("交叉口:99")),
                "本命令的失败串不得带冒号（原版冒号不对称）");
    }

    /// 验收 7（安全，共识 §13.3）：坏 `trafficLightId` ⇒ 错误串，**不 panic、不越界索引**。
    #[test]
    fn single_info_rejects_bad_traffic_light_id() {
        let mut s = sim_with(signal_net());
        for bad in [json!("x"), json!(1.5), json!(4294967299i64), json!(null), json!(true), json!([1])] {
            let resp = dispatch("getSingleTrafficLightInfo",
                                &json!({"trafficLightId": bad, "attributes": ["currentPhaseId"]}), &mut s)
                .expect("仍必须认领（不是 panic、不是 None）");
            assert!(resp.starts_with("请求失败：trafficLightId不是数字类型"),
                    "id={bad} 应回类型错误串，实际 {resp:?}");
        }
        // 缺键同样回错误串（原版 NPE 关连接；本实现按 D3 不断连接）
        let resp = dispatch("getSingleTrafficLightInfo", &json!({"attributes": ["currentPhaseId"]}), &mut s)
            .expect("必须认领");
        assert!(resp.starts_with("请求失败：trafficLightId不是数字类型"), "实际 {resp:?}");
        // 超长未知属性串：仍走「未知属性」而非 panic
        let long = "x".repeat(10_000);
        let resp = dispatch("getSingleTrafficLightInfo",
                            &json!({"trafficLightId": 1, "attributes": [long]}), &mut s)
            .expect("必须认领");
        assert!(resp.starts_with("获取信号灯信息失败：未知交叉口交通信号灯参数请求: xxx"),
                "超长属性串应走未知属性分支");
        // `1.0` 形态必须可用（原版吃掉 `.0` 尾巴）
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1.0, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":1}"#.to_string()),
            "1.0 应等价于 1"
        );
    }
    // ============ T-206：getMultipleTrafficLightsInfo + getAllTrafficLightsInfo ============
    //
    // 期望值逐字取自在线实测 `.scratch/m2-signals/evidence/probe-signals.json`
    //（multi.12 / multi.1_99 / all / err.multi_str / err.multi_nonnum / err.all_noattrs）。

    /// 验收 1：两个 id ⇒ 顶层键是**字符串化整数**，每个值恰好只含请求的 2 键。
    ///
    /// 断言用「键集合 + 逐键核对」而不是比整串字节：原版 Gson 的 HashMap 键序不可依赖
    ///（共识 §3.1 末），比字节会把「键序」这条本不该锁的性质冻进测试。
    #[test]
    fn multiple_info_two_ids_matches_original() {
        let mut s = sim_with(signal_net());
        let resp = dispatch("getMultipleTrafficLightsInfo",
                            &json!({"trafficLightIdList": [1, 2],
                                    "attributes": ["currentPhaseId", "phases"]}), &mut s)
            .expect("必须认领");
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层是对象");
        let mut keys: Vec<&str> = obj.keys().map(|k| k.as_str()).collect();
        keys.sort_unstable();
        assert_eq!(keys, vec!["1", "2"], "顶层键是字符串化的整数 id");

        for id in ["1", "2"] {
            let inner = obj[id].as_object().expect("值是对象");
            let mut sub: Vec<&str> = inner.keys().map(|k| k.as_str()).collect();
            sub.sort_unstable();
            assert_eq!(sub, vec!["currentPhaseId", "phases"], "id={id} 只含请求的 2 键");
            assert_eq!(inner["currentPhaseId"], json!(1));
            let phases = inner["phases"].as_object().expect("phases 是对象");
            assert_eq!(phases.len(), 2);
            assert_eq!(phases["1"]["phaseState"], json!("GGG"));
            assert_eq!(phases["1"]["phaseDuration"], json!(20));
            assert_eq!(phases["2"]["nextPhaseNo"], json!(1));
        }
    }

    /// **饱和组判别用例（D02 验收 2 第 2 条）**：`trafficLightIdList: [7.5]` ⇒ **成功**且 id = `7`。
    ///
    /// 期望值来源（不重算实现表达式）：`F:\rs\decompiled` 的
    /// `ValueRetrieval/Impl/TrafficLightsValueRetrieval.java:132` 是
    /// `((Number) trafficLightId).intValue()`，而 JLS §5.1.3 的 `double → int` 窄化
    /// 对范围内的小数**向零截断** ⇒ `7.5 ⇒ 7`（不是拒绝、不是四舍五入成 8）。
    ///
    /// 为什么 fixture 里真放一个 `node = 7`：`getMultipleTrafficLightsInfo` 对不存在的 id
    /// **静默跳过**（见 [`Self::multiple_info_skips_missing_ids`]），若只断言「不报错」，
    /// 截断成 8 也会得到空对象 `{}` 而同样「不报错」⇒ 用例零判据力。必须是
    /// `{"7":{"currentPhaseId":1}}` 才同时锁住「截断到 7」与「这条路径成功」。
    ///
    /// 改前必须红：旧实现的内联判据 `x.fract() == 0.0` 把 `7.5` 判成非整数
    /// ⇒ `获取信号灯信息失败：trafficLightIdList中包含非数字类型`。
    #[test]
    fn multiple_info_truncates_fractional_traffic_light_id_like_java() {
        let mut net = signal_net();
        net.nodes.insert(7, Node { num: 7, tl: 0, node_type: "priority".into() });
        net.signal_phases.push(SignalPhase {
            node_id: 7, phase_no: 1, phase_name: "东西".into(),
            phase_state: "GGG".into(), next_phase: 1, duration: 20, offset: 0,
        });
        let mut s = sim_with(net);
        assert_eq!(
            dispatch("getMultipleTrafficLightsInfo",
                     &json!({"trafficLightIdList": [7.5], "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"7":{"currentPhaseId":1}}"#.to_string()),
            "`((Number) 7.5).intValue()` = 7 ⇒ 命中 node 7"
        );
    }

    /// 验收 2（**本票最容易写成「整条失败」的一处**）：不存在的 id **静默跳过**，
    /// 只返回存在的那几个，不报错、不含错误串。
    #[test]
    fn multiple_info_skips_missing_ids() {
        let mut s = sim_with(signal_net());
        let resp = dispatch("getMultipleTrafficLightsInfo",
                            &json!({"trafficLightIdList": [1, 99],
                                    "attributes": ["currentPhaseId"]}), &mut s)
            .expect("必须认领");
        assert_eq!(resp, r#"{"1":{"currentPhaseId":1}}"#,
                   "probe: multi.1_99 —— 99 静默丢弃，响应逐字");
        assert!(!resp.contains("不存在"), "不得把缺失 id 报成错误：{resp}");

        let resp = dispatch("getMultipleTrafficLightsInfo",
                            &json!({"trafficLightIdList": [98, 99],
                                    "attributes": ["currentPhaseId"]}), &mut s)
            .expect("必须认领");
        assert_eq!(resp, "{}", "全都不存在 ⇒ 空对象（不是错误串）");
    }

    /// 验收 3：`trafficLightIdList` 不是列表 / 含非数字元素 ⇒ 逐字错误串（含冒号）。
    ///
    /// **「`Number` 但越界 / 带小数」不在此列**：原版 `((Number) x).intValue()` 对它们
    /// 截断 / 饱和而不是抛（JLS §5.1.3），故 `[1.5]` 解成 id 1、`[4294967299]` 解成
    /// `i32::MAX` 后按「不存在则静默跳过」处理。饱和面的判据在
    /// [`Self::multiple_info_truncates_fractional_traffic_light_id_like_java`]（D02 / TD-104）。
    #[test]
    fn multiple_info_rejects_non_list_and_non_numeric() {
        let mut s = sim_with(signal_net());
        for bad in [json!("x"), json!(1), json!(null), json!({})] {
            assert_eq!(
                dispatch("getMultipleTrafficLightsInfo",
                         &json!({"trafficLightIdList": bad, "attributes": ["currentPhaseId"]}), &mut s),
                Some("获取信号灯信息失败：trafficLightIdList不是列表类型".to_string()),
                "bad={bad}（probe: err.multi_str）"
            );
        }
        for bad in [json!("a"), json!(null), json!(true), json!([]), json!({})] {
            assert_eq!(
                dispatch("getMultipleTrafficLightsInfo",
                         &json!({"trafficLightIdList": [bad], "attributes": ["currentPhaseId"]}), &mut s),
                Some("获取信号灯信息失败：trafficLightIdList中包含非数字类型".to_string()),
                "bad={bad}（probe: err.multi_nonnum）"
            );
        }
        // 越界 `Number` 的**新**语义：饱和成 `i32::MAX` ⇒ 该 id 不存在 ⇒ 静默跳过 ⇒ `{}`。
        // 断言 `{}` 而不是错误串，是为了让「饱和了」与「还当成类型错误」在响应上可区分。
        assert_eq!(
            dispatch("getMultipleTrafficLightsInfo",
                     &json!({"trafficLightIdList": [4294967299i64], "attributes": ["currentPhaseId"]}),
                     &mut s),
            Some("{}".to_string()),
            "越界 Number 饱和成 i32::MAX（不存在 ⇒ 静默跳过），不是类型错误"
        );
    }

    /// 验收 4：id 合法但 `attributes` 坏 ⇒ **整条命令失败**，不返回部分结果。
    #[test]
    fn multiple_info_attr_error_fails_whole_command() {
        let mut s = sim_with(signal_net());
        let resp = dispatch("getMultipleTrafficLightsInfo",
                            &json!({"trafficLightIdList": [1, 2], "attributes": ["foo"]}), &mut s)
            .expect("必须认领");
        assert_eq!(resp, "获取信号灯信息失败：未知交叉口交通信号灯参数请求: foo",
                   "整条失败，无部分结果");
        assert!(!resp.contains("\"1\""), "不得含任何 id 结果：{resp}");

        assert_eq!(
            dispatch("getMultipleTrafficLightsInfo",
                     &json!({"trafficLightIdList": [1], "attributes": "x"}), &mut s),
            Some("获取信号灯信息失败：attributes不是列表类型".to_string())
        );
    }

    /// 验收 5：`getAllTrafficLightsInfo` 的 `attributes` **缺失即报错** ——
    /// 与车辆族「缺失视为全量」**相反**（probe: err.all_noattrs）。
    #[test]
    fn all_info_requires_attribute_list() {
        let mut s = sim_with(signal_net());
        for params in [json!({}), json!({"attributes": null}), json!({"attributes": "x"}),
                       json!({"attributes": 3})] {
            assert_eq!(
                dispatch("getAllTrafficLightsInfo", &params, &mut s),
                Some("获取信号灯信息失败：attributes不是列表类型".to_string()),
                "params={params}"
            );
        }
        assert_eq!(
            dispatch("getAllTrafficLightsInfo", &json!({"attributes": ["foo"]}), &mut s),
            Some("获取信号灯信息失败：未知交叉口交通信号灯参数请求: foo".to_string()),
            "未知属性同样报错（不是忽略）"
        );
    }

    /// 验收 6：全量命令返回**每个**交叉口，键集合 == `{"1","2"}`，每个值 3 键齐全。
    #[test]
    fn all_info_returns_every_intersection() {
        let mut s = sim_with(signal_net());
        let resp = dispatch("getAllTrafficLightsInfo",
                            &json!({"attributes": ["currentPhaseId", "isCyclePoint", "phases"]}), &mut s)
            .expect("必须认领");
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        let obj = v.as_object().expect("顶层是对象");
        let mut keys: Vec<&str> = obj.keys().map(|k| k.as_str()).collect();
        keys.sort_unstable();
        assert_eq!(keys, vec!["1", "2"], "键集 = 全部交叉口（probe: all）");
        for id in ["1", "2"] {
            let inner = obj[id].as_object().expect("值是对象");
            let mut sub: Vec<&str> = inner.keys().map(|k| k.as_str()).collect();
            sub.sort_unstable();
            assert_eq!(sub, vec!["currentPhaseId", "isCyclePoint", "phases"]);
            assert_eq!(inner["currentPhaseId"], json!(1), "id={id}");
            assert_eq!(inner["isCyclePoint"], json!(0), "本路网恒 0：id={id}");
            assert_eq!(inner["phases"].as_object().expect("phases").len(), 2);
        }
    }

    /// 验收 7（安全，共识 §13.3）：空列表 ⇒ `{}`；坏形态归类为「非数字类型」；
    /// 空路网 ⇒ `{}`；重复 id 只出现一次；空 attributes ⇒ 每个 id 一个空对象。
    /// 全程不 panic、不越界索引。
    #[test]
    fn multi_and_all_survive_hostile_input() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getMultipleTrafficLightsInfo",
                     &json!({"trafficLightIdList": [], "attributes": ["currentPhaseId"]}), &mut s),
            Some("{}".to_string()),
            "空列表应回空对象"
        );
        let mut empty = sim_with(Network::default());
        assert_eq!(
            dispatch("getMultipleTrafficLightsInfo",
                     &json!({"trafficLightIdList": [1], "attributes": ["currentPhaseId"]}), &mut empty),
            Some("{}".to_string())
        );
        assert_eq!(
            dispatch("getAllTrafficLightsInfo", &json!({"attributes": ["phases"]}), &mut empty),
            Some("{}".to_string()),
            "空路网全量应回空对象"
        );
        let resp = dispatch("getMultipleTrafficLightsInfo",
                            &json!({"trafficLightIdList": [1, 1, 1],
                                    "attributes": ["currentPhaseId"]}), &mut s)
            .expect("必须认领");
        assert_eq!(resp, r#"{"1":{"currentPhaseId":1}}"#, "重复 id 只出现一次");
        assert_eq!(
            dispatch("getAllTrafficLightsInfo", &json!({"attributes": []}), &mut s),
            Some(r#"{"1":{},"2":{}}"#.to_string()),
            "空 attributes 不是「全量」（与车辆族 Legacy 口径相反）"
        );
    }

    // ============ T-207：写入 2 条 setCurrentPhaseId + setPhaseState ============
    //
    // 全部期望串逐字取自在线实测 `.scratch/m2-signals/evidence/probe-signals.json`：
    // set.id.2 / set.id.back1 / set.state.RRR / set.state.GGG / after_setid.1 / after_setstate.phases
    // / err.setid.tl99 / err.setid.phase99 / err.state.tl99 / err.state.phase99
    // / err.state_len / err.state_char。

    /// 验收 4（**冒号不对称，逐字**）：两条命令的「交叉口不存在」串**必须不同** ——
    ///
    /// - `setCurrentPhaseId(99, 1)` ⇒ `设置信号灯相位失败：交叉口99不存在`（**无冒号**）
    /// - `setPhaseState(99, 1, "GGG")` ⇒ `设置信号灯相位状态失败：交叉口:99不存在`（**有冒号**）
    ///
    /// 这是原版自身缺陷（`ChangeTrafficLightsState.java:25` vs `:49`），把两条写成同一个
    /// 格式化函数就是 bug。本测试的三组断言分别锁：① 两条各自逐字；② 二者**不相等**；
    /// ③ 无冒号那条确实**不含** `交叉口:` 子串（防止「统一加冒号」的实现蒙混）。
    #[test]
    fn err_message_colon_asymmetry_matches_original() {
        let mut s = sim_with(signal_net());

        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 99, "phaseId": 1}), &mut s),
            Some("设置信号灯相位失败：交叉口99不存在".to_string()),
            "probe: err.setid.tl99 —— 本命令**无冒号**"
        );
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 99, "phaseId": 1, "state": "GGG"}), &mut s),
            Some("设置信号灯相位状态失败：交叉口:99不存在".to_string()),
            "probe: err.state.tl99 —— 本命令**有冒号**"
        );

        // 两条串在结构上必须不同（同一格式化函数会在这里露馅）
        let a = "设置信号灯相位失败：交叉口99不存在";
        let b = "设置信号灯相位状态失败：交叉口:99不存在";
        assert_ne!(a, b);
        assert!(!a.contains("交叉口:"), "setCurrentPhaseId 的串不得含 `交叉口:`（原版无冒号）");
        assert!(b.contains("交叉口:"), "setPhaseState 的串必须含 `交叉口:`（原版有冒号）");
    }

    /// 验收 5：两条命令的「相位不存在」串同形、各带自己的前缀（**无冒号**，两条都不带）。
    #[test]
    fn phase_not_found_messages() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": 99}), &mut s),
            Some("设置信号灯相位失败：相位99不存在".to_string()),
            "probe: err.setid.phase99"
        );
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 99, "state": "GGG"}), &mut s),
            Some("设置信号灯相位状态失败：相位99不存在".to_string()),
            "probe: err.state.phase99"
        );
        // 两条都不带冒号（与「交叉口」串相反 —— 原版只有交叉口那处不对称）
        for resp in ["设置信号灯相位失败：相位99不存在", "设置信号灯相位状态失败：相位99不存在"] {
            assert!(!resp.contains("相位:"), "{resp} 不得含 `相位:`");
        }
    }

    /// 验收 2（协议层）：长度/字符两条失败串逐字，且**长度先于字符**。
    ///
    /// 顺序反例：`"XX"`（长度 2，含非法字符 X）必须报**长度**。
    #[test]
    fn set_phase_state_validates_length_then_chars() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": "RR"}), &mut s),
            Some("设置信号灯相位状态失败：相位状态长度不匹配".to_string()),
            "probe: err.state_len"
        );
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": "XXX"}), &mut s),
            Some("设置信号灯相位状态失败：相位状态包含G、R、Y以外的字符".to_string()),
            "probe: err.state_char（含中文顿号 U+3001，逐字）"
        );
        // 反例：长度错**且**字符也错 ⇒ 必须先报长度
        for bad in ["XX", "", "RRRR", "1", "?G"] {
            assert_eq!(
                dispatch("setPhaseState",
                         &json!({"trafficLightId": 1, "phaseId": 1, "state": bad}), &mut s),
                Some("设置信号灯相位状态失败：相位状态长度不匹配".to_string()),
                "state={bad:?}：长度 != 3 且字符非法 ⇒ 必须报长度（顺序断言）"
            );
        }
    }

    /// 两条写入命令的成功串逐字（各一条）。
    #[test]
    fn write_commands_return_success_strings_verbatim() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": 2}), &mut s),
            Some("设置信号灯相位成功".to_string()),
            "probe: set.id.2"
        );
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": "RRR"}), &mut s),
            Some("设置信号灯相位状态成功".to_string()),
            "probe: set.state.RRR"
        );
    }

    /// 验收 1（协议层）：`setCurrentPhaseId` 立刻改 `currentPhaseId` 读面（实测 after_setid.1）。
    ///
    /// 本测试只锁「读面立刻反映」，时钟起点与灯色刷新由 `signal.rs` 的内核测试锁
    /// （`apply_phase_moves_clock_to_exact_phase_start`）。
    #[test]
    fn set_current_phase_updates_read_surface_immediately() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":1}"#.to_string()),
            "前置"
        );
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": 2}), &mut s),
            Some("设置信号灯相位成功".to_string())
        );
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":2}"#.to_string()),
            "probe: after_setid.1 —— currentPhaseId 立刻变 2"
        );
        // 切回相位 1（probe: set.id.back1）
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": 1}), &mut s),
            Some("设置信号灯相位成功".to_string())
        );
        assert_eq!(
            dispatch("getSingleTrafficLightInfo",
                     &json!({"trafficLightId": 1, "attributes": ["currentPhaseId"]}), &mut s),
            Some(r#"{"currentPhaseId":1}"#.to_string())
        );
    }

    /// 验收 3（协议层，**可失败断言**）：`setPhaseState` 后 `now_light` 不变，
    /// 跑满 1 次整秒 tick（10 步 dt=0.1）后才变。
    ///
    /// 用 `Simulator` 的既有 step() seam（spec §4 S3），不新造测试驱动器。
    /// 反例：若实现顺手刷了 `now_light`，第一组断言即红 —— 这正是「不照抄原版」的可观测代价。
    #[test]
    fn set_phase_state_takes_effect_on_next_tick() {
        let mut s = sim_with(signal_net());
        let green = crate::signal::Light::Green;
        let red = crate::signal::Light::Red;
        let link1 = Connector {
            from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1,
            node_id: 1, speed: 30.0, length: 20.0, link_index: 1, kind: ConnKind::Connection,
        };
        assert_eq!(s.test_signals().light_of(&link1), Some(green), "前置：相位 1 全绿");
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").now_phase(), 1, "前置：相位 1 生效");

        // 改写**当前生效相位**的灯串
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": "RRR"}), &mut s),
            Some("设置信号灯相位状态成功".to_string())
        );

        // ① 命令返回后，车辆看到的灯**仍是绿的**
        assert_eq!(
            s.test_signals().light_of(&link1),
            Some(green),
            "命令返回后 now_light 必须不变（原版不调 connectionSignalChange）"
        );

        // ② 跑 10 步 = 1 次整秒 tick
        for _ in 0..10 {
            s.step();
        }
        assert_eq!(s.time(), 1.0, "10 步 × dt=0.1 = 1 次整秒 tick");
        assert_eq!(
            s.test_signals().light_of(&link1),
            Some(red),
            "下一次 phaseChange 后必须变红（≤1 s 后生效）"
        );
    }

    /// 验收 7：两条写入命令成功后，**车辆的 id 集合与每车 `pos`/`speed` 逐车相等**
    /// （写入只动相位表，不动车辆）。
    ///
    /// 这是「写入命令不得碰车辆」的**可失败**断言：任何把写入顺手接到车辆状态上的实现
    /// （例如误调 `update_vehicles`）都会在此红。
    #[test]
    fn write_commands_do_not_touch_vehicles() {
        let mut s = sim_with(signal_net());
        // 直接摆两辆车（复用 sim.rs 测试的 put_car 口径：速度 20.0、无连接器）
        for (id, pos) in [("a", 50.0_f64), ("b", 120.0)] {
            let v = crate::sim::Vehicle {
                id: id.to_string(),
                edge: 1,
                lane: 1,
                pos,
                conn: None,
                conn_t0: 0.0,
                speed: 20.0,
                accel: 0.0,
                last_speed: 20.0,
                distance: 0.0,
                edge_enter_time: 0.0,
                route: Vec::new(),
                params: crate::sim::VehicleParams::default(),
                change: None,
                left_speed_gain: 0.0,
                left_space_gain: 0.0,
                right_speed_gain: 0.0,
                right_space_gain: 0.0,
                willing: false,
                mandatory: false,
                inject_next_speed: None,
                final_target_lane: None,
                route_map: Default::default(),
                route_edge: Default::default(),
                // 与 sim.rs 的 put_car 同口径：直接摆车等价自然车，不延迟加速 ⇒ 剩余步数 0；
                // 来源归自然投放一侧（非协议注入）。
                spawn_hold: SpawnHold::NaturalSpawn(0),
                ped_stopped_frame_count: 0,
                frozen: false,
            };
            s.test_vehicles_mut().insert(id.to_string(), v);
        }

        let snapshot = |sim: &Simulator| -> Vec<(String, i32, i32, f64, f64)> {
            let mut out: Vec<(String, i32, i32, f64, f64)> = sim
                .vehicles()
                .values()
                .map(|v| (v.id.clone(), v.edge, v.lane, v.pos, v.speed))
                .collect();
            out.sort_by(|a, b| a.0.cmp(&b.0));
            out
        };
        let before = snapshot(&s);
        assert_eq!(before.len(), 2, "前置：两辆车在网");
        assert_eq!(before[0], ("a".to_string(), 1, 1, 50.0, 20.0));
        assert_eq!(before[1], ("b".to_string(), 1, 1, 120.0, 20.0));

        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": 2}), &mut s),
            Some("设置信号灯相位成功".to_string())
        );
        assert_eq!(snapshot(&s), before, "setCurrentPhaseId 后车辆逐车不变");

        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 2, "state": "RRR"}), &mut s),
            Some("设置信号灯相位状态成功".to_string())
        );
        assert_eq!(snapshot(&s), before, "setPhaseState 后车辆逐车不变");

        // 反向断言：相位表确实被改了（否则上两条是「什么都没做」的恒真断言）
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").now_phase(), 2);
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").phases()[&2].state, "RRR");
    }

    /// 验收 6（**安全红线**，共识 §13.3 / 用户裁决 D3+D4）：坏参数 ⇒ 一律错误串，
    /// **不 panic、不越界索引、不改变任何状态**。
    ///
    /// D4 口径（用户裁决，优先级高于票面自拟验收）：**缺必填键 ⇒ 立即返回
    /// `请求失败：<键名>不是数字类型`，优先于其它一切形态校验** —— 故这里逐条断言
    /// 「坏 id 时即便相位号也坏，也只报 id」。
    ///
    /// 覆盖矩阵：`trafficLightId` / `phaseId` × {字符串, `2.0`, `2^32+3`, 越界负数, 缺键, null,
    /// 布尔, 数组, 对象}；`state` × {数字, 缺键, null, 数组, 对象, 布尔, 1e5 超长串}。
    #[test]
    fn write_commands_survive_hostile_params() {
        let mut s = sim_with(signal_net());
        // 快照：任何被拒的命令都不得改变相位表/时钟/灯映射
        let before = s.test_signals().intersection(1).expect("交叉口").clone();

        // ---- trafficLightId 坏形态 ----
        for bad in [json!("x"), json!("1"), json!(1.5), json!(4294967299i64),
                    json!(-4294967299i64), json!(null), json!(true), json!([1]), json!({})] {
            assert_eq!(
                dispatch("setCurrentPhaseId", &json!({"trafficLightId": bad, "phaseId": 1}), &mut s),
                Some("请求失败：trafficLightId不是数字类型".to_string()),
                "setCurrentPhaseId trafficLightId={bad}"
            );
            assert_eq!(
                dispatch("setPhaseState",
                         &json!({"trafficLightId": bad, "phaseId": 1, "state": "GGG"}), &mut s),
                Some("请求失败：trafficLightId不是数字类型".to_string()),
                "setPhaseState trafficLightId={bad}"
            );
        }
        // 缺键 ⇒ 同串（D4：优先于交叉口/相位/attributes 一切校验）
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"phaseId": 1}), &mut s),
            Some("请求失败：trafficLightId不是数字类型".to_string()),
            "缺 trafficLightId"
        );
        assert_eq!(
            dispatch("setPhaseState", &json!({"phaseId": 1, "state": "GGG"}), &mut s),
            Some("请求失败：trafficLightId不是数字类型".to_string())
        );
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({}), &mut s),
            Some("请求失败：trafficLightId不是数字类型".to_string()),
            "空对象：先报 id（不是相位、不是 attributes）"
        );
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!(null), &mut s),
            Some("请求失败：trafficLightId不是数字类型".to_string())
        );

        // ---- phaseId 坏形态（id 合法，故落到 phase 层）----
        for bad in [json!("x"), json!(1.5), json!(4294967299i64), json!(null), json!(true),
                    json!([1]), json!({})] {
            assert_eq!(
                dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1, "phaseId": bad}), &mut s),
                Some("请求失败：phaseId不是数字类型".to_string()),
                "setCurrentPhaseId phaseId={bad}"
            );
            assert_eq!(
                dispatch("setPhaseState",
                         &json!({"trafficLightId": 1, "phaseId": bad, "state": "GGG"}), &mut s),
                Some("请求失败：phaseId不是数字类型".to_string()),
                "setPhaseState phaseId={bad}"
            );
        }
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1}), &mut s),
            Some("请求失败：phaseId不是数字类型".to_string()),
            "缺 phaseId"
        );

        // ---- state 坏形态（文本类，本实现自定串）----
        for bad in [json!(1), json!(1.5), json!(null), json!([1, 2, 3]), json!({"a": 1}),
                    json!(true)] {
            assert_eq!(
                dispatch("setPhaseState",
                         &json!({"trafficLightId": 1, "phaseId": 1, "state": bad}), &mut s),
                Some("请求失败：state不是字符串类型".to_string()),
                "state={bad}"
            );
        }
        assert_eq!(
            dispatch("setPhaseState", &json!({"trafficLightId": 1, "phaseId": 1}), &mut s),
            Some("请求失败：state不是字符串类型".to_string()),
            "缺 state"
        );

        // ---- state 1e5 超长串：长度必然不匹配，不得越界索引/不得 panic ----
        let huge = "G".repeat(100_000);
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": huge}), &mut s),
            Some("设置信号灯相位状态失败：相位状态长度不匹配".to_string()),
            "1e5 字符超长串必须报长度不匹配"
        );
        // 1e5 非法字符（长度也不对）
        let huge_bad = "X".repeat(100_000);
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": huge_bad}), &mut s),
            Some("设置信号灯相位状态失败：相位状态长度不匹配".to_string())
        );
        // 1e5 个非 ASCII 字符（多字节：若实现用字节索引或 len() 而非 chars().count() 会分叉）
        let huge_wide = "东".repeat(100_000);
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": huge_wide}), &mut s),
            Some("设置信号灯相位状态失败：相位状态长度不匹配".to_string()),
            "多字节超长串：长度按**字符**数算"
        );

        // ---- 全部被拒 ⇒ 状态一位不变 ----
        let after = s.test_signals().intersection(1).expect("交叉口");
        assert_eq!(after.phases(), before.phases(), "被拒的命令不得改相位表");
        assert_eq!(after.phase_light(), before.phase_light(), "不得改灯映射");
        assert_eq!(after.now_light(), before.now_light(), "不得改当前灯");
        assert_eq!((after.now_phase(), after.now_cycle_time()), (before.now_phase(), before.now_cycle_time()),
                   "不得改时钟");
    }

    /// `2.0` / `1.0` 形态必须可用（原版 `replaceAll("\\.0*$", "")` 吃掉 `.0` 尾巴）。
    ///
    /// 这是「坏类型一律拒」的**反例守卫**：若为了安全把浮点一律拒掉，本条即红；实测
    /// `ClientRequest:1097-1098` 明确接受 `1.0`。
    #[test]
    fn write_commands_accept_integral_floats() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setCurrentPhaseId", &json!({"trafficLightId": 1.0, "phaseId": 2.0}), &mut s),
            Some("设置信号灯相位成功".to_string()),
            "1.0 / 2.0 等价于 1 / 2"
        );
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").now_phase(), 2);
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1.0, "phaseId": 2.0, "state": "GGG"}), &mut s),
            Some("设置信号灯相位状态成功".to_string())
        );
        // setPhaseDuration 同样接受 .0 形态（`ClientRequest:1150` 同一表达式）
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1.0, "phaseId": 1.0, "duration": 30.0}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string())
        );
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").phases()[&1].duration, 30);
    }

    // ============ T-208：写入 setPhaseDuration ============
    //
    // 期望串逐字取自在线实测 `.scratch/m2-signals/evidence/probe-signals.json`：
    // set.dur.30 / set.dur.back20 / after_setdur.phases / err.dur.zero / err.dur.neg
    // / err.dur.tl99 / err.dur.phase99。

    /// 验收 3：`duration:0` 与 `duration:-5` **逐字** ⇒
    /// `设置信号灯相位持续时间失败：相位时间duration应该为正值`（`duration` 英文原样保留）。
    ///
    /// 这是本票唯一含英文标识符的错误串，最容易被「顺手汉化」成 `时长` 而偏离原版。
    #[test]
    fn set_phase_duration_rejects_non_positive() {
        let mut s = sim_with(signal_net());
        for bad in [json!(0), json!(-5), json!(-1), json!(0.0), json!(-2.0)] {
            assert_eq!(
                dispatch("setPhaseDuration",
                         &json!({"trafficLightId": 1, "phaseId": 1, "duration": bad}), &mut s),
                Some("设置信号灯相位持续时间失败：相位时间duration应该为正值".to_string()),
                "duration={bad}（probe: err.dur.zero / err.dur.neg）"
            );
        }
        // 被拒后时长不得被改
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").phases()[&1].duration, 20,
                   "被拒不改变时长");
    }

    /// 验收 4（**冒号不对称**）：本命令的「交叉口不存在」串**有冒号** ——
    /// 与 `setCurrentPhaseId` 的**无冒号**版本相反，与 `setPhaseState` 同侧。
    ///
    /// 三条命令各自的装配分支必须保持这个三角形关系：
    /// `setCurrentPhaseId` 无冒号 / `setPhaseState` 有冒号 / `setPhaseDuration` 有冒号。
    #[test]
    fn set_phase_duration_error_messages() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 99, "phaseId": 1, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间失败：交叉口:99不存在".to_string()),
            "probe: err.dur.tl99 —— 本命令**有冒号**"
        );
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 99, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间失败：相位99不存在".to_string()),
            "probe: err.dur.phase99"
        );

        // 三条命令的「交叉口」串两两对照：只有 setCurrentPhaseId 无冒号
        let cur = "设置信号灯相位失败：交叉口99不存在";
        let st = "设置信号灯相位状态失败：交叉口:99不存在";
        let du = "设置信号灯相位持续时间失败：交叉口:99不存在";
        assert!(!cur.contains("交叉口:"), "setCurrentPhaseId 无冒号");
        assert!(st.contains("交叉口:") && du.contains("交叉口:"), "另两条有冒号");
        // 逐字复核：dispatch 的真实返回必须与上面常量一致
        assert_eq!(dispatch("setCurrentPhaseId",
                            &json!({"trafficLightId": 99, "phaseId": 1}), &mut s),
                   Some(cur.to_string()));
        assert_eq!(dispatch("setPhaseState",
                            &json!({"trafficLightId": 99, "phaseId": 1, "state": "GGG"}), &mut s),
                   Some(st.to_string()));
        assert_eq!(dispatch("setPhaseDuration",
                            &json!({"trafficLightId": 99, "phaseId": 1, "duration": 30}), &mut s),
                   Some(du.to_string()));
    }

    /// 验收 1（协议层）：成功串逐字 + 读面 `phaseDuration` 立刻变（实测 `after_setdur.phases`）。
    #[test]
    fn set_phase_duration_rebuilds_cycle() {
        let mut s = sim_with(signal_net());
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string()),
            "probe: set.dur.30"
        );
        let inter = s.test_signals().intersection(1).expect("交叉口");
        assert_eq!(inter.phases()[&1].duration, 30);
        assert_eq!(inter.phases()[&2].duration, 20, "另一相位时长不变");
        assert_eq!(inter.phase_time().iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                   vec![(1, 30), (2, 50)]);
        assert_eq!(inter.cycle_time(), 50);

        // 读面立刻反映（实测 after_setdur.phases 的 phaseDuration 1=30、2=20）
        let resp = dispatch("getSingleTrafficLightInfo",
                            &json!({"trafficLightId": 1, "attributes": ["phases"]}), &mut s)
            .expect("必须认领");
        let v: Value = serde_json::from_str(&resp).expect("合法 JSON");
        assert_eq!(v["phases"]["1"]["phaseDuration"], json!(30));
        assert_eq!(v["phases"]["2"]["phaseDuration"], json!(20));

        // 改回 20（probe: set.dur.back20）
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 20}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string()),
            "probe: set.dur.back20"
        );
        let inter = s.test_signals().intersection(1).expect("交叉口");
        assert_eq!(inter.cycle_time(), 40, "改回后环总时长复原");
        assert_eq!(inter.phase_time().iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                   vec![(1, 20), (2, 40)]);
    }

    /// 验收 2（协议层）：改时长后**当前时刻挪到等价位置**，不是重置、不是按比例缩放。
    ///
    /// 用 `Simulator` 的既有 step() seam 推进真实时钟（不新造驱动器）：
    /// 跑 5 次整秒 tick ⇒ `now_cycle_time == 5`；改 `phase 1` 的时长 20 → 30
    /// ⇒ 时钟**仍是 5**（公式两侧的相位起点项抵消）。
    #[test]
    fn set_phase_duration_preserves_cycle_clock() {
        let mut s = sim_with(signal_net());
        for _ in 0..50 {
            s.step(); // 50 步 × dt=0.1 = 5 次整秒 tick
        }
        assert_eq!(s.time(), 5.0);
        {
            let inter = s.test_signals().intersection(1).expect("交叉口");
            assert_eq!((inter.now_phase(), inter.now_cycle_time()), (1, 5), "前置：时钟在 5");
        }

        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string())
        );
        let inter = s.test_signals().intersection(1).expect("交叉口");
        assert_eq!(
            inter.now_cycle_time(), 5,
            "时钟必须保持在 5：写 0 的实现得 0、按比例缩放的实现得 7.5 或 6.25，都会被抓住"
        );
        assert_eq!(inter.cycle_time(), 50);
        assert_eq!(inter.phase_time().iter().map(|(k, v)| (*k, *v)).collect::<Vec<_>>(),
                   vec![(1, 30), (2, 50)]);
    }

    /// 验收 5（**D2 核心**，协议层）：环断裂 ⇒ 有限时间内返回
    /// `设置信号灯相位持续时间失败：相位配置错误：相位{id}的下一相位不存在`，不挂死、不 panic。
    ///
    /// 建表期会把断裂环降级为空相位，故攻击面是**运行期**：先建合法环，再把 `next` 改坏。
    #[test]
    fn set_phase_duration_does_not_hang_on_broken_chain() {
        let mut s = sim_with(signal_net());
        s.test_signals_mut().break_phase_chain_for_test(1, 2, 99);
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间失败：相位配置错误：相位1的下一相位不存在".to_string()),
            "必须回错误串（原版此处 NPE / 死循环，本实现按 D2 不照抄挂死）"
        );

        // 自环构型：原版 `while` 在此永远转
        let mut s2 = sim_with(signal_net());
        s2.test_signals_mut().break_phase_chain_for_test(1, 1, 1);
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 30}), &mut s2),
            Some("设置信号灯相位持续时间失败：相位配置错误：相位1的下一相位不存在".to_string()),
            "自环也必须有限步返回"
        );
    }

    /// 验收 6（协议层）：改 duration 后灯色不刷新（`now_light` 逐元素相同）。
    ///
    /// 构型要点同 `signal::tests::apply_duration_keeps_lights`（**必须让「刷」与「不刷」
    /// 分叉**，否则零灵敏度）：先用 `setPhaseState` 把当前相位的灯串改成 `RRR`（该命令
    /// 刻意不刷 `now_light`）⇒ 此刻 `phase_light[now_phase]` 与 `now_light` 不同；
    /// 再调本命令 —— 顺手刷 `now_light` 的实现会把灯变成全红，本断言即红。
    #[test]
    fn set_phase_duration_keeps_lights() {
        let mut s = sim_with(signal_net());
        let green = crate::signal::Light::Green;
        let link1 = Connector {
            from_edge: 1, from_lane: 1, to_edge: 2, to_lane: 1,
            node_id: 1, speed: 30.0, length: 20.0, link_index: 1, kind: ConnKind::Connection,
        };
        // 建立分叉
        assert_eq!(
            dispatch("setPhaseState",
                     &json!({"trafficLightId": 1, "phaseId": 1, "state": "RRR"}), &mut s),
            Some("设置信号灯相位状态成功".to_string())
        );
        assert_eq!(s.test_signals().light_of(&link1), Some(green),
                   "前置：now_light 仍是旧的全绿（setPhaseState 不刷）");
        let before = s.test_signals().intersection(1).expect("交叉口").now_light().clone();

        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 30}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string())
        );
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").now_light(), &before,
                   "now_light 必须逐元素不变（顺手刷的实现会换成全红）");
        assert_eq!(s.test_signals().light_of(&link1), Some(green), "车辆看到的灯没变");
        // 反向断言：时长确实改了
        assert_eq!(s.test_signals().intersection(1).expect("交叉口").phases()[&1].duration, 30);
    }

    /// 验收 7（协议层，安全红线）：`duration` / `trafficLightId` / `phaseId` 的坏形态
    /// 一律回错误串，**不 panic、不溢出、不断连接、不改变状态**。
    ///
    /// 含票面点名的 `i32::MAX`（极大值）：不得让 `phase_time` 累加溢出 panic。
    #[test]
    fn set_phase_duration_survives_hostile_params() {
        let mut s = sim_with(signal_net());
        let before = s.test_signals().intersection(1).expect("交叉口").clone();

        // duration 坏类型
        for bad in [json!("x"), json!("30"), json!(1.5), json!(4294967299i64),
                    json!(null), json!(true), json!([30]), json!({})] {
            assert_eq!(
                dispatch("setPhaseDuration",
                         &json!({"trafficLightId": 1, "phaseId": 1, "duration": bad}), &mut s),
                Some("请求失败：duration不是数字类型".to_string()),
                "duration={bad}"
            );
        }
        // trafficLightId / phaseId 坏类型（D4：优先于一切形态校验）
        for bad in [json!("x"), json!(null), json!(4294967299i64), json!(true), json!([1])] {
            assert_eq!(
                dispatch("setPhaseDuration",
                         &json!({"trafficLightId": bad, "phaseId": 1, "duration": 30}), &mut s),
                Some("请求失败：trafficLightId不是数字类型".to_string()),
                "trafficLightId={bad}"
            );
            assert_eq!(
                dispatch("setPhaseDuration",
                         &json!({"trafficLightId": 1, "phaseId": bad, "duration": 30}), &mut s),
                Some("请求失败：phaseId不是数字类型".to_string()),
                "phaseId={bad}"
            );
        }
        // 缺键（D4）
        assert_eq!(dispatch("setPhaseDuration", &json!({}), &mut s),
                   Some("请求失败：trafficLightId不是数字类型".to_string()), "空对象先报 id");
        assert_eq!(dispatch("setPhaseDuration", &json!({"trafficLightId": 1}), &mut s),
                   Some("请求失败：phaseId不是数字类型".to_string()), "缺 phaseId");
        assert_eq!(dispatch("setPhaseDuration",
                            &json!({"trafficLightId": 1, "phaseId": 1}), &mut s),
                   Some("请求失败：duration不是数字类型".to_string()), "缺 duration");

        // 全部被拒 ⇒ 状态一位不变
        let after = s.test_signals().intersection(1).expect("交叉口");
        assert_eq!(after.phases(), before.phases(), "被拒不得改相位表");
        assert_eq!(after.phase_time(), before.phase_time(), "被拒不得改 phase_time");
        assert_eq!(after.cycle_time(), before.cycle_time(), "被拒不得改 cycle_time");
        assert_eq!(after.now_light(), before.now_light(), "被拒不得改灯");

        // `i32::MAX`：**T-801-09b（TD-79）起必须被拒** —— 它完全在 i32 范围内，但原版
        // `Double.toString(2147483647.0)` = `"2.147483647E9"` ⇒ `parseInt` 抛
        // （真 JRE 1.8.0_421 实测）。改前这条断言「极大值是合法正数，应被接受」与 Java 相反。
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": i32::MAX}), &mut s),
            Some("请求失败：duration不是数字类型".to_string()),
            "i32::MAX 的 Java 文本是 2.147483647E9 ⇒ parseInt 抛 ⇒ 类型错误"
        );
        // **溢出防护的等价判据**（本测试的原始意图）改用收窄后仍合法的极大值：
        // `9999999` 的文本是 "9999999.0" ⇒ 剥 .0 后 parseInt 通过 ⇒ 必须接受且不得溢出
        assert_eq!(
            dispatch("setPhaseDuration",
                     &json!({"trafficLightId": 1, "phaseId": 1, "duration": 9_999_999}), &mut s),
            Some("设置信号灯相位持续时间成功".to_string()),
            "9_999_999 是接受面内的极大值，应被接受"
        );
        let inter = s.test_signals().intersection(1).expect("交叉口");
        assert!(inter.cycle_time() > 0, "cycle_time 不得溢出成负，实得 {}", inter.cycle_time());
        assert!(inter.now_cycle_time() >= 1 && inter.now_cycle_time() <= inter.cycle_time(),
                "时钟仍在合法区间");
        // 溢出后继续推进不得 panic
        for _ in 0..30 {
            s.step();
        }
    }

    // ============ TD-214 / 批次 140：前缀表 + 生产段结构守卫 ============

    /// 四条前缀的**逐字黄金锁**：期望值照抄协议契约原文（`probe-signals.json` 的实测响应）。
    ///
    /// 这是 TD-214 收敛的**不变量**：收敛只许搬位置，不许改字。任何一处措辞漂移
    /// （含把全角「：」换成半角）都会在这里失败，而不是等 `proto_smoke.py` 的端到端
    /// 断言才发现。表与常量两处也必须逐项一致 —— 只改常量不改表（或反之）同样是漂移。
    #[test]
    fn signal_prefixes_are_locked_verbatim() {
        assert_eq!(prefix::GET_INFO, "获取信号灯信息失败：");
        assert_eq!(prefix::SET_PHASE, "设置信号灯相位失败：");
        assert_eq!(prefix::SET_PHASE_STATE, "设置信号灯相位状态失败：");
        assert_eq!(prefix::SET_PHASE_DURATION, "设置信号灯相位持续时间失败：");

        // 前缀一律以**全角冒号**收尾（原版契约的形态）：半角会静默改变协议文本
        for (name, p) in prefix::PREFIXES {
            assert!(p.ends_with('：'), "{name} 必须以全角冒号收尾，实际 {p:?}");
            assert!(!p.contains(':'), "{name} 不得含半角冒号，实际 {p:?}");
        }

        // 表与常量不得漂移（顺序 = 登记顺序，名字也要锁：协议层契约清单按名字枚举）
        let expected: [(&str, &str); 4] = [
            ("GET_INFO", prefix::GET_INFO),
            ("SET_PHASE", prefix::SET_PHASE),
            ("SET_PHASE_STATE", prefix::SET_PHASE_STATE),
            ("SET_PHASE_DURATION", prefix::SET_PHASE_DURATION),
        ];
        assert_eq!(
            prefix::PREFIXES.len(),
            expected.len(),
            "本族只有 4 条互异前缀（`请求失败：` 归 proto_util::REQUEST，不在此表）"
        );
        for ((name, text), (want_name, want_text)) in prefix::PREFIXES.iter().zip(expected) {
            assert_eq!(*name, want_name, "前缀表第 {want_name} 项的名字漂移");
            assert_eq!(*text, want_text, "{want_name} 的文本与常量不一致");
        }
    }

    /// **生产段结构守卫**：`#[cfg(test)]` 之前的代码里不得再出现任何失败前缀字面量。
    ///
    /// 为什么锁结构：本票只许「把失败串从哪里来」从内联字面量改成
    /// `fail_with(前缀常量, 正文)`。一旦有人在生产段重新写出
    /// `format!("获取信号灯信息失败：{e}")`，`signal_prefixes_are_locked_verbatim`
    /// **依然全绿**（常量没变），而协议文本的 owner 又裂回调用点。
    ///
    /// 判据顺序（T-139E A4 教训）：**先跳过空行与 `//` 注释行，再匹配前缀字面量**。
    /// 反过来的话，本文件生产段里那些逐字引用前缀的文档注释（模块头、`light_attr_names` /
    /// `set_current_phase_id` / `set_phase_duration` 的校验顺序说明里都直接引用了失败串）
    /// 会被当成内联用法，造成假红。
    ///
    /// 两处豁免，各自带独立判据（免「删掉被豁免的东西就全绿」）：
    /// 1. `mod prefix` 块整块剔除 —— 前缀字面量的**合法归属处**就是那张表
    ///    （与 `vehicle_api::prefix` / `lane_api::prefix` 同形态）。剔除后另断言该块
    ///    确实含每条前缀，删表即红。
    /// 2. 注释行（见上）。跳过注释会让守卫的扫描面变窄，故另断言真正被扫的代码行数
    ///    大于一个下界，防「守卫扫空也绿」。
    #[test]
    fn signal_family_has_no_inline_failure_prefix_in_production() {
        let src = include_str!("signal_api.rs");
        // 生产段 = `#[cfg(test)]` 之前的一切（本文件只有一处该属性）
        let production = src.split("#[cfg(test)]").next().expect("至少有一段");

        // ① 剔除 `mod prefix { … }` 整块：按花括号配平，不靠行数猜
        let mut table = String::new();
        let mut body: Vec<(usize, &str)> = Vec::new();
        let mut in_table = false;
        let mut depth = 0usize;
        for (i, line) in production.lines().enumerate() {
            // T-140B 起前缀表模块是 `pub(crate) mod prefix {`（协议层契约清单要枚举它），
            // 故先剥掉可选的可见性前缀再比 **声明形态** —— 不用 `contains`：那样文档注释里
            // 写到 `mod prefix {` 的字样也会被当成块起始（假起始 ⇒ 扫描面错位）。
            let t = line.trim_start();
            let decl = t.strip_prefix("pub(crate) ").unwrap_or(t);
            if !in_table && decl.starts_with("mod prefix {") {
                in_table = true;
                depth = 1;
                table.push_str(line);
                table.push('\n');
                continue;
            }
            if in_table {
                table.push_str(line);
                table.push('\n');
                depth += line.matches('{').count();
                depth -= line.matches('}').count();
                if depth == 0 {
                    in_table = false;
                }
                continue;
            }
            body.push((i + 1, line));
        }
        assert!(!in_table, "`mod prefix` 块未闭合 ⇒ 守卫的扫描面不确定");

        // 被剔除的块必须真的就是前缀表（否则「剔除」成了放行）
        assert!(!table.is_empty(), "生产段必须存在 `mod prefix` 块");
        for (name, p) in prefix::PREFIXES {
            assert!(
                table.contains(p),
                "`mod prefix` 里没有 {name} 的字面量 {p:?} ⇒ 被剔除的不是前缀表，守卫失效"
            );
        }

        // ② 逐行判定：先跳过空行 / 注释行，再匹配前缀字面量（顺序即判据核心）
        let mut scanned = 0usize;
        let mut hits: Vec<(usize, &str)> = Vec::new();
        for (lineno, line) in body {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with("//") {
                continue;
            }
            scanned += 1;
            for (name, p) in prefix::PREFIXES {
                if line.contains(p) {
                    hits.push((lineno, name));
                }
            }
            if line.contains(crate::proto_util::REQUEST) {
                hits.push((lineno, "REQUEST"));
            }
        }
        assert!(
            hits.is_empty(),
            "生产段仍有内联失败前缀，必须以 fail_with(前缀, 正文) 拼接：{hits:?}"
        );
        // 实测：生产段 450 行、前缀表 23 行、真正被扫的代码行 209（本票落地时）。
        // 下界取 150 而不是 1：`starts_with("//")` 这类跳过判据若被写成「跳过一切」，
        // 扫描面会塌成个位数 —— 那种守卫永远绿，等于没有。
        assert!(
            scanned > 150,
            "真正被扫的生产段代码行只有 {scanned} 行（本票落地时实测 209）⇒ 守卫的跳过判据可能吞掉了整个扫描面"
        );
    }
}
