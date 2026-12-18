//! 协议分派层：68 条 socket 命令的统一登记表与族路由。
//!
//! 传输（accept loop / 行时限 / 写帧）在 `server.rs`；共享状态在 `server_state.rs`；
//! legacy 命令语义在 `legacy_api.rs`；各实体/结果族在其 `*_api.rs`。

use serde_json::Value;

use crate::server_state::ServerState;

// ============ 命令族规范表（TD-84 / T-801-01）============

/// 8 个**同形**实体族臂的唯一展开点：加锁 → 调该族入口（TD-93 / 票 24）。
///
/// 存在理由：8 个实体族的臂除模块名外**逐行相同**（锁 `state.sim` → 调 `<族>_api::dispatch`），
/// 加一族要复制 8 行样板；宏化后「加一族」= 枚举加一个变体 + 本宏调用里加一行声明。
///
/// # 分界（这条宏管到哪里为止）
///
/// **实体族（持有同一把仿真锁）用宏；非仿真锁族手写。** 结果族（锁 `state.recorder`、
/// 入口多一个落盘目录参数）与 legacy 族（需要同时访问 sim/recorder 与事务性回合操作）
/// 都以 `$special` 块原样写在调用点，不塞进实体族的同形展开。
///
/// # 调用形态
///
/// ```text
/// family_dispatch!(self, func, params, state;
///     Vehicle => vehicle_api,
///     …（8 个实体族，一行一族）…;
///     Result => { …结果族手写臂… },
///     Legacy => crate::legacy_api::dispatch(func, params, state)
/// )
/// ```
///
/// 展开与逐臂手写**语义逐字等价**：同样的 `match self`、同样的加锁先后、同样的 `dispatch`
/// 调用参数顺序。两条结构不变量由编译器兜住，不靠测试数一遍：
/// 缺任一族 ⇒ 展开的 `match` 不穷尽 ⇒ **编译期**失败；同一族写两遍 ⇒ `unreachable_patterns`
/// 告警（本仓 `^warning:` 硬门会红）。
///
/// 本宏只在 `Family::entry` 内使用，模块内可见，**不导出**。
macro_rules! family_dispatch {
    (
        $slf:expr, $func:ident, $params:ident, $state:ident;
        $($family:ident => $module:ident),+ $(,)?;
        $($special:ident => $special_body:block),+ $(,)?
    ) => {
        match $slf {
            $(
                Family::$family => {
                    $state.with_sim(|sim| crate::$module::dispatch($func, $params, sim))
                }
            )+
            $(
                Family::$special => $special_body,
            )+
        }
    };
}

/// 一条 socket 命令所属的**命令族**。
///
/// 10 个族各有一个自有协议入口（8 个实体族的签名是
/// `fn(&str, &Value, &mut Simulator) -> Option<String>`，结果族是
/// `fn(&str, &Value, &mut ResultRecorder, &Path) -> Option<String>`，legacy 族
/// 是 `fn(&str, &Value, &ServerState) -> Option<String>`）；族内命令的实现全在
/// 各自模块里，本文件只保留「命令名 → 族」这一层路由，不再逐条命令写分支。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Family {
    /// 车辆族（`vehicle_api`，23 条）
    Vehicle,
    /// 信号族（`signal_api`，7 条）
    Signal,
    /// 路段族（`road_api`，4 条）
    Road,
    /// 车道族（`lane_api`，6 条）
    Lane,
    /// 检测器族（`detector_api`，4 条）
    Detector,
    /// 障碍物族（`obstacle_api`，2 条）
    Obstacle,
    /// 行人族（`people_api`，5 条）
    People,
    /// 非机动车族（`nmv_api`，5 条）
    Nmv,
    /// 结果族（`result_api`，1 条；T-801-03 新增的第 9 族）
    Result,
    /// legacy 族（`legacy_api`，11 条；从 `server.rs` 内联臂迁出）
    Legacy,
}

impl Family {
    /// 调本族的协议入口：认领 `func` ⇒ `Some(响应文本)`；不认领 ⇒ `None`。
    ///
    /// 接线**只有这一处**：8 个实体族的「族 → 模块」声明全部写在这一个
    /// `family_dispatch!` 调用里，结果族与 legacy 族各有一段手写臂（锁与入口签名不同）。
    pub(crate) fn entry(self, func: &str, params: &Value, state: &ServerState) -> Option<String> {
        family_dispatch!(self, func, params, state;
            Vehicle => vehicle_api,
            Signal => signal_api,
            Road => road_api,
            Lane => lane_api,
            Detector => detector_api,
            Obstacle => obstacle_api,
            People => people_api,
            Nmv => nmv_api;
            Result => {
                state.with_recorder_dir(|recorder, dir| {
                    crate::result_api::dispatch(func, params, recorder, dir)
                })
            },
            Legacy => { crate::legacy_api::dispatch(func, params, state) }
        )
    }
}

/// **命令族规范表**：`命令名 → 族` 的唯一登记处（TD-84，T-801-01 消费）。
///
/// 为什么存在：8 个族原先以平级 `.or_else` 钩子串在 `dispatch` 的兜底分支里，「一条命令
/// 只属一个族」没有任何断言——一条复制粘贴写重名的命令会被前位钩子静默吞掉，**成死代码
/// 且全部测试仍然绿**。改成表驱动后，`dispatch` 先查这张表定位族再调族入口，
/// 「一条命令恰好属一个族」变成可机器校验的断言（见 `src/server.rs` 的 `tests` 里 6 条
/// T-801-01 断言，对应票面 AC1–AC6）。
///
/// 登记纪律：新增命令 = ① 在族模块内实现并加进该族的认领处（8 个实体族 = 该族 `COMMANDS`
/// 命令表；结果族 / legacy 族 = 该族 `dispatch` 的 match 臂）；
/// ② **在本表的对应族段里加一行**。只做 ① 不做 ② ⇒ 该命令永远走不到（`dispatch` 查不到表项
/// 即落兜底串），是一个**静默**的失效。
///
/// # 残留风险（如实登记，不假装已覆盖）
///
/// 这条结构性缺口**已由双向断言覆盖**（T-801-10 消费，2026-12-05；T-128G 起 8 个实体族的
/// 实现侧来源改为其 `COMMANDS` 命令表）：测试
/// `every_family_dispatch_arms_equal_its_claim_list_and_table_entries` 对 8 个实体族直接读
/// 各族 `COMMANDS` 表、对结果族 / legacy 族扫 `include_str!` 源码里的 `dispatch` match 臂，
/// 再与「手写字面量清单」和「本表的该族条目」**两向集合相等**比对。
/// ⇒「只实现、不登记本表」现在**会红**（实测：给 `vehicle_api::dispatch` 插一条表外臂 ⇒ 2 条断言 FAILED；
/// 同一变异在 T-801-10 之前是 611/611 全绿、命令成死代码）。旧版注释这里写的「本文件的断言抓不到它」已过期。
///
/// **仍存的盲区（结构上抓不到，不是「已覆盖」）**：match 臂的三种写法 —— ① `"a" | "b" => …`（多模式一臂）、
/// ② 带 guard 的臂（`if … =>`）、③ 命令名先存常量再匹配。提取器只认「行首为 `"` 且闭合引号紧跟 `=>`」的形状；
/// 结果族 / legacy 族两个入口**都不属**这类（实体 8 族已不靠 match 臂认领）。另：`tools/proto_smoke.py`
/// 是另一层独立护栏，但它只在恰好调用了这条新命令时才红 —— 所以「实现侧 / 手写清单 / 本表」三处的
/// 双向断言才是主判据。
///
/// 表内 68 条 = 9 个实体/结果族（57 条）+ legacy 族（11 条）。
/// 所有命令都在本表登记，`dispatch` 不再有内联 match 臂。
pub(crate) const COMMAND_FAMILY_TABLE: &[(&str, Family)] = &[
    // ---- 车辆族 23 条 ----
    ("getMultipleVehiclesInfo", Family::Vehicle),
    ("setSingleVehicleSpeed", Family::Vehicle),
    ("setMultipleVehiclesSpeed", Family::Vehicle),
    ("setSingleVehicleAcceleration", Family::Vehicle),
    ("setMultipleVehiclesAcceleration", Family::Vehicle),
    ("setSingleVehicleMaxSpeed", Family::Vehicle),
    ("setMultipleVehiclesMaxSpeed", Family::Vehicle),
    ("setSingleVehicleRoute", Family::Vehicle),
    ("setMultipleVehiclesRoute", Family::Vehicle),
    ("addVehicle", Family::Vehicle),
    ("addVehicleXY", Family::Vehicle),
    ("moveSingleVehicle", Family::Vehicle),
    ("moveMultipleVehicles", Family::Vehicle),
    ("removeVehicle", Family::Vehicle),
    ("getDepartedVehicleIdList", Family::Vehicle),
    ("getArrivedVehicleIdList", Family::Vehicle),
    ("getAllVehiclesStatistics", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneLeft", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneRight", Family::Vehicle),
    ("getSingleVehicleDistanceToLaneCenter", Family::Vehicle),
    ("getSingleVehicleForwardPathPoints", Family::Vehicle),
    ("setSingleVehicleTargetLane", Family::Vehicle),
    ("setMultipleVehiclesTargetLane", Family::Vehicle),
    // ---- 信号族 7 条 ----
    ("getTrafficLightIdList", Family::Signal),
    ("getSingleTrafficLightInfo", Family::Signal),
    ("getMultipleTrafficLightsInfo", Family::Signal),
    ("getAllTrafficLightsInfo", Family::Signal),
    ("setCurrentPhaseId", Family::Signal),
    ("setPhaseState", Family::Signal),
    ("setPhaseDuration", Family::Signal),
    // ---- 路段族 4 条 ----
    ("getEdgeIdList", Family::Road),
    ("getSingleEdgeInfo", Family::Road),
    ("getMultipleEdgesInfo", Family::Road),
    ("getAllEdgesInfo", Family::Road),
    // ---- 车道族 6 条（与路段族合计 10 条，对应 M3 的「路段+车道」口径）----
    ("getLaneIdList", Family::Lane),
    ("getSingleLaneInfo", Family::Lane),
    ("getAllLanesInfo", Family::Lane),
    ("setLaneSpeedLimit", Family::Lane),
    ("setLaneOpen", Family::Lane),
    ("setLaneVehicleTypeRestriction", Family::Lane),
    // ---- 检测器族 4 条 ----
    ("getDataCaptureIdList", Family::Detector),
    ("getSingleDataCaptureInfo", Family::Detector),
    ("getMultipleDataCapturesInfo", Family::Detector),
    ("getAllDataCapturesInfo", Family::Detector),
    // ---- 障碍物族 2 条 ----
    ("addObstacle", Family::Obstacle),
    ("getAllObstaclesInfo", Family::Obstacle),
    // ---- 行人族 5 条 ----
    ("addPeopleXY", Family::People),
    ("moveSinglePeople", Family::People),
    ("removePeople", Family::People),
    ("getPeopleIdList", Family::People),
    ("getSinglePeopleInfo", Family::People),
    // ---- 非机动车族 5 条 ----
    ("getNonMotorIdList", Family::Nmv),
    ("getSingleNonMotorInfo", Family::Nmv),
    ("addNonMotorXY", Family::Nmv),
    ("moveSingleNonMotor", Family::Nmv),
    ("removeNonMotor", Family::Nmv),
    // ---- 结果族 1 条（T-801-03 新增的第 9 族；`spec.md` §4.8 的「表内 57 条」）----
    ("showSimulationResult", Family::Result),
    // ---- legacy 族 11 条（从 server.rs 内联臂迁出；统一登记进本表）----
    ("start", Family::Legacy),
    ("simulationStep", Family::Legacy),
    ("simulationRestart", Family::Legacy),
    ("getSimulationTime", Family::Legacy),
    ("getSimulationSpeed", Family::Legacy),
    ("setRsuSpeedLimit", Family::Legacy),
    ("getRsuReceivedBsms", Family::Legacy),
    ("getAllVehiclesInfo", Family::Legacy),
    ("getVehicleCount", Family::Legacy),
    ("getVehicleIdList", Family::Legacy),
    ("getSingleVehicleInfo", Family::Legacy),
];

/// 顶层协议分派：解析 JSON → 查 `COMMAND_FAMILY_TABLE` 定位族 → 调族入口。
///
/// 表外命令与「表登记了但族入口不认领」都落既有兜底串 `请求失败：未实现 <func>`
/// （后者由 `every_table_command_is_dispatchable_and_unknown_commands_fall_back` 守卫）。
pub(crate) fn dispatch(req: &str, state: &ServerState) -> String {
    let parsed: Value = match serde_json::from_str(req) {
        Ok(v) => v,
        Err(e) => return format!("请求失败：JSON 解析错误 {e}"),
    };
    let func = parsed.get("clientRequestFunction").and_then(|v| v.as_str()).unwrap_or("");
    let params = parsed.get("clientRequestParameter").cloned().unwrap_or(Value::Null);
    let Some((_, family)) = COMMAND_FAMILY_TABLE.iter().find(|(name, _)| *name == func) else {
        return format!("请求失败：未实现 {func}");
    };
    family
        .entry(func, &params, state)
        .unwrap_or_else(|| format!("请求失败：未实现 {func}"))
}

/// 协议层不变量断言的测试模块（TD-166 / T-110D：从 `server.rs` 搬入）。
///
/// **为什么是 `pub(crate)` 而不是 `mod tests`**：传输侧（`server.rs` 的测试）需要 `use`
/// 本模块的 10 份族认领清单常量与几个扫描 helper（那些断言的**主语**是协议表，但夹具要
/// 构造 `ServerState`/socket ⇒ 只能留在传输侧）。两侧共用 ⇒ 清单只在这里定义一份，
/// 传输侧 `use crate::protocol::tests::{…}` 取用，**不得各留副本**。
/// 这是**测试期**可见性：`#[cfg(test)]` 门控下对生产二进制零影响，不新增任何生产 API。
#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    // ============ 票 24（TD-93）：族臂宏化后的接线判据 ============
    //
    // 8 个实体族臂收进 `family_dispatch!` 之后，「本文件对某族入口的字面命中数」这一判据
    // **必然恒 0**：模块名与 `::dispatch` 在源码里不再相邻（拼接发生在宏展开期）。
    // 判据因此改扫**声明层**，并把断言拆成两向（见 `assert_family_wired_once`）：
    // ① 宏外直调必须为 0（唯一接线途径是宏调用里的声明）；② 宏内对本族的声明恰好 1 处且
    // 指向对的模块。合起来比旧判据更严（旧判据容忍「1 处直调」，新判据要求「0 处直调」）。
    // 结果族（第 9 族）与 legacy 族以 `$special` 块传入同一个宏（不展开为实体族同形臂）；
// 结果族入口的直调仍恰好 1 处（legacy 族另有自己的 `legacy_api.rs` 源码扫描）。

    /// 从 `Family::entry` 的**源码**里抽出 `family_dispatch!` 调用声明的「族 → 模块」接线对。
    ///
    /// 扫描口径（三条，目的是宁可漏报也不误报）：
    /// 1. 只扫 `pub(crate) fn entry(self` 起（needle 带**行首四空格缩进 + 可见性前缀**，
    ///    理由见第 3 条）、到该函数体那个四空格缩进的 `}` 之间的行 —— 接线声明只可能
    ///    在这一处（顶层 `dispatch` 不直接调族入口）；
    /// 2. 只认「`族名 => 模块名`」形状且**模块名以 `_api` 结尾**的行 —— 结果族与 legacy 族是
    ///    `Result => {` / `Legacy => {`（右值是块而不是模块名）⇒ 跳过它们，这正是「非实体族手写」的形态。
    /// 3. 锚点必须能**因删除真实定义而变红**（T-110D 判据）：本测试搬进协议模块后，
    ///    `include_str!("protocol.rs")` 会把测试自身读进来，而测试源码里也写着 `fn entry(self`
    ///    这个字面量 ⇒ 裸锚点会切到测试自己（恒绿）。故 needle 取「行首四空格 + `pub(crate)`」
    ///    这一只在定义处成立的结构特征，运行期不会与测试文本相同。
    ///
    /// 返回顺序 = 调用点顺序，**不去重**（同族写两遍由 `assert_family_wired_once` 的
    /// 「恰好 1 处」断言红，且 `unreachable_patterns` 会同时抬高 `^warning:` 计数）。
    fn family_dispatch_wiring() -> Vec<(&'static str, &'static str)> {
        let src = include_str!("protocol.rs");
        let head = src.find("\n    pub(crate) fn entry(self").expect("本文件里必须有一个 fn entry(self 定义");
        let body = &src[head..];
        let end = body
            .find("\n}")
            .expect("entry 之后必须有 impl 块的顶格收尾 }（用它当扫描边界）");
        let body = &body[..end];
        assert!(
            body.contains("family_dispatch!("),
            "entry 必须经 family_dispatch! 接线（8 个实体族臂已宏化；把臂抄回去 = 回退成 8 行样板）"
        );
        let mut wiring: Vec<(&'static str, &'static str)> = Vec::new();
        for line in body.lines() {
            let line = line.trim();
            let Some((family, module)) = line.split_once(" => ") else {
                continue;
            };
            if !matches!(family.chars().next(), Some(c) if c.is_ascii_uppercase()) {
                continue;
            }
            let module = module.trim_end_matches(|c| c == ',' || c == ';').trim();
            if !module.ends_with("_api") {
                continue;
            }
            wiring.push((family, module));
        }
        wiring
    }

    /// 单族接线点的**双向**判据（票 24 起取代旧的「字面命中数 == 1」）。
    ///
    /// ① 本文件对该族入口的**直调**必须恰好 0 处 —— 8 个实体族的唯一接线途径是宏调用里的
    ///    声明；出现直调 = 绕开宏的第二条接线路径，正是旧测试要防的「同族入口两处并存」；
    /// ② 宏调用里对该族的声明必须**恰好 1 处**，且模块名逐字等于 `module` —— 接错模块会让
    ///    该族全部命令落兜底串（行为侧另由 `every_table_command_is_claimed_by_exactly_one_family`
    ///    与 `every_table_command_is_dispatchable_and_unknown_commands_fall_back` 独立兜住）。
    ///
    /// needle 用 `format!` 在**运行期**拼出 ⇒ 源码里不出现 `<module>::dispatch` 全字面量，
    /// 本测试不会把自己数进去（旧版用 `concat!` 是同一目的）。
    fn assert_family_wired_once(family: &str, module: &str) {
        let src = include_str!("protocol.rs");
        let direct = format!("{module}::dispatch");
        assert_eq!(
            src.matches(direct.as_str()).count(),
            0,
            "{module} 入口在本文件里不得再有直调：实体族的接线只经 family_dispatch! 声明一处"
        );
        let hits: Vec<&str> = family_dispatch_wiring()
            .into_iter()
            .filter(|(f, _)| *f == family)
            .map(|(_, m)| m)
            .collect();
        assert_eq!(
            hits,
            [module],
            "{family} 族在本文件的接线声明必须恰好 1 处且指向 {module}，实际 {hits:?}"
        );
    }

    /// T-413 验收 7（AC7）第 2 条：本文件对检测器族入口的接线点**恰好 1 处**。
    ///
    /// 口径同 M2 T-204（「本文件对信号族入口的字面命中数必须恰好为 1」）：防有人为了
    /// 「确保生效」再补一个钩子/分支，导致同族入口两处并存。
    ///
    /// **票 24 判据变更**：族臂宏化后模块名与 `::dispatch` 不再相邻，字面计数恒 0 ⇒ 判据改扫
    /// 声明层（宏外直调 0 处 + 宏内声明恰好 1 处），详见 `assert_family_wired_once`。
    /// 判据未被削弱：旧判据容忍 1 处直调，新判据要求 0 处直调 + 1 处声明。
    #[test]
    fn detector_family_entry_appears_exactly_once_in_this_file() {
        assert_family_wired_once("Detector", "detector_api");
    }

    /// T-501a 验收 1（AC1）第 2 条：本文件对障碍物族入口的接线点**恰好 1 处**。
    ///
    /// 同 `detector_family_entry_appears_exactly_once_in_this_file` 口径（票 24 起改扫声明层：
    /// 宏外直调 0 处 + 宏内声明 1 处，理由见 `assert_family_wired_once`）。
    #[test]
    fn obstacle_family_entry_appears_exactly_once_in_this_file() {
        assert_family_wired_once("Obstacle", "obstacle_api");
    }

    /// T-601b1 验收 8（AC8）第 2 条：本文件对行人族入口的接线点**恰好 1 处**。
    ///
    /// 同检测器族/障碍物族口径（M2 T-204 起）：防有人为了「确保生效」再补一个钩子，
    /// 导致同族入口两处并存。票 24 起改扫声明层（宏外直调 0 处 + 宏内声明 1 处，理由见
    /// `assert_family_wired_once`）。
    #[test]
    fn people_family_entry_appears_exactly_once_this_file() {
        assert_family_wired_once("People", "people_api");
    }

    /// 验收 AC1（T-602a）第 4 条：本文件对非机动车族入口的接线点**恰好 1 处**。
    ///
    /// 同前七族口径；票 24 起改扫声明层（宏外直调 0 处 + 宏内声明 1 处，理由见
    /// `assert_family_wired_once`）。
    #[test]
    fn nmv_family_entry_appears_exactly_once_this_file() {
        assert_family_wired_once("Nmv", "nmv_api");
    }

    // ============ T-801-01：命令族规范表（TD-84）============
    //
    // 断言分工：AC1/AC2 是**结构**断言（表的形状），AC3/AC4 是**行为**断言（族入口与顶层分派
    // 的真实应答），AC5/AC6 是**架构**断言（链已消失、68 条命令统一登记进表）。
    //
    // 期望值来源（防恒真）：下面 10 份命令清单是**独立于 `COMMAND_FAMILY_TABLE` 的第二来源**——
    // 出处 = 10 个族入口（9 个 `*_api` + `legacy_api` 的 dispatch）的 match 臂 + `tools/proto_smoke.py` 逐条真实调用的
    // 56 条命令（第三方断言，`AGENTS.md` §4 第 6 条）。若只改表不改清单（或反之），
    // AC1 的名字级比较与 AC3/AC4 必红；若表与清单一起改错，`proto_smoke` 会红。

    /// 车辆族 23 条（`vehicle_api` 的 dispatch 认领集合，M1 全量）。
    pub(crate) const VEHICLE_COMMANDS: [&str; 23] = [
        "getMultipleVehiclesInfo",
        "setSingleVehicleSpeed",
        "setMultipleVehiclesSpeed",
        "setSingleVehicleAcceleration",
        "setMultipleVehiclesAcceleration",
        "setSingleVehicleMaxSpeed",
        "setMultipleVehiclesMaxSpeed",
        "setSingleVehicleRoute",
        "setMultipleVehiclesRoute",
        "addVehicle",
        "addVehicleXY",
        "moveSingleVehicle",
        "moveMultipleVehicles",
        "removeVehicle",
        "getDepartedVehicleIdList",
        "getArrivedVehicleIdList",
        "getAllVehiclesStatistics",
        "getSingleVehicleDistanceToLaneLeft",
        "getSingleVehicleDistanceToLaneRight",
        "getSingleVehicleDistanceToLaneCenter",
        "getSingleVehicleForwardPathPoints",
        "setSingleVehicleTargetLane",
        "setMultipleVehiclesTargetLane",
    ];

    /// 信号族 7 条（`signal_api` 的 dispatch 认领集合）。
    pub(crate) const SIGNAL_COMMANDS: [&str; 7] = [
        "getTrafficLightIdList",
        "getSingleTrafficLightInfo",
        "getMultipleTrafficLightsInfo",
        "getAllTrafficLightsInfo",
        "setCurrentPhaseId",
        "setPhaseState",
        "setPhaseDuration",
    ];

    /// 路段族 4 条（`road_api` 的 dispatch 认领集合）。
    pub(crate) const ROAD_COMMANDS: [&str; 4] = [
        "getEdgeIdList",
        "getSingleEdgeInfo",
        "getMultipleEdgesInfo",
        "getAllEdgesInfo",
    ];

    /// 车道族 6 条（`lane_api` 的 dispatch 认领集合；与路段族合计 10 条 = 票面 AC1 的「路段+车道」）。
    pub(crate) const LANE_COMMANDS: [&str; 6] = [
        "getLaneIdList",
        "getSingleLaneInfo",
        "getAllLanesInfo",
        "setLaneSpeedLimit",
        "setLaneOpen",
        "setLaneVehicleTypeRestriction",
    ];

    /// 检测器族 4 条（`detector_api` 的 dispatch 认领集合）。
    pub(crate) const DETECTOR_COMMANDS: [&str; 4] = [
        "getDataCaptureIdList",
        "getSingleDataCaptureInfo",
        "getMultipleDataCapturesInfo",
        "getAllDataCapturesInfo",
    ];

    /// 障碍物族 2 条（`obstacle_api` 的 dispatch 认领集合）。
    pub(crate) const OBSTACLE_COMMANDS: [&str; 2] = ["addObstacle", "getAllObstaclesInfo"];

    /// 行人族 5 条（`people_api` 的 dispatch 认领集合）。
    pub(crate) const PEOPLE_COMMANDS: [&str; 5] = [
        "addPeopleXY",
        "moveSinglePeople",
        "removePeople",
        "getPeopleIdList",
        "getSinglePeopleInfo",
    ];

    /// 非机动车族 5 条（`nmv_api` 的 dispatch 认领集合）。
    pub(crate) const NMV_COMMANDS: [&str; 5] = [
        "getNonMotorIdList",
        "getSingleNonMotorInfo",
        "addNonMotorXY",
        "moveSingleNonMotor",
        "removeNonMotor",
    ];

    /// 结果族 1 条（`result_api` 的 dispatch 认领集合；T-801-03 新增的第 9 族）。
    ///
    /// 独立来源：`socket/ClientRequest.java:213` 的 `case "showSimulationResult"` ——
    /// 这是 68 条协议面里本批之前唯一未实现的那一条。
    pub(crate) const RESULT_COMMANDS: [&str; 1] = ["showSimulationResult"];

    /// legacy 族 11 条命令（回合/时钟/RSU/整车快照），实现在 `src/legacy_api.rs`，
    /// 全部登记进 `COMMAND_FAMILY_TABLE`（`Family::Legacy`），不再是 `dispatch` 内联臂。
    pub(crate) const LEGACY_COMMANDS: [&str; 11] = [
        "start",
        "simulationStep",
        "simulationRestart",
        "getSimulationTime",
        "getSimulationSpeed",
        "setRsuSpeedLimit",
        "getRsuReceivedBsms",
        "getAllVehiclesInfo",
        "getVehicleCount",
        "getVehicleIdList",
        "getSingleVehicleInfo",
    ];

    /// 升序去重前的「排序副本」：用于按名字集合（而非顺序）比较。
    fn sorted_names(names: &[&'static str]) -> Vec<&'static str> {
        let mut v: Vec<&'static str> = names.to_vec();
        v.sort_unstable();
        v
    }

    /// 表内某族的命令名（按名字升序）。
    pub(crate) fn table_names_of(family: Family) -> Vec<&'static str> {
        let mut v: Vec<&'static str> = COMMAND_FAMILY_TABLE
            .iter()
            .filter(|(_, f)| *f == family)
            .map(|(n, _)| *n)
            .collect();
        v.sort_unstable();
        v
    }

    /// AC1：表存在、总条数 **68**，且**按族**的条数与名字集合都等于独立清单。
    ///
    /// 可失败性：① 把车辆族的某条命令改登记成别的族 ⇒ 车辆 22 / 该族 +1，条数断言红；
    /// ② 删掉表里一条命令 ⇒ 总条数 56，且该族名字集合少一个 ⇒ 红；
    /// ③ 把某条命令**改名**（表里写错一个字）⇒ 名字集合比较红（条数仍对，这条更严）；
    /// ④ 漏登记 `showSimulationResult` ⇒ 结果族条数 0 ≠ 1 ⇒ 红（T-801-03 的 AC2）。
    #[test]
    fn command_family_table_has_68_entries_grouped_23_7_10_4_2_5_5_1_and_legacy_11() {
        let count = |family: Family| {
            COMMAND_FAMILY_TABLE
                .iter()
                .filter(|(_, f)| *f == family)
                .count()
        };
        assert_eq!(
            COMMAND_FAMILY_TABLE.len(),
            68,
            "规范表必须恰好 68 条（协议面 68 全部统一登记；漏一条即「命令落兜底串」）"
        );
        assert_eq!(count(Family::Vehicle), 23, "车辆族条数");
        assert_eq!(count(Family::Signal), 7, "信号族条数");
        assert_eq!(
            count(Family::Road) + count(Family::Lane),
            10,
            "路段+车道合计 10 条（票面 AC1 的分组口径）"
        );
        assert_eq!(count(Family::Road), 4, "路段族条数");
        assert_eq!(count(Family::Lane), 6, "车道族条数");
        assert_eq!(count(Family::Detector), 4, "检测器族条数");
        assert_eq!(count(Family::Obstacle), 2, "障碍物族条数");
        assert_eq!(count(Family::People), 5, "行人族条数");
        assert_eq!(count(Family::Nmv), 5, "非机动车族条数");
        assert_eq!(count(Family::Result), 1, "结果族条数（第 9 族，只含 showSimulationResult）");
        assert_eq!(count(Family::Legacy), 11, "legacy 族条数（从 server.rs 内联臂迁出）");

        // 名字级（比条数更严）：每族的表内名字集合 == 独立清单的名字集合
        assert_eq!(table_names_of(Family::Vehicle), sorted_names(&VEHICLE_COMMANDS), "车辆族名字集合");
        assert_eq!(table_names_of(Family::Signal), sorted_names(&SIGNAL_COMMANDS), "信号族名字集合");
        assert_eq!(table_names_of(Family::Road), sorted_names(&ROAD_COMMANDS), "路段族名字集合");
        assert_eq!(table_names_of(Family::Lane), sorted_names(&LANE_COMMANDS), "车道族名字集合");
        assert_eq!(
            table_names_of(Family::Detector),
            sorted_names(&DETECTOR_COMMANDS),
            "检测器族名字集合"
        );
        assert_eq!(
            table_names_of(Family::Obstacle),
            sorted_names(&OBSTACLE_COMMANDS),
            "障碍物族名字集合"
        );
        assert_eq!(table_names_of(Family::People), sorted_names(&PEOPLE_COMMANDS), "行人族名字集合");
        assert_eq!(table_names_of(Family::Nmv), sorted_names(&NMV_COMMANDS), "非机动车族名字集合");
        assert_eq!(table_names_of(Family::Result), sorted_names(&RESULT_COMMANDS), "结果族名字集合");
        assert_eq!(table_names_of(Family::Legacy), sorted_names(&LEGACY_COMMANDS), "legacy 族名字集合");
    }

    /// AC2：表内命令名**两两不重**（去重后大小 == 表长）。
    ///
    /// 可失败性：把 `getEdgeIdList` 再登记一行到车辆族 ⇒ 去重后 67 ≠ 68 ⇒ 红。
    /// 为什么需要它（AC3 抓不到的一面）：同一条命令在**同一个**族里登记两次时，
    /// 「恰好一族认领」仍只数出 1 个族 ⇒ 只有本断言能红。
    #[test]
    fn command_family_table_has_no_duplicate_command_names() {
        let mut names: Vec<&str> = COMMAND_FAMILY_TABLE.iter().map(|(n, _)| *n).collect();
        let total = names.len();
        names.sort_unstable();
        names.dedup();
        assert_eq!(
            names.len(),
            total,
            "表内命令名去重后必须与表长相等；不等 ⇒ 有命令被登记了两次（其中一处是死登记）"
        );
    }

    /// AC5：顶层分派**不再**用平级 `or_else` 钩子链，且函数体内真的查了规范表。
    ///
    /// 结构锚（口径修正，见证据文件「证伪票面」）：票面写的是 `Select-String 'or_else'`
    /// 计数 == 0，但那**永远不可能为 0** —— 本文件既有 6 处 `unwrap_or_else`（`serde_json`
    /// 序列化兜底 + 本函数兜底）字面上都含 `or_else`。真正标示「平级钩子链」的形态是
    /// `.or_else` 后面紧跟左括号（方法调用形态），其计数在改造前是 7（8 个族链出 7 个连接）。
    ///
    /// needle 用 `concat!` 在编译期拼出 ⇒ 源码里不出现该完整字面量，本测试不会数到自己
    /// （本段注释同样刻意不写出完整形态，否则 `include_str!` 会把注释数进去）。
    ///
    /// 可失败性：把 `dispatch` 的兜底臂恢复成 7 个 `.or_else` 连接 ⇒ 计数 7 ≠ 0 ⇒ 红；
    /// 把查表换成别的实现（表常量不再出现在函数体内）⇒ 第二条断言红。
    #[test]
    fn dispatch_uses_the_command_family_table_and_has_no_or_else_chain() {
        let src = include_str!("protocol.rs");
        let chain_marker = concat!(".or", "_else(");
        assert_eq!(
            src.matches(chain_marker).count(),
            0,
            "顶层分派不得再用平级 or_else 钩子链（表驱动分派取代它）"
        );

        let head = concat!("fn dispatch(", "req: &str");
        let start = src.find(head).expect("本文件里找不到顶层 dispatch 定义");
        let end = start + src[start..].find("\n}").expect("dispatch 之后没有顶格收尾括号");
        let body = &src[start..end];
        assert!(
            body.contains("COMMAND_FAMILY_TABLE"),
            "dispatch 函数体必须查 COMMAND_FAMILY_TABLE（表不能是摆设常量）"
        );
    }

    // ============ T-801-10：实现侧认领集合的双向一致性（复核 A-4）============
    //
    // 缺口原状（`evidence/CODE-REVIEW-W1W2.md` A-4 实测）：上面 9 份清单是**人手抄来的**
    // 第二来源，与 `COMMAND_FAMILY_TABLE` 比对只回答「表与清单是否一致」这一个问题。
    // 往某族 `dispatch` 里加一条臂、既不登记表也不进清单 ⇒ 表与清单两侧都没变 ⇒ 全绿，
    // 而客户端收到 `请求失败：未实现 <新命令>`、实现在族里躺着（实测 611/611 全绿）。
    // ⇒ 断言里必须引入**第三个来源：实现源码本身**（`match` 臂是「这条命令真的会被应答」
    // 的唯一事实源）。三方两两比较后，「实现加了臂但表没登记」与「表登记了但实现没有」
    // 两侧都会红。

    /// 从某族模块的**源码**里抽出其「实现侧认领集合」—— 实现层声称自己应答哪些命令名。
    ///
    /// 两种形态（T-128G 过渡态）：
    /// - **match 臂**（`Result` / `Legacy` 两族仍如此）：`pub fn dispatch(` 体内行首 `"…" =>`；
    /// - **命令表**（8 个实体族，T-128G 起）：`const COMMANDS` 表体内行首 `("…", handler)`。
    ///
    /// 为什么两种形态共用一个函数：传输侧（`server.rs`）的既有测试仍调用本函数读
    /// 车辆族模块源码的实现侧认领集合，而 `server.rs` 不在 T-128G 的改动范围内；
    /// T-128H 把协议注册表改为由族表派生、把传输侧测试改为读族表后，本函数与源码扫描一并移除。
    ///
    /// match 臂扫描口径（三条，目的是**宁可漏报也不误报**）：
    /// 1. 只扫 `pub fn dispatch(` 起、到该函数体那个**顶格** `}`（第 0 列）之间的行；
    /// 2. 只认「去掉缩进后以 `"` 开头、且闭合引号后紧跟 `=>`」的行 —— 即标准 match 臂；
    /// 3. 升序返回，**不去重**（重复臂由调用方单独断言，免得把「写了两次」静默折成一条）。
    ///
    /// 已知盲区（如实登记，不假装已覆盖）：`"a" | "b" => …`、带 guard 的臂、或把命令名
    /// 放进常量/变量再匹配时抓不到。`Result` / `Legacy` 两个族入口当前的写法都不属这类，
    /// 但它是**结构上**抓不到，不是「已验证永不发生」—— 将来改写法前先看这里。
    pub(crate) fn dispatch_arm_names(file_src: &'static str) -> Vec<&'static str> {
        let arms = match_arm_names(file_src);
        if arms.is_empty() {
            table_names_from_source(file_src)
        } else {
            arms
        }
    }

    /// 从某族模块源码 `pub fn dispatch(` 体内的 match 臂抽命令名（升序，不去重）。
    fn match_arm_names(file_src: &'static str) -> Vec<&'static str> {
        let head = "pub fn dispatch(";
        let mut heads = file_src.match_indices(head);
        let start = heads
            .next()
            .map(|(i, _)| i)
            .expect("族模块里必须有一个 pub fn dispatch( 定义");
        assert!(
            heads.next().is_none(),
            "族模块里的族入口必须恰好定义一次（多于一个 ⇒ 本扫描的口径失效）"
        );
        let rest = &file_src[start..];
        let end = rest
            .find("\n}")
            .expect("族入口的函数体必须有一个顶格收尾括号");
        let mut names: Vec<&'static str> = Vec::new();
        for line in rest[..end].lines() {
            let Some(tail) = line.trim_start().strip_prefix('"') else {
                continue;
            };
            let Some(close) = tail.find('"') else {
                continue;
            };
            if !tail[close + 1..].trim_start().starts_with("=>") {
                continue;
            }
            names.push(&tail[..close]);
        }
        names.sort_unstable();
        names
    }

    /// 从某族模块源码的 `const COMMANDS` 表块里抽命令名（升序，不去重）。
    ///
    /// 表行形如 `    ("getEdgeIdList", get_edge_id_list_handler),`：只认行首 `("` 且
    /// 闭合引号后紧跟 `,` 的行。
    fn table_names_from_source(file_src: &'static str) -> Vec<&'static str> {
        let Some(start) = file_src.find("const COMMANDS") else {
            return Vec::new();
        };
        let rest = &file_src[start..];
        let end = rest.find("];").unwrap_or(rest.len());
        let mut names: Vec<&'static str> = Vec::new();
        for line in rest[..end].lines() {
            let Some(tail) = line.trim_start().strip_prefix("(\"") else {
                continue;
            };
            let Some(close) = tail.find('"') else {
                continue;
            };
            if !tail[close + 1..].trim_start().starts_with(',') {
                continue;
            }
            names.push(&tail[..close]);
        }
        names.sort_unstable();
        names
    }

    /// 8 个实体族的命令表（T-128G）：`Family → 该族模块的 COMMANDS 表`。
    ///
    /// 结果族 / legacy 族仍以 match 臂表达认领 ⇒ 返回 `None`（调用方走 [`dispatch_arm_names`]）。
    /// 各族模块的 `Handler` 是同一底层 fn 指针类型的别名 ⇒ 8 张表可归一到同一签名。
    fn entity_command_table(
        family: Family,
    ) -> Option<&'static [(&'static str, fn(&Value, &mut crate::sim::Simulator) -> String)]> {
        match family {
            Family::Vehicle => Some(crate::vehicle_api::COMMANDS),
            Family::Signal => Some(crate::signal_api::COMMANDS),
            Family::Road => Some(crate::road_api::COMMANDS),
            Family::Lane => Some(crate::lane_api::COMMANDS),
            Family::Detector => Some(crate::detector_api::COMMANDS),
            Family::Obstacle => Some(crate::obstacle_api::COMMANDS),
            Family::People => Some(crate::people_api::COMMANDS),
            Family::Nmv => Some(crate::nmv_api::COMMANDS),
            Family::Result | Family::Legacy => None,
        }
    }

    /// `a` 里不在 `b` 里的元素（两表都升序 ⇒ 差集也升序）。断言失败信息用它直接指出差集。
    fn only_in<'a>(a: &[&'a str], b: &[&str]) -> Vec<&'a str> {
        a.iter().copied().filter(|n| !b.contains(n)).collect()
    }

    /// 升序 **+ 去重**的清单副本（`:sorted_names` 的集合化版本）。
    pub(crate) fn sorted_unique(names: &[&'static str]) -> Vec<&'static str> {
        let mut v = sorted_names(names);
        v.dedup();
        v
    }

    /// 10 族的（族, 该族模块源码, 字面量认领清单）三元组 —— 三方比较的两个「非表」来源。
    ///
    /// 清单侧仍取上面 9 份字面量（**不**从 `COMMAND_FAMILY_TABLE` 反算，否则又是自洽）；
    /// 源码侧用 `include_str!` 把族模块原文嵌进测试二进制（编译期取，与运行时文件系统无关）。
    fn family_source_triples() -> [(Family, &'static str, &'static [&'static str]); 10] {
        [
            (Family::Vehicle, include_str!("vehicle_api.rs"), &VEHICLE_COMMANDS[..]),
            (Family::Signal, include_str!("signal_api.rs"), &SIGNAL_COMMANDS[..]),
            (Family::Road, include_str!("road_api.rs"), &ROAD_COMMANDS[..]),
            (Family::Lane, include_str!("lane_api.rs"), &LANE_COMMANDS[..]),
            (Family::Detector, include_str!("detector_api.rs"), &DETECTOR_COMMANDS[..]),
            (Family::Obstacle, include_str!("obstacle_api.rs"), &OBSTACLE_COMMANDS[..]),
            (Family::People, include_str!("people_api.rs"), &PEOPLE_COMMANDS[..]),
            (Family::Nmv, include_str!("nmv_api.rs"), &NMV_COMMANDS[..]),
            (Family::Result, include_str!("result_api.rs"), &RESULT_COMMANDS[..]),
            (Family::Legacy, include_str!("legacy_api.rs"), &LEGACY_COMMANDS[..]),
        ]
    }

    /// AC1/AC2/AC3（T-801-10；T-128G 起实现侧来源随族形态分两路）：**10 个族逐个**做两向集合相等比较 ——
    /// ① `实现侧认领集合 == 该族字面量认领清单`（第二来源，防扫描器自己漂）；
    /// ② `实现侧认领集合 == COMMAND_FAMILY_TABLE 里该族的条目`（这才是「加臂不登记」的判据）。
    ///
    /// 实现侧认领集合的来源（T-128G）：8 个实体族直接读其 `COMMANDS` 命令表的名字
    /// （表是这些族 `dispatch` 的唯一分派来源）；结果族 / legacy 族仍扫 `dispatch` 的 match 臂。
    ///
    /// 为什么必须是**集合相等**而不是子集：只查「清单里的都在实现里」漏掉第 ① 向（多一条臂），
    /// 只查「实现里的都在表里」漏掉第 ② 向（表多登记、实现没有 ⇒ 客户端稳收「未实现」）。
    ///
    /// 可失败性（三条都实测过，原文见 `evidence/T-801-10.md` 突变①/②/③）：
    /// - 在 `vehicle_api::dispatch` 里加一条**表外**臂（如 `"t801_probe_cmd"`）⇒ 该族实现侧多一条
    ///   ⇒ 两条断言同时红，信息里带族名与差集（这正是 A-4 那 611/611 全绿场景，本票起会红）；
    /// - 从规范表删掉某族一条命令（实现不动）⇒ 「表 vs 实现」红（`实现多出 [...]`）；
    /// - 从族 `dispatch` 删掉一条臂（表与清单不动）⇒ 同样红（`表多出 [...]`）。
    #[test]
    fn every_family_dispatch_arms_equal_its_claim_list_and_table_entries() {
        for (family, file_src, claim_list) in family_source_triples() {
            let mut arms = match entity_command_table(family) {
                Some(table) => {
                    let mut names: Vec<&'static str> = table.iter().map(|(name, _)| *name).collect();
                    names.sort_unstable();
                    names
                }
                None => dispatch_arm_names(file_src),
            };
            let raw_len = arms.len();
            arms.dedup();
            assert_eq!(
                arms.len(),
                raw_len,
                "{family:?}：实现侧有重复的认领条目（同一命令写了两遍 ⇒ 后一条是死代码）"
            );

            let claimed = sorted_unique(claim_list);
            let tabled = table_names_of(family);

            let impl_only = only_in(&arms, &claimed);
            let list_only = only_in(&claimed, &arms);
            assert!(
                impl_only.is_empty() && list_only.is_empty(),
                "{family:?}：实现 vs 认领清单不一致 —— 实现多出 {impl_only:?}（加了臂没进清单）/ \
                 清单多出 {list_only:?}（清单写了但实现没有）；期望 {claimed:?} 实际 {arms:?}"
            );

            let impl_only_table = only_in(&arms, &tabled);
            let table_only = only_in(&tabled, &arms);
            assert!(
                impl_only_table.is_empty() && table_only.is_empty(),
                "{family:?}：实现 vs COMMAND_FAMILY_TABLE 不一致 —— 实现多出 {impl_only_table:?}\
                 （未登记规范表 ⇒ 客户端只会收到「请求失败：未实现 …」，实现在族里躺成死代码）/ \
                 表多出 {table_only:?}（表登记了但实现没有）；期望 {tabled:?} 实际 {arms:?}"
            );
        }
    }

    /// AC2 第 2 条：本文件对结果族入口的**字面命中数必须恰好为 1**。
    ///
    /// 口径同前 8 个族（M2 T-204 起）：防有人为了「确保生效」再补一个钩子/分支。
    /// needle 用 `concat!` 在编译期拼出来 ⇒ 源码里**不出现**该完整字面量，
    /// 否则本测试会把自己数成第 2 处（假命中）。
    #[test]
    fn result_family_entry_appears_exactly_once_this_file() {
        let needle = concat!("result_api", "::dispatch");
        let src = include_str!("protocol.rs");
        assert_eq!(
            src.matches(needle).count(),
            1,
            "本文件对结果族入口的字面命中数必须恰好为 1（与前 8 族同口径）"
        );
    }
}
