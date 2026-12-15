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
                    let mut sim = $state.sim.lock().unwrap();
                    crate::$module::dispatch($func, $params, &mut sim)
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
                let mut recorder = state.recorder.lock().unwrap();
                crate::result_api::dispatch(func, params, &mut recorder, &state.result_dir)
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
/// 登记纪律：新增命令 = ① 在族模块内实现并加进该族 `dispatch` 的 match 臂；
/// ② **在本表的对应族段里加一行**。只做 ① 不做 ② ⇒ 该命令永远走不到（`dispatch` 查不到表项
/// 即落兜底串），是一个**静默**的失效。
///
/// # 残留风险（如实登记，不假装已覆盖）
///
/// 这条结构性缺口**已由双向断言覆盖**（T-801-10 消费，2026-12-05）：测试
/// `every_family_dispatch_arms_equal_its_claim_list_and_table_entries` 用 `include_str!` 把 10 个族模块的源码
/// 嵌进来、抽出各自 `dispatch` 的 match 臂，再与「手写字面量清单」和「本表的该族条目」**两向集合相等**比对。
/// ⇒「只实现、不登记本表」现在**会红**（实测：给 `vehicle_api::dispatch` 插一条表外臂 ⇒ 2 条断言 FAILED；
/// 同一变异在 T-801-10 之前是 611/611 全绿、命令成死代码）。旧版注释这里写的「本文件的断言抓不到它」已过期。
///
/// **仍存的盲区（结构上抓不到，不是「已覆盖」）**：match 臂的三种写法 —— ① `"a" | "b" => …`（多模式一臂）、
/// ② 带 guard 的臂（`if … =>`）、③ 命令名先存常量再匹配。提取器只认「行首为 `"` 且闭合引号紧跟 `=>`」的形状；
/// 当前 10 个族入口**一个都不属**这类。另：`tools/proto_smoke.py` 是另一层独立护栏，但它只在恰好调用了
/// 这条新命令时才红 —— 所以「实现臂 / 手写清单 / 本表」三处的双向断言才是主判据。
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
