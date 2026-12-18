//! 协议分派层：68 条 socket 命令按 10 个命令族路由，路由由每族的 `COMMANDS` 命令表派生。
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

/// 判断 `func` 是否在某族 `COMMANDS` 表里（线性查找，与 match 同量级，不分配）。
fn table_claims<T>(table: &[(&str, T)], func: &str) -> bool {
    table.iter().any(|(name, _)| *name == func)
}

/// 10 个族各自的 `COMMANDS` 命令表（T-128H 起**唯一**的命令登记处）。
///
/// 历史（为什么不再是 68 行手写路由表）：8 个族原先以平级钩子串在 `dispatch` 的兜底分支里，
/// 「一条命令只属一个族」没有断言；T-801-01 加了手写 `命令名 → 族` 表 + 10 份手写认领清单 +
/// match 臂三源比对；T-128G/H 把每个族的命令表下沉到族模块（`COMMANDS`），路由改由
/// `Family::ALL` + [`Family::claims`] 逐族查表派生 ⇒ 手写路由表与手写清单全部删除，
/// 「命令名只在族表出现一次」由表级断言守卫（总 68 / 每族条数 / 全局无重名）。
impl Family {
    /// 全部 10 族（路由候选与测试枚举的唯一族清单；顺序固定）。
    pub(crate) const ALL: [Family; 10] = [
        Family::Vehicle,
        Family::Signal,
        Family::Road,
        Family::Lane,
        Family::Detector,
        Family::Obstacle,
        Family::People,
        Family::Nmv,
        Family::Result,
        Family::Legacy,
    ];

    /// 本族是否认领 `func`：查该族 `COMMANDS` 命令表。
    pub(crate) fn claims(self, func: &str) -> bool {
        match self {
            Family::Vehicle => table_claims(crate::vehicle_api::COMMANDS, func),
            Family::Signal => table_claims(crate::signal_api::COMMANDS, func),
            Family::Road => table_claims(crate::road_api::COMMANDS, func),
            Family::Lane => table_claims(crate::lane_api::COMMANDS, func),
            Family::Detector => table_claims(crate::detector_api::COMMANDS, func),
            Family::Obstacle => table_claims(crate::obstacle_api::COMMANDS, func),
            Family::People => table_claims(crate::people_api::COMMANDS, func),
            Family::Nmv => table_claims(crate::nmv_api::COMMANDS, func),
            Family::Result => table_claims(crate::result_api::COMMANDS, func),
            Family::Legacy => table_claims(crate::legacy_api::COMMANDS, func),
        }
    }

    /// 本族命令名（升序）—— 测试期枚举族表用（族表是唯一命令来源，测试不再手抄清单）。
    #[cfg(test)]
    pub(crate) fn command_names(self) -> Vec<&'static str> {
        match self {
            Family::Vehicle => sorted_table_names(crate::vehicle_api::COMMANDS),
            Family::Signal => sorted_table_names(crate::signal_api::COMMANDS),
            Family::Road => sorted_table_names(crate::road_api::COMMANDS),
            Family::Lane => sorted_table_names(crate::lane_api::COMMANDS),
            Family::Detector => sorted_table_names(crate::detector_api::COMMANDS),
            Family::Obstacle => sorted_table_names(crate::obstacle_api::COMMANDS),
            Family::People => sorted_table_names(crate::people_api::COMMANDS),
            Family::Nmv => sorted_table_names(crate::nmv_api::COMMANDS),
            Family::Result => sorted_table_names(crate::result_api::COMMANDS),
            Family::Legacy => sorted_table_names(crate::legacy_api::COMMANDS),
        }
    }
}

/// 取一张命令表的命令名（升序；不去重，重复由调用方的表级断言抓出）。
#[cfg(test)]
fn sorted_table_names<T>(table: &[(&'static str, T)]) -> Vec<&'static str> {
    let mut names: Vec<&'static str> = table.iter().map(|(name, _)| *name).collect();
    names.sort_unstable();
    names
}

/// 顶层协议分派：解析 JSON → 查各族 `COMMANDS` 命令表定位族 → 调族入口。
///
/// 表外命令与「族表登记了但族入口不认领」都落既有兜底串 `请求失败：未实现 <func>`
/// （后者由 `every_table_command_is_dispatchable_and_unknown_commands_fall_back` 守卫）。
pub(crate) fn dispatch(req: &str, state: &ServerState) -> String {
    let parsed: Value = match serde_json::from_str(req) {
        Ok(v) => v,
        Err(e) => return format!("请求失败：JSON 解析错误 {e}"),
    };
    let func = parsed.get("clientRequestFunction").and_then(|v| v.as_str()).unwrap_or("");
    let params = parsed.get("clientRequestParameter").cloned().unwrap_or(Value::Null);
    let Some(family) = Family::ALL.iter().copied().find(|family| family.claims(func)) else {
        return format!("请求失败：未实现 {func}");
    };
    family
        .entry(func, &params, state)
        .unwrap_or_else(|| format!("请求失败：未实现 {func}"))
}

/// 协议层不变量断言的测试模块（TD-166 / T-110D：从 `server.rs` 搬入）。
///
/// T-128H 起不再有 10 份手写族认领清单与源码扫描 helper：`Family::command_names`（命令表
/// 派生）是测试侧枚举命令的唯一来源，传输侧（`server.rs` 的测试）直接经它取命令名做
/// 端到端分派断言。**为什么保留 `pub(crate) mod tests`**：本模块的接线/表级断言需要
/// `include_str!("protocol.rs")` 自扫源码，与传输侧的运行时夹具分层不同；`#[cfg(test)]`
/// 门控下对生产二进制零影响，不新增任何生产 API。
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

    // ============ 表级不变量（T-801-01 → T-128H 派生自族表）============
    //
    // T-128H 起协议层不再有手写 `命令名 → 族` 表与 10 份手写认领清单：唯一命令来源是 10 个
    // 族模块各自的 `COMMANDS` 命令表（`Family::command_names` 从表派生）。
    // 这里保留三条表级不变量（总 68 / 每族条数 / 全局无重名），行为侧断言在
    // `server::tests::every_table_command_is_claimed_by_exactly_one_family` 与
    // `every_table_command_is_dispatchable_and_unknown_commands_fall_back`。

    /// 表级不变量：10 张族表合计恰好 **68** 条，每族条数 = 23/7/4/6/4/2/5/5/1/11（road+lane=10）。
    ///
    /// 期望值来源（防恒真，独立于族表）：`wiki/socket-api.md` §2 的 68 条协议面口径与
    /// `tools/proto_smoke.py` 的逐条真实调用（第三方断言，`AGENTS.md` §4 第 6 条）。
    ///
    /// 可失败性：删掉任一族表一条命令 ⇒ 总数与该族条数同时红；把命令挪到别的族 ⇒ 两族条数红。
    #[test]
    fn family_command_tables_cover_68_commands_grouped_by_family() {
        let count = |family: Family| family.command_names().len();
        let total: usize = Family::ALL.iter().map(|family| count(*family)).sum();
        assert_eq!(total, 68, "10 张族表合计必须恰好 68 条（协议面 68 全部有归属）");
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
    }

    /// 表级不变量：10 张族表的命令名**两两不重**（全局去重后 == 总条数）。
    ///
    /// 同时覆盖两面：① 同一条命令出现在两个族 ⇒ 路由 `Family::ALL.find(claims)` 只会命中前者，
    /// 后者成死登记；② 同一条命令在同一族表里写两遍 ⇒ 去重后少 1。
    ///
    /// 可失败性：把 `getEdgeIdList` 再登记进车辆族表 ⇒ 去重后 67 ≠ 68 ⇒ 红。
    #[test]
    fn family_command_tables_have_no_duplicate_command_names() {
        let mut names: Vec<&'static str> = Family::ALL
            .iter()
            .flat_map(|family| family.command_names())
            .collect();
        let total = names.len();
        names.sort_unstable();
        names.dedup();
        assert_eq!(
            names.len(),
            total,
            "族表命令名全局去重后必须与总条数相等；不等 ⇒ 有命令被登记两次（其中一处是死登记）"
        );
    }

    /// 表级不变量：路由由族表派生（`dispatch` 体遍历 `Family::ALL` 并逐族 `claims`），
    /// 每个族表命令名恰好被 1 个族 `claims` 认领，未知 / 形近命令不被任何族认领。
    ///
    /// 与 `server::tests::every_table_command_is_claimed_by_exactly_one_family` 互补：
    /// 这里只测 `Family::claims` 的路由判定本身（纯表，不依赖 `ServerState`）。
    ///
    /// 可失败性：把某命令同时登记进两个族表 ⇒ 「恰好 1 个族认领」红；
    /// 把 `claims` 的等值比较改成大小写不敏感 ⇒ 形近命令断言红。
    #[test]
    fn every_command_name_is_claimed_by_exactly_one_family() {
        for family in Family::ALL {
            for name in family.command_names() {
                let claiming: Vec<Family> = Family::ALL
                    .iter()
                    .copied()
                    .filter(|candidate| candidate.claims(name))
                    .collect();
                assert_eq!(
                    claiming,
                    vec![family],
                    "{name} 必须恰好被 1 个族认领（期望 {family:?}，实际 {claiming:?}）"
                );
            }
        }
        for stranger in ["", "getLaneIdListX", "GetLaneIdList", "getLaneIdList "] {
            for family in Family::ALL {
                assert!(
                    !family.claims(stranger),
                    "{stranger:?} 不在族表内，{family:?} 不得认领它"
                );
            }
        }
    }

    /// 表级不变量：路由由族表派生（`dispatch` 体遍历 `Family::ALL` 并逐族 `claims`），
    /// 且顶层分派**不再**用平级 `or_else` 钩子链。
    ///
    /// needle 用 `concat!` 在编译期拼出 ⇒ 源码里不出现该完整字面量，本测试不会数到自己
    /// （本段注释同样刻意不写出完整形态，否则 `include_str!` 会把注释数进去）。
    ///
    /// 可失败性：把 `dispatch` 的兜底臂恢复成 7 个链式钩子 ⇒ 计数 7 ≠ 0 ⇒ 红；
    /// 把查表换成别处的手写路由表（函数体不再出现 `Family::ALL` / `claims(`）⇒ 第二、三条断言红。
    #[test]
    fn dispatch_uses_family_tables_and_has_no_or_else_chain() {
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
            body.contains("Family::ALL"),
            "dispatch 函数体必须遍历 Family::ALL（族路由由族表派生，不能是摆设常量）"
        );
        assert!(
            body.contains("claims("),
            "dispatch 函数体必须经 Family::claims 查族表"
        );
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
