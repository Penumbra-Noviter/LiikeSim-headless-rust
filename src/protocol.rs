//! 协议分派层：68 条 socket 命令按 10 个命令族路由，路由由每族的 `COMMANDS` 命令表派生。
//!
//! 传输（accept loop / 行时限 / 写帧）在 `server.rs`；共享状态在 `server_state.rs`；
//! legacy 命令语义在 `legacy_api.rs`；各实体/结果族在其 `*_api.rs`。

use serde_json::Value;

use crate::proto_util::{fail_with, REQUEST};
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
    ///
    /// **由穷尽 `match` 派生**（TD-215 / 批次 141）：`match Family::Vehicle { … }` 的 or-pattern 臂
    /// 逐个列出全部 10 个变体，新增 `Family` 变体时**本处编译失败**（non-exhaustive patterns）——
    /// 报错点正好落在注册表旁边，而不是只在 `claims` / `entry` / `command_names` / `prefix_table` 里。
    /// ⇒ `ALL` 不再是「自己证明自己」的数组字面量，而是穷尽匹配的产物。
    ///
    /// **禁止**把 or-pattern 臂改写成 `_ => …`：那等于放弃本机制（`CONSENSUS.md` §8 的判伪条件）。
    /// 数组元素仍逐项写出 —— 本机制要避免的是「没有编译器把作者拽回这一处」，不是避免写 10 行。
    pub(crate) const ALL: [Family; 10] = match Family::Vehicle {
        Family::Vehicle
        | Family::Signal
        | Family::Road
        | Family::Lane
        | Family::Detector
        | Family::Obstacle
        | Family::People
        | Family::Nmv
        | Family::Result
        | Family::Legacy => [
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
        ],
    };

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
        Err(e) => return fail_with(REQUEST, format_args!("JSON 解析错误 {e}")),
    };
    let func = parsed.get("clientRequestFunction").and_then(|v| v.as_str()).unwrap_or("");
    let params = parsed.get("clientRequestParameter").cloned().unwrap_or(Value::Null);
    let Some(family) = Family::ALL.iter().copied().find(|family| family.claims(func)) else {
        return fail_with(REQUEST, format_args!("未实现 {func}"));
    };
    family
        .entry(func, &params, state)
        .unwrap_or_else(|| fail_with(REQUEST, format_args!("未实现 {func}")))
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

    // ============ TD-215 / 批次 141：`Family::ALL` 注册表 ============

    /// 注册表**无重复**：`ALL` 的穷尽 `match` 只保证「每个变体都被某个臂匹配」，
    /// 不保证数组里**不重复、不缺项**。与「长度 = 变体数」合起来 ⇒ `ALL` 恰好是枚举
    /// 变体集的一个排列。
    ///
    /// 为什么必须有这条（`SPEC.md` §1 第二处缺口）：`ALL` 的长度写在类型里（`[Family; 10]`）——
    /// **删一项**由类型抓（E0308），但**换一项**（长度不变、内容重复）编译器无感，而表级守卫
    /// 未必都红（某族条数翻倍、总数同时变化）。
    /// 可失败性：把数组最后一项 `Family::Legacy` 改成 `Family::Result` ⇒ 本测试点名
    /// `Family::Result` 重复（T-141A 验收 4 实测）。
    #[test]
    fn family_all_lists_every_variant_exactly_once() {
        let mut seen = std::collections::BTreeSet::new();
        for f in Family::ALL {
            assert!(seen.insert(format!("{f:?}")), "Family::ALL 出现重复变体：{f:?}");
        }
        assert_eq!(Family::ALL.len(), 10, "Family::ALL 条目数 = 枚举变体数（新增变体须同步）");
    }

    /// 机制自守卫：`ALL` 的 match 臂**不得退化成 `_` 通配**（`CONSENSUS.md` §8 判伪条件），
    /// 也不得退回裸数组字面量 —— 两者都会让「新增变体时编译器在此处报错」这个机制静默失效，
    /// 而 `family_all_lists_every_variant_exactly_once` 仍然全绿（T-141B：审查 F1 实测确认）。
    ///
    /// 判据（对 `include_str!("protocol.rs")` 自扫）：`ALL` 的声明**必须**是
    /// `= match …` 形态（不是数组字面量），且从声明到 `\n    };` 收尾之间不得出现 `_ =>`。
    /// `concat!` 拆分判据字面量 ⇒ 本测试不会数到自己；文档注释里**不得**写出完整注册
    /// 声明串（否则声明退回数组时 `find` 会命中注释里的字面量，出现假绿 —— T-141B 自查）。
    #[test]
    fn all_match_arm_lists_every_variant_not_wildcard() {
        let src = include_str!("protocol.rs");
        let start = src
            .find(concat!("pub(crate) const ALL: [Family; ", "10] = match"))
            .expect("`Family::ALL` 必须是穷尽 match 的产物（不是裸数组字面量）");
        let end = start
            + src[start..]
                .find("\n    };")
                .expect("`ALL` 定义未在预期的 `\\n    };` 收尾 ⇒ 判据面不确定");
        assert!(
            !src[start..end].contains(concat!("_", " =>")),
            "`ALL` 的 match 臂被写成通配符 `_ =>` ⇒ TD-215 机制失效（or-pattern 必须逐个列出变体）"
        );
    }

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

    // ============ TD-214 / 批次 140：失败前缀的中央契约清单 ============

    impl Family {
        /// 本族 `prefix::PREFIXES` 表（协议层契约审计的**唯一枚举点**，TD-214 / 批次 140）。
        ///
        /// `match self` 对 10 个变体**穷尽**（不写 `_` 臂）：给 `Family` 新增一个变体时，
        /// 这里会编译失败而不是静默漏登记 —— 与 `claims` / `command_names` 同口径。
        fn prefix_table(self) -> &'static [(&'static str, &'static str)] {
            match self {
                Family::Vehicle => crate::vehicle_api::prefix::PREFIXES,
                Family::Signal => crate::signal_api::prefix::PREFIXES,
                Family::Road => crate::road_api::prefix::PREFIXES,
                Family::Lane => crate::lane_api::prefix::PREFIXES,
                Family::Detector => crate::detector_api::prefix::PREFIXES,
                Family::Obstacle => crate::obstacle_api::prefix::PREFIXES,
                Family::People => crate::people_api::prefix::PREFIXES,
                Family::Nmv => crate::nmv_api::prefix::PREFIXES,
                Family::Legacy => crate::legacy_api::prefix::PREFIXES,
                // 结果族不含族前缀：`result_api` 的失败走内部拼串 / 日志，没有协议前缀表。
                Family::Result => &[],
            }
        }
    }

    /// 全仓协议失败前缀的**唯一契约清单**（逐字期望，TD-214 / 批次 140）。
    ///
    /// 新增/修改任何族前缀都必须同时改这里与那个族的 `prefix::PREFIXES` ——
    /// 这是本仓「失败串契约单一 owner」的落点。清单与各族表的并集必须**双向相等**
    /// （`every_protocol_failure_prefix_is_registered_and_verbatim` 的判据）。
    ///
    /// 条数：**30** = 29 条族内 + 1 条共享（`proto_util::REQUEST`）。
    const EXPECTED_PREFIXES: &[&str] = &[
        // 共享前缀（各族 `mod prefix` 经 `pub use crate::proto_util::REQUEST` 复用；
        // `signal_api` 直接 `use` 不转出）
        crate::proto_util::REQUEST, // "请求失败："
        // vehicle_api（11）
        "获取车辆信息失败：",
        "设置车辆速度失败：",
        "设置车辆加速度失败：",
        "设置车辆最大速度失败：",
        "设置车辆目标车道失败：",
        "设置车辆路径失败：",
        "添加车辆失败：",
        "移动车辆失败：",
        "移除车辆失败：",
        "获取车辆统计信息失败：",
        "获取失败：",
        // signal_api（4，T-140A 建表）
        "获取信号灯信息失败：",
        "设置信号灯相位失败：",
        "设置信号灯相位状态失败：",
        "设置信号灯相位持续时间失败：",
        // road_api（1）
        "获取路段信息失败：",
        // lane_api（5）
        "获取车道列表失败：",
        "获取车道信息失败：",
        "设置车道限速失败：",
        "设置车道开闭状态失败：",
        "设置车道限行类型失败：",
        // detector_api（1）
        "获取数据采集点信息失败：",
        // obstacle_api（2）
        "添加障碍物失败：",
        "获取障碍物信息失败：",
        // people_api（4）
        "添加行人失败：",
        "移动行人失败：",
        "移除行人失败：",
        "获取行人信息失败：",
        // legacy_api（1）
        "设置RSU目标限速失败：",
        // nmv_api（0）与 result_api（0）：无族内前缀，见 `prefix_table` 的对应臂。
    ];

    /// 各族表里的前缀文本（**不含**共享的 `REQUEST`）。
    fn family_local_prefixes() -> Vec<(&'static str, &'static str)> {
        let mut out = Vec::new();
        for family in Family::ALL {
            for (name, text) in family.prefix_table() {
                out.push((*name, *text));
            }
        }
        out
    }

    /// **全族失败前缀的中央契约断言**：各族 `PREFIXES` 的并集 + `REQUEST` == [`EXPECTED_PREFIXES`]。
    ///
    /// 三条判据（每条各自可失败）：
    /// 1. 集合相等（双向）：缺一条 ⇒ 该族新增前缀未登记；多一条 ⇒ 清单里写了不存在的串。
    /// 2. 每条以**全角冒号**收尾且不含半角冒号（半角会静默改变协议文本）。
    /// 3. 族内前缀在清单里**恰好一次**、且在**全部族表里恰好一次** —— 跨族重复 = 契约冲突
    ///    （两族抢同一个前缀，改了其中一族的措辞就会同时改掉另一族的输出）。
    ///
    /// 可失败性：从 `EXPECTED_PREFIXES` 删一条 ⇒ 判据 1 报「清单缺失」；把某族某前缀改一个字
    /// ⇒ 判据 1 报「清单缺失 + 多余」两条。两者都由本测试独立捕获，不依赖 `proto_smoke.py`。
    #[test]
    fn every_protocol_failure_prefix_is_registered_and_verbatim() {
        let local = family_local_prefixes();

        // ---- 判据 1：双向集合相等（排序后逐项比，报缺失与多余）----
        let mut actual: Vec<&str> = local.iter().map(|(_, text)| *text).collect();
        actual.push(crate::proto_util::REQUEST);
        actual.sort_unstable();
        let mut expected: Vec<&str> = EXPECTED_PREFIXES.to_vec();
        expected.sort_unstable();

        let missing: Vec<&str> = expected
            .iter()
            .copied()
            .filter(|p| !actual.contains(p))
            .collect();
        let extra: Vec<&str> = actual
            .iter()
            .copied()
            .filter(|p| !expected.contains(p))
            .collect();
        assert!(
            missing.is_empty() && extra.is_empty(),
            "中央契约清单与各族 prefix::PREFIXES 的并集必须双向相等；\
             清单有、族表无（缺失）={missing:?}；族表有、清单无（多余）={extra:?}"
        );
        assert_eq!(
            actual.len(),
            expected.len(),
            "并集与清单必须逐条一一对应（条数不等说明有重复登记：actual={}, expected={}）",
            actual.len(),
            expected.len()
        );

        // ---- 判据 2：全角冒号收尾、无半角冒号 ----
        for prefix in &actual {
            assert!(
                prefix.ends_with('：'),
                "{prefix:?} 必须以全角冒号收尾（原版契约形态）"
            );
            assert!(!prefix.contains(':'), "{prefix:?} 不得含半角冒号");
        }

        // ---- 判据 3：族内前缀在清单里恰好一次 ----
        for (name, text) in &local {
            let in_list = EXPECTED_PREFIXES.iter().filter(|p| **p == *text).count();
            assert_eq!(
                in_list, 1,
                "{name} 的前缀 {text:?} 在 EXPECTED_PREFIXES 里出现了 {in_list} 次（必须恰好 1 次）"
            );
            // ---- 判据 3b：跨族不得重复（两族共用同一个前缀 = 契约冲突）----
            let across = local.iter().filter(|(_, t)| t == text).count();
            assert_eq!(
                across, 1,
                "{name} 的前缀 {text:?} 在全部族表里出现了 {across} 次（跨族重复 = 契约冲突）"
            );
        }
    }

    /// 每族 `PREFIXES` 的 `(名字, 文本)` 必须与该族**同名常量**一致（表不是手抄副本）。
    ///
    /// 实现口径：右侧的文本取自常量本身（`prefix::GET_INFO` 等），左侧的**名字**是手写期望
    /// ⇒ 表里改错名字 / 绑错常量 / 漏项 / 多项 / 顺序漂移都会红。文本本身是否等于协议契约，
    /// 由 [`every_protocol_failure_prefix_is_registered_and_verbatim`] 判据 1 独立锁住。
    ///
    /// 可失败性：把 `road_api::prefix::PREFIXES` 的 `("GET", GET)` 改成 `("GET", "x")` ⇒
    /// 本测试红（T-140B 的证伪实验之一）；把 nmv 的空表填上一项 ⇒ 本测试红。
    #[test]
    fn every_family_prefix_table_matches_its_constant() {
        use crate::detector_api::prefix as detector;
        use crate::lane_api::prefix as lane;
        use crate::legacy_api::prefix as legacy;
        use crate::nmv_api::prefix as nmv;
        use crate::obstacle_api::prefix as obstacle;
        use crate::people_api::prefix as people;
        use crate::road_api::prefix as road;
        use crate::signal_api::prefix as signal;
        use crate::vehicle_api::prefix as vehicle;

        // 每族一张 (名字, 常量) 表：名字手写，文本取常量。
        let vehicle_want: &[(&str, &str)] = &[
            ("GET_INFO", vehicle::GET_INFO),
            ("SET_SPEED", vehicle::SET_SPEED),
            ("SET_ACCEL", vehicle::SET_ACCEL),
            ("SET_MAX_SPEED", vehicle::SET_MAX_SPEED),
            ("SET_TARGET_LANE", vehicle::SET_TARGET_LANE),
            ("SET_ROUTE", vehicle::SET_ROUTE),
            ("ADD", vehicle::ADD),
            ("MOVE", vehicle::MOVE),
            ("REMOVE", vehicle::REMOVE),
            ("GET_STATS", vehicle::GET_STATS),
            ("GET", vehicle::GET),
        ];
        let signal_want: &[(&str, &str)] = &[
            ("GET_INFO", signal::GET_INFO),
            ("SET_PHASE", signal::SET_PHASE),
            ("SET_PHASE_STATE", signal::SET_PHASE_STATE),
            ("SET_PHASE_DURATION", signal::SET_PHASE_DURATION),
        ];
        let road_want: &[(&str, &str)] = &[("GET", road::GET)];
        let lane_want: &[(&str, &str)] = &[
            ("LANE_LIST", lane::LANE_LIST),
            ("LANE_INFO", lane::LANE_INFO),
            ("SET_SPEED", lane::SET_SPEED),
            ("SET_OPEN", lane::SET_OPEN),
            ("SET_RESTRICT", lane::SET_RESTRICT),
        ];
        let detector_want: &[(&str, &str)] = &[("DC_INFO", detector::DC_INFO)];
        let obstacle_want: &[(&str, &str)] = &[
            ("ADD", obstacle::ADD),
            ("OBSTACLE_INFO", obstacle::OBSTACLE_INFO),
        ];
        let people_want: &[(&str, &str)] = &[
            ("ADD", people::ADD),
            ("MOVE", people::MOVE),
            ("REMOVE", people::REMOVE),
            ("INFO", people::INFO),
        ];
        let legacy_want: &[(&str, &str)] = &[("RSU_SET_SPEED", legacy::RSU_SET_SPEED)];
        // nmv 与 result 无族内前缀：空表是**声明**（「本族确实没有」），不是「忘了写」。
        let nmv_want: &[(&str, &str)] = &[];
        let result_want: &[(&str, &str)] = &[];

        for (family, want) in [
            (Family::Vehicle, vehicle_want),
            (Family::Signal, signal_want),
            (Family::Road, road_want),
            (Family::Lane, lane_want),
            (Family::Detector, detector_want),
            (Family::Obstacle, obstacle_want),
            (Family::People, people_want),
            (Family::Nmv, nmv_want),
            (Family::Result, result_want),
            (Family::Legacy, legacy_want),
        ] {
            assert_eq!(
                family.prefix_table(),
                want,
                "{family:?} 族的 prefix::PREFIXES 必须与同名常量逐项一致（名字 + 顺序）"
            );
        }

        // 10 族全部被上面的循环覆盖（`Family::ALL` 与循环列表是同一集合）。
        assert_eq!(Family::ALL.len(), 10, "Family::ALL 必须是 10 个族");

        // 空表断言：nmv / result 明确无族内前缀（表允许为空，且空得有意义）。
        assert!(nmv::PREFIXES.is_empty(), "nmv_api 没有族内前缀 ⇒ 表必须为空");
        assert!(nmv_want.is_empty(), "nmv 的期望表也是空的（防上面循环写错）");
    }

    // ============ TD-214 / 批次 140 T-140C：统一生产段失败串守卫 ============

    /// 本守卫的扫描目标：9 个族文件 + `protocol.rs`，各带该族 `prefix::PREFIXES` 的文本。
    ///
    /// `protocol.rs` 的允许集为**空**（它没有 `mod prefix`）⇒ 严格模式：生产段出现任何含
    /// 「失败」的字面量都算违规。
    const PREFIX_SCAN_TARGETS: [(&str, &str, &[(&str, &str)]); 10] = [
        ("vehicle_api.rs", include_str!("vehicle_api.rs"), crate::vehicle_api::prefix::PREFIXES),
        ("signal_api.rs", include_str!("signal_api.rs"), crate::signal_api::prefix::PREFIXES),
        ("road_api.rs", include_str!("road_api.rs"), crate::road_api::prefix::PREFIXES),
        ("lane_api.rs", include_str!("lane_api.rs"), crate::lane_api::prefix::PREFIXES),
        ("people_api.rs", include_str!("people_api.rs"), crate::people_api::prefix::PREFIXES),
        (
            "obstacle_api.rs",
            include_str!("obstacle_api.rs"),
            crate::obstacle_api::prefix::PREFIXES,
        ),
        (
            "detector_api.rs",
            include_str!("detector_api.rs"),
            crate::detector_api::prefix::PREFIXES,
        ),
        ("nmv_api.rs", include_str!("nmv_api.rs"), crate::nmv_api::prefix::PREFIXES),
        ("legacy_api.rs", include_str!("legacy_api.rs"), crate::legacy_api::prefix::PREFIXES),
        // 无 `mod prefix` ⇒ 空允许集（见上方文档）。
        ("protocol.rs", include_str!("protocol.rs"), &[]),
    ];

    /// 一个源文件的**生产段**：`(1 起行号, 行文本)`，止于 `#[cfg(test)]` + `mod tests` 行对。
    ///
    /// **为什么按行对切、而不是 `split("#[cfg(test)]")`**：生产段的文档注释里只要出现该字样
    /// （例如「本文件的测试都在 `#[cfg(test)]` 段内」），字符串切分就会把切点前移到注释处，
    /// 扫描面静默缩小、守卫假绿。行对判据要求下一行是模块声明，注释行天然不满足。
    /// `vehicle_api.rs` 另有 `#[cfg(test)] pub(crate) use …`，同样被行对判据跳过。
    ///
    /// 找不到行对 ⇒ panic。**不许**退化成「扫整文件」：那样测试代码里的失败串会变成假红。
    fn production_lines<'a>(file: &str, src: &'a str) -> Vec<(usize, &'a str)> {
        let lines: Vec<&str> = src.lines().collect();
        let mut cut = None;
        for i in 0..lines.len().saturating_sub(1) {
            if lines[i].trim() != "#[cfg(test)]" {
                continue;
            }
            let next = lines[i + 1].trim_start();
            if next.starts_with("mod tests") || next.starts_with("pub(crate) mod tests") {
                cut = Some(i);
                break;
            }
        }
        let cut = cut.unwrap_or_else(|| {
            panic!(
                "{file} 里找不到 `#[cfg(test)]` + `mod tests` 行对 ⇒ 生产段边界不明；\
                 拒绝静默扫整文件（测试段里的失败串会造成假红）"
            )
        });
        lines[..cut]
            .iter()
            .enumerate()
            .map(|(i, l)| (i + 1, *l))
            .collect()
    }

    /// 一行里所有**字符串字面量**的内容（不含引号）。逐字符扫：`"` 定界、`\` 转义
    /// （`\"` 不算闭合）；不在字面量内时遇到 `//` 即止（其后是注释）。
    ///
    /// 这覆盖 `concat!("获取信号灯信息失败", "：")` 这类拆分：两个片段分别成为独立字面量，
    /// 带「失败」的那个片段既不在声明行、也不是任何已登记前缀 ⇒ 被判违规。
    fn string_literals(line: &str) -> Vec<String> {
        let chars: Vec<char> = line.chars().collect();
        let mut out = Vec::new();
        let mut buf = String::new();
        let mut in_lit = false;
        let mut escaped = false;
        let mut i = 0;
        while i < chars.len() {
            let c = chars[i];
            if in_lit {
                if escaped {
                    buf.push(c);
                    escaped = false;
                } else if c == '\\' {
                    escaped = true;
                } else if c == '"' {
                    out.push(std::mem::take(&mut buf));
                    in_lit = false;
                } else {
                    buf.push(c);
                }
            } else if c == '"' {
                in_lit = true;
            } else if c == '/' && chars.get(i + 1) == Some(&'/') {
                break;
            }
            i += 1;
        }
        out
    }

    /// 若该行是 `pub const <NAME>: &str = "<text>";` 形态，返回 `(NAME, text)`。
    ///
    /// 名字限定 `[A-Z0-9_]+`、文本不含引号与反斜杠：这两条把「一条前缀一个声明」的形态
    /// 与任何别的常量声明区分开（前缀文本是纯中文 + 全角冒号）。
    fn declared_prefix(line: &str) -> Option<(&str, &str)> {
        let t = line.trim();
        let rest = t.strip_prefix("pub const ")?;
        let (name, rest) = rest.split_once(": &str = \"")?;
        if name.is_empty()
            || !name
                .chars()
                .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
        {
            return None;
        }
        let text = rest.strip_suffix("\";")?;
        if text.contains('"') || text.contains('\\') {
            return None;
        }
        Some((name, text))
    }

    /// 生产段里 `mod prefix { … }` 块内各行的 1 起行号（按花括号配平；`pub(crate)` 可见性可选）。
    ///
    /// 返回空 ⇒ 本文件没有前缀表块（当前唯一这种文件是 `protocol.rs`）。
    fn prefix_block_lines(lines: &[(usize, &str)]) -> Vec<usize> {
        let mut out = Vec::new();
        let mut depth = 0usize;
        for (lineno, line) in lines {
            let t = line.trim_start();
            let decl = t.strip_prefix("pub(crate) ").unwrap_or(t);
            if depth == 0 {
                if decl.starts_with("mod prefix {") {
                    depth = 1;
                    out.push(*lineno);
                }
                continue;
            }
            out.push(*lineno);
            depth += line.matches('{').count();
            depth -= line.matches('}').count();
        }
        assert_eq!(depth, 0, "`mod prefix` 块未闭合 ⇒ 守卫的扫描面不确定");
        out
    }

    /// 字面量是不是**前缀形态**（而不是失败串的内层正文）。
    ///
    /// 判据取字面量第一个 `{` 之前的部分（`format!("…{body}")` 的占位符不参与判断）：
    /// - 以**全角冒号**收尾 —— 前缀契约形态（30 条已登记前缀全部如此）；
    /// - 或它是某条已登记前缀的**子串** —— 抓 `concat!` 拆出来的前缀片段。
    ///
    /// 两条都不满足 ⇒ 内层正文（例如 `"车辆[{}]设置失败，可能是因为…"`，它是传给
    /// `fail_with` 的正文，不是前缀）。**正文豁免是必要的**：这类文本本身是协议响应内容，
    /// 由 `proto_smoke.py` 逐字断言，守卫若要求它搬进 `mod prefix` 就只能改协议文本。
    fn is_prefix_shaped(lit: &str, registered: &[&str]) -> bool {
        let head = lit.split('{').next().unwrap_or(lit);
        if head.is_empty() {
            return false;
        }
        head.ends_with('：') || registered.iter().any(|p| p.contains(head))
    }

    /// **统一源码守卫**：9 个族文件 + `protocol.rs` 的**生产段**里，含「失败」的字符串字面量
    /// 只允许出现在该族 `mod prefix` 的 `pub const <NAME>: &str = "<text>";` 声明行上，
    /// 且 `<text>` 已登记在该族 `PREFIXES` 的文本里；`protocol.rs` 的允许集为空。
    ///
    /// # 这条守卫补的是哪个洞
    ///
    /// `PREFIXES` 只列**已登记**的前缀，所以「新写一个前缀常量但不登记」在表级判据下完全
    /// 不可见（四轴审查 B1/C2 实测：新增常量 + 不登记，831 测试全绿、`^warning:` 仍是 0）。
    /// 本守卫反过来扫**字面量本身**、不看表，因此新写的失败串无论登不登记都会被抓到。
    /// 它同时是「`fail_with(前缀常量, 正文)` 是生产段唯一拼接形态」的唯一 owner —— 此前这条
    /// 不变量只写在 `signal_api` 里（10 个文件里 1 个有守卫），其余 9 个文件逐字内联
    /// `format!("获取路段信息失败：{body}")` 依然全绿（C5/D3）。
    ///
    /// # 判据（每条都各自可失败）
    ///
    /// 1. 生产段边界 = `#[cfg(test)]` + `mod tests` **行对**（不是字符串切分，见
    ///    [`production_lines`]）。
    /// 2. 跳过空行与 `//` 注释行（文档注释大量逐字引用失败串，不跳过全是假红）；注释**之后**
    ///    的代码若还有字面量，照常判定。
    /// 3. 字面量按逐字符扫提取，`concat!` 拆分同样被抓（见 [`string_literals`]）。
    /// 4. 合法归属 = 前缀表块内的 `pub const …: &str = "…";` 且文本已登记；其余「前缀形态」
    ///    字面量一律违规；内层正文豁免（见 [`is_prefix_shaped`]）。
    /// 5. 每个文件被扫的非空非注释行必须 `> 50` —— 跳过判据若被写成「跳过一切」，扫描面会
    ///    塌成 0 而守卫永远绿，那种守卫等于没有。
    ///
    /// # 已知盲区（有意保留，都配了断言）
    ///
    /// 逐字符扫描器假定生产段没有原始字符串与 `'"'` 字符字面量。两条假设各配一条 `assert!`：
    /// 以后真出现了会在本测试里报错（提示扩展扫描器），而不是被静默误判成「没有失败字面量」。
    #[test]
    fn no_production_failure_literal_outside_prefix_declarations() {
        let mut violations: Vec<String> = Vec::new();

        for (file, src, table) in PREFIX_SCAN_TARGETS {
            let lines = production_lines(file, src);

            let production: String =
                lines.iter().map(|(_, l)| *l).collect::<Vec<_>>().join("\n");
            assert!(
                !production.contains("r#\""),
                "{file} 的生产段出现原始字符串 `r#\"` ⇒ 字面量扫描器需要扩展后再启用本守卫"
            );
            assert!(
                !production.contains("'\"'"),
                "{file} 的生产段出现 `'\"'` 字符字面量 ⇒ 字面量扫描器需要扩展后再启用本守卫"
            );

            let table_lines = prefix_block_lines(&lines);
            let registered: Vec<&str> = table.iter().map(|(_, text)| *text).collect();
            // 没有 `mod prefix` 块 ⇒ 允许集为空 ⇒ 严格模式（不豁免内层正文）。
            let strict = table_lines.is_empty();

            let mut scanned = 0usize;
            for &(lineno, line) in &lines {
                let t = line.trim();
                if t.is_empty() || t.starts_with("//") {
                    continue;
                }
                scanned += 1;
                for lit in string_literals(line) {
                    if !lit.contains("失败") {
                        continue;
                    }
                    let on_declaration = table_lines.contains(&lineno)
                        && declared_prefix(line).map_or(false, |(_, text)| text == lit)
                        && registered.contains(&lit.as_str());
                    if on_declaration || (!strict && !is_prefix_shaped(&lit, &registered)) {
                        continue;
                    }
                    violations.push(format!("{file}:{lineno}: \"{lit}\""));
                }
            }
            assert!(
                scanned > 50,
                "{file} 真正被扫的生产段代码行只有 {scanned} 行 ⇒ 生产段边界或跳过判据写错了（防扫空）"
            );
        }

        assert!(
            violations.is_empty(),
            "生产段有 {} 处失败串字面量不在 `mod prefix` 的登记声明行上 ——\n\
             失败串必须以 `fail_with(前缀常量, 正文)` 拼接；新增前缀还要同时登记进该族 \
             `PREFIXES` 与协议层 `EXPECTED_PREFIXES`：{violations:#?}",
            violations.len()
        );
    }
}
