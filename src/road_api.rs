//! 路段族的协议层：4 条命令的**唯一入口**（M3 骨架票 T-302）。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` 同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的 `请求失败：未实现 <func>`。
//! 形状照抄 `src/signal_api.rs:24-35`（M2 已立好的「协议模块唯一入口」惯例）。
//!
//! **本票只做路由骨架**：认领的 4 条命令一律落到 [`todo_stub`]，返回带票号的占位串。
//! 属性装配、Java List 文本、错误串全表是 T-304 的活（`spec.md` §7 票间文件范围）。
//!
//! ## 为什么现在就要接线
//!
//! `getEdgeIdList` / `getSingleEdgeInfo` 原先直接写在 `src/server.rs` 的分派表里，
//! 且 `getSingleEdgeInfo` 的旧口径与本批要复刻的原版口径**不符**（`preflight.md` §8.1）。
//! 与其在旧实现上打补丁，不如本票把两条命令**迁出**到本模块，让 T-304 在一个文件里
//! 重写全部 4 条 ⇒ 分派表不再被逐条命令触碰（`CONSENSUS.md` §10）。

use serde_json::Value;

use crate::sim::Simulator;

/// 本模块认领的路段族命令（`spec.md` §5.1 前两类）。
///
/// 抽成常量是为了让「认领集合」可被测试逐字断言，避免与 `match` 分支两处漂移。
const ROAD_COMMANDS: [&str; 4] = [
    "getEdgeIdList",
    "getSingleEdgeInfo",
    "getMultipleEdgesInfo",
    "getAllEdgesInfo",
];

/// 未实现占位串的票号标记（T-304 接手这 4 条命令）。
const STUB_TICKET: &str = "T-304";

/// 路段族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
///
/// 参数名带下划线前缀是因为本票用不到它们（实体装配在 T-304）：
/// 保留形参而非删掉，是为了让 T-304 只改函数体、不改签名与调用点。
pub fn dispatch(func: &str, _params: &Value, _sim: &mut Simulator) -> Option<String> {
    if ROAD_COMMANDS.contains(&func) {
        Some(todo_stub(func))
    } else {
        None
    }
}

/// 占位实现：认领但尚未实现的命令。
///
/// 串形态 `请求失败：T-304 未实现 {func}` —— 与 `server::dispatch` 的既有兜底
/// `请求失败：未实现 {func}` **不同**（多一段票号），于是「路由已通但未实现」与
/// 「根本没认领」在响应上可区分，测试据此断言。
fn todo_stub(func: &str) -> String {
    format!("请求失败：{STUB_TICKET} 未实现 {func}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use serde_json::json;

    fn empty_sim() -> Simulator {
        Simulator::new(Network::default(), 0.1)
    }

    /// 验收 5（AC5，认领侧）：4 条路段命令全部 `Some(..)`，且**不是**
    /// `server::dispatch` 的既有兜底串 `请求失败：未实现 {func}`。
    ///
    /// 判别式用「不等于兜底串」而不是「不含『未实现』子串」：占位串按票面 §2 的指定
    /// 形态必须带「未实现」字样，两者对子串的要求互相矛盾，故取**等于/不等于整串**
    /// 这个可同时满足的口径（本票 concern：票面 §2 与 §5 测试节的措辞冲突已按此消解）。
    #[test]
    fn dispatch_claims_all_four_road_commands() {
        let mut sim = empty_sim();
        for func in ROAD_COMMANDS {
            let resp = dispatch(func, &json!({}), &mut sim);
            let resp = resp.unwrap_or_else(|| panic!("{func} 必须被认领"));
            assert_ne!(
                resp,
                format!("请求失败：未实现 {func}"),
                "{func} 不得落到既有兜底串（那说明没被认领）"
            );
            assert!(resp.contains(STUB_TICKET), "{func} 的占位串须带票号：{resp:?}");
            assert!(resp.contains(func), "{func} 的占位串须带上命令名：{resp:?}");
        }
        assert_eq!(ROAD_COMMANDS.len(), 4, "认领集合必须恰好 4 条");
    }

    /// 验收 5（AC5，交叉不认领侧）：车道族命令与未知命令一律 `None`。
    ///
    /// 六个车道命令逐条断言——「认领集合恰好 4 条」的可失败判据在这里：
    /// 若有人把 `getLaneIdList` 也塞进本模块，这条立刻红。
    #[test]
    fn dispatch_does_not_claim_lane_or_unknown_commands() {
        let mut sim = empty_sim();
        for func in [
            "getLaneIdList",
            "getSingleLaneInfo",
            "getAllLanesInfo",
            "setLaneSpeedLimit",
            "setLaneOpen",
            "setLaneVehicleTypeRestriction",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 属于 lane_api");
        }
        for func in ["getAllVehiclesInfo", "getSimulationTime", "start", "不存在的命令", ""] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }
}
