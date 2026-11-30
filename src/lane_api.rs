//! 车道族的协议层：6 条命令的**唯一入口**（M3 骨架票 T-302）。
//!
//! 与 `vehicle_api::dispatch` / `signal_api::dispatch` 同签名同语义：`None` = 这条命令
//! 不归本模块，交回 `server::dispatch` 的 `请求失败：未实现 <func>`。
//! 形状照抄 `src/signal_api.rs:24-35`。
//!
//! **本票只做路由骨架**：认领的 6 条命令一律落到 [`todo_stub`]，返回带票号的占位串。
//! 7 属性装配与 3 条写入的实现是 T-305 的活（`spec.md` §7 票间文件范围）。
//!
//! ## 与 `road_api` 的关系
//!
//! `CONSENSUS.md` §10 的措辞是「`road_api::dispatch` 为唯一钩子，内部转 `lane_api`」，
//! 但同节第 1 行同时给出「新模块 `src/lane_api.rs`（车道 6 条）与 `src/road_api.rs`
//! （路段 4 条）」，且 spec §7 把两个文件分给不同票。本票按「两个平级钩子」落地
//! （`server.rs` 追加两条 `or_else`，与 M2 靶子形态一致）：这样 T-304 改 `road_api.rs`、
//! T-305 改 `lane_api.rs` 互不触碰，也不会让 `road_api.rs` 成为转发层（Middle Man）。
//! 该取舍已记入证据文件的 concern 节。

use serde_json::Value;

use crate::sim::Simulator;

/// 本模块认领的车道族命令（`spec.md` §5.1）。
///
/// 抽成常量是为了让「认领集合」可被测试逐字断言，避免与 `match` 分支两处漂移。
const LANE_COMMANDS: [&str; 6] = [
    "getLaneIdList",
    "getSingleLaneInfo",
    "getAllLanesInfo",
    "setLaneSpeedLimit",
    "setLaneOpen",
    "setLaneVehicleTypeRestriction",
];

/// 未实现占位串的票号标记（T-305 接手这 6 条命令）。
const STUB_TICKET: &str = "T-305";

/// 车道族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
///
/// 参数名带下划线前缀是因为本票用不到它们（属性装配/写入在 T-305）：
/// 保留形参而非删掉，是为了让 T-305 只改函数体、不改签名与调用点。
pub fn dispatch(func: &str, _params: &Value, _sim: &mut Simulator) -> Option<String> {
    if LANE_COMMANDS.contains(&func) {
        Some(todo_stub(func))
    } else {
        None
    }
}

/// 占位实现：认领但尚未实现的命令。
///
/// 串形态 `请求失败：T-305 未实现 {func}` —— 与 `server::dispatch` 的既有兜底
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

    /// 验收 5（AC5，认领侧）：6 条车道命令全部 `Some(..)`，且**不是**
    /// `server::dispatch` 的既有兜底串 `请求失败：未实现 {func}`。
    ///
    /// 判别式用「不等于兜底串」而非「不含『未实现』子串」：占位串按票面 §2 必须带
    /// 「未实现」字样，两者对子串的要求互相矛盾（本票 concern，与 `road_api` 同一处置）。
    #[test]
    fn dispatch_claims_all_six_lane_commands() {
        let mut sim = empty_sim();
        for func in LANE_COMMANDS {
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
        assert_eq!(LANE_COMMANDS.len(), 6, "认领集合必须恰好 6 条");
    }

    /// 验收 5（AC5，交叉不认领侧）：路段族命令与未知命令一律 `None`。
    ///
    /// 四条路段命令逐条断言——「认领集合恰好 6 条」的可失败判据在这里：
    /// 若有人把 `getEdgeIdList` 也塞进本模块，这条立刻红。
    #[test]
    fn dispatch_does_not_claim_road_or_unknown_commands() {
        let mut sim = empty_sim();
        for func in [
            "getEdgeIdList",
            "getSingleEdgeInfo",
            "getMultipleEdgesInfo",
            "getAllEdgesInfo",
        ] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 属于 road_api");
        }
        for func in ["getAllVehiclesInfo", "getSimulationTime", "start", "不存在的命令", ""] {
            assert_eq!(dispatch(func, &json!({}), &mut sim), None, "{func} 不归本模块");
        }
    }
}
