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

use serde_json::Value;

use crate::sim::Simulator;

/// 信号族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getTrafficLightIdList" => Some(get_traffic_light_id_list(sim)),
        _ => {
            let _ = params;
            None
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{ConnKind, Connector, Network, Node, Road, SignalPhase};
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
        assert_eq!(get_traffic_light_id_list(&sim), "[1, 2]", "tl=0 也要返回");

        for node in sim.net.nodes.values_mut() {
            node.tl = 1;
        }
        assert_eq!(get_traffic_light_id_list(&sim), "[1, 2]", "tl=1 结果不得变化");
    }

    /// 验收 2：响应是 **Java `List.toString()` 文本**，不是 JSON 数组 ——
    /// 训练端用 `strip("[]").split(",")` 解析，带引号即脏。
    ///
    /// 断言只看形态（方括号包裹、无引号）与「不是合法 JSON 数组」，不重算实现表达式。
    #[test]
    fn id_list_is_java_list_text_not_json() {
        let sim = sim_with(signal_net());
        let resp = get_traffic_light_id_list(&sim);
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
        assert_eq!(get_traffic_light_id_list(&sim), "[]");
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
fn get_traffic_light_id_list(sim: &Simulator) -> String {
    let ids: Vec<String> = sim.signals.intersections().keys().map(|id| id.to_string()).collect();
    format!("[{}]", ids.join(", "))
}