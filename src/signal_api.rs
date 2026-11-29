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

use crate::signal::Intersection;
use crate::sim::Simulator;

/// 信号族命令的**唯一入口**。
///
/// 返回 `None` = 本模块不认这条命令，交回 `server::dispatch` 的既有分支
/// （最终落到 `请求失败：未实现 <func>`）。
pub fn dispatch(func: &str, params: &Value, sim: &mut Simulator) -> Option<String> {
    match func {
        "getTrafficLightIdList" => Some(get_traffic_light_id_list(sim)),
        "getSingleTrafficLightInfo" => Some(get_single_traffic_light_info(params, sim)),
        "getMultipleTrafficLightsInfo" => Some(get_multiple_traffic_lights_info(params, sim)),
        "getAllTrafficLightsInfo" => Some(get_all_traffic_lights_info(params, sim)),
        _ => None,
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
        let inter = s.signals.intersection(1).expect("交叉口 1");
        assert_eq!(inter.now_cycle_time, 40, "前提：此刻 nowCycleTime 恰等于 cycleTime");
        assert_eq!(inter.cycle_time, 40);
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
        for bad in [json!("a"), json!(null), json!(true), json!([]), json!({}), json!(1.5),
                    json!(4294967299i64)] {
            assert_eq!(
                dispatch("getMultipleTrafficLightsInfo",
                         &json!({"trafficLightIdList": [bad], "attributes": ["currentPhaseId"]}), &mut s),
                Some("获取信号灯信息失败：trafficLightIdList中包含非数字类型".to_string()),
                "bad={bad}（probe: err.multi_nonnum）"
            );
        }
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
}

/// `getMultipleTrafficLightsInfo`：一次查多个交叉口，`{id: {attrs}}`。
///
/// 三条反直觉语义（全部实测，`probe-signals.json`）：
/// 1. **不存在的 id 静默跳过**（部分成功）：请求 `[1,99]` 得 `{"1":{…}}`，不报错。
///    原版只往 stdout 打一行 `交叉口[…]不存在`；我们**不打 stdout**（避免污染服务日志），
///    行为面等价（共识 §3.1 #3）。
/// 2. `trafficLightIdList` 必须**是列表且元素全为数字**：
///    `trafficLightIdList不是列表类型` / `trafficLightIdList中包含非数字类型`。
/// 3. `attributes` 类错误由装配处抛出并**冒泡 ⇒ 整条命令失败**（不做「每个 id 各自成败」）。
///
/// 重复 id：后写覆盖（同 id 只出现一次），无实测，按「map 语义」实现。
fn get_multiple_traffic_lights_info(params: &Value, sim: &Simulator) -> String {
    let ids = match int_list(params, "trafficLightIdList", "trafficLightIdList") {
        Ok(v) => v,
        Err(e) => return format!("获取信号灯信息失败：{e}"),
    };
    let names = match light_attr_names(params) {
        Ok(n) => n,
        Err(e) => return format!("获取信号灯信息失败：{e}"),
    };
    let mut out = Map::new();
    for id in ids {
        let Some(inter) = sim.signals.intersection(id) else {
            continue; // 部分成功：静默跳过
        };
        if inter.phases.is_empty() {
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
        Err(e) => return format!("获取信号灯信息失败：{e}"),
    };
    let mut out = Map::new();
    for (id, inter) in sim.signals.intersections() {
        if inter.phases.is_empty() {
            continue;
        }
        out.insert(id.to_string(), Value::Object(light_attrs(inter, &names)));
    }
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 整数列表参数；`display` 是错误串里用的名字（原版变量名即 `trafficLightIdList`）。
///
/// 元素必须能转整数：`1` / `1.0` 都行；`"a"` / `null` / `true` / `[]` / `{}` /
/// 超 `i32` 范围 ⇒ 一律 `{display}中包含非数字类型`（**越界不静默截断**）。
fn int_list(params: &Value, key: &str, display: &str) -> Result<Vec<i32>, String> {
    let Some(arr) = params.get(key).and_then(|v| v.as_array()) else {
        return Err(format!("{display}不是列表类型"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let f = item.as_i64().map(|i| i as f64).or_else(|| item.as_f64());
        match f.filter(|x| x.is_finite() && x.fract() == 0.0 && x.abs() <= i32::MAX as f64) {
            Some(x) => out.push(x as i32),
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
    let Some(arr) = params.get("attributes").and_then(|v| v.as_array()) else {
        return Err("attributes不是列表类型".to_string());
    };
    let mut names = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(name) = item.as_str() else {
            return Err("attributes中包含非字符串类型".to_string());
        };
        if !LIGHT_ATTRS.contains(&name) {
            return Err(format!("未知交叉口交通信号灯参数请求: {name}"));
        }
        names.push(name.to_string());
    }
    Ok(names)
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
            "currentPhaseId" => json!(inter.now_phase),
            "isCyclePoint" => json!(i32::from(inter.now_cycle_time == inter.cycle_time)),
            "phases" => {
                let mut phases = Map::new();
                for (no, phase) in &inter.phases {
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
        Err(e) => return format!("请求失败：{e}"),
    };
    let Some(inter) = sim.signals.intersection(id) else {
        return format!("获取信号灯信息失败：交叉口{id}不存在");
    };
    // 校验顺序：交叉口存在性在前（原版先取 dto 再校验 attributes），故这里在拿到 inter 之后
    // 才解析 attributes —— 顺序若颠倒，`trafficLightId:99 + attributes:{}` 会回
    // `attributes不是列表类型` 而非 `交叉口99不存在`。
    let names = match light_attr_names(params) {
        Ok(n) => n,
        Err(e) => return format!("获取信号灯信息失败：{e}"),
    };
    if inter.phases.is_empty() {
        return format!("获取信号灯信息失败：交叉口{id}当前相位为空");
    }
    let out = light_attrs(inter, &names);
    serde_json::to_string(&Value::Object(out)).unwrap_or_else(|_| "{}".to_string())
}

/// 整数参数（原版 `Integer.parseInt(x.toString().replaceAll("\\.0*$", ""))`）。
///
/// `int` 与 `1.0` 都接受（原版吃掉 Gson 的 `.0` 尾巴）；缺键 / 非数字 / 非整数 /
/// 超 `i32` 范围 ⇒ `Err`。**越界一律按类型错误**：Rust 的 `as` 会静默截断
/// （`vehicle_api::int_param` 已为此加守卫，波末审核实测过 2³²+3 被截成 3 的 bug）。
fn int_param(params: &Value, key: &str) -> Result<i32, String> {
    let err = || format!("{key}不是数字类型");
    let Some(v) = params.get(key) else { return Err(err()) };
    if let Some(i) = v.as_i64() {
        return i32::try_from(i).map_err(|_| err());
    }
    if let Some(f) = v.as_f64() {
        if f.is_finite() && f.fract() == 0.0 && f.abs() <= i32::MAX as f64 {
            return Ok(f as i32);
        }
    }
    Err(err())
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

