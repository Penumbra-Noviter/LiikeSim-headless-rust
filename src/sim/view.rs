//! 视图快照投影（只读）：把内核状态投影成**与 UI 无关、可序列化**的 DTO。
//!
//! 目的：让 GUI（独立进程，`Penumbra-Noviter/LiikeSim-rust` 已取消「不做 GUI」的定位）
//! 不必自己重算几何、不必读内核私有字段，只需消费一层稳定的数据契约。调研依据与
//! 接口取舍见 `research/view-snapshot-interface-2026-12.md`（外部生态对标：CARLA
//! `WorldSnapshot`、SUMO TraCI 订阅式每步整帧）。
//!
//! # 为什么是 `sim` 的后代模块
//!
//! 投影要读的是「加载后不变的静态构型」，其中一部分只存在于内核私有字段里
//! （`signals` / `detector` / `obstacles` / `people` / `lanes`）。作为 `sim` 的**后代模块**
//! （与 `vsl` / `observer` / `protocol` 同构），本模块可直接读父模块私有字段，而**不必**
//! 把 `Simulator` 的字段扩成 `pub`（T-134D / TD-208 才刚把 25 个字段全部收私）。
//! 反过来说：本模块不得成为「再开一条直读字段的通道」——除本文件与 `sim` 本体，
//! 外部仍只能经 `Simulator` 的方法读状态。
//!
//! # 只读契约（**G1 结构性护栏**）
//!
//! 全部构建函数取 `&self`（或 `&Network`），**不调 RNG、不写任何状态、不触发 `step()`**。
//! 默认路径（`traj_diag` / `proto_smoke` / 语料）从不调用本模块 ⇒ 轨迹逐字节不变，
//! 由 `tools/gate.py --full` 的 `g1` 段做物理判据（不是「差不多」）。
//! 「抓帧不改变仿真」另有**行为证据**：`src/sim/view.rs` 的
//! `view_frame_is_read_only_against_a_parallel_simulator`（同 seed 双 `Simulator`，
//! 一方每步抓帧、一方不抓，100 步后逐字段全等）。
//!
//! # 两种消费姿势，同一份 DTO
//!
//! - **同进程**：直接读结构体（本模块的 DTO 全部 `pub` 字段，无访问器开销）。
//! - **跨进程 / Web**：`serde_json` 序列化同一份结构（`serde` / `serde_json` 已是现有依赖，
//!   本模块**零新增 Cargo 依赖**）。
//!
//! **不把 JSON 当内部唯一表示**：原型实测默认路网一帧紧凑 JSON 约 8.9 KB（53–59 辆车），
//! 10 Hz 约 89 KB/s —— 同进程消费没有理由付这份编解码开销。
//!
//! # 时钟由消费者驱动
//!
//! 本模块**不持有**帧计数器：`view_frame(&self, seq: u64)` 的 `seq` 由调用方自增。
//! 理由与 `CONSENSUS.md` 一致 —— 内核不该为「观察者节拍」新增状态（那会让 `reset()`
//! 多一个必须记得清理的字段，而 `reset()` 的历史教训正是「靠人肉登记清理项会漏」）。

use serde::{Deserialize, Serialize};

use crate::geom::{connector_curve, lane_centerline, lane_edge_polyline, LaneSide};
use crate::network::{ConnKind, Network};
#[cfg(test)]
use crate::network::VehicleType;

/// 视图 DTO 的 **schema 版本**。
///
/// 消费者拿到的每一份 `StaticView` / `FrameView` 都带这个数字。**不兼容的字段增删
/// 必须抬版本号**（消费者按它拒绝不认识的帧，而不是静默按旧语义解释新字段 ——
/// `deny_unknown_fields` 只在「新消费者读旧帧」方向有效，反向靠本字段）。
///
/// 语义：同一个数字 = 同一份字段集合与语义；数字变大 = 消费者必须升级。
pub const VIEW_SCHEMA_VERSION: u32 = 1;

/// 反序列化侧拒绝不认识的 schema 版本（挂在两个顶层 DTO 的 `schema_version` 上）。
///
/// 序列化契约要求「版本不符**或**出现未知字段 ⇒ 报错」。`deny_unknown_fields` 只兑现了
/// 后半条，前半条必须由本函数兑现：`deny_unknown_fields` 挡「多字段」、serde 的类型检查挡
/// 「少字段」，**两者都挡不住「字段集合不变但语义变了」**（例如 `pos` 的口径改了）——
/// 那种升级只能靠版本号，而版本号若不校验，消费者就会静默按旧语义解释新帧。
fn expect_view_schema_version<'de, D>(de: D) -> Result<u32, D::Error>
where
    D: serde::Deserializer<'de>,
{
    use serde::de::Error as _;
    let v = u32::deserialize(de)?;
    if v != VIEW_SCHEMA_VERSION {
        return Err(D::Error::custom(format!(
            "不支持的视图 schema 版本 {v}（本实现只认 {VIEW_SCHEMA_VERSION}）"
        )));
    }
    Ok(v)
}

// ---------------------------------------------------------------------------
// 路网骨架
// ---------------------------------------------------------------------------

/// 路网外包框（米，世界坐标）。
///
/// 取自**全部车道左右边界顶点**（并显式含中心线）的极值 —— 不是路段折线顶点：
/// 横向偏移可能把最外侧车道推到路段中心线之外，按折线算会裁掉最外侧车道的一部分。
/// 同理也**不能只收中心线**：3 车道 × 3.5 m 时中心线 `y ∈ {-3.5, 0, 3.5}` 而边界达
/// `±5.25`，只框中心线会让最外侧车道的**外边界**越框 1.75 m。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bounds {
    /// 最小 x。
    pub min_x: f64,
    /// 最小 y。
    pub min_y: f64,
    /// 最大 x。
    pub max_x: f64,
    /// 最大 y。
    pub max_y: f64,
}

/// 一条车道的静态几何与属性。
///
/// 三组折线的语义必须分清（画错了车会「贴边」或「穿墙」）：
/// - `centerline`：车道**中心**折线的顶点序列（`pointsMid` 口径，与内核
///   `connector_endpoint_len` 取端点的方式同源）；
/// - `left_edge` / `right_edge`：中心线沿各顶点法向偏移**半宽**得到的边界折线。
///
/// 顶点口径（不是按里程插值）是刻意的：`connector_endpoint_len` 取连接器端点用的就是
/// 顶点，投影若改用插值点，连接器与车道的接缝处会有亚毫米级错位。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneView {
    /// 车道号（1 = 最左，号增则右移）。
    pub no: i32,
    /// 车道宽（米）。
    pub width: f64,
    /// 车道自由流限速（m/s，XML `<lane speed>`；**不含**运行期覆盖值 ——
    /// 覆盖值在 `FrameView.lane_overlays`）。
    pub speed: f64,
    /// 是否加速车道（`acceleration="true"`；LC2013 会强制换出，也是 VSL 控制区的判据）。
    pub acceleration: bool,
    /// 所属信控节点编号（`0` = 无节点）。
    pub node_id: i32,
    /// 车道中心折线顶点序列。
    pub centerline: Vec<[f64; 2]>,
    /// 左边界折线顶点序列（车道号减小侧）。
    pub left_edge: Vec<[f64; 2]>,
    /// 右边界折线顶点序列（车道号增大侧）。
    pub right_edge: Vec<[f64; 2]>,
    /// 左侧实线禁换区间 `[start, end)`（米，沿车道里程）。
    pub solid_left: Vec<(f64, f64)>,
    /// 右侧实线禁换区间 `[start, end)`（米）。
    pub solid_right: Vec<(f64, f64)>,
}

/// 一条路段的静态视图。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoadView {
    /// 路段编号（XML `edge`）。
    pub edge: i32,
    /// 路线名（XML `<route name="...">`；缺属性 ⇒ 空串）。
    pub name: String,
    /// 路段几何长（米）。**注意**：这是几何折线长，不是 XML 的 `length` 属性
    /// （TD-38 起两者同口径，但取几何值仍是本实现的唯一来源）。
    pub length: f64,
    /// 路段总宽（米）。
    pub width: f64,
    /// 自由流速度（m/s，从车道 speed 取）。
    pub speed_limit: f64,
    /// 各车道，按 `no` 升序。
    pub lanes: Vec<LaneView>,
}

/// 一条连接器的静态视图。
///
/// `path` 的端点与内核**逐位一致**：`path[0] == lane_point_at(from, from.length)`、
/// `path[last] == lane_point_at(to, 0.0)`（`connector_curve` 与 `connector_endpoint_len`
/// 共用同一套端点算术）。消费者据此在连接器相位（车辆 `pos < 0`）插值时，
/// 接缝处不会跳变。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConnectorView {
    /// 上游路段编号。
    pub from_edge: i32,
    /// 上游车道号。
    pub from_lane: i32,
    /// 下游路段编号。
    pub to_edge: i32,
    /// 下游车道号。
    pub to_lane: i32,
    /// 所属信控节点编号（`0` = 无）。
    pub node_id: i32,
    /// 连接器限速（m/s）。
    pub speed: f64,
    /// 连接器长度（米；原版运行时现算，口径见 `geom::connector_endpoint_len`）。
    pub length: f64,
    /// 信号灯位号（XML `linkIndex`，1 基；`0` = 无灯位）。
    pub link_index: i32,
    /// 连接器类别：`"connection"`（交叉口内部，参与信号判定）或
    /// `"rdConnector"`（路段间衔接，**不参与**信号判定）。
    ///
    /// 用字符串而非枚举：DTO 要能被不依赖本 crate 的消费者反序列化。
    pub kind: String,
    /// 显示折线：`< 10°` 为两个端点（直线），其余为二次 Bezier 的 11 个采样点。
    pub path: Vec<[f64; 2]>,
    /// 二次 Bezier 控制点；`< 10°` 的直线连接器为 `None`。
    pub control: Option<[f64; 2]>,
}

/// 一个路网节点（交叉口）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NodeView {
    /// 节点编号。
    pub num: i32,
    /// 信号节点号（`0` = 非信控）。
    pub tl: i32,
    /// 节点类型（XML `nodeType` 原样）。
    pub node_type: String,
}

// ---------------------------------------------------------------------------
// 静态状态表（加载后不变）
// ---------------------------------------------------------------------------

/// 一个相位的静态构型（**不含**「当前是不是这个相位」——那是 `FrameView` 的事）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalPhaseView {
    /// 相位号。
    pub phase_no: i32,
    /// 相位名（XML `phaseName`）。
    pub phase_name: String,
    /// 逐字符灯色串（XML `phaseState`；字符位 = `link_index - 1`）。
    pub phase_state: String,
    /// 下一个相位号。
    pub next_phase: i32,
    /// 相位时长（秒）。
    pub duration: i32,
}

/// 一个信控节点的静态相位构型。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalNodeView {
    /// 节点编号。
    pub node_id: i32,
    /// 环总时长（秒）—— **取自路网 XML 的相位构型**，即 `reset()` 之后、任何运行期命令之前
    /// 内核 `Intersection::cycle_time()` 的值。
    ///
    /// 它与内核**不是恒等式**：`setSignalDuration`（协议层 `protocol_signal_apply_duration`）
    /// 会改写内核的 `cycle_time` / 相位 `duration`，而本结构是 `&Network` 上的纯函数产物，
    /// 看不到那次改写。需要「此刻」的相位时钟请看 [`FrameView::signals`] 的 `phase`。
    pub cycle_time: i32,
    /// 相位偏移（秒，XML `offset`；本实现只存不用于对齐）。
    pub offset: i32,
    /// 各相位，按 `phase_no` 升序。
    pub phases: Vec<SignalPhaseView>,
}

/// 主 RSU 的静态属性（训练只用一个 RSU，故不是列表）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RsuView {
    /// RSU 名（XML `rsuName`）。
    pub name: String,
    /// 覆盖半径（米）。
    pub radius: f64,
    /// 所在路段编号。
    pub road_no: i32,
    /// 是否启用。
    pub enabled: bool,
    /// 本路网**有没有 VSL 控制区**（判据 = 是否存在加速车道；
    /// 与内核 `Simulator::has_vsl_zone()` 同一判据 `vsl_zone_edges`）。
    pub has_vsl_zone: bool,
}

/// 一个车型的静态参数。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleTypeView {
    /// 车型 id。
    pub id: i32,
    /// 车型类名（`class_name`）。
    pub class_name: String,
    /// 最高速度（m/s）。
    pub max_speed: f64,
    /// 车长（米）。
    pub length: f64,
    /// 车宽（米）。
    pub width: f64,
}

/// 一个采集点（断面检测器）的静态定义。
///
/// **不含统计状态**（逐秒车数/均速）——那是运行期数据，且默认路网没有采集点。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapturePointView {
    /// 采集点编号（XML `dcNo`）。
    pub id: i32,
    /// 采集点名（XML `dcName`）。
    pub name: String,
    /// 所属路段编号。
    pub road_no: i32,
    /// 所属车道号。
    pub lane_no: i32,
    /// 纵向位置（米，沿车道里程）。
    pub location: f64,
}

/// 静态视图：路网骨架 + 「加载后不变」的状态表。
///
/// 消费者在**加载/重置后抓一次**即可长期缓存（`reset()` 不改变它，因为 `reset()` 走
/// `new_with_config` 重建同一个路网）。运行期会变的东西一律在 `FrameView`（T-139B）。
///
/// **「加载后不变」指路网 XML 不变**，不等于「内核状态永不改变」：`setSignalDuration` 这类
/// 运行期命令会改写内核的相位时长（见 [`SignalNodeView::cycle_time`] 的说明）。这类改动
/// **不**回写本结构 —— 它是 `&Network` 上的纯函数产物（[`StaticView::from_network`]），
/// 看不到内核。缓存本结构的消费者若要反映运行期信号改写，需自行重抓或改看 `FrameView`。
///
/// # 排序契约（结构性保证，不是「碰巧」）
///
/// 所有集合都按稳定键升序：`roads` 按 `edge`、`lanes` 按 `no`、`connectors` 按
/// `(from_edge, from_lane, to_edge, to_lane)`、`nodes` 按 `num`、`signals` 按 `node_id`、
/// 各节点的 `phases` 按 `phase_no`、`vehicle_types` 按 `id`、`capture_points` 按 `id`。
/// 底层 `HashMap` 的迭代序**不进**任何输出顺序 —— 消费者可以逐帧 diff 而不必先排序。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StaticView {
    /// schema 版本（= [`VIEW_SCHEMA_VERSION`]）；反序列化时不符即报错。
    #[serde(deserialize_with = "expect_view_schema_version")]
    pub schema_version: u32,
    /// 物理步长（秒）。
    pub dt: f64,
    /// 仿真结束时刻（秒，XML `endTime`）。
    pub end_time: f64,
    /// 路网外包框。
    pub bounds: Bounds,
    /// 各路段，按 `edge` 升序。
    pub roads: Vec<RoadView>,
    /// 各连接器，按 `(from_edge, from_lane, to_edge, to_lane)` 升序。
    pub connectors: Vec<ConnectorView>,
    /// 各节点，按 `num` 升序。
    pub nodes: Vec<NodeView>,
    /// 各信控节点，按 `node_id` 升序。**只列有相位的节点**（无相位 = 无灯，列出来只是噪声）。
    pub signals: Vec<SignalNodeView>,
    /// 主 RSU；路网没有 RSU 时为 `None`。
    pub rsu: Option<RsuView>,
    /// 各车型，按 `id` 升序去重。
    pub vehicle_types: Vec<VehicleTypeView>,
    /// 各采集点，按 `id` 升序。
    pub capture_points: Vec<CapturePointView>,
}

impl StaticView {
    /// 从路网构建静态视图（**纯函数**：只取 `&Network`，不碰任何运行期状态）。
    ///
    /// `dt` 由调用方传入而不是从 `Network` 推 —— 步长是**仿真配置**不是路网属性
    /// （`Simulator::dt()` 才是权威来源）。
    ///
    /// 相位环总长（`cycle_time`）由 [`crate::signal::IntersectionTable::build`] 现算：
    /// XML 没直接给环总长，而该建表函数是**公开的纯函数**、不打印也不改任何全局状态
    /// （它把降级原因收进自己的 `warnings` 字段，由协议层决定怎么报）。
    pub fn from_network(net: &Network, dt: f64) -> StaticView {
        StaticView {
            schema_version: VIEW_SCHEMA_VERSION,
            dt,
            end_time: net.end_time,
            bounds: bounds_of(net),
            roads: road_views(net),
            connectors: connector_views(net),
            nodes: node_views(net),
            signals: signal_views(net),
            rsu: rsu_view(net),
            vehicle_types: vehicle_type_views(net),
            capture_points: capture_point_views(net),
        }
    }
}

/// 把一个点并入外包框累加器（`None` ⇒ 用它初始化；非有限点直接忽略）。
///
/// 写成自由函数而不是闭包：闭包会长期可变借用累加器，后面 `acc.is_none()` 的只读
/// 判断就与之冲突（E0502）。
fn push_point(acc: &mut Option<Bounds>, x: f64, y: f64) {
    if !x.is_finite() || !y.is_finite() {
        return;
    }
    match acc.as_mut() {
        None => {
            *acc = Some(Bounds {
                min_x: x,
                min_y: y,
                max_x: x,
                max_y: y,
            })
        }
        Some(b) => {
            b.min_x = b.min_x.min(x);
            b.min_y = b.min_y.min(y);
            b.max_x = b.max_x.max(x);
            b.max_y = b.max_y.max(y);
        }
    }
}

/// 全部车道**边界**顶点的极值 —— 也就是整张路网的可视外接框。
///
/// **必须收 `left_edge` / `right_edge` 而不只是 `centerline`**：车道边界沿法向偏出半宽
/// （3 车道 × 3.5 m 时中心线 `y ∈ {-3.5, 0, 3.5}`、边界 `±5.25`），只框中心线会让最外侧
/// 车道的**外边界**越框 1.75 m —— 消费者拿本框定视口就会把那条边裁掉，正是本 DTO 要避免的失效。
///
/// 路网无车道（退化输入）时退化为路段折线顶点。
fn bounds_of(net: &Network) -> Bounds {
    let mut acc: Option<Bounds> = None;
    let mut edges: Vec<i32> = net.roads.keys().copied().collect();
    edges.sort_unstable();
    for edge in &edges {
        let Some(road) = net.roads.get(edge) else { continue };
        for lane in lane_numbers(road) {
            for side in [LaneSide::Left, LaneSide::Right] {
                for p in lane_edge_polyline(road, lane, side) {
                    push_point(&mut acc, p[0], p[1]);
                }
            }
            // 边界已含中心线的包络（`|offset| = 半宽`），但显式再收一遍中心线，
            // 保证「零车道宽」的退化路上（边界与中心线重合）也不依赖该推理。
            for p in lane_centerline(road, lane) {
                push_point(&mut acc, p[0], p[1]);
            }
        }
    }
    if acc.is_none() {
        // 退化：没有任何可用车道（无车道宽表 / 空折线）⇒ 退回路段折线顶点。
        for edge in &edges {
            let Some(road) = net.roads.get(edge) else { continue };
            for p in &road.points {
                push_point(&mut acc, p.0, p.1);
            }
        }
    }
    acc.unwrap_or(Bounds {
        min_x: 0.0,
        min_y: 0.0,
        max_x: 0.0,
        max_y: 0.0,
    })
}

/// 路段的车道号列表（升序）。`road.lanes` 已按 `no` 升序，但仍显式排序 ——
/// 排序契约不该依赖解析层的附带性质。
fn lane_numbers(road: &crate::network::Road) -> Vec<i32> {
    let mut nums: Vec<i32> = road.lanes.iter().map(|l| l.no).collect();
    nums.sort_unstable();
    nums
}

fn road_views(net: &Network) -> Vec<RoadView> {
    let mut edges: Vec<i32> = net.roads.keys().copied().collect();
    edges.sort_unstable();
    edges
        .into_iter()
        .filter_map(|edge| net.roads.get(&edge))
        .map(|road| RoadView {
            edge: road.edge,
            name: road.name.clone(),
            length: road.length,
            width: road.width,
            speed_limit: road.speed_limit,
            lanes: lane_numbers(road)
                .into_iter()
                .filter_map(|no| road.lanes.iter().find(|l| l.no == no))
                .map(|lane| LaneView {
                    no: lane.no,
                    width: lane.width,
                    speed: lane.speed,
                    acceleration: lane.acceleration,
                    node_id: lane.node_id,
                    centerline: lane_centerline(road, lane.no),
                    left_edge: lane_edge_polyline(road, lane.no, LaneSide::Left),
                    right_edge: lane_edge_polyline(road, lane.no, LaneSide::Right),
                    solid_left: lane.solid_left.clone(),
                    solid_right: lane.solid_right.clone(),
                })
                .collect(),
        })
        .collect()
}

fn connector_views(net: &Network) -> Vec<ConnectorView> {
    let mut conns: Vec<&crate::network::Connector> = net.connectors.iter().collect();
    conns.sort_by_key(|c| (c.from_edge, c.from_lane, c.to_edge, c.to_lane));
    conns
        .into_iter()
        .map(|c| {
            let (path, control) = connector_curve(net, c).unwrap_or_default();
            ConnectorView {
                from_edge: c.from_edge,
                from_lane: c.from_lane,
                to_edge: c.to_edge,
                to_lane: c.to_lane,
                node_id: c.node_id,
                speed: c.speed,
                length: c.length,
                link_index: c.link_index,
                kind: match c.kind {
                    ConnKind::Connection => "connection",
                    ConnKind::RdConnector => "rdConnector",
                }
                .to_string(),
                path,
                control,
            }
        })
        .collect()
}

fn node_views(net: &Network) -> Vec<NodeView> {
    let mut nums: Vec<i32> = net.nodes.keys().copied().collect();
    nums.sort_unstable();
    nums.into_iter()
        .filter_map(|num| net.nodes.get(&num))
        .map(|n| NodeView {
            num: n.num,
            tl: n.tl,
            node_type: n.node_type.clone(),
        })
        .collect()
}

fn signal_views(net: &Network) -> Vec<SignalNodeView> {
    let table = crate::signal::IntersectionTable::build(net);
    table
        .intersections()
        .iter()
        .filter(|(_, inter)| inter.has_phases())
        .map(|(node_id, inter)| SignalNodeView {
            node_id: *node_id,
            cycle_time: inter.cycle_time(),
            offset: inter.offset(),
            phases: inter
                .phases_in_order()
                .map(|p| SignalPhaseView {
                    phase_no: p.no,
                    phase_name: p.name.clone(),
                    phase_state: p.state.clone(),
                    next_phase: p.next,
                    duration: p.duration,
                })
                .collect(),
        })
        .collect()
}

fn rsu_view(net: &Network) -> Option<RsuView> {
    let rsu = net.rsu.as_ref()?;
    Some(RsuView {
        name: rsu.name.clone(),
        radius: rsu.radius,
        road_no: rsu.road_no,
        enabled: rsu.enabled,
        has_vsl_zone: !crate::sim::vsl::vsl_zone_edges(net).is_empty(),
    })
}

fn vehicle_type_views(net: &Network) -> Vec<VehicleTypeView> {
    let mut out: Vec<VehicleTypeView> = Vec::new();
    for input in &net.car_inputs {
        for t in &input.vehicle_types {
            if out.iter().any(|v| v.id == t.id) {
                continue;
            }
            out.push(VehicleTypeView {
                id: t.id,
                class_name: t.class_name.clone(),
                max_speed: t.max_speed,
                length: t.length,
                width: t.width,
            });
        }
    }
    out.sort_by_key(|v| v.id);
    out
}

fn capture_point_views(net: &Network) -> Vec<CapturePointView> {
    let mut points: Vec<&crate::network::CapturePointSpec> = net.capture_points.iter().collect();
    points.sort_by_key(|p| p.dc_no);
    points
        .into_iter()
        .map(|p| CapturePointView {
            id: p.dc_no,
            name: p.dc_name.clone(),
            road_no: p.road_no,
            lane_no: p.lane_no,
            location: p.location,
        })
        .collect()
}

impl super::Simulator {
    /// 静态视图（`&self`）：路网骨架 + 静态状态表。
    ///
    /// 每次调用都重新构建（纯函数、无缓存）：默认路网 5 路段 × 3 车道量级，实测耗时可忽略；
    /// 加缓存的代价是「`reset()` 必须记得失效」这一类会漏的登记项，不值得。
    /// 需要长期缓存的消费者在**自己那边**缓存。
    pub fn view_static(&self) -> StaticView {
        StaticView::from_network(&self.net, self.dt)
    }
}

// ---------------------------------------------------------------------------
// 每步一帧
// ---------------------------------------------------------------------------

/// 一辆车在一帧里的状态。
///
/// `x` / `y` / `heading` 与内核观察者 seam（`sim::observer::VehicleSample`）**同一实现**：
/// 投影不再重算几何，避免「画出来的位置 ≠ 车所在的位置」。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleFrame {
    /// 车辆 id（`vehicles` 表的键，字典序升序排列）。
    pub id: String,
    /// 车辆中心 x（世界坐标，米）。
    pub x: f64,
    /// 车辆中心 y（世界坐标，米）。
    pub y: f64,
    /// 车头方向角（弧度，`atan2(Δy, Δx)` 口径）。
    pub heading: f64,
    /// 当前速度（m/s）。
    pub speed: f64,
    /// 当前加速度（m/s²）。
    pub accel: f64,
    /// 车长（米）。
    pub length: f64,
    /// 车宽（米）。
    pub width: f64,
    /// 车型 id。
    pub type_id: i32,
    /// 当前所在路段编号。
    pub edge: i32,
    /// 当前所在车道号。
    pub lane: i32,
    /// 车道里程（米）。**`pos < 0` 表示车在连接器上**（`pos = progress - conn.length`），
    /// 此时 `edge` 是**下游**路段、坐标沿连接器插值 ⇒ 消费者画图时要走 `connector.path`。
    pub pos: f64,
    /// 是否在连接器上（等价于 `pos < 0.0`，为消费者省一次比较；两者永远同值）。
    pub on_connector: bool,
}

/// 本步的进出场事件（**本步增量**，不是累计）。
///
/// 取自内核既有的 `departed_tick` / `arrived_tick` 两张本步增量表 —— 投影不自己算
/// 「相邻两帧 id 集合差分」：那需要跨帧状态，而内核已经维护了权威增量。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameEvents {
    /// 本步驶入路网的车辆 id（投放顺序）。
    pub departed: Vec<String>,
    /// 本步驶出路网的车辆 id（到达顺序）。
    pub arrived: Vec<String>,
}

/// 一个灯位的当前灯色。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkLightView {
    /// 灯位号（XML `linkIndex`，1 基）。
    pub link_index: i32,
    /// 灯色：`"red"` / `"yellow"` / `"green"`。
    ///
    /// 用字符串而非本 crate 的 `Light` 枚举：DTO 要能被不依赖本 crate 的消费者反序列化。
    pub light: String,
}

/// 一个信控节点的**当前**灯色（静态构型在 `StaticView.signals`）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignalStateView {
    /// 节点编号。
    pub node_id: i32,
    /// 当前相位号（`0` = 无相位）。
    pub phase: i32,
    /// 各灯位当前灯色，按 `link_index` 升序。
    pub lights: Vec<LinkLightView>,
}

/// 一条车道的运行期覆盖层（**只输出被写过的项**）。
///
/// 三个字段都是 `Option`：`None` = 该字段从没被写过（用 XML 默认值），
/// `Some(v)` = 被命令层写成 `v`。**不要把 `None` 填成默认值** —— 那会让消费者
/// 分不清「用户显式设成默认值」与「没设过」。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneOverlayView {
    /// 路段编号。
    pub edge: i32,
    /// 车道号。
    pub lane: i32,
    /// 限速覆盖值（m/s）。
    pub speed_limit: Option<f64>,
    /// 开闭覆盖值。
    pub open: Option<bool>,
    /// 限行车型 id 覆盖值。
    pub banned_types: Option<Vec<i32>>,
}

/// RSU / VSL 的运行期状态（静态属性在 `StaticView.rsu`）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RsuStateView {
    /// 是否已提交目标限速（`0 km/h` 也是合法目标）。
    pub has_target: bool,
    /// 目标限速（km/h）。
    pub target_kmh: f64,
    /// 是否已至少广播过一次。
    pub has_broadcast: bool,
    /// 上次广播的限速值（km/h）。
    pub last_broadcast_kmh: f64,
    /// 上次广播的仿真时刻（秒）。
    pub last_broadcast_time: f64,
}

/// 一个障碍物（落石）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObstacleView {
    /// 障碍物 id。
    pub id: String,
    /// 障碍物类型（`obstacle_type`）。
    pub obstacle_type: String,
    /// 中心坐标 `[x, y]`。
    pub center: [f64; 2],
    /// 轮廓顶点序列。
    pub points: Vec<[f64; 2]>,
}

/// 一个行人（socket 外部注入）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PersonView {
    /// 行人 id。
    pub id: i32,
    /// 位置 x。
    pub x: f64,
    /// 位置 y。
    pub y: f64,
    /// 速度幅值（m/s）。
    pub speed: f64,
    /// 速度 x 分量。
    pub vx: f64,
    /// 速度 y 分量。
    pub vy: f64,
}

/// 一个采集点的静态身份（逐秒统计不进本帧：见模块文档「刻意不做」）。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DetectorView {
    /// 采集点编号。
    pub id: i32,
    /// 所属路段编号。
    pub road_no: i32,
    /// 所属车道号。
    pub lane_no: i32,
}

/// 帧视图：每步一帧的**全部运行期状态**。
///
/// # 全部动态段每帧填充，不设开关
///
/// 默认路网（`highM`）下 `lane_overlays` / `obstacles` / `people` / `detectors` 恒空、
/// `signals` 两个节点 ⇒ 成本可忽略。**加开关的代价是默认路径出现两套语义**
/// （「字段为空」到底表示「没有」还是「没采集」），而 `Option`/空 `Vec` 的二义性
/// 正是本项目历史上吃过亏的那类歧义（见 `AGENTS.md` §3.1 的开关纪律）。
///
/// # 排序契约
///
/// `vehicles` 按 `id` 字典序、`signals` 按 `node_id`、各节点 `lights` 按 `link_index`、
/// `lane_overlays` 按 `(edge, lane)`、`obstacles` / `people` / `detectors` 按 `id`
/// —— 全部升序。消费者可以逐帧逐元素 diff。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrameView {
    /// schema 版本（= [`VIEW_SCHEMA_VERSION`]）；反序列化时不符即报错。
    #[serde(deserialize_with = "expect_view_schema_version")]
    pub schema_version: u32,
    /// 调用方自增的帧序号（本模块不持有计数器）。
    pub seq: u64,
    /// 仿真时刻（秒）= `Simulator::current_time()`（`time + timeStep` 口径）。
    pub sim_time: f64,
    /// 在网车辆，按 `id` 字典序升序。
    pub vehicles: Vec<VehicleFrame>,
    /// 本步进出场事件。
    pub events: FrameEvents,
    /// 各信控节点当前灯色，按 `node_id` 升序。
    ///
    /// **与 [`StaticView::signals`] 的节点集不同**：这里列**全部**信控节点
    /// （`IntersectionTable::build` 对每个 `num > 0` 的节点都插一条，哪怕它没有任何
    /// `<signalPhases>`），而静态侧只列有相位的节点。两者按 `node_id` 关联时，帧侧可能
    /// 多出静态侧没有的节点 —— 这些节点的 `phase` 为 `0`、`lights` 为空，语义就是
    /// 「这个节点没有相位环」（见 [`SignalStateView::phase`]）。
    ///
    /// 不在这里过滤空相位，是因为「无相位」本身是运行期可观测状态，而过滤会让两层的
    /// 节点数在路网换入换出时悄悄变化。
    pub signals: Vec<SignalStateView>,
    /// 车道运行期覆盖层（只含被写过的项），按 `(edge, lane)` 升序。
    pub lane_overlays: Vec<LaneOverlayView>,
    /// RSU / VSL 运行期状态；路网无 RSU 时为 `None`。
    pub rsu: Option<RsuStateView>,
    /// 障碍物，按 `id` 升序。
    pub obstacles: Vec<ObstacleView>,
    /// 行人，按 `id` 升序。
    pub people: Vec<PersonView>,
    /// 采集点身份，按 `id` 升序。
    pub detectors: Vec<DetectorView>,
}

impl super::Simulator {
    /// 帧视图（`&self`）：每步一帧的完整运行期状态。
    ///
    /// `seq` 由调用方自增（内核不持有观察者节拍）。**只读**：不调 RNG、不写状态。
    ///
    /// 车辆走 [`Self::vehicle_samples`]（公开、按 id 字典序排序的观察者 seam），
    /// 不直读 `self.vehicles`：`traj_diag` 等既有观察者用的是同一条 seam，
    /// 投影若另开一份排序/几何实现，两边的「同一帧」就会悄悄分叉。
    pub fn view_frame(&self, seq: u64) -> FrameView {
        FrameView {
            schema_version: VIEW_SCHEMA_VERSION,
            seq,
            sim_time: self.current_time(),
            vehicles: self
                .vehicle_samples()
                .into_iter()
                .map(|s| {
                    let (x, y) = s.x_y();
                    let v = s.vehicle;
                    VehicleFrame {
                        id: s.id.to_string(),
                        x,
                        y,
                        heading: s.heading_radian(),
                        speed: v.speed,
                        accel: v.accel,
                        length: v.params.length,
                        width: v.params.width,
                        type_id: v.params.type_id,
                        edge: v.edge,
                        lane: v.lane,
                        pos: v.pos,
                        on_connector: v.pos < 0.0,
                    }
                })
                .collect(),
            events: FrameEvents {
                departed: self.departed_tick.clone(),
                arrived: self.arrived_tick.clone(),
            },
            signals: self.signal_state_views(),
            lane_overlays: self
                .lanes
                .iter()
                .map(|((edge, lane), st)| LaneOverlayView {
                    edge: *edge,
                    lane: *lane,
                    speed_limit: st.speed_limit,
                    open: st.open,
                    banned_types: st.banned_types.clone(),
                })
                .collect(),
            rsu: self.rsu_state_view(),
            obstacles: self
                .obstacles
                .iter()
                .map(|o| ObstacleView {
                    id: o.id().to_string(),
                    obstacle_type: o.obstacle_type().to_string(),
                    center: o.center(),
                    points: o.points().to_vec(),
                })
                .collect(),
            people: self.person_views(),
            detectors: self
                .detector
                .id_list()
                .into_iter()
                .filter_map(|id| {
                    self.detector.point(id).map(|p| DetectorView {
                        id,
                        road_no: p.road_no(),
                        lane_no: p.lane_no(),
                    })
                })
                .collect(),
        }
    }

    /// 各信控节点的当前灯色（节点按 `node_id` 升序、灯位按 `link_index` 升序）。
    fn signal_state_views(&self) -> Vec<SignalStateView> {
        self.signals
            .intersections()
            .iter()
            .map(|(node_id, inter)| SignalStateView {
                node_id: *node_id,
                phase: inter.now_phase(),
                lights: inter
                    .now_lights()
                    .map(|(link_index, light)| LinkLightView {
                        link_index,
                        light: match light {
                            crate::signal::Light::Red => "red",
                            crate::signal::Light::Yellow => "yellow",
                            crate::signal::Light::Green => "green",
                        }
                        .to_string(),
                    })
                    .collect(),
            })
            .collect()
    }

    /// RSU / VSL 运行期状态；无 RSU ⇒ `None`。
    fn rsu_state_view(&self) -> Option<RsuStateView> {
        self.net.rsu.as_ref()?;
        let s = self.rsu_status();
        Some(RsuStateView {
            has_target: s.has_target,
            target_kmh: s.target_kmh,
            has_broadcast: s.has_broadcast,
            last_broadcast_kmh: s.last_broadcast_kmh,
            last_broadcast_time: s.last_broadcast_time,
        })
    }

    /// 行人视图（按 `id` 升序；重复 id 只取首个，与 `PeopleTable::get` 同口径）。
    fn person_views(&self) -> Vec<PersonView> {
        let mut ids = self.people.ids();
        ids.sort_unstable();
        ids.dedup();
        ids.into_iter()
            .filter_map(|id| self.people.get(id))
            .map(|p| PersonView {
                id: p.id,
                x: p.x,
                y: p.y,
                speed: p.speed,
                vx: p.vx,
                vy: p.vy,
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------
// 测试
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::test_support::*;
    use crate::sim::Simulator;

    /// 车道半宽（与 `geom::lane_half_width` 同一索引口径，测试侧独立重算 ——
    /// 直接用私有函数会让本断言变成「拿被测代码证明被测代码」）。
    fn half_width(road: &crate::network::Road, lane: i32) -> f64 {
        if road.lane_widths.is_empty() {
            return 0.0;
        }
        let idx = road.lane_numbers.iter().position(|&l| l == lane).unwrap_or(0);
        road.lane_widths[idx.min(road.lane_widths.len() - 1)] / 2.0
    }

    #[test]
    fn static_view_carries_the_schema_version_and_is_deterministic() {
        let net = highm_topology_net(true);
        let a = StaticView::from_network(&net, 0.1);
        let b = StaticView::from_network(&net, 0.1);
        assert_eq!(a.schema_version, VIEW_SCHEMA_VERSION);
        assert_eq!(a.dt, 0.1, "dt 由调用方传入，原样带出");
        assert_eq!(a, b, "同一路网两次构建必须逐字段相等（HashMap 迭代序不得泄漏）");
    }

    #[test]
    fn roads_lanes_connectors_nodes_are_sorted_by_their_contract_keys() {
        let net = highm_topology_net(true);
        let v = StaticView::from_network(&net, 0.1);
        let edges: Vec<i32> = v.roads.iter().map(|r| r.edge).collect();
        assert_eq!(edges, vec![1, 2, 3, 4, 5], "roads 按 edge 升序");
        for road in &v.roads {
            let nos: Vec<i32> = road.lanes.iter().map(|l| l.no).collect();
            let mut sorted = nos.clone();
            sorted.sort_unstable();
            assert_eq!(nos, sorted, "lanes 按 no 升序（edge {}）", road.edge);
        }
        let keys: Vec<(i32, i32, i32, i32)> = v
            .connectors
            .iter()
            .map(|c| (c.from_edge, c.from_lane, c.to_edge, c.to_lane))
            .collect();
        let mut sorted = keys.clone();
        sorted.sort_unstable();
        assert_eq!(keys, sorted, "connectors 按 (from_edge, from_lane, to_edge, to_lane) 升序");
        let nums: Vec<i32> = v.nodes.iter().map(|n| n.num).collect();
        assert_eq!(nums, vec![1, 2], "nodes 按 num 升序");
        assert_eq!(v.connectors.len(), 9, "highM 构型是 9 条连接器");
    }

    /// 弯曲连接器路网：上游沿 +x、下游沿 +y，末段与首段夹角 90° ⇒ `control` 必为 `Some`。
    ///
    /// **下游起点必须故意偏移**（`y = 50`）：`connector_endpoints` 里 `seg_normal(a, b)?` 对
    /// 零长弦返回 `None`，于是整条连接器退化为「无折线」——两条路首尾相接（`a == b`）时
    /// 根本走不到 Bezier 分支。既有全部夹具都是共线路（夹角 0°），本函数是**唯一**让
    /// `connector_curve` 的 `Some(ctrl)` 分支被执行到的入口。
    fn bent_connector_net() -> Network {
        let mut net = Network::default();
        let mut up = straight_road_t102(1, 300.0, 1);
        up.points = vec![(0.0, 0.0), (300.0, 0.0)];
        let mut down = straight_road_t102(2, 300.0, 1);
        down.points = vec![(300.0, 50.0), (300.0, 350.0)];
        net.roads.insert(1, up);
        net.roads.insert(2, down);
        net.edge_order = vec![1, 2];
        net.connectors.push(crate::network::Connector {
            from_edge: 1,
            from_lane: 1,
            to_edge: 2,
            to_lane: 1,
            node_id: 1,
            speed: 20.0,
            length: 50.0,
            link_index: 0,
            kind: ConnKind::Connection,
        });
        net
    }

    /// 曲面连接器必须真的被采成 11 点 Bezier 折线 —— 覆盖 `connector_curve` 的 `Some(ctrl)` 分支。
    ///
    /// 这条测试存在的理由：`bezier_point_at` 曾被改坏（两坐标各 `+1.0`）而全部测试仍绿，
    /// 因为夹具路网全共线、夹角恒 0° ⇒ `control` 恒 `None` ⇒ 取点公式从未被执行。
    #[test]
    fn curved_connector_is_sampled_as_an_eleven_point_bezier() {
        let net = bent_connector_net();
        let v = StaticView::from_network(&net, 0.1);
        assert_eq!(v.connectors.len(), 1);
        let c = &v.connectors[0];

        let ctrl = c.control.expect("90° 夹角必须给控制点（不是直线连接器）");
        assert!(ctrl[0].is_finite() && ctrl[1].is_finite(), "控制点有限");
        assert_eq!(c.path.len(), 11, "Bezier 连接器采 11 个点（含两端点）");

        let from = net.roads.get(&c.from_edge).expect("上游路段存在");
        let to = net.roads.get(&c.to_edge).expect("下游路段存在");
        let a = crate::geom::lane_point_at(from, c.from_lane, from.length).expect("上游末端点可算");
        let b = crate::geom::lane_point_at(to, c.to_lane, 0.0).expect("下游起点可算");
        let first = c.path.first().expect("折线非空");
        let last = c.path.last().expect("折线非空");
        assert!(
            (first[0] - a.0).abs() < 1e-9 && (first[1] - a.1).abs() < 1e-9,
            "Bezier 首点必须精确落在 t=0（与内核取的上游末端点逐位一致）：{first:?} vs {a:?}"
        );
        assert!(
            (last[0] - b.0).abs() < 1e-9 && (last[1] - b.1).abs() < 1e-9,
            "Bezier 末点必须精确落在 t=1（与内核取的下游起点逐位一致）：{last:?} vs {b:?}"
        );
        // 中段必须真的被曲线「拉偏」：直线连接器的中点会落在弦上，Bezier 不会。
        let mid = &c.path[5];
        let chord_mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let off = ((mid[0] - chord_mid.0).powi(2) + (mid[1] - chord_mid.1).powi(2)).sqrt();
        assert!(
            off > 1.0,
            "第 5 点必须偏离弦中点（否则说明取点公式退化成线性插值）：偏移 {off} m"
        );
    }

    #[test]
    fn connector_path_endpoints_match_the_kernel_lane_points() {
        let net = highm_topology_net(true);
        let v = StaticView::from_network(&net, 0.1);
        for c in &v.connectors {
            let from = net.roads.get(&c.from_edge).expect("上游路段存在");
            let to = net.roads.get(&c.to_edge).expect("下游路段存在");
            let a = crate::geom::lane_point_at(from, c.from_lane, from.length)
                .expect("上游末端点可算");
            let b = crate::geom::lane_point_at(to, c.to_lane, 0.0).expect("下游起点可算");
            let first = c.path.first().expect("折线非空");
            let last = c.path.last().expect("折线非空");
            assert!(
                (first[0] - a.0).abs() < 1e-9 && (first[1] - a.1).abs() < 1e-9,
                "首点必须与内核取的上游末端点逐位一致：{:?} vs {:?}",
                first,
                a
            );
            assert!(
                (last[0] - b.0).abs() < 1e-9 && (last[1] - b.1).abs() < 1e-9,
                "末点必须与内核取的下游起点逐位一致：{:?} vs {:?}",
                last,
                b
            );
            // 直线连接器 = 两点且无控制点；Bezier = 11 点且有控制点。
            match c.control {
                None => assert_eq!(c.path.len(), 2, "直线连接器只有两个端点"),
                Some(_) => assert_eq!(c.path.len(), 11, "Bezier 连接器采 11 个点（含两端点）"),
            }
        }
    }

    #[test]
    fn lane_edges_are_half_width_from_the_centerline() {
        let net = highm_topology_net(true);
        let v = StaticView::from_network(&net, 0.1);
        for road_view in &v.roads {
            let road = net.roads.get(&road_view.edge).expect("路段存在");
            for lane in &road_view.lanes {
                let half = half_width(road, lane.no);
                assert!(!lane.centerline.is_empty(), "中心线非空");
                assert_eq!(lane.centerline.len(), road.points.len(), "中心线顶点数与路段折线同长");
                assert_eq!(lane.left_edge.len(), lane.centerline.len(), "左边界顶点数一致");
                assert_eq!(lane.right_edge.len(), lane.centerline.len(), "右边界顶点数一致");
                for ((c, l), r) in lane
                    .centerline
                    .iter()
                    .zip(lane.left_edge.iter())
                    .zip(lane.right_edge.iter())
                {
                    let dl = ((l[0] - c[0]).powi(2) + (l[1] - c[1]).powi(2)).sqrt();
                    let dr = ((r[0] - c[0]).powi(2) + (r[1] - c[1]).powi(2)).sqrt();
                    assert!(
                        (dl - half).abs() < 1e-9,
                        "左边界到中心线的距离必须等于半宽：{dl} vs {half}"
                    );
                    assert!(
                        (dr - half).abs() < 1e-9,
                        "右边界到中心线的距离必须等于半宽：{dr} vs {half}"
                    );
                    // 左右对称：中点必须落回中心线。
                    //
                    // **必须取 `.abs()`**：少了它，判据是「中点 ≤ 中心线」单侧不等式，
                    // 两侧边界一起偏到负向仍然通过 —— 变异 `LaneSide::Right` 的 sign
                    // `1.0 → -1.0`（左右边界叠到同一侧）实测过：不带 `.abs()` 时 28/28 全绿。
                    assert!(
                        ((l[0] + r[0]) / 2.0 - c[0]).abs() < 1e-9,
                        "左右边界关于中心线对称（x）：中点 {} vs 中心线 {}",
                        (l[0] + r[0]) / 2.0,
                        c[0]
                    );
                    assert!(
                        ((l[1] + r[1]) / 2.0 - c[1]).abs() < 1e-9,
                        "左右边界关于中心线对称（y）：中点 {} vs 中心线 {}",
                        (l[1] + r[1]) / 2.0,
                        c[1]
                    );
                }
            }
        }
    }

    #[test]
    fn bounds_cover_every_centerline_point() {
        let net = highm_topology_net(true);
        let v = StaticView::from_network(&net, 0.1);
        let b = &v.bounds;
        assert!(b.min_x <= b.max_x && b.min_y <= b.max_y, "极值不自相矛盾");
        for road in &v.roads {
            for lane in &road.lanes {
                for p in &lane.centerline {
                    assert!(
                        p[0] >= b.min_x && p[0] <= b.max_x && p[1] >= b.min_y && p[1] <= b.max_y,
                        "中心线点 {p:?} 越出外包框 {b:?}"
                    );
                }
            }
        }
        assert!(b.max_x - b.min_x > 0.0, "非退化路网的外包框有正宽度");
    }

    #[test]
    fn signals_match_the_kernel_intersection_table() {
        let net = highm_topology_net(true);
        let v = StaticView::from_network(&net, 0.1);
        let table = crate::signal::IntersectionTable::build(&net);
        assert_eq!(v.signals.len(), 2, "highM 有两个信控节点");
        for s in &v.signals {
            let inter = table.intersection(s.node_id).expect("节点在表里");
            assert_eq!(s.cycle_time, inter.cycle_time(), "环总长与内核同值");
            assert_eq!(s.offset, inter.offset(), "偏移与内核同值");
            assert_eq!(s.phases.len(), inter.phases_in_order().count(), "相位条数与内核一致");
            for p in &s.phases {
                let kp = inter.phase(p.phase_no).expect("相位号在表里");
                assert_eq!(p.phase_name, kp.name);
                assert_eq!(p.phase_state, kp.state);
                assert_eq!(p.next_phase, kp.next);
                assert_eq!(p.duration, kp.duration);
            }
            // 相位号升序。
            let nos: Vec<i32> = s.phases.iter().map(|p| p.phase_no).collect();
            let mut sorted = nos.clone();
            sorted.sort_unstable();
            assert_eq!(nos, sorted, "phases 按 phase_no 升序");
        }
    }

    #[test]
    fn rsu_view_has_vsl_zone_matches_the_kernel_predicate() {
        let net = highm_topology_net(true);
        let sim = Simulator::new(net.clone(), 0.1);
        let v = StaticView::from_network(&net, 0.1);
        match (&v.rsu, net.rsu.as_ref()) {
            (Some(view), Some(rsu)) => {
                assert_eq!(view.name, rsu.name);
                assert_eq!(view.radius, rsu.radius);
                assert_eq!(view.enabled, rsu.enabled);
                assert_eq!(
                    view.has_vsl_zone,
                    sim.has_vsl_zone(),
                    "has_vsl_zone 必须与内核判据同值"
                );
            }
            (None, None) => {}
            _ => panic!("投影与路网的 RSU 存在性必须一致"),
        }
    }

    #[test]
    fn vehicle_types_are_deduplicated_and_sorted() {
        // **夹具必须带 ≥2 个车型且含重复 id**：`net_with_points` 只注入 1 个
        // `VehicleType::default()`，在长度 1 的 `Vec` 上 `dedup()` / `sort()` 都是空转，
        // 断言恒真 —— 把去重分支改成 `if false && …` 实测过：仍然全绿。
        let mut net = net_with_points(300.0, 2, &[]);
        let first = VehicleType::default(); // id = 3
        let mut bigger = VehicleType::default();
        bigger.id = 7;
        bigger.class_name = "大货车".to_string();
        bigger.max_speed = 22.22;
        bigger.length = 12.0;
        // 与 id = 3 重复，但字段不同：去重必须「首个胜出」，不能取到这一份。
        let mut duplicate = VehicleType::default();
        duplicate.max_speed = 11.11;
        duplicate.length = 99.0;
        net.car_inputs[0].vehicle_types = vec![bigger, first, duplicate];

        let v = StaticView::from_network(&net, 0.1);
        let ids: Vec<i32> = v.vehicle_types.iter().map(|t| t.id).collect();
        assert_eq!(ids, vec![3, 7], "车型 id 去重后按升序");

        let three = v.vehicle_types.iter().find(|t| t.id == 3).expect("3 号在表里");
        assert_eq!(
            three.max_speed, 33.33,
            "重复 id 必须首个胜出（不是后出现的那份）"
        );
        assert_eq!(three.class_name, "家用小轿车");
        let seven = v.vehicle_types.iter().find(|t| t.id == 7).expect("7 号在表里");
        assert_eq!(seven.class_name, "大货车");
        assert_eq!(seven.length, 12.0);
    }

    #[test]
    fn capture_points_are_sorted_and_empty_on_a_net_without_them() {
        let plain = net_with_points(300.0, 2, &[]);
        assert!(
            StaticView::from_network(&plain, 0.1).capture_points.is_empty(),
            "无采集点的路网 ⇒ 空表"
        );
        let with_points = net_with_points(300.0, 2, &[(30, 1, 1, 100.0), (10, 1, 2, 50.0)]);
        let v = StaticView::from_network(&with_points, 0.1);
        let ids: Vec<i32> = v.capture_points.iter().map(|p| p.id).collect();
        assert_eq!(ids, vec![10, 30], "capture_points 按 id 升序（不是插入序）");
        let p = v.capture_points.iter().find(|p| p.id == 30).expect("30 号在表里");
        assert_eq!(p.road_no, 1);
        assert_eq!(p.lane_no, 1);
        assert_eq!(p.location, 100.0);
    }

    #[test]
    fn view_static_is_a_pure_projection_of_the_simulator() {
        let net = highm_topology_net(true);
        let sim = Simulator::new(net.clone(), 0.1);
        let from_sim = sim.view_static();
        let from_net = StaticView::from_network(&net, 0.1);
        assert_eq!(from_sim, from_net, "view_static 必须等价于 from_network(&net, dt)");
        assert_eq!(from_sim.dt, sim.dt());
        assert_eq!(from_sim.end_time, net.end_time);
    }

    // ---- FrameView ----

    /// 给路网挂一个 RSU，并给路段 1 的 1 号车道打上 `acceleration` 标记 ——
    /// 后者是 VSL 控制区的**唯一**判据（`vsl_zone_edges`），用来让
    /// `has_vsl_zone` 断言真的走「为真」那一支（否则两边都是 `false`，断言形同虚设）。
    fn net_with_rsu_and_acceleration_lane() -> Network {
        let mut net = highm_topology_net(true);
        net.rsu = Some(crate::network::Rsu {
            name: "RSU_1".to_string(),
            rsu_no: 1,
            x: 0.0,
            y: 0.0,
            radius: 300.0,
            road_no: 1,
            enabled: true,
        });
        if let Some(road) = net.roads.get_mut(&1) {
            if let Some(lane) = road.lanes.iter_mut().find(|l| l.no == 1) {
                lane.acceleration = true;
            }
        }
        net
    }

    #[test]
    fn frame_header_fields_come_straight_from_the_kernel() {
        let net = highm_topology_net(true);
        let mut sim = Simulator::new(net, 0.1);
        for _ in 0..5 {
            sim.step();
        }
        let f = sim.view_frame(7);
        assert_eq!(f.schema_version, VIEW_SCHEMA_VERSION);
        assert_eq!(f.seq, 7, "seq 由调用方传入并原样带出（内核不持有帧计数器）");
        assert_eq!(f.sim_time, sim.current_time(), "sim_time = current_time()");
    }

    #[test]
    fn frame_vehicles_mirror_the_observer_seam_and_are_sorted_by_id() {
        let net = highm_topology_net(true);
        let mut sim = Simulator::new(net, 0.1);
        for (id, lane, pos) in [("v3", 1, 10.0), ("v1", 2, 20.0), ("v2", 3, 30.0)] {
            put_car(&mut sim, id, 1, lane, pos);
        }
        let f = sim.view_frame(1);
        let samples = sim.vehicle_samples();
        assert_eq!(f.vehicles.len(), sim.vehicle_count());
        assert_eq!(f.vehicles.len(), samples.len());
        let ids: Vec<&str> = f.vehicles.iter().map(|v| v.id.as_str()).collect();
        assert_eq!(ids, vec!["v1", "v2", "v3"], "vehicles 按 id 字典序升序");
        for (fv, s) in f.vehicles.iter().zip(samples.iter()) {
            assert_eq!(fv.id, s.id, "两侧顺序必须逐项对应");
            let (x, y) = s.x_y();
            assert_eq!(fv.x, x, "x 必须与观察者 seam 逐位相等");
            assert_eq!(fv.y, y, "y 必须与观察者 seam 逐位相等");
            assert_eq!(fv.heading, s.heading_radian(), "heading 必须逐位相等");
            assert_eq!(fv.edge, s.vehicle.edge);
            assert_eq!(fv.lane, s.vehicle.lane);
            assert_eq!(fv.pos, s.vehicle.pos);
            assert_eq!(fv.speed, s.vehicle.speed);
            assert_eq!(fv.accel, s.vehicle.accel);
            assert_eq!(fv.type_id, s.vehicle.params.type_id);
            assert_eq!(fv.length, s.vehicle.params.length);
            assert_eq!(fv.width, s.vehicle.params.width);
            assert_eq!(
                fv.on_connector,
                s.vehicle.pos < 0.0,
                "on_connector 必须等价于 pos < 0"
            );
        }
    }

    #[test]
    fn frame_vehicle_on_a_connector_keeps_a_negative_pos() {
        let net = highm_topology_net(true);
        let mut sim = Simulator::new(net, 0.1);
        put_car(&mut sim, "c1", 2, 1, -5.0);
        let f = sim.view_frame(1);
        let v = f.vehicles.iter().find(|v| v.id == "c1").expect("车在帧里");
        assert_eq!(v.pos, -5.0, "连接器上的 pos 原样为负，不得夹到 0");
        assert!(v.on_connector, "pos < 0 ⇒ on_connector");
        assert!(v.x.is_finite() && v.y.is_finite(), "连接器上坐标仍然有限");
    }

    #[test]
    fn frame_events_are_the_kernel_tick_increments() {
        let net = net_with_points(300.0, 2, &[]);
        let mut sim = Simulator::new(net, 0.1);
        // 刚建好、没步进：本步增量表为空。
        let f0 = sim.view_frame(0);
        assert!(f0.events.departed.is_empty(), "未步进 ⇒ 无驶入");
        assert!(f0.events.arrived.is_empty(), "未步进 ⇒ 无驶出");
        assert_eq!(f0.events.departed, sim.test_departed_tick());
        assert_eq!(f0.events.arrived, sim.test_arrived_tick());
        // 步进后仍必须与内核本步增量表逐元素相等（不是累计）。
        sim.step();
        let f1 = sim.view_frame(1);
        assert_eq!(f1.events.departed, sim.test_departed_tick());
        assert_eq!(f1.events.arrived, sim.test_arrived_tick());
    }

    #[test]
    fn frame_signals_report_the_current_light_per_link() {
        let net = highm_topology_net(true);
        let sim = Simulator::new(net, 0.1);
        let f = sim.view_frame(1);
        assert_eq!(f.signals.len(), 2, "两个信控节点");
        let ids: Vec<i32> = f.signals.iter().map(|s| s.node_id).collect();
        assert_eq!(ids, vec![1, 2], "signals 按 node_id 升序");
        for s in &f.signals {
            let inter = sim
                .test_signals()
                .intersection(s.node_id)
                .expect("节点在表里");
            assert_eq!(s.phase, inter.now_phase(), "phase = now_phase()");
            assert_eq!(s.lights.len(), inter.now_lights().count(), "灯位数一致");
            for l in &s.lights {
                let expect = match inter.light_at(l.link_index).expect("灯位存在") {
                    crate::signal::Light::Red => "red",
                    crate::signal::Light::Yellow => "yellow",
                    crate::signal::Light::Green => "green",
                };
                assert_eq!(l.light, expect, "灯色映射与 light_at() 一致");
                assert!(
                    matches!(l.light.as_str(), "red" | "yellow" | "green"),
                    "灯色取值域严格为 red/yellow/green，实得 {}",
                    l.light
                );
            }
            // 灯位升序。
            let links: Vec<i32> = s.lights.iter().map(|l| l.link_index).collect();
            let mut sorted = links.clone();
            sorted.sort_unstable();
            assert_eq!(links, sorted, "lights 按 link_index 升序");
        }
    }

    #[test]
    fn frame_lane_overlays_carry_only_written_fields_as_none_or_some() {
        let net = highm_topology_net(true);
        let mut sim = Simulator::new(net, 0.1);
        assert!(
            sim.view_frame(0).lane_overlays.is_empty(),
            "没写过 ⇒ 空表（不是「全默认值」）"
        );
        sim.lanes.set_speed_limit(2, 3, 17.5);
        sim.lanes.set_open(1, 1, false);
        let f = sim.view_frame(1);
        assert_eq!(f.lane_overlays.len(), 2, "只输出被写过的 (edge, lane)");
        let keys: Vec<(i32, i32)> = f.lane_overlays.iter().map(|o| (o.edge, o.lane)).collect();
        assert_eq!(keys, vec![(1, 1), (2, 3)], "lane_overlays 按 (edge, lane) 升序");
        let a = &f.lane_overlays[0];
        assert_eq!(a.open, Some(false), "写入的开闭覆盖值原样带出");
        assert_eq!(a.speed_limit, None, "未写字段必须是 None（不得填默认值）");
        assert_eq!(a.banned_types, None);
        let b = &f.lane_overlays[1];
        assert_eq!(b.speed_limit, Some(17.5));
        assert_eq!(b.open, None);
    }

    #[test]
    fn frame_rsu_state_matches_the_kernel_rsu_status() {
        let net = net_with_rsu_and_acceleration_lane();
        let sim = Simulator::new(net, 0.1);
        let f = sim.view_frame(0);
        let v = f.rsu.as_ref().expect("路网有 RSU ⇒ 帧里必须是 Some");
        let s = sim.rsu_status();
        assert_eq!(v.has_target, s.has_target);
        assert_eq!(v.target_kmh, s.target_kmh);
        assert_eq!(v.has_broadcast, s.has_broadcast);
        assert_eq!(v.last_broadcast_kmh, s.last_broadcast_kmh);
        assert_eq!(v.last_broadcast_time, s.last_broadcast_time);
    }

    #[test]
    fn frame_rsu_state_is_none_without_an_rsu() {
        let net = highm_topology_net(true);
        let sim = Simulator::new(net, 0.1);
        assert!(sim.view_frame(0).rsu.is_none(), "无 RSU ⇒ 帧里为 None");
    }

    #[test]
    fn frame_dynamic_tables_are_empty_and_sorted_on_a_plain_net() {
        let net = net_with_points(300.0, 2, &[]);
        let mut sim = Simulator::new(net, 0.1);
        sim.step();
        let f = sim.view_frame(1);
        assert!(f.obstacles.is_empty(), "默认路网无落石");
        assert!(f.people.is_empty(), "默认路网无外部行人");
        assert!(f.detectors.is_empty(), "默认路网无采集点");
        assert!(f.lane_overlays.is_empty(), "默认路网无车道覆盖");
    }

    #[test]
    fn frame_obstacles_people_detectors_follow_their_tables() {
        let net = net_with_points(300.0, 2, &[(30, 1, 1, 100.0), (10, 1, 2, 50.0)]);
        let mut sim = Simulator::new(net, 0.1);
        sim.people.push_add(5, 1.0, 2.0);
        sim.people.process_pending();
        sim.place_rock([10.0, 20.0], 3.0);
        let f = sim.view_frame(0);

        assert_eq!(f.detectors.len(), 2, "采集点按定义带出");
        let d_ids: Vec<i32> = f.detectors.iter().map(|d| d.id).collect();
        assert_eq!(d_ids, vec![10, 30], "detectors 按 id 升序");

        assert_eq!(f.people.len(), 1, "一个外部行人");
        let p = &f.people[0];
        assert_eq!(p.id, 5);
        assert_eq!((p.x, p.y), (1.0, 2.0), "行人坐标原样带出");

        assert_eq!(f.obstacles.len(), 1, "一块落石");
        let o = &f.obstacles[0];
        assert_eq!(o.center, [10.0, 20.0], "落石中心原样带出");
        assert!(!o.id.is_empty(), "落石 id 非空（表按 id 取值）");
        assert_eq!(o.obstacle_type, "落石", "落石类型原样带出（源码字面量）");
        assert!(
            o.points.len() >= 3,
            "落石轮廓是多边形（≥3 顶点），实得 {}",
            o.points.len()
        );
        assert!(
            o.points.iter().all(|p| p[0].is_finite() && p[1].is_finite()),
            "落石轮廓顶点必须全部有限"
        );
    }

    #[test]
    fn frame_people_are_deduplicated_and_sorted_by_id() {
        let net = net_with_points(300.0, 2, &[]);
        let mut sim = Simulator::new(net, 0.1);
        for id in [9, 3, 3, 7] {
            sim.people.push_add(id, 0.0, 0.0);
        }
        sim.people.process_pending();
        let f = sim.view_frame(0);
        let ids: Vec<i32> = f.people.iter().map(|p| p.id).collect();
        assert_eq!(ids, vec![3, 7, 9], "people 按 id 升序且去重（重复 id 取首个）");
    }

    // ---- 只读等价性（G1 的行为证据） ----

    /// 有真实交通的合成路网：一条 300 m 双车道路 + 需求源。
    ///
    /// `volume = 33` ⇒ λ = 33/11 = 3 辆/秒（`straight_net` 的 λ 口径），10 s 内落地约 30 辆
    /// —— 足够让「步进 → 换道 → 到达」整条链路跑起来，同时不至于把路挤死。
    fn traffic_net() -> Network {
        straight_net(1, 300.0, 2, 33.0)
    }

    /// **把两个 `Simulator` 的全部可观测状态压成一个可比较的字符串。**
    ///
    /// `SimStats` / `SpawnStats` 只派生 `Debug, Default, Clone`（没有 `PartialEq`），
    /// 所以这里走 `{:?}` 而不是 `==`：`Debug` 输出对同一份状态是逐字节确定的，
    /// 用作等价性判据足够强（任何计数器差 1 都会体现出来）。
    fn fingerprint(sim: &Simulator) -> String {
        let mut s = String::new();
        s.push_str(&format!("time={:?}\n", sim.current_time()));
        s.push_str(&format!("n={}\n", sim.vehicle_count()));
        s.push_str(&format!("stats={:?}\n", sim.stats()));
        s.push_str(&format!("spawn={:?}\n", sim.spawn_stats()));
        for sample in sim.vehicle_samples() {
            let (x, y) = sample.x_y();
            let v = sample.vehicle;
            s.push_str(&format!(
                "v {} {} {} {:?} {:?} {:?} {:?} {:?} {:?} {:?} {:?}\n",
                sample.id,
                v.edge,
                v.lane,
                v.pos,
                x,
                y,
                v.speed,
                v.accel,
                v.distance,
                v.route_edge,
                v.change.is_some(),
            ));
        }
        s
    }

    /// **本模块的核心只读证据**：抓帧不改变仿真。
    ///
    /// 同参数起两个 `Simulator`（`new` 完全确定性：种子、投放、动力学全部由 `net` + `dt`
    /// 决定），A 每步抓一帧、B 一步不抓，100 步后逐字段比较终态。
    ///
    /// 为什么这条比「G1 不变」更强：G1 只覆盖 `traj_diag` 这一条默认路径（它根本不调
    /// `view_frame`），而本测试直接证明「调用 `view_frame` 本身没有副作用」。
    ///
    /// 反自欺守卫（**这条测试自己必须能红**）：
    /// - 断言 A 抓到的帧**真的非空**（有车、有驶入事件）—— 否则「两边都空」也能通过；
    /// - 断言 A 的车辆位置在 100 步里**真的变了** —— 否则「静止不动」也能通过。
    #[test]
    fn view_frame_is_read_only_against_a_parallel_simulator() {
        let net = traffic_net();
        let mut watched = Simulator::new(net.clone(), 0.1);
        let mut control = Simulator::new(net, 0.1);

        let mut frames: Vec<FrameView> = Vec::with_capacity(100);
        for seq in 0..100u64 {
            watched.step();
            frames.push(watched.view_frame(seq));
            control.step();
        }

        // --- 反自欺守卫：这批帧必须是有内容的 ---
        assert!(
            frames.iter().any(|f| !f.vehicles.is_empty()),
            "100 帧里必须至少有一帧有车（否则本测试形同虚设）"
        );
        assert!(
            frames.iter().any(|f| !f.events.departed.is_empty()),
            "100 步里必须有驶入事件（否则投放链路没被覆盖）"
        );
        let first_nonempty = frames
            .iter()
            .find(|f| !f.vehicles.is_empty())
            .expect("已断言存在");
        let last = frames.last().expect("100 帧非空");
        let moved = first_nonempty
            .vehicles
            .iter()
            .any(|a| last.vehicles.iter().any(|b| b.id == a.id && b.x != a.x));
        assert!(moved, "车辆位置必须在 100 步里真的变化（否则『静止』也能通过）");

        // --- 等价性判据 ---
        assert_eq!(
            fingerprint(&watched),
            fingerprint(&control),
            "每步抓帧不得改变仿真的任何可观测状态"
        );
        assert_eq!(
            watched.vehicle_samples().len(),
            control.vehicle_samples().len(),
            "在网车辆数必须相同"
        );
    }

    /// `reset()` 之后「抓帧与否」仍然不影响仿真 —— 证明投影没有往内核里塞
    /// 「必须记得清理」的观察者状态。
    #[test]
    fn view_frame_is_read_only_across_a_reset() {
        let net = traffic_net();
        let mut watched = Simulator::new(net.clone(), 0.1);
        let mut control = Simulator::new(net.clone(), 0.1);

        // 先各自跑一段（watched 抓帧），把两边都推进到非初始态。
        for seq in 0..40u64 {
            watched.step();
            let _ = watched.view_frame(seq);
            control.step();
        }
        assert_eq!(fingerprint(&watched), fingerprint(&control), "reset 之前先确认等价");

        watched.reset();
        control.reset();
        assert_eq!(
            fingerprint(&watched),
            fingerprint(&control),
            "reset 之后两边必须回到同一个初始态"
        );
        assert_eq!(watched.current_time(), 0.0, "reset 把时钟归零");
        assert_eq!(watched.vehicle_count(), 0, "reset 清空在网车辆");

        // 再跑一段，继续验证抓帧无副作用。
        for seq in 0..40u64 {
            watched.step();
            let _ = watched.view_frame(seq);
            control.step();
        }
        assert_eq!(
            fingerprint(&watched),
            fingerprint(&control),
            "reset 后再抓帧仍不得改变仿真"
        );
    }

    /// 抓帧不改变仿真**轨迹**：A 抓帧、B 不抓，两边逐帧的车辆 id 序列完全相同。
    #[test]
    fn view_frame_does_not_perturb_the_vehicle_id_sequence() {
        let net = traffic_net();
        let mut watched = Simulator::new(net.clone(), 0.1);
        let mut control = Simulator::new(net, 0.1);
        for seq in 0..60u64 {
            watched.step();
            let f = watched.view_frame(seq);
            control.step();
            let ids_watched: Vec<&str> = f.vehicles.iter().map(|v| v.id.as_str()).collect();
            let mut ids_control: Vec<String> =
                control.vehicle_samples().iter().map(|s| s.id.to_string()).collect();
            ids_control.sort();
            assert_eq!(
                ids_watched, ids_control,
                "第 {seq} 步的在网车辆集合必须与对照仿真器完全一致"
            );
        }
    }

    // ---- 序列化契约 ----

    /// 两个视图都必须能 `to_string` → `from_str` 还原成**逐字段相等**的值。
    ///
    /// 这是「跨进程消费」的地基：GUI 拿到的 JSON 必须能还原成与内核侧同一份结构。
    #[test]
    fn static_view_and_frame_view_survive_a_json_round_trip() {
        let net = net_with_rsu_and_acceleration_lane();
        let static_view = StaticView::from_network(&net, 0.1);
        let json = serde_json::to_string(&static_view).expect("StaticView 可序列化");
        let back: StaticView = serde_json::from_str(&json).expect("StaticView 可反序列化");
        assert_eq!(back, static_view, "StaticView 往返必须逐字段相等");

        let mut sim = Simulator::new(net, 0.1);
        for _ in 0..20 {
            sim.step();
        }
        let frame = sim.view_frame(3);
        let json = serde_json::to_string(&frame).expect("FrameView 可序列化");
        let back: FrameView = serde_json::from_str(&json).expect("FrameView 可反序列化");
        assert_eq!(back, frame, "FrameView 往返必须逐字段相等");
    }

    /// **未知字段必须被拒**（`deny_unknown_fields`）。
    ///
    /// 语义：消费者拿着旧 schema 的代码去解新内核发的帧时，宁可直接报错，
    /// 也不要静默丢掉不认识的字段然后按旧语义画出一幅错的图。
    #[test]
    fn deserialization_rejects_unknown_fields() {
        let good = r#"{"schema_version":1,"seq":0,"sim_time":0.0,"vehicles":[],
            "events":{"departed":[],"arrived":[]},"signals":[],"lane_overlays":[],
            "rsu":null,"obstacles":[],"people":[],"detectors":[]}"#;
        // 阳性对照：不带多余字段时必须能解析（否则下面的「被拒」可能只是 JSON 本身写错了）。
        serde_json::from_str::<FrameView>(good).expect("干净 JSON 必须可解析");

        let with_unknown = good.replace(r#""seq":0"#, r#""seq":0,"bogus":1"#);
        assert!(
            serde_json::from_str::<FrameView>(&with_unknown).is_err(),
            "顶层未知字段必须被拒"
        );

        let nested_unknown = good.replace(r#""departed":[]"#, r#""departed":[],"extra":[]"#);
        assert!(
            serde_json::from_str::<FrameView>(&nested_unknown).is_err(),
            "嵌套结构体里的未知字段同样必须被拒（deny_unknown_fields 逐层生效）"
        );

        // StaticView 同理。
        let net = highm_topology_net(true);
        let json = serde_json::to_string(&StaticView::from_network(&net, 0.1)).expect("可序列化");
        let with_unknown = json.replace(r#""schema_version":1"#, r#""schema_version":1,"bogus":1"#);
        assert!(
            serde_json::from_str::<StaticView>(&with_unknown).is_err(),
            "StaticView 的未知字段必须被拒"
        );
    }

    /// **数值可读性**：整数语义的字段在 JSON 里必须是整数，不能变成 `1.0`。
    ///
    /// 消费者可能用静态类型语言解析（`u32` / `u64` / `i32` 字段拿到 `1.0` 会直接失败）。
    /// 这条断言锁的是「字段类型选对了」，而不是某个具体实现细节。
    #[test]
    fn integer_typed_fields_serialize_without_a_decimal_point() {
        let net = highm_topology_net(true);
        let static_view = StaticView::from_network(&net, 0.1);
        let json = serde_json::to_string(&static_view).expect("可序列化");
        assert!(
            json.contains(r#""schema_version":1"#),
            "schema_version 必须序列化成整数 1，实得 JSON 片段：{}",
            &json[..json.len().min(120)]
        );
        assert!(
            !json.contains(r#""schema_version":1.0"#),
            "schema_version 不得带小数点"
        );
        // 相位号 / 灯位号 / 车型 id 都是整数语义。
        assert!(json.contains(r#""phase_no":1"#), "phase_no 必须是整数");
        assert!(json.contains(r#""link_index":1"#), "link_index 必须是整数");

        let sim = Simulator::new(net, 0.1);
        let json = serde_json::to_string(&sim.view_frame(0)).expect("可序列化");
        assert!(json.contains(r#""seq":0"#), "seq 必须是整数 0");
        assert!(!json.contains(r#""seq":0.0"#), "seq 不得带小数点");
    }

    /// `deny_unknown_fields` 必须**真的挂在每个 DTO 上**，不是只挂在顶层。
    ///
    /// 直接扫源码：本模块里每个 `pub struct` 的 derive 上方都必须有该属性。
    /// 为什么要结构锁：漏挂一个嵌套 DTO 时，顶层测试仍然全绿（未知字段只在那一层被吞），
    /// 而这正是最危险的静默降级 —— 所以用源码扫描把「逐个挂上」变成机械判据。
    #[test]
    fn every_dto_declares_deny_unknown_fields() {
        let src = include_str!("view.rs");
        // 先收成 `Vec` 再反向索引：`src.lines().take(i).rev()` 不行 —— `Take<Lines>` 既不是
        // `DoubleEndedIterator` 也不是 `ExactSizeIterator`（E0277/E0599）。
        let lines: Vec<&str> = src.lines().collect();
        let mut structs = 0usize;
        for (i, line) in lines.iter().enumerate() {
            let trimmed = line.trim();
            if !trimmed.starts_with("pub struct ") {
                continue;
            }
            structs += 1;
            // 向前找最近的非空、非文档注释行：必须看到 deny_unknown_fields 在 derive 组里。
            //
            // **跳过判据必须排在 `contains` 之前**：反过来的话，窗口里任何一行文档注释只要
            // 提到 `deny_unknown_fields` 这四个字就会被当成「已挂属性」—— 本文件里就有这种
            // 写法（`VIEW_SCHEMA_VERSION` 附近的结构说明），漏挂也能通过。
            let mut found = false;
            for back in lines[..i].iter().rev().take(4) {
                let t = back.trim();
                if t.is_empty() || t.starts_with("///") || t.starts_with("//") {
                    continue;
                }
                if t.contains("deny_unknown_fields") {
                    found = true;
                    break;
                }
            }
            assert!(
                found,
                "第 {} 行的 `{}` 缺少 `#[serde(deny_unknown_fields)]`（必须紧邻 derive 组）",
                i + 1,
                trimmed
            );
        }
        assert!(structs >= 12, "至少应扫到 12 个 DTO，实得 {structs}");
    }

    // ============ TD-216 / 批次 142：静态投影 DTO ↔ 源类型字段集绑定 ============

    /// 一条 DTO ↔ 源类型的字段集绑定声明（TD-216 / 批次 142）。
    ///
    /// - `projected`：`(源字段, DTO 字段)` —— **同名也要显式写出**；
    /// - `ignored`：源类型有、DTO **有意不投影** 的字段（不在这声明就红）；
    /// - `derived`：DTO 有、由投影**计算派生**（不取自源字段）的字段。
    ///
    /// 两侧并集必须**双向精确相等**（[`view_dto_field_sets_are_bound_to_network_sources`]）：
    /// 源类型加字段 ⇒ 红（必须在此声明 `projected` 还是 `ignored`）；DTO 加字段 ⇒ 红（必须声明
    /// `projected` 还是 `derived`）。本表是这些字段关系的**唯一 owner**（不要另抄字段清单）。
    struct FieldBinding {
        source: &'static str,
        view: &'static str,
        projected: &'static [(&'static str, &'static str)],
        ignored: &'static [&'static str],
        derived: &'static [&'static str],
    }

    /// 8 条静态投影绑定。
    ///
    /// `SignalPhaseView` 的字段经 `signal::Phase` 中转（`signal.rs` 的 `build_one` 里 `Phase { … }` 构造：
    /// `Phase.no/name/state/next/duration`
    /// 由 `network::SignalPhase` 的 `phase_no/phase_name/phase_state/next_phase/duration` 构造）；
    /// 本表按 `network::SignalPhase` 的字段名声明。
    const SOURCE_FIELD_BINDINGS: &[FieldBinding] = &[
        FieldBinding {
            source: "Road",
            view: "RoadView",
            projected: &[
                ("edge", "edge"),
                ("name", "name"),
                ("length", "length"),
                ("width", "width"),
                ("speed_limit", "speed_limit"),
                ("lanes", "lanes"),
            ],
            // 源有、视图有意不投影：车道号的冗余副本 / 路段折线点 / 逐车道宽度表 / 车道号表。
            ignored: &["lane_num", "points", "lane_widths", "lane_numbers"],
            derived: &[],
        },
        FieldBinding {
            source: "LaneInfo",
            view: "LaneView",
            projected: &[
                ("no", "no"),
                ("width", "width"),
                ("speed", "speed"),
                ("acceleration", "acceleration"),
                ("node_id", "node_id"),
                ("solid_left", "solid_left"),
                ("solid_right", "solid_right"),
            ],
            ignored: &[],
            // 几何投影（`view.rs` 生产段的 `lane_centerline` / `lane_edge_polyline`）。
            derived: &["centerline", "left_edge", "right_edge"],
        },
        FieldBinding {
            source: "Connector",
            view: "ConnectorView",
            projected: &[
                ("from_edge", "from_edge"),
                ("from_lane", "from_lane"),
                ("to_edge", "to_edge"),
                ("to_lane", "to_lane"),
                ("node_id", "node_id"),
                ("speed", "speed"),
                ("length", "length"),
                ("link_index", "link_index"),
                ("kind", "kind"),
            ],
            ignored: &[],
            // 曲线（`connector_curve`）。
            derived: &["path", "control"],
        },
        FieldBinding {
            source: "Node",
            view: "NodeView",
            projected: &[("num", "num"), ("tl", "tl"), ("node_type", "node_type")],
            ignored: &[],
            derived: &[],
        },
        FieldBinding {
            source: "Rsu",
            view: "RsuView",
            projected: &[
                ("name", "name"),
                ("radius", "radius"),
                ("road_no", "road_no"),
                ("enabled", "enabled"),
            ],
            // 源有、视图有意不投影：RSU 内部编号与几何位置（视图只用名字/覆盖半径/路段/开关）。
            ignored: &["rsu_no", "x", "y"],
            // 由 `vsl_zone_edges` 判据派生（`rsu_view` 生产段）。
            derived: &["has_vsl_zone"],
        },
        FieldBinding {
            source: "VehicleType",
            view: "VehicleTypeView",
            projected: &[
                ("id", "id"),
                ("class_name", "class_name"),
                ("max_speed", "max_speed"),
                ("length", "length"),
                ("width", "width"),
            ],
            // 源有、视图有意不投影：除 id/class_name/max_speed/length/width 之外的 12 个字段
            // （加速度/速度/间距等动力学参数 + load_obu）。
            ignored: &[
                "max_accel",
                "norm_accel",
                "max_decel",
                "norm_decel",
                "apparent_decel",
                "emergency_decel",
                "norm_speed",
                "desired_speed",
                "min_gap",
                "tau",
                "ratio",
                "load_obu",
            ],
            derived: &[],
        },
        FieldBinding {
            source: "CapturePointSpec",
            view: "CapturePointView",
            projected: &[
                ("dc_no", "id"),
                ("dc_name", "name"),
                ("road_no", "road_no"),
                ("lane_no", "lane_no"),
                ("location", "location"),
            ],
            ignored: &["node_id"],
            derived: &[],
        },
        FieldBinding {
            source: "SignalPhase",
            view: "SignalPhaseView",
            projected: &[
                ("phase_no", "phase_no"),
                ("phase_name", "phase_name"),
                ("phase_state", "phase_state"),
                ("next_phase", "next_phase"),
                ("duration", "duration"),
            ],
            ignored: &["node_id", "offset"],
            derived: &[],
        },
    ];

    /// 从源码行里提取全部顶格 `pub struct <Name> { … }` 的 `pub` 字段名。
    ///
    /// 只认两种行形态：列 0 的 `pub struct <Name> {` 起、列 0 的 `}` 止；结构体内只收 4 空格缩进的
    /// `    pub <field>:`（字段名须为 `[A-Za-z0-9_]+`）。`network.rs` / `view.rs` 生产段均满足该格式。
    fn pub_struct_fields<'a>(lines: &[&'a str]) -> Vec<(&'a str, Vec<&'a str>)> {
        let mut out: Vec<(&'a str, Vec<&'a str>)> = Vec::new();
        let mut cur: Option<(&'a str, Vec<&'a str>)> = None;
        for line in lines {
            if let Some((name, fields)) = cur.as_mut() {
                if *line == "}" {
                    out.push((*name, std::mem::take(fields)));
                    cur = None;
                    continue;
                }
                if let Some(rest) = line.strip_prefix("    pub ") {
                    // `split(..).next()` 恒 `Some`；保留空串/字符集守卫（畸形或多余空格的行不算合法字段）。
                    let field = rest.split(':').next().unwrap_or("");
                    if !field.is_empty()
                        && field
                            .chars()
                            .all(|c| c.is_ascii_alphanumeric() || c == '_')
                    {
                        fields.push(field);
                    }
                }
                continue;
            }
            if let Some(rest) = line.strip_prefix("pub struct ") {
                if rest.contains('{') {
                    let name = rest
                        .split(|c: char| c == ' ' || c == '{')
                        .next()
                        .unwrap_or("");
                    if !name.is_empty() {
                        cur = Some((name, Vec::new()));
                    }
                }
            }
        }
        out
    }

    /// `view.rs` 的**生产段**行（DTO 定义所在；测试段不算）：切在行首 `#[cfg(test)]` 且**下一行**
    /// `trim_start()` 以 `mod tests` 开头的**行对**之前。
    ///
    /// 不用 `split("#[cfg(test)]")`：本文件第 45–46 行有 `#[cfg(test)]` + `use crate::network::VehicleType;`
    /// （测试专用 import），字符串切分会把切点前移到那里、丢掉全部 DTO 定义。
    fn view_production_lines<'a>(src: &'a str) -> Vec<&'a str> {
        let lines: Vec<&'a str> = src.lines().collect();
        for i in 0..lines.len().saturating_sub(1) {
            if lines[i].trim() == "#[cfg(test)]" && lines[i + 1].trim_start().starts_with("mod tests") {
                return lines[..i].to_vec();
            }
        }
        panic!("view.rs 里找不到 `#[cfg(test)]` + `mod tests` 边界 ⇒ 生产段边界不确定");
    }

    /// **静态投影 DTO ↔ 源类型字段集绑定**（TD-216 / 批次 142，架构审查 C3）。
    ///
    /// 可失败性（各条独立可红，均已实测）：
    /// - 源类型加字段未声明处置 ⇒「源字段集不匹配 · missing」红（批次 142 证伪 (a)）；
    /// - DTO 加字段未声明来源 ⇒「DTO 字段集不匹配 · missing」红（证伪 (b)）；
    /// - 声明表漏/错一项 ⇒「extra」红（证伪 (c)）；
    /// - 同一字段在两处置之间重复 ⇒ 重复守卫红。
    #[test]
    fn view_dto_field_sets_are_bound_to_network_sources() {
        let view_structs = pub_struct_fields(&view_production_lines(include_str!("view.rs")));
        let net_lines: Vec<&str> = include_str!("../network.rs").lines().collect();
        let net_structs = pub_struct_fields(&net_lines);

        let find = |structs: &[(&str, Vec<&str>)], name: &str| -> Vec<String> {
            structs
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, fs)| fs.iter().map(|s| s.to_string()).collect())
                .unwrap_or_else(|| panic!("找不到 `pub struct {name} {{ … }}`（源或 DTO 是否被改名/删除？）"))
        };

        for b in SOURCE_FIELD_BINDINGS {
            let src_fields = find(&net_structs, b.source);
            let dto_fields = find(&view_structs, b.view);

            // ---- 源侧：projected.src ∪ ignored == 源字段集（重复 / 缺 / 多都红）----
            let mut src_seen: Vec<&str> = Vec::new();
            for (s, _) in b.projected {
                assert!(
                    !src_seen.contains(s),
                    "{} 绑定的源字段 {s} 在 projected / ignored 里重复出现",
                    b.source
                );
                src_seen.push(s);
            }
            for s in b.ignored {
                assert!(
                    !src_seen.contains(s),
                    "{} 绑定的源字段 {s} 在 projected / ignored 里重复出现",
                    b.source
                );
                src_seen.push(s);
            }
            let src_missing: Vec<&str> = src_fields
                .iter()
                .map(String::as_str)
                .filter(|f| !src_seen.contains(f))
                .collect();
            let src_extra: Vec<&str> = src_seen
                .iter()
                .copied()
                .filter(|s| !src_fields.iter().any(|f| f == s))
                .collect();
            assert!(
                src_missing.is_empty() && src_extra.is_empty(),
                "{} → {} 的源字段集不匹配：源新增字段必须在 projected / ignored 声明处置；\
                 missing(源有、表无)={src_missing:?}；extra(表有、源无)={src_extra:?}",
                b.source,
                b.view
            );

            // ---- DTO 侧：projected.dto ∪ derived == DTO 字段集 ----
            let mut dto_seen: Vec<&str> = Vec::new();
            for (_, d) in b.projected {
                assert!(
                    !dto_seen.contains(d),
                    "{} 绑定的 DTO 字段 {d} 在 projected / derived 里重复出现",
                    b.view
                );
                dto_seen.push(d);
            }
            for d in b.derived {
                assert!(
                    !dto_seen.contains(d),
                    "{} 绑定的 DTO 字段 {d} 在 projected / derived 里重复出现",
                    b.view
                );
                dto_seen.push(d);
            }
            let dto_missing: Vec<&str> = dto_fields
                .iter()
                .map(String::as_str)
                .filter(|f| !dto_seen.contains(f))
                .collect();
            let dto_extra: Vec<&str> = dto_seen
                .iter()
                .copied()
                .filter(|d| !dto_fields.iter().any(|f| f == d))
                .collect();
            assert!(
                dto_missing.is_empty() && dto_extra.is_empty(),
                "{} → {} 的 DTO 字段集不匹配：DTO 新增字段必须在 projected / derived 声明来源；\
                 missing(DTO 有、表无)={dto_missing:?}；extra(表有、DTO 无)={dto_extra:?}",
                b.source,
                b.view
            );
        }

        // 表自检：条数与 DTO 唯一性（8 条已知静态投影；同一条 DTO 不得被两条绑定重复声明）。
        assert_eq!(
            SOURCE_FIELD_BINDINGS.len(),
            8,
            "静态投影绑定应为 8 条（Road / LaneInfo / Connector / Node / Rsu / VehicleType / CapturePointSpec / SignalPhase）"
        );
        let mut views: Vec<&str> = SOURCE_FIELD_BINDINGS.iter().map(|b| b.view).collect();
        views.sort_unstable();
        views.dedup();
        assert_eq!(views.len(), SOURCE_FIELD_BINDINGS.len(), "同一 DTO 被多条绑定重复声明");
    }
}
