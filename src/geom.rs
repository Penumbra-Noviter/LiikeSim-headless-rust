//! 纯几何与浮点文本工具：点 → (边, 车道, 里程) 反解、连接器走廊反解、
//! 车道左/右/中心边界距离、前推路径点、Java 风格 4 位浮点文本。
//!
//! 本模块是**无状态纯函数**集合：只读 [`crate::network`] 的路网数据结构，不持有任何
//! 仿真状态、不调用随机数、不依赖 `HashMap` 迭代顺序，因此可以脱离 `Simulator` 单测。
//!
//! 源码依据为反编译一手事实（`research-protocol-semantics.md` §2.15–§2.21），逐条写在各
//! 函数文档的「源码依据」段：`Road.isPointOnLane` / `Road.findClosestPointOnLine` /
//! `Road.getLeft|Right|CenterSegmentPointsByPosition` / `Road.getSegment3DPointsByPositionInterval` /
//! `Utils.roundFloat`。
//!
//! 调用方顺序约定（`addVehicleXY` / `moveSingleVehicle` 的 XY 摆位）：先
//! [`project_to_lane`]，未命中再 [`project_to_connector`]。

use crate::java_number::{float_text, round_float, special_text};
use crate::network::{Connector, Network, Road};

/// 折线段的两个端点 `(起点, 终点)`（均在世界坐标 (x, y)）。
type Segment = ((f64, f64), (f64, f64));

/// 车道候选的排序键：`(横向距离, 边, 车道)` —— 并列取字典序最小，故与遍历顺序无关。
type LaneKey = (f64, i32, i32);

/// 连接器候选的排序键：`(横向距离, from_edge, from_lane, to_edge, to_lane)`。
type ConnKey = (f64, i32, i32, i32, i32);

/// Java 风格的 4 位浮点文本：`Utils.roundFloat(x, 4)` + `Float.toString`。
///
/// 源码依据 `Utils.roundFloat(x, 4)` → `Float.toString(...)`（`Interface/Utils.java:7-13`）：
/// 原版先转 `float`，`value.floatValue() * scale`（f32 乘）后 `Math.round(float)`（int 饱和）
/// 再除以 `scale`，最后以 Java `Float.toString` 输出。批次 131 / T-131C 起本函数**委托**
/// [`crate::java_number::round_float`] 与 [`crate::java_number::float_text`]（舍入与文本唯一
/// 实现），不再保留第二套 f64 四舍五入；`1e9` 等极限值随原版饱和为 `214748.36`。
///
/// 非有限值分支保留 [`special_text`] 的 `NaN` / `Infinity` / `-Infinity` 可读文本：
/// 几何上游拒绝非有限值，这是既有防御输出，不声称等于原版 `Utils.roundFloat(NaN)`（原版 `0.0`）。
///
/// 已知限制：`float_text` 在 `|v| < 1e-3` 或 `|v| >= 1e7` 不输出 Java 科学计数法（本仓已知差异；
/// 几何调用点常见坐标/距离不进入该区间）。4 位四舍五入与常规量级文本是硬契约。
pub fn java_float(x: f64) -> String {
    if let Some(special) = special_text(x) {
        return special.to_string();
    }
    float_text(round_float(x, 4) as f32)
}

/// 车道中心相对路段中心线的横向偏移（沿 [`seg_normal`] 的法向，正 = 车道号增大方向）。
///
/// 源码依据：车道横向排布 `LaneDto`（车道号 1 = 最左，号增则右移；见 `network.rs`
/// `LaneInfo` 文档）。
///
/// **本函数是全库唯一实现**：`sim.rs` 自 T-102 起改为 `use crate::geom::lane_center_offset`，
/// 原先的私有副本已删除，因此几何口径（含退化取值）只在这里维护一处。
///
/// 退化：无车道宽 → `0.0`；车道号不在 `lane_numbers` 里 → 按最左车道取（与既有
/// `position(...).unwrap_or(0)` 同口径，调用方若要「车道不存在」语义须先自行校验）。
pub fn lane_center_offset(road: &Road, lane: i32) -> f64 {
    if road.lane_widths.is_empty() {
        return 0.0;
    }
    let lane_idx = road.lane_numbers.iter().position(|&l| l == lane).unwrap_or(0);
    let total: f64 = road.lane_widths.iter().sum();
    -total / 2.0
        + road.lane_widths[..lane_idx.min(road.lane_widths.len())].iter().sum::<f64>()
        + road.lane_widths[lane_idx.min(road.lane_widths.len() - 1)] / 2.0
}

/// 单位法向与长度的单段几何帧：`(len, nx, ny)`，法向与 `sim.rs::interpolate` 同向
/// （`n = (-dy, dx)/len`，即车道号增大侧）。零长/非有限段返回 `None`。
///
/// **本函数是全库唯一的段几何帧实现**：`geom::lane_point_at`（⇒ `sim.rs::interpolate`）与
/// `sim.rs::extrapolate_back`（TD-35 起）都委托它，方向/法向算术与退化判据只在这里维护一处。
pub(crate) fn seg_normal(a: (f64, f64), b: (f64, f64)) -> Option<(f64, f64, f64)> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len = (dx * dx + dy * dy).sqrt();
    if !len.is_finite() || len <= 1e-9 {
        return None;
    }
    Some((len, -dy / len, dx / len))
}

/// 车道半宽（`lane_widths` 与 [`lane_center_offset`] 同一索引口径）。
/// 无车道宽表 → `0.0`（于是任何点都不匹配）。
fn lane_half_width(road: &Road, lane: i32) -> f64 {
    if road.lane_widths.is_empty() {
        return 0.0;
    }
    let idx = road.lane_numbers.iter().position(|&l| l == lane).unwrap_or(0);
    road.lane_widths[idx.min(road.lane_widths.len() - 1)] / 2.0
}

/// 点到线段的投影：`(t∈[0,1], 距离)`。线段由 `a` + `len` 与单位方向隐含给出。
fn project_on_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64), len: f64) -> (f64, f64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (len * len)).clamp(0.0, 1.0);
    let (qx, qy) = (a.0 + dx * t, a.1 + dy * t);
    (t, ((p.0 - qx).powi(2) + (p.1 - qy).powi(2)).sqrt())
}

/// 点 → `(边, 车道, 里程)` 反解：返回横向最近的车道落位。
///
/// 源码依据 `Road.isPointOnLane` + `Road.findClosestPointOnLine`：判据是「点到车道中心
/// 折线的距离 **<** 车道宽/2」（**严格小于**：`spike-orig-online.md` §Q2(a) 实测恰在
/// 半宽处被拒 —— 基准车 y+1.75 的横向距离正是 1.75 m，原版返回「不在路网上」），
/// 里程取投影长度（共识 §4.5 的等价实现——本路网全是单段直线，JavaFX 描边 `contains`
/// 与「点到线距离」等价）。
///
/// 四条确定性/退化口径：
/// - 候选按 `(横向距离, edge, lane)` 取最小 ⇒ 结果与遍历顺序无关（不依赖 `HashMap`
///   迭代序；原版在重叠区是「HashMap 首命中」，不可复现，这里不复制该不确定性）。
/// - **恰好落在两车道公共边界线上的点不属于任何车道**（严格小于的必然结果，原版同）：
///   这类点要么落到同边其它车道（若有带覆盖），要么整体 `None`。
/// - `pos` **不夹**到 `[0, length]`：路网声明长度与几何长度不必相等，里程一律取几何投影。
/// - 纵向超出几何两端的点不会命中（投影 `t` 夹在段内 ⇒ 横向距离随越界量增大）。
///
/// 退化：单点路段视为长度 0 的圆带，命中时 `pos == 0.0`；车道宽 `0`/`NaN`、坐标
/// 非有限、空车道表 → 一律不匹配（不 panic）。
pub fn project_to_lane(net: &Network, x: f64, y: f64) -> Option<(i32, i32, f64)> {
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    let mut edges: Vec<i32> = net.roads.keys().copied().collect();
    edges.sort_unstable();
    let mut best: Option<(LaneKey, f64)> = None;
    for edge in edges {
        let Some(road) = net.roads.get(&edge) else { continue };
        let mut lanes = road.lane_numbers.clone();
        lanes.sort_unstable();
        for lane in lanes {
            let half = lane_half_width(road, lane);
            if !half.is_finite() || half <= 0.0 {
                continue; // 宽度 0 / NaN / 负：一律不匹配
            }
            if road.points.len() < 2 {
                // 退化几何（单点）：没有方向可施加横向偏移，带 = 以该点为心、半径 w/2 的圆
                let Some(&(px, py)) = road.points.first() else { continue };
                let lat = ((x - px).powi(2) + (y - py).powi(2)).sqrt();
                if lat.is_finite() && lat < half {
                    let key = (lat, edge, lane);
                    if best.as_ref().is_none_or(|(k, _)| key < *k) {
                        best = Some((key, 0.0));
                    }
                }
                continue;
            }
            let off = lane_center_offset(road, lane);
            let mut cum = 0.0;
            for pair in road.points.windows(2) {
                let Some((len, nx, ny)) = seg_normal(pair[0], pair[1]) else { continue };
                let a = (pair[0].0 + nx * off, pair[0].1 + ny * off);
                let b = (pair[1].0 + nx * off, pair[1].1 + ny * off);
                let (t, lat) = project_on_segment((x, y), a, b, len);
                if lat.is_finite() && lat < half {
                    let key = (lat, edge, lane);
                    if best.as_ref().is_none_or(|(k, _)| key < *k) {
                        best = Some((key, cum + t * len));
                    }
                }
                cum += len;
            }
        }
    }
    best.map(|((_, edge, lane), pos)| (edge, lane, pos))
}

/// 「这条路上有没有这条车道」—— **全库唯一判据**（TD-52）：判据取 `Road.lane_numbers`
/// （XML 真实出现的 `laneNo` 集合），**不是** `1..=lane_num`（`network.rs:687` 只在个数相等
/// 时才采用 XML 编号 ⇒ 稀疏编号路网上不同答）。消费方：本模块 [`lane_boundary_distance`]、
/// `sim.rs::lane_exists`（三谓词经它）、`vehicle_api`（`lane_on_road` + 投放校验 + 车道边界错误串）。
pub(crate) fn lane_exists(road: &Road, lane: i32) -> bool {
    road.lane_numbers.contains(&lane)
}

/// 里程 `pos` 落在折线的哪一段：`(段起点下标, 段内比例 t)`。
///
/// 与 `sim.rs::interpolate` 同口径：逐段累计里程，命中段内按比例插值；`pos` 超出几何
/// 总长时取最后一段并让 `t > 1`（沿末段外推，不夹到端点）。零长段跳过。
fn segment_at(points: &[(f64, f64)], pos: f64) -> Option<(usize, f64)> {
    let mut remaining = pos.max(0.0);
    let mut last: Option<(usize, f64)> = None;
    for i in 0..points.len().saturating_sub(1) {
        let Some((len, _, _)) = seg_normal(points[i], points[i + 1]) else { continue };
        if remaining <= len {
            return Some((i, remaining / len));
        }
        last = Some((i, remaining / len));
        remaining -= len;
    }
    last
}

/// 车道中心折线上里程 `pos` 处的点（横向偏移按该段自身法向施加）。
///
/// **本函数是全库唯一实现**：`sim.rs::interpolate` 自 T-713（TD-31）起改为本函数的薄封装，
/// 「里程 → 车道中心点」只在 `geom` 维护一处，不再有两份并行副本。
///
/// 退化：单点几何返回该点本身；没有任何可用段（全零长）时返回 `None`，由调用方兜底。
pub(crate) fn lane_point_at(road: &Road, lane: i32, pos: f64) -> Option<(f64, f64)> {
    if road.points.len() < 2 {
        return road.points.first().copied();
    }
    let (i, t) = segment_at(&road.points, pos)?;
    let (a, b) = (road.points[i], road.points[i + 1]);
    let (_, nx, ny) = seg_normal(a, b)?;
    let off = lane_center_offset(road, lane);
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    Some((a.0 + dx * t + nx * off, a.1 + dy * t + ny * off))
}

/// 车道中心折线上里程 `pos` 处**所在段**的纵向方向角 `atan2(Δy, Δx)`（弧度）。
///
/// 源码依据 `simulation/car/sprite/Road.java:88-105`（`calculateSegmentProperties`）：
/// 原版按折线**逐段**算 `atan2(p2.y - p1.y, p2.x - p1.x)` 存进
/// `segmentLongitudinalRadianMap`，车辆取的是「当前所在段」的那一个值
/// （`simulation/car/execute/UpdateVehicleLocation.java:346-360` 的 `throughLane`：
/// 命中 `segmentPos.start <= pos <= segmentPos.end` 的段后 `radian = segmentLongitudinalRadianMap.get(segment)`）。
///
/// 三点口径：
/// - **段**按 [`segment_at`] 选（与 [`lane_point_at`] 同一套「逐段累计里程」判据）⇒ `x`/`y` 与该角度
///   永远出自同一段，横向偏移不参与（原版横向偏移只平移坐标：`throughLane` 里
///   `x += lateralOffset * cos(...)`，`radian` 不变）。
/// - **里程为负**（连接器相位，本实现用负里程表示）⇒ 取**首段**方向：这正是
///   `sim.rs::x_y` 的 `extrapolate_back` 外推坐标所用的同一段（首段），故角与坐标自洽。
/// - **里程越过折线末端** ⇒ 取**末段**方向（[`segment_at`] 沿末段外推）。
///
/// 未实测点（`spec.md` §4.9 U1/U2，票面要求保留标记）：U1「段方向角 vs 相邻采样点位移方向」在本路网
/// （5 条路全是单段直线）不可判别；U2 连接器内的原版角度走连接器弦/贝塞尔逐步方向，本实现没有
/// 连接器形状点，按上面「首段方向」兜底。判别样本：多段折线路上取车辆在**段交界处**的连续两行
/// —— 段方向角在交界处阶跃、位移方向角平滑。
///
/// 退化（不 panic）：单点 / 全零长折线 ⇒ `0.0`（没有方向可谈）；非有限里程按 [`segment_at`] 的
/// 同一路径处理（`pos.max(0.0)` 后仍非有限时取末段）。
pub fn segment_longitudinal_radian(road: &Road, pos: f64) -> f64 {
    if road.points.len() < 2 {
        return 0.0;
    }
    let Some((i, _)) = segment_at(&road.points, pos) else { return 0.0 };
    let (a, b) = (road.points[i], road.points[i + 1]);
    let radian = (b.1 - a.1).atan2(b.0 - a.0);
    if radian.is_finite() { radian } else { 0.0 }
}

/// 路段折线的**几何总长**（米）：逐段 `hypot` 累加。
///
/// 源码依据 `simulation/car/sprite/Road.java:86-105` 的方法 `calculateSegmentProperties`：
/// 原版构造路网时逐段 `p1.distance(p2)` 累加，末行 `this.length = totalLength`
/// （`Road.java:104`）⇒ 原版 `Road.length` 是**几何值**，与 XML 的 `length` 属性无关。
///
/// **TD-38 起本实现与源码同口径**：`network.rs` 解析 `<route>` 时把本函数算出的几何长
/// 写进 `Road.length`（旧口径是 XML `length` 属性值，两者在 road1 差 `0.0075 m`、
/// road5 差 `0.0036 m`）⇒ 现在「`Road::length`」与「本函数对 `road.points` 的返回值」同值；
/// 需要**不依赖上游不变量**的几何长（例如不愿假定解析层一定用了几何长）仍应调用本函数。
///
/// 入参 `points` 是路段折线的顶点切片（`Road::points`）。名字里的 `lane` 是**历史遗留**：
/// 算的是整条 road 的折线长，与具体车道无关；保留旧名是因为它是 grep 锚与文档锚
/// （`geom.rs` 文档、`CODE_WIKI` §8.5、`TECH_DEBT` TD-38 都按这个名字指代）。
///
/// **本函数的消费者**（三处，都是「原版读几何 `Road.length`」的位置）：
/// - 解析层 `Road.length` 的取值 —— `network` 的 `handle_element` 的 `<route>` 分支；
/// - 协议 `laneLength` 属性 —— `lane_api` 的 `lane_attr_value` 分支（交 `round_double`
///   四位舍入）；开放项 O6 实测 11/11 车道吻合、残差 ≤ 3.5e-5（纯四位舍入误差）；
/// - 队列口径的「车道长 − 车里程」（`VehicleDto.getTravelPosRe`；见 `queue_stat.rs`——
///   票 23 起队列口径已从 `result.rs` 搬到独立模块，`result.rs` 只留序列化）。
///
/// 旧口径（`Road.length` 取 XML 属性值）的**真护栏在解析层**：`network.rs` 的
/// `parsed_road_length_is_the_geom_polyline_length`（本路网 road1 属性 `209.24` vs 几何
/// `209.2325`、road5 `150.0` vs `150.0036`）；把解析层的取值退回属性值，它立刻红。
/// 签名收窄成顶点切片后，「误读 `Road::length`」在**编译期**就写不出来 —— 不再依赖测试抓
/// （`lane_api` 的 `lane_length_differs_from_road_length_attribute` 只证明 fixture 自洽，
/// 不代表生产解析口径）。
///
/// **本函数是全库唯一实现**：`lane_api` 曾有同名私有实现（T-801-05 删除、改为委托本函数）
/// 与随之保留的同名薄封装；TD-95 连薄封装一起删掉、调用点直连这里 ⇒ 全库只剩本文件
/// 这一处定义（判据按名字 grep `lane_polyline_len`，`pub fn` 定义点只有本文件）。
/// `network.rs` 只**调用**本函数、不在解析分支就地累加（否则会造出第二份几何口径）。
///
/// 非有限或退化的段（长度 0 / `NaN`）**跳过**：`hypot` 对它们本就贡献 0，显式跳过只是
/// 让 `NaN` 顶点不会把总长污染成 `NaN`（原版 `Point.distance` 遇 NaN 顶点同样给 NaN，
/// 但本路网无此输入；这里取更保守的一侧并在测试里锁住）。
pub fn lane_polyline_len(points: &[(f64, f64)]) -> f64 {
    let mut total = 0.0;
    for pair in points.windows(2) {
        let seg = (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
        if seg.is_finite() {
            total += seg;
        }
    }
    total
}

/// 连接器走廊几何：上游车道末端中心点 → 下游车道起点中心点，返回 `(走廊段, 半宽)`。
///
/// `ponytail:` 原版用 JavaFX 路口多边形 + 最近 `Connection` 绑定；本路网连接器就是两段路
/// 之间的空隙（共识 §4.5，3→4 实测 30.07 m 与声明长度一致），故用直线近似，横向容差取
/// 上游车道半宽。升级路径：若将来路网给出连接器折线，只替换本函数取端点的方式，反解算法不动。
fn corridor_geometry(net: &Network, conn: &Connector) -> Option<(Segment, f64)> {
    let from = net.roads.get(&conn.from_edge)?;
    let to = net.roads.get(&conn.to_edge)?;
    if !lane_exists(from, conn.from_lane) || !lane_exists(to, conn.to_lane) {
        return None;
    }
    let a = lane_point_at(from, conn.from_lane, from.length)?;
    let b = lane_point_at(to, conn.to_lane, 0.0)?;
    let half = {
        let h = lane_half_width(from, conn.from_lane);
        if h > 0.0 { h } else { lane_half_width(to, conn.to_lane) }
    };
    if !half.is_finite() || half <= 0.0 {
        return None;
    }
    Some(((a, b), half))
}

/// 车道中心折线上第 `idx` 个**顶点**（横向偏移按与该顶点相邻的段法向施加）。
///
/// 源码依据 `Road.java:77-83`（`extractPointsMid()`）：`pointsMid[k]` 是边界多边形第 `k` 对顶点的
/// 中点 ⇒ **车道**中心线的采样顶点（不是插值点）。`Connection.extractPath()` 取的四点
/// （`pointsMid[n-2]` / `[n-1]` / `[0]` / `[1]`，`Connection.java:117-125`）就是这种顶点。
///
/// **顶点法向的选择是「选择」而非源码事实**：第 0 个顶点用**出段**（段 0）法向，其余顶点用
/// **入段**（段 `idx-1`）法向 —— 与 [`lane_point_at`] 在 `t = 1` 时取「当前段法向」的口径一致。
/// 源码侧不可判（原版顶点由边界多边形顶点的中点生成，角点处取哪一段取决于上游边界生成方式）；
/// 本路网 5 条路全是单段直线 ⇒ 该选择不可观测。
///
/// 退化为私有：唯一消费者是本文件的 [`connector_endpoint_len`] 与视图投影
/// （[`lane_centerline`] / [`lane_edge_polyline`]），不扩协议面。
///
/// **两条退化分支是防御性的，当前调用方触不到**（`connector_endpoint_len` 已先保证
/// `points.len() ≥ 2` 且只传 `n-2` / `n-1` / `0` / `1`）：`idx >= n ⇒ None` 与单点几何 ⇒ 返回该点。
/// 保留它们是为了让本函数对「将来出现的新调用方」不 panic；**故意不为它们写单测**
/// （测试不可达代码只会制造伪覆盖）。`None` 语义与调用方的回落路径一致（回落 XML 属性 + `[net-warn]`）。
fn lane_vertex_at(road: &Road, lane: i32, idx: usize) -> Option<(f64, f64)> {
    lane_vertex_frame(road, lane, idx).map(|(p, _)| p)
}

/// 车道中心折线上第 `idx` 个顶点，**连同该顶点所用段的单位法向**：`(点, (nx, ny))`。
///
/// [`lane_vertex_at`] 与视图投影（[`lane_centerline`] / [`lane_edge_polyline`]）共用本函数 ⇒
/// 「顶点位置」与「顶点法向」只有一份算术。法向选择与 [`lane_vertex_at`] 的文档同口径
/// （第 0 顶点用出段、其余用入段）。
///
/// 单点几何没有方向可谈 ⇒ 法向返回 `(0.0, 0.0)`（调用方据此得「边界 == 中心线」，
/// 不 panic 也不编造方向）。
fn lane_vertex_frame(road: &Road, lane: i32, idx: usize) -> Option<((f64, f64), (f64, f64))> {
    let n = road.points.len();
    if idx >= n {
        return None;
    }
    if n < 2 {
        return road.points.first().copied().map(|p| (p, (0.0, 0.0)));
    }
    let seg = idx.saturating_sub(1);
    let (a, b) = (road.points[seg], road.points[seg + 1]);
    let (_, nx, ny) = seg_normal(a, b)?;
    let off = lane_center_offset(road, lane);
    let p = road.points[idx];
    Some(((p.0 + nx * off, p.1 + ny * off), (nx, ny)))
}

/// 车道边界相对中心线的哪一侧（`LaneSide::Left` = 车道号减小侧，`Right` = 增大侧）。
///
/// 语义来源同 [`lane_center_offset`]：车道号 1 = 最左、号增则右移 ⇒
/// [`seg_normal`] 的 `(-dy, dx)/len` 指向**右**侧。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum LaneSide {
    Left,
    Right,
}

/// 车道中心折线的**顶点序列**（owned，供只读投影使用）。
///
/// 与 [`lane_point_at`] 的区别：本函数输出**顶点**（`pointsMid` 口径，与
/// [`connector_endpoint_len`] 取端点的方式同源），不按里程插值。长度与 `road.points` 相同。
pub(crate) fn lane_centerline(road: &Road, lane: i32) -> Vec<[f64; 2]> {
    (0..road.points.len())
        .filter_map(|idx| lane_vertex_frame(road, lane, idx).map(|(p, _)| [p.0, p.1]))
        .collect()
}

/// 车道**边界**折线的顶点序列：中心线顶点沿该顶点法向偏移半宽。
///
/// 半宽取 [`lane_half_width`]（与 [`lane_boundary_distance`] 的判据同源）。单点几何的法向是
/// `(0.0, 0.0)` ⇒ 边界与中心线重合（没有方向可施加偏移）。
pub(crate) fn lane_edge_polyline(road: &Road, lane: i32, side: LaneSide) -> Vec<[f64; 2]> {
    let half = lane_half_width(road, lane);
    let sign = match side {
        LaneSide::Left => -1.0,
        LaneSide::Right => 1.0,
    };
    (0..road.points.len())
        .filter_map(|idx| {
            lane_vertex_frame(road, lane, idx).map(|(p, (nx, ny))| {
                [p.0 + nx * sign * half, p.1 + ny * sign * half]
            })
        })
        .collect()
}

/// 二次 Bezier 上参数 `t` 处的点 —— **全模块唯一的取点实现**。
///
/// 两个消费者共用本函数：显示折线采样（[`connector_curve`] 按 `i/10` 取 11 点，让端点精确
/// 落在 `t = 1` 上）与长度积分（[`quadratic_bezier_len`] 按 `t += 0.1` 累加，源码伪影见该
/// 函数文档）。**两者只是采样策略不同，取点公式必须同源**：本文件开头定的单一来源纪律
/// （方向/法向算术与退化判据只维护一处）对这条公式同样适用 —— 抄两份的话，改一处漏一处
/// 就会让显示折线与长度口径悄悄分叉。
fn bezier_point_at(p0: (f64, f64), ctrl: (f64, f64), p2: (f64, f64), t: f64) -> (f64, f64) {
    let u = 1.0 - t;
    (
        u * u * p0.0 + 2.0 * u * t * ctrl.0 + t * t * p2.0,
        u * u * p0.1 + 2.0 * u * t * ctrl.1 + t * t * p2.1,
    )
}

/// 两向量夹角（度，值域 `[0,180]`）—— 复刻 JavaFX `Point2D.angle` 的**语义**。
///
/// **已实测验证，不是推定**（2026-12-10，批次 27 审核轮）：JavaFX 8 的 `Point2D` 就在本机
/// `D:\Desktop\ai-course\jre\lib\ext\jfxrt.jar`，可用 `jjs <script.js>`（Nashorn，脚本路径是
/// **位置参数**、不是 `-cp`）直接调用 —— 探针输出：值域 `[0,180]`、顺/逆时针**同值**、
/// **180° 精确返回 180**（⇒ 原版 `> 175°` 掉头分支真实可达），且
/// 0°/5°/24.37°/45°/90°/133.85°/170°/176°/180°
/// 九个角度与本节 `acos` 归一化点积**逐位相同**。`vector_angle_deg_matches_javafx_point2d_angle`
/// 把其中一个锚点（`(1,1)` vs `(−1,0.02)` ⇒ `133.8542371618249`）固化成回归测试。
///
/// 退化：任一向量零长/非有限 ⇒ `None`（无方向可谈，交调用方回落）。
fn vector_angle_deg(u: (f64, f64), v: (f64, f64)) -> Option<f64> {
    let nu = (u.0 * u.0 + u.1 * u.1).sqrt();
    let nv = (v.0 * v.0 + v.1 * v.1).sqrt();
    if !nu.is_finite() || !nv.is_finite() || nu <= 0.0 || nv <= 0.0 {
        return None;
    }
    let val = ((u.0 * v.0 + u.1 * v.1) / (nu * nv)).clamp(-1.0, 1.0);
    let deg = val.acos().to_degrees();
    deg.is_finite().then_some(deg)
}

/// `QuadraticBezierUtils.calculateThirdPoint`：`>175°` 分支的控制点。
///
/// 源码依据 `QuadraticBezierUtils.java:12-20`：两端点连线中点，沿其法向偏 `√3/2` 倍弦长
/// ⇒ 得到以两点为底边的等边三角形顶点，用二次 Bezier 逼近平角掉头。
/// **本路网无掉头连接器 ⇒ 该分支不可达**，但分支本身是源码事实（`Connection.java:133-137`），
/// 照抄并由合成 fixture 覆盖（不写「不可达 ⇒ 跳过」）。
fn third_point(p1: (f64, f64), p2: (f64, f64)) -> (f64, f64) {
    (
        (p1.0 + p2.0) / 2.0 + 3.0_f64.sqrt() * (p1.1 - p2.1) / 2.0,
        (p1.1 + p2.1) / 2.0 + 3.0_f64.sqrt() * (p2.0 - p1.0) / 2.0,
    )
}

/// `QuadraticBezierUtils.computeIntersection`：`10°–175°` 分支的控制点。
///
/// 源码依据 `QuadraticBezierUtils.java:22-38`：求「上游车道轴线」`(p1,p2)` 与「下游车道轴线」
/// `(q1,q2)` 的交点。`|denominator| < 1e-8` 时**退化返回两端点中点**（源码即
/// `p2.midpoint(q1)` = `fromEnd` 与 `toStart` 的中点）—— 这是**源码的守卫**，不是本实现的补充。
fn axis_intersection(
    p1: (f64, f64),
    p2: (f64, f64),
    q1: (f64, f64),
    q2: (f64, f64),
) -> (f64, f64) {
    let den = (p1.0 - p2.0) * (q1.1 - q2.1) - (p1.1 - p2.1) * (q1.0 - q2.0);
    if den.abs() < 1.0e-8 {
        return ((p2.0 + q1.0) / 2.0, (p2.1 + q1.1) / 2.0);
    }
    let pp = p1.0 * p2.1 - p1.1 * p2.0;
    let qq = q1.0 * q2.1 - q1.1 * q2.0;
    (
        (pp * (q1.0 - q2.0) - (p1.0 - p2.0) * qq) / den,
        (pp * (q1.1 - q2.1) - (p1.1 - p2.1) * qq) / den,
    )
}

/// 二次 Bezier 弧长 —— 逐字复刻 `QuadraticBezierUtils.bezierLength(..., endT = 1.0)`。
///
/// 源码依据 `QuadraticBezierUtils.java:40-50`：**`dt = 0.1` 等参数折线**，不是解析弧长。
/// 两个必须照抄的细节：
/// 1. `t += dt` 的浮点累加使 `t` 序列为 `0.0, 0.1, …, 0.9999999999999999`，后者仍 `< 1.0`
///    ⇒ **实际采 11 个点**（末段被覆盖，只丢末端 1e-16 的残差）；写成 `0..10` 只跑 10 段
///    ⇒ 丢掉 `[0.9, 1]` 那一段，本连接器上少 **4.006 m**（末段占全长 10.1%，实测
///    `seg#9 = 3.9751 m`、`seg#10 = 4.0061 m`；丢末段后长度 35.5196 ≠ 39.5258）。
/// 2. 折线的欠采样误差**留在值里**：本连接器上比 2 万段参考值**短 0.002980 m**（0.0075%）。
///    这是**源码伪影，照抄**，不「修正」为精确弧长。
///
/// 与源码的已知非同一性均 **≤ 1 ulp**（远低于 1e-6 验收容差）：`Math.pow(1-t, 2.0)` → `u * u`
/// （同为正确舍入）；`Point2D.distance` 的 `sqrt(dx²+dy²)` 形态保留（与 [`seg_normal`] 同源）。
fn quadratic_bezier_len(p0: (f64, f64), ctrl: (f64, f64), p2: (f64, f64)) -> f64 {
    // 取点公式走 [`bezier_point_at`]（唯一实现）：这里只保留「`t += 0.1` 累加」这一采样策略。
    let point_at = |t: f64| -> (f64, f64) { bezier_point_at(p0, ctrl, p2, t) };
    let mut total = 0.0;
    let mut prev = point_at(0.0);
    let mut t = 0.0;
    while t < 1.0 {
        let curr = point_at(t);
        let (dx, dy) = (curr.0 - prev.0, curr.1 - prev.1);
        total += (dx * dx + dy * dy).sqrt();
        prev = curr;
        t += 0.1;
    }
    total
}

/// 连接器长度：**按端点夹角三分的原版口径**（米）。
///
/// 源码依据 `Connection.java:114-145`（`extractPath()`）——原版 `Connection.length` 既不取 XML
/// `length` 属性、也不取 `<shape>` 折线（`:75-97` 构造函数一次都没读它们），而是运行时现算：
///
/// | 端点夹角 `angle` | `length` |
/// |---|---|
/// | `< 10°` | `fromEnd.distance(toStart)`（端点直线，`:132`） |
/// | `> 175°` | `bezierLength(fromEnd, calculateThirdPoint(fromEnd, toStart), toStart)`（`:137`） |
/// | 其余（含 `== 10` / `== 175`） | `bezierLength(fromEnd, computeIntersection(fromStart, fromEnd, toStart, toEnd), toStart)`（`:142`） |
///
/// `angle` = **上游车道末段方向** `(pointsMid[n-1] - pointsMid[n-2])` 与**下游车道首段方向**
/// `(pointsMid[1] - pointsMid[0])` 的夹角（`:120-126`）——注意**不是**弦方向；批次 26 曾用
/// 「弦方向 vs 上游路段末段方向」的错口径得出 12.22°，原版口径真值是 24.37°。
///
/// **端点口径的取舍（有意为之，勿「统一」）**：弦端点（`< 10°` 分支的返回值，也是 Bezier 分支的
/// **曲线端点**）沿用 TD-118 的 [`lane_point_at`] 取法，使本路网 8 条非 Bezier 连接器的长度
/// **逐位不变** ⇒ 破 G1 的改动面收敛到 `5→2` 一条；**方向点与控制点**（求夹角、求轴线交点、
/// 掉头第三点）走 [`lane_vertex_at`] 顶点口径（与 `pointsMid` 一一对应）。
///
/// **前置条件**：两套取法「几乎同位」隐式依赖 `Road.length == 折线几何长`（TD-38 起成立）。
/// 该前提被违反时偏差也不是零 —— 实测 20 万条 2–7 顶点随机折线：`lane_point_at(length)` 有 32%
/// 走的是 `segment_at` 的 `t > 1` 沿末段外推分支（不是 `t = 1`），偏差上限 **8.2e-13 m**（2.1 km 路）。
/// ⇒ 二者**不是「等价」**，只是「差异在 1e-12 量级」，本路网单段几何下差异为 0。
///
/// **只做纯几何**：返回 `None`（引用的边/车道不存在、车道几何不足两个顶点、走廊退化、坐标非
/// 有限、长度非正）交调用方决定回落策略 —— 解析层（`network.rs::resolve_connector_lengths`）
/// 才负责「`None` ⇒ 回落 XML 属性 + `[net-warn]` 诊断」。
///
/// **不解析 `<shape>`**（原版不用它算长度；`Connection` 里 `<shape>` 是死字段）。
pub fn connector_endpoint_len(net: &Network, conn: &Connector) -> Option<f64> {
    let ep = connector_endpoints(net, conn)?;
    let len = match ep.control {
        None => ep.chord,
        Some(ctrl) => quadratic_bezier_len(ep.a, ctrl, ep.b),
    };
    if !len.is_finite() || len <= 0.0 {
        return None;
    }
    Some(len)
}

/// 连接器的**端点帧**：弦端点 + 夹角 + 控制点（`< 10°` 分支无控制点）。
///
/// 抽出来是为了让 [`connector_endpoint_len`]（内核长度）与 [`connector_curve`]（只读投影的
/// 显示折线）**共用同一套端点/夹角/控制点算术**：显示折线的端点必须与内核认定的连接器端点
/// 逐位一致，否则画面上车会在车道接缝处跳变。
#[derive(Debug, Clone, Copy)]
struct ConnectorEndpoints {
    /// 上游车道末端中心点（弦起点，也是 Bezier 曲线端点）。
    a: (f64, f64),
    /// 下游车道起点中心点（弦终点，也是 Bezier 曲线端点）。
    b: (f64, f64),
    /// `a` → `b` 的弦长。
    chord: f64,
    /// `< 10°` 分支为 `None`（直线连接），其余分支为二次 Bezier 控制点。
    control: Option<(f64, f64)>,
}

fn connector_endpoints(net: &Network, conn: &Connector) -> Option<ConnectorEndpoints> {
    let from = net.roads.get(&conn.from_edge)?;
    let to = net.roads.get(&conn.to_edge)?;
    if !lane_exists(from, conn.from_lane) || !lane_exists(to, conn.to_lane) {
        return None;
    }
    let a = lane_point_at(from, conn.from_lane, from.length)?;
    let b = lane_point_at(to, conn.to_lane, 0.0)?;
    let (chord, _, _) = seg_normal(a, b)?;
    let (nf, nt) = (from.points.len(), to.points.len());
    if nf < 2 || nt < 2 {
        return None;
    }
    let fs = lane_vertex_at(from, conn.from_lane, nf - 2)?;
    let fe = lane_vertex_at(from, conn.from_lane, nf - 1)?;
    let ts = lane_vertex_at(to, conn.to_lane, 0)?;
    let te = lane_vertex_at(to, conn.to_lane, 1)?;
    let angle = vector_angle_deg((fe.0 - fs.0, fe.1 - fs.1), (te.0 - ts.0, te.1 - ts.1))?;
    let control = if angle < 10.0 {
        None
    } else if angle > 175.0 {
        Some(third_point(fe, ts))
    } else {
        Some(axis_intersection(fs, fe, ts, te))
    };
    Some(ConnectorEndpoints {
        a,
        b,
        chord,
        control,
    })
}

/// 连接器的**显示折线**：`(顶点序列, 控制点)`，与内核 [`connector_endpoint_len`] 同源。
///
/// - `< 10°` 分支：两个端点（直线连接），控制点 `None`；
/// - 其余分支：二次 Bezier 按 `t = i/10` 采 11 个点（含两端点），控制点 `Some`。
///
/// **端点与内核逐位一致**：`a` / `b` 就是 [`connector_endpoint_len`] 用来量长度的同两个点
/// （`lane_point_at(from, from.length)` / `lane_point_at(to, 0.0)`）⇒ 消费者把车辆在
/// 连接器相位（`pos < 0`）按本折线插值时，接缝处不会跳变。
///
/// **采样点数不进长度**：长度只由 [`quadratic_bezier_len`] 的 `t += 0.1` 累加口径决定
/// （源码伪影，见其文档）；这里按 `i/10` 取点只为端点精确落在 `t = 1`。
///
/// 退化（引用的边/车道不存在、几何不足两顶点、坐标非有限、弦退化）⇒ `None`，交调用方回落
/// （投影侧的做法是整条连接器不带折线，而不是画一条假的直线）。
pub(crate) fn connector_curve(
    net: &Network,
    conn: &Connector,
) -> Option<(Vec<[f64; 2]>, Option<[f64; 2]>)> {
    let ep = connector_endpoints(net, conn)?;
    let path: Vec<[f64; 2]> = match ep.control {
        None => vec![[ep.a.0, ep.a.1], [ep.b.0, ep.b.1]],
        Some(ctrl) => (0..=10)
            .map(|i| {
                let p = bezier_point_at(ep.a, ctrl, ep.b, i as f64 / 10.0);
                [p.0, p.1]
            })
            .collect(),
    };
    if path.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
        return None;
    }
    Some((path, ep.control.map(|c| [c.0, c.1])))
}



/// 点 → 连接器落位：返回命中的连接器与走廊进度（米，夹在 `[0, conn.length]`）。
///
/// 源码依据 `ChangeVehicleState.addVehicleXY` / `moveVehicleToXY` 的「车道全部未命中 →
/// 试路口多边形 → 建 transfer 车并绑最近 `Connection`」（research §2.20）；本实现用
/// 走廊直线近似（见 [`corridor_geometry`] 的 `ponytail:` 说明）。
///
/// **调用顺序约定**：先 [`project_to_lane`]，未命中再调本函数（原版语义即「所有车道都
/// 不匹配才试路口」）。候选按 `(横向距离, from_edge, from_lane, to_edge, to_lane)` 取最小
/// ⇒ 与 `net.connectors` 的元素顺序无关；连接器引用的边/车道不存在、走廊退化、坐标非
/// 有限 → 不命中（不 panic）。
///
/// `progress` 是沿走廊的投影长度；调用方按 `pos = progress - conn.length` 落位（共识 §4.7）。
pub fn project_to_connector(net: &Network, x: f64, y: f64) -> Option<(&Connector, f64)> {
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    let mut best: Option<(ConnKey, &Connector, f64)> = None;
    for conn in &net.connectors {
        let Some(((a, b), half)) = corridor_geometry(net, conn) else { continue };
        let Some((len, _, _)) = seg_normal(a, b) else { continue };
        let (t, lat) = project_on_segment((x, y), a, b, len);
        if !lat.is_finite() || lat > half {
            continue;
        }
        let key = (lat, conn.from_edge, conn.from_lane, conn.to_edge, conn.to_lane);
        if best.as_ref().is_none_or(|(k, _, _)| key < *k) {
            best = Some((key, conn, (t * len).min(conn.length)));
        }
    }
    best.map(|(_, conn, progress)| (conn, progress))
}

/// 车道的三条边界线口径，对应 `getSingleVehicleDistanceToLaneLeft` /
/// `…Right` / `…Center`（`Road.getLeft|Right|CenterSegmentPointsByPosition`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LaneBoundary {
    /// 车道号减小侧（车道号 1 = 最左 ⇒ 左边界是横向偏移更小的一侧）
    Left,
    /// 车道号增大侧
    Right,
    /// 车道中心线
    Center,
}

/// 点到直线（过 `a`、`b` 的无限长直线）的垂距；`a == b` 退化为欧氏点距。
///
/// 源码依据 `Road.distanceToLine`（`|Ax+By+C| / |AB|`，退化时用点距）：注意这里**不是**
/// 点到线段距离——车辆与目标车道沿程错位时按斜距算（research §2.15 的连带含义 2）。
fn distance_to_line(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    if !len2.is_finite() || len2 <= 1e-18 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    ((dx * (p.1 - a.1) - dy * (p.0 - a.0)).abs()) / len2.sqrt()
}

/// 车道边界线在里程 `pos` 所在几何段上的两个端点（已加横向偏移 `shift`）。
/// 单点退化几何返回同一个点两次（于是距离退化为欧氏点距）。
fn boundary_line(road: &Road, shift: f64, pos: f64) -> Option<Segment> {
    if road.points.len() < 2 {
        let p = road.points.first().copied()?;
        return Some((p, p));
    }
    let (i, _) = segment_at(&road.points, pos)?;
    let (a, b) = (road.points[i], road.points[i + 1]);
    let (_, nx, ny) = seg_normal(a, b)?;
    Some(((a.0 + nx * shift, a.1 + ny * shift), (b.0 + nx * shift, b.1 + ny * shift)))
}

/// 车辆当前点 `(x, y)` 到**目标车道**在车辆里程 `pos` 处左/右/中心边界线的垂距。
///
/// 源码依据 `VehicleValueRetrieval.getSingleVehicleDistanceToLane{Left,Right,Center}` →
/// `Road.getLeft|Right|CenterSegmentPointsByPosition` + `Road.distanceToLine`：分段位置用
/// **本车**的纵向里程（不是目标车道上某辆车的坐标），三个口径互相独立。
///
/// 车道号不在该路段、或任一入参非有限 → `None`（错误串由调用方抛，对应
/// `车辆所在路段{edge}中不存在车道{lane}`）。连接器相位（`isTransfer`）的 `-1.0` 由调用方
/// 判断，不进本函数。单点退化路段退化为欧氏点距（不 panic）。
pub fn lane_boundary_distance(
    road: &Road,
    lane: i32,
    pos: f64,
    x: f64,
    y: f64,
    boundary: LaneBoundary,
) -> Option<f64> {
    if !lane_exists(road, lane) {
        return None;
    }
    if !pos.is_finite() || !x.is_finite() || !y.is_finite() {
        return None;
    }
    let center = lane_center_offset(road, lane);
    let half = lane_half_width(road, lane);
    let shift = match boundary {
        LaneBoundary::Left => center - half,
        LaneBoundary::Right => center + half,
        LaneBoundary::Center => center,
    };
    let (a, b) = boundary_line(road, shift, pos)?;
    Some(distance_to_line((x, y), a, b))
}

/// 车辆前方 `distance` 内的**既有折线顶点**（车道中心线，`z` 恒 `0.0`）。
///
/// 源码依据 `Road.getSegment3DPointsByPositionInterval`（research §2.18）：只收
/// 「段起点 ≥ 车辆位置 `pos`」的段起点顶点，不按 `distance` 定步长重采样、不跨路段、
/// 不含车辆自身；某段跨过窗口末端（`pos + distance`）时补 1 个该处的点后停止。
///
/// **本路网恒空**（假设 A1）：每条路只有 1 个几何段，`段起点 = 0 >= pos` 只有 `pos <= 0`
/// 才成立，故 `pos > 0` 一律返回 `[]`。这是源码事实，不是缺口——照抄语义，不「改进」成
/// 重采样，将来换多段路网自然正确。
///
/// 退化：`distance <= 0`（错误串由调用方抛 `获取失败：前瞻距离必须大于0`）、任一入参
/// 非有限、单点路段 → 返回空表，不 panic。
pub fn forward_path_points(road: &Road, lane: i32, pos: f64, distance: f64) -> Vec<[f64; 3]> {
    let mut out = Vec::new();
    if !pos.is_finite() || !distance.is_finite() || distance <= 0.0 || road.points.len() < 2 {
        return out;
    }
    let off = lane_center_offset(road, lane);
    let (start, end) = (pos, pos + distance);
    let mut cum = 0.0;
    for pair in road.points.windows(2) {
        let Some((len, nx, ny)) = seg_normal(pair[0], pair[1]) else { continue };
        let (seg_start, seg_end) = (cum, cum + len);
        if seg_start >= start {
            if seg_end <= end {
                out.push([pair[0].0 + nx * off, pair[0].1 + ny * off, 0.0]);
            } else {
                // 跨过窗口末端：补末端处的点（按该段自身法向施加偏移）后停止
                let (dx, dy) = (pair[1].0 - pair[0].0, pair[1].1 - pair[0].1);
                let t = (end - seg_start) / len;
                out.push([pair[0].0 + dx * t + nx * off, pair[0].1 + dy * t + ny * off, 0.0]);
                break;
            }
        } else if seg_end > end {
            break; // 本段起点在车辆之前且已越过窗口末端 → 窗口内再无段起点
        }
        cum = seg_end;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{ConnKind, Connector, Road};

    /// 合成路：沿 +x 的两点直线，`lanes` 条 `width` 米宽车道（车道号 1..=lanes，
    /// 1 = 最左），声明长度 `length`（可与几何长度不等）。
    fn straight_road(edge: i32, x0: f64, x1: f64, length: f64, lanes: usize, width: f64) -> Road {
        let n = lanes as i32;
        Road {
            edge,
            length,
            lane_num: lanes,
            width: width * lanes as f64,
            points: vec![(x0, 0.0), (x1, 0.0)],
            lane_widths: vec![width; lanes],
            lane_numbers: (1..=n).collect(),
            lanes: Vec::new(),
            speed_limit: 30.0,
            name: String::new(),
        }
    }

    /// 合成路网：把若干条路塞进 `Network`（连接器留空，供 `project_to_lane` 用）。
    fn network(roads: Vec<Road>) -> Network {
        let mut net = Network::default();
        for r in roads {
            net.roads.insert(r.edge, r);
        }
        net
    }

    /// 合成连接器：`from_edge/from_lane → to_edge/to_lane`，声明长度 `length`。
    fn connector(from: (i32, i32), to: (i32, i32), length: f64) -> Connector {
        Connector {
            from_edge: from.0,
            from_lane: from.1,
            to_edge: to.0,
            to_lane: to.1,
            node_id: 1,
            speed: 20.0,
            length,
            link_index: 0,
            kind: ConnKind::Connection,
        }
    }

    /// 「两段路 + 30 m 空隙」的合成路网：edge1 在 x∈[0,100]、edge2 在 x∈[130,230]，
    /// 车道 2 中心 y = +1.75，于是连接器走廊就是 y = 1.75、x∈[100,130] 的直线。
    fn ramp_network(connectors: Vec<Connector>) -> Network {
        let mut net = network(vec![
            straight_road(1, 0.0, 100.0, 100.0, 2, 3.5),
            straight_road(2, 130.0, 230.0, 100.0, 2, 3.5),
        ]);
        net.connectors = connectors;
        net
    }

    // ---------------- 前方路径点 ----------------
    //
    // 语义（共识 §1.2 #18）：只收「段的起点 ≥ 车辆位置」的折线顶点，不重采样、不跨路段、
    // 不含车辆自身。期望点按「车道中心点 = 段起点 + 段法向 × 偏移」手算。

    /// 单段路（本路网每条路只有 1 段，假设 A1）：`pos > 0` 恒空；`pos <= 0` 且
    /// `distance >= length` 恰好给出 1 个顶点。工单 §6.6。
    #[test]
    fn forward_path_points_on_single_segment_road() {
        let road = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        // pos > 0：段的起点（0）不满足「段起点 >= 车辆位置」→ 空
        assert!(forward_path_points(&road, 1, 30.0, 100.0).is_empty());
        // pos = 0 且 distance >= 长度 → 恰 1 个点：车道 1 中心（y = −1.75）
        let pts = forward_path_points(&road, 1, 0.0, 100.0);
        assert_eq!(pts.len(), 1, "pts={pts:?}");
        assert!((pts[0][0] - 0.0).abs() < 1e-9 && (pts[0][1] + 1.75).abs() < 1e-9, "pts={pts:?}");
        assert_eq!(pts[0][2], 0.0, "z 恒 0.0（本路网不解析高度）");
        // 前瞻距离超过路段长度仍然只给这 1 个顶点（不在 pos+distance 处补点）
        assert_eq!(forward_path_points(&road, 1, 0.0, 500.0).len(), 1);
    }

    /// 多段路（合成）：收窗口内的既有顶点；跨过窗口末端时补 1 个点后停止。
    #[test]
    fn forward_path_points_collects_vertices_then_one_crossing_point() {
        let mut road = straight_road(1, 0.0, 200.0, 200.0, 2, 3.5);
        road.points = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)];
        // 车辆在 pos = 10（第 1 段内），窗口 [10, 210]：第 2 段（起 100、止 200）整段落入
        // ⇒ 收它的起点顶点：车道 2（偏移 +1.75，第 2 段法向 = (−1, 0)）→ (98.25, 0)
        let pts = forward_path_points(&road, 2, 10.0, 200.0);
        assert_eq!(pts.len(), 1, "pts={pts:?}");
        assert!((pts[0][0] - 98.25).abs() < 1e-9 && pts[0][1].abs() < 1e-9, "pts={pts:?}");
        // 窗口 [10, 160] 跨过第 2 段末端：补窗口末端处的点（段内 60% → (98.25, 60)）后停止
        let pts = forward_path_points(&road, 2, 10.0, 150.0);
        assert_eq!(pts.len(), 1, "pts={pts:?}");
        assert!((pts[0][0] - 98.25).abs() < 1e-9 && (pts[0][1] - 60.0).abs() < 1e-9, "pts={pts:?}");
    }

    /// 真实路网抽样（**默认跳过**）：几何模块是路网适配器，合成 fixture 只编码了我们对格式
    /// 的想象，必须再用真实样本证伪一次。设 `GEOM_REAL_NET=<路网.xml>` 时执行（非仿真开关，故不用 `LS_` 前缀）：
    /// 每条路每条车道的里程中点必须反解回**同一条**路段车道（自身一致性）。
    #[test]
    fn real_network_lane_midpoints_project_back_to_themselves() {
        let Ok(path) = std::env::var("GEOM_REAL_NET") else { return };
        let text = std::fs::read_to_string(&path).expect("读路网文件");
        let net = crate::network::parse_network_text(&text).expect("路网可解析");
        let mut checked = 0;
        let mut edges: Vec<i32> = net.roads.keys().copied().collect();
        edges.sort_unstable();
        for edge in edges {
            let road = &net.roads[&edge];
            let mut lanes = road.lane_numbers.clone();
            lanes.sort_unstable();
            for lane in lanes {
                let (x, y) = lane_point_at(road, lane, road.length / 2.0).expect("有几何");
                let got = project_to_lane(&net, x, y).expect("路网内点必命中");
                assert_eq!((got.0, got.1), (edge, lane), "lane center of {edge}/{lane} maps to {got:?}");
                assert!((got.2 - road.length / 2.0).abs() < 1e-6, "pos={} expect={}", got.2, road.length / 2.0);
                checked += 1;
            }
        }
        assert!(checked > 0, "路网里应至少有一条车道");
        eprintln!("[geom] 真实路网反解自一致：{checked} 条车道中点全部回到自身");
    }

    /// 反例：`distance <= 0` → 空（错误串由调用方抛）；非有限入参、单点退化几何 → 空。
    #[test]
    fn forward_path_points_rejects_non_positive_distance_and_degenerate_input() {
        let road = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        assert!(forward_path_points(&road, 1, 0.0, 0.0).is_empty());
        assert!(forward_path_points(&road, 1, 0.0, -5.0).is_empty());
        assert!(forward_path_points(&road, 1, f64::NAN, 100.0).is_empty());
        assert!(forward_path_points(&road, 1, 0.0, f64::NAN).is_empty());
        assert!(forward_path_points(&road, 1, 0.0, f64::INFINITY).is_empty());
        let mut single = straight_road(1, 10.0, 10.0, 100.0, 2, 3.5);
        single.points = vec![(10.0, 20.0)];
        assert!(forward_path_points(&single, 1, 0.0, 100.0).is_empty());
    }

    // ---------------- 路段段方向角（`radian` 列的唯一来源） ----------------
    //
    // 期望值是**手算的方向角**（不是拿实现重算）：沿 +x 的段 ⇒ `0.0`；沿 +y 的段 ⇒ `π/2`；
    // 沿 −x 的段 ⇒ `π`（`atan2(0, -1)`）。依据 `Road.calculateSegmentProperties` 的
    // `atan2(p2.y - p1.y, p2.x - p1.x)`（`simulation/car/sprite/Road.java:99`）。

    /// 多段折线：角度按**里程所在段**取，段交界处阶跃（`spec.md` §4.9 U1 的判别样本形态）。
    ///
    /// 折线 `(0,0) → (100,0) → (100,100)`：第 1 段沿 +x（角 0）、第 2 段沿 +y（角 π/2）。
    /// 可失败性：恒取首段 ⇒ `pos=150` 得 0.0 ⇒ 红；取「相邻采样点位移方向」而把横向偏移算进去 ⇒
    /// 车道 2（偏移 +1.75）在该折线上的角仍应不变 ⇒ 该口径只有在偏移参与时才红。
    #[test]
    fn segment_longitudinal_radian_follows_the_segment_of_the_position() {
        let mut road = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        road.points = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)];
        let half_pi = std::f64::consts::FRAC_PI_2;
        for (pos, expect) in [
            (0.0, 0.0),       // 第 1 段起点
            (50.0, 0.0),      // 第 1 段内（沿 +x）
            (100.0, 0.0),     // 交界处：`segment_at` 判据是 `remaining <= len` ⇒ 归第 1 段（起点侧，闭）
            (100.5, half_pi), // 第 2 段内（沿 +y）
            (150.0, half_pi),
            (999.0, half_pi), // 越过末端 ⇒ 沿末段外推，角仍是末段方向
        ] {
            let got = segment_longitudinal_radian(&road, pos);
            assert!((got - expect).abs() < 1e-12, "pos={pos} got={got} expect={expect}");
        }
    }

    /// 负里程（连接器相位）= **首段**方向，与 `sim::x_y` 的向后外推所用段一致（自洽性）。
    /// 单点 / 空几何 / 非有限里程不得 panic。
    ///
    /// 可失败性：负里程取末段方向 ⇒ 首条断言红（本 fixture 首末段方向不同）。
    #[test]
    fn segment_longitudinal_radian_handles_negative_and_degenerate_positions() {
        let mut road = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        road.points = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)];
        assert_eq!(
            segment_longitudinal_radian(&road, -30.0),
            0.0,
            "连接器相位（负里程）必须取首段方向（与 extrapolate_back 同段）"
        );
        assert_eq!(segment_longitudinal_radian(&road, f64::NEG_INFINITY), 0.0);

        // 单点几何：没有方向可谈 ⇒ 0.0（不 panic）
        let mut single = straight_road(1, 10.0, 10.0, 100.0, 2, 3.5);
        single.points = vec![(10.0, 20.0)];
        assert_eq!(segment_longitudinal_radian(&single, 0.0), 0.0);
        // 全零长折线（重复点）⇒ 0.0，不是 NaN
        let mut zero = straight_road(1, 0.0, 0.0, 100.0, 2, 3.5);
        zero.points = vec![(5.0, 5.0), (5.0, 5.0)];
        assert_eq!(segment_longitudinal_radian(&zero, 0.0), 0.0);
    }

    // ---------------- 折线几何总长（`laneLength` 与队列口径共用） ----------------

    /// 两点直线：长度 = 两端距离；折线：逐段累加（**手算**：3-4-5 勾股 + 4）。
    ///
    /// 可失败性：把 `hypot(dx, dy)` 写成 `dx.abs() + dy.abs()`（曼哈顿距离）⇒ 折线的 9 变
    /// 11 ⇒ 红；循环里只累加首段 ⇒ 9 变 5 ⇒ 红。（入参收窄成顶点切片后 `Road::length`
    /// 已不在本函数的输入面上，「读属性值 ⇒ 红」这条结构性失效，不再作为可失败项。）
    #[test]
    fn lane_polyline_len_is_the_geometric_polyline_length() {
        // 单段：(0,0) → (3,4) ⇒ 5
        let rect = straight_road(1, 0.0, 3.0, 4.0, 1, 3.5); // 注意 straight_road 造的是直线，下面直接改几何
        let mut single = rect.clone();
        single.points = vec![(0.0, 0.0), (3.0, 4.0)];
        assert!((lane_polyline_len(&single.points) - 5.0).abs() < 1e-12);

        // 折线：(0,0) → (3,4) → (3,8) ⇒ 5 + 4 = 9
        let mut poly = rect;
        poly.points = vec![(0.0, 0.0), (3.0, 4.0), (3.0, 8.0)];
        assert!((lane_polyline_len(&poly.points) - 9.0).abs() < 1e-12, "折线长必须是 5 + 4 = 9");
    }

    /// 退化与坏输入：单点 / 空几何 ⇒ `0.0`；含 `NaN` 顶点的段**跳过**（不得污染成 `NaN`）。
    ///
    /// 可失败性：把跳过分支写成无条件 `total += seg` ⇒ 第三条断言红（总长变 NaN）。
    #[test]
    fn lane_polyline_len_survives_degenerate_geometry() {
        let mut road = straight_road(1, 0.0, 10.0, 10.0, 1, 3.5);
        road.points = vec![(5.0, 5.0)];
        assert_eq!(lane_polyline_len(&road.points), 0.0, "单点几何 ⇒ 0.0");
        road.points.clear();
        assert_eq!(lane_polyline_len(&road.points), 0.0, "空几何 ⇒ 0.0");
        road.points = vec![(0.0, 0.0), (f64::NAN, 0.0), (30.0, 0.0)];
        let len = lane_polyline_len(&road.points);
        assert!(len.is_finite(), "含 NaN 顶点的段必须跳过，长度不得是 NaN：{len}");
        // 两条段都接触 NaN 顶点 ⇒ 都跳过 ⇒ 总长 0（不是 30：`hypot(30 - NaN, 0)` 也是 NaN）
        assert_eq!(len, 0.0, "接触 NaN 顶点的段全部跳过 ⇒ 0.0，且有限");
    }

    //
    // 语义（共识 §1.2 #15–#17）：取**车辆自身**里程处的目标车道边界分段，再对车辆当前点
    // 求点到直线垂距；期望值全部按「车道中心 = 偏移、边界 = 中心 ± 宽/2」手算。

    /// 居中车辆查本车道：中心 0.0、左右各 1.75（容差 1e-9）。工单 §6.4。
    #[test]
    fn lane_boundary_distance_of_own_lane_is_half_width() {
        let road = straight_road(2, 0.0, 100.0, 100.0, 3, 3.5);
        // 车道 2 是中间车道：中心偏移 0.0；车辆在 (50, 0) 即其中心线上
        for (boundary, expect) in [
            (LaneBoundary::Center, 0.0),
            (LaneBoundary::Left, 1.75),
            (LaneBoundary::Right, 1.75),
        ] {
            let d = lane_boundary_distance(&road, 2, 50.0, 50.0, 0.0, boundary)
                .expect("本路段有该车道");
            assert!((d - expect).abs() < 1e-9, "{boundary:?} d={d}");
        }
    }

    /// 查询**别**的车道：分段位置用本车里程、距离是对该车道边界线的垂距。
    /// 车辆在车道 2 中心（y=0）查车道 1（中心 −3.5）⇒ 中心 3.5、左 5.25（路外沿）、右 1.75。
    /// 这同时锁住左右符号约定（车道号 1 = 最左 ⇒ 左边界是偏移更小侧）。
    #[test]
    fn lane_boundary_distance_uses_vehicle_position_and_side_sign() {
        let road = straight_road(2, 0.0, 100.0, 100.0, 3, 3.5);
        for (boundary, expect) in [
            (LaneBoundary::Center, 3.5),
            (LaneBoundary::Left, 5.25),
            (LaneBoundary::Right, 1.75),
        ] {
            let d = lane_boundary_distance(&road, 1, 50.0, 50.0, 0.0, boundary)
                .expect("本路段有该车道");
            assert!((d - expect).abs() < 1e-9, "{boundary:?} d={d}");
        }
    }

    /// 折线路：边界按**车辆自身里程**所在段取法向。第 2 段沿 +y，车道 2 中心在 x = 98.25。
    #[test]
    fn lane_boundary_distance_picks_segment_by_vehicle_position() {
        let mut road = straight_road(2, 0.0, 100.0, 100.0, 2, 3.5);
        road.points = vec![(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)];
        // 车辆里程 150 = 第 2 段内 50 m 处；车道 2（偏移 +1.75）中心点 = (98.25, 50)
        let (x, y) = (98.25, 50.0);
        for (boundary, expect) in [
            (LaneBoundary::Center, 0.0),
            (LaneBoundary::Left, 1.75),
            (LaneBoundary::Right, 1.75),
        ] {
            let d = lane_boundary_distance(&road, 2, 150.0, x, y, boundary)
                .expect("本路段有该车道");
            assert!((d - expect).abs() < 1e-9, "{boundary:?} d={d}");
        }
        // 查车道 1（中心 x = 101.75）→ 中心距离 3.5（说明偏移方向按本段法向施加）
        let d = lane_boundary_distance(&road, 1, 150.0, x, y, LaneBoundary::Center)
            .expect("本路段有该车道");
        assert!((d - 3.5).abs() < 1e-9, "d={d}");
    }

    /// 反例：车道号不在该路段 → `None`（错误串由调用方抛）；非有限输入 → `None` 不 panic。
    /// 单点退化路段退化为欧氏点距（不 panic）。工单 §6.4、§6.5。
    #[test]
    fn lane_boundary_distance_rejects_unknown_lane_and_non_finite() {
        let road = straight_road(2, 0.0, 100.0, 100.0, 2, 3.5);
        assert!(lane_boundary_distance(&road, 9, 50.0, 50.0, 0.0, LaneBoundary::Left).is_none());
        assert!(lane_boundary_distance(&road, 1, f64::NAN, 50.0, 0.0, LaneBoundary::Left).is_none());
        assert!(lane_boundary_distance(&road, 1, 50.0, f64::NAN, 0.0, LaneBoundary::Left).is_none());
        assert!(lane_boundary_distance(&road, 1, 50.0, 50.0, f64::INFINITY, LaneBoundary::Left).is_none());
        // 退化几何：只有一个几何点 → 边界退化为该点，距离 = 欧氏点距
        let mut single = straight_road(2, 10.0, 10.0, 100.0, 2, 3.5);
        single.points = vec![(10.0, 20.0)];
        let d = lane_boundary_distance(&single, 1, 0.0, 10.0, 21.0, LaneBoundary::Left)
            .expect("车道存在");
        assert!((d - 1.0).abs() < 1e-9, "d={d}");
        // 零宽车道：左右退化到中心线，仍给出有限值（不 panic、不 NaN）
        let zero = straight_road(2, 0.0, 100.0, 100.0, 2, 0.0);
        let d = lane_boundary_distance(&zero, 1, 50.0, 50.0, 0.0, LaneBoundary::Left)
            .expect("车道存在");
        assert!(d.is_finite(), "d={d}");
    }


    /// 走廊内（车道带外、连接器直线内）的点 → `progress ∈ (0, len)`；路网外 → `None`。
    /// 工单 §6.3。走廊几何 = 上游车道末端中心点 → 下游车道起点中心点（共识 §4.5）。
    #[test]
    fn project_to_connector_reports_progress_inside_corridor() {
        let net = ramp_network(vec![connector((1, 2), (2, 2), 30.0)]);
        // 走廊中点：x = 115 在 100..130 之间、y = 1.75 = 车道 2 中心线
        let (c, progress) = project_to_connector(&net, 115.0, 1.75).expect("走廊内应命中");
        assert_eq!((c.from_edge, c.to_edge), (1, 2));
        assert!(progress > 0.0 && progress < 30.0, "progress={progress}");
        assert!((progress - 15.0).abs() < 1e-9, "progress={progress}");
        // 路网外
        assert!(project_to_connector(&net, 1e9, 1e9).is_none());
        // 走廊横向外（1.8 > 车道宽/2 = 1.75）
        assert!(project_to_connector(&net, 115.0, 3.55).is_none());
        // 非有限坐标
        assert!(project_to_connector(&net, f64::NAN, 1.75).is_none());
    }

    /// 走廊端点的夹紧口径：横向仍在半宽内的近端点，进度夹到走廊端点（不越界成负/超长）。
    /// 注意纵向越界量超过半宽的点不命中（横向距离随之增大，见上一个测试）。
    #[test]
    fn project_to_connector_clamps_progress_to_corridor_ends() {
        let net = ramp_network(vec![connector((1, 2), (2, 2), 30.0)]);
        // x = 130.5 已越过上游 100..130 的走廊末端 0.5 m（< 半宽 1.75）→ 进度夹到 30
        let (_, progress) = project_to_connector(&net, 130.5, 1.75).expect("近端点应命中");
        assert!((progress - 30.0).abs() < 1e-9, "progress={progress}");
        // 起点侧同样夹到 0
        let (_, progress) = project_to_connector(&net, 99.5, 1.75).expect("近起点应命中");
        assert!(progress.abs() < 1e-9, "progress={progress}");
    }

    /// Falsify：连接器指向不存在的边/车道、走廊退化成零长 → 跳过而不是 panic。
    #[test]
    fn project_to_connector_skips_unresolvable_connectors() {
        // 下游边不存在
        let net = ramp_network(vec![connector((1, 2), (99, 2), 30.0)]);
        assert!(project_to_connector(&net, 115.0, 1.75).is_none());
        // 上游车道号不存在（连接器拓扑与路网不一致）→ 跳过，不做「按最左车道猜」的静默落位
        let net = ramp_network(vec![connector((1, 99), (2, 2), 30.0)]);
        assert!(project_to_connector(&net, 115.0, 1.75).is_none());
        // 两条路之间没有空隙（走廊零长）→ 不命中
        let mut net = ramp_network(vec![connector((1, 2), (2, 2), 0.0)]);
        for r in net.roads.values_mut() {
            if r.edge == 2 {
                r.points = vec![(100.0, 0.0), (200.0, 0.0)];
            }
        }
        assert!(project_to_connector(&net, 100.0, 1.75).is_none());
        // 空连接器表
        assert!(project_to_connector(&ramp_network(Vec::new()), 115.0, 1.75).is_none());
    }

    // ---------------- 连接器端点几何长（TD-118 票 A） ----------------
    //
    // 源码依据 `Connection.java:132`（`extractPath()` 近直分支）：`Connection.length` =
    // 上游车道末端中心点 → 下游车道起点中心点的直线距离（`fromEnd.distance(toStart)`），
    // 既不是 XML `length` 属性、也不是 `<shape>` 折线。端点口径与 `corridor_geometry` 同。

    /// 两端点直线距离 = 手算 `hypot`；引用不存在的边/车道 ⇒ `None`；走廊零长 ⇒ `None`（不 panic）。
    ///
    /// 可失败性：把「直线距离」换成折线长 / 属性值 ⇒ 端点直线 5（3-4-5 勾股）会变成别的值 ⇒ 红。
    #[test]
    fn connector_endpoint_len_is_straight_line_between_lane_ends() {
        // 上游 road1：(0,0)→(3,0) 几何长 3；下游 road2：(3,4)→(7,4) 几何长 4。
        // 上游末端点 = (3, 0)，下游起点点 = (3, 4) ⇒ 直线距离 = hypot(0, 4) = 4（手算）。
        // 注意上游末端与下游起点 x 相同 ⇒ 纯竖直连线，直线长 = 4 ≠ 折线任何口径。
        let mut from = straight_road(1, 0.0, 3.0, 3.0, 1, 3.5);
        from.points = vec![(0.0, 0.0), (3.0, 0.0)];
        let mut to = straight_road(2, 3.0, 7.0, 4.0, 1, 3.5);
        to.points = vec![(3.0, 4.0), (7.0, 4.0)];
        let mut net = network(vec![from, to]);
        let conn = connector((1, 1), (2, 1), 999.0); // 声明长度 999，与几何无关
        net.connectors.push(conn.clone());
        let len = connector_endpoint_len(&net, &conn).expect("两端点都可解 ⇒ Some");
        assert!(
            (len - 4.0).abs() < 1e-9,
            "端点直线长必须手算 = 4.0，实际 {len}"
        );

        // 下游边不存在 ⇒ None（引用了没进表的路）
        let bad_to = connector((1, 1), (99, 1), 30.0);
        assert_eq!(connector_endpoint_len(&net, &bad_to), None);
        // 上游车道不存在 ⇒ None（拓扑不一致，不静默猜车道）
        let bad_lane = connector((1, 9), (2, 1), 30.0);
        assert_eq!(connector_endpoint_len(&net, &bad_lane), None);

        // 走廊零长（两端点重合）⇒ None（不 panic）
        let mut zero_from = straight_road(1, 0.0, 3.0, 3.0, 1, 3.5);
        zero_from.points = vec![(3.0, 4.0), (3.0, 4.0)]; // 与下游起点重合
        let mut zero_net = network(vec![zero_from, straight_road(2, 3.0, 7.0, 4.0, 1, 3.5)]);
        zero_net.connectors.push(conn);
        assert_eq!(
            connector_endpoint_len(&zero_net, &zero_net.connectors[0]),
            None,
            "走廊零长 ⇒ None"
        );
    }

    /// `>175°` 分支：合成掉头 fixture（上游 `+x` 末段、下游 `−x` 首段 ⇒ 夹角 180°）。
    ///
    /// 手算（`Connection.java:137` + `QuadraticBezierUtils.java:12-20`）：
    /// `fromEnd = (10,0)`、`toStart = (20,0)` ⇒ 弦 = 10；
    /// `calculateThirdPoint` = `((10+20)/2 + √3·(0−0)/2, (0+0)/2 + √3·(20−10)/2) = (15, 5√3)`
    /// ⇒ 二次 Bezier `(10,0) → (15,8.660254) → (20,0)` 的 `dt=0.1` 折线长 ≈ **13.776714**。
    ///
    /// 可失败性：删掉 `angle > 175.0` 分支（落进 `computeIntersection`）⇒ 两条轴线都在 `y = 0` 上
    /// **共线** ⇒ `den = (−10)·0 − 0·10 = −0.0`，`|den| < 1e-8` **成立** ⇒ **中点守卫生效** ⇒
    /// 控制点变 `(15, 0)` ⇒ 三点共线、折线长退化成**恰好 10.0**（= 弦长）⇒ `len > 10.0` 与
    /// `≈13.776714` 两条断言双双失败（实测 `den = -0.0`、`guard_fires = true`、`len = 10.0`）。
    /// **本路网无掉头连接器**，该分支只能靠这条合成分支覆盖。
    #[test]
    fn connector_endpoint_len_uses_third_point_branch_at_turnaround() {
        let mut from = straight_road(1, 0.0, 10.0, 10.0, 1, 3.5);
        from.points = vec![(0.0, 0.0), (10.0, 0.0)];
        let mut to = straight_road(2, 20.0, 10.0, 10.0, 1, 3.5);
        to.points = vec![(20.0, 0.0), (10.0, 0.0)];
        let mut net = network(vec![from, to]);
        let conn = connector((1, 1), (2, 1), 999.0); // 声明长度与几何无关
        net.connectors.push(conn.clone());
        let len = connector_endpoint_len(&net, &conn).expect("三点可解 ⇒ Some");
        assert!(len > 10.0, "180° 掉头弧长必须长于弦 10.0，实际 {len}");
        assert!(
            (len - 13.776714).abs() < 1e-4,
            "手算 dt=0.1 折线长 ≈ 13.776714，实际 {len}"
        );
    }

    /// `10°–175°` 分支：合成 45° fixture（上游 `(0,0)→(10,0)`、下游 `(0,10)→(10,20)`）。
    ///
    /// 手算（`QuadraticBezierUtils.java:22-38`）：上游轴线 `y = 0`、下游轴线 `y = x + 10`
    /// ⇒ 交点控制点 `(−10, 0)`；弦 = `|(10,0) − (0,10)| = 10√2 ≈ 14.142136`；
    /// Bezier `(10,0) → (−10,0) → (0,10)` 的 `dt=0.1` 折线长 ≈ **21.734503**。
    ///
    /// 可失败性：把 `axis_intersection` 换成 `third_point` ⇒ 控制点变 `(5−5√3, 5−5√3)` ⇒ 弧长变
    /// ⇒ 红。
    #[test]
    fn connector_endpoint_len_uses_axis_intersection_at_mid_angle() {
        let mut from = straight_road(1, 0.0, 10.0, 10.0, 1, 3.5);
        from.points = vec![(0.0, 0.0), (10.0, 0.0)];
        let mut to = straight_road(2, 0.0, 10.0, 14.142135623730951, 1, 3.5);
        to.points = vec![(0.0, 10.0), (10.0, 20.0)];
        let mut net = network(vec![from, to]);
        let conn = connector((1, 1), (2, 1), 999.0);
        net.connectors.push(conn.clone());
        let len = connector_endpoint_len(&net, &conn).expect("三点可解 ⇒ Some");
        let chord = 14.142135623730951_f64;
        assert!(len > chord, "绕行弧长必须长于弦 {chord}，实际 {len}");
        assert!(
            (len - 21.734503).abs() < 1e-4,
            "手算 dt=0.1 折线长 ≈ 21.734503，实际 {len}"
        );
    }

    /// 求交退化守卫：`|den| < 1e-8` ⇒ 控制点取 `fromEnd` 与 `toStart` 的**中点**
    /// （`QuadraticBezierUtils.java:32-34` 的源码守卫，不是本实现的补充）。
    ///
    /// fixture：上游段长 `3e-5`、下游段长 `1.41e-5`、夹角 45° ⇒ `den = 3e-10 < 1e-8` 触发守卫。
    /// 守卫生效 ⇒ 三点（`fromEnd` / 中点 / `toStart`）共线 ⇒ 折线长 = 弦长 = **1e-5**。
    ///
    /// 可失败性（守卫必须可区分）：去掉守卫 ⇒ 求出真交点 `(2e-5, 0)` ⇒ 折线长 **1.536861e-5**
    /// ≠ 1e-5（差 54%）⇒ 红。选这组退化 fixture 就是为了让两者不同值，否则守卫在/不在同值 = 伪测试。
    #[test]
    fn connector_endpoint_len_falls_back_to_midpoint_on_degenerate_axes() {
        let mut from = straight_road(1, 0.0, 3e-5, 3e-5, 1, 3.5);
        from.points = vec![(0.0, 0.0), (3e-5, 0.0)];
        let mut to = straight_road(2, 3e-5, 4e-5, 1.4142135623730952e-5, 1, 3.5);
        to.points = vec![(3e-5, 1e-5), (4e-5, 2e-5)];
        let mut net = network(vec![from, to]);
        let conn = connector((1, 1), (2, 1), 999.0);
        net.connectors.push(conn.clone());
        let len = connector_endpoint_len(&net, &conn).expect("退化但可解 ⇒ Some");
        assert!(
            (len - 1e-5).abs() < 1e-12,
            "守卫生效时三点共线 ⇒ 弧长 = 弦长 1e-5，实际 {len}"
        );
    }

    /// `vector_angle_deg` 与 JavaFX `Point2D.angle` 的锚点对照（**独立实现**交叉验证）。
    ///
    /// 期望值来自本机 JavaFX 8 实跑（`D:\Desktop\ai-course\jre\lib\ext\jfxrt.jar` + `jjs` Nashorn）：
    /// `new Point2D(1,1).angle(new Point2D(-1,0.02))` = `133.8542371618249`。同一次探针还确认
    /// 值域 `[0,180]`、顺/逆时针同值、`180° → 180`（⇒ 原版 `> 175°` 掉头分支真实可达）。
    ///
    /// 可失败性：把公式换成 `atan2` 版本 ⇒ 锚点得 `-133.85…` 或 `226.15…` ⇒ 红。
    #[test]
    fn vector_angle_deg_matches_javafx_point2d_angle() {
        let got = vector_angle_deg((1.0, 1.0), (-1.0, 0.02)).expect("两向量非零 ⇒ Some");
        assert!(
            (got - 133.8542371618249).abs() < 1e-12,
            "JavaFX Point2D.angle 实测 133.8542371618249，实际 {got}"
        );
        let reversal = vector_angle_deg((1.0, 0.0), (-1.0, 0.0)).expect("非零");
        assert!(
            (reversal - 180.0).abs() < 1e-12,
            "反向必须返回 180（不是 −180，否则 >175° 分支永不成立），实际 {reversal}"
        );
        let ccw = vector_angle_deg((1.0, 0.0), (0.0, 1.0)).expect("非零");
        let cw = vector_angle_deg((1.0, 0.0), (0.0, -1.0)).expect("非零");
        assert!((ccw - cw).abs() < 1e-12, "顺/逆时针必须同值：{ccw} vs {cw}");
    }

    //
    // 期望值手算自「车道中心 = 路段中心线 ± 车道中心偏移」：沿 +x 的两点路，车道 1 中心
    // y = −1.75、车道 2 中心 y = +1.75（宽度 3.5）；纵向里程 = 沿几何的累计投影。

    /// 带内点落位，`pos` 是几何纵向投影且**不夹**到声明长度 `[0, length]`。
    /// 工单 §6.1：本 fixture 特意让几何长度（200 m）> 声明长度（100 m），
    /// 于是 `x=150` 的合法点必须返回 `pos = 150.0` 而不是被夹成 `100.0`。
    #[test]
    fn project_to_lane_returns_projection_without_clamping_to_declared_length() {
        let net = network(vec![straight_road(7, 0.0, 200.0, 100.0, 2, 3.5)]);
        // 车道 1 带内（y 在 [−3.5, 0]）：横向距离 0 → 命中车道 1，里程 = 50
        assert_eq!(project_to_lane(&net, 50.0, -1.75), Some((7, 1, 50.0)));
        // 超过声明长度的点仍按几何投影给 pos = 150（不夹到 length）
        assert_eq!(project_to_lane(&net, 150.0, -1.75), Some((7, 1, 150.0)));
        // 车道 2 带内 → 命中车道 2
        assert_eq!(project_to_lane(&net, 20.0, 1.75), Some((7, 2, 20.0)));
    }

    /// 恰好落在两车道公共边界线上的点**不属于任何车道**（判据严格小于半宽）。
    ///
    /// 实测依据 `spike-orig-online.md` §Q2(a)：基准车（lane2 中心 y=+1.75）取 `y+1.75`
    /// ⇒ 横向距离恰为 1.75 m = 半宽 ⇒ 原版返回「不在路网上」。三车道路（中心 −3.5/0.0/+3.5）
    /// 的两条公共边界在 y=±1.75，两处都应 `None`。
    #[test]
    fn project_to_lane_boundary_between_lanes_belongs_to_no_lane() {
        let net = network(vec![straight_road(2, 0.0, 100.0, 100.0, 3, 3.5)]);
        // 公共边界（横向距离 == 半宽）⇒ 不命中
        assert_eq!(project_to_lane(&net, 40.0, 1.75), None);
        assert_eq!(project_to_lane(&net, 40.0, -1.75), None);
        // 稍微离开边界就落到对应车道（判据是开区间，不是闭区间）。
        // 车道中心：lane1 −3.5 / lane2 0.0 / lane3 +3.5 ⇒ y=+1.74 属 lane2、y=−1.76 属 lane1。
        assert_eq!(project_to_lane(&net, 40.0, 1.74), Some((2, 2, 40.0)));
        assert_eq!(project_to_lane(&net, 40.0, -1.76), Some((2, 1, 40.0)));
        // 车道中心仍然命中，且同输入两次同结果（不依赖 HashMap 迭代序）
        assert_eq!(project_to_lane(&net, 40.0, 0.0), Some((2, 2, 40.0)));
        assert_eq!(
            project_to_lane(&net, 40.0, 0.0),
            project_to_lane(&net, 40.0, 0.0)
        );
    }

    /// 字典序 tie-break 仍对「不同 edge 的车道带在空间上重叠」生效：先比横向距离，再比
    /// `(edge, lane)`。两条几何完全重合的路（edge 2 与 edge 9）上，同一点横向距离相同 ⇒ 取
    /// 边号小的；把 edge 9 整体抬高 1 m 后，点离它更近 ⇒ **即使边号更大**也取 edge 9。
    #[test]
    fn project_to_lane_breaks_cross_edge_overlaps_by_distance_then_ids() {
        // (a) 完全重合的两条路：横向距离并列 ⇒ 取 edge 号小者
        let overlapping = network(vec![
            straight_road(2, 0.0, 100.0, 100.0, 2, 3.5),
            straight_road(9, 0.0, 100.0, 100.0, 2, 3.5),
        ]);
        assert_eq!(project_to_lane(&overlapping, 40.0, 1.75), Some((2, 2, 40.0)));

        // (b) edge 9 抬高 1.0 m：点 (40, 2.5) 距 edge2 车道中心 0.75、距 edge9 车道中心 0.25
        //     ⇒ 横向距离优先，取 edge 9（尽管 9 > 2）
        let mut raised = straight_road(9, 0.0, 100.0, 100.0, 2, 3.5);
        raised.points = vec![(0.0, 1.0), (100.0, 1.0)];
        let net = network(vec![straight_road(2, 0.0, 100.0, 100.0, 2, 3.5), raised]);
        assert_eq!(project_to_lane(&net, 40.0, 2.5), Some((9, 2, 40.0)));
        // 反向：点 (40, 0.0) 恰是 edge2 两条车道的公共边界（两侧都 == 半宽 ⇒ 都不命中），
        // 而 edge9 抬高后其 lane1 中心在 −0.75、横向距离 0.75 ⇒ 取 edge 9 lane1
        assert_eq!(project_to_lane(&net, 40.0, 0.0), Some((9, 1, 40.0)));
        // 点 (40, −1.75) 只落在 edge2 lane1 的带内（edge9 抬高后不覆盖该 y）
        assert_eq!(project_to_lane(&net, 40.0, -1.75), Some((2, 1, 40.0)));
    }

    /// 路网外 / 非有限坐标 → `None`（工单 §6.3、§6.5 的 NaN 保守口径）。
    #[test]
    fn project_to_lane_rejects_points_outside_network_and_non_finite() {
        let net = network(vec![straight_road(1, 0.0, 100.0, 100.0, 2, 3.5)]);
        assert_eq!(project_to_lane(&net, 1e9, 1e9), None);
        assert_eq!(project_to_lane(&net, f64::NAN, 0.0), None);
        assert_eq!(project_to_lane(&net, 0.0, f64::NAN), None);
        assert_eq!(project_to_lane(&net, f64::INFINITY, 0.0), None);
        // 空路网
        assert_eq!(project_to_lane(&Network::default(), 0.0, 0.0), None);
    }

    /// 退化几何：单点路段视为长度 0 的圆带（半径 = 车道宽/2），命中时 `pos == 0.0`；
    /// 车道宽 0 / NaN 一律不匹配（工单 §6.5）。
    #[test]
    fn project_to_lane_handles_degenerate_geometry_without_panicking() {
        let mut single = straight_road(3, 10.0, 10.0, 100.0, 2, 3.5);
        single.points = vec![(10.0, 20.0)];
        let net = network(vec![single]);
        // 距该点 1.0 < 1.75 → 命中，并列取车道号小者，里程 0
        assert_eq!(project_to_lane(&net, 10.0, 21.0), Some((3, 1, 0.0)));
        // 距该点 2.0 > 1.75 → 不匹配
        assert_eq!(project_to_lane(&net, 10.0, 22.0), None);
        // 恰好等于半径：单点退化按严格小于（工单 §6.5 写的是 `< width/2`）
        assert_eq!(project_to_lane(&net, 10.0, 21.75), None);

        // 零宽车道：任何点都不匹配（不得靠「命中中心线」侥幸成功）
        let zero = network(vec![straight_road(4, 0.0, 100.0, 100.0, 2, 0.0)]);
        assert_eq!(project_to_lane(&zero, 50.0, 0.0), None);
        // 宽度 NaN：同样不匹配（NaN 比较恒假，必须显式拦截）
        let mut nan_width = straight_road(5, 0.0, 100.0, 100.0, 2, 3.5);
        nan_width.lane_widths = vec![f64::NAN, f64::NAN];
        let nan_net = network(vec![nan_width]);
        assert_eq!(project_to_lane(&nan_net, 50.0, 0.0), None);
        // 没有车道编号的路段：不得 panic，直接判不匹配
        let mut no_lanes = straight_road(6, 0.0, 100.0, 100.0, 2, 3.5);
        no_lanes.lane_numbers.clear();
        assert_eq!(project_to_lane(&network(vec![no_lanes]), 50.0, 0.0), None);
        // 几何点本身是 NaN（坏 XML）：不得 panic，也不得靠 NaN 比较侥幸命中
        let mut nan_geom = straight_road(8, 0.0, 100.0, 100.0, 2, 3.5);
        nan_geom.points = vec![(f64::NAN, 0.0), (100.0, 0.0)];
        assert_eq!(project_to_lane(&network(vec![nan_geom]), 50.0, 0.0), None);
    }

    //
    // 期望值手算自「车道号 1 = 最左，号增则右移」+ 车道均分路宽：3 条 3.5 m 车道的
    // 中心线在 −3.5 / 0.0 / +3.5；2 条时在 −1.75 / +1.75。不复用实现表达式。

    #[test]
    fn lane_center_offset_places_lane_centers_symmetrically() {
        let three = straight_road(1, 0.0, 100.0, 100.0, 3, 3.5);
        for (lane, expect) in [(1, -3.5), (2, 0.0), (3, 3.5)] {
            assert!((lane_center_offset(&three, lane) - expect).abs() < 1e-12, "lane={lane}");
        }
        let two = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        for (lane, expect) in [(1, -1.75), (2, 1.75)] {
            assert!((lane_center_offset(&two, lane) - expect).abs() < 1e-12, "lane={lane}");
        }
    }

    /// Falsify：没有车道宽的退化路不得除零/越界 panic；未知车道号按最左车道取（同 sim.rs
    /// 的 `position(...).unwrap_or(0)` 口径），不 panic。
    #[test]
    fn lane_center_offset_survives_degenerate_roads() {
        let mut r = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        r.lane_widths.clear();
        assert_eq!(lane_center_offset(&r, 1), 0.0);
        let r = straight_road(1, 0.0, 100.0, 100.0, 2, 3.5);
        assert_eq!(lane_center_offset(&r, 99), lane_center_offset(&r, 1));
    }

    // ---------------- Java 风格浮点文本（`Utils.roundFloat` + `Float.toString`） ----------------
    //
    // 期望值是工单 §6.7 给出的字面量（`-1.0`/`0.0`/`1.75`/`1.2346`/`2.0`/`0.0`），
    // 不是用实现重算的。

    #[test]
    fn java_float_matches_ticket_literals() {
        for (input, expect) in [
            (-1.0, "-1.0"),
            (0.0, "0.0"),
            (1.75, "1.75"),
            (1.234567, "1.2346"),
            (2.0, "2.0"),
            // 负零：四舍五入到 0 的负数必须回 `0.0`，不得是 `-0.0`（工单 §6.7 反例）
            (-0.00001, "0.0"),
        ] {
            assert_eq!(java_float(input), expect, "input={input}");
        }
    }

    /// 非有限值不得产出 `NaN.0` / `inf.0` 这类畸形串（Falsify：几何上游一旦漏放）。
    #[test]
    fn java_float_keeps_non_finite_readable() {
        assert_eq!(java_float(f64::NAN), "NaN");
        assert_eq!(java_float(f64::INFINITY), "Infinity");
        assert_eq!(java_float(f64::NEG_INFINITY), "-Infinity");
        // 有限极大值：不得因 `x * 1e4` 溢出而变成 `inf`
        assert!(!java_float(f64::MAX).contains("inf"), "{}", java_float(f64::MAX));
    }

    /// T-131C：期望值来自 JDK 21 直接运行原版 `Utils.roundFloat(value, 4)` + `Float.toString`
    /// （`.scratch/td-consume-131/oracle/OracleRoundFloat.java`），不是 Rust 实现重算。
    /// `-0.00005` 与 `-1.23455` 在旧 `f64::round` 下会朝远离零方向舍入（分别得 `-0.0001` / `-1.2346`）。
    #[test]
    fn java_float_matches_java_round_float_oracle_cases() {
        for (input, expect) in [
            (-0.00005, "0.0"),
            (-1.23455, "-1.2345"),
            (1.23455, "1.2346"),
            (838.8609, "838.8609"),
            (1_000_000_000.0, "214748.36"),
            (-1_000_000_000.0, "-214748.36"),
            (1e20, "214748.36"),
        ] {
            assert_eq!(java_float(input), expect, "input={input}");
        }
    }
}
