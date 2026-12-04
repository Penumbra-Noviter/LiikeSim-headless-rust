//! 障碍物**状态表** + 落石**多边形生成**（纯数据层，不依赖内核任何类型）。
//!
//! 本模块只回答两件事：**怎么由种子确定性地造一块落石**、**造出来的落石存在哪**。
//! 协议解析（前缀分类 / 参数校验 / 命令分派）一律归 `crate::obstacle_api`，
//! 生命周期（`new` / `reset`）归 `crate::sim` —— 与 `detector.rs` / `detector_api.rs`
//! 的两层切分同构（`CONSENSUS.md` §3-i）。
//!
//! ## 源码依据（反编译源 `F:\rs\decompiled`）
//!
//! | 语义 | 位置 |
//! |---|---|
//! | 顶点数 `(int)(Math.random()*8.0)+6` ⇒ `{6,…,13}` 等概率 | `…/simulation/car/event/obstacle/RockfallEvent.java:45` |
//! | 每顶点半径 `rockSize * (0.7 + Math.random()*0.6)` | `RockfallEvent.java:48` |
//! | 顶点角度 `2π·i/n`（**无抖动**） | `RockfallEvent.java:47-51`（实测反算，`CONSENSUS.md` §3-b） |
//! | 绝对点 = 局部点 + 中心点 | `…/entity/obstacle/RockObstacleDto.java:51` |
//! | 编号 `"Rock_" + count.get()`，`count` 从不自增 ⇒ 恒 `Rock_0` | `RockfallEvent.java:19,40` |
//! | 类型硬编码 `落石` | `RockObstacleDto.java:27` |
//!
//! ## 与源码的**已知偏离**（如实记录，不伪装成源码事实）
//!
//! 原版形状随机源是 `Math.random()`（不可复现）；本实现换成内核既有的确定性 LCG
//! （`crate::sim::lcg`，**不复制第二份实现**），并把种子放在 `Simulator` 的独立字段里
//! （`reset()` 复位固定常量）。抽样**次数与顺序**逐条对应源码：
//! **先 1 次定顶点数，再每顶点 1 次定半径**（共 `1 + n` 次）。顶点数与半径区间与源码
//! **同分布**（6~13 等概率、`0.7~1.3` 倍 `size`），故内容不可与原版逐位对拍、
//! 但「同命令序列 ⇒ 同形状」可逐位断言（`CONSENSUS.md` §3-b）。

use crate::sim::lcg;

/// 落石编号：**恒为** `"Rock_0"`，与追加次数无关。
///
/// 源码 `RockfallEvent.java:40` 是 `"Rock_" + count.get()`，而 `count`
/// （`:19` 的 `public static AtomicInteger`）在本类**从不自增** —— 全仓唯一的
/// `incrementAndGet` 属于另一个类的另一个字段（`TrafficUtils.java:16,20`）。
/// 在线实测 P10/P11 直接确认：加两块落石后按 id 取值只剩 `Rock_0` 一个键、
/// 内容是第 2 块 ⇒ **这是契约**，本实现不得「顺手修正」成递增编号
/// （`CONSENSUS.md` §3-a）。
pub const ROCK_ID: &str = "Rock_0";

/// 落石的障碍物类型：**恒为** `"落石"`（中文），与请求里的 `type` 参数无关。
///
/// 源码 `RockObstacleDto.java:27` 硬编码 `this.type = "落石"`，`RockfallEvent` 的两参构造
/// 不重设它 ⇒ 回传值恒为中文 `落石`（`CONSENSUS.md` §3-g）。
pub const ROCK_TYPE: &str = "落石";

/// 顶点数下界（源码 `(int)(Math.random()*8.0) + 6` 的 `+6`）。
const MIN_VERTICES: usize = 6;

/// 顶点数的抽样跨度（源码的 `*8.0`）⇒ 取值 `{6,…,13}` 等概率，**不固定 6**。
///
/// 单次在线观测到 6 个顶点（P9）不能当「恒 6」的证据：`P(n=6) = 1/8`，
/// 要 95% 把握看到非 6 需 23 次采样（`CONSENSUS.md` §3-g）。
const VERTEX_SPAN: f64 = 8.0;

/// 半径系数的下界（源码 `rockSize * (0.7 + Math.random()*0.6)` 的 `0.7`）。
const RADIUS_BASE: f64 = 0.7;

/// 半径系数的抽样跨度（源码的 `*0.6`）⇒ 半径 ∈ `[0.7·size, 1.3·size)`。
const RADIUS_SPAN: f64 = 0.6;

/// 一块落石记录：编号 + 类型 + 中心点 + **绝对**顶点。
///
/// 字段全私有，只经四个访问器暴露 —— 协议面收敛到「按 id 取三属性」，
/// 不暴露内部容器、不加 trait、不加测试专用构造器（票面契约 A）。
#[derive(Debug, Clone, PartialEq)]
pub struct Obstacle {
    /// 编号（恒 [`ROCK_ID`]）。
    id: String,
    /// 类型（恒 [`ROCK_TYPE`]）。
    obstacle_type: String,
    /// 中心点（协议属性 `obstacleCenterPoint` 的取值面）。
    ///
    /// 是**屏幕坐标的原样存储**：源码 `ChangeObstacleState.java:24` 的 `new Point2D(x, y)`
    /// 直接当 `centerPoint`，`RockObstacleDto.java:51` 只做平移 ⇒ 本实现**不得**投影到
    /// 路网、不得做合法性校验（`CONSENSUS.md` §3-f）。坐标可为负、可离路网很远。
    center: [f64; 2],
    /// **绝对**顶点序列（协议属性 `obstaclePoints` 的取值面），= 局部点 + [`Self::center`]。
    points: Vec<[f64; 2]>,
}

impl Obstacle {
    /// 编号（恒 [`ROCK_ID`]，但按记录读取，便于将来发现偏离时立刻显形）。
    pub fn id(&self) -> &str {
        &self.id
    }

    /// 障碍物类型（恒 [`ROCK_TYPE`]）。
    pub fn obstacle_type(&self) -> &str {
        &self.obstacle_type
    }

    /// 中心点：**入口原样**（仅经 `f32` 窄化，`CONSENSUS.md` §3-h）的屏幕坐标。
    pub fn center(&self) -> [f64; 2] {
        self.center
    }

    /// **绝对**顶点序列（局部点已加上中心点）。
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }
}

/// 由种子确定性地生成一块落石的多边形**绝对**顶点（纯函数，`1 + n` 次抽样）。
///
/// 逐行对应 `RockfallEvent.java:45-51`：
///
/// ```text
/// int n = (int)(Math.random() * 8.0) + 6;              // 第 1 次抽样 ⇒ {6,…,13}
/// for (int i = 0; i < n; ++i) {
///     double radius = rockSize * (0.7 + Math.random() * 0.6);   // 每顶点 1 次抽样
///     double angle  = 2 * Math.PI * i / n;             // 确定性，无抖动
///     points.add(new Point2D(radius*cos(angle), radius*sin(angle)));
/// }
/// // 绝对点 = 局部点 + centerPoint（RockObstacleDto.java:51）
/// ```
///
/// **抽样顺序不可换**（票面「高不确定实现点」第 2/3 条）：顶点数占**第 1 个** draw、
/// 每顶点半径各占**后续 1 个** draw。顺序写反不会让任何「非恒定」断言变红，
/// 故由 `first_polygon_matches_the_fixed_seed_reference_sequence` 用固定种子的
/// 逐位黄金值钉死。
///
/// 角度**无随机成分**：实测多边形反算的极角与 `2πi/n` 最大偏差 0.0007°（4 位小数残差级），
/// 故随机性只存在于「顶点数」与「每顶点半径」两处（`CONSENSUS.md` §3-b）。
fn rock_polygon(rng: &mut u64, center: [f64; 2], size: f64) -> Vec<[f64; 2]> {
    // draw 1：顶点数。（Java 的 `(int)` 截断 == 正数上的 `as usize`）
    let count = MIN_VERTICES + (lcg(rng) * VERTEX_SPAN) as usize;
    let mut points = Vec::with_capacity(count);
    for i in 0..count {
        // draw 2..=n+1：本顶点半径
        let radius = size * (RADIUS_BASE + lcg(rng) * RADIUS_SPAN);
        let angle = 2.0 * std::f64::consts::PI * (i as f64) / (count as f64);
        points.push([
            radius * angle.cos() + center[0],
            radius * angle.sin() + center[1],
        ]);
    }
    points
}

/// 障碍物状态表：**追加式列表** + **按 id 取值的视图**。
///
/// 两个面**语义不同、长度不联动**（票面契约 A），且**不是两份存储**：
///
/// | 面 | 语义 | 对应原版 |
/// |---|---|---|
/// | 列表（[`Self::len`]） | 每加一块就 `push` 一项，**不去重、不覆盖** | `EmergencyEventManager.activeObstacles`（`ArrayList`） |
/// | 视图（[`Self::view`]） | 按 id 取，**同 id 后写覆盖** | `ObstacleValueRetrieval:67` 读时 `result.put(id, …)` 建出的 `HashMap` |
///
/// 视图**在读取时由列表推导**（逆序命中第一条 ⇒ 等价于「后写覆盖」），不建第二份容器：
/// 原版的 `HashMap` 本来就是读时才 `put` 出来的，另存一份会让同一个状态出现两处真相
/// （`detector.rs` 的双索引是「读专用 vs 写专用」两套索引，与本处「同一批对象的两个视图」
/// 不同）。在线实证 P10/P11：2 块落石 ⇒ 列表 2 项、视图 1 个键、值为第 2 块。
#[derive(Debug, Clone, Default)]
pub struct ObstacleTable {
    /// 追加式列表（**只 push**，不删、不合并）。
    list: Vec<Obstacle>,
}

impl ObstacleTable {
    /// 追加一块落石：形状由 `rng` 确定性生成，编号/类型恒为常量。
    ///
    /// `rng` 由**内核**借出（`Simulator` 的私有 `obstacle_rng`）⇒ 随机种子不出现在协议面
    /// （票面契约 B）。中心点与尺寸是入口已 `f32` 窄化的值（`CONSENSUS.md` §3-h）。
    ///
    /// 每次调用恰好消耗 `1 + n` 次抽样（[`rock_polygon`]），且形状在这里**算好并存下**
    /// —— 原版 `RockObstacleDto` 在构造时一次算好，读两次必须逐位相同（不得惰性重算）。
    pub fn push_rock(&mut self, rng: &mut u64, center: [f64; 2], size: f64) {
        self.list.push(Obstacle {
            id: ROCK_ID.to_string(),
            obstacle_type: ROCK_TYPE.to_string(),
            center,
            points: rock_polygon(rng, center, size),
        });
    }

    /// 清空列表（`reset()` / `start` / `simulationRestart` 的唯一入口）。
    ///
    /// 源码依据 `SimulationScene.clear():249` → `EmergencyEventManager.clear()`，
    /// 而 `clear()` 被 `end()` / `reStart()` / `startWithGui` 三处调用 ⇒ 重启与开始都清空
    /// （`CONSENSUS.md` §1.2 否证 8）。
    pub fn clear(&mut self) {
        self.list.clear();
    }

    /// 列表长度（**不是**视图的键数：同 id 多块时两者不等，见类型文档）。
    ///
    /// **bin target 里没有消费者**（唯一的消费点是 AC4 的
    /// `two_rocks_grow_list_but_share_one_map_key` —— 查表看不到列表长度，这条断言
    /// 只能由单测承载，票面 R4 明确要求它存在）。故按方法粒度标注
    /// `#[cfg_attr(not(test), allow(dead_code))]`：既保住 AC4 的判据，又不让 bin 侧
    /// 多出一条 `^warning:`（模块级宽 allow 已于 T-501b 回收，见 `src/main.rs` 注释）。
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn len(&self) -> usize {
        self.list.len()
    }

    /// 按 id 取一块落石；**同 id 取最后写入的那块**（等价原版 `HashMap.put` 的顶替语义）。
    ///
    /// 逆序命中即「后写覆盖」，与自己在读时 `put` 的结果逐字等价，且不毁掉列表里的旧块。
    ///
    /// **bin target 里没有消费者**：协议层的读侧走 [`Self::iter`]（逐块 `put` 天然覆盖，
    /// 一个循环同时表达「列表多块」与「视图单键」），本函数是**契约可观测面**
    /// （T-501a 契约 A 声明的「视图按 id 取三属性」），供 `view_returns_the_latest_rock_for_
    /// the_same_id` 等定点测试断言顶替方向。故与方法 `len` 同口径标注。
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn view(&self, id: &str) -> Option<&Obstacle> {
        self.list.iter().rev().find(|o| o.id == id)
    }

    /// 按**追加顺序**遍历全部落石（协议层读侧的唯一遍历入口）。
    ///
    /// 读侧（`getAllObstaclesInfo`）逐块 `put` 进结果表 —— 因为 id 恒 `Rock_0`，
    /// 后写自然覆盖前写，**一个循环同时表达「列表多块」与「视图单键」**（源码
    /// `ObstacleValueRetrieval.java:36-68` 就是 `for` 循环 + `result.put`）。
    ///
    /// 不暴露 `&Vec<Obstacle>`：容器类型是内部实现细节（票面契约 A「协议面收敛」）。
    pub fn iter(&self) -> impl Iterator<Item = &Obstacle> {
        self.list.iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 形状测试的固定种子（与内核 `obstacle_rng` 的初值同源，但本文件独立写死字面量：
    /// 若内核常量被改动，这里的逐位黄金值会先红 —— 这是有意的双记）。
    const SEED: u64 = 0x0B57_AC1E_5DEE_0001;

    /// 纯几何量：中心到某顶点的距离（局部半径）。
    fn radius_of(point: [f64; 2], center: [f64; 2]) -> f64 {
        ((point[0] - center[0]).powi(2) + (point[1] - center[1]).powi(2)).sqrt()
    }

    /// 验收 3（AC3·1/3）：连续 64 块落石的顶点数**全部落在 `[6,13]`**，且**至少出现 2 个不同值**。
    ///
    /// 期望值来自源码 `(int)(Math.random()*8.0)+6` ⇒ `{6,…,13}` 等概率。
    /// 可失败性：把顶点数固定成 6（在线 P9 的单样本误读）⇒ 后半条断言红；
    /// 写成 `6 + (u*7)` 之类会漏掉 13 ⇒ 若 64 次都没抽到 13 会偶发漏判，
    /// 故只断「∈[6,13] 且至少 2 个不同值」，不断言具体分布（那是统计断言，不稳）。
    #[test]
    fn vertex_count_is_in_6_to_13_and_varies() {
        let mut rng = SEED;
        let mut seen = std::collections::BTreeSet::new();
        for _ in 0..64 {
            let points = rock_polygon(&mut rng, [0.0, 0.0], 5.0);
            assert!(
                (MIN_VERTICES..=13).contains(&points.len()),
                "顶点数必须在 [6,13] 内，实得 {}",
                points.len()
            );
            seen.insert(points.len());
        }
        assert!(
            seen.len() >= 2,
            "64 次抽样必须出现至少 2 个不同顶点数（固定 6 顶点会在这里红），实得 {seen:?}"
        );
    }

    /// 验收 3（AC3·2/3）：每顶点极角**精确等于** `2πi/n`（容差 1e-9 rad）。
    ///
    /// 期望值来自源码 `2 * Math.PI * i / n`（无抖动）。取中心 `(0,0)` 使
    /// `atan2` 直接给出局部极角。
    /// 可失败性：给角度加任何随机抖动 ⇒ 红；把半径乘进角度 ⇒ 红。
    #[test]
    fn vertex_angles_are_exactly_two_pi_over_n() {
        let mut rng = SEED;
        for _ in 0..8 {
            let points = rock_polygon(&mut rng, [0.0, 0.0], 5.0);
            let n = points.len() as f64;
            for (i, point) in points.iter().enumerate() {
                let want = 2.0 * std::f64::consts::PI * (i as f64) / n;
                let got = point[1].atan2(point[0]);
                // atan2 ∈ (-π, π]，i/n > 1/2 时按 +2π 归一
                let got = if got < -1e-12 { got + 2.0 * std::f64::consts::PI } else { got };
                assert!(
                    (got - want).abs() < 1e-9,
                    "第 {i}/{n} 个顶点极角必须是 {want} rad，实得 {got} rad"
                );
            }
        }
    }

    /// 验收 3（AC3·3/3）：每顶点半径落在 `[0.7·size, 1.3·size]`（**闭区间**含端点）。
    ///
    /// 期望值来自源码 `rockSize * (0.7 + Math.random()*0.6)` 的取值范围。
    /// 可失败性：区间抄成 `0.5~1.5` 时，本断言仍会通过 —— 故配
    /// `radius_scale_follows_size_linearly` 用**具体倍数**再锁一次。
    #[test]
    fn radius_within_0_7_to_1_3_of_size() {
        let mut rng = SEED;
        for _ in 0..24 {
            let size = 5.0;
            let points = rock_polygon(&mut rng, [0.0, 0.0], size);
            for point in &points {
                let r = radius_of(*point, [0.0, 0.0]);
                assert!(
                    r >= 0.7 * size - 1e-12 && r <= 1.3 * size + 1e-12,
                    "半径必须 ∈ [0.7·size, 1.3·size] = [3.5, 6.5]，实得 {r}"
                );
            }
        }
    }

    /// 验收 3 的补充判别：`size` 参与半径的**线性**关系（`size=5` 的半径恰为 `size=1` 的 5 倍）。
    ///
    /// 可失败性：把 `size` 当「直径/边长」换算、或漏乘 `size`（半径恒 0.7~1.3）⇒ 红。
    #[test]
    fn radius_scale_follows_size_linearly() {
        let mut rng_small = SEED;
        let mut rng_big = SEED;
        for _ in 0..8 {
            let small = rock_polygon(&mut rng_small, [0.0, 0.0], 1.0);
            let big = rock_polygon(&mut rng_big, [0.0, 0.0], 5.0);
            assert_eq!(small.len(), big.len(), "同种子必须先抽到同一个顶点数");
            for (s, b) in small.iter().zip(big.iter()) {
                let (rs, rb) = (radius_of(*s, [0.0, 0.0]), radius_of(*b, [0.0, 0.0]));
                assert!(
                    (rb - 5.0 * rs).abs() <= 1e-9 * 5.0,
                    "size 必须线性进入半径：5 × {rs} != {rb}"
                );
            }
        }
    }

    /// 验收 4（AC4·1/3）：绝对点 == 局部点 **+ 中心点**（纯平移，无旋转/缩放）。
    ///
    /// 判别式用**平移不变性**：同种子、中心 `(0,0)` 与 `(100,200)` 两份多边形必须**逐点差**
    /// 恰为 `(100,200)`。可失败性：忘加中心（两点多边形相同）⇒ 红；加两次（差值 `(200,400)`）⇒ 红；
    /// 顺手做旋转/投影 ⇒ 红。
    #[test]
    fn absolute_points_are_local_plus_center() {
        let center = [100.0, 200.0];
        let mut rng_origin = SEED;
        let mut rng_shifted = SEED;
        for _ in 0..8 {
            let local = rock_polygon(&mut rng_origin, [0.0, 0.0], 5.0);
            let absolute = rock_polygon(&mut rng_shifted, center, 5.0);
            assert_eq!(local.len(), absolute.len(), "同种子顶点数必须相同");
            for (l, a) in local.iter().zip(absolute.iter()) {
                assert_eq!(
                    [l[0] + center[0], l[1] + center[1]],
                    *a,
                    "绝对点必须逐位等于「局部点 + 中心点」（不得加两次、不得投影）"
                );
            }
            // 中心点自身必须是多边形各顶点的共同平移量：到中心的距离与到原点一致
            for (l, a) in local.iter().zip(absolute.iter()) {
                let (rl, ra) = (radius_of(*l, [0.0, 0.0]), radius_of(*a, center));
                assert!((rl - ra).abs() < 1e-9, "平移必须保距：{rl} != {ra}");
            }
        }
    }

    /// 验收 4（AC4·2/3）：**同一种子 ⇒ 多边形逐位相同**（确定性，无时钟/线程随机源）。
    ///
    /// 可失败性：改用 `rand`/`SystemTime`/`thread_rng` 之类非确定性源 ⇒ 红。
    #[test]
    fn same_seed_produces_bit_identical_polygon() {
        let mut a = SEED;
        let mut b = SEED;
        let pa = rock_polygon(&mut a, [12.5, -7.25], 3.0);
        let pb = rock_polygon(&mut b, [12.5, -7.25], 3.0);
        assert_eq!(pa, pb, "同种子两次生成必须逐位相同");
        assert_eq!(a, b, "消耗的抽样次数也必须相同（都是 1 + n 次）");
    }

    /// 验收 4（AC4·3/3）：**推进 1 次抽样后**形状必变（种子参数真的被消费）。
    ///
    /// 可失败性：忽略 `rng` 参数、恒返回同一形状 ⇒ 红。
    #[test]
    fn different_draw_index_produces_different_polygon() {
        let mut shifted = SEED;
        let _ = lcg(&mut shifted); // 等价「前一块已消耗 1 次抽样」
        let mut same = SEED;
        let first = rock_polygon(&mut same, [0.0, 0.0], 5.0);
        let second = rock_polygon(&mut shifted, [0.0, 0.0], 5.0);
        assert_ne!(
            first, second,
            "起点种子推进 1 次后，顶点数或半径至少有一项必须不同"
        );
    }

    /// 验收 4 的**顺序锁**：固定种子下第一块多边形的**逐位黄金值**（独立来源，非实现重算）。
    ///
    /// 期望值由 `.scratch/m5-obstacles/_ref_polygon.py`（按源码公式独立实现的 Python 版）
    /// 算出，`.scratch/m5-obstacles/evidence/T-501a.md` 记录了同一序列。
    /// 它同时钉死三件事：
    /// 1. **抽样顺序** = 先顶点数、后每顶点半径（顺序写反 ⇒ 顶点数变、半径序列整体错位 ⇒ 红）；
    /// 2. 顶点数落 `{6,…,13}` 的某个**具体**值（9）；
    /// 3. 半径公式 `size*(0.7+u*0.6)` 与角度 `2πi/n`。
    #[test]
    fn first_polygon_matches_the_fixed_seed_reference_sequence() {
        let mut rng = SEED;
        let points = rock_polygon(&mut rng, [100.0, 200.0], 5.0);
        assert_eq!(
            points.len(),
            9,
            "固定种子下第一块落石的顶点数（独立 Python 复算值）"
        );
        // 逐位黄金顶点（Python 同公式复算，见证据文件 §2）
        let golden: [[f64; 2]; 9] = [
            [103.78661044081673, 200.0],
            [104.28503453896381, 203.59557090122644],
            [100.80660340514365, 204.5744752272329],
            [97.57186788856052, 204.20564818450268],
            [93.9831055277146, 202.18997049063273],
            [94.5552834577316, 198.0182852445975],
            [97.81266048713587, 196.21141683031638],
            [100.6354886272407, 196.39596490175597],
            [104.53293739367956, 196.19641390481377],
        ];
        assert_eq!(points, golden.to_vec(), "固定种子下的多边形必须逐位相同");
    }

    /// 验收 2（AC2·1/2）：连续 3 块落石的编号**全为** `"Rock_0"`（不做递增）。
    ///
    /// 期望值来自在线实测 P10/P11（2 块后视图只剩 `Rock_0`）+ 源码 `count` 零自增。
    /// 可失败性：「顺手修正」成 `Rock_1`/`Rock_2` ⇒ 红。
    #[test]
    fn id_is_always_rock_0() {
        let mut table = ObstacleTable::default();
        let mut rng = SEED;
        for _ in 0..3 {
            table.push_rock(&mut rng, [0.0, 0.0], 1.0);
        }
        assert_eq!(table.len(), 3, "追加式列表必须 3 项（不去重、不覆盖）");
        for obstacle in &table.list {
            assert_eq!(obstacle.id(), ROCK_ID, "编号必须恒 Rock_0");
            assert_eq!(obstacle.id(), "Rock_0", "编号字面量必须是 Rock_0");
        }
    }

    /// 验收 2（AC2·2/2）：类型**恒为** `落石`，与尺寸/坐标无关。
    ///
    /// 可失败性：把 `type` 参数当输入回显、或回英文 `rockfall` ⇒ 红。
    #[test]
    fn type_is_always_luoshi() {
        let mut table = ObstacleTable::default();
        let mut rng = SEED;
        for (center, size) in [
            ([0.0, 0.0], 1.0),
            ([-12.5, 34.25], 7.0),
            ([1e6, -1e6], 0.5),
        ] {
            table.push_rock(&mut rng, center, size);
        }
        for obstacle in &table.list {
            assert_eq!(obstacle.obstacle_type(), ROCK_TYPE, "类型必须恒 落石");
            assert_eq!(obstacle.obstacle_type(), "落石", "类型字面量必须是中文 落石");
        }
    }

    /// 视图语义：**同 id 后写覆盖**（取最后一块），且**不缩列表**。
    ///
    /// 这是「列表与视图是两个不同的面、长度不联动」的唯一结构性判据
    /// （在线 P10/P11：列表 2 项 + 视图 1 键、值为第 2 块）。
    /// 可失败性：视图取第一块（前写覆盖）⇒ 红；视图把列表裁成 1 项 ⇒ `len()` 断言红。
    #[test]
    fn view_returns_the_latest_rock_for_the_same_id() {
        let mut table = ObstacleTable::default();
        let mut rng = SEED;
        table.push_rock(&mut rng, [100.0, 200.0], 5.0);
        table.push_rock(&mut rng, [500.0, 600.0], 3.0);

        assert_eq!(table.len(), 2, "列表必须 2 项（追加，不去重、不覆盖）");
        let view = table.view(ROCK_ID).expect("Rock_0 必须可取");
        assert_eq!(view.center(), [500.0, 600.0], "视图必须取最后写入的那块");
        assert_eq!(table.view("Rock_1"), None, "Rock_1 这个键在原版从未出现");
    }

    /// 状态表生命周期：`clear()` 同时清空列表与视图（`reset()` 的唯一底层入口）。
    ///
    /// 可失败性：只清视图不清列表（或反之）⇒ 两条断言之一红。
    #[test]
    fn clear_empties_the_list_and_the_view() {
        let mut table = ObstacleTable::default();
        let mut rng = SEED;
        table.push_rock(&mut rng, [1.0, 2.0], 1.0);
        assert_eq!(table.len(), 1);
        assert!(table.view(ROCK_ID).is_some());

        table.clear();
        assert_eq!(table.len(), 0, "clear 之后列表必须为空");
        assert!(table.view(ROCK_ID).is_none(), "clear 之后视图必须为空");
        // 默认表就是空表（`Simulator` 构造用 `Default`）
        assert_eq!(ObstacleTable::default().len(), 0);
    }
}
