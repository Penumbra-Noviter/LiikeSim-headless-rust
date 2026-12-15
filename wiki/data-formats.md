# 数据格式与口径契约（CODE_WIKI §8 分卷）

> 自 `CODE_WIKI.md` 分卷（2026-12-15；为满足文档单体 ≤100 KB 阈值）。

---

## 8. 数据格式与口径契约

### 8.1 轨迹 CSV

本实现（`bin/traj_diag.rs`）：

```text
sim_time,vehicle_id,x,y,speed,lane,edge,pos
```

原版（`tools/orig_socket_traj.py`）：

```text
sim_time,vehicle_id,edge,lane,speed,position,is_transfer,x,y
```

两侧列名不同，**所有工具必须按表头自适应**（`tools/lc_positions.py` 的 `_COL_ALIASES` 是参考实现）。

### 8.2 `pos` 语义

- 路段上：`pos` 是沿车道的里程（**车中心**）。
- 连接器上（本实现）：`pos ∈ (-conn_len, 0)`，即「到下游路段起点的负里程」。
  `-pos` 才是「距合流点还有多远」——`x_y` / `zipper_constraints` 用的是后者。
- 原版：`is_transfer=1` 时 `position` 是**连接器进度**（0–40 m，正数），`edge` 记**上游**路段
  （即 `conn.from_edge`）。**与本实现的 `edge` 归属相反、`position` 符号相反**——见 §8.3。

### 8.3 连接器样本归属（**最容易造成伪结论**）

| | 样本数（典型 3700 s 一轮） | 占总样本 | `edge` 归属 | `position` 符号 |
|---|---|---|---|---|
| 原版 `is_transfer=1` | ~185,255 | ~10.3% | **上游**（`from_edge`） | **正**（连接器进度） |
| 本实现 `pos < 0` | ~144,093 | ~8.9% | **下游**（`to_edge`） | **负** |

两侧占比接近但**归属方向相反、符号相反**。做逐车道对照时若不一并剔除，本实现的车道占用会被系统性抬高
（本实现的车被算进下游车道、原版的车算在上游车道）。
`tools/lane_band_profile.py` 与 `tools/lc_matrix.py` 已默认两侧都剔；
`tools/lane_occupancy.py` 提供 A/B/C 三种口径便于复核。

> 证据与纠错记录见 §7 开头：`runs/orig_sock_highM/traj.csv` 的样例行（185,255 条 transfer 样本）。
> 旧版本文与 `AGENTS.md` §3.4 曾把父子关系写反（称原版记下游、本实现记上游），2026-11-27 已改正两处。

### 8.4 `[spawn] per_road` 诊断

`per_road` 的值是 `(成功投放辆次, 每秒重试累计次数)`。
**第二个数是「每秒重试」的累计**（会出现 878,052 这种量级），**不是被拒车辆数**；
真正没投出去的是 `deferred` 与本轮注入总数之差。

### 8.5 `laneLength` = `Road.length` = 车道几何折线长（**TD-38 后单一口径**）

`getSingleLaneInfo` / `getAllLanesInfo` 的 `laneLength` 返回的是**车道几何折线长**
（`Utils.roundDouble(road.getLength(), 4)`，而原版的 `Road` 是**sprite 层几何对象**：
`Road.java:83-96` 构造时逐段累加 `p1.distance(p2)`，末行 `:104` `this.length = totalLength`）。

**TD-38（批次 25，2026-12-10）起本实现与源码同口径**：解析层 `network.rs` 用
`geom::lane_polyline_len(&points)` 算出的几何长写进 `Road.length` ⇒
**`laneLength` 与 `Road.length` 同源同值**（参数、唯一实现与三个消费者见 `geom.rs` 的
`lane_polyline_len` 文档）。旧口径（动力学侧取 XML `length` 属性）已消除，**不再存在两套长度**。

本路网 road 1 的历史对照 —— **已修差异的坐标**，保留以便追溯：

| 口径 | 值 | 来源 |
|---|---|---|
| XML `length` 属性 | `209.24` | `<route length="209.24">`（TD-38 后**不再使用**） |
| **几何折线长**（= 现在的 `Road.length` = `laneLength`） | `209.232535` | `<route geom>` 逐段累加（与属性差 **0.0075**） |

11 条车道逐条比对：原版实测 `laneLength` 与 `<route geom>` 折线长残差 ≤ **3.5e-05**（纯 4 位舍入）
（`tools/m3_parity_diff.py` 实测 `max|delta| = 0`，11/11 在 `1e-4` 内）。

| 用途 | 用哪个长度 | 说明 |
|---|---|---|
| 协议 `laneLength` | **几何折线长**（`geom::lane_polyline_len`，交 `roundDouble(.., 4)`） | 复刻原版返回值的真实口径 |
| 动力学（`pos` 上界、换道位置边界、zipper 的 `road_len - pos`） | **同一个几何折线长**（`Road.length`） | TD-38 破 G1 一次修成（历史上是 XML 属性值）；默认轨迹由此位移，G1 已于 2026-12-10 按预期重冻结（`PROJECT_REFERENCE.md` §2.3） |

> **退化守卫**（TD-38，spec §4-D2）：`<route>` 准入仍要求属性 `length > 0` 与
> `points.len() >= 2`；但几何折线长为 `0` / 非有限时 **`Road.length` 回落属性值 + 打一行
> `[net-warn] route[<edge>]`**（不静默 0、不丢路段、不新增 `LS_*`）⇒ 「属性值」只在这条病态
> 回落路径上还可能出现。**改 `laneLength` 或 `Road.length` 前必读本节。**

### 8.6 `Connector.length` = **三分支**端点几何口径（**TD-119 后**，与 §8.5 同族口径）

连接器长度口径与 `Road.length`（§8.5）同源：**不是 XML `length` 属性**，也不是 `<shape>` 折线
（`<shape>` 在 `Connection` 里是死字段，构造函数一次都没读它），而是运行时由**车道中心线端点**现算。
TD-118 起解析层 `network.rs` 在道路回填后跑后置 pass `resolve_connector_lengths`，对每条连接器调
`geom.rs::connector_endpoint_len(&net, &conn)`；TD-119 起该函数按**端点夹角三分支**（原版
`Connection.java:128-143` `extractPath()` 逐字复刻）：

| 端点夹角 `angle` | `length` | 源码行 |
|---|---|---|
| `< 10°` | `fromEnd.distance(toStart)`（端点直线） | `Connection.java:132` |
| `> 175°` | `bezierLength(fromEnd, calculateThirdPoint(fromEnd, toStart), toStart)` | `:137` + `QuadraticBezierUtils.java:12-20` |
| 其余（含 `== 10` / `== 175`） | `bezierLength(fromEnd, computeIntersection(fromStart, fromEnd, toStart, toEnd), toStart)` | `:142` + `QuadraticBezierUtils.java:22-38` |

- **`angle` = 上游车道末段方向 vs 下游车道首段方向**（`pointsMid[n-2]→[n-1]` 与 `[0]→[1]`，
  `Connection.java:120-126`）—— **不是**「弦方向 vs 上游路段末段方向」。
  ⚠ 批次 26 那张对照表用的是后者（**错口径**：`5→2` 得 12.22°），原版口径真值是 **24.37°**；
  同口径下其余 8 条为 0.02° / 0.25° / 0.06°（不是 0.21° / 6.85° / 0.39° / 0.41°）。
  订正过程见 `DEV_LOG.md`〈批次 27〉——**引历史表格前先看这条**。
- **`bezierLength` 是 `dt = 0.1` 的等参数折线**（`QuadraticBezierUtils.java:40-50`），不是解析弧长：
  `t += 0.1` 的浮点累加使序列末项为 `0.9999999999999999 < 1.0` ⇒ **实际采 11 个点**；
  折线欠采样误差留在值里 —— 本连接器上比 2 万段参考值**短 0.002980 m**（0.0075%）。
  **源码伪影，照抄不修**（改 `dt` 或换精确弧长都会偏离原版口径）。
- **本路网分支计数**：9 条中 **1 条**走 `10°–175°`（`5→2(1/3)`，39.226024 → **39.525771**，
  `+0.299747 m`，+0.764%）、**0 条**走 `> 175°`（本路网无掉头连接器，该分支只有合成 fixture 覆盖，
  但分支本身照抄 —— 源码事实不因不可达而省略）、其余 8 条走直线且长度与 TD-118 **逐位不变**。
- **求交退化守卫**：`|denominator| < 1e-8` ⇒ 控制点取两端点中点（`QuadraticBezierUtils.java:32-34`），
  照抄。
- **`Connection.radian` / `controlPoint` / `path` 在仿真侧零消费者**（`radian` 全库仅定义无取用、
  `path` 是 JavaFX 渲染对象）⇒ 本实现只落**长度**，不落控制点；`src/sim.rs` 全程逐字节不变即其证据。

| 口径 | 用哪个长度 | 说明 |
|---|---|---|
| 连接器相位 `pos` 上界 / zipper 走廊长度 / 逐车道对照 | **三分支端点几何口径**（`geom::connector_endpoint_len`） | TD-118（直线分支）+ TD-119（补 `>175°` / `10–175°` 两个 Bezier 分支）两次破 G1 修成 |

9 条「属性值 vs 长度 vs 夹角 vs 分支」对照表见 `DEV_LOG.md`〈批次 27〉；TD-118 的历史表见
〈TD-118 批次总结〉（**其「夹角」列口径错，以〈批次 27〉为准**）。

### 8.7 `traj_diag` 与端到端 e2e **不可互换**（跨尺度推断陷阱，2026-12-11 批次 32 实测）

**结论：不要用 `traj_diag` 的指标链条去逐步推断 e2e 的同名指标方向。** 两者对同一代码改动的响应可以**方向相反**。

实测证据（批次 32，在四个破 G1 提交各自提交态重建二进制各跑一次 baseline e2e，与 traj 侧对照）：

| 提交 | traj 侧 `stop_events` | e2e 侧停车数 | 方向是否一致 |
|---|---|---|---|
| TD-38 `Road.length` | +24（384→408） | **+26**（130→156） | ✅ 一致，量级也接近 |
| TD-118 `Connector.length` 端点 | −40（408→368） | **+1**（156→157） | ❌ 反向 |
| TD-119 `Connector.length` Bezier | +42（368→410） | **−18**（157→139） | ❌ 反向 |
| TD-78 保持期 0→4 | 0（410→410） | **+18**（139→157） | ❌ 由平转正 |

两侧**净变化**碰巧近似（traj +26 / e2e +27），但那是**正负抵消后的巧合**，不能当可迁移性证据。

**为什么不能互换**（结构性差异，非噪声）：`traj_diag` 是 3700 s 单跑、独立路网与独立投放；e2e 是 3600 s +
训练程序路网 + 180 s 预热 + 每秒停车检测、且车流由训练端控制环驱动。**同一改动影响的车辆集合与时刻不同**
（TD-78 最典型：保持期只作用于「刚出生的车」，两处出生时刻/车辆集合不同 ⇒ traj 0 变化而 e2e +18 停）。

**用法**：`traj_diag` 用于**判定机制是否存在**（如「连接器内是否真有 dwell」）与**逐字节回归判据（G1）**；
**跨到 e2e 的量级/方向必须逐尺度实测**。要归因 e2e 的量，就在对应提交态重建二进制跑 e2e。

出处：`DEV_LOG.md`〈批次 32〉（含 5 点实测表、预注册判定与四条预测偏差）；`PROJECT_REFERENCE.md` §2.2 的批次 32 段只留结论与指针。

### 8.8 `W = L/λ` 是「每 edge1 到达的车辆秒」，**不是**平均停留时间（T-58A 实测，2026-12-13）

ADR-6 的定量支点写成「平均停留时间 `W = L/λ`」，三列为原版 67.0 / 默认 76.4 / `extra=0` 115.2 s。
**这三个数的口径必须读准**，否则会把「每 edge1 到达的车辆秒」误当 sojourn 写进验收或归因：

- **λ 只数 `edge 1` 的到达数**（`r5_accept.py::injection(edge=1)`），而 `L` 是**全部在网车**
  （`mean_vehicle_count`，含匝道 `edge 5`；本路网匝道占 **23.4% / 25.1% / 25.5%**，三列实测）。
- **两个窗口不同源**：`L` 用整跑 `span`（3697 / 3698 s），`λ` 用 **300–3600 s** 验收窗。
- ⇒ 代数式：`W = 车辆秒 × 3300 / (span × N1)`，`N1` = 窗口内 edge1 到达数。
  实测 `W / trip_time_mean` = **1.27**（原版）/ **1.33**（本实现两档），比值随匝道占比与窗口端点漂移。

| 口径 | 原版 | 本实现默认 | `extra=0` |
|---|---:|---:|---:|
| `W = L/λ`（ADR-6 / 票面） | 67.0 s | 76.5 s | 115.2 s |
| **直接每车停留**（`last_seen − first_seen` 均值） | **52.57 s** | **57.44 s** | **86.74 s** |
| 比值 | 1.27 | 1.33 | 1.33 |

**用法**：判读「停留时间花在哪一段」用**直接测得的每车停留**（`tools/dwell_decomp.py` 的四段分解
可与之逐位闭合，闭合差 = `dt`）；`W` 只用于与 ADR-6 / 历史票面数字**逐字对齐**。
两口径的**段份额**一致（批次 58 实测最大差 0.56 pp），故「哪一段占主导」的结论不随口径选择变化 ——
但**绝对秒数不可互换引用**。
