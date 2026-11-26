# CODE_WIKI —— liikesim-rs 技术权威源

> 本文件是**技术细节的唯一权威源**，兼代码导览（文件结构 + 模块职责 = CODE_MAP 职能，不另建 CODE_MAP）。
> 与 `PROJECT_REFERENCE.md`（项目介绍/验收/标定决策/已知差异）**零重叠**：
> 想知道「为什么这么定」看 PROJECT_REFERENCE，想知道「代码里怎么实现、约束是什么」看本文件。
>
> 机械标记（行数/测试数/开关数）由 `scripts/doc_sync.py` 维护，
> 手改会被 `--check` 判漂移。叙述部分无自动校验，改动时请同步更新对应引用。

## 目录

1. [文件结构与模块职责](#1-文件结构与模块职责)
2. [已实现的 socket 接口](#2-已实现的-socket-接口)
3. [关键实现约束（踩过的坑）](#3-关键实现约束踩过的坑)
4. [逆向结论 ↔ 实现对应表](#4-逆向结论--实现对应表)
5. [VSL（可变限速）语义与实现](#5-vsl可变限速语义与实现)
6. [环境变量开关全表](#6-环境变量开关全表)
7. [诊断工具全表](#7-诊断工具全表)
8. [数据格式与口径契约](#8-数据格式与口径契约)
9. [测试基线与验证命令](#9-测试基线与验证命令)
10. [调试](#10-调试)

---

## 1. 文件结构与模块职责

```text
src/
  network.rs   路网 XML 解析（base64、车道属性/实线区间/加速车道、连接器长度、车型、需求）
  sim.rs       仿真内核（Krauss、逐秒泊松需求、LC2013、zipper 合流、VSL 共享开关、BSM）
  server.rs    socket 兼容层（协议分派与响应写帧）
  main.rs      CLI（serve / diag）
  lib.rs       库入口，只做 `pub mod` 声明
  bin/
    parse_diag.rs  路网解析诊断（打印 road/connector/carInput 摘要）
    sim_diag.rs    车辆数增长曲线
    traj_diag.rs   轨迹导出（与 tools/flow_compare.py 配套），stderr 打全部诊断计数器
tools/         诊断/对照工具，见 §7
scripts/       doc_sync.py（文档机械防漂移）
runs/          实测产物（轨迹/统计/日志，勿提交、勿删基准）
```

### 机械标记：源码规模

<!-- doc_sync:begin src_size -->
| 文件 | 行数 |
|---|---|
| `src/bin/parse_diag.rs` | 37 |
| `src/bin/sim_diag.rs` | 23 |
| `src/bin/traj_diag.rs` | 57 |
| `src/lib.rs` | 5 |
| `src/main.rs` | 67 |
| `src/network.rs` | 640 |
| `src/server.rs` | 324 |
| `src/sim.rs` | 3122 |
| **合计** | **4275** |
<!-- doc_sync:end -->

### 模块职责边界

| 模块 | 只做 | 不做 |
|---|---|---|
| `network.rs` | XML → `Network`/`Road`/`LaneInfo`/`Connector`/`CarInput` 数据类 | 不做任何仿真推进 |
| `sim.rs` | 单步物理推进、LC2013、zipper、VSL 开关、BSM 生成、需求投放 | 不做 socket I/O、不解析 XML |
| `server.rs` | 请求分派、响应序列化与写帧 | 不改仿真状态语义（只调 `Simulator` 公有方法） |
| `main.rs` | CLI 参数解析、起服务或跑诊断 | 不含业务逻辑 |

依赖方向单向：`main → server → sim → network`。**`network.rs` 不依赖其余任何模块**。

---

## 2. 已实现的 socket 接口

`start`、`simulationStep`、`simulationRestart`、`getSimulationTime`、`getSimulationSpeed`、
`setRsuSpeedLimit`、`getRsuReceivedBsms`、`getAllVehiclesInfo`、`getSingleVehicleInfo`、
`getVehicleCount`、`getVehicleIdList`、`getEdgeIdList`、`getSingleEdgeInfo`

协议为 TCP **单行 JSON**：`{"clientRequestFunction": ..., "clientRequestParameter": {...}}\n`。

**协议能力边界（已抽干）**：`getAllVehiclesInfo` 可取的属性就是原版
`VehicleValueRetrieval.getSingleVehicleInfo` 那一个大 switch 的全部：
`speed / lastSpeed / acceleration / isTransfer / edgeId / laneId / position / lateralOffset /
x,y,z / angle / routeEdgeId / nextEdgeId / targetLaneIdList / distance / length / width /
maxSpeed / maxAccel / maxDecel / vehicleType`（共 21 个）。
**没有 `gap2pred`、`havePredVehicle`、`predVehicle`、`transferPosRe`** —— 靠协议反推跟驰前车是徒劳的，
需要这类量只能走插桩（`tools/shadow/`）。

---

## 3. 关键实现约束（踩过的坑）

1. **响应必须「内容 + 换行」一次 `write_all`**。分两次写会与客户端裸
   `recv(MAX_BYTE=1024)` 竞争，客户端读到无换行的半条响应，后续请求全部错位。
2. **`getSimulationTime` 返回 `time + timeStep`**（4 位小数），`start` 后为 `0`；
   用「已推进步数 × dt」精确计算，避免两段浮点累加产生 0.1 级漂移。
3. **BSM 的 `nextSequence` 必须等于最后一条 `messages.sequence`**且序号连续；
   `truncated` 恒 `false`（`true` 会被 Python 端当作缓存淘汰直接报错）；缓存上限 100000 条。
4. 路网 XML 里 `<route/>`/`<lane/>`/`<connector/>`/`<rdConnector/>`/`<rsu/>`
   都是**自闭合标签**，quick-xml 报 `Event::Empty`，解析器必须与 `Start` 一并处理。
5. 主链 `1→2→3→4` 中 `2→3` 来自 `<rdConnectors>`，不在 `<connectors>` 里。
6. **Krauss 的 `b = accel2speed(decel) = decel * dt`**（`CarFollowingImpl.maximumSafeStopSpeed`
   源码如此：`double b = this.accel2speed(decel)`；b 是「每步可减掉的速度」）。
   早期笔记把它记成「b 是减速度本身」是**错的**——写成 `decel` 会把安全速度从
   3.27（gap=10 m 的正解）抬到 4.73，跟驰过于激进。
7. **跟驰上限是 `maxSpeedCopy`（XML maxSpeed，33.33），自由流上限才是
   `min(车道限速, maxSpeed)`（30.0）**（`KraussModelImpl.maxNextSpeed` / `freeSpeed`）。
8. **需求是「逐秒泊松分桶 + 入口受阻顺延」**，不是连续指数间隔：λ = volume/(end-start+1)，
   桶键 = `startTime + 1 ..= endTime`（`VehicleDistributionControl.possion`），
   入口车道有车（`pos - (L1+L2)/2 < 10`）时 `waitToDepart` 顺延到下一秒。
9. **跨连接器前视跟驰**：本车道无前车时要看下一路段的车（`VehicleDto.findPredVehicle` 的
   `vehicleDtosOnNextLane` 分支），否则车会在路段末端停住，合流能力被严重低估。
10. **连接器用「下一路段负里程」表示**：`pos ∈ (-conn_len, 0)` 表示车还在连接器上，
    `x_y` 渲染时沿首段方向**向后外推**（早期直接 clamp 到 0，把整条连接器上的车画在路段起点，
    使 9.6% 的样本位置失真）；这样跨节点推进无需单独的 transfer 状态机。

---

## 4. 逆向结论 ↔ 实现对应表

| 语义 | 实现 | 依据 |
|---|---|---|
| 物理步 `timeLength`，整秒才发车 | `Simulator::step` | `docs/03` §1 |
| 逐秒泊松分桶 + 入口顺延 | `DemandSource` / `activate_vehicles` | `docs/03` §2、动态验证报告 §3 |
| Krauss（`maximumSafeStopSpeed` + brakeGap + emergency 修正） | `maximum_safe_follow_speed` | `docs/03` §3.2、`KraussModelImpl` |
| LC2013（意愿累积器/阈值 0.5·0.75/安全间距 10 m/实线禁换/加速车道强制换出/5 次多项式横向轨迹） | `lane_change_decisions` / `advance_lane_changes` | `docs/03` §4、`LC2013ModelImpl` |
| 节点 zipper 合流（到达顺序 + 额外 5 m） | `zipper_constraints` | `docs/03` §3.4、`VehicleFollower.zipperMergeVehicles` |
| VSL 共享车型上限 + 进区 apply/出区 clear | `update_vsl_switch` | 见 §5 |
| 车型/路径/需求解析 | `network.rs` | `docs/04` |

> `docs/` 指逆向事实源仓库 `F:\rs\docs`（不在本项目内）。
> 原版类名均在 `F:\rs\decompiled`（CFR）下，本文引用行号以该份为准。

### 原版关键类与行号速查

| 类 | 路径（相对 `F:\rs\decompiled`） | 本文件引用处 |
|---|---|---|
| `LC2013ModelImpl`（**实际生效的那份**） | `com/nj/simapp/simulation/car/lcmodels/Impl/` | §3.6 换道概率、§4 LC2013、`LS_LC_*` |
| `LC2013ModelImpl`（重复副本，无调用点） | `com/nj/simapp/simulation/car/cfmodels/Impl/` | 仅用于确认 `adjustSpeed` 死代码 |
| `CalculateSpeed` | `com/nj/simapp/simulation/car/cfmodels/Impl/` | §5 VSL、跟驰/自由流分支 |
| `VehicleDto` / `LaneDto` / `DriverType` | `com/nj/simapp/simulation/car/dto/`、`entity/` | 驾驶员常量、车道左右编号 |
| `VehicleManagement` | `com/nj/simapp/simulation/car/execute/` | 入口投放车道选择 |
| `LaneChange` | `com/nj/simapp/simulation/car/execute/` | `mainLaneChange` 调用链 |
| `VehicleFollower` | 搜索 `zipperMergeVehicles` | zipper 合流判据 |

**重要**：`lcmodels/Impl` 才是 `LaneChange.mainLaneChange()` 实际调用的那份；
`cfmodels/Impl` 是重复副本。两份里 `adjustSpeed` 都**零调用点**（见 PROJECT_REFERENCE「已知差异」）。

---

## 5. VSL（可变限速）语义与实现

这是本项目**最容易做错**的一处（源码 + 字节码 + 双端实测三重证据）：

1. **后端**：`config.properties` 里 `VSL.backend=liikeSim`（`drivingClock` 那行是注释），
   所以走 `LiikeSimVslSpeedLimitApplier` → `VehicleInterface.changeVehicleSpeedLimit`。
2. **写入对象是「按车型共享」的 `VehicleType.maxSpeed`**，不是逐车：
   `vehicleDto.getVehicleType().setMaxSpeed(limit/3.6)`。本路网只有 `家用小轿车`(id=3)，
   所以**一辆车 apply 会影响全路网同车型所有车**。
3. **只有自由流被限速**：`CalculateSpeed` 的自由流分支用
   `freeSpeed(veh, min(车道限速, maxSpeed), 车道限速)`；而跟驰分支的速度上限走
   `maxNextSpeed → getMaxSpeedCopy()`。**`maxSpeedCopy` 只在构造时从 XML `maxSpeed` 赋值一次，
   `setMaxSpeed` 不会改它**（字节码核实：`setMaxSpeedCopy` 全 jar 只在 `VehicleType` 内部出现）
   → 跟驰中的车可以跑到 33.33 m/s，不受限速约束。
4. **控制区**：`LiikeSimVslZoneProvider.isInControlZone` = 「加速车道所在路段整幅路面
   + 上游 100 m 延伸」的 Shape（`VehicleInterface.getMergeAreas` +
   `createUpstreamExtension(..., 100.0)`）。本路网 = 路段 3 全部 + 路段 2 末尾 100 m。
5. **进区 apply、出区 clear 的共享开关**：RSU 每 1 s 广播 `VSL_UPSTREAM:<kmh>:<start>:<end>`，
   而 `OBUAppLayer.checkAndClearExpiredVsl` 挂在 **10 Hz** 的 BSM 定时器上。
   apply 机会是 clear 的 1/10，所以这个共享值大部分时间是「已复原」状态。
6. **没有**密度反算控制器、**没有**限幅、**没有**变化率限制：`VSL.rhoTarget`、`speedGain`、
   `baseFreeKmh`、`minSpeedLimitKmh`、`maxSpeedLimitKmh`、`maxSpeedChangeKmhPerSecond`、
   `baseMinKmh`、`densityFilterTimeConstant` 这些键在**字节码里 0 个引用类**（死配置）。

**实测（`tools/vsl_probe.py`，40 km/h = 11.11 m/s，控制区内车辆样本）**：

| 指标 | 原版 A 段（无限速） | 原版 B 段（限速后） | Rust A 段 | Rust B 段 |
|---|---|---|---|---|
| 区内平均速度 (m/s) | 28.61 | 18.90 | 28.94 | 17.50 |
| 区内 p90 | 30.00 | **29.36** | 30.00 | 26.05 |
| 区内最大 | 30.00 | 30.00 | 32.53 | 32.93 |
| **区内超过限速的样本占比** | 1.000 | **0.804** | 1.000 | **0.789** |
| 区外平均速度 (m/s) | 28.32 | 23.67 | 29.36 | 23.11 |

→ 原版的限速**只有约 20% 的样本真正被压到限速以下**（这就是以往实验里
「约束臂机制上离开了 108 但物理上几乎无效」的原因）。本实现复刻了这套共享开关
（`update_vsl_switch`），超限比例 0.789 对 0.804。

> 早期版本把限速当成「对所有车全程硬压」，会把区内速度压到 6.5 m/s、超限比例 0，
> 相当于给了 RL 智能体远大于原版的控速权限——已修正。**改 VSL 前必读本节。**

---

## 6. 环境变量开关全表

全部为环境变量（不是 CLI 参数），`=1` 或数值。**默认值即当前标定构建**。

> **本节（`LS_*`）的布尔开关按「环境变量存在即开启」判定，不是「`=1` 才开启」。** 它们一律用
> `std::env::var(..).is_ok()`（或 `.is_err()` 取反）判**存在性**，取值内容完全不参与判断：
> 因此 `LS_LC_YIELD=0`、`LS_LC_RESET_GAIN=0`、`LS_LC_LINE_BOUND=-1`、`LS_LC_ACCEL_ESCAPE=abc`、
> `LS_NO_LC=999` **全部视为开启**。想关闭就**删除该变量 / 不设它**，不要写 `=0`——
> 写 `=0` 是最容易误判的一种「以为关了其实开着」（实测见 `DEV_LOG.md` T-001 批次与期末审核）。
>
> **数值型开关走另一套判定，不要套用上面这条。** 用
> `std::env::var(..).ok().and_then(|s| s.parse().ok())` 解析，`=0` 是**有效数值**
> （`LS_ZIP_APPROACH=0`、`LS_ENTRY_GAP=0`、`LS_LC_YIELD_GAP=0` 等多处正是「源码字面口径」）；
> 解析失败（如 `=abc`）则**静默回落默认值或默认逻辑**（`Option` 型开关落 `None`），不是报错。

### 6.1 标定项（偏离源码，勿当源码事实）

| 开关 | 作用 |
|---|---|
| `LS_MIN_GAP_EXTRA=<m>` | 跟驰安全间距余量（默认 5.0）。来历与取舍见 PROJECT_REFERENCE「标定参数」 |
| `LS_ENTRY_GAP=<m>` | 入口区（< `LS_ENTRY_ZONE`）内的跟驰安全间距余量（默认 2.0） |
| `LS_ENTRY_ZONE=<m>` | 入口区长度（默认 15 = 原版 `isAvailableDepartureForVehicle` 门槛） |
| `LS_ZIP_APPROACH=<m>` | 标定项：进口车道「到路段末端」多少米内的车也纳入合流队列（默认 30；**`=0` 为源码字面口径**，会使停车 277→112、奖励 −1.93→−0.92） |
| `LS_ZIP_KRAUSS_EXTRA=<m>` | 合流队列跟车时的 Krauss 间距余量（默认 = `min_gap_extra` = 5；**设为 0 即原版口径 7.5 m**，停车 384→18） |
| `LS_MAND_SLOW_DIST=<m>` | 强制换道礼让减速的触发距离（默认无限远 = 全程生效） |

### 6.2 源码字面口径（保持默认即当前行为，`=0`/开关可切到别处）

| 开关 | 作用 |
|---|---|
| `LS_ZIP_GAP=<m>` | zipper 合流额外间距（默认 5.0 = 源码字面） |
| `LS_ZIP_ZONE=<m>` | zipper 作用区半径，**以合流点（连接器末端）为原点**（默认 30 = 源码字面） |
| `LS_CONN_GAP=<m>` | 连接器入口准入：同一连接器尾部车须已推进多少米才准下一辆驶入（默认 0 = 关；实测扫到 24 m 也几乎无影响，因为连接器从未饱和） |
| `LS_ENTRY_FREE_S=<s>` | 入口门控对新车的豁免窗口（默认 0；**非 0 会重叠投放并打死系统**，已被证伪的推断） |

### 6.3 源码缺口补全（已实现但**默认关**，见 PROJECT_REFERENCE「已知差异」）

| 开关 | 作用 |
|---|---|
| `LS_LC_YIELD=1` | 打开换道执行期「目标车道后车让行」（`calculateFollowerSpeedWhenChangingLane`）。实测绑定率仅 1.9%、验收 5/8→4/8 |
| `LS_LC_YIELD_GAP=<m>` | 上述机制的跟驰安全间距余量覆盖（默认沿用位置相关余量；**`=0` = 源码口径**，只减 XML `minGap`） |
| `LS_LC_RESET_GAIN=1` | 换道完成时把四个增益累积器归零（原版 `executeLaneChange` → `initAllParameter`）。实测归一化误差 4.77→4.30，方向对但幅度不够 |
| `LS_LC_PROB=1` | 换道概率改用源码 `calculateLaneChangeProbability`。**与 `LS_LC_RESET_GAIN` 同开会把系统打死**（halting 0.175 / stops 933），两者不可同开 |
| `LS_LC_LINE_BOUND=1` | 补源码 `LaneDto.isLeftLaneChangeAllowed:117-119` 的**位置边界**：`pos ∉ [0, 路段长度]` 时左右两个方向都判禁换。本路网实测**不是死规则**：命中 `116,530` 车辆步；但开关打开后 `merge_speed_ms` 11.271→10.87、`inject_edge1` 0.622→0.613 两项由 ✓ 变 ✗ → **判负、不入默认**（数字见开发日志 T-001e 节） |
| `LS_LC_ACCEL_ESCAPE=1` | 补源码「逃离被占用加速车道」：相邻车道是加速车道且有车 → 无条件想换到该加速车道的**另一侧**，并同时把该车抬成「愿意换道」（源码 `getTargetLane:564-574` + `isWillingToChangeLane:187-191`）。规则本身**不做安全判定**（安全性仍只在执行闸门）。本路网实测**空转**：逃逸尝试中被安全判定否决 **98.73%**（`lc_esc_unsafe` 66,394 / `lc_esc_start` 854）→ **判负、不入默认**（数字见开发日志 T-001f 节） |

### 6.4 实验/对照开关

| 开关 | 作用 |
|---|---|
| `LS_INIT_SPEED=<m/s>` | 投放初速覆盖（诊断用；**已证伪它不改入口 dwell**） |
| `LS_CONN_HOLD=<s>` / `LS_CONN_HOLD_GAP=<m>` | 连接器驻留实验（默认 0 = 关）：进连接器后头 `<s>` 秒内若到下游车道头车总距 < `<m>` 则速度置 0。用来量「硬编码原版 1 s 驻留」的代价——实测形状不对（停车超原版 4–13 倍） |
| `LS_MAND_STOP=1` | 强制换道改用源码字面硬停车（会匝道死锁，仅用于对照） |
| `LS_NO_MANDATORY_SLOW=1` | 关闭强制换道礼让减速（见 PROJECT_REFERENCE「已知差异」第 4 条） |
| `LS_NO_LC=1` / `LS_NO_ZIP=1` / `LS_NO_LOOKAHEAD=1` / `LS_IGNORE_CONN_LEADER=1` | 分别关闭换道 / zipper 合流 / 跨连接器前视 / 把连接器内车辆当前车 |

<!-- doc_sync:begin env_switch_count -->
源码中出现的 `LS_*` 开关名去重后共 **25** 个，本文件登记 **25** 个。

登记完整：源码与文档的开关集合一致。
<!-- doc_sync:end -->

---

## 7. 诊断工具全表

**连接器样本口径（贯穿所有轨迹对照工具）**：原版把连接器上的车标成 `is_transfer=1`
（`position` 是连接器相对里程、0–40 m，`edge` 记**下游**路段）；本实现记 `pos < 0`
（`edge` 仍是**上游**路段）。只按 `is_transfer` 过滤会造成「原版剔了、本实现没剔」的
隐式双口径。**逐车道对照必须两侧同口径剔除**，见 §8.3。

### 7.1 抓原版

| 工具 | 用途 |
|---|---|
| `tools/orig_socket_traj.py` | 从原版（socket 7000，`simapp-socket.jar`）抓 `edge/lane/speed/position/x/y`（**推荐**） |
| `tools/orig_traj.py` | 从原版（HTTP 8010）抓逐车位置轨迹（**教育版 jar，无 OBU，只适合看位置**） |
| `tools/orig_probe.py` | 用**官方 socket 协议**采集扩展属性（`lastSpeed/acceleration/nextEdgeId/routeEdgeId`）；并证明该协议里没有 `gap2pred` |
| `tools/make_port_variants.py` | 生成不同 socket 端口的 `simapp-socket-<port>.jar` 副本（并行跑原版对照用，逐条目校验） |
| `tools/shadow/` | **原版插桩工具链**（类遮蔽，不改 jar 本体）：在 `KraussModelImpl.followSpeed` 入口打印运行时 `gap2pred/predVehicle`。重建步骤见其 `README.md` |

### 7.2 宏观/区域统计

| 工具 | 用途 |
|---|---|
| `tools/flow_compare.py` | 按训练程序的区域口径（vsl/merge/ramp）统计轨迹，输出速度/车辆数/停车/行程时间/换道次数 |
| `tools/flow_compare.py --geometry` | 忽略轨迹 CSV 自带的 edge/lane 列，强制几何分类（与原版同一口径） |
| `tools/r5_accept.py` | **验收对照表**：多个轨迹 CSV 的 7 项可测指标与目标带并排打印（带 ✓/✗），支持 `--geometry` |
| `tools/accept_error.py` | **多配置排序**：按验收带半宽归一化的越界距离总和打分，支持 `--rewards label=value` 并入端到端奖励 |
| `tools/collect_episodes.py` | 汇总多个 run 的 `episodes.csv`，出分布（均值/极值/sd） |

### 7.3 车道/里程维度

| 工具 | 用途 |
|---|---|
| `tools/speed_profile.py` | 路段内沿里程分带的速度/低速占比剖面（**按 edge 聚合**，会抹平车道差异） |
| `tools/lane_band_profile.py` | **分车道分带**速度/占用剖面（保留车道维度）；连接器样本两侧同口径剔除 |
| `tools/lane_occupancy.py` | **逐车道占用/速度**，A（全含连接器）/B（都剔）/C（+300–3600 s）三种口径并排 |
| `tools/window_occupancy.py` | 任意 x 窗口内的平均车辆数/速度/低速占比（判断连接器是否在排队） |
| `tools/lc_positions.py` | **换道时机分布**：按里程分箱统计某 (edge, from_lane→to_lane) 的换道样本（两侧列名自适应） |
| `tools/lc_matrix.py` | **换道矩阵**：按 `(edge, from→to)` 拆换道次数 + 逐车道样本占比/均速 |

### 7.4 入口/停车

| 工具 | 用途 |
|---|---|
| `tools/entry_report.py` | 入口专项：注入率、入口可投放车道占比、新车 dwell |
| `tools/admit_gap.py` | 同车道相邻投放间隔分布（判断入口真实放行容量，两侧通用，不依赖占用推断） |
| `tools/entry_state.py` / `tools/entry_gate.py` / `tools/entry_gate2.py` | 入口占用与门控列联表；**`entry_gate2.py` 是修正版**（剔除 transfer 样本，前两个的结论已被它推翻） |
| `tools/transfer_semantics.py` | **核实 `is_transfer` 语义**：证明 tr=1 是「已在下游连接器上」而非「入口 transfer 态」 |
| `tools/init_speed_map.py` | 投放时刻「前车距 × 前车速度 → 初速」分箱，用于区分公式差异与状态差异 |
| `tools/inject_rate.py` | 按固定窗口统计各 edge 的注入/驶出率（首现时刻法） |
| `tools/halt_breakdown.py` | **按 (edge, lane) 拆停车样本/停车起点**（两侧同一几何口径） |
| `tools/halt_positions.py` | **停车位置的 10 m 分箱直方图**，区分「车道中间礼让」与「合流点排队」 |
| `tools/stop_dwell.py` | **停车时长分布**（mean/p50/p90）与停车起点车道，把「停几次」与「每次停多久」分开 |

### 7.5 专项探针与端到端

| 工具 | 用途 |
|---|---|
| `tools/vsl_probe.py` | VSL 语义对照探针：同一组步骤打两个仿真器，比较限速真实效果（§5 的表就是它出的） |
| `tools/orig_capture.py` | 原版抓包（原始 response 落盘，供离线解析） |
| `tools/run_e2e_train.ps1` | **`--mode train` 端到端验证**：起 serve(7021) → 跑指定回合 → 收尾停服并落 `train.log` |
| `bin/traj_diag.rs` | 本实现的轨迹导出（`traj_diag <net> <end> <out.csv>`），stderr 打需求层与换道诊断计数器 |
| `bin/parse_diag.rs` | 路网解析诊断（road/connector/carInput 摘要） |
| `bin/sim_diag.rs` | 车辆数增长曲线 |

<!-- doc_sync:begin tools_count -->
`tools/` 下脚本共 **28** 个，本文件 §7 登记 **28** 个。

登记完整。
<!-- doc_sync:end -->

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
- 原版：`is_transfer=1` 时 `position` 是连接器相对里程（0–40 m），`edge` 记下游路段。

### 8.3 连接器样本归属（**最容易造成伪结论**）

| | 样本数（典型 3700 s 一轮） | 占总样本 | `edge` 归属 |
|---|---|---|---|
| 原版 `is_transfer=1` | ~185,255 | ~10.3% | **下游**路段 |
| 本实现 `pos < 0` | ~144,093 | ~8.9% | **上游**路段 |

两侧占比接近但**归属方向相反**。做逐车道对照时若不一并剔除，本实现的车道占用会被系统性抬高。
`tools/lane_band_profile.py` 与 `tools/lc_matrix.py` 已默认两侧都剔；
`tools/lane_occupancy.py` 提供 A/B/C 三种口径便于复核。

### 8.4 `[spawn] per_road` 诊断

`per_road` 的值是 `(成功投放辆次, 每秒重试累计次数)`。
**第二个数是「每秒重试」的累计**（会出现 878,052 这种量级），**不是被拒车辆数**；
真正没投出去的是 `deferred` 与本轮注入总数之差。

---

## 9. 测试基线与验证命令

```powershell
cargo build --release                 # 必须干净（无 error）
cargo test --release                  # 29/29 通过
```

### 机械标记：测试清单

<!-- doc_sync:begin test_list -->
| 测试 | 位置 |
|---|---|
| `decodes_base64_and_parses_roads` | `src/network.rs:611` |
| `pos_within_road_covers_closed_interval_boundaries` | `src/network.rs:623` |
| `pos_within_road_treats_nan_as_outside` | `src/network.rs:636` |
| `connector_position_extrapolates_upstream` | `src/sim.rs:2727` |
| `lane_offset_is_consistent_between_interpolate_and_extrapolate` | `src/sim.rs:2737` |
| `degenerate_geometry_falls_back_to_first_point` | `src/sim.rs:2746` |
| `gain_choice_prefers_larger_threshold_margin_when_both_sides_legal_and_safe` | `src/sim.rs:2760` |
| `gain_choice_falls_back_to_willing_side_when_both_sides_legal_but_unsafe` | `src/sim.rs:2786` |
| `gain_choice_reports_dir_not_allowed_when_willing_side_is_the_blocked_one` | `src/sim.rs:2824` |
| `gain_choice_reports_both_directions_blocked_when_neither_side_is_legal` | `src/sim.rs:2856` |
| `gain_choice_picks_the_sole_legal_side_when_it_is_also_willing` | `src/sim.rs:2873` |
| `pick_lane_candidate_prefers_reaching_lane_over_crowded_one` | `src/sim.rs:2905` |
| `pick_lane_candidate_picks_fewer_vehicles_when_priority_ties` | `src/sim.rs:2919` |
| `pick_lane_candidate_keeps_first_seen_on_full_tie` | `src/sim.rs:2933` |
| `pick_lane_candidate_tie_break_semantics_stay_distinct` | `src/sim.rs:2945` |
| `pick_lane_candidate_returns_none_for_empty_candidates` | `src/sim.rs:2956` |
| `leftmost_lane_has_no_left_direction` | `src/sim.rs:2982` |
| `rightmost_lane_has_no_right_direction` | `src/sim.rs:2991` |
| `middle_lane_has_both_directions` | `src/sim.rs:3000` |
| `solid_line_at_position_blocks_only_that_side` | `src/sim.rs:3009` |
| `solid_line_within_lookahead_blocks_even_when_position_is_clear` | `src/sim.rs:3019` |
| `solid_line_behind_position_does_not_block` | `src/sim.rs:3029` |
| `road_length_bound_none_falls_back_to_solid_line_semantics` | `src/sim.rs:3039` |
| `road_length_bound_blocks_both_directions_outside_road` | `src/sim.rs:3065` |
| `single_lane_road_disables_both_directions` | `src/sim.rs:3082` |
| `accel_escape_moves_away_from_occupied_right_acceleration_lane` | `src/sim.rs:3098` |
| `accel_escape_moves_away_from_occupied_left_acceleration_lane` | `src/sim.rs:3104` |
| `accel_escape_checks_left_neighbour_first_when_both_sides_occupied` | `src/sim.rs:3112` |
| `accel_escape_does_not_trigger_without_occupied_acceleration_lane` | `src/sim.rs:3118` |

共 **29** 个测试，分布在 `src/network.rs`, `src/sim.rs`。
<!-- doc_sync:end -->

现有 29 个测试全部是**纯函数**测试，无一构造仿真状态：`network.rs` 3 个（base64 解包解析 +
位置边界 `pos_within_road` 的闭区间四点与 `NaN` 各 1 个），`sim.rs` 26 个——几何/解析 3 个、
换道增益分支的目标分类器 `classify_gain_target` 5 个（输入布尔量/增益 → 期望的侧向或
「无目标原因」枚举）、相邻车道候选选择器 `pick_lane_candidate` 5 个（候选的「能否直达」/
车辆数 + 次级比较键 → 期望的车道号）、左右方向允许判定 `lane_change_allowance` 9 个
（邻车道存在 / 实线区间 / 前视窗口 / 可选路段长度上界；后 2 个锁的是 `Some(..)` 分支语义，
`LS_LC_LINE_BOUND=1` 打开时才由调用点传上界）、逃逸方向谓词 `accel_escape_side` 4 个
（只吃「左/右邻是有车的加速车道」两个布尔量 → 逃往哪一侧；1 个锁「两侧都占时左邻优先」）。
**物理内核（跟驰/zipper/需求/换道执行）仍无单元测试**——它依赖车道占用索引与步骤时序，
无法在不构造仿真的前提下断言，其正确性靠「默认构建逐字节可复现 + 两侧轨迹对拍」保障，
见 PROJECT_REFERENCE「验收基线」。补测试的候选方向登记在 `TECH_DEBT.md` TD-03。

### 主入口冒烟（不做端到端时的最快验证）

```powershell
# 3700 s 轨迹导出，约 53 s；stderr 会打 [stats] SimStats 全部计数器
.\target\release\traj_diag.exe `
  "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml" `
  3700 runs\smoke.csv

# 验收 7 项并排
cd tools; python r5_accept.py ..\runs\smoke.csv:smoke

# 归一化误差排序（多配置对比时用）
python accept_error.py ..\runs\a.csv:A ..\runs\b.csv:B
```

### 文档一致性检查

```powershell
python scripts/doc_sync.py --check    # CI/pre-commit 用；漂移则非零退出
python scripts/doc_sync.py --write    # 重算并写回机械标记
```

---

## 10. 调试

- `LIIKESIM_LOG_REQ=1`：把每对请求/响应摘要写入 `_req.log`。
- `traj_diag` 的 stderr 在每 6000 步打一次进度，结束时打 `[stats] SimStats {...}` 与
  `[spawn] peak_deferred=... per_road=...`（口径见 §8.4）。
- `SimStats` 全部字段（`veh_steps`、`mandatory_slow`、`zip_slow`、`lookahead_lead`、`free`、
  `dual_occupy`、`conn_blocked`、`lc_yield`、`lc_will_left/right`、`lc_left/right_unsafe`、
  `lc_start_left/right`、`lc_no_target`、`lc_try_mand/gain`、`lc_nt_mand/gain`、
  `lc_nt_mand_unsafe`、`lc_nt_both_blocked`、`lc_nt_dir_not_allowed`、`lc_line_bound_hit`、
  `lc_esc_will/start/unsafe`）
  都是**每步计数累计**，用于定位瓶颈而非语义。
- `lc_line_bound_hit` 的口径：本次换道决策中，位置边界（`pos ∉ [0, 路段长度]`，见
  `network.rs::pos_within_road`）否决了**至少一个原本被实线判定放行**的方向的车辆步数。
  **只在 `lane_change_decisions` 这一处计数**（`preferred_change_lane` / `has_safe_change_target`
  两处虽同样接上界，但不计数，避免同一车辆步被记多次）。只有 `LS_LC_LINE_BOUND=1` 时才可能
  非零；开关关闭（默认）时恒为 0。
- `lc_esc_*` 的口径（逃逸被占用加速车道，`LS_LC_ACCEL_ESCAPE=1` 才可能非零，默认恒 0）：
  `lc_esc_will` = 逃逸规则把「增益未达阈值、本不愿换道」的车抬成愿意换道的车辆步数
  （计数点在**意愿判定段**，对应源码 `isWillingToChangeLane:187-191`）；
  `lc_esc_start` = 逃逸选定的目标车道**实际发起**换道的车辆步数（口径同 `lc_start_*`，过闸门+概率）；
  `lc_esc_unsafe` = 逃逸选定的目标车道被**执行闸门**否决的车辆步数。
  三者只统计逃逸目标，**不替代** `lc_left/right_unsafe` / `lc_start_*`（逃逸发起/被拒同时照常记入后者）。
  前置判据口径：`lc_esc_unsafe / (lc_esc_start + lc_esc_unsafe)`，> 0.90 判「空转」。
- `lc_no_target` 的拆分口径（`lc_try_*` = 进入目标选择的车辆步数，`lc_nt_*` = 其中返回「无目标」的车辆步数）：
  `lc_nt_mand + lc_nt_gain == lc_no_target`；`lc_nt_both_blocked + lc_nt_dir_not_allowed == lc_nt_gain`。
  后两者的划界由纯函数 `classify_gain_target` 唯一给出（「两侧方向都不可用」vs「意愿侧方向不可用」）。
- **安全拒绝的归属（T-001c 起的口径）**：目标选择只回答「想去哪」，安全判定只在执行闸门
  一处（源码两段式：`getTargetLane:389-393` 返回车道 → `changeLane:87` 一票否决）。因此：
  - `lc_left_unsafe` / `lc_right_unsafe` = **选定了方向但闸门拒绝**，**含强制分支**；
  - `lc_no_target` = 只剩「方向不可用」一类，**不含**任何安全拒绝；
  - `lc_nt_mand_unsafe` **恒为 0**（强制分支不再在选目标层过滤不安全候选）；恒 0 是**代码结构
    的后果**（T-001c 删掉了唯一计数点，字段此后无写入点），**不是恒等式、不是可证伪的探针**——
    不要拿它做回归校验，口径见 `PROJECT_REFERENCE.md` §2.3.1；
  - `lc_no_target` 的下降必然伴随
    `lc_left_unsafe` 等量的上升（重分类，非行为变化——核对口径见 `PROJECT_REFERENCE.md` §2.3.1）。
- 跑着 `liikesim-rs.exe` 时 `cargo build` 会因 exe 占用失败 → 先 `Stop-Process`。