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
  network.rs     路网 XML 解析（base64、车道属性/实线区间/加速车道、连接器长度、车型、需求）
  geom.rs        纯几何（无仿真状态）：车道横向偏移、XY → (edge,lane,pos) 反解、连接器反解、
                 车道边界垂距、前推路径点、车道几何折线长 `lane_polyline_len`、路段段方向角
                 `segment_longitudinal_radian`、Java 浮点文本 `java_float`
  sim.rs         仿真内核（Krauss、逐秒泊松需求、LC2013、zipper 合流、VSL 共享开关、BSM）
                 + M2 起持 `signals: IntersectionTable`（`new()` 建 / `reset()` 重建 /
                 整秒分支推进相位 / 速度循环信号停线 / zipper 绿灯过滤）
  vehicle_api.rs M1 车辆实体族 23 条命令装配（参数解析 → Simulator 调用 → 响应串）
                 + 22 属性单一装配 `vehicle_attrs`；协议侧只经 `dispatch` 一个入口
                 + 协议文本格式化 `java_list`（Java List 文本）/ `java_double`（错误串里的数字文本）
  signal.rs      M2 信号族相位内核（交叉口构型 / 相位环 `phaseTime` / 整秒 `phase_change` 时钟 /
                 连接器灯色查询 `light_of`）；纯逻辑，可脱离仿真单测
  signal_api.rs  M2 信号族 7 条命令装配（参数解析 → `IntersectionTable` 调用 → 响应串）；
                 协议侧只经 `dispatch` 一个入口，`server.rs` 用与 `vehicle_api` 并列的 `Option` 链尝试
  lane_state.rs  M3 车道动态覆盖层 `LaneOverlay`（限速/开闭/限行）；**旁挂**而非就地改 `Network`，
                 `reset()` 清空即恢复 XML 默认；三个惰性访问器不复制默认值
  road_api.rs    M3 路段族 4 条命令装配（参数解析 → `Simulator` 读 → 响应串）；协议侧只经自己
                 的 `dispatch`（表内 4 条，由 `server.rs` 的 `Family::Road` 分派）
  lane_api.rs    M3 车道族 6 条命令装配（3 读 + 3 写 → `LaneOverlay`）；协议侧只经自己的 `dispatch`
  detector.rs    M4 采集点表：路网采集点**定义** + 逐秒统计状态（`CapturePoint` 的
                 `vehicleNum` / `vehicleAverageSpeed` 两张逐秒表）；`rebuild()` 整表重建即丢弃写入
  detector_api.rs M4 检测器族 4 条命令装配（参数解析 → `DetectorTable` 读 → 响应串）；
                 两段式前缀分类（`mod prefix` + `InfoError{Param,Domain}` + `render()`）
  obstacle.rs    M5 障碍物**状态表**（追加式列表 + 按 id 取值的视图，同 id 后写覆盖）+ 落石多边形
                 生成（顶点数 6~13 等概率、角度精确 `2πi/n` 无抖动、半径 `size*(0.7+u*0.6)`）；
                 **不依赖内核任何类型**，纯数据层
  obstacle_api.rs M5 障碍物族 2 条命令装配（`addObstacle` 写侧 / `getAllObstaclesInfo` 读侧）；
                 三个前缀（`请求失败：` / `添加障碍物失败：` / `获取障碍物信息失败：`）；
                 三属性回读走 `round_double`（**不是** `round_float`，见 §2.10）
  people.rs      行人**状态表**（`PeopleTable`：id 顺序列表 + 三个 pending 队列 adds/removals/moves）
                 + 落地语义 `process_pending`（顺序恒 adds → removals → moves）；
                 **不依赖内核任何类型**；外部行人从不由内核推进（位置只被 `moveSinglePeople` 改）
  people_api.rs  行人族 5 条命令装配（3 写 + 2 读），五个前缀（`请求失败：` / `添加行人失败：` /
                 `移动行人失败：` / `移除行人失败：` / `获取行人信息失败：`）；四属性回读走 `round_double`
  nmv_api.rs     非机动车族 5 条命令装配（**零状态**：只复刻参数校验顺序，全部通过后一律
                 `请求失败：非机动车运行管理器尚未绑定`）；**不实现** runtime / 属性白名单（原版不可达）
  proto_util.rs  TD-51 协议工具模块（`java_list` / `fail_with` / `int_param` / `finite_f32_param` /
                 `string_list` / `int_list` / `round_float` / `round_double` /
                 `java_float_text` / `java_double_text`）；当前消费者 =
                 `detector_api` + `obstacle_api` + `people_api` + `nmv_api` + `result`（两份结果文件的数值文本）
  result.rs      T-801 结果记账容器（`ResultRecorder`：按车分组的轨迹采样表 + 队列表 + 两份 CSV 文本）；
                 **只读观察**——不进 `sim.rs`，由服务端构造期持有
  result_api.rs  T-801 结果族 1 条命令装配（表头/CRLF/文件名/落盘/容错）；协议侧只经 `dispatch`
                 一个入口，落盘根 `C:\simfiles\` 由构造期注入、协议参数不参与
  server.rs      socket 兼容层（13 条既有命令的分派、响应写帧、`COMMAND_FAMILY_TABLE` 表驱动族分派
                 （表内 57 条 / 9 族）+ 11 条内联命令）
  main.rs        CLI（serve / diag）
  lib.rs         库入口，只做 `pub mod` 声明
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
| `src/detector.rs` | 477 |
| `src/detector_api.rs` | 1277 |
| `src/geom.rs` | 1342 |
| `src/java_number.rs` | 669 |
| `src/lane_api.rs` | 1527 |
| `src/lane_state.rs` | 348 |
| `src/lib.rs` | 24 |
| `src/main.rs` | 488 |
| `src/network.rs` | 1906 |
| `src/nmv_api.rs` | 757 |
| `src/obstacle.rs` | 489 |
| `src/obstacle_api.rs` | 1184 |
| `src/people.rs` | 443 |
| `src/people_api.rs` | 1588 |
| `src/proto_util.rs` | 966 |
| `src/queue_stat.rs` | 401 |
| `src/result.rs` | 602 |
| `src/result_api.rs` | 1288 |
| `src/road_api.rs` | 1962 |
| `src/server.rs` | 2459 |
| `src/signal.rs` | 2296 |
| `src/signal_api.rs` | 1669 |
| `src/sim.rs` | 11697 |
| `src/vehicle_api.rs` | 3579 |
| **合计** | **39555** |
<!-- doc_sync:end -->

### 模块职责边界

| 模块 | 只做 | 不做 |
|---|---|---|
| `network.rs` | XML → `Network`/`Road`/`LaneInfo`/`Connector`/`CarInput` 数据类 | 不做任何仿真推进 |
| `geom.rs` | 无状态几何：反解、边界垂距、前推点、`java_float` 浮点文本 | 不读仿真状态、不掷骰、不写任何字段、**不做 List/嵌套结构文本**（那在 `vehicle_api.rs`） |
| `sim.rs` | 单步物理推进、LC2013、zipper、VSL 开关、BSM 生成、需求投放、M1 新增状态字段、M2 相位时钟推进与信号门控 | 不做 socket I/O、不解析 XML、不拼协议响应串 |
| `signal.rs` | 相位构型建表（`phases` / `phase_time` / `phase_light` / `now_light`）、相位环重走与时钟平移、整秒 `phase_change`、`light_of` 连接器灯色查询 | 不做 socket I/O、不推进车辆、不改 `Network` |
| `signal_api.rs` | M2 信号族 7 条命令的参数解析与响应串、`dispatch` 唯一入口 | 不改仿真语义（只调 `IntersectionTable` 公有方法与 `Simulator` 公有方法） |
| `vehicle_api.rs` | M1 23 条命令的参数解析与响应串、22 属性装配、`dispatch` 唯一入口、协议文本格式化（`java_list` / `java_double`） | 不改仿真语义（只调 `Simulator` 公有方法与 `geom` 纯函数） |
| `server.rs` | 既有 13 条命令的请求分派、响应序列化与写帧；**命令族规范表 `COMMAND_FAMILY_TABLE`（表内 57 条 / 9 族）表驱动分派** + 11 条内联命令；表外命令落兜底串 | 不含 M1–M6 命令逻辑（新增能力一律在对应 `*_api` 加 arm，并在同表登记一行） |
| `lane_state.rs` | M3 车道动态覆盖层的**唯一存储**（`LaneOverlay`）与三个惰性访问器：`speed_limit` / `is_open` / `is_banned`；`reset()` 清空 | 不做协议 I/O、不拼响应串、不改 `Network`（旁挂）、不复制 XML 默认值 |
| `road_api.rs` | M3 路段族 4 条命令的参数解析与响应串、9 属性白名单、`dispatch`（族入口，表内 4 条） | 不改仿真语义（只调 `Simulator` 公有读方法与 `round4_f32`）；**不转发到 `lane_api`** |
| `lane_api.rs` | M3 车道族 6 条命令（3 读 + 3 写）的参数解析与响应串、7 属性白名单、3 条写入 → `LaneOverlay`、`dispatch`（族入口，表内 6 条） | 不改仿真语义（只调 `Simulator` 公有方法与 `LaneOverlay` 写方法） |
| `detector.rs` | 采集点表的**唯一存储**（`DetectorTable`：按 `(edge,lane)` 分桶 + 逐点按秒样本）与写入语义：`rebuild` / `sample`（半开区间、多命中）；读访问器 `id_list` / `point` / `is_empty` | 不做协议 I/O、不拼响应串、不做窗口聚合（窗口在协议层） |
| `java_number.rs` | **Java 数值语义的唯一入口**（TD-53；收敛前这套语义在协议层散成 **6 份副本**）：`round_float`（`Utils.roundFloat`：**f32 算术** + `int` 饱和 `±2^31`）/ `round_double`（`Utils.roundDouble`：**f64 算术** + `long` 饱和 `±2^63`）/ `float_text`（`Float.toString` 文本）；`NaN` / `Infinity` 文本的唯一实现是 `pub(crate) special_text` | 不做参数解析、不读仿真状态、**不复刻 `Double.toString` 的常规量级形态**（那仍在 `proto_util::java_double_text`，两条差异见 §2.12 与已知差异 #47）；三套语义**不得互相替代**（`1e9` 上 `round_float` 给 `214748.36`、`round_double` 给 `1000000000.0`） |
| `proto_util.rs` | 协议层共享的 Java 文本与参数解析 **13 个公开名 = 10 个定义在本模块 + 3 个再导出**：本模块定义的 `java_list` / `java_string_list` / `fail_with` / `REQUEST` / `int_param` / `finite_f32_param` / `string_list` / `int_list` / `java_int_value` / `java_double_text`，加上 **`round_float` / `round_double` / `java_float_text`**（TD-53 起是 `java_number.rs` 的同名 `pub use` 再导出，**定义只在 `java_number.rs`**；`java_double_text` 仍留此处 —— 它与 `float_text` 的极端量级差异是已登记的非零行为面，不属搬迁范围） | 不含任何命令语义；**只剩 `int_list` 有私副本**：`lane_api` / `road_api` / `signal_api` / `vehicle_api` 各 1 份（`git grep -c 'fn int_list' -- src` = 5 处定义 = 1 公共 + 4 私有），TD-104 按「三组语义」判**有意不合并** ⇒ 不是 TD-51 遗留；⚠ `round_float` ≠ `round_double` 且 `java_float_text` ≠ `java_double_text`（后者在 `\|v\| < 1e-4` / `>= 1e16` 出指数形态，见 §2.12 与已知差异 #47） |
| `detector_api.rs` | M4 检测器族 4 条命令的参数解析与响应串、4 属性白名单、`interval` 窗口聚合、`dispatch`（族入口，表内 4 条） | 不改仿真语义（只调 `DetectorTable` 读访问器与 `proto_util` 纯函数） |
| `obstacle.rs` | M5 障碍物状态的**唯一存储**（`ObstacleTable`：追加式列表 + 按 id 取值的视图）与落石形状生成（确定性 LCG，`1+n` 次抽样）；`push_rock` / `clear` / `len` / `view` / `iter` | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**（`Simulator` 持它，反向不成立）；不在读侧重新生成形状 |
| `obstacle_api.rs` | M5 障碍物族 2 条命令（1 写 + 1 读）的参数解析与响应串、3 属性白名单、`dispatch`（族入口，表内 2 条）；入口 `f32` 窄化、三属性回读 `round_double` | 不改仿真语义（只调 `Simulator::place_rock` 与 `ObstacleTable` 读访问器）；**不建模车辆受阻**（§2.10 末） |
| `people.rs` | 行人状态的**唯一存储**（`PeopleTable`：顺序 id 列表 + 三队列）与落地语义：写侧 `push_add` / `push_move` / `push_remove` / `process_pending` / `clear`，读侧 `has_id` / `len` / `ids` / `get` / `pending_counts` | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**；**不推进行人**（外部行人只由命令改位置） |
| `people_api.rs` | M6 行人族 5 条命令（3 写 + 2 读）的参数解析与响应串、四属性白名单、`dispatch`（族入口，表内 5 条）；`peopleId` 只收 JSON 字符串 + 早失败；入口 `f32` 窄化、四属性回读 `round_double` | 不改仿真语义（只调 `Simulator::people`（`PeopleTable`）的写/读方法与 `proto_util` 纯函数；内核**没有** `Simulator::place_person`，入队全在 `people_api` 私有 `place_person`）；**不做 vehicle 让行**（§2.11） |
| `nmv_api.rs` | M6 非机动车族 5 条命令的**参数校验顺序**（零状态）+ `dispatch`（族入口，表内 5 条）：全部通过后一律 `请求失败：非机动车运行管理器尚未绑定` | 不实现 runtime / 状态机 / 几何 / 属性白名单；**不物化成功串**（原版不可达，无消费者的 `const` 会破 `^warning:` 门） |
| `result.rs` | T-801 结果记账的**唯一存储**（`ResultRecorder`：`BTreeMap<车辆编号, 有序采样>` + 队列表）与两份 CSV 文本：`push_trajectory` / `push_queue_row` / `record_step` / `clear` / 两个 `*_csv_text`；口径细节见 §2.12 | 不做协议 I/O、**不写仿真器任何字段**（只借只读引用）、不参与任何排序键 / 随机源；不落盘（那是 `result_api`） |
| `queue_stat.rs` | **队列聚合口径的唯一实现**（TD-91，从 `result.rs` 切走的一种变化原因）：哪些车参与（在路段相位 `on_road_phase()` + `speed < 0.1`）、车道范围（`node_id != 0`）、长度用**几何折线长** − 车里程、`floor()` 且起点 `0.0`；唯一公开入口 `record_queue` | **不碰任何文本拼装**（队列 CSV 的列序 / `CRLF` / 数值文本与轨迹 CSV 是**同一种**变化原因 ⇒ 留 `result.rs`）；不写 `Simulator` 任何字段（只读）；不排序行（最终序在 `queue_csv_text`） |
| `result_api.rs` | T-801 结果族 1 条命令（`showSimulationResult`）：表头 + 行文本 → 两份文件（命名让位 / 各自独立容错 / 写失败仍回成功串）；`dispatch` 是族入口 | 不聚合（只问 `ResultRecorder` 要文本）；**不读客户端参数**（落盘根是构造期注入的 `C:\simfiles\`） |
| `main.rs` | CLI 参数解析、起服务或跑诊断 | 不含业务逻辑 |

依赖方向单向：`main → server → {result_api, vehicle_api, signal_api, road_api, lane_api, detector_api, obstacle_api, people_api, nmv_api, sim} → {geom, signal, lane_state, detector, obstacle, people, proto_util} → network`；
`result`（记账容器）**在 `server` 与 `sim` 之间**：它依赖 `sim`（只读 `&Simulator`）与 `geom` / `proto_util`，
`result_api` 依赖 `result`，二者都不反过来被 `sim` 依赖（同「协议层调内核」方向）。
`obstacle.rs` / `detector.rs` / `people.rs` 同层：**内核（`sim`）依赖它们、它们不依赖内核**（`rock_polygon` 只收 `&mut u64` 种子，
LCG 本身是 `sim::lcg` 的 `pub(crate)` 单份实现）⇒ 无环；`obstacle_api` / `people_api` 才是反向依赖 `sim` 的那一层。
`network.rs` 与 `geom.rs` **不依赖任何上层模块**（`geom` 只依赖 `network` 的类型）；
`vehicle_api` / `road_api` / `lane_api` / `detector_api` / `obstacle_api` / `people_api` / `result` 不反被 `sim` 依赖（方向永远是"协议层调内核"）；
`nmv_api` **不读仿真状态**（终态串与参数无关，只走 `proto_util::fail_with`），故不属"协议层调内核"那一条也不构成例外；
`road_api` 与 `lane_api` **互不依赖**（同级的两个族入口，分别由 `Family::Road` / `Family::Lane` 分派，见 `CONSENSUS.md` §10 的订正）；
`proto_util` 被 `detector_api` / `obstacle_api` / `people_api` / `nmv_api` / `result` 消费（TD-51 第一 + 第二阶段 + T-801-02 升格），**目前不依赖任何模块**。

---

## 2. 已实现的 socket 接口

**共 68 条 = 13 条既有 + 23 条 M1 车辆实体族 + 7 条 M2 信号族 + 8 条 M3 路段/车道族 + 4 条 M4 检测器族 + 2 条 M5 障碍物族 + 10 条 M6 行人/非机动车族 + 1 条 T-801 结果族**
（算式：`13 + 23 + 7 + 8 + 4 + 2 + 10 + 1 = 68`）
（M1 于 2026-11-27 交付、M2 于 2026-11-30、M3 于 2026-12-02、M4 于 2026-12-03、M5 于 2026-12-04、M6 于 2026-12-05、
**T-801 结果族于 2026-12-05 交付**，批次总结均见 `DEV_LOG.md`）⇒ socket 功能边界 **68/68 全实现，无未实现命令**。
**命令族口径**（`src/server.rs` 的 `COMMAND_FAMILY_TABLE` + `Family` 枚举）：**表内 57 条 / 9 族**
（车辆 23 / 信号 7 / 路段 4 / 车道 6 / 检测器 4 / 障碍物 2 / 行人 5 / 非机动车 5 / 结果 **1**）
+ `dispatch` 里的 **11 条内联命令** = **68**（`57 + 11 = 68`）；「表内 vs 内联」的归属由单测双向锁定
（`every_family_dispatch_arms_equal_its_claim_list_and_table_entries`，T-801-10）。
权威算术行在 `TO-TICKETS.md` 批次 18 的〈数量闭合〉；该文件 L38-43 是 **M4 收尾时点快照** 55/13，已就地标注。

> **M3 的算术（`43 + 8 = 51`，不是 53）**：M3 从路线图的 31 条里取 **8** 条新增
> （`getMultipleEdgesInfo` / `getAllEdgesInfo` / `getLaneIdList` / `getSingleLaneInfo` /
> `getAllLanesInfo` / `setLaneSpeedLimit` / `setLaneOpen` / `setLaneVehicleTypeRestriction`）。
> 另 **2 条是口径校正**（`getEdgeIdList` / `getSingleEdgeInfo`）——它们**本来就在既有 13 条里**，
> 校正不增条数，**不能额外 +2**。权威算式见 `TO-TICKETS.md`〈数量闭合〉。
> 历史注记：`spec.md` AC-B9 与 T-308 票面初版都曾写成 **53**，是算术错，2026-12-02 已订正。
协议为 TCP **单行 JSON**：`{"clientRequestFunction": ..., "clientRequestParameter": {...}}\n`。

### 2.1 既有 13 条（`src/server.rs`）

`start`、`simulationStep`、`simulationRestart`、`getSimulationTime`、`getSimulationSpeed`、
`setRsuSpeedLimit`、`getRsuReceivedBsms`、`getAllVehiclesInfo`、`getSingleVehicleInfo`、
`getVehicleCount`、`getVehicleIdList`、`getEdgeIdList`、`getSingleEdgeInfo`

### 2.2 M1 新增 23 条（`src/vehicle_api.rs::dispatch`，唯一入口）

**写入 10 条**：`setSingleVehicleSpeed`、`setMultipleVehiclesSpeed`、
`setSingleVehicleAcceleration`、`setMultipleVehiclesAcceleration`、
`setSingleVehicleMaxSpeed`、`setMultipleVehiclesMaxSpeed`、
`setSingleVehicleRoute`、`setMultipleVehiclesRoute`、
`setSingleVehicleTargetLane`、`setMultipleVehiclesTargetLane`

**读取 8 条**：`getMultipleVehiclesInfo`、`getDepartedVehicleIdList`、`getArrivedVehicleIdList`、
`getAllVehiclesStatistics`、`getSingleVehicleDistanceToLaneLeft`、
`getSingleVehicleDistanceToLaneRight`、`getSingleVehicleDistanceToLaneCenter`、
`getSingleVehicleForwardPathPoints`

**增删摆位 5 条**：`addVehicle`、`addVehicleXY`、`moveSingleVehicle`、`moveMultipleVehicles`、
`removeVehicle`

逐条的参数、语义与**成功串/失败串原文**以 `.scratch/parity-m1/CONSENSUS.md` §1 为规格、
以原版在线实测（`tools/orig_cmd_probe.py` 的黄金响应 + `tools/m1_parity_diff.py` 的逐字段 diff）为仲裁；
协议冒烟 `tools/proto_smoke.py` 逐字断言这 23 条 + 5 条负例（M1 阶段 35 项断言；
M2/M3/M4 各自追加自己的节后，**断言数与命令数只在 §7.6 的工具行写一处**，此处不重复数字）。
`dispatch` 返回 `None` = 不认领，交回 `server.rs` 的既有分支（最终落 `请求失败：未实现 <func>`）。

### 2.3 M2 新增 7 条（`src/signal_api.rs::dispatch`，唯一入口）

**读取 4 条**：`getTrafficLightIdList`、`getSingleTrafficLightInfo`、
`getMultipleTrafficLightsInfo`、`getAllTrafficLightsInfo`

**写入 3 条**：`setCurrentPhaseId`、`setPhaseState`、`setPhaseDuration`

参数名照抄原版：`getTrafficLightIdList` 无参；`getSingleTrafficLightInfo` 取
`trafficLightId:int` + `attributes:List<String>`；`getMultipleTrafficLightsInfo` 取
`trafficLightIdList:List<int>` + `attributes`；`getAllTrafficLightsInfo` 取 `attributes`；
三条写入分别取 `(trafficLightId, phaseId)` / `(trafficLightId, phaseId, state)` /
`(trafficLightId, phaseId, duration)`。
属性白名单**只有 3 个**：`currentPhaseId` / `isCyclePoint` / `phases`（与车辆族的 22 项**不混用**）。
规格与逐字串的出处：`.scratch/m2-signals/CONSENSUS.md` §1.1/§3；原版实测
`.scratch/m2-signals/evidence/probe-signals.json`；
对拍工具见 §7.6（`tools/m2_parity_diff.py`，黄金语料 `tools/golden/m2_signals.json`）。

> **两条防误用提示（训练侧接这族命令前必读）**
>
> 1. **`getTrafficLightIdList` 回的是 Java `List.toString()` 文本 `[1, 2]`，不是 JSON 数组**——
>    没有引号、逗号后带一个空格，空表是 `[]`。训练端现有解析是 `strip("[]").split(",")`，
>    带引号（即真正下发 JSON 字符串数组）会把引号当成 id 的一部分；
>    且**元素顺序不可依赖**（原版来自 `HashMap.keySet()`，本实现用 `BTreeMap` 给出确定序，
>    两者都只是「集合」语义）⇒ 按**集合**比，不按序比。
> 2. **`isCyclePoint` 在本路网恒 0，但这是「采样结论」不是「公式恒 0」**——
>    公式是 `nowCycleTime == cycleTime ? 1 : 0`，本实现按公式直译；
>    `phaseChange` 在同一函数内就把 `nowCycleTime` 归 1，客户端因此观察不到相等那一刻。
>    **不要**据此把实现写成常量 0（`is_cycle_point_is_computed_not_constant_zero` 会红）。

### 2.4 属性白名单：**22 项**（三处读取共用同一装配函数）

`speed` `lastSpeed` `acceleration` `isTransfer` `edgeId` `laneId` `position` `lateralOffset`
`xCoordinate` `yCoordinate` `zCoordinate` `angle` `routeEdgeId` `nextEdgeId` `targetLaneIdList`
`distance` `length` `width` `maxSpeed` `maxAccel` `maxDecel` `vehicleType`

`getAllVehiclesInfo` / `getSingleVehicleInfo`（既有）+ `getMultipleVehiclesInfo`（M1 新增）三处
共用 `vehicle_api::vehicle_attrs`，**属性值只有一种答案**；差异只在「未知属性键」的处理
（既有命令静默忽略、新命令报错，见 §2.5 末行）。

> **纠错（2026-11-27，带计数证据）**：本文件 2026-11-26 版曾写「`getAllVehiclesInfo` 可取的属性
> 就是原版 switch 的全部（共 21 个）**已完整覆盖**」——**该断言不成立**。M1 前的 `src/server.rs`
> 实测 `Select-String -Path src\server.rs -Pattern 'wants\("' | Measure-Object` = **14**（`getAllVehiclesInfo`）、
> `getSingleVehicleInfo` 那条路径只发 **12** 个（复核记录见 `.scratch/parity-m1/CONSENSUS.md` 附录 A）；
> 原版 `VehicleValueRetrieval.getSingleVehicleInfo` 的 switch 白名单是 **22** 个 case
> （`research-protocol-semantics.md` §2.11 逐 case 抄录），本文件旧版把它记成 21 也是漏计。
> **现状**：M1 把三处收敛到单一装配函数后为 **22 项白名单**，其中
> **4 个统计属性（`edgeTravelTime` / `edgeEntranceTime` / `edgeAverageSpeed` / `edgeAverageAcceleration`）
> 只属 `getAllVehiclesStatistics`，与 22 项两套不混用**——向 `getMultipleVehiclesInfo` 请求统计属性
> 会报 `未知车辆参数请求: {a}`，向 `getAllVehiclesStatistics` 请求 22 项之一会报
> `未知车辆统计参数请求: {a}`。
> **仍然没有** `gap2pred`、`havePredVehicle`、`predVehicle`、`transferPosRe` —— 靠协议反推跟驰前车是徒劳的，
> 需要这类量只能走插桩（`tools/shadow/`）。

### 2.5 四类返回形态（**不可混用**）

| 形态 | 命令 | 样例 |
|---|---|---|
| **中文成功串** | 写入 10 条 + 增删摆位 5 条（M1）+ 写入 3 条（M2） | `设置车辆速度成功` / `添加车辆成功` / `设置信号灯相位持续时间成功`；失败一律 `前缀：内层消息` |
| **JSON** | `getAllVehiclesInfo`、`getSingleVehicleInfo`、`getMultipleVehiclesInfo`、`getAllVehiclesStatistics` + M2 读取 3 条 + `getSinglePeopleInfo`（M6） | `{"1_0_1": {"speed": 17.37, "isTransfer": 0, …}}`；车辆族数值全部 4 位四舍五入，**信号族全是整数/字符串，无 4 位舍入问题**；行人族只回 4 个属性（`xCoordinate` / `yCoordinate` / `zCoordinate` / `angle`） |
| **Java List 文本** | `getDepartedVehicleIdList`、`getArrivedVehicleIdList`、`getSingleVehicleForwardPathPoints`、`getTrafficLightIdList` + `getPeopleIdList`（M6） | `[1_0_1, 5_1_1]` / `[1, 2]`（逗号 + 空格、**无引号**）、空 `[]`；嵌套 `[[x, y, z], …]` |
| **Float 文本** | `getSingleVehicleDistanceToLane{Left,Right,Center}` | `1.75` / `0.0` / `-1.0`（整数值带 `.0`） |

要点：**Java List 文本必须让 `json.loads` 失败**（训练程序用 `strip("[]").split(",")` 解析，
发 JSON 字符串数组会把引号当成 id 的一部分）；`isTransfer` 是 **Integer `0`/`1`，不是 bool**
（原版 getter 返回 `Integer`；训练侧 `bool(0/1)` 安全）；未知 attribute 在**新命令**上报错、
在既有命令上静默忽略（后者属 Q-A 的 B 半，未在 M1 落地）。

> **M2 的两处形态细节**：① `getSingleTrafficLightInfo` / `getMultipleTrafficLightsInfo` /
> `getAllTrafficLightsInfo` 的 JSON 是 **`{id: {…}}`**，Gson 把 `Integer` 键序列化成字符串键；
> ② `getMultipleTrafficLightsInfo` 对不存在的 id **静默跳过（部分成功）**，而
> `getAllTrafficLightsInfo` 的 `attributes` **缺失即报错**——与车辆族「缺失视为全量」相反。
> 逐字串与负例表见 §2.3 末的出处链接。

### 2.6 transfer 四元组口径（连接器相位）

| 口径 | `isTransfer` | `edgeId`/`laneId` | `position` |
|---|---|---|---|
| 路段上 | `0` | 当前 `edge`/`lane` | `pos`（车中心里程） |
| 连接器相位 | `1` | **上游**（`conn.from_edge/from_lane`） | **连接器进度** `pos + conn.len ∈ (0, len)`，正数 |

`xCoordinate/yCoordinate` 由几何反算（本实现不存 x/y）；`zCoordinate` 恒 `0.0`；
`angle` = 车辆所在段的纵向方位角（度）；`targetLaneIdList` 在本路网恒 `[]`。

### 2.7 `routeEdgeId` 双口径

| 情形 | 值 |
|---|---|
| 自然车（从未被路径命令改写） | **行程终点边**（本路网 = 4） |
| `setSingleVehicleRoute` 设过 `routeMap` | `routeMap[当前边]`（`"1 2"` ⇒ 2） |
| 跨到**无 key** 的边 | `-1`（车辆仍按自然链继续行驶，`nextEdgeId` 不因此变 −1） |
| 路径走完 | `-1`（`nextEdgeId` 也 `-1`） |

原版是**可变字段**（`VehicleDto.routeEdgeId`），只在「命令命中当前边」与「驶入新边」两处改写；
本实现照实落成 `Vehicle.route_edge: RouteEdge`（`Unset` = 从未被计划改写），**不能**由
`route_map` + `route` 纯函数推出——见 §10。

`RouteEdge` 是三态枚举（TD-27），替换了原 `Option<i32>`：`Unset` / `Exhausted`（计划耗尽）
/ `Planned(i32)`。选枚举而非 `Option` 是因为 `Some(-1)` 与 `None` 语义完全不同，
一个 `Option` 兼两义会把「无值」与「计划耗尽」混成同一个值；此外 `Planned(-1)`（计划表明确
登记 −1）与 `Exhausted`（表里没这一条）在旧口径下都是 `Some(-1)`，无法区分。**协议出口数值
不变**：`Planned(e)` ⇒ `e`、`Exhausted` ⇒ `-1`、`Unset` ⇒ 继续按上表回落到
`routeMap[当前边]` / 自然终点边。

### 2.8 M3 新增 10 条（`src/road_api.rs::dispatch` / `src/lane_api.rs::dispatch`，**两个族入口：表内 4 + 6 条**）

> **「10 条」≠「+10 条」**：其中 8 条是新增，`getEdgeIdList` / `getSingleEdgeInfo` 2 条是
> **口径校正**（已属既有 13 条）；协议总数因此 43 → **51**（见 §2 顶部算术块）。

**路段读 4 条（`road_api.rs`）**

| 命令 | 参数 | 返回形态 |
|---|---|---|
| `getEdgeIdList` | 无 | Java List 文本 `[1, 2, 3, 4, 5]`（**既有命令校正**：旧实现的 `format!("{:?}")` 与 Java 文本恰好同形不等于等价） |
| `getSingleEdgeInfo` | `edgeId:int` + `attributes:List<String>` | 单层 JSON `{attrs}`（**既有命令校正**） |
| `getMultipleEdgesInfo` | `edgeIdList:List<int>` + `attributes` | JSON `{edgeId: {attrs}}` |
| `getAllEdgesInfo` | `attributes` | JSON `{edgeId: {attrs}}` |

**车道读 3 条（`lane_api.rs`）**

| 命令 | 参数 | 返回形态 |
|---|---|---|
| `getLaneIdList` | 无 | Java List 文本 `[1, 2]` |
| `getSingleLaneInfo` | `edgeId:int` + `laneId:int` + `attributes` | 单层 JSON `{attrs}` |
| `getAllLanesInfo` | `attributes` | 两层嵌套 JSON `{edge: {lane: {attrs}}}` |

**车道写 3 条（`lane_api.rs`，全都写 `LaneOverlay`）**

| 命令 | 参数 | 成功串 |
|---|---|---|
| `setLaneSpeedLimit` | `edgeId` + `laneId` + `speedLimit` | `设置车道限速成功` |
| `setLaneOpen` | `edgeId` + `laneId` + `isOpen` | `设置车道开闭状态成功` |
| `setLaneVehicleTypeRestriction` | `edgeId` + `laneId` + `vehicleTypeRestriction:List<int>` | `设置车道限行类型成功` |

#### 属性白名单（逐字，与车辆族 22 项、信号族 3 项**三套不混用**）

**路段 9 项**（`road_api.rs` 的 `ROAD_ATTRS`）：
`name` `haltingNumber` `vehicleNumber` `vehicleAverageSpeed` `laneNumber`
`timeEntranceVehicleCount` `timeExitVehicleTravelTimeList` `timeVehicleAverageSpeed`
`timeVehicleAverageAcceleration`

**车道 7 项**（`lane_api.rs`）：
`haltingNumber` `vehicleNumber` `vehicleTypeRestriction` `isOpen` `vehicleAverageSpeed`
`laneLength` `speedLimit`

未知键 ⇒ **报错**（`未知路段参数请求: {a}` / `未知车道参数请求: {a}`，**冒号 + 空格**）。
这与车辆族的 `AttrMode::Legacy`「空 = 全量、未知静默」**相反**，与信号族「报错」同族。

#### 三处必须知道的形态细节

1. **`vehicleTypeRestriction` 是 JSON 数组、且元素被提升为 Double**：`[1.0,2.0]`（不是 `[1,2]`，
   也不是 Java List 文本）。依据 T-301 原版在线实测（`open_items.O1`）：
   `setLaneVehicleTypeRestriction(3,1,[1,2])` 后 `getSingleLaneInfo` 的原串是
   `{"vehicleTypeRestriction":[1.0,2.0]}`。机理：写入侧存的是 Gson 反序列化后的 `Double`，
   读侧 `ArrayList<Integer>` 再经 Gson 序列化 ⇒ 元素带 `.0`。空表回读是 `[]`。
2. **`isOpen` 是 Integer `1`/`0`**（`lane.isAvailable() ? 1 : 0`），**不是 bool**；
   训练端 `bool(value)` 安全，但**逐字断言要求 `1`/`0`**。
3. **多条读的语义与 M2 相反**：`getMultipleEdgesInfo` 对不存在的 id **先收集全部再统一报错**
   （`路段[9, 99]不存在`，Java `ArrayList.toString()` 形态 = 逗号 + 空格），**不做部分成功**；
   而 M2 的 `getMultipleTrafficLightsInfo` 是**静默跳过**。同一个 "batch" 词两种语义，
   **不许抽公共 helper 抹平**。

> `attributes` 缺失 / 非列表 / 含非字符串 ⇒ 三条不同错误串（`attributes不是列表类型` /
> `attributes中包含非字符串类型`），且除 `getLaneIdList` / `getEdgeIdList` 外
> **缺失即报错**（不是「缺失视为全量」）。`getAllLanesInfo` 的校验是**惰性**的
> （在原版 `EdgeValueRetrieval:347-359` 的 `getSingleLaneInfo` 内）⇒ **空路网返回 `{}`、不报错**；
> `getAllEdgesInfo` 同理（`EdgeValueRetrieval:272-279`）。
>
> 逐字串、负例表与逐字段对拍记录的出处：`tools/golden/m3_roads.json`（T-301 原版在线实测）、
> `.scratch/m3-roads/evidence/T-304.md` / `T-305.md`、`tools/m3_parity_diff.py`（§7.6）。

### 2.9 M4 新增 4 条（`src/detector_api.rs::dispatch`，**族入口：表内 4 条**）

> **2 条真实现 + 2 条忠实复刻的退化命令**。聚合语义在 `src/detector.rs`（采集点表 + 按秒样本），
> 协议层只做「窗口 + 舍入」。**退化是契约不是 bug**（见下「两条退化命令」），
> 后人不得「顺手修好」——修了就与原版协议面分叉。

| 命令 | 参数 | 返回形态 |
|---|---|---|
| `getDataCaptureIdList` | 无（原版 `params=null`） | Java List 文本 `[7, 8, 9]`（逗号 + **一个空格**、**无引号**），空表 `[]`；顺序**升序**（本实现裁定，与 `getEdgeIdList` 同一处分） |
| `getSingleDataCaptureInfo` | `dataCaptureId:int` + `interval:int` + `attributes:List<String>` | 单层 JSON `{attrs}`；属性 4 个（见下） |
| `getMultipleDataCapturesInfo` | `dataCaptureIdList:List<int>` + `interval` + `attributes` | **退化**：非空 ⇒ `获取数据采集点信息失败：数据采集点[7, 8]不存在`（`", "` 分隔）；`[]` ⇒ `{}` |
| `getAllDataCapturesInfo` | `interval` + `attributes` | **退化**：恒 `{}`，且**循环前 0 段校验**（`interval=0`、`attributes` 非列表都 `{}`） |

#### 两条退化命令：语义与根因（**契约，不得修**）

| 命令 | 语义 | 根因（源码结构事实） |
|---|---|---|
| `getMultipleDataCapturesInfo` | 非空 id 列表**恒**报「不存在」（哪怕 id 真实存在、且已有样本）；**唯一**成功路径是空列表 ⇒ `{}` | 逐 id 查「速度样本表」，该表在原版**恒空**（唯一写入点 `initDataCapturePoint` 零调用点）⇒ 每个 id 都进 `fail`；`fail` 为空时不抛 ⇒ `[]` 自然得 `{}` |
| `getAllDataCapturesInfo` | 恒 `{}`；`interval`/`attributes` **一律不校验** | 遍历同一张恒空表 ⇒ 循环体一次都不执行；校验写在循环内 ⇒ 整条命令**没有**校验段 |

⇒ 一个结构（恒空速度样本表）同时解释两种输出；**复用 `getSingle` 的校验链会与原版相反**
（`getAll` 在 `interval=0` 时必须返回 `{}` 而不是错误串）。两条命令的对照测试互为证伪：
`mc1_mc2_*`（非空报错 vs 空表 `{}`）与 `ac6_ac7_*`（`{}` + 0 段校验）。

#### `getSingleDataCaptureInfo` 的 5 段校验顺序（不可换）

| 段 | 条件 | 内层消息 |
|---|---|---|
| 1 | id 不在采集点表 | `数据采集点{id}不存在` |
| 2 | `attributes` 不是数组 | `attributes不是列表类型` |
| 3 | `attributes` **任一**元素不是字符串（**全量预检，先于任何属性求值**） | `attributes中包含非字符串类型` |
| 4 | 属性求值期：`interval <= 0`（**只对两个统计属性生效**） | `时间间隔{interval}非正整数` |
| 5 | 属性求值期：`interval > 当前整秒`（同上） | `时间间隔{interval}大于当前仿真时间{time}，数据尚未统计` |

**属性白名单 4 个（惰性求值）**：`edgeId`→`roadNo`、`laneId`→`laneNo`（**两者都不查 `interval`**）、
`vehicleNumber`、`vehicleAverageSpeed`（**两者各自查 `interval`**）。未知属性 ⇒
`未知数据采集点参数请求: {attr}`（**冒号 + 一个空格**，在遍历到它时才报）。
⇒ `time=0` 时请求 `["edgeId","laneId"]` **正常返回**、请求含统计属性则报段 5 —— 这是惰性求值的可观测判据。

#### `interval` 窗口与舍入口径

- 窗口 = 整秒 `time-interval+1 ..= time`（共 `interval` 个秒键，缺键跳过）；
- `vehicleNumber` = 窗口内各秒车数**求和**（无车 ⇒ `0`）；
- `vehicleAverageSpeed` = 各秒 `avg*num` 求和后 ÷ 总车数（**按车数加权**）；`sum == 0` ⇒ `-1.0`（**含 `.0`**）。
  ⚠ 与**采样侧**的「按车等权均值」不是同一口径（采样侧每来一辆车滚动更新均值），**不可合并实现**；
- 四舍五入走 `proto_util::round_float`（f32 乘 → f64 加 0.5 → f32 除，见 §3 第 17 条）。

#### 采样链路（本族唯一的写侧契约）

| 项 | 契约 |
|---|---|
| 触发位置 | 车辆**路段相位**位移之后（连接器相位不采样） |
| 守卫 | `d > 0.01`（`d = 本步速度 × dt`）⇒ 否则本步不产样本 |
| 区间 | **半开 `[start, end)`**（`start`/`end` 先按 f32 收窄再宽化，与源码 `(double)(float)` 一致） |
| 遍历 | 命中 `(edge, lane)` 桶内**全部**采集点，**不得首命中即 return** |
| 秒键 | **步后整秒**（`step()` 的整秒自增在 `update_vehicles()` 之前） |
| 速度值 | 本步用于算位移的那个速度（`next_speed`） |
| 跨节点支 | 采 `(v.pos, road_len)` 一段，连接器段不采 |
| `reset()` | **整表重建** ⇒ 样本归零（等价原版每次 `start` 造全新实体）；**不实现跨 `start` 累积** |

#### 不锁桶序 / 不锁键序（口径）

原版 `getDataCaptureIdList` 的顺序是 `HashMap.keySet()` 的**桶序**（容量 16/32/64 三组序不同，
**容量依赖、不是契约**），JSON 键序同样如此 ⇒ 对拍**不锁**这两样：列表走**集合**比、
JSON 走**键集合 + 值**比（`tools/m2_parity_diff.py` 的 `set_text` / `json_semantic` 两模式）。
跨 `start` 累积（原版累积、本实现不累积）已登记白名单 `M4A`（`PROJECT_REFERENCE.md` §4）。

> 逐字串与负例表的出处：`tools/golden/m4_datacapture/orig_responses.json`（原版在线实测的逐字节副本）、
> `tools/golden/m4_datacapture/m4_dcp.json` / `m4_empty.json`（机械搬运的对拍语料）、
> `.scratch/m4-datacapture/evidence/{T-411..T-417}.md`；对拍入口 `tools/m2_parity_diff.py --golden <语料>`（§7.6），
> 真 socket 冒烟见 `tools/proto_smoke.py` 的 detector 节（双实例）。

---

### 2.10 M5 新增 2 条（`src/obstacle_api.rs::dispatch`，**族入口：表内 2 条**）

| 命令 | 参数 | 成功返回 | 失败串 |
|---|---|---|---|
| `addObstacle` | `type`（字符串）+ `size` / `x` / `y`（数字，全必填） | 逐字 `添加障碍物成功` | 外层解析：`请求失败：<键名>不是数字类型` / `请求失败：type不是字符串类型`；族内：`添加障碍物失败：塌方事件尚未实现` / `添加障碍物失败：未知的障碍物类型: X`（**冒号 + 一个空格**） |
| `getAllObstaclesInfo` | `attributes`（字符串数组） | JSON `{"Rock_0":{…}}` | 一律族前缀 `获取障碍物信息失败：…`（**本命令外层零解析 ⇒ 没有 `请求失败：` 分支**） |

**四条不可换的契约（都踩过坑）**

1. **`Rock_0` 顶替**：编号恒 `"Rock_0"`，与追加次数无关（源码 `RockfallEvent.java:40` 的
   `"Rock_" + count.get()`，而 `count` 从不自增）。内部是**追加式列表**（加两块 = 列表 2 项）
   但**视图恒单键**、值为**最后**一块（等价 `HashMap.put` 顶替）。在线实测 P10/P11。
   **两层分工**：`proto_smoke` 只断视图（socket 面看不到列表长度）；
   「列表长度 == 2」由 `src/obstacle_api.rs::two_rocks_grow_list_but_share_one_map_key` 承载。
2. **零坐标变换**：`x`/`y` 是**屏幕坐标原样**，不投影到路网、不校验合法性
   （那属 `addVehicleXY` 的语义）。负坐标、离路网极远的坐标都必须成功（在线 P12/P12b）。
3. **数值口径用 `round_double`，不是 `round_float`** ⚠ 本批**第一号 Critical 风险**：
   两者是**两个不同的原版函数** —— `round_double` = `Utils.roundDouble`（全程 `f64` +
   `Math.round(double)` 的 **long** 饱和 `±2^63`）；`round_float` = `Utils.roundFloat`
   （全程 `f32` + `Math.round(float)` 的 **int** 饱和 `±2^31`）。实测分歧率 **13.84%**
   （坐标 ∈ `[-1000,1000]`）～ **99.82%**（`≥1e6`）。**判别点 `x = 1e9`**：
   正确得 `1000000000.0`，误用 `round_float` 得 `214748.36`（差 4 个数量级）。
   ⚠ **黄金语料里的坐标（`104.6015` / `200.0` / `-12.5` / `34.25` …）恰好全落在两函数的
   无分歧带** ⇒ 照黄金语料写测试会「全绿却抓不到错」，判别点必须用大坐标。
   （与 M4 C4「常量 `12345.0` 变异全绿」同类；判别对由 `proto_util::tests::round_double_is_not_round_float` 钉住。）
   另有入口 **`as f32 as f64` 窄化**（源码 `ClientRequest:1663` 的 `.floatValue()`）：
   不窄化时坐标第 4 位小数分歧 **10.06%**，而既有全部实测样本都是 f32-精确数 ⇒ 零判别力；
   判别点 `x = 10.00005`（窄化得 `10.0` / 不窄化 `10.0001`）。
4. **「空列表零值校验」的控制流形状**（`ObstacleValueRetrieval.java:27-70`，**三条互为证伪对**）：
   ```text
   1. attributes 是不是 List            ← 循环外，恒执行
   2. 全部元素是不是 String（全量预检）  ← 循环外，恒执行、先于任何属性求值
   3. for 每个障碍物:                    ← 列表空 ⇒ 一次不进 ⇒ 零值校验
        3a. for 每个 attr: switch        ← 未知属性在这里抛（内层）
        3b. put(id, info)                ← 内层空也 put
   ```
   ⇒ 空列表 + 未知属性 ⇒ `{}`（**不报错**）；有障碍物 + 未知属性 ⇒ 报错；
   空列表 + 非列表 `attributes` ⇒ **仍报形态错**。三条同时绿才证明该结构，缺一条就退化成恒绿。

**本族零新增开关**（仍 25 个 `LS_*`）：能力面由**命令调用**触发，不调用即零行为 ——
默认路径（`traj_diag`）从不调 `addObstacle` ⇒ 障碍物表恒空、不碰任何车辆字段 ⇒
**轨迹逐字节不变**（G1 背书）。这与 `AGENTS.md` §3.1「新增偏离必须有开关」**不冲突**：
那一条管的是「不依赖命令调用、会改变默认运行行为」的偏离（M1 车辆族同理）。

**车辆受阻不建模**：`isVehicleObstructed` 在原版**恒 `false`**（数据链双向断链，
是契约不是缺陷）⇒ 落石**不改变**任何车辆动力学。详见 `PROJECT_REFERENCE.md` §4 #34。

### 2.11 M6 新增 10 条（`src/people_api.rs::dispatch` / `src/nmv_api.rs::dispatch`，**两个族入口：表内 5 + 5 条**）

> 行人 5 条（**真实现，状态在内核**）+ 非机动车 5 条（**忠实复刻的退化族，零状态**）。
> 返回形态按 §2.5 分类：`getPeopleIdList` 属「Java List 文本」、`getSinglePeopleInfo` 属「JSON」、
> 其余 8 条属「中文成功串 / 失败串」。**协议面 57 → 67**。

**行人族 5 条（`src/people_api.rs`）**

| 命令 | 参数 | 成功返回 | 失败串 |
|---|---|---|---|
| `addPeopleXY` | `peopleId`（**JSON 字符串**，必填）+ `peopleTypeId`（整数）+ `x` / `y` / `z` / `angle`（数字，全必填） | 逐字 `添加行人成功`，且**只在 `pending_adds` 里多一条**（表不变） | 外层解析：`请求失败：peopleId不是字符串类型` / `请求失败：peopleId不是整数` / `请求失败：<键名>不是数字类型` / `请求失败：peopleTypeId不是数字类型`；族内：`添加行人失败：行人 {原始串} 已存在，无法重复生成` |
| `moveSinglePeople` | `peopleId` + `x` / `y` / `z` / `angle`（同必填；`angle` 参与合成 velocity，`z` 读后丢弃） | 逐字 `移动行人成功`，**只入 `pending_moves`** | 外层解析同上；族内：`移动行人失败：行人 {原始串} 不在路网中` |
| `removePeople` | `peopleId`（必填） | 逐字 `移除行人成功`，**只入 `pending_removals`** | 外层解析同上；族内：`移除行人失败：行人 {原始串} 不在路网中，无法移除` |
| `getPeopleIdList` | 无 | **Java List 文本**，顺序 = 入队序（如 `[3, 1]`、`[]`） | **无失败分支**（见下「不可达」） |
| `getSinglePeopleInfo` | `peopleId` + `attributes`（字符串数组） | **JSON 对象**：`{"xCoordinate":…, "yCoordinate":…, "zCoordinate":0.0, "angle":…}`（键序升序，见 `PROJECT_REFERENCE.md` §4 #39） | 五段顺序见下 |

**`getSinglePeopleInfo` 的五段校验顺序（不可换，`Impl/PedestrianValueRetrieval.java:35-71`）**

```text
1. peopleId 是 JSON 字符串？                      否 ⇒ 请求失败：peopleId不是字符串类型          （D3 改写，原版关连接）
2. parse::<i32>() 成功 且 表内找到首个同 id？      否 ⇒ 获取行人信息失败：行人{原始串}不在路网中   （id 两侧无空格）
3. attributes 是数组？（proto_util::string_list）  否 ⇒ 获取行人信息失败：attributes不是列表类型
4. 全部元素是字符串？（同一函数内的**全量预检**）  否 ⇒ 获取行人信息失败：attributes中包含非字符串类型
5. 逐属性 match 四白名单                          未知 ⇒ 获取行人信息失败：未知行人参数请求: {attr} （冒号 + 恰好一个空格）
```

**空格不对称是契约**（在线 P12–P14 / P3 实测）：取值侧 `行人{id}不在路网中` **无空格**；
改状态侧 `行人 {id} 已存在，无法重复生成` / `行人 {id} 不在路网中` **id 两侧各一空格**。
第 1 段先于第 3 段是**实测结论**（P18：不存在 id + 坏 `attributes` ⇒ 报 id 错而不是形态错）。

**非机动车族 5 条（`src/nmv_api.rs`）——退化族：只复刻校验顺序，终态串恒「未绑定」**

| 命令 | 校验顺序（不可换） |
|---|---|
| `getNonMotorIdList` | **零校验**（连参数都不读） |
| `getSingleNonMotorInfo` | `nonMotorId` → `attributes` 缺失 → 非列表 → 元素类型 |
| `addNonMotorXY` | `nonMotorId` → `nonMotorTypeId` → `x` → `y` → `z` → `angle` |
| `moveSingleNonMotor` | `nonMotorId` → `x` → `y` → `z` → `angle` |
| `removeNonMotor` | `nonMotorId` |

全部通过后**一律** `请求失败：非机动车运行管理器尚未绑定`（原版 `NonMotorRuntimeRegistry.java:29-35`
抛 `IllegalStateException`，未捕获异常 ⇒ 关连接零响应；本仓按 D3 改写成 `请求失败：` + 内层串）。
参数错的四类内层串：`缺少字符串参数` / `缺少整数参数` / `缺少数值参数` / `缺少attributes参数` /
`attributes必须是列表` / `attributes中包含非字符串类型`（复刻 `ClientRequest.java:1646-1862` 的外层助手）。
`nonMotorId` 支持 `nonMotorId` / `non_motor_id` 两种键（`first_present` 别名）；NMV 的整数取值是
`Number.intValue()` 语义（**向零截断 + 饱和**），**不是**行人族的 `Integer.parseInt`（只收整值浮点）——
两族刻意不同，不可抽公共 helper。

**四条不可换的契约（都踩过坑）**

1. **pending 边界**：`add` / `move` / `remove` 在**命令时刻只查表、只入队**，落地发生在下一次
   `step()` 的**单点**（§3 第 19 条）。⇒ 同一窗口两次 `add("1")` **都成功**（族内查重看表不看 pending），
   落地成两条同 id；`move(1)`+`remove(1)` 同窗口 ⇒ removals 先删人、moves 静默跳过。
2. **`peopleId` 只收 JSON 字符串 + 早失败**：数字形态（`1`）⇒ `请求失败：peopleId不是字符串类型`；不可解析整数
   （`"abc"` / `"1.0"` / `""`）⇒ `请求失败：peopleId不是整数`，**绝不毒化整局**。原版这条手误是**永久毒化**
   （在线 P37：`add` 回成功 → 此后每步 `仿真步进失败：For input string: "abc"` → 连 `simulationRestart` 都救不回）。
3. **f32 窄化 + `round_double`**：入口 `x`/`y`/`z`/`angle` 走 `proto_util::finite_f32_param`
   （`as f32 as f64`），四属性回读走 `round_double`（不是 `round_float`）。判别点
   `x=1000000.05 ⇒ 1000000.0625`（f32 间距 0.125）；`angle=270 ⇒ -90.0`（`atan2` 值域 + `1.14` 速度常量）。
4. **跨 `start` / `simulationRestart` 都清空**：`Simulator::reset()` 同时清 `people` 与三个 pending 队列
   —— 与原版「`start` 不清 `pedestrians2`」相反，属**已知差异**（`PROJECT_REFERENCE.md` §4 #37，理由同 M4 G2）。

**不可达 / 不复刻的面（明确不实现，不造投机面）**

| 面 | 为什么不实现 |
|---|---|
| `获取行人列表失败：` 前缀 | `getPeopleIdList` 只遍历列表 + `String.valueOf`，抛不出异常（`PedestrianValueRetrieval.java:24-31`） |
| `getSinglePeopleInfo` 的 `-2^30` 缺省坐标 | 四个取值函数只在该命令内调用，而段 2 已做存在性校验 ⇒ 不可达 |
| NMV 的 `attributes不是列表类型`（行人族那条串） | 外层 `listValue` 已保证是 `List` ⇒ NMV 侧的形态判断恒假；两族串**不同层不同义** |
| NMV 的 `nonMotorTypeId == null ⇒ 1` 兜底 | socket 面 `intValue(null)` 先抛 `缺少整数参数`，兜底拿不到 null |
| NMV 的 3 条成功串 | 必须先绑定 runtime（原版唯一绑定点是 GUI 输入表，本架构无该通道）⇒ 永不可达；不物化 `const`（会破 `^warning:` 门） |
| 行人 social-force 推进 / 车辆让行顾问 / `externalControlled` 标志 | 见 `PROJECT_REFERENCE.md` §4 #35 / #38；前者会让默认路径出现原版没有的分叉，后两者在原版本路网无消费者 |

**本族零新增开关**（仍 25 个 `LS_*`）：能力面由命令调用触发，不调用即零行为 ——
默认路径（`traj_diag`）从不调行人/NMV 命令 ⇒ 三个 pending 队列恒空、`process_pending()` 是空表上的
空操作 ⇒ **轨迹逐字节不变**（G1 背书）。机制级论证见 `CONSENSUS.md` §4。

### 2.12 T-801 新增 1 条（`src/result_api.rs::dispatch`，**第 9 族「结果族」：表内 1 条**）

> 结果族只含 **1** 条命令，是协议面**最后闭合**的一条（`68 = 11 内联 + 57 表内`）。与 M1–M6 的实体族不同，
> 它**不读写任何实体状态**：把服务端构造期就一直在攒的**只读记账**序列化成两份文件。口径的规格源是
> `spec.md` §4.1–§4.7，实测事实是 `CONSENSUS.md` F1–F6（原版在线探针）。

| 命令 | 参数 | 成功返回 | 失败返回 |
|---|---|---|---|
| `showSimulationResult` | **无**（客户端参数对象整体忽略，任何键——含 `path`/`dir`——都不参与落盘位置） | 逐字 `显示仿真结果成功`，连接保持存活、后续命令照常 | `显示仿真结果失败` **不可达**（原版只在内层抛异常时产生且消息被吞两次；本实现落盘错误一律「仍回成功」，见下〈错误处理〉） |

#### 落盘形态（每调用两份文件）

| 项 | 契约 |
|---|---|
| 根目录 | **硬编码** `C:\simfiles\`（`result_api::DEFAULT_RESULT_DIR`）；**不做**环境变量覆盖（命令即触发面）、协议参数不参与（威胁模型 R3）；目录不存在则创建（原版同构） |
| 文件名 | 当前 Unix **毫秒**时间戳（13 位）+ `-simQueue.csv` / `-simTrajectory.csv`；**每份文件各取一次**戳 ⇒ 同一对文件的两个戳可以不同 |
| 覆盖语义 | 每次调用必然生成新名字 ⇒ **永不覆盖**。同一毫秒内连打会撞名（本实现写盘是微秒级，原版靠 HSSF 的百毫秒耗时天然错开）⇒ 撞名就 `+1 ms` 让位，**有界 1000 次**；让位耗尽后交 `File::create` 决定成败（不 panic、不死循环，该分支未单测） |
| 行尾 / 编码 | `,` 分隔、**CRLF** 行尾、UTF-8、文件末尾无多余空行；表头行同样以 CRLF 结束 |
| 空数据语义 | **队列恒写**（可以只有表头 = 47 B = 45 B UTF-8 + CRLF）；**轨迹没有任何采样时不建文件** ⇒ 空场景（`start` 后未步进就调用）只产 1 个文件 |
| 两份文件的关系 | **各自独立容错**：一份建/写失败不影响另一份，也不用 `?` 串联（`?` 会把错误漏出命令边界 = R1 违例形态） |

#### `-simQueue.csv`：表头逐字 `时间,路段编号,车道编号,排队长度`

| 列 | 取值 | 文本形态 |
|---|---|---|
| `时间` | 步后时刻（`Simulator::current_time()` 收窄 `f32`） | `java_float_text` ⇒ 整数带 `.0`（`3.0` 不是 `3`） |
| `路段编号` / `车道编号` | `i32` | **整数**文本（不是浮点文本） |
| `排队长度` | `floor(max over 参与车 (车道几何折线长 − 车里程))` | `java_float_text`（`0.0` / `15.0`） |

队列口径的**四条源码事实**（每条都有变异实验背书，见 `DEV_LOG.md`〈T-801 批次总结〉变异表 N1–N4）：

1. **只覆盖 `lane.nodeId != 0` 的车道**（`VehicleStatistics.java:386-399`）。本路网 11 条车道里 9 条命中
   （road1×2 / road2×3 / road3×3 / road5×1；road4 的两条 `nodeId="0"` 排除）⇒ 队列行数恒 `1 + 步数 × 9`。
   节点号存于 `Network::lane_node_ids` **侧表**（`lane_node_id()` 访问器；缺属性/坏值 ⇒ `0`）——
   **未**给 `LaneInfo` 加字段：那会让 `src/sim.rs` 的 11 处结构体字面量编译失败，与本批「`sim.rs` 零 diff」硬门互斥
   （详见 `DEV_LOG.md` 的否证清单）。
2. **长度用车道几何折线长**（`geom::lane_polyline_len`），**不是** XML `length` 属性 —— 见 §8.5。
   本路网同一条路两者差 `0.0075 m`，跨整数边界时取整会差 1；原版读的是几何值（`VehicleDto.getTravelPosRe`
   取 `Road.getLength()`，而原版 `Road` 是 sprite 层几何对象）。
3. **只算 `speed < 0.1` 的车**：原版是 `(double) speed.floatValue() < 0.1`（先 f32 收窄再比 double 字面量）。
4. **连接器相位不参与**（原版车进连接器即被移出车道表）：本实现的等价判据是「里程非负」。
   起点 `0.0` 只增不减 ⇒ 车越过车道末端时结果是 `0` 而不是负数。

每步**每车道一行**（无车的车道也写 `0.0`），行序按 `(时刻, 路段, 车道)` **升序** —— 原版来自
`edgeDtoToLaneDto` / `laneVehicleNum` 两个 `HashMap` 的遍历序（无契约）；确定化才能 diff。

#### `-simTrajectory.csv`：表头逐字 `simTime,vehicleId,x,y,z,radian,speed`

| 列 | 取值 | 文本形态 |
|---|---|---|
| `simTime` | 步后时刻（同队列的 `时间` 口径） | `java_float_text`（`11.0` / `0.1`） |
| `vehicleId` | 车辆编号**原样**（不消毒、不转义；含 `\n`/`,`/`"` 也照写 —— 原版同构，威胁模型 R4） | 原样 |
| `x` / `y` | `Vehicle::x_y(&net)`（车道中心线上的点，含横向偏移）；`pos < 0` 时沿首段向后外推 | `java_double_text`（**全精度**，不是 4 位舍入） |
| `z` | **恒 `0.0`**（原版 `new Point4D(x, y, 0.0, radian)`） | `java_double_text` |
| `radian` | **所在路段「车当前所在段」的纵向方向角** `atan2(Δy, Δx)`（`geom::segment_longitudinal_radian`：按里程选段，段交界处阶跃） | `java_double_text` |
| `speed` | `v.speed` 收窄 `f32` | `java_float_text` |

- **分组 / 行序**：先按 `vehicleId` **字典序**分组成块（`BTreeMap` 键序，无区域设置依赖），组内按采样先后。
  原版是 `Collections.sort(vehicleIds)`（`SimResultUtilsV3.java:167`），**不是时间序**
  （原版实测末行是最后插入车辆的样本，不是最后时刻的样本）。⇒ **`println` 顺序不影响文件行序**（哈希迭代序在这里不可观测）。
- **每步每车一行**：只要该步结束时车还在 `sim.vehicles` 里就产一行 ⇒ 行数 = `1 + Σ步 在网车数`。
- **`radian` 的两处未实测**（按票面原样保留标记，不冒充已判别）：
  ① U1「段方向角 vs 相邻采样点位移方向」在本路网**不可判别**（5 条路全是单段直线，两者实测差 1.2e-14，属发布文本舍入）；
  ② U2「连接器内的角度」未实测 —— 本实现的兜底是「`pos < 0` 取该路**首段**方向角」，与 `x_y` 的向后外推所用段一致。
  `radian` 的**数值**已与原版在线实测同路**逐位相同**（`-0.004922772450190918`），但那是「同值证据」不是「同源判别」。
- **`Double.toString` 的指数形态不复刻**：`java_double_text` 在 `|v| < 1e-4` 或 `>= 1e16` 出 Rust 形态
  （`1e-5` / `1e16`），Java 在 `|v| < 1e-3` 或 `>= 1e7` 就切 `1.0E-5` / `1.0E7`。本路网数据（坐标 `1e3`、
  `radian` `1e-3`–`1e0`、`simTime` ≤ 3700）**不落该区间**；登记为 `PROJECT_REFERENCE.md` §4 #47。

#### 记账挂点（默认轨迹零影响的结构原因）

| 项 | 契约 |
|---|---|
| 形态 | `ResultRecorder` = **只读观察者**，两张表：`vehicleId → 有序采样序列`（`BTreeMap<String, Vec<TrajectorySample>>`）+ 队列表（`Vec<QueueRow>`） |
| 挂点 | **服务端在构造期**持有（`ServerState::new(sim, result_dir)`），每步后调 `record_step(&sim)`；**不进 `Simulator`** —— 仿真器的构造函数与状态字段零改动 |
| 时机 | 每步**步进完成之后无条件记账**（不是「命令调用后才开始记」）⇒ 第一份文件覆盖从 `start` 到调用时刻的全过程 |
| 清零 | `start` 与 `simulationRestart` **都清空**两张表（本实现两条命令共用一个重置语义；原版 `clear()` 不清轨迹表的泄漏**不复刻** ⇒ 空场景不会写出上一局的旧数据） |
| 诊断导出路径 | `traj_diag` **不构造** `ResultRecorder` ⇒ 结构性零影响：不分叉、不多占内存、G1 逐字节不变（不是「靠 `Option` 为 `None`」） |
| 量级 | 默认 3700 s 约 1.6M 个每车每步采样 ⇒ 常驻约 50–80 MB（进程内，无上限、无清理，原版同构） |

#### 错误处理（威胁模型 R1/R2）与可观测性边界

建目录 / 创建 / 写入失败**一律不 panic、不向上传播**：命令仍回**成功串**、连接保持存活；句柄靠作用域释放
（不手写 close）；生产段**无** `.unwrap()` / `.expect(`（有静态检索断言，且该断言只扫 `#[cfg(test)]` 之前的生产段）。
`create` 失败分支由 `create_failure_still_returns_success_and_writes_no_queue_file` 覆盖（把 1001 个候选戳
建成同名目录逼出 `Err`）；**`write_all` 那支可用「占满让位窗口 + 文件锁」确定性注入**（T-801-11 实测 `os error 33`，
已有先红后绿的用例），**不再有「不可注入」的登记**。

**本路网实测（判据力的边界，如实登记）**：highM 默认场景 **900 s 内没有任何信控车道出现 `speed < 0.1` 的车**
（900 s 轨迹 159,203 行里 `speed == 0.0` 的行数 = **0**）⇒ 排队长度**恒 `0.0`**。因此「非零排队长度」的**值**判据
只能在**合成 fixture** 上做（T-801-05 的 AC3/AC4/AC5 样本本来也都是合成的）；真路网上跑通的是
**行数、列形态、行序、9 条车道筛选**。`proto_smoke` 的 result 节同此口径：只断形态（`N.0` + 4 列 + 整数路段/车道），
**不断言非零**。

> 逐字串 / 源码坐标 / 实测出处汇总：`spec.md` §4.1–§4.7、`CONSENSUS.md` F1–F6、
> `.scratch/t801-simresult/evidence/T-801-0{2,3,4,5,6,10}.md`；真 socket 交叉验证见 `tools/proto_smoke.py`
> 的 result 节（§7.6，24 项）。已知差异见 `PROJECT_REFERENCE.md` §4 #40–#50
> （#40–#48 = 本族 9 条；#49/#50 = td-burnout 票 22 追加的两条采集点偏离）。

## 3. 关键实现约束（踩过的坑）

1. **响应必须「内容 + 换行」一次 `write_all`，且封帧时把内容里的裸 `\r`/`\n` 换成空格**。
   分两次写会与客户端裸 `recv(MAX_BYTE=1024)` 竞争，客户端读到无换行的半条响应，后续请求全部错位。
   消毒的必要性：失败串会**原样回显**客户端给的 id，而客户端可以发含换行的 id
   （`removeVehicle{vehicleId:"a\nb"}`）⇒ 不消毒就会在响应中间插进一个裸换行，客户端的逐行读
   直接错位（修复前后对照与两条不变量测试见 `src/server.rs` 的封帧测试）。放在**写帧层一处**覆盖全部
   handler，不必每个命令各自消毒；`serde_json` 已把 JSON 里的换行转义成 `\\n` 两个字符，不受影响。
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
11. **行协议防御（读侧）**：单行上限 **64 KiB**（`LINE_LIMIT`）+ 读超时 **300 s**（`READ_TIMEOUT`）。
    超限或超时一律打一行 `eprintln!` 并**只断开该连接**，服务继续 `accept`，永不退出。
    写侧对称防护见 `frame_response()`（换行消毒 + 一次 `write_all`）。
    必要性：接受循环是**单线程串行**的，而 `BufRead::read_line` 自身无长度上限、连接也无读超时
    ⇒ 一个只发字节不发换行（或连上就静默）的客户端可以长期冻结整个仿真端，其他客户端全部连不上。
    长度判定用「内容字节数」（**不含**帧尾换行），故恰好 64 KiB 的请求仍合法。
    超时判定必须同时认 `WouldBlock`（Unix）与 `TimedOut`（Windows），见 `is_timeout()`。
12. **信号相位内部映射的「唯一入口」在 `signal.rs`，`sim.rs` 不再触碰**（TD-44 处置，T-724）。
    `sim.rs` 里 `phase_time` / `now_to_next` / `phase_light` **零命中**：剩余绿灯时间统一走
    `IntersectionTable::remaining_green_time(node_id, link_index) -> Option<i32>`
    （`Option` 承载「节点不在表内 ⇒ 不门控」），阈值判断留在 `sim.rs` 的 `signal_stop_gap`。
    ⇒ **改信号计算逻辑去 `signal.rs`，不要回头在 `sim.rs` 里读那几个映射**；
    `Intersection` 的字段仍 `pub`，但读它们的新代码属退步。
13. **连接器反查走 `conn_index`（O(1)，first-wins），不扫 `net.connectors`**（TD-46 处置，T-726）。
    `Simulator::conn_index: HashMap<(from_edge, from_lane, to_edge, to_lane), usize>` 在构造时由
    `build_conn_index(&net)` 建好（`reset()` **不重建**——它只由 `net` 推导，`reset` 不改 `net`），
    `connector_of_conn` 组四元组键 → 查 `conn_index` 得下标 → `self.net.connectors.get(下标)` 取本体。
    重复四元组的 winner 由 **first-wins** 语义决定（与旧线性扫描 `.find` 的首个命中同义，
    由 `conn_index_matches_linear_scan_on_real_network` 与 `conn_index_first_wins_on_duplicate_quadruple`
    两条测试锁定）。注意 `net.connectors.iter()` 在 `sim.rs` 仍有**合法**用途
    （建索引自身、`next_conn` 的下一跳候选选择、拓扑遍历），约束只针对「由 `Conn` 反查本体」这一种。
14. **车道动态覆盖层的唯一入口是 `LaneOverlay`（`src/lane_state.rs`），默认值不复制**（T-302/T-305）。
    三条写入（`setLaneSpeedLimit` / `setLaneOpen` / `setLaneVehicleTypeRestriction`）全部落在
    `Simulator::lanes: LaneOverlay`，**旁挂**而非就地改 `Network`：
    `LaneState` 的三个字段都是 `Option`（`speed_limit` / `open` / `banned_types`，`None` = 用 XML 默认），
    读侧三个访问器惰性求值（有覆盖用覆盖、否则回 `Network` 现值）⇒ **不存第二份默认值**。
    `Simulator::reset()` 必须清空覆盖层（原版 `simulationRestart` → `clear()` → `initSprite()`
    从 XML 模型重建 `Lane` ⇒ 三条写入全部丢失，`CONSENSUS.md` §3.7）。
    空表有 `is_empty()` 快路径 ⇒ 默认路径开销可忽略，G1 逐字节不变由此背书。
15. **车道可用性判定收敛为三个组合谓词，不是单一 `lane_usable`**（T-306，`src/sim.rs:2158-2201`）。
    原版的三个消费点判据**不同质**，一个函数无法同时服务：

    | 谓词 | 该查什么 | 消费点 | 源码依据 |
    |---|---|---|---|
    | `lane_open(edge, lane)` | **只查开闭** | 出发车道选择、换道方向的**当前**车道 | `LaneDto.isAvailableDepartureForVehicle:90-103`；`LC2013ModelImpl.isAllowLeftLaneChange:1232-1238` 传给 `isLeftLaneChangeAllowed:113-126` 的是**当前**车道 |
    | `change_target_admissible(edge, lane, type_id)` | **只查限行** | 换道目标限定 | `LC2013ModelImpl.getTargetLane:324-500` 只调 `isVehicleTypeAllowed:1240-1245`，**根本不查**目标车道 `isAvailable` |
    | `hop_admissible(edge, lane, type_id)` | **开闭 + 限行都查**（= 前两者之**组合**，不重写任一判定） | 下一跳连接器过滤 | `Init.initConnection:212` 剔除关闭车道的连接器 + `randomRoute:459-494` 的 `isAvailableForVehicleWithType:109-111` |

    ⇒ **禁止新增第四个判定函数**；三者均共享 `lane_exists` 与覆盖层单一数据源，
    `hop_admissible` 的**函数体只有一行** = `lane_open(...) && change_target_admissible(...)`。
    组合关系不得拆散各写一份（那会变成三份会漂移的开闭/限行判定副本）。
    全量依据（4 个消费点 × 3 个限行消费点的逐行源码表）见 `.scratch/m3-roads/CONSENSUS.md` §5
    的**订正表**——该节初版的「唯一 `lane_usable` 单一闸门」已被 T-301 的 O5 原版在线探针否证
    （关闭 `(3,1)` 后 300 帧内仍有 6 辆车进入，全部 `origin=same_edge`）。
    **默认路径**：全开 + 无限行 ⇒ 三个谓词恒 `true` ⇒ 轨迹逐字节不变。

   > **限行的作用范围是**分层**的，不是全局硬过滤**（T-311 逐行核实，`:324-622` 全文配对分析）。
   > `getTargetLane` 里 `return leftLane/rightLane` 共 **64** 处，其中 **24 处守卫不含限行**
   > （`:340/:343/:371/:374/:377/:380/:386/:391/:435/:438/:441/:444/:462/:465/:482/:485/:589/:591/:594/:597/:600/:603/:609/:615`）：
   >
   > | 区块 | 行 | 限行语义 | 本实现接线 |
   > |---|---|---|---|
   > | 强制分支（`finalTargetLaneId` 非空） | `:338-345` | **完全不查限行** | `pick_mandatory_target` **不查**（正确） |
   > | 受阻/加速分支 | `:356-393` | **分层优先级**：前四层查、后四层回退不查 | **未复刻**（本实现不建模 `isVehicleObstructed`，见 TD-54） |
   > | 非右车道 / 当前车道受限 / 其它 | `:395-578` | 多层混合 | 不在本批 |
   > | **增益分支** | `:580-620` | **严格门控**：`:584-585` 把限行并入 `left`/`right` 布尔量，`:586-619` 全部基于它 | ✅ `pick_gain_target` 把 `change_target_admissible` 并进 `left_ok`/`right_ok` |
   >
   > ⇒ **不得给强制分支加限行闸**（那会偏离源码）；也**不得**把限行做成"先排除再回退"的全局过滤。
16. **时间序列属性的分桶口径是 `(t * 10.0).round() as i64`，不是截断**（T-303）。
    原版 `VehicleStatistics.edgeStatistic:432` 每步写 `currentTime = time + timeStep`，
    键是 10 Hz 浮点 ⇒ 本实现用整数桶 `round(t*10)` 表示。`round` 而非截断在两处会分裂：
    **累加浮点**（`0.1+0.1+0.1`）与 **`dt ≠ 0.1`**。对精确的 `i/10.0` 两者结果相同（0–60000 全扫描 mismatch = 0），
    故只测精确值会得到伪测试（T-303 的 F3 首版就是如此，已被突变测试抓出）。
17. **`Utils.roundFloat` 的三步必须逐一对上：f32 乘 → f64 加 0.5 → f32 除**（T-312）。
    源码 `Utils.java:11-12`：

    ```java
    float scale = (float)Math.pow(10.0, decimalPlaces);              // 10000.0f
    return Float.valueOf((float)Math.round(value.floatValue() * scale) / scale);
    ```

    | 步骤 | Java 事实 | 易错实现 |
    |---|---|---|
    | **乘法** | `value.floatValue() * scale`，两侧 `float` ⇒ **f32 乘法** | 在 f64 里乘（`0.00045` 会退化成 `0.0004`） |
    | **`+0.5`** | `Math.round(float)` ≡ `(int)Math.floor(f + 0.5d)`，**`0.5d` 是 double** | 在 f32 里 `+0.5f`（带内 ulp ≥ 1 时被吸收 ⇒ 少进 1） |
    | **除法** | `(float)int / scale`，两侧 `float` ⇒ **f32 除法** | 在 f64 里除 |

    旧实现把 `+0.5` 放 f32：当 `x ∈ [838.8608, 1677.7216]` 时 f32 ulp 已 ≥ 1，
    `838.8609` 被算成 `838.861`。**原版 jar 实测 7 组输入**（`.scratch/m3-fix/orig_round4_probe.json`）：
    新公式 7/7 命中，旧公式 3/7。
    **时间桶键不受影响**（`bucket*1000` 是整数且在 2^24 内，遍历 1..37000 分叉 0 个）。
    验收：`road_api::tests::round4_f32_uses_f64_addition_in_precision_band`
    + `bucket_key_format_is_stable_across_precision_fix`。
18. **采集点采样的四个不可换点：半开区间 / 遍历全部点 / `d > 0.01` 守卫 / `reset()` 整表重建**（T-412）。
    任一处「顺手优化」都会静默改变样本集合，而默认路网零采集点 ⇒ **G1 抓不到**（默认路径全惰性），
    只能靠 `src/detector.rs` 与 `src/sim.rs` 的定点测试抓。

    | 点 | 契约 | 易错写法 | 后果 |
    |---|---|---|---|
    | 区间 | **半开 `[start, end)`**（`start`/`end` 先按 f32 收窄再宽化） | 闭区间或纯 f64 比较 | 正好落在采集点位置上的车被算两次/不计数 |
    | 遍历 | 命中 `(edge,lane)` 桶内**全部**点 | 首命中即 `return`（看着像「不重复计数」的优化） | 同车道多点只记第一个 ⇒ 其余点恒 0（SC7 的步长已验算：`dt=1.0`、`speed≤30` ⇒ `d=30 m` > 两点间距） |
    | 守卫 | `d > 0.01` 才采样 | 省掉守卫或改成 `>=` | 停驶/极慢车的车步被计入 ⇒ `vehicleNumber` 虚高 |
    | `reset()` | **整表重建**（`DetectorTable::rebuild`） | 「保持表、只清计数」 | 跨回合样本污染；且与原版「每次 `start` 造全新实体」语义分叉 |

    **速度值时点**：采样用的必须**是本步算位移的那个速度**（`next_speed`），因为它天然满足
    「位移与样本同源」，不另存字段（否则两处可以漂移）。配套测试：
    `detector::tests::*`（解析 + 表语义）、`sim::tests::*`（SC6/SC7 接线）——「写进表」和
    「表里的值影响协议输出」分两条断言，不等价。
19. **行人三个 pending 队列只能在 `step()` 的**单点**落地（`process_pending()`），协议层不得自己推进**（T-601b1/b2）。
    三个写命令（`addPeopleXY` / `moveSinglePeople` / `removePeople`）在**命令时刻只查表、只入队**，
    返回成功串时表**一字未变**；真正的落地发生在 `Simulator::step()` 末尾那一次
    `self.people.process_pending()`。落地顺序恒为 **adds → removals → moves**（原版
    `Simulation.java:165-168` 三条语句的次序），三个队列语义**互不相同、不可"统一"**：

    | 队列 | 去重口径 | 同窗口语义后果 |
    |---|---|---|
    | `pending_adds` | **不去重**（查重看表不看队列） | 两次 `add(1)` 都成功 ⇒ 落地成**两条同 id** |
    | `pending_removals` | 按**原始字符串**去重（`List<String>.contains`） | `"1"` 与 `"01"` 是两条 ⇒ 两次都入队 |
    | `pending_moves` | 不存 `z`（源码读了不用） | 同一 id 被 remove 时，落地阶段静默跳过 |

    为什么必须单点：三队列的**相互可见性**只在 `step()` 那一刻成立 —— `move(1)`+`remove(1)` 同窗口时
    removals 先删人，moves 落在**已删的 id** 上只能静默跳过；`remove(1)`+`add(1)` 同窗口时 adds 先落地，
    下一步表里是「删掉的那条」而不是「刚加的那条」。**任意一个命令"顺手立即生效"都会破掉这两条**
    （b1 的变异 B「立即落地」实测杀 3 条、b2 的变异 A「顺序改成 moves→removals→adds」实测杀 2 条）。
    另：`clear()`（`reset()` 内）必须**同时**清表与三队列，否则重启后残留行人会在下一回合凭空出现。
20. **三个语义早退分支在速度约束链（⓪–⑧）**之前**，其中「启动保持期」对自然车默认生效**（TD-45 之后必须记住的一条）。
    `update_vehicles` 的每车循环里共 **5 处** `continue`：2 处**防御性跳过**（车已不在表 / 路网无此边，
    都是 `let … else { continue }` 形态）+ **3 处语义早退分支**；那 3 处全在组装
    `SpeedChainCtx` 并走 ⓪–⑧ 九站**之前**：

    | 早退分支 | 判据字段（锚名） | 默认路径是否进入 |
    |---|---|---|
    | **冻结车** | `v.frozen`（协议侧 `moveSingleVehicle` / `moveMultipleVehicles` **都**经 `Simulator::move_vehicle_to` → `Vehicle::freeze()` 置位） | ❌ 不进（默认无冻结车） |
    | **受控一步** | `v.inject_next_speed`（四个命令同走唯一写入口 `Vehicle::set_inject_speed`：`setSingleVehicleSpeed` / `setSingleVehicleAcceleration` / `setMultipleVehiclesSpeed` / `setMultipleVehiclesAcceleration`） | ❌ 不进 |
    | **启动保持期** | `v.inject_spawn_steps > 0` | ✅ **自然投放车默认进入 4 步**（`SimConfig::spawn_hold_steps` 默认 = `INJECT_SPAWN_HOLD_STEPS`） |

    ⇒ 契约：**自然投放车出生后的前 4 步不经过 ⓪–⑧ 任何一站**（不跟驰、不换道约束、不合流、不信号、
    不入口准入），只按投放初速推进 + 计数器自减。这是**静默例外**：按 8 站（+ `conn_hold_hit`）契约
    给链加站的人会默认以为「所有车每一步都过站」，而该例外让同一条链对这 4 步完全失效。
    **改动纪律**：① 新增/移动早退分支都必须放在 `SpeedChainCtx` 组装**之前**（放到链后即等于给链加站，
    语义变了而契约表看不出来）；② 要让「保持期也受某站约束」只能改本例外本身，往链里加站解决不了——
    那是机理改动，须按 `AGENTS.md` §4 重跑 7 项验收（G1 会变）。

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

> **本节（`LS_*`）的布尔开关按取值判定，四态语义固定**（`src/sim.rs` 的 `env_flag` /
> `env_flag_default_on` 是唯一判定点）：
>
> | 取值 | 默认关型（`env_flag`） | 默认开型（`env_flag_default_on`，即 `LS_NO_*` / `LS_IGNORE_CONN_LEADER`） |
> |---|---|---|
> | 未设 | 关 | 开（机制生效） |
> | `=1` / `=true` / `=TRUE` | 开 | 关 |
> | `=0` / `=false` / 空串 | **关** | **开**（不关闭） |
> | 非法值（`=abc`） | **关** | **开**（不关闭） |
> | 可 parse 成 f64 且 ≠ 0.0（`=2`、`=-1`、`=0.5`） | 开 | 关 |
>
> 因此 `LS_LC_YIELD=0`、`LS_LC_RESET_GAIN=0`、`LS_LC_LINE_BOUND=-1`（其值 ≠ 0 ⇒ **开**）、
> `LS_LC_ACCEL_ESCAPE=abc` 现在都真的**关**，`LS_NO_LC=0` 是「**不关闭**换道」。
> 写 `=0` 关开关是受支持的写法，不再需要「靠删除变量来关闭」。
>
> **历史注记**：td-burndown 批次（T-708）之前，布尔开关一律用 `std::env::var(..).is_ok()`
> （或 `.is_err()` 取反）判**存在性**，取值内容完全不参与判断 ⇒ `=0` 反而**开启**该机制。
> 最危险的一例是 `LS_LC_ACCEL_ESCAPE=0`（想关）反而打开，而该配置正落在 T-001f 判负路径上。
> 该技术债（TD-08）已修。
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
| `LS_SPAWN_HOLD_STEPS=<n>` | **自然投放车**（`carInput` 撒出来的车）保持初速的步数。**默认 = `INJECT_SPAWN_HOLD_STEPS`（= 4）= 源码事实，不是实验项**（批次 28 / TD-78 翻默认）：原版 `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对**全体车**生效、`< 5` 时返回当前速度不加速 ⇒ 自然车出生后速度恒定恰好 4 步（T-002 实测占 99.5%）。与外部注入车**共用同一 `inject_spawn_steps` 字段与同一生效分支**，只是作用对象不同。**`=0` 是显式关闭**（回退装置：产物须逐字节等于旧 G1，即 `=0` 的回退目标见 `PROJECT_REFERENCE.md` §2.3 的历史坐标；本文件**不写死哈希与字节数**，只指向）。⚠ 坏输入落到**相反**端点，不许当成同一类：`abc`（解析失败）⇒ 默认 **4 = 开**、`-1` ⇒ `max(0)` ⇒ **0 = 关**、`300` ⇒ 夹到 255（不 panic）。默认轨迹因此在批次 28 改变，G1 已重冻结（`PROJECT_REFERENCE.md` §2.3） |

### 6.3 源码缺口补全（已实现但**默认关**，见 PROJECT_REFERENCE「已知差异」）

| 开关 | 作用 |
|---|---|
| `LS_LC_YIELD=1` | 打开换道执行期「目标车道后车让行」（`calculateFollowerSpeedWhenChangingLane`）。实测绑定率仅 1.9%、验收 5/8→4/8 |
| `LS_LC_YIELD_GAP=<m>` | 上述机制的跟驰安全间距余量覆盖（默认沿用位置相关余量；**`=0` = 源码口径**，只减 XML `minGap`） |
| `LS_LC_RESET_GAIN=1` | 换道完成时把四个增益累积器归零（原版 `executeLaneChange` → `initAllParameter`）。实测归一化误差 4.77→4.30，方向对但幅度不够 |
| `LS_LC_PROB=1` | 换道概率改用源码 `calculateLaneChangeProbability`。**与 `LS_LC_RESET_GAIN` 同开会把系统打死**，两者不可同开；完整数字见 `DEV_LOG.md` 第 7 轮 §7.7 |
| `LS_LC_LINE_BOUND=1` | 补源码 `LaneDto.isLeftLaneChangeAllowed:117-119` 的**位置边界**：`pos ∉ [0, 路段长度]` 时左右两个方向都判禁换。本路网实测**不是死规则**（确有命中）；但开关打开后 `merge_speed_ms` 与 `inject_edge1` 两项由 ✓ 变 ✗ → **判负、不入默认**；完整数字见 `DEV_LOG.md` T-001e 节 |
| `LS_LC_ACCEL_ESCAPE=1` | 补源码「逃离被占用加速车道」：相邻车道是加速车道且有车 → 无条件想换到该加速车道的**另一侧**，并同时把该车抬成「愿意换道」（源码 `getTargetLane:564-574` + `isWillingToChangeLane:187-191`）。规则本身**不做安全判定**（安全性仍只在执行闸门）。本路网实测**空转**（逃逸尝试被安全判定否决占绝对多数）→ **判负、不入默认**；完整数字见 `DEV_LOG.md` T-001f 节 |

### 6.4 实验/对照开关

| 开关 | 作用 |
|---|---|
| `LS_INIT_SPEED=<m/s>` | 投放初速覆盖（诊断用；**已证伪它不改入口 dwell**） |
| `LS_SEED=<n>` | **仿真核可控随机种子**（T-003 / ADR-001 方案 B，默认 = 旧硬编码常量 `0x5DEE_CE66_D0F1_1234`）。仅接管 `Simulator.rng`（**不动** `obstacle_rng` / `DemandSource.rng`，两者独立性是 ADR-001 明确保留的不变量）。取值支持十进制与 `0x`/`0X` 十六进制（`u64` 全域值域，`_` 分隔符剔除，不像 `num` 的 f64 路径会在 >2^53 丢精度）；**未设或非法值均落回默认** ⇒ 默认轨迹逐字节不变（G1 由 `gate.py --full` 的 g1 段背书）。用途：对拍复现、随机性敏感度回归、故障种子归档 |
| `LS_CONN_HOLD=<s>` / `LS_CONN_HOLD_GAP=<m>` | 连接器驻留实验（默认 0 = 关）：进连接器后头 `<s>` 秒内若到下游车道头车总距 < `<m>` 则速度置 0。用来量「硬编码原版 1 s 驻留」的代价——实测形状不对（停车超原版 4–13 倍） |
| `LS_MAND_STOP=1` | 强制换道改用源码字面硬停车（会匝道死锁，仅用于对照） |
| `LS_NO_MANDATORY_SLOW=1` | 关闭强制换道礼让减速（见 PROJECT_REFERENCE「已知差异」第 4 条） |
| `LS_NO_LC=1` / `LS_NO_ZIP=1` / `LS_NO_LOOKAHEAD=1` / `LS_IGNORE_CONN_LEADER=1` | 分别关闭换道 / zipper 合流 / 跨连接器前视 / 把连接器内车辆当前车 |

> **M2（信号族）同样没有新增任何开关，计数仍是 25**：7 条命令的触发面同样是**协议调用本身**，
> 相位时钟由**路网 XML 的 `<signalTiming>`** 驱动（不是开关）、门控由**灯色**驱动（不是开关）。
> 本批有**两处刻意偏离原版**的决定（D2 环断裂不挂死、D3 缺必填键不断连接），
> 两处都登记在 `PROJECT_REFERENCE.md` §4 的 #21 / #22；两处都**不加开关**，
> 理由同一：它们只在**命令被调用**或**路网相位配置本身非法**时才有分叉，默认路网（4 条
> `<signalTiming>` 全 `GGG`）的轨迹**逐字节不变**（G1 哈希背书）。
>
> **M1（车辆实体族）没有新增任何开关，计数仍是 25**：23 条命令的触发面是**协议调用本身**——
> 不调用即零行为，比"默认关闭的开关"更强，也不需要为每一条维护配置面。
> 本批有**两处入默认**的偏离源码决定（`setMultipleVehiclesTargetLane` 修掉原版的
> `ClassCastException`；目标车道钩子的换道概率用确定性口径、原版走 `calculateLaneChangeProbability`
> 的 ≥0.5 随机闸），两处都已登记在 `PROJECT_REFERENCE.md` §4 的 #17 / #19。
> 由命令写入的状态（受控速度、目标车道、路径计划、冻结）全部默认惰性 ⇒ 不调用时默认轨迹逐字节不变。
>
> **与 `AGENTS.md` §3.1 的边界澄清（两者不互斥）**：§3.1 的「偏离源码的行为必须给 `LS_*` 开关」
> 义务适用于**会进入默认路径**的标定补偿——`min_gap_extra`、`entry_gap_extra`、`ZIP_APPROACH_ZONE`、
> `adjustSpeed` 复刻那一类：不设开关就会改变**每一次**默认运行的机理，所以必须能关掉做对照。
> **M1 的能力面由**命令调用**触发，不调用即零行为，其默认轨迹**逐字节不变**（由 G1 轨迹 hash 背书）
> ⇒ 不属于 §3.1 的适用范围。**反之仍然适用**：任何**不依赖命令调用**、会改变默认运行行为的新偏离，
> 一律按 §3.1 给开关 + 实测，不得援引本节绕过。
>
> **M5（障碍物族）同样没有新增任何开关，计数仍是 25**：2 条命令的触发面是**协议调用本身**
> （`addObstacle` 不调用 ⇒ 障碍物表恒空 ⇒ 不碰任何车辆字段）。形状随机性**不走开关**而走
> `Simulator` 的**私有** `obstacle_rng` 字段（固定常量种子，`reset()` 复位）——
> 理由是「命令即触发面」比「默认关闭的开关」更强：不调用即零行为，且同一批命令序列永远
> 对应同一批多边形（可逐位断言），不需要为它维护配置面。落石**零动力学影响**
> （`isVehicleObstructed` 恒 false 是契约，见 `PROJECT_REFERENCE.md` §4 #34）⇒ G1 逐字节不变。
>
> **T-801（结果族）同样没有新增任何开关，计数仍是 25**：记账**没有开关**——它在服务端构造期开启、
> 由**构造路径**决定（`serve` 持 `ResultRecorder`、`traj_diag` 不构造），因此「记账是否开启」不是配置项而是
> 结构事实；落盘由命令调用触发，落盘根 `C:\simfiles\` **硬编码**（不做环境变量覆盖，D4 裁决）。
> 诊断导出路径不构造观察者 ⇒ 零额外内存、G1 逐字节不变。

<!-- doc_sync:begin env_switch_count -->
源码中出现的 `LS_*` 开关名去重后共 **27** 个，本文件登记 **27** 个。

登记完整：源码与文档的开关集合一致。
<!-- doc_sync:end -->

---

## 7. 诊断工具全表

> **工具数口径**（`td-cleanup` D01 收尾实测，勿混用）：`doc_sync` 的 `tools()` 计 **41** =
> `tools/` **顶层** `*.py`（**40** 个）+ `*.ps1`（1 个），**不含** `tools/shadow/`；
> 若按「`tools/*.py` **递归**」数则是 **43**（多出的 3 个是
> `tools/golden/m4_datacapture/derive_corpus.py` / `tools/golden/m5_obstacles/derive_corpus.py` /
> `tools/golden/m6_people_nmv/derive_corpus.py`，均在 `tools/` 子目录下；
> `tools/shadow/` 下**没有 `.py`**，只有 `README.md` 与一份 Java 参考实现）。
> 本文件 §7 登记数与 `doc_sync` 的 **41** 对齐（机械标记见 §7 末）。

### 7.0 公共入口（被 §7 其它工具 import，本身不是诊断工具）

| 模块 | 用途 |
|---|---|
| `tools/_spawn.py` | **Windows 无窗启动的唯一入口**：`no_window()` 在 Windows 上返回 `{"creationflags": subprocess.CREATE_NO_WINDOW}`、其它平台返回 `{}`，调用点统一写 `**no_window()`；治的是「Python 工具召唤 `liikesim-rs.exe serve` / `taskkill` / `java.exe` 时闪过黑色控制台窗口」（T-801-08）。判定逻辑只此一处，不在各工具里复制 `os.name == "nt"` 三元式（TD-51/53/82 同族的「第 N 份副本」防治）。`python tools/_spawn.py` 是它的自检（exit 0/1） |
| `tools/check_no_window.py` | **`_spawn.py` 约定的机械判据**：`tools/*.py` 里每个 `subprocess.Popen` / `subprocess.run` 调用点的实参列表内都必须出现 `**no_window()`。用 `tokenize`（不是文本 grep）——调用点多为多行写法，而纯括号配对会把 docstring 里的用法示例误数成调用点。**三值退出码契约**：`0` = 范围内零漏 / `1` = 有漏（逐条打印 `文件:行号`）/ `2` = 用法或 IO 错、或**无法扫描**（目录不存在、无 `.py`、源码语法错、出现 `from subprocess import run` 或 `import subprocess as sp` 这类本脚本解析不了的写法、以及**工具自身判据自检失效**）。「查不到」与「查到了没问题」刻意分成两个结论，绝不因为扫不出来就报 0。`--allowlist a.py,b.py` 给定时，范围外的漏项只作 `[OUT-OF-SCOPE]` 上报（不判失败但不许静默）。调用点清单的数字**不写在这里**：每次运行自打印「合计调用点 N 处 / 已带 M 处」，本页不存第二份会漂移的数 |

**连接器样本口径（贯穿所有轨迹对照工具）**：原版 `is_transfer=1` 时**保留 `from_edge/from_lane`
（上游）**，`position` 是**连接器进度**（正数，0–40 m）；本实现记 `pos < 0`，而 `edge` 是
**`to_edge`（下游）**。只按 `is_transfer` 过滤会造成「原版剔了、本实现没剔」的隐式双口径。
**逐车道对照必须两侧同口径剔除**，见 §8.3。

> **纠错（2026-11-27，带实测证据）**：本文件 2026-11-26 版与 `AGENTS.md` 旧 §3.4 都写成
> 「原版 `is_transfer=1` 记**下游** edge，本实现 `pos<0` 记**上游** edge」——**父子关系写反了**。
> `runs/orig_sock_highM/traj.csv`（原版 socket 抓的 3700 s 轨迹，**185,255 条** transfer 样本）实测两行：
>
> ```text
> 9.5,1_2_1,1,1,30.0,1.4085,1,2822.7599,1979.0328     ← edge=1（上游）  position=1.4085（连接器 1→2 进度）
> 18.3,1_2_1,3,1,30.0,6.1981,1,3086.7593,1978.9094    ← edge=3（上游）  position=6.1981（连接器 3→4 进度）
> ```
>
> 即**原版是记上游 + 正进度**，**本实现才是记 `to_edge` + 负 `pos`** 的一方。
> 结论不变（逐车道对照仍必须两侧同口径剔除），**理由改正**：不是"原版剔下游、我们剔上游"，
> 而是"原版与我们的 `edge` 归属相反、`position` 符号相反"。

### 7.1 抓原版

| 工具 | 用途 |
|---|---|
| `tools/orig_socket_traj.py` | 从原版（socket 7000，`simapp-socket.jar`）抓 `edge/lane/speed/position/x/y`（**推荐**） |
| `tools/orig_traj.py` | 从原版（HTTP 8010）抓逐车位置轨迹（**教育版 jar，无 OBU，只适合看位置**） |
| `tools/orig_probe.py` | 用**官方 socket 协议**采集扩展属性（`lastSpeed/acceleration/nextEdgeId/routeEdgeId`）；并证明该协议里没有 `gap2pred` |
| `tools/m5_probe.py` | **M5 障碍物族 2 条命令的原版在线探针**（T-501c）：起 `simapp-socket.jar` → `start` 重试 → 采 20 个 case（读侧四形态 / 加落石 / 三属性回读 / 第二块顶替 / 塌方 / 未知类型 / 五条缺键坏值 / 负坐标原样），落 `tools/golden/m5_obstacles/orig_responses.json`（**受版本控制**，是语料的唯一来源）。**case 顺序是契约**：会让原版关连接的 `P8*` 必须排在全部读侧 case 之后（否则后续用例拿到假空响应），脚本内 `assert_case_order()` 把这条钉成断言。环境不可用 ⇒ 退出码 `3` + `UNAVAILABLE.log`，**不伪造数据** |
| `tools/m6_probe.py` | **M6 行人族 + 非机动车族 10 条命令的原版在线探针**（T-601a，派生自 `m5_probe.py`）：起 `simapp-socket.jar` → `start` 重试 → **一个会话**跑 Phase 0–I 覆盖 P1–P37，落 **262 条 case** 到 `tools/golden/m6_people_nmv/orig_responses.json`（**受版本控制**，是 M6 语料的唯一来源）：读侧四形态 / 加人 / 大坐标 f32 判别 / 角度环绕 / 缺 id 三串 / `attributes` 三段 / 关连接 14 条 / 让行可达性 / 永久毒化。`--phases` 可按 phase 独立重跑；`assert_case_order()` 把「关连接段位置」与「毒化段必为末例」钉成断言；脚本内零响应字面量；环境不可用 ⇒ 退出码 `3` + `UNAVAILABLE.log`，**不伪造数据** |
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
| `tools/run_e2e_train.ps1` | **端到端验证**：起 serve(7021) → 跑指定回合 → 收尾停服并落日志。M1 起参数化：`-Root`/`-Out`/`-Mode`（`train` 或 `baseline`）/`-MaxEpisode`/`-Port`，全部带默认值且默认行为与第 6 轮等价；末尾 `exit $code` 使退出码可作确定性门 |
| `tools/runs_guard.py` | **`runs/` 体积盘点与保留策略**（默认**只读**）：按目录量体积降序打印，标出**保护区**（被文档正文引用的 `runs/...` 路径，删掉会让文档引用悬空）与删除候选；仅 `--prune` 推进到删除，且**一律经 `safe-rm`**（默认移入回收站），`--prune` 不带 `--yes` 时只打印命令不删任何文件。保护区由扫文档原文得出，不在代码里另存清单 |
| `bin/traj_diag.rs` | 本实现的轨迹导出（`traj_diag <net> <end> <out.csv>`），stderr 打需求层与换道诊断计数器 |
| `bin/parse_diag.rs` | 路网解析诊断（road/connector/carInput 摘要） |
| `bin/sim_diag.rs` | 车辆数增长曲线 |

### 7.6 协议平价工具（七条，串成一条证据链）

| 工具 | 用途 |
|---|---|
| `tools/proto_smoke.py` | **协议冒烟（真 socket，自起自停）**：**211 项断言，覆盖 57 条命令**（M1 车辆节 35 项 + M2 signal 节 31 项 + signal 隔离性守卫 1 项 + M3 road 节 45 项 + **M4 detector 节 21 项**（T-417 的 17 项 + 票 25 活性端到端 4 项） + **M5 obstacle 节 14 项** + **M6 people 节 22 项 + nmv 节 18 项** + **T-801-06 result 节 24 项**；各节项数由运行期 `len(checks)` 计算并打印「分节之和 == 总」，故这里只是当前实测值、不是第二个真相源 —— TD-76 的修法）；成功串**逐字相等**、JSON 断键集合、文本断 `^\[.*\]$` 且不含 `"`。子进程**剔除继承的 `LS_*`**（验默认构建）；退出码 `0` 全绿 / `1` 有失败 / `2` 环境错误。**两个服务实例**（T-417）：既有三节 + detector 空表侧在 `--port`（默认 7033，`--net` 默认训练程序路网），detector 带采集点侧在第二实例 `--port-dcp`（默认 7036，`--net-dcp` 默认 `tools/golden/m4_datacapture/m4_with_dcp.xml`）—— 中间**串行**执行「停第一实例 → 复核端口释放 → 换网重起 → 重连」，两端口各复核一次；`--net-dcp` 缺文件即 exit 2（不静默跳过该节）。**result 节**（T-801-06）：`showSimulationResult` 的响应串逐字 + 连接存活 + 结果目录的**文件副作用**（调用前后集合差分恰 2 个新文件、两个表头逐字、队列行数 `1 + 步数 × 路网信控车道数`（车道数由路网 XML 现数）、CRLF、按 `vehicleId` 字典序分组、重复调用换名不覆盖、空场景只产队列表头）—— 该节会真写结果目录，收尾按名精确删除自产文件（目录里可能还有用户自己的产物）。落盘根契约见下表之后那段（TD-96：可注入，多个冒烟进程可并发） |
| `tools/orig_cmd_probe.py` | **原版黄金响应采集**：起 `simapp-socket.jar`（端口 7000）→ warm-up `start` 重试 → 逐 phase 发同一批命令并把 `raw + 解析值 + 哨兵状态` 落 `tools/golden/m1_cmds/`（**受版本控制**，见 §7.6 下方）。每步用 `getEdgeIdList` 做哨兵；环境不可用时退出码 `3` + 落 `UNAVAILABLE.log`/`ASSUMPTIONS_PENDING.md`（**不静默跳过**） |
| `tools/m1_parity_diff.py` | **逐字段 diff**：原版黄金响应 vs 本实现响应，7 桶分类（`一致` / `容差内` / `不一致` / `预期不一致` / `参考（动态量）` / `原版未确认` / `本实现未实现`），浮点容差 1e-3；退出码 `0` 无不一致 / `1` 有 / `3` 环境不可用。**可用「原版 vs 原版」自比做可重复性对照**（M1 实测 177 项：一致 165 / 容差内 3 / 不一致 0），再用「原版 vs 本实现」判平价 |
| `tools/m2_parity_diff.py` | **逐命令族的黄金响应对拍**（M2 信号族 7 条，T-212 起步；**M4 检测器族 4 条由 T-416 复用同一份**，默认端口 7034，M4 用 7036/7037）：读**版本控制内**的黄金语料（M2 = `tools/golden/m2_signals.json` 37 个 case；M4 = `tools/golden/m4_datacapture/m4_dcp.json` 与 `tools/golden/m4_datacapture/m4_empty.json`），按每 case 的 `setup` + 复位序列重放后逐项比对。**语料驱动**：`meta.title` / `commands` / `required_covers` / `min_negatives` / `require_success_per_command` / `port` / `net` / `log` 全部由语料自述，**缺键时退回 M2 基线常量**（⇒ M2 语料行为与 T-212 基线一致）。比对口径由语料的 `mode` 决定：`exact`（写入成功串 + 全部错误串）/ `json_semantic`（键集 + 值，**键序无关**，`1`→`1.0` 判不一致）/ `set_text`（Java List 形态 + **按集合**比）。6 桶分类（`一致` / `容差内` / `不一致` / `预期不一致` / `本实现未实现` / `未覆盖`）；**只有 `不一致` 与 `本实现未实现` 会判失败**。退出码 `0` 全绿（结尾 `ALL GREEN`）/ `1` 有 `不一致` / `2` 环境失败。`--self-test` 可只跑工具内自检；白名单 `EXPECTED_DIFFS` **只含 D2/D3/M4A 三键**（D3 只放行「`请求失败：` 前缀」这一条自定契约；D2 在默认路网不可触发 ⇒ 标 `untriggerable` 归「未覆盖」；M4A = 跨 `start` 累积残留 + `HashMap` 桶序，spec §10.1 列为 Out of Scope）。M2 实测：**一致 32 / 不一致 0 / 预期不一致 4 / 未覆盖 1**；M4 实测：**带采集点 一致 31 / 不一致 0 / 预期不一致 1；空采集点表 一致 4 / 不一致 0**；M5 实测：**一致 15 / 不一致 0 / 预期不一致 5**。**第 4 种口径 `shape`（T-501c 新增，M5 障碍物族专用）**：`obstaclePoints` 的具体坐标由随机源决定（原版 `Math.random()` vs 本仓确定性 LCG）⇒ 两侧形状**必然不同**，逐位比会把 LCG 种子写死进语料、失去与原版对照的意义。⇒ 该字段**只断三条源码级不变量**：① 顶点数 ∈ `[6,13]`（源码 `(int)(rand*8)+6`）、② 相邻顶点极角差 == `2π/n`（容差 `1e-4 rad`；**不是** `1e-6`，因为 4 位小数坐标量化在 `r≈3.5 m` 处本身就有 `~1.4e-5 rad` 的角度误差，实测原版最大偏差 `1.19e-5 rad`）、③ 每顶点到 `shape.center` 的距离 ∈ `[0.7·size, 1.3·size]`（`size`/`center` 由语料 `shape` 自述，缺任一项则跳过该条判据而非猜测）。**同 case 的其它属性不放松**（`obstacleType` / `obstacleCenterPoint` 仍逐值比）。实现见 `compare_shape` / `check_points_shape`；判据力由 `--self-test` 的 10 条 `shape/*` 断言钉住（顶点数 5 / 14、角度不等分、半径 0.5·size、3 元组、非数字分量、非点属性改一字 —— 任一条不红即说明该模式无判据力） |
| `tools/m3_probe.py` | **M3 原版在线探针**：起 `simapp-socket.jar`（7000）→ warm-up `start` 重试 → 发 10 条路段/车道命令 + 9 条负例，并把 6 个开放项（O1–O6）实测结论一并落盘到 `tools/golden/m3_roads.json`。内置三条常设常量门禁：形态自检（AC2/AC3/AC4）、`check_write_readbacks`（写→回读必须一致，写入回读时序错位会报）、`parse_geom_length` 几何长交叉验证。环境不可用（`--attach` 端口不通）⇒ 退出码 `3` + `unavailable` 文档，**不伪造数据** |
| `tools/m3_parity_diff.py` | **M3 路段/车道族 10 条命令的黄金响应对拍**（默认端口 7024）：读入库的 `tools/golden/m3_roads.json`，按 `kind` 策略表决定比较口径（`text` 逐字 / `json_semantic` 键集+值 / `num` 容差 / `shape` 形态 / `list_set` 集合），浮点容差 `1e-4`。计数分 `一致` / `容差内` / `不一致` / `预期不一致` / `参考`（车流函数类动态量，按属性名分组核对过**无静态量混入**）/ 合计。**只有 `不一致` 会判失败**。白名单 `EXPECTED_DIFFS` **只含 D3 一键**，脚本内有断言自守该集合恰等于 `{"D3"}`。另有 `--self-test`（工具内自检）与 AC4/AC5 内建段（`laneLength` 逐 11 车道 `delta < 1e-4`、3 条写入的写后回读）。M3 实测：**一致 153 / 不一致 0 / 预期不一致 3 / 参考 76 / 合计 232** |
| `tools/m4_probe.py` | **M4 检测器族 4 条命令的原版在线探针**（M4 新增，2026-12-02）：起 `simapp-socket.jar`（7000）→ `start` 重试（**实测每进程头几次可能连续失败**，最多 4 次）→ 四个阶段：① 默认路网基线（无采集点）② 构造 `dataCapturePoints` 路网（**须 base64 重新包装**，明文原版报 `加载路网失败`）**含 interval 扫描 + 属性子集键序 + F4/F5/F6 边界**③ 稀疏 dcNo（`30/5/7`，区分「桶序 vs 排序 vs 插入序」）④ `dcNo {17,5}` **两种插入序交叉**（证明非插入序、非排序）。原始响应逐条落 `.scratch/<批次>/evidence/orig_m4_probe.{json,md}`。⚠ 缺必填键（如 `interval`）会**直接关 socket 连接**，故未把它当负例 |

落盘根契约：默认写 `C:\simfiles\`，可用 `--result-dir` 覆盖；该目录不可创建/不可写即 **exit 2**；

> **黄金语料两代同域、分文件落点**：两代都在 `tools/golden/`（**入库、可 diff、CI 可复现**）——
> M1 在 `tools/golden/m1_cmds/` 子目录（**24 份 json** = 23 条命令文档 + `_meta.json`；
> `jar.log`/`probe.log` 由采集过程同目录产出，不入库），M2 是单文件 `tools/golden/m2_signals.json`。
> **M4 是子目录 `tools/golden/m4_datacapture/`**（T-416）：`orig_responses.json`（原版实测的逐字节副本，
> = 证据文件 `orig_m4_probe.json` 的 SHA256 相等副本；**工具不读它**）+ 两份对拍语料
> `m4_dcp.json` / `m4_empty.json`（由 `tools/golden/m4_datacapture/derive_corpus.py --check|--write`
> **机械搬运**派生，脚本里不含任何响应字面量）+ 两份 base64 路网 `m4_with_dcp.xml` / `m4_with_dcp_sparse.xml`
> （原版 `start` 只吃 base64，E11；空采集点表那份语料沿用训练程序的 `ramp_merge_2_zadao_highM.xml`）。
> **M5 / M6 沿用同一落点规则，语料清单当前共 5 份**（`m2_parity_diff.py` 一条命令吃全部语料）：
>
> | # | 语料（入库路径） | 来源 | case 数 | 派生脚本 |
> |---|---|---|---|---|
> | 1 | `tools/golden/m2_signals.json`（默认，M2 信号族 7 条） | T-212 | 37 | 无（手写后冻结） |
> | 2 | `tools/golden/m4_datacapture/m4_dcp.json`（带采集点） | T-416 | 32 | `tools/golden/m4_datacapture/derive_corpus.py` |
> | 3 | `tools/golden/m4_datacapture/m4_empty.json`（空采集点表） | T-416 | 4 | 同上 |
> | 4 | `tools/golden/m5_obstacles/m5_obstacles.json` | T-501c | 20 | `tools/golden/m5_obstacles/derive_corpus.py` |
> | 5 | `tools/golden/m6_people_nmv/m6_people_nmv.json`（M6 行人 5 + NMV 5） | T-601d1 | **36** | `tools/golden/m6_people_nmv/derive_corpus.py` |
>
> 「派生」= 语料由 `derive_corpus.py --write` 从**已入库的原版实测 raw**（`orig_responses.json`）**机械搬运**，
> 脚本里零响应字面量；`--check` 逐字节自校验（读入即归一化换行，TD-74 修复后恒 exit 0）。
> M6 语料 36 case 的分布：行人 **26** / NMV **10**（`addPeopleXY` 9 / `getSinglePeopleInfo` 7 / `getPeopleIdList` 6 /
> `moveSinglePeople` 2 / `removePeople` 2；NMV 侧 `getSingleNonMotorInfo` 5 / `addNonMotorXY` 2 / 其余 3 条各 1）。
> NMV 的 5 条终态串属 D3（原版关连接、无串可抄）⇒ **不**把 console 串当 `expected`（`CONSENSUS.md` §1.4 的诚实性边界）。
>
> 把语料从 `runs/` 搬进 `tools/golden/` 的理由与 M2 同源（`/runs` 在 `.gitignore` 里 ⇒ 环境重建后不可复跑）。
>
> **历史教训（勿重犯）**：M2 的共识 §6 G5 原先设想把语料放 `runs/` 下
> （具体是运行时目录 `runs/` 下的 `signals.json`），但那在 `.gitignore` 的 `/runs` 域内，
> 会被清理且 CI 不可复现 ⇒ M2 当时改落 `tools/golden/`（偏离理由记在 `DEV_LOG.md`〈M2 批次总结〉）。
> M1 侧的同族问题即技术债 `TD-39`，**已由 T-723 处置**：24 份原版黄金响应迁入
> `tools/golden/m1_cmds/`（逐份 SHA256 相同），`orig_cmd_probe.DEFAULT_OUT` 改为单一默认路径源。
> 旧的运行时目录 runs/orig_cmds/ **已不再被任何默认路径读取**，并已于 2026-12-01 经用户确认移入回收站
> （删除前逐份核对：其 24 份 json 与 `tools/golden/m1_cmds/` 的对应文件 SHA256 全部相同，无唯一内容丢失）。

> **黄金响应基线在主仓库可消费**：`tools/golden/m1_cmds/`（**受版本控制**，24 份 json：
> 23 条命令文档 + `_meta.json`，由 `tools/orig_cmd_probe.py` 生成，需要原版 jar 在 7000 端口），
> 本实现侧的采集落 `runs/ours_cmds/`（同构快照，gitignored：23 份 + `_meta.json` + `serve.log`）。
> 因此主仓库里可直接跑离线 diff（读两份目录，不启动任何服务）：
>
> ```powershell
> python tools/m1_parity_diff.py --ours-dir runs/ours_cmds
> ```
>
> `--orig` 的默认值**不是**本文件里的字面量，而是 `from orig_cmd_probe import DEFAULT_OUT`
> （指向 `tools/golden/m1_cmds/`）——**单一默认路径源**，改语料落点只需改一处。
> 显式 `--orig <目录>` 会覆盖它（如 `--orig tools/golden/m1_cmds`，与默认等价）。
>
> 注意 `runs/ours_cmds/` 是**某次采集的快照**：源码改动后若未重新采集，diff 仍会报改动前的不一致项。
> **要看最新代码的平价，去掉 `--ours-dir` 让它自己起服务采集**（`python tools/m1_parity_diff.py`）。
>
> 现有快照的实测（2026-12-01，主仓库与 worktree 双跑同值）：**退出码 0 / 不一致 0**，
> 177 检查项 = 一致 **161** / 容差内 **2** / 预期不一致 **3** / 参考 **9** / 原版未确认 **2** / 本实现未实现 **0**。
> 「预期不一致」白名单在 `m1_parity_diff.py` 的 `EXPECTED_DIFF_OVERRIDES`（目前两项：`first_step_speed` /
> `first_step_pos_delta`，均 TD-16 同源），
> 新增条目必须同时在 `PROJECT_REFERENCE.md` §4 或 `TECH_DEBT.md` 登记，不得用它给未定论差异放行。

> **依赖原版 jar 的两条工具**（`orig_cmd_probe.py` / `m1_parity_diff.py`）都要遵守**起停规程**
> （第一次 `start` 必失败、换道 NPE 会重置整场景、两个调用会断连接）——规程见 `AGENTS.md` §6，
> 别在别处另抄一份。`m2_parity_diff.py` **不启动 jar**（只读入库的黄金语料）。

### 7.7 一键门禁（`AGENTS.md` §4 的 8 条出口门）

| 工具 | 用途 |
|---|---|
| `tools/gate.py` | **一键门禁（T-004）**：把 `AGENTS.md` §4 的 8 条出口门收成两条命令，**硬常量全部写死在脚本顶部常量里**（不从文档读数字 —— 否则文档漂移时判据跟着漂，等于没判据）。`--fast`（提交前，≈ 30 s）= `cargo build --release` + `^warning:` 计数 + `cargo test --release --lib` + `doc_sync --check` 四段；`--full`（收尾，≈ 10 min）= `--fast` 全部 + G1 轨迹指纹 + `proto_smoke.py` + 5 份语料对拍 + `LS_*` 计数 + `Cargo.toml`/`Cargo.lock` 零 diff + §4 第 8 条变更量核算（含 1000 行硬上限与 1.5× 超预估判定）。**`--fast` 明确不含变更量核算**：那一段读 `git show --numstat HEAD`，而 `--fast` 是提交前跑的 —— 那时该 commit 还不存在（`--help` 里写了这句理由）。**三值退出码契约**：`0` 全 PASS / `1` 有 FAIL（逐段打印 Expected/Actual）/ `2` **无法判定**（缺 `target/release` 产物、缺 `runs/highM_decoded.xml`、缺语料、git 不可用，**以及任一「部分」段**——见下）—— 两值分不开「判过了且不合格」与「压根没判成」，后者是最危险的假绿。**`部分`（PARTIAL）段一律折成 exit 2，不折 0**：`部分` 的定义就是「该段没有完整判成」，折 0 会让「判定从未执行」冒充 PASS。**由此 `--full` 必须带 `--estimate-added <a> --estimate-deleted <b>`**（`a/b` = 票面〈预估变更量〉），否则 `churn` 段的 §4 第 8 条 1.5× 判定无从执行、脚本必然给 exit 2 —— **这是正确行为，不是脚本坏了**（脚本不读文档里的数字，这一档只能由调用方给）。G1 产物（约 84 MB）与冒烟日志/结果目录全写**系统临时目录**、`finally` 删净，脚本**不写 `runs/`**。`--self-test` 用**手写字面量期望值**锁住每个判据的两侧（该红的红、该绿的绿）；它沿用同一套三值退出码，但 `2` 有**两种成因**：① **无法判定**；② **样本过期** —— `SELF_CASES` 每条可选第 4 项 `assumes`（`{常量名: 该样本按哪个值写的}`）里声明的常量当前值已变（如 `TEST_MIN_PASSED` 667→1338、`WARNING_MAX` 18→20），此时样本与常量对不上、判据两侧**根本没被对照**，属「没判成」⇒ exit `2` 并打印 `样本过期：常量 X 已从 a 改为 b，请同步样本字面量（**不是判据失效**）`；`1` 仍是真判据失效（保留原文「判据已不灵敏」），两者同现时 `1` 优先；`assumes` 拼错常量名属**脚本自身有错**，另打 `[BROKEN]` 并 exit `1`（不冒充样本过期，否则会把真失效盖住）。分这两类的理由：TD-112 实测过一次**合法**的常量收紧被自检误报成「判据已不灵敏」，下一个人会照着错诊断去改好好的判据。**新增常量化判据时必须补 `assumes`**（漏声明 ⇒ 该常量下次变更退回误诊）；可失败性注入点 `--expect-g1` / `--expect-g1-bytes` / `--root` / `--only` 不改变聚合语义 |

<!-- doc_sync:begin tools_count -->
`tools/` 下脚本共 **41** 个，本文件 §7 登记 **41** 个。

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

---

## 9. 测试基线与验证命令

```powershell
cargo build --release                 # 必须干净（无 error）
cargo test --release                  # 全绿；**以下方机械标记区的数字为准**（不在此处手写）
```

> **为什么不写死数字**：这里是叙述区，`doc_sync` 只守护 `<!-- doc_sync:begin/end -->` 标记区。
> 历史上这两行曾同时留着 `124`/`125` 两个过期数字，而 `--check` 一直是绿的（技术债 TD-36）。
> 测试数唯一可信来源 = 下方 `test_list` 机械标记区。

### 覆盖率口径：**替代证据，不是机器百分比**（M3 立的口径）

本仓库**没有**常驻覆盖率工具（`cargo llvm-cov` / `cargo tarpaulin` 均未安装），
而硬门「零新增依赖」排除了为覆盖率装工具链。⇒ **覆盖率的替代证据是三条并集**：

1. **突变实验全杀**（每票先证判据能红，再收实现）：T-303 15/15、T-304 15/15、T-305 7/7，
   M2 的 T-210 突变红 6 条、M1 的 T-106 抓出伪测试；
2. **全量测试绿**（数量以下方 `test_list` 机械标记为准）；
3. **G1 轨迹逐字节**（默认路径未被改动的结构性证据）。

> 这不是「凑数字」：本仓历史上多次出现「机器覆盖率达标但灵敏度为零」的伪测试
> （T-303 的 F3 首版、T-205 的 `isCyclePoint` 写死常量仍全绿、T-208 自查出 2 处零灵敏度）。
> 突变实验能抓到这类问题，百分比覆盖率不能。

### 机械标记：测试清单

<!-- doc_sync:begin test_list -->
| 测试 | 位置 |
|---|---|
| `rebuild_builds_both_indexes_consistently` | `src/detector.rs:256` |
| `empty_table_samples_without_effect` | `src/detector.rs:292` |
| `interval_is_half_open_at_the_end` | `src/detector.rs:314` |
| `start_and_end_are_narrowed_to_f32_like_the_source` | `src/detector.rs:350` |
| `average_speed_is_equal_weighted_and_order_independent` | `src/detector.rs:375` |
| `sample_records_every_point_in_bucket_not_just_the_first` | `src/detector.rs:417` |
| `inverted_or_zero_width_interval_records_nothing` | `src/detector.rs:437` |
| `hostile_nan_and_infinite_values_do_not_panic` | `src/detector.rs:460` |
| `get_data_capture_id_list_returns_java_list_text` | `src/detector_api.rs:484` |
| `id_list_parses_to_the_expected_id_set` | `src/detector_api.rs:509` |
| `id_list_output_is_independent_of_xml_insertion_order` | `src/detector_api.rs:520` |
| `empty_network_returns_empty_list_and_reset_keeps_it_empty` | `src/detector_api.rs:531` |
| `dispatch_claims_all_four_detector_commands` | `src/detector_api.rs:573` |
| `dispatch_does_not_claim_other_families_or_unknown_commands` | `src/detector_api.rs:594` |
| `ac1_validation_order_matches_source` | `src/detector_api.rs:650` |
| `ac2_statistical_attributes_validate_interval_lazily` | `src/detector_api.rs:779` |
| `c1_param_parse_errors_use_request_failed_prefix` | `src/detector_api.rs:825` |
| `c1_domain_errors_keep_the_family_prefix` | `src/detector_api.rs:864` |
| `ac3_average_speed_sentinel_is_minus_one_float` | `src/detector_api.rs:905` |
| `ac4_full_attribute_set_has_exact_keys_values_and_types` | `src/detector_api.rs:931` |
| `ac5_unknown_attribute_reports_with_one_space_after_colon` | `src/detector_api.rs:961` |
| `ac6_window_average_is_weighted_by_vehicle_count` | `src/detector_api.rs:980` |
| `ac7_failure_message_echoes_user_content_verbatim` | `src/detector_api.rs:1023` |
| `mc1_mc2_multiple_reports_missing_but_empty_list_yields_empty_object` | `src/detector_api.rs:1077` |
| `mc3_multiple_rejects_non_list` | `src/detector_api.rs:1114` |
| `mc4_multiple_rejects_non_number_elements` | `src/detector_api.rs:1127` |
| `mc5_multiple_normalises_float_ids_to_int_text` | `src/detector_api.rs:1144` |
| `ac6_get_all_returns_empty_object` | `src/detector_api.rs:1162` |
| `ac7_get_all_has_zero_validation_before_the_loop` | `src/detector_api.rs:1189` |
| `degenerate_commands_share_exactly_one_empty_speed_table` | `src/detector_api.rs:1242` |
| `forward_path_points_on_single_segment_road` | `src/geom.rs:731` |
| `forward_path_points_collects_vertices_then_one_crossing_point` | `src/geom.rs:746` |
| `real_network_lane_midpoints_project_back_to_themselves` | `src/geom.rs:764` |
| `forward_path_points_rejects_non_positive_distance_and_degenerate_input` | `src/geom.rs:788` |
| `segment_longitudinal_radian_follows_the_segment_of_the_position` | `src/geom.rs:812` |
| `segment_longitudinal_radian_handles_negative_and_degenerate_positions` | `src/geom.rs:834` |
| `lane_polyline_len_is_the_geometric_polyline_length` | `src/geom.rs:862` |
| `lane_polyline_len_survives_degenerate_geometry` | `src/geom.rs:879` |
| `lane_boundary_distance_of_own_lane_is_half_width` | `src/geom.rs:898` |
| `lane_boundary_distance_uses_vehicle_position_and_side_sign` | `src/geom.rs:916` |
| `lane_boundary_distance_picks_segment_by_vehicle_position` | `src/geom.rs:931` |
| `lane_boundary_distance_rejects_unknown_lane_and_non_finite` | `src/geom.rs:954` |
| `project_to_connector_reports_progress_inside_corridor` | `src/geom.rs:977` |
| `project_to_connector_clamps_progress_to_corridor_ends` | `src/geom.rs:995` |
| `project_to_connector_skips_unresolvable_connectors` | `src/geom.rs:1007` |
| `connector_endpoint_len_is_straight_line_between_lane_ends` | `src/geom.rs:1036` |
| `connector_endpoint_len_uses_third_point_branch_at_turnaround` | `src/geom.rs:1085` |
| `connector_endpoint_len_uses_axis_intersection_at_mid_angle` | `src/geom.rs:1110` |
| `connector_endpoint_len_falls_back_to_midpoint_on_degenerate_axes` | `src/geom.rs:1136` |
| `vector_angle_deg_matches_javafx_point2d_angle` | `src/geom.rs:1159` |
| `project_to_lane_returns_projection_without_clamping_to_declared_length` | `src/geom.rs:1183` |
| `project_to_lane_boundary_between_lanes_belongs_to_no_lane` | `src/geom.rs:1199` |
| `project_to_lane_breaks_cross_edge_overlaps_by_distance_then_ids` | `src/geom.rs:1220` |
| `project_to_lane_rejects_points_outside_network_and_non_finite` | `src/geom.rs:1243` |
| `project_to_lane_handles_degenerate_geometry_without_panicking` | `src/geom.rs:1256` |
| `lane_center_offset_places_lane_centers_symmetrically` | `src/geom.rs:1290` |
| `lane_center_offset_survives_degenerate_roads` | `src/geom.rs:1304` |
| `java_float_matches_ticket_literals` | `src/geom.rs:1318` |
| `java_float_keeps_non_finite_readable` | `src/geom.rs:1334` |
| `round_float_uses_f32_arithmetic_and_f32_text` | `src/java_number.rs:278` |
| `round_float_saturates_at_java_int_max` | `src/java_number.rs:324` |
| `round_double_matches_java_math_round_long_saturation` | `src/java_number.rs:362` |
| `round_double_half_values_go_toward_positive_infinity` | `src/java_number.rs:413` |
| `round_double_is_not_round_float` | `src/java_number.rs:464` |
| `round_double_saturation_forms_coincide_across_band` | `src/java_number.rs:529` |
| `float_text_keeps_java_float_to_string_shape` | `src/java_number.rs:634` |
| `dispatch_claims_all_six_lane_commands` | `src/lane_api.rs:578` |
| `dispatch_does_not_claim_road_or_unknown_commands` | `src/lane_api.rs:594` |
| `lane_id_list_is_java_list_text` | `src/lane_api.rs:615` |
| `lane_id_list_uses_its_own_prefix` | `src/lane_api.rs:630` |
| `lane_id_list_handles_empty_table_and_float_edge_id` | `src/lane_api.rs:642` |
| `lane_id_list_rejects_bad_edge_ids_without_panicking` | `src/lane_api.rs:673` |
| `fixture_matches_real_lane_counts` | `src/lane_api.rs:695` |
| `lane_length_rounding_uses_long_saturation` | `src/lane_api.rs:714` |
| `speed_limit_one_billion_reads_back_as_214748_36` | `src/lane_api.rs:742` |
| `empty_attributes_yield_empty_object` | `src/lane_api.rs:761` |
| `lane_length_is_geometry_for_all_eleven_lanes` | `src/lane_api.rs:778` |
| `lane_length_differs_from_road_length_attribute` | `src/lane_api.rs:825` |
| `all_seven_lane_attributes_are_present` | `src/lane_api.rs:861` |
| `is_open_is_integer_not_bool` | `src/lane_api.rs:892` |
| `vehicle_type_restriction_is_double_array` | `src/lane_api.rs:927` |
| `vehicle_stats_exclude_transfer_and_use_strict_threshold` | `src/lane_api.rs:982` |
| `empty_lane_reports_minus_one_average_speed` | `src/lane_api.rs:1014` |
| `error_strings_match_golden_verbatim` | `src/lane_api.rs:1033` |
| `validation_order_is_edge_then_lane_then_attributes` | `src/lane_api.rs:1082` |
| `all_lanes_info_is_two_level_nested` | `src/lane_api.rs:1103` |
| `all_lanes_info_error_strings` | `src/lane_api.rs:1147` |
| `all_lanes_info_attributes_error_is_lazy` | `src/lane_api.rs:1176` |
| `write_success_strings_match_golden` | `src/lane_api.rs:1196` |
| `write_failure_prefixes_match_golden` | `src/lane_api.rs:1218` |
| `writes_validate_edge_before_lane` | `src/lane_api.rs:1241` |
| `set_lane_open_accepts_int_and_float_forms` | `src/lane_api.rs:1260` |
| `restriction_rejects_non_numeric_elements` | `src/lane_api.rs:1280` |
| `writes_round_trip_through_the_overlay` | `src/lane_api.rs:1304` |
| `falsify_speed_limit_hostile_values` | `src/lane_api.rs:1348` |
| `falsify_is_open_two_means_open` | `src/lane_api.rs:1400` |
| `falsify_is_open_fractional_is_rejected` | `src/lane_api.rs:1437` |
| `falsify_non_string_attribute_element` | `src/lane_api.rs:1463` |
| `falsify_closing_lane_does_not_evict_vehicles` | `src/lane_api.rs:1478` |
| `falsify_hostile_params_never_panic` | `src/lane_api.rs:1504` |
| `empty_overlay_returns_caller_defaults` | `src/lane_state.rs:196` |
| `set_speed_limit_round_trips_and_isolates_lanes` | `src/lane_state.rs:208` |
| `set_open_round_trips_and_isolates_lanes` | `src/lane_state.rs:220` |
| `clear_restores_default_after_set_open` | `src/lane_state.rs:234` |
| `banned_types_and_is_banned_semantics` | `src/lane_state.rs:248` |
| `speed_limit_stores_hostile_values_verbatim` | `src/lane_state.rs:270` |
| `clear_restores_all_three_fields` | `src/lane_state.rs:290` |
| `partial_write_keeps_other_fields_on_caller_defaults` | `src/lane_state.rs:313` |
| `hostile_keys_do_not_collide` | `src/lane_state.rs:332` |
| `serve_args_missing_value_is_rejected_for_every_valued_flag` | `src/main.rs:311` |
| `serve_usage_text_is_the_documented_one` | `src/main.rs:345` |
| `serve_args_rejects_invalid_port_values` | `src/main.rs:359` |
| `serve_args_rejects_equals_form_for_every_valued_flag` | `src/main.rs:383` |
| `serve_args_rejects_flag_like_values_for_every_valued_flag` | `src/main.rs:411` |
| `serve_args_keeps_single_dash_values_and_equals_inside_values` | `src/main.rs:438` |
| `serve_args_keeps_defaults_and_accepts_port_zero` | `src/main.rs:466` |
| `decodes_base64_and_parses_roads` | `src/network.rs:917` |
| `route_name_attribute_is_preserved_per_road` | `src/network.rs:928` |
| `route_name_defaults_to_empty_when_attribute_absent` | `src/network.rs:945` |
| `pos_within_road_covers_closed_interval_boundaries` | `src/network.rs:965` |
| `pos_within_road_treats_nan_as_outside` | `src/network.rs:978` |
| `parse_connector_records_link_index_and_kind` | `src/network.rs:1019` |
| `highm_connectors_expose_link_index_and_kind` | `src/network.rs:1045` |
| `signal_phase_records_offset_and_int_duration` | `src/network.rs:1078` |
| `connector_and_signal_timing_fall_back_on_missing_or_malformed_values` | `src/network.rs:1097` |
| `capture_point_specs_are_parsed_field_by_field` | `src/network.rs:1136` |
| `absent_data_capture_points_section_leaves_capture_points_empty` | `src/network.rs:1169` |
| `malformed_capture_point_attributes_fall_back_without_panic` | `src/network.rs:1191` |
| `capture_point_id_list_is_ascending_and_independent_of_xml_order` | `src/network.rs:1252` |
| `real_network_connector_signal_facts_match_sample` | `src/network.rs:1286` |
| `node_id_is_parsed_from_the_lane_attribute` | `src/network.rs:1326` |
| `every_parsed_lane_has_a_node_id` | `src/network.rs:1358` |
| `node_id_is_zero_without_lane_elements` | `src/network.rs:1418` |
| `fallback_lanes_do_not_carry_parsed_node_ids` | `src/network.rs:1455` |
| `real_network_lane_node_id_set_matches_the_ticket` | `src/network.rs:1491` |
| `parsed_road_length_is_the_geom_polyline_length` | `src/network.rs:1541` |
| `zero_length_geometry_falls_back_to_attribute_length_with_warning` | `src/network.rs:1598` |
| `route_without_polyline_geometry_is_not_admitted` | `src/network.rs:1645` |
| `parsed_connector_length_is_endpoint_geometry_not_attribute` | `src/network.rs:1679` |
| `degenerate_connector_endpoints_fall_back_to_attribute_with_warning` | `src/network.rs:1714` |
| `real_network_connector_lengths_are_geometric` | `src/network.rs:1754` |
| `nmv_commands_are_all_claimed` | `src/nmv_api.rs:306` |
| `dispatch_does_not_claim_other_families_or_unknown_commands` | `src/nmv_api.rs:317` |
| `nmv_commands_always_report_unbound` | `src/nmv_api.rs:336` |
| `nmv_get_single_validation_order` | `src/nmv_api.rs:363` |
| `nmv_add_validation_order` | `src/nmv_api.rs:397` |
| `nmv_move_and_remove_validation_order` | `src/nmv_api.rs:451` |
| `nmv_snake_case_aliases` | `src/nmv_api.rs:484` |
| `all_id_commands_share_one_missing_id_response` | `src/nmv_api.rs:544` |
| `nmv_id_list_zero_param_validation` | `src/nmv_api.rs:583` |
| `nmv_never_returns_success_or_attribute_whitelist` | `src/nmv_api.rs:601` |
| `first_present_falls_back_only_when_primary_null` | `src/nmv_api.rs:624` |
| `int_value_truncates_and_saturates_like_java` | `src/nmv_api.rs:645` |
| `helper_shape_strings_are_distinct` | `src/nmv_api.rs:671` |
| `nmv_attributes_explicit_null_is_missing_at_socket_layer` | `src/nmv_api.rs:715` |
| `nmv_api_does_not_touch_simulator_state` | `src/nmv_api.rs:748` |
| `vertex_count_is_in_6_to_13_and_varies` | `src/obstacle.rs:241` |
| `vertex_angles_are_exactly_two_pi_over_n` | `src/obstacle.rs:265` |
| `radius_within_0_7_to_1_3_of_size` | `src/obstacle.rs:289` |
| `radius_scale_follows_size_linearly` | `src/obstacle.rs:308` |
| `absolute_points_are_local_plus_center` | `src/obstacle.rs:331` |
| `same_seed_produces_bit_identical_polygon` | `src/obstacle.rs:358` |
| `different_draw_index_produces_different_polygon` | `src/obstacle.rs:371` |
| `first_polygon_matches_the_fixed_seed_reference_sequence` | `src/obstacle.rs:392` |
| `id_is_always_rock_0` | `src/obstacle.rs:420` |
| `type_is_always_luoshi` | `src/obstacle.rs:437` |
| `view_returns_the_latest_rock_for_the_same_id` | `src/obstacle.rs:459` |
| `clear_empties_the_list_and_the_view` | `src/obstacle.rs:475` |
| `add_rock_returns_success_string` | `src/obstacle_api.rs:289` |
| `missing_size_is_request_failure` | `src/obstacle_api.rs:306` |
| `non_numeric_size_is_request_failure` | `src/obstacle_api.rs:315` |
| `missing_x_is_request_failure` | `src/obstacle_api.rs:324` |
| `missing_y_is_request_failure` | `src/obstacle_api.rs:333` |
| `string_number_is_rejected_as_type_error` | `src/obstacle_api.rs:346` |
| `nan_and_infinite_are_rejected_as_type_errors` | `src/obstacle_api.rs:366` |
| `missing_type_is_request_failure` | `src/obstacle_api.rs:406` |
| `non_string_type_is_request_failure` | `src/obstacle_api.rs:419` |
| `collapse_type_reports_not_implemented` | `src/obstacle_api.rs:438` |
| `unknown_type_reports_type_name_with_space_after_colon` | `src/obstacle_api.rs:454` |
| `hostile_params_never_panic_and_connection_survives` | `src/obstacle_api.rs:472` |
| `type_checked_before_size` | `src/obstacle_api.rs:507` |
| `outer_parses_precede_family_errors` | `src/obstacle_api.rs:523` |
| `outer_parses_precede_unknown_type_error` | `src/obstacle_api.rs:540` |
| `f32_narrowing_changes_the_stored_value` | `src/obstacle_api.rs:562` |
| `center_point_is_stored_verbatim_without_projection` | `src/obstacle_api.rs:590` |
| `dispatch_claims_add_obstacle_only` | `src/obstacle_api.rs:616` |
| `reset_clears_obstacles` | `src/obstacle_api.rs:653` |
| `obstacle_rng_resets_with_simulator` | `src/obstacle_api.rs:672` |
| `protocol_writes_constant_id_and_type_regardless_of_input` | `src/obstacle_api.rs:705` |
| `large_coordinate_uses_round_double_not_round_float` | `src/obstacle_api.rs:763` |
| `center_point_narrows_to_f32_before_readback` | `src/obstacle_api.rs:785` |
| `two_rocks_grow_list_but_share_one_map_key` | `src/obstacle_api.rs:803` |
| `second_rock_overwrites_first_in_map` | `src/obstacle_api.rs:819` |
| `empty_list_skips_unknown_attribute_check` | `src/obstacle_api.rs:840` |
| `unknown_attribute_errors_when_obstacle_exists` | `src/obstacle_api.rs:854` |
| `attributes_shape_checked_even_when_list_empty` | `src/obstacle_api.rs:869` |
| `empty_attributes_with_obstacles_yields_empty_inner_map` | `src/obstacle_api.rs:882` |
| `read_three_attributes_returns_all_three_keys` | `src/obstacle_api.rs:896` |
| `obstacle_type_is_luoshi_verbatim` | `src/obstacle_api.rs:924` |
| `center_point_is_input_unchanged` | `src/obstacle_api.rs:940` |
| `points_count_matches_vertex_count_and_are_pairs` | `src/obstacle_api.rs:963` |
| `read_twice_is_bit_identical` | `src/obstacle_api.rs:992` |
| `attributes_missing_key_is_not_list` | `src/obstacle_api.rs:1006` |
| `attributes_non_string_element_rejected` | `src/obstacle_api.rs:1028` |
| `attributes_non_string_precheck_precedes_unknown_attribute` | `src/obstacle_api.rs:1047` |
| `reset_makes_the_read_side_return_empty_object` | `src/obstacle_api.rs:1062` |
| `reset_restores_shape_sequence_on_the_read_side` | `src/obstacle_api.rs:1082` |
| `dispatch_claims_all_two_obstacle_commands` | `src/obstacle_api.rs:1097` |
| `obstacle_family_entry_appears_exactly_once_this_file` | `src/obstacle_api.rs:1123` |
| `duplicate_attributes_are_idempotent` | `src/obstacle_api.rs:1137` |
| `empty_attribute_name_is_reported_as_unknown` | `src/obstacle_api.rs:1152` |
| `unknown_attribute_before_known_is_reported_first` | `src/obstacle_api.rs:1168` |
| `push_add_pends_until_process_pending` | `src/people.rs:299` |
| `has_id_ignores_pending_and_landing_keeps_duplicates` | `src/people.rs:316` |
| `landing_preserves_insertion_order` | `src/people.rs:331` |
| `clear_clears_table_and_pending_queues` | `src/people.rs:346` |
| `push_move_pends_until_process_pending` | `src/people.rs:372` |
| `removals_land_before_moves_so_moves_hit_the_survivor` | `src/people.rs:403` |
| `adds_land_before_removals_in_same_window` | `src/people.rs:431` |
| `add_people_xy_returns_success_and_pends` | `src/people_api.rs:539` |
| `duplicate_after_landing_reports_exists` | `src/people_api.rs:560` |
| `same_window_double_add_enqueues_both` | `src/people_api.rs:589` |
| `outer_parse_errors_use_request_failed_prefix` | `src/people_api.rs:607` |
| `people_type_id_rejects_double_to_string_scientific_notation` | `src/people_api.rs:678` |
| `parse_order_is_id_then_type_then_coords` | `src/people_api.rs:723` |
| `non_integer_people_id_is_early_failure` | `src/people_api.rs:774` |
| `move_returns_success_and_applies_after_step` | `src/people_api.rs:811` |
| `move_missing_person_reports_spaces_and_raw_id` | `src/people_api.rs:838` |
| `remove_returns_success_and_string_dedupes` | `src/people_api.rs:875` |
| `remove_missing_person_reports_cannot_remove` | `src/people_api.rs:914` |
| `move_then_remove_in_same_window_moves_are_skipped` | `src/people_api.rs:938` |
| `remove_then_add_in_same_window_add_reports_exists` | `src/people_api.rs:961` |
| `add_then_move_in_same_window_move_reports_missing` | `src/people_api.rs:981` |
| `move_sets_velocity_with_java_trig` | `src/people_api.rs:1006` |
| `clear_clears_table_and_all_pending` | `src/people_api.rs:1053` |
| `move_and_remove_parse_order` | `src/people_api.rs:1082` |
| `dispatch_claims_all_three_people_write_commands` | `src/people_api.rs:1133` |
| `get_people_id_list_returns_java_list_text` | `src/people_api.rs:1202` |
| `pending_boundary_add_then_list` | `src/people_api.rs:1250` |
| `four_attributes_use_round_double_and_f32_narrowing` | `src/people_api.rs:1289` |
| `angle_is_recovered_by_atan2_and_wraps` | `src/people_api.rs:1358` |
| `segment1_precedes_shape_checks` | `src/people_api.rs:1389` |
| `attributes_shape_and_precheck` | `src/people_api.rs:1440` |
| `unknown_attribute_reports_one_space_after_colon` | `src/people_api.rs:1496` |
| `dispatch_claims_all_five_people_commands` | `src/people_api.rs:1535` |
| `java_list_matches_java_arraylist_to_string` | `src/proto_util.rs:482` |
| `int_param_matches_java_parse_int_surface` | `src/proto_util.rs:523` |
| `int_param_accepts_only_below_1e7_like_java_parse_int` | `src/proto_util.rs:566` |
| `java_int_value_truncates_and_saturates_like_java` | `src/proto_util.rs:637` |
| `string_list_pre_checks_all_elements` | `src/proto_util.rs:687` |
| `int_list_converts_numbers_via_java_int_value` | `src/proto_util.rs:725` |
| `finite_f32_param_narrows_at_1e6` | `src/proto_util.rs:775` |
| `java_double_text_keeps_java_double_to_string_shape` | `src/proto_util.rs:851` |
| `java_number_text_entries_are_not_interchangeable` | `src/proto_util.rs:880` |
| `java_number_text_non_finite_forms` | `src/proto_util.rs:924` |
| `queue_rows_only_cover_signalized_lanes_and_render_float_text` | `src/queue_stat.rs:186` |
| `queue_rows_are_one_per_lane_per_step_in_ascending_order` | `src/queue_stat.rs:213` |
| `queue_length_ignores_vehicles_at_or_above_the_speed_threshold` | `src/queue_stat.rs:255` |
| `queue_length_uses_the_geometric_lane_length_not_the_xml_attribute` | `src/queue_stat.rs:275` |
| `queue_length_excludes_vehicles_in_the_connector_phase` | `src/queue_stat.rs:295` |
| `queue_columns_use_float_text_for_time_and_length` | `src/queue_stat.rs:321` |
| `queue_aggregation_survives_degenerate_lanes_and_threshold_edges` | `src/queue_stat.rs:353` |
| `real_network_queue_rows_cover_exactly_nine_lanes` | `src/queue_stat.rs:382` |
| `headers_are_the_verbatim_source_text` | `src/result.rs:355` |
| `both_files_are_exactly_header_plus_crlf` | `src/result.rs:372` |
| `recorder_accumulates_then_clear_empties_both_tables` | `src/result.rs:399` |
| `trajectory_row_is_the_probed_original_line_verbatim` | `src/result.rs:427` |
| `integral_sim_time_and_speed_keep_a_single_dot_zero` | `src/result.rs:444` |
| `trajectory_rows_are_grouped_by_vehicle_id_lexicographically` | `src/result.rs:462` |
| `trajectory_groups_are_keyed_by_vehicle_id_in_lexicographic_order` | `src/result.rs:487` |
| `record_step_samples_every_vehicle_once_per_call` | `src/result.rs:503` |
| `record_step_row_columns_follow_the_probed_semantics` | `src/result.rs:534` |
| `record_step_without_vehicles_produces_no_samples` | `src/result.rs:559` |
| `record_step_survives_missing_road_and_non_finite_position` | `src/result.rs:576` |
| `one_call_creates_exactly_two_correctly_named_non_empty_files` | `src/result_api.rs:473` |
| `on_disk_bytes_are_header_plus_crlf_for_both_files` | `src/result_api.rs:527` |
| `two_calls_produce_four_distinct_names_and_never_overwrite` | `src/result_api.rs:574` |
| `client_params_never_change_where_files_land` | `src/result_api.rs:617` |
| `unwritable_target_still_returns_success_and_recovers_afterwards` | `src/result_api.rs:663` |
| `create_failure_still_returns_success_and_writes_no_queue_file` | `src/result_api.rs:747` |
| `write_failure_still_returns_success_and_leaves_an_empty_file` | `src/result_api.rs:908` |
| `write_path_contains_no_panicking_error_handling` | `src/result_api.rs:1064` |
| `temp_dir_drop_reports_cleanup_failure` | `src/result_api.rs:1104` |
| `family_claims_exactly_show_simulation_result` | `src/result_api.rs:1154` |
| `no_samples_means_no_trajectory_file_but_queue_is_always_written` | `src/result_api.rs:1177` |
| `should_write_gates_queue_always_and_trajectory_by_rows` | `src/result_api.rs:1214` |
| `name_collision_bumps_the_millisecond_until_free` | `src/result_api.rs:1247` |
| `default_result_dir_is_the_hardcoded_windows_path` | `src/result_api.rs:1282` |
| `edge_id_list_is_java_list_text_verbatim` | `src/road_api.rs:573` |
| `edge_id_list_empty_network_is_exactly_empty_brackets` | `src/road_api.rs:584` |
| `edge_id_list_is_sorted_ascending_regardless_of_insertion_order` | `src/road_api.rs:593` |
| `edge_id_list_ignores_extra_params` | `src/road_api.rs:600` |
| `single_edge_info_empty_attributes_yields_empty_object` | `src/road_api.rs:626` |
| `single_edge_info_attribute_errors_verbatim` | `src/road_api.rs:643` |
| `single_edge_info_checks_all_strings_before_whitelist` | `src/road_api.rs:688` |
| `single_edge_info_missing_edge_precedes_attribute_errors` | `src/road_api.rs:706` |
| `single_edge_info_bad_edge_id_is_request_level_error` | `src/road_api.rs:728` |
| `single_edge_info_accepts_integral_float_edge_id` | `src/road_api.rs:759` |
| `name_is_empty_string_verbatim` | `src/road_api.rs:783` |
| `name_is_passthrough_of_route_name_attribute` | `src/road_api.rs:800` |
| `name_is_per_edge_in_multiple_and_all_queries` | `src/road_api.rs:815` |
| `name_with_json_metacharacters_stays_valid_and_verbatim` | `src/road_api.rs:849` |
| `name_edge_values_are_not_trimmed_or_dropped` | `src/road_api.rs:871` |
| `lane_number_is_lane_table_size` | `src/road_api.rs:892` |
| `lane_number_prefers_lane_table_over_lane_num_attr` | `src/road_api.rs:912` |
| `lane_number_is_lane_table_size_with_fixture_fallback` | `src/road_api.rs:932` |
| `halting_number_is_strictly_less_than_threshold` | `src/road_api.rs:950` |
| `vehicle_number_excludes_connector_phase_and_other_edges` | `src/road_api.rs:972` |
| `vehicle_average_speed_without_cars_is_minus_one` | `src/road_api.rs:993` |
| `vehicle_average_speed_is_mean_and_uses_float_shortest_form` | `src/road_api.rs:1022` |
| `time_series_attrs_shape_matches_golden` | `src/road_api.rs:1058` |
| `time_average_speed_without_cars_is_zero_not_minus_one` | `src/road_api.rs:1114` |
| `time_series_attrs_are_empty_objects_when_no_data` | `src/road_api.rs:1149` |
| `time_series_values_use_int_saturating_rounding` | `src/road_api.rs:1183` |
| `falsify_extreme_bucket_keys_do_not_panic` | `src/road_api.rs:1215` |
| `multiple_edges_missing_id_fails_whole_command` | `src/road_api.rs:1249` |
| `multiple_edges_missing_ids_keep_request_order` | `src/road_api.rs:1266` |
| `multiple_edges_all_present_returns_each_requested_attr` | `src/road_api.rs:1291` |
| `multiple_edges_rejects_bad_edge_id_list` | `src/road_api.rs:1311` |
| `multiple_edges_accepts_integral_and_truncates_fractional_numbers` | `src/road_api.rs:1361` |
| `multiple_edges_saturates_huge_edge_id_like_java` | `src/road_api.rs:1389` |
| `lane_and_vehicle_int_list_still_reject_fractional_values` | `src/road_api.rs:1424` |
| `falsify_empty_edge_id_list_never_errors` | `src/road_api.rs:1456` |
| `multiple_edges_attribute_error_wins_over_missing_id` | `src/road_api.rs:1477` |
| `dispatch_claims_exactly_the_four_road_commands` | `src/road_api.rs:1515` |
| `single_edge_info_all_nine_attrs` | `src/road_api.rs:1562` |
| `falsify_attributes_null_and_null_element` | `src/road_api.rs:1590` |
| `falsify_bad_edge_id_is_an_error_string` | `src/road_api.rs:1626` |
| `falsify_weird_attribute_names_still_report_unknown` | `src/road_api.rs:1671` |
| `all_edges_info_returns_every_edge` | `src/road_api.rs:1700` |
| `all_edges_info_requires_attribute_list` | `src/road_api.rs:1717` |
| `all_edges_info_empty_network_is_empty_object` | `src/road_api.rs:1743` |
| `read_commands_do_not_mutate_state` | `src/road_api.rs:1762` |
| `float_attr_saturates_at_java_int_max_not_long_max` | `src/road_api.rs:1811` |
| `float_round_matches_java_math_round_semantics` | `src/road_api.rs:1851` |
| `float_round_uses_f64_addition_in_precision_band` | `src/road_api.rs:1900` |
| `bucket_key_format_is_stable_across_precision_fix` | `src/road_api.rs:1936` |
| `server_routes_signal_command_to_signal_api` | `src/server.rs:679` |
| `server_routes_road_and_lane_commands_to_their_modules` | `src/server.rs:707` |
| `response_newlines_do_not_break_framing` | `src/server.rs:742` |
| `oversized_request_line_disconnects_and_service_keeps_accepting` | `src/server.rs:766` |
| `idle_client_is_disconnected_by_read_timeout_without_failing_the_server` | `src/server.rs:820` |
| `well_formed_request_still_gets_its_exact_bytes_over_the_socket` | `src/server.rs:852` |
| `line_limit_boundary_accepts_exactly_at_limit_and_rejects_one_byte_more` | `src/server.rs:882` |
| `frame_response_is_exactly_one_line` | `src/server.rs:933` |
| `server_routes_detector_command_to_detector_api` | `src/server.rs:957` |
| `detector_family_entry_appears_exactly_once_in_this_file` | `src/server.rs:1063` |
| `server_routes_obstacle_command_to_obstacle_api` | `src/server.rs:1078` |
| `server_start_clears_obstacles` | `src/server.rs:1115` |
| `obstacle_family_entry_appears_exactly_once_in_this_file` | `src/server.rs:1159` |
| `server_routes_people_command_to_people_api` | `src/server.rs:1179` |
| `people_family_entry_appears_exactly_once_this_file` | `src/server.rs:1213` |
| `server_start_clears_people` | `src/server.rs:1228` |
| `server_simulation_restart_clears_people` | `src/server.rs:1275` |
| `server_routes_nmv_command_to_nmv_api` | `src/server.rs:1347` |
| `nmv_family_entry_appears_exactly_once_this_file` | `src/server.rs:1381` |
| `command_family_table_has_57_entries_grouped_23_7_10_4_2_5_5_1` | `src/server.rs:1586` |
| `command_family_table_has_no_duplicate_command_names` | `src/server.rs:1639` |
| `every_table_command_is_claimed_by_exactly_one_family` | `src/server.rs:1663` |
| `every_table_command_is_dispatchable_and_unknown_commands_fall_back` | `src/server.rs:1698` |
| `dispatch_uses_the_command_family_table_and_has_no_or_else_chain` | `src/server.rs:1748` |
| `inline_commands_are_not_in_the_table_and_the_total_is_68` | `src/server.rs:1772` |
| `every_family_dispatch_arms_equal_its_claim_list_and_table_entries` | `src/server.rs:1896` |
| `vehicle_family_claim_set_is_pinned_by_three_independent_sources` | `src/server.rs:1941` |
| `server_routes_result_command_to_result_api` | `src/server.rs:2006` |
| `result_family_entry_appears_exactly_once_this_file` | `src/server.rs:2038` |
| `client_params_never_change_where_result_files_land` | `src/server.rs:2058` |
| `server_start_clears_result_recorder` | `src/server.rs:2095` |
| `server_simulation_restart_clears_result_recorder` | `src/server.rs:2128` |
| `trajectory_file_has_one_row_per_vehicle_per_step` | `src/server.rs:2216` |
| `trajectory_groups_are_lexicographic_by_vehicle_id` | `src/server.rs:2245` |
| `every_step_is_recorded_without_any_command_call` | `src/server.rs:2273` |
| `trajectory_columns_match_the_current_vehicle_state` | `src/server.rs:2305` |
| `start_clears_trajectory_samples_between_rounds` | `src/server.rs:2339` |
| `empty_scene_does_not_create_a_trajectory_file` | `src/server.rs:2370` |
| `vehicle_id_with_newline_or_comma_does_not_break_the_command` | `src/server.rs:2406` |
| `serve_result_dir_uses_override_or_production_default` | `src/server.rs:2426` |
| `inc_serve_rejects_invalid_dt_before_touching_the_network` | `src/server.rs:2447` |
| `build_intersection_from_real_network` | `src/signal.rs:894` |
| `all_six_connectors_are_green_on_default_network` | `src/signal.rs:926` |
| `state_chars_map_by_one_based_link_index` | `src/signal.rs:955` |
| `remaining_green_time_equals_phase_time_minus_clock` | `src/signal.rs:982` |
| `remaining_green_time_adds_next_phase_when_next_green` | `src/signal.rs:1017` |
| `remaining_green_time_saturates_on_huge_duration` | `src/signal.rs:1052` |
| `remaining_green_time_none_for_unknown_node` | `src/signal.rs:1073` |
| `state_shorter_than_link_index_degrades_with_warning` | `src/signal.rs:1090` |
| `broken_phase_chain_degrades_without_panic` | `src/signal.rs:1110` |
| `open_phase_ring_without_return_degrades_without_hang` | `src/signal.rs:1131` |
| `phase_key_must_equal_phase_no` | `src/signal.rs:1150` |
| `nonzero_offset_is_stored_with_warning_and_not_aligned` | `src/signal.rs:1188` |
| `node_without_timings_has_empty_phases_and_no_lights` | `src/signal.rs:1207` |
| `unrecognized_state_char_is_none_with_warning` | `src/signal.rs:1223` |
| `phase_change_flips_on_the_tick_that_reaches_phase_time` | `src/signal.rs:1252` |
| `phase_change_refreshes_now_light_from_the_new_phase` | `src/signal.rs:1272` |
| `phase_change_wraps_now_cycle_time_to_one` | `src/signal.rs:1295` |
| `phase_change_skips_intersections_without_timings` | `src/signal.rs:1313` |
| `rebuild_from_net_matches_xml_config` | `src/signal.rs:1333` |
| `apply_state_does_not_refresh_now_light_until_next_tick` | `src/signal.rs:1365` |
| `apply_state_checks_length_before_chars` | `src/signal.rs:1409` |
| `overshot_clock_survives_many_ticks_without_panic` | `src/signal.rs:1447` |
| `nonpositive_link_index_is_never_mapped` | `src/signal.rs:1490` |
| `apply_state_rebuilds_all_link_indices_not_just_old_keys` | `src/signal.rs:1528` |
| `apply_state_counts_chars_not_bytes` | `src/signal.rs:1572` |
| `rejected_writes_leave_state_untouched` | `src/signal.rs:1593` |
| `phase_change_equality_mutation_is_killed_by_now_cycle_time_overshoot` | `src/signal.rs:1648` |
| `apply_duration_preserves_cycle_clock` | `src/signal.rs:1724` |
| `apply_duration_shift_formula_is_source_faithful` | `src/signal.rs:1783` |
| `apply_duration_does_not_hang_on_broken_chain` | `src/signal.rs:1834` |
| `apply_duration_hangs_without_step_guard` | `src/signal.rs:1878` |
| `apply_duration_rolls_back_duration_when_chain_broken` | `src/signal.rs:1894` |
| `apply_duration_keeps_lights` | `src/signal.rs:1925` |
| `apply_duration_huge_duration_does_not_overflow` | `src/signal.rs:1967` |
| `apply_duration_rebuilds_phase_time_and_cycle` | `src/signal.rs:1995` |
| `apply_phase_moves_clock_to_exact_phase_start` | `src/signal.rs:2025` |
| `real_network_build_matches_embedded_facts` | `src/signal.rs:2071` |
| `ring_order_classifies_four_outcomes` | `src/signal.rs:2131` |
| `ring_times_accumulates_end_times_with_floor_at_zero` | `src/signal.rs:2156` |
| `build_warnings_distinguish_three_ring_breaks` | `src/signal.rs:2182` |
| `apply_duration_rejects_all_three_ring_breaks_with_zero_state_change` | `src/signal.rs:2232` |
| `broken_chain_reports_command_phase_not_break_site` | `src/signal.rs:2262` |
| `apply_duration_on_empty_phases_returns_no_phase` | `src/signal.rs:2281` |
| `id_list_is_all_nodes_not_only_tl` | `src/signal_api.rs:478` |
| `id_list_is_java_list_text_not_json` | `src/signal_api.rs:493` |
| `id_list_empty_network_returns_empty_brackets` | `src/signal_api.rs:506` |
| `dispatch_claims_only_signal_commands` | `src/signal_api.rs:513` |
| `id_list_ignores_extra_or_invalid_params` | `src/signal_api.rs:529` |
| `single_info_all_attrs_matches_original` | `src/signal_api.rs:554` |
| `single_info_partial_attrs_returns_only_requested` | `src/signal_api.rs:590` |
| `is_cycle_point_is_computed_not_constant_zero` | `src/signal_api.rs:624` |
| `single_info_rejects_missing_attributes` | `src/signal_api.rs:660` |
| `single_info_rejects_non_string_attr` | `src/signal_api.rs:678` |
| `single_info_rejects_unknown_attribute` | `src/signal_api.rs:693` |
| `single_info_unknown_intersection` | `src/signal_api.rs:721` |
| `single_info_rejects_bad_traffic_light_id` | `src/signal_api.rs:743` |
| `multiple_info_two_ids_matches_original` | `src/signal_api.rs:781` |
| `multiple_info_truncates_fractional_traffic_light_id_like_java` | `src/signal_api.rs:822` |
| `multiple_info_skips_missing_ids` | `src/signal_api.rs:841` |
| `multiple_info_rejects_non_list_and_non_numeric` | `src/signal_api.rs:865` |
| `multiple_info_attr_error_fails_whole_command` | `src/signal_api.rs:896` |
| `all_info_requires_attribute_list` | `src/signal_api.rs:915` |
| `all_info_returns_every_intersection` | `src/signal_api.rs:934` |
| `multi_and_all_survive_hostile_input` | `src/signal_api.rs:959` |
| `err_message_colon_asymmetry_matches_original` | `src/signal_api.rs:1006` |
| `phase_not_found_messages` | `src/signal_api.rs:1031` |
| `set_phase_state_validates_length_then_chars` | `src/signal_api.rs:1054` |
| `write_commands_return_success_strings_verbatim` | `src/signal_api.rs:1081` |
| `set_current_phase_updates_read_surface_immediately` | `src/signal_api.rs:1101` |
| `set_phase_state_takes_effect_on_next_tick` | `src/signal_api.rs:1137` |
| `write_commands_do_not_touch_vehicles` | `src/signal_api.rs:1180` |
| `write_commands_survive_hostile_params` | `src/signal_api.rs:1258` |
| `write_commands_accept_integral_floats` | `src/signal_api.rs:1373` |
| `set_phase_duration_rejects_non_positive` | `src/signal_api.rs:1406` |
| `set_phase_duration_error_messages` | `src/signal_api.rs:1427` |
| `set_phase_duration_rebuilds_cycle` | `src/signal_api.rs:1462` |
| `set_phase_duration_preserves_cycle_clock` | `src/signal_api.rs:1504` |
| `set_phase_duration_does_not_hang_on_broken_chain` | `src/signal_api.rs:1535` |
| `set_phase_duration_keeps_lights` | `src/signal_api.rs:1563` |
| `set_phase_duration_survives_hostile_params` | `src/signal_api.rs:1597` |
| `connector_position_extrapolates_upstream` | `src/sim.rs:5220` |
| `landing_on_connector_endpoint_overlaps_conn_length` | `src/sim.rs:5242` |
| `lane_offset_is_consistent_between_interpolate_and_extrapolate` | `src/sim.rs:5274` |
| `degenerate_geometry_falls_back_to_first_point` | `src/sim.rs:5301` |
| `interpolate_follows_per_segment_normal_on_multi_segment_road` | `src/sim.rs:5346` |
| `interpolate_uses_true_last_segment_when_tail_vertex_reappears_mid_polyline` | `src/sim.rs:5376` |
| `interpolate_skips_zero_length_segments_and_handles_empty_geometry` | `src/sim.rs:5388` |
| `gain_choice_prefers_larger_threshold_margin_when_both_sides_legal_and_safe` | `src/sim.rs:5410` |
| `gain_choice_falls_back_to_willing_side_when_both_sides_legal_but_unsafe` | `src/sim.rs:5436` |
| `gain_choice_reports_dir_not_allowed_when_willing_side_is_the_blocked_one` | `src/sim.rs:5474` |
| `gain_choice_reports_both_directions_blocked_when_neither_side_is_legal` | `src/sim.rs:5506` |
| `gain_choice_picks_the_sole_legal_side_when_it_is_also_willing` | `src/sim.rs:5523` |
| `pick_lane_candidate_prefers_reaching_lane_over_crowded_one` | `src/sim.rs:5555` |
| `pick_lane_candidate_picks_fewer_vehicles_when_priority_ties` | `src/sim.rs:5569` |
| `pick_lane_candidate_keeps_first_seen_on_full_tie` | `src/sim.rs:5583` |
| `pick_lane_candidate_tie_break_semantics_stay_distinct` | `src/sim.rs:5595` |
| `pick_lane_candidate_returns_none_for_empty_candidates` | `src/sim.rs:5606` |
| `first_seen_candidates_carry_no_vehicle_count` | `src/sim.rs:5616` |
| `fewer_vehicles_treats_unknown_count_as_most_crowded` | `src/sim.rs:5640` |
| `leftmost_lane_has_no_left_direction` | `src/sim.rs:5703` |
| `rightmost_lane_has_no_right_direction` | `src/sim.rs:5712` |
| `middle_lane_has_both_directions` | `src/sim.rs:5721` |
| `solid_line_at_position_blocks_only_that_side` | `src/sim.rs:5730` |
| `solid_line_within_lookahead_blocks_even_when_position_is_clear` | `src/sim.rs:5740` |
| `solid_line_behind_position_does_not_block` | `src/sim.rs:5750` |
| `road_length_bound_none_falls_back_to_solid_line_semantics` | `src/sim.rs:5760` |
| `road_length_bound_blocks_both_directions_outside_road` | `src/sim.rs:5786` |
| `single_lane_road_disables_both_directions` | `src/sim.rs:5803` |
| `solid_directions_ignore_road_bound_while_final_directions_apply_it` | `src/sim.rs:5816` |
| `road_bound_field_requires_an_actually_vetoed_direction` | `src/sim.rs:5835` |
| `line_bound_off_leaves_final_directions_equal_to_solid` | `src/sim.rs:5851` |
| `accel_escape_moves_away_from_occupied_right_acceleration_lane` | `src/sim.rs:5879` |
| `accel_escape_moves_away_from_occupied_left_acceleration_lane` | `src/sim.rs:5885` |
| `accel_escape_checks_left_neighbour_first_when_both_sides_occupied` | `src/sim.rs:5893` |
| `accel_escape_does_not_trigger_without_occupied_acceleration_lane` | `src/sim.rs:5899` |
| `new_simulator_has_inert_extensions` | `src/sim.rs:5960` |
| `set_inject_speed_writes_next_frame_speed` | `src/sim.rs:5978` |
| `set_final_target_lane_writes_and_accepts_none` | `src/sim.rs:5997` |
| `set_route_plan_writes_plan_and_preserves_route_edge` | `src/sim.rs:6018` |
| `set_route_edge_writes_three_states` | `src/sim.rs:6043` |
| `freeze_is_idempotent_and_keeps_speed` | `src/sim.rs:6062` |
| `reset_gives_round_two_the_same_trajectory_as_a_fresh_sim` | `src/sim.rs:6087` |
| `write_methods_are_order_independent` | `src/sim.rs:6138` |
| `reset_clears_extensions` | `src/sim.rs:6166` |
| `reset_leaves_no_command_written_state_for_next_round` | `src/sim.rs:6216` |
| `step_clears_departed_tick` | `src/sim.rs:6251` |
| `veh_stats_records_entrance_and_sample` | `src/sim.rs:6262` |
| `arrived_tick_only_on_exit` | `src/sim.rs:6281` |
| `interpolate_uses_geom_lane_center_offset` | `src/sim.rs:6307` |
| `controlled_vehicle_ignores_target_lane_for_one_step` | `src/sim.rs:6324` |
| `frozen_vehicle_keeps_position_and_speed` | `src/sim.rs:6350` |
| `frozen_vehicle_applies_injected_speed_without_moving` | `src/sim.rs:6374` |
| `unfrozen_vehicle_with_injection_still_moves` | `src/sim.rs:6411` |
| `veh_stats_samples_once_per_step` | `src/sim.rs:6427` |
| `lane_speed_cap_matches_type_cap_at_default` | `src/sim.rs:6488` |
| `lane_speed_cap_reads_overlay_after_set_speed_limit` | `src/sim.rs:6522` |
| `lane_speed_cap_overlay_respects_type_cap` | `src/sim.rs:6554` |
| `free_flow_speed_is_capped_by_overlay_limit` | `src/sim.rs:6592` |
| `safe_init_speed_matches_java_reference_pointwise` | `src/sim.rs:6703` |
| `safe_init_speed_is_monotone_in_gap_and_leader_speed` | `src/sim.rs:6737` |
| `spawn_hold_steps_hold_naturally_spawned_speed` | `src/sim.rs:6784` |
| `spawn_hold_steps_lookup_lands_on_pinned_endpoints` | `src/sim.rs:6849` |
| `account_lc_no_target_keeps_public_identity` | `src/sim.rs:6878` |
| `classify_forced_lc_matches_source_semantics` | `src/sim.rs:7019` |
| `no_final_target_leaves_mandatory_decision_untouched` | `src/sim.rs:7039` |
| `final_target_lane_hook_moves_one_neighbour_per_step` | `src/sim.rs:7057` |
| `final_target_lane_survives_edge_change` | `src/sim.rs:7087` |
| `arrived_target_suppresses_lane_change` | `src/sim.rs:7117` |
| `route_between_prefers_fewest_hops_and_is_deterministic` | `src/sim.rs:7159` |
| `route_between_handles_degenerate_nets_without_panic` | `src/sim.rs:7195` |
| `refresh_route_applies_only_when_plan_hits_current_edge` | `src/sim.rs:7219` |
| `route_edge_distinguishes_planned_minus_one_from_exhausted` | `src/sim.rs:7267` |
| `route_plan_takes_effect_on_edge_entry_and_survives_plan_exhaustion` | `src/sim.rs:7307` |
| `plan_with_unknown_edges_never_fires` | `src/sim.rs:7359` |
| `internal_id_generation_skips_ids_taken_by_external_vehicles` | `src/sim.rs:7387` |
| `blocked_target_keeps_mandatory_without_changing_side` | `src/sim.rs:7421` |
| `env_flag_tristate_semantics` | `src/sim.rs:7471` |
| `env_flag_default_on_tristate_semantics` | `src/sim.rs:7502` |
| `env_switches_wire_to_correct_polarity` | `src/sim.rs:7543` |
| `injected_vehicle_keeps_initial_speed_for_four_steps` | `src/sim.rs:7743` |
| `naturally_spawned_vehicle_holds_four_steps_from_step_one` | `src/sim.rs:7792` |
| `injected_vehicles_hold_speed_independently` | `src/sim.rs:7841` |
| `reinjected_vehicle_restarts_hold_counter` | `src/sim.rs:7874` |
| `sim_stats_field_names_and_order_match_pre_macro_declaration` | `src/sim.rs:7937` |
| `add_assign_is_equivalent_to_hand_written_fieldwise_sum` | `src/sim.rs:7989` |
| `merge_stats_accumulates_like_add_assign` | `src/sim.rs:8074` |
| `esc_prob_drop_stays_zero_when_escape_switch_is_off` | `src/sim.rs:8120` |
| `esc_prob_drop_ignores_non_escape_probability_drops` | `src/sim.rs:8157` |
| `esc_prob_drop_counts_escape_attempts_discarded_by_probability_gate` | `src/sim.rs:8180` |
| `esc_start_and_prob_drop_are_disjoint` | `src/sim.rs:8205` |
| `krauss_stop_speed_reproduces_documented_gap10_solution` | `src/sim.rs:8250` |
| `krauss_follow_speed_at_rest_uses_closed_form_over_gap_minus_min_gap` | `src/sim.rs:8276` |
| `krauss_follow_speed_emergency_branch_clamps_to_max_decel` | `src/sim.rs:8314` |
| `krauss_follow_speed_boundaries_stay_finite_and_non_negative` | `src/sim.rs:8342` |
| `lc_probability_normal_branch_matches_source_closed_form` | `src/sim.rs:8375` |
| `lc_probability_with_zero_gap2pred_skips_division_and_stays_finite` | `src/sim.rs:8402` |
| `lc_probability_exp_overflow_saturates_without_nan` | `src/sim.rs:8439` |
| `lc_probability_floor_clamps_small_probability_to_half` | `src/sim.rs:8482` |
| `conn_progress_maps_negative_position_to_clamped_progress` | `src/sim.rs:8514` |
| `conn_progress_survives_malformed_connector_length` | `src/sim.rs:8539` |
| `conn_progress_round_trips_within_connector` | `src/sim.rs:8553` |
| `zipper_constraints_order_by_remaining_distance_to_merge_point` | `src/sim.rs:8618` |
| `zipper_constraints_tie_breaks_by_id_not_hashmap_order` | `src/sim.rs:8648` |
| `phase_flips_on_21st_whole_second_tick` | `src/sim.rs:8727` |
| `new_simulator_builds_signal_table` | `src/sim.rs:8757` |
| `phase_cycle_wraps_at_cycle_time` | `src/sim.rs:8780` |
| `duration_unit_is_sim_seconds_not_steps` | `src/sim.rs:8806` |
| `reset_rebuilds_signal_table` | `src/sim.rs:8834` |
| `phase_change_is_inert_on_default_network` | `src/sim.rs:8862` |
| `gating_stops_at_len_minus_5_5_when_red` | `src/sim.rs:8978` |
| `gating_blocks_crossing_when_red` | `src/sim.rs:9008` |
| `gating_releases_when_green` | `src/sim.rs:9024` |
| `gating_is_inert_when_all_green` | `src/sim.rs:9053` |
| `gating_skips_connector_vehicles_and_non_leaders` | `src/sim.rs:9075` |
| `green_light_lookahead_only_when_under_3s` | `src/sim.rs:9143` |
| `gating_survives_node_without_signal_timing` | `src/sim.rs:9187` |
| `gating_with_negative_gap_stops_without_panic` | `src/sim.rs:9215` |
| `gating_survives_absurdly_short_lane` | `src/sim.rs:9245` |
| `gating_treats_yellow_like_red` | `src/sim.rs:9276` |
| `zipper_ignores_red_connectors` | `src/sim.rs:9376` |
| `zipper_keeps_all_when_green` | `src/sim.rs:9408` |
| `zipper_skips_when_filter_leaves_one` | `src/sim.rs:9460` |
| `zipper_ignores_red_connector_vehicles` | `src/sim.rs:9490` |
| `zipper_inert_on_default_network` | `src/sim.rs:9575` |
| `conn_index_matches_linear_scan_on_real_network` | `src/sim.rs:9642` |
| `conn_index_first_wins_on_duplicate_quadruple` | `src/sim.rs:9710` |
| `zipper_gate_filter_is_safe_on_unmapped_lights` | `src/sim.rs:9761` |
| `zipper_prunes_every_non_green_and_survives_all_red` | `src/sim.rs:9864` |
| `green_lookahead_does_not_overflow_on_huge_duration` | `src/sim.rs:9924` |
| `new_simulator_has_empty_time_series_and_overlay` | `src/sim.rs:10026` |
| `entrance_count_counts_spawns_per_edge_and_bucket` | `src/sim.rs:10044` |
| `entrance_count_ignores_entering_a_new_edge` | `src/sim.rs:10066` |
| `exit_travel_time_equals_leave_minus_enter` | `src/sim.rs:10096` |
| `time_average_speed_is_zero_for_empty_edge_and_mean_for_loaded_edge` | `src/sim.rs:10144` |
| `speed_accel_written_every_step_including_all_zero` | `src/sim.rs:10189` |
| `on_road_phase_agrees_with_pos_sign_for_both_phases` | `src/sim.rs:10224` |
| `reset_clears_all_three_time_series_tables` | `src/sim.rs:10254` |
| `reset_clears_lane_overlay` | `src/sim.rs:10285` |
| `falsify_spawn_at_time_zero_lands_in_bucket_zero` | `src/sim.rs:10314` |
| `falsify_extreme_times_do_not_overflow_or_panic` | `src/sim.rs:10331` |
| `falsify_same_second_buckets_merge_despite_float_error` | `src/sim.rs:10369` |
| `falsify_unknown_edge_returns_empty_without_panic` | `src/sim.rs:10446` |
| `lane_availability_predicates_have_three_distinct_truth_tables` | `src/sim.rs:10506` |
| `closed_lane_is_not_a_departure_lane` | `src/sim.rs:10545` |
| `closed_current_lane_blocks_both_change_directions` | `src/sim.rs:10568` |
| `closed_target_lane_still_accepts_a_lane_change` | `src/sim.rs:10595` |
| `banned_lane_is_not_a_gain_change_target` | `src/sim.rs:10640` |
| `banned_lane_is_still_a_mandatory_change_target` | `src/sim.rs:10726` |
| `mandatory_target_prefers_the_less_crowded_side` | `src/sim.rs:10763` |
| `closed_lane_is_not_a_next_hop` | `src/sim.rs:10806` |
| `empty_overlay_leaves_every_predicate_true_on_every_lane` | `src/sim.rs:10872` |
| `falsify_all_lanes_closed_spawns_nothing_without_hanging` | `src/sim.rs:10899` |
| `falsify_non_positive_lane_numbers_are_rejected` | `src/sim.rs:10921` |
| `lane_existence_follows_xml_lane_numbers_not_the_interval` | `src/sim.rs:10942` |
| `falsify_unknown_edge_is_rejected_by_all_predicates` | `src/sim.rs:10959` |
| `falsify_banned_types_with_duplicates_and_extremes_are_deterministic` | `src/sim.rs:10973` |
| `closing_a_lane_does_not_evict_its_vehicles` | `src/sim.rs:10996` |
| `ac1_passing_vehicle_is_counted_at_the_capture_point` | `src/sim.rs:11070` |
| `c4_same_second_average_uses_this_step_speed_per_vehicle` | `src/sim.rs:11118` |
| `ac2_reset_zeroes_samples_but_keeps_current_points` | `src/sim.rs:11155` |
| `ac3_one_step_across_two_points_records_both` | `src/sim.rs:11185` |
| `has_moved_reports_nan_as_not_moved` | `src/sim.rs:11223` |
| `ac4_step_below_guard_produces_no_sample` | `src/sim.rs:11248` |
| `ac5_crossing_node_samples_up_to_road_end_only` | `src/sim.rs:11285` |
| `ac3_exit_step_samples_up_to_road_end` | `src/sim.rs:11347` |
| `ac4_landing_step_samples_overflow_on_downstream_edge` | `src/sim.rs:11385` |
| `ac6_reset_equals_freshly_constructed_simulator` | `src/sim.rs:11428` |
| `ac7_network_without_points_keeps_table_empty_throughout` | `src/sim.rs:11467` |
| `inc_dt_must_be_a_positive_finite_number` | `src/sim.rs:11498` |
| `inc_dt_upper_bound_is_strictly_below_one_second` | `src/sim.rs:11548` |
| `inc_dt_arg_is_parsed_and_validated_in_one_step` | `src/sim.rs:11601` |
| `inc_port_arg_rejects_unparseable_and_out_of_range_values` | `src/sim.rs:11624` |
| `parse_seed_accepts_decimal_hex_and_rejects_garbage` | `src/sim.rs:11658` |
| `seed_config_tristate_semantics` | `src/sim.rs:11684` |
| `all_22_attributes_present` | `src/vehicle_api.rs:1338` |
| `is_transfer_is_integer` | `src/vehicle_api.rs:1353` |
| `transfer_edge_is_upstream` | `src/vehicle_api.rs:1368` |
| `max_speed_reads_shared_type_value` | `src/vehicle_api.rs:1389` |
| `route_edge_id_vs_next_edge_id` | `src/vehicle_api.rs:1411` |
| `unknown_attribute_errors_on_new_command` | `src/vehicle_api.rs:1450` |
| `get_multiple_vehicles_info_fails_whole_on_missing_id` | `src/vehicle_api.rs:1480` |
| `legacy_attributes_unchanged_except_a_half` | `src/vehicle_api.rs:1513` |
| `acceleration_overflow_is_clamped_not_null` | `src/vehicle_api.rs:1540` |
| `round_double_large_finite_values_keep_precision` | `src/vehicle_api.rs:1584` |
| `round_double_regular_values_keep_four_decimals` | `src/vehicle_api.rs:1607` |
| `round_double_clamps_overflow_like_java_math_round` | `src/vehicle_api.rs:1642` |
| `round_double_applies_to_protocol_values_only` | `src/vehicle_api.rs:1665` |
| `constant_and_derived_attributes` | `src/vehicle_api.rs:1681` |
| `segment_angle_handles_unknown_edge` | `src/vehicle_api.rs:1701` |
| `set_single_vehicle_speed_one_step_semantics` | `src/vehicle_api.rs:1817` |
| `set_single_vehicle_speed_rejects_unknown_id_and_clamps_at_application` | `src/vehicle_api.rs:1834` |
| `set_multiple_vehicles_speed_validation_and_no_rollback` | `src/vehicle_api.rs:1852` |
| `set_single_vehicle_acceleration_adds_a_dt` | `src/vehicle_api.rs:1887` |
| `set_single_vehicle_max_speed_is_shared` | `src/vehicle_api.rs:1912` |
| `empty_list_semantics_differ_per_command` | `src/vehicle_api.rs:1944` |
| `controlled_vehicle_skips_lane_change_decisions` | `src/vehicle_api.rs:1962` |
| `controlled_vehicle_skips_zip_and_following` | `src/vehicle_api.rs:1981` |
| `write_commands_reject_non_finite_values` | `src/vehicle_api.rs:2002` |
| `set_single_vehicle_target_lane_writes_field_without_teleport` | `src/vehicle_api.rs:2029` |
| `set_single_vehicle_target_lane_rejects_bad_lane_and_missing_id` | `src/vehicle_api.rs:2048` |
| `set_multiple_vehicles_target_lane_implements_intent` | `src/vehicle_api.rs:2081` |
| `set_single_vehicle_route_writes_plan_and_refreshes_on_hit` | `src/vehicle_api.rs:2169` |
| `set_single_vehicle_route_refresh_uses_plan_shortcut` | `src/vehicle_api.rs:2194` |
| `set_single_vehicle_route_no_ops_below_two_tokens` | `src/vehicle_api.rs:2211` |
| `set_single_vehicle_route_checks_vehicle_before_parsing` | `src/vehicle_api.rs:2246` |
| `set_single_vehicle_route_reports_java_parse_message` | `src/vehicle_api.rs:2296` |
| `set_single_vehicle_route_accepts_unknown_edges_without_effect` | `src/vehicle_api.rs:2325` |
| `route_hit_with_unknown_target_echoes_the_planned_edge` | `src/vehicle_api.rs:2345` |
| `route_plan_fires_only_after_entering_the_planned_edge` | `src/vehicle_api.rs:2376` |
| `set_multiple_vehicles_route_batch_semantics` | `src/vehicle_api.rs:2411` |
| `add_vehicle_places_car_in_active_table` | `src/vehicle_api.rs:2488` |
| `add_vehicle_validation_order_is_type_id_edge_lane` | `src/vehicle_api.rs:2531` |
| `add_vehicle_does_not_write_edge_entrance_time` | `src/vehicle_api.rs:2580` |
| `add_vehicle_xy_resolves_geometry` | `src/vehicle_api.rs:2656` |
| `move_single_vehicle_freezes_at_target` | `src/vehicle_api.rs:2754` |
| `moved_vehicle_accepts_speed_write_without_displacing` | `src/vehicle_api.rs:2819` |
| `moved_vehicle_extreme_speed_writes_stay_pinned` | `src/vehicle_api.rs:2878` |
| `move_multiple_vehicles_validates_all_lists` | `src/vehicle_api.rs:2930` |
| `remove_vehicle_keeps_stats_but_not_arrived` | `src/vehicle_api.rs:2980` |
| `tick_lists_are_step_deltas` | `src/vehicle_api.rs:3005` |
| `statistics_cover_every_seen_vehicle` | `src/vehicle_api.rs:3050` |
| `lane_boundary_distances_three_flavors` | `src/vehicle_api.rs:3140` |
| `forward_path_points_semantics` | `src/vehicle_api.rs:3186` |
| `text_replies_are_java_lists_not_json` | `src/vehicle_api.rs:3240` |
| `empty_vehicle_id_is_rejected` | `src/vehicle_api.rs:3285` |
| `acceleration_is_computed_on_read` | `src/vehicle_api.rs:3314` |
| `acceleration_of_natural_vehicle_matches_kernel_cache` | `src/vehicle_api.rs:3334` |
| `integer_params_reject_out_of_range_values` | `src/vehicle_api.rs:3350` |
| `other_numeric_entries_do_not_truncate` | `src/vehicle_api.rs:3414` |
| `round_double_overflow_keeps_a_number` | `src/vehicle_api.rs:3452` |
| `fail_with_joins_prefix_and_body_verbatim` | `src/vehicle_api.rs:3495` |
| `fail_with_accepts_any_display_body` | `src/vehicle_api.rs:3510` |
| `fail_with_survives_hostile_bodies` | `src/vehicle_api.rs:3527` |
| `protocol_prefixes_are_locked_verbatim` | `src/vehicle_api.rs:3547` |

共 **692** 个测试，分布在 `src/detector.rs`, `src/detector_api.rs`, `src/geom.rs`, `src/java_number.rs`, `src/lane_api.rs`, `src/lane_state.rs`, `src/main.rs`, `src/network.rs`, `src/nmv_api.rs`, `src/obstacle.rs`, `src/obstacle_api.rs`, `src/people.rs`, `src/people_api.rs`, `src/proto_util.rs`, `src/queue_stat.rs`, `src/result.rs`, `src/result_api.rs`, `src/road_api.rs`, `src/server.rs`, `src/signal.rs`, `src/signal_api.rs`, `src/sim.rs`, `src/vehicle_api.rs`。
<!-- doc_sync:end -->

**M1 前基线（29 个，历史快照，用于读旧记录）**：那时**全部是纯函数**测试、无一构造仿真状态——
`network.rs` 3 个（base64 解包解析 + 位置边界 `pos_within_road` 的闭区间四点与 `NaN` 各 1 个），
`sim.rs` 26 个——几何/解析 3 个、换道增益分支的目标分类器 `classify_gain_target` 5 个（输入布尔量/增益 →
期望的侧向或「无目标原因」枚举）、相邻车道候选选择器 `pick_lane_candidate` 5 个（候选的「能否直达」/
车辆数 + 次级比较键 → 期望的车道号）、左右方向允许判定 `lane_change_allowance` 9 个
（邻车道存在 / 实线区间 / 前视窗口 / 可选路段长度上界；后 2 个锁的是 `Some(..)` 分支语义，
`LS_LC_LINE_BOUND=1` 打开时才由调用点传上界）、逃逸方向谓词 `accel_escape_side` 4 个
（只吃「左/右邻是有车的加速车道」两个布尔量 → 逃往哪一侧；1 个锁「两侧都占时左邻优先」）。
**现状以上方机械标记为准**（按文件分布、含 M1 新增的构造仿真状态用例）；
仍未覆盖的是**跟驰/zipper/需求/换道执行的数值口径**——它们依赖车道占用索引与步骤时序，
无法在不构造仿真的前提下断言，正确性靠「默认构建逐字节可复现 + 两侧轨迹对拍」保障，
见 PROJECT_REFERENCE「验收基线」。补测试的候选方向登记在 `TECH_DEBT.md` TD-03。

### M1 新增测试的组织与 fixture 手册（改这些测试前必读）

M1 把 29 → **121** 个测试（净增 **92**：八票内 +83、波末审核 +3、T-110 回派 +2、期末修复 +4）分三类：
`src/geom.rs`（纯几何/格式化，表驱动 + 退化输入）、`src/vehicle_api.rs`（23 条命令的响应串 + 状态回读，
走 `dispatch` 这一个 seam）、`src/sim.rs`（新字段生命周期：受控一步、冻结、`route_map`/`route_edge`、
`reset()` 完整性、统计累加）。

**fixture（复用，不要另造）**

| 文件 | fixture | 用途 |
|---|---|---|
| `src/vehicle_api.rs`（测试模块） | `straight_net(edge, len, lanes)` | 一条沿 +x 的直线路 + 一条投放需求源（`volume` 可控） |
| | `road_only(edge, len, lanes)` | 只要路段、无需求源（手工摆车场景） |
| | `put_vehicle(sim, id, edge, lane, pos)` | 放一辆**取值完全可控**的车（7.0 / 50.0 / 6.5 / 12.5 那组魔数就是它的固定取值，便于逐字节断言） |
| | `attrs(sim, &v, &keys)` / `all_keys()` | 取属性 map / 22 键全表 |
| | `hot_sim(with_leader)` | 「有强制换道背景、计数非零」的热状态（测受控/冻结要它才看得见差异） |
| | `merge_sim()` | 合流队列场景（测 zipper 相关的受控跳过） |
| | `chain4_net()` / `gap_net()` / `bypass_net()` | 4 边链 / 带车距参数的直线路 / 带捷径（1→3）的路网（测路径规划与 `refresh_route` 灵敏度） |
| | `two_lane_road_net()` / `three_lane_road_net()` / `with_vehicle_types()` | 2 车道 / 3 车道 / 带多车型的路网 |
| `src/sim.rs`（测试模块） | `straight_road_t102(lanes 空)` | 只有路段、`lanes` 留空（测 `road.lane()` 缺失路径） |
| | `straight_net(edge, len, lanes, volume)` | 带需求源的合成路网 |
| | `lc_road(...)` | **`lanes` 必填**的换道场景路 |
| | `three_lane_net()` / `mandatory_net()` | 三车道 / 强制换道场景 |
| | `put_car(...)` / `run_until_vehicle(...)` | 摆车 / 推到出现第一辆车 |

**硬记四条（踩过的坑）**：
(a) `road.lanes` 不填 ⇒ `lane_change_decisions` 直接 `continue`，换道测试会**假绿**；
(b) 投放只在**整秒**发生 ⇒ 至少 10 步才有车；
(c) 一次换道约 **25 步**；
(d) `Vehicle.change` 没有 `PartialEq`，断言用 `.is_none()`。

**断言纪律**：响应串一律**逐字相等**（不用「包含」）；期望值来自规格/原版实测/手算，
**不复用实现表达式**（例：`acceleration` 的期望写死字面量 `166.7`，不写 `(speed-lastSpeed)/dt`）。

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

### 10.1 M1 新增的状态字段与访问器（定位 M1 相关问题时看这里）

| 位置 | 名称 | 一句话用途 |
|---|---|---|
| `Vehicle.route_edge`: `RouteEdge` | **第 5 个** M1 新增字段（前 4 个是 `inject_next_speed` / `final_target_lane` / `route_map` / `frozen`） | `routeEdgeId` 的字段化状态，三态枚举 `Unset` / `Exhausted` / `Planned(i32)`（原 `Option<i32>`，TD-27）；`Unset` = 从未被路径计划改写（自然车口径），**不能**由 `route_map` + `route` 纯函数推出 |
| `Simulator.departed_tick`: `Vec<String>` | 本步**出发**的车辆 id 增量 | `getDepartedVehicleIdList` 的数据源；`step()` 开头清空 |
| `Simulator.arrived_tick`: `Vec<String>` | 本步**驶出路网**的车辆 id 增量 | `getArrivedVehicleIdList` 的数据源；`removeVehicle` 的车**不**进 |
| `Simulator.veh_stats`: `BTreeMap<String, VehStats>` | 「曾出现过」全部车辆的逐边统计 | `getAllVehiclesStatistics` 的数据源；出生即建、移除/驶出不删 |
| `Simulator.type_class_name`: `HashMap<i32, String>` | 车型 id → 中文名 | `vehicleType` 属性（避免给 `VehicleParams` 加 `String` 破坏 `Copy`） |
| `Simulator::type_max_speed(type_id)` / `set_type_max_speed(type_id, v)` | 按车型**共享**的速度上限读写 | `maxSpeed` 属性与 `setSingleVehicleMaxSpeed` 共用同一张表（与 VSL 写入点同源） |
| `Simulator::remove_vehicle(id) -> bool` | 从在网车辆表移除 | 返回是否命中；**不**写 `arrived_tick`、**不**删 `veh_stats` |
| `Simulator::insert_external_vehicle(id, params, landing)` / `move_vehicle_to(id, landing) -> bool` | 外部加车 / 摆位的唯一内核 | `addVehicle`/`addVehicleXY` 与 `move*` 共用；`Landing` 把「路段落位 / 连接器落位」的 `pos` 负值约定收敛在一处 |
| `Simulator::route_between(from, to)` / `refresh_route(id)` | 确定性 BFS（最少跳、同层边号最小）/ 按 `route_map` 重算路径 | `setSingleVehicleRoute` 的落地点；跨边时命中新边才重算 |

- `SimStats` 全部字段（`veh_steps`、`mandatory_slow`、`zip_slow`、`lookahead_lead`、`free`、
  `dual_occupy`、`conn_blocked`、`lc_yield`、`lc_will_left/right`、`lc_left/right_unsafe`、
  `lc_start_left/right`、`lc_no_target`、`lc_try_mand/gain`、`lc_nt_mand/gain`、
  `lc_nt_both_blocked`、`lc_nt_dir_not_allowed`、`lc_line_bound_hit`、
  `lc_esc_will/start/unsafe`、`lc_esc_prob_drop`、
  `zip_cap_sub_half`、`zip_cap_sub_tenth`）
  都是**每步计数累计**，用于定位瓶颈而非语义。其中
  `zip_cap_sub_half` / `zip_cap_sub_tenth` 是 dwell 深度诊断（2026-12-09）：
  在 `cap_zip` 站内，当 zipper 触发且确实压低速度时，按压后速度分别记 `< 0.5 m/s`（明显减速）
  与 `< 0.1 m/s`（halting 口径，与 `flow_compare.py:161` 一致）的车辆步数，与只数「是否压低」的
  `zip_slow` 口径分离、不混装。**纯诊断计数，不参与任何行为分支** ⇒ 默认轨迹逐字节不变
  （G1 背书）；不是新开关，不计入 §4.7 的 `LS_*` 数。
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
  `lc_esc_prob_drop` = 逃逸尝试通过安全闸门、但被**概率闸门**丢弃的车辆步数
  （T-705 新增；此前这类尝试没有任何计数器，空转比的分母不完整）。
  四者只统计逃逸目标，**不替代** `lc_left/right_unsafe` / `lc_start_*`（逃逸发起/被拒同时照常记入后者）。
  前置判据口径：`lc_esc_unsafe / (lc_esc_start + lc_esc_unsafe)`，> 0.90 判「空转」；
  含概率丢弃的完整分母为 `lc_esc_start + lc_esc_unsafe + lc_esc_prob_drop`。
- `lc_no_target` 的拆分口径（`lc_try_*` = 进入目标选择的车辆步数，`lc_nt_*` = 其中返回「无目标」的车辆步数）：
  `lc_nt_mand + lc_nt_gain == lc_no_target`；`lc_nt_both_blocked + lc_nt_dir_not_allowed == lc_nt_gain`。
  后两者的划界由纯函数 `classify_gain_target` 唯一给出（「两侧方向都不可用」vs「意愿侧方向不可用」）。
- **安全拒绝的归属（T-001c 起的口径）**：目标选择只回答「想去哪」，安全判定只在执行闸门
  一处（源码两段式：`getTargetLane:389-393` 返回车道 → `changeLane:87` 一票否决）。因此：
  - `lc_left_unsafe` / `lc_right_unsafe` = **选定了方向但闸门拒绝**，**含强制分支**；
  - `lc_no_target` = 只剩「方向不可用」一类，**不含**任何安全拒绝；
    （历史注记：曾用 `lc_nt_mand_unsafe` 记「强制分支候选不安全」，该字段自 T-001c 起无写入点、
    已于 td-burndown 批次删除；安全拒绝一律看 `lc_left_unsafe` / `lc_right_unsafe`。）
  - `lc_no_target` 的下降必然伴随
    `lc_left_unsafe` 等量的上升（重分类，非行为变化——核对口径见 `PROJECT_REFERENCE.md` §2.3.1）。
- 跑着 `liikesim-rs.exe` 时 `cargo build` 会因 exe 占用失败 → 先 `Stop-Process`。
