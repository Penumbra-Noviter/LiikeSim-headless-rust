# CODE_WIKI —— liikesim-rs 技术权威源

> 本文件是**技术细节的唯一权威源**，兼代码导览（文件结构 + 模块职责 = CODE_MAP 职能，不另建 CODE_MAP）。
> 与 `PROJECT_REFERENCE.md`（项目介绍/验收/标定决策/已知差异）**零重叠**：
> 想知道「为什么这么定」看 PROJECT_REFERENCE，想知道「代码里怎么实现、约束是什么」看本文件。
>
> 机械标记（行数/测试数/开关数）由 `scripts/doc_sync.py` 维护，
> 手改会被 `--check` 判漂移。叙述部分无自动校验，改动时请同步更新对应引用。

## 目录

1. [文件结构与模块职责](#1-文件结构与模块职责)
2. 已实现的 socket 接口 —— 明细见 `wiki/socket-api.md`（本节只留索引）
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
                 三属性回读走 `round_double`（**不是** `round_float`，见 `wiki/socket-api.md` §2.10）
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
| `src/main.rs` | 499 |
| `src/network.rs` | 2038 |
| `src/nmv_api.rs` | 757 |
| `src/obstacle.rs` | 489 |
| `src/obstacle_api.rs` | 1184 |
| `src/people.rs` | 443 |
| `src/people_api.rs` | 1588 |
| `src/proto_util.rs` | 966 |
| `src/queue_stat.rs` | 401 |
| `src/result.rs` | 602 |
| `src/result_api.rs` | 1288 |
| `src/road_api.rs` | 1964 |
| `src/server.rs` | 2896 |
| `src/signal.rs` | 2296 |
| `src/signal_api.rs` | 1671 |
| `src/sim.rs` | 13256 |
| `src/vehicle_api.rs` | 3594 |
| **合计** | **41713** |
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
| `java_number.rs` | **Java 数值语义的唯一入口**（TD-53；收敛前这套语义在协议层散成 **6 份副本**）：`round_float`（`Utils.roundFloat`：**f32 算术** + `int` 饱和 `±2^31`）/ `round_double`（`Utils.roundDouble`：**f64 算术** + `long` 饱和 `±2^63`）/ `float_text`（`Float.toString` 文本）；`NaN` / `Infinity` 文本的唯一实现是 `pub(crate) special_text` | 不做参数解析、不读仿真状态、**不复刻 `Double.toString` 的常规量级形态**（那仍在 `proto_util::java_double_text`，两条差异见 `wiki/socket-api.md` §2.12 与已知差异 #47）；三套语义**不得互相替代**（`1e9` 上 `round_float` 给 `214748.36`、`round_double` 给 `1000000000.0`） |
| `proto_util.rs` | 协议层共享的 Java 文本与参数解析 **13 个公开名 = 10 个定义在本模块 + 3 个再导出**：本模块定义的 `java_list` / `java_string_list` / `fail_with` / `REQUEST` / `int_param` / `finite_f32_param` / `string_list` / `int_list` / `java_int_value` / `java_double_text`，加上 **`round_float` / `round_double` / `java_float_text`**（TD-53 起是 `java_number.rs` 的同名 `pub use` 再导出，**定义只在 `java_number.rs`**；`java_double_text` 仍留此处 —— 它与 `float_text` 的极端量级差异是已登记的非零行为面，不属搬迁范围） | 不含任何命令语义；**只剩 `int_list` 有私副本**：`lane_api` / `road_api` / `signal_api` / `vehicle_api` 各 1 份（`git grep -c 'fn int_list' -- src` = 5 处定义 = 1 公共 + 4 私有），TD-104 按「三组语义」判**有意不合并** ⇒ 不是 TD-51 遗留；⚠ `round_float` ≠ `round_double` 且 `java_float_text` ≠ `java_double_text`（后者在 `\|v\| < 1e-4` / `>= 1e16` 出指数形态，见 `wiki/socket-api.md` §2.12 与已知差异 #47） |
| `detector_api.rs` | M4 检测器族 4 条命令的参数解析与响应串、4 属性白名单、`interval` 窗口聚合、`dispatch`（族入口，表内 4 条） | 不改仿真语义（只调 `DetectorTable` 读访问器与 `proto_util` 纯函数） |
| `obstacle.rs` | M5 障碍物状态的**唯一存储**（`ObstacleTable`：追加式列表 + 按 id 取值的视图）与落石形状生成（确定性 LCG，`1+n` 次抽样）；`push_rock` / `clear` / `len` / `view` / `iter` | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**（`Simulator` 持它，反向不成立）；不在读侧重新生成形状 |
| `obstacle_api.rs` | M5 障碍物族 2 条命令（1 写 + 1 读）的参数解析与响应串、3 属性白名单、`dispatch`（族入口，表内 2 条）；入口 `f32` 窄化、三属性回读 `round_double` | 不改仿真语义（只调 `Simulator::place_rock` 与 `ObstacleTable` 读访问器）；**不建模车辆受阻**（`wiki/socket-api.md` §2.10 末） |
| `people.rs` | 行人状态的**唯一存储**（`PeopleTable`：顺序 id 列表 + 三队列）与落地语义：写侧 `push_add` / `push_move` / `push_remove` / `process_pending` / `clear`，读侧 `has_id` / `len` / `ids` / `get` / `pending_counts` | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**；**不推进行人**（外部行人只由命令改位置） |
| `people_api.rs` | M6 行人族 5 条命令（3 写 + 2 读）的参数解析与响应串、四属性白名单、`dispatch`（族入口，表内 5 条）；`peopleId` 只收 JSON 字符串 + 早失败；入口 `f32` 窄化、四属性回读 `round_double` | 不改仿真语义（只调 `Simulator::people`（`PeopleTable`）的写/读方法与 `proto_util` 纯函数；内核**没有** `Simulator::place_person`，入队全在 `people_api` 私有 `place_person`）；**不做 vehicle 让行**（`wiki/socket-api.md` §2.11） |
| `nmv_api.rs` | M6 非机动车族 5 条命令的**参数校验顺序**（零状态）+ `dispatch`（族入口，表内 5 条）：全部通过后一律 `请求失败：非机动车运行管理器尚未绑定` | 不实现 runtime / 状态机 / 几何 / 属性白名单；**不物化成功串**（原版不可达，无消费者的 `const` 会破 `^warning:` 门） |
| `result.rs` | T-801 结果记账的**唯一存储**（`ResultRecorder`：`BTreeMap<车辆编号, 有序采样>` + 队列表）与两份 CSV 文本：`push_trajectory` / `push_queue_row` / `record_step` / `clear` / 两个 `*_csv_text`；口径细节见 `wiki/socket-api.md` §2.12 | 不做协议 I/O、**不写仿真器任何字段**（只借只读引用）、不参与任何排序键 / 随机源；不落盘（那是 `result_api`） |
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

> **2026-12-10 分卷**：本节 57 条命令的族表、参数、语义与成功/失败串原文**全部**移至
> `wiki/socket-api.md`（正文逐字保留、小节编号 2.1–2.12 不变）。
> 本节只保留编号占位：查命令直接看 `wiki/socket-api.md`；小节编号 2.1–2.12 在那边继续有效。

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
11. **行协议防御（读侧）**：单行上限 **64 KiB**（`LINE_LIMIT`）+ 首字节前空闲超时 **300 s**
    （`READ_TIMEOUT`）+ 单条请求行从首字节到换行的总期限 **10 s**（`LINE_COMPLETION_DEADLINE`，T-105B）。
    超限/超时/超期一律打一行 `eprintln!` 并**只断开该连接**，服务继续 `accept`，永不退出。
    写侧对称防护见 `frame_response()`（换行消毒 + 一次 `write_all`）。
    必要性：接受循环是**单线程串行**的，而 `BufRead::read_line` 自身无长度上限、连接也无读超时
    ⇒ 一个只发字节不发换行（或连上就静默）的客户端可以长期冻结整个仿真端，其他客户端全部连不上。
    长度判定用「内容字节数」（**不含**帧尾换行），故恰好 64 KiB 的请求仍合法。
    超时判定必须同时认 `WouldBlock`（Unix）与 `TimedOut`（Windows），见 `is_timeout()`。
    读循环用同一 `BufReader<TcpStream>` 单句柄读写（Windows 上 `try_clone` 后改读超时不传播给克隆句柄）：
    首字节前由 `READ_TIMEOUT` 管辖，首字节到达起用 `Instant` 计总期限并在每次读前取
    `min(剩余期限, read_timeout)`；期限按请求行重置。
    ⚠ **已知边界（T-105B 后）**：串行模型下连上但不发首字节的空闲连接仍最多阻塞其他连接 300 s
    （慢速分段/空闲半行已被 10 s 总期限限制）；未新增写超时（客户端不读导致写阻塞不在本范围）。
    详见 `DEV_LOG.md`〈批次 105〉。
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
    | `lane_open(edge, lane)` | **只查开闭** | 出发车道选择、换道方向的**当前**车道（`preferred_change_lane` + 主决策链 `lc_forced_intent` / `has_safe_change_target`，后者 TD-150 补接） | `LaneDto.isAvailableDepartureForVehicle:90-103`；`LC2013ModelImpl.isAllowLeftLaneChange:1232-1238` 传给 `isLeftLaneChangeAllowed:113-126` 的是**当前**车道 |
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
    | **启动保持期** | `v.spawn_hold.steps() > 0`（TD-120：`SpawnHold::{NaturalSpawn,Injected}(u8)` 枚举承载「剩余步数 + 来源判别」，读点据此可判别来源） | ✅ **自然投放车默认进入 4 步**（`SimConfig::spawn_hold_steps` 默认 = `INJECT_SPAWN_HOLD_STEPS`）；仍执行原版行人 advisor 等价计时器 |

    ⇒ 契约：**自然投放车出生后的前 4 步不经过 ⓪–⑧ 任何一站**（不跟驰、不换道约束、不合流、不信号、
    不入口准入），只按投放初速推进 + 计数器自减；但原版 advisor 的停稳计时器仍在此分支之后执行：旧速度 ≤1e-6 时更新
    `ped_stopped_frame_count`，1..9 帧把 next speed 覆写为 0。该覆盖位于本早退内部，不等价于经过 ⓪–⑧。
    这是**静默例外**：按 8 站（+ `conn_hold_hit`）契约给链加站的人会默认以为「所有车每一步都过站」，
    而该例外让同一条链对这 4 步完全失效。**改动纪律**：① 新增/移动早退分支都必须放在 `SpeedChainCtx` 组装**之前**；
    ② 若要让保持期受某个约束站限制，必须改本例外本身；那是机理改动，须按 `AGENTS.md` §4 重跑 7 项验收（G1 会变）。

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
   **提交与广播是两件事（批次 91 / TD-152）**：`setRsuSpeedLimit` 只写 `targetSpeedLimitKmh`
   （源码 `RSUAppLayer.java:104-112`），`lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`
   只在 1 s 周期的 `updateAndBroadcastVsl:122-131` 写 ⇒ 本实现 `set_rsu_speed_limit` 只记账目标，
   `update_vsl_switch` 在整秒相位置 `rsu_has_broadcast` 并推进时间。**`targetSpeedLimitKmh = 0`
   是合法目标**（`is_some` 判「已提交」，不是 `> 0`）。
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
| `LS_MIN_GAP_EXTRA=<m>` | 跟驰安全间距余量（默认 **3.5**；批次 75 前是 5.0）。来历、两次变化的补偿对象与当前码基重扫表见 `PROJECT_REFERENCE.md` §3.1 |
| `LS_ENTRY_GAP=<m>` | 入口区（< `LS_ENTRY_ZONE`）内的跟驰安全间距余量（默认 2.0） |
| `LS_ENTRY_ZONE=<m>` | 入口区长度（默认 15 = 原版 `isAvailableDepartureForVehicle` 门槛） |
| `LS_ZIP_APPROACH=<m>` | 标定项：进口车道「到路段末端」多少米内的车也纳入合流队列（默认 30；**`=0` 为源码字面口径**，会使停车 277→112、奖励 −1.93→−0.92［第 5–7 轮历史值；B37 后默认 427 / `AP0` 55，见 `PROJECT_REFERENCE.md` §2.2］） |
| `LS_ZIP_KRAUSS_EXTRA=<m>` | 合流队列跟车时的 Krauss 间距余量（默认 **跟随 `min_gap_extra`，当前 3.5**；**设为 0 即原版口径 7.5 m**，停车 384→18［B37 前历史值］） |
| `LS_ZIP_RELEASE_FRAMES=<n>` | **合流站放行的停驶帧数门槛**（默认 0 = 关 = 现行为）。`> 0` 时速度链 ④ `cap_zip` 对「已连续停驶 `≥ n` 帧 **且** 合流虚拟前车当前速度 `> 0`」的车不再输出合流跟驰值（常为 0），改输出 `min(链上当前速度, 虚拟前车速度)`；伙伴停着（真队列）时行为不变。停驶帧数**复用** `Vehicle::ped_stopped_frame_count`（原版停稳计时器，合流站读到的是**上一帧结算后**的值），不新增逐车字段；命中量记 `SimStats::zip_release_hit`。**标定项**（原版合流约束无帧数上限）。**实测判负**：绑定 537/86/48 次（N=10/15/20），dwell ≥2 s 6.1%→0.6%（N=10）——尾巴确实变短，但 halting 0.131→0.144/0.150/0.139、stop_events 427→512/508/460、ramp/merge 同时下降，e2e `mean_reward` −7.062→−7.420、`stop_event_count_sum` 419→440 ⇒ 放行把车送进合流区再停一次，净增停车次数；保留作对照 |
| `LS_MANDATORY_SLOW=1` | **开启**强制换道礼让减速（`adjustSpeed` 复刻）。**默认关**（批次 75 翻转）。原版 `LC2013ModelImpl.adjustSpeed`（`F:\rs\decompiled\…\lcmodels\Impl\LC2013ModelImpl.java:803`）在 823 个反编译 `.java` 里**只有定义、零调用点** ⇒ 死代码；旧默认开属于自造机制（`PROJECT_REFERENCE.md` §4 #4 / ADR-10）。`=1` 可逐项复现旧行为（ramp 8.041 / merge 10.502 / stop 427）。开关旧名 ~~`LS_NO_MANDATORY_SLOW`~~ 已随默认值翻转而改名，`LS_*` 计数不变 |
| `LS_MAND_SLOW_DIST=<m>` | 上述减速的触发距离（默认 `1e9` = 等效全路段；只在 `LS_MANDATORY_SLOW=1` 下有意义） |

### 6.2 源码字面口径（保持默认即当前行为，`=0`/开关可切到别处）

| 开关 | 作用 |
|---|---|
| `LS_ZIP_GAP=<m>` | zipper 合流额外间距（默认 5.0 = 源码字面） |
| `LS_ZIP_ZONE=<m>` | zipper 作用区半径，**以合流点（连接器末端）为原点**（默认 30）。⚠ **「源码字面」只对上游半边成立**：源码 `VehicleFollower:110-123` 的队列只收节点内车 + 进口尾车；「已落地下游 0–30 m」的收录是本实现的偏离（`PROJECT_REFERENCE.md` §4 **#61**，批次 34 判负仅补记账） |
| `LS_CONN_GAP=<m>` | 连接器入口准入：同一连接器尾部车须已推进多少米才准下一辆驶入（默认 0 = 关；实测扫到 24 m 也几乎无影响，因为连接器从未饱和） |
| `LS_CONN_LEADER_SAME_CONN=<0\|1>` | **连接器相「同车道前车」只认同一条连接器的车**（默认关 = 现行为，开 = 源码字面，`src/sim.rs::leader_vehicle_in_lane`）。源码依据：原版 `VehicleDto.findPredVehicle:192-223` 对 `isTransfer` 车先在 `intersectionVehicleNum` 里按 **`getNextConnection()` 等值**过滤再取 `transferPos` 最近者，找不到才回落到下游车道头车 ⇒ 3-2→4-2 与 3-3→4-2 两股车在节点内**互不可见**（跨 lane 只由 zipper 仲裁）。本实现的车道索引按 `(edge,lane)` 建、两条 3→4 连接器都落在 `(4,2)` ⇒ 默认会把另一股车当同车道前车（缺口只减半车长、不减 zip 5 m），跨 lane 冲突被**双重计数**。**实测判负**：默认档 `stop_events` 427→**474**（靠向原版 493）、`veh` 45.99→46.93，但 halting 0.131→**0.148**、ramp 8.243→**7.813**、merge 10.303→**9.910**、inject 0.602→**0.595**（仍是「速度 vs 密度」二选一前沿）；在源码字面成员集（`LS_ZIP_APPROACH=0`）下**零效果**（stop 52→56、3 车组占比 41.1%→39.4%、`J0` 位置 25.96 m 不变）⇒ 保留作对照，默认关 |
| `LS_ENTRY_FREE_S=<s>` | 入口门控对新车的豁免窗口（默认 0；**非 0 会重叠投放并打死系统**，已被证伪的推断） |
| `LS_ENTRY_CLEAR_EXCLUDE_TRANSFER=1` | 入口占用判据 `entry_clear` 把 transfer 车（`conn = Some`，仍在连接器内）排除出占位（**默认关 = 现行为**，把它们算作同车道前车）；#64 连接器相位占位修复开关（Prototype 对拍：缺陷成真，绑定率 23.9%）。**复核判负、保持默认关**：改造网 A/B 重复可复现——road 2 成功投放 +3.9%/重试累计 −32%，road 5 成功投放 −10.4%/重试累计 +204,099；highM 绑定 0（开关 ON 逐字节 = G1）。详见 `DEV_LOG.md`〈批次 97 复核补记〉 |
| `LS_DEMAND_MERGE_CARINPUT=1` | 同边多条 `carInput` 的车型表按源码语义「最后一个覆盖整边」：把同一 `road_no` 上的所有 `carInput` 合并，车型表取**最后一条** `carInput` 的 `vehicle_types`（源码 `Init.calculateVehicleDistribution` 循环里 `buildVehicle(edge, carInput.getVehicleTypeHashMap())` 每次 `put(edge, ...)` 覆盖；counts 仍按各 `carInput` 的 λ 累加，与源码 `possion` 同构）。**默认关 = 现行为**（每条 `carInput` 独立建栈、各用各的车型）⇒ 默认路径逐字节不变（G1 背书）；#64 第 2 子项。默认路网 3 条 road-1 `carInput` 全用同一车型 ⇒ 绑定 0 |
| `LS_ENTRY_CLEAR_TYPE_LEN=1` | 入口判据 `entry_clear` 的新车长从硬编码 5.0 改为**实际投放车型**的 length（原版 isAvailableDepartureForVehicle 用的是已绑定车型）。**默认关 = 硬编码 5.0**（现行为）⇒ 默认路径逐字节不变（G1 背书）；开时先抽车型再判入口，RNG 顺序改变。#64 第 3 子项；默认路网全车型 length=5.0 ⇒ 绑定 0 |
| `LS_INIT_GAP_CONSISTENT=<0\|1>` | 投放初速改用**入场跟驰同源**的间距余量（默认关）。开 = 初速不再按余量 0 解出却被余量 2.0 约束。**实测判负**：整跑轨迹与默认逐字节相同（`AD3EBCD6…`），本路网投放序列不改变二分收敛点；保留作对照 |
| `LS_FOLLOW_LANE_CAP=<0\|1>` | **跟驰分支按车道限速封顶**（默认关）。源码依据：原版 `CalculateSpeed:82` 取 `speedLimit = currentLane.getLane().getSpeed()`（本路网 30.0）→ `:91` 作为 `desSpeed` 传入 `followSpeed` → `:115` Krauss 分支 `Math.min(kraussFollowSpeed, desSpeed)` ⇒ 跟驰**最终**被封顶在车道限速。本实现 `follow_speed_with_extra` 只夹 `vmax_cap = maxSpeedCopy`（XML `maxSpeed` 33.33，`setMaxSpeedCopy` 全库零调用者）。开 = 在 ⓪ `speed_base` 的跟驰出口再 `.min(cap)`（`cap` 即 `lane_speed_cap`，与原版 `speedLimit` 同源；⓪ 是链上唯一会抬速的一站、①–⑧ 只取 min，故 ⓪ 出口封顶等价于全链封顶）。**实测判负**：超速样本确实归零（44,827 → 0，max 33.33 → 30.00，与原版一致），但 ramp 8.243→7.516、merge 10.303→9.542、stop_events 427→548 ⇒ 验收 3/7 → 2/7（下游 edge4 减速经回压传导至合流）；保留作对照 |
| `LS_SPAWN_HOLD_STEPS=<n>` | **自然投放车**（`carInput` 撒出来的车）保持初速的步数。**默认 = `INJECT_SPAWN_HOLD_STEPS`（= 4）= 源码事实，不是实验项**（批次 28 / TD-78 翻默认）：原版 `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对**全体车**生效、`< 5` 时返回当前速度不加速 ⇒ 自然车出生后速度恒定恰好 4 步（T-002 实测占 99.5%）。与外部注入车**走同一生效分支**，但字段已按 TD-120 拆为 `SpawnHold::{NaturalSpawn,Injected}(u8)`（枚举同时承载剩余步数与来源判别，批次 39），只是作用对象与来源不同。**保持期的语义（批次 88 起）**：照跑整条速度链、终值取 `min(链, 当前速度)` ⇒ **只禁加速、允许减速**（源码 `VehicleFollower.java:83-84` 的 `if (cap < nextSpeed)`）。**`=0` 是显式关闭**（回退装置：产物须逐字节等于旧 G1，即 `=0` 的回退目标见 `PROJECT_REFERENCE.md` §2.3 的历史坐标；本文件**不写死哈希与字节数**，只指向）。⚠ 坏输入落到**相反**端点，不许当成同一类：`abc`（解析失败）⇒ 默认 **4 = 开**、`-1` ⇒ `max(0)` ⇒ **0 = 关**、`300` ⇒ 夹到 255（不 panic）。默认轨迹因此在批次 28 改变，G1 已重冻结（`PROJECT_REFERENCE.md` §2.3） |
| `LS_SPAWN_HOLD_FREEZE=1` | 把上面那条保持期退回旧「**速度冻结**」语义（整条速度链短路）——**布尔，默认关 = 源码语义**（批次 88 / T-88A，逐字节回退装置）。批次 86 审计（audit-m5m6）实测原版 **4.94%** 的车在头 4 步净减速（median −0.40 m/s、p10 −1.31、max −1.80）⇒ 旧「冻结」在物理上不允许刹车。批次 88 翻默认后轨迹 7 项仍 **6/7**（`stop` 400→392、ramp 9.646→9.793、merge 11.311→11.356、`lane_changes` 2135→2145、inject 0.644→0.645；`veh` 44.73→44.603 本已 ✗），G1 已重冻结；`=1` 的产物逐字节等于批次 79 的旧 G1（`PROJECT_REFERENCE.md` §2.3） |

### 6.3 源码缺口补全（已实现但**默认关**，见 PROJECT_REFERENCE「已知差异」）

| 开关 | 作用 |
|---|---|
| `LS_LC_YIELD=1` | 打开换道执行期「目标车道后车让行」（`calculateFollowerSpeedWhenChangingLane`）。实测绑定率仅 1.9%、验收 5/8→4/8 |
| `LS_LC_YIELD_GAP=<m>` | 上述机制的跟驰安全间距余量覆盖（默认沿用位置相关余量；**`=0` = 源码口径**，只减 XML `minGap`） |
| `LS_LC_RESET_GAIN=1` | 换道完成时把四个增益累积器归零（原版 `executeLaneChange` → `initAllParameter`）。实测归一化误差 4.77→4.30，方向对但幅度不够 |
| `LS_LC_PROB=1` | 换道概率改用源码 `calculateLaneChangeProbability`。**与 `LS_LC_RESET_GAIN` 同开会把系统打死**，两者不可同开；完整数字见 `DEV_LOG.md` 第 7 轮 §7.7。⚠ **默认（关）的概率闸门实际是常数 0.5**（`(0.5·min(gap/20,1)).max(0.5)` 值域 ≤0.5，max 后恒 0.5 ⇒ gap 项空转），不是注释里写的 `+0.5` 斜坡；「按注释把公式修对」会让非强制发起翻倍、`lane_changes` 估 ≈+390 顶穿上限 ⇒ 现状是有意标定，改前先看 `PROJECT_REFERENCE.md` §4 **#6** 与 `DEV_LOG.md`〈批次 86〉 |
| `LS_LC_LINE_BOUND=1` | 补源码 `LaneDto.isLeftLaneChangeAllowed:117-119` 的**位置边界**：`pos ∉ [0, 路段长度]` 时左右两个方向都判禁换。本路网实测**不是死规则**（确有命中）；但开关打开后 `merge_speed_ms` 与 `inject_edge1` 两项由 ✓ 变 ✗ → **判负、不入默认**；完整数字见 `DEV_LOG.md` T-001e 节 |
| `LS_LC_ACCEL_ESCAPE=1` | 补源码「逃离被占用加速车道」：相邻车道是加速车道且有车 → 无条件想换到该加速车道的**另一侧**，并同时把该车抬成「愿意换道」（源码 `getTargetLane:564-574` + `isWillingToChangeLane:187-191`）。规则本身**不做安全判定**（安全性仍只在执行闸门）。本路网实测**空转**（逃逸尝试被安全判定否决占绝对多数）→ **判负、不入默认**；完整数字见 `DEV_LOG.md` T-001f 节 |
| `LS_LC_LANE_WIDTH=1` | 换道横向完成阈值改用**单车道宽 3.5 m**（源码字面：`LC2013ModelImpl.java:1067` 的 `currentLane.getRoad().getWidth()`，`sprite/Road` 每车道一个、宽度 = `<lane width>`）。默认关 = **路幅宽**（`<route width>`，2 车道 7.0 / 3 车道 10.5 ⇒ 横向要走两个车道宽，换道时长 2.65 s → 3.57/3.80 s）。**实测判负、不入默认**：当前 62.5% 的换道起手在跨路段时被清掉（只 808/2157 跑完），时长压短会让更多跑完，`lane_changes` 2338 → **2576**（离带上限 2243 更远）；同时 halting 0.109→**0.056**、stop 405→**214**、merge 10.928→**12.173**、veh 45.497→**42.548** ⇒ **2/7**。保留作对照；详见 `DEV_LOG.md`〈批次 76〉与 `TECH_DEBT.md` 复核关闭表 TD-147 |
| `LS_NO_LC_RESET_HOP=1` | **默认开**（`=1` 关 = 旧默认）：进入 **`Connection` 型**连接器时清 4 个换道增益（源码字面 `UpdateVehicleLocation.java:219-230` 的 `initAllParameter`；`RdConnection`（本路网 edge2→3）只清换道状态）。旧默认两种换段都只清 `veh.change` ⇒ 增益带着跨段走，`edge4 2→1` 217 次里 209 次进 edge4 前最后在 edge3 lane2。**实测入默认（5/7→6/7）**：`lane_changes` 2338 → **2135**（进带 [2112.7,2243.3]）、merge 10.928→**11.311**、ramp 9.539→**9.646**、halting 0.107、stop 400、inject 0.644；代价 `veh` 45.497→**44.73**（本已 ✗）。G1 已重冻结（`3636575E…630CFC9C` / 89,688,985 B；`=1` 逐字节复现旧 `18B5C1DA…`）。详见 `DEV_LOG.md`〈批次 79〉 |
| `LS_DEMAND_STACK=1` | **需求侧改成原版「对象栈」模型**（**默认关 = 现行为**；`src/sim.rs::PlannedVehicle` / `DemandSource::stacks` / `activate_vehicles_stacked`）。开时：建栈时固定 id + 车型 + 计划秒（`VehicleBuilder.java:26-48`）、每秒清单 `Vec::pop()` = **LIFO**（`VehicleManagement.java:65-70`，后建者先入网）、入口受阻的车**带身份**顺延到下一秒清单尾部 = **栈顶**（`:248-253`，id/车型/计划秒保留；`deferred` 变真队列）；id 形态变为 `{路段}_{计划秒}_{桶内序号 1..N}`（原版 `TrafficUtils.generateVehicleId:19-26`，序号每桶复位）。**车数抽样只走一遍**（车型用独立派生流 `DEMAND_STACK_TYPE_SEED_XOR`）⇒ 开关不改每秒需求车数，归因可分离。**实测未入默认（批次 83）**：7 项仍 **6/7**（halting 0.107→0.110、stop 400→412、ramp 9.646→9.719、merge 11.311→11.354、LC 2135→2138、inject 0.644→0.646、`veh` 44.73→**44.618** 更差 0.11）；轨迹侧 id 语义与「计划-实际延迟」分布与原版同形（d==0 **28.3%** vs 原版 31.3%、d≥1 **71.7%** vs 68.7%，桶内序号连续 0 违例、单桶最大 7 辆与原版一致）⇒ 保真对齐成立但**零验收收益**，默认关、保留作对照（同 `LS_LC_LANE_WIDTH` 等处置）。详见 `DEV_LOG.md`〈批次 83〉、`TECH_DEBT.md` 复核关闭表 TD-145、`PROJECT_REFERENCE.md` §4 **#56** |
| `LS_DEMAND_LAMBDA_2DP=1` | **需求强度 λ 按源码口径取 2 位小数**（**默认关 = 现行为**）：原版 `Init.java:341-342` 调 `CommonUtils.divideTwoDecimal`（`F:\rs\decompiled\…\util\CommonUtils.java:23-26` = **float 除法 + `DecimalFormat("0.00")`**，HALF_EVEN）⇒ 本路网 6 个 `carInput` 的 λ = 0.49 / 0.92 / 0.48 / 0.17 / 0.28 / 0.16（精确 0.48613 / 0.91616 / 0.48079 / 0.16648 / 0.27762 / 0.16465）⇒ 期望需求 **+0.4%**（3700 s 内 +12 辆实测）。实现 `sim.rs::demand_lambda`。**实测未入默认（批次 84）**：7 项仍 **6/7**（halting 0.107→0.106、stop 400→397、ramp 9.646→**9.482**、merge 11.311→11.341、LC 2135→**2120**（余量 22→**7**）、inject 0.644→0.646、`veh` 44.73→**44.889** 仍 ✗）⇒ 保真正确但**换薄了 LC/ramp 余量、`veh` 仍差 0.81**，按「不为凑单一指标牺牲其它护栏」留默认关作对照（已知差异 `PROJECT_REFERENCE.md` §4 **#57**）。详见 `DEV_LOG.md`〈批次 84〉 |

### 6.4 实验/对照开关

| 开关 | 作用 |
|---|---|
| `LS_INIT_SPEED=<m/s>` | 投放初速覆盖（诊断用；**已证伪它不改入口 dwell**） |
| `LS_SEED=<n>` | **仿真核可控随机种子**（T-003 / ADR-001 方案 B，默认 = 旧硬编码常量 `0x5DEE_CE66_D0F1_1234`）。仅接管 `Simulator.rng`（**不动** `obstacle_rng` / `DemandSource.rng`，两者独立性是 ADR-001 明确保留的不变量）。取值支持十进制与 `0x`/`0X` 十六进制（`u64` 全域值域，`_` 分隔符剔除，不像 `num` 的 f64 路径会在 >2^53 丢精度）；**未设或非法值均落回默认** ⇒ 默认轨迹逐字节不变（G1 由 `gate.py --full` 的 g1 段背书）。用途：对拍复现、随机性敏感度回归、故障种子归档 |
| `LS_CONN_HOLD=<s>` / `LS_CONN_HOLD_GAP=<m>` | 连接器驻留实验（默认 0 = 关）：进连接器后头 `<s>` 秒内若到下游车道头车总距 < `<m>` 则速度置 0。用来量「硬编码原版 1 s 驻留」的代价——实测形状不对（停车超原版 4–13 倍） |
| `LS_MAND_STOP=1` | 强制换道改用源码字面硬停车（会匝道死锁，仅用于对照） |
| ~~`LS_NO_MANDATORY_SLOW=1`~~ | ~~关闭强制换道礼让减速~~ → **已改名为 `LS_MANDATORY_SLOW`（默认关）**，见 §6.1。旧名不再被读取 |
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
源码中出现的 `LS_*` 开关名去重后共 **39** 个，本文件登记 **39** 个。

登记完整：源码与文档的开关集合一致。
<!-- doc_sync:end -->

---

## 7. 诊断工具全表

> **工具数口径**（`td-cleanup` D01 建立，批次 51A 复核更新；勿混用）：`doc_sync` 的 `tools()` 计
> `tools/` **顶层** `*.py` + `*.ps1`，**不含** `tools/shadow/` 与子目录
> （`tools/golden/{m4,m5,m6}_*/derive_corpus.py` 三个只在「递归」口径里才会出现）。
> **具体数字以 §7 末的 `tools_count` 机械标记为准，本段不写死** —— 2026-12-13（批次 58）实测本段
> 手写的「43 = 42 + 1」已与实际（45 = 44 + 1）漂移 2，故删掉字面量、只留计数口径。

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
| `tools/shadow/` | **原版插桩工具链**（类遮蔽，不改 jar 本体）：在 `KraussModelImpl.followSpeed` 入口打印 `[ZIP]` 行——**触发面 = `isTransfer ∧ gap2pred < 20`**（批次 63 从旧的「`speed<0.3`」放宽，旧条件只能看到已经停下的车），字段含 `t/edge/lane/tPR/speed/gap/predSpd/vsafe/vmin/out/nextSpeed/caller/cls/pred`，`caller` 区分「CalculateSpeed 的同车道调用」与「`zipperMergeVehicles` 的合流调用」。重建与规程见其 `README.md`（**同一进程第二次 `start` 不重置 `endTime`**，见 `AGENTS.md` §6）|

### 7.2 宏观/区域统计

| 工具 | 用途 |
|---|---|
| `tools/flow_compare.py` | 按训练程序的区域口径（vsl/merge/ramp）统计轨迹，输出速度/车辆数/停车/行程时间/换道次数 |
| `tools/flow_compare.py --geometry` | 忽略轨迹 CSV 自带的 edge/lane 列，强制几何分类（与原版同一口径） |
| `tools/flow_compare.py::analyse_dual` | **双口径一次算两遍**（TD-140，批次 67）：`col` = 信 CSV 的 `edge/lane` 列、`geo` = 按坐标分类。存在理由：两侧对连接器样本的 edge 归属相反（原版保留上游 `from_edge`、本实现记下游），任何「按 edge 过滤」的指标在单一口径下都在量不同的东西。口径无关量（`unique_vehicles`/`mean_vehicle_count`/`peak`/`stop_events`）两套必须相同，工具据此自检 |
| `tools/r5_accept.py` | **验收对照表（双口径并列）**：每份 CSV 同时算 `col`/`geo`，每行输出 `官方值 ✓/✗ [列|几何]`。官方口径按指标分配（`METRIC_COHORT`）：`rsu_mean_halting`/`ramp_speed_ms`/`merge_speed_ms` → `geo`（都按 region 的 edge 过滤算）；`lane_changes` → `col`（几何会改写 lane 归属，实测 2178→3109）。`merge` 的带已按同一规则重锚为 **10.7–11.7**（原版几何 11.183 ⇒ 11.2 ± 0.5）。`--geometry` 保留为强制全几何（历史对拍）。口径无关指标两套不一致时打印 `[口径自检 FAIL]` 并 **exit 1** |
| `tools/band_selfcheck.py` | **目标带自洽性门禁**（TD-142）：原版轨迹（默认 `runs/orig_sock_highM/traj.csv`）在 `r5_accept` 的官方口径下必须**每项进带**。存在理由：带「来自原版实测」，口径一变而带不重锚就会出现「原版自己判 ✗」（实测：`merge` 旧带 11.2–12.2 vs 原版几何 11.183）。退出码 `0` 全进带 / `1` 有出带 / `3` 缺基准轨迹；已挂进 `gate.py --full` 的 **`bands`** 段 |
| `tools/entry_release.py` | **入口放行探针**（只读，T-69A / TD-141）：以 **edge1 的一次投放**为单元，量 `t_clear15`（首现 → 首次 `pos ≥ 15`，阈值 = `SEEN_DISTANCE(10)` + 半车长）、同车道相邻投放间隔 `Δ`、**闭合残差** `Δ − ceil(t_clear15)`、以及「多等一整秒时头车还差多少到 15 m」。预注册判据：**H1** 闭合率 ≥0.80（整秒量化是否说尽机制）、**H2** `t_clear15` 原版 ≤2.0 ∧ 我们 ≥2.2、**H3** 首样本速度差 ≥1 m/s ⇒ 下一跳是初速/hold，否则入口跟驰。`--pin vid,t` 单点。**行口径**：`is_transfer=1` 的行一律剔除（原版连接器样本的 `position` 是连接器进度、且该车已不在车道车辆表里；混进来会伪造 `gap < 0` 的「紧前车」，见批次 72）。`--self-test` 机械自检：连接器样本不得当前车（4 条断言）。退出码 `0`/`1`/`3`（表头既无 `pos` 也无 `position`） |
| `tools/accept_error.py` | **多配置排序**：按验收带半宽归一化的越界距离总和打分，支持 `--rewards label=value` 并入端到端奖励 |
| `tools/collect_episodes.py` | 汇总多个 run 的 `episodes.csv`，出分布（均值/极值/sd） |
| `tools/dwell_decomp.py` | **停留时间四段分解**（只读，三列对照；ADR-6 第一段 / T-58A）：把每车在网时长按帧分到 `entry`（edge1/5 入口段）/ `travel`（edge2 + edge3 非合流带 + edge4）/ `merge`（edge3 最后 30 m，即 `ZIP_APPROACH_ZONE`）/ `connector`（两侧口径各自判：本实现 `pos<0`+下游 `edge`、原版 `is_transfer=1`+上游 `edge`）四段，**互斥穷尽** ⇒ 四段之和 = 该车在网时长。每列打「秒/车、时间占比、停驶%（帧数）、p10/p50/p90、主/匝道分列、长度、时间占比/里程占比」+ **两份闭合校验**（① 四段和 − dt == 每车 `last−first`；② `ΣW_i == W=L/λ`，`W_i` 按 `T_window/span` 缩放）。`--baseline` 选对照列，`--merge-zone` / `--merge-downstream` 做口径敏感性。⚠ **`W=L/λ` 不是平均停留时间**（λ 只数 edge1 到达、L 含匝道车），见 §8.8。退出码 `0` / `1`（文件、表头、空轨迹）/ `2`（闭合 >5%）。背景与三列实测见 `DEV_LOG.md`〈批次 58〉 |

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
| `tools/stop_dwell.py` | **停车时长分布**（mean/p50/p90）与停车起点车道，把「停几次」与「每次停多久」分开；**停驶起点分区**（T-60A）：按起点的 `(edge, pos, 连接器归属)` 分成 `entry` / `merge_road`（edge3 末 30 m）/ `connector` / `travel`，连接器口径两侧各自判（本实现 `pos<0`、原版 `is_transfer=1`） |
| `tools/zip_sustain_probe.py` | **停驶尾巴的帧序归因**（只读，两侧同一几何口径）：`speed<0.1` 切连续停驶段 → 段长分布 + 段内 `>=10/15/20` 帧的 `real_queue`（同车道前方 15 m 有无慢车）与 `gate`（候选合流放行规则的**离线绑定面**）占比 + 直行车道 3-1 的停车段数与释放帧状态；`path:label` 可多传。口径与 `stop_dwell.py` 一致，`edge/lane` 一律走 `flow_compare.classify()`；退出码 `0` / `1`（空轨迹）/ `2`（读不到文件） |
| `tools/edge_speed_probe.py` | **边内速度水平探针**（只读，两侧同口径并排）：按边统计**自由流速度**（前方 100 m 内无车，含「本车道最前一辆」）、**跟驰速度**、间隙曲线、以及 `(间隙箱 × 前车速度箱)` 格内均速；末行打 `[gate-free]`（3 条边中 ≥2 条 `Δ ≤ −1.0` ⇒ H-F 上限差）与 `[gate-cell]`（可比格 = 两侧 n ≥ 30；≥ 半数 `Δ ≤ −1.0` ⇒ H-C 跟驰态差；全部 `|Δ| < 1.0` ⇒ H-S 结构差）。窗口 600–3600 s，只取路段样本（剔除连接器，两侧同口径）。**判读注意**：本探针的「前车」只取**同边同车道**（与原版 `calculateSafeInitSpeed` 一致），多车道边上「无前车」不等于无横向影响。退出码 `0` / `1`（空轨迹）/ `2`（读不到）/ `3`（表头缺列或位置列不是恰好一个）。背景见 `DEV_LOG.md`〈批次 55〉 |
| `tools/ramp_capacity_probe.py` | **匝道承载（H15-A）成因探针**（只读，两侧同口径并排）：把每个**匝道排队帧**（走廊 ≥2 车 ∧ 队尾 `<0.5 m/s`）的**排队首车**按「被什么挡住」三分类 —— `H-A 下游反压`（首车在走廊末段 30 m 内 ∧ edge2-lane3 尾部 `<6 m/s`）/ `H-B 局部`（首车前方 30 m 无车）/ `其余队内`；末行打 `[gate0]` 占比与判定（`≥60%` 归属，排队帧 `<100` 判样本不足）。另有速度位置剖面（5 段 × 30 m）、edge2-lane3 尾部速度耦合、单车间走廊停留时长（Little 定律核对）。**Q6 入场段段（批次 53）**：按**入场首帧净距**分箱（10–15 / 15–20 / 20–30 / ≥30 m，无前车记 999）比 `v_entry` 与 `v_30`，并按全轨迹首帧判定入场车是否**源头投放**（含投放首速）；末行打 `[gate0-entry]`（可比箱 <2 ⇒ 样本不足；全箱 `|Δv_entry| <1.0 m/s` ⇒ 分布差 H-B；≥半数箱我们低 ≥1.0 且同向 ⇒ 行为差 H-A）。**Q7 2-D 对照（批次 54）**：`(间隙箱 × 前车速度箱)` 分格比入场初速（无前车单独一格），末行打 `[gate1-2d]`（可比格 = 两侧 n ≥15，容差同为 1.0 m/s）—— 初速是**二元函数**，只控间隙等于没控变量（批次 53 就是在这里把「前车速度差」误判成「行为差」）。**走廊坐标两侧同口径**：路段 `u=pos`，连接器 `u=road_len(5)+进度`（原版 `position` 是进度；本实现 `进度=conn_len+pos`）。⚠ **本实现里匝道出口连接器记 `(edge=2, lane=3)`**（汇入 edge2 的 lane3），`from_lane` 才是 1 —— 按 `(2,1)` 过滤会静默丢掉整条 39.5 m 走廊。退出码 `0` / `1`（空轨迹）/ `2`（读不到）/ `3`（表头缺列或无位置列/两位置列）。背景与实测见 `DEV_LOG.md`〈批次 52〉〈批次 53〉 |
| `tools/conn_stop_onset.py` | **停驶起点触发点探针**（只读，两侧各自判相位）：把每个**停驶起点**（`speed<0.1` 的首帧）按 spec 的五类**互斥穷尽**分类（`step` 一步突降 / `gradual` 渐进 / `creep` 爬行 / `entered_stopped` 进区段首帧即停 / `short_window` 窗不足），并给出停驶首帧的 `D`（到合流点的剩余距离，与 `zipper_constraints` 的 `s` 同量）、`own_gap`（同 lane/同连接器前车）、`zip_gap`（跨 lane 虚拟前车，已减 `ZIP_EXTRA_GAP`）及其前车 id/速度。**`conn_len` 从数据自标定**（本实现用「路段→连接器」、原版用「连接器→路段」的位移守恒式，取中位数；样本 <5 回落 XML 属性值并打 `[warn]`）——不要抄 XML 属性（`5→2` 属性 40.27 vs 运行时 39.5257）。**两侧相位口径相反**（本实现 `pos<0`、原版 `is_transfer=1`，见 §8.3），`from_edge/from_lane` 本实现取上一个路段相位样本。段 = `connector`（连接器内，主口径）与 `merge_band`（edge3 末 30 m，**次级输出、不参与判定**）。`--pin vid,t` 打印单点状态与前 3 帧，可直接复现结论。末行打 `⇒ 判据 A/B/C` 或「样本不足」。**帧对齐容差（批次 62 修）**：`frame_at` 用「最近样本 + `dt/2` 容差」而不是精确 `1e-6` 相等 —— 原版 `sim_time` 带 ±1e-4 浮点抖动，精确匹配会漏掉同帧约 **22%** 的车辆、把真实前车判成「不存在」（批次 61 报的「104/493 无前车」即由此而来，修正后是 **0/493**）。退出码 `0` / `1`（空轨迹或读不到）/ `3`（表头缺列或位置列不唯一）。背景与实测见 `DEV_LOG.md`〈批次 61〉〈批次 62〉§62.1 |
| `tools/entry_context.py` | **进场上下文探针**（只读，T-64A）：以「**有前向 peer 的合流连接器穿越**」为单元，回答「为什么进场那一刻对面那辆车快一倍」。每 episode 记 `v_in` / `peer_speed_in` / `peer_d_in` / **`peer_frames_in_conn`**（peer 已在本连接器连续停留的样本数）/ peer 的**同连接器前车** / peer 的**合流前车**（跨 lane，`D` 更小里最近）/ **`peer_ahead`**（peer 前方合流组车数）/ **`group_n`**（进场帧合流组总车数）/ ego **进场前一帧的同车道前车**（`edge3` 同 lane、`pos` 更大）/ `persistence`；另出**到达节拍**（全列合流进场间隔的分位与 ≤1 s / ≤2 s 占比）。判据（spec §2，互斥穷尽）：**L0** `persistence ≈ round((v_in−peer_speed)/0.8)` / **L1** 相位（peer 多停留 ≥2 帧或 `D` 差 ≥3 m）/ **L2** peer 被前车压（缺口 ≥5 m 或前车慢 ≥2 m/s）/ **L3** ego 上游排队（缺口 ≥5 m）/ **L4** 未解释 / 样本不足。`--pin vid,t` 打印该帧合流组与同车道车辆。退出码 `0` / `1` / `3`。背景与实测见 `DEV_LOG.md`〈批次 64〉 |
| `tools/conn_traversal.py` | **连接器穿越级机制分解**（只读，T-62A）：以**一次合流连接器穿越**（同车、同一 `(3,2)`/`(3,3)` 连接器、样本相邻）为分析单元，回答「**位置差**与**次数差**能否被同一条链条解释」。每 episode 记 `v_in` / `peer_occ_in`（进场帧另一条合流连接器是否有车）/ `zip_gap_in`（**前向** peer 的缺口，`D_me − D_peer − 车长 − ZIP_EXTRA_GAP`；对侧车在自己后面时不算约束）/ `halt`（episode 内任何 `speed<0.1`）/ `D_halt`。输出 `P(halt)`、`P(peer_occ_in)`、`P(halt\|peer_occ)`、`P(halt\|peer_empty)`、进场 zip 缺口分位、`D_halt` 分位、帧级占用（0/1/≥2 车、两连接器同帧都被占）。判据（spec §5，互斥穷尽）：**J0**（`D_halt` p50 差 ≤4 m ⇒ 位置由成员集/作用区完全解释）/ `J0-部分` / `J0-不成立` / `J0-未定`；**J1**（条件命中率更缩 ⇒ 规则差）/ **J2**（到达条件更缩 ⇒ 队列没形成）/ **J3**（双因）/ **J4**（链条不足）/ `J-退化`（分母 0）/ `J-不适用`（本列连接器内零停驶）。另有**事后三分**（不改 J1–J4）：`P(zip_gap_in<0 \| peer_occ)` × `P(halt \| peer_occ ∧ 负缺口)`。**ADR-7 追加量（批次 63）**：`persistence`（负缺口从进场帧起**连续为负到离场**的帧数）、`need`（`ceil(v_in / 0.8)`，用地板磨掉进场速度所需帧数）、「磨得下来」= `persistence ≥ need` 及其真停率、**前向 peer 速度 p50**（外生描述量），并按 ADR-7 输出 `K1 / K2* / K-样本不足`（`*` = 预注册统计量 `persistence ≥ 3` 已饱和、零判别力）。条件概率一律以 **episode 数**为分母。`--pin vid,t` 打印该帧两条连接器上的全部车与缺口。退出码 `0` / `1`（空轨迹或读不到）/ `3`（表头缺列或位置列不唯一）。背景与实测见 `DEV_LOG.md`〈批次 62〉 |
| `tools/conn_timeline.py` | **连接器穿越时间轴 + 放行节拍差额的三锚点分解**（只读，T-76A）：每个 episode 记五个时刻 `t_last_edge3 → t_d30 → t_enter → t_release → t_exit`（`t_d30` = 到合流点剩余 ≤ `conn_len+30` 的**相位中立**几何锚点；`t_release` = 停驶后首个 `speed ≥ 0.1` 帧），三种配对锚点各自给出**逐对恒等式**（闭合差应恒 0）：进场锚 `Δ_enter = admit + dwell_pre + dwell_post`、离场锚 `Δ_exit = admit_n + dwell_pre_n + dwell_post_n`、D30 锚 `Δ_exit = reach_lag + wait_zone + tail`。`--metric node` 取节点 2 全部三条进口连接器、`merge` 只取两条合流连接器（**口径陷阱**：批次 75 的「放行间隔 1.00 vs 1.20 s」只在 node 口径复现，merge 口径两侧 1.9–2.0 s、被需求空档主导）。子集：`saturated`（后车在前车离开时已在末 30 m）与 `queue_active`（前车在末 30 m 被扣 ≥3 s）。`--pin vid` 打单点逐帧时间轴，`--out-dir` 才写逐车/逐对/时间轴产物。退出码 `0` / `1`（空轨迹或读不到）/ `3`（表头不合格）。背景与实测见 `DEV_LOG.md`〈批次 76〉（TD-143 收口：残差是**上游等待/管线深度**，不是合流放行槽） |
| `tools/merge_capacity_probe.py` | **合流区通行能力的四问会计 + 逐边密度-速度**（只读，两侧同口径并排）：Q1 `(3,4)` 出口流量 + 连接器占用时长、Q2 edge3 合流区内（`pos>=82 m`）停驶样本/连续停驶段、Q3 edge4 密度/慢车数/速度与回压耦合、Q4 离线重建合流队列后按 `gap_extra` 分档的净要求间距 + **用 `_follow` 逐字复刻跟驰链算出的「5 m 双计」精确生效面**、**Q5 逐边密度-速度**（帧均车数 / 均速 / 停驶占比，连接器样本剔除——`DEV_LOG.md`〈批次 51A〉那张逐边表的生产者）；末行打 `[gate0]` 判据。`path:label` 多传，**第 1 个=本实现、第 2 个=原版**；加载走 `flow_compare.load(extra_cols=...)`，`conn_len`/`road_len` 从数据反推并打印。**输入必须是完整轨迹**（从 t≈0 跑到结束）：三道 `[warn]` 守卫检查反推长度可信度（`conn_len==0` / 同一 `from_edge` 兄弟长度比 >1.05 / 出现物理不可能的 `from_edge=4`），警告不改退出码。**Q1 流量窗口 = 600–3600 s**，与 `r5_accept.inject_edge1` 的 300–3600 s **不同源**。退出码 `0` / `1`（空轨迹）/ `2`（读不到）/ `3`（表头缺 `sim_time`/`vehicle_id`/`x`/`y`/`speed`/`lane`/`edge`，或无位置列/两位置列并存）。背景与实测见 `DEV_LOG.md`〈批次 51A〉（含 §Falsify 的坏输入脚本） |

### 7.5 专项探针与端到端

| 工具 | 用途 |
|---|---|
| `tools/vsl_probe.py` | VSL 语义对照探针：同一组步骤打两个仿真器，比较限速真实效果（§5 的表就是它出的） |
| `tools/orig_capture.py` | 原版抓包（原始 response 落盘，供离线解析） |
| `tools/run_e2e_train.ps1` | **端到端验证**：起 serve(7021) → 跑指定回合 → 收尾停服并落日志。M1 起参数化：`-Root`/`-Out`/`-Mode`（`train` 或 `baseline`）/`-MaxEpisode`/`-Port`，全部带默认值且默认行为与第 6 轮等价；末尾 `exit $code` 使退出码可作确定性门 |
| `tools/e2e_decomp.py` | **端到端奖励的分量/位置分解**（只读，T-78A）：读训练程序的 `windows.jsonl`（`--col LABEL=path` 可多份），输出 ① 总账（窗口均值：`mean_reward`/合流速度/合流车数/停车事件/拥堵惩罚/速度奖励，并注明验收口径是 `episodes.csv` 的车样本加权值）；② 分桶时序（速度/车数/停车事件，看差异是「全程水平」还是「某段塌」）；③ **停车事件位置**按 `(edge_id, lane_id, is_transfer)` 聚合（两侧连接器相位约定相反，只比「在不在连接器内」与「哪个车道」）；④ 合流区「同密度下谁更慢」。背景：e2e 带 [−2.5,−1.5] 是原版**好分支**（原版 5 次中 2 次在内），分布 −3.21±1.22；本实现 −6.3937 在原版全区间 [−4.608,−1.427] 之外 ⇒ 真实缺口。退出码 `0` / `1`（空输入或读不到）/ `3`（schema 缺键）。判读见 `DEV_LOG.md`〈批次 78〉 |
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
| `tools/gate.py` | **一键门禁（T-004）**：把 `AGENTS.md` §4 的 8 条出口门收成两条命令，**硬常量全部写死在脚本顶部常量里**（不从文档读数字 —— 否则文档漂移时判据跟着漂，等于没判据）。`--fast`（提交前，≈ 30 s）= `cargo build --release` + `^warning:` 计数 + `cargo test --release`（**全部 target 累加**）+ `doc_sync --check` 四段；`--full`（收尾，≈ 10 min）= `--fast` 全部 + G1 轨迹指纹 + `proto_smoke.py` + 5 份语料对拍 + **`bands`（原版进带 + 带定义指纹，TD-148-③）** + **`self_test`（判据自检，TD-148-②）** + `LS_*` 计数 + `Cargo.toml`/`Cargo.lock` 零 diff + §4 第 8 条变更量核算（含 1000 行硬上限与 1.5× 超预估判定）。**`bands` 的双判据**：`band_selfcheck.py` 保证「原版自己每项进带」，`BANDS_FINGERPRINT`（= `r5_accept.bands_fingerprint()`）保证「带没被单侧放宽」—— 只有前者时，放宽带会让原版仍进带、门禁仍绿；合法重锚（如 TD-142）必须两处一起改。**`self_test` 段**把「判据还灵敏吗」从一次性检查变成每批必跑（此前它不在任何门禁段，曾恒 exit 2 无人察觉）。**`--fast` 明确不含变更量核算**：那一段读 `git show --numstat HEAD`，而 `--fast` 是提交前跑的 —— 那时该 commit 还不存在（`--help` 里写了这句理由）。**三值退出码契约**：`0` 全 PASS / `1` 有 FAIL（逐段打印 Expected/Actual）/ `2` **无法判定**（缺 `target/release` 产物、缺 `runs/highM_decoded.xml`、缺语料、git 不可用，**以及任一「部分」段**——见下）—— 两值分不开「判过了且不合格」与「压根没判成」，后者是最危险的假绿。**`部分`（PARTIAL）段一律折成 exit 2，不折 0**：`部分` 的定义就是「该段没有完整判成」，折 0 会让「判定从未执行」冒充 PASS。**由此 `--full` 必须带 `--estimate-added <a> --estimate-deleted <b>`**（`a/b` = 票面〈预估变更量〉），否则 `churn` 段的 §4 第 8 条 1.5× 判定无从执行、脚本必然给 exit 2 —— **这是正确行为，不是脚本坏了**（脚本不读文档里的数字，这一档只能由调用方给）。G1 产物（约 84 MB）与冒烟日志/结果目录全写**系统临时目录**、`finally` 删净，脚本**不写 `runs/`**。`--self-test` 用**手写字面量期望值**锁住每个判据的两侧（该红的红、该绿的绿）；它沿用同一套三值退出码，但 `2` 有**两种成因**：① **无法判定**；② **样本过期** —— `SELF_CASES` 每条可选第 4 项 `assumes`（`{常量名: 该样本按哪个值写的}`）里声明的常量当前值已变（如 `TEST_MIN_PASSED` 667→1338、`WARNING_MAX` 18→20），此时样本与常量对不上、判据两侧**根本没被对照**，属「没判成」⇒ exit `2` 并打印 `样本过期：常量 X 已从 a 改为 b，请同步样本字面量（**不是判据失效**）`；`1` 仍是真判据失效（保留原文「判据已不灵敏」），两者同现时 `1` 优先；`assumes` 拼错常量名属**脚本自身有错**，另打 `[BROKEN]` 并 exit `1`（不冒充样本过期，否则会把真失效盖住）。分这两类的理由：TD-112 实测过一次**合法**的常量收紧被自检误报成「判据已不灵敏」，下一个人会照着错诊断去改好好的判据。**新增常量化判据时必须补 `assumes`**（漏声明 ⇒ 该常量下次变更退回误诊）；可失败性注入点 `--expect-g1` / `--expect-g1-bytes` / `--root` / `--only` 不改变聚合语义。**`churn` 段的搬移扣除（批次 85 T-85A）**：用 `git --color-moved=blocks`（`-c` 强制 magenta/cyan 配色）逐侧数搬移行，`judge_churn(..., moved=(a,d))` 在机械行之外再按侧扣除 ⇒ **纯搬移不计人写、复制无删除侧不计**（实测三态 20/20、0/0、0/0）；这是 `AGENTS.md` §4.8〈机械性搬移例外〉的机械化落点，自检样本 4 条 |

<!-- doc_sync:begin tools_count -->
`tools/` 下脚本共 **53** 个，本文件 §7 登记 **53** 个。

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

> **2026-12-10 分卷**：692 个测试的完整清单（`doc_sync` 的 `test_list` 机械标记）已移至
> `wiki/test-list.md`——该文件由 `python scripts/doc_sync.py --write` 自动重写。
> 本文件只在 §9 顶部保留基线数字与验证命令，避免正文被近 700 行机器表格淹没。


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
  `zip_cap_sub_half`、`zip_cap_sub_tenth`、`chain_steps`、`chain_base_centi`、`chain_final_centi`、
  `chain_cut_steps`）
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
- `chain_*` 的口径（批次 57，速度链落差归因）：在速度链终点（⑧ 之后、停稳覆写处）累计
  `chain_steps` = 车辆步分母、`chain_base_centi` = **⓪ 基准**速度之和 ×100、`chain_final_centi` = 终值之和 ×100、
  `chain_cut_steps` = 终值严格小于基准的车辆步数。判读：`base_sum/steps` 与 `final_sum/steps` 之差
  就是**整条链（①–⑧ + 停稳覆写）**贡献的压低量。实测该差只有 **0.103 m/s**（14.7% 的步），
  ⇒ 跟驰落差主要来自 **⓪ 基准里的 `min_gap_extra = 5.0`**（标定项），不在链上任何一站。
  **纯计数、不改行为**（G1 逐字节背书），非开关。
- `lc_esc_*` 的口径（逃逸被占用加速车道，`LS_LC_ACCEL_ESCAPE=1` 才可能非零，默认恒 0）：  `lc_esc_will` = 逃逸规则把「增益未达阈值、本不愿换道」的车抬成愿意换道的车辆步数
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
