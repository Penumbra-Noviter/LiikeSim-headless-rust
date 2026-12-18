# 模块职责边界（CODE_WIKI §1 分卷）

> 自 `CODE_WIKI.md` 分卷（2026-12-15；为满足文档单体 ≤100 KB 阈值）。

---

### 模块职责边界

| 模块 | 只做 | 不做 |
|---|---|---|
| `network.rs` | XML → `Network`/`Road`/`LaneInfo`/`Connector`/`CarInput` 数据类；批次 127 / T-127C 起解析期状态收进私有 `NetworkBuilder`，按标签类别分私有方法 | 不做任何仿真推进 |
| `attr_query.rs`（crate 私有，T-127A） | 协议层 `attributes` 查询契约的唯一实现：形态/全量字符串预检复用 `proto_util::string_list`、eager/lazy 白名单策略、未知属性消息 `未知{实体}参数请求: {attr}` | 不含族内属性投影与错误前缀；不是对外 `pub` 模块 |
| `geom.rs` | 无状态几何：反解、边界垂距、前推点、段方向角 `segment_longitudinal_radian`（`angle` 属性与轨迹/BSM 共用唯一实现）、`java_float` 浮点文本 | 不读仿真状态、不掷骰、不写任何字段、**不做 List/嵌套结构文本**（那在 `proto_util.rs` / `java_number.rs`） |
| `sim.rs` | 单步物理推进、M1 新增状态字段、M2 相位时钟推进与信号门控；持有并编排子模块实例（`sim::demand` / `sim::vsl` / `sim::lane_change` / `sim::protocol` / `sim::observer` / `sim::lane_index` / `sim::routing` / `sim::zipper` / `sim::follow` / `sim::chain` / `sim::motion`；测试在 `sim::tests`）；**不再持有换道/前视常量**（9 个 `LC_*` 归 `sim/lane_change.rs`、`SEEN_DISTANCE` 归 `sim/follow.rs`，批次 128 / T-128C）；入口占位判据 `entry_clear` 与初速判据 `safe_init_speed` 归 `sim/demand.rs`（批次 128 / T-128D） | 不做 socket I/O、不解析 XML、不拼协议响应串 |
| `sim/demand.rs`（`sim` 的子模块，TD-161 / 批次 110，批次 128 / T-128D） | **需求/投放子系统的唯一实现**：`PlannedVehicle` / `DemandSource`（含独立随机源）、λ 口径 `demand_lambda`、由 `carInput` 造需求源 `build_demand`、车型抽样 `pick_vehicle_type`、整秒投放 `rebuild_demands` / `activate_vehicles(_stacked)` / `try_spawn(_planned)` / `commit_natural_spawn`、入口占位判据 `entry_clear` 与初速判据 `safe_init_speed`（批次 128 / T-128D 自 `sim.rs` 归位，`pub(super)`）；两条投放路径共用流水线两段私有 helper：`pick_spawn_lane`（可用车道扫描 + 选道）与 `spawn_on_lane`（车型参数 → 初速 → 落地），seed 派生与 id 生成仍各自显式提供 | 不碰跟驰/换道/VSL；**不改 RNG 消费次序**（抽样与换道共用 `Simulator.rng`，次序即行为契约）；**不统一两条路径的 seed 派生 / id 形态**（有意不同） |
| `sim/vsl.rs`（`sim` 的子模块，TD-162 / 批次 110） | **RSU / VSL / BSM 三个互锁子系统的唯一实现**：`VslControl`（12 字段：目标限速/广播记账 4 项、BSM 缓冲与游标 3 项、VSL 区几何 2 项、车型共享限速表 2 项、latch 1 项）与 14 个方法（`build_vsl_zone` / `lane_speed_cap` / `in_vsl_zone` / `update_vsl_switch` / `emit_bsms` / `trim_bsms` / `set_rsu_speed_limit` / `has_vsl_zone` / `rsu_status` / `type_max_speed` / `set_type_max_speed` / `bsms_after` / `last_bsm_sequence` / `first_available_bsm_sequence`）+ `Default`；公开返回类型 `RsuStatus` | 不碰传输 I/O；字段是 `pub(super)` ⇒ 协议层只能走方法与 `pub(crate)` 访问器，**不得直接改字段** |
| `sim/lane_change.rs`（`sim` 的子模块，TD-186 / 批次 120 / T-125B，批次 128 / T-128C） | **LC2013 换道的唯一实现**：9 个 `LC_*` 常量（`LC_CHANGE_LEFT_THRESHOLD` / `LC_CHANGE_RIGHT_THRESHOLD` / `LC_SAFE_DISTANCE` / `LC_TRAVEL_START_CHANGE` / `LC_SOLID_LOOKAHEAD` / `LC_LATERAL_COEFF` / `LC_POLITENESS` / `LC_FACTOR_DRIVING_STYLE` / `LC_PROB_FLOOR`，批次 128 / T-128C 自 `sim.rs` 归位，`pub(super)`）、换道决策纯函数、四步决策链、安全/概率闸门、横向换道推进；S1–S4 换道单测在模块内；顶层显式 import 清单（T-128C 去掉 `use super::*`） | 不碰跟驰/需求/合流；跨模块查询走 `lane_index` |
| `sim/protocol.rs`（`sim` 的子模块，TD-187 / T-125F） | **协议族与内核之间的字段访问 seam**：`protocol_*` 读/写访问器；源扫描不变量测试守护 8 个协议族生产段「零直接字段访问」，字段集合从 `src/sim.rs` 的 `pub struct Simulator` 源码派生（T-127B） | 不含协议命令语义（解析/装配在 `*_api.rs`）；不改本步行为 |
| `sim/observer.rs`（`sim` 的子模块，TD-189 / T-123A） | 步观察者快照 seam：`x_y` / 方向角 / 字典序排序的唯一入口，供 `ResultRecorder` / `traj_diag` / `stat_edge_time_series` / `emit_bsms` 共用 | 不写仿真状态 |
| `sim/lane_index.rs`（`sim` 的子模块，批次 125 / T-125C，批次 126 / T-126A） | **车道占用索引与前车查询**：`LaneIndex`、`build_lane_index(_with_ids)`、`leader_of` / `leader_in_lane` / `leader_vehicle_in_lane` / `lookahead_leader` / `conn_progress` / `conn_tail_progress` / `conn_leader` | 不做推进、不掷骰、不改车辆 |
| `sim/routing.rs`（`sim` 的子模块，批次 125 / T-125E，批次 126 / T-126B） | **路径计划与下一跳选择**：`route_for` / `route_between` / `plan_route` / `refresh_route` / `next_hop` / `next_conn` / `lane_reaches` / `hop_admissible`（下一跳可达性） | 不拥有合流门控（那是 `sim/zipper.rs`） |
| `sim/zipper.rs`（`sim` 的子模块，批次 125 / T-125E，批次 126 / T-126B/C） | **合流表、合流准入与合流控速**：`MergeControl`（私有字段的 `merges` + `conn_index` 宿主，仅 `new(&net)` 构造 + `merges()`/`conn_index_get()`/`conn_index_len()` 只读访问）/ `MergePoint` / `build_merge_points` / `build_conn_index` / `zipper_conn_admitted` / `connector_of_conn` / `zipper_constraints` / `cap_zip` / `conn_hold_hit`（速度链 ④ ⑧ 两站） | 不拥有路径与下一跳（那是 `sim/routing.rs`） |
| `sim/follow.rs`（`sim` 的子模块，批次 125 / T-125G，批次 126 / T-126D，批次 128 / T-128C） | **Krauss 跟驰原语的公式层**（9 个**自由函数**：安全停车速度 / `brake_gap` / 紧急减速 / 安全跟随速度 / 跟随速度三入口 / `max_speed_copy` / 自由流速度；`dt` 与间距余量均为显式形参，`follow_speed_at` 收 `min_gap_extra`、`follow_speed_for` 收 `min_gap_extra`/`entry_zone`/`entry_gap_extra`）+ 前视距离常量 `SEEN_DISTANCE`（批次 128 / T-128C 自 `sim.rs` 归位，`pub(super)`；`free_speed_at` 与 `sim/demand.rs::entry_clear` 共用）；顶层显式 import 清单（T-128C 去掉 `use super::*`） | 不做推进循环、不碰换道/合流/路由；**不依赖 `Simulator` 或 `SimConfig`**（只读 `VehicleParams`） |
| `sim/chain.rs`（`sim` 的子模块，批次 128 / T-128A） | **单车速度链的唯一实现**：⓪–⑧ 九站固定次序（站方法 `speed_base` / `cap_lookahead` / `cap_lc_target` / `cap_lc_yield` / `cap_signal_stop` / `cap_conn_admission`；④ 合流与 ⑧ 驻留留 `sim/zipper.rs`、⑤ 让行减速留 `sim/lane_change.rs`）与逐车入口 `evaluate_speed_chain`（三类早退 / hold cap / `own_leader` / 取 min / 速度链诊断记账 / `next_speed[idx]` 写回） | 不做位移与运动转移（那是 `sim/motion.rs`）、不做 `ids` 遍历与建表（留在 `sim.rs::update_vehicles` 的编排段）、不算跟驰公式（`sim/follow.rs`）；不新增开关 |
| `sim/motion.rs`（`sim` 的子模块，批次 128 / T-128B） | **运动转移的唯一实现**：位移循环 `apply_motion`（路段相位内推 / 跨节点进连接器 / 连接器相位推进与落地 / 一步走完连接器 / 驶出移除；4 个采集点钩子、`route_map` 计划闸门、`Connection` 型 `reset_hop` 清增益）、采集点采样 `sample_capture_points`（4 支唯一调用形状）、进出边记账 `stat_enter_edge` / `stat_leave_edge` | 不算速度（`sim/chain.rs`）、不做编排与 `veh_stats` 第 4b 段（留在 `sim.rs::update_vehicles`）、不算跟驰公式（`sim/follow.rs`）；不新增开关 |
| `sim/tests.rs`（`sim::tests` 的文本片段，批次 125 / T-125A） | 内核测试套件（173 条测试）；由 `sim.rs` 的 `mod tests { include!("sim/tests.rs"); }` 原样嵌入 | 不是独立模块；不得单独 `mod` 挂载（缩进即行为） |
| `halt.rs`（crate 内私有，TD-163 / 批次 110） | **停驶判定的唯一实现**：`const HALT_SPEED: f32 = 0.1` + `pub(crate) fn is_halted(speed_ms: f64) -> bool`（内部完成 f32 收窄，保持原版 `getSpeed().floatValue() < 0.1` 口径） | 不做协议 I/O、**不含空值语义**（路段无车 `-1` / 排队 `0.0` / 时间序列 `0.0` 各调用点自持）；**否定形式调用点须自行复核 `NaN` 极性**（模块文档「例外」节） |
| `signal.rs` | 相位构型建表（`phases` / `phase_time` / `phase_light` / `now_light`）、相位环重走与时钟平移、整秒 `phase_change`、`light_of` 连接器灯色查询 | 不做 socket I/O、不推进车辆、不改 `Network` |
| `signal_api.rs` | M2 信号族 7 条命令的参数解析与响应串、`dispatch` 唯一入口 | 不改仿真语义（只调 `IntersectionTable` 公有方法与 `Simulator` 公有方法） |
| `vehicle_api.rs` | M1 23 条命令的参数解析与响应串、22 属性装配、`dispatch` 唯一入口；协议文本格式化经 `proto_util` / `java_number`（不再本模块自持） | 不改仿真语义（只调 `Simulator` 公有方法与 `geom` 纯函数/段方向） |
| `server.rs` | socket 传输层：accept loop、读时限/行上限、非法 UTF-8/空行处理、响应写帧、`serve` 与 `resolve_result_dir` | 不含命令语义、命令族表与命令匹配臂（协议层在 `protocol.rs` / `legacy_api.rs`） |
| `server_state.rs` | 服务端共享状态唯一持有者：`ServerState`（仿真内核锁 + 结果记账观察者 + 构造期落盘目录）与 `SharedState` 别名 | 不做协议 I/O、不解析请求、不拼响应串 |
| `protocol.rs` | 协议分派层：`Family`（10 族）、`COMMAND_FAMILY_TABLE`（68 条全量登记）、`dispatch`（JSON 解析 → 查表 → 族入口 → 兜底串） | 不含传输 I/O、不含各命令语义实现、不持有仿真状态 |
| `legacy_api.rs` | legacy 族 11 条命令（回合/时钟/RSU/车辆快照）的参数解析、状态操作与响应串；`setRsuSpeedLimit` 校验、`getRsuReceivedBsms` 属性/游标/truncated、legacy 车辆属性装配 | 不做传输 I/O；只调 `Simulator` 公有方法与 `vehicle_api::vehicle_attrs` |
| `lane_state.rs` | M3 车道动态覆盖层的**唯一存储**（`LaneOverlay`）与三个惰性访问器：`speed_limit` / `is_open` / `is_banned`；`reset()` 清空 | 不做协议 I/O、不拼响应串、不改 `Network`（旁挂）、不复制 XML 默认值 |
| `road_api.rs` | M3 路段族 4 条命令的参数解析与响应串、9 属性白名单、`dispatch`（族入口，表内 4 条） | 不改仿真语义（只调 `Simulator` 公有读方法与 `round4_f32`）；**不转发到 `lane_api`** |
| `lane_api.rs` | M3 车道族 6 条命令（3 读 + 3 写）的参数解析与响应串、7 属性白名单、3 条写入 → `LaneOverlay`、`dispatch`（族入口，表内 6 条） | 不改仿真语义（只调 `Simulator` 公有方法与 `LaneOverlay` 写方法） |
| `detector.rs` | 采集点表的**唯一存储**（`DetectorTable`：按 `(edge,lane)` 分桶 + 逐点按秒样本）与写入语义：`rebuild` / `sample`（半开区间、多命中）；读访问器 `id_list` / `point` / `is_empty` | 不做协议 I/O、不拼响应串、不做窗口聚合（窗口在协议层） |
| `java_number.rs` | **Java 数值语义的唯一入口**（TD-53；收敛前这套语义在协议层散成 **6 份副本**）：`round_float`（`Utils.roundFloat`：**f32 算术** + `int` 饱和 `±2^31`）/ `round_double`（`Utils.roundDouble`：**f64 算术** + `long` 饱和 `±2^63`）/ `float_text`（`Float.toString` 文本）；`NaN` / `Infinity` 文本的唯一实现是 `pub(crate) special_text` | 不做参数解析、不读仿真状态、**不复刻 `Double.toString` 的常规量级形态**（那仍在 `proto_util::java_double_text`，两条差异见 `wiki/socket-api.md` §2.12 与已知差异 #47）；三套语义**不得互相替代**（`1e9` 上 `round_float` 给 `214748.36`、`round_double` 给 `1000000000.0`） |
| `proto_util.rs` | 协议层共享的 Java 文本与参数解析 **9 个公开函数（无再导出）**：`java_list` / `java_string_list` / `fail_with` / `REQUEST` / `int_param` / `finite_f32_param` / `string_list` / `int_list` / `java_int_value` / `java_double_text`（其中 `REQUEST` 是 `pub const`，不参与函数计数）；`round_float` / `round_double` / `float_text` 的唯一定义在 `java_number.rs`，T-127E 起调用方直接引用、本模块不再保留再导出 | 不含任何命令语义；**只剩 `int_list` 有私副本**：`lane_api` / `road_api` / `signal_api` / `vehicle_api` 各 1 份（`git grep -c 'fn int_list' -- src` = 5 处定义 = 1 公共 + 4 私有），TD-104 按「三组语义」判**有意不合并** ⇒ 不是 TD-51 遗留；⚠ `round_float` ≠ `round_double` 且 `float_text` ≠ `java_double_text`（后者在 `\|v\| < 1e-4` / `>= 1e16` 出指数形态，见 `wiki/socket-api.md` §2.12 与已知差异 #47） |
| `detector_api.rs` | M4 检测器族 4 条命令的参数解析与响应串、4 属性白名单、`interval` 窗口聚合、`dispatch`（族入口，表内 4 条） | 不改仿真语义（只调 `DetectorTable` 读访问器与 `proto_util` 纯函数） |
| `obstacle.rs` | M5 障碍物状态的**唯一存储**（`ObstacleTable`：追加式列表 + 按 id 取值的视图）与落石形状生成（确定性 LCG，`1+n` 次抽样）；`push_rock` / `len` / `view` / `iter`（`clear` 已随 T-125D 删） | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**（`Simulator` 持它，反向不成立）；不在读侧重新生成形状 |
| `obstacle_api.rs` | M5 障碍物族 2 条命令（1 写 + 1 读）的参数解析与响应串、3 属性白名单、`dispatch`（族入口，表内 2 条）；入口 `f32` 窄化、三属性回读 `round_double` | 不改仿真语义（只调 `Simulator::place_rock` 与 `ObstacleTable` 读访问器）；**不建模车辆受阻**（`wiki/socket-api.md` §2.10 末） |
| `people.rs` | 行人状态的**唯一存储**（`PeopleTable`：顺序 id 列表 + 三队列）与落地语义：写侧 `push_add` / `push_move` / `push_remove` / `process_pending`，读侧 `has_id` / `len` / `ids` / `get` / `pending_counts`（`clear` 已随 T-125D 删；复位走 `Simulator::reset()` 整对象重建） | 不做协议 I/O、不拼响应串、**不依赖内核任何类型**；**不推进行人**（外部行人只由命令改位置） |
| `people_api.rs` | M6 行人族 5 条命令（3 写 + 2 读）的参数解析与响应串、四属性白名单、`dispatch`（族入口，表内 5 条）；`peopleId` 只收 JSON 字符串 + 早失败；入口 `f32` 窄化、四属性回读 `round_double` | 不改仿真语义（只调 `Simulator::people`（`PeopleTable`）的写/读方法与 `proto_util` 纯函数；内核**没有** `Simulator::place_person`，入队全在 `people_api` 私有 `place_person`）；**不做 vehicle 让行**（`wiki/socket-api.md` §2.11） |
| `nmv_api.rs` | M6 非机动车族 5 条命令的**参数校验顺序**（零状态）+ `dispatch`（族入口，表内 5 条）：全部通过后一律 `请求失败：非机动车运行管理器尚未绑定` | 不实现 runtime / 状态机 / 几何 / 属性白名单；**不物化成功串**（原版不可达，无消费者的 `const` 会破 `^warning:` 门） |
| `result.rs` | T-801 结果记账的**唯一存储**（`ResultRecorder`：`BTreeMap<车辆编号, 有序采样>` + 队列表）与两份 CSV 文本：`push_trajectory` / `push_queue_row` / `record_step` / `clear` / 两个 `*_csv_text`；口径细节见 `wiki/socket-api.md` §2.12 | 不做协议 I/O、**不写仿真器任何字段**（只借只读引用）、不参与任何排序键 / 随机源；不落盘（那是 `result_api`） |
| `queue_stat.rs` | **队列聚合口径的唯一实现**（TD-91，从 `result.rs` 切走的一种变化原因）：哪些车参与（在路段相位 `on_road_phase()` + `speed < 0.1`）、车道范围（`node_id != 0`）、长度用**几何折线长** − 车里程、`floor()` 且起点 `0.0`；唯一公开入口 `record_queue` | **不碰任何文本拼装**（队列 CSV 的列序 / `CRLF` / 数值文本与轨迹 CSV 是**同一种**变化原因 ⇒ 留 `result.rs`）；不写 `Simulator` 任何字段（只读）；不排序行（最终序在 `queue_csv_text`） |
| `result_api.rs` | T-801 结果族 1 条命令（`showSimulationResult`）：表头 + 行文本 → 两份文件（命名让位 / 各自独立容错 / 写失败仍回成功串）；`dispatch` 是族入口 | 不聚合（只问 `ResultRecorder` 要文本）；**不读客户端参数**（落盘根是构造期注入的 `C:\simfiles\`） |
| `main.rs` | CLI 参数解析、起服务或跑诊断 | 不含业务逻辑 |

依赖方向单向：`main → server → protocol → {legacy_api, result_api, vehicle_api, signal_api, road_api, lane_api, detector_api, obstacle_api, people_api, nmv_api} → {geom, signal, lane_state, detector, obstacle, people, proto_util} → network`，其中 `server` / `protocol` / `legacy_api` 共享 `server_state::ServerState`；
`result`（记账容器）**在 `server` 与 `sim` 之间**：它依赖 `sim`（只读 `&Simulator`）与 `geom` / `proto_util`，
`result_api` 依赖 `result`，二者都不反过来被 `sim` 依赖（同「协议层调内核」方向）。
`obstacle.rs` / `detector.rs` / `people.rs` 同层：**内核（`sim`）依赖它们、它们不依赖内核**（`rock_polygon` 只收 `&mut u64` 种子，
LCG 本身是 `sim::lcg` 的 `pub(crate)` 单份实现）⇒ 无环；`obstacle_api` / `people_api` 才是反向依赖 `sim` 的那一层。
`network.rs` 与 `geom.rs` **不依赖任何上层模块**（`geom` 只依赖 `network` 的类型）；
`vehicle_api` / `road_api` / `lane_api` / `detector_api` / `obstacle_api` / `people_api` / `result` 不反被 `sim` 依赖（方向永远是"协议层调内核"）；
`nmv_api` **不读仿真状态**（终态串与参数无关，只走 `proto_util::fail_with`），故不属"协议层调内核"那一条也不构成例外；
`legacy_api` 依赖 `vehicle_api`（`vehicle_attrs` 唯一实现），`vehicle_api` 不反向依赖它；
`road_api` 与 `lane_api` **互不依赖**（同级的两个族入口，分别由 `Family::Road` / `Family::Lane` 分派，见 `CONSENSUS.md` §10 的订正）；
`proto_util` 被各 `*_api` 协议族与 `result` 消费（TD-51 第一 + 第二阶段 + T-801-02 升格；`vehicle_api` / `signal_api` / `road_api` / `lane_api` 亦在其列），**目前不依赖任何模块**。
