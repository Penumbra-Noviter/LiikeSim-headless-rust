# 已实现的 socket 接口（`CODE_WIKI.md` §2 原文）

> 2026-12-10 自 `CODE_WIKI.md` §2 分卷而来，**正文逐字保留、小节编号 §2.1–§2.12 不变**。
> 代码与文档里的「`CODE_WIKI.md` §2.N」引用：§2 索引在 `CODE_WIKI.md`，明细在本文件。

## 2. 已实现的 socket 接口

**共 68 条 = 13 条既有 + 23 条 M1 车辆实体族 + 7 条 M2 信号族 + 8 条 M3 路段/车道族 + 4 条 M4 检测器族 + 2 条 M5 障碍物族 + 10 条 M6 行人/非机动车族 + 1 条 T-801 结果族**
（算式：`13 + 23 + 7 + 8 + 4 + 2 + 10 + 1 = 68`）
（M1 于 2026-11-27 交付、M2 于 2026-11-30、M3 于 2026-12-02、M4 于 2026-12-03、M5 于 2026-12-04、M6 于 2026-12-05、
**T-801 结果族于 2026-12-05 交付**，批次总结均见 `DEV_LOG.md`）⇒ socket 功能边界 **68/68 全实现，无未实现命令**。
**命令族口径**（`src/protocol.rs` 的 `Family` 枚举 + 10 个族模块各自的 `COMMANDS` 命令表，
T-128H 起族路由由族表派生、无手写路由表）：**族表合计 68 条 / 10 族**
（车辆 23 / 信号 7 / 路段 4 / 车道 6 / 检测器 4 / 障碍物 2 / 行人 5 / 非机动车 5 / 结果 **1** / legacy **11**）
= **68**（`57 + 11 = 68`）；表级不变量（总 68 / 每族条数 / 全局无重名）由表级断言锁定（T-128H），
行为侧由 `server.rs` 的端到端分派断言与 `tools/proto_smoke.py` 独立守卫。
权威算术行在 `TO-TICKETS.md` 批次 18 的〈数量闭合〉；该文件 L38-43 是 **M4 收尾时点快照** 55/13，已就地标注。

> **M3 的算术（`43 + 8 = 51`，不是 53）**：M3 从路线图的 31 条里取 **8** 条新增
> （`getMultipleEdgesInfo` / `getAllEdgesInfo` / `getLaneIdList` / `getSingleLaneInfo` /
> `getAllLanesInfo` / `setLaneSpeedLimit` / `setLaneOpen` / `setLaneVehicleTypeRestriction`）。
> 另 **2 条是口径校正**（`getEdgeIdList` / `getSingleEdgeInfo`）——它们**本来就在既有 13 条里**，
> 校正不增条数，**不能额外 +2**。权威算式见 `TO-TICKETS.md`〈数量闭合〉。
> 历史注记：`spec.md` AC-B9 与 T-308 票面初版都曾写成 **53**，是算术错，2026-12-02 已订正。
协议为 TCP **单行 JSON**：`{"clientRequestFunction": ..., "clientRequestParameter": {...}}\n`。

### 2.1 既有 13 条（11 条 legacy 在 `src/legacy_api.rs`，`getSimulationSpeed` 等回合/时钟/RSU/车辆快照）

`start`、`simulationStep`、`simulationRestart`、`getSimulationTime`、`getSimulationSpeed`、
`setRsuSpeedLimit`、`getRsuReceivedBsms`、`getAllVehiclesInfo`、`getSingleVehicleInfo`、
`getVehicleCount`、`getVehicleIdList`、`getEdgeIdList`、`getSingleEdgeInfo`

> **`getRsuReceivedBsms` 的 BSM 属性集与错误面（批次 90 / TD-151，源码 `ReceivedBsmRecord.java:14,41-56` +
> `RSUAppLayer.java:67-102` + `CommunicationInterface.java:31-37`）**：11 项属性（`sequence` / `vehicleId` /
> `generationTimeSeconds` / `receiveTimeSeconds` / `x` / `y` / `vxMs` / `vyMs` / `speedMs` / `headingRad` /
> `accelerationMs2`）；`attributes` 非列表 ⇒ `attributes不是列表类型`、未知键 ⇒ `未知BSM属性：{a}`；
> `rsuId` 未知/停用 ⇒ `RSU does not exist or is inactive: {id}`；`afterSequence` 越界（> 已发出最后一条）⇒
> `Invalid BSM cursor; reset afterSequence to 0 for a new simulation`；`firstAvailableSequence` = 缓存头、
> `truncated` = `afterSequence < firstSequence − 1`。`vxMs/vyMs/headingRad` 由**链速 × 车道纵向角**派生
> （原版是帧间位移差分）、`speedMs` = 链速 ⇒ 已知差异 `PROJECT_REFERENCE.md` §4 **#65**。
>
> **`setRsuSpeedLimit` 的校验与广播记账（批次 91 / TD-152，源码 `ClientRequest.java:298-321` +
> `CommunicationInterface.java:27-37` + `RSUAppLayer.java:104-112,122-131`）**：成功串
> `设置RSU目标限速成功`；失败串 `设置RSU目标限速失败：{原因}`，原因三条——
> `RSU does not exist or is inactive: {id}` / `speedLimitKmh must be finite and non-negative` /
> `RSU has no VSL control zone: {id}`。**提交只记目标**，`hasBroadcast`/`lastBroadcastTimeSeconds`
> 在 1 s 广播相位推进（训练侧自检因此有真实观测意义）；**`speedLimitKmh = 0` 是合法目标**。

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
`dispatch` 返回 `None` = 不认领，交回 `protocol.rs` 的兜底（最终落 `请求失败：未实现 <func>`）。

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
`route_map` + `route` 纯函数推出——见 `wiki/debugging.md` §10。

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
- 四舍五入走 `java_number::round_float`（f32 乘 → f64 加 0.5 → f32 除，见 §3 第 17 条）。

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
   （与 M4 C4「常量 `12345.0` 变异全绿」同类；判别对由 `java_number::tests::round_double_is_not_round_float` 钉住。）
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
| NMV 的 3 条成功串 | 必须先绑定 runtime（原版唯一绑定点是 GUI 输入表，当前架构无该通道）⇒ 当前永不可达；不物化 `const`（会破 `^warning:` 门）；2026-12-19 起 GUI 不再排除，接入 GUI 输入表后需补齐成功串 |
| 行人 social-force 推进 / 车辆让行顾问 / `externalControlled` 标志 | 见 `PROJECT_REFERENCE.md` §4 #35 / #38；前者会让默认路径出现原版没有的分叉，后两者在原版本路网无消费者 |

**本族零新增开关**（仍 25 个 `LS_*`）：能力面由命令调用触发，不调用即零行为 ——
默认路径（`traj_diag`）从不调行人/NMV 命令 ⇒ 三个 pending 队列恒空、`process_pending()` 是空表上的
空操作 ⇒ **轨迹逐字节不变**（G1 背书）。机制级论证见 `CONSENSUS.md` §4。

### 2.12 T-801 新增 1 条（`src/result_api.rs::dispatch`，**第 9 族「结果族」：表内 1 条**）

> 结果族只含 **1** 条命令，是协议面**最后闭合**的一条（`68 = 11 legacy + 57 实体/结果族表内`）。与 M1–M6 的实体族不同，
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
2. **长度用车道几何折线长**（`geom::lane_polyline_len`），**不是** XML `length` 属性 —— 见 `wiki/data-formats.md` §8.5。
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

