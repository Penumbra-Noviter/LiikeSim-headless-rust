# 环境变量开关全表（`CODE_WIKI.md` §6 分卷）

> 自 `CODE_WIKI.md` §6 分卷（2026-12-18，按文档单体体量阈值分卷）；编号 §6.1–§6.4 不变，索引与 `env_switch_count` 机械标记仍在 `CODE_WIKI.md` §6。

## 6. 环境变量开关全表

全部为环境变量（不是 CLI 参数），`=1` 或数值。**默认值即当前标定构建**。

> **本节（`LS_*`）的布尔开关按取值判定，四态语义固定**（`src/sim/config.rs` 的 `env_flag` /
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
| `LS_MANDATORY_SLOW=1` | **开启**强制换道礼让减速（`adjustSpeed` 复刻）。**默认关**（批次 75 翻转）。原版 `LC2013ModelImpl.adjustSpeed`（`<RS>\decompiled\…\lcmodels\Impl\LC2013ModelImpl.java:803`）在 823 个反编译 `.java` 里**只有定义、零调用点** ⇒ 死代码；旧默认开属于自造机制（`PROJECT_REFERENCE.md` §4 #4 / ADR-10）。`=1` 可逐项复现旧行为（ramp 8.041 / merge 10.502 / stop 427）。开关旧名 ~~`LS_NO_MANDATORY_SLOW`~~ 已随默认值翻转而改名，`LS_*` 计数不变 |
| `LS_MAND_SLOW_DIST=<m>` | 上述减速的触发距离（默认 `1e9` = 等效全路段；只在 `LS_MANDATORY_SLOW=1` 下有意义） |

### 6.2 源码字面口径（保持默认即当前行为，`=0`/开关可切到别处）

| 开关 | 作用 |
|---|---|
| `LS_ZIP_GAP=<m>` | zipper 合流额外间距（默认 5.0 = 源码字面） |
| `LS_ZIP_ZONE=<m>` | zipper 作用区半径，**以合流点（连接器末端）为原点**（默认 30）。⚠ **「源码字面」只对上游半边成立**：源码 `VehicleFollower:110-123` 的队列只收节点内车 + 进口尾车；「已落地下游 0–30 m」的收录是本实现的偏离（`PROJECT_REFERENCE.md` §4 **#61**，批次 34 判负仅补记账） |
| `LS_CONN_GAP=<m>` | 连接器入口准入：同一连接器尾部车须已推进多少米才准下一辆驶入（默认 0 = 关；实测扫到 24 m 也几乎无影响，因为连接器从未饱和） |
| `LS_CONN_LEADER_SAME_CONN=<0\|1>` | **连接器相「同车道前车」只认同一条连接器的车**（默认关 = 现行为，开 = 源码字面，`src/sim/lane_index.rs::leader_vehicle_in_lane`）。源码依据：原版 `VehicleDto.findPredVehicle:192-223` 对 `isTransfer` 车先在 `intersectionVehicleNum` 里按 **`getNextConnection()` 等值**过滤再取 `transferPos` 最近者，找不到才回落到下游车道头车 ⇒ 3-2→4-2 与 3-3→4-2 两股车在节点内**互不可见**（跨 lane 只由 zipper 仲裁）。本实现的车道索引按 `(edge,lane)` 建、两条 3→4 连接器都落在 `(4,2)` ⇒ 默认会把另一股车当同车道前车（缺口只减半车长、不减 zip 5 m），跨 lane 冲突被**双重计数**。**实测判负**：默认档 `stop_events` 427→**474**（靠向原版 493）、`veh` 45.99→46.93，但 halting 0.131→**0.148**、ramp 8.243→**7.813**、merge 10.303→**9.910**、inject 0.602→**0.595**（仍是「速度 vs 密度」二选一前沿）；在源码字面成员集（`LS_ZIP_APPROACH=0`）下**零效果**（stop 52→56、3 车组占比 41.1%→39.4%、`J0` 位置 25.96 m 不变）⇒ 保留作对照，默认关 |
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
| `LS_DEMAND_STACK=1` | **需求侧改成原版「对象栈」模型**（**默认关 = 现行为**；`src/sim/demand.rs` 的 `PlannedVehicle` / `DemandSource::stacks` / `activate_vehicles_stacked`）。开时：建栈时固定 id + 车型 + 计划秒（`VehicleBuilder.java:26-48`）、每秒清单 `Vec::pop()` = **LIFO**（`VehicleManagement.java:65-70`，后建者先入网）、入口受阻的车**带身份**顺延到下一秒清单尾部 = **栈顶**（`:248-253`，id/车型/计划秒保留；`deferred` 变真队列）；id 形态变为 `{路段}_{计划秒}_{桶内序号 1..N}`（原版 `TrafficUtils.generateVehicleId:19-26`，序号每桶复位）。**车数抽样只走一遍**（车型用独立派生流 `DEMAND_STACK_TYPE_SEED_XOR`）⇒ 开关不改每秒需求车数，归因可分离。**实测未入默认（批次 83）**：7 项仍 **6/7**（halting 0.107→0.110、stop 400→412、ramp 9.646→9.719、merge 11.311→11.354、LC 2135→2138、inject 0.644→0.646、`veh` 44.73→**44.618** 更差 0.11）；轨迹侧 id 语义与「计划-实际延迟」分布与原版同形（d==0 **28.3%** vs 原版 31.3%、d≥1 **71.7%** vs 68.7%，桶内序号连续 0 违例、单桶最大 7 辆与原版一致）⇒ 保真对齐成立但**零验收收益**，默认关、保留作对照（同 `LS_LC_LANE_WIDTH` 等处置）。详见 `DEV_LOG.md`〈批次 83〉、`TECH_DEBT.md` 复核关闭表 TD-145、`PROJECT_REFERENCE.md` §4 **#56** |
| `LS_DEMAND_LAMBDA_2DP=1` | **需求强度 λ 按源码口径取 2 位小数**（**默认关 = 现行为**）：原版 `Init.java:341-342` 调 `CommonUtils.divideTwoDecimal`（`<RS>\decompiled\…\util\CommonUtils.java:23-26` = **float 除法 + `DecimalFormat("0.00")`**，HALF_EVEN）⇒ 本路网 6 个 `carInput` 的 λ = 0.49 / 0.92 / 0.48 / 0.17 / 0.28 / 0.16（精确 0.48613 / 0.91616 / 0.48079 / 0.16648 / 0.27762 / 0.16465）⇒ 期望需求 **+0.4%**（3700 s 内 +12 辆实测）。实现 `src/sim/demand.rs::demand_lambda`。**实测未入默认（批次 84）**：7 项仍 **6/7**（halting 0.107→0.106、stop 400→397、ramp 9.646→**9.482**、merge 11.311→11.341、LC 2135→**2120**（余量 22→**7**）、inject 0.644→0.646、`veh` 44.73→**44.889** 仍 ✗）⇒ 保真正确但**换薄了 LC/ramp 余量、`veh` 仍差 0.81**，按「不为凑单一指标牺牲其它护栏」留默认关作对照（已知差异 `PROJECT_REFERENCE.md` §4 **#57**）。详见 `DEV_LOG.md`〈批次 84〉 |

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

