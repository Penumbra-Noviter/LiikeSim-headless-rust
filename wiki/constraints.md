# CODE_WIKI 分卷 —— §3 关键实现约束（踩过的坑）

> 自 `CODE_WIKI.md` §3 分卷（2026-12-18 `/retro` #5/#6；`CODE_WIKI.md` 超 100 KB 硬顶）。原节逐字搬移，
> 条目编号（1–20）与标题不变；`CODE_WIKI.md` §3 只留指针。原 `CODE_WIKI.md §3 第 N 条` 引用改指本文件同号条目。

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
    `MergeControl::conn_index: HashMap<(from_edge, from_lane, to_edge, to_lane), usize>`（`sim/zipper.rs`，
    批次 126 / T-126C 起与 `merges` 一起收在 `Simulator::merge_control` 子结构里；两字段私有，只经
    `merges()` / `conn_index_get(&key)` / `conn_index_len()` 只读访问）在构造时由
    `build_conn_index(&net)` 建好（`reset()` **不重建**——它只由 `net` 推导，`reset` 不改 `net`），
    `connector_of_conn` 组四元组键 → `self.merge_control.conn_index_get(&key)` 得下标 →
    `self.net.connectors.get(下标)` 取本体。
    重复四元组的 winner 由 **first-wins** 语义决定（与旧线性扫描 `.find` 的首个命中同义，
    由 `conn_index_matches_linear_scan_on_real_network` 与 `conn_index_first_wins_on_duplicate_quadruple`
    两条测试锁定）。注意 `net.connectors.iter()` 在 `sim/routing.rs`（`next_conn` 的
    下一跳候选选择）与 `sim/zipper.rs`（`build_conn_index` 建索引自身）及拓扑遍历中仍有
    **合法**用途，约束只针对「由 `Conn` 反查本体」这一种（批次 125 / T-125E 起这两个
    消费点已不在 `sim.rs`）。
14. **车道动态覆盖层的唯一入口是 `LaneOverlay`（`src/lane_state.rs`），默认值不复制**（T-302/T-305）。
    三条写入（`setLaneSpeedLimit` / `setLaneOpen` / `setLaneVehicleTypeRestriction`）全部落在
    `Simulator::lanes: LaneOverlay`，**旁挂**而非就地改 `Network`：
    `LaneState` 的三个字段都是 `Option`（`speed_limit` / `open` / `banned_types`，`None` = 用 XML 默认），
    读侧三个访问器惰性求值（有覆盖用覆盖、否则回 `Network` 现值）⇒ **不存第二份默认值**。
    `Simulator::reset()` 必须清空覆盖层（原版 `simulationRestart` → `clear()` → `initSprite()`
    从 XML 模型重建 `Lane` ⇒ 三条写入全部丢失，`CONSENSUS.md` §3.7）。
    空表有 `is_empty()` 快路径 ⇒ 默认路径开销可忽略，G1 逐字节不变由此背书。
15. **车道可用性判定收敛为三个组合谓词，不是单一 `lane_usable`**（T-306，`lane_open` / `change_target_admissible` 在 `src/sim.rs`、`hop_admissible` 在 `src/sim/routing.rs`（批次 126 / T-126B））。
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
    另：`reset()` 必须**同时**清表与三队列，否则重启后残留行人会在下一回合凭空出现
    （实现是 `*self = Self::new_with_config(...)` 整对象重建；T-125D 起 `clear()` 已删，
    契约由 `reset()` 层的复位断言 + `pending_counts()` 的可观测性共同承担）。
20. **三个语义早退分支在速度约束链（⓪–⑧）**之前**，其中「启动保持期」对自然车默认生效**（TD-45 之后必须记住的一条）。
    `src/sim/chain.rs::evaluate_speed_chain`（原 `update_vehicles` 每车循环，批次 128 / T-128A 搬入）
    里共 **5 处** `return`：2 处**防御性跳过**（车已不在表 / 路网无此边，
    都是 `let … else { return }` 形态）+ **3 处语义早退分支**；那 3 处全在组装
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

