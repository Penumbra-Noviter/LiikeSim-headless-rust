# 已知差异明细（`PROJECT_REFERENCE.md` §4 的完整条目）

> 2026-12-10 自 `PROJECT_REFERENCE.md` §4 分卷而来，**条目正文逐字保留、编号 #1–#54 不变**；
> **批次 76 追加 #55**（换道横向完成阈值）；**批次 83 追加 #56**（自然投放车 id 语义）；
> **批次 84 追加 #57**（需求强度 λ 的精度）；**批次 86 追加 #58–#63**（全道不可行驶终止、VSL 区宽度、
> `rand` 乘子、合流队列下游收录、安全闸门减速取源、投放初速封顶）；**批次 89 追加 #64–#65**
> （需求/投放 6 处 latent、通信/统计 2 处口径差）。
> 索引（编号 + 标题）留在 `PROJECT_REFERENCE.md` §4；本文件是详情，按 `#N` 或关键词检索。
> 代码与文档里的「`PROJECT_REFERENCE.md` §4 #N」引用以 §4 索引表的编号为准。

按对保真度的影响排序：


> **2026-12-18 分卷（`/retro` #6）**：#1–#20 的全文已移至 `reference/known-differences-1-20.md`（编号不变）；本文件保留 #21–#65 全文。编号索引仍在 `PROJECT_REFERENCE.md` §4。

21. **`setPhaseDuration` 的相位环断裂不照抄挂死**（用户裁决 D2）。原版
    `ChangeTrafficLightsState:100-118` 的环重走**没有环保护**：`phases` 的 `next` 链断裂或自环
    ⇒ GUI 线程被拖死；`phaseTime.get(phaseId)` 因键是 `phaseNo` 而返回 null ⇒ NPE。原版靠
    GUI 线程超时/异常对话框兜住。本实现改为**有限步内返回错误串**：环超长（> `phases.len()+1` 步）
    或 `next` 指向缺失 ⇒ 返回
    `设置信号灯相位持续时间失败：相位配置错误：相位{id}的下一相位不存在`
    （**前缀逐字照抄，内层串自定义**），不入死循环、不 panic。
    **这是本批两处「明知原版如此、仍故意不照抄」之一的入默认决定**（另一处见 #22）。
    依据：`.scratch/m2-signals/CONSENSUS.md` §5.5 / §12-D2 / §4.5；
    实现与三构型对照见 `.scratch/m2-signals/evidence/T-208.md` §3；
    可失败性实测：删步数守卫后该测试**挂死 >45 s**（T-208 证据 E11）与 **>60 s 强制 kill**
    （`.scratch/m2-signals/orchestration.md`〈Wave B 第 2 票〉）。
    影响面：只在**相位配置本身非法**（`next` 断裂/自环/环未覆盖全表）时与 `setPhaseDuration` 分叉；
    本路网相位环完整 ⇒ 协议层不可触发（`m2_parity_diff.py` 把该 case 标 `untriggerable` 归「未覆盖」，
    单测则直接覆盖 `src/signal.rs` 的三构型）。

22. **缺必填键不断连接**（用户裁决 D3）。原版对缺 `trafficLightId` / `phaseId` / `state` /
    `duration` 或类型不可转的请求**抛 NPE 并直接关掉 socket 连接**（客户端整会话作废）。
    本实现一律返回 `请求失败：<键名>不是数字类型` / `请求失败：state不是字符串类型` 这类错误串，
    **不 panic、不断连接、不越界索引**；且该键名判定**优先于其它一切形态校验**
    （如 `getSingleTrafficLightInfo` 传 `{}` 先报 `请求失败：trafficLightId不是数字类型`，
    而非 `attributes不是列表类型`）。
    **这是本批两处「明知原版如此、仍故意不照抄」的另一处**（同 #21），理由同 #17/#18：
    复刻一个让客户端会话报废的崩溃没有收益，也没有客户端依赖它。
    **知识产权边界**：原版此处**无串可抄**（NPE 关连接），故本实现用的是 `server.rs` 既有的
    `请求失败：` 前缀风格——这是**自定契约**，不是原版行为，`m2_parity_diff.py` 的白名单
    `EXPECTED_DIFFS` 只放行这一个前缀（D3）。依据：`.scratch/m2-signals/CONSENSUS.md` §3.2 末 /
    §12-D3 / §16.1；实测见 `.scratch/m2-signals/evidence/T-211.md` §1.1 的 `err_conn_alive`
    （17 条负例之后 `getSimulationTime` 仍可答）。

23. **相位配置非法时的降级策略（不 panic）**。原版 `IntersectionDto` 在**加载期**对非法配置
    （相位环断裂、`next` 指向缺失相位、`state` 长度与灯位号不匹配、未知灯色字符、`offset != 0`）
    抛错或死循环；本实现**降级为空相位 / 跳过该灯位 + 记警告串**，`Simulator::new` **永不 panic**
    ——`Simulator::new` 的签名不可失败，加载期报错会把整个服务拖挂（一个坏路网 XML 就能拒绝服务），
    故降级是**签名强制的选择**而非偏好。
    降级原因只写入 `IntersectionTable::warnings()`。
    **注意**：`warnings()` 目前**无生产消费者**（只有 `#[cfg(test)]` 读它），
    故降级在**运行期无外部可观测提示**——这一点的取舍已在 `DEV_LOG.md` 记录为
    「保留为排障面」（删掉它，「某交叉口为什么没灯」就完全静默；接入日志输出后自然转正）。
    依据：`src/signal.rs::build_one` / `degrade`；测试
    `broken_phase_chain_degrades_without_panic`、`open_phase_ring_without_return_degrades_without_hang`、
    `phase_key_must_equal_phase_no`、`node_without_timings_has_empty_phases_and_no_lights`；
    spec 委派见 `.scratch/m2-signals/spec.md` §7 的 **#23** 行（原标「候选，T-213 判定是否登记」，
    本票裁定**登记**）。
    **已知后果（零时长相位卡死）**：XML 写 `phaseDuration="0"`（或非整数经 `attr_i32` 回落 0）时
    `phase_time[该相位] = 0`，而 `phase_change` 的判等是
    `phase_time[now_phase] == now_cycle_time`，且 `now_cycle_time` 在环回后归 **1**（不是 0）
    ⇒ 该判等**永不成立** ⇒ **该相位永久卡住**，且 `warnings()` 为**空**（这条降级路径不触发）。
    原版**同构**（Java 亦用 `==` 判等、`setNowCycleTime(1)` 同样归 1），属**忠实复刻的源码缺陷**；
    本批**不改**（改即偏离源码、且会动 T-203 已锁的时钟语义），已登记 `TECH_DEBT.md` 候选。

24. **`laneLength` 与 `Road.length` 同源同值**（M3 新增，**TD-38 后单一几何长口径**）。
   `getSingleLaneInfo` / `getAllLanesInfo` 的 `laneLength` 与动力学内部的 `Road.length`
   自 **TD-38（批次 25，2026-12-10）** 起取**同一个几何折线长** —— 对齐原版
   `Road.java:83-96`（逐段累加 `p1.distance(p2)`）与 `:104`（`this.length = totalLength`）。
   本路网 road 1：属性 `209.24` vs 几何 `209.232535`（差 0.0075，**已修差异**）。
   **历史**：M3 时协议侧按几何长、动力学侧按 XML `length` 属性（两套并存，为保 G1 冻结）；
   TD-38 一次性破 G1 修掉内部口径，此后不再存在两套长度。口径契约见 `wiki/data-formats.md` §8.5，
   原版背书 = 红灯停车点实测 `203.7325` = 几何长 − 2.5 − 3.0（差 3.5e-8）。

25. **`setLaneSpeedLimit` / `setLaneVehicleTypeRestriction` 的两处刻意拒绝（M3 T-305 裁决）**。
   ① **`NaN` 不入覆盖层**：原版 `Float.parseFloat("NaN")` 会**成功**并把 `NaN` 写进 `Lane.speed`；
   本实现拒绝并回 `设置车道限速失败：speedLimit不是数字类型`。理由：`serde_json` 本就把 `NaN`
   落成 `null`（无法用 JSON 数字表达），且 `NaN` 进覆盖层会让后续浮点比较恒假。
   ② **非整数限行元素拒绝**：原版 `allMatch(Number.class::isInstance)` 只查 Number，`[1.5]` 能过
   但**永不命中**（消费侧比的是 `Integer` 车型 id）⇒ 原版行为本身是死代码；
   本实现拒绝而非静默截断，避免造出原版没有的行为。
   **两处都不加 `LS_*` 开关**（只在命令被调用时才分叉，默认路径零影响），属「本票裁决非源码事实」，
   已在 `src/lane_api.rs` 的 docstring 显式标注。依据：`.scratch/m3-roads/evidence/T-305.md` §2.1 F4/F8。

26. **跨 `start` 的采集点表累积不复刻**（M4 的 G2）。原版把采集点定义存进**跨 `start` 不清空**的静态表
    ⇒ 同一进程内先后 `start` 三个不同路网后，`getDataCaptureIdList` 返回的是三次 dcNo 的**并集**
    （原版实测 `[17, 5, 7, 8, 9, 30]`，其中前两个 dcNo 属更早的路网）。
    **本实现不实现累积**：本架构**无路网重载**（`serve --net` 在进程启动时定网，`start` 只 `reset()`）
    ⇒ 该场景在本架构里**造不出来、不可观测**。故 `getDataCaptureIdList` 恒返回**当前路网**的 id 集合。
    对拍口径：该 case 只作「预期不一致」登记（`tools/m2_parity_diff.py` 的 `EXPECTED_DIFFS` 标签 `M4A`），
    理由必须同时给出**累积残留**与**`HashMap` 桶序**两条（后者见 #27）。
    依据：`.scratch/m4-datacapture/CONSENSUS.md` §2.2 与 §7 的 G2 行；
    证据 `.scratch/m4-datacapture/evidence/T-416.md`（`sparse_ids` 相位同族但未进对拍语料）。

27. **采集点 id 列表与 JSON 的键序不锁**（M4 的 G3）。原版 `getDataCaptureIdList` 的顺序来自
    `HashMap.keySet()` 的**桶序**（容量 16/32/64 三组序不同 ⇒ **容量依赖**），JSON 键序同理
    ⇒ 本实现用**升序**（与 `getEdgeIdList` 同一处分）与 `BTreeMap` 的确定序；对拍**只比集合 /
    键集合 + 值**，不比顺序。**这不是偏离，是拒绝复刻一个非契约的实现细节**——
    把桶序冻进判据，任何无害重构都会变红。依据：`CONSENSUS.md` §2.3 与 §7 的 G3 行；
    口径见 `CODE_WIKI.md` §2.9 末节。

28. **采集点采样不按「几何段切分」**（M4 的 G4，属**假设**而非实测差异）。原版把一步内的位移按
    几何段切成 4 个子区间分别判命中；本实现按**一段 `[start, end)`** 判（4 个子区间的并集等于它）
    ⇒ 落到各采集点上的**点集合**等价；只有当某个点**正好落在切分边界**上时，两侧的计数路径才可能不同。
    **本批未实测到分叉**（各构型的对拍与冒烟全绿），故按**低风险假设**处理、不入验收；
    若将来出现边界点样本，按「点集合等价」重新评估。依据：`CONSENSUS.md` §3 假设 A3。
    **该「并集相等」断言已被实测证伪（T-419）**：原版先 `throughLane` 后判无连接、且落地后剩余里程
    继续走新路段 ⇒ **驶出支**与**落地支**各有一段**不在**原 4 个子区间并集内（见 **#30**）。
    本实现已按原版次序补上这两支 ⇒ 现在「一段 `[start, end)`」与原版的差别**只剩**边界点归属，
    不再是「并集不等」。

29. **`vehicleAverageSpeed` 的具体数值不与原版逐位相同**（M4 的 G5）。窗口均值是「按车数加权后
    除总车数」，输入来自采样侧的按车等权均值，而两侧的车流轨迹本身不逐位同轨（见 §2.2 的宏观差异）
    ⇒ **数值不可比**。本实现的判据只断**语义区间**与**代数性质**：`num == 0 ⇒ -1.0`（含 `.0`）、
    `num > 0 ⇒ >= 0`，以及「双车 20/30 ⇒ 25.0」（按车数加权，不是按秒等权 20.0）。
    依据：`CONSENSUS.md` §3 假设 A8；窗口口径见 `CODE_WIKI.md` §2.9。

30. **采样边界支：驶出支与落地支各自单列采样**（M4 假设 A3 修订，T-419 补实现）。原版把一步内的
    位移按段推进，**先** `throughLane`（内部 `:404` 采样本段）**后**判 `getNextConnection() == null`
    （`UpdateVehicleLocation.java:183-213`）⇒ 驶出路网那一步的 `(pos_before, road_len)` 仍被采样；
    一步走完连接器落地时 `while (dis > 0.01)` 不 break ⇒ 剩余里程继续按**新路段**走一遍
    `throughLane`（`:185`）⇒ 新边上 `(0, overflow)` 也被采样，`overflow = d − remaining − conn_len`。
    修复前本实现这两个边界支**零采样**（只有内推支与跨节点支两个钩子）⇒ 实测：单点驶出步 `num = 0`、
    20 车放大构型末端 `@999.5` 只记 `1/20`、落地步下游点 `num = 0`（M4 期末评审探针 F1/F4）。
    现补为**四个钩子**（`src/sim/motion.rs::sample_capture_points` 的唯一调用形状，文档列出四支口径）：
    ① 内推支 `(pos_before, pos_before+d)`；② 跨节点支 `(pos_before, road_len)`；
    ③ 驶出支 `(pos_before, road_len)`（同 ② 口径）；④ 落地支 新边 `(0, overflow)`。
    **口径**：四支共用同一个 `d`（「本步有无位移」的判据，不是区间宽度）与同一个 `speed`
    （本步用于算位移的 `next_speed`，非上一步 `v.speed`）；`dt = 0.1` 下落地支需 > 200 m/s/步才可达，
    `dt = 1.0` 的单测构型可达 ⇒ 复刻原版行为，默认 `dt` 下不改变任何轨迹（G1 逐字节不变）。
    依据：`CONSENSUS.md` §3 假设 A3（**已改为不成立**）；证据
    `.scratch/m4-datacapture/evidence/T-419-FIX.md`。

31. **`addObstacle` 缺必填键/坏值不断连接，返回 `请求失败：<键名>不是数字类型`**（M5，D3 的延伸）。
    原版对缺 `size` / `size="abc"` / 缺 `x` / 缺 `y` **一律关闭 socket 连接、零错误串**
    （在线实测 P8a–P8d **4/4 CLOSED**，`probe-jar.log` 抓到 NPE / `NumberFormatException("abc")` 栈）；
    缺 `type` 同样关连接（T-501c 补测 P8e，亦 CLOSED）。本实现按**裁决 D3** 改成错误串，
    与既有 #22 同一处分（`dataCaptureId` / `interval` 那两处）。
    **影响面**：训练端拿到错误串而不是断连 —— 会话存活、后续命令照常成功
    （冒烟 O12/O13/O14 逐条钉住）。**为什么本批不修**：「不关连接」是用户裁决的**统一纪律**，
    不是本族可以单方面偏离的；改成关连接会让一条坏参数毒化整局训练。
    依据：`.scratch/m5-obstacles/EVIDENCE-orig-online.md` §1（P8a–P8d）、
    `.scratch/m5-obstacles/evidence/T-501c.md` §1.1（P8e）。

32. **`addObstacle` 的 `type` 非字符串/缺失自定为 `请求失败：type不是字符串类型`**（M5 自定，**偏离**）。
    原版两条路径都**没有串可抄**：缺 `type` ⇒ `p.get("type").toString()` 的 NPE ⇒ 关连接（实测 P8e）；
    `type` 是数字/数组/对象/布尔 ⇒ `toString()` **会成功**，落到
    `添加障碍物失败：未知的障碍物类型: 5.0` 这类**脏串**（把 Java 的 `Double.toString` 文本泄进协议面）。
    本实现把两者统一成一条类型错误（缺键与非法形态**同一串**）。
    **影响面**：仅影响 `type` 不是字符串时的错误文本；合法输入（`落石`/`塌方`/其它字符串）行为与原版逐字一致。
    **为什么本批不修**：复刻 `toString()` 要一并复刻 Gson 对 `Double`/`List`/`Map` 的 `toString` 文本，
    而客户端**从不发**这类形态 ⇒ 收益为零、脏串零依赖。
    **该差异不进对拍语料**：原版对它**不关连接**（有串），故不落在 D3 的「原版 NPE 关连接」理由范围，
    用 D3 放行属越权；新增白名单键会破 `m2_parity_diff.py` 的「白名单恰为 D2/D3/M4A 三键」自检
    ⇒ 只由单元测试承载（`src/obstacle_api.rs::non_string_type_is_request_failure`）。
    依据：`.scratch/m5-obstacles/CONSENSUS.md` §3-d-2 第 1–2 行 / §7 Q2；
    `.scratch/m5-obstacles/evidence/T-501c.md` §7（`meta.coverage_note` 原文）。

33. **`obstaclePoints` / `obstacleCenterPoint` 的科学计数文本与 Gson 分叉**（M5，**与 #15 同源、影响面不同**）。
    本实现的三属性回读走 `java_number::round_double`（复刻 `Utils.roundDouble`：f64 + `Math.round(double)`
    的 **long** 饱和），序列化用 `serde_json`；原版是 Gson `Double.toString`。两者在
    `|v| ∈ [1e-3, 1e7)` 内**逐字相同**（`fmtprobe` 实跑验证：`200.0` / `104.6015` / `205.0002` /
    `-12.5` / `34.25` 全对），但在 `|v| < 1e-3` 或 `|v| ≥ 1e7` 分叉：
    Gson 给 `1.0E-4` / `1.0E7`，`serde_json` 给 `0.0001` / `10000000.0`。
    **与 #15 的影响面差异**：#15 只污染 `addVehicleXY`/`moveSingleVehicle` 的**错误串**里的数字文本；
    本条污染的是 `getAllObstaclesInfo` 的**成功响应**（客户端要解析的三属性）。
    **可达性极低**：训练路网坐标在 0~2000 m 量级，该分叉带只在「坐标恰好落在 `(0, 1e-3)` 或
    `≥ 1e7`」时可达（例如 `x = 0.0001`）。
    **为什么本批不修**：对齐需自写 `java_double_text`（复刻 Java 的十进制→科学计数切换规则），
    成本远大于收益；对拍工具已按**数值语义**比这三属性（容差 0），不按文本比。
    依据：`.scratch/m5-obstacles/CONSENSUS.md` §3-h 末（含 `fmtprobe` 实测表）/
    `.scratch/m5-obstacles/evidence/T-501b.md` §7 第 ②③④ 行。

34. **`isVehicleObstructed`（车辆受阻）恒 `false` 是**契约**，不是缺陷**（M5 前提 1，用户裁决）。
    原版的受阻判定有**三条独立断链**，任一条成立都使该机制恒不生效：
    ① 事件调度表 `EmergencyEventManager.scheduledEvents` **全仓无任何写入方**
    （只在 `EmergencyEventManager.java` 内部被引用 4 次：`:14` 声明、`:25/:30/:38` 读取）；
    ② 调度函数 `EmergencyEventManager.update()` **零调用点**（即使被调用，表是空的也什么都不做）；
    ③ 车辆侧的受阻标志 `haveObstacle` **零写入点**。
    ⇒ 原版 `LC2013ModelImpl.isVehicleObstructed()`（`:245-274`）在任何输入下都返回 `false`。
    **为什么是契约而不是待修缺陷**：这是**双向断链**（生产者没有 + 消费者没被调），不是「本路网恰好没落石」
    这种单点惰性 ⇒ 即便本实现实现了完整的阻挡机理，也**无法**与原版行为更接近 ——
    只会造出原版没有的可观测差异。
    **影响面**：落石**不改变**任何车辆动力学（不加跟驰/换道约束、不改轨迹）⇒ 默认轨迹与「无落石」逐字节相同
    （G1 背书）。**后人不要来「修好」它**：修了会让本实现偏离原版。
    依据：`.scratch/m5-obstacles/CONSENSUS.md` §0 第 1 条 / §6 否证 4（三条证据的逐条核实）
    + `TECH_DEBT.md` TD-58（已按本条改写）。

35. **车辆对行人「不让行」**（M6 用户裁决 Q2-A：「不复刻 + 登记」）。原版每步对车辆跑行人让行顾问
    （`PedestrianYieldAdvisorImpl`），本实现**不改任何车辆动力学**；行人只做协议面状态
    （加/移/读），既不自走也不影响车。**影响面是实测的、不是推断的**：车头正前方
    **3 / 6 / 10 m** 处放一个静态行人，原版车辆**第 1 步即分叉**（`speed 16.7786` vs 无行人对照 `16.67`），
    表现为**抑制加速**（全程 `speed` 单调不降、**没有**观测到刹车），10 步累积差
    **−1.29 m/s（3 m）/ −3.56 m/s（10 m）**；且行人离开走廊后原版**保持当前速度约 4–5 步**才恢复加速
    （`clearFrameCount < 5` 分支）。⇒ 只要客户端加的行人落在车辆前方约 10 m 走廊内，
    两侧速度序列**从第 1 步起**就不同，差异随时间累积。
    **默认路径零行人 ⇒ 零分叉**（`traj_diag` 从不调 `addPeopleXY`，G1 逐字节不变）。
    出处：源码 `PedestrianYieldAdvisorImpl.java:43-50`（`candidates.isEmpty() ⇒ clearFrameCount++ ⇒ <5 时返回当前速度`）、
    `simulation/car/dto/VehicleDto.java:85`（`pedClearFrameCount = 0`，**对所有车**成立）、`VehicleFollower.java:46/75-86`（`yieldToPedestrians()` 的调用点与全体车循环）；
    实测见 `.scratch/m6-people-nmv/evidence/T-601a.md` §6（P34–P36 三个距离 × 11 步序列 + H0 无行人对照
    + 与 TD-16 基线 8 步逐值比对）。**机理层**（`clearFrameCount` 对所有自然车生效 ⇒ 忠实实现会与 G1
    冻结基线互斥）已按裁决登记为 `TECH_DEBT.md` TD-78，**本批不做**。

36. **行人 `peopleId` 只收 JSON 字符串，且在解析层早失败（D3 型自定契约）**。数字形态（`1`）⇒
    `请求失败：peopleId不是字符串类型`；不可解析整数（`"abc"` / `"1.0"` / `" 1"`）⇒
    `请求失败：peopleId不是整数`，**不毒化整局**。`move` / `remove` / `getSinglePeopleInfo` 对
    「能解析但不在表内」按原版语义回 `不在路网中` 并**回显原始串**（`"01"` 命中 `id=1`，
    错误串里回显的是 `01`）。
    **这是 D3 改写，不是原版可观测串**：原版该类输入直接关连接（外层参数解析异常逃出族前缀 `catch`），
    且 `addPeopleXY` 的 `peopleId` 在**入队时**不解析、只在落地时 `Integer.parseInt` ⇒ 一条手误
    **永久毒化**整个行人子系统（`add` 回成功 → 此后每步 `仿真步进失败：For input string: "abc"` →
    连 `simulationRestart` 都救不回，实测 P37 四次同形堆栈）。用户裁决 Q3-A 选择「早失败」，
    收益由此可量：原版这条输入毁掉的是整个进程的行人子系统。
    出处：源码 `ClientRequest.java` 的 `addPeopleXY` 参数块（反编译 `:1684-1689`，jar 栈实测 `:1512-1519`，
    行号有整体偏移，按类名/方法名定位）、`Interface/StateChanging/Impl/ChangePedestrianState.java:88`
    （反编译；jar 栈实测 `:132`）；实测见 `evidence/T-601a.md` §7 与 §10.4 的行号偏移表。

37. **跨 `start` / `simulationRestart` 不保留行人（本实现两条复位都清）**。原版 `start` 只清
    `allPedestrianInput`（GUI 需求输入），`Simulation.pedestrians2` 要等 `resetSimulation()` 才清 ⇒
    **socket 加的行人跨 `start` 残留**（探针实测：六次重连 + 重 start 之后仍能对同一张表加/删，
    Phase F 以此为前提）。本实现 `start` 与 `simulationRestart` 都走 `Simulator::reset()` ⇒
    表与三个 pending 队列**一起清空**。
    理由与 M4 G2（#26「跨 `start` 累积不复刻」）同源：本架构的 `start` 是「新一回合」的唯一入口，
    保留上一回合的外部注入状态会让回放不可复现。**代价**：跨 `start` 的残留行为不可观测，
    对拍语料因此声明 `meta.reset = [start]`。
    出处：源码 `InitUtils.reset:204`、`Simulation.resetSimulation:273`；实测见 `evidence/T-601a.md` §3.1 末段。

38. **非机动车 5 条恒报 `请求失败：非机动车运行管理器尚未绑定`**（原版对这类失败**关连接、零响应**）。
    原版 5 条命令都先 `NonMotorRuntimeRegistry.requireRuntime()`，而 runtime 的唯一绑定点是 GUI 输入表
    （`SimulationScene.java:75-79`）⇒ 纯 socket 会话下**恒未绑定**；原版抛未捕获
    `IllegalStateException`，`ClientHandler.java:29-43` 只捕 `IOException` ⇒ 连接被终结，
    8/8 条（含 3 条参数错误）在协议面**完全不可区分**。本仓按 D3 改写成 `请求失败：` + 内层串，
    并**复刻参数校验顺序**（NMV 的四类内层串 `缺少字符串参数` / `缺少整数参数` / `缺少数值参数` /
    `缺少attributes参数` 都是外层助手在 `requireRuntime()` **之前**抛的）。
    **不是缺陷**：换成有 GUI 输入表的形态才会生效；当前架构无该通道（§2.0 的 2026-12-05 增补段）。**2026-12-19 起 GUI 不再作为项目排除项**：后续接入 GUI 输入表时须按原版绑定 runtime 并补齐 5 条命令的成功路径；当前 socket 面仍恒未绑定。
    出处：源码 `SimulationScene.java:75-79`、`NonMotorRuntimeRegistry.java:29-35`（jar 栈实测 `:30`）、
    `ClientRequest.java:1646-1862`；实测见 `evidence/T-601a.md` §5（8/8 CLOSED + jar console 逐字栈）。

39. **`getSinglePeopleInfo` 的 JSON 键序是确定升序，大数文本形态可能与原版分叉**。
    本实现按键名升序输出（`angle` / `xCoordinate` / `yCoordinate` / `zCoordinate`）；原版是 Gson 迭代
    `HashMap` 的**桶序**（实测 `xCoordinate,yCoordinate,zCoordinate,angle`）。桶序**不是契约**（依赖容量与
    哈希实现）⇒ 与 #27（M4 G3「列表/JSON 不锁桶序」）**同一处分**：**拒绝复刻实现细节**，对拍语料
    用 `json_semantic`（键序无关）比。
    另有一处**文本形态**差异：`y = 1e9` 原版回读 `1.0E9`（Java `Double.toString` 在 `|x| ≥ 10^7` 切科学计数法），
    本实现回 `1000000000.0` —— 数值相同、`json.loads` 结果相等，属于 #15（`java_double` 同族）的既有口径，
    同样**不**仿 Java 的文本形态。判别力不受影响：`round_double` 与 `round_float` 的分歧是
    `1000000000.0` vs `214748.36`（差 4 个数量级），不会被文本形态掩盖。
    出处：源码 `Interface/ValueRetrieval/Impl/PedestrianValueRetrieval.java:24-31`（列表文本）/
    `:102-116`（四属性取值与 `roundDouble`）；实测见 `evidence/T-601a.md` §3.3
    （P8d 原文 `{"xCoordinate":1000000.0625,"yCoordinate":1.0E9,…}`）与 §2 Phase D 的键序记录。

40. **`-simQueue.csv` 是纯文本 CSV，原版是 XLS（HSSF/BIFF8 二进制）**。表头/列序/文件名照抄原版
    （`时间,路段编号,车道编号,排队长度`），**内容载体不同**：原版文件头 4 字节 `d0cf11e0`（OLE2/BIFF8，
    纯 socket 实测 516,608 B），本实现是 UTF-8 文本。**理由**：零新增依赖硬门排除 XLS crate，
    手写 OLE2 成本 1k+ 行且无消费者（客户端从不读这些文件）。
    影响面：只有「用 Excel 直接打开」这一种使用方式的形态差异；行数/列序/数值文本口径按原版
    （见 `CODE_WIKI.md` §2.12）。出处：`CONSENSUS.md` D2 + F1、`spec.md` §6 第 1 条。

41. **GUI 结果面板与六类图当前未实现**（`showAll` 的展示面）。**这是当前交付形态（仅 socket 服务）的限制，不是永久排除项**——
    2026-12-19 起 GUI 不再作为项目排除项（ADR-12），后续补齐 GUI 时按原版实现。`-simdelay.csv` / `-simStopTimes.csv`
    当前同样不产出：原版只在 GUI 选中 `roadNo`/`laneNo` 后才写，纯 socket 会话**不可达**（实测确认不生成）；GUI 落地后需一并实现。
    影响面：无协议面影响；协议面仍 68/68。出处：`CONSENSUS.md` P3 + D1、`spec.md` §6 第 2 条 / §7。

42. **不复刻 endTime 自动落盘**：原版在 `isSimulationEnd()` 时自动调 `analysis` 落盘，本实现**只在显式调用
    `showSimulationResult` 时**写文件。**理由**：客户端从不读这些文件 + 长跑每局会多写 84 MB 量级；
    用户当年专门做过 `simapp-nottraj.jar` 关掉该成本（2026-12-05 裁决 D8）。与 §4 #17/#18 同源
    （原版缺陷/不可见副作用可不照抄，须登记）。影响面：不调用命令 ⇒ 磁盘零增长（`traj_diag` 路径结构性不产结果文件）。

43. **不复刻 `clear()` 不清轨迹表的内存泄漏** ⇒ 空场景**只产队列表头文件、不产轨迹文件**。原版
    `clear()` 清 23 个容器但**不含** `carTrajectoryMap`（实测：重启后不步进直接调用会写出**上一局**完整轨迹
    605,747 B 同尺寸）。本实现每次 `start` / `simulationRestart` 清空两张表 ⇒ 空场景轨迹为空 ⇒
    按「无采样不建文件」不产出文件。**这一条可被机器断言**（`proto_smoke` 的 RS23/RS24，实测 47 B 单文件）。
    影响面：跨回合残留不可观测（与 #26「跨 `start` 累积不复刻」同处分：自洽优先）。

44. **结果文件不清理、不设配额、不覆盖** —— 登记为**已知风险**（威胁模型 R5）。**每次调用新增 2 个文件**；
    默认 3700 s 一局的轨迹约 **88 MB 量级**（本仓 `traj_diag` 实测 **88,337,791 B**，TD-38 重冻结后的当前值；
    重复调用每次都换名 ⇒ 同一局内多次导出会**线性累加**。**不做**自动清理、不设配额、不加 `LS_*` 覆盖
    （原版同构 + D4 裁决「落盘根硬编码」）。运维侧规避：自行清理 `C:\simfiles\`。出处：`CONSENSUS.md` D4、
    `threat-model.md` R5、`spec.md` §6 第 5 条。

45. **早退闸门不复刻**：原版在「相位容量 / 相位延差 / 断面流量 / 断面速度 / 队列 五个集合全空」时直接返回、
    不写任何文件；本实现按「队列恒写、轨迹非空才写」执行。**理由**：判据集合里的四类 B 档不实现
    （D3a 只复刻队列长度 + 逐车轨迹），且该闸门在本路网**恒不触发**（`init` 即按信控相位填容量表，
    实测空场景原版仍写文件）。影响面：换成「相位配置为空」的路网时原版会不产文件、本实现仍产队列表头。

46. **队列行序确定化为 `(时刻, 路段, 车道)` 升序**。原版行序来自 `edgeDtoToLaneDto` / `laneVehicleNum`
    两个 `HashMap` 的遍历序（容量依赖、**无契约**），本实现显式排序 ⇒ 文件可 diff、可逐字节断言。
    影响面：只影响行序（集合与值不变）；对拍口径同 #27（不锁桶序）。

47. **`java_double_text` 的指数形态与 Java 不同**。实测（rustc 1.97.1 探针）本实现在 **`|v| < 1e-4`** 或
    **`|v| >= 1e16`** 时出 Rust 形态（`1e-5` / `1e16`），而 Java `Double.toString` 在 **`|v| < 1e-3`** 或
    **`>= 1e7`** 就切科学计数法（`1.0E-7` / `1.0E7`）；`[1e-4, 1e-3)` 与 `[1e7, 1e16)` 两带是「Java 指数、
    本实现定点」（`0.00042` / `10000000.0`）—— 即**两端形态差、中间两带正相反**。
    **本路网数据不落这些区间**（坐标 `1e3`、`radian` `1e-3`–`1e0`、`simTime` ≤ 3700、`z` 恒 `0.0`），
    故结果文件当前逐字可比；换路网若出现 `|radian| < 1e-4` 的近乎轴向段，两侧文本会分叉。
    **不做算法级复刻**（Java 的 `FloatingDecimal` 与 Rust 的 Ryu 有极小概率连位数都不同，见 U6）。
    出处：T-801-02 的阈值实测 + `CODE_WIKI.md` §2.12 / `wiki/modules.md` 的 `proto_util` 行；属 #15（`java_double` 同族）
    的细化，#15 只覆盖错误串里的 4 位舍入值，本条覆盖结果文件的**全精度**值。

48. **已驶离车辆不产「冻结行」**。原版把驶离的车留在车辆表里（只置为非活动），因此其后每步仍会写出一条
    位置/速度冻结的轨迹行；本实现的车辆驶离即移出 `vehicles` ⇒ 不产生这类行。
    **未实测**（源码可推；判别样本 U4：跑到有车驶离后看该车编号的最后一行时刻是否等于驶离时刻）。
    若将来实测证明原版确有此形态，按「照抄」实现而非继续登记。影响面：轨迹行数 = `1 + Σ步 在网车数`
    （原版会略多）。

49. **重复 `dcNo`：本实现「一次采样让该点 `num += 2`」，原版是「两个独立实体各 `num += 1`」**。
    **现象**：同一份路网 XML 里出现两条 `dcNo` 相同的 `<capturePoint>` 时，一次跨越该点的采样会让
    `getSingleDataCaptureInfo` 读到的 `vehicleNum` 一次 `+2`（`vehicleAverageSpeed` 的均值权重同样
    按两次累加）；原版桶里是两个实体各 `+1`，而 `dataCapturePointIdMap` 只指向后读入的那个
    ⇒ 从 id 侧看只观测到「后一个」的各 `+1`。
    **原版行为**：`Init.initDataCapture` 对每条都 `new DataCapturePoint(旧)` 造**独立实体**
    （`Init.java:307`），再 `idMap.put(dcNo, 新实体)`（`:308`，同键后写覆盖）+ 桶 `add(新实体)`
    （`:309`，同桶追加）⇒ 桶里两个实体、id 表指最后一个。
    **本实现行为**：`src/detector.rs` 的 `DetectorTable::rebuild` 同样建两张表、同样后写覆盖 + 同桶
    追加，但桶里存的是 **`dcNo`**（`by_edge_lane: BTreeMap<(i32, i32), Vec<i32>>`）⇒ 采样时两次
    `by_id` 解析到**同一个** `CapturePoint`，两次 `record` 打在同一点上。
    **为什么这样选**：要严格对齐得让桶持有独立实体快照，那会引入「同一 id 两份状态」的第二份真相，
    与 `spec.md` §8.1 的「静态定义 / 动态统计」两层分工相悖；收益只在退化输入上可见，代价是长期的
    双份状态维护 ⇒ **不改**。
    **性质**：退化输入（正常路网 `dcNo` 唯一）、**无测试覆盖**、正常路网两条路径**等价**。
    按 `AGENTS.md` §3.1 登记为**标定项**：代码侧双向登记见 `src/detector.rs` 的
    `DetectorTable::rebuild` 文档注释（两处是同一处偏离，改一处须同步另一处）。

50. **坏采集点属性：本实现逐个字段静默回落默认值，原版让整张路网加载失败**。
    **现象**：`<capturePoint>` 的 `dcNo` / `nodeId` / `roadNo` / `laneNo` 溢出 `i32` 或非数字、
    `location` 非数字、以及任一属性**缺失**时，该条采集点**照旧入表**，坏字段取 `0` / `0.0`
    （`src/network.rs` 的 `capturePoint` 分支逐个 `attr_i32(...).unwrap_or(0)` /
    `attr_f64(...).unwrap_or(0.0)`）；本批另外新增一行**非致命** stderr 诊断点名坏属性。
    **原版行为**：`DataCapturePointService.readDataCapturePoints` 是裸 `Integer.parseInt` /
    `Double.parseDouble`（`:315-320`；缺失属性传 `null` 同样抛 `NumberFormatException`），异常落到
    读 XML 工具层的 `catch (Exception)`（`XMLUtils.java:503-507`）⇒ `e.printStackTrace()` +
    `showMsg("路网文件为空或者内容有误！")` + **`return false`（整网加载失败）**。
    **本实现行为**：只回落该字段 —— 加载照旧成功、`capture_points` 长度不变、返回的错误面不变。
    **为什么这样选**：**用户裁决（TD-68）：不改行为**。复刻「整网失败」意味着任一在用路网里的一条
    坏属性就能毁掉整张路网的容错，而容错正是本实现有意保留的能力；保真收益不抵这个代价。故登记为
    **标定项**，不按缺陷修。
    **诊断（本批新增）**：加载时向 **stderr** 打一行
    `[net-warn] capturePoint[<序号>] 属性解析失败已静默回落默认值：<属性名> 缺失 / <属性名>="<原文>" 非法 …`，
    一行一条采集点、前缀统一、**非致命**（不改加载成败与返回的错误面）。默认路网无
    `<dataCapturePoints>` 段 ⇒ 默认输出逐字不变（G1 护栏）。代码侧双向登记见 `src/network.rs` 的
    `capture_point_attr_diag` 文档注释与 `capturePoint` 分支的标定项注释。

51. **`setLaneVehicleTypeRestriction` 的元素是「零转换」而不是 `intValue()` —— 契约差异，不朝 Java 改（D02 / TD-104）**。
    **原版站点**：`StateChanging/Impl/ChangeEdgeState.java:62-63` —— `vehicleTypeRestriction`
    经 `allMatch(Number.class::isInstance)` 校验后**原样存进 `ArrayList`，零转换**（不像饱和组那三处
    走 `((Number) x).intValue()`）。
    **本实现行为**：`src/lane_api.rs::int_list` 只接受**整值浮点**（`1.0` 过、`1.5` 拒，
    回 `vehicleTypeRestriction中包含非数字类型`）。
    **本实现为何必须这样**：原版那个 `ArrayList` 存的是 Gson 的 `Double`，而消费侧拿它比
    `Integer` 车型 id ⇒ 非整数值在原版里**永远匹配不上、等于白写**（行为是死代码）；本实现的
    覆盖层类型是 `Vec<i32>`，若照 `intValue()` 截断就会把 `[1.5]` 变成「限行车型 1」——
    那是原版**没有**的可观测行为 ⇒ 只能取「拒绝」这一侧。**不加 `LS_*` 开关**（只在命令被调用时
    分叉，默认路径零影响）。防腐断言见 `src/road_api.rs::tests::lane_and_vehicle_int_list_still_reject_fractional_values`
    （写在该文件是因为本票把 `lane_api.rs` 锁成零 diff）。

52. **`setMultipleVehiclesTargetLane` 的元素是「恒 CCE」而不是可用的转换 —— 有意偏离，不朝 Java 改（D02 / TD-104）**。
    **原版站点**：`StateChanging/Impl/ChangeVehicleState.java:661` —— `(Integer) targetLanes.get(i)`
    **强转** Gson 的 `Double`，该强转在 `try` 之外 ⇒ **任何 ≥1 个数字元素的请求都抛
    `ClassCastException`**（单元素也抛），空列表才成功。
    **本实现行为**：`src/vehicle_api.rs::int_list` 只接受**整值浮点**，`7.5` 回
    `targetLaneList中包含非数字类型`；合法请求正常写入 `final_target_lane` 并返回成功
    （按意图实现，见上文 **#17**）。
    **本实现为何必须这样**：原版此处**没有任何可用的转换语义可继承**（它恒崩），复刻一个功能性为 0
    的崩溃既无收益也无客户端依赖 ⇒ 按意图实现；而一旦要选「截断 `7.5 ⇒ 7`」就等于**发明**
    原版不存在的车道目标，故对非整数取拒绝而不是截断。**不加 `LS_*` 开关**（理由同 #17）。
    防腐断言与 #51 同一条用例。

53. **`--dt` 上界 `dt < 1.0 − WHOLE_SECOND_EPS` 是本实现新增的输入校验 —— 输入定义域收紧，不改任何默认路径行为（D04 / TD-103；理由层经 D04 与期末审核两次订正）**。
    **原版**：步长无上界校验，`--dt 1e308` 这类巨大有限值照收（`speed × dt` 溢出成 `inf`、
    `pos` 饱和）。台账要求「先钉依据，不许随手取一个数」，故此处写清判据来源。
    **两条依据都是代码事实，不是估值**：
    ① 位移 `speed × dt` 随 `dt` 增大而溢出（TD-103 原症状）；
    ② `src/sim.rs::Simulator::step` 跨界时**只把 `time` 加 `1.0`** 并把 `time_step` 清零 ⇒
    `dt > 1.0` 每步丢掉的余量 `dt − 1.0` 会让**仿真时钟与物理时间脱钩**。
    实测（`dt = 2.0` 跑 100 步）：物理耗时 **200 s**、时钟 `time` 只到 **100 s**（= 0.5×）。
    **订正记录**：本条曾写「`dt >= 1.0` ⇒ 激活/相位从每秒一次变成每步一次、节拍放大 10 倍以上，
    且 `dt < 1.0` 是充要条件」—— **两处都错**：跨界事件按**仿真秒**算始终每秒一次（时钟每次只加 1.0），
    `dt = 2.0` 实际是**变慢**；而阈值本身是 `1.0 − 1e-9`（不是裸 `1.0`），故 `dt = 0.999999999`
    首步即跨界、旧界值放行了它。现界值与 `step()` 用**同一个常量** `WHOLE_SECOND_EPS`。
    ⇒ 判据是「单步累加够不到整秒阈值」，界值 `dt >= 1.0 − WHOLE_SECOND_EPS ⇒ Err`（等号落 `Err` 侧）。
    **默认路径零影响**：默认值与既有端到端脚本都用 `0.1`（`r5` 系脚本同）⇒ G1 轨迹逐字节不变。
    **不加 `LS_*` 开关**：这是输入定义域校验，不是「两种都正当」的行为标定项（对照 §3 的标定项）。
    断言见 `src/sim/tests/config.rs::inc_dt_upper_bound_is_strictly_below_one_second`（含阈值紧邻三点）。

54. **`Connector.length` = 三分支端点几何口径（TD-118 + TD-119，2026-12-10 已对齐原版）**。
    原版 `Connection.length` 既不取 XML `length` 属性、也不取 `<shape>` 折线（`<shape>` 在
    `Connection` 里是死字段），而是 `extractPath()` 按**端点夹角三分支**现算：
    `<10°` 端点直线（`Connection.java:132`）/ `>175°` `calculateThirdPoint` 的 Bezier（`:137`）/
    其余 `computeIntersection` 的 Bezier（`:142`），弧长按 `QuadraticBezierUtils.bezierLength`
    的 `dt = 0.1` 等参数折线。本实现 TD-118 实现直线分支、TD-119 补齐两个 Bezier 分支；
    退化（两端点不可解 / 非有限 / 引用下游边缺失）⇒ 回落 XML 属性值 + `[net-warn] connector[...]`
    （不静默 0、不丢连接器、无新增 `LS_*`）。**两次都必破 G1**（连接器相位 `pos` 与 zipper 走廊长度
    直接进轨迹），G1 已于两次票 B 各重冻结一次（§2.3）。
    **本路网分支归属（TD-119 实测）**：9 条中 **1 条**走 `10~175°` Bezier
    （`5→2(1/3)` 匝道→主链合流，`39.226024` → **`39.525771`**，`+0.299747 m`，+0.764%）、
    **0 条**走 `>175°`（无掉头连接器；该分支照抄并由合成 fixture 覆盖）、其余 8 条走直线。
    **已知非同一性（四条，均不影响本路网的取值）**：① `bezierLength` 的 `dt = 0.1` 折线比精确弧长
    **短 0.002980 m**（0.0075%）——源码伪影，照抄不修；② `Math.pow(1-t, 2.0)` → `u * u`、
    `Math.hypot` → `sqrt(dx²+dy²)` 一类的取值差异 ≤ 1 ulp（远低于 1e-6 验收容差）；
    ③ 求交退化守卫 `|den| < 1e-8` 与逐字实现一致（含返回两端点中点）；④ **相邻段零长 /
    段长 < 1e-9 / 顶点非有限**时，原版会算出 `NaN` 或落进 `else` 支，本实现返回 `None` ⇒
    回落 XML 属性 + `[net-warn]`（**行为更安全，属有意偏离**，不是逐字复刻）。
    **订正（TD-119 期发现）**：TD-118 记录的「最大端点夹角 12.22° / 差 1.04 m」是**错口径**
    （弦方向 vs 上游**路段**末段方向）；原版口径是「上游**车道末段**方向 vs 下游**车道首段**方向」，
    真值 **24.37°**，相对当前实现的真实差 **+0.299747 m**（不是 1.04 m，后者是 vs XML 属性）。
    9 条「夹角-分支-长度」对照表见 `DEV_LOG.md`〈批次 27〉。

55. **换道横向完成阈值用「路幅宽」而非「单车道宽」（TD-147，故意保留的偏离）**。
    源码 `LC2013ModelImpl.java:1067`：`double width = currentLane.getRoad().getWidth();`
    `if (Math.abs(lateralOffset) >= width) { …完成… }` —— 这里的 `Road` 是 `sprite/Road`
    的**车道级**对象（`Init.java:130-137` 每车道构造一个），宽度 = `<lane width>` = **3.5 m**。
    本实现 `advance_lane_changes` 用 `Road.width`（`<route width>`，2 车道 **7.0** / 3 车道 **10.5**）
    ⇒ 横向要走**两个车道宽**才完成，换道时长 **2.65 s（源码）→ 3.57 / 3.80 s**（+35–43%）。
    开关 `LS_LC_LANE_WIDTH=1` 可切到源码口径（默认关）。**实测判负、故意不入默认**（批次 76）：
    `lane_changes` 2338 → **2576**（数的是完成事件，时长压短会让更多起手跑完；当前 62.5% 的起手
    在跨路段时被清掉）、halting 0.109→**0.056**、stop 405→**214**、merge 10.928→**12.173**、
    veh 45.497→**42.548** ⇒ **2/7**。⇒ 保真让位于验收姿态；完整表见 `DEV_LOG.md`〈批次 76〉。

56. **自然投放车 id 语义（默认「全局投放序号」，原版「计划秒 + 桶内序号」；`LS_DEMAND_STACK=1` 可切）**。
    原版一条车在**建栈时**就 new 出 `VehicleDto`，id = `{edgeId}_{timeStep}_{count}`
    （`TrafficUtils.java:19-26`，`count` 每桶 `set(0)` 复位）；`timeStep` 是**计划入网秒**，
    受阻顺延后 id 不变（`VehicleManagement.java:248-253`），所以「实际入网秒 − 计划秒」可达数百秒
    （实测 31.3% 的车按计划秒入网、68.7% 顺延，最长 1877 s）。本实现默认只存每秒计数，id =
    `{路段}_{全局投放序号}_1`（序号随入网严格递增、与时间无关）⇒ **两边同形异义**：
    任何「按 `vehicle_id` 关联两侧轨迹」的脚本会静默错配（不会报错）。
    开关 `LS_DEMAND_STACK=1` 可切到原版对象栈语义（建栈固定 id/车型/计划秒、每秒 `pop()` LIFO、
    受阻车带身份顺延到下一秒栈顶），实测能把 id 语义与「计划-实际延迟」分布复现到同形
    （d==0 28.3% vs 原版 31.3%），但**验收零收益**、`veh` 反而更差（44.73→44.618）⇒ 默认关保留
    作对照；完整证据见 `DEV_LOG.md`〈批次 83〉与 `TECH_DEBT.md` 复核关闭表 TD-145。

57. **需求强度 λ 的精度（默认 f64 精确值，原版取 2 位小数；`LS_DEMAND_LAMBDA_2DP=1` 可切）**。
    原版 `Init.java:341-342` 用 `CommonUtils.divideTwoDecimal(volume, duration)`
    （`<RS>\decompiled\…\util\CommonUtils.java:23-26`）= **float 除法 + `DecimalFormat("0.00")`**
    （默认 HALF_EVEN）⇒ λ 被取到 2 位小数。本路网 6 个 `carInput` 的差异：
    438/901 → 0.49（精确 0.48613）、1650/1801 → 0.92（0.91616）、438/911 → 0.48（0.48079）、
    150/901 → 0.17（0.16648）、500/1801 → 0.28（0.27762）、150/911 → 0.16（0.16465）
    ⇒ 期望需求 **+0.4%**（3700 s 实测 +12 辆）。开关 `LS_DEMAND_LAMBDA_2DP=1` 可切到源码口径
    （实现见 `src/sim/demand.rs::demand_lambda`）。**实测未入默认（批次 84）**：7 项仍 **6/7**，
    `veh` 44.73→**44.889**（仍差 0.81），但 `lane_changes` 余量 22→**7**、ramp 9.646→**9.482**
    ⇒ 保真正确却换薄护栏，按「不为凑单一指标牺牲其它护栏」留默认关；完整表见 `DEV_LOG.md`〈批次 84〉。

58. **全部车道不可行驶时：原版抛异常终止仿真，本实现把车顺延**（协议场景可达，默认路网不可达）。
    源码 `VehicleManagement.java:229-246` 的 `getAvailableDepartureLaneDto`：只要**没有任何一条车道**
    是「可用且非应急」（`!isAvailable() || isEmergencyLane()` 全命中）就 `throw new Exception("路段{edgeId}
    没有可以行驶的车道")`；该异常由 `SimulationScene.simulationStep:123-128` 捕获并 `end()` ⇒ **仿真终止**。
    本实现 `try_spawn` 对「无可用出发车道」统一返回 `false`（计入顺延），**不终止**。
    差异只在「用 `setLaneState` 把某条边全部车道关掉」时显形（默认路网 5 条边都有开车道）⇒ 默认轨迹逐字节不变。
    本实现的选择是**有意更安全**（一个协议命令不应打死服务端）；批 86 审计（`DEV_LOG.md`〈批次 86〉）确认后登记。

59. **VSL 控制区的横向覆盖：原版是「edge3 整幅 + 3.5 m × 100 m 上游带」，本实现按 edge/pos 判、上游三车道全宽**。
    源码依据 `VehicleInterface:42-63,:150-171` 与 `LiikeSimVslZoneProvider:44-48`：限速区实际只覆盖
    edge3 整幅与 edge2 **lane3 后段**一条 3.5 m 宽的带；本实现 `build_vsl_zone`/`in_vsl_zone`
    （`src/sim/vsl.rs` 的限速区判据）按 `(edge, pos)` 判、上游按**整条边三车道**全宽。
    绑定（批次 86 只读统计 `runs/b84_default.csv`）：自由流帧 **94,226 vs 源 ≈2.4 万**（约 3.9×）、
    区内容量 196,057 vs 67,529（≥2.9×）。**只压自由流** ⇒ 生效时把主线 lane1/2 也压慢，动作杠杆大于原版。
    **但 `traj_diag` 不调用 VSL ⇒ 7 项轨迹零影响**，收益只可能在 e2e（ADR-11 已拍板维持）⇒ 只登记、不动默认。

60. **缺原版 `rand ∈ [0.99, 1.01]` 的速度乘子（`isSpeedAdjusted` 车步）**。
    源码 `CalculateSpeed.java:53-56` 对全体非自驾车算 `rand`、`:102-105` 在 `isSpeedAdjusted` 分支
    用 `min(rand * nextSpeed, adjustment)`；本实现 ②③ 站只取 `min`。绑定 ≈ **5% vehicle-steps**
    （换道执行期 2157 起手 × 38 帧），幅度 ≤±1%，但引入即**破 `sd = 0`**（需确定性 RNG 且会改默认轨迹）
    ⇒ 登记为有意取舍，不实现。附带记账：`devlog/2026-11-calibration-rounds.md:143` 引该行时漏了 `rand *`
    （全库 grep `0.99`/`Math.random` 零命中），是唯一一处引文与源码不一致。

61. **合流队列收录「已落地下游 0–30 m 的车」——本实现比源码宽**（批次 34 判负，仅补记账）。
    源码 `VehicleFollower.java:110-123` 只收**节点内**车 + 进口车道尾车；本实现 `zipper_constraints`
    （`src/sim/zipper.rs` 的 `zipper_constraints`）额外把「已落地下游 0–30 m」的车也当合流前车。批次 34 探针 F 实测判负
    （`LS_ZIP_APPROACH=0` 等价改写时停车 384→425、merge 11.27→11.05 破护栏）⇒ 保留现状。
    ⚠ 由此 `CODE_WIKI.md` §6.2 里 `LS_ZIP_ZONE` 的「默认 30 = 源码字面」只对**上游半边**成立；
    下游 0–30 m 的收录是本实现的偏离（README 层措辞已订正）。

62. **换道安全闸门前车侧的减速能力取「前车」`maxDecel`（源码取本车）**（单车型零绑定，latent）。
    源码 `LC2013ModelImpl.java:659-681`：仅前车/双车分支的 `max(ego.speed − accel2speed(ego.maxDecel) −
    leader.speed, 10)` 用的是 **ego** 的减速能力，只有「仅后车」分支用目标后车自己的。
    本实现 `is_safe_for_target`（`src/sim/lane_change.rs::is_safe_for_target`）前车侧传的是前车 `maxDecel`。
    本路网 `carInput` 全为单车型（`maxDecel=9.0`）⇒ **两种取法数值恒等、零绑定**；异构车型路网才分叉（<1 m）。

63. **投放初速未按车道限速封顶（源码 `desSpeed=30`）**。源码 `VehicleManagement.java:359-360`
    的 `desSpeed = laneDto.getLane().getSpeed()` 进 `CalculateSpeed:115` 的 `min`；本实现
    `safe_init_speed`（`src/sim/demand.rs::safe_init_speed`）的二分上界是 `max(30, pred.speed)`，投放瞬间可到 33.33。
    频率极低（只在前车 >30 m/s 时），方向不可测 ⇒ 登记不实现（与 #60 同属「速度上限」族）。

64. **需求 / 投放 / 入口层的 6 处 latent 差异（本路网绑定 0，换路网或换 `carInput` 才会显现）**
    （批次 88 第二轮审计 audit-demand，只读）：
    - **连接器相位车被入口判据算作占位**：原版车一进连接器就移出车道表（`UpdateVehicleLocation.java:219`），
      本实现把 transfer 车重键到下游边 + 负 `pos` ⇒ `try_spawn` 的入口占用判据可能把连接器里的车当「同车道前车」。
      本路网需求边 1/5 **没有上游连接器** ⇒ 绑定 0；接上上游连接器的路网会成真缺陷。
      已在改造网证实绑定（prototype）；修复开关 `LS_ENTRY_CLEAR_EXCLUDE_TRANSFER` 已落地但**默认关**（A/B 复核见 `DEV_LOG.md`〈批次 97 复核补记〉与〈批次 107〉：关 LC + 多种子后 road 5 下降仍稳定复现，属真实下游回压而非 RNG 伪影，总注入略降 ⇒ 保持默认关）。
    - **同边多条 `carInput` 的车型表覆盖方向**：原版 `Init.calculateVehicleDistribution` 每条 `carInput` 调 `buildVehicle` 且 `waitActiveVehicle.put(edge,...)` 整边覆盖 ⇒ **最后一条车型表覆盖整边**；本实现默认每条 `carInput` 独立建栈、各用各的车型表，`LS_DEMAND_MERGE_CARINPUT=1` 才复刻源码覆盖语义（**默认关**；批次 107 合成网 A/B 证实绑定与巨大下游效应，见 `DEV_LOG.md`〈批次 107〉）。
    - **入口判据把新车车长硬编码 5.0**（未取车型 `length`）：`LS_ENTRY_CLEAR_TYPE_LEN=1` 改用实际车型 length（**默认关**；批次 107 合成网 A/B + 受控探针证实绑定，见 `DEV_LOG.md`〈批次 107〉）。
    - **`duration.max(1.0)`**：`endTime < startTime` 时原版「不造车」，本实现因夹到 1.0 s 而造 1 桶。
    - **投放车道抽样与换道共用 `Simulator.rng`**（原版四处随机互不共流）：每次投放约 3096 次/跑，
      ⇒ 任何「改变投放次数的开关」都会顺带改变换道抽样序列，**A/B 归因会被污染**（方法论级提醒）。
      **已登记为方法论提醒（批次 101）**：不改代码（迁移独立流会动 G1）；未来 A/B 必须把换道 RNG 序列作为协变量控制。
    - **应急车道未建模 —— 当前登记为「XML 装载不可达」而非 latent 行为差；原「不在范围」定性已于 2026-12-19 取消**（批次 102 只读复核）：
      `emergency` 是 GUI `Lane` 模型的布尔属性（`components/route/Lane.java:63` 的
      `SimpleBooleanProperty emergency`），唯一写入点是收费站编辑器的「是否为应急车道」勾选框
      （`components/tollstation/TollStationUtils.java:301` 的 `lane.setEmergency(newValue)`，同一回调
      顺带把 `{length},S,WHITE;` 写进 `inputLeftLine`/`inputRightLine` —— **这才是**落盘的物理效果）。
      仿真核确实消费它（`simulation/car/dto/LaneDto.java:91/106/110/114/131` 的可用/换道判据、
      `simulation/car/execute/VehicleManagement.java:239` 的落位跳过、
      `simulation/car/entity/Lane.java:58` 从 GUI `Lane` 拷贝），**但该属性从不落盘**：
      路网 XML 读/写两侧都**没有 `emergency` 属性**（`utils/global/XMLUtils.java` 写侧 `:156`、
      读侧 `:431` 只处理 `acceleration`，全文件 `emergency` 零命中），收费站配置
      （`components/tollstation/TollStationService.java:282` 的 `createTollStations`）也只写
      `tsNo/roadNo/laneNo/tsName/location/speed/duration/typeNo`。
      ⇒ 任何**XML 装载的跑**（含原版自己 save→reload）都读回 `isEmergencyLane=false`；
      本实现 `network.rs` 的 `LaneInfo` 不解析该属性正是同构，且仿真核的「当前车道关/应急」闸门已在
      批次 87（TD-150）落地（`lane_open` 只查开闭覆盖层，默认无覆盖层 ⇒ 与 `emergency` 恒 `false` 等价）。
      **判据**：`git grep -n emergency <RS>\decompiled` 里仿真核命中只在 `LaneDto` / `VehicleManagement` /
      仿真实体 `Lane`，落盘路径（`XMLUtils` / `TollStationService`）零命中。
      ⇒ **当前实现登记为「XML 装载不可达」**（当前仅 socket 服务、无 GUI 输入路径，flag 恒 false），不是 latent 行为差、当前无 A/B 意义。
      **2026-12-19 起 GUI 不再作为项目排除项**：若后续补齐 GUI/收费站编辑器，须按原版实现「应急车道」内存属性及仿真核消费路径（见 `PROJECT_REFERENCE.md` §2.0.2 / ADR-12）。

65. **通信 / 统计层 2 处口径差（对 7 项轨迹零影响）**（批次 88 第二轮审计 audit-rsu，只读）：
    - **VSL 目标「变化」不向已在区车重施**：源码 `OBUAppLayer.java:53-58` 每 1 s 广播按「值变化」重施；
      本实现 `vsl_latched` 是布尔、只出区清零 ⇒ 目标从 108 改 60 时已在区车保持旧 latch，靠进出区事件
      （≈0.3–1 s，稀疏时可达数秒）才生效。属**亚秒迟滞**，只在 e2e 可见（ADR-11 已拍板维持）⇒ 只登记。
    - **BSM `speedMs` = 纵向链速**（`src/sim/vsl.rs` 的 `emit_bsms`），原版是位移差分 `hypot(Δx,Δy)/dt`
      （`VehicleDto.java:128-138`）⇒ 换道执行期样本高 1–2%；停驶时两者同为 0，`stop_speed_threshold` 不受影响。
      **批次 90 补全属性集后**：`vxMs/vyMs` = 链速 × `cos/sin(车道纵向角)`、`headingRad` = 折线纵向角
      （多段折线在段交界处是段角、非位移角；连接器内无形状点按首段兜底）⇒ 这 3 项是**近似**，
      与 `speedMs` 同源（`hypot(vx,vy) == speedMs` 恒成立）。

> **M4 的 7 条已知差异逐条处置**（`CONSENSUS.md` §7 的 G1–G7；T-418 AC5）。**逐条给判定**，
> 可观测的登记、不可观测的写明理由；本节不重复 `CODE_WIKI.md` 的数字。
>
> | # | 项 | 性质 | 是否可观测 | 处置 |
> |---|---|---|---|---|
> | G1 | `getAllDataCapturesInfo` 输出恒 `{}` ⇒ **输出判据灵敏度为零** | **原版结构性事实**（两侧同形） | 行为可观测，但**不是差异** | 不登记为差异；作为**测试盲区**登记 `TECH_DEBT.md` TD-59，变异 A/B 结论进 `DEV_LOG.md`〈M4 批次总结〉 |
> | G2 | 跨 `start` 累积不复刻 | 真实行为差异 | **不可观测**（本架构无路网重载） | 见 **#26** + 对拍白名单 `M4A` |
> | G3 | 列表 / JSON 不锁桶序 | 原版实现细节（容量依赖、非契约） | 文本层面可观测 | 见 **#27**：**拒绝复刻**，对拍走集合/语义比 |
> | G4 | 「按几何段切分」不复刻 | **假设 A3 已标为不成立**（T-419 实测：两处边界支不在并集内） | 边界点可观测；边界支已按原版补实现 | 见 **#28** + **#30** |
> | G5 | `vehicleAverageSpeed` 数值不逐位 | 数值差异（车流本身不同轨） | 可观测（比数值即见） | 见 **#29**，判据只断语义区间 + 代数性质 |
> | G6 | 缺必填键不断连接 | **用户裁决 D3** | 可观测 | **已在 #22**，本批只沿用、不新增 |
> | G7 | `proto_util` 与 4 份旧副本并存 | **本仓库内部**不一致（非与原版差异） | 源码层面 | **不属本节**（§4 只记与原版的差异）⇒ 归 `TECH_DEBT.md` TD-51（第一阶段已落） |

> **已对齐（不再列入本清单）**：TD-20「`setSingleVehicleRoute` 对幽灵 id 报成功」曾按假设登记为
> 「可能偏离」（原 `TECH_DEBT.md` 候选，本清单从未收录）。2026-11-28 原版在线探针实测**证伪该假设**：
> 幽灵 id + `["abc"]` 与幽灵 id + `[]` **都**报 `设置车辆路径失败：车辆不存在的车XYZ不在路网中`，
> 真实 id + 同组输入都成功 ⇒ 原版是**先查车、后解析**。本实现已把车辆存在性校验移到 `route_plan`
> 之前（`src/vehicle_api.rs::set_single_vehicle_route`），与 `ChangeVehicleState.setVehicleRoute`
> 同构。证据：`.scratch/td-burndown/evidence/probe-orig.md` §TD-20
> （4 组主例 + 2 条字符串形旁证）；本地复现与门禁记录见 `.scratch/td-burndown/evidence/T-718.md`。

> **已对齐（原已知差异，T-716 关闭）：协议层浮点溢出给 `±9.223372036854776E14`，不是 `null`**。
> 原记载（`TECH_DEBT.md` TD-30）称「`num()` 对非有限中间值落成 JSON `null`，与原版 Gson 输出
> `Infinity` 字面量同属不可用态」——**本次在线探针实测把这一记载两半都推翻了**：原版既没有
> `Infinity` 字面量，也不是不可用态，而是**可复刻的有限大数**。
>
> - **原版实测**（`.scratch/td-burndown/evidence/probe-orig.md` §TD-30）：`speed:1e308` 一步后
>   `{"acceleration":9.223372036854776E14,"lastSpeed":30.0,"position":105.6409,"speed":9.223372036854776E14}`。
> - **机理**（反编译 `Interface/Utils.java:15-19`）：`roundDouble(x,4)` =
>   `(double)Math.round(x*1e4)/1e4`，而 Java `Math.round(±∞) = ±Long.MAX_VALUE`
>   ⇒ `9223372036854775807/1e4` = **`9.223372036854776E14`**；`Math.round(NaN) = 0`。
>   钳制阈值实测落在 `9e14`（不钳）与 `9.3e14`（钳）之间，与该预测一致。
> - **本实现**：`src/java_number.rs` 的 `round_double`（原 `vehicle_api` 私有副本 `round4`，TD-53 已收敛到唯一实现）已按 `Math.round` 规格逐条复刻（有限值
>   `floor(x*1e4+0.5)` / `NaN ⇒ 0` / `±∞ 与越界 ⇒ ±Long.MAX_VALUE`），`speed`、`acceleration`
>   及所有数值属性同走 `num()`，`position` 等同一 `roundDouble` 家族量一并一致。
> - **因此本项不再是已知差异**（协议序列化层已与原版逐字对齐）；`G1` 轨迹哈希不变
>   （`round4` 只作用于序列化，不入轨迹 CSV）。

> **已对齐（原已知差异，T-719 关闭 TD-22）：冻结车（原版 `moved`）**接受**速度写入，但**不位移**。
> 原记载（`TECH_DEBT.md` TD-22）称「冻结车接受写入返回成功、内核拒绝生效 ⇒ 响应与状态不一致，
> 规格未定义」。该票曾被按「原版 `setMoved` 后速度循环同样跳过 ⇒ 两侧形态一致」CLOSE ——
> **该关闭理由被在线实测推翻**：
>
> - **原版实测**（`.scratch/td-burndown/evidence/T-719-probe.md` §1，整行逐字）：
>   moved + `setSingleVehicleSpeed(5.0)` ⇒ `step1 {"acceleration":-250.0,"lastSpeed":30.0,`
>   `"position":73.4443,"speed":5.0}` —— 速度**生效**（`(5−30)/0.1 = −250.0`），`position`
>   **一字不动**；其后 5 步 `speed` 黏在 5.0、`acceleration` 恒 0.0；再写 8.0 仍生效。
>   `setSingleVehicleAcceleration(2.0)` ⇒ `step1 speed = 30.2`（§4）；`setSingleVehicleMaxSpeed(10.0)`
>   ⇒ `maxSpeed` 属性即时可读且 `speed` 不被回溯钳制（§5）。
> - **机理**：moved 车跳过的是「算 `nextSpeed`」与「推进位移」两件事；
>   `VehicleFollower.mainVehicleFollower` 的落地段（`lastSpeed/speed/acceleration`）对**所有**
>   active 车照跑，`nextSpeed` 因此黏在最后一次写入值（从未写过 ⇒ 黏住冻结前速度）。
> - **本实现**：`src/sim/chain.rs::evaluate_speed_chain` 的冻结分支改为「消费 `inject_next_speed` 并刷新
>   `last_speed/speed/accel`，但不插入 `next_speed` ⇒ 位移循环跳过」，与实测同构。
>   **这是源码事实，不开 `LS_*` 开关**；默认构建无冻结车（只有 `moveSingleVehicle` 会置位）
>   ⇒ `G1` 轨迹逐字节不变。
> - **对照组**（同探针 §7）：**未 moved** 的自然车同样写入后，`speed` 生效**且**按速度位移
>   （`step1` 位移 +0.5 m）⇒ moved / 未 moved 的唯一分叉点就是「是否位移」。
