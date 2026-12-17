# 已知差异明细（`PROJECT_REFERENCE.md` §4 的完整条目）

> 2026-12-10 自 `PROJECT_REFERENCE.md` §4 分卷而来，**条目正文逐字保留、编号 #1–#54 不变**；
> **批次 76 追加 #55**（换道横向完成阈值）；**批次 83 追加 #56**（自然投放车 id 语义）；
> **批次 84 追加 #57**（需求强度 λ 的精度）；**批次 86 追加 #58–#63**（全道不可行驶终止、VSL 区宽度、
> `rand` 乘子、合流队列下游收录、安全闸门减速取源、投放初速封顶）；**批次 89 追加 #64–#65**
> （需求/投放 6 处 latent、通信/统计 2 处口径差）。
> 索引（编号 + 标题）留在 `PROJECT_REFERENCE.md` §4；本文件是详情，按 `#N` 或关键词检索。
> 代码与文档里的「`PROJECT_REFERENCE.md` §4 #N」引用以 §4 索引表的编号为准。

按对保真度的影响排序：

1. **停车机理不同：原版「合流点短停 1 s」，本实现「提前 20–80 m 短停 ~0.5 s」**。
   原版 RSU 圈内停车样本 0.129、停车事件 493，**全部**发生在 edge 3 最后 10 m
   （已驶入连接器 3–6 m 处）、停驶恰 1.0 s；本实现 0.037 / 384，位置在 edge 3 内侧、每次 ~0.5 s。
   两者奖励值可以撞在一起（本实现用拥堵惩罚换停车惩罚），但作为 RL 环境，
   **停车/走停波是训练信号的重要来源**。
   **已结案**：原版停车全部来自 `VehicleFollower.zipperMergeVehicles`——两条 3→4 连接器
   按「到合流点剩余距离」排队，跟车方要留 `半车长5 + zipper5 + minGap2.5`。
   本实现**同一机制也在**，但用的是 12.5 m（多叠一层 `min_gap_extra=5`），
   且两条连接器同时有车的概率更低，所以停车少而短。证据链见 `DEV_LOG.md` 第 5 轮 5.9。
   **批次 51B 把这条「多算 5 m」的后果量化并封口**：用既有开关把净间距调回源码等价的 7.5 m
   （`LS_ZIP_KRAUSS_EXTRA=0` 与 `LS_ZIP_GAP=0` 两条独立路径，**流量**互证差 0.8%——另两项只作同向参考），
   edge3 末端（`pos≥82`，**含不在合流组的车道 3-1**，其停驶样本占 7.2%，剔掉后 10.2%）停驶占比
   **7.6% → 0.2%**、停车事件 **427 → 14**。⇒ 这批停驶由**合流约束的严格度**制造，**多算的 5 m 是其中一个
   充分杠杆**（不是唯一来源：`LS_ZIP_APPROACH=0` 在批次 30/33/39 给出同型指纹），也不是物理排队。
   但同一改动让在网车数与换道次数出带 ⇒ 验收 3/7 不变、只换了带内三项。
   同一批还否证了「缺口在合流产能」（通关率 99.6% vs 99.8%、edge4 两侧零停驶）。
   详见 `DEV_LOG.md`〈批次 51A〉〈批次 51B〉。
   **连接器侧落点已排除（T-002d，2026-12-09）**：三个连接器诊断计数器（`conn_adm_sub_tenth` /
   `conn_follow_sub_tenth` / `conn_hold_trigger`）实测**全 0**——整轮没有任何一辆真在连接器内的车
   速度终值 <0.1，连接器内是自由流、无 halting dwell 源；`zipper` 站（票 1，`zip_cap_sub_tenth` 仅 3.7%）
   亦已排除。⇒ halting 缺口的落点**不在速度链 ⓪–⑧ 的连接器侧**，在**非速度链**
   （连接器内生成/移除时序、dwell 采样相位、或「原版 1.00 s 整停 vs 本实现碎片浅停」的测量口径差）。
   **非速度链三线已全部结案（2026-12-09）**——只有线 A 命中，B/C 双排除：
   - **线 B（采样口径）排除**：`rsu_mean_halting` 对两侧都由**同一个** `tools/flow_compare.py` 的
     `analyse()` 算出（判据 `sp<0.1`、分母 `len(series)`、speed 来源三项逐字节相同）；
     两侧 CSV 均带原生 `speed` 列、同 0.1 s 步长 ⇒ 不存在两套采样器，缺口是**真实速度数据差**。
     附带发现：原版 Java 自有 `VehicleStatistics.vehicleLastStepHaltingNumberStatistics` 有 `n=2n+1`
     累加 bug，但只影响 API 属性 `haltingNumber`，与本指标无关。
   - **线 C（连接器存活步数）排除**：本实现连接器内存活 mean 47.9 步（≈4.8 s）、原版 54.2 步，
     **两侧均无一辆 <5 步（0.0%）**——「窗口太短采不到」前提在数据上不成立。
     本实现采样覆盖反而更靠下游（记到 pos≈0 合流点），均值差来自原版起步更早，非本实现过早移除。
   - **线 A（dwell 时长分布）命中——这是缺口主因**：本实现 edge3 本体 halting 事件 **384** 次
     （与既有「0.037/384」逐字吻合，交叉验证口径正确），步数分布 **p50=3 / mean=3.57 步（≈0.36 s）**，
     **<5 步占 64.8%**（按「连续≥5 步才入 halting 口径」这些不入分子）、**=10 步（原版整步停）仅 0.3%**；
     够口径（≥5 步）事件仅 135 个、中位 6.22 步，仍短于原版 10 步。
     **关键归因**：事件**总数**两侧接近（384 vs 493，差 22%），缺口来自**单次 dwell 时长**
     （0.36 s vs 1.0 s，约 2.8 倍）——本实现的**物理 dwell 确实更短**，不是统计口径把它算小了。
     注（**已订正，见线 F**）：原版 dwell **可**从 CSV 提取——不在 edge3 本体（该处 min speed
     1.154 m/s、零个 `<0.1`），而在 **is_transfer 连接器段**（该段 speed 降到 0，同判据扫出
     493 事件、88.4% =10 步）；线 A 当时只看 edge3 本体故误判「不可提取」，线 F 已证两侧可同判据对照。
   - **量化证据**：`.scratch/diag-nonchain/` 下 `line-a-dwell.md`（线 A）/ `line-b-sampling.md`（线 B）/
     `line-c-survival.md`（线 C）/ `line-d-concurrency.md`（线 D）/ `line-e-mingap.md`（线 E）/
     `line-f-speedcurve.md`（线 F）。
   - **下游结论**：dwell 短是**结果**非可独立拧的旋钮。原设想的两个上游救济方向已**双双否证**
     （2026-12-09，线 D + 线 E）：
     - **「连接器低并发 ⇒ 点一下就过」否证（线 D）**：本实现连接器并发并不比原版低——
       `P(连接器内≥2车)` 89.20% vs 90.55%（比 0.99x）、`P(≥2条连接器各有车)` 85.06% vs 88.28%，
       两侧都长期高并发排队。合流区**不缺让行机会**。附带更正：汇入区实为 3（本）/4（原）条连接器，
       非原设想的「两条 3→4」（edge 命名两侧相反，本记下游 / 原记上游）。
     - **「下调 `min_gap_extra` 抬 halting」否证（线 E）**：它是**多职责**标定补偿（6 消费点 4 生效：
       跟驰/位置跟驰聚合点/zipper 站/换道让行），halting dwell 只由 zipper 站一处决定；
       历史扫描已穷尽（0/2.5/3.5/4.0/5.0），**下调抬 halting 的唯一历史点（mge2.5，0.070）
       同时破 merge（→9.89）+ ramp（→8.03）两护栏**，且 halting 抬升伴随 stops 飙到 620、
       在网 49.0——来自**「更堵」而非「dwell 更长」**，与线 A 已证的 dwell 短机理**不同源**；
       反向的 `LS_ZIP_KRAUSS_EXTRA=0` 反而把 halting 压到 0.001（救济方向本身反了）。
   - **根因钉死（六线汇流，线 F 三段拆解）**：合流区不缺并发（D）、不缺连接器存活窗口（C）、
     非采样口径（B）、非 min_gap_extra 可调（E），dwell 短（A）的动力学环节已由线 F 定位——
     把每个 halting 事件切成**减速/保持/起步三段**，两侧对照：**减速段逐点重合**（p50 都 2 步、
     mean 2.35 vs 2.39、run 前最低速 0.520 vs 0.492 m/s，rel −6→−1 曲线每步差 <0.05 m/s ⇒
     刹得一样深一样早）；**起步段完全相同**（从 `<0.1` 回 `>2.0` 都是 1 步 ⇒ 起步动力学无差）；
     **唯一差异在保持段——本实现 3.57 步（0.36 s）vs 原版 9.67 步（1.0 s），差 2.7 倍**。
     曲线看：本实现车 rel 1 起 p90 就抬到 0.60（停稳 1 步内开始蠕行），原版 rel 1–9 钉死 0.000、
     rel 10 才起步。⇒ **排除「刹车参数」与「起步加速度」，差在「停稳后的放行时机 / 让行保持判据」**
     ——本实现车停稳后约 0.3 s 就判得「可走」蠕行，原版按满 1.0 s。可拧旋钮在「让行保持判据」
     （停稳后强制最短保持时长），**非下调 `min_gap_extra`**（线 E 已证破护栏/机理不同源）；
     任何机理改动必重跑全部 7 项（AGENTS §1，merge/ramp 余量极薄）。**不推荐**用测量口径凑 halting
     （诊断已证物理 dwell 确实更短，靠口径掩盖会破坏 halting 作为「走停波训练信号」的语义）。
    - **「加停稳保持开关」需先证否（线 G 代码定位，机制层修正线 F）**：线 F 定位的「放行时机」在
      机制上落点是速度链 ④ 站 `cap_zip`（`sim/zipper.rs::cap_zip`，批次 126 / T-126B 搬入）——**纯 gap 判据、无任何停稳保持状态**
      （`Vehicle` 结构无停稳时刻/步数字段）。关键：**原版 `zipperMergeVehicles`（`:88-161`）与本实现
      同构**，也是纯 gap 判据、无计时器/步数计数——**原版那 1.0 s 是「gap 判据 + 前车起步动力学」
      的隐式涌现，不是显式按住**。⇒ 硬加「停稳保持 N 步」是**新增一个原版不存在的机制**、
      不是补回原版机制，即使 N=10 凑对 halting 也可能是「错误机理凑对指标」。
      **开此开关前必先证否「真实差异是否真在本判据」**：若两侧判据同构、动力学又一致（线 F），
      dwell 差异更可能来自 ① 前车起步/让开速率、② `zip_extra_gap`/`min_gap_extra` 两处标定余量
      与原版 `5.0`/`2.5` 的**等效性**（本实现总安全余量 `min_gap2.5+min_gap_extra5=7.5`
      vs 原版 `5.0硬编码+minGap2.5=7.5`——数字巧合但组成路径不同，需逐项对齐）、
      ③ 队列收录/排序口径的细微差。次要风险：开关直动 merge 机理，`merge+0.07/ramp+0.47`
      余量极薄，必重跑 7 项。
    - **「前车让开更快」否证 + 根因钉到 gap 阈值（线 H）**：线 G 留下的三候选之一「本实现前车让开更快
      ⇒ 后车 gap 张开快 ⇒ 3 步就够」**被否证**——队头车起步后 5 步位移速率本 0.331 vs 原 0.350 m/步
      （本侧**略慢 ~5%**，方向反了），起步动力学两侧逐点重合（原版是确定性恒加速直线、每步 +0.7 m/s，
      本侧同形但每点略低 ~5%）。⇒ 排除法闭环：减速段（F）、起步段（F/H）、前车让开速率（H）两侧全一致，
      **唯一系统性差异是后车保持段（3.57 vs 9.67 步）**，而判据同构（G）⇒ 根因锁定为
      **「后车在多小的 gap 下被判可蠕行」的 gap 阈值计算**。附带钉死几何落点差：本实现让行在 edge3
      **本体**（合流点上游）、原版在 edge3-transfer **连接器内**，说明两侧「收录进 zipper 的空间范围」
      口径不同（本 `ZIP_APPROACH_ZONE` vs 原 `travelPosRe < 30−connLen`）——是 gap 阈值之外的
      **第二候选根因**。正确救济在 gap 阈值侧 / 收录范围侧，**不在「给后车加保持计时器」**
      （那是用「按时间」遮盖「阈值偏松」，机理不同源）。
    - **【capstone 反转】「阈值偏松」归因被纠正，真因在收录范围/队列放行（线 I）**：逐项复刻两侧放行
      扣减链，**推翻 F/G/H 的「阈值偏松」框架**——原版 `followSpeed` 内减的 `minGap` 是 **XML 车型属性
      `=2.5`**（非硬常量 5；`VehicleTypeManagement:35`←`vehicleProperty.getMinGap()`，本侧 `network.rs:546`
      同源），于是净扣减 **原 7.5m（zipper 5+minGap 2.5）vs 本 12.5m（zip_extra 5+min_gap 2.5+
      min_gap_extra 5），本侧严 5.0m（恰=min_gap_extra）**；后车放行所需净 spacing **原≈12.8m vs
      本≈17.8m**，vsafe 曲线本侧整体右移 5m（spacing=17.5 时原 vsafe=2.40、本=0）。
      ⇒ **本侧阈值反而更严，单看阈值本侧 dwell 应更长，实测却更短（3.57 vs 9.67 步）**
      ⇒ **gap 阈值大小不是 dwell 时长的决定量**（`min_gap_extra` zipper 加严与观察反方向，
      与线 E「`LS_ZIP_KRAUSS_EXTRA=0` 反把 halting 压到 0.001」同向印证）。
      **真因 = 收录范围/几何落点 + 队列放行机制**：本 `ZIP_APPROACH_ZONE=30`（`sim.rs` 的 `ZIP_APPROACH_ZONE` 常量与 zipper 站消费点）
      把 edge3 本体进口 30m 内的车纳入队列、**在合流点上游就按停并计 halting**；原版只收
      已上连接器/到合流点<30m（`VehicleFollower:120`），后车在连接器内被真实瓶颈（停驶起点
      `transferPos 3.2–5.5m`、恒 1.00s）压更久。后车「何时被放行」由**前车出收录窗/队列前移**主导，
      非 gap 开到阈值。**救济含义：不要调阈值（方向反 + 破护栏）；dwell 缺口若立项应指向
      收录范围/队列放行机制（`ZIP_APPROACH_ZONE` 收录窗、连接器准入、前车出窗转常规跟驰时机），
      且必重跑全部 7 项（merge/ramp 余量极薄）。** 保留：CSV 佐证未读出干净 spacing-at-release
      （`x,y` 混连接器负 pos，不可当里程读），「放行环节具体贡献」需同口径剔样重读或交线 H 几何切分。

- **【2026-12-11 批次 30】成对救济（收录范围 × 连接器准入）已实测判负（F2）**：两个旋钮都已是 `LS_*`（`LS_ZIP_APPROACH` 默认 30 / `LS_CONN_GAP` 默认 0），故**零源码改动**跑 8 格矩阵（`{30,0} × {0,3,5,8}`）。
  ① **`LS_CONN_GAP` 零效果**：6 个 `>0` 格 `conn_blocked` 全 **0**，且 `gap3/5/8` 与 `gap0` 产物 **SHA256 完全相同**（zap30 组四份 = G1 `5B3D9D77…`，见 `PROJECT_REFERENCE` §2.3；zap0 组四份同 `002251DF…`）⇒ **打开准入站也没有一辆车被压**。`conn_adm_sub_tenth` **不算第二条证据**（`sim.rs:2576` 它只在 `conn_blocked>0` 后自增、构造上恒随之为 0）。该站零触发的机理（连接器长约 30 m，后车到路段末端时前车尾部已越过 3–8 m 阈值 ⇒ `tail >= conn_entry_clear` 恒成立 ⇒ 恒 `return None`）是**从 `conn_blocked=0` 反推的推测**，`tail` 分布未实测。要触发需阈值接近连接器长度，那就不是「准入」而是「驻留」语义（`LS_CONN_HOLD` 已实测形状不对）。
  ② **8 格 halting 全不进带**（最高 = 默认 0.043），切 `LS_ZIP_APPROACH 30→0` 虽换回 merge(11.086→11.477)/inject(0.616→0.626) 两项 ✗→✓，但 **stop_events 410→35 崩塌 + halting 0.043→0**，归一化误差 4.90→12.53 净亏。与 2026-11-25 旧实测（RSU 停车 0.027→0.001）同向。
  ⇒ **真因不在「入口准入阈值」这一层**（适用域）：本次只扫了 `conn_entry_clear` 一个旋钮 × 2 个 zip 值 ⇒ 否证的**仅是「入口准入阈值」层**；**「连接器内物理空间竞争 / 队列放行时机」完全未测、保持未否证**。要复现原版那个「连接器内 1.00 s 整停」，得重建**连接器内部的物理空间竞争**（原版把跨节点建成真实空间，两条 3→4 连接器按 `transferPos` 排队、互相挤压），那是大机理改动，且历史已示「照抄 zipper 源码口径反而离原版更远」。
  ③ **halting 与 stop_events 是同一批上游停车事件的两面**：唯一能动 halting 的旋钮一动就把 stop_events 打崩 ⇒ 抬一个必动另一个，印证本文件 #2「在网车辆数偏低 + RSU 停车偏低同源」。
  证据 `.scratch/halting-zipconn-matrix/evidence/A.md`（8 行 × 7 项表 + 3 诊断计数器 + 每份 CSV 字节数）；叙述见 `DEV_LOG.md`〈批次 30〉。

- **【2026-12-11 批次 33】队列落点已定位（结构与包络两段），「放行时机」从推测降为已量化差异**。
  本批零源码改动，用双侧轨迹剖面（`.scratch/b33-conn-queue/scripts/`，票 A 独立复算）+ 2×2 开关网格
  （`LS_ZIP_APPROACH{30,0} × LS_ZIP_KRAUSS_EXTRA{未设,0}`，默认格逐字节 = G1）把上一段留的
  「连接器内物理空间竞争 / 队列放行时机」拆成两段分别量化：

  1. **队列落点在连接器内 vs 连接器上游一跳（结构）**。源码事实（本批首次钉住）：
     ① `Init.java:220-221` 把连接器登记进 `fromConnections.get(toEdge).get(toLane)`——zipper 组**按下游建**，
     两条 3→4 连接器 → 组大小 2 ⇒ 合流确实由 zipper 仲裁（「原版没有合流仲裁」的读法是错的）；
     ② `VehicleFollower.java:120` 对**进口车道候选**用 `travelPosRe < 30.0 − connection.getLength()`，
     本路网 3→4 两条连接器长 **30.07 / 30.29** ⇒ 阈值 **−0.07 / −0.29**（`travelPosRe ≥ 0` ⇒ **恒不成立**），
     连接器内候选（`:110-118`）**无距离过滤**
     ⇒ 原版合流队列 = 只在连接器内。本实现用 `ZIP_APPROACH_ZONE = 30`（标定项）多收了进口 30 m。
     实测：本实现连接器占用 **0.639**（两条合记）、同连接器 ≥2 辆 **0.0000%**、连接器内 halting **0/143,923**、
     停点全在进口路段末端（两条 3→4 进口 lane 的 `pos` p50 **89.14**，路段长 112.34）；原版占用 **1.428**、同连接器 ≥2 辆 **5.19%/10.35%**、
     连接器内 493 次停驶、停点 `transferPos` p50 **4.16**。把收录口径切到源码字面（`ap0`）后
     占用 **1.265**、穿越 **14.5→27.5 步**（原版 26.3/38.1）——**结构对上了**。
     ⚠ **口径差必须随数字一起读**：1.265 / 27.5 是**两条连接器合记**（本实现连接器车记下游 `(4,2)`，两条共用该键），
     26.3 / 38.1 是原版**分 lane**（记上游 `(3,2)`/`(3,3)`）——两列粒度不同，不是同一量；
     `ap0` 合记 1.265 vs 原版合记 1.428 才是同粒度（同连接器 ≥2 辆：`ap0` 44.5% vs 原版合记 50.9%）。
  2. **停驶包络被压缩且右移（放行侧）**。按合并序间距（到合流点距离之差）量停驶段两端：原版在**很紧**的间距下
     就停车、要等到**很松**才放行（包络近 10 m、p50 10 步）；`ap0` 则**更晚才停、更早就起步**（包络约 1.3 m、
     p50 1 步）。⇒ 本实现既不肯让车贴到那么近，也不肯让它等那么久。
     这一段**不是**收录范围问题（`ap0` 已排除），也**不是**「加停稳保持计时器」（线 G 已否证原版无此机制），
     而是跟随/放行判据侧的**量**。**本批只量化、未定位到算子**；下一批最小判据 = 用 `follow_speed`
     在实测 (gap, v_lead) 点上与原版 Krauss 定点对拍（TD-117 已证明该手法能一次分清「公式差 / 状态差」）。
  3. **halting 缺口是乘法而非加法**：两侧的「停车次数比」与「平均停驶时长比」相乘，正好等于实测的 halting 比
     ⇒ 要进带，**样本数**与**时长**必须同时到位，「把停车搬进连接器」与「时长做到 ~10 步」缺一不可。
     ⇒ **数值（起停/放行间距、包络宽、时长分布、样本数、进带所需样本量）唯一处 = `DEV_LOG.md`〈批次 33〉§4 / §4.1**；
     本节只留结论与判据，不复抄数字（本批已因双写抄错过一次：把 `−0.07/−0.29` 写成 `9.68`）。
  4. **`findPredVehicle` 的进口→连接器尾车支路：疑点判负（结构上不缺）**——本实现有且默认**启用**
     （`src/sim/lane_index.rs::lookahead_leader`；`LS_IGNORE_CONN_LEADER` 未设 = 启用，默认即开）。
     即「本实现看不见连接器尾车所以要补支路」这个猜想**不成立**；剩余差异在 2、3 两段，不在链路缺失。
     （spec 修订日志、`DEV_LOG.md`〈批次 33〉否证清单 #1、`TO-TICKETS.md` 批次 33 三处同源登记。）

  **对上一段表述的订正（保留原表述以便追溯）**：上一段写「要复现原版那个 1.00 s 整停，得重建**连接器内部的
  物理空间竞争**（原版把跨节点建成真实空间，两条 3→4 连接器按 `transferPos` 排队、互相挤压）……那是大机理改动」。
  改判为：**「把队列搬进连接器」这一步已经是现成开关**（`LS_ZIP_APPROACH=0`，零源码改动即可），
  真正的未知量只剩**停驶包络那 10.3 m / 10 步**；而在拿到包络之前翻默认会把 `stop_events` 打到 **35**
  （`ap0` 实测 410→35），故 `LS_ZIP_APPROACH` 默认值本批**不动**。

  **指标数陷阱（写给下一次）**：`ap0` / `kz0` / `ap0_kz0` 的 ✓ 项数（3/8）**高于**默认（2/8），
  但那是拿 `stop_events` 410→35/9/12 换来的——原版是 493 次**连接器内**停车，35 次不是「更接近原版」。
  ⇒ 判据必须逐项看语义，不能看 ✓ 计数。同时这条**下调了本实现那 410 次停车作为机理证据的分量**：
  `ap0` 下只剩 35 次，说明 410 基本是 `min_gap_extra`+`ZIP_APPROACH_ZONE` 两个标定项的产物。
  ⚠ **边界**：这是下调证据分量，**不是建议撤销 `PROJECT_REFERENCE.md` §2.2 的那个 ✓**——验收表本批未动，
  撤销与否留给验收批决定。
  叙述与完整表见 `DEV_LOG.md`〈批次 33〉；候选登记 `TECH_DEBT.md` TD-124（数值只留 DEV_LOG 一处，此处不复抄）。

- **【2026-12-11 批次 34】`follow_speed` 定点对拍：公式差判负，缺口改判为「原版有一套把速度压到精确 0 的机制、本实现没有、且该机制未定位」**。
  本批零源码改动（`.scratch/b34-followspeed-para/`，票 A 独立复算），执行批次 33 交接的「唯一推荐路径」——
  把两侧 Krauss 移植成纯 Python，在**实测 `(gap, v_lead)` 点**上逐点对拍。结果分三层：

  1. **公式差（H1）判负**：同一 `(gap, v_lead)` 点两侧 vsafe 几乎处处相等（`ap0` 33/33、`ap0_kz0` 11/11 全等；
     原版 493 段里 348 相等、145 个差异方向单一且由 gap 余量口径造成）。本路网 6 个 `carInput` 全是
     `className="家用小轿车"` ⇒ 原版 `KraussModelImpl.followSpeed:58-77` 的**自动驾驶分支恒不触发**
     （最初「缺自动驾驶分支」假设当场判负）。⇒ **Krauss 公式本身不是缺口来源**。
  2. **原版 1 s 停驶的形态 = 速度被压到精确 0 并保持**（探针 E，无公式依赖）：493 段停驶里 **98.80% 的步
     speed 精确 = 0.0**、**493/493 段 `transferPos` 全程冻结**（4767/4767 步零推进）。且两道 vsafe
     （主循环 `findPredVehicle` 那道 + zipper 那道）在停驶段内**早早允许 ≥0.7 m/s**
     （主循环 493/493 第 0 步即允许；zipper 355/493 第 0 步、其余 ≤5 步），**0/493 全程被压**。
     因果链闭合：`UpdateVehicleLocation:66` `longitudinal = speed·dt` ⇒ **speed=0 ⇒ 位置零推进**（无独立冻结机制）。
  3. **本实现 `ap0` 连接器内车以 ~20 m/s 自由流通过、根本不排队**（0/143,923 halting），33 段 1 步停
     是 vmax 放行（33/33 首停步 vsafe 已 ≥0.1）、非 vsafe 压停。本实现 zipper 结构（两道 vsafe、成员集、排序）
     **与原版同构**——`conn_leader` 复刻 `findPredVehicle` transfer 分支、`cap_zip` 复刻 zipper 那道；
     「多收下游车撑大 gap」也判负（0/33 停驶段前车是下游车）。

  **本批的部分失败（如实登记）**：**没有**把「原版速度被压到精确 0」的算子定位到源码。用轨迹侧 gap 复算的
  两侧 vsafe 都 ≥0.7、与实测恒 0.0 矛盾 ⇒ 压 0 的机制**不在 Krauss vsafe 公式里**、也不在已对拍的
  gap/成员集口径里。已排除：自动驾驶分支、缺尾车链路、下游车撑 gap、公式算子差。
  **下一批落点（未验证）**：定位「原版连接器内 speed 被压到精确 0」的 `nextSpeed=0` 写入点——优先查
  `CalculateSpeed.calculateSpeed` transfer 分支的 `speedLimit` 传递、`VehicleFollower:157`
  `min(nextSpeed, getNextSpeed())` 里 `getNextSpeed()` 是否为上一步遗留 0、以及 zipper `gap` 变量的
  `transferPosRe` 基坐标系（与我用 `connLen−transferPos` 复算的进度差可能有差）。
  判据：指出具体写入点 + 用一次单点实验证明本实现在同状态下也会给 0。**先决不成立时 halting 预测不得兑现**。
  数值唯一处 = `DEV_LOG.md`〈批次 34〉；候选 `TECH_DEBT.md` TD-124 状态更新。

- **【2026-12-11 批次 35】「速度压 0」算子定位：4 条新否证，缺口进一步缩窄到「运行时 gap < 离线观测 gap」**。
  本批零源码改动（`.scratch/b35-speedzero-writer/`），探针 G–L 六连逐条否证候选算子。
  **⚠ 流程偏差（如实登记）**：探索性测量先于 spec 落盘，spec 事后补写（批次 33 教训再次违反）。

  1. **新增排除 4 条**：
     ① **减法顺序差判负**（探针 H）：orig（外先减 5+内减 minGap 2.5）与 kz0（内减 minGap+5）的 `gap_brake`
        **同为 −1.367**、vsafe 同为 0 ⇒ **数学等价**，批次 34 暗示的「减法顺序差」不成立；
     ② **下游车道首车判负**（探针 J）：停驶起点下游 (4,2) 首车 gap2pred 均值 **26m**、车速 **14.7** ⇒ **0/493 压住**；
     ③ **`speedAdjustment` 判负**：只由 `LC2013ModelImpl` 写入，连接器内车（isTransfer）不换道 ⇒ **不可达**；
     ④ **`findStopLine` 三支路判负**：红灯支路（node2 全绿）/ type-9 路段支路（edge4 **typeId=1≠9**、lane **typeNo=0**）/
        短路段支路（edge4 长 **300m>33.33**）全不触发 ⇒ **`haveStopLine=false`**。
  2. **关键新事实（探针 K/L）**：10 步 dwell 里 **304/436（70%）两条 vsafe 都不压**（vsafe 只解释 28%）；
     停驶前减速签名 **2.05→1.25→0.45→0.00**（每步降 ~0.8 = a≈8 m/s²），
     zip-held（132）与 neither（304）两组**毫无区分度**（t0-3 均值都 2.047）⇒ **驱动机制同为 Krauss 钳位**
     （`max(min(vsafe, speed−MAX_DECEL·dt), speed−EMERGENCY_DECEL·dt)`），dwell 内精确 0.0 100%、释放瞬跳 0.00→0.70。
  3. **缩窄后落点 = 运行时 gap < 离线观测 gap**：离线复算 vsafe≥0.7 与实测恒 0.0 的矛盾，唯一解释是
     控制器运行时用的 gap 比轨迹侧复算的小 ⇒ 运行时 vsafe 真的掉到 0 触发钳位。可能成因：控制器锁定的前车
     在观测时刻已离开连接器（离线按观测时刻看它已不在 transfer 故漏掉）。
     下一批判据：指出 gap 计算差异点 + 单点实验证明运行时 vsafe=0 而离线 ≥0.7。**先决不成立时 halting 预测不得兑现**。
     数值唯一处 = `DEV_LOG.md`〈批次 35〉；候选 `TECH_DEBT.md` TD-124 进一步缩窄。

- **【2026-12-11 批次 36】halting 缺口根因定位成功：`PedestrianYieldAdvisorImpl` 停稳保持计时器（非 gap 机制）**。
  本批零源码改动（`.scratch/b36-runtime-gap/`），**先写 spec 再测量**（批次 33/35 教训兑现）。

  1. **否证 H1（跨 lane gap）**：`Connection.java`（`simulation/car/entity/`）**未重写 `equals`/`hashCode`**
     ⇒ `Objects.equals(nextConnection)` 是**引用相等** ⇒ 两条 lane 的 `(3,2)→(4,2)`/`(3,3)→(4,2)` 是**不同对象**
     ⇒ `findPredVehicle` transfer 分支（`VehicleDto:203`）**只匹配同 lane，跨 lane 不可达**。
     ⇒ 主循环 vsafe 只看得见同 lane 前车；zipper 是**唯一跨 lane 机制**。探针 P 决定性否证：
     **304/436（70%）的 10 步 dwell，zipper vsafe 全程 0.7 却停满**（zip-held 组每段也只压 1–5 步）⇒
     标准 gap 机制（Krauss/主循环/zipper/下游/停车线/speedAdjustment）**全部不持有它**，落点不是 gap。
  2. **根因 = 停稳保持计时器**：`VehicleFollower.mainVehicleFollower()` 速度链顺序
     `:43 calculateSpeed`（Krauss）→ `:45 zipper` → `:46 yieldToPedestrians()`（**advisor 最后一环**）→ `:56` 落成 speed。
     `yieldToPedestrians:79-85` 调 `advisor.advise()` 后 `setNextSpeed(max(0,cap))` **最终覆写** nextSpeed。
     `PedestrianYieldAdvisorImpl.advise():34-42`：车速降到 ~0 后 `pedStoppedFrameCount` 逐帧累加，
     **`stopped ∈ [1,9]` 期间恒返 `0.0`** ⇒ `setNextSpeed(max(0,0))=0` **钉死 0**（压过 Krauss/zipper 的 0.7）；
     达 10 落穿到行人逻辑 ⇒ 经 `clearFrameCount<5` 后返回 vsafe ⇒ **0.00→0.70 释放**。
     关键性质：`stopped<10` 检查在行人 prescreen **之前**，**零行人也触发**；对全体车（含连接器车）生效。
  3. **三条前提全证实**：① advisor 必注册（`Simulation:140`）；② 步序 `Director:58-59` VehicleFollower 先于位移；
     ③ dwell **436/493 恰 10 步**（22 段 1 步、35 段 11 步）= 减速到 0 的 1 步 + 保持 9 步，与 `stopped<10` **完全吻合**
     （gap 机制的 dwell 长度应随 gap 连续变化，不会集中在 10）。Falsify：22 段 1 步 dwell = 短暂 gap 停顿
     （`view.getV()` 中途 >1e-6 重置计时器），两类机制共存，异常可解释。
  4. **批次 37 已复刻该计时器**：`Vehicle.ped_stopped_frame_count` 按步前速度逐帧更新，1..9 帧覆写 `next_speed=0`，第 10 帧落穿；自然投放 hold 仍进入，controlled/frozen 旁路；不新增开关。轨迹绑定为 427 段 edge3 停驶、中位 10 步，完整指标未整体改善，详见 `DEV_LOG.md`〈批次 37〉。
  5. **批次 37 结论**：源码事实落地且机制绑定；halting 0.131 仍略高于 0.13 上界，坡道/合流速度与注入率出带。TD-124 已消费；本条保留为行为差异的历史说明。

2. **在网车辆数偏低 9%（44.00 vs 48.65）、RSU 停车样本偏低 3.5 倍（0.037 vs 0.129）**。
   两者同源：两侧**基本图形状不同**（同密度下本实现更快、同速度下更稀），
   两个标定余量也无法同时对上密度和速度（见 §3.1、§3.2）。
   第 6 轮把「为什么同密度下更稀」定位到**拥堵位置换位**；第 7 轮初步缩到「无目标换道」，
   但 T-001a 的计数器拆分与 T-001c 的记账纠正证明那是一次**归属错误**——换道瓶颈在
   合流走廊的间隙/安全判定，不在目标车道选择（归因过程见 `DEV_LOG.md` 的 T-001a / T-001c 两节）。

3. **主线上游注入率低 14%**（0.622 vs 0.726 辆/s）。**归因已订正（T-002，2026-12-09）**——
   实测矩阵、位置剖面与否证清单见 `DEV_LOG.md`〈T-002 入口容量重扫〉，本节只留结论与口径：
   - **容量 = 入口带速度 ÷ 放行间距**。第 6 轮 6.5 的 `2/dwell` 等价于把间距当成 15 m
     （实测 17.9–19.5 m）⇒ 它是**恒等式而非因果解释**，且高估容量约 15%。
   - **「被全网拥堵反压」已否证**：位置-速度剖面显示本实现 edge2/edge3 的密度**低于**原版
     （103–116 vs 116–135 辆/km）、edge1 沿线**朝合流端不变慢**（两侧都随位置单调加速）
     ⇒ 在**当前注入水平**下没有下游反压证据。（「提注入后是否会被走廊卡住」尚未测，不作断言。）
   - 真正的差距在**入口带速度**（本实现 5.39 vs 原版 7.22 m/s，−25%），容量差 −18% 由它决定。
     该速度又由两件事决定：**投放初速**（5.01 vs 6.97 m/s）与**投放后是否被立即拉低**——
     后者对应原版投放后**锁定 4 步（0.4 s）**的行为（`TECH_DEBT.md` TD-78），
     前者对应**同箱（同前车距+同前车速）仍有 −0.46~−1.33 m/s 残差**（`TECH_DEBT.md` TD-117）。
   - **三个入口侧旋钮已实测无效或净负**：`LS_INIT_SPEED=7.1`（注入 0.619 不变；
     但它是 ramp 杠杆，ramp 9.466→9.725）、`LS_ENTRY_ZONE=8`（0.616，dwell 差异在量化步长内）、
     `LS_NO_MANDATORY_SLOW=1`（注入 +1% 到 0.628，代价是 halting 0.013 / stops 246 / lane 2366 三项破）。
     ⇒ **单点调参不改变注入率**；注入率随需求与入口带速度联动。
  - **线 J（2026-12-09，#4 只读诊断第一刀）进一步摘掉「入口带速度」杠杆 + 双线否证 TD-78**：
    出生队列速度轨迹对照（edge1，`rel = sim_time − 首现时刻`）——**rel=0 出生瞬时 median 就差 −26%**
    （本 5.378 vs 原 7.289），而这是**在原版 4 步冻结生效之前** ⇒ 差先于冻结存在；**rel≥15 稳态 median 已收敛 <5%**
    （10.207 vs 10.560）⇒ 入口带速度差是**出生区瞬态/排队症状非稳态**。与本会话 T-002c（`LS_SPAWN_HOLD_STEPS=4`
    补冻结注入 0.626 vs 0.625 毫无变化）**交叉构成 α（TD-78 是注入差真因）双线否证**。重新定性：**入口带速度不是注入率的因果杠杆**——
    注入差 14% 远大于稳态速度差 3.4%、三条「抬入口带速度」实验（hold4 / init7.1 / init9）全无效。⇒ **β 倾向**：
    注入率由**需求到达 / 准入节拍 / 投放 headway** 钉死。诚实边界：rel=0 的 −26% 里真出生速度差 vs 1s/0.1s 相位采样差
    线 J 分不开（继承 TD-117 相位混淆），但 T-002c 实跑否证已让它不再关键。**下一刀指向 β 侧（投放 headway / 需求到达 /
    准入节拍定量剖面），不要再查入口带速度/TD-78。** 现有最强残余线索仍是下方 G 组（全字面零余量 0.647，但拆余量破 merge/vsl）。
   - **线 K（2026-12-09，#4 第二刀）β 定量分解 ⇒ 闸门侧为主，#4 收敛**：将 β 拆为需求侧 vs 闸门侧两个互斥子假设。**需求侧被 6.6σ 排除**：整窗 edge1 出生 本 2276 vs 原 2615 = −339（−13.0%）= 6.6σ（Poisson σ≈51），两侧同 carInput volume⇒同期望，单次实现 ≤3σ ⇒ −339 只能是「已到桶未放出」的车滞留到终止。**闸门侧 burstiness 签名命中**：CV 本 1.053 vs 原 0.910、零出生秒 本 0.474 vs 原 0.388（整秒全阻塞+集中补发）。**G 组零余量天花板印证**：间距开到最小仍 0.647、差原版 0.11。⇒ **注入差 = 闸门放行间距/几何的既有取舍**（标定余量 mge/eg 为保 merge/vsl 而存在 ⇒ 压低放行能力 ⇒ 天花板 ~0.62–0.65），**注入率无不破护栏的杠杆**，与 halting #4 同为结构性取舍。方法学：观测 birth headway 是闸门下游量（需求慢与闸门阻塞都拉长它），故用 6.6σ 排除需求侧而非 headway 字面（median 是 1s 量化伪影）。诚实边界：`traj_diag` stderr 直接计数器已补跑（`per_road={1: (2276, 856041)}`、`peak_deferred=539`）——`per_road[1].0=2276` 与 CSV 出生数逐辆吻合，856k 重试/仅 2276 成功 ⇒ 闸门尝试成功率 0.266%（阻塞从间接代理升级为量化重试强度）。口径：`per_road` 第二个数是重试次数非被拒车辆数、`peak_deferred` 是同时最大非终止未放出数；终止时 `deferred_total` 不打，但 −339 缺口即「339 辆终止时仍未上 edge1」的算术铁证。补跑逐字节复证 G1（哈希不变）。

4. **`adjustSpeed` 那套「强制换道礼让减速」是本实现自己加的，不属于原版——批次 75 起默认关闭**：
   源码里它是死代码（第 4 轮 + 第 7 轮 + 批次 75 三次核实：
   `<RS>\decompiled\com\nj\simapp\simulation\car\lcmodels\Impl\LC2013ModelImpl.java:803`，
   全库 823 个 `.java` 仅两处定义——`cfmodels/Impl` 下那份是重复副本——**零调用点**）。
   **为什么曾经默认开**：它压住匝道速度、换来当时对上的宏观指标（关掉后 ramp 9.466→**11.074**、
   merge→11.657，代价 halting 0.037→0.013、stops 384→246、LC 2243→**2366 出界**）；
   但那是指标对上了、机理不对。
   **批次 75 重定（ADR-10）**：默认**关**；`LS_MANDATORY_SLOW=1` 可复现旧行为（旧名
   `LS_NO_MANDATORY_SLOW` 已随默认值翻转而改名），`LS_MAND_SLOW_DIST` 控触发距离。
   绑定面实测 5.9% 车步（`mge=0` 档 7.9%），硬签名是加速车道 `edge3/lane3` 上 10.0 m/s 的众数
   （该道 5.1% 样本恰在 10.0；关掉后 10.0 退出前五）。关掉并重定 `min_gap_extra` 5.0→3.5 后
   验收 **3/7 → 5/7**。

5. **换道执行期「目标车道后车让行」默认关闭**（原版有）：机制已复刻
   （`DEV_LOG.md` 第 6 轮 6.1），但绑定率只有 1.9%、且对验收是净负（5/8→4/8），
   故与 `adjustSpeed` 同处理——`LS_LC_YIELD=1` 打开。

6. **换道增益累积器不重置 + 换道概率用近似式**：两处源码缺口都已实现
   （`LS_LC_RESET_GAIN` / `LS_LC_PROB`），但因收益不足或叠加会崩，**均默认关闭**。
   详见 `DEV_LOG.md` 第 7 轮 7.2–7.3。
   **批次 86 订正（口径）**：默认关时的概率闸门 `(0.5·min(gap_leader/20,1)).max(0.5)`
   **对任意 gap 恒等于 0.5**（值域 ≤0.5，max 后是常数）⇒ 是「每步 50% 抛硬币」，不是
   历史注释写的 `0.5·min(gap/20,1)+0.5` 斜坡。**这是有意标定，不要按注释「修对」**：
   非强制发起会翻倍、`lane_changes` 估 ≈+390 顶穿上限 2243（审计 C1，见 `DEV_LOG.md`〈批次 86〉）。
   源码式（`LS_LC_PROB=1`）与默认式的形状差同上不变。
   **批次 77 补充（「不重置」的第二种形态，2026-12-14）**：原版 `UpdateVehicleLocation:219-230`
   在进入 **`Connection` 型**连接器时调 `initAllParameter` 清 4 个增益（`RdConnection` 只清换道状态），
   本实现两种换段都只清 `veh.change`（`sim.rs` 的换段复位处，`UpdateVehicleLocation` 换段分支）⇒ 增益带着走。实测后果：`edge4 2→1`
   **217 次**里 209 次进 edge4 前最后在 edge3 lane2、204 次在 edge3 无任何换道、决策发生在进 edge4
   后 ≈0.8 s（完成时刻−进入中位 4.4 s > 执行时长 3.573 s）。
   **批次 79 改判（已实现、入默认）**：上面「登记而不实现」的处置**已被推翻**——实测把它做成
   `LS_NO_LC_RESET_HOP`（**默认开**，`=1` 关）后，`lane_changes` 2338→**2135**（**进带**，不是
   预测的跌破下界）、merge 10.928→11.311、ramp 9.539→9.646 ⇒ 轨迹 **5/7→6/7**；代价 `veh`
   45.497→44.73（本已 ✗）。G1 已重冻结（`PROJECT_REFERENCE.md` §2.3）。完整实测与预测偏差见
   `DEV_LOG.md`〈批次 79〉、`TECH_DEBT.md` 复核关闭表 TD-144。

7. **BSM 计数偏高 4 倍**：不模拟 802.11p 传播/丢包/时延，RSU 圆内每车每 0.1 s 各发一条。

8. **~~无信号控制~~ → 已实现相位构型 / 时钟 / 门控；本路网全绿 ⇒ 门控恒惰性**（2026-11-30 修订）。
   M2 信号族（T-201~T-213）已交付相位内核：`src/signal.rs` 建交叉口构型
   （`phases` / `phaseTime` / `phaseConnLight` / `cycleTime` / `nowPhase` / `nowCycleTime` / `offset`）、
   整秒 `phase_change()` 时钟推进、红/黄灯让队首车停在「车道长 − 车长/2 − 3.0 m」的停线、
   zipper 合流只收录绿灯连接器。**但本路网 4 条 `<signalTiming>` 全 `GGG`、`offset="0"`**
   ⇒ 本路网默认构建**没有红灯、没有停车线行为**、门控路径恒惰性，默认轨迹逐字节不变
   （`FE8A93B2…DD58E19`）。
   **不再是「未实现」**：换成含 `R` 相位的路网即生效（门控真实性由合成路网测试锁定，
   见 `CODE_WIKI.md` §9 的 `gating_stops_at_len_minus_5_5_when_red` / `zipper_ignores_red_connectors`）。
   本条的剩余差异与信号有关但**不属门控**：灯色上色（`lampChange()` GUI `Paint`）不做、
   `offset != 0` 的相位对齐不做（字段解析并保留）、行人相位 `pedPhaseState` 与左转区分支归 M3/M6。

9. **`getSingleEdgeInfo.timeExitVehicleTravelTimeList` 已实现（M3 收尾订正）**。
   旧表述为「恒空（训练未用 `--throughput_edge` 时无影响）」，**该表述已于 M3 失效**：
   T-303 在 `stat_leave_edge`（`src/sim.rs::stat_leave_edge`）实现了 `exit_travel` 写入
   （`travel = 离开时刻 − 进入时刻`，按 10 Hz 分桶 `push`），`reset()` 一并清空
   （`src/sim.rs` 的 `exit_travel` 写入处），并由 `exit_travel_time_equals_leave_minus_enter`（`src/sim/tests.rs` 的 `exit_travel_time_equals_leave_minus_enter`）
   与「reset 后清空」两层测试锁定。
   **剩余的实际差异**不是「空 vs 非空」，而是**值与键集合依赖车流**：本实现与原版的
   `vehicleNumber` 类动态量同理，跨实现不可比 ⇒ `tools/m3_parity_diff.py` 把它的**键集合**归
   `参考` 桶、**值形态**（键必须是 10 Hz 分桶文本、值必须是浮点数组）仍作 `shape` 判据。
   该口径见 `CODE_WIKI.md` §2.8 与 `.scratch/m3-roads/spec.md` §5。

10. **结果确定性**：本实现逐位可复现（sd = 0），原版 sd 1.22。这是能力差异不是缺陷，
    但意味着不能复现原版的运行间离散度（反过来可作"无噪声基座"）。

11. **`maxSpeed` 的共享粒度按 `type_id`（原版按「车型实例」）**。原版写的是
    `vehicleDto.getVehicleType().setMaxSpeed(..)`，本路网有**两组车型实例**（`1_*` 与 `5_*`），
    写其中一组不影响另一组；本实现按 `type_id` 单键 ⇒ **一次写入影响该车型的全部车**。
    依据：原版在线实测 `setSingleVehicleMaxSpeed(10)` 后覆盖面 `coverage_count` = 11（原版，`1_*` 组）
    vs 9（本实现，type_id 全员）；约束效果一致（目标车都是 10.0，VSL 后都出现 `16.6667`）。
    影响面：只在「写 maxSpeed 后有多少辆车变化」上可见，不改变单车的物理行为。
    技术债登记见 `TECH_DEBT.md`。

12. **`addVehicleXY` 对同 id 报冲突（原版静默覆盖并返回成功）**。原版实测同 id 再 `addVehicleXY`
    返回 `添加车辆成功`（覆盖）；本实现报 `添加车辆失败：车辆{id}已存在于路网中`。
    **注意 `addVehicle`（非 XY）两侧都报错**——「静默覆盖」只发生在 XY 版本。
    依据：`.scratch/parity-m1/spike-orig-online.md` §Q2(b) + 对拍 `addVehicleXY.dup_id_text`（预期不一致）。
    影响面：外部注入用重复 id 时行为可观察地不同；id 冲突按硬错误处理是 spec 已裁决的方向。

13. **`moveSingleVehicle` 之后 `xCoordinate/yCoordinate` 走几何反算（原版保留旧坐标）**。
    原版 `moveVehicleToXY` 只改位置与 `moved`，属性里的 x/y 仍是被移动前的值；本实现不存 x/y，
    属性由 `(edge, lane, pos)` 反算 ⇒ 读到的是**移动后**的坐标。
    依据：`.scratch/parity-m1/spike-orig-online.md` 修正表第 5 条（`position` 变、`x/y` 属性不变）。
    影响面：只影响冻结车的坐标读数（其 `position`/`distance` 两侧都不再变；**`speed` 两侧都接受
    写入并生效** —— T-719 实测，见下方「已对齐」段）；要逐位一致就得加 `xy_override` 字段，
    代价大于收益，不做。

14. **~~注入车的「加速启动延迟」未对齐~~（T-717 已对齐；冻结车的速度写入见下方「已对齐」段 #TD-22）**。
    原版对一个 `addVehicle` / `addVehicleXY` 注入的车，前 **4 步**保持初速、第 5 步才加速
    （实测 speed 序列 `[16.67, 16.67, 16.67, 16.67, 17.37]`）。机理曾记为「未明」，**已由在线探针定案**：
    保持期是**步数常数 4**，跨 4 个落位（pos 30/80/100/120）× 6 个车型 × 3 个 `dt`（0.05/0.1/0.2）
    全部恰在第 5 步起步 ⇒ 不是时长、不是距离、也不是标定参数。本实现因此按**源码事实**复刻
    （`Vehicle::inject_spawn_steps` 初值 4、`update_vehicles` 速度循环内只锁速度不锁位移），
    **不开 `LS_*` 开关**；自然投放（`try_spawn`）初值恒 0，故默认轨迹不受影响。
    复刻后本实现 8 步实测与原版逐位相同（`81.667 → 83.334 → 85.001 → 86.668 → 88.405 → 90.212 → 92.089 → 94.036`）。
    依据：`.scratch/td-burndown/evidence/probe-orig.md` §TD-16（在线实测）+ 本票
    `.scratch/td-burndown/evidence/T-717.md`；对拍项 `getArrivedVehicleIdList.speed_trace` 已转为一致。

15. **`java_double` 与 Java `Double.toString` 在 |x| ≥ 1e7 分叉**。本实现的浮点文本走 Rust 最短往返
    （`1e7` 风格），Java 给 `1.0E7`。只影响 `addVehicleXY`/`moveSingleVehicle` **错误串里的数字文本**，
    无客户端依赖；4 位四舍五入的硬契约不受影响（真正 4 位内的数字两侧一致）。
    依据：波末审核判定「弱/不修」，见 `.scratch/parity-m1/evidence/T-108.md` §7.5 第 1 条。
    **同源分叉、影响面更大的一处见 #33**（那一处污染的是**成功响应**而不是错误串）。

16. **连接器相位车「自带 x/y 回填」被拒**。`x_y` 对 `pos < 0` 的分支是**沿上游路段首段向后外推**，
    与真实连接器走廊（斜向）可差约 9 m，因此把一辆连接器相位车的 x/y 原样回投给
    `addVehicleXY`/`moveSingleVehicle` 会被判「不在路网上」。修它要改 `x_y`，而 `x_y` 进轨迹 CSV
    ⇒ **会破默认轨迹 hash**，故明确不修。依据：波末审核（`T-108.md` §7.5 第 2 条）。

17. **`setMultipleVehiclesTargetLane` 按意图实现（原版恒崩）**。原版因
    `(Integer) targetLanes.get(i)` 强转 Gson 的 `Double` 恒抛 `ClassCastException`（单元素也崩），
    本实现正常返回 `设置车辆目标车道成功`。这是本批**两处「明知原版如此、仍故意不照抄」的入默认决定
    之一**（另一处是 #19 目标车道钩子的确定性概率闸；两处都不加 `LS_*` 开关，理由与 §3.1 的适用边界
    见 `CODE_WIKI.md` §6）：复刻一个功能性为 0 的崩溃没有收益，也没有客户端依赖它。
    依据：`.scratch/parity-m1/spike-orig-online.md` §Q4(f)、对拍 `setMultipleVehiclesTargetLane.text`（预期不一致）。

18. **原版换道 NPE 导致的「整场景重置」不复刻**。原版 `LaneChange.mainLaneChange` 在外部加车后
    进入换道评估时会抛 NPE（`KraussModelImpl.maxNextSpeed` 拿到 null leader），随后**整个场景被清空**
    （`getSimulationTime` 回 0、`getEdgeIdList` 变 `[]`），直到下一次 `start`。本实现无此缺陷。
    影响面：这是**能力差异不是缺陷**；但它曾造成两次误判（「addVehicle 加完就消失」、
    「addVehicleXY 在本路网不可用」），对拍时必须用 `getEdgeIdList` 做哨兵，见 `AGENTS.md` §6。
    依据：`.scratch/parity-m1/spike-orig-online.md` §0.2 + 修正表第 1/2/13 条。

19. **目标车道钩子的换道概率用确定性口径（原版是 ≥0.5 的随机闸）**。原版对 `finalTargetLaneId`
    触发的换道**也**走 `randomNumber <= calculateLaneChangeProbability`（该式恒 ≥ 0.5，即原版是
    "大概率但不是必然"）；本实现把 mandatory 的概率闸固定为 **1.0**（确定性），因此
    「设了目标车道的车是否真的发起换道」在两侧不完全同分布。
    依据：`.scratch/parity-m1/CONSENSUS.md` §4.3（钩子语义）与附录 B 第 2 条（本批三份已知偏差之一）。
    **为什么保留**：本项目的基线口径是 **sd = 0**（逐位可复现），引入随机闸会让默认构建失去确定性；
    且该分支只在**设过目标车道**的车上生效（默认运行无一辆车设过），不触及默认轨迹与验收指标。
    这是本批**两处入默认的偏离**之一（另一处见 #17），按 `AGENTS.md` §3.1 在此登记；
    不加开关的理由见 `CODE_WIKI.md` §6 的边界澄清。

20. **默认路径不做 `pos ∈ [0, length]` 位置边界判定（源码有该判定）**。源码
    `LaneDto.isLeftLaneChangeAllowed:117-119` / `isRightLaneChangeAllowed` 的第一道边界是
    「位置不是路段里程时两个方向都判禁换」；本实现的谓词 `network::pos_within_road` 已按此实现
    （且 `NaN` 按「不在路段内」保守处理），但**上界只在 `LS_LC_LINE_BOUND=1` 时由调用点传入**
    （`sim::lane_change_allowance` 的 `road_length` 参数），**默认构建一路传 `None` ⇒
    该判定整条不执行**，`NaN` 保守性也随之不生效。
    **为什么保持默认关**：开关打开后已实测判负——`merge_speed_ms` 与 `inject_edge1` 两项由 ✓ 变 ✗
    （完整数字见 `CODE_WIKI.md` §6.3 的 `LS_LC_LINE_BOUND` 条目与 `DEV_LOG.md` T-001e 节）。
    该行为**已否证**，不要为了"更贴近源码"把它改成默认做位置检查——那会改机理并打破基线轨迹。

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
    现补为**四个钩子**（`sim.rs::sample_capture_points` 的唯一调用形状，文档列出四支口径）：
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
    本实现的三属性回读走 `proto_util::round_double`（复刻 `Utils.roundDouble`：f64 + `Math.round(double)`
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
    **不是缺陷**：换成有 GUI 输入表的形态才会生效；本架构无该通道（§2.0 的 2026-12-05 增补段）。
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

41. **不做 GUI 结果面板与六类图**（`showAll` 的展示面）。**这是项目定位，不是功能缺口**——
    与 §2.0.2 第 3/4 行（无头服务不做 GUI / 不做编辑器）同源。`-simdelay.csv` / `-simStopTimes.csv`
    同理不实现：原版只在 GUI 选中 `roadNo`/`laneNo` 后才写，纯 socket 会话**不可达**（实测确认不生成）。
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
    断言见 `src/sim/tests.rs::inc_dt_upper_bound_is_strictly_below_one_second`（含阈值紧邻三点）。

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
    `safe_init_speed`（`src/sim.rs::safe_init_speed`）的二分上界是 `max(30, pred.speed)`，投放瞬间可到 33.33。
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
    - **应急车道未建模 —— 登记为「不在范围（headless 不可达）」而非 latent 行为差**（批次 102 只读复核）：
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
      ⇒ 任何**XML 装载的 headless 跑**（含原版自己 save→reload）都读回 `isEmergencyLane=false`；
      本实现 `network.rs` 的 `LaneInfo` 不解析该属性正是同构，且仿真核的「当前车道关/应急」闸门已在
      批次 87（TD-150）落地（`lane_open` 只查开闭覆盖层，默认无覆盖层 ⇒ 与 `emergency` 恒 `false` 等价）。
      **判据**：`git grep -n emergency <RS>\decompiled` 里仿真核命中只在 `LaneDto` / `VehicleManagement` /
      仿真实体 `Lane`，落盘路径（`XMLUtils` / `TollStationService`）零命中。
      ⇒ **登记为「不在范围」**（headless 服务不跑 GUI，flag 无输入路径），不是 latent 行为差，也无 A/B 意义。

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
> - **本实现**：`src/sim.rs::update_vehicles` 的冻结分支改为「消费 `inject_next_speed` 并刷新
>   `last_speed/speed/accel`，但不插入 `next_speed` ⇒ 位移循环跳过」，与实测同构。
>   **这是源码事实，不开 `LS_*` 开关**；默认构建无冻结车（只有 `moveSingleVehicle` 会置位）
>   ⇒ `G1` 轨迹逐字节不变。
> - **对照组**（同探针 §7）：**未 moved** 的自然车同样写入后，`speed` 生效**且**按速度位移
>   （`step1` 位移 +0.5 m）⇒ moved / 未 moved 的唯一分叉点就是「是否位移」。
