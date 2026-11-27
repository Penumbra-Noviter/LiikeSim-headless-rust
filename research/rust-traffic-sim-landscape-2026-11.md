# Rust 交通仿真生态调研（2026-11）

> **性质**：一次性研究产物，回答「Rust 生态里有没有 LiikeSim 的对标物、能借鉴什么」。
> **不是**本项目的事实或决策——本项目的验收状态见 `PROJECT_REFERENCE.md` §2，
> 实现细节见 `CODE_WIKI.md`。本文件结论会随生态变化而过期，**引用时先看核实日期**。
>
> - 核实日期：**2026-11-27**
> - 方法：GitHub REST API + crates.io API + 各仓库 README 原文，不凭印象
> - 时效：star / commit 数会变；**能力断言以核实当日的 README 为准**

---

## 一、结论

Rust 生态**有**微观交通仿真，也**有** V2X 通信层，但**没有一个项目**同时具备
LiikeSim 那套组合：SUMO 式跟驰内核 + LC2013 换道 + V2X（802.11p / BSM / VSL 广播）
+ 教学协议闭环。按「离本项目需求多近」分三档：

| 档 | 能做什么 | 项目 |
|---|---|---|
| **A. 可做公式/口径校验** | 只有 2 个 | `bhubbard/sumo-rs`（Krauss 公式）、`schreck61/intersection-lab`（延误口径） |
| **B. 仅架构参考** | 指标**不可对表** | `a-b-street/abstreet`、`LdDl/micro_traffic_sim_core`、`hlibstrochkovskyi/traffic-control-tower`、`easbar/fast_paths` |
| **C. V2X 层参考** | 读设计、勿抄码 | `ak3zaidan/V2X-World`（Apache-2.0）、`Fundacio-i2CAT/RustV2XSimulator`（**AGPL**）、`WernersGit/CITES` |

**关键判断**：A 档与本项目机理的交集**只有 Krauss 一项**。本实现的跟驰只有 `KraussModelImpl`、
换道只有 `LC2013ModelImpl`；`sumo-rs` 有 Krauss / IDM / MOBIL 三者但**没有 LC2013**。
⇒ 能逐一对照的只有 Krauss `v_safe`，对 IDM / MOBIL / LC2013 都是白费工。

---

## 二、核实数据（2026-11-27 实测）

| 仓库 | star | commits | 许可 | last push |
|---|---|---|---|---|
| `bhubbard/sumo-rs` | 0 | **9** | MIT **或** Apache-2.0 双选（README） | 2026-11-01 |
| `a-b-street/abstreet` | 8,202 | **8,432** | Apache-2.0 | 2025-09-10 |
| `schreck61/intersection-lab` | 0 | **123** | Apache-2.0（README 称双选 Apache/MIT） | 2026-11-26 |
| `LdDl/micro_traffic_sim_core` | 2 | **173** | Apache-2.0 | 2026-11-19 |
| `hlibstrochkovskyi/traffic-control-tower` | 1 | 34 | **MIT** | 2025-11-20 |
| `easbar/fast_paths` | 296 | 53 | Apache-2.0 | 2024-05 |

> **计 commit 的方法**：REST `commits?per_page=1` 读 `Link` 头尾页号（限额内最快）；
> 被限流时退回解析仓库 HTML 的 `([\d,]+)\s+Commits`。star/许可/推送时间取自 `repos/*`。
>
> **许可坑**：`sumo-rs` 的 GitHub 元数据报 `Other / NOASSERTION`（仓库无单一 LICENSE 文件），
> 但 README 与 `LICENSE-APACHE` / `LICENSE-MIT` 明确双许可 ⇒ **引用许可以 README 为准**。

---

## 三、逐项评估

### A-1 `bhubbard/sumo-rs` —— 最接近「SUMO 内核的 Rust 版」

- **能对什么**：README §1 给出**完整 Krauss 公式**
  `v_safe = −g·τ + √((g·τ)² + v_l² + 2·b·g)`（其中 `g = max(0, gap − s0)`），
  以及 dawdling 随机项 `v(t+Δt) = max(0, v_des − σ·min(a·Δt, v_des)·η)`、`η ~ U(0,1)`。
  可与本实现 `maximum_safe_follow_speed` 逐符号对照。
- **覆盖面**（README 逐项命中）：Krauss + IDM + MOBIL（收益判据含 politeness `p` 与 `Δa_th`、
  安全判据 `b_safe`）、主路让行 / 让右 / 左转让直行 / 四路停 FIFO、SPaT 多相位、
  冲突区时间窗预约、Node/Edge/Lane/Connection + Dijkstra、`glam`/Bevy 适配。
- **不能对什么（关键）**：
  - **无 LC2013**——它用 MOBIL，本实现没有 MOBIL；
  - 无 V2X；无 XML 格式（`NetworkBuilder` 编程式建网）；
  - **0 star、9 commits、体积 99 KB**，是刚起步的库而非成熟产品。
- **README 自述**："translated directly from Eclipse SUMO (C++)"。

### A-2 `schreck61/intersection-lab` —— 信号控制横向对比实验台

- **能对什么**：
  - **控制延误定义 = 行程时间 − 自由流时间**（定义清晰、可移植；注意：**本项目八项验收里没有延误指标**
    ——见 `PROJECT_REFERENCE.md` §2.1——所以这是「可新增的对照口径」，不是「与既有口径直比」）；
  - HCM 标定：饱和流率 **1,863 veh/h/ln**、启动损失 2.2 s、临界间隙 5.9–7.5 s 等；
  - **6 种控制器跑同一批到达车辆**（固定配时 Webster / 感应 NEMA / Max-Pressure /
    预测 MPC / Deep RL / 混合），`cargo run --release --bin bench ... --csv runs.csv` 批量出数。
- **不能对什么**：只做单点与走廊，不做全路网；无 V2X；机理是 IDM + MOBIL，与本实现无交集。

### B-1 `a-b-street/abstreet` —— 生态最成熟，但路线不同

城市规划游戏式工具，车道级离散 + 变道 + 信号 + 行人/公交，OSM 直接导入，
浏览器/Windows/macOS 可跑。**可参考 lane / connection 结构与信号编排**。
不追求 SUMO 参数体系，无 V2X，主仓库更新停在 2025-09（重心已转向多个规划工具）。

### B-2 `LdDl/micro_traffic_sim_core` —— 元胞自动机路线

NaSch 类 CA + 多车道换道 + 多格车 + A\* + 信号相位 + 合流/交叉冲突区。
**格子离散，与本项目连续坐标 + 0.1 s 物理步不是一套口径，指标不可直接对表。**

### B-3 `hlibstrochkovskyi/traffic-control-tower` —— Bevy ECS 性能演示

Bevy ECS + Kafka + Redis，5K+ agent @60FPS。**内核不是交通模型**，只参考 ECS 架构。

### B-4 `easbar/fast_paths`

只做最短路（contraction hierarchies + Dijkstra），不是仿真。

---

## 四、V2X 层：Rust 侧**确实有**现成物

早期结论「Rust 里没有 802.11p / BSM」**是错的**，已纠正。准确表述：

> Rust 已有 V2X 通信层，但**没有项目把「V2X 通信 + 微观内核 + VSL 控制闭环」拼成一体**。

| 项目 | 许可（**抄码前必看**） | 能力 |
|---|---|---|
| `ak3zaidan/V2X-World` | Apache-2.0 | 帧级 DSRC/C-V2X 网络栈 + **SAE J2735 BSM / SPaT / MAP / PSM** + ETSI CAM / DENM + IEEE 1609.2 与美国 SCMS；确定性离散事件；64 张 OSM 城市图 |
| `Fundacio-i2CAT/RustV2XSimulator` | **AGPL-3.0** | **IEEE 802.11p DSRC**（EDCA 4 AC）+ 802.11bd + C-V2X PC5 Mode4 + 5G NR-V2X + ETSI C-ITS 栈；100 ns 事件调度；**经 TraCI 桥接 SUMO 微观交通**；README 自述为 ns-3 / OMNeT++/Veins 的 Rust 替代 |
| `WernersGit/CITES` | GPL-3.0 | 802.11p / ITS-G5 帧实时解码与嗅探 |

**配套生态**（推翻「Rust 没有 TraCI 绑定」）：

- crates.io `traci-rs` v0.2.0 = *Pure Rust client library for the SUMO TraCI protocol*；
- crates.io `sumo-types` v0.3.0 = `.net.xml` / `.rou.xml` / `.add.xml` 强类型读写。

**许可红线**：`RustV2XSimulator` 是 **AGPL-3.0**，其代码**不得复制进本项目**（会传染整仓许可）。
`V2X-World`（Apache-2.0）可借鉴但须保留署名。**只读设计、不抄实现**是安全做法。

**真实缺口**：以上仓库 README 中均无 **VSL（可变限速广播）+ RSU 缓存 + 教学协议闭环**。
这一块在 Rust 侧仍属空白。

---

## 五、可借鉴清单（落地动作，按性价比排序）

1. **Krauss `v_safe` 公式级校验**（直接偿还 TD-03 残部）：用 A-1 的公式与本实现
   `maximum_safe_follow_speed` 逐符号对照，把已知解（`gap=10 → 3.27`）扩成一组断言。
   **只对 Krauss**，不要试图对 IDM / MOBIL / LC2013。
2. **延误口径对照**：用 A-2 的「行程时间 − 自由流时间」**新增**一个延误指标做交叉验证。
   本项目八项验收里没有延误项（`PROJECT_REFERENCE.md` §2.1），所以这是新指标而非既有口径复核；
   价值在于**定义可移植性**，而不是拿它的绝对数值当靶子（场景/路网/需求都不同）。
3. **V2X 只读**：需要 802.11p / BSM 参考时读 `V2X-World`（Apache-2.0，可借鉴）；
   读 `RustV2XSimulator` 只为理解 EDCA 队列建模，**不抄代码**（AGPL）。
4. **不要做的事**：
   - 把任何外部仓库当 LiikeSim 替代品（协议闭包 / VSL 语义 / 标定项本项目独有）；
   - 按格子离散 CA 的口径对本项目指标（`micro_traffic_sim_core`）；
   - 用 `topic:sumo` 检索本方向——该 topic 下 Rust 仅 4 个仓库且多为同名噪音。

---

## 六、已核实的错误说法（防重复调研，勿再提出）

| 说法 | 实测结论 |
|---|---|
| 「Rust 没有 TraCI / libsumo 绑定」 | ❌ `traci-rs` 存在（Pure Rust client） |
| 「Rust 没有 802.11p / BSM / V2X」 | ❌ `V2X-World`、`RustV2XSimulator`、`CITES` 三个都有，见 §四 |
| 「LiikeSim 有 IDM，可对 `IDMModelImpl`」 | ❌ 全仓库 grep `IDM\|idm` **零命中**。原版跟驰只有 `KraussModelImpl`、换道只有 `LC2013ModelImpl`、VSL 分支在 `CalculateSpeed`。**`IDMModelImpl` 是虚构类名**（权威类名表见 `CODE_WIKI.md` §4「原版关键类与行号速查」） |
| 「`sumo-rs` 与本实现内核一一对应（含 LC2013）」 | ❌ `sumo-rs` 用 MOBIL，**无 LC2013**；交集只有 Krauss |
| 「本项目协议有 82 端点」 | ❌ 全仓库无出处。真实条数与其构成属**本项目事实**，以 `TO-TICKETS.md`〈数量闭合〉为准（本文件不复写数字，避免双源） |
| 「`traffic-control-tower` 许可未标注」 | ❌ 是 **MIT** |
| 「`topic:sumo` + Rust 只有 4 个仓库 ⇒ 覆盖够了」 | ⚠️ 计数对（flow / yu-eric·sumo 相扑 / kifedit / sumo-rs），但**用于本方向必然漏**：`topic:traffic-simulation` + Rust 实测 **26** 个 |

---

## 七、检索关键词（下次扩大范围用）

- topic 过滤（最有效）：`topic:traffic-simulation language:Rust`、`topic:microsimulation`、
  `topic:v2x`、`topic:c-its`、`topic:802-11p`、`topic:car-following`
- 代码搜索：`IDM`、`MOBIL`、`SUMO`、`traci` —— **噪音远大于 topic 过滤，慎用**

---

## 附：本次核实用到的接口与判据

| 目的 | 接口 / 判据 |
|---|---|
| star / 许可 / 推送时间 | `GET /repos/{owner}/{repo}` |
| commit 总数 | `GET /repos/{o}/{r}/commits?per_page=1` 读 `Link` 头 `rel="last"` 尾页号 |
| topic + 语言计数 | `GET /search/repositories?q=topic:X+language:Rust`（看 `total_count`） |
| crates.io 是否存在某 crate | `GET https://crates.io/api/v1/crates/{name}`（404 = 不存在） |
| 能力断言（是否支持某模型/协议） | **只认 README 原文或源码目录结构**，不认 star 数或描述里的形容词 |
