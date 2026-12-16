# liikesim-rs

LiikeSim（`com.nj.simapp` 微观交通仿真）的 **headless Rust 重写**：复刻 7000 端口 socket 协议，
让 `训练程序/main.py` **零改动**接入，跑 baseline / train 闭环。

**为什么存在**：原版一回合墙钟 2451–3108 s，本实现单回合实测约 **64–85 s**（机器负载漂移时可达 ~148 s；训练程序 100 回合连续训练中位 **64.4 s**、总计 **2.2 h**，对应原版 100 回合链 102.7 h 约 **47×**），即约 **30–47×** 加速，所以"改一版机理、跑几十个配置对比"才成为可能。

## 当前状态

- **验收：轨迹 7 项 6/7；八项口径 6/8**（轨迹唯一 ✗ = `mean_vehicle_count`；e2e 第 8 项当前默认实测 **−6.0457**，2026-12-16、HEAD `5217a22`、默认种子、三次独立进程同值；旧文档 −6.0837 是批次 79 值、批次 88 改默认后未重测。ADR-11（`PROJECT_REFERENCE.md` §6）已拍板维持 6/8、不再重开）。
  逐项现值 / 目标带 / 余量只看 `PROJECT_REFERENCE.md` §2.2。
- **默认构建确定性**（sd = 0），基线轨迹指纹 `447232A8…AB920EAB` / **89,437,420 B**（批次 88 重冻结；
  权威值见 `PROJECT_REFERENCE.md` §2.3；`runs/r5/final.csv` 是 TD-38 前的旧基线，历史坐标，勿删勿改）。
- **#64 需求/投放/入口层 6 个 latent 子项全部关闭**（批次 97–102：3 个默认关开关 +
  `duration.max(1.0)` 直接修正 + 投放抽样与换道共流 RNG 方法论记录 + 应急车道判「不在范围」）；
  技术债候选区 **0 条**（TD-182 已由批次 113 消费），活跃工单为空（`TO-TICKETS.md`）。
- 最新批次见 `DEV_LOG.md`（现行区：维护 + 批次 113）；批次 108–111 在 `devlog/2026-12-batches112-108.md`，
  批次 90–107 在 `devlog/2026-12-batches108-90.md`，更早已分卷归档，历史记录入口见 `devlog/INDEX.md`；
  开关全表见 `CODE_WIKI.md` §6。

## 能力范围

**能做**：
- 路网：解析 base64 包装的 LiikeSim 路网 XML（路段 / 车道 / 连接器 / 信号相位 / 检测器 /
  障碍物 / 行人 / 车型 / 需求）。
- 仿真内核：Krauss 跟驰、LC2013 换道、zipper 合流、信号相位、VSL、BSM；
  `--dt` 默认 0.1 s；结果记录落盘（默认 `C:\simfiles\`，`--result-dir` 可覆盖）。
- Socket 服务：TCP 单行 JSON，**68 条命令全部实现**（车辆实体 23 / 信号 7 / 路段 4 / 车道 6 /
  检测器 4 / 障碍物 2 / 行人 5 / 非机动车 5 / 结果 1，另有 11 条 legacy 命令（`legacy_api.rs`）；
  明细见 `wiki/socket-api.md`）。`训练程序/main.py` 零改动接入。
- 诊断与验收：`traj_diag` 轨迹导出 + `tools/r5_accept.py` 七项验收；`tools/gate.py --full`
  12 段门禁；`scripts/doc_sync.py` 机械文档校验。

**不在此范围 / 已知边界**：
- 原版 JavaFX GUI（含收费站编辑器里的「应急车道」勾选；该 flag 不进路网 XML，headless 不可达）。
- e2e 第 8 项 `mean_reward` 已冻结（ADR-11），不重开；`mean_vehicle_count` 是唯一 ✗ 项。
- `runs/highM_decoded.xml` 是 G1 的输入路网；其它路网 / 合成路网上的行为需自行验证。

## 快速开始

```powershell
# 1) 编译 + 测试
cargo build --release
cargo test --release          # 必须全绿（数量以 CODE_WIKI.md §9 为准）

# 2) 启动 socket 服务（对应原版 startup - socket.bat）
.\target\release\liikesim-rs.exe serve `
  --net "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml" `
  --dt 0.1 --port 7000

# 2') 不想让服务端占一个控制台窗口（也不闪黑窗）⇒ 双击或 cscript 调用无窗启动器：
#     脚本 `scripts/start_sim.vbs`：双击 = 默认路网 + 端口 7000；也可传参 [路网.xml] [端口] [exe]（cscript / wscript 两种形式参数相同）
#     `cscript //nologo scripts\start_sim.vbs "…\roadNet\ramp_merge_2_zadao_highM.xml" 7000`
#     日志追加到 `runs\server_<端口>.log`；停止用 `scripts/stop_sim.vbs`（同样无窗）

# 3) 另开终端跑训练程序（与连原版 jar 完全相同的命令）
cd "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序"
D:\Desktop\ai-course\venv38\Scripts\python.exe main.py --mode baseline `
  --net "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml" `
  --baseline_speed_limit 108 --max_sim_time 3600 --preheat 180 --ctr_period 30 `
  --simulator_dir D:\Desktop\ai-course --output <输出目录>
```

不想起服务时，最快的一次验证是轨迹导出 + 验收表（约 53 s）：

```powershell
.\target\release\traj_diag.exe `  # stderr 会打 [stats] SimStats 全部诊断计数器
  "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml" `
  3700 runs\smoke.csv
cd tools; python r5_accept.py ..\runs\smoke.csv:smoke
```

现场/演示用的快速健康检查（起服 → 1 回合短 baseline → 断言 → 收尾，exit `0/1/2`）：

```powershell
powershell -ExecutionPolicy Bypass -File tools\verify.ps1
```

两回合重启确定性回归冒烟（`ep2 == ep1` 逐位断言，约 10–30 s）：

```powershell
python tools/e2e_restart_smoke.py
```

## 技术栈

| 层 | 选择 |
|---|---|
| 语言 | Rust 2024 |
| 依赖 | `quick-xml`（路网 XML）、`serde` + `serde_json`（协议）、`std::net`（TCP，不引 tokio） |
| 协议 | TCP **单行 JSON**：`{"clientRequestFunction": …, "clientRequestParameter": {…}}\n` |
| 外部 | 原版 `simapp-socket.jar`、训练程序 `main.py`（均不修改） |
| 诊断工具 | Python 3（`tools/`，无第三方依赖） |

## 文档导航

**先看这张表再决定读哪个文件**——各文档职责互斥，不要重复维护同一事实。

| 文档 | 写什么 | 什么时候读 |
|---|---|---|
| `AGENTS.md` | 行为规矩：开工 preflight、改动纪律、出口门、环境坑 | **每次开工第一份** |
| `CODE_WIKI.md` | 技术权威源：模块/接口/实现约束/开关全表/工具全表/数据格式/测试基线 | 动代码之前 |
| `PROJECT_REFERENCE.md` | 项目事实与决策：验收标准与状态、标定参数取舍、已知差异、基准数据、ADR；§8 只指向外部调研 | 想知道"为什么这么定" |
| `research/` | **外部生态调研**（一次性研究产物，会随生态过期）：Rust 交通仿真/V2X 对标物、可借鉴清单、已核实的错误说法 | 要拿外部实现做校验前 |
| `DEV_LOG.md` | 每轮的动机/改动/实测表/**否证清单** | **动手前必读**（已否证 20+ 条捷径） |
| `TO-TICKETS.md` | 活跃工单 + 已完成归档 | 认领任务 |
| `TECH_DEBT.md` | 未立项候选 + 复核关闭表 + 处置记录 | 提新候选前查重 |
| `KNOWLEDGE_BASE.md` | 知识库登记（vault / `project:` 字段 / persona 路径） | 预检、蒸馏选库 |

机械防漂移：`python scripts/doc_sync.py --check`（收尾必跑；已挂 `.git/hooks/pre-commit`，钩子不入库，重建见 `AGENTS.md` §5；CI 干净克隆用 `--check --skip-runs-refs` 跳过无 `runs/` 本地产物的引用校验）

## 目录

```text
src/          network.rs 路网解析 / geom.rs 纯几何（反解·边界垂距·前推点）/
              sim.rs 仿真内核（含两个子模块：sim/demand.rs 需求投放 / sim/vsl.rs RSU·VSL·BSM）/ 
              halt.rs 停驶判定的唯一谓词 / vehicle_api.rs 车辆实体族 23 条命令装配 + 22 属性 /
              signal.rs 信号相位构型·时钟·门控 / signal_api.rs 信号族 7 条命令装配 /
              server.rs socket 层 / main.rs CLI
src/bin/      parse_diag 解析诊断 / sim_diag 车辆数曲线 / traj_diag 轨迹导出
tools/        诊断与两侧对照工具（全表见 CODE_WIKI.md §7）
scripts/      doc_sync.py 文档机械校验 / start_sim.vbs·stop_sim.vbs 无窗启动停止（双击即用）
runs/         实测产物（勿提交；orig_*、r5/ 是基准，勿删）
```

模块职责、依赖方向、诊断开关（全部走环境变量 `LS_*`）详见 `CODE_WIKI.md` §1 / `wiki/modules.md` 与 `CODE_WIKI.md` §6。