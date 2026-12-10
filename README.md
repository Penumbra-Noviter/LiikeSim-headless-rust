# liikesim-rs

LiikeSim（`com.nj.simapp` 微观交通仿真）的 **headless Rust 重写**：复刻 7000 端口 socket 协议，
让 `训练程序/main.py` **零改动**接入，跑 baseline / train 闭环。

**为什么存在**：原版一回合墙钟 2451–3108 s，本实现 **81–90 s**（约 **30×** 加速），
所以"改一版机理、跑几十个配置对比"才成为可能。

## 当前状态

- **验收 2/8**（8 项硬指标见 `PROJECT_REFERENCE.md` §2）。落在带外的 6 项是
  `rsu_mean_halting`（0.043 vs 目标 0.10–0.13）、`mean_vehicle_count`（44.22 vs 48.7 ± 3）、
  `merge_speed_ms`（11.086 vs 11.7 ± 0.5）、`lane_changes`（2264 vs 2178 ± 3%）、
  注入率 edge1（0.616 vs ≥ 0.619，**TD-119 后跌破**）
  与端到端 `mean_reward`（TD-38 后 −3.0766 vs [−2.5, −1.5]；TD-118/TD-119/TD-78 未重测；仍在原版分布内）。
  **TD-38（批次 25）把 5/8 变成 3/8**：`merge` / `lane` 原本贴边，被 7.5 mm 的 `pos` 口径位移
  推出带外。**TD-118（批次 26）后仍 3/8**（`Connector.length` 改路段端点几何长，数值小幅移动但
  无一跨越带界）；**TD-119（批次 27）后 3/8 → 2/8**（补两个 Bezier 分支，`inject_edge1` 由
  0.619 恰在阈值跌到 0.616 —— 交接文档警告的「注入余量归零」兑现）；**TD-78（批次 28）后仍 2/8**
  （自然投放车默认保持 4 步，四项 ✗ 指标小幅向带内移、两个 ✓ 项未翻面）。这几批目标是**正确性**
  而非验收数字（用户明示接受）。数值唯一权威处：`PROJECT_REFERENCE.md` §2.2。
- 默认构建**确定性**（sd = 0），基线轨迹指纹 `5B3D9D77…D0EDA29ED` / **88,604,308 B**
  （TD-78 后重冻结，2026-12-10；`LS_SPAWN_HOLD_STEPS=0` 可回退到**旧指纹**——旧值与字节数登记在
  `PROJECT_REFERENCE.md` §2.3 的历史块，此处不重复写哈希；`runs/r5/final.csv` 是 TD-38 前的旧基线，历史坐标，勿删勿改）。
- 主线未解问题：**换道瓶颈在合流走廊的间隙/安全判定，不在目标车道选择**——
  早前记的「98.5% 卡在目标选择」是计数器归属错误造成的度量谎言（详见 `DEV_LOG.md`
  的 T-001a / T-001c 两节）。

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
#     脚本 `scripts/start_sim.vbs`：双击 = 默认路网 + 端口 7000；也可传参 [路网.xml] [端口] [exe]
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

机械防漂移：`python scripts/doc_sync.py --check`（收尾必跑；已挂 `.git/hooks/pre-commit`，钩子不入库，重建见 `AGENTS.md` §5）

## 目录

```text
src/          network.rs 路网解析 / geom.rs 纯几何（反解·边界垂距·前推点）/
              sim.rs 仿真内核 / vehicle_api.rs 车辆实体族 23 条命令装配 + 22 属性 /
              signal.rs 信号相位构型·时钟·门控 / signal_api.rs 信号族 7 条命令装配 /
              server.rs socket 层 / main.rs CLI
src/bin/      parse_diag 解析诊断 / sim_diag 车辆数曲线 / traj_diag 轨迹导出
tools/        诊断与两侧对照工具（全表见 CODE_WIKI.md §7）
scripts/      doc_sync.py 文档机械校验 / start_sim.vbs·stop_sim.vbs 无窗启动停止（双击即用）
runs/         实测产物（勿提交；orig_*、r5/ 是基准，勿删）
```

模块职责、依赖方向、诊断开关（全部走环境变量 `LS_*`）详见 `CODE_WIKI.md` §1 与 §6。