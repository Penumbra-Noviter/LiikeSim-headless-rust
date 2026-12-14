# liikesim-rs

LiikeSim（`com.nj.simapp` 微观交通仿真）的 **headless Rust 重写**：复刻 7000 端口 socket 协议，
让 `训练程序/main.py` **零改动**接入，跑 baseline / train 闭环。

**为什么存在**：原版一回合墙钟 2451–3108 s，本实现 **81–90 s**（约 **30×** 加速），
所以"改一版机理、跑几十个配置对比"才成为可能。

## 当前状态

- **验收 3/8**（8 项硬指标见 `PROJECT_REFERENCE.md` §2）。批次 37 复刻原版停稳保持计时器后，
  `rsu_mean_halting` 由 0.043 升至 0.131，仍高于上界 0.001；`mean_vehicle_count` 与 `lane_changes` 进入目标带，
  `stop_events` 保持在带内；坡道速度、合流速度、注入率仍出带，端到端 `mean_reward` 本批未重测。
  本批目标是源码行为正确性，**不能视作整体验收判优**。数值唯一权威处：`PROJECT_REFERENCE.md` §2.2。
- **批次 39（2026-12-12，全量折回消费技术债候选）**：TD-120 纯重构（`SpawnHold` 枚举）已落地，G1 逐字节不变、`gate --full` 10/10 PASS；TD-123 e2e A/B 判负关闭（hold=4 比 hold=0 更少停车/更高奖励，方向与 batch 32 相反，归 §8.7 结构性口径）；TD-122 doc-scaffold 模板回推已落盘。TD-125 4 格 ZIP 网格全部否证（翻 `LS_ZIP_APPROACH=0` 崩停车机制；`k0` 比 `k5` 更少停车）并定位剩余缺口 = dwell 尾巴失控 + (3,1) 新停车群，已立项为下一批最小假设（timer 非续触/单次封顶），**未实现/未翻默认**。
- 默认构建**确定性**（sd = 0），基线轨迹指纹 `3636575E…630CFC9C` / **89,688,985 B**（批次 79 重冻结；权威值见 `PROJECT_REFERENCE.md` §2.3）
  （基线权威处 = `PROJECT_REFERENCE.md` §2.3，含批次 37 旧值与更早历史块；此不重复写哈希；`runs/r5/final.csv` 是 TD-38 前的旧基线，历史坐标，勿删勿改）。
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