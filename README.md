# LiikeSim-rust

LiikeSim（`com.nj.simapp` 微观交通仿真）的 **Rust 重写**：实现 7000 端口 socket 协议，让 `训练程序/main.py` 零改动接入，跑 baseline / train 闭环；当前以 `serve` 服务形态交付。

受控配对实测（2026-12-18，3 对交替，标准 3600 s 单回合；基准二进制 `2c9ecba`）：Rust 中位 **42.5 s**（37.6–50.3 s）vs 原版 **2231.9 s**（2221.8–2274.4 s），约 **44–61×**（中位 52.5×）；原版 GC 暂停仅占墙钟 **0.54%**。100 回合训练实测 2.2 h（中位 64.4 s/回合，含训练与客户端开销）。详见 `benchmarks/2026-12-17-paired/REPORT.md`。

## 当前状态

- Socket 协议 **68 条命令全部实现**（含 11 条 legacy，见 `wiki/socket-api.md`）。
- 验收 **6/8**：轨迹 7 项 **6/7**（唯一 ✗ `mean_vehicle_count`）；e2e 第 8 项 `mean_reward` 按 ADR-11 冻结（当前默认实测 −6.0457）。逐项现值见 `PROJECT_REFERENCE.md` §2.2。
- 默认构建确定性（sd = 0），基线指纹 `447232A8…AB920EAB` / **89,437,420 B**（权威值见 `PROJECT_REFERENCE.md` §2.3）。
- 活跃工单 0，技术债候选 0（批次 132 消费 TD-204 + TD-205，候选区清零）。

## 范围与边界

- **支持**：base64 包装的路网 XML；Krauss 跟驰、LC2013 换道、zipper 合流、信号相位、VSL、BSM；`--dt` 默认 0.1 s；结果落盘默认 `C:\simfiles\`（`--result-dir` 可覆盖）。
- **尚未实现**：原版 JavaFX GUI（含收费站编辑器「应急车道」勾选）；GUI 不再作为项目排除项，后续按需演进。
- 默认基准只针对 `runs/highM_decoded.xml`；其它/合成路网需自行验证。

## 快速开始

```powershell
$NET = "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"

# 编译 + 测试
cargo build --release
cargo test --release

# 1) 启动服务（无窗启动：cscript //nologo scripts\start_sim.vbs $NET 7000）
.\target\release\liikesim-rs.exe serve --net $NET --dt 0.1 --port 7000

# 2) 另开终端运行训练程序（与原版 jar 命令一致）
cd "D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序"
D:\Desktop\ai-course\venv38\Scripts\python.exe main.py --mode baseline --net $NET `
  --baseline_speed_limit 108 --max_sim_time 3600 --preheat 180 --ctr_period 30 `
  --simulator_dir D:\Desktop\ai-course --output <输出目录>
```

## 验证

```powershell
powershell -ExecutionPolicy Bypass -File tools\verify.ps1   # 现场健康检查：起服→1 回合短 baseline→断言→收尾
python tools/e2e_restart_smoke.py                           # 两回合重启确定性回归（ep2 == ep1）
.\target\release\traj_diag.exe $NET 3700 runs\smoke.csv     # 无服务轨迹导出（约 2–5 s；旧版约 53 s）
```

全量门禁：`python tools/gate.py --full [--estimate-added <a> --estimate-deleted <b>]`（13 段；独立段默认并发 4 路、`--only g1,corpora` 可只跑指定段；票面预估可选——给了会按 1.5× 阈值打「超预估」提示、不阻断；人写 ≤ 1000 行是硬上限）；
文档防漂移：`python scripts/doc_sync.py --check`（CI 用 `--check --skip-runs-refs`）。

## 交付打包

```powershell
pwsh -File scripts\package_dist.ps1              # 编译 release → 二进制 + 必要文档 → dist\liikesim-rs-0.2.0-win64.zip
pwsh -File scripts\package_dist.ps1 -SkipBuild   # 跳过编译，用现有 target\release
```

产物在 `dist\`（已 gitignore）：zip + `使用说明.md` + `SHA256SUMS.txt`；收件人怎么用见 `scripts/dist_usage.md`（起 `serve` 后照常跑训练程序）。

## 技术栈

| 层 | 选择 |
|---|---|
| 语言 | Rust 2024 |
| 依赖 | `quick-xml`、`serde` + `serde_json`、`std::net`（无 tokio） |
| 协议 | TCP 单行 JSON：`{"clientRequestFunction": …, "clientRequestParameter": {…}}\n` |
| 工具 | Python 3（`tools/`，无第三方依赖） |

## 文档

| 文档 | 内容 |
|---|---|
| `AGENTS.md` | 行为规矩、开工 preflight、出口门、环境坑（开工先读） |
| `CODE_WIKI.md` | 技术权威源：模块、接口、约束、开关、工具、数据格式、测试基线 |
| `PROJECT_REFERENCE.md` | 验收标准与状态、标定取舍、已知差异、基准、ADR |
| `DEV_LOG.md` | 历轮动机、改动、实测表、否证清单（历史卷在 `devlog/INDEX.md`） |
| `TO-TICKETS.md` / `TECH_DEBT.md` | 工单与归档 / 技术债候选与复核关闭 |
| `KNOWLEDGE_BASE.md` | 知识库登记（vault / persona） |
| `research/` | 外部生态调研（一次性产物） |
| `benchmarks/` | 一次性实验报告与可复现脚本（受控配对基准等） |

## 目录

```text
src/         路网/几何/仿真内核/停驶谓词/各命令族/信号/socket/CLI
src/bin/     parse_diag / sim_diag / traj_diag
tools/       诊断、对照与验收工具（全表见 CODE_WIKI.md §7）
scripts/     doc_sync.py、start_sim.vbs / stop_sim.vbs
benchmarks/  一次性实验报告（2026-12-17 受控配对基准）
runs/        本地产物（勿提交；orig_*、r5/ 是基准，勿删）
```