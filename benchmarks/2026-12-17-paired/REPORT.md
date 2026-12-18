# 原版 Java vs liikesim-rs 受控配对测试报告（2026-12-17/18）

> 本文件是入库版报告（`benchmarks/2026-12-17-paired/`）。
> **原始运行产物（约 32.5 MB：每步 CSV、JVM 日志、stdout 等）留在本机 `runs/paired_bench_20261217/`，
> 被 `.gitignore` 忽略、未入库**；随报告入库的是 `harness.py`、`analyze.py`、`manifest.json`、
> `summary.json` 与两份 `gate_full_*.log`。测试未改任何仓库源码。

## 1. 受控配对设计

- 同一台机器、同一路网（`ramp_merge_2_zadao_highM.xml`）、同一个未修改的
  `训练程序/main.py`、同一组参数、同一端口 7000，**每次运行都启动全新的服务进程**：
  - `--mode baseline --max_sim_time 3600 --preheat 180 --ctr_period 30 --max_episode 1 --seed 42`
    （`baseline_speed_limit=108` 为默认；`--simulator_dir D:\Desktop\ai-course`；Python `venv38`）。
  - Rust 服务端：`target/release/liikesim-rs.exe serve --net <net> --dt 0.1 --port 7000`，
    启动前清空环境里的 `LS_*` 变量（默认路径）。
  - 原版服务端：`D:\Desktop\ai-course\jre\bin\java.exe -Dfile.encoding=UTF-8 -Djava.awt.headless=false`
    + Java 8 GC 日志参数（见 §4）+ `-jar D:\Desktop\ai-course\simapp-socket.jar`，
    CWD 设为每次运行的目录（jar 的 `communication_log/`、`conf/` 落在该目录）。
- **交替顺序**：`orig_1, rust_1, orig_2, rust_2, orig_3, rust_3`（3 对）。
- 每次运行由 `harness.py` 记录：起止时间、服务启动到端口就绪耗时、外部墙钟（Popen→退出）、
  `episodes.csv` 的 `wall_seconds`、episode 全部列、`simulation_steps.csv`、服务端日志、
  GC 日志、CPU 采样、端口释放检查；汇总在 `summary.json`。
- 实测环境指纹（`manifest.json`）：
  - 源码基线：**`2c9ecba`**（测试开始时当前 HEAD；核查期间另一会话继续提交到 `7f1ca88`、`425eb6b`）。
  - Rust 二进制：`target/release/liikesim-rs.exe` SHA256 `4fdb11de183f...81ded5b`（1,231,360 B）。
  - 原版 jar：SHA256 `5dbf6b7a53356fe6c0fcbe6d445ffe4d4067a2e36e4fa0632946e291d305d5d`（282,516,117 B），
    与 `PROJECT_REFERENCE.md` 记录的 `simapp-socket.jar` 哈希一致。
  - Java：`1.8.0_421`（HotSpot 25.421-b09），默认 ParallelGC（`PSYoungGen` + `ParOldGen`，见 §4）。
  - 全部 6 次运行：`status=complete`，`episode=1`，114 个控制窗口，`simulation_steps=36000/36000` 且
    `status` 全 `ok`、`error` 全空，`main.py` exit=0。

## 2. 墙钟结果

主指标 = `episodes.csv` 的 `wall_seconds`（同一份 `main.py` 在回合内从 reset 前计到回合结束，
包含服务端网络载入与全部 114 控制窗口；两侧同一口径）。另给外部墙钟（Python 启动→进程退出）。

| label | 引擎 | 顺序 | episode_wall_s | external_wall_s | mean_reward | stop_events | CPU 采样均值% |
|---|---|---:|---:|---:|---:|---:|---:|
| orig_1 | orig | 1 | 2231.889 | 2233.879 | −2.0085 | 193 | 13.20 |
| rust_1 | rust | 2 | 42.479 | 44.018 | −6.0457 | 387 | 9.03 |
| orig_2 | orig | 3 | 2274.415 | 2276.190 | −4.0444 | 309 | 9.60 |
| rust_2 | rust | 4 | 37.563 | 39.020 | −6.0457 | 387 | 12.35 |
| orig_3 | orig | 5 | 2221.808 | 2223.176 | −4.0987 | 321 | 8.82 |
| rust_3 | rust | 6 | 50.344 | 52.021 | −6.0457 | 387 | 12.60 |

汇总（`episode_wall_s`）：

| 组 | n | 中位 | 均值 | min | max | 样本 sd |
|---|---:|---:|---:|---:|---:|---:|
| 原版 | 3 | **2231.889** | 2242.704 | 2221.808 | 2274.415 | 27.921 |
| Rust | 3 | **42.479** | 43.462 | 37.563 | 50.344 | 6.447 |

逐对比值（orig_i / rust_i）：**52.54×、60.55×、44.13×**；中位 **52.54×**、均值比 **51.60×**、
观测范围 **44.13–60.55×**。外部墙钟比值：50.75×、58.33×、42.74×（均值比 49.85×）。

结论（限定在本测试条件内）：

- 受控交替、同机同脚本的 3 对实测支持“**端到端实际耗时为几十倍差距**”，本次为 **44–61×**；
  高于文档此前概称的 30–47×，但这是**当前优化后二进制（2c9ecba）**的结果，不应倒推历史数字。
- 这是“原版产品 vs 当前 Rust 实现”的端到端对比，**不是纯语言/纯引擎对比**：Rust 侧当前
  `episode_wall` 的约 80% 花在 Python/窗口间开销（见 §3 的步耗时合计），端到端比值被客户端压住。
- Rust 三次的 episode 行（去掉 `wall_seconds` 列）逐位相同（`mean_reward=-6.0457`、`stop=387`）；
  原版三次结果不同（`mean_reward` −2.0085/−4.0444/−4.0987，`stop` 193/309/321），
  即原版非确定性是真实的、Rust 默认确定性也是真实的。

## 3. 逐步骤耗时（`simulation_steps.csv`，36,000 步/回合）

| label | 步数 | 步耗时合计 s | 步均值 ms | 步 p50 ms | 步 p95 ms | 步 p99 ms | 步 max ms | 控制期 p99 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| orig_1 | 36000 | 2204.087 | 61.225 | 43.060 | 200.765 | 511.101 | 2585.203 | 518.096 |
| rust_1 | 36000 | 8.145 | 0.226 | 0.199 | 0.442 | 0.554 | 1.509 | 0.557 |
| orig_2 | 36000 | 2245.279 | 62.369 | 46.474 | 202.611 | 450.274 | 1414.386 | 455.542 |
| rust_2 | 36000 | 7.296 | 0.203 | 0.183 | 0.410 | 0.525 | 1.739 | 0.527 |
| orig_3 | 36000 | 2189.717 | 60.825 | 34.742 | 200.739 | 447.649 | 866.457 | 449.950 |
| rust_3 | 36000 | 10.363 | 0.288 | 0.271 | 0.534 | 0.685 | 2.474 | 0.689 |

- 步耗时合计比值（orig/rust）：**270.6×、307.7×、211.3×**。注意“步耗时”含两侧相同的
  逐请求 socket 往返，非纯 CPU 剖析；但它说明**服务端每步处理差距在数百倍量级**，端到端被 Python 侧摊薄。
- 回合墙钟 − 步耗时合计（约等于 Python 侧/窗口间开销）：原版 27.80/29.14/32.09 s；
  Rust 34.33/30.27/39.98 s。本次二进制的 Rust 引擎已把步合计压到 7–10 s，
  故 Rust 的端到端 wall 中主要剩余项是 Python 客户端（这一比例比早期预检的 45–48% 更高）。

## 4. 原版 JVM GC 实测（重点）

Java 8 参数：`-XX:+PrintGCDetails -XX:+PrintGCDateStamps -XX:+PrintGCTimeStamps
-XX:+PrintGCApplicationStoppedTime -Xloggc:<run_dir>/gc.log`。
GC 日志头部记录的 JVM 默认堆配置：`InitialHeapSize=531,429,184 B`（~507 MiB）、
`MaxHeapSize=8,502,866,944 B`、`UseParallelGC`；未额外设置 `-Xms/-Xmx`，保持原版默认。

| label | GC 事件数 | Young/Full | GC 总暂停 s | 占 episode 墙钟% | 单次最大 ms | p95 ms | 应用线程停止总时长 s（含非 GC safepoint） |
|---|---:|---:|---:|---:|---:|---:|---:|
| orig_1 | 5058 | 5052/6 | 14.533 | 0.651% | 452.953 | 3.472 | 15.352 |
| orig_2 | 5578 | 5571/7 | 14.341 | 0.631% | 463.158 | 3.315 | 15.220 |
| orig_3 | 2406 | 2403/3 | 7.689 | 0.346% | 442.934 | 4.290 | 8.083 |
| **合计** | **13042** | — | **36.563** | **0.543%**（36.563 / 6728.111 s） | 463.158 | — | — |

**把 GC 暂停全部扣掉后**，原版仍分别需 2217.4 / 2260.1 / 2214.1 s；对同一 Rust 值的比值仍为
**52.20× / 60.17× / 43.98×**。因此：

1. 原版的 GC 停顿是真实存在的（最大单次 0.443–0.463 s、p95 约 3.3–4.3 ms、
   三次共 0.54% 的墙钟时间），但**只占端到端时间的 0.35%–0.65%，不是 44–61× 差距的来源**。
2. GC 暂停与 step 窗口的重叠合计占 step 墙钟的 **0.650% / 0.627% / 0.343%**；
   有 GC 重叠的 step 确实更慢（均值 130–151 ms，无重叠 47–56 ms），但这是**拥堵/计算重的窗口
   allocation 更多 → 更容易触发 GC** 的混淆（平均每个受影响 step 的 GC 重叠仅约 2.6–3.2 ms，
   远不足以解释约 90–100 ms 的均值差）。本测试**不支持**“GC 是主要耗时来源”的因果说法。
3. Rust 没有 tracing GC（JVM 的 Stop-The-World GC 停顿在结构上不存在），这一机制性事实仍成立；
   但本次实测表明：**GC 抖动若作为“原版慢”的解释，最多只能解释 <1% 的墙钟**。
   剩余差距来自每步服务端开销（61 ms vs 0.2 ms/步）以及 Python 侧固定开销；
   本测试没有进一步把原版每步 61 ms 拆成 JavaFX 事件循环、逐车/逐窗对象分配、通信/统计、序列化等分量，
   因此“JavaFX 占大头”仍是未测假设，不是本报告结论。

## 5. `gate.py --full` 在当前 HEAD 的重跑

- 核查期间仓库被并行会话持续提交：HEAD 从 `491b6d4` → `2c9ecba`（23:05）→ `7f1ca88` → `425eb6b`。
- **最终当前 HEAD `425eb6b` 主工作树（干净）**：
  `python tools/gate.py --full` → **exit 0，12/12 PASS**：
  - build exit 0；`^warning:` 0；
  - tests：**769 passed**（lib 761 + main 7 + traj_diag 1），failed 0（另 1 个 doctest ignored）；
  - doc_sync PASS；G1 `447232A8…AB920EAB` / 89,437,420 B PASS；
  - proto_smoke 211/211 PASS（分节之和一致=True）；
  - corpora 5/5 PASS；bands 7/7 且指纹 `024c5c7c0b66…` PASS；self_test PASS；
  - switches 39 PASS；deps 空 diff PASS；churn 人写 +56/−22 = 78 ≤ 1000 PASS
    （未给 `--estimate-added/--estimate-deleted`，新规下 1.5× 只作提示、跳过提示不判 FAIL）。
  - 日志：`gate_full_425eb6b.log`（本目录）。
- 另外，在 `2c9ecba`（本次基准所用二进制对应提交）上以 `--estimate-added 110 --estimate-deleted 40`
  跑过一次：**12/12 PASS**，tests 768（lib 760 + main 7 + traj_diag 1），churn 人写 +98/−30 = 128；
  日志：`gate_full_2c9ecba.log`（本目录）。

## 6. 边界与诚实声明

1. **n=3/组**：只能给出原始值与观测范围，不能做强统计推断；本次未算置信区间。
2. **单机、单路网、单配置**，未做 CPU 隔离/绑核/关闭后台进程。CPU 采样均值 8.8%–13.2%，
   测试期间另一会话也在提交代码；交替顺序用于摊薄负载漂移，但不能消除它。
3. **原版与 Rust 的交通动力学不同**（原版 `new Random()` 未定种 ⇒ 三次结果不同）；
   因此这是“同一任务配置下的端到端产品对比”，不是逐车同轨迹的纯实现对比。
4. 原版用 `java.exe`（无窗）+ `-Djava.awt.headless=false` 启动，与历史 `startup - socket.bat`
   的 `javaw.exe` 只差控制台子系统；JVM 参数、jar 哈希、JRE 版本已记录。
5. 本次基准二进制的提交是 `2c9ecba`；结束时 HEAD 已是 `425eb6b`。如需“当前 HEAD 二进制的性能”，
   应重新跑一轮；本次 gate 则是在当前 HEAD `425eb6b` 上重跑的。
6. 先前“原版 100 回合链 102.7 h”的说法仍**不获本次数据支持**：按本次单回合均值 2242.7 s 外推
   100 回合约 62.3 h（原版训练回合另可能更慢）。没有单次 100 回合实测记录前，不应把这个数字当作实测事实。
7. 本测试未改源码、未替换任何现有基准；原始证据留在本机 `runs/paired_bench_20261217/`（未入库）。

## 7. 产物索引

**随本报告入库（`benchmarks/2026-12-17-paired/`）**

| 文件 | 内容 |
|---|---|
| `REPORT.md` | 本报告 |
| `harness.py` | 受控交替测试驱动（起服务、跑 main.py、GC 日志参数、CPU 采样、写 meta） |
| `analyze.py` | 读 `episodes.csv`/`simulation_steps.csv`/`gc.log`，算汇总与 GC 重叠 |
| `manifest.json` | 环境、哈希、参数、HEAD、JVM 参数 |
| `summary.json` | 3 对运行的汇总（每 run 的墙钟、GC、步级统计、比率） |
| `gate_full_425eb6b.log` / `gate_full_2c9ecba.log` | 两次 gate --full 原始输出 |

**仅保留在本机 `runs/paired_bench_20261217/`（未入库，约 32.5 MB）**

| 路径 | 内容 |
|---|---|
| `full1/{orig,rust}_{1,2,3}/meta.json` | 每次运行的完整元数据 |
| `full1/{orig,rust}_{1,2,3}/main.out.log` `main.err.log` `main_out/` | 每次运行的原始输出与 episode 数据 |
| `full1/orig_*/gc.log` | 原版三次 GC 明细日志 |
| `full1/{orig,rust}_{1,2,3}/simulation_steps.csv` | 每步耗时（36,000 行/回合） |
| `full1/runs.json`、`full1.harness.log`、`full1/analysis_stdout.txt` | 过程元数据与表格输出 |
| `smoke1/`、`smoke2/` | 参数与驱动冒烟（2 次 run） |
