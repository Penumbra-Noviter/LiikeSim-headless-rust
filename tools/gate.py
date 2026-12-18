#!/usr/bin/env python
"""gate.py —— 一键门禁：把 `AGENTS.md` §4 的 8 条出口门收成 `--fast` / `--full` 两条命令。

存在理由：出口门原先靠人逐条手搓（2026-12-03 `/retro`：一轮手搓 6 类命令共 21 次、两次输出被命令串拼接
污染、G1 哈希曾被手抄错）。**手抄的数字不是判据** ⇒ 硬常量全部写成本文件顶部常量、一个都不从文档读：
否则文档漂移时判据跟着漂，等于没判据。

`--fast`（提交前 ≈30 s）= build → warnings → tests → doc_sync；`--full`（收尾，并发默认 4 路）=
`--fast` 四段 + g1 → proto_smoke → corpora → bands → self_test → switches → deps → churn → api_surface。
**`--fast` 明确不含变更量核算**：`churn` 读
`git show --numstat HEAD`（**本票 commit**），而 `--fast` 是**提交前**跑的 —— 那时该 commit 还不存在，
读到的是上一票的改动面，只会得到「看起来核算过」的假绿（`AGENTS.md` §4 第 8 条末段要求的分工）。
`api_surface` 同理只在 `--full`（`scripts/api_surface_check.py` 比较 `HEAD^..HEAD` 的显式 `pub` 项，
拦「纯搬移」偷偷收窄公共 API，/retro #3）。

**并发（/retro #4，2026-12-18）**：`build`/`warnings` 先跑（一段 cargo build 同时产出两判据），
`tests` 串行跑（保留「build FAIL / tests FAIL ⇒ 后续段跳过」的早停语义），其余互不依赖的段
（g1 / proto_smoke / corpora / bands / self_test / switches / deps / churn / api_surface / doc_sync）
用线程池并发执行（`--jobs N`，默认 4；`--jobs 1` 回到串行）。各段临时文件互不重名，`proto_smoke`
在 gate 内固定用 7061/7062 端口（默认 7033/7036 会与语料 m4_dcp 的 7036 撞端口）；
**汇总顺序仍按 `SEGMENTS_FULL`**，逐段输出缓冲后按该顺序打印。

三值退出码：`0` 全 PASS；`1` 有 FAIL（逐段打印 Expected/Actual）；`2` **无法判定**（缺 `target/release`
产物、缺 `runs/highM_decoded.xml`、缺语料、git 不可用）。两值分不开「判过了且不合格」与「压根没判成」，
而后者是最危险的假绿（本仓知识库〈防漏项门禁的假绿比不设门禁更危险〉）；`1` 优先于 `2`（红已确定）。

`--self-test` 沿用同一套三值契约，但 `2` 有两种成因：①**无法判定**；②**样本过期**（`SELF_CASES` 的
`assumes` 声明值 ≠ 常量当前值 ⇒ 样本与常量对不上、判据根本没被对照）。后者独立成 `2` 是为了把
「常量变了」与「判据坏了」分开（TD-112：旧实现把前者误报成「判据已不灵敏」，下一个人照着错诊断去改判据）。

G1 轨迹（约 84 MB）与冒烟日志/结果目录全写**系统临时目录**、`finally` 删净；脚本**不写 `runs/`**
（基准数据目录，`AGENTS.md` §6）。注入点 `--expect-g1` / `--expect-g1-bytes` / `--root` / `--only`
只换输入、不改聚合语义；`--self-test` 用手写字面量锁住判据两侧，删掉任一判据体它立刻报红。

用法::

    python tools/gate.py --fast
    python tools/gate.py --full --estimate-added 330 --estimate-deleted 5
    python tools/gate.py --full --only g1 --expect-g1 0000
    python tools/gate.py --self-test
"""
from __future__ import annotations

import argparse
import difflib
import hashlib
import importlib.util
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import traceback
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Sequence

from _spawn import no_window

__all__ = [
    "CORPORA", "CORPUS_COUNT", "DEP_BASE_COMMIT", "G1_BYTES", "G1_SHA256", "HUMAN_LINE_MAX",
    "LS_SWITCH_COUNT", "PROTO_SMOKE_ASSERTS", "SELF_CASES", "SEGMENTS_EXTRA", "SEGMENTS_FAST",
    "SEGMENTS_FULL", "TEST_MIN_LIB", "TEST_MIN_MAIN", "TEST_MIN_PASSED", "Verdict", "WARNING_MAX",
    "aggregate", "count_warnings",
    "judge_api_surface", "judge_churn", "judge_deps", "judge_exit", "judge_g1", "judge_smoke",
    "judge_switches", "judge_tests", "judge_warnings", "main", "parse_numstat", "render",
]

# ---------------------------------------------------------------- 硬常量（写死，不读文档）

#: G1 默认轨迹：`traj_diag runs/highM_decoded.xml 3700 <csv>` 的产物指纹（SHA256 + 字节数双判据）。
#: 来源 `AGENTS.md` §4 第 7 条。**2026-12-10 重冻结（批次 28 / TD-78 票 C）**：自然投放车的保持期默认值
#: 由 0 翻成 `INJECT_SPAWN_HOLD_STEPS`（= 4，源码事实：`PedestrianYieldAdvisorImpl.java:43-50` 的
#: `clearFrameCount < 5` 时返回当前速度，对全体车生效）⇒ 默认轨迹已按预期改变；新值 = 两次独立
#: `traj_diag` 逐字节同值，且与票 A 的 `hold=4` 采集结果 `runs/td78_h4_a.csv` 逐字节相同
#: （`5B3D9D77…D0EDA29ED` / 88,604,308 B；物证 `runs/td78_r1.csv`）。旧值
#: `DE7EDADA…34AD9A79` / 88,407,979 B（TD-119）、`829CED40…3E477AB` / 88,165,215 B（TD-118）、
#: `4BF71A08…F557AA` / 88,337,791 B（TD-38）与 `FE8A93B2…DD58E19` / 88,189,982 B（TD-38 前）
#: 降为**历史坐标**（`runs/r5/final.csv` 仍是 TD-38 前的旧基线，勿删勿改）。
#: **回退装置**：`LS_SPAWN_HOLD_STEPS=0` 的产物仍是旧值 `DE7EDADA…34AD9A79` / 88,407,979 B
#: （逐字节等于 `runs/td119_r1.csv`）—— 这一条证明本批改动面**恰为默认值**。
#:
#: **2026-12-14 重冻结（批次 88 / T-88A）**：保持期从「速度冻结」改成**源码语义**——照跑速度链、
#: 终值取 `min(链, 当前速度)`（只禁加速、允许减速；源码 `VehicleFollower:83-84` 的 `if (cap < nextSpeed)`）
#: ⇒ 默认轨迹按预期改变。新值 = 两次独立 `traj_diag` 逐字节同值（`runs/b88_default_r1.csv` / `_r2.csv`）；
#: **回退装置** `LS_SPAWN_HOLD_FREEZE=1`（`runs/b88_freeze.csv`）逐字节等于旧值
#: `3636575E…630CFC9C` / 89,688,985 B ⇒ 本条证明改动面**恰为「保持期语义」**、无夹带。旧值降为历史坐标。
#: **2026-12-14 上一次重冻结（批次 79 / T-79A）**：`LS_NO_LC_RESET_HOP` **默认开**（进入 `Connection` 型
#: 连接器时清 4 个换道增益，源码 `UpdateVehicleLocation:219-230`）⇒ 新值当时 = 两次独立跑同值；回退装置
#: `LS_NO_LC_RESET_HOP=1` 的产物（`runs/b79_off.csv`）逐字节等于更早的 `18B5C1DA…` / 91,195,250 B。
G1_SHA256 = "447232A8E869E9EF03A76674C119223303E93D9254E70B9DE29FD424AB920EAB"
G1_BYTES = 89_437_420
G1_NET, G1_SECONDS = "runs/highM_decoded.xml", 3700

#: `bands` 段的**带定义指纹**：`r5_accept.bands_fingerprint()` = 目标带边界 + 指标口径分配的内容哈希
#: （TD-148-③，2026-12-14 批次 77）。`band_selfcheck.py` 只防「原版自己出带」，防不住「为了让我们的
#: 配置通过而单侧放宽带」——那种情况下原版仍进带、门禁仍绿。指纹让任何带改动都必须同步改这里：
#: 合法重锚（如 TD-142 的 merge 10.7–11.7）会同时更新两处；只为放水的改动会因指纹未同步而 FAIL。
#: 计算：`python -c "import sys;sys.path.insert(0,'tools');import r5_accept as r;print(r.bands_fingerprint())"`
BANDS_FINGERPRINT = "024c5c7c0b669faa66ebbbadc950d53d5e02e3800f3ca5bcf4b542318b605e93"

#: `^warning:` 上限 **18 —— 这是上限，不是目标值**。2026-12-06 实测 **16**（票 16 删 `FollowingModel` /
#: `debug_backlog` / `debug_arrival` 死代码降了 2，余量 0 → 2），仍写 18。理由抄 `AGENTS.md` §4 第 7 条
#: 原文：改成 16 后 16 立刻成新顶格，任何合法的小幅上升（如新增一个「先落地、后接线」的私有 helper 触发
#: `dead_code`）都会判 FAIL，逼人提前接线或加 `#[allow]` —— 两者都比「多 1 条警告」更差。上限的职责是
#: **防回归**，不是追当前值（全局 `AGENTS.md` §三 4 度量纪律：阈值一旦成为唯一目标，会从地板变成天花板）。
#: **若实测升到 17**，先查是不是新的真死代码，而不是先动这个数字。
WARNING_MAX = 18

#: 源码 `LS_*` 去重个数（§4 第 7 条；「零新增」是默认纪律，放开需用户批准并在 AGENTS.md 登记）。
#: 口径**复用 `scripts/doc_sync.py` 的 `SWITCH_RE`**（动态加载），不在本文件写第二份正则 —— 两处分叉时「开关数」
#: 会出现两个数，而本仓已为「第 N 份副本」付过三次账（TD-51/53/82）。
#: **26 → 27 的放开（2026-12-09，用户批准，T-003 seed）**：新增 `LS_SEED`（核可控随机种子，ADR-001 方案 B：
#: 仅接管 `Simulator.rng`，`obstacle_rng`/`DemandSource.rng` 不动；未设或非法值均落回旧硬编码常量 ⇒ G1 逐字节不变）。
#: **29 → 30（2026-12-13，用户批准，批次 50B T-50B）**：新增 `LS_ZIP_RELEASE_FRAMES`
#: （合流站放行的停驶帧数门槛，**标定项、默认 0 = 关 = 现行为**）。实测判负、未入默认：
#: `zip_release_hit` 绑定 537/86/48 次（N=10/15/20），dwell ≥2 s 6.1% → 0.6%（N=10），
#: 但 halting 0.131 → 0.144/0.150/0.139、stop_events 427 → 512/508/460，e2e `mean_reward`
#: −7.062 → −7.420、`stop_event_count_sum` 419 → 440。保留作对照。
#: **30 → 31（2026-12-14，用户批准，批次 65 T-65A）**：新增 `LS_CONN_LEADER_SAME_CONN`
#: （连接器相「同车道前车」只认同一条连接器的车，**源码对齐项、默认关 = 现行为**）。
#: 实测判负、未入默认：默认档 stop_events 427 → **474**（靠向原版 493）、veh 45.99 → 46.93，
#: 但 halting 0.131 → **0.148**、ramp 8.243 → **7.813**、merge 10.303 → **9.910**、inject 0.602 → **0.595**；
#: 源码字面成员集（`LS_ZIP_APPROACH=0`）下则**零效果**（stop 52 → 56、3 车组占比不变）。保留作对照。
#: **31 → 32（2026-12-14，批次 76 T-76B）**：新增 `LS_LC_LANE_WIDTH`
#: （换道横向完成阈值改用**单车道宽** 3.5 m，源码字面 `LC2013ModelImpl.java:1067`；
#: **默认关 = 现行为 = 路幅宽**）。实测判负、未入默认：翻默认后 `lane_changes` 2338 → **2576**、
#: halting 0.109 → **0.056**、stop 405 → **214**、merge 10.928 → **12.173**、veh 45.497 → **42.548**
#: ⇒ 2/7。保留作对照。详见 `DEV_LOG.md`〈批次 76〉与 `TECH_DEBT.md` 复核关闭表 TD-147。
#: **32 → 33（2026-12-14，批次 79 T-79A）**：新增 `LS_NO_LC_RESET_HOP`
#: （**默认开**：进入 **`Connection` 型**连接器时清 4 个增益累积器，源码字面
#: `UpdateVehicleLocation:219-230`；`=1` 关 = 旧默认，逐字节复现旧 G1）。
#: 批次 79 实测：默认开 ⇒ `lane_changes` 2338→**2135**（进带）、轨迹 5/7→**6/7**，G1 已重冻结。
#: **33 → 34（2026-12-14，批次 83 T-83A）**：新增 `LS_DEMAND_STACK`（**默认关**：需求侧改成原版
#: 「对象栈」模型——建栈固定 id/车型/计划秒、每秒 `pop()` LIFO、受阻带身份顺延到下一秒栈顶；
#: 源码 `VehicleBuilder.java:26-48` / `VehicleManagement.java:65-70,248-253`）。
#: 批次 83 实测：7 项仍 6/7、`veh` 44.73→**44.618**（零验收收益）⇒ 默认关保留作对照，
#: 已知差异 `PROJECT_REFERENCE.md` §4 #56。
#: **34 → 35（2026-12-14，批次 84 T-84B）**：新增 `LS_DEMAND_LAMBDA_2DP`（**默认关**：λ 按源码口径
#: 取 2 位小数——`CommonUtils.divideTwoDecimal` = float 除法 + `DecimalFormat("0.00")`；
#: 本路网期望需求 +0.4%）。批次 84 实测：7 项仍 6/7，`veh` 44.73→**44.889**（仍 ✗），
#: 但 `lane_changes` 余量 22→**7**、ramp 9.646→**9.482** ⇒ 默认关保留作对照，已知差异 §4 #57。
#: **35 → 36（2026-12-14，批次 88 T-88A）**：新增 `LS_SPAWN_HOLD_FREEZE`（**默认关** = 源码语义：
#: 保持期只禁加速、允许减速；`=1` 复现旧「速度冻结」行为，是逐字节回退装置）。
#: 批次 88 实测：7 项仍 6/7，`stop` 400→**392**、ramp 9.646→**9.793**、merge 11.311→**11.356**、
#: `lane_changes` 2135→**2145**（余量 22→32）、inject 0.644→0.645；`veh` 44.73→**44.603**（本已 ✗）。
#: G1 已重冻结（`3636575E…` → `447232A8…` / 89,437,420 B）。
#:
#: **`LS_*` 计数的唯一权威处 = `CODE_WIKI.md` §6 的 `env_switch_count` 机械标记**
#: （`doc_sync --write` 从源码去重重算 ⇒ 不会过期）。本常量的职责是**独立物理判据**：
#: 它不读文档，由 `scripts/doc_sync.py --check` 的「`LS_*` 副本一致性」段与标记互校
#: （源码去重 / 本常量 / §6 标记 三端同值；不一致时两端取值同时打印、由人裁定改哪端）。
#: ⇒ 改开关后**两处都要同步**：跑 `doc_sync --write` 重算标记，再改本常量。
LS_SWITCH_COUNT = 39
#: `cargo test --release`（**全部 target 累加**）的 passed 下限。
#:
#: **单位必须与判据同口径**（`td-cleanup` 复审 F-04）：判据量的是「所有 `test result:` 行累加」，
#: 所以地板也必须是**同一个累加值**。曾经把地板写成单目标 `lib` 的 667 而判据量累加 ⇒
#: `judge_tests(0, "667 passed")` 也 PASS，即 **bin 目标的 671 条全消失仍绿**（容忍量 671，等于没门）。
#: **新增测试必须同票抬高这个数**（否则新测试可以无声消失）：当前实测 lib 697 + bin 704 = **1401**
#: （`td-cleanup2` P01 新增 3 条 bin 测试后同步抬高）。改测试数时同步改这里 + `SELF_CASES` 的
#: `assumes` 与样本字面量；若只改常量不改样本，`--self-test` 会以 **exit 2「样本过期」** 提示（不是判据失效）。
#: **批次 50B 新增 5 条 lib 测试（`LS_ZIP_RELEASE_FRAMES` 三态 + 三条行为）**：1396 → **1401**
#: （本机实测 lib 697 + bin 704）。**评审补**：批次 50B 当时漏抬这个地板，本轮补齐。
#: **T-003 seed 新增 2 条 lib 测试（parse_seed + seed 三态）**：1349 → **1353**。
#: **TD-38 票 A 新增 3 条解析层测试（`network.rs`，被 lib 与 main 同编 ⇒ 两个 target 各 +3）**：
#: 1353 → **1359**（本机实测 lib 676 + bin 683；同一处数字在 `SELF_CASES` 里还有三份副本，必须同批改）。
#: **批次 76 T-76B 新增 1 条 lib 测试（`lc_lane_width_switch_uses_lane_width_not_road_width`，
#: `sim.rs` 被 lib 与 bin 同编 ⇒ 两个 target 各 +1）**：1403 → **1405**（本机实测 lib 699 + bin 706）。
#: **批次 79 T-79A 新增 1 条 lib 测试（`lc_reset_hop_clears_gains_only_on_connection_hops`，
#: `sim.rs` 被 lib 与 bin 同编 ⇒ 两个 target 各 +1）**：1405 → **1407**（本机实测 lib 700 + bin 707）。
#: **T-111E / TD-175 口径变更：1407 → 762**（不再「双 target 各编一遍」）。
#: `src/main.rs` 的 26 条私有 `mod` 改为 `use liikesim_rs::{…};` 后，模块测试只编一遍 ⇒
#: 累加 = **lib 755 + main 7 = 762**（本机 `cargo test --release` 实测；前值 1517 = 755 + 762 双编）。
#: 判别力不变：bin target 测试全消失 ⇒ 累加掉到 755 < 762 ⇒ 仍 FAIL（见 `SELF_CASES` 那一对）。
#: **批次 111 期末四轴 Falsify 补 2 条 lib 测试（acc 侧 clamp + 短上游 `min` 下界）**：762 → **764**
#: （本机实测 lib 757 + main 7；模块测试仅 lib 编译 ⇒ 只 +2）。
#: **批次 112 T-112C（TD-181）按 target 分列地板**：此前只比总地板 —— `lib 764 passed` 独占
#: （`main.rs` 7 条全消失）或 lib 多 7 条、main 少 7 条都仍 PASS（实测假绿已复现）。
#: 现在 `lib` 与 `main` 各有自己的地板，总地板 = 两者之和（不手抄第二个数字，保持同口径）。
#: 判别面在 `judge_tests`：按 `cargo test` 的 `Running unittests <路径>` 标题行归属（`src/lib.rs`
#: ⇒ lib、`src/main.rs` ⇒ main，`\` 与 `/` 都认；其他目标与 `Doc-tests` 只计入总 passed/failed）。
#:
#: **批次 132 T-132B（TD-205）：757 → 799，总地板 764 → 806。**
#: 批次 112 之后 lib 从 757 长到 800，地板一直没跟 ⇒ **43 条 lib 测试可以被删而 `tests` 段仍绿**
#: （门禁从「防回归」退化成「防雪崩」）。本次抬到**跨平台最小实测值**：
#: `src/result_api.rs` 有一条 `#[cfg(windows)]` 用例（Windows 强制字节范围锁注入 write 失败，
#: Linux 的 flock 是劝告式锁、构造不出该分支），故 lib = **800（Windows）/ 799（Linux）**、
#: 取 **799** 作地板，两条腿都不假红；main 恒 7 ⇒ 总地板 = 799 + 7 = **806**。
#: 这条 Windows 差值是**结构性**的，不是漏抬：地板取跨平台最小值，Windows 多出来的 1 条
#: 由平台矩阵覆盖（`.github/workflows/ci.yml` 的 ubuntu + windows 双腿），不再写进地板。
#: 维护口径不变：**新增测试同票抬高**（抬到新的跨平台最小值），删除/合并测试时同票下调。
#: **批次 135 T-135A：测试地板按跨平台最小实测值重定 799 → 797（总地板 806 → 804）。**
#: 删除 `src/sim/protocol.rs` 的 8 条 source-scan 自测（Simulator 字段私有化后已无守护对象，
#: T-134D 降级为文档性检查，本票删除）；同票按「删除/合并测试时同票下调」重定地板到实测：
#: lib = 798（Windows）/ 797（Linux）⇒ 取 797 + main 7 = 804。
TEST_MIN_LIB, TEST_MIN_MAIN = 797, 7
#: `cargo test --release`（**全部 target 累加**）的 passed 下限 = 分目标地板之和。
TEST_MIN_PASSED = TEST_MIN_LIB + TEST_MIN_MAIN
#: `proto_smoke.py` 断言项数 + 对拍语料份数（§4 第 6 条：不得带着少掉的断言通过；清单加一行 + 份数同步
#: 改，两者必须是同一份清单）。
PROTO_SMOKE_ASSERTS, CORPUS_COUNT = 211, 5
#: §4 第 8 条：人写逻辑行上限（**阻断**）。`ESTIMATE_RATIO` = 超票面预估的**提示**倍数阈值：
#: **2026-12-18 用户指示：`A > 1.5a` 或 `B > 1.5b` 由阻断门禁降为提示** —— 超过时 churn 段仍 PASS，
#: 只在 detail 打「提示（不阻断）…」。1.5 这个数保留为提示口径（T-126D 实测：零逻辑的整块左移缩进
#: + 调用点机械改写把人写行推到 2.0–2.5× ⇒ 旧 FAIL 是假红；真正该拦的 API 收窄/封装缺失在四轴评审）。
HUMAN_LINE_MAX, ESTIMATE_RATIO = 1000, 1.5
#: §4 第 7 条「`Cargo.toml`/`Cargo.lock` 零 diff」的**批基线**（「零 diff」相对批基线而言，见
#: `CONSENSUS.md` §1 第 6 条）。换批时改这一行 —— 本脚本唯一的日期敏感常量。
#: **2026-12-17 重定（批次 116 T-116A / TD-184）**：旧值 `97bf0b1d6…` 已不在当前 git 历史
#: （`git cat-file -t 97bf0b1d6` 报 Not a valid object name；本库现存最早提交 = 初始提交 `0fb455f`，
#: 也是 `Cargo.toml`/`Cargo.lock` 的唯一改动提交）。取下面这个完整 hash 作新基线：
#: `git diff 0fb455f82ed7.. -- Cargo.toml Cargo.lock` 实跑为空（零 diff）。
DEP_BASE_COMMIT = "0fb455f82ed77bbd62e350b2f0518bfe3cb1f49c"
DEP_FILES = ("Cargo.toml", "Cargo.lock")
#: `doc_sync --write` 派生的机械语料目录（§4 第 8 条：不进人写分母）；`MARKER_FILES` = 带标记块的文档，
#: 块**内**的重算行按机械计、块外叙述仍按人写计。
MECHANICAL_ROOTS, MARKER_FILES = ("tools/golden/", "wiki/test-list.md"), ("CODE_WIKI.md",)
#: 5 份对拍语料，顺序与 `AGENTS.md` §4 第 6 条逐条对应；`None` = 不带 `--golden`（默认 M2）。
CORPORA: tuple[str | None, ...] = (
    None, "tools/golden/m4_datacapture/m4_dcp.json", "tools/golden/m4_datacapture/m4_empty.json",
    "tools/golden/m5_obstacles/m5_obstacles.json", "tools/golden/m6_people_nmv/m6_people_nmv.json")

SEGMENTS_FAST = ("build", "warnings", "tests", "doc_sync")
SEGMENTS_EXTRA = ("g1", "proto_smoke", "corpora", "bands", "self_test", "switches", "deps", "churn",
                  "api_surface")
SEGMENTS_FULL = SEGMENTS_FAST + SEGMENTS_EXTRA
PASS, FAIL, UNDETERMINED, PARTIAL = "PASS", "FAIL", "无法判定", "部分"

_WARNING_LINE = re.compile(r"^warning:", re.M)  # 与 §4 第 7 条 Select-String 同口径
_TEST_RESULT = re.compile(r"test result: (?:ok|FAILED)\. (\d+) passed; (\d+) failed")
_RUNNING_LINE = re.compile(r"^Running\b(.*)$")
_SMOKE_PASS, _SMOKE_SUM = re.compile(r"通过 (\d+)/(\d+)"), re.compile(r"分节之和 (\d+) == 总 (\d+)：一致")
_NUMSTAT = re.compile(r"^(\d+|-)\t(\d+|-)\t(.+)$")
_MARKER_BEGIN, _MARKER_END = "<!-- doc_sync:begin", "<!-- doc_sync:end -->"


@dataclass(frozen=True)
class Verdict:
    """一段门禁的结论：判成什么、期望什么、实际什么、不通过时怎么处置。"""

    name: str
    status: str
    expected: str
    actual: str
    detail: str = ""

    def line(self) -> str:
        """渲染成一行 `[状态] 段名 期望 … / 实际 …`。"""
        return f"[{self.status}] {self.name:<12} 期望 {self.expected} / 实际 {self.actual}"


def _v(name: str, ok: bool, expected: str, actual: str, detail: str = "") -> Verdict:
    """PASS / FAIL 两态结论的简写（`ok` 为假时 `detail` 说明怎么处置）。"""
    return Verdict(name, PASS if ok else FAIL, expected, actual, "" if ok else detail)

# ---------------------------------------------------------------- 判据（纯函数，自检覆盖）


def count_warnings(output: str) -> int:
    """统计编译器输出里以 `warning:` 开头的行数。"""
    return len(_WARNING_LINE.findall(output))


def judge_warnings(count: int) -> Verdict:
    """`count ≤ WARNING_MAX` 为 PASS（上限降到 15 而实测 16 ⇒ FAIL，即可失败性三态之一）。"""
    return _v("warnings", count <= WARNING_MAX, f"^warning: ≤ {WARNING_MAX}", str(count),
              "警告上升：先查是不是新的真死代码，别先动上限（AGENTS.md §4 第 7 条）")


def judge_tests(returncode: int, output: str) -> Verdict:
    """exit 0、全部目标 `failed == 0`、累加 `passed ≥ TEST_MIN_PASSED`，**且按 target 分列**
    `lib ≥ TEST_MIN_LIB` / `main ≥ TEST_MIN_MAIN`；找不到汇总行或无法归属 ⇒ 无法判定。

    **按 target 分列地板**（TD-181，批次 112 T-112C；批次 132 T-132B 抬到跨平台最小实测）：
    `cargo test` 会为每个 target 各打标题行 `Running unittests <路径> (...)` 与一行 `test result:`。
    旧实现只把各汇总行求和后与总地板比 —— `lib 806 passed` 而 `src/main.rs` 的 7 条全消失
    （或 lib 多 7 条、main 少 7 条）仍 PASS（实测假绿）。
    现在按标题行归属：路径以 `src/lib.rs` 结尾 ⇒ `lib`、以 `src/main.rs` 结尾 ⇒ `main`
    （Windows `\\` 与 POSIX `/` 都认）；其他目标（`src/bin/*` 等）与 `Doc-tests` 行只计入总
    passed/failed、不计入分目标地板；遇 `Doc-tests` 行清空当前目标。
    **有汇总行但一条 `Running` 标题行都没有**（无法归属）⇒ **无法判定**（不是 FAIL：
    「没判成」与「判了不合格」必须分开）。

    **按全部目标累加**（`td-cleanup` 修复轮）：`cargo test --release` 会为每个 target 各打一行
    `test result:`（lib 与 bin 各有自己的用例）。旧实现只读**第一行**，于是 `src/main.rs` 里的
    4 条 `serve_args_*` 从未被任何门禁覆盖 —— D03 新增的 CLI 校验测试就长在那个文件里。
    现在 `passed` / `failed` 按所有汇总行求和。

    找不到 `test result:` 行不是 PASS：那说明测试压根没跑起来（编译失败、参数错），与「跑了全绿」是两件
    事 —— 「没判成」与「判了且合格」必须分开。
    """
    passed = failed = 0
    lib_passed = main_passed = 0
    cur: str | None = None
    saw_result = False
    saw_target = False
    for raw in output.splitlines():
        line = raw.strip()
        if line.startswith("Doc-tests"):
            cur = None
            continue
        m_run = _RUNNING_LINE.match(line)
        if m_run:
            tokens = m_run.group(1).split()
            if tokens and tokens[0] == "unittests":
                tokens = tokens[1:]
            path = tokens[0].replace("\\", "/") if tokens else ""
            if path.endswith("src/lib.rs"):
                cur = "lib"
            elif path.endswith("src/main.rs"):
                cur = "main"
            else:
                cur = None
            saw_target = True
            continue
        m = _TEST_RESULT.search(line)
        if m:
            saw_result = True
            p, f = int(m.group(1)), int(m.group(2))
            passed += p
            failed += f
            if cur == "lib":
                lib_passed += p
            elif cur == "main":
                main_passed += p
    expected = (f"exit 0 / passed ≥ {TEST_MIN_PASSED}（lib ≥ {TEST_MIN_LIB} / main ≥ {TEST_MIN_MAIN}）"
                f" / failed 0")
    actual = (f"exit {returncode} / passed {passed} / failed {failed} / "
              f"lib {lib_passed} / main {main_passed}")
    if not saw_result:
        return Verdict("tests", UNDETERMINED, expected,
                       f"exit {returncode}，输出里找不到 `test result:` 行",
                       "测试没跑起来 ≠ 测试全绿（编译失败/参数错都落到这里）")
    if not saw_target:
        return Verdict("tests", UNDETERMINED, expected,
                       f"exit {returncode} / passed {passed} / failed {failed}，"
                       "有 `test result:` 行但找不到 `Running ...` 目标标题行（无法按 target 归属）",
                       "目标标题行缺失 ⇒ 分目标地板（lib/main）没法判 ≠ 判了不合格")
    shortfalls: list[str] = []
    if returncode != 0:
        shortfalls.append(f"exit {returncode} ≠ 0")
    if failed != 0:
        shortfalls.append(f"failed {failed} ≠ 0")
    if passed < TEST_MIN_PASSED:
        shortfalls.append(f"passed {passed} < {TEST_MIN_PASSED}")
    if lib_passed < TEST_MIN_LIB:
        shortfalls.append(f"lib {lib_passed} < {TEST_MIN_LIB}")
    if main_passed < TEST_MIN_MAIN:
        shortfalls.append(f"main {main_passed} < {TEST_MIN_MAIN}")
    ok = not shortfalls
    return _v("tests", ok, expected, actual,
              f"不达标：{'；'.join(shortfalls)}。测试红或数降 ⇒ 修到全绿；"
              "测试数怎么变以 CODE_WIKI.md §9 的机械标记为准")


def judge_exit(name: str, expected: str, returncode: int, output: str = "") -> Verdict:
    """命令 exit 0 为 PASS（`build` 段与各语料对拍用）。"""
    tail = "" if returncode == 0 else "：" + " ".join(
        ln.strip() for ln in output.splitlines() if ln.strip())[-160:]
    return _v(name, returncode == 0, expected, f"exit {returncode}{tail}",
              "照上方输出处置（漂移类问题见各工具自带的处置提示）")


def judge_bands_fp(actual: str | None, expect: str = BANDS_FINGERPRINT) -> Verdict:
    """`bands` 段的第二判据：带定义指纹必须等于常量（`expected` 可注入，供自检）。

    `actual is None` = 无法加载 `tools/r5_accept.py` ⇒ 无法判定（不是 PASS、也不是 FAIL）。
    """
    if actual is None:
        return Verdict("bands", UNDETERMINED, f"带定义指纹 == {expect[:12]}…",
                       "加载 tools/r5_accept.py 失败", "缺工具 ⇒ 无法判定")
    return _v("bands", actual == expect, f"带定义指纹 == {expect[:12]}…", f"{actual[:12]}…",
              "带定义被改而 gate.py 的 BANDS_FINGERPRINT 未同步：合法重锚要两处一起改；"
              "只是为了让我们的配置通过而放宽带 ⇒ 不允许（TD-148-③）")


def judge_g1(sha256: str, size: int, expect_sha: str, expect_bytes: int) -> Verdict:
    """SHA256 **与**字节数都等于期望值才 PASS（缺一不可）。

    字节数是独立的第二判据：只比哈希时「产物被截断却被重新算过」看不出来，只比字节数时任何等长改动都会
    漏；两者一起比才是 `AGENTS.md` §1 的「逐字节」口径。
    """
    return _v("g1", sha256.upper() == expect_sha.upper() and size == expect_bytes,
              f"{expect_sha.upper()} / {expect_bytes} B", f"{sha256.upper()} / {size} B",
              "默认轨迹变了：本批硬前提是 G1 逐字节冻结（CONSENSUS §1 第 1 条）")


def judge_smoke(returncode: int, output: str) -> Verdict:
    """exit 0 **且**总项数 == [`PROTO_SMOKE_ASSERTS`] 且 `分节之和 == 总` 一致。

    §4 第 6 条原文「不得带着少掉的断言通过」⇒ 只看 exit 0 不够，必须核对末尾自打印的两行。
    """
    hit = _SMOKE_PASS.search(output)
    if hit is None:
        return Verdict("proto_smoke", UNDETERMINED, f"exit 0 且 {PROTO_SMOKE_ASSERTS} 项通过",
                       f"exit {returncode}，输出里找不到 `通过 N/N` 汇总行",
                       "冒烟没跑起来 ≠ 冒烟全绿")
    passed, total = int(hit.group(1)), int(hit.group(2))
    consistent = _SMOKE_SUM.search(output) is not None
    detail = ""
    if returncode == 0 and not consistent:
        detail = "分节之和与总数不一致（有断言未分组）⇒ 不得通过"
    elif returncode == 0 and total != PROTO_SMOKE_ASSERTS:
        detail = (f"断言数 {total} ≠ {PROTO_SMOKE_ASSERTS}：不得悄悄删断言；确属新增则同步改 "
                  "AGENTS.md §4 第 6 条与本文件的 PROTO_SMOKE_ASSERTS")
    return _v("proto_smoke", returncode == 0 and passed == total == PROTO_SMOKE_ASSERTS and consistent,
              f"exit 0 / {PROTO_SMOKE_ASSERTS} 项通过 / 分节之和一致",
              f"exit {returncode} / 通过 {passed}/{total} / 分节之和一致={consistent}", detail)


def judge_switches(names: set[str]) -> Verdict:
    """去重后**恰好**等于 [`LS_SWITCH_COUNT`]（双向判：多了不许新增，少了要说明）。"""
    return _v("switches", len(names) == LS_SWITCH_COUNT, f"LS_* == {LS_SWITCH_COUNT}",
              f"{len(names)}" + (f"（{', '.join(sorted(names))}）" if names else ""),
              "增减开关都要先改 AGENTS.md §4 第 7 条并说明理由（本批共识：零新增）")


def judge_deps(diff_text: str | None, base: str) -> Verdict:
    """`git diff <base> -- Cargo.*` 为空才 PASS；`None`（命令没跑成）⇒ 无法判定。

    `None` 绝不等于「没有 diff」—— 把「git 跑不起来」当成「零 diff」是本脚本最想防的假绿。
    """
    if diff_text is None:
        return Verdict("deps", UNDETERMINED, f"{base[:9]} 起 Cargo 零 diff",
                       "git 不可用或批基线不可解析", "git 跑不起来时不给结论")
    empty = not diff_text.strip()
    return _v("deps", empty, f"git diff {base[:9]} -- {' '.join(DEP_FILES)} 为空",
              "空" if empty else diff_text.strip().replace("\n", " "),
              "零新增依赖是本批硬门（Cargo.toml / Cargo.lock 零 diff）")


def judge_api_surface(returncode: int, output: str = "") -> Verdict:
    """`api_surface` 段（/retro #3）：`scripts/api_surface_check.py` 的三值退出码映射。

    `0` = 无未声明 public 项移除/收窄且纯搬移声明不矛盾；`1` = 有违规；`2` = **无法判定**
    （git 不可用 / 取不到 `HEAD^` / diff 失败）—— `2` 绝不折成 PASS。
    """
    expected = "exit 0（无未声明 public 项移除/收窄；纯搬移票面不矛盾）"
    tail = " ".join(ln.strip() for ln in output.splitlines() if ln.strip())[-220:]
    if returncode == 0:
        return _v("api_surface", True, expected, "exit 0")
    if returncode == 2:
        return Verdict("api_surface", UNDETERMINED, expected,
                       "exit 2" + (f"：{tail}" if tail else ""),
                       "git 不可用或取不到 HEAD^ ⇒ 无法判定 ≠ 通过")
    return _v("api_surface", False, expected, f"exit {returncode}" + (f"：{tail}" if tail else ""),
              "public 项被删除/收窄/改签名而未声明：改回签名（纯搬移只挪位置），"
              "或在该提交说明里加 `API-SURFACE: <name>` 一行声明")


def parse_numstat(text: str) -> list[tuple[int, int, str]]:
    """`git show --numstat --format=` 输出 → `[(新增, 删除, 路径)]`（二进制列 `-` 按 0 计）。"""
    rows: list[tuple[int, int, str]] = []
    for line in text.splitlines():
        m = _NUMSTAT.match(line)
        if m:
            rows.append((0 if m.group(1) == "-" else int(m.group(1)),
                         0 if m.group(2) == "-" else int(m.group(2)), m.group(3)))
    return rows


#: `git diff --color-moved=blocks` 判为「搬移」的行前缀色（本脚本用 `-c` 强制成 magenta/cyan，
#: 不依赖用户配色；见 [`_moved_lines`]）。搬移行两侧都染同一个色，故按 `+`/`-` 分别计数。
_MOVED_LINE_RE = re.compile(r"^\x1b\[(?:1;)?(?:35|36)m([+-])")


def count_moved_lines(diff_text: str) -> tuple[int, int]:
    """从 `git diff --color=always --color-moved=blocks` 的文本里数搬移行 → (新增侧, 删除侧)。

    **只认 `--color-moved` 真给的染色**，不做内容交集之类的近似：内容相同的「复制」若在 diff 里
    没有成对的删除侧，git 不会染色 ⇒ 复制不会被当搬移（这是本判据的安全方向）。
    """
    added = sum(1 for ln in diff_text.splitlines() if (m := _MOVED_LINE_RE.match(ln)) and m.group(1) == "+")
    deleted = sum(1 for ln in diff_text.splitlines() if (m := _MOVED_LINE_RE.match(ln)) and m.group(1) == "-")
    return added, deleted


def judge_churn(added: int, deleted: int, mech_added: int, mech_deleted: int,
                estimate: tuple[int, int] | None, binaries: Sequence[str] = (),
                moved: tuple[int, int] = (0, 0),
                ws: tuple[int, int] | None = None) -> Verdict:
    """§4 第 8 条：人写逻辑行（Σ增+Σ删−机械−**搬移**−**纯空白变化**）≤ [`HUMAN_LINE_MAX`]（**阻断**）；
    超票面预估 [`ESTIMATE_RATIO`]× 与「未给预估」只作**提示**（写进 detail，不改变 PASS）。

    **2026-12-18 用户指示：1.5× 判据从阻断门禁降为提示**。实测依据（批次 126 T-126D）：解除
    `impl Simulator` 块须把 154 行整体左移 4 空格 + 27 处调用点机械改写 ⇒ 人写行 2.0–2.5× 预估、
    churn 判 FAIL，但**逻辑改动为零**（G1 逐字节 + 归一化等价校验）；而真正值得拦的 API 收窄 /
    封装缺失由四轴评审抓到（现在另由 `api_surface` 段机械拦）。⇒ 提示保留可见性，不保留阻断力；
    `> HUMAN_LINE_MAX` 的硬上限仍是 FAIL。

    **`ws`（/retro #4，2026-12-18）**：`git show -w --numstat` 的 (增, 删) 总数。给了它时**人写基线**
    用 `-w` 口径（纯前导/内部空白变化的行不计增删），`added`/`deleted` 仍作为原始总数展示。
    理由：`-w` 在 T-126D 实测把 354 行降到 144 行（154 行整体左移 4 空格全是「只改空白」）；
    旧口径把整块去缩进/缩进当人写，1000 行硬上限遇大块 left-shift 仍可能假红。
    `ws=None` 时退回原始总数（旧行为，自检样本兼容）。

    **口径：机械行/搬移行按侧各自扣除，1.5× 提示也判在扣除后的人写侧**（`td-cleanup` 修复轮，D01-fix）。
    旧实现在这里只用 `human` 判 1000 行上限，1.5× 却判在**原始** `added`/`deleted` 上 ⇒
    任何碰 `src/sim.rs` 的票都会结构性假红：`CODE_WIKI.md` 的 `test_list` 行号随 `sim.rs` 整体位移，
    重算行全在 `<!-- doc_sync:begin/end -->` 标记块内（属机械行），却被算进分子。
    实测（D06）：`+216/−168，机械 337 ⇒ 人写 47`，旧实现仍报「新增 +216 > 1.5×38」⇒ FAIL，
    而按 §4 口径 ① 人写仅 47 ≤ 57 ⇒ 应 PASS。§4 原文「变更量**扣掉** ② 之后的数字」是同一个分母，
    预估 `+a/−b` 也是人写口径 ⇒ 两侧必须同口径比。

    **`moved`**（批次 85）：`git --color-moved=blocks` 判定的搬移行数 → (新增侧, 删除侧)，
    按侧扣除后才是「人写」。这是 §4 第 8 条〈机械性搬移例外〉的**机械化落点**：整块搬移不计人写，
    但搬移里夹的新增/删除仍计（染色只覆盖真正被搬的块）。**复制不算搬移**（无删除侧即不染色）。

    `estimate` 为空时只判 1000 行上限、跳过超预估提示 ⇒ 状态仍 `PASS`（2026-12-18 前是 `部分`/exit 2；
    1.5× 降为提示后缺预估不再构成阻断）。
    """
    moved_added, moved_deleted = moved
    base_added, base_deleted = ws if ws is not None else (added, deleted)
    # 单侧扣除不得把某侧压成负数（机械块/搬移块整段重写时理论上可能出现单侧倒挂）⇒ 夹到 0。
    human_added = max(base_added - mech_added - moved_added, 0)
    human_deleted = max(base_deleted - mech_deleted - moved_deleted, 0)
    human = human_added + human_deleted
    actual = f"+{added}/−{deleted}"
    if ws is not None:
        actual += f"（-w 略纯空白后 +{ws[0]}/−{ws[1]}）"
    actual += (f"，机械 +{mech_added}/−{mech_deleted}，"
               f"搬移 +{moved_added}/−{moved_deleted} ⇒ "
               f"人写 +{human_added}/−{human_deleted} = {human}")
    if binaries:
        actual += f"；二进制（按 0 计）: {', '.join(binaries)}"  # §4 第 8 条：必须具名列出
    if human > HUMAN_LINE_MAX:
        return Verdict("churn", FAIL, f"人写逻辑行 ≤ {HUMAN_LINE_MAX}", actual,
                       f"人写 {human} > {HUMAN_LINE_MAX}：拆票，或走 §4 第 8 条的〈粒度例外申报〉")
    expected = f"人写逻辑行 ≤ {HUMAN_LINE_MAX}"
    if estimate is None:
        return Verdict("churn", PASS, expected, actual,
                       "提示（不阻断）：未给 --estimate-added/--estimate-deleted ⇒ 1.5× 超预估提示未输出")
    est_add, est_del = estimate
    over = [f"人写新增 +{human_added} > {ESTIMATE_RATIO}×{est_add}"] * (
        human_added > ESTIMATE_RATIO * est_add) + [
        f"人写删除 −{human_deleted} > {ESTIMATE_RATIO}×{est_del}"] * (
        human_deleted > ESTIMATE_RATIO * est_del)
    if over:
        return Verdict("churn", PASS, expected, actual,
                       "提示（不阻断）：" + "；".join(over) + "：确属超预估请在收尾汇报写"
                       "「超预估：+A/−B vs +a/−b，原因：…」并记 DEV_LOG 预测偏差"
                       "（2026-12-18 起 1.5× 仅提示，不判 FAIL）")
    return Verdict("churn", PASS, expected, actual, "")


def aggregate(verdicts: Sequence[Verdict]) -> int:
    """折成三值退出码：有 FAIL ⇒ 1；否则有「无法判定」**或「部分」**⇒ 2；否则 0。

    **`部分` 必须折成 2，不能折成 0**（`td-cleanup` 修复轮 F-01）：`部分` 的定义是
    「该段没有完整判成」（例如某段只判了子判据、其余判据因缺输入没跑）。若让它落进 0，
    `--full` 就会在「某条判据从未执行」的情况下报 PASS 且 exit 0 ——
    这正是全局 `AGENTS.md` §4 第 7 条与知识库〈防漏项门禁的假绿比不设门禁更危险〉要防的形态。
    （注：2026-12-18 起 `churn` 的 1.5× 超预估与「未给预估」已降为提示 ⇒ 不再返回 `部分`。）
    """
    if any(v.status == FAIL for v in verdicts):
        return 1
    return 2 if any(v.status in (UNDETERMINED, PARTIAL) for v in verdicts) else 0


def render(verdicts: Sequence[Verdict]) -> None:
    """打印逐段结论与汇总计数，并把 FAIL / 无法判定的 Expected/Actual 明细块展开。"""
    for v in verdicts:
        print(v.line() + (f"\n             ↳ {v.detail}" if v.detail else ""))
    counts = {s: sum(v.status == s for v in verdicts) for s in (PASS, FAIL, UNDETERMINED, PARTIAL)}
    print(f"== 汇总：{len(verdicts)} 段 = PASS {counts[PASS]} / FAIL {counts[FAIL]} / "
          f"无法判定 {counts[UNDETERMINED]} / 部分 {counts[PARTIAL]} ==")
    for v in verdicts:
        if v.status in (FAIL, UNDETERMINED):
            print(f"\n== [{v.status}] {v.name} ==\n   Expected: {v.expected}\n   Actual  : {v.actual}")
    print({0: "== 结论：PASS ==", 1: "== 结论：FAIL（按上方 Expected/Actual 处置）==",
           2: "== 结论：无法判定（有段压根没判成，绝不是 PASS）=="}[aggregate(verdicts)])

# ---------------------------------------------------------------- 执行层


#: 并发执行时每段自己的输出缓冲（线程局部）；`_emit` 有缓冲就暂存、无则直接打印。
_LOG = threading.local()


def _emit(line: str) -> None:
    """段内进度/verbose 输出：并发时进本线程缓冲，由主线程按段序打印（避免交错）。"""
    sink = getattr(_LOG, "sink", None)
    if sink is not None:
        sink.append(line)
    else:
        print(line, flush=True)


def _run(cmd: Sequence[str], cwd: Path, verbose: bool) -> tuple[int, str]:
    """执行命令，返回 `(exit code, stdout+stderr 合并文本)`；**不抛异常**、不 `check=`。

    **退出码本身就是被判的实际值**：抛异常会把「命令失败」变成「脚本崩了」—— 前者 FAIL、后者无法判定。

    **二进制不存在时必须返回 `(127, …)` 而不是抛**（`td-cleanup` 期末四轴 F-06）：
    未捕获的 `FileNotFoundError` 会让解释器以 **exit 1** 结束，与 `aggregate` 的「有 FAIL」同码，
    「git 不在 PATH」于是被伪装成「判过了且不合格」。而 `judge_deps(None, …)` 的「git 不可用 ⇒
    无法判定」分支正是靠 `_run` 能返回非零才可达（旧实现里那条分支**不可达**）。
    `127` 沿用 shell 的 command-not-found 约定，各 `judge_*` 会据此走 UNDETERMINED/FAIL。
    """
    if verbose:
        _emit(f"       $ {' '.join(cmd)}")
    try:
        proc = subprocess.run(list(cmd), cwd=str(cwd), stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                              errors="replace", **no_window())
    except OSError as exc:  # 二进制缺失 / cwd 不存在 / 权限不足
        return 127, f"无法执行 {cmd[0]!r}：{exc}"
    return proc.returncode, proc.stdout or ""


def _exe(root: Path, name: str) -> Path:
    """`target/release/<name>`（Windows 带 `.exe`）。"""
    return root / "target" / "release" / f"{name}{'.exe' if sys.platform == 'win32' else ''}"


def _build(root: Path, verbose: bool) -> dict[str, Verdict]:
    """`build` + `warnings` 两段：一次 `cargo build --release` 同时产出两者判据。"""
    rc, out = _run(["cargo", "build", "--release"], root, verbose)
    return {"build": judge_exit("build", "exit 0（无 error）", rc, out),
            "warnings": judge_warnings(count_warnings(out))}


def _g1(root: Path, tmp: Path, verbose: bool, expect_sha: str, expect_bytes: int) -> Verdict:
    """`g1` 段：`traj_diag` 3700 s 写**系统临时目录**，比 SHA256 与字节数，`finally` 删产物。

    判据可失败：`--expect-g1` 传错哈希 ⇒ FAIL（本票可失败性三态之二）。
    """
    want = f"{expect_sha.upper()} / {expect_bytes} B"
    exe, net = _exe(root, "traj_diag"), root / G1_NET
    if not exe.exists():
        return Verdict("g1", UNDETERMINED, want, f"缺 {exe}",
                       "先 cargo build --release（缺产物 ⇒ 无法判定 ≠ FAIL）")
    if not net.exists():
        return Verdict("g1", UNDETERMINED, want, f"缺 {net}", "G1 输入路网是基准数据（§6 勿删）")
    out_csv = tmp / "g1.csv"
    try:
        rc, out = _run([str(exe), str(net), str(G1_SECONDS), str(out_csv)], root, verbose)
        if rc != 0 or not out_csv.exists():
            return Verdict("g1", UNDETERMINED, want, f"traj_diag exit {rc}，未产出 CSV",
                           out.strip()[-200:])
        digest, size = hashlib.sha256(), out_csv.stat().st_size
        with out_csv.open("rb") as fh:  # 分块读：84 MB 不整读进内存
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                digest.update(chunk)
    finally:
        out_csv.unlink(missing_ok=True)
    return judge_g1(digest.hexdigest(), size, expect_sha, expect_bytes)


def _proto_smoke(root: Path, tmp: Path, verbose: bool) -> Verdict:
    """`proto_smoke` 段（日志与结果目录都指临时目录：不碰 `runs/`、不碰 `C:\\simfiles\\`）。

    **gate 内固定用 7061/7062 端口**（/retro #4，2026-12-18）：本段与 `corpora` 并发执行时，
    `proto_smoke` 的默认端口 7033/7036 会与 M4 语料 `m4_dcp` 的 7036 撞端口（服务起不来 ⇒ 假红）。
    7061/7062 在仓库内无其它消费者（语料端口 7034/7036/7037/7038/7039）。
    """
    exe = _exe(root, "liikesim-rs")
    if not exe.exists():
        return Verdict("proto_smoke", UNDETERMINED, f"exit 0 且 {PROTO_SMOKE_ASSERTS} 项通过",
                       f"缺 {exe}", "先 cargo build --release")
    return judge_smoke(*_run(
        [sys.executable, str(root / "tools" / "proto_smoke.py"), "--exe", str(exe),
         "--port", "7061", "--port-dcp", "7062",
         "--log", str(tmp / "proto_smoke.log"), "--result-dir", str(tmp / "simfiles")],
        root, verbose))


def _corpora(root: Path, tmp: Path, verbose: bool) -> Verdict:
    """`corpora` 段：5 份语料各跑一次 `m2_parity_diff.py`，全 exit 0 才 PASS。

    缺任一语料 ⇒ 无法判定。缺文件**不静默跳过**：跳过三份还报「5 份全绿」正是 §4 第 6 条要防的假绿
    （本票可失败性三态之三）。
    """
    missing = [str(rel) for rel in CORPORA if rel is not None and not (root / rel).exists()]
    if not (root / "tools" / "golden" / "m2_signals.json").exists():
        missing.insert(0, "tools/golden/m2_signals.json（默认 M2）")
    if missing:
        return Verdict("corpora", UNDETERMINED, f"{CORPUS_COUNT} 份语料各 exit 0",
                       f"缺 {len(missing)} 份语料：{', '.join(missing)}",
                       "缺语料 ⇒ 无法判定（既不是 PASS 也不是 FAIL）")
    failed: list[str] = []
    for index, rel in enumerate(CORPORA, start=1):
        cmd = [sys.executable, str(root / "tools" / "m2_parity_diff.py"),
               "--log", str(tmp / f"m2_parity_{index}.log")]
        cmd += ["--golden", str(root / rel)] if rel is not None else []
        rc, out = _run(cmd, root, verbose)
        label = "默认 M2" if rel is None else Path(rel).name
        _emit(f"       [{index}/{CORPUS_COUNT}] {label}: exit {rc}")
        if rc != 0:
            failed.append(f"{label}(exit {rc}: "
                          f"{' '.join(ln.strip() for ln in out.splitlines() if ln.strip())[-150:]})")
    return _v("corpora", not failed, f"{CORPUS_COUNT} 份语料各 exit 0",
              f"{CORPUS_COUNT - len(failed)}/{CORPUS_COUNT} 份 exit 0",
              "；".join(failed) + "：语料是第三方断言，改实现不改语料")


def _bands_fingerprint(root: Path) -> str | None:
    """动态加载 `tools/r5_accept.py` 并取其带定义指纹；加载失败返回 `None`（⇒ 无法判定）。"""
    path = root / "tools" / "r5_accept.py"
    if not path.exists():
        return None
    tools_dir = str(root / "tools")
    if tools_dir not in sys.path:  # `r5_accept` 顶层 `from flow_compare import …`
        sys.path.insert(0, tools_dir)
    spec = importlib.util.spec_from_file_location("_gate_r5_accept", path)
    if spec is None or spec.loader is None:
        return None
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        return module.bands_fingerprint()
    except Exception:  # noqa: BLE001 —— 工具自身坏掉属「无法判定」，不是「判了且不合格」
        return None


def _bands(root: Path, verbose: bool) -> Verdict:
    """`bands` 段：**目标带与官方口径自洽 + 带定义未被偷偷放宽**。

    ① 自洽（TD-142，批次 68）：`PROJECT_REFERENCE.md` §2.1 的带「来自原版实测」。一旦某指标的
    **官方口径**变了而带不跟着重锚，就会出现「**原版自己都判 ✗**」的自相矛盾
    （实测发生过：`merge` 旧带 11.2–12.2，原版几何口径只有 11.183）。缺原版基准轨迹 ⇒ 无法判定。
    ② 防放宽（TD-148-③，批次 77）：带定义与口径分配的指纹必须等于 [`BANDS_FINGERPRINT`]。
    只有 ① 时，把带单侧放宽会让原版仍进带、门禁仍绿 —— 指纹堵这个缺口。
    """
    orig = root / "runs" / "orig_sock_highM" / "traj.csv"
    if not orig.exists():
        return Verdict("bands", UNDETERMINED, "原版轨迹在官方口径下每项进带（exit 0）",
                       f"缺 {orig.relative_to(root)}", "基准轨迹被删 ⇒ 无法判定")
    rc, out = _run([sys.executable, str(root / "tools" / "band_selfcheck.py"), "--orig", str(orig)],
                   root, verbose)
    bad = [ln.strip() for ln in out.splitlines() if ln.strip().startswith("[FAIL]")]
    if rc != 0:
        return _v("bands", False, "原版轨迹在官方口径下每项进带（exit 0）",
                  f"exit {rc}" + (f"：{' | '.join(bad)}" if bad else ""),
                  "带与口径不自洽：按 TD-142 重锚（半宽/偏移不变，中心改成原版新口径值），"
                  "不要为了让我们的配置通过而放宽带")
    fp = _bands_fingerprint(root)
    if fp != BANDS_FINGERPRINT:
        return judge_bands_fp(fp)
    return Verdict("bands", PASS,
                   f"原版每项进带（exit 0）且带指纹 == {BANDS_FINGERPRINT[:12]}…",
                   f"exit 0 / 7 项进带 / 指纹 {fp[:12]}…")


def _switches(root: Path) -> Verdict:
    """`switches` 段：源码 `LS_*` 去重计数（口径动态加载 `scripts/doc_sync.py` 的 `SWITCH_RE`）。"""
    path = root / "scripts" / "doc_sync.py"
    spec = importlib.util.spec_from_file_location("_gate_doc_sync", path) if path.exists() else None
    if spec is None or spec.loader is None or not (root / "src").is_dir():
        return Verdict("switches", UNDETERMINED, f"LS_* == {LS_SWITCH_COUNT}",
                       "缺 scripts/doc_sync.py 或 src/", "缺源码或工具 ⇒ 无法判定")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return judge_switches(module.DocSync(root).src_switches())


def _deps(root: Path, verbose: bool) -> Verdict:
    """`deps` 段：`git diff <批基线> -- Cargo.toml Cargo.lock` 为空。"""
    if _run(["git", "rev-parse", "--verify", f"{DEP_BASE_COMMIT}^{{commit}}"],
            root, verbose)[0] != 0:
        return judge_deps(None, DEP_BASE_COMMIT)
    rc, out = _run(["git", "diff", DEP_BASE_COMMIT, "--", *DEP_FILES], root, verbose)
    return judge_deps(None if rc != 0 else out, DEP_BASE_COMMIT)


def _regions(text: str) -> str:
    """抽出文本里全部 `doc_sync` 标记块的正文（拼成一段）。"""
    out, pos = [], 0
    while (begin := text.find(_MARKER_BEGIN, pos)) != -1:
        if (end := text.find(_MARKER_END, begin)) == -1:
            break
        out.append(text[begin:end])
        pos = end + len(_MARKER_END)
    return "\n".join(out)


def _moved_lines(root: Path, verbose: bool) -> tuple[int, int]:
    """`git --color-moved=blocks` 判定的搬移行 → (新增侧, 删除侧)；不可用/失败返回 `(0, 0)`。

    失败时**不静默放松**：返回 0 等于「没有搬移」，方向更严（纯搬移票会照旧判超限）。
    颜色用 `-c` 强制成 magenta/cyan，避免用户 `color.*` 配置让 [`count_moved_lines`] 认不出。
    """
    rc, out = _run(
        ["git", "-c", "color.ui=always",
         "-c", "color.diff.newMoved=magenta", "-c", "color.diff.oldMoved=magenta",
         "-c", "color.diff.newMovedAlternate=cyan", "-c", "color.diff.oldMovedAlternate=cyan",
         "show", "--color-moved=blocks", "--color-moved-ws=no", "--format=", "HEAD"],
        root, verbose)
    if rc != 0:
        return (0, 0)
    return count_moved_lines(out)


def _churn(root: Path, verbose: bool, estimate: tuple[int, int] | None) -> Verdict:
    """`churn` 段：`git show --numstat --format= HEAD` + 机械行扣除 ⇒ [`judge_churn`]。

    机械行 = `tools/golden/` 下派生语料 + `wiki/test-list.md`（整份由 `doc_sync --write` 按
    cargo test 输出重算的机械表格，零叙述）+ `CODE_WIKI.md` 标记块内的重算行（后者用
    `difflib.unified_diff` 只比标记块正文：块外叙述改动仍按人写计 —— 叙述是人写的，
    不该借机械通道逃出分母）。取不到 `HEAD^` 时
    少扣机械行并**打印警告**（不静默降级；方向更严、不会更松）。

    **`-w` 口径（/retro #4，2026-12-18）**：另跑一次 `git show -w --numstat` 取「忽略纯空白」的
    总数（`ws`），机械行也按 `-w` 口径扣，人写基线用 `ws`（原始总数只作展示）。纯缩进行变化
    不再计人写（T-126D 实测 354 → 144 行）；`-w` 跑失败 ⇒ **无法判定**（不静默退回原始口径）。
    """
    rc, out = _run(["git", "show", "--numstat", "--format=", "HEAD"], root, verbose)
    if rc != 0:
        return Verdict("churn", UNDETERMINED, f"人写逻辑行 ≤ {HUMAN_LINE_MAX}", "git show 失败",
                       "git 不可用")
    rc_w, out_w = _run(["git", "show", "-w", "--numstat", "--format=", "HEAD"], root, verbose)
    if rc_w != 0:
        return Verdict("churn", UNDETERMINED, f"人写逻辑行 ≤ {HUMAN_LINE_MAX}",
                       "git show -w 失败（无法取忽略纯空白口径的总数）",
                       "拿不到 -w 口径 ⇒ 人写基线不可信，无法判定")
    rows = parse_numstat(out)
    ws_rows = parse_numstat(out_w)
    mech_added = sum(a for a, d, p in ws_rows if any(p.startswith(x) for x in MECHANICAL_ROOTS))
    mech_deleted = sum(d for a, d, p in ws_rows if any(p.startswith(x) for x in MECHANICAL_ROOTS))
    for rel in MARKER_FILES:
        rc_old, old = _run(["git", "show", f"HEAD^:{rel}"], root, verbose)
        # **两侧都必须取 git 对象**（`td-cleanup` 修复轮 F-02）：numstat 量的是 `HEAD` vs `HEAD^`，
        # 若新侧读工作树，则「HEAD 的标记块」与「工作树的标记块」被混在一份 diff 里 ⇒
        # 工作区的未提交标记改写会被当成机械行扣掉，而它并不在 numstat 里 ⇒ **判据被单向放松**
        #（实测：干净树 exit 1，只多加一段未提交的标记块改写就变 exit 0）。
        rc_new, new = _run(["git", "show", f"HEAD:{rel}"], root, verbose)
        if rc_old != 0 or rc_new != 0:
            # 取不到任一侧 ⇒ 不静默降级成「少扣机械行」：直接判无法判定，
            # 否则「机械行扣多了」会让超预估漏判（下界方向才是安全的方向）。
            return Verdict("churn", UNDETERMINED, f"人写逻辑行 ≤ {HUMAN_LINE_MAX}",
                           f"{rel} 的 HEAD/HEAD^ 版本取不到",
                           "机械行无法从同一对 git 对象里算出 ⇒ 判据不可信")
        delta = [ln for ln in difflib.unified_diff(
            _regions(old).splitlines(), _regions(new).splitlines(), n=0)
            if ln[:1] in "+-" and not ln.startswith(("+++", "---"))]
        # 标记块内的重算行**按两侧分别**计入机械（`td-cleanup` D01-fix）：
        # `test_list` 会随 `src/*.rs` 行号整体位移 ⇒ 一次「删 N 加 N」，不拆侧会让两侧都虚高。
        mech_added += sum(1 for ln in delta if ln[:1] == "+")
        mech_deleted += sum(1 for ln in delta if ln[:1] == "-")
    return judge_churn(sum(r[0] for r in rows), sum(r[1] for r in rows),
                       mech_added, mech_deleted, estimate,
                       [p for a, d, p in rows if (a, d) == (0, 0)],
                       _moved_lines(root, verbose),
                       (sum(r[0] for r in ws_rows), sum(r[1] for r in ws_rows)))

def _api_surface(root: Path, verbose: bool) -> Verdict:
    """`api_surface` 段（/retro #3）：`scripts/api_surface_check.py` 比较 `HEAD^..HEAD` 的 public 项。

    与 `churn` 同属「读 HEAD 这一票 commit」的段 ⇒ 只在 `--full` 里（`--fast` 是提交前跑的，
    那时 HEAD 还不是本票）。退出码三值直接映射（0 PASS / 1 FAIL / 2 无法判定）。
    """
    script = root / "scripts" / "api_surface_check.py"
    if not script.exists():
        return Verdict("api_surface", UNDETERMINED, "exit 0（无未声明 public 项移除/收窄）",
                       f"缺 {script.relative_to(root) if script.is_relative_to(root) else script}",
                       "缺守卫脚本 ⇒ 无法判定 ≠ 通过")
    rc, out = _run([sys.executable, str(script), "--root", str(root),
                    "--base", "HEAD^", "--head", "HEAD"], root, verbose)
    return judge_api_surface(rc, out)


# ---------------------------------------------------------------- 自检

#: 判据自检用例 `[(描述, 实跑结论, 手写期望状态, 可选 assumes)]`。期望值是**字面量**、不由实现反算，
#: 每条判据都成对出现（该红的 + 该绿的）：只有「会红」的样本时，一个恒返回 FAIL 的实现也能通过自检。
#:
#: **可选第 4 项 `assumes`**（`dict[常量名, 该样本按哪个值写的]`，TD-112）：常量与样本字面量是同一件
#: 事的两份副本 —— 维护者合法地调常量（如 `TEST_MIN_PASSED` 667→1338、`WARNING_MAX` 18→20）会让
#: 按旧值写的样本失败，而旧实现把这种失败一律报成「判据已不灵敏」，下一个人于是照着错诊断去改判据。
#: 声明 `assumes` 后，[`_self_check`] 能把「样本过期」（exit 2）与「判据失效」（exit 1）分开。
#:
#: **新增常量化判据时必须补 `assumes`**：漏声明 ⇒ 该常量下一次变更会退回误诊。
#: `assumes` 的值类型用 `float`（`ESTIMATE_RATIO` 是 1.5）；整数常量照写整数即可。
#: 判据是「与**声明值**比」，不是与当前常量比（后者恒等 ⇒ 永不触发，票面〈可失败性说明〉第一条）。
def _judge_moved_parse() -> Verdict:
    """自检样本：`count_moved_lines` 只认 `--color-moved` 的染色，不把普通增删/复制当搬移。"""
    sample = ("\x1b[35m+搬移行\x1b[m\n"
              "\x1b[35m-搬移行\x1b[m\n"
              "\x1b[32m+新增行\x1b[m\n"
              "\x1b[31m-删除行\x1b[m\n"
              "\x1b[36m+交替块\x1b[m\n"
              "+无染色行\n")
    got = count_moved_lines(sample)
    return _v("moved_parse", got == (2, 1), "搬移行 (2,1)", f"({got[0]},{got[1]})",
              "magenta/cyan 的两侧计数；绿色新增、红色删除、无染色行都不计")


def _judge_churn_prompt() -> Verdict:
    """2026-12-18：1.5× 超预估降为提示 ⇒ 超预估状态仍 PASS 且 detail 打「提示（不阻断）」；
    未超 PASS 无 detail；未给预估 PASS + 提示（不得回退成 FAIL/PARTIAL）。"""
    over = judge_churn(496, 0, 0, 0, (330, 5))
    under = judge_churn(495, 0, 0, 0, (330, 5))
    missing = judge_churn(500, 0, 0, 0, None)
    ok = (over.status == PASS and "提示（不阻断）" in over.detail
          and under.status == PASS and under.detail == ""
          and missing.status == PASS and "提示（不阻断）" in missing.detail)
    return _v("churn_prompt", ok,
              "超预估 PASS+提示（不阻断） / 未超 PASS 无提示 / 未给预估 PASS+提示",
              f"over={over.status}（提示={'是' if '提示（不阻断）' in over.detail else '否'}） / "
              f"under={under.status}（detail={'空' if not under.detail else '非空'}） / "
              f"missing={missing.status}（提示={'是' if '提示（不阻断）' in missing.detail else '否'}）",
              "1.5× 应只提示不阻断：超预估/未给预估都必须 PASS，不得回退成 FAIL 或 PARTIAL")


#: `tests` 段样本共用的 `assumes`（TD-181，批次 112 T-112C）：总地板 + 两个分目标地板**三个常量逐个声明**
#: （新增常量化判据必须补 `assumes` —— 漏声明会让该常量下次变更退回误诊）。
_TESTS_FLOORS = {
    "TEST_MIN_PASSED": 804,
    "TEST_MIN_LIB": 797,
    "TEST_MIN_MAIN": 7,
}


SELF_CASES = [
    ("warning 16 ≤ 18", judge_warnings(16), PASS, {"WARNING_MAX": 18}),
    ("warning 19 超限", judge_warnings(19), FAIL, {"WARNING_MAX": 18}),
    # ---- `tests` 段地板（TD-181，批次 112 T-112C；批次 132 T-132B 抬到跨平台最小实测；
    # 批次 135 T-135A 删 8 条扫描器自测后按实测重定为 lib 797 + main 7 = 804）：
    # 总地板 = lib 797 + main 7 = 804，**按 target 分列**。
    # 标题行用 POSIX 斜杠（Windows `\` 形态另有一条真实全目标输出样本）；无标题行的样本见最末两条。
    ("tests 667（lib 标题行、单 target 低地板）", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 667 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    ("tests 666 降一条", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 666 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    # 地板与累加同口径的判别力样本（批次 135 后地板 = lib 797 + main 7 = 804）：
    # 「lib + main 达分目标地板」必须 PASS；「只剩 lib」必须 FAIL。
    ("tests 累加达地板（lib 797 + main 7 = 804）", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 797 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"
           "     Running unittests src/main.rs (target/release/deps/liikesim_rs-def)\n"
           "test result: ok. 7 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     PASS, _TESTS_FLOORS),
    ("tests 只剩 lib 797（bin 目标全消失）必须红", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 797 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    # TD-181 假绿形态：旧实现按累加值判 ⇒ `lib 804` 独占（main 的 7 条全消失）仍 PASS；现在必须红。
    ("tests lib 804 独占、无 main 标题行必须红（TD-181 假绿形态）", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 804 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    ("tests lib 798 + main 6（总数达地板、main 低于分目标地板）必须红", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 798 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"
           "     Running unittests src/main.rs (target/release/deps/liikesim_rs-def)\n"
           "test result: ok. 6 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    ("tests lib 796 + main 8（总数达地板、lib 低于分目标地板）必须红", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 796 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"
           "     Running unittests src/main.rs (target/release/deps/liikesim_rs-def)\n"
           "test result: ok. 8 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    # rc=0 但第二行有 failed：证明 failed 也是全行累加，不只读第一行
    ("tests 第二行有 failed（rc=0）必须红", judge_tests(
        0, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
           "test result: ok. 797 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"
           "     Running unittests src/main.rs (target/release/deps/liikesim_rs-def)\n"
           "test result: ok. 673 passed; 1 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    ("tests 任一 target 红", judge_tests(
        101, "     Running unittests src/lib.rs (target/release/deps/liikesim_rs-abc)\n"
             "test result: ok. 797 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"
             "     Running unittests src/main.rs (target/release/deps/liikesim_rs-def)\n"
             "test result: FAILED. 6 passed; 1 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     FAIL, _TESTS_FLOORS),
    # 真实输出形态（Windows `\` 斜杠 + bin 目标各 0 条 + Doc-tests 0 passed / 1 ignored）⇒ PASS。
    ("tests 全 target 输出形态（Windows 斜杠 + bin 0 + doc 0）", judge_tests(
        0, "     Running unittests src\\lib.rs (target\\release\\deps\\liikesim_rs-abc.exe)\n"
           "test result: ok. 798 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 3.34s\n"
           "     Running unittests src\\main.rs (target\\release\\deps\\liikesim_rs-def.exe)\n"
           "test result: ok. 7 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s\n"
           "     Running unittests src\\bin\\parse_diag.rs (target\\release\\deps\\parse_diag-ghi.exe)\n"
           "test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s\n"
           "   Doc-tests liikesim_rs\n"
           "test result: ok. 0 passed; 0 failed; 0 ignored; 1 measured; 0 filtered out; finished in 0.00s\n"),
     PASS, _TESTS_FLOORS),
    ("tests 无汇总行", judge_tests(101, "error[E0308]: mismatched types"), UNDETERMINED),
    ("tests 有汇总行但无目标标题行 ⇒ 无法判定", judge_tests(
        0, "test result: ok. 804 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out;\n"),
     UNDETERMINED, _TESTS_FLOORS),
    ("exit 0", judge_exit("build", "x", 0, ""), PASS),
    ("exit 101", judge_exit("build", "x", 101, "error: could not compile"), FAIL),
    ("g1 一致（大小写不敏感）", judge_g1(G1_SHA256.lower(), G1_BYTES, G1_SHA256, G1_BYTES), PASS),
    ("g1 哈希错", judge_g1("00" * 32, G1_BYTES, G1_SHA256, G1_BYTES), FAIL),
    ("g1 字节数错", judge_g1(G1_SHA256, G1_BYTES + 1, G1_SHA256, G1_BYTES), FAIL),
    ("smoke 211 一致", judge_smoke(0, "通过 211/211\n分节之和 211 == 总 211：一致"), PASS,
     {"PROTO_SMOKE_ASSERTS": 211}),
    ("smoke 少一项", judge_smoke(0, "通过 210/210\n分节之和 210 == 总 210：一致"), FAIL,
     {"PROTO_SMOKE_ASSERTS": 211}),
    ("smoke 分节不一致", judge_smoke(0, "通过 211/211\n分节之和 209 == 总 211：不一致"), FAIL,
     {"PROTO_SMOKE_ASSERTS": 211}),
    ("smoke 无汇总行", judge_smoke(2, "环境失败"), UNDETERMINED),
    ("switches 39（恰等于）", judge_switches({f"LS_{i}" for i in range(39)}), PASS,
     {"LS_SWITCH_COUNT": 39}),
    ("switches 35（少一个）", judge_switches({f"LS_{i}" for i in range(35)}), FAIL,
     {"LS_SWITCH_COUNT": 39}),
    ("bands 原版全进带", judge_exit("bands", "exit 0", 0, "全部进带：带的定义与官方口径自洽。"), PASS),
    ("bands 原版出带", judge_exit("bands", "exit 0", 1, "[FAIL] merge_speed_ms geo 原版 = 11.183"), FAIL),
    # TD-148-③：带定义指纹（防「原版仍进带、但带被单侧放宽」的假绿）
    ("bands 带指纹一致", judge_bands_fp("a" * 64, "a" * 64), PASS),
    ("bands 带指纹被改（放宽）必须红", judge_bands_fp("a" * 63 + "b", "a" * 64), FAIL),
    ("bands 取不到带指纹 ⇒ 无法判定", judge_bands_fp(None, "a" * 64), UNDETERMINED),
    ("deps 空 diff", judge_deps("", DEP_BASE_COMMIT), PASS),
    ("deps 有 diff", judge_deps("diff --git a/Cargo.toml", DEP_BASE_COMMIT), FAIL),
    ("deps git 不可用", judge_deps(None, DEP_BASE_COMMIT), UNDETERMINED),
    ("churn 1001 行超限", judge_churn(1001, 0, 0, 0, None), FAIL, {"HUMAN_LINE_MAX": 1000}),
    ("churn 机械行不进分母（未给预估 ⇒ PASS + 提示）", judge_churn(1200, 0, 1200, 0, None), PASS,
     {"HUMAN_LINE_MAX": 1000}),
    # 2026-12-18 用户指示：1.5× 超预估由阻断降为提示 ⇒ 超预估样本期望 PASS（不再 FAIL）。
    ("churn 超预估（仅提示，不判 FAIL）", judge_churn(496, 0, 0, 0, (330, 5)), PASS,
     {"ESTIMATE_RATIO": 1.5}),
    ("churn 超预估提示确实出现（PASS + detail 带提示）", _judge_churn_prompt(), PASS),
    ("churn 恰 1.5× 边界", judge_churn(495, 0, 0, 0, (330, 5)), PASS,
     {"ESTIMATE_RATIO": 1.5, "HUMAN_LINE_MAX": 1000}),
    ("churn 超预估但人写 >1000 硬上限仍 FAIL", judge_churn(1001, 400, 0, 0, (100, 100)), FAIL,
     {"HUMAN_LINE_MAX": 1000}),
    # ---- 批次 85：§4 第 8 条〈机械性搬移例外〉的机械化判据（`--color-moved=blocks`）
    ("moved 解析只认 color-moved 染色", _judge_moved_parse(), PASS),
    ("churn 纯搬移不计人写（1200/1200 全搬移）",
     judge_churn(1200, 1200, 0, 0, (10, 10), moved=(1200, 1200)), PASS,
     {"HUMAN_LINE_MAX": 1000, "ESTIMATE_RATIO": 1.5}),
    ("churn 搬移夹带真实新增（人写 1001）必须红",
     judge_churn(2201, 1200, 0, 0, None, moved=(1200, 1200)), FAIL,
     {"HUMAN_LINE_MAX": 1000}),
    ("churn 只有新增侧（复制）不算搬移必须红",
     judge_churn(1200, 0, 0, 0, None, moved=(0, 0)), FAIL, {"HUMAN_LINE_MAX": 1000}),
    # ---- `td-cleanup` D01-fix：机械行**两侧各自**扣除，1.5× 判在扣除后的人写侧。
    # 上一对用的是真实事故数据（D06：`CODE_WIKI.md` 的 `test_list` 随 `sim.rs` 位移，
    # 标记块内 169 增/168 删全属机械行）：不拆侧就报「新增 +216 > 1.5×38」假红，拆侧后应 PASS。
    ("churn 标记块机械行不触发假超预估", judge_churn(216, 168, 169, 168, (38, 2)), PASS,
     {"ESTIMATE_RATIO": 1.5}),
    # ---- /retro #4（2026-12-18）：`-w` 忽略纯空白后的总数作人写基线（纯缩进不再算人写）
    ("churn -w 略纯空白：354 行整块左移缩进降到 144 仍 PASS",
     judge_churn(354, 354, 0, 0, None, ws=(144, 144)), PASS,
     {"HUMAN_LINE_MAX": 1000}),
    ("churn -w 略纯空白后仍 >1000 硬上限必须红",
     judge_churn(4000, 0, 0, 0, None, ws=(1001, 0)), FAIL,
     {"HUMAN_LINE_MAX": 1000}),
    ("churn -w 略纯空白后 1.5× 仍只提示（不阻断）",
     judge_churn(354, 354, 0, 0, (50, 50), ws=(144, 144)), PASS,
     {"ESTIMATE_RATIO": 1.5, "HUMAN_LINE_MAX": 1000}),
    # ---- /retro #3：api_surface 段的三值映射
    ("api_surface exit 0（无未声明 public 项移除）", judge_api_surface(0, "[OK] 未发现"), PASS),
    ("api_surface exit 1（public 项被收窄且未声明）",
     judge_api_surface(1, "[FAIL] 以下 public 项被删除 / 收窄 / 改签名"), FAIL),
    ("api_surface exit 2（取不到 HEAD^）⇒ 无法判定",
     judge_api_surface(2, "[无法判定] 取不到提交 HEAD^"), UNDETERMINED),
    ("churn 同一份改动若不计机械行 ⇒ 超 1.5× 只提示（2026-12-18 起）",
     judge_churn(216, 168, 0, 0, (38, 2)), PASS,
     {"ESTIMATE_RATIO": 1.5, "HUMAN_LINE_MAX": 1000}),
    ("numstat 二进制列按 0 计", parse_numstat("7\t0\tCODE_WIKI.md\n-\t-\tbin.dat\n"),
     [(7, 0, "CODE_WIKI.md"), (0, 0, "bin.dat")]),
    # `部分` 必须折 2：它是「该段没完整判成」（如 churn 未给预估 ⇒ §4 第 8 条从未执行）。
    # 旧期望是 0，那让 `--full` 裸跑在 §4.8 未执行时也报 PASS/exit 0（`td-cleanup` 修复轮 F-01）。
    ("聚合 全 PASS / 含 FAIL / 含无法判定 / 部分必须折 2（不得冒充 0）",
     [aggregate([Verdict("a", s, "", "")]) for s in (PASS, FAIL, UNDETERMINED, PARTIAL)], [0, 1, 2, 2]),
    ("聚合 FAIL 优先于无法判定", aggregate([Verdict("a", UNDETERMINED, "", ""),
                                            Verdict("b", FAIL, "", "")]), 1),
]


def _self_check() -> int:
    """跑判据自检；返回 0 = 判据仍灵敏，1 = 有判据失效，2 = **样本过期**（样本与常量不一致）。

    三值契约（TD-112：`2` 的第二种成因）：

    | 码 | 含义 | 判据 |
    |---|---|---|
    | `0` | 全部样本与期望一致 ⇒ 判据仍灵敏 | — |
    | `1` | 某样本失败，且其 `assumes` 全部相符（或未声明）⇒ **判据失效** | 保留原文「判据已不灵敏」 |
    | `2` | 某样本失败，且 `assumes` 里某常量的**当前值 ≠ 声明值** ⇒ **样本过期** | 打印「样本过期：常量 X 已从 a 改为 b，请同步样本」并**显式说明不是判据失效** |

    **样本过期为什么是 2 而不是 0**：那一刻自检**根本没有验证任何判据** —— 样本按旧常量写、
    判据按新常量算，两侧根本没被对照过，属「没判成」⇒ 必须非零、不能冒充通过。但它也不是
    「判了且不合格」⇒ 用 1 会把维护者引去「修判据」，那正是 TD-112 要治的误诊
    （F-07 实测：合法地把 `TEST_MIN_PASSED` 收紧，自检却报「判据已不灵敏」）。
    两类**同现**时 `1` 优先（红已确定，与 [`aggregate`] 的优先级同构）。

    `assumes` 的键必须是本模块的顶层常量名：写成不存在的名字属**脚本 bug**（不是样本过期，
    也不是判据失效）⇒ 打 `[BROKEN]` 并返回 1，且用**独立**的汇总句，否则拼错名字会永远被判成
    「样本过期」而把真失效盖住。

    另锁三条**结构性**事实（不是判据，是脚本的存在理由）：`--fast` 恰好四段、`--full` = `--fast` + 追加
    段（⇒ 变更量核算不在 `--fast` 里）、语料常量份数与 [`CORPUS_COUNT`] 一致（§4 第 6 条「清单一处」）。
    """
    bad = 0
    broken = 0
    stale_cases = 0
    for case in SELF_CASES:
        label, got, want = case[0], case[1], case[2]
        assumes: dict[str, float] = case[3] if len(case) > 3 else {}
        if (got.status if isinstance(got, Verdict) else got) == want:
            continue
        unknown = sorted(name for name in assumes if name not in globals())
        if unknown:
            # 「自检脚本写错了」既不是样本过期也不是判据失效：必须自成一类，
            # 否则拼错常量名会永远被判成「样本过期」而把真失效盖住。
            print(f"[BROKEN] {label}: assumes 里写了不存在的常量名 {unknown}"
                  f"（拼错常量名 ≠ 样本过期，也不是判据失效）", file=sys.stderr)
            broken += 1
            continue
        # 与**声明值**比，不是与当前常量比（后者恒等 ⇒ 永不触发）。
        changed = [(name, was, globals()[name]) for name, was in assumes.items()
                   if globals()[name] != was]
        if changed:
            stale_cases += 1
            for name, was, now in changed:
                print(f"[STALE] {label}: 样本过期：常量 {name} 已从 {was} 改为 {now}，"
                      f"请同步样本字面量（**不是判据失效**）", file=sys.stderr)
            continue
        print(f"[FAIL] {label}: 实得 {got}，期望 {want}", file=sys.stderr)
        bad += 1
    if SEGMENTS_FAST != ("build", "warnings", "tests", "doc_sync") \
            or set(SEGMENTS_FULL) != set(SEGMENTS_FAST) | set(SEGMENTS_EXTRA) \
            or len(CORPORA) != CORPUS_COUNT \
            or "api_surface" not in SEGMENTS_EXTRA or "api_surface" in SEGMENTS_FAST:
        print(f"[BROKEN] 段清单/语料常量被改动：--fast {SEGMENTS_FAST} / --full {SEGMENTS_FULL} / "
              f"语料 {len(CORPORA)} 份（api_surface 必须只在 --full）", file=sys.stderr)
        broken += 1
    if bad:
        print(f"自检失败 {bad} 项：判据已不灵敏，停止（不给出任何「通过」结论）", file=sys.stderr)
    if broken:
        print(f"自检脚本自身有错 {broken} 项：先修脚本，别去改判据（判据此刻一个都没判成）",
              file=sys.stderr)
    if bad or broken:
        return 1
    if stale_cases:
        print(f"自检未完成 {stale_cases} 项：样本过期（常量已变、样本字面量还是旧值）——"
              f"**不是判据失效**，判据本身没被验证过。请按上方 [STALE] 把样本字面量同步到"
              f"当前常量值后重跑；在此之前不给任何「通过」结论。", file=sys.stderr)
        return 2
    print(f"[OK] 自检通过：--fast {len(SEGMENTS_FAST)} 段 / --full {len(SEGMENTS_FULL)} 段 / "
          f"语料 {CORPUS_COUNT} 份 / 硬常量 G1 {G1_SHA256[:8]}… {G1_BYTES} B、warning ≤ "
          f"{WARNING_MAX}、LS_* {LS_SWITCH_COUNT}、测试 ≥ {TEST_MIN_PASSED}"
          f"（lib ≥ {TEST_MIN_LIB} / main ≥ {TEST_MIN_MAIN}）、"
          f"冒烟 {PROTO_SMOKE_ASSERTS} 项")
    return 0

# ---------------------------------------------------------------- CLI


def _run_segment(name: str, fn: Callable[[], Verdict]) -> tuple[Verdict, list[str]]:
    """并发执行一段：返回 `(verdict, 本段缓冲输出)`；段自身抛异常折成「无法判定」。

    缓冲经线程局部 `_LOG.sink` 收集（`_emit`），主线程按 todo 顺序统一打印 ⇒ 不同段的输出
    不交错、汇总顺序保持稳定。异常折成 `无法判定` 而不是让主进程崩掉：崩掉会以 exit 1 结束，
    与「有 FAIL」同码（`_run` 注释里同一条理由），而「段自己炸了」属于没判成。
    """
    buf: list[str] = []
    _LOG.sink = buf
    try:
        verdict = fn()
    except Exception:  # noqa: BLE001 —— 段崩溃属「没判成」，不静默成 PASS
        buf.append(traceback.format_exc())
        verdict = Verdict(name, UNDETERMINED, "该段完整执行", "段执行抛异常（traceback 见上）",
                          "段崩溃 ⇒ 无法判定 ≠ 通过")
    finally:
        _LOG.sink = None
    return verdict, buf


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。返回三值退出码（0 PASS / 1 FAIL / 2 无法判定）。"""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--fast", action="store_true",
                      help="提交前：build + warning 计数 + cargo test（全 target）+ doc_sync --check")
    mode.add_argument("--full", action="store_true",
                      help="收尾：--fast 全部 + G1 + proto_smoke + 5 份语料 + 带自检/指纹 + 判据自检 "
                           "+ 变更量核算 + public API 面守卫（独立段并发执行，--jobs 控制并发度）")
    ap.add_argument("--only", action="append", default=[], metavar="NAME",
                    help=f"只跑指定段（可重复，或逗号分隔 `--only g1,corpora`）；"
                         f"可选：{', '.join(SEGMENTS_FULL)}")
    ap.add_argument("--jobs", type=int, default=4,
                    help="并发执行的段数上限（默认 4；1 = 串行）。build/warnings 与 tests 总是先串行")
    ap.add_argument("--root", default=None, help="仓库根（默认取本脚本的上一级）")
    ap.add_argument("--expect-g1", default=G1_SHA256, help="覆盖 G1 期望哈希（可失败性实测）")
    ap.add_argument("--expect-g1-bytes", type=int, default=G1_BYTES,
                    help="覆盖 G1 期望字节数（可失败性实测）")
    ap.add_argument("--estimate-added", type=int, default=None, help="票面预估 +a（§4 第 8 条）")
    ap.add_argument("--estimate-deleted", type=int, default=None, help="票面预估 −b（§4 第 8 条）")
    ap.add_argument("--verbose", action="store_true", help="打印每条实际执行的命令")
    ap.add_argument("--self-test", action="store_true",
                    help="只跑判据自检（不碰被测仓库）；退出码 0 判据灵敏 / "
                         "1 判据失效 / 2 未判成（无法判定，或样本过期：样本的 assumes 声明值"
                         " ≠ 常量当前值 —— 那不是判据失效，同步样本字面量即可）")
    args = ap.parse_args(argv)

    if args.self_test:
        return _self_check()
    if not (args.fast or args.full):
        ap.error("必须给 --fast 或 --full（或 --self-test）")
    only = [part.strip() for item in args.only for part in item.split(",") if part.strip()]
    if unknown := [n for n in only if n not in SEGMENTS_FULL]:
        ap.error(f"未知段名 {unknown}；可选：{', '.join(SEGMENTS_FULL)}")
    if args.jobs < 1:
        ap.error("--jobs 必须 ≥ 1")
    if (args.estimate_added is None) != (args.estimate_deleted is None):
        ap.error("--estimate-added 与 --estimate-deleted 必须同时给（票面预估是 +a/−b 一对）")

    root = Path(args.root).resolve() if args.root else Path(__file__).resolve().parent.parent
    todo = [n for n in (SEGMENTS_FULL if args.full else SEGMENTS_FAST)
            if not only or n in only]
    if not todo:
        ap.error(f"--only {only} 与所选模式无交集")
    estimate = None if args.estimate_added is None else (args.estimate_added, args.estimate_deleted)
    tmp = Path(tempfile.mkdtemp(prefix="liikesim-gate-"))
    # 段名 → 执行函数；`build` / `warnings` 共用一次 `cargo build`（见下方 `built`）。
    steps: dict[str, Callable[[], Verdict]] = {
        # **全部 target**（不加 `--lib`）：`src/main.rs` 的 `serve_args_*` 只在 bin target 里，
        # 加 `--lib` 会把它们静默排除在门禁之外（`td-cleanup` 修复轮实测：4 条从未被跑过）。
        "tests": lambda: judge_tests(*_run(["cargo", "test", "--release"],
                                           root, args.verbose)),
        "doc_sync": lambda: judge_exit("doc_sync", "exit 0（机械标记与文件引用一致）", *_run(
            [sys.executable, str(root / "scripts" / "doc_sync.py"), "--check"], root, args.verbose)),
        "g1": lambda: _g1(root, tmp, args.verbose, args.expect_g1, args.expect_g1_bytes),
        "proto_smoke": lambda: _proto_smoke(root, tmp, args.verbose),
        "corpora": lambda: _corpora(root, tmp, args.verbose),
        "bands": lambda: _bands(root, args.verbose),
        # TD-148-②（批次 77）：`--self-test` 以前不在任何门禁段 ⇒ 它曾恒 exit 2 也无人察觉。
        # 自检本身很便宜（纯内存判据），挂进 `--full`；`--self-test` 模式不会跑到这里（早退），无递归。
        "self_test": lambda: judge_exit("self_test", "exit 0（判据自检灵敏）", *_run(
            [sys.executable, str(Path(__file__).resolve()), "--self-test"], root, args.verbose)),
        "switches": lambda: _switches(root),
        "deps": lambda: _deps(root, args.verbose),
        "churn": lambda: _churn(root, args.verbose, estimate),
        "api_surface": lambda: _api_surface(root, args.verbose)}

    print(f"gate.py：{'--full' if args.full else '--fast'} 共 {len(todo)} 段；仓库根 {root}"
          + (f"；并发 {args.jobs} 路（build/tests 串行，其余并发）" if args.jobs > 1 else ""))
    verdicts_by_name: dict[str, Verdict] = {}
    order: list[str] = []
    try:
        built: dict[str, Verdict] = {}
        if any(n in ("build", "warnings") for n in todo):
            built = _build(root, args.verbose)
        for name in [n for n in todo if n in ("build", "warnings")]:
            verdicts_by_name[name] = built[name]
            order.append(name)
        # 早停：build FAIL（warnings FAIL 不早停）⇒ 后面段没有信息量；tests FAIL ⇒ 同理。
        stopped = "build" in built and built["build"].status == FAIL
        if stopped:
            print("       （build 已 FAIL，后续段跳过 —— 结论已定）")
        if not stopped and "tests" in todo:
            verdicts_by_name["tests"] = judge_tests(*_run(["cargo", "test", "--release"],
                                                         root, args.verbose))
            order.append("tests")
            if verdicts_by_name["tests"].status == FAIL:
                stopped = True
                print("       （tests 已 FAIL，后续段跳过 —— 结论已定）")
        if not stopped:
            rest = [n for n in todo if n not in verdicts_by_name]
            if args.jobs > 1 and len(rest) > 1:
                # 并发：每个段在独立线程里跑、输出进本线程缓冲，主线程按 todo 顺序打印 ⇒ 汇总顺序不变。
                with ThreadPoolExecutor(max_workers=min(args.jobs, len(rest))) as pool:
                    futures = [pool.submit(_run_segment, n, steps[n]) for n in rest]
                    collected = [f.result() for f in futures]
                for name, (verdict, buf) in zip(rest, collected):
                    for line in buf:
                        print(line, flush=True)
                    verdicts_by_name[name] = verdict
                    order.append(name)
            else:
                for name in rest:
                    verdicts_by_name[name] = steps[name]()
                    order.append(name)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)  # 84 MB CSV 与冒烟日志一并删净，绝不留仓库里
    verdicts = [verdicts_by_name[name] for name in order]
    render(verdicts)
    return aggregate(verdicts)


if __name__ == "__main__":
    sys.exit(main())
