#!/usr/bin/env python
"""M1 车辆实体族 23 条 socket 命令的协议冒烟（真 socket，自起自停，T-417 起含检测器族）。

用途
----
把「车辆 / 信号 / 路段车道 / 检测器四族命令在真实 socket 上可用、且返回形态符合客户端契约」
变成一条可 CI 化的命令（**112 条既有断言** = 车辆 / signal / road 三节；
**T-417 + 票 25 新增 21 条** = detector 节（空表侧 4 + 带采集点侧 5 + **活性端到端 4** + 负例 7
+ D3 续活 1）；
运行结束时工具会打印「旧 + 新增 = 总」三个实数，故此处不把总数写死）：

1. 自起 `target/release/liikesim-rs.exe serve --net <路网> --port <端口>`（独立端口，不碰 7000/7021）；
2. 就绪探测（连上 + 一次 `getSimulationTime`）；
3. 逐条发 **23 条车辆命令**并断言：成功串**逐字相等** / JSON 键集合 / Java List 文本形态
   （`^\\[.*\\]$` 且不含 `"`）/ Float 文本；
4. 发 **5 条负例**（坏车道、坏 vehicleId、空列表、未知 attribute、`distance <= 0`）断言失败串；
5. **signal 节（T-211）**：再发 **7 条信号命令** —— 3 条写入成功串逐字相等、4 条读取 JSON 语义相等
   （键集合 + 值类型，不比键序）、`getTrafficLightIdList` 按**集合**比 `{1, 2}` 且形态仍是 Java
   List 文本、`getMultipleTrafficLightsInfo` 的**部分成功**语义（`[1, 99]` ⇒ 只回 `1`、不报错）；
   随后发 **17 条信号族负例**（前缀 + 冒号逐字，含原版自身的冒号不对称）与一条 **D3 续活**断言
   （负例全表后 `getSimulationTime` 仍回可解析 Float 文本 ⇒ 没有任何一条失败命令弄断会话）；
6. **road 节（T-307）**：再发 **10 条路段/车道命令** —— 4 条路段读 + 3 条车道读 + 3 条车道写。
   写入是「写 → 回读 → 复原 → 回读」4 步、每步一条断言（只对成功串不算验证）；
   随后发 **21 条负例/契约项**（每条命令 ≥1 条，错误串逐字；含 3 条「缺必填键 ⇒ 回错误串、
   不断连接」的本实现 D3 契约）与一条 road 侧的 D3 续活断言。静态量（`name` / `laneNumber` /
   `laneLength` / `isOpen` / `speedLimit` / `vehicleTypeRestriction` 与全部错误串）**逐字**
   取自 `tools/golden/m3_roads.json`（原版 jar 实测），车流派生的动态量不进本节断言；
7. **按 PID 树杀进程**（`taskkill /F /T /PID`），再用 `netstat -ano | findstr <端口>` 复核端口已释放。

期望值都有独立来源（`CONSENSUS.md` §1 的串原文、路网 XML 的车道宽 `3.5`、Java `List.toString()`
形态），不是「拿实现重算一遍」——所以它能抓到契约漂移；成功串一律**相等**比较，不用「包含」代替。

detector 节（T-417）与「两个服务实例」
------------------------------------
检测器族 4 条命令的响应**取决于路网有没有 `<dataCapturePoints>`**，而默认路网零采集点
⇒ 一节内容需要**两个构型**，因此本工具 T-417 起会起**两个**服务实例（串行两次起停）：

| 段 | 实例 | 路网 | 端口 | 断言 |
|---|---|---|---|---|
| 空采集点表侧 | 第一个（既有那个） | `--net`（默认训练程序路网，无 `<dataCapturePoints>`） | `--port`（7033） | `[]` / `{}` / `数据采集点7不存在` / `数据采集点[7, 8]不存在` 逐字 |
| 带采集点侧 | 第二个（T-417 新增） | `--net-dcp`（默认 `tools/golden/m4_datacapture/m4_with_dcp.xml`，3 个采集点） | `--port-dcp`（默认 7036） | `start` 后 `[7, 8, 9]` 逐字、位置属性 JSON 键集合+值、`time=0` 统计属性错误串、`getAll` 恒 `{}`、`getMultiple([])` ⇒ `{}`、**活性端到端 4 条**（定点投放 → `simulationStep` → 查 `vehicleNumber` ≥ 1）、**7 条负例**逐字、D3 续活 |

**重启协议**（顺序即契约，不得并行两个服务）：既有三节跑完 → detector 空表侧（仍用第一实例）
→ `taskkill /F /T /PID` 停第一实例 → 复核 7033 本地列无 LISTENING → 换网起第二实例（独立端口
7036，不受 7033 的 `TIME_WAIT` 影响）→ 重连 → detector 带采集点侧 → 收尾复核**两个**端口。
`--keep-port` 只保留**最后**那个实例（中途停第一实例是协议的一部分，不可跳过）。
detector 节带采集点侧**新增活性端到端段**（票 25 / TD-67）：定点投放一辆车 → `simulationStep`
→ 查统计属性。这一段是本文件对「采样真的落表」的**唯一** socket 侧判据（此前只由 `cargo test`
直塞样本证明）。插入位置见 [`Smoke.run_detector_dcp`] 的顺序说明。
`interval` 缺键 / 非数字的判据**不在这里**：原版那条输入直接关 socket、无串可抄
（M4 交接 §2.7）；D3 改写后的 `请求失败：interval不是数字类型` 由
`src/detector_api.rs::tests::ac1_validation_order_matches_source` 的段 0 承载。

people 节与 nmv 节（T-601d2，顺带消费 TD-76）
--------------------------------------------
两个新节都接在 obstacle 节之后、**同一连接**（第二实例），不新增启停：

| 节 | 覆盖 | 关键判据 |
|---|---|---|
| `people` | 行人族 5 条（`addPeopleXY` / `moveSinglePeople` / `removePeople` / `getPeopleIdList` / `getSinglePeopleInfo`） | **pending 四步**（add 后 `[]` → step → `[1]` → remove 后仍 `[1]` → step → `[]`）、四属性数值（`x=1000000.05 ⇒ 1000000.0625`、`y=1e9 ⇒ 1000000000.0`）、角度环绕（`move{angle:270}` ⇒ `-90.0`）、**段序**（id 错先于 attributes 形态错）、两条族前缀的空格不对称、D3 续活 |
| `nmv` | 非机动车族 5 条（**退化族**） | 5 条全认领但一律 `请求失败：非机动车运行管理器尚未绑定`；6 种参数错的**顺序**（id → typeId → x/y/z/angle；attributes 形态先于元素类型）；**每条坏参数之后紧跟一条 `getPeopleIdList == []`** 证明连接没断 |

⚠ **nmv 节的第三方性天然弱，必须显式登记**：原版对这 10 条命令的每一种失败都**关连接**
（`ClientHandler` 只捕 `IOException`）⇒ 原版协议面不可区分「是哪个参数错」，也没有实测串可抄。
该节的断言串由源码 `socket/ClientRequest.java:1826/1833/1844/1855/1858/32` 锁定，
**非实测值**（详见 [`Smoke.run_nmv`] 的说明）。缓解办法就是那 6 条续活断言：
串对不对无法由原版背书，但「命令被认领、会话没断、后续命令可答」是可失败的事实
（`CONSENSUS.md` §11.2 R7）。

result 节（T-801-06）
--------------------
`showSimulationResult` 的判据是「响应串 + 落盘副作用」，**没有**可对拍的原版语料端
（用户裁决 D5：不建第 6 份黄金语料）⇒ 本节把「第 68 条命令可用」钉在**独立于被测代码**的
第三方断言上：真起进程、真连 socket、真读磁盘。它挂在**第二实例末尾**（同一连接，最后一个
动作是 `start` ⇒ 之后没有任何断言依赖仿真状态）：

| 断言块 | 判据 |
|---|---|
| 响应串 + 存活 | `显示仿真结果成功` 逐字；紧随的 `getSimulationTime` 回 `K*dt` 的四小数文本 |
| 文件集合差分 | 调用前后对结果文件落盘根做「文件名 → 字节数」差分：**恰 2 个**新名字、形态 `^\\d{13}-sim(Queue\\|Trajectory)\\.csv$`、既有文件一个不动 |
| 队列内容 | 表头逐字；行数 == `1 + K × 信控车道数`（车道数**从路网 XML 解析**，不写死 9）；每步的 `(路段, 车道)` 序列 == 路网信控车道升序；时刻列 == `0.1 … K*dt`；排队长度是 `N.0` 形态 |
| 轨迹内容 | 表头逐字；每行 7 列；`z` 恒 `0.0`；**两辆**自造车各恰 `K` 行且时刻逐行递增；分组连续、首现序 == 字节序升序（不是时间序）、组数 ≥ 2 |
| 重复调用 | 第二次又是 2 个**新**名字（4 个互不相同），第一次的两份字节数不变（永不覆盖） |
| 空场景 | 末尾 `start` 后不步进直接调用 ⇒ 只新增 **1** 个队列文件（字节 == 表头 + CRLF），**没有** `-simTrajectory.csv`（「不复刻 `clear()` 泄漏」的可断言项） |

**环境前置不静默**（票面 AC6）：结果文件落盘根（默认 `C:\\simfiles\\`，即 `spec.md` §4.6 的生产路径；TD-96 起可用 `--result-dir` 注入，同时注入服务端 ⇒ 多个冒烟进程可并发跑、互不看见对方的结果文件）不可创建/不可写 ⇒ 退出码 **2** 并写明原因（[`_probe_result_dir`] 同时用在 `main()` 的预检与本节开工处，两条路径都不许「少掉断言还绿」）。本节收尾**只删自己记下的名字**（[`Smoke.result_files`]）—— 目录里可能还有用户自己的产物。

报告尾行（TD-76）
-----------------
旧版汇总行的各节项数是**手抄**的，与总数对不上（分项之和 ≠ 总数）。现在改为
`Smoke.begin_section()` 在运行期用 `len(self.checks)` 的增量算出每节项数，
并显式打印「分节之和 == 总」的自校验行 ⇒ 加删断言时总数与分节自动同步，不再有第二个真相源。

用法
----
    python tools/proto_smoke.py
    python tools/proto_smoke.py --net "<其它路网.xml>" --port 7033
    python tools/proto_smoke.py --net-dcp tools/golden/m4_datacapture/m4_with_dcp.xml --port-dcp 7036
    python tools/proto_smoke.py --keep-port          # 调试用：不杀**最后**那个服务，打印 PID
    python tools/proto_smoke.py --port 7041 --port-dcp 7042 \\
        --result-dir runs/smoke_a/result             # 并发跑两份：各用各的端口与结果目录

退出码
------
0  全部断言通过（结尾打印 `ALL GREEN`）
1  存在断言失败（结尾打印 `FAILED k`，逐条打印「命令 / 期望 / 实际」）
2  环境/启动失败（exe 不在、端口被占、服务未就绪、连接断开、前置命令不符、
   `--net-dcp` 缺文件 —— 后者**不得**静默跳过 detector 节；结果文件落盘根不可创建/不可写
   —— **不得**静默跳过 result 节）

日志：`runs/m1_smoke.log`（`runs/` 在 `.gitignore`，不入库），可用 `--log` 改路径；
服务端子进程的输出写到同目录 `m1_smoke_server.log`（第一实例）与 `m1_smoke_server_dcp.log`
（detector 节的第二实例）。不用管道：`--keep-port` 时父进程退出会关掉读端，而 Rust 的
`println!` 遇 EPIPE 会 panic，那会让「保留的服务」当场自杀。

口径说明
--------
- **不调用 `getRsuReceivedBsms`**：原版该命令在无 OBU 场景会 NPE 并断连接
  （`spike-orig-online.md` §0.3），本脚本与本批对拍口径一致，不碰它。
- 起子进程前**显式剔除继承的 `LS_*` 环境变量**，验的是默认构建行为。
- 前置状态（要有车、要有可落位的 XY）全部用 `addVehicle` / `addVehicleXY` 自造，
  不依赖真实需求注入的时序。
"""

from __future__ import annotations

import argparse
import base64
import binascii
import json
import os
import re
import socket
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TextIO

from _spawn import no_window

__all__ = ["Check", "Fixture", "ProtoSocket", "Smoke", "main"]

# 22 个车辆属性名（`CONSENSUS.md` §1.4 原文，与 `src/vehicle_attrs.rs::VEHICLE_ATTRS` 同源）。
ALL_ATTRS: list[str] = [
    "speed", "lastSpeed", "acceleration", "isTransfer", "edgeId", "laneId", "position",
    "lateralOffset", "xCoordinate", "yCoordinate", "zCoordinate", "angle", "routeEdgeId",
    "nextEdgeId", "targetLaneIdList", "distance", "length", "width", "maxSpeed", "maxAccel",
    "maxDecel", "vehicleType",
]

# 4 个统计属性名（`CONSENSUS.md` §1.5 原文）。
STAT_ATTRS: list[str] = [
    "edgeTravelTime", "edgeEntranceTime", "edgeAverageSpeed", "edgeAverageAcceleration",
]

# signal 节锚定的交叉口（本路网节点 1；`probe-signals.json` 实测 id 列表 `[1, 2]`，两者构型相同）。
SIGNAL_LIGHT_ID: int = 1

# 锚相位：`setCurrentPhaseId(1, 1)` 把周期时钟钉在 0（`phaseTime[1] − duration[1] = 20 − 20`），
# 于是 `isCyclePoint = (nowCycleTime == cycleTime ? 1 : 0)` **确定性地**为 0 —— 不靠运气，
# 否则在「周期时钟恰好等于 cycleTime」那一秒读会读到 1（`CONSENSUS.md` §4.4 的采样结论）。
SIGNAL_ANCHOR_PHASE: int = 1

# 两个交叉口编号（`probe-signals.json` 的 `idlist` 实测 `[1, 2]`）。
SIGNAL_LIGHT_NUMS: tuple[int, int] = (1, 2)

# JSON 响应里交叉口的**字符串化整数键**（原版 Gson 把 `HashMap<Integer,…>` 的键序列化成字符串）。
SIGNAL_LIGHT_IDS: frozenset[str] = frozenset(str(n) for n in SIGNAL_LIGHT_NUMS)

# 每个交叉口的两个相位号（`phases` 子对象的键，同样是字符串化整数）。
SIGNAL_PHASE_IDS: frozenset[str] = frozenset({"1", "2"})

# `phases` 子对象的 5 个固定键（`CONSENSUS.md` §3.1 `phases` 子对象原文，原版 `:66-84`）。
SIGNAL_PHASE_KEYS: list[str] = [
    "phaseNo", "phaseName", "phaseState", "nextPhaseNo", "phaseDuration",
]

# 顶层整数型属性（原版是 Integer ⇒ JSON 里是裸整数，出现 `1.0` 这类浮点即契约漂移）。
SIGNAL_INT_ATTRS: frozenset[str] = frozenset({"currentPhaseId", "isCyclePoint"})

# 路网 XML 里每条车道的 `width="3.5"` ⇒ 车辆居中时左右边界垂距各 1.75 m
# （独立来源：`ramp_merge_2_zadao_highM.xml` 的 `<lane ... width="3.5">`）。
HALF_LANE_WIDTH = 1.75

# 前置状态最多推多少步等车（0.1 s/步 ⇒ 至多 600 s 仿真时间，实测数十步即出车）。
MAX_PREP_STEPS = 600

# Java `List.toString()` 形态：`[...]`，空 `[]`。
JAVA_LIST_RE = re.compile(r"^\[.*\]$")

#: detector 节第二实例的路网（仓库相对路径，`tools/golden/` 受版本控制；T-416 入库）。
#: 该路网含 `<dataCapturePoints>` 3 个采集点（dcNo 7/8/9）—— 原版 `start` 只吃 base64 包装（E11）。
DEFAULT_DCP_NET = "tools/golden/m4_datacapture/m4_with_dcp.xml"

#: detector 节第二实例的**独立端口**：与既有 `--port`（7033）分开，两次运行互不干扰
#: （票面 T-417 高不确定点 1 的缓解方案：避开第一实例端口的 `TIME_WAIT` 窗口）。
DEFAULT_DCP_PORT = 7036

#: 采集点族的全属性组（原版实测入参逐字，见 `orig_responses.json` 的 `params`）。
DETECTOR_ALL_ATTRS: list[str] = ["edgeId", "laneId", "vehicleNumber", "vehicleAverageSpeed"]

# ---------------------------------------------------------------- 票 25：detector 活性段入参
#: 活性段定点投放的车（票 25 / TD-67）。`m4_with_dcp.xml` 的 `road1/lane1` 上
#: `dcNo=7 @ loc 50.0`、`dcNo=8 @ loc 150.0` ⇒ `position = 110.0` 落在两点**之间**，
#: 且车辆只向 `loc` 增大方向走 ⇒ 只会扫过 `dc8`，永远到不了 `dc7`。
DETECTOR_LIVE_VEHICLE: str = "LIVE01"
DETECTOR_LIVE_LANDING: dict[str, Any] = {
    "vehicleId": DETECTOR_LIVE_VEHICLE,
    "vehicleTypeId": 3,  # 家用小轿车：normSpeed=16.67 / desiredSpeed=13.9 / length=5.0
    "edgeId": 1,
    "laneId": 1,
    "position": 110.0,
}

#: 活性段步进步数（票 25）。`dt` 默认 0.1 ⇒ 30 步 = 3 秒；车从 110.0 走到 150.0 是 40 m，
#: 按 ≈1.4–1.7 m/步算在第 2 秒内完成 ⇒ 3 秒窗口必然覆盖那一秒（余量 ≈ 6–8 步）。
#: 步进后**实测**整秒读数再定 `interval`（见 `_detector_live_sample`），不写死 3。
DETECTOR_LIVE_STEPS = 30

#: 活性段查询的采集点：`dcNo=8 @ road1/lane1/loc 150.0`（车辆落点 110.0 的正前方）。
DETECTOR_LIVE_POINT = 8

# ---------------------------------------------------------------- T-501d：obstacle 节入参
#: 障碍物族的三个合法属性名（源码 `ObstacleValueRetrieval.java:41-63` 的 switch 三 case）。
OBSTACLE_ALL_ATTRS: list[str] = ["obstacleType", "obstaclePoints", "obstacleCenterPoint"]

#: 第一块落石的入参（与 T-501c 入库语料 `add_rock_success` / `read_three_attributes`
#: 的 `params` **逐字相同** —— 期望值才有出处，不是拿本实现重算）。
OBSTACLE_ROCK1: dict[str, Any] = {"type": "落石", "size": 5.0, "x": 100.0, "y": 200.0}

#: 第二块落石的入参（同上，对应语料 `add_second_rock_success` /
#: `two_rocks_single_key_second_value`）。坐标与第一块**不同**，才能验顶替方向。
OBSTACLE_ROCK2: dict[str, Any] = {"type": "落石", "size": 3.0, "x": 500.0, "y": 600.0}

#: `obstaclePoints` 顶点数区间（源码 `RockfallEvent.java:45` 的 `(int)(rand*8.0)+6`）。
OBSTACLE_MIN_VERTICES, OBSTACLE_MAX_VERTICES = 6, 13

# ---------------------------------------------------------------- T-601d2：people / nmv 节入参
#: 行人族的四属性白名单（`CONSENSUS.md` §1.1；请求顺序即本节入参顺序，
#: 响应键序由 serde 的 `BTreeMap` 决定 ⇒ 属实现细节，不进断言）。
PEOPLE_ALL_ATTRS: list[str] = ["xCoordinate", "yCoordinate", "zCoordinate", "angle"]

#: 四属性的数值判别点（`CONSENSUS.md` §10 否证 12 手算过判据力，不是随手取的数）。
#: 两个判别点**必须同时断**，各自抓一类变异：
#: - `x = 1000000.05`：f32 在 1e6 处的间距是 0.125 ⇒ `Float.parseFloat → float → double`
#:   窄化后是 `1000000.0625`；漏掉 `as f32` 会得到 `1000000.05`（变异 F）。
#: - `y = 1e9`：`Utils.roundDouble`（f64 + `Math.round(double)` 的 **long** 饱和）给
#:   `1000000000.0`；误用 `Utils.roundFloat`（f32 + **int** 饱和）会得到 `214748.36`（变异 E）。
PEOPLE_BIG_X: float = 1000000.05
PEOPLE_BIG_Y: float = 1e9

#: 非机动车族的**退化终态串**（`src/nmv_api.rs::UNBOUND`；内层文案出自
#: `ClientRequest.java:32` 的 `IllegalStateException`，`请求失败：` 前缀是本实现的 D3 改写）。
NMV_UNBOUND: str = "请求失败：非机动车运行管理器尚未绑定"

# ---------------------------------------------------------------- T-801-06：result 节
#: 结果文件的落盘根目录**默认值**（`spec.md` §4.6：生产路径不设环境变量 —— 命令即触发面；
#: 与 `src/result_api.rs::DEFAULT_RESULT_DIR` 同一路径，但这里是**独立写一遍字面量**：
#: 断言要能抓到「实现把路径改到别处」，所以不能 import 被测常量）。
#: TD-96（票 26）：实际落盘根见 [`Smoke.result_dir`]（`--result-dir` 注入）。
DEFAULT_RESULT_DIR: Path = Path(r"C:\simfiles")

#: 两份结果文件的表头（逐字来源：原版 jar 在线实测 `evidence/orig_show_result_probe.json`
#: 的 `head_text[0]`，以及本实现 `src/result.rs` 的 `QUEUE_HEADER` / `TRAJECTORY_HEADER`）。
RESULT_QUEUE_HEADER: str = "时间,路段编号,车道编号,排队长度"
RESULT_TRAJECTORY_HEADER: str = "simTime,vehicleId,x,y,z,radian,speed"

#: 行尾：`BufferedWriter.newLine()` 在 Windows 上恒 CRLF（原版实测 `head_hex` 以 `0d0a` 收尾）。
RESULT_CRLF: str = "\r\n"

#: 文件名形态：13 位毫秒戳 + `-simQueue.csv` / `-simTrajectory.csv`
#: （原版实测 `1796470440285-simQueue.csv` / `1796470440697-simTrajectory.csv`）。
RESULT_NAME_RE = re.compile(r"^(\d{13})-sim(Queue|Trajectory)\.csv$")

#: result 节的自造车（用 `addVehicle` 定点投放 ⇒ 轨迹行数可**精确**确定，
#: 不依赖路网的自然发车时序）。
RESULT_VEHICLE: str = "R1"

#: **第二辆**自造车。存在理由（突变实验逼出来的）：轨迹只有一组时，「按字典序分组」与
#: 「逆序分组」在观测上**完全一样** ⇒ 分组断言退化成恒真（本节第一版就被
#: `trajectories.iter().rev()` 突变活下来）。两个编号（`A1` < `R1`，且 `A1` 后投放）
#: 才能同时抓「非字典序」与「按时间全局重排（两组交错）」两类变异。
RESULT_VEHICLE_PEER: str = "A1"

#: 本节推的步数（0.1 s/步 ⇒ 2 s 仿真时间）。取值理由：① 自造车在每一步都会被采样 ⇒
#: 轨迹恰 `K` 行；② 2 s 内自然发车**尚未**进入路网（原版探针实测首个自然车 ≥ 3 s），
#: 于是「R1 恰 K 行」不依赖发车时序；③ 队列 `1 + K × 9 = 181` 行，人工可核对。
RESULT_STEPS: int = 20

EXIT_OK, EXIT_FAILED, EXIT_ENV = 0, 1, 2


@dataclass
class Check:
    """一条断言的记录（供逐条 PASS/FAIL 表与日志复用）。"""

    seq: str
    func: str
    expected: str
    actual: str
    ok: bool


@dataclass
class Fixture:
    """前置状态：多车命令的两个对象 + 距离/前推点/摆位命令的锚车及其落位。

    锚车的挑选条件：不在连接器（`isTransfer == 0`）、未换道（`lateralOffset == 0`）、
    `position > 0`。三者分别保证「三距离有定义」「左右对称、中心为 0」「前推点在
    本路网恒 `[]`（假设 A1）」这三条期望值成立。
    """

    v1: str
    v2: str
    info: dict[str, dict[str, Any]]
    anchor: str
    anchor_edge: int
    anchor_lane: int


class ProtoSocket:
    """一请求一响应文本客户端（单行 JSON + `\\n` 分帧，按需累积到换行）。

    与 `tools/orig_socket_traj.py::SocketSim` 同形态的自带实现——那样本工具不依赖另一个
    工具的内部实现，也不假设一次 `recv` 能拿到整条响应（服务端保证「内容 + `\\n`」一次写出，
    但 TCP 仍可能分段）。
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 7033, timeout: float = 60.0) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.settimeout(timeout)
        self._buf = b""

    def call(self, function: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令并返回响应文本（已去掉行尾换行）。"""
        msg = json.dumps({
            "clientRequestFunction": function,
            "clientRequestParameter": params or {},
        }) + "\n"
        self._sock.sendall(msg.encode("utf-8"))
        while b"\n" not in self._buf:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise ConnectionError(f"服务端关闭连接（等待 {function} 的响应时）")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip()

    def close(self) -> None:
        """关闭连接。"""
        self._sock.close()


def _clip(text: str, limit: int = 96) -> str:
    """把过长的响应压成一行，便于表格对齐。"""
    flat = text.replace("\n", "\\n")
    return flat if len(flat) <= limit else flat[: limit - 3] + "..."


def _parses_as_json(text: str) -> bool:
    """`text` 能否被 `json.loads` 解析（Java `List.toString()` 的裸 token 文本应当**不能**）。"""
    try:
        json.loads(text)
    except json.JSONDecodeError:
        return False
    return True


def _json_or_none(text: str) -> Any:
    """尝试把响应文本解成 JSON；解不出（例如错误串）时返回 `None`。"""
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return None


def _parse_java_int_list(text: str) -> list[int] | None:
    """把 Java `List<Integer>.toString()` 文本解成整数列表；形态不符时返回 `None`。

    Java 形态 = 方括号包裹、逗号 + 空格分隔、**无引号**（`CONSENSUS.md` §3.0）。
    返回**列表**而不是集合：集合会掩盖重复元素（`[1, 1]` 与 `[1, 2]` 的集合不同，
    但 `[1, 1, 2]` 与 `[1, 2]` 的集合相同），故由调用方用 `sorted(...) == [...]` 比。
    """
    if not JAVA_LIST_RE.match(text) or '"' in text or "'" in text:
        return None
    body = text[1:-1].strip()
    if not body:
        return []
    out: list[int] = []
    for token in body.split(","):
        item = token.strip()
        if not re.fullmatch(r"-?\d+", item):
            return None
        out.append(int(item))
    return out


def _json_type_strict_equal(expected: Any, actual: Any, path: str = "$") -> str:
    """逐层比两棵 JSON 树：**类型严格**（`1` / `1.0` / `true` 互不相等），键序无关。

    返回空串 = 相等；否则返回第一条差异的人类可读描述。

    为什么需要它：`{"isOpen":1}` 与 `{"isOpen":true}` 在 `json.loads` 之后分别是
    `int` 与 `bool`，`==` 会把它们判成相等（`True == 1`）——那是 Python 的相等语义，
    不是 JSON 的。契约漂移恰好就长这样（AC6 的灵敏度自检就打在这一点上），
    所以类型必须单独比一次。

    >>> _json_type_strict_equal({"a": 1}, {"a": 1})
    ''
    >>> _json_type_strict_equal({"a": 1}, {"a": True})
    '$.a: 类型 int → bool（1 vs True）'
    >>> _json_type_strict_equal({"a": 1}, {"a": 1.0})[:18]
    '$.a: 类型 int → floa'
    """
    if isinstance(expected, bool) != isinstance(actual, bool):
        return (f"{path}: 类型 {type(expected).__name__} → {type(actual).__name__}"
                f"（{expected!r} vs {actual!r}）")
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            return f"{path}: 类型 dict → {type(actual).__name__}"
        missing = sorted(set(expected) - set(actual))
        extra = sorted(set(actual) - set(expected))
        if missing:
            return f"{path}: 缺键 {missing}"
        if extra:
            return f"{path}: 多键 {extra}"
        for key in sorted(expected):
            why = _json_type_strict_equal(expected[key], actual[key], f"{path}.{key}")
            if why:
                return why
        return ""
    if isinstance(expected, list):
        if not isinstance(actual, list):
            return f"{path}: 类型 list → {type(actual).__name__}"
        if len(expected) != len(actual):
            return f"{path}: 长度 {len(expected)} → {len(actual)}"
        for index, (exp_item, act_item) in enumerate(zip(expected, actual)):
            why = _json_type_strict_equal(exp_item, act_item, f"{path}[{index}]")
            if why:
                return why
        return ""
    if type(expected) is not type(actual):
        return (f"{path}: 类型 {type(expected).__name__} → {type(actual).__name__}"
                f"（{expected!r} vs {actual!r}）")
    if expected != actual:
        return f"{path}: 值 {expected!r} → {actual!r}"
    return ""


def _at(value: Any, path: str) -> tuple[bool, Any]:
    """按 `a.b.c` 点路径取值，返回 `(是否找到, 值)`（只走 dict，不做下标推断）。"""
    cur = value
    for part in path.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return False, None
        cur = cur[part]
    return True, cur


def _validate_signal_values(value: Any, expected: dict[str, Any]) -> str | None:
    """按**点路径**比对具体值（例如 `{"phases.1.phaseDuration": 20}`），合格返回 `None`。

    同时比 `type`：`20` 与 `20.0` 在 Python 里 `==` 成立，但契约上「整数属性不得出现 `.0`」，
    只比 `==` 会漏掉这类漂移。
    """
    for path, want in expected.items():
        found, got = _at(value, path)
        if not found:
            return f"缺键路径 {path}"
        if got != want or type(got) is not type(want):
            return f"{path} 期望 {want!r}（{type(want).__name__}）实际 {got!r}（{type(got).__name__}）"
    return None


def _validate_signal_phases(value: Any, ids: frozenset[str] = SIGNAL_PHASE_IDS) -> str | None:
    """校验 `phases` 子对象：键集 == `ids`，每相位恰 5 键且值类型正确；合格返回 `None`。

    `phaseNo` / `nextPhaseNo` / `phaseDuration` 必须是**整数**（排除 `bool`）：JSON 的 `1.0`
    会解析成 `float` ⇒ 被拒，因为原版 Gson 序列化 Integer 不会带 `.0`（共识 §3.0）。
    """
    if not isinstance(value, dict):
        return f"phases 不是对象（{type(value).__name__}）"
    if set(value) != set(ids):
        return f"phases 键集合不符：{sorted(value)} != {sorted(ids)}"
    for key, phase in value.items():
        if not isinstance(phase, dict):
            return f"相位 {key} 不是对象（{type(phase).__name__}）"
        if set(phase) != set(SIGNAL_PHASE_KEYS):
            return f"相位 {key} 键集合不符：{sorted(phase)} != {sorted(SIGNAL_PHASE_KEYS)}"
        for name in ("phaseNo", "nextPhaseNo", "phaseDuration"):
            if not isinstance(phase[name], int) or isinstance(phase[name], bool):
                return f"相位 {key}.{name} 不是整数：{phase[name]!r}"
        for name in ("phaseName", "phaseState"):
            if not isinstance(phase[name], str):
                return f"相位 {key}.{name} 不是字符串：{phase[name]!r}"
    return None


def _validate_signal_attrs(value: Any, attrs: list[str]) -> str | None:
    """校验单交叉口属性对象：顶层 dict、键集 == 请求的 `attrs`、各值类型正确；合格返回 `None`。"""
    if not isinstance(value, dict):
        return f"不是对象（{type(value).__name__}）"
    if set(value) != set(attrs):
        return f"键集合不符：{sorted(value)} != {sorted(attrs)}"
    for name in attrs:
        if name in SIGNAL_INT_ATTRS:
            if not isinstance(value[name], int) or isinstance(value[name], bool):
                return f"{name} 不是整数：{value[name]!r}（原版是 Integer，不得出现 .0）"
        elif name == "phases":
            why = _validate_signal_phases(value[name])
            if why:
                return why
    return None


def _validate_signal_map(value: Any, ids: frozenset[str], attrs: list[str]) -> str | None:
    """校验多交叉口 / 全量响应：顶层 dict、键集 == `ids`、每值按 `_validate_signal_attrs` 校验。"""
    if not isinstance(value, dict):
        return f"不是对象（{type(value).__name__}）"
    if set(value) != set(ids):
        return f"交叉口键集合不符：{sorted(value)} != {sorted(ids)}"
    for key, inner in value.items():
        why = _validate_signal_attrs(inner, attrs)
        if why:
            return f"交叉口 {key}：{why}"
    return None


def _repo_root() -> Path:
    """仓库根（`tools/` 的上一级）：日志与默认 exe 都相对它解析。"""
    return Path(__file__).resolve().parents[1]


def _clean_env() -> dict[str, str]:
    """剔除全部 `LS_*` 的环境变量副本（冒烟验的是默认构建行为）。"""
    return {k: v for k, v in os.environ.items() if not k.startswith("LS_")}


def _port_report(port: int) -> tuple[list[str], list[str]]:
    """`netstat -ano` 里「本端口仍被占用」的行，以及字面命中本端口的全部行。

    占用只看**本地地址列**（netstat 第 2 列以 `:<port>` 结尾）——已结束连接的 `TIME_WAIT`
    残留会把 `<port>` 列在**远端地址**列（本地是客户端临时端口），那不是端口被占。
    两者都返回：前者是判据，后者供日志留证（便于按 `findstr <port>` 口径核对）。
    """
    try:
        out = subprocess.run(
            ["netstat", "-ano"], capture_output=True, text=True, timeout=60, **no_window(),
        ).stdout
    except (OSError, subprocess.SubprocessError) as exc:
        return [f"netstat 执行失败: {exc}"], []
    any_re = re.compile(rf":{port}(?:\s|$)")
    local_hits: list[str] = []
    any_hits: list[str] = []
    for raw in out.splitlines():
        line = raw.strip()
        if not any_re.search(line):
            continue
        any_hits.append(line)
        fields = line.split()
        if len(fields) >= 2 and fields[1].endswith(f":{port}"):
            local_hits.append(line)
    return local_hits, any_hits


def _wait_port_free(port: int, timeout: float = 10.0) -> tuple[bool, list[str], list[str]]:
    """轮询直到本端口不再被占用（返回 `(是否释放, 占用行, 字面命中行)`）。"""
    deadline = time.time() + timeout
    local_hits: list[str] = []
    any_hits: list[str] = []
    while True:
        local_hits, any_hits = _port_report(port)
        if not local_hits:
            return True, [], any_hits
        if time.time() >= deadline:
            return False, local_hits, any_hits
        time.sleep(0.25)


def _wait_port_bindable(port: int, timeout: float = 10.0) -> bool:
    """轮询直到端口可绑（幂等重跑时容忍上一次的残留）。

    **仅作辅助信号**：Windows 允许两个进程绑同一 `addr:port`（不做 `SO_EXCLUSIVEADDRUSE`），
    所以「能 bind」不能证明端口空闲，占用判定以 [`_port_in_use`] 的 netstat 结论为准。
    """
    deadline = time.time() + timeout
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind(("127.0.0.1", port))
                return True
            except OSError:
                if time.time() >= deadline:
                    return False
                time.sleep(0.25)


def _port_in_use(port: int) -> list[str]:
    """netstat 里本端口的**非 `TIME_WAIT`** 本地行（= 真被占用：LISTENING/ESTABLISHED/…）。"""
    local_hits, _ = _port_report(port)
    return [line for line in local_hits if "TIME_WAIT" not in line]


def _server_log_path(log_path: Path) -> Path:
    """服务端子进程输出的落盘路径（同目录，`runs/` 已被 gitignore）。

    刻意**不用管道**：`--keep-port` 时父进程退出会关掉管道读端，而 Rust 的 `println!`
    遇 EPIPE 会 panic —— 那会让「保留的服务」当场自杀。落文件对两种模式都安全。
    """
    return log_path.with_name(f"{log_path.stem}_server{log_path.suffix}")


def _start_server(exe: Path, net: Path, port: int, dt: float, sink: TextIO,
                  result_dir: Path | None = None) -> subprocess.Popen[str]:
    """起 `liikesim-rs serve`，输出写到 `sink`（文件句柄），便于日志留证。

    `result_dir` 非空时追加 `--result-dir <dir>`，把服务端落盘根注入成与本节断言同一目录（TD-96）；`None` ⇒ 不传 ⇒ 服务端用默认值（默认行为不变）。
    """
    cmd = [str(exe), "serve", "--net", str(net), "--dt", str(dt), "--port", str(port)]
    if result_dir is not None:
        cmd += ["--result-dir", str(result_dir)]
    return subprocess.Popen(
        cmd,
        stdout=sink,
        stderr=subprocess.STDOUT,
        env=_clean_env(),
        **no_window(),
    )


def _kill_tree(pid: int) -> None:
    """按 PID 树强制结束服务进程（`taskkill /F /T /PID`）。"""
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)], capture_output=True, text=True,
                   **no_window())


def _connect(port: int, timeout: float = 25.0) -> ProtoSocket:
    """等服务起来并连上（就绪探测第一段）。"""
    deadline = time.time() + timeout
    last: Exception | None = None
    while time.time() < deadline:
        try:
            return ProtoSocket(port=port)
        except OSError as exc:
            last = exc
            time.sleep(0.2)
    raise RuntimeError(f"连不上 127.0.0.1:{port}（{last}）")


def _people_add(people_id: str, x: float, y: float) -> dict[str, Any]:
    """`addPeopleXY` 的**全参**（六项全必填；`z` / `angle` 是源码解析后**丢弃**的两个参数）。

    `CONSENSUS.md` §1.1：`processPendingAdds` 只用 `data[2]/data[3]`（= `x`/`y`），
    故 `z`/`angle` 传任何合法数字都不影响落地坐标 —— 但它们仍**必须存在**，
    缺一个原版就 NPE 关连接（本实现回 `请求失败：<键名>不是数字类型`）。
    """
    return {"peopleId": people_id, "peopleTypeId": 1, "x": x, "y": y, "z": 0.0, "angle": 0.0}


def _people_move(people_id: str, x: float, y: float, angle: float) -> dict[str, Any]:
    """`moveSinglePeople` 的全参：**没有** `peopleTypeId`（源码 `:1713-1717` 的形参表就没有）。

    `angle` 在落地时合成 velocity（`(cos a, sin a) × 1.14`），查询侧再用 `atan2` 回算
    ⇒ 值域 `(-180, 180]`，所以 `270` 会读回 `-90.0`（不是 `270.0`）。
    """
    return {"peopleId": people_id, "x": x, "y": y, "z": 0.0, "angle": angle}


# ---------------------------------------------------------------- T-801-06：result 节的小工具
def _decode_net_text(net_path: Path) -> str:
    """读路网文件并解出 XML 正文。

    路网 XML 是 **base64 包装**的（`AGENTS.md` §6），直接读会得到乱码。这里**只**做
    「剥空白 → base64 → UTF-8」三步，解不出来就退回原文 —— 有些语料是裸 XML
    （`tools/golden/` 下的路网两种形态都出现过），两种都要能读。

    返回的正文只用于**数车道**（[`_net_signalized_lanes`]），所以容错取向是「尽力解出正文」，
    不做 schema 校验：解不出 `<` 就当原文处理，最终由「车道集合为空 ⇒ 前置失败」兜住。
    """
    raw = net_path.read_bytes()
    text = raw.decode("utf-8", "ignore")
    # 只有「整份文件都是 base64 字母表」才尝试解码：`b64decode(validate=False)` 会**静默丢弃**
    # 非法字符，裸 XML 交给它只会得到乱码（这正是不加前置判据时的坑）。
    packed = re.sub(r"\s+", "", text)
    if packed and re.fullmatch(r"[A-Za-z0-9+/=]+", packed):
        try:
            decoded = base64.b64decode(packed).decode("utf-8", "ignore")
        except (binascii.Error, ValueError):
            decoded = ""
        if "<" in decoded:
            return decoded
    return text


def _net_signalized_lanes(net_path: Path) -> list[tuple[int, int]]:
    """从路网 XML 解析**信控车道**（`<lane nodeId != 0>`）的 `(路段号, 车道号)` 升序表。

    这是 result 节「队列行数」与「行序」两个期望值的**独立来源**：被测代码按
    `lane.nodeId != 0` 筛选车道（`spec.md` §4.3 / 原版 `VehicleStatistics.java:386-399`），
    而这里直接从**输入数据**（路网 XML）数出来，既不 import 被测常量，也不把 9 写死
    —— 换 `--net` 时断言自动跟着变，不会因为「9 是 handM 的事实」而假红。

    `nodeId` 缺失/坏值按 0 处理（与本实现的兜底口径一致：T-801-05 AC8）。
    """
    text = _decode_net_text(net_path)
    lanes: list[tuple[int, int]] = []
    for match in re.finditer(r"<lane\b([^>]*)>", text):
        attrs = dict(re.findall(r'(\w+)="([^"]*)"', match.group(1)))
        try:
            road_no = int(attrs.get("roadsegId", ""))
            lane_no = int(attrs.get("laneNo", ""))
            node_id = int(attrs.get("nodeId", "0"))
        except ValueError:
            continue
        if node_id != 0:
            lanes.append((road_no, lane_no))
    return sorted(lanes)


def _probe_result_dir(path: Path) -> str | None:
    """结果目录的**环境前置**判据：可创建且可写。`None` = 可用，否则回一句原因。

    「不可创建」与「不可写」分开报（票面 AC6 要写明原因）：
    - 路径被同名**普通文件**占住 ⇒ `mkdir(exist_ok=True)` 抛 `FileExistsError`；
    - 目录存在但无写权限 ⇒ 探针文件 `write_text` 抛 `PermissionError`。

    探针文件名带 PID（并发跑两份冒烟也不会互相看到对方的探针），写完立即删掉 ——
    它**不**出现在调用前后的集合差分里（本函数在快照之前调用）。
    """
    try:
        path.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        return f"结果目录不可创建：{path}（{exc}）"
    probe = path / f"_proto_smoke_probe_{os.getpid()}.tmp"
    try:
        probe.write_text("probe", encoding="utf-8")
    except OSError as exc:
        return f"结果目录不可写：{path}（{exc}）"
    finally:
        try:
            probe.unlink()
        except OSError:
            pass
    return None


def _simfiles_snapshot(result_dir: Path) -> dict[str, int]:
    """结果目录的「文件名 → 字节数」快照（只数普通文件，目录/链接不计）。

    目录不存在或读不了时回空字典：**不是**静默通过 —— 判据在 [`_probe_result_dir`]，
    这里只负责「差分」这一件事。

    `result_dir` 是**入参**而不是模块常量（TD-96 / 票 26）：并发跑多个冒烟进程时各自差分自己的目录，看不见对方的新文件。
    """
    try:
        return {p.name: p.stat().st_size for p in result_dir.iterdir() if p.is_file()}
    except OSError:
        return {}


def _split_crlf(raw: bytes) -> tuple[list[str], str]:
    """把结果文件字节切成行（含表头），并检查「UTF-8 + 末尾 CRLF + 无裸 LF/CR」。

    返回 `(行列表, 失败原因)`；原因为空串表示形态合格。失败时行列表仍尽量给出
    （已按 CRLF 切开的部分），供报告里显示实际内容。
    """
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        return [], f"不是 UTF-8：{exc}"
    if not text:
        return [], "文件为空"
    if not text.endswith(RESULT_CRLF):
        return text.split(RESULT_CRLF), "末尾不是 CRLF（行尾不是 CRLF 或文件被截断）"
    lines = text[: -len(RESULT_CRLF)].split(RESULT_CRLF)
    if any("\n" in line or "\r" in line for line in lines):
        return lines, "存在裸 LF/CR（行尾必须逐行 CRLF）"
    return lines, ""


def _expected_time_text(step: int, dt: float) -> str:
    """第 `step` 步之后 `simTime` 的文本形态（`step ≥ 1`）。

    两条**独立**事实合成，不复制实现的格式化函数：
    1. 仿真时刻 = `step × dt`，落盘前按 4 位小数收敛（`spec.md` §4.5 / 原版
       `UpdateVehicleLocation` 的时刻口径，实测 `0.1 … 900.0000`）；
    2. Java `Float.toString` 的最短表示，整数值必须带 `.0`（`11.0`，不是 `11`）。
    """
    value = round(step * dt, 4)
    text = f"{value:.4f}".rstrip("0")
    return f"{text}0" if text.endswith(".") else text


def _result_name_kind(name: str) -> str:
    """结果文件名 → `"Queue"` / `"Trajectory"`；形态不符（含空名）→ 空串。

    形态判据只此一处：`_result_name_kind(x) == "Queue"` 同时覆盖「后缀对」与
    「13 位毫秒戳前缀」（正则的 `(\\d{13})` 组必须在）。
    """
    match = RESULT_NAME_RE.match(name)
    return match.group(2) if match else ""


class Smoke:
    """23 条命令 + 5 条负例的执行器：发请求、断契约、记账。"""

    def __init__(self, client: ProtoSocket, log_path: Path,
                 result_dir: Path | None = None) -> None:
        self._c = client
        self.log_path = log_path
        #: 本实例的结果文件落盘根（TD-96 / 票 26）：`--result-dir` 注入，缺省取 [`DEFAULT_RESULT_DIR`]。构造期决定 ⇒ 客户端参数改不了它（R3 不变），但并发两个冒烟进程可各用各的目录；服务端侧由 `_start_server` 注入同一个值（不一致即断言红）。
        self.result_dir: Path = result_dir if result_dir is not None else DEFAULT_RESULT_DIR
        self.checks: list[Check] = []
        self.lines: list[str] = []
        #: 既有三节（车辆 / signal / road）的断言条数，由 [`Smoke.mark_legacy_boundary`] 记下；
        #: 报告里据此打印「旧 + 新增 = 总」（AC6），而不是把 112 写死在代码里。
        self.legacy_count: int | None = None
        #: 分节统计（TD-76）：每组是 `(节名, 起点下标)`，项数由相邻起点之差在报告时算出。
        #: 第一组固定是「（未分组）」：若有断言在第一次 [`Smoke.begin_section`] 之前登记，
        #: 它会落在这里**显形**，而不是被静默算进某一节（那正是 TD-76 的失真形态）。
        self._sections: list[tuple[str, int]] = [("（未分组）", 0)]
        #: result 节自产的结果文件（收尾**只删这些**：结果目录里还有用户的原版探针产物）。
        self.result_files: list[Path] = []

    # ---------------------------------------------------------------- 记账
    def note(self, line: str) -> None:
        """打印并缓存一行输出（缓存用于一次性落日志）。"""
        print(line)
        self.lines.append(line)

    def _record(self, seq: str, func: str, expected: str, actual: str, ok: bool) -> None:
        """登记一条断言并打印一行结果（失败时报告段还会打「命令/期望/实际」三行）。"""
        self.checks.append(Check(seq=seq, func=func, expected=expected, actual=actual, ok=ok))
        flag = "PASS" if ok else "FAIL"
        self.note(f"  {seq:<4} {func:<40} {flag}  {_clip(actual)}")

    def _send(self, func: str, params: dict[str, Any] | None = None) -> str:
        """发一条命令（不记账：供前置状态与需要自行判定的断言使用）。"""
        return self._c.call(func, params or {})

    def _exact(self, seq: str, func: str, params: dict[str, Any], expected: str) -> str:
        """发命令并要求响应与 `expected` **逐字相等**。"""
        actual = self._send(func, params)
        self._record(seq, func, expected, actual, actual == expected)
        return actual

    def _assert(self, seq: str, func: str, expected: str, actual: str, ok: bool) -> None:
        """登记一条**结构型**断言（期望值是一句话的契约描述，不是单一字面量）。"""
        if not ok:
            self.note(f"        [{seq}] 结构不符：expected {expected}")
        self._record(seq, func, expected, actual, ok)

    def fixture(self, seq: str, func: str, params: dict[str, Any] | None, expected: str) -> str:
        """执行一条**前置状态**命令；不符即抛 `RuntimeError`（不计入 23 条断言）。"""
        actual = self._send(func, params)
        mark = "ok" if actual == expected else "MISMATCH"
        self.note(f"[fixture] {seq} {func} -> {_clip(actual)}（{mark}）")
        if actual != expected:
            raise RuntimeError(f"前置命令 {func} 期望 {expected!r}，实际 {actual!r}")
        return actual

    def fail_count(self) -> int:
        """失败断言条数。"""
        return sum(1 for c in self.checks if not c.ok)

    # ---------------------------------------------------------------- 前置
    def prepare(self) -> Fixture:
        """起仿真、推到「≥2 辆车」、选出一辆可用锚车。"""
        t = self._send("getSimulationTime")
        try:
            float(t)
        except ValueError:
            raise RuntimeError(f"服务未就绪：getSimulationTime 返回 {t!r}（应为 Float 文本）")
        self.note(f"[fixture] getSimulationTime -> {t}（就绪）")
        self.fixture("F1", "start", {}, "开启仿真成功")

        ids: list[str] = []
        steps = 0
        for steps in range(1, MAX_PREP_STEPS + 1):
            self._send("simulationStep")
            ids = self._vehicle_ids()
            if len(ids) >= 2:
                break
        if len(ids) < 2:
            raise RuntimeError(f"前置失败：{MAX_PREP_STEPS} 步后仍不足 2 辆车（{ids}）")
        self.note(f"[fixture] 推 {steps} 步得到 {len(ids)} 辆车（多车命令用前两辆）")

        # 候选属性（选锚车 + 多车命令用的车道号都从这里取，避免再发额外请求）
        probe = ids[:8]
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": probe,
                          "attributes": ["edgeId", "laneId", "isTransfer", "lateralOffset", "position"]})
        try:
            info: dict[str, dict[str, Any]] = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"前置 getMultipleVehiclesInfo 非 JSON：{raw!r}（{exc}）")

        anchor = ""
        for vid in probe:
            a = info.get(vid, {})
            if (a.get("isTransfer") == 0 and a.get("lateralOffset") == 0
                    and isinstance(a.get("position"), (int, float)) and a["position"] > 0):
                anchor = vid
                break
        if not anchor:
            # 兜底：自造一辆可控锚车（`position > 0` ⇒ 前推点的 A1 期望值 `[]` 成立）
            anchor = "ANCHOR"
            self.fixture("F2", "addVehicle",
                         {"vehicleId": anchor, "vehicleTypeId": 3,
                          "edgeId": int(info[probe[0]]["edgeId"]),
                          "laneId": int(info[probe[0]]["laneId"]), "position": 20.0},
                         "添加车辆成功")
            self.note(f"[fixture] 无自然车满足锚点条件，已自造锚车 {anchor}")

        fx = Fixture(v1=ids[0], v2=ids[1], info=info, anchor=anchor,
                     anchor_edge=self._int_attr(anchor, "edgeId"),
                     anchor_lane=self._int_attr(anchor, "laneId"))
        self.note(f"[fixture] v1={fx.v1} v2={fx.v2} "
                  f"anchor={fx.anchor}(edge={fx.anchor_edge} lane={fx.anchor_lane})")
        return fx

    # ---------------------------------------------------------------- 23 条命令
    def run_commands(self, fx: Fixture) -> None:
        """逐条跑 23 条命令并断契约（写入 10 / 读取 8 / 增删摆位 5，按共识编号）。"""
        two = [fx.v1, fx.v2]
        lane1 = int(fx.info.get(fx.v1, {}).get("laneId", fx.anchor_lane))
        lane2 = int(fx.info.get(fx.v2, {}).get("laneId", fx.anchor_lane))

        self.note("--- 写入 10 条 ---")
        self._exact("01", "setSingleVehicleSpeed",
                    {"vehicleId": fx.v1, "speed": 12.0}, "设置车辆速度成功")
        self._exact("02", "setMultipleVehiclesSpeed",
                    {"vehicleIdList": two, "speedList": [10.0, 11.0]}, "设置车辆速度成功")
        self._exact("03", "setSingleVehicleAcceleration",
                    {"vehicleId": fx.v1, "acceleration": 1.0}, "设置车辆加速度成功")
        self._exact("04", "setMultipleVehiclesAcceleration",
                    {"vehicleIdList": two, "accelerationList": [1.0, 0.5]}, "设置车辆加速度成功")
        self._exact("05", "setSingleVehicleMaxSpeed",
                    {"vehicleId": fx.v1, "maxSpeed": 20.0}, "设置车辆最大速度成功")
        self._exact("06", "setMultipleVehiclesMaxSpeed",
                    {"vehicleIdList": two, "maxSpeedList": [20.0, 20.0]}, "设置车辆最大速度成功")
        self._exact("07", "setSingleVehicleRoute",
                    {"vehicleId": fx.v1, "route": "1 2 3"}, "设置车辆路径成功")
        self._exact("08", "setMultipleVehiclesRoute",
                    {"vehicleIdList": two, "routeList": ["1 2 3", "2 3 4"]}, "设置车辆路径成功")
        self._exact("09", "setSingleVehicleTargetLane",
                    {"vehicleId": fx.anchor, "laneId": fx.anchor_lane}, "设置车辆目标车道成功")
        self._exact("10", "setMultipleVehiclesTargetLane",
                    {"vehicleIdList": two, "laneIdList": [lane1, lane2]}, "设置车辆目标车道成功")

        self.note("--- 读取 8 条 ---")
        self._check_multiple_info("11", two)
        self._check_java_list("12", "getDepartedVehicleIdList")
        self._check_java_list("13", "getArrivedVehicleIdList")
        self._check_statistics("14")
        self._check_lane_distance("15", "getSingleVehicleDistanceToLaneLeft", fx, "left")
        self._check_lane_distance("16", "getSingleVehicleDistanceToLaneRight", fx, "right")
        self._check_lane_distance("17", "getSingleVehicleDistanceToLaneCenter", fx, "center")
        self._check_forward_points("18", fx)

        self.note("--- 增删摆位 5 条 ---")
        self._run_place_commands(fx)

    def _check_multiple_info(self, seq: str, two: list[str]) -> None:
        """`getMultipleVehiclesInfo`：键集合 == 请求的两个 id，每车恰 22 键，`isTransfer` 是整数。"""
        resp = self._send("getMultipleVehiclesInfo", {"vehicleIdList": two, "attributes": ALL_ATTRS})
        expected = "JSON dict，键 = 请求的 2 个 id，每车 22 键，isTransfer ∈ {0,1}（整数）"
        ok, why = False, ""
        try:
            info = json.loads(resp)
        except json.JSONDecodeError as exc:
            why = f"非 JSON：{exc}"
        else:
            if not isinstance(info, dict):
                why = "不是 dict"
            elif set(info) != set(two):
                why = f"键集合不符：{sorted(info)}"
            elif any(not isinstance(m, dict) or set(m) != set(ALL_ATTRS) for m in info.values()):
                why = f"某车属性键集合不符：{[sorted(m) for m in info.values()][:1]}"
            elif any(not isinstance(m["isTransfer"], int) or isinstance(m["isTransfer"], bool)
                     for m in info.values()):
                why = "isTransfer 不是整数（原版是 Integer，不是 bool）"
            else:
                ok = True
        self._assert(seq, "getMultipleVehiclesInfo", expected if ok else f"{expected}；原因={why}",
                     resp, ok)

    def _check_java_list(self, seq: str, func: str) -> None:
        """Java `List.toString()` 形态：`^\\[.*\\]$` 且**不含引号**（非空时 `json.loads` 必须失败）。"""
        resp = self._send(func)
        expected = '文本 ^\\[.*\\]$ 且不含 "（非空时 json.loads 必须失败）'
        ok = bool(JAVA_LIST_RE.match(resp)) and '"' not in resp
        why = ""
        if not ok:
            why = "形态不符或出现引号（训练端 strip(\"[]\").split(\",\") 会带脏）"
        elif resp != "[]" and _parses_as_json(resp):
            ok, why = False, "非空列表竟然能被 json.loads 解析（应为裸 token）"
        self._assert(seq, func, expected if ok else f"{expected}；原因={why}", resp, ok)

    def _check_statistics(self, seq: str) -> None:
        """`getAllVehiclesStatistics`：`{id: {attr: {edge: 数}}}`，每车恰 4 个属性键。"""
        resp = self._send("getAllVehiclesStatistics", {"attributes": STAT_ATTRS})
        expected = "JSON dict（非空），每车 4 键，每值 {edge: 数}"
        ok, why = False, ""
        try:
            stats = json.loads(resp)
        except json.JSONDecodeError as exc:
            why = f"非 JSON：{exc}"
        else:
            if not isinstance(stats, dict) or not stats:
                why = "不是非空 dict"
            elif any(not isinstance(m, dict) or set(m) != set(STAT_ATTRS) for m in stats.values()):
                why = f"某车统计键集合不符：{[sorted(m) for m in stats.values()][:1]}"
            elif any(not isinstance(d, dict) for m in stats.values() for d in m.values()):
                why = "某属性不是 {edge: 数} 对象"
            elif any(not isinstance(x, (int, float))
                     for m in stats.values() for d in m.values() for x in d.values()):
                why = "某边的值不是数字"
            else:
                ok = True
        self._assert(seq, "getAllVehiclesStatistics", expected if ok else f"{expected}；原因={why}",
                     resp, ok)

    def _check_lane_distance(self, seq: str, func: str, fx: Fixture, side: str) -> None:
        """三距离命令：Float 文本；锚车在车道中心 ⇒ 中心 `0.0`、左右各 `1.75`（车道宽 3.5/2）。"""
        resp = self._send(func, {"vehicleId": fx.anchor, "laneId": fx.anchor_lane})
        want = {"left": HALF_LANE_WIDTH, "right": HALF_LANE_WIDTH, "center": 0.0}[side]
        expected = f"Float 文本，期望值 {want}"
        ok, why = False, ""
        try:
            got = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if abs(got - want) > 1e-6:
                why = f"数值不符：expected {want} actual {got}"
            else:
                ok = True
        self._assert(seq, func, expected if ok else f"{expected}；原因={why}", resp, ok)

    def _check_forward_points(self, seq: str, fx: Fixture) -> None:
        """`getSingleVehicleForwardPathPoints`：本路网每条路只有 1 个几何段 ⇒ `pos>0` 恒 `[]`（假设 A1）。

        形态断言（`^\\[.*\\]$` 且不含引号）始终生效；期望串 `[]` 的依据是 `CONSENSUS.md` §1.2
        的源码事实（`segment.start >= startPosition` 分支），不是本实现的取舍。
        """
        resp = self._send("getSingleVehicleForwardPathPoints",
                          {"vehicleId": fx.anchor, "distance": 50.0})
        expected = "[]（本路网每路仅 1 段，pos>0 时的源码事实）"
        ok = resp == "[]" and bool(JAVA_LIST_RE.match(resp)) and '"' not in resp
        self._assert(seq, "getSingleVehicleForwardPathPoints",
                     expected if ok else f"{expected}；实际={_clip(resp)}", resp, ok)

    # ---------------------------------------------------------------- 增删摆位 5 条
    def _run_place_commands(self, fx: Fixture) -> None:
        """19–23：用自造车 EXT_PRE/EXT_A/EXT_B 与其**运行时读回**的车道中心点做前置。

        坐标全部来自 `xCoordinate/yCoordinate` 读数，不硬编码几何；`EXT_PRE` 与 `EXT_A`
        只在 `position` 上不同（30/60 m，本路网最短路 112 m ⇒ 都在路段内）。
        """
        edge, lane = fx.anchor_edge, fx.anchor_lane
        self.fixture("F3", "addVehicle",
                     {"vehicleId": "EXT_PRE", "vehicleTypeId": 3, "edgeId": edge,
                      "laneId": lane, "position": 60.0}, "添加车辆成功")
        pre_xy = self._xy_of("EXT_PRE")
        self.note(f"[fixture] EXT_PRE 落在 edge={edge} lane={lane} pos=60 → (x={pre_xy[0]}, y={pre_xy[1]})")

        # 19 addVehicle：成功串逐字 + 后置（在网、进 departed 增量表）
        self._exact("19", "addVehicle",
                    {"vehicleId": "EXT_A", "vehicleTypeId": 3, "edgeId": edge,
                     "laneId": lane, "position": 30.0}, "添加车辆成功")
        a_xy = self._xy_of("EXT_A")
        in_list = "EXT_A" in self._vehicle_ids()
        in_departed = "EXT_A" in self._send("getDepartedVehicleIdList")
        self._assert("19b", "addVehicle(后置)",
                     "EXT_A ∈ getVehicleIdList 且 ∈ getDepartedVehicleIdList（外部投放不 step 即可见）",
                     f"in_list={in_list} in_departed={in_departed} xy=({a_xy[0]}, {a_xy[1]})",
                     in_list and in_departed)

        # 20 addVehicleXY：用 EXT_PRE 的车道中心点反解回同一落位
        self._exact("20", "addVehicleXY",
                    {"vehicleId": "EXT_B", "vehicleTypeId": 3, "x": pre_xy[0], "y": pre_xy[1],
                     "z": 0.0, "angle": 0.0}, "添加车辆成功")
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": ["EXT_B"], "attributes": ["edgeId", "laneId", "isTransfer"]})
        try:
            m = json.loads(raw)["EXT_B"]
        except (json.JSONDecodeError, KeyError, TypeError):
            m = {}
        self._assert("20b", "addVehicleXY(后置)",
                     f"XY 反解回 edgeId={edge} laneId={lane} isTransfer=0",
                     raw,
                     m.get("edgeId") == edge and m.get("laneId") == lane and m.get("isTransfer") == 0)

        # 21 moveSingleVehicle：把 EXT_A 搬到 EXT_PRE 处
        self._exact("21", "moveSingleVehicle",
                    {"vehicleId": "EXT_A", "x": pre_xy[0], "y": pre_xy[1], "z": 0.0, "angle": 0.0},
                    "移动车辆成功")

        # 22 moveMultipleVehicles：两车各自搬到一个确定的合法坐标
        self._exact("22", "moveMultipleVehicles",
                    {"vehicleIdList": ["EXT_A", "EXT_B"],
                     "xList": [a_xy[0], pre_xy[0]], "yList": [a_xy[1], pre_xy[1]],
                     "zList": [0.0, 0.0], "angleList": [0.0, 0.0]}, "移动车辆成功")

        # 23 removeVehicle：成功串逐字 + 后置（不在网）
        self._exact("23", "removeVehicle", {"vehicleId": "EXT_B"}, "移除车辆成功")
        still_there = "EXT_B" in self._vehicle_ids()
        self._assert("23b", "removeVehicle(后置)", "EXT_B ∉ getVehicleIdList",
                     f"in_list={still_there}", not still_there)

    # ---------------------------------------------------------------- 5 条负例
    def run_negatives(self, fx: Fixture) -> None:
        """5 条负例：坏车道 / 坏 vehicleId / 空列表（三条命令语义不同）/ 未知 attribute / distance<=0。"""
        self.note("--- 负例 5 条 ---")

        # N1 坏车道（带 edge 编号的那条串：三距离命令）
        self._exact("N1", "getSingleVehicleDistanceToLaneLeft",
                    {"vehicleId": fx.anchor, "laneId": 99},
                    f"获取失败：车辆所在路段{fx.anchor_edge}中不存在车道99")

        # N2 坏 vehicleId
        self._exact("N2", "setSingleVehicleSpeed",
                    {"vehicleId": "NO_SUCH_ID", "speed": 5.0},
                    "设置车辆速度失败：车辆NO_SUCH_ID不在路网中")

        # N3 空列表：三条命令语义不同（speed/accel 算错；maxSpeed 成功；route 亦成功）
        empty: dict[str, Any] = {"vehicleIdList": [], "speedList": [], "accelerationList": [],
                                 "maxSpeedList": [], "routeList": []}
        self._exact("N3a", "setMultipleVehiclesSpeed", empty,
                    "设置车辆速度失败：车辆ID列表和速度列表长度不一致或为空")
        self._exact("N3b", "setMultipleVehiclesAcceleration", empty,
                    "设置车辆加速度失败：车辆ID列表和加速度列表长度不一致或为空")
        self._exact("N3c", "setMultipleVehiclesMaxSpeed", empty, "设置车辆最大速度成功")
        self._exact("N3d", "setMultipleVehiclesRoute", empty, "设置车辆路径成功")

        # N4 未知 attribute（新命令报错，不静默忽略）
        self._exact("N4a", "getMultipleVehiclesInfo",
                    {"vehicleIdList": [fx.v1], "attributes": ["foo"]},
                    "获取车辆信息失败：未知车辆参数请求: foo")
        self._exact("N4b", "getAllVehiclesStatistics", {"attributes": ["foo"]},
                    "获取车辆统计信息失败：未知车辆统计参数请求: foo")

        # N5 distance <= 0（校验先于车辆存在性：故意配一个不存在的 id）
        self._exact("N5", "getSingleVehicleForwardPathPoints",
                    {"vehicleId": "NO_SUCH_ID", "distance": 0.0}, "获取失败：前瞻距离必须大于0")

    # ---------------------------------------------------------------- signal 节（T-211）
    def run_signals(self) -> None:
        """7 条信号命令：先写后读、语义相等 + 逐字串，再跑 17 条负例与一条 D3 续活断言。

        顺序是**契约的一部分**，不是随意排列：

        1. 先把基准钉住（两个交叉口各 `setCurrentPhaseId(id, 1)`）⇒ 周期时钟 `nowCycleTime = 0`，
           `isCyclePoint` 因此**确定性**为 0（否则读到「恰好是环点」那一秒会得到 1）；
        2. 写入成功串逐字 ⇒ 读面立刻/延迟一拍的**差异**都要验：
           `setCurrentPhaseId` **立刻**反映 `currentPhaseId`（不需 step），
           `setPhaseState` **要等 1 tick**（原版不调 `connectionSignalChange`，票面高不确定点 #1）；
        3. 负例全表发完后补一条 `getSimulationTime` —— 证明没有任何一条失败命令弄断会话（D3）。

        每步都**读回实证**而不是只看成功串：串相同但状态没改，实现同样有 bug。
        """
        self.note("--- signal 节：7 条信号命令（T-211）---")
        self._signal_baseline()
        self._signal_id_list()
        self._signal_reads()
        self._signal_writes()
        self._signal_multi_partial()
        self._signal_last_flags()
        self.run_signal_negatives()
        self._signal_connection_alive()

    def _signal_baseline(self) -> None:
        """把**两个**交叉口都钉到相位 1（周期时钟归 0），使 `isCyclePoint` 的期望值确定。

        `setCurrentPhaseId` 的副作用是 `nowCycleTime = phaseTime[pid] − duration[pid]`
        （相位起点，`CONSENSUS.md` §3.2 第 5 行），本路网 `phaseTime{1:20, 2:40}`、
        每相位 `duration=20` ⇒ 相位 1 起点为 **0**，于是
        `isCyclePoint = (nowCycleTime == cycleTime ? 1 : 0)` 必然为 **0**。

        **两个交叉口都要钉**：车辆节推了数百步，交叉口 2 的周期时钟是任意值；若只钉 1 号，
        `getAllTrafficLightsInfo` 里 2 号的 `isCyclePoint` 就取决于「跑的时候恰好是不是环点那一秒」
        —— 那是**运气**，不是断言（`CONSENSUS.md` §4.4 的合成采样结论正是这种巧合）。
        """
        for light_id in SIGNAL_LIGHT_NUMS:
            self.fixture(f"F4.{light_id}", "setCurrentPhaseId",
                         {"trafficLightId": light_id, "phaseId": SIGNAL_ANCHOR_PHASE},
                         "设置信号灯相位成功")

    def _signal_id_list(self) -> None:
        """`getTrafficLightIdList`：比**集合** `{1, 2}`（顺序不可依赖）+ 形态仍是 Java List 文本。

        顺序来源是原版 `HashMap.keySet()`，比字节会把「不该锁的性质」冻进断言
        （票面高不确定点 #2）。同时仍断言 `^\\[.*\\]$` 且不含引号 —— 训练端用
        `strip("[]").split(",")` 解析，带引号即脏（`CONSENSUS.md` §3.0）。
        """
        resp = self._send("getTrafficLightIdList")
        expected = f'Java List 文本 ^\\[.*\\]$ 且不含引号，parse 后集合 == {set(SIGNAL_LIGHT_NUMS)}'
        parsed = _parse_java_int_list(resp)
        ok, why = False, ""
        if parsed is None:
            why = "形态不符（不是方括号包裹、无引号的整数列表）"
        elif set(parsed) != set(SIGNAL_LIGHT_NUMS):
            why = f"集合不符：{sorted(set(parsed))} != {sorted(SIGNAL_LIGHT_NUMS)}"
        elif len(parsed) != len(set(parsed)):
            why = f"出现重复元素：{parsed}"
        else:
            ok = True
        self._assert("S1", "getTrafficLightIdList",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    def _signal_reads(self) -> None:
        """4 条读取（含 id 列表已在上一步）：JSON **键集合 + 值**，不比键序、不比字节。"""
        self._check_signal_single("S2", "getSingleTrafficLightInfo",
                                  ["currentPhaseId", "isCyclePoint", "phases"], SIGNAL_LIGHT_ID)
        self._check_signal_multiple("S3", [1, 2], ["currentPhaseId", "phases"])
        self._check_signal_all("S4", ["currentPhaseId", "isCyclePoint", "phases"])

    def _signal_writes(self) -> None:
        """3 条写入：成功串**逐字**相等，且每条都用读回实证状态真的变了。

        两条写入的时序差异**必须都验到**（票面对照要求）：
        `setCurrentPhaseId` **立刻**改 `currentPhaseId`（不 step 就读到新值）；
        `setPhaseState` 只改相位表、车辆看到的灯要**等 1 tick**，故「立刻读相位表」与
        「等 1 tick 后再读」两步都断言（票面高不确定点 #1）。
        `setPhaseDuration` 与 `setPhaseState` 同侧（原版都不刷新灯色）。
        """
        # ---- setCurrentPhaseId：立刻生效（不 step）----
        self._exact("S5", "setCurrentPhaseId",
                    {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": 2}, "设置信号灯相位成功")
        resp = self._send("getSingleTrafficLightInfo",
                          {"trafficLightId": SIGNAL_LIGHT_ID, "attributes": ["currentPhaseId"]})
        found, got = _at(_json_or_none(resp), "currentPhaseId")
        self._assert("S6", "getSingleTrafficLightInfo(立刻)",
                     "currentPhaseId == 2（setCurrentPhaseId **立刻**生效，**未 step**）",
                     resp, found and got == 2)

        # 复位回相位 1：后续 phaseState 断言要打在相位 1 上
        self.fixture("F5", "setCurrentPhaseId",
                     {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE},
                     "设置信号灯相位成功")

        # ---- setPhaseState：相位表立刻改，车辆侧灯色要等 1 tick ----
        state_path = f"phases.{SIGNAL_ANCHOR_PHASE}.phaseState"
        self._exact("S7", "setPhaseState",
                    {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE,
                     "state": "RRR"}, "设置信号灯相位状态成功")
        resp = self._send("getSingleTrafficLightInfo",
                          {"trafficLightId": SIGNAL_LIGHT_ID, "attributes": ["phases"]})
        found, got = _at(_json_or_none(resp), state_path)
        self._assert("S8", "getSingleTrafficLightInfo(写入后)",
                     "phases.1.phaseState == 'RRR'（写入立刻反映在相位表读面）",
                     resp, found and got == "RRR")

        # 等 1 tick（dt=0.1 ⇒ 10 步），再读：读面必须仍稳定（tick 只刷新车辆侧灯色映射）
        self._signal_wait_one_tick("S9", state_path, "RRR")

        # ---- setPhaseDuration ----
        self._exact("S10", "setPhaseDuration",
                    {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE,
                     "duration": 30}, "设置信号灯相位持续时间成功")
        resp = self._send("getSingleTrafficLightInfo",
                          {"trafficLightId": SIGNAL_LIGHT_ID, "attributes": ["phases"]})
        found, got = _at(_json_or_none(resp), f"phases.{SIGNAL_ANCHOR_PHASE}.phaseDuration")
        self._assert("S11", "getSingleTrafficLightInfo(改时长后)",
                     "phases.1.phaseDuration == 30（逐值实证；不是只看成功串）",
                     resp, found and got == 30)

        # 收尾把时长与灯串都还原成路网构型（20 / GGG），不影响后续信号的读面
        self.fixture("F6", "setPhaseDuration",
                     {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE,
                      "duration": 20}, "设置信号灯相位持续时间成功")
        self.fixture("F7", "setPhaseState",
                     {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE,
                      "state": "GGG"}, "设置信号灯相位状态成功")

    def _signal_wait_one_tick(self, seq: str, path: str, want: str) -> None:
        """**等 1 tick**（`dt=0.1` ⇒ 10 步）后再读 `path`，并断言时间真的前进 1 s。

        「等 1 tick」是 `setPhaseState` 的语义要件：原版不调 `connectionSignalChange`，
        车辆看到的灯要到下一次 `phaseChange()` 才换（`CONSENSUS.md` §3.2 第 6 行）。
        本断言锁两件事：① 仿真时间确实前进 ≥1.0 s（这一步真的等到了 tick，不是空转）；
        ② tick 之后再读，相位表读面仍 == `want`（tick 只刷新车辆侧灯映射，不改相位表）。

        **口径边界（不冒充事实）**：灯色真正切换的可观测面在**车辆轨迹**（是否停线），
        协议层看不到；那部分由 `src/signal.rs` 的门控单测（T-209/T-210）与
        `set_phase_state_takes_effect_on_next_tick`（T-207）覆盖，本工具不越界断言。
        """
        before = self._send("getSimulationTime")
        for _ in range(10):
            self._send("simulationStep")
        after = self._send("getSimulationTime")
        resp = self._send("getSingleTrafficLightInfo",
                          {"trafficLightId": SIGNAL_LIGHT_ID, "attributes": ["phases"]})
        found, got = _at(_json_or_none(resp), path)
        expected = (f"推 10 步（dt=0.1 = 1 tick）⇒ t 前进 ≥1.0 且为 Float 文本；"
                    f"等 1 tick 后 {path} 仍 == {want!r}")
        ok, why = False, ""
        try:
            t0, t1 = float(before), float(after)
        except ValueError:
            why = f"时间不是 Float 文本：before={before!r} after={after!r}"
        else:
            if t1 - t0 < 1.0 - 1e-6:
                why = f"时间未前进 1 tick：{t0} → {t1}"
            elif not found:
                why = f"读面缺 {path}：{_clip(resp)}"
            elif got != want:
                why = f"{path} 等 1 tick 后变成 {got!r}（应仍为 {want!r}）"
            else:
                ok = True
        self._assert(seq, "simulationStep×10 + getSingleTrafficLightInfo",
                     expected if ok else f"{expected}；原因={why}", f"{before} → {after}", ok)

    def _signal_multi_partial(self) -> None:
        """**部分成功语义**（验收 5）：请求 `[1, 99]` ⇒ 键集合 == `{"1"}`，且**不是**错误串。

        原版对不存在的 id 只打 stdout、静默跳过（`CONSENSUS.md` §3.1 第 3 行）。
        这里同时反向断言「响应里不含 `不存在`」—— 防止把部分成功误判成整条失败。
        """
        resp = self._send("getMultipleTrafficLightsInfo",
                          {"trafficLightIdList": [SIGNAL_LIGHT_ID, 99],
                           "attributes": ["currentPhaseId"]})
        expected = 'JSON {"1": {...}}（99 静默跳过；不是错误串，不含「不存在」）'
        parsed = _json_or_none(resp)
        ok, why = False, ""
        if parsed is None:
            why = f"非 JSON（可能是错误串）：{_clip(resp)}"
        elif not isinstance(parsed, dict):
            why = f"不是对象：{type(parsed).__name__}"
        elif set(parsed) != {str(SIGNAL_LIGHT_ID)}:
            why = f"键集合不符：{sorted(parsed)} != ['{SIGNAL_LIGHT_ID}']"
        elif "不存在" in resp or "失败" in resp:
            why = "响应里出现错误串特征（部分成功被误判成整条失败）"
        elif _validate_signal_attrs(parsed[str(SIGNAL_LIGHT_ID)], ["currentPhaseId"]):
            why = str(_validate_signal_attrs(parsed[str(SIGNAL_LIGHT_ID)], ["currentPhaseId"]))
        else:
            ok = True
        self._assert("S12", "getMultipleTrafficLightsInfo([1, 99])",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    def _signal_last_flags(self) -> None:
        """验收 2/3 的收尾守卫：3 条成功串一次性再核一遍 `isCyclePoint` 与灯串都回构型。

        这一条是**反案例守卫**：若前面某步把状态改歪且没还原，本条的 `GGG` / `isCyclePoint=0`
        就会红 —— 让「写入只动相位表、且我们确实还原了」这件事可观测。
        """
        self.fixture("F8", "setCurrentPhaseId",
                     {"trafficLightId": SIGNAL_LIGHT_ID, "phaseId": SIGNAL_ANCHOR_PHASE},
                     "设置信号灯相位成功")
        self._check_signal_single("S13", "getSingleTrafficLightInfo",
                                  ["currentPhaseId", "isCyclePoint", "phases"], SIGNAL_LIGHT_ID,
                                  expect_state="GGG", expect_cycle=0)

    def _check_signal_single(self, seq: str, func: str, attrs: list[str], light_id: int,
                             expect_state: str | None = None,
                             expect_cycle: int | None = None) -> None:
        """`getSingleTrafficLightInfo`：键集 == 请求的 `attrs`、`phases` 5 键齐全、值类型正确。

        期望**值**分两层：结构性（键集/类型/5 键）来自 `CONSENSUS.md` §3.1；具体数值
        （`currentPhaseId` / `isCyclePoint` / 灯串 / 时长）来自 `probe-signals.json` 的实测
        字面量——按点路径逐项比对，不重算实现表达式。
        """
        resp = self._send(func, {"trafficLightId": light_id, "attributes": attrs})
        expected = (f'JSON 键集 == {sorted(attrs)}；phases 恰 {len(SIGNAL_PHASE_KEYS)} 键；'
                    f'整数值不得出现 .0')
        parsed = _json_or_none(resp)
        why = _validate_signal_attrs(parsed, attrs)
        if why is None:
            # 具体值：`currentPhaseId` = 当前生效相位（本步固定为 1），
            # `isCyclePoint` 在该相位下恒 0（周期时钟被 `setCurrentPhaseId` 钉在 0）。
            want: dict[str, Any] = {"currentPhaseId": 1}
            if "isCyclePoint" in attrs:
                want["isCyclePoint"] = expect_cycle if expect_cycle is not None else 0
            if "phases" in attrs:
                p = str(SIGNAL_ANCHOR_PHASE)
                want[f"phases.{p}.phaseNo"] = SIGNAL_ANCHOR_PHASE
                want[f"phases.{p}.nextPhaseNo"] = 2
                want[f"phases.{p}.phaseName"] = "东西"
                want[f"phases.{p}.phaseDuration"] = 20
                if expect_state is not None:
                    want[f"phases.{p}.phaseState"] = expect_state
            why = _validate_signal_values(parsed, want)
        self._assert(seq, func, expected if why is None else f"{expected}；原因={why}", resp, why is None)

    def _check_signal_multiple(self, seq: str, ids: list[int], attrs: list[str]) -> None:
        """`getMultipleTrafficLightsInfo`：顶层键集 == 请求的 id（字符串化）、每值只含请求的 `attrs`。"""
        resp = self._send("getMultipleTrafficLightsInfo",
                          {"trafficLightIdList": ids, "attributes": attrs})
        expected = (f'JSON 键集 == {sorted(str(i) for i in ids)}；每值键集 == {sorted(attrs)}；'
                    f'phases 恰 {len(SIGNAL_PHASE_KEYS)} 键')
        parsed = _json_or_none(resp)
        why = _validate_signal_map(parsed, frozenset(str(i) for i in ids), attrs)
        if why is None:
            want: dict[str, Any] = {}
            for i in ids:
                want[f'{i}.currentPhaseId'] = 1
                want[f'{i}.phases.1.phaseDuration'] = 20
                want[f'{i}.phases.2.nextPhaseNo'] = 1
            why = _validate_signal_values(parsed, want)
        self._assert(seq, "getMultipleTrafficLightsInfo",
                     expected if why is None else f"{expected}；原因={why}", resp, why is None)

    def _check_signal_all(self, seq: str, attrs: list[str]) -> None:
        """`getAllTrafficLightsInfo`：键集 == 全部交叉口 `{1, 2}`、每值 3 键齐全且值正确。"""
        resp = self._send("getAllTrafficLightsInfo", {"attributes": attrs})
        expected = (f'JSON 键集 == {sorted(SIGNAL_LIGHT_IDS)}；每值键集 == {sorted(attrs)}；'
                    f'phases 恰 {len(SIGNAL_PHASE_KEYS)} 键')
        parsed = _json_or_none(resp)
        why = _validate_signal_map(parsed, SIGNAL_LIGHT_IDS, attrs)
        if why is None:
            want: dict[str, Any] = {}
            for i in sorted(SIGNAL_LIGHT_IDS):
                want[f'{i}.currentPhaseId'] = 1
                want[f'{i}.isCyclePoint'] = 0
                want[f'{i}.phases.1.phaseState'] = "GGG"
            why = _validate_signal_values(parsed, want)
        self._assert(seq, "getAllTrafficLightsInfo",
                     expected if why is None else f"{expected}；原因={why}", resp, why is None)

    def run_signal_negatives(self) -> None:
        """17 条信号族负例：前缀 + 冒号**逐字**（含原版自身的冒号不对称），末条锁定 D3 续活。

        期望串全部来自 `probe-signals.json` 的实测响应字面量（`err.*` / `set.*` 条目），
        不是「拿实现重算一遍」；`err_*` 命名按票面要求可 grep 到。

        **冒号不对称是本组最易写错的一处**（原版缺陷，`CONSENSUS.md` §3.2）：
        `setCurrentPhaseId` 无冒号 / `setPhaseState` 与 `setPhaseDuration` 有冒号。
        """
        self.note("--- signal 负例 17 条（前缀 + 冒号逐字）---")
        attrs = ["currentPhaseId", "isCyclePoint", "phases"]
        lid = SIGNAL_LIGHT_ID

        self._exact("err_single_99", "getSingleTrafficLightInfo",
                    {"trafficLightId": 99, "attributes": attrs}, "获取信号灯信息失败：交叉口99不存在")
        self._exact("err_attrs_not_list", "getSingleTrafficLightInfo",
                    {"trafficLightId": lid, "attributes": "x"},
                    "获取信号灯信息失败：attributes不是列表类型")
        self._exact("err_attrs_non_string", "getSingleTrafficLightInfo",
                    {"trafficLightId": lid, "attributes": [1]},
                    "获取信号灯信息失败：attributes中包含非字符串类型")
        self._exact("err_attrs_unknown", "getSingleTrafficLightInfo",
                    {"trafficLightId": lid, "attributes": ["foo"]},
                    "获取信号灯信息失败：未知交叉口交通信号灯参数请求: foo")
        self._exact("err_idlist_not_list", "getMultipleTrafficLightsInfo",
                    {"trafficLightIdList": "x", "attributes": attrs},
                    "获取信号灯信息失败：trafficLightIdList不是列表类型")
        self._exact("err_idlist_non_number", "getMultipleTrafficLightsInfo",
                    {"trafficLightIdList": ["a"], "attributes": attrs},
                    "获取信号灯信息失败：trafficLightIdList中包含非数字类型")
        self._exact("err_setid_tl99_no_colon", "setCurrentPhaseId",
                    {"trafficLightId": 99, "phaseId": 1},
                    "设置信号灯相位失败：交叉口99不存在")
        self._exact("err_setstate_tl99_colon", "setPhaseState",
                    {"trafficLightId": 99, "phaseId": 1, "state": "GGG"},
                    "设置信号灯相位状态失败：交叉口:99不存在")
        self._exact("err_setstate_len", "setPhaseState",
                    {"trafficLightId": lid, "phaseId": SIGNAL_ANCHOR_PHASE, "state": "RR"},
                    "设置信号灯相位状态失败：相位状态长度不匹配")
        self._exact("err_setstate_char", "setPhaseState",
                    {"trafficLightId": lid, "phaseId": SIGNAL_ANCHOR_PHASE, "state": "XXX"},
                    "设置信号灯相位状态失败：相位状态包含G、R、Y以外的字符")
        self._exact("err_dur_zero", "setPhaseDuration",
                    {"trafficLightId": lid, "phaseId": SIGNAL_ANCHOR_PHASE, "duration": 0},
                    "设置信号灯相位持续时间失败：相位时间duration应该为正值")
        self._exact("err_dur_tl99_colon", "setPhaseDuration",
                    {"trafficLightId": 99, "phaseId": 1, "duration": 30},
                    "设置信号灯相位持续时间失败：交叉口:99不存在")

        # 共识 §6 G4 明列的「坏 phaseId(99)」一类：三条写入各自的「相位不存在」串。
        # 三条都**无冒号**（原版只在「交叉口」那处不对称，相位这处一致）。
        self._exact("err_setid_phase99", "setCurrentPhaseId",
                    {"trafficLightId": lid, "phaseId": 99},
                    "设置信号灯相位失败：相位99不存在")
        self._exact("err_setstate_phase99", "setPhaseState",
                    {"trafficLightId": lid, "phaseId": 99, "state": "GGG"},
                    "设置信号灯相位状态失败：相位99不存在")
        self._exact("err_dur_phase99", "setPhaseDuration",
                    {"trafficLightId": lid, "phaseId": 99, "duration": 30},
                    "设置信号灯相位持续时间失败：相位99不存在")

        # `getAllTrafficLightsInfo` 的 `attributes` **缺失即报错**（与车辆族「缺失视为全量」相反）。
        # 期望串取自 `probe-signals.json` 的 `err.all_noattrs`。
        self._exact("err_all_no_attrs", "getAllTrafficLightsInfo", {},
                    "获取信号灯信息失败：attributes不是列表类型")

        # 冒号不对称的**结构**断言：两条串必须不同，且「无冒号」那条确实不含 `交叉口:`。
        # 只比两条字面量还不够 —— 若实现把两条都写成同一格式化函数，上面的 _exact 会红，
        # 但若有人把两条**期望值**都改错成一样的，这两条仍能拦住。
        no_colon = "设置信号灯相位失败：交叉口99不存在"
        with_colon = "设置信号灯相位状态失败：交叉口:99不存在"
        self._assert("err_colon_asymmetry", "setCurrentPhaseId vs setPhaseState",
                     "两条「交叉口不存在」串必须不同：无冒号那条不含 `交叉口:`，有冒号那条含",
                     f"no_colon={no_colon!r} with_colon={with_colon!r}",
                     no_colon != with_colon and "交叉口:" not in no_colon
                     and "交叉口:" in with_colon)

    def _signal_connection_alive(self) -> None:
        """D3：负例全表发完后，`getSimulationTime` 仍返回**可解析的 Float 文本**。

        这是票面独有的一条断言（验收 6）：原版对缺必填键会直接关 socket（`AGENTS.md` §6 坑），
        本实现按 D3 刻意偏离成「回错误串、连接不断」。本断言把「没断」变成可观测事实 ——
        若任何一条负例把会话弄断，`_send` 会抛 `ConnectionError`（归退出码 2），
        而本断言则会在「回的不是 Float 文本」时红。
        """
        resp = self._send("getSimulationTime")
        expected = "可解析 Float 文本（≥0）：17 条负例之后会话仍活（D3）"
        ok, why = False, ""
        try:
            value = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if value < 0.0:
                why = f"时间为负：{value}"
            else:
                ok = True
        self._assert("err_conn_alive", "getSimulationTime",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    def run_post_signal_vehicle_probe(self) -> None:
        """signal 节之后的**隔离性守卫**：既有车辆命令未被新节破坏（Falsify ⑤）。

        只验一条：`getAllVehiclesInfo` 仍返回非空 JSON 对象（signal 节推了 10 步，
        车辆仍在网，且协议分发没被信号族抢走 —— `src/signal_api::dispatch` 只认领 7 条）。
        刻意不重跑 23 条全表：那是 `run_commands` 的职责，重复断言只会让失败定位变模糊。
        """
        resp = self._send("getAllVehiclesInfo", {"attributes": ["speed"]})
        parsed = _json_or_none(resp)
        expected = "JSON 非空对象（既有车辆命令未被 signal 节影响）"
        ok = isinstance(parsed, dict) and len(parsed) > 0
        self._assert("S14", "getAllVehiclesInfo(隔离性)", expected, resp, ok)

    # ============================================================ road 节（T-307）
    def run_roads(self) -> None:
        """road 节：M3 路段/车道族 **10 条命令**（4 路段读 + 3 车道读 + 3 车道写）。

        顺序是契约的一部分，与 signal 节同构：

        1. **前置锚点**：先把车道 3/1 钉回路网构型（限速 30 / 开 / 无禁行），
           否则写节的前后值取决于前一个跑过什么；
        2. **4 条路段读 + 3 条车道读**：响应形态按 spec §5.1 四类分别断言；
        3. **3 条车道写**：每条都是「写 → 回读 → 复原 → 回读」4 步，每步一条断言
           —— 只对成功串不算验证（串相同但状态没变同样是 bug）；
        4. **16 条负例**：每条命令 ≥1 条，错误串**逐字**相等（含全角冒号、
           `路段[99]不存在` 的 Java `ArrayList.toString()` 形态）；
        5. **D3 续活**：负例全表之后 `getSimulationTime` 仍可解析（本实现契约：
           缺必填键回错误串、不断连接 —— 原版在同类输入上直接关 socket）。

        **期望值来源**（全部独立于本实现）：静态量（`name` / `laneNumber` / `laneLength` /
        `isOpen` / `speedLimit` / `vehicleTypeRestriction` 与全部错误串）逐字取自
        `tools/golden/m3_roads.json`（T-301 用**原版 jar** 实测采的逐字响应）。
        车流派生的动态量（`vehicleNumber` / `vehicleAverageSpeed` / 时间序列）**不进**
        本节断言 —— 那是 `tools/m3_parity_diff.py` 的 `参考` 桶职责，此处不重复。

        **逐字口径的实现细节**：文本型响应（id 列表 / 成功串 / 错误串）走 [`Smoke._exact`]，
        两端**逐字相等**；JSON 型响应里「一个属性」的那几种也走 `_exact`（响应只有一个键，
        键序无歧义）；只有 `getMultipleEdgesInfo` / `getAllEdgesInfo` / `getAllLanesInfo`
        这种**多对象**响应走 [`Smoke._json_exact`]——它要求解析后**严格相等**
        （键集合 + 值 + 类型，`1` 与 `1.0`、`1` 与 `true` 都判不等），只放宽「对象键序」这一项，
        因为键序是原版 `HashMap` / serde `BTreeMap` 的实现细节，spec §5.1 未把它纳入契约
        （冻死键序会让一个无害改动变红，那才是坏测试）。
        """
        self.note("--- road 节：10 条路段/车道命令（T-307）---")
        self._road_baseline()
        self._road_reads()
        self._lane_reads()
        self._lane_writes()
        self.run_road_negatives()
        self._road_connection_alive()

    def _road_baseline(self) -> None:
        """把车道 3/1 钉回路网构型（写节的「复原」值有确定期望）。

        3/1 是 `m3_roads.json` 三条写入命令统一锚定的车道；三属性默认值取自该语料
        （`laneLength=112.34` 所在路段、`speedLimit=30.0`、`isOpen=1`、禁行表 `[]`）。
        """
        self.fixture("F9", "setLaneSpeedLimit",
                     {"edgeId": 3, "laneId": 1, "speedLimit": 30.0}, "设置车道限速成功")
        self.fixture("F10", "setLaneOpen",
                     {"edgeId": 3, "laneId": 1, "isOpen": 1}, "设置车道开闭状态成功")
        self.fixture("F11", "setLaneVehicleTypeRestriction",
                     {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": []},
                     "设置车道限行类型成功")

    def _road_reads(self) -> None:
        """4 条路段读命令（`m3_roads.json` 的 `commands` 段逐字取值）。

        | 命令 | 断言 |
        |---|---|
        | `getEdgeIdList` | Java List 文本逐字 `[1, 2, 3, 4, 5]` |
        | `getSingleEdgeInfo` | 单层 JSON，逐属性单发 ⇒ 每个响应只有一个键，逐字可比 |
        | `getMultipleEdgesInfo` | 多对象 JSON，严格相等（键序以外全等） |
        | `getAllEdgesInfo` | 同上，5 个路段全覆盖 |

        单属性单发（而不是一次请求 9 个属性）是刻意的：9 属性响应里的 4 个时间序列
        是**车流函数**（每桶一项、值随轨迹变），逐字比必然红 —— 那是动态量，不是契约漂移。
        """
        self._exact("R1", "getEdgeIdList", {}, "[1, 2, 3, 4, 5]")

        # 单层：`{attr: value}` 每次只有一个键 ⇒ 可以逐字比
        self._exact("R2", "getSingleEdgeInfo", {"edgeId": 1, "attributes": ["name"]},
                    '{"name":""}')
        self._exact("R3", "getSingleEdgeInfo", {"edgeId": 1, "attributes": ["laneNumber"]},
                    '{"laneNumber":2}')

        # 多对象：严格相等（键序无关）
        self._json_exact("R4", "getMultipleEdgesInfo",
                         {"edgeIdList": [1, 2], "attributes": ["laneNumber"]},
                         {"1": {"laneNumber": 2}, "2": {"laneNumber": 3}},
                         '{"1":{"laneNumber":2},"2":{"laneNumber":3}}')
        self._json_exact("R5", "getAllEdgesInfo", {"attributes": ["laneNumber"]},
                         {"1": {"laneNumber": 2}, "2": {"laneNumber": 3},
                          "3": {"laneNumber": 3}, "4": {"laneNumber": 2},
                          "5": {"laneNumber": 1}},
                         '{"1":{"laneNumber":2},"2":{"laneNumber":3},"3":{"laneNumber":3},'
                         '"4":{"laneNumber":2},"5":{"laneNumber":1}}')
        self._json_exact("R6", "getAllEdgesInfo", {"attributes": ["name"]},
                         {e: {"name": ""} for e in ("1", "2", "3", "4", "5")},
                         "5 个路段全部 \"\"（XML `<route name=\"\">`）")

    def _lane_reads(self) -> None:
        """3 条车道读命令（`m3_roads.json` 的 `commands` 段逐字取值）。

        `getAllLanesInfo` 的 `laneLength` 是本节唯一逐**值**断言全表的地方（11 条车道）：
        它来自 `roundDouble(几何折线长, 4)`，与车流无关，逐字可比（AC4 的冒烟侧镜像）。
        """
        self._exact("R7", "getLaneIdList", {"edgeId": 1}, "[1, 2]")

        # 单层车道 JSON：逐属性单发
        self._exact("R8", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 1, "attributes": ["laneLength"]},
                    '{"laneLength":209.2325}')
        self._exact("R9", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 1, "attributes": ["isOpen"]}, '{"isOpen":1}')
        self._exact("R10", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 1, "attributes": ["speedLimit"]},
                    '{"speedLimit":30.0}')
        self._exact("R11", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 1, "attributes": ["vehicleTypeRestriction"]},
                    '{"vehicleTypeRestriction":[]}')

        # 全表 `laneLength`（11 条车道，取自 `m3_roads.json` 的 getAllLanesInfo 原始串）
        self._json_exact("R12", "getAllLanesInfo", {"attributes": ["laneLength"]},
                         {"1": {"1": {"laneLength": 209.2325}, "2": {"laneLength": 209.2325}},
                          "2": {"1": {"laneLength": 112.54}, "2": {"laneLength": 112.54},
                                "3": {"laneLength": 112.54}},
                          "3": {"1": {"laneLength": 112.34}, "2": {"laneLength": 112.34},
                                "3": {"laneLength": 112.34}},
                          "4": {"1": {"laneLength": 300.0}, "2": {"laneLength": 300.0}},
                          "5": {"1": {"laneLength": 150.0036}}},
                         "11 条车道 laneLength 全表（几何折线长，roundDouble 4 位）")

    def _lane_writes(self) -> None:
        """3 条车道写入：每条「写 → 回读 → 复原 → 回读」4 步，每步一条断言。

        锚定车道 3/1（与 `m3_roads.json` 的三条写入请求同一目标）。「回读」用
        `getSingleLaneInfo` 单属性请求 —— 响应只有一个键，回读值可**逐字**比对，
        而不是靠「包含」判断有没有变（AC5 的冒烟侧镜像）。
        """
        lane = {"edgeId": 3, "laneId": 1}

        # ---- setLaneSpeedLimit ----
        self._exact("W1", "setLaneSpeedLimit", {**lane, "speedLimit": 22.5}, "设置车道限速成功")
        self._exact("W2", "getSingleLaneInfo", {**lane, "attributes": ["speedLimit"]},
                    '{"speedLimit":22.5}')
        self._exact("W3", "setLaneSpeedLimit", {**lane, "speedLimit": 30.0}, "设置车道限速成功")
        self._exact("W4", "getSingleLaneInfo", {**lane, "attributes": ["speedLimit"]},
                    '{"speedLimit":30.0}')

        # ---- setLaneOpen：Integer 1/0（不是 bool —— 见 AC6 的灵敏度判据） ----
        self._exact("W5", "setLaneOpen", {**lane, "isOpen": 0}, "设置车道开闭状态成功")
        self._exact("W6", "getSingleLaneInfo", {**lane, "attributes": ["isOpen"]},
                    '{"isOpen":0}')
        self._exact("W7", "setLaneOpen", {**lane, "isOpen": 1}, "设置车道开闭状态成功")
        self._exact("W8", "getSingleLaneInfo", {**lane, "attributes": ["isOpen"]},
                    '{"isOpen":1}')

        # ---- setLaneVehicleTypeRestriction：元素被提升为 Double（O1 实测） ----
        self._exact("W9", "setLaneVehicleTypeRestriction",
                    {**lane, "vehicleTypeRestriction": [1, 2]}, "设置车道限行类型成功")
        self._exact("W10", "getSingleLaneInfo",
                    {**lane, "attributes": ["vehicleTypeRestriction"]},
                    '{"vehicleTypeRestriction":[1.0,2.0]}')
        self._exact("W11", "setLaneVehicleTypeRestriction",
                    {**lane, "vehicleTypeRestriction": []}, "设置车道限行类型成功")
        self._exact("W12", "getSingleLaneInfo",
                    {**lane, "attributes": ["vehicleTypeRestriction"]},
                    '{"vehicleTypeRestriction":[]}')

    def run_road_negatives(self) -> None:
        """16 条路段/车道族负例：错误串**逐字**相等（含全角冒号与 Java 列表形态）。

        期望串逐字来自 `tools/golden/m3_roads.json` 的 `negatives` + `extra_probes`
        （原版实测）。三条原版会**关连接**的负例（缺必填键）不在本表：它们没有可抄的串，
        由 [`Smoke._road_missing_key_paths`] 单独按本实现的 D3 契约断言。
        """
        self.note("--- road 负例：16 条（错误串逐字）---")

        # getSingleEdgeInfo（3 条）
        self._exact("err_edge_no_attrs", "getSingleEdgeInfo", {"edgeId": 1},
                    "获取路段信息失败：attributes不是列表类型")
        self._exact("err_edge_99", "getSingleEdgeInfo", {"edgeId": 99, "attributes": []},
                    "获取路段信息失败：路段99不存在")
        self._exact("err_edge_unknown_attr", "getSingleEdgeInfo",
                    {"edgeId": 1, "attributes": ["bogus"]},
                    "获取路段信息失败：未知路段参数请求: bogus")

        # getMultipleEdgesInfo（3 条）
        self._exact("err_multi_99", "getMultipleEdgesInfo",
                    {"edgeIdList": [1, 99], "attributes": []},
                    "获取路段信息失败：路段[99]不存在")
        self._exact("err_multi_not_list", "getMultipleEdgesInfo",
                    {"edgeIdList": "1,2", "attributes": []},
                    "获取路段信息失败：edgeIdList不是列表类型")
        self._exact("err_multi_both_missing", "getMultipleEdgesInfo", {"edgeIdList": [1, 99]},
                    "获取路段信息失败：attributes不是列表类型")

        # getAllEdgesInfo（1 条；`attributes` 缺失即报错，spec §5.2）
        self._exact("err_all_edges_no_attrs", "getAllEdgesInfo", {},
                    "获取路段信息失败：attributes不是列表类型")

        # getLaneIdList（1 条；**前缀是「获取车道列表」**，与 getSingleLaneInfo 的「获取车道信息」不同）
        self._exact("err_lane_id_list_99", "getLaneIdList", {"edgeId": 99},
                    "获取车道列表失败：路段99不存在")

        # getSingleLaneInfo（3 条）
        self._exact("err_lane_99", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 99, "attributes": []},
                    "获取车道信息失败：车道99不存在")
        self._exact("err_lane_no_attrs", "getSingleLaneInfo", {"edgeId": 1, "laneId": 1},
                    "获取车道信息失败：attributes不是列表类型")
        self._exact("err_lane_attr_non_string", "getSingleLaneInfo",
                    {"edgeId": 1, "laneId": 1, "attributes": [123]},
                    "获取车道信息失败：attributes中包含非字符串类型")

        # getAllLanesInfo（1 条）
        self._exact("err_all_lanes_no_attrs", "getAllLanesInfo", {},
                    "获取车道信息失败：attributes不是列表类型")

        # 3 条写入的失败前缀（各 1 条）
        self._exact("err_set_speed_99", "setLaneSpeedLimit",
                    {"edgeId": 99, "laneId": 1, "speedLimit": 22.5},
                    "设置车道限速失败：路段99不存在")
        self._exact("err_set_open_lane_99", "setLaneOpen",
                    {"edgeId": 3, "laneId": 99, "isOpen": 0},
                    "设置车道开闭状态失败：车道99不存在")
        self._exact("err_set_restriction_not_list", "setLaneVehicleTypeRestriction",
                    {"edgeId": 3, "laneId": 1, "vehicleTypeRestriction": "1,2"},
                    "设置车道限行类型失败：vehicleTypeRestriction不是列表类型")
        # 第 16 条：三条写入里只有限速那条能打到 `路段` 这一层（另两条先校验车道），
        # 故补一条「开闭写入的 路段不存在」把该前缀也钉住（前缀与成功串不对称是原版特征）。
        self._exact("err_set_open_edge_99", "setLaneOpen",
                    {"edgeId": 99, "laneId": 1, "isOpen": 0},
                    "设置车道开闭状态失败：路段99不存在")

        # `getEdgeIdList` **没有错误路径**（源码 `EdgeValueRetrieval.getEdgeIdList` 不读参数，
        # 直接回全网段 id；T-301 也从未采到它的负例）。此处用一条**正向**断言把这件事钉住：
        # 传任意参数仍回全集且形态不变 —— 于是「它没有负例」是被验证的契约，而不是覆盖缺口。
        self._exact("err_edge_id_list_ignores_params", "getEdgeIdList", {"bogus": "x"},
                    "[1, 2, 3, 4, 5]")

        self._road_missing_key_paths()

    def _road_missing_key_paths(self) -> None:
        """3 条「缺必填键」输入：本实现回错误串且**不断连接**（M2 裁决 D3 的 M3 延伸）。

        原版在同样输入上 NPE 并关闭 socket（T-301 实测 3 条负例 `socket_closed=true`、
        `raw=null`）⇒ **无黄金串可抄**，故这里断的是**本实现自己的契约**（不是原版事实）：

        - 路段族缺 `edgeId` ⇒ `请求失败：edgeId不是数字类型`（`src/road_api.rs` 的解析层）；
        - 车道族缺 `edgeId` ⇒ `获取车道信息失败：edgeId不是数字类型`（沿用该族前缀）；
        - 写入族缺 `edgeId` ⇒ `设置车道限行类型失败：edgeId不是数字类型`。

        三条串都带 `<族前缀>：` + `edgeId不是数字类型`，句式与 `src/signal_api.rs` 的
        `请求失败：<键名>不是数字类型` 一致 —— 这是**代码事实**，不是猜测。
        """
        self.note("--- road 缺必填键 3 条（原版关连接 ⇒ 断本实现 D3 契约，不断黄金）---")
        self._exact("err_missing_edge_single", "getSingleEdgeInfo", {"attributes": ["bogus"]},
                    "请求失败：edgeId不是数字类型")
        self._exact("err_missing_edge_lane", "getSingleLaneInfo", {"attributes": [123]},
                    "获取车道信息失败：edgeId不是数字类型")
        self._exact("err_missing_edge_restriction", "setLaneVehicleTypeRestriction",
                    {"vehicleTypeRestriction": "1,2"},
                    "设置车道限行类型失败：edgeId不是数字类型")

    def _road_connection_alive(self) -> None:
        """D3 续活：19 条负例之后 `getSimulationTime` 仍返回可解析 Float 文本。

        与 signal 节的 `err_conn_alive` 同构、但**不重复其覆盖面**：那一条在 signal 负例
        之后跑，这一条在 road 负例之后跑 —— 两条分别证明「各自那一族的失败命令没弄断会话」。
        本实现契约是永不主动关连接；若任何一条 road 负例把会话弄断，`_send` 会抛
        `ConnectionError`（归退出码 2），而本断言在「回的不是 Float 文本」时红。
        """
        resp = self._send("getSimulationTime")
        expected = "可解析 Float 文本（≥0）：road 19 条负例之后会话仍活（D3）"
        ok, why = False, ""
        try:
            value = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if value < 0.0:
                why = f"时间为负：{value}"
            else:
                ok = True
        self._assert("err_road_conn_alive", "getSimulationTime",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    def _json_exact(self, seq: str, func: str, params: dict[str, Any],
                    expected: Any, expected_text: str) -> str:
        """多对象 JSON 响应：解析后与 `expected` **严格相等**（键集合 + 值 + 类型）。

        与 [`Smoke._exact`] 的唯一差别是放宽「对象键序」：键序由原版 `HashMap` / serde
        `BTreeMap` 决定，spec §5.1 未把它纳入契约。类型仍然严格 ——
        `1` / `1.0` / `true` 三者互不相等（`_json_type_strict_equal` 逐层比类型），
        所以「`isOpen` 变成 bool」这类漂移照样判红，不会因为放宽键序而漏掉。
        """
        resp = self._send(func, params)
        parsed = _json_or_none(resp)
        if parsed is None:
            why = f"响应不是 JSON：{_clip(resp)}"
            ok = False
        else:
            why = _json_type_strict_equal(expected, parsed)
            ok = not why
        self._assert(seq, func, expected_text if ok else f"{expected_text}；原因={why}", resp, ok)
        return resp

    # ---------------------------------------------------------------- 小工具
    def _int_attr(self, vid: str, key: str) -> int:
        """读一个整数属性（用作期望串的组成部分，例如 `车辆所在路段{edge}中不存在车道…`）。"""
        raw = self._send("getMultipleVehiclesInfo", {"vehicleIdList": [vid], "attributes": [key]})
        try:
            return int(json.loads(raw)[vid][key])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"读 {vid}.{key} 失败：{raw!r}（{exc}）")

    def _xy_of(self, vid: str) -> tuple[float, float]:
        """读一辆车的当前坐标（用作「必然合法」的 XY 输入）。"""
        raw = self._send("getMultipleVehiclesInfo",
                         {"vehicleIdList": [vid], "attributes": ["xCoordinate", "yCoordinate"]})
        try:
            m = json.loads(raw)[vid]
            return float(m["xCoordinate"]), float(m["yCoordinate"])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"读 {vid} 坐标失败：{raw!r}（{exc}）")

    def _vehicle_ids(self) -> list[str]:
        """读在网车辆 id 列表（`getVehicleIdList` 是既有命令，仅作前置/后置检查）。"""
        try:
            return json.loads(self._send("getVehicleIdList"))
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"getVehicleIdList 返回非 JSON：{exc}")

    # ============================================================ detector 节（T-417）
    def use_client(self, client: ProtoSocket, label: str) -> None:
        """把执行器切到第二个服务实例（换路网重起并重连之后调用）。

        只换连接、**不清空 `self.checks` / `self.lines`**：detector 节的两侧（空表 / 带采集点）
        必须落在同一份报告与同一份日志里，否则「旧 + 新增 = 总」的计数就无从对账（AC6）。
        """
        self._c = client
        self.note(f"[restart] 已切换到{label}")

    def mark_legacy_boundary(self) -> None:
        """记下既有三节（车辆 / signal / road）的断言条数 —— detector 节**之前**调用一次。

        三个计数（旧 / 新增 / 总）由此在运行期算出来，不在代码里写死 112：
        「旧」若哪天变了，报告会当场显示变化，而不是被一个过时常量掩盖。
        """
        self.legacy_count = len(self.checks)

    def begin_section(self, name: str) -> None:
        """开启一个统计分组（TD-76 的修法）：只记**起点下标**，不记项数。

        项数在 [`Smoke.report`] 里由「下一组起点 − 本组起点」算出 ⇒ 与 `len(self.checks)`
        是同一份事实，不可能像旧版那样「分项之和 ≠ 总数」。调用点全在 `main()` 的编排段
        （不是各节内部），故既有的 143 条断言逻辑一行未被改动。
        """
        self._sections.append((name, len(self.checks)))

    def _section_rows(self) -> list[tuple[str, int]]:
        """把每组起点差换算成 `(节名, 项数)`；**最后一组**一直算到 `len(self.checks)`。

        返回值之和恒等于总数（构造保证）——[`Smoke.report`] 会把这个等式**打印出来**，
        于是「分节之和 == 总」不再是口头约定，而是每次运行都可见的自校验。
        """
        rows: list[tuple[str, int]] = []
        for index, (name, start) in enumerate(self._sections):
            end = (self._sections[index + 1][1]
                   if index + 1 < len(self._sections) else len(self.checks))
            rows.append((name, end - start))
        return rows

    def run_detector_empty(self) -> None:
        """detector 节 · **空采集点表侧**（沿用第一个实例：默认路网无 `<dataCapturePoints>`）。

        4 条命令的空表表现**逐字**断言。期望值逐字来自原版实测
        （`tools/golden/m4_datacapture/orig_responses.json` 的 `baseline_no_dcp` 相位 =
        T-416 入库的证据文件逐字节副本），不是「拿本实现重算一遍」。

        `[]` 用**逐字相等**断（`== "[]"` 比「Java List 形态正则 + 集合为空」更强：少一个空格、
        多一对引号都判红）；`{}` 同理（本族唯一「成功返回空对象」的响应）。

        空表侧只覆盖「id 不存在」这一种失败（`数据采集点7不存在` / `数据采集点[7, 8]不存在`）——
        **存在性校验先于 interval 校验**（`interval: 5` 而 `time: 0` 却报「不存在」），
        这条顺序在带采集点侧由 `DC7` / `err_dc_single_999` 从另一侧钉住。
        """
        self.note("--- detector 节 · 空采集点表侧（第一实例，默认路网）---")
        self._exact("DC1", "getDataCaptureIdList", {}, "[]")
        self._exact("DC2", "getAllDataCapturesInfo",
                    {"interval": 5, "attributes": list(DETECTOR_ALL_ATTRS)}, "{}")
        self._exact("DC3", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 7, "interval": 5, "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：数据采集点7不存在")
        self._exact("DC4", "getMultipleDataCapturesInfo",
                    {"dataCaptureIdList": [7, 8], "interval": 5,
                     "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：数据采集点[7, 8]不存在")

    def run_detector_dcp(self) -> None:
        """detector 节 · **带采集点侧**（第二实例，`--net-dcp` = `m4_with_dcp.xml`）。

        顺序照既有 signal / road 节的契约：**先钉锚点 → 再读 → 再负例 → 最后 D3 续活**。

        1. **锚点** `start`：新进程重新开始 ⇒ 仿真时间回 0 ⇒ 统计属性必然走
           「数据尚未统计」分支（这也是 `DC7` 期望值的来源，不是靠运气）；
        2. **5 条读**：id 列表**逐字** `[7, 8, 9]`（原版顺序是 `HashMap` 桶序、3 个元素时恰好
           有序 ⇒ 逐字可断；多于 3 个时应改集合比，见 `m2_parity_diff.py` 的白名单 `M4A`）、
           位置属性 JSON（键集合 + 值，**不比键序**）、`time=0` 取统计属性的错误串、
           `getAll` 恒 `{}`、`getMultiple([])` 的唯一成功路径 `{}`；
        2b. **活性端到端 4 条**（票 25 / TD-67）：定点投放 → `simulationStep` ×30 → 查 `dc8`
           的 `vehicleNumber` / `vehicleAverageSpeed`（见 [`Smoke._detector_live_sample`]）。
           段末**再 `start` 一次**复位，使第 2 步里依赖 `time = 0` 的 `DC7` 逐字保持原期望；
        3. **7 条负例**逐字：其中 `getMultiple([7, 8])` 在**两个 id 都真实存在**的路网上仍报
           「不存在」—— 这是退化命令的契约（spec §6.3），只能在带采集点的路网上钉住；
           `dataCaptureId: 999` 配 `interval: -5` 仍先报「不存在」⇒ **存在性校验在前**；
        4. **D3 续活**：负例全表之后 `getSimulationTime` 仍可解析（本实现永不主动关连接）。

        期望值全部来自原版实测 `orig_responses.json` 的 `with_dcp` 相位（`calls` + `edge_cases`），
        入参也用证据里的原样（例如未知属性那条是 `["edgeId", "nope"]` —— 前面那个合法属性正是
        「未知属性在遍历到它时才报」的证据）。`interval` 缺键 / 非数字的判据**不在本节**：
        原版那条输入直接关 socket、无串可抄（交接 §2.7），D3 改写后的串由
        `src/detector_api.rs::tests::ac1_validation_order_matches_source` 的段 0 承载。
        """
        self.note("--- detector 节 · 带采集点侧（第二实例，m4_with_dcp.xml）---")
        self.fixture("F12", "start", {}, "开启仿真成功")

        self._exact("DC5", "getDataCaptureIdList", {}, "[7, 8, 9]")
        self._json_exact("DC6", "getSingleDataCaptureInfo",
                         {"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", "laneId"]},
                         {"edgeId": 1, "laneId": 1},
                         '{"edgeId":1,"laneId":1}（键集合 + 值，不比键序）')

        # ---- 票 25 / TD-67：活性端到端（真 socket：定点投放 → 步进 → 查数）----
        # 位置在 DC5/DC6 之后、DC7 之前：DC6 是位置属性（不随 `time` 变），DC7 是
        # `time = 0` 的「数据尚未统计」分支 —— 步进会破坏后者的前提，故活性段结束
        # 立刻 `start` 复位（见下面 F12b 的理由）。
        self._detector_live_sample()

        self.note("--- detector 节 · 活性段之后 start 复位（DC7 的 time=0 前提）---")
        # 排法理由（票面 AC5）：活性段必须**步进**，而 DC7 钉的是 `interval=1 > time=0` 的
        # 「数据尚未统计」分支 —— 步进后那条分支结构上不可达。两种排法里选了「段末复位
        # `start`」而不是「把 DC7 的期望改成步进后的成功 JSON」：前者 DC7 的入参与期望
        # **逐字不变**（段 5 的 e2e 判据一字不丢），后者会让本族在 socket 面少一条钉
        # 「窗口没攒够」的断言。`start` 等价 `reset()`；后续 DC8/DC9 与 7 条负例都不依赖
        # 活性段的残留状态（DC8 `{}`、DC9 `getMultiple([])` ⇒ `{}`）。
        self.fixture("F12b", "start", {}, "开启仿真成功")

        self._exact("DC7", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 7, "interval": 1, "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：时间间隔1大于当前仿真时间0，数据尚未统计")
        self._exact("DC8", "getAllDataCapturesInfo",
                    {"interval": 1, "attributes": list(DETECTOR_ALL_ATTRS)}, "{}")
        self._exact("DC9", "getMultipleDataCapturesInfo",
                    {"dataCaptureIdList": [], "interval": 1,
                     "attributes": list(DETECTOR_ALL_ATTRS)}, "{}")

        self.note("--- detector 负例：7 条（错误串逐字）---")
        # 退化命令在**两个 id 都存在**的路网上仍报「不存在」（spec §6.3 / 原版 calls[9]）。
        self._exact("err_dc_multi_present", "getMultipleDataCapturesInfo",
                    {"dataCaptureIdList": [7, 8], "interval": 1,
                     "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：数据采集点[7, 8]不存在")
        self._exact("err_dc_multi_not_list", "getMultipleDataCapturesInfo",
                    {"dataCaptureIdList": "7", "interval": 1,
                     "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：dataCaptureIdList不是列表类型")
        self._exact("err_dc_multi_non_number", "getMultipleDataCapturesInfo",
                    {"dataCaptureIdList": ["a"], "interval": 1,
                     "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：dataCaptureIdList中包含非数字类型")
        # 冒号后**一个空格**，且前面那个合法属性不掩盖它（原版逐元素遍历）。
        self._exact("err_dc_unknown_attr", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", "nope"]},
                    "获取数据采集点信息失败：未知数据采集点参数请求: nope")
        self._exact("err_dc_attrs_not_list", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 7, "interval": 1, "attributes": "edgeId"},
                    "获取数据采集点信息失败：attributes不是列表类型")
        # 存在性校验在前：`interval: -5` 也先报「不存在」（原版 edge_cases[5] 的入参）。
        self._exact("err_dc_single_999", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 999, "interval": -5,
                     "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：数据采集点999不存在")
        self._exact("err_dc_interval_zero", "getSingleDataCaptureInfo",
                    {"dataCaptureId": 7, "interval": 0, "attributes": list(DETECTOR_ALL_ATTRS)},
                    "获取数据采集点信息失败：时间间隔0非正整数")

        self._detector_connection_alive()

    def _detector_live_sample(self) -> None:
        """采样链路**活性端到端**：定点投放 → `simulationStep` → 查统计属性（票 25 / TD-67）。

        ## 为什么必须有这一段

        detector 节截至 T-417 的 17 条断言**全是** `time = 0` 的静态读与错误串：一条
        `simulationStep` 都没有，统计属性的**数值**也一次没读过。于是「每步采样真的落进了
        逐秒表」只由 `cargo test` 证明，而那些单测是**直塞样本**（`DetectorTable::sample`），
        根本不经过 `Simulator::step` 的四个采样钩子。本段补的就是这段断面。

        ## 构型与步数（数值出处）

        `m4_with_dcp.xml`：`dc7 @ road1/lane1/loc 50.0`、`dc8 @ road1/lane1/loc 150.0`
        （road1 长 209.24）。投放车 `vehicleTypeId=3`（`normSpeed=16.67`）落在
        `position=110.0` —— 两点之间，且此后只向 `loc` 增大方向走 ⇒ 只会扫过 `dc8`。
        `dt=0.1` ⇒ 每步 ≈1.4–3.3 m（`maxSpeed=33.33` 封顶）；40 m 间距约 12–29 步
        ⇒ 落在**第 1–2 秒**内。本段推 `DETECTOR_LIVE_STEPS = 30` 步（3 秒），
        `interval` 取**实测**整秒读数 ⇒ 窗口覆盖第 1–3 秒，结构上必含扫过那一秒。

        ## 4 条断言的分工（后三条共用同一响应）

        | 断言 | 判据 | 只被它抓住的破坏 |
        |---|---|---|
        | `DCV1` | `addVehicle` ⇒ 逐字 `添加车辆成功` | 定点车没落位（后面全绿也是假绿） |
        | `DCV2` | `vehicleNumber >= 1` | 采样没落表 / 窗口没覆盖那一秒 |
        | `DCV3` | 响应**不是**「数据尚未统计」串 | `interval > time`（时段没攒够） |
        | `DCV4` | `vehicleAverageSpeed > 0` | 只写计数表、没写均速表（`record` 两张表分写） |

        ## 灵敏度（改前红 / 改后绿）

        单变量突变：删掉 `DetectorTable::sample` 里的 `point.record(...)`（采样链路被破坏）
        ⇒ `vehicleNumber` 变 `0`、均速变 `-1.0` ⇒ `DCV2`/`DCV4` 当场红（`DCV1`/`DCV3` 仍绿，
        因为它们各管别的破坏面）；复原即绿。证据见 `.scratch/td-burnout/evidence/25.md`。
        """
        self.note("--- detector 节 · 活性端到端（票 25：投放 → 步进 → 查数）---")
        self._exact("DCV1", "addVehicle", dict(DETECTOR_LIVE_LANDING), "添加车辆成功")

        for _ in range(DETECTOR_LIVE_STEPS):
            self._send("simulationStep")

        # 窗口上界取**实测**整秒读数：若步进因 `--dt` 变化而不满一秒，`interval` 就会
        # `> time` ⇒ DCV3 当场红，而不是静默地少测一段（不写死 3 的理由）。
        raw_time = self._send("getSimulationTime")
        try:
            whole_seconds = round(float(raw_time))  # `round` 单参返回 int（RUF046）
        except ValueError:
            whole_seconds = 0
        self.note(f"[fixture] {DETECTOR_LIVE_STEPS} 步后 getSimulationTime -> {raw_time}"
                  f"（整秒读数 {whole_seconds}）")

        params = {
            "dataCaptureId": DETECTOR_LIVE_POINT,
            "interval": max(whole_seconds, 1),
            "attributes": ["vehicleNumber", "vehicleAverageSpeed"],
        }
        resp = self._send("getSingleDataCaptureInfo", params)
        parsed = _json_or_none(resp)
        num = parsed.get("vehicleNumber") if isinstance(parsed, dict) else None
        avg = parsed.get("vehicleAverageSpeed") if isinstance(parsed, dict) else None

        self._assert("DCV2", "getSingleDataCaptureInfo",
                     f"dc{DETECTOR_LIVE_POINT} 的 vehicleNumber >= 1"
                     f"（采样落表；实得 {num!r}，入参 {params}）",
                     resp, isinstance(num, int) and not isinstance(num, bool) and num >= 1)
        self._assert("DCV3", "getSingleDataCaptureInfo",
                     "响应不是「数据尚未统计」错误串（interval 必须 <= time 才进得了统计分支）",
                     resp, "数据尚未统计" not in resp)
        self._assert("DCV4", "getSingleDataCaptureInfo",
                     f"vehicleAverageSpeed > 0（均速表也落了样本；实得 {avg!r}）",
                     resp, isinstance(avg, float) and avg > 0.0)

    def _detector_connection_alive(self) -> None:
        """D3 续活：detector 7 条负例之后 `getSimulationTime` 仍返回可解析非负 Float 文本。

        与 signal 节的 `err_conn_alive`、road 节的 `err_road_conn_alive` 同构但**不重复其覆盖面**：
        那两条分别在各自那一族的负例之后跑，这一条在 detector 负例之后跑 —— 三条各自证明
        「本族的失败命令没弄断会话」。本实现契约是永不主动关连接；若任何一条负例把会话弄断，
        `_send` 会抛 `ConnectionError`（归退出码 2），而本断言在「回的不是 Float 文本」时红。
        """
        resp = self._send("getSimulationTime")
        expected = "可解析 Float 文本（≥0）：detector 7 条负例之后会话仍活（D3）"
        ok, why = False, ""
        try:
            value = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if value < 0.0:
                why = f"时间为负：{value}"
            else:
                ok = True
        self._assert("err_dc_conn_alive", "getSimulationTime",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    # ---------------------------------------------------------------- obstacle 节（T-501d）
    def run_obstacles(self) -> None:
        """obstacle 节 · **障碍物族 2 条命令**（第二实例，接在 detector 带采集点侧之后、同一连接）。

        ## 为什么挂在第二实例

        障碍物命令**不依赖路网 XML 的任何内容**（`x`/`y` 是屏幕坐标、零变换、不投影到路网，
        `CONSENSUS.md` §3-f），故不需要第三个服务实例 —— 第三个实例会让启停复杂度与端口
        复核翻倍而无收益（票面「高不确定点 1」）。

        但**必须先 `start` 一次**：`start` 在实现里等价 `reset()` ⇒ 清空障碍物表 + 复位形状
        种子（`SimulationScene.clear():249` → `EmergencyEventManager.clear()`）。不 `start`
        就继承 detector 节留下的状态，本节的「空场景」断言会依赖上一节是否加过落石。

        ## 期望值来源（不是「按实现重算」）

        全部来自 **T-501c 入库的原版实测语料** `tools/golden/m5_obstacles/orig_responses.json`
        （原版 jar 在线采集；语料 `tools/golden/m5_obstacles/m5_obstacles.json` 由它机械派生）：

        | 断言 | 原版实测 case |
        |---|---|
        | O2/O3 | `P1_empty_valid_attrs` / `P2_empty_unknown_attr` |
        | O4 | `P3a_attrs_is_string` |
        | O5 | `P5_add_rock` |
        | O6 | `P9_read_after_1_rock`（**形状只断形态**，见下） |
        | O7 | 语料 `unknown_attribute_errors_when_obstacle_exists` 的串（`ObstacleValueRetrieval.java:65`） |
        | O8/O9 | `P10_add_rock2` / `P11_read_after_2_rocks` |
        | O10/O11 | `P6_add_collapse` / `P7_add_unknown_type` |
        | O12/O13 | `P8a_missing_size`（原版**关连接**，本实现按裁决 D3 回错误串） |

        ## 本层**故意不覆盖**的两件事（两层分工）

        1. **内部列表长度**：socket 面看不到 `ObstacleTable::len()` ⇒「加两块后列表仍是 2 项」
           只能由 `src/obstacle_api.rs::two_rocks_grow_list_but_share_one_map_key` 承载。
           本层只断**视图**（单键 + 值为第二块），即原版 `HashMap.put` 顶替的可观测后果。
        2. **`obstaclePoints` 的具体坐标**：原版用 `Math.random()`、本仓用确定性 LCG ⇒
           两侧形状必然不同。本层只断形态（元素数 ∈ `[6,13]`、每元素恰 2 个数字）。
        """
        self.note("--- obstacle 节（第二实例，真 socket）---")
        # O1 锚点：start 清空障碍物表 + 复位形状种子（不留 detector 节的状态）
        self._exact("O1", "start", {}, "开启仿真成功")

        # O2 空场景读合法属性 ⇒ 空对象（原版 P1）
        self._exact("O2", "getAllObstaclesInfo", {"attributes": ["obstacleType"]}, "{}")
        # O3 空场景 + **未知属性** ⇒ 仍是 `{}`（**零值校验**：未知属性校验在障碍物循环内层，
        #    列表空则一次不进 —— 原版 P2 实测，`CONSENSUS.md` §3-c）
        self._exact("O3", "getAllObstaclesInfo",
                    {"attributes": ["obstacleType", "未知属性X"]}, "{}")
        # O4 空场景 + attributes 非列表 ⇒ 形态校验**恒执行**（原版 P3a）——
        #    与 O3 互为证伪对：O3 证明值校验惰性、O4 证明形态校验不惰性
        self._exact("O4", "getAllObstaclesInfo", {"attributes": "obstacleType"},
                    "获取障碍物信息失败：attributes不是列表类型")

        # O5 加落石 ⇒ 逐字成功串（原版 P5）
        self._exact("O5", "addObstacle", dict(OBSTACLE_ROCK1), "添加障碍物成功")
        # O6 读三属性（原版 P9）
        self._check_obstacle_three_attrs("O6")

        # O7 有障碍 + 未知属性 ⇒ 族前缀 + 冒号后**一个空格**（源码 `:65`）
        self._exact("O7", "getAllObstaclesInfo",
                    {"attributes": ["obstacleType", "未知属性X"]},
                    "获取障碍物信息失败：未知障碍物参数请求: 未知属性X")

        # O8 加第二块（坐标与第一块不同）⇒ 逐字成功串（原版 P10）
        self._exact("O8", "addObstacle", dict(OBSTACLE_ROCK2), "添加障碍物成功")
        # O9 顶替：视图恒单键、值为**第二块**（原版 P11 逐字 `{"Rock_0":{"obstacleCenterPoint":[500.0,600.0]}}`）
        self._exact("O9", "getAllObstaclesInfo", {"attributes": ["obstacleCenterPoint"]},
                    '{"Rock_0":{"obstacleCenterPoint":[500.0,600.0]}}')

        self.note("--- obstacle 负例：族内 2 条 + 外层解析 2 条 ---")
        # O10 塌方 ⇒ 族前缀（原版 P6）
        self._exact("O10", "addObstacle",
                    {"type": "塌方", "size": 5.0, "x": 1.0, "y": 2.0},
                    "添加障碍物失败：塌方事件尚未实现")
        # O11 未知类型 ⇒ 冒号 + 一个空格 + 类型名（原版 P7）
        self._exact("O11", "addObstacle",
                    {"type": "陨石", "size": 5.0, "x": 1.0, "y": 2.0},
                    "添加障碍物失败：未知的障碍物类型: 陨石")
        # O12 缺 size ⇒ 参数解析失败（原版关连接、无串可抄 ⇒ 裁决 D3 的 `请求失败：` 前缀）
        self._exact("O12", "addObstacle", {"type": "落石", "x": 1.0, "y": 2.0},
                    "请求失败：size不是数字类型")
        # O13 **顺序判别**：`{type:"塌方"}` 缺 size ⇒ 必须报 size 的错，**不是**「塌方尚未实现」。
        #     源码 `ClientRequest.java:1657-1660` 的四个外层解析全在 FutureTask 之前
        #     ⇒ 族内 switch 的两条串**有前置条件**（`CONSENSUS.md` 否证 9）。
        #     可失败性：把族内 switch 提到外层解析之前 ⇒ 本条红。
        self._exact("O13", "addObstacle", {"type": "塌方"},
                    "请求失败：size不是数字类型")

        self._obstacle_connection_alive()

    def _check_obstacle_three_attrs(self, seq: str) -> None:
        """O6：读三属性 —— 结构与形态断言（期望值出处见 [`Smoke.run_obstacles`]）。

        四条判据（缺一即红）：
        1. 顶层键集合**恰为** `{"Rock_0"}`（原版 `RockfallEvent.count` 零自增 ⇒ 恒该 id）；
        2. 内层键集合恰为三个合法属性；
        3. `obstacleType` **逐字** `落石`（源码 `RockObstacleDto.java:27` 硬编码，与入参无关）；
        4. `obstacleCenterPoint` **逐值** `[100.0, 200.0]`（入口 `x`/`y` 原样，零坐标变换）；
        5. `obstaclePoints` **只断形态**：是数组、每元素恰 2 个数字、元素数 ∈ `[6,13]`。

        **不断具体坐标**（随机源不同）—— 票面「不得使用」第 3 条。
        """
        resp = self._send("getAllObstaclesInfo", {"attributes": list(OBSTACLE_ALL_ATTRS)})
        parsed = _json_or_none(resp)
        expected_text = ('{"Rock_0":{obstacleType:"落石", obstacleCenterPoint:[100.0,200.0], '
                         'obstaclePoints:[[num,num],…] 顶点数∈[6,13]}}')
        why = ""
        if not isinstance(parsed, dict):
            why = f"响应不是 JSON 对象：{_clip(resp)}"
        elif sorted(parsed) != ["Rock_0"]:
            why = f"顶层键集合不是 {{'Rock_0'}}：{sorted(parsed)}"
        else:
            inner = parsed["Rock_0"]
            if not isinstance(inner, dict):
                why = f"Rock_0 的值不是对象：{type(inner).__name__}"
            elif sorted(inner) != sorted(OBSTACLE_ALL_ATTRS):
                why = f"内层键集合不符：{sorted(inner)} != {sorted(OBSTACLE_ALL_ATTRS)}"
            elif inner["obstacleType"] != "落石":
                why = f"obstacleType 不是逐字 落石：{inner['obstacleType']!r}"
            elif inner["obstacleCenterPoint"] != [100.0, 200.0]:
                why = (f"obstacleCenterPoint 不是原样 [100.0, 200.0]："
                       f"{inner['obstacleCenterPoint']!r}")
            else:
                points = inner["obstaclePoints"]
                n = len(points) if isinstance(points, list) else -1
                if not isinstance(points, list):
                    why = f"obstaclePoints 不是数组：{type(points).__name__}"
                elif not (OBSTACLE_MIN_VERTICES <= n <= OBSTACLE_MAX_VERTICES):
                    why = (f"顶点数 {n} 不在 [{OBSTACLE_MIN_VERTICES},{OBSTACLE_MAX_VERTICES}]"
                           f"（源码 (int)(rand*8)+6）")
                else:
                    for i, pair in enumerate(points):
                        if not isinstance(pair, list) or len(pair) != 2:
                            why = f"第 {i} 个顶点不是二元数组：{pair!r}"
                            break
                        if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                   for v in pair):
                            why = f"第 {i} 个顶点含非数字分量：{pair!r}"
                            break
        ok = not why
        self._assert(seq, "getAllObstaclesInfo",
                     expected_text if ok else f"{expected_text}；原因={why}", resp, ok)

    def _obstacle_connection_alive(self) -> None:
        """O14 · D3 续活：obstacle 4 条负例之后 `getSimulationTime` 仍返回可解析非负 Float。

        与 signal / road / detector 三节的同名断言同构但**不重复其覆盖面**：那三条各在
        自己那一族负例之后跑，这一条在 obstacle 负例之后跑 —— 四条各自证明「本族的失败
        命令没弄断会话」。原版对这些输入**直接关连接**（实测 P8a–P8e 5/5），本实现契约是
        永不主动关连接；若任何一条把会话弄断，`_send` 会抛 `ConnectionError`（归退出码 2）。
        """
        resp = self._send("getSimulationTime")
        expected = "可解析 Float 文本（≥0）：obstacle 4 条负例之后会话仍活（D3）"
        ok, why = False, ""
        try:
            value = float(resp)
        except ValueError:
            why = f"不是 Float 文本：{resp!r}"
        else:
            if value < 0.0:
                why = f"时间为负：{value}"
            else:
                ok = True
        self._assert("O14", "getSimulationTime",
                     expected if ok else f"{expected}；原因={why}", resp, ok)

    # ============================================================ people 节（T-601d2）
    def run_people(self) -> None:
        """people 节 · 行人族 **5 条命令**（第二实例，接在 obstacle 节之后、同一连接）。

        ## 为什么不需要第三个服务实例

        行人表与路网 XML 内容无关（本路网 `<pedInputs/>` 等三者全空 ⇒ 内部行人恒不存在，
        `CONSENSUS.md` §2.1），且本实现的 `start` 等价 `reset()` ⇒ 表与三个 pending 队列
        一起清空（用户裁决 Q4-A）。obstacle 节的**第一个动作**就是 `start`，
        故本节必然从空表开始 —— 与 T-501d 同一处判断，不新增实例（启停与端口复核不翻倍）。

        ## 期望值来源（不是「按实现重算」）

        | 断言块 | 依据（源码事实） |
        |---|---|
        | 空表 `[]` / 三条成功串 | `PedestrianValueRetrieval.java:24-31`（`ArrayList.toString()`）、`ClientRequest.java:1695/1723/1747` |
        | pending 四步 | `Simulation.java:165-168` —— 落地在 `step()` 末尾，**命令时刻不可见** |
        | 四属性数值 | `Float.parseFloat → float 形参 → double` 的 **f32 窄化** + `Utils.roundDouble`（f64 / **long** 饱和） |
        | `angle == -90.0` | `atan2` 值域 `(-180, 180]`：`move{angle:270}` 回读 `-90`，**不是** `270` |
        | id 错先于形态错 | `PedestrianValueRetrieval.java:35-38`（存在性）在 `:39`（attributes 形态）之前 |
        | `行人 {id} …` vs `行人{id}不在路网中` | `ChangePedestrianState.java:36/45/53`（id 两侧**各一空格**）vs `PedestrianValueRetrieval.java:37`（**无空格**） |

        ## ⚠ 第三方性的边界（诚实登记）

        本节三条族内失败串 + `请求失败：peopleId不是字符串类型` **没有原版实测语料可抄**
        （原版对这些输入关连接 ⇒ 协议面无串，D3 改写面）—— 它们属**本实现契约**，
        与 nmv 节同属「弱第三方性」。区别是：本节的行为面（pending 时序、f32 窄化、
        `round_double` 的 long 饱和、角度环绕）是**可数值判别**的源码事实，故不只是字面量比对。

        ## 顺序为什么不能换

        id 1 跑 pending 四步（末尾 `remove + step` 把表收回空态），id 2 跑数值判别与读侧五段；
        末尾 D3 续活那两条要求表已空（期望 `[]`），所以先把 id 2 清掉再发坏参数。
        混用 id 会让「同窗口 add+move ⇒ 不在路网中」这类交叉语义污染失败定位。
        """
        self.note("--- people 节：行人族 5 条命令（T-601d2，真 socket）---")

        # ---- 空表形态：`[]`（不是 null / {}；Java ArrayList.toString）
        self._exact("PE_empty", "getPeopleIdList", {}, "[]")

        # ---- pending 四步（本批最核心的机制）
        self.note("--- people pending：add → [] → step → [1] → remove → [1] → step → [] ---")
        self._exact("PE_add", "addPeopleXY", _people_add("1", 10.5, 20.25), "添加行人成功")
        # 第 1 步：命令时刻表**不含**新 id（变异 B「add 立即落地」⇒ 本条红）
        self._exact("PE_pending_after_add", "getPeopleIdList", {}, "[]")
        # 第 2 步：一次 step ⇒ 落地（变异 H「删 step 接线」⇒ 下一条 `[1]` 红）
        self._exact("PE_step", "simulationStep", {}, "仿真步进成功")
        # 第 3 步：一步之后可见，顺序 = 入队序（`ArrayList` + 零内部行人 ⇒ 顺序是契约）
        self._exact("PE_pending_after_step", "getPeopleIdList", {}, "[1]")
        # 族内重复：id 1 已落地 ⇒ 报「已存在」（id 两侧**各一个空格**，`:36`）
        self._exact("PE_dup_add", "addPeopleXY", _people_add("1", 10.5, 20.25),
                    "添加行人失败：行人 1 已存在，无法重复生成")
        # remove：成功串 + 表**此刻仍含** id（removals 也只在 step 末尾落地 ⇒
        # 「remove 命令时刻即删」这个变异会让下一条红）
        self._exact("PE_remove", "removePeople", {"peopleId": "1"}, "移除行人成功")
        # 第 4 步：remove 后仍 `[1]`
        self._exact("PE_pending_after_remove", "getPeopleIdList", {}, "[1]")
        self.fixture("F13", "simulationStep", {}, "仿真步进成功")
        # 第 5 步：一步之后消失 ⇒ 回到空表
        self._exact("PE_pending_after_remove_step", "getPeopleIdList", {}, "[]")

        # ---- 四属性数值判别：两个判别点合在一例（`CONSENSUS.md` §10 否证 12）
        self.note("--- people 四属性：x=1000000.05 ⇒ 1000000.0625；y=1e9 ⇒ 1000000000.0 ---")
        self._exact("PE_add_big", "addPeopleXY", _people_add("2", PEOPLE_BIG_X, PEOPLE_BIG_Y),
                    "添加行人成功")
        self.fixture("F14", "simulationStep", {}, "仿真步进成功")
        self._json_exact("PE_four_attrs", "getSinglePeopleInfo",
                         {"peopleId": "2", "attributes": list(PEOPLE_ALL_ATTRS)},
                         {"xCoordinate": 1000000.0625, "yCoordinate": 1000000000.0,
                          "zCoordinate": 0.0, "angle": 0.0},
                         '{"angle":0.0,"xCoordinate":1000000.0625,'
                         '"yCoordinate":1000000000.0,"zCoordinate":0.0}'
                         "（f32 窄化 + round_double；键序不作判据）")

        # ---- 角度环绕：move{angle:270} ⇒ 回读 -90.0（不是 270.0）
        self._exact("PE_move", "moveSinglePeople", _people_move("2", 30.5, 40.5, 270.0),
                    "移动行人成功")
        self.fixture("F15", "simulationStep", {}, "仿真步进成功")
        self._exact("PE_angle_wrap", "getSinglePeopleInfo",
                    {"peopleId": "2", "attributes": ["angle"]}, '{"angle":-90.0}')

        # ---- 段序判别 + 读侧五段 + 族内三条
        self.note("--- people 段序 / 读侧五段 / 族内失败（空格不对称逐字）---")
        # 段 1 先于段 2：id 不存在时**先**报 id 错（`行人9不在路网中`，无空格），
        # 不是 `attributes不是列表类型` —— 这一步把「两族校验顺序相反」在协议面钉住
        #（NMV 族恰好先查 attributes，见 [`Smoke.run_nmv`]）。
        self._exact("PE_seg1_id_before_attrs", "getSinglePeopleInfo",
                    {"peopleId": "9", "attributes": "x"},
                    "获取行人信息失败：行人9不在路网中")
        self._exact("err_people_move_missing", "moveSinglePeople",
                    _people_move("9", 1.0, 1.0, 0.0), "移动行人失败：行人 9 不在路网中")
        self._exact("err_people_remove_missing", "removePeople", {"peopleId": "9"},
                    "移除行人失败：行人 9 不在路网中，无法移除")
        # 以下四条打在**在线**的 id 2 上，才能走到段 2/3/4/5
        self._exact("err_people_attrs_missing", "getSinglePeopleInfo", {"peopleId": "2"},
                    "获取行人信息失败：attributes不是列表类型")
        self._exact("err_people_attrs_non_string", "getSinglePeopleInfo",
                    {"peopleId": "2", "attributes": [1]},
                    "获取行人信息失败：attributes中包含非字符串类型")
        self._exact("err_people_attrs_unknown", "getSinglePeopleInfo",
                    {"peopleId": "2", "attributes": ["nope"]},
                    "获取行人信息失败：未知行人参数请求: nope")
        # 空 attributes ⇒ 空对象（不是 `[]` / `null`）
        self._exact("err_people_attrs_empty", "getSinglePeopleInfo",
                    {"peopleId": "2", "attributes": []}, "{}")

        # ---- D3 续活：坏参数回错误串、**连接仍在**（前置：先清 id 2，期望才是 `[]`）
        self.note("--- people D3：坏参数回串、连接不断 ---")
        self.fixture("F16", "removePeople", {"peopleId": "2"}, "移除行人成功")
        self.fixture("F17", "simulationStep", {}, "仿真步进成功")
        self._exact("err_people_missing_id", "addPeopleXY",
                    {"peopleTypeId": 1, "x": 1.0, "y": 2.0, "z": 0.0, "angle": 0.0},
                    "请求失败：peopleId不是字符串类型")
        self._exact("err_people_conn_alive", "getPeopleIdList", {}, "[]")

    # ============================================================ nmv 节（T-601d2）
    def run_nmv(self) -> None:
        """nmv 节 · 非机动车族 **5 条命令（退化族）**（同一连接，紧接 people 节之后）。

        ## 本节断言串由源码锁定，**非实测值**

        ⚠ 原版对这 10 条命令的**每一种失败都关连接**：`ClientRequest` 的 NMV 分支内联在
        `handleClientRequest`、**无 try/catch**，`ClientHandler.run` 只捕 `IOException`
        ⇒ 任何 `IllegalStateException` / `IllegalArgumentException` 都终结线程并关 socket，
        客户端读到 EOF（`CONSENSUS.md` §1.0 / §1.4）。后果有两条，都必须如实登记：

        1. **没有串可抄**：下面的 5 条终态串与 6 条参数错串，全部由源码
           `socket/ClientRequest.java:1826/1833/1844/1855/1858/32` 锁定，**非实测值**
           （`:32` 是 `requireRuntime()` 的 ISE 文案，其余是五个参数助手的内层消息）；
        2. **协议面不可区分**：原版对「缺 `nonMotorId`」与「缺 `x`」都只回 EOF
           ⇒ 参数校验**顺序**这一契约在原版侧无法被观测，只能由本节的入参组合 + 本实现单测承载。

        因此本节**额外**给每条坏参数命令配一条 `getPeopleIdList == []` 的续活断言：
        串对不对拿不到原版背书，但「命令被认领、会话没断、后续命令可答」是可失败的事实
        —— 这正是 `CONSENSUS.md` §11.2 R7 要求的可失败性判据。若某条命令 panic / 关连接，
        紧跟的那条续活断言（或 `_send` 抛 `ConnectionError` 归 exit 2）当场红。

        ## 5 条终态串为什么**不**是「未实现」兜底

        用户裁决 Q1-A：5 条命令**全部认领**并复刻退化面。原版在无 GUI 输入表时
        `allNMVInputs` 恒空 ⇒ runtime 恒未绑定 ⇒ 5 条命令的可观测面**完全一致**（零响应）；
        本实现按 D3 把它改写成同一条 `请求失败：` 串。**不得**为了「让它们能用」而伪造
        `getNonMotorIdList ⇒ []`（那是发明原版到不了的行为，票面「禁止」第 2 条）。

        ## 参数错顺序（实参求值自左向右，`CONSENSUS.md` §1.4）

        `addNonMotorXY`：`nonMotorId` → `nonMotorTypeId` → `x` → `y` → `z` → `angle`；
        `moveSingleNonMotor`：`nonMotorId` → `x` → `y` → `z` → `angle`（**无** typeId）；
        `getSingleNonMotorInfo`：`nonMotorId` → attributes 缺失 → attributes 非列表 →
        attributes 元素非字符串（**先于** ISE）；`removeNonMotor`：只有 `nonMotorId`。
        """
        self.note("--- nmv 节：非机动车族 5 条退化命令（T-601d2，串由源码锁定，非实测值）---")

        # ---- 5 条终态串：一律未绑定（全参合法也走这里 —— 无 GUI 输入表 ⇒ 恒未绑定）
        self.note("--- nmv 5 条：全参合法 ⇒ 一律「未绑定」（退化族）---")
        self._exact("NM_ISE_id_list", "getNonMotorIdList", {}, NMV_UNBOUND)
        self._exact("NM_ISE_single_info", "getSingleNonMotorInfo",
                    {"nonMotorId": "1", "attributes": ["xCoordinate"]}, NMV_UNBOUND)
        self._exact("NM_ISE_add", "addNonMotorXY",
                    {"nonMotorId": "1", "nonMotorTypeId": 1,
                     "x": 1.0, "y": 2.0, "z": 0.0, "angle": 0.0}, NMV_UNBOUND)
        self._exact("NM_ISE_move", "moveSingleNonMotor",
                    {"nonMotorId": "1", "x": 1.0, "y": 2.0, "z": 0.0, "angle": 0.0}, NMV_UNBOUND)
        self._exact("NM_ISE_remove", "removeNonMotor", {"nonMotorId": "1"}, NMV_UNBOUND)
        # 退化声明的**结构断言**：5 条都必须带 `请求失败：` 前缀、都**不含** `成功`、
        # 也都**不含** `未实现`（认领 ≠ 兜底串）。逐条再发一次 —— 顺带证明前 5 条没弄断会话。
        self._check_nmv_degenerate()

        # ---- 6 种参数错 + 每条之后一条续活断言 ----
        self.note("--- nmv 参数错 6 条（每条之后紧跟一条续活断言）---")
        self._exact("NM_err_no_id", "getSingleNonMotorInfo", {"attributes": ["xCoordinate"]},
                    "请求失败：缺少字符串参数")
        self._nmv_d3_keepalive("NM_d3_after_no_id", "缺 nonMotorId")
        self._exact("NM_err_no_attrs", "getSingleNonMotorInfo", {"nonMotorId": "1"},
                    "请求失败：缺少attributes参数")
        self._nmv_d3_keepalive("NM_d3_after_no_attrs", "缺 attributes")
        self._exact("NM_err_attrs_str", "getSingleNonMotorInfo",
                    {"nonMotorId": "1", "attributes": "x"}, "请求失败：attributes必须是列表")
        self._nmv_d3_keepalive("NM_d3_after_attrs_str", "attributes 非列表")
        self._exact("NM_err_attrs_non_string", "getSingleNonMotorInfo",
                    {"nonMotorId": "1", "attributes": [1]},
                    "请求失败：attributes中包含非字符串类型")
        self._nmv_d3_keepalive("NM_d3_after_attrs_non_string", "attributes 元素非字符串")
        # 缺整数 / 数值：顺序判据 —— 缺 `nonMotorTypeId` 必须**先于** `x` 报，缺 `x` 必须
        # 先于 `y`（源码实参自左向右）。两条期望串不同，故顺序写反会被直接抓到。
        self._exact("NM_err_no_type", "addNonMotorXY",
                    {"nonMotorId": "1", "x": 1.0, "y": 2.0, "z": 0.0, "angle": 0.0},
                    "请求失败：缺少整数参数")
        self._nmv_d3_keepalive("NM_d3_after_no_type", "addNonMotorXY 缺 nonMotorTypeId")
        self._exact("NM_err_no_x", "addNonMotorXY",
                    {"nonMotorId": "1", "nonMotorTypeId": 1, "z": 0.0},
                    "请求失败：缺少数值参数")
        self._nmv_d3_keepalive("NM_d3_after_no_x", "addNonMotorXY 缺 x")

    def _check_nmv_degenerate(self) -> None:
        """退化声明的结构断言：5 条resp 都以 `请求失败：` 起、都不含 `成功` / `未实现`。

        为什么不只靠上面 5 条 `_exact`：`_exact` 断的是「等于某个串」，而这条断的是
        「**不存在任何成功形态**」——两条一起才覆盖「退化」这个概念的两面
        （票面 AC4：返回值无 `成功`）。同时也是一次隐式续活：5 条重发若断了连接，这里先红。
        """
        probes = [
            ("getNonMotorIdList", {}),
            ("getSingleNonMotorInfo", {"nonMotorId": "1", "attributes": list(PEOPLE_ALL_ATTRS)}),
            ("addNonMotorXY", {"nonMotorId": "1", "nonMotorTypeId": 1,
                               "x": 1.0, "y": 2.0, "z": 0.0, "angle": 0.0}),
            ("moveSingleNonMotor", {"nonMotorId": "1", "x": 1.0, "y": 2.0,
                                    "z": 0.0, "angle": 0.0}),
            ("removeNonMotor", {"nonMotorId": "1"}),
        ]
        responses = [(func, self._send(func, params)) for func, params in probes]
        expected = ("5 条均 `请求失败：` 开头，且均**不含** `成功` / `未实现`"
                    "（退化族：无 GUI 输入表 ⇒ runtime 恒未绑定）")
        why = ""
        for func, resp in responses:
            if not resp.startswith("请求失败："):
                why = f"{func} 没有 `请求失败：` 前缀：{_clip(resp)}"
                break
            if "成功" in resp:
                why = f"{func} 出现成功形态：{_clip(resp)}"
                break
            if "未实现" in resp:
                why = f"{func} 走了 `未实现` 兜底（命令必须被认领）：{_clip(resp)}"
                break
        actual = " | ".join(f"{func}={_clip(resp, 40)}" for func, resp in responses)
        self._assert("NM_degenerate_claim", "getNonMotorIdList + 4",
                     expected if not why else f"{expected}；原因={why}", actual, not why)

    def _nmv_d3_keepalive(self, seq: str, label: str) -> None:
        """D3 续活：一条坏参数命令之**后立刻**发 `getPeopleIdList`，期望 `[]`（连接没断）。

        前置是 people 节把表清回了空态（`PE_pending_after_remove_step` + `F16/F17`），
        故这里期望 `[]` 而不是「随便什么非错误串」：`[]` 同时证明「会话活着」与
        「NMV 的失败没有污染行人表」。
        """
        resp = self._send("getPeopleIdList")
        expected = f"`[]`（{label} 之后会话仍可答：D3 不关连接，且行人表未被污染）"
        self._assert(seq, "getPeopleIdList(续活)",
                     expected if resp == "[]" else f"{expected}；实际={_clip(resp)}",
                     resp, resp == "[]")

    # ============================================================ result 节（T-801-06）
    def run_result(self, net_path: Path, dt: float) -> None:
        """result 节 · `showSimulationResult` + 两份结果文件的落盘副作用（第二实例末尾）。

        ## 为什么这一节算「独立于被测代码的第三方断言」

        本节**不 import 实现常量、不读实现源码**，期望值全部来自三处**外部事实**：

        1. 原版 jar 在线实测（`evidence/orig_show_result_probe.json`）：响应串逐字、
           两个表头逐字、行尾 CRLF、文件名形态 13 位毫秒戳；
        2. 输入数据（路网 XML 的 `<lane nodeId>`）：队列行数与行序
           —— 由 [`_net_signalized_lanes`] 现数，不写死 9；
        3. 协议面事实（`step × dt`）：时刻列。

        这才是「第 68 条命令可用」的交叉验证：实现与自己的单测按同一个错误理解写成一对时，
        本节会在别处红（M4 T-419 的教训）。

        ## 为什么挂在第二实例末尾

        `start` 清空结果记账表（`spec.md` §4.6 / `CONSENSUS.md` D7a）⇒ 本节**自带完整场景**：
        `start` → 定点投放自造车 → 推 `RESULT_STEPS` 步 → 调用。排在最后 ⇒ 本节的三次 `start`
        不影响任何后续断言（票面 AC8）；也**不新增第三实例**（启停与端口复核不翻倍）。

        自造车 `A1` / `R1` 的作用有两层：① 轨迹行数从「看自然发车时序」变成**确定值**
        （每步各一行 ⇒ 各恰 `RESULT_STEPS` 行）；② **两组**才让「字典序分组」可观测 ——
        只有一组时「按字典序」与「逆序」完全一样（第一版被 `iter().rev()` 突变活下来的
        原因，见 [`Smoke._trajectory_groups`]）。

        ## 每条断言「换掉哪个实现细节它会红」（判别力自证）

        | 断言 | 换掉什么会红 |
        |---|---|
        | `RS1` 响应串 | 成功串改一个字 |
        | `RS2` 存活 + 时刻 | 调用把连接弄断（`_send` 抛 `ConnectionError` ⇒ exit 2）/ 时刻被命令改动或步数不符 |
        | `RS3` 恰 2 个新文件 | 少写一个（轨迹不写）/ 多写一个（例如复刻 `-simdelay.csv`） |
        | `RS4` 名字形态 | 固定名 / 换后缀 / 非 13 位毫秒戳 |
        | `RS5` 既有文件不变 | 与用户既有产物撞名并覆盖 |
        | `RS6` 非空 | 只建空文件 |
        | `RS7`/`RS13` 表头 | 表头改一个字、多/少一列 |
        | `RS8` 队列行数 | 车道筛选错（把 `nodeId == 0` 的 2 条也算进来 ⇒ 每步 11 行）/ 漏步 / 每步写多次 |
        | `RS9` 队列行序 | 按哈希序而非 `(路段, 车道)` 升序；车道集合不对 |
        | `RS10` 时刻列 | 步索引从 0 起 / 用墙钟 / 每行时刻相同 |
        | `RS11` 数值文本 | 路段/车道写成 `1.0`；排队长度写成整数 `0` |
        | `RS12`/`RS14` CRLF | 用裸 `\n` 换行 / 末尾多一个空行 |
        | `RS15` 轨迹列形态 | 少一列 / `z` 写成车位里程（`pos`）而不是常量 `0.0` |
        | `RS16`/`RS17` 每步一行 | 命令时刻快照（只写一行）/ 时刻序列错位 |
        | `RS18` 分组 | 按时间全局重排（分组交错）/ 字典序反了 |
        | `RS19`–`RS21` 重复调用 | 固定名覆盖（累计仍 2 个）/ 覆盖写导致首份字节数变 |
        | `RS22`–`RS24` 空场景 | 无条件写轨迹（复刻 `clear()` 泄漏）/ 队列文件多写数据行 |
        """
        self.note("--- result 节：showSimulationResult + 落盘副作用"
                  "（第二实例，真进程 / 真 socket / 真磁盘）---")
        problem = _probe_result_dir(self.result_dir)
        if problem:
            # AC6：环境前置不静默。这里抛 RuntimeError ⇒ `main` 的 except ⇒ 退出码 2，
            # 绝不「少掉整节还 exit 0」。
            raise RuntimeError(f"result 节环境前置不满足：{problem}")
        lanes = _net_signalized_lanes(net_path)
        if not lanes:
            raise RuntimeError(f"路网 {net_path} 解析不出信控车道（<lane nodeId != 0>）"
                               "⇒ 队列行数的期望值无从确定（本节不可跳过）")
        edge, lane = lanes[0]
        expect_queue_rows = 1 + RESULT_STEPS * len(lanes)
        expected_times = [_expected_time_text(step, dt) for step in range(1, RESULT_STEPS + 1)]
        self.note(f"[fixture] 路网信控车道 {len(lanes)} 条：{lanes}"
                  f"（队列期望 {expect_queue_rows} 行 = 表头 1 + {RESULT_STEPS} 步 × {len(lanes)}）")

        before = _simfiles_snapshot(self.result_dir)
        self.note(f"[fixture] {self.result_dir} 调用前有 {len(before)} 个文件（差分基线）")

        # ---- 场景：start（清空记账表）→ 定点投放**两辆**自造车 → 推 K 步（每步入账）
        # 两辆的理由见 `RESULT_VEHICLE_PEER` 的说明：分组/连续性断言需要 ≥2 组才可观测。
        self.fixture("F18", "start", {}, "开启仿真成功")
        self.fixture("F19", "addVehicle",
                     {"vehicleId": RESULT_VEHICLE, "vehicleTypeId": 3,
                      "edgeId": edge, "laneId": lane, "position": 20.0}, "添加车辆成功")
        peer_edge, peer_lane = lanes[-1]
        self.fixture("F20", "addVehicle",
                     {"vehicleId": RESULT_VEHICLE_PEER, "vehicleTypeId": 3,
                      "edgeId": peer_edge, "laneId": peer_lane, "position": 20.0}, "添加车辆成功")
        for _ in range(RESULT_STEPS):
            self._send("simulationStep")

        # ---- RS1/RS2：响应串逐字 + 连接存活（AC1）
        self._exact("RS1", "showSimulationResult", {}, "显示仿真结果成功")
        alive = self._send("getSimulationTime")
        expect_time = f"{RESULT_STEPS * dt:.4f}"
        self._assert("RS2", "getSimulationTime(续活)",
                     f"`{expect_time}`：调用后连接仍活，且命令不动仿真时刻",
                     alive, alive == expect_time)

        after_first = _simfiles_snapshot(self.result_dir)
        first_new = sorted(set(after_first) - set(before))
        self.result_files.extend(self.result_dir / name for name in first_new)

        # ---- RS3–RS6：文件集合差分（AC2）
        self._assert("RS3", "showSimulationResult(文件差分)",
                     "恰 2 个新文件（1 个队列 + 1 个轨迹）",
                     f"new={first_new}", len(first_new) == 2)
        queue_name = next((n for n in first_new if _result_name_kind(n) == "Queue"), "")
        traj_name = next((n for n in first_new if _result_name_kind(n) == "Trajectory"), "")
        self._assert("RS4", "showSimulationResult(文件名)",
                     "恰一个 `^\\d{13}-simQueue\\.csv$` + 一个 `^\\d{13}-simTrajectory\\.csv$`",
                     f"{queue_name!r} / {traj_name!r}",
                     _result_name_kind(queue_name) == "Queue"
                     and _result_name_kind(traj_name) == "Trajectory")
        changed = sorted(n for n, size in before.items() if after_first.get(n) != size)
        self._assert("RS5", "showSimulationResult(既有文件)",
                     "调用前已存在的文件：名字与字节数全部不变（不覆盖任何用户产物）",
                     f"changed={changed}", not changed)
        q_size = after_first.get(queue_name, 0)
        t_size = after_first.get(traj_name, 0)
        q_floor = len(RESULT_QUEUE_HEADER.encode("utf-8")) + len(RESULT_CRLF)
        t_floor = len(RESULT_TRAJECTORY_HEADER.encode("utf-8")) + len(RESULT_CRLF)
        self._assert("RS6", "showSimulationResult(非空)",
                     f"队列 > {q_floor} B、轨迹 > {t_floor} B（表头之外还有数据行）",
                     f"queue={q_size} B / trajectory={t_size} B",
                     q_size > q_floor and t_size > t_floor)

        # ---- RS7–RS12：队列文件内容（AC3 前半）
        queue_raw = self._read_result_file(queue_name)
        queue_lines, queue_why = (([], f"队列文件读不到：{queue_name!r}") if queue_raw is None
                                  else _split_crlf(queue_raw))
        queue_cells = [line.split(",") for line in queue_lines[1:]] if not queue_why else []
        self.note(f"[result] 队列文件 {queue_name or '（缺失）'}："
                  f"{len(queue_lines)} 行 / {q_size} B")
        self._assert("RS7", "simQueue.csv(表头)",
                     f"首行逐字 `{RESULT_QUEUE_HEADER}`",
                     queue_why or (queue_lines[0] if queue_lines else ""),
                     not queue_why and bool(queue_lines) and queue_lines[0] == RESULT_QUEUE_HEADER)
        self._assert("RS8", "simQueue.csv(行数)",
                     f"{expect_queue_rows} 行（含表头）= 1 + {RESULT_STEPS} 步 × {len(lanes)} 车道",
                     f"{len(queue_lines)} 行" if not queue_why else queue_why,
                     not queue_why and len(queue_lines) == expect_queue_rows)
        self._queue_lane_sequence(queue_cells, lanes)
        self._queue_time_column(queue_cells, expected_times)
        self._queue_cell_forms(queue_cells)
        self._crlf_check("RS12", queue_name, "simQueue.csv(行尾)", queue_raw, len(queue_lines))

        # ---- RS13–RS18：轨迹文件内容（AC3 后半）
        traj_raw = self._read_result_file(traj_name)
        traj_lines, traj_why = (([], f"轨迹文件读不到：{traj_name!r}") if traj_raw is None
                                else _split_crlf(traj_raw))
        traj_cells = [line.split(",") for line in traj_lines[1:]] if not traj_why else []
        self.note(f"[result] 轨迹文件 {traj_name or '（缺失）'}："
                  f"{len(traj_lines)} 行 / {t_size} B")
        self._assert("RS13", "simTrajectory.csv(表头)",
                     f"首行逐字 `{RESULT_TRAJECTORY_HEADER}`",
                     traj_why or (traj_lines[0] if traj_lines else ""),
                     not traj_why and bool(traj_lines)
                     and traj_lines[0] == RESULT_TRAJECTORY_HEADER)
        self._crlf_check("RS14", traj_name, "simTrajectory.csv(行尾)", traj_raw, len(traj_lines))
        self._trajectory_cell_forms(traj_cells, traj_why)
        two_vehicles = (RESULT_VEHICLE, RESULT_VEHICLE_PEER)
        counts = {vid: sum(1 for c in traj_cells if len(c) > 1 and c[1] == vid)
                  for vid in two_vehicles}
        self._assert("RS16", "simTrajectory.csv(每步一行)",
                     f"两辆自造车各恰 {RESULT_STEPS} 行（每步一行）：{counts}",
                     f"{counts}" if not traj_why else traj_why,
                     not traj_why and all(n == RESULT_STEPS for n in counts.values()))
        r1_times = [c[0] for c in traj_cells if len(c) > 1 and c[1] == RESULT_VEHICLE]
        self._assert("RS17", f"simTrajectory.csv({RESULT_VEHICLE} 时刻)",
                     f"时刻序列 == {expected_times[0]} … {expected_times[-1]}（采样先后，不重排）",
                     f"{r1_times[:3]} … {r1_times[-3:]}" if r1_times else traj_why,
                     r1_times == expected_times)
        self._trajectory_groups(traj_cells, traj_why, len(two_vehicles))

        # ---- RS19–RS21：重复调用（AC4）
        self._exact("RS19", "showSimulationResult", {}, "显示仿真结果成功")
        after_second = _simfiles_snapshot(self.result_dir)
        second_new = sorted(set(after_second) - set(after_first))
        self.result_files.extend(self.result_dir / name for name in second_new)
        self._assert("RS20", "showSimulationResult(第二次)",
                     "又是 2 个新名字，且两次共 4 个名字互不相同（永不覆盖）",
                     f"second_new={second_new} distinct={len(set(first_new + second_new))}",
                     len(second_new) == 2 and len(set(first_new + second_new)) == 4)
        touched = sorted(n for n, size in after_first.items() if after_second.get(n) != size)
        self._assert("RS21", "首次两份文件(第二次之后)",
                     "第一次调用后的全部文件字节数不变（第二次没有覆盖任何名字）",
                     f"changed={touched}", not touched)

        # ---- RS22–RS24：空场景（AC5，`start` 后不步进 ⇒ 只有队列表头）
        self.fixture("F21", "start", {}, "开启仿真成功")
        self._exact("RS22", "showSimulationResult", {}, "显示仿真结果成功")
        after_empty = _simfiles_snapshot(self.result_dir)
        empty_new = sorted(set(after_empty) - set(after_second))
        self.result_files.extend(self.result_dir / name for name in empty_new)
        empty_queue = next((n for n in empty_new if _result_name_kind(n) == "Queue"), "")
        self._assert("RS23", "showSimulationResult(空场景文件)",
                     "只新增 1 个文件，且是队列文件（**没有** -simTrajectory.csv：不复刻 clear() 泄漏）",
                     f"new={empty_new}", len(empty_new) == 1 and bool(empty_queue))
        want_empty = (RESULT_QUEUE_HEADER + RESULT_CRLF).encode("utf-8")
        got_empty = self._read_result_file(empty_queue) or b""
        self._assert("RS24", "simQueue.csv(空场景字节)",
                     f"字节 == 表头 + CRLF（{len(want_empty)} B，仅表头、无数据行）",
                     f"{len(got_empty)} B {got_empty[:32]!r}", got_empty == want_empty)

        self.note(f"[result] 本节自产 {len(self.result_files)} 个文件"
                  f"（收尾按名精确删除）：{[p.name for p in self.result_files]}")

    def _read_result_file(self, name: str) -> bytes | None:
        """读一份结果文件的字节；`name` 为空或文件不在 ⇒ `None`（调用方据此判红并写明原因）。"""
        if not name:
            return None
        try:
            return (self.result_dir / name).read_bytes()
        except OSError:
            return None

    def _crlf_check(self, seq: str, name: str, func: str, raw: bytes | None,
                    line_count: int) -> None:
        """行尾判据：CRLF 计数 == 行数，且 `\\n` 计数与 CRLF 计数相等（= 没有裸 LF）。

        两个数分开断的理由：只看「行列数」看不出换行符（`split("\\n")` 也能切对），
        只看「有 CRLF」看不出「是否还混着裸 LF」。
        """
        crlf = raw.count(b"\r\n") if raw is not None else 0
        lf = raw.count(b"\n") if raw is not None else 0
        self._assert(seq, func,
                     f"CRLF 计数 == 行数 {line_count}，且 \\n 计数 == CRLF 计数（无裸 LF）",
                     f"{name or '（缺失）'}：crlf={crlf} lf={lf} 行数={line_count}",
                     raw is not None and crlf == line_count and lf == crlf)

    def _queue_lane_sequence(self, cells: list[list[str]],
                             lanes: list[tuple[int, int]]) -> None:
        """RS9：**每一步**的 `(路段, 车道)` 序列必须等于路网信控车道的升序表。

        这一条同时抓三件事：车道筛选（多/少车道）、行序（升序不是哈希序）、每步整块连续
        （9 行一组，不跨步交错）。期望值来自路网 XML，不是实现里的排序闭包。
        """
        seq, actual = False, ""
        width = len(lanes)
        if not cells:
            actual = "没有数据行"
        elif len(cells) % width:
            actual = f"数据行 {len(cells)} 不是 {width} 的整数倍（每步应整块 {width} 行）"
        else:
            groups = [cells[i: i + width] for i in range(0, len(cells), width)]
            try:
                pairs = [[(int(c[1]), int(c[2])) for c in group] for group in groups]
            except (IndexError, ValueError) as exc:
                actual = f"路段/车道列解析失败：{exc}"
            else:
                bad = next((i for i, got in enumerate(pairs) if got != lanes), None)
                seq = bad is None
                actual = (f"每步 {pairs[0]}（{len(pairs)} 步）" if seq
                          else f"第 {bad + 1} 步：{pairs[bad]} != {lanes}")
        self._assert("RS9", "simQueue.csv(每步车道序列)",
                     f"每一步都是 {lanes}（升序、整块 {width} 行、来自路网 XML 的 nodeId != 0）",
                     actual, seq)

    def _queue_time_column(self, cells: list[list[str]], expected: list[str]) -> None:
        """RS10：时刻列 —— 相邻不同值按出现顺序必须逐字等于 `0.1 … K*dt`。

        「相邻不同值」的算法等于同时要求「同一步的 9 行时刻相同」与「步与步升序」：
        若实现按时间全局重排，行序会与车道序列断言冲突（RS9）；若时刻口径错（步索引 0 起
        或墙钟），这里逐字不等。
        """
        times = [c[0] for c in cells if c]
        distinct = [t for i, t in enumerate(times) if i == 0 or times[i - 1] != t]
        self._assert("RS10", "simQueue.csv(时刻列)",
                     f"{len(expected)} 个时刻逐字 == {expected[0]} … {expected[-1]}",
                     f"{len(distinct)} 个：{distinct[:3]} … {distinct[-3:]}" if distinct else "无数据行",
                     distinct == expected)

    def _queue_cell_forms(self, cells: list[list[str]]) -> None:
        """RS11：队列每行的列形态 —— 4 列、路段/车道是**整数文本**、排队长度是 `N.0`。

        三条都是外部契约：整数列来自 `getEdgeId()` / `getLaneId()` 的 `int` 类型；
        `N.0` 来自「排队长度是 `floor(...)` 的 float」+ Java `Float.toString` 必带 `.0`
        （`spec.md` §4.5）。**不断「非 0」**：本路网 900 s 内排队长度恒 `0.0`
        （T-801-05 实测：没有 `speed < 0.1` 的车），断非 0 会变成断路网事实。
        """
        why = ""
        for index, row in enumerate(cells):
            if len(row) != 4:
                why = f"第 {index + 1} 行有 {len(row)} 列（应为 4）：{row}"
            elif not (re.fullmatch(r"\d+", row[1]) and re.fullmatch(r"\d+", row[2])):
                why = f"第 {index + 1} 行路段/车道不是整数文本：{row[1:3]}"
            elif not re.fullmatch(r"\d+\.0", row[3]):
                why = f"第 {index + 1} 行排队长度不是 `N.0` 形态：{row[3]!r}"
            if why:
                break
        self._assert("RS11", "simQueue.csv(列形态)",
                     "每行 4 列；路段/车道是整数文本；排队长度是 `N.0`（不非 0 断言）",
                     why or f"{len(cells)} 行全部合格（排队长度取值集 "
                            f"{sorted({r[3] for r in cells if len(r) > 3})[:3]}）",
                     not why and bool(cells))

    def _trajectory_cell_forms(self, cells: list[list[str]], why: str) -> None:
        """RS15：轨迹每行 7 列；`z` 恒 `0.0`；`simTime` 是带小数点的 float 文本。

        `z` 是最容易漂的一列：本实现取常量 0.0（原版 `new Point4D(x, y, 0.0, radian)`），
        写成车位里程（`v.pos`）时本断言当场红。
        """
        bad = why
        if not bad:
            for index, row in enumerate(cells):
                if len(row) != 7:
                    bad = f"第 {index + 1} 行有 {len(row)} 列（应为 7）：{row}"
                elif row[4] != "0.0":
                    bad = f"第 {index + 1} 行 z = {row[4]!r}（恒应为 `0.0`）"
                elif not re.fullmatch(r"\d+\.\d", row[0]):
                    bad = f"第 {index + 1} 行 simTime = {row[0]!r}（应为带小数点的 float 文本）"
                elif not row[1] or "," in row[1]:
                    bad = f"第 {index + 1} 行 vehicleId 异常：{row[1]!r}"
                if bad:
                    break
        self._assert("RS15", "simTrajectory.csv(列形态)",
                     "每行 7 列；z 恒 `0.0`；simTime 是带小数点的 float 文本",
                     bad or f"{len(cells)} 行全部合格", not bad and bool(cells))

    def _trajectory_groups(self, cells: list[list[str]], why: str, min_groups: int) -> None:
        """RS18：同一 `vehicleId` 的行**连续**，且首次出现顺序 == 字节序升序（字典序分组）。

        两半各抓一类变异：按 `simTime` 全局排序会让同一辆车的行与别人的行交错（连续性红）；
        用 `HashMap` 遍历序（原版的实际形态）会让首现序不是字典序（顺序红）。

        **`min_groups` 是判别力的前提**：只有一组时「字典序」与「逆序」观测上不可区分
        （本节第一版正是这样被 `iter().rev()` 突变活下来），所以组数必须 ≥ 2 才允许判绿。
        """
        ids = [c[1] for c in cells if len(c) > 1]
        order: list[str] = []
        seen: set[str] = set()
        contiguous = True
        for index, vid in enumerate(ids):
            if index and ids[index - 1] == vid:
                continue
            if vid in seen:
                contiguous = False
                break
            seen.add(vid)
            order.append(vid)
        ordered = order == sorted(order, key=lambda s: s.encode("utf-8"))
        actual = why or (f"continuity={'ok' if contiguous else '交错'} "
                         f"order={order[:6]}{'…' if len(order) > 6 else ''} "
                         f"lexicographic={'ok' if ordered else '不符'}")
        self._assert("RS18", "simTrajectory.csv(分组)",
                     f"同一 vehicleId 的行连续、首现序 == 字节序升序（字典序分组，不是时间序），"
                     f"且组数 ≥ {min_groups}（单组时该判据无判别力）",
                     actual,
                     not why and contiguous and ordered and len(order) >= min_groups)

    def cleanup_result_files(self) -> None:
        """删掉 result 节**自己**产生的文件（按节内记下的名字精确删除）。

        为什么不删整个目录：`C:\\simfiles\\` 里还有 6 个原版探针产物（用户证据）。
        为什么在这里而不是节内：节内异常（环境前置失败）时也要清理，所以由 `main` 的
        `finally` 无条件调用一次。

        删除范围按**名字**精确限定在 [`Smoke.result_files`]（本节自产的那些）⇒ 换成 `--result-dir` 注入的目录后依然不会删到用户在该目录里的既有产物（票 26 AC5）。
        """
        removed: list[str] = []
        failed: list[str] = []
        for path in self.result_files:
            try:
                path.unlink()
                removed.append(path.name)
            except FileNotFoundError:
                continue
            except OSError as exc:
                failed.append(f"{path.name}: {exc}")
        line = (f"[cleanup] result 节：按名删除自产文件 {len(removed)} 个"
                f"{'（' + '、'.join(removed) + '）' if removed else ''}；失败 {len(failed)} 个")
        print(line)
        self.lines.append(line)
        for item in failed:
            print(f"          {item}")
        left = len(_simfiles_snapshot(self.result_dir))
        line2 = (f"[cleanup] result 节：{self.result_dir} 现存 {left} 个文件"
                 f"（其它产物不在本节删除范围内）")
        print(line2)
        self.lines.append(line2)

    # ---------------------------------------------------------------- 报告
    def report(self) -> int:
        """打印逐条表与结论、落日志，返回退出码（0 全绿 / 1 有失败）。

        汇总段**不再手抄各节项数**（TD-76）：每节项数由 [`Smoke._section_rows`] 用
        `len(self.checks)` 的增量算出，并额外打印「分节之和 == 总」的一行自校验 ——
        于是「总数」与「分节明细」永远是同一份事实，加删断言时不会出现旧版那种
        「分项之和 ≠ 总数」的失真说明。
        """
        failed = [c for c in self.checks if not c.ok]
        self.note("")
        if failed:
            self.note("================ 失败详情（命令 / 期望 / 实际） ================")
            for c in failed:
                self.note(f"命令：{c.seq} {c.func}")
                self.note(f"期望：{c.expected}")
                self.note(f"实际：{c.actual}")
                self.note("-" * 70)
        total, passed = len(self.checks), len(self.checks) - len(failed)
        self.note("================ 汇总 ================")
        self.note(f"通过 {passed}/{total}（各节项数见下方分节表，均由运行期 len(checks) 计数）")
        rows = self._section_rows()
        for name, count in rows:
            if count:  # 空分组（例如没跑的节）不占一行
                self.note(f"  {name}：{count} 项")
        section_sum = sum(count for _, count in rows)
        self.note(f"分节之和 {section_sum} == 总 {total}："
                  f"{'一致' if section_sum == total else '不一致（有断言未分组）'}")
        self.note(self.counts_line(total))
        self.note("ALL GREEN" if not failed else f"FAILED {self.fail_count()}")
        self.write_log()
        return EXIT_OK if not failed else EXIT_FAILED

    def counts_line(self, total: int) -> str:
        """「旧 + 新增 = 总」三计数（AC6）：三个数都在运行期算，不把 112 写死在代码里。

        `legacy_count` 由 [`Smoke.mark_legacy_boundary`] 在 detector 节之前记下；
        万一没记（例如只跑了 detector 节），旧数按总数兜底并明确标注，不静默算成 0。

        `total` 入参只用于**交叉校验**：总数以 `len(self.checks)` 为准，若调用方传了一个
        手抄/派生错的数，行尾会当场显示不一致（TD-76 的教训就是「另一个真相源」）。
        """
        counted = len(self.checks)
        if self.legacy_count is None:
            return f"计数：旧（未分段统计）+ 新增 {counted} = 总 {counted}（total 入参 {total}）"
        added = counted - self.legacy_count
        line = (f"计数：旧 {self.legacy_count}（车辆 + signal + road 三节，运行期计数）"
                f" + 新增 {added}（detector T-417 + obstacle T-501d + people/nmv T-601d2"
                f" + result T-801-06）"
                f" = 总 {counted}")
        if total != counted:
            line += f"（⚠ total 入参 {total} ≠ len(checks) {counted}）"
        return line

    def write_log(self) -> None:
        """把整段输出落日志（失败也落，便于定位）。"""
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


def _port_arg(text: str) -> int:
    """`--port` 校验：必须是 1..65535 的整数（超范围由 argparse 以退出码 2 拒绝）。"""
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"端口必须是整数：{text!r}")
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f"端口必须在 1..65535：{value}")
    return value


def _dt_arg(text: str) -> float:
    """`--dt` 校验：必须是**正**的有限浮点（0 或负数会让仿真步长失去意义）。"""
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"步长必须是数字：{text!r}")
    if not (value > 0.0 and value != float("inf")):
        raise argparse.ArgumentTypeError(f"步长必须为正有限值：{value}")
    return value


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    """命令行参数（默认值指向真实路网与 release exe，但都不是唯一选项）。"""
    ap = argparse.ArgumentParser(
        description="M1 车辆实体族 23 条 socket 命令的协议冒烟（真 socket，自起自停）。",
        epilog="退出码：0 全绿 / 1 有断言失败 / 2 环境或启动失败。",
    )
    ap.add_argument(
        "--net",
        default=r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml",
        help="路网 XML 路径（默认 ramp_merge_2_zadao_highM.xml）",
    )
    ap.add_argument("--port", type=_port_arg, default=7033,
                    help="服务端口（默认 7033，避开原版 7000 与端到端脚本 7021）")
    ap.add_argument(
        "--net-dcp", default="",
        help=f"detector 节第二实例的路网（默认 <repo>/{DEFAULT_DCP_NET}，含 3 个采集点）；"
             "缺文件即 exit 2，不静默跳过该节",
    )
    ap.add_argument("--port-dcp", type=_port_arg, default=DEFAULT_DCP_PORT,
                    help=f"detector 节第二实例的端口（默认 {DEFAULT_DCP_PORT}，与 --port 分开）")
    ap.add_argument("--dt", type=_dt_arg, default=0.1, help="仿真步长（默认 0.1）")
    ap.add_argument("--exe", default="",
                    help="服务端可执行文件（默认 <repo>/target/release/liikesim-rs.exe）")
    ap.add_argument("--log", default="", help="日志路径（默认 <repo>/runs/m1_smoke.log）")
    ap.add_argument(
        "--result-dir", default="",
        help=f"结果文件落盘根（默认 {DEFAULT_RESULT_DIR}，spec §4.6 的生产路径）；传了就同时注入服务端的 `serve --result-dir` 并让 result 节读该目录 —— 并发跑多个冒烟进程时各用各的目录；该目录不可创建/不可写即 exit 2",
    )
    ap.add_argument("--keep-port", action="store_true",
                    help="调试用：结束时**不**杀服务进程（打印 PID）；默认必杀并复核端口释放")
    return ap.parse_args(argv)


def _tail(path: Path, count: int = 8) -> list[str]:
    """读文件尾部若干行（服务端输出留证用；文件不存在时返回空）。"""
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-count:]
    except OSError as exc:
        return [f"读取 {path} 失败: {exc}"]


def _stop_instance(proc: subprocess.Popen[str], client: ProtoSocket | None, port: int,
                   label: str) -> tuple[bool, list[str], list[str]]:
    """停一个服务实例并复核端口释放（先杀进程再关客户端，避免客户端侧留 `TIME_WAIT`）。

    返回 `(端口是否释放, 占用行, 字面命中行)`。判据只看**本地地址列的非 `TIME_WAIT` 行**
    （[`_wait_port_free`] 的内部口径）——「`netstat` 里还能看到这个端口号」**不等于**被占用：
    拆链残留会把端口列在远端地址列，那正是票面 T-417 提醒的假红来源。

    第一实例与第二实例共用这一个收尾函数：两条路径都必须「杀进程 → 等释放 → 打印结论」，
    分开写就会漂移（一处改了判据、另一处没改，等于没有门禁）。
    """
    _kill_tree(proc.pid)
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        proc.kill()
    if client is not None:
        client.close()
    released, busy_lines, any_lines = _wait_port_free(port)
    print(f"[cleanup] {label}：taskkill /F /T /PID {proc.pid} 已执行；"
          f"netstat 复核本地端口 {port}：{'已释放' if released else '仍被占用'}")
    if any_lines:
        print(f"[cleanup] {label}：netstat 字面命中 {len(any_lines)} 行"
              f"（远端地址列残留不计占用）：")
        for line in any_lines:
            print(f"          {line}")
    if not released:
        for line in busy_lines:
            print(f"          {line}")
    return released, busy_lines, any_lines


def main(argv: list[str] | None = None) -> int:
    """入口：预检 → 起第一实例跑既有三节 + detector 空表侧 → 串行重启起第二实例跑
    detector 带采集点侧 → obstacle / people / nmv / result 四节（同一第二实例、同一连接）
    → 收尾（两个实例各杀一次 + 两个端口各复核一次 + 删掉 result 节自产文件）→ 退出码。
    """
    args = _parse_args(argv)
    root = _repo_root()
    exe = Path(args.exe) if args.exe else root / "target" / "release" / "liikesim-rs.exe"
    net = Path(args.net)
    net_dcp = Path(args.net_dcp) if args.net_dcp else root / DEFAULT_DCP_NET
    log_path = Path(args.log) if args.log else root / "runs" / "m1_smoke.log"
    # 结果文件落盘根（TD-96 / 票 26）：`--result-dir` 缺省 = 生产默认值。**一个值喂三处**（Smoke 断言、两个服务端的 `--result-dir`、收尾清理）⇒ 不可能出现「服务端写 A、断言读 B」的半途不一致。
    result_dir = Path(args.result_dir) if args.result_dir else DEFAULT_RESULT_DIR
    server_log = _server_log_path(log_path)
    # 第二实例的服务端输出另起一份：两个实例的启停日志必须各自可读（证据要求留两份尾部）。
    server_log_dcp = server_log.with_name(f"{server_log.stem}_dcp{server_log.suffix}")

    if not exe.exists():
        print(f"[env] 找不到服务端可执行文件：{exe}\n      先 cargo build --release，或用 --exe 指定。",
              file=sys.stderr)
        return EXIT_ENV
    if not net.exists():
        print(f"[env] 找不到路网文件：{net}", file=sys.stderr)
        return EXIT_ENV
    if not net_dcp.exists():
        # AC6：缺文件必须 exit 2 + 明确原因，**不得**静默跳过 detector 带采集点侧
        #（静默跳过会让「detector 节能跑」变成假象：空表侧仍会绿）。
        print(f"[env] 找不到 detector 节第二实例的路网文件：{net_dcp}\n"
              f"      （--net-dcp 默认指向 <repo>/{DEFAULT_DCP_NET}，由 T-416 入库；"
              f"detector 带采集点侧不可跳过）", file=sys.stderr)
        return EXIT_ENV
    if args.port == args.port_dcp:
        # 两个实例串行起停，但第二实例**必须**有自己的端口：否则第一实例的拆链残留会卡住重连。
        print(f"[env] --port 与 --port-dcp 必须是两个不同端口（当前都是 {args.port}）", file=sys.stderr)
        return EXIT_ENV
    problem = _probe_result_dir(result_dir)
    if problem:
        # AC6：result 节的环境前置**不静默**。放在最前面判，是为了不白跑一遍两个服务实例；
        # 判据本身与节内开工处共用同一个 `_probe_result_dir`（一处实现，两条路径都拦）。
        print(f"[env] result 节的环境前置不满足：{problem}\n"
              f"      （{result_dir} 是本次运行的结果文件落盘根：缺省为 spec §4.6 的"
              f" {DEFAULT_RESULT_DIR}，可用 --result-dir 覆盖；"
              f"修好后重跑 —— 不得带着少掉的断言通过）", file=sys.stderr)
        return EXIT_ENV
    for port, flag in ((args.port, "--port"), (args.port_dcp, "--port-dcp")):
        busy = _port_in_use(port)
        if busy:
            print(f"[env] 端口 {port}（{flag}）已被占用（换端口，或先停掉占用进程）：", file=sys.stderr)
            for line in busy:
                print(f"      {line}", file=sys.stderr)
            return EXIT_ENV
    for port, flag in ((args.port, "--port"), (args.port_dcp, "--port-dcp")):
        if not _wait_port_bindable(port):
            print(f"[env] 端口 {port}（{flag}）处于 TIME_WAIT 残留状态，重试后再跑一次。",
                  file=sys.stderr)
            return EXIT_ENV

    print("=" * 78)
    print("T-109 协议冒烟：23 条车辆命令 + 5 条负例（真 socket）")
    print("          + T-211 signal 节：7 条信号命令 + 17 条负例 + D3 续活断言")
    print("          + T-417 detector：4 条检测器命令 × 2 种路网构型（两个服务实例）")
    print("          + T-501d obstacle 节：2 条障碍物命令（接在 detector 带采集点侧之后，同一实例）")
    print("          + T-601d2 people 节：行人族 5 条（pending 四步 / 四属性数值 / 段序 / D3 续活）")
    print("          + T-601d2 nmv 节：非机动车族 5 条退化应答 + 6 种参数错 + 逐条 D3 续活")
    print("          + T-801-06 result 节：showSimulationResult 响应串 + 连接存活"
          " + 结果目录文件副作用（真进程 / 真磁盘）")
    print(f"exe={exe}")
    print(f"net={net}")
    print(f"port={args.port}  dt={args.dt}  log={log_path}")
    print(f"net-dcp={net_dcp}")
    print(f"port-dcp={args.port_dcp}  log-dcp={server_log_dcp.name}")
    print(f"result-dir={result_dir}"
          f"{'（默认值，未传 --result-dir）' if not args.result_dir else '（--result-dir 注入）'}")
    print("=" * 78)
    dropped = sorted(k for k in os.environ if k.startswith("LS_"))
    if dropped:
        print(f"[env] 已剔除继承的开关环境变量：{dropped}（验默认构建行为）")

    server_log.parent.mkdir(parents=True, exist_ok=True)
    sink = open(server_log, "w", encoding="utf-8")  # noqa: SIM115 - 需跨越整个 run 生命周期
    sink_dcp = open(server_log_dcp, "w", encoding="utf-8")  # noqa: SIM115 - 同上（第二实例）
    proc: subprocess.Popen[str] | None = _start_server(exe, net, args.port, args.dt, sink,
                                                      result_dir)
    proc_dcp: subprocess.Popen[str] | None = None
    client: ProtoSocket | None = None
    client_dcp: ProtoSocket | None = None
    smoke: Smoke | None = None
    exit_code = EXIT_ENV
    try:
        client = _connect(args.port)
        smoke = Smoke(client, log_path, result_dir)
        # 分节统计（TD-76）：每组起点在这里登记，项数在 report() 里由 len(checks) 之差算出。
        smoke.begin_section("车辆族 T-109（命令 + 后置断言 + 负例）")
        fx = smoke.prepare()
        smoke.run_commands(fx)
        smoke.run_negatives(fx)
        smoke.begin_section("signal 节 T-211（命令 + 负例 + D3 续活）")
        smoke.run_signals()
        smoke.begin_section("road 节 T-307（命令 + 写/读/复原/读 + 负例/契约项）")
        smoke.run_roads()
        # 隔离性守卫是 **signal 侧**的断言（S14），但必须先跑完 road 节（更多状态扰动 ⇒
        # 隔离性证据更强）⇒ 它自成一组，报告里不被算进 road 节。
        smoke.begin_section("signal 隔离性守卫 S14（road 节之后复核车辆命令未受影响）")
        smoke.run_post_signal_vehicle_probe()

        # ---- T-417 detector 节 · 空表侧（沿用第一实例：默认路网零采集点）
        smoke.begin_section("detector 节 T-417（空表侧 + 带采集点侧 + 负例 + D3 续活）")
        smoke.mark_legacy_boundary()
        smoke.run_detector_empty()

        # ---- T-417 重启协议：停第一实例 → 复核端口释放 → 换网起第二实例（独立端口）→ 重连
        # 串行两次起停（**不并行两个服务**）：第二实例用独立端口，故第一实例端口的拆链残留
        # 不会卡住重连；但第一实例仍必须真的停下（否则收尾的「无残留进程」判据失效）。
        print(f"[restart] 停第一实例（端口 {args.port}）→ 起第二实例（端口 {args.port_dcp}）")
        smoke.note(f"[restart] 停第一实例（端口 {args.port}）→ 起第二实例（端口 {args.port_dcp}，"
                   f"net={net_dcp.name}）")
        released1, _busy1, _any1 = _stop_instance(proc, client, args.port, "第一实例")
        proc, client = None, None
        smoke.note(f"[restart] 第一实例已停；端口 {args.port} "
                   f"{'已释放' if released1 else '仍被占用（第二实例用独立端口，继续）'}")
        if not released1:
            smoke.note(f"[restart] 警告：{args.port} 未在等待窗口内释放 —— 收尾会再判一次（AC7）")

        proc_dcp = _start_server(exe, net_dcp, args.port_dcp, args.dt, sink_dcp, result_dir)
        client_dcp = _connect(args.port_dcp)
        smoke.use_client(client_dcp,
                         f"第二实例（pid={proc_dcp.pid}，端口 {args.port_dcp}，net={net_dcp.name}）")
        smoke.run_detector_dcp()
        # ---- T-501d obstacle 节：同一第二实例、同一连接，**先 start 一次**清空障碍物
        # 表 + 复位形状种子（`start` 等价 `reset()`），再按「加 → 读 → 再加 → 再读」断言。
        # 不新增第三实例：本族命令不依赖路网内容（票面「高不确定点 1」）。
        smoke.begin_section("obstacle 节 T-501d（命令 + 负例 + D3 续活）")
        smoke.run_obstacles()
        # ---- T-601d2 两节：同一第二实例、同一连接（people 表在 obstacle 的 start 后为空）
        smoke.begin_section("people 节 T-601d2（命令 + pending 四步 + 段序 + D3 续活）")
        smoke.run_people()
        smoke.begin_section("nmv 节 T-601d2（退化命令 + 参数错 + 逐条 D3 续活）")
        smoke.run_nmv()
        # ---- T-801-06 result 节：**最后**一个动作是 `start`（空场景），故它必须排在末尾
        #      —— 之前各节的断言都已跑完，本节的复位不会污染任何人（票面 AC8）。
        smoke.begin_section("result 节 T-801-06（showSimulationResult + 文件副作用）")
        smoke.run_result(net_dcp, args.dt)
        exit_code = smoke.report()
    except (RuntimeError, ConnectionError, OSError) as exc:
        print(f"[env] 冒烟中止：{exc}", file=sys.stderr)
        if smoke is not None:
            smoke.note(f"[env] 冒烟中止：{exc}")
            smoke.write_log()
        exit_code = EXIT_ENV
    finally:
        if smoke is not None:
            # 清理纪律：只删 result 节自己记下的名字（目录里还有用户的原版探针产物）。
            # 放在 finally 里，是因为「环境前置失败 / 断言中止」两条路径也必须清场。
            smoke.cleanup_result_files()
        if args.keep_port:
            for c in (client, client_dcp):
                if c is not None:
                    c.close()
            for label, handled, port in (("第二实例", proc_dcp, args.port_dcp),
                                         ("第一实例", proc, args.port)):
                if handled is not None:
                    print(f"[cleanup] --keep-port：保留{label} PID={handled.pid}"
                          f"（端口 {port} 未复核）")
        else:
            # 先杀进程再关客户端：进程被 /F 结束会让连接直接 RST，客户端侧不留 TIME_WAIT
            # （否则 `netstat -ano | findstr <port>` 会一直看到「远端地址=本端口」的回收残留）。
            # 两个实例各收一次（异常路径下第一实例可能还活着）；判据是**两个端口都无 LISTENING**。
            for label, handled, conn, port in (("第二实例", proc_dcp, client_dcp, args.port_dcp),
                                               ("第一实例", proc, client, args.port)):
                if handled is None:
                    if conn is not None:
                        conn.close()
                    continue
                released, _busy_lines, any_lines = _stop_instance(handled, conn, port, label)
                if smoke is not None:
                    smoke.note(f"[cleanup] {label} pid={handled.pid} killed；本地端口 {port} "
                               f"{'已释放' if released else '仍被占用'}；"
                               f"字面命中 {len(any_lines)} 行")
                if not released and exit_code == EXIT_OK:
                    exit_code = EXIT_FAILED
            if smoke is not None:
                smoke.write_log()
        sink.close()
        sink_dcp.close()

    for label, path in (("第一实例", server_log), ("第二实例（detector 节）", server_log_dcp)):
        tail = _tail(path)
        if tail:
            print(f"[server] {label}输出尾部（{path.name}）：")
            for line in tail:
                print(f"          {line}")
            if smoke is not None:
                smoke.lines.extend(f"[server/{path.name}] {ln}" for ln in tail)
                smoke.write_log()

    print(f"[exit] {exit_code}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
