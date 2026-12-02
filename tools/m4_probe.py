#!/usr/bin/env python
"""m4_probe.py —— 对**原版** LiikeSim socket 探 M4 检测器族 4 条命令的真实语义。

为什么需要这个工具
------------------
反编译给出两条互相矛盾的边界口径与两张分叉的 map：

1. `UpdateVehicleLocation.updateTransectAndDataCapture`（活路径 `:439`）用
   `location >= start && location < end` —— **半开 [start, end)**；
2. `DataCapture.dataCapture`（**零调用点**，`:57`）用
   `preTravelPos < location && newTravelPos >= location` —— **开闭 (start, end]**。

且四个命令分属两张 map：
   - `getDataCaptureIdList` / `getSingleDataCaptureInfo` 读 `Director.dataCapturePointIdMap`
   - `getMultipleDataCapturesInfo` / `getAllDataCapturesInfo` 读
     `DataCapture.vehicleSpeedDataCaptureHashMap`（只在**零调用点**的
     `initDataCapturePoint` 里填过 ⇒ 反编译语义下**恒空**）

⇒ 后两条命令在反编译语义下是**常数退化**（永远报错 / 永远 `{}`）。
这是「必须用原版 jar 裁决」的典型：静态分析能定调用链，定不了运行时是否真的恒空。

本工具做什么
------------
1. 起原版 jar（沿用 `orig_socket_traj.launch_orig` 的起停规程）；
2. `start` 用**默认路网** → 探 4 条命令在「无采集点」下的基线响应；
3. `start` 再起一次带**构造的 dataCapturePoints 段**的路网 → 探「有采集点」下的真实语义
   （含 `interval` 边界：0 / 负数 / 大于当前时间 / 正常值）；
4. 逐步 `simulationStep` 并每步查哨兵，观察 `vehicleNumber` / `vehicleAverageSpeed` 是否随仿真推进变化
   —— 这一条直接裁决「采样到底有没有发生」。

用法
----
    python tools/m4_probe.py            # 起 jar → 采集 → 落盘 → 杀 java
    python tools/m4_probe.py --attach   # 连已在跑的原版（端口 7000）

输出
----
`.scratch/m4-datacapture/evidence/orig_m4_probe.json`（原始响应逐条留档）
`.scratch/m4-datacapture/evidence/orig_m4_probe.md`（人读摘要）

退出码：0 = 采集完成；3 = 原版不可用；1 = 未预期异常。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import traceback
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import orig_cmd_probe as ocp
import orig_socket_traj as ost

__all__ = ["main"]

OUT_DIR = os.path.join(".scratch", "m4-datacapture", "evidence")
DEFAULT_NET = ocp.DEFAULT_NET

#: 构造的采集点路网：在默认路网里**插入** `<dataCapturePoints>` 段。
#: 选 roadNo=1（laneNum=2, length=209.24）、lane 1，位置 50.0 / 150.0 两个点。
#: 位置必须落在 [0, length) 内，且 `location < length` 才能被 `[start,end)` 命中。
DCP_SECTION = (
    "<dataCapturePoints>"
    '<capturePoint roadNo="1" laneNo="1" dcNo="7" dcName="测试采集点7" '
    'location="50.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="1" dcNo="8" dcName="测试采集点8" '
    'location="150.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="2" dcNo="9" dcName="测试采集点9" '
    'location="100.0" nodeId="1"/>'
    "</dataCapturePoints>"
)

#: 稀疏 dcNo 专用路网：探 `getDataCaptureIdList` 的返回顺序到底是
#: **插入序**、**数值序**、还是 **Java `HashMap` 桶序**（Integer.hashCode = 值，
#: ⇒ 小值恰好等于数值序，容易被误判为「已排序」）。故意用 30 / 5 / 7 三个非单调值。
DCP_SECTION_SPARSE = (
    "<dataCapturePoints>"
    '<capturePoint roadNo="1" laneNo="1" dcNo="30" dcName="稀疏30" location="40.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="1" dcNo="5" dcName="稀疏5" location="80.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="1" dcNo="7" dcName="稀疏7" location="20.0" nodeId="1"/>'
    "</dataCapturePoints>"
)

#: 桶序交叉样本：dcNo 17 与 5 两种**插入序**。
#: 目的：证明 `getDataCaptureIdList` 的返回序**取决插入序**（同桶内按插入序），
#: 而非「排序」或「与插入序无关」——两者都在这对样本里被区分开。
DCP_SECTION_17_5 = (
    "<dataCapturePoints>"
    '<capturePoint roadNo="1" laneNo="1" dcNo="17" dcName="交叉17先" location="30.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="1" dcNo="5" dcName="交叉5后" location="70.0" nodeId="1"/>'
    "</dataCapturePoints>"
)
DCP_SECTION_5_17 = (
    "<dataCapturePoints>"
    '<capturePoint roadNo="1" laneNo="1" dcNo="5" dcName="交叉5先" location="70.0" nodeId="1"/>'
    '<capturePoint roadNo="1" laneNo="1" dcNo="17" dcName="交叉17后" location="30.0" nodeId="1"/>'
    "</dataCapturePoints>"
)

ATTRS4 = ["edgeId", "laneId", "vehicleNumber", "vehicleAverageSpeed"]


# --------------------------------------------------------------------------- 路网构造
def build_net_with_dcp(src: str, dst: str, section: str = DCP_SECTION) -> str:
    """把 `<dataCapturePoints>` 段插到默认路网 `</root>` 之前，**base64 包装后**写到 dst。

    原版 `start` 只吃 base64 包装的 .xml（实测：直接给明文得 `开启仿真失败：加载路网失败`）。
    `src` 是**已解码明文**的模板（`runs/highM_decoded.xml`）。
    """
    import base64

    with open(src, encoding="utf-8") as f:
        xml = f.read()
    if "dataCapturePoints" not in xml:
        if "</root>" not in xml:
            raise RuntimeError(f"路网模板里找不到 </root>：{src}")
        xml = xml.replace("</root>", section + "</root>")
    wrapped = base64.b64encode(xml.encode("utf-8")).decode("ascii")
    with open(dst, "w", encoding="ascii") as f:
        f.write(wrapped)
    return dst


# --------------------------------------------------------------------------- 采集
def _safe_call(sim, fn: str, params: dict | None = None) -> dict[str, Any]:
    """调一条命令，把响应与异常都收进 dict（不让单条失败中断整轮）。"""
    try:
        raw = sim.call(fn, params)
        return {"function": fn, "params": params, "raw": raw, "error": None}
    except Exception as exc:  # noqa: BLE001 —— 探针要把异常原样留档
        return {"function": fn, "params": params, "raw": None, "error": repr(exc)}


def probe_baseline(sim, log: list) -> None:
    """无采集点路网上的基线响应。"""
    log.append({"phase": "baseline_no_dcp", "calls": [
        _safe_call(sim, "getDataCaptureIdList"),
        _safe_call(sim, "getAllDataCapturesInfo", {"interval": 5, "attributes": ATTRS4}),
        _safe_call(sim, "getSingleDataCaptureInfo",
                   {"dataCaptureId": 7, "interval": 5, "attributes": ATTRS4}),
        _safe_call(sim, "getMultipleDataCapturesInfo",
                   {"dataCaptureIdList": [7, 8], "interval": 5, "attributes": ATTRS4}),
    ]})


def probe_with_dcp(sim, log: list, steps: int) -> None:
    """有采集点路网：先看静态读取，再推进仿真看是否真的采样。"""
    phase: dict[str, Any] = {"phase": "with_dcp", "calls": [], "timeline": []}
    phase["calls"] += [
        _safe_call(sim, "getDataCaptureIdList"),
        _safe_call(sim, "getAllDataCapturesInfo", {"interval": 1, "attributes": ATTRS4}),
    ]
    for dc in (7, 8, 9):
        phase["calls"].append(_safe_call(
            sim, "getSingleDataCaptureInfo",
            {"dataCaptureId": dc, "interval": 1, "attributes": ATTRS4}))
    # interval 边界（此时 time 还很小）
    for iv in (0, -1, 1, 999999):
        phase["calls"].append(_safe_call(
            sim, "getSingleDataCaptureInfo",
            {"dataCaptureId": 7, "interval": iv, "attributes": ATTRS4}))
    phase["calls"].append(_safe_call(
        sim, "getMultipleDataCapturesInfo",
        {"dataCaptureIdList": [7, 8], "interval": 1, "attributes": ATTRS4}))
    phase["calls"].append(_safe_call(
        sim, "getMultipleDataCapturesInfo",
        {"dataCaptureIdList": [7, 999], "interval": 1, "attributes": ATTRS4}))
    # 属性校验
    phase["calls"].append(_safe_call(
        sim, "getSingleDataCaptureInfo",
        {"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", "nope"]}))
    phase["calls"].append(_safe_call(
        sim, "getSingleDataCaptureInfo",
        {"dataCaptureId": 7, "interval": 1, "attributes": "edgeId"}))

    # 属性子集 / 顺序：结果 map 是 `HashMap<String,Object>` ⇒ 序列化顺序应为**哈希桶序**，
    # 与请求顺序无关。用两个互为逆序的子集交叉验证。
    # 注意：`vehicleNumber`/`vehicleAverageSpeed` 会先跑 interval 校验，
    # 时间还没走起来时必须先用**不含这两项**的子集，否则只能看到报错串。
    for attrs in (["edgeId", "laneId"], ["laneId", "edgeId"],
                  ["vehicleNumber", "laneId"], ["laneId", "vehicleNumber"],
                  ["vehicleAverageSpeed", "edgeId"], ["edgeId"], []):
        phase["calls"].append(_safe_call(
            sim, "getSingleDataCaptureInfo",
            {"dataCaptureId": 7, "interval": 1, "attributes": attrs}))

    # 推进仿真：每 N 步记录一次时间与采集点读数
    for i in range(steps):
        try:
            sim.call("simulationStep")
        except Exception as exc:  # noqa: BLE001
            phase["timeline"].append({"step": i, "step_error": repr(exc)})
            break
        sentinel = _safe_call(sim, "getEdgeIdList")
        if sentinel["raw"] in ("[]", "[]\n"):
            phase["timeline"].append(
                {"step": i, "scene_reset": True, "sentinel": sentinel["raw"]})
            break
        if i % 20 == 0 or i == steps - 1:
            t = _safe_call(sim, "getSimulationTime")
            row: dict[str, Any] = {"step": i, "time": t["raw"]}
            for dc in (7, 8, 9):
                row[f"dc{dc}"] = _safe_call(
                    sim, "getSingleDataCaptureInfo",
                    {"dataCaptureId": dc, "interval": 1, "attributes": ATTRS4})["raw"]
            phase["timeline"].append(row)

    # 推进结束后做 interval 扫描（此时 time 已足够大，interval 不会被「大于当前时间」拦）
    phase["interval_sweep"] = []
    tfinal = _safe_call(sim, "getSimulationTime")
    phase["interval_sweep"].append({"time": tfinal["raw"]})
    for iv in (1, 2, 3, 5, 10, 30):
        entry: dict[str, Any] = {"interval": iv}
        for dc in (7, 8, 9):
            entry[f"dc{dc}"] = _safe_call(
                sim, "getSingleDataCaptureInfo",
                {"dataCaptureId": dc, "interval": iv, "attributes": ATTRS4})["raw"]
        phase["interval_sweep"].append(entry)
    phase["interval_sweep"].append({
        "all": _safe_call(sim, "getAllDataCapturesInfo",
                          {"interval": 5, "attributes": ATTRS4})["raw"]})
    # 时间够大后重测属性子集顺序（此时 vehicleNumber/AverageSpeed 不再被 interval 拦）
    for attrs in (["vehicleNumber", "laneId"], ["laneId", "vehicleNumber"],
                  ["vehicleAverageSpeed", "edgeId"], ["vehicleNumber"], []):
        phase["interval_sweep"].append({"attrs_order": attrs, "raw": _safe_call(
            sim, "getSingleDataCaptureInfo",
            {"dataCaptureId": 9, "interval": 30, "attributes": attrs})["raw"]})

    # F4/F5/F6 逐条实测（反编译说会 
    # 走这些分支，但未跑过原版 ⇒ 不测就会伪装成已定事实）
    phase["edge_cases"] = []
    for fn, params in (
        # F4：空列表 → fail 为空 → 应返回 {}，不报错
        ("getMultipleDataCapturesInfo",
         {"dataCaptureIdList": [], "interval": 1, "attributes": ATTRS4}),
        # F6：非列表类型
        ("getMultipleDataCapturesInfo",
         {"dataCaptureIdList": "7", "interval": 1, "attributes": ATTRS4}),
        # F6：含非数字
        ("getMultipleDataCapturesInfo",
         {"dataCaptureIdList": ["a"], "interval": 1, "attributes": ATTRS4}),
        # F5：getAll 的 interval=0（循环前零校验）
        ("getAllDataCapturesInfo", {"interval": 0, "attributes": ATTRS4}),
        # F5：getAll 的 attributes 非列表
        ("getAllDataCapturesInfo", {"interval": 5, "attributes": "edgeId"}),
        # getSingle 的 id 不存在 + 坏 interval，谁先报？
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 999, "interval": -5, "attributes": ATTRS4}),
        # getSingle 的 id 存在 + attributes 非列表 + 坏 interval，谁先报？
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 7, "interval": -5, "attributes": "edgeId"}),
        # getSingle 的 attributes 含非字符串（CONSENSUS SC1-③，未实测过）
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 7, "interval": 1, "attributes": [7]}),
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 7, "interval": 1, "attributes": ["edgeId", 7]}),
        # SC1③ 的**判别样本**（plan-tickets R-c）：统计属性在前 + 非字符串元素。
        # 「全量预检」⇒ 报非字符串；「逐元素惰性」⇒ vehicleNumber 先触发 interval 报错。
        # 用 bad interval 让两条路径**一定分叉**。
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 7, "interval": -5, "attributes": ["vehicleNumber", 7]}),
        # 对照组：全字符串 + 统计属性在前 + bad interval ⇒ 应报 interval
        ("getSingleDataCaptureInfo",
         {"dataCaptureId": 7, "interval": -5, "attributes": ["vehicleNumber", "edgeId"]}),
        # getMultiple 的 interval 在 wrapper 层就 parse ⇒ 缺键/坏值会怎样
        ("getMultipleDataCapturesInfo",
         {"dataCaptureIdList": [7], "attributes": ATTRS4}),
    ):
        phase["edge_cases"].append(_safe_call(sim, fn, params))
    log.append(phase)


def _start_with_retry(sim, net: str, retry_phase: str) -> dict[str, Any]:
    """调 `start` 并在失败时**反复重试**（原版每进程头几次 start 可连续失败）。

    `AGENTS.md` §6 记载「每个新进程第一次 start 必失败」；M1 实测需要 2 次。
    本探针给到 4 次，并把每次原始响应全部留档（不吞失败信息）。
    """
    attempts: list[dict[str, Any]] = []
    for _ in range(4):
        r = _safe_call(sim, "start", {
            "roadNetworkXmlFilePath": net,
            "signalTimingXmlFilePath": "",
            "timeStep": ocp.PROBE_STEP,
        })
        attempts.append(r)
        if not r["error"] and "失败" not in str(r["raw"]):
            return {"ok": True, "attempts": attempts}
    return {"ok": False, "attempts": attempts, "retry_phase": retry_phase}


# --------------------------------------------------------------------------- 主流程
def main() -> int:
    ap = argparse.ArgumentParser(description="探原版 M4 检测器族 4 条命令的真实语义")
    ap.add_argument("--attach", action="store_true", help="连已在跑的原版（不负责起停）")
    ap.add_argument("--port", type=int, default=ocp.DEFAULT_PORT)
    ap.add_argument("--steps", type=int, default=120, help="仿真推进步数上限")
    ap.add_argument("--net-with-dcp", default=None,
                    help="带 dataCapturePoints 的路网路径；缺省则用 runs/highM_decoded.xml 构造")
    args = ap.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    log: list[dict[str, Any]] = []
    proc = None

    base_net = args.net_with_dcp
    sparse_net = None
    cross_nets = ()
    if not base_net:
        template = os.path.join("runs", "highM_decoded.xml")
        if not os.path.exists(template):
            print(f"[m4_probe] 缺路网模板 {template}", file=sys.stderr)
            return 1
        base_net = build_net_with_dcp(
            template, os.path.join("runs", "m4_with_dcp.xml"))
        sparse_net = build_net_with_dcp(
            template, os.path.join("runs", "m4_with_dcp_sparse.xml"),
            DCP_SECTION_SPARSE)
        cross_net_a = build_net_with_dcp(
            template, os.path.join("runs", "m4_dcp_17_5.xml"), DCP_SECTION_17_5)
        cross_net_b = build_net_with_dcp(
            template, os.path.join("runs", "m4_dcp_5_17.xml"), DCP_SECTION_5_17)
        cross_nets = (cross_net_a, cross_net_b)
        print(f"[m4_probe] 构造采集点路网 → {base_net} / {sparse_net} / cross")

    try:
        if not args.attach:
            proc, boot_sim = ocp.launch_orig(
                ocp.DEFAULT_JAVA, ocp.DEFAULT_JAR, args.port,
                os.path.join(OUT_DIR, "orig_m4_probe.jar.log"))
            boot_sim.close()
            print(f"[m4_probe] 已起原版 pid={proc.pid}")

        # --- 阶段 1：默认路网（无采集点）
        sim = ost.SocketSim(port=args.port)
        try:
            log.append({"phase": "start", **_start_with_retry(
                sim, DEFAULT_NET, "start_retry")})
            probe_baseline(sim, log)
        finally:
            sim.close()

        # --- 阶段 2：带采集点路网
        sim = ost.SocketSim(port=args.port)
        try:
            log.append({"phase": "start_with_dcp", **_start_with_retry(
                sim, base_net, "start_retry_with_dcp")})
            probe_with_dcp(sim, log, args.steps)
        finally:
            sim.close()

        # --- 阶段 3：稀疏 dcNo 路网，探 `getDataCaptureIdList` 的返回顺序
        if sparse_net:
            sim = ost.SocketSim(port=args.port)
            try:
                start_info = _start_with_retry(sim, sparse_net, "start_sparse")
                phase_s: dict[str, Any] = {"phase": "sparse_ids", **start_info, "calls": []}
                phase_s["calls"].append(_safe_call(sim, "getDataCaptureIdList"))
                phase_s["calls"].append(_safe_call(
                    sim, "getAllDataCapturesInfo",
                    {"interval": 1, "attributes": ATTRS4}))
                # Q5：`simulationRestart` 后 id 列表会不会清空？
                phase_s["calls"].append(_safe_call(sim, "simulationRestart"))
                phase_s["calls"].append(_safe_call(sim, "getDataCaptureIdList"))
                log.append(phase_s)
            finally:
                sim.close()

        # --- 阶段 4：dcNo 17/5 两种插入序，区分「桶序含插入序」 vs 「排序」
        for tag, net in zip(("insert_17_then_5", "insert_5_then_17"), cross_nets):
            sim = ost.SocketSim(port=args.port)
            try:
                info = _start_with_retry(sim, net, f"start_{tag}")
                ph: dict[str, Any] = {"phase": f"cross_{tag}", **info, "calls": []}
                ph["calls"].append(_safe_call(sim, "getDataCaptureIdList"))
                log.append(ph)
            finally:
                sim.close()

    except ocp.SceneUnavailable as exc:
        print(f"[m4_probe] 原版不可用：{exc}", file=sys.stderr)
        with open(os.path.join(OUT_DIR, "UNAVAILABLE.log"), "w", encoding="utf-8") as f:
            f.write(f"{exc!r}\n{traceback.format_exc()}\n")
        return 3
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        with open(os.path.join(OUT_DIR, "UNAVAILABLE.log"), "w", encoding="utf-8") as f:
            f.write(traceback.format_exc())
        return 1
    finally:
        if proc is not None:
            ocp.stop_proc(proc)
            print("[m4_probe] 已杀 java")

    raw_path = os.path.join(OUT_DIR, "orig_m4_probe.json")
    with open(raw_path, "w", encoding="utf-8") as f:
        json.dump(log, f, ensure_ascii=False, indent=2)
    print(f"[m4_probe] 原始响应 → {raw_path}")

    md_path = os.path.join(OUT_DIR, "orig_m4_probe.md")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("# 原版 M4 检测器族探针（原始记录）\n\n")
        f.write("> 由 `tools/m4_probe.py` 生成，勿手工编辑。\n\n")
        for phase in log:
            f.write(f"## {phase.get('phase')}\n\n")
            for call in phase.get("calls", []):
                f.write(f"- `{call['function']}` params=`{json.dumps(call['params'], ensure_ascii=False)}`\n")
                f.write(f"  - raw: `{call['raw']}`\n")
                if call.get("error"):
                    f.write(f"  - **error**: `{call['error']}`\n")
            if "result" in phase:
                f.write(f"- start raw: `{phase['result']['raw']}`\n")
            if "ok" in phase:
                f.write(f"- start ok: **{phase['ok']}**（尝试 {len(phase.get('attempts', []))} 次）\n")
                for i, a in enumerate(phase.get("attempts", []), 1):
                    f.write(f"  - 第{i}次: `{a['raw']}`"
                            + (f" err=`{a['error']}`" if a.get("error") else "") + "\n")
            for row in phase.get("timeline", []):
                f.write(f"- {json.dumps(row, ensure_ascii=False)}\n")
            for row in phase.get("interval_sweep", []):
                f.write(f"- sweep {json.dumps(row, ensure_ascii=False)}\n")
            for call in phase.get("edge_cases", []):
                f.write(f"- **[edge]** `{call['function']}` "
                        f"params=`{json.dumps(call['params'], ensure_ascii=False)}` "
                        f"-> `{call['raw']}`"
                        + (f" err=`{call['error']}`" if call.get("error") else "") + "\n")
            f.write("\n")
    print(f"[m4_probe] 摘要 → {md_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
