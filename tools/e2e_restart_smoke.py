#!/usr/bin/env python
"""e2e_restart_smoke.py —— 训练程序两回合重启回归冒烟（release 检查清单用）。

它回答三个问题（每个都来自一次真实 socket + 训练程序会话）：

1. `main.py --mode baseline --max_episode 2` 能完整跑完（status=complete）；
2. 第 2 回合（走 `simulationRestart`）与第 1 回合**内容逐位相同**（忽略回合号与耗时字段）：
   `episodes.csv` 行相等、`windows.jsonl` 每窗 `state/next_state/reward/observation/...` 相等；
3. 收尾后服务端进程已退出、端口已释放（无残留 `liikesim-rs` 子进程）。

与 `tools/run_e2e_train.ps1` 的分工：后者是通用的单回合端到端驱动；本工具是
**两回合 + 确定性断言**的最小回归门，约 10–30 s（3600 s 全时长两回合约 2.5 min，
需要全时长验证时请直接用 `run_e2e_train.ps1 -MaxEpisode 2`）。

退出码契约：0 = 全部断言通过 / 1 = 断言失败（含 main.py 非零）/ 2 = 环境或用法错误。

用法::

    python tools/e2e_restart_smoke.py
    python tools/e2e_restart_smoke.py --out runs/e2e_restart_smoke
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

try:
    from _spawn import no_window
except ImportError:  # 作为模块从仓库根导入时
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from _spawn import no_window


ROOT = Path(__file__).resolve().parent.parent
DEFAULT_EXE = ROOT / "target" / "release" / "liikesim-rs.exe"
DEFAULT_NET = Path(
    r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao_highM.xml"
)
DEFAULT_TRAINER = Path(
    r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\main.py"
)
DEFAULT_PYTHON = Path(r"D:\Desktop\ai-course\venv38\Scripts\python.exe")
DEFAULT_SIMULATOR_DIR = Path(r"D:\Desktop\ai-course")
DEFAULT_PORT = 7103

#: 两回合必然不同、不参与逐位比较的字段（身份 / 计时）。
EPISODE_IGNORE_COLS = {"episode", "wall_seconds"}
WINDOW_IGNORE_KEYS = {
    "episode",
    "decision",
    "window_wall_seconds",
    "simulation_step_wall_seconds",
}
TIMEOUTS = {"server_ready_s": 10.0, "trainer_s": 120.0, "port_free_s": 10.0}


class SmokeError(Exception):
    """退出码 2 的环境/用法错误。"""


def _clean_env() -> dict[str, str]:
    """剔除继承的 LS_*，保证跑的是默认构建路径（与 proto_smoke 同口径）。"""
    return {k: v for k, v in os.environ.items() if not k.startswith("LS_")}


def _port_open(port: int) -> bool:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.5)
    try:
        return s.connect_ex(("127.0.0.1", port)) == 0
    finally:
        s.close()


def _wait_port(port: int, want_open: bool, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if _port_open(port) == want_open:
            return True
        time.sleep(0.1)
    return _port_open(port) == want_open


def _kill_tree(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is not None:
        return
    if os.name == "nt":
        subprocess.run(
            ["taskkill", "/F", "/T", "/PID", str(proc.pid)],
            capture_output=True, text=True, timeout=30, **no_window(),
        )
    else:
        proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


def _read_episodes(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def _read_windows(path: Path) -> dict[int, list[dict]]:
    by_ep: dict[int, list[dict]] = {}
    with path.open("r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError as exc:
                raise SmokeError(f"{path}:{lineno} 不是合法 JSON: {exc}") from exc
            by_ep.setdefault(int(row["episode"]), []).append(row)
    return by_ep


def _canonical(obj: dict) -> dict:
    return {k: v for k, v in obj.items() if k not in WINDOW_IGNORE_KEYS}


def compare_runs(out: Path, before_status: set[Path]) -> list[str]:
    """返回失败原因列表（空 = 通过）。只读产物，不抛断言异常。"""
    errors: list[str] = []
    status_path = _find_run_dir(out, before_status)
    if status_path is None:
        return [f"找不到新生成的 status.json（out={out}）"]

    status = json.loads(status_path.read_text(encoding="utf-8"))
    if status.get("status") != "complete":
        errors.append(f"status.status={status.get('status')!r} != 'complete'")
    if status.get("episodes") != 2 or status.get("episodes_total") != 2:
        errors.append(
            f"status episodes={status.get('episodes')!r}/{status.get('episodes_total')!r} != 2/2"
        )

    ep_path = status_path.parent / "episodes.csv"
    if not ep_path.is_file():
        errors.append(f"缺少 {ep_path}")
        return errors
    rows = _read_episodes(ep_path)
    if len(rows) != 2:
        errors.append(f"episodes.csv 数据行={len(rows)} != 2")
    else:
        ep1, ep2 = rows
        cols = sorted(set(ep1) | set(ep2))
        diffs = [
            c for c in cols
            if c not in EPISODE_IGNORE_COLS and ep1.get(c) != ep2.get(c)
        ]
        if diffs:
            errors.append("episodes.csv ep2 与 ep1 不同列: " + ", ".join(diffs))
        else:
            print(f"[info] episodes.csv 逐位相同（忽略 {sorted(EPISODE_IGNORE_COLS)}）；"
                  f"mean_reward={ep1.get('mean_reward')}")

    win_path = status_path.parent / "windows.jsonl"
    if not win_path.is_file():
        errors.append(f"缺少 {win_path}")
        return errors
    by_ep = _read_windows(win_path)
    if sorted(by_ep) != [1, 2]:
        errors.append(f"windows.jsonl episode 集合={sorted(by_ep)} != [1, 2]")
    else:
        w1, w2 = by_ep[1], by_ep[2]
        if len(w1) != len(w2):
            errors.append(f"windows.jsonl 行数 ep1={len(w1)} != ep2={len(w2)}")
        elif [_canonical(x) for x in w1] != [_canonical(x) for x in w2]:
            first = next(
                i for i, (a, b) in enumerate(zip(w1, w2))
                if _canonical(a) != _canonical(b)
            )
            errors.append(f"windows.jsonl 第 {first + 1} 条记录内容 ep2 != ep1")
        else:
            print(f"[info] windows.jsonl 逐位相同（{len(w1)} 条记录/回合，"
                  f"忽略 {sorted(WINDOW_IGNORE_KEYS)}）")

    steps_path = status_path.parent / "simulation_steps.csv"
    if not steps_path.is_file() or steps_path.stat().st_size == 0:
        errors.append(f"缺少或为空的 {steps_path}")
    return errors


def _find_run_dir(out: Path, before_status: set[Path]) -> Path | None:
    now = {p.resolve() for p in out.rglob("status.json")}
    new = sorted(now - before_status, key=lambda p: p.stat().st_mtime, reverse=True)
    if new:
        return new[0]
    all_status = sorted(now, key=lambda p: p.stat().st_mtime, reverse=True)
    return all_status[0] if all_status else None


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="训练程序两回合重启确定性冒烟（release 门）")
    ap.add_argument("--exe", type=Path, default=DEFAULT_EXE)
    ap.add_argument("--net", type=Path, default=DEFAULT_NET)
    ap.add_argument("--trainer", type=Path, default=DEFAULT_TRAINER,
                    help="训练程序 main.py 路径")
    ap.add_argument("--python", type=Path, default=DEFAULT_PYTHON)
    ap.add_argument("--simulator-dir", type=Path, default=DEFAULT_SIMULATOR_DIR,
                    help="传给 main.py --simulator_dir 的目录")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--out", type=Path, default=None,
                    help="产物目录（默认系统临时目录下的新目录）")
    ap.add_argument("--max-sim-time", type=float, default=300.0)
    ap.add_argument("--preheat", type=float, default=60.0)
    ap.add_argument("--ctr-period", type=float, default=30.0)
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    for label, path in [
        ("exe", args.exe), ("net", args.net), ("trainer", args.trainer),
        ("python", args.python), ("simulator_dir", args.simulator_dir),
    ]:
        if not path.exists():
            raise SmokeError(f"--{label} 不存在: {path}")
    if not args.python.is_file():
        raise SmokeError(f"--python 不是文件: {args.python}")
    if args.out is None:
        out = Path(tempfile.mkdtemp(prefix="liikesim_e2e_smoke_"))
    else:
        out = args.out.resolve()
        out.mkdir(parents=True, exist_ok=True)
    before_status = {p.resolve() for p in out.rglob("status.json")}

    if _port_open(args.port):
        raise SmokeError(f"端口 {args.port} 已被占用；请先停掉旧服务或换 --port")
    server_log = (out / "serve.log").open("w", encoding="utf-8")
    trainer_log = (out / "trainer.log").open("w", encoding="utf-8")
    proc: subprocess.Popen[str] | None = None
    trainer_code: int | None = None
    try:
        cmd = [
            str(args.exe), "serve", "--net", str(args.net), "--dt", "0.1",
            "--port", str(args.port),
        ]
        proc = subprocess.Popen(
            cmd, stdout=server_log, stderr=subprocess.STDOUT,
            cwd=str(ROOT), env=_clean_env(), **no_window(),
        )
        if not _wait_port(args.port, True, TIMEOUTS["server_ready_s"]):
            raise SmokeError(f"serve 未在 {TIMEOUTS['server_ready_s']} s 内监听 {args.port}")

        trainer_cmd = [
            str(args.python), "-u", str(args.trainer),
            "--mode", "baseline",
            "--net", str(args.net),
            "--baseline_speed_limit", "108",
            "--max_sim_time", f"{args.max_sim_time:g}",
            "--preheat", f"{args.preheat:g}",
            "--ctr_period", f"{args.ctr_period:g}",
            "--max_episode", "2",
            "--simulator_dir", str(args.simulator_dir),
            "--socket_port", str(args.port),
            "--output", str(out),
        ]
        trainer = subprocess.run(
            trainer_cmd, cwd=str(args.trainer.parent), env=_clean_env(),
            stdout=trainer_log, stderr=subprocess.STDOUT,
            timeout=TIMEOUTS["trainer_s"], **no_window(),
        )
        trainer_code = trainer.returncode
    except subprocess.TimeoutExpired:
        raise SmokeError(f"main.py 超时（>{TIMEOUTS['trainer_s']} s），产物见 {out}")
    finally:
        if proc is not None:
            _kill_tree(proc)
        server_log.close()
        trainer_log.close()

    errors: list[str] = []
    if trainer_code != 0:
        errors.append(f"main.py exit={trainer_code}（日志见 {out / 'trainer.log'}）")
    if proc is not None and proc.poll() is None:
        errors.append("serve 子进程仍存活（未清理干净）")
    if not _wait_port(args.port, False, TIMEOUTS["port_free_s"]):
        errors.append(f"端口 {args.port} 在收尾后仍可连接（残留服务）")
    errors += compare_runs(out, before_status)

    if errors:
        for e in errors:
            print(f"[FAIL] {e}", file=sys.stderr)
        print(f"产物目录: {out}", file=sys.stderr)
        return 1
    print(f"[PASS] 训练程序两回合重启回归通过（out={out}）")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SmokeError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        sys.exit(2)