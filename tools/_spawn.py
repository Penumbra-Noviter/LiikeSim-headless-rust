#!/usr/bin/env python
"""_spawn.py —— Windows 无窗启动的唯一入口，避免召唤外部控制台程序时闪过黑色控制台窗口。

为什么需要这个模块（T-801-08，用户 2026-12-05 要求「开启仿真的时候召唤的黑窗尽量无窗」）
----------------------------------------------------------------------------------------
本仓 Python 工具会召唤三类**外部控制台程序**：

1. 本实现服务端 `target/release/liikesim-rs.exe serve …`；
2. `taskkill /F /T /PID`（按 PID 树杀服务）；
3. 原版 `java.exe -Dfile.encoding=UTF-8 -jar simapp-socket.jar`（探针用）。

在**没有控制台**的父进程下（IDE 内置终端、双击、计划任务）起它们时，Windows 会为子进程
**新建一个控制台窗口**并闪一下。`subprocess` 的 `CREATE_NO_WINDOW` 创建标志能消掉它。

为什么不就地写 `if os.name == "nt"` 三元表达式
----------------------------------------------
本仓已经为「第 N 份副本」付过三次账（`TECH_DEBT.md` 的 TD-51 / TD-53 / TD-82）。
⇒ 判定逻辑只此一处，调用点统一写成 `subprocess.Popen(cmd, **no_window())`。

用法::

    from _spawn import no_window

    proc = subprocess.Popen(cmd, stdout=sink, stderr=subprocess.STDOUT, **no_window())
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(pid)], **no_window())

边界
----
**不得**用于需要交互输入的进程 —— `CREATE_NO_WINDOW` 下子进程没有可读的控制台
（本仓召唤的三类程序全是非交互，故全部适用）。

自检::

    python tools/_spawn.py      # 0 = no_window() 语义正确；1 = 语义漂移
"""

from __future__ import annotations

import os
import subprocess
import sys

__all__ = ["no_window"]


def no_window() -> dict[str, int]:
    """返回可 `**` 展开给 `subprocess.Popen` / `subprocess.run` 的无窗关键字实参。

    Windows 且解释器暴露 `CREATE_NO_WINDOW` 时返回
    `{"creationflags": subprocess.CREATE_NO_WINDOW}`；其余平台返回 `{}`
    （`**{}` 合法，调用点因此不需要任何平台分支）。

    `CREATE_NO_WINDOW` 取不到（或取了 0）时同样返回 `{}`：给 `creationflags` 传 0
    与不传等价，`{}` 更不误导读者以为「已经带上无窗标志了」。
    """
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0
    return {"creationflags": flags} if flags else {}


def _self_check() -> int:
    """AC1 自检：Windows 上必须是带**非零** `creationflags` 的 dict，其它平台必须是 `{}`。

    返 `0` = 通过，`1` = 语义漂移。判据可失败：把 [`no_window`] 改成恒返回 `{}`，
    Windows 上本自检立刻报红（期望值取自 `subprocess.CREATE_NO_WINDOW`，不是用实现自己算的）。
    """
    got = no_window()
    want: dict[str, int] = ({"creationflags": subprocess.CREATE_NO_WINDOW}
                           if os.name == "nt" else {})
    if got != want:
        print(f"[FAIL] no_window() = {got!r}，期望 {want!r}（os.name={os.name!r}）",
              file=sys.stderr)
        return 1
    print(f"[OK] no_window() = {got!r}（os.name={os.name!r}；子进程的新控制台不带窗口）")
    return 0


if __name__ == "__main__":
    sys.exit(_self_check())
