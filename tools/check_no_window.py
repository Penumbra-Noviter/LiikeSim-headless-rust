#!/usr/bin/env python
"""T-801-08 AC2 机械判据：`tools/*.py` 里每个 `subprocess.Popen` / `subprocess.run`
调用点的**实参列表**内都必须出现 `**no_window()`。

为什么不用单行 grep：本仓这些调用点大多是**多行**写法
（`subprocess.run` 的实参折到下一行，单行 grep 判不到实参），
而纯文本括号配对又会把模块 docstring 里的用法示例也数成调用点。
⇒ 本脚本走 `tokenize`：字符串/注释天然是一个 token，调用点判定与实参扫描都只看代码 token。

用法::

    python check_no_window.py <仓库根> [--allowlist a.py,b.py]

- 默认扫描 `tools/*.py` 全部文件；给 `--allowlist` 时范围外的漏项列为 `[OUT-OF-SCOPE]`
  （不判失败，但必须打印出来，不允许静默）。
- 退出码：0 = 范围内零漏；1 = 有漏（逐条打印「文件:行号」）；2 = 用法/IO/语法错误。

判据可失败性：删掉任意一处 `**no_window()` ⇒ 该调用点被报出「文件:行号」并 exit 1。

调用点清单基线**不在本文件里另存第二份数字**（本项目「数字只写一处」）：本脚本每次运行
都自打印「合计调用点 N 处 / 已带 M 处」，要核对清单就看那次输出，别在此处抄一个会漂移的数。
"""
from __future__ import annotations

import argparse
import io
import sys
import tokenize
from pathlib import Path

__all__ = ["CALLS", "SELF_TEST_SAMPLE", "SELF_TEST_WANT", "main", "scan", "unresolvable"]

CALLS = ("Popen", "run")


def _is(tok: tokenize.TokenInfo, kind: int, string: str | None = None) -> bool:
    """token 是否 `kind` 类型（`string` 给定时还要逐字相等）。"""
    return tok.type == kind and (string is None or tok.string == string)


def unresolvable(path: Path) -> list[tuple[int, str]]:
    """返回本脚本**看不见**的 `subprocess` 引用形态 `[(行号, 源码形态), …]`。

    [`scan`] 只认 `subprocess.Popen` / `subprocess.run` 这一种写法（它是全仓唯一的写法）。
    另外两种等价写法会让调用点**完全不被识别**，从而得到假绿：

      - `from subprocess import run`（成员直接进当前命名空间）
      - `import subprocess as sp`（模块换了名字）

    **不猜它们的语义**（解析别名到调用点等于写半个导入解析器，且判据会随写法漂移），
    而是 fail-closed：发现就把它们报出来，由 [`main`] 判 exit 2「无法扫描」。
    「查不到」与「查到了没问题」必须是两个结论 —— 这正是本工具的 exit 2 契约存在的理由。
    """
    toks = list(tokenize.generate_tokens(io.StringIO(path.read_text(encoding="utf-8")).readline))
    found: list[tuple[int, str]] = []
    for i, tok in enumerate(toks):
        if _is(tok, tokenize.NAME, "from") and i + 2 < len(toks) \
                and _is(toks[i + 1], tokenize.NAME, "subprocess") \
                and _is(toks[i + 2], tokenize.NAME, "import"):
            names = []
            for j in range(i + 3, len(toks)):
                if _is(toks[j], tokenize.NAME) and toks[j].string in CALLS:
                    names.append(toks[j].string)
                elif not (_is(toks[j], tokenize.OP, ",") or _is(toks[j], tokenize.NAME, "as")
                          or _is(toks[j], tokenize.NAME)):
                    break
            if names:
                found.append((tok.start[0], f"from subprocess import {', '.join(names)}"))
        elif _is(tok, tokenize.NAME, "import") and i + 3 < len(toks) \
                and _is(toks[i + 1], tokenize.NAME, "subprocess") \
                and _is(toks[i + 2], tokenize.NAME, "as") \
                and _is(toks[i + 3], tokenize.NAME):
            found.append((tok.start[0], f"import subprocess as {toks[i + 3].string}"))
    return found


#: 判据自检样本。**运行时拼接**而非字面量：本文件必须能通过 AC2 的自指 grep
#: （`git grep 'subprocess\.Popen(\|subprocess\.run(' -- tools/check_no_window.py` 须零命中），
#: 而样本又必须含真实调用点形状 ⇒ 用 `_S` 拼出 `subprocess` 前缀，源码里不出现连续字面量。
#: 2 行带 `**no_window()`、3 行缺、4 行多行实参带、末行是字符串字面量（不是调用点）。
_S = "sub" + "process"
SELF_TEST_SAMPLE = (
    f"import {_S}\n"
    f'a = {_S}.run(["x"], **no_window())\n'
    f"b = {_S}.Popen(cmd)\n"
    f"c = {_S}.run(\n    [\"y\"],\n    **no_window(),\n)\n"
    f'd = "{_S}.run([\\"fake\\"])"\n'
)

#: [`SELF_TEST_SAMPLE`] 的**独立期望值**（手写字面量，不由实现反算）。
#: 第二个调用点故意缺 `**no_window()`、第四个是字符串字面量不算调用点 ⇒
#: 三条性质（多行实参、缺漏检出、字符串不误判）一次全锁。
SELF_TEST_WANT = [(2, True), (3, False), (4, True)]


def _tokens(text: str) -> list[tokenize.TokenInfo]:
    """把源码文本切成 token 列表。"""
    return list(tokenize.generate_tokens(io.StringIO(text).readline))


def _scan_tokens(toks: list[tokenize.TokenInfo]) -> list[tuple[int, bool]]:
    """在 token 列表里找 `subprocess.Popen/run(` 调用点，返 `[(行号, 是否带 **no_window())]`。"""
    out: list[tuple[int, bool]] = []
    for i in range(len(toks) - 3):
        if not (_is(toks[i], tokenize.NAME, "subprocess")
                and _is(toks[i + 1], tokenize.OP, ".")
                and _is(toks[i + 2], tokenize.NAME)
                and toks[i + 2].string in CALLS
                and _is(toks[i + 3], tokenize.OP, "(")):
            continue
        line = toks[i].start[0]
        ok = False
        depth = 0
        for j in range(i + 3, len(toks)):
            t = toks[j]
            if _is(t, tokenize.OP, "(") or _is(t, tokenize.OP, "[") or _is(t, tokenize.OP, "{"):
                depth += 1
            elif _is(t, tokenize.OP, ")") or _is(t, tokenize.OP, "]") or _is(t, tokenize.OP, "}"):
                depth -= 1
                if depth == 0:
                    break
            elif (_is(t, tokenize.OP, "**") and j + 3 < len(toks)
                  and _is(toks[j + 1], tokenize.NAME, "no_window")
                  and _is(toks[j + 2], tokenize.OP, "(")
                  and _is(toks[j + 3], tokenize.OP, ")")):
                ok = True
        out.append((line, ok))
    return out


def scan(path: Path) -> list[tuple[int, bool]]:
    """返回 `[(调用所在行号, 该调用实参里是否含 **no_window()), …]`。"""
    return _scan_tokens(_tokens(path.read_text(encoding="utf-8")))


def _self_check() -> int:
    """判据自检：本工具的扫描逻辑必须仍能认出 [`SELF_TEST_SAMPLE`] 的三个调用点。

    返 `0` = 通过，`1` = 判据失效。**存在理由**：扫描逻辑若被改坏成恒返回空，主流程会打印
    「合计调用点 0 处」并 **exit 0** —— 那是假绿（「没查」被当成「没问题」）。本自检用
    **手写期望值** [`SELF_TEST_WANT`] 堵住这条路：删掉 [`_scan_tokens`] 的函数体，此处立刻报红。
    """
    try:
        got = _scan_tokens(_tokens(SELF_TEST_SAMPLE))
    except (tokenize.TokenError, SyntaxError) as exc:  # 内嵌样本自身坏了也算判据失效
        print(f"[FAIL] 自检样本无法解析: {exc}", file=sys.stderr)
        return 1
    if got != SELF_TEST_WANT:
        print(f"[FAIL] 扫描逻辑失效：样本实测 {got}，期望 {SELF_TEST_WANT}", file=sys.stderr)
        return 1
    return 0


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。0 = 通过 / 1 = 有漏 / 2 = 用法、IO 或语法错误。"""
    ap = argparse.ArgumentParser(description="AC2：subprocess 调用点无窗覆盖断言")
    ap.add_argument("root", help="仓库根（含 tools/ 的那一级）")
    ap.add_argument("--allowlist", default="",
                    help="逗号分隔的文件名；给定时范围外的漏项只作 OUT-OF-SCOPE 上报")
    args = ap.parse_args(argv)

    tools = Path(args.root).resolve() / "tools"
    # 先跑判据自检：扫描逻辑坏了就 exit 2，绝不打印「漏 0 处」。
    if _self_check() != 0:
        print("错误：本工具自身的扫描判据已失效，停止（不给出「无漏项」结论）", file=sys.stderr)
        return 2
    if not tools.is_dir():
        print(f"错误：找不到 {tools}", file=sys.stderr)
        return 2
    allow = {a.strip() for a in args.allowlist.split(",") if a.strip()}
    files = sorted(tools.glob("*.py"))
    if not files:
        # 「一个文件都没扫到」不能算通过：那与「扫了、都合规」是两回事（假绿）。
        print(f"错误：{tools} 下没有 *.py 文件，无法扫描", file=sys.stderr)
        return 2

    covered = 0
    misses: list[str] = []
    oos: list[str] = []
    blind: list[str] = []
    per_file: dict[str, list[int]] = {}
    for path in files:
        try:
            rows = scan(path)
            blind += [f"{path.name}:{line} {form}" for line, form in unresolvable(path)]
        except (tokenize.TokenError, OSError, SyntaxError, UnicodeDecodeError) as exc:
            print(f"错误：{path.name}: {exc}", file=sys.stderr)
            return 2
        in_scope = not allow or path.name in allow
        for line, ok in rows:
            per_file.setdefault(path.name, []).append(line)
            if ok:
                covered += 1
            elif in_scope:
                misses.append(f"{path.name}:{line}")
            else:
                oos.append(f"{path.name}:{line}")

    # 先判「能不能扫」，再判「扫出来对不对」：无法解析的写法一旦混进 exit 0，就是假绿。
    if blind:
        print("错误：以下写法本脚本**无法解析**（于是也无法判定它是否带 `**no_window()`）：",
              file=sys.stderr)
        for tag in blind:
            print(f"  {tag}", file=sys.stderr)
        print("  处置：改用 `subprocess.Popen` 配 `**no_window()` 的写法，或扩展本工具的导入解析。",
              file=sys.stderr)
        return 2

    print("== 调用点清单（文件: 行号）==")
    for name in sorted(per_file):
        print(f"  {name}: {per_file[name]}")
    print(f"\n合计调用点 {covered + len(misses) + len(oos)} 处；"
          f"已带 `**no_window()` {covered} 处；范围内漏 {len(misses)} 处；"
          f"范围外漏 {len(oos)} 处")
    if oos:
        print("\n[OUT-OF-SCOPE] 票面文件范围之外（本脚本不判失败，但必须上报）：")
        for tag in oos:
            print(f"  {tag}")
    if misses:
        print("\n[FAIL] 以下调用点缺 `**no_window()`：")
        for tag in misses:
            print(f"  {tag}")
        return 1
    print("\n[OK] 范围内每个 subprocess 调用点都带 `**no_window()`")
    return 0


if __name__ == "__main__":
    sys.exit(main())
