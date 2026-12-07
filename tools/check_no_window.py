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

**「属于哪个调用点」按层判**（期末审核 Falsify #2 修复）：`**no_window()` 只在**本调用点的
实参列表那一层**算数。外层是 `subprocess.run`、实参写成 `run(build(cmd, **no_window()))` 时，
那个 `**no_window()` 是 `build` 的实参 ⇒ 外层 `run` 仍然缺标志 ⇒ 必须报出来（旧版只按 `depth`
找外层闭括号、置 `ok` 时不判层 ⇒ 这种嵌套形状被判绿，`run` 照弹窗）。

调用点清单基线**不在本文件里另存第二份数字**（本项目「数字只写一处」）：本脚本每次运行
都自打印「合计调用点 N 处 / 已带 M 处」，要核对清单就看那次输出，别在此处抄一个会漂移的数。
"""
from __future__ import annotations

import argparse
import ast
import io
import sys
import tokenize
from pathlib import Path

__all__ = [
    "CALLS",
    "SELF_TEST_BLIND",
    "SELF_TEST_BLIND_CLEAN",
    "SELF_TEST_BLIND_WANT",
    "SELF_TEST_NESTED",
    "SELF_TEST_NESTED_WANT",
    "SELF_TEST_SAMPLE",
    "SELF_TEST_WANT",
    "main",
    "scan",
    "unresolvable",
]

CALLS = ("Popen", "run")


def _is(tok: tokenize.TokenInfo, kind: int, string: str | None = None) -> bool:
    """token 是否 `kind` 类型（`string` 给定时还要逐字相等）。"""
    return tok.type == kind and (string is None or tok.string == string)


def unresolvable(path: Path) -> list[tuple[int, str]]:
    """返回本脚本**看不见**的 `subprocess` 引用形态 `[(行号, 源码形态), …]`。

    [`scan`] 只认 `subprocess.Popen` / `subprocess.run` 这一种写法（全仓沿用）。
    凡是让调用点**逃出**这一写法的形态，都会让本工具得到假绿（打印「合计调用点 0 处」并
    exit 0 —— 「没查」被冒充成「没问题」）。

    **判据是白名单，不是黑名单**（波次 B 审核 F7 的教训）：起初按「枚举已知别名形态」
    实现，审核点名的三种能抓到，但同一家族的另外五种（元组解包、列表下标、海象、
    dict 持有、`functools.partial`）仍然假绿。别名形态是**开放集合**，枚举法天然漏项。
    现在改为反过来问：`subprocess` 这个模块名与它的 [`CALLS`] 成员，**只允许出现在**
    下面三种位置，其余一律 fail-closed：

      1. `import subprocess`（原名导入，没有 `as`）；
      2. `subprocess.<非 CALLS 成员>`（读常量/异常类型，如 `subprocess.STDOUT`）；
      3. `subprocess.Popen` / `subprocess.run` —— 且该属性必须是**调用的函数本身**。

    第 3 条的「必须是函数本身」是关键：`subprocess.run` 一旦被当作**值**传递
    （赋给变量、塞进 dict、喂给 `partial`、装进元组/列表），它就有了第二个名字，
    而本工具不知道那个名字。`getattr(subprocess, "run")` 同理（属性名是字符串）。

    唯一豁免的是「取非 CALLS 常量」的 `getattr`：`getattr(subprocess, "CREATE_NO_WINDOW", 0)`
    不是调用点、也逃不出判据（`_spawn.py` 就这么写），报它会让真仓从 exit 0 变成 exit 2，
    把门禁变成噪声 —— 门禁一旦吵，就没人愿意跑。

    **为什么用 `ast` 而不是 `tokenize`**：上述判断全是**结构**问题（谁是谁的父节点、
    属性是不是调用的函数），token 层面看不出层次。字符串与注释天然不参与（`ast` 只看
    语法树），故 docstring 里的用法示例不会被误报 —— 这也是本文件能通过自身 AC2
    自指 grep 的原因。
    """
    return _blind_spots(path.read_text(encoding="utf-8"))


def _seg(text: str, node: ast.AST) -> str:
    """取节点在源码里的首行原文（用于错误串里回显「写成了什么样」）。"""
    span = ast.get_source_segment(text, node) or ast.dump(node)
    return span.split("\n")[0].strip()


def _getattr_const(call: ast.Call) -> str | None:
    """若 `call` 形如 `getattr(<任意>, "<字符串常量>", …)`，返回那个常量串。"""
    if not (isinstance(call.func, ast.Name) and call.func.id == "getattr"):
        return None
    if len(call.args) >= 2 and isinstance(call.args[1], ast.Constant) \
            and isinstance(call.args[1].value, str):
        return call.args[1].value
    return None


def _blind_spots(text: str) -> list[tuple[int, str]]:
    """[`unresolvable`] 的纯文本版本（抽出来是为了让判据自检不必落临时文件）。"""
    tree = ast.parse(text)
    mod = "subprocess"

    # 父节点表：判据要问「这个出现位置属于什么结构」，而 ast 节点不自带父指针。
    parent: dict[int, ast.AST] = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parent[id(child)] = node

    def is_call_func(node: ast.AST) -> bool:
        """`node` 是不是某个调用的函数本身（`node(...)`）。"""
        p = parent.get(id(node))
        return isinstance(p, ast.Call) and p.func is node

    found: list[tuple[int, str]] = []
    for node in ast.walk(tree):
        # 导入语句单独判：别名导入把模块/成员交到另一个名字上。
        if isinstance(node, ast.Import):
            for a in node.names:
                if a.name == mod and a.asname:
                    found.append((node.lineno, f"import {mod} as {a.asname}"))
            continue
        if isinstance(node, ast.ImportFrom) and node.module == mod:
            names = [a.name for a in node.names]
            # `import *` 让成员逃逸且连名字都不给出；`run as r` 同属别名 ⇒ 一并 fail-closed。
            if any(n in CALLS for n in names) or "*" in names:
                found.append((node.lineno, f"from {mod} import {', '.join(names)}"))
            continue

        # 模块名本身的每一次出现：只允许白名单形状（见 [`unresolvable`]）。
        if isinstance(node, ast.Name) and node.id == mod:
            p = parent.get(id(node))
            if isinstance(p, ast.alias):
                continue  # `import subprocess`（带 asname 的已在上面报过）
            if isinstance(p, ast.Attribute) and p.value is node:
                continue  # 由下方 Attribute 分支统一判，避免同一行报两次
            if isinstance(p, ast.Call) and p.args and p.args[0] is node:
                const = _getattr_const(p)
                if const is not None and const not in CALLS:
                    continue  # 只读常量标志（`CREATE_NO_WINDOW` / `STDOUT` …），合法
                # `getattr(subprocess, "run")`：属性名是字符串 ⇒ 别名无从追踪。
                found.append((node.lineno, _seg(text, p)))
                continue
            found.append((node.lineno, _seg(text, node)))
            continue

        # `subprocess.run` / `subprocess.Popen` 的位置：
        # 是本次调用的函数 ⇒ 合法（[`scan`] 认得）；否则已经被赋予第二个名字 ⇒ fail-closed。
        if (isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name)
                and node.value.id == mod):
            if node.attr not in CALLS:
                continue  # `subprocess.STDOUT` 一类常量/异常类型：不是调用点，报不动判据
            if is_call_func(node):
                continue  # 本工具认得的标准调用点，交给 [`scan`] 判 `**no_window()`
            # **类型注解不算逃逸**：`-> tuple[subprocess.Popen[bytes], …]` /
            # `x: subprocess.Popen[str] | None` 只是标注，既不是调用点也不产生别名。
            # 真仓多个工具这么写（`m1_parity_diff` / `proto_smoke` …），误报会把门禁逼红。
            p = parent.get(id(node))
            if isinstance(p, ast.Subscript) and p.value is node:
                continue
            found.append((node.lineno, _seg(text, node)))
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

#: 假绿面自检样本：五种**逃出** `subprocess.Popen/run` 字面写法、因而本工具看不见的形态。
#: 与 [`SELF_TEST_SAMPLE`] 一样运行时拼接，保证本文件自身通过 AC2 自指 grep。
#: 行号对应：1 `_R` 函数重绑定 / 2 `s` 模块重绑定 / 3 `getattr`（属性名是字符串）。
SELF_TEST_BLIND = (
    f"import {_S}\n"
    f"_R = {_S}.run\n"
    f"s = {_S}\n"
    f'x = getattr({_S}, "run")\n'
)
SELF_TEST_BLIND_WANT = [
    (2, f"{_S}.run"),        # 赋值右值 ⇒ `run` 有了第二个名字
    (3, f"{_S}"),            # 赋值右值 ⇒ 模块有了第二个名字
    (4, f'getattr({_S}, "run")'),  # 属性名是字符串 ⇒ 别名无从追踪
]

#: **必须判绿**的对照样本：真仓 `_spawn.py` 的写法。它取 `CREATE_NO_WINDOW` 常量
#: （非调用点、逃不出判据）再正常调用 `Popen` —— 期望值 = 空列表。
#: 若判据把「任何 `subprocess` 出现」都报出来，真仓会从 exit 0 变成 exit 2，
#: 门禁沦为噪声。这条与上面的 BLIND 样本**成对**存在：一个防漏报，一个防误报。
SELF_TEST_BLIND_CLEAN = (
    f"import os\n"
    f"import {_S}\n"
    f'flags = getattr({_S}, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0\n'
    f"err = {_S}.STDOUT\n"
    f"proc = {_S}.Popen(cmd, stderr=err, **no_window())\n"
)

#: **嵌套形态**自检样本（期末审核 Falsify #2）：`**no_window()` 挂在**内层**调用上时，
#: 外层 `subprocess.run/Popen` 仍然缺标志 ⇒ 必须判 `False`。四个调用点覆盖四种层次：
#:   1. `run(build(cmd, **no_window()), check=True)` —— 内层深度 2，外层缺；
#:   2. `run(outer(inner(cmd, **no_window())), check=True)` —— 内层深度 3，外层缺；
#:   3. `run(build(cmd, **no_window()), **no_window())` —— 内外都带 ⇒ 绿；
#:   4. `run(build(cmd), **no_window())` —— 只在外层带 ⇒ 绿。
#: 与 [`SELF_TEST_SAMPLE`] 一样运行时拼接 `_S`，保证本文件自身通过 AC2 自指 grep。
SELF_TEST_NESTED = (
    f"import {_S}\n"
    f"def go(cmd):\n"
    f"    a = {_S}.run(build(cmd, **no_window()), check=True)\n"
    f"    b = {_S}.run(outer(inner(cmd, **no_window())), check=True)\n"
    f"    c = {_S}.run(build(cmd, **no_window()), **no_window())\n"
    f"    d = {_S}.run(build(cmd), **no_window())\n"
)

#: [`SELF_TEST_NESTED`] 的**独立期望值**（手写字面量）：前两行判缺，后两行判绿。
#: 旧判据（不判层）在这份样本上会得到 `[(3, True), (4, True), (5, True), (6, True)]`
#: ⇒ 与期望不等 ⇒ `_self_check` 立刻红，正是本样本的存在理由。
SELF_TEST_NESTED_WANT = [(3, False), (4, False), (5, True), (6, True)]


def _tokens(text: str) -> list[tokenize.TokenInfo]:
    """把源码文本切成 token 列表。"""
    return list(tokenize.generate_tokens(io.StringIO(text).readline))


def _scan_tokens(toks: list[tokenize.TokenInfo]) -> list[tuple[int, bool]]:
    """在 token 列表里找 `subprocess.Popen/run(` 调用点，返 `[(行号, 是否带 **no_window())]`。

    **`ok` 只在 `depth == 1` 时置位**——`depth` 从调用点的 `(` 起算（`toks[i + 3]` 那个开括号
    把 `depth` 自增到 1，故**本调用的实参列表那一层就是 `depth == 1`**，`depth == 0` 已在闭括号
    处 `break`）。不判层的话，写成 `run(build(cmd, **no_window()))` 会把 `build` 的实参
    记到外层 `run` 头上 ⇒ 打印「范围内漏 0 处」并 exit 0，而 `run` 根本没拿到
    `creationflags` ⇒ **门禁假绿**（期末审核 Falsify #2 实测形状）。嵌套的四种形态
    （内层深度 2 / 内层深度 3 / 内外都带 / 只外层带）由 [`SELF_TEST_NESTED`] 锁住。
    """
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
            elif (depth == 1 and _is(t, tokenize.OP, "**") and j + 3 < len(toks)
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
    """判据自检：本工具的扫描逻辑必须仍能认出 [`SELF_TEST_SAMPLE`] 的三个调用点，
    且假绿面检测必须仍能认出 [`SELF_TEST_BLIND`] 的三处逃逸形态。

    返 `0` = 通过，`1` = 判据失效。**存在理由**：扫描逻辑若被改坏成恒返回空，主流程会打印
    「合计调用点 0 处」并 **exit 0** —— 那是假绿（「没查」被当成「没问题」）。本自检用
    **手写期望值** [`SELF_TEST_WANT`] / [`SELF_TEST_BLIND_WANT`] 堵住这条路：
    删掉 [`_scan_tokens`] 或 [`_blind_spots`] 的函数体，此处立刻报红。

    第三项检查 [`SELF_TEST_BLIND_CLEAN`] 反向锁住**过度报告**：真仓 `_spawn.py` 的
    `getattr(subprocess, "CREATE_NO_WINDOW", 0)` 不是调用点、也逃不出判据，必须判空 ——
    否则本工具会把真仓从 exit 0 逼成 exit 2，门禁变成噪声没人愿意跑。

    第四项检查 [`SELF_TEST_NESTED`] 锁住**嵌套层次**：`**no_window()` 挂在 `run` 的
    **内层**实参上时（`run(build(cmd, **no_window()))`），外层 `run` 仍然缺标志，必须判 `False`。
    删掉 [`_scan_tokens`] 里 `depth == 1` 那一半条件，本项立刻红（期末审核 Falsify #2 的复现样本）。
    """
    try:
        got = _scan_tokens(_tokens(SELF_TEST_SAMPLE))
    except (tokenize.TokenError, SyntaxError) as exc:  # 内嵌样本自身坏了也算判据失效
        print(f"[FAIL] 自检样本无法解析: {exc}", file=sys.stderr)
        return 1
    if got != SELF_TEST_WANT:
        print(f"[FAIL] 扫描逻辑失效：样本实测 {got}，期望 {SELF_TEST_WANT}", file=sys.stderr)
        return 1

    # 嵌套层次判据（期末审核 Falsify #2）：不判层的话这里期望前两条 `False` 会实测成 `True`。
    try:
        nested = _scan_tokens(_tokens(SELF_TEST_NESTED))
    except (tokenize.TokenError, SyntaxError) as exc:
        print(f"[FAIL] 嵌套样本无法解析: {exc}", file=sys.stderr)
        return 1
    if nested != SELF_TEST_NESTED_WANT:
        print(
            f"[FAIL] 嵌套层次判据失效：样本实测 {nested}，期望 {SELF_TEST_NESTED_WANT}"
            f"（内层 `**no_window()` 不得记到外层调用点头上）",
            file=sys.stderr,
        )
        return 1

    try:
        blind = _blind_spots(SELF_TEST_BLIND)
    except SyntaxError as exc:
        print(f"[FAIL] 假绿面自检样本无法解析: {exc}", file=sys.stderr)
        return 1
    if blind != SELF_TEST_BLIND_WANT:
        print(
            f"[FAIL] 假绿面检测失效：样本实测 {blind}，期望 {SELF_TEST_BLIND_WANT}",
            file=sys.stderr,
        )
        return 1

    try:
        clean = _blind_spots(SELF_TEST_BLIND_CLEAN)
    except SyntaxError as exc:
        print(f"[FAIL] 对照样本无法解析: {exc}", file=sys.stderr)
        return 1
    if clean != []:
        print(
            f"[FAIL] 假绿面检测过度报告：干净样本实测 {clean}，期望 []（真仓会被误判 exit 2）",
            file=sys.stderr,
        )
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
