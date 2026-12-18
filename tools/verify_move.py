#!/usr/bin/env python3
"""verify_move —— 可复用的「纯搬移逐字节」验证器（/retro #3，2026-12-18）。

动机：批次 125/126 每票都手写一次性脚本核对「被搬的函数体一字未变」（本轮 3 个，Neat 已删）。
本工具把同一判定收成一条命令，评审可直接复用：

    python tools/verify_move.py --base <rev> --fn <name> --to <file> [--rev HEAD] [--from <file>]

判定：
- 在 `--base` 的全部 `src/**/*.rs` 里找名为 `<name>` 的 `fn`（多个候选时必须用 `--from` 指明旧文件）；
- 在目标文件（`--to`，`--rev` 给定时读 git 对象，缺省读工作树）里找同名 `fn`；
- 两侧都做**归一化**：去掉 `fn` 的可见性限定（`pub` / `pub(crate)` / `pub(super)` / `pub(in …)`）、
  整块按最小缩进去公共缩进、逐行去行尾空白；归一化后**逐行全等**才算搬移（`pub(super)` 改动不
  影响判定，但任何一行内容变化都会判差异并打印 unified diff）；
- 括号码由「非代码替换成空格后再数」得到（注释 / 普通字符串 / raw 字符串 / 字符字面量都不算），
  字符串里的 `{}` 不会把函数边界数歪。

退出码：0 归一化后相同 / 1 有差异 / 2 **无法判定**（rev 取不到、旧侧找不到或候选歧义、
目标找不到或歧义）。**找不到旧函数绝不返回 0**。

用法::

    python tools/verify_move.py --base c1ee55c^ --fn cap_zip --to src/sim/zipper.rs --rev HEAD
    python tools/verify_move.py --base HEAD --fn foo --to src/sim/foo.rs --from src/sim.rs
    python tools/verify_move.py --self-test
"""
from __future__ import annotations

import argparse
import difflib
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from _spawn import no_window

__all__ = [
    "FnBlock",
    "compare_blocks",
    "extract_functions",
    "main",
    "normalize_block",
]

#: 函数声明起始行（含可选可见性 / const / async / unsafe / extern "C"）；捕获缩进与函数名。
_FN_START_RE = re.compile(
    r"^([ \t]*)(?:pub(?:\s*\([^)]*\))?\s+)?"
    r"(?:(?:const|async|unsafe|extern(?:\s+\"[^\"]*\")?)\s+)*"
    r"fn\s+([A-Za-z_][A-Za-z0-9_]*)\b",
    re.MULTILINE,
)

#: 归一化时剥掉的可见性前缀（只作用于块的首行）。
_VIS_PREFIX_RE = re.compile(r"^([ \t]*)pub(?:\s*\([^)]*\))?\s+")

#: 非代码片段（注释 / raw 字符串 / 普通字符串 / 字符字面量）。
#: `(?P=hashes)` 反引用保证 `r#"…"#` 的结束定界符同一组 `#`；生命周期 `'a` 不匹配（无闭引号）。
_NONCODE_RE = re.compile(
    r"""
      //[^\n]*
    | /\*.*?\*/
    | (?:b?r)(?P<hashes>\#*)"(?P<rawbody>.*?)"(?P=hashes)
    | b?"(?:\\.|[^"\\])*"
    | b?'(?:\\(?:x[0-9A-Fa-f]{2}|u\{[0-9A-Fa-f]+\}|.)|[^'\\])'
    """,
    re.S | re.X,
)


@dataclass(frozen=True)
class FnBlock:
    """一段函数定义：名字、起始行号（1 起）、原始块文本。"""

    name: str
    line: int
    block: str


def _blank_noncode(text: str) -> str:
    """把注释/字符串/字符字面量替换成空格（**保留换行**），用于数括号与分号。"""
    def repl(m: re.Match[str]) -> str:
        return re.sub(r"[^\n]", " ", m.group(0))
    return _NONCODE_RE.sub(repl, text)


def extract_functions(text: str) -> list[FnBlock]:
    """提取一份 Rust 源码里的全部函数块（含嵌套/方法；`fn` 声明与带体函数都收）。

    边界判定在 `_blank_noncode` 之后的文本上做：从声明起点扫到「圆括号深度 0 且遇 `{` 或 `;`」，
    遇 `{` 则按花括号配对找到闭括号；遇 `;` 则是无体声明（trait 方法等），块到分号结束。
    """
    clean = _blank_noncode(text)
    spans = [(m.start(), m.end()) for m in _NONCODE_RE.finditer(text)]
    out: list[FnBlock] = []
    for m in _FN_START_RE.finditer(text):
        if any(s <= m.start() < e for s, e in spans):
            continue  # 文件注释块里形似 `fn name(` 的行不是真声明
        start = m.start()
        i = start
        depth_paren = 0
        open_idx = -1
        while i < len(clean):
            ch = clean[i]
            if ch == "(":
                depth_paren += 1
            elif ch == ")":
                depth_paren -= 1
            elif depth_paren == 0 and ch in "{;":
                open_idx = i
                break
            i += 1
        if open_idx < 0:
            continue
        if clean[open_idx] == ";":
            end = open_idx + 1
        else:
            depth = 1
            k = open_idx + 1
            while k < len(clean) and depth:
                if clean[k] == "{":
                    depth += 1
                elif clean[k] == "}":
                    depth -= 1
                k += 1
            if depth != 0:
                continue  # 括号不配对（文件截断/异常）：不收，不给半截证据
            end = k
        line = text.count("\n", 0, start) + 1
        out.append(FnBlock(m.group(2), line, text[start:end]))
    return out


def normalize_block(block: str) -> str:
    """归一化：首行去可见性前缀 → 整块去公共缩进 → 逐行去行尾空白 → 去首尾空行。"""
    lines = block.splitlines()
    if lines:
        lines[0] = _VIS_PREFIX_RE.sub(r"\1", lines[0], count=1)
    indents = [len(ln) - len(ln.lstrip(" \t")) for ln in lines if ln.strip()]
    cut = min(indents) if indents else 0
    out = [ln[cut:].rstrip() if ln.strip() else "" for ln in lines]
    while out and not out[0]:
        out.pop(0)
    while out and not out[-1]:
        out.pop()
    return "\n".join(out)


def compare_blocks(old: str, new: str) -> tuple[bool, str]:
    """比较两个原始块；返回 `(归一化后是否相同, 不一致时的 unified diff 文本)`。"""
    a, b = normalize_block(old).splitlines(), normalize_block(new).splitlines()
    if a == b:
        return True, ""
    diff = "\n".join(difflib.unified_diff(a, b, fromfile="base", tofile="target", lineterm=""))
    return False, diff


# ---------------------------------------------------------------- git 采集


def _git(root: Path, args: Sequence[str]) -> tuple[int, str]:
    """执行 git 命令，返回 `(exit code, stdout+stderr)`；不抛异常。"""
    try:
        proc = subprocess.run(["git", *args], cwd=str(root), stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                              errors="replace", **no_window())
    except OSError as exc:
        return 127, f"无法执行 git：{exc}"
    return proc.returncode, proc.stdout or ""


def _find_functions(root: Path, rev: str, src_path: str, fn_name: str) -> tuple[list[FnBlock], str]:
    """在 `rev:src_path` 里找名为 `fn_name` 的函数；返回 `(命中列表, 错误信息)`。"""
    rc, out = _git(root, ["show", f"{rev}:{src_path}"])
    if rc != 0:
        return [], f"取不到 {rev}:{src_path}"
    return [b for b in extract_functions(out) if b.name == fn_name], ""


def _base_src_files(root: Path, rev: str) -> tuple[list[str], str]:
    """`rev` 的 `src/` 下全部 `.rs` 相对路径。"""
    rc, out = _git(root, ["ls-tree", "-r", "--name-only", rev, "--", "src/"])
    if rc != 0:
        return [], f"git ls-tree {rev} 失败：{out.strip()[-120:]}"
    return [p.strip() for p in out.splitlines() if p.strip().endswith(".rs")], ""


def _read_target(root: Path, rel: str, rev: str | None) -> tuple[str | None, str]:
    """读目标文件：给了 `--rev` 读 git 对象，否则读工作树。"""
    if rev is not None:
        rc, out = _git(root, ["show", f"{rev}:{rel}"])
        if rc != 0:
            return None, f"取不到 {rev}:{rel}"
        return out, ""
    path = root / rel
    if not path.is_file():
        return None, f"工作树里没有 {rel}"
    return path.read_text(encoding="utf-8"), ""


# ---------------------------------------------------------------- 自检


def _self_test() -> int:
    """纯函数判据自检；任一失败 exit 1。"""
    failures: list[str] = []

    def check(label: str, ok: bool) -> None:
        if not ok:
            failures.append(label)

    base_src = """\
impl Sim {
    pub fn cap_zip(&self, a: u32) -> bool {
        let s = "brace } in string";
        if a > 0 {
            return true;
        }
        false
    }
}
"""
    moved_src = """\
pub(super) fn cap_zip(&self, a: u32) -> bool {
    let s = "brace } in string";
    if a > 0 {
        return true;
    }
    false
}
"""
    found = [b for b in extract_functions(base_src) if b.name == "cap_zip"]
    check("能提取 impl 内方法", len(found) == 1)
    if len(found) == 1:
        ok, diff = compare_blocks(found[0].block, moved_src.strip("\n"))
        check("pub → pub(super) + 缩进变化归一化后相同", ok and diff == "")
        # 改一个字符必须判差异。
        changed = moved_src.replace("a > 0", "a >= 0")
        ok2, diff2 = compare_blocks(found[0].block, changed)
        check("体内一个字符变化必判差异", not ok2 and "a >= 0" in diff2)
        # 字符串里的 `}` 不影响边界（块必须收在函数闭括号，而不是字符串处）。
        check("字符串里的 `}` 不破坏块边界", found[0].block.rstrip().endswith("}"))
    # trait 无体声明：块到分号。
    trait_src = "trait T {\n    fn go(&self, x: u32) -> bool;\n}\n"
    trait_fns = [b for b in extract_functions(trait_src) if b.name == "go"]
    check("无体 fn 声明到分号结束", len(trait_fns) == 1 and trait_fns[0].block.endswith(";"))
    # 注释/raw 字符串里的花括号不参与计数。
    raw_src = 'fn x() -> &\'static str {\n    let a = r#"}"#;\n    // }\n    "}"\n}\n'
    raw_fns = [b for b in extract_functions(raw_src) if b.name == "x"]
    check("raw 字符串/注释里的花括号不破坏边界",
          len(raw_fns) == 1 and raw_fns[0].block.rstrip().endswith("}"))
    # 可见性剥离：两侧都带不同可见性也相同。
    check("归一化剥掉 pub(crate)/pub(super) 前缀",
          normalize_block("    pub(crate) fn f() {}") == normalize_block("pub(super) fn f() {}") == "fn f() {}")
    # 函数体差异必须进入 diff。
    ok3, _ = compare_blocks("fn f() { 1 }", "fn f() { 2 }")
    check("不同函数体判差异", not ok3)

    if failures:
        print(f"[FAIL] verify_move 自检失败 {len(failures)} 项：", file=sys.stderr)
        for label in failures:
            print(f"  - {label}", file=sys.stderr)
        return 1
    print("[OK] verify_move 自检通过：提取边界/归一化/差异判定/字符串注释干扰 8 组判据全绿")
    return 0


# ---------------------------------------------------------------- CLI


def main(argv: list[str] | None = None) -> int:
    """CLI 入口：返回三值退出码（0 相同 / 1 有差异 / 2 无法判定）。"""
    ap = argparse.ArgumentParser(
        description="可复用搬移验证器：base 侧某 fn 与目标文件同名 fn 归一化后是否逐行相同"
    )
    ap.add_argument("--base", default=None, help="基线提交 rev（必填；纯搬移前的版本）")
    ap.add_argument("--fn", dest="fn_name", required=False, help="函数名（如 hop_admissible）")
    ap.add_argument("--to", dest="to_file", help="搬移后的目标文件（相对仓库根，如 src/sim/routing.rs）")
    ap.add_argument("--from", dest="from_file", default=None,
                    help="基线侧旧文件（相对仓库根；base 侧同名候选多于 1 个时必填）")
    ap.add_argument("--rev", default=None,
                    help="目标侧的 rev（缺省读工作树；评审时可用 --rev HEAD）")
    ap.add_argument("--root", default=None, help="仓库根（默认本脚本的上一级）")
    ap.add_argument("--self-test", action="store_true", help="只跑纯函数判据自检")
    args = ap.parse_args(argv)

    if args.self_test:
        return _self_test()
    if not args.base or not args.fn_name or not args.to_file:
        ap.error("必须给 --base / --fn / --to（或 --self-test）")

    root = Path(args.root).resolve() if args.root else Path(__file__).resolve().parent.parent
    rc, out = _git(root, ["rev-parse", "--verify", f"{args.base}^{{commit}}"])
    if rc != 0:
        print(f"[无法判定] verify_move：取不到基线提交 {args.base}（{out.strip()[-120:]}）", file=sys.stderr)
        return 2

    # 1) 基线侧：找同名 fn。
    if args.from_file:
        candidates = [args.from_file]
    else:
        candidates, err = _base_src_files(root, args.base)
        if err:
            print(f"[无法判定] verify_move：{err}", file=sys.stderr)
            return 2
    old_hits: list[tuple[str, FnBlock]] = []
    for rel in candidates:
        hits, err = _find_functions(root, args.base, rel, args.fn_name)
        if err:
            continue
        old_hits += [(rel, b) for b in hits]
    if not old_hits:
        print(f"[无法判定] verify_move：{args.base} 的 src/ 里找不到 fn {args.fn_name}"
              f"（找不到旧函数 ≠ 搬移成立）", file=sys.stderr)
        return 2
    if len(old_hits) > 1:
        print(f"[无法判定] verify_move：{args.base} 里 fn {args.fn_name} 有 {len(old_hits)} 个候选，"
              f"请用 --from 指明旧文件：", file=sys.stderr)
        for rel, b in old_hits:
            print(f"  - {rel}:{b.line}", file=sys.stderr)
        return 2
    old_file, old_block = old_hits[0]

    # 2) 目标侧。
    target_text, err = _read_target(root, args.to_file, args.rev)
    if target_text is None:
        print(f"[无法判定] verify_move：{err}", file=sys.stderr)
        return 2
    new_hits = [b for b in extract_functions(target_text) if b.name == args.fn_name]
    if not new_hits:
        print(f"[无法判定] verify_move：{args.to_file} 里找不到 fn {args.fn_name}", file=sys.stderr)
        return 2
    if len(new_hits) > 1:
        print(f"[无法判定] verify_move：{args.to_file} 里 fn {args.fn_name} 有 {len(new_hits)} 个候选"
              f"（行 {', '.join(str(b.line) for b in new_hits)}）—— 无法唯一判定", file=sys.stderr)
        return 2
    new_block = new_hits[0]
    where_new = f"{args.to_file}:{new_block.line}" + (f"@{args.rev}" if args.rev else "")

    ok, diff = compare_blocks(old_block.block, new_block.block)
    lines = len(normalize_block(old_block.block).splitlines())
    if ok:
        print(f"[OK] fn {args.fn_name}：{old_file}:{old_block.line}@{args.base} ≡ {where_new} "
              f"（归一化可见性与缩进后 {lines} 行逐行相同）")
        return 0
    print(f"[FAIL] fn {args.fn_name}：{old_file}:{old_block.line}@{args.base} ≠ {where_new} "
          f"（归一化后仍有差异）:")
    print(diff)
    return 1


if __name__ == "__main__":
    sys.exit(main())
