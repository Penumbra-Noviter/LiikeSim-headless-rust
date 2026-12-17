#!/usr/bin/env python3
"""api_surface_check —— 「纯搬移」偷偷收窄公共 API 的机械守卫（/retro #3，2026-12-18）。

事故背景（批次 126 / T-126B）：`hop_admissible` 从 `pub fn` 改成 `pub(super) fn`，
票面与共识都写「纯搬移、只加 pub(super)」，四轴评审的 Standards 轴才发现这是公共契约变更、
修复轮才改回 `pub fn`。这类「删掉/收窄一个 pub 项」是固定语法模式，完全可以机械抓。

判定（`base..head` 两提交间 `src/` 的 public 项集合差）：
- 从 base / head 各自**逐文件解析**显式 `pub` 项（`pub`、`pub(crate)`、`pub(super)`、`pub(in …)`）：
  `fn` / `struct` / `enum` / `union` / `trait` / `type` / `const` / `static` / `mod` + 公开字段；
- 规范化签名（折叠空白，**保留可见性** ⇒ `pub fn` → `pub(super) fn` 签名不同）后取集合差：
  `removed = old - new` 即「被删除、被收窄或被改签名的 public 项」（跨文件搬移不误报：
  同一签名出现在新增侧即抵掉）；
- `removed` 里的每一项都必须在**本次提交说明**里用 `API-SURFACE: <name>[, <name>…]` 一行声明
  （或写在本次提交**新增**的 `.api-surface-allow` 行里）；未声明 ⇒ exit 1；
- 提交说明里声称「纯搬移 / 纯移动 / pure move」却存在 `removed`（无论是否声明）⇒ exit 1
  （自相矛盾：纯搬移不该删 public 项；确属 API 变更就改说明或改代码）。

退出码三值（沿用 `gate.py` 契约）：`0` 无未声明移除 / `1` 有违规 / `2` **无法判定**
（git 不可用、rev 取不到、`git diff` 失败）。

**能力边界**（不得据「绿」宣称公共 API 稳定）：不解析 `pub use` 重导出、trait 内隐式公开的
方法签名、宏生成的项；只认「显式 `pub` 项签名」这一固定语法模式——定向拦 T-126B 那一类，
不替代四轴评审。

用法::

    python scripts/api_surface_check.py                      # 比较 HEAD^..HEAD
    python scripts/api_surface_check.py --base HEAD~3 --head HEAD
    python scripts/api_surface_check.py --self-test
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

__all__ = [
    "ApiItem",
    "DECLARE_MARKER",
    "declared_from_message",
    "evaluate",
    "extract_api_items",
    "main",
]

#: 提交说明里的声明前缀（例：`API-SURFACE: hop_admissible 收窄为 pub(super)`）。
DECLARE_MARKER = "API-SURFACE"

#: 显式可见性前缀：`pub` / `pub(crate)` / `pub(super)` / `pub(in path)`。
_PUB = r"pub(?:\s*\([^)]*\))?"

#: 条目的声明起始行：`pub [const|async|unsafe|extern "C"] <kind> <name>`。
_ITEM_RE = re.compile(
    r"^[ \t]*" + _PUB + r"\s+"
    r"(?:(?:const|async|unsafe|extern(?:\s+\"[^\"]*\")?)\s+)*"
    r"(fn|struct|enum|union|trait|type|const|static|mod)\s+"
    r"([A-Za-z_][A-Za-z0-9_]*)"
)

#: 公开字段：`pub name: Type` / `pub(crate) name: Type`（不含上述 kind 关键字开头的行）。
_FIELD_RE = re.compile(
    r"^[ \t]*" + _PUB + r"\s+"
    r"(?!fn\b|struct\b|enum\b|union\b|trait\b|type\b|const\b|static\b|mod\b|use\b)"
    r"([A-Za-z_][A-Za-z0-9_]*)\s*:"
)

#: 「纯搬移」票面声明的词形；匹配前会看前缀是否是否定式（`非纯搬移` / `不是纯搬移`）。
_PURE_MOVE_RE = re.compile(r"(纯搬移|纯移动|pure[\s-]*move)", re.IGNORECASE)
_NEGATIONS = ("非", "不是", "并非", "不", "no ", "not ")

_DECL_LINE_RE = re.compile(r"^\s*API-SURFACE\s*[:：]\s*(.+)$", re.IGNORECASE)


@dataclass(frozen=True)
class ApiItem:
    """一个 public 项的规范化签名：`(名称, 种类, 折叠空白后的整段声明)`。"""

    name: str
    kind: str
    signature: str

    def label(self) -> str:
        """人读标签（`fn hop_admissible`）。"""
        return f"{self.kind} {self.name}"


def _normalize(text: str) -> str:
    """折叠空白（换行/缩进/多空格）成单空格并去首尾空白。"""
    return re.sub(r"\s+", " ", text).strip()


def _strip_line_comments(line: str) -> str:
    """只用于判括号深度/终止符：去掉 `//` 之后的内容（签名头里极少出现块注释/字符串）。"""
    idx = line.find("//")
    return line if idx < 0 else line[:idx]


def extract_api_items(text: str) -> list[ApiItem]:
    """从一份 Rust 源码里提取全部显式 `pub` 项（含多行签名的完整声明头）。

    多行签名从起始行一直收拢到「括号/方括号深度为 0 且出现 `{` 或 `;`」的那一行为止；
    公开字段按单行签名收。**不提取 `pub use`**（见模块 docstring 能力边界）。
    """
    lines = text.splitlines()
    items: list[ApiItem] = []
    i = 0
    while i < len(lines):
        line = lines[i]
        m = _ITEM_RE.match(line)
        if m:
            kind, name = m.group(1), m.group(2)
            j = i
            depth = 0
            parts: list[str] = []
            while j < len(lines):
                cur = lines[j]
                parts.append(cur)
                code = _strip_line_comments(cur)
                depth += code.count("(") - code.count(")") + code.count("[") - code.count("]")
                if depth <= 0 and ("{" in code or ";" in code):
                    break
                if j - i >= 80:  # 防御：异常长的声明不该把整个文件吞掉
                    break
                j += 1
            items.append(ApiItem(name, kind, _normalize(" ".join(parts))))
            i = j + 1
            continue
        fm = _FIELD_RE.match(line)
        if fm:
            items.append(ApiItem(fm.group(1), "field", _normalize(line)))
        i += 1
    return items


def declared_from_message(message: str) -> list[str]:
    """提交说明里所有 `API-SURFACE:` 行的声明正文（不含前缀，逐行返回）。"""
    out: list[str] = []
    for raw in message.splitlines():
        m = _DECL_LINE_RE.match(raw)
        if m:
            out.append(m.group(1))
    return out


def _mentions(decl_text: str, name: str) -> bool:
    """`name` 是否以完整标识符形态出现在声明正文里（防 `hop` 误配 `hop_admissible`）。"""
    return re.search(rf"(?<![A-Za-z0-9_]){re.escape(name)}(?![A-Za-z0-9_])", decl_text) is not None


def claims_pure_move(message: str) -> bool:
    """提交说明是否声称「纯搬移 / 纯移动 / pure move」（否定式如「不是纯搬移」不算）。"""
    for m in _PURE_MOVE_RE.finditer(message):
        before = message[max(0, m.start() - 4): m.start()]
        if any(neg in before for neg in _NEGATIONS):
            continue
        return True
    return False


def evaluate(old_items: Iterable[ApiItem], new_items: Iterable[ApiItem], message: str,
             allow_names: Iterable[str] = ()) -> tuple[list[ApiItem], list[ApiItem], bool]:
    """集合差 → `(removed, undeclared, pure_move_claim)`。

    `removed` = old - new（签名含可见性，收窄/改签名/删除都会落入）；
    `undeclared` = `removed` 中既不在 `API-SURFACE:` 行也不在预声明名单里的项；
    `pure_move_claim` = 提交说明是否声称纯搬移（用于「纯搬移票面声明对账」）。
    """
    old_set, new_set = set(old_items), set(new_items)
    removed = sorted(old_set - new_set, key=lambda it: (it.name, it.kind, it.signature))
    decl_lines = declared_from_message(message)
    allow = set(allow_names)
    undeclared = [
        it for it in removed
        if it.name not in allow and not any(_mentions(d, it.name) for d in decl_lines)
    ]
    return removed, undeclared, claims_pure_move(message)


# ---------------------------------------------------------------- git 采集


def _git(root: Path, args: Sequence[str]) -> tuple[int, str]:
    """执行 git 命令，返回 `(exit code, stdout+stderr)`；不抛异常。"""
    try:
        proc = subprocess.run(["git", *args], cwd=str(root), stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                              errors="replace")
    except OSError as exc:
        return 127, f"无法执行 git：{exc}"
    return proc.returncode, proc.stdout or ""


def _show(root: Path, rev: str, path: str) -> str | None:
    """取 `rev:path` 的文本；对象不存在返回 None。"""
    rc, out = _git(root, ["show", f"{rev}:{path}"])
    return out if rc == 0 else None


def collect_src_items(root: Path, base: str, head: str) -> tuple[set[ApiItem] | None,
                                                                 set[ApiItem] | None, str]:
    """取 base/head 两侧 `src/` 里「本次 diff 涉及文件」的 public 项集合。

    只解析 diff 涉及的文件（未变文件两侧相同，不影响集合差）；`--no-renames` 让改名同时
    出现旧路径删除 + 新路径新增，跨文件搬移靠两侧集合自然抵掉。
    """
    rc, out = _git(root, ["diff", "--name-only", "--no-renames", f"{base}..{head}", "--", "src/"])
    if rc != 0:
        return None, None, f"git diff 失败：{out.strip()[-200:]}"
    paths = [ln.strip() for ln in out.splitlines() if ln.strip()]
    old_items: set[ApiItem] = set()
    new_items: set[ApiItem] = set()
    for path in paths:
        old_text = _show(root, base, path)
        new_text = _show(root, head, path)
        if old_text:
            old_items |= set(extract_api_items(old_text))
        if new_text:
            new_items |= set(extract_api_items(new_text))
    return old_items, new_items, ""


def _parse_allow_text(text: str) -> set[str]:
    """预声明文件正文 → 名字集合（`#` 起注释；每行第一个 token 为名字）。"""
    names: set[str] = set()
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        token = re.split(r"[\s,]+", line)[0]
        if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", token):
            names.add(token)
    return names


def _newly_declared_names(root: Path, base: str, head: str, rel: str) -> set[str]:
    """预声明文件里**本次提交新增**的名字（旧行不算——否则会变永久免检口子）。"""
    head_text = _show(root, head, rel)
    if head_text is None:
        return set()
    head_names = _parse_allow_text(head_text)
    base_text = _show(root, base, rel)
    base_names = _parse_allow_text(base_text) if base_text is not None else set()
    return head_names - base_names


def _commit_message(root: Path, head: str) -> tuple[str | None, str]:
    """取 `head` 的完整提交说明（`%B`）；失败返回 `(None, 原因)`。"""
    rc, out = _git(root, ["log", "-1", "--format=%B", head])
    if rc != 0:
        return None, f"git log 取不到 {head} 的提交说明：{out.strip()[-120:]}"
    return out, ""


# ---------------------------------------------------------------- 自检


_SAMPLE_OLD = """\
pub fn hop_admissible(edge: u32, lane: u32, type_id: u32) -> bool {
    lane_open(edge, lane)
}

pub struct Keep {
    pub a: u32,
    pub(crate) b: u32,
}
"""

_SAMPLE_NARROWED = """\
pub(super) fn hop_admissible(edge: u32, lane: u32, type_id: u32) -> bool {
    lane_open(edge, lane)
}

pub struct Keep {
    pub(crate) a: u32,
    pub(crate) b: u32,
}
"""


def _self_test() -> int:
    """纯函数判据自检：该红的红、该绿的绿；任一失败 exit 1。"""
    failures: list[str] = []

    def check(label: str, ok: bool) -> None:
        if not ok:
            failures.append(label)

    old = extract_api_items(_SAMPLE_OLD)
    narrowed = extract_api_items(_SAMPLE_NARROWED)
    # 1) 收窄：pub fn → pub(super) fn 与 pub 字段 → pub(crate) 字段都必须判成 removed。
    removed, undeclared, _ = evaluate(old, narrowed, "")
    check("收窄 pub fn 与 pub 字段被移除判定抓到",
          {it.name for it in removed} == {"hop_admissible", "a"} and len(undeclared) == 2)
    # 2) 未变项：struct Keep 与 pub(crate) b 字段不落 removed。
    check("未变项不进 removed", all(it.name not in ("Keep", "b") for it in removed))
    # 3) 纯搬移（签名不变、A 文件搬到 B 文件）：两侧集合并集相抵，removed 为空。
    a_old = "pub fn hop_admissible(edge: u32) -> bool {\n    true\n}\n"
    b_old = "pub fn other() {}\n"
    old_all = set(extract_api_items(a_old)) | set(extract_api_items(b_old))
    new_all = set(extract_api_items(a_old + b_old))  # 新文件 B 同时含两者、A 已清空
    moved_removed, moved_undeclared, _ = evaluate(old_all, new_all, "")
    check("跨文件纯搬移不报 removed",
          not moved_removed and not moved_undeclared)
    # 4) 提交说明声明：`API-SURFACE:` 行里出现名字即豁免。
    _, declared_undeclared, _ = evaluate(
        old, narrowed, "refactor: x\n\nAPI-SURFACE: hop_admissible 收窄为 pub(super), a")
    check("API-SURFACE 行声明后 undeclared 为空", not declared_undeclared)
    # 5) 名称须完整标识符匹配：`hop` 不能豁免 `hop_admissible`。
    _, partial_undeclared, _ = evaluate(old, narrowed, "API-SURFACE: hop")
    check("API-SURFACE: hop 不豁免 hop_admissible", len(partial_undeclared) == 2)
    # 6) 预声明名单生效。
    _, allow_undeclared, _ = evaluate(old, narrowed, "", ["hop_admissible", "a"])
    check("预声明名单生效", not allow_undeclared)
    # 7) 「纯搬移」声称 + 有 removed ⇒ 对账信号为真；否定式不算。
    check("声称纯搬移被识别", claims_pure_move("refactor(sim): 纯搬移 hop_admissible"))
    check("否定式『不是纯搬移』不算声称", not claims_pure_move("fix: 不是纯搬移，是收窄"))
    check("英文 pure move 被识别", claims_pure_move("refactor: pure-move helpers"))
    # 8) 多行签名：参数改一个字也要判签名变化；不乱拆。
    a = extract_api_items("pub fn many(\n    a: u32,\n    b: u32,\n) -> bool {\n    true\n}\n")
    b = extract_api_items("pub fn many(\n    a: u32,\n    b: u64,\n) -> bool {\n    true\n}\n")
    check("多行签名折叠后可比且能发现参数变化",
          len(a) == len(b) == 1 and a[0] != b[0] and a[0].name == "many")
    c = extract_api_items("pub fn many(\n    a: u32,\n    b: u32,\n) -> bool {\n    true\n}\n")
    check("同一多行签名相等", a == c)
    # 9) 私有项不进入 API 面。
    private = extract_api_items("fn hidden() {}\nstruct AlsoPrivate;\n")
    check("私有项不被提取", not private)

    if failures:
        print(f"[FAIL] api_surface_check 自检失败 {len(failures)} 项：", file=sys.stderr)
        for label in failures:
            print(f"  - {label}", file=sys.stderr)
        return 1
    print("[OK] api_surface_check 自检通过：收窄/搬移/声明/纯搬移对账/多行签名/私有项 9 组判据全绿")
    return 0


# ---------------------------------------------------------------- CLI


def main(argv: list[str] | None = None) -> int:
    """CLI 入口：返回三值退出码（0 通过 / 1 违规 / 2 无法判定）。"""
    ap = argparse.ArgumentParser(
        description="public API 面收窄/删除的机械守卫（/retro #3）：比较 base..head 的 src/ 显式 pub 项"
    )
    ap.add_argument("--base", default="HEAD^", help="基线提交（默认 HEAD^）")
    ap.add_argument("--head", default="HEAD", help="目标提交（默认 HEAD）")
    ap.add_argument("--root", default=None, help="仓库根（默认本脚本的上一级）")
    ap.add_argument("--message", default=None,
                    help="覆盖提交说明（演练/自检用；缺省取 `git log -1 --format=%%B <head>`）")
    ap.add_argument("--declarations", default=".api-surface-allow",
                    help="预声明文件（相对仓库根；只认本次提交新增行；默认 .api-surface-allow）")
    ap.add_argument("--self-test", action="store_true", help="只跑纯函数判据自检")
    args = ap.parse_args(argv)

    if args.self_test:
        return _self_test()

    root = Path(args.root).resolve() if args.root else Path(__file__).resolve().parent.parent
    for rev in (args.base, args.head):
        rc, out = _git(root, ["rev-parse", "--verify", f"{rev}^{{commit}}"])
        if rc != 0:
            print(f"[无法判定] api_surface_check：取不到提交 {rev}（{out.strip()[-120:]}）"
                  f"—— 无法判定 ≠ 通过", file=sys.stderr)
            return 2

    old_items, new_items, err = collect_src_items(root, args.base, args.head)
    if old_items is None or new_items is None:
        print(f"[无法判定] api_surface_check：{err}", file=sys.stderr)
        return 2

    if args.message is not None:
        message = args.message
    else:
        message, err = _commit_message(root, args.head)
        if message is None:
            print(f"[无法判定] api_surface_check：{err}", file=sys.stderr)
            return 2

    allow_names = _newly_declared_names(root, args.base, args.head, args.declarations)
    removed, undeclared, pure_claim = evaluate(old_items, new_items, message, allow_names)
    scope = f"{args.base}..{args.head}"
    print(f"api_surface_check：{scope} 的 src/ diff；diff 外文件的 public 项不参与集合差；"
          f"旧侧 public 项 {len(old_items)} / 新侧 {len(new_items)}；"
          f"移除或改签名 {len(removed)} 个（已声明 {len(removed) - len(undeclared)}）")

    violations = False
    if pure_claim and removed:
        violations = True
        print("[FAIL] 提交说明声称「纯搬移 / 纯移动 / pure move」，但 public 项有删除/收窄/改签名：")
        for it in removed:
            print(f"  - {it.label()}：`{it.signature}`")
        print("  ⇒ 纯搬移不该动 public 合同：要么改回签名（只挪位置），要么把提交说明改成真实的 API 变更。")
    if undeclared:
        violations = True
        print("[FAIL] 以下 public 项被删除 / 收窄 / 改签名，但未在提交说明或本次新增的预声明文件行里声明：")
        for it in undeclared:
            print(f"  - {it.label()}：`{it.signature}`")
        print(f"  声明方式：提交说明里加一行 `{DECLARE_MARKER}: <name>[, <name>…]`"
              f"（或在本次提交新增 `{args.declarations}` 行）；声明时写清是收窄还是删除。")
    if violations:
        return 1

    if removed:
        print(f"[OK] {len(removed)} 个 public 项变更均已在提交说明/预声明文件里显式声明（非纯搬移声明）")
    else:
        print("[OK] 未发现 public 项的删除 / 收窄 / 改签名（纯搬移不误报）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
