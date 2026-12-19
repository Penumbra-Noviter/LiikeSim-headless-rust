#!/usr/bin/env python
"""doc_sync —— liikesim-rs 文档机械防漂移。

只维护**机械标记**（可机器复算的事实），不生成任何叙述：

    src_size           src/ 各文件行数（CODE_WIKI.md §1）
    test_list          测试函数清单与位置（CODE_WIKI.md §9）
    env_switch_count   源码里的 `LS_*` 开关与文档登记的差异（CODE_WIKI.md §6）
    tools_count        tools/ 脚本数与文档登记的差异（CODE_WIKI.md §7）

另有不做标记的**引用自检**：所有文档里反引号包住的仓库相对路径必须真实存在。

用法：
    python scripts/doc_sync.py --check     # 漂移则非零退出（收尾/CI 用）
    python scripts/doc_sync.py --check --skip-runs-refs  # CI 干净克隆：跳过 gitignored 的 runs/ 引用存在性
    python scripts/doc_sync.py --write     # 重算并写回机械标记
    python scripts/doc_sync.py --verbose   # 额外打印引用自检明细

标记格式（写在 CODE_WIKI.md 里，``--write`` 会替换 begin/end 之间的内容）::

    <!-- doc_sync:begin src_size -->
    ...
    <!-- doc_sync:end -->

叙述部分的防漂移**不归本脚本管**（规模悖论）：那靠文件级引用校验 + code review。
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

__all__ = [
    "MARKER_BEGIN",
    "MARKER_END",
    "SCAN_ROOTS",
    "DocSync",
    "main",
]

MARKER_BEGIN = "<!-- doc_sync:begin {name} -->"
MARKER_END = "<!-- doc_sync:end -->"

#: 机械标记的**宿主文件**（相对仓库根）。
#: `test_list` 单独成文件：约 700 行机器表格会把 CODE_WIKI 正文淹没
#: （2026-12-10 文档治理分卷，见 `DOCUMENTATION_STANDARDS.md` §二）。
MARKER_FILES = {
    "src_size": "CODE_WIKI.md",
    "test_list": "wiki/test-list.md",
    "env_switch_count": "CODE_WIKI.md",
    "tools_count": "CODE_WIKI.md",
}

#: 会被扫描到的文档（README 只做导航，但仍校验它的链接）。
#: 覆盖面 = 根 8 + `devlog/` 24（23 份归档 + INDEX）+ `reference/` 3 + `wiki/` 10 = **45**
#: （`docgov2` 批次 2026-12-10 扩面；2026-12-15 批次 106 分卷后追加
#: `devlog/2026-12-batches89-75.md` 与 `wiki/` 6 份新分卷；2026-12-16 批次 112 收口追加
#: `devlog/2026-12-batches112-108.md`；2026-12-18 `/retro` #5/#6 补登 `devlog/2026-12-batches118-112.md`、
#: 新增 `devlog/2026-12-batches125-119.md` / `reference/known-differences-1-20.md` / `wiki/constraints.md`；
#: 2026-12-18 再新增 `reference/adr.md` / `wiki/switches.md`；批次 131 收尾新增
#: `devlog/2026-12-batches130-128.md`；批次 132 收尾新增 `devlog/2026-12-batches132-131.md`；
#: 批次 134 收尾新增 `devlog/2026-12-batches134-132.md`；批次 139 收尾新增 `devlog/2026-12-batches138-135.md`）。
#: **显式列举，不用 glob 动态发现**——动态发现会让「新增一份分卷文档」变成
#: 静默扩面（没人 review 过覆盖面变化），且 `--root` 探针会随目录内容抖动。
#: 新增分卷文档时必须在此显式追加一行。
#:
#: **标记区内引用不进入校验面**：本脚本的 `check_refs` 对每份文档先 `_strip_markers`
#: 剥掉 `<!-- doc_sync:begin … end -->` 区块再取反引号引用。`wiki/test-list.md`
#: **整份处于 `test_list` 标记区内** ⇒ 它的反引号路径被整块剥离，
#: **一条都不进入校验面**。把它列进 `DOCS` 的价值是：它自身作为被引用文件
#: （`CODE_WIKI.md §9` 等指向它）时仍可校验存在性；以及标记区外若新增叙述引用即被覆盖。
#: 校验面去重对/出现次数随文档演进，不再在注释里写死手工数字（2026-12-15 清理）。
DOCS = (
    # 根 8
    "README.md",
    "CODE_WIKI.md",
    "PROJECT_REFERENCE.md",
    "DEV_LOG.md",
    "TO-TICKETS.md",
    "TECH_DEBT.md",
    "AGENTS.md",
    "DOCUMENTATION_STANDARDS.md",
    # devlog/ 8（含 INDEX；2026-12-10 年代归档）
    "devlog/INDEX.md",
    "devlog/2026-11-calibration-rounds.md",
    "devlog/2026-11-m1-m2.md",
    "devlog/2026-11-t001.md",
    "devlog/2026-12-m3-m4.md",
    "devlog/2026-12-m5-m6.md",
    "devlog/2026-12-t002-diagnostics.md",
    "devlog/2026-12-t801-cleanup2.md",
    # devlog/ 批次分卷 6 份（批次 85 分卷：DEV_LOG 批次 74 及更早）
    "devlog/2026-12-batches74-62.md",
    "devlog/2026-12-batches61-51.md",
    "devlog/2026-12-batches51-40.md",
    "devlog/2026-12-batches39-34.md",
    "devlog/2026-12-batches32-28.md",
    "devlog/2026-12-batches27-24.md",
    # devlog/ 批次分卷 1 份（2026-12-15 分卷：DEV_LOG 批次 89–75）
    "devlog/2026-12-batches89-75.md",
    "devlog/2026-12-batches108-90.md",
    # devlog/ 批次分卷 1 份（2026-12-16 批次 112 收口分卷：DEV_LOG 批次 108–111）
    "devlog/2026-12-batches112-108.md",
    # devlog/ 批次分卷 2 份（2026-12-18 /retro #5/#6 补登：118–112 之前漏列；125–119 本次滚动）
    "devlog/2026-12-batches118-112.md",
    "devlog/2026-12-batches125-119.md",
    # devlog/ 批次分卷（2026-12-18 批次 128 收尾滚动：DEV_LOG 批次 127 / 门禁调整 / 批次 126）
    "devlog/2026-12-batches127-126.md",
    # devlog/ 批次分卷（2026-12-18 批次 131 收尾滚动：DEV_LOG 批次 130–128）
    "devlog/2026-12-batches130-128.md",
    # devlog/ 批次分卷（2026-12-18 批次 132 收尾滚动：DEV_LOG 批次 131 + 2026-12-18 维护节）
    "devlog/2026-12-batches132-131.md",
    # devlog/ 批次分卷（2026-12-19 批次 134 收尾滚动：DEV_LOG 批次 133–132）
    "devlog/2026-12-batches134-132.md",
    # devlog/ 批次分卷（2026-12-19 批次 139 收尾滚动：DEV_LOG 批次 138–135）
    "devlog/2026-12-batches138-135.md",
    # reference/ 3（已知差异主文件 + #1–#20 分卷 + ADR 全文；2026-12-18）
    "reference/known-differences.md",
    "reference/known-differences-1-20.md",
    "reference/adr.md",
    # wiki/ 10（test-list.md 见上方标记区边界说明；constraints.md 为 CODE_WIKI §3 分卷；switches.md 为 §6 分卷）
    "wiki/socket-api.md",
    "wiki/switches.md",
    "wiki/test-list.md",
    "wiki/modules.md",
    "wiki/reverse-map.md",
    "wiki/vsl.md",
    "wiki/data-formats.md",
    "wiki/test-organization.md",
    "wiki/debugging.md",
    "wiki/constraints.md",
)

#: 引用自检时视为「仓库相对路径」的根。
#: 注意**不含 `docs/`**：本项目文档里的 `docs/03` 指逆向源 `F:\rs\docs`，不在本仓库内。
SCAN_ROOTS = ("src/", "tools/", "scripts/", "bin/", "runs/")

#: 仅本机保留、不入库（gitignore）的内部开发历程文档。
#: 干净克隆/CI 里它们不存在；`--skip-private-docs` 时跳过它们的引用校验与 G1 读取检查。
PRIVATE_DOCS = frozenset({"AGENTS.md", "DEV_LOG.md", "TO-TICKETS.md", "TECH_DEBT.md"})


class DocSync:
    """对单个仓库根做文档机械校验与标记写回。"""

    def __init__(self, root: Path, *, skip_runs_refs: bool = False,
                 skip_private_docs: bool = False) -> None:
        self.root = root
        #: CI 干净克隆没有 gitignored 的 `runs/` 本地产物；True 时跳过 `runs/` 引用存在性。
        self.skip_runs_refs = skip_runs_refs
        #: 干净克隆没有 gitignored 的内部开发历程文档（PRIVATE_DOCS）；True 时跳过缺失检查。
        self.skip_private_docs = skip_private_docs
        self.wiki = root / "CODE_WIKI.md"
        #: 最近一次 `check_g1_consistency` 的判定面摘要行（供 CLI 成功时打印）。
        self.g1_summary = ""
        #: 最近一次 `check_ls_consistency` 的判定面摘要行（供 CLI 成功时打印）。
        self.ls_summary = ""

    # ---------------------------------------------------------------- 采集

    def src_files(self) -> list[tuple[str, int]]:
        """返回 `[(相对路径, 行数)]`，按路径排序（含 `src/bin/`）。"""
        out: list[tuple[str, int]] = []
        for p in sorted((self.root / "src").rglob("*.rs")):
            rel = p.relative_to(self.root).as_posix()
            out.append((rel, len(p.read_text(encoding="utf-8").splitlines())))
        return out

    def tests(self) -> list[tuple[str, str]]:
        """返回 `[(测试函数名, "文件:行号")]`。"""
        out: list[tuple[str, str]] = []
        pat = re.compile(r"#\[test\]\s*\n\s*(?:async\s+)?fn\s+(\w+)")
        for p in sorted((self.root / "src").rglob("*.rs")):
            rel = p.relative_to(self.root).as_posix()
            text = p.read_text(encoding="utf-8")
            for m in pat.finditer(text):
                line = text[: m.start()].count("\n") + 1
                out.append((m.group(1), f"{rel}:{line}"))
        return out

    #: 开关名的正则。**末尾不能是下划线、也不能紧跟下划线**，否则文档里的通配写法
    #: （`LS_NO_*` / `LS_LC_*`）会被截断成 `LS_NO` / `LS_LC` 这类假开关名，造成假漂移。
    SWITCH_RE = re.compile(r"LS_[A-Z][A-Z0-9_]*[A-Z0-9](?!_)")

    def src_switches(self) -> set[str]:
        """源码里出现过的 `LS_*` 开关名（去重）。"""
        names: set[str] = set()
        for p in sorted((self.root / "src").rglob("*.rs")):
            names |= set(self.SWITCH_RE.findall(p.read_text(encoding="utf-8")))
        return names

    def doc_switches(self) -> set[str]:
        """文档里登记过的 `LS_*` 开关名（去重）。

        **必须剔除机械标记区**：`env_switch_count` 的内容本身会列出「未登记」的开关名，
        若把它算进来，下一次校验就会认为自己已登记 → 自指漂移。

        **删除线 `~~…~~` 视为「已退役的旧名」**：开关改名后文档常留一行历史注记
        （如 `~~`LS_NO_MANDATORY_SLOW`~~` 已改名为 `LS_MANDATORY_SLOW`），它不是登记项；
        若不剔除，标记会把它误报成「文档有、源码无（疑似过时）」的假阳性。
        """
        text = self._strip_markers(self.wiki.read_text(encoding="utf-8"))
        text = re.sub(r"~~.*?~~", "", text, flags=re.S)
        return set(self.SWITCH_RE.findall(text))

    @staticmethod
    def _strip_markers(text: str) -> str:
        """去掉所有 `<!-- doc_sync:begin ... -->` … `<!-- doc_sync:end -->` 区块。"""
        return re.sub(r"<!-- doc_sync:begin [^>]+-->.*?<!-- doc_sync:end -->",
                      "", text, flags=re.S)

    def tools(self) -> list[str]:
        """`tools/` 下的脚本相对路径（不含 `shadow/` 下的辅助文件）。"""
        out: list[str] = []
        for p in sorted((self.root / "tools").glob("*")):
            if p.is_file() and p.suffix in (".py", ".ps1"):
                out.append(p.relative_to(self.root).as_posix())
        return out

    def documented_tools(self) -> set[str]:
        """文档里以 `tools/<name>` 出现的脚本名（剔除机械标记区）。"""
        text = self._strip_markers(self.wiki.read_text(encoding="utf-8"))
        return {Path(m).name for m in re.findall(r"tools/[A-Za-z0-9_.\-]+\.(?:py|ps1)", text)}

    # ---------------------------------------------------------------- 渲染

    def render(self, name: str) -> str:
        """生成本仓库 `name` 对应的标记内容（不含 begin/end 行）。"""
        if name == "src_size":
            rows = self.src_files()
            total = sum(n for _f, n in rows)
            lines = ["| 文件 | 行数 |", "|---|---|"]
            lines += [f"| `{f}` | {n} |" for f, n in rows]
            lines.append(f"| **合计** | **{total}** |")
            return "\n".join(lines)

        if name == "test_list":
            rows = self.tests()
            if not rows:
                return "_（当前没有测试）_"
            lines = ["| 测试 | 位置 |", "|---|---|"]
            lines += [f"| `{n}` | `{loc}` |" for n, loc in rows]
            files = sorted({loc.split(":")[0] for _n, loc in rows})
            lines.append("")
            lines.append(f"共 **{len(rows)}** 个测试，分布在 {', '.join(f'`{f}`' for f in files)}。")
            return "\n".join(lines)

        if name == "env_switch_count":
            src = self.src_switches()
            doc = self.doc_switches()
            missing = sorted(src - doc)
            stale = sorted(doc - src)
            lines = [f"源码中出现的 `LS_*` 开关名去重后共 **{len(src)}** 个，"
                     f"本文件登记 **{len(doc & src)}** 个。"]
            if missing:
                lines.append("")
                lines.append("**未登记（源码有、文档无）**："
                             + ", ".join(f"`{m}`" for m in missing))
            if stale:
                lines.append("")
                lines.append("**文档有、源码无（疑似过时）**："
                             + ", ".join(f"`{s}`" for s in stale))
            if not missing and not stale:
                lines.append("")
                lines.append("登记完整：源码与文档的开关集合一致。")
            return "\n".join(lines)

        if name == "tools_count":
            rows = self.tools()
            doc = self.documented_tools()
            actual = {Path(r).name for r in rows}
            missing = sorted(actual - doc)
            stale = sorted(doc - actual)
            lines = [f"`tools/` 下脚本共 **{len(rows)}** 个，本文件 §7 登记 **{len(actual & doc)}** 个。"]
            if missing:
                lines.append("")
                lines.append("**未登记**：" + ", ".join(f"`{m}`" for m in missing))
            if stale:
                lines.append("")
                lines.append("**已登记但文件不存在**：" + ", ".join(f"`{s}`" for s in stale))
            if not missing and not stale:
                lines.append("")
                lines.append("登记完整。")
            return "\n".join(lines)

        raise KeyError(f"未知标记名: {name}")

    # ---------------------------------------------------------------- 标记读写

    def apply(self, name: str, text: str) -> str:
        """把 `name` 标记区替换成 `text`；标记不存在则报错。"""
        begin = MARKER_BEGIN.format(name=name)
        if begin not in text:
            raise KeyError(f"CODE_WIKI.md 里找不到标记 {begin}")
        start = text.index(begin) + len(begin)
        end = text.index(MARKER_END, start)
        return f"{text[:start]}\n{text[start:end].strip()}\n{text[end:]}" if text[start:end].strip() \
            else f"{text[:start]}\n{text[start:end]}{text[end:]}"

    def write(self) -> list[str]:
        """重算并写回全部机械标记（按宿主文件分组），返回被更新的标记名。"""
        updated: list[str] = []
        texts: dict[Path, str] = {}
        for name, rel in MARKER_FILES.items():
            path = self.root / rel
            if path not in texts:
                texts[path] = path.read_text(encoding="utf-8")
            text = texts[path]
            begin = MARKER_BEGIN.format(name=name)
            start = text.index(begin) + len(begin)
            end = text.index(MARKER_END, start)
            body = self.render(name)
            new_block = f"{begin}\n{body}\n{MARKER_END}"
            old_block = text[text.index(begin):end + len(MARKER_END)]
            if new_block != old_block:
                updated.append(name)
            texts[path] = text[:text.index(begin)] + new_block + text[end + len(MARKER_END):]
        for path, text in texts.items():
            path.write_text(text, encoding="utf-8")
        return updated

    def check(self) -> list[str]:
        """校验全部机械标记与引用；返回问题清单（空 = 通过）。"""
        problems: list[str] = []
        for name, rel in MARKER_FILES.items():
            path = self.root / rel
            begin = MARKER_BEGIN.format(name=name)
            if not path.is_file():
                problems.append(f"缺少标记宿主文件 {rel}（标记 {begin}）")
                continue
            text = path.read_text(encoding="utf-8")
            if begin not in text:
                problems.append(f"{rel} 缺少标记 {begin}")
                continue
            start = text.index(begin) + len(begin)
            end = text.index(MARKER_END, start)
            actual = text[start:end].strip()
            want = self.render(name).strip()
            if actual != want:
                problems.append(f"标记 `{name}` 漂移（跑 --write 重算）")
        problems += self.check_refs()
        problems += self.check_text_hygiene()
        problems += self.check_symbol_refs()
        g1_problems, self.g1_summary = self.check_g1_consistency()
        problems += g1_problems
        ls_problems, self.ls_summary = self.check_ls_consistency()
        problems += ls_problems
        return problems

    # ------------------------------------------------------------ LS_* 副本一致性

    #: `LS_*` 计数的**唯一权威人读副本**：`CODE_WIKI.md` §6 的 `env_switch_count` 机械标记
    #: （`--write` 从源码重算 ⇒ 不会过期）。本脚本只校验两端是否互校一致，不裁决真值。
    LS_AUTH_HOST = "CODE_WIKI.md"
    #: `tools/gate.py` 里的独立断言常量赋值行（物理判据端；只抓赋值，不抓自检 fixture 的 dict 字面量）。
    LS_GATE_REL = "tools/gate.py"
    LS_GATE_CONST_RE = re.compile(r"^[ \t]*LS_SWITCH_COUNT[ \t]*=[ \t]*(\d+)", re.M)
    #: `env_switch_count` 标记里「共 **N** 个」的数字。
    LS_MARKER_COUNT_RE = re.compile(r"共 \*\*(\d+)\*\* 个")

    def check_ls_consistency(self) -> tuple[list[str], str]:
        """`LS_*` 计数三端互校：源码去重 / `gate.py::LS_SWITCH_COUNT` / `CODE_WIKI.md` §6 标记。

        返回 `(问题清单, 判定面摘要行)`。**不给脚本裁决权**：不一致时同时打印三端取值与
        出处，由人裁定改哪端。权威人读副本 = `CODE_WIKI.md` §6 的 `env_switch_count` 标记；
        `gate.py` 是独立断言端（物理判据），源码是物理真值。
        """
        problems: list[str] = []
        src_n = len(self.src_switches())

        gate_text = self._g1_doc_text(self.LS_GATE_REL)
        if gate_text is None:
            problems.append(f"LS_* 一致性段无法读取 {self.LS_GATE_REL}（文件不存在）")
            return problems, ""
        m = self.LS_GATE_CONST_RE.search(gate_text)
        gate_n = int(m.group(1)) if m else None

        auth_text = self._g1_doc_text(self.LS_AUTH_HOST) or ""
        # 标记区内的数字（`--write` 的产物；此处只读比对，不重算——重算已由 check() 的漂移判据覆盖）。
        marker_n = None
        begin = MARKER_BEGIN.format(name="env_switch_count")
        if begin in auth_text:
            start = auth_text.index(begin) + len(begin)
            end = auth_text.index(MARKER_END, start)
            mm = self.LS_MARKER_COUNT_RE.search(auth_text[start:end])
            marker_n = int(mm.group(1)) if mm else None

        ends = f"源码去重={src_n} / `{self.LS_GATE_REL}` `LS_SWITCH_COUNT`=" \
               f"{gate_n if gate_n is not None else '(未定位)'} / `{self.LS_AUTH_HOST}` §6 标记=" \
               f"{marker_n if marker_n is not None else '(未定位)'}"

        if gate_n is None:
            problems.append(
                f"LS_* 一致性段：`{self.LS_GATE_REL}` 找不到 `LS_SWITCH_COUNT = <n>` 赋值行；{ends}。"
                f"由人裁定改哪端。")
        if marker_n is None:
            problems.append(
                f"LS_* 一致性段：`{self.LS_AUTH_HOST}` 找不到 `env_switch_count` 标记或其中「共 **N** 个」；"
                f"{ends}。由人裁定改哪端（先跑 `--write` 重算标记）。")
        if gate_n is not None and gate_n != src_n:
            problems.append(
                f"LS_* 计数不一致（脚本常量 vs 源码）：{ends}。权威人读副本 = `{self.LS_AUTH_HOST}` §6 "
                f"标记；`gate.py` 常量须与之及源码同值。由人裁定改哪端。")
        if marker_n is not None and marker_n != src_n:
            problems.append(
                f"LS_* 计数不一致（标记 vs 源码）：{ends}。跑 `python scripts/doc_sync.py --write` 重算标记。")
        if gate_n is not None and marker_n is not None and gate_n != marker_n:
            problems.append(
                f"LS_* 计数不一致（脚本常量 vs 标记）：{ends}。由人裁定改哪端（两者都必须 = 源码去重数）。")

        summary = f"LS_* 副本一致性：{ends}"
        return problems, summary

    def check_refs(self) -> list[str]:
        """文档里反引号包住的仓库相对路径必须存在。

        跳过：含空白（如 ``tools/x.py --flag``）、含 `<>`/`*`/`...`（占位符）、
        以及带 `:行号` 后缀的引用（只校验文件本身）。
        """
        problems: list[str] = []
        seen: set[tuple[Path, str]] = set()
        for doc in DOCS:
            path = self.root / doc
            if not path.exists():
                if self.skip_private_docs and (doc in PRIVATE_DOCS or doc.startswith("devlog/")):
                    continue
                problems.append(f"缺少文档 {doc}")
                continue
            text = self._strip_markers(path.read_text(encoding="utf-8"))
            for raw in re.findall(r"`([^`\n]+)`", text):
                ref = raw.strip()
                if not ref.startswith(SCAN_ROOTS):
                    continue
                if any(ch in ref for ch in " \t<>*") or "..." in ref:
                    continue
                # 去掉 `:行号` 后缀（`src/network.rs:599` → `src/network.rs`）
                ref_file = ref.split(":", 1)[0]
                # CI 干净克隆没有 `runs/`（gitignored 的本地产物）；显式开关才跳过。
                if self.skip_runs_refs and ref_file.startswith("runs/"):
                    continue
                # `bin/x.rs` 在仓库里实际是 `src/bin/x.rs`
                target = self.root / ("src/" + ref_file if ref_file.startswith("bin/")
                                      else ref_file)
                if (target, ref) in seen:
                    continue
                seen.add((target, ref))
                if not target.exists():
                    problems.append(f"{doc}: 引用不存在 `{ref}`")
        return problems

    # ---------------------------------------------------- 文本卫生与符号引用

    #: 符号引用校验**不看**历史叙述文档：`devlog/` 归档与本地历程日志允许保留旧坐标
    #: （`DEV_LOG.md` / `TO-TICKETS.md` / `TECH_DEBT.md` 是「当时做过什么」的记录）。
    SYMBOL_REF_SKIP_DOCS = frozenset({"DEV_LOG.md", "TO-TICKETS.md", "TECH_DEBT.md"})
    #: `src/x.rs::sym`（可带 `tests::` 之类前缀，取最后一段作符号名）。
    _SYM_COLON_RE = re.compile(r"(src/[A-Za-z0-9_./-]+\.rs)::([A-Za-z_][A-Za-z0-9_:]*)")
    #: 「`src/x.rs` 的 `sym`」写法（如「`src/sim.rs` 的 `zipper_constraints`」）。
    _SYM_DE_RE = re.compile(r"`(src/[^`\n]+\.rs)`\s*的\s*`([A-Za-z_][A-Za-z0-9_]*)`")
    #: 文档里**不允许出现**的字符：C0 控制字符（制表/换行/回车除外）与 U+FFFD 替换符。
    #: 典型来源：PowerShell 双引号内嵌含反引号的 `python -c "…"` 被当转义吞掉（`verify` → `erify`，
    #: 或把 `\x0b`/`\x08`/`\x0c` 写进正文）；文本被错误解码成乱码。2026-12-18 由批次 126
    #: TECH_DEBT.md 事故引入此判据（详见 DEV_LOG〈门禁调整〉/〈文档卫生与符号引用〉）。
    _BAD_CHARS = frozenset(chr(i) for i in range(0x20) if chr(i) not in "\t\r\n") | {"\ufffd"}

    @staticmethod
    def _symbol_defined(src_text: str, ident: str) -> bool:
        """`ident` 在源文件里以**定义形态**出现：函数/类型/常量/模块声明、字段或变体声明、
        或 `"ident" =>` 字符串匹配分支（XML 标签名等，如 `network.rs` 的 `"capturePoint" =>`）。"""
        q = re.escape(ident)
        pats = (
            rf"\b(?:fn|struct|enum|const|static|type|mod|trait|union)\s+{q}\b",
            rf"(?m)^\s*(?:pub(?:\([^)]*\))?\s+)?{q}\s*:",
            rf'"{q}"\s*=>',
        )
        return any(re.search(p, src_text) for p in pats)

    def check_text_hygiene(self) -> list[str]:
        """所有已存在文档（`DOCS`）不得含 C0 控制字符（`\\t`/`\\r`/`\\n` 除外）或 U+FFFD。

        2026-12-18 立：批次 126 收尾用 PowerShell 双引号包 `python -c "…"` 批改 `TECH_DEBT.md`，
        反引号被 PowerShell 当转义符吃掉（`verify_t126a.py` 变 `erify_t126a.py`、提交哈希
        首字符被吞，并写入 `\\x0b`/`\\x08`/`\\x0c` 控制字符），当时只有 `pool_cleanup_check` 因表格列数
        偶然报错，**正文丢字无任何门禁**。本检查按行逐字符扫原文（不剥标记区），逐个报告字符位置。
        """
        problems: list[str] = []
        for doc in DOCS:
            path = self.root / doc
            if not path.exists():
                continue
            try:
                text = path.read_text(encoding="utf-8")
            except UnicodeDecodeError as e:
                problems.append(f"{doc}: 不是合法 UTF-8（{e}）")
                continue
            hits: list[str] = []
            # 不能 `splitlines()`：它会把 `\x0b`/`\x0c` 等也当换行切掉，恰恰漏掉要抓的控制字符。
            ln, col = 1, 0
            for ch in text:
                if ch == "\n":
                    ln, col = ln + 1, 0
                    continue
                col += 1
                if ch in self._BAD_CHARS:
                    hits.append(f"{doc}:{ln}:{col}: 含非法字符 U+{ord(ch):04X}（疑似被 shell 转义吞字/乱码）")
            if hits:
                problems.extend(hits[:5])
                if len(hits) > 5:
                    problems.append(f"{doc}: 另有 {len(hits) - 5} 处非法字符（同类）（共 {len(hits)} 处）")
        return problems

    def check_symbol_refs(self) -> list[str]:
        """描述性文档里的 `src/x.rs::sym` 与「`src/x.rs` 的 `sym`」必须真在该文件里**有定义**。

        2026-12-18 立：`check_refs` 只校验**路径**存在；批次 125→126 的搬移后残留多处
        「文件对了、符号已搬走」的死指针（`reference/known-differences.md` 的 `src/sim.rs::cap_zip`
        等 8 处、`wiki/modules.md` 的 `tests.rs` 测试数、`CODE_WIKI.md` 的私有字段直读），
        只靠四轴评审/Neat 才抓到。这里按「定义形态」判（不按词出现判——旧文件注释里仍会提到
        搬走的符号名）。校验范围 = `DOCS` 去掉历史叙述文档与本机私有文档（`--skip-private-docs`）；
        `devlog/` 归档、`DEV_LOG.md` / `TO-TICKETS.md` / `TECH_DEBT.md` 允许保留旧坐标。
        """
        problems: list[str] = []
        for doc in DOCS:
            if doc in self.SYMBOL_REF_SKIP_DOCS or doc.startswith("devlog/"):
                continue
            if self.skip_private_docs and doc in PRIVATE_DOCS:
                continue
            path = self.root / doc
            if not path.exists():
                continue
            text = path.read_text(encoding="utf-8")
            checks: list[tuple[str, str, str]] = []
            for m in self._SYM_COLON_RE.finditer(text):
                checks.append((m.group(0), m.group(1), m.group(2).split("::")[-1]))
            for m in self._SYM_DE_RE.finditer(text):
                checks.append((m.group(0), m.group(1), m.group(2)))
            reported: set[tuple[str, str]] = set()
            for raw, rel, sym in checks:
                if (rel, sym) in reported:
                    continue
                reported.add((rel, sym))
                target = self.root / rel
                if not target.exists():
                    problems.append(f"{doc}: 符号引用 {raw} 的文件不存在 `{rel}`")
                    continue
                if not self._symbol_defined(target.read_text(encoding="utf-8"), sym):
                    problems.append(
                        f"{doc}: 符号引用 {raw} 在 `{rel}` 找不到 `{sym}` 的定义"
                        f"（符号可能已搬移/改名——改指针或删旧引用）")
        return problems

    # ---------------------------------------------------------------- G1 副本一致性

    #: 权威节标题（`PROJECT_REFERENCE.md` §2.3）——按「去 `#` 后的标题文本」匹配，接受任意层级。
    G1_AUTH_HEADING = "2.3 验收基线"
    #: 当前值锚行必含的文本（§2.3 内首个含它的行之后的首个完整 64-hex = 当前值）。
    G1_ANCHOR = "⇒ SHA256"
    #: 完整 64-hex 指纹。
    G1_FULL_RE = re.compile(r"[0-9A-Fa-f]{64}")
    #: 缩写形态 `8位…6–9位`（如 `5B3D9D77…D0EDA29ED`）；身份键 = 前 8 位大写。
    G1_ABBREV_RE = re.compile(r"\b([0-9A-Fa-f]{8})…[0-9A-Fa-f]{6,9}\b")
    #: 字节数形态 `88,604,308 B` / `88_604_308 B`（比对前去 `,`/`_` 转整数）。
    G1_BYTES_RE = re.compile(r"([0-9][0-9,_]*)\s*B\b")

    @staticmethod
    def _g1_identity(token: str) -> str:
        """G1 token 的身份键 = 前 8 位十六进制大写（缩写与完整形态共用）。"""
        return token[:8].upper()

    def _g1_doc_text(self, rel: str) -> str | None:
        """读仓库相对路径文档；不存在返回 `None`（调用方据此报缺文件）。"""
        path = self.root / rel
        if not path.is_file():
            return None
        return path.read_text(encoding="utf-8")

    def _g1_auth_section(self, pr_text: str) -> str:
        """取权威节（§2.3）的正文（从标题行到下一个层级 ≤ 它的标题之前）。"""
        lines = pr_text.splitlines()
        heads: list[tuple[int, int, str]] = []
        for i, ln in enumerate(lines):
            m = re.match(r"^(#{1,6})\s+(\S.*)$", ln)
            if m:
                heads.append((i, len(m.group(1)), m.group(2).strip()))
        for idx, (ln_i, lvl, txt) in enumerate(heads):
            if txt.startswith(self.G1_AUTH_HEADING):
                end = len(lines)
                for ln_j, lvl2, _t2 in heads[idx + 1:]:
                    if lvl2 <= lvl:
                        end = ln_j
                        break
                return "\n".join(lines[ln_i:end])
        return ""

    @classmethod
    def _g1_current_value(cls, section: str) -> tuple[str, str] | None:
        """从权威节取当前值 `(完整 64-hex, 字节数原文)`，定位到锚行之后的首个 token。

        节内还有多处**历史** 64-hex（回退装置的活旧值 + 历史块）⇒ 取「首个含
        `⇒ SHA256` 的行之后的首个完整 64-hex」，不取节内最后一个或全部；字节数取
        同一行/次行的 `N B` 形态。找不到锚行返回 `None`（= 缺锚点，必须报红）。
        """
        lines = section.splitlines()
        anchor = next((i for i, ln in enumerate(lines) if cls.G1_ANCHOR in ln), None)
        if anchor is None:
            return None
        # 只在锚行 + 下一行内搜（Falsify F3：放开到节尾会误抓节内回退装置段落里的
        # 旧字节数 `88,407,979`，报出误导性的两端对比——用户可能照它把 gate.py 改错）。
        # 当前 §2.3 真实布局：锚行 `…⇒ SHA256` 在前一行，64-hex + `**N B**` 紧随其后。
        window = "\n".join(lines[anchor:anchor + 2])
        hex_m = cls.G1_FULL_RE.search(window)
        if hex_m is None:
            return None
        byte_m = cls.G1_BYTES_RE.search(window)
        return hex_m.group(0), (byte_m.group(1) if byte_m else "")

    @classmethod
    def _g1_tokens(cls, text: str) -> list[str]:
        """文本里所有 G1 token 的身份键（完整 64-hex 与缩写两形态，去重保序）。"""
        keys: list[str] = []
        for m in cls.G1_FULL_RE.finditer(text):
            k = cls._g1_identity(m.group(0))
            if k not in keys:
                keys.append(k)
        for m in cls.G1_ABBREV_RE.finditer(text):
            k = m.group(1).upper()
            if k not in keys:
                keys.append(k)
        return keys

    @staticmethod
    def _norm_bytes(raw: str) -> int | None:
        """把 `88,604,308` / `88_604_308` / `88604308` 归一化成整数。"""
        cleaned = raw.replace(",", "").replace("_", "").strip()
        return int(cleaned) if cleaned.isdigit() else None

    def check_g1_consistency(self) -> tuple[list[str], str]:
        """G1 副本一致性四判据（G1a–G1d），**双端互校、不指定真值**。

        返回 `(问题清单, 判定面摘要行)`。**不给脚本裁决权**：任一不一致时消息必须
        同时打印两端取值与各自出处（一节名、一脚本常量名），并写明「由人裁定改哪端」——
        物理真值仍由 `tools/gate.py` 的 `g1` 段独立承担，本段只做「多端取值互校」。
        """
        problems: list[str] = []
        auth_rel, agents_rel, readme_rel, gate_rel = (
            "PROJECT_REFERENCE.md", "AGENTS.md", "README.md", "tools/gate.py")
        for rel in (auth_rel, agents_rel, readme_rel, gate_rel):
            if (self.root / rel).exists():
                continue
            if self.skip_private_docs and rel in PRIVATE_DOCS:
                continue
            problems.append(f"G1 一致性段无法读取 {rel}（文件不存在）")

        pr_text = self._g1_doc_text(auth_rel) or ""
        agents_text = self._g1_doc_text(agents_rel) or ""
        readme_text = self._g1_doc_text(readme_rel) or ""
        gate_text = self._g1_doc_text(gate_rel) or ""

        # --- 权威节当前值 + 动态登记集 -------------------------------------
        section = self._g1_auth_section(pr_text)
        current = self._g1_current_value(section) if section else None
        if current is None:
            problems.append(
                f"G1a 无法定位当前值（缺锚点）：`{auth_rel}` 权威节「{self.G1_AUTH_HEADING}」内"
                f"找不到含「{self.G1_ANCHOR}」的行（或其后无完整 64-hex）。由人裁定改哪端。")
        registered = set(self._g1_tokens(section)) if section else set()
        auth_hex, auth_bytes_raw = current if current else ("", "")
        auth_key = self._g1_identity(auth_hex) if auth_hex else "(未定位)"
        auth_bytes = self._norm_bytes(auth_bytes_raw) if auth_bytes_raw else None

        # --- 脚本端两个赋值行（只抓赋值，不抓注释）-------------------------
        sha_m = re.search(r'^[ \t]*G1_SHA256[ \t]*=[ \t]*"([0-9A-Fa-f]{64})"',
                          gate_text, flags=re.M)
        bytes_m = re.search(r"^[ \t]*G1_BYTES[ \t]*=[ \t]*([0-9][0-9_]*)", gate_text, flags=re.M)
        script_hex = sha_m.group(1) if sha_m else ""
        script_bytes = self._norm_bytes(bytes_m.group(1)) if bytes_m else None
        script_key = self._g1_identity(script_hex) if script_hex else "(未定位)"

        # --- G1a 权威节当前值 == 脚本两个赋值行 ----------------------------
        # 缺锚点 ⇒ 无可比对的当前值：只报锚点问题并跳过 G1a/G1b（避免拿「(未定位)」
        # 去比造成误导性的次生问题）；G1c / G1d 不依赖当前值，照常执行。
        if current is not None:
            if not sha_m:
                problems.append(
                    f"G1a `tools/gate.py` 找不到 `G1_SHA256` 赋值行；"
                    f"`{auth_rel}` §2.3 当前值身份键={auth_key}（出处：§2.3）。由人裁定改哪端。")
            elif script_hex != auth_hex:
                problems.append(
                    f"G1a 当前值两端不一致：`{auth_rel}` §2.3 权威节当前值=`{auth_hex}"
                    f"（出处：§2.3 锚行「{self.G1_ANCHOR}」之后首个 64-hex）；"
                    f"`tools/gate.py` 常量 `G1_SHA256`=`{script_hex}（出处：赋值行）。"
                    f"由人裁定改哪端。")
            if not bytes_m:
                problems.append(
                    f"G1a `tools/gate.py` 找不到 `G1_BYTES` 赋值行；"
                    f"`{auth_rel}` §2.3 当前值字节数={auth_bytes_raw or '(未定位)'}"
                    f"（出处：§2.3）。由人裁定改哪端。")
            elif script_bytes != auth_bytes:
                problems.append(
                    f"G1a 字节数两端不一致：`{auth_rel}` §2.3 权威节字节数={auth_bytes}"
                    f"（出处：§2.3，原文「{auth_bytes_raw} B」，已去 `,` 归一化）；"
                    f"`tools/gate.py` 常量 `G1_BYTES`={script_bytes}"
                    f"（出处：赋值行，下划线形态已归一化）。由人裁定改哪端。")

        # --- G1b README：≥1 处且身份键全等于权威节当前值 -------------------
        readme_keys = self._g1_tokens(readme_text)
        if current is None:
            pass  # 缺锚点 ⇒ 无当前值可比，避免误导性次生问题（G1a 已报锚点问题）
        elif not readme_keys:
            problems.append(
                f"G1b `README.md` 缺少 G1 token（需 ≥1 处，完整 64-hex 或 `8位…6–9位` 缩写形态）；"
                f"`{auth_rel}` §2.3 当前值身份键={auth_key}（出处：§2.3）。由人裁定改哪端。")
        else:
            bad = [k for k in readme_keys if k != auth_key]
            if bad:
                problems.append(
                    f"G1b `README.md` 的 G1 token 身份键与权威节当前值不一致："
                    f"`README.md` token 身份键={bad}（出处：README.md 正文）；"
                    f"`{auth_rel}` §2.3 当前值身份键={auth_key}（出处：§2.3）。由人裁定改哪端。")
            # 完整 64-hex 形态额外要求整串相等（缩写形态只比身份键，见 issues/C.md 高不确定点 5；
            # 否则 README 若持同前 8 位但尾段被改错的完整指纹会假绿，Falsify/Spec 轴共同确认的缺口）
            readme_full = [m.group(0).upper() for m in self.G1_FULL_RE.finditer(readme_text)]
            if auth_hex and readme_full:
                bad_full = [h for h in readme_full if h != auth_hex.upper()]
                if bad_full:
                    problems.append(
                        f"G1b `README.md` 的完整 64-hex 与权威节当前值整串不等："
                        f"`README.md` 完整指纹={bad_full}（出处：README.md 正文）；"
                        f"`{auth_rel}` §2.3 当前值={auth_hex.upper()}（出处：§2.3）。由人裁定改哪端。")

        # --- G1c AGENTS.md：G1 token 出现次数 = 0（纯指针）-----------------
        agents_keys = self._g1_tokens(agents_text)
        if agents_keys:
            problems.append(
                f"G1c `AGENTS.md` 出现 {len(agents_keys)} 处 G1 token（要求 = 0，本文件只留指针）："
                f"token 身份键={agents_keys}（出处：AGENTS.md 正文）。由人裁定改哪端。")

        # --- G1d 脚本注释区 token ⊆ 权威节动态登记集 ----------------------
        comment_keys: list[str] = []
        for ln in gate_text.splitlines():
            if ln.strip().startswith("#"):
                for k in self._g1_tokens(ln):
                    if k not in comment_keys:
                        comment_keys.append(k)
        unregistered = [k for k in comment_keys if k not in registered]
        for k in unregistered:
            line_txt = next((ln.strip() for ln in gate_text.splitlines()
                             if ln.strip().startswith("#") and k in self._g1_tokens(ln)), "")
            problems.append(
                f"G1d `tools/gate.py` 注释区出现权威节未登记的 G1 token：身份键 `{k}`"
                f"（所在行文本：{line_txt}）；`{auth_rel}` §2.3 已登记集="
                f"{sorted(registered)}（出处：§2.3，动态取，不维护历史白名单）。"
                f"由人裁定改哪端。")

        summary = (f"G1 副本一致性：§2.3 当前值身份键={auth_key} / gate.py 常量身份键={script_key} / "
                   f"README 身份键={readme_keys} / AGENTS.md G1 token 计数={len(agents_keys)} / "
                   f"gate.py 注释 token 数={len(comment_keys)}")
        return problems, summary


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。返回 0 = 通过，1 = 有漂移/引用问题。"""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true", help="重算并写回机械标记")
    ap.add_argument("--check", action="store_true", help="只校验，非零退出表示漂移")
    ap.add_argument("--verbose", action="store_true", help="打印引用自检明细")
    ap.add_argument("--skip-runs-refs", action="store_true",
                    help="跳过 `runs/` 引用存在性检查（供没有本地产物的 CI 干净克隆使用）")
    ap.add_argument("--skip-private-docs", action="store_true",
                    help="跳过 gitignored 的内部开发历程文档（PRIVATE_DOCS）缺失检查（CI 干净克隆用）")
    ap.add_argument("--root", default=None, help="仓库根（默认取本脚本的上一级）")
    args = ap.parse_args(argv)

    root = Path(args.root) if args.root else Path(__file__).resolve().parent.parent
    sync = DocSync(root, skip_runs_refs=args.skip_runs_refs,
                   skip_private_docs=args.skip_private_docs)
    if not sync.wiki.exists():
        print(f"错误：找不到 {sync.wiki}", file=sys.stderr)
        return 1

    if args.write:
        updated = sync.write()
        print(f"已更新标记：{', '.join(updated) if updated else '（无需更新）'}")
        return 0

    problems = sync.check()
    if problems:
        print(f"发现 {len(problems)} 个问题：", file=sys.stderr)
        for p in problems:
            print(f"  - {p}", file=sys.stderr)
        return 1

    print("doc_sync: 通过（机械标记、引用、文本卫生与符号引用一致）")
    if sync.g1_summary:
        print(f"  {sync.g1_summary}")
    if sync.ls_summary:
        print(f"  {sync.ls_summary}")
    if args.verbose:
        print(f"  源码文件 {len(sync.src_files())} 个 / 测试 {len(sync.tests())} 个 / "
              f"开关 {len(sync.src_switches())} 个 / 工具 {len(sync.tools())} 个")
    return 0


if __name__ == "__main__":
    sys.exit(main())