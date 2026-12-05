#!/usr/bin/env python
"""`runs/` 体积盘点与保留策略（默认**只读**，只有显式 `--prune` 才动文件）。

`runs/` 是全部诊断轨迹的落盘处，已被 `.gitignore` 忽略（`git ls-files runs` = 0），
因此**没有任何版本控制兜底**：删掉就没了。本工具的作用是把这个决定变成一次可复核的操作：

  1. 按目录量体积（MB）、降序打印，并标出**保护区**与**删除候选**；
  2. 保护区 = 被文档正文以 `runs/...` 形式引用过的路径——删掉它，文档里的引用就变悬空；
  3. 只有 `--prune` 才推进到「动手」阶段，且**一律经 `safe-rm`**（项目规矩：默认移入回收站，
     `-Permanent` 才物理删除）；`--prune` 不带 `--yes` 时**只打印将执行的命令，一个文件都不删**。

保护区判定按文档原文扫描，不在代码里另抄一份路径清单（数字/清单只写一处的项目规矩）：
```
runs/orig_dist/       ← 带尾斜杠 = 目录引用，整个目录连同内容受保护
runs/r8/esc_reset.csv ← 不带尾斜杠 = 只保护该路径本身，同目录其它文件仍是候选
```

用法（在仓库根）：
    python tools/runs_guard.py                  # 只读盘点
    python tools/runs_guard.py --prune          # 打印将执行的 safe-rm 命令，不删
    python tools/runs_guard.py --prune --yes    # 经 safe-rm 真正执行（默认进回收站）
    python tools/runs_guard.py --root ../liikesim-rs   # 在 worktree 里跑、量主仓库的 runs/

退出码：`0` 正常 / `1` safe-rm 执行失败 / `2` 环境错误（找不到 `runs/` 或 `safe-rm`）。
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

from _spawn import no_window

__all__ = [
    "DocRef",
    "RunEntry",
    "collect_entries",
    "doc_refs",
    "format_safe_rm_command",
    "main",
    "measure",
    "resolve_root",
    "resolve_safe_rm",
    "scan_runs",
]

#: 参与「保护区」判定的文档。与 `scripts/doc_sync.py` 的 `DOCS` 同源口径（全仓文档一把扫），
#: 比工单点名的五份更严——多扫两份只会多保护，不会误删。
DOCS = ("README.md", "CODE_WIKI.md", "PROJECT_REFERENCE.md", "DEV_LOG.md",
        "TO-TICKETS.md", "TECH_DEBT.md", "AGENTS.md")

#: 一次 `safe-rm` 最多带多少个路径（Windows 命令行长度限制的保守护栏）。
BATCH = 50


@dataclass(frozen=True)
class DocRef:
    """文档里出现的一处 `runs/...` 引用。

    Attributes:
        rel: 归一化后的仓库相对路径（正斜杠、无尾斜杠），如 `runs/orig_dist`。
        is_dir_ref: 原文是否带尾斜杠（带 = 整目录引用，不带 = 只引用该路径本身）。
        sources: 贡献了这处引用的文档（`文件名:行号`）。
    """

    rel: str
    is_dir_ref: bool
    sources: tuple[str, ...]


@dataclass
class RunEntry:
    """`runs/` 下的一个条目（顶层/二级目录或文件）及其体积与保护状态。

    Attributes:
        rel: 仓库相对路径，如 `runs/r8`。
        path: 绝对路径。
        n_files: 该条目下的文件数（文件条目为 1）。
        n_bytes: 该条目下的字节数。
        n_empty_dirs: 该条目下（不含自身）的空目录数。
        is_dir: 是否目录。
        protected: 该条目自身是否受保护（目录引用命中 or 全部内容受保护）。
        contains_protected: 目录内是否含有受保护内容（部分保护）。
        refs: 命中的文档引用（文件条目为自身引用，目录条目为后代引用）。
    """

    rel: str
    path: Path
    n_files: int
    n_bytes: int
    n_empty_dirs: int
    is_dir: bool
    protected: bool
    contains_protected: bool
    refs: tuple[str, ...] = field(default_factory=tuple)


def resolve_root(script_path: Path) -> Path:
    """推断仓库根：先看脚本所在的上一级，再向上找第一个含 `runs/` 的祖先。

    第二段是为了 worktree —— `.worktrees/<name>/tools/runs_guard.py` 的上一级没有 `runs/`，
    而 `runs/` 实际在主仓库。找不到时返回脚本上一级，由调用方报环境错误。

    Args:
        script_path: 本脚本的文件路径。

    Returns:
        用作仓库根的目录。
    """
    here = script_path.resolve().parent.parent
    if (here / "runs").is_dir():
        return here
    for anc in here.parents:
        if (anc / "runs").is_dir():
            return anc
    return here


def doc_refs(root: Path) -> dict[str, DocRef]:
    """扫文档，收集所有 `runs/...` 引用。

    Args:
        root: 仓库根。

    Returns:
        `{相对路径: DocRef}`；同一路径被多份文档引用时合并 sources，
        带尾斜杠的目录引用优先（保护范围更大）。
    """
    found: dict[str, tuple[bool, set[str]]] = {}
    for name in DOCS:
        doc = root / name
        if not doc.is_file():
            continue
        for lineno, line in enumerate(doc.read_text(encoding="utf-8").splitlines(), 1):
            for raw in _runs_refs_in(line):
                rel = raw.replace("\\", "/").rstrip("/.")
                # `runs` 本体（整目录）不是可删单元，跳过免得把根当成保护区
                if rel == "runs" or not rel.startswith("runs/"):
                    continue
                # 带尾斜杠 = 整目录引用；不带尾斜杠但**磁盘上确实是目录**的也按整目录处理
                # （如 `DEV_LOG.md` 引用的 `runs/r5/e2e_final` 是个 run 目录）——
                # 否则会只保护目录壳、把里面的文件当候选删掉，等于毁掉被引用的那份数据。
                is_dir = raw.endswith(("/", "\\")) or (root / rel).is_dir()
                prev = found.get(rel)
                if prev is None:
                    found[rel] = (is_dir, {f"{name}:{lineno}"})
                else:
                    found[rel] = (prev[0] or is_dir, prev[1] | {f"{name}:{lineno}"})
    return {rel: DocRef(rel, is_dir, tuple(sorted(src)))
            for rel, (is_dir, src) in found.items()}


def _runs_refs_in(line: str) -> list[str]:
    """从一行文本里切出 `runs/...` 形式的引用（最多两级，够本仓库用）。

    Args:
        line: 文档的一行。

    Returns:
        原始引用串（保留尾斜杠，供判断目录引用）。
    """
    out: list[str] = []
    i = 0
    while True:
        starts = [k for k in (line.find("runs/", i), line.find("runs\\", i)) if k >= 0]
        if not starts:
            break
        start = min(starts)
        end = start + 5
        while end < len(line) and (line[end].isalnum() or line[end] in "_.-"):
            end += 1
        # 第二段（`runs/<dir>/<file>`）
        if end < len(line) and line[end] in "/\\":
            seg_end = end + 1
            while seg_end < len(line) and (line[seg_end].isalnum() or line[seg_end] in "_.-"):
                seg_end += 1
            if seg_end > end + 1:
                end = seg_end
        # 尾斜杠（目录引用）
        if end < len(line) and line[end] in "/\\":
            end += 1
        out.append(line[start:end])
        i = end if end > start else start + 5
    return out


def measure(path: Path) -> tuple[int, int, int, list[str]]:
    """量一个条目的体积。

    Args:
        path: 文件或目录。

    Returns:
        `(文件数, 字节数, 空目录数, 无法 stat 的路径)`；文件条目返回 `(1, 字节数, 0, [])`。
    """
    if path.is_file():
        try:
            return 1, path.stat().st_size, 0, []
        except OSError as e:
            print(f"[warn] 无法 stat: {path}: {e}", file=sys.stderr)
            return 1, 0, 0, [str(path)]
    n_files = n_bytes = n_empty = 0
    unknown: list[str] = []
    for dirpath, _dirnames, filenames in os.walk(path):
        here = Path(dirpath)
        if not filenames and here != path and not any(here.iterdir()):
            n_empty += 1
        for fn in filenames:
            n_files += 1
            try:
                n_bytes += (here / fn).stat().st_size
            except OSError as e:
                # 体积统计是**删除决策的依据**（按体积排序列出候选），所以不能静默把
                # 「stat 失败」当成 0 字节——那会让一个大目录排到队尾而被忽略。
                # 全局 AGENTS 明令禁止 `except: pass`（至少打日志）；这里按「未知体积」
                # 显式标记而非伪造 0，并在 stderr 留下可追溯的一行。
                unknown.append(str(here / fn))
                print(f"[warn] 无法 stat，体积按「未知」计（不计入 total）: {here / fn}: {e}",
                      file=sys.stderr)
    return n_files, n_bytes, n_empty, unknown


def _is_protected(rel: str, refs: dict[str, DocRef]) -> bool:
    """判定一个相对路径自身是否受保护（含「祖先目录被目录引用」的情况）。"""
    if rel in refs:
        return True
    parts = rel.split("/")
    for i in range(1, len(parts)):
        anc = refs.get("/".join(parts[:i]))
        if anc is not None and anc.is_dir_ref:
            return True
    return False


def _ancestor_refs(rel: str, refs: dict[str, DocRef]) -> tuple[str, ...]:
    """返回条目下方（含自身）命中的文档引用路径。"""
    prefix = rel + "/"
    hits = [r for r in refs if r == rel or r.startswith(prefix)]
    return tuple(sorted(hits))


def scan_runs(root: Path) -> list[RunEntry]:
    """枚举 `runs/` 的一级条目（目录与散落文件），量体积并标保护状态。

    Args:
        root: 仓库根。

    Returns:
        条目列表（未排序；排序由调用方按需处理）。
    """
    runs = root / "runs"
    refs = doc_refs(root)
    entries: list[RunEntry] = []
    for child in sorted(runs.iterdir()):
        rel = child.relative_to(root).as_posix()
        n_files, n_bytes, n_empty, _unknown = measure(child)
        hits = _ancestor_refs(rel, refs)
        if child.is_dir():
            children = list(child.iterdir())
            protected_children = [c for c in children
                                  if _is_protected(c.relative_to(root).as_posix(), refs)]
            protected = _is_protected(rel, refs) or (
                bool(children) and len(protected_children) == len(children))
        else:
            protected = _is_protected(rel, refs)
        entries.append(RunEntry(rel=rel, path=child, n_files=n_files, n_bytes=n_bytes,
                                n_empty_dirs=n_empty, is_dir=child.is_dir(),
                                protected=protected,
                                contains_protected=bool(hits),
                                refs=tuple(hits)))
    return entries


def collect_entries(root: Path) -> tuple[list[RunEntry], list[RunEntry]]:
    """把一级条目拆成「受保护」与「候选」两组（候选再展开成可删的文件清单）。

    Args:
        root: 仓库根。

    Returns:
        `(受保护条目, 候选文件/空目录条目)`。候选里**不含**任何受保护路径。
    """
    refs = doc_refs(root)
    entries = scan_runs(root)
    protected: list[RunEntry] = []
    candidates: list[RunEntry] = []
    for e in entries:
        if e.is_dir:
            if e.protected or e.contains_protected:
                protected.append(e)
            # 部分保护的目录：内部未受保护的文件仍是候选
            for sub in sorted(e.path.rglob("*")):
                sub_rel = sub.relative_to(root).as_posix()
                if _is_protected(sub_rel, refs):
                    continue
                if sub.is_file():
                    n_files, n_bytes, _n_empty, _unknown = measure(sub)
                    candidates.append(RunEntry(sub_rel, sub, n_files, n_bytes, 0, False,
                                               False, False))
                elif sub.is_dir() and not any(sub.iterdir()):
                    candidates.append(RunEntry(sub_rel, sub, 0, 0, 1, True, False, False))
        else:
            (protected if e.protected else candidates).append(e)
    return protected, candidates


def resolve_safe_rm(explicit: str | None = None) -> str | None:
    """定位 `safe-rm` 脚本。

    Windows 的 `PATHEXT` 默认**不含 `.PS1`**，所以 `shutil.which("safe-rm.ps1")` 找不到
    `F:\\tools\\bin\\safe-rm.ps1`。这里自己扫 `PATH`，按 `.ps1` → 无扩展名 → `.cmd`/`.bat`
    的顺序找（`.ps1` 优先，因为项目规矩里的 safe-rm 就是 pwsh 脚本）。

    Args:
        explicit: 调用方显式给出的路径（`--safe-rm`），优先于自动查找。

    Returns:
        脚本绝对路径；找不到返回 `None`（调用方必须报错，**不得降级为裸删**）。
    """
    if explicit:
        p = Path(explicit)
        return str(p) if p.is_file() else None
    names = ("safe-rm.ps1", "safe-rm", "safe-rm.cmd", "safe-rm.bat")
    for name in names:
        hit = shutil.which(name)
        if hit:
            return hit
    for d in os.environ.get("PATH", "").split(os.pathsep):
        if not d.strip():
            continue
        base = Path(d.strip())
        for name in names:
            cand = base / name
            if cand.is_file():
                return str(cand)
    return None


def format_safe_rm_command(safe_rm: str, targets: list[str]) -> str:
    """拼出将要执行的 safe-rm 命令（`--prune` 干跑时原样打印的就是它）。

    Args:
        safe_rm: `safe-rm` 脚本路径。
        targets: 目标绝对路径列表。

    Returns:
        一行可复制执行的 pwsh 命令。
    """
    quoted = " ".join(f"'{t}'" for t in targets)
    return f"pwsh -NoProfile -File \"{safe_rm}\" {quoted}"


def _mb(n: int) -> float:
    """字节 → MB（1 MB = 1024² B，与 `Get-ChildItem` 口径一致）。"""
    return n / (1024.0 * 1024.0)


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。返回 0 = 正常，1 = safe-rm 失败，2 = 环境错误。"""
    ap = argparse.ArgumentParser(
        description="runs/ 体积盘点与保留策略（默认只读，仅 --prune 经 safe-rm 动文件）",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=None, help="仓库根（默认由脚本位置推断）")
    ap.add_argument("--prune", action="store_true",
                    help="进入删除流程（必须经 safe-rm）；不带 --yes 时只打印命令")
    ap.add_argument("--yes", action="store_true", help="确认真正执行 safe-rm")
    ap.add_argument("--safe-rm", default=None, help="safe-rm 脚本路径（默认自动查找）")
    args = ap.parse_args(argv)

    root = Path(args.root).resolve() if args.root else resolve_root(Path(__file__))
    runs = root / "runs"
    if not runs.is_dir():
        print(f"错误：找不到 {runs}（用 --root 指定仓库根）", file=sys.stderr)
        return 2
    if args.yes and not args.prune:
        print("错误：--yes 只与 --prune 一起用（本工具默认只读）", file=sys.stderr)
        return 2

    entries = scan_runs(root)
    protected, candidates = collect_entries(root)
    total_files = sum(e.n_files for e in entries)
    total_bytes = sum(e.n_bytes for e in entries)

    print("=== runs/ 体积盘点（只读） ===")
    print(f"仓库根：{root}")
    print(f"runs/ 合计：{total_files} 个文件 / {_mb(total_bytes):.1f} MB / "
          f"{sum(1 for e in entries if e.is_dir)} 个一级目录")
    print()

    print("--- 一级条目（按体积降序） ---")
    for e in sorted(entries, key=lambda x: (-x.n_bytes, x.rel)):
        if e.is_dir and e.protected:
            tag = "保护区（整目录，文档引用）"
        elif e.is_dir and e.contains_protected:
            n_cand = sum(1 for c in candidates if c.rel.startswith(e.rel + "/"))
            tag = f"部分保护（{n_cand} 个候选）"
        elif e.is_dir:
            tag = "删除候选（整目录未受引用）"
        else:
            tag = "保护区（文档引用）" if e.protected else "删除候选"
        print(f"  {e.rel:<28} {_mb(e.n_bytes):9.1f} MB  {e.n_files:5d} 文件  {tag}")
    print()

    print("--- 保护区（文档引用，禁止删除） ---")
    refs = doc_refs(root)
    for e in sorted(protected, key=lambda x: (-x.n_bytes, x.rel)):
        src = ", ".join(e.refs) if e.refs else "（其下具体路径见下）"
        print(f"  {e.rel:<34} {_mb(e.n_bytes):9.1f} MB  <- {src}")
    listed = {e.rel for e in protected}
    for rel in sorted(refs):
        if rel not in listed and _is_protected(rel, refs):
            print(f"  {rel:<34} {'':>9}     <- {', '.join(refs[rel].sources)}")
    print()

    cand_bytes = sum(c.n_bytes for c in candidates)
    print(f"--- 删除候选（未受保护）：{len(candidates)} 项 / {_mb(cand_bytes):.1f} MB ---")
    for c in sorted(candidates, key=lambda x: (-x.n_bytes, x.rel))[:40]:
        kind = "空目录" if c.is_dir else "文件"
        print(f"  {c.rel:<40} {_mb(c.n_bytes):9.1f} MB  {kind}")
    if len(candidates) > 40:
        print(f"  …… 其余 {len(candidates) - 40} 项（按体积更小）")
    print()

    if not args.prune:
        print("提示：默认只读，未删除任何文件。加 --prune 打印将执行的 safe-rm 命令；")
        print("      加 --prune --yes 才真正执行（safe-rm 默认移入回收站）。")
        return 0

    if not candidates:
        print("没有删除候选，--prune 无事可做。")
        return 0

    safe_rm = resolve_safe_rm(args.safe_rm)
    if safe_rm is None:
        print("错误：找不到 safe-rm（项目规矩：删除一律经 safe-rm，不降级为裸删）。",
              file=sys.stderr)
        print("      用 --safe-rm <路径> 指定，或确认 F:\\tools\\bin 已在 PATH。", file=sys.stderr)
        return 2

    targets = [str(c.path) for c in sorted(candidates, key=lambda x: (-x.n_bytes, x.rel))]
    print("--- 将执行的 safe-rm 命令 ---")
    for i in range(0, len(targets), BATCH):
        print(format_safe_rm_command(safe_rm, targets[i:i + BATCH]))
    print()
    if not args.yes:
        print(f"干跑：以上命令**未执行**。{len(targets)} 个目标 / "
              f"{_mb(cand_bytes):.1f} MB 原样保留；确认后加 --yes 执行。")
        return 0

    rc = 0
    for i in range(0, len(targets), BATCH):
        chunk = targets[i:i + BATCH]
        cmd = format_safe_rm_command(safe_rm, chunk)
        print(f"执行：{cmd}")
        try:
            proc = subprocess.run(["pwsh", "-NoProfile", "-File", safe_rm, *chunk],
                                  capture_output=True, text=True, check=False, **no_window())
        except OSError as exc:  # pwsh 缺失等
            print(f"  safe-rm 启动失败：{exc}", file=sys.stderr)
            return 2
        out = (proc.stdout or "").strip()
        err = (proc.stderr or "").strip()
        if out:
            print(f"  stdout: {out}")
        if err:
            print(f"  stderr: {err}", file=sys.stderr)
        print(f"  exit={proc.returncode}")
        rc = rc or (0 if proc.returncode == 0 else 1)
    print(f"完成：{len(targets)} 个目标已交 safe-rm（{_mb(cand_bytes):.1f} MB），"
          f"默认进回收站可恢复。")
    return rc


if __name__ == "__main__":
    sys.exit(main())
