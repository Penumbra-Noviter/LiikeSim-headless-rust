r"""清出机制机械检查（挂 pre-commit，失败即拒绝提交）。

只读、无副作用——遵循仓库「gate first, side effects after」惯例，本脚本只报告违规与
处置指引，绝不自动修改文档（折叠/归档由人按指引执行，git 历史可溯）。

本脚本为**结构自适应**通用版，适用于各开发项目的同款 TECH_DEBT.md /
TO-TICKETS.md 文档（编号前缀 E-/TD-/R-/T- 均支持，连字符可选——`R64` 与 `TD-90`
两种风格均兼容），按文档结构自动判定两种模式：

- **simplified（B 简化，如 hanhua）**：无「技术债处置记录」台账节、已完成归档为每批一行
  纯索引 → 启用全部检查（含台账节缺失、纯索引行数上限）。
- **legacy（如 Control / GameCheating）**：保留处置记录台账与完整批次归档 → 跳过台账节
  缺失与纯索引相关检查，保留通用检查（候选区状态 / 复核关闭状态 / 活跃工单无 ✅❌ /
  重复标题 / 脚注最大编号一致 / 非空与必要节）。

检查项（唯一权威 = 各仓库 TECH_DEBT.md 规范说明「清出机制」，本清单为速览）：
1. TECH_DEBT 候选区主表只留开放条目（📝 待立项 / 🔄 进行中）
2. TECH_DEBT 不得再出现「技术债处置记录」台账节（仅 simplified 模式）
3. TECH_DEBT 复核关闭表：锚点层级自适应（标题文本 == 复核关闭，2–4 级）；状态列按表头探测
   （无「状态」列 ⇒ 判定面显式声明「状态维度不适用」）；统一执行 J1 候选区编号 ∩ 关闭表编号 = ∅、
   J2 行数 ≤ 60、J3 表内编号唯一（归一化保留字母段，TD-C1 ≠ TD-01）
4. TO-TICKETS 活跃工单/活跃表无 ✅/❌ 滞留
5. TO-TICKETS 已完成归档为每批一行纯索引，不得出现完整批次节（仅 simplified 模式）
6. TO-TICKETS 历史归档索引行数 ≤ MAX_INDEX_ROWS
7. 两文件无重复顶层（## ）标题（跳过代码块、忽略尾随空格）
8. 脚注「当前最大 X-N」（维护说明/处置记录说明节内）与两文件表格行编号（含 +/ 简写）
   最大编号一致（防漂移；编号前缀从候选区自动探测）
9. 两文件非空且含必要节（候选区 / 活跃工单 + 已完成归档）
10. 节内表格行列数与表头不符的行显式报格式异常——绝不静默跳过（防列错位漏判状态）

判定面（verdict ledger）：`check_files(..., report=[...])` 承载每道检查一条「命中（布局 /
判据）/ 跳过（原因）」，由检查函数写入、与执行路径同源；成功时也打印，节缺失跳过且仍
exit 0，只有违规才 exit 1。单元格切格支持 GFM 转义 ``\|``（还原为单元格内 `|`）。
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Callable
from pathlib import Path

__all__ = ["MAX_INDEX_ROWS", "check_files", "main"]

MAX_INDEX_ROWS = 60
# 复核关闭表行数上限（与清出机制「60 行滚动保留」同源）；不复用 MAX_INDEX_ROWS（语义不同）
MAX_CLOSED_ROWS = 60
_STATUS_OPEN = {"📝 待立项", "🔄 进行中"}
_STATUS_CLOSED = "❌ 复核关闭"
_COL_ID = 0
_COL_STATUS = 4

_DISPOSAL_SECTION = "## 技术债处置记录"
_CANDIDATE_SECTION = "## 技术债候选区"
# 复核关闭锚点改为「标题文本 == 复核关闭」+ 层级自适应（旧锚 `### 复核关闭` 与本仓不符，曾整道 no-op）
_CLOSED_SECTION_TITLE = "复核关闭"
_ACTIVE_SECTIONS = ("## 活跃工单", "## 活跃表")
_INDEX_SECTION_PREFIX = "## 已完成归档"
# 历史归档索引节（与完整归档节分离；首列是批次号不是年份）
_ARCHIVE_INDEX_SECTION = "## 历史归档索引"
_MAINTENANCE_SECTIONS = ("## 维护说明", "## 处置记录说明")
_TOP_HEADING = "## "
_BATCH_SECTION_RE = re.compile(r"^### 20\d\d")
_INDEX_ROW_RE = re.compile(r"^\| \d+ \|")
# 脚注/编号连字符可选：兼容带连字符（E-225 / TD-90）与无连字符（R64）两种编号风格
_FOOTER_PATTERN = re.compile(r"当前最大 ([A-Za-z]+-?\d+)")
_ID_PREFIX_RE = re.compile(r"^\|\s*([A-Za-z]+)-?(\d+)")
# 编号正则模板：`{p}` 由 _e_numbers 按探测前缀填充（E / TD / R / T）
_E_PATTERN = r"(?<![\w-]){p}-?(\d+)(?:[+/](\d+))*"
# 空态占位符：表格节无条目时的 `| _（无）_ |` / `_（无）_` 行不参与状态判定
_EMPTY_PLACEHOLDERS = {"_（无）_", "（无）", "暂无", "_（空）_", "（空）", "—"}
# 表头首格标签（不同项目「编号」列名不同，如 Control 的候选区、conver 的 Ticket）
_HEADER_FIRST_CELLS = {"编号", "候选", "Ticket", "批次", "编号（E-N）"}
_HEADING_RE = re.compile(r"^(#{2,4})\s+(.*)$")  # 2–4 级标题 → (层级, 标题文本)
_ROW_ID_RE = re.compile(r"^\s*([A-Za-z]+-?[A-Za-z]*\d+)")  # TD-C1 / TD-85 / R64
_ID_NORM_RE = re.compile(r"^([A-Za-z]+)-?([A-Za-z]*)(\d+)$")  # 归一化输入


def _cells(line: str) -> list[str]:
    """表格行去壳取格，支持 GFM 转义 ``\\|``：未转义竖线切格，再还原 ``\\|`` 为 ``|``。"""
    core = line.strip()
    if core.startswith("|"):
        core = core[1:]
    if core.endswith("|") and not core.endswith("\\|"):
        core = core[:-1]
    out: list[str] = []
    buf: list[str] = []
    escaped = False
    for ch in core:
        if escaped:
            buf.append(ch)
            escaped = False
            continue
        if ch == "\\":
            buf.append(ch)
            escaped = True
            continue
        if ch == "|":
            out.append("".join(buf).strip())
            buf = []
            continue
        buf.append(ch)
    out.append("".join(buf).strip())
    return [c.replace("\\|", "|") for c in out]


def _detect_prefix(td: str) -> str:
    """从候选区/复核关闭表首个编号提取前缀（E / TD / T），默认 E。"""
    for line in td.splitlines():
        m = _ID_PREFIX_RE.match(line)
        if m:
            return m.group(1)
    return "E"


def _is_simplified(td: str) -> bool:
    """simplified = 无「技术债处置记录」台账节（B 简化结构）。"""
    return _DISPOSAL_SECTION not in td


def _section_end_line(lines: list[str], at: int, level: int) -> str | None:
    """返回 `at` 之后第一个层级 ≤ `level` 的标题行原文（作为 `_table_rows` 的 `end_prefix`）。

    与 `_find_closed_section` 的节结束判据同款；返回 None 表示 till-EOF。
    抽出来共用是为了候选区扫描不会误吞中间同级/更高级节（Falsify F1：中间插
    一个合法 `##` 节时，仅用 `## 复核关闭` 字面前缀作 end_prefix 会把中间节的
    表格行当候选区数据行，触发假阳格式异常）。
    """
    for j in range(at + 1, len(lines)):
        if (m := _HEADING_RE.match(lines[j].strip())) and len(m.group(1)) <= level:
            return lines[j]
    return None


def _find_closed_section(text: str) -> tuple[int, int, int] | None:
    """定位复核关闭节 → (锚层级, 锚行索引, 节结束行索引(不含))；未找到返回 None。

    锚 = 去前导 # 后标题文本 == 复核关闭、层级 2–4；节范围 = 锚行之后到下一个
    层级 ≤ 锚层级的标题为止（否则候选区扫描会误吞关闭表行）。
    """
    lines = text.splitlines()
    at = next((i for i, l in enumerate(lines)
               if (m := _HEADING_RE.match(l.strip())) and m.group(2).strip() == _CLOSED_SECTION_TITLE), None)
    if at is None:
        return None
    level = len(_HEADING_RE.match(lines[at].strip()).group(1))
    end = next((j for j in range(at + 1, len(lines))
                if (m := _HEADING_RE.match(lines[j].strip())) and len(m.group(1)) <= level), len(lines))
    return level, at, end


def _norm_id(raw: str) -> str | None:
    """编号归一化：大写 + 保留前缀/中段字母 + 数字去前导零。TD-C1→TD-C1、TD-01→TD-1。

    保留中段字母 ⇒ TD-C1 与 TD-01 是两个编号（否则 TD-C1/TD-01、TD-C4/TD-04、
    TD-C5/TD-05 三对会立刻假红，见 R2）。
    """
    m = _ID_NORM_RE.match(raw.strip())
    return f"{m.group(1).upper()}-{m.group(2).upper()}{int(m.group(3))}" if m else None


def _e_numbers(text: str, prefix: str) -> list[int]:
    """仅对表格行（| 开头）提取 `{prefix}[-]N` 编号（含 `+M`/`/M` 简写）。

    排除正文/列表行：正文大号假编号（如 E-999）不应拉高 max 造成 footer 误报；
    footer 行自报数字不得参与 max（否则「当前最大 E-250」自洽漏报方向性缺陷）。
    """
    nums: list[int] = []
    pattern = _E_PATTERN.format(p=prefix)
    for line in text.splitlines():
        if not line.strip().startswith("|"):
            continue
        for m in re.finditer(pattern, line):
            nums.append(int(m.group(1)))
            # 简写 `+M`/`/M` 在完整匹配串内直接提取（不依赖连字符位置）
            nums.extend(int(s) for s in re.findall(r"[+/](\d+)", m.group(0)))
    return nums


def _is_placeholder_row(cells: list[str]) -> bool:
    """整行空态占位判定（如 `| — | （无待立项条目） | — | — | — | — |`）。

    编号列与状态列皆为占位符/空 → 非数据行，跳过状态判定。
    真实数据行编号列形如 `E-225`/`TD-85`/`T-01`，不命中。
    """
    first = cells[_COL_ID]
    if not (
        first in _EMPTY_PLACEHOLDERS
        or first.startswith("（无")
        or first.startswith("（当前无")
    ):
        return False
    if len(cells) <= _COL_STATUS:
        return True
    status = cells[_COL_STATUS]
    return not status.strip() or status in _EMPTY_PLACEHOLDERS


def _table_rows(
    text: str, start: str, end_prefix: str | None, expect_cells: int | None
) -> tuple[list[list[str]], list[str]]:
    """取节内表格行：返回 (可判定行, 格式异常行原文)。

    expect_cells = 期望列数；None = 以节内表头行（首格属 _HEADER_FIRST_CELLS）的列数为准
    （兼容各项目表头列数差异，如 conver 活跃表 4 列）。列数不符的行列为格式异常
    （不静默跳过，防漏判）。分隔行（含 `| :--- |` 对齐）、表头与整行占位跳过。
    """
    lines = text.splitlines()
    rows: list[list[str]] = []
    malformed: list[str] = []
    on = False
    for line in lines:
        if line.startswith(start):
            on = True
            continue
        if on and end_prefix is not None and line.startswith(end_prefix):
            break
        if not on:
            continue
        stripped = line.strip()
        if not stripped or not stripped.startswith("|"):
            continue
        if set(stripped) <= {"|", "-", " ", ":"}:
            continue
        cells = _cells(line)
        if not cells:
            continue
        if cells[0] in _HEADER_FIRST_CELLS:
            if expect_cells is None:
                expect_cells = len(cells)  # 表头列数即表格契约列数
            continue
        if _is_placeholder_row(cells):
            continue  # 整行空态占位（候选区/复核关闭「无条目」占位），非数据行
        if len(cells) == 1 and cells[0] in _EMPTY_PLACEHOLDERS:
            continue  # 单格空态占位行（如 `| _（无）_ |`）
        if expect_cells is not None and len(cells) != expect_cells:
            malformed.append(stripped[:80])
            continue
        rows.append(cells)
    return rows, malformed


def _table_violations(
    text: str,
    start: str,
    end_prefix: str | None,
    expect_cells: int | None,
    label: str,
    check_row: Callable[[list[str]], str | None],
) -> list[str]:
    """节内表格行状态检查：check_row(row) 返回违规描述（None = 通过）。

    格式异常行独立报告，不做状态判定。
    """
    rows, malformed = _table_rows(text, start, end_prefix, expect_cells)
    expect_note = "以表头列数为准" if expect_cells is None else f"应 {expect_cells} 列"
    violations = [f"{label} 表格格式异常（{expect_note}）：{r}" for r in malformed]
    for cells in rows:
        msg = check_row(cells)
        if msg:
            violations.append(msg)
    return violations


def _check_candidate_section(
    text: str,
    section: str = _CANDIDATE_SECTION,
    end_prefix: str | None = None,
    ledger: list[str] | None = None,
) -> list[str]:
    def bad(cells: list[str]) -> str | None:
        # 无表头契约（表头行整行缺失）时 expect_cells 在 _table_rows 内保持 None，
        # 短数据行会以原生列数进入 rows；这里长度守卫防 `cells[_COL_STATUS]` IndexError
        # （Falsify F2，revfals_A4.py::X2 实测崩栈），改为显式报格式异常——与检查项 10
        # 「节内表格行列数与表头不符的行显式报格式异常，绝不静默跳过」契约一致。
        if len(cells) <= _COL_STATUS:
            return (
                f"TECH_DEBT 候选区 表格格式异常（找不到表头行，行仅 {len(cells)} 列 < 状态列 "
                f"{_COL_STATUS + 1}）：{' | '.join(cells)}"
            )
        if not any(cells[_COL_STATUS].startswith(s) for s in _STATUS_OPEN):
            return (
                f"TECH_DEBT 候选区 {cells[_COL_ID]} 状态「{cells[_COL_STATUS]}」非开放条目——"
                "已处置条目整行移出候选区，处置详情只写 DEV_LOG"
            )
        return None

    # 截止 = 复核关闭节锚行（层级自适应定位，由调用方传入）；未找到则下一顶级节（## ）
    violations = _table_violations(text, section, end_prefix, None, "TECH_DEBT 候选区", bad)
    if ledger is not None:
        ran = any(line.startswith(section) for line in text.splitlines())
        ledger.append(f"候选区：{'命中' if ran else '跳过（未找到节）'}（布局={section}，判据=状态∈开放集）")
    return violations


# ---- 复核关闭表三条实质判据（J1/J2/J3）：与布局无关地统一执行 ----
# 独立具名，便于探针对单条判据做「恒返回 []」反证（可失败性证据 #9）


def _j1_no_overlap(candidate_ids: set[str], closed_ids: set[str]) -> list[str]:
    """J1：候选区编号 ∩ 复核关闭表编号 = ∅（同一编号不可既是开放又已关闭）。"""
    overlap = sorted(candidate_ids & closed_ids)
    return ([f"TECH_DEBT 复核关闭表 J1：编号 {', '.join(overlap)} 同时出现在候选区与复核关闭表"
             "——同一编号不可既是开放条目又已关闭"] if overlap else [])


def _j2_row_cap(row_count: int) -> list[str]:
    """J2：复核关闭表数据行数 ≤ MAX_CLOSED_ROWS（60 行滚动保留）。"""
    return ([f"TECH_DEBT 复核关闭表 J2：{row_count} 行 > 上限 {MAX_CLOSED_ROWS}——删最旧行"
             "（git 历史可溯：git log -p -- TECH_DEBT.md）"] if row_count > MAX_CLOSED_ROWS else [])


def _j3_ids_unique(norm_ids: list[str]) -> list[str]:
    """J3：复核关闭表内编号（归一化后）唯一。入参含重复项，按计数查重。"""
    seen: dict[str, int] = {}
    for n in norm_ids:
        seen[n] = seen.get(n, 0) + 1
    return [f"TECH_DEBT 复核关闭表 J3：编号 {n} 重复出现 {c} 次"
            for n, c in sorted(seen.items()) if c > 1]


def _check_closed_section(
    text: str, candidate_ids: set[str] | None = None, ledger: list[str] | None = None
) -> list[str]:
    """复核关闭表检查：层级自适应锚点 + 状态列按表头探测 + J1/J2/J3 + 判定面。

    状态列按表头探测；无「状态」列 ⇒ 判定面显式声明「状态维度不适用」（不静默），
    由 J1/J2/J3 补足实质内容（R7）。节缺失 ⇒ 判定面「跳过（未找到）」并返回 []
    （未知布局不阻断）。编号归一化保留字母段（TD-C1 ≠ TD-01）。
    """
    found = _find_closed_section(text)
    if found is None:
        if ledger is not None:
            ledger.append("复核关闭表：跳过（未找到复核关闭节）")
        return []
    level, a, e = found
    lines = text.splitlines()
    ncols = 0
    status_idx = None
    for line in lines[a + 1:e]:  # 表头：找首个编号列名行 → 列数 + 状态列索引
        if line.strip().startswith("|") and (c := _cells(line)) and c[0] in _HEADER_FIRST_CELLS:
            ncols, status_idx = len(c), next((i for i, n in enumerate(c) if "状态" in n), None)
            break
    rows, malformed = _table_rows(text, lines[a], lines[e] if e < len(lines) else None, None)
    violations = [f"TECH_DEBT 复核关闭表 表格格式异常（应 {ncols} 列）：{r}" for r in malformed]
    if status_idx is not None:  # 有状态列才判「全为 ❌ 复核关闭」
        violations += [
            f"TECH_DEBT 复核关闭表 {c[_COL_ID]} 状态「{c[status_idx]}」非「{_STATUS_CLOSED}」"
            for c in rows if not c[status_idx].startswith(_STATUS_CLOSED)
        ]
    # J1/J2/J3（编号归一化保留字母段，TD-C1 ≠ TD-01）
    norm_ids = []
    for c in rows:
        m = _ROW_ID_RE.match(c[_COL_ID])
        if m and _norm_id(m.group(1)):
            norm_ids.append(_norm_id(m.group(1)))
    cand_norm = {n for n in (_norm_id(i) for i in candidate_ids or []) if n}
    violations += _j1_no_overlap(cand_norm, set(norm_ids))
    violations += _j2_row_cap(len(rows)) + _j3_ids_unique(norm_ids)
    if ledger is not None:
        st = "" if status_idx is not None else "无状态列，状态维度不适用，跳过（无状态列）"
        ledger.append(
            f"复核关闭表：命中（布局={'#' * level} {_CLOSED_SECTION_TITLE} / {ncols} 列{st}，判据="
            f"{'状态+' if status_idx is not None else ''}J1+J2+J3，可判定行={len(rows)}）"
        )
    return violations


def _check_active_section(
    text: str, ledger: list[str] | None = None
) -> list[str]:
    def bad(cells: list[str]) -> str | None:
        if any(("✅" in c or "❌" in c) for c in cells):
            return f"TO-TICKETS 活跃工单出现完成/关闭态行「{'|'.join(cells[:2])}」——完成即归档"
        return None

    violations: list[str] = []
    for section in _ACTIVE_SECTIONS:
        # expect_cells=None：列数以节内表头为准（conver 活跃表 4 列 / 标准 3 列均兼容）
        violations += _table_violations(
            text, section, _INDEX_SECTION_PREFIX, None, "TO-TICKETS 活跃工单", bad
        )
    if ledger is not None:
        hit = next((s for s in _ACTIVE_SECTIONS if any(
            line.startswith(s) for line in text.splitlines())), None)
        ledger.append(f"活跃工单：{'命中' if hit else '跳过（未找到节）'}"
                      f"（布局={hit or '—'}，判据=无 ✅/❌ 滞留）")
    return violations


def _check_no_full_batch_sections(text: str) -> list[str]:
    relics = [l for l in text.splitlines() if _BATCH_SECTION_RE.match(l)]
    if relics:
        return [
            "TO-TICKETS 出现完整批次节，须折叠为索引行（每批一行）："
            + "；".join(r.strip("# ").split("（")[0] for r in relics[:5])
        ]
    return []


def _check_index_row_count(text: str) -> list[str]:
    count = 0
    in_section = False
    for line in text.splitlines():
        if line.startswith(_ARCHIVE_INDEX_SECTION):
            in_section = True
            continue
        if in_section and line.startswith(_TOP_HEADING):
            break
        if in_section and _INDEX_ROW_RE.match(line):
            count += 1
    if count > MAX_INDEX_ROWS:
        return [
            f"TO-TICKETS 历史归档索引 {count} 行 > 上限 {MAX_INDEX_ROWS}——删最旧（git 历史可溯）"
        ]
    return []


def _check_duplicate_heads(text: str, label: str) -> list[str]:
    heads: list[str] = []
    in_fence = False
    for line in text.splitlines():
        if line.strip().startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        if line.startswith(_TOP_HEADING):
            heads.append(line.rstrip())
    seen: dict[str, int] = {}
    for h in heads:
        seen[h] = seen.get(h, 0) + 1
    dups = [h for h, n in seen.items() if n > 1]
    return [f"{label} 重复顶层标题「{h}」×{seen[h]}" for h in dups]


def _check_disposal_section_absent(text: str) -> list[str]:
    if _DISPOSAL_SECTION in text:
        return [
            f"TECH_DEBT 出现「{_DISPOSAL_SECTION}」台账节——2026-08-31 简化后删除，处置详情只写 DEV_LOG"
        ]
    return []


def _footer_max_from(text: str) -> int | None:
    """锁定「维护说明」（兼容旧名「处置记录说明」）节内解析脚注「当前最大 X-N」。

    节名锚定可避免正文其他位置出现「当前最大 E-99」之类的文字被误当脚注。
    返回 None 有两种含义：无维护说明节（该仓库无此约定，调用方跳过检查）或
    有节但无脚注标记（该仓库有约定却缺锚点，应报「脚注缺失」）。
    """
    lines = text.splitlines()
    in_section = False
    for line in lines:
        if line.startswith(_MAINTENANCE_SECTIONS[0]) or line.startswith(_MAINTENANCE_SECTIONS[1]):
            in_section = True
            continue
        if in_section:
            m = _FOOTER_PATTERN.search(line)
            if m:
                # 兼容带/不带连字符（TD-90 / R71）：取编号尾部数字
                tail = re.search(r"(\d+)$", m.group(1))
                return int(tail.group(1)) if tail else None
    return None


def _has_maintenance_section(text: str) -> bool:
    return any(s in text for s in _MAINTENANCE_SECTIONS)


def _check_footer_max(texts: list[str], footer_text: str, prefix: str) -> list[str]:
    # 无维护说明/处置记录说明节 = 该仓库没有「当前最大编号」约定 → 跳过 footer 检查
    if not _has_maintenance_section(footer_text):
        return []
    all_nums: list[int] = []
    for t in texts:
        all_nums.extend(_e_numbers(t, prefix))
    max_num = max(all_nums) if all_nums else None
    footer_num = _footer_max_from(footer_text)
    if footer_num is None:
        return ["TECH_DEBT 脚注缺失「当前最大 X-N」标记（应在「维护说明/处置记录说明」节内）"]
    if max_num is None or footer_num != max_num:
        return [
            f"TECH_DEBT 脚注「当前最大 {prefix}-{footer_num}」与全库最大编号 {prefix}-{max_num} 不一致"
        ]
    return []


def check_files(
    tech_debt: Path,
    tickets: Path,
    mode: str | None = None,
    candidate_section: str = _CANDIDATE_SECTION,
    report: list[str] | None = None,
) -> list[str]:
    """对两文件执行全部清出规则检查，返回违规列表（空 = 合规）。

    结构自适应：自动探测编号前缀；simplified/legacy 模式默认按「是否存在处置记录台账节」
    自动判定，也可用 mode="simplified" / "legacy" 显式指定（测试/防护场景用显式，
    避免「台账节重现」这类防护项自身翻转模式判定）。candidate_section 覆盖候选区节名
    （conver mobile 用「候选区」）。

    report（可选关键字参数）= **判定面（verdict ledger）**第二通道：每道检查一条
    「命中（布局 X，判据 Y）/ 跳过（原因）」，由各检查函数写入（与实际执行路径同源，
    不在打印处另写）。返回类型 / __all__ / exit code 契约不变——pre-commit 钩子只看
    exit code，不联动改。合规与跳过由此可区分（否则判定面会退化成自证）。
    """
    if not tech_debt.is_file():
        return [f"缺少 {tech_debt}"]
    if not tickets.is_file():
        return [f"缺少 {tickets}"]
    td = tech_debt.read_text(encoding="utf-8")
    tk = tickets.read_text(encoding="utf-8")
    prefix = _detect_prefix(td)
    simplified = (mode == "simplified") if mode else _is_simplified(td)
    violations: list[str] = []
    ledger: list[str] = [
        f"模式：{'simplified' if simplified else 'legacy'}"
        f"（处置记录台账{'缺失' if simplified else '存在'}）"
    ]
    if not td.strip():
        violations.append("TECH_DEBT.md 为空（应含候选区 / 复核关闭 / 维护说明）")
    if not tk.strip():
        violations.append("TO-TICKETS.md 为空（应含活跃工单 / 已完成归档索引）")
    if td.strip() and candidate_section not in td:
        violations.append(f"TECH_DEBT 缺少「{candidate_section}」节")
    if tk.strip() and not any(s in tk for s in _ACTIVE_SECTIONS):
        violations.append("TO-TICKETS 缺少「活跃工单/活跃表」节")
    if tk.strip() and _INDEX_SECTION_PREFIX not in tk:
        violations.append("TO-TICKETS 缺少「已完成归档」节")

    # 候选区截止 = 候选区锚行之后第一个 ≤ 锚层级的标题（与 _find_closed_section 同款层级自适应；
    # 不可直接用「复核关闭节锚行」作 end_prefix —— 中间若插入其它合法顶级节，候选区扫描会
    # 误吞它们的表格行当数据行，触发假阳格式异常（Falsify F1，revfals_A5.py 实测 3 条假红）。
    lines = td.splitlines()
    cand_at = next((i for i, l in enumerate(lines) if l.startswith(candidate_section)), None)
    if cand_at is not None:
        cand_level = len(_HEADING_RE.match(lines[cand_at].strip()).group(1)) \
            if _HEADING_RE.match(lines[cand_at].strip()) else 2
        candidate_end = _section_end_line(lines, cand_at, cand_level)
    else:
        candidate_end = _TOP_HEADING
    # 候选区编号（供 J1；候选区状态检查已是 live 的，此处只额外取编号）
    cand_rows, _ = _table_rows(td, candidate_section, candidate_end, None)
    candidate_ids = {
        norm for c in cand_rows
        if (m := _ROW_ID_RE.match(c[_COL_ID])) and (norm := _norm_id(m.group(1)))
    }
    violations += _check_candidate_section(td, candidate_section, candidate_end, ledger)
    violations += _check_closed_section(td, candidate_ids, ledger)
    violations += _check_active_section(tk, ledger)
    violations += _check_duplicate_heads(td, "TECH_DEBT")
    violations += _check_duplicate_heads(tk, "TO-TICKETS")
    violations += _check_footer_max([td, tk], td, prefix)
    if not _has_maintenance_section(td):
        ledger.append("脚注编号：跳过（无维护说明/处置记录说明节）")
    if _ARCHIVE_INDEX_SECTION in tk:
        violations += _check_index_row_count(tk)
        ledger.append("历史归档索引上限：命中（历史归档索引节 ≤ 60 行）")
    if simplified:
        violations += _check_disposal_section_absent(td)
        violations += _check_no_full_batch_sections(tk)
    if report is not None:
        report.extend(ledger)
    return violations


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="清出机制机械检查（pre-commit 挂载，失败 exit 1；检查仓库根 TECH_DEBT.md / TO-TICKETS.md）"
    )
    # --check 为兼容各仓库文档/hook 既有引用而保留：恒执行检查，不改变行为
    ap.add_argument("--check", action="store_true", help="执行检查（默认即执行，兼容显式调用）")
    ap.add_argument(
        "--tickets-file",
        type=str,
        default="TO-TICKETS.md",
        help="任务池文件名（conver system 用 TICKETS.md，默认 TO-TICKETS.md）",
    )
    ap.add_argument(
        "--candidate-section",
        type=str,
        default=None,
        help="候选区节名（conver mobile 用「候选区」，默认「技术债候选区」）",
    )
    args = ap.parse_args(argv)
    root = Path(__file__).resolve().parent.parent
    candidate = args.candidate_section or "## 技术债候选区"
    ledger: list[str] = []
    violations = check_files(
        root / "TECH_DEBT.md",
        root / args.tickets_file,
        candidate_section=candidate,
        report=ledger,
    )
    # 判定面：成功时也打印（让人一眼确认哪些检查真跑了）；违规时附在明细后。
    # 行文由 check_files 的检查函数写入（report 通道），此处只打印、不另写结论文案。
    if violations:
        print(f"[pool-cleanup] {len(violations)} 项不通过：")
        for v in violations:
            print(f"  - {v}")
        print("处置指引：候选区只留开放条目；处置详情写 DEV_LOG；归档每批一行入索引（≤60）；")
        print("          表格行列数须与表头一致；脚注最大编号与全库一致；可 git commit --no-verify 临时绕过，但请随后补上。")
        return 1
    print("[pool-cleanup] OK：候选区 / 复核关闭 / 归档索引 / 脚注编号全部合规")
    print("[pool-cleanup] 判定面（verdict ledger）：")
    for line in ledger:
        print(f"  · {line}")
    return 0


if __name__ == "__main__":
    sys.exit(main())