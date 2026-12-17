#!/bin/sh
# 项目 pre-commit 钩子：三道机械检查，失败即拒绝提交（兜底拦截，不是流程的全部）。
# 1) pool_cleanup_check.py —— TO-TICKETS/TECH_DEBT 清出机制（候选区状态 / 活跃表无 ✅❌ / 归档索引）
# 2) doc_sync.py --check —— CODE_WIKI 机械标记与文件引用（src_size / test_list / 开关 / 工具）+ 文本卫生（无 C0 控制字符/U+FFFD）+ 符号引用（src/x.rs::sym 有定义）
# 3) doc_standards_check.py —— DOCUMENTATION_STANDARDS 文档登记 / 双向覆盖 / 门禁挂载
#
# 由 scripts/install-hooks.bat 复制到 .git/hooks/pre-commit（.git/hooks 不入库，
# 换机器/重 clone 必须重装）。手动测试：sh .git/hooks/pre-commit
# 临时跳过：git commit --no-verify（跳过后请在收尾时手动补跑这三条）。
#
# 已知边界（勿据此宣称「文档健康」）：三道门禁只覆盖**机械层**——标记数字、登记集合、
# 结构上限、清出状态。叙述层（同一事实在两处、ADR 与修订记录脱节、跨文档数字过期）
# 不在覆盖内，靠 code-review 的 Standards 轴与收尾核对。
set -u

root=$(git rev-parse --show-toplevel) || exit 1
cd "$root" || exit 1

# python 解析器跨平台：Windows Git Bash 惯用 python，Linux 常用 python3。
if command -v python >/dev/null 2>&1; then
    PY=python
elif command -v python3 >/dev/null 2>&1; then
    PY=python3
else
    echo "pre-commit: 找不到 python/python3，三道机械检查全部无法执行。" >&2
    echo "  ⇒ 装好 python 或确认后 git commit --no-verify（并在收尾补跑）。" >&2
    exit 1
fi

failed=0

# 检查 1：清出机制。本仓候选区节名是「## 技术债候选区」。
if ! "$PY" scripts/pool_cleanup_check.py --check --candidate-section "## 技术债候选区"; then
    echo "" >&2
    echo "pre-commit 拦截：TO-TICKETS/TECH_DEBT 清出机制违规。" >&2
    echo "  候选区只留开放条目（📝/🔄）；完成项移入归档；活跃表禁 ✅/❌。" >&2
    failed=1
fi

# 检查 2：CODE_WIKI 机械标记 + 文件引用双向覆盖。
if ! "$PY" scripts/doc_sync.py --check; then
    echo "" >&2
    echo "pre-commit 拦截：机械标记漂移、文件/符号引用悬空、或文档含非法控制字符。" >&2
    echo "  标记漂移 ⇒ $PY scripts/doc_sync.py --write 后重新 add。" >&2
    echo "  引用悬空 ⇒ 改文档里的路径/符号（产物被删/符号被搬时同步改）。" >&2
    echo "  非法控制字符 ⇒ 用编辑工具重写该行（勿用 PowerShell 内嵌 python -c 批改含反引号的文本）。" >&2
    failed=1
fi

# 检查 3：文档规范总表（登记双向覆盖 / 门禁脚本存在 / 本钩子确实挂了三道）。
if ! "$PY" scripts/doc_standards_check.py --check; then
    echo "" >&2
    echo "pre-commit 拦截：DOCUMENTATION_STANDARDS.md 登记或门禁挂载违规。" >&2
    echo "  新增根级 .md 必须登记进「一、文档清单与单一事实来源分配」。" >&2
    failed=1
fi

exit $failed
