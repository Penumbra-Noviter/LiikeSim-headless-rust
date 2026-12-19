# DOCUMENTATION_STANDARDS —— liikesim-rs 文档规范总表

> 2026-12-10 建立（doc-scaffold 落地）。本文件是各核心文档的**规范总表**：角色 / 单一事实来源 /
> 格式与滚动 / 机械门禁。**明细规则以 `AGENTS.md` 为准**，本表只做索引与对照，不复制规则正文。
>
> 核心原则：**同一信息只允许存在于一个文档，其他文档引用而非复制**——凡在两处出现即漂移信号，
> 须合并或改为引用。
>
> 项目档位：**完整档**（模块数 ≥ 8、文档 > 1 页、多场景引用；`CODE_WIKI.md` + `scripts/doc_sync.py` 已就位）。

---

## 一、文档清单与单一事实来源分配

| 文档 | 角色 | 唯一来源（什么信息只归它管） |
|------|------|------------------------------|
| `AGENTS.md` | 行为规矩（项目级，继承全局） | 项目性质/基线记法、开工 preflight、改动纪律、**批次出口门（硬常量与必绿命令）**、文档分工表、环境事实与坑、记录规矩 |
| `PROJECT_REFERENCE.md` | 项目事实与决策 | 验收标准与**当前状态**（§2，唯一权威）、标定参数取舍（§3）、**已知差异编号索引**（§4，明细在 `reference/known-differences.md`）、基准数据（§5）、ADR 摘要索引（§6，全文在 `reference/adr.md`）、环境事实（§7） |
| `CODE_WIKI.md` | 技术细节单一权威源（兼 CODE_MAP，不另建） | 文件树（§1，模块职责明细在 `wiki/modules.md`）、socket 接口**索引**（§2，明细在 `wiki/socket-api.md`）、关键实现约束（§3，全文在 `wiki/constraints.md`）、逆向对应表（§4，明细在 `wiki/reverse-map.md`）、VSL 语义（§5，全文在 `wiki/vsl.md`）、开关登记索引（§6，全文在 `wiki/switches.md`）、诊断工具全表（§7）、数据格式与口径（§8，全文在 `wiki/data-formats.md`）、测试基线与验证命令（§9，清单在 `wiki/test-list.md`，M1 手册在 `wiki/test-organization.md`）、调试（§10，字段清单在 `wiki/debugging.md`） |
| `DEV_LOG.md` | 已做 + 叙述 | 每批的动机/改动/实测表/**否证清单**/预测偏差/过程遥测。只记「已做」，不记待办；现行区只留维护节 + 最新批（索引行），更早批次索引化到 `devlog/` |
| `TO-TICKETS.md` | **唯一任务池** | 活跃工单 + 已完成归档（每批一行）+ 交付后复核断言。待办**绝不落** DEV_LOG / memory |
| `TECH_DEBT.md` | 技术债候选池 | 未立项候选（编号/来源/强度/状态/归属方向）+ 复核关闭表 + 处置记录（滚动 2 节）；不自动进入 preflight 认领 |
| `DOCUMENTATION_STANDARDS.md` | 本文件（规范总表） | 文档角色与单一事实来源分配、单体上限与分卷约定、机械门禁清单 |
| `README.md` | 用户视角 | 一句话定位、怎么跑、技术栈、G1 指纹、文档导航 |
| `KNOWLEDGE_BASE.md` | 知识库路由（项目侧登记点） | 所属 vault / 项目页 / persona / 经验路径 |

**分卷产物 / 二级文档（不入登记集合，只做引用存在性校验）**：

- `devlog/` —— **二十二个归档文件**（`2026-11-*.md` × 3、`2026-12-*.md` × 19）+ `devlog/INDEX.md`（归档索引），
  来源 = `DEV_LOG.md`：① 批次 23 及更早的 49 节（2026-12-10，详见 §2.2）；② 批次 74…24 的 57 节
  （2026-12-14 / 批次 85，6 份 `2026-12-batches*.md`，每份 ≤ 85 KB）；③ 批次 89…75 的 15 节
  （2026-12-15 / 批次 106，`devlog/2026-12-batches89-75.md`，使现行 `DEV_LOG.md` ≤ 100 KB）；
  ④ 批次 107…90 的 19 节（2026-12-15 索引化，`devlog/2026-12-batches108-90.md`，使 `DEV_LOG.md` 608 行 / 76.8 KB → 91 行 / 18.8 KB）；
  ⑤ 批次 111…108 的 4 节（2026-12-16 批次 112 收口索引化，`devlog/2026-12-batches112-108.md`，使 `DEV_LOG.md` 62.9 KB → 27.2 KB）；
  ⑥ 批次 118…112 的节（`devlog/2026-12-batches118-112.md`；2026-12-18 `/retro` #5 补登进 `doc_sync` 覆盖面）；
  ⑦ 批次 125…119 的 7 节 + 2026-12-15–17 的 7 个维护节（2026-12-18 `/retro` #5/#6 两次滚动，`devlog/2026-12-batches125-119.md`，使 `DEV_LOG.md` 960 行 / 105.6 KB → 270 行 / 53.3 KB）；
  ⑧ 批次 130–128 的 3 节（2026-12-18 批次 131 收尾滚动，`devlog/2026-12-batches130-128.md`，使 `DEV_LOG.md` ≤ 60 KB；该批 131 新增节留在现行区）；
  ⑨ 批次 131 的 1 节 + 2026-12-18 的 4 个维护/发布节（2026-12-18 批次 132 收尾滚动，`devlog/2026-12-batches132-131.md`，使 `DEV_LOG.md` 61.9 KB → 47.5 KB）。
  ⑩ 批次 133 / 132 的 2 节（2026-12-19 批次 134 收尾滚动，`devlog/2026-12-batches134-132.md`，使 `DEV_LOG.md` ≤ 60 KB；批次 134 留在现行区）。
  ⑪ 批次 138–135 的 4 节（2026-12-19 批次 139 收尾滚动，`devlog/2026-12-batches138-135.md`；批次 139 与维护节留在现行区）。
- `reference/` —— `reference/known-differences.md`（已知差异 #21–#65 全文）+ `reference/known-differences-1-20.md`
  （#1–#20 全文分卷，2026-12-18 `/retro` #6；原文件 109 KB 超 100 KB 硬顶）+ `reference/adr.md`
  （ADR-1–ADR-11 全文，2026-12-18 分卷；原 `PROJECT_REFERENCE.md` §6），来源 = `PROJECT_REFERENCE.md` §4 / §6（详见 §2.4）。
- `wiki/` —— `wiki/socket-api.md`（§2 明细）、`wiki/test-list.md`（`test_list` 机械标记宿主）、
  `wiki/modules.md`（§1 模块职责边界）、`wiki/reverse-map.md`（§4 逆向对应）、`wiki/vsl.md`（§5 VSL 语义）、
  `wiki/data-formats.md`（§8 数据格式与口径）、`wiki/test-organization.md`（§9 M1 测试手册）、
  `wiki/debugging.md`（§10 调试字段）、`wiki/constraints.md`（§3 关键实现约束 1–20 全文，2026-12-18 `/retro` #5/#6 分卷）、
  `wiki/switches.md`（§6 开关全表全文，2026-12-18 分卷；`CODE_WIKI.md` §6 只留开关名索引与标记），
  来源 = `CODE_WIKI.md` §1/§2/§3/§4/§5/§6/§8/§9/§10（2026-12-15 批次 106 与 2026-12-18 分卷）。
- `benchmarks/` —— 一次性实验报告与可复现脚本（`benchmarks/2026-12-17-paired/REPORT.md` 为 Java-vs-Rust 受控配对基准）；原始 CSV/日志留本机 runs/，不入库；结论摘要归 `PROJECT_REFERENCE.md` §5.6。

## 二、格式与滚动约定

### 2.1 单体上限与分卷（2026-12-10 立）

- **上限**：单一文档 **≤ 2000 行 且 ≤ 100 KB**（行数或字节任一超限即列入分卷候选；两个条件不叠加判定）。
- **分卷目的地**：`devlog/`（历史节，按年代）· `reference/`（项目事实的长表）· `wiki/`（技术明细与机器表格）。
- **分卷三铁律**：
  1. **正文逐字搬移**，不改写、不重排、不摘要（归档由 `git log -p` 与归档文件共同承担）；
  2. **编号锚不变**：`§4 #N`、`§2.N`、`## 批次 N`、`#N` 等既有编号在目标文件里保持同一数值
     ⇒ **引用不必改写**。原文件不再为已归档节保留「编号 + 标题」索引表（2026-12-19 修正：
     该表随历史增长会反超体量阈值）——`DEV_LOG.md` 的索引表只留现行节，已归档批次的索引行
     在 `devlog/INDEX.md`；`reference/` / `wiki/` 分卷仍保留原编号索引（如 §4 编号表）；
  3. 每份归档文件头部写一行「自何处分卷、编号是否变化、索引在哪」。
- **分卷后验证（机械）**：搬走的每一段正文必须在目标文件里**逐字可命中**；原文件只剩索引与指针；
  跨文件引用（如 `CODE_WIKI.md §2.10`）统一改写成「`wiki/socket-api.md` + 原编号」。
- **体量机械检查（2026-12-18 `/retro` #6）**：`scripts/doc_standards_check.py` 扫根 `*.md` 与
  `wiki/` / `reference/` / `devlog/` / `research/` / `benchmarks/`：**> 2000 行或 > 100 KB（102400 B）⇒ FAIL**；
  `DEV_LOG.md` > 500 行或 > 60 KB（61440 B）⇒ **提示**（不阻断，把滚动变成显式待办）；
  非 `devlog/` 文档 > 1600 行或 > 80 KB ⇒ **提示**「接近硬顶 / 分卷候选」。
  自检：`python scripts/doc_standards_check.py --self-test`（8 组阈值两侧）。

### 2.2 `DEV_LOG.md`

- **现行区**：索引表（只列现行节；已归档批次索引行在 `devlog/INDEX.md`）+ 维护（取消不做 GUI 定位）+ 批次 139（最新）+ 末尾〈附录：`LS_*` 开关登记历史〉（自 `AGENTS.md` 迁入）；批次 138–135 已归档到 `devlog/2026-12-batches138-135.md`（2026-12-19 批次 139 收尾滚动），批次 134 已归档到 `devlog/2026-12-batches134-132.md`（2026-12-19 批次 138 收尾滚动），更早批次见 §一 bullet。
- **索引化阈值（2026-12-15 立）**：现行区超过 **500 行或 60 KB**（任一）时，把除维护节与最新一节外的历史节整段搬入 `devlog/` 区间归档（`YYYY-MM-batches<新>-<旧>.md`），原文件只留现行节索引行与指向 `devlog/INDEX.md` 的指针（2026-12-19 起：已归档批次的索引行不再留 `DEV_LOG.md`，只进 `devlog/INDEX.md`）；未超阈值不动作。**全局硬上限仍是 §2.1 的 2000 行 / 100 KB**（日志先滚动、参考文档到硬顶才分卷）。
- **归档区**：`devlog/` 二十二个归档文件（年代组 + 批次区间组，含 2026-12-15 新增的 `2026-12-batches89-75.md` 与 `2026-12-batches108-90.md`、2026-12-16 新增的 `2026-12-batches112-108.md`、2026-12-17 的 `2026-12-batches118-112.md`、2026-12-18 新增的 `2026-12-batches125-119.md` / `2026-12-batches127-126.md` / `2026-12-batches130-128.md` / 2026-12-19 新增的 `2026-12-batches134-132.md` / `2026-12-batches138-135.md`——含 2026-12-15–17 维护节）；其索引行在 `devlog/INDEX.md`（原锚点失效，改为「所在归档」列）。
- **检索顺序**：`devlog/INDEX.md` → 对应归档文件 → `git log -p -- DEV_LOG.md`。
- 每节含：动机 / 改动 / 实测表 / **否证清单** / 预测偏差；数字只写一处（验收状态归 `PROJECT_REFERENCE.md` §2）。

### 2.3 `CODE_WIKI.md`

- 机械标记的**宿主映射**写在 `scripts/doc_sync.py` 的 `MARKER_FILES`：`src_size` / `env_switch_count` /
  `tools_count` 在 `CODE_WIKI.md`，`test_list` 在 `wiki/test-list.md`（约 700 行机器表格不占正文）。
- 手改标记区会被 `--check` 判漂移；必须 `python scripts/doc_sync.py --write` 重算。
- `tools_count` 的登记集合只从 `CODE_WIKI.md` 正文取 ⇒ **§7 工具全表必须留在 `CODE_WIKI.md`**（不可外移）。
- `env_switch_count` 的 `doc_switches()` 也只从 `CODE_WIKI.md` 正文取 ⇒ **§6 开关名索引必须留在 `CODE_WIKI.md`**
  （全集 + `env_switch_count` 标记）；§6 的语义/表格明细可移至 `wiki/switches.md`（2026-12-18 已分卷，索引保留全部 39 个开关名）。

### 2.4 `PROJECT_REFERENCE.md`

- §2 验收状态是唯一权威（`AGENTS.md` 只留计数与指针，不抄逐项数值）。
- §4 只留「#N + 标题」索引；全文在 `reference/known-differences.md`（#21–#65）与 `reference/known-differences-1-20.md`（#1–#20，2026-12-18 `/retro` #6 分卷），编号不变；编号一致性由 `doc_standards_check.py` 对「主文件 + 分卷」并集校验。
- §6 只留「ADR 编号 + 标题」索引；全文在 `reference/adr.md`（ADR-1–ADR-11，2026-12-18 分卷），编号与标题不变（`PROJECT_REFERENCE.md` 从 98 KB 降至 75 KB 区间）。
- `CODE_WIKI.md` §6 只留「开关名按 6.1–6.4 分组索引」+ `env_switch_count` 标记；全文在 `wiki/switches.md`（2026-12-18 分卷），编号不变，`doc_sync` 的开关计数由索引名满足（`CODE_WIKI.md` 从 90 KB 降至 68 KB 区间）。

### 2.5 `TO-TICKETS.md` / `TECH_DEBT.md`

- 状态流转、清理与滚动规则以 `AGENTS.md` §3 与两文件头部「清出机制」为准；机械检查由
  `scripts/pool_cleanup_check.py` 执行（本仓候选区节名是「## 技术债候选区」，钩子里带
  `--candidate-section "## 技术债候选区"`）。

## 三、测试与验证

- 单元/集成：`cargo build --release` 干净 + `cargo test --release` 全绿（测试数看 `wiki/test-list.md` 与
  `CODE_WIKI.md` §9 的机械标记，不写死）。
- 一键门禁：`python tools/gate.py --full [--estimate-added <a> --estimate-deleted <b>]`（13 段：build /
  warnings / tests / doc_sync / g1 / proto_smoke / corpora / bands / self_test / switches / deps / churn /
  api_surface；build+warnings 与 tests 串行以保留早停，其余段并发执行（`--jobs`，默认 4）且按段序汇总；
  票面预估可选，给了只打「超预估」提示、不阻断）。
- 协议面：`python tools/proto_smoke.py --exe target/release/liikesim-rs.exe` 与
  `python tools/m2_parity_diff.py`（5 份语料），两者是**独立于被测代码的第三方断言**。

## 四、机械门禁

| 门禁 | 挂载点 | 作用 |
|------|--------|------|
| `scripts/pool_cleanup_check.py --check --candidate-section "## 技术债候选区"` | pre-commit（`scripts/pre-commit.sh`） | TO-TICKETS/TECH_DEBT 清出机制：候选区只留开放条目、**复核关闭表**（节标题层级自适应 `##`/`###`、状态列按表头探测、无状态列变体由 J1 候选区∩关闭表编号互斥 / J2 关闭表 ≤60 行 / J3 表内编号唯一 三条补足、`\|` 转义感知）、活跃表无 ✅❌、归档索引上限、表格列数、脚注编号。门禁**成功时也打印判定面**（每道检查一行「命中（布局=X，判据=Y）/ 跳过（原因）」），未知布局仍 exit 0 |
| `scripts/doc_sync.py --check` | pre-commit | CODE_WIKI 机械标记防漂移（`src_size` / `test_list` / 开关 / 工具四类）+ 文档里反引号包住的仓库相对路径存在性 + **文本卫生**（文档不得含 C0 控制字符（除 `\t\r\n`）或 U+FFFD —— 防 shell 转义吞字/乱码）+ **符号引用**（`src/<file>.rs::<sym>` 与「`src/<file>.rs` 的 `<sym>`」写法必须在该文件里有定义；`devlog/`、`DEV_LOG.md`、`TO-TICKETS.md`、`TECH_DEBT.md` 等历史叙述豁免）。**覆盖面 = `scripts/doc_sync.py` 的 `DOCS`` 显式列举**（根文档 + `devlog/`、`reference/`、`wiki/` 分卷；2026-12-15 分卷后追加 `devlog/2026-12-batches89-75.md`、`devlog/2026-12-batches108-90.md` 与 `wiki/` 6 份新分卷；2026-12-18 `/retro` #5/#6 补登 `devlog/2026-12-batches118-112.md` 并新增 `devlog/2026-12-batches125-119.md` / `reference/known-differences-1-20.md` / `wiki/constraints.md`；随后新增 `reference/adr.md` / `wiki/switches.md`，当前共 41 份），不用 glob 动态发现。**标记区边界**：`check_refs` 对每份文档先剥离 `<!-- doc_sync:begin … end -->` 区块再取反引号引用 ⇒ `wiki/test-list.md`（**整份处于 `test_list` 标记区内**）的反引号路径**不进入校验面**；把它列进 `DOCS` 的价值是它自身作为被引用文件仍可校验存在性。去重对/出现次数随文档演进，以脚本实跑为准（不再手抄数字） |
| `scripts/doc_standards_check.py --check` | pre-commit | 本总表合规：登记表格式与根目录 `.md` 双向覆盖、门禁表脚本存在、pre-commit 确实挂了三道；**已知差异编号一致性**（批次 92）：`PROJECT_REFERENCE.md` §4 索引编号集合 == `reference/known-differences*.md`（主文件 + 分卷）顶级编号集合、各自无重复、并集连续 `1..N`（漏改一侧/跳号/重号即 FAIL，四类失败面已 Falsify）；**文档体量阈值**（`/retro` #6，2026-12-18）：扫根 `*.md` + `wiki/` + `reference/` + `devlog/` + `research/` + `benchmarks/`，硬顶 >2000 行或 >100 KB（102400 B）⇒ FAIL、`DEV_LOG.md` >500 行或 >60 KB（61440 B）⇒ 提示（不阻断）、非 `devlog/` 文档 >1600 行或 >80 KB ⇒ 提示「分卷候选」；`--self-test` 8 组阈值自检 |
| `scripts/api_surface_check.py --base HEAD^ --head HEAD` | `tools/gate.py --full` 的 `api_surface` 段（/retro #3，2026-12-18） | 公共 API 面收窄/删除守卫：比较两提交间 `src/` 显式 `pub` 项（保留可见性的规范化签名集合差）；被删除/收窄/改签名的项必须在提交说明用 `API-SURFACE: <name>` 行声明或在本次提交新增的 `.api-surface-allow` 行，否则 exit 1；提交说明声称「纯搬移」却删 public 项 ⇒ exit 1；`2` = 无法判定。不覆盖 `pub use` 重导出 / trait 隐式公开方法 / 宏生成项 |

钩子体在 `scripts/pre-commit.sh`（入库，可 review），由 `scripts/install-hooks.bat` 复制到
`.git/hooks/pre-commit`（**不入库** ⇒ 换机器/重 clone 必须重跑安装器）。手动自测：
`sh .git/hooks/pre-commit` 应 exit 0；临时跳过用 `git commit --no-verify`（跳过后收尾补跑）。

**能力边界（不得据「门禁全绿」宣称文档健康）**：三道门禁只覆盖机械层——标记数字、登记集合、结构上限、
**文档体量阈值**（硬顶阻断 / 滚动阈值提示）、
清出状态、**引用存在性**（覆盖面已含分卷 41 份——`DOCS` 显式列举，`docgov2` 批次 2026-12-10 扩面；`doc_sync` 只校反引号包住的仓库相对路径存在性，
标记区内的引用仍被剥离不进校验面）、**文本卫生**（C0 控制字符 / U+FFFD）与**符号引用**（`src/<file>.rs::<sym>` 与
「`src/<file>.rs` 的 `<sym>`」须在该文件有定义；历史叙述文档豁免）。**叙述层**缺陷（同一事实双写、ADR 与修订记录脱节、
跨文档数字过期、`.scratch/` 引用失效、引用存在但内容错误、散文里的「N 条测试」与机械标记不一致）不在覆盖内，
靠 code-review 的 Standards 轴与收尾核对承接。**清出机制门禁的状态维度**在复核关闭表
无「状态」列时会显式打印「状态维度不适用，跳过（无状态列）」——由 J1/J2/J3 三条结构判据补足实质内容
（本仓 2026-12-10 `docgov2` 批次落地，此前该表检查对本仓是结构性 no-op：锚点层级与状态列位置假设双错）。

**与 doc-scaffold skill 模板的分叉**：本仓 `scripts/pool_cleanup_check.py` 与 `doc-scaffold` 分发的模板
（`~/.dsh/skills/doc-scaffold/scripts/pool_cleanup_check.py`）**已分叉**——本仓版支持「复核关闭表
无状态列变体」+ J1/J2/J3 + 判定面，模板版仍按 5 列带状态列假设（Control/conver 等项目沿用）。回推
候选见 `TECH_DEBT.md` 候选区 `TD-122`（`docgov2` 批次登记），本批**不回推**。

## 五、知识库闭环（`AGENTS.md` §3.5）

- 路由：`KNOWLEDGE_BASE.md` 声明 vault（当前 Obsidian `demo` 程序开发 vault；注册表在 `demo/项目/README.md`）。
- 预检（读）：先按路由选库，按 frontmatter `project:` 限定范围，两级加载（先扫摘要再精读），
  单次注入 ≤ 5 条 / ≤ 1000 字。
- 蒸馏（写）：阶段完成有教训时经 `distill-lesson` skill 写原子笔记（`summary` + `provenance` 必填）；无教训不写。
- 记忆分工：经验本体入知识库；会话 memory 只留快速指针（单向权威，细节以知识库为准）。

## 六、档位制（`AGENTS.md` §3.6）

| 档位 | 文档 | 启用条件（全部满足才升档） |
|------|------|---------------------------|
| 标准档（默认） | `AGENTS.md` + `PROJECT_REFERENCE.md` + `TO-TICKETS.md` + `DEV_LOG.md` | — |
| 完整档 | 标准档 + `CODE_WIKI.md` + `scripts/doc_sync.py` | 模块数 ≥ 8 且 文档 > 1 页 且 多场景引用（新人 / Agent / review） |

**本项目当前状态：完整档**（2026-08-15 升档；2026-12-10 补 `DOCUMENTATION_STANDARDS.md` 与三道 pre-commit 门禁）。
新增核心文档须先在本表「一、文档清单」登记角色与单一事实来源，再落盘。
