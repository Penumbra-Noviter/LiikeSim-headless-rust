#!/usr/bin/env python
"""derive_corpus.py —— 从原版实测响应**机械派生** m6 对拍语料（第 5 份黄金语料）。

输入：`tools/golden/m6_people_nmv/orig_responses.json`（`tools/m6_probe.py` 的采集产物，
262 条 case，全部 `raw` 为原版 jar 在线实测；111 条是 `aux` 辅助调用，1 条带
`invalid: "scene-reset"`）。
输出：`tools/golden/m6_people_nmv/m6_people_nmv.json`（喂给 `tools/m2_parity_diff.py`）。

## 为什么要有这个脚本（而不是手写语料）

与 M5 同一条纪律（`tools/golden/m5_obstacles/derive_corpus.py` 的 docstring 是同源表述）：
语料的 `expected` 必须**逐字来自原版实测**，不能是手打的。本脚本只做三件事：

① 挑哪些实测 case 进语料（`PLAN` 表：`id` / `mode` / `kind` / `covers` / `setup`，
   **不含任何响应字面量**）；
② 把 `orig_responses.json` 里对应 case 的 `raw` 原样搬进 `expected`（该解析成 JSON 的按
   `mode` 解析；`D3` 类保持 `None`，因为原版对这些输入**关连接、无串可抄**）；
③ 拼出 `meta` 自述块（`net` / `step` / `reset` 也来自实测产物，不是手抄）。

⇒ 脚本里**一个响应字面量都没有**：改原版响应后必须重跑 `--write` 语料才会变，
这就是「语料 ≠ 手工编造」的机器证明（AC1 的 AST 检查是它的机械证据）。

## mode 选择规则（票面契约 C）

| 响应形态 | mode |
|---|---|
| 中文串（成功 / 族内错误 / D3 自定串） | `exact` |
| `getPeopleIdList`（Java `ArrayList.toString()` 文本 `[1, 2]`） | `exact`（顺序也是契约，见共识 §10 否证 4） |
| `getSinglePeopleInfo`（Gson JSON 对象） | `json_semantic`（不比键序、不比 `1.0E9` 与 `1000000000.0` 的文本形态） |
| 原版关连接（`conn == "CLOSED"`） | `exact` + `expected: null` + `expected_diff: "D3"` + `expect_prefix: "请求失败："` |

## 排除项（AC3 明令 + 票面 §高不确定实现点 1b）

* `aux == true` 的 111 条**不单独立 case**（它们只作 `setup` 重放）；
* `invalid` 条目（`P35_speed_4`，原版换道 NPE 把整场景重置）**不进语料**；
* Phase H（`P34/P35/P36_*` 的速度序列）**不进语料**：它依赖原版车辆动力学（TD-16 让行顾问），
  本实现不复刻让行 ⇒ 必然不同，属已登记已知差异而非协议面差异；
* Phase I（`P37*`，`peopleId:"abc"` 永久毒化）**不进语料**：原版该输入返回成功串后**毒化整个
  行人子系统**，本实现按裁决 Q3-A 直接回 `请求失败：peopleId不是整数` —— 这是**输入形态**上的
  已定分叉，不落在 D3 的「原版关连接、无串可抄」理由内（原版这里有串），故不能靠白名单放行，
  也不许伪造 expected（详见 `meta.coverage_note`）。

## 用法

    python tools/golden/m6_people_nmv/derive_corpus.py --check    # 语料与实测不一致 ⇒ exit 1
    python tools/golden/m6_people_nmv/derive_corpus.py --write    # 重新生成语料
    python tools/golden/m6_people_nmv/derive_corpus.py --print    # 打印将生成的语料到 stdout

退出码：0 一致 / 1 有漂移（`--check`）或写失败。

## 换行归一化（TD-74 的同一条修法，本脚本出生即带）

本仓 `core.autocrlf=true` ⇒ git 在 Windows 工作区把入库的 LF 语料 checkout 成 **CRLF**。
若 `--check` 拿「读入原文」与「`\\n` 渲染结果」逐字节比，就会**对同一逻辑内容恒报不一致**
（守卫恒红 = 没有守卫）。故 `--check` 读入后先归一化换行再比；`--write` 仍按 `\\n` 写出
（入库形态稳定，diff 只反映内容）。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any

__all__ = [
    "COMMANDS",
    "PLAN",
    "META",
    "build_corpus",
    "normalize_newlines",
    "main",
]

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "orig_responses.json")
_OUT = os.path.join(_HERE, "m6_people_nmv.json")

EXIT_OK, EXIT_DRIFT = 0, 1

#: 本票认领的 10 条命令（票面契约 A 的固定清单）。
#:
#: 它同时是「PLAN 的观测命令必须是本族命令」这道守卫的依据 —— 语料里混进
#: `getEdgeIdList` / `simulationStep` / `addVehicle` 之类的辅助或其它族的观测，
#: 会让报告里出现与 `meta.commands` 自述不符的行（`validate_golden` 也会拒）。
COMMANDS: tuple[str, ...] = (
    "addPeopleXY",
    "moveSinglePeople",
    "removePeople",
    "getPeopleIdList",
    "getSinglePeopleInfo",
    "getNonMotorIdList",
    "getSingleNonMotorInfo",
    "addNonMotorXY",
    "moveSingleNonMotor",
    "removeNonMotor",
)

# --------------------------------------------------------------------------- setup 常量
#: `setup` 里每一步只写 `probe_id`：命令名与入参**都从实测记录取**（不手抄）。
#: 下表的注释写明该序列在原版探针里的位置，便于事后核对「重放的不是我编的序列」。
_SETUP_PERSON1_E = [
    {"probe_id": "E_SETUP_add_people_1"},
    {"probe_id": "E_SETUP_step"},
]
_SETUP_PERSON1_D = [
    {"probe_id": "D_SETUP_add_people_1"},
    {"probe_id": "D_SETUP_step"},
]
_SETUP_PERSON2_C = [
    {"probe_id": "P8_add_people_2_big_coords"},
    {"probe_id": "P8b_simulation_step"},
]
#: Phase B 的完整三元组：加人 → 空列表 → step → `[1]` → 移除 → step → `[]`
#: （`_CLN` 后缀的 aux 调用就是探针自己的清理步骤，原样重放）。
_SETUP_PERSON1_LANDED_B = [
    {"probe_id": "P4_add_people_1"},
    {"probe_id": "P6_simulation_step"},
]
#: D 相位的四属性回读前置：加人 → step → 移到 (30.5, 40.5) / angle 270 → step。
_SETUP_PERSON1_MOVED_D = [
    {"probe_id": "D_SETUP_add_people_1"},
    {"probe_id": "D_SETUP_step"},
    {"probe_id": "P10_move_people_1_angle270"},
    {"probe_id": "P10b_simulation_step"},
]


def _plan_case(
    pid: str,
    cid: str,
    mode: str,
    kind: str,
    covers: list[str],
    *,
    setup: list[dict[str, str]] | None = None,
    expected_diff: str = "",
    expect_prefix: str = "",
    note: str = "",
    params_variant: dict[str, Any] | None = None,
    allow_aux: bool = False,
) -> dict[str, Any]:
    """一条派生计划的**结构性**声明（**不含任何响应字面量** —— `expected` 由实测填）。

    `params_variant`：观测入参的**机械变体**（仅 D3 类需要，见 `_params_for`）：
    用实测入参做「删键 / 换键值」得到另一形态的输入，而不是手写入参字面量。

    `allow_aux`：`aux` 条目默认**不许**单独立 case（它们只作 `setup` 重放）；唯一的例外
    必须在 `note` 里说明理由并由本旗标显式声明（当前只有 `B_CLN_list` 一处，见 PLAN）。
    """
    entry: dict[str, Any] = {
        "id": cid,
        "probe_id": pid,
        "mode": mode,
        "kind": kind,
        "covers": covers,
    }
    if allow_aux:
        entry["allow_aux"] = True
    if setup:
        entry["setup"] = setup
    if expected_diff:
        entry["expected_diff"] = expected_diff
    if expect_prefix:
        entry["expect_prefix"] = expect_prefix
    if note:
        entry["note"] = note
    if params_variant:
        entry["params_variant"] = params_variant
    return entry


#: 派生计划：**哪些实测 case 进语料 + 各自的口径**。
#:
#: 每条都按 `orig_responses.json` 的**实际 id** 引用（raw 的 id 是描述性命名
#: `P4_add_people_1` / `P8d_read_big_coords` …，不是裸 `P4`；票面 §高不确定实现点 1b）。
PLAN: list[dict[str, Any]] = [
    # ================================================================ 行人读侧形态
    _plan_case("P2_people_list_empty", "people_list_empty", "exact", "success",
               ["people_list_empty"],
               note="空表形态：Java `ArrayList.toString()` = `[]`（不是 `null`/`{}`）"),
    _plan_case("P5_list_before_step", "people_list_after_add_before_step", "exact", "success",
               ["add_not_visible_until_step"], setup=[{"probe_id": "P4_add_people_1"}],
               note="**pending 边界**：`addPeopleXY` 成功后立即读列表仍为空（共识 §0 第 4 条）"),
    _plan_case("P7_list_after_step", "people_list_after_step", "exact", "success",
               ["people_list_after_step"], setup=_SETUP_PERSON1_LANDED_B,
               note="一步之后才可见；顺序是契约（`Simulation.pedestrians2` 是 ArrayList）"),
    _plan_case("P7_list_after_step", "people_list_no_duplicate_ids", "exact", "success",
               ["people_list_duplicate_ids"],
               setup=_SETUP_PERSON1_LANDED_B + [{"probe_id": "P12_add_duplicate_id"}],
               note="重复添加被拒（P12 实测拒绝串由 setup 重放）⇒ 列表仍只有一个 id。"
                    "**票面原意的 `[1, 1]`（同一 pending 窗口内同 id 加两次）无 raw 样本**："
                    "实测 12 条 `getPeopleIdList` 全是 `[]` / `[1]`，已在 meta.coverage_note 登记"),
    _plan_case("P7_list_after_step", "people_list_before_remove_step", "exact", "success",
               ["remove_not_effective_until_step"],
               setup=_SETUP_PERSON1_LANDED_B + [{"probe_id": "B_CLN_remove_1"}],
               note="**移除侧的 pending 边界**：移除成功后、step 之前列表仍含该 id。"
                    "expected 取 P7 实测值（此时表状态相同：id 在表、移除还在 pending）；"
                    "若本实现立即移除 ⇒ 列表变空 ⇒ 判不一致（这条有真判别力）"),
    _plan_case("B_CLN_list", "people_list_after_remove_step", "exact", "success",
               ["remove_effective_after_step"],
               setup=_SETUP_PERSON1_LANDED_B + [{"probe_id": "B_CLN_remove_1"},
                                                {"probe_id": "B_CLN_step"}],
               allow_aux=True,
               note="Phase B 清理三元组的第三帧（原样重放）：移除 + step 之后列表为空。"
                    "**唯一的 aux 例外**：探针把 Phase B 的 `_CLN_*` 标成辅助调用（它们是"
                    "探针自己的清理步骤），但该帧的 raw 是**唯一**实测的「remove + step 后"
                    "列表为空」样本，且形态与其它列表帧相同 ⇒ 显式放行，不作为通用做法"),

    # ================================================================ 行人成功串
    _plan_case("P4_add_people_1", "add_people_success", "exact", "success",
               ["add_people_success"]),
    _plan_case("P8_add_people_2_big_coords", "add_people_big_coords_success", "exact", "success",
               ["add_people_big_coords"],
               note="`x=1000000.05` / `y=1e9` 也照常成功：`addPeopleXY` 不做任何范围/投影校验"
                    "（共识 §1.3 第三行）"),
    _plan_case("P10_move_people_1_angle270", "move_people_success", "exact", "success",
               ["move_people_success"], setup=_SETUP_PERSON1_D),
    _plan_case("P9_remove_people_2", "remove_people_success", "exact", "success",
               ["remove_people_success"], setup=_SETUP_PERSON2_C),

    # ================================================================ 行人四属性（读侧判别点）
    _plan_case("P8d_read_big_coords", "info_big_coords", "json_semantic", "success",
               ["info_f32_narrowed_x", "info_round_double_y"], setup=_SETUP_PERSON2_C,
               note="两个判别点合在一例（M5 教训 1：语料必须落在有分歧带）："
                    "① `x=1000000.05` 经 f32 窄化 ⇒ `1000000.0625`（不窄化会给 `1000000.05`）；"
                    "② `y` 回读文本是 Java `Double.toString` 的 `1.0E9`、本实现是 `1000000000.0` "
                    "⇒ 数值语义相等，故用 json_semantic（**不仿 Java 序列化**）"),
    _plan_case("P11_read_four_attrs", "info_four_attributes", "json_semantic", "success",
               ["info_four_attributes", "info_angle_wrapped"],
               setup=_SETUP_PERSON1_MOVED_D,
               note="四属性齐备 + 角度环绕判别点：入参 `angle=270` ⇒ 回读 `-90.0`"
                    "（`atan2` 值域 `(-180,180]`，给 `270.0` 就是没复刻）。键序不作判据"),
    _plan_case("P3_single_info_unknown_id", "info_unknown_id", "exact", "negative",
               ["info_unknown_id"],
               note="**段 1**：id 不在表内 ⇒ `行人{id}不在路网中`（**无空格**，与写侧三条的"
                    "`行人 {id} …` 空格不对称）"),
    _plan_case("P18_unknown_id_and_bad_attrs", "info_unknown_id_before_attributes", "exact",
               "negative", ["info_id_before_attributes_shape"],
               note="**段 1 先于段 2**：id 错 + attributes 形态错同时存在时报 id 错"),
    _plan_case("P15_attrs_is_string", "info_attributes_not_list", "exact", "negative",
               ["info_attributes_not_list"], setup=_SETUP_PERSON1_E, note="**段 2**"),
    _plan_case("P16_attrs_has_nonstring", "info_attributes_non_string", "exact", "negative",
               ["info_attributes_non_string"], setup=_SETUP_PERSON1_E,
               note="**段 3**：全量预检（先于任何属性求值）"),
    _plan_case("P17_attrs_unknown_name", "info_unknown_attribute", "exact", "negative",
               ["info_unknown_attribute"], setup=_SETUP_PERSON1_E,
               note="**段 4**：冒号后**恰好一个空格** —— `未知行人参数请求: nope`"),

    # ================================================================ 行人族内错误
    _plan_case("P12_add_duplicate_id", "add_duplicate_people", "exact", "negative",
               ["add_duplicate_people"], setup=_SETUP_PERSON1_E,
               note="id 两侧各一个空格（与读侧 `行人{id}不在路网中` 相反）"),
    _plan_case("P13_move_unknown_id", "move_missing_people", "exact", "negative",
               ["move_missing_people"], setup=_SETUP_PERSON1_E),
    _plan_case("P14_remove_unknown_id", "remove_missing_people", "exact", "negative",
               ["remove_missing_people"], setup=_SETUP_PERSON1_E),

    # ================================================================ 行人外层解析失败 ⇒ D3（6 条实测）
    # 原版对缺键/坏值 **NPE/NFE 直接关连接、无串可抄**（实测 6/6：P19–P24 全 CLOSED）⇒
    # 本实现按裁决 D3 回 `请求失败：<原因>`。`expect_prefix` 保证白名单只放行
    # 「确实以该前缀开头」的差异，吞不掉普通差异。
    _plan_case("P19_add_missing_peopleId", "add_missing_people_id_d3", "exact", "negative",
               ["people_id_not_string"], expected_diff="D3", expect_prefix="请求失败：",
               note="实测形态是「**缺** peopleId」（原版 NPE）；非字符串形态（`peopleId: 1`）"
                    "原版不关连接而是毒化（裁决 Q3-A）⇒ 不入语料，两者共用本 D3 分支"),
    _plan_case("P20_add_missing_peopleTypeId", "add_missing_people_type_id_d3", "exact",
               "negative", ["people_type_id_missing"], expected_diff="D3",
               expect_prefix="请求失败："),
    _plan_case("P21_add_missing_x", "add_missing_x_d3", "exact", "negative",
               ["people_coord_missing"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P22_add_missing_angle", "add_missing_angle_d3", "exact", "negative",
               ["people_coord_missing"], expected_diff="D3", expect_prefix="请求失败：",
               note="`z`/`angle` 必须给但给了没用（共识 §0 第 7 条）：缺任一个原版都关连接"),
    _plan_case("P23_add_x_not_number", "add_x_not_number_d3", "exact", "negative",
               ["people_coord_not_number"], expected_diff="D3", expect_prefix="请求失败：",
               note="`x:\"abc\"` ⇒ `Float.parseFloat` 抛 NFE ⇒ 关连接（与缺键同一判据）"),
    _plan_case("P24_add_peopleTypeId_not_number", "add_people_type_id_not_number_d3", "exact",
               "negative", ["people_type_id_not_number"], expected_diff="D3",
               expect_prefix="请求失败："),

    # ================================================================ 非机动车：5 条全 D3（恒未绑定）
    # 原版在本架构下 runtime 恒未绑定（共识 §0 第 8 条）⇒ `IllegalStateException` 逃出
    # `handleClientRequest`（无 try/catch）⇒ `ClientHandler` 只捕 `IOException` ⇒ 关连接。
    # **5 条命令的可观测面完全一致（零响应）**，故 expected 一律 None + D3 前缀。
    _plan_case("P26_get_nonmotor_id_list", "nmv_id_list_unbound", "exact", "negative",
               ["nmv_id_list_unbound"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P27_get_single_nonmotor_info", "nmv_single_unbound", "exact", "negative",
               ["nmv_single_unbound"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P28_add_nonmotor_xy", "nmv_add_unbound", "exact", "negative",
               ["nmv_add_unbound"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P29_move_single_nonmotor", "nmv_move_unbound", "exact", "negative",
               ["nmv_move_unbound"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P30_remove_nonmotor", "nmv_remove_unbound", "exact", "negative",
               ["nmv_remove_unbound"], expected_diff="D3", expect_prefix="请求失败："),

    # ================================================================ NMV 参数错：与「未绑定」不可区分
    # 共识 §10 否证 13：原版对 NMV 的**每一种**失败都关连接 ⇒ 协议面**不可区分**是哪个参数错。
    # 故这三条只钉「参数错也走同一条 D3 前缀」，不钉校验顺序（顺序由源码 + 单测承载）。
    _plan_case("P31_nonmotor_missing_id", "nmv_missing_id", "exact", "negative",
               ["nmv_missing_id"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P32_nonmotor_missing_x", "nmv_missing_x", "exact", "negative",
               ["nmv_missing_x"], expected_diff="D3", expect_prefix="请求失败："),
    _plan_case("P33_nonmotor_attrs_is_string", "nmv_attributes_not_list", "exact", "negative",
               ["nmv_attributes_not_list"], expected_diff="D3", expect_prefix="请求失败："),
    # 以下两条的**入参**由实测入参机械变形得到（删 `attributes` / 换成 P16 实测的非字符串
    # 元素表），不是手写的字面量；原版对这两形态同样关连接（`IllegalStateException` 先抛，
    # 与 attributes 形态无关）⇒ 仍是 D3，expected 仍为 None。
    _plan_case("P27_get_single_nonmotor_info", "nmv_missing_attributes", "exact", "negative",
               ["nmv_missing_attributes"], expected_diff="D3", expect_prefix="请求失败：",
               params_variant={"drop": ["attributes"]},
               note="入参 = P27 实测入参删 `attributes`；原版不可区分（§10 否证 13）"),
    _plan_case("P27_get_single_nonmotor_info", "nmv_attributes_non_string", "exact", "negative",
               ["nmv_attributes_non_string"], expected_diff="D3", expect_prefix="请求失败：",
               params_variant={"attributes_from": "P16_attrs_has_nonstring"},
               note="入参 = P27 实测入参 + P16 实测的非字符串元素表；原版不可区分（§10 否证 13）"),
]

#: 语料 `meta` 自述块（`m2_parity_diff.py` 的语料驱动入口全部认这些键）。
META: dict[str, Any] = {
    "title": "T-601d1 黄金响应对拍：M6 行人族 5 条 + 非机动车族 5 条（真 socket）",
    "feature": "M6 行人族 5 条 + 非机动车族 5 条命令的黄金响应语料",
    "ticket": "T-601d1",
    "source_of_truth": (
        "tools/golden/m6_people_nmv/orig_responses.json（tools/m6_probe.py 在线采集原版 jar "
        "的全部 raw：262 条 case，含 111 条 aux 与 1 条 invalid；`gen` 段记录 net 身份哈希）"
    ),
    "generated_from": (
        "tools/golden/m6_people_nmv/derive_corpus.py（按 PLAN 表机械搬运实测 raw；"
        "脚本内不含任何响应字面量 ⇒ 改原版响应必须重跑 --write，语料才会变）"
    ),
    # `net` / `step` / `reset` 由 build_corpus 从实测产物现取（见 _meta_from_probe）。
    "net": "",
    "net_note": (
        "**外部资产，不复制入库**（沿用 M4/M5 既有做法）：该路网属训练程序（base64 包装的 XML，"
        "原版 `start` 只吃 base64 形态），`meta.net` 逐字沿用实测产物 `net` 字段。"
        "重建语料时须保证该路径存在（解码后 SHA256 见 orig_responses.json 的 env.net_identity）。"
    ),
    "step": 0.1,
    "port": 7039,
    "log": "runs/m6_parity_diff.log",
    "commands": list(COMMANDS),
    "required_covers": [
        # --- 行人读侧形态 / pending 边界
        "people_list_empty",
        "people_list_after_step",
        "people_list_duplicate_ids",
        "add_not_visible_until_step",
        "remove_not_effective_until_step",
        "remove_effective_after_step",
        # --- 行人成功串
        "add_people_success",
        "add_people_big_coords",
        "move_people_success",
        "remove_people_success",
        # --- 行人族内错误
        "add_duplicate_people",
        "move_missing_people",
        "remove_missing_people",
        # --- 行人 5 段顺序与四属性
        "info_unknown_id",
        "info_id_before_attributes_shape",
        "info_attributes_not_list",
        "info_attributes_non_string",
        "info_unknown_attribute",
        "info_four_attributes",
        "info_angle_wrapped",
        "info_f32_narrowed_x",
        "info_round_double_y",
        # --- 行人 D3
        "people_id_not_string",
        "people_type_id_missing",
        "people_type_id_not_number",
        "people_coord_missing",
        "people_coord_not_number",
        # --- NMV 可达 + 参数错
        "nmv_id_list_unbound",
        "nmv_single_unbound",
        "nmv_add_unbound",
        "nmv_move_unbound",
        "nmv_remove_unbound",
        "nmv_missing_id",
        "nmv_missing_x",
        "nmv_attributes_not_list",
        "nmv_missing_attributes",
        "nmv_attributes_non_string",
    ],
    #: 负例下限 = 本语料**实际**负例条数（`build_corpus` 会复核）—— 与 M5 同口径：
    #: 取实际值而不是「凑够票面下限」，这样少一条 case 就会红。
    "min_negatives": 24,
    #: **必须 `False`**：`validate_golden` 的该判据要求 `meta.commands` 里**每条**命令
    #: 都有 ≥1 个 `kind:"success"` case，而非机动车 5 条在原版此架构下**恒关连接、
    #: 不存在成功响应**（伪造成 `[]` 或成功串会同时违反「零响应字面量」与裁决 Q1-A）。
    #: 行人 5 条的成功项改由 `required_covers` 的 5 个 success tag + 验收 AC3 的逐命令
    #: 断言承担。**不得**为此修改 `validate_golden`（会降低第三方判据强度）。
    "require_success_per_command": False,
    "coverage_note": (
        "① **NMV 5 条无成功项**：原版 runtime 只在 GUI 写入 `RootLayout.allNMVInputs` 后才绑定，"
        "纯 socket 会话恒未绑定 ⇒ `IllegalStateException` ⇒ 关连接、无串可抄（共识 §2.4 / §12 Q1-A）"
        "⇒ 语料用 D3 形态，`require_success_per_command` 必须 False（否则 validate_golden 会拒）。"
        "② **`y=1e9` 的文本差异**：原版 `Double.toString` 给 `1.0E9`、本实现给 `1000000000.0` "
        "⇒ 数值语义相等，故 `getSinglePeopleInfo` 一律 `json_semantic`，**不仿 Java 序列化**。"
        "③ **`P35_speed_4` 排除**：该条 `invalid:\"scene-reset\"`（原版换道 NPE 把整场景重置，"
        "`getEdgeIdList` 回 `[]`）⇒ 该段断言作废，不进语料（AC3 明令）。"
        "④ **Phase H（P34/P35/P36 速度序列）排除**：依赖原版车辆动力学（TD-16 让行顾问），"
        "本实现按裁决 Q2-A 不复刻让行 ⇒ 必然不同，属已登记已知差异（PROJECT_REFERENCE §4）。"
        "⑤ **Phase I（P37 `peopleId:\"abc\"`）排除**：原版返回成功串后**永久毒化**该 jar 会话的"
        "行人子系统（`simulationStep` 恒报 `For input string`），本实现按裁决 Q3-A 早失败"
        "（`请求失败：peopleId不是整数`）—— 原版在此**有串**，不落在 D3「关连接、无串可抄」的"
        "理由内，不许靠白名单放行，也不许伪造 expected ⇒ 只由单测承载。"
        "⑥ **票面 `people_list_duplicate_ids` 的证伪**：票面原意是「同一 pending 窗口内同 id 加"
        "两次 ⇒ `[1, 1]`」，但实测 12 条 `getPeopleIdList` 的 raw 全为 `[]` / `[1]`，**无 `[1, 1]` "
        "样本** ⇒ 该形态无法机械派生。替代覆盖 = `people_list_no_duplicate_ids`：setup 重放 P12 "
        "（实测 `添加行人失败：行人 1 已存在，无法重复生成`）后列表仍只有一个 id（expected 取 P7 "
        "实测 `[1]`；表状态相同）—— 它仍能抓住「重复添加被误放行」。"
        "⑦ **`remove_not_effective_until_step` 的半帧**：实测快照里没有「remove 成功后、step "
        "之前」的列表帧（探针在 remove 后直接 step）⇒ 该 case 的 expected 取 P7 实测 `[1]`"
        "（此时表状态相同：id 在表、移除还在 pending），因此它**能**抓住「移除立即生效」这一误实现；"
        "反方向（`remove_effective_after_step`）由 Phase B 清理三元组的实测帧 `[]` 覆盖。"
        "⑧ **`nmv_missing_attributes` / `nmv_attributes_non_string` 的入参是实测入参的机械变形**"
        "（删 `attributes` / 换 P16 实测的非字符串元素表）：原版对 NMV 的每种失败都关连接、"
        "协议面不可区分是哪个参数错（共识 §10 否证 13）⇒ 两条与其余 NMV 参数错 case 一样只钉"
        "「`请求失败：` 前缀 + 连接不断」，不钉校验顺序。"
    ),
    "reset": [],
}

#: 复位序列取哪一条实测 `start`：必须是**成功**那一次（原版新进程第一次 `start` 必失败，
#: 见 `AGENTS.md` §6 的 jar 起停规程；`0_boot_start_1` 的 raw 是失败串，拿来当复位值会恒红）。
_RESET_START_PROBE = "0_boot_start_2"


def normalize_newlines(text: str) -> str:
    """把文本的换行统一成 LF（TD-74 的那一处实现：读入即归一化）。

    只折叠 `\\r\\n` / `\\r` → `\\n`，**保留原文本是否以换行结尾**这一信息：
    末尾少一个换行仍然算漂移（不放松 `--write` 的落盘形态）。
    """
    body = "\n".join(text.splitlines())
    if text.endswith(("\n", "\r")):
        body += "\n"
    return body


def _load_probe(path: str) -> tuple[dict[str, Any], dict[str, dict[str, Any]]]:
    """读探针采集产物，返回 `(整份文档, {probe_id: case})`（缺文件抛 `RuntimeError`）。"""
    try:
        with open(path, encoding="utf-8") as fh:
            doc = json.load(fh)
    except OSError as exc:
        raise RuntimeError(
            f"读不到探针产物 {path}：{exc}（先跑 python tools/m6_probe.py）") from exc
    cases = doc.get("cases")
    if not isinstance(cases, list) or not cases:
        raise RuntimeError(f"探针产物结构异常（缺 cases 数组或为空）：{path}")
    return doc, {str(c.get("id", "")): c for c in cases}


def _lookup(pid: str, probe: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """取一条实测记录（缺 id 抛 `RuntimeError`）。"""
    if pid not in probe:
        raise RuntimeError(f"探针产物里没有 case {pid}（检查 PLAN 与采集是否同批）")
    return probe[pid]


def _params_for(entry: dict[str, Any], rec: dict[str, Any],
                probe: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """观测入参：默认原样取实测 `params`；D3 类可按 `params_variant` 做机械变形。

    变形只有两种，且都**以实测入参为基底**（不出现手写入参字面量）：
    * `{"drop": [键…]}` —— 删键（构造「缺必填键」形态）；
    * `{"attributes_from": <probe_id>}` —— 把 `attributes` 换成另一条实测 case 的值。
    """
    params = dict(rec.get("params") or {})
    variant = entry.get("params_variant") or {}
    for key in variant.get("drop") or []:
        if key not in params:
            raise RuntimeError(
                f"{entry['probe_id']} 的实测入参里没有 {key!r}，删不了（PLAN 写错了）")
        params.pop(key, None)
    src = variant.get("attributes_from")
    if src:
        if "attributes" not in params:
            raise RuntimeError(f"{entry['probe_id']} 的实测入参里没有 attributes，换不了")
        donor = _lookup(str(src), probe).get("params") or {}
        if "attributes" not in donor:
            raise RuntimeError(f"{src} 的实测入参里没有 attributes（PLAN 写错了）")
        params["attributes"] = donor["attributes"]
    return params


def _expected_for(entry: dict[str, Any], rec: dict[str, Any]) -> Any:
    """取该 case 的期望值：白名单类（`D3`）为 `None`，其余**原样**取实测 `raw`。

    `json_semantic` 把 `raw` **解析成 JSON 树**再放进语料（`m2_parity_diff.py` 的该比较器
    接受已解析的 dict/list）；`exact` 保持原文字符串（**逐字**判据）。
    """
    pid = entry["probe_id"]
    if entry.get("expected_diff"):
        # 原版对这些输入关连接 ⇒ 无串可抄；一旦采集到串，说明假设变了，必须人工复核。
        if rec.get("conn") != "CLOSED" or rec.get("raw") is not None:
            raise RuntimeError(
                f"{pid} 标了 {entry['expected_diff']} 但实测未关连接"
                f"（conn={rec.get('conn')!r}, raw={rec.get('raw')!r}）—— 白名单前提不成立"
            )
        return None
    raw = rec.get("raw")
    if not isinstance(raw, str) or not raw:
        raise RuntimeError(f"{pid} 实测无响应但未标白名单（conn={rec.get('conn')!r}）")
    if entry["mode"] == "exact":
        return raw
    try:
        return json.loads(raw)
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"{pid} 标了 {entry['mode']} 但实测 raw 不是合法 JSON：{exc}") from exc


def _setup_for(entry: dict[str, Any], probe: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    """把 `PLAN` 里的 `setup` 声明（按 `probe_id`）解析成真实命令 + 入参（入参也来自实测）。"""
    out: list[dict[str, Any]] = []
    for step in entry.get("setup") or []:
        rec = _lookup(step["probe_id"], probe)
        if rec.get("conn") == "CLOSED":
            raise RuntimeError(
                f"setup 引用了关连接的 case {step['probe_id']}：原版在该步之后状态不可用")
        out.append({"cmd": rec["function"], "params": rec.get("params") or {}})
    return out


def _meta_from_probe(doc: dict[str, Any], probe: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """`META` 里来自实测产物的三处：`net`（路网路径）、`step`、`reset`（成功那一次 `start`）。

    都不手抄：`net`/`step` 是采集时的会话参数，`reset` 是实测 `start` 的**入参与响应**
    （`m2_parity_diff.py::reset_state` 会逐字比响应，所以复位串也必须是实测值）。
    """
    meta = dict(META)
    net = doc.get("net")
    if not isinstance(net, str) or not net:
        raise RuntimeError("探针产物缺 net 字段（无法确定路网）")
    meta["net"] = net
    step = doc.get("step")
    if isinstance(step, (int, float)) and not isinstance(step, bool):
        meta["step"] = float(step)
    started = _lookup(_RESET_START_PROBE, probe)
    if started.get("conn") != "alive" or not started.get("raw"):
        raise RuntimeError(
            f"复位用的 {_RESET_START_PROBE} 不是成功样本"
            f"（conn={started.get('conn')!r}, raw={started.get('raw')!r}）")
    meta["reset"] = [{
        "cmd": started["function"],
        "params": started.get("params") or {},
        "expected": started["raw"],
    }]
    meta["reset_note"] = (
        f"每个 case 前重放 `{started['function']}`（入参与响应均取实测 {_RESET_START_PROBE}）："
        "本实现 `start` = `reset()`（清行人表 + 三个 pending 队列，裁决 Q4-A），"
        "故每个 case 都从「零行人」的同一状态起跑。"
    )
    return meta


def build_corpus(probe_path: str = _SRC) -> dict[str, Any]:
    """按 `PLAN` + 实测产物造出整份语料（返回 dict，不落盘）。"""
    doc, probe = _load_probe(probe_path)
    cases: list[dict[str, Any]] = []
    for entry in PLAN:
        pid = entry["probe_id"]
        rec = _lookup(pid, probe)
        # 纪律守卫（票面 §高不确定实现点 1b）：观测 case 不许引用 aux / invalid 条目，
        # 且必须是本族 10 条命令之一 —— 否则语料会混进「辅助调用」或其它族的观测。
        if rec.get("aux") and not entry.get("allow_aux"):
            raise RuntimeError(f"{pid} 是 aux 辅助调用，不许单独立 case（只能作 setup）")
        if rec.get("invalid"):
            raise RuntimeError(f"{pid} 带 invalid={rec['invalid']!r}，不许进语料")
        if pid.startswith("P35_speed"):
            raise RuntimeError(f"{pid} 是 Phase H 的速度序列（依赖原版动力学），不许进语料")
        cmd = str(rec.get("function") or "")
        if cmd not in COMMANDS:
            raise RuntimeError(f"{pid} 的命令 {cmd!r} 不在本票 10 条命令内")
        if rec.get("conn") == "CLOSED" and not entry.get("expected_diff"):
            raise RuntimeError(
                f"{pid} 实测关连接但 PLAN 未标白名单 —— 无串可抄的 case 必须走 D3")
        case: dict[str, Any] = {
            "id": entry["id"],
            "cmd": cmd,
            "params": _params_for(entry, rec, probe),
            "mode": entry["mode"],
            "kind": entry["kind"],
            "expected": _expected_for(entry, rec),
            "covers": list(entry["covers"]),
        }
        setup = _setup_for(entry, probe)
        if setup:
            case["setup"] = setup
        for key in ("expected_diff", "expect_prefix", "note"):
            if entry.get(key):
                case[key] = entry[key]
        cases.append(case)

    ids = [case["id"] for case in cases]
    if len(ids) != len(set(ids)):
        dupes = sorted({cid for cid in ids if ids.count(cid) > 1})
        raise RuntimeError(f"case id 重复：{dupes}（id 必须唯一）")

    meta = _meta_from_probe(doc, probe)
    negatives = sum(1 for case in cases if case["kind"] == "negative")
    if negatives != meta["min_negatives"]:
        raise RuntimeError(
            f"负例实际 {negatives} 条 != meta.min_negatives={meta['min_negatives']} —— "
            "改 PLAN 时同步改下限（下限取实际值，少一条就红）")
    covered = {tag for case in cases for tag in case["covers"]}
    missing = [tag for tag in meta["required_covers"] if tag not in covered]
    if missing:
        raise RuntimeError(f"required_covers 里的 {missing} 没有任何 case 覆盖")
    extra = sorted(covered - set(meta["required_covers"]))
    if extra:
        raise RuntimeError(f"case 的 covers 里有未登记的标签：{extra}")
    return {"meta": meta, "cases": cases}


def _render(corpus: dict[str, Any]) -> str:
    """序列化成入库文本（`indent=2` + 尾随换行，便于 git diff 逐行读）。"""
    return json.dumps(corpus, ensure_ascii=False, indent=2) + "\n"


def main(argv: list[str] | None = None) -> int:
    """CLI 入口。`--check` 漂移返回 1；`--write` 写回；`--print` 打到 stdout。"""
    ap = argparse.ArgumentParser(
        description="从原版实测响应机械派生 m6 对拍语料（脚本内无响应字面量）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true", help="校验语料与实测一致（不一致 exit 1）")
    g.add_argument("--write", action="store_true", help="重新生成语料")
    g.add_argument("--print", dest="do_print", action="store_true", help="打印将生成的语料到 stdout")
    ap.add_argument("--src", default=_SRC, help="探针采集产物路径")
    ap.add_argument("--out", default=_OUT, help="语料输出路径")
    args = ap.parse_args(argv)

    try:
        corpus = build_corpus(args.src)
    except RuntimeError as exc:
        print(f"派生失败：{exc}", file=sys.stderr)
        return EXIT_DRIFT
    text = _render(corpus)

    if args.do_print:
        sys.stdout.write(text)
        return EXIT_OK

    if args.write:
        with open(args.out, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        print(f"已写入 {args.out}（{len(corpus['cases'])} cases）")
        return EXIT_OK

    # --check：归一化换行后逐字比（任何手工改动都会被这里抓到；TD-74 的同一处修法）
    try:
        with open(args.out, encoding="utf-8", newline="") as fh:
            current = fh.read()
    except OSError as exc:
        print(f"读不到语料 {args.out}：{exc}（先跑 --write）", file=sys.stderr)
        return EXIT_DRIFT
    current_n, text_n = normalize_newlines(current), normalize_newlines(text)
    if current_n != text_n:
        # 给出第一条差异位置，便于定位（不打印全文，避免刷屏）
        for i, (a, b) in enumerate(zip(current_n, text_n)):
            if a != b:
                print(
                    f"语料与实测不一致：第 {i} 字节起不同（换行已归一化）\n"
                    f"  语料：…{current_n[max(0, i-40):i+40]!r}…\n"
                    f"  实测：…{text_n[max(0, i-40):i+40]!r}…",
                    file=sys.stderr,
                )
                break
        else:
            print(
                f"语料与实测长度不同：语料 {len(current_n)} 字节 / 实测 {len(text_n)} 字节",
                file=sys.stderr,
            )
        print("跑 --write 重算", file=sys.stderr)
        return EXIT_DRIFT
    print(f"语料与实测一致（{len(corpus['cases'])} cases）")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
