# 逆向结论 ↔ 实现对应表（CODE_WIKI §4 分卷）

> 自 `CODE_WIKI.md` 分卷（2026-12-15；为满足文档单体 ≤100 KB 阈值）。

---

## 4. 逆向结论 ↔ 实现对应表

| 语义 | 实现 | 依据 |
|---|---|---|
| 物理步 `timeLength`，整秒才发车 | `Simulator::step` | `docs/03` §1 |
| 逐秒泊松分桶 + 入口顺延 | `DemandSource` / `activate_vehicles` | `docs/03` §2、动态验证报告 §3 |
| Krauss（`maximumSafeStopSpeed` + brakeGap + emergency 修正） | `maximum_safe_follow_speed` | `docs/03` §3.2、`KraussModelImpl` |
| LC2013（意愿累积器/阈值 0.5·0.75/安全间距 10 m/实线禁换/加速车道强制换出/5 次多项式横向轨迹） | `lane_change_decisions` / `advance_lane_changes` | `docs/03` §4、`LC2013ModelImpl` |
| 节点 zipper 合流（到达顺序 + 额外 5 m） | `zipper_constraints` | `docs/03` §3.4、`VehicleFollower.zipperMergeVehicles` |
| VSL 共享车型上限 + 进区 apply/出区 clear | `update_vsl_switch` | 见 `wiki/vsl.md` §5 |
| 车型/路径/需求解析 | `network.rs` | `docs/04` |

> **外部逆向事实源**：本文与项目其它文档里的 `<RS>` 是逆向事实源的逻辑根目录——
> 本开发机上即 `F:\rs`（含 `docs/`、`decompiled/`、`evidence/`、`inventory/` 等），
> **不在本仓库内、也不随仓库 / 交付包分发**。锚点（jar SHA256、CFR 版本、清单）见 `PROJECT_REFERENCE.md` §7。
> `docs/` 指 `<RS>\docs`；原版类名均在 `<RS>\decompiled`（CFR）下，本文引用行号以该份为准。

### 原版关键类与行号速查

| 类 | 路径（相对 `<RS>\decompiled`） | 本文件引用处 |
|---|---|---|
| `LC2013ModelImpl`（**实际生效的那份**） | `com/nj/simapp/simulation/car/lcmodels/Impl/` | §3.6 换道概率、§4 LC2013、`LS_LC_*` |
| `LC2013ModelImpl`（重复副本，无调用点） | `com/nj/simapp/simulation/car/cfmodels/Impl/` | 仅用于确认 `adjustSpeed` 死代码 |
| `CalculateSpeed` | `com/nj/simapp/simulation/car/cfmodels/Impl/` | §5 VSL、跟驰/自由流分支 |
| `VehicleDto` / `LaneDto` / `DriverType` | `com/nj/simapp/simulation/car/dto/`、`entity/` | 驾驶员常量、车道左右编号 |
| `VehicleManagement` | `com/nj/simapp/simulation/car/execute/` | 入口投放车道选择 |
| `LaneChange` | `com/nj/simapp/simulation/car/execute/` | `mainLaneChange` 调用链 |
| `VehicleFollower` | 搜索 `zipperMergeVehicles` | zipper 合流判据 |

**重要**：`lcmodels/Impl` 才是 `LaneChange.mainLaneChange()` 实际调用的那份；
`cfmodels/Impl` 是重复副本。两份里 `adjustSpeed` 都**零调用点**（见 PROJECT_REFERENCE「已知差异」）。
