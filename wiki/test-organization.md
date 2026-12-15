# M1 新增测试的组织与 fixture 手册（CODE_WIKI §9 分卷）

> 自 `CODE_WIKI.md` 分卷（2026-12-15；为满足文档单体 ≤100 KB 阈值）。

---

### M1 新增测试的组织与 fixture 手册（改这些测试前必读）

M1 把 29 → **121** 个测试（净增 **92**：八票内 +83、波末审核 +3、T-110 回派 +2、期末修复 +4）分三类：
`src/geom.rs`（纯几何/格式化，表驱动 + 退化输入）、`src/vehicle_api.rs`（23 条命令的响应串 + 状态回读，
走 `dispatch` 这一个 seam）、`src/sim.rs`（新字段生命周期：受控一步、冻结、`route_map`/`route_edge`、
`reset()` 完整性、统计累加）。

**fixture（复用，不要另造）**

| 文件 | fixture | 用途 |
|---|---|---|
| `src/vehicle_api.rs`（测试模块） | `straight_net(edge, len, lanes)` | 一条沿 +x 的直线路 + 一条投放需求源（`volume` 可控） |
| | `road_only(edge, len, lanes)` | 只要路段、无需求源（手工摆车场景） |
| | `put_vehicle(sim, id, edge, lane, pos)` | 放一辆**取值完全可控**的车（7.0 / 50.0 / 6.5 / 12.5 那组魔数就是它的固定取值，便于逐字节断言） |
| | `attrs(sim, &v, &keys)` / `all_keys()` | 取属性 map / 22 键全表 |
| | `hot_sim(with_leader)` | 「有强制换道背景、计数非零」的热状态（测受控/冻结要它才看得见差异） |
| | `merge_sim()` | 合流队列场景（测 zipper 相关的受控跳过） |
| | `chain4_net()` / `gap_net()` / `bypass_net()` | 4 边链 / 带车距参数的直线路 / 带捷径（1→3）的路网（测路径规划与 `refresh_route` 灵敏度） |
| | `two_lane_road_net()` / `three_lane_road_net()` / `with_vehicle_types()` | 2 车道 / 3 车道 / 带多车型的路网 |
| `src/sim.rs`（测试模块） | `straight_road_t102(lanes 空)` | 只有路段、`lanes` 留空（测 `road.lane()` 缺失路径） |
| | `straight_net(edge, len, lanes, volume)` | 带需求源的合成路网 |
| | `lc_road(...)` | **`lanes` 必填**的换道场景路 |
| | `three_lane_net()` / `mandatory_net()` | 三车道 / 强制换道场景 |
| | `put_car(...)` / `run_until_vehicle(...)` | 摆车 / 推到出现第一辆车 |

**硬记四条（踩过的坑）**：
(a) `road.lanes` 不填 ⇒ `lane_change_decisions` 直接 `continue`，换道测试会**假绿**；
(b) 投放只在**整秒**发生 ⇒ 至少 10 步才有车；
(c) 一次换道约 **25 步**；
(d) `Vehicle.change` 没有 `PartialEq`，断言用 `.is_none()`。

**断言纪律**：响应串一律**逐字相等**（不用「包含」）；期望值来自规格/原版实测/手算，
**不复用实现表达式**（例：`acceleration` 的期望写死字面量 `166.7`，不写 `(speed-lastSpeed)/dt`）。
