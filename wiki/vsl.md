# VSL（可变限速）语义与实现（CODE_WIKI §5 分卷）

> 自 `CODE_WIKI.md` 分卷（2026-12-15；为满足文档单体 ≤100 KB 阈值）。

---

## 5. VSL（可变限速）语义与实现

这是本项目**最容易做错**的一处（源码 + 字节码 + 双端实测三重证据）：

1. **后端**：`config.properties` 里 `VSL.backend=liikeSim`（`drivingClock` 那行是注释），
   所以走 `LiikeSimVslSpeedLimitApplier` → `VehicleInterface.changeVehicleSpeedLimit`。
2. **写入对象是「按车型共享」的 `VehicleType.maxSpeed`**，不是逐车：
   `vehicleDto.getVehicleType().setMaxSpeed(limit/3.6)`。本路网只有 `家用小轿车`(id=3)，
   所以**一辆车 apply 会影响全路网同车型所有车**。
3. **只有自由流被限速**：`CalculateSpeed` 的自由流分支用
   `freeSpeed(veh, min(车道限速, maxSpeed), 车道限速)`；而跟驰分支的速度上限走
   `maxNextSpeed → getMaxSpeedCopy()`。**`maxSpeedCopy` 只在构造时从 XML `maxSpeed` 赋值一次，
   `setMaxSpeed` 不会改它**（字节码核实：`setMaxSpeedCopy` 全 jar 只在 `VehicleType` 内部出现）
   → 跟驰中的车可以跑到 33.33 m/s，不受限速约束。
4. **控制区**：`LiikeSimVslZoneProvider.isInControlZone` = 「加速车道所在路段整幅路面
   + 上游 100 m 延伸」的 Shape（`VehicleInterface.getMergeAreas` +
   `createUpstreamExtension(..., 100.0)`）。本路网 = 路段 3 全部 + 路段 2 末尾 100 m。
5. **进区 apply、出区 clear 的共享开关**：RSU 每 1 s 广播 `VSL_UPSTREAM:<kmh>:<start>:<end>`，
   而 `OBUAppLayer.checkAndClearExpiredVsl` 挂在 **10 Hz** 的 BSM 定时器上。
   apply 机会是 clear 的 1/10，所以这个共享值大部分时间是「已复原」状态。
   **提交与广播是两件事（批次 91 / TD-152）**：`setRsuSpeedLimit` 只写 `targetSpeedLimitKmh`
   （源码 `RSUAppLayer.java:104-112`），`lastBroadcastSpeedLimitKmh/lastBroadcastTimeSeconds`
   只在 1 s 周期的 `updateAndBroadcastVsl:122-131` 写 ⇒ 本实现 `set_rsu_speed_limit` 只记账目标，
   `update_vsl_switch` 在整秒相位置 `rsu_has_broadcast` 并推进时间。**`targetSpeedLimitKmh = 0`
   是合法目标**（`is_some` 判「已提交」，不是 `> 0`）。
6. **没有**密度反算控制器、**没有**限幅、**没有**变化率限制：`VSL.rhoTarget`、`speedGain`、
   `baseFreeKmh`、`minSpeedLimitKmh`、`maxSpeedLimitKmh`、`maxSpeedChangeKmhPerSecond`、
   `baseMinKmh`、`densityFilterTimeConstant` 这些键在**字节码里 0 个引用类**（死配置）。

**实测（`tools/vsl_probe.py`，40 km/h = 11.11 m/s，控制区内车辆样本）**：

| 指标 | 原版 A 段（无限速） | 原版 B 段（限速后） | Rust A 段 | Rust B 段 |
|---|---|---|---|---|
| 区内平均速度 (m/s) | 28.61 | 18.90 | 28.94 | 17.50 |
| 区内 p90 | 30.00 | **29.36** | 30.00 | 26.05 |
| 区内最大 | 30.00 | 30.00 | 32.53 | 32.93 |
| **区内超过限速的样本占比** | 1.000 | **0.804** | 1.000 | **0.789** |
| 区外平均速度 (m/s) | 28.32 | 23.67 | 29.36 | 23.11 |

→ 原版的限速**只有约 20% 的样本真正被压到限速以下**（这就是以往实验里
「约束臂机制上离开了 108 但物理上几乎无效」的原因）。本实现复刻了这套共享开关
（`update_vsl_switch`），超限比例 0.789 对 0.804。

> 早期版本把限速当成「对所有车全程硬压」，会把区内速度压到 6.5 m/s、超限比例 0，
> 相当于给了 RL 智能体远大于原版的控速权限——已修正。**改 VSL 前必读本节。**
