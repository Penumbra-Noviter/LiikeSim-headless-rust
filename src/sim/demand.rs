//! 需求/投放子系统（仿真核 `sim` 的**后代模块**）：车型抽样、需求强度 λ 的口径、
//! 由 `carInput` 造需求源（逐秒泊松分桶 + `LS_DEMAND_STACK` 可选建栈）、整秒放行、
//! 自然投放的单辆落地与入口受阻时的顺延。
//!
//! **为什么是子模块而不是独立 `pub mod`**：仿真核 `Simulator` 的状态字段是私有的，
//! 外部模块读不到；但子模块是 `sim` 的**后代模块**，可直接访问父模块的私有字段
//! （`Simulator.demands` / `next_id` / `rng` 三者**留在仿真核**，本模块经父模块私有可见性访问）。
//! 因此把「状态结构体 + 它的 `impl`」整块搬进来后，**调用点一个都不需要改名**，diff 面收到最小；
//! 反向方案（平铺 `pub mod` + 适配器结构体）会逼着开 `pub` 闸口或写转发层，改动面反而更大。
//!
//! **搬移来源（TD-161 / T-110A）**：本模块内容**整块搬自** `src/sim.rs`，是纯搬移 ——
//! 没有改任何算术表达式、抽样次序、阈值，也没有改注释里的数字与口径。
//! 判据不是人工比对，而是 `traj_diag` 默认路径的 G1 逐字节相同（`tools/gate.py` 的 `g1` 段）。
//! 搬移带来的**唯一**非文本差异是可见性：父模块 `sim` 与 `sim::tests` 要访问的少数项从私有改为
//! `pub(super)`（Rust 的子模块只能向上访问、不能向下 —— 父模块要调这里的函数就必须给闸口），
//! 其余项保持私有。**没有新增任何 `pub` 面**。
//!
//! **与「入口占位 / 初速判据」的边界**：`entry_clear`（入口占位判据）与 `safe_init_speed`
//! （初速判据）已随批次 128 / T-128D 归位本模块 —— 两者原先在 `src/sim.rs`，但生产
//! 调用点只在投放路径（`try_spawn` / `try_spawn_planned`），`sim/tests.rs` 直调
//! `safe_init_speed` 故以 `pub(super)` 暴露。两条投放路径共用的流水线段收在两个私有 helper：
//! [`Simulator::pick_spawn_lane`]（可用车道扫描 + 选道）与 [`Simulator::spawn_on_lane`]
//! （车型参数 → 初速 → 落地）；两条路径的 **seed 派生**与 **id 生成**仍各自显式给出（有意不同，
//! 语义不可统一）。`lcg` 仍留在仿真核（`pub(crate)`，障碍物形状生成共用），本模块经
//! `super::lcg` 取用。

use std::collections::BTreeMap;

use crate::network::VehicleType;

use super::follow;
use super::{lcg, RouteEdge, Simulator, SpawnHold, Vehicle, VehicleParams};

/// 按 ratio 百分比抽样车型（docs/03 §2 车型按 ratio 抽）
fn pick_vehicle_type(types: &[VehicleType], seed: &mut u64) -> VehicleType {
    if types.is_empty() {
        return VehicleType::default();
    }
    if types.len() == 1 {
        return types[0].clone();
    }
    let total: f64 = types.iter().map(|t| t.ratio.max(0.0)).sum();
    if total <= 0.0 {
        return types[0].clone();
    }
    let r = lcg(seed) * total;
    let mut acc = 0.0;
    for t in types {
        acc += t.ratio.max(0.0);
        if r <= acc {
            return t.clone();
        }
    }
    types[types.len() - 1].clone()
}

/// 预建身份：原版 `VehicleBuilder.produce` 在建栈时就把每辆车 `new` 成 `VehicleDto`，
/// **id / 车型 / 计划秒在建栈时固定**，之后只做 `Stack.pop()` 与「受阻 push 到下一秒」。
///
/// 只在 `LS_DEMAND_STACK` 开时使用（默认关 ⇒ 默认路径仍走 [`DemandSource::buckets`] 的计数模型，
/// G1 逐字节不变）。源码依据：`F:\rs\decompiled\…\car\builder\VehicleBuilder.java:26-48`，
/// `…\car\execute\VehicleManagement.java:40-51`（建栈）、`:65-70`（LIFO 弹出）、
/// `:248-253`（顺延压栈顶）、`…\util\TrafficUtils.java:19-26`（id = `{edge}_{timeStep}_{桶内序号}`）。
#[derive(Debug, Clone)]
pub(super) struct PlannedVehicle {
    /// 计划入网秒（原版 `timeStep`，= `carInput.startTime + i`）。
    pub(super) planned_time: i64,
    /// 桶内序号 `1..=N`（原版 `TrafficUtils.count`，每个 bucket 前 `set(0)` 复位）。
    pub(super) index: u32,
    /// 建栈时抽定的车型（原版 `VehicleBuilder.produce:29-38`；本路网单车型 ⇒ 恒同一型）。
    pub(super) vehicle_type: VehicleType,
}

/// `LS_DEMAND_STACK` 开时，建栈抽车型所用的派生种子异或常量。
///
/// 原版车型抽样是 `new Random()` **每车新建**（JDK 用 `seedUniquifier ^ nanoTime` 播种，
/// 与泊松流无关、且本身不可复现）。这里用「需求种子 ^ 本常量」派生一条**独立** LCG，
/// 目的有两个：① 车型序列与泊松车数序列互不扰动，因此开本开关**不改变每秒车数**（可归因）；
/// ② 不牺牲 `sd = 0` 的确定性（与 [ADR-001](../../PROJECT_REFERENCE.md) 的 `LS_SEED` 口径一致）。
const DEMAND_STACK_TYPE_SEED_XOR: u64 = 0x6A09_E667_F3BC_C908;

/// 单个需求源：逐秒泊松分桶（`VehicleDistributionControl.possion`）
pub(super) struct DemandSource {
    road_no: i32,
    /// 整秒 -> 该秒应放行的车数（泊松采样，多个 carInput 同秒叠加）
    pub(super) buckets: BTreeMap<i64, u32>,
    /// `LS_DEMAND_STACK` 开时的「每秒待投清单」——原版 `waitActiveVehicle[edge][time]`
    /// 的 `Stack<VehicleDto>` 对应物：`Vec::pop()` 天然 LIFO；受阻项 `push` 到下一秒
    /// `Vec` 尾部（= 栈顶 ⇒ 下一秒最先被 pop）。
    ///
    /// 开关关时**恒空**（建栈都不发生，零额外分配）。
    pub(super) stacks: BTreeMap<i64, Vec<PlannedVehicle>>,
    /// 上一秒入口受阻而顺延的车数（`waitToDepart`）
    pub(super) deferred: u32,
    rng: u64,
    vehicle_types: Vec<VehicleType>,
}

impl DemandSource {
    fn next_poisson(&mut self, lambda: f64) -> u32 {
        // 标准逆变换：与 VehicleDistributionControl.rand_p 同构
        let u = lcg(&mut self.rng);
        let mut x = 0u32;
        let mut cdf = (-lambda).exp();
        let mut pdf_coef = 1.0;
        while u >= cdf && x < 64 {
            x += 1;
            pdf_coef *= lambda / x as f64;
            cdf += pdf_coef * (-lambda).exp();
        }
        x
    }
}

/// 需求强度 λ 的口径（`LS_DEMAND_LAMBDA_2DP`）。
///
/// **源码事实**：原版 `Init.java:341-342` 用 `CommonUtils.divideTwoDecimal(volume, duration)`
/// —— **float 除法 + `DecimalFormat("0.00")`**（默认 `HALF_EVEN`）⇒ λ 被取到 2 位小数：
/// 本路网 438/901 → **0.49**（精确 0.48613）、1650/1801 → **0.92**（0.91616）、438/911 → **0.48**
/// （0.48079）、150/901 → **0.17**（0.16648）、500/1801 → **0.28**（0.27762）、150/911 → **0.16**
/// （0.16465）。合计期望需求 ≈ +0.4%（3700 s 内 +13 辆）。
///
/// 默认（`two_dp = false`）保持本实现的 f64 精确值 `volume / duration` ⇒ **默认路径逐字节不变**
/// （G1 背书）；开 `LS_DEMAND_LAMBDA_2DP=1` 走源码口径。批次 84 的 A/B 判读见 `DEV_LOG.md`〈批次 84〉。
pub(super) fn demand_lambda(volume: f64, duration: f64, two_dp: bool) -> f64 {
    if !two_dp {
        return volume / duration;
    }
    // 与原版同口径：先转 f32（Java `(float)` 除法）取整到「分」，再在 f64 里除以 100
    // （原版 `Double.valueOf(df.format(...))` 解析的是十进制文本 0.49，不是 f32 的 0.49）。
    let raw = (volume as f32) / (duration as f32);
    let cents = (raw * 100.0).round_ties_even() as f64;
    cents / 100.0
}

/// 由 carInput 构造需求源：λ = volume/(end-start+1)，分桶键 = startTime + 1 ..= endTime + 1
///
/// **桶窗口右移 1 秒是源码事实，别「修正」**：原版 `VehicleDistributionControl.possion`
/// 的循环是 `i in 1..=duration`、`key = startTime + i`（`possion:20,25-33`）⇒ 覆盖
/// `[startTime+1, endTime+1]`。本实现的 `for i in 1..=n` 与之同构（批次 83 由子代理复核）。
///
/// `stack_mode` = `LS_DEMAND_STACK`：开时再走一遍**已抽好的车数**，把每辆车具化成
/// [`PlannedVehicle`]（建栈时编 id / 抽车型），存进 [`DemandSource::stacks`]。
/// **车数抽样只走一遍**（与默认路径同一段循环），因此开本开关不改变每秒车数
/// —— 这让「LIFO/身份」与「需求强度」两个变量可以分开归因。
pub(super) fn build_demand(
    inp: &crate::network::CarInput,
    seed: u64,
    stack_mode: bool,
    lambda_2dp: bool,
) -> DemandSource {
    // 原版 `endTime < startTime` 时**不造车**（`duration = endTime - startTime + 1 <= 0`，
    // `possion` 循环 `i in 1..=duration` 不执行 ⇒ 零桶）。本实现原 `.max(1.0)` 会夹成
    // 1 s ⇒ 多造 1 桶车（#64 第 4 子项）。直接按源码语义：end < start ⇒ 空需求源。
    if inp.end_time < inp.start_time {
        return DemandSource {
            road_no: inp.road_no,
            buckets: std::collections::BTreeMap::new(),
            stacks: std::collections::BTreeMap::new(),
            deferred: 0,
            rng: seed,
            vehicle_types: inp.vehicle_types.clone(),
        };
    }
    let duration = (inp.end_time - inp.start_time + 1.0).max(1.0);
    let lambda = demand_lambda(inp.volume, duration, lambda_2dp);
    let mut src = DemandSource {
        road_no: inp.road_no,
        buckets: BTreeMap::new(),
        stacks: BTreeMap::new(),
        deferred: 0,
        rng: seed,
        vehicle_types: inp.vehicle_types.clone(),
    };
    let n = duration.round() as i64;
    for i in 1..=n {
        let k = src.next_poisson(lambda);
        if k > 0 {
            *src.buckets.entry(inp.start_time.round() as i64 + i).or_insert(0) += k;
        }
    }
    if stack_mode {
        // 第二次遍历只消费**独立的车型随机流**（见 `DEMAND_STACK_TYPE_SEED_XOR` 的说明），
        // 不碰 `src.rng` ⇒ 车数序列与默认路径逐秒相同。
        let mut type_rng = seed ^ DEMAND_STACK_TYPE_SEED_XOR;
        for (&sec, &k) in src.buckets.iter() {
            let mut list = Vec::with_capacity(k as usize);
            for idx in 1..=k {
                let vehicle_type = pick_vehicle_type(&inp.vehicle_types, &mut type_rng);
                list.push(PlannedVehicle {
                    planned_time: sec,
                    index: idx,
                    vehicle_type,
                });
            }
            src.stacks.insert(sec, list);
        }
    }
    src
}

impl Simulator {
    pub(super) fn rebuild_demands(&mut self) {
        let mut inputs = self.net.car_inputs.clone();
        let stack_mode = self.cfg.demand_stack;
        let lambda_2dp = self.cfg.demand_lambda_2dp;
        let merge_carinput = self.cfg.demand_merge_carinput;
        // 源码 `Init.calculateVehicleDistribution`：counts 按 carInput 累加（possion 同 key 相加），
        // 但 buildVehicle(edge, carInput.vehicleTypeHashMap) 每次 put(edge, ...) 覆盖 ⇒
        // 同边上所有车辆最终按**最后一条** carInput 的车型表抽样。`merge_carinput` 开时复刻该语义。
        if merge_carinput {
            let mut last_types_by_road: std::collections::HashMap<i32, Vec<crate::network::VehicleType>> =
                std::collections::HashMap::new();
            for inp in &inputs {
                last_types_by_road.insert(inp.road_no, inp.vehicle_types.clone());
            }
            for inp in &mut inputs {
                if let Some(t) = last_types_by_road.get(&inp.road_no) {
                    inp.vehicle_types = t.clone();
                }
            }
        }
        self.demands.clear();
        for (i, inp) in inputs.iter().enumerate() {
            let seed = (inp.road_no as u64) * 2654435761 + 12345 + i as u64;
            self.demands
                .push(build_demand(inp, seed, stack_mode, lambda_2dp));
        }
    }

    /// 整秒放行（`VehicleManagement.activateVehicle`）：
    /// 取该秒分桶的车数 + 上一秒顺延的车数，逐辆尝试投放；入口全受阻则顺延到下一秒。
    ///
    /// **两条路径**：
    /// * `LS_DEMAND_STACK` 关（默认）：计数模型 —— `want = deferred + bucket`，逐辆 `try_spawn`，
    ///   受阻者只把计数 +1（无身份）。默认路径**逐字节不变**（G1 背书）。
    /// * `LS_DEMAND_STACK` 开：对象栈 —— 每秒清单 `Vec::pop()`（LIFO），受阻项带身份顺延到
    ///   下一秒清单尾部（= 栈顶）。见 [`Self::activate_vehicles_stacked`]。
    pub(super) fn activate_vehicles(&mut self) {
        let sec = self.time.round() as i64;
        let n = self.demands.len();
        for i in 0..n {
            if self.cfg.demand_stack {
                self.activate_vehicles_stacked(i, sec);
                continue;
            }
            let want = {
                let src = &mut self.demands[i];
                let b = src.buckets.remove(&sec).unwrap_or(0);
                src.deferred + b
            };
            self.demands[i].deferred = 0;
            let road_no = self.demands[i].road_no;
            let mut ok = 0u64;
            let mut blocked = 0u64;
            for _ in 0..want {
                if self.try_spawn(i, road_no) {
                    ok += 1;
                } else {
                    self.demands[i].deferred += 1;
                    blocked += 1;
                }
            }
            let entry = self.spawn.per_road.entry(road_no).or_insert((0, 0));
            entry.0 += ok;
            entry.1 += blocked;
        }
        let deferred_total: u32 = self.demands.iter().map(|d| d.deferred).sum();
        if deferred_total > self.spawn.deferred_peak {
            self.spawn.deferred_peak = deferred_total;
        }
    }

    /// `LS_DEMAND_STACK` 开时的整秒放行：原版 `activateVehicle` 的对象栈分支。
    ///
    /// 语义（`VehicleManagement.java:65-70, 248-253`）：
    /// 1. 取该秒清单（原版 `map.get(time)`），**从尾部 pop**（= `Stack.pop()` ⇒ 后建者先入网）；
    /// 2. 入口受阻 ⇒ 把**同一对象**压到 `(time+1)` 清单**尾部**（= 压栈顶 ⇒ 下一秒优先重试，
    ///    id / 车型 / 计划秒全部保留）；
    /// 3. 本秒内不再重试被顺延项（原版 `continue`）。
    fn activate_vehicles_stacked(&mut self, i: usize, sec: i64) {
        let road_no = self.demands[i].road_no;
        let mut stack = self.demands[i].stacks.remove(&sec).unwrap_or_default();
        self.demands[i].deferred = 0;
        let mut ok = 0u64;
        let mut blocked = 0u64;
        // 先在本地收集顺延项，循环里不再借 `self.demands`（`try_spawn_planned` 要 `&mut self`）。
        let mut requeue: Vec<PlannedVehicle> = Vec::new();
        while let Some(pd) = stack.pop() {
            if self.try_spawn_planned(i, road_no, &pd) {
                ok += 1;
            } else {
                requeue.push(pd);
                blocked += 1;
            }
        }
        if !requeue.is_empty() {
            let src = &mut self.demands[i];
            // 按 pop 顺序 append ⇒ 最后被顺延的那辆落在栈顶（下一秒最先弹出），
            // 与原版「逐辆 `push` 到同一个 `(time+1)` 栈」的嵌套顺序一致。
            src.stacks.entry(sec + 1).or_default().extend(requeue);
            src.deferred = blocked as u32;
        }
        let entry = self.spawn.per_road.entry(road_no).or_insert((0, 0));
        entry.0 += ok;
        entry.1 += blocked;
    }

    /// `LS_DEMAND_STACK` 开时的单辆投放：身份（id / 车型 / 计划秒）来自建栈时的
    /// [`PlannedVehicle`]，这里只抽车道、算初速、写表。返回 `false` = 入口全受阻（顺延）。
    ///
    /// id 形态 = `{路段}_{计划秒}_{桶内序号}`（`TrafficUtils.generateVehicleId:19-26`），
    /// 与默认路径的 `{路段}_{全局序号}_1` **同形异义** —— 开关开时才是原版语义。
    fn try_spawn_planned(&mut self, _src_idx: usize, road_no: i32, pd: &PlannedVehicle) -> bool {
        // 只取 lane_num，不克隆整条 Road（含 points / lanes / name 等 Vec/String 字段）。
        let lane_num = match self.net.roads.get(&road_no) {
            Some(road) => road.lane_num.max(1) as i32,
            None => return true,
        };
        // #64 第 3 子项：入口判据的新车长。默认 5.0（硬编码现行为），`LS_ENTRY_CLEAR_TYPE_LEN`
        // 开时用建栈时已绑定的车型 length（原版 `VehicleDto` 出生前已绑定车型）。
        let new_len = if self.cfg.entry_clear_type_len { pd.vehicle_type.length } else { 5.0 };
        // 车道抽样分布等价于原版 `Collections.shuffle(lanes)` 取 `[0]`（均匀），具体取值不同：
        // 原版无参 shuffle 用 JDK 内部静态 Random（不可复现），这里用主随机源的一条 draw
        // （与默认路径同一种「每次成功投放消耗一次」的形态，但不承诺与之同流）。
        // 选道 seed 初值**直接取 `self.rng`**（与默认路径的 `next_id` 混合派生有意不同）。
        let Some(lane) = self.pick_spawn_lane(road_no, lane_num, new_len, self.rng) else {
            return false;
        };
        // id 撞名面：`addVehicle` 允许任意 id，可能正好占住未来某个 `{路段}_{秒}_{k}`。
        // 原版不校验（`vehicleMap.put` 会静默覆盖）；本实现把序号顺延到下一个空位
        // （只在撞名时偏离形态，正常路径逐位等于原版）。
        let mut index = pd.index;
        let mut id = format!("{}_{}_{}", road_no, pd.planned_time, index);
        while self.vehicles.contains_key(&id) {
            index += 1;
            id = format!("{}_{}_{}", road_no, pd.planned_time, index);
        }
        self.spawn_on_lane(road_no, id, lane, &pd.vehicle_type)
    }

    /// 尝试投放一辆车；返回 false 表示入口车道全部受阻（需顺延）。
    ///
    /// 流水线（批次 128 / T-128D 起与 `try_spawn_planned` 共用两段 helper）：
    /// 抽车型（仅 `LS_ENTRY_CLEAR_TYPE_LEN` 开时提前）→ [`Self::pick_spawn_lane`]（扫描
    /// 可用出发车道 + 选道）→ 抽车型（默认位置）→ 生成 id → [`Self::spawn_on_lane`]。
    pub(super) fn try_spawn(&mut self, src_idx: usize, road_no: i32) -> bool {
        // 只取 lane_num，不克隆整条 Road（TD-185 / 批次 124）。
        let lane_num = match self.net.roads.get(&road_no) {
            Some(road) => road.lane_num.max(1) as i32,
            None => return true,
        };
        // 可用出发车道：车道上第一辆车离入口 >= seenDistance（LaneDto.isAvailableDepartureForVehicle）
        //
        // **T-306 消费点 ①**：先过 [`Self::lane_open`]（**只查开闭、不查限行** ——
        // 源码 `LaneDto.isAvailableDepartureForVehicle:90-103` 只看 `isAvailable` +
        // `isEmergencyLane`，故原版「有限行也可能从受限车道出生」）。
        //
        // 车型表按借用读取，不每车克隆一份 `Vec<VehicleType>`（TD-185 / 批次 124）。

        // #64 第 3 子项：入口判据新车长。默认 5.0（硬编码现行为，LS_ENTRY_CLEAR_TYPE_LEN 关）；
        // 开关开时先抽车型、用其 length，与原版 isAvailableDepartureForVehicle（VehicleDto
        // 已绑定车型）同构。抽车型提前 ⇒ RNG 顺序与默认路径不同，仅开关开时生效。
        let (picked_type, seed_after_type) = if self.cfg.entry_clear_type_len {
            let mut s = self.rng;
            let types = &self.demands[src_idx].vehicle_types;
            let vt = pick_vehicle_type(types, &mut s);
            (Some(vt), s)
        } else {
            (None, self.rng)
        };
        let new_len = picked_type.as_ref().map(|t| t.length).unwrap_or(5.0);

        // 选道 seed 派生（默认路径）：`seed_after_type ^ (next_id × 0x9E3779B97F4A7C15)`。
        // 与栈路径（seed 直接取 `self.rng`）**有意不同**，不可统一。
        //
        // 这里**不需要** `type_id`，因此车型抽样仍留在原位置（下方 `pick_vehicle_type`），
        // `lcg` 调用次数与顺序与加闸门前逐位相同 ⇒ RNG 顺序天然不变（票面 AC5）——
        // 仅在 `LS_ENTRY_CLEAR_TYPE_LEN` 开时提前抽车型，改变 RNG 顺序。
        let seed = seed_after_type ^ (self.next_id.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let Some(lane) = self.pick_spawn_lane(road_no, lane_num, new_len, seed) else {
            return false;
        };

        let vt = match picked_type {
            Some(t) => t,
            None => {
                let types = &self.demands[src_idx].vehicle_types;
                pick_vehicle_type(types, &mut self.rng)
            }
        };
        // 生成 id：`{路段}_{序号}_1`。**跳过已被外部投放占用的名字**——`addVehicle` /
        // `addVehicleXY` 允许任意 id，若正好撞上生成器下一个名字（典型：`start` 后立刻
        // `addVehicle{"1_0_1"}`），直接 `insert` 会静默覆盖在网车（位置/里程归零、
        // `veh_stats` 两代混算，期末四轴实测）。默认路径 `vehicles` 里不可能有该名字 ⇒
        // 循环体一次都不执行，id 序列与 `next_id` 推进逐位不变（G1 仲裁）。
        let mut id = format!("{}_{}_1", road_no, self.next_id);
        self.next_id += 1;
        while self.vehicles.contains_key(&id) {
            id = format!("{}_{}_1", road_no, self.next_id);
            self.next_id += 1;
        }
        self.spawn_on_lane(road_no, id, lane, &vt)
    }

    /// 投放流水线 ①：扫描可用出发车道并随机选道（`try_spawn` / `try_spawn_planned` 共用）。
    ///
    /// 扫描口径：`cand` 按 `1..=lane_num` 升序，先过 [`Self::lane_open`]（只查开闭、不查
    /// 限行）再过 [`Self::entry_clear`]（入口占位 + 新车长 `new_len`）；无可用车道返回
    /// `None`（调用方语义：本次投放失败 / 顺延，且**不消费** RNG、不写 `self.rng`）。
    ///
    /// 选道口径：`pick = floor(lcg(seed) × 可用车道数)`，夹到 `len - 1` 防浮点上界溢出；
    /// 选完把消费一跳的 LCG 状态写回 `self.rng`。`seed` 的**初值由调用方显式给出** ——
    /// 两条路径的派生有意不同，见各自调用点。
    fn pick_spawn_lane(&mut self, road_no: i32, lane_num: i32, new_len: f64, seed: u64)
        -> Option<i32> {
        let mut available: Vec<i32> = Vec::new();
        for cand in 1..=lane_num {
            if self.lane_open(road_no, cand) && self.entry_clear(road_no, cand, new_len) {
                available.push(cand);
            }
        }
        if available.is_empty() {
            return None;
        }
        let mut seed = seed;
        let pick = (lcg(&mut seed) * available.len() as f64).floor() as usize;
        let lane = available[pick.min(available.len() - 1)];
        self.rng = seed;
        Some(lane)
    }

    /// 投放流水线 ②：选道后的共性落地段（`try_spawn` / `try_spawn_planned` 共用）：
    /// 车型参数 → 初速判据 → [`Self::commit_natural_spawn`]。`id` 的生成差异（序号
    /// `{路段}_{全局序号}_1` vs `{路段}_{计划秒}_{桶内序号}`）由调用方各自完成。
    fn spawn_on_lane(&mut self, road_no: i32, id: String, lane: i32, vtype: &VehicleType) -> bool {
        let params = VehicleParams::from_type(vtype);
        let speed = self.safe_init_speed(road_no, lane, &params);
        self.commit_natural_spawn(road_no, id, lane, params, speed)
    }

    /// 入口是否可投放：车道上没有「车中心 - (新车长+旧车长)/2 < seenDistance」的车。
    /// 与 `LaneDto.isAvailableDepartureForVehicle` 一致（seenDistance = 10 m，本路网 L=5 → 阈值 15 m）。
    ///
    /// **已核实（2026-11-25，`tools/transfer_semantics.py`）**：原版源路段（`carInput` 所在路段）
    /// 投放的车辆首次出现时 `is_transfer` 恒为 0，**不存在「入口 transfer 态豁免」**；
    /// `is_transfer=1` 表示车辆已在下游连接器上（`position` 为 connector 相对里程 0–40 m），
    /// 属于「正在离开该路段」。因此本函数对**所有**车道内车辆一视同仁。
    /// （早期曾误把连接器里程当入口里程，据此加过 `entry_free_s` 豁免窗口，
    /// 实测会导致同车道重叠投放并打死系统——负结论见 `DEV_LOG.md` §4.6 的
    /// 「⚠ 被证伪的推断（勿重犯）」。）
    ///
    /// `new_len` = 即将投放的新车长度。原版 `isAvailableDepartureForVehicle` 用的是
    /// **实际投放车辆**的 `vehicleType.length`（`VehicleDto` 已在 `buildVehicle` 时绑定车型）；
    /// 本实现默认用硬编码 `5.0`（`LS_ENTRY_CLEAR_TYPE_LEN` 关 = 现行为），开时用真实车型长度。
    ///
    /// 批次 128 / T-128D 自 `src/sim.rs` 归位本模块（生产调用点只在这里的投放路径）。
    pub(super) fn entry_clear(&self, edge: i32, lane: i32, new_len: f64) -> bool {
        !self.vehicles.values().any(|v| {
            if v.edge != edge || v.lane != lane {
                return false;
            }
            // #64：连接器相位占位。transfer 车（conn = Some）仍挂在连接器内、
            // pos 为负；默认把它们算作同车道前车（现行为）。开关开时把它们排除，
            // 避免需求投放被错误阻塞（Prototype 对拍：绑定率 23.9%）。
            if self.cfg.entry_clear_exclude_transfer && v.conn.is_some() {
                return false;
            }
            if self.time - v.edge_enter_time < self.cfg.entry_free_s {
                return false;
            }
            v.pos - 0.5 * (new_len + v.params.length) < follow::SEEN_DISTANCE
        })
    }

    /// 初始速度（`VehicleManagement.calculateSafeInitSpeed`）：
    /// 200 m 内无前车取 `normSpeed`，否则二分求跟随模型允许的最大速度。
    ///
    /// 批次 128 / T-128D 自 `src/sim.rs` 归位本模块（生产调用点只在这里的投放路径；
    /// `sim/tests.rs` 直接调用 ⇒ `pub(super)`）。
    pub(super) fn safe_init_speed(&self, edge: i32, lane: i32, params: &VehicleParams) -> f64 {
        // 诊断覆盖：`LS_INIT_SPEED=<m/s>` 用于证伪「初速 → 入口 dwell → 注入率」这条因果链。
        // **批次 44 实测：该链不成立** —— 强行把初速抬到 7.1/9/11 后 edge1 注入率为
        // 0.578/0.607/0.595（默认 0.602，原版 0.726），并未上升。注入率瓶颈不在初速。
        // （历史注释曾记「原版 7.1 vs 本实现 5.7 ⇒ 注入率 0.726 vs 0.619」，已被此实测推翻。）
        if let Some(v) = self.cfg.init_speed_override {
            return v.clamp(0.0, params.max_speed);
        }
        let mut pred: Option<(&Vehicle, f64)> = None;
        for v in self.vehicles.values() {
            if v.edge != edge || v.lane != lane {
                continue;
            }
            let gap = v.pos - 0.0;
            if gap > 0.0 && gap < pred.map(|(_, g)| g).unwrap_or(f64::INFINITY) {
                pred = Some((v, gap));
            }
        }
        let Some((pv, gap_center)) = pred else { return params.norm_speed };
        if gap_center > 200.0 {
            return params.norm_speed;
        }
        let gap = gap_center - 0.5 * (params.length + pv.params.length);
        let v0 = self.lane_speed_cap(edge, lane, params);
        // 在 [0, max(v0, predSpeed)] 里二分找「下一步速度不小于当前速度」的最大值
        let mut low = 0.0;
        let mut high = v0.max(pv.speed);
        let mut best = 0.0;
        for _ in 0..50 {
            if high - low <= 0.05 {
                break;
            }
            let mid = 0.5 * (low + high);
            // 余量口径：默认 0（对齐原版 `calculateSafeInitSpeed` 只减 XML minGap）；
            // `LS_INIT_GAP_CONSISTENT` 开则改用**入场跟驰同源**的余量，消除「初速按余量 0
            // 解出、入场按余量 2.0 约束」的跳变（批次 47 实测新车出场先减速 5.40→4.65）。
            // 新车投放位置是 pos = 0，故恒在入口区内（`entry_zone > 0` 时）。
            let gap_extra = if self.cfg.init_gap_consistent {
                if self.cfg.entry_zone > 0.0 { self.cfg.entry_gap_extra } else { self.cfg.min_gap_extra }
            } else {
                0.0
            };
            let next = follow::follow_speed_with_extra(self.dt, mid, gap, pv.speed, pv.params.max_decel, params, gap_extra);
            if next >= mid {
                best = mid;
                low = mid;
            } else {
                high = mid;
            }
        }
        best
    }

    /// 自然投放车的**公共落地段**（两条需求路径共用）：写 `vehicles` / 出发增量 /
    /// 「曾出现」统计 / `timeEntranceVehicleCount`。返回 `true`（调用方语义：已入网）。
    fn commit_natural_spawn(
        &mut self,
        road_no: i32,
        id: String,
        lane: i32,
        params: VehicleParams,
        speed: f64,
    ) -> bool {
        let route = self.route_for(road_no);
        self.vehicles.insert(id.clone(), Vehicle {
            id: id.clone(),
            edge: road_no,
            lane,
            pos: 0.0,
            conn: None,
            conn_t0: 0.0,
            speed,
            accel: 0.0,
            last_speed: speed,
            distance: 0.0,
            edge_enter_time: self.time,
            route,
            params,
            change: None,
            left_speed_gain: 0.0,
            left_space_gain: 0.0,
            right_speed_gain: 0.0,
            right_space_gain: 0.0,
            willing: false,
            mandatory: false,
            inject_next_speed: None,
            final_target_lane: None,
            route_map: BTreeMap::new(),
            route_edge: RouteEdge::Unset,
            // 自然投放车的保持期（**源码事实，默认 `INJECT_SPAWN_HOLD_STEPS` = 4**）：原版
            // `PedestrianYieldAdvisorImpl.java:43-50` 的 `clearFrameCount` 初值 0 对全体车生效、
            // `< 5` 时返回当前速度不加速 ⇒ 自然车出生后速度恒定恰好 4 步（T-002 实测占 99.5%）。
            // `LS_SPAWN_HOLD_STEPS=0` 是**显式关闭**（回退装置，须复现旧 G1）。
            spawn_hold: SpawnHold::NaturalSpawn(self.cfg.spawn_hold_steps),
            ped_stopped_frame_count: 0,
            frozen: false,
        });
        // 本步出发增量 + 「曾出现」统计出生即建（原版 `departVehicle` / `allVehicleMap` 同点）
        self.departed_tick.push(id.clone());
        let t = self.current_time();
        self.veh_stats
            .entry(id)
            .or_default()
            .edges
            .entry(road_no)
            .or_default()
            .entrance_t = Some(t);
        // `timeEntranceVehicleCount` 的唯一写入点（源码 `VehicleManagement.departVehicle:327-331`）。
        // **只在投放时记**：车辆后续「驶入新边」不记（工单「已知陷阱 2」——两个不同时机）。
        self.stat_entrance_count(road_no, t);
        true
    }
}

/// TD-170 验证用测试（**零覆盖缺口的候选补丁**）：多车型加权抽样路径
/// （`types.len() > 1`）的判别点 —— 抽哪个车型、是否消费一个 draw。
///
/// 期望值来源：`lcg` 的 3 行算术在测试内**独立复刻**（只用于求夹具前提：某个 seed 的 draw
/// 是多少），抽样映射的期望值按 `docs/03 §2` 的桶语义手算并写死。不使用被测函数反算期望。
#[cfg(test)]
mod tests {
    use super::pick_vehicle_type;
    use crate::network::VehicleType;

    /// 造一个只关心 `(id, ratio)` 的车型（其余字段用 XML 家用小轿车默认值）。
    fn vt(id: i32, ratio: f64) -> VehicleType {
        VehicleType { id, ratio, ..VehicleType::default() }
    }

    /// 提前返回的三条路径**都不消费 draw**（单车型 / 空表 / `total <= 0`）——
    /// 这是默认路径 G1 逐字节不变的前提：本路网全是单车型，抽车型若额外消费一次
    /// LCG，泊松车数序列会被扰动。
    ///
    /// 可失败性：`len == 1` 分支删掉提前 return（改成先 `lcg` 再取 `types[0]`）⇒ seed 断言红。
    #[test]
    fn early_return_paths_do_not_consume_a_draw() {
        let mut seed = 42_u64;
        let one = vec![vt(3, 100.0)];
        assert_eq!(pick_vehicle_type(&one, &mut seed).id, 3, "单车型直接返回它");
        assert_eq!(seed, 42, "单车型提前 return ⇒ 不消费 draw");

        let empty: Vec<VehicleType> = Vec::new();
        assert_eq!(pick_vehicle_type(&empty, &mut seed).id, VehicleType::default().id, "空表 ⇒ default");
        assert_eq!(seed, 42, "空表也提前 return ⇒ 不消费 draw");

        let zero = vec![vt(1, 0.0), vt(2, 0.0)];
        assert_eq!(pick_vehicle_type(&zero, &mut seed).id, 1, "total <= 0 ⇒ types[0]");
        assert_eq!(seed, 42, "total <= 0 也提前 return ⇒ 不消费 draw");
    }

    /// 多车型路径**每次调用恰好推进一次 LCG**，且按桶语义映射（50/50 等权）。
    ///
    /// 期望值手算：`seed=2024` 的 8 个 draw = `0.35925 / 0.30407 / 0.71033 / 0.25512 /
    /// 0.91126 / 0.41580 / 0.12493 / 0.26233`，`total = 100` ⇒ `r = 35.9 / 30.4 / 71.0 /
    /// 25.5 / 91.1 / 41.6 / 12.5 / 26.2`；A 桶边界 50 ⇒ 前两辆 A、第三辆 `71.0 > 50` ⇒ B，依此类推。
    ///
    /// 可失败性（实测）：把 `let r = lcg(seed) * total` 改成 `total * 0.5` ⇒ 恒 `r = 50`
    /// 落在 A 的包含边界 ⇒ 序列全 A ⇒ 第一条断言红；不推进 seed ⇒ 第二条断言红。
    #[test]
    fn weighted_sampling_draws_once_per_call_and_follows_the_buckets() {
        let types = vec![vt(1, 50.0), vt(2, 50.0)];
        let mut seed = 2024_u64;
        let mut got = Vec::new();
        for _ in 0..8 {
            got.push(pick_vehicle_type(&types, &mut seed).id);
        }
        assert_eq!(got, vec![1, 1, 2, 1, 2, 1, 1, 1], "等权 50/50 的桶映射（8 次 draw 手算）");
        assert_eq!(
            seed, 4_839_109_428_723_692_432,
            "8 次调用 = 8 次 LCG 推进（`lcg(2024)` 连推 8 次的值）"
        );
    }

    /// `total` 必须用 **clamp 后**的 ratio 求和：负 ratio 不得把分母缩小。
    ///
    /// 夹具：`A=10 / B=-90 / C=90`。clamp 口径 `total = 10+0+90 = 100`，未 clamp 口径 `= 10`。
    /// `seed=1` 的 draw `u = 0.4232091708108783` ⇒ clamp 口径 `r = 42.32` 落在 C 桶
    /// （累计边界 10 / 10 / 100）；未 clamp 口径 `r = 4.23` 落在 A 桶 ⇒ 判别点。
    ///
    /// 可失败性（实测）：`types.iter().map(|t| t.ratio)` 求和（漏掉 `.max(0.0)`）⇒ 抽到 A ⇒ 红。
    #[test]
    fn negative_ratios_do_not_shrink_the_sampling_total() {
        let u = 0.423_209_170_810_878_3_f64; // = lcg(seed = 1)
        assert!(u * 100.0 > 10.0 && u * 100.0 <= 100.0, "前提：clamp 口径落在 C 桶");
        assert!(u * 10.0 <= 10.0, "前提：未 clamp 口径落在 A 桶 ⇒ 两种口径可判别");
        let types = vec![vt(1, 10.0), vt(2, -90.0), vt(3, 90.0)];
        let mut seed = 1_u64;
        assert_eq!(pick_vehicle_type(&types, &mut seed).id, 3, "分母是 clamp 后的 100 ⇒ 抽到 C");
    }

    /// 累计侧也必须 clamp（期末四轴 Falsify 补）：负 ratio 不得倒扣 `acc`。
    ///
    /// 夹具：`A=10 / B=-90 / C=90 / D=100`（负项 B 后接**非末位**正桶 C，避免 fallback 掩蔽差异）。
    /// clamp 口径 `total=200`、累计 `10/10/100/200` ⇒ `r = u*200 = 84.64…` 落 **C**（id 3）；
    /// 未 clamp 口径 `total=110`、累计 `10/-80/10/110` ⇒ `r = u*110 = 46.55…` 落 **D**（id 4）。
    ///
    /// 可失败性（实测）：`:44` `acc += t.ratio.max(0.0)` → `acc += t.ratio` ⇒ 既有 4 条 demand
    /// 测试全绿（负项在末位被 fallback 掩蔽）；本用例红（抽到 4）。
    #[test]
    fn negative_ratio_does_not_shrink_the_accumulator() {
        let u = 0.423_209_170_810_878_3_f64; // = lcg(seed = 1)
        assert!(u * 200.0 > 10.0 && u * 200.0 <= 100.0, "前提：clamp 口径落 C 桶（累计 10/10/100）");
        assert!(u * 110.0 > 10.0 && u * 110.0 <= 110.0, "前提：未 clamp 口径落 D 桶（累计 10/-80/10/110）");
        let types = vec![vt(1, 10.0), vt(2, -90.0), vt(3, 90.0), vt(4, 100.0)];
        let mut seed = 1_u64;
        assert_eq!(pick_vehicle_type(&types, &mut seed).id, 3, "累计侧 clamp：负 ratio 不得倒扣累计");
    }

    /// 累计边界是**包含**的：`r` 恰等于某条 ratio 的累计边界时，归**该条**（不是下一条）。
    ///
    /// 夹具按「游标恰等于记录键」构造：`ratio_A` 直接取 `lcg(seed=1)` 的 draw 值
    /// `u = 0.4232091708108783`、`ratio_B = 1 - u` ⇒ `total` 恰为 `1.0`、`r = u = acc_A`
    /// （前提断言逐条锁住）。若边界改成排他（`r < acc`），第一条不返回 ⇒ 落到 B。
    ///
    /// 可失败性（实测）：`if r <= acc` 改成 `if r < acc` ⇒ 抽到 B（id 2）⇒ 红。
    /// 说明：真实路网上 `r == acc` 是测度零事件，本断言锁的是**边界语义**本身
    /// （同「游标恰等于记录键」的纪律），不是生产可观测概率。
    #[test]
    fn tie_at_bucket_boundary_belongs_to_the_earlier_type() {
        let u = 0.423_209_170_810_878_3_f64; // = lcg(seed = 1)
        let types = vec![vt(1, u), vt(2, 1.0 - u)];
        let total = u + (1.0 - u);
        assert_eq!(total, 1.0, "前提：两条 ratio 之和恰为 1.0（乘积不引入舍入）");
        assert_eq!(u * total, types[0].ratio, "前提：draw × total 恰落在 A 的累计边界上");
        let mut seed = 1_u64;
        assert_eq!(pick_vehicle_type(&types, &mut seed).id, 1, "r == acc ⇒ 归较早的车型（包含边界）");
    }
}
