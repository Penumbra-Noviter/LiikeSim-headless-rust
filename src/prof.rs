//! 可选的性能分段计时（**默认完全关闭**）。
//!
//! 启用方式：环境变量 `LIIKESIM_PROFILE=1`（在 [`crate::sim::Simulator::new_with_config`]
//! 构造时读取一次）。关闭时 [`guard`] 只做一次 relaxed 原子读并返回 `None`，
//! **不改变任何仿真输出**（G1 逐字节护栏）。`traj_diag` 在结尾把汇总打到 stderr。
//!
//! 注意：本模块不提供 `LS_*` 开关（不计入 `CODE_WIKI.md` §6 的开关计数）。

use std::sync::Once;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Instant;

/// 计时槽位：每个槽位记录累计纳秒与调用次数。
pub const UPDATE_VEHICLES: usize = 0;
pub const ACTIVATE: usize = 1;
pub const EMIT_BSMS: usize = 2;
pub const STAT_EDGE_SERIES: usize = 3;
pub const STEP_OTHER: usize = 4;
pub const UV_VSL_SWITCH: usize = 5;
pub const UV_BUILD_INDEX: usize = 6;
pub const UV_IDS: usize = 7;
pub const UV_LC_DECISIONS: usize = 8;
pub const UV_ZIPPER: usize = 9;
pub const UV_LC_YIELD: usize = 10;
pub const UV_SPEED_LOOP: usize = 11;
pub const UV_DISPLACE_LOOP: usize = 12;
pub const UV_VEH_STATS: usize = 13;
pub const UV_ADVANCE_LC: usize = 14;
pub const SL_ROAD_CLONE: usize = 15;
pub const SL_VEH_CLONE: usize = 16;
pub const SL_SPEED_BASE: usize = 17;
pub const SL_CHAIN: usize = 18;
pub const SL_POST: usize = 19;
pub const SL_LOOKAHEAD: usize = 20;
pub const SL_LEADER: usize = 21;
pub const SL_INSERT: usize = 22;
pub const SL_COMMIT: usize = 23;

const N: usize = 24;

/// 槽位名（与常量顺序一一对应）。
pub const NAMES: [&str; N] = [
    "step.update_vehicles",
    "step.activate",
    "step.emit_bsms",
    "step.stat_edge_series",
    "step.other",
    "uv.update_vsl_switch",
    "uv.build_lane_index",
    "uv.ids_collect_sort",
    "uv.lane_change_decisions",
    "uv.zipper_constraints",
    "uv.lane_change_yield_caps",
    "uv.speed_loop",
    "uv.displace_loop",
    "uv.veh_stats_loop",
    "uv.advance_lane_changes",
    "sl.road_clone",
    "sl.veh_clone",
    "sl.speed_base",
    "sl.chain_sites",
    "sl.post_commit",
    "sl.cap_lookahead",
    "sl.leader_search",
    "sl.next_speed_insert",
    "sl.final_commit",
];

static ENABLED: AtomicBool = AtomicBool::new(false);
static INIT: Once = Once::new();
static NANOS: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];
static CALLS: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];

/// 读取 `LIIKESIM_PROFILE` 环境变量（只做一次），返回是否启用。
pub fn init_from_env() -> bool {
    INIT.call_once(|| {
        let on = std::env::var("LIIKESIM_PROFILE")
            .map(|v| v == "1")
            .unwrap_or(false);
        ENABLED.store(on, Ordering::Relaxed);
    });
    ENABLED.load(Ordering::Relaxed)
}

/// 当前是否启用分段计时。
#[inline]
pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// 清零全部累计值（`traj_diag` 在开始跑之前调用）。
pub fn reset() {
    for i in 0..N {
        NANOS[i].store(0, Ordering::Relaxed);
        CALLS[i].store(0, Ordering::Relaxed);
    }
}

/// RAII 计时守卫；`guard` 在关闭时返回 `None`，调用方用 `let _g = ...;` 即可。
pub struct Guard {
    slot: usize,
    start: Instant,
}

/// 若已启用则开始计时某个槽位。
#[inline]
pub fn guard(slot: usize) -> Option<Guard> {
    if enabled() {
        Some(Guard {
            slot,
            start: Instant::now(),
        })
    } else {
        None
    }
}

impl Drop for Guard {
    fn drop(&mut self) {
        let ns = self.start.elapsed().as_nanos() as u64;
        NANOS[self.slot].fetch_add(ns, Ordering::Relaxed);
        CALLS[self.slot].fetch_add(1, Ordering::Relaxed);
    }
}

/// 槽位累计纳秒（关闭时恒 0）。
pub fn nanos(slot: usize) -> u64 {
    NANOS[slot].load(Ordering::Relaxed)
}

/// 槽位调用次数。
pub fn calls(slot: usize) -> u64 {
    CALLS[slot].load(Ordering::Relaxed)
}

/// 人类可读汇总（按槽位顺序，单位 ms，附调用次数）。
pub fn report() -> String {
    let mut out = String::from("[profile] section,ms,calls\n");
    for i in 0..N {
        let ms = NANOS[i].load(Ordering::Relaxed) as f64 / 1e6;
        out.push_str(&format!("[profile] {},{:.2},{}\n", NAMES[i], ms, CALLS[i].load(Ordering::Relaxed)));
    }
    out
}