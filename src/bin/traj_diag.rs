//! 轨迹导出诊断：跑满仿真时长，逐 0.1 s 输出每车 (t, id, x, y, speed, lane, edge)。
//!
//! 目的：与 `tools/orig_traj.py` 抓到的**原版真实轨迹**做逐车级对照。
//! 用法：`traj_diag <路网.xml> <end_time> <out.csv>`

use std::fmt::Write as FmtWrite;
use std::fs::File;
use std::io::{BufWriter, Write};

use liikesim_rs::network::load_network;
use liikesim_rs::sim::Simulator;

/// 无格式化开销的十进制非负整数追加。
fn push_u64(out: &mut String, mut n: u64) {
    let mut buf = [0u8; 20];
    let mut i = 20;
    loop {
        i -= 1;
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    out.push_str(std::str::from_utf8(&buf[i..]).expect("ASCII digits"));
}

fn push_i32(out: &mut String, v: i32) {
    if v < 0 {
        out.push('-');
    }
    push_u64(out, v.unsigned_abs() as u64);
}

/// 与 `format!("{:.digits$}")` **逐字节等价**的定长小数追加（TD-183 的 `csv_write` 热点：
/// 3700 s 轨迹 ~1.66M 行、每行 4 个 f64，`core::fmt` 的通用浮点格式化占大头）。
///
/// 等价性依据：Rust 定长小数格式化对精确二进制值做「四舍六入五成双」（half-to-even）。
/// 在 `|x| < 1e8` 且 `x*10^digits` 不贴近半整数时，`scaled.round_ties_even()` 与精确值
/// 舍入一致；贴近半整数（含负零、非有限值、大数）时退回 `core::fmt` 本身，保证不出现
/// 「乘积预先舍入成 .5」的偏差。`digits ∈ {3, 4}` 由调用方用 `scale = 10^digits` 指定。
/// 等价性由本文件测试 `fixed_formatter_matches_std` 抽样比对（含半整数边界与特殊值）。
fn push_fixed(out: &mut String, x: f64, digits: usize, scale: u64) {
    if !x.is_finite() || x.abs() >= 1.0e8 {
        write!(out, "{x:.digits$}").expect("write to String");
        return;
    }
    let scaled = x.abs() * scale as f64;
    let frac = scaled - scaled.floor();
    if (frac - 0.5).abs() <= scaled * 1.0e-12 + 1.0e-9 {
        write!(out, "{x:.digits$}").expect("write to String");
        return;
    }
    let neg = x.is_sign_negative();
    let n = scaled.round_ties_even() as u64;
    let ip = n / scale;
    let fp = n % scale;
    if neg {
        out.push('-');
    }
    push_u64(out, ip);
    if digits > 0 {
        out.push('.');
        let mut div = scale / 10;
        while div > 0 {
            out.push((b'0' + ((fp / div) % 10) as u8) as char);
            div /= 10;
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("用法: traj_diag <路网.xml> <end_time> <out.csv>");
        std::process::exit(2);
    }
    let net_path = &args[1];
    let end_time: f64 = args[2].parse().unwrap_or(3700.0);
    let out_path = &args[3];

    let net = load_network(std::path::Path::new(net_path)).expect("解析路网失败");
    let mut sim = Simulator::new(net, 0.1);
    let profiling = liikesim_rs::prof::enabled();
    if profiling {
        liikesim_rs::prof::reset();
    }
    let f = File::create(out_path).expect("创建输出失败");
    let mut w = BufWriter::with_capacity(1 << 20, f);
    writeln!(w, "sim_time,vehicle_id,x,y,speed,lane,edge,pos").unwrap();

    let steps = (end_time / sim.dt).round() as i64;
    let mut io_ns: u64 = 0;
    // 复用单行缓冲：旧实现对每行 `writeln!(BufWriter, ...)`，格式化宏对每个占位符
    // 各走一次 `io::Write::write_fmt` 的分段写入；这里先在 `String` 里拼好整行再一次
    // `write_all`（输出字节完全一致，G1 逐字节校验）。
    let mut line = String::with_capacity(128);
    for k in 1..=steps {
        sim.step();
        let t = sim.current_time();
        let t_str = format!("{t}");
        let io_t0 = profiling.then(std::time::Instant::now);
        let mut ids: Vec<&String> = sim.vehicles.keys().collect();
        ids.sort();
        for id in ids {
            let v = &sim.vehicles[id];
            let (x, y) = v.x_y(&sim.net);
            line.clear();
            line.push_str(&t_str);
            line.push(',');
            line.push_str(id);
            line.push(',');
            push_fixed(&mut line, x, 4, 10_000);
            line.push(',');
            push_fixed(&mut line, y, 4, 10_000);
            line.push(',');
            push_fixed(&mut line, v.speed, 4, 10_000);
            line.push(',');
            push_i32(&mut line, v.lane);
            line.push(',');
            push_i32(&mut line, v.edge);
            line.push(',');
            push_fixed(&mut line, v.pos, 3, 1_000);
            line.push('\n');
            w.write_all(line.as_bytes()).unwrap();
        }
        if let Some(t0) = io_t0 {
            io_ns += t0.elapsed().as_nanos() as u64;
        }
        if k % 6000 == 0 {
            writeln!(w).ok();
            w.flush().ok();
            eprintln!(
                "  t={t:.1} veh={} deferred={} spawn={:?}",
                sim.vehicle_count(),
                sim.deferred_total(),
                sim.spawn.per_road
            );
        }
    }
    w.flush().unwrap();
    if profiling {
        eprintln!("[profile] csv_write,{:.2},{}", io_ns as f64 / 1e6, steps);
        eprint!("{}", liikesim_rs::prof::report());
    }
    eprintln!("[stats] {:?}", sim.stats);
    eprintln!(
        "[spawn] peak_deferred={} per_road={:?}",
        sim.spawn.deferred_peak, sim.spawn.per_road
    );
    eprintln!("[done] -> {out_path}");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_formatter_matches_std() {
        let mut out = String::new();
        for x in [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            0.0,
            -0.0,
            -0.00001,
            0.00004,
            0.00005,
            -0.00005,
            1.23455,
            123456.78905,
            1.0e20,
        ] {
            for (digits, scale) in [(3usize, 1_000u64), (4, 10_000)] {
                out.clear();
                push_fixed(&mut out, x, digits, scale);
                assert_eq!(out, format!("{x:.digits$}"), "x={x:?}, digits={digits}");
            }
        }
        // 半整数边界 ±1 ulp（乘法预舍入最易出偏差的位置）
        for k in -5000i64..5000 {
            let base = (2 * k + 1) as f64 / 20_000.0;
            for x in [
                base,
                f64::from_bits(base.to_bits() + 1),
                f64::from_bits(base.to_bits() - 1),
                -base,
            ] {
                out.clear();
                push_fixed(&mut out, x, 4, 10_000);
                assert_eq!(out, format!("{x:.4}"), "x={x:?}");
            }
        }
        // 伪随机实数扫描
        let mut state = 0x1234_5678_9abc_def0u64;
        for _ in 0..200_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let x = (state as f64) / (u64::MAX as f64) * 20_000.0 - 10_000.0;
            for (digits, scale) in [(3usize, 1_000u64), (4, 10_000)] {
                out.clear();
                push_fixed(&mut out, x, digits, scale);
                assert_eq!(out, format!("{x:.digits$}"), "x={x:?}, digits={digits}");
            }
        }
        // 整数拼接
        for v in [0i32, 1, 9, 10, 123456789, -1, -42, i32::MIN, i32::MAX] {
            out.clear();
            push_i32(&mut out, v);
            assert_eq!(out, format!("{v}"));
        }
    }
}
