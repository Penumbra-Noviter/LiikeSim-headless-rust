//! 轨迹导出诊断：跑满仿真时长，逐 0.1 s 输出每车 (t, id, x, y, speed, lane, edge)。
//!
//! 目的：与 `tools/orig_traj.py` 抓到的**原版真实轨迹**做逐车级对照。
//! 用法：`traj_diag <路网.xml> <end_time> <out.csv>`

use std::fs::File;
use std::io::{BufWriter, Write};

use liikesim_rs::network::load_network;
use liikesim_rs::sim::Simulator;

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
    for k in 1..=steps {
        sim.step();
        let t = sim.current_time();
        let io_t0 = profiling.then(std::time::Instant::now);
        let mut ids: Vec<&String> = sim.vehicles.keys().collect();
        ids.sort();
        for id in ids {
            let v = &sim.vehicles[id];
            let (x, y) = v.x_y(&sim.net);
            writeln!(w, "{t},{id},{x:.4},{y:.4},{:.4},{},{},{:.3}", v.speed, v.lane, v.edge, v.pos).unwrap();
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
