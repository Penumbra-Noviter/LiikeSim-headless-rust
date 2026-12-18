//! 仿真内核诊断：加载路网、步进 N 步，打印车辆数与时间。

use liikesim_rs::network::load_network;
use liikesim_rs::sim::Simulator;

fn main() {
    let path = std::path::Path::new(
        r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao.xml",
    );
    let net = load_network(path).expect("load net");
    let mut sim = Simulator::new(net, 0.1);
    println!("car_inputs = {}", sim.net().car_inputs.len());
    for ci in &sim.net().car_inputs {
        println!("  road {} vol {} [{}, {}]", ci.road_no, ci.volume, ci.start_time, ci.end_time);
    }
    for step in 1..=500 {
        sim.step();
        if step % 50 == 0 {
            println!("t={:.1}  vehicles={}", sim.time(), sim.vehicle_count());
        }
    }
    println!("final t={:.1} vehicles={}", sim.time(), sim.vehicle_count());
}