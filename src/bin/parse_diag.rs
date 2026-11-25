//! 解析诊断：加载真实路网并打印解析结果。

use liikesim_rs::network::load_network;

fn main() {
    let path = std::path::Path::new(
        r"D:\Desktop\ai-course\高速公路_RSU_学生版（本科）\训练程序\roadNet\ramp_merge_2_zadao.xml",
    );
    match load_network(path) {
        Ok(net) => {
            println!("路网解析成功！");
            println!("  roads    : {}", net.roads.len());
            for (edge, road) in &net.roads {
                println!("    road {edge}: len={:.2} lanes={} speed={:.2} points={}",
                    road.length, road.lane_num, road.speed_limit, road.points.len());
            }
            println!("  connectors: {}", net.connectors.len());
            for c in &net.connectors {
                println!("    {}:{} -> {}:{} (node {})", c.from_edge, c.from_lane, c.to_edge, c.to_lane, c.node_id);
            }
            println!("  car inputs: {}", net.car_inputs.len());
            for ci in &net.car_inputs {
                println!("    road {}: [{:.0}, {:.0}] vol={:.0} veh/h", ci.road_no, ci.start_time, ci.end_time, ci.volume);
            }
            println!("  edge_order: {:?}", net.edge_order);
            if let Some(rsu) = &net.rsu {
                println!("  rsu: {} @ ({:.2}, {:.2}) r={:.1} road={}", rsu.name, rsu.x, rsu.y, rsu.radius, rsu.road_no);
            } else {
                println!("  rsu: None");
            }
        }
        Err(e) => {
            eprintln!("解析失败: {e}");
            std::process::exit(1);
        }
    }
}