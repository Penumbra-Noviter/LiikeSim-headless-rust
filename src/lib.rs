//! liikesim-rs 库入口：路网解析 + 仿真内核 + socket 兼容层

pub mod detector;
pub mod detector_api;
pub mod geom;
mod halt;
pub mod java_number;
pub mod lane_api;
pub mod lane_state;
pub mod legacy_api;
pub mod network;
pub mod nmv_api;
pub mod obstacle;
pub mod obstacle_api;
pub mod people;
pub mod people_api;
pub mod proto_util;
pub mod prof;
pub mod protocol;
pub mod queue_stat;
pub mod result;
pub mod result_api;
pub mod road_api;
pub mod server;
pub mod server_state;
pub mod signal;
pub mod signal_api;
pub mod sim;
pub mod vehicle_api;
