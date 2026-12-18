//! 协议命令表的**读写效果类型**与唯一分派查找（批次 130 / T-130A）。
//!
//! 8 个实体族（vehicle/signal/road/lane/detector/obstacle/people/nmv）的 `COMMANDS`
//! 表统一用 [`CommandHandler`] 表达读/写效果：
//! - [`CommandHandler::Read`] 的 handler 只拿 `&Simulator` ⇒ 只读命令**在类型层面**
//!   拿不到写内核的入口，不再需要为了适配统一 `Handler` 签名而套一层 `&mut Simulator`
//!   的合成包装；
//! - [`CommandHandler::Write`] 的 handler 拿 `&mut Simulator`（既有写命令语义不变）。
//!
//! 各族的公开 `dispatch(func, params, sim)` 签名、命令名集合、响应文本逐字不变；本模块
//! 只承接它们共同的「按命令名查表 → 按效果调用」查找体。`result_api` / `legacy_api`
//! 的参数签名不同（`ResultRecorder`/`ServerState`），保留各自表与入口，不在此抽象。
//!
//! 为什么独立成模块而不是塞进 `protocol.rs`：`protocol` 依赖各族（`Family::entry` 调
//! `*_api::dispatch`）；各族若反过来 import `protocol` 会形成方向倒置。放在协议层之下、
//! 各族之上的共享工具模块，依赖方向仍是 `api → command_table → sim`。

use serde_json::Value;

use crate::sim::Simulator;

/// 只读命令 handler：只拿 `&Simulator`，类型上禁止写内核状态。
pub(crate) type ReadHandler = fn(&Value, &Simulator) -> String;

/// 写命令 handler：拿 `&mut Simulator`（与既有写命令签名一致）。
pub(crate) type WriteHandler = fn(&Value, &mut Simulator) -> String;

/// 一条命令的效果类型：读或写。
#[derive(Clone, Copy)]
pub(crate) enum CommandHandler {
    /// 只读命令：实现只接收 `&Simulator`。
    Read(ReadHandler),
    /// 可写命令：实现接收 `&mut Simulator`。
    Write(WriteHandler),
}

/// 按命令名查表并按效果分派；不认领返回 `None`（各族入口交回既有兜底串）。
///
/// 查找仍是一次线性扫描（与旧逐族 `find` 同量级、零分配）；表由各族以
/// `pub(crate) const COMMANDS: &[(&str, CommandHandler)]` 声明。
pub(crate) fn dispatch(
    table: &[(&str, CommandHandler)],
    func: &str,
    params: &Value,
    sim: &mut Simulator,
) -> Option<String> {
    let (_, handler) = table.iter().find(|(name, _)| *name == func)?;
    Some(match handler {
        CommandHandler::Read(handler) => handler(params, sim),
        CommandHandler::Write(handler) => handler(params, sim),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::Network;
    use serde_json::json;

    fn read_handler(params: &Value, sim: &Simulator) -> String {
        format!(
            "read:{}:{}",
            sim.vehicle_count(),
            params.get("x").and_then(Value::as_i64).unwrap_or(-1)
        )
    }

    fn write_handler(params: &Value, sim: &mut Simulator) -> String {
        let before = sim.vehicle_count();
        let removed = sim.remove_vehicle("ghost");
        format!(
            "write:{}:{}:{}",
            before,
            removed,
            params.get("x").and_then(Value::as_i64).unwrap_or(-1)
        )
    }

    static TABLE: &[(&str, CommandHandler)] = &[
        ("read", CommandHandler::Read(read_handler)),
        ("write", CommandHandler::Write(write_handler)),
    ];

    #[test]
    fn dispatch_selects_effect_variant_and_returns_none_for_unknown() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        let params = json!({"x": 7});
        assert_eq!(
            dispatch(TABLE, "read", &params, &mut sim).as_deref(),
            Some("read:0:7"),
            "Read 变体只拿 &Simulator"
        );
        assert_eq!(
            dispatch(TABLE, "write", &params, &mut sim).as_deref(),
            Some("write:0:false:7"),
            "Write 变体拿 &mut Simulator"
        );
        assert_eq!(dispatch(TABLE, "missing", &params, &mut sim), None);
    }
}
