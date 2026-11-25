"""生成不同 socket 端口的 simapp-socket.jar 副本，用于并行跑原版对照。

背景：`AppLauncher.main` 里写死 `socketServer.startServer(7000)`，
字节码是 `sipush 7000`（0x11 0x1B 0x58）。改端口只需替换这三个字节，
class 文件长度/结构不变，其余条目逐字节保持原样。

用法：
    python make_port_variants.py --src D:\\Desktop\\ai-course\\simapp-socket.jar \\
        --out-dir runs\\orig_dist\\jars --ports 7001 7002 7003

输出的每个 jar 会在 out-dir 下命名 `simapp-socket-<port>.jar`。
脚本会校验：① 只有一个 sipush 7000 命中；② 除该条目外所有条目 CRC 与原 jar 一致。
"""
from __future__ import annotations

import argparse
import shutil
import sys
import zipfile
from pathlib import Path

ENTRY = "BOOT-INF/classes/com/nj/simapp/runner/AppLauncher.class"
DEFAULT_PORT = 7000
SIPUSH = 0x11


def sipush_bytes(port: int) -> bytes:
    """把端口编码成 sipush 指令的三个字节（big-endian 有符号 16 位）。"""
    if not 0 <= port <= 32767:
        raise ValueError(f"端口超出 sipush 可表示范围: {port}")
    return bytes([SIPUSH, (port >> 8) & 0xFF, port & 0xFF])


def patch_class(data: bytes, port: int) -> bytes:
    """把 class 里唯一的 sipush 7000 换成目标端口。"""
    old = sipush_bytes(DEFAULT_PORT)
    new = sipush_bytes(port)
    hits = []
    i = 0
    while True:
        i = data.find(old, i)
        if i < 0:
            break
        hits.append(i)
        i += 1
    if len(hits) != 1:
        raise RuntimeError(f"期望恰好 1 处 sipush {DEFAULT_PORT}，实际 {len(hits)} 处: {hits}")
    pos = hits[0]
    return data[:pos] + new + data[pos + len(old):]


def build_variant(src: Path, dst: Path, port: int) -> None:
    """复制整个 jar，只替换 AppLauncher.class 的端口常量。"""
    with zipfile.ZipFile(src) as zin:
        patched = patch_class(zin.read(ENTRY), port)
        with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zout:
            for item in zin.infolist():
                data = patched if item.filename == ENTRY else zin.read(item.filename)
                zout.writestr(item, data)


def verify(src: Path, dst: Path, port: int) -> None:
    """逐条目校验：只有 ENTRY 变了，且新端口字节确实写进去了。"""
    with zipfile.ZipFile(src) as zin, zipfile.ZipFile(dst) as zout:
        names_in = set(zin.namelist())
        names_out = set(zout.namelist())
        if names_in != names_out:
            raise RuntimeError(f"条目集合不一致：多 {names_out - names_in} / 少 {names_in - names_out}")
        changed = [n for n in sorted(names_in) if zin.read(n) != zout.read(n)]
        if changed != [ENTRY]:
            raise RuntimeError(f"改动条目应只有 {ENTRY}，实际 {changed}")
        if sipush_bytes(port) not in zout.read(ENTRY):
            raise RuntimeError("新端口字节未写入")
    print(f"  ok: {dst.name} -> {port}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--ports", nargs="+", type=int, required=True)
    args = ap.parse_args()
    src = Path(args.src).resolve()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for port in args.ports:
        if port == DEFAULT_PORT:
            raise SystemExit(f"端口 {port} 与原版相同，无需变体")
        dst = out_dir / f"simapp-socket-{port}.jar"
        print(f"生成 {dst.name} ...")
        build_variant(src, dst, port)
        verify(src, dst, port)
    print("完成。原 jar 未被修改。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
