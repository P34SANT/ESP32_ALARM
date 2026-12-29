#!/usr/bin/env python3
"""
Flash any ESP32-CAM build directory (e.g., cam_node/build) over single USB
through the Main ESP32 (radar_hub) without resetting the Main ESP32.
"""

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flash_and_verify as fv  # reuses proven SLIP / ROM flasher


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM29")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--build-dir", default=str(Path(__file__).resolve().parent.parent / "cam_node" / "build"))
    parser.add_argument("--app-bin", default="cam_node.bin")
    args = parser.parse_args()

    bdir = Path(args.build_dir)
    boot_bin = bdir / "bootloader" / "bootloader.bin"
    part_bin = bdir / "partition_table" / "partition-table.bin"
    app_bin = bdir / args.app_bin

    for p in (boot_bin, part_bin, app_bin):
        if not p.exists():
            print(f"ERROR: Missing {p}", file=sys.stderr)
            return 2

    bridge = fv.MainBridge(args.port, args.baud)
    try:
        print("1. PING:", bridge.cmd_json("PING", "PONG", timeout=5.0))
        print("2. CAM_BOOT_ENTER:", bridge.cmd_json("CAM_BOOT_ENTER", "CAM_BOOT", timeout=10.0))
        bridge.rom_sync(tries=6)
        r1 = bridge.rom_read_reg(fv.EFUSE_BLK0_RDATA1)
        r2 = bridge.rom_read_reg(fv.EFUSE_BLK0_RDATA2)
        mac = f"{(r2>>8)&0xFF:02X}:{r2&0xFF:02X}:{(r1>>24)&0xFF:02X}:{(r1>>16)&0xFF:02X}:{(r1>>8)&0xFF:02X}:{r1&0xFF:02X}"
        print(f"   ROM SYNC OK! CAM MAC = {mac}")

        import struct
        bridge.rom_cmd(fv.CMD_SPI_ATTACH, b"\x00" * 8, 0, timeout_ms=2000)
        params = struct.pack("<IIIIII", 0, 4 * 1024 * 1024, 64 * 1024, 4 * 1024, 256, 0xFFFF)
        bridge.rom_cmd(fv.CMD_SPI_SET_PARAM, params, 0, timeout_ms=2000)

        bridge.rom_flash_image("bootloader.bin",      0x01000, boot_bin.read_bytes())
        bridge.rom_flash_image("partition-table.bin", 0x08000, part_bin.read_bytes())
        bridge.rom_flash_image(args.app_bin,          0x10000, app_bin.read_bytes())
        bridge.rom_cmd(fv.CMD_FLASH_END, struct.pack("<I", 1), 0, timeout_ms=2000)

        print("3. CAM_BOOT_EXIT:", bridge.cmd_json("CAM_BOOT_EXIT", "CAM_EXIT", timeout=10.0))
        time.sleep(0.8)
        print("4. STATUS:", bridge.cmd_json("STATUS", "STATUS", timeout=6.0))
        return 0
    finally:
        bridge.close()


if __name__ == "__main__":
    raise SystemExit(main())
