#!/usr/bin/env python3
"""
Single-USB Hardware Auto-Discovery, Unattended ESP32-CAM ROM Flasher, and
Full-System Verification Orchestrator.

Opens Main ESP32 COM port with DTR=False, RTS=False so the Main ESP32 is
never reset out of bridge/verifier mode.
"""

import argparse
import json
import struct
import sys
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
CAM_BUILD = ROOT / "hw_verify_cam" / "build"

# ESP32 ROM Bootloader Commands
CMD_FLASH_BEGIN   = 0x02
CMD_FLASH_DATA    = 0x03
CMD_FLASH_END     = 0x04
CMD_SYNC          = 0x08
CMD_READ_REG      = 0x0A
CMD_SPI_SET_PARAM = 0x0B
CMD_SPI_ATTACH    = 0x0D

EFUSE_BLK0_RDATA1 = 0x3FF5A004  # MAC low 32 bits
EFUSE_BLK0_RDATA2 = 0x3FF5A008  # MAC high 16 bits

BLOCK_SIZE = 1024


def slip_encode(payload: bytes) -> bytes:
    out = bytearray([0xC0])
    for b in payload:
        if b == 0xC0:
            out.extend([0xDB, 0xDC])
        elif b == 0xDB:
            out.extend([0xDB, 0xDD])
        else:
            out.append(b)
    out.append(0xC0)
    return bytes(out)


def slip_decode(frame: bytes) -> bytes:
    if len(frame) < 2 or frame[0] != 0xC0 or frame[-1] != 0xC0:
        raise ValueError(f"Invalid SLIP frame ({len(frame)} bytes)")
    out = bytearray()
    i = 1
    end = len(frame) - 1
    while i < end:
        b = frame[i]
        if b == 0xDB:
            i += 1
            if i >= end:
                raise ValueError("Truncated SLIP escape")
            if frame[i] == 0xDC:
                out.append(0xC0)
            elif frame[i] == 0xDD:
                out.append(0xDB)
            else:
                raise ValueError(f"Bad SLIP escape 0x{frame[i]:02X}")
        else:
            out.append(b)
        i += 1
    return bytes(out)


def xor_checksum(data: bytes) -> int:
    chk = 0xEF
    for b in data:
        chk ^= b
    return chk


class MainBridge:
    def __init__(self, port: str, baud: int = 921600):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.2
        self.ser.write_timeout = 2.0
        # CRITICAL: avoid toggling DTR/RTS which resets Main ESP32
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def cmd(self, line: str, expect_prefix: str, timeout: float = 10.0) -> str:
        self.ser.reset_input_buffer()
        payload = (line + "\n").encode("ascii")
        if len(payload) > 128:
            for i in range(0, len(payload), 64):
                self.ser.write(payload[i:i + 64])
                self.ser.flush()
                if i + 64 < len(payload):
                    time.sleep(0.0015)
        else:
            self.ser.write(payload)
            self.ser.flush()
        deadline = time.time() + timeout
        seen = []
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            txt = raw.decode("utf-8", errors="ignore").strip()
            if not txt:
                continue
            if txt.startswith(expect_prefix):
                return txt
            if txt.startswith("@ERR ") or txt.startswith("@SLIP_ERR "):
                return txt
            if len(seen) < 5:
                seen.append(txt[:120])
        extra = f" (seen={seen})" if seen else ""
        raise TimeoutError(f"Timeout waiting for {expect_prefix} after '{line[:40]}'{extra}")

    def cmd_json(self, line: str, tag: str, timeout: float = 12.0) -> dict:
        prefix = f"@{tag} "
        resp = self.cmd(line, prefix, timeout=timeout)
        if not resp.startswith(prefix):
            raise RuntimeError(f"Unexpected reply to {line}: {resp}")
        return json.loads(resp[len(prefix):])

    def rom_cmd(self, op: int, data: bytes, checksum: int = 0, timeout_ms: int = 1500):
        pkt = struct.pack("<BBHI", 0x00, op, len(data), checksum) + data
        encoded = slip_encode(pkt)
        hex_tx = encoded.hex().upper()
        resp = None
        for attempt in range(1, 4):
            try:
                resp = self.cmd(f"SLIP {timeout_ms} {hex_tx}", "@SLIP ", timeout=timeout_ms / 1000.0 + 3.0)
                if resp.startswith("@SLIP_ERR bad_hex"):
                    if attempt < 3:
                        print(f"    [RETRY {attempt}/3] SLIP op 0x{op:02X} got {resp}, flushing line buffer", flush=True)
                        self.ser.write(b"\n")
                        self.ser.flush()
                        time.sleep(0.15)
                        self.ser.reset_input_buffer()
                        continue
                break
            except TimeoutError as exc:
                if attempt >= 3:
                    raise
                print(f"    [RETRY {attempt}/3] SLIP op 0x{op:02X} timeout ({exc}), flushing line buffer", flush=True)
                self.ser.write(b"\n")
                self.ser.flush()
                time.sleep(0.15)
                self.ser.reset_input_buffer()
        if resp is None or not resp.startswith("@SLIP "):
            raise RuntimeError(f"SLIP op 0x{op:02X} failed: {resp}")
        raw_rx = bytes.fromhex(resp[6:].strip())
        dec = slip_decode(raw_rx)
        if len(dec) < 10:
            raise RuntimeError(f"Short ROM response ({len(dec)}B) for op 0x{op:02X}")
        direction, resp_op, size, value = struct.unpack_from("<BBHI", dec, 0)
        body = dec[8:8 + size]
        if direction != 0x01 or resp_op != op:
            raise RuntimeError(f"Mismatch ROM hdr dir={direction} op=0x{resp_op:02X} (exp 0x{op:02X})")
        # ESP32 ROM bootloader status is last 2 bytes of body
        if len(body) >= 2:
            status, error = body[-2], body[-1]
            if status != 0:
                raise RuntimeError(f"ROM op 0x{op:02X} error status={status} code=0x{error:02X}")
        return value, body

    def rom_sync(self, tries: int = 6):
        sync_payload = b"\x07\x07\x12\x20" + (b"\x55" * 32)
        last_err = None
        for attempt in range(tries):
            try:
                self.rom_cmd(CMD_SYNC, sync_payload, 0, timeout_ms=400)
                time.sleep(0.12)  # let remaining 7 ROM SYNC replies drain
                return
            except Exception as exc:
                last_err = exc
                time.sleep(0.1)
        raise RuntimeError(f"ROM SYNC failed after {tries} attempts: {last_err}")

    def rom_read_reg(self, addr: int) -> int:
        val, _ = self.rom_cmd(CMD_READ_REG, struct.pack("<I", addr), 0, timeout_ms=800)
        return val

    def rom_flash_image(self, label: str, offset: int, image: bytes):
        total_len = len(image)
        num_blocks = (total_len + BLOCK_SIZE - 1) // BLOCK_SIZE
        erase_size = num_blocks * BLOCK_SIZE
        print(f"  [FLASH] {label}: {total_len} bytes ({num_blocks} blocks) @ 0x{offset:05X}", flush=True)

        begin_data = struct.pack("<IIII", erase_size, num_blocks, BLOCK_SIZE, offset)
        self.rom_cmd(CMD_FLASH_BEGIN, begin_data, 0, timeout_ms=15000)

        t0 = time.time()
        for seq in range(num_blocks):
            chunk = image[seq * BLOCK_SIZE:(seq + 1) * BLOCK_SIZE]
            if len(chunk) < BLOCK_SIZE:
                chunk = chunk + (b"\xFF" * (BLOCK_SIZE - len(chunk)))
            chk = xor_checksum(chunk)
            hdr = struct.pack("<IIII", BLOCK_SIZE, seq, 0, 0)
            self.rom_cmd(CMD_FLASH_DATA, hdr + chunk, chk, timeout_ms=3000)
            if (seq + 1) % 32 == 0 or (seq + 1) == num_blocks:
                pct = ((seq + 1) * 100) // num_blocks
                print(f"    {pct:3d}% ({seq + 1}/{num_blocks})", flush=True)
        print(f"    Done in {time.time() - t0:.1f}s", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM29")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--skip-flash", action="store_true")
    args = parser.parse_args()

    boot_bin = CAM_BUILD / "bootloader" / "bootloader.bin"
    part_bin = CAM_BUILD / "partition_table" / "partition-table.bin"
    app_bin  = CAM_BUILD / "hw_verify_cam.bin"

    if not args.skip_flash:
        for p in (boot_bin, part_bin, app_bin):
            if not p.exists():
                print(f"ERROR: Missing CAM binary: {p}", file=sys.stderr)
                return 2

    bridge = MainBridge(args.port, args.baud)
    report = {}
    try:
        print("=== 1. MAIN ESP32 PING & PASSIVE PIN PROBE ===")
        pong = bridge.cmd_json("PING", "PONG", timeout=5.0)
        print("  PING:", json.dumps(pong))
        report["main"] = pong

        pins = bridge.cmd_json("PROBE_PINS", "PINS", timeout=8.0)
        print("  ADC2 (SIM800C D14/D27):", json.dumps(pins["adc2"]))
        print("  Key Pins [float, pu, pd]:", {k: pins["pins"].get(k) for k in ("4", "26", "33", "18", "19", "21", "5", "14", "27", "16", "17")})
        report["pins"] = pins

        print("\n=== 2. HLK-LD2450 AUTO-SCAN (UART2 @ 256000) ===")
        ld = bridge.cmd_json("SCAN_LD2450", "LD2450", timeout=25.0)
        print("  LD2450:", json.dumps(ld))
        report["ld2450"] = ld

        print("\n=== 3. SIM800C (HW-537) AUTO-PROBE (UART1 D14/D27) ===")
        sim = bridge.cmd_json("PROBE_SIM800", "SIM800", timeout=45.0)
        print("  SIM800C:", json.dumps(sim))
        report["sim800"] = sim

        print("\n=== 4. ESP32-CAM DOWNLOAD ENTRY (OPEN-DRAIN D4/D33/D26 + TRI-STATE SPI) ===")
        boot = bridge.cmd_json("CAM_BOOT_ENTER", "CAM_BOOT", timeout=10.0)
        print("  CAM_BOOT:", json.dumps(boot))
        report["cam_boot"] = boot

        print("  Syncing with ESP32-CAM ROM Bootloader over GPIO16/17...")
        bridge.rom_sync(tries=6)
        r1 = bridge.rom_read_reg(EFUSE_BLK0_RDATA1)
        r2 = bridge.rom_read_reg(EFUSE_BLK0_RDATA2)
        cam_mac = f"{(r2 >> 8) & 0xFF:02X}:{r2 & 0xFF:02X}:{(r1 >> 24) & 0xFF:02X}:{(r1 >> 16) & 0xFF:02X}:{(r1 >> 8) & 0xFF:02X}:{r1 & 0xFF:02X}"
        print(f"  CAM ROM SYNC OK! eFuse MAC = {cam_mac}")
        report["cam_rom_mac"] = cam_mac

        if not args.skip_flash:
            print("\n=== 5. SINGLE-USB FLASHING ESP32-CAM (NO MAIN RESET) ===")
            bridge.rom_cmd(CMD_SPI_ATTACH, b"\x00" * 8, 0, timeout_ms=2000)
            spi_params = struct.pack("<IIIIII", 0, 4 * 1024 * 1024, 64 * 1024, 4 * 1024, 256, 0xFFFF)
            bridge.rom_cmd(CMD_SPI_SET_PARAM, spi_params, 0, timeout_ms=2000)

            bridge.rom_flash_image("bootloader.bin",      0x01000, boot_bin.read_bytes())
            bridge.rom_flash_image("partition-table.bin", 0x08000, part_bin.read_bytes())
            bridge.rom_flash_image("hw_verify_cam.bin",   0x10000, app_bin.read_bytes())
            bridge.rom_cmd(CMD_FLASH_END, struct.pack("<I", 1), 0, timeout_ms=2000)
            report["cam_flashed"] = True

        print("\n=== 6. RETURN-TO-RUNTIME & AUTO-DETECT SPI WIRE MAP ===")
        exit_info = bridge.cmd_json("CAM_BOOT_EXIT", "CAM_EXIT", timeout=10.0)
        print("  CAM_EXIT:", json.dumps(exit_info))
        report["cam_exit"] = exit_info

        time.sleep(0.25)
        print("\n=== 7. VERIFY ESP32-CAM SPI + PSRAM + OV2640 ===")
        spi_info = bridge.cmd_json("TEST_CAM_SPI", "CAM_SPI", timeout=10.0)
        print("  CAM_SPI:", json.dumps(spi_info))
        report["cam_spi"] = spi_info

        print("\n=== 8. VERIFY CONCURRENT OPERATION (SPI3 + UART1 + UART2) ===")
        conc = bridge.cmd_json("TEST_CONCURRENT", "CONCURRENT", timeout=10.0)
        print("  CONCURRENT:", json.dumps(conc))
        report["concurrent"] = conc

        print("\n=== FULL JSON REPORT ===")
        print(json.dumps(report, indent=2))
        return 0
    finally:
        bridge.close()


if __name__ == "__main__":
    raise SystemExit(main())
