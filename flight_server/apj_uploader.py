#!/usr/bin/env python3
"""Minimal ArduPilot .apj USB bootloader flasher (standard PX4/ArduPilot bl_protocol).
Verifies JSON/zlib payload BEFORE touching the flight controller.
"""
import base64
import json
import struct
import sys
import time
import zlib
from pathlib import Path

import serial

# PX4 / ArduPilot bootloader protocol opcodes
INSYNC = 0x12
EOC = 0x20
OK = 0x10
FAILED = 0x11
INVALID = 0x13
GET_SYNC = 0x21
GET_DEVICE = 0x22
CHIP_ERASE = 0x23
PROG_MULTI = 0x27
GET_CRC = 0x29
REBOOT = 0x30
INFO_BL_REV = 1
INFO_BOARD_ID = 2
INFO_FLASH_SIZE = 4


def load_apj(path: Path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if "image" not in data or "board_id" not in data:
        raise ValueError("Invalid .apj file (missing 'image' or 'board_id')")
    img = zlib.decompress(base64.b64decode(data["image"]))
    # Pad to 4-byte boundary with 0xFF
    while len(img) % 4 != 0:
        img += b"\xff"
    return int(data["board_id"]), img


def crc32_pad(img: bytes, flash_size: int) -> int:
    crc = zlib.crc32(img)
    pad_len = flash_size - len(img)
    if pad_len > 0:
        ff = b"\xff" * 4096
        while pad_len > 0:
            n = min(pad_len, len(ff))
            crc = zlib.crc32(ff[:n], crc)
            pad_len -= n
    return crc & 0xFFFFFFFF


def trigger_mavlink_bootloader(port: str, log):
    """Send MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1=3: reboot into bootloader)."""
    try:
        from pymavlink import mavutil
        log(f"Sending MAVLink reboot-to-bootloader on {port}...")
        m = mavutil.mavlink_connection(port, baud=115200)
        m.wait_heartbeat(timeout=4)
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            0, 3, 0, 0, 0, 0, 0, 0,
        )
        time.sleep(0.5)
        m.close()
    except Exception as e:
        log(f"MAVLink reboot notice (may already be in bootloader): {e}")


def wait_for_port(ports, timeout_s=15.0):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        for p in ports:
            if Path(p).exists():
                return p
        time.sleep(0.25)
    raise RuntimeError(f"Bootloader serial port did not appear in {timeout_s}s")


def flash_apj(apj_path: Path, ports=("/dev/ttyACM0", "/dev/ttyACM1"), log=print):
    board_id, img = load_apj(apj_path)
    log(f"Verified .apj: board_id={board_id}, image={len(img):,} bytes")

    # If port exists, request reboot into bootloader
    for p in ports:
        if Path(p).exists():
            trigger_mavlink_bootloader(p, log)
            break

    time.sleep(1.5)
    port = wait_for_port(ports, timeout_s=15.0)
    log(f"Connecting to bootloader on {port}...")

    s = serial.Serial(port, 115200, timeout=2.0, write_timeout=2.0)
    try:
        def send(b: bytes):
            s.write(b)
            s.flush()

        def recv(n: int) -> bytes:
            out = s.read(n)
            if len(out) != n:
                raise RuntimeError(f"Short read ({len(out)}/{n} bytes)")
            return out

        def get_sync():
            r = recv(2)
            if r[0] != INSYNC or r[1] != OK:
                raise RuntimeError(f"Unexpected bootloader reply: {r.hex()}")

        # Sync
        synced = False
        for _ in range(10):
            s.reset_input_buffer()
            send(bytes([GET_SYNC, EOC]))
            try:
                get_sync()
                synced = True
                break
            except Exception:
                time.sleep(0.3)
        if not synced:
            raise RuntimeError("Could not sync with ArduPilot USB bootloader")

        def get_info(param: int) -> int:
            send(bytes([GET_DEVICE, param, EOC]))
            val = struct.unpack("<I", recv(4))[0]
            get_sync()
            return val

        bl_rev = get_info(INFO_BL_REV)
        dev_board_id = get_info(INFO_BOARD_ID)
        flash_size = get_info(INFO_FLASH_SIZE)
        log(f"Bootloader rev={bl_rev}, board_id={dev_board_id}, flash={flash_size:,} B")

        if dev_board_id != board_id:
            raise RuntimeError(f"Board ID mismatch! Firmware={board_id}, FC={dev_board_id}")
        if len(img) > flash_size:
            raise RuntimeError(f"Image ({len(img)}) exceeds flash ({flash_size})")

        log("Erasing flash (takes ~5-15s)...")
        s.timeout = 25.0
        send(bytes([CHIP_ERASE, EOC]))
        get_sync()
        s.timeout = 3.0

        log("Programming firmware...")
        chunk_sz = 252
        last_pct = -1
        for off in range(0, len(img), chunk_sz):
            blk = img[off : off + chunk_sz]
            send(bytes([PROG_MULTI, len(blk)]) + blk + bytes([EOC]))
            get_sync()
            pct = int(100 * (off + len(blk)) / len(img))
            if pct >= last_pct + 10:
                log(f"  flashed {pct}% ({off + len(blk):,}/{len(img):,} B)")
                last_pct = pct

        log("Verifying flash CRC32...")
        s.timeout = 10.0
        send(bytes([GET_CRC, EOC]))
        dev_crc = struct.unpack("<I", recv(4))[0]
        get_sync()
        exp_crc = crc32_pad(img, flash_size)
        if dev_crc != exp_crc:
            raise RuntimeError(f"CRC mismatch! device={dev_crc:#x} != expected={exp_crc:#x}")

        log("CRC OK! Rebooting flight controller...")
        send(bytes([REBOOT, EOC]))
        time.sleep(0.5)
        log("Flash complete!")
    finally:
        s.close()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: apj_uploader.py <firmware.apj>")
        sys.exit(1)
    flash_apj(Path(sys.argv[1]))
