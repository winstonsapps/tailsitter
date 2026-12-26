#!/usr/bin/env python3
"""
Lightweight ArduPlane Tailsitter Mock Flight Controller for indoor testing.

Connects as a MAVLink client to mavlink-router (default: tcp:127.0.0.1:5760),
which automatically forwards telemetry & commands to BOTH:
  - QGroundControl over Tailscale (TCP <pi-tailnet>:5760 or UDP :14550)
  - fc-flash-server (:8085) on 127.0.0.1:14551

Supports:
  - Live QGC connection (HEARTBEAT, AUTOPILOT_VERSION, GPS, ATTITUDE, VFR_HUD, SYS_STATUS)
  - Live Params loaded from ../ardupilot/tailsitter_h743.param (PARAM_REQUEST_LIST + PARAM_SET)
  - Live Arm / Disarm (tests the :8085 armed safety interlock!)
  - Live Mode switching (QLOITER, QHOVER, FBWA, CRUISE, AUTO, QRTL, QLAND)
  - Live QGC Virtual Joystick / Gamepad control (MANUAL_CONTROL moves the aircraft on the map)

Usage on Pi 4 (while mavlink-router.service is running):
  python3 /opt/tailsitter-software/flight_server/mock_fc.py
  python3 /opt/tailsitter-software/flight_server/mock_fc.py --lat 50.0755 --lon 14.4378
"""

from __future__ import annotations

import argparse
import math
import os
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_PARAM_FILE = SCRIPT_DIR.parent / "ardupilot" / "tailsitter_h743.param"

# ArduPlane custom_mode IDs
MODES = {
    0: "MANUAL",
    5: "FBWA",
    7: "CRUISE",
    10: "AUTO",
    11: "RTL",
    15: "GUIDED",
    17: "QSTABILIZE",
    18: "QHOVER",
    19: "QLOITER",
    20: "QLAND",
    21: "QRTL",
}


def load_params(path: Path) -> dict[str, float]:
    params: dict[str, float] = {
        "SYSID_THISMAV": 1.0,
        "ARMING_CHECK": 0.0,
    }
    if not path.is_file():
        return params
    for raw in path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if not s or s.startswith("#") or "," not in s:
            continue
        k, v = s.split(",", 1)
        try:
            params[k.strip()[:16]] = float(v.strip())
        except ValueError:
            pass
    return params


def send_autopilot_version(mav) -> None:
    caps = (
        mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_COMMAND_INT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MAVLINK2
    )
    mav.autopilot_version_send(
        caps,
        (4 << 24) | (5 << 16) | (7 << 8) | 255,  # ArduPlane 4.5.7
        0, 0, 0,
        b"mockfc00", b"mockfc00", b"mockfc00",
        0, 0, 0,
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="Mock ArduPlane Tailsitter FC")
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760", help="MAVLink endpoint (default: tcp:127.0.0.1:5760)")
    ap.add_argument("--params", default=str(DEFAULT_PARAM_FILE), help="Path to .param file")
    ap.add_argument("--lat", type=float, default=50.0755, help="Starting latitude (deg)")
    ap.add_argument("--lon", type=float, default=14.4378, help="Starting longitude (deg)")
    ap.add_argument("--alt", type=float, default=230.0, help="Ground AMSL altitude (m)")
    args = ap.parse_args()

    params = load_params(Path(args.params))
    param_keys = sorted(params.keys())

    print(f"Connecting mock FC to {args.connect} ({len(params)} params loaded)...")
    conn = mavutil.mavlink_connection(
        args.connect,
        source_system=1,
        source_component=1,
    )
    mav = conn.mav

    # Aircraft state
    armed = False
    custom_mode = 19  # QLOITER
    lat = args.lat
    lon = args.lon
    rel_alt = 0.0
    roll = 0.0
    pitch = 0.0
    yaw = 0.0
    vx = 0.0  # m/s North
    vy = 0.0  # m/s East
    vz = 0.0  # m/s Down
    throttle = 0
    batt_mv = 11800
    last_manual_ts = 0.0
    joy_x = joy_y = joy_r = 0.0
    joy_z = 0.0

    t0 = time.monotonic()
    last_hb = 0.0
    last_telem = 0.0
    last_step = time.monotonic()

    print("Mock Tailsitter FC running. Ctrl+C to stop.")
    try:
        while True:
            now = time.monotonic()
            dt = min(0.1, max(0.001, now - last_step))
            last_step = now

            # 1. Drain incoming MAVLink messages
            while True:
                msg = conn.recv_match(blocking=False)
                if msg is None:
                    break
                mtype = msg.get_type()

                if mtype == "PARAM_REQUEST_LIST":
                    param_keys = sorted(params.keys())
                    total = len(param_keys)
                    for idx, name in enumerate(param_keys):
                        mav.param_value_send(
                            name.encode("ascii"),
                            float(params[name]),
                            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                            total,
                            idx,
                        )

                elif mtype == "PARAM_REQUEST_READ":
                    name = msg.param_id.rstrip("\x00")
                    if name in params:
                        idx = param_keys.index(name) if name in param_keys else 0
                        mav.param_value_send(
                            name.encode("ascii"),
                            float(params[name]),
                            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                            len(param_keys),
                            idx,
                        )

                elif mtype == "PARAM_SET":
                    name = msg.param_id.rstrip("\x00")
                    val = float(msg.param_value)
                    params[name] = val
                    if name not in param_keys:
                        param_keys = sorted(params.keys())
                    idx = param_keys.index(name)
                    print(f"[PARAM_SET] {name} = {val}")
                    mav.param_value_send(
                        name.encode("ascii"),
                        val,
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                        len(param_keys),
                        idx,
                    )

                elif mtype == "SET_MODE":
                    custom_mode = int(msg.custom_mode)
                    print(f"[MODE] -> {MODES.get(custom_mode, custom_mode)}")

                elif mtype == "COMMAND_LONG":
                    cmd = msg.command
                    result = mavutil.mavlink.MAV_RESULT_ACCEPTED

                    if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        armed = bool(round(msg.param1))
                        if not armed:
                            vx = vy = vz = 0.0
                            throttle = 0
                        print(f"[ARM] -> {'ARMED' if armed else 'DISARMED'}")

                    elif cmd == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                        custom_mode = int(msg.param2)
                        print(f"[MODE] -> {MODES.get(custom_mode, custom_mode)}")

                    elif cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                        armed = True
                        target_alt = max(5.0, float(msg.param7 or 15.0))
                        rel_alt = target_alt
                        print(f"[TAKEOFF] -> {rel_alt:.1f} m AGL")

                    elif cmd == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                        send_autopilot_version(mav)

                    elif cmd == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                        req_id = int(msg.param1)
                        if req_id == mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                            send_autopilot_version(mav)

                    mav.command_ack_send(cmd, result)

                elif mtype == "MANUAL_CONTROL":
                    # x: pitch (-1000..1000), y: roll (-1000..1000), z: throttle (0..1000), r: yaw (-1000..1000)
                    joy_x = max(-1.0, min(1.0, msg.x / 1000.0))
                    joy_y = max(-1.0, min(1.0, msg.y / 1000.0))
                    joy_z = max(0.0, min(1.0, msg.z / 1000.0))
                    joy_r = max(-1.0, min(1.0, msg.r / 1000.0))
                    last_manual_ts = now

                elif mtype == "MISSION_REQUEST_LIST":
                    mav.mission_count_send(msg.get_srcSystem(), msg.get_srcComponent(), 0)

                elif mtype == "MISSION_CLEAR_ALL":
                    mav.mission_ack_send(
                        msg.get_srcSystem(),
                        msg.get_srcComponent(),
                        mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    )

            # 2. Simple live kinematics when armed
            if armed:
                if now - last_manual_ts < 1.5:
                    # Live joystick / virtual joystick control
                    yaw = (yaw + joy_r * 1.6 * dt) % (2 * math.pi)
                    roll = joy_y * 0.45
                    pitch = -joy_x * 0.45
                    speed_fwd = joy_x * 14.0
                    speed_right = joy_y * 8.0
                    vx = speed_fwd * math.cos(yaw) - speed_right * math.sin(yaw)
                    vy = speed_fwd * math.sin(yaw) + speed_right * math.cos(yaw)
                    vz = -(joy_z - 0.5) * 6.0
                    throttle = int(joy_z * 100)
                else:
                    # Gentle hover / cruise idle
                    roll *= 0.9
                    pitch *= 0.9
                    if custom_mode in (7, 10):  # CRUISE / AUTO
                        vx = 12.0 * math.cos(yaw)
                        vy = 12.0 * math.sin(yaw)
                        vz = 0.0
                        throttle = 45
                    elif custom_mode in (20, 21):  # QLAND / QRTL
                        vx *= 0.85
                        vy *= 0.85
                        vz = 0.8 if rel_alt > 0.1 else 0.0
                        throttle = 35 if rel_alt > 0.1 else 0
                    else:
                        vx *= 0.85
                        vy *= 0.85
                        vz = 0.0
                        throttle = 40

                rel_alt = max(0.0, rel_alt - vz * dt)
                lat += (vx * dt) / 111320.0
                lon += (vy * dt) / (111320.0 * max(0.1, math.cos(math.radians(lat))))
                if rel_alt <= 0.0 and custom_mode in (20, 21):
                    armed = False
                    throttle = 0
            else:
                roll *= 0.8
                pitch *= 0.8
                vx = vy = vz = 0.0
                throttle = 0

            boot_ms = int((now - t0) * 1000)
            gs = math.hypot(vx, vy)

            # 3. 1 Hz Heartbeat + Sys Status
            if now - last_hb >= 1.0:
                last_hb = now
                base_mode = (
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
                )
                if armed:
                    base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                mav.heartbeat_send(
                    getattr(mavutil.mavlink, "MAV_TYPE_VTOL_TAILSITTER", 23),
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode,
                    custom_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE if armed else mavutil.mavlink.MAV_STATE_STANDBY,
                )
                mav.sys_status_send(
                    0, 0, 0, 120, batt_mv, 850 if armed else 120, 82, 0, 0, 0, 0, 0, 0
                )

            # 4. 5 Hz Attitude, GPS, Position, VFR HUD
            if now - last_telem >= 0.2:
                last_telem = now
                mav.attitude_send(boot_ms, roll, pitch, yaw, 0.0, 0.0, 0.0)
                mav.gps_raw_int_send(
                    boot_ms * 1000,
                    3,  # 3D fix
                    int(lat * 1e7),
                    int(lon * 1e7),
                    int((args.alt + rel_alt) * 1000),
                    90, 110,
                    int(gs * 100),
                    int(math.degrees(yaw) % 360 * 100),
                    14,  # 14 sats
                )
                mav.global_position_int_send(
                    boot_ms,
                    int(lat * 1e7),
                    int(lon * 1e7),
                    int((args.alt + rel_alt) * 1000),
                    int(rel_alt * 1000),
                    int(vx * 100),
                    int(vy * 100),
                    int(vz * 100),
                    int(math.degrees(yaw) % 360 * 100),
                )
                mav.vfr_hud_send(
                    gs, gs, int(math.degrees(yaw) % 360), throttle, rel_alt, -vz
                )

            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\nMock FC stopped.")


if __name__ == "__main__":
    main()
