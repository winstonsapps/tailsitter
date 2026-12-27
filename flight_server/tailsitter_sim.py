#!/usr/bin/env python3
"""
6-DOF ArduPlane QuadPlane Copter-Tailsitter Flight Simulator (tailsitter_sim.py).

Connects as a MAVLink2 vehicle to mavlink-router (default: tcp:127.0.0.1:5760),
forwarding full telemetry, missions, parameters, and VTOL state to BOTH:
  - QGroundControl over Tailscale (TCP <pi-tailnet>:5760 or UDP :14550)
  - fc-flash-server (:8085) on 127.0.0.1:14551

Physics & Features:
  - Real airframe model (~720 g LW-PLA swept-wing tailsitter, S=0.145 m^2,
    4x Flashhobby 2004 V2 1750Kv + 5x3 props, T_max=16 N, Zeee 3S 3200 mAh).
  - Realistic vertical <-> horizontal tailsitter transitions:
      MC (vertical hover) -> TRANSITION_TO_FW (pitch-over, accelerating until
      wing lift carries weight above AIRSPEED_MIN) -> FW (12 m/s cruise, low
      current draw ~6.5 A) -> TRANSITION_TO_MC (flare & pitch-up to hover).
  - Real Copernicus DEM ground elevation (fetched & bilinearly interpolated
    from Open-Meteo Copernicus DEM GLO-90, disk-cached in /tmp).
  - Supports QGC Missions (AUTO), GUIDED (Takeoff + Go-To), QRTL, QLAND,
    CRUISE/FBWA, QLOITER/QHOVER, live Virtual Joystick / Gamepad, and live
    parameter edits (PARAM_SET).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import threading
import time
import urllib.request
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_PARAM_FILE = SCRIPT_DIR.parent / "ardupilot" / "tailsitter_h743.param"
DEM_CACHE_PATH = Path("/tmp/mock_fc_copernicus_dem.json")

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

# Core ArduPilot defaults so QGC connects cleanly with zero "Missing params" popup
CORE_DEFAULT_PARAMS: dict[str, float] = {
    "SYSID_THISMAV": 1.0,
    "ARMING_CHECK": 0.0,
    "BATT_MONITOR": 4.0,
    "RCMAP_ROLL": 1.0,
    "RCMAP_PITCH": 2.0,
    "RCMAP_THROTTLE": 3.0,
    "RCMAP_YAW": 4.0,
    "FLTMODE_CH": 5.0,
    "FLTMODE1": 19.0,  # QLOITER
    "FLTMODE2": 18.0,  # QHOVER
    "FLTMODE3": 5.0,   # FBWA
    "FLTMODE4": 7.0,   # CRUISE
    "FLTMODE5": 10.0,  # AUTO
    "FLTMODE6": 21.0,  # QRTL
    "COMPASS_DEV_ID": 131594.0,
    "COMPASS_PRIO1_ID": 131594.0,
    "COMPASS_DEV_ID2": 0.0,
    "COMPASS_DEV_ID3": 0.0,
    "COMPASS_OFS_X": 1.0,
    "COMPASS_OFS_Y": 1.0,
    "COMPASS_OFS_Z": 1.0,
    "COMPASS_OFS2_X": 0.0,
    "COMPASS_OFS2_Y": 0.0,
    "COMPASS_OFS2_Z": 0.0,
    "COMPASS_OFS3_X": 0.0,
    "COMPASS_OFS3_Y": 0.0,
    "COMPASS_OFS3_Z": 0.0,
    "COMPASS_DEC": 0.085,
    "INS_ACCOFFS_X": 0.01,
    "INS_ACCOFFS_Y": 0.01,
    "INS_ACCOFFS_Z": 0.01,
    "FS_OPTIONS": 0.0,
    "FS_GCS_TIMEOUT": 20.0,
    "FS_GCS_ENABLE": 3.0,
    "RC1_MIN": 1000.0, "RC1_MAX": 2000.0, "RC1_TRIM": 1500.0, "RC1_REVERSED": 0.0,
    "RC2_MIN": 1000.0, "RC2_MAX": 2000.0, "RC2_TRIM": 1500.0, "RC2_REVERSED": 0.0,
    "RC3_MIN": 1000.0, "RC3_MAX": 2000.0, "RC3_TRIM": 1000.0, "RC3_REVERSED": 0.0,
    "RC4_MIN": 1000.0, "RC4_MAX": 2000.0, "RC4_TRIM": 1500.0, "RC4_REVERSED": 0.0,
    "RC5_MIN": 1000.0, "RC5_MAX": 2000.0, "RC5_TRIM": 1500.0, "RC5_REVERSED": 0.0,
    "RC6_MIN": 1000.0, "RC6_MAX": 2000.0, "RC6_TRIM": 1500.0, "RC6_REVERSED": 0.0,
    "RC7_MIN": 1000.0, "RC7_MAX": 2000.0, "RC7_TRIM": 1500.0, "RC7_REVERSED": 0.0,
    "RC8_MIN": 1000.0, "RC8_MAX": 2000.0, "RC8_TRIM": 1500.0, "RC8_REVERSED": 0.0,
    "BATT_VOLT_MULT": 10.1,
    "BATT_AMP_PERVLT": 17.0,
}


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def haversine_ne(lat0: float, lon0: float, lat1: float, lon1: float) -> tuple[float, float]:
    """Return (north_m, east_m) from (lat0, lon0) to (lat1, lon1)."""
    dn = (lat1 - lat0) * 111320.0
    de = (lon1 - lon0) * 111320.0 * max(0.1, math.cos(math.radians(lat0)))
    return dn, de


class CopernicusDEM:
    """
    Fetches & caches local 7x7 Copernicus DEM elevation patches (~1.5 km x 1.5 km)
    via Open-Meteo's public Copernicus DEM endpoint, and bilinearly interpolates
    ground elevation (AMSL, meters) at 50 Hz without blocking the physics loop.
    """

    STEP_DEG = 0.0025  # ~278 m in lat, ~180 m in lon at 50N
    GRID_N = 7         # 7x7 = 49 points per patch

    def __init__(self, fallback_alt: float = 250.0):
        self.fallback = fallback_alt
        self.lock = threading.Lock()
        self.patches: dict[str, dict] = {}
        self.fetching: set[str] = set()
        self._load_cache()

    def _load_cache(self) -> None:
        try:
            if DEM_CACHE_PATH.is_file():
                data = json.loads(DEM_CACHE_PATH.read_text(encoding="utf-8"))
                if isinstance(data, dict):
                    self.patches = data
        except Exception:
            pass

    def _save_cache(self) -> None:
        try:
            tmp = DEM_CACHE_PATH.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.patches), encoding="utf-8")
            tmp.replace(DEM_CACHE_PATH)
        except Exception:
            pass

    def _patch_origin(self, lat: float, lon: float) -> tuple[float, float, str]:
        span = self.STEP_DEG * (self.GRID_N - 1)
        lat0 = math.floor(lat / span) * span
        lon0 = math.floor(lon / span) * span
        key = f"{lat0:.4f},{lon0:.4f}"
        return lat0, lon0, key

    def _fetch_patch(self, lat0: float, lon0: float, key: str) -> None:
        lats: list[str] = []
        lons: list[str] = []
        for r in range(self.GRID_N):
            la = lat0 + r * self.STEP_DEG
            for c in range(self.GRID_N):
                lo = lon0 + c * self.STEP_DEG
                lats.append(f"{la:.5f}")
                lons.append(f"{lo:.5f}")
        url = (
            "https://api.open-meteo.com/v1/elevation?"
            f"latitude={','.join(lats)}&longitude={','.join(lons)}"
        )
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "TailsitterSim/1.0"})
            with urllib.request.urlopen(req, timeout=5) as resp:
                obj = json.loads(resp.read().decode("utf-8"))
            elev = obj.get("elevation")
            if isinstance(elev, list) and len(elev) == self.GRID_N * self.GRID_N:
                with self.lock:
                    self.patches[key] = {
                        "lat0": lat0,
                        "lon0": lon0,
                        "step": self.STEP_DEG,
                        "n": self.GRID_N,
                        "z": [float(v) for v in elev],
                    }
                    self._save_cache()
        except Exception:
            pass
        finally:
            with self.lock:
                self.fetching.discard(key)

    def prefetch_sync(self, lat: float, lon: float) -> float:
        lat0, lon0, key = self._patch_origin(lat, lon)
        if key not in self.patches:
            self._fetch_patch(lat0, lon0, key)
        return self.ground_amsl(lat, lon)

    def ground_amsl(self, lat: float, lon: float) -> float:
        lat0, lon0, key = self._patch_origin(lat, lon)
        with self.lock:
            patch = self.patches.get(key)
            if patch is None and key not in self.fetching:
                self.fetching.add(key)
                threading.Thread(
                    target=self._fetch_patch, args=(lat0, lon0, key), daemon=True
                ).start()
        if patch is None:
            return self.fallback

        step = patch["step"]
        n = patch["n"]
        z = patch["z"]
        fr = clamp((lat - patch["lat0"]) / step, 0.0, n - 1.0001)
        fc = clamp((lon - patch["lon0"]) / step, 0.0, n - 1.0001)
        r0 = int(fr)
        c0 = int(fc)
        dr = fr - r0
        dc = fc - c0
        z00 = z[r0 * n + c0]
        z01 = z[r0 * n + c0 + 1]
        z10 = z[(r0 + 1) * n + c0]
        z11 = z[(r0 + 1) * n + c0 + 1]
        return (
            z00 * (1 - dr) * (1 - dc)
            + z01 * (1 - dr) * dc
            + z10 * dr * (1 - dc)
            + z11 * dr * dc
        )


def load_params(path: Path) -> dict[str, float]:
    params = dict(CORE_DEFAULT_PARAMS)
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
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_INT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_COMMAND_INT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
        | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MAVLINK2
    )
    mav.autopilot_version_send(
        caps,
        (4 << 24) | (5 << 16) | (7 << 8) | 255,
        0, 0, 0,
        b"tsim0001", b"tsim0001", b"tsim0001",
        0, 0, 0,
    )


class TailsitterSim:
    """Real-time 50 Hz 6-DOF QuadPlane Copter-Tailsitter flight dynamics."""

    # Physical constants matching our ~720 g LW-PLA swept-wing tailsitter
    MASS_KG = 0.72
    GRAVITY = 9.80665
    RHO = 1.225
    WING_AREA = 0.145        # m^2
    ASPECT_RATIO = 4.8
    OSWALD_E = 0.78
    CD0 = 0.042              # clean LW-PLA swept wing
    CL_ALPHA = 4.6           # per rad
    CL_MAX = 1.15
    THRUST_MAX_N = 16.0      # 4x Flashhobby 2004 V2 1750Kv + 5x3 on 3S (~2.26 T/W)

    def __init__(self, lat: float, lon: float, dem: CopernicusDEM, params: dict[str, float]):
        self.dem = dem
        self.params = params

        self.home_lat = lat
        self.home_lon = lon
        self.home_amsl = dem.prefetch_sync(lat, lon)

        self.lat = lat
        self.lon = lon
        self.alt_amsl = self.home_amsl
        self.ground_amsl = self.home_amsl

        # NED velocity (m/s)
        self.vn = 0.0
        self.ve = 0.0
        self.vd = 0.0

        # Attitude reported to GCS (rad):
        # In fixed-wing / forward flight: pitch ~ 0 rad (level wing)
        # In vertical hover: body_pitch = +pi/2 (nose straight up), smoothly transitioning!
        self.roll = 0.0
        self.pitch = 0.0          # HUD pitch (0 in cruise, flares during transition)
        self.yaw = 0.0            # heading (rad, 0 = North)
        self.p = 0.0              # roll rate
        self.q = 0.0              # pitch rate
        self.r = 0.0              # yaw rate

        # Tailsitter nose pitch angle from horizontal: pi/2 = vertical hover, ~0.07 = level cruise
        self.nose_pitch = math.pi / 2.0
        # Transition state: 1=MC, 2=FW, 3=TRANSITION_TO_FW, 4=TRANSITION_TO_MC
        self.vtol_state = 3  # MAV_VTOL_STATE_MC = 3 (1=TRANS_TO_FW, 2=TRANS_TO_MC, 3=MC, 4=FW)
        self.transition_mix = 0.0  # 0.0 = pure vertical hover, 1.0 = pure wing-borne cruise

        self.armed = False
        self.in_air = False
        self.custom_mode = 19  # QLOITER
        self.throttle = 0.0    # 0..1
        self.airspeed = 0.0
        self.aoa_rad = 0.0

        # Battery (Zeee 50C 3200 mAh 3S LiPo)
        self.batt_cap_mah = params.get("BATT_CAPACITY", 3200.0)
        self.batt_used_mah = 0.0
        self.batt_current_a = 0.45  # idle Pi/FC/RX draw
        self.batt_volt = 12.52

        # Guidance & mission targets
        self.target_alt_rel = 0.0
        self.guided_lat: float | None = None
        self.guided_lon: float | None = None
        self.guided_alt_rel: float = 20.0
        self.mission: list[dict] = []
        self.mission_idx: int = 0

        # Manual joystick input
        self.last_manual_ts = 0.0
        self.joy_x = 0.0  # pitch (-1..1)
        self.joy_y = 0.0  # roll (-1..1)
        self.joy_z = 0.0  # throttle (0..1)
        self.joy_r = 0.0  # yaw (-1..1)

        # Gentle wind (m/s North, East)
        self.wind_n = 1.2
        self.wind_e = -0.8
        self.status_queue: list[str] = []

    def pget(self, name: str, default: float) -> float:
        return float(self.params.get(name, default))

    def _aero_forces(self, va: float, alpha: float) -> tuple[float, float]:
        """Compute wing lift L and drag D (Newtons) with smooth post-stall model."""
        q_dyn = 0.5 * self.RHO * va * va * self.WING_AREA
        if q_dyn < 1e-4:
            return 0.0, 0.0

        # Blend linear airfoil (|alpha| < 16 deg) into flat-plate post-stall
        stall_rad = math.radians(16.0)
        blend = clamp((abs(alpha) - stall_rad) / math.radians(12.0), 0.0, 1.0)
        cl_lin = clamp(self.CL_ALPHA * alpha + 0.12, -self.CL_MAX, self.CL_MAX)
        cl_post = 1.1 * math.sin(2.0 * alpha)
        cl = (1.0 - blend) * cl_lin + blend * cl_post

        cd_ind = (cl * cl) / (math.pi * self.ASPECT_RATIO * self.OSWALD_E)
        cd_post = 1.25 * (math.sin(alpha) ** 2)
        cd = self.CD0 + (1.0 - blend) * cd_ind + blend * cd_post
        return q_dyn * cl, q_dyn * cd

    def _want_fixed_wing(self) -> bool:
        if not self.in_air:
            return False
        if self.custom_mode in (5, 7):  # FBWA, CRUISE
            return True
        if self.custom_mode == 15 and self.guided_lat is not None and self.guided_lon is not None:
            dn, de = haversine_ne(self.lat, self.lon, self.guided_lat, self.guided_lon)
            return math.hypot(dn, de) > 40.0
        if self.custom_mode == 10 and self.mission_idx < len(self.mission):
            wp = self.mission[self.mission_idx]
            cmd = wp["command"]
            if cmd in (21, 85):  # LAND, VTOL_LAND
                return False
            if cmd == 84:  # VTOL_TAKEOFF -> climb vertically first
                return (self.alt_amsl - self.home_amsl) >= max(10.0, wp["alt"] - 2.0)
            dn, de = haversine_ne(self.lat, self.lon, wp["lat"], wp["lon"])
            return math.hypot(dn, de) > 35.0
        if self.custom_mode in (11, 21):  # RTL / QRTL
            dn, de = haversine_ne(self.lat, self.lon, self.home_lat, self.home_lon)
            return math.hypot(dn, de) > 35.0
        return False

    def step(self, dt: float, now: float) -> None:
        self.ground_amsl = self.dem.ground_amsl(self.lat, self.lon)
        alt_agl = self.alt_amsl - self.ground_amsl
        alt_rel_home = self.alt_amsl - self.home_amsl

        cruise_spd = self.pget("AIRSPEED_CRUISE", 12.0)
        min_spd = self.pget("AIRSPEED_MIN", 9.0)
        trans_s = max(1.0, self.pget("Q_TRANSITION_MS", 3500.0) / 1000.0)
        rtl_alt = self.pget("Q_RTL_ALT", 20.0)
        land_final_alt = self.pget("Q_LAND_FINAL_ALT", 4.0)
        land_spd = self.pget("Q_LAND_SPEED", 40.0) / 100.0  # cm/s -> m/s
        max_bank = math.radians(self.pget("LIM_ROLL_CD", 4000.0) / 100.0)

        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            self.throttle = 0.0
            self.in_air = False
            self.alt_amsl = self.ground_amsl
            self.nose_pitch = math.pi / 2.0
            self.transition_mix = 0.0
            self.vtol_state = 3  # MC
            self.roll *= 0.85
            self.pitch *= 0.85
            self.p = self.q = self.r = 0.0
            self.airspeed = math.hypot(self.wind_n, self.wind_e)
            self._update_battery(dt)
            return

        # 1. Decide whether we want horizontal Fixed-Wing or vertical Hover
        want_fw = self._want_fixed_wing()
        manual_active = (now - self.last_manual_ts) < 1.2

        # Compute air-relative velocity
        va_n = self.vn - self.wind_n
        va_e = self.ve - self.wind_e
        va_d = self.vd
        vh_air = math.hypot(va_n, va_e)
        va = math.sqrt(va_n * va_n + va_e * va_e + va_d * va_d)
        self.airspeed = va

        # 2. Update tailsitter transition state machine (nose pitch + mix)
        if want_fw:
            if self.transition_mix < 1.0:
                self.vtol_state = 1  # MAV_VTOL_STATE_TRANSITION_TO_FW
                # Pitch nose down over trans_s; only finish transition once wing airspeed >= min_spd
                rate = 1.0 / trans_s
                if va >= min_spd * 0.85 or self.transition_mix < 0.72:
                    self.transition_mix = min(1.0, self.transition_mix + rate * dt)
            else:
                self.vtol_state = 4  # MAV_VTOL_STATE_FW
        else:
            if self.transition_mix > 0.0:
                self.vtol_state = 2  # MAV_VTOL_STATE_TRANSITION_TO_MC
                # Flare nose up smoothly as airspeed bleeds off
                rate = 1.0 / max(1.5, trans_s * 0.8)
                self.transition_mix = max(0.0, self.transition_mix - rate * dt)
            else:
                self.vtol_state = 3  # MAV_VTOL_STATE_MC

        # 3. Guidance targets (desired heading, climb rate, bank, thrust)
        cmd_vz = 0.0         # m/s Down (negative = climb)
        cmd_roll = 0.0
        cmd_yaw_rate = 0.0
        cmd_fwd_spd = 0.0
        cmd_right_spd = 0.0
        landing_now = False

        if manual_active and self.custom_mode in (0, 5, 7, 17, 18, 19):
            if self.transition_mix > 0.5:
                # Fixed-wing stick control
                cmd_roll = clamp(self.joy_y * max_bank, -max_bank, max_bank)
                cmd_vz = self.joy_x * 4.5  # push nose down -> descend
                self.throttle = clamp(self.joy_z, 0.15, 1.0)
                self.target_alt_rel = max(0.0, alt_rel_home)
            else:
                # Hover stick control
                cmd_yaw_rate = self.joy_r * 1.5
                cmd_fwd_spd = self.joy_x * 8.0
                cmd_right_spd = self.joy_y * 6.0
                cmd_vz = -(self.joy_z - 0.5) * 5.0
                if self.joy_z > 0.52:
                    self.in_air = True
                self.target_alt_rel = max(0.0, alt_rel_home)
        else:
            # Autonomous mode guidance
            tgt_lat: float | None = None
            tgt_lon: float | None = None
            tgt_alt_rel = self.target_alt_rel

            if self.custom_mode == 10 and self.mission_idx < len(self.mission):
                wp = self.mission[self.mission_idx]
                wcmd = wp["command"]
                tgt_lat, tgt_lon, tgt_alt_rel = wp["lat"], wp["lon"], wp["alt"]
                if wcmd == 84:  # VTOL_TAKEOFF
                    self.in_air = True
                    if alt_rel_home >= max(5.0, tgt_alt_rel - 1.5):
                        self.mission_idx += 1
                        self.status_queue.append(f"Reached takeoff alt {alt_rel_home:.0f}m -> WP {self.mission_idx}")
                elif wcmd in (21, 85):  # LAND / VTOL_LAND
                    dn, de = haversine_ne(self.lat, self.lon, tgt_lat, tgt_lon)
                    if math.hypot(dn, de) < 12.0:
                        landing_now = True
                elif wcmd == 20:  # RTL
                    self.custom_mode = 21
                else:
                    dn, de = haversine_ne(self.lat, self.lon, tgt_lat, tgt_lon)
                    if math.hypot(dn, de) < 18.0:
                        self.mission_idx += 1
                        if self.mission_idx >= len(self.mission):
                            self.status_queue.append("Mission complete -> QRTL")
                            self.custom_mode = 21
                        else:
                            self.status_queue.append(f"Reached WP -> next WP {self.mission_idx}")

            elif self.custom_mode in (5, 7):  # FBWA / CRUISE: hold current altitude
                if self.target_alt_rel < 5.0 and alt_rel_home > 5.0:
                    self.target_alt_rel = alt_rel_home
                tgt_alt_rel = self.target_alt_rel

            elif self.custom_mode == 15:  # GUIDED
                tgt_lat = self.guided_lat
                tgt_lon = self.guided_lon
                tgt_alt_rel = self.guided_alt_rel
                self.target_alt_rel = self.guided_alt_rel

            elif self.custom_mode in (11, 21):  # RTL / QRTL
                tgt_lat = self.home_lat
                tgt_lon = self.home_lon
                tgt_alt_rel = rtl_alt
                dn, de = haversine_ne(self.lat, self.lon, self.home_lat, self.home_lon)
                if math.hypot(dn, de) < 10.0 and self.transition_mix < 0.2:
                    landing_now = True

            elif self.custom_mode == 20:  # QLAND
                landing_now = True

            # Compute steering toward target
            if landing_now:
                cmd_vz = land_spd if alt_agl < land_final_alt else 1.5
                cmd_fwd_spd = 0.0
                cmd_right_spd = 0.0
            else:
                alt_err = tgt_alt_rel - alt_rel_home
                cmd_vz = clamp(-alt_err * 0.45, -3.5, 3.0)
                if tgt_lat is not None and tgt_lon is not None:
                    dn, de = haversine_ne(self.lat, self.lon, tgt_lat, tgt_lon)
                    dist = math.hypot(dn, de)
                    if dist > 2.0:
                        desired_hdg = math.atan2(de, dn)
                        hdg_err = wrap_pi(desired_hdg - self.yaw)
                        if self.transition_mix > 0.5:
                            cmd_roll = clamp(hdg_err * 1.4, -max_bank, max_bank)
                        else:
                            cmd_yaw_rate = clamp(hdg_err * 1.5, -1.2, 1.2)
                            spd = clamp(dist * 0.35, 0.0, 6.0)
                            cmd_fwd_spd = spd * math.cos(hdg_err)
                            cmd_right_spd = spd * math.sin(hdg_err)

        # 4. 6-DOF Forces: Thrust + Wing Lift/Drag + Gravity
        m = self.MASS_KG
        weight = m * self.GRAVITY

        # Target nose pitch from horizontal:
        #   hover (mix=0): pi/2 - tilt_forward
        #   transition (0<mix<1): smoothly pitches from 90 deg -> 45 deg -> cruise AoA
        #   cruise (mix=1): level wing ~ +5.5 deg AoA + climb angle
        climb_angle = math.atan2(-cmd_vz, max(6.0, cruise_spd)) if self.transition_mix > 0.4 else 0.0
        target_nose_hover = math.pi / 2.0 - clamp(cmd_fwd_spd * 0.045, -0.35, 0.35)
        target_nose_fw = clamp(math.radians(5.5) + climb_angle, math.radians(-16.0), math.radians(22.0))
        target_nose = (1.0 - self.transition_mix) * target_nose_hover + self.transition_mix * target_nose_fw
        self.nose_pitch += clamp(target_nose - self.nose_pitch, -1.6 * dt, 1.6 * dt)

        # Smooth roll & coordinated turn yaw rate in FW
        prev_roll, prev_pitch, prev_yaw = self.roll, self.pitch, self.yaw
        if self.transition_mix > 0.45:
            self.roll += clamp(cmd_roll - self.roll, -2.5 * dt, 2.5 * dt)
            turn_rate = (self.GRAVITY * math.tan(self.roll)) / max(8.0, vh_air)
            self.yaw = wrap_pi(self.yaw + turn_rate * dt)
        else:
            hover_roll = clamp(cmd_right_spd * 0.05, -0.35, 0.35)
            self.roll += clamp(hover_roll - self.roll, -2.5 * dt, 2.5 * dt)
            self.yaw = wrap_pi(self.yaw + cmd_yaw_rate * dt)

        # Angle of attack = nose_pitch - flight_path_angle
        gamma = math.atan2(-self.vd, max(0.5, vh_air))
        self.aoa_rad = self.nose_pitch - gamma
        lift_n, drag_n = self._aero_forces(va, self.aoa_rad)

        # Realistic HQprop T5x3 thrust decay with axial airspeed (pitch speed ~22 m/s on 3S)
        v_axial = max(0.0, (va_n * math.cos(self.yaw) + va_e * math.sin(self.yaw)) * math.cos(self.nose_pitch) - va_d * math.sin(self.nose_pitch))
        prop_eff = clamp(1.0 - v_axial / 24.0, 0.22, 1.0)
        t_avail = self.THRUST_MAX_N * prop_eff

        # Auto throttle controller:
        #   - In hover: balances weight + vertical climb rate
        #   - In transition: strong forward+upward thrust to build wing speed quickly
        #   - In FW cruise: maintains AIRSPEED_CRUISE (12 m/s), ~30-35% throttle (~6.5 A)
        if not (manual_active and self.transition_mix > 0.5):
            if self.transition_mix < 0.25:
                req_t = (weight - lift_n * 0.5 + m * (self.vd - cmd_vz) * 2.2) / max(0.35, math.sin(self.nose_pitch))
                self.throttle = clamp(req_t / max(2.0, t_avail), 0.05, 0.95)
            elif self.transition_mix < 0.95:
                if want_fw:
                    spd_err = cruise_spd - vh_air
                    self.throttle = clamp(0.58 + spd_err * 0.04, 0.25, 0.92)
                else:
                    # Back-transition flare: cut throttle slightly as speed bleeds into hover
                    req_t = (weight + m * (self.vd - cmd_vz) * 1.5) / max(0.5, math.sin(self.nose_pitch))
                    self.throttle = clamp(req_t / max(2.0, t_avail), 0.10, 0.70)
            else:
                spd_err = cruise_spd - va
                climb_ff = clamp(-cmd_vz * 0.05, -0.12, 0.22)
                self.throttle = clamp(0.30 + spd_err * 0.06 + climb_ff, 0.10, 0.85)

        thrust_n = self.throttle * t_avail

        # Project forces into NED
        cos_h, sin_h = math.cos(self.yaw), math.sin(self.yaw)
        cos_np, sin_np = math.cos(self.nose_pitch), math.sin(self.nose_pitch)

        # Thrust along nose vector
        f_fwd = thrust_n * cos_np
        f_up = thrust_n * sin_np

        # Aero lift (upward * cos(roll), lateral * sin(roll)) and drag (opposing air velocity)
        f_up += lift_n * math.cos(self.roll)
        f_right = lift_n * math.sin(self.roll)

        # Horizontal hover control authority (differential thrust tilt)
        if self.transition_mix < 0.5:
            des_vn = cmd_fwd_spd * cos_h - cmd_right_spd * sin_h
            des_ve = cmd_fwd_spd * sin_h + cmd_right_spd * cos_h
            hover_scale = 1.0 - 2.0 * self.transition_mix
            fn_ctrl = m * (des_vn - self.vn) * 1.6 * hover_scale
            fe_ctrl = m * (des_ve - self.ve) * 1.6 * hover_scale
        else:
            fn_ctrl = fe_ctrl = 0.0

        # Drag opposing air-relative velocity vector
        if va > 0.1:
            dn_drag = -drag_n * (va_n / va)
            de_drag = -drag_n * (va_e / va)
            dd_drag = -drag_n * (va_d / va)
        else:
            dn_drag = de_drag = dd_drag = 0.0

        fn = f_fwd * cos_h - f_right * sin_h + dn_drag + fn_ctrl
        fe = f_fwd * sin_h + f_right * cos_h + de_drag + fe_ctrl
        fd = weight - f_up + dd_drag

        # Gentle vertical damping so hover/cruise altitude stays smooth
        fd += m * (cmd_vz - self.vd) * (1.8 if self.transition_mix < 0.5 else 0.9)

        # Integrate velocity & position
        self.vn += (fn / m) * dt
        self.ve += (fe / m) * dt
        self.vd += (fd / m) * dt

        # Clamp airspeed to realistic envelope
        spd_h = math.hypot(self.vn, self.ve)
        if spd_h > 24.0:
            self.vn *= 24.0 / spd_h
            self.ve *= 24.0 / spd_h

        self.lat += (self.vn * dt) / 111320.0
        self.lon += (self.ve * dt) / (111320.0 * max(0.1, math.cos(math.radians(self.lat))))
        self.alt_amsl -= self.vd * dt

        if (self.alt_amsl - self.ground_amsl) > 0.35:
            self.in_air = True

        # Ground contact against real Copernicus DEM terrain
        if self.alt_amsl <= self.ground_amsl:
            impact_vz = self.vd
            self.alt_amsl = self.ground_amsl
            self.vn = self.ve = self.vd = 0.0
            if self.in_air:
                self.in_air = False
                if impact_vz > 4.0:
                    self.status_queue.append(f"CRASH! Terrain impact at {impact_vz:.1f} m/s (DEM {self.ground_amsl:.0f}m)")
                    self.armed = False
                    self.throttle = 0.0
                elif landing_now or self.custom_mode in (20, 21, 11):
                    self.status_queue.append(f"Landed safely on DEM {self.ground_amsl:.0f}m -> Disarmed")
                    self.armed = False
                    self.throttle = 0.0

        # HUD pitch: show realistic pitch-over during transition (0 in hover/cruise, -45 deg mid-transition)
        # Or true body nose_pitch minus 90 deg in hover -> smoothly readable on QGC artificial horizon
        if self.transition_mix < 0.05:
            self.pitch = (self.nose_pitch - math.pi / 2.0)
        elif self.transition_mix > 0.95:
            self.pitch = self.nose_pitch
        else:
            # Show actual nose-down pitch-over transition on the HUD!
            self.pitch = self.nose_pitch - (1.0 - self.transition_mix) * (math.pi / 2.0)

        self.p = (self.roll - prev_roll) / dt
        self.q = (self.pitch - prev_pitch) / dt
        self.r = wrap_pi(self.yaw - prev_yaw) / dt

        self._update_battery(dt)

    def _update_battery(self, dt: float) -> None:
        # 4x 2004 1750Kv hover ~14A @ 44% thr, wing-borne cruise ~6.5A @ 28% thr, idle 0.45A
        if self.armed:
            self.batt_current_a = 0.45 + 34.0 * (self.throttle ** 1.55)
        else:
            self.batt_current_a = 0.45
        self.batt_used_mah += (self.batt_current_a * 1000.0) * (dt / 3600.0)
        soc = clamp(1.0 - self.batt_used_mah / max(100.0, self.batt_cap_mah), 0.0, 1.0)
        # 3S LiPo open-circuit curve (12.6V full -> 10.5V empty) minus IR sag
        ocv = 10.5 + 2.1 * soc
        self.batt_volt = max(9.6, ocv - 0.032 * self.batt_current_a)


def main() -> None:
    ap = argparse.ArgumentParser(description="6-DOF ArduPlane Tailsitter Flight Simulator")
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760", help="MAVLink endpoint")
    ap.add_argument("--params", default=str(DEFAULT_PARAM_FILE), help="Path to .param file")
    ap.add_argument("--lat", type=float, default=50.0755, help="Home latitude (deg)")
    ap.add_argument("--lon", type=float, default=14.4378, help="Home longitude (deg)")
    ap.add_argument("--alt", type=float, default=251.0, help="Fallback AMSL altitude (m)")
    args = ap.parse_args()

    params = load_params(Path(args.params))
    param_keys = sorted(params.keys())

    dem = CopernicusDEM(fallback_alt=args.alt)
    sim = TailsitterSim(args.lat, args.lon, dem, params)
    print(
        f"Tailsitter 6-DOF Sim connecting to {args.connect} | "
        f"Home ({sim.home_lat:.4f}, {sim.home_lon:.4f}) Copernicus DEM={sim.home_amsl:.1f}m | "
        f"{len(params)} params",
        flush=True,
    )

    conn = mavutil.mavlink_connection(args.connect, source_system=1, source_component=1)
    mav = conn.mav

    # Mission upload state
    upload_expected = 0
    upload_items: list[dict] = []
    upload_src = (255, 0)

    t0 = time.monotonic()
    last_hb = 0.0
    last_telem = 0.0
    last_step = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            dt = clamp(now - last_step, 0.002, 0.05)
            last_step = now

            # 1. Process incoming MAVLink messages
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
                    mav.param_value_send(
                        name.encode("ascii"),
                        val,
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                        len(param_keys),
                        param_keys.index(name),
                    )

                elif mtype == "SET_MODE":
                    sim.custom_mode = int(msg.custom_mode)
                    sim.status_queue.append(f"Mode -> {MODES.get(sim.custom_mode, sim.custom_mode)}")

                elif mtype == "COMMAND_LONG":
                    cmd = msg.command
                    result = mavutil.mavlink.MAV_RESULT_ACCEPTED

                    if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        want_arm = bool(round(msg.param1))
                        sim.armed = want_arm
                        if want_arm:
                            sim.home_lat, sim.home_lon = sim.lat, sim.lon
                            sim.home_amsl = sim.ground_amsl
                            sim.status_queue.append(f"Armed (DEM {sim.home_amsl:.0f}m)")
                        else:
                            sim.status_queue.append("Disarmed")

                    elif cmd == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                        sim.custom_mode = int(msg.param2)
                        sim.status_queue.append(f"Mode -> {MODES.get(sim.custom_mode, sim.custom_mode)}")

                    elif cmd in (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF):
                        sim.armed = True
                        sim.in_air = True
                        sim.custom_mode = 15  # GUIDED
                        sim.guided_lat = sim.lat
                        sim.guided_lon = sim.lon
                        alt_req = float(msg.param7) if (msg.param7 and not math.isnan(msg.param7) and msg.param7 > 1.0) else 20.0
                        sim.guided_alt_rel = max(5.0, alt_req)
                        sim.target_alt_rel = sim.guided_alt_rel
                        sim.status_queue.append(f"VTOL Takeoff -> {sim.guided_alt_rel:.0f}m AGL")

                    elif cmd in (mavutil.mavlink.MAV_CMD_NAV_LAND, mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND):
                        sim.custom_mode = 20  # QLAND
                        sim.status_queue.append("Mode -> QLAND")

                    elif cmd == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                        sim.custom_mode = 21  # QRTL
                        sim.status_queue.append("Mode -> QRTL")

                    elif cmd == mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE:
                        alt_req = float(msg.param1)
                        if not math.isnan(alt_req):
                            rel = alt_req - sim.home_amsl if alt_req > 120.0 else alt_req
                            sim.guided_alt_rel = max(3.0, rel)
                            sim.target_alt_rel = sim.guided_alt_rel
                            sim.in_air = True
                            sim.status_queue.append(f"Target alt -> {sim.target_alt_rel:.0f}m AGL")

                    elif cmd == mavutil.mavlink.MAV_CMD_DO_REPOSITION:
                        sim.custom_mode = 15
                        if msg.param5 and not math.isnan(msg.param5) and msg.param6 and not math.isnan(msg.param6):
                            sim.guided_lat = float(msg.param5)
                            sim.guided_lon = float(msg.param6)
                        if msg.param7 and not math.isnan(msg.param7) and msg.param7 > 0.5:
                            rel = float(msg.param7) - sim.home_amsl if float(msg.param7) > 120.0 else float(msg.param7)
                            sim.guided_alt_rel = max(3.0, rel)
                            sim.target_alt_rel = sim.guided_alt_rel
                            sim.in_air = True
                        sim.status_queue.append(f"Reposition -> alt {sim.target_alt_rel:.0f}m")

                    elif cmd == mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION:
                        want_state = int(msg.param1)
                        if want_state == 4:  # FW
                            sim.custom_mode = 7  # CRUISE
                            sim.status_queue.append("VTOL -> Forward Transition (CRUISE)")
                        elif want_state == 3:  # MC
                            sim.custom_mode = 19  # QLOITER
                            sim.status_queue.append("VTOL -> Back Transition (QLOITER)")

                    elif cmd == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                        send_autopilot_version(mav)

                    elif cmd == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                        req_id = int(msg.param1)
                        if req_id == mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                            send_autopilot_version(mav)
                        elif req_id == mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION:
                            mav.home_position_send(
                                int(sim.home_lat * 1e7),
                                int(sim.home_lon * 1e7),
                                int(sim.home_amsl * 1000),
                                0, 0, 0, [1, 0, 0, 0], 0, 0, 0,
                            )

                    mav.command_ack_send(cmd, result)

                elif mtype == "COMMAND_INT":
                    cmd = msg.command
                    if cmd == mavutil.mavlink.MAV_CMD_DO_REPOSITION:
                        sim.custom_mode = 15
                        if msg.x != 0 or msg.y != 0:
                            sim.guided_lat = msg.x / 1e7
                            sim.guided_lon = msg.y / 1e7
                        if msg.z and not math.isnan(msg.z) and msg.z > 0.5:
                            is_amsl = msg.frame in (
                                mavutil.mavlink.MAV_FRAME_GLOBAL,
                                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                            )
                            rel = float(msg.z) - sim.home_amsl if is_amsl else float(msg.z)
                            sim.guided_alt_rel = max(3.0, rel)
                            sim.target_alt_rel = sim.guided_alt_rel
                            sim.in_air = True
                        sim.status_queue.append(f"Guided -> alt {sim.target_alt_rel:.0f}m")
                    elif cmd in (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF):
                        sim.armed = True
                        sim.in_air = True
                        sim.custom_mode = 15
                        sim.guided_lat = sim.lat
                        sim.guided_lon = sim.lon
                        sim.guided_alt_rel = max(5.0, float(msg.z or 20.0))
                        sim.target_alt_rel = sim.guided_alt_rel
                        sim.status_queue.append(f"VTOL Takeoff -> {sim.guided_alt_rel:.0f}m AGL")
                    mav.command_ack_send(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED)

                elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
                    # QGC APMFirmwarePlugin::guidedModeChangeAltitude sends LOCAL_OFFSET_NED with z = -delta_alt!
                    sim.custom_mode = 15  # GUIDED
                    if sim.guided_lat is None:
                        sim.guided_lat, sim.guided_lon = sim.lat, sim.lon
                    cur_rel = sim.alt_amsl - sim.home_amsl
                    if int(msg.coordinate_frame) == mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED:
                        new_alt = cur_rel + (-float(msg.z))
                    else:
                        new_alt = -float(msg.z)
                    sim.guided_alt_rel = max(3.0, new_alt)
                    sim.target_alt_rel = sim.guided_alt_rel
                    sim.in_air = True
                    sim.status_queue.append(f"Guided alt -> {sim.target_alt_rel:.1f}m AGL")

                elif mtype == "SET_POSITION_TARGET_GLOBAL_INT":
                    sim.custom_mode = 15
                    if msg.lat_int != 0 or msg.lon_int != 0:
                        sim.guided_lat = msg.lat_int / 1e7
                        sim.guided_lon = msg.lon_int / 1e7
                    if msg.alt and not math.isnan(msg.alt) and msg.alt > 0.5:
                        is_amsl = msg.coordinate_frame in (
                            mavutil.mavlink.MAV_FRAME_GLOBAL,
                            mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                        )
                        rel = float(msg.alt) - sim.home_amsl if is_amsl else float(msg.alt)
                        sim.guided_alt_rel = max(3.0, rel)
                        sim.target_alt_rel = sim.guided_alt_rel
                        sim.in_air = True

                elif mtype == "MANUAL_CONTROL":
                    sim.joy_x = clamp(msg.x / 1000.0, -1.0, 1.0)
                    sim.joy_y = clamp(msg.y / 1000.0, -1.0, 1.0)
                    sim.joy_z = clamp(msg.z / 1000.0, 0.0, 1.0)
                    sim.joy_r = clamp(msg.r / 1000.0, -1.0, 1.0)
                    sim.last_manual_ts = now

                # --- QGC Mission Upload / Download ---
                elif mtype == "MISSION_REQUEST_LIST":
                    mav.mission_count_send(msg.get_srcSystem(), msg.get_srcComponent(), len(sim.mission))

                elif mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                    seq = int(msg.seq)
                    if 0 <= seq < len(sim.mission):
                        wp = sim.mission[seq]
                        mav.mission_item_int_send(
                            msg.get_srcSystem(), msg.get_srcComponent(),
                            seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                            wp["command"], 1 if seq == sim.mission_idx else 0, 1,
                            0, 0, 0, 0,
                            int(wp["lat"] * 1e7), int(wp["lon"] * 1e7), float(wp["alt"]),
                        )

                elif mtype == "MISSION_COUNT":
                    upload_expected = int(msg.count)
                    upload_items = []
                    upload_src = (msg.get_srcSystem(), msg.get_srcComponent())
                    if upload_expected == 0:
                        sim.mission = []
                        sim.mission_idx = 0
                        mav.mission_ack_send(upload_src[0], upload_src[1], mavutil.mavlink.MAV_MISSION_ACCEPTED)
                    else:
                        mav.mission_request_int_send(upload_src[0], upload_src[1], 0)

                elif mtype in ("MISSION_ITEM_INT", "MISSION_ITEM"):
                    lat_wp = msg.x / 1e7 if mtype == "MISSION_ITEM_INT" else float(msg.x)
                    lon_wp = msg.y / 1e7 if mtype == "MISSION_ITEM_INT" else float(msg.y)
                    # ArduPilot Guided Go-To / Change-Altitude sends MISSION_ITEM(_INT) with current == 2!
                    if int(getattr(msg, "current", 0)) == 2:
                        sim.custom_mode = 15  # GUIDED
                        if abs(lat_wp) > 0.001 or abs(lon_wp) > 0.001:
                            sim.guided_lat = lat_wp
                            sim.guided_lon = lon_wp
                        elif sim.guided_lat is None:
                            sim.guided_lat, sim.guided_lon = sim.lat, sim.lon
                        is_amsl = int(msg.frame) in (
                            mavutil.mavlink.MAV_FRAME_GLOBAL,
                            mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                        )
                        alt_val = float(msg.z)
                        rel_alt = (alt_val - sim.home_amsl) if is_amsl else alt_val
                        sim.guided_alt_rel = max(3.0, rel_alt)
                        sim.target_alt_rel = sim.guided_alt_rel
                        sim.in_air = True
                        mav.mission_ack_send(
                            msg.get_srcSystem(), msg.get_srcComponent(),
                            mavutil.mavlink.MAV_MISSION_ACCEPTED,
                        )
                        sim.status_queue.append(
                            f"Guided -> ({sim.guided_lat:.5f}, {sim.guided_lon:.5f}) alt {sim.target_alt_rel:.0f}m"
                        )
                    else:
                        upload_items.append({
                            "seq": int(msg.seq),
                            "command": int(msg.command),
                            "lat": lat_wp if lat_wp != 0 else sim.home_lat,
                            "lon": lon_wp if lon_wp != 0 else sim.home_lon,
                            "alt": max(5.0, float(msg.z)),
                        })
                        if len(upload_items) < upload_expected:
                            mav.mission_request_int_send(upload_src[0], upload_src[1], len(upload_items))
                        else:
                            sim.mission = sorted(upload_items, key=lambda w: w["seq"])
                            sim.mission_idx = 0
                            mav.mission_ack_send(upload_src[0], upload_src[1], mavutil.mavlink.MAV_MISSION_ACCEPTED)
                            sim.status_queue.append(f"Mission uploaded ({len(sim.mission)} WPs)")

                elif mtype == "MISSION_CLEAR_ALL":
                    sim.mission = []
                    sim.mission_idx = 0
                    mav.mission_ack_send(
                        msg.get_srcSystem(), msg.get_srcComponent(),
                        mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    )

            # 2. Step 6-DOF Tailsitter Physics
            sim.step(dt, now)

            # Flush any simulator status messages to QGC
            while sim.status_queue:
                txt = sim.status_queue.pop(0)
                print(f"[SIM] {txt}", flush=True)
                mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, txt[:50].encode("ascii", "ignore"))

            boot_ms = int((now - t0) * 1000)
            gs = math.hypot(sim.vn, sim.ve)
            rel_home = sim.alt_amsl - sim.home_amsl
            hdg_deg = int(math.degrees(sim.yaw) % 360)

            # 3. 1 Hz Heartbeat + Battery + Extended Sys State (VTOL state)
            if now - last_hb >= 1.0:
                last_hb = now
                base_mode = (
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
                )
                if sim.armed:
                    base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                mav.heartbeat_send(
                    getattr(mavutil.mavlink, "MAV_TYPE_VTOL_TAILSITTER", 23),
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode,
                    sim.custom_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE if sim.armed else mavutil.mavlink.MAV_STATE_STANDBY,
                )
                rem_pct = int(clamp(100.0 * (1.0 - sim.batt_used_mah / max(100.0, sim.batt_cap_mah)), 0.0, 100.0))
                sensor_bits = 0x1003F | 0x200000  # gyro, accel, mag, baro, gps, AHRS, motors healthy
                mav.sys_status_send(
                    sensor_bits, sensor_bits, sensor_bits, 180,
                    int(sim.batt_volt * 1000),
                    int(sim.batt_current_a * 100),
                    rem_pct,
                    0, 0, 0, 0, 0, 0,
                )
                mav.extended_sys_state_send(
                    sim.vtol_state,
                    mavutil.mavlink.MAV_LANDED_STATE_IN_AIR if sim.in_air else mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND,
                )
                if sim.mission:
                    mav.mission_current_send(min(sim.mission_idx, len(sim.mission) - 1))

            # 4. 10 Hz Attitude, GPS, Global Position, VFR HUD
            if now - last_telem >= 0.1:
                last_telem = now
                mav.attitude_send(boot_ms, sim.roll, sim.pitch, sim.yaw, sim.p, sim.q, sim.r)
                mav.gps_raw_int_send(
                    boot_ms * 1000,
                    3,
                    int(sim.lat * 1e7),
                    int(sim.lon * 1e7),
                    int(sim.alt_amsl * 1000),
                    85, 105,
                    int(gs * 100),
                    hdg_deg * 100,
                    15,
                )
                mav.global_position_int_send(
                    boot_ms,
                    int(sim.lat * 1e7),
                    int(sim.lon * 1e7),
                    int(sim.alt_amsl * 1000),
                    int(rel_home * 1000),
                    int(sim.vn * 100),
                    int(sim.ve * 100),
                    int(sim.vd * 100),
                    hdg_deg * 100,
                )
                mav.vfr_hud_send(
                    sim.airspeed,
                    gs,
                    hdg_deg,
                    int(sim.throttle * 100),
                    rel_home,
                    -sim.vd,
                )

            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\nTailsitter simulator stopped.")


if __name__ == "__main__":
    main()
