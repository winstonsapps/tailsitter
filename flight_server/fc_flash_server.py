#!/usr/bin/env python3
"""Raspberry Pi 4 Flight Controller Params & Safe Reflash Server (0.0.0.0:8085).
- Reads live telemetry + all ArduPilot parameters from mavlink-router (UDP 127.0.0.1:14551).
- Allows uploading & flashing .apj firmware ONLY when strictly disarmed & on the ground.
- Minimal 2-color monochrome UI (#ffffff / #000000, font-weight 400, max 2 hairline edges).
"""
import json
import os
import re
import subprocess
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from pymavlink import mavutil
from apj_uploader import flash_apj, load_apj
from camera_adaptive import AdaptiveCamera

HOST = os.environ.get("FLASH_HOST", "0.0.0.0")
PORT = int(os.environ.get("FLASH_PORT", "8085"))
MAV_UDP = os.environ.get("MAV_UDP", "udpin:127.0.0.1:14551")
REPO_DIR = Path(os.environ.get("REPO_DIR", "/opt/tailsitter-software"))
UPDATE_LOG = Path("/var/lib/fc-flash-server/update.log")
UPLOAD_DIR = Path(os.environ.get("FLASH_UPLOAD_DIR", "/var/lib/fc-flash-server/uploads"))
UPLOAD_DIR.mkdir(parents=True, exist_ok=True)


def current_git_rev() -> str:
    try:
        out = subprocess.check_output(
            ["git", "-c", "safe.directory=*", "-C", str(REPO_DIR), "rev-parse", "--short", "HEAD"],
            stderr=subprocess.DEVNULL, timeout=2,
        )
        return out.decode("utf-8", "replace").strip() or "none"
    except Exception:
        return "none"


class FCState:
    def __init__(self):
        self.lock = threading.Lock()
        self.connected = False
        self.last_hb = 0.0
        self.armed = True  # fail-safe default: treat as armed until proven disarmed!
        self.mode = "UNKNOWN"
        self.groundspeed = 0.0
        self.alt_rel = 0.0
        self.voltage = None
        self.params = {}
        self.param_count = 0
        self.flashing = False
        self.flash_log = []
        self.mav = None
        self.sim_proc = None
        self.req_params_event = threading.Event()

    def can_flash(self):
        with self.lock:
            fresh = (time.time() - self.last_hb) < 5.0
            if self.flashing:
                return False, "flash already in progress"
            if fresh and self.armed:
                return False, "BLOCKED: vehicle is ARMED"
            if fresh and self.groundspeed >= 1.0:
                return False, f"BLOCKED: vehicle moving ({self.groundspeed:.1f} m/s)"
            if fresh and self.alt_rel >= 2.0:
                return False, f"BLOCKED: vehicle airborne (alt={self.alt_rel:.1f} m)"
            return True, "ok (disarmed on ground)"

    def log(self, msg: str):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        with self.lock:
            self.flash_log.append(line)
            if len(self.flash_log) > 200:
                self.flash_log = self.flash_log[-200:]

    def mav_loop(self):
        while True:
            try:
                m = mavutil.mavlink_connection(MAV_UDP)
                with self.lock:
                    self.mav = m
                params_requested = False
                while True:
                    if self.flashing:
                        time.sleep(0.5)
                        continue
                    if self.req_params_event.is_set() and self.connected:
                        self.req_params_event.clear()
                        m.mav.param_request_list_send(m.target_system, m.target_component)
                    msg = m.recv_match(blocking=True, timeout=1.0)
                    now = time.time()
                    if msg is None:
                        with self.lock:
                            if now - self.last_hb > 5.0:
                                self.connected = False
                        continue
                    mtype = msg.get_type()
                    if mtype == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        mode = mavutil.mode_string_v10(msg)
                        with self.lock:
                            self.connected = True
                            self.last_hb = now
                            self.armed = armed
                            self.mode = mode
                        if not params_requested:
                            params_requested = True
                            m.mav.param_request_list_send(m.target_system, m.target_component)
                    elif mtype == "VFR_HUD":
                        with self.lock:
                            self.groundspeed = float(msg.groundspeed)
                    elif mtype == "GLOBAL_POSITION_INT":
                        with self.lock:
                            self.alt_rel = float(msg.relative_alt) / 1000.0
                    elif mtype == "SYS_STATUS":
                        if msg.voltage_battery != 65535:
                            with self.lock:
                                self.voltage = round(msg.voltage_battery / 1000.0, 2)
                    elif mtype == "PARAM_VALUE":
                        pid = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore").rstrip("\x00")
                        with self.lock:
                            self.params[pid] = round(float(msg.param_value), 6)
                            self.param_count = int(msg.param_count)
            except Exception as e:
                with self.lock:
                    self.connected = False
                time.sleep(2.0)

    def start_flash(self, apj_path: Path):
        ok, reason = self.can_flash()
        if not ok:
            return False, 409, reason
        # Validate .apj BEFORE stopping mavlink-router
        try:
            load_apj(apj_path)
        except Exception as e:
            return False, 400, f"invalid .apj: {e}"

        with self.lock:
            self.flashing = True
            self.flash_log = []

        def _worker():
            try:
                self.log("Stopping mavlink-router.service...")
                subprocess.run(["sudo", "systemctl", "stop", "mavlink-router.service"], check=False, timeout=10)
                time.sleep(1.0)
                flash_apj(apj_path, log=self.log)
            except Exception as e:
                self.log(f"ERROR: {e}")
            finally:
                self.log("Starting mavlink-router.service...")
                subprocess.run(["sudo", "systemctl", "start", "mavlink-router.service"], check=False, timeout=10)
                with self.lock:
                    self.flashing = False
                    self.params.clear()
                self.req_params_event.set()

        threading.Thread(target=_worker, daemon=True).start()
        return True, 200, "flash started"

    def start_update(self):
        ok, reason = self.can_flash()
        if not ok:
            return False, 409, reason
        if not (REPO_DIR / ".git").exists():
            return False, 400, f"no git repo at {REPO_DIR}"
        self.log("Launching self-update via systemd-run...")
        res = subprocess.run(
            ["sudo", "systemd-run", "--unit=tailsitter-self-update", "--collect", "/usr/local/bin/update-tailsitter-pi.sh"],
            capture_output=True, text=True, timeout=10,
        )
        if res.returncode != 0:
            err = (res.stderr or res.stdout or "systemd-run failed").strip()
            self.log(f"Update failed to start: {err}")
            return False, 500, err
        return True, 200, "updating & restarting services..."

    def sim_running(self) -> bool:
        return self.sim_proc is not None and self.sim_proc.poll() is None

    def start_sim(self):
        if Path("/dev/ttyACM0").exists():
            return False, 409, "BLOCKED: real FC detected on /dev/ttyACM0"
        if self.sim_running():
            return True, 200, "flight sim already running"
        sim_script = Path("/opt/fc-flash-server/tailsitter_sim.py")
        if not sim_script.is_file():
            sim_script = REPO_DIR / "flight_server" / "tailsitter_sim.py"
        param_file = REPO_DIR / "ardupilot" / "tailsitter_h743.param"
        cmd = ["/usr/bin/python3", str(sim_script), "--params", str(param_file)]
        self.sim_proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.log("Started tailsitter_sim.py (6-DOF + Copernicus DEM -> tcp:127.0.0.1:5760)")
        return True, 200, "flight sim started"

    def stop_sim(self):
        if self.sim_running():
            self.sim_proc.terminate()
            try:
                self.sim_proc.wait(timeout=3)
            except Exception:
                self.sim_proc.kill()
        self.sim_proc = None
        with self.lock:
            self.connected = False
            self.params.clear()
        self.log("Stopped tailsitter_sim.py")
        return True, 200, "flight sim stopped"

    def status_dict(self):
        can, reason = self.can_flash()
        upd_log = ""
        try:
            if UPDATE_LOG.exists():
                upd_log = UPDATE_LOG.read_text(encoding="utf-8", errors="replace")[-3000:]
        except Exception:
            pass
        with self.lock:
            return {
                "connected": self.connected,
                "armed": self.armed,
                "mode": self.mode,
                "groundspeed": round(self.groundspeed, 2),
                "alt_rel": round(self.alt_rel, 2),
                "voltage": self.voltage,
                "params_loaded": len(self.params),
                "params_total": self.param_count,
                "flashing": self.flashing,
                "can_flash": can,
                "flash_guard": reason,
                "sim_running": self.sim_running(),
                "usb_fc": Path("/dev/ttyACM0").exists(),
                "camera": CAM.status(),
                "git_rev": current_git_rev(),
                "flash_log": list(self.flash_log[-60:]),
                "update_log": upd_log,
            }


CAM = AdaptiveCamera()
FC = FCState()

INDEX_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>fc / params &amp; flash</title>
<style>
  * { box-sizing: border-box; font-weight: 400; border-radius: 0; }
  body { margin: 0; padding: 16px; background: #ffffff; color: #000000; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 0.85rem; }
  .wrap { max-width: 1080px; margin: 0 auto; }
  .top-bar { display: flex; gap: 12px; padding: 0 0 12px; border-bottom: 1px solid #000000; margin-bottom: 12px; flex-wrap: wrap; align-items: center; }
  .bar { display: flex; gap: 12px; padding: 8px 0 4px; flex-wrap: wrap; align-items: center; }
  a, button, select, input[type=text] { background: #ffffff; color: #000000; border: none; border-top: 1px solid #000000; border-bottom: 1px solid #000000; padding: 4px 10px; font: inherit; text-decoration: none; cursor: pointer; }
  input[type=text] { cursor: text; min-width: 220px; }
  a:hover, button:hover { background: #000000; color: #ffffff; }
  button:disabled { opacity: 0.35; cursor: not-allowed; }
  button:disabled:hover { background: #ffffff; color: #000000; }
  #camVid { display: block; width: 100%; max-width: 960px; background: #000000; border-bottom: 1px solid #000000; margin-top: 6px; }
  .box, details { border-left: 1px solid #000000; border-bottom: 1px solid #000000; padding: 8px 12px; margin-bottom: 12px; }
  summary { cursor: pointer; list-style: none; display: flex; justify-content: space-between; align-items: center; user-select: none; }
  summary::-webkit-details-marker { display: none; }
  summary::after { content: "+"; }
  details[open] > summary::after { content: "-"; }
  details[open] > summary { padding-bottom: 8px; border-bottom: 1px solid #000000; margin-bottom: 8px; }
  .row { display: flex; gap: 20px; flex-wrap: wrap; }
  pre { margin: 4px 0 0; white-space: pre-wrap; max-height: 260px; overflow-y: auto; }
  table { width: 100%; border-collapse: collapse; margin-top: 8px; }
  td { padding: 4px 6px; border-top: 1px solid #000000; }
  td.v { text-align: right; }
  input[type=file] { display: none; }
</style>
</head>
<body>
<div class="wrap">
  <div class="top-bar">
    <button type="button" id="flashBtn" onclick="pickApj()">upload &amp; flash .apj</button>
    <input type="file" id="apjIn" accept=".apj" onchange="uploadApj(this.files[0])">
    <button type="button" id="updBtn" onclick="runUpdate()">git pull &amp; update pi</button>
    <button type="button" id="simBtn" onclick="toggleSim()">start flight sim</button>
    <button type="button" onclick="refreshParams()">reload params</button>
    <a href="/params.param">download .param</a>
    <span id="msg"></span>
  </div>

  <div class="box" id="st">connecting...</div>

  <details id="camSec">
    <summary><span id="camTitle">camera (h.264)</span></summary>
    <div class="bar">
      <select id="camRes" onchange="applyCamSettings()">
        <option value="auto">res: auto</option>
        <option value="1920x1080">res: 1920x1080</option>
        <option value="1280x720">res: 1280x720</option>
        <option value="854x480">res: 854x480</option>
        <option value="640x360">res: 640x360</option>
        <option value="480x270">res: 480x270</option>
        <option value="320x180">res: 320x180</option>
        <option value="240x136">res: 240x136</option>
      </select>
      <select id="camFps" onchange="applyCamSettings()">
        <option value="auto">fps: auto</option>
        <option value="30">fps: 30</option>
        <option value="20">fps: 20</option>
        <option value="15">fps: 15</option>
        <option value="10">fps: 10</option>
        <option value="5">fps: 5</option>
        <option value="2">fps: 2</option>
      </select>
      <button type="button" id="photoBtn" onclick="takePhoto()">take photo</button>
      <span id="camStats">open dropdown to start h.264 stream</span>
    </div>
    <video id="camVid" autoplay muted playsinline style="display:none"></video>
  </details>

  <details id="logSec">
    <summary><span id="logTitle">logs</span></summary>
    <pre id="log">no logs yet</pre>
  </details>

  <details id="paramSec">
    <summary><span id="pcount">params: 0</span></summary>
    <div class="bar">
      <input type="text" id="q" placeholder="filter params (e.g. Q_TAILSIT)" oninput="renderParams()">
    </div>
    <table><tbody id="ptbl"></tbody></table>
  </details>
</div>
<script>
const flashBtn = document.getElementById("flashBtn");
const updBtn = document.getElementById("updBtn");
const simBtn = document.getElementById("simBtn");
let simRunning = false;
const apjIn = document.getElementById("apjIn");
const msg = document.getElementById("msg");
const st = document.getElementById("st");
const logSec = document.getElementById("logSec");
const logTitle = document.getElementById("logTitle");
const logEl = document.getElementById("log");
const ptbl = document.getElementById("ptbl");
const pcount = document.getElementById("pcount");
const qEl = document.getElementById("q");
const camSec = document.getElementById("camSec");
const camTitle = document.getElementById("camTitle");
const camStats = document.getElementById("camStats");
const camVid = document.getElementById("camVid");
let allParams = {};

const CAM_TIERS = [
  { id: 0, name: "edge-40k",  res: "240x136",  fps: 8,  kbps: 40,   minLink: 0 },
  { id: 1, name: "3g-80k",    res: "320x180",  fps: 12, kbps: 80,   minLink: 115 },
  { id: 2, name: "low-160k",  res: "480x270",  fps: 15, kbps: 160,  minLink: 230 },
  { id: 3, name: "mid-350k",  res: "640x360",  fps: 18, kbps: 350,  minLink: 480 },
  { id: 4, name: "4g-700k",   res: "854x480",  fps: 20, kbps: 700,  minLink: 920 },
  { id: 5, name: "hd-1200k",  res: "1280x720", fps: 20, kbps: 1200, minLink: 1550 },
];
const camResEl = document.getElementById("camRes");
const camFpsEl = document.getElementById("camFps");
const photoBtn = document.getElementById("photoBtn");
let camTier = 3;
let camAbort = null;
let camSession = 0;
let camTimer = null;

function isCamAuto() {
  return camResEl.value === "auto" && camFpsEl.value === "auto";
}

function applyCamSettings() {
  if (camSec.open) startH264Stream(camTier);
}

async function takePhoto() {
  const wasOpen = camSec.open;
  photoBtn.disabled = true;
  camStats.textContent = "capturing native 1920x1080 JPEG...";
  if (wasOpen) stopH264Stream();
  try {
    const r = await fetch("/camera/photo?_=" + Date.now(), { cache: "no-store" });
    if (!r.ok) {
      camStats.textContent = "photo failed (" + r.status + ")";
    } else {
      const blob = await r.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = "tailsitter-" + new Date().toISOString().replace(/[:.]/g, "-") + ".jpg";
      document.body.appendChild(a);
      a.click();
      a.remove();
      setTimeout(() => URL.revokeObjectURL(url), 5000);
      camStats.textContent = `saved 1080p photo (${(blob.size / 1024).toFixed(0)} KB)`;
    }
  } catch {
    camStats.textContent = "photo error";
  } finally {
    photoBtn.disabled = false;
    if (wasOpen && camSec.open) setTimeout(() => startH264Stream(camTier), 250);
  }
}

function stopH264Stream() {
  camSession++;
  if (camTimer) { clearInterval(camTimer); camTimer = null; }
  if (camAbort) { camAbort.abort(); camAbort = null; }
  camVid.pause();
  camVid.removeAttribute("src");
  camVid.load();
  camVid.style.display = "none";
  camTitle.textContent = "camera (h.264)";
  fetch("/camera/stop", { method: "POST" }).catch(() => {});
}

async function startH264Stream(tier) {
  const mySession = ++camSession;
  if (camTimer) { clearInterval(camTimer); camTimer = null; }
  if (camAbort) { camAbort.abort(); camAbort = null; }
  if (!window.MediaSource) {
    camStats.textContent = "browser does not support MediaSource H.264";
    return;
  }

  camTier = Math.max(0, Math.min(CAM_TIERS.length - 1, tier));
  const tinfo = CAM_TIERS[camTier];
  const resVal = camResEl.value;
  const fpsVal = camFpsEl.value;
  const showRes = resVal === "auto" ? tinfo.res : resVal;
  const showFps = fpsVal === "auto" ? tinfo.fps : parseInt(fpsVal, 10);
  const modeTag = isCamAuto() ? `auto T${tinfo.id}` : "manual";
  camStats.textContent = `starting ${modeTag} (${showRes} @ ${showFps} fps)...`;
  camTitle.textContent = `camera (${modeTag} | ${showRes} @ ${showFps} fps)`;

  const ms = new MediaSource();
  camVid.src = URL.createObjectURL(ms);
  camVid.style.display = "block";

  await new Promise(res => ms.addEventListener("sourceopen", res, { once: true }));
  if (mySession !== camSession) return;

  const candidates = [
    'video/mp4; codecs="avc1.42E028"',
    'video/mp4; codecs="avc1.420028"',
    'video/mp4; codecs="avc1.42E01F"',
  ];
  const mime = candidates.find(m => MediaSource.isTypeSupported(m)) || candidates[0];
  const sb = ms.addSourceBuffer(mime);
  sb.mode = "segments";
  const queue = [];
  let appending = false;
  function pump() {
    if (appending || !queue.length || sb.updating || ms.readyState !== "open") return;
    appending = true;
    try {
      sb.appendBuffer(queue.shift());
    } catch (e) {
      appending = false;
      camStats.textContent = "mse append err: " + (e && e.message ? e.message : e);
    }
  }
  sb.addEventListener("error", () => {
    camStats.textContent = "mse sourcebuffer error (" + mime + ")";
  });
  sb.addEventListener("updateend", () => {
    appending = false;
    // Keep live edge tight (< 0.6 s lag) & trim old buffer
    if (camVid.buffered.length > 0) {
      const end = camVid.buffered.end(camVid.buffered.length - 1);
      const start = camVid.buffered.start(0);
      if (camVid.paused) camVid.play().catch(() => {});
      if (camVid.currentTime < end - 0.25) camVid.currentTime = Math.max(start, end - 0.04);
      if (end - start > 10 && !sb.updating) {
        try { sb.remove(start, end - 3); } catch {}
      }
    }
    pump();
  });

  let bytesWin = 0;
  let lastTick = performance.now();
  let lowStreak = 0;
  let highStreak = 0;
  let lastPlayTime = 0;
  let stallStreak = 0;

  camTimer = setInterval(() => {
    if (mySession !== camSession) return;
    const now = performance.now();
    const dt = Math.max(0.2, (now - lastTick) / 1000);
    const rxKbps = (bytesWin * 8) / (dt * 1000);
    bytesWin = 0;
    lastTick = now;

    const lag = camVid.buffered.length > 0
      ? Math.max(0, camVid.buffered.end(camVid.buffered.length - 1) - camVid.currentTime)
      : 0;
    const stalled = (camVid.currentTime === lastPlayTime && camVid.readyState < 3);
    lastPlayTime = camVid.currentTime;
    if (stalled || rxKbps < tinfo.kbps * 0.68) { lowStreak++; highStreak = 0; }
    else { lowStreak = 0; }
    if (stalled) stallStreak++; else stallStreak = 0;
    if (!stalled && rxKbps >= tinfo.kbps * 0.88 && lag < 0.5) highStreak++;
    else highStreak = 0;

    camTitle.textContent = `camera (${modeTag} | ${showRes} @ ${showFps} fps | ${rxKbps.toFixed(0)} kbps)`;
    camStats.textContent = `H.264 ${modeTag} | ${showRes} @ ${showFps} fps | rx ${rxKbps.toFixed(0)} kbps | buf ${lag.toFixed(2)}s`;

    if (isCamAuto()) {
      // Step down immediately on throttling/stalls
      if ((lowStreak >= 2 || stallStreak >= 2) && camTier > 0) {
        let nextTier = camTier - 1;
        for (let i = camTier - 1; i >= 0; i--) {
          if (rxKbps >= CAM_TIERS[i].kbps * 0.85) { nextTier = i; break; }
          nextTier = i;
        }
        startH264Stream(nextTier);
      } else if (highStreak >= 6 && camTier < CAM_TIERS.length - 1) {
        // Probe next tier up when link is completely smooth for ~6s
        startH264Stream(camTier + 1);
      }
    }
  }, 1000);

  const ac = new AbortController();
  camAbort = ac;
  try {
    const params = new URLSearchParams({ tier: String(camTier), _: String(Date.now()) });
    if (resVal !== "auto") params.set("res", resVal);
    if (fpsVal !== "auto") params.set("fps", fpsVal);
    const r = await fetch(`/camera/h264?${params.toString()}`, {
      cache: "no-store",
      signal: ac.signal,
    });
    if (!r.ok || !r.body) {
      if (camTimer) { clearInterval(camTimer); camTimer = null; }
      camTitle.textContent = "camera (offline)";
      camStats.textContent = "no USB camera detected — retrying...";
      setTimeout(() => { if (camSec.open && mySession === camSession) startH264Stream(camTier); }, 2000);
      return;
    }
    camVid.play().catch(() => {});
    const reader = r.body.getReader();
    while (mySession === camSession) {
      const { done, value } = await reader.read();
      if (done) break;
      bytesWin += value.byteLength;
      queue.push(value);
      pump();
    }
    if (mySession === camSession && camSec.open) {
      if (camTimer) { clearInterval(camTimer); camTimer = null; }
      camTitle.textContent = "camera (offline)";
      camStats.textContent = "camera disconnected — waiting for USB camera...";
      setTimeout(() => { if (camSec.open && mySession === camSession) startH264Stream(camTier); }, 2000);
    }
  } catch (e) {
    if (e.name !== "AbortError" && mySession === camSession) {
      if (camTimer) { clearInterval(camTimer); camTimer = null; }
      camTitle.textContent = "camera (offline)";
      camStats.textContent = "stream interrupted — retrying...";
      setTimeout(() => { if (camSec.open && mySession === camSession) startH264Stream(camTier); }, 2000);
    }
  }
}

camSec.addEventListener("toggle", () => {
  if (camSec.open) {
    startH264Stream(camTier);
  } else {
    stopH264Stream();
  }
});

function pickApj() { apjIn.value = ""; apjIn.click(); }
function uploadApj(file) {
  if (!file) return;
  if (!confirm("Flash " + file.name + " to the flight controller now?")) return;
  flashBtn.disabled = true;
  msg.textContent = "uploading " + file.name + "...";
  const xhr = new XMLHttpRequest();
  xhr.open("POST", "/flash");
  xhr.setRequestHeader("X-Filename", encodeURIComponent(file.name));
  xhr.onload = () => {
    try { const d = JSON.parse(xhr.responseText); msg.textContent = d.message || "done"; }
    catch { msg.textContent = "status " + xhr.status; }
    pollStatus();
  };
  xhr.onerror = () => { msg.textContent = "upload error"; pollStatus(); };
  xhr.send(file);
}
async function runUpdate() {
  if (!confirm("Git pull & run setup_pi.sh to update and restart Pi services?")) return;
  updBtn.disabled = true;
  msg.textContent = "updating pi software...";
  try {
    const r = await fetch("/system/update", { method: "POST" });
    const d = await r.json();
    msg.textContent = d.message || "updating...";
  } catch { msg.textContent = "restarting..."; }
  setTimeout(pollStatus, 4000);
}
async function toggleSim() {
  const url = simRunning ? "/sim/stop" : "/sim/start";
  const r = await fetch(url, { method: "POST" });
  const d = await r.json();
  msg.textContent = d.message || "ok";
  setTimeout(() => { pollStatus(); loadParams(); }, 1000);
}
async function refreshParams() {
  await fetch("/params/refresh", { method: "POST" });
  msg.textContent = "requested param list";
  setTimeout(loadParams, 2000);
}
async function loadParams() {
  try {
    const r = await fetch("/params");
    allParams = await r.json();
    renderParams();
  } catch {}
}
function renderParams() {
  const f = qEl.value.trim().toUpperCase();
  const keys = Object.keys(allParams).sort().filter(k => !f || k.includes(f));
  pcount.textContent = `params: ${keys.length} / ${Object.keys(allParams).length}`;
  ptbl.innerHTML = keys.slice(0, 400).map(k => `<tr><td>${k}</td><td class="v">${allParams[k]}</td></tr>`).join("");
}
async function pollStatus() {
  try {
    const r = await fetch("/status");
    const d = await r.json();
    flashBtn.disabled = !d.can_flash;
    updBtn.disabled = !d.can_flash;
    simRunning = !!d.sim_running;
    simBtn.textContent = simRunning ? "stop flight sim" : "start flight sim";
    simBtn.disabled = !!d.usb_fc && !simRunning;
    if (!camSec.open && d.camera) {
      camTitle.textContent = d.camera.present ? `camera (${d.camera.source} ready)` : "camera (offline)";
    }
    const v = d.voltage != null ? d.voltage.toFixed(2) + " V" : "-";
    st.innerHTML = `<div class="row"><span>fc: ${d.connected ? "connected" : "offline"}</span><span>mode: ${d.mode}</span><span>${d.armed ? "ARMED" : "disarmed"}</span><span>batt: ${v}</span><span>alt: ${d.alt_rel} m</span><span>gs: ${d.groundspeed} m/s</span><span>rev: ${d.git_rev}</span><span>guard: ${d.flash_guard}</span></div>`;
    const combined = []
      .concat(d.flash_log || [])
      .concat(d.update_log ? ["--- update.log ---", d.update_log] : []);
    if (combined.length) {
      logTitle.textContent = `logs (${combined.length})`;
      logEl.textContent = combined.join("\\n");
      logEl.scrollTop = logEl.scrollHeight;
    }
    if (d.params_loaded !== Object.keys(allParams).length && d.params_loaded > 0) loadParams();
  } catch { st.textContent = "server offline"; }
}
pollStatus();
loadParams();
setInterval(pollStatus, 2000);
</script>
</body>
</html>
""".encode("utf-8")


class Handler(BaseHTTPRequestHandler):
    def _json(self, code: int, obj: dict):
        b = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        p = self.path.split("?", 1)[0]
        if p in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(INDEX_HTML)))
            self.end_headers()
            self.wfile.write(INDEX_HTML)
            return
        if p == "/status":
            self._json(200, FC.status_dict())
            return
        if p == "/params":
            with FC.lock:
                self._json(200, dict(FC.params))
            return
        if p == "/camera/h264":
            if not CAM.device_present():
                self._json(503, {"ok": False, "error": f"{CAM.dev} not connected"})
                return
            qs = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
            tier = int(qs.get("tier", ["3"])[0])
            res_ov = qs.get("res", [None])[0]
            fps_ov = int(qs["fps"][0]) if "fps" in qs else None
            self.send_response(200)
            self.send_header("Content-Type", "video/mp4")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            try:
                for chunk in CAM.stream_fmp4(tier, res_override=res_ov, fps_override=fps_ov):
                    self.wfile.write(chunk)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            return
        if p == "/camera/photo":
            data, err = CAM.capture_photo(1920, 1080)
            if data is None:
                self._json(503, {"ok": False, "error": err})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if p == "/params.param":
            with FC.lock:
                lines = [f"{k},{v}" for k, v in sorted(FC.params.items())]
            body = ("\n".join(lines) + "\n").encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="fc-{int(time.time())}.param"')
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404, "Not found")

    def do_POST(self):
        p = self.path.split("?", 1)[0]
        if p == "/params/refresh":
            FC.req_params_event.set()
            self._json(200, {"ok": True})
            return
        if p == "/system/update":
            ok, code, msg = FC.start_update()
            self._json(code, {"ok": ok, "message": msg})
            return
        if p == "/sim/start":
            ok, code, msg = FC.start_sim()
            self._json(code, {"ok": ok, "message": msg})
            return
        if p == "/sim/stop":
            ok, code, msg = FC.stop_sim()
            self._json(code, {"ok": ok, "message": msg})
            return
        if p == "/camera/stop":
            CAM.stop()
            self._json(200, {"ok": True})
            return
        if p != "/flash":
            self.send_error(404, "Not found")
            return
        ok, reason = FC.can_flash()
        if not ok:
            self._json(409, {"ok": False, "message": reason})
            return
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 8 * 1024 * 1024:
            self._json(400, {"ok": False, "message": "invalid upload size"})
            return
        raw_name = urllib.parse.unquote(self.headers.get("X-Filename", "firmware.apj"))
        safe_name = re.sub(r"[^A-Za-z0-9._-]", "_", Path(raw_name).name)
        if not safe_name.lower().endswith(".apj"):
            self._json(400, {"ok": False, "message": "only .apj firmware files allowed"})
            return
        dest = UPLOAD_DIR / f"{int(time.time())}_{safe_name}"
        rem = length
        with dest.open("wb") as f:
            while rem > 0:
                chunk = self.rfile.read(min(65536, rem))
                if not chunk:
                    break
                f.write(chunk)
                rem -= len(chunk)
        ok, code, msg = FC.start_flash(dest)
        self._json(code, {"ok": ok, "message": msg})

    def log_message(self, fmt, *args):
        pass


if __name__ == "__main__":
    threading.Thread(target=FC.mav_loop, daemon=True).start()
    print(f"fc-flash-server listening on http://{HOST}:{PORT}", flush=True)
    ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
