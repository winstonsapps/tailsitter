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
        self.mock_proc = None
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

    def mock_running(self) -> bool:
        return self.mock_proc is not None and self.mock_proc.poll() is None

    def start_mock(self):
        if Path("/dev/ttyACM0").exists():
            return False, 409, "BLOCKED: real FC detected on /dev/ttyACM0"
        if self.mock_running():
            return True, 200, "mock fc already running"
        mock_script = Path("/opt/fc-flash-server/mock_fc.py")
        if not mock_script.is_file():
            mock_script = REPO_DIR / "flight_server" / "mock_fc.py"
        param_file = REPO_DIR / "ardupilot" / "tailsitter_h743.param"
        cmd = ["/usr/bin/python3", str(mock_script), "--params", str(param_file)]
        self.mock_proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.log("Started indoor mock_fc.py (tcp:127.0.0.1:5760)")
        return True, 200, "mock fc started"

    def stop_mock(self):
        if self.mock_running():
            self.mock_proc.terminate()
            try:
                self.mock_proc.wait(timeout=3)
            except Exception:
                self.mock_proc.kill()
        self.mock_proc = None
        with self.lock:
            self.connected = False
            self.params.clear()
        self.log("Stopped mock_fc.py")
        return True, 200, "mock fc stopped"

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
                "mock_running": self.mock_running(),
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
  .bar { display: flex; gap: 12px; padding: 8px 0 4px; flex-wrap: wrap; align-items: center; }
  a, button, select, input[type=text] { background: #ffffff; color: #000000; border: none; border-top: 1px solid #000000; border-bottom: 1px solid #000000; padding: 4px 10px; font: inherit; text-decoration: none; cursor: pointer; }
  input[type=text] { cursor: text; min-width: 220px; }
  a:hover, button:hover { background: #000000; color: #ffffff; }
  button:disabled { opacity: 0.35; cursor: not-allowed; }
  button:disabled:hover { background: #ffffff; color: #000000; }
  #camImg { display: block; width: 100%; max-width: 960px; background: #000000; border-bottom: 1px solid #000000; margin-top: 6px; image-rendering: auto; }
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
  <div class="box" id="st">connecting...</div>

  <details id="camSec">
    <summary><span id="camTitle">camera</span></summary>
    <div class="bar">
      <select id="camMode" onchange="setCamMode(this.value)">
        <option value="auto">mode: auto (adaptive)</option>
        <option value="6">T6: 1280x720 raw</option>
        <option value="5">T5: 960x540 q65</option>
        <option value="4">T4: 640x360 q55</option>
        <option value="3">T3: 480x270 q42</option>
        <option value="2">T2: 320x180 q30</option>
        <option value="1">T1: 240x135 q22</option>
        <option value="0">T0: 160x90 gray q15</option>
      </select>
      <span id="camStats">open dropdown to start adaptive stream</span>
    </div>
    <img id="camImg" alt="camera stream" style="display:none">
  </details>

  <details open id="ctrlSec">
    <summary><span>controls</span></summary>
    <div class="bar">
      <button type="button" id="flashBtn" onclick="pickApj()">upload &amp; flash .apj</button>
      <input type="file" id="apjIn" accept=".apj" onchange="uploadApj(this.files[0])">
      <button type="button" id="updBtn" onclick="runUpdate()">git pull &amp; update pi</button>
      <button type="button" id="mockBtn" onclick="toggleMock()">start mock fc</button>
      <button type="button" onclick="refreshParams()">reload params</button>
      <a href="/params.param">download .param</a>
      <span id="msg"></span>
    </div>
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
const mockBtn = document.getElementById("mockBtn");
let mockRunning = false;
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
const camImg = document.getElementById("camImg");
let allParams = {};
let camActive = false;
let camLastBytes = 0;
let camLastRxMs = 0;
let camObjUrl = null;
let camFpsEma = 0;
let camPrevTs = 0;

async function setCamMode(mode) {
  await fetch("/camera/mode?mode=" + encodeURIComponent(mode), { method: "POST" });
}

async function camLoop() {
  if (!camActive) return;
  const t0 = performance.now();
  try {
    const qs = camLastBytes > 0 && camLastRxMs > 0
      ? `?last_bytes=${camLastBytes}&rx_ms=${camLastRxMs.toFixed(1)}&_=${Date.now()}`
      : `?_=${Date.now()}`;
    const r = await fetch("/camera/frame" + qs, { cache: "no-store" });
    if (!r.ok) {
      const err = await r.text();
      camStats.textContent = "camera unavailable: " + err.slice(0, 120);
      setTimeout(camLoop, 1000);
      return;
    }
    const blob = await r.blob();
    const t1 = performance.now();
    const rxMs = Math.max(1, t1 - t0);
    camLastBytes = blob.size;
    camLastRxMs = rxMs;

    if (camObjUrl) URL.revokeObjectURL(camObjUrl);
    camObjUrl = URL.createObjectURL(blob);
    camImg.src = camObjUrl;
    camImg.style.display = "block";

    const now = performance.now();
    if (camPrevTs > 0) {
      const instFps = 1000 / Math.max(1, now - camPrevTs);
      camFpsEma = camFpsEma ? (0.75 * camFpsEma + 0.25 * instFps) : instFps;
    }
    camPrevTs = now;

    const tier = r.headers.get("X-Cam-Tier") || "-";
    const tname = r.headers.get("X-Cam-Tier-Name") || "";
    const res = r.headers.get("X-Cam-Res") || "-";
    const q = r.headers.get("X-Cam-Q") || "-";
    const targetFps = parseFloat(r.headers.get("X-Cam-Fps") || "15");
    const encMs = r.headers.get("X-Cam-Encode-Ms") || "-";
    const bwKbps = r.headers.get("X-Cam-Bw-Kbps") || "-";
    const rawBytes = parseInt(r.headers.get("X-Cam-Raw-Bytes") || "0", 10);
    const ratio = rawBytes > 0 ? (rawBytes / Math.max(1, blob.size)).toFixed(1) + "x" : "-";

    camTitle.textContent = `camera (T${tier} ${tname} | ${res} | ${camFpsEma.toFixed(1)} fps | ${bwKbps} kbps)`;
    camStats.textContent = `T${tier} ${tname} | ${res} q${q} | ${(blob.size/1024).toFixed(1)} KB (${ratio}) | ${camFpsEma.toFixed(1)} fps | bw: ${bwKbps} kbps | pi enc: ${encMs} ms`;

    const minFrameMs = 1000 / Math.max(1, targetFps);
    const waitMs = Math.max(0, minFrameMs - rxMs);
    if (camActive) setTimeout(camLoop, waitMs);
  } catch (e) {
    camStats.textContent = "stream paused / reconnecting...";
    if (camActive) setTimeout(camLoop, 800);
  }
}

camSec.addEventListener("toggle", () => {
  camActive = camSec.open;
  if (camActive) {
    camPrevTs = 0;
    camLoop();
  } else {
    camTitle.textContent = "camera";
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
async function toggleMock() {
  const url = mockRunning ? "/mock/stop" : "/mock/start";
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
    mockRunning = !!d.mock_running;
    mockBtn.textContent = mockRunning ? "stop mock fc" : "start mock fc";
    mockBtn.disabled = !!d.usb_fc && !mockRunning;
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
        if p == "/camera/frame":
            qs = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
            last_bytes = int(qs["last_bytes"][0]) if "last_bytes" in qs else None
            rx_ms = float(qs["rx_ms"][0]) if "rx_ms" in qs else None
            data, meta = CAM.get_adapted_frame(last_bytes=last_bytes, rx_ms=rx_ms)
            if data is None:
                self._json(503, {"ok": False, **meta})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-Cam-Tier", str(meta["tier"]))
            self.send_header("X-Cam-Tier-Name", str(meta["tier_name"]))
            self.send_header("X-Cam-Res", str(meta["res"]))
            self.send_header("X-Cam-Q", str(meta["quality"]))
            self.send_header("X-Cam-Fps", str(meta["target_fps"]))
            self.send_header("X-Cam-Encode-Ms", str(meta["encode_ms"]))
            self.send_header("X-Cam-Bw-Kbps", str(meta["bw_kbps"]))
            self.send_header("X-Cam-Raw-Bytes", str(meta["raw_bytes"]))
            self.send_header("X-Cam-Mode", str(meta["mode"]))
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
        if p == "/mock/start":
            ok, code, msg = FC.start_mock()
            self._json(code, {"ok": ok, "message": msg})
            return
        if p == "/mock/stop":
            ok, code, msg = FC.stop_mock()
            self._json(code, {"ok": ok, "message": msg})
            return
        if p == "/camera/mode":
            qs = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
            mode = qs.get("mode", ["auto"])[0]
            CAM.set_mode(mode)
            self._json(200, {"ok": True, "camera": CAM.status()})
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
