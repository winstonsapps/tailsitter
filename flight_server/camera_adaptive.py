#!/usr/bin/env python3
"""
Adaptive-compression USB UVC camera streamer for Raspberry Pi 4.

- Captures MJPEG frames from /dev/video0 (e.g. DJI Osmo Action 5 Pro in Webcam mode)
  via ffmpeg `-c:v copy` (almost zero CPU when idle or passthrough).
- Runs a Pi-side EWMA bandwidth controller that dynamically selects resolution,
  JPEG quality, grayscale fallback, and target FPS across 7 tiers (from 1280x720@25fps
  down to 160x90 grayscale ~2 KB/frame for extreme LTE drops).
- Automatically pauses capture 6 s after the last client frame request so CPU stays ~0%
  when the camera dropdown is closed.
"""

from __future__ import annotations

import io
import os
import subprocess
import threading
import time
from pathlib import Path

try:
    from PIL import Image, ImageOps
    HAS_PIL = True
except Exception:
    HAS_PIL = False

VIDEO_DEV = os.environ.get("CAM_DEV", "/dev/video0")
CAPTURE_W = int(os.environ.get("CAM_W", "1280"))
CAPTURE_H = int(os.environ.get("CAM_H", "720"))
CAPTURE_FPS = int(os.environ.get("CAM_FPS", "30"))
IDLE_STOP_S = 6.0

# 7-step adaptive compression ladder:
# (tier_id, name, width, height, jpeg_quality, target_fps, grayscale, min_kbps_to_enter)
TIERS = [
    (0, "edge-gray", 160,  90, 15,  3, True,     0),
    (1, "slow-3g",   240, 135, 22,  5, False,   65),
    (2, "3g",        320, 180, 30,  8, False,  160),
    (3, "slow-4g",   480, 270, 42, 12, False,  360),
    (4, "fair-4g",   640, 360, 55, 15, False,  750),
    (5, "4g",        960, 540, 65, 20, False, 1500),
    (6, "hd-raw",   1280, 720, 85, 25, False, 3200),
]


class AdaptiveCamera:
    def __init__(self, dev: str = VIDEO_DEV):
        self.dev = dev
        self.lock = threading.Lock()
        self.latest_raw: bytes | None = None
        self.latest_seq: int = 0
        self.latest_ts: float = 0.0
        self.last_client_ts: float = 0.0
        self.proc: subprocess.Popen | None = None
        self.running = False
        self.last_error: str = ""

        # Pi-side adaptive bitrate controller state
        self.bw_kbps: float = 2000.0
        self.tier_idx: int = 4  # start mid-tier (640x360) and adapt rapidly
        self.last_tier_up: float = 0.0
        self.manual_tier: int | None = None  # None = auto

    def device_present(self) -> bool:
        return Path(self.dev).exists()

    def ensure_started(self) -> None:
        self.last_client_ts = time.time()
        with self.lock:
            if self.running:
                return
            if not self.device_present():
                self.last_error = f"{self.dev} not connected"
                return
            self.running = True
            self.last_error = ""
            threading.Thread(target=self._capture_loop, daemon=True).start()

    def _stop_proc(self) -> None:
        p = self.proc
        self.proc = None
        if p is not None and p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=2)
            except Exception:
                p.kill()

    def _capture_loop(self) -> None:
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{CAPTURE_W}x{CAPTURE_H}",
            "-framerate", str(CAPTURE_FPS),
            "-i", self.dev,
            "-c:v", "copy",
            "-f", "mjpeg",
            "pipe:1",
        ]
        try:
            self.proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
        except Exception as e:
            with self.lock:
                self.last_error = f"ffmpeg launch failed: {e}"
                self.running = False
            return

        buf = bytearray()
        SOI = b"\xff\xd8"
        EOI = b"\xff\xd9"
        try:
            assert self.proc.stdout is not None
            while True:
                if time.time() - self.last_client_ts > IDLE_STOP_S:
                    break
                chunk = self.proc.stdout.read(32768)
                if not chunk:
                    err = ""
                    if self.proc.stderr:
                        try:
                            err = self.proc.stderr.read().decode("utf-8", "replace").strip()
                        except Exception:
                            pass
                    if err:
                        with self.lock:
                            self.last_error = err[:240]
                    break
                buf.extend(chunk)
                # Extract the newest complete JPEG frame(s)
                while True:
                    start = buf.find(SOI)
                    if start < 0:
                        if len(buf) > 4:
                            del buf[:-2]
                        break
                    if start > 0:
                        del buf[:start]
                    end = buf.find(EOI, 2)
                    if end < 0:
                        if len(buf) > 2 * 1024 * 1024:
                            buf.clear()
                        break
                    frame = bytes(buf[: end + 2])
                    del buf[: end + 2]
                    with self.lock:
                        self.latest_raw = frame
                        self.latest_seq += 1
                        self.latest_ts = time.time()
                        self.last_error = ""
        finally:
            self._stop_proc()
            with self.lock:
                self.running = False

    def _update_bandwidth(self, last_bytes: int | None, rx_ms: float | None) -> None:
        if not last_bytes or not rx_ms or rx_ms <= 0:
            return
        # Instantaneous throughput in kilobits per second (kbps)
        inst_kbps = (last_bytes * 8.0) / rx_ms  # bytes*8 / ms == kbps
        now = time.time()
        with self.lock:
            # Fast drop (alpha=0.55) on congestion, smoother ramp-up (alpha=0.25)
            alpha = 0.55 if inst_kbps < self.bw_kbps else 0.25
            self.bw_kbps = (1.0 - alpha) * self.bw_kbps + alpha * inst_kbps

            if self.manual_tier is not None:
                self.tier_idx = max(0, min(len(TIERS) - 1, self.manual_tier))
                return

            # Pick target tier with hysteresis so it doesn't oscillate
            desired = 0
            for idx, *_rest, min_kbps in TIERS:
                if self.bw_kbps >= min_kbps:
                    desired = idx

            if desired < self.tier_idx:
                # Step down immediately on throttling!
                self.tier_idx = desired
            elif desired > self.tier_idx and (now - self.last_tier_up) >= 1.5:
                # Step up one tier at a time with 1.5 s hold
                self.tier_idx += 1
                self.last_tier_up = now

    def set_mode(self, mode: str) -> None:
        with self.lock:
            if mode == "auto":
                self.manual_tier = None
            else:
                try:
                    t = int(mode)
                    self.manual_tier = max(0, min(len(TIERS) - 1, t))
                    self.tier_idx = self.manual_tier
                except ValueError:
                    self.manual_tier = None

    def get_adapted_frame(
        self,
        last_bytes: int | None = None,
        rx_ms: float | None = None,
        override_tier: int | None = None,
    ) -> tuple[bytes | None, dict]:
        self.ensure_started()
        self._update_bandwidth(last_bytes, rx_ms)

        # Wait briefly on cold start for first frame
        deadline = time.time() + 2.5
        raw = None
        while time.time() < deadline:
            with self.lock:
                raw = self.latest_raw
                err = self.last_error
            if raw is not None or err:
                break
            time.sleep(0.03)

        with self.lock:
            tier_idx = self.tier_idx if override_tier is None else max(0, min(len(TIERS) - 1, override_tier))
            bw_kbps = round(self.bw_kbps, 1)
            err = self.last_error
            mode = "auto" if self.manual_tier is None else f"t{self.manual_tier}"

        tid, name, w, h, q, fps, gray, _ = TIERS[tier_idx]
        if raw is None:
            return None, {"error": err or "waiting for camera frame...", "tier": tid, "bw_kbps": bw_kbps}

        t0 = time.monotonic()
        # Tier 6 (hd-raw) or no PIL -> zero-copy passthrough of camera's native MJPG
        if tid == 6 or not HAS_PIL:
            out = raw
        else:
            with Image.open(io.BytesIO(raw)) as im:
                im.draft("RGB", (w, h))  # libjpeg-turbo fast DCT downscale!
                if gray:
                    im = ImageOps.grayscale(im)
                else:
                    im = im.convert("RGB")
                if im.size != (w, h):
                    im = im.resize((w, h), Image.Resampling.BILINEAR)
                buf = io.BytesIO()
                im.save(buf, format="JPEG", quality=q, optimize=False)
                out = buf.getvalue()
        enc_ms = round((time.monotonic() - t0) * 1000.0, 1)

        meta = {
            "tier": tid,
            "tier_name": name,
            "res": f"{w}x{h}",
            "quality": q,
            "target_fps": fps,
            "gray": gray,
            "bytes": len(out),
            "raw_bytes": len(raw),
            "encode_ms": enc_ms,
            "bw_kbps": bw_kbps,
            "mode": mode,
        }
        return out, meta

    def status(self) -> dict:
        with self.lock:
            tid, name, w, h, q, fps, gray, _ = TIERS[self.tier_idx]
            return {
                "device": self.dev,
                "present": self.device_present(),
                "streaming": self.running,
                "has_pil": HAS_PIL,
                "tier": tid,
                "tier_name": name,
                "res": f"{w}x{h}",
                "quality": q,
                "target_fps": fps,
                "bw_kbps": round(self.bw_kbps, 1),
                "mode": "auto" if self.manual_tier is None else f"t{self.manual_tier}",
                "error": self.last_error,
            }
