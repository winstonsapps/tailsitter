#!/usr/bin/env python3
"""
Adaptive-bitrate H.264 fragmented-MP4 (fMP4 / MSE) streamer + 1080p photo capture
for Raspberry Pi 4 + USB UVC camera (e.g. DJI Osmo Action 5 Pro).

- Auto mode: adapts across 6 H.264 tiers (1280x720@1200k down to 240x136@40k).
- Manual mode: client can override resolution and/or FPS independently.
- Photo capture: grabs a single native 1920x1080 JPEG frame directly from /dev/video0.
"""

from __future__ import annotations

import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Iterator

VIDEO_DEV = os.environ.get("CAM_DEV", "/dev/video0")
CAPTURE_W = int(os.environ.get("CAM_W", "1280"))
CAPTURE_H = int(os.environ.get("CAM_H", "720"))
CAPTURE_FPS = int(os.environ.get("CAM_FPS", "30"))

# 6-step H.264 adaptive bitrate ladder:
# (tier_id, name, width, height, fps, bitrate_kbps, min_link_kbps)
H264_TIERS = [
    (0, "edge-40k",   240, 136,  8,   40,    0),
    (1, "3g-80k",     320, 180, 12,   80,  110),
    (2, "low-160k",   480, 270, 15,  160,  220),
    (3, "mid-350k",   640, 360, 18,  350,  460),
    (4, "4g-700k",    854, 480, 20,  700,  900),
    (5, "hd-1200k",  1280, 720, 20, 1200, 1550),
]

ALLOWED_RES = {
    "1920x1080": (1920, 1080),
    "1280x720":  (1280, 720),
    "854x480":   (854, 480),
    "640x360":   (640, 360),
    "480x270":   (480, 270),
    "320x180":   (320, 180),
    "240x136":   (240, 136),
}


def estimate_kbps(w: int, h: int, fps: int) -> int:
    # Scales cleanly from ~40k at 240x136@8 up to ~2500k at 1920x1080@30
    pixels_per_sec = w * h * fps
    kbps = int(round((pixels_per_sec / (1280 * 720 * 20)) * 1200))
    return max(40, min(3000, kbps))


class AdaptiveCamera:
    def __init__(self, dev: str = VIDEO_DEV):
        self.dev = dev
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.gen: int = 0
        self.active_tier: int = 3
        self.active_res: str = "640x360"
        self.active_fps: int = 18
        self.active_kbps: int = 350
        self.last_error: str = ""

    def device_present(self) -> bool:
        return Path(self.dev).exists()

    def _kill_locked(self) -> None:
        p = self.proc
        self.proc = None
        if p is not None and p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=1.5)
            except Exception:
                p.kill()
                try:
                    p.wait(timeout=1.0)
                except Exception:
                    pass

    def stop(self) -> None:
        with self.lock:
            self.gen += 1
            self._kill_locked()

    def tier_info(self, tier_idx: int) -> dict:
        idx = max(0, min(len(H264_TIERS) - 1, tier_idx))
        tid, name, w, h, fps, kbps, min_link = H264_TIERS[idx]
        return {
            "tier": tid,
            "name": name,
            "width": w,
            "height": h,
            "res": f"{w}x{h}",
            "fps": fps,
            "kbps": kbps,
            "min_link_kbps": min_link,
        }

    def capture_photo(self, w: int = 1920, h: int = 1080) -> tuple[bytes | None, str]:
        if not self.device_present():
            return None, f"{self.dev} not connected"

        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{w}x{h}",
            "-framerate", "30",
            "-i", self.dev,
            "-frames:v", "1",
            "-c:v", "copy",
            "-f", "image2",
            "pipe:1",
        ]
        with self.lock:
            self.gen += 1
            self._kill_locked()
            time.sleep(0.1)
            try:
                res = subprocess.run(cmd, capture_output=True, timeout=6)
                if res.returncode == 0 and res.stdout.startswith(b"\xff\xd8"):
                    return res.stdout, ""
                err = (res.stderr or b"").decode("utf-8", "replace").strip() or "no JPEG frame returned"
                self.last_error = err[:200]
                return None, self.last_error
            except Exception as e:
                self.last_error = str(e)[:200]
                return None, self.last_error

    def stream_fmp4(
        self,
        tier_idx: int = 3,
        res_override: str | None = None,
        fps_override: int | None = None,
    ) -> Iterator[bytes]:
        if not self.device_present():
            with self.lock:
                self.last_error = f"{self.dev} not connected"
            return

        info = self.tier_info(tier_idx)
        w, h = info["width"], info["height"]
        fps = info["fps"]
        kbps = info["kbps"]

        custom = False
        if res_override and res_override in ALLOWED_RES:
            w, h = ALLOWED_RES[res_override]
            custom = True
        if fps_override is not None and 1 <= fps_override <= 30:
            fps = fps_override
            custom = True
        if custom:
            kbps = estimate_kbps(w, h, fps)

        cap_w, cap_h = (1920, 1080) if w > 1280 else (CAPTURE_W, CAPTURE_H)
        cap_fps = 25 if fps <= 25 else 30
        gop = max(4, fps)  # 1s GOP for better P-frame compression; frag_every_frame flushes every frame immediately!

        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-fflags", "nobuffer",
            "-flags", "low_delay",
            "-probesize", "32768",
            "-analyzeduration", "0",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{cap_w}x{cap_h}",
            "-framerate", str(cap_fps),
            "-i", self.dev,
            "-an",
            "-vf", f"scale={w}:{h}:flags=fast_bilinear,format=yuv420p",
            "-r", str(fps),
            "-c:v", "libx264",
            "-preset", "ultrafast",
            "-tune", "zerolatency",
            "-profile:v", "baseline",
            "-level:v", "4.0",
            "-threads", "4",
            "-b:v", f"{kbps}k",
            "-maxrate", f"{int(kbps * 1.2)}k",
            "-bufsize", f"{kbps}k",
            "-g", str(gop),
            "-keyint_min", str(gop),
            "-sc_threshold", "0",
            "-movflags", "frag_every_frame+empty_moov+default_base_moof",
            "-flush_packets", "1",
            "-f", "mp4",
            "pipe:1",
        ]

        with self.lock:
            self.gen += 1
            my_gen = self.gen
            self._kill_locked()
            time.sleep(0.08)
            self.active_tier = info["tier"]
            self.active_res = f"{w}x{h}"
            self.active_fps = fps
            self.active_kbps = kbps
            self.last_error = ""
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                )
            except Exception as e:
                self.last_error = f"ffmpeg failed: {e}"
                return
            self.proc = proc

        try:
            assert proc.stdout is not None
            fd = proc.stdout.fileno()
            while True:
                # Unbuffered os.read returns immediately on every flushed frame (no 8KB fill delay!)
                chunk = os.read(fd, 4096)
                if not chunk:
                    break
                yield chunk
        finally:
            with self.lock:
                if self.gen == my_gen:
                    self._kill_locked()
                elif proc.poll() is None:
                    proc.terminate()

    def status(self) -> dict:
        with self.lock:
            return {
                "device": self.dev,
                "present": self.device_present(),
                "streaming": self.proc is not None and self.proc.poll() is None,
                "codec": "h264-fmp4",
                "tier": self.active_tier,
                "res": self.active_res,
                "fps": self.active_fps,
                "kbps": self.active_kbps,
                "error": self.last_error,
            }
