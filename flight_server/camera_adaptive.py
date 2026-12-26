#!/usr/bin/env python3
"""
Adaptive-bitrate H.264 fragmented-MP4 (fMP4 / MSE) streamer for Raspberry Pi 4.

- Captures from /dev/video0 (e.g. DJI Osmo Action 5 Pro in Webcam mode).
- Encodes low-latency H.264 Constrained Baseline (`avc1.42E01E`) via libx264
  `ultrafast + zerolatency` (note: h264_v4l2m2m in FFmpeg 7.1 on Debian 13
  deadlocks on bcm2835-codec, whereas libx264 ultrafast runs real-time up to
  720p20 with 6-10x better compression than MJPEG).
- Supports 6 adaptive bitrate tiers from 1280x720 @ 1200 kbps down to
  240x135 @ 40 kbps (~5 KB/s for extreme LTE drops).
- Cleanly manages exclusive access to /dev/video0 across tier switches and
  stops ffmpeg immediately when the viewer disconnects (0% idle CPU).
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


class AdaptiveCamera:
    def __init__(self, dev: str = VIDEO_DEV):
        self.dev = dev
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.gen: int = 0
        self.active_tier: int = 3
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

    def stream_fmp4(self, tier_idx: int) -> Iterator[bytes]:
        if not self.device_present():
            with self.lock:
                self.last_error = f"{self.dev} not connected"
            return

        info = self.tier_info(tier_idx)
        w, h, fps, kbps = info["width"], info["height"], info["fps"], info["kbps"]
        gop = max(4, fps // 2)  # keyframe every ~0.5 s for low latency & fast switches

        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-fflags", "nobuffer",
            "-flags", "low_delay",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{CAPTURE_W}x{CAPTURE_H}",
            "-framerate", str(CAPTURE_FPS),
            "-i", self.dev,
            "-an",
            "-vf", f"scale={w}:{h},format=yuv420p",
            "-r", str(fps),
            "-c:v", "libx264",
            "-preset", "ultrafast",
            "-tune", "zerolatency",
            "-profile:v", "baseline",
            "-level:v", "3.0",
            "-b:v", f"{kbps}k",
            "-maxrate", f"{int(kbps * 1.2)}k",
            "-bufsize", f"{kbps}k",
            "-g", str(gop),
            "-keyint_min", str(gop),
            "-sc_threshold", "0",
            "-movflags", "frag_keyframe+empty_moov+default_base_moof",
            "-flush_packets", "1",
            "-f", "mp4",
            "pipe:1",
        ]

        with self.lock:
            self.gen += 1
            my_gen = self.gen
            self._kill_locked()
            time.sleep(0.08)  # let v4l2 release /dev/video0 cleanly
            self.active_tier = info["tier"]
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
            while True:
                chunk = proc.stdout.read(8192)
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
            info = self.tier_info(self.active_tier)
            return {
                "device": self.dev,
                "present": self.device_present(),
                "streaming": self.proc is not None and self.proc.poll() is None,
                "codec": "h264-fmp4",
                "tier": info["tier"],
                "tier_name": info["name"],
                "res": info["res"],
                "fps": info["fps"],
                "kbps": info["kbps"],
                "error": self.last_error,
            }
