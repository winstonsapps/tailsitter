#!/usr/bin/env python3
"""
Adaptive-bitrate H.264 fragmented-MP4 (fMP4 / MSE) streamer + full-res photo capture
for Raspberry Pi 4.

Auto-detects camera source:
  1. USB UVC camera (/dev/video0, e.g. DJI Action 5 / webcam) -> ffmpeg + libx264 ultrafast
  2. Raspberry Pi CSI camera (rpicam-vid / rpicam-still)      -> native Pi hardware H.264!

- Auto mode: adapts across 6 H.264 tiers (1280x720@1200k down to 240x136@40k).
- Manual mode: client can override resolution and/or FPS independently.
- Photo capture: native 1920x1080 JPEG on USB, or full-sensor native JPEG on CSI.
"""

from __future__ import annotations

import os
import shutil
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
    pixels_per_sec = w * h * fps
    kbps = int(round((pixels_per_sec / (1280 * 720 * 20)) * 1200))
    return max(40, min(3000, kbps))


class AdaptiveCamera:
    def __init__(self, dev: str = VIDEO_DEV):
        self.dev = dev
        self.lock = threading.Lock()
        self.procs: list[subprocess.Popen] = []
        self.gen: int = 0
        self.active_tier: int = 3
        self.active_res: str = "640x360"
        self.active_fps: int = 18
        self.active_kbps: int = 350
        self.last_error: str = ""
        self._csi_cache: tuple[float, bool] = (0.0, False)

    def _has_csi_camera(self) -> bool:
        now = time.time()
        ts, cached = self._csi_cache
        if now - ts < 4.0:
            return cached
        hello = shutil.which("rpicam-hello") or shutil.which("libcamera-hello")
        if not hello:
            self._csi_cache = (now, False)
            return False
        try:
            res = subprocess.run(
                [hello, "--list-cameras"],
                capture_output=True, text=True, timeout=2.5,
            )
            out = (res.stdout or "") + "\n" + (res.stderr or "")
            found = ("No cameras available" not in out) and ("\n0 :" in out or "0 : " in out)
        except Exception:
            found = False
        self._csi_cache = (now, found)
        return found

    def detect_source(self) -> str | None:
        """Returns 'usb', 'csi', or None."""
        if Path(self.dev).exists():
            return "usb"
        if self._has_csi_camera():
            return "csi"
        return None

    def device_present(self) -> bool:
        return self.detect_source() is not None

    def _kill_locked(self) -> None:
        procs = self.procs
        self.procs = []
        for p in procs:
            if p.poll() is None:
                p.terminate()
        for p in procs:
            if p.poll() is None:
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
        src = self.detect_source()
        if src is None:
            return None, "no USB or CSI camera detected"

        if src == "csi":
            still = shutil.which("rpicam-still") or shutil.which("libcamera-still")
            if not still:
                return None, "rpicam-still not installed"
            cmd = [still, "--nopreview", "--immediate", "-q", "92", "-o", "-"]
        else:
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
            time.sleep(0.12)
            try:
                res = subprocess.run(cmd, capture_output=True, timeout=8)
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
        src = self.detect_source()
        if src is None:
            with self.lock:
                self.last_error = "no USB or CSI camera detected"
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

        gop = max(4, fps)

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
                if src == "csi":
                    vid = shutil.which("rpicam-vid") or shutil.which("libcamera-vid")
                    if not vid:
                        self.last_error = "rpicam-vid not installed"
                        return
                    # Pi CSI hardware H.264 encoder -> zero-copy fMP4 muxer
                    p_cam = subprocess.Popen(
                        [
                            vid,
                            "--nopreview",
                            "--codec", "h264",
                            "--inline",
                            "--flush",
                            "--profile", "baseline",
                            "--level", "4",
                            "--width", str(w),
                            "--height", str(h),
                            "--framerate", str(fps),
                            "--bitrate", str(kbps * 1000),
                            "--intra", str(gop),
                            "-t", "0",
                            "-o", "-",
                        ],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        bufsize=0,
                    )
                    p_mux = subprocess.Popen(
                        [
                            "ffmpeg",
                            "-hide_banner",
                            "-loglevel", "error",
                            "-fflags", "nobuffer",
                            "-flags", "low_delay",
                            "-probesize", "32768",
                            "-analyzeduration", "0",
                            "-framerate", str(fps),
                            "-f", "h264",
                            "-i", "pipe:0",
                            "-c:v", "copy",
                            "-movflags", "frag_every_frame+empty_moov+default_base_moof",
                            "-flush_packets", "1",
                            "-f", "mp4",
                            "pipe:1",
                        ],
                        stdin=p_cam.stdout,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        bufsize=0,
                    )
                    if p_cam.stdout:
                        p_cam.stdout.close()
                    self.procs = [p_cam, p_mux]
                    out_proc = p_mux
                else:
                    cap_w, cap_h = (1920, 1080) if w > 1280 else (CAPTURE_W, CAPTURE_H)
                    cap_fps = 25 if fps <= 25 else 30
                    p_ff = subprocess.Popen(
                        [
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
                        ],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        bufsize=0,
                    )
                    self.procs = [p_ff]
                    out_proc = p_ff
            except Exception as e:
                self.last_error = f"camera launch failed: {e}"
                self._kill_locked()
                return

        try:
            assert out_proc.stdout is not None
            fd = out_proc.stdout.fileno()
            while True:
                chunk = os.read(fd, 4096)
                if not chunk:
                    break
                yield chunk
        finally:
            with self.lock:
                if self.gen == my_gen:
                    self._kill_locked()

    def status(self) -> dict:
        src = self.detect_source()
        with self.lock:
            return {
                "device": "rpicam-csi" if src == "csi" else self.dev,
                "source": src or "none",
                "present": src is not None,
                "streaming": any(p.poll() is None for p in self.procs),
                "codec": "h264-hw-csi" if src == "csi" else "h264-fmp4",
                "tier": self.active_tier,
                "res": self.active_res,
                "fps": self.active_fps,
                "kbps": self.active_kbps,
                "error": self.last_error,
            }
