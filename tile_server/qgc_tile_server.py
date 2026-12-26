#!/usr/bin/env python3
"""
QGroundControl Custom Compositing Tile Server.

Composites a cached basemap (Esri Satellite, OpenStreetMap, or OpenTopoMap)
with pre-rendered transparent cell-tower PNG tiles from one or more directories
configured in `.env`, and always returns a 200 OK 256x256 PNG for QGC.

Endpoints:
  GET /                                    -> minimal status & copy-paste QGC URLs
  GET /health                              -> JSON status
  GET /qgc/<z>/<x>/<y>.png                 -> uses DEFAULT_BASE + DEFAULT_RADIOS
  GET /qgc/<base>/<radios>/<z>/<x>/<y>.png -> e.g. /qgc/sat/LTE+NR/12/2211/1388.png
"""

from __future__ import annotations

import io
import json
import os
import re
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image

SCRIPT_DIR = Path(__file__).resolve().parent
ENV_PATH = SCRIPT_DIR / ".env"

BASEMAP_URLS: dict[str, str] = {
    "sat": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
    "osm": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
    "topo": "https://tile.opentopomap.org/{z}/{x}/{y}.png",
}

USER_AGENT = "TailsitterQGCTileServer/1.0 (+https://qgroundcontrol.com)"


def load_dotenv(path: Path) -> None:
    if not path.is_file():
        return
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        k = k.strip()
        v = v.strip().strip('"').strip("'")
        os.environ.setdefault(k, v)


load_dotenv(ENV_PATH)

TILES_DIRS: list[Path] = [
    Path(os.path.expanduser(p.strip()))
    for p in os.environ.get("TILES_DIRS", "").split(":")
    if p.strip()
]
CACHE_DIR = Path(os.path.expanduser(os.environ.get("CACHE_DIR", "~/.cache/tailsitter-qgc-tiles")))
HOST = os.environ.get("HOST", "0.0.0.0")
PORT = int(os.environ.get("PORT", "8086"))
DEFAULT_BASE = os.environ.get("DEFAULT_BASE", "sat").strip().lower()
DEFAULT_RADIOS = os.environ.get("DEFAULT_RADIOS", "LTE").strip()
OVERLAY_ALPHA = max(0.0, min(1.0, float(os.environ.get("OVERLAY_ALPHA", "1.0"))))
MAX_OVERZOOM = max(0, int(os.environ.get("MAX_OVERZOOM", "4")))

_fetch_locks_guard = threading.Lock()
_fetch_locks: dict[str, threading.Lock] = {}


def _lock_for(key: str) -> threading.Lock:
    with _fetch_locks_guard:
        lock = _fetch_locks.get(key)
        if lock is None:
            lock = threading.Lock()
            _fetch_locks[key] = lock
        return lock


def available_radios() -> list[str]:
    found: set[str] = set()
    for root in TILES_DIRS:
        if not root.is_dir():
            continue
        for child in root.iterdir():
            if child.is_dir() and not child.name.startswith("."):
                found.add(child.name)
    return sorted(found)


def fetch_basemap_tile(base: str, z: int, x: int, y: int) -> Image.Image:
    if base == "blank" or base not in BASEMAP_URLS:
        return Image.new("RGBA", (256, 256), (255, 255, 255, 255))

    cache_file = CACHE_DIR / base / str(z) / str(x) / f"{y}.img"
    if cache_file.is_file():
        try:
            with Image.open(cache_file) as im:
                return im.convert("RGBA").resize((256, 256), Image.Resampling.BILINEAR)
        except Exception:
            pass

    lock = _lock_for(f"{base}/{z}/{x}/{y}")
    with lock:
        if cache_file.is_file():
            try:
                with Image.open(cache_file) as im:
                    return im.convert("RGBA").resize((256, 256), Image.Resampling.BILINEAR)
            except Exception:
                pass

        url = BASEMAP_URLS[base].format(z=z, x=x, y=y)
        req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
        try:
            with urllib.request.urlopen(req, timeout=8) as resp:
                data = resp.read()
            cache_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = cache_file.with_suffix(".tmp")
            tmp.write_bytes(data)
            tmp.replace(cache_file)
            with Image.open(io.BytesIO(data)) as im:
                return im.convert("RGBA").resize((256, 256), Image.Resampling.BILINEAR)
        except (urllib.error.URLError, TimeoutError, OSError):
            return Image.new("RGBA", (256, 256), (32, 32, 32, 255))


def _load_overlay_exact(radio: str, z: int, x: int, y: int) -> Image.Image | None:
    for root in TILES_DIRS:
        p = root / radio / str(z) / str(x) / f"{y}.png"
        if p.is_file():
            try:
                with Image.open(p) as im:
                    return im.convert("RGBA")
            except Exception:
                continue
    return None


def load_overlay_tile(radio: str, z: int, x: int, y: int) -> Image.Image | None:
    im = _load_overlay_exact(radio, z, x, y)
    if im is not None:
        return im if im.size == (256, 256) else im.resize((256, 256), Image.Resampling.BILINEAR)

    # Overzoom fallback: crop & upscale nearest parent tile so towers stay visible at z16-z19
    for dz in range(1, MAX_OVERZOOM + 1):
        pz = z - dz
        if pz < 0:
            break
        scale = 1 << dz
        px = x >> dz
        py = y >> dz
        parent = _load_overlay_exact(radio, pz, px, py)
        if parent is not None:
            pw, ph = parent.size
            sub_w = pw / scale
            sub_h = ph / scale
            ox = (x - (px << dz)) * sub_w
            oy = (y - (py << dz)) * sub_h
            cropped = parent.crop((ox, oy, ox + sub_w, oy + sub_h))
            return cropped.resize((256, 256), Image.Resampling.BILINEAR)
    return None


def composite_tile(base: str, radios_spec: str, z: int, x: int, y: int) -> bytes:
    canvas = fetch_basemap_tile(base, z, x, y)

    if radios_spec.upper() == "ALL":
        radios = available_radios()
    elif radios_spec.upper() == "NONE":
        radios = []
    else:
        radios = [r.strip() for r in re.split(r"[+,]", radios_spec) if r.strip()]

    for radio in radios:
        overlay = load_overlay_tile(radio, z, x, y)
        if overlay is None:
            continue
        if OVERLAY_ALPHA < 1.0:
            r, g, b, a = overlay.split()
            a = a.point(lambda px: int(px * OVERLAY_ALPHA))
            overlay = Image.merge("RGBA", (r, g, b, a))
        canvas = Image.alpha_composite(canvas, overlay)

    buf = io.BytesIO()
    canvas.convert("RGB").save(buf, format="PNG", optimize=False)
    return buf.getvalue()


TILE_FULL_RE = re.compile(r"^/qgc/([a-zA-Z0-9_-]+)/([a-zA-Z0-9_+, -]+)/(\d+)/(\d+)/(\d+)\.png$")
TILE_SHORT_RE = re.compile(r"^/qgc/(\d+)/(\d+)/(\d+)\.png$")


def render_index_html(host_header: str) -> str:
    base_url = f"http://{host_header}"
    radios = available_radios()
    dirs_html = "<br>".join(str(d) for d in TILES_DIRS) or "(none configured)"
    radios_str = ", ".join(radios) or "(none found)"
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>qgc tile server</title>
<style>
*{{box-sizing:border-box;font-weight:400;border-radius:0;}}
body{{margin:24px;background:#fff;color:#000;font:13px/1.6 ui-monospace,SFMono-Regular,Menlo,monospace;max-width:780px;}}
h1{{font-size:15px;margin:0 0 16px;padding-bottom:6px;border-bottom:1px solid #000;}}
.row{{padding:8px 0;border-bottom:1px solid #000;}}
.label{{display:inline-block;width:140px;}}
code{{font-family:inherit;}}
pre{{margin:6px 0 0;padding:8px 0;white-space:pre-wrap;word-break:break-all;}}
</style>
</head>
<body>
<h1>qgc cell tower tile server</h1>
<div class="row"><span class="label">tiles_dirs</span>{dirs_html}</div>
<div class="row"><span class="label">radios</span>{radios_str}</div>
<div class="row"><span class="label">cache_dir</span>{CACHE_DIR}</div>
<div class="row"><span class="label">qgc custom url</span>
<pre>{base_url}/qgc/{{z}}/{{x}}/{{y}}.png
{base_url}/qgc/sat/LTE/{{z}}/{{x}}/{{y}}.png
{base_url}/qgc/sat/LTE+NR/{{z}}/{{x}}/{{y}}.png
{base_url}/qgc/osm/LTE/{{z}}/{{x}}/{{y}}.png</pre>
</div>
</body>
</html>
"""


class TileHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args) -> None:
        # Quiet per-tile spam unless debugging
        if os.environ.get("VERBOSE", "0") == "1":
            super().log_message(fmt, *args)

    def _send(self, code: int, content_type: str, body: bytes, cache_seconds: int = 0) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        if cache_seconds > 0:
            self.send_header("Cache-Control", f"public, max-age={cache_seconds}")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]

        if path == "/":
            host = self.headers.get("Host") or f"127.0.0.1:{PORT}"
            self._send(200, "text/html; charset=utf-8", render_index_html(host).encode("utf-8"))
            return

        if path == "/health":
            payload = {
                "status": "ok",
                "env_path": str(ENV_PATH),
                "tiles_dirs": [str(d) for d in TILES_DIRS],
                "available_radios": available_radios(),
                "cache_dir": str(CACHE_DIR),
                "default_base": DEFAULT_BASE,
                "default_radios": DEFAULT_RADIOS,
                "max_overzoom": MAX_OVERZOOM,
            }
            self._send(200, "application/json", json.dumps(payload, indent=2).encode("utf-8"))
            return

        m = TILE_FULL_RE.match(path)
        if m:
            base, radios_spec, z_s, x_s, y_s = m.groups()
            png = composite_tile(base.lower(), radios_spec, int(z_s), int(x_s), int(y_s))
            self._send(200, "image/png", png, cache_seconds=86400)
            return

        m = TILE_SHORT_RE.match(path)
        if m:
            z_s, x_s, y_s = m.groups()
            png = composite_tile(DEFAULT_BASE, DEFAULT_RADIOS, int(z_s), int(x_s), int(y_s))
            self._send(200, "image/png", png, cache_seconds=86400)
            return

        self._send(404, "text/plain; charset=utf-8", b"not found\n")


def main() -> None:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer((HOST, PORT), TileHandler)
    print(f"QGC Tile Server listening on http://{HOST}:{PORT}")
    print(f"  TILES_DIRS     = {[str(d) for d in TILES_DIRS]}")
    print(f"  Radios found   = {available_radios()}")
    print(f"  QGC Custom URL = http://127.0.0.1:{PORT}/qgc/{{z}}/{{x}}/{{y}}.png")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
