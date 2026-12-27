# Tailsitter Software (WARNING: ALL AI GENERATED)

## Structure
- **[ardupilot/tailsitter_h743.param](ardupilot/tailsitter_h743.param)** — ArduPlane QuadPlane Copter-Tailsitter baseline for the MicoAir H743 V2 (`Roll180Yaw45` top mount, 4-motor differential thrust, `12 m/s` cruise, Zeee 3S 3200mAh failsafes, `FS_GCS_ENABL=3` to finish `AUTO` missions on LTE dropout).
- **[flight_server/](flight_server/)** — Raspberry Pi 4 companion stack (3 independent `systemd` services):
  - `mavlink-router.service` — bridges H743 USB (`/dev/ttyACM0`) ↔ QGroundControl from **any tailnet device** (`0.0.0.0:14550` UDP + `:5760` TCP) + local `:14551`.
  - `fc-flash-server.service` (`:8085`) — minimal 2-color monochrome web UI showing live FC state, searchable ArduPilot parameters + `.param` download, safe `.apj` USB firmware reflashing, and **1-click Pi self-update** (`git pull --ff-only` + `setup_pi.sh`). Both flashing and Pi updates are **strictly blocked whenever armed, moving `>= 1 m/s`, or airborne `>= 2 m`**.
  - `lte-watchdog.service` — pings `1.1.1.1` and checks `tailscale status` every `15 s`, auto-recovering LTE/Tailscale on sustained dropouts.
  - `tailsitter_sim.py` — 6-DOF QuadPlane Copter-Tailsitter flight simulator with Copernicus DEM ground elevation, realistic vertical ↔ horizontal transitions, QGC mission (`AUTO`) & `GUIDED` execution, and Virtual Joystick control (`tcp:127.0.0.1:5760`).
- **[tile_server/](tile_server/)** — QGroundControl compositing cell-tower tile server (`:8086`):
  - Configured via `tile_server/.env` (`TILES_DIRS` supports one or more colon-separated tile root paths).
  - Composites a disk-cached basemap (`sat`, `osm`, `topo`) with pre-rendered cell-tower PNGs (`LTE`, `NR`, `UMTS`, `GSM`, `CDMA`) and supports overzoom up to `z19`.
  - Run with `python3 tile_server/qgc_tile_server.py` and set QGC's **Custom Map URL** to `http://127.0.0.1:8086/qgc/{z}/{x}/{y}.png` (or `/qgc/sat/LTE+NR/{z}/{x}/{y}.png`).

## Initial Setup on the Raspberry Pi 4 (Git Repo)
Clone the repo once on the Pi and run `setup_pi.sh`:
```bash
sudo git clone https://github.com/winstonsapps/tailsitter.git /opt/tailsitter-software
cd /opt/tailsitter-software/flight_server
sudo ./setup_pi.sh
```
`setup_pi.sh` records the git checkout path in `/etc/default/tailsitter-pi`, installs `/usr/local/bin/update-tailsitter-pi.sh`, and starts all 3 services.

## Remote Access & 1-Click Updates
From **any device on your tailnet** (desktop, laptop, phone):
- **Params, Safe Flash & Pi Update UI:** `http://<pi-tailnet-name>:8085`
  - Push changes to git from your PC, then click **`git pull & update pi`** on `:8085` (only allowed on the ground / disarmed).
  - The server launches `update-tailsitter-pi.sh` via `systemd-run --unit=tailsitter-self-update --collect`, which runs `git pull --ff-only` and `SKIP_APT=1 bash setup_pi.sh` so services update and restart cleanly without killing the updater mid-run.
- **QGroundControl:** add a Comm Link → **TCP** `<pi-tailnet-name>:5760` *(or **UDP** `<pi-tailnet-name>:14550`)*
