#!/usr/bin/env bash
# One-shot Raspberry Pi 4 setup for Tailsitter Companion Computer:
#   - mavlink-router.service (USB /dev/ttyACM0 <-> QGC over Tailscale/LTE + local :14551)
#   - fc-flash-server.service (web UI on :8085 for live params + safe disarmed .apj flashing)
#   - lte-watchdog.service (auto-recovers LTE/Tailscale on dropouts)
#
# Usage on Pi 4:
#   sudo ./setup_pi.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PI_USER="${SUDO_USER:-$(awk -F: '$3>=1000 && $3<60000 {print $1; exit}' /etc/passwd || true)}"
PI_USER="${PI_USER:-root}"
# Detect git repo root containing this script (defaults to /opt/tailsitter-software)
REPO_DIR="$(git -C "$SCRIPT_DIR" rev-parse --show-toplevel 2>/dev/null || echo /opt/tailsitter-software)"

if [ "${SKIP_APT:-0}" != "1" ]; then
  echo "=== 1. Installing dependencies ==="
  apt-get update -qq
  apt-get install -y -qq python3-serial python3-pip python3-pil ffmpeg git meson ninja-build pkg-config gcc g++ systemd libsystemd-dev curl
  pip3 install --break-system-packages -q pymavlink

  echo "=== 2. Installing Tailscale (if missing) ==="
  if ! command -v tailscale >/dev/null 2>&1; then
    curl -fsSL https://tailscale.com/install.sh | sh
  fi

  echo "=== 3. Building & installing mavlink-router (if missing) ==="
  if ! command -v mavlink-routerd >/dev/null 2>&1; then
    rm -rf /tmp/mavlink-router
    git clone --depth 1 --recurse-submodules https://github.com/mavlink-router/mavlink-router.git /tmp/mavlink-router
    (cd /tmp/mavlink-router && meson setup build . --prefix=/usr --buildtype=release -Dsystemdsystemunitdir= && ninja -C build && ninja -C build install)
    rm -rf /tmp/mavlink-router
  fi
fi

# Ensure camera adaptive-compression deps (ffmpeg + Pillow) are present even on fast updates
if ! command -v ffmpeg >/dev/null 2>&1 || ! python3 -c "import PIL" 2>/dev/null; then
  echo "=== Installing ffmpeg & python3-pil for adaptive camera ==="
  apt-get update -qq
  apt-get install -y -qq ffmpeg python3-pil
fi

mkdir -p /etc/mavlink-router /opt/fc-flash-server /var/lib/fc-flash-server/uploads
cp "$SCRIPT_DIR/mavlink-router.conf" /etc/mavlink-router/main.conf

echo "=== 4. Installing fc-flash-server (:8085), lte-watchdog & self-updater ==="
cp "$SCRIPT_DIR/apj_uploader.py" "$SCRIPT_DIR/fc_flash_server.py" "$SCRIPT_DIR/tailsitter_sim.py" "$SCRIPT_DIR/camera_adaptive.py" /opt/fc-flash-server/
chmod +x /opt/fc-flash-server/apj_uploader.py /opt/fc-flash-server/fc_flash_server.py /opt/fc-flash-server/tailsitter_sim.py /opt/fc-flash-server/camera_adaptive.py
cp "$SCRIPT_DIR/lte-watchdog.sh" /usr/local/bin/lte-watchdog.sh
cp "$SCRIPT_DIR/update_pi.sh" /usr/local/bin/update-tailsitter-pi.sh
cp "$SCRIPT_DIR/start-mavlink-router.sh" /usr/local/bin/start-mavlink-router.sh
chmod +x /usr/local/bin/lte-watchdog.sh /usr/local/bin/update-tailsitter-pi.sh /usr/local/bin/start-mavlink-router.sh
printf "REPO_DIR=%s\n" "$REPO_DIR" > /etc/default/tailsitter-pi
chown -R "$PI_USER:$PI_USER" /opt/fc-flash-server /var/lib/fc-flash-server
usermod -aG dialout,video "$PI_USER"

# Disable Wi-Fi power saving so MAVLink/video never micro-stutter on LAN/Wi-Fi
mkdir -p /etc/NetworkManager/conf.d
cat > /etc/NetworkManager/conf.d/99-wifi-no-powersave.conf <<EOF
[connection]
wifi.powersave = 2
EOF

# Allow fc-flash-server to stop/start mavlink-router and trigger the self-updater ONLY
cat > /etc/sudoers.d/fc-flash-server <<EOF
$PI_USER ALL=(root) NOPASSWD: /usr/bin/systemctl stop mavlink-router.service, /usr/bin/systemctl start mavlink-router.service, /usr/bin/systemd-run --unit=tailsitter-self-update --collect /usr/local/bin/update-tailsitter-pi.sh
EOF
chmod 0440 /etc/sudoers.d/fc-flash-server

# Auto-restart mavlink-router when a USB flight controller (/dev/ttyACM0) is plugged in
cat > /etc/udev/rules.d/99-tailsitter-fc.rules <<EOF
ACTION=="add", SUBSYSTEM=="tty", KERNEL=="ttyACM0", TAG+="systemd", ENV{SYSTEMD_WANTS}="mavlink-router.service", RUN+="/usr/bin/systemctl restart mavlink-router.service"
EOF
udevadm control --reload-rules 2>/dev/null || true

cat > /etc/systemd/system/mavlink-router.service <<EOF
[Unit]
Description=MAVLink Router (FC USB <-> QGC Tailscale/LTE)
After=network-online.target tailscaled.service

[Service]
Type=simple
ExecStart=/usr/local/bin/start-mavlink-router.sh
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

cat > /etc/systemd/system/fc-flash-server.service <<EOF
[Unit]
Description=Flight Controller Params & Safe Reflash Server (:8085)
After=network-online.target mavlink-router.service

[Service]
Type=simple
User=$PI_USER
Group=dialout
SupplementaryGroups=video
Environment=FLASH_PORT=8085
Environment=MAV_UDP=udpin:127.0.0.1:14551
Environment=REPO_DIR=$REPO_DIR
ExecStart=/usr/bin/python3 /opt/fc-flash-server/fc_flash_server.py
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

cat > /etc/systemd/system/lte-watchdog.service <<EOF
[Unit]
Description=LTE & Tailscale Reconnect Watchdog
After=network-online.target

[Service]
Type=simple
ExecStart=/usr/local/bin/lte-watchdog.sh
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable mavlink-router.service fc-flash-server.service lte-watchdog.service
systemctl restart mavlink-router.service fc-flash-server.service lte-watchdog.service

echo "=== DONE ==="
echo "Next: run 'sudo tailscale up' on the Pi 4 if not signed in yet."
echo "From ANY device on your tailnet:"
echo "  - Flash & Params UI : http://<pi-tailnet-name>:8085"
echo "  - QGroundControl    : TCP <pi-tailnet-name>:5760  (or UDP <pi-tailnet-name>:14550)"
