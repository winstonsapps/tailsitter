#!/usr/bin/env bash
# Self-updater for the Pi 4 companion software.
# Invoked via systemd-run so restarting fc-flash-server.service does not kill this script.
set -euo pipefail

[ -f /etc/default/tailsitter-pi ] && source /etc/default/tailsitter-pi
REPO_DIR="${REPO_DIR:-/opt/tailsitter-software}"
LOG_FILE="/var/lib/fc-flash-server/update.log"
mkdir -p "$(dirname "$LOG_FILE")"
exec > >(tee "$LOG_FILE") 2>&1

echo "[$(date +%H:%M:%S)] Starting self-update in $REPO_DIR"
if [ ! -d "$REPO_DIR/.git" ]; then
  echo "ERROR: $REPO_DIR is not a git repository"
  exit 1
fi

git -C "$REPO_DIR" fetch --all --prune
OLD_REV="$(git -C "$REPO_DIR" rev-parse --short HEAD)"
git -C "$REPO_DIR" pull --ff-only
NEW_REV="$(git -C "$REPO_DIR" rev-parse --short HEAD)"
echo "[$(date +%H:%M:%S)] Git updated: $OLD_REV -> $NEW_REV"

# Locate setup_pi.sh (supports either repo root = Software/ or repo root = flight_server/)
if [ -x "$REPO_DIR/Software/flight_server/setup_pi.sh" ]; then
  SETUP="$REPO_DIR/Software/flight_server/setup_pi.sh"
elif [ -x "$REPO_DIR/flight_server/setup_pi.sh" ]; then
  SETUP="$REPO_DIR/flight_server/setup_pi.sh"
elif [ -x "$REPO_DIR/setup_pi.sh" ]; then
  SETUP="$REPO_DIR/setup_pi.sh"
else
  echo "ERROR: setup_pi.sh not found inside $REPO_DIR"
  exit 1
fi

echo "[$(date +%H:%M:%S)] Running $SETUP (fast update mode)..."
SKIP_APT=1 bash "$SETUP"
echo "[$(date +%H:%M:%S)] Self-update complete ($NEW_REV)!"
