#!/usr/bin/env bash
# Wrapper for mavlink-routerd:
# - Uses /etc/mavlink-router/main.conf when /dev/ttyACM0 (H743 FC) is connected.
# - Strips [UartEndpoint fc_usb] when no USB FC is connected so TCP :5760,
#   UDP :14550, and local :14551 stay up for indoor mock_fc.py testing.
set -euo pipefail

BIN="$(command -v mavlink-routerd || echo /usr/bin/mavlink-routerd)"
CONF="/etc/mavlink-router/main.conf"

if [ -e /dev/ttyACM0 ]; then
  exec "$BIN" -c "$CONF"
fi

TMP_CONF="/tmp/mavlink-router-nousb.conf"
awk '
  /^\[UartEndpoint / { skip=1; next }
  /^\[/ { skip=0 }
  !skip { print }
' "$CONF" > "$TMP_CONF"

exec "$BIN" -c "$TMP_CONF"
