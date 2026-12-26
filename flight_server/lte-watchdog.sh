#!/usr/bin/env bash
# Auto-recovers LTE / Tailscale link if a cell-tower dropout leaves the USB modem stuck.
# Independent of any single ground-station PC IP.
set -u
FAILS=0

check_link() {
  # Verify both general internet connectivity and Tailscale backend health
  ping -c 1 -W 3 1.1.1.1 >/dev/null 2>&1 && tailscale status --json 2>/dev/null | grep -q '"BackendState":"Running"'
}

while true; do
  if check_link; then
    FAILS=0
  else
    FAILS=$((FAILS + 1))
    if [ "$FAILS" -ge 3 ]; then
      logger -t lte-watchdog "LTE/Tailscale link down ($FAILS fails); bouncing tailscaled & networking"
      systemctl restart tailscaled || true
      if command -v nmcli >/dev/null 2>&1; then
        nmcli networking off && sleep 2 && nmcli networking on || true
      fi
      FAILS=0
      sleep 15
    fi
  fi
  sleep 15
done
