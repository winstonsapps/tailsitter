#!/usr/bin/env bash
# Auto-recovers LTE / Tailscale link if a cell-tower dropout leaves the USB modem stuck.
# Independent of any single ground-station PC IP.
set -u
NET_FAILS=0
TS_FAILS=0

has_internet() {
  ping -c 1 -W 3 1.1.1.1 >/dev/null 2>&1 || ping -c 1 -W 3 8.8.8.8 >/dev/null 2>&1
}

tailscale_running() {
  tailscale status --json 2>/dev/null | grep -Eq '"BackendState"[[:space:]]*:[[:space:]]*"Running"'
}

while true; do
  if has_internet; then
    NET_FAILS=0
    if tailscale_running; then
      TS_FAILS=0
    else
      TS_FAILS=$((TS_FAILS + 1))
      if [ "$TS_FAILS" -ge 3 ]; then
        logger -t lte-watchdog "Tailscale not running ($TS_FAILS fails); restarting tailscaled"
        systemctl restart tailscaled || true
        TS_FAILS=0
        sleep 15
      fi
    fi
  else
    NET_FAILS=$((NET_FAILS + 1))
    if [ "$NET_FAILS" -ge 4 ]; then
      logger -t lte-watchdog "Internet down ($NET_FAILS fails); bouncing networking & tailscaled"
      if command -v nmcli >/dev/null 2>&1; then
        nmcli networking off && sleep 2 && nmcli networking on || true
      fi
      systemctl restart tailscaled || true
      NET_FAILS=0
      sleep 20
    fi
  fi
  sleep 15
done
