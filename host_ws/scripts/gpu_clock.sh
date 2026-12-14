#!/usr/bin/env bash
# usage: gpu_clock.sh PID
#   amdgpu at its top clock while PID runs, back to auto once PID is gone (also after a crash or a closed terminal).
#   Under auto, MPPI's one call every 50 ms leaves the GPU at 200-400 MHz of 1500 and a call takes 10.6 ms
#   (bench --gpu --size 8000x120 --gap 45). Needs sudo: asks once on a terminal, skipped without one.
pid="${1:?usage: gpu_clock.sh PID}"
f=$(ls /sys/class/drm/card*/device/power_dpm_force_performance_level 2>/dev/null | head -1)
if [ -z "$f" ]; then
  echo "[*] gpu clock: no amdgpu power control, left as is"
  exit 0
fi
if ! sudo -n true 2>/dev/null; then
  if [ -t 0 ]; then
    echo "[*] gpu clock: sudo to pin the GPU clock high for this run (--no-gpu-high skips this)"
    sudo -v || { echo "[*] gpu clock: left on $(cat "$f")"; exit 0; }
  else
    echo "[*] gpu clock: no sudo without a terminal, left on $(cat "$f")"
    exit 0
  fi
fi
# own session: a closed terminal does not kill it before it puts auto back
setsid sudo -n sh -c 'echo high > "$1"; while kill -0 "$2" 2>/dev/null; do sleep 1; done; echo auto > "$1"' _ "$f" "$pid" \
  > /dev/null 2>&1 < /dev/null &
sleep 0.5
echo "[*] gpu clock: $(cat "$f") until the run ends, then auto"
