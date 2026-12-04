#!/usr/bin/env bash
# ISAAC PORT: record a scenario as a video from the Isaac Sim GUI viewport (real RTX rendering, 20 fps = real time).
#
#   tools/record_isaac_video.sh <scenario> [extra run_scenario.py args, e.g. --t_final 8]
#   -> videos/isaac_<scenario>.mp4
#
# Needs a desktop session (DISPLAY, default :1). The Isaac Sim window opens; it is closed automatically at the end.
# Recording is visual only (IsaacMultirotorFleet: ISAAC_RECORD_DIR): camera follows the drones, trails, dark grid ground.
set -uo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
SC="$1"; shift
OUT="$REPO/videos"; FR="$OUT/frames_$SC"; LOG="$REPO/tools/logs/video_$SC.log"
mkdir -p "$OUT"; rm -rf "$FR"
cd "$REPO/rotorpy/examples"
DISPLAY="${DISPLAY:-:1}" ISAAC_RECORD_DIR="$FR" timeout 3600 /home/anna/isaacsim-env/bin/python -u run_scenario.py \
    "$SC" coordination_with_mpc_isaac.py --gui --seed 0 "$@" > "$LOG" 2>&1 &
PID=$!
while kill -0 "$PID" 2>/dev/null; do
  if grep -q "Done. The Isaac Sim window stays open" "$LOG"; then kill "$PID"; break; fi   # timeout passes it on to Isaac
  if grep -q "^Traceback\|py stderr\]: Traceback" "$LOG"; then echo "ERROR, see $LOG"; kill "$PID"; exit 1; fi
  sleep 3
done
wait "$PID" 2>/dev/null
grep -q "Done. The Isaac Sim window stays open" "$LOG" || { echo "run did not finish, see $LOG"; exit 1; }
N=$(ls "$FR" | wc -l)
ffmpeg -v error -y -framerate 20 -i "$FR/frame_%05d.png" \
  -vf "drawtext=text='$SC  |  Isaac Sim (PhysX), Crazyflie x MPC coordination  |  t = %{eif\:n/20\:d}.%{eif\:mod(n*5\,100)\:d\:2} s':x=20:y=20:fontsize=26:fontcolor=white:box=1:boxcolor=black@0.5:boxborderw=8" \
  -c:v libx264 -pix_fmt yuv420p -crf 24 -preset slow "$OUT/isaac_$SC.mp4"
echo "$OUT/isaac_$SC.mp4: $N frames ($(echo "scale=2; $N/20" | bc) s)"
