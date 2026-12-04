#!/usr/bin/env bash
# ISAAC PORT: run every scenario preset in rotorpy and in Isaac Sim (same seed), one run at a time,
# and record where each run saved its output. Results: tools/logs/overnight/index.tsv
#
#   tools/overnight_compare.sh "tunnel_sequential mixed" "0 1 2"
set -uo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
EX="$REPO/rotorpy/examples"
OUT="$REPO/tools/logs/overnight"
ISAAC_PY=/home/anna/isaacsim-env/bin/python
SCENARIOS="${1:-tunnel_sequential tunnel_competing mixed lissajous}"
SEEDS="${2:-0 1 2}"
TIMEOUT="${TIMEOUT:-5400}"          # seconds per run
mkdir -p "$OUT"
INDEX="$OUT/index.tsv"
[ -f "$INDEX" ] || printf "scenario\tseed\tsim\texit\twall_s\tplots_dir\tlog\n" > "$INDEX"

newest_plot() { ls -1dt "$EX"/plots/20*/ 2>/dev/null | head -1; }

run_one() {  # scenario seed sim
  local sc=$1 seed=$2 sim=$3 py script log before after t0 rc
  if [ "$sim" = rotorpy ]; then py=python3; script=coordination_with_mpc.py
  else py=$ISAAC_PY; script=coordination_with_mpc_isaac.py; fi
  log="$OUT/${sc}_seed${seed}_${sim}.log"
  if awk -F'\t' -v a="$sc" -v b="$seed" -v c="$sim" '$1==a && $2==b && $3==c && $4==0 && $6 ~ /^\// {f=1} END {exit !f}' "$INDEX"; then
    echo "[$(date +%T)] skip  $sc seed=$seed $sim (already done)" | tee -a "$OUT/driver.log"; return
  fi
  before=$(newest_plot)
  t0=$(date +%s)
  echo "[$(date +%T)] start $sc seed=$seed $sim" | tee -a "$OUT/driver.log"
  (cd "$EX" && timeout -s KILL "$TIMEOUT" "$py" -u run_scenario.py "$sc" "$script" --seed "$seed") > "$log" 2>&1
  rc=$?   # timeout -s KILL ends a hung run; do NOT pkill all Isaac processes here (that killed an unrelated run, 2026-12-04)
  after=$(newest_plot)
  [ "$after" = "$before" ] && after="NONE"
  [ -f "$after/plot_data.npz" ] || { [ "$after" != NONE ] && after="INCOMPLETE:$after"; }
  printf "%s\t%s\t%s\t%s\t%s\t%s\t%s\n" "$sc" "$seed" "$sim" "$rc" "$(( $(date +%s) - t0 ))" "$after" "$log" >> "$INDEX"
  echo "[$(date +%T)] done  $sc seed=$seed $sim rc=$rc -> $after" | tee -a "$OUT/driver.log"
}

for seed in $SEEDS; do
  for sc in $SCENARIOS; do
    run_one "$sc" "$seed" rotorpy
    run_one "$sc" "$seed" isaac
  done
done
echo "[$(date +%T)] ALL DONE" | tee -a "$OUT/driver.log"
