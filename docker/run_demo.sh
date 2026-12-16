#!/usr/bin/env bash
# Run LAG-IO on the authors' dataset (mounted at /opt/lag_io/data) and score it.
# Usage: run_demo.sh [sequence ...]   (default: Parkinglots; "all" = all five)
set -euo pipefail
ROOT=/opt/lag_io
OUT="${OUTPUT_DIR:-$(mktemp -d)}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

declare -A GT=(
  ["asphalt road"]="20250211/gins/gt_tum_20250211-2.txt"
  ["Parkinglots"]="20250218-1/gins/gt_tum_20250218-1.txt"
  ["Construction site"]="20250219/gins/gt_tum_20250219-1.txt"
  ["Offroad"]="20250219/gins/gt_tum_20250219-3.txt"
)

# Sequence manifest with absolute paths so the output lands in $OUT.
manifest() {  # $1 = source yaml, $2 = data dir, $3 = output dir, $4 = target file
  sed -e "s|^estimator:.*|estimator: $ROOT/config/estimator.yaml|" \
      -e "s|^datapath:.*|datapath: $2|" \
      -e "s|^outputpath:.*|outputpath: $3|" "$1" > "$4"
}

"$ROOT/build/lag_io" --help

if [ ! -d "$ROOT/data/20250218-1" ]; then
  echo "[demo] dataset not mounted at $ROOT/data; running synthetic stationary smoke test"
  python3 "$ROOT/docker/make_synthetic.py" "$WORK/syn"
  manifest "$ROOT/config/Parkinglots.yaml" "$WORK/syn" "$OUT/synthetic" "$WORK/syn.yaml"
  sed -i -e 's|^imu_Body:.*|imu_Body: gins/body_imu.bin|' \
         -e 's|^starttime:.*|starttime: 1000|' -e 's|^endtime:.*|endtime: 1019|' "$WORK/syn.yaml"
  "$ROOT/build/lag_io" "$WORK/syn.yaml"
  python3 "$ROOT/docker/evaluate.py" "$OUT/synthetic/Body_traj.txt" --name synthetic | tee "$WORK/eval.txt"
  if python3 - "$WORK/eval.txt" <<'PY'
import json, sys
r = json.loads(open(sys.argv[1]).read().split("[eval] ", 1)[1])
sys.exit(0 if r["poses"] > 10 and r["start_end_gap_m"] < 0.5 else 1)
PY
  then echo "[demo] RESULT: PASS (synthetic smoke test only; mount the dataset for the real demo)"
  else echo "[demo] RESULT: FAIL (synthetic smoke test)"; exit 1; fi
  exit 0
fi

seqs=("$@")
[ ${#seqs[@]} -eq 0 ] && seqs=("Parkinglots")
[ "${seqs[0]}" = "all" ] && seqs=("Parkinglots" "asphalt road" "Grass" "Construction site" "Offroad")

fail=0
for seq in "${seqs[@]}"; do
  cfg="$ROOT/config/$seq.yaml"
  dir="$(sed -n 's|^datapath: \.\./data/||p' "$cfg")"
  dest="$OUT/${seq// /_}"
  manifest "$cfg" "$ROOT/data/$dir" "$dest" "$WORK/seq.yaml"
  echo "[demo] === $seq ==="
  start=$(date +%s)
  if ! "$ROOT/build/lag_io" "$WORK/seq.yaml" > "$WORK/run.log" 2>&1; then
    tail -20 "$WORK/run.log"; echo "[demo] $seq: lag_io failed"; fail=1; continue
  fi
  tail -3 "$WORK/run.log"
  echo "[demo] $seq: lag_io finished in $(( $(date +%s) - start )) s; outputs: $(ls "$dest" | tr '\n' ' ')"
  gtarg=()
  [ -n "${GT[$seq]:-}" ] && gtarg=(--gt "$ROOT/data/${GT[$seq]}")
  python3 "$ROOT/docker/evaluate.py" "$dest/Body_traj.txt" "${gtarg[@]}" --name "$seq" || fail=1
  if [ -n "${GT[$seq]:-}" ]; then
    python3 "$ROOT/scripts/plot_trajectory.py" "$dest/Body_traj.txt" "${gtarg[@]}" \
      --sync --origin --swap-xy --title "$seq" --output "$dest/trajectory.png" || fail=1
  else
    python3 "$ROOT/scripts/plot_trajectory.py" "$dest/Body_traj.txt" --origin --swap-xy \
      --title "$seq" --output "$dest/trajectory.png" || fail=1
  fi
done
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
