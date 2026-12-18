#!/usr/bin/env bash
# Download the G1 any4hdmi datasets used by mimic-lite's v1.1 mixture and convert
# them to Pioneer. Run from the any4hdmi repo root. Re-runnable (resumes).
#   bash scripts/prepare_pioneer_data.sh            (WORKERS=16 ... to use fewer cores)
# Screen output: one progress bar per dataset, then a summary table.
# Download / error details go to output/pioneer/prepare.log
set -euo pipefail
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 HF_HUB_DISABLE_PROGRESS_BARS=1
WORKERS=${WORKERS:-32}
PIONEER_XML=${PIONEER_XML:-assets/pioneer/pioneer_pelvis.xml}
SONIC_G1=${SONIC_G1:-output/g1/sonic}   # local SEED conversion (any4hdmi-convert-sonic)
OUT=output/pioneer
LOG=$OUT/prepare.log
mkdir -p "$OUT"; : > "$LOG"

fail () { echo "FAILED: $1 (see $LOG)"; tail -n 20 "$LOG"; exit 1; }

convert () {  # convert <src_root> <out_name> [filenames_path]
  local extra=()
  [[ -n "${3:-}" ]] && extra=(--filenames-path "$3")
  uv run -q python scripts/g1_to_pioneer.py --src "$1" --out-dir "$OUT/$2" --dataset-name "$2" \
    --pioneer-mjcf "$PIONEER_XML" --workers "$WORKERS" --skip-existing "${extra[@]}" 2>> "$LOG" \
    || fail "convert $2"
}

NAMES=(lafan 100style ground-motions amass-hard extreme-motions extreme-demo high-dynamic-sequences real-pico)
declare -A HF=(
  [lafan]=elijahgalahad/any4hdmi-g1-lafan
  [100style]=elijahgalahad/any4hdmi-g1-100style
  [ground-motions]=elijahgalahad/any4hdmi-g1-ground-motions
  [amass-hard]=elijahgalahad/any4hdmi-g1-amass-hard
  [extreme-motions]=elijahgalahad/any4hdmi-g1-extreme-motions
  [extreme-demo]=elijahgalahad/any4hdmi-g1-extreme-demo
  [high-dynamic-sequences]=elijahgalahad/any4hdmi-g1-high-dynamic-sequences
  [real-pico]=elijahgalahad/any4hdmi-g1-real-pico
)
declare -A LIST=( [amass-hard]=views/train_dynamic.txt )

for name in "${NAMES[@]}"; do
  # --local-dir gives real files (avoids the amass-hard "escapes motions root" symlink issue)
  printf 'downloading %s ...\r' "$name"
  uv run -q hf download "${HF[$name]}" --repo-type dataset --local-dir "data/g1_hf/$name" >> "$LOG" 2>&1 \
    || fail "download $name"
  printf '\033[2K'
  convert "data/g1_hf/$name" "$name" "${LIST[$name]:-}"
done
convert "$SONIC_G1" sonic limmt/passed/filenames.txt

echo
for d in "$OUT"/*/; do
  uv run -q python -c "import json,sys;m=json.load(open(sys.argv[1]));print(f\"{m['dataset_name']:<26} motions={m['num_motions']:<7} hours={m['total_hours']:.1f}\")" "$d/manifest.json"
done
