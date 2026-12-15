#!/bin/bash
# 消融实验：每次从 BlinkMimic 配方中去掉一项改进，seed 0，依次运行
set -u
cd "$(dirname "$0")"
source scripts/presets.sh
export OMP_NUM_THREADS=4
M="${PRESET[main]}"
declare -A ABL=(
  [no_refskip]="${M//--pi_ref_skip/}"
  [no_structwm]="${M//--wm_structured/}"
  [no_eprobe]="$M --eprobe_start 999999"
  [no_mirror]="$M --wm_mirror 0"
  [adam]="$M --pi_opt adam --wm_opt adam"
)
for name in no_refskip no_structwm no_eprobe no_mirror adam; do
  LOG=logs/abl_${name}_s0
  mkdir -p "$LOG"
  echo "===== $name =====" | tee "$LOG/flags.txt"
  echo "${ABL[$name]}" >> "$LOG/flags.txt"
  PYTHONPATH=src uv run python -u -m blinkmimic.train --log_dir "$LOG" --seed 0 ${ABL[$name]} 2>&1 \
    | tee "$LOG/stdout.log"
done
echo "全部消融实验完成"