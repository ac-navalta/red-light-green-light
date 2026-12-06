#!/usr/bin/env bash
# R1 P1 extension: teleporting disabled (time_to_teleport = -1) for the controllers added in R1:
# B6_MaxPressure, B7_DelayMP, A3_NoR2 x all 36 scenarios x seeds 1001-1030 = 3,240 runs
# -> results/r1/tt_off_new/runs. T_settle pairs with the teleport-disabled B1_FT runs of
# results/r1/tt_off/runs (P1), so export after that batch has its B1_FT runs.
# No S3: results stay on this instance's EBS volume (hand-back files are copied off with scp).
# Launch (64-vCPU instance, repo root; NOT the 4-vCPU dev instance: --workers 60):
#   tmux new -d -s tt_off_new 'bash scripts/r1_tt_off_new.sh 2>&1 | tee results/r1/tt_off_new.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/tt_off_new
python scripts/run_factorial.py \
  --runs-root results/r1/tt_off_new/runs \
  --output-dir results/r1/tt_off_new/full \
  --controllers B6_MaxPressure B7_DelayMP A3_NoR2 \
  --seeds 1001-1030 \
  --override time_to_teleport=-1 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[tt_off_new] done; export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/tt_off_new/runs --b1-root results/r1/tt_off/runs --out results/r1/tt_off_new/kpi_runs_long.csv"
