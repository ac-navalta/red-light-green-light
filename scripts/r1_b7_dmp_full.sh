#!/usr/bin/env bash
# R1 P3 (step 8) FULL: B7_DelayMP x all 36 scenarios x seeds 1001-1030 = 1,080 runs -> results/r1/b7_dmp/runs.
# Same runs root as the pilot, so the pilot's 80 runs are reused, not re-run.
# No S3: results stay on this instance's EBS volume (hand-back files are copied off with scp).
# Launch (64-vCPU instance, repo root; NOT the 4-vCPU dev instance: --workers 60):
#   tmux new -d -s b7_dmp_full 'bash scripts/r1_b7_dmp_full.sh 2>&1 | tee results/r1/b7_dmp_full.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/b7_dmp
python scripts/run_factorial.py \
  --runs-root results/r1/b7_dmp/runs \
  --output-dir results/r1/b7_dmp/full \
  --controllers B7_DelayMP \
  --seeds 1001-1030 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[b7_dmp] done; export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/b7_dmp/runs --b1-root results/m4/runs --out results/r1/b7_dmp/kpi_runs_long.csv"
