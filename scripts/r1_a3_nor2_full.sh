#!/usr/bin/env bash
# R1 P2 FULL: A3_NoR2 x all 36 scenarios x seeds 1001-1030 = 1,080 runs -> results/r1/a3_nor2/runs,
# paired with the archived GW_RTOS__b2 runs in results/m4/runs (same scenarios, seeds and routes).
# Same runs root as the pilot, so the pilot's 80 runs are reused, not re-run.
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root, after the pilot):
#   tmux new -d -s a3_nor2_full 'bash scripts/r1_a3_nor2_full.sh 2>&1 | tee results/r1/a3_nor2_full.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/a3_nor2
python scripts/run_factorial.py \
  --runs-root results/r1/a3_nor2/runs \
  --output-dir results/r1/a3_nor2/full \
  --controllers A3_NoR2 \
  --seeds 1001-1030 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
