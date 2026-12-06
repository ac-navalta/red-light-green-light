#!/usr/bin/env bash
# R1 P2 FULL: baselines without R2: B2_ActEVP, B3_FullEVP, B5_SDTLP with
# --override enable_commit_retarget=false (run keys <ctrl>__r20) x all 36 scenarios
# x seeds 1001-1030 = 3,240 runs -> results/r1/baselines_nor2/runs.
# Same runs root as the pilot, so its 240 runs are reused: 3,000 new runs.
# Paired with the archived R2-on runs of the same controllers in results/m4/runs.
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s baselines_nor2_full 'bash scripts/r1_baselines_nor2_full.sh 2>&1 | tee results/r1/baselines_nor2_full.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/baselines_nor2
python scripts/run_factorial.py \
  --runs-root results/r1/baselines_nor2/runs \
  --output-dir results/r1/baselines_nor2/full \
  --controllers B2_ActEVP B3_FullEVP B5_SDTLP \
  --seeds 1001-1030 \
  --override enable_commit_retarget=false \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
