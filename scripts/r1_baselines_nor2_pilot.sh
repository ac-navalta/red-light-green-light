#!/usr/bin/env bash
# R1 P2 PILOT: baselines without R2: B2_ActEVP, B3_FullEVP, B5_SDTLP with
# --override enable_commit_retarget=false (run keys <ctrl>__r20) x 8 Stage-1 stress scenarios
# x seeds 1011-1020 = 240 runs -> results/r1/baselines_nor2/runs.
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s baselines_nor2_pilot 'bash scripts/r1_baselines_nor2_pilot.sh 2>&1 | tee results/r1/baselines_nor2_pilot.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/baselines_nor2
python scripts/run_factorial.py \
  --runs-root results/r1/baselines_nor2/runs \
  --output-dir results/r1/baselines_nor2/pilot \
  --controllers B2_ActEVP B3_FullEVP B5_SDTLP \
  --scenarios vc_082_burst_3ev_ped_los_e vc_082_conflict_multiev_ped_los_e \
              vc_105_burst_3ev_ped_los_e vc_105_conflict_multiev_ped_los_e \
  --seeds 1011-1020 \
  --override enable_commit_retarget=false \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
