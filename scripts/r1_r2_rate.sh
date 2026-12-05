#!/usr/bin/env bash
# R1 P2: how often R2 fires. m5-complete runs never recorded r2_retargets, so default-config runs
# (R2 on, identical to the archived runs apart from the new counter) are re-run here:
#   bash scripts/r1_r2_rate.sh            -> GW_RTOS x 36 scenarios x seeds 1001-1005 = 180 runs
#   bash scripts/r1_r2_rate.sh baselines  -> also B2_ActEVP, B3_FullEVP, B5_SDTLP     = 720 runs
#                                            (their R2-on firing rate, for the per-controller table)
# -> results/r1/r2_rate/runs. No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s r2_rate 'bash scripts/r1_r2_rate.sh 2>&1 | tee results/r1/r2_rate.log'
# Extra arguments after the mode are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
MODE="${1:-gw}"
[ $# -gt 0 ] && shift
case "$MODE" in
  gw)        CONTROLLERS=(GW_RTOS) ;;
  baselines) CONTROLLERS=(GW_RTOS B2_ActEVP B3_FullEVP B5_SDTLP) ;;
  *) echo "usage: $0 [gw|baselines] [run_factorial.py args...]" >&2; exit 2 ;;
esac
mkdir -p results/r1/r2_rate
python scripts/run_factorial.py \
  --runs-root results/r1/r2_rate/runs \
  --output-dir "results/r1/r2_rate/${MODE}" \
  --controllers "${CONTROLLERS[@]}" \
  --seeds 1001-1005 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
