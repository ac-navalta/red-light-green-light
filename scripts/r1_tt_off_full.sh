#!/usr/bin/env bash
# R1 P1 FULL SET: teleporting disabled (time_to_teleport = -1), seeds 1001-1030, all 36 scenarios.
#   bash scripts/r1_tt_off_full.sh            -> all 8 controllers  = 8,640 runs
#   bash scripts/r1_tt_off_full.sh reduced    -> GW_RTOS, A1_NoDebt, B4_Greedy18s = 3,240 runs
#                                                (if compute is short: the fairness trade-off trio)
# Same runs root as the pilot, so the pilot's 640 runs (seeds 1011-1020) are reused, not re-run.
# Note: in "reduced" mode no B1_FT runs are added beyond the pilot, so paired T_settle is only
# available where a teleport-disabled B1_FT run exists (pilot cells).
# No S3: results stay on this instance's EBS volume.
#
# Launch (64-vCPU instance, repo root, after the pilot):
#   tmux new -d -s tt_off_full 'bash scripts/r1_tt_off_full.sh 2>&1 | tee results/r1/tt_off_full.log'
# Extra arguments after the mode are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
MODE="${1:-all}"
[ $# -gt 0 ] && shift
case "$MODE" in
  all)     CONTROLLERS=(B1_FT B2_ActEVP B3_FullEVP B4_Greedy18s B5_SDTLP GW_RTOS A1_NoDebt A2_NoSpillback); TOTAL=8640 ;;
  reduced) CONTROLLERS=(GW_RTOS A1_NoDebt B4_Greedy18s); TOTAL=3240 ;;
  *) echo "usage: $0 [all|reduced] [run_factorial.py args...]" >&2; exit 2 ;;
esac
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/tt_off

python scripts/run_factorial.py \
  --runs-root results/r1/tt_off/runs \
  --output-dir "results/r1/tt_off/full_${MODE}" \
  --controllers "${CONTROLLERS[@]}" \
  --seeds 1001-1030 \
  --override time_to_teleport=-1 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[tt_off_full:${MODE}] done (full set total ${TOTAL}); export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/tt_off/runs --out results/r1/tt_off/kpi_runs_long.csv"
