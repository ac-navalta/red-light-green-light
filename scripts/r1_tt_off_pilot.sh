#!/usr/bin/env bash
# R1 P1 PILOT: teleporting disabled (time_to_teleport = -1).
# 8 controllers x 8 Stage-1 stress scenarios (both testbeds x {vc_082, vc_105} x
# {burst_3ev, conflict_multiev} x ped_los_e) x seeds 1011-1020 = 640 runs.
# Fresh runs root results/r1/tt_off/runs (shared with the full set, which reuses these runs).
# No S3: results stay on this instance's EBS volume.
#
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s tt_off_pilot 'bash scripts/r1_tt_off_pilot.sh 2>&1 | tee results/r1/tt_off_pilot.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/tt_off

python scripts/run_factorial.py \
  --runs-root results/r1/tt_off/runs \
  --output-dir results/r1/tt_off/pilot \
  --controllers B1_FT B2_ActEVP B3_FullEVP B4_Greedy18s B5_SDTLP GW_RTOS A1_NoDebt A2_NoSpillback \
  --scenarios vc_082_burst_3ev_ped_los_e vc_082_conflict_multiev_ped_los_e \
              vc_105_burst_3ev_ped_los_e vc_105_conflict_multiev_ped_los_e \
  --seeds 1011-1020 \
  --override time_to_teleport=-1 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[tt_off_pilot] done: $(find results/r1/tt_off/runs -name '*.metrics.json' | wc -l) metrics.json in results/r1/tt_off/runs (pilot total 640)"
