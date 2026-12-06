#!/usr/bin/env bash
# R1 P3 (step 8) PILOT: B7_DelayMP (Liu & Gayah 2022 delay-based max pressure; T_MP = 10 s)
# x 8 Stage-1 stress scenarios x seeds 1011-1020 = 80 runs -> results/r1/b7_dmp/runs.
# No S3: results stay on this instance's EBS volume (hand-back files are copied off with scp).
# Launch (64-vCPU instance, repo root; NOT the 4-vCPU dev instance: --workers 60):
#   tmux new -d -s b7_dmp_pilot 'bash scripts/r1_b7_dmp_pilot.sh 2>&1 | tee results/r1/b7_dmp_pilot.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/b7_dmp
python scripts/run_factorial.py \
  --runs-root results/r1/b7_dmp/runs \
  --output-dir results/r1/b7_dmp/pilot \
  --controllers B7_DelayMP \
  --scenarios vc_082_burst_3ev_ped_los_e vc_082_conflict_multiev_ped_los_e \
              vc_105_burst_3ev_ped_los_e vc_105_conflict_multiev_ped_los_e \
  --seeds 1011-1020 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[b7_dmp] done; export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/b7_dmp/runs --b1-root results/m4/runs --out results/r1/b7_dmp/kpi_runs_long.csv"
