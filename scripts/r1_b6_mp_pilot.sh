#!/usr/bin/env bash
# R1 P3 PILOT: B6_MaxPressure (Varaiya 2013; T_MP = 10 s) x 8 Stage-1 stress scenarios
# x seeds 1011-1020 = 80 runs -> results/r1/b6_mp/runs.
# Sanity check: civilian delay at or below B4_Greedy18s on Testbed B at V/C 0.82.
# No S3: results stay on this instance's EBS volume (hand-back files are copied off with scp).
# Launch (64-vCPU instance, repo root; NOT the 4-vCPU dev instance: --workers 60):
#   tmux new -d -s b6_mp_pilot 'bash scripts/r1_b6_mp_pilot.sh 2>&1 | tee results/r1/b6_mp_pilot.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/b6_mp
python scripts/run_factorial.py \
  --runs-root results/r1/b6_mp/runs \
  --output-dir results/r1/b6_mp/pilot \
  --controllers B6_MaxPressure \
  --scenarios vc_082_burst_3ev_ped_los_e vc_082_conflict_multiev_ped_los_e \
              vc_105_burst_3ev_ped_los_e vc_105_conflict_multiev_ped_los_e \
  --seeds 1011-1020 \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
echo "[b6_mp] done; export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/b6_mp/runs --b1-root results/m4/runs --out results/r1/b6_mp/kpi_runs_long.csv"
