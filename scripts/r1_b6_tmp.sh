#!/usr/bin/env bash
# R1 P3 T_MP sensitivity: B6_MaxPressure with T_MP = 5 s and 20 s (override mp_slot_s; run keys
# B6_MaxPressure__tmp5 / __tmp20) x 8 Stage-1 stress scenarios x seeds 1011-1020 = 160 runs
# -> results/r1/b6_tmp/runs. T_MP = 10 s (the default) is in results/r1/b6_mp/runs.
# No S3: results stay on this instance's EBS volume (hand-back files are copied off with scp).
# Launch (64-vCPU instance, repo root; NOT the 4-vCPU dev instance: --workers 60):
#   tmux new -d -s b6_tmp 'bash scripts/r1_b6_tmp.sh 2>&1 | tee results/r1/b6_tmp.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/b6_tmp
for T in 5 20; do
  python scripts/run_factorial.py \
    --runs-root results/r1/b6_tmp/runs \
    --output-dir results/r1/b6_tmp/pilot_tmp${T} \
    --controllers B6_MaxPressure \
    --scenarios vc_082_burst_3ev_ped_los_e vc_082_conflict_multiev_ped_los_e \
                vc_105_burst_3ev_ped_los_e vc_105_conflict_multiev_ped_los_e \
    --seeds 1011-1020 \
    --override mp_slot_s=${T} \
    --workers 60 \
    --prune-raw-after-metrics \
    "$@"
done
echo "[b6_tmp] done; export with:"
echo "  .venv/bin/python scripts/export_kpi_long.py --runs-root results/r1/b6_tmp/runs --b1-root results/m4/runs --out results/r1/b6_tmp/kpi_runs_long.csv"
