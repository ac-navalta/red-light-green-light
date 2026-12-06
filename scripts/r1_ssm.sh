#!/usr/bin/env bash
# R1 P5: surrogate safety measures in place of "fewest collisions".
# All 11 controllers (8 M5 + B6_MaxPressure, B7_DelayMP, A3_NoR2) with --override ssm=true
# (run keys <ctrl>__ssm1, GW_RTOS__b2_ssm1) x all 36 scenarios x seeds 1001-1010 = 3,960 runs
# -> results/r1/ssm/runs.
# Each run attaches SUMO's SSM device to every vehicle (TTC, DRAC, PET; thresholds TTC 1.5 s,
# DRAC 3.0 m/s^2, PET 1.5 s) and writes crossing-filtered FCD for vehicle-pedestrian PET. Both are
# parsed inside the run into metrics.json["ssm"] (ssm_ttc_conflicts, ssm_pet_conflicts,
# ssm_drac_max, ped_pet_conflicts, ...) and the raw .ssm.xml / .fcd.xml are deleted right away
# (transient FCD is ~0.2 GB per run, so up to ~12 GB in flight at 60 workers).
# The run store holds B1_FT, so T_settle pairs within this root (no --b1-root needed).
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s ssm 'bash scripts/r1_ssm.sh 2>&1 | tee results/r1/ssm.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/ssm
python scripts/run_factorial.py \
  --runs-root results/r1/ssm/runs \
  --output-dir results/r1/ssm/batch \
  --controllers B1_FT B2_ActEVP B3_FullEVP B4_Greedy18s B5_SDTLP B6_MaxPressure B7_DelayMP \
                GW_RTOS A1_NoDebt A2_NoSpillback A3_NoR2 \
  --seeds 1001-1010 \
  --override ssm=true \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
