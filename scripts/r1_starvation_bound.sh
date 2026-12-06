#!/usr/bin/env bash
# R1 P4: measured terms of the revised Theorem 1 bound. GW_RTOS (beta* = 2.0) with the per-movement
# kernel trace (--override kernel_trace=true; run key GW_RTOS__b2_ktr1) x all 36 scenarios
# x seeds 1001-1030 = 1,080 runs -> results/r1/starvation_bound/runs.
# Seed 1001 is re-run too (36 runs): the archived seed-1001 kernel CSVs have no per-movement
# q/C/R/D, so Delta_M and the starvation episodes need the trace for every seed.
# --prune-raw-after-metrics deletes tripinfo/personinfo/queue XML only: traced runs keep their
# kernel.csv and kernel_trace.csv.gz. Logging only: decisions are those of GW_RTOS__b2.
# When the batch has finished, the analysis runs on all 30 seeds and writes
#   results/r1/starvation_bound/{starvation_bound_evidence,starvation_bound_summary,episodes}.csv
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s starvation_bound 'bash scripts/r1_starvation_bound.sh 2>&1 | tee results/r1/starvation_bound.log'
# Extra arguments are passed through to run_factorial.py (e.g. --dry-run).
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/starvation_bound
python scripts/run_factorial.py \
  --runs-root results/r1/starvation_bound/runs \
  --output-dir results/r1/starvation_bound/batch \
  --controllers GW_RTOS \
  --seeds 1001-1030 \
  --override kernel_trace=true \
  --workers 60 \
  --prune-raw-after-metrics \
  "$@"
case " $* " in *" --dry-run "*) exit 0 ;; esac
python scripts/r1_starvation_bound_analysis.py \
  --runs-root results/r1/starvation_bound/runs \
  --run-key GW_RTOS__b2_ktr1 \
  --seeds 1001-1030 \
  --out-dir results/r1/starvation_bound \
  --workers 60
