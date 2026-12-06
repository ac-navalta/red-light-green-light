#!/usr/bin/env bash
# R1: controller step latency on the AWS machine type (c7a.16xlarge). Runs
# scripts/m5_latency_spotcheck.py with its defaults (single worker: a 1-process pool, one run at a
# time) and records the host CPU. Run it ALONE: no other batch on the instance, or contention
# inflates the timings.
#   -> results/r1/latency_aws/single_worker_spotcheck.csv
#   -> results/r1/latency_aws/host.txt (lscpu + nproc + uname + date)
# Needs the archived run store results/m4/runs (paired-CRN routes and stored batch values).
# No S3: results stay on this instance's EBS volume.
# Launch (64-vCPU instance, repo root):
#   tmux new -d -s latency_aws 'bash scripts/r1_latency_aws.sh 2>&1 | tee results/r1/latency_aws.log'
set -euo pipefail
cd "$(dirname "$0")/.."
source .venv/bin/activate
export USE_LIBSUMO=1
mkdir -p results/r1/latency_aws
python scripts/m5_latency_spotcheck.py \
  --out-csv results/r1/latency_aws/single_worker_spotcheck.csv \
  "$@"
{
  echo "# date: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "# uname: $(uname -a)"
  echo "# nproc: $(nproc)"
  echo "# python: $(python --version 2>&1)"
  echo
  lscpu
} > results/r1/latency_aws/host.txt
echo "[latency_aws] wrote results/r1/latency_aws/single_worker_spotcheck.csv and host.txt"
