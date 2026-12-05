# Linux runbook (R1: single-platform EC2 execution)

All TRIAGE / GreenWave-RTOS simulation work now runs on one Linux host. This page translates the
Windows PowerShell commands recorded in `docs/walkthrough-m3.md` to `docs/walkthrough-m5.md`. The
walkthroughs themselves are left unchanged because they record what was run on Windows.

| Windows PowerShell | Linux (bash) |
|---|---|
| `$env:USE_LIBSUMO = "1"` | `export USE_LIBSUMO=1` |
| `.\.venv\Scripts\python.exe scripts\X.py ...` | `source .venv/bin/activate` once, then `python scripts/X.py ...` |
| `.\.venv\Scripts\pytest.exe` | `pytest` |

## Environment

- Python 3.13.7 from pyenv (`~/.pyenv/versions/3.13.7`), with `.venv` in the repo root.
- Install `requirements.txt` first, then pin exactly: `eclipse-sumo==1.28.0 libsumo==1.28.0 traci==1.28.0 sumolib==1.28.0 sumo-data==1.28.0 numpy==2.5.5 scipy==1.18.1 pandas==3.1.2 matplotlib==3.11.2 pytest==9.2.0`.
  - `sumo-data` holds SUMO's data files, including the emission tables. It is pinned to match `eclipse-sumo`, because pip otherwise installs the newest version.
- The SUMO binaries and `libsumo` need `libGL.so.1`: `sudo apt-get install -y libgl1 libglu1-mesa`.
- The recorded environment is in `results/r1/env/pip_freeze.txt` and `results/r1/env/host.txt`.

## Archived run store (m5-complete release)

```bash
sha256sum -c SHA256SUMS.txt
# The raw-runs archive stores its directories read-only (dr-xr-xr-x). GNU tar must delay
# applying directory modes, or it cannot write files into them:
tar xzf m5-raw-runs-store.tar.gz --delay-directory-restore --warning=no-unknown-keyword
tar xzf m5-manifests-and-stats.tar.gz --delay-directory-restore --warning=no-unknown-keyword
chmod -R u+w results/m4/runs   # needed only to resume or extend the store in place
```

## Commands (walkthrough-m5 §2, translated)

```bash
source .venv/bin/activate
export USE_LIBSUMO=1
python scripts/run_factorial.py --dry-run --workers 3 --prune-raw-after-metrics   # 8,640 total, 0 pending
python scripts/m5_audit.py
python scripts/run_m5_analysis.py --refresh
python scripts/m5_latency_spotcheck.py
pytest
python scripts/preview_gui.py --testbed testbed_b --scenario vc_105_burst_3ev_ped_los_e --controller GW_RTOS --seed 1004   # needs a display
```

Use `--workers` = vCPUs − 1. The Windows batches used 11 workers.

## Resumable batches and S3

- The batch runner (`src/batch/runner.py`; resume logic unchanged since m5-complete) is already resumable. It skips a run whose `record.json` has status ok or flagged and whose `metrics.json` exists, and re-runs anything else. After an interruption, re-run the same command.
- **Never point a fresh experiment at `results/m4/runs`** (DEFAULT_RUNS_ROOT). The archived runs there would be skipped as "done". Treat `results/m4/` and `results/m5/` as read-only, and use `--runs-root results/r1/...` for new runs.
- `--s3-sync s3://<bucket>/<prefix>` (`run_factorial.py`, `run_sensitivity.py`) is optional and off by default.
  - After each run finishes, it copies that run's files, plus the shared route file, to `<prefix>/<testbed>/<scenario>/seed<N>/` with `aws s3 sync`.
  - It needs the AWS CLI and credentials. A failed upload is logged and never changes a run's status.

## Cross-platform parity check

```bash
python scripts/r1_parity.py --workers 4   # runs into results/r1/parity/runs; writes results/r1/env/parity_report.csv, prints the verdict
```
