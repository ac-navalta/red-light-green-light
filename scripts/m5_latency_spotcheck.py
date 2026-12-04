"""Single-worker controller step-latency spot check (separates true CPU time from batch contention).

Re-runs a few heavy M5 jobs one at a time (a 1-process spawn pool, so no other simulation shares the
CPU) in an OS temp directory, using the identical paired-CRN routes from the run store, and compares
each run's per-junction-per-step `cpu_exec_ms` statistics (kernel_summary.json: mean / p95 / p99 /
max) with the same job's stored value from the 11-worker M5 batch. `cpu_exec_ms` is the junction's
own decision + SafetyGuard time plus an equal share of the step's corridor-wide work (libsumo
telemetry reads and the decision pass).

Each replay must reproduce the stored metrics.json (CPU/wall/path fields excluded); a difference is
reported. Nothing under results/m5/ or the run store is written; the temp runs are deleted and only
the summary CSV goes to --out-csv.

    $env:USE_LIBSUMO = "1"
    .\\.venv\\Scripts\\python.exe scripts\\m5_latency_spotcheck.py
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import shutil
import sys
import tempfile
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

RUNS = Path("results") / "m4" / "runs"
CPU_FIELDS = ("mean_cpu_ms", "p95_cpu_ms", "p99_cpu_ms", "max_cpu_ms")
IGNORE_TOKENS = ("cpu", "wall", "path", "csv", "json", "file", "generated", "pid")


def _flatten(d: Any, pre: str = "") -> dict[str, Any]:
    out: dict[str, Any] = {}
    if isinstance(d, dict):
        for k, v in d.items():
            out.update(_flatten(v, f"{pre}.{k}" if pre else str(k)))
    elif isinstance(d, list):
        out[pre] = json.dumps(d)
    else:
        out[pre] = d
    return out


def _run_one(args: tuple[str, str, tuple[Any, ...], dict[str, Any]]) -> dict[str, Any]:
    repo, root_s, cell, extra = args
    os.chdir(repo)
    sys.path.insert(0, repo)
    os.environ["USE_LIBSUMO"] = "1"
    from src.batch.runner import execute_run, make_job

    root = Path(root_s)
    job = make_job(*cell, **extra)
    rou = job.rou_path(root)
    rou.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(job.rou_path(RUNS), rou)
    try:
        rec = execute_run(job, str(root), prune_raw_after_metrics=True, keep_raw_seed=None, workers=1)
        ks_path = job.seed_dir(root) / f"{job.run_key}.kernel_summary.json"
        single = json.loads(ks_path.read_text(encoding="utf-8"))
        batch = json.loads((job.seed_dir(RUNS) / f"{job.run_key}.kernel_summary.json").read_text(encoding="utf-8"))
        new = _flatten(json.loads(job.metrics_path(root).read_text(encoding="utf-8")))
        old = _flatten(json.loads(job.metrics_path(RUNS).read_text(encoding="utf-8")))
        keys = [k for k in set(new) | set(old) if not any(t in k.lower() for t in IGNORE_TOKENS)]
        diff = sorted(k for k in keys if new.get(k) != old.get(k))
    finally:
        shutil.rmtree(job.seed_dir(root), ignore_errors=True)
    row: dict[str, Any] = {"controller": job.controller, "testbed": job.testbed, "scenario": job.scenario_tag,
                           "seed": job.seed, "status": rec.get("status"), "wall_s_single": rec.get("wall_s"),
                           "rows": single.get("row_count")}
    for f in CPU_FIELDS:
        row[f"{f}__1w"] = single.get(f)
        row[f"{f}__11w"] = batch.get(f)
    row.update({"fields_compared": len(keys), "fields_different": len(diff), "diff_sample": ";".join(diff[:5])})
    return row


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--controllers", nargs="+", default=["GW_RTOS", "B1_FT", "B5_SDTLP"])
    p.add_argument("--testbeds", nargs="+", default=["testbed_a", "testbed_b"])
    p.add_argument("--scenario", nargs=3, default=["vc_105", "burst_3ev", "ped_los_e"],
                   metavar=("VC", "EV_PROFILE", "PED_REGIME"))
    p.add_argument("--seeds", nargs="+", type=int, default=[1001, 1002, 1003])
    p.add_argument("--out-csv", type=Path, default=Path("results") / "m5_latency" / "single_worker_spotcheck.csv")
    args = p.parse_args()
    os.chdir(REPO_ROOT)

    import pandas as pd
    from run_factorial import DEFAULT_LOCKED_N, load_design
    from run_pilot import BETA_CONTROLLERS, DEFAULT_LOCKED_PARAMS

    _, beta = load_design(DEFAULT_LOCKED_N, DEFAULT_LOCKED_PARAMS)
    tmp = Path(tempfile.mkdtemp(prefix="gw_latency_"))
    tasks = [(str(REPO_ROOT), str(tmp), (c, tb, *args.scenario, s), {"beta": beta} if c in BETA_CONTROLLERS else {})
             for tb in args.testbeds for s in args.seeds for c in args.controllers]
    print(f"[latency] {len(tasks)} runs, strictly one at a time, temp root {tmp}")
    rows = []
    try:
        with mp.get_context("spawn").Pool(1, maxtasksperchild=1) as pool:
            for r in pool.imap(_run_one, tasks):
                rows.append(r)
                print(f"[latency] {len(rows):2d}/{len(tasks)} {r['controller']:9s} {r['testbed']} seed{r['seed']}: "
                      f"mean {r['mean_cpu_ms__1w']:.3f} ms (11w {r['mean_cpu_ms__11w']:.3f}), "
                      f"p99 {r['p99_cpu_ms__1w']:.3f} ms (11w {r['p99_cpu_ms__11w']:.3f}); "
                      f"{'IDENTICAL' if r['fields_different'] == 0 else 'DIFF ' + r['diff_sample']}", flush=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    df = pd.DataFrame(rows)
    args.out_csv.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(args.out_csv, index=False)
    agg = {f"{f}__{w}": (f"{f}__{w}", "mean") for f in CPU_FIELDS for w in ("1w", "11w")}
    s = df.groupby(["controller", "testbed"]).agg(runs=("seed", "count"), **agg,
                                                  max_p99_1w=("p99_cpu_ms__1w", "max"),
                                                  replays_not_identical=("fields_different", lambda x: int((x > 0).sum())))
    pd.set_option("display.width", 250)
    print(s.round(3).to_string())
    print(f"[latency] -> {args.out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
