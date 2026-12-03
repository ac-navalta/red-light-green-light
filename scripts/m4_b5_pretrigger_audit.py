"""M4 audit: count B5_SDTLP downstream-density pre-trigger firings by passive replay of the pilot.

B5_SDTLP logs no separate mode for its Bagheri et al. (2024) >70% density pre-trigger (pre-triggered
junctions simply enter EV_PREEMPT_ISR), so its activity cannot be read from the stored kernel
summaries. This script re-runs each finished pilot B5_SDTLP job with an observer wrapped around
`B5SDTLPController.downstream_density`. The wrapper returns the same value, so it does not change
behaviour. For every call it records:
  - `fires`: shared spatial jam ratio rho_{j+1} > 0.70 (the pre-trigger fires);
  - `raw_occ_would_fire`: raw E2 occupancy > 0.70 (what the pre-fix signal would have done).
Each replay's metrics.json is compared field by field (CPU/wall/path fields excluded) with the
stored pilot run. Any difference is reported, because a passive observer must reproduce it exactly.

Writes results/m4/diagnostics/b5_pretrigger_audit.csv. Replays go to a scratch root, deleted per run.

    $env:USE_LIBSUMO = "1"
    .\\.venv\\Scripts\\python.exe scripts\\m4_b5_pretrigger_audit.py --workers 11
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import shutil
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

RUNS = Path("results") / "m4" / "runs"
OUT_CSV = Path("results") / "m4" / "diagnostics" / "b5_pretrigger_audit.csv"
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


def _replay(args: tuple[str, str, tuple[str, str, str, str, int]]) -> dict[str, Any]:
    repo, root_s, cell = args
    sys.path.insert(0, repo)
    os.chdir(repo)
    os.environ["USE_LIBSUMO"] = "1"
    from src.batch.runner import execute_run, make_job
    from src.controllers.b5_sdtlp import B5SDTLPController

    root = Path(root_s)
    orig = B5SDTLPController.downstream_density
    thr = float(B5SDTLPController.density_pretrigger_threshold)
    c: dict[str, Any] = {"calls": 0, "fires": 0, "raw_occ_would_fire": 0, "max_jam_ratio": 0.0,
                         "max_raw_occupancy": 0.0}

    def observed(tel):  # type: ignore[no-untyped-def]
        v = orig(tel)
        c["calls"] += 1
        c["fires"] += int(v > thr)
        if tel is not None:
            c["max_jam_ratio"] = max(c["max_jam_ratio"], float(v))
            c["max_raw_occupancy"] = max(c["max_raw_occupancy"], float(tel.downstream_occupancy))
            c["raw_occ_would_fire"] += int(tel.downstream_occupancy > thr)
        return v

    B5SDTLPController.downstream_density = staticmethod(observed)  # type: ignore[method-assign]
    job = make_job("B5_SDTLP", *cell)
    rou = job.rou_path(root)
    rou.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(job.rou_path(RUNS), rou)  # identical paired-CRN routes
    try:
        rec = execute_run(job, str(root), prune_raw_after_metrics=True, keep_raw_seed=None, workers=1)
        new = _flatten(json.loads(job.metrics_path(root).read_text(encoding="utf-8")))
        old = _flatten(json.loads(job.metrics_path(RUNS).read_text(encoding="utf-8")))
        keys = [k for k in set(new) | set(old) if not any(t in k.lower() for t in IGNORE_TOKENS)]
        diff = sorted(k for k in keys if new.get(k) != old.get(k))
        status = rec.get("status")
    finally:
        shutil.rmtree(job.seed_dir(root), ignore_errors=True)
    return {"testbed": job.testbed, "scenario": job.scenario_tag, "seed": job.seed, "threshold": thr,
            **c, "replay_status": status, "fields_compared": len(keys), "fields_different": len(diff),
            "diff_sample": ";".join(diff[:5])}


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    p.add_argument("--replay-root", type=Path, default=Path("results") / "m4" / "_b5_audit_replay")
    args = p.parse_args()
    os.chdir(REPO_ROOT)

    import pandas as pd

    sys.path.insert(0, str(REPO_ROOT / "scripts"))
    from run_pilot import TESTBEDS
    from src.analysis.replication import PILOT_SEEDS
    from src.batch.runner import make_job
    from src.demand import EVProfile, PedestrianRegime, SaturationRegime

    cells = [(tb, s.value, e.value, ped.value, seed) for tb in TESTBEDS for s in SaturationRegime
             for e in EVProfile for ped in PedestrianRegime for seed in PILOT_SEEDS]
    missing = [c for c in cells if not make_job("B5_SDTLP", *c).metrics_path(RUNS).exists()]
    if missing:
        print(f"ERROR: {len(missing)} pilot B5_SDTLP runs have no metrics.json, e.g. {missing[0]}", file=sys.stderr)
        return 2
    root = args.replay_root.resolve()
    tasks = [(str(REPO_ROOT), str(root), c) for c in cells]
    rows: list[dict[str, Any]] = []
    with mp.get_context("spawn").Pool(args.workers, maxtasksperchild=1) as pool:
        for r in pool.imap_unordered(_replay, tasks):
            rows.append(r)
            print(f"[b5-audit] {len(rows):3d}/{len(tasks)} {r['testbed']}/{r['scenario']} seed{r['seed']}: "
                  f"fires={r['fires']} raw_would_fire={r['raw_occ_would_fire']} "
                  f"{'IDENTICAL' if r['fields_different'] == 0 else 'DIFF ' + r['diff_sample']}", flush=True)
    shutil.rmtree(root, ignore_errors=True)
    df = pd.DataFrame(rows).sort_values(["testbed", "scenario", "seed"])
    OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(OUT_CSV, index=False)
    g = df.groupby("testbed").agg(runs=("seed", "count"), runs_firing=("fires", lambda s: int((s > 0).sum())),
                                  fire_calls=("fires", "sum"), raw_would_fire_calls=("raw_occ_would_fire", "sum"),
                                  max_jam_ratio=("max_jam_ratio", "max"),
                                  max_raw_occupancy=("max_raw_occupancy", "max"),
                                  replays_not_identical=("fields_different", lambda s: int((s > 0).sum())))
    print(g.to_string())
    print(f"[b5-audit] -> {OUT_CSV}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
