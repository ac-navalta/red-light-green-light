"""R1 cross-platform parity test: re-run archived cells on this host and diff metrics.json field by field.

The archived run store (`results/m4/runs`, from the m5-complete release) was produced on Windows.
This script re-runs a fixed set of cells with the same seeds, the same locked design (beta* from
`results/m4/locked_params.json`) and the same run keys, into a *separate, fresh* runs root
(`results/r1/parity/runs`). It never writes under `results/m4/` or `results/m5/`: the runner skips
any run whose record and metrics.json already exist, so pointing it at the archive (the default
DEFAULT_RUNS_ROOT) would silently "re-run" nothing. It then compares every leaf field of each fresh `metrics.json` with
the archived copy.

Fields are dotted JSON paths (e.g. `tripinfo.ev_duration_mean_s`). A list is one field whose
value is the whole list. "Equal" means the decoded JSON values are identical, with no tolerance.

Output:
- `results/r1/env/parity_report.csv`: cell, field, archived value, AWS value, equal (yes/no)
- verdict line 1 (strict): `PARITY PASS` if every field is identical, otherwise `PARITY FAIL`
  with the number of differing fields and the largest relative difference among numeric fields.
- verdict line 2: the same test with the fields in `PLATFORM_DEPENDENT_FIELDS` left out: wall-clock
  kernel CPU timings, the stored kernel CSV path, and the emission XML size in bytes. The exit
  code follows the strict verdict.

Typical use (Linux, repo root):
    source .venv/bin/activate
    export USE_LIBSUMO=1
    python scripts/r1_parity.py --workers 4
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from run_factorial import DEFAULT_LOCKED_N, factorial_jobs, load_design  # noqa: E402
from run_pilot import DEFAULT_LOCKED_PARAMS  # noqa: E402

from src.batch.cli_support import DEFAULT_RUNS_ROOT  # noqa: E402
from src.batch.runner import RunJob, run_batch  # noqa: E402

PARITY_TESTBEDS: tuple[str, ...] = ("testbed_a", "testbed_b")
PARITY_SCENARIOS: tuple[str, ...] = ("vc_082_single_ev_ped_moderate", "vc_105_burst_3ev_ped_los_e")
PARITY_CONTROLLERS: tuple[str, ...] = ("GW_RTOS", "B1_FT")
PARITY_SEED: int = 1001
MISSING = "<missing>"

# Fields that record the host rather than the simulation, ignored by verdict line 2 only:
# wall-clock decision timing, the platform-formatted kernel CSV path, and the emission XML byte
# size (line endings and SUMO's header paths differ by OS; its parsed records are compared).
PLATFORM_DEPENDENT_FIELDS: frozenset[str] = frozenset({
    "kernel_summary.max_cpu_ms",
    "kernel_summary.mean_cpu_ms",
    "kernel_summary.p95_cpu_ms",
    "kernel_summary.p99_cpu_ms",
    "kernel_summary.csv_path",
    "emission_file.file_size_bytes",
})


def parity_jobs(beta: float) -> list[RunJob]:
    """The 8 parity cells, built by the same function (and so with the same run keys) as M5."""
    jobs = [
        j
        for j in factorial_jobs([PARITY_SEED], beta, list(PARITY_TESTBEDS))
        if j.scenario_tag in PARITY_SCENARIOS and j.controller in PARITY_CONTROLLERS
    ]
    expected = len(PARITY_TESTBEDS) * len(PARITY_SCENARIOS) * len(PARITY_CONTROLLERS)
    if len(jobs) != expected:
        raise RuntimeError(f"expected {expected} parity jobs, built {len(jobs)}")
    return sorted(jobs)


def cell_name(job: RunJob) -> str:
    return f"{job.testbed}/{job.scenario_tag}/seed{job.seed}/{job.run_key}"


def flatten(obj: Any, prefix: str = "") -> dict[str, Any]:
    """Flatten nested dicts to dotted leaf paths; lists and scalars are leaves."""
    if isinstance(obj, dict):
        out: dict[str, Any] = {}
        for key in sorted(obj):
            out.update(flatten(obj[key], f"{prefix}.{key}" if prefix else str(key)))
        return out
    return {prefix: obj}


def _is_number(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def relative_difference(a: Any, b: Any) -> float | None:
    """|a - b| / max(|a|, |b|) for numbers (elementwise max for equal-shape lists); None otherwise."""
    if _is_number(a) and _is_number(b):
        fa, fb = float(a), float(b)
        if fa == fb:
            return 0.0
        if math.isnan(fa) or math.isnan(fb):
            return math.inf
        return abs(fa - fb) / max(abs(fa), abs(fb))
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return None
        diffs = [relative_difference(x, y) for x, y in zip(a, b)]
        if any(d is None for d in diffs):
            return None
        return max((d for d in diffs if d is not None), default=0.0)
    return None


def verdict(rows: list[dict[str, Any]], excluded: frozenset[str] = frozenset()) -> str:
    """One-line verdict over `compare_metrics` rows, leaving out the fields in `excluded`."""
    kept = [r for r in rows if r["field"] not in excluded]
    differing = [r for r in kept if not r["equal"]]
    scope = ""
    if excluded:
        scope = (f" (ignoring CPU-time, csv_path and emission file-size fields: "
                 f"{len(rows) - len(kept)} of {len(rows)} excluded)")
    if not differing:
        return f"PARITY PASS{scope}: {len(kept)} of {len(kept)} fields identical"
    numeric = [r["rel_diff"] for r in differing if r["rel_diff"] is not None]
    n_text = len(differing) - len(numeric)
    extra = f" ({n_text} non-numeric)" if n_text else ""
    return (f"PARITY FAIL{scope}: {len(differing)} differing fields{extra}; "
            f"largest relative difference {max(numeric, default=0.0):.6g}")


def _render(value: Any) -> str:
    if value is MISSING:
        return MISSING
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def compare_metrics(archived: dict[str, Any], fresh: dict[str, Any]) -> list[dict[str, Any]]:
    """One row per leaf field in either document."""
    fa, fb = flatten(archived), flatten(fresh)
    rows: list[dict[str, Any]] = []
    for field in sorted(set(fa) | set(fb)):
        a = fa.get(field, MISSING)
        b = fb.get(field, MISSING)
        equal = a is not MISSING and b is not MISSING and type(a) is type(b) and a == b
        rel = None if equal else relative_difference(a, b)
        rows.append({"field": field, "archived": a, "aws": b, "equal": equal,
                     "rel_diff": 0.0 if equal else rel})
    return rows


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else MISSING


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--archived-root", type=Path, default=DEFAULT_RUNS_ROOT,
                   help="Archived run store from the m5-complete release (read only).")
    p.add_argument("--runs-root", type=Path, default=Path("results") / "r1" / "parity" / "runs",
                   help="Where the fresh runs are written: a new, empty folder outside results/m4 and results/m5.")
    p.add_argument("--report", type=Path, default=Path("results") / "r1" / "env" / "parity_report.csv")
    p.add_argument("--locked-n", type=Path, default=DEFAULT_LOCKED_N)
    p.add_argument("--locked-params", type=Path, default=DEFAULT_LOCKED_PARAMS)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--compare-only", action="store_true", help="Skip running; compare existing runs.")
    return p.parse_args()


def main() -> int:
    args = _parse_args()
    runs_root = args.runs_root.resolve()
    for protected in (Path("results") / "m4", Path("results") / "m5", args.archived_root):
        if runs_root == protected.resolve() or protected.resolve() in runs_root.parents:
            print(f"ERROR: --runs-root {args.runs_root} is inside read-only {protected}", file=sys.stderr)
            return 2
    _, beta = load_design(args.locked_n, args.locked_params)
    jobs = parity_jobs(beta)
    for job in jobs:
        if not job.metrics_path(args.archived_root).exists():
            print(f"ERROR: archived metrics missing: {job.metrics_path(args.archived_root)}", file=sys.stderr)
            return 2

    started = time.time()
    if not args.compare_only:
        stale = [j for j in jobs if j.record_path(args.runs_root).exists() or j.metrics_path(args.runs_root).exists()]
        if stale:
            print(f"ERROR: {args.runs_root} already holds {len(stale)} parity run(s); use a fresh, empty "
                  "folder (or --compare-only)", file=sys.stderr)
            return 2
        run_batch(jobs, args.runs_root, workers=args.workers, prune_raw_after_metrics=False)

    # Before any verdict: all 8 fresh metrics.json exist, and (when this invocation ran them)
    # were written during this invocation, not left over from an earlier run.
    for job in jobs:
        fresh_path = job.metrics_path(args.runs_root)
        if not fresh_path.exists():
            print(f"ERROR: fresh run did not produce {fresh_path}", file=sys.stderr)
            return 1
        mtime = fresh_path.stat().st_mtime
        stamp = time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(mtime))
        if not args.compare_only and mtime < started:
            print(f"ERROR: {fresh_path} predates this invocation ({stamp})", file=sys.stderr)
            return 1
        print(f"[fresh] {fresh_path} mtime {stamp}")

    report_rows: list[dict[str, str]] = []
    all_rows: list[dict[str, Any]] = []
    diff_fields: dict[str, int] = {}
    for job in jobs:
        fresh_path = job.metrics_path(args.runs_root)
        if not fresh_path.exists():
            print(f"ERROR: fresh run did not produce {fresh_path}", file=sys.stderr)
            return 1
        archived = json.loads(job.metrics_path(args.archived_root).read_text(encoding="utf-8"))
        fresh = json.loads(fresh_path.read_text(encoding="utf-8"))
        for row in compare_metrics(archived, fresh):
            all_rows.append(row)
            report_rows.append({
                "cell": cell_name(job),
                "field": row["field"],
                "archived_value": _render(row["archived"]),
                "aws_value": _render(row["aws"]),
                "equal": "yes" if row["equal"] else "no",
            })
            if not row["equal"]:
                diff_fields[row["field"]] = diff_fields.get(row["field"], 0) + 1

    args.report.parent.mkdir(parents=True, exist_ok=True)
    with args.report.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=["cell", "field", "archived_value", "aws_value", "equal"])
        writer.writeheader()
        writer.writerows(report_rows)

    # Diagnostic only (not part of the verdict): did the paired-CRN route generator reproduce
    # the archived shared.rou.xml byte for byte?
    seen: set[Path] = set()
    for job in jobs:
        rel = job.rou_path(Path("."))
        if rel in seen:
            continue
        seen.add(rel)
        same = _sha256(job.rou_path(args.archived_root)) == _sha256(job.rou_path(args.runs_root))
        print(f"[routes] {job.testbed}/{job.scenario_tag}/seed{job.seed}/shared.rou.xml "
              f"byte-identical: {'yes' if same else 'no'}")
    for field, count in sorted(diff_fields.items()):
        print(f"[diff] {field}: differs in {count}/{len(jobs)} cells")
    print(f"[parity] {len(report_rows)} fields compared across {len(jobs)} cells -> {args.report}")

    strict = verdict(all_rows)
    print(strict)
    print(verdict(all_rows, PLATFORM_DEPENDENT_FIELDS))
    return 0 if strict.startswith("PARITY PASS") else 1


if __name__ == "__main__":
    raise SystemExit(main())
