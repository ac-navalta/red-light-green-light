"""R1 guard: with every new flag at its default, a run reproduces m5-complete bit-for-bit.

Cell: testbed_a / vc_082_single_ev_ped_moderate / seed 1001, controllers GW_RTOS and B1_FT, full
4,200 s horizon (a shorter horizon could not be compared with the reference run).

Reference: the archived m5-complete run of this cell in results/m4/runs (read only). Prompt A's
strict parity FAIL came only from host-dependent fields; all 504 KPI fields matched the Windows
archive bit-for-bit, so the archive is the reference. Only if the archive is not extracted is the
same cell from the Prompt A parity run (results/r1/parity/runs, same code on this host) used. The
test skips only if neither is present.

"Equal" means every leaf field of metrics.json is identical except the 6 host-dependent fields in
r1_parity.PLATFORM_DEPENDENT_FIELDS: wall-clock kernel CPU timings (4), the kernel CSV path (it
contains the runs root and the OS path separator), and the emission XML size in bytes (line
endings and the run's paths in its header differ by OS). New run-time telemetry that m5-complete
did not record (ADDED_TELEMETRY_FIELDS) may appear only in the fresh run; every field the archive
holds must still be identical.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from r1_parity import PLATFORM_DEPENDENT_FIELDS, compare_metrics  # noqa: E402
from run_factorial import (  # noqa: E402
    DEFAULT_LOCKED_N,
    factorial_jobs,
    load_design,
    parse_overrides,
    parse_seeds,
    select_jobs,
)
from run_pilot import DEFAULT_LOCKED_PARAMS  # noqa: E402

from src.batch.runner import run_batch  # noqa: E402

REFERENCE_ROOTS: tuple[Path, ...] = (
    REPO_ROOT / "results" / "m4" / "runs",       # archived m5-complete run store (read only)
    REPO_ROOT / "results" / "r1" / "parity" / "runs",  # fallback: archive not extracted
)
CELL = ("testbed_a", "vc_082_single_ev_ped_moderate", 1001)
CONTROLLERS = ("GW_RTOS", "B1_FT")

# Every R1 override key, at its default value. Each reviewer prompt that adds a key adds it here
# (e.g. "time_to_teleport=300", "enable_commit_retarget=true", "ssm=false").
NEW_FLAG_DEFAULTS: tuple[str, ...] = ("time_to_teleport=300", "enable_commit_retarget=true")

# Counters added in R1 that the archived runs never wrote (additive; they change no behaviour)
ADDED_TELEMETRY_FIELDS: frozenset[str] = frozenset({"kernel_summary.r2_retargets"})


def _reference_root() -> Path | None:
    testbed, scenario, seed = CELL
    for root in REFERENCE_ROOTS:
        if all((root / testbed / scenario / f"seed{seed}" / f"{k}.metrics.json").exists()
               for k in ("GW_RTOS__b2", "B1_FT__base")):
            return root
    return None


def test_new_flags_at_defaults_reproduce_m5_complete(tmp_path: Path) -> None:
    ref_root = _reference_root()
    if ref_root is None:
        pytest.skip(f"no reference run for {CELL} in {[str(r) for r in REFERENCE_ROOTS]}")

    testbed, scenario, seed = CELL
    _, beta = load_design(REPO_ROOT / DEFAULT_LOCKED_N, REPO_ROOT / DEFAULT_LOCKED_PARAMS)
    jobs = select_jobs(
        factorial_jobs(parse_seeds([str(seed)]), beta, [testbed]),
        scenarios=[scenario],
        controllers=list(CONTROLLERS),
        overrides=parse_overrides(list(NEW_FLAG_DEFAULTS)),
    )
    # Defaults are dropped from the key, so the jobs ARE the archived m5 jobs
    assert sorted(j.run_key for j in jobs) == ["B1_FT__base", "GW_RTOS__b2"]
    reference_jobs = select_jobs(factorial_jobs([seed], beta, [testbed]), [scenario], list(CONTROLLERS))
    assert sorted(jobs) == sorted(reference_jobs)

    root = tmp_path / "runs"
    recs = run_batch(jobs, root, workers=2, log=lambda _m: None)
    assert len(recs) == 2 and all(r["status"] in {"ok", "flagged"} for r in recs), [r.get("error") for r in recs]

    # Paired CRN: the regenerated route file is identical to the reference's (the Windows archive
    # stores it with CRLF line endings, so compare with line endings normalised)
    def _lf(path: Path) -> bytes:
        return path.read_bytes().replace(b"\r\n", b"\n")

    assert _lf(jobs[0].rou_path(root)) == _lf(jobs[0].rou_path(ref_root))

    for job in jobs:
        fresh = json.loads(job.metrics_path(root).read_text(encoding="utf-8"))
        ref = json.loads(job.metrics_path(ref_root).read_text(encoding="utf-8"))
        rows = compare_metrics(ref, fresh)
        added = [r for r in rows if r["field"] in ADDED_TELEMETRY_FIELDS]
        assert all(r["archived"] == "<missing>" and r["aws"] != "<missing>" for r in added), added
        differing = [
            r for r in rows
            if not r["equal"] and r["field"] not in PLATFORM_DEPENDENT_FIELDS | ADDED_TELEMETRY_FIELDS
        ]
        assert not differing, (
            f"{job.run_key} vs {ref_root}: "
            + "; ".join(f"{r['field']}: {r['archived']!r} != {r['aws']!r}" for r in differing[:10])
        )
        assert len(rows) - len([r for r in rows if r["field"] in PLATFORM_DEPENDENT_FIELDS]) > 100
