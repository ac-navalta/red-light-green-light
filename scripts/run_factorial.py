"""M5 full factorial batch: execution only (KPI aggregation and inferential tests are M5 analysis).

Matrix: 2 testbeds x 3 V/C x 3 EV profiles x 2 ped regimes = 36 scenarios x 8 controllers x the
N paired CRN seeds locked in `results/m4/pilot/locked_N.json` (fixed N = 30: seeds 1001-1030).
Jobs are built by the same function as the M4 pilot (`run_pilot.build_jobs`) with the beta* from
`results/m4/locked_params.json`, so the 4 pilot seeds (1001-1004) share run keys with the pilot and
are reused, not re-run. Runs live in the shared run store (`results/m4/runs`), which is where that
reuse happens.

The runner refuses to start unless locked_N.json holds a fixed lock and its beta matches
locked_params.json, so M5 cannot silently run against a stale design.

Selectors and overrides (R1): `--seeds` (list and/or ranges, e.g. `1001-1004 1010`),
`--scenarios` (scenario tags, e.g. `vc_082_single_ev_ped_moderate`), `--controllers`, and a
repeatable `--override key=value` (any ControllerRunConfig field). Overrides are applied to every
selected job on top of the locked design; a value equal to the field default is dropped, so it
reproduces the archived run key. With no selector or override, the job list is exactly the M5
factorial. Paired CRN is untouched: route files depend only on (testbed, scenario, seed).

Results under results/m4/ and results/m5/ are read-only: a real (non --dry-run) batch refuses a
--runs-root or --output-dir inside them. Use results/r1/<experiment>/runs and results/r1/<experiment>.

The batch is resumable: a run whose record and metrics.json are already complete is skipped,
so re-running the same command after an interruption only executes the missing runs.

Typical use (Linux, repo root):
    source .venv/bin/activate
    export USE_LIBSUMO=1
    python scripts/run_factorial.py --dry-run --workers 3 --prune-raw-after-metrics
    python scripts/run_factorial.py --runs-root results/r1/<exp>/runs --output-dir results/r1/<exp> \
        --seeds 1001-1004 --scenarios vc_082_single_ev_ped_moderate --controllers GW_RTOS B1_FT \
        --override time_to_teleport=-1 --workers 3 --prune-raw-after-metrics [--s3-sync s3://<bucket>/<prefix>]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from run_pilot import DEFAULT_LOCKED_PARAMS, TESTBEDS, build_jobs  # noqa: E402

from src.batch.cli_support import (  # noqa: E402
    DEFAULT_CALIBRATION,
    DEFAULT_RUNS_ROOT,
    add_s3_sync_argument,
    dry_run_report,
)
from src.controllers import ALL_CONTROLLER_NAMES  # noqa: E402
from src.batch.runner import (  # noqa: E402
    RunJob,
    _default_run_config_values,
    default_workers,
    make_job,
    run_batch,
)

DEFAULT_LOCKED_N = Path("results") / "m4" / "pilot" / "locked_N.json"


class DesignLockError(RuntimeError):
    """The M4 design lockfiles are missing or inconsistent."""


def load_design(locked_n_path: Path, locked_params_path: Path) -> tuple[list[int], float]:
    """Return (paired seeds, beta*) from the M4 lockfiles, refusing anything but a consistent fixed lock."""
    if not locked_n_path.exists() or not locked_params_path.exists():
        raise DesignLockError(f"missing lockfile: {locked_n_path} / {locked_params_path}")
    lock = json.loads(locked_n_path.read_text(encoding="utf-8"))
    params = json.loads(locked_params_path.read_text(encoding="utf-8"))
    if lock.get("lock_mode") != "fixed_paired_crn":
        raise DesignLockError(f"{locked_n_path} is not a fixed paired-CRN lock (lock_mode={lock.get('lock_mode')!r})")
    seeds = [int(s) for s in lock["seeds"]]
    if len(seeds) != int(lock["N"]) or len(set(seeds)) != len(seeds):
        raise DesignLockError(f"{locked_n_path}: seeds do not match N = {lock['N']}")
    beta = float(params["beta"])
    if float(lock["beta_gw_rtos"]) != beta:
        raise DesignLockError(f"beta mismatch: locked_N.json used {lock['beta_gw_rtos']}, "
                              f"locked_params.json has {beta}; re-run the pilot aggregate first")
    return seeds, beta


def factorial_jobs(
    seeds: list[int],
    beta: float,
    testbeds: list[str] | None = None,
    controllers: list[str] | None = None,
) -> list[RunJob]:
    """M5 factorial jobs; `controllers` may also name registered R1 controllers (e.g. A3_NoR2)."""
    if controllers is None:
        return build_jobs(list(testbeds or TESTBEDS), seeds, beta)
    unknown = sorted(set(controllers) - set(ALL_CONTROLLER_NAMES))
    if unknown:
        raise ValueError(f"unknown controller(s) {unknown}; known: {list(ALL_CONTROLLER_NAMES)}")
    ordered = [c for c in ALL_CONTROLLER_NAMES if c in set(controllers)]
    return build_jobs(list(testbeds or TESTBEDS), seeds, beta, ordered)


# Fixed by the paired-CRN design; never overridable from this CLI
CRN_LOCKED_FIELDS: frozenset[str] = frozenset({"seed", "sim_horizon_s", "warmup_s", "step_length_s"})

ARCHIVE_DIRS: tuple[Path, ...] = (Path("results") / "m4", Path("results") / "m5")


def parse_seeds(tokens: list[str]) -> list[int]:
    """Parse seed tokens: `1001`, `1001-1004` (inclusive) or comma-joined mixes; sorted, unique."""
    seeds: set[int] = set()
    for token in tokens:
        for part in filter(None, token.split(",")):
            if "-" in part:
                lo, hi = (int(x) for x in part.split("-", 1))
                if hi < lo:
                    raise argparse.ArgumentTypeError(f"empty seed range {part!r}")
                seeds.update(range(lo, hi + 1))
            else:
                seeds.add(int(part))
    if not seeds:
        raise argparse.ArgumentTypeError("no seeds given")
    return sorted(seeds)


def _parse_bool(text: str) -> bool:
    low = text.strip().lower()
    if low in {"1", "true", "yes", "on"}:
        return True
    if low in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"not a boolean: {text!r}")


def parse_overrides(items: list[str]) -> dict[str, object]:
    """Parse repeated `key=value` items into typed ControllerRunConfig overrides."""
    defaults = _default_run_config_values()
    out: dict[str, object] = {}
    for item in items:
        if "=" not in item:
            raise ValueError(f"--override expects key=value, got {item!r}")
        key, raw = (x.strip() for x in item.split("=", 1))
        if key not in defaults:
            raise ValueError(f"--override: unknown ControllerRunConfig field {key!r}; "
                             f"known: {', '.join(sorted(defaults))}")
        if key in CRN_LOCKED_FIELDS:
            raise ValueError(f"--override {key} would break the paired CRN design "
                             "(4,200 s horizon, 600 s warm-up, 1.0 s step, paired seeds); not allowed")
        default = defaults[key]
        if key in out:
            raise ValueError(f"--override {key} given twice")
        if isinstance(default, bool):
            out[key] = _parse_bool(raw)
        elif isinstance(default, int):
            out[key] = int(raw)
        elif isinstance(default, float):
            out[key] = float(raw)
        else:
            out[key] = raw
    return out


def select_jobs(
    jobs: list[RunJob],
    scenarios: list[str] | None = None,
    controllers: list[str] | None = None,
    overrides: dict[str, object] | None = None,
) -> list[RunJob]:
    """Filter the factorial job list and apply overrides on top of each job's own overrides."""
    known_scn = sorted({j.scenario_tag for j in jobs})
    known_ctrl = sorted({j.controller for j in jobs})
    for name, given, known in (("scenario", scenarios, known_scn), ("controller", controllers, known_ctrl)):
        bad = sorted(set(given or ()) - set(known))
        if bad:
            raise ValueError(f"unknown {name}(s) {bad}; known: {known}")
    out: list[RunJob] = []
    for job in jobs:
        if scenarios and job.scenario_tag not in scenarios:
            continue
        if controllers and job.controller not in controllers:
            continue
        if overrides:
            merged = {**dict(job.overrides), **overrides}
            job = make_job(job.controller, job.testbed, job.saturation, job.ev_profile, job.ped_regime,
                           job.seed, sim_horizon_s=job.sim_horizon_s, warmup_s=job.warmup_s, **merged)
        out.append(job)
    return out


def inside_archive(path: Path) -> Path | None:
    """The archived results dir that `path` is (or is inside), else None."""
    resolved = path.resolve()
    for archive in ARCHIVE_DIRS:
        a = archive.resolve()
        if resolved == a or a in resolved.parents:
            return archive
    return None


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--output-dir", type=Path, default=Path("results") / "m5")
    p.add_argument("--locked-n", type=Path, default=DEFAULT_LOCKED_N)
    p.add_argument("--locked-params", type=Path, default=DEFAULT_LOCKED_PARAMS)
    p.add_argument("--testbeds", nargs="+", default=list(TESTBEDS), choices=TESTBEDS)
    p.add_argument("--seeds", nargs="+", default=None, metavar="SEED[-SEED]",
                   help="Seeds to run (list and/or inclusive ranges). Default: the locked N = 30 seeds.")
    p.add_argument("--scenarios", nargs="+", default=None, metavar="SCENARIO",
                   help="Scenario tags, e.g. vc_082_single_ev_ped_moderate. Default: all 18.")
    p.add_argument("--controllers", nargs="+", default=None, metavar="CONTROLLER",
                   help="Controllers to run. Default: all registered.")
    p.add_argument("--override", action="append", default=[], metavar="KEY=VALUE",
                   help="ControllerRunConfig override applied to every selected job (repeatable).")
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--prune-raw-after-metrics", action="store_true")
    p.add_argument("--keep-raw-seed", type=int, default=1001)
    p.add_argument("--calibration-file", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--contention", type=float, default=1.5)
    p.add_argument("--dry-run", action="store_true", help="Enumerate jobs and estimate budget only.")
    add_s3_sync_argument(p)
    return p.parse_args()


def main() -> int:
    args = _parse_args()
    try:
        seeds, beta = load_design(args.locked_n, args.locked_params)
    except DesignLockError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    try:
        if args.seeds is not None:
            seeds = parse_seeds(args.seeds)
        overrides = parse_overrides(args.override)
        jobs = select_jobs(factorial_jobs(seeds, beta, args.testbeds, args.controllers), args.scenarios,
                           args.controllers, overrides)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    n_scn = len({j.scenario_tag for j in jobs})
    n_ctrl = len({j.controller for j in jobs})
    print(f"[m5] {len(jobs)} jobs: {len(args.testbeds)} testbeds x {n_scn} scenarios x {n_ctrl} controllers x "
          f"N = {len(seeds)} seeds ({seeds[0]}-{seeds[-1]}); GW_RTOS / A2_NoSpillback beta* = {beta:g}"
          + (f"; overrides {overrides}" if overrides else ""))
    print(f"[m5] config tags: {', '.join(sorted({j.run_key for j in jobs}))}")
    if args.dry_run:
        dry_run_report(jobs, args.runs_root, args.workers, "M5 full factorial",
                       args.prune_raw_after_metrics, args.keep_raw_seed, args.calibration_file,
                       args.contention)
        return 0
    for label, path in (("--runs-root", args.runs_root), ("--output-dir", args.output_dir)):
        archive = inside_archive(path)
        if archive is not None:
            print(f"ERROR: {label} {path} is inside read-only {archive}/; use results/r1/<experiment>/...",
                  file=sys.stderr)
            return 2
    args.output_dir.mkdir(parents=True, exist_ok=True)
    run_batch(jobs, args.runs_root, workers=args.workers,
              prune_raw_after_metrics=args.prune_raw_after_metrics,
              keep_raw_seed=args.keep_raw_seed,
              manifest_path=args.output_dir / "manifest.csv",
              s3_sync=args.s3_sync)
    print(f"[m5] batch finished; manifest -> {args.output_dir / 'manifest.csv'}. "
          "KPI aggregation and statistics are the M5 analysis step.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
