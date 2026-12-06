"""Crash-safe, resumable multiprocessing `libsumo` batch runner (M4 pilot/sensitivity, M5 factorial).

Design invariants:
- **Paired CRN:** one shared `.rou.xml` per (testbed, scenario, seed) is generated in a worker
  *before* any controller run starts, then reused by every controller and sweep configuration.
- **One simulation per process:** `spawn` context with `maxtasksperchild=1`, so every run starts
  from a fresh `libsumo` instance (no cross-run state leakage).
- **Private detector output:** each run gets a private copy of the testbed `e2.add.xml` that
  writes to a per-run file. Otherwise parallel SUMO processes would all write to the shared
  `networks/<testbed>/e2_output.xml`.
- **Zero survivor bias:** every completed run keeps its `metrics.json`. Collisions, teleports, and
  safety violations are recorded as flags and never silently dropped.
- **Crash safety:** a run is complete only once its `<run_key>.record.json` has been written
  atomically as the final step. An interrupted run is simply re-executed on resume.
- **Optional S3 mirror:** with `s3_sync="s3://bucket/prefix"`, each finished run's files (plus the
  shared route file) are copied to `<prefix>/<testbed>/<scenario>/seed<N>/` with the AWS CLI.
"""

from __future__ import annotations

import csv
import json
import multiprocessing as mp
import os
import shutil
import subprocess
import time
import traceback
import xml.etree.ElementTree as ET
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

DEFAULT_HORIZON_S: float = 4200.0
DEFAULT_WARMUP_S: float = 600.0
DONE_STATUSES: frozenset[str] = frozenset({"ok", "flagged"})

# Short, stable abbreviations used in run keys / file names for ControllerRunConfig overrides
_OVERRIDE_ABBREV: dict[str, str] = {
    "beta": "b",
    "tau_v2x_s": "tau",
    "v2x_penetration": "p",
    "queue_sensing": "qs",
    "cv_detector_zone_m": "zone",
    "step_length_s": "dt",
    "latency_compensation": "lc",
    "alpha_age": "aa",
    "gamma_amortize": "ga",
    "d_max_s": "dmax",
    "enable_spillback_gate": "sg",
    # R1 reviewer-driven behaviours (fields added to ControllerRunConfig by their own prompts)
    "time_to_teleport": "tt",
    "enable_commit_retarget": "r2",
    "mp_slot_s": "tmp",
    "ssm": "ssm",
    "ssm_ttc_threshold_s": "sttc",
    "ssm_pet_threshold_s": "spet",
    "kernel_trace": "ktr",
}

# Per-run files (`<run_key>.<suffix>`) mirrored by the optional S3 sync
RUN_FILE_SUFFIXES: tuple[str, ...] = (
    "record.json",
    "metrics.json",
    "kernel_summary.json",
    "cross_series.json",
    "errors.log",
    "e2.add.xml",
    "stat.xml",
    "tripinfo.xml",
    "personinfo.xml",
    "queue.xml",
    "kernel.csv",
    "kernel_trace.csv.gz",
)

# Verbose raw outputs that `prune_raw_after_metrics` may delete after metrics extraction
_PRUNABLE_OUTPUT_KEYS: tuple[str, ...] = ("tripinfo", "personinfo", "queue", "kernel_csv")

MANIFEST_COLUMNS: tuple[str, ...] = (
    "run_key",
    "controller",
    "testbed",
    "scenario",
    "seed",
    "config_tag",
    "status",
    "flags",
    "wall_s",
    "collisions",
    "teleports_total",
    "safety_violations",
    "mean_cpu_ms",
    "pruned_raw",
    "workers",
    "metrics_path",
    "error",
)


def _fmt_value(value: Any) -> str:
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, float):
        return f"{value:g}"
    return str(value)


def _default_run_config_values() -> dict[str, Any]:
    from src.controllers.backend import ControllerRunConfig

    defaults = ControllerRunConfig()
    return {f.name: getattr(defaults, f.name) for f in fields(ControllerRunConfig)}


@dataclass(frozen=True, order=True)
class RunJob:
    """One controller x scenario x seed x configuration simulation run."""

    controller: str
    testbed: str
    saturation: str
    ev_profile: str
    ped_regime: str
    seed: int
    overrides: tuple[tuple[str, Any], ...] = ()
    sim_horizon_s: float = DEFAULT_HORIZON_S
    warmup_s: float = DEFAULT_WARMUP_S

    @property
    def scenario_tag(self) -> str:
        return f"{self.saturation}_{self.ev_profile}_{self.ped_regime}"

    @property
    def override_map(self) -> dict[str, Any]:
        return dict(self.overrides)

    @property
    def step_length_s(self) -> float:
        return float(self.override_map.get("step_length_s", 1.0))

    @property
    def config_tag(self) -> str:
        parts = [
            f"{_OVERRIDE_ABBREV.get(k, k)}{_fmt_value(v)}" for k, v in self.overrides
        ]
        if abs(self.sim_horizon_s - DEFAULT_HORIZON_S) > 1e-9:
            parts.append(f"h{_fmt_value(float(self.sim_horizon_s))}")
        return "_".join(parts) if parts else "base"

    @property
    def run_key(self) -> str:
        return f"{self.controller}__{self.config_tag}"

    def seed_dir(self, root: Path | str) -> Path:
        return Path(root) / self.testbed / self.scenario_tag / f"seed{self.seed}"

    def rou_path(self, root: Path | str) -> Path:
        return self.seed_dir(root) / "shared.rou.xml"

    def record_path(self, root: Path | str) -> Path:
        return self.seed_dir(root) / f"{self.run_key}.record.json"

    def metrics_path(self, root: Path | str) -> Path:
        return self.seed_dir(root) / f"{self.run_key}.metrics.json"

    def cross_series_path(self, root: Path | str) -> Path:
        return self.seed_dir(root) / f"{self.run_key}.cross_series.json"

    def run_config_kwargs(self) -> dict[str, Any]:
        kwargs: dict[str, Any] = {
            "step_length_s": 1.0,
            "sim_horizon_s": float(self.sim_horizon_s),
            "warmup_s": float(self.warmup_s),
            "seed": int(self.seed),
        }
        kwargs.update(self.override_map)
        return kwargs


def make_job(
    controller: str,
    testbed: str,
    saturation: str,
    ev_profile: str,
    ped_regime: str,
    seed: int,
    sim_horizon_s: float = DEFAULT_HORIZON_S,
    warmup_s: float = DEFAULT_WARMUP_S,
    **overrides: Any,
) -> RunJob:
    """Build a RunJob with canonical overrides (defaults dropped) so identical configs share a key."""
    defaults = _default_run_config_values()
    canonical: list[tuple[str, Any]] = []
    for key in sorted(overrides):
        if key not in defaults:
            raise KeyError(f"Unknown ControllerRunConfig field override: {key!r}")
        value = overrides[key]
        default = defaults[key]
        if isinstance(default, bool):
            value = bool(value)
        elif isinstance(default, float):
            value = float(value)
        elif isinstance(default, int):
            value = int(value)
        if value == default:
            continue
        canonical.append((key, value))
    return RunJob(
        controller=str(controller),
        testbed=str(testbed),
        saturation=str(saturation),
        ev_profile=str(ev_profile),
        ped_regime=str(ped_regime),
        seed=int(seed),
        overrides=tuple(canonical),
        sim_horizon_s=float(sim_horizon_s),
        warmup_s=float(warmup_s),
    )


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f".tmp{os.getpid()}")
    tmp.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def read_record(job: RunJob, root: Path | str) -> dict[str, Any] | None:
    """Load the completion record for `job`, or None if the run never finished."""
    path = job.record_path(root)
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def job_status(job: RunJob, root: Path | str) -> str:
    """Return `done`, `error` (previous attempt crashed; will be retried), or `pending`."""
    rec = read_record(job, root)
    if rec is None:
        return "pending"
    if rec.get("status") in DONE_STATUSES and job.metrics_path(root).exists():
        return "done"
    return "error"


def parse_s3_uri(uri: str) -> str:
    """Validate an `s3://bucket[/prefix]` URI and return it without a trailing slash."""
    if not uri.startswith("s3://") or not uri[len("s3://"):].split("/", 1)[0]:
        raise ValueError(f"expected s3://<bucket>/<prefix>, got {uri!r}")
    return uri.rstrip("/")


def s3_run_files(job: RunJob, root: Path | str) -> list[str]:
    """Names of the files in `job`'s seed directory that belong to this run (plus the routes)."""
    seed_dir = job.seed_dir(root)
    names = [f"{job.run_key}.{suffix}" for suffix in RUN_FILE_SUFFIXES]
    names.append(job.rou_path(root).name)
    return [n for n in names if (seed_dir / n).is_file()]


def sync_run_to_s3(
    job: RunJob,
    root: Path | str,
    s3_uri: str,
    run: Callable[..., subprocess.CompletedProcess[str]] = subprocess.run,
) -> str:
    """Copy one finished run's files to `<s3_uri>/<testbed>/<scenario>/seed<N>/`.

    Uses `aws s3 sync` restricted to this run's own files, so files of other runs still being
    written in the same seed directory are never uploaded half-finished. Returns "" on success,
    otherwise an error message (a failed upload never changes the run's status).
    """
    seed_dir = job.seed_dir(root)
    rel = seed_dir.relative_to(Path(root)).as_posix()
    dest = f"{parse_s3_uri(s3_uri)}/{rel}/"
    cmd = ["aws", "s3", "sync", str(seed_dir), dest, "--only-show-errors", "--exclude", "*"]
    for name in s3_run_files(job, root):
        cmd += ["--include", name]
    try:
        proc = run(cmd, capture_output=True, text=True, check=False)
    except OSError as exc:
        return f"{type(exc).__name__}: {exc}"
    if proc.returncode != 0:
        return f"aws s3 sync exit {proc.returncode}: {(proc.stderr or '').strip()[:500]}"
    return ""


# ----------------------------------------------------------------------------------------------
# Worker-side functions (top-level and picklable for the Windows `spawn` start method)
# ----------------------------------------------------------------------------------------------


def _init_worker() -> None:
    os.environ["USE_LIBSUMO"] = "1"


def generate_routes_for(job: RunJob, root: Path | str) -> str:
    """Generate the shared paired-CRN `.rou.xml` for `job`'s (testbed, scenario, seed) if missing."""
    from src.demand.calibration import EVProfile, PedestrianRegime, SaturationRegime
    from src.demand.generator import ScenarioSpec, generate_scenario_routes
    from src.demand.testbed_registry import load_corridor_meta

    rou = job.rou_path(root)
    if rou.exists() and rou.stat().st_size > 0:
        return str(rou)
    rou.parent.mkdir(parents=True, exist_ok=True)
    spec = ScenarioSpec(
        testbed=job.testbed,
        saturation=SaturationRegime(job.saturation),
        ev_profile=EVProfile(job.ev_profile),
        ped_regime=PedestrianRegime(job.ped_regime),
        seed=int(job.seed),
        sim_horizon_s=float(job.sim_horizon_s),
        warmup_s=float(job.warmup_s),
    )
    tmp = rou.with_name(f"shared.tmp{os.getpid()}.rou.xml")
    generate_scenario_routes(spec, tmp, meta=load_corridor_meta(job.testbed))
    os.replace(tmp, rou)
    return str(rou)


def _write_private_e2_additional(src_add: Path, dst_add: Path, e2_output: Path) -> Path:
    tree = ET.parse(str(src_add))
    for elem in tree.getroot().iter():
        if "file" in elem.attrib:
            elem.set("file", str(e2_output.resolve()))
    dst_add.parent.mkdir(parents=True, exist_ok=True)
    tree.write(str(dst_add), encoding="utf-8", xml_declaration=True)
    return dst_add


def _replace_additional_file(cmd: Sequence[str], new_add: Path) -> list[str]:
    out = list(cmd)
    idx = out.index("--additional-files")
    out[idx + 1] = str(new_add)
    return out


def _add_ssm_outputs(
    cmd: Sequence[str],
    outputs: dict[str, Path],
    seed_dir: Path,
    prefix: str,
    cfg: Any,
    net_file: Path,
) -> tuple[list[str], dict[str, Path]]:
    """R1 P5: SSM device on every vehicle + crossing-filtered FCD (see src.telemetry.ssm)."""
    from src.telemetry.ssm import (
        crosswalk_conflict_zones,
        fcd_sumo_args,
        ssm_sumo_args,
        write_fcd_filter_additional,
    )

    out = dict(outputs)
    out["ssm"] = seed_dir / f"{prefix}.ssm.xml"
    out["fcd"] = seed_dir / f"{prefix}.fcd.xml"
    out["fcd_filter_add"] = seed_dir / f"{prefix}.fcd_filter.add.xml"
    frames, _ = crosswalk_conflict_zones(str(Path(net_file).resolve()))
    shape_ids = write_fcd_filter_additional(frames, out["fcd_filter_add"])
    new_cmd = list(cmd)
    idx = new_cmd.index("--additional-files")
    new_cmd[idx + 1] = f"{new_cmd[idx + 1]},{out['fcd_filter_add']}"
    new_cmd += ssm_sumo_args(out["ssm"], cfg.ssm_ttc_threshold_s, cfg.ssm_pet_threshold_s)
    new_cmd += fcd_sumo_args(out["fcd"], shape_ids)
    return new_cmd, out


def _append_ssm_metrics(
    job: RunJob, root: str, outputs: dict[str, Path], cfg: Any, net_file: Path, rou: Path
) -> None:
    """Parse SSM + FCD into metrics.json["ssm"], then delete the raw SSM/FCD files."""
    from src.telemetry.ssm import compute_ped_pet, parse_ssm_output

    ssm = parse_ssm_output(outputs["ssm"], job.warmup_s, job.sim_horizon_s,
                           cfg.ssm_ttc_threshold_s, cfg.ssm_pet_threshold_s)
    ped = compute_ped_pet(outputs["fcd"], net_file, rou, job.warmup_s, job.sim_horizon_s,
                          cfg.ssm_pet_threshold_s, step_s=cfg.step_length_s)
    section = {
        "ttc_threshold_s": cfg.ssm_ttc_threshold_s,
        "pet_threshold_s": cfg.ssm_pet_threshold_s,
        **ssm,
        **ped,
        "person_foes_native": ssm["person_foe_records"] > 0,
    }
    path = job.metrics_path(root)
    payload = json.loads(path.read_text(encoding="utf-8"))
    payload["ssm"] = section
    _write_json_atomic(path, payload)
    for key in ("ssm", "fcd", "fcd_filter_add"):
        Path(outputs[key]).unlink(missing_ok=True)


def execute_run(
    job: RunJob,
    root: str,
    prune_raw_after_metrics: bool = False,
    keep_raw_seed: int | None = 1001,
    workers: int = 1,
) -> dict[str, Any]:
    """Execute one closed-loop SUMO run, audit it, extract metrics, and write its record."""
    t0 = time.perf_counter()
    seed_dir = job.seed_dir(root)
    seed_dir.mkdir(parents=True, exist_ok=True)
    record: dict[str, Any] = {
        "run_key": job.run_key,
        "controller": job.controller,
        "testbed": job.testbed,
        "scenario": job.scenario_tag,
        "saturation": job.saturation,
        "ev_profile": job.ev_profile,
        "ped_regime": job.ped_regime,
        "seed": job.seed,
        "config_tag": job.config_tag,
        "overrides": dict(job.overrides),
        "step_length_s": job.step_length_s,
        "status": "error",
        "flags": [],
        "workers": int(workers),
        "pid": os.getpid(),
        "pruned_raw": False,
        "metrics_path": str(job.metrics_path(root)),
        "error": "",
    }
    try:
        os.environ["USE_LIBSUMO"] = "1"
        from src.controllers import create_controller
        from src.controllers.backend import ControllerRunConfig
        from src.demand.generator import build_benchmark_sumo_command
        from src.demand.testbed_registry import load_corridor_meta, resolve_testbed_paths
        from src.telemetry.integrity_audit import audit_simulation_run
        from src.telemetry.kernel_logger import KernelTelemetryLogger
        from src.telemetry.xml_parser import extract_run_metrics

        rou = Path(generate_routes_for(job, root))
        meta = load_corridor_meta(job.testbed)
        paths = resolve_testbed_paths(meta.testbed_id)
        cfg = ControllerRunConfig(**job.run_config_kwargs())
        prefix = job.run_key

        cmd, outputs = build_benchmark_sumo_command(
            testbed=meta.testbed_id,
            rou_file=rou,
            output_dir=seed_dir,
            seed=job.seed,
            step_length_s=cfg.step_length_s,
            gui=False,
            run_prefix=prefix,
            time_to_teleport_s=cfg.time_to_teleport,
        )
        e2_out = seed_dir / f"{prefix}.e2.xml"
        private_add = _write_private_e2_additional(
            paths.e2_file, seed_dir / f"{prefix}.e2.add.xml", e2_out
        )
        cmd = _replace_additional_file(cmd, private_add)
        if cfg.ssm:
            cmd, outputs = _add_ssm_outputs(cmd, outputs, seed_dir, prefix, cfg, paths.net_file)
        outputs["kernel_csv"] = seed_dir / f"{prefix}.kernel.csv"
        outputs["kernel_summary"] = seed_dir / f"{prefix}.kernel_summary.json"
        outputs["rou_file"] = rou

        controller = create_controller(
            controller_name=job.controller,
            testbed=meta.testbed_id,
            run_config=cfg,
            use_libsumo=True,
            gui=False,
        )
        logger = KernelTelemetryLogger(
            csv_path=outputs["kernel_csv"], summary_path=outputs["kernel_summary"]
        )
        kernel_summary = controller.run(cmd=cmd, kernel_logger=logger)

        # Audit BEFORE metrics extraction (which deletes the bulky emission XML)
        audit = audit_simulation_run(outputs=outputs, allow_teleports=True)
        metrics = extract_run_metrics(
            controller=job.controller,
            testbed=meta.testbed_id,
            seed=job.seed,
            outputs=outputs,
            kernel_summary=kernel_summary,
            warmup_s=job.warmup_s,
            horizon_s=job.sim_horizon_s,
            cleanup_emission_xml=True,
        )
        metrics.save_json(job.metrics_path(root))
        if cfg.ssm:
            _append_ssm_metrics(job, root, outputs, cfg, paths.net_file, rou)

        # Compact cross-street queue series so paired T_settle (vs. B1_FT baseline) can be
        # recomputed after the verbose queue.xml has been pruned.
        _write_json_atomic(
            job.cross_series_path(root),
            {
                "cross_street_series_m": [list(p) for p in metrics.queue.cross_street_series_m],
                "cross_street_mean_queue_m": metrics.queue.cross_street_mean_queue_m,
                "ev_clear_times": list(kernel_summary.get("ev_clear_times", ())),
                "irq_trigger_times": list(kernel_summary.get("irq_trigger_times", ())),
            },
        )

        flags: list[str] = []
        if audit.collisions != 0:
            flags.append(f"collisions={audit.collisions}")
        if audit.teleports_total != 0:
            flags.append(f"teleports={audit.teleports_total}")
        if audit.safety_violations != 0:
            flags.append(f"safety_violations={audit.safety_violations}")
        flags.extend(f"audit_error:{e}" for e in audit.errors)

        record.update(
            {
                "status": "ok" if (audit.passed and not flags) else "flagged",
                "flags": flags,
                "collisions": audit.collisions,
                "teleports_total": audit.teleports_total,
                "safety_violations": audit.safety_violations,
                "mean_cpu_ms": audit.mean_cpu_ms,
                "p99_cpu_ms": audit.p99_cpu_ms,
                "kernel_csv_rows": audit.kernel_csv_rows,
            }
        )

        # Private E2 detector dump is never analysed (E2 state is read live via TraCI)
        e2_out.unlink(missing_ok=True)

        # Flagged runs are pruned too: their metrics, kernel summary, audit flags, errors.log and
        # stat.xml are persisted, and any run is deterministically replayable from its paired
        # route file + seed. Only `keep_raw_seed` (and errored runs) keep the verbose raw logs.
        if (
            prune_raw_after_metrics
            and record["status"] in ("ok", "flagged")
            and (keep_raw_seed is None or job.seed != keep_raw_seed)
            and job.metrics_path(root).exists()
            and Path(outputs["kernel_summary"]).exists()
        ):
            for key in _PRUNABLE_OUTPUT_KEYS:
                if key == "kernel_csv" and cfg.kernel_trace:
                    continue  # R1 P4: traced runs keep their per-step kernel CSV
                Path(outputs[key]).unlink(missing_ok=True)
            record["pruned_raw"] = True
    except BaseException as exc:  # noqa: BLE001 - record any failure, never fabricate results
        record["status"] = "error"
        record["error"] = f"{type(exc).__name__}: {exc}\n{traceback.format_exc()[-4000:]}"
        if isinstance(exc, KeyboardInterrupt):
            raise
    finally:
        record["wall_s"] = round(time.perf_counter() - t0, 3)
        if record["status"] != "error":
            _sweep_stale_emission(job, root)
        _write_json_atomic(job.record_path(root), record)
    return record


def _emission_path(job: RunJob, root: Path | str) -> Path:
    return job.seed_dir(root) / f"{job.run_key}.emission.xml"


def _sweep_stale_emission(job: RunJob, root: Path | str) -> bool:
    """Delete a leftover `.emission.xml` for a run whose metrics were already extracted.

    Observed on Windows/libsumo: after the fully parsed emission XML is deleted, a truncated
    partial copy can reappear at the same path from the worker process. It is never analysed
    (metrics.json records the complete file's size and post-warm-up record count), so it is
    removed. Returns True if a stale file was found and removed.
    """
    path = _emission_path(job, root)
    if path.exists() and job.metrics_path(root).exists():
        try:
            path.unlink()
            return True
        except OSError:
            return False
    return False


def sweep_stale_emission_files(jobs: Iterable[RunJob], root: Path | str) -> int:
    """Remove stale emission XMLs for all completed jobs (call after all workers have exited)."""
    return sum(
        1 for job in jobs if job_status(job, root) == "done" and _sweep_stale_emission(job, root)
    )


def _execute_star(args: tuple[RunJob, str, bool, int | None, int]) -> dict[str, Any]:
    return execute_run(*args)


def _routes_star(args: tuple[RunJob, str]) -> tuple[str, str]:
    job, root = args
    try:
        return generate_routes_for(job, root), ""
    except Exception as exc:  # noqa: BLE001
        return str(job.rou_path(root)), f"{type(exc).__name__}: {exc}"


# ----------------------------------------------------------------------------------------------
# Parent-side orchestration
# ----------------------------------------------------------------------------------------------


def _manifest_row(rec: dict[str, Any]) -> dict[str, Any]:
    row = {k: rec.get(k, "") for k in MANIFEST_COLUMNS}
    row["flags"] = ";".join(rec.get("flags", []))
    row["error"] = (rec.get("error") or "").splitlines()[0] if rec.get("error") else ""
    return row


def write_manifest(jobs: Iterable[RunJob], root: Path | str, manifest_path: Path | str) -> Path:
    """Rebuild the manifest CSV from per-run record files (the source of truth)."""
    out = Path(manifest_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(MANIFEST_COLUMNS))
        writer.writeheader()
        for job in sorted(set(jobs)):
            rec = read_record(job, root)
            if rec is None:
                rec = {
                    "run_key": job.run_key,
                    "controller": job.controller,
                    "testbed": job.testbed,
                    "scenario": job.scenario_tag,
                    "seed": job.seed,
                    "config_tag": job.config_tag,
                    "status": "pending",
                }
            writer.writerow(_manifest_row(rec))
    return out


def default_workers() -> int:
    return max(1, (os.cpu_count() or 2) - 1)


def run_batch(
    jobs: Sequence[RunJob],
    root: Path | str,
    workers: int | None = None,
    prune_raw_after_metrics: bool = False,
    keep_raw_seed: int | None = 1001,
    manifest_path: Path | str | None = None,
    log: Callable[[str], None] = print,
    s3_sync: str | None = None,
) -> list[dict[str, Any]]:
    """Execute all not-yet-completed jobs on a spawn-context libsumo worker pool.

    With `s3_sync="s3://bucket/prefix"`, every run that finishes in
    this batch (ok or flagged) is copied to S3 as soon as it completes.
    """
    root_s = str(Path(root))
    if s3_sync is not None:
        s3_sync = parse_s3_uri(s3_sync)
        if shutil.which("aws") is None:
            raise RuntimeError("--s3-sync needs the AWS CLI (`aws`) on PATH")
    s3_failures: list[str] = []
    n_workers = int(workers or default_workers())
    unique_jobs = sorted(set(jobs))
    pending = [j for j in unique_jobs if job_status(j, root_s) != "done"]
    log(
        f"[batch] {len(unique_jobs)} jobs | {len(unique_jobs) - len(pending)} already complete | "
        f"{len(pending)} to run on {n_workers} workers"
    )
    results: list[dict[str, Any]] = []
    if not pending:
        sweep_stale_emission_files(unique_jobs, root_s)
        if manifest_path is not None:
            write_manifest(unique_jobs, root_s, manifest_path)
        return results

    route_reps: dict[Path, RunJob] = {}
    for job in pending:
        route_reps.setdefault(job.rou_path(root_s), job)
    missing_routes = [j for p, j in route_reps.items() if not p.exists()]

    ctx = mp.get_context("spawn")
    pool = ctx.Pool(processes=n_workers, initializer=_init_worker, maxtasksperchild=1)
    t_start = time.perf_counter()
    try:
        if missing_routes:
            log(f"[batch] generating {len(missing_routes)} shared paired-CRN route files")
            for rou, err in pool.imap_unordered(
                _routes_star, [(j, root_s) for j in missing_routes]
            ):
                if err:
                    log(f"[batch] ROUTE ERROR {rou}: {err}")

        args = [
            (job, root_s, prune_raw_after_metrics, keep_raw_seed, n_workers) for job in pending
        ]
        for i, rec in enumerate(pool.imap_unordered(_execute_star, args), start=1):
            results.append(rec)
            elapsed = time.perf_counter() - t_start
            eta_s = elapsed / i * (len(pending) - i)
            flag_txt = f" flags={';'.join(rec['flags'])}" if rec.get("flags") else ""
            err_txt = f" ERROR={rec['error'].splitlines()[0]}" if rec.get("error") else ""
            log(
                f"[{i}/{len(pending)}] {rec['status']:7s} {rec['testbed']} {rec['scenario']} "
                f"seed{rec['seed']} {rec['run_key']} {rec.get('wall_s', 0):.0f}s "
                f"| elapsed {elapsed / 3600:.2f} h, ETA {eta_s / 3600:.2f} h{flag_txt}{err_txt}"
            )
            if s3_sync is not None and rec["status"] in DONE_STATUSES:
                done_job = _job_for_record(pending, rec)
                s3_err = sync_run_to_s3(done_job, root_s, s3_sync)
                if s3_err:
                    s3_failures.append(f"{done_job.seed_dir(root_s)}/{done_job.run_key}")
                    log(f"[s3] SYNC FAILED {done_job.run_key} {done_job.seed_dir(root_s)}: {s3_err}")
        pool.close()
    except KeyboardInterrupt:
        log("[batch] interrupted - terminating workers (completed runs are kept; re-run to resume)")
        pool.terminate()
        raise
    finally:
        pool.terminate()
        pool.join()
        # All worker processes have exited: remove any late-reappearing emission XMLs
        n_swept = sweep_stale_emission_files(unique_jobs, root_s)
        if n_swept:
            log(f"[batch] removed {n_swept} stale post-run emission XML file(s) (metrics already extracted)")
        if manifest_path is not None:
            write_manifest(unique_jobs, root_s, manifest_path)

    n_err = sum(1 for r in results if r["status"] == "error")
    n_flag = sum(1 for r in results if r["status"] == "flagged")
    log(f"[batch] finished: {len(results) - n_err - n_flag} ok, {n_flag} flagged, {n_err} errors")
    if s3_sync is not None:
        log(f"[s3] {len(results) - n_err - len(s3_failures)} run(s) synced to {s3_sync}, "
            f"{len(s3_failures)} failed")
    return results


def _job_for_record(jobs: Sequence[RunJob], rec: dict[str, Any]) -> RunJob:
    """Map a worker's completion record back to its RunJob."""
    for job in jobs:
        if (
            job.run_key == rec["run_key"]
            and job.testbed == rec["testbed"]
            and job.scenario_tag == rec["scenario"]
            and job.seed == rec["seed"]
        ):
            return job
    raise KeyError(f"no job for record {rec['run_key']} {rec['testbed']} {rec['scenario']} {rec['seed']}")
