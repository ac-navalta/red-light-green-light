"""KPI extraction from per-run `metrics.json` + paired T_settle against the B1_FT baseline.

Every value is read programmatically from files written by `src.batch.runner.execute_run`;
nothing is interpolated or imputed. Missing runs simply produce no row.
"""

from __future__ import annotations

import json
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from src.batch.runner import RunJob, job_status, make_job, read_record
from src.telemetry.xml_parser import compute_t_settle


@dataclass(frozen=True)
class KpiSpec:
    """A scalar KPI read from metrics.json by key path (or computed when `path` is empty)."""

    name: str
    path: tuple[str, ...]
    unit: str
    abs_tol_floor_is_step: bool = False  # FHWA abs tolerance floor = one simulation step
    # Count path that must be > 0 for the KPI to exist. The XML parser writes 0.0 for a tier mean
    # when the run has no EV of that tier; that placeholder is not a measurement and is skipped.
    defined_if_count: tuple[str, ...] = ()


# KPIs that drive FHWA replication sizing (user decision, M4 plan)
PRIMARY_KPIS: tuple[KpiSpec, ...] = (
    KpiSpec("ev_duration_s", ("tripinfo", "ev_duration_mean_s"), "s"),
    KpiSpec("ev_waiting_s", ("tripinfo", "ev_waiting_time_mean_s"), "s", abs_tol_floor_is_step=True),
    KpiSpec("civ_wait_mean_s", ("tripinfo", "civ_waiting_time_stats", "mean"), "s"),
    KpiSpec("ped_wait_mean_s", ("personinfo", "ped_waiting_time_stats", "mean"), "s"),
)

# Reported, but never used to size N
SECONDARY_KPIS: tuple[KpiSpec, ...] = (
    KpiSpec("t_settle_paired_s", (), "s"),
    KpiSpec("max_starvation_s", ("kernel_summary", "max_phase_starvation_s"), "s"),
    KpiSpec("civ_wait_p95_s", ("tripinfo", "civ_waiting_time_stats", "p95"), "s"),
    KpiSpec("co2_kg", ("tripinfo", "co2_total_kg"), "kg"),
    KpiSpec("ev_tier1_duration_s", ("tripinfo", "ev_tier1_duration_mean_s"), "s",
            defined_if_count=("tripinfo", "ev_tier1_count")),
    KpiSpec("ev_tier2_duration_s", ("tripinfo", "ev_tier2_duration_mean_s"), "s",
            defined_if_count=("tripinfo", "ev_tier2_count")),
    KpiSpec("civ_throughput_vph", ("tripinfo", "civ_throughput_vph"), "veh/h"),
    KpiSpec("mean_cpu_ms", ("kernel_summary", "mean_cpu_ms"), "ms"),
    # RQ1 (M5): EV time loss and number of stops; max duration / unfinished count feed the SLA criteria
    KpiSpec("ev_time_loss_s", ("tripinfo", "ev_time_loss_mean_s"), "s"),
    KpiSpec("ev_waiting_count", ("tripinfo", "ev_waiting_count_mean"), "count"),
    KpiSpec("ev_duration_max_s", ("tripinfo", "ev_duration_max_s"), "s"),
    KpiSpec("ev_unfinished", ("tripinfo", "ev_unfinished_count"), "count"),
    # RQ3 (M5): per-tier EV waiting, network/arterial max jam, spillback rate (queue >= 85% of lane)
    KpiSpec("ev_tier1_waiting_s", ("tripinfo", "ev_tier1_waiting_time_mean_s"), "s",
            defined_if_count=("tripinfo", "ev_tier1_count")),
    KpiSpec("ev_tier2_waiting_s", ("tripinfo", "ev_tier2_waiting_time_mean_s"), "s",
            defined_if_count=("tripinfo", "ev_tier2_count")),
    KpiSpec("max_jam_m", ("queue", "max_jam_length_m"), "m"),
    KpiSpec("arterial_max_jam_m", ("queue", "arterial_max_jam_m"), "m"),
    KpiSpec("spillback_rate", ("queue", "spillback_rate"), "fraction"),
)

# R1 (P1, teleport disabled): gridlock retention. Both are read from fields metrics.json has always
# held, so default runs stay bit-for-bit identical to m5-complete.
R1_KPIS: tuple[KpiSpec, ...] = (
    # Vehicles still in the network when the run closes at t = 4,200 s (SUMO statistic "running")
    KpiSpec("veh_in_network_end", ("statistic", "vehicles_running"), "count"),
    # Civilian trips departed at or after the 600 s warm-up that did not finish (write-unfinished)
    KpiSpec("veh_unfinished", ("tripinfo", "civ_unfinished_count"), "count"),
    # R1 P2: times R2 commit-point retargeting fired (absent in m5-complete runs -> no row)
    KpiSpec("r2_retargets", ("kernel_summary", "r2_retargets"), "count"),
    # R1 P5: surrogate safety measures (metrics.json["ssm"], written only with --override ssm=true,
    # so m5-complete and other runs have no row). See src/telemetry/ssm.py for definitions.
    KpiSpec("ssm_ttc_conflicts", ("ssm", "ttc_conflicts"), "count"),
    KpiSpec("ssm_pet_conflicts", ("ssm", "pet_conflicts"), "count"),
    KpiSpec("ssm_drac_max", ("ssm", "drac_max"), "m/s^2"),
    KpiSpec("ped_pet_conflicts", ("ssm", "ped_pet_conflicts"), "count"),
    KpiSpec("ped_pet_overlaps", ("ssm", "ped_pet_overlaps"), "count"),
    KpiSpec("ped_pet_events", ("ssm", "ped_pet_events"), "count"),
    KpiSpec("ped_pet_min_s", ("ssm", "ped_pet_min_s"), "s"),
)

ALL_KPIS: tuple[KpiSpec, ...] = PRIMARY_KPIS + SECONDARY_KPIS + R1_KPIS

# Overrides that change the simulated world rather than the controller. The paired B1_FT baseline
# for T_settle must share them (e.g. a teleport-disabled run is paired with a teleport-disabled
# B1_FT run). Defaults are dropped by make_job, so m5 pairing is unchanged.
# `ssm` (R1 P5) is measurement only (the smoke runs reproduce the archived non-SSM metrics
# bit-for-bit), but pairing on it keeps an SSM run store self-contained: <ctrl>__ssm1 pairs with
# B1_FT__ssm1 in the same runs root.
ENVIRONMENT_OVERRIDES: tuple[str, ...] = ("step_length_s", "time_to_teleport", "ssm")
KPI_BY_NAME: dict[str, KpiSpec] = {k.name: k for k in ALL_KPIS}


def _dig(payload: Mapping[str, Any], path: tuple[str, ...]) -> float | None:
    cur: Any = payload
    for key in path:
        if not isinstance(cur, Mapping) or key not in cur:
            return None
        cur = cur[key]
    try:
        return float(cur)
    except (TypeError, ValueError):
        return None


def _load_json(path: Path) -> dict[str, Any] | None:
    if not path.exists():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def paired_t_settle(
    job: RunJob,
    root: Path | str,
    b1_baseline_cross_queue_m: float | None,
) -> float | None:
    """Recompute T_settle for `job` against the paired B1_FT cross-street baseline."""
    side = _load_json(job.cross_series_path(root))
    if side is None or b1_baseline_cross_queue_m is None:
        return None
    res = compute_t_settle(
        cross_street_series_m=[tuple(p) for p in side["cross_street_series_m"]],
        ev_clear_times=side.get("ev_clear_times", ()),
        baseline_cross_queue_m=float(b1_baseline_cross_queue_m),
        irq_trigger_times=side.get("irq_trigger_times", ()),
        warmup_s=job.warmup_s,
        horizon_s=job.sim_horizon_s,
    )
    return float(res.t_settle_s)


def collect_kpi_rows(
    jobs: Iterable[RunJob],
    root: Path | str,
    b1_baseline_controller: str = "B1_FT",
    b1_roots: Iterable[Path | str] = (),
) -> list[dict[str, Any]]:
    """Long-format KPI rows for every completed job (status ok or flagged).

    The paired B1_FT baseline for T_settle is looked up in `root` first, then in each of
    `b1_roots` (read only; e.g. the archived results/m4/runs for experiments whose own runs root
    holds no B1_FT runs).
    """
    baseline_roots: tuple[Path | str, ...] = (root, *tuple(b1_roots))
    job_list = sorted(set(jobs))
    b1_cache: dict[RunJob, float | None] = {}

    def b1_baseline(job: RunJob) -> float | None:
        # Paired non-EVP baseline: B1_FT on the same (testbed, scenario, seed, horizon) and the
        # same environment overrides (step, time-to-teleport), whether or not that B1 run belongs
        # to `jobs` (e.g. sensitivity reuses pilot B1 runs).
        env = {k: v for k, v in job.overrides if k in ENVIRONMENT_OVERRIDES}
        env.setdefault("step_length_s", job.step_length_s)
        b1_job = make_job(
            b1_baseline_controller,
            job.testbed,
            job.saturation,
            job.ev_profile,
            job.ped_regime,
            job.seed,
            sim_horizon_s=job.sim_horizon_s,
            warmup_s=job.warmup_s,
            **env,
        )
        if b1_job not in b1_cache:
            side = None
            for broot in baseline_roots:
                side = _load_json(b1_job.cross_series_path(broot))
                if side is not None:
                    break
            b1_cache[b1_job] = None if side is None else float(side["cross_street_mean_queue_m"])
        return b1_cache[b1_job]

    rows: list[dict[str, Any]] = []
    for job in job_list:
        if job_status(job, root) != "done":
            continue
        metrics = _load_json(job.metrics_path(root)) or {}
        rec = read_record(job, root) or {}
        for spec in ALL_KPIS:
            if spec.defined_if_count and not (_dig(metrics, spec.defined_if_count) or 0.0) > 0.0:
                continue
            if spec.name == "t_settle_paired_s":
                value = paired_t_settle(job, root, b1_baseline(job))
            else:
                value = _dig(metrics, spec.path)
            if value is None:
                continue
            rows.append(
                {
                    "testbed": job.testbed,
                    "scenario": job.scenario_tag,
                    "saturation": job.saturation,
                    "ev_profile": job.ev_profile,
                    "ped_regime": job.ped_regime,
                    "controller": job.controller,
                    "config_tag": job.config_tag,
                    "seed": job.seed,
                    "step_length_s": job.step_length_s,
                    "kpi": spec.name,
                    "value": value,
                    "status": rec.get("status", ""),
                    "flags": ";".join(rec.get("flags", [])),
                }
            )
    return rows
