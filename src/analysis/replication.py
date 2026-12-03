"""FHWA Traffic Analysis Toolbox Vol. III replication sizing from a 4-seed paired pilot.

    N_mm = ceil( (t_{n-1, 0.975} * s / tol)^2 ),   tol = max(0.05 * x_bar, abs_floor)
    N    = max(30, max over (controller, primary KPI) of N_mm)   per scenario

`abs_floor` is one simulation step (1.0 s) for EV waiting time only (user decision, M4 plan):
a 5% relative tolerance on a ~3 s mean would demand +-0.15 s precision, finer than one tick.
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np
from scipy import stats

from src.analysis.kpis import KPI_BY_NAME, PRIMARY_KPIS

PILOT_SEEDS: tuple[int, ...] = (1001, 1002, 1003, 1004)
T_CRIT_PILOT: float = 3.182  # t_{3, 0.975} (stats-verification rule, df = 3)
REL_TOL: float = 0.05
N_FLOOR: int = 30


def t_critical(n_seeds: int) -> float:
    """Two-sided 95% Student-t critical value for `n_seeds - 1` degrees of freedom."""
    return float(stats.t.ppf(0.975, n_seeds - 1))


def required_replications(
    mean: float,
    sd: float,
    t_crit: float = T_CRIT_PILOT,
    rel_tol: float = REL_TOL,
    abs_floor: float = 0.0,
) -> int | None:
    """FHWA minimum replications N_mm, or None when the tolerance is undefined (x_bar <= 0, no floor)."""
    tol = max(rel_tol * abs(float(mean)), float(abs_floor))
    if tol <= 0.0 or not math.isfinite(tol):
        return None
    raw = (float(t_crit) * float(sd) / tol) ** 2
    return int(math.ceil(raw - 1e-9))


@dataclass(frozen=True)
class SizingCell:
    """Pilot statistics and FHWA N_mm for one (scenario, controller, KPI) cell."""

    testbed: str
    scenario: str
    controller: str
    kpi: str
    n_seeds: int
    mean: float
    sd: float
    cv: float | None
    tol: float | None
    abs_floor: float
    n_mm: int | None
    n_flagged_runs: int
    excluded_reason: str


def size_cells(
    rows: Iterable[Mapping[str, Any]],
    step_length_s: float = 1.0,
    expected_seeds: Sequence[int] = PILOT_SEEDS,
    kpis: Sequence[str] = tuple(k.name for k in PRIMARY_KPIS),
) -> list[SizingCell]:
    """Compute FHWA sizing for every (testbed, scenario, controller, primary KPI) pilot cell."""
    groups: dict[tuple[str, str, str, str], list[Mapping[str, Any]]] = defaultdict(list)
    for r in rows:
        if r["kpi"] in kpis:
            groups[(r["testbed"], r["scenario"], r["controller"], r["kpi"])].append(r)

    t_crit = T_CRIT_PILOT
    cells: list[SizingCell] = []
    for (tb, scn, ctrl, kpi), grp in sorted(groups.items()):
        vals = np.asarray([float(g["value"]) for g in grp], dtype=np.float64)
        seeds = sorted(int(g["seed"]) for g in grp)
        n_flag = sum(1 for g in grp if g.get("status") == "flagged")
        mean = float(np.mean(vals))
        sd = float(np.std(vals, ddof=1)) if vals.size > 1 else 0.0
        spec = KPI_BY_NAME[kpi]
        floor = float(step_length_s) if spec.abs_tol_floor_is_step else 0.0
        reason = ""
        n_mm: int | None = None
        tol: float | None = None
        if seeds != sorted(expected_seeds):
            reason = f"incomplete pilot seeds {seeds}"
        else:
            n_mm = required_replications(mean, sd, t_crit=t_crit, abs_floor=floor)
            if n_mm is None:
                reason = "x_bar <= 0 with no absolute tolerance floor"
            else:
                tol = max(REL_TOL * abs(mean), floor)
        cells.append(
            SizingCell(
                testbed=tb,
                scenario=scn,
                controller=ctrl,
                kpi=kpi,
                n_seeds=len(seeds),
                mean=round(mean, 6),
                sd=round(sd, 6),
                cv=round(sd / mean, 6) if mean > 0 else None,
                tol=round(tol, 6) if tol is not None else None,
                abs_floor=floor,
                n_mm=n_mm,
                n_flagged_runs=n_flag,
                excluded_reason=reason,
            )
        )
    return cells


def lock_n_per_scenario(
    cells: Sequence[SizingCell],
    n_floor: int = N_FLOOR,
    expected_controllers: Sequence[str] | None = None,
) -> dict[str, dict[str, Any]]:
    """Lock N = max(n_floor, max N_mm) per (testbed, scenario); refuse to lock incomplete scenarios."""
    by_scn: dict[str, list[SizingCell]] = defaultdict(list)
    for c in cells:
        by_scn[f"{c.testbed}/{c.scenario}"].append(c)

    locked: dict[str, dict[str, Any]] = {}
    for key, grp in sorted(by_scn.items()):
        usable = [c for c in grp if c.n_mm is not None]
        excluded = [asdict(c) for c in grp if c.n_mm is None]
        controllers = {c.controller for c in grp}
        missing_ctrl = sorted(set(expected_controllers or ()) - controllers)
        incomplete = any("incomplete" in c.excluded_reason for c in grp) or bool(missing_ctrl)
        binding = max(usable, key=lambda c: (c.n_mm, c.controller, c.kpi), default=None)
        n_mm_max = binding.n_mm if binding is not None else None
        locked[key] = {
            "N": None if incomplete or n_mm_max is None else int(max(n_floor, n_mm_max)),
            "n_mm_max": n_mm_max,
            "binding_controller": binding.controller if binding else None,
            "binding_kpi": binding.kpi if binding else None,
            "binding_cv": binding.cv if binding else None,
            "complete": not incomplete,
            "missing_controllers": missing_ctrl,
            "excluded_cells": excluded,
            # Flagged runs counted once per controller (each run contributes to every KPI cell)
            "n_flagged_runs": int(
                sum(
                    max(c.n_flagged_runs for c in grp if c.controller == ctrl)
                    for ctrl in controllers
                )
            ),
        }
    return locked


# ------------------------------------------------------------------------------------------
# Fixed, compute-bounded N (M4 decision): every scenario uses the same N paired CRN seeds.
# ------------------------------------------------------------------------------------------

FIXED_N_RATIONALE: tuple[str, ...] = (
    "Fixed N paired common-random-number seeds for every scenario and controller (user decision, M4).",
    "The FHWA Vol. III per-scenario rule (N = max(30, max N_mm)) is reported, not enforced: it is "
    "driven by a few cells whose 4-seed pilot SD comes from a single gridlocked seed or from a "
    "zero-inflated / bimodal ev_waiting_s distribution, and its total exceeds the compute budget.",
    "Typical cells already need N_mm <= N: see evidence.n_mm_by_kpi (medians) and "
    "evidence.share_cells_n_mm_le_N.",
    "Paired CRN across all 8 controllers is retained so M5 comparisons use paired differences.",
    "Precision is reported per cell after M5 (t-based 95% CI with N seeds) instead of assumed.",
)


def fixed_n_evidence(
    cells: Sequence[SizingCell],
    rows: Iterable[Mapping[str, Any]],
    n_fixed: int,
    top_k: int = 5,
    zero_s: float = 1.0,
    large_s: float = 10.0,
) -> dict[str, Any]:
    """Pilot statistics that justify (or contradict) a fixed N, computed from the sizing cells and runs.

    - `n_mm_by_kpi`: median / p90 / max N_mm and the share of cells with N_mm <= n_fixed, per KPI.
    - `largest_cells`: the top-k N_mm cells per KPI with their per-seed values and run status, so a
      single gridlocked seed or a zero-inflated EV wait is visible.
    - `ev_waiting_mixed_cells`: cells with at least one seed below `zero_s` and one above `large_s`.
    """
    usable = [c for c in cells if c.n_mm is not None]
    values: dict[tuple[str, str, str, str], list[tuple[int, float, str]]] = defaultdict(list)
    for r in rows:
        key = (str(r["testbed"]), str(r["scenario"]), str(r["controller"]), str(r["kpi"]))
        values[key].append((int(r["seed"]), float(r["value"]), str(r.get("status", ""))))

    by_kpi: dict[str, Any] = {}
    largest: dict[str, list[dict[str, Any]]] = {}
    for kpi in sorted({c.kpi for c in usable}):
        grp = [c for c in usable if c.kpi == kpi]
        arr = np.array([c.n_mm for c in grp], dtype=float)
        by_kpi[kpi] = {
            "n_cells": int(arr.size),
            "median": float(np.median(arr)),
            "p90": float(np.quantile(arr, 0.9)),
            "max": int(arr.max()),
            "share_cells_n_mm_le_N": round(float((arr <= n_fixed).mean()), 4),
        }
        largest[kpi] = []
        for c in sorted(grp, key=lambda c: (-int(c.n_mm or 0), c.testbed, c.scenario, c.controller))[:top_k]:
            seeds = sorted(values.get((c.testbed, c.scenario, c.controller, c.kpi), []))
            largest[kpi].append({
                "cell": f"{c.testbed}/{c.scenario}/{c.controller}", "n_mm": c.n_mm, "cv": c.cv,
                "seed_values": {str(s): round(v, 3) for s, v, _ in seeds},
                "seed_status": {str(s): st for s, _, st in seeds},
            })

    mixed = []
    for (tb, scn, ctrl, kpi), seeds in sorted(values.items()):
        if kpi != "ev_waiting_s":
            continue
        vals = [v for _, v, _ in seeds]
        if vals and min(vals) < zero_s and max(vals) > large_s:
            mixed.append(f"{tb}/{scn}/{ctrl}")
    n_ew = sum(1 for k in values if k[3] == "ev_waiting_s")
    return {
        "n_fixed": int(n_fixed),
        "n_mm_by_kpi": by_kpi,
        "largest_cells": largest,
        "ev_waiting_mixed_cells": {"rule": f"min seed < {zero_s:g} s and max seed > {large_s:g} s",
                                   "count": len(mixed), "of_cells": n_ew, "cells": mixed},
    }
