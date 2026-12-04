"""Per-run integrity and kernel-activity rows read from finished batch outputs (no SUMO launched).

Sources per run: `record.json` (status, flags, collisions, teleports, safety violations), the SUMO
`errors.log` (teleport reasons, EV teleports, collision events), and `kernel_summary.json`
(mode tick counts and CPU statistics). Every value is read from disk, never imputed.
"""

from __future__ import annotations

import math
import re
from collections import Counter
from pathlib import Path
from typing import Any

from src.analysis.kpis import ALL_KPIS, _dig, _load_json
from src.batch.runner import RunJob, read_record

TELEPORT_RE = re.compile(r"Teleporting vehicle '([^']+)'; ([^,]+),")
COLLISION_RE = re.compile(
    r"Vehicle '([^']+)' collision with (\w+) '([^']+)', lane='([^']+)', time=(\d+(?:\.\d+)?)"
)
EV_ID_PREFIX = "ev_"


def parse_errors_log(path: Path) -> dict[str, Any]:
    """Teleport reasons, EV teleports, and collision events from one SUMO error log."""
    out: dict[str, Any] = {"teleport_reasons": Counter(), "ev_teleports": 0, "collision_events": [],
                           "log_missing": not path.exists()}
    if out["log_missing"]:
        return out
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = TELEPORT_RE.search(line)
        if m:
            out["teleport_reasons"][m.group(2).strip()] += 1
            out["ev_teleports"] += int(m.group(1).startswith(EV_ID_PREFIX))
            continue
        m = COLLISION_RE.search(line)
        if m:
            out["collision_events"].append({"collider": m.group(1), "victim_kind": m.group(2),
                                            "victim": m.group(3), "lane": m.group(4),
                                            "time": float(m.group(5))})
    return out


def kernel_summary_path(job: RunJob, root: Path | str) -> Path:
    return job.seed_dir(root) / f"{job.run_key}.kernel_summary.json"


def integrity_row(job: RunJob, root: Path | str) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """One audit row per run (plus its collision events) with completeness checks.

    `kpis_missing` lists KPIs whose metrics.json path is absent or non-finite (t_settle, which is
    computed against the paired B1_FT run, is checked separately by the KPI collector).
    """
    rec = read_record(job, root) or {}
    log = parse_errors_log(job.seed_dir(root) / f"{job.run_key}.errors.log")
    metrics = _load_json(job.metrics_path(root))
    ks = _load_json(kernel_summary_path(job, root))
    missing: list[str] = []
    if metrics is not None:
        for spec in ALL_KPIS:
            if not spec.path:
                continue
            v = _dig(metrics, spec.path)
            if v is None or not math.isfinite(float(v)):
                missing.append(spec.name)
    modes = (ks or {}).get("mode_counts", {})
    collider_kinds = Counter("ev" if e["collider"].startswith(EV_ID_PREFIX) else "veh"
                             for e in log["collision_events"])
    row = {
        "controller": job.controller, "config_tag": job.config_tag, "testbed": job.testbed,
        "scenario": job.scenario_tag, "saturation": job.saturation, "ev_profile": job.ev_profile,
        "ped_regime": job.ped_regime, "seed": job.seed,
        "status": rec.get("status", "missing"),
        "record_missing": not rec, "metrics_missing": metrics is None,
        "kernel_summary_missing": ks is None, "errors_log_missing": bool(log["log_missing"]),
        "kpis_missing": ";".join(missing),
        "safety_violations": int(rec.get("safety_violations", 0) or 0),
        "collisions": int(rec.get("collisions", 0) or 0),
        "collision_events_by_ev": int(collider_kinds.get("ev", 0)),
        "teleports": int(rec.get("teleports_total", 0) or 0),
        "ev_teleports": int(log["ev_teleports"]),
        "teleport_reasons": ";".join(f"{k}={v}" for k, v in sorted(log["teleport_reasons"].items())),
        "pre_flush_ticks": int(modes.get("PRE_FLUSH_IRQ", 0)),
        "ev_isr_ticks": int(modes.get("EV_PREEMPT_ISR", 0)),
        "gate_enabled": (ks or {}).get("enable_spillback_gate"),
        "mean_cpu_ms": (ks or {}).get("mean_cpu_ms"),
        "p95_cpu_ms": (ks or {}).get("p95_cpu_ms"),
        "p99_cpu_ms": (ks or {}).get("p99_cpu_ms"),
        "max_cpu_ms": (ks or {}).get("max_cpu_ms"),
        "wall_s": rec.get("wall_s"),
        "workers": rec.get("workers"),
    }
    events = [{"controller": job.controller, "testbed": job.testbed, "scenario": job.scenario_tag,
               "seed": job.seed, **e} for e in log["collision_events"]]
    return row, events
