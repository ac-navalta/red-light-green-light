"""M4 pre-lock diagnostics: integrity-flag audit, FHWA sizing alternatives, and M5 budget.

Reads only finished M4 outputs (record.json, SUMO errors.log, pilot_runs.csv); launches no SUMO.
Writes CSV/JSON tables to results/m4/diagnostics/ and prints a condensed report.

    .\\.venv\\Scripts\\python.exe scripts\\m4_diagnostics.py
"""

from __future__ import annotations

import json
import math
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from run_pilot import TESTBEDS  # noqa: E402
from run_pilot import build_jobs as build_pilot_jobs  # noqa: E402

from src.analysis.replication import N_FLOOR, PILOT_SEEDS, REL_TOL, T_CRIT_PILOT  # noqa: E402
from src.analysis.sensitivity import build_jobs as build_sens_jobs  # noqa: E402
from src.analysis.sensitivity import design_points  # noqa: E402
from src.batch.runner import RunJob, read_record  # noqa: E402

RUNS = Path("results") / "m4" / "runs"
OUT = Path("results") / "m4" / "diagnostics"
PILOT_CSV = Path("results") / "m4" / "pilot" / "pilot_runs.csv"
LOCKED_PARAMS = Path("results") / "m4" / "locked_params.json"
B5_AUDIT_CSV = OUT / "b5_pretrigger_audit.csv"  # written by scripts/m4_b5_pretrigger_audit.py
BETA_STAR = float(json.loads(LOCKED_PARAMS.read_text(encoding="utf-8"))["beta"])
M5_SEEDS_FIXED = 30
GATE_CONTROLLERS = ("GW_RTOS", "A1_NoDebt", "A2_NoSpillback")
WORKERS = 11
CORE4 = ("ev_duration_s", "ev_waiting_s", "civ_wait_mean_s", "ped_wait_mean_s")

_TELEPORT_RE = re.compile(r"Teleporting vehicle '([^']+)'; ([^,]+),")
_COLLISION_RE = re.compile(r"Vehicle '([^']+)' collision with (\w+) '([^']+)', lane='([^']+)', time=([\d.]+)")


# ------------------------------------------------------------------------------------------
# 1. Integrity-flag audit
# ------------------------------------------------------------------------------------------

def batch_jobs() -> dict[str, list[RunJob]]:
    s1, _ = build_sens_jobs(design_points(["beta"], None))
    s2, _ = build_sens_jobs(design_points(["tau", "penetration", "step"], BETA_STAR))
    pilot = build_pilot_jobs(list(TESTBEDS), list(PILOT_SEEDS), BETA_STAR)
    return {"stage1_beta": s1, "stage2_tau_pen_step": s2, "pilot": pilot}


def parse_errors_log(job: RunJob) -> dict[str, Any]:
    log = job.seed_dir(RUNS) / f"{job.run_key}.errors.log"
    out: dict[str, Any] = {"teleport_reasons": Counter(), "ev_teleports": 0, "collision_events": []}
    if not log.exists():
        out["log_missing"] = True
        return out
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        m = _TELEPORT_RE.search(line)
        if m:
            out["teleport_reasons"][m.group(2).strip()] += 1
            if m.group(1).startswith("ev_"):
                out["ev_teleports"] += 1
            continue
        m = _COLLISION_RE.search(line)
        if m:
            out["collision_events"].append(
                {"collider": m.group(1), "victim_kind": m.group(2), "victim": m.group(3),
                 "lane": m.group(4), "time": float(m.group(5))})
    return out


def audit(jobs_by_batch: dict[str, list[RunJob]]) -> tuple[pd.DataFrame, list[dict[str, Any]]]:
    rows: list[dict[str, Any]] = []
    collisions: list[dict[str, Any]] = []
    for batch, jobs in jobs_by_batch.items():
        for job in jobs:
            rec = read_record(job, RUNS) or {}
            log = parse_errors_log(job)
            row = {
                "batch": batch, "controller": job.controller, "config_tag": job.config_tag,
                "testbed": job.testbed, "scenario": job.scenario_tag, "seed": job.seed,
                "status": rec.get("status", "missing"),
                "safety_violations": int(rec.get("safety_violations", 0) or 0),
                "collisions": int(rec.get("collisions", 0) or 0),
                "teleports": int(rec.get("teleports_total", 0) or 0),
                "ev_teleports": log["ev_teleports"],
                "teleport_reasons": ";".join(f"{k}={v}" for k, v in sorted(log["teleport_reasons"].items())),
                "log_missing": bool(log.get("log_missing", False)),
            }
            rows.append(row)
            for ev in log["collision_events"]:
                collisions.append({"batch": batch, "controller": job.controller, "config_tag": job.config_tag,
                                   "scenario": f"{job.testbed}/{job.scenario_tag}", "seed": job.seed, **ev})
    return pd.DataFrame(rows), collisions


# ------------------------------------------------------------------------------------------
# 1b. Pillar 3 activation (spatial jam ratio): kernel mode counts and GW_RTOS vs A2 divergence
# ------------------------------------------------------------------------------------------

def gate_activity(jobs_by_batch: dict[str, list[RunJob]]) -> pd.DataFrame:
    """PRE_FLUSH_IRQ / EV_PREEMPT_ISR tick counts from each kernel-scheduled run's kernel_summary.json."""
    rows: list[dict[str, Any]] = []
    for batch, jobs in jobs_by_batch.items():
        for job in jobs:
            if job.controller not in GATE_CONTROLLERS:
                continue
            path = job.seed_dir(RUNS) / f"{job.run_key}.kernel_summary.json"
            ks = json.loads(path.read_text(encoding="utf-8")) if path.exists() else None
            modes = (ks or {}).get("mode_counts", {})
            rows.append({"batch": batch, "controller": job.controller, "config_tag": job.config_tag,
                         "testbed": job.testbed, "scenario": job.scenario_tag, "seed": job.seed,
                         "summary_missing": ks is None,
                         "gate_enabled": (ks or {}).get("enable_spillback_gate"),
                         "pre_flush_ticks": int(modes.get("PRE_FLUSH_IRQ", 0)),
                         "ev_isr_ticks": int(modes.get("EV_PREEMPT_ISR", 0))})
    return pd.DataFrame(rows)


def gw_vs_a2_pairs(pilot: pd.DataFrame, activity: pd.DataFrame) -> pd.DataFrame:
    """One row per pilot (testbed, scenario, seed): does GW_RTOS diverge from A2_NoSpillback on CORE4?"""
    df = pilot[pilot["kpi"].isin(CORE4) & pilot["controller"].isin(["GW_RTOS", "A2_NoSpillback"])]
    wide = df.pivot_table(index=["testbed", "scenario", "seed", "kpi"], columns="controller", values="value")
    wide = wide.dropna()
    wide["diff_a2_minus_gw"] = wide["A2_NoSpillback"] - wide["GW_RTOS"]
    per = wide["diff_a2_minus_gw"].unstack("kpi")
    per.columns = [f"a2_minus_gw__{k}" for k in per.columns]
    per["diverges"] = (per.abs() > 1e-9).any(axis=1)
    act = activity[(activity["batch"] == "pilot") & (activity["controller"] == "GW_RTOS")]
    act = act.set_index(["testbed", "scenario", "seed"])["pre_flush_ticks"].rename("gw_pre_flush_ticks")
    return per.join(act).reset_index()


def print_pillar3(activity: pd.DataFrame, pairs: pd.DataFrame, audit_runs: pd.DataFrame) -> None:
    print("\n== 1b. PILLAR 3 ACTIVATION (spatial jam ratio) ==")
    t = activity.groupby(["batch", "controller", "testbed"]).agg(
        runs=("seed", "count"), runs_with_pre_flush=("pre_flush_ticks", lambda s: int((s > 0).sum())),
        pre_flush_ticks=("pre_flush_ticks", "sum"), ev_isr_ticks=("ev_isr_ticks", "sum"),
        summaries_missing=("summary_missing", "sum"))
    t.to_csv(OUT / "pillar3_mode_counts.csv")
    print(t.to_string())
    sens = activity[activity["batch"] != "pilot"].drop_duplicates(["config_tag", "testbed", "scenario", "seed"])
    tc = sens.assign(firing=sens["pre_flush_ticks"] > 0).pivot_table(
        index="config_tag", columns="testbed", values=["firing", "pre_flush_ticks"], aggfunc="sum", fill_value=0)
    tc.columns = [f"{'runs_firing' if v == 'firing' else 'ticks'}:{tb}" for v, tb in tc.columns]
    tc.to_csv(OUT / "pillar3_pre_flush_by_sensitivity_config.csv")
    print(f"\n-- GW_RTOS PRE_FLUSH_IRQ by sensitivity config (80 runs each: 40 per testbed) --\n{tc.to_string()}")
    by_tb = pairs.groupby("testbed").agg(
        pairs=("seed", "count"), diverging=("diverges", "sum"),
        diverging_with_gw_pre_flush=("gw_pre_flush_ticks", lambda s: int((s > 0).sum())))
    print(f"\n-- pilot GW_RTOS vs A2_NoSpillback (paired seeds, core-4 KPIs) --\n{by_tb.to_string()}")
    dcols = [c for c in pairs.columns if c.startswith("a2_minus_gw__")]
    div = pairs[pairs["diverges"]]
    if not div.empty:
        stats = div.groupby("testbed")[dcols].agg(["mean", "median", "min", "max"])
        stats.columns = [f"{k.replace('a2_minus_gw__', '')}:{s}" for k, s in stats.columns]
        stats.T.to_csv(OUT / "pillar3_gw_vs_a2_divergence_stats.csv")
        print("A2 - GW_RTOS on diverging pairs (positive = GW_RTOS lower):")
        print(stats.T.to_string(float_format=lambda v: f"{v:,.2f}"))
    pairs.to_csv(OUT / "pillar3_gw_vs_a2_pairs.csv", index=False)
    if B5_AUDIT_CSV.exists():
        b5 = pd.read_csv(B5_AUDIT_CSV)
        g = b5.groupby("testbed").agg(
            runs=("seed", "count"), runs_firing=("fires", lambda s: int((s > 0).sum())),
            fire_calls=("fires", "sum"), raw_occ_would_fire=("raw_occ_would_fire", "sum"),
            max_jam_ratio=("max_jam_ratio", "max"), max_raw_occupancy=("max_raw_occupancy", "max"),
            replays_not_identical=("fields_different", lambda s: int((s > 0).sum())))
        print(f"\n-- B5_SDTLP >0.70 density pre-trigger (passive replay of pilot, {B5_AUDIT_CSV}) --\n{g.to_string()}")
    else:
        print(f"\n(B5 pre-trigger audit not found: run scripts/m4_b5_pretrigger_audit.py -> {B5_AUDIT_CSV})")
    gw_a = audit_runs[(audit_runs["batch"] == "pilot") & (audit_runs["controller"] == "GW_RTOS")
                      & (audit_runs["testbed"] == "testbed_a")]
    print(f"\nCHECK GW_RTOS pilot Testbed A: {len(gw_a)} runs, collisions = {int(gw_a['collisions'].sum())}, "
          f"safety violations = {int(gw_a['safety_violations'].sum())}, teleports = {int(gw_a['teleports'].sum())}, "
          f"EV teleports = {int(gw_a['ev_teleports'].sum())}")


# ------------------------------------------------------------------------------------------
# 2. FHWA sizing alternatives
# ------------------------------------------------------------------------------------------

def n_mm(mean: float, sd: float, floor: float = 0.0, ref: float | None = None) -> float:
    """FHWA N_mm; tolerance relative to `ref` (default: the mean itself)."""
    base = abs(mean if ref is None else ref)
    tol = max(REL_TOL * base, floor)
    if tol <= 0 or not math.isfinite(tol):
        return math.nan
    return float(math.ceil((T_CRIT_PILOT * sd / tol) ** 2 - 1e-9))


def marginal_cells(pilot: pd.DataFrame) -> pd.DataFrame:
    df = pilot[pilot["kpi"].isin(CORE4)]
    g = df.groupby(["testbed", "scenario", "controller", "kpi"])["value"]
    cells = g.agg(n="count", mean="mean", sd=lambda v: float(np.std(v, ddof=1))).reset_index()
    cells["scn"] = cells["testbed"] + "/" + cells["scenario"]
    cells["cv"] = cells["sd"] / cells["mean"].where(cells["mean"] > 0)
    for floor_name, floor in (("f1", 1.0), ("f5", 5.0), ("f10", 10.0)):
        cells[f"n_mm_{floor_name}"] = [
            n_mm(m, s, floor if k == "ev_waiting_s" else 0.0)
            for m, s, k in zip(cells["mean"], cells["sd"], cells["kpi"])
        ]
    return cells


def paired_cells(pilot: pd.DataFrame, treatment: str = "GW_RTOS") -> pd.DataFrame:
    df = pilot[pilot["kpi"].isin(CORE4)]
    wide = df.pivot_table(index=["testbed", "scenario", "kpi", "seed"], columns="controller", values="value")
    rows = []
    for (tb, scn, kpi), sub in wide.groupby(level=[0, 1, 2]):
        for base in [c for c in wide.columns if c != treatment]:
            pair = sub[[base, treatment]].dropna()
            if len(pair) < len(PILOT_SEEDS):
                continue
            d = (pair[base] - pair[treatment]).to_numpy(dtype=float)
            sd_d = float(np.std(d, ddof=1))
            var_sum = float(np.var(pair[base], ddof=1) + np.var(pair[treatment], ddof=1))
            x_b = float(pair[base].mean())
            row = {"testbed": tb, "scenario": scn, "scn": f"{tb}/{scn}", "kpi": kpi, "baseline": base,
                   "mean_baseline": x_b, "mean_diff": float(d.mean()), "sd_diff": sd_d,
                   "var_ratio_paired_vs_indep": (sd_d ** 2) / var_sum if var_sum > 0 else math.nan}
            for floor_name, floor in (("f1", 1.0), ("f5", 5.0), ("f10", 10.0)):
                row[f"n_mm_{floor_name}"] = n_mm(row["mean_diff"], sd_d,
                                                 floor if kpi == "ev_waiting_s" else 0.0, ref=x_b)
            rows.append(row)
    return pd.DataFrame(rows)


def scenario_n(cells: pd.DataFrame, kpis: tuple[str, ...], col: str,
               controllers: tuple[str, ...] | None = None, ctrl_col: str = "controller") -> pd.Series:
    sub = cells[cells["kpi"].isin(kpis)]
    if controllers is not None:
        sub = sub[sub[ctrl_col].isin(controllers)]
    worst = sub.groupby("scn")[col].max()
    return worst.fillna(0).clip(lower=N_FLOOR).astype(int)


def _dist(s: pd.Series) -> dict[str, float]:
    s = s.dropna()
    return {"n_cells": int(s.size), "min": float(s.min()), "median": float(s.median()),
            "p90": float(s.quantile(0.9)), "max": float(s.max())}


# ------------------------------------------------------------------------------------------
# 3. M5 budget from observed pilot wall-clock and disk
# ------------------------------------------------------------------------------------------

def run_bytes(job: RunJob) -> int:
    sd = job.seed_dir(RUNS)
    return sum(f.stat().st_size for f in sd.glob(f"{job.run_key}.*") if f.is_file())


def pilot_cost_model(pilot_jobs: list[RunJob]) -> pd.DataFrame:
    rows = []
    for job in pilot_jobs:
        rec = read_record(job, RUNS) or {}
        rows.append({"scn": f"{job.testbed}/{job.scenario_tag}", "testbed": job.testbed,
                     "controller": job.controller, "seed": job.seed, "wall_s": float(rec.get("wall_s", math.nan)),
                     "status": rec.get("status"), "pruned_raw": bool(rec.get("pruned_raw")),
                     "bytes": run_bytes(job)})
    return pd.DataFrame(rows)


def m5_budget(n_by_scn: pd.Series, cost: pd.DataFrame, reuse_seeds: int = len(PILOT_SEEDS)) -> dict[str, float]:
    """Remaining runs / wall-clock / disk for seeds beyond the pilot (no seed-1001 raw retention).

    Wall-clock: observed 11-worker per-run wall_s (already includes contention) / 11 workers.
    Disk: per (scenario, controller) observed flag rate x unpruned bytes + rest x pruned bytes.
    """
    non_keep = cost[cost["seed"] != 1001]
    pruned_b = non_keep[non_keep["pruned_raw"]].groupby("testbed")["bytes"].mean()
    unpruned_b = non_keep[~non_keep["pruned_raw"]].groupby("testbed")["bytes"].mean()
    per_cell = cost.groupby(["scn", "testbed", "controller"]).agg(
        wall_s=("wall_s", "mean"), flag_rate=("status", lambda s: float((s == "flagged").mean()))).reset_index()
    runs = wall = disk = disk_prune_all = 0.0
    for _, c in per_cell.iterrows():
        extra = max(0, int(n_by_scn.get(c["scn"], N_FLOOR)) - reuse_seeds)
        runs += extra
        wall += extra * c["wall_s"]
        tb = c["testbed"]
        disk += extra * (c["flag_rate"] * unpruned_b[tb] + (1 - c["flag_rate"]) * pruned_b[tb])
        disk_prune_all += extra * pruned_b[tb]
    total = int(sum(8 * int(n_by_scn.get(s, N_FLOOR)) for s in per_cell["scn"].unique()))
    return {"total_runs": total, "remaining_runs": int(runs), "wall_h_11w": wall / WORKERS / 3600.0,
            "disk_gb": disk / 1e9, "disk_gb_if_flagged_also_pruned": disk_prune_all / 1e9}


# ------------------------------------------------------------------------------------------

def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    jobs_by_batch = batch_jobs()

    # ---- 1. audit
    runs, collisions = audit(jobs_by_batch)
    runs.to_csv(OUT / "integrity_runs.csv", index=False)
    pd.DataFrame(collisions).to_csv(OUT / "integrity_collisions.csv", index=False)
    flagged = runs[runs["status"] == "flagged"]
    grp = flagged.groupby(["batch", "controller", "config_tag", "testbed", "scenario"]).agg(
        runs=("seed", "count"), safety_violations=("safety_violations", "sum"),
        collisions=("collisions", "sum"), teleports=("teleports", "sum"),
        ev_teleports=("ev_teleports", "sum")).reset_index()
    grp.to_csv(OUT / "integrity_flags_grouped.csv", index=False)
    uniq = runs.drop_duplicates(["controller", "config_tag", "testbed", "scenario", "seed"])
    print("== 1. INTEGRITY AUDIT ==")
    by_batch = runs.groupby("batch").agg(
        runs=("seed", "count"), flagged=("status", lambda s: int((s == "flagged").sum())),
        errors=("status", lambda s: int((~s.isin(["ok", "flagged"])).sum())),
        safety_violations=("safety_violations", "sum"), collisions=("collisions", "sum"),
        teleports=("teleports", "sum"), ev_teleports=("ev_teleports", "sum"))
    print(by_batch.to_string())
    print(f"unique runs across batches: {len(uniq)} (flagged {int((uniq['status'] == 'flagged').sum())}, "
          f"safety_violations {int(uniq['safety_violations'].sum())}, collisions {int(uniq['collisions'].sum())}, "
          f"teleports {int(uniq['teleports'].sum())}, ev_teleports {int(uniq['ev_teleports'].sum())}, "
          f"missing logs {int(uniq['log_missing'].sum())})")
    reasons: Counter[str] = Counter()
    for s in uniq["teleport_reasons"]:
        for part in filter(None, str(s).split(";")):
            k, v = part.rsplit("=", 1)
            reasons[k] += int(v)
    print("teleport reasons (unique runs):", dict(reasons))
    kinds = Counter((e["victim_kind"], e["collider"].split("_")[0]) for e in collisions)
    lanes = Counter(e["lane"].rsplit("_", 2)[0] for e in collisions)
    print(f"collision events in logs: {len(collisions)} by (victim, collider): {dict(kinds)}; "
          f"top junctions: {lanes.most_common(4)}")
    for batch in jobs_by_batch:
        sub = runs[runs["batch"] == batch]
        t = sub.groupby("controller").agg(
            runs=("seed", "count"), flagged=("status", lambda s: int((s == "flagged").sum())),
            sv=("safety_violations", "sum"), coll=("collisions", "sum"), tele=("teleports", "sum"),
            ev_tele=("ev_teleports", "sum"),
            max_tele_run=("teleports", "max"))
        print(f"\n-- {batch} by controller --\n{t.to_string()}")
        if batch != "pilot":
            t2 = sub[sub["controller"] == "GW_RTOS"].groupby("config_tag").agg(
                runs=("seed", "count"), flagged=("status", lambda s: int((s == "flagged").sum())),
                tele=("teleports", "sum"), coll=("collisions", "sum"))
            print(f"-- {batch} GW_RTOS by config --\n{t2.to_string()}")
        t3 = sub.assign(scn=sub["testbed"] + "/" + sub["scenario"]).groupby("scn").agg(
            flagged=("status", lambda s: int((s == "flagged").sum())), tele=("teleports", "sum"))
        print(f"-- {batch} by scenario (flagged>0) --\n{t3[t3['flagged'] > 0].to_string()}")
    gw_pilot = runs[(runs["batch"] == "pilot")]
    pv = gw_pilot.assign(scn=gw_pilot["testbed"] + "/" + gw_pilot["scenario"]).pivot_table(
        index="scn", columns="controller", values="teleports", aggfunc="sum", fill_value=0)
    pv.to_csv(OUT / "pilot_teleports_scenario_by_controller.csv")
    print(f"\n-- pilot teleports: scenario x controller --\n{pv.to_string()}")

    pilot = pd.read_csv(PILOT_CSV)

    # ---- 1b. Pillar 3 activation
    activity = gate_activity(jobs_by_batch)
    print_pillar3(activity, gw_vs_a2_pairs(pilot, activity), runs)

    # ---- 2. FHWA
    cells = marginal_cells(pilot)
    cells.to_csv(OUT / "fhwa_marginal_cells.csv", index=False)
    print("\n== 2. FHWA N_mm per KPI (marginal, 288 cells each; ev_waiting floor 1/5/10 s) ==")
    dist_rows = []
    for kpi in CORE4:
        for col in (["n_mm_f1", "n_mm_f5", "n_mm_f10"] if kpi == "ev_waiting_s" else ["n_mm_f1"]):
            sub = cells[cells["kpi"] == kpi]
            d = _dist(sub[col])
            d.update({"kpi": kpi, "variant": {"n_mm_f1": "floor 1 s" if kpi == "ev_waiting_s" else "relative 5%",
                                               "n_mm_f5": "floor 5 s", "n_mm_f10": "floor 10 s"}[col],
                      "cv_median": float(sub["cv"].median()), "cv_max": float(sub["cv"].max()),
                      "mean_median": float(sub["mean"].median())})
            dist_rows.append(d)
    dist = pd.DataFrame(dist_rows)[["kpi", "variant", "n_cells", "min", "median", "p90", "max",
                                    "mean_median", "cv_median", "cv_max"]]
    dist.to_csv(OUT / "fhwa_nmm_distribution.csv", index=False)
    print(dist.to_string(index=False))

    pc = paired_cells(pilot)
    pc.to_csv(OUT / "fhwa_paired_cells.csv", index=False)
    print("\n-- paired (baseline - GW_RTOS): N_mm by KPI (all 7 baselines) & CRN variance ratio --")
    prow = []
    for kpi in CORE4:
        sub = pc[pc["kpi"] == kpi]
        d = _dist(sub["n_mm_f1"])
        d.update({"kpi": kpi, "var_ratio_median": float(sub["var_ratio_paired_vs_indep"].median())})
        prow.append(d)
        for base in ("B1_FT", "B3_FullEVP"):
            sb = sub[sub["baseline"] == base]
            d = _dist(sb["n_mm_f1"])
            d.update({"kpi": f"{kpi} [{base}]", "var_ratio_median": float(sb["var_ratio_paired_vs_indep"].median())})
            prow.append(d)
    pdist = pd.DataFrame(prow)[["kpi", "n_cells", "min", "median", "p90", "max", "var_ratio_median"]]
    pdist.to_csv(OUT / "fhwa_paired_nmm_distribution.csv", index=False)
    print(pdist.to_string(index=False))

    variants: dict[str, pd.Series] = {
        "current: core4, ewait floor 1 s": scenario_n(cells, CORE4, "n_mm_f1"),
        "(a) ev_duration + civ_wait": scenario_n(cells, ("ev_duration_s", "civ_wait_mean_s"), "n_mm_f1"),
        "(a') ev_duration + civ_wait + ped_wait": scenario_n(
            cells, ("ev_duration_s", "civ_wait_mean_s", "ped_wait_mean_s"), "n_mm_f1"),
        "(b) core4, ewait floor 5 s": scenario_n(cells, CORE4, "n_mm_f5"),
        "(b) core4, ewait floor 10 s": scenario_n(cells, CORE4, "n_mm_f10"),
        "(c) paired vs GW, core4, floor 1 s": scenario_n(pc, CORE4, "n_mm_f1", ctrl_col="baseline"),
        "(c) paired vs GW, core4, floor 5 s": scenario_n(pc, CORE4, "n_mm_f5", ctrl_col="baseline"),
        "(c) paired vs GW, core4, floor 10 s": scenario_n(pc, CORE4, "n_mm_f10", ctrl_col="baseline"),
        "(c) paired vs GW, ev_dur + civ_wait": scenario_n(pc, ("ev_duration_s", "civ_wait_mean_s"), "n_mm_f1",
                                                          ctrl_col="baseline"),
        "(c) paired B1/B3 only, core4, floor 1 s": scenario_n(pc, CORE4, "n_mm_f1", ("B1_FT", "B3_FullEVP"),
                                                              ctrl_col="baseline"),
        "(c) paired B1/B3 only, ev_dur + civ_wait": scenario_n(pc, ("ev_duration_s", "civ_wait_mean_s"),
                                                               "n_mm_f1", ("B1_FT", "B3_FullEVP"),
                                                               ctrl_col="baseline"),
    }
    per_scn = pd.DataFrame(variants)
    per_scn.to_csv(OUT / "fhwa_scenario_N_variants.csv")
    print("\n-- per-scenario N under each sizing variant --")
    print(per_scn.to_string())

    # ---- budget
    pilot_jobs = jobs_by_batch["pilot"]
    cost = pilot_cost_model(pilot_jobs)
    cost.to_csv(OUT / "pilot_cost_model.csv", index=False)
    print("\n-- observed pilot cost (11 workers) --")
    print(cost.groupby(["testbed", "pruned_raw"]).agg(runs=("seed", "count"), wall_s_mean=("wall_s", "mean"),
                                                     mb_mean=("bytes", lambda b: b.mean() / 1e6)).to_string())
    pilot_wall_h = cost["wall_s"].sum() / WORKERS / 3600
    print(f"pilot sum(wall_s)/11 = {pilot_wall_h:.2f} h (observed-batch proxy)")
    budgets = []
    fixed = pd.Series({s: M5_SEEDS_FIXED for s in per_scn.index})
    budgets.append({"variant": "fixed N = 30 (all scenarios)", "N_min": 30, "N_max": 30, **m5_budget(fixed, cost)})
    for name, s in variants.items():
        budgets.append({"variant": name, "N_min": int(s.min()), "N_max": int(s.max()), **m5_budget(s, cost)})
    bdf = pd.DataFrame(budgets)
    bdf.to_csv(OUT / "m5_budget_variants.csv", index=False)
    print("\n== M5 budget (remaining after reusing seeds 1001-1004) ==")
    print(bdf.to_string(index=False, float_format=lambda v: f"{v:,.1f}"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
