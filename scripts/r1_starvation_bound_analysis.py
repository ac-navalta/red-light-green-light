#!/usr/bin/env python3
"""R1 P4: measured terms of the revised Theorem 1 waiting bound from GW_RTOS kernel logs.

    W_k <= Delta_M / (beta * alpha_age) + Q + C_clr + (peer phases) + (interrupt interference)

Per junction, pooled over every run found (scenarios x seeds) of one testbed x V/C level:
  a. Delta_M at every greedy decision instant: max over movements k with q_k > 0 of
     max over i != k of (M_k - M_i), with M = C - R (base loss, before debt).
  b. Non-ISR greedy epochs: time between consecutive greedy decision instants when no
     EV_PREEMPT_ISR / PRE_FLUSH_IRQ step lies in between (min, mean, max).
  c. ISR episodes: maximal runs of EV_PREEMPT_ISR (or of PRE_FLUSH_IRQ) steps: durations, and
     the minimum time between the starts of consecutive ISRs (either kind) at the junction.
  d. Clearance per phase change: maximal runs of non-GREEN indication (observed Y* + AR*).
  e. Starvation episodes: a movement with q_k > 0 that is not served green at every step. The
     episode ends when it is served (end_reason=green), when q_k drops to 0 (queue_cleared) or
     at the horizon (censored). This is exactly the `max_phase_starvation_s` tracker of
     src/controllers/base.py, whose per-junction maximum is carried along as a cross-check.

Inputs per run (files under <runs-root>/<testbed>/<scenario>/seed<N>/):
  * `<run_key>.kernel_trace.csv.gz` (written with `--override kernel_trace=true`): all of a-e.
  * otherwise `<run_key>.kernel.csv` (e.g. the archived seed-1001 GW_RTOS__b2 runs): b, c and d
    only. GREEN is recovered from `elapsed_green` changing between ticks and the greedy decision
    instants by replaying the kernel's polling-quantum timer (validated against the trace).
    a and e need per-movement q, C, R, D, which kernel.csv does not record: left empty.

Warm-up: only the analysis window [600, 4200) s counts. Decisions, epochs, ISRs and clearances
are counted when they start at t >= 600 s; episode durations are clipped to start at 600 s
(as the kernel_summary starvation tracker does), and an episode counts only if it reaches 600 s.

Outputs (in --out-dir):
  starvation_bound_evidence.csv   one row per testbed x V/C x junction
  starvation_bound_summary.csv    one row per testbed x V/C (pooled percentiles)
  episodes.csv                    one row per starvation episode longer than --episode-min-s

Usage:
  python scripts/r1_starvation_bound_analysis.py \
      --runs-root results/r1/starvation_bound/runs --run-key GW_RTOS__b2_ktr1 \
      --out-dir results/r1/starvation_bound
  # archive check (seed 1001, kernel.csv only):
  python scripts/r1_starvation_bound_analysis.py --runs-root results/m4/runs \
      --run-key GW_RTOS__b2 --seeds 1001 --out-dir results/r1/starvation_bound/archive_seed1001
"""

from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import re
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

WARMUP_S: float = 600.0
ISR_MODES: tuple[str, ...] = ("EV_PREEMPT_ISR", "PRE_FLUSH_IRQ")
POLLING_QUANTUM_S: float = 18.0  # KernelConfig.polling_quantum_s (not overridden in any batch)
_EPS: float = 1e-9


@dataclass
class TlsSteps:
    """Per-junction time series of one run (rows in time order)."""

    t: list[float] = field(default_factory=list)
    mode: list[str] = field(default_factory=list)
    green: list[bool] = field(default_factory=list)
    phase: list[int] = field(default_factory=list)
    greedy: list[bool] = field(default_factory=list)
    req_clr: list[float] = field(default_factory=list)
    # trace only (per movement, in route_ids order)
    route_ids: list[int] = field(default_factory=list)
    served: list[list[bool]] = field(default_factory=list)
    q: list[list[int]] = field(default_factory=list)
    m: list[list[float]] = field(default_factory=list)
    d: list[list[float]] = field(default_factory=list)


def _split_ints(s: str) -> list[int]:
    return [int(x) if x != "" else 0 for x in s.split(";")] if s else []


def _split_floats(s: str) -> list[float]:
    return [float(x) if x != "" else math.nan for x in s.split(";")] if s else []


def read_trace(path: Path) -> dict[str, TlsSteps]:
    out: dict[str, TlsSteps] = defaultdict(TlsSteps)
    with gzip.open(path, "rt", newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            s = out[row["tls_id"]]
            s.t.append(float(row["sim_time"]))
            s.mode.append(row["mode"])
            s.green.append(row["indication"] == "GREEN")
            s.phase.append(int(row["phase_id"]))
            s.greedy.append(row["greedy_decision"] == "1")
            s.req_clr.append(float(row["req_yellow_s"]) + float(row["req_allred_s"]))
            if not s.route_ids:
                s.route_ids = _split_ints(row["route_ids"])
            s.served.append([x == "1" for x in row["served"].split(";")])
            s.q.append(_split_ints(row["q"]))
            c = _split_floats(row["C"])
            r = _split_floats(row["R"])
            s.m.append([ci - ri for ci, ri in zip(c, r)])
            s.d.append(_split_floats(row["D"]))
    return dict(out)


def read_kernel_csv(path: Path, dt: float) -> dict[str, TlsSteps]:
    """Rebuild GREEN and greedy-decision flags from the archived per-step kernel CSV."""
    raw: dict[str, list[tuple[float, str, int, float]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            raw[row["tls_id"]].append(
                (float(row["sim_time"]), row["mode"], int(row["phase_id"]), float(row["elapsed_green"]))
            )
    out: dict[str, TlsSteps] = {}
    for tls, rows in raw.items():
        s = TlsSteps()
        prev_eg: float | None = None
        prev_green = True  # the guard starts in GREEN on the initial phase
        epoch = 0.0
        was_ev_isr = False
        for t, mode, phase, eg in rows:
            # GREEN tick <=> elapsed_green advanced (held green) or restarted at dt (commit).
            green = prev_eg is None or abs(eg - prev_eg) > 1e-6
            # Replay GreenWaveKernel's polling timer (scheduler.py): ISR ticks zero it, EV-ISR exit
            # forces an immediate re-evaluation, and a greedy decision needs a GREEN guard state
            # at the start of the tick (= previous tick's indication was GREEN).
            decision = False
            if mode == "EV_PREEMPT_ISR":
                was_ev_isr = True
                epoch = 0.0
            elif mode == "PRE_FLUSH_IRQ":
                was_ev_isr = False
                epoch = 0.0
            else:
                if was_ev_isr:
                    was_ev_isr = False
                    epoch = POLLING_QUANTUM_S
                if prev_green and epoch >= POLLING_QUANTUM_S - _EPS:
                    decision = True
                    epoch = 0.0
                if green:
                    switched = abs(eg - dt) < 1e-6 and prev_eg is not None and abs(prev_eg - dt) > 1e-6
                    epoch = dt if switched else epoch + dt
            s.t.append(t)
            s.mode.append(mode)
            s.green.append(green)
            s.phase.append(phase)
            s.greedy.append(decision)
            s.req_clr.append(math.nan)
            prev_eg = eg
            prev_green = green
        out[tls] = s
    return out


def _runs(steps: list[bool]) -> list[tuple[int, int]]:
    """Maximal [start, end) index runs where steps[i] is True."""
    runs: list[tuple[int, int]] = []
    start: int | None = None
    for i, v in enumerate(steps):
        if v and start is None:
            start = i
        elif not v and start is not None:
            runs.append((start, i))
            start = None
    if start is not None:
        runs.append((start, len(steps)))
    return runs


def analyse_tls(s: TlsSteps, dt: float, beta: float, episode_min_s: float) -> dict[str, Any]:
    n = len(s.t)
    t_end_of = lambda j: s.t[j] if j < n else s.t[-1] + dt  # noqa: E731
    res: dict[str, Any] = {}

    # c. ISR episodes (maximal runs of one ISR mode)
    isr_eps: list[tuple[float, float, str]] = []
    for mode in ISR_MODES:
        for a, b in _runs([m == mode for m in s.mode]):
            isr_eps.append((s.t[a], t_end_of(b), mode))
    isr_eps.sort()
    isr_win = [e for e in isr_eps if e[0] >= WARMUP_S - _EPS]
    res["ev_isr_durations"] = [e[1] - e[0] for e in isr_win if e[2] == "EV_PREEMPT_ISR"]
    res["preflush_durations"] = [e[1] - e[0] for e in isr_win if e[2] == "PRE_FLUSH_IRQ"]
    starts = [e[0] for e in isr_win]
    res["isr_start_gaps"] = [b - a for a, b in zip(starts, starts[1:])]
    ev_starts = [e[0] for e in isr_win if e[2] == "EV_PREEMPT_ISR"]
    res["ev_isr_start_gaps"] = [b - a for a, b in zip(ev_starts, ev_starts[1:])]

    # b. Non-ISR greedy epochs
    dec_idx = [i for i, g in enumerate(s.greedy) if g]
    isr_prefix = np.concatenate([[0], np.cumsum([m in ISR_MODES for m in s.mode])])
    epochs: list[float] = []
    for i0, i1 in zip(dec_idx, dec_idx[1:]):
        if s.t[i0] >= WARMUP_S - _EPS and isr_prefix[i1] - isr_prefix[i0] == 0:
            epochs.append(s.t[i1] - s.t[i0])
    res["epochs"] = epochs
    res["n_decisions"] = sum(1 for i in dec_idx if s.t[i] >= WARMUP_S - _EPS)

    # d. Clearance per phase change (maximal non-GREEN runs); required Y+AR at their start
    clr: list[float] = []
    req: list[float] = []
    for a, b in _runs([not g for g in s.green]):
        if s.t[a] >= WARMUP_S - _EPS and b < n:  # complete clearances only
            clr.append(t_end_of(b) - s.t[a])
            req.append(s.req_clr[a])
    res["clearances"] = clr
    res["req_clearances"] = [x for x in req if not math.isnan(x)]

    # a. Delta_M at greedy decision instants (trace only)
    dms: list[float] = []
    if s.m:
        for i in dec_idx:
            if s.t[i] < WARMUP_S - _EPS:
                continue
            m = s.m[i]
            q = s.q[i]
            valid = [j for j in range(len(m)) if not math.isnan(m[j])]
            if len(valid) < 2:
                continue
            order = sorted(valid, key=lambda j: m[j])
            lo1, lo2 = order[0], order[1]
            best: float | None = None
            for k in valid:
                if q[k] <= 0:
                    continue
                other = m[lo2] if k == lo1 else m[lo1]
                v = m[k] - other
                best = v if best is None or v > best else best
            if best is not None:
                dms.append(best)
    res["delta_m"] = dms

    # e. Starvation episodes (trace only)
    episodes: list[dict[str, Any]] = []
    starv_max = 0.0
    if s.q:
        n_mv = len(s.route_ids)
        open_at: list[int | None] = [None] * n_mv

        def close(j: int, i_start: int, i_end: int, reason: str) -> None:
            nonlocal starv_max
            t0 = s.t[i_start]
            t1 = t_end_of(i_end)
            if t1 <= WARMUP_S + _EPS:
                return
            dur = t1 - max(t0, WARMUP_S)
            starv_max = max(starv_max, dur)
            if dur <= episode_min_s:
                return
            phases = {s.phase[i] for i in range(i_start, i_end) if s.green[i]}
            n_isr = sum(1 for a, b, _ in isr_eps if a < t1 - _EPS and b > t0 + _EPS)
            ep: dict[str, Any] = {
                "route_id": s.route_ids[j],
                "t_start_s": t0,
                "t_end_s": t1,
                "duration_s": dur,
                "duration_incl_warmup_s": t1 - t0,
                "starts_in_warmup": int(t0 < WARMUP_S - _EPS),
                "end_reason": reason,
                "n_isr_overlapping": n_isr,
                "n_ev_isr_overlapping": sum(
                    1 for a, b, md in isr_eps if md == "EV_PREEMPT_ISR" and a < t1 - _EPS and b > t0 + _EPS
                ),
                "n_distinct_other_phases_served": len(phases),
                "other_phases_served": " ".join(str(p) for p in sorted(phases)),
                "max_q": max(s.q[i][j] for i in range(i_start, i_end)),
                "beta_D_at_green": "",
                "D_at_green": "",
                "mode_at_green": "",
                "phase_at_green": "",
            }
            if reason == "green":
                d_g = s.d[i_end][j]
                ep["D_at_green"] = round(d_g, 4)
                ep["beta_D_at_green"] = round(beta * d_g, 4)
                ep["mode_at_green"] = s.mode[i_end]
                ep["phase_at_green"] = s.phase[i_end]
            episodes.append(ep)

        for i in range(n):
            srv = s.served[i]
            q = s.q[i]
            for j in range(n_mv):
                if srv[j]:
                    if open_at[j] is not None:
                        close(j, open_at[j], i, "green")
                        open_at[j] = None
                elif q[j] > 0:
                    if open_at[j] is None:
                        open_at[j] = i
                elif open_at[j] is not None:
                    close(j, open_at[j], i, "queue_cleared")
                    open_at[j] = None
        for j in range(n_mv):
            if open_at[j] is not None:
                close(j, open_at[j], n, "censored")
    res["episodes"] = episodes
    res["starv_max"] = starv_max if s.q else None
    return res


_SCN_RE = re.compile(r"^vc_(\d{3})_")


def find_runs(roots: list[Path], run_key: str, seeds: set[int] | None) -> list[tuple[Path, str]]:
    found: list[tuple[Path, str]] = []
    for root in roots:
        for summ in sorted(root.glob(f"*/*/seed*/{run_key}.kernel_summary.json")):
            seed = int(summ.parent.name[4:])
            if seeds is not None and seed not in seeds:
                continue
            trace = summ.with_name(f"{run_key}.kernel_trace.csv.gz")
            kcsv = summ.with_name(f"{run_key}.kernel.csv")
            if trace.exists():
                found.append((trace, "trace"))
            elif kcsv.exists():
                found.append((kcsv, "kernel_csv"))
    return found


def analyse_run(args: tuple[Path, str, str, float]) -> dict[str, Any]:
    path, source, run_key, episode_min_s = args
    seed_dir = path.parent
    summary = json.loads((seed_dir / f"{run_key}.kernel_summary.json").read_text(encoding="utf-8"))
    dt = float(summary.get("step_length_s", 1.0))
    beta = float(summary["beta"])
    steps = read_trace(path) if source == "trace" else read_kernel_csv(path, dt)
    scenario = seed_dir.parent.name
    m = _SCN_RE.match(scenario)
    meta = {
        "testbed": seed_dir.parent.parent.name,
        "vc": f"{int(m.group(1)) / 100:.2f}" if m else "",
        "scenario": scenario,
        "seed": int(seed_dir.name[4:]),
        "source": source,
        "beta": beta,
    }
    per_tls = {
        tls: analyse_tls(s, dt, beta, episode_min_s) for tls, s in steps.items()
    }
    starv_summary = {k: float(v) for k, v in summary.get("per_tls_starvation_s", {}).items()}
    return {"meta": meta, "per_tls": per_tls, "starv_summary": starv_summary}


def _stat(xs: list[float], fn: str) -> Any:
    if not xs:
        return ""
    a = np.asarray(xs, dtype=float)
    if fn == "min":
        return round(float(a.min()), 4)
    if fn == "max":
        return round(float(a.max()), 4)
    if fn == "mean":
        return round(float(a.mean()), 4)
    if fn == "p99":
        return round(float(np.percentile(a, 99)), 4)
    raise ValueError(fn)


EVIDENCE_COLUMNS: tuple[str, ...] = (
    "testbed", "vc", "tls_id", "n_runs", "n_trace_runs", "seeds", "beta", "polling_quantum_s",
    "n_decisions", "n_delta_m", "delta_m_max", "delta_m_p99",
    "epoch_n", "epoch_min_s", "epoch_mean_s", "epoch_max_s",
    "ev_isr_n", "ev_isr_max_s", "preflush_n", "preflush_max_s",
    "isr_min_start_gap_s", "ev_isr_min_start_gap_s",
    "clr_n", "clr_max_s", "clr_req_max_s",
    "starv_max_s", "starv_max_kernel_summary_s", "n_episodes_gt_min",
)


def aggregate(results: list[dict[str, Any]]) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    keys = ("delta_m", "epochs", "ev_isr_durations", "preflush_durations", "isr_start_gaps",
            "ev_isr_start_gaps", "clearances", "req_clearances")
    by_tls: dict[tuple[str, str, str], dict[str, Any]] = {}
    by_cell: dict[tuple[str, str], dict[str, Any]] = {}
    episodes: list[dict[str, Any]] = []
    for res in results:
        meta = res["meta"]
        for tls, r in res["per_tls"].items():
            for key, store in (((meta["testbed"], meta["vc"], tls), by_tls), ((meta["testbed"], meta["vc"]), by_cell)):
                acc = store.setdefault(key, {k: [] for k in keys} | {
                    "runs": set(), "trace_runs": set(), "seeds": set(), "betas": set(),
                    "n_decisions": 0, "starv": [], "starv_summ": [], "n_eps": 0,
                })
                for k in keys:
                    acc[k].extend(r[k])
                run_id = (meta["scenario"], meta["seed"])
                acc["runs"].add(run_id)
                if meta["source"] == "trace":
                    acc["trace_runs"].add(run_id)
                acc["seeds"].add(meta["seed"])
                acc["betas"].add(meta["beta"])
                acc["n_decisions"] += r["n_decisions"]
                if r["starv_max"] is not None:
                    acc["starv"].append(r["starv_max"])
                if tls in res["starv_summary"]:
                    acc["starv_summ"].append(res["starv_summary"][tls])
                acc["n_eps"] += len(r["episodes"])
            for ep in r["episodes"]:
                episodes.append({
                    "testbed": meta["testbed"], "vc": meta["vc"], "scenario": meta["scenario"],
                    "seed": meta["seed"], "tls_id": tls, **ep,
                })

    def row(key: tuple[str, ...], acc: dict[str, Any]) -> dict[str, Any]:
        seeds = sorted(acc["seeds"])
        out: dict[str, Any] = {
            "testbed": key[0], "vc": key[1], "tls_id": key[2] if len(key) > 2 else "ALL",
            "n_runs": len(acc["runs"]), "n_trace_runs": len(acc["trace_runs"]),
            "seeds": f"{seeds[0]}-{seeds[-1]}" if len(seeds) > 1 else str(seeds[0]),
            "beta": " ".join(f"{b:g}" for b in sorted(acc["betas"])),
            "polling_quantum_s": POLLING_QUANTUM_S,
            "n_decisions": acc["n_decisions"], "n_delta_m": len(acc["delta_m"]),
            "delta_m_max": _stat(acc["delta_m"], "max"), "delta_m_p99": _stat(acc["delta_m"], "p99"),
            "epoch_n": len(acc["epochs"]), "epoch_min_s": _stat(acc["epochs"], "min"),
            "epoch_mean_s": _stat(acc["epochs"], "mean"), "epoch_max_s": _stat(acc["epochs"], "max"),
            "ev_isr_n": len(acc["ev_isr_durations"]), "ev_isr_max_s": _stat(acc["ev_isr_durations"], "max"),
            "preflush_n": len(acc["preflush_durations"]), "preflush_max_s": _stat(acc["preflush_durations"], "max"),
            "isr_min_start_gap_s": _stat(acc["isr_start_gaps"], "min"),
            "ev_isr_min_start_gap_s": _stat(acc["ev_isr_start_gaps"], "min"),
            "clr_n": len(acc["clearances"]), "clr_max_s": _stat(acc["clearances"], "max"),
            "clr_req_max_s": _stat(acc["req_clearances"], "max"),
            "starv_max_s": _stat(acc["starv"], "max") if acc["trace_runs"] else "",
            "starv_max_kernel_summary_s": _stat(acc["starv_summ"], "max"),
            "n_episodes_gt_min": acc["n_eps"] if acc["trace_runs"] else "",
        }
        return out

    evidence = [row(k, by_tls[k]) for k in sorted(by_tls)]
    summary = [row(k, by_cell[k]) for k in sorted(by_cell)]
    episodes.sort(key=lambda e: (-e["duration_s"], e["testbed"], e["scenario"], e["seed"]))
    return evidence, summary, episodes


EPISODE_COLUMNS: tuple[str, ...] = (
    "testbed", "vc", "scenario", "seed", "tls_id", "route_id", "t_start_s", "t_end_s", "duration_s",
    "duration_incl_warmup_s", "starts_in_warmup", "end_reason", "n_isr_overlapping",
    "n_ev_isr_overlapping", "n_distinct_other_phases_served", "other_phases_served", "max_q",
    "D_at_green", "beta_D_at_green", "mode_at_green", "phase_at_green",
)


def write_csv(path: Path, cols: tuple[str, ...], rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(cols), extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def parse_seeds(items: list[str] | None) -> set[int] | None:
    if not items:
        return None
    out: set[int] = set()
    for it in items:
        if "-" in it:
            a, b = it.split("-", 1)
            out.update(range(int(a), int(b) + 1))
        else:
            out.add(int(it))
    return out


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, action="append", required=True,
                   help="Runs root (repeatable): <root>/<testbed>/<scenario>/seed<N>/")
    p.add_argument("--run-key", default="GW_RTOS__b2_ktr1")
    p.add_argument("--seeds", nargs="+", default=None, metavar="SEED[-SEED]")
    p.add_argument("--out-dir", type=Path, required=True)
    p.add_argument("--episode-min-s", type=float, default=150.0)
    p.add_argument("--workers", type=int, default=4)
    args = p.parse_args(argv)

    runs = find_runs(args.runs_root, args.run_key, parse_seeds(args.seeds))
    if not runs:
        print(f"ERROR: no {args.run_key} runs with a kernel trace or kernel.csv under {args.runs_root}",
              file=sys.stderr)
        return 2
    n_trace = sum(1 for _, s in runs if s == "trace")
    print(f"[bound] {len(runs)} runs ({n_trace} with kernel trace, {len(runs) - n_trace} kernel.csv only)")
    jobs = [(path, src, args.run_key, args.episode_min_s) for path, src in runs]
    if args.workers > 1:
        with ProcessPoolExecutor(max_workers=args.workers) as ex:
            results = list(ex.map(analyse_run, jobs, chunksize=4))
    else:
        results = [analyse_run(j) for j in jobs]

    evidence, summary, episodes = aggregate(results)
    write_csv(args.out_dir / "starvation_bound_evidence.csv", EVIDENCE_COLUMNS, evidence)
    write_csv(args.out_dir / "starvation_bound_summary.csv", EVIDENCE_COLUMNS, summary)
    write_csv(args.out_dir / "episodes.csv", EPISODE_COLUMNS, episodes)
    print(f"[bound] {len(evidence)} junction rows, {len(summary)} testbed x V/C rows, "
          f"{len(episodes)} episodes > {args.episode_min_s:g} s -> {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
