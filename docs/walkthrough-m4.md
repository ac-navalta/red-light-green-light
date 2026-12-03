# GreenWave-RTOS — Milestone 4 Verification Walkthrough

## Milestone 4 — Pilot Calibration, FHWA Replication Sizing & Sensitivity Sweeps

**Provenance.** Post-fix numbers come from files that the scripts below regenerate from the raw run outputs in `results/m4/runs/`.

Some evidence was produced before the fix, on outputs that were archived and later deleted, so it cannot be regenerated. It is marked "pre-fix" or "replay", and its source is printed session output:
- the root-cause trace (Section 3.1);
- the B1–B4/A2 bit-for-bit spot-check (Section 3.2);
- the pre-fix B5 integrity counts (Section 3.4);
- the two collision replays and the 37% "jammed" share (Section 4.2);
- the pre-fix Stage 2 values (Section 5.2).

The pre-fix β table is in git history (`beta_selection.json` at `a74e475`).

### 1. Summary of Work Completed

- **Pre-M4 kernel refinements R1 + R2**: the IRQ stop-line latch and the preemptive commit-point retarget. They are documented in the addendum to [walkthrough-m3.md](walkthrough-m3.md).
- **Crash-safe batch engine** ([src/batch/](../src/batch/)):
  - Spawn-pool libsumo workers with paired-CRN shared routes, atomic per-run records, resume, and dry-run budgeting.
  - `--prune-raw-after-metrics` keeps full raw logs for seed 1001 only. Flagged runs are pruned too (`be29776`), but their `errors.log`, `stat.xml` and JSON records are always kept.
- **4-seed pilot + FHWA sizing** ([scripts/run_pilot.py](../scripts/run_pilot.py), [src/analysis/replication.py](../src/analysis/replication.py)): 36 scenarios × 8 controllers × seeds 1001–1004 = 1,152 runs.
- **GW_RTOS sensitivity sweeps** ([scripts/run_sensitivity.py](../scripts/run_sensitivity.py), [src/analysis/sensitivity.py](../src/analysis/sensitivity.py)):
  - Stage 1 sweeps β with the pre-registered β\* rule (480 runs).
  - Stage 2 sweeps τ_V2X, CV penetration and step length at β\* (1,600 runs).
- **Pillar 3 sensing fix** (`1d60ebe`), found by the pre-lock diagnostics (Section 3): the downstream spillback gate and the B5_SDTLP density pre-trigger now read the spatial jam ratio.
- **Diagnostics**:
  - [scripts/m4_diagnostics.py](../scripts/m4_diagnostics.py): integrity audit, Pillar 3 activation, FHWA sizing variants, M5 budget.
  - [scripts/m4_b5_pretrigger_audit.py](../scripts/m4_b5_pretrigger_audit.py): passive replay that counts B5 pre-trigger firings.
- **Fixed N = 30 lock** in `results/m4/pilot/locked_N.json`, written by `run_pilot.py --lock-fixed-n 30` (Section 6).
- **M5 runner** [scripts/run_factorial.py](../scripts/run_factorial.py): execution only, not launched (Section 7).

### 2. Commands Executed and Results

```powershell
$env:USE_LIBSUMO = "1"
# Batches (user, standalone PowerShell, after 1d60ebe): all finished with 0 failed runs
.\.venv\Scripts\python.exe scripts\run_sensitivity.py --factors beta --relock --workers 11 --prune-raw-after-metrics
.\.venv\Scripts\python.exe scripts\run_sensitivity.py --factors tau penetration step --workers 11 --prune-raw-after-metrics
.\.venv\Scripts\python.exe scripts\run_pilot.py --workers 11 --prune-raw-after-metrics
# Finalization
.\.venv\Scripts\python.exe scripts\m4_b5_pretrigger_audit.py --workers 11
.\.venv\Scripts\python.exe scripts\m4_diagnostics.py
.\.venv\Scripts\python.exe scripts\run_pilot.py --aggregate-only --lock-fixed-n 30
.\.venv\Scripts\python.exe scripts\run_factorial.py --dry-run --workers 11 --prune-raw-after-metrics
.\.venv\Scripts\pytest.exe
```

- `run_sensitivity.py --relock` printed `LOCKED beta* = 2` (committed in `e892ea1`).
- `m4_diagnostics.py`, `run_pilot.py --aggregate-only` and `run_factorial.py --dry-run` all exited 0.
- Full test suite: see Section 8.

Outputs are in `results/m4/diagnostics/` (CSV), `results/m4/pilot/` and `results/m4/sensitivity/`.

---

### 3. Pillar 3 / B5_SDTLP Fix: Spatial Jam Ratio

#### 3.1 Root cause

In the first pilot, `A2_NoSpillback` gave the same KPIs as `GW_RTOS` in all 144 scenario-seed pairs. The kernels logged 0 cascades and 0 `PRE_FLUSH_IRQ` ticks.

The gate compared SUMO's raw E2 `lastStepOccupancy` against θ_spill = 0.75 and θ_lock = 0.90. Raw occupancy measures how much of the detector is covered by vehicle bodies. A fully standing queue therefore saturates below both thresholds:

| Queue | Formula | Saturation |
|---|---|---:|
| Passenger cars | L / (L + minGap) = 5.0 / 7.5 | 0.667 |
| EVs | 6.5 / 9.0 | 0.722 |

A tick trace confirmed this: 0 route-ticks reached 0.75, and the highest band seen during EV interrupts was 0.40–0.49. B5_SDTLP's Bagheri et al. (2024) ">70% density" pre-trigger had the same defect, because 0.70 is also above 0.667.

#### 3.2 Fix (`1d60ebe`; thresholds unchanged)

- **Signal**: ρ_{j+1} = max over downstream E2 detectors of min(1, `jamLengthMeters` / detector length). It reaches 1.0 on a fully stored link and matches the RQ3 definition of spillback.
- **Links without an E2 detector** (Testbed B micro-links): ρ is the sum of (length + minGap) over halted vehicles (below 5 km/h) divided by lane length, taking the maximum over the receiving lanes.
- **Fairness**: B5_SDTLP's pre-trigger reads the same ρ through `B5SDTLPController.downstream_density`.
- **Raw occupancy**: still recorded as `downstream_occupancy` for reference. No controller decision reads it.
- **Documentation**: [formal_spec.md](formal_spec.md), section "Pillar 3 signal: spatial jam ratio".
- **Tests**: [tests/test_pillar3_spatial.py](../tests/test_pillar3_spatial.py) has 5 tests that build real standing queues in SUMO.
  - On a fully stored Testbed A link, raw occupancy stays ≤ 0.70 while ρ ≥ 0.90. The gate cascades and locks, and A2 emits no cascade.
  - The lane fallback fills on a Testbed B link without E2.
  - The B5 density exceeds 0.70 on the same kind of queue.
- **Unaffected controllers reproduce bit-for-bit**: B1–B4 and A2 were re-run on two pilot cells after the fix and compared field by field with the stored runs. All 10 were identical.
  - Testbed B `vc_105_burst_3ev` seed 1002, where the gate fires.
  - Testbed A `vc_105_conflict_multiev` seed 1004.
- **Superseded outputs**: 2,160 runs (GW_RTOS, A1_NoDebt, B5_SDTLP) and their aggregates were archived and re-run. The archive was later deleted locally.

#### 3.3 Post-fix activation (from `results/m4/diagnostics/pillar3_*.csv`)

**PRE_FLUSH_IRQ ticks per kernel-scheduled run:**

| Batch | Controller | Testbed | Runs | Runs with PRE_FLUSH | PRE_FLUSH ticks |
|---|---|---|---:|---:|---:|
| Pilot | GW_RTOS | A | 72 | 0 | 0 |
| Pilot | GW_RTOS | B | 72 | 2 | 30 |
| Pilot | A1_NoDebt | A / B | 72 / 72 | 0 / 1 | 0 / 14 |
| Pilot | A2_NoSpillback | A / B | 72 / 72 | 0 / 0 | 0 / 0 |
| Stage 1 (β) | GW_RTOS | A / B | 200 / 200 | 1 / 18 | 1 / 166 |
| Stage 2 (τ, p, dt) | GW_RTOS | A / B | 720 / 720 | 26 / 128 | 205 / 2,617 |

**GW_RTOS vs A2_NoSpillback, pilot, paired seeds, core-4 KPIs:**
- Testbed A: 0 of 72 pairs diverge.
- Testbed B: 2 of 72 pairs diverge, and they are exactly the 2 runs where GW_RTOS entered PRE_FLUSH_IRQ. Both are `vc_105_burst_3ev_ped_los_e`.

| Seed | PRE_FLUSH ticks | Δ EV travel time | Δ EV wait | Δ civilian wait | Δ ped wait |
|---|---:|---:|---:|---:|---:|
| 1002 | 12 | +8.67 s | +4.33 s | +1.52 s | −0.09 s |
| 1004 | 18 | −18.00 s | −11.00 s | +1.25 s | −0.11 s |

Δ = A2 − GW_RTOS, so a positive value means GW_RTOS is lower.

So the gate is **active and causal**: it changes the outcome only when it fires. It fires rarely in the pilot matrix, and its effect has no consistent sign.

**Where it fires in Stage 2** (`pillar3_pre_flush_by_sensitivity_config.csv`): firing grows sharply as CV penetration falls, because the less-observed queues spill back more often.
- `v2x_only`, p = 25%: 39 of 40 Testbed B runs, 1,489 ticks.
- `fusion`, p = 25%: 25 of 40 Testbed B runs, 355 ticks.
- The β\* reference: 3 of 40 Testbed B runs, 39 ticks.

**Honest finding: Testbed A subsumption.** On Testbed A's regular 300 m spacing, an EV whose receiving link is stored (ρ ≥ 0.75) is already inside DD\* of junction j+1. The cascade therefore arrives while j+1 is in `EV_PREEMPT_ISR`, which has priority over `PRE_FLUSH_IRQ`. As agreed, the thresholds were not tuned to make the gate fire. Expect the `GW_RTOS` vs `A2_NoSpillback` ablation in M5 (RQ5) to show **small effects concentrated on Testbed B** at V/C 1.05.

#### 3.4 B5_SDTLP pre-trigger (passive replay of all 144 pilot B5 runs: `b5_pretrigger_audit.csv`)

B5_SDTLP logs no separate mode for its pre-trigger. `m4_b5_pretrigger_audit.py` therefore replays every pilot B5 run with an observer wrapped around `downstream_density`. The observer returns the same value, so it cannot change behaviour. It counts ticks where ρ > 0.70 (the pre-trigger fires) and ticks where raw occupancy > 0.70 (what the pre-fix signal would have done).

| Testbed | V/C | Runs | Runs firing | Firing ticks (ρ > 0.70) | Raw occupancy > 0.70 | Max ρ | Max raw occupancy |
|---|---|---:|---:|---:|---:|---:|---:|
| A | 0.40 | 24 | 0 | 0 | 0 | 0.29 | 0.200 |
| A | 0.82 | 24 | 0 | 0 | 0 | 0.60 | 0.466 |
| A | 1.05 | 24 | 9 | 2,453 | 0 | 1.00 | 0.666 |
| B | 0.40 | 24 | 0 | 0 | 0 | 0.62 | 0.450 |
| B | 0.82 | 24 | 7 | 482 | 0 | 1.00 | 0.666 |
| B | 1.05 | 24 | 16 | 657 | 0 | 1.00 | 0.650 |
| **Total** | | **144** | **32** | **3,592** | **0** | | |

- **The pre-trigger is now active.** It fires in 32 of 144 pilot runs, only at V/C ≥ 0.82. Unlike GW_RTOS's gate it also fires on Testbed A, because B5 adds downstream preemption candidates instead of competing with an ISR that already holds priority.
- **The old signal could never fire.** Raw occupancy peaked at 0.666, which is the 0.667 body-coverage ceiling predicted in Section 3.1. The pre-fix B5 baseline was therefore running without its defining pre-trigger.
- **The replay is passive.** All 144 replays reproduced the stored `metrics.json` exactly: ≥ 100 fields compared per run, 0 differences.
- **B5's pilot integrity counts moved with the fix.** The pre-fix values are quoted from the same session output as Section 5.2:

  | | Flagged | Collisions | Teleports |
  |---|---:|---:|---:|
  | Pre-fix | 75 | 97 | 882 |
  | Post-fix | 72 | 116 | 1,002 |

---

### 4. Integrity Audit (reported transparently; SafetyGuard and geometry unchanged)

#### 4.1 Totals (`integrity_runs.csv`; post-fix)

| Batch | Runs | Flagged | Safety violations | Collisions | Teleports | EV teleports |
|---|---:|---:|---:|---:|---:|---:|
| Pilot | 1,152 | 387 | **0** | 383 | 4,172 | 5 |
| Stage 1 (β) | 480 | 86 | **0** | 33 | 281 | 0 |
| Stage 2 (τ, p, dt) | 1,600 | 361 | **0** | 9,882 | 5,181 | 9 |
| Distinct runs | 3,008 | 797 | **0** | 10,294 | 9,476 | 14 |

- No run errored.
- **Safety violations are 0 in every run.** SafetyGuard served G_min, pedestrian clearance, ITE yellow and kinematic all-red every time.
- Every collision event is a vehicle hitting a pedestrian. 48 of the 10,249 logged events were caused by EVs.
- Teleport reasons:

  | Reason | Count |
  |---|---:|
  | Waited too long (yield) | 7,139 |
  | Waited too long (jam) | 2,033 |
  | Waited too long (wrong lane) | 304 |

**Pilot by controller:**

| Controller | Flagged | Collisions | Teleports | EV teleports |
|---|---:|---:|---:|---:|
| B1_FT | 23 | 0 | 101 | 0 |
| B2_ActEVP | 29 | 76 | 104 | 0 |
| B3_FullEVP | 112 | 160 | 1,938 | 4 |
| B4_Greedy18s | 67 | 5 | 464 | 0 |
| B5_SDTLP | 72 | 116 | 1,002 | 1 |
| GW_RTOS | 8 | 12 | 15 | **0** |
| A1_NoDebt | 68 | 2 | 533 | 0 |
| A2_NoSpillback | 8 | 12 | 15 | 0 |

**Explicit check: GW_RTOS on Testbed A in the pilot is collision-free.**

| Runs | Collisions | Safety violations | Teleports | EV teleports |
|---:|---:|---:|---:|---:|
| 72 | **0** | 0 | 15 | 0 |

GW_RTOS's 12 pilot collisions all occur on Testbed B, in two runs: `vc_040_single_ev_ped_los_e` seed 1004 and `vc_105_single_ev_ped_los_e` seed 1002, with 6 each. A2_NoSpillback has exactly the same collisions.

**EV teleports in Stage 2** happen only at p = 25% CV penetration: 8 in `v2x_only` and 1 in `fusion`, all on Testbed B. The β\* reference configuration has 0 EV teleports.

**Collision concentration:** 9,865 of the 10,249 events happen at the Testbed B junction `cluster_311740566_311740594`. Almost all come from Stage 2 at 25–50% penetration:

| Configuration | Collisions |
|---|---:|
| `fusion` p = 25% | 3,489 |
| `v2x_only` p = 25% | 3,575 |
| `v2x_only` p = 50% | 2,116 |

#### 4.2 Collision mechanisms (deterministic replays of flagged runs)

Both replays reproduced the exact collider, victim and lane. Neither involves a red-light violation by a vehicle or a shortened SafetyGuard interval.

1. **Replay 1: B3_FullEVP, `testbed_a/vc_105_burst_3ev_ped_los_e`, seed 1004** (pedestrian jam timeout).
   - B3 held its corridor preemption green at J3 for 474 s (t = 999–1473 s).
   - A pedestrian waiting for crossing `:J3_c2` exceeded SUMO's 300 s pedestrian "jammed" timeout. At t = 1509 they stepped onto the crossing while its signal was **red**.
   - The north-south car, on a legal green, struck them on `:J3_1_0` at t = 1513.
   - Long preemption holds therefore produce collisions through SUMO's jam-timeout behaviour, not through signal logic.
2. **Replay 2: GW_RTOS, `testbed_b/vc_040_single_ev_ped_los_e`, seed 1004** (vehicle stranded inside the junction).
   - Car `primary_14` entered on green and stopped inside the large Testbed B junction because its exit was blocked.
   - It stayed there through the full yellow and the 6 s all-red. Crossing `c0` then received WALK at t = 1242.
   - The car's exit cleared and it drove through the pedestrians stepping off the curb.
   - The kinematic all-red assumes vehicles clear the junction. It cannot detect a vehicle stranded inside one. This run is unchanged after the fix (GW_RTOS = A2).

Only 37% of collision victims (pre-fix audit) had a "jammed" warning first. Mechanism 2 is therefore the likely cause of most Testbed B cluster events, but only one GW_RTOS case was replayed, so that attribution is unconfirmed.

**Decision (Option 1):** report the collisions transparently and keep every run, flagged or not (zero survivor bias). M5 tables must carry the flag counts per controller × scenario.

---

### 5. Sensitivity Sweeps (RQ4; GW_RTOS; 8 stress scenarios × 10 paired seeds)

#### 5.1 Stage 1: β, re-locked after the fix (`beta_selection.json`)

| β | EV travel (s) | Civilian wait (s) | Max starvation (s) |
|---:|---:|---:|---:|
| 0.25 | 345.18 | 101.16 | 214.84 |
| 0.5 | 345.75 | 102.50 | 183.06 |
| 1.0 | 347.78 | 106.98 | 166.24 |
| **2.0** | **354.66** | **115.92** | **153.98** |
| 4.0 | 357.20 | 122.24 | 151.64 |

- The pre-registered rule takes the argmin of max starvation over β ∈ {0.5, 1, 2}, subject to EV travel time ≤ 1.05 × the best admissible (≤ 363.03 s).
- It selects **β\* = 2.0**, the same as before the fix. All pre/post differences are under 0.5 s on every KPI.
- A2_NoSpillback's pilot runs (β = 2, gate disabled, so unaffected by the fix) therefore remain valid.

#### 5.2 Stage 2 at β\* = 2.0 (mean ± 95% CI over 10 paired seeds, scenarios equal-weighted; `sensitivity_summary.csv`)

| Factor and level | EV travel (s) | EV wait (s) | Civilian wait (s) | Ped wait (s) | Max starvation (s) |
|---|---|---|---|---|---|
| dt 1.0 s (reference) | 354.7 ± 9.3 | 22.2 ± 2.7 | 115.9 ± 4.5 | 30.0 ± 1.0 | 154.0 ± 10.8 |
| dt 0.5 s | 323.3 ± 7.6 | 12.7 ± 2.5 | 73.4 ± 2.4 | 29.1 ± 0.4 | 130.4 ± 5.6 |
| τ 500 ms, compensated, dt 1 s | 354.1 ± 9.5 | 21.6 ± 2.7 | 116.0 ± 4.4 | 29.9 ± 0.9 | 154.4 ± 10.2 |
| τ 500 ms, uncompensated, dt 1 s | 356.6 ± 9.6 | 22.6 ± 2.8 | 116.3 ± 4.6 | 29.8 ± 0.9 | 153.7 ± 10.2 |
| τ 500 ms, compensated / uncompensated, dt 0.5 s | 322.9 / 324.5 | 12.6 / 12.5 | 73.9 / 73.8 | 29.3 / 29.0 | 127.8 / 128.9 |
| fusion p 25 / 50 / 75 / 100% | 438.8 / 368.0 / 355.6 / 354.0 | 87.4 / 29.0 / 22.6 / 21.4 | 191.6 / 140.7 / 122.2 / 116.1 | 43.2 / 30.9 / 30.3 / 31.7 | 263.1 / 166.1 / 158.0 / 161.6 |
| v2x_only p 25 / 50 / 75 / 100% | 525.7 / 394.3 / 362.0 / 354.0 | 167.8 / 45.4 / 23.8 / 21.4 | 294.1 / 176.5 / 127.5 / 116.1 | 52.9 / 33.6 / 30.8 / 31.7 | 343.5 / 182.6 / 159.0 / 161.6 |

**Shifts against the pre-fix Stage 2 aggregate.** The pre-fix aggregate was printed in this session on 2026-12-03 from the since-archived `sensitivity_summary.csv`, and those files were later deleted. These values are therefore quoted from that session output, not regenerated.

- **τ and dt are essentially unchanged**: every cell moved by ≤ 0.4 s. dt = 0.5 s is identical to pre-fix on all KPIs. Conclusions stand:
  - Latency up to 500 ms costs ≤ 2 s of EV travel time uncompensated and nothing when compensated.
  - dt = 0.5 s lowers EV travel by about 31 s and civilian wait by about 42 s.
  - M5 keeps dt = 1.0 s as the reference grid.
- **Only p = 25% moved materially**, which is where the gate now fires most. The changes go in opposite directions:

  | Configuration | EV travel (s) | EV wait (s) | Max starvation (s) |
  |---|---|---|---|
  | `fusion` p = 25% | 419.9 → 438.8 | 68.8 → 87.4 | 238.1 → 263.1 |
  | `v2x_only` p = 25% | 572.4 → 525.7 | 213.4 → 167.8 | 379.6 → 343.5 |

  `v2x_only` at p = 50% moved by about −5 s on EV travel. Every shift lies inside the wide p = 25% confidence intervals (±30–100 s).
- **The penetration conclusion is unchanged**:
  - At 75% CV penetration, EV travel time stays near the E2-250 m reference (354.7 s): `fusion` +0.3%, `v2x_only` +2.1%.
  - Civilian wait still rises at 75%: `fusion` +5.4%, `v2x_only` +10.0%.
  - At 25%, GW_RTOS degrades severely. That is where most collisions and all Stage 2 EV teleports occur.

Plots: `results/m4/sensitivity/plots/sensitivity_{beta,tau,penetration,step}.{png,svg}`.

---

### 6. FHWA Sizing and the Fixed N = 30 Lock

#### 6.1 Pilot sizing (`replication_sizing.csv`, raw 4-seed, kept intact)

Rule: N_mm = ⌈(3.182 · s / tol)²⌉, with tol = 0.05 · x̄. For EV waiting time only, tol = max(0.05 · x̄, 1.0 s). There are 288 cells (36 scenarios × 8 controllers) per KPI.

| KPI | Median N_mm | p90 | Max | Share of cells with N_mm ≤ 30 |
|---|---:|---:|---:|---:|
| `ev_duration_s` | 25 | 132 | 3,622 | 58.7% |
| `civ_wait_mean_s` | 13 | 72 | 1,190 | 73.6% |
| `ped_wait_mean_s` | 4 | 65 | 3,231 | 86.5% |
| `ev_waiting_s` | 388.5 | 1,909 | 14,746 | 16.0% |

The per-scenario FHWA rule would require N = 446–14,746: about 870,000 runs and about 2,505 h on 11 workers (`m5_budget_variants.csv`). The extreme cells are not ordinary run-to-run noise:

- **Single-seed gridlock.** B1_FT on Testbed B `vc_082_single_ev_ped_los_e`: EV travel time [605, 895, **3,139**, 574] s and EV wait [167, 331, **2,773**, 145] s over seeds 1001–1004. Seed 1003 gridlocked, with 14 teleports.
- **Zero-inflated / bimodal `ev_waiting_s`.** In 43 of 288 cells, one seed waits under 1 s and another over 10 s. For example, B3_FullEVP on Testbed B `vc_040_single_ev_ped_los_e` gives [3, 83, 0, 0] s, which is the N_mm = 14,746 cell. With 4 seeds, the 95% interval for the true variance spans 0.32× to 13.9× the sample variance.
- **Pairing does not help EV wait.** Paired-CRN differences halve the variance of EV travel time (median ratio 0.47) and civilian wait (0.60), but barely change EV wait (0.91) or pedestrian wait (0.91) (`fhwa_paired_nmm_distribution.csv`).

#### 6.2 Lock (`results/m4/pilot/locked_N.json`, `lock_mode = fixed_paired_crn`)

- **N = 30 paired CRN seeds (1001–1030)** for every scenario and all 8 controllers: 8,640 runs, of which the 1,152 pilot runs are reused.
- **Deviation, recorded in the file**: `.claude/rules/stats-verification.md` §1 prescribes N = max(30, N_mm) per scenario. The fixed, compute-bounded N replaces it by explicit decision. The FHWA per-scenario values are stored under `fhwa_sizing_reported_not_enforced`.
- `evidence` is computed by `fixed_n_evidence()` from the pilot. It holds the per-KPI N_mm spread, the top N_mm cells with their seed values and run status, and the mixed EV-wait cells. It is not typed in by hand.
- **Consequence for M5**: precision is not assumed. M5 must report the realized t-based 95% CI half-width per cell. Cells whose CI exceeds ±5% (expected mainly for `ev_waiting_s`) must be reported as such, and non-parametric paired tests (Friedman, Holm–Wilcoxon, Cliff's δ) carry the inference.

---

### 7. Milestone 5 Readiness (not launched)

[scripts/run_factorial.py](../scripts/run_factorial.py) is an execution-only runner.

**Startup checks:** it reads N, the seeds and β\* from `locked_N.json` and `locked_params.json`. It refuses to start on a non-fixed lock or a β mismatch.

**Job reuse:** jobs are built by the pilot's own `build_jobs`, so the pilot runs are found by key. A test asserts that all 1,152 pilot jobs are a subset of the 8,640 M5 jobs.

**Dry-run:** `--dry-run --workers 11 --prune-raw-after-metrics` reports:

| Item | Value |
|---|---|
| Jobs total | 8,640 |
| Already complete | 1,248 |
| Pending | **7,392** |
| Estimated wall-clock | ~24.0 h on 11 workers (Testbed A 207 s/run, Testbed B 49 s/run, from 1,343 observed runs) |
| New disk | ~5.4 GB |
| Shared route files to generate | 888 |

The 1,248 complete jobs are the 1,152 pilot runs plus 96 sensitivity runs with identical run keys: B1_FT `base` and GW_RTOS `b2` at seeds 1005–1010 on the 8 sensitivity scenarios. They were produced by the same post-fix code, so reusing them is correct CRN reuse. Pending is therefore 7,392, not 7,488.

Not yet built: the M5 analysis pipeline (descriptive and tail tables, Shapiro–Wilk, Friedman / Holm–Wilcoxon, Cliff's δ, Pareto fronts, RQ1–RQ5 figures). It belongs in the M5 implementation plan.

---

### 8. Verification Status

- Full test suite (`.\.venv\Scripts\pytest.exe`, after the final code change): **85 passed, 0 failed** in 783 s, exit 0. This is 83 earlier tests plus `test_fixed_n_evidence_reports_outliers_and_mixed_ev_wait` and `test_m5_factorial_runner_reads_fixed_lock_and_reuses_pilot_keys`.
- **`verify-milestone M4` gates:**
  - **Empirical CV and N table from the raw 4-seed pilot**: generated in `replication_sizing.csv` (CV, tolerance and N_mm for every cell) and in `locked_N.json`, under `fhwa_sizing_reported_not_enforced`.
    - **Not met as literally written.** The gate asks for locked N = max(30, N_mm) per scenario. The enforced lock is the fixed N = 30 chosen by explicit decision (Section 6), and that deviation is recorded in the lockfile.
  - **Sensitivity CSVs and plots**: passed for all four factors.
    - `sensitivity_summary.csv` has β 60 rows, τ 144, penetration 108 and step 24; every row uses 10 seeds with 0 dropped.
    - Plots `sensitivity_{beta,tau,penetration,step}.{png,svg}` exist. Both were regenerated with `run_sensitivity.py --factors beta tau penetration step --aggregate-only`, which printed "REPRODUCES locked beta* = 2. Lockfiles left untouched".
    - **β\* = 2.0 lies inside [0.50, 2.00]** and is justified by the pre-registered rule (Section 5.1).
- **CPU per step** (kernel summaries, 1,152 pilot runs, measured with 11 parallel workers on one host):
  - The mean is under 10 ms in every run. Averaged over runs, the per-run mean is 1.1–1.7 ms for each controller, and the largest per-run mean is 8.2 ms (B1_FT).
  - p99 exceeds 10 ms in 5 of 144 GW_RTOS runs. It also exceeds 10 ms in 26 of 144 B1_FT runs, and B1_FT does no scheduling. Host contention is therefore the likely cause, but this is unverified. The isolated kernel latency benchmark in `tests/test_kernel.py` passes.
- Safety violations: 0 in 3,008 distinct runs. GW_RTOS EV teleports: 0 in the pilot and in every Stage 1/2 configuration with p ≥ 50%.
- Pillar 3 is confirmed active and causal (Section 3.3).
- B5 pre-trigger activation: Section 3.4.
- β\* = 2.0 re-locked. Fixed N = 30 locked with its rationale and deviation recorded.
- No push to any remote.

**M4 commits:**

| Commit | Change |
|---|---|
| `ee2f9eb` | β relock guard |
| `f78dba2` | Pre-lock diagnostics |
| `1d60ebe` | Spatial-jam-ratio fix, its tests and the spec update |
| `be29776` | Prune flagged runs |
| `3450001` | Ignore the archive |
| `e892ea1` | β\* re-lock |
| `499a73b` | Fixed-N lock code and its test |
| `400d29b` | `locked_N.json` (N = 30) and the raw `replication_sizing.csv` |
| `9e4350c` | `run_factorial.py` and its test |
| `3287626` | Pillar 3 / B5 activation diagnostics |
| final docs commit | This walkthrough and `docs/task-m4.md` |
