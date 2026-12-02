# GreenWave-RTOS Phase 2 Master Task List: Milestone 4

> Milestones 1–3: see `docs/task-m3.md` (all complete and approved). This file tracks Milestone 4.

## Milestone 4 — Pilot Calibration, FHWA Replication Sizing & Sensitivity Sweeps

### Pre-M4 Diagnostic & Kernel Refinements (approved: R1 + R2; R3 declined)
- [x] **M3 Testbed A diagnostic** (`vc_082/burst_3ev/ped_los_e/seed 42`)
  - Premature ISR release: stateless `d <= DD*` re-evaluation dropped the ISR once the E2 jam count fell to 0.
  - 6 detours accounted for 132 s of ISR-to-EV-green time, against 137 s total EV wait.
- [x] **R1: IRQ stop-line latch** (`src/kernel/lookahead.py`, `src/kernel/scheduler.py`)
  - Union latch, so Tier-2 successors stay latched.
  - Verified: 3 new kernel tests; M3 controller suite 6/6.
- [x] **R2: preemptive commit-point retarget** (`src/kernel/safety_guard.py`)
  - Full Y + AR always served.
  - Verified: 5 new kernel tests, including a 10,000-tick random-ISR fuzz test; M3 controller suite 6/6 and M2 network suite 9/9.
- [x] Re-ran the M3 8-controller Testbed A benchmark with R1 + R2 (`results/m3_rerun/`, all kernel CSVs kept) and appended an addendum to `docs/walkthrough-m3.md`.
  - GW_RTOS EV wait 45.67 → 20.00 s; 0 re-triggers, 0 detours.
  - B5_SDTLP civilian regression noted (cause unverified).
- [x] **RQ4 knobs** (`latency_compensation`, `queue_sensing` = `e2` | `fusion` | `v2x_only`)
  - Defaults reproduce M3 exactly; controller suite 6/6.

### Batch Infrastructure
- [x] **Crash-safe multiprocessing libsumo batch engine** (`src/batch/`)
  - Spawn pool with `maxtasksperchild=1`; shared paired-CRN routes.
  - Private E2 output per run; atomic per-run records; resume support.
  - `--prune-raw-after-metrics`, keeping full raw logs for seed 1001.
  - Budget model for `--dry-run`.

### 4-Seed Pilot Batch & FHWA Replication Sizing (`scripts/run_pilot.py`)
- [x] Runner: 36 scenarios × 8 controllers × seeds 1001–1004 (1,152 runs); GW_RTOS and A2 use the locked β*.
- [x] FHWA sizing:
  - `N_mm = ceil((3.182 s / tol)^2)`, with `tol = max(0.05 x̄, 1.0 s)` on EV waiting time only.
  - `N = max(30, max N_mm)` per scenario.
  - Sizing uses the core 4 KPIs.
- [ ] **(User, PowerShell)** Execute the pilot after β* is locked, then commit `locked_N.json` and `replication_sizing.csv`.

### Sensitivity Sweeps (`scripts/run_sensitivity.py`)
- [x] **Stage 1:** β ∈ {0.25, 0.5, 1, 2, 4}, with the pre-registered β rule:
  - argmin of mean max-starvation over {0.5, 1, 2}
  - EV travel time must stay within +5% of the best
  - tie-break on civilian mean wait
- [x] **Stage 2 (at β\*):**
  - τ_V2X ∈ {0, 100, 250, 500} ms, compensated vs uncompensated, at dt = 1.0 s.
  - τ ∈ {0, 500} ms at dt = 0.5 s.
  - Penetration p ∈ {25, 50, 75, 100}% for `fusion` (80 m loop + CVs) and `v2x_only`, against the E2-250 m reference.
  - Step length dt ∈ {1.0, 0.5} s.
- [ ] **(User, PowerShell)** Execute stage 1, which locks β\* (commit `locked_params.json` and `beta_selection.json`).
- [ ] **(User, PowerShell)** Execute stage 2.

### Milestone 4 Verification & Gate Audit
- [x] `--calibrate-timing`: measured sequential time per run is 77 s on Testbed A and 22 s on Testbed B (`results/m4/timing_calibration.json`).
- [x] `--dry-run` budgets, at contention 2.0 on 11 workers:

  | Batch | Runs | Estimated time | New disk (pruned) |
  | :--- | ---: | ---: | ---: |
  | Sensitivity stage 1 | 480 | ~1.2 h | ~1.2 GB |
  | Sensitivity stage 2 | 1,600 | ~4.9 h | ~4.1 GB |
  | Pilot | 1,152 | ~2.9 h | ~5.9 GB |
- [ ] Run the `verify-milestone` M4 checklist, write `docs/walkthrough-m4.md`, and **pause for human approval**.
