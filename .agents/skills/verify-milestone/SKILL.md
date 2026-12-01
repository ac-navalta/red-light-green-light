---
name: verify-milestone
description: Runs the formal acceptance gate for a completed GreenWave-RTOS Phase 2 milestone (M1-M5), executes pytest and SUMO integrity audits, verifies zero safety violations and sub-10ms edge latency, and writes a Walkthrough summary before human approval. Use at the end of every milestone.
---

# Verify GreenWave-RTOS Milestone Gate

Execute the verification checklist matching the active milestone (`M1`, `M2`, `M3`, `M4`, or `M5`). Do not claim a milestone is complete until every command exits with code `0` and all quantitative gates pass.

## Step 1: Identify Active Milestone & Run Automated Test Suite
1. Run `pytest -v` targeting the milestone test module (`tests/test_kernel.py`, `tests/test_networks.py`, `tests/test_controllers.py`, or full `tests/`).
2. Confirm 100% pass rate with zero skipped invariant assertions.

## Step 2: Milestone-Specific Gate Audits
- **M1 (Kernel & Formal Spec):**
  - Confirm `docs/formal_spec.md` includes all 4 kernel routines, FSM transitions, finite starvation bound proof (`m_max < inf`), and `O(P^2)` complexity.
  - Verify HCM lookahead unit tests match analytical values (`55.5 m` at `C=0` through `498.8 m` at `C=20`, within `+-0.2 m`).
  - Verify grade-adjusted yellow (`3.00 s` flat vs. `3.17 s` at `-5%` grade, `40 km/h`).
  - Verify per-step kernel decision latency `< 10 ms` (mean and 99th percentile).
- **M2 (Dual Testbeds & Demand):**
  - Confirm both `networks/testbed_a` and `networks/testbed_b` complete a `4200 s` headless Fixed-Time sanity run with `0` collisions and `0` teleports in `--statistic-output`.
  - Confirm integration test proves `vClass="emergency"` halts on red signals under `B1_FT` (verifying `device.bluelight` is absent).
  - Confirm demand generators produce target `V/C` regimes (`0.40`, `0.82`, `1.05`) and Baguio pedestrian LOS E flows (`43-59 ped/min`).
- **M3 (8-Controller Suite & Telemetry):**
  - Confirm all 8 variants (`B1_FT`, `B2_ActEVP`, `B3_FullEVP`, `B4_Greedy18s`, `B5_SDTLP`, `GW_RTOS`, `A1_NoDebt`, `A2_NoSpillback`) finish a paired-seed `4200 s` run with `0` safety-invariant violations, `0` collisions, and valid non-empty `tripinfo`, `personinfo`, `queue`, `emission`, `statistic`, and kernel CSV logs.
  - Confirm `USE_LIBSUMO=1` produces identical logic behavior to `traci`.
- **M4 (Pilot Calibration & Sensitivity):**
  - Confirm empirical CV and locked `N = max(30, N_mm)` table generated from raw 4-seed pilot XMLs.
  - Confirm sensitivity sweep CSVs and plots exist for `beta`, `tau_V2X`, V2X penetration, and `step-length`, with a justified `beta` choice inside `[0.50, 2.00]`.
- **M5 (Full Factorial & Statistical Pipeline):**
  - Confirm all paired seeds completed across both testbeds with zero missing runs.
  - Confirm `src/analysis/stats_pipeline.py` outputs Shapiro-Wilk diagnostics, Friedman/Kruskal-Wallis + Holm-adjusted Wilcoxon p-values, Cliff's delta effect sizes, ablation deltas, and Pareto frontier PNG/SVG figures answering RQ1-RQ5.

## Step 3: Produce Walkthrough Artifact & Pause
Write a concise **Walkthrough** artifact containing:
1. Exact commands executed and pass/fail summaries.
2. Key measured audit numbers (safety violations, collisions, teleports, CPU ms/step).
3. Files created or modified.
4. Any anomalies or edge cases encountered.

Stop immediately after presenting the Walkthrough and wait for explicit user approval before starting the next milestone.