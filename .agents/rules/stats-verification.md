---
trigger: model_decision
description: "Apply whenever implementing pilot calibration, FHWA replication sizing, sensitivity sweeps, XML telemetry parsing, statistical hypothesis tests, or thesis tables and Pareto plots."
---

# Statistical Treatment & Experimental Verification Rules

## 1. FHWA Traffic Analysis Toolbox Vol. III Replication Sizing
- Run an initial 4-seed pilot batch (`df = 3`, `t_{3,95%} = 3.182`) per scenario across all primary KPIs.
- Compute required replications using the FHWA 5% minimum relative tolerance floor:
  `N_mm = ceil((3.182 * s / (0.05 * x_bar))^2)`
- Lock the final paired sample size per scenario at `N = max(30, N_mm)` (expanding beyond 30 whenever empirical `CV = s / x_bar` exceeds ~8.5%; reference checks: CV 5% -> 11, 8% -> 26, 10% -> 41, 12% -> 59, 15% -> 92).

## 2. Telemetry Extraction & Warm-Up Filtering
- Discard all records with `depart < 600.0` (or telemetry timestamps `< 600.0 s`) to eliminate cold-start bias.
- Keep unfinished trips (`--tripinfo-output.write-unfinished`) so starved cross-street vehicles are never dropped from delay distributions.
- Compute `T_settle` (Post-Preemption Recovery Settling Time) as elapsed seconds after EV exit until affected cross-street E2 queue length/waiting time returns within `+-5%` of the non-EVP steady-state baseline band.

## 3. Inferential Testing Pipeline (`scipy.stats` / `statsmodels`)
1. **Descriptive + Tail Summary:** Report Mean, SD, Median, IQR, and 95th percentile for every controller x scenario cell.
2. **Normality Screening:** Run Shapiro-Wilk (`scipy.stats.shapiro`) on paired differences and group distributions at `alpha = 0.05`.
3. **Hypothesis Tests (alpha = 0.05):**
   - If normal across compared alternatives: one-sided paired t-test (or Welch's unequal-variance t-test if Levene's test detects heteroscedasticity).
   - If non-normal (expected for right-skewed tail wait times and spillback queues): omnibus Friedman test across paired seeds (plus Kruskal-Wallis check across independent factor cells), followed by Holm-adjusted pairwise Wilcoxon signed-rank tests (`statsmodels.stats.multitest.multipletests(method="holm")`).
4. **Effect Size:** Compute distribution-free Cliff's Delta (`delta` in `[-1, 1]`) and exact percentage reductions for every baseline comparison and ablation pair (`GW_RTOS` vs `A1_NoDebt`, `GW_RTOS` vs `A2_NoSpillback`).
5. **Pareto Analysis:** Plot Multi-Objective Pareto Frontiers comparing EV Corridor Travel Time against Non-EV Average Waiting Time and `T_settle`, verifying whether `GW_RTOS` Pareto-dominates `B3_FullEVP`, `B4_Greedy18s`, and `B5_SDTLP`.

## 4. Required Sensitivity Sweeps (Milestone 4)
- Debt compensation weight `beta` in `{0.25, 0.50, 1.00, 2.00, 4.00}` (select optimal operating value inside `[0.50, 2.00]` before Milestone 5).
- End-to-end V2X latency `tau_V2X` in `{0, 100, 250, 500}` ms.
- Connected-vehicle penetration in `{25%, 50%, 75%, 100%}` (non-V2X queues measured strictly via fixed E2 area detectors).
- Simulation step length `0.5 s` vs. `1.0 s`.