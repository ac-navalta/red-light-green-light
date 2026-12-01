# GreenWave-RTOS: Phase 1 Research Blueprint & Calibration Specification

## 1. Study Identity & Core Problem
- **Title:** GreenWave-RTOS: An Interrupt-Driven Preemptive Priority and Debt-Compensated Dynamic Greedy Traffic Signal Scheduling Algorithm for Emergency Vehicle Corridors.
- **Research Paradigm:** Design Science Research Methodology (Hevner et al., 2004; Peffers et al., 2007) + Controlled Factorial Microsimulation (FHWA Traffic Analysis Toolbox Vol. III, `FHWA-HOP-18-036`; Law, 2015).
- **Four Target Failure Modes Addressed:**
  1. Non-preemptive `18 s` polling blocking latency in dynamic greedy scheduling (Sun et al., 2024, *PLOS ONE*: residual ambulance waiting times `2.31-8.43 s` at a single junction).
  2. Uncompensated cross-street starvation and residual queue collapse after EVP (Nelson & Bullock, 2000: `+20-30 s` arterial travel time under closely spaced calls; Chen et al., 2024: smooth/add/dwell transitions ignore residual queues).
  3. Myopic single-intersection control, downstream queue spillback blindness, and uncalibrated lookahead assuming 100% V2V and flat `3 s` switch delay (Bagheri et al., 2024).
  4. Black-box MARL non-determinism (Su et al., 2022/2023), pedestrian omission in DQN baselines (Sun et al., 2024), and binary single-EV conflict handling.

## 2. GreenWave-RTOS Five Architectural Pillars & Exact Equations

### Pillar 1: HCM Saturation-Calibrated Lookahead IRQ & Downstream Spillback Gate
- Queue physical length: `Q_len = max(0, C * L + max(0, C - 1) * MG)` (`L = 5.0 m`, `MG = 2.5 m`)
- Kinematic clearance time: `ET_kin = (Q_len / S) + r_cs` if `C > 0` else `r_cs` (`S = 6.0 m/s`, `r_cs = Y + AR`)
- HCM7 saturation discharge time (`s_0 = 1900 pc/h/ln`, `h_s = 3600 / 1900 = 1.8947 s/veh`, start-up lost time `l_1 = 2.0 s`):
  `ET_HCM = (l_1 + C * h_s + r_cs)` if `C > 0` else `r_cs`
- Conservative envelope & latency-compensated Detection Distance:
  `ET* = max(ET_kin, ET_HCM)`
  `DD* = ET* * EVS + tau_V2X * EVS`
- **Analytical Verification Table (`EVS = 11.11 m/s` [40 km/h], `r_cs = 5.0 s`, `tau_V2X = 0`):**
  - `C = 0`: `Q_len = 0.0 m` | `ET_kin = 5.00 s` (`DD = 55.5 m`) | `ET_HCM = 5.00 s` (`DD = 55.5 m`)
  - `C = 5`: `Q_len = 35.0 m` | `ET_kin = 10.83 s` (`DD = 120.4 m`) | `ET_HCM = 16.47 s` (`DD = 183.0 m`)
  - `C = 10`: `Q_len = 72.5 m` | `ET_kin = 17.08 s` (`DD = 189.8 m`) | `ET_HCM = 25.95 s` (`DD = 288.3 m`)
  - `C = 15`: `Q_len = 110.0 m` | `ET_kin = 23.33 s` (`DD = 259.2 m`) | `ET_HCM = 35.42 s` (`DD = 393.5 m`)
  - `C = 20`: `Q_len = 147.5 m` | `ET_kin = 29.58 s` (`DD = 328.7 m`) | `ET_HCM = 44.89 s` (`DD = 498.8 m`)
- **Downstream Spillback Gate:** If downstream receiving link `j+1` E2 detector occupancy exceeds `70%-80%`, trigger an upstream-cascaded pre-flush interrupt at junction `j+1` before releasing the EV platoon from junction `j`.

### Pillar 2: Non-Maskable Safety Context-Switch Guard (ITE / NCHRP 812)
- Mandatory minimum green `G_min = 7.0 s` + uninterrupted active pedestrian clearance.
- Yellow change interval: `Y = clamp(t_r + v / (2 * (a + g * G_grade)), 3.0, 6.0)` (`t_r = 1.0 s`, `a = 3.05 m/s^2`, `g = 9.81 m/s^2`).
- All-red clearance: `AR = clamp((W + L) / v, 1.0, 6.0)` (`W = 14.0 m`, `L = 5.0 m`).
- **Analytical Verification Values:**
  - `30 km/h (8.33 m/s)`, `0%` grade: raw `Y = 2.37 s` -> `3.00 s`, `AR = 2.28 s`
  - `40 km/h (11.11 m/s)`, `0%` grade: raw `Y = 2.82 s` -> `3.00 s`, `AR = 1.71 s` (round to `2.0 s`)
  - `40 km/h (11.11 m/s)`, `-5%` grade: raw `Y = 3.17 s`, `AR = 1.71 s`
  - `50 km/h (13.89 m/s)`, `0%` grade: raw `Y = 3.28 s`, `AR = 1.37 s`
  - `50 km/h (13.89 m/s)`, `-5%` grade: raw `Y = 3.71 s`, `AR = 1.37 s`

### Pillar 3: Mixed-Criticality Multi-EV Interrupt Arbiter
Deterministic 3-key conflict resolution across competing EV interrupts:
1. Criticality Tier `c_e` (Tier 1 Life-Safety > Tier 2 Secondary).
2. Earliest Time-to-Stop-Line `ETA_e` (EDF rule; secondary EV locked as immediate successor ISR, never demoted to normal traffic).
3. Non-Blocking Priority Ceiling check (yield momentarily if downstream receiving link is fully spillback-locked).

### Pillar 4: Green-Time Debt Ledger (`D_k`) & Provable Starvation Bound
- Base greedy loss (Sun et al., 2024): `M_k = C_k - R_k` (lower `M_k` = higher priority).
- Per-phase Debt Register `D_k(t) in [0, D_max]`:
  - On ISR truncation of active phase `k`: `D_k <- min(D_max, D_k + delta_t_lost)`
  - On skipped epoch while `q_k > 0`: `D_k <- min(D_max, D_k + alpha_age * delta_t_wait)`
  - Post-ISR effective loss: `M_k_eff(t) = M_k(t) - beta * D_k(t)`
  - On served green `g_served`: `D_k <- max(0, D_k - gamma * g_served)`
- **Formal Starvation Upper Bound:**
  `m_max <= ceil(max(0, Delta_M_max - beta * D_0) / (beta * alpha_age * Q_avg)) < inf`
- **Analytical Verification Table (`Q_avg = 18.0 s`, `Delta_M_max = 40.0`, `D_0 = 12.0 s`, `alpha_age = 1.0`, cycle = `23 s`):**
  - `beta = 0.25`: boost `3.0` | `m_max = 9` cycles (`<= 207 s`)
  - `beta = 0.50`: boost `6.0` | `m_max = 4` cycles (`<= 92 s`)
  - `beta = 1.00`: boost `12.0` | `m_max = 2` cycles (`<= 46 s`)
  - `beta = 2.00`: boost `24.0` | `m_max = 1` cycle (`<= 23 s`)
  - `beta = 4.00`: boost `48.0` | `m_max = 0` cycles (`<= 0 s`)

### Pillar 5: Deterministic Edge Feasibility
- Compatibility matrix `A` and feasible array `F` over `P ~ 16` routes per junction -> `O(P^2)` per step, `< 10 ms` wall-clock target.

## 3. Eight Benchmarked Controller Variants
1. `B1_FT`: Fixed-Time Coordinated Control.
2. `B2_ActEVP`: Actuated Local Preemption + Nelson & Bullock (2000) "smooth" (`+20% / -17%` cycle) transition recovery.
3. `B3_FullEVP`: Full-Corridor Green-Wave Preemption (EV upper speed bound; cross-street worst case).
4. `B4_Greedy18s`: Sun et al. (2024) `18 s` dynamic greedy (`M_j = C_j - R_j`, tie-breaker `epsilon_n`, binary `P_i`).
5. `B5_SDTLP`: Bagheri et al. (2024) kinematic `DD`, `> 70%` downstream density pre-trigger for next 2 TLs, TraCI V2V lane-clearing, phase re-sync recovery without debt compensation.
6. `GW_RTOS`: Complete 5-pillar proposed algorithm.
7. `A1_NoDebt`: Ablation with `beta = 0`.
8. `A2_NoSpillback`: Ablation with Downstream Spillback Gate disabled.

## 4. Experimental Matrix & Baguio City Calibration Anchors
- **Testbed A:** Canonical 4-intersection signalized arterial (`300 m` spacing, 16 routes/junction).
- **Testbed B (Baguio CBD OSM):** Calibrated to De Guzman et al. (2019) weekday midblock V/C ratios (`Abanao-Magsaysay = 0.833` LOS D, `Naguilian Rd = 0.809` LOS D, `Upper Session-Leonard Wood = 0.323` LOS B, `Harrison Rd = 0.310` LOS B; CBD entry points LOS E-F) and Agustin et al. (2017) pedestrian LOS E flows (`Session Rd = 59.07 ped/min`, `SM Baguio = 51.2 ped/min` `PHF = 0.830`, `Public Market = 43.33 ped/min` `PHF = 0.936`), with `-5%` downhill grades.
- **Factorial Stress Design:** 3 saturation levels (`V/C = 0.40, 0.82, 1.05`) x 3 EV demand profiles (Single EV, 3-EV sequential burst in 10 min, Simultaneous Conflicting 2-5 EV mixed Tier-1/Tier-2 convergence) x 2 pedestrian regimes (Moderate vs. LOS E).
- **Research Questions (RQ1-RQ5):**
  - **RQ1:** EV Travel Time (`duration`), `waitingTime`, `timeLoss`, `waitingCount`, and target SLA compliance vs. baselines.
  - **RQ2:** Non-EV Mean & 95th-pct `waitingTime`, pedestrian `waitingTime`, max phase starvation duration, `T_settle`, throughput, and HBEFA4 fuel/CO2 vs. Full-EVP and uncompensated baselines.
  - **RQ3:** Tier-1 vs. Tier-2 EV delay, downstream `maxJamLength`, spillback rate (`occ >= 85%`), and teleport count under multi-EV bursts and `V/C >= 1.0`.
  - **RQ4:** Sensitivity curves across `beta`, `tau_V2X` (`0-500 ms`), V2X penetration (`25%-100%`), and `-5%` grades.
  - **RQ5:** Causal ablation deltas (`A1_NoDebt`, `A2_NoSpillback`), strict `0` safety violations, and `< 10 ms/step` CPU profiling.

## 5. Required Kernel Telemetry CSV Schema
Log per simulation step per junction:
`sim_time, tls_id, mode, irq_trigger_time, ev_clear_time, phase_id, D_k, M_k_eff, elapsed_green, yellow_allred_check, safety_violations, cpu_exec_ms`