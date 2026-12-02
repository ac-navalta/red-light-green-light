# GreenWave-RTOS — Phase 2 Verification Walkthrough (Milestones 1–3)

## Milestone 3 — Unified 8-Controller Suite & Automated Telemetry Logger

### 1. Summary of Work Completed (Milestone 3)

Milestone 3 has been implemented and verified across both Testbed A and Testbed B while leaving all Milestone 1 `src/kernel/` and Milestone 2 `src/demand/` schemas intact (plus enabling `--device.emissions.probability 1.0` in [generator.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/demand/generator.py) so `<tripinfo>` captures cumulative HBEFA4 CO2 and fuel per trip):

- **Dual SUMO Backend & Topology-Agnostic Base Controller:**
  - [backend.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/backend.py) — Drop-in `SumoBackend` switching cleanly between `traci` (visual `sumo-gui`) and `libsumo` (`USE_LIBSUMO=1`), restoring `SUMO_HOME`, applying TraCI variable subscriptions (querying `getNextTLS()` directly for active EVs), enforcing pre-step isolation (`_has_stepped`) so sequential `libsumo` sessions never leak cached $t=0$ state, and defining `ControllerRunConfig` ($\beta=1.0$, $\alpha_{\text{age}}=0.15$, $\gamma_{\text{amortize}}=2.0$, $D_{\max}=600.0\text{ s}$).
  - [base.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/base.py) — Synthesizes `JunctionHardwareTable` directly from `.net.xml` `<tlLogic>`, `<connection>`, and `corridor_meta.json` (actual per-junction `active_compatibility_matrix` $A$, `active_phase_to_routes`, Testbed A MUTCD LPI right-turn protection, Testbed B Exclusive Pedestrian Scramble detection + bounded FDW clearance, upstream micro-link BFS feeder sensing for sub-$25\text{ m}$ OSM links without E2s, sub-step continuous + whole-tick FIFO V2X latency lag, ceiling-rounded ITE `ceil_to_step` intervals, and mandatory `SafetyGuard` gating on every tick until `sim_time >= 4200.0` inside `try/finally: close()`).
- **Unified 8-Controller Suite (`src/controllers/`):**
  - [b1_fixed_time.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b1_fixed_time.py) (`B1_FT`) — Coordinated Fixed-Time controller aligned to native `offset_s` with HCM minimum recall (`G_min = 7.0 s` on zero-demand vehicular stages) and Webster equisaturation split conservation under `SafetyGuard` clearance.
  - [b2_actuated_evp.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b2_actuated_evp.py) (`B2_ActEVP`) — NEMA-style vehicle-actuated controller with local EV green-extension/preemption and Nelson & Bullock (2000) smooth $+20\% / -17\%$ recovery.
  - [b3_full_evp.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b3_full_evp.py) (`B3_FullEVP`) — Full-corridor simultaneous green-wave hold from EV injection until exit.
  - [b4_greedy_18s.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b4_greedy_18s.py) (`B4_Greedy18s`) — Sun et al. (2024) $18\text{ s}$ non-preemptive dynamic greedy polling with binary tier-blind EV presence $P_i \in \{0, 1\}$, `epsilon_n` tie-breaking, and no debt compensation.
  - [b5_sdtlp.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b5_sdtlp.py) (`B5_SDTLP`) — Bagheri et al. (2024) kinematic lookahead $DD$ with $>70\%$ downstream occupancy 2-TLS cascade trigger, TraCI `changeLane` civilian yielding (without `device.bluelight`), and non-debt recovery.
  - [gw_rtos_controller.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/gw_rtos_controller.py) (`GW_RTOS`, `A1_NoDebt`, `A2_NoSpillback`) — Full 5-pillar `GreenWaveKernel` wrapper with inter-junction `PreFlushRequest` routing, completed-Scramble handoff guard, and controlled ablations (`A1_NoDebt`: $\beta=0.0$; `A2_NoSpillback`: Spillback Gate disabled).
  - [__init__.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/__init__.py) — `CONTROLLER_REGISTRY`, `create_controller()`, and paired-CRN `run_controller_scenario()`.
- **Telemetry, XML Parsers, CLI Runner & Verification Suite:**
  - [kernel_logger.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/telemetry/kernel_logger.py) — Exact 12-column per-step CSV logger (`sim_time, tls_id, mode, irq_trigger_time, ev_clear_time, phase_id, D_k, M_k_eff, elapsed_green, yellow_allred_check, safety_violations, cpu_exec_ms`) and JSON run summary aggregator.
  - [xml_parser.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/telemetry/xml_parser.py) & [integrity_audit.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/telemetry/integrity_audit.py) — Streaming `ET.iterparse` parsers discarding the $600.0\text{ s}$ warm-up across `tripinfo.xml` (retaining unfinished vehicles), `personinfo.xml`, `queue.xml`, and `statistic.xml`, computing `compute_t_settle()` and enforcing zero-collision / zero-violation / sub-$10\text{ ms}$ CPU gates via `audit_simulation_run()`.
  - [run_single.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/scripts/run_single.py) & [test_controllers.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_controllers.py) — Single-run CLI entrypoint and 6-test Milestone 3 verification suite.

---

### 2. Exact Commands Executed & Measured Post-Edit Verification Results

All commands below were executed cleanly **after the final code edit**:

```powershell
# 1. Milestone 3 automated verification suite (unit + 4,200 s Testbed A 8-controller + Testbed B smoke + traci/libsumo parity)
.\.venv\Scripts\pytest.exe tests/test_controllers.py -v --durations=15

# 2. Combined Milestone 1 + Milestone 2 regression suite
.\.venv\Scripts\pytest.exe tests/test_kernel.py tests/test_networks.py -v --durations=10

# 3. Single-run CLI smoke check
.\.venv\Scripts\python.exe scripts/run_single.py --controller GW_RTOS --testbed testbed_a --vc vc_082 --ev-profile burst_3ev --ped-regime ped_los_e --seed 42 --use-libsumo --output-dir results/m3_smoke
```

- **Exit Codes:** `0` across all three commands:
  - [test_controllers.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_controllers.py): **6 passed, 0 failed** in `1077.36 s`
  - [test_kernel.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_kernel.py) + [test_networks.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_networks.py): **36 passed, 0 failed** in `113.17 s` (**42/42 cumulative across Milestones 1–3**)
  - [run_single.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/scripts/run_single.py): `passed=True collisions=0 teleports=0 safety_viol=0 cpu_mean=1.2741ms ev_dur=264.00s civ_wait=81.69s ped_wait=38.92s`

#### A. Testbed A — Paired 4,200 s 8-Controller Benchmark (`vc_082`, `burst_3ev`, `ped_los_e`, `seed=42`)

| Controller | Collisions | Teleports | Safety Viol. | CPU Mean / p99 (ms) | EV Dur. Mean (s) | EV Wait Mean (s) | Civ. Wait Mean / p95 (s) | Ped. Wait Mean (s) | Max Starv. (s) | $T_{\text{settle}}$ (s) | $\text{CO}_2$ (kg) | Fuel (kg) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`B1_FT`** | `0` | `0` | `0` | `1.3040 / 2.3266` | `347.33` | `141.33` | `133.65 / 395.0` | `35.51` | `86.0` | `0.0` | `3969.50` | `1286.87` |
| **`B2_ActEVP`** | `0` | `0` | `0` | `1.4883 / 2.5064` | `271.00` | `44.67` | `140.02 / 383.0` | `36.94` | `164.0` | `20.0` | `4077.71` | `1321.95` |
| **`B3_FullEVP`** | `0` | `7` | `0` | `2.0135 / 3.5972` | `195.67` | `4.00` | `228.79 / 533.0` | `46.68` | `619.0` | `2842.0` (unsettled) | `5688.84` | `1844.27` |
| **`B4_Greedy18s`** | `0` | `2` | `0` | `1.2796 / 2.0575` | `232.33` | `20.33` | `76.71 / 205.0` | `37.61` | `340.0` | `1.0` | `3012.65` | `976.67` |
| **`B5_SDTLP`** | `0` | `0` | `0` | `1.5553 / 2.5910` | `288.00` | `106.33` | `149.00 / 428.2` | `34.35` | `173.0` | `61.0` | `4259.55` | `1380.90` |
| **`GW_RTOS`** | `0` | **`0`** | `0` | `1.3458 / 2.1543` | **`264.00`** | `45.67` | **`81.69 / 220.8`** | `38.92` | **`195.0`** | **`1.0`** | `3112.79` | `1009.13` |
| **`A1_NoDebt`** ($\beta=0$) | `0` | `3` | `0` | `1.3268 / 2.1413` | `243.00` | `23.67` | `80.06 / 217.0` | `37.49` | `379.0` | `1.0` | `3076.74` | `997.44` |
| **`A2_NoSpillback`** | `0` | `0` | `0` | `1.3008 / 2.0861` | `264.00` | `45.67` | `81.69 / 220.8` | `38.92` | `195.0` | `1.0` | `3112.79` | `1009.13` |

*(Note: Under `vc_082` without forced >70% downstream arterial gridlock, `GW_RTOS` and `A2_NoSpillback` execute identically as expected; Downstream Spillback Gate differentiation activates under `vc_105` gridlock in Milestones 4–5. `A1_NoDebt` confirmed `beta = 0.0`, `max_beta_times_debt = 0.0`, and `0` `DEBT_RECOVERY` rows vs. `max(beta * D_k) = 29.25` and `16,093` `DEBT_RECOVERY` rows under `GW_RTOS`.)*

#### B. Testbed B (Baguio CBD `-5.08%` Grade & Exclusive Ped Scramble) & Backend Parity

| Testbed B Run | Collisions | Teleports | Safety Viol. | CPU Mean / p99 (ms) | EV Dur. Mean (s) | Tier-1 / Tier-2 Dur. (s) | EV Wait Mean (s) | Civ. Wait Mean (s) | Ped. Wait Mean (s) | Max Starv. (s) | $T_{\text{settle}}$ (s) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`B1_FT`** (`vc_082`, `conflict_multiev`, `ped_los_e`) | `0` | `0` | `0` | `0.2208 / 0.3488` | `493.33` | `645.0 / 417.5` | `82.33` | `187.08` | `33.98` | `101.0` | `0.0` |
| **`GW_RTOS`** (`vc_082`, `conflict_multiev`, `ped_los_e`) | `0` | `0` | `0` | `0.2320 / 0.4132` | **`360.33`** | **`518.0 / 281.5`** | **`6.33`** | **`63.05`** | **`15.63`** | **`81.0`** | `3.0` |
| **`GW_RTOS` (`libsumo`)** (`vc_040`, `single_ev`, `ped_moderate`) | `0` | `0` | `0` | `46,200` CSV rows | `379.0000` | — | — | `55.1154` | `13.3725` | — | — |
| **`GW_RTOS` (`traci`)** (`vc_040`, `single_ev`, `ped_moderate`) | `0` | `0` | `0` | `46,200` CSV rows | `379.0000` | — | — | `55.1154` | `13.3725` | — | — |

*(Verified `res_ls["kernel_summary"]["phase_histories_by_tls"] == res_tc["kernel_summary"]["phase_histories_by_tls"]`, ceiling-rounded $4.0\text{ s}$ yellow emissions on `-5.08%` grade `311527627`, and active Exclusive Ped Scramble service on Testbed B.)*

---

### 3. Key Engineering Fixes & Edge Cases Resolved

1. **Testbed B OSM Micro-Link Sensing & Scramble Handoff:** Real OSM edges (`0.19–7.29 m` without E2s) caused upstream queues on feeder/internal lanes (`:311529278_2_0`, `:418171289_6_0`) to read as `0`; added bounded $60\text{ m}$ upstream BFS feeder sensing (`fallback_sensing_lanes_by_route`) and expired-Scramble yield logic (`max_fdw_clear_s = max(1.0, 8.0 - (Y + AR))` + handoff guard) in [base.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/base.py), [gw_rtos_controller.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/gw_rtos_controller.py), and [b4_greedy_18s.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b4_greedy_18s.py).
2. **`libsumo` Cross-Session Subscription Isolation:** Guarded pre-step E2/vehicle subscription reads before the first `simulationStep()` (`_has_stepped`) in [backend.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/backend.py) so `libsumo` and `traci` agree bit-for-bit at $t=0.0$ across sequential runs.
3. **`B1_FT` Cycle Conservation Under Wide-Junction `SafetyGuard` AR:** Preserved native coordinated cycles and `offset_s` phase progression in [b1_fixed_time.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/b1_fixed_time.py) via HCM minimum-recall on zero-demand approaches and Webster flow-to-green split conservation.
4. **MUTCD LPI Right-Turn Protection on Testbed A:** Held conflicting right turns `'r'` during concurrent `Walk` and released as `'g'` during `FDW` in [base.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/src/controllers/base.py), eliminating Striping LOS E pedestrian-vehicle bumper clips (`0` collisions across all 8 controllers).

---

## Milestones 1–2 Archive Summary

- **Milestone 2 ([test_networks.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_networks.py)):** `9/9` passed (`Testbed A` 4 TLS @ $300\text{ m}$ + 48 E2s; `Testbed B` Baguio CBD 6-TLS corridor + `-5.08%` grade + 52 clamped E2s; CRN calibration; strict `vClass="emergency"` red-light obedience; `0` collisions / `0` teleports).
- **Milestone 1 ([test_kernel.py](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/tests/test_kernel.py)):** `27/27` passed (`0` safety violations across $10,000$ adversarial ticks; `0.0259 ms` mean / `0.0932 ms` p99 pure-kernel step latency).

> [!IMPORTANT]
> **Milestone 3 Gate Pause:** Milestone 3 is complete and verified (`42/42` cumulative tests passing, `0` collisions, `0` safety violations, `< 2.1 ms` CPU/step across all controllers, and exact `traci == libsumo` parity). Please review this Walkthrough and confirm when you are ready to plan and proceed to **Milestone 4 (Pilot Calibration, FHWA Replication Sizing & Sensitivity Sweeps)**.

---

## Addendum (Pre-M4): R1 + R2 Kernel Refinements & Re-run of the M3 Testbed A Benchmark

### Diagnostic that motivated the refinements
In the original M3 run (`vc_082 / burst_3ev / ped_los_e / seed 42`), the GW_RTOS kernel CSV showed the EV ISR being **released while the EV was still upstream**. IRQs were re-derived statelessly from `d <= DD*` on every tick. Once the queue ahead of the EV began discharging, the E2 jam count `C` fell to 0 and `DD*` collapsed to `(Y + AR) * EVS` (about 94 m) while the EV was still about 180 m back. The forced post-ISR debt re-evaluation then switched the junction to the cross street. In addition, IRQs that arrived during a background yellow were held behind a full cross-street phase. Totals: 26 ISR episodes, 6 detours, and 132 s of ISR-to-EV-green time, against 137 s of total EV waiting time.

- **R1 (`fix(kernel)`):** IRQs are latched until stop-line clearance, as already specified by the formal-spec FSM. The latch is the union of all EVs that have entered DD*.
- **R2 (`fix(safety)`):** preemptive retarget at the clearance commit point. Y and AR are served in full first, and the change is shared by all preemptive controllers.

The `16,093 DEBT_RECOVERY` rows are a labelling semantic, not a fault. The mode is `DEBT_RECOVERY` whenever `beta > 0` and `max D_k > 0`, and alpha-age aging keeps `D_k > 0` on nearly every tick, including 3,293 rows before the first EV appears.

### Re-run (R1 + R2, batch engine, full raw logs in `results/m3_rerun/`)
Single paired seed, so this is **descriptive only, not inferential**. T_settle is recomputed against the same-seed B1_FT cross-street baseline. Flagged = SUMO teleports present: those runs are retained and reported, never dropped.

| Controller | Status | Teleports | EV Dur. (s) M3 → now | EV Wait (s) M3 → now | Civ. Wait Mean / p95 (s) | Ped. Wait (s) | Max Starv. (s) | T_settle vs B1 (s) | CO2 (kg) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `B1_FT` | ok | 0 | 347.33 → 347.33 | 141.33 → 141.33 | 133.65 / 395.0 | 35.51 | 86 | 0 | 3969.50 |
| `B2_ActEVP` | ok | 0 | 271.00 → 266.67 | 44.67 → 37.33 | 139.32 / 406.0 | 36.52 | 191 | 0 | 4071.68 |
| `B3_FullEVP` | flagged | 9 | 195.67 → 193.00 | 4.00 → 4.33 | 224.14 / 566.0 | 41.63 | 619 | 2843 (unsettled) | 5586.43 |
| `B4_Greedy18s` | flagged | 2 | 232.33 → 232.33 | 20.33 → 20.33 | 76.71 / 205.0 | 37.61 | 340 | 1 | 3012.65 |
| `B5_SDTLP` | flagged | 2 | 288.00 → 268.67 | 106.33 → 83.00 | 169.69 / 468.0 | 37.19 | 352 | 2803 (unsettled) | 4600.03 |
| **`GW_RTOS`** | ok | **0** | **264.00 → 239.00** | **45.67 → 20.00** | 76.84 / 201.0 | 39.87 | 195 | 4 | 3015.90 |
| `A1_NoDebt` (beta = 0) | flagged | 3 | 243.00 → 225.67 | 23.67 → 12.00 | 77.99 / 212.1 | 37.57 | 357 | 1 | 3042.73 |
| `A2_NoSpillback` | ok | 0 | 264.00 → 239.00 | 45.67 → 20.00 | 76.84 / 201.0 | 39.87 | 195 | 4 | 3015.90 |

**GW_RTOS kernel-CSV diagnostic after R1 + R2:**
- ISR episodes fell from 26 to 12, with **0 re-triggers** (within 10 s of a release) and **0 detours** (previously 6).
- IRQ latencies are now 2–20 s; the remaining latency is the legitimate G_min / FDW / Y / AR non-maskable commitment.

Observations (single seed; to be tested at the locked N in M5):
- **Reproducibility:** `B1_FT` (unaffected by R1/R2) and `B4_Greedy18s` (non-preemptive) reproduce M3 exactly, which confirms paired-CRN determinism through the new batch engine.
- **GW_RTOS vs A1_NoDebt:** A1 is still faster for the EV (225.67 s vs 239.00 s), but at the cost of 1.83× the maximum cross-street starvation (357 s vs 195 s) and 3 teleports. This is the designed debt-compensation trade-off; the size of the gap is exactly what the M4 beta sweep quantifies.
- **B5_SDTLP:** R2's shared commit-point retarget also reaches B5. Its EV time improved (288.00 → 268.67 s), but civilian wait (149.00 → 169.69 s), max starvation (173 → 352 s), and teleports (0 → 2) got worse, and T_settle no longer settles.
  - *Unverified cause:* B5 has no debt compensation, so faster preemption plausibly starves cross streets further.
  - Next check: compare B5's kernel CSVs from M3 and the re-run around each preemption.
- **GW_RTOS == A2_NoSpillback** at `vc_082`, as in M3: the spillback gate never reaches its occupancy threshold. A2 differentiation is expected under `vc_105`.

Verification after R1 + R2:
- `tests/test_kernel.py` 35/35
- `tests/test_controllers.py` 6/6
- `tests/test_networks.py` 9/9
- 0 collisions and 0 safety violations across all 8 controllers
- traci == libsumo parity
