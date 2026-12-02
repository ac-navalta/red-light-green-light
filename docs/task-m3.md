# GreenWave-RTOS Phase 2 Master Task List

## Milestone 1 — Formal Specification, Repo Scaffolding & Verified Core Kernel
- [x] **Environment & Dependency Setup**
  - [x] Create project virtual environment (`.venv` on Python 3.13) and `pyproject.toml` / `requirements.txt`
  - [x] Install & verify `eclipse-sumo`, `traci`, `libsumo`, `sumolib`, `numpy`, `scipy`, `pandas`, `statsmodels`, `matplotlib`, `pytest`
  - [x] Configure automatic `SUMO_HOME` resolution via `eclipse_sumo` package fallback
- [x] **Modular Repository Scaffolding**
  - [x] Scaffold `docs/`, `networks/`, `src/kernel/`, `src/controllers/`, `src/demand/`, `src/telemetry/`, `src/analysis/`, `scripts/`, `tests/`, `results/`, and `.gitignore`
- [x] **Formal Algorithmic Specification (`docs/formal_spec.md`)**
  - [x] Author publication-ready pseudocode for `Lookahead_Spillback_Monitor`, `MixedCriticality_EV_Arbiter`, `Safety_ContextSwitch_Guard`, and `DebtCompensated_DynamicGreedy_Step`
  - [x] Document complete junction controller & safety guard Finite-State Machine (FSM) transitions
  - [x] Write rigorous proof of Theorem 1 (Finite Cross-Street Starvation Upper Bound $m_{\max} < \infty$, including ceiling precondition $D_{\max} > \Delta M_{\max} / \beta$) and Theorem 2 ($\mathcal{O}(P^2)$ time & $\mathcal{O}(P)$ space complexity)
- [x] **Pure-Python GreenWave-RTOS Kernel (`src/kernel/`)**
  - [x] `src/kernel/schemas.py`: `@dataclass` state schemas (`EVInterruptRequest`, `ApproachTelemetry`, `PhaseState`, `DebtRegister`, `SafetyDecision`, `KernelStepOutput`, `KernelConfig`)
  - [x] `src/kernel/lookahead.py`: Pillar 1 HCM7 saturation-calibrated lookahead ($Q_{\text{len}}$, $ET_{\text{kin}}$, $ET_{\text{HCM}}$, $ET^*$, $DD^*$) + Downstream Spillback Gate (70%–80% E2 occupancy pre-flush cascade)
  - [x] `src/kernel/safety_guard.py`: Pillar 2 non-maskable ITE/NCHRP 812 guard ($G_{\min} = 7.0\text{ s}$, pedestrian clearance lock, grade-adjusted $Y$ and $AR$)
  - [x] `src/kernel/arbiter.py`: Pillar 3 Mixed-Criticality Multi-EV Arbiter (Tier-1 > Tier-2, EDF $ETA_e$, secondary successor-ISR lock, downstream priority-ceiling check)
  - [x] `src/kernel/debt_ledger.py`: Pillar 4 Green-Time Debt Ledger ($D_k \in [0, D_{\max}]$, truncation credit, skipped-epoch aging when $q_k > 0$, $M_k^{\text{eff}} = M_k - \beta D_k$, served-green amortization)
  - [x] `src/kernel/scheduler.py`: Pillar 5 $\mathcal{O}(P^2)$ compatibility matrix $A$, feasible set $F$, unified `GreenWaveKernel.step()` with `time.perf_counter()` profiling
- [x] **Milestone 1 Verification & Gate Audit (`tests/test_kernel.py`)**
  - [x] Verify HCM lookahead analytical table ($55.5\text{ m}$ at $C=0$ up to $498.8\text{ m}$ at $C=20$, within $\pm 0.2\text{ m}$)
  - [x] Verify grade-adjusted yellow ($3.00\text{ s}$ flat vs. $3.17\text{ s}$ at $-5\%$ grade, $40\text{ km/h}$) and all-red ($1.71\text{ s}$)
  - [x] Verify multi-EV arbiter conflict resolution, starvation bound $m_{\max}$ across $\beta \in \{0.25, 0.50, 1.00, 2.00, 4.00\}$, zero safety-guard bypasses, and $< 10\text{ ms}$ step latency
  - [x] Run `verify-milestone` M1 checklist, write Walkthrough artifact, and **pause for human approval**

---

## Milestone 2 — Dual SUMO Testbeds & Seeded Demand Generators
- [x] **Testbed A (`networks/testbed_a/`)**
  - [x] Build 4-intersection signalized arterial ($300\text{ m}$ spacing; dedicated L/S/R vehicular lanes + sidewalks & Striping crosswalks; 16 compatible movement routes/junction; explicit `--tls.allred.time`)
  - [x] Generate E2 lane-area detectors via `generateTLSE2Detectors.py`
- [x] **Testbed B (`networks/testbed_b/`)**
  - [x] Extract Baguio City CBD corridor (Naguilian Rd / Abanao-Magsaysay / Session Rd access) via `osmGet.py` + `netconvert` (`--osm.elevation`, `--sidewalks.guess`, `--crossings.guess`, `--tls.allred.time`)
  - [x] Audit/inject $-5\%$ longitudinal downhill grade on steep corridor approach and generate E2 detectors
- [x] **Seeded Paired-CRN Demand Generators (`src/demand/`)**
  - [x] Calibrated Krauss passenger cars, HBEFA4 emission classes, Striping pedestrians, and `vClass="emergency"` EVs **strictly without `device.bluelight`**
  - [x] Implement deterministic generators for $V/C \in \{0.40, 0.82, 1.05\}$, 3 EV profiles (Single EV, 3-EV 10-min burst, Simultaneous Conflicting Tier-1/Tier-2), and 2 pedestrian regimes (Moderate vs. Baguio LOS E $43\text{--}59\text{ ped/min}$)
- [x] **Milestone 2 Verification & Gate Audit (`tests/test_networks.py`)**
  - [x] Prove EVs halt at red traffic lights under `B1_FT` (`device.bluelight` absent; speedMode red-light check intact)
  - [x] Verify $4,200\text{ s}$ Fixed-Time sanity runs on both testbeds finish with `0` collisions and `0` teleports
  - [x] Run `verify-milestone` M2 checklist, update Walkthrough artifact, and **pause for human approval**

---

## Milestone 3 — Unified 8-Controller Suite & Automated Telemetry Logger
- [x] **Dual-Backend SUMO Adapter & Base Controller (`src/controllers/backend.py`, `base.py`)**
  - [x] Seamless `traci` (`sumo-gui`) vs. `libsumo` (`USE_LIBSUMO=1`) adapter with TraCI subscriptions and strict Python native type casting
  - [x] Shared detector ingestion + mandatory routing of all phase transitions through `SafetyGuard`
- [x] **8 Controller Implementations (`src/controllers/`)**
  - [x] `B1_FT`: Fixed-Time Coordinated Control
  - [x] `B2_ActEVP`: Actuated Local Preemption + Nelson & Bullock smooth ($+20\% / -17\%$ cycle) recovery
  - [x] `B3_FullEVP`: Full-Corridor Green-Wave Preemption
  - [x] `B4_Greedy18s`: Sun et al. (2024) $18\text{ s}$ dynamic greedy ($M_j = C_j - R_j$, tie-breaker $\epsilon_n$, binary $P_i$)
  - [x] `B5_SDTLP`: Bagheri et al. (2024) kinematic $DD$, $>70\%$ density pre-trigger (next 2 TLs), TraCI `changeLane` V2V lane-clearing, phase-sync recovery without debt
  - [x] `GW_RTOS`: Full 5-pillar proposed algorithm
  - [x] `A1_NoDebt`: Ablation ($\beta = 0.0$)
  - [x] `A2_NoSpillback`: Ablation (Downstream Spillback Gate disabled)
- [x] **Telemetry & XML Parsers (`src/telemetry/`)**
  - [x] Per-step Kernel Telemetry CSV logger + synchronized SUMO XML parsers (`tripinfo` with unfinished trips, `personinfo`, `queue`, `emission`, `statistic`) with $600\text{ s}$ warm-up truncation and $T_{\text{settle}}$ calculation
- [x] **Milestone 3 Verification & Gate Audit (`tests/test_controllers.py`)**
  - [x] Verify all 8 controllers complete paired $4,200\text{ s}$ runs with `0` safety violations, `0` collisions, and `traci` == `libsumo` parity
  - [x] Run `verify-milestone` M3 checklist, update Walkthrough artifact, and **pause for human approval**

---

## Milestone 4 — Pilot Calibration, FHWA Replication Sizing & Sensitivity Sweeps
- [ ] **4-Seed Pilot Batch & FHWA Replication Sizing (`scripts/run_pilot.py`)**
  - [ ] Run 4 paired pilot seeds per scenario, compute empirical CV across primary KPIs, and lock $N = \max(30, \lceil (3.182 \cdot s / (0.05 \cdot \bar{x}))^2 \rceil)$
- [ ] **Sensitivity Sweeps (`scripts/run_sensitivity.py`)**
  - [ ] Sweep $\beta \in \{0.25, 0.50, 1.00, 2.00, 4.00\}$ and select optimal operating $\beta \in [0.50, 2.00]$
  - [ ] Sweep $\tau_{\text{V2X}} \in \{0, 100, 250, 500\}\text{ ms}$, V2X penetration $\in \{25\%, 50\%, 75\%, 100\%\}$ (E2 fallback), and `step-length` $\in \{0.5\text{ s}, 1.0\text{ s}\}$
- [ ] **Milestone 4 Verification & Gate Audit**
  - [ ] Run `verify-milestone` M4 checklist, update Walkthrough artifact, and **pause for human approval**

---

## Milestone 5 — Full Paired-Seed Factorial Execution & Statistical Analysis Pipeline
- [ ] **Resumable Multiprocessing Batch Runner (`scripts/run_factorial.py`)**
  - [ ] Execute locked $N$ paired seeds across all 8 controllers and factorial scenarios on both testbeds via `libsumo` worker pool with crash-safe manifest checkpointing and integrity auditing
- [ ] **Statistical Analysis & Pareto Visualization (`src/analysis/stats_pipeline.py`, `pareto_plots.py`)**
  - [ ] Descriptive + 95th-percentile tail summaries, Shapiro-Wilk normality tests, paired/Welch $t$-tests vs. Friedman/Kruskal-Wallis + Holm-adjusted Wilcoxon signed-rank tests, Cliff's $\delta$ effect sizes, causal ablation deltas, and Pareto frontier SVG/PNG plots answering RQ1–RQ5
- [ ] **Milestone 5 Verification & Gate Audit**
  - [ ] Run `verify-milestone` M5 checklist, produce final Walkthrough artifact, and **pause for final thesis sign-off**
