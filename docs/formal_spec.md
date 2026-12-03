# GreenWave-RTOS: Formal Algorithmic Specification, Finite-State Semantics & Theoretical Guarantees

> **Reference Companion:** [docs/research-blueprint.md](file:///c:/Users/MY%20PC/Documents/yesUCan/SY%202026-2027/2627-1T/CCS6/red-light-green-light/docs/research-blueprint.md)  
> **Scope:** Complete mathematical definitions, finite-state machine (FSM) transition semantics, publication-ready pseudocode for the four core edge routines, finite cross-street starvation proof ($m_{\max} < \infty$), and deterministic $\mathcal{O}(P^2)$ edge complexity proof.

---

## 1. System Model & Nomenclature

Consider a signalized arterial network $\mathcal{G} = (\mathcal{J}, \mathcal{L})$ where each signalized junction $j \in \mathcal{J}$ controls a finite set of signalized vehicular/pedestrian movement routes $\mathcal{P}_j = \{1, 2, \dots, P\}$ ($P = 16$ on a canonical 4-leg intersection with dedicated Left, Through, Right vehicular lanes and 4 signalized crosswalks). Non-conflicting movements are encoded by a symmetric binary compatibility matrix $A \in \{0, 1\}^{P \times P}$ where $A_{u, v} = 1$ iff movements $u$ and $v$ may safely receive simultaneous green indications, and $A_{u, u} = 1$. A valid signal phase $\Phi \subseteq \mathcal{P}_j$ is a maximal clique (or legal NEMA dual-ring / multi-movement combination) satisfying $\forall u, v \in \Phi,\, A_{u, v} = 1$.

| Symbol | Domain / Default | Physical / Algorithmic Interpretation |
| :--- | :--- | :--- |
| $\Delta t$ | $\{0.5, 1.0\}\text{ s}$ | Discrete controller execution tick duration |
| $P$ | $\mathbb{Z}^+$ ($16$) | Number of controlled movement routes at junction $j$ |
| $Q_r(t)$ | $\mathbb{Z}_{\ge 0}$ | Upstream halted/approaching vehicle queue count on route $r$ (written $C$ in Pillar 1 lookahead) |
| $C_r(t), R_r(t)$ | $\mathbb{R}_{\ge 0}$ | Sun et al. (2024) movement Cost ($C_r$, downstream congestion/switching cost) and Reward ($R_r$, upstream queue demand) |
| $M_r(t)$ | $\mathbb{R}$ | Sun et al. (2024) base greedy loss: $M_r(t) = C_r(t) - R_r(t)$ (lower loss $\implies$ higher priority) |
| $L_{\text{veh}}, MG$ | $5.0\text{ m}, 2.5\text{ m}$ | Calibrated passenger-car physical length and standstill minimum gap |
| $S_{\text{kin}}$ | $6.0\text{ m/s}$ | Optimistic kinematic queue discharge wave speed (Bagheri et al., 2024) |
| $s_0, h_s, l_1$ | $1900\text{ pc/h/ln}, 1.8947\text{ s}, 2.0\text{ s}$ | HCM 7th Ed. base saturation flow rate, saturation headway ($3600 / 1900$), and start-up lost time |
| $r_{cs}$ | $Y + AR\text{ (s)}$ | Context-switch clearance overhead (Yellow + All-Red) |
| $\tau_{\text{V2X}}$ | $[0, 0.5]\text{ s}$ | End-to-end V2X communication + edge processing latency |
| $\theta_{\text{spill}}, \theta_{\text{lock}}$ | $0.75, 0.90$ | Downstream **spatial jam ratio** $\rho_{j+1}$ threshold for cascaded pre-flush IRQ ($\theta_{\text{spill}}$, blueprint band $[0.70, 0.80]$) and Priority-Ceiling release hold ($\theta_{\text{lock}}$) |
| $G_{\min}$ | $7.0\text{ s}$ | Driver-expectancy mandatory minimum green interval (ITE / NCHRP 812) |
| $t_r, a, g, G_{\text{grade}}$ | $1.0\text{ s}, 3.05\text{ m/s}^2, 9.81\text{ m/s}^2, \mathbb{R}$ | Perception-reaction time, comfortable deceleration, gravitational acceleration, and approach decimal grade ($-0.05$ for $-5\%$ downhill) |
| $W$ | $\mathbb{R}^+$ ($14.0\text{ m}$) | Curb-to-curb conflict-zone crossing width |
| $c_e \in \{1, 2\}$ | $1$: Life-Safety, $2$: Secondary | Mixed-criticality EV priority tier ($c_e = 1$ strictly outranks $c_e = 2$) |
| $D_k(t) \in [0, D_{\max}]$ | $[0, 240.0]\text{ s}$ | Per-phase / per-movement Green-Time Debt Register |
| $\beta, \alpha_{\text{age}}, \gamma$ | $\mathbb{R}_{\ge 0}, 1.0, 1.0$ | Debt-to-loss gain ($\beta$), skipped-epoch aging rate ($\alpha_{\text{age}}$), and served-green amortization rate ($\gamma$) |
| $Q_{\text{avg}}$ | $18.0\text{ s}$ | Nominal greedy polling epoch duration (Sun et al., 2024) |

> [!NOTE]
> **Notation Alignment with Sun et al. (2024, *PLOS ONE* e0298417) & Blueprint §2.1 / §2.4:**
> In Pillar 1 (Bagheri et al., 2024 / HCM7 lookahead), $C \in \mathbb{Z}_{\ge 0}$ denotes the integer count of queued vehicles ahead of the approaching EV. In Pillar 4 (Sun et al., 2024 improved dynamic greedy scheduling), $C_k(t) \ge 0$ denotes the movement **Cost** model (capturing downstream receiving congestion / spillback penalty) and $R_k(t) \ge 0$ denotes the movement **Reward** function (capturing upstream waiting queue demand). Minimizing base greedy loss $M_k(t) = C_k(t) - R_k(t)$ prioritizes movements with high upstream reward $R_k$ and low downstream cost $C_k$, and subtracting the debt boost $\beta D_k(t)$ yields $M_k^{\text{eff}}(t) = M_k(t) - \beta D_k(t) = C_k(t) - (R_k(t) + \beta D_k(t))$, monotonically elevating starved cross-street movements.

---

## 2. Hierarchical Finite-State Machine (FSM) Semantics

GreenWave-RTOS decomposes junction control into two orthogonal, Composed Finite-State Machines:
1. **Macro-Mode Kernel Scheduler FSM ($\mathcal{M}_{\text{sched}}$):** Governs policy selection (`NORMAL_GREEDY`, `PRE_FLUSH_IRQ`, `EV_PREEMPT_ISR`, `DEBT_RECOVERY`).
2. **Non-Maskable Safety Guard Sub-Automaton ($\mathcal{M}_{\text{safe}}$):** Acts as a hardware-like interlock between *any* policy's requested target phase $\Phi_{\text{req}}$ and the physical signal heads $\Phi_{\text{hw}}$. No transition in $\mathcal{M}_{\text{sched}}$ can bypass $\mathcal{M}_{\text{safe}}$.

### 2.1 Macro-Mode Scheduler & Safety Sub-Automaton Diagram

```mermaid
stateDiagram-v2
    [*] --> NORMAL_GREEDY

    state "Macro-Mode Policy FSM (M_sched)" as Macro {
        NORMAL_GREEDY --> PRE_FLUSH_IRQ : Downstream Spillback Gate\n(rho_{j+1} >= theta_spill)
        NORMAL_GREEDY --> EV_PREEMPT_ISR : Local EV enters DD*
        PRE_FLUSH_IRQ --> EV_PREEMPT_ISR : Local EV enters DD*
        PRE_FLUSH_IRQ --> DEBT_RECOVERY : Downstream occ < theta_clear &\nNo active EV, max(D_k) > 0
        PRE_FLUSH_IRQ --> NORMAL_GREEDY : Downstream occ < theta_clear &\nmax(D_k) == 0
        EV_PREEMPT_ISR --> EV_PREEMPT_ISR : Successor EV ISR locked\n(Multi-EV Arbiter queue non-empty)
        EV_PREEMPT_ISR --> DEBT_RECOVERY : All EVs cleared stop-line &\nmax(D_k) > 0
        EV_PREEMPT_ISR --> NORMAL_GREEDY : All EVs cleared stop-line &\nmax(D_k) == 0
        DEBT_RECOVERY --> EV_PREEMPT_ISR : New EV enters DD*
        DEBT_RECOVERY --> PRE_FLUSH_IRQ : Upstream cascade request
        DEBT_RECOVERY --> NORMAL_GREEDY : All D_k == 0
    }

    state "Non-Maskable Safety Guard FSM (M_safe)" as Safe {
        GREEN_PROTECTED --> GREEN_CLEARABLE : elapsed_green >= G_min (7.0s) &\n!ped_clearance_active
        GREEN_CLEARABLE --> GREEN_PROTECTED : Ped walk/clearance activated
        GREEN_CLEARABLE --> YELLOW_CHANGE : target_phase != active_phase
        YELLOW_CHANGE --> ALL_RED_CLEARANCE : elapsed_yellow >= Y(v, grade)
        ALL_RED_CLEARANCE --> GREEN_PROTECTED : elapsed_allred >= AR(v, W)\n[R2: latched := req if preemptive; commit active_phase := latched_target]
    }
```

### 2.2 Formal Transition Table for $\mathcal{M}_{\text{safe}}$

| Current Guard State | Guard Condition $\mathcal{G}$ | Next Guard State | Output Signal Action & Side Effects |
| :--- | :--- | :--- | :--- |
| `GREEN_PROTECTED` | $g_{\text{elap}} < G_{\min} \lor \text{ped\_active}$ | `GREEN_PROTECTED` | Hold $\Phi_{\text{active}}$ green; queue any $\Phi_{\text{req}} \neq \Phi_{\text{active}}$ as pending; $g_{\text{elap}} \leftarrow g_{\text{elap}} + \Delta t$ |
| `GREEN_PROTECTED` | $g_{\text{elap}} \ge G_{\min} \land \neg\text{ped\_active} \land \Phi_{\text{req}} = \Phi_{\text{active}}$ | `GREEN_CLEARABLE` | Hold $\Phi_{\text{active}}$ green; $g_{\text{elap}} \leftarrow g_{\text{elap}} + \Delta t$ |
| `GREEN_PROTECTED` | $g_{\text{elap}} \ge G_{\min} \land \neg\text{ped\_active} \land \Phi_{\text{req}} \neq \Phi_{\text{active}}$ | `YELLOW_CHANGE` | Latch $\Phi_{\text{latched}} \leftarrow \Phi_{\text{req}}$; compute $Y^*, AR^*$; emit Yellow on terminating movements; $y_{\text{elap}} \leftarrow 0$ |
| `GREEN_CLEARABLE` | $\Phi_{\text{req}} = \Phi_{\text{active}} \land \neg\text{ped\_active}$ | `GREEN_CLEARABLE` | Hold $\Phi_{\text{active}}$ green; $g_{\text{elap}} \leftarrow g_{\text{elap}} + \Delta t$ |
| `GREEN_CLEARABLE` | $\text{ped\_active}$ | `GREEN_PROTECTED` | Protect active pedestrian clearance until completion |
| `GREEN_CLEARABLE` | $\Phi_{\text{req}} \neq \Phi_{\text{active}} \land \neg\text{ped\_active}$ | `YELLOW_CHANGE` | Latch $\Phi_{\text{latched}} \leftarrow \Phi_{\text{req}}$; compute $Y^*, AR^*$; emit Yellow; $y_{\text{elap}} \leftarrow 0$ |
| `YELLOW_CHANGE` | $y_{\text{elap}} + \Delta t < Y^*$ | `YELLOW_CHANGE` | Maintain Yellow (ignore new $\Phi_{\text{req}}$ changes until clearance completes); $y_{\text{elap}} \leftarrow y_{\text{elap}} + \Delta t$ |
| `YELLOW_CHANGE` | $y_{\text{elap}} + \Delta t \ge Y^*$ | `ALL_RED_CLEARANCE` | Emit All-Red across junction; $ar_{\text{elap}} \leftarrow 0$ |
| `ALL_RED_CLEARANCE` | $ar_{\text{elap}} + \Delta t < AR^*$ | `ALL_RED_CLEARANCE` | Maintain All-Red; $ar_{\text{elap}} \leftarrow ar_{\text{elap}} + \Delta t$ |
| `ALL_RED_CLEARANCE` | $ar_{\text{elap}} + \Delta t \ge AR^*$ | `GREEN_PROTECTED` | **(R2)** If a preemptive IRQ is active, $\Phi_{\text{latched}} \leftarrow \Phi_{\text{req}}$. Then commit $\Phi_{\text{active}} \leftarrow \Phi_{\text{latched}}$; emit Green; $g_{\text{elap}} \leftarrow 0$ |

**R2: Preemptive Commit-Point Retarget.** New requests are still ignored during `YELLOW_CHANGE` and `ALL_RED_CLEARANCE`, so neither interval can be shortened or redirected mid-flight. Only at the instant the full $Y^*$ and $AR^*$ have been served, and only for a preemptive request (EV ISR or spillback pre-flush), does the guard commit the currently requested phase instead of the target latched earlier by background greedy scheduling. All four invariants are preserved:
1. The new green starts in `GREEN_PROTECTED` with a fresh $G_{\min}$.
2. The abandoned target never displayed WALK, so no pedestrian clearance is interrupted.
3. $Y^*$ was served in full.
4. $AR^*$ was served in full.

This matches MUTCD 4D.27: the transition into preemption completes the change and clearance intervals without shortening them, then serves the preempt phase, which may be the phase that just terminated. Without R2, an ISR that arrives 1–2 s after the greedy scheduler has started a yellow toward the cross street must wait a complete cross-street phase ($G_{\min}$ + pedestrian clearance + $Y + AR$; about 15–25 s on Testbed A). With R2 the extra delay is only the $Y + AR$ already in progress. Because `SafetyGuard` is shared, R2 applies equally to every preemptive controller (`B2_ActEVP`, `B3_FullEVP`, `B5_SDTLP`, `GW_RTOS`, `A1_NoDebt`, `A2_NoSpillback`).

---

## 3. Core Routine Specifications & Pseudocode

### 3.1 Routine 1: `Lookahead_Spillback_Monitor` (Pillar 1)

#### Mathematical Formulation
Given $C \in \mathbb{Z}_{\ge 0}$ queued/halted vehicles on the EV's approaching movement at junction $j$, context-switch clearance overhead $r_{cs} = Y + AR$, EV approach speed $EVS$ ($\text{m/s}$), and V2X latency $\tau_{\text{V2X}}$ ($\text{s}$):

$$Q_{\text{len}}(C) = \max\!\big(0,\; C \cdot L_{\text{veh}} + \max(0, C - 1) \cdot MG\big)$$

$$ET_{\text{kin}}(C) = \begin{cases} \dfrac{Q_{\text{len}}(C)}{S_{\text{kin}}} + r_{cs}, & C > 0 \\ r_{cs}, & C = 0 \end{cases}, \qquad ET_{\text{HCM}}(C) = \begin{cases} l_1 + C \cdot \dfrac{3600}{s_0} + r_{cs}, & C > 0 \\ r_{cs}, & C = 0 \end{cases}$$

$$ET^*(C) = \max\!\big(ET_{\text{kin}}(C),\; ET_{\text{HCM}}(C)\big), \qquad DD^*(C) = ET^*(C) \cdot EVS + \tau_{\text{V2X}} \cdot EVS$$

#### Pseudocode
```text
ALGORITHM 1: Lookahead_Spillback_Monitor
INPUT:
    ev_list          : Active EVs approaching junction j, each e = (id, route_r, d_stop, evs, tier, next_j)
    queue_counts[1..P]: Detected upstream queue counts C_r (from V2X + fixed E2 fallback)
    down_occ[1..P]   : Downstream receiving-link spatial jam ratios rho_{j+1} in [0.0, 1.0]
                       (E2 jamLengthMeters / detector length; lane fallback without E2)
    r_cs             : Worst-case context-switch clearance Y + AR at junction j (seconds)
    latched_j        : Persistent set of EV IDs whose IRQ at junction j is latched (R1)
    cfg              : KernelConfig (L_veh=5.0, MG=2.5, S_kin=6.0, l_1=2.0, s_0=1900, tau_V2X, theta_spill)
OUTPUT:
    local_irqs       : List of EVInterruptRequest triggered or latched at junction j
    cascade_irqs     : Map {junction_{j+1} -> PreFlushRequest} for downstream spillback relief

0:  // R1 stop-line latch: prune EVs that cleared the stop line (d_stop < 0) or are no longer reported
0a: latched_j <- latched_j INTERSECT {e.id FOR e IN ev_list WHERE e.d_stop >= 0}
1:  local_irqs <- []
2:  cascade_irqs <- {}
3:  FOR EACH e IN ev_list DO
4:      C <- queue_counts[e.route_r]
5:      IF C > 0 THEN
6:          Q_len <- C * cfg.L_veh + max(0, C - 1) * cfg.MG
7:          ET_kin <- (Q_len / cfg.S_kin) + r_cs
8:          ET_HCM <- cfg.l_1 + C * (3600.0 / cfg.s_0) + r_cs
9:      ELSE
10:         Q_len <- 0.0
11:         ET_kin <- r_cs
12:         ET_HCM <- r_cs
13:     END IF
14:     ET_star <- max(ET_kin, ET_HCM)
15:     v_eff <- max(e.evs, cfg.min_ev_speed_floor)
16:     DD_star <- ET_star * v_eff + cfg.tau_V2X * v_eff
17:     IF e.d_stop >= 0 AND (e.d_stop <= DD_star OR e.id IN latched_j) THEN
18:         eta_stop <- e.d_stop / v_eff
19:         occ_next <- down_occ[e.route_r]
20:         is_locked <- (cfg.enable_spillback_gate AND occ_next >= cfg.theta_lock)
21:         APPEND EVInterruptRequest(e.id, e.route_r, e.tier, eta_stop, DD_star, is_locked) TO local_irqs
22:         IF cfg.enable_spillback_gate AND e.next_j != NULL AND occ_next >= cfg.theta_spill THEN
23:             cascade_irqs[e.next_j] <- PreFlushRequest(target_junction=e.next_j,
24:                                                       congested_link_occ=occ_next,
25:                                                       source_ev_id=e.id,
26:                                                       tier=e.tier)
27:         END IF
28:     END IF
29: END FOR
29a: latched_j <- latched_j UNION {req.ev_id FOR req IN local_irqs}
30: RETURN (local_irqs, cascade_irqs)
```

**Pillar 3 signal: spatial jam ratio $\rho_{j+1}$ (M4 fix).** `down_occ` is the queue-storage fraction of the receiving link, not SUMO's raw E2 occupancy. Raw E2 occupancy is the share of the detector covered by vehicle *bodies*. A fully standing queue of passenger cars ($L_{\text{veh}} = 5.0\text{ m}$, $MG = 2.5\text{ m}$) therefore saturates at $L_{\text{veh}} / (L_{\text{veh}} + MG) = 5.0 / 7.5 = 0.667$; an all-EV queue reaches $6.5 / 9.0 = 0.722$. Both are below $\theta_{\text{spill}} = 0.75$ and $\theta_{\text{lock}} = 0.90$. Before the fix the gate could not fire, and the M4 pilot showed `A2_NoSpillback` producing identical KPIs to `GW_RTOS` in all 144 scenario-seed pairs, with 0 cascades and 0 `PRE_FLUSH_IRQ` ticks. The kernel now uses

$$\rho_{j+1} = \max_{d \in E2(j+1)} \min\!\left(1, \frac{\text{jamLengthMeters}_d}{\text{length}_d}\right),$$

which reaches $1.0$ when the detector is fully stored and matches the RQ3 spillback-rate definition (queue length $/$ lane length). On receiving links without an E2 detector (Testbed B micro-links), $\rho_{j+1} = \max_{\ell} \min\big(1, \sum_{v \in \text{halted}(\ell)} (L_v + MG_v) / \text{len}_\ell\big)$ over the receiving lanes $\ell$. Here "halted" means below SUMO's $5\text{ km/h}$ jam threshold. **Shared sensing fix (fairness).** The `B5_SDTLP` baseline's downstream-density pre-trigger (Bagheri et al., 2024: pre-trigger the next two junctions when density $> 70\%$) had the same defect, because $0.70 > 0.667$. It now reads the same $\rho_{j+1}$ signal, including the lane fallback, so neither controller is limited by the raw-occupancy ceiling. Raw E2 occupancy is still recorded as `downstream_occupancy` for reference, and no controller decision reads it. The thresholds are unchanged: $\theta_{\text{spill}} = 0.75$, $\theta_{\text{lock}} = 0.90$, and B5's $0.70$.

On Testbed A's regular $300\text{ m}$ spacing, an EV whose receiving link is stored ($\rho \ge 0.75$) is already inside $DD^*$ of junction $j+1$, so the cascade arrives while $j+1$ is in `EV_PREEMPT_ISR` and the EV ISR takes precedence (Section 2 priority order). `PRE_FLUSH_IRQ` therefore activates mainly on Testbed B's irregular link lengths. M4 Option-2 probe, `vc_105`, seeds 1001–1004: 64 cascades in 6 of 16 runs; `PRE_FLUSH_IRQ` in 2 of 8 Testbed B runs and 0 of 8 Testbed A runs.

**R1 — Edge-Triggered, Level-Held IRQ (stop-line latch).** `DD*` is an *edge trigger*: it decides **when** an EV's IRQ is raised. Once raised, the IRQ is *level-held* until the EV clears the stop line ($d_{\text{stop}} < 0$) or is no longer reported for junction $j$, matching the FSM transition `EV_PREEMPT_ISR → DEBT_RECOVERY / NORMAL_GREEDY : All EVs cleared stop-line` (Section 2) and the successor-ISR lock (Routine 2, Rule 3). Without the latch, $C$ (the E2 jam count) drops to $0$ as soon as the queue ahead of the EV starts discharging. $DD^*$ then collapses to $r_{cs} \cdot EVS$ (about $94\text{ m}$ on Testbed A) while the EV is still behind the moving platoon, and the ISR is released prematurely. The post-ISR debt re-evaluation can then divert the junction to the cross street and force the re-triggered ISR to wait a full $G_{\min}$ + pedestrian clearance + $Y + AR$ cycle (M3 diagnostic, Testbed A `vc_082/burst_3ev/ped_los_e/seed 42`). `latched_j` is the **union** of every EV that has entered $DD^*$ at $j$, not only the arbiter winner, so a preempted Tier-2 EV remains latched as the successor ISR. The latch adds $\mathcal{O}(K_{\text{EV}})$ set operations per step and leaves Theorem 2 unchanged.

**Latency compensation $\Delta_{\text{comm}}$ (RQ4).** Write $DD^* = ET^* \cdot EVS + \Delta_{\text{comm}}$. The compensated kernel (default) uses $\Delta_{\text{comm}} = \tau_{\text{V2X}} \cdot EVS$; the uncompensated control uses $\Delta_{\text{comm}} = 0$ (`latency_compensation = False`). A BSM received $\tau_{\text{V2X}}$ late reports the EV about $\tau_{\text{V2X}} \cdot v$ farther upstream. With $v \ge EVS$, the compensated trigger therefore fires at the same true distance as with $\tau_{\text{V2X}} = 0$, while the uncompensated trigger fires $\tau_{\text{V2X}} \cdot v$ late. At $\Delta t = 1.0\text{ s}$, sub-tick latencies enter only as this continuous position offset. At $\Delta t = 0.5\text{ s}$, $\tau_{\text{V2X}} = 500\text{ ms}$ is a whole-tick FIFO delay of the entire EV state, including presence and stop-line clearance.

**Queue sensing $C_r$ (RQ4 penetration).**
- `e2` (default, M1–M3): fixed E2 jam/halting counts.
- `fusion`: a near-stopbar fixed zone (default $80\text{ m}$) counts every halted vehicle; upstream of the zone, only halted connected vehicles (BSM) are counted, at penetration $p$.
- `v2x_only`: only halted connected vehicles are counted.

Connected-vehicle membership is a deterministic per-seed hash, so it is identical across controllers (paired CRN).

---

### 3.2 Routine 2: `MixedCriticality_EV_Arbiter` (Pillar 3)

#### Conflict Resolution Rules
When $|I_{\text{active}}| \ge 2$ conflicting EV interrupts arrive simultaneously at junction $j$:
1. **Key 1 — Criticality Tier ($c_e \in \{1, 2\}$):** Life-Safety Tier 1 ($c_e = 1$, e.g., cardiac ICU ambulance / active structure fire apparatus) strictly preempts Secondary Tier 2 ($c_e = 2$, e.g., non-life-threatening patient transport / support unit).
2. **Key 2 — Earliest Deadline First ($ETA_e$):** Within identical tiers, select minimum $ETA_e = d_e / \max(v_e, v_{\min})$ (deterministic tie-break by lexicographic `ev_id`).
3. **Persistent Successor-ISR Lock:** Any unserved competing EV $e' \neq e^*$ is inserted into `successor_isr_queue` so that the instant $e^*$ clears the stop-line ($d_{e^*} < 0$ or exits incoming edge), $\mathcal{M}_{\text{sched}}$ transitions directly `EV_PREEMPT_ISR` $\to$ `EV_PREEMPT_ISR` for $e'$ without reverting to background traffic polling.
4. **Key 3 — Non-Blocking Priority Ceiling:** If the winning EV's receiving link $j+1$ is completely gridlocked ($\rho_{j+1} \ge \theta_{\text{lock}} = 0.90$) **and** an unblocked compatible flushing or alternative EV phase exists while junction $j+1$ executes `PRE_FLUSH_IRQ`, the arbiter momentarily yields to avoid trapping the EV inside the intersection box.

#### Pseudocode
```text
ALGORITHM 2: MixedCriticality_EV_Arbiter
INPUT:
    local_irqs          : Active EVInterruptRequests at junction j at step t
    successor_isr_queue : Persistent set/queue of previously preempted EV IDs still approaching j
    compatibility_A     : Binary matrix A[1..P][1..P]
OUTPUT:
    winner_irq          : Selected primary EVInterruptRequest (or NULL)
    bundled_routes      : Compatible EV routes served concurrently with winner_irq
    updated_queue       : Updated successor_isr_queue (retaining all unserved approaching EVs)

1:  IF local_irqs IS EMPTY THEN
2:      RETURN (NULL, {}, {})
3:  END IF
4:  // Partition into non-gridlocked vs. downstream-locked candidates (Key 3 Priority Ceiling)
5:  unblocked <- [req FOR req IN local_irqs WHERE req.is_locked == FALSE]
6:  candidates <- unblocked IF unblocked IS NOT EMPTY ELSE local_irqs
7:  // Sort deterministically by (Key 1: tier ASC, Key 2: eta_stop ASC, Tie-Break: ev_id ASC)
8:  SORT candidates BY key = (req.tier, req.eta_stop, req.ev_id)
9:  winner_irq <- candidates[0]
10: bundled_routes <- {winner_irq.route_r}
11: // Co-schedule any other active EV whose movement is mutually compatible with bundled_routes
12: FOR EACH req IN candidates[1..] DO
13:     IF FOR ALL u IN bundled_routes: compatibility_A[u][req.route_r] == 1 THEN
14:         bundled_routes <- bundled_routes UNION {req.route_r}
15:     END IF
16: END FOR
17: // Lock all remaining unserved EVs as immediate successor ISRs (never demote to polling)
18: updated_queue <- {req.ev_id FOR req IN local_irqs WHERE req.route_r NOT IN bundled_routes}
19: RETURN (winner_irq, bundled_routes, updated_queue)
```

---

### 3.3 Routine 3: `Safety_ContextSwitch_Guard` (Pillar 2)

#### Grade-Adjusted ITE / NCHRP 812 Equations
For approach design/85th-percentile speed $v$ ($\text{m/s}$), longitudinal approach grade $G_{\text{grade}}$ (decimal, negative downhill), conflict-zone width $W$ ($\text{m}$), and design vehicle length $L_{\text{veh}}$ ($\text{m}$):

$$Y(v, G_{\text{grade}}) = \min\!\left(6.0,\; \max\!\left(3.0,\; t_r + \frac{v}{2\,(a + g \cdot G_{\text{grade}})}\right)\right)$$

$$AR(v, W) = \min\!\left(6.0,\; \max\!\left(1.0,\; \frac{W + L_{\text{veh}}}{v}\right)\right)$$

#### Analytical Calibration Benchmark Table
| Speed ($\text{km/h}$) | Speed $v$ ($\text{m/s}$) | Grade $G_{\text{grade}}$ | Raw $Y$ ($\text{s}$) | Enforced $Y$ ($\text{s}$) | Enforced $AR$ ($\text{s}$, $W=14\text{ m}$) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| $30$ | $8.333$ | $0\%$ ($0.00$) | $2.366$ | **$3.00$** | **$2.28$** |
| $40$ | $11.111$ | $0\%$ ($0.00$) | $2.821$ | **$3.00$** | **$1.71$** |
| $40$ | $11.111$ | $-5\%$ ($-0.05$) | $3.171$ | **$3.17$** | **$1.71$** |
| $50$ | $13.889$ | $0\%$ ($0.00$) | $3.277$ | **$3.28$** | **$1.37$** |
| $50$ | $13.889$ | $-5\%$ ($-0.05$) | $3.713$ | **$3.71$** | **$1.37$** |

#### Pseudocode
```text
ALGORITHM 3: Safety_ContextSwitch_Guard
INPUT:
    guard_state      : Current GuardState in {GREEN_PROTECTED, GREEN_CLEARABLE, YELLOW_CHANGE, ALL_RED_CLEARANCE}
    active_phase     : Currently active hardware phase ID
    requested_phase  : Desired target phase ID from scheduler or EV ISR
    dt               : Simulation step length (seconds)
    ped_active       : Boolean TRUE iff an active pedestrian walk/flashing-don't-walk interval is running
    v_approach       : Speed (m/s) of terminating green approach
    grade_approach   : Decimal longitudinal grade of terminating green approach
    width_m          : Intersection crossing width W (m)
    cfg              : KernelConfig (G_min=7.0, t_r=1.0, a=3.05, g=9.81, L_veh=5.0)
OUTPUT:
    hw_signal_state  : Tuple (emitted_phase_id, indication in {GREEN, YELLOW, ALL_RED}, switched_now)

1:  EPS <- 1e-9
2:  IF guard_state IN {GREEN_PROTECTED, GREEN_CLEARABLE} THEN
3:      // Check if minimum green and pedestrian clearance invariants are satisfied
4:      can_terminate <- (elapsed_green >= cfg.G_min - EPS) AND (NOT ped_active)
5:      IF requested_phase == active_phase OR NOT can_terminate THEN
6:          guard_state <- GREEN_CLEARABLE IF can_terminate ELSE GREEN_PROTECTED
7:          elapsed_green <- elapsed_green + dt
8:          RETURN (active_phase, GREEN, FALSE)
9:      ELSE
10:         // Initiate non-maskable clearance sequence; record truncated green if in polling quantum
11:         latched_target <- requested_phase
12:         eff_decel <- max(0.5, cfg.a + cfg.g * grade_approach)
13:         Y_req <- clamp(cfg.t_r + v_approach / (2.0 * eff_decel), 3.0, 6.0)
14:         AR_req <- clamp((width_m + cfg.L_veh) / max(v_approach, 1.0), 1.0, 6.0)
15:         guard_state <- YELLOW_CHANGE
16:         elapsed_yellow <- dt
17:         IF elapsed_yellow >= Y_req - EPS THEN
18:             guard_state <- ALL_RED_CLEARANCE
19:             elapsed_allred <- 0.0
20:         END IF
21:         RETURN (active_phase, YELLOW, FALSE)
22:     END IF
23: ELSE IF guard_state == YELLOW_CHANGE THEN
24:     elapsed_yellow <- elapsed_yellow + dt
25:     IF elapsed_yellow >= Y_req - EPS THEN
26:         guard_state <- ALL_RED_CLEARANCE
27:         elapsed_allred <- 0.0
28:     END IF
29:     RETURN (active_phase, YELLOW, FALSE)
30: ELSE IF guard_state == ALL_RED_CLEARANCE THEN
31:     elapsed_allred <- elapsed_allred + dt
32:     IF elapsed_allred >= AR_req - EPS THEN
32a:        // R2: commit-point retarget for preemptive IRQs (Y and AR already fully served)
32b:        IF is_preemptive_isr AND requested_phase != latched_target THEN
32c:            latched_target <- requested_phase
32d:        END IF
33:         active_phase <- latched_target
34:         guard_state <- GREEN_PROTECTED
35:         elapsed_green <- 0.0
36:         RETURN (active_phase, GREEN, TRUE)
37:     END IF
38:     RETURN (active_phase, ALL_RED, FALSE)
39: END IF
```
*Note on Timer Accounting:* In discrete step implementations where `Safety_ContextSwitch_Guard` emits `YELLOW` at step $t_0$ for duration $\Delta t$, setting `elapsed_yellow = 0.0` upon entry and incrementing by $\Delta t$ on each subsequent step ensures `YELLOW` is displayed on the traffic signal heads for strictly $\lceil Y_{\text{req}} / \Delta t \rceil$ full simulation steps ($\ge Y_{\text{req}}$ seconds), followed by $\lceil AR_{\text{req}} / \Delta t \rceil$ full simulation steps of `ALL_RED` ($\ge AR_{\text{req}}$ seconds). Our `SafetyGuard` implementation strictly enforces this full-tick display guarantee.

---

### 3.4 Routine 4: `DebtCompensated_DynamicGreedy_Step` (Pillars 4 & 5)

#### Debt Ledger Update Equations
For every movement/phase $k \in \{1, \dots, P\}$ with Debt Register $D_k(t) \in [0, D_{\max}]$:
1. **ISR Truncation Credit (on preemptive cut of active green before nominal quantum $Q_{\text{avg}}$):**
   $$D_k(t^+) \leftarrow \min\!\big(D_{\max},\; D_k(t) + \max(0,\, Q_{\text{avg}} - g_{\text{served}})\big)$$
2. **Skipped-Epoch Aging (over elapsed non-green wait $\Delta t_{\text{wait}}$ while queue $q_k(t) = C_k(t) > 0$):**
   $$D_k(t + \Delta t_{\text{wait}}) \leftarrow \min\!\big(D_{\max},\; D_k(t) + \alpha_{\text{age}} \cdot \Delta t_{\text{wait}}\big)$$
3. **Served-Green Amortization (while movement $k$ receives active green for $\Delta t$):**
   $$D_k(t + \Delta t) \leftarrow \max\!\big(0,\; D_k(t) - \gamma \cdot \Delta t\big)$$
4. **Debt-Compensated Effective Greedy Loss:**
   $$M_k^{\text{eff}}(t) = M_k(t) - \beta \cdot D_k(t), \qquad \text{where } M_k(t) = C_k(t) - R_k(t)$$

#### Pseudocode
```text
ALGORITHM 4: DebtCompensated_DynamicGreedy_Step
INPUT:
    C_cost[1..P]     : Movement Cost vector (downstream occupancy / congestion cost)
    R_reward[1..P]   : Movement Reward vector (upstream waiting queue / demand reward)
    D[1..P]          : Current Green-Time Debt Registers in [0, D_max]
    epsilon[1..P]    : Deterministic movement tie-breakers (e.g., epsilon_r = r * 1e-6)
    A[1..P][1..P]    : Symmetric compatibility matrix
    phase_map        : Mapping from compatible movement cliques to valid TLS phase IDs
    cfg              : KernelConfig (beta, alpha_age, gamma, D_max, Q_avg)
OUTPUT:
    selected_routes  : Optimal compatible movement set Phi* subset of {1..P}
    M_eff[1..P]      : Effective greedy loss vector

1:  // Step 1: Compute effective debt-compensated loss O(P)
2:  FOR r <- 1 TO P DO
3:      M_base <- C_cost[r] - R_reward[r]
4:      M_eff[r] <- M_base - cfg.beta * D[r]
5:  END FOR
6:  // Step 2: Select primary anchor movement p* minimizing (M_eff[r], epsilon[r]) in O(P)
7:  p_star <- argmin_{r in 1..P} (M_eff[r], epsilon[r])
8:  selected_routes <- {p_star}
9:  // Step 3: Build feasible compatible movement clique in O(P^2)
10: order <- SORT {1..P} \ {p_star} BY key = (M_eff[r], epsilon[r]) ASC
11: FOR EACH r IN order DO
12:     compatible <- TRUE
13:     FOR EACH u IN selected_routes DO
14:         IF A[u][r] == 0 THEN
15:             compatible <- FALSE
16:             BREAK
17:         END IF
18:     END FOR
19:     IF compatible THEN
20:         selected_routes <- selected_routes UNION {r}
21:     END IF
22: END FOR
23: RETURN (selected_routes, M_eff)
```

---

## 4. Formal Theoretical Proofs

### Theorem 1 (Finite Post-Preemption Cross-Street Starvation Upper Bound)
*Suppose an emergency preemption ISR finishes at time $t_0$, leaving a non-empty cross-street movement $k \in \mathcal{P}_j$ ($q_k(t) \ge 1$) with initial truncation debt $D_k(t_0) = D_0 \ge 0$, and no subsequent EV interrupts arrive during recovery. Assume:*
1. *The base greedy loss differential between any competing movement $i \neq k$ and movement $k$ is bounded above by a finite network capacity constant:*
   $$\Delta M_{\max} \triangleq \sup_{t \ge t_0,\; i \neq k} \big(M_k(t) - M_i(t)\big) < \infty$$
   *(guaranteed physically because link storage capacities $C_r \le L_{\text{link}} / (L_{\text{veh}} + MG)$ and $R_r \ge 0$ are strictly finite).*
2. *The scheduler evaluates polling epochs of mean duration $Q_{\text{avg}} > 0$ with positive debt weight $\beta > 0$, positive aging rate $\alpha_{\text{age}} > 0$, and debt register ceiling satisfying $D_{\max} > \Delta M_{\max} / \beta$.*

*Then movement $k$ can be bypassed by competing non-EV movements for at most $m_{\max}$ polling epochs before strictly winning greedy selection:*
$$m_{\max} \le \left\lceil \frac{\max(0,\; \Delta M_{\max} - \beta D_0)}{\beta \, \alpha_{\text{age}} \, Q_{\text{avg}}} \right\rceil < \infty$$

#### Proof
Let $t_0, t_1, \dots, t_m$ denote the decision timestamps of consecutive post-ISR polling epochs during which movement $k$ continuously holds at least one waiting vehicle ($q_k(\tau) > 0\;\forall \tau \in [t_0, t_m]$) and is not selected for green service, with elapsed epoch intervals $\Delta t_\ell = t_\ell - t_{\ell-1}$ satisfying $\frac{1}{m}\sum_{\ell=1}^{m} \Delta t_\ell = Q_{\text{avg}}$.

Because movement $k$ receives zero green service across $[t_0, t_m]$ while $q_k > 0$, the amortization term $-\gamma g_{\text{served}}$ is identically zero, and the aging rule accumulates monotonically:
$$D_k(t_m) = \min\!\left(D_{\max},\; D_0 + \alpha_{\text{age}} \sum_{\ell=1}^{m} \Delta t_\ell\right) = \min\!\big(D_{\max},\; D_0 + m \, \alpha_{\text{age}} \, Q_{\text{avg}}\big)$$

Movement $k$ strictly beats (or ties and wins on tie-break once exceeded) every competing movement $i \neq k$ at epoch $t_m$ whenever $\forall i \neq k,\; M_k^{\text{eff}}(t_m) < M_i^{\text{eff}}(t_m)$. Consider the worst-case adversary where competing movement $i$ holds zero debt ($D_i(t_m) = 0$, the hardest relative case since any $i$ served in prior epochs had its debt amortized while $k$ aged) and attains maximum base advantage $M_k(t_m) - M_i(t_m) \le \Delta M_{\max}$:
$$M_k^{\text{eff}}(t_m) - M_i^{\text{eff}}(t_m) = \big(M_k(t_m) - M_i(t_m)\big) - \beta D_k(t_m) + \beta D_i(t_m) \le \Delta M_{\max} - \beta D_k(t_m)$$

By Precondition (2), $D_{\max} > \Delta M_{\max} / \beta$, so prior to movement $k$ winning, $D_k(t_m)$ cannot saturate at $D_{\max}$ before $\beta D_k(t_m) \ge \Delta M_{\max}$. Substituting $D_k(t_m) = D_0 + m\,\alpha_{\text{age}}\,Q_{\text{avg}}$, movement $k$ ceases to be outcompeted as soon as:
$$\Delta M_{\max} - \beta \big(D_0 + m \, \alpha_{\text{age}} \, Q_{\text{avg}}\big) \le 0 \iff m \ge \frac{\Delta M_{\max} - \beta D_0}{\beta \, \alpha_{\text{age}} \, Q_{\text{avg}}}$$
If $\beta D_0 \ge \Delta M_{\max}$, this inequality holds immediately at $m = 0$ ($m_{\max} = 0$ skipped epochs). Otherwise, since $m \in \mathbb{Z}_{\ge 0}$, the maximum number of skipped epochs before selection is bounded above by the ceiling of the right-hand side:
$$m_{\max} \le \left\lceil \frac{\max(0,\; \Delta M_{\max} - \beta D_0)}{\beta \, \alpha_{\text{age}} \, Q_{\text{avg}}} \right\rceil < \infty \qquad \blacksquare$$

*Remark (Contrast with $\beta = 0$ Ablation `A1_NoDebt` and Sun et al., 2024):* As $\beta \to 0^+$, the denominator $\beta \alpha_{\text{age}} Q_{\text{avg}} \to 0^+$ and $m_{\max} \to +\infty$, recovering the exact unbounded cross-street starvation vulnerability of uncompensated dynamic greedy scheduling under sustained arterial demand ($C_{\text{arterial}} > C_{\text{side}}$).

#### Analytical Starvation Bound Verification ($\Delta M_{\max} = 40.0$, $D_0 = 12.0\text{ s}$, $\alpha_{\text{age}} = 1.0$, $Q_{\text{avg}} = 18.0\text{ s}$, Cycle $= 23\text{ s}$)
| Debt Gain $\beta$ | Initial Priority Boost $\beta D_0$ | Per-Epoch Gain $\beta \alpha_{\text{age}} Q_{\text{avg}}$ | Max Skipped Epochs $m_{\max}$ | Max Recovery Wait ($m_{\max} \times 23\text{ s}$) |
| :---: | :---: | :---: | :---: | :---: |
| $0.00$ (`A1_NoDebt`) | $0.0$ | $0.0$ | $+\infty$ (Unbounded) | $+\infty$ |
| $0.25$ | $3.0$ | $4.5$ | **$9$** | $\le 207\text{ s}$ |
| $0.50$ | $6.0$ | $9.0$ | **$4$** | $\le 92\text{ s}$ |
| $1.00$ | $12.0$ | $18.0$ | **$2$** | $\le 46\text{ s}$ |
| $2.00$ | $24.0$ | $36.0$ | **$1$** | $\le 23\text{ s}$ |
| $4.00$ | $48.0$ | $72.0$ | **$0$** | $0\text{ s}$ (Immediate) |

---

### Theorem 2 (Deterministic $\mathcal{O}(P^2)$ Edge Time & Space Complexity)
*Let $P = |\mathcal{P}_j|$ denote the number of controlled signalized movement routes at junction $j$, and let $K_{\text{EV}}$ denote the number of simultaneously approaching EVs within the incoming links of junction $j$ ($K_{\text{EV}} \le P \cdot N_{\text{cap,link}}$, typically $K_{\text{EV}} \le 5$). A complete execution of one `GreenWaveKernel.step()` runs in deterministic worst-case time $\mathcal{O}(P^2 + K_{\text{EV}} \log K_{\text{EV}})$ — which for bounded corridor EV concurrency ($K_{\text{EV}} = \mathcal{O}(P)$) is strictly $\mathcal{O}(P^2)$ — and requires $\mathcal{O}(P^2)$ static read-only memory and $\mathcal{O}(P + K_{\text{EV}})$ mutable state memory.*

#### Proof
Decompose `GreenWaveKernel.step()` across its four sequential stages:
1. **`Lookahead_Spillback_Monitor`:** Iterates once over each approaching EV $e \in \{1, \dots, K_{\text{EV}}\}$, performing $\mathcal{O}(1)$ arithmetic operations ($Q_{\text{len}}, ET_{\text{kin}}, ET_{\text{HCM}}, DD^*$) and $\mathcal{O}(1)$ array lookups into `queue_counts[1..P]` and `down_occ[1..P]`. Total cost: $\mathcal{O}(K_{\text{EV}})$.
2. **`MixedCriticality_EV_Arbiter`:** Filters $K_{\text{EV}}$ candidates in $\mathcal{O}(K_{\text{EV}})$, sorts them by the 3-tuple $(c_e, ETA_e, \text{id}_e)$ in $\mathcal{O}(K_{\text{EV}} \log K_{\text{EV}})$, and checks pairwise compatibility against `bundled_routes` (size $\le P$) in $\mathcal{O}(K_{\text{EV}} \cdot P)$.
3. **`DebtCompensated_DynamicGreedy_Step`:** Updates $D[1..P]$ and computes $M_{\text{eff}}[1..P]$ in $\mathcal{O}(P)$, sorts $P$ movements in $\mathcal{O}(P \log P)$, and executes the nested compatibility check (Algorithm 4, Lines 11–22) where the outer loop runs $P - 1$ times and the inner loop inspects `selected_routes` of size at most $P - 1$, performing at most $\sum_{m=1}^{P-1} m = \frac{P(P-1)}{2} = \mathcal{O}(P^2)$ constant-time matrix lookups $A[u][r]$.
4. **`Safety_ContextSwitch_Guard`:** Evaluates a fixed number of scalar comparisons and clamping arithmetic operations in $\mathcal{O}(1)$ time.

Summing all stages yields $T(P, K_{\text{EV}}) = \mathcal{O}(K_{\text{EV}} \log K_{\text{EV}} + K_{\text{EV}} P + P^2) = \mathcal{O}(P^2)$ for $P = 16$ ($P^2 = 256$ primitive operations), with zero dynamic programming tables, zero MILP branch-and-bound trees, and zero neural matrix multiplications. Static storage holds $A \in \{0,1\}^{P \times P}$ ($\mathcal{O}(P^2)$), and mutable per-step state stores vectors `C`, `R`, `D`, `M_eff` of length $P$ plus `successor_isr_queue` of size $\le K_{\text{EV}}$ ($\mathcal{O}(P + K_{\text{EV}})$). $\blacksquare$
