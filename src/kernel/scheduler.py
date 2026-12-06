"""Pillar 5: O(P^2) Dynamic Greedy Scheduler & Unified GreenWave-RTOS Kernel."""

from __future__ import annotations

import time
from collections.abc import Mapping, Sequence

from src.kernel.arbiter import MixedCriticalityArbiter
from src.kernel.debt_ledger import DebtLedger
from src.kernel.lookahead import evaluate_lookahead_and_spillback
from src.kernel.safety_guard import SafetyGuard
from src.kernel.schemas import (
    ApproachingEV,
    ApproachTelemetry,
    KernelConfig,
    KernelMode,
    KernelStepOutput,
    PreFlushRequest,
    SignalIndication,
)


def build_canonical_16route_compatibility() -> tuple[
    tuple[tuple[int, ...], ...], dict[int, tuple[int, ...]]
]:
    """Construct a standard 4-leg, 16-movement compatibility matrix A (16x16) and 8 NEMA-like phases.

    Movement index layout (4 approaches: 0=North, 1=East, 2=South, 3=West):
        For approach `a in {0, 1, 2, 3}`:
            4*a + 0 : Dedicated Left-Turn
            4*a + 1 : Through (Straight)
            4*a + 2 : Dedicated Right-Turn
            4*a + 3 : Parallel Pedestrian Crosswalk

    Returns:
        compatibility_matrix: Symmetric 16x16 binary matrix A in {0, 1}^{16x16}.
        phase_to_routes: Mapping of 8 standard signal phase IDs -> compatible route tuples.
    """
    phase_to_routes: dict[int, tuple[int, ...]] = {
        # Phase 0: N-S Through + Right + Parallel Peds
        0: (1, 2, 3, 9, 10, 11),
        # Phase 1: N-S Protected Left + Complementary Right
        1: (0, 2, 8, 10),
        # Phase 2: E-W Through + Right + Parallel Peds
        2: (5, 6, 7, 13, 14, 15),
        # Phase 3: E-W Protected Left + Complementary Right
        3: (4, 6, 12, 14),
        # Phase 4: North Split (Left + Through + Right)
        4: (0, 1, 2),
        # Phase 5: South Split (Left + Through + Right)
        5: (8, 9, 10),
        # Phase 6: East Split (Left + Through + Right)
        6: (4, 5, 6),
        # Phase 7: West Split (Left + Through + Right)
        7: (12, 13, 14),
    }

    mat = [[1 if i == j else 0 for j in range(16)] for i in range(16)]
    for routes in phase_to_routes.values():
        for u in routes:
            for v in routes:
                mat[u][v] = 1
                mat[v][u] = 1

    return tuple(tuple(row) for row in mat), phase_to_routes


def select_greedy_compatible_routes(
    effective_losses: Mapping[int, float],
    route_ids: Sequence[int],
    compatibility_matrix: Sequence[Sequence[int]],
    tie_breakers: Mapping[int, float] | None = None,
) -> tuple[int, ...]:
    """Execute Algorithm 4 (`DebtCompensated_DynamicGreedy_Step`) in deterministic O(P^2).

    1. Ranks all P movements by `(M_eff[r], epsilon[r])` ascending.
    2. Anchors on `p* = ordered[0]` and greedily adds compatible movements in O(P^2).
    """
    if not route_ids:
        return ()

    ordered = sorted(
        route_ids,
        key=lambda r: (
            float(effective_losses.get(r, 0.0)),
            float(tie_breakers[r]) if tie_breakers and r in tie_breakers else r * 1e-6,
        ),
    )

    selected: list[int] = [ordered[0]]
    for candidate in ordered[1:]:
        if all(compatibility_matrix[u][candidate] == 1 for u in selected):
            selected.append(candidate)

    return tuple(sorted(selected))


def match_routes_to_phase_id(
    target_routes: Sequence[int],
    phase_to_routes: Mapping[int, Sequence[int]],
    effective_losses: Mapping[int, float],
    fallback_phase_id: int = 0,
) -> int:
    """Map a desired compatible movement set onto the best legal hardware TLS phase ID."""
    if not phase_to_routes:
        return fallback_phase_id
    if not target_routes:
        return fallback_phase_id

    anchor = target_routes[0]
    target_set = set(target_routes)

    # Prefer phases that cover `anchor`, maximize overlap with `target_set`, and minimize sum(M_eff)
    best_phase: int | None = None
    best_key: tuple[int, int, float, int] | None = None

    for phase_id, p_routes in phase_to_routes.items():
        p_set = set(p_routes)
        has_anchor = 1 if anchor in p_set else 0
        overlap = len(target_set & p_set)
        if has_anchor == 0 and overlap == 0:
            continue
        phase_loss = sum(float(effective_losses.get(r, 0.0)) for r in p_routes)
        # Maximize has_anchor, maximize overlap, minimize phase_loss, tie-break lowest phase_id
        cand_key = (-has_anchor, -overlap, phase_loss, int(phase_id))
        if best_key is None or cand_key < best_key:
            best_key = cand_key
            best_phase = int(phase_id)

    return best_phase if best_phase is not None else int(fallback_phase_id)


class GreenWaveKernel:
    """Complete 5-Pillar GreenWave-RTOS local junction scheduling kernel."""

    def __init__(
        self,
        tls_id: str,
        route_ids: Sequence[int] | None = None,
        compatibility_matrix: Sequence[Sequence[int]] | None = None,
        phase_to_routes: Mapping[int, Sequence[int]] | None = None,
        initial_phase_id: int = 0,
        config: KernelConfig | None = None,
        enable_commit_retarget: bool = True,
    ) -> None:
        self.tls_id: str = str(tls_id)
        self.config: KernelConfig = config or KernelConfig()

        if compatibility_matrix is None or phase_to_routes is None:
            default_mat, default_phases = build_canonical_16route_compatibility()
            compatibility_matrix = compatibility_matrix or default_mat
            phase_to_routes = phase_to_routes or default_phases

        if route_ids is None:
            route_ids = list(range(len(compatibility_matrix)))

        self.route_ids: tuple[int, ...] = tuple(int(r) for r in route_ids)
        self.compatibility_matrix: tuple[tuple[int, ...], ...] = tuple(
            tuple(int(cell) for cell in row) for row in compatibility_matrix
        )
        self.phase_to_routes: dict[int, tuple[int, ...]] = {
            int(pid): tuple(int(r) for r in rts) for pid, rts in phase_to_routes.items()
        }
        self.tie_breakers: dict[int, float] = {r: r * 1e-6 for r in self.route_ids}

        self.safety_guard = SafetyGuard(
            initial_phase_id=initial_phase_id,
            config=self.config,
            enable_commit_retarget=enable_commit_retarget,
        )
        self.arbiter = MixedCriticalityArbiter()
        self.debt_ledger = DebtLedger(route_ids=self.route_ids, config=self.config)

        self.mode: KernelMode = KernelMode.NORMAL_GREEDY
        self.epoch_elapsed_s: float = 0.0
        self.current_greedy_phase_id: int = int(initial_phase_id)
        self.irq_trigger_time: float | None = None
        self.irq_green_granted_time: float | None = None
        self.last_irq_latency_s: float = 0.0
        self.ev_clear_time: float | None = None
        self.recovery_settled_time: float | None = None
        self._was_in_ev_isr: bool = False
        # R1: Union of every EV that has entered DD* at this junction. An EV stays latched
        # (including Tier-2 successors preempted by a Tier-1 winner) until it clears the
        # stop line (d < 0) or is no longer reported for this junction.
        self._latched_irq_ev_ids: set[str] = set()
        # R1 P4 trace: True when this tick ran a greedy (non-ISR) phase selection.
        self.last_step_greedy_decision: bool = False

    @property
    def latched_irq_ev_ids(self) -> frozenset[str]:
        """Return the EVs whose preemption IRQ is latched until stop-line clearance."""
        return frozenset(self._latched_irq_ev_ids)

    def step(
        self,
        sim_time: float,
        dt: float,
        telemetry_by_route: Mapping[int, ApproachTelemetry],
        approaching_evs: Sequence[ApproachingEV] = (),
        incoming_preflush_requests: Sequence[PreFlushRequest] = (),
        ped_clearance_active: bool = False,
        intersection_width_m: float | None = None,
        steady_state_queue_band: float | None = None,
    ) -> KernelStepOutput:
        """Execute one deterministic O(P^2) GreenWave-RTOS kernel tick."""
        t_start = time.perf_counter()

        active_phase_before = self.safety_guard.active_phase_id
        active_routes_before = self.phase_to_routes.get(active_phase_before, ())

        # Representative terminating approach kinematics for SafetyGuard Y / AR
        if active_routes_before:
            term_speed = max(
                (
                    telemetry_by_route[r].approach_speed_mps
                    for r in active_routes_before
                    if r in telemetry_by_route
                ),
                default=40.0 / 3.6,
            )
            term_grade = min(
                (
                    telemetry_by_route[r].approach_grade
                    for r in active_routes_before
                    if r in telemetry_by_route
                ),
                default=0.0,
            )
        else:
            term_speed = 40.0 / 3.6
            term_grade = 0.0

        r_cs_s = self.safety_guard.worst_case_clearance_overhead_s(
            approach_speed_mps=term_speed,
            approach_grade=term_grade,
            intersection_width_m=intersection_width_m,
        )

        # 1. Pillar 1: Lookahead & Downstream Spillback Monitor (with R1 stop-line latch)
        still_approaching = {
            ev.ev_id for ev in approaching_evs if ev.distance_to_stop_m >= 0.0
        }
        self._latched_irq_ev_ids &= still_approaching
        local_irqs, cascade_requests = evaluate_lookahead_and_spillback(
            junction_id=self.tls_id,
            approaching_evs=approaching_evs,
            telemetry_by_route=telemetry_by_route,
            r_cs_s=r_cs_s,
            config=self.config,
            latched_ev_ids=self._latched_irq_ev_ids,
        )
        self._latched_irq_ev_ids |= {irq.ev_id for irq in local_irqs}

        # 2. Pillar 3: Mixed-Criticality Multi-EV Arbiter
        arb_decision = self.arbiter.resolve(local_irqs, self.compatibility_matrix)

        # 3. Pillar 4: Compute effective debt-compensated greedy losses M_k_eff
        eff_losses = self.debt_ledger.compute_effective_losses(telemetry_by_route)

        # 4. Macro-Mode Policy Selection (M_sched)
        is_preemptive_isr = False
        active_ev_id: str | None = None
        self.last_step_greedy_decision = False

        if arb_decision.winner_irq is not None:
            # Local EV Preemption ISR takes top priority
            if not self._was_in_ev_isr:
                self.irq_trigger_time = float(sim_time)
                self.irq_green_granted_time = None
                self.ev_clear_time = None
                self.recovery_settled_time = None
            self._was_in_ev_isr = True
            self.mode = KernelMode.EV_PREEMPT_ISR
            is_preemptive_isr = True
            active_ev_id = arb_decision.winner_irq.ev_id
            selected_routes = arb_decision.bundled_routes
            requested_phase_id = match_routes_to_phase_id(
                selected_routes,
                self.phase_to_routes,
                eff_losses,
                fallback_phase_id=active_phase_before,
            )
            self.epoch_elapsed_s = 0.0

        elif self.config.enable_spillback_gate and incoming_preflush_requests:
            # Upstream-cascaded Downstream Spillback Pre-Flush IRQ
            if self._was_in_ev_isr:
                self.ev_clear_time = float(sim_time)
                self._was_in_ev_isr = False
            self.mode = KernelMode.PRE_FLUSH_IRQ
            is_preemptive_isr = True
            top_flush = sorted(
                incoming_preflush_requests,
                key=lambda req: (int(req.tier), -req.downstream_occupancy),
            )[0]
            selected_routes = (top_flush.congested_route_id,)
            requested_phase_id = match_routes_to_phase_id(
                selected_routes,
                self.phase_to_routes,
                eff_losses,
                fallback_phase_id=active_phase_before,
            )
            self.epoch_elapsed_s = 0.0

        else:
            # No active EV or cascade IRQ -> Transition from ISR to DEBT_RECOVERY or NORMAL_GREEDY
            if self._was_in_ev_isr:
                self.ev_clear_time = float(sim_time)
                self._was_in_ev_isr = False
                # Force immediate post-ISR re-evaluation without waiting 18s polling quantum
                self.epoch_elapsed_s = self.config.polling_quantum_s

            has_debt = self.config.beta > 0.0 and self.debt_ledger.max_debt() > 1e-9
            self.mode = (
                KernelMode.DEBT_RECOVERY if has_debt else KernelMode.NORMAL_GREEDY
            )

            # Evaluate new greedy movement combination at quantum boundary (or immediately post-ISR)
            if (
                self.safety_guard.indication_is_green()
                if hasattr(self.safety_guard, "indication_is_green")
                else self.safety_guard.guard_state.name.startswith("GREEN")
            ):
                if self.epoch_elapsed_s >= self.config.polling_quantum_s - 1e-9:
                    selected_routes = select_greedy_compatible_routes(
                        effective_losses=eff_losses,
                        route_ids=self.route_ids,
                        compatibility_matrix=self.compatibility_matrix,
                        tie_breakers=self.tie_breakers,
                    )
                    self.current_greedy_phase_id = match_routes_to_phase_id(
                        selected_routes,
                        self.phase_to_routes,
                        eff_losses,
                        fallback_phase_id=active_phase_before,
                    )
                    self.epoch_elapsed_s = 0.0
                    self.last_step_greedy_decision = True
                else:
                    selected_routes = self.phase_to_routes.get(
                        self.current_greedy_phase_id, ()
                    )
            else:
                selected_routes = self.phase_to_routes.get(
                    self.current_greedy_phase_id, ()
                )

            requested_phase_id = self.current_greedy_phase_id

        # 5. Pillar 2: Non-Maskable Safety Guard Step
        safety_dec = self.safety_guard.step(
            requested_phase_id=requested_phase_id,
            dt=dt,
            ped_clearance_active=ped_clearance_active,
            approach_speed_mps=term_speed,
            approach_grade=term_grade,
            intersection_width_m=intersection_width_m,
            is_preemptive_isr=is_preemptive_isr,
        )

        # Advance greedy polling timer only during normal/recovery GREEN display
        if (
            self.mode in (KernelMode.NORMAL_GREEDY, KernelMode.DEBT_RECOVERY)
            and safety_dec.indication == SignalIndication.GREEN
        ):
            if safety_dec.phase_switched:
                self.epoch_elapsed_s = dt
            else:
                self.epoch_elapsed_s += dt

        # Track IRQ response latency (time from IRQ trigger until target EV phase is GREEN)
        if (
            self.mode == KernelMode.EV_PREEMPT_ISR
            and safety_dec.indication == SignalIndication.GREEN
            and safety_dec.emitted_phase_id == requested_phase_id
        ):
            if (
                self.irq_trigger_time is not None
                and self.irq_green_granted_time is None
            ):
                self.irq_green_granted_time = float(sim_time)
                self.last_irq_latency_s = max(
                    0.0, self.irq_green_granted_time - self.irq_trigger_time
                )

        # 6. Pillar 4: Update Debt Registers (truncation credit + aging + amortization)
        if safety_dec.truncated_green_lost_s > 0.0:
            self.debt_ledger.record_isr_truncation(
                truncated_routes=active_routes_before,
                lost_green_s=safety_dec.truncated_green_lost_s,
            )

        served_green_routes = (
            self.phase_to_routes.get(safety_dec.emitted_phase_id, ())
            if safety_dec.indication == SignalIndication.GREEN
            else ()
        )
        self.debt_ledger.update_step(
            served_green_routes=served_green_routes,
            telemetry_by_route=telemetry_by_route,
            dt=dt,
        )

        # Optional settling time T_settle tracking once EV clears
        t_settle_val: float | None = None
        if self.ev_clear_time is not None and not self._was_in_ev_isr:
            if steady_state_queue_band is not None:
                max_q = max(
                    (tel.queued_vehicles for tel in telemetry_by_route.values()),
                    default=0,
                )
                if max_q <= steady_state_queue_band and self.recovery_settled_time is None:
                    self.recovery_settled_time = float(sim_time)
            elif self.debt_ledger.max_debt() <= 1e-9 and self.recovery_settled_time is None:
                self.recovery_settled_time = float(sim_time)

            if self.recovery_settled_time is not None:
                t_settle_val = max(0.0, self.recovery_settled_time - self.ev_clear_time)

        updated_eff_losses = self.debt_ledger.compute_effective_losses(telemetry_by_route)
        d_map = self.debt_ledger.registers

        cpu_exec_ms = (time.perf_counter() - t_start) * 1000.0

        return KernelStepOutput(
            sim_time=float(sim_time),
            tls_id=self.tls_id,
            mode=self.mode,
            phase_id=safety_dec.emitted_phase_id,
            requested_phase_id=requested_phase_id,
            selected_routes=tuple(selected_routes),
            indication=safety_dec.indication,
            elapsed_green=safety_dec.elapsed_green_s,
            irq_trigger_time=self.irq_trigger_time,
            ev_clear_time=self.ev_clear_time,
            irq_latency=self.last_irq_latency_s,
            d_k_max=self.debt_ledger.max_debt(),
            d_k_by_route=d_map,
            m_k_eff_min=min(updated_eff_losses.values(), default=0.0),
            m_k_eff_by_route=updated_eff_losses,
            t_settle=t_settle_val,
            yellow_allred_check=safety_dec.yellow_allred_check,
            safety_violations=safety_dec.safety_violations,
            cpu_exec_ms=cpu_exec_ms,
            cascade_requests=tuple(cascade_requests),
            active_ev_id=active_ev_id,
            successor_ev_ids=arb_decision.successor_ev_ids,
        )
