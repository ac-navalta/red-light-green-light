"""Baseline B4: Sun et al. (2024) 18 s Non-Preemptive Dynamic Greedy Polling (B4_Greedy18s)."""

from __future__ import annotations

from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import BaseSignalController, JunctionTickDecision
from src.kernel.scheduler import match_routes_to_phase_id, select_greedy_compatible_routes
from src.kernel.schemas import ApproachingEV, ApproachTelemetry

_EV_BINARY_BONUS = 1000.0


class B4Greedy18sController(BaseSignalController):
    """Sun et al. (2024, PLOS ONE e0298417) 18 s dynamic greedy without debt or ISR preemption."""

    controller_name: str = "B4_Greedy18s"
    local_ev_zone_m: float = 300.0

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._epoch_elapsed_s: dict[str, float] = {tid: 0.0 for tid in self.all_tls_ids}
        self._current_target_phase: dict[str, int] = {
            tid: self.get_active_phase_id(tid) for tid in self.all_tls_ids
        }
        self._tie_breakers: dict[str, dict[int, float]] = {
            tid: {r: r * 1e-6 for r in self.hardware[tid].route_ids}
            for tid in self.all_tls_ids
        }
        self._was_ev_present: dict[str, bool] = {tid: False for tid in self.all_tls_ids}
        self._irq_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}
        self._clear_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}

    def _decide_step(
        self,
        sim_time: float,
        dt: float,
        telemetry_by_tls: dict[str, dict[int, ApproachTelemetry]],
        evs_by_tls: dict[str, list[ApproachingEV]],
        delayed_ev_snapshots: dict[str, EVSnapshot],
        raw_vehicles: dict[str, VehicleSnapshot],
        ped_clearance_by_tls: dict[str, bool],
    ) -> dict[str, JunctionTickDecision]:
        decisions: dict[str, JunctionTickDecision] = {}

        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            rt = self.runtime[tls_id]
            assert rt.safety_guard is not None
            guard = rt.safety_guard
            tel_map = telemetry_by_tls[tls_id]

            # Binary tier-blind EV presence P_i in {0, 1} on approach links
            ev_routes_present = {
                ev.route_id
                for ev in evs_by_tls.get(tls_id, ())
                if 0.0 <= ev.distance_to_stop_m <= self.local_ev_zone_m
            }
            if ev_routes_present:
                if not self._was_ev_present[tls_id]:
                    self._irq_time[tls_id] = sim_time
                    self._clear_time[tls_id] = None
                self._was_ev_present[tls_id] = True
            elif self._was_ev_present[tls_id]:
                self._was_ev_present[tls_id] = False
                self._clear_time[tls_id] = sim_time

            losses: dict[int, float] = {}
            expired_scramble_routes: set[int] = set()
            if (
                guard.active_phase_id in hw.scramble_phase_ids
                and rt.walk_elapsed_s >= hw.max_walk_window_s.get(guard.active_phase_id, 18.0) - 1e-9
            ):
                expired_scramble_routes = set(hw.active_phase_to_routes.get(guard.active_phase_id, ()))

            for r_id in hw.route_ids:
                if r_id in expired_scramble_routes:
                    losses[r_id] = 1e6
                    continue
                tel = tel_map.get(r_id)
                base_m = (tel.cost_c - tel.reward_r) if tel is not None else 0.0
                p_binary = 1.0 if r_id in ev_routes_present else 0.0
                losses[r_id] = base_m - (_EV_BINARY_BONUS * p_binary)

            in_green = guard.guard_state.name.startswith("GREEN")
            if in_green and guard.active_phase_id == self._current_target_phase[tls_id]:
                self._epoch_elapsed_s[tls_id] += dt
                if self._epoch_elapsed_s[tls_id] >= self.kernel_config.polling_quantum_s - 1e-9:
                    # Re-evaluate strictly at 18 s fixed polling boundary (uses junction A matrix)
                    chosen_routes = select_greedy_compatible_routes(
                        effective_losses=losses,
                        route_ids=hw.route_ids,
                        compatibility_matrix=hw.active_compatibility_matrix,
                        tie_breakers=self._tie_breakers[tls_id],
                    )
                    self._current_target_phase[tls_id] = match_routes_to_phase_id(
                        target_routes=chosen_routes,
                        phase_to_routes=hw.active_phase_to_routes,
                        effective_losses=losses,
                        fallback_phase_id=guard.active_phase_id,
                    )
                    self._epoch_elapsed_s[tls_id] = 0.0

            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=self._current_target_phase[tls_id],
                mode="GREEDY_POLL_18S",
                is_preemptive_isr=False,  # Non-preemptive mid-quantum
                irq_trigger_time=self._irq_time[tls_id],
                ev_clear_time=self._clear_time[tls_id],
                d_k=0.0,
                m_k_eff=min(losses.values(), default=0.0),
            )

        return decisions
