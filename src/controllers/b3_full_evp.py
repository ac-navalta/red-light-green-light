"""Baseline B3: Full-Corridor Green-Wave Preemption (B3_FullEVP)."""

from __future__ import annotations

from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import BaseSignalController, JunctionHardwareTable, JunctionTickDecision
from src.kernel.schemas import ApproachingEV, ApproachTelemetry


def _best_phase_for_route(hw: JunctionHardwareTable, route_id: int, fallback: int) -> int:
    for pid, rts in hw.active_phase_to_routes.items():
        if route_id in rts:
            return int(pid)
    return fallback


class B3FullEVPController(BaseSignalController):
    """Full-corridor green wave: preempts all remaining TLSs along any active EV's route."""

    controller_name: str = "B3_FullEVP"

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._was_preempting: dict[str, bool] = {tid: False for tid in self.all_tls_ids}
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
            tel_map = telemetry_by_tls[tls_id]
            min_base_loss = min(
                (t.cost_c - t.reward_r for t in tel_map.values()),
                default=0.0,
            )

            # All EVs still upstream of `tls_id` anywhere along the corridor trigger green wave
            corridor_evs = [
                ev for ev in evs_by_tls.get(tls_id, ()) if ev.distance_to_stop_m >= 0.0
            ]
            if corridor_evs:
                winner = min(
                    corridor_evs,
                    key=lambda ev: (
                        ev.distance_to_stop_m / max(ev.speed_mps, 2.0),
                        ev.ev_id,
                    ),
                )
                if not self._was_preempting[tls_id]:
                    self._irq_time[tls_id] = sim_time
                    self._clear_time[tls_id] = None
                self._was_preempting[tls_id] = True
                active_pid = self.get_active_phase_id(tls_id)
                req_phase = _best_phase_for_route(hw, winner.route_id, active_pid)
                decisions[tls_id] = JunctionTickDecision(
                    requested_phase_id=req_phase,
                    mode="EV_PREEMPT_ISR",
                    is_preemptive_isr=True,
                    irq_trigger_time=self._irq_time[tls_id],
                    ev_clear_time=self._clear_time[tls_id],
                    d_k=0.0,
                    m_k_eff=min_base_loss,
                )
                continue

            if self._was_preempting[tls_id]:
                self._was_preempting[tls_id] = False
                self._clear_time[tls_id] = sim_time

            stage, in_clearance = hw.stage_at_cycle_time(sim_time + hw.offset_s)
            req_phase = (
                hw.next_stage_after(stage.phase_id).phase_id
                if in_clearance
                else stage.phase_id
            )
            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=req_phase,
                mode="FIXED_TIME",
                is_preemptive_isr=False,
                irq_trigger_time=self._irq_time[tls_id],
                ev_clear_time=self._clear_time[tls_id],
                d_k=0.0,
                m_k_eff=min_base_loss,
            )

        return decisions
