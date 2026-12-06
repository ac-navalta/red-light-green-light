"""Baseline B6: Max-pressure control (Varaiya 2013, Transportation Research Part C 36:177-195).

Pressure of movement k uses the same sensing as every other controller (`collect_telemetry` in
`src/controllers/base.py`):

    w_k = R_k - C_k
    R_k = reward_r : queued vehicles on the route's approach (E2 jam count, halted-vehicle
                     fallbacks); for pedestrian crosswalk routes ceil(n_waiting / 6) vehicle
                     equivalents, as in GW_RTOS
    C_k = cost_c   : mean jam_vehicles over the route's downstream E2 detectors (0 for crosswalks)

Phase choice: argmax over the junction's legal phases p of  sum_{k in p} s_k * max(w_k, 0),
where s_k = 1,900 pc/h/ln x lanes(k), times 0.60 for permissive ('g') movements
(`src/demand/calibration.py`); ties go to the lowest phase id. The phase is re-evaluated every
T_MP seconds (default 10 s, `ControllerRunConfig.mp_slot_s`) once G_min is satisfied. Every
transition goes through the shared SafetyGuard (G_min, ITE yellow, all-red, pedestrian clearance).

Emergency vehicles: tier-blind local preemption identical to B2_ActEVP's 100 m check-in
(earliest ETA wins), with no post-preemption recovery: max pressure simply resumes. No debt.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence

from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import BaseSignalController, JunctionHardwareTable, JunctionTickDecision
from src.demand.calibration import HCM7_SATURATION_FLOW_VPHPL, PERMISSIVE_GREEN_WEIGHT
from src.kernel.schemas import ApproachingEV, ApproachTelemetry

# A crosswalk route is weighted as one lane-equivalent (its R_k is already in vehicle equivalents)
_CROSSWALK_LANE_EQUIVALENTS = 1


def movement_pressure(tel: ApproachTelemetry | None) -> float:
    """w_k = R_k - C_k (upstream queue count minus mean downstream E2 jam count)."""
    if tel is None:
        return 0.0
    return float(tel.reward_r) - float(tel.cost_c)


def movement_saturation_flows(hw: JunctionHardwareTable) -> dict[int, dict[int, float]]:
    """s_k [veh/h] per (phase id, movement) for every legal phase of the junction.

    lanes(k) = number of approach lanes of route k; 0.60 when the movement's links are only
    permissive ('g', never 'G') in that phase's Walk or FDW green state; crosswalks count as 1 lane.
    """
    links_by_route: dict[int, list[int]] = {}
    for l_idx, r_id in hw.link_to_route.items():
        links_by_route.setdefault(r_id, []).append(l_idx)

    flows: dict[int, dict[int, float]] = {}
    for pid, routes in hw.active_phase_to_routes.items():
        states = [hw.green_walk_states.get(pid, ""), hw.green_fdw_states.get(pid, "")]
        per_route: dict[int, float] = {}
        for r_id in routes:
            if r_id in hw.crossing_route_ids:
                per_route[r_id] = HCM7_SATURATION_FLOW_VPHPL * _CROSSWALK_LANE_EQUIVALENTS
                continue
            chars = {
                st[idx] for st in states for idx in links_by_route.get(r_id, ()) if idx < len(st)
            }
            permissive = "g" in chars and "G" not in chars
            n_lanes = max(1, len(hw.meta.route_to_lanes.get(r_id, ())))
            per_route[r_id] = (
                HCM7_SATURATION_FLOW_VPHPL
                * n_lanes
                * (PERMISSIVE_GREEN_WEIGHT if permissive else 1.0)
            )
        flows[int(pid)] = per_route
    return flows


def phase_pressures(
    sat_flows: Mapping[int, Mapping[int, float]],
    telemetry: Mapping[int, ApproachTelemetry],
) -> dict[int, float]:
    """Phase weight W_p = sum_{k in p} s_k * max(w_k, 0)."""
    return {
        pid: sum(s_k * max(movement_pressure(telemetry.get(r_id)), 0.0) for r_id, s_k in flows.items())
        for pid, flows in sat_flows.items()
    }


def select_max_pressure_phase(pressures: Mapping[int, float], fallback_phase_id: int) -> int:
    """argmax_p W_p; ties broken by the lowest phase id."""
    best_pid = fallback_phase_id
    best_w = float("-inf")
    for pid in sorted(pressures):
        if pressures[pid] > best_w:
            best_pid, best_w = pid, pressures[pid]
    return best_pid


def earliest_eta_ev(evs: Sequence[ApproachingEV], detection_dist_m: float) -> ApproachingEV | None:
    """B2_ActEVP local check-in: EVs within `detection_dist_m` of the stop bar, earliest ETA wins."""
    local = [ev for ev in evs if 0.0 <= ev.distance_to_stop_m <= detection_dist_m]
    if not local:
        return None
    return min(local, key=lambda ev: (ev.distance_to_stop_m / max(ev.speed_mps, 2.0), ev.ev_id))


class B6MaxPressureController(BaseSignalController):
    """Varaiya (2013) max pressure with T_MP decision slots and B2-style 100 m local EVP."""

    controller_name: str = "B6_MaxPressure"
    mode_name: str = "MAX_PRESSURE"
    local_detection_dist_m: float = 100.0

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self.mp_slot_s: float = float(self.run_config.mp_slot_s)
        if self.mp_slot_s <= 0.0:
            raise ValueError(f"mp_slot_s must be > 0, got {self.mp_slot_s}")
        self._sat_flows: dict[str, dict[int, dict[int, float]]] = {
            tid: movement_saturation_flows(self.hardware[tid]) for tid in self.all_tls_ids
        }
        self._target_phase: dict[str, int] = {
            tid: self.get_active_phase_id(tid) for tid in self.all_tls_ids
        }
        # elapsed_green_s of the current green at the last max-pressure evaluation (None: not yet)
        self._last_eval_green_s: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}
        self._last_green_phase: dict[str, int] = dict(self._target_phase)
        self._in_preempt: dict[str, bool] = {tid: False for tid in self.all_tls_ids}
        self._irq_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}
        self._clear_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}

    def _pressure_telemetry(
        self, tls_id: str, tel_map: dict[int, ApproachTelemetry]
    ) -> Mapping[int, ApproachTelemetry]:
        """Telemetry whose reward_r is R_k (B6: the shared queue count; B7 overrides)."""
        return tel_map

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
        g_min = self.kernel_config.g_min_s

        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            guard = self.runtime[tls_id].safety_guard
            assert guard is not None
            tel_map = telemetry_by_tls[tls_id]
            active_pid = guard.active_phase_id
            min_base_loss = min((t.cost_c - t.reward_r for t in tel_map.values()), default=0.0)

            # 1. Local EV preemption (B2_ActEVP check-in, tier-blind, earliest ETA)
            winner = earliest_eta_ev(evs_by_tls.get(tls_id, ()), self.local_detection_dist_m)
            if winner is not None:
                if not self._in_preempt[tls_id]:
                    self._irq_time[tls_id] = sim_time
                    self._clear_time[tls_id] = None
                self._in_preempt[tls_id] = True
                req_phase = next(
                    (int(p) for p, rts in hw.active_phase_to_routes.items() if winner.route_id in rts),
                    active_pid,
                )
                self._target_phase[tls_id] = req_phase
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

            if self._in_preempt[tls_id]:
                # No recovery: max pressure resumes at the first slot boundary (once G_min holds)
                self._in_preempt[tls_id] = False
                self._clear_time[tls_id] = sim_time
                self._last_eval_green_s[tls_id] = None

            # 2. Max-pressure decision slot: first at G_min, then every T_MP of the same green
            in_green = guard.guard_state.name.startswith("GREEN")
            if in_green:
                elapsed = guard.elapsed_green_s
                last = self._last_eval_green_s[tls_id]
                if active_pid != self._last_green_phase[tls_id] or (last is not None and elapsed < last):
                    last = None  # a new green interval started
                self._last_green_phase[tls_id] = active_pid
                if active_pid == self._target_phase[tls_id] and elapsed >= g_min - 1e-9 and (
                    last is None or elapsed - last >= self.mp_slot_s - 1e-9
                ):
                    pressures = phase_pressures(
                        self._sat_flows[tls_id], self._pressure_telemetry(tls_id, tel_map)
                    )
                    self._target_phase[tls_id] = select_max_pressure_phase(pressures, active_pid)
                    last = elapsed
                self._last_eval_green_s[tls_id] = last

            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=self._target_phase[tls_id],
                mode=self.mode_name,
                is_preemptive_isr=False,
                irq_trigger_time=self._irq_time[tls_id],
                ev_clear_time=self._clear_time[tls_id],
                d_k=0.0,
                m_k_eff=min_base_loss,
            )

        return decisions
