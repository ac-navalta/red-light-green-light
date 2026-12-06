"""Baseline B7: delay-based max pressure (Liu & Gayah 2022, Transportation Research Part C 143:103803).

Identical to B6_MaxPressure (saturation-weighted phase choice, T_MP decision slots, SafetyGuard,
B2-style 100 m local EV preemption with no recovery, no debt) except that the upstream term R_k is
the summed waiting time of the vehicles queued on the route instead of their count:

    w_k = R_k - C_k
    R_k = sum over halted vehicles on the route's approach and feeder lanes of their waiting time
          [veh*s]; for crosswalk routes, the summed waiting time of the waiting pedestrians / 6
          (the same 6-pedestrians-per-vehicle equivalence GW_RTOS uses)
    C_k = cost_c, unchanged: mean jam_vehicles over the route's downstream E2 detectors

Waiting time follows SUMO's definition (getWaitingTime): seconds spent continuously below 0.1 m/s,
reset when the vehicle moves. It is accumulated here from the per-step vehicle snapshots, so the
shared TraCI subscription of the other controllers is unchanged.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping

from src.controllers.b6_max_pressure import B6MaxPressureController
from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import JunctionTickDecision
from src.kernel.schemas import ApproachingEV, ApproachTelemetry

# SUMO counts a vehicle as waiting below 0.1 m/s (getWaitingTime / waitingTime in tripinfo)
SUMO_WAITING_SPEED_MPS = 0.1
# Pedestrian waiting-test thresholds and vehicle equivalence, as in BaseSignalController
_PED_WAIT_MIN_S = 0.5
_PED_SLOW_MPS = 0.35
PEDS_PER_VEHICLE = 6.0


class B7DelayMaxPressureController(B6MaxPressureController):
    """Liu & Gayah (2022) delay-based max pressure: R_k = summed waiting time of queued vehicles."""

    controller_name: str = "B7_DelayMP"
    mode_name: str = "DELAY_MAX_PRESSURE"

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._veh_wait_s: dict[str, float] = {}
        self._wait_by_lane: dict[str, float] = {}
        # Lanes on which a route's queue is sensed: approach lanes plus upstream feeder lanes
        self._route_lanes: dict[str, dict[int, frozenset[str]]] = {}
        for tid in self.all_tls_ids:
            hw = self.hardware[tid]
            self._route_lanes[tid] = {
                r_id: frozenset(hw.meta.route_to_lanes.get(r_id, ()))
                | frozenset(hw.fallback_sensing_lanes_by_route.get(r_id, ()))
                for r_id in hw.route_ids
                if r_id not in hw.crossing_route_ids
            }

    def _update_waiting_times(self, raw_vehicles: Mapping[str, VehicleSnapshot], dt: float) -> None:
        """Accumulate per-vehicle waiting time (reset on moving) and sum it per lane."""
        new_wait: dict[str, float] = {}
        by_lane: dict[str, float] = {}
        for vid, vs in raw_vehicles.items():
            if vs.speed_mps < SUMO_WAITING_SPEED_MPS:
                w = self._veh_wait_s.get(vid, 0.0) + dt
                new_wait[vid] = w
                by_lane[vs.lane_id] = by_lane.get(vs.lane_id, 0.0) + w
        self._veh_wait_s = new_wait
        self._wait_by_lane = by_lane

    def _ped_waiting_time_by_route(self, tls_id: str) -> dict[int, float]:
        hw = self.hardware[tls_id]
        by_crossing: dict[str, float] = {ce: 0.0 for ce in hw.crossing_edge_ids}
        for wa_id in hw.adjacent_walkingarea_ids:
            for pid in self.backend.get_edge_persons(wa_id):
                nxt = self.backend.get_person_next_edge(pid)
                if nxt in by_crossing:
                    wait = self.backend.get_person_waiting_time(pid)
                    if wait > _PED_WAIT_MIN_S or self.backend.get_person_speed(pid) < _PED_SLOW_MPS:
                        by_crossing[nxt] += wait
        out: dict[int, float] = {}
        for ce_id, r_id in hw.crossing_edge_to_route.items():
            out[r_id] = out.get(r_id, 0.0) + by_crossing.get(ce_id, 0.0)
        return out

    def _pressure_telemetry(
        self, tls_id: str, tel_map: dict[int, ApproachTelemetry]
    ) -> Mapping[int, ApproachTelemetry]:
        """Replace R_k (reward_r) by the summed waiting time of the route's queued road users."""
        hw = self.hardware[tls_id]
        ped_wait = self._ped_waiting_time_by_route(tls_id) if hw.crossing_route_ids else {}
        out: dict[int, ApproachTelemetry] = {}
        for r_id, tel in tel_map.items():
            if r_id in hw.crossing_route_ids:
                # reward_r == 0 when nobody waits or the scramble Walk window has expired
                r_k = ped_wait.get(r_id, 0.0) / PEDS_PER_VEHICLE if tel.reward_r > 0.0 else 0.0
            else:
                lanes = self._route_lanes[tls_id].get(r_id, frozenset())
                r_k = sum(self._wait_by_lane.get(lid, 0.0) for lid in lanes)
            out[r_id] = dataclasses.replace(tel, reward_r=float(r_k))
        return out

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
        self._update_waiting_times(raw_vehicles, dt)
        return super()._decide_step(
            sim_time, dt, telemetry_by_tls, evs_by_tls, delayed_ev_snapshots, raw_vehicles,
            ped_clearance_by_tls,
        )
