"""Baseline B5: Bagheri et al. (2024) Smart Dynamic Traffic Light Preemption (B5_SDTLP)."""

from __future__ import annotations

from src.controllers.backend import EVSnapshot, VehicleSnapshot, is_cv_equipped
from src.controllers.base import BaseSignalController, JunctionHardwareTable, JunctionTickDecision
from src.demand.vehicle_types import PASSENGER_VTYPE_ID
from src.kernel.lookahead import compute_queue_length_m
from src.kernel.schemas import ApproachingEV, ApproachTelemetry


def _best_phase_for_route(hw: JunctionHardwareTable, route_id: int, fallback: int) -> int:
    for pid, rts in hw.active_phase_to_routes.items():
        if route_id in rts:
            return int(pid)
    return fallback


class B5SDTLPController(BaseSignalController):
    """Bagheri et al. (2024): kinematic DD, >70% 2-TL pre-trigger & V2V changeLane clearing."""

    controller_name: str = "B5_SDTLP"
    density_pretrigger_threshold: float = 0.70
    assumed_flat_switch_s: float = 3.0
    v2v_clear_range_m: float = 100.0

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._last_lane_change_cmd_s: dict[str, float] = {}
        self._was_preempting: dict[str, bool] = {tid: False for tid in self.all_tls_ids}
        self._irq_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}
        self._clear_time: dict[str, float | None] = {tid: None for tid in self.all_tls_ids}

    @staticmethod
    def downstream_density(tel: ApproachTelemetry | None) -> float:
        """Bagheri (2024) downstream density for the >70% pre-trigger.

        Reads the shared spatial jam ratio (jamLengthMeters / detector length, or the lane fallback),
        the same signal as GW_RTOS Pillar 3. Raw E2 occupancy saturates at 5.0 / 7.5 = 0.667 for a
        standing passenger-car queue and could never exceed 0.70.
        """
        return tel.downstream_jam_ratio if tel is not None else 0.0

    def on_step_pre_decisions(
        self,
        sim_time: float,
        dt: float,
        raw_evs: dict[str, EVSnapshot],
        raw_vehicles: dict[str, VehicleSnapshot],
    ) -> None:
        """Emulate Bagheri et al. (2024) Algorithm 2 V2V lane clearing without device.bluelight."""
        if not raw_evs:
            return

        for ev in raw_evs.values():
            road_id = ev.road_id
            if not road_id or road_id.startswith(":"):
                continue
            p_lanes = self.passenger_lanes_by_edge.get(road_id, ())
            if len(p_lanes) < 2:
                continue

            try:
                cur_lane_idx = int(ev.lane_id.rsplit("_", 1)[-1])
            except ValueError:
                continue
            if cur_lane_idx not in p_lanes:
                continue

            # Pick closest adjacent passenger lane (never sidewalk lane 0)
            adj_candidates = [idx for idx in p_lanes if idx != cur_lane_idx]
            target_lane = min(adj_candidates, key=lambda idx: abs(idx - cur_lane_idx))

            ahead_veh_ids = self.backend.get_lane_vehicles(ev.lane_id)
            for vid in ahead_veh_ids:
                vs = raw_vehicles.get(vid)
                if vs is None or vs.vtype_id != PASSENGER_VTYPE_ID:
                    continue
                gap = vs.lane_pos_m - ev.lane_pos_m
                if 0.0 < gap <= self.v2v_clear_range_m:
                    if not is_cv_equipped(
                        vid, self.run_config.seed, self.run_config.v2x_penetration
                    ):
                        continue
                    last_t = self._last_lane_change_cmd_s.get(vid, -999.0)
                    if sim_time - last_t >= 3.0 - 1e-9:
                        self.backend.change_lane(vid, target_lane, 5.0)
                        self._last_lane_change_cmd_s[vid] = sim_time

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
        # Build per-TLS candidate EV requests:
        # 1) Local kinematic DD = (Q_len / 6.0 + 3.0) * v_EV (without HCM cap or grade Y)
        # 2) If approach/downstream E2 occupancy > 70%, pre-trigger next 2 downstream TLs
        candidates_by_tls: dict[str, list[ApproachingEV]] = {
            tid: [] for tid in self.all_tls_ids
        }
        ev_views_lookup: dict[tuple[str, str], ApproachingEV] = {}
        for tid, ev_list in evs_by_tls.items():
            for ev in ev_list:
                ev_views_lookup[(ev.ev_id, tid)] = ev

        for tls_id in self.all_tls_ids:
            tel_map = telemetry_by_tls[tls_id]
            for ev in evs_by_tls.get(tls_id, ()):
                if ev.distance_to_stop_m < 0.0:
                    continue
                tel = tel_map.get(ev.route_id)
                q_c = tel.queued_vehicles if tel is not None else 0
                q_len = compute_queue_length_m(q_c, self.kernel_config)
                et_kin_bagheri = (
                    (q_len / self.kernel_config.discharge_speed_kin_mps)
                    + self.assumed_flat_switch_s
                    if q_c > 0
                    else self.assumed_flat_switch_s
                )
                v_eff = max(ev.speed_mps, self.kernel_config.min_ev_speed_floor_mps)
                dd_kin = (et_kin_bagheri + self.run_config.tau_v2x_s) * v_eff
                if ev.distance_to_stop_m <= dd_kin + 1e-9:
                    candidates_by_tls[tls_id].append(ev)

        # Apply Bagheri >70% density downstream pre-trigger for next 2 downstream TLSs
        for ev_id, snap in delayed_ev_snapshots.items():
            seq = snap.next_tls
            for idx, (tid, _, _, _) in enumerate(seq):
                if tid not in self.hardware:
                    continue
                view = ev_views_lookup.get((ev_id, tid))
                if view is None or not any(c.ev_id == ev_id for c in candidates_by_tls[tid]):
                    continue
                tel = telemetry_by_tls[tid].get(view.route_id)
                if self.downstream_density(tel) > self.density_pretrigger_threshold:
                    for nxt_offset in (1, 2):
                        if idx + nxt_offset < len(seq):
                            down_tid = str(seq[idx + nxt_offset][0])
                            down_view = ev_views_lookup.get((ev_id, down_tid))
                            if down_tid in candidates_by_tls and down_view is not None:
                                candidates_by_tls[down_tid].append(down_view)

        decisions: dict[str, JunctionTickDecision] = {}
        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            tel_map = telemetry_by_tls[tls_id]
            min_base_loss = min(
                (t.cost_c - t.reward_r for t in tel_map.values()),
                default=0.0,
            )

            reqs = candidates_by_tls[tls_id]
            if reqs:
                winner = min(
                    reqs,
                    key=lambda ev: (
                        ev.distance_to_stop_m / max(ev.speed_mps, 2.0),
                        ev.ev_id,
                    ),
                )
                if not self._was_preempting[tls_id]:
                    self._irq_time[tls_id] = sim_time
                    self._clear_time[tls_id] = None
                self._was_preempting[tls_id] = True
                req_phase = _best_phase_for_route(
                    hw, winner.route_id, self.get_active_phase_id(tls_id)
                )
                decisions[tls_id] = JunctionTickDecision(
                    requested_phase_id=req_phase,
                    mode="EV_PREEMPT_ISR",
                    is_preemptive_isr=True,
                    irq_trigger_time=self._irq_time[tls_id],
                    ev_clear_time=self._clear_time[tls_id],
                    d_k=0.0,
                    m_k_eff=min_base_loss,
                )
            else:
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
