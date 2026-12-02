"""Baseline B2: Actuated Local Preemption + Nelson & Bullock (2000) Smooth Recovery."""

from __future__ import annotations

from dataclasses import dataclass

from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import (
    BaseSignalController,
    FixedStageSpec,
    JunctionHardwareTable,
    JunctionTickDecision,
)
from src.kernel.schemas import ApproachingEV, ApproachTelemetry, SignalIndication


@dataclass
class _B2JunctionState:
    stage_idx: int = 0
    in_preempt: bool = False
    in_smooth_recovery: bool = False
    irq_trigger_time: float | None = None
    ev_clear_time: float | None = None
    cycle_offset_anchor_s: float = 0.0


def _best_phase_for_route(hw: JunctionHardwareTable, route_id: int, fallback: int) -> int:
    for pid, rts in hw.active_phase_to_routes.items():
        if route_id in rts:
            return int(pid)
    return fallback


class B2ActuatedEVPController(BaseSignalController):
    """Actuated coordinated control with 100 m local EVP and +20%/-17% Smooth recovery."""

    controller_name: str = "B2_ActEVP"
    local_detection_dist_m: float = 100.0
    max_expand_factor: float = 1.20
    max_compress_factor: float = 0.83

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._b2_state: dict[str, _B2JunctionState] = {}
        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            init_stage, _ = hw.stage_at_cycle_time(hw.offset_s)
            idx = 0
            for i, st in enumerate(hw.fixed_stages):
                if st.phase_id == init_stage.phase_id:
                    idx = i
                    break
            self._b2_state[tls_id] = _B2JunctionState(stage_idx=idx)

    def _stage_target_green_s(
        self,
        hw: JunctionHardwareTable,
        stage: FixedStageSpec,
        scale_factor: float,
    ) -> float:
        scaled = stage.green_duration_s * scale_factor
        has_cw = bool(
            set(hw.active_phase_to_routes.get(stage.phase_id, ()))
            & hw.crossing_route_ids
        )
        ped_floor = (
            stage.walk_duration_s + hw.max_fdw_clear_s.get(stage.phase_id, 0.0)
            if has_cw
            else self.kernel_config.g_min_s
        )
        return max(self.kernel_config.g_min_s, ped_floor, scaled)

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
            st_b2 = self._b2_state[tls_id]
            tel_map = telemetry_by_tls[tls_id]
            active_pid = guard.active_phase_id

            min_base_loss = min(
                (t.cost_c - t.reward_r for t in tel_map.values()),
                default=0.0,
            )

            # 1. Local check-in detector (100 m downstream to stop bar, earliest ETA)
            local_evs = [
                ev
                for ev in evs_by_tls.get(tls_id, ())
                if 0.0 <= ev.distance_to_stop_m <= self.local_detection_dist_m
            ]

            if local_evs:
                winner = min(
                    local_evs,
                    key=lambda ev: (
                        ev.distance_to_stop_m / max(ev.speed_mps, 2.0),
                        ev.ev_id,
                    ),
                )
                if not st_b2.in_preempt:
                    st_b2.irq_trigger_time = sim_time
                    st_b2.ev_clear_time = None
                st_b2.in_preempt = True
                st_b2.in_smooth_recovery = False
                req_phase = _best_phase_for_route(hw, winner.route_id, active_pid)
                decisions[tls_id] = JunctionTickDecision(
                    requested_phase_id=req_phase,
                    mode="EV_PREEMPT_ISR",
                    is_preemptive_isr=True,
                    irq_trigger_time=st_b2.irq_trigger_time,
                    ev_clear_time=st_b2.ev_clear_time,
                    d_k=0.0,
                    m_k_eff=min_base_loss,
                )
                continue

            # 2. EV exit transition -> activate Nelson & Bullock (2000) "Smooth" recovery
            if st_b2.in_preempt:
                st_b2.in_preempt = False
                st_b2.ev_clear_time = sim_time
                st_b2.in_smooth_recovery = True

            # Sync stage index if guard is currently in GREEN on a known stage
            for idx, fstage in enumerate(hw.fixed_stages):
                if fstage.phase_id == active_pid:
                    st_b2.stage_idx = idx
                    break

            cur_stage = (
                hw.fixed_stages[st_b2.stage_idx]
                if hw.fixed_stages
                else FixedStageSpec(active_pid, 10.0, 20.0, 3.0, 2.0)
            )
            nxt_stage = hw.next_stage_after(cur_stage.phase_id)

            if st_b2.in_smooth_recovery:
                # Compute coordinated phase offset error vs Fixed-Time clock
                nom_stage, _ = hw.stage_at_cycle_time(sim_time + hw.offset_s)
                cyc = max(1.0, hw.cycle_s)
                nom_pos = (sim_time + hw.offset_s) % cyc
                cur_offset_pos = sum(
                    s.total_duration_s for s in hw.fixed_stages[: st_b2.stage_idx]
                ) + guard.elapsed_green_s
                delta_phi = (nom_pos - cur_offset_pos + cyc / 2.0) % cyc - (cyc / 2.0)

                if abs(delta_phi) <= max(dt, 2.0) and nom_stage.phase_id == cur_stage.phase_id:
                    st_b2.in_smooth_recovery = False
                    scale = 1.0
                    mode_str = "ACTUATED_COORD"
                else:
                    # Smooth +20% Dwell/Extend when ahead vs -17% Compress when lagging
                    scale = (
                        self.max_expand_factor
                        if delta_phi < 0.0
                        else self.max_compress_factor
                    )
                    mode_str = "SMOOTH_RECOVERY"
            else:
                scale = 1.0
                mode_str = "ACTUATED_COORD"

            target_green = self._stage_target_green_s(hw, cur_stage, scale)
            active_rts = hw.active_phase_to_routes.get(cur_stage.phase_id, ())
            has_cw = bool(set(active_rts) & hw.crossing_route_ids)
            active_q = sum(
                tel_map[r].queued_vehicles
                for r in active_rts
                if r in tel_map and r not in hw.crossing_route_ids
            )
            other_waiting = any(
                tel_map[r].queued_vehicles > 0
                for r in tel_map
                if r not in active_rts and r not in hw.crossing_route_ids
            )

            in_green = guard.guard_state.name.startswith("GREEN")
            should_advance = False
            if in_green:
                if guard.elapsed_green_s >= target_green - 1e-9:
                    should_advance = True
                elif (
                    mode_str == "ACTUATED_COORD"
                    and not has_cw
                    and guard.elapsed_green_s >= self.kernel_config.g_min_s - 1e-9
                    and active_q == 0
                    and other_waiting
                    and not ped_clearance_by_tls.get(tls_id, False)
                ):
                    # Actuated gap-out when current green movements are empty and side street waits
                    should_advance = True

            req_phase = nxt_stage.phase_id if should_advance else cur_stage.phase_id
            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=req_phase,
                mode=mode_str,
                is_preemptive_isr=False,
                irq_trigger_time=st_b2.irq_trigger_time,
                ev_clear_time=st_b2.ev_clear_time,
                d_k=0.0,
                m_k_eff=min_base_loss,
            )

        return decisions
