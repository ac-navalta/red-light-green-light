"""Baseline B1: Coordinated Fixed-Time Traffic Signal Controller (B1_FT)."""

from __future__ import annotations

from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import (
    BaseSignalController,
    JunctionTickDecision,
    ceil_to_step,
    clamp_grade,
)
from src.kernel.safety_guard import (
    SafetyGuard,
    compute_all_red_interval,
    compute_yellow_interval,
)
from src.kernel.schemas import ApproachingEV, ApproachTelemetry


def _trim_greens_round_robin(
    greens: dict[int, float],
    eligible_pids: list[int],
    floors_by_pid: dict[int, float],
    remaining_extra: float,
    dt: float,
) -> float:
    """Trim green splits in discrete `dt` steps while respecting phase floors."""
    while remaining_extra >= dt - 1e-9 and eligible_pids:
        trimmed_any = False
        for pid in eligible_pids:
            if remaining_extra < dt - 1e-9:
                break
            if greens[pid] - dt >= floors_by_pid[pid] - 1e-9:
                greens[pid] = round(greens[pid] - dt, 6)
                remaining_extra = max(0.0, round(remaining_extra - dt, 6))
                trimmed_any = True
        if not trimmed_any:
            break
    return remaining_extra


class B1FixedTimeController(BaseSignalController):
    """Coordinated Fixed-Time control following .net.xml green splits and offsets."""

    controller_name: str = "B1_FT"

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        dt = max(1e-6, float(self.run_config.step_length_s))
        g_min = float(self.kernel_config.g_min_s)

        edge_weight: dict[str, float] = {}
        for odr in self.meta.od_routes:
            for e_id in odr.edges:
                edge_weight[e_id] = edge_weight.get(e_id, 0.0) + float(odr.weight)
        for ev_e in tuple(self.meta.primary_ev_edges) + tuple(self.meta.reverse_ev_edges):
            edge_weight[ev_e] = max(edge_weight.get(ev_e, 0.0), 0.01)

        self._stage_idx_by_tls: dict[str, int] = {}
        self._target_green_by_tls: dict[str, dict[int, float]] = {}

        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            if not hw.fixed_stages:
                self._stage_idx_by_tls[tls_id] = 0
                self._target_green_by_tls[tls_id] = {}
                continue

            jmeta = hw.meta
            greens: dict[int, float] = {
                st.phase_id: float(st.green_duration_s) for st in hw.fixed_stages
            }
            unloaded_pids: list[int] = []
            loaded_pairs: list[tuple[tuple[float, float, int], int]] = []
            scramble_pids: list[int] = []
            est_clr_by_pid: dict[int, float] = {}
            remaining_extra = 0.0

            for st in hw.fixed_stages:
                pid = st.phase_id
                rts = hw.active_phase_to_routes.get(pid, ())
                veh_speeds = [
                    float(jmeta.route_speeds_mps[r])
                    for r in rts
                    if r in jmeta.route_speeds_mps and r not in hw.crossing_route_ids
                ]
                veh_grades = [
                    clamp_grade(jmeta.route_grades[r])
                    for r in rts
                    if r in jmeta.route_grades and r not in hw.crossing_route_ids
                ]
                v_stage = max(veh_speeds) if veh_speeds else hw.default_veh_speed_mps
                g_stage = min(veh_grades) if veh_grades else 0.0

                est_y = ceil_to_step(compute_yellow_interval(v_stage, g_stage), dt)
                est_ar = ceil_to_step(
                    compute_all_red_interval(v_stage, jmeta.intersection_width_m), dt
                )
                est_fdw = (
                    hw.max_fdw_clear_s.get(pid, 0.0)
                    if pid in hw.scramble_phase_ids
                    else 0.0
                )
                est_clr_by_pid[pid] = est_y + est_ar + est_fdw
                extra_s = max(
                    0.0,
                    est_clr_by_pid[pid] - (st.yellow_duration_s + st.all_red_duration_s),
                )
                remaining_extra += extra_s

                is_scramble = pid in hw.scramble_phase_ids
                if is_scramble:
                    scramble_pids.append(pid)
                else:
                    stage_edges = {
                        str(lid).rsplit("_", 1)[0]
                        for r in rts
                        for lid in jmeta.route_to_lanes.get(r, ())
                    }
                    stage_weight = sum(edge_weight.get(e_id, 0.0) for e_id in stage_edges)
                    if stage_weight <= 1e-9:
                        unloaded_pids.append(pid)
                    else:
                        webster_ratio = stage_weight / max(1.0, float(st.green_duration_s))
                        loaded_pairs.append(
                            ((webster_ratio, -float(st.green_duration_s), pid), pid)
                        )

            loaded_pairs.sort(key=lambda item: item[0])
            loaded_pids = [pid for _, pid in loaded_pairs]

            # Standard HCM minimum-recall timing: cap unloaded vehicular stages at G_min
            # on active intersections so zero-demand approaches do not bloat red dwell.
            if loaded_pids and unloaded_pids:
                for pid in unloaded_pids:
                    saved = max(0.0, greens[pid] - g_min)
                    greens[pid] = g_min
                    remaining_extra = max(0.0, round(remaining_extra - saved, 6))

            if remaining_extra >= dt - 1e-9:
                g_min_floors = {st.phase_id: g_min for st in hw.fixed_stages}
                remaining_extra = _trim_greens_round_robin(
                    greens, unloaded_pids, g_min_floors, remaining_extra, dt
                )
                remaining_extra = _trim_greens_round_robin(
                    greens, loaded_pids, g_min_floors, remaining_extra, dt
                )
                _trim_greens_round_robin(
                    greens, scramble_pids, g_min_floors, remaining_extra, dt
                )

            self._target_green_by_tls[tls_id] = greens

            actual_cycle_s = sum(
                greens[st.phase_id] + est_clr_by_pid.get(st.phase_id, 0.0)
                for st in hw.fixed_stages
            )
            cyc = max(1.0, actual_cycle_s)
            pos = (-hw.offset_s) % cyc
            cursor = 0.0
            chosen_idx = 0
            chosen_stage = hw.fixed_stages[0]
            stage_elapsed = 0.0
            for idx, st in enumerate(hw.fixed_stages):
                stage_total = greens[st.phase_id] + est_clr_by_pid.get(st.phase_id, 0.0)
                end_stage = cursor + stage_total
                if pos < end_stage - 1e-9:
                    chosen_idx = idx
                    chosen_stage = st
                    stage_elapsed = max(0.0, pos - cursor)
                    break
                cursor = end_stage
            chosen_green = greens.get(chosen_stage.phase_id, chosen_stage.green_duration_s)
            init_elapsed_green = max(
                0.0, min(stage_elapsed, max(0.0, chosen_green - 1.0))
            )
            self.runtime[tls_id].safety_guard = SafetyGuard(
                initial_phase_id=chosen_stage.phase_id,
                config=self.kernel_config,
                initial_elapsed_green_s=init_elapsed_green,
                enable_commit_retarget=self.run_config.enable_commit_retarget,
            )
            self.runtime[tls_id].last_green_state_emitted = hw.green_walk_states.get(
                chosen_stage.phase_id, "G" * hw.num_links
            )
            self._stage_idx_by_tls[tls_id] = chosen_idx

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

            active_pid = guard.active_phase_id
            for i, st in enumerate(hw.fixed_stages):
                if st.phase_id == active_pid:
                    self._stage_idx_by_tls[tls_id] = i
                    break

            cur_stage = (
                hw.fixed_stages[self._stage_idx_by_tls[tls_id]]
                if hw.fixed_stages
                else None
            )
            if cur_stage is not None and hw.fixed_stages:
                target_green = self._target_green_by_tls[tls_id].get(
                    cur_stage.phase_id, cur_stage.green_duration_s
                )
                if (
                    guard.guard_state.name.startswith("GREEN")
                    and guard.elapsed_green_s >= target_green - 1e-9
                ):
                    req_phase = hw.next_stage_after(cur_stage.phase_id).phase_id
                elif not guard.guard_state.name.startswith("GREEN"):
                    req_phase = guard.latched_target_phase_id
                else:
                    req_phase = cur_stage.phase_id
            else:
                req_phase = active_pid

            min_base_loss = min(
                (t.cost_c - t.reward_r for t in tel_map.values()),
                default=0.0,
            )
            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=req_phase,
                mode="FIXED_TIME",
                is_preemptive_isr=False,
                irq_trigger_time=None,
                ev_clear_time=None,
                d_k=0.0,
                m_k_eff=min_base_loss,
            )

        return decisions
