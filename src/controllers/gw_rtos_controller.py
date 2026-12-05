"""GreenWave-RTOS controller wrapper and ablations (GW_RTOS, A1_NoDebt, A2_NoSpillback, A3_NoR2)."""

from __future__ import annotations

import dataclasses

from src.controllers.backend import ControllerRunConfig, EVSnapshot, VehicleSnapshot
from src.controllers.base import BaseSignalController, JunctionTickDecision
from src.kernel.scheduler import GreenWaveKernel
from src.kernel.schemas import (
    ApproachingEV,
    ApproachTelemetry,
    GuardState,
    KernelConfig,
    PreFlushRequest,
)


class GreenWaveRTOSController(BaseSignalController):
    """Full 5-Pillar GreenWave-RTOS scheduler managing inter-junction spillback cascades."""

    controller_name: str = "GW_RTOS"

    def __init__(
        self,
        testbed: str,
        run_config: ControllerRunConfig | None = None,
        use_libsumo: bool | None = None,
        gui: bool = False,
        **kwargs,  # type: ignore[no-untyped-def]
    ) -> None:
        effective_cfg = self._normalize_run_config(run_config or ControllerRunConfig())
        super().__init__(
            testbed=testbed,
            run_config=effective_cfg,
            use_libsumo=use_libsumo,
            gui=gui,
            **kwargs,
        )

        # Kernel-owned config (preserving exact beta / spillback ablation parameters)
        self.kernels: dict[str, GreenWaveKernel] = {}
        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            init_stage, _ = hw.stage_at_cycle_time(hw.offset_s)
            self.kernels[tls_id] = GreenWaveKernel(
                tls_id=tls_id,
                route_ids=hw.route_ids,
                compatibility_matrix=hw.active_compatibility_matrix,
                phase_to_routes=hw.active_phase_to_routes,
                initial_phase_id=init_stage.phase_id,
                config=self.kernel_config,
                enable_commit_retarget=self.run_config.enable_commit_retarget,
            )

        self._pending_preflush_by_tls: dict[str, list[PreFlushRequest]] = {
            tid: [] for tid in self.all_tls_ids
        }
        self._max_beta_times_debt: float = 0.0

    @classmethod
    def _normalize_run_config(cls, cfg: ControllerRunConfig) -> ControllerRunConfig:
        return cfg

    def get_active_phase_id(self, tls_id: str) -> int:
        return self.kernels[tls_id].safety_guard.active_phase_id

    def get_guard_state(self, tls_id: str) -> GuardState:
        return self.kernels[tls_id].safety_guard.guard_state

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
        next_preflush_by_tls: dict[str, list[PreFlushRequest]] = {
            tid: [] for tid in self.all_tls_ids
        }

        # Map each EV's next_tls -> route_id at downstream target junctions for accurate pre-flush
        ev_route_lookup: dict[tuple[str, str], int] = {}
        for tid, ev_list in evs_by_tls.items():
            for ev in ev_list:
                ev_route_lookup[(ev.ev_id, tid)] = ev.route_id

        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            rt_state = self.runtime[tls_id]
            kernel = self.kernels[tls_id]
            active_pid = kernel.safety_guard.active_phase_id
            tel_for_kernel = telemetry_by_tls[tls_id]
            if (
                active_pid in hw.scramble_phase_ids
                and rt_state.walk_elapsed_s >= hw.max_walk_window_s.get(active_pid, 18.0) - 1e-9
            ):
                # Force completed Exclusive Ped Scramble phase to yield to vehicles rather than
                # lingering in all-red FDW under residual pedestrian debt D_k.
                tel_copy = dict(tel_for_kernel)
                for r_id in hw.active_phase_to_routes.get(active_pid, ()):
                    if r_id in tel_copy:
                        old_t = tel_copy[r_id]
                        tel_copy[r_id] = ApproachTelemetry(
                            route_id=old_t.route_id,
                            queued_vehicles=0,
                            cost_c=1e6,
                            reward_r=0.0,
                            downstream_occupancy=0.0,
                            approach_speed_mps=old_t.approach_speed_mps,
                            approach_grade=old_t.approach_grade,
                        )
                tel_for_kernel = tel_copy

            k_out = kernel.step(
                sim_time=sim_time,
                dt=dt,
                telemetry_by_route=tel_for_kernel,
                approaching_evs=evs_by_tls.get(tls_id, ()),
                incoming_preflush_requests=self._pending_preflush_by_tls.get(tls_id, ()),
                ped_clearance_active=ped_clearance_by_tls.get(tls_id, False),
                intersection_width_m=hw.meta.intersection_width_m,
            )

            beta_d = self.kernel_config.beta * k_out.d_k_max
            if beta_d > self._max_beta_times_debt:
                self._max_beta_times_debt = beta_d

            # Deliver any downstream spillback pre-flush cascades to target TLS
            for req in k_out.cascade_requests:
                dst_tls = req.target_junction_id
                if dst_tls not in next_preflush_by_tls:
                    continue
                target_route = ev_route_lookup.get(
                    (req.source_ev_id, dst_tls),
                    self.downstream_flushing_route_by_junction.get(
                        (dst_tls, req.congested_route_id),
                        req.congested_route_id,
                    ),
                )
                next_preflush_by_tls[dst_tls].append(
                    PreFlushRequest(
                        source_junction_id=req.source_junction_id,
                        target_junction_id=dst_tls,
                        congested_route_id=int(target_route),
                        downstream_occupancy=req.downstream_occupancy,
                        source_ev_id=req.source_ev_id,
                        tier=req.tier,
                    )
                )

            decisions[tls_id] = JunctionTickDecision(
                requested_phase_id=k_out.requested_phase_id,
                mode=k_out.mode.value,
                is_preemptive_isr=(k_out.mode.value in {"EV_PREEMPT_ISR", "PRE_FLUSH_IRQ"}),
                irq_trigger_time=k_out.irq_trigger_time,
                ev_clear_time=k_out.ev_clear_time,
                d_k=k_out.d_k_max,
                m_k_eff=k_out.m_k_eff_min,
                precomputed_kernel_output=k_out,
            )

        self._pending_preflush_by_tls = next_preflush_by_tls
        return decisions

    def _r2_retargets_total(self) -> int:
        """GW-family controllers commit phases through each kernel's own SafetyGuard; the runtime
        guards are not stepped, so they are counted too only for completeness (always 0)."""
        return super()._r2_retargets_total() + sum(
            k.safety_guard.r2_retargets for k in getattr(self, "kernels", {}).values()
        )

    def _collect_controller_summary(self) -> dict[str, object]:
        summary = super()._collect_controller_summary()
        summary["max_beta_times_debt"] = round(self._max_beta_times_debt, 6)
        return summary


class A1NoDebtController(GreenWaveRTOSController):
    """Ablation A1: GreenWave-RTOS with Green-Time Debt compensation disabled (beta = 0)."""

    controller_name: str = "A1_NoDebt"

    @classmethod
    def _normalize_run_config(cls, cfg: ControllerRunConfig) -> ControllerRunConfig:
        return dataclasses.replace(cfg, beta=0.0)


class A2NoSpillbackController(GreenWaveRTOSController):
    """Ablation A2: GreenWave-RTOS with Downstream Spillback Gate disabled."""

    controller_name: str = "A2_NoSpillback"

    @classmethod
    def _normalize_run_config(cls, cfg: ControllerRunConfig) -> ControllerRunConfig:
        return dataclasses.replace(cfg, enable_spillback_gate=False)


class A3NoR2Controller(GreenWaveRTOSController):
    """Ablation A3: GreenWave-RTOS with R2 commit-point retargeting disabled in its SafetyGuards.

    Everything else is GW_RTOS (beta* via the run config, spillback gate on); at the all-red
    commit point the guard commits the phase latched before the interrupt. Clearance intervals
    are unchanged.
    """

    controller_name: str = "A3_NoR2"

    @classmethod
    def _normalize_run_config(cls, cfg: ControllerRunConfig) -> ControllerRunConfig:
        return dataclasses.replace(cfg, enable_commit_retarget=False)
