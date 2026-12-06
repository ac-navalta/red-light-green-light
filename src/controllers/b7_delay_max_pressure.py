"""Baseline B7: delay-based max pressure D-MP (Liu & Gayah 2022, Transportation Research Part C 143:103803).

Identical to B6_MaxPressure (saturation-weighted phase choice, T_MP decision slots, SafetyGuard,
B2-style 100 m local EV preemption with no recovery, no debt) except that both pressure terms are
delays accumulated over the last decision interval T_MP, in vehicle-seconds:

    w_k = R_k - C_k
    R_k = sum over the steps in the last T_MP of  (route queue count) x step length
    C_k = sum over the same steps of  (mean downstream E2 jam count) x step length

The per-step counts are the shared telemetry every controller uses (`collect_telemetry` in
`src/controllers/base.py`): queue count = reward_r (crosswalks: ceil(n_waiting / 6) vehicle
equivalents), downstream count = cost_c. The window holds the last round(T_MP / step) steps; before
it has filled (simulation start) it sums the steps seen so far.
"""

from __future__ import annotations

import dataclasses
from collections import deque
from collections.abc import Mapping

from src.controllers.b6_max_pressure import B6MaxPressureController
from src.controllers.backend import EVSnapshot, VehicleSnapshot
from src.controllers.base import JunctionTickDecision
from src.kernel.schemas import ApproachingEV, ApproachTelemetry


class B7DelayMaxPressureController(B6MaxPressureController):
    """Liu & Gayah (2022) D-MP: R_k and C_k are queue delays integrated over the last T_MP."""

    controller_name: str = "B7_DelayMP"
    mode_name: str = "DELAY_MAX_PRESSURE"

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._window_steps: int = max(1, round(self.mp_slot_s / self.run_config.step_length_s))
        # Per (tls, route): (queue count x dt, downstream jam count x dt) for each step in the window
        self._delay_window: dict[str, dict[int, deque[tuple[float, float]]]] = {
            tid: {r_id: deque(maxlen=self._window_steps) for r_id in self.hardware[tid].route_ids}
            for tid in self.all_tls_ids
        }

    def _accumulate_delays(
        self, telemetry_by_tls: Mapping[str, Mapping[int, ApproachTelemetry]], dt: float
    ) -> None:
        """Append this step's (R x dt, C x dt) to every route's T_MP window."""
        for tls_id, windows in self._delay_window.items():
            tel_map = telemetry_by_tls.get(tls_id, {})
            for r_id, win in windows.items():
                tel = tel_map.get(r_id)
                if tel is None:
                    win.append((0.0, 0.0))
                else:
                    win.append((float(tel.reward_r) * dt, float(tel.cost_c) * dt))

    def _pressure_telemetry(
        self, tls_id: str, tel_map: dict[int, ApproachTelemetry]
    ) -> Mapping[int, ApproachTelemetry]:
        """R_k, C_k = queue and downstream delays [veh*s] summed over the last T_MP."""
        windows = self._delay_window[tls_id]
        out: dict[int, ApproachTelemetry] = {}
        for r_id, tel in tel_map.items():
            win = windows.get(r_id, ())
            r_k = sum(r for r, _ in win)
            c_k = sum(c for _, c in win)
            out[r_id] = dataclasses.replace(tel, reward_r=float(r_k), cost_c=float(c_k))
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
        self._accumulate_delays(telemetry_by_tls, dt)
        return super()._decide_step(
            sim_time, dt, telemetry_by_tls, evs_by_tls, delayed_ev_snapshots, raw_vehicles,
            ped_clearance_by_tls,
        )
