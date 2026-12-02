"""Milestone 4 verification: RQ4 sweep knobs (V2X latency compensation, CV queue sensing, dt=0.5 s)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from src.kernel import (
    ApproachingEV,
    ApproachTelemetry,
    KernelConfig,
    compute_lookahead_envelope,
    evaluate_lookahead_and_spillback,
)


_CRUISE = 16.67


@pytest.mark.parametrize("tau_s", [0.1, 0.25, 0.5])
def test_latency_compensation_flag_and_dt1_cancellation(tau_s: float) -> None:
    """Delta_comm = tau*EVS widens DD* only when compensated. At dt = 1.0 s the sub-step BSM lag
    adds the same tau*v to the sensed distance, so compensated triggering coincides with tau = 0
    whenever v_EV >= the cruise floor; the uncompensated kernel triggers tau*v late."""
    tel = {13: ApproachTelemetry.from_counts(13, queued_vehicles=4)}
    dd0 = compute_lookahead_envelope(4, _CRUISE, r_cs_s=5.0).dd_star_m
    for d_true in np.linspace(dd0 - 12.0, dd0 + 12.0, 49):
        def fires(tau: float, comp: bool, d_sensed: float) -> bool:
            ev = ApproachingEV("ev", 13, d_sensed, _CRUISE)
            cfg = KernelConfig(tau_v2x_s=tau, latency_compensation=comp)
            return bool(evaluate_lookahead_and_spillback("J", [ev], tel, r_cs_s=5.0, config=cfg)[0])

        stale = d_true + tau_s * _CRUISE  # BSM is tau old -> EV appears farther upstream
        assert fires(tau_s, True, stale) == fires(0.0, True, d_true)
        if dd0 < d_true + tau_s * _CRUISE - 1e-6 and d_true <= dd0:
            assert not fires(tau_s, False, stale)  # Uncompensated: late trigger near the boundary


def test_queue_sensing_modes_and_ablation_config_propagation() -> None:
    from src.controllers import create_controller
    from src.controllers.backend import ControllerRunConfig

    halted = {"lane_in": [(10.0, False), (50.0, True), (120.0, False), (200.0, True)],
              "feeder": [(5.0, False), (6.0, True)]}

    def count(mode: str) -> int:
        ctrl = create_controller("GW_RTOS", "testbed_a",
                                 run_config=ControllerRunConfig(queue_sensing=mode, cv_detector_zone_m=80.0))
        return ctrl._sensed_queue_count(("lane_in",), ("feeder",), halted)

    # fusion: 2 halted inside the 80 m zone (any) + 1 CV beyond it + 1 CV on the feeder = 4
    assert count("fusion") == 4
    # v2x_only: CVs only (2 on the approach + 1 on the feeder) = 3
    assert count("v2x_only") == 3
    with pytest.raises(ValueError):
        create_controller("GW_RTOS", "testbed_a", run_config=ControllerRunConfig(queue_sensing="radar"))

    cfg = ControllerRunConfig(beta=2.0, latency_compensation=False, queue_sensing="fusion",
                              v2x_penetration=0.5, tau_v2x_s=0.25)
    a1 = create_controller("A1_NoDebt", "testbed_a", run_config=cfg)
    a2 = create_controller("A2_NoSpillback", "testbed_a", run_config=cfg)
    assert a1.run_config.beta == 0.0 and a1.run_config.queue_sensing == "fusion"
    assert a2.run_config.enable_spillback_gate is False and a2.run_config.beta == 2.0
    assert a1.kernel_config.latency_compensation is False and a2.kernel_config.tau_v2x_s == 0.25


def test_half_step_fusion_uncompensated_end_to_end(tmp_path: Path) -> None:
    """Integration: GW_RTOS at dt = 0.5 s, fusion sensing (p = 50%), uncompensated tau = 500 ms
    (a true 1-tick FIFO delay) through the spawn-pool batch engine; SafetyGuard on a 0.5 s grid."""
    import json

    from src.batch.runner import make_job, read_record, run_batch

    job = make_job("GW_RTOS", "testbed_a", "vc_082", "burst_3ev", "ped_los_e", 1002,
                   sim_horizon_s=1000.0, step_length_s=0.5, queue_sensing="fusion",
                   v2x_penetration=0.5, tau_v2x_s=0.5, latency_compensation=False)
    run_batch([job], tmp_path, workers=1, log=lambda _m: None)
    rec = read_record(job, tmp_path)
    assert rec is not None and rec["status"] in {"ok", "flagged"}, rec and rec.get("error")
    assert rec["collisions"] == 0 and rec["safety_violations"] == 0
    assert rec["kernel_csv_rows"] == 4 * int(1000.0 / 0.5)  # 4 TLS x 2,000 half-second ticks
    summary = json.loads(job.metrics_path(tmp_path).read_text(encoding="utf-8"))["kernel_summary"]
    assert summary["step_length_s"] == 0.5 and summary["tau_v2x_s"] == 0.5
    yellows = [y for ys in summary["emitted_yellow_durations_by_tls"].values() for y in ys]
    assert yellows and all(y >= 3.0 - 1e-9 and abs(y / 0.5 - round(y / 0.5)) < 1e-9 for y in yellows)
