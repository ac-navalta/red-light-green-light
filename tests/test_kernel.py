"""Milestone 1 verification suite for the pure-Python GreenWave-RTOS kernel."""

from __future__ import annotations

import dataclasses
import math
import random
from pathlib import Path

import numpy as np
import pytest

from src.kernel import (
    ApproachingEV,
    ApproachTelemetry,
    CriticalityTier,
    DebtLedger,
    EVInterruptRequest,
    GreenWaveKernel,
    KernelConfig,
    KernelMode,
    MixedCriticalityArbiter,
    PreFlushRequest,
    SafetyGuard,
    SignalIndication,
    build_canonical_16route_compatibility,
    compute_all_red_interval,
    compute_lookahead_envelope,
    compute_yellow_interval,
    evaluate_lookahead_and_spillback,
    select_greedy_compatible_routes,
    theoretical_max_starvation_cycles,
)
from src.utils.sumo_env import verify_environment


def test_environment_stack_verified() -> None:
    """Verify Python >= 3.10, eclipse-sumo binaries, traci, libsumo, and scientific stack."""
    info = verify_environment()
    assert "SUMO" in info["sumo_version"]
    for required_pkg in (
        "traci",
        "libsumo",
        "sumolib",
        "numpy",
        "scipy",
        "pandas",
        "statsmodels",
        "matplotlib",
        "pytest",
    ):
        assert required_pkg in info["packages"]


def test_formal_spec_completeness() -> None:
    """Verify docs/formal_spec.md contains all 4 routines, FSMs, m_max proof, and O(P^2) proof."""
    spec_path = Path(__file__).resolve().parents[1] / "docs" / "formal_spec.md"
    assert spec_path.exists()
    text = spec_path.read_text(encoding="utf-8")
    for token in (
        "Lookahead_Spillback_Monitor",
        "MixedCriticality_EV_Arbiter",
        "Safety_ContextSwitch_Guard",
        "DebtCompensated_DynamicGreedy_Step",
        "stateDiagram-v2",
        "Theorem 1",
        "m_{\\max}",
        "Theorem 2",
        "\\mathcal{O}(P^2)",
    ):
        assert token in text, f"Missing required specification section/token: {token}"


@pytest.mark.parametrize(
    ("queued_c", "exp_q_len", "exp_et_kin", "exp_dd_kin", "exp_et_hcm", "exp_dd_star"),
    [
        (0, 0.0, 5.00, 55.5, 5.00, 55.5),
        (5, 35.0, 10.83, 120.4, 16.47, 183.0),
        (10, 72.5, 17.08, 189.8, 25.95, 288.3),
        (15, 110.0, 23.33, 259.2, 35.42, 393.5),
        (20, 147.5, 29.58, 328.7, 44.89, 498.8),
    ],
)
def test_hcm_lookahead_analytical_table(
    queued_c: int,
    exp_q_len: float,
    exp_et_kin: float,
    exp_dd_kin: float,
    exp_et_hcm: float,
    exp_dd_star: float,
) -> None:
    """Verify Pillar 1 lookahead envelope against Blueprint Section 2.1 analytical table."""
    evs_mps = 40.0 / 3.6  # 11.111... m/s
    r_cs_s = 5.0
    env = compute_lookahead_envelope(
        queued_vehicles=queued_c,
        ev_speed_mps=evs_mps,
        r_cs_s=r_cs_s,
        tau_v2x_s=0.0,
    )
    assert env.q_len_m == pytest.approx(exp_q_len, abs=1e-6)
    assert env.et_kin_s == pytest.approx(exp_et_kin, abs=0.02)
    assert (env.et_kin_s * evs_mps) == pytest.approx(exp_dd_kin, abs=0.2)
    assert env.et_hcm_s == pytest.approx(exp_et_hcm, abs=0.02)
    assert env.et_star_s == pytest.approx(exp_et_hcm, abs=0.02)
    assert env.dd_star_m == pytest.approx(exp_dd_star, abs=0.2)


@pytest.mark.parametrize("tau_ms", [0, 100, 250, 500])
def test_v2x_latency_lookahead_compensation(tau_ms: int) -> None:
    """Verify V2X communication latency tau_V2X expands DD* linearly by tau_V2X * EVS."""
    evs_mps = 40.0 / 3.6
    tau_s = tau_ms / 1000.0
    base = compute_lookahead_envelope(queued_vehicles=10, ev_speed_mps=evs_mps, r_cs_s=5.0, tau_v2x_s=0.0)
    delayed = compute_lookahead_envelope(
        queued_vehicles=10, ev_speed_mps=evs_mps, r_cs_s=5.0, tau_v2x_s=tau_s
    )
    assert delayed.dd_star_m - base.dd_star_m == pytest.approx(tau_s * evs_mps, abs=1e-9)


def test_downstream_spillback_gate_and_a2_ablation() -> None:
    """Verify Downstream Spillback Gate emits cascaded pre-flush IRQ unless disabled (A2_NoSpillback)."""
    telemetry = {
        1: ApproachTelemetry.from_counts(
            route_id=1,
            queued_vehicles=8,
            downstream_vehicles=18,
            downstream_occupancy=0.60,  # raw E2 body coverage (caps at 0.667; not the gate signal)
            downstream_jam_ratio=0.78,  # Pillar 3 spatial queue-storage ratio
        )
    }
    ev = ApproachingEV(
        ev_id="ev_1",
        route_id=1,
        distance_to_stop_m=200.0,
        speed_mps=40.0 / 3.6,
        tier=CriticalityTier.TIER_1_LIFE_SAFETY,
        downstream_junction_id="TLS_J2",
    )

    # Full GW_RTOS config -> triggers both local IRQ and downstream cascade to TLS_J2
    irqs_on, cascades_on = evaluate_lookahead_and_spillback(
        junction_id="TLS_J1",
        approaching_evs=[ev],
        telemetry_by_route=telemetry,
        r_cs_s=5.0,
        config=KernelConfig(enable_spillback_gate=True, spillback_occ_threshold=0.75),
    )
    assert len(irqs_on) == 1
    assert len(cascades_on) == 1
    assert cascades_on[0].target_junction_id == "TLS_J2"

    # The gate reads the spatial jam ratio only: high raw occupancy with no standing queue is inert
    occ_only = {1: dataclasses.replace(telemetry[1], downstream_occupancy=0.95, downstream_jam_ratio=0.0)}
    _, cascades_occ_only = evaluate_lookahead_and_spillback(
        junction_id="TLS_J1",
        approaching_evs=[ev],
        telemetry_by_route=occ_only,
        r_cs_s=5.0,
        config=KernelConfig(enable_spillback_gate=True, spillback_occ_threshold=0.75),
    )
    assert cascades_occ_only == []

    # Downstream kernel enters PRE_FLUSH_IRQ when receiving cascade request
    downstream_kernel = GreenWaveKernel(tls_id="TLS_J2", initial_phase_id=2)
    step_out = downstream_kernel.step(
        sim_time=100.0,
        dt=1.0,
        telemetry_by_route=telemetry,
        approaching_evs=[],
        incoming_preflush_requests=cascades_on,
    )
    assert step_out.mode == KernelMode.PRE_FLUSH_IRQ
    assert step_out.requested_phase_id == 0  # Phase 0 serves congested route 1

    # A2_NoSpillback ablation -> zero cascades emitted and PRE_FLUSH_IRQ suppressed
    a2_cfg = KernelConfig(enable_spillback_gate=False)
    irqs_off, cascades_off = evaluate_lookahead_and_spillback(
        junction_id="TLS_J1",
        approaching_evs=[ev],
        telemetry_by_route=telemetry,
        r_cs_s=5.0,
        config=a2_cfg,
    )
    assert len(irqs_off) == 1
    assert len(cascades_off) == 0

    a2_kernel = GreenWaveKernel(tls_id="TLS_J2", initial_phase_id=2, config=a2_cfg)
    a2_out = a2_kernel.step(
        sim_time=100.0,
        dt=1.0,
        telemetry_by_route=telemetry,
        approaching_evs=[],
        incoming_preflush_requests=cascades_on,
    )
    assert a2_out.mode == KernelMode.NORMAL_GREEDY


@pytest.mark.parametrize(
    ("speed_kmh", "grade_dec", "exp_yellow", "exp_allred"),
    [
        (30.0, 0.00, 3.00, 2.28),
        (40.0, 0.00, 3.00, 1.71),
        (40.0, -0.05, 3.17, 1.71),
        (50.0, 0.00, 3.28, 1.37),
        (50.0, -0.05, 3.71, 1.37),
    ],
)
def test_ite_yellow_and_allred_benchmarks(
    speed_kmh: float,
    grade_dec: float,
    exp_yellow: float,
    exp_allred: float,
) -> None:
    """Verify Pillar 2 ITE/NCHRP 812 kinematic clearance intervals against Blueprint Section 2.2."""
    v_mps = speed_kmh / 3.6
    y_s = compute_yellow_interval(v_mps, grade_decimal=grade_dec)
    ar_s = compute_all_red_interval(v_mps, intersection_width_m=14.0)
    assert y_s == pytest.approx(exp_yellow, abs=0.01)
    assert ar_s == pytest.approx(exp_allred, abs=0.01)


@pytest.mark.parametrize("dt", [1.0, 0.5])
def test_safety_guard_adversarial_zero_bypass(dt: float) -> None:
    """Fuzz SafetyGuard over 10,000 adversarial steps; verify 0 safety invariant violations."""
    rng = random.Random(20261201)
    guard = SafetyGuard(initial_phase_id=0)

    prev_indication = SignalIndication.GREEN
    prev_phase = 0
    green_run_s = 0.0
    yellow_run_s = 0.0
    allred_run_s = 0.0
    active_req_y = 3.0
    active_req_ar = 1.0

    for _ in range(5000):
        req_phase = rng.randint(0, 7)
        ped_active = rng.random() < 0.25
        speed_mps = rng.choice([30.0 / 3.6, 40.0 / 3.6, 50.0 / 3.6])
        grade = rng.choice([0.0, -0.03, -0.05])

        dec = guard.step(
            requested_phase_id=req_phase,
            dt=dt,
            ped_clearance_active=ped_active,
            approach_speed_mps=speed_mps,
            approach_grade=grade,
            intersection_width_m=14.0,
            is_preemptive_isr=True,
        )

        assert dec.safety_violations == 0
        assert dec.yellow_allred_check is True

        # Invariant 1: Never jump directly from GREEN(p1) to GREEN(p2 != p1)
        if prev_indication == SignalIndication.GREEN and dec.indication == SignalIndication.GREEN:
            assert dec.emitted_phase_id == prev_phase

        # Invariant 2: Never leave GREEN while ped_clearance_active is True or green_run_s < 7.0s
        if prev_indication == SignalIndication.GREEN and dec.indication == SignalIndication.YELLOW:
            assert not ped_active
            assert green_run_s >= 7.0 - 1e-9
            active_req_y = dec.required_yellow_s
            active_req_ar = dec.required_all_red_s

        # Invariant 3: Never leave YELLOW before required_yellow_s has fully elapsed
        if prev_indication == SignalIndication.YELLOW and dec.indication == SignalIndication.ALL_RED:
            assert yellow_run_s >= active_req_y - 1e-9

        # Invariant 4: Never leave ALL_RED before required_all_red_s has fully elapsed
        if prev_indication == SignalIndication.ALL_RED and dec.indication == SignalIndication.GREEN:
            assert allred_run_s >= active_req_ar - 1e-9

        # Accumulate displayed run durations
        if dec.indication == SignalIndication.GREEN:
            green_run_s = green_run_s + dt if prev_indication == SignalIndication.GREEN else dt
            yellow_run_s = 0.0
            allred_run_s = 0.0
        elif dec.indication == SignalIndication.YELLOW:
            yellow_run_s = yellow_run_s + dt if prev_indication == SignalIndication.YELLOW else dt
        elif dec.indication == SignalIndication.ALL_RED:
            allred_run_s = allred_run_s + dt if prev_indication == SignalIndication.ALL_RED else dt

        prev_indication = dec.indication
        prev_phase = dec.emitted_phase_id


def _drive_clearance(guard: SafetyGuard, req: int, isr: bool, dt: float) -> tuple[int, int, object]:
    """Step until GREEN is re-emitted; return (yellow ticks, all-red ticks, final decision)."""
    n_y = n_ar = 0
    for _ in range(100):
        dec = guard.step(requested_phase_id=req, dt=dt, approach_speed_mps=40.0 / 3.6,
                         intersection_width_m=24.2, is_preemptive_isr=isr)
        if dec.indication == SignalIndication.YELLOW:
            n_y += 1
        elif dec.indication == SignalIndication.ALL_RED:
            n_ar += 1
        else:
            return n_y, n_ar, dec
    raise AssertionError("clearance never completed")


@pytest.mark.parametrize("dt", [1.0, 0.5])
def test_r2_preemptive_commit_point_retarget(dt: float) -> None:
    """R2: an ISR arriving during a background Y/AR commits the EV phase after FULL Y + AR."""
    guard = SafetyGuard(initial_phase_id=2, initial_elapsed_green_s=20.0)
    first = guard.step(requested_phase_id=0, dt=dt, approach_speed_mps=40.0 / 3.6,
                       intersection_width_m=24.2, is_preemptive_isr=False)
    assert first.indication == SignalIndication.YELLOW  # Greedy starts leaving EV phase 2
    y_req, ar_req = first.required_yellow_s, first.required_all_red_s

    n_y, n_ar, dec = _drive_clearance(guard, req=2, isr=True, dt=dt)  # EV ISR wants phase 2
    assert (1 + n_y) * dt >= y_req - 1e-9      # Yellow never shortened
    assert n_ar * dt >= ar_req - 1e-9          # All-red never shortened
    assert dec.emitted_phase_id == 2 and dec.phase_switched is True
    assert dec.safety_violations == 0 and dec.yellow_allred_check is True

    # Re-committed green is a fresh interval protected by G_min
    for _ in range(int(round(6.0 / dt))):
        held = guard.step(requested_phase_id=0, dt=dt, is_preemptive_isr=True)
        assert held.indication == SignalIndication.GREEN and held.emitted_phase_id == 2


def test_r2_non_preemptive_requests_still_commit_latched_target() -> None:
    """R2 applies only to preemptive IRQs; background requests mid-clearance are ignored."""
    guard = SafetyGuard(initial_phase_id=2, initial_elapsed_green_s=20.0)
    guard.step(requested_phase_id=0, dt=1.0, is_preemptive_isr=False)
    _, _, dec = _drive_clearance(guard, req=3, isr=False, dt=1.0)
    assert dec.emitted_phase_id == 0


@pytest.mark.parametrize("dt", [1.0, 0.5])
def test_r2_fuzz_random_isr_flags_zero_violations(dt: float) -> None:
    """Fuzz the guard with random ISR flags/targets: retargeting never bypasses an invariant."""
    rng = random.Random(20261203)
    guard = SafetyGuard(initial_phase_id=0)
    prev = SignalIndication.GREEN
    prev_phase = 0
    g_run = y_run = ar_run = 0.0
    req_y = 3.0
    req_ar = 1.0
    for _ in range(10000):
        ped = rng.random() < 0.2
        dec = guard.step(requested_phase_id=rng.randint(0, 3), dt=dt, ped_clearance_active=ped,
                         approach_speed_mps=rng.choice([8.33, 11.11, 13.89]),
                         approach_grade=rng.choice([0.0, -0.05]), intersection_width_m=24.2,
                         is_preemptive_isr=rng.random() < 0.5)
        assert dec.safety_violations == 0 and dec.yellow_allred_check is True
        if prev == SignalIndication.GREEN and dec.indication == SignalIndication.GREEN:
            assert dec.emitted_phase_id == prev_phase
        if prev == SignalIndication.GREEN and dec.indication == SignalIndication.YELLOW:
            assert not ped and g_run >= 7.0 - 1e-9
            req_y, req_ar = dec.required_yellow_s, dec.required_all_red_s
        if prev == SignalIndication.YELLOW and dec.indication == SignalIndication.ALL_RED:
            assert y_run >= req_y - 1e-9
        if prev == SignalIndication.ALL_RED and dec.indication == SignalIndication.GREEN:
            assert ar_run >= req_ar - 1e-9
        if dec.indication == SignalIndication.GREEN:
            g_run = g_run + dt if prev == SignalIndication.GREEN else dt
            y_run = ar_run = 0.0
        elif dec.indication == SignalIndication.YELLOW:
            y_run = y_run + dt if prev == SignalIndication.YELLOW else dt
        else:
            ar_run = ar_run + dt if prev == SignalIndication.ALL_RED else dt
        prev, prev_phase = dec.indication, dec.emitted_phase_id


def test_mixed_criticality_multi_ev_arbiter_and_successor_isr() -> None:
    """Verify Tier-1 > Tier-2 priority, EDF tie-breaking, co-scheduling, and successor-ISR lock."""
    compat_mat, _ = build_canonical_16route_compatibility()
    arbiter = MixedCriticalityArbiter()

    # Tier-2 EV is closer (ETA=4s on East route 5), Tier-1 EV is farther (ETA=14s on North route 1),
    # plus compatible South Tier-2 EV (ETA=9s on route 9, compatible with route 1 in Phase 0).
    irqs = [
        EVInterruptRequest(
            ev_id="ev_t2_east",
            route_id=5,
            tier=CriticalityTier.TIER_2_SECONDARY,
            eta_stop_s=4.0,
            dd_star_m=200.0,
            distance_to_stop_m=44.0,
            is_downstream_locked=False,
        ),
        EVInterruptRequest(
            ev_id="ev_t1_north",
            route_id=1,
            tier=CriticalityTier.TIER_1_LIFE_SAFETY,
            eta_stop_s=14.0,
            dd_star_m=250.0,
            distance_to_stop_m=155.0,
            is_downstream_locked=False,
        ),
        EVInterruptRequest(
            ev_id="ev_t2_south_compat",
            route_id=9,
            tier=CriticalityTier.TIER_2_SECONDARY,
            eta_stop_s=9.0,
            dd_star_m=200.0,
            distance_to_stop_m=100.0,
            is_downstream_locked=False,
        ),
    ]

    dec = arbiter.resolve(irqs, compat_mat)
    assert dec.winner_irq is not None
    assert dec.winner_irq.ev_id == "ev_t1_north"
    # Compatible South EV (route 9) is co-scheduled with North EV (route 1)
    assert set(dec.bundled_routes) == {1, 9}
    # Conflicting East Tier-2 EV is locked as immediate successor ISR
    assert dec.successor_ev_ids == ("ev_t2_east",)

    # Verify Priority Ceiling yield when Tier-1's downstream link is gridlocked
    locked_irqs = [
        EVInterruptRequest(
            ev_id="ev_t1_locked",
            route_id=1,
            tier=CriticalityTier.TIER_1_LIFE_SAFETY,
            eta_stop_s=8.0,
            dd_star_m=200.0,
            distance_to_stop_m=88.0,
            is_downstream_locked=True,
        ),
        irqs[0],
    ]
    ceiling_dec = arbiter.resolve(locked_irqs, compat_mat)
    assert ceiling_dec.priority_ceiling_yielded is True
    assert ceiling_dec.winner_irq is not None
    assert ceiling_dec.winner_irq.ev_id == "ev_t2_east"
    assert ceiling_dec.successor_ev_ids == ("ev_t1_locked",)

    # Verify end-to-end kernel transitions directly EV_PREEMPT_ISR -> EV_PREEMPT_ISR without polling drop
    kernel = GreenWaveKernel(tls_id="TLS_J1", initial_phase_id=0)
    tel = {r: ApproachTelemetry.from_counts(r, queued_vehicles=3) for r in range(16)}
    ev_north = ApproachingEV("ev_t1", route_id=1, distance_to_stop_m=80.0, speed_mps=11.11, tier=CriticalityTier.TIER_1_LIFE_SAFETY)
    ev_east = ApproachingEV("ev_t2", route_id=5, distance_to_stop_m=50.0, speed_mps=11.11, tier=CriticalityTier.TIER_2_SECONDARY)

    for t in range(10):
        out = kernel.step(sim_time=float(t), dt=1.0, telemetry_by_route=tel, approaching_evs=[ev_north, ev_east])
        assert out.mode == KernelMode.EV_PREEMPT_ISR
        assert out.active_ev_id == "ev_t1"
        assert out.successor_ev_ids == ("ev_t2",)

    # North EV clears at t=10 -> kernel stays continuously in EV_PREEMPT_ISR for successor ev_t2
    out_next = kernel.step(sim_time=10.0, dt=1.0, telemetry_by_route=tel, approaching_evs=[ev_east])
    assert out_next.mode == KernelMode.EV_PREEMPT_ISR
    assert out_next.active_ev_id == "ev_t2"


_EV_CRUISE_MPS = 16.67  # base.py cruise floor (1.5 x 11.11 m/s posted speed)


def _canonical_tel(queue_by_route: dict[int, int], default_q: int = 3) -> dict[int, ApproachTelemetry]:
    return {
        r: ApproachTelemetry.from_counts(r, queued_vehicles=queue_by_route.get(r, default_q))
        for r in range(16)
    }


def test_r1_lookahead_latched_ev_keeps_irq_outside_dd_star() -> None:
    """R1: a latched EV keeps its IRQ when DD* shrinks; unlatched or crossed EVs do not."""
    tel = _canonical_tel({13: 0})
    ev = ApproachingEV("ev_a", route_id=13, distance_to_stop_m=250.0, speed_mps=_EV_CRUISE_MPS)
    env = compute_lookahead_envelope(queued_vehicles=0, ev_speed_mps=_EV_CRUISE_MPS, r_cs_s=5.0)
    assert ev.distance_to_stop_m > env.dd_star_m  # Outside DD* once the queue has discharged

    unlatched, _ = evaluate_lookahead_and_spillback("J", [ev], tel, r_cs_s=5.0)
    assert unlatched == []

    latched, _ = evaluate_lookahead_and_spillback("J", [ev], tel, r_cs_s=5.0, latched_ev_ids={"ev_a"})
    assert [irq.ev_id for irq in latched] == ["ev_a"]

    crossed = ApproachingEV("ev_a", route_id=13, distance_to_stop_m=-1.0, speed_mps=_EV_CRUISE_MPS)
    after, _ = evaluate_lookahead_and_spillback("J", [crossed], tel, r_cs_s=5.0, latched_ev_ids={"ev_a"})
    assert after == []


def test_r1_kernel_irq_latched_until_stop_line_clearance() -> None:
    """R1: ISR persists after the queue (and DD*) collapses, and releases only at stop-line clearance."""
    kernel = GreenWaveKernel(tls_id="J0", initial_phase_id=0)
    t = 0.0

    # Edge trigger: 10 queued vehicles ahead of the EV -> DD* ~ 428 m > 300 m
    out = kernel.step(
        sim_time=t,
        dt=1.0,
        telemetry_by_route=_canonical_tel({13: 10}),
        approaching_evs=[ApproachingEV("ev_a", 13, 300.0, _EV_CRUISE_MPS)],
    )
    assert out.mode == KernelMode.EV_PREEMPT_ISR
    assert out.requested_phase_id == 2
    trigger_time = out.irq_trigger_time

    # Queue ahead starts moving: E2 jam count -> 0, DD* collapses to ~78.5 m while the EV is
    # still 250-110 m upstream behind discharging traffic; cross-street demand builds.
    discharged = _canonical_tel({13: 0, 1: 12, 9: 12})
    for dist in range(250, 100, -10):
        t += 1.0
        out = kernel.step(
            sim_time=t,
            dt=1.0,
            telemetry_by_route=discharged,
            approaching_evs=[ApproachingEV("ev_a", 13, float(dist), _EV_CRUISE_MPS)],
        )
        assert out.mode == KernelMode.EV_PREEMPT_ISR, f"ISR dropped with EV {dist} m upstream"
        assert out.requested_phase_id == 2
        assert out.irq_trigger_time == trigger_time  # Same continuous ISR, no re-trigger
        assert out.ev_clear_time is None
    assert kernel.latched_irq_ev_ids == frozenset({"ev_a"})

    # EV clears the stop line -> ISR released exactly once, latch pruned
    t += 1.0
    out = kernel.step(
        sim_time=t,
        dt=1.0,
        telemetry_by_route=discharged,
        approaching_evs=[ApproachingEV("ev_a", 13, -2.0, _EV_CRUISE_MPS)],
    )
    assert out.mode != KernelMode.EV_PREEMPT_ISR
    assert out.ev_clear_time == t
    assert kernel.latched_irq_ev_ids == frozenset()


def test_r1_multi_ev_union_latch_keeps_tier2_successor() -> None:
    """R1: every EV that entered DD* stays latched, so a preempted Tier-2 EV remains the successor ISR."""
    kernel = GreenWaveKernel(tls_id="J0", initial_phase_id=0)
    t1 = lambda d: ApproachingEV("ev_t1", 13, d, _EV_CRUISE_MPS, CriticalityTier.TIER_1_LIFE_SAFETY)  # noqa: E731
    t2 = lambda d: ApproachingEV("ev_t2", 1, d, _EV_CRUISE_MPS, CriticalityTier.TIER_2_SECONDARY)  # noqa: E731

    out = kernel.step(0.0, 1.0, _canonical_tel({13: 10, 1: 10}), approaching_evs=[t1(300.0), t2(320.0)])
    assert out.mode == KernelMode.EV_PREEMPT_ISR
    assert out.active_ev_id == "ev_t1"
    assert out.successor_ev_ids == ("ev_t2",)
    assert kernel.latched_irq_ev_ids == frozenset({"ev_t1", "ev_t2"})

    # Both queues discharge: both EVs now lie outside DD* (~78.5 m) but remain latched
    tel0 = _canonical_tel({13: 0, 1: 0})
    out = kernel.step(1.0, 1.0, tel0, approaching_evs=[t1(200.0), t2(300.0)])
    assert out.mode == KernelMode.EV_PREEMPT_ISR
    assert out.active_ev_id == "ev_t1"
    assert out.successor_ev_ids == ("ev_t2",)

    # Tier-1 clears -> ISR continues directly for the latched Tier-2 successor (still > DD* away)
    out = kernel.step(2.0, 1.0, tel0, approaching_evs=[t1(-1.0), t2(280.0)])
    assert out.mode == KernelMode.EV_PREEMPT_ISR
    assert out.active_ev_id == "ev_t2"
    assert out.requested_phase_id == 0
    assert kernel.latched_irq_ev_ids == frozenset({"ev_t2"})

    # Tier-2 no longer reported (cleared) -> ISR released
    out = kernel.step(3.0, 1.0, tel0, approaching_evs=[])
    assert out.mode != KernelMode.EV_PREEMPT_ISR
    assert kernel.latched_irq_ev_ids == frozenset()


@pytest.mark.parametrize(
    ("beta", "expected_m_max"),
    [
        (0.00, math.inf),
        (0.25, 9),
        (0.50, 4),
        (1.00, 2),
        (2.00, 1),
        (4.00, 0),
    ],
)
def test_starvation_bound_analytical_and_simulated(beta: float, expected_m_max: float) -> None:
    """Verify Blueprint Section 2.4 analytical m_max table and empirical epoch bound."""
    calc_m_max = theoretical_max_starvation_cycles(
        delta_m_max=40.0,
        d_0=12.0,
        beta=beta,
        alpha_age=1.0,
        q_avg_s=18.0,
        d_max=240.0,
    )
    assert calc_m_max == expected_m_max

    # Simulate competitive polling epochs where arterial route 1 permanently leads cross-street route 5
    # by Delta_M = (-5) - (-45) = 40.0, and cross-street route 5 begins with truncation debt D_0 = 12.0 s.
    cfg = KernelConfig(beta=beta, alpha_age=1.0, gamma_amortize=1.0, d_max_s=240.0)
    compat_mat, _ = build_canonical_16route_compatibility()
    ledger = DebtLedger(route_ids=range(16), config=cfg)
    ledger.set_debt(5, 12.0)

    telemetry = {r: ApproachTelemetry.from_counts(r, queued_vehicles=0) for r in range(16)}
    telemetry[1] = ApproachTelemetry(route_id=1, queued_vehicles=45, cost_c=0.0, reward_r=45.0)
    telemetry[5] = ApproachTelemetry(route_id=5, queued_vehicles=5, cost_c=0.0, reward_r=5.0)

    skipped_epochs = 0
    served = False
    for _epoch in range(30):
        eff = ledger.compute_effective_losses(telemetry)
        chosen = select_greedy_compatible_routes(eff, range(16), compat_mat)
        if 5 in chosen:
            served = True
            break
        skipped_epochs += 1
        ledger.update_step(served_green_routes=chosen, telemetry_by_route=telemetry, dt=18.0)

    if math.isinf(expected_m_max):
        # Under A1_NoDebt (beta = 0), cross-street starves across all 30 epochs
        assert not served
        assert skipped_epochs == 30
    else:
        assert served
        assert skipped_epochs <= expected_m_max
        assert skipped_epochs == expected_m_max


def test_kernel_edge_latency_under_10ms() -> None:
    """Profile 5,000 16-route GreenWaveKernel steps; verify mean and p99 < 10.0 ms."""
    kernel = GreenWaveKernel(tls_id="TLS_BENCH", initial_phase_id=0)
    telemetry = {
        r: ApproachTelemetry.from_counts(
            route_id=r,
            queued_vehicles=(r * 3) % 17,
            downstream_vehicles=(r * 2) % 9,
            downstream_jam_ratio=0.45 + 0.02 * (r % 10),
            approach_speed_mps=40.0 / 3.6,
            approach_grade=-0.05 if r in (1, 9) else 0.0,
        )
        for r in range(16)
    }
    evs = [
        ApproachingEV("ev_a", route_id=1, distance_to_stop_m=180.0, speed_mps=11.11, tier=CriticalityTier.TIER_1_LIFE_SAFETY, downstream_junction_id="TLS_NEXT"),
        ApproachingEV("ev_b", route_id=5, distance_to_stop_m=120.0, speed_mps=12.50, tier=CriticalityTier.TIER_2_SECONDARY, downstream_junction_id="TLS_EAST"),
    ]

    exec_times_ms: list[float] = []
    for step_idx in range(5000):
        active_evs = evs if (step_idx % 40) < 12 else ()
        out = kernel.step(
            sim_time=float(step_idx),
            dt=1.0,
            telemetry_by_route=telemetry,
            approaching_evs=active_evs,
            ped_clearance_active=(step_idx % 25 == 0),
        )
        assert out.safety_violations == 0
        exec_times_ms.append(out.cpu_exec_ms)

    arr = np.asarray(exec_times_ms, dtype=float)
    mean_ms = float(np.mean(arr))
    p99_ms = float(np.percentile(arr, 99))
    max_ms = float(np.max(arr))

    assert mean_ms < 10.0, f"Mean kernel step {mean_ms:.4f} ms exceeded 10 ms budget"
    assert p99_ms < 10.0, f"p99 kernel step {p99_ms:.4f} ms exceeded 10 ms budget"
    print(f"\n[Latency Audit] N=5000 steps | mean={mean_ms:.4f} ms | p99={p99_ms:.4f} ms | max={max_ms:.4f} ms")
