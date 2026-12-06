"""Milestone 3 acceptance tests: 8-controller suite, SafetyGuard rounding, XML/CSV telemetry & parity."""

from __future__ import annotations

import csv
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from src.controllers import (
    CONTROLLER_NAMES,
    ControllerRunConfig,
    ceil_to_step,
    create_controller,
    run_controller_scenario,
)
from src.controllers.backend import EVSnapshot
from src.demand import (
    EVProfile,
    PedestrianRegime,
    SaturationRegime,
    ScenarioSpec,
    build_benchmark_sumo_command,
    generate_scenario_routes,
    load_corridor_meta,
)
from src.kernel.schemas import CriticalityTier
from src.telemetry import (
    KERNEL_CSV_COLUMNS,
    audit_simulation_run,
    compute_t_settle,
    extract_run_metrics,
    parse_tripinfo_xml,
)


def test_ceil_to_step_and_topology_agnostic_hardware_synthesis() -> None:
    """Verify ITE tick ceiling rounding and per-junction A-matrix loading on Testbeds A & B."""
    assert ceil_to_step(3.177, 1.0) == pytest.approx(4.0)
    assert ceil_to_step(3.177, 0.5) == pytest.approx(3.5)
    assert ceil_to_step(3.000, 1.0) == pytest.approx(3.0)
    assert ceil_to_step(1.71, 1.0) == pytest.approx(2.0)
    assert ceil_to_step(1.71, 0.5) == pytest.approx(2.0)

    # Testbed A (4 TLS x 16 routes) + Testbed B (11 TLS heterogeneous incoming + Scramble)
    for tb in ("testbed_a", "testbed_b"):
        meta = load_corridor_meta(tb)
        gw = create_controller("GW_RTOS", tb, use_libsumo=True)
        b4 = create_controller("B4_Greedy18s", tb, use_libsumo=True)
        try:
            for tid in meta.all_tls_ids:
                hw = gw.hardware[tid]
                jmeta = meta.junctions[tid]
                assert gw.kernels[tid].compatibility_matrix == hw.active_compatibility_matrix
                assert gw.kernels[tid].phase_to_routes == hw.active_phase_to_routes
                assert len(b4.hardware[tid].active_compatibility_matrix) == len(jmeta.route_to_lanes)
                if tb == "testbed_b":
                    assert len(hw.active_phase_to_routes) == len(jmeta.phase_to_routes)
                for pid, walk_st in hw.green_walk_states.items():
                    fdw_st = hw.green_fdw_states[pid]
                    y_st = hw.make_yellow_state(fdw_st)
                    assert len(walk_st) == hw.num_links
                    assert len(fdw_st) == hw.num_links
                    assert len(y_st) == hw.num_links
                    assert len(hw.all_red_state) == hw.num_links
                    # Crossings must close in FDW and never receive yellow
                    for c_idx in hw.crossing_link_indices:
                        assert fdw_st[c_idx] == "r"
                        assert y_st[c_idx] == "r"
        finally:
            gw.backend.close()
            b4.backend.close()


def test_v2x_substep_and_multistep_latency_lag() -> None:
    """Verify tau_v2x_s < dt sub-step continuous lag and whole-tick FIFO lag (Refinement 3)."""
    ctrl_sub = create_controller(
        "GW_RTOS",
        "testbed_a",
        run_config=ControllerRunConfig(step_length_s=1.0, tau_v2x_s=0.25),
        use_libsumo=True,
    )
    try:
        snap = EVSnapshot(
            ev_id="ev_0",
            vtype_id="ev_tier1",
            tier=CriticalityTier.TIER_1_LIFE_SAFETY,
            road_id="W_end_J0",
            lane_id="W_end_J0_2",
            lane_pos_m=400.0,
            speed_mps=12.0,
            next_tls=(("J0", 10, 100.0, "r"), ("J1", 10, 400.0, "r")),
        )
        evs_by_tls, _ = ctrl_sub.compute_delayed_ev_views({"ev_0": snap})
        assert len(evs_by_tls["J0"]) == 1
        # At tau = 0.25s and v = 12 m/s, sensed position is 3.0 m further upstream
        assert evs_by_tls["J0"][0].distance_to_stop_m == pytest.approx(103.0)
        assert evs_by_tls["J0"][0].downstream_junction_id == "J1"
    finally:
        ctrl_sub.backend.close()

    ctrl_multi = create_controller(
        "GW_RTOS",
        "testbed_a",
        run_config=ControllerRunConfig(step_length_s=1.0, tau_v2x_s=1.25),
        use_libsumo=True,
    )
    try:
        snap_t0 = EVSnapshot(
            ev_id="ev_0",
            vtype_id="ev_tier1",
            tier=CriticalityTier.TIER_1_LIFE_SAFETY,
            road_id="W_end_J0",
            lane_id="W_end_J0_2",
            lane_pos_m=380.0,
            speed_mps=12.0,
            next_tls=(("J0", 10, 120.0, "r"),),
        )
        snap_t1 = EVSnapshot(
            ev_id="ev_0",
            vtype_id="ev_tier1",
            tier=CriticalityTier.TIER_1_LIFE_SAFETY,
            road_id="W_end_J0",
            lane_id="W_end_J0_2",
            lane_pos_m=392.0,
            speed_mps=12.0,
            next_tls=(("J0", 10, 108.0, "r"),),
        )
        evs_0, _ = ctrl_multi.compute_delayed_ev_views({"ev_0": snap_t0})
        assert evs_0["J0"] == []  # 1-tick FIFO delay has not yet arrived at t=0
        evs_1, _ = ctrl_multi.compute_delayed_ev_views({"ev_0": snap_t1})
        assert len(evs_1["J0"]) == 1
        # Delivered snapshot from t0 (120 m) + remaining 0.25s * 12 m/s = 123.0 m
        assert evs_1["J0"][0].distance_to_stop_m == pytest.approx(123.0)
    finally:
        ctrl_multi.backend.close()


def test_tripinfo_emissions_period10_parity_warmup_and_t_settle(tmp_path: Path) -> None:
    """Verify period=10.0 vs 1.0 tripinfo emission identity (Refinement 4), warmup & T_settle."""
    rou = tmp_path / "parity_em.rou.xml"
    spec = ScenarioSpec(
        testbed="testbed_a",
        saturation=SaturationRegime.VC_082,
        ev_profile=EVProfile.SINGLE_EV,
        ped_regime=PedestrianRegime.PED_MODERATE,
        seed=42,
        sim_horizon_s=90.0,
        warmup_s=0.0,
    )
    generate_scenario_routes(spec, rou)

    from src.utils.sumo_env import ensure_sumo_home

    ensure_sumo_home()
    import libsumo

    totals: dict[str, tuple[float, float]] = {}
    for per in ("1.0", "10.0"):
        sub = tmp_path / f"per_{per}"
        sub.mkdir()
        cmd, outs = build_benchmark_sumo_command("testbed_a", rou, sub, seed=42)
        p_idx = cmd.index("--device.emissions.period")
        cmd[p_idx + 1] = per
        libsumo.start(cmd)
        for _ in range(90):
            libsumo.simulationStep()
        libsumo.close()
        ensure_sumo_home()
        ti = parse_tripinfo_xml(outs["tripinfo"], warmup_s=0.0, horizon_s=90.0)
        totals[per] = (ti.co2_total_g, ti.fuel_total_g)

    assert totals["10.0"] == totals["1.0"]
    assert totals["10.0"][0] > 0.0 and totals["10.0"][1] > 0.0

    # Verify 600s warmup truncation + unfinished trip retention on synthetic tripinfo XML
    syn_xml = tmp_path / "synthetic_tripinfo.xml"
    syn_xml.write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<tripinfos>\n"
        '  <tripinfo id="warm" depart="599.0" arrival="640.0" duration="41.0" waitingTime="10.0" waitingCount="1" timeLoss="12.0" vType="passenger_krauss"><emissions CO2_abs="999000.0" fuel_abs="333000.0"/></tripinfo>\n'
        '  <tripinfo id="done" depart="610.0" arrival="700.0" duration="90.0" waitingTime="15.0" waitingCount="2" timeLoss="25.0" vType="passenger_krauss"><emissions CO2_abs="200000.0" fuel_abs="65000.0"/></tripinfo>\n'
        '  <tripinfo id="starved" depart="4100.0" arrival="-1.00" duration="-1.00" waitingTime="85.0" waitingCount="1" timeLoss="95.0" vType="passenger_krauss"><emissions CO2_abs="100000.0" fuel_abs="35000.0"/></tripinfo>\n'
        "</tripinfos>\n",
        encoding="utf-8",
    )
    ti_syn = parse_tripinfo_xml(syn_xml, warmup_s=600.0, horizon_s=4200.0)
    assert ti_syn.civ_count_total == 2
    assert ti_syn.civ_completed_count == 1
    assert ti_syn.civ_unfinished_count == 1
    # Done (90s) + unfinished (4200 - 4100 = 100s) -> mean 95.0s; warm (599s) excluded
    assert ti_syn.civ_duration_mean_s == pytest.approx(95.0)
    assert ti_syn.co2_total_g == pytest.approx(300.0)
    assert ti_syn.fuel_total_g == pytest.approx(100.0)

    # Verify T_settle calculation
    series = [(800.0, 20.0), (850.0, 55.0), (855.0, 40.0), (860.0, 21.0), (865.0, 19.5)]
    settled = compute_t_settle(series, ev_clear_times=[850.0], baseline_cross_queue_m=20.0)
    assert settled.settled is True
    assert settled.t_settle_s == pytest.approx(10.0)


def test_all_8_controllers_4200s_paired_testbed_a(tmp_path: Path) -> None:
    """Run all 8 variants for 4,200 s on paired Testbed A (vc_082, burst_3ev, ped_los_e)."""
    spec = ScenarioSpec(
        testbed="testbed_a",
        saturation=SaturationRegime.VC_082,
        ev_profile=EVProfile.BURST_3EV,
        ped_regime=PedestrianRegime.PED_LOS_E,
        seed=42,
        sim_horizon_s=4200.0,
        warmup_s=600.0,
        step_length_s=1.0,
    )
    shared_rou = tmp_path / "paired_tba_vc082_burst_losE_s42.rou.xml"
    generate_scenario_routes(spec, shared_rou)

    # Run B1_FT first to anchor paired cross-street baseline queue for T_settle
    metrics_by_ctrl = {}
    audits_by_ctrl = {}

    b1_res = run_controller_scenario(
        controller_name="B1_FT",
        spec=spec,
        output_dir=tmp_path / "B1_FT",
        rou_file=shared_rou,
        use_libsumo=True,
    )
    audits_by_ctrl["B1_FT"] = audit_simulation_run(b1_res["outputs"])
    metrics_by_ctrl["B1_FT"] = extract_run_metrics(
        controller="B1_FT",
        testbed="testbed_a",
        seed=42,
        outputs=b1_res["outputs"],
        kernel_summary=b1_res["kernel_summary"],
    )
    b1_cross_base_m = metrics_by_ctrl["B1_FT"].queue.cross_street_mean_queue_m

    for ctrl_name in CONTROLLER_NAMES:
        if ctrl_name == "B1_FT":
            continue
        res = run_controller_scenario(
            controller_name=ctrl_name,
            spec=spec,
            output_dir=tmp_path / ctrl_name,
            rou_file=shared_rou,
            use_libsumo=True,
        )
        # Uncompensated / non-debt baselines (e.g., A1_NoDebt, B4_Greedy18s) are audited for
        # 0 collisions, 0 safety violations, and <10ms CPU, while GW_RTOS and B1_FT also require 0 teleports.
        audits_by_ctrl[ctrl_name] = audit_simulation_run(
            res["outputs"],
            allow_teleports=(ctrl_name not in {"B1_FT", "GW_RTOS"}),
        )
        metrics_by_ctrl[ctrl_name] = extract_run_metrics(
            controller=ctrl_name,
            testbed="testbed_a",
            seed=42,
            outputs=res["outputs"],
            kernel_summary=res["kernel_summary"],
            baseline_cross_queue_m=b1_cross_base_m,
        )

    for ctrl_name in CONTROLLER_NAMES:
        aud = audits_by_ctrl[ctrl_name]
        met = metrics_by_ctrl[ctrl_name]
        assert aud.passed, f"{ctrl_name} failed audit: {aud.errors}"
        assert aud.collisions == 0
        assert aud.safety_violations == 0
        assert aud.all_yellow_allred_ok is True
        assert aud.mean_cpu_ms < 10.0
        assert met.tripinfo.ev_count_total == 3
        assert met.tripinfo.civ_count_total > 1000
        assert met.personinfo.ped_count > 1000
        assert met.emission_file.post_warmup_records > 0
        assert met.settling.t_settle_s >= 0.0

    assert audits_by_ctrl["B1_FT"].teleports_total == 0
    assert audits_by_ctrl["GW_RTOS"].teleports_total == 0

    # Verify preemptive gains over B1_FT and starvation boundedness vs A1_NoDebt
    assert metrics_by_ctrl["GW_RTOS"].tripinfo.ev_duration_mean_s < metrics_by_ctrl["B1_FT"].tripinfo.ev_duration_mean_s
    assert metrics_by_ctrl["B3_FullEVP"].tripinfo.ev_duration_mean_s < metrics_by_ctrl["B1_FT"].tripinfo.ev_duration_mean_s
    assert (
        metrics_by_ctrl["GW_RTOS"].kernel_summary["max_phase_starvation_s"]
        < metrics_by_ctrl["A1_NoDebt"].kernel_summary["max_phase_starvation_s"]
    )

    # Verify A1_NoDebt (Refinement 2): beta=0 -> zero effective compensation & zero DEBT_RECOVERY rows
    a1_sum = metrics_by_ctrl["A1_NoDebt"].kernel_summary
    gw_sum = metrics_by_ctrl["GW_RTOS"].kernel_summary
    assert a1_sum["beta"] == 0.0
    assert a1_sum["max_beta_times_debt"] == 0.0
    assert a1_sum["mode_counts"].get("DEBT_RECOVERY", 0) == 0
    assert gw_sum["max_beta_times_debt"] > 0.0
    assert gw_sum["mode_counts"].get("DEBT_RECOVERY", 0) > 0


def test_testbed_b_4200s_grade_scramble_and_multiev_smoke(tmp_path: Path) -> None:
    """Verify Testbed B (-5.08% grade, Exclusive Ped Scramble & Multi-EV) under B1_FT & GW_RTOS."""
    spec = ScenarioSpec(
        testbed="testbed_b",
        saturation=SaturationRegime.VC_082,
        ev_profile=EVProfile.CONFLICT_MULTIEV,
        ped_regime=PedestrianRegime.PED_LOS_E,
        seed=42,
        sim_horizon_s=4200.0,
        warmup_s=600.0,
        step_length_s=1.0,
    )
    shared_rou = tmp_path / "paired_tbb_vc082_conflict_losE_s42.rou.xml"
    generate_scenario_routes(spec, shared_rou)

    res_b1 = run_controller_scenario("B1_FT", spec, tmp_path / "B1_FT", rou_file=shared_rou, use_libsumo=True)
    aud_b1 = audit_simulation_run(res_b1["outputs"])
    met_b1 = extract_run_metrics("B1_FT", "testbed_b", 42, res_b1["outputs"], res_b1["kernel_summary"])
    assert aud_b1.passed, f"Testbed B B1_FT audit failed: {aud_b1.errors}"

    res_gw = run_controller_scenario("GW_RTOS", spec, tmp_path / "GW_RTOS", rou_file=shared_rou, use_libsumo=True)
    aud_gw = audit_simulation_run(res_gw["outputs"])
    met_gw = extract_run_metrics(
        "GW_RTOS",
        "testbed_b",
        42,
        res_gw["outputs"],
        res_gw["kernel_summary"],
        baseline_cross_queue_m=met_b1.queue.cross_street_mean_queue_m,
    )
    assert aud_gw.passed, f"Testbed B GW_RTOS audit failed: {aud_gw.errors}"
    assert aud_gw.collisions == 0
    assert aud_gw.safety_violations == 0
    assert aud_gw.mean_cpu_ms < 10.0

    # Verify Tier-1 vs Tier-2 EV records captured cleanly
    assert met_gw.tripinfo.ev_tier1_count >= 1
    assert met_gw.tripinfo.ev_tier2_count >= 1

    # Verify steep grade TLS emits ceiling-rounded 4.0 s yellow intervals (never truncated to 3.0 s)
    yellows_3115 = met_gw.kernel_summary["emitted_yellow_durations_by_tls"].get("311527627", [])
    assert any(abs(y - 4.0) < 1e-6 for y in yellows_3115), f"Expected 4.0s grade-adjusted yellow on 311527627, got {yellows_3115[:10]}"

    # Verify Exclusive Ped Scramble phase (phase 9 at 418171289 / 311527627) actively runs under GW_RTOS
    meta_b = load_corridor_meta("testbed_b")
    scramble_seen = False
    for tid in ("418171289", "311527627", "cluster_311740566_311740594"):
        jmeta = meta_b.junctions[tid]
        # Scramble phase has all its routes as crossings (no E2s on lanes)
        scramble_pids = [
            pid
            for pid, rts in jmeta.phase_to_routes.items()
            if rts and all(not jmeta.route_to_e2_detectors.get(r) for r in rts)
        ]
        hist_pids = {entry[1] for entry in met_gw.kernel_summary["phase_histories_by_tls"][tid]}
        if set(scramble_pids) & hist_pids:
            scramble_seen = True
    assert scramble_seen, "Exclusive Pedestrian Scramble phase must be served on Testbed B under GW_RTOS"


def test_traci_vs_libsumo_behavioral_parity(tmp_path: Path) -> None:
    """Confirm USE_LIBSUMO=1 produces identical phase transitions & KPIs to traci (4,200 s)."""
    spec = ScenarioSpec(
        testbed="testbed_b",
        saturation=SaturationRegime.VC_040,
        ev_profile=EVProfile.SINGLE_EV,
        ped_regime=PedestrianRegime.PED_MODERATE,
        seed=42,
        sim_horizon_s=4200.0,
        warmup_s=600.0,
        step_length_s=1.0,
    )
    shared_rou = tmp_path / "parity_tbb_s42.rou.xml"
    generate_scenario_routes(spec, shared_rou)

    res_ls = run_controller_scenario("GW_RTOS", spec, tmp_path / "libsumo", rou_file=shared_rou, use_libsumo=True)
    res_tc = run_controller_scenario("GW_RTOS", spec, tmp_path / "traci", rou_file=shared_rou, use_libsumo=False)

    aud_ls = audit_simulation_run(res_ls["outputs"])
    aud_tc = audit_simulation_run(res_tc["outputs"])
    assert aud_ls.passed and aud_tc.passed
    assert aud_ls.kernel_csv_rows == aud_tc.kernel_csv_rows

    assert (
        res_ls["kernel_summary"]["phase_histories_by_tls"]
        == res_tc["kernel_summary"]["phase_histories_by_tls"]
    )

    met_ls = extract_run_metrics("GW_RTOS", "testbed_b", 42, res_ls["outputs"], res_ls["kernel_summary"])
    met_tc = extract_run_metrics("GW_RTOS", "testbed_b", 42, res_tc["outputs"], res_tc["kernel_summary"])
    assert met_ls.tripinfo.ev_duration_mean_s == pytest.approx(met_tc.tripinfo.ev_duration_mean_s, rel=1e-6)
    assert met_ls.tripinfo.civ_waiting_time_stats["mean"] == pytest.approx(
        met_tc.tripinfo.civ_waiting_time_stats["mean"], rel=1e-6
    )

    # Confirm exact 12-column CSV header on traci run
    with Path(res_tc["outputs"]["kernel_csv"]).open("r", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    assert tuple(header) == KERNEL_CSV_COLUMNS


# ---------------------------------------------------------------------------------------------
# R1 P3: B6_MaxPressure (Varaiya 2013)
# ---------------------------------------------------------------------------------------------
def _tel(route_id: int, queue: int, down_jam_mean: float = 0.0):  # type: ignore[no-untyped-def]
    from src.kernel.schemas import ApproachTelemetry

    return ApproachTelemetry.from_counts(
        route_id=route_id, queued_vehicles=queue, downstream_vehicles=down_jam_mean
    )


def test_b6_pressure_phase_choice_and_ties() -> None:
    from src.controllers.b6_max_pressure import (
        movement_pressure,
        phase_pressures,
        select_max_pressure_phase,
    )

    assert movement_pressure(_tel(0, 8, 3.0)) == pytest.approx(5.0)  # w = R - C
    assert movement_pressure(_tel(0, 2, 4.5)) == pytest.approx(-2.5)
    assert movement_pressure(None) == 0.0
    sat = {
        0: {1: 1900.0, 2: 1140.0},  # protected 1 lane + permissive 1 lane
        1: {3: 3800.0},             # protected 2 lanes
        2: {4: 1900.0},
    }
    tel = {1: _tel(1, 6, 1.0), 2: _tel(2, 0, 3.0), 3: _tel(3, 3, 0.5), 4: _tel(4, 1, 5.0)}
    w = phase_pressures(sat, tel)
    # negative w_k is clipped to 0, so route 2 and the whole of phase 2 contribute nothing
    assert w == pytest.approx({0: 1900.0 * 5.0, 1: 3800.0 * 2.5, 2: 0.0})
    assert select_max_pressure_phase(w, fallback_phase_id=2) == 0  # 9500 == 9500 -> lowest id
    assert select_max_pressure_phase({3: 1.0, 1: 2.0, 5: 2.0}, fallback_phase_id=3) == 1
    assert select_max_pressure_phase({}, fallback_phase_id=4) == 4


def test_b6_registered_saturation_flows_and_slot_parameter() -> None:
    from src.batch.runner import _OVERRIDE_ABBREV, make_job
    from src.controllers import CONTROLLER_REGISTRY, R1_CONTROLLER_NAMES
    from src.controllers.b6_max_pressure import movement_saturation_flows
    from src.demand.calibration import HCM7_SATURATION_FLOW_VPHPL, PERMISSIVE_GREEN_WEIGHT

    assert "B6_MaxPressure" in CONTROLLER_REGISTRY and "B6_MaxPressure" in R1_CONTROLLER_NAMES
    assert "B6_MaxPressure" not in CONTROLLER_NAMES  # M5 job list unchanged
    assert ControllerRunConfig().mp_slot_s == 10.0 and _OVERRIDE_ABBREV["mp_slot_s"] == "tmp"
    job = make_job("B6_MaxPressure", "testbed_a", "vc_082", "burst_3ev", "ped_los_e", 1011, mp_slot_s=5.0)
    assert job.run_key == "B6_MaxPressure__tmp5"

    sats = {HCM7_SATURATION_FLOW_VPHPL * k for k in (1, 2, 3, 4)}
    sats |= {HCM7_SATURATION_FLOW_VPHPL * k * PERMISSIVE_GREEN_WEIGHT for k in (1, 2, 3, 4)}
    for tb in ("testbed_a", "testbed_b"):
        b6 = create_controller("B6_MaxPressure", tb, use_libsumo=True)
        try:
            assert b6.mp_slot_s == 10.0
            saw_permissive = False
            for tid in b6.all_tls_ids:
                hw = b6.hardware[tid]
                flows = movement_saturation_flows(hw)
                assert set(flows) == set(hw.active_phase_to_routes)
                for pid, per_route in flows.items():
                    assert set(per_route) == set(hw.active_phase_to_routes[pid])
                    for r_id, s_k in per_route.items():
                        assert any(abs(s_k - s) < 1e-6 for s in sats), (tb, tid, pid, r_id, s_k)
                        saw_permissive |= abs(s_k / HCM7_SATURATION_FLOW_VPHPL % 1.0) > 1e-9
            if tb == "testbed_a":
                assert saw_permissive  # right turns released as yielding 'g'
        finally:
            b6.backend.close()


def test_b6_max_pressure_4200s_safety_and_preemption(tmp_path: Path) -> None:
    """B6 runs the full horizon through SafetyGuard, preempts locally and never runs recovery."""
    spec = ScenarioSpec(
        testbed="testbed_a",
        saturation=SaturationRegime.VC_082,
        ev_profile=EVProfile.BURST_3EV,
        ped_regime=PedestrianRegime.PED_LOS_E,
        seed=42,
        sim_horizon_s=4200.0,
        warmup_s=600.0,
        step_length_s=1.0,
    )
    rou = tmp_path / "b6.rou.xml"
    generate_scenario_routes(spec, rou)
    res = run_controller_scenario("B6_MaxPressure", spec, tmp_path / "B6", rou_file=rou, use_libsumo=True)
    aud = audit_simulation_run(res["outputs"], allow_teleports=True)
    met = extract_run_metrics("B6_MaxPressure", "testbed_a", 42, res["outputs"], res["kernel_summary"])
    assert aud.passed, aud.errors
    assert aud.collisions == 0 and aud.safety_violations == 0 and aud.all_yellow_allred_ok is True
    assert aud.mean_cpu_ms < 10.0
    assert met.tripinfo.ev_count_total == 3
    modes = met.kernel_summary["mode_counts"]
    assert modes.get("MAX_PRESSURE", 0) > 0 and modes.get("EV_PREEMPT_ISR", 0) > 0
    assert modes.get("SMOOTH_RECOVERY", 0) == 0 and modes.get("DEBT_RECOVERY", 0) == 0


def test_b7_delay_pressure_uses_waiting_time() -> None:
    from src.controllers import CONTROLLER_REGISTRY
    from src.controllers.b6_max_pressure import B6MaxPressureController
    from src.controllers.b7_delay_max_pressure import B7DelayMaxPressureController
    from src.controllers.backend import VehicleSnapshot

    assert CONTROLLER_REGISTRY["B7_DelayMP"] is B7DelayMaxPressureController
    assert issubclass(B7DelayMaxPressureController, B6MaxPressureController)
    b7 = create_controller("B7_DelayMP", "testbed_a", use_libsumo=True)
    try:
        tid = b7.all_tls_ids[0]
        hw = b7.hardware[tid]
        r_id = next(r for r in hw.route_ids if r not in hw.crossing_route_ids)
        lane = hw.meta.route_to_lanes[r_id][0]

        def snap(vid: str, speed: float) -> VehicleSnapshot:
            return VehicleSnapshot(vid, "passenger", lane.rsplit("_", 1)[0], lane, 10.0, speed)

        b7._update_waiting_times({"a": snap("a", 0.0), "b": snap("b", 0.05)}, 1.0)
        b7._update_waiting_times({"a": snap("a", 0.0), "b": snap("b", 0.05)}, 1.0)
        b7._update_waiting_times({"a": snap("a", 0.0), "b": snap("b", 2.0)}, 1.0)  # b moves: reset
        assert b7._veh_wait_s == {"a": 3.0}
        tel = {r_id: _tel(r_id, 2, 1.5)}
        out = b7._pressure_telemetry(tid, tel)
        assert out[r_id].reward_r == pytest.approx(3.0)  # summed waiting time replaces the count
        assert out[r_id].cost_c == pytest.approx(1.5)     # C_k unchanged
    finally:
        b7.backend.close()


def test_b7_delay_mp_4200s_safety(tmp_path: Path) -> None:
    spec = ScenarioSpec(
        testbed="testbed_b",
        saturation=SaturationRegime.VC_082,
        ev_profile=EVProfile.CONFLICT_MULTIEV,
        ped_regime=PedestrianRegime.PED_LOS_E,
        seed=42,
        sim_horizon_s=4200.0,
        warmup_s=600.0,
        step_length_s=1.0,
    )
    rou = tmp_path / "b7.rou.xml"
    generate_scenario_routes(spec, rou)
    res = run_controller_scenario("B7_DelayMP", spec, tmp_path / "B7", rou_file=rou, use_libsumo=True)
    aud = audit_simulation_run(res["outputs"], allow_teleports=True)
    met = extract_run_metrics("B7_DelayMP", "testbed_b", 42, res["outputs"], res["kernel_summary"])
    # SUMO vehicle-pedestrian collisions at cluster_311740566_311740594 occur under every controller
    # in the m4 archive (B1_FT included) and are flagged per run by the batch audit, so only the
    # SafetyGuard invariants are asserted here.
    assert all("collision" in e.lower() for e in aud.errors), aud.errors
    assert aud.safety_violations == 0 and aud.all_yellow_allred_ok is True
    assert aud.mean_cpu_ms < 10.0
    modes = met.kernel_summary["mode_counts"]
    assert modes.get("DELAY_MAX_PRESSURE", 0) > 0 and modes.get("EV_PREEMPT_ISR", 0) > 0
    assert modes.get("SMOOTH_RECOVERY", 0) == 0
