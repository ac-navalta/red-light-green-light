"""Milestone 2 verification suite: Dual SUMO Testbeds, Demand Calibration & Construct Validity."""

from __future__ import annotations

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import libsumo
import pytest
import sumolib

from src.demand import (
    EVProfile,
    PedestrianRegime,
    SaturationRegime,
    ScenarioSpec,
    assert_no_bluelight_in_xml,
    build_benchmark_sumo_command,
    generate_scenario_routes,
    load_corridor_meta,
    resolve_testbed_paths,
)
from src.kernel.safety_guard import compute_yellow_interval
from src.utils.sumo_env import get_sumo_binary


def test_testbed_aliases_and_manifests_exist() -> None:
    """Both canonical names and testbed_a/testbed_b aliases resolve to valid compiled files."""
    pa1 = resolve_testbed_paths("testbed_a")
    pa2 = resolve_testbed_paths("canonical_4int")
    pb1 = resolve_testbed_paths("testbed_b")
    pb2 = resolve_testbed_paths("baguio_cbd")

    assert pa1 == pa2
    assert pb1 == pb2

    for paths in (pa1, pb1):
        assert paths.net_file.exists(), f"Missing net file: {paths.net_file}"
        assert paths.e2_file.exists(), f"Missing E2 file: {paths.e2_file}"
        assert paths.meta_file.exists(), f"Missing metadata file: {paths.meta_file}"
        assert paths.sumocfg_file.exists(), f"Missing sumocfg file: {paths.sumocfg_file}"


def test_testbed_a_canonical_topology_16_routes_and_allred() -> None:
    """Verify Testbed A 300 m spacing, 16 routes/junction, Striping crossings, all-red & E2s."""
    paths = resolve_testbed_paths("testbed_a")
    meta = load_corridor_meta("testbed_a")
    net = sumolib.net.readNet(str(paths.net_file), withPrograms=True, withPedestrianConnections=True)

    assert meta.corridor_tls_ids == ("J0", "J1", "J2", "J3")
    for u_id, v_id in zip(meta.corridor_tls_ids[:-1], meta.corridor_tls_ids[1:]):
        ju = meta.junctions[u_id]
        jv = meta.junctions[v_id]
        spacing = math.hypot(jv.x - ju.x, jv.y - ju.y)
        assert abs(spacing - 300.0) <= 1.0, f"Expected 300m spacing, got {spacing:.2f}m"

    for tls_id in meta.corridor_tls_ids:
        jmeta = meta.junctions[tls_id]
        assert len(jmeta.route_to_lanes) == 16
        # 12 vehicular routes must each map to an E2 detector; 4 crosswalks exist
        veh_routes = [r for r in range(16) if (r % 4) != 3]
        ped_routes = [r for r in range(16) if (r % 4) == 3]
        for r in veh_routes:
            assert len(jmeta.route_to_e2_detectors[r]) >= 1
        for r in ped_routes:
            assert len(jmeta.route_to_lanes[r]) >= 1
            crossing_edge_id = jmeta.route_to_lanes[r][0].rsplit("_", 1)[0]
            assert net.getEdge(crossing_edge_id).getFunction() == "crossing"

        # Verify explicit all-red clearance intervals in <tlLogic>
        tls = net.getTLSSecure(tls_id)
        prog = next(iter(tls.getPrograms().values()))
        all_red_phases = [
            p for p in prog.getPhases() if set(p.state) == {"r"} and float(p.duration) >= 2.0 - 1e-6
        ]
        assert len(all_red_phases) >= 4, f"Expected >=4 explicit all-red phases at {tls_id}"


def test_testbed_b_baguio_cbd_multi_tls_grade_and_e2_clamping() -> None:
    """Verify Testbed B multi-TLS spine, grade provenance, -5% yellow=3.17s, and E2 clamping."""
    paths = resolve_testbed_paths("testbed_b")
    meta = load_corridor_meta("testbed_b")
    net = sumolib.net.readNet(str(paths.net_file), withPrograms=True, withPedestrianConnections=True)

    # Refinement 1: bbox & grade_source provenance recorded transparently
    assert meta.bbox_wgs84 == (120.5860, 16.4080, 120.6010, 16.4185)
    assert meta.grade_source in {"osm_ele", "synthetic_minus_5pct"}

    # Refinement 2: Guaranteed >= 3 consecutive signalized corridor junctions
    assert len(meta.corridor_tls_ids) >= 3, (
        f"Primary emergency corridor must have >=3 signalized junctions, got {meta.corridor_tls_ids}"
    )

    # Verify primary EV corridor edges are continuously connected and traverse corridor TLSs
    visited_tls: list[str] = []
    for u_eid, v_eid in zip(meta.primary_ev_edges[:-1], meta.primary_ev_edges[1:]):
        u_edge = net.getEdge(u_eid)
        v_edge = net.getEdge(v_eid)
        assert u_edge.getConnections(v_edge), f"Disconnected corridor step: {u_eid} -> {v_eid}"
        to_node = u_edge.getToNode()
        if to_node.getType() == "traffic_light" and to_node.getID() not in visited_tls:
            visited_tls.append(to_node.getID())
    assert len(visited_tls) >= 3

    # Verify -5% longitudinal grade exercises SafetyGuard Y = 3.17 s at 40 km/h
    assert meta.steepest_corridor_grade <= -0.048, (
        f"Expected <= -4.8% grade on steep Baguio segment, got {meta.steepest_corridor_grade:.4f}"
    )
    steep_edge = net.getEdge(meta.steepest_edge_id)
    z_from = steep_edge.getFromNode().getCoord3D()[2]
    z_to = steep_edge.getToNode().getCoord3D()[2]
    horiz_len = max(1.0, float(steep_edge.getLength()))
    measured_3d_grade = (z_to - z_from) / horiz_len
    assert abs(measured_3d_grade - meta.steepest_corridor_grade) <= 0.008

    yellow_40kmh = compute_yellow_interval(40.0 / 3.6, meta.steepest_corridor_grade)
    assert abs(yellow_40kmh - 3.17) <= 0.02, f"Expected ~3.17s yellow, got {yellow_40kmh:.3f}s"

    # Verify crossings, sidewalks, and explicit all-red intervals exist in Testbed B
    crossings = [e for e in net.getEdges() if e.getFunction() == "crossing"]
    assert len(crossings) >= 4, "Expected pedestrian crossings in Baguio CBD network"

    for tls_id in meta.corridor_tls_ids:
        tls = net.getTLSSecure(tls_id)
        prog = next(iter(tls.getPrograms().values()))
        all_red_phases = [p for p in prog.getPhases() if set(p.state) == {"r"}]
        assert len(all_red_phases) >= 2, f"TLS {tls_id} missing explicit all-red phases"

    # Refinement 2: Verify E2 detectors (-l 200) clamp cleanly to short Baguio blocks without warnings
    e2_tree = ET.parse(paths.e2_file)
    detectors = e2_tree.getroot().findall("laneAreaDetector")
    assert len(detectors) >= len(meta.corridor_tls_ids) * 2
    for det in detectors:
        lane = net.getLane(det.attrib["lane"])
        lane_len = float(lane.getLength())
        pos = float(det.attrib["pos"])
        length = float(det.attrib["length"])
        assert pos >= -1e-6
        assert length > 0.0
        assert pos + length <= lane_len + 0.05

    proc = subprocess.run(
        [get_sumo_binary("sumo"), "-c", str(paths.sumocfg_file), "--end", "5"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "laneAreaDetector" not in proc.stderr


def test_demand_calibration_crn_determinism_and_bluelight_ban(tmp_path: Path) -> None:
    """Verify V/C {0.40, 0.82, 1.05}, LOS E peds [43, 59], CRN determinism, and zero bluelight."""
    for testbed in ("testbed_a", "testbed_b"):
        for sat, target_vc in (
            (SaturationRegime.VC_040, 0.40),
            (SaturationRegime.VC_082, 0.82),
            (SaturationRegime.VC_105, 1.05),
        ):
            rou_path = tmp_path / f"{testbed}_{sat.value}.rou.xml"
            summary = generate_scenario_routes(
                ScenarioSpec(
                    testbed=testbed,
                    saturation=sat,
                    ev_profile=EVProfile.SINGLE_EV,
                    ped_regime=PedestrianRegime.PED_LOS_E,
                    seed=101,
                ),
                rou_path,
            )
            assert_no_bluelight_in_xml(rou_path)
            assert abs(summary.empirical_vc_active_window - target_vc) / target_vc <= 0.08, (
                f"{testbed} {sat.value}: empirical V/C {summary.empirical_vc_active_window:.3f} vs {target_vc}"
            )
            for tls_id, ppm in summary.empirical_ped_per_min_by_tls.items():
                assert 42.5 <= ppm <= 60.0, (
                    f"{testbed} {tls_id} ped/min {ppm:.2f} outside Baguio LOS E band"
                )

    # Verify byte-identical reproducibility and CRN civilian invariance across EV profiles
    r1 = tmp_path / "crn_single_a.rou.xml"
    r2 = tmp_path / "crn_single_b.rou.xml"
    r3 = tmp_path / "crn_burst.rou.xml"

    s1 = generate_scenario_routes(
        ScenarioSpec("testbed_a", SaturationRegime.VC_082, EVProfile.SINGLE_EV, PedestrianRegime.PED_MODERATE, 77),
        r1,
    )
    s2 = generate_scenario_routes(
        ScenarioSpec("testbed_a", SaturationRegime.VC_082, EVProfile.SINGLE_EV, PedestrianRegime.PED_MODERATE, 77),
        r2,
    )
    s3 = generate_scenario_routes(
        ScenarioSpec("testbed_a", SaturationRegime.VC_082, EVProfile.BURST_3EV, PedestrianRegime.PED_MODERATE, 77),
        r3,
    )
    assert r1.read_text(encoding="utf-8") == r2.read_text(encoding="utf-8")
    assert s1.civilian_count_total == s3.civilian_count_total
    assert s1.pedestrian_count_total == s3.pedestrian_count_total
    # Burst 3 EVs must span <= 600 s (10 minutes)
    assert len(s3.ev_missions) == 3
    assert (s3.ev_missions[-1].depart_s - s3.ev_missions[0].depart_s) <= 600.0


def test_ev_strict_red_light_obedience_under_fixed_time(tmp_path: Path) -> None:
    """Prove vClass='emergency' halts at a red traffic light under B1_FT (no device.bluelight)."""
    paths = resolve_testbed_paths("testbed_a")
    rou_file = tmp_path / "red_obedience.rou.xml"

    # Custom deterministic route file dispatching a single EV timed to arrive at J0 during N-S green (E-W red)
    # J0 offset=0: [0..27) E-W G, [27..32) Y+AR, [32..77) E-W RED (N-S active), [77..90) E-W Left RED for through.
    # EV departs W_end_J0 (550m) at t=0.0 at ~15 m/s -> arrives at J0 stop bar around t=36s during E-W RED!
    from src.demand.vehicle_types import EV_TIER1_VTYPE_ID, append_calibrated_vtypes

    root = ET.Element("routes")
    append_calibrated_vtypes(root)
    ev = ET.SubElement(
        root,
        "vehicle",
        id="ev_red_test",
        type=EV_TIER1_VTYPE_ID,
        depart="0.00",
        departLane="2",
        departSpeed="max",
    )
    ET.SubElement(ev, "route", edges="W_end_J0 J0_J1 J1_J2")
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(rou_file, encoding="utf-8", xml_declaration=True)
    assert_no_bluelight_in_xml(rou_file)

    cmd, _ = build_benchmark_sumo_command(
        testbed="testbed_a",
        rou_file=rou_file,
        output_dir=tmp_path / "out_red",
        seed=42,
        run_prefix="red_check",
    )

    halted_at_red = False
    crossed_during_red = False
    crossed_after_green = False
    speed_mode_checked = False

    libsumo.start(cmd)
    try:
        while libsumo.simulation.getTime() < 140.0:
            libsumo.simulation.step()
            active_ids = libsumo.vehicle.getIDList()
            if "ev_red_test" not in active_ids:
                continue

            if not speed_mode_checked:
                sm = int(libsumo.vehicle.getSpeedMode("ev_red_test"))
                # Bit 3 (value 8): Regard red lights must remain enabled!
                assert (sm & 8) != 0, f"Red-light check bit disabled in speedMode={sm}"
                speed_mode_checked = True

            edge_id = libsumo.vehicle.getRoadID("ev_red_test")
            speed = float(libsumo.vehicle.getSpeed("ev_red_test"))
            wait_t = float(libsumo.vehicle.getWaitingTime("ev_red_test"))

            # Inspect J0 signal state on W_end_J0_2 -> J0_J1_2
            tls_state = libsumo.trafficlight.getRedYellowGreenState("J0")
            conns = libsumo.trafficlight.getControlledLinks("J0")
            w_through_char = "r"
            for link_idx, link_list in enumerate(conns):
                for in_lane, out_lane, _ in link_list:
                    if in_lane == "W_end_J0_2" and out_lane == "J0_J1_2":
                        w_through_char = tls_state[link_idx]

            if edge_id == "W_end_J0" and w_through_char == "r" and speed < 0.1 and wait_t >= 1.0:
                halted_at_red = True

            if edge_id == "J0_J1":
                if w_through_char == "r":
                    crossed_during_red = True
                else:
                    crossed_after_green = True
                break
    finally:
        libsumo.close()

    assert speed_mode_checked
    assert halted_at_red, "EV failed to halt upstream of J0 during red signal!"
    assert not crossed_during_red, "EV violated red signal!"
    assert crossed_after_green, "EV did not proceed after J0 turned green!"


@pytest.mark.parametrize("testbed", ["testbed_a", "testbed_b"])
def test_vc105_and_conflict_multiev_simultaneous_lookahead(testbed: str, tmp_path: Path) -> None:
    """Verify vc_105 + conflict_multiev loads cleanly and Tier-1/Tier-2 EVs converge within lookahead."""
    meta = load_corridor_meta(testbed)
    paths = resolve_testbed_paths(testbed)
    net = sumolib.net.readNet(str(paths.net_file))

    rou_file = tmp_path / f"{testbed}_vc105_conflict.rou.xml"
    summary = generate_scenario_routes(
        ScenarioSpec(
            testbed=testbed,
            saturation=SaturationRegime.VC_105,
            ev_profile=EVProfile.CONFLICT_MULTIEV,
            ped_regime=PedestrianRegime.PED_MODERATE,
            seed=42,
        ),
        rou_file,
        meta=meta,
    )
    assert len(summary.ev_missions) >= 2
    tiers = {m.criticality_tier for m in summary.ev_missions}
    assert tiers == {1, 2}, f"Expected mixed Tier-1 & Tier-2 EVs, got {tiers}"

    target_tls = meta.conflict_spec.target_tls_id
    tx, ty = meta.junctions[target_tls].x, meta.junctions[target_tls].y
    ev_ids = {m.ev_id: m.criticality_tier for m in summary.ev_missions}

    min_dep = min(m.depart_s for m in summary.ev_missions)
    # Run from just before EV departures on a clean low-warmup check or full traffic up to convergence
    cmd, _ = build_benchmark_sumo_command(
        testbed=testbed,
        rou_file=rou_file,
        output_dir=tmp_path / f"out_conflict_{testbed}",
        seed=42,
        run_prefix=f"conflict_{testbed}",
    )

    simultaneous_in_lookahead = False
    # Step up to min_dep + 420s to verify route load validity under vc_105 + simultaneous EV convergence
    libsumo.start(cmd)
    try:
        while libsumo.simulation.getTime() < min_dep + 420.0:
            libsumo.simulation.step()
            if libsumo.simulation.getTime() < min_dep:
                continue

            active = set(libsumo.vehicle.getIDList())
            present_evs = active.intersection(ev_ids.keys())
            if len(present_evs) < 2:
                continue

            tiers_within_window: set[int] = set()
            for eid in present_evs:
                vx, vy = libsumo.vehicle.getPosition(eid)
                dist = math.hypot(vx - tx, vy - ty)
                # HCM7 max lookahead ~ 500 m; verify competing EVs are simultaneously <= 600 m of target_tls
                if dist <= 600.0:
                    tiers_within_window.add(ev_ids[eid])

            if 1 in tiers_within_window and 2 in tiers_within_window:
                simultaneous_in_lookahead = True
                break
    finally:
        libsumo.close()

    assert simultaneous_in_lookahead, (
        f"Tier-1 and Tier-2 EVs did not converge simultaneously within lookahead of {target_tls} on {testbed}"
    )


@pytest.mark.parametrize("testbed", ["testbed_a", "testbed_b"])
def test_4200s_fixed_time_sanity_zero_collisions_and_teleports(testbed: str, tmp_path: Path) -> None:
    """Execute full 4,200 s Fixed-Time sanity run and verify 0 collisions and 0 teleports."""
    rou_file = tmp_path / f"{testbed}_sanity_4200.rou.xml"
    summary = generate_scenario_routes(
        ScenarioSpec(
            testbed=testbed,
            saturation=SaturationRegime.VC_082,
            ev_profile=EVProfile.BURST_3EV,
            ped_regime=PedestrianRegime.PED_LOS_E,
            seed=42,
            sim_horizon_s=4200.0,
            warmup_s=600.0,
        ),
        rou_file,
    )
    assert len(summary.ev_missions) == 3

    out_dir = tmp_path / f"sanity_out_{testbed}"
    cmd, outputs = build_benchmark_sumo_command(
        testbed=testbed,
        rou_file=rou_file,
        output_dir=out_dir,
        seed=42,
        step_length_s=1.0,
        run_prefix=f"b1_ft_{testbed}",
    )

    # Explicit 4,200 s TraCI/libsumo loop per .agents/rules/sumo-simulation.md
    libsumo.start(cmd)
    try:
        while libsumo.simulation.getTime() < 4200.0:
            libsumo.simulation.step()
    finally:
        libsumo.close()

    for key, xml_path in outputs.items():
        assert xml_path.exists() and xml_path.stat().st_size > 0, f"Missing/empty {key} output: {xml_path}"

    stat_root = ET.parse(outputs["statistic"]).getroot()
    safety_el = stat_root.find("safety")
    teleports_el = stat_root.find("teleports")
    vehicles_el = stat_root.find("vehicles")
    persons_el = stat_root.find("persons")

    assert safety_el is not None and teleports_el is not None
    collisions = int(safety_el.attrib.get("collisions", "0"))
    total_teleports = int(teleports_el.attrib.get("total", "0"))
    loaded_veh = int(vehicles_el.attrib.get("loaded", "0")) if vehicles_el is not None else 0
    inserted_veh = int(vehicles_el.attrib.get("inserted", "0")) if vehicles_el is not None else 0
    loaded_ped = int(persons_el.attrib.get("loaded", "0")) if persons_el is not None else 0

    assert collisions == 0, f"{testbed}: expected 0 collisions, got {collisions}"
    assert total_teleports == 0, (
        f"{testbed}: expected 0 teleports, got {total_teleports} ({teleports_el.attrib})"
    )
    assert loaded_veh > 500 and inserted_veh > 500
    assert loaded_ped > 1000
