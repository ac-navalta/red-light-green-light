"""Milestone 4 verification: Pillar 3 downstream spillback gate on the spatial jam ratio.

Raw E2 occupancy is vehicle-body coverage, which saturates at L / (L + minGap) = 5.0 / 7.5 = 0.667
for a standing passenger-car queue, below theta_spill = 0.75 and theta_lock = 0.90. The gate
therefore reads `jamLengthMeters / detector length` (or the lane fallback on links without E2).
These tests build real standing queues in SUMO and check that the gate now fires.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from src.controllers.backend import E2Reading
from src.controllers.base import spatial_jam_ratio
from src.kernel import ApproachingEV, CriticalityTier, KernelConfig, evaluate_lookahead_and_spillback


def test_e2_jam_ratio_vs_raw_occupancy_ceiling() -> None:
    full = E2Reading("d", jam_vehicles=33, halting_vehicles=33, occupancy_pct=66.7,
                     vehicle_count=33, mean_speed_mps=0.0, jam_length_m=250.0, length_m=250.0)
    assert full.occupancy_ratio == pytest.approx(0.667)  # body-coverage ceiling
    assert full.jam_ratio == pytest.approx(1.0)
    assert E2Reading("d", 0, 0, 0.0, 0, 0.0, jam_length_m=300.0, length_m=250.0).jam_ratio == 1.0
    assert E2Reading("d", 0, 0, 0.0, 0, 0.0).jam_ratio == 0.0  # unknown length -> inert


def test_spatial_jam_ratio_lane_fallback() -> None:
    lanes = (("a_0", 60.0), ("a_1", 60.0), ("zero", 0.0))
    assert spatial_jam_ratio(lanes, {}) == 0.0
    assert spatial_jam_ratio(lanes, {"a_0": 45.0, "a_1": 15.0}) == pytest.approx(0.75)
    assert spatial_jam_ratio(lanes, {"a_1": 90.0}) == 1.0
    assert spatial_jam_ratio((), {"a_0": 60.0}) == 0.0


def _queue_routes(path: Path, lanes: list[tuple[str, float]], per_lane: int) -> None:
    rows = ['<routes>',
            '  <vType id="passenger_krauss" vClass="passenger" length="5.0" minGap="2.5" accel="2.6" '
            'decel="4.5" sigma="0.0" tau="1.0"/>']
    vid = 0
    for k in range(per_lane):
        for lane_id, lane_len in lanes:
            edge, idx = lane_id.rsplit("_", 1)
            rows.append(f'  <vehicle id="q{vid}" type="passenger_krauss" depart="{k * 1.5:.1f}" '
                        f'departLane="{idx}" departPos="0" departSpeed="max">')
            rows.append(f'    <route edges="{edge}"/>')
            rows.append(f'    <stop lane="{lane_id}" endPos="{lane_len - 0.5:.2f}" duration="100000"/>')
            rows.append('  </vehicle>')
            vid += 1
    rows.append('</routes>')
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")


def _queued_telemetry(testbed: str, pick, tmp_path: Path, sim_s: int = 240,  # type: ignore[no-untyped-def]
                      controller: str = "GW_RTOS"):
    """Start SUMO with a standing queue on the receiving lanes of (tls, route) chosen by `pick`."""
    from src.batch.runner import _write_private_e2_additional
    from src.controllers import create_controller
    from src.controllers.backend import ControllerRunConfig
    from src.demand.generator import get_sumo_binary
    from src.demand.testbed_registry import resolve_testbed_paths

    ctrl = create_controller(controller, testbed, run_config=ControllerRunConfig(), use_libsumo=True)
    tls_id, route_id, lanes = pick(ctrl)
    paths = resolve_testbed_paths(testbed)
    rou = tmp_path / "queue.rou.xml"
    _queue_routes(rou, lanes, per_lane=int(math.ceil(max(L for _, L in lanes) / 7.5)) + 6)
    add = _write_private_e2_additional(paths.e2_file, tmp_path / "e2.add.xml", tmp_path / "e2.xml")
    cmd = [get_sumo_binary("sumo"), "-n", str(paths.net_file), "-a", str(add), "-r", str(rou),
           "--no-step-log", "true", "--no-warnings", "true", "--step-length", "1.0",
           "--time-to-teleport", "-1"]
    ctrl.backend.start(cmd, ctrl._e2_ids)
    try:
        for _ in range(sim_s):
            ctrl.backend.step()
        e2 = ctrl.backend.get_e2_readings()
        vehs, evs = ctrl.backend.get_vehicle_and_ev_snapshots()
        tel, _ = ctrl.collect_telemetry(e2_readings=e2, raw_evs=evs, raw_vehicles=vehs)
    finally:
        ctrl.backend.close()
    return ctrl, tls_id, route_id, tel[tls_id][route_id]


def _gate(tel_route, route_id: int, downstream: str):  # type: ignore[no-untyped-def]
    ev = ApproachingEV("ev_t1", route_id, distance_to_stop_m=30.0, speed_mps=40.0 / 3.6,
                       tier=CriticalityTier.TIER_1_LIFE_SAFETY, downstream_junction_id=downstream)
    return evaluate_lookahead_and_spillback("SRC", [ev], {route_id: tel_route}, r_cs_s=5.0,
                                            config=KernelConfig())


def test_pillar3_fires_on_real_e2_standing_queue(tmp_path: Path) -> None:
    """Testbed A J0 -> J1 link fully stored: raw occupancy stays <= 0.70, jam ratio >= 0.90."""

    def pick(ctrl):  # type: ignore[no-untyped-def]
        jmeta = ctrl.meta.junctions["J0"]
        r = min(r for r, dets in jmeta.route_to_downstream_e2.items() if dets)
        lanes = list(ctrl._route_out_lanes[("J0", r)])
        return "J0", r, lanes

    ctrl, tls_id, r, t = _queued_telemetry("testbed_a", pick, tmp_path)
    assert t.downstream_occupancy <= 0.70  # raw body coverage can never reach theta_spill
    assert t.downstream_jam_ratio >= KernelConfig().spillback_lock_threshold
    irqs, cascades = _gate(t, r, ctrl.meta.junctions[tls_id].downstream_tls_by_route[r])
    assert len(cascades) == 1 and irqs[0].is_downstream_locked
    # A2_NoSpillback: same telemetry, gate disabled
    _, off = evaluate_lookahead_and_spillback(
        "SRC", [ApproachingEV("e", r, 30.0, 11.1, downstream_junction_id="J1")], {r: t},
        r_cs_s=5.0, config=KernelConfig(enable_spillback_gate=False))
    assert off == []


def test_pillar3_lane_fallback_fires_on_link_without_e2(tmp_path: Path) -> None:
    """Testbed B route with a downstream junction but no downstream E2: lane fallback fills."""

    def pick(ctrl):  # type: ignore[no-untyped-def]
        for (tls, r), lanes in sorted(ctrl._route_out_lanes.items()):
            jmeta = ctrl.meta.junctions[tls]
            usable = [(ln, L) for ln, L in lanes if L >= 30.0]
            if not jmeta.route_to_downstream_e2.get(r) and usable and len(usable) == len(lanes):
                return tls, r, usable
        raise AssertionError("no Testbed B route without downstream E2")

    _, _, _, t = _queued_telemetry("testbed_b", pick, tmp_path, sim_s=180)
    assert t.downstream_jam_ratio >= 0.75


def test_b5_density_pretrigger_fires_on_real_standing_queue(tmp_path: Path) -> None:
    """B5_SDTLP's Bagheri >70% density pre-trigger reads the same spatial jam ratio as Pillar 3.

    On a fully stored Testbed A link the raw occupancy stays <= 0.70 (the pre-trigger could never
    fire on it), while the shared density signal exceeds 0.70.
    """

    def pick(ctrl):  # type: ignore[no-untyped-def]
        jmeta = ctrl.meta.junctions["J1"]
        r = min(r for r, dets in jmeta.route_to_downstream_e2.items() if dets)
        return "J1", r, list(ctrl._route_out_lanes[("J1", r)])

    ctrl, _, _, t = _queued_telemetry("testbed_a", pick, tmp_path, controller="B5_SDTLP")
    assert ctrl.controller_name == "B5_SDTLP"
    assert t.downstream_occupancy <= ctrl.density_pretrigger_threshold
    assert ctrl.downstream_density(t) > ctrl.density_pretrigger_threshold
    assert ctrl.downstream_density(None) == 0.0
