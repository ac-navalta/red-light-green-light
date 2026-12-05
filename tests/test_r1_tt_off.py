"""R1 P1: time_to_teleport override, gridlock KPIs, and environment-matched T_settle pairing."""

from __future__ import annotations

import json
from pathlib import Path

from src.analysis.kpis import ALL_KPIS, collect_kpi_rows
from src.batch.runner import _write_json_atomic, make_job
from src.controllers.backend import ControllerRunConfig
from src.demand.generator import build_benchmark_sumo_command

_SCN = ("testbed_a", "vc_082", "burst_3ev", "ped_los_e")


def _tt_token(cmd: list[str]) -> str:
    return cmd[cmd.index("--time-to-teleport") + 1]


def test_time_to_teleport_default_reproduces_m5_token(tmp_path: Path) -> None:
    assert ControllerRunConfig().time_to_teleport == 300.0
    cmd, _ = build_benchmark_sumo_command("testbed_a", tmp_path / "r.rou.xml", tmp_path, seed=1)
    assert _tt_token(cmd) == "300"  # the exact m5-complete token
    cmd, _ = build_benchmark_sumo_command("testbed_a", tmp_path / "r.rou.xml", tmp_path, seed=1,
                                          time_to_teleport_s=-1)
    assert _tt_token(cmd) == "-1"


def test_time_to_teleport_run_keys() -> None:
    assert make_job("GW_RTOS", *_SCN, 1011, beta=2.0, time_to_teleport=300).run_key == "GW_RTOS__b2"
    off = make_job("GW_RTOS", *_SCN, 1011, beta=2.0, time_to_teleport=-1)
    assert off.run_key == "GW_RTOS__b2_tt-1"
    assert off.run_config_kwargs()["time_to_teleport"] == -1.0
    assert make_job("B1_FT", *_SCN, 1011, time_to_teleport=-1).run_key == "B1_FT__tt-1"


def _write_run(root: Path, job, mean_q: float, clear: list[float], running: int, unfinished: int) -> None:  # type: ignore[no-untyped-def]
    job.seed_dir(root).mkdir(parents=True, exist_ok=True)
    _write_json_atomic(job.record_path(root), {"status": "ok", "flags": []})
    _write_json_atomic(job.metrics_path(root), {
        "tripinfo": {"civ_unfinished_count": unfinished, "civ_waiting_time_stats": {"mean": 80.0, "p95": 200.0}},
        "statistic": {"vehicles_running": running},
    })
    series = [[t, 300.0 if t < 1040 else 90.0] for t in range(600, 1500, 5)]
    _write_json_atomic(job.cross_series_path(root), {
        "cross_street_series_m": series, "cross_street_mean_queue_m": mean_q,
        "ev_clear_times": clear, "irq_trigger_times": [900.0] if clear else []})


def test_gridlock_kpis_and_tt_matched_b1_pairing(tmp_path: Path) -> None:
    assert {"veh_in_network_end", "veh_unfinished"} <= {k.name for k in ALL_KPIS}
    gw = make_job("GW_RTOS", *_SCN, 1011, beta=2.0, time_to_teleport=-1)
    b1_off = make_job("B1_FT", *_SCN, 1011, time_to_teleport=-1)
    b1_on = make_job("B1_FT", *_SCN, 1011)  # teleport-on baseline must NOT be used
    _write_run(tmp_path, gw, 300.0, [1000.0], running=742, unfinished=701)
    _write_run(tmp_path, b1_off, 100.0, [], running=900, unfinished=880)
    _write_run(tmp_path, b1_on, 5000.0, [], running=10, unfinished=9)

    got = {r["kpi"]: r["value"] for r in collect_kpi_rows([gw], tmp_path)}
    assert got["veh_in_network_end"] == 742.0 and got["veh_unfinished"] == 701.0
    assert got["civ_wait_mean_s"] == 80.0 and got["civ_wait_p95_s"] == 200.0
    # Settles under the tt-off B1 band (<= 105 m) 40 s after clearance; the tt-on B1 (5,000 m)
    # would have given ~0 s
    assert 35.0 <= got["t_settle_paired_s"] <= 45.0

    # Without a tt-off B1 in the root, T_settle is missing (never paired with the tt-on run)
    b1_off.metrics_path(tmp_path).unlink()
    b1_off.cross_series_path(tmp_path).unlink()
    got = {r["kpi"]: r["value"] for r in collect_kpi_rows([gw], tmp_path)}
    assert "t_settle_paired_s" not in got
    json.dumps(got)
