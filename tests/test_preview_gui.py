"""preview_gui.py: sumo-gui command is paused, delayed, and writes only to the temp root (no GUI launched)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from preview_gui import build_preview, parse_scenario  # noqa: E402


def test_parse_scenario_validates_tags() -> None:
    assert parse_scenario("vc_105_burst_3ev_ped_los_e") == ("vc_105", "burst_3ev", "ped_los_e")
    assert parse_scenario("vc_040_conflict_multiev_ped_moderate") == ("vc_040", "conflict_multiev", "ped_moderate")
    with pytest.raises(ValueError):
        parse_scenario("vc_999_burst_3ev_ped_los_e")
    with pytest.raises(ValueError):
        parse_scenario("burst_3ev")


def test_build_preview_gui_command_stays_in_temp_root(tmp_path: Path) -> None:
    job, cmd, outputs = build_preview("testbed_a", "vc_082_single_ev_ped_moderate", "GW_RTOS", 1001,
                                      tmp_path, delay_ms=60, beta=2.0)
    assert job.config_tag == "b2"
    assert Path(cmd[0]).stem.lower().startswith("sumo-gui")
    assert cmd[cmd.index("--delay") + 1] == "60" and "--start" not in cmd
    results_dir = (Path(__file__).resolve().parents[1] / "results").resolve()
    for flag in ("--tripinfo-output", "--personinfo-output", "--queue-output", "--emission-output",
                 "--statistic-output", "--error-log", "--route-files", "--additional-files"):
        target = Path(cmd[cmd.index(flag) + 1]).resolve()
        assert tmp_path.resolve() in target.parents, flag
        assert results_dir not in target.parents, flag
    assert all(tmp_path.resolve() in Path(p).resolve().parents for p in outputs.values())
