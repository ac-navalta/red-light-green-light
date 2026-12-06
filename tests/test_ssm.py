"""R1 P5: surrogate safety measures (SSM device parsing, crosswalk PET from FCD, override wiring)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from src.batch.runner import _add_ssm_outputs, make_job
from src.controllers.backend import ControllerRunConfig
from src.telemetry.ssm import (
    _clip_segment,
    compute_ped_pet,
    crosswalk_conflict_zones,
    parse_ssm_output,
)

REPO = Path(__file__).resolve().parents[1]
NET_A = REPO / "networks" / "testbed_a" / "testbed_a.net.xml"


def _conflict(ego: str, foe: str, ttc: str, drac: str, pet: str, t: str = "700.00") -> str:
    return (
        f'<conflict begin="690" end="710" ego="{ego}" foe="{foe}">'
        f'<minTTC time="{t}" position="0,0" type="2" value="{ttc}" speed="1"/>'
        f'<maxDRAC time="{t}" position="0,0" type="2" value="{drac}" speed="1"/>'
        f'<PET time="{t if pet != "NA" else "NA"}" position="NA" type="NA" value="{pet}" speed="NA"/>'
        "</conflict>"
    )


def test_parse_ssm_dedups_pairs_and_applies_window(tmp_path: Path) -> None:
    xml = "<SSMLog>" + "".join([
        _conflict("v1", "v2", "0.8", "4.0", "NA"),
        _conflict("v2", "v1", "0.8", "4.0", "NA"),      # same encounter seen from the foe
        _conflict("v3", "v4", "2.0", "1.0", "1.2"),      # TTC above threshold; PET conflict
        _conflict("v5", "v6", "0.5", "9.0", "0.4", t="100.00"),  # warm-up: ignored
        _conflict("v7", "v8", "NA", "NA", "NA"),
    ]) + "</SSMLog>"
    p = tmp_path / "x.ssm.xml"
    p.write_text(xml, encoding="utf-8")
    out = parse_ssm_output(p, 600.0, 4200.0, 1.5, 1.5)
    assert out["ttc_conflicts"] == 1
    assert out["pet_conflicts"] == 1
    assert out["drac_max"] == pytest.approx(4.0)
    assert out["conflict_records"] == 5
    assert out["person_foe_records"] == 0


def test_clip_segment() -> None:
    assert _clip_segment(-1.0, 0.0, 3.0, 0.0, 0.0, 2.0, 1.0) == pytest.approx((0.25, 0.75))
    assert _clip_segment(-1.0, 5.0, 3.0, 5.0, 0.0, 2.0, 1.0) is None


def test_zones_cover_every_signalized_crossing() -> None:
    frames, zones = crosswalk_conflict_zones(str(NET_A))
    assert len(frames) == 16
    assert {z.crossing.crossing_id for z in zones} == {f.crossing_id for f in frames}
    for z in zones:
        assert 0.0 < z.s_lo < z.s_hi < z.crossing.length_m


def _write_fcd(path: Path, rows: list[tuple[float, str]]) -> None:
    by_t: dict[float, list[str]] = {}
    for t, line in rows:
        by_t.setdefault(t, []).append(line)
    body = "".join(f'<timestep time="{t:.2f}">{"".join(v)}</timestep>' for t, v in sorted(by_t.items()))
    path.write_text(f"<fcd-export>{body}</fcd-export>", encoding="utf-8")


def test_ped_pet_pedestrian_then_vehicle(tmp_path: Path) -> None:
    _, zones = crosswalk_conflict_zones(str(NET_A))
    z = zones[0]
    f = z.crossing
    s_mid = 0.5 * (z.s_lo + z.s_hi)

    def xy(s: float, t: float) -> tuple[float, float]:
        return (f.origin[0] + s * f.u[0] + t * f.n[0], f.origin[1] + s * f.u[1] + t * f.n[1])

    rows: list[tuple[float, str]] = []
    # Pedestrian walks along the crossing at 1 m/s through the zone, on the crossing edge.
    for k in range(0, 12):
        tt = 1000.0 + k
        x, y = xy(z.s_lo - 3.0 + k, 0.0)
        rows.append((tt, f'<person id="ped_a" x="{x:.3f}" y="{y:.3f}" angle="0" type="p" edge="{f.crossing_id}"/>'))
    ped_exit = 1000.0 + (z.s_hi - (z.s_lo - 3.0))
    # Vehicle on the link's via lane crosses the crossing perpendicularly at s_mid, 5 m/s,
    # front entering the zone 0.6 s after the pedestrian left it.
    heading = (f.n[0], f.n[1])  # moving along +n
    angle = math.degrees(math.atan2(heading[0], heading[1])) % 360.0
    v_enter = ped_exit + 0.6
    for k in range(-4, 6):
        tt = math.floor(v_enter) + k
        t_front = -f.half_width_m + 5.0 * (tt - v_enter)
        x, y = xy(s_mid, t_front)
        rows.append((tt, f'<vehicle id="veh_1" x="{x:.3f}" y="{y:.3f}" angle="{angle:.3f}" type="car" '
                         f'lane="{z.via_lanes[0]}"/>'))
    fcd = tmp_path / "x.fcd.xml"
    _write_fcd(fcd, rows)
    rou = tmp_path / "x.rou.xml"
    rou.write_text('<routes><vType id="car" length="5.0"/></routes>', encoding="utf-8")
    out = compute_ped_pet(fcd, NET_A, rou, 600.0, 4200.0, 1.5)
    assert out["ped_pet_events"] >= 1
    assert out["ped_pet_conflicts"] >= 1
    assert out["ped_pet_overlaps"] == 0
    assert out["ped_pet_min_s"] == pytest.approx(0.6, abs=0.05)


def test_ssm_override_tag_and_defaults() -> None:
    assert make_job("GW_RTOS", "testbed_a", "vc_082", "single_ev", "ped_moderate", 1001).config_tag == "base"
    job = make_job("GW_RTOS", "testbed_a", "vc_082", "single_ev", "ped_moderate", 1001, ssm=True)
    assert job.run_key == "GW_RTOS__ssm1"
    job = make_job("B1_FT", "testbed_a", "vc_082", "single_ev", "ped_moderate", 1001, ssm=True,
                   ssm_ttc_threshold_s=1.5, ssm_pet_threshold_s=1.0)
    assert job.config_tag == "ssm1_spet1"
    cfg = ControllerRunConfig()
    assert cfg.ssm is False and cfg.ssm_ttc_threshold_s == 1.5 and cfg.ssm_pet_threshold_s == 1.5


def test_add_ssm_outputs_command(tmp_path: Path) -> None:
    cmd = ["sumo", "--additional-files", "e2.add.xml", "--seed", "1"]
    cfg = ControllerRunConfig(ssm=True, ssm_pet_threshold_s=1.0)
    new_cmd, outputs = _add_ssm_outputs(cmd, {}, tmp_path, "R", cfg, NET_A)
    assert new_cmd[2] == f"e2.add.xml,{tmp_path / 'R.fcd_filter.add.xml'}"
    i = new_cmd.index("--device.ssm.probability")
    assert new_cmd[i + 1] == "1"
    assert new_cmd[new_cmd.index("--device.ssm.measures") + 1] == "TTC DRAC PET"
    assert new_cmd[new_cmd.index("--device.ssm.thresholds") + 1] == "1.5 3 1"
    assert new_cmd[new_cmd.index("--device.ssm.file") + 1] == str(outputs["ssm"])
    assert new_cmd[new_cmd.index("--fcd-output") + 1] == str(outputs["fcd"])
    assert outputs["fcd_filter_add"].exists()
