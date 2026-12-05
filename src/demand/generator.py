"""Deterministic Paired Common Random Numbers (CRN) demand & SUMO CLI generator."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from src.demand.calibration import (
    CalibratedDemandRates,
    EVProfile,
    PedestrianRegime,
    SaturationRegime,
    calibrate_demand_rates,
)
from src.demand.testbed_registry import (
    CorridorMeta,
    load_corridor_meta,
    resolve_testbed_paths,
)
from src.demand.vehicle_types import (
    EV_TIER1_VTYPE_ID,
    EV_TIER2_VTYPE_ID,
    PASSENGER_VTYPE_ID,
    PEDESTRIAN_VTYPE_ID,
    append_calibrated_vtypes,
    assert_no_bluelight_in_xml,
)
from src.utils.sumo_env import get_sumo_binary

MIN_LANE_INSERTION_HEADWAY_S = 1.25


@dataclass(frozen=True)
class ScenarioSpec:
    """Complete parameter tuple uniquely identifying a paired-CRN demand scenario."""

    testbed: str
    saturation: SaturationRegime
    ev_profile: EVProfile
    ped_regime: PedestrianRegime
    seed: int
    sim_horizon_s: float = 4200.0
    warmup_s: float = 600.0
    step_length_s: float = 1.0


@dataclass(frozen=True)
class EVMissionRecord:
    """Metadata for a scheduled emergency vehicle dispatch."""

    ev_id: str
    vtype_id: str
    criticality_tier: int
    depart_s: float
    edges: tuple[str, ...]
    target_tls_id: str | None = None


@dataclass(frozen=True)
class GeneratedDemandSummary:
    """Audit summary returned after writing a paired-seed .rou.xml file."""

    rou_file: Path
    spec: ScenarioSpec
    calibrated_rates: CalibratedDemandRates
    civilian_count_total: int
    civilian_count_active_window: int
    pedestrian_count_total: int
    pedestrian_count_active_window: int
    empirical_vc_active_window: float
    empirical_ped_per_min_by_tls: dict[str, float]
    ev_missions: tuple[EVMissionRecord, ...]


def _sample_poisson_departures(
    rng: np.random.Generator,
    rate_per_sec: float,
    horizon_s: float,
    min_headway_s: float = 0.0,
) -> list[float]:
    """Generate sorted arrival timestamps in [0, horizon_s) matching target `rate_per_sec`."""
    if rate_per_sec <= 1e-9:
        return []

    mean_interarrival = 1.0 / rate_per_sec
    shifted_scale = max(0.05, mean_interarrival - min_headway_s)

    departures: list[float] = []
    # Initial phase offset uniform on [0, mean_interarrival) for stationary Poisson start
    t = float(rng.uniform(0.0, min(mean_interarrival, 30.0)))
    while t < horizon_s:
        departures.append(round(t, 2))
        dt = min_headway_s + float(rng.exponential(shifted_scale))
        t += dt
    return departures


def _schedule_ev_missions(
    rng_ev: np.random.Generator,
    spec: ScenarioSpec,
    meta: CorridorMeta,
) -> list[EVMissionRecord]:
    """Schedule EV missions strictly inside the post-warmup analysis window [600s, 4200s]."""
    missions: list[EVMissionRecord] = []

    if spec.ev_profile == EVProfile.SINGLE_EV:
        t0 = round(float(rng_ev.uniform(900.0, 1100.0)), 1)
        missions.append(
            EVMissionRecord(
                ev_id="ev_single_tier1_0",
                vtype_id=EV_TIER1_VTYPE_ID,
                criticality_tier=1,
                depart_s=t0,
                edges=meta.primary_ev_edges,
                target_tls_id=meta.corridor_tls_ids[0],
            )
        )

    elif spec.ev_profile == EVProfile.BURST_3EV:
        # 3 sequential EVs within a 10-minute (600 s) burst window
        t0 = round(float(rng_ev.uniform(850.0, 1000.0)), 1)
        gap1 = round(float(rng_ev.uniform(165.0, 205.0)), 1)
        gap2 = round(float(rng_ev.uniform(165.0, 205.0)), 1)
        t_list = (t0, round(t0 + gap1, 1), round(t0 + gap1 + gap2, 1))
        for i, t_dep in enumerate(t_list):
            missions.append(
                EVMissionRecord(
                    ev_id=f"ev_burst_tier1_{i}",
                    vtype_id=EV_TIER1_VTYPE_ID,
                    criticality_tier=1,
                    depart_s=t_dep,
                    edges=meta.primary_ev_edges,
                    target_tls_id=meta.corridor_tls_ids[0],
                )
            )

    elif spec.ev_profile == EVProfile.CONFLICT_MULTIEV:
        # Simultaneous converging multi-EV wave at `conflict_spec.target_tls_id`
        cspec = meta.conflict_spec
        t_meet = float(rng_ev.uniform(1020.0, 1180.0))

        t_art = max(spec.warmup_s + 60.0, round(t_meet - cspec.arterial_travel_time_to_tls_s, 1))
        missions.append(
            EVMissionRecord(
                ev_id="ev_conflict_tier1_arterial",
                vtype_id=EV_TIER1_VTYPE_ID,
                criticality_tier=1,
                depart_s=t_art,
                edges=cspec.arterial_edges,
                target_tls_id=cspec.target_tls_id,
            )
        )

        for idx, (cross_edges, cross_tt) in enumerate(
            zip(cspec.cross_routes, cspec.cross_travel_times_to_tls_s)
        ):
            jitter = float(rng_ev.uniform(-1.5, 1.5))
            t_cross = max(spec.warmup_s + 60.0, round(t_meet - cross_tt + jitter, 1))
            # First cross-street EV is Tier-2 secondary; optional 2nd cross-street EV is Tier-2
            missions.append(
                EVMissionRecord(
                    ev_id=f"ev_conflict_tier2_cross_{idx}",
                    vtype_id=EV_TIER2_VTYPE_ID,
                    criticality_tier=2,
                    depart_s=t_cross,
                    edges=cross_edges,
                    target_tls_id=cspec.target_tls_id,
                )
            )
    else:
        raise ValueError(f"Unsupported EVProfile: {spec.ev_profile}")

    return sorted(missions, key=lambda m: (m.depart_s, m.ev_id))


def generate_scenario_routes(
    spec: ScenarioSpec,
    output_rou_path: Path | str,
    meta: CorridorMeta | None = None,
) -> GeneratedDemandSummary:
    """Write a deterministic paired-CRN .rou.xml file and verify strict Construct Validity."""
    corridor_meta = meta if meta is not None else load_corridor_meta(spec.testbed)
    paths = resolve_testbed_paths(corridor_meta.testbed_id)
    rates = calibrate_demand_rates(
        corridor_meta,
        saturation=spec.saturation,
        ped_regime=spec.ped_regime,
        net_path=paths.net_file,
    )

    # Independent CRN sub-streams so EV profile changes never perturb background traffic
    seed_seq = np.random.SeedSequence(int(spec.seed))
    child_civ, child_ped, child_ev = seed_seq.spawn(3)
    rng_civ = np.random.default_rng(child_civ)
    rng_ped = np.random.default_rng(child_ped)
    rng_ev = np.random.default_rng(child_ev)

    routes_root = ET.Element("routes")
    append_calibrated_vtypes(routes_root)

    # Pre-declare named vehicular OD routes
    for od in corridor_meta.od_routes:
        ET.SubElement(
            routes_root,
            "route",
            id=od.route_id,
            edges=" ".join(od.edges),
        )

    # Collect all time-stamped departure elements so we can sort globally by `depart`
    timed_elements: list[tuple[float, str, ET.Element]] = []

    civ_total = 0
    civ_active = 0
    for od in corridor_meta.od_routes:
        vph = rates.route_vph.get(od.route_id, 0.0)
        deps = _sample_poisson_departures(
            rng_civ,
            rate_per_sec=vph / 3600.0,
            horizon_s=spec.sim_horizon_s,
            min_headway_s=MIN_LANE_INSERTION_HEADWAY_S,
        )
        for idx, dep_t in enumerate(deps):
            vid = f"veh_{od.route_id}_{idx}"
            veh_el = ET.Element(
                "vehicle",
                attrib={
                    "id": vid,
                    "type": PASSENGER_VTYPE_ID,
                    "route": od.route_id,
                    "depart": f"{dep_t:.2f}",
                    "departLane": "best",
                    "departSpeed": "max",
                },
            )
            timed_elements.append((dep_t, vid, veh_el))
            civ_total += 1
            if dep_t >= spec.warmup_s:
                civ_active += 1

    ev_missions = _schedule_ev_missions(rng_ev, spec, corridor_meta)
    for m in ev_missions:
        ev_el = ET.Element(
            "vehicle",
            attrib={
                "id": m.ev_id,
                "type": m.vtype_id,
                "depart": f"{m.depart_s:.2f}",
                "departLane": "best",
                "departSpeed": "max",
            },
        )
        ET.SubElement(ev_el, "route", edges=" ".join(m.edges))
        ET.SubElement(
            ev_el, "param", key="criticality_tier", value=str(m.criticality_tier)
        )
        timed_elements.append((m.depart_s, m.ev_id, ev_el))

    ped_total = 0
    ped_active = 0
    ped_active_by_tls: dict[str, int] = {tls_id: 0 for tls_id in rates.junction_ped_per_min}

    for walk in corridor_meta.ped_walks:
        ped_per_min = rates.walk_ped_per_min.get(walk.walk_id, 0.0)
        deps = _sample_poisson_departures(
            rng_ped,
            rate_per_sec=ped_per_min / 60.0,
            horizon_s=spec.sim_horizon_s,
            min_headway_s=0.1,
        )
        for idx, dep_t in enumerate(deps):
            pid = f"ped_{walk.walk_id}_{idx}"
            person_el = ET.Element(
                "person",
                attrib={
                    "id": pid,
                    "type": PEDESTRIAN_VTYPE_ID,
                    "depart": f"{dep_t:.2f}",
                    "departPos": "random",
                },
            )
            ET.SubElement(
                person_el,
                "walk",
                attrib={
                    "edges": " ".join(walk.edges),
                    "arrivalPos": "random",
                },
            )
            timed_elements.append((dep_t, pid, person_el))
            ped_total += 1
            if dep_t >= spec.warmup_s:
                ped_active += 1
                ped_active_by_tls[walk.tls_id] = ped_active_by_tls.get(walk.tls_id, 0) + 1

    timed_elements.sort(key=lambda item: (item[0], item[1]))
    for _, _, el in timed_elements:
        routes_root.append(el)

    out_path = Path(output_rou_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(routes_root, space="  ")
    ET.ElementTree(routes_root).write(out_path, encoding="utf-8", xml_declaration=True)

    # Mandatory Construct Validity audit
    assert_no_bluelight_in_xml(out_path)

    active_hours = max((spec.sim_horizon_s - spec.warmup_s) / 3600.0, 1e-6)
    active_minutes = max((spec.sim_horizon_s - spec.warmup_s) / 60.0, 1e-6)
    empirical_vph = civ_active / active_hours
    empirical_vc = empirical_vph / max(rates.total_target_capacity_vph, 1e-6)
    empirical_ped_per_min = {
        tls_id: count / active_minutes for tls_id, count in ped_active_by_tls.items()
    }

    return GeneratedDemandSummary(
        rou_file=out_path,
        spec=spec,
        calibrated_rates=rates,
        civilian_count_total=civ_total,
        civilian_count_active_window=civ_active,
        pedestrian_count_total=ped_total,
        pedestrian_count_active_window=ped_active,
        empirical_vc_active_window=empirical_vc,
        empirical_ped_per_min_by_tls=empirical_ped_per_min,
        ev_missions=tuple(ev_missions),
    )


def build_benchmark_sumo_command(
    testbed: str,
    rou_file: Path | str,
    output_dir: Path | str,
    seed: int,
    step_length_s: float = 1.0,
    gui: bool = False,
    run_prefix: str = "run",
    time_to_teleport_s: float = 300.0,
) -> tuple[list[str], dict[str, Path]]:
    """Construct the exact SUMO CLI argument list enforcing all benchmark rules.

    `time_to_teleport_s` is SUMO's `--time-to-teleport` (default 300 s, as in m5-complete; a
    negative value such as -1 disables teleporting). It is written with `:g`, so the default is
    the same "300" token as before.
    """
    paths = resolve_testbed_paths(testbed)
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    outputs = {
        "tripinfo": out_dir / f"{run_prefix}.tripinfo.xml",
        "personinfo": out_dir / f"{run_prefix}.personinfo.xml",
        "queue": out_dir / f"{run_prefix}.queue.xml",
        "emission": out_dir / f"{run_prefix}.emission.xml",
        "statistic": out_dir / f"{run_prefix}.stat.xml",
    }

    binary = get_sumo_binary("sumo-gui" if gui else "sumo")
    cmd = [
        binary,
        "--net-file",
        str(paths.net_file),
        "--route-files",
        str(Path(rou_file)),
        "--additional-files",
        str(paths.e2_file),
        "--step-length",
        f"{step_length_s}",
        "--pedestrian.model",
        "striping",
        "--pedestrian.striping.dawdling",
        "0.15",
        "--time-to-teleport",
        f"{float(time_to_teleport_s):g}",
        "--tripinfo-output",
        str(outputs["tripinfo"]),
        "--tripinfo-output.write-unfinished",
        "true",
        "--personinfo-output",
        str(outputs["personinfo"]),
        "--queue-output",
        str(outputs["queue"]),
        "--queue-output.period",
        "5.0",
        "--emission-output",
        str(outputs["emission"]),
        "--device.emissions.period",
        "10.0",
        "--device.emissions.probability",
        "1.0",
        "--statistic-output",
        str(outputs["statistic"]),
        "--collision.check-junctions",
        "true",
        "--collision.action",
        "warn",
        "--seed",
        str(int(seed)),
        "--error-log",
        str(out_dir / f"{run_prefix}.errors.log"),
        "--no-warnings",
        "false",
        "--no-step-log",
        "true",
    ]
    return cmd, outputs
