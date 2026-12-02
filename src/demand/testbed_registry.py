"""Testbed path resolution and typed corridor metadata schemas for Testbeds A and B."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
NETWORKS_DIR = REPO_ROOT / "networks"

TESTBED_ALIASES: dict[str, tuple[str, str]] = {
    "testbed_a": ("testbed_a", "canonical_4int"),
    "canonical_4int": ("testbed_a", "canonical_4int"),
    "testbed_b": ("testbed_b", "baguio_cbd"),
    "baguio_cbd": ("testbed_b", "baguio_cbd"),
}


@dataclass(frozen=True)
class TestbedPaths:
    """Resolved filesystem paths for a compiled SUMO testbed."""

    testbed_id: str
    canonical_alias: str
    directory: Path
    net_file: Path
    e2_file: Path
    meta_file: Path
    sumocfg_file: Path


@dataclass(frozen=True)
class ODRouteSpec:
    """Validated vehicular origin-destination route across a testbed."""

    route_id: str
    edges: tuple[str, ...]
    category: str  # "arterial_primary" | "arterial_reverse" | "cross_street" | "secondary"
    entry_tls_id: str | None = None
    entry_movement_id: int | None = None
    weight: float = 1.0
    free_flow_to_entry_tls_s: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "route_id": self.route_id,
            "edges": list(self.edges),
            "category": self.category,
            "entry_tls_id": self.entry_tls_id,
            "entry_movement_id": self.entry_movement_id,
            "weight": self.weight,
            "free_flow_to_entry_tls_s": self.free_flow_to_entry_tls_s,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ODRouteSpec:
        return cls(
            route_id=str(data["route_id"]),
            edges=tuple(str(e) for e in data["edges"]),
            category=str(data["category"]),
            entry_tls_id=str(data["entry_tls_id"]) if data.get("entry_tls_id") is not None else None,
            entry_movement_id=int(data["entry_movement_id"]) if data.get("entry_movement_id") is not None else None,
            weight=float(data.get("weight", 1.0)),
            free_flow_to_entry_tls_s=float(data.get("free_flow_to_entry_tls_s", 0.0)),
        )


@dataclass(frozen=True)
class PedWalkSpec:
    """Validated pedestrian sidewalk-to-crosswalk-to-sidewalk walk route."""

    walk_id: str
    edges: tuple[str, ...]
    tls_id: str
    crossing_ids: tuple[str, ...] = ()
    weight: float = 1.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "walk_id": self.walk_id,
            "edges": list(self.edges),
            "tls_id": self.tls_id,
            "crossing_ids": list(self.crossing_ids),
            "weight": self.weight,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PedWalkSpec:
        return cls(
            walk_id=str(data["walk_id"]),
            edges=tuple(str(e) for e in data["edges"]),
            tls_id=str(data["tls_id"]),
            crossing_ids=tuple(str(c) for c in data.get("crossing_ids", ())),
            weight=float(data.get("weight", 1.0)),
        )


@dataclass(frozen=True)
class ConflictScenarioSpec:
    """Converging multi-EV route configuration targeting a shared signalized junction."""

    target_tls_id: str
    arterial_edges: tuple[str, ...]
    arterial_travel_time_to_tls_s: float
    cross_routes: tuple[tuple[str, ...], ...]
    cross_travel_times_to_tls_s: tuple[float, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "target_tls_id": self.target_tls_id,
            "arterial_edges": list(self.arterial_edges),
            "arterial_travel_time_to_tls_s": self.arterial_travel_time_to_tls_s,
            "cross_routes": [list(r) for r in self.cross_routes],
            "cross_travel_times_to_tls_s": list(self.cross_travel_times_to_tls_s),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ConflictScenarioSpec:
        return cls(
            target_tls_id=str(data["target_tls_id"]),
            arterial_edges=tuple(str(e) for e in data["arterial_edges"]),
            arterial_travel_time_to_tls_s=float(data["arterial_travel_time_to_tls_s"]),
            cross_routes=tuple(tuple(str(e) for e in r) for r in data["cross_routes"]),
            cross_travel_times_to_tls_s=tuple(float(t) for t in data["cross_travel_times_to_tls_s"]),
        )


@dataclass(frozen=True)
class JunctionMeta:
    """Per-TLS topology, detector, grade, and movement compatibility metadata."""

    tls_id: str
    x: float
    y: float
    z: float
    intersection_width_m: float
    route_to_lanes: dict[int, tuple[str, ...]]
    route_to_e2_detectors: dict[int, tuple[str, ...]]
    route_to_downstream_e2: dict[int, tuple[str, ...]]
    route_grades: dict[int, float]
    route_speeds_mps: dict[int, float]
    phase_to_routes: dict[int, tuple[int, ...]]
    compatibility_matrix: tuple[tuple[int, ...], ...]
    downstream_tls_by_route: dict[int, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "tls_id": self.tls_id,
            "x": self.x,
            "y": self.y,
            "z": self.z,
            "intersection_width_m": self.intersection_width_m,
            "route_to_lanes": {str(k): list(v) for k, v in self.route_to_lanes.items()},
            "route_to_e2_detectors": {str(k): list(v) for k, v in self.route_to_e2_detectors.items()},
            "route_to_downstream_e2": {str(k): list(v) for k, v in self.route_to_downstream_e2.items()},
            "route_grades": {str(k): float(v) for k, v in self.route_grades.items()},
            "route_speeds_mps": {str(k): float(v) for k, v in self.route_speeds_mps.items()},
            "phase_to_routes": {str(k): list(v) for k, v in self.phase_to_routes.items()},
            "compatibility_matrix": [list(row) for row in self.compatibility_matrix],
            "downstream_tls_by_route": {str(k): str(v) for k, v in self.downstream_tls_by_route.items()},
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> JunctionMeta:
        return cls(
            tls_id=str(data["tls_id"]),
            x=float(data["x"]),
            y=float(data["y"]),
            z=float(data.get("z", 0.0)),
            intersection_width_m=float(data.get("intersection_width_m", 14.0)),
            route_to_lanes={int(k): tuple(str(x) for x in v) for k, v in data["route_to_lanes"].items()},
            route_to_e2_detectors={
                int(k): tuple(str(x) for x in v) for k, v in data["route_to_e2_detectors"].items()
            },
            route_to_downstream_e2={
                int(k): tuple(str(x) for x in v) for k, v in data["route_to_downstream_e2"].items()
            },
            route_grades={int(k): float(v) for k, v in data["route_grades"].items()},
            route_speeds_mps={int(k): float(v) for k, v in data["route_speeds_mps"].items()},
            phase_to_routes={int(k): tuple(int(x) for x in v) for k, v in data["phase_to_routes"].items()},
            compatibility_matrix=tuple(
                tuple(int(x) for x in row) for row in data["compatibility_matrix"]
            ),
            downstream_tls_by_route={
                int(k): str(v) for k, v in data.get("downstream_tls_by_route", {}).items()
            },
        )


@dataclass(frozen=True)
class CorridorMeta:
    """Complete testbed manifest consumed by demand generators and controllers."""

    testbed_id: str
    canonical_alias: str
    net_file: str
    e2_file: str
    sumocfg_file: str
    corridor_tls_ids: tuple[str, ...]
    all_tls_ids: tuple[str, ...]
    grade_source: str  # "flat_canonical" | "osm_ele" | "synthetic_minus_5pct"
    steepest_corridor_grade: float
    steepest_edge_id: str
    primary_ev_edges: tuple[str, ...]
    reverse_ev_edges: tuple[str, ...]
    conflict_spec: ConflictScenarioSpec
    od_routes: tuple[ODRouteSpec, ...]
    ped_walks: tuple[PedWalkSpec, ...]
    junctions: dict[str, JunctionMeta]
    bbox_wgs84: tuple[float, float, float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "testbed_id": self.testbed_id,
            "canonical_alias": self.canonical_alias,
            "net_file": self.net_file,
            "e2_file": self.e2_file,
            "sumocfg_file": self.sumocfg_file,
            "corridor_tls_ids": list(self.corridor_tls_ids),
            "all_tls_ids": list(self.all_tls_ids),
            "grade_source": self.grade_source,
            "steepest_corridor_grade": self.steepest_corridor_grade,
            "steepest_edge_id": self.steepest_edge_id,
            "primary_ev_edges": list(self.primary_ev_edges),
            "reverse_ev_edges": list(self.reverse_ev_edges),
            "conflict_spec": self.conflict_spec.to_dict(),
            "od_routes": [r.to_dict() for r in self.od_routes],
            "ped_walks": [w.to_dict() for w in self.ped_walks],
            "junctions": {k: v.to_dict() for k, v in self.junctions.items()},
            "bbox_wgs84": list(self.bbox_wgs84) if self.bbox_wgs84 is not None else None,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CorridorMeta:
        bbox_raw = data.get("bbox_wgs84")
        bbox = (
            (float(bbox_raw[0]), float(bbox_raw[1]), float(bbox_raw[2]), float(bbox_raw[3]))
            if bbox_raw is not None
            else None
        )
        return cls(
            testbed_id=str(data["testbed_id"]),
            canonical_alias=str(data["canonical_alias"]),
            net_file=str(data["net_file"]),
            e2_file=str(data["e2_file"]),
            sumocfg_file=str(data["sumocfg_file"]),
            corridor_tls_ids=tuple(str(x) for x in data["corridor_tls_ids"]),
            all_tls_ids=tuple(str(x) for x in data["all_tls_ids"]),
            grade_source=str(data["grade_source"]),
            steepest_corridor_grade=float(data["steepest_corridor_grade"]),
            steepest_edge_id=str(data["steepest_edge_id"]),
            primary_ev_edges=tuple(str(x) for x in data["primary_ev_edges"]),
            reverse_ev_edges=tuple(str(x) for x in data["reverse_ev_edges"]),
            conflict_spec=ConflictScenarioSpec.from_dict(data["conflict_spec"]),
            od_routes=tuple(ODRouteSpec.from_dict(r) for r in data["od_routes"]),
            ped_walks=tuple(PedWalkSpec.from_dict(w) for w in data["ped_walks"]),
            junctions={str(k): JunctionMeta.from_dict(v) for k, v in data["junctions"].items()},
            bbox_wgs84=bbox,
        )


def resolve_testbed_paths(name: str, networks_root: Path | None = None) -> TestbedPaths:
    """Resolve 'testbed_a'/'canonical_4int' or 'testbed_b'/'baguio_cbd' to canonical paths."""
    key = name.strip().lower()
    if key not in TESTBED_ALIASES:
        raise ValueError(
            f"Unknown testbed '{name}'. Valid names: {sorted(TESTBED_ALIASES.keys())}"
        )
    testbed_id, canonical_alias = TESTBED_ALIASES[key]
    root = networks_root if networks_root is not None else NETWORKS_DIR
    directory = root / testbed_id
    return TestbedPaths(
        testbed_id=testbed_id,
        canonical_alias=canonical_alias,
        directory=directory,
        net_file=directory / f"{testbed_id}.net.xml",
        e2_file=directory / "e2.add.xml",
        meta_file=directory / "corridor_meta.json",
        sumocfg_file=directory / f"{testbed_id}.sumocfg",
    )


def save_corridor_meta(meta: CorridorMeta, path: Path) -> None:
    """Write CorridorMeta deterministically to JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(meta.to_dict(), indent=2, sort_keys=True) + "\n", encoding="utf-8")


def load_corridor_meta(name_or_path: str | Path) -> CorridorMeta:
    """Load CorridorMeta by testbed name/alias or direct JSON path."""
    if isinstance(name_or_path, Path) or str(name_or_path).endswith(".json"):
        meta_path = Path(name_or_path)
    else:
        meta_path = resolve_testbed_paths(str(name_or_path)).meta_file
    if not meta_path.exists():
        raise FileNotFoundError(f"Corridor metadata file not found: {meta_path}")
    return CorridorMeta.from_dict(json.loads(meta_path.read_text(encoding="utf-8")))
