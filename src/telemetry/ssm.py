"""R1 P5: surrogate safety measures (SSM) in place of the collision count.

Two sources, both parsed inside the run and then deleted (see `src.batch.runner.execute_run`):

1. SUMO's SSM device on every vehicle (`--device.ssm.probability 1`, measures TTC DRAC PET) writes one
   `<conflict>` per (ego, foe) encounter. Every vehicle carries a device, so each encounter appears
   twice (once from each side); conflicts are therefore de-duplicated per measure on the unordered
   vehicle pair, the measure's time, and its value. KPIs (analysis window [warmup, horizon] by the
   time of the measure):
     ssm_ttc_conflicts  de-duplicated encounters with minTTC < ttc_threshold
     ssm_pet_conflicts  de-duplicated encounters with PET    < pet_threshold
     ssm_drac_max       largest maxDRAC [m/s^2] over the encounters (0 when none)
   SUMO 1.28's SSM device only tracks vehicle foes (a 1,500 s probe at 13,968 pedestrians logged
   6,402 conflicts, none with a person ego or foe), so vehicle-pedestrian conflicts come from (2).

2. Vehicle-pedestrian post-encroachment time from FCD at every signalized crosswalk. FCD is restricted
   with `--fcd-output.filter-shapes` to a buffered rectangle around each crossing. A conflict zone is
   the part of the crossing (crossing frame: s along the crossing, t across it, |t| <= width/2) swept
   by one conflicting link, i.e. one vehicle connection whose internal lane(s) cross that crossing
   (s-range of the via-lane centreline inside the crossing, padded by half the lane width). Per zone:
     - a pedestrian occupies the zone from the moment its position enters it until it leaves;
     - a vehicle that used the link (an FCD sample on one of the link's via lanes, or consecutive
       samples on the link's from-lane then to-lane) occupies it from front-bumper entry to rear
       exit (rear = front - length * heading);
     - entry/exit instants are interpolated linearly between the 1 s FCD samples.
   PET events per zone: for every pedestrian, the next vehicle entering after the pedestrian left;
   for every vehicle, the next pedestrian entering after the vehicle left; a pedestrian and a vehicle
   occupying the zone at the same time is an event with PET = 0. Events count in the analysis window
   by the second road user's entry time.
     ped_pet_conflicts  events with PET < pet_threshold (includes the PET = 0 overlaps)
     ped_pet_overlaps   events with simultaneous occupancy (PET = 0)
     ped_pet_events     all PET events in the window
     ped_pet_min_s      smallest PET in the window (absent when there is no event)
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np

SSM_MEASURES: str = "TTC DRAC PET"
DEFAULT_DRAC_THRESHOLD: float = 3.0  # SUMO's default DRAC threshold [m/s^2]
FCD_FILTER_BUFFER_M: float = 30.0  # > max step travel (~20 m) + EV length, so entries/exits are bracketed
FCD_ATTRIBUTES: str = "x,y,angle,lane,edge,type"
DEFAULT_VEHICLE_LENGTH_M: float = 5.0  # SUMO DEFAULT_VEHTYPE length
_END_EPS_M: float = 0.05  # zones stop 5 cm inside the crossing ends (pedestrians wait exactly at s = 0 / L)


# --------------------------------------------------------------------------------------------------
# SUMO command-line fragments
# --------------------------------------------------------------------------------------------------
def ssm_sumo_args(
    ssm_file: Path | str,
    ttc_threshold_s: float,
    pet_threshold_s: float,
    drac_threshold: float = DEFAULT_DRAC_THRESHOLD,
) -> list[str]:
    """SSM device on every vehicle with TTC/DRAC/PET, one global output file."""
    return [
        "--device.ssm.probability", "1",
        "--device.ssm.deterministic", "true",
        "--device.ssm.measures", SSM_MEASURES,
        "--device.ssm.thresholds", f"{ttc_threshold_s:g} {drac_threshold:g} {pet_threshold_s:g}",
        "--device.ssm.file", str(ssm_file),
    ]


def fcd_sumo_args(fcd_file: Path | str, shape_ids: list[str]) -> list[str]:
    """FCD restricted to the crossing filter polygons (vehicles and persons)."""
    return [
        "--fcd-output", str(fcd_file),
        "--fcd-output.filter-shapes", ",".join(shape_ids),
        "--fcd-output.attributes", FCD_ATTRIBUTES,
    ]


# --------------------------------------------------------------------------------------------------
# (1) SSM device output
# --------------------------------------------------------------------------------------------------
def _num(value: str | None) -> float | None:
    if value is None or value == "NA":
        return None
    try:
        v = float(value)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def parse_ssm_output(
    path: Path | str,
    warmup_s: float,
    horizon_s: float,
    ttc_threshold_s: float,
    pet_threshold_s: float,
) -> dict[str, Any]:
    """De-duplicated SSM conflict counts and max DRAC over [warmup_s, horizon_s]."""
    ttc_keys: set[tuple[Any, ...]] = set()
    pet_keys: set[tuple[Any, ...]] = set()
    drac_max = 0.0
    records = 0
    person_foes = 0
    for _, elem in ET.iterparse(str(path), events=("end",)):
        if elem.tag != "conflict":
            continue
        records += 1
        ego, foe = elem.get("ego", ""), elem.get("foe", "")
        if ego.startswith("ped") or foe.startswith("ped"):
            person_foes += 1
        pair = tuple(sorted((ego, foe)))
        for child in elem:
            t = _num(child.get("time"))
            v = _num(child.get("value"))
            if t is None or v is None or not (warmup_s <= t <= horizon_s):
                continue
            key = (pair, round(t, 2), round(v, 3))
            if child.tag == "minTTC" and v < ttc_threshold_s:
                ttc_keys.add(key)
            elif child.tag == "PET" and v < pet_threshold_s:
                pet_keys.add(key)
            elif child.tag == "maxDRAC":
                drac_max = max(drac_max, v)
        elem.clear()
    return {
        "ttc_conflicts": len(ttc_keys),
        "pet_conflicts": len(pet_keys),
        "drac_max": drac_max,
        "conflict_records": records,
        "person_foe_records": person_foes,
    }


# --------------------------------------------------------------------------------------------------
# (2) Crosswalk conflict zones from the network
# --------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class CrossingFrame:
    crossing_id: str
    origin: tuple[float, float]
    u: tuple[float, float]  # unit vector along the crossing
    n: tuple[float, float]  # unit normal
    length_m: float
    half_width_m: float

    def to_local(self, x: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        dx, dy = x - self.origin[0], y - self.origin[1]
        return dx * self.u[0] + dy * self.u[1], dx * self.n[0] + dy * self.n[1]

    def filter_polygon(self, buffer_m: float) -> list[tuple[float, float]]:
        corners = []
        for s, t in ((-buffer_m, -self.half_width_m - buffer_m),
                     (self.length_m + buffer_m, -self.half_width_m - buffer_m),
                     (self.length_m + buffer_m, self.half_width_m + buffer_m),
                     (-buffer_m, self.half_width_m + buffer_m)):
            corners.append((self.origin[0] + s * self.u[0] + t * self.n[0],
                            self.origin[1] + s * self.u[1] + t * self.n[1]))
        return corners


@dataclass(frozen=True)
class ConflictZone:
    """Part [s_lo, s_hi] x [-w/2, w/2] of one crossing swept by one vehicle link."""

    crossing: CrossingFrame
    from_lane: str
    to_lane: str
    via_lanes: tuple[str, ...]
    s_lo: float
    s_hi: float

    @property
    def zone_id(self) -> str:
        return f"{self.crossing.crossing_id}|{self.from_lane}>{self.to_lane}"


def _densify(shape: list[tuple[float, float]], step: float = 0.2) -> np.ndarray:
    pts: list[tuple[float, float]] = []
    for (x0, y0), (x1, y1) in zip(shape[:-1], shape[1:]):
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
        for k in range(n):
            f = k / n
            pts.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
    pts.append(shape[-1])
    return np.asarray(pts, dtype=float)


@lru_cache(maxsize=8)
def crosswalk_conflict_zones(net_file: str) -> tuple[tuple[CrossingFrame, ...], tuple[ConflictZone, ...]]:
    """Signalized crossings and their per-link conflict zones (cached per network file)."""
    import sumolib  # type: ignore[import-untyped]

    net = sumolib.net.readNet(net_file, withInternal=True, withPedestrianConnections=True)
    frames: list[CrossingFrame] = []
    by_node: dict[str, list[CrossingFrame]] = defaultdict(list)
    for edge in net.getEdges(withInternal=True):
        if edge.getFunction() != "crossing" or edge.getFromNode().getType() != "traffic_light":
            continue
        lane = edge.getLanes()[0]
        shape = lane.getShape()
        (x0, y0), (x1, y1) = shape[0], shape[-1]
        length = math.hypot(x1 - x0, y1 - y0)
        u = ((x1 - x0) / length, (y1 - y0) / length)
        frame = CrossingFrame(edge.getID(), (x0, y0), u, (-u[1], u[0]), length, lane.getWidth() / 2.0)
        frames.append(frame)
        by_node[edge.getFromNode().getID()].append(frame)

    zones: list[ConflictZone] = []
    for node_id, node_frames in by_node.items():
        node = net.getNode(node_id)
        for in_edge in node.getIncoming():
            if in_edge.getFunction() not in ("", "normal"):
                continue
            for in_lane in in_edge.getLanes():
                for con in in_lane.getOutgoing():
                    via_id = con.getViaLaneID()
                    if not via_id or not (in_lane.allows("passenger") or in_lane.allows("emergency")):
                        continue
                    chain: list[Any] = []
                    lane_obj = net.getLane(via_id)
                    while lane_obj is not None and lane_obj.getEdge().getFunction() == "internal":
                        chain.append(lane_obj)
                        nxt = [o.getToLane() for o in lane_obj.getOutgoing()
                               if o.getToLane().getEdge().getFunction() == "internal"]
                        lane_obj = nxt[0] if nxt else None
                    for frame in node_frames:
                        s_vals: list[float] = []
                        pad = 0.0
                        for via in chain:
                            pts = _densify(via.getShape())
                            s, t = frame.to_local(pts[:, 0], pts[:, 1])
                            inside = (np.abs(t) <= frame.half_width_m) & (s >= 0.0) & (s <= frame.length_m)
                            if inside.any():
                                s_vals.extend(s[inside].tolist())
                                pad = max(pad, via.getWidth() / 2.0)
                        if not s_vals:
                            continue
                        zones.append(ConflictZone(
                            crossing=frame,
                            from_lane=in_lane.getID(),
                            to_lane=con.getToLane().getID(),
                            via_lanes=tuple(v.getID() for v in chain),
                            s_lo=max(_END_EPS_M, min(s_vals) - pad),
                            s_hi=min(frame.length_m - _END_EPS_M, max(s_vals) + pad),
                        ))
    return tuple(frames), tuple(zones)


def write_fcd_filter_additional(frames: tuple[CrossingFrame, ...], path: Path | str) -> list[str]:
    """Write the buffered crossing polygons used by --fcd-output.filter-shapes; return their ids."""
    root = ET.Element("additional")
    ids: list[str] = []
    for i, frame in enumerate(frames):
        pid = f"ssm_fcd_{i}"
        ids.append(pid)
        shape = " ".join(f"{x:.2f},{y:.2f}" for x, y in frame.filter_polygon(FCD_FILTER_BUFFER_M))
        ET.SubElement(root, "poly", {"id": pid, "type": "ssm_fcd_filter", "color": "0,0,0",
                                     "fill": "0", "layer": "0", "shape": shape})
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(str(path), encoding="utf-8", xml_declaration=True)
    return ids


def vtype_lengths(rou_file: Path | str) -> dict[str, float]:
    lengths: dict[str, float] = {}
    for _, elem in ET.iterparse(str(rou_file), events=("end",)):
        if elem.tag == "vType":
            lengths[elem.get("id", "")] = float(elem.get("length", DEFAULT_VEHICLE_LENGTH_M))
        elem.clear()
    return lengths


# --------------------------------------------------------------------------------------------------
# (2) FCD -> occupancy intervals -> PET
# --------------------------------------------------------------------------------------------------
def _clip_segment(
    s0: float, t0: float, s1: float, t1: float, s_lo: float, s_hi: float, half_w: float
) -> tuple[float, float] | None:
    """Liang-Barsky: parameter interval [a, b] of segment p0->p1 inside the rectangle, or None."""
    a, b = 0.0, 1.0
    ds, dt = s1 - s0, t1 - t0
    for p, q in ((-ds, s0 - s_lo), (ds, s_hi - s0), (-dt, t0 + half_w), (dt, half_w - t0)):
        if p == 0.0:
            if q < 0.0:
                return None
            continue
        r = q / p
        if p < 0.0:
            a = max(a, r)
        else:
            b = min(b, r)
        if a > b:
            return None
    return a, b


def _point_occupancy(
    times: np.ndarray, s: np.ndarray, t: np.ndarray, zone: ConflictZone, step_s: float
) -> tuple[float, float] | None:
    """[first entry, last exit] of a moving point in the zone, interpolated between samples."""
    hw = zone.crossing.half_width_m
    first: float | None = None
    last: float | None = None
    n = len(times)
    if n == 1:
        inside = zone.s_lo <= s[0] <= zone.s_hi and abs(t[0]) <= hw
        return (float(times[0]), float(times[0])) if inside else None
    for i in range(n - 1):
        dt_ = times[i + 1] - times[i]
        if dt_ > step_s * 1.5:  # gap in the filtered record: test the two samples as points
            for j in (i, i + 1):
                if zone.s_lo <= s[j] <= zone.s_hi and abs(t[j]) <= hw:
                    tj = float(times[j])
                    first = tj if first is None else min(first, tj)
                    last = tj if last is None else max(last, tj)
            continue
        clip = _clip_segment(s[i], t[i], s[i + 1], t[i + 1], zone.s_lo, zone.s_hi, hw)
        if clip is None:
            continue
        ta, tb = float(times[i] + clip[0] * dt_), float(times[i] + clip[1] * dt_)
        first = ta if first is None else min(first, ta)
        last = tb if last is None else max(last, tb)
    return None if first is None else (first, last if last is not None else first)


def _used_link(lanes: list[str], zone: ConflictZone) -> bool:
    via = set(zone.via_lanes)
    if any(lane in via for lane in lanes):
        return True
    return any(a == zone.from_lane and b == zone.to_lane for a, b in zip(lanes[:-1], lanes[1:]))


def _read_fcd(fcd_file: Path | str) -> dict[str, Any]:
    veh: dict[str, list[tuple[float, float, float, float, str, str]]] = defaultdict(list)
    ped: dict[str, list[tuple[float, float, float, str]]] = defaultdict(list)
    t_now = 0.0
    for event, elem in ET.iterparse(str(fcd_file), events=("start", "end")):
        if event == "start":
            if elem.tag == "timestep":
                t_now = float(elem.get("time", "0"))
            continue
        if elem.tag == "vehicle":
            veh[elem.get("id", "")].append((t_now, float(elem.get("x", "nan")), float(elem.get("y", "nan")),
                                            float(elem.get("angle", "0")), elem.get("lane", ""),
                                            elem.get("type", "")))
        elif elem.tag == "person":
            ped[elem.get("id", "")].append((t_now, float(elem.get("x", "nan")), float(elem.get("y", "nan")),
                                            elem.get("edge", "")))
        elif elem.tag == "timestep":
            elem.clear()
    return {"veh": veh, "ped": ped}


def compute_ped_pet(
    fcd_file: Path | str,
    net_file: Path | str,
    rou_file: Path | str,
    warmup_s: float,
    horizon_s: float,
    pet_threshold_s: float,
    step_s: float = 1.0,
) -> dict[str, Any]:
    """Vehicle-pedestrian PET KPIs at every signalized crosswalk from (filtered) FCD output."""
    frames, zones = crosswalk_conflict_zones(str(Path(net_file).resolve()))
    lengths = vtype_lengths(rou_file)
    data = _read_fcd(fcd_file)
    zones_by_crossing: dict[str, list[ConflictZone]] = defaultdict(list)
    for z in zones:
        zones_by_crossing[z.crossing.crossing_id].append(z)

    pets: list[float] = []
    overlaps = 0
    for frame in frames:
        czones = zones_by_crossing.get(frame.crossing_id, [])
        if not czones:
            continue
        reach = FCD_FILTER_BUFFER_M
        # Local coordinates of every road user near this crossing
        ped_tracks: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
        for samples in data["ped"].values():
            # A pedestrian is in the crossing only while on the crossing edge (waiting pedestrians stand
            # on the walking area, at the crossing's end); the samples just before and after a crossing
            # stretch are kept so entry and exit are interpolated.
            on = np.fromiter((r[3] == frame.crossing_id for r in samples), bool, len(samples))
            if not on.any():
                continue
            keep = on.copy()
            keep[1:] |= on[:-1]
            keep[:-1] |= on[1:]
            arr = np.asarray([r[:3] for r in samples], dtype=float)[keep]
            s, t = frame.to_local(arr[:, 1], arr[:, 2])
            ped_tracks.append((arr[:, 0], s, t))
        veh_tracks: list[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, list[str]]] = []
        for samples in data["veh"].values():
            times = np.fromiter((r[0] for r in samples), float, len(samples))
            x = np.fromiter((r[1] for r in samples), float, len(samples))
            y = np.fromiter((r[2] for r in samples), float, len(samples))
            ang = np.radians(np.fromiter((r[3] for r in samples), float, len(samples)))
            length = lengths.get(samples[0][5], DEFAULT_VEHICLE_LENGTH_M)
            # SUMO angle: navigational degrees (0 = north, clockwise); x, y = front bumper
            rx, ry = x - length * np.sin(ang), y - length * np.cos(ang)
            s, t = frame.to_local(x, y)
            near = (np.abs(t) <= frame.half_width_m + reach) & (s >= -reach) & (s <= frame.length_m + reach)
            if not near.any():
                continue
            rs, rt = frame.to_local(rx, ry)
            lanes = [samples[i][4] for i in np.flatnonzero(near)]
            veh_tracks.append((times[near], s[near], t[near], rs[near], rt[near], lanes))

        for zone in czones:
            p_int = [iv for (tm, s, t) in ped_tracks
                     if (iv := _point_occupancy(tm, s, t, zone, step_s)) is not None]
            if not p_int:
                continue
            v_int: list[tuple[float, float]] = []
            for tm, s, t, rs, rt, lanes in veh_tracks:
                if not _used_link(lanes, zone):
                    continue
                front = _point_occupancy(tm, s, t, zone, step_s)
                if front is None:
                    continue
                rear = _point_occupancy(tm, rs, rt, zone, step_s)
                v_int.append((front[0], max(front[1], rear[1]) if rear is not None else front[1]))
            if not v_int:
                continue
            v_in = np.sort(np.asarray([iv[0] for iv in v_int]))
            p_in = np.sort(np.asarray([iv[0] for iv in p_int]))
            # pedestrian leaves -> next vehicle enters; vehicle leaves -> next pedestrian enters
            for leaves, entries in (([iv[1] for iv in p_int], v_in), ([iv[1] for iv in v_int], p_in)):
                for out in leaves:
                    k = int(np.searchsorted(entries, out, side="left"))
                    if k < len(entries):
                        t2 = float(entries[k])
                        if warmup_s <= t2 <= horizon_s:
                            pets.append(t2 - out)
            # simultaneous occupancy -> PET = 0
            for pa, pb in p_int:
                for va, vb in v_int:
                    if va < pb and pa < vb and warmup_s <= max(pa, va) <= horizon_s:
                        pets.append(0.0)
                        overlaps += 1

    pet_arr = np.asarray(pets, dtype=float)
    out: dict[str, Any] = {
        "ped_pet_conflicts": int((pet_arr < pet_threshold_s).sum()),
        "ped_pet_overlaps": int(overlaps),
        "ped_pet_events": int(pet_arr.size),
        "crossings": len(frames),
        "conflict_zones": len(zones),
    }
    if pet_arr.size:
        out["ped_pet_min_s"] = float(pet_arr.min())
    return out
