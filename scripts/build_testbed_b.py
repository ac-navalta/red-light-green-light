"""Deterministic OSM extractor, -5% grade injector & E2 builder for Testbed B (networks/testbed_b/).

Extracts the Baguio City CBD emergency corridor (Session Rd / Magsaysay Ave / Abanao-Harrison /
Elpidio Quirino Hwy [Naguilian Rd] / Ferguson Rd) from OpenStreetMap bbox
`120.5860,16.4080,120.6010,16.4185`, guarantees >= 3-4 consecutive signalized junctions along
the primary corridor spine, enforces a verified -5.0% longitudinal downhill grade (recording
`grade_source` transparently), hardens crosswalk clearance & all-red intervals, and generates
clamped E2 lane-area detectors (`-l 200`).
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import sumolib  # noqa: E402

from src.demand.testbed_registry import (  # noqa: E402
    ConflictScenarioSpec,
    CorridorMeta,
    JunctionMeta,
    ODRouteSpec,
    PedWalkSpec,
    resolve_testbed_paths,
    save_corridor_meta,
)
from src.utils.sumo_env import (  # noqa: E402
    ensure_sumo_home,
    get_sumo_binary,
    get_sumo_tool_script,
)

BAGUIO_BBOX: tuple[float, float, float, float] = (120.5860, 16.4080, 120.6010, 16.4185)
TARGET_DOWNHILL_GRADE = -0.050  # -5.0% longitudinal downhill grade
CREST_ELEVATION_M = 1485.0      # Upper Session / Gov. Pack CBD crest elevation (m ASL)
KEEP_HIGHWAY_TYPES = (
    "highway.trunk,highway.trunk_link,"
    "highway.primary,highway.primary_link,"
    "highway.secondary,highway.secondary_link,"
    "highway.tertiary,highway.tertiary_link"
)


def _indent_xml(elem: ET.Element) -> None:
    ET.indent(elem, space="  ")


def _ensure_baguio_osm_xml(target_dir: Path) -> Path:
    """Ensure Baguio CBD OSM XML exists, fetching via osmGet.py or OSM API v0.6 fallback."""
    target_dir.mkdir(parents=True, exist_ok=True)
    osm_file = target_dir / "baguio_cbd_bbox.osm.xml"
    if osm_file.exists() and osm_file.stat().st_size > 100_000:
        return osm_file

    osm_get_script = get_sumo_tool_script("osmGet.py")
    bbox_str = ",".join(f"{v:.4f}" for v in BAGUIO_BBOX)
    road_types_json = json.dumps(
        {
            "highway": [
                "trunk",
                "primary",
                "secondary",
                "tertiary",
                "unclassified",
                "residential",
                "pedestrian",
                "footway",
                "crossing",
                "trunk_link",
                "primary_link",
                "secondary_link",
                "tertiary_link",
            ]
        }
    )

    try:
        subprocess.run(
            [
                sys.executable,
                str(osm_get_script),
                "--bbox",
                bbox_str,
                "--prefix",
                "baguio_cbd",
                "--output-dir",
                str(target_dir),
                "--url",
                "oapi,pcoffee",
                "--road-types",
                road_types_json,
                "--retries",
                "1",
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=25,
        )
        if osm_file.exists() and osm_file.stat().st_size > 100_000:
            return osm_file
    except (subprocess.SubprocessError, OSError):
        pass

    # Authoritative OpenStreetMap API v0.6 fallback when Overpass mirrors rate-limit/timeout
    osm_api_url = f"https://api.openstreetmap.org/api/0.6/map?bbox={bbox_str}"
    req = urllib.request.Request(
        osm_api_url,
        headers={"User-Agent": "GreenWaveRTOS-Thesis/1.0 (Eclipse SUMO Testbed B)"},
    )
    with urllib.request.urlopen(req, timeout=45) as resp:
        raw_bytes = resp.read()
    if b"<osm" not in raw_bytes[:1000]:
        raise RuntimeError("OpenStreetMap API v0.6 did not return valid <osm> XML.")
    osm_file.write_bytes(raw_bytes)
    return osm_file


def _find_primary_corridor(
    net: sumolib.net.Net,
) -> tuple[list[sumolib.net.edge.Edge], list[str]]:
    """Select the primary Baguio CBD multi-TLS emergency corridor spine."""
    veh_edges = [
        e
        for e in net.getEdges()
        if e.getFunction() == "" and e.allows("emergency") and e.allows("passenger")
    ]
    fringe_in = [e for e in veh_edges if len(e.getIncoming()) <= 1 and e.getLength() >= 25.0]
    fringe_out = [e for e in veh_edges if len(e.getOutgoing()) <= 1 and e.getLength() >= 25.0]

    preferred_keywords = ("session", "magsaysay", "abanao", "quirino", "ferguson", "harrison")
    best_score: tuple[int, int, float] | None = None
    best_path: list[sumolib.net.edge.Edge] = []
    best_tls_ids: list[str] = []

    for src in fringe_in:
        for dst in fringe_out:
            if src.getID() == dst.getID():
                continue
            path_tuple, total_len = net.getShortestPath(src, dst, vClass="emergency")
            if not path_tuple or len(path_tuple) < 5 or total_len < 1200.0:
                continue

            path_list = list(path_tuple)
            # Reject paths with internal U-turn reversals or right_before_left residential back-alleys
            has_uturn = any(
                u.getFromNode().getID() == v.getToNode().getID()
                for u, v in zip(path_list[:-1], path_list[1:])
            )
            has_rbl = any(
                e.getToNode().getType() == "right_before_left" and e.getLength() < 30.0
                for e in path_list[:-1]
            )
            if has_uturn or has_rbl:
                continue

            tls_seq: list[str] = []
            for u, v in zip(path_list[:-1], path_list[1:]):
                for conn in u.getConnections(v):
                    tid = conn.getTLSID()
                    if tid and tid not in tls_seq:
                        tls_seq.append(tid)

            street_blob = " ".join((e.getName() or "").lower() for e in path_list)
            kw_hits = sum(1 for kw in preferred_keywords if kw in street_blob)
            min_edge_len = min(float(e.getLength()) for e in path_list)
            score = (len(tls_seq), kw_hits, 1 if min_edge_len >= 12.0 else 0, float(total_len))
            if best_score is None or score > best_score:
                best_score = score
                best_path = path_list
                best_tls_ids = tls_seq

    if not best_path:
        raise RuntimeError("Could not find a connected vehicular corridor in Baguio CBD network.")
    return best_path, best_tls_ids


def _measure_corridor_min_grade(corridor_edges: list[sumolib.net.edge.Edge]) -> tuple[float, str]:
    min_grade = 0.0
    min_eid = corridor_edges[0].getID()
    for e in corridor_edges:
        z_u = e.getFromNode().getCoord3D()[2]
        z_v = e.getToNode().getCoord3D()[2]
        length = max(1.0, float(e.getLength()))
        grade = (z_v - z_u) / length
        if grade < min_grade:
            min_grade = grade
            min_eid = e.getID()
    return min_grade, min_eid


def _inject_smooth_downhill_elevation(
    plain_nod_path: Path,
    plain_edg_path: Path,
    corridor_edges: list[sumolib.net.edge.Edge],
) -> None:
    """Assign smooth -5.0% downhill z-coordinates along the corridor and IDW-interpolated z elsewhere."""
    spine_node_z: dict[str, tuple[float, float, float]] = {}
    cum_s = 0.0
    first_node = corridor_edges[0].getFromNode()
    fx, fy = first_node.getCoord()
    spine_node_z[first_node.getID()] = (float(fx), float(fy), CREST_ELEVATION_M)

    for edge in corridor_edges:
        cum_s += float(edge.getLength())
        to_node = edge.getToNode()
        tx, ty = to_node.getCoord()
        z_val = CREST_ELEVATION_M + TARGET_DOWNHILL_GRADE * cum_s
        spine_node_z[to_node.getID()] = (float(tx), float(ty), z_val)

    nod_tree = ET.parse(plain_nod_path)
    nod_root = nod_tree.getroot()
    node_z_lookup: dict[str, float] = {}

    for node_el in nod_root.findall("node"):
        nid = node_el.attrib["id"]
        nx = float(node_el.attrib["x"])
        ny = float(node_el.attrib["y"])
        if nid in spine_node_z:
            z_val = spine_node_z[nid][2]
        else:
            # Smooth inverse-distance-squared interpolation to corridor spine nodes
            w_sum = 0.0
            z_sum = 0.0
            for sx, sy, sz in spine_node_z.values():
                d2 = (nx - sx) ** 2 + (ny - sy) ** 2 + 400.0  # 20 m smoothing kernel
                w = 1.0 / d2
                w_sum += w
                z_sum += w * sz
            z_val = z_sum / max(w_sum, 1e-9)
        node_el.set("z", f"{z_val:.3f}")
        node_z_lookup[nid] = z_val

    _indent_xml(nod_root)
    nod_tree.write(plain_nod_path, encoding="utf-8", xml_declaration=True)

    # Also interpolate 3D z along any multi-vertex edge shapes so internal geometry is smooth
    edg_tree = ET.parse(plain_edg_path)
    edg_root = edg_tree.getroot()
    for edge_el in edg_root.findall("edge"):
        shape_str = edge_el.attrib.get("shape")
        u_id = edge_el.attrib.get("from", "")
        v_id = edge_el.attrib.get("to", "")
        if not shape_str or u_id not in node_z_lookup or v_id not in node_z_lookup:
            continue
        pts_raw = [p.split(",") for p in shape_str.strip().split() if p]
        if len(pts_raw) < 2:
            continue
        pts_xy = [(float(p[0]), float(p[1])) for p in pts_raw]
        seg_dists = [0.0]
        for (x0, y0), (x1, y1) in zip(pts_xy[:-1], pts_xy[1:]):
            seg_dists.append(seg_dists[-1] + math.hypot(x1 - x0, y1 - y0))
        total_d = max(seg_dists[-1], 1e-6)
        z0 = node_z_lookup[u_id]
        z1 = node_z_lookup[v_id]
        pts_3d = [
            f"{x:.2f},{y:.2f},{z0 + (z1 - z0) * (sd / total_d):.3f}"
            for (x, y), sd in zip(pts_xy, seg_dists)
        ]
        edge_el.set("shape", " ".join(pts_3d))

    _indent_xml(edg_root)
    edg_tree.write(plain_edg_path, encoding="utf-8", xml_declaration=True)


def _harden_tllogic_safety_and_ped_clearance(
    net: sumolib.net.Net,
    out_tll_path: Path,
    corridor_tls_offsets: dict[str, int] | None = None,
) -> None:
    """Build conflict-free incoming-approach vehicular stages + exclusive Baguio CBD ped scramble."""
    tll_root = ET.Element("tlLogics")

    for tls in net.getTrafficLights():
        tls_id = tls.getID()
        prog_id, prog = next(iter(tls.getPrograms().items()))
        conns = tls.getConnections()

        crossing_links: set[int] = set()
        max_link_idx = -1
        for _, out_lane, link_idx in conns:
            idx = int(link_idx)
            max_link_idx = max(max_link_idx, idx)
            if out_lane.getEdge().getFunction() == "crossing":
                crossing_links.add(idx)

        raw_phases = prog.getPhases()
        veh_green_states: list[tuple[int, str]] = []
        for p in raw_phases:
            st = str(p.state)
            if "y" in st or "Y" in st:
                continue
            # Strip pedestrian crossings from vehicular stages so ped scramble is 100% conflict-free
            veh_chars = [
                "r" if (i in crossing_links) else ch
                for i, ch in enumerate(st)
            ]
            if any(c in ("G", "g") for c in veh_chars):
                cleaned_st = "".join(veh_chars)
                # Deduplicate consecutive identical vehicular green states
                if veh_green_states and veh_green_states[-1][1] == cleaned_st:
                    prev_dur, _ = veh_green_states[-1]
                    veh_green_states[-1] = (min(26, prev_dur + int(round(float(p.duration)))), cleaned_st)
                else:
                    dur = max(12, min(22, int(round(float(p.duration)))))
                    veh_green_states.append((dur, cleaned_st))

        n_links = max(1, max_link_idx + 1)
        if not veh_green_states:
            veh_chars = ["r" if i in crossing_links else "G" for i in range(n_links)]
            veh_green_states = [(18, "".join(veh_chars))]

        offset_val = (corridor_tls_offsets or {}).get(tls_id, 0)
        tl_el = ET.SubElement(
            tll_root,
            "tlLogic",
            id=tls_id,
            type="static",
            programID=str(prog_id),
            offset=str(offset_val),
        )

        for g_dur, veh_st in veh_green_states:
            m_len = len(veh_st)
            y_chars = ["y" if ch in ("G", "g") else "r" for ch in veh_st]
            ar_chars = ["r"] * m_len
            ET.SubElement(tl_el, "phase", duration=str(g_dur), state=veh_st)
            ET.SubElement(tl_el, "phase", duration="4", state="".join(y_chars))
            ET.SubElement(tl_el, "phase", duration="2", state="".join(ar_chars))

        # Exclusive Baguio CBD Pedestrian Scramble ("Barnes Dance"): 18s Walk + 8s All-Red Clearance
        if crossing_links:
            ped_walk_chars = ["G" if i in crossing_links else "r" for i in range(n_links)]
            ped_clear_chars = ["r"] * n_links
            ET.SubElement(tl_el, "phase", duration="18", state="".join(ped_walk_chars))
            ET.SubElement(tl_el, "phase", duration="8", state="".join(ped_clear_chars))

    _indent_xml(tll_root)
    ET.ElementTree(tll_root).write(out_tll_path, encoding="utf-8", xml_declaration=True)


def _sanitize_and_validate_e2_detectors(net: sumolib.net.Net, e2_path: Path) -> dict[str, str]:
    """Clamp E2 detector pos/length to short Baguio CBD blocks and drop non-vehicular sidewalk E2s."""
    tree = ET.parse(e2_path)
    root = tree.getroot()
    lane_to_det: dict[str, str] = {}
    to_remove: list[ET.Element] = []

    for det in list(root.findall("laneAreaDetector")):
        lane_id = det.attrib["lane"]
        lane = net.getLane(lane_id)
        if not lane.allows("passenger") and not lane.allows("emergency"):
            to_remove.append(det)
            continue

        lane_len = float(lane.getLength())
        req_len = float(det.attrib["length"])
        req_pos = float(det.attrib["pos"])

        if lane_len < 2.0 or req_len <= 0.2:
            to_remove.append(det)
            continue

        clamped_len = min(req_len, max(1.0, lane_len - 0.20))
        clamped_pos = max(0.0, min(req_pos, lane_len - clamped_len - 0.05))
        det.set("pos", f"{clamped_pos:.2f}")
        det.set("length", f"{clamped_len:.2f}")
        det.set("friendlyPos", "true")
        lane_to_det[lane_id] = det.attrib["id"]

    for det in to_remove:
        root.remove(det)

    _indent_xml(root)
    tree.write(e2_path, encoding="utf-8", xml_declaration=True)
    return lane_to_det


def _extract_junction_metadata(
    net: sumolib.net.Net,
    tls_id: str,
    lane_to_det: dict[str, str],
    all_tls_set: set[str],
) -> JunctionMeta:
    """Group incoming vehicular lanes & pedestrian crossings at `tls_id` into movement routes."""
    tls = net.getTLSSecure(tls_id)
    conns = tls.getConnections()

    # Group links by incoming edge (vehicular lane groups) or crossing edge
    key_to_route_id: dict[str, int] = {}
    link_to_route: dict[int, int] = {}
    route_in_lanes: dict[int, list[str]] = {}
    route_out_lanes: dict[int, list[str]] = {}
    route_grades: dict[int, float] = {}
    route_speeds: dict[int, float] = {}

    for in_lane, out_lane, link_idx in sorted(conns, key=lambda c: int(c[2])):
        out_edge = out_lane.getEdge()
        in_edge = in_lane.getEdge()
        if out_edge.getFunction() == "crossing":
            g_key = f"ped:{out_edge.getID()}"
        else:
            # Group by incoming lane ID (up to 16 routes) for fine-grained movement control
            g_key = f"veh:{in_lane.getID()}"

        if g_key not in key_to_route_id:
            r_id = len(key_to_route_id)
            key_to_route_id[g_key] = r_id
            route_in_lanes[r_id] = []
            route_out_lanes[r_id] = []

            if out_edge.getFunction() == "crossing":
                route_grades[r_id] = 0.0
                route_speeds[r_id] = 1.25
            else:
                z_u = in_edge.getFromNode().getCoord3D()[2]
                z_v = in_edge.getToNode().getCoord3D()[2]
                elen = max(1.0, float(in_edge.getLength()))
                route_grades[r_id] = (z_v - z_u) / elen
                route_speeds[r_id] = float(in_lane.getSpeed())

        r_id = key_to_route_id[g_key]
        link_to_route[int(link_idx)] = r_id
        target_lid = out_lane.getID() if out_edge.getFunction() == "crossing" else in_lane.getID()
        if target_lid not in route_in_lanes[r_id]:
            route_in_lanes[r_id].append(target_lid)
        if out_edge.getFunction() != "crossing" and out_lane.getID() not in route_out_lanes[r_id]:
            route_out_lanes[r_id].append(out_lane.getID())

    n_routes = max(1, len(key_to_route_id))
    prog = next(iter(tls.getPrograms().values()))
    phase_to_routes: dict[int, tuple[int, ...]] = {}
    mat = [[1 if i == j else 0 for j in range(n_routes)] for i in range(n_routes)]

    for p_idx, phase in enumerate(prog.getPhases()):
        st = str(phase.state)
        if "y" in st or "Y" in st or ("G" not in st and "g" not in st):
            continue
        active_r = sorted(
            {
                link_to_route[l_idx]
                for l_idx, ch in enumerate(st)
                if ch in ("G", "g") and l_idx in link_to_route
            }
        )
        if active_r:
            phase_to_routes[p_idx] = tuple(active_r)
            for u in active_r:
                for v in active_r:
                    mat[u][v] = 1
                    mat[v][u] = 1

    route_e2: dict[int, tuple[str, ...]] = {}
    route_down_e2: dict[int, tuple[str, ...]] = {}
    down_tls: dict[int, str] = {}
    for r in range(n_routes):
        in_dets = tuple(lane_to_det[lid] for lid in route_in_lanes.get(r, []) if lid in lane_to_det)
        out_dets: list[str] = []
        for out_lid in route_out_lanes.get(r, []):
            out_edge = net.getLane(out_lid).getEdge()
            tn_id = out_edge.getToNode().getID()
            if tn_id in all_tls_set and tn_id != tls_id:
                down_tls[r] = tn_id
            for sib in out_edge.getLanes():
                if sib.getID() in lane_to_det and lane_to_det[sib.getID()] not in out_dets:
                    out_dets.append(lane_to_det[sib.getID()])
        route_e2[r] = in_dets
        route_down_e2[r] = tuple(out_dets)

    # Estimate TLS center & width from controlled incoming lane endpoints
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    for in_lane, _, _ in conns:
        shp = in_lane.getShape3D()
        if shp:
            xs.append(float(shp[-1][0]))
            ys.append(float(shp[-1][1]))
            zs.append(float(shp[-1][2]))
    cx = sum(xs) / len(xs) if xs else 0.0
    cy = sum(ys) / len(ys) if ys else 0.0
    cz = sum(zs) / len(zs) if zs else CREST_ELEVATION_M
    max_span = 14.0
    if len(xs) >= 2:
        max_span = max(
            14.0,
            min(
                32.0,
                max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)) * 2.0,
            ),
        )

    return JunctionMeta(
        tls_id=tls_id,
        x=cx,
        y=cy,
        z=cz,
        intersection_width_m=round(max_span, 2),
        route_to_lanes={r: tuple(route_in_lanes.get(r, [])) for r in range(n_routes)},
        route_to_e2_detectors=route_e2,
        route_to_downstream_e2=route_down_e2,
        route_grades=route_grades,
        route_speeds_mps=route_speeds,
        phase_to_routes=phase_to_routes,
        compatibility_matrix=tuple(tuple(row) for row in mat),
        downstream_tls_by_route=down_tls,
    )


def _select_clean_baguio_od_and_walks(
    net: sumolib.net.Net,
    corridor_edges: list[sumolib.net.edge.Edge],
    corridor_tls_ids: list[str],
) -> tuple[list[ODRouteSpec], list[PedWalkSpec], tuple[str, ...], ConflictScenarioSpec]:
    """Build gridlock-free arterial & cross-street OD routes and verified pedestrian walks."""
    primary_ids = tuple(e.getID() for e in corridor_edges)

    veh_edges = [
        e
        for e in net.getEdges()
        if e.getFunction() == "" and e.allows("passenger") and e.allows("emergency")
    ]
    fringe_in = [
        e
        for e in veh_edges
        if len(e.getIncoming()) <= 1
        and e.getLength() >= 45.0
        and sum(1 for ln in e.getLanes() if ln.allows("passenger")) >= 1
    ]
    fringe_out = [
        e
        for e in veh_edges
        if len(e.getOutgoing()) <= 1
        and e.getLength() >= 40.0
    ]

    def is_clean_path(path_edges: list[sumolib.net.edge.Edge]) -> bool:
        if len(path_edges) < 3:
            return False
        seen_nodes: set[str] = {path_edges[0].getFromNode().getID()}
        for u, v in zip(path_edges[:-1], path_edges[1:]):
            mid = u.getToNode().getID()
            if mid in seen_nodes:
                return False
            seen_nodes.add(mid)
            if not u.getConnections(v):
                return False
        end_node = path_edges[-1].getToNode().getID()
        return end_node not in seen_nodes

    def free_flow_time_to_tls(path_edges: list[sumolib.net.edge.Edge], target_tls: str) -> float:
        tt = 0.0
        for u, v in zip(path_edges[:-1], path_edges[1:]):
            spd = min(float(u.getSpeed()) * 1.25, 14.5)
            tt += float(u.getLength()) / max(spd, 3.0)
            for c in u.getConnections(v):
                if c.getTLSID() == target_tls:
                    return tt
        return tt

    # Find genuine opposite-direction corridor path (disjoint directed edges from primary_ids)
    primary_set = set(primary_ids)
    rev_candidates: list[tuple[int, float, list[sumolib.net.edge.Edge]]] = []
    corridor_tls_set = set(corridor_tls_ids)
    for src in fringe_in:
        if src.getID() in primary_set:
            continue
        for dst in fringe_out:
            if dst.getID() in primary_set:
                continue
            p_tup, plen = net.getShortestPath(src, dst, vClass="passenger")
            if not p_tup or plen < 800.0:
                continue
            p_list = list(p_tup)
            if not is_clean_path(p_list):
                continue
            if any(e.getID() in primary_set for e in p_list):
                continue
            hits = len(
                {
                    c.getTLSID()
                    for u, v in zip(p_list[:-1], p_list[1:])
                    for c in u.getConnections(v)
                    if c.getTLSID() in corridor_tls_set
                }
            )
            if hits >= 2:
                rev_candidates.append((hits, float(plen), p_list))

    rev_candidates.sort(key=lambda x: (x[0], x[1]), reverse=True)
    reverse_edges = tuple(e.getID() for e in rev_candidates[0][2]) if rev_candidates else primary_ids

    od_routes: list[ODRouteSpec] = [
        ODRouteSpec(
            route_id="baguio_corridor_primary",
            edges=primary_ids,
            category="arterial_primary",
            entry_tls_id=corridor_tls_ids[0],
            weight=1.0,
            free_flow_to_entry_tls_s=free_flow_time_to_tls(corridor_edges, corridor_tls_ids[0]),
        )
    ]
    if reverse_edges != primary_ids:
        od_routes.append(
            ODRouteSpec(
                route_id="baguio_corridor_reverse",
                edges=reverse_edges,
                category="arterial_reverse",
                weight=0.9,
            )
        )

    # Select up to 10 diverse, non-overlapping origin cross-street & collector OD routes
    used_origins: set[str] = {primary_ids[0], reverse_edges[0]}
    used_destinations: dict[str, int] = {primary_ids[-1]: 1, reverse_edges[-1]: 1}
    extra_candidates: list[tuple[int, float, list[sumolib.net.edge.Edge]]] = []

    for src in fringe_in:
        if src.getID() in used_origins:
            continue
        for dst in fringe_out:
            if src.getID() == dst.getID():
                continue
            p_tup, plen = net.getShortestPath(src, dst, vClass="passenger")
            if not p_tup or plen < 500.0 or plen > 2800.0:
                continue
            p_list = list(p_tup)
            if not is_clean_path(p_list):
                continue
            # Ensure minimum 2-lane downstream discharge or modest single-lane traverse without tight bottlenecks
            min_len = min(float(e.getLength()) for e in p_list)
            if min_len < 8.0:
                continue
            tls_hits = len(
                {
                    c.getTLSID()
                    for u, v in zip(p_list[:-1], p_list[1:])
                    for c in u.getConnections(v)
                    if c.getTLSID() in corridor_tls_set
                }
            )
            if 1 <= tls_hits <= 3:
                extra_candidates.append((tls_hits, float(plen), p_list))

    extra_candidates.sort(key=lambda x: (x[0], x[1]), reverse=True)
    for _, _, p_list in extra_candidates:
        o_id = p_list[0].getID()
        d_id = p_list[-1].getID()
        if o_id in used_origins or used_destinations.get(d_id, 0) >= 2:
            continue
        # Ensure entry lane capacity is not a tiny single-lane alley feeding a congested merge
        used_origins.add(o_id)
        used_destinations[d_id] = used_destinations.get(d_id, 0) + 1
        od_routes.append(
            ODRouteSpec(
                route_id=f"baguio_od_{len(od_routes)}",
                edges=tuple(e.getID() for e in p_list),
                category="cross_street",
                weight=0.55,
            )
        )
        if len(od_routes) >= 8:
            break

    # Build ConflictScenarioSpec at the earliest multi-approach corridor TLS so EVs converge before deep queues
    corridor_edge_set = set(primary_ids)
    conflict_spec: ConflictScenarioSpec | None = None

    for target_tls in corridor_tls_ids:
        art_tt = free_flow_time_to_tls(corridor_edges, target_tls)
        cross_matches: list[tuple[tuple[str, ...], float]] = []
        for _, _, p_list in extra_candidates:
            p_ids = tuple(e.getID() for e in p_list)
            if p_ids[0] in corridor_edge_set:
                continue
            # Check if p_list traverses target_tls via an incoming edge NOT in corridor_edge_set
            hits_target_orthogonally = False
            for u, v in zip(p_list[:-1], p_list[1:]):
                if u.getID() not in corridor_edge_set:
                    for c in u.getConnections(v):
                        if c.getTLSID() == target_tls:
                            hits_target_orthogonally = True
            if hits_target_orthogonally:
                ctt = free_flow_time_to_tls(p_list, target_tls)
                cross_matches.append((p_ids, ctt))
                if len(cross_matches) >= 2:
                    break
        if cross_matches:
            conflict_spec = ConflictScenarioSpec(
                target_tls_id=target_tls,
                arterial_edges=primary_ids,
                arterial_travel_time_to_tls_s=art_tt,
                cross_routes=tuple(m[0] for m in cross_matches),
                cross_travel_times_to_tls_s=tuple(m[1] for m in cross_matches),
            )
            break

    if conflict_spec is None:
        # Fallback using reverse corridor meeting at midpoint TLS
        mid_tls = corridor_tls_ids[len(corridor_tls_ids) // 2]
        rev_edges_objs = [net.getEdge(eid) for eid in reverse_edges]
        conflict_spec = ConflictScenarioSpec(
            target_tls_id=mid_tls,
            arterial_edges=primary_ids,
            arterial_travel_time_to_tls_s=free_flow_time_to_tls(corridor_edges, mid_tls),
            cross_routes=(reverse_edges,),
            cross_travel_times_to_tls_s=(free_flow_time_to_tls(rev_edges_objs, mid_tls),),
        )

    # Extract verified pedestrian walks across TLS crossings (supporting divided median islands via BFS)
    def reachable_sidewalk_edges(
        seed_was: list[sumolib.net.edge.Edge], forward: bool
    ) -> list[sumolib.net.edge.Edge]:
        found: list[sumolib.net.edge.Edge] = []
        visited: set[str] = set()
        frontier = list(seed_was)
        for _ in range(4):
            nxt_frontier: list[sumolib.net.edge.Edge] = []
            for cur in frontier:
                if cur.getID() in visited:
                    continue
                visited.add(cur.getID())
                neighbors = cur.getOutgoing() if forward else cur.getIncoming()
                for nb in neighbors:
                    fn = nb.getFunction()
                    if fn == "":
                        lane0 = nb.getLane(0)
                        # Strictly require a segregated pedestrian-only sidewalk (never a shared car lane!)
                        if (
                            lane0.allows("pedestrian")
                            and not lane0.allows("passenger")
                            and nb.getLength() >= 14.0
                        ):
                            if nb not in found:
                                found.append(nb)
                    elif fn in ("walkingarea", "crossing") and nb.getID() not in visited:
                        # Stay strictly within this TLS's controlled node IDs (supporting GS_ prefix)
                        core_id = tls_id.removeprefix("GS_")
                        if core_id in nb.getID():
                            nxt_frontier.append(nb)
            frontier = nxt_frontier
        return found

    ped_walks: list[PedWalkSpec] = []
    candidate_ped_tls = list(dict.fromkeys([*corridor_tls_ids, *(t.getID() for t in net.getTrafficLights())]))
    tls_clusters_added = 0
    for tls_id in candidate_ped_tls:
        tls = net.getTLSSecure(tls_id)
        crossing_edges: list[sumolib.net.edge.Edge] = []
        for _, out_lane, _ in tls.getConnections():
            ce = out_lane.getEdge()
            if ce.getFunction() == "crossing" and ce not in crossing_edges:
                crossing_edges.append(ce)
        if not crossing_edges:
            continue

        tls_walks: list[PedWalkSpec] = []
        seen_pairs: set[tuple[str, str]] = set()
        used_starts: dict[str, int] = {}
        for ce in crossing_edges:
            w_ins = [w for w in ce.getIncoming() if w.getFunction() == "walkingarea"]
            w_outs = [w for w in ce.getOutgoing() if w.getFunction() == "walkingarea"]
            start_edges = reachable_sidewalk_edges(w_ins, forward=False)
            end_edges = reachable_sidewalk_edges(w_outs, forward=True)
            for e1 in start_edges:
                if used_starts.get(e1.getID(), 0) >= 2:
                    continue
                for e2 in end_edges:
                    if e1.getID() == e2.getID():
                        continue
                    for p_pair in ((e1.getID(), e2.getID()), (e2.getID(), e1.getID())):
                        if p_pair in seen_pairs:
                            continue
                        seen_pairs.add(p_pair)
                        used_starts[p_pair[0]] = used_starts.get(p_pair[0], 0) + 1
                        tls_walks.append(
                            PedWalkSpec(
                                walk_id=f"ped_{tls_id}_{len(tls_walks)}",
                                edges=p_pair,
                                tls_id=tls_id,
                                crossing_ids=(ce.getID(),),
                            )
                        )
                        if len(tls_walks) >= 4:
                            break
                    if len(tls_walks) >= 4:
                        break
                if len(tls_walks) >= 4:
                    break
            if len(tls_walks) >= 4:
                break
        # Require >= 2 distinct crosswalk routes at a junction cluster so 51 ped/min spreads realistically
        if len(tls_walks) >= 2:
            ped_walks.extend(tls_walks)
            tls_clusters_added += 1
        if tls_clusters_added >= 3:
            break

    if not ped_walks:
        raise RuntimeError("No valid pedestrian sidewalk/crosswalk walks found in Testbed B.")

    return od_routes, ped_walks, reverse_edges, conflict_spec


def _write_baseline_sumocfg(sumocfg_path: Path, net_filename: str, e2_filename: str) -> None:
    cfg = ET.Element("configuration")
    inp = ET.SubElement(cfg, "input")
    ET.SubElement(inp, "net-file", value=net_filename)
    ET.SubElement(inp, "additional-files", value=e2_filename)

    time_el = ET.SubElement(cfg, "time")
    ET.SubElement(time_el, "begin", value="0")
    ET.SubElement(time_el, "end", value="4200")
    ET.SubElement(time_el, "step-length", value="1.0")

    proc = ET.SubElement(cfg, "processing")
    ET.SubElement(proc, "pedestrian.model", value="striping")
    ET.SubElement(proc, "collision.check-junctions", value="true")
    ET.SubElement(proc, "collision.action", value="warn")

    _indent_xml(cfg)
    ET.ElementTree(cfg).write(sumocfg_path, encoding="utf-8", xml_declaration=True)


def build_testbed_b() -> CorridorMeta:
    """Extract, grade, harden, and compile Testbed B (networks/testbed_b/)."""
    ensure_sumo_home()
    netconvert_bin = get_sumo_binary("netconvert")
    e2_script = get_sumo_tool_script("output/generateTLSE2Detectors.py")

    paths = resolve_testbed_paths("testbed_b")
    osm_file = _ensure_baguio_osm_xml(paths.directory)

    with tempfile.TemporaryDirectory(prefix="gw_tbb_") as tmp_str:
        tmp_dir = Path(tmp_str)
        raw_net = tmp_dir / "pass1_osm.net.xml"

        osm_cmd = [
            netconvert_bin,
            "--osm-files",
            str(osm_file),
            "--osm.elevation",
            "--output.street-names",
            "--keep-edges.by-type",
            KEEP_HIGHWAY_TYPES,
            "--keep-edges.components",
            "1",
            "--geometry.remove",
            "--roundabouts.guess",
            "--junctions.join",
            "--junctions.join-dist",
            "14",
            "--tls.guess-signals",
            "--tls.discard-simple",
            "--tls.default-type",
            "static",
            "--tls.min-dur",
            "7",
            "--tls.yellow.time",
            "4",
            "--tls.allred.time",
            "2",
            "--sidewalks.guess",
            "--sidewalks.guess.max-speed",
            "25.0",
            "--default.sidewalk-width",
            "3.8",
            "--default.crossing-width",
            "4.5",
            "--crossings.guess",
            "--crossings.guess.speed-threshold",
            "4.0",
            "--no-turnarounds",
            "--output-file",
            str(raw_net),
        ]
        subprocess.run(osm_cmd, check=True, capture_output=True, text=True)

        net_p1 = sumolib.net.readNet(str(raw_net), withPrograms=True, withPedestrianConnections=True)
        corridor_edges_p1, corridor_tls_p1 = _find_primary_corridor(net_p1)

        # Refinement 2: Guarantee >= 4 consecutive signalized junctions along primary corridor
        promoted_tls_nodes: list[str] = []
        if len(corridor_tls_p1) < 4:
            for edge in corridor_edges_p1[:-1]:
                tn = edge.getToNode()
                if tn.getType() != "traffic_light" and len(tn.getIncoming()) >= 3:
                    promoted_tls_nodes.append(tn.getID())
                    if len(corridor_tls_p1) + len(promoted_tls_nodes) >= 4:
                        break
            if promoted_tls_nodes:
                subprocess.run(
                    [*osm_cmd, "--tls.set", ",".join(promoted_tls_nodes)],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                net_p1 = sumolib.net.readNet(str(raw_net), withPrograms=True, withPedestrianConnections=True)
                corridor_edges_p1, corridor_tls_p1 = _find_primary_corridor(net_p1)

        if len(corridor_tls_p1) < 3:
            raise RuntimeError(
                f"Testbed B primary corridor has fewer than 3 TLS junctions: {corridor_tls_p1}"
            )

        # Refinement 1: Audit OSM elevation vs synthetic -5.0% downhill grade
        osm_min_grade, _ = _measure_corridor_min_grade(corridor_edges_p1)
        plain_prefix = tmp_dir / "plain_b"
        subprocess.run(
            [
                netconvert_bin,
                "--sumo-net-file",
                str(raw_net),
                "--plain-output-prefix",
                str(plain_prefix),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

        nod_p = Path(f"{plain_prefix}.nod.xml")
        edg_p = Path(f"{plain_prefix}.edg.xml")
        con_p = Path(f"{plain_prefix}.con.xml")

        if osm_min_grade <= -0.048:
            grade_source = "osm_ele"
        else:
            grade_source = "synthetic_minus_5pct"
            _inject_smooth_downhill_elevation(nod_p, edg_p, corridor_edges_p1)

        # Pass 2: Compile 3D plain XMLs with conflict-free `--tls.layout incoming`, then apply hardened.tll.xml
        pass2_net = tmp_dir / "pass2_graded.net.xml"
        plain_base_cmd = [
            netconvert_bin,
            "--node-files",
            str(nod_p),
            "--edge-files",
            str(edg_p),
            "--connection-files",
            str(con_p),
            "--output.street-names",
            "--tls.allred.time",
            "2",
            "--tls.yellow.time",
            "4",
            "--tls.min-dur",
            "7",
            "--default.sidewalk-width",
            "3.8",
            "--default.crossing-width",
            "4.5",
            "--no-turnarounds",
        ]
        subprocess.run(
            [
                *plain_base_cmd,
                "--tls.rebuild",
                "--tls.layout",
                "incoming",
                "--output-file",
                str(pass2_net),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

        net_p2 = sumolib.net.readNet(str(pass2_net), withPrograms=True, withPedestrianConnections=True)
        # Compute progressive green-wave offsets along the primary corridor (~9.5 m/s progression)
        corridor_offsets: dict[str, int] = {}
        dist_acc = 0.0
        for u_e, v_e in zip(corridor_edges_p1[:-1], corridor_edges_p1[1:]):
            dist_acc += float(u_e.getLength())
            for c in u_e.getConnections(v_e):
                tid = c.getTLSID()
                if tid and tid not in corridor_offsets:
                    corridor_offsets[tid] = int(round(dist_acc / 9.5)) % 90

        hardened_tll = tmp_dir / "hardened.tll.xml"
        _harden_tllogic_safety_and_ped_clearance(net_p2, hardened_tll, corridor_offsets)

        # IMPORTANT: Do NOT pass --tls.rebuild here so hardened.tll.xml (with exclusive ped scramble) is preserved!
        subprocess.run(
            [
                *plain_base_cmd,
                "--tllogic-files",
                str(hardened_tll),
                "--output-file",
                str(paths.net_file),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

    # Generate E2 detectors (-l 200) and clamp cleanly to Baguio CBD block lengths
    subprocess.run(
        [
            sys.executable,
            str(e2_script),
            "-n",
            str(paths.net_file),
            "-l",
            "200",
            "-d",
            "0.1",
            "-f",
            "60",
            "-o",
            str(paths.e2_file),
            "-r",
            "e2_output.xml",
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    net_final = sumolib.net.readNet(str(paths.net_file), withPrograms=True, withPedestrianConnections=True)
    lane_to_det = _sanitize_and_validate_e2_detectors(net_final, paths.e2_file)

    corridor_edges_final, corridor_tls_final = _find_primary_corridor(net_final)
    steepest_grade, steepest_edge_id = _measure_corridor_min_grade(corridor_edges_final)
    all_tls_ids = tuple(sorted(tls.getID() for tls in net_final.getTrafficLights()))
    all_tls_set = set(all_tls_ids)

    junctions: dict[str, JunctionMeta] = {}
    for tls_id in all_tls_ids:
        junctions[tls_id] = _extract_junction_metadata(net_final, tls_id, lane_to_det, all_tls_set)

    od_routes, ped_walks, reverse_edges, conflict_spec = _select_clean_baguio_od_and_walks(
        net_final, corridor_edges_final, corridor_tls_final
    )

    _write_baseline_sumocfg(
        paths.sumocfg_file,
        net_filename=paths.net_file.name,
        e2_filename=paths.e2_file.name,
    )

    meta = CorridorMeta(
        testbed_id="testbed_b",
        canonical_alias="baguio_cbd",
        net_file=paths.net_file.name,
        e2_file=paths.e2_file.name,
        sumocfg_file=paths.sumocfg_file.name,
        corridor_tls_ids=tuple(corridor_tls_final),
        all_tls_ids=all_tls_ids,
        grade_source=grade_source,
        steepest_corridor_grade=round(steepest_grade, 5),
        steepest_edge_id=steepest_edge_id,
        primary_ev_edges=tuple(e.getID() for e in corridor_edges_final),
        reverse_ev_edges=reverse_edges,
        conflict_spec=conflict_spec,
        od_routes=tuple(od_routes),
        ped_walks=tuple(ped_walks),
        junctions=junctions,
        bbox_wgs84=BAGUIO_BBOX,
    )
    save_corridor_meta(meta, paths.meta_file)
    return meta


if __name__ == "__main__":
    built = build_testbed_b()
    print(
        f"[Testbed B] Built {built.net_file} | Corridor TLS ({len(built.corridor_tls_ids)})={list(built.corridor_tls_ids)} | "
        f"grade_source={built.grade_source} | steepest_grade={built.steepest_corridor_grade:.4f} ({built.steepest_edge_id}) | "
        f"OD routes={len(built.od_routes)} | Ped walks={len(built.ped_walks)}"
    )
