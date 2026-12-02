"""Deterministic network & E2 detector builder for Testbed A (networks/testbed_a/).

Builds a 4-intersection signalized arterial corridor (300.0 m center-to-center spacing;
4-way intersections with dedicated Left, Through, Right vehicular lanes + sidewalks and
Striping pedestrian crosswalks = 16 controlled movement routes per junction), explicit
--tls.allred.time 2, progressive green-wave offsets for B1_FT, and E2 lane-area detectors.
"""

from __future__ import annotations

import math
import subprocess
import sys
import tempfile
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
from src.kernel.scheduler import build_canonical_16route_compatibility  # noqa: E402
from src.utils.sumo_env import (  # noqa: E402
    ensure_sumo_home,
    get_sumo_binary,
    get_sumo_tool_script,
)

ARTERIAL_SPACING_M = 300.0
FRINGE_LENGTH_M = 550.0
DESIGN_SPEED_MPS = 40.0 / 3.6  # 11.1111 m/s (40 km/h)
SIDEWALK_SPEED_MPS = 1.39
TLS_IDS = ("J0", "J1", "J2", "J3")


def _indent_xml(elem: ET.Element) -> None:
    ET.indent(elem, space="  ")


def _write_plain_xml_inputs(build_dir: Path) -> tuple[Path, Path, Path]:
    """Write .nod.xml, .edg.xml, and .con.xml for the 4-junction canonical arterial."""
    nod_root = ET.Element("nodes")
    ET.SubElement(nod_root, "node", id="W_end", x=f"{-FRINGE_LENGTH_M:.1f}", y="0.0", type="priority")
    ET.SubElement(
        nod_root,
        "node",
        id="E_end",
        x=f"{3 * ARTERIAL_SPACING_M + FRINGE_LENGTH_M:.1f}",
        y="0.0",
        type="priority",
    )

    for idx, jid in enumerate(TLS_IDS):
        x_pos = idx * ARTERIAL_SPACING_M
        ET.SubElement(
            nod_root,
            "node",
            id=jid,
            x=f"{x_pos:.1f}",
            y="0.0",
            type="traffic_light",
            tl=jid,
        )
        ET.SubElement(
            nod_root, "node", id=f"N{idx}", x=f"{x_pos:.1f}", y=f"{FRINGE_LENGTH_M:.1f}", type="priority"
        )
        ET.SubElement(
            nod_root, "node", id=f"S{idx}", x=f"{x_pos:.1f}", y=f"{-FRINGE_LENGTH_M:.1f}", type="priority"
        )

    edg_root = ET.Element("edges")

    def add_corridor_edge(eid: str, u: str, v: str) -> None:
        edge = ET.SubElement(
            edg_root,
            "edge",
            id=eid,
            **{"from": u, "to": v, "numLanes": "4", "speed": f"{DESIGN_SPEED_MPS:.4f}"},
        )
        ET.SubElement(
            edge, "lane", index="0", allow="pedestrian", width="3.50", speed=f"{SIDEWALK_SPEED_MPS:.2f}"
        )
        ET.SubElement(
            edge, "lane", index="1", disallow="pedestrian", width="3.20", speed=f"{DESIGN_SPEED_MPS:.4f}"
        )
        ET.SubElement(
            edge, "lane", index="2", disallow="pedestrian", width="3.20", speed=f"{DESIGN_SPEED_MPS:.4f}"
        )
        ET.SubElement(
            edge, "lane", index="3", disallow="pedestrian", width="3.20", speed=f"{DESIGN_SPEED_MPS:.4f}"
        )

    spine_nodes = ["W_end", *TLS_IDS, "E_end"]
    for u, v in zip(spine_nodes[:-1], spine_nodes[1:]):
        add_corridor_edge(f"{u}_{v}", u, v)
        add_corridor_edge(f"{v}_{u}", v, u)

    for idx, jid in enumerate(TLS_IDS):
        add_corridor_edge(f"N{idx}_{jid}", f"N{idx}", jid)
        add_corridor_edge(f"{jid}_N{idx}", jid, f"N{idx}")
        add_corridor_edge(f"S{idx}_{jid}", f"S{idx}", jid)
        add_corridor_edge(f"{jid}_S{idx}", jid, f"S{idx}")

    con_root = ET.Element("connections")
    for idx, jid in enumerate(TLS_IDS):
        west_node = "W_end" if idx == 0 else TLS_IDS[idx - 1]
        east_node = "E_end" if idx == len(TLS_IDS) - 1 else TLS_IDS[idx + 1]
        north_node = f"N{idx}"
        south_node = f"S{idx}"

        in_n, out_n = f"{north_node}_{jid}", f"{jid}_{north_node}"
        in_e, out_e = f"{east_node}_{jid}", f"{jid}_{east_node}"
        in_s, out_s = f"{south_node}_{jid}", f"{jid}_{south_node}"
        in_w, out_w = f"{west_node}_{jid}", f"{jid}_{west_node}"

        # Clockwise approaches: N -> (Right: W, Through: S, Left: E), etc.
        turn_map = [
            (in_n, out_w, out_s, out_e),  # North approach
            (in_e, out_n, out_w, out_s),  # East approach
            (in_s, out_e, out_n, out_w),  # South approach
            (in_w, out_s, out_e, out_n),  # West approach
        ]
        for in_edge, right_out, through_out, left_out in turn_map:
            ET.SubElement(
                con_root, "connection", **{"from": in_edge, "to": right_out, "fromLane": "1", "toLane": "1"}
            )
            ET.SubElement(
                con_root, "connection", **{"from": in_edge, "to": through_out, "fromLane": "2", "toLane": "2"}
            )
            ET.SubElement(
                con_root, "connection", **{"from": in_edge, "to": left_out, "fromLane": "3", "toLane": "3"}
            )

        # 4 Striping pedestrian crosswalks per junction (North, East, South, West legs)
        for leg_edges in (f"{in_n} {out_n}", f"{in_e} {out_e}", f"{in_s} {out_s}", f"{in_w} {out_w}"):
            ET.SubElement(
                con_root,
                "crossing",
                node=jid,
                edges=leg_edges,
                priority="1",
                width="4.50",
            )

    nod_file = build_dir / "testbed_a.nod.xml"
    edg_file = build_dir / "testbed_a.edg.xml"
    con_file = build_dir / "testbed_a.con.xml"

    for root, path in ((nod_root, nod_file), (edg_root, edg_file), (con_root, con_file)):
        _indent_xml(root)
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)

    return nod_file, edg_file, con_file


def _classify_tls_links(
    net: sumolib.net.Net, tls_id: str, idx: int
) -> tuple[dict[int, int], dict[int, list[str]], dict[int, list[str]]]:
    """Map SUMO tls linkIndex -> canonical 0..15 movement ID for junction J{idx}.

    Canonical movement layout (matching src.kernel.scheduler.build_canonical_16route_compatibility):
      0=North, 1=East, 2=South, 3=West
      4*a + 0 : Dedicated Left
      4*a + 1 : Through
      4*a + 2 : Dedicated Right
      4*a + 3 : Parallel Pedestrian Crosswalk
        - N-S Through (approaches 0 & 2) runs parallel to East & West leg crossings:
          route 3 = West leg crossing, route 11 = East leg crossing.
        - E-W Through (approaches 1 & 3) runs parallel to North & South leg crossings:
          route 7 = North leg crossing, route 15 = South leg crossing.
    """
    west_node = "W_end" if idx == 0 else TLS_IDS[idx - 1]
    east_node = "E_end" if idx == len(TLS_IDS) - 1 else TLS_IDS[idx + 1]
    north_node = f"N{idx}"
    south_node = f"S{idx}"

    in_edges = {
        f"{north_node}_{tls_id}": 0,
        f"{east_node}_{tls_id}": 1,
        f"{south_node}_{tls_id}": 2,
        f"{west_node}_{tls_id}": 3,
    }
    leg_crossing_route = {
        frozenset({f"{west_node}_{tls_id}", f"{tls_id}_{west_node}"}): 3,    # parallel to N-S
        frozenset({f"{east_node}_{tls_id}", f"{tls_id}_{east_node}"}): 11,   # parallel to N-S
        frozenset({f"{north_node}_{tls_id}", f"{tls_id}_{north_node}"}): 7,  # parallel to E-W
        frozenset({f"{south_node}_{tls_id}", f"{tls_id}_{south_node}"}): 15, # parallel to E-W
    }

    tls = net.getTLSSecure(tls_id)
    link_to_route: dict[int, int] = {}
    route_to_in_lanes: dict[int, list[str]] = {r: [] for r in range(16)}
    route_to_out_lanes: dict[int, list[str]] = {r: [] for r in range(16)}

    for in_lane, out_lane, link_idx in tls.getConnections():
        in_edge = in_lane.getEdge()
        out_edge = out_lane.getEdge()
        if out_edge.getFunction() == "crossing":
            crossed = frozenset(e.getID() for e in out_edge.getCrossingEdges())
            route_id = leg_crossing_route[crossed]
            link_to_route[int(link_idx)] = route_id
            if out_lane.getID() not in route_to_in_lanes[route_id]:
                route_to_in_lanes[route_id].append(out_lane.getID())
        elif in_edge.getID() in in_edges:
            app = in_edges[in_edge.getID()]
            lane_idx = in_lane.getIndex()
            # lane 1 = Right (+2), lane 2 = Through (+1), lane 3 = Left (+0)
            offset = {3: 0, 2: 1, 1: 2}[lane_idx]
            route_id = 4 * app + offset
            link_to_route[int(link_idx)] = route_id
            if in_lane.getID() not in route_to_in_lanes[route_id]:
                route_to_in_lanes[route_id].append(in_lane.getID())
            if out_lane.getID() not in route_to_out_lanes[route_id]:
                route_to_out_lanes[route_id].append(out_lane.getID())

    if len(set(link_to_route.values())) != 16:
        raise RuntimeError(
            f"Expected 16 unique movement routes at {tls_id}, got {sorted(set(link_to_route.values()))}"
        )
    return link_to_route, route_to_in_lanes, route_to_out_lanes


def _build_tllogic_xml(net: sumolib.net.Net, out_tll_path: Path) -> None:
    """Create coordinated 90 s Fixed-Time <tlLogic> with explicit 3 s Yellow and 2 s All-Red."""
    tll_root = ET.Element("tlLogics")

    # 90s MUTCD/NCHRP-compliant cycle with explicit Walk + Flashing Don't Walk (FDW) clearance:
    # Roadway width = 6 * 3.2m = 19.2m -> 15s FDW + 3s Yellow + 2s All-Red = 20s ped clearance!
    # Stage A (E-W Through+Right+Walk): 13s Walk + 15s FDW + 3s Y + 2s AR = 33s
    # Stage B (E-W Protected Left+Right): 10s G + 3s Y + 2s AR = 15s
    # Stage C (N-S Through+Right+Walk): 10s Walk + 15s FDW + 3s Y + 2s AR = 30s
    # Stage D (N-S Protected Left+Right):  7s G + 3s Y + 2s AR = 12s
    # Total = 33 + 15 + 30 + 12 = 90s. Progressive green-wave offset = 27s per 300m @ 11.11 m/s.
    offsets = {"J0": 0, "J1": 27, "J2": 54, "J3": 81}

    stages = [
        # (walk_dur, fdw_dur, yellow_dur, allred_dur, veh_prot_G, veh_perm_g, ped_walk_G)
        (13, 15, 3, 2, {5, 13}, {6, 14}, {7, 15}),
        (10, 0, 3, 2, {4, 12}, {6, 14}, set()),
        (10, 15, 3, 2, {1, 9}, {2, 10}, {3, 11}),
        (7, 0, 3, 2, {0, 8}, {2, 10}, set()),
    ]

    for idx, tls_id in enumerate(TLS_IDS):
        link_to_route, _, _ = _classify_tls_links(net, tls_id, idx)
        num_links = max(link_to_route.keys()) + 1

        tl_elem = ET.SubElement(
            tll_root,
            "tlLogic",
            id=tls_id,
            type="static",
            programID="0",
            offset=str(offsets[tls_id]),
        )

        for w_dur, fdw_dur, y_dur, ar_dur, veh_G, veh_g, ped_G in stages:
            g1_chars = ["r"] * num_links
            g2_chars = ["r"] * num_links
            y_chars = ["r"] * num_links
            ar_chars = ["r"] * num_links

            for link_idx, route_id in link_to_route.items():
                if route_id in veh_G:
                    g1_chars[link_idx] = "G"
                    g2_chars[link_idx] = "G"
                    y_chars[link_idx] = "y"
                elif route_id in veh_g:
                    g1_chars[link_idx] = "g"
                    g2_chars[link_idx] = "g"
                    y_chars[link_idx] = "y"
                elif route_id in ped_G:
                    g1_chars[link_idx] = "G"
                    g2_chars[link_idx] = "r"  # FDW clearance: no new curb entries
                    y_chars[link_idx] = "r"

            ET.SubElement(tl_elem, "phase", duration=str(w_dur), state="".join(g1_chars))
            if fdw_dur > 0:
                ET.SubElement(tl_elem, "phase", duration=str(fdw_dur), state="".join(g2_chars))
            ET.SubElement(tl_elem, "phase", duration=str(y_dur), state="".join(y_chars))
            ET.SubElement(tl_elem, "phase", duration=str(ar_dur), state="".join(ar_chars))

    _indent_xml(tll_root)
    ET.ElementTree(tll_root).write(out_tll_path, encoding="utf-8", xml_declaration=True)


def _sanitize_and_validate_e2_detectors(net: sumolib.net.Net, e2_path: Path) -> dict[str, str]:
    """Normalize friendlyPos='true', clamp bounds, drop non-vehicular sidewalk E2s, return lane->det_id."""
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
        length = float(det.attrib["length"])
        pos = float(det.attrib["pos"])

        if length <= 0.2 or lane_len <= 0.5:
            to_remove.append(det)
            continue

        pos = max(0.0, min(pos, lane_len - 0.2))
        length = min(length, lane_len - pos - 0.05)
        det.set("pos", f"{pos:.2f}")
        det.set("length", f"{length:.2f}")
        det.set("friendlyPos", "true")
        lane_to_det[lane_id] = det.attrib["id"]

    for det in to_remove:
        root.remove(det)

    _indent_xml(root)
    tree.write(e2_path, encoding="utf-8", xml_declaration=True)
    return lane_to_det


def _write_baseline_sumocfg(sumocfg_path: Path, net_filename: str, e2_filename: str, rou_filename: str) -> None:
    cfg = ET.Element("configuration")
    inp = ET.SubElement(cfg, "input")
    ET.SubElement(inp, "net-file", value=net_filename)
    if rou_filename:
        ET.SubElement(inp, "route-files", value=rou_filename)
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


def build_testbed_a() -> CorridorMeta:
    """Compile Testbed A (networks/testbed_a/) and write E2 detectors + corridor_meta.json."""
    ensure_sumo_home()
    netconvert_bin = get_sumo_binary("netconvert")
    e2_script = get_sumo_tool_script("output/generateTLSE2Detectors.py")

    paths = resolve_testbed_paths("testbed_a")
    paths.directory.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="gw_tba_") as tmp_str:
        tmp_dir = Path(tmp_str)
        nod_file, edg_file, con_file = _write_plain_xml_inputs(tmp_dir)
        pass1_net = tmp_dir / "pass1.net.xml"

        base_cmd = [
            netconvert_bin,
            "--node-files",
            str(nod_file),
            "--edge-files",
            str(edg_file),
            "--connection-files",
            str(con_file),
            "--tls.allred.time",
            "2",
            "--tls.yellow.time",
            "3",
            "--no-turnarounds",
            "true",
            "--junctions.corner-detail",
            "5",
        ]
        subprocess.run([*base_cmd, "--output-file", str(pass1_net)], check=True, capture_output=True, text=True)

        net_pass1 = sumolib.net.readNet(str(pass1_net), withPrograms=True, withPedestrianConnections=True)
        tll_file = tmp_dir / "testbed_a.tll.xml"
        _build_tllogic_xml(net_pass1, tll_file)

        subprocess.run(
            [*base_cmd, "--tllogic-files", str(tll_file), "--output-file", str(paths.net_file)],
            check=True,
            capture_output=True,
            text=True,
        )

    # Generate E2 detectors via SUMO's generateTLSE2Detectors.py
    subprocess.run(
        [
            sys.executable,
            str(e2_script),
            "-n",
            str(paths.net_file),
            "-l",
            "250",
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

    net = sumolib.net.readNet(str(paths.net_file), withPrograms=True, withPedestrianConnections=True)
    lane_to_det = _sanitize_and_validate_e2_detectors(net, paths.e2_file)

    compat_matrix, phase_to_routes = build_canonical_16route_compatibility()
    junctions: dict[str, JunctionMeta] = {}

    for idx, tls_id in enumerate(TLS_IDS):
        node = net.getNode(tls_id)
        cx, cy = node.getCoord()
        cz = node.getCoord3D()[2] if hasattr(node, "getCoord3D") else 0.0
        _, route_in_lanes, route_out_lanes = _classify_tls_links(net, tls_id, idx)

        route_e2: dict[int, tuple[str, ...]] = {}
        route_down_e2: dict[int, tuple[str, ...]] = {}
        down_tls_by_route: dict[int, str] = {}

        for r in range(16):
            in_dets = tuple(lane_to_det[lid] for lid in route_in_lanes[r] if lid in lane_to_det)
            out_dets: list[str] = []
            for out_lid in route_out_lanes[r]:
                out_edge = net.getLane(out_lid).getEdge()
                to_node = out_edge.getToNode()
                if to_node.getID() in TLS_IDS:
                    down_tls_by_route[r] = to_node.getID()
                for sibling_lane in out_edge.getLanes():
                    sid = sibling_lane.getID()
                    if sid in lane_to_det and lane_to_det[sid] not in out_dets:
                        out_dets.append(lane_to_det[sid])
            route_e2[r] = in_dets
            route_down_e2[r] = tuple(out_dets)

        junctions[tls_id] = JunctionMeta(
            tls_id=tls_id,
            x=float(cx),
            y=float(cy),
            z=float(cz),
            intersection_width_m=24.2,  # 2 * (3 * 3.2m + 2.5m sidewalk)
            route_to_lanes={r: tuple(route_in_lanes[r]) for r in range(16)},
            route_to_e2_detectors=route_e2,
            route_to_downstream_e2=route_down_e2,
            route_grades={r: 0.0 for r in range(16)},
            route_speeds_mps={r: DESIGN_SPEED_MPS if (r % 4) != 3 else SIDEWALK_SPEED_MPS for r in range(16)},
            phase_to_routes=phase_to_routes,
            compatibility_matrix=compat_matrix,
            downstream_tls_by_route=down_tls_by_route,
        )

    # Verify 300 m spacing
    for u_id, v_id in zip(TLS_IDS[:-1], TLS_IDS[1:]):
        dist = math.hypot(junctions[v_id].x - junctions[u_id].x, junctions[v_id].y - junctions[u_id].y)
        if abs(dist - ARTERIAL_SPACING_M) > 1.0:
            raise RuntimeError(f"Spacing mismatch between {u_id} and {v_id}: {dist:.2f} m")

    primary_ev_edges = ("W_end_J0", "J0_J1", "J1_J2", "J2_J3", "J3_E_end")
    reverse_ev_edges = ("E_end_J3", "J3_J2", "J2_J1", "J1_J0", "J0_W_end")

    # Build comprehensive OD routes (arterial through, turns, and all 4 cross-streets)
    od_routes: list[ODRouteSpec] = [
        ODRouteSpec(
            route_id="art_we_through",
            edges=primary_ev_edges,
            category="arterial_primary",
            entry_tls_id="J0",
            entry_movement_id=13,  # West Through
            weight=1.0,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
        ODRouteSpec(
            route_id="art_ew_through",
            edges=reverse_ev_edges,
            category="arterial_reverse",
            entry_tls_id="J3",
            entry_movement_id=5,   # East Through
            weight=1.0,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
        ODRouteSpec(
            route_id="art_we_left_n1",
            edges=("W_end_J0", "J0_J1", "J1_N1"),
            category="arterial_primary",
            entry_tls_id="J0",
            entry_movement_id=12,
            weight=0.28,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
        ODRouteSpec(
            route_id="art_we_right_s0",
            edges=("W_end_J0", "J0_S0"),
            category="arterial_primary",
            entry_tls_id="J0",
            entry_movement_id=14,
            weight=0.25,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
        ODRouteSpec(
            route_id="art_ew_left_s2",
            edges=("E_end_J3", "J3_J2", "J2_S2"),
            category="arterial_reverse",
            entry_tls_id="J3",
            entry_movement_id=4,
            weight=0.28,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
        ODRouteSpec(
            route_id="art_ew_right_n3",
            edges=("E_end_J3", "J3_N3"),
            category="arterial_reverse",
            entry_tls_id="J3",
            entry_movement_id=6,
            weight=0.25,
            free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
        ),
    ]

    for idx, jid in enumerate(TLS_IDS):
        west_out = f"{jid}_W_end" if idx == 0 else f"{jid}_{TLS_IDS[idx - 1]}"
        east_out = f"{jid}_E_end" if idx == len(TLS_IDS) - 1 else f"{jid}_{TLS_IDS[idx + 1]}"
        od_routes.extend(
            [
                ODRouteSpec(
                    route_id=f"cross_ns_{idx}_through",
                    edges=(f"N{idx}_{jid}", f"{jid}_S{idx}"),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=1,
                    weight=0.65,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
                ODRouteSpec(
                    route_id=f"cross_ns_{idx}_left",
                    edges=(f"N{idx}_{jid}", east_out),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=0,
                    weight=0.20,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
                ODRouteSpec(
                    route_id=f"cross_ns_{idx}_right",
                    edges=(f"N{idx}_{jid}", west_out),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=2,
                    weight=0.15,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
                ODRouteSpec(
                    route_id=f"cross_sn_{idx}_through",
                    edges=(f"S{idx}_{jid}", f"{jid}_N{idx}"),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=9,
                    weight=0.65,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
                ODRouteSpec(
                    route_id=f"cross_sn_{idx}_left",
                    edges=(f"S{idx}_{jid}", west_out),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=8,
                    weight=0.20,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
                ODRouteSpec(
                    route_id=f"cross_sn_{idx}_right",
                    edges=(f"S{idx}_{jid}", east_out),
                    category="cross_street",
                    entry_tls_id=jid,
                    entry_movement_id=10,
                    weight=0.15,
                    free_flow_to_entry_tls_s=FRINGE_LENGTH_M / DESIGN_SPEED_MPS,
                ),
            ]
        )

    ped_walks: list[PedWalkSpec] = []
    for idx, jid in enumerate(TLS_IDS):
        w_node = "W_end" if idx == 0 else TLS_IDS[idx - 1]
        e_node = "E_end" if idx == len(TLS_IDS) - 1 else TLS_IDS[idx + 1]
        ped_walks.extend(
            [
                PedWalkSpec(walk_id=f"ped_{jid}_we", edges=(f"{w_node}_{jid}", f"{jid}_{e_node}"), tls_id=jid),
                PedWalkSpec(walk_id=f"ped_{jid}_ew", edges=(f"{e_node}_{jid}", f"{jid}_{w_node}"), tls_id=jid),
                PedWalkSpec(walk_id=f"ped_{jid}_ns", edges=(f"N{idx}_{jid}", f"{jid}_S{idx}"), tls_id=jid),
                PedWalkSpec(walk_id=f"ped_{jid}_sn", edges=(f"S{idx}_{jid}", f"{jid}_N{idx}"), tls_id=jid),
            ]
        )

    # Conflict scenario converges at J1:
    # - Tier-1 EV travels W_end -> J0 -> J1 -> J2 -> J3 -> E_end (850 m to J1)
    # - Tier-2 EV #1 travels N1 -> J1 -> S1 (550 m to J1)
    # - Tier-2 EV #2 travels S1 -> J1 -> J2 -> J3 -> E_end (550 m to J1)
    ev_cruise_speed = min(DESIGN_SPEED_MPS * 1.35, 15.0)
    conflict_spec = ConflictScenarioSpec(
        target_tls_id="J1",
        arterial_edges=primary_ev_edges,
        arterial_travel_time_to_tls_s=(FRINGE_LENGTH_M + ARTERIAL_SPACING_M) / ev_cruise_speed,
        cross_routes=(
            ("N1_J1", "J1_S1"),
            ("S1_J1", "J1_J2", "J2_J3", "J3_E_end"),
        ),
        cross_travel_times_to_tls_s=(
            FRINGE_LENGTH_M / ev_cruise_speed,
            FRINGE_LENGTH_M / ev_cruise_speed,
        ),
    )

    _write_baseline_sumocfg(
        paths.sumocfg_file,
        net_filename=paths.net_file.name,
        e2_filename=paths.e2_file.name,
        rou_filename="",
    )

    meta = CorridorMeta(
        testbed_id="testbed_a",
        canonical_alias="canonical_4int",
        net_file=paths.net_file.name,
        e2_file=paths.e2_file.name,
        sumocfg_file=paths.sumocfg_file.name,
        corridor_tls_ids=TLS_IDS,
        all_tls_ids=TLS_IDS,
        grade_source="flat_canonical",
        steepest_corridor_grade=0.0,
        steepest_edge_id="W_end_J0",
        primary_ev_edges=primary_ev_edges,
        reverse_ev_edges=reverse_ev_edges,
        conflict_spec=conflict_spec,
        od_routes=tuple(od_routes),
        ped_walks=tuple(ped_walks),
        junctions=junctions,
        bbox_wgs84=None,
    )
    save_corridor_meta(meta, paths.meta_file)
    return meta


if __name__ == "__main__":
    built = build_testbed_a()
    total_e2 = sum(
        len(dets)
        for j in built.junctions.values()
        for dets in j.route_to_e2_detectors.values()
    )
    print(
        f"[Testbed A] Built {built.net_file} | TLS={list(built.corridor_tls_ids)} | "
        f"E2 detectors={total_e2} | OD routes={len(built.od_routes)} | Ped walks={len(built.ped_walks)}"
    )
