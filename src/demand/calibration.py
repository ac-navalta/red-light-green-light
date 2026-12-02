"""HCM7 bottleneck lane-group capacity and Baguio City CBD V/C & pedestrian calibration."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import sumolib

from src.demand.testbed_registry import CorridorMeta, resolve_testbed_paths

HCM7_SATURATION_FLOW_VPHPL = 1900.0
PERMISSIVE_GREEN_WEIGHT = 0.60
MAX_SAFE_INSERTION_VPHPL = 1350.0

# Agustin et al. (2017) Baguio CBD pedestrian LOS E crosswalk band [43.33, 59.07] ped/min
# (Public Market = 43.33, SM Baguio = 51.20, Session Rd = 59.07; buffered +/-2 SD inside band):
BAGUIO_LOS_E_PED_ANCHORS_PER_MIN: tuple[float, ...] = (46.00, 51.20, 56.40)


class SaturationRegime(str, Enum):
    """Three factorial volume-to-capacity (V/C) regimes."""

    VC_040 = "vc_040"  # Under-saturated LOS B (0.40)
    VC_082 = "vc_082"  # Near-saturated Baguio weekday LOS D (0.82; De Guzman et al., 2019: 0.809-0.833)
    VC_105 = "vc_105"  # Over-saturated peak stress LOS E-F (1.05)

    @property
    def target_vc(self) -> float:
        return {
            SaturationRegime.VC_040: 0.40,
            SaturationRegime.VC_082: 0.82,
            SaturationRegime.VC_105: 1.05,
        }[self]


class EVProfile(str, Enum):
    """Three emergency vehicle demand profiles."""

    SINGLE_EV = "single_ev"
    BURST_3EV = "burst_3ev"
    CONFLICT_MULTIEV = "conflict_multiev"


class PedestrianRegime(str, Enum):
    """Two pedestrian crosswalk demand regimes."""

    PED_MODERATE = "ped_moderate"  # 12.0 ped/min per signalized junction cluster
    PED_LOS_E = "ped_los_e"        # 43.33 - 59.07 ped/min per junction cluster (Agustin et al., 2017)


@dataclass(frozen=True)
class CalibratedDemandRates:
    """Computed hourly vehicle rates per OD route and per-minute pedestrian rates per walk."""

    saturation: SaturationRegime
    ped_regime: PedestrianRegime
    route_vph: dict[str, float]
    route_group_capacity_vph: dict[str, float]
    total_vehicle_vph: float
    total_target_capacity_vph: float
    effective_vc_ratio: float
    walk_ped_per_min: dict[str, float]
    junction_ped_per_min: dict[str, float]


def _extract_route_bottlenecks_vph(
    net: sumolib.net.Net, edges: tuple[str, ...]
) -> list[tuple[str, float, int]]:
    """Return all signalized movement `(group_key, capacity_vph, n_lanes)` traversed along `edges`."""
    bottlenecks: list[tuple[str, float, int]] = []

    for u_eid, v_eid in zip(edges[:-1], edges[1:]):
        u_edge = net.getEdge(u_eid)
        v_edge = net.getEdge(v_eid)
        conns = u_edge.getConnections(v_edge)
        if not conns:
            continue

        veh_lanes: set[str] = set()
        tls_link_indices: list[tuple[str, int]] = []
        for c in conns:
            in_lane = c.getFromLane()
            if in_lane.allows("passenger"):
                veh_lanes.add(in_lane.getID())
                if c.getTLSID() and c.getTLLinkIndex() >= 0:
                    tls_link_indices.append((c.getTLSID(), int(c.getTLLinkIndex())))

        if not veh_lanes or not tls_link_indices:
            continue

        n_lanes = len(veh_lanes)
        active_tls_id, link_idx = tls_link_indices[0]
        tls = net.getTLSSecure(active_tls_id)
        prog = next(iter(tls.getPrograms().values()))
        phases = prog.getPhases()

        cycle_s = sum(float(p.duration) for p in phases)
        eff_green_s = 0.0
        for p in phases:
            if link_idx < len(p.state):
                ch = p.state[link_idx]
                if ch == "G":
                    eff_green_s += float(p.duration)
                elif ch == "g":
                    eff_green_s += PERMISSIVE_GREEN_WEIGHT * float(p.duration)

        g_over_c = max(0.08, min(0.85, eff_green_s / max(cycle_s, 1.0)))
        # HCM7 short-block storage factor when closely spaced urban TLS pockets (<95 m) lack progression
        short_bay_factor = 0.82 if float(u_edge.getLength()) < 95.0 else 1.0
        cap_vph = HCM7_SATURATION_FLOW_VPHPL * n_lanes * g_over_c * short_bay_factor
        group_key = f"{active_tls_id}:{'|'.join(sorted(veh_lanes))}"
        bottlenecks.append((group_key, cap_vph, n_lanes))

    if not bottlenecks:
        first_edge = net.getEdge(edges[0])
        n_lanes = max(1, sum(1 for ln in first_edge.getLanes() if ln.allows("passenger")))
        bottlenecks.append((f"uncontrolled:{edges[0]}", HCM7_SATURATION_FLOW_VPHPL * n_lanes * 0.25, n_lanes))

    return bottlenecks


def calibrate_demand_rates(
    meta: CorridorMeta,
    saturation: SaturationRegime,
    ped_regime: PedestrianRegime,
    net_path: Path | None = None,
) -> CalibratedDemandRates:
    """Compute bottleneck-calibrated OD arrival rates (veh/h) and crosswalk rates (ped/min)."""
    resolved_net = (
        net_path
        if net_path is not None
        else resolve_testbed_paths(meta.testbed_id).net_file
    )
    net = sumolib.net.readNet(str(resolved_net), withPrograms=True, withPedestrianConnections=True)

    # Identify each route's critical (minimum-capacity) signalized bottleneck along its path,
    # AND ensure no shared signalized lane group across routes exceeds `target_vc * capacity`.
    route_all_bns: dict[str, list[tuple[str, float, int]]] = {}
    primary_bn_to_routes: dict[str, list[str]] = {}
    bn_capacity: dict[str, tuple[float, int]] = {}
    weights_by_id: dict[str, float] = {}

    for od in meta.od_routes:
        bns = _extract_route_bottlenecks_vph(net, od.edges)
        route_all_bns[od.route_id] = bns
        weights_by_id[od.route_id] = max(1e-6, od.weight)
        for g_key, cap_vph, n_lanes in bns:
            bn_capacity[g_key] = (cap_vph, n_lanes)

        # Anchor each OD route to its tightest bottleneck along its path
        crit_key, _, _ = min(bns, key=lambda item: item[1])
        primary_bn_to_routes.setdefault(crit_key, []).append(od.route_id)

    target_vc = saturation.target_vc
    route_vph: dict[str, float] = {}
    route_group_cap: dict[str, float] = {}

    for g_key, r_ids in primary_bn_to_routes.items():
        cap_vph, n_lanes = bn_capacity[g_key]
        w_sum = sum(weights_by_id[rid] for rid in r_ids)
        for rid in r_ids:
            share = weights_by_id[rid] / w_sum
            eff_cap = cap_vph * share
            route_group_cap[rid] = eff_cap
            route_vph[rid] = min(target_vc * eff_cap, MAX_SAFE_INSERTION_VPHPL * n_lanes * share)

    # Secondary safety pass: if two routes with different critical bottlenecks still converge onto
    # another shared TLS lane-group `g_key`, scale down proportionally so `g_key` <= target_vc * cap.
    for _ in range(3):
        load_by_bn: dict[str, float] = {}
        routes_by_bn: dict[str, list[str]] = {}
        for rid, bns in route_all_bns.items():
            for g_key, _, _ in bns:
                load_by_bn[g_key] = load_by_bn.get(g_key, 0.0) + route_vph[rid]
                routes_by_bn.setdefault(g_key, []).append(rid)

        for g_key, total_load in load_by_bn.items():
            cap_vph, _ = bn_capacity[g_key]
            allowed = target_vc * cap_vph
            if total_load > allowed * 1.001:
                scale = allowed / total_load
                for rid in routes_by_bn[g_key]:
                    route_vph[rid] *= scale
                    route_group_cap[rid] *= scale

    total_cap = sum(route_group_cap.values())
    total_vph = sum(route_vph.values())
    eff_vc = total_vph / max(total_cap, 1e-6)

    # Calibrate pedestrian flows per signalized junction cluster
    walks_by_tls: dict[str, list[str]] = {}
    walk_weights: dict[str, float] = {}
    for w in meta.ped_walks:
        walks_by_tls.setdefault(w.tls_id, []).append(w.walk_id)
        walk_weights[w.walk_id] = max(1e-6, w.weight)

    junction_ped_per_min: dict[str, float] = {}
    walk_ped_per_min: dict[str, float] = {}

    for idx, (tls_id, walk_ids) in enumerate(sorted(walks_by_tls.items())):
        if ped_regime == PedestrianRegime.PED_MODERATE:
            j_rate = 12.0
        else:
            j_rate = BAGUIO_LOS_E_PED_ANCHORS_PER_MIN[idx % len(BAGUIO_LOS_E_PED_ANCHORS_PER_MIN)]
        junction_ped_per_min[tls_id] = j_rate
        w_sum = sum(walk_weights[wid] for wid in walk_ids)
        for wid in walk_ids:
            walk_ped_per_min[wid] = j_rate * (walk_weights[wid] / w_sum)

    return CalibratedDemandRates(
        saturation=saturation,
        ped_regime=ped_regime,
        route_vph=route_vph,
        route_group_capacity_vph=route_group_cap,
        total_vehicle_vph=total_vph,
        total_target_capacity_vph=total_cap,
        effective_vc_ratio=eff_vc,
        walk_ped_per_min=walk_ped_per_min,
        junction_ped_per_min=junction_ped_per_min,
    )
