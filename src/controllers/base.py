"""Topology-agnostic signal hardware synthesis and BaseSignalController runtime."""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from abc import ABC, abstractmethod
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import sumolib

from src.controllers.backend import (
    EV_VTYPE_IDS,
    ControllerRunConfig,
    E2Reading,
    EVSnapshot,
    SumoBackend,
    VehicleSnapshot,
    is_cv_equipped,
)
from src.demand.testbed_registry import (
    CorridorMeta,
    JunctionMeta,
    load_corridor_meta,
    resolve_testbed_paths,
)
from src.kernel.safety_guard import (
    SafetyGuard,
    compute_all_red_interval,
    compute_yellow_interval,
)
from src.kernel.schemas import (
    ApproachingEV,
    ApproachTelemetry,
    CriticalityTier,
    KernelConfig,
    KernelStepOutput,
    PreFlushRequest,
    SafetyDecision,
    SignalIndication,
)
from src.telemetry.kernel_logger import KernelLogRow, KernelTelemetryLogger

_EPS = 1e-9
_HALTED_SPEED_MPS = 0.5
# SUMO E2 default halting-speed threshold for jams (5 km/h); used for the Pillar 3 lane fallback
_JAM_HALT_SPEED_MPS = 5.0 / 3.6
# Queue sensing modes (M4 RQ4 penetration sweep). "e2" is the verified M1-M3 default.
#   e2       : fixed E2 jam/halting counts (+ halted-vehicle fallback on detector-less micro-links)
#   fusion   : fixed near-stopbar detector zone (cv_detector_zone_m) counts ALL halted vehicles;
#              beyond it, only halted connected vehicles (V2X BSMs) are counted
#   v2x_only : no fixed detector; only halted connected vehicles are counted
QUEUE_SENSING_MODES: tuple[str, ...] = ("e2", "fusion", "v2x_only")
_GRADE_CLAMP_MIN = -0.10
_GRADE_CLAMP_MAX = 0.10


def ceil_to_step(duration_s: float, step_length_s: float) -> float:
    """Round a continuous safety interval UP to the nearest integer simulation tick."""
    dt = max(1e-6, float(step_length_s))
    dur = max(0.0, float(duration_s))
    if dur <= 0.0:
        return 0.0
    ticks = math.ceil((dur - _EPS) / dt)
    return round(ticks * dt, 6)


def clamp_grade(grade_decimal: float) -> float:
    """Clamp approach longitudinal grade to realistic roadway bounds [-10%, +10%]."""
    return max(_GRADE_CLAMP_MIN, min(_GRADE_CLAMP_MAX, float(grade_decimal)))


@dataclass(frozen=True)
class FixedStageSpec:
    """One coordinated stage reconstructed from .net.xml <tlLogic>."""

    phase_id: int
    walk_duration_s: float
    green_duration_s: float
    yellow_duration_s: float
    all_red_duration_s: float

    @property
    def total_duration_s(self) -> float:
        return self.green_duration_s + self.yellow_duration_s + self.all_red_duration_s


@dataclass(frozen=True)
class JunctionHardwareTable:
    """Topology-agnostic link/phase/detector/stage map for a single TLS junction."""

    tls_id: str
    meta: JunctionMeta
    num_links: int
    route_ids: tuple[int, ...]
    link_to_route: dict[int, int]
    crossing_link_indices: frozenset[int]
    crossing_route_ids: frozenset[int]
    crossing_edge_ids: tuple[str, ...]
    crossing_edge_to_route: dict[str, int]
    adjacent_walkingarea_ids: tuple[str, ...]
    green_walk_states: dict[int, str]
    green_fdw_states: dict[int, str]
    max_walk_window_s: dict[int, float]
    max_fdw_clear_s: dict[int, float]
    scramble_phase_ids: frozenset[int]
    fallback_sensing_lanes_by_route: dict[int, tuple[str, ...]]
    active_phase_to_routes: dict[int, tuple[int, ...]]
    active_compatibility_matrix: tuple[tuple[int, ...], ...]
    all_red_state: str
    fixed_stages: tuple[FixedStageSpec, ...]
    cycle_s: float
    offset_s: float
    default_veh_speed_mps: float

    def make_yellow_state(self, from_green_state: str) -> str:
        """Synthesize ITE yellow state: 'y' on vehicular G/g links, 'r' on crossings."""
        chars = list(self.all_red_state)
        for idx, ch in enumerate(from_green_state):
            if idx in self.crossing_link_indices:
                chars[idx] = "r"
            elif ch in ("G", "g"):
                chars[idx] = "y"
        return "".join(chars)

    def stage_at_cycle_time(self, cycle_time_s: float) -> tuple[FixedStageSpec, bool]:
        """Return `(stage, in_clearance_window)` at offset-adjusted `cycle_time_s`."""
        if not self.fixed_stages:
            fallback_pid = next(iter(self.meta.phase_to_routes.keys()), 0)
            return FixedStageSpec(fallback_pid, 10.0, 20.0, 3.0, 2.0), False

        cyc = max(1.0, self.cycle_s)
        pos = cycle_time_s % cyc
        cursor = 0.0
        for st in self.fixed_stages:
            end_green = cursor + st.green_duration_s
            end_stage = cursor + st.total_duration_s
            if pos < end_stage - _EPS:
                return st, (pos >= end_green - _EPS)
            cursor = end_stage
        return self.fixed_stages[0], False

    def next_stage_after(self, current_phase_id: int) -> FixedStageSpec:
        if not self.fixed_stages:
            fallback_pid = next(iter(self.meta.phase_to_routes.keys()), 0)
            return FixedStageSpec(fallback_pid, 10.0, 20.0, 3.0, 2.0)
        for i, st in enumerate(self.fixed_stages):
            if st.phase_id == current_phase_id:
                return self.fixed_stages[(i + 1) % len(self.fixed_stages)]
        return self.fixed_stages[0]


@dataclass(frozen=True)
class JunctionTickDecision:
    """High-level per-junction output from a controller subclass before/with SafetyGuard."""

    requested_phase_id: int
    mode: str
    is_preemptive_isr: bool = False
    irq_trigger_time: float | None = None
    ev_clear_time: float | None = None
    d_k: float = 0.0
    m_k_eff: float = 0.0
    precomputed_kernel_output: KernelStepOutput | None = None


@dataclass
class JunctionRuntimeState:
    """Mutable per-junction runtime state across ticks."""

    tls_id: str
    safety_guard: SafetyGuard | None
    walk_elapsed_s: float = 0.0
    fdw_elapsed_s: float = 0.0
    fdw_latched: bool = False
    last_green_state_emitted: str = ""
    last_emitted_state_str: str = ""
    route_starvation_s: dict[int, float] | None = None
    max_starvation_post_warmup_s: float = 0.0
    irq_trigger_time: float | None = None
    irq_green_granted_time: float | None = None
    ev_clear_time: float | None = None
    irq_latencies_s: list[float] | None = None
    current_yellow_ticks: int = 0
    emitted_yellow_durations_s: list[float] | None = None
    emitted_phase_history: list[tuple[float, int, str]] | None = None

    def __post_init__(self) -> None:
        if self.route_starvation_s is None:
            self.route_starvation_s = {}
        if self.irq_latencies_s is None:
            self.irq_latencies_s = []
        if self.emitted_yellow_durations_s is None:
            self.emitted_yellow_durations_s = []
        if self.emitted_phase_history is None:
            self.emitted_phase_history = []


def _build_to_incoming_lanes(net_file: Path) -> dict[str, list[tuple[str, str]]]:
    """Parse .net.xml vehicular <connection> elements into `to_lane -> [(from_lane, via)]`."""
    to_inc_lanes: dict[str, list[tuple[str, str]]] = {}
    root = ET.parse(net_file).getroot()
    for conn in root.findall("connection"):
        from_edge = conn.attrib.get("from", "")
        to_edge = conn.attrib.get("to", "")
        from_lane = f"{from_edge}_{conn.attrib.get('fromLane', '0')}"
        to_lane = f"{to_edge}_{conn.attrib.get('toLane', '0')}"
        via = conn.attrib.get("via", "")
        if any(tok in lid for lid in (from_lane, to_lane, via) for tok in ("_w", "_c")):
            continue
        to_inc_lanes.setdefault(to_lane, []).append((from_lane, via))
    return to_inc_lanes


def _bfs_upstream_feeder_lanes(
    net: sumolib.net.Net,
    start_lanes: Sequence[str],
    to_inc_lanes: Mapping[str, Sequence[tuple[str, str]]],
    max_dist_m: float = 60.0,
) -> tuple[str, ...]:
    """Collect short approach lanes and their non-TLS-crossed upstream feeder/internal lanes."""
    visited: set[str] = set()
    frontier: deque[tuple[str, float]] = deque((lid, 0.0) for lid in start_lanes)
    collected: list[str] = []
    while frontier:
        lid, dist = frontier.popleft()
        if lid in visited or "_w" in lid or "_c" in lid:
            continue
        visited.add(lid)
        collected.append(lid)
        if dist >= max_dist_m:
            continue
        for fl, via in to_inc_lanes.get(lid, ()):
            if via and via not in visited and "_w" not in via and "_c" not in via:
                frontier.append((via, dist + 2.0))
            if fl not in visited and "_w" not in fl and "_c" not in fl:
                if fl.startswith(":"):
                    frontier.append((fl, dist + 2.0))
                else:
                    edge_id = fl.rsplit("_", 1)[0]
                    if net.hasEdge(edge_id):
                        edge_obj = net.getEdge(edge_id)
                        # Stop before crossing an upstream signalized stop bar
                        if edge_obj.getToNode().getType() == "traffic_light":
                            continue
                        fl_len = float(net.getLane(fl).getLength())
                        frontier.append((fl, dist + fl_len))
    return tuple(collected)


def spatial_jam_ratio(
    out_lanes: Sequence[tuple[str, float]],
    standstill_m_by_lane: Mapping[str, float],
) -> float:
    """Pillar 3 lane fallback for receiving links without E2 detectors.

    Returns max over the receiving lanes of min(1, standing-queue length / lane length), where the
    standing-queue length of a lane is the sum of (length + minGap) of its halted vehicles (speed
    below SUMO's 5 km/h jam threshold). This mirrors E2 `jamLengthMeters / detector length`.
    """
    best = 0.0
    for lane_id, lane_len in out_lanes:
        if lane_len <= 0.0:
            continue
        best = max(best, min(1.0, standstill_m_by_lane.get(lane_id, 0.0) / lane_len))
    return best


def _extract_hardware_table(
    net: sumolib.net.Net,
    jmeta: JunctionMeta,
    to_inc_lanes: Mapping[str, Sequence[tuple[str, str]]] | None = None,
    step_length_s: float = 1.0,
) -> JunctionHardwareTable:
    """Build JunctionHardwareTable directly from .net.xml connections and <tlLogic>."""
    tls_id = jmeta.tls_id
    tls = net.getTLSSecure(tls_id)
    conns = tls.getConnections()

    lane_to_route: dict[str, int] = {}
    for route_id, lanes in jmeta.route_to_lanes.items():
        for lid in lanes:
            lane_to_route[str(lid)] = int(route_id)

    link_to_route: dict[int, int] = {}
    crossing_link_indices_set: set[int] = set()
    crossing_edge_to_route: dict[str, int] = {}
    max_link_idx = -1

    for in_lane, out_lane, link_idx in conns:
        idx = int(link_idx)
        max_link_idx = max(max_link_idx, idx)
        out_edge = out_lane.getEdge()
        if out_edge.getFunction() == "crossing":
            crossing_link_indices_set.add(idx)
            r_id = lane_to_route.get(out_lane.getID())
            if r_id is not None:
                link_to_route[idx] = r_id
                crossing_edge_to_route[out_edge.getID()] = r_id
        else:
            r_id = lane_to_route.get(in_lane.getID())
            if r_id is not None:
                link_to_route[idx] = r_id

    num_links = max(1, max_link_idx + 1)
    crossing_route_ids = frozenset(crossing_edge_to_route.values())

    # Identify adjacent walkingareas connected to any crossing edge at this junction
    wa_set: set[str] = set()
    for ce_id in crossing_edge_to_route:
        c_edge = net.getEdge(ce_id)
        for nb in list(c_edge.getIncoming()) + list(c_edge.getOutgoing()):
            if nb.getFunction() == "walkingarea":
                wa_set.add(nb.getID())

    # Inspect raw <tlLogic> programs for offsets, fixed stages, and Testbed B native green states
    prog = next(iter(tls.getPrograms().values()))
    offset_s = float(getattr(prog, "getOffset", lambda: 0.0)())
    raw_phases = prog.getPhases()

    route_ids = tuple(sorted(jmeta.route_to_lanes.keys()))
    is_canonical_16 = len(route_ids) == 16 and set(jmeta.phase_to_routes.keys()) == set(range(8))

    green_walk_states: dict[int, str] = {}
    green_fdw_states: dict[int, str] = {}
    max_walk_window_s: dict[int, float] = {}

    if not is_canonical_16:
        # Use .net.xml green state strings directly for Testbed B (--tls.layout incoming + Scramble)
        for pid, rts in jmeta.phase_to_routes.items():
            if 0 <= pid < len(raw_phases):
                walk_st = str(raw_phases[pid].state)
                if len(walk_st) < num_links:
                    walk_st = walk_st.ljust(num_links, "r")
            else:
                chars = ["r"] * num_links
                rt_set = set(rts)
                for l_idx, r_id in link_to_route.items():
                    if r_id in rt_set:
                        chars[l_idx] = "G"
                walk_st = "".join(chars)
            fdw_chars = [
                "r" if idx in crossing_link_indices_set else ch
                for idx, ch in enumerate(walk_st)
            ]
            green_walk_states[pid] = walk_st
            green_fdw_states[pid] = "".join(fdw_chars)
            # Exclusive ped scramble phases allow up to 18s walk; concurrent phases up to 10s
            is_scramble = bool(rts) and all(r in crossing_route_ids for r in rts)
            max_walk_window_s[pid] = 18.0 if is_scramble else 10.0
    else:
        # Canonical Testbed A 16-route NEMA synthesis with right-turn 'g' yielding when crosswalks active
        for pid, rts in jmeta.phase_to_routes.items():
            rt_set = set(rts)
            has_active_ped = any(r in crossing_route_ids for r in rt_set)
            walk_chars = ["r"] * num_links
            fdw_chars = ["r"] * num_links
            for l_idx, r_id in link_to_route.items():
                if r_id not in rt_set:
                    continue
                if r_id in crossing_route_ids:
                    walk_chars[l_idx] = "G"
                    fdw_chars[l_idx] = "r"
                elif (r_id % 4) == 2:
                    # Hold conflicting right turns 'r' during concurrent Walk (MUTCD LPI) to prevent
                    # Striping LOS E pedestrian-vehicle collisions; release as yielding 'g' in FDW/overlap.
                    walk_chars[l_idx] = "r" if has_active_ped else "g"
                    fdw_chars[l_idx] = "g"
                else:
                    walk_chars[l_idx] = "G"
                    fdw_chars[l_idx] = "G"
            green_walk_states[pid] = "".join(walk_chars)
            green_fdw_states[pid] = "".join(fdw_chars)
            max_walk_window_s[pid] = 13.0 if pid == 2 else (10.0 if has_active_ped else 0.0)

    # Reconstruct Fixed-Time stage sequence from <tlLogic>
    fixed_stages: list[FixedStageSpec] = []
    i = 0
    while i < len(raw_phases):
        st_str = str(raw_phases[i].state)
        dur = float(raw_phases[i].duration)
        if "G" in st_str or "g" in st_str:
            active_rts = {
                link_to_route[l_idx]
                for l_idx, ch in enumerate(st_str)
                if ch in ("G", "g") and l_idx in link_to_route
            }
            walk_dur = dur if any(
                st_str[idx] in ("G", "g") for idx in crossing_link_indices_set if idx < len(st_str)
            ) else 0.0
            green_dur = dur
            fdw_phase = False

            # Check if next phase is a vehicular FDW continuation (Testbed A Stage A & C)
            if i + 1 < len(raw_phases):
                nxt_str = str(raw_phases[i + 1].state)
                nxt_rts = {
                    link_to_route[l_idx]
                    for l_idx, ch in enumerate(nxt_str)
                    if ch in ("G", "g") and l_idx in link_to_route
                }
                if (
                    ("y" not in nxt_str and "Y" not in nxt_str)
                    and nxt_rts
                    and nxt_rts.issubset(active_rts)
                    and active_rts != nxt_rts
                ):
                    green_dur += float(raw_phases[i + 1].duration)
                    fdw_phase = True

            # Determine yellow & all-red durations following the green stage
            j = i + (2 if fdw_phase else 1)
            y_dur = 0.0
            ar_dur = 0.0
            while j < len(raw_phases):
                cand = str(raw_phases[j].state)
                if "y" in cand or "Y" in cand:
                    y_dur += float(raw_phases[j].duration)
                    j += 1
                elif set(cand) == {"r"}:
                    ar_dur += float(raw_phases[j].duration)
                    j += 1
                else:
                    break

            # Map stage active_rts to phase_id
            best_pid = _match_phase_for_routes(active_rts, jmeta.phase_to_routes)
            fixed_stages.append(
                FixedStageSpec(
                    phase_id=best_pid,
                    walk_duration_s=walk_dur if walk_dur > 0.0 else max_walk_window_s.get(best_pid, 10.0),
                    green_duration_s=green_dur,
                    yellow_duration_s=y_dur,
                    all_red_duration_s=ar_dur,
                )
            )
            if best_pid in max_walk_window_s and walk_dur > 0.0:
                max_walk_window_s[best_pid] = walk_dur
            i = j
        else:
            # Handle trailing all-red attached to last stage if present
            if fixed_stages and set(st_str) == {"r"}:
                last = fixed_stages[-1]
                fixed_stages[-1] = FixedStageSpec(
                    phase_id=last.phase_id,
                    walk_duration_s=last.walk_duration_s,
                    green_duration_s=last.green_duration_s,
                    yellow_duration_s=last.yellow_duration_s,
                    all_red_duration_s=last.all_red_duration_s + dur,
                )
            i += 1

    cycle_s = sum(s.total_duration_s for s in fixed_stages) or 90.0

    # Restrict controlled phases to legal <tlLogic> stages (e.g., 4-stage NEMA on Testbed A
    # and incoming-approach stages + Exclusive Ped Scramble on Testbed B).
    if fixed_stages:
        legal_pids = dict.fromkeys(st.phase_id for st in fixed_stages)
        active_phase_to_routes = {
            pid: tuple(jmeta.phase_to_routes[pid])
            for pid in legal_pids
            if pid in jmeta.phase_to_routes
        }
    else:
        active_phase_to_routes = {
            int(pid): tuple(rts) for pid, rts in jmeta.phase_to_routes.items()
        }

    n_routes = max(1, (max(route_ids) + 1) if route_ids else len(jmeta.compatibility_matrix))
    compat_mat = [[1 if r_i == r_j else 0 for r_j in range(n_routes)] for r_i in range(n_routes)]
    for rts in active_phase_to_routes.values():
        for u in rts:
            for v in rts:
                if u < n_routes and v < n_routes:
                    compat_mat[u][v] = 1
                    compat_mat[v][u] = 1
    active_compatibility_matrix = tuple(tuple(row) for row in compat_mat)

    scramble_phase_ids = frozenset(
        pid
        for pid, rts in active_phase_to_routes.items()
        if rts and all(r in crossing_route_ids for r in rts)
    )

    fallback_sensing_lanes_by_route: dict[int, tuple[str, ...]] = {}
    if to_inc_lanes:
        for r_id in route_ids:
            if r_id in crossing_route_ids:
                continue
            r_lanes = jmeta.route_to_lanes.get(r_id, ())
            if not r_lanes:
                continue
            min_len = min(float(net.getLane(lid).getLength()) for lid in r_lanes)
            if (not jmeta.route_to_e2_detectors.get(r_id)) or (min_len < 25.0):
                fallback_sensing_lanes_by_route[r_id] = _bfs_upstream_feeder_lanes(
                    net=net,
                    start_lanes=r_lanes,
                    to_inc_lanes=to_inc_lanes,
                    max_dist_m=60.0,
                )

    veh_speeds = [
        float(v)
        for r, v in jmeta.route_speeds_mps.items()
        if r not in crossing_route_ids and float(v) > 2.0
    ]
    default_veh_speed = max(veh_speeds) if veh_speeds else 40.0 / 3.6
    est_y = ceil_to_step(compute_yellow_interval(default_veh_speed, 0.0), step_length_s)
    est_ar = ceil_to_step(
        compute_all_red_interval(default_veh_speed, jmeta.intersection_width_m),
        step_length_s,
    )

    max_fdw_clear_s: dict[int, float] = {}
    for pid, rts in jmeta.phase_to_routes.items():
        ped_rts = [r for r in rts if r in crossing_route_ids]
        if ped_rts and len(ped_rts) == len(rts):
            # Exclusive Pedestrian Scramble transitions FDW directly into Y/AR all-red
            max_fdw_clear_s[pid] = max(1.0, 8.0 - (est_y + est_ar))
        elif ped_rts:
            max_fdw_clear_s[pid] = 15.0  # Concurrent Walk+FDW MUTCD clearance cap
        else:
            max_fdw_clear_s[pid] = 0.0

    return JunctionHardwareTable(
        tls_id=tls_id,
        meta=jmeta,
        num_links=num_links,
        route_ids=route_ids,
        link_to_route=link_to_route,
        crossing_link_indices=frozenset(crossing_link_indices_set),
        crossing_route_ids=crossing_route_ids,
        crossing_edge_ids=tuple(sorted(crossing_edge_to_route.keys())),
        crossing_edge_to_route=crossing_edge_to_route,
        adjacent_walkingarea_ids=tuple(sorted(wa_set)),
        green_walk_states=green_walk_states,
        green_fdw_states=green_fdw_states,
        max_walk_window_s=max_walk_window_s,
        max_fdw_clear_s=max_fdw_clear_s,
        scramble_phase_ids=scramble_phase_ids,
        fallback_sensing_lanes_by_route=fallback_sensing_lanes_by_route,
        active_phase_to_routes=active_phase_to_routes,
        active_compatibility_matrix=active_compatibility_matrix,
        all_red_state="r" * num_links,
        fixed_stages=tuple(fixed_stages),
        cycle_s=cycle_s,
        offset_s=offset_s,
        default_veh_speed_mps=default_veh_speed,
    )


def _match_phase_for_routes(
    active_routes: set[int], phase_to_routes: Mapping[int, Sequence[int]]
) -> int:
    """Find best matching phase_id for a set of SUMO <tlLogic> green routes."""
    best_pid = next(iter(phase_to_routes.keys()), 0)
    best_score = (-1, -999)
    for pid, p_routes in phase_to_routes.items():
        p_set = set(p_routes)
        exact = 1 if p_set == active_routes else 0
        overlap = len(p_set & active_routes)
        sym_diff = len(p_set ^ active_routes)
        score = (exact, overlap - sym_diff)
        if score > best_score:
            best_score = score
            best_pid = int(pid)
    return best_pid


class BaseSignalController(ABC):
    """Topology-agnostic abstract base for all 8 GreenWave-RTOS signal controllers."""

    controller_name: str = "BASE"

    def __init__(
        self,
        testbed: str,
        run_config: ControllerRunConfig | None = None,
        use_libsumo: bool | None = None,
        gui: bool = False,
        meta: CorridorMeta | None = None,
        net: sumolib.net.Net | None = None,
    ) -> None:
        self.meta: CorridorMeta = meta if meta is not None else load_corridor_meta(testbed)
        self.paths = resolve_testbed_paths(self.meta.testbed_id)
        self.run_config: ControllerRunConfig = run_config or ControllerRunConfig()
        self.backend = SumoBackend(use_libsumo=use_libsumo, gui=gui)

        self.net: sumolib.net.Net = (
            net
            if net is not None
            else sumolib.net.readNet(
                str(self.paths.net_file),
                withPrograms=True,
                withPedestrianConnections=True,
            )
        )

        self.kernel_config: KernelConfig = KernelConfig(
            beta=self.run_config.beta,
            alpha_age=self.run_config.alpha_age,
            gamma_amortize=self.run_config.gamma_amortize,
            d_max_s=self.run_config.d_max_s,
            tau_v2x_s=self.run_config.tau_v2x_s,
            latency_compensation=self.run_config.latency_compensation,
            enable_spillback_gate=self.run_config.enable_spillback_gate,
        )
        if self.run_config.queue_sensing not in QUEUE_SENSING_MODES:
            raise ValueError(
                f"queue_sensing must be one of {QUEUE_SENSING_MODES}; got {self.run_config.queue_sensing!r}"
            )
        self._lane_length_cache: dict[str, float] = {}

        self.hardware: dict[str, JunctionHardwareTable] = {}
        self.runtime: dict[str, JunctionRuntimeState] = {}
        self.all_tls_ids: tuple[str, ...] = tuple(self.meta.all_tls_ids)
        to_inc_lanes = _build_to_incoming_lanes(self.paths.net_file)

        for tls_id in self.all_tls_ids:
            jmeta = self.meta.junctions[tls_id]
            hw = _extract_hardware_table(
                self.net,
                jmeta,
                to_inc_lanes=to_inc_lanes,
                step_length_s=self.run_config.step_length_s,
            )
            self.hardware[tls_id] = hw
            init_stage, _ = hw.stage_at_cycle_time(hw.offset_s)
            guard = SafetyGuard(
                initial_phase_id=init_stage.phase_id,
                config=self.kernel_config,
                initial_elapsed_green_s=0.0,
                enable_commit_retarget=self.run_config.enable_commit_retarget,
            )
            init_state = hw.green_walk_states.get(
                init_stage.phase_id, "G" * hw.num_links
            )
            self.runtime[tls_id] = JunctionRuntimeState(
                tls_id=tls_id,
                safety_guard=guard,
                last_green_state_emitted=init_state,
                last_emitted_state_str="",
            )

        # Pillar 3 lane fallback: receiving (outgoing, non-internal) lanes of every vehicular route
        self._route_out_lanes: dict[tuple[str, int], tuple[tuple[str, float], ...]] = (
            self._build_route_out_lanes()
        )

        # Cross-junction route mapping for downstream spillback pre-flush cascades
        self.downstream_flushing_route_by_junction: dict[tuple[str, int], int] = (
            self._build_downstream_flush_route_map()
        )

        # Passenger-only lane indices per vehicular edge (used by B5_SDTLP changeLane)
        self.passenger_lanes_by_edge: dict[str, tuple[int, ...]] = {}
        for edge in self.net.getEdges():
            if edge.getFunction() != "":
                continue
            p_lanes = tuple(
                int(lane.getIndex())
                for lane in edge.getLanes()
                if lane.allows("passenger")
            )
            if p_lanes:
                self.passenger_lanes_by_edge[edge.getID()] = p_lanes

        # V2X latency FIFO buffer (handles both whole-tick lag and sub-step continuous lag)
        dt = max(1e-6, self.run_config.step_length_s)
        self._v2x_whole_ticks: int = max(
            0, int(math.floor((self.run_config.tau_v2x_s + 1e-12) / dt))
        )
        self._v2x_substep_rem_s: float = max(
            0.0, self.run_config.tau_v2x_s - (self._v2x_whole_ticks * dt)
        )
        self._ev_bsm_fifo: deque[dict[str, EVSnapshot]] = deque(
            maxlen=max(2, self._v2x_whole_ticks + 2)
        )
        self._e2_ids: list[str] = self._collect_all_e2_ids()

    def _collect_all_e2_ids(self) -> list[str]:
        seen: set[str] = set()
        ordered: list[str] = []
        for jmeta in self.meta.junctions.values():
            for det_tup in list(jmeta.route_to_e2_detectors.values()) + list(
                jmeta.route_to_downstream_e2.values()
            ):
                for det_id in det_tup:
                    if det_id not in seen:
                        seen.add(det_id)
                        ordered.append(det_id)
        return ordered

    def _build_route_out_lanes(self) -> dict[tuple[str, int], tuple[tuple[str, float], ...]]:
        """Map `(tls_id, route_id)` -> ((receiving lane id, lane length m), ...) from net connections."""
        acc: dict[tuple[str, int], dict[str, float]] = {}
        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            for _in_lane, out_lane, link_idx in self.net.getTLSSecure(tls_id).getConnections():
                r_id = hw.link_to_route.get(int(link_idx))
                if r_id is None or r_id in hw.crossing_route_ids:
                    continue
                if out_lane.getEdge().getFunction() != "":
                    continue
                acc.setdefault((tls_id, int(r_id)), {})[out_lane.getID()] = float(out_lane.getLength())
        return {key: tuple(sorted(lanes.items())) for key, lanes in acc.items()}

    def _build_downstream_flush_route_map(self) -> dict[tuple[str, int], int]:
        """Map `(target_tls_id, upstream_route_id)` -> corridor route_id at `target_tls_id`."""
        mapping: dict[tuple[str, int], int] = {}
        for src_tls, jmeta in self.meta.junctions.items():
            for src_route, dst_tls in jmeta.downstream_tls_by_route.items():
                dst_meta = self.meta.junctions.get(dst_tls)
                if dst_meta is None:
                    continue
                down_e2_set = set(jmeta.route_to_downstream_e2.get(src_route, ()))
                best_dst_route: int | None = None
                if down_e2_set:
                    for dst_r, dst_in_e2 in dst_meta.route_to_e2_detectors.items():
                        if down_e2_set & set(dst_in_e2):
                            best_dst_route = int(dst_r)
                            break
                if best_dst_route is None:
                    # Fallback: match connecting road edge between src_tls and dst_tls
                    best_dst_route = int(src_route)
                mapping[(dst_tls, int(src_route))] = best_dst_route
        return mapping

    def compute_delayed_ev_views(
        self, raw_evs: dict[str, EVSnapshot]
    ) -> tuple[dict[str, list[ApproachingEV]], dict[str, EVSnapshot]]:
        """Apply FIFO + sub-step V2X latency lag and map active EVs to upcoming TLS routes."""
        self._ev_bsm_fifo.append(raw_evs)
        if self._v2x_whole_ticks == 0:
            delayed_map = self._ev_bsm_fifo[-1]
        elif len(self._ev_bsm_fifo) <= self._v2x_whole_ticks:
            delayed_map = {}
        else:
            delayed_map = self._ev_bsm_fifo[-1 - self._v2x_whole_ticks]

        evs_by_tls: dict[str, list[ApproachingEV]] = {tid: [] for tid in self.all_tls_ids}
        for ev_id, snap in delayed_map.items():
            tls_seq = snap.next_tls
            for pos_idx, (tls_id, link_idx, dist_m, _) in enumerate(tls_seq):
                if tls_id not in self.hardware:
                    continue
                hw = self.hardware[tls_id]
                route_id = hw.link_to_route.get(int(link_idx))
                if route_id is None:
                    continue
                downstream_tls = (
                    str(tls_seq[pos_idx + 1][0])
                    if pos_idx + 1 < len(tls_seq)
                    else hw.meta.downstream_tls_by_route.get(route_id)
                )
                # Continuous sub-step BSM position lag (Refinement 3)
                dist_sensed = float(dist_m) + (self._v2x_substep_rem_s * max(0.0, snap.speed_mps))
                # Floor approaching EV speed at corridor rated cruise speed so lookahead DD* never
                # collapses to 0 when an EV temporarily halts behind an intersection queue.
                cruise_floor_mps = min(16.67, 1.5 * hw.default_veh_speed_mps)
                ev_speed_eff = max(float(snap.speed_mps), cruise_floor_mps)
                evs_by_tls[tls_id].append(
                    ApproachingEV(
                        ev_id=ev_id,
                        route_id=int(route_id),
                        distance_to_stop_m=dist_sensed,
                        speed_mps=ev_speed_eff,
                        tier=snap.tier,
                        downstream_junction_id=downstream_tls,
                    )
                )

        return evs_by_tls, delayed_map

    def collect_telemetry(
        self,
        e2_readings: dict[str, E2Reading],
        raw_evs: dict[str, EVSnapshot],
        raw_vehicles: dict[str, VehicleSnapshot],
    ) -> tuple[dict[str, dict[int, ApproachTelemetry]], dict[str, int]]:
        """Aggregate E2 detectors, lane queues, EV speeds, and crosswalk demand per TLS."""
        # Pre-index active vehicle speeds & halted lane counts (for micro-link feeder sensing)
        max_veh_speed_by_lane: dict[str, float] = {}
        halted_veh_by_lane: dict[str, int] = {}
        standstill_m_by_lane: dict[str, float] = {}  # Pillar 3 lane fallback (jam length)
        sensing = self.run_config.queue_sensing
        # (distance to lane end [m], is connected vehicle) per halted civilian, for fusion / v2x_only
        halted_civ_by_lane: dict[str, list[tuple[float, bool]]] = {}
        for vs in raw_vehicles.values():
            prev = max_veh_speed_by_lane.get(vs.lane_id, 0.0)
            if vs.speed_mps > prev:
                max_veh_speed_by_lane[vs.lane_id] = vs.speed_mps
            if vs.speed_mps < _JAM_HALT_SPEED_MPS:
                standstill_m_by_lane[vs.lane_id] = standstill_m_by_lane.get(
                    vs.lane_id, 0.0
                ) + self.backend.vtype_spacing_m(vs.vtype_id)
            if vs.speed_mps < _HALTED_SPEED_MPS:
                halted_veh_by_lane[vs.lane_id] = halted_veh_by_lane.get(vs.lane_id, 0) + 1
                if sensing != "e2" and vs.vtype_id not in EV_VTYPE_IDS:
                    dist_end = max(0.0, self._lane_length_m(vs.lane_id) - vs.lane_pos_m)
                    is_cv = is_cv_equipped(
                        vs.veh_id, self.run_config.seed, self.run_config.v2x_penetration
                    )
                    halted_civ_by_lane.setdefault(vs.lane_id, []).append((dist_end, is_cv))

        ev_approach_lanes: set[str] = {ev.lane_id for ev in raw_evs.values() if ev.lane_id}

        telemetry_by_tls: dict[str, dict[int, ApproachTelemetry]] = {}
        persons_in_crosswalks_by_tls: dict[str, int] = {}

        for tls_id in self.all_tls_ids:
            hw = self.hardware[tls_id]
            jmeta = hw.meta
            rt_state = self.runtime[tls_id]
            active_pid = self.get_active_phase_id(tls_id)
            expired_scramble_routes: set[int] = set()
            if (
                active_pid in hw.scramble_phase_ids
                and rt_state.walk_elapsed_s >= hw.max_walk_window_s.get(active_pid, 18.0) - _EPS
            ):
                expired_scramble_routes = set(hw.active_phase_to_routes.get(active_pid, ()))

            # 1. Crosswalk occupancy (live pedestrian safety clearance) & walkingarea waiting queue
            in_crosswalk_total = 0
            in_crosswalk_by_edge: dict[str, int] = {}
            for ce_id in hw.crossing_edge_ids:
                cnt = len(self.backend.get_edge_persons(ce_id))
                in_crosswalk_by_edge[ce_id] = cnt
                in_crosswalk_total += cnt
            persons_in_crosswalks_by_tls[tls_id] = in_crosswalk_total

            waiting_peds_by_crossing: dict[str, int] = {ce: 0 for ce in hw.crossing_edge_ids}
            for wa_id in hw.adjacent_walkingarea_ids:
                for pid in self.backend.get_edge_persons(wa_id):
                    nxt = self.backend.get_person_next_edge(pid)
                    if nxt in waiting_peds_by_crossing:
                        if (
                            self.backend.get_person_waiting_time(pid) > 0.5
                            or self.backend.get_person_speed(pid) < 0.35
                        ):
                            waiting_peds_by_crossing[nxt] += 1

            # 2. Build ApproachTelemetry for each movement route
            rt_map: dict[int, ApproachTelemetry] = {}
            for r_id in hw.route_ids:
                if r_id in hw.crossing_route_ids:
                    if r_id in expired_scramble_routes:
                        q_ped = 0
                    else:
                        # Sum waiting pedestrians targeting any crossing edge assigned to `r_id`
                        # Convert waiting pedestrians to passenger-car equivalents (6 peds ~= 1 veh)
                        # while preserving strict q_k > 0 whenever >= 1 pedestrian is waiting.
                        raw_ped = 0
                        for ce_id, mapped_r in hw.crossing_edge_to_route.items():
                            if mapped_r == r_id:
                                raw_ped += waiting_peds_by_crossing.get(ce_id, 0)
                        q_ped = math.ceil(raw_ped / 6.0) if raw_ped > 0 else 0
                    rt_map[r_id] = ApproachTelemetry.from_counts(
                        route_id=r_id,
                        queued_vehicles=q_ped,
                        downstream_vehicles=0.0,
                        downstream_occupancy=0.0,
                        approach_speed_mps=hw.default_veh_speed_mps,
                        approach_grade=0.0,
                    )
                    continue

                in_dets = jmeta.route_to_e2_detectors.get(r_id, ())
                if in_dets:
                    q_veh = sum(
                        e2_readings[d].jam_vehicles if d in e2_readings else 0
                        for d in in_dets
                    )
                    if q_veh == 0:
                        q_veh = sum(
                            e2_readings[d].halting_vehicles if d in e2_readings else 0
                            for d in in_dets
                        )
                else:
                    q_veh = 0

                fb_lanes = hw.fallback_sensing_lanes_by_route.get(r_id, ())
                if fb_lanes:
                    fallback_q = sum(halted_veh_by_lane.get(lid, 0) for lid in fb_lanes)
                    q_veh = max(q_veh, fallback_q)
                elif not in_dets:
                    q_veh = sum(
                        halted_veh_by_lane.get(lid, 0)
                        for lid in jmeta.route_to_lanes.get(r_id, ())
                    )

                if sensing != "e2":
                    q_veh = self._sensed_queue_count(
                        approach_lanes=jmeta.route_to_lanes.get(r_id, ()),
                        feeder_lanes=fb_lanes,
                        halted_civ_by_lane=halted_civ_by_lane,
                    )

                down_dets = jmeta.route_to_downstream_e2.get(r_id, ())
                if down_dets:
                    down_vehs = float(
                        sum(
                            e2_readings[d].jam_vehicles if d in e2_readings else 0
                            for d in down_dets
                        )
                    ) / float(len(down_dets))
                    down_occ = max(
                        (
                            e2_readings[d].occupancy_ratio if d in e2_readings else 0.0
                            for d in down_dets
                        ),
                        default=0.0,
                    )
                    # Pillar 3: spatial queue storage (raw occupancy caps at L/(L+MG) = 0.667)
                    down_jam = max(
                        (e2_readings[d].jam_ratio if d in e2_readings else 0.0 for d in down_dets),
                        default=0.0,
                    )
                else:
                    down_vehs = 0.0
                    down_occ = 0.0
                    down_jam = spatial_jam_ratio(
                        self._route_out_lanes.get((tls_id, int(r_id)), ()), standstill_m_by_lane
                    )

                lanes_for_route = jmeta.route_to_lanes.get(r_id, ())
                base_speed = float(jmeta.route_speeds_mps.get(r_id, hw.default_veh_speed_mps))
                ev_present_on_lane = any(lid in ev_approach_lanes for lid in lanes_for_route)
                # Use posted design approach speed (or >= 40 km/h when an EV is present)
                eff_speed = max(
                    base_speed,
                    (40.0 / 3.6) if ev_present_on_lane else 0.0,
                )
                eff_grade = clamp_grade(jmeta.route_grades.get(r_id, 0.0))

                rt_map[r_id] = ApproachTelemetry.from_counts(
                    route_id=r_id,
                    queued_vehicles=q_veh,
                    downstream_vehicles=down_vehs,
                    downstream_occupancy=down_occ,
                    approach_speed_mps=eff_speed,
                    approach_grade=eff_grade,
                    downstream_jam_ratio=down_jam,
                )

            telemetry_by_tls[tls_id] = rt_map

        return telemetry_by_tls, persons_in_crosswalks_by_tls

    def _lane_length_m(self, lane_id: str) -> float:
        length = self._lane_length_cache.get(lane_id)
        if length is None:
            try:
                length = float(self.net.getLane(lane_id).getLength())
            except Exception:  # noqa: BLE001 - internal/unknown lanes are never approach lanes
                length = 0.0
            self._lane_length_cache[lane_id] = length
        return length

    def _sensed_queue_count(
        self,
        approach_lanes: Sequence[str],
        feeder_lanes: Sequence[str],
        halted_civ_by_lane: Mapping[str, Sequence[tuple[float, bool]]],
    ) -> int:
        """Queue count C_r under `fusion` or `v2x_only` sensing (M4 penetration sweep).

        fusion  : near-stopbar zone on the approach lanes sees every halted vehicle (fixed
                  detector); beyond the zone and on upstream feeder lanes only connected
                  vehicles are visible.
        v2x_only: only connected vehicles are visible anywhere.
        """
        zone_m = float(self.run_config.cv_detector_zone_m)
        fusion = self.run_config.queue_sensing == "fusion"
        count = 0
        for lid in approach_lanes:
            for dist_end, is_cv in halted_civ_by_lane.get(lid, ()):
                if is_cv or (fusion and dist_end <= zone_m + _EPS):
                    count += 1
        for lid in feeder_lanes:
            if lid in approach_lanes:
                continue
            count += sum(1 for _, is_cv in halted_civ_by_lane.get(lid, ()) if is_cv)
        return count

    def _terminating_kinematics(
        self,
        hw: JunctionHardwareTable,
        active_phase_id: int,
        telemetry_by_route: Mapping[int, ApproachTelemetry],
    ) -> tuple[float, float]:
        """Compute representative speed and steepest clamped grade across active routes."""
        active_rts = hw.meta.phase_to_routes.get(active_phase_id, ())
        veh_speeds = [
            telemetry_by_route[r].approach_speed_mps
            for r in active_rts
            if r in telemetry_by_route and r not in hw.crossing_route_ids
        ]
        veh_grades = [
            telemetry_by_route[r].approach_grade
            for r in active_rts
            if r in telemetry_by_route and r not in hw.crossing_route_ids
        ]
        term_speed = max(veh_speeds) if veh_speeds else hw.default_veh_speed_mps
        term_grade = min(veh_grades) if veh_grades else 0.0
        return term_speed, clamp_grade(term_grade)

    def _compute_ped_clearance_active(
        self,
        hw: JunctionHardwareTable,
        rt_state: JunctionRuntimeState,
        active_phase_id: int,
        requested_phase_id: int,
        persons_in_crosswalk: int,
    ) -> bool:
        """Determine whether pedestrians are actively clearing within the bounded FDW window."""
        active_rts = set(hw.active_phase_to_routes.get(active_phase_id, ()))
        has_crosswalk_in_phase = bool(active_rts & hw.crossing_route_ids)
        fdw_cap = hw.max_fdw_clear_s.get(active_phase_id, 0.0)
        if not has_crosswalk_in_phase:
            return False

        # Latch FDW once Walk window expires OR another phase is requested
        walk_limit = hw.max_walk_window_s.get(active_phase_id, 10.0)
        if requested_phase_id != active_phase_id or rt_state.walk_elapsed_s >= walk_limit - _EPS:
            rt_state.fdw_latched = True

        # Wait for live crosswalk evacuation up to the bounded MUTCD FDW clearance interval
        return (persons_in_crosswalk > 0) and (rt_state.fdw_elapsed_s < fdw_cap - _EPS)

    def _emit_tls_signal_state(
        self,
        hw: JunctionHardwareTable,
        rt_state: JunctionRuntimeState,
        safety_dec: SafetyDecision,
        requested_phase_id: int,
        sim_time: float,
        dt: float,
    ) -> None:
        """Translate SafetyGuard output into exact SUMO state string via setRedYellowGreenState."""
        pid = safety_dec.emitted_phase_id

        if safety_dec.indication == SignalIndication.GREEN:
            if rt_state.current_yellow_ticks > 0 and rt_state.emitted_yellow_durations_s is not None:
                rt_state.emitted_yellow_durations_s.append(rt_state.current_yellow_ticks * dt)
                rt_state.current_yellow_ticks = 0

            if safety_dec.phase_switched:
                rt_state.walk_elapsed_s = 0.0
                rt_state.fdw_elapsed_s = 0.0
                rt_state.fdw_latched = False
                if rt_state.emitted_phase_history is not None:
                    rt_state.emitted_phase_history.append((sim_time, pid, "GREEN"))
            else:
                walk_limit = hw.max_walk_window_s.get(pid, 10.0)
                if (
                    requested_phase_id != pid
                    or rt_state.walk_elapsed_s >= walk_limit - _EPS
                ):
                    rt_state.fdw_latched = True

            if rt_state.fdw_latched:
                state_str = hw.green_fdw_states.get(pid, hw.green_walk_states.get(pid, hw.all_red_state))
                rt_state.fdw_elapsed_s += dt
            else:
                state_str = hw.green_walk_states.get(pid, hw.all_red_state)
                rt_state.walk_elapsed_s += dt

            rt_state.last_green_state_emitted = state_str

        elif safety_dec.indication == SignalIndication.YELLOW:
            rt_state.current_yellow_ticks += 1
            base_green = rt_state.last_green_state_emitted or hw.green_fdw_states.get(
                pid, hw.all_red_state
            )
            state_str = hw.make_yellow_state(base_green)

        else:  # SignalIndication.ALL_RED
            if rt_state.current_yellow_ticks > 0 and rt_state.emitted_yellow_durations_s is not None:
                rt_state.emitted_yellow_durations_s.append(rt_state.current_yellow_ticks * dt)
                rt_state.current_yellow_ticks = 0
            state_str = hw.all_red_state

        if state_str != rt_state.last_emitted_state_str:
            self.backend.set_red_yellow_green_state(hw.tls_id, state_str)
            rt_state.last_emitted_state_str = state_str

    def _update_starvation_tracker(
        self,
        hw: JunctionHardwareTable,
        rt_state: JunctionRuntimeState,
        telemetry_by_route: Mapping[int, ApproachTelemetry],
        safety_dec: SafetyDecision,
        sim_time: float,
        dt: float,
    ) -> None:
        served_routes = (
            set(hw.active_phase_to_routes.get(safety_dec.emitted_phase_id, ()))
            if safety_dec.indication == SignalIndication.GREEN
            else set()
        )
        assert rt_state.route_starvation_s is not None
        for r_id in hw.route_ids:
            q_val = telemetry_by_route[r_id].queued_vehicles if r_id in telemetry_by_route else 0
            if r_id in served_routes:
                rt_state.route_starvation_s[r_id] = 0.0
            elif q_val > 0 and sim_time >= self.run_config.warmup_s - _EPS:
                new_val = rt_state.route_starvation_s.get(r_id, 0.0) + dt
                rt_state.route_starvation_s[r_id] = new_val
                if new_val > rt_state.max_starvation_post_warmup_s:
                    rt_state.max_starvation_post_warmup_s = new_val
            elif q_val == 0:
                rt_state.route_starvation_s[r_id] = 0.0

    @abstractmethod
    def _decide_step(
        self,
        sim_time: float,
        dt: float,
        telemetry_by_tls: dict[str, dict[int, ApproachTelemetry]],
        evs_by_tls: dict[str, list[ApproachingEV]],
        delayed_ev_snapshots: dict[str, EVSnapshot],
        raw_vehicles: dict[str, VehicleSnapshot],
        ped_clearance_by_tls: dict[str, bool],
    ) -> dict[str, JunctionTickDecision]:
        """Compute per-junction phase requests / kernel outputs for the current tick."""

    def on_step_pre_decisions(
        self,
        sim_time: float,
        dt: float,
        raw_evs: dict[str, EVSnapshot],
        raw_vehicles: dict[str, VehicleSnapshot],
    ) -> None:
        """Optional hook executed after sensing and before signal decisions (used by B5 V2V)."""

    def run(
        self,
        cmd: Sequence[str],
        kernel_logger: KernelTelemetryLogger | None = None,
    ) -> dict[str, Any]:
        """Execute full closed-loop SUMO simulation until `sim_time >= sim_horizon_s`."""
        dt = float(self.run_config.step_length_s)
        horizon_s = float(self.run_config.sim_horizon_s)

        self.backend.start(cmd, self._e2_ids)
        try:
            sim_time = self.backend.get_sim_time()
            while sim_time < horizon_s - _EPS:
                t_step_start = time.perf_counter()

                e2_readings = self.backend.get_e2_readings()
                raw_vehicles, raw_evs = self.backend.get_vehicle_and_ev_snapshots()

                self.on_step_pre_decisions(sim_time, dt, raw_evs, raw_vehicles)

                evs_by_tls, delayed_ev_map = self.compute_delayed_ev_views(raw_evs)
                telemetry_by_tls, crosswalk_counts = self.collect_telemetry(
                    e2_readings=e2_readings,
                    raw_evs=raw_evs,
                    raw_vehicles=raw_vehicles,
                )

                # Compute ped_clearance_active & preliminary requested FDW awareness
                ped_clearance_by_tls: dict[str, bool] = {}
                for tls_id in self.all_tls_ids:
                    hw = self.hardware[tls_id]
                    rt_state = self.runtime[tls_id]
                    active_pid = self.get_active_phase_id(tls_id)
                    active_rts = set(hw.active_phase_to_routes.get(active_pid, ()))
                    fdw_cap = hw.max_fdw_clear_s.get(active_pid, 0.0)
                    has_cw = bool(active_rts & hw.crossing_route_ids)
                    if has_cw:
                        walk_lim = hw.max_walk_window_s.get(active_pid, 10.0)
                        if rt_state.walk_elapsed_s >= walk_lim - _EPS:
                            rt_state.fdw_latched = True
                        ped_clearance_by_tls[tls_id] = (crosswalk_counts[tls_id] > 0) and (
                            rt_state.fdw_elapsed_s < fdw_cap - _EPS
                        )
                    else:
                        ped_clearance_by_tls[tls_id] = False

                decisions = self._decide_step(
                    sim_time=sim_time,
                    dt=dt,
                    telemetry_by_tls=telemetry_by_tls,
                    evs_by_tls=evs_by_tls,
                    delayed_ev_snapshots=delayed_ev_map,
                    raw_vehicles=raw_vehicles,
                    ped_clearance_by_tls=ped_clearance_by_tls,
                )

                step_overhead_ms = (time.perf_counter() - t_step_start) * 1000.0
                per_tls_overhead_ms = step_overhead_ms / max(1, len(self.all_tls_ids))

                for tls_id in self.all_tls_ids:
                    hw = self.hardware[tls_id]
                    rt_state = self.runtime[tls_id]
                    dec = decisions[tls_id]
                    tel_map = telemetry_by_tls[tls_id]

                    if dec.precomputed_kernel_output is not None:
                        k_out = dec.precomputed_kernel_output
                        safety_dec = SafetyDecision(
                            emitted_phase_id=k_out.phase_id,
                            indication=k_out.indication,
                            guard_state=self.get_guard_state(tls_id),
                            elapsed_green_s=k_out.elapsed_green,
                            elapsed_yellow_s=0.0,
                            elapsed_all_red_s=0.0,
                            required_yellow_s=0.0,
                            required_all_red_s=0.0,
                            phase_switched=(
                                rt_state.last_emitted_phase_id_prev != k_out.phase_id
                                if hasattr(rt_state, "last_emitted_phase_id_prev")
                                else False
                            ),
                            truncated_green_lost_s=0.0,
                            yellow_allred_check=k_out.yellow_allred_check,
                            safety_violations=k_out.safety_violations,
                        )
                        # Sync accurate phase_switched tracking for GreenWaveKernel wrapper
                        prev_phase = getattr(rt_state, "_prev_kernel_phase", k_out.phase_id)
                        if prev_phase != k_out.phase_id and k_out.indication == SignalIndication.GREEN:
                            safety_dec = SafetyDecision(
                                emitted_phase_id=k_out.phase_id,
                                indication=k_out.indication,
                                guard_state=safety_dec.guard_state,
                                elapsed_green_s=k_out.elapsed_green,
                                elapsed_yellow_s=0.0,
                                elapsed_all_red_s=0.0,
                                required_yellow_s=0.0,
                                required_all_red_s=0.0,
                                phase_switched=True,
                                truncated_green_lost_s=0.0,
                                yellow_allred_check=k_out.yellow_allred_check,
                                safety_violations=k_out.safety_violations,
                            )
                        if k_out.indication == SignalIndication.GREEN:
                            rt_state._prev_kernel_phase = k_out.phase_id  # type: ignore[attr-defined]

                        # Track IRQ latencies for summary JSON
                        if k_out.irq_latency > 0.0 and (
                            not rt_state.irq_latencies_s
                            or abs(rt_state.irq_latencies_s[-1] - k_out.irq_latency) > 1e-6
                        ):
                            if k_out.irq_trigger_time is not None:
                                rt_state.irq_latencies_s.append(k_out.irq_latency)

                        self._emit_tls_signal_state(
                            hw=hw,
                            rt_state=rt_state,
                            safety_dec=safety_dec,
                            requested_phase_id=k_out.requested_phase_id,
                            sim_time=sim_time,
                            dt=dt,
                        )
                        self._update_starvation_tracker(
                            hw=hw,
                            rt_state=rt_state,
                            telemetry_by_route=tel_map,
                            safety_dec=safety_dec,
                            sim_time=sim_time,
                            dt=dt,
                        )
                        if kernel_logger is not None:
                            kernel_logger.log_row(
                                KernelLogRow(
                                    sim_time=sim_time,
                                    tls_id=tls_id,
                                    mode=k_out.mode.value,
                                    irq_trigger_time=k_out.irq_trigger_time,
                                    ev_clear_time=k_out.ev_clear_time,
                                    phase_id=k_out.phase_id,
                                    d_k=k_out.d_k_max,
                                    m_k_eff=k_out.m_k_eff_min,
                                    elapsed_green=k_out.elapsed_green,
                                    yellow_allred_check=k_out.yellow_allred_check,
                                    safety_violations=k_out.safety_violations,
                                    cpu_exec_ms=k_out.cpu_exec_ms + per_tls_overhead_ms,
                                )
                            )
                    else:
                        assert rt_state.safety_guard is not None
                        t_j0 = time.perf_counter()
                        active_pid = rt_state.safety_guard.active_phase_id
                        term_speed, term_grade = self._terminating_kinematics(
                            hw, active_pid, tel_map
                        )
                        ped_clear = self._compute_ped_clearance_active(
                            hw=hw,
                            rt_state=rt_state,
                            active_phase_id=active_pid,
                            requested_phase_id=dec.requested_phase_id,
                            persons_in_crosswalk=crosswalk_counts[tls_id],
                        )
                        safety_dec = rt_state.safety_guard.step(
                            requested_phase_id=dec.requested_phase_id,
                            dt=dt,
                            ped_clearance_active=ped_clear,
                            approach_speed_mps=term_speed,
                            approach_grade=term_grade,
                            intersection_width_m=hw.meta.intersection_width_m,
                            is_preemptive_isr=dec.is_preemptive_isr,
                        )
                        cpu_ms = ((time.perf_counter() - t_j0) * 1000.0) + per_tls_overhead_ms

                        # Track IRQ latency for non-kernel baselines
                        if dec.irq_trigger_time is not None and (
                            rt_state.irq_trigger_time is None
                            or abs(dec.irq_trigger_time - rt_state.irq_trigger_time) > 1e-6
                        ):
                            rt_state.irq_trigger_time = dec.irq_trigger_time
                            rt_state.irq_green_granted_time = None
                        if (
                            dec.is_preemptive_isr
                            and safety_dec.indication == SignalIndication.GREEN
                            and safety_dec.emitted_phase_id == dec.requested_phase_id
                            and rt_state.irq_trigger_time is not None
                            and rt_state.irq_green_granted_time is None
                        ):
                            rt_state.irq_green_granted_time = sim_time
                            assert rt_state.irq_latencies_s is not None
                            rt_state.irq_latencies_s.append(
                                max(0.0, sim_time - rt_state.irq_trigger_time)
                            )

                        self._emit_tls_signal_state(
                            hw=hw,
                            rt_state=rt_state,
                            safety_dec=safety_dec,
                            requested_phase_id=dec.requested_phase_id,
                            sim_time=sim_time,
                            dt=dt,
                        )
                        self._update_starvation_tracker(
                            hw=hw,
                            rt_state=rt_state,
                            telemetry_by_route=tel_map,
                            safety_dec=safety_dec,
                            sim_time=sim_time,
                            dt=dt,
                        )
                        if kernel_logger is not None:
                            kernel_logger.log_row(
                                KernelLogRow(
                                    sim_time=sim_time,
                                    tls_id=tls_id,
                                    mode=dec.mode,
                                    irq_trigger_time=dec.irq_trigger_time,
                                    ev_clear_time=dec.ev_clear_time,
                                    phase_id=safety_dec.emitted_phase_id,
                                    d_k=dec.d_k,
                                    m_k_eff=dec.m_k_eff,
                                    elapsed_green=safety_dec.elapsed_green_s,
                                    yellow_allred_check=safety_dec.yellow_allred_check,
                                    safety_violations=safety_dec.safety_violations,
                                    cpu_exec_ms=cpu_ms,
                                )
                            )

                sim_time = self.backend.step()

            if kernel_logger is not None:
                return kernel_logger.finalize(self._collect_controller_summary())
            return self._collect_controller_summary()
        finally:
            self.backend.close()

    def get_active_phase_id(self, tls_id: str) -> int:
        rt = self.runtime[tls_id]
        assert rt.safety_guard is not None
        return rt.safety_guard.active_phase_id

    def get_guard_state(self, tls_id: str) -> Any:
        rt = self.runtime[tls_id]
        assert rt.safety_guard is not None
        return rt.safety_guard.guard_state

    def _r2_retargets_total(self) -> int:
        """Sum of R2 retargets over the per-junction runtime guards (baselines step these)."""
        return sum(
            rt.safety_guard.r2_retargets for rt in self.runtime.values() if rt.safety_guard is not None
        )

    def _collect_controller_summary(self) -> dict[str, Any]:
        return {
            "controller": self.controller_name,
            "testbed": self.meta.testbed_id,
            "beta": self.run_config.beta,
            "tau_v2x_s": self.run_config.tau_v2x_s,
            "v2x_penetration": self.run_config.v2x_penetration,
            "step_length_s": self.run_config.step_length_s,
            "enable_spillback_gate": self.run_config.enable_spillback_gate,
            # R1 P2: times R2 commit-point retargeting fired, over the guards this controller steps
            "r2_retargets": self._r2_retargets_total(),
            "max_phase_starvation_s": max(
                (rt.max_starvation_post_warmup_s for rt in self.runtime.values()),
                default=0.0,
            ),
            "per_tls_starvation_s": {
                tid: round(rt.max_starvation_post_warmup_s, 3)
                for tid, rt in self.runtime.items()
            },
            "emitted_yellow_durations_by_tls": {
                tid: list(rt.emitted_yellow_durations_s or ())
                for tid, rt in self.runtime.items()
            },
            "phase_histories_by_tls": {
                tid: [(round(t, 3), int(pid), st) for t, pid, st in (rt.emitted_phase_history or ())]
                for tid, rt in self.runtime.items()
            },
            "irq_latencies_by_tls": {
                tid: list(rt.irq_latencies_s or ())
                for tid, rt in self.runtime.items()
            },
        }
