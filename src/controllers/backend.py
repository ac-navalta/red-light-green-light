"""Dual SUMO runtime adapter supporting both TraCI and headless libsumo."""

from __future__ import annotations

import hashlib
import os
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

from src.demand.vehicle_types import EV_TIER1_VTYPE_ID, EV_TIER2_VTYPE_ID, PASSENGER_VTYPE_ID
from src.kernel.schemas import CriticalityTier
from src.utils.sumo_env import ensure_sumo_home

EV_VTYPE_IDS: frozenset[str] = frozenset({EV_TIER1_VTYPE_ID, EV_TIER2_VTYPE_ID})


def is_cv_equipped(veh_id: str, seed: int, penetration: float) -> bool:
    """Deterministically assign connected-vehicle V2X capability in [0.0, 1.0]."""
    pen = float(penetration)
    if pen >= 1.0 - 1e-12:
        return True
    if pen <= 0.0:
        return False
    digest = hashlib.blake2b(f"{int(seed)}:{str(veh_id)}".encode("utf-8"), digest_size=8).digest()
    unit_val = int.from_bytes(digest, "big") / float(1 << 64)
    return unit_val < pen


@dataclass(frozen=True)
class ControllerRunConfig:
    """Runtime & sensitivity parameters passed uniformly to all 8 controllers."""

    step_length_s: float = 1.0
    sim_horizon_s: float = 4200.0
    warmup_s: float = 600.0
    beta: float = 1.0
    alpha_age: float = 0.15
    gamma_amortize: float = 2.0
    d_max_s: float = 600.0
    tau_v2x_s: float = 0.0
    v2x_penetration: float = 1.0
    enable_spillback_gate: bool = True
    seed: int = 42
    # M4 sensitivity knobs (defaults reproduce the verified M3 behaviour exactly)
    latency_compensation: bool = True  # Pillar 1 DD* adds Delta_comm = tau_V2X * EVS
    queue_sensing: str = "e2"          # "e2" | "fusion" | "v2x_only" (see BaseSignalController)
    cv_detector_zone_m: float = 80.0   # Near-stopbar fixed-detector zone for "fusion" sensing
    # R1 P1: SUMO --time-to-teleport [s]. 300 reproduces m5-complete; -1 disables teleporting so
    # gridlocked vehicles stay in the network.
    time_to_teleport: float = 300.0
    # R1 P2: R2 commit-point retargeting inside the shared SafetyGuard. True reproduces
    # m5-complete for every controller; False commits the phase latched before the interrupt.
    enable_commit_retarget: bool = True
    # R1 P3: B6_MaxPressure decision slot T_MP [s] (re-evaluation period once G_min holds).
    # Read only by B6_MaxPressure; every other controller ignores it.
    mp_slot_s: float = 10.0
    # R1 P4: write a per-step, per-movement kernel trace (`<run_key>.kernel_trace.csv.gz`: q_k,
    # C_k, R_k, D_k, guard state, greedy-decision flag) for the measured Theorem 1 bound terms.
    # Logging only (no effect on any decision); read only by the GW-family controllers. Traced
    # runs also keep their kernel CSV under --prune-raw-after-metrics.
    kernel_trace: bool = False
    # R1 P5: surrogate safety measures. True attaches SUMO's SSM device to every vehicle (TTC, DRAC,
    # PET) and writes crossing-filtered FCD for vehicle-pedestrian PET; both are parsed into the
    # `ssm` section of metrics.json and then deleted. Measurement only (no effect on any decision).
    ssm: bool = False
    ssm_ttc_threshold_s: float = 1.5  # minTTC below this is a TTC conflict
    ssm_pet_threshold_s: float = 1.5  # PET below this is a PET conflict (SSM device and crosswalks)


@dataclass(frozen=True)
class E2Reading:
    """Subscribed snapshot from a single SUMO E2 laneAreaDetector."""

    det_id: str
    jam_vehicles: int
    halting_vehicles: int
    occupancy_pct: float
    vehicle_count: int
    mean_speed_mps: float
    jam_length_m: float = 0.0
    length_m: float = 0.0

    @property
    def occupancy_ratio(self) -> float:
        """Convert SUMO percent occupancy [0, 100] to normalized ratio [0.0, 1.0].

        This is vehicle-body coverage of the detector. A standing queue of passenger cars
        (length 5.0 m, minGap 2.5 m) saturates at 5.0 / 7.5 = 0.667, so it can never express a
        fully spilled-back link. Use `jam_ratio` for queue-storage tests.
        """
        return min(1.0, max(0.0, self.occupancy_pct / 100.0))

    @property
    def jam_ratio(self) -> float:
        """Spatial queue-storage ratio [0, 1]: SUMO `jamLengthMeters / detector length`."""
        if self.length_m <= 0.0:
            return 0.0
        return min(1.0, max(0.0, self.jam_length_m / self.length_m))


@dataclass(frozen=True)
class VehicleSnapshot:
    """Subscribed snapshot for an active vehicle in the simulation."""

    veh_id: str
    vtype_id: str
    road_id: str
    lane_id: str
    lane_pos_m: float
    speed_mps: float


@dataclass(frozen=True)
class EVSnapshot:
    """Subscribed telemetry snapshot for an active emergency vehicle (EV)."""

    ev_id: str
    vtype_id: str
    tier: CriticalityTier
    road_id: str
    lane_id: str
    lane_pos_m: float
    speed_mps: float
    next_tls: tuple[tuple[str, int, float, str], ...]


class SumoBackend:
    """Drop-in SUMO interface switching cleanly between `traci` and `libsumo`."""

    def __init__(self, use_libsumo: bool | None = None, gui: bool = False) -> None:
        env_flag = os.environ.get("USE_LIBSUMO", "").strip().lower() in {"1", "true", "yes"}
        resolved_libsumo = bool((use_libsumo if use_libsumo is not None else env_flag) and not gui)
        self.use_libsumo: bool = resolved_libsumo
        self.gui: bool = bool(gui)

        ensure_sumo_home()
        import traci.constants as tc

        if self.use_libsumo:
            import libsumo as conn  # type: ignore[import-untyped]
        else:
            import traci as conn  # type: ignore[import-untyped]
        # Restore SUMO_HOME in case importing libsumo pointed it to sumo_data
        ensure_sumo_home()

        self._conn: Any = conn
        self._tc: Any = tc
        self._started: bool = False
        self._has_stepped: bool = False
        self._active_e2_ids: list[str] = []
        self._active_edge_ids: set[str] = set()
        self._ev_tiers: dict[str, CriticalityTier] = {}
        self._e2_length_m: dict[str, float] = {}
        self._vtype_spacing_m: dict[str, float] = {}
        self._veh_vars: tuple[int, ...] = (
            int(tc.VAR_TYPE),
            int(tc.VAR_ROAD_ID),
            int(tc.VAR_LANE_ID),
            int(tc.VAR_LANEPOSITION),
            int(tc.VAR_SPEED),
        )
        self._e2_vars: tuple[int, ...] = (
            int(tc.JAM_LENGTH_VEHICLE),
            int(tc.LAST_STEP_VEHICLE_HALTING_NUMBER),
            int(tc.LAST_STEP_OCCUPANCY),
            int(tc.LAST_STEP_VEHICLE_NUMBER),
            int(tc.LAST_STEP_MEAN_SPEED),
            int(tc.JAM_LENGTH_METERS),
        )

    def start(self, cmd: Sequence[str], e2_ids: Sequence[str] = ()) -> None:
        """Start the SUMO backend process and subscribe E2 detectors."""
        if self._started:
            self.close()

        cmd_list: list[str] = [str(arg) for arg in cmd]
        self._conn.start(cmd_list)
        self._started = True
        self._has_stepped = False
        self._ev_tiers.clear()

        self._active_edge_ids = {str(eid) for eid in self._conn.edge.getIDList()}
        available_e2 = {str(det_id) for det_id in self._conn.lanearea.getIDList()}
        self._active_e2_ids = [str(det_id) for det_id in e2_ids if str(det_id) in available_e2]

        self._e2_length_m = {}
        for det_id in self._active_e2_ids:
            self._conn.lanearea.subscribe(det_id, list(self._e2_vars))
            self._e2_length_m[det_id] = float(self._conn.lanearea.getLength(det_id))

        # Subscribe any vehicles already inserted at t = 0
        for veh_id in self._conn.vehicle.getIDList():
            self._subscribe_vehicle(str(veh_id))

    def _subscribe_vehicle(self, veh_id: str) -> None:
        vid = str(veh_id)
        self._conn.vehicle.subscribe(vid, list(self._veh_vars))
        vtype = str(self._conn.vehicle.getTypeID(vid))
        if vtype in EV_VTYPE_IDS:
            raw_tier = str(self._conn.vehicle.getParameter(vid, "criticality_tier")).strip()
            if raw_tier == "2" or (not raw_tier and vtype == EV_TIER2_VTYPE_ID):
                self._ev_tiers[vid] = CriticalityTier.TIER_2_SECONDARY
            else:
                self._ev_tiers[vid] = CriticalityTier.TIER_1_LIFE_SAFETY

    def step(self) -> float:
        """Advance simulation by one tick and subscribe newly departed vehicles."""
        self._conn.simulationStep()
        self._has_stepped = True
        sim_time = float(self._conn.simulation.getTime())

        departed = [str(v) for v in self._conn.simulation.getDepartedIDList()]
        for vid in departed:
            self._subscribe_vehicle(vid)

        arrived = [str(v) for v in self._conn.simulation.getArrivedIDList()]
        for vid in arrived:
            self._ev_tiers.pop(vid, None)

        return sim_time

    def close(self) -> None:
        """Close the active SUMO session idempotently."""
        if not self._started:
            return
        try:
            self._conn.close()
        finally:
            self._started = False
            self._has_stepped = False
            self._ev_tiers.clear()
            ensure_sumo_home()

    def get_sim_time(self) -> float:
        return float(self._conn.simulation.getTime())

    def get_e2_readings(self) -> dict[str, E2Reading]:
        """Return latest subscribed readings across all E2 detectors."""
        readings: dict[str, E2Reading] = {}
        if not self._has_stepped:
            return readings
        raw = self._conn.lanearea.getAllSubscriptionResults()
        tc = self._tc
        if not raw:
            return readings

        for det_id, vals in raw.items():
            if not vals:
                continue
            did = str(det_id)
            readings[did] = E2Reading(
                det_id=did,
                jam_vehicles=int(vals.get(tc.JAM_LENGTH_VEHICLE, 0)),
                halting_vehicles=int(vals.get(tc.LAST_STEP_VEHICLE_HALTING_NUMBER, 0)),
                occupancy_pct=float(vals.get(tc.LAST_STEP_OCCUPANCY, 0.0)),
                vehicle_count=int(vals.get(tc.LAST_STEP_VEHICLE_NUMBER, 0)),
                mean_speed_mps=float(vals.get(tc.LAST_STEP_MEAN_SPEED, 0.0)),
                jam_length_m=float(vals.get(tc.JAM_LENGTH_METERS, 0.0)),
                length_m=self._e2_length_m.get(did, 0.0),
            )
        return readings

    def vtype_spacing_m(self, vtype_id: str) -> float:
        """Standstill queue spacing (length + minGap) of a vehicle type, cached per run."""
        key = str(vtype_id)
        if key not in self._vtype_spacing_m:
            self._vtype_spacing_m[key] = float(self._conn.vehicletype.getLength(key)) + float(
                self._conn.vehicletype.getMinGap(key)
            )
        return self._vtype_spacing_m[key]

    def get_vehicle_and_ev_snapshots(
        self,
    ) -> tuple[dict[str, VehicleSnapshot], dict[str, EVSnapshot]]:
        """Collect subscribed vehicle and emergency vehicle snapshots in one pass."""
        vehicles: dict[str, VehicleSnapshot] = {}
        evs: dict[str, EVSnapshot] = {}
        if not self._has_stepped:
            return vehicles, evs
        raw = self._conn.vehicle.getAllSubscriptionResults()
        tc = self._tc
        if not raw:
            return vehicles, evs

        for veh_id, vals in raw.items():
            if not vals:
                continue
            vid = str(veh_id)
            vtype = str(vals.get(tc.VAR_TYPE, PASSENGER_VTYPE_ID))
            road_id = str(vals.get(tc.VAR_ROAD_ID, ""))
            lane_id = str(vals.get(tc.VAR_LANE_ID, ""))
            lane_pos = float(vals.get(tc.VAR_LANEPOSITION, 0.0))
            speed = float(vals.get(tc.VAR_SPEED, 0.0))

            vehicles[vid] = VehicleSnapshot(
                veh_id=vid,
                vtype_id=vtype,
                road_id=road_id,
                lane_id=lane_id,
                lane_pos_m=lane_pos,
                speed_mps=speed,
            )

            if vtype in EV_VTYPE_IDS:
                raw_tls = self._conn.vehicle.getNextTLS(vid) or ()
                next_tls = tuple(
                    (str(item[0]), int(item[1]), float(item[2]), str(item[3]))
                    for item in raw_tls
                )
                tier = self._ev_tiers.get(
                    vid,
                    CriticalityTier.TIER_2_SECONDARY
                    if vtype == EV_TIER2_VTYPE_ID
                    else CriticalityTier.TIER_1_LIFE_SAFETY,
                )
                evs[vid] = EVSnapshot(
                    ev_id=vid,
                    vtype_id=vtype,
                    tier=tier,
                    road_id=road_id,
                    lane_id=lane_id,
                    lane_pos_m=lane_pos,
                    speed_mps=speed,
                    next_tls=next_tls,
                )

        return vehicles, evs

    def set_red_yellow_green_state(self, tls_id: str, state: str) -> None:
        self._conn.trafficlight.setRedYellowGreenState(str(tls_id), str(state))

    def get_red_yellow_green_state(self, tls_id: str) -> str:
        return str(self._conn.trafficlight.getRedYellowGreenState(str(tls_id)))

    def get_lane_halting_number(self, lane_id: str) -> int:
        return int(self._conn.lane.getLastStepHaltingNumber(str(lane_id)))

    def get_lane_vehicle_count(self, lane_id: str) -> int:
        return int(self._conn.lane.getLastStepVehicleNumber(str(lane_id)))

    def get_lane_vehicles(self, lane_id: str) -> list[str]:
        return [str(v) for v in self._conn.lane.getLastStepVehicleIDs(str(lane_id))]

    def change_lane(self, veh_id: str, lane_index: int, duration_s: float) -> None:
        self._conn.vehicle.changeLane(str(veh_id), int(lane_index), float(duration_s))

    def has_edge(self, edge_id: str) -> bool:
        return str(edge_id) in self._active_edge_ids

    def get_edge_persons(self, edge_id: str) -> list[str]:
        eid = str(edge_id)
        if eid not in self._active_edge_ids:
            return []
        return [str(p) for p in self._conn.edge.getLastStepPersonIDs(eid)]

    def get_person_next_edge(self, person_id: str) -> str:
        return str(self._conn.person.getNextEdge(str(person_id)))

    def get_person_speed(self, person_id: str) -> float:
        return float(self._conn.person.getSpeed(str(person_id)))

    def get_person_waiting_time(self, person_id: str) -> float:
        return float(self._conn.person.getWaitingTime(str(person_id)))
