"""Streaming SUMO XML telemetry parsers with 600 s warm-up filtering & T_settle."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
import sumolib

from src.demand.testbed_registry import CorridorMeta, load_corridor_meta, resolve_testbed_paths
from src.demand.vehicle_types import EV_TIER1_VTYPE_ID, EV_TIER2_VTYPE_ID

EV_VTYPES: frozenset[str] = frozenset({EV_TIER1_VTYPE_ID, EV_TIER2_VTYPE_ID})


def _dist_stats(values: list[float]) -> dict[str, float]:
    """Compute Mean, SD, Median, IQR, and 95th percentile for a sample list."""
    if not values:
        return {
            "count": 0,
            "mean": 0.0,
            "sd": 0.0,
            "median": 0.0,
            "iqr": 0.0,
            "p95": 0.0,
            "max": 0.0,
        }
    arr = np.asarray(values, dtype=np.float64)
    q75, q25 = np.percentile(arr, [75.0, 25.0])
    return {
        "count": int(arr.size),
        "mean": round(float(np.mean(arr)), 4),
        "sd": round(float(np.std(arr, ddof=1)) if arr.size > 1 else 0.0, 4),
        "median": round(float(np.median(arr)), 4),
        "iqr": round(float(q75 - q25), 4),
        "p95": round(float(np.percentile(arr, 95.0)), 4),
        "max": round(float(np.max(arr)), 4),
    }


@dataclass(frozen=True)
class TripinfoMetrics:
    """Post-warmup EV, non-EV civilian, and HBEFA4 emission KPIs."""

    ev_count_total: int
    ev_completed_count: int
    ev_unfinished_count: int
    ev_duration_mean_s: float
    ev_duration_max_s: float
    ev_waiting_time_mean_s: float
    ev_time_loss_mean_s: float
    ev_waiting_count_mean: float
    ev_tier1_count: int
    ev_tier1_duration_mean_s: float
    ev_tier1_waiting_time_mean_s: float
    ev_tier2_count: int
    ev_tier2_duration_mean_s: float
    ev_tier2_waiting_time_mean_s: float
    civ_count_total: int
    civ_completed_count: int
    civ_unfinished_count: int
    civ_waiting_time_stats: dict[str, float]
    civ_duration_mean_s: float
    civ_time_loss_mean_s: float
    civ_throughput_vph: float
    co2_total_g: float
    co2_total_kg: float
    fuel_total_g: float
    fuel_total_kg: float


@dataclass(frozen=True)
class PersoninfoMetrics:
    """Post-warmup pedestrian delay and travel metrics from personinfo XML."""

    ped_count: int
    ped_waiting_time_stats: dict[str, float]
    ped_duration_mean_s: float


@dataclass(frozen=True)
class QueueMetrics:
    """Post-warmup lane queue, jam length, spillback rate, and time series."""

    sample_count: int
    max_jam_length_m: float
    arterial_max_jam_m: float
    cross_street_max_jam_m: float
    cross_street_mean_queue_m: float
    spillback_rate: float
    cross_street_series_m: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class EmissionFileMetrics:
    """Streaming audit of verbose emission-output XML (HBEFA4)."""

    file_size_bytes: int
    post_warmup_records: int
    sample_interval_co2_mg: float
    sample_interval_fuel_mg: float


@dataclass(frozen=True)
class StatisticMetrics:
    """Global simulation integrity and teleport counts from statistic XML."""

    collisions: int
    teleports_total: int
    teleports_jam: int
    teleports_yield: int
    teleports_wrong_lane: int
    vehicles_loaded: int
    vehicles_inserted: int
    vehicles_running: int
    vehicles_waiting: int
    persons_loaded: int
    persons_running: int
    persons_jammed: int


@dataclass(frozen=True)
class SettlingMetrics:
    """Post-preemption cross-street queue settling time (T_settle)."""

    t_settle_s: float
    baseline_cross_queue_m: float
    threshold_queue_m: float
    ev_clear_ref_s: float | None
    settled: bool


@dataclass(frozen=True)
class RunMetricsSummary:
    """Complete programmatic summary of one benchmark simulation run."""

    controller: str
    testbed: str
    seed: int
    warmup_s: float
    horizon_s: float
    tripinfo: TripinfoMetrics
    personinfo: PersoninfoMetrics
    queue: QueueMetrics
    emission_file: EmissionFileMetrics
    statistic: StatisticMetrics
    settling: SettlingMetrics
    kernel_summary: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        payload = asdict(self)
        # Keep serialized JSON compact by dropping raw per-5s queue pairs
        payload["queue"].pop("cross_street_series_m", None)
        return payload

    def save_json(self, path: Path | str) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n", encoding="utf-8")
        return out


def parse_tripinfo_xml(
    path: Path | str,
    warmup_s: float = 600.0,
    horizon_s: float = 4200.0,
) -> TripinfoMetrics:
    """Stream-parse `tripinfo.xml`, retaining unfinished trips & discarding `depart < warmup_s`."""
    xml_path = Path(path)
    ev_durations: list[float] = []
    ev_waits: list[float] = []
    ev_losses: list[float] = []
    ev_wait_counts: list[float] = []
    ev_completed = 0
    ev_unfinished = 0

    t1_durs: list[float] = []
    t1_waits: list[float] = []
    t2_durs: list[float] = []
    t2_waits: list[float] = []

    civ_durs: list[float] = []
    civ_waits: list[float] = []
    civ_losses: list[float] = []
    civ_completed = 0
    civ_unfinished = 0

    co2_mg_total = 0.0
    fuel_mg_total = 0.0

    for event, elem in ET.iterparse(str(xml_path), events=("end",)):
        if elem.tag != "tripinfo":
            continue

        depart = float(elem.attrib.get("depart", "-1.0"))
        if depart < warmup_s - 1e-9:
            elem.clear()
            continue

        arrival = float(elem.attrib.get("arrival", "-1.0"))
        finished = arrival >= 0.0
        raw_dur = float(elem.attrib.get("duration", "-1.0"))
        duration = raw_dur if (finished and raw_dur >= 0.0) else max(0.0, horizon_s - depart)
        wait_t = float(elem.attrib.get("waitingTime", "0.0"))
        wait_cnt = float(elem.attrib.get("waitingCount", "0"))
        time_loss = float(elem.attrib.get("timeLoss", "0.0"))
        vtype = elem.attrib.get("vType", "")
        vid = elem.attrib.get("id", "")

        em_el = elem.find("emissions")
        if em_el is not None:
            co2_mg_total += float(em_el.attrib.get("CO2_abs", "0.0"))
            fuel_mg_total += float(em_el.attrib.get("fuel_abs", "0.0"))

        if vtype in EV_VTYPES or vid.startswith("ev_"):
            ev_durations.append(duration)
            ev_waits.append(wait_t)
            ev_losses.append(time_loss)
            ev_wait_counts.append(wait_cnt)
            if finished:
                ev_completed += 1
            else:
                ev_unfinished += 1

            if vtype == EV_TIER2_VTYPE_ID or "tier2" in vid:
                t2_durs.append(duration)
                t2_waits.append(wait_t)
            else:
                t1_durs.append(duration)
                t1_waits.append(wait_t)
        else:
            civ_durs.append(duration)
            civ_waits.append(wait_t)
            civ_losses.append(time_loss)
            if finished:
                civ_completed += 1
            else:
                civ_unfinished += 1

        elem.clear()

    active_hours = max(1e-6, (horizon_s - warmup_s) / 3600.0)
    co2_g = co2_mg_total / 1000.0
    fuel_g = fuel_mg_total / 1000.0

    return TripinfoMetrics(
        ev_count_total=len(ev_durations),
        ev_completed_count=ev_completed,
        ev_unfinished_count=ev_unfinished,
        ev_duration_mean_s=round(float(np.mean(ev_durations)), 4) if ev_durations else 0.0,
        ev_duration_max_s=round(float(np.max(ev_durations)), 4) if ev_durations else 0.0,
        ev_waiting_time_mean_s=round(float(np.mean(ev_waits)), 4) if ev_waits else 0.0,
        ev_time_loss_mean_s=round(float(np.mean(ev_losses)), 4) if ev_losses else 0.0,
        ev_waiting_count_mean=round(float(np.mean(ev_wait_counts)), 4) if ev_wait_counts else 0.0,
        ev_tier1_count=len(t1_durs),
        ev_tier1_duration_mean_s=round(float(np.mean(t1_durs)), 4) if t1_durs else 0.0,
        ev_tier1_waiting_time_mean_s=round(float(np.mean(t1_waits)), 4) if t1_waits else 0.0,
        ev_tier2_count=len(t2_durs),
        ev_tier2_duration_mean_s=round(float(np.mean(t2_durs)), 4) if t2_durs else 0.0,
        ev_tier2_waiting_time_mean_s=round(float(np.mean(t2_waits)), 4) if t2_waits else 0.0,
        civ_count_total=len(civ_durs),
        civ_completed_count=civ_completed,
        civ_unfinished_count=civ_unfinished,
        civ_waiting_time_stats=_dist_stats(civ_waits),
        civ_duration_mean_s=round(float(np.mean(civ_durs)), 4) if civ_durs else 0.0,
        civ_time_loss_mean_s=round(float(np.mean(civ_losses)), 4) if civ_losses else 0.0,
        civ_throughput_vph=round(civ_completed / active_hours, 2),
        co2_total_g=round(co2_g, 3),
        co2_total_kg=round(co2_g / 1000.0, 4),
        fuel_total_g=round(fuel_g, 3),
        fuel_total_kg=round(fuel_g / 1000.0, 4),
    )


def parse_personinfo_xml(path: Path | str, warmup_s: float = 600.0) -> PersoninfoMetrics:
    """Stream-parse `personinfo.xml` discarding pedestrians with `depart < warmup_s`."""
    xml_path = Path(path)
    waits: list[float] = []
    durs: list[float] = []

    for _, elem in ET.iterparse(str(xml_path), events=("end",)):
        if elem.tag != "personinfo":
            continue
        depart = float(elem.attrib.get("depart", "-1.0"))
        if depart < warmup_s - 1e-9:
            elem.clear()
            continue

        waits.append(float(elem.attrib.get("waitingTime", "0.0")))
        durs.append(float(elem.attrib.get("duration", "0.0")))
        elem.clear()

    return PersoninfoMetrics(
        ped_count=len(waits),
        ped_waiting_time_stats=_dist_stats(waits),
        ped_duration_mean_s=round(float(np.mean(durs)), 4) if durs else 0.0,
    )


def parse_queue_xml(
    path: Path | str,
    meta: CorridorMeta | None = None,
    net: sumolib.net.Net | None = None,
    warmup_s: float = 600.0,
) -> QueueMetrics:
    """Stream-parse `queue.xml` separating arterial vs. cross-street jam metrics."""
    xml_path = Path(path)
    arterial_edges: set[str] = set()
    cross_lanes: set[str] = set()
    lane_lengths: dict[str, float] = {}

    if meta is not None:
        arterial_edges.update(meta.primary_ev_edges)
        arterial_edges.update(meta.reverse_ev_edges)
        for jmeta in meta.junctions.values():
            for lids in jmeta.route_to_lanes.values():
                for lid in lids:
                    if lid.startswith(":"):
                        continue
                    edge_id = lid.rsplit("_", 1)[0]
                    if edge_id not in arterial_edges:
                        cross_lanes.add(lid)

    if net is None and meta is not None:
        paths = resolve_testbed_paths(meta.testbed_id)
        if paths.net_file.exists():
            net = sumolib.net.readNet(str(paths.net_file))
    if net is not None:
        for edge in net.getEdges():
            if edge.getFunction() == "":
                for lane in edge.getLanes():
                    lane_lengths[lane.getID()] = float(lane.getLength())

    max_jam = 0.0
    art_max_jam = 0.0
    cross_max_jam = 0.0
    spill_samples = 0
    total_lane_samples = 0
    cross_series: list[tuple[float, float]] = []

    for _, elem in ET.iterparse(str(xml_path), events=("end",)):
        if elem.tag != "data":
            continue
        t_step = float(elem.attrib.get("timestep", "-1.0"))
        if t_step < warmup_s - 1e-9:
            elem.clear()
            continue

        lanes_el = elem.find("lanes")
        step_cross_total_m = 0.0
        if lanes_el is not None:
            for lane_el in lanes_el.findall("lane"):
                lid = lane_el.attrib.get("id", "")
                q_len = float(lane_el.attrib.get("queueing_length", "0.0"))
                if q_len > max_jam:
                    max_jam = q_len

                edge_id = lid.rsplit("_", 1)[0]
                if edge_id in arterial_edges:
                    if q_len > art_max_jam:
                        art_max_jam = q_len
                elif (not cross_lanes) or (lid in cross_lanes):
                    step_cross_total_m += q_len
                    if q_len > cross_max_jam:
                        cross_max_jam = q_len

                total_lane_samples += 1
                llen = lane_lengths.get(lid, 250.0)
                if llen > 1.0 and q_len >= 0.85 * llen:
                    spill_samples += 1

        cross_series.append((t_step, round(step_cross_total_m, 3)))
        elem.clear()

    cross_vals = [val for _, val in cross_series]
    return QueueMetrics(
        sample_count=len(cross_series),
        max_jam_length_m=round(max_jam, 3),
        arterial_max_jam_m=round(art_max_jam, 3),
        cross_street_max_jam_m=round(cross_max_jam, 3),
        cross_street_mean_queue_m=round(float(np.mean(cross_vals)), 3) if cross_vals else 0.0,
        spillback_rate=round(spill_samples / total_lane_samples, 6) if total_lane_samples else 0.0,
        cross_street_series_m=tuple(cross_series),
    )


def parse_emission_xml(
    path: Path | str,
    warmup_s: float = 600.0,
) -> EmissionFileMetrics:
    """Streaming audit of SUMO's periodic `.emission.xml` file."""
    xml_path = Path(path)
    file_size = xml_path.stat().st_size if xml_path.exists() else 0
    post_records = 0
    co2_sum = 0.0
    fuel_sum = 0.0
    in_active_window = False

    for event, elem in ET.iterparse(str(xml_path), events=("start", "end")):
        if event == "start" and elem.tag == "timestep":
            t_val = float(elem.attrib.get("time", "-1.0"))
            in_active_window = t_val >= warmup_s - 1e-9
        elif event == "end":
            if elem.tag == "vehicle":
                if in_active_window:
                    post_records += 1
                    co2_sum += float(elem.attrib.get("CO2", "0.0"))
                    fuel_sum += float(elem.attrib.get("fuel", "0.0"))
                elem.clear()
            elif elem.tag == "timestep":
                in_active_window = False
                elem.clear()

    return EmissionFileMetrics(
        file_size_bytes=int(file_size),
        post_warmup_records=post_records,
        sample_interval_co2_mg=round(co2_sum, 3),
        sample_interval_fuel_mg=round(fuel_sum, 3),
    )


def cleanup_verbose_emission_xml(path: Path | str) -> int:
    """Optionally delete bulky per-step `.emission.xml` after HBEFA4 metrics extraction."""
    xml_path = Path(path)
    if not xml_path.exists():
        return 0
    freed = xml_path.stat().st_size
    xml_path.unlink()
    return int(freed)


def parse_statistic_xml(path: Path | str) -> StatisticMetrics:
    """Parse SUMO `--statistic-output` XML summary."""
    root = ET.parse(str(Path(path))).getroot()
    veh_el = root.find("vehicles")
    tel_el = root.find("teleports")
    saf_el = root.find("safety")
    ped_el = root.find("persons")

    return StatisticMetrics(
        collisions=int(saf_el.attrib.get("collisions", "0")) if saf_el is not None else 0,
        teleports_total=int(tel_el.attrib.get("total", "0")) if tel_el is not None else 0,
        teleports_jam=int(tel_el.attrib.get("jam", "0")) if tel_el is not None else 0,
        teleports_yield=int(tel_el.attrib.get("yield", "0")) if tel_el is not None else 0,
        teleports_wrong_lane=int(tel_el.attrib.get("wrongLane", "0")) if tel_el is not None else 0,
        vehicles_loaded=int(veh_el.attrib.get("loaded", "0")) if veh_el is not None else 0,
        vehicles_inserted=int(veh_el.attrib.get("inserted", "0")) if veh_el is not None else 0,
        vehicles_running=int(veh_el.attrib.get("running", "0")) if veh_el is not None else 0,
        vehicles_waiting=int(veh_el.attrib.get("waiting", "0")) if veh_el is not None else 0,
        persons_loaded=int(ped_el.attrib.get("loaded", "0")) if ped_el is not None else 0,
        persons_running=int(ped_el.attrib.get("running", "0")) if ped_el is not None else 0,
        persons_jammed=int(ped_el.attrib.get("jammed", "0")) if ped_el is not None else 0,
    )


def compute_t_settle(
    cross_street_series_m: Sequence[tuple[float, float]],
    ev_clear_times: Sequence[float],
    baseline_cross_queue_m: float | None = None,
    irq_trigger_times: Sequence[float] = (),
    warmup_s: float = 600.0,
    horizon_s: float = 4200.0,
) -> SettlingMetrics:
    """Compute post-EV cross-street queue settling time T_settle within +5% baseline band.

    If `baseline_cross_queue_m` (from paired B1_FT) is not provided, estimates steady state
    from post-warmup pre-IRQ samples `[warmup_s, min(irq_trigger_times))`. Requires two
    consecutive queue samples (`10 s`) within `max(1.05 * baseline, baseline + 5.0)`.
    """
    post_clear = [float(t) for t in ev_clear_times if float(t) >= warmup_s - 1e-9]
    if not post_clear or not cross_street_series_m:
        base = (
            float(baseline_cross_queue_m)
            if baseline_cross_queue_m is not None
            else (float(np.mean([v for _, v in cross_street_series_m])) if cross_street_series_m else 0.0)
        )
        return SettlingMetrics(
            t_settle_s=0.0,
            baseline_cross_queue_m=round(base, 3),
            threshold_queue_m=round(max(1.05 * base, base + 5.0), 3),
            ev_clear_ref_s=None,
            settled=True,
        )

    if baseline_cross_queue_m is not None:
        base_m = float(baseline_cross_queue_m)
    else:
        first_irq = min((float(t) for t in irq_trigger_times if float(t) >= warmup_s), default=post_clear[0])
        pre_vals = [q for t, q in cross_street_series_m if warmup_s <= t < first_irq]
        if not pre_vals:
            pre_vals = [q for _, q in cross_street_series_m]
        base_m = float(np.mean(pre_vals)) if pre_vals else 0.0

    # 1-vehicle tolerance floor (5.0 m) handles near-zero queues under under-saturated V/C=0.40
    threshold_m = max(1.05 * base_m, base_m + 5.0)
    t_clear_ref = max(post_clear)

    after_clear = [(t, q) for t, q in cross_street_series_m if t >= t_clear_ref - 1e-9]
    consecutive_ok = 0
    first_ok_t: float | None = None
    for t_val, q_val in after_clear:
        if q_val <= threshold_m + 1e-9:
            if consecutive_ok == 0:
                first_ok_t = t_val
            consecutive_ok += 1
            if consecutive_ok >= 2 and first_ok_t is not None:
                return SettlingMetrics(
                    t_settle_s=round(max(0.0, first_ok_t - t_clear_ref), 3),
                    baseline_cross_queue_m=round(base_m, 3),
                    threshold_queue_m=round(threshold_m, 3),
                    ev_clear_ref_s=round(t_clear_ref, 3),
                    settled=True,
                )
        else:
            consecutive_ok = 0
            first_ok_t = None

    # Right-censored at horizon if queue never recovered before end of run
    return SettlingMetrics(
        t_settle_s=round(max(0.0, horizon_s - t_clear_ref), 3),
        baseline_cross_queue_m=round(base_m, 3),
        threshold_queue_m=round(threshold_m, 3),
        ev_clear_ref_s=round(t_clear_ref, 3),
        settled=False,
    )


def extract_run_metrics(
    controller: str,
    testbed: str,
    seed: int,
    outputs: dict[str, Path],
    kernel_summary: dict[str, Any] | None = None,
    baseline_cross_queue_m: float | None = None,
    warmup_s: float = 600.0,
    horizon_s: float = 4200.0,
    cleanup_emission_xml: bool = False,
) -> RunMetricsSummary:
    """Run all XML parsers, compute T_settle, and combine with kernel summary metrics."""
    meta = load_corridor_meta(testbed)
    paths = resolve_testbed_paths(meta.testbed_id)
    net = sumolib.net.readNet(str(paths.net_file))

    k_sum = kernel_summary
    if k_sum is None and "kernel_summary" in outputs and Path(outputs["kernel_summary"]).exists():
        k_sum = json.loads(Path(outputs["kernel_summary"]).read_text(encoding="utf-8"))
    k_sum = k_sum or {}

    tripinfo_m = parse_tripinfo_xml(outputs["tripinfo"], warmup_s=warmup_s, horizon_s=horizon_s)
    personinfo_m = parse_personinfo_xml(outputs["personinfo"], warmup_s=warmup_s)
    queue_m = parse_queue_xml(outputs["queue"], meta=meta, net=net, warmup_s=warmup_s)
    emission_m = parse_emission_xml(outputs["emission"], warmup_s=warmup_s)
    stat_m = parse_statistic_xml(outputs["statistic"])

    settling_m = compute_t_settle(
        cross_street_series_m=queue_m.cross_street_series_m,
        ev_clear_times=k_sum.get("ev_clear_times", ()),
        baseline_cross_queue_m=baseline_cross_queue_m,
        irq_trigger_times=k_sum.get("irq_trigger_times", ()),
        warmup_s=warmup_s,
        horizon_s=horizon_s,
    )

    if cleanup_emission_xml:
        cleanup_verbose_emission_xml(outputs["emission"])

    return RunMetricsSummary(
        controller=controller,
        testbed=meta.testbed_id,
        seed=int(seed),
        warmup_s=float(warmup_s),
        horizon_s=float(horizon_s),
        tripinfo=tripinfo_m,
        personinfo=personinfo_m,
        queue=queue_m,
        emission_file=emission_m,
        statistic=stat_m,
        settling=settling_m,
        kernel_summary=k_sum,
    )
