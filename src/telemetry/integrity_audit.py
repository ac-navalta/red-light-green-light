"""Automated integrity audit gate for GreenWave-RTOS simulation runs."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

from src.demand.vehicle_types import assert_no_bluelight_in_xml
from src.telemetry.kernel_logger import KERNEL_CSV_COLUMNS
from src.telemetry.xml_parser import parse_statistic_xml


@dataclass(frozen=True)
class AuditResult:
    """Structured pass/fail integrity summary for a completed benchmark run."""

    passed: bool
    collisions: int
    teleports_total: int
    safety_violations: int
    all_yellow_allred_ok: bool
    mean_cpu_ms: float
    p99_cpu_ms: float
    kernel_csv_rows: int
    errors: tuple[str, ...]
    warnings: tuple[str, ...] = ()


def audit_simulation_run(
    outputs: dict[str, Path],
    max_mean_cpu_ms: float = 10.0,
    allow_teleports: bool = False,
) -> AuditResult:
    """Verify bluelight-free routes, non-empty 5 XMLs + 12-col kernel CSV, 0 collisions & <10ms."""
    errors: list[str] = []
    warnings: list[str] = []

    if "rou_file" in outputs and Path(outputs["rou_file"]).exists():
        try:
            assert_no_bluelight_in_xml(Path(outputs["rou_file"]))
        except Exception as exc:
            errors.append(f"Construct validity check failed: {exc}")

    required_keys = ("tripinfo", "personinfo", "queue", "emission", "statistic", "kernel_csv")
    for key in required_keys:
        if key not in outputs:
            errors.append(f"Missing output key '{key}'")
            continue
        fpath = Path(outputs[key])
        if not fpath.exists() or fpath.stat().st_size <= 0:
            errors.append(f"Output '{key}' is missing or empty: {fpath}")

    collisions = -1
    teleports_total = -1
    if "statistic" in outputs and Path(outputs["statistic"]).exists():
        stat = parse_statistic_xml(outputs["statistic"])
        collisions = stat.collisions
        teleports_total = stat.teleports_total
        if collisions != 0:
            errors.append(f"Non-zero junction/simulation collisions detected: {collisions}")
        if teleports_total != 0:
            msg = f"Artificial SUMO teleports detected: {teleports_total}"
            if allow_teleports:
                warnings.append(msg)
            else:
                errors.append(msg)

    safety_violations = 0
    all_yar_ok = True
    cpu_values: list[float] = []
    row_count = 0

    kcsv_path = outputs.get("kernel_csv")
    if kcsv_path is not None and Path(kcsv_path).exists() and Path(kcsv_path).stat().st_size > 0:
        with Path(kcsv_path).open("r", newline="", encoding="utf-8") as fh:
            reader = csv.reader(fh)
            header = next(reader, None)
            if tuple(header or ()) != KERNEL_CSV_COLUMNS:
                errors.append(
                    f"Kernel CSV header mismatch: expected {KERNEL_CSV_COLUMNS}, got {header}"
                )
            for row in reader:
                if not row:
                    continue
                row_count += 1
                if row[9].strip() != "1":
                    all_yar_ok = False
                sv = int(row[10])
                if sv > safety_violations:
                    safety_violations = sv
                cpu_values.append(float(row[11]))

        if row_count == 0:
            errors.append("Kernel CSV contains 0 telemetry rows.")
        if safety_violations != 0:
            errors.append(f"Non-zero SafetyGuard violations logged: {safety_violations}")
        if not all_yar_ok:
            errors.append("One or more rows recorded yellow_allred_check == 0.")

    mean_cpu = sum(cpu_values) / len(cpu_values) if cpu_values else 0.0
    if cpu_values:
        sorted_cpu = sorted(cpu_values)
        p99_idx = min(len(sorted_cpu) - 1, int(0.99 * len(sorted_cpu)))
        p99_cpu = sorted_cpu[p99_idx]
    else:
        p99_cpu = 0.0

    if mean_cpu >= max_mean_cpu_ms:
        errors.append(
            f"Mean kernel decision latency {mean_cpu:.4f} ms exceeds <{max_mean_cpu_ms:.1f} ms limit."
        )

    return AuditResult(
        passed=(len(errors) == 0),
        collisions=collisions,
        teleports_total=teleports_total,
        safety_violations=safety_violations,
        all_yellow_allred_ok=all_yar_ok,
        mean_cpu_ms=round(mean_cpu, 5),
        p99_cpu_ms=round(p99_cpu, 5),
        kernel_csv_rows=row_count,
        errors=tuple(errors),
        warnings=tuple(warnings),
    )
