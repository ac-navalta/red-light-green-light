"""Per-step Kernel Telemetry CSV logger matching the research blueprint schema."""

from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

KERNEL_CSV_COLUMNS: tuple[str, ...] = (
    "sim_time",
    "tls_id",
    "mode",
    "irq_trigger_time",
    "ev_clear_time",
    "phase_id",
    "D_k",
    "M_k_eff",
    "elapsed_green",
    "yellow_allred_check",
    "safety_violations",
    "cpu_exec_ms",
)


@dataclass(frozen=True)
class KernelLogRow:
    """Single per-step per-junction telemetry record."""

    sim_time: float
    tls_id: str
    mode: str
    irq_trigger_time: float | None
    ev_clear_time: float | None
    phase_id: int
    d_k: float
    m_k_eff: float
    elapsed_green: float
    yellow_allred_check: bool
    safety_violations: int
    cpu_exec_ms: float

    def to_csv_row(self) -> list[str]:
        return [
            f"{self.sim_time:.2f}",
            str(self.tls_id),
            str(self.mode),
            "" if self.irq_trigger_time is None else f"{self.irq_trigger_time:.2f}",
            "" if self.ev_clear_time is None else f"{self.ev_clear_time:.2f}",
            str(int(self.phase_id)),
            f"{self.d_k:.4f}",
            f"{self.m_k_eff:.4f}",
            f"{self.elapsed_green:.3f}",
            "1" if self.yellow_allred_check else "0",
            str(int(self.safety_violations)),
            f"{self.cpu_exec_ms:.5f}",
        ]


class KernelTelemetryLogger:
    """Buffered CSV writer and summary aggregator for per-step kernel diagnostics."""

    def __init__(
        self,
        csv_path: Path | str,
        summary_path: Path | str | None = None,
        buffer_rows: int = 2000,
    ) -> None:
        self.csv_path = Path(csv_path)
        self.summary_path = Path(summary_path) if summary_path is not None else None
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self._buffer_limit = max(1, int(buffer_rows))
        self._buffer: list[list[str]] = []

        self._file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(list(KERNEL_CSV_COLUMNS))

        self.row_count: int = 0
        self._cpu_samples: list[float] = []
        self._max_d_k: float = 0.0
        self._max_safety_violations: int = 0
        self._all_yellow_allred_ok: bool = True
        self._mode_counts: dict[str, int] = {}
        self._ev_clear_times: set[float] = set()
        self._irq_trigger_times: set[float] = set()

    def log_row(self, row: KernelLogRow) -> None:
        self._buffer.append(row.to_csv_row())
        self.row_count += 1
        self._cpu_samples.append(float(row.cpu_exec_ms))
        if row.d_k > self._max_d_k:
            self._max_d_k = float(row.d_k)
        if row.safety_violations > self._max_safety_violations:
            self._max_safety_violations = int(row.safety_violations)
        if not row.yellow_allred_check:
            self._all_yellow_allred_ok = False
        self._mode_counts[row.mode] = self._mode_counts.get(row.mode, 0) + 1
        if row.ev_clear_time is not None:
            self._ev_clear_times.add(round(float(row.ev_clear_time), 2))
        if row.irq_trigger_time is not None:
            self._irq_trigger_times.add(round(float(row.irq_trigger_time), 2))

        if len(self._buffer) >= self._buffer_limit:
            self._writer.writerows(self._buffer)
            self._buffer.clear()

    def finalize(self, extra_summary: dict[str, Any] | None = None) -> dict[str, Any]:
        """Flush buffered CSV rows, close file, and optionally write summary JSON."""
        try:
            if self._buffer:
                self._writer.writerows(self._buffer)
                self._buffer.clear()
        finally:
            self._file.close()

        arr = np.asarray(self._cpu_samples, dtype=np.float64)
        mean_cpu = float(np.mean(arr)) if arr.size else 0.0
        p95_cpu = float(np.percentile(arr, 95)) if arr.size else 0.0
        p99_cpu = float(np.percentile(arr, 99)) if arr.size else 0.0
        max_cpu = float(np.max(arr)) if arr.size else 0.0

        summary: dict[str, Any] = {
            "csv_path": str(self.csv_path),
            "row_count": self.row_count,
            "mean_cpu_ms": round(mean_cpu, 5),
            "p95_cpu_ms": round(p95_cpu, 5),
            "p99_cpu_ms": round(p99_cpu, 5),
            "max_cpu_ms": round(max_cpu, 5),
            "max_d_k": round(self._max_d_k, 4),
            "total_safety_violations": self._max_safety_violations,
            "all_yellow_allred_ok": self._all_yellow_allred_ok,
            "mode_counts": dict(self._mode_counts),
            "irq_trigger_times": sorted(self._irq_trigger_times),
            "ev_clear_times": sorted(self._ev_clear_times),
        }
        if extra_summary:
            summary.update(extra_summary)

        if self.summary_path is not None:
            self.summary_path.parent.mkdir(parents=True, exist_ok=True)
            self.summary_path.write_text(
                json.dumps(summary, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
        return summary
