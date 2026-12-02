"""Pillar 4: Green-Time Debt Ledger & Provable Finite Starvation Upper Bound."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

from src.kernel.schemas import ApproachTelemetry, KernelConfig


def theoretical_max_starvation_cycles(
    delta_m_max: float,
    d_0: float,
    beta: float,
    alpha_age: float = 1.0,
    q_avg_s: float = 18.0,
    d_max: float = 240.0,
) -> float:
    """Compute Theorem 1 worst-case skipped polling epochs m_max before guaranteed service.

    Formula:
        m_max <= ceil(max(0, Delta_M_max - beta * D_0) / (beta * alpha_age * Q_avg))

    Returns `math.inf` if `beta <= 0`, `alpha_age <= 0`, `q_avg_s <= 0`, or if
    `beta * d_max < delta_m_max` (debt ceiling saturates below the worst-case gap).
    """
    if delta_m_max <= 0.0:
        return 0
    if beta <= 0.0 or alpha_age <= 0.0 or q_avg_s <= 0.0:
        return math.inf
    if beta * d_max < delta_m_max:
        return math.inf

    numerator = max(0.0, float(delta_m_max) - float(beta) * float(d_0))
    if numerator <= 0.0:
        return 0
    denominator = float(beta) * float(alpha_age) * float(q_avg_s)
    return int(math.ceil((numerator - 1e-12) / denominator))


class DebtLedger:
    """Per-movement Green-Time Debt Register D_k(t) in [0, D_max]."""

    def __init__(
        self,
        route_ids: Sequence[int],
        config: KernelConfig | None = None,
    ) -> None:
        self.config: KernelConfig = config or KernelConfig()
        self._debt: dict[int, float] = {int(r): 0.0 for r in route_ids}

    @property
    def registers(self) -> dict[int, float]:
        """Return a shallow copy of current debt values D_k(t) per route."""
        return dict(self._debt)

    def max_debt(self) -> float:
        """Return max_k D_k(t) across all tracked movements."""
        return max(self._debt.values(), default=0.0)

    def total_debt(self) -> float:
        """Return sum_k D_k(t) across all tracked movements."""
        return sum(self._debt.values())

    def get_debt(self, route_id: int) -> float:
        """Return current debt D_k(t) for `route_id`."""
        return self._debt.get(int(route_id), 0.0)

    def set_debt(self, route_id: int, value: float) -> None:
        """Explicitly set D_k(t) clamped to [0, D_max] (used in analytical tests)."""
        r = int(route_id)
        if r not in self._debt:
            raise KeyError(f"Unknown route_id {r}")
        self._debt[r] = max(0.0, min(self.config.d_max_s, float(value)))

    def record_isr_truncation(
        self,
        truncated_routes: Sequence[int],
        lost_green_s: float,
    ) -> None:
        """Credit truncated phase movements: D_k <- min(D_max, D_k + delta_t_lost)."""
        if lost_green_s <= 0.0:
            return
        delta = float(lost_green_s)
        for r in truncated_routes:
            rid = int(r)
            if rid in self._debt:
                self._debt[rid] = min(self.config.d_max_s, self._debt[rid] + delta)

    def update_step(
        self,
        served_green_routes: Sequence[int],
        telemetry_by_route: Mapping[int, ApproachTelemetry],
        dt: float,
    ) -> None:
        """Apply served-green amortization and skipped-epoch aging over step `dt`.

        - If route `k` is actively receiving GREEN:
              D_k <- max(0, D_k - gamma * dt)
        - Else if route `k` is NOT green and holds waiting queue `q_k > 0`:
              D_k <- min(D_max, D_k + alpha_age * dt)
        """
        if dt <= 0.0:
            raise ValueError(f"dt must be positive; got {dt}")

        served_set = {int(r) for r in served_green_routes}
        for rid, current_d in list(self._debt.items()):
            if rid in served_set:
                self._debt[rid] = max(
                    0.0, current_d - self.config.gamma_amortize * float(dt)
                )
            else:
                tel = telemetry_by_route.get(rid)
                if tel is not None and tel.queued_vehicles > 0:
                    self._debt[rid] = min(
                        self.config.d_max_s,
                        current_d + self.config.alpha_age * float(dt),
                    )

    def compute_effective_losses(
        self,
        telemetry_by_route: Mapping[int, ApproachTelemetry],
    ) -> dict[int, float]:
        """Compute M_k_eff(t) = (C_k(t) - R_k(t)) - beta * D_k(t) for every route."""
        eff: dict[int, float] = {}
        beta = self.config.beta
        for rid, d_val in self._debt.items():
            tel = telemetry_by_route.get(rid)
            base_m = (tel.cost_c - tel.reward_r) if tel is not None else 0.0
            eff[rid] = base_m - (beta * d_val)
        return eff
