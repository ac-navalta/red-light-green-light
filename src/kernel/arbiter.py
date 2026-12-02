"""Pillar 3: Mixed-Criticality Multi-EV Interrupt Arbiter."""

from __future__ import annotations

from collections.abc import Sequence

from src.kernel.schemas import ArbiterDecision, EVInterruptRequest


class MixedCriticalityArbiter:
    """Deterministic 3-key conflict arbiter for simultaneous competing EV interrupts.

    Keys:
        1. Criticality Tier (TIER_1_LIFE_SAFETY = 1 < TIER_2_SECONDARY = 2).
        2. Earliest Deadline First (ETA to stop-line `eta_stop_s`).
        3. Non-Blocking Priority Ceiling (yield momentarily if winner's downstream
           link is gridlocked while an unblocked EV interrupt or flush can run).

    Preempted secondary EVs are persisted in `successor_ev_ids` so they execute as
    immediate back-to-back successor ISRs rather than being demoted to normal polling.
    """

    def __init__(self) -> None:
        self._locked_successor_ids: list[str] = []

    @property
    def locked_successor_ids(self) -> tuple[str, ...]:
        """Return currently queued successor EV IDs waiting for immediate post-ISR service."""
        return tuple(self._locked_successor_ids)

    def resolve(
        self,
        local_irqs: Sequence[EVInterruptRequest],
        compatibility_matrix: Sequence[Sequence[int]],
    ) -> ArbiterDecision:
        """Execute Algorithm 2 (`MixedCriticality_EV_Arbiter`) in O(K log K + K*P)."""
        if not local_irqs:
            self._locked_successor_ids = []
            return ArbiterDecision(
                winner_irq=None,
                bundled_routes=(),
                successor_ev_ids=(),
                priority_ceiling_yielded=False,
            )

        # Sort all active requests strictly by (Tier ASC, ETA ASC, ev_id ASC)
        sorted_all = sorted(
            local_irqs,
            key=lambda req: (int(req.tier), float(req.eta_stop_s), req.ev_id),
        )

        unblocked = [req for req in sorted_all if not req.is_downstream_locked]
        priority_ceiling_yielded = False

        if unblocked:
            if sorted_all[0].is_downstream_locked:
                priority_ceiling_yielded = True
            ordered_candidates = unblocked + [
                req for req in sorted_all if req.is_downstream_locked
            ]
        else:
            # All candidates face downstream lock; serve highest-priority EV while j+1 flushes
            ordered_candidates = sorted_all

        winner = ordered_candidates[0]
        bundled_routes: list[int] = [winner.route_id]

        # Co-schedule any compatible EV movements (non-conflicting green clique)
        for req in ordered_candidates[1:]:
            if req.route_id in bundled_routes:
                continue
            if not req.is_downstream_locked or not unblocked:
                if all(
                    compatibility_matrix[u][req.route_id] == 1 for u in bundled_routes
                ):
                    bundled_routes.append(req.route_id)

        bundled_set = set(bundled_routes)
        # Persist all unserved EVs in priority order as immediate successor ISRs
        successor_ids: list[str] = [
            req.ev_id for req in sorted_all if req.route_id not in bundled_set
        ]
        self._locked_successor_ids = successor_ids

        return ArbiterDecision(
            winner_irq=winner,
            bundled_routes=tuple(bundled_routes),
            successor_ev_ids=tuple(successor_ids),
            priority_ceiling_yielded=priority_ceiling_yielded,
        )
