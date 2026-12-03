"""Pillar 1: HCM7 Saturation-Calibrated Lookahead IRQ & Downstream Spillback Gate."""

from __future__ import annotations

from collections.abc import Collection, Mapping, Sequence

from src.kernel.schemas import (
    ApproachingEV,
    ApproachTelemetry,
    EVInterruptRequest,
    KernelConfig,
    LookaheadEnvelope,
    PreFlushRequest,
)


def compute_queue_length_m(queued_vehicles: int, config: KernelConfig | None = None) -> float:
    """Compute physical standing queue length Q_len = max(0, C*L + max(0, C-1)*MG)."""
    cfg = config or KernelConfig()
    c = max(0, int(queued_vehicles))
    if c == 0:
        return 0.0
    return float(c * cfg.veh_length_m + max(0, c - 1) * cfg.min_gap_m)


def compute_lookahead_envelope(
    queued_vehicles: int,
    ev_speed_mps: float,
    r_cs_s: float,
    tau_v2x_s: float | None = None,
    config: KernelConfig | None = None,
) -> LookaheadEnvelope:
    """Compute HCM7 saturation-calibrated vs. kinematic lookahead envelope.

    Equations (Blueprint Section 2.1):
        Q_len  = max(0, C * L + max(0, C - 1) * MG)
        ET_kin = (Q_len / S) + r_cs                if C > 0 else r_cs
        ET_HCM = (l_1 + C * (3600 / s_0) + r_cs)   if C > 0 else r_cs
        ET*    = max(ET_kin, ET_HCM)
        DD*    = ET* * EVS + tau_V2X * EVS
    """
    cfg = config or KernelConfig()
    if ev_speed_mps < 0.0:
        raise ValueError(f"ev_speed_mps must be non-negative; got {ev_speed_mps}")
    if r_cs_s < 0.0:
        raise ValueError(f"r_cs_s must be non-negative; got {r_cs_s}")

    c = max(0, int(queued_vehicles))
    tau = cfg.tau_v2x_s if tau_v2x_s is None else float(tau_v2x_s)
    if tau < 0.0:
        raise ValueError(f"tau_v2x_s must be non-negative; got {tau}")

    q_len_m = compute_queue_length_m(c, cfg)
    if c > 0:
        et_kin_s = (q_len_m / cfg.discharge_speed_kin_mps) + r_cs_s
        h_s = 3600.0 / cfg.hcm_sat_flow_vphpl
        et_hcm_s = cfg.hcm_startup_lost_s + (c * h_s) + r_cs_s
    else:
        et_kin_s = float(r_cs_s)
        et_hcm_s = float(r_cs_s)

    et_star_s = max(et_kin_s, et_hcm_s)
    dd_star_m = (et_star_s * ev_speed_mps) + (tau * ev_speed_mps)

    return LookaheadEnvelope(
        queued_vehicles=c,
        q_len_m=q_len_m,
        et_kin_s=et_kin_s,
        et_hcm_s=et_hcm_s,
        et_star_s=et_star_s,
        dd_star_m=dd_star_m,
    )


def evaluate_lookahead_and_spillback(
    junction_id: str,
    approaching_evs: Sequence[ApproachingEV],
    telemetry_by_route: Mapping[int, ApproachTelemetry],
    r_cs_s: float,
    downstream_flushing_route_by_junction: Mapping[tuple[str, int], int] | None = None,
    config: KernelConfig | None = None,
    latched_ev_ids: Collection[str] = (),
) -> tuple[list[EVInterruptRequest], list[PreFlushRequest]]:
    """Run Algorithm 1 (`Lookahead_Spillback_Monitor`) for all approaching EVs.

    An EV raises a local IRQ when `d_stop <= DD*` (edge trigger). EVs listed in
    `latched_ev_ids` have already triggered at this junction and keep their IRQ
    asserted while `d_stop >= 0` even if `DD*` later shrinks (e.g., when the queue
    ahead of the EV starts discharging and the E2 jam count drops to zero). The IRQ
    is released only once the EV clears the stop line (formal spec FSM:
    `EV_PREEMPT_ISR -> DEBT_RECOVERY / NORMAL_GREEDY : All EVs cleared stop-line`).

    Returns:
        local_irqs: Triggered or latched EV interrupt requests at `junction_id`.
        cascade_requests: Downstream pre-flush IRQ requests when `occ_{j+1} >= theta_spill`.
    """
    cfg = config or KernelConfig()
    latched = frozenset(latched_ev_ids)
    local_irqs: list[EVInterruptRequest] = []
    cascade_by_target: dict[tuple[str, int], PreFlushRequest] = {}

    for ev in approaching_evs:
        if ev.distance_to_stop_m < 0.0:
            # EV has already crossed the stop-line.
            continue

        route_tel = telemetry_by_route.get(ev.route_id)
        queued_c = route_tel.queued_vehicles if route_tel is not None else 0
        # Pillar 3 gate signal: spatial jam ratio of receiving link j+1 (not raw E2 occupancy,
        # which saturates at L / (L + MG) = 0.667 for a standing passenger-car queue).
        down_occ = route_tel.downstream_jam_ratio if route_tel is not None else 0.0

        v_eff = max(float(ev.speed_mps), cfg.min_ev_speed_floor_mps)
        envelope = compute_lookahead_envelope(
            queued_vehicles=queued_c,
            ev_speed_mps=v_eff,
            r_cs_s=r_cs_s,
            # Delta_comm = tau_V2X * EVS latency compensation (0 when uncompensated, M4 RQ4 sweep)
            tau_v2x_s=cfg.tau_v2x_s if cfg.latency_compensation else 0.0,
            config=cfg,
        )

        if ev.distance_to_stop_m <= envelope.dd_star_m + 1e-9 or ev.ev_id in latched:
            eta_stop_s = ev.distance_to_stop_m / v_eff
            is_locked = bool(
                cfg.enable_spillback_gate and down_occ >= cfg.spillback_lock_threshold - 1e-9
            )
            local_irqs.append(
                EVInterruptRequest(
                    ev_id=ev.ev_id,
                    route_id=ev.route_id,
                    tier=ev.tier,
                    eta_stop_s=eta_stop_s,
                    dd_star_m=envelope.dd_star_m,
                    distance_to_stop_m=ev.distance_to_stop_m,
                    is_downstream_locked=is_locked,
                )
            )

            if (
                cfg.enable_spillback_gate
                and ev.downstream_junction_id is not None
                and down_occ >= cfg.spillback_occ_threshold - 1e-9
            ):
                target_route = ev.route_id
                if downstream_flushing_route_by_junction is not None:
                    target_route = downstream_flushing_route_by_junction.get(
                        (ev.downstream_junction_id, ev.route_id),
                        ev.route_id,
                    )
                key = (ev.downstream_junction_id, target_route)
                existing = cascade_by_target.get(key)
                if existing is None or (
                    ev.tier < existing.tier
                    or (ev.tier == existing.tier and down_occ > existing.downstream_occupancy)
                ):
                    cascade_by_target[key] = PreFlushRequest(
                        source_junction_id=junction_id,
                        target_junction_id=ev.downstream_junction_id,
                        congested_route_id=target_route,
                        downstream_occupancy=down_occ,
                        source_ev_id=ev.ev_id,
                        tier=ev.tier,
                    )

    return local_irqs, list(cascade_by_target.values())
