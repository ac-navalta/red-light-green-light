"""Strict dataclass state schemas and enumerations for the GreenWave-RTOS kernel."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum


class CriticalityTier(IntEnum):
    """Mixed-criticality priority tier (lower integer = higher urgency)."""

    TIER_1_LIFE_SAFETY = 1
    TIER_2_SECONDARY = 2


class KernelMode(str, Enum):
    """Macro-mode operating state of the GreenWave-RTOS junction scheduler."""

    NORMAL_GREEDY = "NORMAL_GREEDY"
    PRE_FLUSH_IRQ = "PRE_FLUSH_IRQ"
    EV_PREEMPT_ISR = "EV_PREEMPT_ISR"
    DEBT_RECOVERY = "DEBT_RECOVERY"


class GuardState(str, Enum):
    """Sub-automaton state of the non-maskable ITE/NCHRP 812 SafetyGuard."""

    GREEN_PROTECTED = "GREEN_PROTECTED"
    GREEN_CLEARABLE = "GREEN_CLEARABLE"
    YELLOW_CHANGE = "YELLOW_CHANGE"
    ALL_RED_CLEARANCE = "ALL_RED_CLEARANCE"


class SignalIndication(str, Enum):
    """Physical traffic signal indication emitted to hardware / SUMO TLS."""

    GREEN = "GREEN"
    YELLOW = "YELLOW"
    ALL_RED = "ALL_RED"


@dataclass(frozen=True)
class KernelConfig:
    """Immutable configuration parameters for GreenWave-RTOS and its ablations."""

    # Pillar 1: HCM7 Saturation-Calibrated Lookahead & Downstream Spillback Gate
    veh_length_m: float = 5.0
    min_gap_m: float = 2.5
    discharge_speed_kin_mps: float = 6.0
    hcm_startup_lost_s: float = 2.0
    hcm_sat_flow_vphpl: float = 1900.0
    min_ev_speed_floor_mps: float = 2.0
    tau_v2x_s: float = 0.0
    latency_compensation: bool = True  # DD* += tau_V2X * EVS (Delta_comm); False = uncompensated
    spillback_occ_threshold: float = 0.75
    spillback_clear_threshold: float = 0.60
    spillback_lock_threshold: float = 0.90
    enable_spillback_gate: bool = True

    # Pillar 2: Non-Maskable ITE / NCHRP 812 Safety Context-Switch Guard
    g_min_s: float = 7.0
    t_reaction_s: float = 1.0
    decel_rate_mps2: float = 3.05
    gravity_mps2: float = 9.81
    yellow_min_s: float = 3.0
    yellow_max_s: float = 6.0
    all_red_min_s: float = 1.0
    all_red_max_s: float = 6.0
    default_intersection_width_m: float = 14.0

    # Pillar 4: Green-Time Debt Ledger (D_max > Delta_M_max / beta_min)
    d_max_s: float = 240.0
    beta: float = 1.0
    alpha_age: float = 1.0
    gamma_amortize: float = 1.0
    polling_quantum_s: float = 18.0


@dataclass(frozen=True)
class ApproachingEV:
    """Telemetry snapshot of an emergency vehicle approaching a junction."""

    ev_id: str
    route_id: int
    distance_to_stop_m: float
    speed_mps: float
    tier: CriticalityTier = CriticalityTier.TIER_1_LIFE_SAFETY
    downstream_junction_id: str | None = None


@dataclass(frozen=True)
class ApproachTelemetry:
    """Per-movement sensor state ingested at each kernel tick.

    Following Sun et al. (2024, PLOS ONE e0298417), base greedy loss is
    `M_r = cost_c - reward_r` (lower M_r = higher scheduling priority).
    If `cost_c` / `reward_r` are omitted, `from_counts` populates them from
    downstream congestion count and upstream queue count respectively.
    """

    route_id: int
    queued_vehicles: int
    cost_c: float
    reward_r: float
    downstream_occupancy: float = 0.0  # raw E2 body coverage (B5_SDTLP density pre-trigger)
    approach_speed_mps: float = 40.0 / 3.6
    approach_grade: float = 0.0
    # Pillar 3 spatial queue-storage ratio of the receiving link j+1: jamLengthMeters / detector
    # length (E2), or halted-vehicle standstill length / lane length on links without E2.
    downstream_jam_ratio: float = 0.0

    @classmethod
    def from_counts(
        cls,
        route_id: int,
        queued_vehicles: int,
        downstream_vehicles: float = 0.0,
        downstream_occupancy: float = 0.0,
        approach_speed_mps: float = 40.0 / 3.6,
        approach_grade: float = 0.0,
        downstream_jam_ratio: float = 0.0,
    ) -> ApproachTelemetry:
        """Construct ApproachTelemetry directly from physical upstream/downstream counts."""
        return cls(
            route_id=route_id,
            queued_vehicles=max(0, int(queued_vehicles)),
            cost_c=float(downstream_vehicles),
            reward_r=float(max(0, queued_vehicles)),
            downstream_occupancy=float(downstream_occupancy),
            approach_speed_mps=float(approach_speed_mps),
            approach_grade=float(approach_grade),
            downstream_jam_ratio=float(downstream_jam_ratio),
        )


@dataclass(frozen=True)
class LookaheadEnvelope:
    """Computed Pillar 1 lookahead envelope metrics for an approaching EV."""

    queued_vehicles: int
    q_len_m: float
    et_kin_s: float
    et_hcm_s: float
    et_star_s: float
    dd_star_m: float


@dataclass(frozen=True)
class EVInterruptRequest:
    """Active local preemption interrupt candidate emitted by Pillar 1."""

    ev_id: str
    route_id: int
    tier: CriticalityTier
    eta_stop_s: float
    dd_star_m: float
    distance_to_stop_m: float
    is_downstream_locked: bool


@dataclass(frozen=True)
class PreFlushRequest:
    """Upstream-to-downstream cascaded spillback pre-flush request."""

    source_junction_id: str
    target_junction_id: str
    congested_route_id: int
    downstream_occupancy: float
    source_ev_id: str
    tier: CriticalityTier


@dataclass(frozen=True)
class ArbiterDecision:
    """Output of the Pillar 3 Mixed-Criticality Multi-EV Interrupt Arbiter."""

    winner_irq: EVInterruptRequest | None
    bundled_routes: tuple[int, ...]
    successor_ev_ids: tuple[str, ...]
    priority_ceiling_yielded: bool = False


@dataclass(frozen=True)
class SafetyDecision:
    """Validated hardware phase decision emitted by the Pillar 2 SafetyGuard."""

    emitted_phase_id: int
    indication: SignalIndication
    guard_state: GuardState
    elapsed_green_s: float
    elapsed_yellow_s: float
    elapsed_all_red_s: float
    required_yellow_s: float
    required_all_red_s: float
    phase_switched: bool
    truncated_green_lost_s: float
    yellow_allred_check: bool
    safety_violations: int


@dataclass(frozen=True)
class KernelStepOutput:
    """Complete per-step decision & telemetry record for one signalized junction."""

    sim_time: float
    tls_id: str
    mode: KernelMode
    phase_id: int
    requested_phase_id: int
    selected_routes: tuple[int, ...]
    indication: SignalIndication
    elapsed_green: float
    irq_trigger_time: float | None
    ev_clear_time: float | None
    irq_latency: float
    d_k_max: float
    d_k_by_route: dict[int, float]
    m_k_eff_min: float
    m_k_eff_by_route: dict[int, float]
    t_settle: float | None
    yellow_allred_check: bool
    safety_violations: int
    cpu_exec_ms: float
    cascade_requests: tuple[PreFlushRequest, ...] = field(default_factory=tuple)
    active_ev_id: str | None = None
    successor_ev_ids: tuple[str, ...] = field(default_factory=tuple)
