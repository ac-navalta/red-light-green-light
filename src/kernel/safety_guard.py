"""Pillar 2: Non-Maskable ITE / NCHRP 812 Safety Context-Switch Guard."""

from __future__ import annotations

from src.kernel.schemas import GuardState, KernelConfig, SafetyDecision, SignalIndication

_EPS: float = 1e-9


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def compute_yellow_interval(
    approach_speed_mps: float,
    grade_decimal: float = 0.0,
    config: KernelConfig | None = None,
) -> float:
    """Compute grade-adjusted ITE kinematic Yellow interval in [3.0, 6.0] seconds.

    Formula:
        Y = clamp(t_r + v / (2 * (a + g * grade)), 3.0, 6.0)
    where negative `grade_decimal` denotes a downhill approach (e.g., -0.05 for -5%).
    """
    cfg = config or KernelConfig()
    v = max(0.0, float(approach_speed_mps))
    effective_decel = max(0.5, cfg.decel_rate_mps2 + cfg.gravity_mps2 * float(grade_decimal))
    raw_yellow = cfg.t_reaction_s + (v / (2.0 * effective_decel))
    return _clamp(raw_yellow, cfg.yellow_min_s, cfg.yellow_max_s)


def compute_all_red_interval(
    approach_speed_mps: float,
    intersection_width_m: float | None = None,
    config: KernelConfig | None = None,
) -> float:
    """Compute ITE kinematic All-Red clearance interval in [1.0, 6.0] seconds.

    Formula:
        AR = clamp((W + L_veh) / v, 1.0, 6.0)
    """
    cfg = config or KernelConfig()
    width_m = (
        cfg.default_intersection_width_m
        if intersection_width_m is None
        else float(intersection_width_m)
    )
    v = max(1.0, float(approach_speed_mps))
    raw_ar = (width_m + cfg.veh_length_m) / v
    return _clamp(raw_ar, cfg.all_red_min_s, cfg.all_red_max_s)


class SafetyGuard:
    """Stateful non-maskable safety guard enforcing G_min, ped clearance, Y, and AR.

    All 8 benchmarked controllers route phase requests through this class so that
    no controller (including emergency preemption ISRs) can ever shorten minimum
    green, interrupt pedestrian clearance, or skip yellow/all-red clearance.
    """

    def __init__(
        self,
        initial_phase_id: int = 0,
        config: KernelConfig | None = None,
        initial_elapsed_green_s: float = 0.0,
        enable_commit_retarget: bool = True,
    ) -> None:
        self.config: KernelConfig = config or KernelConfig()
        # R2 commit-point retargeting (see `step`). True reproduces m5-complete; False commits the
        # phase latched when the clearance began. Clearance intervals are identical in both modes.
        self.enable_commit_retarget: bool = bool(enable_commit_retarget)
        self.r2_retargets: int = 0  # times R2 changed the committed phase in this run
        self.active_phase_id: int = int(initial_phase_id)
        self.latched_target_phase_id: int = int(initial_phase_id)
        self.guard_state: GuardState = (
            GuardState.GREEN_CLEARABLE
            if initial_elapsed_green_s >= self.config.g_min_s - _EPS
            else GuardState.GREEN_PROTECTED
        )
        self.elapsed_green_s: float = max(0.0, float(initial_elapsed_green_s))
        self.elapsed_yellow_s: float = 0.0
        self.elapsed_all_red_s: float = 0.0
        self.required_yellow_s: float = self.config.yellow_min_s
        self.required_all_red_s: float = self.config.all_red_min_s
        self.safety_violations: int = 0

    def worst_case_clearance_overhead_s(
        self,
        approach_speed_mps: float = 40.0 / 3.6,
        approach_grade: float = 0.0,
        intersection_width_m: float | None = None,
    ) -> float:
        """Return r_cs = Y + AR for lookahead envelope calculation."""
        y_s = compute_yellow_interval(approach_speed_mps, approach_grade, self.config)
        ar_s = compute_all_red_interval(approach_speed_mps, intersection_width_m, self.config)
        return y_s + ar_s

    def step(
        self,
        requested_phase_id: int,
        dt: float,
        ped_clearance_active: bool = False,
        approach_speed_mps: float = 40.0 / 3.6,
        approach_grade: float = 0.0,
        intersection_width_m: float | None = None,
        is_preemptive_isr: bool = False,
    ) -> SafetyDecision:
        """Advance the non-maskable safety guard by one discrete step `dt` (seconds)."""
        if dt <= 0.0:
            raise ValueError(f"Step duration dt must be strictly positive; got {dt}")

        req_phase = int(requested_phase_id)
        truncated_lost_s = 0.0

        # Case 1: Currently displaying GREEN on `active_phase_id`
        if self.guard_state in (GuardState.GREEN_PROTECTED, GuardState.GREEN_CLEARABLE):
            can_terminate = (
                self.elapsed_green_s >= self.config.g_min_s - _EPS
                and not ped_clearance_active
            )

            if req_phase == self.active_phase_id or not can_terminate:
                # Hold GREEN for this full tick [t, t + dt)
                self.elapsed_green_s += dt
                next_can_terminate = (
                    self.elapsed_green_s >= self.config.g_min_s - _EPS
                    and not ped_clearance_active
                )
                self.guard_state = (
                    GuardState.GREEN_CLEARABLE
                    if next_can_terminate
                    else GuardState.GREEN_PROTECTED
                )
                return SafetyDecision(
                    emitted_phase_id=self.active_phase_id,
                    indication=SignalIndication.GREEN,
                    guard_state=self.guard_state,
                    elapsed_green_s=self.elapsed_green_s,
                    elapsed_yellow_s=0.0,
                    elapsed_all_red_s=0.0,
                    required_yellow_s=self.required_yellow_s,
                    required_all_red_s=self.required_all_red_s,
                    phase_switched=False,
                    truncated_green_lost_s=0.0,
                    yellow_allred_check=True,
                    safety_violations=self.safety_violations,
                )

            # Initiate non-maskable clearance transition away from `active_phase_id`
            if is_preemptive_isr and self.elapsed_green_s < self.config.polling_quantum_s:
                truncated_lost_s = max(
                    0.0, self.config.polling_quantum_s - self.elapsed_green_s
                )

            self.latched_target_phase_id = req_phase
            self.required_yellow_s = compute_yellow_interval(
                approach_speed_mps, approach_grade, self.config
            )
            self.required_all_red_s = compute_all_red_interval(
                approach_speed_mps, intersection_width_m, self.config
            )
            self.guard_state = GuardState.YELLOW_CHANGE
            # Display YELLOW throughout [t, t + dt)
            self.elapsed_yellow_s = dt
            self.elapsed_all_red_s = 0.0
            return SafetyDecision(
                emitted_phase_id=self.active_phase_id,
                indication=SignalIndication.YELLOW,
                guard_state=self.guard_state,
                elapsed_green_s=self.elapsed_green_s,
                elapsed_yellow_s=self.elapsed_yellow_s,
                elapsed_all_red_s=0.0,
                required_yellow_s=self.required_yellow_s,
                required_all_red_s=self.required_all_red_s,
                phase_switched=False,
                truncated_green_lost_s=truncated_lost_s,
                yellow_allred_check=True,
                safety_violations=self.safety_violations,
            )

        # Case 2: Currently displaying YELLOW clearance
        if self.guard_state == GuardState.YELLOW_CHANGE:
            if self.elapsed_yellow_s < self.required_yellow_s - _EPS:
                self.elapsed_yellow_s += dt
                return SafetyDecision(
                    emitted_phase_id=self.active_phase_id,
                    indication=SignalIndication.YELLOW,
                    guard_state=self.guard_state,
                    elapsed_green_s=self.elapsed_green_s,
                    elapsed_yellow_s=self.elapsed_yellow_s,
                    elapsed_all_red_s=0.0,
                    required_yellow_s=self.required_yellow_s,
                    required_all_red_s=self.required_all_red_s,
                    phase_switched=False,
                    truncated_green_lost_s=0.0,
                    yellow_allred_check=True,
                    safety_violations=self.safety_violations,
                )

            # Full Yellow duration satisfied -> transition to ALL_RED for [t, t + dt)
            self.guard_state = GuardState.ALL_RED_CLEARANCE
            self.elapsed_all_red_s = dt
            return SafetyDecision(
                emitted_phase_id=self.active_phase_id,
                indication=SignalIndication.ALL_RED,
                guard_state=self.guard_state,
                elapsed_green_s=self.elapsed_green_s,
                elapsed_yellow_s=self.elapsed_yellow_s,
                elapsed_all_red_s=self.elapsed_all_red_s,
                required_yellow_s=self.required_yellow_s,
                required_all_red_s=self.required_all_red_s,
                phase_switched=False,
                truncated_green_lost_s=0.0,
                yellow_allred_check=True,
                safety_violations=self.safety_violations,
            )

        # Case 3: Currently displaying ALL_RED clearance
        if self.elapsed_all_red_s < self.required_all_red_s - _EPS:
            self.elapsed_all_red_s += dt
            return SafetyDecision(
                emitted_phase_id=self.active_phase_id,
                indication=SignalIndication.ALL_RED,
                guard_state=self.guard_state,
                elapsed_green_s=self.elapsed_green_s,
                elapsed_yellow_s=self.elapsed_yellow_s,
                elapsed_all_red_s=self.elapsed_all_red_s,
                required_yellow_s=self.required_yellow_s,
                required_all_red_s=self.required_all_red_s,
                phase_switched=False,
                truncated_green_lost_s=0.0,
                yellow_allred_check=True,
                safety_violations=self.safety_violations,
            )

        # Both Yellow and All-Red satisfied -> commit latched target phase in GREEN
        check_ok = (
            self.elapsed_green_s >= self.config.g_min_s - _EPS
            and self.elapsed_yellow_s >= self.required_yellow_s - _EPS
            and self.elapsed_all_red_s >= self.required_all_red_s - _EPS
        )
        if not check_ok:
            self.safety_violations += 1

        # R2 commit-point retarget: if a preemptive IRQ (EV ISR or spillback pre-flush) is
        # active at the instant the full Yellow + All-Red clearance has been served, commit its
        # requested phase instead of the stale target latched by background scheduling. Nothing
        # is shortened (Y and AR are complete; the new green starts GREEN_PROTECTED with G_min),
        # and the abandoned target never displayed WALK, so no pedestrian clearance is cut short
        # (MUTCD 4D.27: transition into preemption without shortening change/clearance intervals).
        # With enable_commit_retarget=False the latched phase (requested before the interrupt)
        # is committed unchanged.
        if (
            self.enable_commit_retarget
            and is_preemptive_isr
            and req_phase != self.latched_target_phase_id
        ):
            self.latched_target_phase_id = req_phase
            self.r2_retargets += 1

        self.active_phase_id = self.latched_target_phase_id
        self.elapsed_green_s = dt
        self.elapsed_yellow_s = 0.0
        self.elapsed_all_red_s = 0.0
        self.guard_state = (
            GuardState.GREEN_CLEARABLE
            if (self.elapsed_green_s >= self.config.g_min_s - _EPS and not ped_clearance_active)
            else GuardState.GREEN_PROTECTED
        )
        return SafetyDecision(
            emitted_phase_id=self.active_phase_id,
            indication=SignalIndication.GREEN,
            guard_state=self.guard_state,
            elapsed_green_s=self.elapsed_green_s,
            elapsed_yellow_s=0.0,
            elapsed_all_red_s=0.0,
            required_yellow_s=self.required_yellow_s,
            required_all_red_s=self.required_all_red_s,
            phase_switched=True,
            truncated_green_lost_s=0.0,
            yellow_allred_check=check_ok,
            safety_violations=self.safety_violations,
        )
