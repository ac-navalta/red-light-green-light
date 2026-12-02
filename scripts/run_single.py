"""Single-scenario CLI runner for the 8-controller GreenWave-RTOS benchmark suite."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.controllers import (
    CONTROLLER_NAMES,
    ControllerRunConfig,
    run_controller_scenario,
)
from src.demand import EVProfile, PedestrianRegime, SaturationRegime, ScenarioSpec
from src.telemetry import audit_simulation_run, extract_run_metrics


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Execute one GreenWave-RTOS controller scenario and audit XML + CSV outputs."
    )
    parser.add_argument("--controller", required=True, choices=CONTROLLER_NAMES)
    parser.add_argument(
        "--testbed",
        default="testbed_a",
        choices=("testbed_a", "canonical_4int", "testbed_b", "baguio_cbd"),
    )
    parser.add_argument(
        "--vc",
        default="vc_082",
        choices=("vc_040", "vc_082", "vc_105"),
    )
    parser.add_argument(
        "--ev-profile",
        default="burst_3ev",
        choices=("single_ev", "burst_3ev", "conflict_multiev"),
    )
    parser.add_argument(
        "--ped-regime",
        default="ped_los_e",
        choices=("ped_moderate", "ped_los_e"),
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--step-length", type=float, default=1.0)
    parser.add_argument("--horizon", type=float, default=4200.0)
    parser.add_argument("--warmup", type=float, default=600.0)
    parser.add_argument("--beta", type=float, default=1.0)
    parser.add_argument("--tau-v2x-ms", type=float, default=0.0)
    parser.add_argument("--v2x-penetration", type=float, default=1.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--use-libsumo", action="store_true")
    parser.add_argument("--cleanup-emission-xml", action="store_true")
    parser.add_argument("--allow-teleports", action="store_true")
    parser.add_argument("--output-dir", default="results/single_run")
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    spec = ScenarioSpec(
        testbed=args.testbed,
        saturation=SaturationRegime(args.vc),
        ev_profile=EVProfile(args.ev_profile),
        ped_regime=PedestrianRegime(args.ped_regime),
        seed=int(args.seed),
        sim_horizon_s=float(args.horizon),
        warmup_s=float(args.warmup),
        step_length_s=float(args.step_length),
    )
    run_cfg = ControllerRunConfig(
        step_length_s=float(args.step_length),
        sim_horizon_s=float(args.horizon),
        warmup_s=float(args.warmup),
        beta=float(args.beta),
        tau_v2x_s=float(args.tau_v2x_ms) / 1000.0,
        v2x_penetration=float(args.v2x_penetration),
        enable_spillback_gate=(args.controller != "A2_NoSpillback"),
        seed=int(args.seed),
    )

    use_libsumo = bool(args.use_libsumo and not args.gui)
    res = run_controller_scenario(
        controller_name=args.controller,
        spec=spec,
        output_dir=Path(args.output_dir),
        run_config=run_cfg,
        use_libsumo=use_libsumo,
        gui=bool(args.gui),
    )
    outputs = res["outputs"]

    audit = audit_simulation_run(
        outputs=outputs,
        allow_teleports=bool(args.allow_teleports),
    )
    summary = extract_run_metrics(
        controller=args.controller,
        testbed=args.testbed,
        seed=int(args.seed),
        outputs=outputs,
        kernel_summary=res["kernel_summary"],
        warmup_s=float(args.warmup),
        horizon_s=float(args.horizon),
        cleanup_emission_xml=bool(args.cleanup_emission_xml),
    )

    metrics_path = Path(outputs["kernel_csv"]).with_suffix("").with_suffix(".metrics.json")
    summary.save_json(metrics_path)

    print(
        f"[{args.controller} | {args.testbed} | {args.vc} | {args.ev_profile} | seed={args.seed}] "
        f"passed={audit.passed} collisions={audit.collisions} teleports={audit.teleports_total} "
        f"safety_viol={audit.safety_violations} cpu_mean={audit.mean_cpu_ms:.4f}ms "
        f"ev_dur={summary.tripinfo.ev_duration_mean_s:.2f}s "
        f"civ_wait={summary.tripinfo.civ_waiting_time_stats['mean']:.2f}s "
        f"ped_wait={summary.personinfo.ped_waiting_time_stats['mean']:.2f}s "
        f"t_settle={summary.settling.t_settle_s:.1f}s -> {metrics_path}"
    )

    for warn in audit.warnings:
        print(f"AUDIT WARNING: {warn}", file=sys.stderr)

    if not audit.passed:
        for err in audit.errors:
            print(f"AUDIT ERROR: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
