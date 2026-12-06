"""Signal controller benchmark suite (B1-B5, GW-RTOS, A1-A2)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from src.controllers.b1_fixed_time import B1FixedTimeController
from src.controllers.b2_actuated_evp import B2ActuatedEVPController
from src.controllers.b3_full_evp import B3FullEVPController
from src.controllers.b4_greedy_18s import B4Greedy18sController
from src.controllers.b5_sdtlp import B5SDTLPController
from src.controllers.b6_max_pressure import B6MaxPressureController
from src.controllers.b7_delay_max_pressure import B7DelayMaxPressureController
from src.controllers.backend import ControllerRunConfig, SumoBackend
from src.controllers.base import BaseSignalController, ceil_to_step
from src.controllers.gw_rtos_controller import (
    A1NoDebtController,
    A2NoSpillbackController,
    A3NoR2Controller,
    GreenWaveRTOSController,
)
from src.demand import (
    ScenarioSpec,
    build_benchmark_sumo_command,
    generate_scenario_routes,
    load_corridor_meta,
)
from src.telemetry.kernel_logger import KernelTelemetryLogger

CONTROLLER_REGISTRY: dict[str, type[BaseSignalController]] = {
    "B1_FT": B1FixedTimeController,
    "B2_ActEVP": B2ActuatedEVPController,
    "B3_FullEVP": B3FullEVPController,
    "B4_Greedy18s": B4Greedy18sController,
    "B5_SDTLP": B5SDTLPController,
    "GW_RTOS": GreenWaveRTOSController,
    "A1_NoDebt": A1NoDebtController,
    "A2_NoSpillback": A2NoSpillbackController,
    # R1 additions: registered and runnable, but NOT part of the M5 factorial design
    "A3_NoR2": A3NoR2Controller,
    "B6_MaxPressure": B6MaxPressureController,
    "B7_DelayMP": B7DelayMaxPressureController,
}

# The 8 M5 factorial controllers (their order fixes the M5 job list); R1 controllers are separate
CONTROLLER_NAMES: tuple[str, ...] = (
    "B1_FT", "B2_ActEVP", "B3_FullEVP", "B4_Greedy18s", "B5_SDTLP", "GW_RTOS", "A1_NoDebt",
    "A2_NoSpillback",
)
R1_CONTROLLER_NAMES: tuple[str, ...] = tuple(k for k in CONTROLLER_REGISTRY if k not in CONTROLLER_NAMES)
ALL_CONTROLLER_NAMES: tuple[str, ...] = tuple(CONTROLLER_REGISTRY)


def create_controller(
    controller_name: str,
    testbed: str,
    run_config: ControllerRunConfig | None = None,
    use_libsumo: bool | None = None,
    gui: bool = False,
) -> BaseSignalController:
    """Instantiate one of the 8 benchmarked controllers by canonical name."""
    if controller_name not in CONTROLLER_REGISTRY:
        raise ValueError(
            f"Unknown controller '{controller_name}'. Valid options: {ALL_CONTROLLER_NAMES}"
        )
    cls = CONTROLLER_REGISTRY[controller_name]
    return cls(
        testbed=testbed,
        run_config=run_config,
        use_libsumo=use_libsumo,
        gui=gui,
    )


def run_controller_scenario(
    controller_name: str,
    spec: ScenarioSpec,
    output_dir: Path | str,
    rou_file: Path | str | None = None,
    run_config: ControllerRunConfig | None = None,
    use_libsumo: bool | None = None,
    gui: bool = False,
    run_prefix: str | None = None,
) -> dict[str, Any]:
    """Generate paired-seed routes if needed, execute controller, and write XML + kernel logs."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    meta = load_corridor_meta(spec.testbed)

    effective_prefix = run_prefix or (
        f"{controller_name}_{meta.testbed_id}_{spec.saturation.value}_"
        f"{spec.ev_profile.value}_{spec.ped_regime.value}_seed{spec.seed}"
    )

    if rou_file is None:
        rou_path = out_dir / (
            f"shared_{meta.testbed_id}_{spec.saturation.value}_"
            f"{spec.ev_profile.value}_{spec.ped_regime.value}_seed{spec.seed}.rou.xml"
        )
        if not rou_path.exists():
            generate_scenario_routes(spec, rou_path, meta=meta)
    else:
        rou_path = Path(rou_file)

    cfg = run_config or ControllerRunConfig(
        step_length_s=spec.step_length_s,
        sim_horizon_s=spec.sim_horizon_s,
        warmup_s=spec.warmup_s,
        seed=spec.seed,
    )

    cmd, outputs = build_benchmark_sumo_command(
        testbed=meta.testbed_id,
        rou_file=rou_path,
        output_dir=out_dir,
        seed=spec.seed,
        step_length_s=cfg.step_length_s,
        gui=gui,
        run_prefix=effective_prefix,
        time_to_teleport_s=cfg.time_to_teleport,
    )

    kernel_csv_path = out_dir / f"{effective_prefix}.kernel.csv"
    kernel_summary_path = out_dir / f"{effective_prefix}.kernel_summary.json"
    outputs["kernel_csv"] = kernel_csv_path
    outputs["kernel_summary"] = kernel_summary_path
    outputs["rou_file"] = rou_path

    controller = create_controller(
        controller_name=controller_name,
        testbed=meta.testbed_id,
        run_config=cfg,
        use_libsumo=use_libsumo,
        gui=gui,
    )
    logger = KernelTelemetryLogger(
        csv_path=kernel_csv_path,
        summary_path=kernel_summary_path,
    )
    kernel_summary = controller.run(cmd=cmd, kernel_logger=logger)

    return {
        "controller": controller_name,
        "outputs": outputs,
        "kernel_summary": kernel_summary,
    }


__all__ = [
    "A1NoDebtController",
    "A2NoSpillbackController",
    "B1FixedTimeController",
    "B2ActuatedEVPController",
    "B3FullEVPController",
    "B4Greedy18sController",
    "B5SDTLPController",
    "BaseSignalController",
    "ALL_CONTROLLER_NAMES",
    "CONTROLLER_NAMES",
    "CONTROLLER_REGISTRY",
    "R1_CONTROLLER_NAMES",
    "ControllerRunConfig",
    "GreenWaveRTOSController",
    "SumoBackend",
    "ceil_to_step",
    "create_controller",
    "run_controller_scenario",
]
