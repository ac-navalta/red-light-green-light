"""Throwaway sumo-gui visual preview of one benchmark run (not part of any experiment).

Drives `sumo-gui` over TraCI (USE_LIBSUMO=0) with the same controller configuration as the M5
factorial (beta* for GW_RTOS / A2_NoSpillback read from results/m4/locked_params.json), the same
paired-CRN routes (copied from the run store when they exist, otherwise generated), `--delay 60`,
and WITHOUT `--start`: the GUI opens paused, press Run (or Ctrl+A) to start. Every SUMO output,
route copy, and kernel log goes to a fresh OS temp directory, so results/ is never written.

    .\\.venv\\Scripts\\python.exe scripts\\preview_gui.py --testbed testbed_b --scenario vc_105_burst_3ev_ped_los_e --controller GW_RTOS --seed 1002
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import sys
import tempfile
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from src.batch.runner import (  # noqa: E402
    RunJob,
    _replace_additional_file,
    _write_private_e2_additional,
    generate_routes_for,
    make_job,
)
from src.controllers import CONTROLLER_NAMES  # noqa: E402
from src.demand import EVProfile, PedestrianRegime, SaturationRegime  # noqa: E402

RUN_STORE = REPO_ROOT / "results" / "m4" / "runs"
LOCKED_PARAMS = REPO_ROOT / "results" / "m4" / "locked_params.json"
BETA_CONTROLLERS = frozenset({"GW_RTOS", "A2_NoSpillback"})
_SCENARIO_RE = re.compile(r"^(vc_\d{3})_(.+)_(ped_[a-z_]+)$")


def parse_scenario(tag: str) -> tuple[str, str, str]:
    """'vc_105_burst_3ev_ped_los_e' -> ('vc_105', 'burst_3ev', 'ped_los_e'), validated against the enums."""
    m = _SCENARIO_RE.match(tag)
    if not m:
        raise ValueError(f"scenario must look like vc_105_burst_3ev_ped_los_e, got {tag!r}")
    vc, ev, ped = m.groups()
    SaturationRegime(vc), EVProfile(ev), PedestrianRegime(ped)  # raise ValueError if unknown
    return vc, ev, ped


def locked_beta(path: Path = LOCKED_PARAMS) -> float | None:
    return float(json.loads(path.read_text(encoding="utf-8"))["beta"]) if path.exists() else None


def build_preview(testbed: str, scenario: str, controller: str, seed: int, tmp_root: Path,
                  delay_ms: int = 60, beta: float | None = None) -> tuple[RunJob, list[str], dict[str, Path]]:
    """Job, sumo-gui command, and output paths for a preview run; everything lives under `tmp_root`."""
    from src.demand.generator import build_benchmark_sumo_command
    from src.demand.testbed_registry import load_corridor_meta, resolve_testbed_paths

    if controller not in CONTROLLER_NAMES:
        raise ValueError(f"unknown controller {controller!r}; choose from {CONTROLLER_NAMES}")
    vc, ev, ped = parse_scenario(scenario)
    extra: dict[str, Any] = {}
    if controller in BETA_CONTROLLERS and beta is not None:
        extra["beta"] = beta
    job = make_job(controller, testbed, vc, ev, ped, seed, **extra)
    rou = job.rou_path(tmp_root)
    rou.parent.mkdir(parents=True, exist_ok=True)
    stored = job.rou_path(RUN_STORE)
    if stored.exists():
        shutil.copyfile(stored, rou)
    else:
        generate_routes_for(job, tmp_root)
    meta = load_corridor_meta(job.testbed)
    out_dir = job.seed_dir(tmp_root)
    cmd, outputs = build_benchmark_sumo_command(testbed=meta.testbed_id, rou_file=rou, output_dir=out_dir,
                                                seed=job.seed, step_length_s=job.step_length_s, gui=True,
                                                run_prefix=job.run_key)
    add = _write_private_e2_additional(resolve_testbed_paths(meta.testbed_id).e2_file,
                                       out_dir / f"{job.run_key}.e2.add.xml", out_dir / f"{job.run_key}.e2.xml")
    cmd = _replace_additional_file(cmd, add) + ["--delay", str(int(delay_ms))]
    if "--start" in cmd:
        raise AssertionError("preview must open paused (no --start)")
    outputs["kernel_csv"] = out_dir / f"{job.run_key}.kernel.csv"
    outputs["kernel_summary"] = out_dir / f"{job.run_key}.kernel_summary.json"
    return job, cmd, outputs


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--testbed", required=True, choices=("testbed_a", "testbed_b"))
    p.add_argument("--scenario", required=True, help="e.g. vc_105_burst_3ev_ped_los_e")
    p.add_argument("--controller", required=True, choices=CONTROLLER_NAMES)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--delay", type=int, default=60, help="sumo-gui --delay in ms (default 60).")
    p.add_argument("--keep-temp", action="store_true", help="Keep the temp output directory afterwards.")
    args = p.parse_args()

    os.environ["USE_LIBSUMO"] = "0"  # sumo-gui needs TraCI
    from src.controllers import create_controller
    from src.controllers.backend import ControllerRunConfig
    from src.telemetry.kernel_logger import KernelTelemetryLogger

    tmp = Path(tempfile.mkdtemp(prefix="gw_preview_"))
    job, cmd, outputs = build_preview(args.testbed, args.scenario, args.controller, args.seed, tmp,
                                      delay_ms=args.delay, beta=locked_beta())
    print(f"[preview] {job.controller} {job.testbed}/{job.scenario_tag} seed {job.seed} "
          f"(config {job.config_tag}); temp outputs -> {tmp}")
    print("[preview] sumo-gui opens PAUSED: press Run (Ctrl+A) to start; close the window to stop.")
    controller = create_controller(job.controller, job.testbed, run_config=ControllerRunConfig(**job.run_config_kwargs()),
                                   use_libsumo=False, gui=True)
    logger = KernelTelemetryLogger(csv_path=outputs["kernel_csv"], summary_path=outputs["kernel_summary"])
    try:
        controller.run(cmd=cmd, kernel_logger=logger)
        print("[preview] simulation reached the horizon.")
    except Exception as exc:  # closing the GUI mid-run ends the TraCI connection
        print(f"[preview] stopped: {type(exc).__name__}: {exc}")
    finally:
        if args.keep_temp:
            print(f"[preview] temp outputs kept in {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
