"""SUMO_HOME and binary resolution utilities supporting pip-installed eclipse-sumo."""

from __future__ import annotations

import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


def ensure_sumo_home() -> Path:
    """Resolve and export SUMO_HOME, falling back to the pip-installed sumo package."""
    env_sumo_home = os.environ.get("SUMO_HOME")
    if env_sumo_home:
        candidate = Path(env_sumo_home)
        if (candidate / "bin").exists() and (candidate / "tools").exists():
            return candidate

    spec = importlib.util.find_spec("sumo")
    if spec and spec.submodule_search_locations:
        pkg_dir = Path(list(spec.submodule_search_locations)[0]).resolve()
        os.environ["SUMO_HOME"] = str(pkg_dir)
        bin_dir = pkg_dir / "bin"
        if bin_dir.exists():
            current_path = os.environ.get("PATH", "")
            if str(bin_dir) not in current_path:
                os.environ["PATH"] = f"{bin_dir}{os.pathsep}{current_path}"
        return pkg_dir

    raise RuntimeError(
        "Could not locate SUMO_HOME via environment variable or pip package 'eclipse-sumo'."
    )


def get_sumo_binary(name: str = "sumo") -> str:
    """Return the absolute path to a SUMO executable ('sumo', 'sumo-gui', 'netconvert')."""
    sumo_home = ensure_sumo_home()
    exe_suffix = ".exe" if os.name == "nt" and not name.endswith(".exe") else ""
    candidate = sumo_home / "bin" / f"{name}{exe_suffix}"
    if candidate.exists():
        return str(candidate)

    found = shutil.which(name)
    if found:
        return found

    raise FileNotFoundError(f"SUMO binary '{name}' not found under {sumo_home / 'bin'} or PATH.")


def get_sumo_tool_script(relative_tool_path: str) -> Path:
    """Return the path to a SUMO Python tool under $SUMO_HOME/tools (e.g., 'osmGet.py')."""
    sumo_home = ensure_sumo_home()
    script_path = sumo_home / "tools" / relative_tool_path
    if not script_path.exists():
        raise FileNotFoundError(f"SUMO tool script '{relative_tool_path}' not found at {script_path}.")
    return script_path


def verify_environment() -> dict[str, Any]:
    """Verify Python >= 3.10, SUMO binaries, TraCI, libsumo, and scientific libraries."""
    if sys.version_info < (3, 10):
        raise RuntimeError(f"Python >= 3.10 required; got {sys.version}")

    sumo_home = ensure_sumo_home()
    sumo_bin = get_sumo_binary("sumo")
    netconvert_bin = get_sumo_binary("netconvert")

    proc = subprocess.run(
        [sumo_bin, "--version"],
        capture_output=True,
        text=True,
        check=True,
        timeout=15,
    )
    first_line = proc.stdout.strip().splitlines()[0] if proc.stdout.strip() else "unknown"

    import libsumo
    import matplotlib
    import numpy
    import pandas
    import pytest
    import scipy
    import statsmodels
    import sumolib
    import traci

    return {
        "python": sys.version.split()[0],
        "sumo_home": str(sumo_home),
        "sumo_binary": sumo_bin,
        "netconvert_binary": netconvert_bin,
        "sumo_version": first_line,
        "packages": {
            "traci": getattr(traci, "__file__", "loaded"),
            "libsumo": getattr(libsumo, "__file__", "loaded"),
            "sumolib": getattr(sumolib, "__file__", "loaded"),
            "numpy": numpy.__version__,
            "scipy": scipy.__version__,
            "pandas": pandas.__version__,
            "statsmodels": statsmodels.__version__,
            "matplotlib": matplotlib.__version__,
            "pytest": pytest.__version__,
        },
    }
