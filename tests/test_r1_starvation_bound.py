"""R1 P4: kernel_trace override and the Theorem 1 bound-term analysis on synthetic traces."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from r1_starvation_bound_analysis import TlsSteps, analyse_tls  # noqa: E402

from src.batch.runner import make_job  # noqa: E402
from src.controllers.backend import ControllerRunConfig  # noqa: E402
from src.controllers.gw_rtos_controller import kernel_trace_path  # noqa: E402


def test_kernel_trace_default_off_and_tagged() -> None:
    assert ControllerRunConfig().kernel_trace is False
    job = make_job("GW_RTOS", "testbed_a", "vc_082", "single_ev", "ped_moderate", 1001,
                   beta=2.0, kernel_trace=True)
    assert job.run_key == "GW_RTOS__b2_ktr1"
    assert kernel_trace_path("x/GW_RTOS__b2_ktr1.kernel.csv").name == "GW_RTOS__b2_ktr1.kernel_trace.csv.gz"


def _steps(n: int, t0: float = 600.0) -> TlsSteps:
    """Two movements (0, 1); phase 0 serves movement 0, phase 1 serves movement 1."""
    s = TlsSteps(route_ids=[0, 1])
    for i in range(n):
        s.t.append(t0 + i)
        s.mode.append("NORMAL_GREEDY")
        s.green.append(True)
        s.phase.append(0)
        s.greedy.append(False)
        s.req_clr.append(5.0)
        s.served.append([True, False])
        s.q.append([1, 1])
        s.m.append([0.0, 0.0])
        s.d.append([0.0, 0.0])
    return s


def test_delta_m_uses_only_queued_k_and_other_i() -> None:
    s = _steps(3)
    s.greedy[1] = True
    s.m[1] = [5.0, -3.0]
    s.q[1] = [2, 0]          # only movement 0 is queued: 5 - (-3) = 8
    r = analyse_tls(s, dt=1.0, beta=2.0, episode_min_s=150.0)
    assert r["delta_m"] == [8.0]
    s.q[1] = [0, 4]          # only movement 1 queued: -3 - 5 = -8
    assert analyse_tls(s, 1.0, 2.0, 150.0)["delta_m"] == [-8.0]


def test_epochs_skip_isr_and_clearance_and_isr_gaps() -> None:
    s = _steps(100)
    for i in (0, 18, 40, 70, 90):
        s.greedy[i] = True
    for i in range(50, 55):                      # EV ISR inside the 40 -> 70 epoch
        s.mode[i] = "EV_PREEMPT_ISR"
    for i in range(80, 82):
        s.mode[i] = "PRE_FLUSH_IRQ"
    for i in range(19, 24):                      # one complete 5 s clearance
        s.green[i] = False
    r = analyse_tls(s, 1.0, 2.0, 150.0)
    assert r["epochs"] == [18.0, 22.0]          # 40->70 and 70->90 contain an ISR
    assert r["ev_isr_durations"] == [5.0]
    assert r["preflush_durations"] == [2.0]
    assert r["isr_start_gaps"] == [30.0]
    assert r["clearances"] == [5.0]


def test_starvation_episode_end_reasons_and_beta_d() -> None:
    s = _steps(400, t0=500.0)                    # 500 .. 899 s
    for i in range(0, 300):                      # movement 1 waits 500 -> 800 s while phase 0 runs
        s.served[i] = [True, False]
    for i in range(300, 400):
        s.served[i] = [False, True]
        s.phase[i] = 1
    s.d[300] = [0.0, 45.0]
    for i in range(120, 125):
        s.mode[i] = "EV_PREEMPT_ISR"
    r = analyse_tls(s, 1.0, 2.0, 150.0)
    (ep,) = [e for e in r["episodes"] if e["route_id"] == 1]
    assert ep["end_reason"] == "green"
    assert ep["duration_s"] == pytest.approx(200.0)          # clipped at the 600 s warm-up
    assert ep["duration_incl_warmup_s"] == pytest.approx(300.0)
    assert ep["beta_D_at_green"] == pytest.approx(90.0)
    assert ep["n_isr_overlapping"] == 1
    assert ep["n_distinct_other_phases_served"] == 1
    # movement 0 waits from 800 s to the horizon (900 s): 100 s, not reported, but counted in max
    assert r["starv_max"] == pytest.approx(200.0)


def test_queue_cleared_breaks_episode() -> None:
    s = _steps(400)
    for i in range(400):
        s.served[i] = [True, False]
    s.q[200] = [1, 0]
    r = analyse_tls(s, 1.0, 2.0, 150.0)
    eps = sorted((e["end_reason"], e["duration_s"]) for e in r["episodes"])
    assert eps == [("censored", 199.0), ("queue_cleared", 200.0)]
