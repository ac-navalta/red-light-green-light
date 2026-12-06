# GreenWave-RTOS Phase 2 Master Task List: Revision R1 (peer review)

> Milestones 1–5: see `docs/task-m4.md` and `docs/walkthrough-m5.md` (all complete; tag `m5-complete`). This file tracks the post-review revision of the TRIAGE paper ("Red Light, Green Light").

## Ground rules for R1
- Work on branch `revision-r1`, cut from `main` (code identical to `m5-complete`).
- Never modify or delete anything under `results/m4/` or `results/m5/`. Every new batch writes to its own fresh `--runs-root` under `results/r1/<experiment>/runs`.
- Every new behaviour is a new override key with an entry in `_OVERRIDE_ABBREV` (`src/batch/runner.py`), so its runs get a distinct `config_tag` and file name. Defaults must reproduce `m5-complete` bit-for-bit (guarded by a pytest).
- Simulation batches run on an AWS EC2 Linux instance (c7a.16xlarge Spot, Python 3.13.7, SUMO 1.28.0). On Linux use `.venv/bin/python` and `.venv/bin/pytest` instead of the Windows paths in `CLAUDE.md`.
- NO S3: never pass `--s3-sync` in any batch; results stay on the instance's EBS volume and hand-back files are copied off with scp.
- BATCH RULE: Claude Code runs only quick checks (parity test, pytest, a 2-run smoke test of any new script). Every batch, pilots included, is written as `scripts/r1_<experiment>.sh`, started in detached tmux, and left to run. Claude Code does not monitor batches.
- Statistics for the paper are computed outside the repo; R1 hands back `kpi_runs_long.csv` files in the format of `m5_kpi_runs.csv`.

## Environment & parity (Prompt A): DONE
- **Outcome:** KPI parity PASS (all 504 KPI fields bit-identical to the Windows archive; strict FAIL only on 6 host-dependent fields); full pytest suite 113 passed, 0 failed. The archived `results/m4/runs` store is the reference for all R1 comparisons.
- [x] Linux venv with pinned versions; full pytest suite passes, 113/113 (statsmodels 0.15.0 kept by decision; sumo-data pinned to 1.28.0)
- [x] Release assets verified (`sha256sum -c SHA256SUMS.txt`) and extracted
- [x] Parity test: 8 archived cells rerun into `results/r1/parity/runs`; `results/r1/env/parity_report.csv`; strict verdict **FAIL** (48 host-dependent fields: CPU timings, csv_path, emission file size); platform-excluded verdict PASS (940/940)
- [x] Resumability confirmed (interrupt/restart test); `--s3-sync` added to `run_factorial.py` and `run_sensitivity.py`
- [x] ~~If PARITY FAIL: `scripts/r1_m5_aws.sh` (Prompt R) into `results/r1/m5_aws/` and `results/r1/m4_aws/`~~ **Not needed** (Prompt R cancelled: KPI parity passed, so there is no `results/r1/m5_aws/`)

## Infrastructure (Prompt 0)
- [x] `--seeds`, `--scenarios`, `--controllers`, repeatable `--override key=value` on `run_factorial.py` (CRN fields not overridable; real batches refuse results/m4, results/m5)
- [x] Defaults-reproduce-m5 pytest (testbed_a, vc_082_single_ev_ped_moderate, seed 1001): `tests/test_r1_defaults.py`; reference is the archived cell in `results/m4/runs` (6 host-dependent fields excluded), falling back to `results/r1/parity/runs` only if the archive is not extracted
- [x] `scripts/export_kpi_long.py --runs-root <root> --out <csv>` reusing `collect()` from `run_m5_analysis.py` (reproduces `m5_kpi_runs.csv` exactly from the archive)

## Reviewer-driven experiments
- [ ] P1 Teleport disabled: override `time_to_teleport` (abbrev `tt`, default 300) replacing the hard-coded value in `src/demand/generator.py`; pilot then full set → `results/r1/tt_off/`
  - [x] Override `time_to_teleport` (default 300 reproduces m5; -1 disables); KPIs `veh_in_network_end` (statistic.vehicles_running) and `veh_unfinished` (tripinfo.civ_unfinished_count) in the exporter; T_settle paired with the B1_FT run sharing `time_to_teleport`
  - [x] `scripts/r1_tt_off_pilot.sh` (640 runs) and `scripts/r1_tt_off_full.sh [all|reduced]` (8,640 / 3,240 runs), `--workers 60`, no S3; 2-run smoke test passed (`results/r1/tt_off_smoke`)
  - [ ] Pilot launched by the user on the 64-vCPU Spot instance
  - [ ] Full set launched; export `kpi_runs_long.csv` and note of runs with `veh_in_network_end > 0` per controller × testbed
- [ ] P2 R2 ablation: controller `A3_NoR2`; override `enable_commit_retarget` (abbrev `r2`) → `results/r1/a3_nor2/`, `results/r1/baselines_nor2/`
  - [x] `SafetyGuard(enable_commit_retarget=True)` (False commits the phase latched before the interrupt; clearance unchanged); counter `r2_retargets` in kernel_summary.json and exported as a KPI (absent from m5-complete runs, so no row there)
  - [x] `A3_NoR2` registered (GW_RTOS + R2 off, beta* = 2.0, spillback gate on); kept out of the 8-controller M5 `CONTROLLER_NAMES`, so the M5 job list is unchanged
  - [x] Override `enable_commit_retarget` (tag `r20` when off); `export_kpi_long.py --b1-root results/m4/runs` pairs T_settle with the archived B1_FT runs
  - [x] Scripts (`--workers 60`, no S3; not launched here): `r1_a3_nor2_pilot.sh` (80), `r1_baselines_nor2_pilot.sh` (240), `r1_a3_nor2_full.sh` (1,080), `r1_r2_rate.sh [gw|baselines]` (180 / 720; archive never recorded R2 firings)
  - [ ] Pilots, full set and R2-rate runs launched by the user; export + r2_retargets distribution (median, p95, max) per controller
  - [x] Full-size scripts (not launched here): `r1_baselines_nor2_full.sh` (3,240 runs, pilot's 240 reused: 3,000 new); `r1_r2_rate.sh baselines` now seeds 1001-1030 (4,320 runs, the 720 existing reused: 3,600 new; `gw` mode unchanged)
  - [ ] Exports for `results/r1/baselines_nor2` and `results/r1/r2_rate` (`--b1-root results/m4/runs`)
- [ ] P3 Max-pressure baseline: `B6_MaxPressure` in `src/controllers/b6_max_pressure.py`, registered in `CONTROLLER_REGISTRY`, routed through SafetyGuard, with tests → `results/r1/b6_mp/`
  - [x] `B6_MaxPressure` (Varaiya 2013): w_k = R_k - C_k from the shared telemetry (reward_r, cost_c), phase argmax of sum s_k max(w_k, 0) with s_k = 1,900 x lanes (x 0.60 permissive 'g'; crosswalk = 1 lane-equivalent), ties to lowest phase id; slot T_MP (override `mp_slot_s`, abbrev `tmp`, default 10 s), first evaluation at G_min; B2-style 100 m earliest-ETA preemption, no recovery, no debt; base SafetyGuard
  - [x] `B7_DelayMP` (Liu & Gayah 2022 D-MP): B6 with both terms as delay over the last T_MP [veh*s]: R_k = sum of (queue count x dt), C_k = sum of (mean downstream jam count x dt) over the last round(T_MP/dt) steps, from the shared telemetry
  - [x] Both kept out of the M5 `CONTROLLER_NAMES`; tests in `tests/test_controllers.py` (`b6`, `b7`)
  - [x] Scripts (`--workers 60`, no S3; not launched here): `r1_b6_mp_pilot.sh` (80), `r1_b6_mp_full.sh` (1,080), `r1_b7_dmp_pilot.sh` (80), `r1_b7_dmp_full.sh` (1,080), `r1_b6_tmp.sh` (T_MP 5 / 20 s, 160), `r1_tt_off_new.sh` (B6, B7, A3_NoR2 with tt = -1, 3,240); 2-run smoke test passed (`results/r1/b6_mp_smoke`; D-MP version: `results/r1/b7_dmp_smoke`)
  - [ ] Batches launched by the user; pilot sanity check (B6 civilian delay <= B4_Greedy18s, Testbed B, V/C 0.82); export `kpi_runs_long.csv` per runs root
- [ ] P4 Measured bound terms of the revised Theorem 1 (Delta_M, Q, C_clr, peer phases, interrupt interference) → `results/r1/starvation_bound/`
  - [x] Override `kernel_trace` (abbrev `ktr`, default false): GW-family controllers write `<run_key>.kernel_trace.csv.gz` (per step x junction: mode, indication, guard state, greedy-decision flag, R2 firing, required Y/AR, and per movement served/q/C/R/D with D taken before the tick). Logging only; traced runs keep kernel.csv under `--prune-raw-after-metrics`. Smoke run (testbed_b, seed 1001): kernel.csv identical to the archived GW_RTOS__b2 run, metrics differ only in the 6 host-dependent fields
  - [x] `scripts/r1_starvation_bound_analysis.py` → `starvation_bound_evidence.csv` (testbed x V/C x junction), `starvation_bound_summary.csv` (testbed x V/C), `episodes.csv` (episodes > 150 s). Runs without a trace fall back to kernel.csv (b, c, d only; GREEN and decision instants replayed, matching the trace exactly). Archive check on seed 1001 → `results/r1/starvation_bound/archive_seed1001/`
  - [x] `scripts/r1_starvation_bound.sh`: GW_RTOS kernel_trace=true x 36 x seeds 1001-1030 (1,080 runs; seed 1001 re-run because the archive has no per-movement data), then the analysis on all 30 seeds
  - [ ] Batch launched by the user; hand back both CSVs + 10-line summary (largest Delta_M, longest episode)
- [ ] P5 Surrogate safety measures: override `ssm` (abbrev `ssm`, default false) → `results/r1/ssm/`
  - [x] Override `ssm` (+ `ssm_ttc_threshold_s` `sttc`, `ssm_pet_threshold_s` `spet`, both default 1.5 s): SSM device on every vehicle (`--device.ssm.probability 1`, deterministic, measures TTC DRAC PET, thresholds 1.5 / 3.0 / 1.5) to one `<run_key>.ssm.xml`, plus FCD restricted (`--fcd-output.filter-shapes`) to a 30 m-buffered rectangle around each signalized crossing. Both parsed inside the run into `metrics.json["ssm"]` and then deleted (`src/telemetry/ssm.py`)
  - [x] KPIs (exporter): `ssm_ttc_conflicts` (minTTC < 1.5), `ssm_pet_conflicts` (PET < 1.5), `ssm_drac_max`; SSM encounters are logged once per side, so they are de-duplicated on the unordered pair + measure time + value; analysis window by measure time
  - [x] Person foes: SUMO 1.28's SSM device does NOT record them (probe: 6,402 conflicts at 13,968 pedestrians, 0 with a person; `person_foes_native` stays False in every run). Vehicle-pedestrian PET from FCD instead: per crossing x conflicting link (connection whose via lane crosses the crossing) zone; pedestrian occupancy while on the crossing edge, vehicle occupancy front entry → rear exit, linear interpolation between 1 s samples; PET = next opposite-class entry after an exit; simultaneous occupancy = PET 0. KPIs `ped_pet_conflicts` (PET < 1.5, incl. overlaps), `ped_pet_overlaps`, `ped_pet_events`, `ped_pet_min_s`
  - [x] Measurement only: smoke runs (testbed_b, vc_082_single_ev_ped_los_e, seed 1002, B1_FT and GW_RTOS) reproduce the archived non-SSM metrics.json except the 6 host-dependent fields; `ssm` is a pairing key for T_settle (`<ctrl>__ssm1` ↔ `B1_FT__ssm1` in the same root; matches the archived T_settle). 2-run smoke passed (`results/r1/ssm_smoke`)
  - [x] `scripts/r1_ssm.sh`: 11 controllers (8 M5 + B6, B7, A3) x 36 x seeds 1001-1010 = 3,960 runs, `--workers 60`, no S3 (not launched here)
  - [ ] Batch launched by the user; export `results/r1/ssm/kpi_runs_long.csv` (no `--b1-root`: B1_FT is in the root)
- [ ] Latency on the AWS machine type: `scripts/r1_latency_aws.sh` (m5_latency_spotcheck.py defaults, single worker) → `results/r1/latency_aws/single_worker_spotcheck.csv` + `host.txt` (lscpu). Run alone, never alongside a batch
- [ ] Hand-back: one `kpi_runs_long.csv` per experiment plus the notes each prompt asks for
