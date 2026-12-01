---
trigger: glob
globs: "*.py, *.xml, *.sumocfg"
description: "Eclipse SUMO, TraCI/libsumo, network building, detector setup, and microscopic vehicle/pedestrian calibration rules for GreenWave-RTOS."
---

# SUMO, TraCI, and Microscopic Calibration Rules

## 1. TraCI and `libsumo` Execution Rules
- **Explicit Loop Termination:** SUMO ignores `--end` when running under TraCI. Always drive the simulation loop explicitly in Python until `sim_time >= 4200.0` (600 s warm-up + 3600 s active analysis) and invoke `traci.close()` cleanly in a `try/finally` block.
- **`libsumo` Compatibility:** When `USE_LIBSUMO=1`, import `libsumo as traci`. Always pass explicit `list[str]`, `str`, `float`, and `bool` types (avoid generator objects or NumPy scalar types in API arguments). Use `multiprocessing` (not threads) for parallel `libsumo` workers since each process hosts one simulation instance.
- **Performance:** Use TraCI variable subscriptions (`subscribe` / `getAllSubscriptionResults`) for vehicle/person state retrieval in high-density loops rather than redundant per-vehicle polling.

## 2. Required SUMO CLI Flags (Every Benchmark Run)
Always launch SUMO with:
- `--step-length 1.0` (plus `0.5` in the M4 sensitivity sweep)
- `--tripinfo-output <path>` and `--tripinfo-output.write-unfinished true`
- `--personinfo-output <path>`
- `--queue-output <path>`
- `--emission-output <path>`
- `--statistic-output <path>`
- `--collision.check-junctions true` and `--collision.action warn`
- `--seed <paired_seed>`

## 3. Calibrated Microscopic Vehicle & Pedestrian Models
- **Passenger Cars (`vClass="passenger"`):** Modified Krauss defaults — `length="5.0"`, `width="1.8"`, `minGap="2.5"`, `accel="2.6"`, `decel="4.5"`, `emergencyDecel="9.0"`, `sigma="0.5"`, `tau="1.0"`, `emissionClass="HBEFA4/PC_petrol_Euro-4"`.
- **Emergency Vehicles (`vClass="emergency"`):** `length="6.5"`, `width="2.16"`, `minGap="2.5"`, `accel="2.6"`, `decel="4.5"`, `emergencyDecel="9.0"`, `speedFactor="1.5"`, `guiShape="emergency"`, `emissionClass="HBEFA4/LCV_diesel_N1-III_Euro-6ab"`.
  - **CRITICAL:** Do NOT attach `device.bluelight` (which causes SUMO EVs to ignore red lights and silently teleport across junctions).
  - For Baseline `B5_SDTLP` only, emulate Bagheri et al. (2024) Algorithm 2 V2V lane-clearing explicitly via TraCI `changeLane` commands on civilian vehicles ahead in the same lane.
- **Lane-Changing & Pedestrians:** Use `LC2013` lane-changing (`SL2015` sublane option for narrow Baguio links) and SUMO's Striping pedestrian model (`--pedestrian.model striping`) at all signalized crosswalks.

## 4. Testbed Specifications
- **Testbed A (`canonical_4int`):** 4 coordinated signalized 4-way intersections spaced `300 m` apart; 3 vehicular lanes (left, straight, right) + pedestrian sidewalks/crosswalks per approach (16 routes per junction); E2 lane-area detectors generated via `generateTLSE2Detectors.py`.
- **Testbed B (`baguio_cbd`):** Extracted from OpenStreetMap covering the Baguio City CBD emergency corridor (Naguilian Rd / Abanao-Magsaysay / Session Rd access) via `osmGet.py` + `netconvert` (`--osm.elevation`, `--sidewalks.guess`, `--crossings.guess`, `--tls.allred.time`). Ensure `-5%` longitudinal downhill grade on the steep arterial approach so grade-adjusted yellow (`3.17 s` at `40 km/h`) is actively exercised.
- **Calibration Targets:**
  - Saturation regimes: Under-saturated (`V/C = 0.40`, LOS B), Near-saturated (`V/C = 0.82`, matching Baguio Abanao-Magsaysay `0.833` & Naguilian `0.809` LOS D), Over-saturated (`V/C = 1.05`, LOS E-F).
  - Heavy CBD pedestrian regime: `43-59 ped/min` (LOS E, matching Session Rd `59.07`, SM Baguio `51.2`, Public Market `43.33 ped/min`).