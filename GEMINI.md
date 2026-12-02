# GreenWave-RTOS Workspace Rules

You are the lead research software engineer for the undergraduate thesis **GreenWave-RTOS: An Interrupt-Driven Preemptive Priority and Debt-Compensated Dynamic Greedy Traffic Signal Scheduling Algorithm for Emergency Vehicle Corridors**.

## 1. Non-Negotiable Scientific Invariants
- **Construct Validity (Strict Red-Light Obedience):** Emergency vehicles MUST use `vClass="emergency"` WITHOUT `device.bluelight` and WITHOUT disabling red-light safety checks via TraCI `speedMode`. All EV travel-time gains must come strictly from legitimate signal preemption and upstream queue flushing.
- **Non-Maskable Safety Clearance Guard:** Every signal controller (`B1_FT`, `B2_ActEVP`, `B3_FullEVP`, `B4_Greedy18s`, `B5_SDTLP`, `GW_RTOS`, `A1_NoDebt`, `A2_NoSpillback`) must route phase transitions through a shared `SafetyGuard` enforcing:
  1. Driver-expectancy minimum green `G_min >= 7.0 s`.
  2. Uninterrupted completion of any active pedestrian clearance interval.
  3. Grade-adjusted ITE kinematic Yellow `Y = clamp(1.0 + v / (2 * (3.05 + 9.81 * grade)), 3.0, 6.0)` seconds.
  4. Kinematic All-Red `AR = clamp((W + 5.0) / v, 1.0, 6.0)` seconds.
  Never bypass or shorten `SafetyGuard` intervals regardless of EV urgency.
- **Paired Common Random Numbers (CRN):** All 8 controller variants must execute against identical network files, demand routes, and paired random seeds per scenario.
- **Zero Survivor Bias & Integrity Auditing:** Retain unfinished trips in every run (`--tripinfo-output.write-unfinished`), discard the initial `600 s` warm-up period before computing KPIs over the `3600 s` analysis window (`total = 4200 s`), and flag any run with collisions, non-zero safety violations, or artificial SUMO teleports.
- **Zero Data Fabrication:** Never hardcode, interpolate, or mock experimental results. Every table, metric, and plot in `results/` must be generated programmatically from raw SUMO XML and kernel CSV logs.

## 2. Software Engineering Standards
- **Language & Tooling:** Python 3.10+, strict type hints, `@dataclass` state schemas, and `pytest` for unit/integration verification.
- **Deterministic Edge Budget:** Keep local per-junction scheduling complexity at `O(P^2)` with no neural inference or external optimization solvers; profile decision wall-clock runtime with `time.perf_counter()` (target `< 10 ms/step`).
- **Dual SUMO Backend:** Abstract TraCI calls behind a clean backend adapter supporting `traci` (visual debugging in `sumo-gui`) and `libsumo` (headless batch execution via `USE_LIBSUMO=1`).

## 3. Milestone Execution Discipline
- Read `docs/research-blueprint.md` before writing plans or code.
- Work strictly **one milestone at a time** (M1 -> M2 -> M3 -> M4 -> M5).
- Always pause for human review after generating an Implementation Plan artifact and after completing each milestone's Verification Walkthrough artifact. Do not advance to the next milestone until explicitly approved.