# ASEN 4018 — DROIDS UAS: Guidance, Navigation & Control

Code for the UAS (quadrotor) half of the DROIDS project, ASEN 4018 Senior Design, Section 013. The quadrotor flies to an area of interest, searches it for an ArUco marker, and returns home.

The repo has three parts, one for each piece of the GNC work, plus shared code in `common/`, all output figures in [`figures/`](figures/README.md), and `docs/`. How the simulated design compares with the project requirements is in [Requirements vs. results](#requirements-vs-results).

```
guidance_navigation/   G&N: mission planning, search pattern, trajectories, power  (Carter)
dynamics_control/      D&C: vehicle dynamics, controller, gain design, state estimation  (Liam)
integrated_model/      Simulink: G&N and D&C combined in one closed-loop model  (Andrei)
common/                shared by every part: the vehicle definition and the ESKF
figures/               every figure the scripts produce, in report order (see figures/README.md)
generate_all_figures.m re-runs every figure script into figures/ (generate_all_figures('quick') skips the slow ones)
docs/                  RFP, requirements, RFP summary, ESKF derivation
historical/            earlier versions kept for reference (see historical/README.md)
```

Every script finds its files relative to its own folder, so each part runs from wherever the repo is cloned, from any Current Folder.

---

## guidance_navigation/ — Guidance & Navigation

This part plans the mission (takeoff, transit, boustrophedon search over a polygonal area of interest, return, land). It then smooths the path into a trajectory, checks coverage, and estimates power and battery energy.

| Run | What it does |
|---|---|
| `run_mission.m` | Entry point. Plans and plots the mission. Can also fly the Simulink model (Andrei's `gncc_uav_toolbox`), the power sim, and the marker scenario. |
| `mission_params.m` | All settings. The `cfg.run` flags choose what `run_mission` runs. |
| `mission_stats.m` | Search and mission times over 300 random AOIs, and straight/curved tracking error over 30 closed-loop runs. |

- `gn/` holds the planning code: search pattern, path smoothing, sequencer, coverage checks.
- `power/` holds the power and battery model. The flight itself comes from the shared mission simulation (`SimulateMission.m`, below), so power results and D&C's tracking results come from the same flight. Any mass within `Weight and Power.xlsx` works (it interpolates between rows).
- `mission_params.m` also sets the test conditions for both teams' mission sims: wind (3 m/s mean + Dryden gusts), estimate noise, the ESKF and the cases.
- [guidance_navigation/README.md](guidance_navigation/README.md) describes every file.

The planner, power sim and statistics run in base MATLAB. The Simulink option needs Simulink, UAV Toolbox and Aerospace Blockset.

---

## dynamics_control/ — Dynamics & Control

### `quadrotor_gnc_2/` (Liam)
Cascade PID control of body-tilt and thrust-vectoring quadrotor designs. Includes gain design and tuning, robustness checks, requirement tests, and a 16-state error-state Kalman filter (ESKF).

**`control/ClosedLoopController.m` (body tilt) is the project's flight controller.** Its tuned gains (the `GB` block in `run_all_designs.m`) are used by the D&C robust sim, the G&N power sim and the integrated Simulink model's velocity loop. Retune here, and every part picks up the new gains.

| Run | What it does |
|---|---|
| `run_all_designs.m` | Runs body tilt, thrust-vec (common tilt) and thrust-vec (separate tilt) on the same case. Its SETTINGS block holds the gains. |
| `main_quadrotor_sim*.m` | Runs one design on its own. |
| `design_gains.m`, `tune_gains.m`, `tune_gains_robust.m` | Gain design, and pattern-search tuning (ideal and robust). |
| `monte_carlo.m` | Robustness check on randomized targets, attitudes and vehicle parameters. |
| `DR2_wind_response.m`, `DR1 test response/` | Requirement tests: wind response, pitch/roll steps, pitch-rate disturbance. |
| `motorf_robust/main_motorf_robust.m` | The full mission with wind, gusts, sensor noise and motor lag, with the ESKF in the loop. The flight is `motorf_robust/SimulateMission.m`, **the project's one mission simulation**, which the G&N power sim also calls. It flies the G&N planner's mission; wind, noise, ESKF and cases come from `guidance_navigation/mission_params.m`. It also writes its ideal run as `state estimation/mission_acceleration_attitude.csv`, the truth for the standalone ESKF analysis. |
| `state estimation/Extended_Kalman_filter_quadrotor.m` | Standalone ESKF analysis for the Pixhawk 6C IMU, barometer and F9P GNSS, on that same mission. The derivation is in [`docs/state_estimation/eskf_reference.pdf`](docs/state_estimation/eskf_reference.pdf); the in-loop filter functions are in [`common/eskf16/`](#common--shared-code). |

`analysis/` and `plotting/` hold helper functions. Figures, metric tables and gain files go to the repo's [`figures/`](figures/README.md) (folders 2, 3, 4 and 6).
Do not rename `state estimation/`: several scripts refer to that folder by name.

Earlier D&C work (Liam's first trade study, Sovann's motor mixing and first Simulink integration) is in [`historical/`](historical/README.md).

---

## integrated_model/ — Integrated Simulink Model

### `Most-Current-Sim-Build/` — current integrated model (Andrei)
G&N mission planning combined with the D&C vehicle model and velocity-loop controller in `gnc_uav_toolbox_DCIntegration.slx`. The folder also holds `gncc_uav_toolbox.slx`, the G&N-only model that `run_mission` flies.

Run `gn_main.m`. It initializes with `gnc_init_dcintegration.m`, then simulates, animates and plots the mission.

**The mission planner is the G&N code itself.** `gnc_init_dcintegration.m` starts from G&N's `mission_params.m` (AOI, camera, speeds, guidance settings) and calls `gn_build_mission` from `guidance_navigation/gn/`. The vehicle comes from `common/vehicle_params.m`, and the velocity-loop gains from D&C's `run_all_designs.m`. (The model's `DCController` block is a Simulink port of D&C's controller. Its attitude loop still uses its own built-in pole-placement gains, which only change by editing the model.)

`gn_main` also writes `results/mission_acceleration_attitude.csv` (time, NED acceleration, roll/pitch/yaw) from the Simulink run.

Requires Simulink, UAV Toolbox and Aerospace Blockset (the models' heading-DCM block).

### `gn_simulink_prototype/` (Andrei)
An earlier standalone G&N Simulink model: a serpentine search over a random AOI, in ENU coordinates. Run `run_multirotor_mission()` from that folder, or pass a seed: `run_multirotor_mission(42)`. See its [README](integrated_model/gn_simulink_prototype/README.md).

---

## common/ — shared code
**`vehicle_params.m`** defines the quadrotor once: mass, inertia, arm length, rotor and motor constants, and aerodynamics. Every part reads it, so all results describe the same vehicle:

| Part | Reads it in |
|---|---|
| G&N | `guidance_navigation/mission_params.m` (planner and power sim) |
| D&C | `quadrotor_gnc_2/run_all_designs.m` (designs, tuning, Monte Carlo, requirement tests), `quadrotor_gnc_2/motorf_robust/main_motorf_robust.m` (motors, aero) |
| Integrated | `Most-Current-Sim-Build/gnc_init_dcintegration.m` (the `C` parameter vector) |

To change the vehicle, edit only this file. **Current values are G&N's, pending confirmation of mass and inertia from the airframe team.** Controller gains are not in it: they live with the controller.

**`eskf16/`** is the 16-state error-state Kalman filter (IMU prediction, GPS and barometer updates, Pixhawk 6C / F9P sensor specs), written by the D&C team. The shared mission simulation flies it in the loop for the ESKF cases, so both the D&C robust sim and the G&N power sim use it. One copy: a change to the filter reaches every simulation.

## docs/
- `ASEN 4018-013_014 AY26-27 RFP v2.pdf`: the project RFP; `ASEN 4018-013_014 AY26-27 Lecture 1 Introduction.pdf`.
- [`requirements.tex`](docs/requirements.tex): the UAS requirement tables (mission, Level 1, Level 2 by subsystem).
- [`RFP_summary.md`](docs/RFP_summary.md): a summary of the RFP requirements relevant to GNC.
- `state_estimation/`: the ESKF derivation (`eskf_reference.pdf` and its `.tex` source, `eskf_doc_source.zip`) and `Quadrotor_ESKF_Pixhawk_CascadedPID.pdf`.

---

## Requirements vs. results

How the simulated design compares with the requirements in [`docs/requirements.tex`](docs/requirements.tex). Only requirements this code can show are listed; the rest are covered at the end.

**Conditions:** vehicle from `common/vehicle_params.m` (3.2 kg, **pending airframe confirmation**) and D&C's 11/05 tuned gains. Each run flies the G&N planner's mission (5 × 5 m AOI, 1.5 m altitude, 0.45 m/s) with a 3 m/s mean wind plus Dryden gusts, unless a row says otherwise. "RTK" and "GPS" mean the controller flies on the ESKF estimate with RTK or standalone GPS. All values come from `generate_all_figures` (search times and straight/curved tracking from `mission_stats.m`, 30 random AOIs with new disturbance seeds each run) and will change when the vehicle and gains are final.

Status: **Met**, **Met with RTK** (met only with RTK GPS), **Marginal** (within a few percent of the limit), **Not met**, **Not simulated**.

### Flight envelope, endurance and power

| ID | Requirement | Simulated result | Status | Evidence |
|---|---|---|---|---|
| UAS-7, VSYS-8, VSYS-9 | Endurance ≥ 15 min | 21.4 min (747 W average from the 266 Wh usable). A 15.6-min flight leaves 6230 of 15000 mAh. | Met | `figures/5_power_battery/power_draw.png`, `long_flight/battery_long_flight.png` |
| VSYS-11 | Hover endurance ≥ 15 min | Hover draws 727 W (propulsion) + 20 W (avionics): 21.4 min | Met | `power_sim` table |
| VSYS-9.1 | ≥ 928 W to propulsion for 15 min | Propulsion demand: 727 W average, 780 W peak (worst case), below 928 W | Met | `figures/5_power_battery/power_draw.png` |
| VSYS-9.2 | ≥ 27.5 W to avionics for 15 min | The power model budgets 20 W for avionics; at 27.5 W, endurance drops by about 0.2 min | Model uses 20 W | `mission_params.m` |
| VSYS-10 | Thrust-to-weight ≥ 1.5 at 7 lb | 2.88 at 7 lb (2.85 at 3.2 kg), with 4 × 22.4 N max thrust | Met | `common/vehicle_params.m` |
| VSYS-12 | Motors within limits | Peak motor thrust 8.7 N = 39 % of max; no saturation in any case (current not modeled) | Met (thrust) | `figures/4_mission_simulation/case_comparison.png` |
| UAS-9, VSYS-6 | Weight ≤ 5.6 kg | 3.2 kg modeled | Met (pending airframe) | `common/vehicle_params.m` |
| UAS-14 | Altitude ≤ 2 m | Planned 1.5 m; flown max 1.56 m (RTK), 1.70 m (GPS) | Met | "Flown envelope" printout of `main_motorf_robust.m`; `figures/4_mission_simulation/flight_paths/` |
| VSYS-14 | Steady level flight at 2 m | The mission holds 1.5 m, not 2 m; altitude error ≤ 0.06 m (RTK) | Not simulated at 2 m | `figures/4_mission_simulation/tracking_*.png` |
| UAS-15, VSYS-15 | Speed ≤ 0.5 m/s (each axis) | Planned 0.45 m/s, commands capped at 0.5 m/s. Flown peak: 0.495 (no wind), 0.501 (gusts), 0.514 overall / 0.501 per axis (RTK), 0.72 (GPS). | Marginal | "Flown envelope" printout of `main_motorf_robust.m` |

### Dynamics and control

| ID | Requirement | Simulated result | Status | Evidence |
|---|---|---|---|---|
| UAS-GNCC-8, UAS-11 | Closed-loop, autonomous flight | Cascade PID (`ClosedLoopController.m`) flies the full mission autonomously in every case | Met | `figures/4_mission_simulation/` |
| UAS-GNCC-9.1, 9.2 | Pitch, roll rise time ≤ 1 s | 0.19 s, 0.19 s | Met | `figures/3_requirement_tests/DR2/DR2_attitude_step*` |
| UAS-GNCC-9.4, 9.5 | Pitch, roll steady-state error ≤ 15 % | Both settle inside a 10 % band | Met | same |
| UAS-GNCC-9.7, 9.8 | Pitch, roll settling ≤ 4 s | 0.79 s, 0.77 s | Met | same |
| UAS-GNCC-9.10, 9.11 | Pitch, roll overshoot ≤ 10 % | 10.98 %, 10.85 % | Marginal (not met) | same |
| UAS-GNCC-9.3, 9.6, 9.9, 9.12 | Yaw rise, error, settling, overshoot | No yaw step test exists | Not simulated | — |
| UAS-GNCC-10.1 | Straight paths within ±10 cm (3 DOF) | 30 runs on random AOIs, max horizontal error on straights per run: 0.086 ± 0.017 m (RTK; some runs exceed 0.10 m), 0.40 ± 0.11 m (GPS). Vertical error ≤ 0.061 m (RTK, reference mission). | Marginal with RTK | `mission_stats.m` |
| UAS-GNCC-10.2 | Curved paths within ±50 cm (3 DOF) | Same 30 runs, curves: 0.058 ± 0.014 m (RTK), 0.24 ± 0.07 m (GPS) | Met | `mission_stats.m` |
| UAS-GNCC-10 | Final location within ±50 cm | Max horizontal error over the whole mission: 0.069 m (RTK), 0.58 m (GPS) | Met with RTK | `figures/4_mission_simulation/tracking_*.png` |

### Navigation and state estimation (ESKF in the loop, Pixhawk 6C + F9P)

| ID | Requirement | Simulated result | Status | Evidence |
|---|---|---|---|---|
| UAS-GNCC-3 | Altitude within ±5 cm | Max altitude error 0.045 m (RTK), 0.208 m (GPS) | Met with RTK | `figures/4_mission_simulation/eskf_in_loop/` |
| UAS-GNCC-4 | Position within ±10 cm | RMS N/E/D error 0.010 / 0.011 / 0.015 m (RTK), 0.12 / 0.26 / 0.08 m (GPS) | Met with RTK | same |
| UAS-GNCC-14 | Velocity within ±0.05 m/s | RMS ≤ 0.014 m/s (RTK), ≤ 0.021 m/s (GPS) | Met | same |
| UAS-GNCC-15 | Attitude within ±0.15 rad | RMS ≤ 1.2° = 0.020 rad (RTK), ≤ 1.8° = 0.032 rad (GPS) | Met | same |
| UAS-GNCC-5, 6 | IMU accuracy: accel ±0.05 m/s², gyro ±0.01 rad/s | ICM-42688-P datasheet noise per 250 Hz sample: 0.011 m/s², 0.0008 rad/s (the sim uses 10× these for margin) | Met (datasheet) | `common/eskf16/eskf16_specs.m` |
| UAS-10 | Marker located within 30 cm | Navigation share only: position error ≤ 0.015 m RMS and tracking ≤ 0.07 m with RTK; with standalone GPS, tracking reaches 0.58 m. Camera detection is not modeled. | Met with RTK (navigation) | — |

### Guidance and search

| ID | Requirement | Simulated result | Status | Evidence |
|---|---|---|---|---|
| UAS-GNCC-12.1–12.3, UAS-12 | Paths: takeoff → AOI, search, → home | Planned automatically for any polygon AOI | Met | `figures/1_mission_planning/` |
| UAS-GNCC-12.4 | Paths computed within 3 s | 0.04 s (whole mission) | Met | `gn_build_mission` timing |
| UAS-GNCC-12.5 | Paths stored as numeric array and CSV | Numeric arrays yes; the planner does not write the path to CSV | Partly met | — |
| UAS-GNCC-13.1, UAS-13 | Boustrophedon search | Boustrophedon lanes from the camera footprint; 100 % coverage of the AOI | Met | `figures/1_mission_planning/waypoint_plan.png` |
| UAS-GNCC-13.2 | Search ≤ 3 min | 300 random 7 × 7 m AOIs: full search mean 62 s, max 107 s | Met | `mission_stats.m` |
| UAS-GNCC-13.3 | Stop when the marker is found | Marker scenario stops, hovers and returns: marker search mean 40 s; found in 300 of 300 | Met | `figures/1_mission_planning/full_vs_marker.png` |

**Not covered by this code** (hardware, structure or operations; verified elsewhere): UAS-1 to UAS-6, UAS-8, UAS-16, UAS-17; UAS-VSYS-1 to -7, -13, -16 to -25 (structure, mounting, thermal, wiring, removable batteries); UAS-VSYS-9.5, -9.6 (voltages); UAS-GNCC-1.x and -2.x (communications), -7 (image resolution), -11.x (manual override).
