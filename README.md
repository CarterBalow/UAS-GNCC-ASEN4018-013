# ASEN 4018 — DROIDS UAS: Guidance, Navigation & Control

Code for the UAS (quadrotor) half of the DROIDS project, ASEN 4018 Senior Design, Section 013. The quadrotor flies to an area of interest, searches it for an ArUco marker, and returns home.

> [!NOTE]
> **Requirements not met in simulation.** The final design misses four requirements by 4–6 %. All four are worst cases with the ESKF (RTK GPS) in the loop. The misses are small: the largest excess is 0.028 m/s in speed and 5 mm in position. We do not expect them to affect the mission, so we are not concerned about them.
>
> | Requirement | Req. ID | Limit | Predicted worst case |
> |---|---|---|---|
> | Speed, each axis | UAS-VSYS-15 | 0.5 m/s | 0.520 m/s |
> | Speed, magnitude | UAS-15 | 0.5 m/s | 0.528 m/s |
> | Vertical tracking | UAS-GNCC-10.1 | 0.10 m | 0.105 m |
> | Altitude estimate error | UAS-GNCC-3 | ±5 cm | 5.2 cm |
>
> The yaw step requirements (UAS-GNCC-9.3, 9.6, 9.9, 9.12) were not simulated, so they are unverified.
>
> **Why:** the vehicle specifications from the airframe team varied over the course of the project, and the final values are still unconfirmed. The requirements also changed, and some were not detailed enough to design against. The controller gains were designed for an earlier vehicle and requirement set, and there was not time to redesign them before the report deadline.
>
> With perfect state knowledge, the same controller meets vertical tracking (0.009 m) and flies right at the speed limit (0.501 m/s). The misses come from state-estimate error combined with overshoot in the velocity loop. A velocity-loop gain redesign, or a lower planned speed, is the expected fix. Full results are in [Requirements vs. results](#requirements-vs-results).

The repo has three parts, one for each piece of the GNC work, plus shared code in `common/`, all output figures in [`figures/`](figures/README.md), and `docs/`. How the simulated design compares with the project requirements is in [Requirements vs. results](#requirements-vs-results).

```
guidance_navigation/   G&N: mission planning, search pattern, trajectories, power
dynamics_control/      D&C: vehicle dynamics, controller, gain design, state estimation
integrated_model/      Simulink: G&N and D&C combined in one closed-loop model
common/                shared by every part: the vehicle definition and the ESKF
figures/               every figure the scripts produce, in report order (see figures/README.md)
generate_all_figures.m re-runs every figure script into figures/ (generate_all_figures('quick') skips the slow ones)
docs/                  RFP, requirements, requirements vs. results, ESKF derivation
historical/            earlier versions kept for reference (see historical/README.md)
```

Every script finds its files relative to its own folder, so each part runs from wherever the repo is cloned, from any Current Folder.

---

## guidance_navigation/ — Guidance & Navigation

This part plans the mission (takeoff, transit, boustrophedon search over a polygonal area of interest, return, land). It then smooths the path into a trajectory, checks coverage, and estimates power and battery energy.

| Run | What it does |
|---|---|
| `run_mission.m` | Entry point. Plans and plots the mission and saves it as CSV in `figures/1_mission_planning/`: `mission_plan_smoothed_waypoints.csv` (the smoothed path as a waypoint list for the Pixhawk offboard flight computer), `mission_plan_waypoints.csv` (planner corners) and `mission_plan_trajectory.csv` (reference at every 0.02 s step). Can also fly the Simulink model (`gncc_uav_toolbox` in `integrated_model/`), the power sim, and the marker scenario. |
| `mission_params.m` | All settings. The `cfg.run` flags choose what `run_mission` runs. |
| `mission_stats.m` | Worst cases for the requirements table: coverage, search and mission times over 300 random AOIs; tracking, speed, altitude and energy over 30 closed-loop runs. |

- `gn/` holds the planning code: search pattern, path smoothing, sequencer, coverage checks.
- `power/` holds the power and battery model. The flight itself comes from the shared mission simulation (`SimulateMission.m`, below), so power results and D&C's tracking results come from the same flight. Any mass within `Weight and Power.xlsx` works (it interpolates between rows).
- `mission_params.m` also sets the test conditions for both teams' mission sims: wind (3 m/s mean + Dryden gusts), estimate noise, the ESKF and the cases.
- [guidance_navigation/README.md](guidance_navigation/README.md) describes every file.

The planner, power sim and statistics run in base MATLAB. The Simulink option needs Simulink, UAV Toolbox and Aerospace Blockset.

---

## dynamics_control/ — Dynamics & Control

### `quadrotor_gnc_2/`
Cascade PID control of body-tilt and thrust-vectoring quadrotor designs. Includes gain design, robustness checks, requirement tests, and a 16-state error-state Kalman filter (ESKF).

**`control/ClosedLoopController.m` (body tilt) is the project's flight controller.** Its designed gains (the `GB` block in `run_all_designs.m`) are used by the D&C robust sim, the G&N power sim and the integrated Simulink model's velocity loop. Design the gains here, and every part picks up the new values.

| Run | What it does |
|---|---|
| `run_all_designs.m` | Runs body tilt, thrust-vec (common tilt) and thrust-vec (separate tilt) on the same case. Its SETTINGS block holds the gains. |
| `main_quadrotor_sim*.m` | Runs one design on its own. |
| `design_gains.m`, `tune_gains.m`, `tune_gains_robust.m` | Gain design: analytic starting gains, then pattern-search optimization (ideal and robust plant). |
| `monte_carlo.m` | Robustness check on randomized targets, attitudes and vehicle parameters. |
| `DR2_wind_response.m`, `DR1 test response/` | Requirement tests: wind response, pitch/roll steps, pitch-rate disturbance. |
| `motorf_robust/main_motorf_robust.m` | The full mission with wind, gusts, sensor noise and motor lag, with the ESKF in the loop. The flight is `motorf_robust/SimulateMission.m`, **the project's one mission simulation**, which the G&N power sim also calls. It flies the G&N planner's mission; wind, noise, ESKF and cases come from `guidance_navigation/mission_params.m`. The reference point **waits for the drone** (`cfg.ctrl.progress`): when the drone falls behind, the reference slows instead of the drone speeding up, so it never has to fly faster than planned to catch up and the speed limit can be set at the planned speed. The cost is a few seconds of schedule slip. The speed limit (`cfg.ctrl.v_cap`) applies to the whole velocity command, not per axis. It also writes its ideal run as `state estimation/mission_acceleration_attitude.csv`, the truth for the standalone ESKF analysis. |
| `state estimation/Extended_Kalman_filter_quadrotor.m` | Standalone ESKF analysis for the Pixhawk 6C IMU, barometer and F9P GNSS, on that same mission. The derivation is in [`docs/state_estimation/eskf_reference.pdf`](docs/state_estimation/eskf_reference.pdf); the in-loop filter functions are in [`common/eskf16/`](#common--shared-code). |

`analysis/` and `plotting/` hold helper functions. Figures, metric tables and gain files go to the repo's [`figures/`](figures/README.md) (folders 2, 3, 4 and 6).
Do not rename `state estimation/`: several scripts refer to that folder by name.

Earlier D&C work (the first trade study, motor mixing and the first Simulink integration) is in [`historical/`](historical/README.md).

---

## integrated_model/ — Integrated Simulink Model

### `Most-Current-Sim-Build/` — current integrated model
G&N mission planning combined with the D&C vehicle model and velocity-loop controller in `gnc_uav_toolbox_DCIntegration.slx`. The folder also holds `gncc_uav_toolbox.slx`, the G&N-only model that `run_mission` flies.

Run `gn_main.m`. It initializes with `gnc_init_dcintegration.m`, then simulates, animates and plots the mission.

**The mission planner is the G&N code itself.** `gnc_init_dcintegration.m` starts from G&N's `mission_params.m` (AOI, camera, speeds, guidance settings) and calls `gn_build_mission` from `guidance_navigation/gn/`. The vehicle comes from `common/vehicle_params.m`, and the velocity-loop gains from D&C's `run_all_designs.m`. (The model's `DCController` block is a Simulink port of D&C's controller. Its attitude loop still uses its own built-in pole-placement gains, which only change by editing the model.)

`gn_main` also writes `results/mission_acceleration_attitude.csv` (time, NED acceleration, roll/pitch/yaw) from the Simulink run.

Requires Simulink, UAV Toolbox and Aerospace Blockset (the models' heading-DCM block).

### `gn_simulink_prototype/`
An earlier standalone G&N Simulink model: a serpentine search over a random AOI, in ENU coordinates. Run `run_multirotor_mission()` from that folder, or pass a seed: `run_multirotor_mission(42)`. See its [README](integrated_model/gn_simulink_prototype/README.md).

---

## common/ — shared code
**`vehicle_params.m`** defines the quadrotor once: mass, inertia, arm length, rotor and motor constants, and aerodynamics. Every part reads it, so all results describe the same vehicle:

| Part | Reads it in |
|---|---|
| G&N | `guidance_navigation/mission_params.m` (planner and power sim) |
| D&C | `quadrotor_gnc_2/run_all_designs.m` (designs, gain design, Monte Carlo, requirement tests), `quadrotor_gnc_2/motorf_robust/main_motorf_robust.m` (motors, aero) |
| Integrated | `Most-Current-Sim-Build/gnc_init_dcintegration.m` (the `C` parameter vector) |

To change the vehicle, edit only this file. **Current values are G&N's, pending confirmation of mass and inertia from the airframe team.** Controller gains are not in it: they live with the controller.

**`eskf16/`** is the 16-state error-state Kalman filter (IMU prediction, GPS and barometer updates, Pixhawk 6C / F9P sensor specs), written by the D&C team. The shared mission simulation flies it in the loop for the ESKF cases, so both the D&C robust sim and the G&N power sim use it. One copy: a change to the filter reaches every simulation.

## docs/
- `ASEN 4018-013_014 AY26-27 RFP v2.pdf`: the project RFP; `ASEN 4018-013_014 AY26-27 Lecture 1 Introduction.pdf`.
- [`requirements.pdf`](docs/requirements.pdf): the UAS requirement tables (mission, Level 1, Level 2 by subsystem).
- [`requirements_results.pdf`](docs/requirements_results.pdf): requirement vs. predicted worst case and margin, as tables for the report (same as [below](#requirements-vs-results)).
- `state_estimation/`: the ESKF derivation (`eskf_reference.pdf`, with its source in `eskf_doc_source.zip`) and `Quadrotor_ESKF_Pixhawk_CascadedPID.pdf`.

---

## Requirements vs. results

How the simulated design compares with the requirements in [`docs/requirements.pdf`](docs/requirements.pdf). The same tables, ready for the report, are in [`docs/requirements_results.pdf`](docs/requirements_results.pdf).

**Conditions:** vehicle from `common/vehicle_params.m` (3.2 kg, **pending airframe confirmation**); D&C's 11/05 gains (**not redesigned for the final vehicle; see the note at the top**); the G&N mission (1.5 m altitude, 0.45 m/s planned, 0.5 m/s speed limit on the command, reference waits for the drone when it falls behind); 3 m/s mean wind plus Dryden gusts; avionics budgeted at the full 27.5 W supply; ESKF in the loop with **RTK GPS** (the design configuration). Worst cases come from `guidance_navigation/mission_stats.m` (300 random AOIs for planning, 30 for the closed-loop sim) and from `generate_all_figures`. **Margin** is the distance to the limit as a fraction of the limit (FOS for ratio requirements); negative means not met.

### Guidance (worst case over 300 random AOIs)

| Parameter | Req. ID | Requirement / limit | Predicted (worst case) | Margin |
|---|---|---|---|---|
| AOI coverage | UAS-GNCC-13.1 | 100 % | 100 % (300 of 300) | Met |
| Marker detection | UAS-GNCC-13.3 | 100 % | 100 % (300 of 300) | Met |
| Cross-track error tolerated by lane overlap (how far the drone can stray from a lane before adjacent camera footprints stop overlapping) | UAS-GNCC-10.1 | ≥ 0.10 m (tracking limit) | 0.37 m | FOS 3.7 |
| Path computation time | UAS-GNCC-12.4 | 3 s | 0.04 s | 98.7 % |
| Path storage | UAS-GNCC-12.5 | Array and CSV | Array and CSV (`gn/write_mission_csv.m` → `figures/1_mission_planning/mission_plan_*.csv`) | Met |
| Mission time | UAS-VSYS-8 | 900 s | 201.2 s (196.8 s planned + 4.4 s slip) | 77.6 % |
| Search time | UAS-GNCC-13.2 | 180 s | 111.0 s (106.6 s planned + 4.4 s slip) | 38.3 % |
| Energy | UAS-VSYS-9 | 266 Wh usable | 43.6 Wh (longest mission + 11.1 s worst slip) | 83.6 % |
| Altitude | UAS-14 | 2.0 m ceiling | 1.58 m | 20.9 % |

### Flight envelope, power and propulsion (closed loop, RTK; worst case over 30 random AOIs unless noted)

| Parameter | Req. ID | Requirement / limit | Predicted (worst case) | Margin |
|---|---|---|---|---|
| Speed, each axis | UAS-VSYS-15 | 0.5 m/s | 0.520 m/s | −4.0 % (not met) |
| Speed, magnitude | UAS-15 | 0.5 m/s | 0.528 m/s | −5.6 % (not met) |
| Endurance | UAS-7, UAS-VSYS-9 | 15 min | 21.2 min | 41.1 % |
| Hover endurance | UAS-VSYS-11 | 15 min | 21.2 min | 41.2 % |
| 15-min flight energy | UAS-VSYS-9 | 266 Wh usable | 199.3 Wh (15.6-min mission) | 25.1 % |
| Propulsion power | UAS-VSYS-9.1 | 928 W supply | 772 W peak demand | 16.8 % |
| Avionics power | UAS-VSYS-9.2 | 27.5 W supply | 27.5 W budgeted | Met (at limit) |
| Thrust-to-weight | UAS-VSYS-10 | ≥ 1.5 at 7 lb | 2.88 | FOS 1.92 |
| Peak motor thrust | UAS-VSYS-12 | 22.4 N max | 8.45 N | 62.3 % |
| Takeoff weight (pending airframe) | UAS-9 | 5.6 kg | 3.2 kg | 42.9 % |

The speed limit holds the *command*; overshoot in the velocity loop (gusts, estimate noise) takes the flown speed past it. A velocity-loop gain redesign would address this; it was not done before the report deadline (see the note at the top).

The reference waits for the drone when it falls behind (`cfg.ctrl.progress`), so the drone never has to fly faster than planned to catch up. Over the same 30 runs with identical disturbances (RTK, worst case), switching it on changed:

| | Reference on the clock | Reference waits for the drone |
|---|---|---|
| Straight-path error (distance from the path) | 0.102 m | 0.095 m |
| Vertical error | 0.126 m | 0.105 m |
| Speed, each axis / magnitude | 0.565 / 0.598 m/s | 0.520 / 0.528 m/s |
| Schedule slip | 0 s | 4.4 s |
| Energy | 40.3 Wh | 41.2 Wh |

### Dynamics and control (attitude: 5° pitch/roll step, DR2 test; tracking: RTK, worst case over 30 random AOIs)

| Parameter | Req. ID | Requirement / limit | Predicted (worst case) | Margin |
|---|---|---|---|---|
| Pitch / roll rise time | UAS-GNCC-9.1, 9.2 | 1 s | 0.19 s / 0.19 s | 80.9 % |
| Pitch / roll steady-state error | UAS-GNCC-9.4, 9.5 | 15 % | 1.4 % / 1.4 % | 90.9 % |
| Pitch / roll settling time | UAS-GNCC-9.7, 9.8 | 4 s | 0.79 s / 0.77 s | 80.2 % |
| Pitch / roll overshoot | UAS-GNCC-9.10, 9.11 | 10 % of command | 9.5 % / 9.3 % (11.0 % / 10.8 % of the final value) | 5.4 % |
| Yaw rise, error, settling, overshoot | UAS-GNCC-9.3, 9.6, 9.9, 9.12 | 1 s, 10 %, 4 s, 10 % | Not simulated | — |
| Straight-path tracking | UAS-GNCC-10.1 | 0.10 m | 0.095 m, 3-D distance from the path (0.123 m to the moving reference point; median run 0.081 m) | 5.0 % |
| Vertical tracking | UAS-GNCC-10.1 | 0.10 m | 0.105 m (anywhere, incl. takeoff and landing) | −5.0 % (not met) |
| Curved-path tracking | UAS-GNCC-10.2 | 0.50 m | 0.076 m | 84.8 % |
| Final location | UAS-GNCC-10 | 0.50 m | 0.137 m (3-D, whole flight); 0.087 m at touchdown | 72.6 % |

### Navigation (ESKF in the loop, Pixhawk 6C + F9P RTK; maximum error after 5 s, reference mission)

| Parameter | Req. ID | Requirement / limit | Predicted (worst case) | Margin |
|---|---|---|---|---|
| Altitude error | UAS-GNCC-3 | ±5 cm | 5.2 cm (4.5 cm with another noise draw: marginal) | −4.0 % (not met) |
| Position error | UAS-GNCC-4 | ±10 cm | 4.5 cm | 55.0 % |
| Velocity error | UAS-GNCC-14 | ±0.05 m/s | 0.045 m/s | 10.0 % |
| Attitude error | UAS-GNCC-15 | ±0.15 rad | 0.068 rad | 54.7 % |
| Accelerometer noise (datasheet) | UAS-GNCC-5 | ±0.05 m/s² | 0.011 m/s² | 78.3 % |
| Gyro noise (datasheet) | UAS-GNCC-6 | ±0.01 rad/s | 0.0008 rad/s | 92.3 % |
| Marker location, navigation share | UAS-10 | 30 cm | 4.5 cm (camera not modeled) | 85.0 % |

The navigation rows come from one simulated flight (the reference mission), so their margins depend on the noise draw. With standalone GPS instead of RTK, position (0.24 m), altitude (0.25 m) and tracking requirements are not met; RTK is required.

**Not covered by this code** (hardware, structure or operations; verified elsewhere): UAS-1 to UAS-6, UAS-8, UAS-16, UAS-17; UAS-VSYS-1 to -7, -13, -16 to -25 (structure, mounting, thermal, wiring, removable batteries); UAS-VSYS-9.5, -9.6 (voltages); UAS-GNCC-1.x and -2.x (communications), -7 (image resolution), -11.x (manual override).

---

## AI acknowledgement

Claude Opus 5.5 was used to combine and clean the outputs of the G&N and D&C teams into a single, unified repository. This includes combining repeated code, removing unnecessary files from superseded tests and algorithms, and organizing the file structure such that the code base is easily readable.
