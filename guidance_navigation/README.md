# Guidance & Navigation

This folder has three parts:

- **Mission planning.** A boustrophedon (lawnmower) search over an area of interest (AOI), smoothed into five flight stages: takeoff, transit, search, return, and landing.
- **A Simulink model** that flies the planned mission (Andrei's `gncc_uav_toolbox.slx` in `integrated_model/Most-Current-Sim-Build/`; `run_mission` adds that folder to the path).
- **A power simulation** (`power/`) that flies the mission closed loop and turns the motor forces into battery energy.

All coordinates are local NED (North, East, Down). Units are SI. Variable names carry their units as suffixes (`_m`, `_mps`, `_mps2`, `_rad`, `_s`, `_N`, `_W`, ...).

## Quick start

| What | How |
|---|---|
| Plan a mission and plot it | Run `run_mission` |
| Also run the Simulink model | Set `cfg.run.simulink = true` in `mission_params` |
| Also run the power simulation | Set `cfg.run.power = true` in `mission_params` |
| Power simulation by itself | `addpath power; power_sim` |
| Use a random AOI | Set `cfg.run.random_aoi = true` in `mission_params` |
| Search-time and tracking-error statistics | Run `mission_stats` |
| Long-flight battery check | Run `power/long_flight_power` |

All inputs live in `mission_params.m`. To use any polygon as the AOI, set `cfg.aoiPoly`, a 2xN array of [N; E] points. The lanes are planned over the AOI grown by `cfg.aoiBuffer` (0.5 m) across the lanes, so the outer lanes still cover the border with tracking error. A rectangle with lanes along its sides skips this, because lane overlap alone covers its edges. With `cfg.laneExtend`, each lane runs one turn radius (v²/a) past the boundary at both ends, so the turns between lanes happen outside it.

## How the pieces connect

```
mission_params -> gn_init (cfg)
  └─ gn_build_mission(cfg)
       └─ plan_mission
            ├─ search_boustrophedon    lane waypoints over the AOI
            └─ smooth_path             corner-rounded, speed/accel-limited trajectory per stage
                                    -> mission struct

At run time (MATLAB loop or Simulink):
  mission_sequencer   current stage and time in that stage
  mission_eval        reference p, v, a, yaw for that stage   (uses traj_eval)
```

## Top-level files

| File | Purpose |
|---|---|
| `run_mission.m` | Main script. Plans the mission, prints a summary and coverage, and plots the waypoint plan, the smoothed path, speed/acceleration by stage, and waypoints vs. smoothed path. Optionally flies the marker scenario, the Simulink model and the power simulation. |
| `mission_params.m` | Every input, returned as `cfg`. Flat fields feed the planner and Simulink; grouped structs (`cfg.drone`, `cfg.wind`, ...) feed the power simulation. |
| `mission_stats.m` | Search and mission times over 300 random AOIs (full search and marker found), and max tracking error on straight and curved flight over 30 closed-loop runs per case. |
| (Simulink model) | `integrated_model/Most-Current-Sim-Build/gncc_uav_toolbox.slx` (UAV Toolbox multirotor) flies the mission; `gn_init` sets up its workspace. The earlier G&N copy is in `historical/gn_simulink_model/`. |

## Mission planning (`gn/`)

| File | Purpose |
|---|---|
| `gn_init.m` | Loads `cfg`, plans the mission, and defines the workspace variables and bus objects the Simulink model reads. |
| `gn_build_mission.m` | `cfg` to mission: search waypoints, key points, the `mission` struct, and the raw planner output. |
| `plan_mission.m` | One smoothed trajectory per flight stage, each starting and ending at rest. |
| `buffer_aoi.m` | Grows the AOI across the lanes (or in every direction) to give the area the lanes are planned over. |
| `search_boustrophedon.m` | Coverage path over a simple polygon: lane spacing from the camera footprint, automatic or fixed lane heading, transits around the area, lanes grown to the AOI extent within their strip, optional lane overrun. |
| `smooth_path.m` | Waypoints to a smooth trajectory: arcs of radius v²/a at corners, bulb turns outside corners sharper than 127°, trapezoidal speed on lines. |
| `traj_eval.m` | p, v, a, and yaw at time t on a `smooth_path` trajectory. |
| `mission_eval.m` | p, v, a, and yaw for a stage at a time since that stage began. |
| `mission_sequencer.m` | Stage state machine: idle → takeoff → transit → search → return → landing → landed. |
| `marker_halt.m` | Marker scenario: stop when the marker enters the camera footprint, fly above it, hover, return home. |
| `coverage_check.m` | Fraction of the AOI seen by the camera footprint along a track, and the worst-case margin before a gap opens. |
| `sample_mission.m` | Samples the mission reference from takeoff to landed. |
| `write_mission_csv.m` | Saves the plan as CSV (UAS-GNCC-12.5) to `figures/1_mission_planning/`. Called by `run_mission`. `mission_plan_smoothed_waypoints.csv` is the file for avionics: the smoothed path thinned to the fewest points within 2 cm of it, in local NED from the takeoff point (PX4 offboard frame), with planned arrival time, velocity feed-forward, leg speed, yaw (rad), hold time and distance flown. The flight computer should advance along the list as the drone gets there, not strictly on `t_s`: if it falls behind, the setpoint waits for it (the rule the simulation uses), so it never has to fly faster than `leg_speed_mps` to catch up. `mission_plan_waypoints.csv` holds the planner corners (not smoothed); `mission_plan_trajectory.csv` the reference at every controller step. |
| `random_aoi.m`, `random_marker.m`, `poly_dist.m` | Random AOI and marker placement for `run_mission` and `mission_stats`. |

All `%#codegen` functions can be used directly in MATLAB Function blocks.

## Power simulation (`power/`)

The planned mission is flown by the project's one closed-loop mission simulation, `dynamics_control/quadrotor_gnc_2/motorf_robust/SimulateMission.m`, which D&C's robust mission sim also uses: velocity command (the mission velocity plus a position correction; the reference point waits for the drone when it falls behind, `cfg.ctrl.progress`, and the speed limit `cfg.ctrl.v_cap` applies to the whole vector) → D&C's body-tilt cascade controller (`ClosedLoopController.m`, with D&C's tuned gains from `run_all_designs.m`) → motor mixer → motor saturation and lag → nonlinear EOM with wind, gust and drag (RK4, 250 Hz). The test conditions are set in `mission_params.m`: mean wind and Dryden gusts (`cfg.wind`), estimate noise (`cfg.noise`), the ESKF (`cfg.eskf`) and five cases (`cfg.cases`): ideal; wind + gusts; wind + gusts + noise; wind + gusts + ESKF with standalone GPS; wind + gusts + ESKF with RTK GPS. In the ESKF cases the controller sees the estimate of a 16-state error-state Kalman filter (`common/eskf16/` at the repo root, from the D&C team) driven by simulated IMU, baro and GPS. `power_sim.m` then converts the motor forces to electrical power and battery use.

| File | Purpose |
|---|---|
| `power_sim.m` | Driver: `results = power_sim(cfg)`. Flies every case with `SimulateMission`, then adds the power model. Prints force, estimate-error and power tables; writes figures and a CSV to the repo's `figures/5_power_battery/`. |
| `motor_power.m` | Per-motor power from thrust, P = P_hover·(f/f_hover)^n. |
| `long_flight_power.m` | Square AOI sized for a ~15 min mission, flown for the battery margin. |
| `plot_motor_forces.m`, `plot_mission_power.m`, `plot_mission_tw.m`, `plot_noise_filter.m` | Figures: motor forces and tracking, power and energy, thrust-to-weight, sensor noise vs. filtered estimate. |
| `plot_colors.m`, `save_figure.m` | Shared palette; PNG export with a light theme. |
| `Weight and Power.xlsx` | Weight and power budget. Sheet3 gives hover and 1.5×-hover power and avionics power for each AUW. |

### Power model

From the 3.2 kg row of Sheet3: hover is 800 gf per rotor and 727 W for all four motors; 1.5× hover thrust takes 1240 W, so n = ln(1240/727)/ln(1.5) ≈ 1.32, within ±4% of the sheet's motor data. A constant 20 W of avionics is added. The battery is 15000 mAh 6S at 3.7 V per cell, 80% usable: about 266 Wh.

Because the speed limit is 0.45 m/s, power stays close to hover for the whole flight, so mission energy is roughly 750 W × flight time.

**Known limitation:** the inertias in `mission_params.m` are from the earlier, lighter (~2.4 kg) vehicle; only the mass is 3.2 kg.

## Generated / ignored

`slprj/` and `*.slxc` are Simulink build caches, listed in `.gitignore`. Figures are saved to the repo's `figures/` folder: `1_mission_planning/` (run_mission) and `5_power_battery/` (power sim).
