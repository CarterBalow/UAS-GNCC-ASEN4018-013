# Figures

Every figure the project's scripts produce, in report order. Each script saves into its folder here, so re-running it updates these files. Metric tables (`.csv`) and gain files (`.txt`) are saved next to the figures they belong to.

**To regenerate everything:** run `generate_all_figures` from the repo root in MATLAB (about 3.5 minutes; `generate_all_figures('quick')` skips the Monte Carlo and long-flight runs). It runs every script below in order, keeps going if one fails, and finishes with a summary plus a list of any files here it did not rewrite. Gain tuning (`design_gains.m`, `tune_gains*.m`) is not part of it, because those rewrite the gains in `run_all_designs.m`.

| Folder | What's in it | Made by |
|---|---|---|
| [`1_mission_planning/`](1_mission_planning) | Waypoint plan, smoothed path, speed and acceleration by stage, NED velocity/acceleration | `guidance_navigation/run_mission.m` |
| [`2_control_design/`](2_control_design) | Body-tilt vs. thrust-vectoring designs: step and transient responses, root locus, tracking, path error in wind; Monte Carlo; designed/tuned gain sets (`*_gains*.txt`) | `dynamics_control/quadrotor_gnc_2/`: `run_all_designs.m`, `main_quadrotor_sim*.m`, `design_gains.m`, `tune_gains*.m`, `monte_carlo.m`, `compare_bodytilt_vs_thrustvec.m`, `test_yz_control.m` |
| [`3_requirement_tests/`](3_requirement_tests) | DR1 pitch-rate disturbance; DR2 wind response and attitude steps, with metric tables | `dynamics_control/quadrotor_gnc_2/`: `DR1 test response/dr1_pitch_rate_disturbance.m`, `DR2_wind_response.m` |
| [`4_mission_simulation/`](4_mission_simulation) | Full mission flown closed loop (wind, gusts, noise, ESKF in the loop): motor forces, tracking error, case comparison, 3-D flight paths, in-loop ESKF error | `dynamics_control/quadrotor_gnc_2/motorf_robust/main_motorf_robust.m` |
| [`5_power_battery/`](5_power_battery) | Same mission sim, turned into motor forces, power draw, energy, thrust-to-weight; long-flight battery check (`long_flight/`) | `guidance_navigation/power/power_sim.m` (or `run_mission.m` with `cfg.run.power = true`), `guidance_navigation/power/long_flight_power.m` |
| [`6_state_estimation/`](6_state_estimation) | Standalone ESKF analysis: position/velocity/attitude/bias errors, consistency (NEES), standalone GPS vs. RTK | `dynamics_control/quadrotor_gnc_2/state estimation/Extended_Kalman_filter_quadrotor.m` |
| [`7_integrated_model/`](7_integrated_model) | Simulink G&N prototype verification run (seed 42) | `integrated_model/gn_simulink_prototype/` |

Folders 4 and 5 come from the same simulation (`SimulateMission.m`), so their tracking and motor-force results match.
