# ASEN 4018 — DROIDS UAS: Guidance, Navigation & Control

Code for the UAS (quadrotor) half of the DROIDS project, ASEN 4018 Senior Design, Section 013. The quadrotor flies to an area of interest, searches it for an ArUco marker, and returns home.

The repo has three parts, one for each piece of the GNC work, plus shared code in `common/`, `docs/` and `archive/`.

```
guidance_navigation/   G&N: mission planning, search pattern, trajectories, power  (Carter)
dynamics_control/      D&C: vehicle dynamics, controllers, motor mixing, state estimation  (Liam, Sovann)
integrated_model/      Simulink: G&N and D&C combined in one closed-loop model  (Andrei)
common/                shared by every part: the vehicle definition and the ESKF
docs/                  RFP, lecture slides, RFP summary
archive/               editor autosaves, Simulink caches, and unused files (kept, not deleted)
```

Every script finds its files relative to its own folder, so each part runs from wherever the repo is cloned.

---

## guidance_navigation/ — Guidance & Navigation

This part plans the mission (takeoff, transit, boustrophedon search over a polygonal area of interest, return, land). It then smooths the path into a trajectory, checks coverage, and estimates power and battery energy.

| Run | What it does |
|---|---|
| `run_mission.m` | Entry point. Plans and plots the mission. Can also fly the Simulink model, the power sim, and the marker scenario. |
| `mission_params.m` | All settings. The `cfg.run` flags choose what `run_mission` runs. |

- `gn/` holds the planning code: search pattern, path smoothing, sequencer, coverage checks.
- `power/` holds the closed-loop motor-force and power-draw sim. It flies D&C's controller (`ClosedLoopController.m`, with D&C's tuned gains), and its ESKF cases use D&C's filter from [`common/eskf16/`](#common--shared-code).
- [guidance_navigation/README.md](guidance_navigation/README.md) describes every file.

Requires Simulink, UAV Toolbox, Stateflow and Aerospace Blockset.

---

## dynamics_control/ — Dynamics & Control

### `quadrotor_gnc_2/` — current D&C code (Liam)
Cascade PID control of body-tilt and thrust-vectoring quadrotor designs. Includes gain design and tuning, robustness checks, disturbance tests, and a 16-state error-state Kalman filter (ESKF).

**`control/ClosedLoopController.m` (body tilt) is the project's flight controller.** Its tuned gains (the `GB` block in `run_all_designs.m`) are used by the D&C robust sim, the G&N power sim and the integrated Simulink model's velocity loop. Retune here, and every part picks up the new gains.

| Run | What it does |
|---|---|
| `run_all_designs.m` | Runs body tilt, thrust-vec (common tilt) and thrust-vec (separate tilt) on the same case. Its SETTINGS block holds the shared vehicle parameters and gains. |
| `main_quadrotor_sim*.m` | Runs one design on its own. |
| `design_gains.m`, `tune_gains.m`, `tune_gains_robust.m` | Gain design, and pattern-search tuning (ideal and robust). |
| `monte_carlo.m` | Robustness check on randomized targets, attitudes and vehicle parameters. |
| `DR2_wind_response.m`, `DR1 test response/` | Tests for the DR1 and DR2 requirements. |
| `motorf_robust/main_motorf_robust.m` | Per-motor thrust over the full mission with wind, gusts, sensor noise and motor lag, with the ESKF in the loop. By default (`SIM.mission = 'gn'`) it flies the mission straight from the G&N planner, the same one the G&N power sim flies. `'acc_att'` (the Simulink CSV) and `'vel_acc'` are still available. |
| `state estimation/Extended_Kalman_filter_quadrotor.m` | ESKF for the Pixhawk 6C IMU, barometer and F9P GNSS. The derivation is in `eskf_reference.pdf`. The in-loop filter functions it describes are in [`common/eskf16/`](#common--shared-code). |

`analysis/` and `plotting/` hold helper functions. Output goes to the `figures/` folders.
Do not rename `state estimation/`: several scripts refer to that folder by name.

### `quadrotor_gnc/` — first version (Liam)
Early body-tilt vs. thrust-vectoring trade study. It uses placeholder vehicle parameters (small-drone values, not the DROIDS vehicle). Run `main_quadrotor_sim.m` or `main_quadrotor_sim_thrustvec.m`.

### `motor_mixing/` (Sovann)
- `DesignsForMatrix.m` loads the vehicle parameters (from `common/vehicle_params.m`) and the gains.
- `MotorMixing.m` builds the mixing matrix that maps thrust and moments to the four motor forces.

Both are scripts: they read and write workspace variables.

### `dc_integration/` (Sovann)
The first version (10/26) of the D&C Simulink integration. **It is superseded by** the version in `integrated_model/Most-Current-Sim-Build/`, which has updated vehicle parameters and the new mission planner. Its init script calls `gn_buildSearch`, which lives in `integrated_model/Most-Current-Sim-Build/`.

---

## integrated_model/ — Integrated Simulink Model

### `Most-Current-Sim-Build/` — current integrated model (Andrei)
G&N mission planning combined with the D&C vehicle model and velocity-loop controller in `gnc_uav_toolbox_DCIntegration.slx`.

Run `gn_main.m`. It initializes with `gnc_init_dcintegration.m`, then simulates, animates and plots the mission. It works from any Current Folder.

**The mission planner is the G&N code itself.** `gnc_init_dcintegration.m` starts from G&N's `mission_params.m` (AOI, camera, speeds, guidance settings) and calls `gn_build_mission` from `guidance_navigation/gn/`. The vehicle comes from `common/vehicle_params.m`, and the velocity-loop gains from D&C's `run_all_designs.m`. A change to the planner, the mission or the gains shows up here with nothing to copy. (The model's `DCController` block is a Simulink port of D&C's controller. Its attitude loop still uses its own built-in pole-placement gains, which only change by editing the model.) (The build used to carry its own 11/03 copies of the planner; they are in `archive/`.)

`gn_main` also writes `results/mission_acceleration_attitude.csv`, which contains time, NED acceleration, and roll/pitch/yaw. **This is the truth input for Liam's ESKF** (`dynamics_control/quadrotor_gnc_2/state estimation/`).

Requires Simulink, UAV Toolbox and Aerospace Blockset (the model's heading-DCM block).

### `gn_simulink_prototype/` (Andrei)
An earlier standalone G&N Simulink model: a serpentine search over a random AOI, in ENU coordinates. Run `run_multirotor_mission()` from that folder, or pass a seed: `run_multirotor_mission(42)`. See its [README](integrated_model/gn_simulink_prototype/README.md).

---

## docs/
- `ASEN 4018-013_014 AY26-27 RFP v2.pdf`: the project RFP.
- `ASEN 4018-013_014 AY26-27 Lecture 1 Introduction.pdf`
- [RFP_summary.md](docs/RFP_summary.md): a summary of the RFP requirements relevant to GNC.

## archive/
Files that aren't part of any run path, moved here instead of being deleted. Each file sits under its original folder path.

| File | What it is |
|---|---|
| `*.asv` | MATLAB editor autosaves |
| `*.slxc` | Simulink cache files, regenerated on every run |
| `sdhjfds` | A placeholder file |
| `quadrotor_gnc_2/figures.zip` | An older (11/05) copy of `figures/` |
| `quadrotor_gnc_2/matlab_workspace.mat` | A saved workspace that no script loads |
| `quadrotor_gnc_2/state estimation/Model_Predictive_controller_quadrotor.m` | An empty placeholder |
| `guidance_navigation/power/eskf16/` | G&N's old copy of the ESKF, byte-identical to `common/eskf16/` |
| `guidance_navigation/power/closed_loop_controller.m` | G&N's earlier copy of the body-tilt controller (interim pole-placement gains), replaced by D&C's `ClosedLoopController.m` |
| `integrated_model/Most-Current-Sim-Build/{gn_build_mission, plan_mission, search_boustrophedon, smooth_path}.m` | 11/03 copies of the G&N planner, replaced by `guidance_navigation/gn/` |
| `integrated_model/Most-Current-Sim-Build/gn_init.m` | An early init script (placeholder 1.5 kg vehicle) that `gn_main` no longer calls |

## common/ — shared code
**`vehicle_params.m`** defines the quadrotor once: mass, inertia, arm length, rotor and motor constants, and aerodynamics. Every part reads it, so all results describe the same vehicle:

| Part | Reads it in |
|---|---|
| G&N | `guidance_navigation/mission_params.m` (planner and power sim) |
| D&C | `quadrotor_gnc_2/run_all_designs.m` (designs, tuning, Monte Carlo, DR tests), `quadrotor_gnc_2/motorf_robust/main_motorf_robust.m` (motors, aero), `motor_mixing/DesignsForMatrix.m` |
| Integrated | `Most-Current-Sim-Build/gnc_init_dcintegration.m` (the `C` parameter vector) |

To change the vehicle, edit only this file. **Current values are G&N's, pending confirmation of mass and inertia from the airframe team.** Controller gains are not in it: each controller keeps its own. The earlier `quadrotor_gnc/` (v1) and `dc_integration/` are left with their original values.

**`eskf16/`** is the 16-state error-state Kalman filter (IMU prediction, GPS and barometer updates, Pixhawk 6C / F9P sensor specs), written by the D&C team. Both teams fly it in the loop:

| Part | Script | Cases |
|---|---|---|
| D&C | `dynamics_control/quadrotor_gnc_2/motorf_robust/main_motorf_robust.m`, `doc_eskf_snapshots.m` | ESKF with standalone GPS and with RTK |
| G&N | `guidance_navigation/power/power_sim.m` | the ESKF cases in `cfg.cases` (`mission_params.m`) |

Each of those scripts adds `common/eskf16/` to the path itself, so there's nothing to set up. There is one copy: a change to the filter reaches both teams' simulations. The derivation is in `dynamics_control/quadrotor_gnc_2/state estimation/eskf_reference.pdf`.
