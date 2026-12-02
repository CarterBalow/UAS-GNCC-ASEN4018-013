# Historical

Earlier versions of the work, kept for reference. Nothing in the current project calls anything in this folder, and none of it is on the MATLAB path unless you add it.

| Folder | What it is | Replaced by |
|---|---|---|
| `quadrotor_gnc_v1/` | Liam's first body-tilt vs. thrust-vectoring trade study, with placeholder small-drone parameters (0.068 kg) | `dynamics_control/quadrotor_gnc_2/` |
| `dc_integration/` | Sovann's first (10/26) D&C Simulink integration, `gnc_uav_toolbox_DCIntegration.slx`, with its init script and the early search planner (`gn_buildSearch.m`) it calls. Runs from this folder (its init adds paths relative to the current folder). | `integrated_model/Most-Current-Sim-Build/` |
| `motor_mixing/` | Sovann's motor-mixing derivation scripts (`DesignsForMatrix.m`, `MotorMixing.m`). `DesignsForMatrix.m` still reads `common/vehicle_params.m`. | `dynamics_control/quadrotor_gnc_2/mixing/ComputeMotorForces.m` |
| `gn_simulink_model/` | Carter's copy of the G&N Simulink model `gncc_uav_toolbox.slx` | Andrei's newer copy in `integrated_model/Most-Current-Sim-Build/`, which `run_mission` now uses |
| `mission_profiles/` | `mission_vel_acc.xlsx`, an older 139 s mission profile the D&C robust sim could fly | The G&N planner's mission (`LoadMission` `'gn'`) |

Two of these models share a file name with a current model (`gncc_uav_toolbox.slx`, `gnc_uav_toolbox_DCIntegration.slx`). Don't put this folder and `integrated_model/Most-Current-Sim-Build/` on the path at the same time.
