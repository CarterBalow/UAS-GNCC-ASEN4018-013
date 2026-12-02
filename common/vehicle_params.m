function V = vehicle_params()
%VEHICLE_PARAMS  The DROIDS quadrotor, defined once for the whole repo.
%   V = vehicle_params() returns the airframe, motor and aerodynamic constants.
%   Every part reads these values from here:
%     guidance_navigation/mission_params.m                (G&N planner + power sim)
%     dynamics_control/quadrotor_gnc_2/run_all_designs.m  (D&C designs, tuning, Monte Carlo)
%     dynamics_control/quadrotor_gnc_2/motorf_robust/     (D&C robust mission sim)
%     historical/motor_mixing/DesignsForMatrix.m          (earlier motor-mixing script)
%     integrated_model/Most-Current-Sim-Build/gnc_init_dcintegration.m  (Simulink)
%
%   STATUS (2026-12-02): G&N's values, used for now. Mass and inertia still need to
%   be confirmed by the airframe team. Change them here only.
%   SI units; body axes FRD; NED world frame.

    %% Mass
    V.g = 9.81;                 % m/s^2
    V.m = 3.2;                  % kg, all-up weight (any value within Weight and Power.xlsx Sheet3; interpolated)

    %% Inertia (TO CONFIRM: these are from the earlier, lighter vehicle)
    V.Ix = 0.0045813;           % kg m^2
    V.Iy = 0.0045833;           % kg m^2
    V.Iz = 0.0080147;           % kg m^2

    %% Geometry and rotor constants
    V.d  = 0.18785;             % m, arm length (center to rotor)
    V.km = 0.0045;              % m, yaw torque per unit thrust
    V.mu = 2e-6;                % N m/(rad/s)^2, rotational drag

    %% Motors: EMAX ECO III 2807 1300KV, AVIA 7035 3-blade, 6S
    V.f_max = 22.4;             % N, full-throttle thrust per motor (2290 g)
    V.f_min = 0;                % N, motors can't push down
    V.tau_m = 0.04;             % s, spin-up time constant (assumed)
    V.kT    = 3.27e-6;          % N/(rad/s)^2, fit of f = kT*Omega^2 to the thrust table

    %% Aerodynamics (assumed; measure the frontal area from CAD)
    V.rho  = 1.03;              % kg/m^3, air density (Boulder, ~1650 m)
    V.Cd   = 1.0;               % body drag coefficient (bluff frame)
    V.area = 0.04;              % m^2, frontal area
    V.r_cp = [0; 0; -0.02];     % m, center of pressure relative to the CG (2 cm above)
    V.nu   = 0.5*V.rho*V.Cd*V.area;   % N/(m/s)^2, translational drag
end
