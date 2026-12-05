function P = mk4s_params()
%MK4S_PARAMS  All tunable parameters for the Prusa MK4S PPP control study.
%   Units are SI internally (m, s, kg, N). Axis order is always [X; Y; Z].
%   Values marked (EST) are engineering estimates, not measurements.
%   Verify firmware limits on your printer with M503.

mm = 1e-3;

%% ---- Simulation timing ------------------------------------------------
P.Ts   = 1e-3;     % controller sample time [s] (1 kHz)
P.nsub = 10;       % plant integration sub-steps per controller sample

%% ---- Nominal mechanical model (what the controller "knows") -----------
P.axis_names = {'X','Y','Z'};
P.m_nom  = [0.5; 1.0; 2.0];     % moving mass [kg]            (EST)
P.b_nom  = [3;   5;   10 ];     % viscous friction [N*s/m]    (EST)
P.Fc_nom = [0.3; 0.6; 1.0];     % Coulomb friction [N]        (EST)

%% ---- "True" plant = nominal * scale (model mismatch) ------------------
% Mismatch between the controller's design model and the real machine is
% what makes axis dynamics differ, which is where CCC can help. Set all
% scales to 1 to simulate a perfectly matched machine.
P.plant.m_scale  = [1.25; 0.90; 1.0];
P.plant.b_scale  = [1.30; 0.80; 1.0];
P.plant.Fc_scale = [1.50; 1.00; 1.0];
P.plant.vs       = 1e-3;        % tanh smoothing velocity for Coulomb [m/s]

%% ---- Machine limits ---------------------------------------------------
P.lim.vmax = [200; 200; 12]*mm;       % firmware max feedrate [m/s]  (M203)
P.lim.amax = [2500; 2500; 200]*mm;    % firmware max accel [m/s^2]   (M201, EST)
% Actuator force limits from motor torque and transmission
Tmax    = 0.25;                       % usable stepper torque [N*m] (EST, derated)
r_belt  = 40*mm/(2*pi);               % GT2 20T pulley, 40 mm/rev
lead    = 8*mm;                       % Z lead screw pitch [m/rev]
eta_z   = 0.4;                        % lead screw efficiency       (EST)
P.lim.Fmax = [Tmax/r_belt; Tmax/r_belt; 2*Tmax*eta_z/(lead/(2*pi))];

%% ---- Sensor -----------------------------------------------------------
% NOTE: the real MK4S is open-loop (no position encoders). This models an
% idealised position sensor at step resolution so closed-loop control can
% be studied.
P.sensor.q         = [12.5e-6; 12.5e-6; 2.5e-6];  % position resolution [m]
P.sensor.noise_std = 0;                            % extra Gaussian noise [m]

%% ---- Controller -------------------------------------------------------
P.ctrl.fbw_hz = [10; 10; 6];   % design closed-loop bandwidth per axis [Hz]
P.ctrl.Tf     = 2e-3;          % derivative filter time constant [s]
P.ctrl.Tt     = 0.05;          % anti-windup tracking time constant [s]
P.ctrl.delay  = 1;             % control computation delay [samples] (0 or 1)
P.ctrl.ff_on  = false;         % add model-based velocity/accel feedforward
% Contour (cross-coupling) controller gains, relative to mean XY axis gains
P.ctrl.ccc.kp_ratio = 1.0;
P.ctrl.ccc.kd_ratio = 1.0;

%% ---- Trajectories -----------------------------------------------------
P.traj.feed         = 50*mm;    % path speed [m/s]
P.traj.accel        = 500*mm;   % path accel/decel [m/s^2]
P.traj.corner_speed = 0;        % speed through square corners [m/s] (0 = stop)
P.traj.settle       = 0.3;      % hold time at end of path [s]

P.traj.circle.R      = 20*mm;
P.traj.circle.laps   = 1;
P.traj.circle.center = [0; 0; 0];

P.traj.square.side   = 40*mm;

P.traj.helix.R       = 20*mm;
P.traj.helix.pitch   = 2*mm;
P.traj.helix.height  = 10*mm;
P.traj.helix.center  = [0; 0; 0];
end
