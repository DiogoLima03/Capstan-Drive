%% Experiment: general motor test (constant torque)
% Applies a constant motor torque config.ref.constant.tau after config.ref.t_start s,
% for quick checks of the drive, EtherCAT and the sensors. Not saved.
% Setup: start-up sequence done (encoder index), end effector free or as needed.

clearvars; close all; clc;

% 1. Config (modes BEFORE apply_sim_config: it creates the variant selectors)
config = default_config();
config.sim.mode.controller      = ControllerType.Feedforward;  % reference -> motor torque
config.sim.mode.refGeneration   = RefGeneration.Constant;
config.sim.mode.inputSaturation = InputSaturation.Active;      % limit config.hw.motor.tau_max
config.ref.constant.tau         = 0;                           % [mNm]
config.hw.motor.tau_max         = 100;                         % [mNm]
config.hw.motor.Enable          = MotorEnable.On;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');
config.hw.var.sim_time = 15;                                   % [s]

% 2. Checks
check_startup();

% 3. Run in hardware
data = run_hw(config);
