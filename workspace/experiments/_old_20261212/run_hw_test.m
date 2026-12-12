%% Experiment: General test script

clearvars; close all; clc;

% 1. Load config
config = default_config();
apply_sim_config(config, 'default_params');

% specific experiment config:
config.hw.var.sim_time = 15;
config.hw.motor.Enable = MotorEnable.On;
config.sim.mode.controller = ControllerType.Feedforward;
config.sim.mode.refGeneration = RefGeneration.Constant;
config.ref.constant.tau = 0; % [mNm]

% 2. Run in Hardware
data = run_hw(config);                              

% % 3. Save simulation results and exact configuration used
% outFile = setup_results(mfilename('fullpath'));    % Experiment paths relative to this script's location
% save(outFile, 'data', 'config');
% log_saved_result(outFile);

