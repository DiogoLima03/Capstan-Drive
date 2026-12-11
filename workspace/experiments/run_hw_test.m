%% Experiment: Read Sensors from MCU

clearvars; close all; clc;

% 1. Load config
config = default_config();
apply_sim_config(config, 'default_params');
config.hw.var.sim_time = 15;                         % finite, so the script ends by itself or "inf", click STOP to finish
config.hw.motor.Enable = MotorEnable.On;

% 2. Run in Hardware
data = run_hw(config);                              

% % 3. Save simulation results and exact configuration used
% outFile = setup_results(mfilename('fullpath'));    % Experiment paths relative to this script's location
% save(outFile, 'data', 'config');
% log_saved_result(outFile);

