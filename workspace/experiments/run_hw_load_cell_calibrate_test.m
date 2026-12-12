%% Experiment: load cell calibration (motor off)
% Logs the load cell force while known weights are hung on it (no load first, then the
% weight). Motor stays off. Analyse with analysis/analyse_hw_load_cell_calibrate_test.m

clearvars; close all; clc;

% 1. Config (modes BEFORE apply_sim_config: it creates the variant selectors)
config = default_config();
config.sim.mode.controller    = ControllerType.None;   % torque 0
config.sim.mode.refGeneration = RefGeneration.Constant;
config.hw.motor.Enable        = MotorEnable.Off;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');
config.hw.var.sim_time = 70;                             % [s] finite, or inf and click STOP

% 2. Checks (motor stays off here, so this is only a reminder)
check_startup();

% 3. Run in hardware
data = run_hw(config);

% 4. Save results and the exact configuration used
outFile = setup_results(mfilename('fullpath'), true);
save(outFile, 'data', 'config');
log_saved_result(outFile);
