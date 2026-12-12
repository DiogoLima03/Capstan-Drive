%% Experiment: read all sensors (motor off)
% Logs angle (AS5047P), x_lin (linear encoder) and force (load cell) at rest or while
% moving the end effector by hand. Motor stays off. Analyse with analysis/analyse_hw_read_sensors.m

clearvars; close all; clc;

% 1. Config (modes BEFORE apply_sim_config: it creates the variant selectors)
config = default_config();
config.sim.mode.controller    = ControllerType.None;   % torque 0
config.sim.mode.refGeneration = RefGeneration.Constant;
config.hw.motor.Enable        = MotorEnable.Off;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');
config.hw.var.sim_time = 15;                             % [s] finite, or inf and click STOP

% 2. Checks (motor stays off here, so this is only a reminder)
check_startup();

% 3. Run in hardware
data = run_hw(config);

% 4. Save results and the exact configuration used
outFile = setup_results(mfilename('fullpath'), true);
save(outFile, 'data', 'config');
log_saved_result(outFile);
