%% Experiment: linear encoder test (motor off)
% Logs x_lin (LM13 linear encoder) while you move the end effector by hand, e.g. to
% check repeatability. Motor stays off. Analyse with analysis/analyse_hw_lin_enc_verify.m

clearvars; close all; clc;

% 1. Config (modes BEFORE apply_sim_config: it creates the variant selectors)
config = default_config();
config.sim.mode.controller    = ControllerType.None;   % torque 0
config.sim.mode.refGeneration = RefGeneration.Constant;
config.hw.motor.Enable        = MotorEnable.Off;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');
config.hw.var.sim_time = 10;                             % [s] finite, or inf and click STOP

% 2. Checks (motor stays off here, so this is only a reminder)
check_startup();

% 3. Run in hardware
data = run_hw(config);

% 4. Save results and the exact configuration used
outFile = setup_results(mfilename('fullpath'), true);
save(outFile, 'data', 'config');
log_saved_result(outFile);
