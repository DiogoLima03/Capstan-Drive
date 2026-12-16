%% Experiment: direction and sign check with a slow torque ramp
% The motor torque ramps linearly from 0 to dir*tau_max. Watch the setup and press
% "Stop (motor off)" when the end effector reaches the end of its travel (or the force
% is high enough). Three setups, each saved to its own file (a rerun overwrites it):
%   'free'     end effector free        -> results/run_hw_mtr_dir_r_k_check_free.mat
%              signs of theta and x_lin, effective drum radius r = dx/dtheta
%   'loadcell' end effector on load cell -> results/run_hw_mtr_dir_r_k_check_loadcell.mat
%              force sign, quasi-static transmission gain dF/dtau (ideal 1/r)
%   'spring'   end effector between the springs -> results/run_hw_mtr_dir_r_k_check_spring.mat
%              spring stiffness k = d(tau/r)/dx
% Analyse with analysis/analyse_hw_mtr_dir_r_k_check.m (choose the setup at the top).
%
% Before: run run_hw_initial_sequence once after powering the C5-E (encoder index).

clearvars; close all; clc;

% 1. Experiment settings ---------------------------------------------------------------
setup   = 'free';      % 'free'     : end effector free, springs removed
                       % 'loadcell' : end effector attached to the load cell
                       % 'spring'   : end effector between the two springs
t_hold  = 5;           % [s]  hold at tau_max before the run ends by itself

% 2. Config: defaults from default_params, then only what this test changes -------------
config = default_config();
config.sim.mode.controller      = ControllerType.Feedthrough;
config.sim.mode.refGeneration   = RefGeneration.Ramp;
config.sim.mode.inputSaturation = InputSaturation.Active;
config.hw.motor.Enable          = MotorEnable.On;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');

% ramp params (defaults: config.ref.ramp in default_params)
config.ref.ramp.dir     = +1;                           % +1 / -1: run both
config.ref.ramp.T       = 10;                           % [s]
switch setup
    case 'free',     config.ref.ramp.tau_max = 0.05;    % [Nm] only friction to overcome
    case 'loadcell', config.ref.ramp.tau_max = 0.05;    % [Nm] ~13 N on the load cell
    case 'spring',   config.ref.ramp.tau_max = 0.10;    % [Nm] ~27 N, ~27 mm at k = 1000 N/m
    otherwise, error('setup must be ''free'', ''loadcell'' or ''spring''.');
end
config.hw.motor.tau_max = config.ref.ramp.tau_max + 0.02;                         % [Nm] saturation just above the ramp
config.hw.var.sim_time  = config.ref.t_start + config.ref.ramp.T + t_hold;        % [s]
config.exp.dir = config.ref.ramp.dir;   % numbers only in config (text breaks the Simulink parameters)
assignin('base', 'config', config);

% 3. Checks ----------------------------------------------------------------------------
check_startup();
fprintf('\nRamp to %+.3f Nm in %.0f s (%s setup), run time %.0f s.\n', config.ref.ramp.dir*config.ref.ramp.tau_max, config.ref.ramp.T, setup, config.hw.var.sim_time);
switch setup
    case 'free'
        fprintf(2, '  !! End effector FREE, nothing in its way. Press Stop when it reaches the end of travel.\n');
    case 'loadcell'
        fprintf(2, '  !! End effector on the LOAD CELL, load cell unloaded at the start (first %.0f s = zero).\n', config.ref.t_start);
    case 'spring'
        fprintf(2, '  !! End effector between the SPRINGS, at rest at the start. Press Stop before an end stop.\n');
end
fprintf(2, '  !! Keep a hand near the Nucleo RESET.\n');
if ~strcmpi(strtrim(input('  Type y to start: ', 's')), 'y'), return; end

% 4. Run with a Stop button ------------------------------------------------------------
mdl = 'capstan_main';
fig = stop_window(mdl, 'Direction check');
cleanup = onCleanup(@() close_if_valid(fig));
data = run_hw(config, mdl);
set_startup_cmd(mdl, 0);                                 % back to normal for the next run
close_if_valid(fig);

[resDir, resName] = fileparts(setup_results(mfilename('fullpath'), false));
outFile = fullfile(resDir, sprintf('%s_%s.mat', resName, setup));   % one file per setup, rerun overwrites
save(outFile, 'data', 'config', 'setup');
log_saved_result(outFile);

% --- local functions -------------------------------------------------------------------
function close_if_valid(fig)
if ~isempty(fig) && isvalid(fig), delete(fig); end
end
