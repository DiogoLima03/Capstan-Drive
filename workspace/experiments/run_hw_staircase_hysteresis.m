%% Experiment: static hysteresis with a torque staircase
% Motor torque steps 0 -> +tau_max -> 0 -> -tau_max -> 0 (n_steps per quarter, n_loops times)
% and is held t_hold s at every level. The settled value at each level, reached once going
% up and once going down, gives the static hysteresis without inertia/damping effects.
% Two setups (choose below), every run saved with a time stamp:
%   'loadcell' end effector on the load cell -> force vs torque
%   'spring'   end effector between the springs -> x_lin (and force) vs torque
% Analyse with analysis/analyse_hw_staircase_hysteresis.m (same setup at the top).
%
% Before: run run_hw_initial_sequence once after powering the C5-E (encoder index).

clearvars; close all; clc;

% 1. Experiment settings ---------------------------------------------------------------
setup = 'loadcell';    % 'loadcell' | 'spring'

% 2. Config: defaults from default_params (config.ref.stair), then what this test changes
config = default_config();
config.sim.mode.controller      = ControllerType.Feedthrough;
config.sim.mode.refGeneration   = RefGeneration.Staircase;
config.sim.mode.inputSaturation = InputSaturation.Active;
config.hw.motor.Enable          = MotorEnable.On;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');

switch setup
    case 'loadcell', config.ref.stair.tau_max = 0.2;    % [Nm] ~53 N at r = 3.75 mm (10 kg cell ~98 N)
    case 'spring',   config.ref.stair.tau_max = 0.1;    % [Nm] ~27 N, ~27 mm at k = 1000 N/m
    otherwise, error('setup must be ''loadcell'' or ''spring''.');
end
% config.ref.stair.n_steps = 5;   % levels per quarter loop
% config.ref.stair.n_loops = 2;   % the first quarter (virgin curve) is not used for hysteresis
% config.ref.stair.t_hold  = 3;   % [s] longer = more settled, shows creep

[lev, ~, t1] = ref_staircase_levels(config.ref.stair, config.ref.t_start);
config.hw.motor.tau_max = config.ref.stair.tau_max + 0.02;     % [Nm] saturation just above the test
config.hw.var.sim_time  = t1(end) + 1;                         % [s]
assignin('base', 'config', config);

% 3. Checks ----------------------------------------------------------------------------
check_startup();
fprintf('\nStaircase +-%.3f Nm, %d levels of %.1f s (%s setup), run time %.0f s (%.1f min).\n', ...
    config.ref.stair.tau_max, numel(lev), config.ref.stair.t_hold, setup, ...
    config.hw.var.sim_time, config.hw.var.sim_time/60);
switch setup
    case 'loadcell'
        fprintf(2, '  !! End effector on the LOAD CELL (pull AND push), unloaded at the start (first %.0f s = zero).\n', config.ref.t_start);
    case 'spring'
        fprintf(2, '  !! End effector between the SPRINGS, at rest at the start. Press Stop before an end stop.\n');
end
fprintf(2, '  !! Keep a hand near the Nucleo RESET.\n');
if ~strcmpi(strtrim(input('  Type y to start: ', 's')), 'y'), return; end

% 4. Run with a Stop button ------------------------------------------------------------
mdl = 'capstan_main';
fig = stop_window(mdl, 'Staircase hysteresis');
cleanup = onCleanup(@() close_if_valid(fig));
data = run_hw(config, mdl);
set_startup_cmd(mdl, 0);                                 % back to normal for the next run
close_if_valid(fig);

resDir = fileparts(setup_results(mfilename('fullpath'), false));
outFile = fullfile(resDir, sprintf('run_hw_staircase_hysteresis_%s_%s.mat', setup, ...
    char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))));
save(outFile, 'data', 'config', 'setup');   % setup saved next to config: no text inside config
log_saved_result(outFile);

% --- local functions -------------------------------------------------------------------
function close_if_valid(fig)
if ~isempty(fig) && isvalid(fig), delete(fig); end
end
