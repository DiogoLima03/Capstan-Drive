%% Experiment: time delay between the logged signals (sweep on the load cell)
% Exponential sine sweep of the motor torque with the end effector on the LOAD CELL.
% The mechanism is then stiff (resonance far above the sweep), so the phase between
% the signals is mostly time delay (bus, drive filter, ADC filter). analyse_signal_delay
% fits phase(f) = phi0 - 2*pi*f*dt per signal pair and saves results/signal_delay.mat,
% which the hysteresis analyses use to shift the signals.
% Analyse with analysis/analyse_signal_delay.m
%
% Before: run run_hw_initial_sequence once after powering the C5-E (encoder index),
% end effector attached to the load cell (pull AND push), load cell unloaded at the start.

clearvars; close all; clc;

% 1. Config: defaults from default_params, then what this test changes ------------------
config = default_config();
config.sim.mode.controller      = ControllerType.Feedthrough;
config.sim.mode.refGeneration   = RefGeneration.ExpSine;
config.sim.mode.inputSaturation = InputSaturation.Active;
config.hw.motor.Enable          = MotorEnable.On;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');

config.ref.expSine.A      = 0.05;   % [Nm] ~13 N on the load cell: small, stays linear-ish
config.ref.expSine.f0     = 0.5;    % [Hz]
config.ref.expSine.f1     = 40;     % [Hz] delays of 1-5 ms give 15-70 deg at 40 Hz: easy to see
config.ref.expSine.T      = 60;     % [s]  longer = more averaging
config.ref.expSine.t_fade = 1;      % [s]
config.hw.motor.tau_max   = config.ref.expSine.A + 0.02;                       % [Nm]
config.hw.var.sim_time    = config.ref.t_start + config.ref.expSine.T + 2;     % [s]
assignin('base', 'config', config);

% 2. Checks ----------------------------------------------------------------------------
check_startup();
fprintf('\nSweep %.2g Nm, %.1f -> %.0f Hz in %.0f s, run time %.0f s.\n', config.ref.expSine.A, ...
    config.ref.expSine.f0, config.ref.expSine.f1, config.ref.expSine.T, config.hw.var.sim_time);
fprintf(2, '  !! End effector on the LOAD CELL, unloaded at the start. Log torque_cmd, torque_actual, force (and x_lin).\n');
fprintf(2, '  !! Keep a hand near the Nucleo RESET.\n');
if ~strcmpi(strtrim(input('  Type y to start: ', 's')), 'y'), return; end

% 3. Run with a Stop button ------------------------------------------------------------
mdl = 'capstan_main';
fig = stop_window(mdl, 'Delay check');
cleanup = onCleanup(@() close_if_valid(fig));
data = run_hw(config, mdl);
set_startup_cmd(mdl, 0);
close_if_valid(fig);

outFile = setup_results(mfilename('fullpath'), true);   % results/run_hw_delay_check_yyyyMMdd_HHmmss.mat
save(outFile, 'data', 'config');
log_saved_result(outFile);

% --- local functions -------------------------------------------------------------------
function close_if_valid(fig)
if ~isempty(fig) && isvalid(fig), delete(fig); end
end
