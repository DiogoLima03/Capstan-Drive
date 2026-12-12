%% Experiment: displacement hysteresis (thesis configuration D)
% Sinusoidal motor torque with the end effector free to move against the springs.
% Gives displacement-vs-torque loops (and equivalent force k*x) for every
% amplitude x frequency in ONE run. Analyse with analysis/analyse_position_hysteresis.m
%
% Before: run run_hw_initial_sequence once after powering the C5-E (encoder index).
% The end effector must NOT reach the end stops: without springs any torque above
% friction drives it into a stop. Start with the smallest amplitude and one short row.

clearvars; close all; clc;

% 1. Experiment settings ---------------------------------------------------------------
amps    = [50 100 150];         % [mNm] check first that the largest stays clear of the end stops
freqs   = [0.1 0.25 0.5 1 2];   % [Hz]
n_cyc   = 4;                    % cycles per row (the analysis skips the first one)
t_pause = 2;                    % [s]   torque 0 between rows
k_spring = NaN;                 % [N/m] total spring stiffness (both springs); NaN = no equivalent force

% 2. Config ----------------------------------------------------------------------------
config = default_config();
config.sim.mode.controller    = ControllerType.Feedforward;
config.sim.mode.refGeneration = RefGeneration.SineSequence;
config.ref.seq.table          = ref_table(amps, freqs, n_cyc);
config.ref.seq.t_pause        = t_pause;
config.sim.mode.inputSaturation = InputSaturation.Active;     % limit config.hw.motor.tau_max
config.hw.motor.tau_max       = max(amps) + 20;               % [mNm] saturation just above the test
config.hw.motor.Enable        = MotorEnable.On;
config.exp.k_spring           = k_spring;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');

seg = ref_sequence_segments(config.ref.seq.table, config.ref.t_start, t_pause);
config.hw.var.sim_time = seg(end).t1 + 2;

% 3. Checks ----------------------------------------------------------------------------
check_startup();
fprintf('\n%d rows (%d amplitudes x %d frequencies), run time %.0f s (%.1f min).\n', ...
    numel(seg), numel(amps), numel(freqs), config.hw.var.sim_time, config.hw.var.sim_time/60);
fprintf(2, '  !! End effector FREE (springs attached), at the centre, hands off. Keep a hand near the Nucleo RESET.\n');
if ~strcmpi(strtrim(input('  Type y to start: ', 's')), 'y'), return; end

% 4. Run and save ----------------------------------------------------------------------
data = run_hw(config);
outFile = setup_results(mfilename('fullpath'), true);
save(outFile, 'data', 'config', 'seg');
log_saved_result(outFile);
