%% Simulation: displacement hysteresis with the end effector between 2 springs
% Simulates thesis configuration D (SystemSym.SpringSim, mass-spring-damper) with the
% same sine-sequence torque as run_hw_position_hysteresis. Analyse with
% analysis/analyse_sim_position_hysteresis.m. Units SI (Nm, N, m).

clearvars; close all; clc;
ref = 'seq';    % 'seq'   : sine sequence (config.ref.seq)  -> analyse_sim_position_hysteresis
                % 'stair' : staircase (config.ref.stair)    -> analyse_hw_staircase_hysteresis (setup 'sim')

% config (modes BEFORE apply_sim_config: it creates the variant selectors)
config = default_config();
config.sim.mode.system        = SystemSym.SpringSim;
config.sim.mode.controller    = ControllerType.Feedthrough;
if strcmp(ref, 'stair')
    config.sim.mode.refGeneration = RefGeneration.Staircase;
else
    config.sim.mode.refGeneration = RefGeneration.SineSequence;
end
config.sim.autoPlot           = false;
config.sim.saveLastSim        = false;
apply_sim_config(config, 'default_params');
config.ref.seq.table = ref_table([0.05 0.1 0.15], [0.1 0.25 0.5 1 2], 8);   % amps x freqs, 8 cycles
config = evalin('base', 'config');

% run time = whole reference + 2 s
seg = ref_sequence_segments(config.ref.seq.table, config.ref.t_start, config.ref.seq.t_pause);
if strcmp(ref, 'stair')
    [~, ~, t1] = ref_staircase_levels(config.ref.stair, config.ref.t_start);
    config.sim.var.sim_time = t1(end) + 2;
else
    config.sim.var.sim_time = seg(end).t1 + 2;
end
assignin('base', 'config', config);

% run sim
run_sim(config);
out = evalin('base', 'out');

% save sim (results/run_sim_springSystem_yyyyMMdd_HHmmss.mat, staircase: run_sim_springSystem_stair_...)
outFile = setup_results(mfilename('fullpath'), true);
if strcmp(ref, 'stair'), outFile = strrep(outFile, 'run_sim_springSystem_', 'run_sim_springSystem_stair_'); end
save(outFile, 'out', 'config', 'seg', 'ref');   % ref saved next to config: no text inside config
log_saved_result(outFile);
