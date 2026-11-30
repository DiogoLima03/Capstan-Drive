%% Experiment: Nominal Baseline Simulation

clearvars; close all; clc;

% 1. Define experiment paths relative to this script's location
expDir     = fileparts(mfilename('fullpath'));
resultsDir = fullfile(expDir, '..', 'results');
if ~exist(resultsDir, 'dir')
    mkdir(resultsDir);
end

% 2. Load default mode configuration and apply default_parms.mlx
config = default_config();
apply_sim_config(config, 'default_params');

run_sim(config);

% 3. Save simulation results and exact configuration used
[~, expName] = fileparts(mfilename('fullpath'));
outFile = fullfile(resultsDir, expName + ".mat");
save(outFile, 'out', 'config');
log_saved_result(outFile);