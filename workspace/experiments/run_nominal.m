%% Experiment: Nominal Baseline Simulation

clearvars; close all; clc;

% 1. Define experiment paths relative to this script's location
outFile = setup_results(mfilename('fullpath'));

% 2. Load default mode configuration and apply default_parms.mlx
config = default_config();
apply_sim_config(config, 'default_params');

% 3. Run simulation
run_sim(config);

% 4. Save simulation results and exact configuration used
save(outFile, 'out', 'config');
log_saved_result(outFile);