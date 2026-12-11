%% Experiment: start-up sequence (end stops, centre, encoder index, hold centre)
% Motor attached to the capstan, end effector free. Ctrl+C stops (motor off).

clearvars; close all; clc;

config = default_config();
apply_sim_config(config, 'default_params');

state = startup_capstan(config);
