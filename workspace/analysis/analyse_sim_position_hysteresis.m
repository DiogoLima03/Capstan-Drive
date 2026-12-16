%% Analysis: displacement hysteresis, simulation (run_sim_springSystem)
% tests the real exp in simulation

clearvars; close all; clc;
resultFile = newest_result('run_sim_springSystem', '_stair_');   % or a full path to a .mat file
res = analyse_hysteresis(resultFile, 'position');
