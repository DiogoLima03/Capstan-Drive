%% Analysis: displacement hysteresis with the dynamics removed (simulation, option B)
% Uses the newest run_sim_springSystem result (torque feedforward, mass-spring-damper).
% Plots x against   tau - r*(m_eq*xdd + c*xd)   next to the plain x vs tau loops.
% With config.plant.Fc = 0 the compensated loops should (almost) close: what is left is
% the part of the hysteresis the model does not explain (friction, model errors).
% Change P below to see what a wrong m_eq or c does to the loops.

clearvars; close all; clc;
resultFile = newest_result('run_sim_springSystem', '_stair_');   % or a full path to a .mat file
S = load(resultFile, 'config');
P = S.config.plant;                                   % same parameters as the simulation
% P.m_eq = 1.1*P.m_eq;                                % e.g. test a 10 % mass error

res_raw  = analyse_hysteresis(resultFile, 'position');
res_comp = analyse_hysteresis(resultFile, 'position', 'Compensate', true, 'Plant', P, 'FiltHz', 20);

cmp = table(res_raw.table.A_Nm, res_raw.table.f_Hz, res_raw.table.H, res_comp.table.H, ...
    'VariableNames', {'A_Nm', 'f_Hz', 'H_raw_mm', 'H_comp_mm'});
disp(cmp);
fprintf('Expected loop height from Coulomb friction only: 2*Fc/k = %.3g mm\n', 2*P.Fc/P.k*1000);
