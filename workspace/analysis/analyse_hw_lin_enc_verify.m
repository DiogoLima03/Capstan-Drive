%% Analysis: Linear encoder check (stroke, scale, return-to-zero)
clearvars; close all; clc;

runName       = 'run_hw_lin_enc_test_20261209_232612';  % your result file
stroke_true   = 28e-3 - 6e-3;    % [m] stroke measured with caliper / dial gauge
k_lin_old     = 1e-6;        % [m/count] factor currently used in lin_decode
t_end_window  = 1.0;         % [s] last part of the run used to check return-to-zero

% --- load ---
analysisDir = fileparts(mfilename('fullpath'));
S = load(fullfile(analysisDir, '..', 'results', [runName '.mat']), 'data');
xSig = S.data.get("x_lin");
if isa(xSig, 'Simulink.SimulationData.Dataset'), xSig = xSig{1}; end
t = xSig.Values.Time(:);
x = double(squeeze(xSig.Values.Data)); x = x(:);

% --- stroke ---
x_start = x(1);
[x_min, i_min] = min(x);
[x_max, i_max] = max(x);
stroke_meas = x_max - x_min;

% --- return to zero (lost counts) ---
x_end   = mean(x(t >= t(end) - t_end_window));
lost_um = (x_end - x_start) * 1e6;

% --- scale correction ---
scale     = stroke_true / stroke_meas;
k_lin_new = k_lin_old * scale;

fprintf('Stroke measured by encoder : %.4f mm\n', stroke_meas*1e3);
fprintf('Stroke measured by caliper : %.4f mm\n', stroke_true*1e3);
fprintf('Scale error                : %.2f %%\n', 100*(1/scale - 1));
fprintf('Return-to-zero error       : %.1f um  (should be a few um at most)\n', lost_um);
fprintf('Direction to maximum       : %s\n', ternary(x(i_max) > x(i_min) && i_max > i_min, "positive", "negative"));
fprintf('\nk_lin_new = %.6e m/count  (was %.6e)\n', k_lin_new, k_lin_old);

% --- plot ---
figure('Name', 'Linear encoder check');
plot(t, x*1e3); grid on; hold on;
yline(x_min*1e3, 'r--'); yline(x_max*1e3, 'r--');
xlabel('Time [s]'); ylabel('x_{lin} [mm]');
title(sprintf('Stroke %.3f mm (caliper %.3f mm), return error %.1f \\mum', ...
    stroke_meas*1e3, stroke_true*1e3, lost_um));

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end