%% Analysis: Hardware sensors overview (same layout as the Data Inspector view)
clearvars; close all; clc;

% --- User Configuration ---
runName    = 'run_hw_read_sensors_20261209_231512';   % result file in results/ (with or without .mat)
x_in_mm    = true;      % plot linear position in mm instead of m
zeroAngle  = false;     % true: subtract the first angle value (start at 0)

% 1. Resolve path and load
analysisDir = fileparts(mfilename('fullpath'));
[~, baseName, ext] = fileparts(runName);
if isempty(ext), ext = '.mat'; end
resultFile = fullfile(analysisDir, '..', 'results', [baseName, ext]);
if ~exist(resultFile, 'file')
    error('[%s] Result file not found: %s', mfilename, resultFile);
end
S    = load(resultFile, 'data', 'config');
data = S.data;

% 2. Extract signals
[t_ang, angle] = get_sig(data, "angle");
[t_err, err]   = get_sig(data, "rot_enc_error");
[t_x,   x]     = get_sig(data, "x_lin");
[t_F,   F]     = get_sig(data, "force");

if zeroAngle, angle = angle - angle(1); end
if x_in_mm, x = x * 1e3; xUnit = 'mm'; else, xUnit = 'm'; end

% 3. Colours (close to the Data Inspector defaults)
cErr   = [0.93 0.69 0.13];   % orange
cAngle = [0.24 0.70 0.44];   % green
cX     = [1.00 0.20 0.60];   % magenta
cF     = [1.00 0.27 0.10];   % red-orange

% 4. Plot
fig = figure('Name', ['HW sensors - ' baseName], 'Color', 'w');
tl  = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, strrep(baseName, '_', '\_'));

ax1 = nexttile;
plot(t_err, err,   'Color', cErr,   'LineWidth', 1.2, 'DisplayName', 'rot\_enc\_error'); hold on;
plot(t_ang, angle, 'Color', cAngle, 'LineWidth', 1.2, 'DisplayName', 'angle');
grid on; ylabel('angle [rad] / error [-]');
legend('Location', 'northwest', 'Orientation', 'horizontal', 'Box', 'off');

ax2 = nexttile;
plot(t_x, x, 'Color', cX, 'LineWidth', 1.2, 'DisplayName', 'x\_lin');
grid on; ylabel(['x\_lin [' xUnit ']']);
legend('Location', 'northwest', 'Box', 'off');

ax3 = nexttile;
plot(t_F, F, 'Color', cF, 'LineWidth', 1.2, 'DisplayName', 'force');
grid on; ylabel('force [N]'); xlabel('Time [s]');
legend('Location', 'northwest', 'Box', 'off');

linkaxes([ax1 ax2 ax3], 'x');      % zoom / pan in time together
xlim(ax1, [min(t_F) max(t_F)]);

%% --- Local function ---
function [t, y] = get_sig(data, name)
%GET_SIG Return time and values of a logged signal (first one if logged twice).
s = data.get(name);
if isempty(s)
    error('Signal "%s" not found in this run.', name);
end
if isa(s, 'Simulink.SimulationData.Dataset'), s = s{1}; end
t = s.Values.Time(:);
y = double(squeeze(s.Values.Data)); y = y(:);
end