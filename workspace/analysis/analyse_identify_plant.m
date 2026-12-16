%% Analysis: identify the plant parameters m_eq, c, k, Fc (springs setup)
% Model (same as the SpringSim block):
%       tau/r = m_eq*xdd + c*xd + k*x + Fc*tanh(xd/v_eps) + F0
% Linear in the parameters, so least squares on the measured signals:
%       y = tau/r,   Phi = [xdd, xd, x, tanh(xd/v_eps), 1],   y = Phi*theta
% xd/xdd from x_lin by zero-phase Gaussian smoothing (base MATLAB) + differentiation.
%
% Data: a sine-sequence run on the SPRINGS (several amplitudes x frequencies).
%   Estimation = the odd rows, validation = the even rows (other amplitudes/frequencies),
%   or set valFile to validate on a different run (e.g. a second measurement).
% Validation = SIMULATE the identified model with the measured torque and compare
%   x_sim with x_meas on the validation rows (fit % = 100*(1 - |x - x_sim| / |x - mean x|)).
%   This is stricter than the equation error: errors in m_eq, c, k all add up in x_sim.
% Reliability: std of every parameter (lscov) and the condition number of the scaled
%   regressor; > ~100 means parameters cannot be separated (e.g. m_eq and k with one
%   frequency, c and Fc with one amplitude). Then fix the known ones below.
%
% Test it first on the simulation (source = 'sim'): the true values are config.plant.

clearvars; close all; clc;

% 1. Settings -------------------------------------------------------------------------------
source   = 'sim';      % 'hw'  : newest run_hw_position_hysteresis (springs)
                       % 'sim' : newest run_sim_springSystem (ref = 'seq', use Fc > 0)
valFile  = '';         % '' = validate on the even rows of the same run, or a path to another run
fix      = struct();   % fix known parameters, e.g. fix.k = 1000; (from run_hw_mtr_dir_r_k_check)
                       %                             fix.m_eq = 5.1;
f_lp     = 20;         % [Hz] smoothing bandwidth for x before differentiating
n_skip   = 1;          % cycles skipped at the start of every row (transient)

switch source
    case 'hw',  estFile = newest_result('run_hw_position_hysteresis');
    case 'sim', estFile = newest_result('run_sim_springSystem', '_stair_');
    otherwise, error('source must be ''hw'' or ''sim''.');
end

% 2. Estimation -----------------------------------------------------------------------------
E = load_run(estFile, f_lp);
r = E.config.plant.r;  v_eps = E.config.plant.v_eps;
rowsE = 1:2:numel(E.seg);  if ~isempty(valFile), rowsE = 1:numel(E.seg); end
inE = rows_mask(E, rowsE, n_skip);

names = {'m_eq', 'c', 'k', 'Fc', 'F0'};  units = {'kg', 'N s/m', 'N/m', 'N', 'N'};
Phi = [E.xdd, E.xd, E.x, tanh(E.xd/v_eps), ones(size(E.x))];
y   = E.tau/r;
free = true(1, 5);  theta = zeros(5, 1);
for i = 1:5
    if isfield(fix, names{i}), free(i) = false; theta(i) = fix.(names{i}); end
end
yr = y(inE) - Phi(inE, ~free)*theta(~free);          % move fixed terms to the left
P  = Phi(inE, free);
sc = vecnorm(P);                                       % scale columns for an honest condition number
[th, se] = lscov(P./sc, yr);
theta(free) = th./sc';  sd = nan(5, 1);  sd(free) = se./sc';
kappa = cond(P./sc);

fprintf('\nEstimation: %s, rows %s (%d samples)\n', fileparts_name(estFile), mat2str(rowsE), nnz(inE));
truth = [];
if strcmp(source, 'sim')
    p = E.config.plant;  truth = [p.m_eq, p.c, p.k, p.Fc, 0];
end
for i = 1:5
    s = sprintf('  %-5s = %10.4g %-6s', names{i}, theta(i), units{i});
    if free(i), s = [s sprintf(' +- %.2g (%.1f %%)', sd(i), 100*abs(sd(i)/theta(i)))]; else, s = [s ' (fixed)']; end
    if ~isempty(truth), s = [s sprintf('   true %.4g', truth(i))]; end
    fprintf('%s\n', s);
end
fprintf('  condition number (scaled) = %.1f   %s\n', kappa, ...
    ternary(kappa > 100, '-> poorly separable: fix a known parameter', '-> OK'));
fprintf('  resonance f_n = sqrt(k/m_eq)/(2*pi) = %.2f Hz\n', sqrt(theta(3)/theta(1))/(2*pi));
eq_res = yr - (P./sc)*th;
fprintf('  equation error (rms) = %.3g N  (of rms(tau/r) = %.3g N)\n', rms(eq_res), rms(yr));

% 3. Validation: simulate the identified model with the measured torque -------------------
if isempty(valFile)
    V = E;  rowsV = 2:2:numel(E.seg);
else
    V = load_run(valFile, f_lp);  rowsV = 1:numel(V.seg);
end
inV = rows_mask(V, rowsV, n_skip);
xs = simulate(theta, r, v_eps, V);
fitV = 100*(1 - norm(V.x(inV) - xs(inV)) / norm(V.x(inV) - mean(V.x(inV))));
xsE = simulate(theta, r, v_eps, E);
fitE = 100*(1 - norm(E.x(inE) - xsE(inE)) / norm(E.x(inE) - mean(E.x(inE))));
fprintf('\nSimulation fit: estimation rows %.1f %%, validation rows %.1f %%  (100 %% = perfect)\n', fitE, fitV);
fprintf('Per validation row:\n');
for k = rowsV
    m = rows_mask(V, k, n_skip);
    fk = 100*(1 - norm(V.x(m) - xs(m)) / norm(V.x(m) - mean(V.x(m))));
    fprintf('  %5.0f mNm  %5.2f Hz : fit %5.1f %%\n', 1000*V.seg(k).A, V.seg(k).f, fk);
end

% 4. Plots ----------------------------------------------------------------------------------
fig = figure('Name', 'Plant identification', 'Position', [60 60 1300 700]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
ax = nexttile(tl);
plot(ax, V.t, 1000*V.x, 'Color', [0.6 0.6 0.6]); hold(ax, 'on');
plot(ax, V.t, 1000*xs, 'LineWidth', 1);
for k = rowsV, xregion(ax, V.seg(k).t0, V.seg(k).t1, 'FaceColor', [0.2 0.6 0.2], 'FaceAlpha', 0.08); end
grid(ax, 'on'); ylabel(ax, 'x [mm]'); legend(ax, {'measured', 'identified model'}, 'Location', 'best');
title(ax, sprintf('Validation (green = validation rows): fit %.1f %%', fitV));
ax = nexttile(tl);
plot(ax, V.t, 1000*(V.x - xs)); grid(ax, 'on');
xlabel(ax, 'Time [s]'); ylabel(ax, 'x - x_{sim} [mm]');

[pth, nm] = fileparts(estFile);
savefig(fig, fullfile(pth, [nm '_identification.fig']));
res = struct('names', {names}, 'theta', theta, 'std', sd, 'free', free, 'cond', kappa, ...
    'fit_est', fitE, 'fit_val', fitV, 'estFile', estFile, 'valFile', valFile);
save(fullfile(pth, [nm '_identification_analysis.mat']), 'res');
fprintf('\nPaste into default_params.mlx (Plant section) if the validation fit is good:\n');
if ~isempty(truth), fprintf('(simulation: compare with the true values above, do not paste)\n'); end
fprintf('config.plant.m_eq = %.4g;   %% [kg] identified, overrides m + J/r^2 (put it AFTER that line)\n', theta(1));
fprintf('config.plant.c = %.4g;  config.plant.k = %.4g;  config.plant.Fc = %.4g;   %% identified %s\n', ...
    theta(2), theta(3), theta(4), char(datetime('today')));

% --- local functions --------------------------------------------------------------------------
function D = load_run(file, f_lp)
S = load(file);
D.config = S.config;
sig = read_run_signals(S);
if isfield(S, 'seg'), D.seg = S.seg; else
    D.seg = ref_sequence_segments(S.config.ref.seq.table, S.config.ref.t_start, S.config.ref.seq.t_pause); end
fs = 1000;
D.t = (0:1/fs:min(sig.t(end), sig.tx(end)))';
[tu, iu] = unique(sig.t);  [tx, ix] = unique(sig.tx);
D.tau = interp1(tu, sig.tau(iu), D.t, 'linear', 0);
x = interp1(tx, sig.x(ix), D.t, 'linear', 'extrap');
x = x - mean(x(D.t < S.config.ref.t_start - 0.2 & D.t > 0.2));   % zero = torque-free start
w = max(3, round(fs/f_lp));                                      % window [samples]
D.x   = smoothdata(x, 'gaussian', w);                            % symmetric window: no added lag
D.xd  = gradient(D.x, D.t);
D.xdd = gradient(smoothdata(D.xd, 'gaussian', w), D.t);
end

function m = rows_mask(D, rows, n_skip)
m = false(size(D.t));
for k = rows
    m = m | (D.t >= D.seg(k).t0 + n_skip/D.seg(k).f & D.t <= D.seg(k).t1);
end
end

function xs = simulate(theta, r, v_eps, D)
% identified model driven by the measured torque, from rest at the start of the run
m = theta(1); c = theta(2); k = theta(3); Fc = theta(4); F0 = theta(5);
tauf = griddedInterpolant(D.t, D.tau, 'linear', 'nearest');
rhs = @(t, s) [s(2); (tauf(t)/r - c*s(2) - k*s(1) - Fc*tanh(s(2)/v_eps) - F0)/m];
opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-9, 'MaxStep', 1e-2);
[~, s] = ode15s(rhs, D.t, [D.x(1); 0], opts);
xs = s(:, 1);
end

function s = fileparts_name(f), [~, s] = fileparts(f); end
function o = ternary(c, a, b), if c, o = a; else, o = b; end, end
