%% Analysis: static hysteresis from a torque staircase (run_hw_staircase_hysteresis)
% Per level the settled value (mean over the last part of the hold) of force or x is taken,
% with the measured torque at the same moment. Every level except +-tau_max is reached once
% going UP (torque increasing) and once going DOWN. Static hysteresis at a level:
%     H = y_down - y_up        (settled values, so no inertia or damping in it)
% The first quarter loop (0 -> +tau_max, virgin curve) is plotted but not used for H.
% Creep = drift of y during the settled part of a hold (shows cable / flexure creep).

clearvars; close all; clc;

% 1. Choose the run ----------------------------------------------------------------------
setup    = 'sim';   % 'loadcell' | 'spring' | 'sim' (run_sim_springSystem with ref = 'stair')
quantity = '';           % '' = default for the setup: 'force' (loadcell) / 'position' (spring, sim)
f_settle = 0.4;          % [-] last 40 % of each hold = settled part
% resultFile = 'C:\...\results\run_hw_staircase_hysteresis_loadcell_2027....mat';  % a specific run

if ~exist('resultFile', 'var')
    if strcmp(setup, 'sim')
        resultFile = newest_result('run_sim_springSystem_stair');
    else
        resultFile = newest_result(['run_hw_staircase_hysteresis_' setup]);
    end
end
if isempty(quantity)
    if strcmp(setup, 'loadcell'), quantity = 'force'; else, quantity = 'position'; end
end

% 2. Signals (SI) -------------------------------------------------------------------------
S = load(resultFile);
config = S.config;
sig = read_run_signals(S);
switch quantity
    case 'force',    ty = sig.tF; y = sig.F; yName = 'Force';        yUnit = 'N';  ys = 1;
    case 'position', ty = sig.tx; y = sig.x; yName = 'Displacement'; yUnit = 'mm'; ys = 1000;   % m -> mm for plots/print
    otherwise, error('quantity must be ''force'' or ''position''.');
end
if isempty(ty), error('No %s signal in %s.', quantity, resultFile); end
t0r = config.ref.t_start;
y = y - mean(y(ty < t0r - 0.2 & ty > 0.2));            % zero = torque-free start (tare)

[lev, t0, t1] = ref_staircase_levels(config.ref.stair, t0r);
n  = numel(lev);
ns = config.ref.stair.n_steps;

% 3. Settled value per level ------------------------------------------------------------
tau_s = nan(n,1); y_s = nan(n,1); y_sd = nan(n,1); creep = nan(n,1);
for k = 1:n
    th = t1(k) - t0(k);
    w  = ty >= t1(k) - f_settle*th & ty < t1(k) - 0.02*th;
    wt = sig.t >= t1(k) - f_settle*th & sig.t < t1(k) - 0.02*th;
    if nnz(w) < 5, continue; end
    y_s(k)   = mean(y(w));  y_sd(k) = std(y(w));
    tau_s(k) = mean(sig.tau(wt));
    p = polyfit(ty(w) - ty(find(w, 1)), y(w), 1);
    creep(k) = p(1) * th;                                % drift over one whole hold, if it continued
end
dirn = [0; sign(diff(lev))];                             % +1 up, -1 down, 0 first level
virgin = (1:n)' <= ns + 1;                               % 0 -> +tau_max the first time
use = ~virgin & dirn ~= 0 & ~isnan(y_s);

% 4. Hysteresis per level ---------------------------------------------------------------
L = unique(round(lev(use), 9));
H = nan(numel(L),1); yu = H; yd = H; tu = H; td = H;
for i = 1:numel(L)
    up = use & abs(lev - L(i)) < 1e-9 & dirn > 0;
    dn = use & abs(lev - L(i)) < 1e-9 & dirn < 0;
    if any(up) && any(dn)
        yu(i) = mean(y_s(up)); yd(i) = mean(y_s(dn));
        tu(i) = mean(tau_s(up)); td(i) = mean(tau_s(dn));
        H(i) = yd(i) - yu(i);
    end
end
T = table(L, tu, td, yu*ys, yd*ys, H*ys, 'VariableNames', ...
    {'level_Nm', 'tau_up_Nm', 'tau_down_Nm', ['y_up_' yUnit], ['y_down_' yUnit], ['H_' yUnit]});
range_y = (max(y_s) - min(y_s));
[Hmax, iMax] = max(abs(H));
fprintf('\n%s staircase, %s vs torque (%s), %d levels, settled = last %.0f %% of %.1f s\n', ...
    setup, quantity, strrep(sig.tname, '\', ''), n, 100*f_settle, config.ref.stair.t_hold);
disp(T);
fprintf('Largest static hysteresis : %.3g %s at %+.3f Nm  (%.1f %% of the full range %.3g %s)\n', ...
    Hmax*ys, yUnit, L(iMax), 100*Hmax/range_y, range_y*ys, yUnit);
i0 = find(abs(L) < 1e-9, 1);
if ~isempty(i0) && ~isnan(H(i0))
    fprintf('Hysteresis at zero torque : %.3g %s (what stays when the motor torque returns to 0)\n', H(i0)*ys, yUnit);
end
fprintf('Mean |creep| per hold     : %.3g %s (std of y within a hold: %.3g %s)\n', ...
    mean(abs(creep(use)), 'omitnan')*ys, yUnit, mean(y_sd(use), 'omitnan')*ys, yUnit);
pp = polyfit(tau_s(use), y_s(use), 1);
fprintf('Static gain dy/dtau       : %.4g %s/Nm', pp(1)*ys, yUnit);
if strcmp(quantity, 'force'), fprintf('   (ideal 1/r = %.4g N/Nm)', 1/config.plant.r); end
fprintf('\n');

% 5. Plots --------------------------------------------------------------------------------
fig = figure('Name', 'Staircase hysteresis', 'Position', [80 80 1300 750]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
title(tl, sprintf('Static hysteresis, %s, %s', setup, strrep(quantity, '_', ' ')), 'Interpreter', 'none');

ax1 = nexttile(tl, [1 2]);
yyaxis(ax1, 'left');  plot(ax1, sig.t, sig.tau*1000); ylabel(ax1, 'Torque [mNm]');
hold(ax1, 'on'); stairs(ax1, [t0; t1(end)], [lev; lev(end)]*1000, 'k:');
yyaxis(ax1, 'right'); plot(ax1, ty, y*ys); hold(ax1, 'on');
plot(ax1, (t1 - 0.5*f_settle*(t1 - t0)), y_s*ys, 'ko', 'MarkerSize', 4);
ylabel(ax1, sprintf('%s [%s]', yName, yUnit)); xlabel(ax1, 'Time [s]'); grid(ax1, 'on');
legend(ax1, {sig.tname, 'level', strrep(quantity, '_', ' '), 'settled'}, 'Location', 'best');
yyaxis(ax1, 'left'); yl = ylim(ax1);                     % scale the right axis with the static gain,
yyaxis(ax1, 'right'); ylim(ax1, sort(yl/1000*pp(1)*ys)); % so y lies on the torque line when y = gain*tau

ax2 = nexttile(tl);
ti = interp1(sig.t, sig.tau, ty, 'linear', NaN);
plot(ax2, ti*1000, y*ys, 'Color', [0.8 0.8 0.8]); hold(ax2, 'on');
plot(ax2, tau_s*1000, y_s*ys, 'k-', 'LineWidth', 0.5);
plot(ax2, tau_s(virgin)*1000, y_s(virgin)*ys, 'o', 'Color', [0.5 0.5 0.5]);
plot(ax2, tau_s(use & dirn > 0)*1000, y_s(use & dirn > 0)*ys, '^', 'Color', [0.85 0.2 0.2], 'MarkerFaceColor', [0.85 0.2 0.2]);
plot(ax2, tau_s(use & dirn < 0)*1000, y_s(use & dirn < 0)*ys, 'v', 'Color', [0.1 0.35 0.8], 'MarkerFaceColor', [0.1 0.35 0.8]);
xlabel(ax2, 'Motor torque [mNm]'); ylabel(ax2, sprintf('%s [%s]', yName, yUnit)); grid(ax2, 'on');
legend(ax2, {'raw', 'settled, in order', 'virgin (not used)', 'going up', 'going down'}, 'Location', 'best');

ax3 = nexttile(tl);
bar(ax3, L*1000, H*ys); grid(ax3, 'on');
xlabel(ax3, 'Torque level [mNm]'); ylabel(ax3, sprintf('H = y_{down} - y_{up} [%s]', yUnit));
title(ax3, 'Static hysteresis per level');

% 6. Save ----------------------------------------------------------------------------------
[p, nm] = fileparts(resultFile);
savefig(fig, fullfile(p, [nm '_' quantity '_staircase.fig']));
res = struct('table', T, 'lev', lev, 'tau_s', tau_s, 'y_s', y_s, 'dir', dirn, 'creep', creep, ...
    'Hmax', Hmax, 'gain', pp(1), 'quantity', quantity, 'file', resultFile);
save(fullfile(p, [nm '_' quantity '_analysis.mat']), 'res');
fprintf('Saved %s_%s_staircase.fig and _analysis.mat\n', nm, quantity);
