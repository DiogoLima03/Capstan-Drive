%% Analysis: time delay between logged signals (run_hw_delay_check)
% Per signal pair u -> y: frequency response H(f) = S_uy/S_uu and coherence (Welch averaging,
% computed with plain fft, no Signal Processing Toolbox needed) over the sweep. Frequencies with coherence > coh_min are used in a weighted
% straight-line fit of the unwrapped phase:
%       phase(f) = phi0 - 2*pi*f*dt
% dt = time delay (slope), phi0 = frequency-independent phase (hysteresis/friction).
% Weights coh/(1-coh) (high coherence = reliable phase). Result +- 1 sigma of the fit.
% The delays are saved to results/signal_delay.mat; analyse_hysteresis and
% analyse_nonlinearity_spectrum then shift y by dt before analysing (they print it).

clearvars; close all; clc;

% 1. Settings -------------------------------------------------------------------------------
resultFile = newest_result('run_hw_delay_check');   % or a full path
coh_min = 0.9;          % [-] only frequencies with at least this coherence
fs      = 1000;         % [Hz] board rate
pairs   = {'torque_cmd',    'torque_actual', 'cmd_to_actual'     % drive: EtherCAT + current loop
           'torque_actual', 'force',         'actual_to_force'   % used for force hysteresis
           'torque_actual', 'x_lin',         'actual_to_x'};     % used for position hysteresis

% 2. Data -----------------------------------------------------------------------------------
S = load(resultFile);
config = S.config;  e = config.ref.expSine;
t0 = config.ref.t_start + e.t_fade;  t1 = config.ref.t_start + e.T - e.t_fade;
tg = (t0:1/fs:t1)';
nw = 2^nextpow2(4*fs/e.f0);                 % window holds >= 4 periods of f0
nw = min(nw, floor(numel(tg)/4));
win = 0.5 - 0.5*cos(2*pi*(0:nw-1)'/nw);   % Hann window
band = [1.5*e.f0, 0.9*e.f1];

delay = struct('file', resultFile, 'date', datetime('now'));
fig = figure('Name', 'Signal delay', 'Position', [60 60 1300 780]);
tl = tiledlayout(fig, 3, size(pairs, 1), 'TileSpacing', 'compact');
fprintf('\nDelay per signal pair (%s)\n', resultFile);
for i = 1:size(pairs, 1)
    [tu, u] = get_hw_signal(S.data, pairs{i,1});
    [ty, y] = get_hw_signal(S.data, pairs{i,2});
    if isempty(tu) || isempty(ty)
        fprintf('  %-15s -> %-14s : not logged, skipped\n', pairs{i,1}, pairs{i,2});
        continue
    end
    [tu, iu] = unique(tu); u = u(iu);  [ty, iy] = unique(ty); y = y(iy);
    ug = interp1(tu, u, tg);  yg = interp1(ty, y, tg);
    ug = detrend(ug);  yg = detrend(yg);
    if std(yg) < 1e-9, fprintf('  %s: %s does not move, skipped\n', pairs{i,3}, pairs{i,2}); continue; end
    [H, coh, f] = welch_frf(ug, yg, win, fs);
    ph      = unwrap(angle(H));
    use     = f >= band(1) & f <= band(2) & coh >= coh_min;
    if nnz(use) < 5
        fprintf('  %s: only %d frequencies with coherence >= %.2f, skipped\n', pairs{i,3}, nnz(use), coh_min);
        continue
    end
    % phase may sit a multiple of 2*pi off: put the first used point in (-pi, pi]
    k1 = find(use, 1);  ph = ph - 2*pi*round(ph(k1)/(2*pi));
    w  = coh(use)./(1 - coh(use) + 1e-6);
    A  = [ones(nnz(use), 1), -2*pi*f(use)];
    [p, se] = lscov(A, ph(use), w);
    dt = p(2);  sdt = se(2);  phi0 = rad2deg(p(1));
    delay.(pairs{i,3}) = dt;
    delay.([pairs{i,3} '_std']) = sdt;
    fprintf('  %-15s -> %-14s : dt = %6.2f +- %.2f ms   phi0 = %6.1f deg   (%d freqs, %.1f-%.1f Hz)\n', ...
        pairs{i,1}, pairs{i,2}, 1000*dt, 1000*sdt, phi0, nnz(use), min(f(use)), max(f(use)));

    ax = nexttile(tl, i);
    semilogx(ax, f, 20*log10(abs(H))); grid(ax, 'on'); xlim(ax, [e.f0 e.f1]);
    title(ax, sprintf('%s \\rightarrow %s', strrep(pairs{i,1}, '_', '\_'), strrep(pairs{i,2}, '_', '\_')));
    ylabel(ax, '|H| [dB]');
    ax = nexttile(tl, i + size(pairs, 1));
    plot(ax, f, rad2deg(ph), '.', 'Color', [0.7 0.7 0.7]); hold(ax, 'on');
    plot(ax, f(use), rad2deg(ph(use)), '.');
    plot(ax, f, rad2deg(p(1) - 2*pi*f*dt), 'k-', 'LineWidth', 1.2);
    grid(ax, 'on'); xlim(ax, [e.f0 e.f1]); ylabel(ax, 'Phase [deg]');
    legend(ax, {'all', sprintf('coh \\geq %.2f', coh_min), sprintf('fit: %.2f ms', 1000*dt)}, 'Location', 'southwest');
    ax = nexttile(tl, i + 2*size(pairs, 1));
    plot(ax, f, coh); hold(ax, 'on'); yline(ax, coh_min, ':');
    grid(ax, 'on'); xlim(ax, [e.f0 e.f1]); ylim(ax, [0 1.05]);
    ylabel(ax, 'Coherence'); xlabel(ax, 'Frequency [Hz]');
end
fprintf(['Phase axis is linear in f: a pure delay is a straight line. phi0 = the part that does not\n' ...
         'grow with f (hysteresis/friction). Positive dt = the 2nd signal lags the 1st.\n']);

% 3. Save -----------------------------------------------------------------------------------
[p, nm] = fileparts(resultFile);
savefig(fig, fullfile(p, [nm '_delay.fig']));
save(fullfile(p, 'signal_delay.mat'), 'delay');
fprintf('Saved %s_delay.fig and results/signal_delay.mat (used by the hysteresis analyses).\n', nm);

% --- local functions ------------------------------------------------------------------------
function [H, coh, f] = welch_frf(u, y, win, fs)
% H = Suy/Suu and coherence |Suy|^2/(Suu*Syy), Welch: Hann windows with 50 % overlap.
nw = numel(win);  step = floor(nw/2);
starts = 1:step:(numel(u) - nw + 1);
Suu = 0; Syy = 0; Suy = 0;
for s0 = starts
    U = fft(win.*u(s0:s0+nw-1));  Y = fft(win.*y(s0:s0+nw-1));
    Suu = Suu + abs(U).^2;  Syy = Syy + abs(Y).^2;  Suy = Suy + conj(U).*Y;
end
k = (1:floor(nw/2))';                          % one-sided, skip DC
H   = Suy(k+1)./Suu(k+1);
coh = abs(Suy(k+1)).^2 ./ (Suu(k+1).*Syy(k+1));
f   = k*fs/nw;
end
