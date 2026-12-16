%% Analysis: how nonlinear is the system? Harmonics in the response to a pure sine
% A linear system answers a sine at f only at f. Energy at 2f, 3f, ... in the output
% comes from nonlinearity: odd harmonics (3f, 5f) from odd-symmetric effects such as
% Coulomb friction / hysteresis / saturation, even harmonics (2f, 4f) from asymmetry
% (different behaviour pulling vs pushing, offset, one-sided slack).
% Per row of the sine sequence: skip the first cycle, take the remaining whole cycles,
% FFT of the torque (input) and of force or x (output), amplitudes at h*f, h = 1..10.
%   THD_out  = sqrt(sum_{h>=2} Y_h^2) / Y_1         (0 = perfectly linear)
%   NL       = energy at h>=2 / total harmonic energy [%]
%   THD_in   = same for the torque: if it is not << THD_out, part of the output harmonics
%              come from the drive (torque not a clean sine), not from the mechanism.
%   G1       = Y_1/U_1, gain and phase at f. A linear system has the same G1 at every
%              amplitude; a gain that changes with amplitude is also nonlinearity.

clearvars; close all; clc;

% 1. Choose the run ----------------------------------------------------------------------
source = 'sim';          % 'hw_force'    : run_hw_force_hysteresis    (force vs torque)
                         % 'hw_position' : run_hw_position_hysteresis (x vs torque)
                         % 'sim'         : run_sim_springSystem, ref = 'seq' (x vs torque)
n_harm = 10;             % harmonics shown
fs     = 1000;           % [Hz] resampling rate (= board rate)
n_skip = 1;              % cycles skipped at the start of every row (start-up transient)
delay  = 'auto';         % hardware: shift y back by results/signal_delay.mat ('auto'), a value [s], or 0
                         % after the shift lag_ms shows only the physical phase
% resultFile = 'C:\...\results\run_hw_force_hysteresis_2027....mat';   % a specific run

switch source
    case 'hw_force',    prefix = 'run_hw_force_hysteresis';    quantity = 'force';    excl = '';
    case 'hw_position', prefix = 'run_hw_position_hysteresis'; quantity = 'position'; excl = '';
    case 'sim',         prefix = 'run_sim_springSystem';       quantity = 'position'; excl = '_stair_';
    otherwise, error('source must be ''hw_force'', ''hw_position'' or ''sim''.');
end
if ~exist('resultFile', 'var'), resultFile = newest_result(prefix, excl); end

% 2. Signals --------------------------------------------------------------------------------
S = load(resultFile);
config = S.config;
sig = read_run_signals(S);
if strcmp(quantity, 'force'), ty = sig.tF; y = sig.F; yUnit = 'N'; else, ty = sig.tx; y = sig.x; yUnit = 'm'; end
if isempty(ty), error('No %s signal in %s.', quantity, resultFile); end
if isfield(S, 'data') || isnumeric(delay), ty = ty - signal_delay(quantity, delay); end
if isfield(S, 'seg'), seg = S.seg; else
    seg = ref_sequence_segments(config.ref.seq.table, config.ref.t_start, config.ref.seq.t_pause); end
[tu, iu] = unique(sig.t);  u = sig.tau(iu);
[ty, iy] = unique(ty);     y = y(iy);

% 3. Harmonics per row ----------------------------------------------------------------------
ns = numel(seg);
U = nan(ns, n_harm); Y = nan(ns, n_harm); noise = nan(ns, 1); G1 = nan(ns, 1);
for k = 1:ns
    f = seg(k).f;  m = seg(k).n - n_skip;               % whole cycles after skipping n_skip
    if m < 1, continue; end
    N  = round(m*fs/f);
    tg = seg(k).t0 + n_skip/f + (0:N-1)'/fs;
    ug = interp1(tu, u, tg, 'linear', NaN);  yg = interp1(ty, y, tg, 'linear', NaN);
    if any(isnan(ug)) || any(isnan(yg)), continue; end
    Uf = fft(ug - mean(ug));  Yf = fft(yg - mean(yg));
    hb = (1:n_harm)*m + 1;                              % bins of f, 2f, ... (exact: whole cycles)
    hb = hb(hb <= floor(N/2));
    U(k, 1:numel(hb)) = 2*abs(Uf(hb))/N;
    Y(k, 1:numel(hb)) = 2*Yf(hb).'/N;                   % complex, for the phase of G1
    U1c = 2*Uf(hb(1))/N;
    G1(k) = Y(k, 1) / U1c;
    other = setdiff(2:min(floor(N/2), hb(end)), hb);           % bins between the harmonics
    noise(k) = 2*median(abs(Yf(other)))/N;
end
Ya = abs(Y);
thd = @(A) sqrt(sum(A(:, 2:end).^2, 2, 'omitnan')) ./ A(:, 1);
THD_out = thd(Ya);  THD_in = thd(U);
odd  = sqrt(sum(Ya(:, 3:2:end).^2, 2, 'omitnan')) ./ Ya(:, 1);
even = sqrt(sum(Ya(:, 2:2:end).^2, 2, 'omitnan')) ./ Ya(:, 1);
NL   = 100 * sum(Ya(:, 2:end).^2, 2, 'omitnan') ./ sum(Ya.^2, 2, 'omitnan');
A = [seg.A]';  F = [seg.f]';
lag_ms = -angle(G1)./(2*pi*F)*1000;                   % phase at f as a time delay
T = table(A, F, abs(G1), rad2deg(angle(G1)), lag_ms, 100*THD_in, 100*THD_out, 100*odd, 100*even, NL, 100*noise./Ya(:,1), ...
    'VariableNames', {'A_Nm', 'f_Hz', ['G1_' yUnit '_per_Nm'], 'phase_deg', 'lag_ms', 'THD_in_pct', 'THD_out_pct', ...
    'odd_pct', 'even_pct', 'NL_energy_pct', 'noise_pct'});
fprintf('\n%s, %s vs torque (%s)\n', source, quantity, strrep(sig.tname, '\', ''));
disp(T);
fprintf('THD_out >> THD_in and >> noise : the mechanism is nonlinear at that row.\n');
fprintf('odd > even : symmetric nonlinearity (friction, hysteresis). even > odd : asymmetry.\n');
fprintf('G1 changing with amplitude at one frequency : amplitude-dependent (nonlinear) behaviour.\n');
fprintf('lag_ms the same at every frequency : a pure time delay between the signals (sensor/bus), not physics.\n');

% 4. Plots -----------------------------------------------------------------------------------
Au = unique(A);  Fu = unique(F);
fig1 = figure('Name', 'Harmonic spectra', 'Position', [60 60 1400 800]);
tl = tiledlayout(fig1, numel(Au), numel(Fu), 'TileSpacing', 'compact');
title(tl, sprintf('Harmonics relative to the fundamental, %s (%s)', source, quantity), 'Interpreter', 'none');
for k = 1:ns
    ax = nexttile(tl, (find(Au == A(k)) - 1)*numel(Fu) + find(Fu == F(k)));
    h = 1:n_harm;
    stem(ax, h - 0.12, 20*log10(Ya(k, :)/Ya(k, 1)), 'filled', 'MarkerSize', 3); hold(ax, 'on');
    stem(ax, h + 0.12, 20*log10(U(k, :)/U(k, 1)), 'MarkerSize', 3);
    if ~isnan(noise(k)), yline(ax, 20*log10(noise(k)/Ya(k, 1)), ':', 'noise'); end
    ylim(ax, [-80 5]); xlim(ax, [0.5 n_harm + 0.5]); grid(ax, 'on');
    title(ax, sprintf('%.0f mNm, %.2g Hz', 1000*A(k), F(k)));
    if k == 1, legend(ax, {'output', 'torque'}, 'Location', 'northeast'); end
end
xlabel(tl, 'Harmonic number h (frequency h*f)'); ylabel(tl, 'Amplitude / fundamental [dB]');

fig2 = figure('Name', 'Nonlinearity vs amplitude', 'Position', [100 100 1100 420]);
t2 = tiledlayout(fig2, 1, 2, 'TileSpacing', 'compact');
ax = nexttile(t2); hold(ax, 'on');
for j = 1:numel(Fu), s = F == Fu(j); plot(ax, 1000*A(s), 100*THD_out(s), 'o-', 'DisplayName', sprintf('%.2g Hz', Fu(j))); end
xlabel(ax, 'Torque amplitude [mNm]'); ylabel(ax, 'THD output [%]'); grid(ax, 'on'); legend(ax, 'Location', 'best');
ax = nexttile(t2); hold(ax, 'on');
for j = 1:numel(Fu), s = F == Fu(j); plot(ax, 1000*A(s), abs(G1(s)), 'o-', 'DisplayName', sprintf('%.2g Hz', Fu(j))); end
xlabel(ax, 'Torque amplitude [mNm]'); ylabel(ax, sprintf('|G_1| [%s/Nm]', yUnit)); grid(ax, 'on');
title(ax, 'Flat lines = linear');

% 5. Save -----------------------------------------------------------------------------------
[p, nm] = fileparts(resultFile);
savefig([fig1 fig2], fullfile(p, [nm '_' quantity '_spectrum.fig']));
res = struct('table', T, 'U', U, 'Y', Y, 'G1', G1, 'file', resultFile);
save(fullfile(p, [nm '_' quantity '_spectrum_analysis.mat']), 'res');
fprintf('Saved %s_%s_spectrum.fig and _spectrum_analysis.mat\n', nm, quantity);
