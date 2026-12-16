%% Hysteresis budget: how much of the loop height comes from which cause
% Loop height H [N] of force (or equivalent force k*x) vs motor torque, sine amplitude
% A_tau [Nm] -> force amplitude A_F = A_tau/r, frequency f. Causes, added up:
%   delay      H_dt = 2*A_F*sin(2*pi*f*dt)   signal delay between torque and force
%   constant   H_0  = 2*tau_f/r               Coulomb friction (bearings, guide), any A, f
%   load       H_b  = 2*beta*A_F              capstan/cable friction, grows with load
% (Inertia/damping are not in the budget: ~0 on the load cell; on the springs they
%  dominate near resonance, see the simulation.)
%
% 1. Fit the three causes to the thesis results (van Donkersgoed, fig. 3.4b and 3.5b,
%    read off the figures by eye, about +-1 N):
%      config B = load cell, force from an HX711 ADC (slow: 10 or 80 samples/s)
%      config D = springs, "equivalent force" k*x from the linear encoder (no ADC delay)
%    Only frequencies up to f_fit are used (above that the thesis says the motor did not
%    track the sine any more, and on the springs the resonance takes over).
% 2. Predict the budget for our own test grid with our delay (results/signal_delay.mat
%    once measured, otherwise dt_ours below).
% Later: put your own measured H in place of the thesis tables to fit your setup.

clearvars; close all; clc;

r      = 3.75e-3;       % [m] drum radius (as config.plant.r)
f_fit  = 0.5;           % [Hz] fit only up to here
dt_ours = 3e-3;         % [s] our delay until run_hw_delay_check has measured it

% Thesis data, rows = amplitude 100..500 mNm, columns = frequencies -----------------------
fT = [0.05 0.1 0.15 0.2 0.3 0.5 0.75 1 1.5 2];          % [Hz]
aT = [0.1 0.2 0.3 0.4 0.5];                             % [Nm]
HB = [ 3.5   5    6.5  7.5 11   17    21    12.5  20   10      % config B, load cell [N]
      13.5  18   21   25.5 31   33    38    20    21   26.5
      16.5  23   27.5 32   44   60    68    44    30.5 35
      19    26   34   42   51   68   103   106    41   41
      20    32   42.5 53.5 63.5 109.5 96   39    52   61];
HD = [11.5  13   11.4 12.8 12.9 12.6  11.7  13    12   14.5    % config D, springs [N]
      15.8  15.6 15.5 15.8 15   13.3  16.4  17    23   18.3
      16.3  17.2 17.2 17.9 16   19.8  16    15.8  20.2 18.8
      19    17.8 21   20   19   18.6  21.2  21.7  24.1 34
      23    22.1 21   21.7 19.1 20    17.7  24.6  31.2 36.1];
[F, A] = meshgrid(fT, aT);  AF = A/r;                   % force amplitude [N]

model = @(p, AF, F) 2*p(1)/r + 2*p(2)*AF + 2*AF.*sin(min(2*pi*F*p(3), pi/2));   % p = [tau_f beta dt]
use = F <= f_fit;

% 1a. Config D (no ADC delay): fit tau_f and beta, dt fixed 0 --------------------------------
cD = @(p) sum((HD(use) - model([p(:); 0], AF(use), F(use))).^2);
pD = fminsearch(cD, [0.01 0.02]);  pD = [pD(:); 0];
% 1b. Config B (HX711): fit tau_f, beta and dt -------------------------------------------------
cB = @(p) sum((HB(use) - model(p, AF(use), F(use))).^2) + 1e6*any(p < 0);
pB = fminsearch(cB, [pD(1) pD(2) 0.05], optimset('MaxFunEvals', 4000, 'MaxIter', 4000));

fprintf('\nFit to the thesis results (f <= %.2g Hz):\n', f_fit);
fprintf('                 tau_f [mNm]   H_0 [N]   beta [-]   dt [ms]   rms error [N]\n');
fprintf('  config D       %8.1f   %8.1f   %8.3f   %7.1f   %8.1f\n', 1000*pD(1), 2*pD(1)/r, pD(2), 1000*pD(3), ...
    sqrt(cD(pD(1:2))/nnz(use)));
fprintf('  config B       %8.1f   %8.1f   %8.3f   %7.1f   %8.1f\n', 1000*pB(1), 2*pB(1)/r, pB(2), 1000*pB(3), ...
    sqrt(cB(pB)/nnz(use)));
fprintf(['  -> a delay of %.0f ms explains the steep rise with frequency in config B (load cell),\n' ...
         '     which config D (encoder, no ADC) does not show. HX711 at 10 samples/s = 100 ms per sample.\n'], 1000*pB(3));
fprintf('  Static part from config D: H = %.1f N + %.3f * 2*A_F  (%.1f N at 100 mNm, %.1f N at 500 mNm)\n', ...
    2*pD(1)/r, pD(2), model(pD, 0.1/r, 0), model(pD, 0.5/r, 0));

% 2. Prediction for our grid -------------------------------------------------------------------
fd = fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'signal_delay.mat');
if isfile(fd)
    s = load(fd, 'delay');
    if isfield(s.delay, 'actual_to_force'), dt_ours = s.delay.actual_to_force; end
    fprintf('\nOur delay from results/signal_delay.mat: %.2f ms\n', 1000*dt_ours);
else
    fprintf('\nOur delay: %.1f ms assumed (run run_hw_delay_check to measure it)\n', 1000*dt_ours);
end
amps = [0.1 0.2 0.3];  freqs = [0.1 0.25 0.5 1 2];      % run_hw_force_hysteresis grid
[Fo, Ao] = meshgrid(freqs, amps);  AFo = Ao/r;
H0 = 2*pD(1)/r*ones(size(Ao));  Hb = 2*pD(2)*AFo;  Hdt = 2*AFo.*sin(2*pi*Fo*dt_ours);
Hthesis = 2*AFo.*sin(min(2*pi*Fo*pB(3), pi/2));
T = table(Ao(:), Fo(:), H0(:), Hb(:), Hdt(:), H0(:)+Hb(:)+Hdt(:), Hthesis(:), ...
    'VariableNames', {'A_Nm', 'f_Hz', 'H_const_N', 'H_load_N', 'H_delay_N', 'H_total_N', 'H_delay_thesis_N'});
disp(T);
fprintf('H_delay_thesis = what the thesis delay (%.0f ms) would add at the same point.\n', 1000*pB(3));

% 3. Plots -------------------------------------------------------------------------------------
fig = figure('Name', 'Hysteresis budget', 'Position', [60 60 1350 450]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
ff = linspace(0.02, 2, 200);
for i = 1:2
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    if i == 1, H = HB; p = pB; ttl = 'Thesis config B (load cell, HX711)';
    else,      H = HD; p = pD; ttl = 'Thesis config D (springs, encoder)'; end
    co = get(ax, 'ColorOrder');
    for k = 1:numel(aT)
        plot(ax, fT, H(k,:), 'o', 'Color', co(k,:));
        plot(ax, ff, model(p, aT(k)/r, ff), '-', 'Color', co(k,:), 'DisplayName', sprintf('%.0f mNm', 1000*aT(k)));
    end
    xline(ax, f_fit, ':', 'fit range');
    title(ax, ttl); xlabel(ax, 'Frequency [Hz]'); ylabel(ax, 'Hysteresis [N]');
end
ax = nexttile(tl);
bar(ax, categorical(compose('%.0f mNm %.2g Hz', 1000*Ao(:), Fo(:)), compose('%.0f mNm %.2g Hz', 1000*Ao(:), Fo(:))), ...
    [H0(:) Hb(:) Hdt(:)], 'stacked');
legend(ax, {'constant friction', 'load-dependent', sprintf('delay %.1f ms', 1000*dt_ours)}, 'Location', 'northwest');
ylabel(ax, 'Predicted hysteresis [N]'); title(ax, 'Our setup (prediction)'); grid(ax, 'on');
