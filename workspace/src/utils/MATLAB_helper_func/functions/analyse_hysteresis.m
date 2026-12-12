function res = analyse_hysteresis(resultFile, quantity)
%ANALYSE_HYSTERESIS Hysteresis loops of a sine-sequence run (run_hw_*_hysteresis).
%   res = analyse_hysteresis(file, 'force')     load cell force [N] vs motor torque [mNm]
%   res = analyse_hysteresis(file, 'position')  displacement x_lin [mm] vs motor torque [mNm]
%
%   Motor torque = torque_actual (6077h, drive estimate) converted to mNm, as in the thesis.
%   Per row the first cycle is skipped. Hysteresis = largest vertical distance between
%   the rising-torque and falling-torque branch at equal torque (40 torque bins over the
%   middle 90 % of the loop). Zero = mean over the torque-free start (t < config.ref.t_start).
%
%   Figures: all loops (rows = amplitude, columns = frequency) and hysteresis vs frequency
%   per amplitude. res.table holds A, f, hysteresis per row; figures + res are saved
%   next to the result file.

S = load(resultFile);
data = S.data; config = S.config; seg = S.seg;
mNm_per_permille = config.hw.motor.Kt * config.hw.motor.I_rated;   % 0.9968 mNm per permille

[t, tq] = get_hw_signal(data, 'torque_actual');
if isempty(t), error('analyse_hysteresis:nosig', 'Signal torque_actual not logged.'); end
tau = tq * mNm_per_permille;

switch lower(quantity)
    case 'force'
        [ty, y] = get_hw_signal(data, 'force');      yl = 'Force [N]';  scale = 1;
    case 'position'
        [ty, y] = get_hw_signal(data, 'x_lin');      yl = 'Displacement x [mm]'; scale = 1000;
    otherwise
        error('quantity must be ''force'' or ''position''');
end
if isempty(ty), error('analyse_hysteresis:nosig', 'Signal for "%s" not logged.', quantity); end
y = interp1(ty, y*scale, t, 'linear', NaN);
y = y - mean(y(t > 0.2 & t < config.ref.t_start), 'omitnan');   % zero (tare)

amps  = unique([seg.A]);  freqs = unique([seg.f]);
nA = numel(amps); nF = numel(freqs);
H  = nan(numel(seg), 1);
fig1 = figure('Name', ['Hysteresis loops - ' quantity], 'Color', 'w');
tl = tiledlayout(fig1, nA, nF, 'TileSpacing', 'compact');
for k = 1:numel(seg)
    s  = seg(k);
    in = t >= s.t0 + 1/s.f & t <= s.t1;                   % skip the first cycle
    x  = tau(in);  yy = y(in);  tt = t(in);
    rising = cos(2*pi*s.f*(tt - s.t0)) > 0;               % commanded torque increasing
    H(k) = branch_gap(x, yy, rising);

    ax = nexttile(tl, (find(amps == s.A) - 1)*nF + find(freqs == s.f));
    plot(ax, x, yy, '-', 'LineWidth', 0.8); grid(ax, 'on');
    title(ax, sprintf('%g mNm, %g Hz: H = %.2f', s.A, s.f, H(k)), 'FontSize', 8);
end
xlabel(tl, 'Motor torque [mNm]'); ylabel(tl, yl);

fig2 = figure('Name', ['Hysteresis vs frequency - ' quantity], 'Color', 'w');
hold on; grid on;
for a = amps
    m = [seg.A] == a;
    plot([seg(m).f], H(m), 'o-', 'LineWidth', 1.2, 'DisplayName', sprintf('Amplitude %g mNm', a));
end
xlabel('Frequency [Hz]'); ylabel(['Hysteresis (' yl ')']); legend('Location', 'best');

if strcmpi(quantity, 'position') && isfield(config, 'exp') && isfield(config.exp, 'k_spring') ...
        && ~isnan(config.exp.k_spring)
    fprintf('Equivalent force hysteresis = k*H = %.0f N/m * H[mm]/1000\n', config.exp.k_spring);
    res.H_force_equiv = H/1000*config.exp.k_spring;
end

res.table = table([seg.A]', [seg.f]', H, 'VariableNames', {'A_mNm', 'f_Hz', 'H'});
disp(res.table);
[p, n] = fileparts(resultFile);
savefig([fig1 fig2], fullfile(p, [n '_' lower(quantity) '_hysteresis.fig']));
save(fullfile(p, [n '_' lower(quantity) '_analysis.mat']), 'res');
end

function H = branch_gap(x, y, rising)
% Largest |y_rising - y_falling| at equal x, over the middle 90 % of the x range.
ok = ~isnan(x) & ~isnan(y);
x = x(ok); y = y(ok); rising = rising(ok);
if numel(x) < 50, H = NaN; return; end
lo = prctile(x, 5); hi = prctile(x, 95);
edges = linspace(lo, hi, 41);
bin = discretize(x, edges);
up = accumarray(bin(~isnan(bin) & rising),  y(~isnan(bin) & rising),  [40 1], @mean, NaN);
dn = accumarray(bin(~isnan(bin) & ~rising), y(~isnan(bin) & ~rising), [40 1], @mean, NaN);
H = max(abs(up - dn), [], 'omitnan');
end
