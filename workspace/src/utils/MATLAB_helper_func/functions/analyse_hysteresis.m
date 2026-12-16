function res = analyse_hysteresis(resultFile, quantity, varargin)
%ANALYSE_HYSTERESIS Hysteresis loops of a sine-sequence run (hardware or simulation).
%   res = analyse_hysteresis(file, 'force')     load cell force [N] vs motor torque
%   res = analyse_hysteresis(file, 'position')  displacement x_lin vs motor torque
%
%   file: a .mat with 'data' (run_hw Dataset) or 'out' (run_sim SimulationOutput), and 'config'.
%   Units: computed in SI (Nm, N, m); torque shown in mNm and x in mm only in the plots.
%   Motor torque: hardware = torque_actual (6077h, drive estimate, as in the thesis);
%   simulation = the logged torque reference (tau_ref / Tau / Ref_d).
%   Per row the first cycle is skipped. Hysteresis = largest vertical distance between
%   the rising-torque and falling-torque branch at equal torque (40 torque bins over the
%   middle 90 % of the loop). Zero = mean over the torque-free start (t < config.ref.t_start).
%
%   Options (name-value):
%     'Compensate', true   subtract the modelled dynamics from the torque before plotting:
%                          tau_comp = tau - r*(m_eq*xdd + c*xd), xd/xdd from the measured x_lin
%                          (zero-phase Gaussian smoothing). Leaves r*(k*x + friction).
%     'Plant', P           plant parameters (r, m_eq, c); default config.plant
%     'FiltHz', 20         smoothing bandwidth for the derivatives [Hz]
%     'Delay', 'auto'      shift force/x back by the measured delay to torque_actual
%                          (results/signal_delay.mat from analyse_signal_delay; hardware only).
%                          A number [s] uses that value, 0 = no shift. Always printed.

ip = inputParser;
ip.addParameter('Compensate', false);
ip.addParameter('Plant', []);
ip.addParameter('FiltHz', 20);
ip.addParameter('Delay', 'auto');
ip.parse(varargin{:});
opt = ip.Results;

S = load(resultFile);
config = S.config;
if isfield(S, 'data')
    data = S.data;
elseif isfield(S, 'out')
    data = S.out.logsout;                      % logged signals of the simulation
else
    error('analyse_hysteresis:nodata', 'File has neither ''data'' (hardware) nor ''out'' (simulation).');
end
if isfield(S, 'seg')
    seg = S.seg;
else
    seg = ref_sequence_segments(config.ref.seq.table, config.ref.t_start, config.ref.seq.t_pause);
end

[t, tq] = get_hw_signal(data, 'torque_actual');
if ~isempty(t)
    tau = tq * config.hw.motor.Kt * config.hw.motor.I_rated / 1000;   % permille -> Nm
else
    for nm = {'tau_ref', 'Tau', 'Ref_d', 'tau'}
        [t, tau] = get_hw_signal(data, nm{1});
        if ~isempty(t), break; end
    end
    if ~isempty(t) && isfield(S, 'data')
        warning('capstan:torqueFallback', ['torque_actual is NOT logged in this run: using %s ' ...
            '(the reference, not the drive''s measured torque).'], nm{1});
    end
end
if isempty(t) && isfield(S, 'out')              % simulation: To Workspace u (torque after saturation, Nm)
    [t, tau] = sim_ws_signal(S.out, 'u', 1);
end
if isempty(t), error('analyse_hysteresis:nosig', 'No torque signal logged (torque_actual, tau_ref or out.u).'); end

tag = '';  xlab = 'Motor torque [mNm]';
if opt.Compensate
    P = opt.Plant; if isempty(P), P = config.plant; end
    [tx, xr] = get_hw_signal(data, 'x_lin');
    if isempty(tx) && isfield(S, 'out'), [tx, xr] = sim_ws_signal(S.out, 'x', 3); end
    if isempty(tx), error('analyse_hysteresis:nosig', 'Compensation needs x_lin.'); end
    xm = interp1(tx, xr, t, 'linear', 'extrap');            % [m]
    w  = max(3, round(1/(opt.FiltHz*median(diff(t)))));     % window in samples
    xs = smoothdata(xm, 'gaussian', w);
    xd  = gradient(xs, t);                                   % [m/s]
    xdd = gradient(smoothdata(xd, 'gaussian', w), t);        % [m/s^2]
    tau = tau - P.r*(P.m_eq*xdd + P.c*xd);                   % [Nm] spring + friction part
    tag = '_comp';  xlab = 'Motor torque - r(m_{eq} a + c v) [mNm]';
    fprintf('Dynamics compensated: m_eq = %.3g kg, c = %.3g Ns/m, r = %.3g m\n', P.m_eq, P.c, P.r);
end

switch lower(quantity)
    case 'force'
        [ty, y] = get_hw_signal(data, 'force');      yl = 'Force [N]';  scale = 1;      % N
    case 'position'
        [ty, y] = get_hw_signal(data, 'x_lin');      yl = 'Displacement x [mm]'; scale = 1000;   % m -> mm for the plot
    otherwise
        error('quantity must be ''force'' or ''position''');
end
if isempty(ty) && isfield(S, 'out')              % simulation: To Workspace x = [angle; force; x_lin]
    col = 2; if strcmpi(quantity, 'position'), col = 3; end
    [ty, y] = sim_ws_signal(S.out, 'x', col);
end
if isempty(ty), error('analyse_hysteresis:nosig', 'Signal for "%s" not logged.', quantity); end
if isfield(S, 'data') || isnumeric(opt.Delay)          % simulation has no sensor delay
    ty = ty - signal_delay(quantity, opt.Delay);        % y(t) <- y(t + dt): undo the lag
end
y = interp1(ty, y*scale, t, 'linear', NaN);
y = y - mean(y(t > 0.2 & t < config.ref.t_start), 'omitnan');   % zero (tare)

amps  = unique([seg.A]);  freqs = unique([seg.f]);
nA = numel(amps); nF = numel(freqs);
H  = nan(numel(seg), 1);
fig1 = figure('Name', ['Hysteresis loops - ' quantity tag], 'Color', 'w');
tl = tiledlayout(fig1, nA, nF, 'TileSpacing', 'compact');
for k = 1:numel(seg)
    s  = seg(k);
    in = t >= s.t0 + 1/s.f & t <= s.t1;                   % skip the first cycle
    x  = 1000*tau(in);  yy = y(in);  tt = t(in);          % torque in mNm for the plot
    rising = cos(2*pi*s.f*(tt - s.t0)) > 0;               % commanded torque increasing
    H(k) = branch_gap(x, yy, rising);

    ax = nexttile(tl, (find(amps == s.A) - 1)*nF + find(freqs == s.f));
    plot(ax, x, yy, '-', 'LineWidth', 0.8); grid(ax, 'on');
    title(ax, sprintf('%g mNm, %g Hz: H = %.2f', 1000*s.A, s.f, H(k)), 'FontSize', 8);
end
xlabel(tl, xlab, 'Interpreter', 'tex'); ylabel(tl, yl);

fig2 = figure('Name', ['Hysteresis vs frequency - ' quantity tag], 'Color', 'w');
hold on; grid on;
for a = amps
    m = [seg.A] == a;
    plot([seg(m).f], H(m), 'o-', 'LineWidth', 1.2, 'DisplayName', sprintf('Amplitude %g mNm', 1000*a));
end
xlabel('Frequency [Hz]'); ylabel(['Hysteresis (' yl ')']); legend('Location', 'best');

if strcmpi(quantity, 'position') && isfield(config, 'exp') && isfield(config.exp, 'k_spring') ...
        && ~isnan(config.exp.k_spring)
    fprintf('Equivalent force hysteresis = k*H = %.0f N/m * H[mm]/1000\n', config.exp.k_spring);
    res.H_force_equiv = H/1000*config.exp.k_spring;
end

res.table = table([seg.A]', [seg.f]', H, 'VariableNames', {'A_Nm', 'f_Hz', 'H'});
disp(res.table);
[p, n] = fileparts(resultFile);
res.compensated = opt.Compensate;
savefig([fig1 fig2], fullfile(p, [n '_' lower(quantity) tag '_hysteresis.fig']));
save(fullfile(p, [n '_' lower(quantity) tag '_analysis.mat']), 'res');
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

function [t, v] = sim_ws_signal(out, name, col)
% Time and column col of a To Workspace variable (structure with time) in a SimulationOutput.
t = []; v = [];
try, w = out.(name); catch, return; end
if isstruct(w)
    t = w.time(:); d = w.signals.values;
elseif isa(w, 'timeseries')
    t = w.Time(:); d = w.Data;
else
    return
end
d = squeeze(d);
if size(d, 1) ~= numel(t), d = d.'; end
v = double(d(:, col));
end
