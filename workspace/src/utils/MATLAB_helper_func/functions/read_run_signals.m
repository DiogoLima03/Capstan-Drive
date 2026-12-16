function sig = read_run_signals(S)
%READ_RUN_SIGNALS Torque, force and x of a saved run (hardware or simulation), SI units.
%   S = load(resultFile) with 'config' and 'data' (run_hw Dataset) or 'out' (run_sim).
%   sig.t/tau [s, Nm]  motor torque: hardware torque_actual (permille -> Nm), else torque_cmd,
%                      simulation To Workspace u (torque after saturation)
%   sig.tF/F  [s, N]   force (load cell; simulation: out.x row 2)
%   sig.tx/x  [s, m]   x_lin (simulation: out.x row 3)
%   sig.tname          name of the torque signal used (for plot labels)
config = S.config;
sig = struct('t', [], 'tau', [], 'tF', [], 'F', [], 'tx', [], 'x', [], 'tname', '');
if isfield(S, 'data')
    data = S.data;
    [sig.t, tq] = get_hw_signal(data, 'torque_actual');
    if ~isempty(sig.t)
        sig.tau = tq * config.hw.motor.Kt * config.hw.motor.I_rated / 1000;   % permille -> Nm
        sig.tname = 'torque\_actual';
    else
        [sig.t, sig.tau] = get_hw_signal(data, 'torque_cmd');  sig.tname = 'torque\_cmd';
        warning('capstan:torqueFallback', ['torque_actual is NOT logged in this run: using torque_cmd ' ...
            '(the reference, not the drive''s measured torque). Log torque_actual for real results.']);
    end
    [sig.tF, sig.F] = get_hw_signal(data, 'force');
    [sig.tx, sig.x] = get_hw_signal(data, 'x_lin');
elseif isfield(S, 'out')
    [sig.t,  sig.tau] = ws_signal(S.out, 'u', 1);  sig.tname = 'u (sim)';
    [sig.tF, sig.F]   = ws_signal(S.out, 'x', 2);
    [sig.tx, sig.x]   = ws_signal(S.out, 'x', 3);
else
    error('read_run_signals:nodata', 'File has neither ''data'' (hardware) nor ''out'' (simulation).');
end
if isempty(sig.t), error('read_run_signals:nosig', 'No torque signal in this run.'); end
end

function [t, v] = ws_signal(out, name, col)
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
if size(d, 2) < col, t = []; return; end
v = double(d(:, col));
end
