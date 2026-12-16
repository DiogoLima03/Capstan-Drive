%% Analysis: direction and sign check (run_hw_mtr_dir_r_k_check)
% Choose the setup below; each setup has its own result file.
%   'free'     signs of theta and x_lin, effective drum radius r = dx/dtheta
%   'loadcell' force sign, quasi-static transmission gain dF/dtau (ideal 1/r)
%   'spring'   spring stiffness k = d(tau/r)/dx (uses r from the 'free' run if it exists)

clearvars; close all; clc;
setup = 'free';                 % 'free' | 'loadcell' | 'spring'

resDir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
resultFile = fullfile(resDir, ['run_hw_mtr_dir_r_k_check_' setup '.mat']);
if ~isfile(resultFile), error('No result for setup "%s" yet: %s', setup, resultFile); end
d_ = dir(resultFile);
fprintf('Analysing %s (recorded %s)\n', d_.name, d_.date);

S = load(resultFile);  data = S.data;  config = S.config;
fprintf('Setup: %s, ramp direction %+d, ramp to %.3f Nm\n', setup, config.exp.dir, config.ref.ramp.tau_max);
sig = read_signals(data, config);
t0  = config.ref.t_start;

% Signs: change from the zero-torque start to the end of the run ------------------------
dlt = @(tt, v) mean(v(tt > tt(end) - 0.5)) - mean(v(tt > 0.2 & tt < t0));
dtau = dlt(sig.t, sig.tau);
fprintf('\nTorque change : %+.4f Nm\n', dtau);
if ~isempty(sig.ta), dth = dlt(sig.ta, sig.th); fprintf('Angle change  : %+.4f rad -> %s\n', dth, same(dth, dtau)); end
if ~isempty(sig.tx), dx  = dlt(sig.tx, sig.x);  fprintf('x_lin change  : %+.3f mm  -> %s\n', 1000*dx, same(dx, dtau)); end
if ~isempty(sig.tf), dF  = dlt(sig.tf, sig.F);  fprintf('Force change  : %+.2f N   -> %s\n', dF, same(dF, dtau)); end
fprintf('("same sign" = positive motor torque makes this signal increase)\n\n');

res = struct('setup', setup);
switch setup
    case 'free'          % effective radius from the moving part
        r = radius_from(sig, t0);
        fprintf('Effective radius r : %.3f mm (config.plant.r = %.3f mm)\n', 1000*abs(r), 1000*config.plant.r);
        if r < 0, fprintf('  x_lin decreases when theta increases: r*theta and x have opposite signs.\n'); end
        res.r = abs(r);
        paste_line('config.plant.r', abs(r), '[m]   drum radius, measured (free run)');

    case 'loadcell'      % quasi-static gain F/tau on the ramp
        Fi = interp1(sig.tf, sig.F, sig.t, 'linear', NaN);
        Fi = Fi - mean(Fi(sig.t > 0.2 & sig.t < t0), 'omitnan');               % tare
        on = sig.t > t0 & abs(sig.tau) > 0.2*config.ref.ramp.tau_max & ~isnan(Fi);  % past breakaway
        p  = polyfit(sig.tau(on), Fi(on), 1);
        fprintf('Gain dF/dtau : %.1f 1/m  (ideal 1/r = %.1f 1/m -> %.0f %%)\n', p(1), 1/config.plant.r, 100*p(1)*config.plant.r);
        fprintf('Effective r from the gain : %.3f mm\n', 1000/abs(p(1)));
        res.gain = p(1);
        fprintf('  (no default_params value: the gain is a result, r comes from the free run)\n');

    case 'spring'        % stiffness from tau/r vs x
        r = config.plant.r;  rsrc = 'config.plant.r';
        freeFile = fullfile(resDir, 'run_hw_mtr_dir_r_k_check_free.mat');
        if isfile(freeFile)                                                    % measured r if available
            Sf = load(freeFile);  r = abs(radius_from(read_signals(Sf.data, Sf.config), Sf.config.ref.t_start));
            rsrc = 'free run';
        end
        xi = interp1(sig.tx, sig.x, sig.t, 'linear', NaN);
        xi = xi - mean(xi(sig.t > 0.2 & sig.t < t0), 'omitnan');
        mv = sig.t > t0 & abs(xi) > 0.5e-3 & ~isnan(xi);                       % moving (> 0.5 mm)
        p  = polyfit(xi(mv), sig.tau(mv)/r, 1);
        fprintf('Spring stiffness k : %.0f N/m (r = %.3f mm from %s; offset %.2f N = friction at breakaway)\n', ...
            abs(p(1)), 1000*r, rsrc, p(2));
        res.k = abs(p(1));  res.r = r;
        paste_line('config.plant.k', abs(p(1)), '[N/m] k1 + k2, measured (spring run)');
end
save(fullfile(resDir, ['run_hw_mtr_dir_r_k_check_' setup '_analysis.mat']), 'res');

% Plot ----------------------------------------------------------------------------------
figure('Name', ['Direction check - ' setup], 'Color', 'w');
tl = tiledlayout(4, 1, 'TileSpacing', 'compact');
nexttile; plot(sig.t, 1000*sig.tau); ylabel('Torque [mNm]'); title(sig.tname); grid on
nexttile; if ~isempty(sig.ta), plot(sig.ta, sig.th); end; ylabel('\theta [rad]'); grid on
nexttile; if ~isempty(sig.tx), plot(sig.tx, 1000*sig.x); end; ylabel('x [mm]'); grid on
nexttile; if ~isempty(sig.tf), plot(sig.tf, sig.F); end; ylabel('Force [N]'); grid on
xlabel(tl, 'Time [s]'); title(tl, ['Direction check: ' setup]);
linkaxes(findobj(gcf, 'Type', 'axes'), 'x');
savefig(gcf, fullfile(resDir, ['run_hw_mtr_dir_r_k_check_' setup '_direction.fig']));

% --- local functions -------------------------------------------------------------------
function sig = read_signals(data, config)
[sig.t, tq] = get_hw_signal(data, 'torque_actual');
if ~isempty(sig.t)
    sig.tau = tq * config.hw.motor.Kt * config.hw.motor.I_rated / 1000;   % permille -> Nm
    sig.tname = 'torque\_actual';
else
    [sig.t, sig.tau] = get_hw_signal(data, 'torque_cmd');  sig.tname = 'torque\_cmd';
    warning('capstan:torqueFallback', ['torque_actual is NOT logged in this run: using torque_cmd ' ...
        '(the reference, not the drive''s measured torque). Log torque_actual for real results.']);
end
if isempty(sig.t), error('No torque signal logged (torque_actual or torque_cmd).'); end
[sig.ta, th]    = get_hw_signal(data, 'angle');  sig.th = unwrap(th);   % angle wraps at 2*pi
[sig.tx, sig.x] = get_hw_signal(data, 'x_lin');
[sig.tf, sig.F] = get_hw_signal(data, 'force');
end

function r = radius_from(sig, t0)
% x = r*theta + b on the part after t_start (b = offset only)
thx = interp1(sig.ta, sig.th, sig.tx, 'linear', NaN);
mv  = sig.tx > t0 & ~isnan(thx);
p   = polyfit(thx(mv), sig.x(mv), 1);
r   = p(1);
end

function paste_line(name, val, comment)
% Ready-to-paste line for default_params.mlx, same column layout as there
fprintf('\nPaste into default_params.mlx (Plant section):\n');
fprintf('%s = %s;   %% %s %s\n', padto(name, 53), num2str(val, 6), comment, char(datetime('today')));
end

function s = padto(str, n)
s = [str repmat(' ', 1, max(0, n - numel(str)))];
end

function s = same(a, b)
if abs(a) < 1e-6, s = 'did not move'; elseif sign(a) == sign(b), s = 'same sign as torque'; else, s = 'OPPOSITE sign to torque'; end
end
