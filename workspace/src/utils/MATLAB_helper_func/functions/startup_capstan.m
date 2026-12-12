function state = startup_capstan(config, mdl)
%STARTUP_CAPSTAN Start-up sequence: end stops + centre, encoder index, then hold the centre.
%   1. Sweep (motor off): move the end effector by hand to both end stops -> min/max/centre.
%   2. If the encoder index (AS5047P zero) is not inside the travel: detach the motor shaft,
%      turn the motor until the live angle reads ~0 deg with the end effector at the centre,
%      reattach, and sweep again.
%   3. Find index (motor on, torque 0): push the end effector through the travel until the
%      drive reports closed loop (statusword bit 15).
%   4. Move to the centre and hold it (position loop on the STM32) until you click Stop.
%   The state (centre, end stops, time) is saved to src/config/startup_state.mat.
if nargin < 2, mdl = 'capstan_main'; end

fprintf(2, '\n  !! The motor must be ATTACHED to the capstan and the END EFFECTOR must be FREE.\n');
fprintf(2, '  !! Keep a hand near the Nucleo RESET button (stops EtherCAT -> drive disables).\n\n');
if ~strcmpi(strtrim(input('  Type y to continue: ', 's')), 'y'), state = []; return; end

% --- start the model with the motor off, sweep command active -------------------------
config.hw.motor.Enable  = MotorEnable.Off;   % experiment enable stays off during start-up
config.hw.var.sim_time  = inf;
assignin('base', 'config', config);
ensure_startup_params();
set_startup_cmd(mdl, 1);

open(mdl);
set_param(mdl, 'SimulationMode', 'external');
cleanup = onCleanup(@() stop_model(mdl));    % Ctrl+C or error: motor off, stop run
fprintf('[startup] Building (if needed), flashing and connecting...\n');
set_param(mdl, 'SimulationCommand', 'connect');
set_param(mdl, 'SimulationCommand', 'start');
wait_for_signal(mdl, 'angle', 20);
set_startup_cmd(mdl, 1);                     % (re)enter sweep so min/max start fresh

% --- 1/2. sweep, and fix the index position if needed ----------------------------------
while true
    fprintf('\n[startup] SWEEP: move the end effector slowly by hand to BOTH end stops, then click Continue.\n');
    prompt_window(mdl, 'Sweep', ...
        'Move the end effector slowly to BOTH end stops, then click Continue.', ...
        {'angle', 'th_min', 'th_max'});
    thMin = sdi_live_value(mdl, 'th_min');
    thMax = sdi_live_value(mdl, 'th_max');
    idxIn = sdi_live_value(mdl, 'idx_in');
    if ~(thMax - thMin > 0.05)
        fprintf(2, '[startup] Travel too small (%.3f rad). Sweep again.\n', thMax - thMin);
        continue
    end
    fprintf('[startup] Travel %.1f deg (%.4f .. %.4f rad), centre %.4f rad.\n', ...
        rad2deg(thMax - thMin), thMin, thMax, (thMin + thMax)/2);
    if idxIn > 0.5, break; end

    fprintf(2, ['\n[startup] The encoder index (AS5047P zero) is NOT inside the travel.\n' ...
                '  1. Put the end effector at the CENTRE (middle between the end stops).\n' ...
                '  2. Detach the motor shaft from the capstan.\n' ...
                '  3. Turn the motor until the live angle reads ~0 deg.\n' ...
                '  4. Reattach the shaft without moving the end effector, then click Done.\n']);
    live_angle_window(mdl);
    set_startup_cmd(mdl, 4);  pause(0.2);
    set_startup_cmd(mdl, 1);  % new sweep with fresh min/max
end

% --- 3. find the index -----------------------------------------------------------------
t0 = tic;                                    % EtherCAT must be running before enabling
while sdi_live_value(mdl, 'wkc') ~= double(WkcStatus.OK)
    if toc(t0) < 0.5
        fprintf(2, '[startup] EtherCAT not ready (wkc = %s). Is the C5-E powered? Waiting up to 30 s...\n', ...
            char(WkcStatus(sdi_live_value(mdl, 'wkc'))));
    end
    if toc(t0) > 30
        error('startup:ecat', 'EtherCAT not running (drive off?). Power the C5-E and run again.');
    end
    pause(0.5);
end
set_startup_cmd(mdl, 2);
pause(1.0);                                  % drive enables; bit 15 comes at once if the index
if sdi_live_value(mdl, 'idx_found') > 0.5    % was already seen since the drive's power-up
    fprintf('\n[startup] Index already known since drive power-up - skipping the index search.\n');
else
fprintf(['\n[startup] FIND INDEX: motor is on with torque 0 (it may feel notchy).\n' ...
         '          Push the end effector slowly through the travel...\n']);
t0 = tic;
while sdi_live_value(mdl, 'idx_found') < 0.5
    if toc(t0) > 120, error('startup:index', 'Index not found within 120 s.'); end
    if sdi_live_value(mdl, 'startup_phase') == double(StartupPhase.Fault)
        error('startup:fault', 'Drive fault during index search.');
    end
    pause(0.2);
end
fprintf('[startup] Index found, drive in closed loop. Let go of the end effector.\n');
pause(1.5);
end

% --- 4. move to centre and hold --------------------------------------------------------
if ~confirm_window('Move to centre', ...
        ['The motor will now MOVE the end effector to the centre. ' ...
         'Hands off the end effector and the motor. Start?'])
    fprintf('[startup] Cancelled before moving to the centre - motor off.\n');
    state = [];
    return                                   % onCleanup: motor off, run stopped
end
set_startup_cmd(mdl, 3);
t0 = tic;
while sdi_live_value(mdl, 'startup_phase') ~= double(StartupPhase.Hold)
    if sdi_live_value(mdl, 'startup_phase') == double(StartupPhase.Fault)
        error('startup:fault', 'Tracking error too large while moving to the centre.');
    end
    if toc(t0) > 30, error('startup:center', 'Did not reach the centre within 30 s.'); end
    pause(0.2);
end

state.center = sdi_live_value(mdl, 'startup_center_w');   % wrapped, 0..2*pi
state.th_min = thMin;
state.th_max = thMax;
state.travel = thMax - thMin;
state.time   = datetime('now');
save(startup_state_file(), 'state');
ensure_startup_params(state.center);
fprintf('[startup] Holding the centre (%.4f rad). Saved to %s\n', state.center, startup_state_file());
fprintf('[startup] Holding. Click "Stop (motor off)" in the window to end.\n');
hold_window(mdl);
end

% =======================================================================================
function wait_for_signal(mdl, name, timeout)
t0 = tic;
while isnan(sdi_live_value(mdl, name))
    if toc(t0) > timeout
        error('startup:nodata', 'No live "%s" data after %d s (is it logged?).', name, timeout);
    end
    pause(0.2);
end
end

function prompt_window(mdl, ttl, msg, names)
% Window with live values and a Continue button (the Command Window does not take
% keyboard input reliably while external mode is streaming).
f = uifigure('Name', ttl, 'Position', [100 100 420 120 + 30*numel(names)]);
uilabel(f, 'Position', [15 75 + 30*numel(names) 390 40], 'Text', msg, 'WordWrap', 'on');
lbl = gobjects(numel(names), 1);
for k = 1:numel(names)
    lbl(k) = uilabel(f, 'Position', [15 65 + 30*(numel(names)-k) 390 25], 'FontSize', 16, 'Text', names{k});
end
uibutton(f, 'Text', 'Continue', 'Position', [160 15 100 35], 'ButtonPushedFcn', @(~,~) delete(f));
while isvalid(f)
    for k = 1:numel(names)
        v = sdi_live_value(mdl, names{k});
        if isvalid(f), lbl(k).Text = sprintf('%-8s %+9.4f rad  (%+7.1f deg)', names{k}, v, rad2deg(v)); end
    end
    pause(0.1);
end
end

function live_angle_window(mdl)
f = uifigure('Name', 'Encoder angle', 'Position', [100 100 360 180]);
lbl = uilabel(f, 'Position', [20 80 320 60], 'FontSize', 28, 'Text', '-');
uibutton(f, 'Text', 'Done', 'Position', [130 20 100 35], 'ButtonPushedFcn', @(~,~) delete(f));
while isvalid(f)
    a = sdi_live_value(mdl, 'angle');
    if ~isnan(a)
        lbl.Text = sprintf('%+7.1f deg', rad2deg(mod(a + pi, 2*pi) - pi));
    end
    pause(0.1);
end
end

function ok = confirm_window(ttl, msg)
% Yes/No window (the Command Window does not take keyboard input while streaming).
f = uifigure('Name', ttl, 'Position', [100 100 400 170]);
uilabel(f, 'Position', [15 70 370 85], 'Text', msg, 'WordWrap', 'on', 'FontSize', 14);
choice = 0;
uibutton(f, 'Text', 'Start', 'Position', [60 20 120 40], 'BackgroundColor', [0.5 0.8 0.5], ...
    'ButtonPushedFcn', @(~,~) set_choice(1));
uibutton(f, 'Text', 'Cancel (motor off)', 'Position', [220 20 140 40], ...
    'ButtonPushedFcn', @(~,~) set_choice(-1));
while isvalid(f) && choice == 0
    pause(0.1);
end
if isvalid(f), delete(f); end
ok = choice == 1;
    function set_choice(c), choice = c; end
end

function hold_window(mdl)
% Live hold display with a stop button (Ctrl+C can break the external mode link
% before the motor-off command reaches the board).
f = uifigure('Name', 'Holding centre', 'Position', [100 100 380 170]);
lbl = uilabel(f, 'Position', [15 70 350 80], 'FontSize', 15, 'Text', '-', 'WordWrap', 'on');
uibutton(f, 'Text', 'Stop (motor off)', 'Position', [115 15 150 40], ...
    'BackgroundColor', [0.9 0.3 0.3], 'ButtonPushedFcn', @(~,~) delete(f));
while isvalid(f) && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    ph = sdi_live_value(mdl, 'startup_phase');
    e  = sdi_live_value(mdl, 'ref') - sdi_live_value(mdl, 'angle');
    tq = sdi_live_value(mdl, 'torque_actual');
    if isvalid(f)
        lbl.Text = sprintf('phase %s\nerror %+8.4f rad (%+6.2f deg)\ntorque %+5.0f permille', ...
            char(StartupPhase(ph)), e, rad2deg(e), tq);
    end
    if ph == double(StartupPhase.Fault)
        fprintf(2, '[startup] Fault while holding.\n'); break
    end
    pause(0.2);
end
if isvalid(f), delete(f); end
end

function stop_model(mdl)
% Motor off first (retry: an interrupted link can refuse the first update), then stop.
for k = 1:5
    try
        set_startup_cmd(mdl, 4);
        break
    catch
        pause(0.5);
    end
end
pause(0.5);
try, set_param(mdl, 'SimulationCommand', 'stop'); catch, end
fprintf('[startup] Motor off command sent, run stopped. If the motor still hisses, press the Nucleo RESET.\n');
end
