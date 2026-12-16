function fig = stop_window(mdl, title)
%STOP_WINDOW Small window with live angle/x/force and a red "Stop (motor off)" button.
%   Stop first sets startup_cmd = 4 (torque 0, motor off), then stops the run.
%   Close it with delete(fig) after run_hw (and call set_startup_cmd(mdl, 0) for the next run).
if nargin < 2, title = 'Experiment'; end
fig = uifigure('Name', title, 'Position', [100 100 360 170]);
lbl = uilabel(fig, 'Position', [20 110 320 40], 'Text', 'Waiting for data...', 'FontSize', 13);
uibutton(fig, 'Text', 'Stop (motor off)', 'Position', [20 20 320 70], ...
    'BackgroundColor', [0.85 0.2 0.2], 'FontColor', [1 1 1], 'FontSize', 16, ...
    'ButtonPushedFcn', @(~, ~) stop_now(mdl, lbl));
tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.5, ...
    'TimerFcn', @(~, ~) show_live(mdl, lbl));
fig.DeleteFcn = @(~, ~) delete_timer(tmr);
start(tmr);
end

function show_live(mdl, lbl)
if ~isvalid(lbl), return; end
lbl.Text = sprintf('angle %.3f rad   x %.2f mm   force %.1f N', ...
    sdi_live_value(mdl, 'angle'), 1000*sdi_live_value(mdl, 'x_lin'), sdi_live_value(mdl, 'force'));
end

function stop_now(mdl, lbl)
try, lbl.Text = 'Stopping: motor off...'; catch, end
for k = 1:5                                              % motor off first, then stop the run
    try, set_startup_cmd(mdl, 4); break; catch, pause(0.1); end
end
pause(0.3);
try, set_param(mdl, 'SimulationCommand', 'stop'); catch, end
end

function delete_timer(tmr)
try, stop(tmr); delete(tmr); catch, end
end
