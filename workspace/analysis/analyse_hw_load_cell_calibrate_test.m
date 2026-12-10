%% Analysis: Load cell calibration over several runs (gain k and zero offset c0)
clearvars; close all; clc;

%% 1. Runs to include (one row per run: file name and its event times)
runs = struct( ...
    'name',     {'run_hw_load_cell_calibrate_test_20261209_230549', ...
                 'run_hw_load_cell_calibrate_test_20261209_225422', ...
                  'run_hw_load_cell_calibrate_test_20261209_224903'}, ...   % add more here
    't_events', {[15 30 45], ...
                 [15 30 45], ...
                 [15 30 45]}, ...                                    % [s] hung / removed, per run
    'state0',   {0, 0, 0});                                                   % 0 = starts unloaded, 1 = loaded

%% 2. Calibration settings (same for all runs)
m        = 5.008;              % [kg]  calibration mass (weighed)
g        = 9.81;               % [m/s^2]
k_old    = -9.45745e-05;             % [N/count] gain used in adc_decode DURING these runs
c0_old   = 0;                  % [counts]  offset used in adc_decode DURING these runs
t_settle = 3.0;                % [s] ignored after each event
t_guard  = 1.0;                % [s] ignored before each event
t_start  = 2.0;                % [s] ignored at the start of each run

analysisDir = fileparts(mfilename('fullpath'));
resultsDir  = fullfile(analysisDir, '..', 'results');
nRuns = numel(runs);

%% 3. Analyse each run
res = struct('t', {}, 'code', {}, 'idle', {}, 'loaded', {}, 'F0', {}, 'Fm', {}, 'step', {}, 'c0', {});
for r = 1:nRuns
    % load
    [~, baseName, ext] = fileparts(runs(r).name);
    if isempty(ext), ext = '.mat'; end
    resultFile = fullfile(resultsDir, [baseName, ext]);
    if ~exist(resultFile, 'file')
        error('[%s] Result file not found: %s', mfilename, resultFile);
    end
    S = load(resultFile, 'data');

    % extract force
    forceSig = S.data.get("force");
    if isa(forceSig, 'Simulink.SimulationData.Dataset'), forceSig = forceSig{1}; end
    t = forceSig.Values.Time(:);
    F = double(squeeze(forceSig.Values.Data)); F = F(:);

    % segment masks
    [idle, loaded] = build_masks(t, runs(r).t_events, runs(r).state0, t_start, t_settle, t_guard, baseName);

    % per-run results
    code = F / k_old + c0_old;                    % raw ADC counts
    res(r).t      = t;
    res(r).code   = code;
    res(r).idle   = idle;
    res(r).loaded = loaded;
    res(r).F0     = mean(F(idle));
    res(r).Fm     = mean(F(loaded));
    res(r).step   = res(r).Fm - res(r).F0;
    res(r).c0     = mean(code(idle));
end

%% 4. Combine runs
steps = [res.step];
c0s   = [res.c0];
k_runs = k_old * (m*g) ./ steps;                  % k from each run alone

step_mean = mean(steps);
k_new     = k_old * (m*g) / step_mean;            % k from the mean step
c0_new    = mean(c0s);

%% 5. Print
fprintf('\n--- Per run (old calibration) ---\n');
fprintf('  #   step [N]   error [%%]   k [N/count]     c0 [counts]   file\n');
for r = 1:nRuns
    fprintf('%3d  %9.3f  %9.2f   %.5e   %12.0f   %s\n', r, steps(r), ...
        100*(abs(steps(r))-m*g)/(m*g), k_runs(r), c0s(r), runs(r).name);
end

fprintf('\n--- Combined (%d runs) ---\n', nRuns);
fprintf('Step    : %.3f N  (expected %.3f N), spread between runs: std %.3f N (%.2f %%)\n', ...
    step_mean, m*g, std(steps), 100*std(steps)/abs(step_mean));
fprintf('k_new   = %.5e N/count  (std over runs %.2e, %.2f %%)\n', k_new, std(k_runs), 100*std(k_runs)/abs(k_new));
fprintf('c0_new  = %.0f counts  (std over runs %.0f counts = %.3f N)\n', c0_new, std(c0s), abs(k_new)*std(c0s));
fprintf('\nUse in adc_decode:  force = %.5e * (double(code) - %.0f);\n\n', k_new, c0_new);

%% 6. Plot every run with the combined calibration
figure('Name', 'Load cell calibration - all runs');
hold on; grid on;
for r = 1:nRuns
    F_cal = k_new * (res(r).code - c0_new);
    plot(res(r).t, F_cal, 'DisplayName', sprintf('run %d', r));
end
yline(0, 'g--', 'HandleVisibility', 'off');
yline(m*g, 'r--', sprintf('%.2f N', m*g), 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Force [N] (new calibration)');
title(sprintf('Combined: k = %.4e N/count, c0 = %.0f counts (%d runs)', k_new, c0_new, nRuns));
legend('Location', 'best');

%% --- Local function  ---
function [idle, loaded] = build_masks(t, t_events, state0, t_start, t_settle, t_guard, name)
    edges  = [t_start, t_events, t(end)];
    nSeg   = numel(edges) - 1;
    idle   = false(size(t));
    loaded = false(size(t));
    state  = state0;
    for i = 1:nSeg
        t_a = edges(i)   + (i > 1)    * t_settle;
        t_b = edges(i+1) - (i < nSeg) * t_guard;
        seg = t >= t_a & t <= t_b;
        if ~any(seg)
            error('[%s] Segment %d (%.1f-%.1f s) is empty. Check t_events.', name, i, t_a, t_b);
        end
        if state == 0, idle = idle | seg; else, loaded = loaded | seg; end
        state = 1 - state;
    end
end