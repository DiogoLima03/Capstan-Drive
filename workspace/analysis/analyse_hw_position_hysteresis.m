%% Analysis: displacement hysteresis (run_hw_position_hysteresis)
% Loads the newest result (or set resultFile) and plots displacement vs motor torque loops
% and hysteresis vs frequency per amplitude (thesis figure 3.5).

clearvars; close all; clc;
resultFile = newest_result('run_hw_position_hysteresis');   % or a full path to a .mat file
res = analyse_hysteresis(resultFile, 'position');

function f = newest_result(prefix)
d = dir(fullfile(fileparts(mfilename('fullpath')), '..', 'results', [prefix '_*.mat']));
d = d(~contains({d.name}, '_analysis'));
if isempty(d), error('No results for %s yet.', prefix); end
[~, i] = max([d.datenum]);
f = fullfile(d(i).folder, d(i).name);
fprintf('Analysing %s\n', d(i).name);
end
