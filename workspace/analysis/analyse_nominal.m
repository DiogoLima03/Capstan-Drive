%% Analysis: Single Simulation Run Visualization
clearvars; close all; clc;

% --- User Configuration ---
runName = 'run_nominal';   % Change to any saved result file in results/ (with or without .mat)

% 1. Resolve path to saved result file
analysisDir = fileparts(mfilename('fullpath'));
[~, baseName, ext] = fileparts(runName);
if isempty(ext)
    ext = '.mat';
end
resultFile = fullfile(analysisDir, '..', 'results', [baseName, ext]);

if ~exist(resultFile, 'file')
    error('[%s] Result file not found: %s\nVerify runName or run the corresponding experiment script first.', ...
        mfilename, resultFile);
end

% 2. Load simulation output and saved configuration
data   = load(resultFile, 'out', 'config');
out    = data.out;
config = data.config;

% 3. Force autoPlot on for analysis visualization, without re-saving the .mat file
config.sim.autoPlot    = true;
config.sim.saveLastSim = false;

% 4. Extract plotData and generate all plots & animation
plotData = plotting_results(out, config);