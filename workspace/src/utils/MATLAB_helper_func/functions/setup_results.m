function outFile = setup_results(scriptPath, addTimestamp)
%SETUP_RESULTS Make ../results next to the experiment script and return the .mat file path.
%   outFile = setup_results(mfilename('fullpath'))        -> results/scriptName.mat
%   outFile = setup_results(mfilename('fullpath'), true)  -> results/scriptName_yyyyMMdd_HHmmss.mat
if nargin < 2, addTimestamp = false; end

[expDir, expName] = fileparts(scriptPath);
resultsDir = fullfile(expDir, '..', 'results');
if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

if addTimestamp
    stamp   = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    expName = expName + "_" + stamp;
end
outFile = fullfile(resultsDir, expName + ".mat");
end