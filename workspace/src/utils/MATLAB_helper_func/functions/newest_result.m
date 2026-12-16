function f = newest_result(prefix, exclude)
%NEWEST_RESULT Newest results/<prefix>_*.mat (analysis files left out).
%   f = newest_result('run_sim_springSystem')
%   f = newest_result('run_sim_springSystem', '_stair_')   also leaves out names containing '_stair_'
resDir = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', '..', 'results');
d = dir(fullfile(resDir, [prefix '_*.mat']));
d = d(~contains({d.name}, '_analysis'));
if nargin > 1 && ~isempty(exclude), d = d(~contains({d.name}, exclude)); end
if isempty(d), error('newest_result:none', 'No results for %s yet.', prefix); end
[~, i] = max([d.datenum]);
f = fullfile(d(i).folder, d(i).name);
fprintf('Analysing %s\n', d(i).name);
end
