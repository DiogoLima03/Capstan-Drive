function startup()
    % Locate repository root automatically
    repoRoot   = fileparts(mfilename('fullpath'));
    workDir    = fullfile(repoRoot, 'workspace');
    cacheDir   = fullfile(repoRoot, '.cache');
    codegenDir = fullfile(repoRoot, 'codegen');

    % Ensure cache and codegen folders exist
    if ~exist(cacheDir, 'dir'),   mkdir(cacheDir);   end
    if ~exist(codegenDir, 'dir'), mkdir(codegenDir); end

    % Route Simulink cache (.slxc, slprj) and codegen away from source files
    Simulink.fileGenControl('set', ...
        'CacheFolder', cacheDir, ...
        'CodeGenFolder', codegenDir, ...
        'createDir', true);

    % Add to path usable function and files
    addpath(genpath(fullfile(workDir, 'src')));
    addpath(fullfile(workDir, 'experiments'));
    addpath(fullfile(workDir, 'analysis'));

    % Checks if user has the right dependencies
    requirementsCheck();

    % Switch Current Folder view into the clean workspace
    if exist(workDir, 'dir')
        cd(workDir);
    end

    % 6. Open capstan_main Simulink model if it isn't already open
    if ~bdIsLoaded('capstan_main')
        open_system('capstan_main');
    end

    fprintf('<a href="">[CapstanDrive] Workspace initialized.</a>\n');
end