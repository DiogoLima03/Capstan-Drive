function Simulink_startup()
    % Only run startup.m if the project hasn't added src/ to the path yet
    if isempty(which('apply_sim_config'))
        modelDir      = fileparts(get_param(bdroot, 'FileName'));
        repoRoot      = fullfile(modelDir, '..', '..', '..');
        startupScript = fullfile(repoRoot, 'startup.m');
        if exist(startupScript, 'file')
            run(startupScript);
        end
    end
end