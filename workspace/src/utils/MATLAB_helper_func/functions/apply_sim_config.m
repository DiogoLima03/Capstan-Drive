function apply_sim_config(config, paramFile)
    arguments
        config (1,1) struct
        paramFile {mustBeTextScalar} = "default_params"
    end

    % Strip .mlx or .m extension if the user included it in the string
    [~, paramScriptName, ~] = fileparts(char(paramFile));

    % Verify the parameter file exists on the MATLAB path before running
    if exist(paramScriptName, 'file') ~= 2 && exist(paramScriptName, 'file') ~= 6
        error('[SCARARobot] Parameter file "%s" not found on the MATLAB path.', paramScriptName);
    end

    % 1. Create Simulink.VariantControl objects for all variant subsystems
    variants = struct( ...
        'SystemSymSel',          config.sim.mode.system, ...
        'ControllerSel',         config.sim.mode.controller, ...
        'InputSaturationSel',    config.sim.mode.inputSaturation, ...
        'RefGenerationSel',      config.sim.mode.refGeneration, ...
        'StateObservabilitySel', config.sim.mode.stateObservability, ...
        'PayloadSel',            config.sim.mode.payload, ...
        'ExtDisturbancesSel',    config.sim.mode.disturbances.external, ...
        'MeasDisturbancesSel',   config.sim.mode.disturbances.measurements ...
    );

    fields = fieldnames(variants);
    for i = 1:numel(fields)
        vc = Simulink.VariantControl('Value', variants.(fields{i}));
        vc.ActivationTime = 'update diagram';
        assignin('base', fields{i}, vc);
    end

    % 2. Push config struct into Base Workspace so the parameter script can extend it
    assignin('base', 'config', config);

    % 3. Execute the selected parameter file (.mlx or .m) in Base Workspace
    evalin('base', paramScriptName);

    % Pull updated config back into function scope for linearization check
    config = evalin('base', 'config');

    % 4. Update linearized A, B, C, D matrices if requested
    if ~isfield(config.sim, 'reloadFunc')
        config.sim.reloadFunc = false;
    end
    ensure_linear_system_functions(config, config.sim.reloadFunc);

    % 5. Tunable start-up parameters used by the EtherCAT subsystem (startup_cmd, startup_center).
    %    Needed for every Update Diagram, also in simulation; keeps existing values.
    ensure_startup_params();

    % 6. Update local config helper
    evalin('base', 'generate_localConfig_from_workspace');
end