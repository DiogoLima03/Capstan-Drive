function data = run_hw(config, mdl)
%RUN_HW Build (if needed), flash, connect and run the model on the STM32 in External mode; return logged signals.
    if nargin < 2, mdl = 'capstan_main'; end
    
    assignin('base', 'config', config);   % the model reads 'config' from the base workspace
    ensure_startup_params();               % startup_cmd / startup_center must exist to compile
    set_startup_cmd(mdl, 0);               % normal experiment mode
    
    open(mdl);
    restore = onCleanup(@() restore_outputs(mdl));   % restore setting afterwards, never errors
    
    set_param(mdl, 'SimulationMode', 'external');
    set_param(mdl, 'ReturnWorkspaceOutputs', 'off');
    
    fprintf('<a href="">[capstanDrive][hw] Building (if needed), flashing and connecting %s...</a>\n', mdl);
    set_param(mdl, 'SimulationCommand', 'connect');    % builds + flashes only when the model changed
    
    fprintf('<a href="">[capstanDrive][hw] Started (stop time %g s)</a>\n', config.hw.var.sim_time);
    t0 = tic;
    set_param(mdl, 'SimulationCommand', 'start');
    
    while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
        pause(0.5);
    end
    fprintf('<a href="">[capstanDrive][hw] Ended after %.1f s</a>\n', toc(t0));
    
    sdiRun = Simulink.sdi.getCurrentSimulationRun(mdl);
    data   = sdiRun.export;
end

function restore_outputs(mdl)
    try
        set_param(mdl, 'ReturnWorkspaceOutputs', 'on');
    catch
        % model still running or closed - nothing to restore now
    end
end