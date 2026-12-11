function set_startup_cmd(mdl, cmd)
%SET_STARTUP_CMD Send a start-up command to the running board (see ensure_startup_params).
ensure_startup_params();
p = evalin('base', 'startup_cmd');
p.Value = uint8(cmd);
if bdIsLoaded(mdl) && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    set_param(mdl, 'SimulationCommand', 'update');   % download the new value to the board
end
end
