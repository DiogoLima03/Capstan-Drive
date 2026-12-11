function ensure_startup_params(center)
%ENSURE_STARTUP_PARAMS Create the tunable start-up parameters in the base workspace.
%   startup_cmd    uint8  0 = normal (experiment), 1 = sweep (motor off), 2 = find index,
%                         3 = move to centre and hold, 4 = motor off
%   startup_center double saved centre angle (rad, 0..2*pi), used when no sweep was done this run
%   Both are ExportedGlobal, so they stay tunable in external mode although the model inlines parameters.
if ~is_param('startup_cmd')
    p = Simulink.Parameter(uint8(0));
    p.DataType = 'uint8';  p.StorageClass = 'ExportedGlobal';
    assignin('base', 'startup_cmd', p);
end
if ~is_param('startup_center')
    p = Simulink.Parameter(0);
    p.DataType = 'double'; p.StorageClass = 'ExportedGlobal';
    assignin('base', 'startup_center', p);
end
if nargin >= 1 && ~isempty(center)
    p = evalin('base', 'startup_center');
    p.Value = double(center);
end
end

function tf = is_param(name)
tf = evalin('base', sprintf('exist(''%s'',''var'')', name)) && ...
     isa(evalin('base', name), 'Simulink.Parameter');
end
