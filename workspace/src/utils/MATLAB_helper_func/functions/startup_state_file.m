function f = startup_state_file()
%STARTUP_STATE_FILE Path of the saved start-up state (src/config/startup_state.mat).
cfgDir = fileparts(fileparts(which('default_config')));   % .../src/config
f = fullfile(cfgDir, 'startup_state.mat');
end
