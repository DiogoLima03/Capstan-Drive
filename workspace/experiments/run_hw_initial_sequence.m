%% Experiment: start-up sequence (end stops, centre, encoder index, hold centre)
% Needed once after every power-up of the C5-E: the drive only runs closed loop after
% the encoder index has been passed. Sweep by hand -> end stops and centre -> find the
% index -> move to the centre and hold. Saves src/config/startup_state.mat, which
% check_startup() reads in the other experiments.
% Setup: motor ATTACHED to the capstan, end effector FREE. Stop with the window button.

clearvars; close all; clc;

config = default_config();
config.sim.mode.controller      = ControllerType.None;   % experiment torque 0; the start-up logic drives the motor
config.sim.mode.refGeneration   = RefGeneration.Constant;
config.sim.mode.inputSaturation = InputSaturation.Active;
apply_sim_config(config, 'default_params');
config = evalin('base', 'config');

state = startup_capstan(config);
