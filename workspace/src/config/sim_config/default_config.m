function config = default_config()
    % This is configuration for modes of operation (not parameters)
    config.sim.mode.system                               = SystemSym.Experiment;
    config.sim.mode.controller                           = ControllerType.None;
    config.sim.mode.controllerConfig.action              = ControllerAction.PID_zeta_omega;
    config.sim.mode.controllerConfig.payloadCompensation = ControllerPayloadCompensation.NotActive;
    config.sim.mode.payload                              = Payload.None;
    config.sim.mode.inputSaturation                      = InputSaturation.NotActive;
    config.sim.mode.refGeneration                        = RefGeneration.Constant;   % torque reference type (Constant / Sine / ExpSine / SineSequence)
    config.sim.mode.stateObservability                   = StateObservability.FullStateMeasurement;
    config.sim.mode.disturbances.external                = ExtDisturbances.None;
    config.sim.mode.disturbances.measurements            = MeasDisturbances.None;
    config.sim.reloadFunc                                = false;
    config.sim.autoPlot                                  = true; % plots each simulation runned
    config.sim.saveLastSim                               = true; % saves last simulation in last_simulation_run

    config.hw.autoPlot                                   = true; % auto plots the hardware signals
    
    % motor
    config.hw.motor.Enable                                = MotorEnable.Off;              % turn on the motor
    config.hw.motor.Mode                                  = MotorMode.TorqueCommands;     % sets the mode of the motor (torque or velocity mode)
end