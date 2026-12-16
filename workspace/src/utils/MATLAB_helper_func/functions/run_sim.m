function run_sim(config)
%RUN_SIM Runs capstan_main.slx, places 'out' directly in Base Workspace, and runs autoPlot if enabled.
    arguments
        config (1,1) struct
    end

    assignin('base', 'config', config);

    % Run simulation and push 'out' directly into Base Workspace under the exact name 'out'
    % Model StopTime is config.hw.var.sim_time (hardware); in simulation use config.sim.var.sim_time
    stopTime = 10;
    if isfield(config.sim, 'var') && isfield(config.sim.var, 'sim_time'), stopTime = config.sim.var.sim_time; end
    simOut = sim('capstan_main', 'SimulationMode', 'normal', 'StopTime', num2str(stopTime));
    assignin('base', 'out', simOut);

    % Trigger plotting/saving via plotting_results (also puts 'plotData' in Base Workspace)
    if (isfield(config.sim, 'autoPlot') && config.sim.autoPlot) || ...
       (isfield(config.sim, 'saveLastSim') && config.sim.saveLastSim)
        plotData = plotting_results(simOut, config);
        assignin('base', 'plotData', plotData);
    end
end