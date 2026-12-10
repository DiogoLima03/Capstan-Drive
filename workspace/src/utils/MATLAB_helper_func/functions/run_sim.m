function run_sim(config)
%RUN_SIM Runs capstan_main.slx, places 'out' directly in Base Workspace, and runs autoPlot if enabled.
    arguments
        config (1,1) struct
    end

    assignin('base', 'config', config);

    % Run simulation and push 'out' directly into Base Workspace under the exact name 'out'
    simOut = sim('capstan_main', 'SimulationMode', 'normal');
    assignin('base', 'out', simOut);

    % Trigger plotting/saving via plotting_results (also puts 'plotData' in Base Workspace)
    if (isfield(config.sim, 'autoPlot') && config.sim.autoPlot) || ...
       (isfield(config.sim, 'saveLastSim') && config.sim.saveLastSim)
        plotData = plotting_results(simOut, config);
        assignin('base', 'plotData', plotData);
    end
end