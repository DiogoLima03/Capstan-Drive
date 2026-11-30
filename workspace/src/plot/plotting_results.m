function plotData = plotting_results(out, config)
    arguments
        out
        config (1,1) struct
    end

    % 1. Extract normalized signals into plotData struct
    plotData = extract_plot_data(out, config);

    % 2. Optionally save latest run in workspace/results/
    if isfield(config.sim, 'saveLastSim') && config.sim.saveLastSim
        workspaceDir = fileparts(fileparts(fileparts(which('main'))));
        resultsDir   = fullfile(workspaceDir, 'results');
        if ~exist(resultsDir, 'dir')
            mkdir(resultsDir);
        end
        save(fullfile(resultsDir, 'last_simulation_run.mat'), 'out', 'config');
    end

    % 3. Automatically open plots if autoPlot is enabled
    if isfield(config.sim, 'autoPlot') && config.sim.autoPlot
        PlotStatesEstDes(plotData);
        PlotError(plotData, config);
        PlotInput(plotData, config);
        Animate2LinkSCARA(plotData, config);
    end
end