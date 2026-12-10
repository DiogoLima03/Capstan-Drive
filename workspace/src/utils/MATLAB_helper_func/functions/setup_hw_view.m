function setup_hw_view(mdl)
    %SETUP_HW_VIEW Data Inspector 3x1 layout of the hardware sensors.
    %   Call BEFORE a run (layout carries over to the new run) or AFTER a run.
    %   During streaming the Data Inspector blocks changes; those are skipped, never an error.
    
    % signal name, subplot row, line colour, stored unit, display unit
    layout = {
        'angle',         1, [0.24 0.70 0.44], 'rad', 'rad'
        'rot_enc_error', 1, [0.93 0.69 0.13], '',    ''
        'x_lin',         2, [1.00 0.20 0.60], 'm',   'mm'
        'force',         3, [1.00 0.27 0.10], 'N',   'N'
        };
    nRows = max([layout{:,2}]);
    
    Simulink.sdi.view;
    
    run = Simulink.sdi.getCurrentSimulationRun(mdl);
    if isempty(run)
        try, run = Simulink.sdi.Run.getLatest; catch, run = []; end
    end
    if isempty(run) || run.SignalCount == 0
        fprintf('[setup_hw_view] No run with signals yet - layout will be set after the first run.\n');
        return
    end
    
    try
        Simulink.sdi.clearAllSubPlots;
        Simulink.sdi.setSubPlotLayout(nRows, 1);
    catch
        fprintf('[setup_hw_view] Data Inspector busy (streaming) - try again after the run.\n');
        return
    end
    
    for k = 1:size(layout, 1)
        sig = find_signal(run, layout{k,1});
        if isempty(sig), continue; end
        try
            sig.LineColor = layout{k,3};
            if ~isempty(layout{k,4})
                try
                    if isempty(sig.Units), sig.Units = layout{k,4}; end
                    sig.DisplayUnits = layout{k,5};
                catch
                    % units read-only in this version -> keep values as logged
                end
            end
            plotOnSubPlot(sig, layout{k,2}, 1, true);
        catch
            fprintf('[setup_hw_view] Could not set "%s" now (streaming) - skipped.\n', layout{k,1});
        end
    end
end
    
function sig = find_signal(run, name)
    sig = [];
    for i = 1:run.SignalCount
        s = run.getSignalByIndex(i);
        if strcmp(s.Name, name), sig = s; return; end
    end
end