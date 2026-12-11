function setup_hw_view(mdl, force)
%SETUP_HW_VIEW Data Inspector layout in tabs:
%   Tab "EtherCAT": ecat_status, wkc, cia402_state, statusword (one per row)
%   Tab "Torque + sensors": torque_actual/torque_cmd, angle/enc_status, x_lin, force
%   setup_hw_view(mdl)        builds the layout only if one of its tabs is missing
%   setup_hw_view(mdl, true)  always rebuilds (after changing the layout table)

if nargin < 2, force = false; end

% tab name, signal, row, column, colour, line style, stored unit, display unit
layout = {
    'Torque + sensors', 'torque_actual', 1, 1, [0.85 0.33 0.10], '-',  '',    ''
    'Torque + sensors', 'torque_cmd',    1, 1, [0.15 0.15 0.15], '-', '',    ''
    'Torque + sensors', 'enc_status',    2, 1, [0.93 0.69 0.13], '-',  '',    ''
    'Torque + sensors', 'angle',         2, 1, [0.24 0.70 0.44], '-',  'rad', 'rad'
    'Torque + sensors', 'x_lin',         3, 1, [1.00 0.20 0.60], '-',  'm',   'mm'
    'Torque + sensors', 'force',         4, 1, [1.00 0.27 0.10], '-',  'N',   'N'
    'EtherCAT',         'ecat_status',   1, 1, [0.00 0.45 0.74], '-',  '',    ''
    'EtherCAT',         'wkc',           2, 1, [0.49 0.18 0.56], '-',  '',    ''
    'EtherCAT',         'cia402_state',  3, 1, [0.30 0.75 0.93], '-',  '',    ''
    'EtherCAT',         'mode_display',  4, 1, [0.15 0.50 0.45], '-',  '',    ''
    'EtherCAT',         'statusword',    5, 1, [0.47 0.67 0.19], '-',  '',    ''
    };

if ~force && all_tabs_exist(unique(layout(:,1), 'stable'))
    return                                   % every tab already set up -> skip
end

Simulink.sdi.view;

run = Simulink.sdi.getCurrentSimulationRun(mdl);
if isempty(run)
    try, run = Simulink.sdi.Run.getLatest; catch, run = []; end
end
if isempty(run) || run.SignalCount == 0
    fprintf('[setup_hw_view] No run with signals yet - layout will be set after the first run.\n');
    return
end

tabNames = unique(layout(:,1), 'stable');
useTabs = true;
try
    tg = Simulink.sdi.TabGroup;
catch err
    fprintf('[setup_hw_view] Tabs not available (%s) - using one tab.\n', err.message);
    useTabs = false;
end
try
    Simulink.sdi.clearAllSubPlots;           % clears ALL tabs, so only once
catch
    fprintf('[setup_hw_view] Data Inspector busy (streaming) - try again after the run.\n');
    return
end
for t = 1:numel(tabNames)
    rows = strcmp(layout(:,1), tabNames{t});
    L = layout(rows, :);

    if useTabs
        try
            tab = get_or_add_tab(tg, tabNames{t}, t);
            setActiveTab(tab);
        catch err
            fprintf('[setup_hw_view] Could not set up tab "%s" (%s) - using one tab.\n', tabNames{t}, err.message);
            useTabs = false;
            L = layout;                      % fall back: everything on the current tab
        end
    end

    try
        Simulink.sdi.setSubPlotLayout(max([L{:,3}]), max([L{:,4}]));
    catch
        fprintf('[setup_hw_view] Data Inspector busy (streaming) - try again after the run.\n');
        return
    end

    for k = 1:size(L, 1)
        sig = find_signal(run, L{k,2});
        if isempty(sig), continue; end
        try
            sig.LineColor  = L{k,5};
            sig.LineDashed = L{k,6};
            if ~isempty(L{k,7})
                try
                    if isempty(sig.Units), sig.Units = L{k,7}; end
                    sig.DisplayUnits = L{k,8};
                catch
                end
            end
            plotOnSubPlot(sig, L{k,3}, L{k,4}, true);
        catch
            fprintf('[setup_hw_view] Could not set "%s" now (streaming) - skipped.\n', L{k,2});
        end
    end
    if ~useTabs, break; end
end

if useTabs                                    % show the first tab at the end
    try, setActiveTab(get_or_add_tab(tg, tabNames{1}, 1)); catch, end
end
end

function tab = get_or_add_tab(tg, name, idx)
tab = [];
try, tab = getTabByName(tg, name); catch, end
if isempty(tab)
    allTabs = getAllTabs(tg);
    if numel(allTabs) >= idx
        tab = allTabs(idx);                  % reuse an existing tab (e.g. "Tab1")
    else
        tab = addTab(tg);
    end
    tab.Name = name;
end
end

function ok = all_tabs_exist(names)
ok = false;
try
    tg = Simulink.sdi.TabGroup;
    for i = 1:numel(names)
        if isempty(getTabByName(tg, names{i})), return; end
    end
    ok = true;
catch
    % a tab is missing (getTabByName errors) or no tabs at all
end
end

function sig = find_signal(run, name)
sig = getSignalsByName(run, name);          % one lookup instead of looping over all signals
if numel(sig) > 1, sig = sig(1); end
end
