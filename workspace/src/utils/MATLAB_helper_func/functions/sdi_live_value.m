function v = sdi_live_value(mdl, name)
%SDI_LIVE_VALUE Latest value of a logged signal of the running model (NaN if none yet).
v = NaN;
try
    run = Simulink.sdi.getCurrentSimulationRun(mdl);
    if isempty(run), return; end
    sig = run.getSignalsByName(name);
    if isempty(sig), return; end
    d = sig(1).Values.Data;
    if ~isempty(d), v = double(d(end)); end
catch
end
end
