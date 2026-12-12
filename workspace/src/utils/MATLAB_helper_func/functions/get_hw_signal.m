function [t, v] = get_hw_signal(data, name)
%GET_HW_SIGNAL Time and values of a logged signal from run_hw's Dataset (empty if missing).
t = []; v = [];
try
    el = data.getElement(name);
catch
    return
end
if isempty(el), return; end
if isa(el, 'Simulink.SimulationData.Dataset'), el = el.getElement(1); end
ts = el.Values;
t = ts.Time(:);
v = double(squeeze(ts.Data));
v = v(:);
end
