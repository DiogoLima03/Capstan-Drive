function dt = signal_delay(which, opt)
%SIGNAL_DELAY Delay [s] of a logged signal relative to torque_actual, for shifting it.
%   dt = signal_delay('force')    from results/signal_delay.mat (analyse_signal_delay)
%   dt = signal_delay('position')
%   dt = signal_delay(q, value)   value = number [s] -> that number; [] or 0 -> 0;
%                                 'auto' (default) -> from the file, 0 if there is none.
%   Prints what it uses, so a shift never happens without you seeing it.
if nargin < 2, opt = 'auto'; end
dt = 0;
if isnumeric(opt)
    if ~isempty(opt), dt = opt; end
    if dt ~= 0, fprintf('[delay] %s shifted by %.2f ms (given).\n', which, 1000*dt); end
    return
end
f = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', '..', 'results', 'signal_delay.mat');
if ~isfile(f)
    fprintf('[delay] no results/signal_delay.mat yet: %s NOT shifted (run analyse_signal_delay).\n', which);
    return
end
s = load(f, 'delay');
switch lower(which)
    case 'force',    fld = 'actual_to_force';
    case 'position', fld = 'actual_to_x';
    otherwise, error('signal_delay: which must be ''force'' or ''position''.');
end
if isfield(s.delay, fld)
    dt = s.delay.(fld);
    fprintf('[delay] %s shifted by %.2f ms (results/signal_delay.mat, measured %s).\n', ...
        which, 1000*dt, char(s.delay.date, 'yyyy-MM-dd'));
else
    fprintf('[delay] signal_delay.mat has no %s: %s NOT shifted.\n', fld, which);
end
end
