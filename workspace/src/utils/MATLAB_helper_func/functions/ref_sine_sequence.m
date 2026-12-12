function [tau, seg] = ref_sine_sequence(t, t_start, table, t_pause)
%REF_SINE_SEQUENCE Several sines one after the other [mNm].
%   table rows: [A_mNm f_Hz n_cycles]. Row k runs n_cycles whole cycles, then the torque
%   is 0 for t_pause s before row k+1. seg = active row (0 = pause / before / after).
%   Every row starts and ends at 0 torque. Used by the "SineSequence" variant block.
tau = 0;
seg = 0;
tk  = t_start;
for k = 1:size(table, 1)
    A = table(k,1); f = table(k,2); n = table(k,3);
    dur = n / f;
    if t >= tk && t < tk + dur
        tau = A*sin(2*pi*f*(t - tk));
        seg = k;
        return
    end
    tk = tk + dur + t_pause;
end
end
