function tau = ref_sine(t, t_start, A, f, n)
%REF_SINE Torque reference [mNm]: n whole cycles of A*sin(2*pi*f*(t - t_start)), else 0.
%   Starts and ends at 0, so the torque has no jumps. Used by the "Sine" variant block.
tl = t - t_start;
if tl >= 0 && tl < n/f
    tau = A*sin(2*pi*f*tl);
else
    tau = 0;
end
end
