function tau = ref_ramp(t, t_start, tau_max, T, dir)
%REF_RAMP Torque reference [Nm]: 0 until t_start, then a linear ramp to dir*tau_max in T seconds, then hold.
%   dir = +1 or -1. Used by the "Ramp" variant block (direction and sign check).
tl = t - t_start;
if tl <= 0
    tau = 0;
elseif tl < T
    tau = dir * tau_max * tl / T;
else
    tau = dir * tau_max;
end
end
