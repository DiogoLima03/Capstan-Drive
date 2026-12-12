function tau = ref_exp_sine(t, t_start, A, f0, f1, T, t_fade)
%REF_EXP_SINE Exponential (logarithmic) sine sweep [mNm] from f0 to f1 Hz in T s.
%   Instantaneous frequency f(t) = f0*(f1/f0)^(t/T): equal time per decade, as used
%   for the Bode plot (system identification) in the thesis. A raised-cosine fade of
%   t_fade s at both ends avoids torque jumps. Used by the "ExpSine" variant block.
tl = t - t_start;
if tl < 0 || tl > T
    tau = 0;
    return
end
L   = T / log(f1/f0);
phi = 2*pi*f0*L*(exp(tl/L) - 1);
w = 1;
if t_fade > 0
    if tl < t_fade
        w = 0.5 - 0.5*cos(pi*tl/t_fade);
    elseif tl > T - t_fade
        w = 0.5 - 0.5*cos(pi*(T - tl)/t_fade);
    end
end
tau = w*A*sin(phi);
end
