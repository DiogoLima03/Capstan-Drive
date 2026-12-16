function [tau, step] = ref_staircase(t, t_start, tau_max, n_steps, n_loops, t_hold)
%REF_STAIRCASE Staircase torque reference [Nm] for static hysteresis.
%   Levels: 0 -> +tau_max -> 0 -> -tau_max -> 0 in steps of tau_max/n_steps, repeated
%   n_loops times, then a final 0. Every level is held t_hold seconds.
%   step = number of the current level (1 = first 0 level, 0 = before t_start / after the end).
%   Total time after t_start: (4*n_steps*n_loops + 1)*t_hold (see ref_staircase_levels).
%   Used by the "Staircase" variant block; codegen friendly (no arrays).
tau = 0;
step = 0;
tl = t - t_start;
if tl < 0, return; end
n_lev = 4*n_steps*n_loops + 1;
i = floor(tl / t_hold);                  % 0-based level index
if i >= n_lev, return; end
step = i + 1;
p = mod(i, 4*n_steps);                   % position within one loop (triangle wave)
if p <= n_steps
    frac = p / n_steps;
elseif p <= 3*n_steps
    frac = (2*n_steps - p) / n_steps;
else
    frac = (p - 4*n_steps) / n_steps;
end
tau = frac * tau_max;
end
