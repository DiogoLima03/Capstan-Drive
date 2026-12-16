function [lev, t0, t1] = ref_staircase_levels(stair, t_start)
%REF_STAIRCASE_LEVELS All levels of the staircase with their start/end times (analysis, run time).
%   stair: config.ref.stair (tau_max, n_steps, n_loops, t_hold)
%   lev [Nm], t0/t1 [s] column vectors; t1(end) = end of the staircase.
n = 4*stair.n_steps*stair.n_loops + 1;
lev = zeros(n, 1);
for k = 1:n
    tk = t_start + (k - 0.5)*stair.t_hold;
    lev(k) = ref_staircase(tk, t_start, stair.tau_max, stair.n_steps, stair.n_loops, stair.t_hold);
end
t0 = t_start + (0:n-1)'*stair.t_hold;
t1 = t0 + stair.t_hold;
end
