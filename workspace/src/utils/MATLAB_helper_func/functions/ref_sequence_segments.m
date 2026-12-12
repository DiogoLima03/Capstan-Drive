function seg = ref_sequence_segments(table, t_start, t_pause)
%REF_SEQUENCE_SEGMENTS Start/end time of every row of a sine sequence (for analysis and run time).
%   seg(k).t0, seg(k).t1, seg(k).A [mNm], seg(k).f [Hz], seg(k).n [cycles]
tk = t_start;
seg = struct('t0', {}, 't1', {}, 'A', {}, 'f', {}, 'n', {});
for k = 1:size(table, 1)
    dur = table(k,3) / table(k,2);
    seg(k).t0 = tk;  seg(k).t1 = tk + dur;
    seg(k).A  = table(k,1);  seg(k).f = table(k,2);  seg(k).n = table(k,3);
    tk = tk + dur + t_pause;
end
end
