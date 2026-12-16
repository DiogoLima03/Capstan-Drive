function table = ref_table(amps, freqs, n_cycles)
%REF_TABLE Build a sine-sequence table for every amplitude x frequency combination.
%   table = ref_table([0.1 0.2 0.3], [0.1 0.5 1 2], 4)   % amplitudes in Nm
%   Order: for each amplitude, all frequencies from low to high. Rows [A f n].
[F, A] = meshgrid(sort(freqs), amps);
A = A.'; F = F.';
table = [A(:), F(:), repmat(n_cycles, numel(A), 1)];
end
