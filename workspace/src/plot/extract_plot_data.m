function plotData = extract_plot_data(out, config)
    plotData.t   = out.x.time;
    plotData.N   = numel(plotData.t);
    plotData.step = 1;
    plotData.idx = 1:plotData.step:plotData.N;
    idx = plotData.idx;

    % --- 1. Plant States ---
    x = extract_4ch(out.x.signals.values);
    plotData.q1     = x(idx, 1);
    plotData.q2     = x(idx, 2);
    plotData.dot_q1 = x(idx, 3);
    plotData.dot_q2 = x(idx, 4);

    % --- 2. Estimated States ---
    x_est = extract_4ch(out.x_est.signals.values);
    plotData.q1_est     = x_est(idx, 1);
    plotData.q2_est     = x_est(idx, 2);
    plotData.dot_q1_est = x_est(idx, 3);
    plotData.dot_q2_est = x_est(idx, 4);

    % --- 3. Desired / Reference States ---
    raw_xd = out.x_d.signals.values;
    if config.sim.mode.refGeneration == RefGeneration.Trajectory
        x_d = extract_4ch(raw_xd);
        plotData.q1_d     = x_d(idx, 1);
        plotData.q2_d     = x_d(idx, 2);
        plotData.dot_q1_d = x_d(idx, 3);
        plotData.dot_q2_d = x_d(idx, 4);
    elseif config.sim.mode.refGeneration == RefGeneration.Regulation
        plotData.q1_d     = raw_xd(1, 1);
        plotData.q2_d     = raw_xd(1, 2);
        plotData.dot_q1_d = raw_xd(1, 3);
        plotData.dot_q2_d = raw_xd(1, 4);
    else
        error("extract_plot_data: Incompatible config.sim.mode.refGeneration");
    end

    % --- 4. Integral Controller States (optional signal) ---
    plotData.has_ei = false;
    plotData.e_i    = [];
    plotData.e_i_t  = [];
    plotData.e_int_q_1 = [];
    plotData.e_int_q_2 = [];

    try
        ei_sig = out.get('e_i');
        if ~isempty(ei_sig)
            plotData.has_ei = true;
            plotData.e_i    = ei_sig.signals.values;
            if isfield(ei_sig, 'time'), plotData.e_i_t = ei_sig.time; end
            ei_mat = extract_nch(plotData.e_i, 2);
            plotData.e_int_q_1 = ei_mat(:, 1);
            plotData.e_int_q_2 = ei_mat(:, 2);
        end
    catch
        % e_i not logged in this controller mode
    end

    % --- 5. Input Torque ---
    u = extract_nch(out.u.signals.values, 2);
    plotData.u1 = u(idx, 1);
    plotData.u2 = u(idx, 2);
end

% Local helper: normalizes 3D [Nch x 1 x N] or 2D [Nch x N] / [N x Nch] to [N x Nch]
function M = extract_nch(raw, nCh)
    if ndims(raw) == 3
        M = squeeze(raw).';
    elseif size(raw, 1) == nCh && size(raw, 2) ~= nCh
        M = raw.';
    else
        M = raw;
    end
end

function M = extract_4ch(raw)
    M = extract_nch(raw, 4);
end