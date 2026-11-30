% function Animate2LinkSCARA(plotData, config)
% % Animate2LinkSCARA  Real-time animation of a planar 2-link SCARA robot,
% % with end-effector trajectory plotting.
% %
% % Requirements:
% %   - plotData.q1, plotData.q2 are already strided (same length)
% %   - plotData.step exists (stride used)
% %   - config.sim.var.time_step exists (base simulation sample time)
% %
% % Optional (tracking mode only):
% %   - plotData.q1_d, plotData.q2_d: desired joint trajectories
% %     If q*_d are scalars or constant signals (regulation), desired EE path
% %     is NOT plotted.
% 
%     % --- Link lengths ---
%     if ~isfield(config,'robot') || ~isfield(config.robot,'geom') || ...
%        ~isfield(config.robot.geom,'l1') || ~isfield(config.robot.geom,'l2')
%         error("Animate2LinkSCARA: config.robot.geom.l1/l2 are missing.");
%     end
%     l1 = config.robot.geom.l1;
%     l2 = config.robot.geom.l2;
% 
%     % --- Frame timing ---
%     if ~isfield(config,'sim') || ~isfield(config.sim,'var') || ~isfield(config.sim.var,'time_step')
%         error("Animate2LinkSCARA: config.sim.var.time_step is missing.");
%     end
%     Ts = config.sim.var.time_step;
% 
%     if ~isfield(plotData,'step') || isempty(plotData.step)
%         error("Animate2LinkSCARA: plotData.step is missing.");
%     end
%     stride = plotData.step;
%     dt_frame = Ts * stride;
% 
%     % --- Strided states ---
%     if ~isfield(plotData,'q1') || ~isfield(plotData,'q2')
%         error("Animate2LinkSCARA: plotData.q1 and plotData.q2 are required.");
%     end
%     q1 = plotData.q1(:);
%     q2 = plotData.q2(:);
% 
%     N = min(numel(q1), numel(q2));
%     q1 = q1(1:N);
%     q2 = q2(1:N);
% 
%     % --- Precompute EE trajectory (actual) ---
%     th1_all  = q1;
%     th12_all = q1 + q2;
% 
%     x1_all = -l1 .* sin(th1_all);
%     y1_all =  l1 .* cos(th1_all);
% 
%     x2_all = x1_all - l2 .* sin(th12_all);
%     y2_all = y1_all + l2 .* cos(th12_all);
% 
%     % --- Optional: desired trajectory (plot only if tracking, not regulation) ---
%     hasDesired = isfield(plotData,'q1_d') && isfield(plotData,'q2_d') && ...
%                  ~isempty(plotData.q1_d) && ~isempty(plotData.q2_d);
% 
%     plotDesired = false;
% 
%     if hasDesired
%         q1d_raw = plotData.q1_d;
%         q2d_raw = plotData.q2_d;
% 
%         % Regulation detection: scalar OR (vector but constant)
%         if isscalar(q1d_raw) || isscalar(q2d_raw)
%             plotDesired = false;
%         else
%             q1d_vec = q1d_raw(:);
%             q2d_vec = q2d_raw(:);
% 
%             % Guard: if too short, treat as regulation
%             if numel(q1d_vec) < 2 || numel(q2d_vec) < 2
%                 plotDesired = false;
%             else
%                 isConst1 = (max(q1d_vec) - min(q1d_vec)) == 0;
%                 isConst2 = (max(q2d_vec) - min(q2d_vec)) == 0;
%                 plotDesired = ~(isConst1 && isConst2);
%             end
%         end
% 
%         if plotDesired
%             q1d = q1d_raw(:);
%             q2d = q2d_raw(:);
% 
%             Nd = min([numel(q1d), numel(q2d), N]);
%             q1d = q1d(1:Nd);
%             q2d = q2d(1:Nd);
% 
%             th1d_all  = q1d;
%             th12d_all = q1d + q2d;
% 
%             x1d_all = -l1 .* sin(th1d_all);
%             y1d_all =  l1 .* cos(th1d_all);
% 
%             x2d_all = x1d_all - l2 .* sin(th12d_all);
%             y2d_all = y1d_all + l2 .* cos(th12d_all);
%         end
%     end
% 
%     % --- Figure setup ---
%     figTag  = "SCARA_Animation_Fig";
%     figName = "2-Link SCARA Animation";
% 
%     fig = findall(groot, 'Type','figure', 'Tag', figTag);
%     if isempty(fig)
%         fig = figure('Name', figName, 'NumberTitle','off', 'Tag', figTag);
%     else
%         figure(fig); % bring it to front
%     end
% 
%     clf(fig);
%     ax = axes(fig);
%     hold(ax,'on'); grid(ax,'on');
%     axis(ax,'equal');
% 
%     xlabel(ax,'x [m]');
%     ylabel(ax,'y [m]');
%     title(ax,'2-Link SCARA, real-time animation with EE trajectory');
% 
%     % Base marker
%     plot(ax, 0, 0, 'k.', 'MarkerSize', 14);
% 
%     % -------------------------
%     % Static background geometry
%     % -------------------------
%     % 1) Rectangle: width 933, height 495
%     % "right corner should be at origin" -> top-right corner at (0,0)
%     rectW = 933e-3;
%     rectH = 495e-3;
%     rectPos = [-rectW, -rectH, rectW, rectH];  % [x y w h]
%     rectangle(ax, 'Position', rectPos, 'EdgeColor', 'k', 'LineWidth', 1.5);
% 
%     % 2) Circles (radius 273 mm) at given centers
%     r = 273e-3/2;
%     c1 = [-192.19e-3, -495e-3];
%     viscircles(ax, c1, r, 'Color', 'k', 'LineWidth', 1.5);
% 
%     c2 = [-740.81e-3, -495e-3];
%     viscircles(ax, c2, r, 'Color', 'k', 'LineWidth', 1.5);
% 
%     % 3) Straight line (using your current code value)
%     yLine = -631.50e-3;
%     plot(ax, [-933e-3, 933e-3], [yLine, yLine], 'k-', 'LineWidth', 1.5);
% 
%     % --- Plot trajectories (actual always, desired only if tracking) ---
%     hPathAll = plot(ax, x2_all, y2_all, '-', 'LineWidth', 1);      % context
%     hTrace   = plot(ax, x2_all(1), y2_all(1), '-', 'LineWidth', 2); % grows
% 
%     legendHandles = [hPathAll, hTrace];
%     legendEntries = {'EE path (actual)', 'EE trace (so far)'};
% 
%     if hasDesired && plotDesired
%         hPathDes = plot(ax, x2d_all, y2d_all, '--', 'LineWidth', 1.5);
%         legendHandles(end+1) = hPathDes; %#ok<AGROW>
%         legendEntries{end+1} = 'EE path (desired)'; %#ok<AGROW>
%     end
% 
%     legend(ax, legendHandles, legendEntries, 'Location','best');
% 
%     % ----------------------------
%     % Smart limits (NOW works, because geometry/paths exist)
%     % ----------------------------
%     border = 100e-3;
% 
%     xlim_default = [-933e-3, 1015e-3] + [-border, border];
%     ylim_default = [-631.50e-3, l1 + l2] + [-border, border];
% 
%     % Bounds from known geometry + trajectories (more robust than ax.Children)
%     xAll = [ ...
%         0; ...
%         -933e-3; 933e-3; ...
%         -933e-3; 0; ...
%         (c1(1) + r); (c1(1) - r); ...
%         (c2(1) + r); (c2(1) - r); ...
%         x2_all(:) ...
%     ];
% 
%     yAll = [ ...
%         0; ...
%         yLine; yLine; ...
%         -495e-3; 0; ...
%         (c1(2) + r); (c1(2) - r); ...
%         (c2(2) + r); (c2(2) - r); ...
%         y2_all(:) ...
%     ];
% 
%     if hasDesired && plotDesired
%         xAll = [xAll; x2d_all(:)];
%         yAll = [yAll; y2d_all(:)];
%     end
% 
%     xAll = xAll(isfinite(xAll));
%     yAll = yAll(isfinite(yAll));
% 
%     xmin = min(xAll); xmax = max(xAll);
%     ymin = min(yAll); ymax = max(yAll);
% 
%     xlim_final = xlim_default;
%     ylim_final = ylim_default;
% 
%     if xmin < xlim_default(1) || xmax > xlim_default(2)
%         xlim_final = [min(xlim_default(1), xmin - border), max(xlim_default(2), xmax + border)];
%     end
%     if ymin < ylim_default(1) || ymax > ylim_default(2)
%         ylim_final = [min(ylim_default(1), ymin - border), max(ylim_default(2), ymax + border)];
%     end
% 
%     xlim(ax, xlim_final);
%     ylim(ax, ylim_final);
% 
%     neonGreen = [0.0, 1.0, 0.35];
% 
%     % Link line objects
%     hLink1 = plot(ax, [0 0], [0 0], 'LineWidth', 3);
%     hLink2 = plot(ax, [0 0], [0 0], 'LineWidth', 3, 'Color', neonGreen); % <-- add back
%     hEE    = plot(ax, x2_all(1), y2_all(1), 'o', 'MarkerSize', 6, 'LineWidth', 1.5); % <-- add back
% 
% 
%     % --- Visual tweak parameters ---
%     link2_cut = 0.15;           % cut 20% of link2 for drawing (visual only)
%     alpha2    = 1 - link2_cut;  % 0.8 -> draw 80% of link2
% 
%     grip_width  = 0.10;         % [m] distance between fingers (tune)
%     grip_length = 0.10;         % [m] finger length (tune)
% 
%     % --- Replace hLink2 with a shortened visual link2 line ---
%     % (keep hLink2 handle name if you want, or use a new one)
%     % hLink2 already exists in your code, so we will reuse it as "short link2".
% 
%     % --- Original end-effector point marker (at original x2,y2) ---
%     hTip = plot(ax, x2_all(1), y2_all(1), 'o', ...
%     'MarkerSize', 8, ...
%     'MarkerFaceColor', neonGreen, ...
%     'MarkerEdgeColor', 'k');
% 
%     % --- Gripper line objects: two fingers + crossbar (|__|) ---
%     hGripL = plot(ax, [0 0], [0 0], ...
%         'LineWidth', 2, ...
%         'Color', neonGreen);
% 
%     hGripR = plot(ax, [0 0], [0 0], ...
%         'LineWidth', 2, ...
%         'Color', neonGreen);
% 
%     hGripB = plot(ax, [0 0], [0 0], ...
%         'LineWidth', 2, ...
%         'Color', neonGreen);
% 
% 
%     % Optional: If you want the EE marker to be the "shortened link end" instead,
%     % you can keep hEE where it is. Here we keep hEE at the original x2,y2 as before.
% 
%     % Text overlay
%     hTxt = text(ax, 0.02, 0.98, "", 'Units','normalized', ...
%         'HorizontalAlignment','left', 'VerticalAlignment','top');
% 
%     % Improve responsiveness
%     set(fig, 'Renderer', 'opengl');
% 
%     % --- Animation loop ---
%     for k = 1:N
%         if ~isvalid(fig) || ~isvalid(ax)
%             break;
%         end
% 
%         % Use precomputed kinematics (true joint and EE positions)
%         x1 = x1_all(k); y1 = y1_all(k);
%         x2 = x2_all(k); y2 = y2_all(k);
% 
%         % --- Shortened visual endpoint for link2 (80% of the way from joint2 to EE) ---
%         x2s = x1 + alpha2*(x2 - x1);
%         y2s = y1 + alpha2*(y2 - y1);
% 
%         % Update link1 (full)
%         set(hLink1, 'XData', [0 x1],  'YData', [0 y1]);
% 
%         % Update link2 (shortened for drawing)
%         set(hLink2, 'XData', [x1 x2s], 'YData', [y1 y2s]);
% 
%         % Keep EE marker at the ORIGINAL tip (x2,y2)
%         set(hEE, 'XData', x2, 'YData', y2);
% 
%         % Point marker at original tip (explicit)
%         set(hTip, 'XData', x2, 'YData', y2);
% 
%         % --- Gripper at the ORIGINAL tip, oriented with link2 direction ---
%         dx = x2 - x1;
%         dy = y2 - y1;
%         L  = hypot(dx, dy);
% 
%         if L < 1e-9
%             % Degenerate case, hide gripper
%             set(hGripL, 'XData', [NaN NaN], 'YData', [NaN NaN]);
%             set(hGripR, 'XData', [NaN NaN], 'YData', [NaN NaN]);
%             set(hGripB, 'XData', [NaN NaN], 'YData', [NaN NaN]);
%         else
%             % Unit vectors: u along link2, v perpendicular
%             ux = dx / L;  uy = dy / L;
%             vx = -uy;     vy = ux;
% 
%             % Build a "|__|" shape:
%             % Two fingers start at the tip, offset sideways by +/- width/2,
%             % and extend backward along -u by grip_length.
%             w2 = grip_width / 2;
% 
%             % Finger base points (near the tip)
%             pL0 = [x2 + vx*w2, y2 + vy*w2];
%             pR0 = [x2 - vx*w2, y2 - vy*w2];
% 
%             % Finger end points (extend backward along -u)
%             pL1 = [pL0(1) - ux*grip_length, pL0(2) - uy*grip_length];
%             pR1 = [pR0(1) - ux*grip_length, pR0(2) - uy*grip_length];
% 
%             % Update finger lines
%             set(hGripL, 'XData', [pL0(1) pL1(1)], 'YData', [pL0(2) pL1(2)]);
%             set(hGripR, 'XData', [pR0(1) pR1(1)], 'YData', [pR0(2) pR1(2)]);
% 
%             % Bottom bar connecting the finger ends (the "__" part)
%             set(hGripB, 'XData', [pL1(1) pR1(1)], 'YData', [pL1(2) pR1(2)]);
%         end
% 
%         % Update trace-so-far (still using original EE)
%         set(hTrace, 'XData', x2_all(1:k), 'YData', y2_all(1:k));
% 
%         % Update overlay text
%         hTxt.String = sprintf("t=%.3f/%.3f s, q1=%.3f rad, q2=%.3f rad", ...
%                               k*dt_frame, N*dt_frame, q1(k), q2(k));
% 
%         drawnow limitrate;
%         pause(dt_frame);
%     end
% 
%     hold(ax,'off');
% end

function Animate2LinkSCARA(plotData, config)
% Animate2LinkSCARA  Real-time 3D/planar visualization of a 2-link SCARA robot
% using hgtransform hierarchical kinematics and wall-clock synchronization.

    % --- Validate inputs ---
    l1 = config.robot.geom.l1;
    l2 = config.robot.geom.l2;
    Ts = config.sim.var.time_step;

    q1_raw = plotData.q1(:);
    q2_raw = plotData.q2(:);
    N_raw  = min(numel(q1_raw), numel(q2_raw));
    t_raw  = (0:N_raw-1).' * (Ts * plotData.step);

    % --- Resample to smooth 60 FPS for real-time playback ---
    targetFPS = 60;
    dt_vis    = 1 / targetFPS;
    t_vis     = (0 : dt_vis : t_raw(end)).';
    q1        = interp1(t_raw, q1_raw(1:N_raw), t_vis, 'linear');
    q2        = interp1(t_raw, q2_raw(1:N_raw), t_vis, 'linear');
    N         = numel(t_vis);

    % --- Precompute EE trajectory (matches your exact convention) ---
    x1_all = -l1 .* sin(q1);
    y1_all =  l1 .* cos(q1);
    x2_all = x1_all - l2 .* sin(q1 + q2);
    y2_all = y1_all + l2 .* cos(q1 + q2);

    % --- Check desired trajectory ---
    plotDesired = false;
    if isfield(plotData,'q1_d') && isfield(plotData,'q2_d') && ...
       ~isscalar(plotData.q1_d) && numel(plotData.q1_d) > 1
        q1d = plotData.q1_d(:);
        q2d = plotData.q2_d(:);
        if (max(q1d)-min(q1d)) > 0 || (max(q2d)-min(q2d)) > 0
            plotDesired = true;
            Nd  = min([numel(q1d), numel(q2d), N_raw]);
            x2d = -l1.*sin(q1d(1:Nd)) - l2.*sin(q1d(1:Nd) + q2d(1:Nd));
            y2d =  l1.*cos(q1d(1:Nd)) + l2.*cos(q1d(1:Nd) + q2d(1:Nd));
        end
    end

    % --- Figure & 3D Axes Setup ---
    figTag = "SCARA_Animation_Fig";
    fig = findall(groot, 'Type','figure', 'Tag', figTag);
    if isempty(fig)
        fig = figure('Name', "2-Link SCARA 3D Animation", 'NumberTitle','off', 'Tag', figTag, 'Color', 'w');
    else
        figure(fig);
    end
    clf(fig);
    ax = axes(fig);
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
    title(ax, '2-Link SCARA Robot — Real-Time 3D Visualization');

    % Set 3D isometric angle (use view(0, 90) anytime for pure top-down 2D)
    view(ax, 0, 60);
    camlight(ax, 'headlight');
    lighting(ax, 'gouraud');

    % --- Static Workspace Geometry (on z = 0 floor plane) ---
    rectW = 933e-3; rectH = 495e-3;
    patch(ax, [-rectW, 0, 0, -rectW], [-rectH, -rectH, 0, 0], [0 0 0 0], ...
          [0.92 0.92 0.94], 'EdgeColor', 'k', 'LineWidth', 1.2, 'FaceAlpha', 0.6);

    theta_c = linspace(0, 2*pi, 80);
    r = 273e-3 / 2;
    c1 = [-192.19e-3, -495e-3];
    c2 = [-740.81e-3, -495e-3];
    plot3(ax, c1(1) + r*cos(theta_c), c1(2) + r*sin(theta_c), zeros(size(theta_c)), 'k-', 'LineWidth', 1.5);
    plot3(ax, c2(1) + r*cos(theta_c), c2(2) + r*sin(theta_c), zeros(size(theta_c)), 'k-', 'LineWidth', 1.5);

    yLine = -631.50e-3;
    plot3(ax, [-933e-3, 933e-3], [yLine, yLine], [0, 0], 'k-', 'LineWidth', 1.5);

    % --- Trajectories on z = 0 plane ---
    hPathAll = plot3(ax, x2_all, y2_all, zeros(N,1), '-', 'Color', [0.7 0.7 0.7], 'LineWidth', 1);
    hTrace   = plot3(ax, x2_all(1), y2_all(1), 0, '-', 'Color', [0 0.65 0.3], 'LineWidth', 2);
    legH = [hPathAll, hTrace];
    legT = {'EE path (actual)', 'EE trace (so far)'};
    if plotDesired
        hPathDes = plot3(ax, x2d, y2d, zeros(size(x2d)), 'r--', 'LineWidth', 1.5);
        legH(end+1) = hPathDes;
        legT{end+1} = 'EE path (desired)';
    end
    legend(ax, legH, legT, 'Location', 'northeast');

    % --- Axis Limits ---
    border = 0.12;
    xlim(ax, [min(-0.933, min(x2_all)) - border, max(1.015, max(x2_all)) + border]);
    ylim(ax, [min(-0.6315, min(y2_all)) - border, max(l1+l2, max(y2_all)) + border]);
    zlim(ax, [-0.02, 0.30]);

    % --- Build Hierarchical 3D Links with hgtransform ---
    % Note: At q = 0, your links point along +Y (since x = -l*sin(q), y = l*cos(q))
    z_base = 0.12;
    z_link1 = 0.14;
    z_link2 = 0.19;

    % Base pedestal
    drawCylinder(ax, [0, 0, 0], 0.055, z_base, [0.25 0.25 0.28]);

    % Transform 1: Joint 1 (rotates around Z at origin)
    T1 = hgtransform('Parent', ax);
    drawBoxLink(T1, l1, 0.06, 0.035, z_link1, [0.15 0.45 0.85]); % Blue Link 1
    drawCylinder(T1, [0, 0, z_base], 0.045, 0.045, [0.2 0.2 0.2]); % Joint 1 hub

    % Transform 2: Joint 2 (parented to T1, translated to [0, l1, 0], rotates by q2)
    T2 = hgtransform('Parent', T1);
    alpha2 = 0.85; % 85% link body + 15% gripper
    drawBoxLink(T2, l2 * alpha2, 0.045, 0.03, z_link2, [0.0 0.85 0.45]); % Neon Green Link 2
    drawCylinder(T2, [0, 0, z_link1], 0.038, 0.07, [0.2 0.2 0.2]);       % Joint 2 motor

    % Gripper & Vertical Quill at tip [0, l2, z_link2] inside T2's local frame
    gw = 0.05; gl = l2 * (1 - alpha2);
    plot3(T2, [-gw, -gw, gw, gw], [l2, l2-gl, l2-gl, l2], [z_link2, z_link2, z_link2, z_link2], ...
          'Color', [0 0.9 0.4], 'LineWidth', 2.5);
    % Vertical pointer down to the floor plane (shows exact (x2, y2) projection)
    plot3(T2, [0, 0], [l2, l2], [z_link2, 0], 'k:', 'LineWidth', 1.2);
    plot3(T2, 0, l2, 0, 'o', 'MarkerSize', 7, 'MarkerFaceColor', [0 1 0.35], 'MarkerEdgeColor', 'k');

    % HUD Text
    hTxt = text(ax, 0.02, 0.96, "", 'Units', 'normalized', 'FontName', 'FixedWidth', ...
                'BackgroundColor', [1 1 1 0.8], 'EdgeColor', [0.8 0.8 0.8]);

    % --- Real-Time Animation Loop ---
    tStart = tic;
    for k = 1:N
        if ~isvalid(fig) || ~isvalid(ax), break; end

        % Update joint transforms (note: positive q rotates counter-clockwise from +Y toward -X)
        T1.Matrix = makehgtform('zrotate', q1(k));
        T2.Matrix = makehgtform('translate', [0, l1, 0], 'zrotate', q2(k));

        % Update floor trace & HUD
        set(hTrace, 'XData', x2_all(1:k), 'YData', y2_all(1:k), 'ZData', zeros(1, k));
        hTxt.String = sprintf("t = %5.2f / %5.2f s | q1 = %+6.3f rad | q2 = %+6.3f rad", ...
                              t_vis(k), t_vis(end), q1(k), q2(k));

        drawnow limitrate;

        % Sync to real wall-clock time
        elapsed = toc(tStart);
        if t_vis(k) > elapsed
            pause(t_vis(k) - elapsed);
        end
    end
    hold(ax, 'off');
end

% --- Helper: Draw 3D Box Link along +Y from y=0 to y=L ---
function drawBoxLink(parent, L, W, H, zCenter, color)
    w = W/2; h = H/2;
    V = [-w, 0, zCenter-h;  w, 0, zCenter-h;  w, L, zCenter-h; -w, L, zCenter-h; ...
         -w, 0, zCenter+h;  w, 0, zCenter+h;  w, L, zCenter+h; -w, L, zCenter+h];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Parent', parent, 'Vertices', V, 'Faces', F, ...
          'FaceColor', color, 'EdgeColor', [0.15 0.15 0.15], 'FaceAlpha', 0.95);
end

% --- Helper: Draw 3D Joint Cylinder ---
function drawCylinder(parent, baseXYZ, radius, height, color)
    [X, Y, Z] = cylinder(radius, 24);
    surf('Parent', parent, ...
         'XData', X + baseXYZ(1), ...
         'YData', Y + baseXYZ(2), ...
         'ZData', Z*height + baseXYZ(3), ...
         'FaceColor', color, 'EdgeColor', 'none');
    patch('Parent', parent, ...
          'XData', X(1,:) + baseXYZ(1), ...
          'YData', Y(1,:) + baseXYZ(2), ...
          'ZData', ones(size(X(1,:)))*(baseXYZ(3) + height), ...
          'FaceColor', color, 'EdgeColor', [0.1 0.1 0.1]);
end