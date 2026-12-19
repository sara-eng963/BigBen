function fig = bigben_dashboard(live)
%BIGBEN_DASHBOARD Live dashboard with the 2D digital twin in ONE figure.
%   bigben_dashboard()      create the dashboard (before starting the HIL model)
%   bigben_dashboard(live)  update it; BigBenHardware calls this every few steps.
% live fields: t, theta0, alpha, w0, w1, u, mode, enabled, fault. The twin is
% drawn from the same measured angles the controller uses (nothing is simulated).
if nargin == 0
    fig = createDashboard();
    return
end
fig = findall(0, 'Type', 'figure', 'Tag', 'BigBenDashboard');
if isempty(fig), return, end
fig = fig(1);
updateDashboard(fig, live);
end

function fig = createDashboard()
old = findall(0, 'Type', 'figure', 'Tag', 'BigBenDashboard');
delete(old);
try
    p = furuta_parameters();  L0 = p.L0;  l1 = p.l1;
catch
    L0 = 0.0768;  l1 = 0.031;
end
Lp = 2 * l1;      % drawn rod length: the identified COM distance is taken as half the rod

fig = figure('Name', 'BigBen dashboard', 'Tag', 'BigBenDashboard', 'NumberTitle', 'off', ...
    'Color', 'w', 'Position', [60 60 1300 720], 'MenuBar', 'none', 'ToolBar', 'none');
H = struct();
H.mode = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.03 0.92 0.30 0.06], ...
    'String', 'MODE: waiting', 'FontSize', 18, 'FontWeight', 'bold', 'BackgroundColor', [0.85 0.85 0.85]);
H.info = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.36 0.92 0.61 0.06], ...
    'String', '', 'FontSize', 12, 'HorizontalAlignment', 'left', 'BackgroundColor', 'w');

% --- digital twin (same figure) ---
H.axTop = axes(fig, 'Position', [0.04 0.50 0.28 0.38]); hold(H.axTop, 'on'); axis(H.axTop, 'equal');
lim = 1.4 * L0; axis(H.axTop, [-lim lim -lim lim]); grid(H.axTop, 'on'); title(H.axTop, 'Twin: top view (arm \theta_0)');
th = linspace(0, 2*pi, 100); plot(H.axTop, L0*cos(th), L0*sin(th), ':', 'Color', [0.7 0.7 0.7]);
H.arm = plot(H.axTop, [0 L0], [0 0], '-', 'LineWidth', 6, 'Color', [0.1 0.35 0.7]);
plot(H.axTop, 0, 0, 'ko', 'MarkerFaceColor', 'k');
H.tipTop = plot(H.axTop, L0, 0, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.9 0.5 0.1], 'MarkerEdgeColor', 'k');

H.axSide = axes(fig, 'Position', [0.04 0.08 0.28 0.36]); hold(H.axSide, 'on'); axis(H.axSide, 'equal');
axis(H.axSide, [-1.5*Lp 1.5*Lp -1.5*Lp 1.5*Lp]); grid(H.axSide, 'on'); title(H.axSide, 'Twin: pendulum plane (\alpha, up = 0)');
plot(H.axSide, [0 0], [0 1.3*Lp], '--', 'Color', [0.7 0.7 0.7]);
H.rod = plot(H.axSide, [0 0], [0 -Lp], '-', 'LineWidth', 5, 'Color', [0.85 0.2 0.2]);
H.bob = plot(H.axSide, 0, -Lp, 'o', 'MarkerSize', 11, 'MarkerFaceColor', [0.85 0.2 0.2], 'MarkerEdgeColor', 'k');
plot(H.axSide, 0, 0, 'ko', 'MarkerFaceColor', 'k');

% --- live signals (same figure) ---
H.axTh0 = axes(fig, 'Position', [0.40 0.70 0.57 0.19]); grid(H.axTh0, 'on'); hold(H.axTh0, 'on');
ylabel(H.axTh0, '\theta_0 (deg)'); H.lTh0 = plot(H.axTh0, nan, nan, 'LineWidth', 1.5);
H.axTh1 = axes(fig, 'Position', [0.40 0.40 0.57 0.19]); grid(H.axTh1, 'on'); hold(H.axTh1, 'on');
ylabel(H.axTh1, '\theta_1 (deg, 0 = up)'); H.lTh1 = plot(H.axTh1, nan, nan, 'LineWidth', 1.5);
H.axU = axes(fig, 'Position', [0.40 0.10 0.57 0.19]); grid(H.axU, 'on'); hold(H.axU, 'on');
ylabel(H.axU, 'u (V)'); xlabel(H.axU, 'time (s)'); H.lU = plot(H.axU, nan, nan, 'LineWidth', 1.5);

H.L0 = L0; H.Lp = Lp;
H.t = []; H.th0 = []; H.th1 = []; H.u = [];
fig.UserData = H;
drawnow;
end

function updateDashboard(fig, live)
H = fig.UserData;
if ~isstruct(H) || ~isfield(H, 'arm'), return, end
H.t(end+1) = live.t;  H.th0(end+1) = rad2deg(live.theta0);
H.th1(end+1) = rad2deg(live.alpha);  H.u(end+1) = live.u;
if numel(H.t) > 200
    H.t = H.t(end-199:end); H.th0 = H.th0(end-199:end);
    H.th1 = H.th1(end-199:end); H.u = H.u(end-199:end);
end
set(H.lTh0, 'XData', H.t, 'YData', H.th0);
set(H.lTh1, 'XData', H.t, 'YData', H.th1);
set(H.lU,   'XData', H.t, 'YData', H.u);
xl = [max(0, live.t - 15), max(15, live.t)];
set([H.axTh0 H.axTh1 H.axU], 'XLim', xl);
ylim(H.axTh1, [-185 185]);

set(H.arm, 'XData', [0 H.L0*cos(live.theta0)], 'YData', [0 H.L0*sin(live.theta0)]);
set(H.tipTop, 'XData', H.L0*cos(live.theta0), 'YData', H.L0*sin(live.theta0));
tip = H.Lp * [sin(live.alpha), cos(live.alpha)];
set(H.rod, 'XData', [0 tip(1)], 'YData', [0 tip(2)]);
set(H.bob, 'XData', tip(1), 'YData', tip(2));

names = {'SWING-UP', 'STABILIZATION', 'SAFE STOP', 'RECOVERY', 'WAIT'};
colors = [0.98 0.70 0.25; 0.45 0.80 0.45; 0.90 0.30 0.30; 0.60 0.70 0.95; 0.80 0.80 0.80];
m = round(live.mode);
if m == 0, m = 5; end                  % on-chip supervisor: 0 = WAIT (settling after reset)
if m >= 1 && m <= 5
    set(H.mode, 'String', ['MODE: ' names{m}], 'BackgroundColor', colors(m, :));
end
if live.enabled, mot = 'MOTOR ENABLED'; else, mot = 'MOTOR DISABLED (dry run or stopped)'; end
set(H.info, 'String', sprintf('%s | fault %d | t = %.1f s | theta0 = %.1f deg | theta1 = %.1f deg | u = %.2f V', ...
    mot, live.fault, live.t, rad2deg(live.theta0), rad2deg(live.alpha), live.u));
fig.UserData = H;
drawnow limitrate nocallbacks
end
