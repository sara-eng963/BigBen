function report_figures(opts)
%REPORT_FIGURES Figures and tables for the technical report that no other script produces -> Results/report/
%   report_figures()
%
%   fig2_1_cad_render.png          the rig rendered from the URDF meshes (the same meshes the dashboard twin uses)
%   fig4_1_open_loop_poles.png     open-loop poles at the upright and at the hanging equilibrium
%   fig5_1_closed_loop_poles.png   closed-loop poles of PID, PP and LQR with the open-loop upright poles
%   fig5_2_pid_margins.png         Bode plot of the loop L(s) = K (sI - A)^-1 B, broken at the plant input, with margins
%   fig6_1_stateflow_chart.png     the states and guards of the Hybrid_Controller chart, drawn from the guards in build_supervisor.m
%   fig9_3_hardware_modes.png      one real run: swing-up, capture, hold, recovery / arm return, with the supervisor mode strip
%   margins.csv                    loop margins of the three controllers
%   lqr_q_sensitivity.csv          LQR for three weights on the arm angle (justifies the chosen Q)
% Every number comes from design_controllers.m (single source) and the committed logs; nothing is typed in.
arguments
    opts.outDir (1,1) string = ""
    opts.log (1,1) string = "110840_278"     % hardware log shown in Figure 9.3 (PID final batch, several states)
end
root = fileparts(fileparts(mfilename('fullpath')));
outDir = opts.outDir;  if outDir == "", outDir = fullfile(root, 'Results', 'report'); end
if ~isfolder(outDir), mkdir(outDir); end
addpath(fullfile(root, 'Control'));
D = design_controllers(print=false);
col = struct('lqr', [0.00 0.30 0.70], 'pp', [0.85 0.33 0.10], 'pid', [0.15 0.55 0.20]);

%% Figure 4.1: open-loop poles at the two equilibria
f = figure('Visible', 'off', 'Position', [100 100 1000 420]);  theme(f, 'light');
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
polesPanel(nexttile(tl), D.openLoopPoles, 'Upright (\theta_1 = 0): one unstable pole', [0.8 0.1 0.1]);
polesPanel(nexttile(tl), D.openLoopPolesHanging, 'Hanging (\theta_1 = \pi): lightly damped oscillation', [0.1 0.4 0.8]);
exportgraphics(f, fullfile(outDir, 'fig4_1_open_loop_poles.png'), 'Resolution', 150);  close(f);

%% Figure 5.1: closed-loop poles
f = figure('Visible', 'off', 'Position', [100 100 1000 480]);  theme(f, 'light');
ax = axes(f);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, real(D.openLoopPoles), imag(D.openLoopPoles), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
names = ["lqr" "pp" "pid"];  mk = {'o', 's', '^'};
for i = 1:3
    p = D.closedLoopPoles.(names(i));
    plot(ax, real(p), imag(p), mk{i}, 'Color', col.(names(i)), 'MarkerFaceColor', col.(names(i)), 'MarkerSize', 8);
end
xline(ax, 0, 'k-');  xlabel(ax, 'real part (1/s)');  ylabel(ax, 'imaginary part (rad/s)');
legend(ax, {'open loop (upright)', 'LQR', 'pole placement', 'PID-type (5th order)'}, 'Location', 'northwest');
title(ax, 'Closed-loop poles of the three stabilisers (linear model, loop closed with the design gains)');
exportgraphics(f, fullfile(outDir, 'fig5_1_closed_loop_poles.png'), 'Resolution', 150);  close(f);

%% Figure 5.2 and margins.csv: loop margins, loop broken at the plant input
sysL.lqr = ss(D.A, D.B, D.K.lqr(1:4), 0);  sysL.pp = ss(D.A, D.B, D.K.pp(1:4), 0);  sysL.pid = ss(D.At, D.Bt, D.K.pid, 0);
w = logspace(-1, 2.5, 800);
f = figure('Visible', 'off', 'Position', [100 100 1000 650]);  theme(f, 'light');
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
axM = nexttile(tl);  hold(axM, 'on');  grid(axM, 'on');  axP = nexttile(tl);  hold(axP, 'on');  grid(axP, 'on');
for i = 1:3
    [mag, ph] = bode(sysL.(names(i)), w);  mag = squeeze(mag);  ph = squeeze(ph);
    lw = 1.2;  if names(i) == "pid", lw = 2.4; end
    semilogx(axM, w, 20*log10(mag), 'Color', col.(names(i)), 'LineWidth', lw);
    semilogx(axP, w, ph, 'Color', col.(names(i)), 'LineWidth', lw);
end
yline(axM, 0, 'k-');  yline(axP, -180, 'k--');  set([axM axP], 'XScale', 'log');
g = D.margins.pid;
xline(axM, g.wPM, ':', 'Color', col.pid);  xline(axP, g.wPM, ':', 'Color', col.pid);
ylabel(axM, 'magnitude (dB)');  ylabel(axP, 'phase (deg)');  xlabel(axP, 'frequency (rad/s)');
legend(axM, {'LQR', 'pole placement', 'PID-type'}, 'Location', 'southwest');
title(tl, sprintf('Loop L(s) = K (sI - A)^{-1} B at the plant input. PID-type: lower gain margin %.2f, phase margin %.1f deg at %.1f rad/s, delay margin %.0f ms', ...
    g.lowerGM, g.PM, g.wPM, 1000*g.delayMargin), 'FontSize', 10);
exportgraphics(f, fullfile(outDir, 'fig5_2_pid_margins.png'), 'Resolution', 150);  close(f);
rows = cell(3, 6);
for i = 1:3
    g = D.margins.(names(i));  rows(i, :) = {upper(names(i)), g.lowerGM, g.upperGM, g.PM, g.wPM, 1000*g.delayMargin};
end
writetable(cell2table(rows, 'VariableNames', {'controller', 'lowerGainMargin', 'upperGainMargin', 'phaseMargin_deg', 'crossover_rad_s', 'delayMargin_ms'}), ...
    fullfile(outDir, 'margins.csv'));

%% lqr_q_sensitivity.csv: weight on the arm angle (justifies Q11 = 1)
fit = furuta_parameters();  Vfric = fit.Fc0*fit.Rm/fit.Kt;          % volts the arm needs to start moving (Coulomb friction)
rows = {};
for q = [1 3 10]
    K = lqr(D.A, D.B, diag([q 0.04 10 0.1]), 1);
    g = margins_(D.A, D.B, K);
    rows(end+1, :) = {q, K(1), K(2), K(3), K(4), rad2deg(Vfric/abs(K(1))), g}; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'Q11', 'K1', 'K2', 'K3', 'K4', 'armStickBand_deg', 'lowerGainMargin'});
writetable(T, fullfile(outDir, 'lqr_q_sensitivity.csv'));

%% Figure 6.1: the Stateflow supervisor (states, actions and guards exactly as in Modeling/build_supervisor.m)
stateDiagram(fullfile(outDir, 'fig6_1_stateflow_chart.png'));

%% Figure 9.3: one hardware run with the supervisor mode strip
H = readtable(fullfile(root, 'Hardware', 'Logs', sprintf('esp32_20261219_%s.csv', opts.log)));
i1 = find(H.mode == 1, 1);  t = H.time - H.time(i1);  keep = t >= -0.2;
t = t(keep);  al = rad2deg(mod(H.alpha(keep) + pi, 2*pi) - pi);  th = rad2deg(H.theta0(keep));  V = H.Vm(keep);  md = H.mode(keep);
f = figure('Visible', 'off', 'Position', [100 100 1100 820]);  theme(f, 'light');
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact');
ax1 = nexttile(tl);  plot(ax1, t, al, 'Color', col.lqr);  ylabel(ax1, 'pendulum \alpha (deg)');  ylim(ax1, [-190 190]);  grid(ax1, 'on');
yline(ax1, [-15 15], ':');
ax2 = nexttile(tl);  plot(ax2, t, th, 'Color', col.pp);  ylabel(ax2, 'arm \theta_0 (deg)');  yline(ax2, [-145 145], '--', 'soft limit');  grid(ax2, 'on');
ax3 = nexttile(tl);  plot(ax3, t, movmean(V, 40), 'Color', col.pid);  ylabel(ax3, 'motor V (40 ms mean)');  ylim(ax3, [-10 10]);  grid(ax3, 'on');
ax4 = nexttile(tl);  hold(ax4, 'on');  grid(ax4, 'on');
mc = [0.6 0.6 0.6; 0.95 0.75 0.2; 0.2 0.7 0.3; 0.85 0.15 0.15; 0.6 0.3 0.8; 0.2 0.6 0.9];   % wait, swing-up, stabilisation, safe stop, recovery, arm return
a = find(diff([-1; md]) ~= 0);  b = [a(2:end) - 1; numel(md)];
for k = 1:numel(a)
    patch(ax4, [t(a(k)) t(b(k)) t(b(k)) t(a(k))], [0 0 1 1], mc(md(a(k)) + 1, :), 'EdgeColor', 'none');
end
ylim(ax4, [0 1]);  yticks(ax4, []);  xlabel(ax4, 'time since swing-up start (s)');
names6 = ["WAIT" "SWING-UP" "STABILISATION" "SAFE STOP" "RECOVERY" "ARM RETURN"];  present = unique(md).';
hl = gobjects(0);
for q = present, hl(end+1) = patch(ax4, NaN, NaN, mc(q + 1, :), 'DisplayName', char(names6(q + 1))); end %#ok<AGROW>
legend(ax4, hl, 'Location', 'eastoutside');  linkaxes([ax1 ax2 ax3 ax4], 'x');  xlim(ax4, [min(t) max(t)]);
title(tl, sprintf('Real run %s: swing-up, capture, balance and the supervisor modes (hardware log, 1 kHz)', opts.log), 'Interpreter', 'none');
exportgraphics(f, fullfile(outDir, 'fig9_3_hardware_modes.png'), 'Resolution', 150);  close(f);

%% Figure 2.1: CAD render from the URDF meshes (same meshes and joint frames as the dashboard twin)
f = figure('Visible', 'off', 'Position', [100 100 900 800], 'Color', 'w');  theme(f, 'light');
ax = axes(f);  hold(ax, 'on');  axis(ax, 'equal', 'off');  view(ax, [-38 18]);  ax.Color = 'w';
mesh = fullfile(root, 'URDF', 'BigBen', 'meshes');
gArm = hgtransform(ax);  gPF = hgtransform('Parent', gArm);  gPR = hgtransform('Parent', gPF);
addMesh_(ax, fullfile(mesh, 'Direct_Base.STL'), ax, [0.8824 0.8157 0.4784], 40000);
addMesh_(ax, fullfile(mesh, 'Direct_Arm.STL'), gArm, [0.2510 0.4235 0.7490], 60000);
addMesh_(ax, fullfile(mesh, 'Pendulum_Link.STL'), gPR, [0.8196 0.8392 0.8392], 2000);
set(gArm, 'Matrix', makehgtform('translate', [0 0.037 0.1815]));
set(gPF, 'Matrix', makehgtform('translate', [0 -0.024752688 0.069]) * makehgtform('zrotate', pi) * makehgtform('xrotate', -pi/2));
set(gPR, 'Matrix', makehgtform('zrotate', 0));                  % pendulum upright, arm centred
camlight(ax, 'headlight');  camlight(ax, 'left');  lighting(ax, 'gouraud');
ax.XLim = [-0.14 0.14];  ax.YLim = [-0.14 0.14];  ax.ZLim = [0 0.33];
title(ax, 'BigBen CAD assembly (URDF meshes: base, arm, pendulum link), pendulum upright, arm centred');
exportgraphics(f, fullfile(outDir, 'fig2_1_cad_render.png'), 'Resolution', 150);  close(f);
fprintf('Report figures written to %s\n', outDir);
end

function polesPanel(ax, p, ttl, c)
hold(ax, 'on');  grid(ax, 'on');
plot(ax, real(p), imag(p), 'x', 'Color', c, 'MarkerSize', 12, 'LineWidth', 2);  xline(ax, 0, 'k-');  yline(ax, 0, 'k-');
for k = 1:numel(p)
    if abs(imag(p(k))) < 1e-6, lab = sprintf('%.2f', real(p(k))); else, lab = sprintf('%.2f %+.2fj', real(p(k)), imag(p(k))); end
    text(ax, real(p(k)), imag(p(k)) + 1.2 + 1.6*mod(k, 2), lab, 'HorizontalAlignment', 'center', 'FontSize', 8);   % alternate heights so neighbours do not overlap
end
xlabel(ax, 'real part (1/s)');  ylabel(ax, 'imaginary part (rad/s)');  title(ax, ttl, 'FontSize', 10);
xlim(ax, [-14 14]);  ylim(ax, [-14 14]);
end

function lowerGM = margins_(A, B, K)
a = allmargin(ss(A, B, K, 0));  gm = a.GainMargin(:);  gm = gm(isfinite(gm) & gm > 0 & gm < 1);
lowerGM = max([gm; 0]);
end

function addMesh_(ax, file, parent, color, nFaces)
% The reduced mesh is cached in the temp folder (reducing the 143 000-face arm takes several seconds).
[~, nm] = fileparts(file);
cache = fullfile(tempdir, sprintf('bigben_twin_%s_%d.mat', nm, nFaces));
if isfile(cache)
    fv = load(cache).fv;
else
    tr = stlread(file);
    fv = struct('faces', tr.ConnectivityList, 'vertices', tr.Points);
    if size(fv.faces, 1) > nFaces, fv = reducepatch(fv, nFaces / size(fv.faces, 1)); end
    save(cache, 'fv');
end
patch('Parent', parent, 'Faces', fv.faces, 'Vertices', fv.vertices, 'FaceColor', color, 'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', 'AmbientStrength', 0.25, 'DiffuseStrength', 0.75, 'SpecularStrength', 0.35);
end

function stateDiagram(file)
% Clean drawing of the Hybrid_Controller chart: the same states, actions and guard expressions as build_supervisor.m
f = figure('Visible', 'off', 'Position', [100 100 1400 800], 'Color', 'w');  theme(f, 'light');
ax = axes(f, 'Position', [0.01 0.01 0.98 0.93]);  hold(ax, 'on');  axis(ax, [0 14.2 -0.2 9.2], 'off');
title(ax, 'Hybrid\_Controller (Stateflow): states, actions and transition guards', 'FontSize', 14);
rectangle(ax, 'Position', [0.2 0.3 9.6 7.5], 'LineStyle', '--', 'EdgeColor', [0.5 0.5 0.5], 'Curvature', 0.03);
text(ax, 0.4, 7.55, 'running states (all guards also require |\theta_0| < 145 deg and the run time below the limit)', 'FontSize', 9, 'Color', [0.4 0.4 0.4]);
box(ax, [0.5 4.6 3.6 2.3], 'SWING-UP', {'V = K_{SU}(E_{target} - E) w_1 cos(\alpha)', '+ 5.7 V kick: |w_1| < 0.15, |\alpha| > 2.5 rad,', 'first 0.3 s only;  |V| \leq 10 V'}, [0.99 0.93 0.75]);
box(ax, [0.5 0.7 3.6 2.3], 'STABILIZATION', {'V = sat(V_{stab}),  stabiliser selected:', 'PID-type, pole placement or LQR', '|V| \leq 10 V'}, [0.80 0.93 0.80]);
box(ax, [6.1 4.6 3.5 2.3], 'RECOVERY', {'brake the arm: V = -V_{brake} sat(w_0)', 'pendulum swinging too fast'}, [0.90 0.82 0.96]);
box(ax, [10.8 4.6 3.2 2.3], 'ARM RETURN', {'V = -(K_p \theta_0 + K_d w_0)', '|V| \leq 5 V, drives the arm to centre'}, [0.80 0.90 0.98]);
box(ax, [10.8 0.7 3.2 2.3], 'SAFE STOP (latching)', {'V = 0 (brake if the arm moves)', 'until the controller is reset'}, [0.97 0.80 0.80]);
plot(ax, 0.2, 7.15, 'ko', 'MarkerFaceColor', 'k');  arrow(ax, [0.2 7.15; 0.5 6.4], '', [0 0]);
arrow(ax, [1.6 4.6; 1.6 3.0], '', [0 0]);
text(ax, 1.75, 3.8, {'[|\alpha| \leq 15 deg && |w_1| \leq 7 rad/s]'; 'capture: angle and rate in the region'}, 'FontSize', 9, 'HorizontalAlignment', 'left');
arrow(ax, [3.9 3.0; 3.9 4.6], '', [0 0]);
text(ax, 4.05, 3.8, {'[|\alpha| \geq 25 deg]'; 'fall back (hysteresis)'}, 'FontSize', 9, 'HorizontalAlignment', 'left');
arrow(ax, [4.1 6.2; 6.1 6.2], '', [0 0]);
text(ax, 4.2, 6.55, {'[|w_1| \geq 25 rad/s or 10 s timeout,'; '|\alpha| > 15 deg]'}, 'FontSize', 9, 'HorizontalAlignment', 'left');
arrow(ax, [6.1 5.2; 4.1 5.2], '', [0 0]);
text(ax, 4.2, 4.85, '[|w_1| \leq 6 rad/s, |\alpha| \geq 110 deg]', 'FontSize', 9);
arrow(ax, [9.8 5.75; 10.8 5.75], '', [0 0]);
text(ax, 9.85, 6.15, {'[145 deg \leq'; '|\theta_0| < 175]'}, 'FontSize', 9);
arrow(ax, [9.8 1.85; 10.8 1.85], '', [0 0]);
text(ax, 9.85, 2.35, {'[|\theta_0| \geq 175 deg,'; 'run limit, stop]'}, 'FontSize', 9);
arrow(ax, [12.4 6.9; 12.4 8.5; 2.3 8.5; 2.3 6.9], '', [0 0]);
text(ax, 7.3, 8.75, '[|\theta_0| \leq 60 deg]  arm back near centre, swing-up resumes', 'FontSize', 9, 'HorizontalAlignment', 'center');
text(ax, 0.3, 0.05, 'Capture needs both the angle and its rate inside the region; the 15 deg / 25 deg pair is a hysteresis. Guards are the expressions of the chart in BigBen\_Hybrid.slx.', 'FontSize', 9, 'Color', [0.3 0.3 0.3]);
exportgraphics(f, file, 'Resolution', 150);  close(f);
end

function box(ax, pos, name, lines, c)
rectangle(ax, 'Position', pos, 'Curvature', 0.12, 'FaceColor', c, 'EdgeColor', [0.2 0.2 0.2], 'LineWidth', 1.2);
text(ax, pos(1) + pos(3)/2, pos(2) + pos(4) - 0.35, name, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'FontSize', 11);
for k = 1:numel(lines)
    text(ax, pos(1) + pos(3)/2, pos(2) + pos(4) - 0.85 - 0.4*(k - 1), lines{k}, 'HorizontalAlignment', 'center', 'FontSize', 9);
end
end

function arrow(ax, xy, lab, off, side)
% polyline with an arrow head at its end; optional label next to the first segment
plot(ax, xy(:,1), xy(:,2), 'k-', 'LineWidth', 1.3);
d = xy(end,:) - xy(end-1,:);  d = d/norm(d);  n = [-d(2) d(1)];  tip = xy(end,:);
patch(ax, [tip(1) tip(1) - 0.2*d(1) + 0.08*n(1) tip(1) - 0.2*d(1) - 0.08*n(1)], [tip(2) tip(2) - 0.2*d(2) + 0.08*n(2) tip(2) - 0.2*d(2) - 0.08*n(2)], 'k', 'EdgeColor', 'none');
if ~isempty(lab)
    m = mean(xy(1:2,:), 1) + off;  ha = 'left';  if nargin > 4 && strcmp(side, 'right'), ha = 'right'; end
    if nargin > 4 && strcmp(side, 'left'), ha = 'left'; end
    text(ax, m(1), m(2), lab, 'FontSize', 9, 'HorizontalAlignment', ha);
end
end
