function R = validate_plant()
%VALIDATE_PLANT Open-loop validation: Simscape multibody model vs the analytical Euler-Lagrange equations.
% (Project Description 4.1 / 4.2; rubric "open-loop validation" and "plant model validated")
% Both models use the SAME identified parameters (furuta_parameters.m) and zero applied voltage (selector 4;
% the back-EMF still brakes the arm, in both). Four checks:
%   1. Hanging, small oscillation: pendulum released 5 deg from hanging -> stable, oscillating.
%   2. Upright, 1 deg release: unstable, the pendulum falls away.
%   3. Linear model: eigenvalues of A, controllability and observability (Project Description 4.2).
%   4. Agreement: RMS difference between the Simscape and the analytical trajectories.
% Output: Results/validation/open_loop_validation.png and the printed table.
root = fileparts(fileparts(mfilename('fullpath')));
if evalin('base', 'exist(''K_lqr_sim'', ''var'')') == 0, start_bigben; end
outDir = fullfile(root, 'Results', 'validation');
if ~isfolder(outDir), mkdir(outDir); end

% Analytical nonlinear model (plantFcn)
modelFolder = fullfile(root, 'Modeling', 'Analytical (lagrangian)');
evalc("[plantFcn, pNum] = analyticalPlant(modelFolder);");

mdl = 'BigBen_Hybrid';
load_system(mdl);
cases = {'hanging, 5 deg release', 175, 6; 'upright, 1 deg release', 1, 1.2};
R = struct('name', {}, 'rmsArmDeg', {}, 'rmsPendDeg', {}, 'maxPendDeg', {});
f = figure('Visible', 'off', 'Position', [100 100 950 700]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
title(tl, 'Open-loop validation: Simscape vs analytical model (zero voltage)');
for k = 1:size(cases, 1)
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('bigBenReleaseDeg', cases{k,2});
    in = in.setBlockParameter([mdl '/Controller'], 'Value', '4');
    in = in.setModelParameter('StopTime', num2str(cases{k,3}), 'ReturnWorkspaceOutputs', 'on');
    out = sim(in);
    t = out.logsout.get('q1').Values.Time;
    q1 = out.logsout.get('q1').Values.Data;
    q0 = interp1(out.logsout.get('q0').Values.Time, out.logsout.get('q0').Values.Data, t);
    x0 = [0; 0; deg2rad(cases{k,2}); 0];
    [ta, Xa] = ode45(@(~, s) plantFcn(s, 0, pNum), [0 cases{k,3}], x0, odeset('RelTol', 1e-7, 'AbsTol', 1e-9));
    a0 = interp1(ta, Xa(:,1), t);  a1 = interp1(ta, Xa(:,3), t);
    R(k).name = cases{k,1};
    R(k).rmsArmDeg = rad2deg(rms(q0 - a0));
    R(k).rmsPendDeg = rad2deg(rms(q1 - a1));
    R(k).maxPendDeg = rad2deg(max(abs(q1 - a1)));
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, t, rad2deg(q1), 'LineWidth', 1.6);  plot(ax, t, rad2deg(a1), '--', 'LineWidth', 1.4);
    ylabel(ax, 'pendulum (deg)');  title(ax, cases{k,1});  legend(ax, 'Simscape', 'analytical', 'Location', 'best');
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, t, rad2deg(q0), 'LineWidth', 1.6);  plot(ax, t, rad2deg(a0), '--', 'LineWidth', 1.4);
    ylabel(ax, 'arm (deg)');  xlabel(ax, 'time (s)');
end
exportgraphics(f, fullfile(outDir, 'open_loop_validation.png'), 'Resolution', 150);
close(f);

% Linear model: stability, controllability, observability
D = design_controllers(print=false);
R(1).openLoopPoles = D.openLoopPoles;
fprintf('\n===== OPEN-LOOP VALIDATION (Simscape vs analytical) =====\n');
for k = 1:numel(R)
    fprintf('%-26s RMS difference: arm %.2f deg, pendulum %.2f deg (max %.2f deg)\n', R(k).name, R(k).rmsArmDeg, R(k).rmsPendDeg, R(k).maxPendDeg);
end
fprintf('Linear model about upright (Fc not linearised): poles %s\n', mat2str(D.openLoopPoles.', 4));
fprintf('Controllable: rank %d/4.  Observable from the two angles: rank %d/4.\n', rank(ctrb(D.A, D.B)), rank(obsv(D.A, [1 0 0 0; 0 0 1 0])));
fprintf('Figure: %s\n', fullfile(outDir, 'open_loop_validation.png'));
end

function [plantFcn, pNum] = analyticalPlant(modelFolder)
run(fullfile(modelFolder, 'symbolic_lagrangian.m'));
[~, pNum] = furuta_parameters(eval('params'));
end
