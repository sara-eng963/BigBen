function R = validate_new_motor()
%VALIDATE_NEW_MOTOR Held-out check of the identified new-motor parameters (Project Description 4.1, plant validation).
% The model of furuta_parameters.m is driven with the recorded voltage of the experiments in
% ParameterEstimation/NewMotor and its arm and pendulum angles are compared with the measurements.
%   validation/ (+7 V, -7 V)     NOT used for the estimation: this is the independent test
%   estimation/ (+-5 V, +-10 V)  used by the estimation; shown for reference
% Data conventions (NewMotor/README.txt): time s, voltage V, angles rad / rates rad/s, arm position as in the model,
% pendulum 0 = hanging, with the sign already flipped once to match the model. The model uses theta1 = 0 upright, so
% theta1_model = pi + pendulum_position. Output: Results/validation/new_motor_heldout.png and a printed table.
root = fileparts(fileparts(mfilename('fullpath')));
modelFolder = fullfile(root, 'Modeling', 'Analytical (lagrangian)');
evalc("[plantFcn, pNum] = analyticalPlant(modelFolder);");
outDir = fullfile(root, 'Results', 'validation');
if ~isfolder(outDir), mkdir(outDir); end
dataDir = fullfile(root, 'ParameterEstimation', 'NewMotor');
sets = {'validation', 'test_coupled_7V.csv',    '+7 V (held out)'; ...
        'validation', 'test_coupled_neg7V.csv', '-7 V (held out)'; ...
        'estimation', 'test_coupled_5V.csv',    '+5 V (estimation)'; ...
        'estimation', 'test_coupled_neg5V.csv', '-5 V (estimation)'};
R = struct('name', {}, 'rmsArmDeg', {}, 'rmsPendDeg', {}, 'nrmsArm', {}, 'nrmsPend', {}, 'armFinalRatio', {}, 'firstSwingErrPct', {});
f = figure('Visible', 'off', 'Position', [100 100 1100 800]);
tl = tiledlayout(f, 4, 2, 'TileSpacing', 'compact');
title(tl, 'New-motor model vs experiment (model driven by the recorded voltage)');
for k = 1:size(sets, 1)
    D = readtable(fullfile(dataDir, sets{k,1}, sets{k,2}));
    t = D.time;  V = D.input;
    rhs = @(tt, s) plantFcn(s, interp1(t, V, tt, 'previous', 'extrap'), pNum);
    x0 = [D.arm_position(1); D.arm_velocity(1); pi + D.pendulum_position(1); D.pendulum_velocity(1)];
    [ta, Xa] = ode45(rhs, t, x0, odeset('RelTol', 1e-6, 'AbsTol', 1e-8));
    arm = interp1(ta, Xa(:,1), t);  pend = interp1(ta, Xa(:,3), t) - pi;      % pendulum angle from hanging
    R(k).name = sets{k,3};
    R(k).armFinalRatio = arm(end) / D.arm_position(end);                       % model arm angle after the coast, as a fraction of the measured one
    [pm, im] = max(abs(D.pendulum_position(t < 0.8)));  R(k).firstSwingErrPct = 100 * (max(abs(pend(t < 0.8))) - pm) / pm;   % first swing peak, model vs measured
    R(k).rmsArmDeg = rad2deg(rms(arm - D.arm_position));
    R(k).rmsPendDeg = rad2deg(rms(pend - D.pendulum_position));
    R(k).nrmsArm = rms(arm - D.arm_position) / max(eps, rms(D.arm_position - mean(D.arm_position)));
    R(k).nrmsPend = rms(pend - D.pendulum_position) / max(eps, rms(D.pendulum_position - mean(D.pendulum_position)));
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, t, rad2deg(D.arm_position), 'LineWidth', 1.5);  plot(ax, t, rad2deg(arm), '--', 'LineWidth', 1.3);
    ylabel(ax, 'arm (deg)');  title(ax, sets{k,3});
    if k == 1, legend(ax, 'measured', 'model', 'Location', 'best'); end
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, t, rad2deg(D.pendulum_position), 'LineWidth', 1.5);  plot(ax, t, rad2deg(pend), '--', 'LineWidth', 1.3);
    ylabel(ax, 'pendulum from hanging (deg)');
end
xlabel(tl, 'time (s)');
exportgraphics(f, fullfile(outDir, 'new_motor_heldout.png'), 'Resolution', 150);
close(f);
fprintf('\n===== NEW-MOTOR MODEL vs EXPERIMENT =====\n');
for k = 1:numel(R)
    fprintf('%-18s arm: final angle model/measured %.2f, RMS %.1f deg   pendulum: first swing peak %+.0f %%, RMS %.1f deg\n', R(k).name, R(k).armFinalRatio, R(k).rmsArmDeg, R(k).firstSwingErrPct, R(k).rmsPendDeg);
end
writetable(struct2table(R), fullfile(outDir, 'new_motor_heldout.csv'));
end

function [plantFcn, pNum] = analyticalPlant(modelFolder)
run(fullfile(modelFolder, 'symbolic_lagrangian.m'));
[~, pNum] = furuta_parameters(eval('params'));
end
