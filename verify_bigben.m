function verify_bigben()
%VERIFY_BIGBEN Quick self-check of the whole project (R2025b, a few minutes). Run from the repository root.
%   verify_bigben
% 1. parameters and the linear model: upright unstable, controllable, observable
% 2. the three controllers stabilise the linear model with the specified closed-loop poles
% 3. swing-up energy is consistent with the identified pendulum
% 4. the serial protocol parser (no hardware needed)
% 5. Simscape equilibrium and a short balance run of every controller on BigBen_Hybrid
% It does not touch hardware.
start_bigben;
root = evalin('base', 'bigBenRoot');
fit = evalin('base', 'fit');  S = design_swingup();  D = design_controllers(print=false);
fprintf('\n--- 1. linear model ---\n');
assert(max(real(D.openLoopPoles)) > 5, 'upright should be unstable (about +10.9 rad/s)');
assert(rank(ctrb(D.A, D.B)) == 4 && rank(obsv(D.A, [1 0 0 0; 0 0 1 0])) == 4);
fprintf('OK: unstable pole +%.2f rad/s, controllable, observable\n', max(real(D.openLoopPoles)));
fprintf('--- 2. closed loop ---\n');
for nm = ["lqr" "pp" "pid"]
    assert(all(real(D.closedLoopPoles.(nm)) < 0));
    fprintf('OK: %s closed-loop poles %s\n', upper(nm), mat2str(D.closedLoopPoles.(nm).', 3));
end
fprintf('--- 3. swing-up energy ---\n');
assert(abs(S.SU_mgl - fit.m1*fit.g*fit.l1) < 1e-12 && abs(S.SU_Etarget - S.energyScale*2*fit.m1*fit.g*fit.l1) < 1e-12);
fprintf('OK: E_target %.6f J (= %.2f x 2*m*g*l)\n', S.SU_Etarget, S.energyScale);
fprintf('--- 4. serial protocol ---\n');
assert(bigben_link.selftest());
fprintf('--- 5. Simscape model ---\n');
mdl = 'BigBen_Hybrid';  load_system(mdl);
in = Simulink.SimulationInput(mdl);
in = in.setVariable('bigBenReleaseDeg', 0).setBlockParameter([mdl '/Controller'], 'Value', '4');
in = in.setModelParameter('StopTime', '0.05', 'ReturnWorkspaceOutputs', 'on');
out = sim(in);
x = [out.logsout.get('q0').Values.Data(end); out.logsout.get('qd0').Values.Data(end); out.logsout.get('q1').Values.Data(end); out.logsout.get('qd1').Values.Data(end)];
assert(norm(x) < 1e-6, 'upright is not an equilibrium');
fprintf('OK: upright equilibrium (|x| = %.1e)\n', norm(x));
for c = 1:3
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('bigBenReleaseDeg', 5).setBlockParameter([mdl '/Controller'], 'Value', num2str(c));
    in = in.setModelParameter('StopTime', '3', 'ReturnWorkspaceOutputs', 'on');
    out = sim(in);
    a = mod(out.logsout.get('q1').Values.Data + pi, 2*pi) - pi;
    assert(max(abs(a)) < deg2rad(20), 'controller %d lost the pendulum', c);
    fprintf('OK: selector %d balances a 5 deg release (max |alpha| %.1f deg)\n', c, rad2deg(max(abs(a))));
end
fprintf('\nVERIFY PASSED\n');
end
