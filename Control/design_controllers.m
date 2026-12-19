function D = design_controllers(opts)
%DESIGN_CONTROLLERS PID, pole-placement and LQR stabilisers from ONE linear model (single design script).
%   D = design_controllers()            design and print the report
%   D = design_controllers(print=false) quiet (used by start_bigben)
%
% Follows the standard design procedure (Project Description, Figure 2): model -> linearise -> check
% stability / controllability / observability -> specify -> design -> check closed-loop poles.
%
% Plant:  Euler-Lagrange model Modeling/Analytical (lagrangian)/symbolic_lagrangian.m, parameters from
%         furuta_parameters.m (new motor). State x = [theta0; dtheta0; theta1; dtheta1] (rad, rad/s),
%         input Vm in volts, theta1 = 0 upright.
% Linearisation: Coulomb friction (Fc0, Fc1) is NOT linearised. A smoothed Coulomb term Fc/eps becomes a
%         large fake viscous damping at zero speed (arm -416 1/s, pendulum -131 1/s here), which hides the
%         true upright instability (+0.9 instead of +10.9 rad/s) and yields gains no 10 V supply can
%         deliver (LQR K3 about -5900 V/rad). Coulomb friction and the driver dead zone are treated as
%         disturbances that the feedback rejects. Viscous friction b0, b1 and back-EMF stay in the model.
% Control law (all three controllers, simulation and ESP32):
%         Vm = -(K1*theta0 + K2*dtheta0 + K3*alpha + K4*dtheta1 + K5*z),   z_dot = -theta0,   |Vm| <= 10 V.
% Outputs (D): A, B, K_lqr_sim, K_pp_sim, pidGains (names used by the Simulink subsystems), K (rows
%         [K1..K5] for lqr/pp/pid), chip.(lqr|pp|pid) (parameter structs for the ESP32), metrics,
%         openLoopPolesHanging (same model linearised at theta1 = pi), margins (loop broken at the plant input).
arguments
    opts.print (1,1) logical = true
    opts.ppTs (1,1) double = 2          % pole placement / PID: dominant pair settling time, s (4 s let the arm reach its limit after capture in simulation; 2 s holds)
    opts.ppZeta (1,1) double = 0.5      % pole placement / PID: dominant pair damping ratio
    opts.ppFast (1,2) double = [-12 -20]   % pole placement / PID: the two fast poles. Near the plant's own stable poles
                                           % (-11.4, -9.1): moving them to -60 needed K3 = -66 V/rad, which saturated the
                                           % 10 V supply (47-73 % of the time) and lost the pendulum on the real rig
end

here = fileparts(mfilename('fullpath'));
modelFolder = fullfile(fileparts(here), 'Modeling', 'Analytical (lagrangian)');
addpath(modelFolder);
evalc("[xs, us, xdots, ps] = loadSymbolicModel(modelFolder);");

%% 1. Parameters and linear model (friction not linearised)
fit = furuta_parameters();
lin = fit;  lin.Fc0 = 0;  lin.Fc1 = 0;
pv = arrayfun(@(k) lin.(char(ps(k))), 1:numel(ps)).';
at = [zeros(4,1); 0; pv];
A = double(subs(jacobian(xdots, xs), [xs; us; ps], at));
B = double(subs(jacobian(xdots, us), [xs; us; ps], at));
ath = at;  ath(3) = pi;                          % hanging equilibrium: theta1 = pi (state order [theta0 w0 theta1 w1])
Ah = double(subs(jacobian(xdots, xs), [xs; us; ps], ath));
openPolesHanging = eig(Ah);

%% 2. Stability analysis (Project Description 4.2)
openPoles = eig(A);
C2 = [1 0 0 0; 0 0 1 0];                         % the two measured angles
rankCo = rank(ctrb(A, B));
rankOb = rank(obsv(A, C2));
assert(any(real(openPoles) > 1e-8), 'Upright equilibrium should be unstable.');
assert(rankCo == 4 && rankOb == 4, 'Plant must be controllable and observable from the two angles.');

%% 3. LQR: Q, R chosen with Bryson's rule Q_ii = 1/x_i,max^2 (R = 1/Vmax^2 scaled up to keep the effort moderate).
%    Q = diag([1 0.04 10 0.1]) means: arm 1 rad (57 deg), arm rate 5 rad/s, pendulum 0.32 rad (18 deg), pendulum rate 3.2 rad/s
%    are the deviations that cost the same as 1 V^2 of control effort. The pendulum angle weighs most because it is the unstable state.
Q = diag([1 0.04 10 0.1]);  R = 1;
K_lqr = lqr(A, B, Q, R);

%% 4. Pole placement: Ts = 2 s, zeta = 0.5 dominant pair (s = -zeta*wn +- j*wd, wn = 4/(zeta*Ts)), fast poles -12, -20
Ts = opts.ppTs;  zeta = opts.ppZeta;  wn = 4/(zeta*Ts);  wd = wn*sqrt(1 - zeta^2);
polesPP = [-zeta*wn + 1i*wd, -zeta*wn - 1i*wd, opts.ppFast];
K_pp = place(A, B, polesPP);

%% 5. PID: P and D on both angles, integral on the arm angle (the pendulum integral leaves a neutral arm mode)
At = [A, zeros(4,1); -1 0 0 0 0];  Bt = [B; 0];
polesPID = [polesPP(1:2), opts.ppFast, -zeta*wn];           % same dominant pair as PP, integral pole at -zeta*wn
K_pid = place(At, Bt, polesPID);                 % [KpArm KdArm KpPend KdPend K5]

%% 6. Closed-loop checks and 5-degree release (linear model)
cl.lqr = eig(A - B*K_lqr);  cl.pp = eig(A - B*K_pp);  cl.pid = eig(At - Bt*K_pid);
assert(all(real(cl.lqr) < 0) && all(real(cl.pp) < 0) && all(real(cl.pid) < 0), 'Unstable closed loop.');
% Loop margins with the loop broken at the plant input: L(s) = K (sI - A)^-1 B. The plant is open-loop unstable, so the loop gain
% may be lowered only down to a lower gain margin and raised up to an upper one.
mg.lqr = margins(A, B, K_lqr);  mg.pp = margins(A, B, K_pp);  mg.pid = margins(At, Bt, K_pid);
m.lqr = release(A - B*K_lqr, K_lqr, [0; 0; deg2rad(5); 0]);
m.pp  = release(A - B*K_pp,  K_pp,  [0; 0; deg2rad(5); 0]);
m.pid = release(At - Bt*K_pid, K_pid, [0; 0; deg2rad(5); 0; 0]);

%% 7. Outputs
S = design_swingup();
base = struct('SU_Etarget', S.SU_Etarget, 'SU_K', S.SU_K, 'SU_Kp_arm', S.SU_Kp_arm, ...
    'SU_Kd_arm', S.SU_Kd_arm, 'HW_maxRun', S.HW_maxRun);
chip.lqr = gainsInto(base, [K_lqr 0]);
chip.pp  = gainsInto(base, [K_pp 0]);
chip.pid = gainsInto(base, K_pid);

D = struct('A', A, 'B', B, 'Q', Q, 'R', R, 'openLoopPoles', openPoles, ...
    'K_lqr_sim', K_lqr, 'K_pp_sim', K_pp, ...
    'pidGains', struct('KpArm', K_pid(1), 'KdArm', K_pid(2), 'KpPend', K_pid(3), 'KdPend', K_pid(4), 'KiArm', -K_pid(5)), ...
    'K', struct('lqr', [K_lqr 0], 'pp', [K_pp 0], 'pid', K_pid), 'closedLoopPoles', cl, ...
    'release5deg', m, 'chip', chip, 'polesPP', polesPP, 'polesPID', polesPID, ...
    'openLoopPolesHanging', openPolesHanging, 'margins', mg, 'At', At, 'Bt', Bt);

if opts.print
    fprintf('\n===== BigBen controller design (new motor, Fc not linearised) =====\n');
    fprintf('Open-loop poles: %s   (unstable upright, +%.2f rad/s)\n', mat2str(openPoles.', 4), max(real(openPoles)));
    fprintf('Hanging poles: %s\n', mat2str(openPolesHanging.', 4));
    fprintf('Controllability rank %d/4, observability rank %d/4 (arm and pendulum angles measured)\n\n', rankCo, rankOb);
    fprintf('Vm = -(K1*theta0 + K2*w0 + K3*alpha + K4*w1 + K5*z),  z_dot = -theta0\n');
    fprintf('%-4s %9s %9s %9s %9s %9s | %7s %10s %9s\n', 'ctrl', 'K1', 'K2', 'K3', 'K4', 'K5', 'peak V', 'arm pk deg', 'settle s');
    for nm = ["lqr" "pp" "pid"]
        k = D.K.(nm);  r = m.(nm);
        fprintf('%-4s %9.3f %9.3f %9.3f %9.3f %9.3f | %7.2f %10.1f %9.2f\n', upper(nm), k, r.peakV, r.peakArmDeg, r.settleS);
    end
    fprintf('\nLoop margins at the plant input (gain margin as a ratio, lower = how far the gain may drop, upper = how far it may rise):\n');
    for nm = ["lqr" "pp" "pid"]
        g = mg.(nm);  fprintf('%-4s lower GM %.2f  upper GM %.2f  phase margin %.1f deg at %.1f rad/s  delay margin %.0f ms\n', upper(nm), g.lowerGM, g.upperGM, g.PM, g.wPM, 1000*g.delayMargin);
    end
    fprintf('\nLQR: Q = diag([1 0.04 10 0.1]), R = 1.  PP: Ts = %g s, zeta = %g, extra poles %g, %g.\n', Ts, zeta, opts.ppFast);
    fprintf('PID: arm-integral form, closed-loop targets %s\n', mat2str(polesPID, 3));
    fprintf('Closed-loop poles  LQR: %s\n                   PP : %s\n                   PID: %s\n\n', ...
        mat2str(cl.lqr.', 3), mat2str(cl.pp.', 3), mat2str(cl.pid.', 3));
end
end

function [xs, us, xdots, ps] = loadSymbolicModel(modelFolder)
% Run the team's symbolic model in this function's own workspace (read-only use).
run(fullfile(modelFolder, 'symbolic_lagrangian.m'));
xs = x;  us = u;  xdots = xdot;  ps = eval('params');   % eval: a toolbox helper script named params.m would shadow it
end

function g = margins(A, B, K)
% Gain, phase and delay margins of the loop L(s) = K (sI - A)^-1 B (negative unity feedback gives A - B K).
a = allmargin(ss(A, B, K, 0));
gm = a.GainMargin(:);  gm = gm(isfinite(gm) & gm > 0);
lo = gm(gm < 1);  up = gm(gm > 1);
g = struct('lowerGM', max([lo; 0]), 'upperGM', min([up; Inf]), 'PM', NaN, 'wPM', NaN, 'delayMargin', NaN, 'all', a);
if ~isempty(a.PhaseMargin)
    [~, i] = min(abs(a.PhaseMargin));  g.PM = a.PhaseMargin(i);  g.wPM = a.PMFrequency(i);  g.delayMargin = a.DelayMargin(i);
end
end

function r = release(Acl, K, x0)
% Linear release response: peak voltage, peak arm excursion, 2 % settling time of the pendulum angle.
n = size(Acl, 1);
K = K(:).';  K(end+1:n) = 0;
sys = ss(Acl, zeros(n,1), [eye(n); -K], zeros(n+1, 1));
[y, t] = initial(sys, x0, 0:0.001:10);
i2 = find(abs(y(:,3)) > 0.02*abs(x0(3)), 1, 'last');
r = struct('peakV', max(abs(y(:,end))), 'peakArmDeg', rad2deg(max(abs(y(:,1)))), ...
    'settleS', t(min(i2 + 1, numel(t))), 'rmsV', rms(y(:,end)));
end

function p = gainsInto(base, K)
p = base;
p.HW_K1 = K(1);  p.HW_K2 = K(2);  p.HW_K3 = K(3);  p.HW_K4 = K(4);  p.HW_K5 = K(5);
end
