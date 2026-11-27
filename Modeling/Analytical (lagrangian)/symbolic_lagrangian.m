%% Furuta Pendulum | Symbolic Model Template (Week 6)
% PURPOSE
% Teammates edit the mathematical assumptions and equations in Sections 2-3.
% Sections 4-5 derive a nonlinear 4-state plant and display the results.
% No numerical hardware values, controllers, or simulation tests are defined here.
%
% INITIAL MODEL (replaceable): MCT411 Sheet 2, Q4 simplified energy model.
% theta1 = 0 is upright. The tutorial uses simplified planar COM velocities;
% this is NOT the full three-dimensional Furuta pendulum dynamics.
% The DC motor is assumed direct-drive and its inductance is neglected.
%
% OUTPUTS IN MATLAB WORKSPACE
%   mechanicalEqs   : 2 Euler-Lagrange equations (with friction)
%   voltageEqs      : 2 mechanical equations with voltage as input
%   M, h            : mass matrix and other mechanical dynamics terms
%   x, xdot         : 4-state vector and nonlinear state derivatives
%   params          : parameter vector (ordered for numerical use)
%   plantFcn(x, Vm, params) : numerical nonlinear derivative function
%
% Requires Symbolic Math Toolbox. Re-run to regenerate all expressions.

%% 1. Symbols (simulation interface -- keep state order consistent)
syms theta0 theta1 dtheta0 dtheta1 ddtheta0 ddtheta1 real
syms J0 J1r J1t J1a m1 L0 l1 g b0 b1 real
syms tau Vm im Rm Kt Ke real

q   = [theta0; theta1];
dq  = [dtheta0; dtheta1];
ddq = [ddtheta0; ddtheta1];

% Fixed state order: [arm angle; arm speed; pendulum angle; pendulum speed].
x = [theta0; dtheta0; theta1; dtheta1];
u = Vm;  % voltage input (not a state)


%% 2. Energy Model - Full 3D Furuta Pendulum
% theta0 = horizontal arm angle
% theta1 = pendulum angle (0 = upright)
% l1 = pendulum center-of-mass distance
%
% Mechanical parameters:
% J0  = arm/base inertia about motor axis
% J1r = pendulum inertia about hinge axis
% J1t = pendulum transverse inertia
% J1a = pendulum longitudinal inertia

% Arm kinetic energy
T_arm = sym(1)/2 * J0 * dtheta0^2;

% Pendulum translational kinetic energy
T_pend_trans = sym(1)/2 * m1 * ( ...
    (L0^2 + l1^2*sin(theta1)^2)*dtheta0^2 ...
    + 2*L0*l1*cos(theta1)*dtheta0*dtheta1 ...
    + l1^2*dtheta1^2);

% Pendulum rotational kinetic energy
T_pend_rot = sym(1)/2 * ( ...
    (J1t*sin(theta1)^2 + J1a*cos(theta1)^2)*dtheta0^2 ...
    + J1r*dtheta1^2);

% Total kinetic energy
T = simplify(T_arm + T_pend_trans + T_pend_rot);

% Potential energy (theta1 = 0 is upright)
V = m1*g*l1*cos(theta1);

%% 2.1 - Pendulum Swing-Up Energy

[E_swing, T_swing, V_swing] = derive_swingup_energy( ...
    T_pend_trans, T_pend_rot, V, dtheta0, theta1);

%% 2.2 - Swing-Up Target Energy and Error

E_target = simplify(subs(E_swing, ...
    [theta1, dtheta1], [0, 0]));

E_error = simplify(E_target - E_swing);

fprintf('\n===== TARGET ENERGY =====\n');
pretty(E_target);

fprintf('\n===== ENERGY ERROR =====\n');
pretty(E_error);

%% 2.3 - Swing-Up Energy Derivative

E_dot = simplify( ...
    diff(E_swing, theta1) * dtheta1 + ...
    diff(E_swing, dtheta1) * ddtheta1);

fprintf('\n===== ENERGY DERIVATIVE =====\n');
pretty(E_dot);
%% 3. Joint forces and motor model -- TEAMMATES EDIT HERE
% Friction: viscous torque opposes motion at both joints.
% Passive pendulum has no applied motor torque.
Q = [tau - b0*dtheta0;
     -b1*dtheta1];

% Simplified DC motor: Lm = 0, direct-drive, tau = Kt * im.
% Because current is algebraic, the plant has FOUR states, not five.
motorVoltageEq = Vm == Rm*im + Ke*dtheta0;
motorTorqueEq  = tau == Kt*im;

%% 4. Automatic symbolic derivation -- DO NOT EDIT
Lagr = simplify(T - V);
EOM = sym(zeros(2,1));
for k = 1:numel(q)
    dL_ddq = diff(Lagr, dq(k));
    timeDerivative = jacobian(dL_ddq, q)*dq ...
                   + jacobian(dL_ddq, dq)*ddq;
    EOM(k) = simplify(timeDerivative - diff(Lagr, q(k)));
end

mechanicalEqs = EOM == Q;

%% 4.1 - Swing-Up Energy Transfer

% Extract pendulum acceleration from its equation of motion
ddtheta1_expr = solve(mechanicalEqs(2), ddtheta1);

% Substitute into the energy derivative
E_dot_coupled = simplify(subs( ...
    E_dot, ddtheta1, ddtheta1_expr));

% Group terms involving arm acceleration
E_dot_coupled = collect(E_dot_coupled, ddtheta0);

fprintf('\n===== COUPLED ENERGY DERIVATIVE =====\n');
pretty(E_dot_coupled);

% Remove motor current algebraically and use voltage as plant input.
currentExpr = simplify(solve(motorVoltageEq, im));
torqueExpr  = simplify(subs(rhs(motorTorqueEq), im, currentExpr));
voltageEqs = EOM == subs(Q, tau, torqueExpr);

% Extract M(q)*ddq + h(q,dq) = generalized forces.
M = simplify(jacobian(EOM, ddq));
h = simplify(EOM - M*ddq);
Qvoltage = simplify(subs(Q, tau, torqueExpr));
accelerations = simplify(M \ (Qvoltage - h));

% Nonlinear four-state model: xdot = f(x, Vm, params).
xdot = simplify([dtheta0; accelerations(1); dtheta1; accelerations(2)]);

% A single ordered parameter vector provides a stable simulation interface.

params = [J0; J1r; J1t; J1a; m1; L0; l1; g; ...
          b0; b1; Rm; Kt; Ke];

plantFcn = matlabFunction(xdot, 'Vars', {x, u, params});

%% 4.2 - Energy-Based Swing-Up Control Law

syms K_swing positive

% Desired arm angular acceleration
ddtheta0_des = -K_swing * E_error * ...
    dtheta1 * cos(theta1);

% Simplified energy transfer for controller design
E_dot_approx = simplify(subs( ...
    E_dot_coupled, [b1, dtheta0], [0, 0]));

% Verify energy derivative under the control law
E_dot_controlled = simplify(subs( ...
    E_dot_approx, ddtheta0, ddtheta0_des));

fprintf('\n===== SWING-UP CONTROL LAW =====\n');
pretty(ddtheta0_des);

fprintf('\n===== CONTROLLED ENERGY DERIVATIVE =====\n');
pretty(E_dot_controlled);

%% 4.3 - Voltage-Based Swing-Up Controller

syms K_SU real

Vm_swing = K_SU * E_error * ...
    dtheta1 * cos(theta1);

fprintf('\n===== SWING-UP VOLTAGE LAW =====\n');
pretty(Vm_swing);

%% 5. Equation viewer -- generated from symbolic results
% Set false to build the model without opening a figure.
showDashboard = true;
if showDashboard
    % Re-running the script refreshes the viewer rather than duplicating it.
    old = findall(groot, 'Type', 'figure', 'Tag', 'FurutaModelViewer');
    if ~isempty(old)
        delete(old);
    end

    fig = figure('Name', 'Furuta | Symbolic Model', ...
        'Tag', 'FurutaModelViewer', 'NumberTitle', 'off', ...
        'Color', 'w', 'Position', [180 100 1100 720]);

    tabs = uitabgroup(fig, 'Units', 'normalized', ...
        'Position', [0.015 0.03 0.97 0.94]);
    tabEnergy = uitab(tabs, 'Title', 'Energy', 'BackgroundColor', 'w');
    tabDynamics = uitab(tabs, 'Title', 'Mechanical Equations', 'BackgroundColor', 'w');
    tabMotor = uitab(tabs, 'Title', 'Motor & States', 'BackgroundColor', 'w');

    tabSwing = uitab(tabs, 'Title', 'Swing-Up Energy', ...
        'BackgroundColor', 'w');

    % Energy equations are read directly from the expressions above.
    ax = viewerAxes(tabEnergy);
    viewerLabel(ax, .89, 'Energy and Lagrangian', 17);
    viewerLabel(ax, .76, 'Kinetic energy T', 11);
    viewerMath(ax, .66, ['T=' prettyLatex(T)], 12);
    viewerLabel(ax, .50, 'Potential energy V', 11);
    viewerMath(ax, .42, ['V=' prettyLatex(V)], 14);
    viewerLabel(ax, .28, 'Lagrangian L = T - V', 11);
    viewerMath(ax, .17, ['\mathcal{L}=' prettyLatex(Lagr)], 11);

    % Friction and motor substitutions are included automatically.
    ax = viewerAxes(tabDynamics);
    viewerLabel(ax, .89, 'Nonlinear equations of motion', 17);
    viewerLabel(ax, .76, 'Rotary arm', 11);
    viewerMath(ax, .65, prettyLatex(voltageEqs(1)), 12);
    viewerLabel(ax, .49, 'Passive pendulum', 11);
    viewerMath(ax, .38, prettyLatex(voltageEqs(2)), 12);
    viewerLabel(ax, .21, 'Both equations include viscous friction', 11);

    ax = viewerAxes(tabMotor);
    viewerLabel(ax, .89, 'Motor and state definition', 17);
    viewerLabel(ax, .76, 'Voltage relation (inductance neglected)', 11);
    viewerMath(ax, .67, prettyLatex(motorVoltageEq), 14);
    viewerLabel(ax, .54, 'Motor torque', 11);
    viewerMath(ax, .46, prettyLatex(motorTorqueEq), 14);
    viewerLabel(ax, .33, 'Voltage-to-torque substitution', 11);
    viewerMath(ax, .25, ['\tau=' prettyLatex(torqueExpr)], 13);
    viewerLabel(ax, .20, 'State vector', 11);
viewerMath(ax, .10, ['x=' prettyLatex(x)], 12);

    
    %% Swing-Up Controller Viewer

    ax = viewerAxes(tabSwing);

    viewerLabel(ax, .96, 'Energy-Based Swing-Up Controller', 17);

    % 1. Kinetic energy
    viewerLabel(ax, .86, 'Relative kinetic energy', 11);
    viewerMath(ax, .79, ...
        ['T_{swing}=' prettyLatex(T_swing)], 14);

    % 2. Potential energy
    viewerLabel(ax, .71, 'Potential energy', 11);
    viewerMath(ax, .64, ...
        ['V_{swing}=' prettyLatex(V_swing)], 14);

    % 3. Total energy
    viewerLabel(ax, .56, 'Total swing energy', 11);
    viewerMath(ax, .49, ...
        ['E_{swing}=' prettyLatex(E_swing)], 14);

    % 4. Target energy
    viewerLabel(ax, .41, 'Target energy', 11);
    viewerMath(ax, .35, ...
        ['E_{target}=' prettyLatex(E_target)], 14);

    % 5. Energy error
    viewerLabel(ax, .28, 'Energy error', 11);
    viewerMath(ax, .21, ...
        ['e_E=' prettyLatex(E_error)], 14);

    % 6. Voltage control law before saturation
    viewerLabel(ax, .13, 'Swing-up voltage law (before saturation)', 11);
    viewerMath(ax, .055, ...
        ['V_{SU}=' prettyLatex(Vm_swing)], 12);


end

%% Local visualization helpers (MATLAB requires functions at script end)
function ax = viewerAxes(tab)
    ax = axes('Parent', tab, 'Position', [0.04 0.05 0.92 0.90], ...
        'Visible', 'off', 'Color', 'w');
    axis(ax, [0 1 0 1]);
end

function viewerLabel(ax, y, labelText, fontSize)
    text(ax, .02, y, labelText, 'Units', 'normalized', ...
        'FontSize', fontSize, 'FontWeight', 'bold', 'Color', 'k', ...
        'Interpreter', 'none', 'VerticalAlignment', 'middle');
end

function viewerMath(ax, y, body, fontSize)
    % Reduce type size on long expressions; the source remains symbolic.
    if numel(body) > 350
        fontSize = min(fontSize, 9);
    elseif numel(body) > 240
        fontSize = min(fontSize, 10);
    elseif numel(body) > 160
        fontSize = min(fontSize, 11);
    end
    text(ax, .02, y, ['$$' body '$$'], ...
        'Units', 'normalized', 'Interpreter', 'latex', ...
        'FontSize', fontSize, 'Color', 'k', ...
        'VerticalAlignment', 'middle');
end

function out = prettyLatex(expr)
    % Convert a symbolic equation to LaTeX, formatting variable names only.
    out = latex(expr);
   
names = {'ddtheta0','ddtheta1','dtheta0','dtheta1', ...
         'theta0','theta1','J0','J1r','J1t','J1a', ...
         'm1','L0','l1','b0','b1', ...
         'Rm','Kt','Ke','Vm','im','tau'};

symbols = {'\ddot{\theta}_{0}','\ddot{\theta}_{1}', ...
           '\dot{\theta}_{0}','\dot{\theta}_{1}', ...
           '\theta_{0}','\theta_{1}', ...
           'J_{0}','J_{1r}','J_{1t}','J_{1a}', ...
           'm_{1}','L_{0}','l_{1}', ...
           'b_{0}','b_{1}', ...
           'R_{m}','K_{t}','K_{e}', ...
           'V_{m}','i_{m}','\tau'};

    % Placeholders avoid accidentally replacing text inside LaTeX markup.
    for n = 1:numel(names)
        name = names{n};
        marker = sprintf('ZZMARK%02dZZ',n);
        if isstrprop(name(end),'digit')
            base = name(1:end-1); digit = name(end);
            out = strrep(out, ['\mathrm{' base '}_{' digit '}'], marker);
            out = strrep(out, ['\mathit{' base '}_{' digit '}'], marker);
        end
        out = strrep(out, ['\mathrm{' name '}'], marker);
        out = strrep(out, ['\mathit{' name '}'], marker);
        out = strrep(out, ['\operatorname{' name '}'], marker);
        % Replace plain names only when not part of another identifier.
        pat = ['(?<![A-Za-z\\])' regexptranslate('escape',name) '(?![A-Za-z0-9])'];
        out = regexprep(out, pat, marker);
    end
    for n = 1:numel(names)
        out = strrep(out, sprintf('ZZMARK%02dZZ',n), symbols{n});
    end
end


function [E_swing, T_swing, V_swing] = derive_swingup_energy( ...
    T_pend_trans, T_pend_rot, V, dtheta0, theta1)

    % Relative pendulum kinetic energy
    T_swing = simplify(subs( ...
        T_pend_trans + T_pend_rot, dtheta0, 0));

    % Potential energy relative to hanging position
    V_swing = simplify(V - subs(V, theta1, sym(pi)));

    % Total pendulum swing energy
    E_swing = simplify(T_swing + V_swing);

    % Display symbolic equations
    fprintf('\n===== SWING-UP ENERGY =====\n');

    fprintf('\nKinetic Energy:\n');
    pretty(T_swing);

    fprintf('\nPotential Energy:\n');
    pretty(V_swing);

    fprintf('\nTotal Swing Energy:\n');
    pretty(E_swing);

end
