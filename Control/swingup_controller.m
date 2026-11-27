
function [Vm, E, eE] = swingup_controller(theta1, dtheta1, swingup)

    % Kinetic energy
    T = 0.5 * swingup.Jp * dtheta1^2;

    % Potential energy
    V = swingup.m1 * swingup.g * swingup.l1 * ...
        (1 + cos(theta1));

    % Total energy
    E = T + V;

    % Energy error
    eE = swingup.Etarget - E;

    % Swing-up control law
    Vm = swingup.K_SU * eE * ...
        dtheta1 * cos(theta1);

    % Voltage saturation
    Vm = min(max(Vm, -swingup.Vmax), swingup.Vmax);

end
