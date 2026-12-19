function T = bigben_esp32_params(opts)
%BIGBEN_ESP32_PARAMS The tunable-parameter table of the on-chip controller (BigBen_ESP32).
% One vector P lives inside the ESP32. Row i of this table is P(i) (the chip's index is i-1).
% The build script reads the defaults and limits from here, and bigben_esp32_bridge uses the
% same table to send changes ('S' command). The chip clamps every received value to [lo hi]
% and ignores NaN/Inf, so the limits below are the safety envelope of any PC command:
%   voltage caps <= 10 V, arm soft limit <= 180 deg, brake <= 6 V, run limit <= 30 s.
% Units: SI, angles in rad (alpha = 0 upright, +-pi hanging), volts at the motor.
%
%   T = bigben_esp32_params()            table with columns name, default, lo, hi, index
%   T = bigben_esp32_params(guards="band", maxRun=12)
arguments
    opts.guards (1,1) string {mustBeMember(opts.guards, ["plain", "band"])} = "plain"
    opts.maxRun (1,1) double = 12
end
% Best hardware-tuned stabiliser from the PC-in-the-loop work: D1 at x0.5, [theta0 w0 alpha w1 z] in volts.
D1 = [-3.2962 -2.3628 -49.1139 -4.4772 1.3274];
if opts.guards == "band"       % our extra hardware-tuned hand-off rule
    capBand = 4; capW0 = 1; capArm = deg2rad(60);
else                           % the senior project's plain rule: |alpha|<=15 deg, |w1|<=7 rad/s
    capBand = 0; capW0 = 1000; capArm = pi;
end
C = {
 'SU_Jp',           6.4395e-05,           1e-5,   2e-4      % team (start_bigben): pendulum inertia about pivot
 'SU_mgl',          0.007541928,          1e-3,   2e-2      % team: m*g*l
 'SU_Etarget',      0.015083856,          5e-3,   3e-2      % team: upright energy
 'SU_K',            -100,                 -400,   400       % energy-pump gain (V per J*rad/s)
 'SU_Kp_arm',       0,                    -10,    10
 'SU_Kd_arm',       0,                    -5,     5
 'SU_captureAngle', deg2rad(15),          0.05,   0.7       % hand-off window (team = senior value)
 'SU_captureSpeed', 7,                    0,      15
 'SU_exitAngle',    0.436332313,          0.1,    1.2
 'HW_Vmax',         10,                   0,      10        % swing-up voltage cap
 'HW_VmaxStab',     10,                   0,      10        % balance voltage cap
 'HW_armSoft',      deg2rad(145),         0.5,    pi        % arm soft limit -> ARM_RETURN (drives the arm back, then swing-up resumes)
 'HW_swingEnable',  1,                    0,      1
 'HW_Vfric',        0,                    0,      3
 'HW_eps0',         0.05,                 0.01,   0.5
 'HW_Vdead',        0,                    0,      3
 'HW_kickV',        5.7,                  0,      8         % start-up kick at the bottom
 'HW_capW0',        capW0,                0,      1000      % extra hand-off guard: arm speed
 'HW_brake',        6,                    0,      6         % arm brake voltage in SAFE_STOP / RECOVERY
 'HW_capArm',       capArm,               0.1,    pi        % extra hand-off guard: arm angle
 'HW_capBand',      capBand,              0,      10        % extra hand-off guard: |w1+10*alpha| (0 = off)
 'HW_Ke',           0,                    0,      1
 'HW_recW1',        25,                   5,      60        % RECOVERY entry: pendulum speed (senior-style)
 'HW_recExitW1',    6,                    1,      20
 'HW_recAlpha',     deg2rad(110),         0.5,    3.1
 'HW_swingTimeout', 10,                   1,      30
 'HW_maxRun',       opts.maxRun,          0,      30        % s of motion before SAFE_STOP latches
 'HW_K1',           0.5*D1(1),            -200,   200       % balance gains: Vm = -(K1*theta0+K2*w0+K3*alpha+K4*w1+K5*z)
 'HW_K2',           0.5*D1(2),            -200,   200
 'HW_K3',           0.5*D1(3),            -200,   200
 'HW_K4',           0.5*D1(4),            -200,   200
 'HW_K5',           0.5*D1(5),            -200,   200
 'HW_armHard',      deg2rad(175),         0.5,    pi        % chip-side hard arm limit -> latching SAFE_STOP (the soft limit now goes to ARM_RETURN)
 'HW_recKp',        3,                    0,      10        % ARM_RETURN: V per rad of arm angle (drives the arm back toward centre)
 'HW_recKd',        0.6,                  0,      3         % ARM_RETURN: V per rad/s of arm speed (damping)
 'HW_recVmax',      5,                    0,      6         % ARM_RETURN voltage cap
 'HW_recArmDone',   deg2rad(60),          0.1,    2.5};     % ARM_RETURN ends (swing-up resumes) when |theta0| is below this
T = table(string(C(:,1)), cell2mat(C(:,2)), cell2mat(C(:,3)), cell2mat(C(:,4)), (1:size(C,1))', ...
    'VariableNames', {'name', 'default', 'lo', 'hi', 'index'});
% Swing-up and supervisor defaults come from the single source Control/design_swingup.m, so the chip and the
% simulation run the same logic with the same numbers. (The balance gains HW_K1..5 are uploaded per run by
% the dashboard from Control/design_controllers.m: LQR, pole placement or PID.)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'Control'), fullfile(root, 'Modeling', 'Analytical (lagrangian)'));
S = design_swingup();
for f = string(fieldnames(S)).'
    row = find(T.name == f, 1);
    if ~isempty(row) && isscalar(S.(f)) && f ~= "HW_maxRun", T.default(row) = S.(f); end
end
end
