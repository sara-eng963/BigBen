function lastLog = bigben_hil_run(controller, opts)
%BIGBEN_HIL_RUN Run the BigBen_HIL model against the real hardware.
%   bigben_hil_run("lqr")                          DRY RUN: nothing is enabled, motor stays off
%   bigben_hil_run("lqr", enable=true)             motor enabled; pendulum must be caught by hand
%   bigben_hil_run("lqr", enable=true, swingUp=true)   automatic swing-up (later)
% controller: "lqr" | "pp" | "pid"  (the team's gains from start_bigben)
% Before every run: arm centred, pendulum hanging still, then start. Ctrl+C stops
% the run; the ESP32 watchdog also stops the motor. Keep a hand on the 12 V switch.
arguments
    controller (1,1) string {mustBeMember(controller, ["lqr","pp","pid"])} = "lqr"
    opts.port (1,1) string = "COM3"
    opts.enable (1,1) logical = false          % false = dry run
    opts.swingUp (1,1) logical = false         % false = wait for a hand catch near upright
    opts.gains double = []                      % custom [K1 K2 K3 K4 (K5)] instead of the team gains (hardware-tuned)
    opts.vmax (1,1) double {mustBeInRange(opts.vmax, 0, 12)} = 3
    opts.gainScale (1,1) double {mustBeInRange(opts.gainScale, 0.2, 1.5)} = 1   % multiplies the whole gain vector
    opts.fricScale (1,1) double {mustBeInRange(opts.fricScale, 0, 1.5)} = 1     % 1 = the team's arm friction compensation
    opts.vdead (1,1) double {mustBeInRange(opts.vdead, 0, 2)} = 0               % dead-zone boost in V (measured 1.9 V)
    opts.su struct = struct()                   % swing-up overrides: K, Kp, Kd, capDeg, capSpeed, exitDeg, etScale (x team energy target)
    opts.kickV (1,1) double {mustBeInRange(opts.kickV, 0, 12)} = 4   % start-from-rest kick (V) while hanging still
    opts.capW0 (1,1) double {mustBeInRange(opts.capW0, 0, 30)} = 3      % capture only if |arm speed| <= this (rad/s)
    opts.brake (1,1) double {mustBeInRange(opts.brake, 0, 6)} = 4       % reverse volts in SAFE_STOP while the arm is still fast
    opts.vmaxStab (1,1) double = NaN   % separate voltage cap for the balance state (NaN = same as vmax)
    opts.bemf (1,1) logical = false              % swing-up only: add back-EMF feedforward Ke*w0 (torque-style drive)
    opts.capBand (1,1) double {mustBeInRange(opts.capBand, 0, 10)} = 0    % >0: capture only inside the catch band |w1+10*alpha| <= this (rad/s); 0 = old |w1| <= capSpeed test
    opts.capArmDeg (1,1) double {mustBeInRange(opts.capArmDeg, 5, 180)} = 45   % capture only if |arm angle| <= this (deg)
    opts.armSoftDeg (1,1) double {mustBeInRange(opts.armSoftDeg, 10, 190)} = 100
    opts.stopTime (1,1) double {mustBePositive} = 30
    opts.dashboard (1,1) logical = false       % in-loop dashboard: stalls the loop, do NOT use with the motor enabled
    opts.dashPort (1,1) double {mustBeInteger, mustBeInRange(opts.dashPort, 0, 65535)} = 0   % >0: stream samples to bigben_dashboard_viewer(port)
    opts.simMode (1,1) logical = false         % software test only (no serial port)
    opts.simTheta0 (1,1) double = 0
    opts.simTheta1 (1,1) double = pi
end
hwDir = fileparts(fileparts(mfilename('fullpath')));
root = fileparts(hwDir);
addpath(hwDir, fullfile(hwDir, 'MATLAB'));

% Team gains and swing-up parameters (start_bigben is the team's script).
if ~evalin('base', 'exist(''SU_K'',''var'') && exist(''K_lqr_sim'',''var'') && exist(''pidGains'',''var'')')
    evalin('base', sprintf('run(''%s'')', fullfile(root, 'start_bigben.m')));
end
switch controller
    case "lqr", K = [evalin('base', 'K_lqr_sim') 0];
    case "pp",  K = [evalin('base', 'K_pp_sim') 0];
    case "pid"
        g = evalin('base', 'pidGains');
        K = [g.KpArm g.KdArm g.KpPend g.KdPend -g.KiArm];
end
if ~isempty(opts.gains), g5 = [opts.gains(:).' zeros(1, 5 - numel(opts.gains))]; K = g5; end
K = opts.gainScale * K;
fit = evalin('base', 'fit');
if ~evalin('base', 'exist(''SU_Et_team'',''var'')'), evalin('base', 'SU_Et_team = SU_Etarget;'); end
% swing-up parameters: team values unless overridden (backup kept in base as SU_team)
if ~evalin('base', 'exist(''SU_team'',''var'')')
    evalin('base', 'SU_team = struct(''K'',SU_K,''Kp'',SU_Kp_arm,''Kd'',SU_Kd_arm,''cap'',SU_captureAngle,''spd'',SU_captureSpeed,''ex'',SU_exitAngle);');
end
T0 = evalin('base', 'SU_team');
su = struct('K', T0.K, 'Kp', T0.Kp, 'Kd', T0.Kd, 'cap', T0.cap, 'spd', T0.spd, 'ex', T0.ex);
if isfield(opts.su, 'K'),        su.K = opts.su.K; end
if isfield(opts.su, 'Kp'),       su.Kp = opts.su.Kp; end
if isfield(opts.su, 'Kd'),       su.Kd = opts.su.Kd; end
if isfield(opts.su, 'capDeg'),   su.cap = deg2rad(opts.su.capDeg); end
if isfield(opts.su, 'capSpeed'), su.spd = opts.su.capSpeed; end
if isfield(opts.su, 'exitDeg'),  su.ex = deg2rad(opts.su.exitDeg); end
assignin('base','SU_K',su.K); assignin('base','SU_Kp_arm',su.Kp); assignin('base','SU_Kd_arm',su.Kd);
etScale = 1; if isfield(opts.su, 'etScale'), etScale = opts.su.etScale; end
assignin('base','SU_Etarget', evalin('base','SU_Et_team') * etScale);
assignin('base','SU_captureAngle',su.cap); assignin('base','SU_captureSpeed',su.spd); assignin('base','SU_exitAngle',su.ex);
assert(isnan(opts.vmaxStab) || (opts.vmaxStab >= 0 && opts.vmaxStab <= 12), 'vmaxStab must be 0..12 V (or NaN = same as vmax).');
cfg = bigben_hw_config();
comNum = str2double(regexp(char(opts.port), '\d+', 'match', 'once'));
assert(isfinite(comNum), 'Port must look like "COM3".');
vars = {'HW_comPort', comNum; 'HW_enable', opts.enable; 'HW_sim', opts.simMode; ...
    'HW_simTheta0', opts.simTheta0; 'HW_simTheta1', opts.simTheta1; ...
    'HW_drawEvery', double(opts.dashboard) * 20; 'HW_dashPort', opts.dashPort; 'HW_Ts', cfg.Ts; ...
    'HW_stopTime', opts.stopTime; 'HW_Vmax', opts.vmax; ...
    'HW_armSoft', deg2rad(opts.armSoftDeg); 'HW_swingEnable', double(opts.swingUp); 'HW_K', K; ...
    'HW_Vfric', opts.fricScale * fit.Fc0 * fit.Rm / fit.Kt; 'HW_eps0', fit.eps0; 'HW_Vdead', opts.vdead; 'HW_kickV', opts.kickV; 'HW_capW0', opts.capW0; 'HW_brake', opts.brake; 'HW_capArm', deg2rad(opts.capArmDeg); 'HW_capBand', opts.capBand; 'HW_Ke', double(opts.bemf) * fit.Ke; 'HW_VmaxStab', min(opts.vmax, ifelse(isnan(opts.vmaxStab), opts.vmax, opts.vmaxStab))};
for k = 1:size(vars, 1), assignin('base', vars{k,1}, vars{k,2}); end

fprintf('Controller %s x%.2f | K = %s | Vmax %.1f V | friction comp %.2f V | dead-zone boost %.2f V | arm soft limit %.0f deg\n', ...
    controller, opts.gainScale, mat2str(K, 4), opts.vmax, opts.fricScale * fit.Fc0 * fit.Rm / fit.Kt, opts.vdead, opts.armSoftDeg);
if opts.enable
    fprintf('MOTOR WILL BE ENABLED. Hand on the 12 V switch.\n');
else
    fprintf('DRY RUN: the motor is never enabled.\n');
end
if opts.dashboard, bigben_dashboard(); end
load_system(fullfile(hwDir, 'BigBen_HIL.slx'));
sim('BigBen_HIL');
lastLog = getappdata(0, 'BigBenLastLog');
if ~isempty(lastLog), fprintf('Log saved: %s\n', lastLog); end
end

function v = ifelse(c, a, b)
if c, v = a; else, v = b; end
end
