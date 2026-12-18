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
    opts.vmax (1,1) double {mustBeInRange(opts.vmax, 0, 5)} = 3
    opts.gainScale (1,1) double {mustBeInRange(opts.gainScale, 0.2, 1.5)} = 1   % multiplies the whole gain vector
    opts.fricScale (1,1) double {mustBeInRange(opts.fricScale, 0, 1.5)} = 1     % 1 = the team's arm friction compensation
    opts.vdead (1,1) double {mustBeInRange(opts.vdead, 0, 2)} = 0               % dead-zone boost in V (measured 1.9 V)
    opts.armSoftDeg (1,1) double {mustBeInRange(opts.armSoftDeg, 10, 115)} = 100
    opts.stopTime (1,1) double {mustBePositive} = 30
    opts.dashboard (1,1) logical = true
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
K = opts.gainScale * K;
fit = evalin('base', 'fit');
cfg = bigben_hw_config();
comNum = str2double(regexp(char(opts.port), '\d+', 'match', 'once'));
assert(isfinite(comNum), 'Port must look like "COM3".');
vars = {'HW_comPort', comNum; 'HW_enable', opts.enable; 'HW_sim', opts.simMode; ...
    'HW_simTheta0', opts.simTheta0; 'HW_simTheta1', opts.simTheta1; ...
    'HW_drawEvery', double(opts.dashboard) * 20; 'HW_Ts', cfg.Ts; ...
    'HW_stopTime', opts.stopTime; 'HW_Vmax', opts.vmax; ...
    'HW_armSoft', deg2rad(opts.armSoftDeg); 'HW_swingEnable', double(opts.swingUp); 'HW_K', K; ...
    'HW_Vfric', opts.fricScale * fit.Fc0 * fit.Rm / fit.Kt; 'HW_eps0', fit.eps0; 'HW_Vdead', opts.vdead};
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
