%% BigBen - Swing-up and arm-feedback gain optimization
% Run after start_bigben and design_simscape_swingup.
% Select mode 6 and connect LQR to V_stab before running.
mdl = 'BigBen_Hybrid';
load_system(mdl);

%% Search settings
K_values  = -[250 400 500 750 1000];
Kp_values = [0 0.1 0.25 0.5];
Kd_values = [0 0.025 0.05 0.1];

% Fixed limits and switching conditions for every run.
Vlimit = 12;
captureAngle = 15*pi/180;
captureSpeed = 7;
exitAngle = 25*pi/180;

Tsim = 20;
angleTol = 5*pi/180;
speedTol = 1;
holdTime = 2;

% Cartesian grid; test the original and current controllers first.
[Kg,Pg,Dg] = ndgrid(K_values,Kp_values,Kd_values);
candidates = [Kg(:),Pg(:),Dg(:)];
baseline = [-750 0 0];
current = [-1000 0.5 0.1];
isBaseline = all(candidates == baseline,2);
isCurrent = all(candidates == current,2);
candidates = [baseline; current; candidates(~(isBaseline | isCurrent),:)];

N = size(candidates,1);

Success = false(N,1);
CaptureTime = inf(N,1);
SettlingTime = inf(N,1);
PeakVoltage = nan(N,1);
ArmExcursion = nan(N,1);
ArmTravel = nan(N,1);
PeakArmSpeed = nan(N,1);
PendulumTravel = nan(N,1);
ControlEffort = nan(N,1);
Switchbacks = nan(N,1);

%% Run parameter sweep
fprintf('\n=== THREE-GAIN SWING-UP OPTIMIZATION ===\n');
fprintf('Cases: %d | Swing-up and stabilization limits: +/-%.1f V\n',N,Vlimit);
fprintf('Capture: %.0f deg, %.0f rad/s | Exit: %.0f deg\n', ...
    captureAngle*180/pi,captureSpeed,exitAngle*180/pi);

for i = 1:N
    K = candidates(i,1);
    Kp = candidates(i,2);
    Kd = candidates(i,3);
    fprintf('\n[%d/%d] K=%g | Kp=%g | Kd=%g\n', ...
        i,N,K,Kp,Kd);

    try
        % Override parameters for this run only. No model is saved.
        su = swingup;
        su.K_SU = K;
        su.Vmax = Vlimit;
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('swingup',su);
        in = in.setVariable('SU_K',K);
        in = in.setVariable('SU_Kp_arm',Kp);
        in = in.setVariable('SU_Kd_arm',Kd);
        in = in.setVariable('SU_swingVmax',Vlimit);
        in = in.setVariable('SU_Vmax',Vlimit);
        in = in.setVariable('SU_captureAngle',captureAngle);
        in = in.setVariable('SU_captureSpeed',captureSpeed);
        in = in.setVariable('SU_exitAngle',exitAngle);
        in = in.setModelParameter('StopTime',num2str(Tsim));

        simOut = sim(in);
        logs = simOut.logsout;
        [ta,q0] = readSignal(logs,'q0');
        [twa,qd0] = readSignal(logs,'qd0');
        [tq,q1] = readSignal(logs,'q1');
        [tw,qd1] = readSignal(logs,'qd1');
        [tv,Vm] = readSignal(logs,'Vm');
        [tm,mode] = readSignal(logs,'mode');

        e = q1 - bigBenUpright;
        e = atan2(sin(e),cos(e));
        idx = find(mode == 2,1,'first');
        if ~isempty(idx)
            CaptureTime(i) = tm(idx);
        end

        % Earliest time after which the acceptance conditions hold to end.
        SettlingTime(i) = max([ ...
            stableSince(tq,abs(e) <= angleTol), ...
            stableSince(tw,abs(qd1) <= speedTol), ...
            stableSince(tm,mode == 2)]);

        PeakVoltage(i) = max(abs(Vm));
        ArmExcursion(i) = max(abs(q0-q0(1)))*180/pi;
        ArmTravel(i) = sum(abs(diff(q0)))*180/pi;
        PeakArmSpeed(i) = max(abs(qd0));
        PendulumTravel(i) = sum(abs(diff(q1)))*180/pi;
        ControlEffort(i) = trapz(tv,Vm.^2);
        Switchbacks(i) = sum(mode(1:end-1)==2 & mode(2:end)==1);

        tEnd = min([ta(end),twa(end),tq(end),tw(end),tv(end),tm(end)]);
        Success(i) = tEnd >= Tsim-0.01 && ...
            isfinite(CaptureTime(i)) && ...
            SettlingTime(i) <= tEnd-holdTime && ...
            PeakVoltage(i) <= Vlimit+1e-6 && ...
            Switchbacks(i) == 0;

        if Success(i)
            fprintf('PASS | Settling %.3f s | Arm excursion %.1f deg | Arm travel %.1f deg | Pendulum travel %.1f deg\n', ...
                SettlingTime(i),ArmExcursion(i),ArmTravel(i),PendulumTravel(i));
        else
            fprintf('FAIL | Capture %.3f s\n',CaptureTime(i));
        end
    catch ME
        fprintf('SIMULATION ERROR: %s\n',ME.message);
        if i == 1
            error('Baseline simulation errored; fix the model before sweeping.');
        end
    end
end

%% Rank by successful balance, then reduced motion
results = table(candidates(:,1),candidates(:,2),candidates(:,3), ...
    Success,CaptureTime,SettlingTime, ...
    PeakVoltage,ArmExcursion,ArmTravel,PendulumTravel,PeakArmSpeed, ...
    ControlEffort,Switchbacks, ...
    'VariableNames',{'K_SU','Kp_arm','Kd_arm','Success','CaptureTime_s', ...
    'SettlingTime_s','PeakVoltage_V','ArmExcursion_deg','ArmTravel_deg', ...
    'PendulumTravel_deg','PeakArmSpeed_rad_s','VoltageEffort_V2s','Switchbacks'});

baselineResult = results(1,:);
currentResult = results(2,:);
results = sortrows(results, ...
    {'Success','PendulumTravel_deg', ...
     'ArmExcursion_deg','ArmTravel_deg', ...
     'PeakArmSpeed_rad_s','SettlingTime_s', ...
     'VoltageEffort_V2s'}, ...
    {'descend','ascend','ascend','ascend', ...
     'ascend','ascend','ascend'});
fprintf('\n=== ORIGINAL BASELINE ===\n');
disp(baselineResult);
fprintf('\n=== CURRENT ARM-FEEDBACK BASELINE ===\n');
disp(currentResult);
passed = results(results.Success,:);
fprintf('\n=== TOP SUCCESSFUL CANDIDATES (%d/%d passed) ===\n',height(passed),N);
disp(passed(1:min(10,height(passed)),:));

bestK = NaN;
best = passed([],:);
if ~isempty(passed)
    best = passed(1,:);
    bestK = best.K_SU;
    fprintf('\n=== BEST TESTED PARAMETERS ===\n');
    fprintf('SU_K            = %g\n',best.K_SU);
    fprintf('SU_Kp_arm       = %g\n',best.Kp_arm);
    fprintf('SU_Kd_arm       = %g\n',best.Kd_arm);
    fprintf('Arm excursion   = %.2f deg\n',best.ArmExcursion_deg);
    fprintf('Arm travel      = %.2f deg\n',best.ArmTravel_deg);
    fprintf('Pendulum travel = %.2f deg\n',best.PendulumTravel_deg);
    fprintf('Settling time   = %.3f s\n',best.SettlingTime_s);
    fprintf('Peak arm speed  = %.2f rad/s\n',best.PeakArmSpeed_rad_s);
    if baselineResult.Success && baselineResult.ArmExcursion_deg > 0
        reduction = 100*(1-best.ArmExcursion_deg/baselineResult.ArmExcursion_deg);
        fprintf('Arm excursion reduction vs baseline = %.2f %%\n',reduction);
    end
else
    fprintf('\nNo successful candidate found. Inspect results and baseline.\n');
end

%% Local functions
function [t,y] = readSignal(logs,name)
    signal = logs.getElement(name);
    t = signal.Values.Time(:);
    y = squeeze(signal.Values.Data);
    y = y(:);
    assert(~isempty(t) && numel(t)==numel(y) && ...
        isreal(y) && all(isfinite(t)) && all(isfinite(y)), ...
        'Invalid scalar signal: %s',name);
end

function ts = stableSince(t,condition)
    idx = find(~condition,1,'last');
    if isempty(idx)
        ts = t(1);
    elseif idx == numel(t)
        ts = inf;
    else
        ts = t(idx+1);
    end
end
