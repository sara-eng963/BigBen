%% BigBen - Joint swing-up and stabilization-controller optimization
% Run after start_bigben and design_simscape_swingup.
% Select mode 6. V_stab must be fed by a one-based three-input switch
% controlled by SU_stabController (1=PID, 2=Pole Placement, 3=LQR).
mdl = 'BigBen_Hybrid';
load_system(mdl);

%% Search settings
K_values  = -[250 400 500 750 1000];
Kp_values = [0 0.1 0.25 0.5];
Kd_values = [0 0.025 0.05 0.1];
controllerIDs = [1 2 3];
controllerNames = ["PID"; "Pole Placement"; "LQR"];

% Fixed limits and switching conditions for every run.
Vlimit = 12;
captureAngle = 15*pi/180;
captureSpeed = 7;
exitAngle = 25*pi/180;

Tsim = 20;
angleTol = 5*pi/180;
speedTol = 1;
holdTime = 2;

% Cartesian grid; start with the known successful LQR configuration.
[Kg,Pg,Dg,Cg] = ndgrid(K_values,Kp_values,Kd_values,controllerIDs);
candidates = [Kg(:),Pg(:),Dg(:),Cg(:)];
reference = [-400 0 0.1 3];
isReference = all(candidates == reference,2);
candidates = [candidates(isReference,:); candidates(~isReference,:)];
Controller = controllerNames(candidates(:,4));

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
PeakPendulumSpeed = nan(N,1);
Status = repmat("NOT_RUN",N,1);

%% Run parameter sweep
fprintf('\n=== JOINT SWING-UP AND CONTROLLER OPTIMIZATION ===\n');
fprintf('Cases: %d | Swing-up and stabilization limits: +/-%.1f V\n',N,Vlimit);
fprintf('Capture: %.0f deg, %.0f rad/s | Exit: %.0f deg\n', ...
    captureAngle*180/pi,captureSpeed,exitAngle*180/pi);

for i = 1:N
    K = candidates(i,1);
    Kp = candidates(i,2);
    Kd = candidates(i,3);
    controllerID = candidates(i,4);
    fprintf('\n[%d/%d] %s | K=%g | Kp=%g | Kd=%g\n', ...
        i,N,char(Controller(i)),K,Kp,Kd);

    try
        % Override parameters for this run only. No model is saved.
        su = swingup;
        su.K_SU = K;
        su.Vmax = Vlimit;
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('swingup',su);
        in = in.setVariable('SU_stabController',controllerID);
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
        PeakPendulumSpeed(i) = max(abs(qd1));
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
            Status(i) = "PASS";
            fprintf('PASS | Settling %.3f s | Arm excursion %.1f deg | Arm travel %.1f deg | Pendulum travel %.1f deg\n', ...
                SettlingTime(i),ArmExcursion(i),ArmTravel(i),PendulumTravel(i));
        else
            if ~isfinite(CaptureTime(i))
                Status(i) = "NO_CAPTURE";
            elseif Switchbacks(i) > 0
                Status(i) = "LOST_BALANCE";
            else
                Status(i) = "FAILED_ACCEPTANCE";
            end
            fprintf('FAIL | %s | Capture %.3f s | Switchbacks %g\n', ...
                char(Status(i)),CaptureTime(i),Switchbacks(i));
        end
        if i == 1 && ~Success(i)
            warning('Known LQR reference did not pass; verify selector wiring and model settings.');
        end
    catch ME
        Success(i) = false;
        Status(i) = "SIM_ERROR";
        fprintf('SIMULATION ERROR: %s\n',ME.message);
        if i == 1
            error('Reference simulation errored; fix the model before sweeping.');
        end
    end
end

%% Rank by successful balance, then reduced motion
results = table(Controller,candidates(:,4),candidates(:,1),candidates(:,2),candidates(:,3), ...
    Success,Status,CaptureTime,SettlingTime,PeakVoltage,ArmExcursion,ArmTravel, ...
    PendulumTravel,PeakArmSpeed,PeakPendulumSpeed,ControlEffort,Switchbacks, ...
    'VariableNames',{'Controller','ControllerID','K_SU','Kp_arm','Kd_arm', ...
    'Success','Status','CaptureTime_s','SettlingTime_s','PeakVoltage_V', ...
    'ArmExcursion_deg','ArmTravel_deg','PendulumTravel_deg', ...
    'PeakArmSpeed_rad_s','PeakPendulumSpeed_rad_s','VoltageEffort_V2s','Switchbacks'});

referenceResult = results(1,:);
results = sortrows(results, ...
    {'Success','PendulumTravel_deg','ArmExcursion_deg','ArmTravel_deg', ...
    'PeakArmSpeed_rad_s','SettlingTime_s','VoltageEffort_V2s'}, ...
    {'descend','ascend','ascend','ascend','ascend','ascend','ascend'});
passed = results(results.Success,:);

fprintf('\n=== KNOWN LQR REFERENCE ===\n');
disp(referenceResult);

bestByController = passed([],:);
summary = table(controllerNames(controllerIDs(:)),zeros(numel(controllerIDs),1), ...
    zeros(numel(controllerIDs),1),zeros(numel(controllerIDs),1), ...
    zeros(numel(controllerIDs),1),zeros(numel(controllerIDs),1), ...
    'VariableNames',{'Controller','Tested','Passed','NoCapture','LostBalance','SimulationErrors'});

for j = 1:numel(controllerIDs)
    mask = results.ControllerID == controllerIDs(j);
    group = results(mask,:);
    successful = group(group.Success,:);
    summary.Tested(j) = height(group);
    summary.Passed(j) = height(successful);
    summary.NoCapture(j) = sum(group.Status == "NO_CAPTURE");
    summary.LostBalance(j) = sum(group.Status == "LOST_BALANCE");
    summary.SimulationErrors(j) = sum(group.Status == "SIM_ERROR");
    fprintf('\n=== %s: %d/%d PASSED ===\n', ...
        char(summary.Controller(j)),height(successful),height(group));
    if ~isempty(successful)
        bestByController = [bestByController; successful(1,:)]; %#ok<AGROW>
        disp(successful(1:min(5,height(successful)),:));
    else
        fprintf('No successful tested configuration.\n');
    end
end

fprintf('\n=== CONTROLLER SUMMARY ===\n');
disp(summary);
fprintf('\n=== BEST PER CONTROLLER ===\n');
disp(bestByController);

best = passed([],:);
if ~isempty(passed)
    best = passed(1,:);
    fprintf('\n=== BEST OVERALL TESTED CONFIGURATION ===\n');
    disp(best);
else
    fprintf('\nNo successful tested configuration.\n');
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
