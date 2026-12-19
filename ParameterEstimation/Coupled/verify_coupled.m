function verify_coupled()
% Baseline checks only. No parameters are optimized.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
p = bigben_coupled_parameters();
angles = linspace(-pi,pi,721);
determinants = zeros(size(angles));
for k = 1:numel(angles)
    s = sin(angles(k)); c = cos(angles(k));
    A = p.J0+p.m1*p.L0^2+(p.m1*p.l1^2+p.J1t)*s^2+p.J1a*c^2;
    B = p.m1*p.L0*p.l1;
    D = p.J1r+p.m1*p.l1^2;
    determinants(k) = A*D-(B*c)^2;
end
assert(all(determinants>0),'Mass matrix is not positive definite.');
args = {p.J0,p.b0,p.Fc0,p.Rm,p.Kt,p.Ke,p.m1,p.L0,p.l1, ...
        p.g,p.J1r,p.J1t,p.J1a,p.b1,p.Fc1,p.eps0,p.eps1};
for angle = [0 pi]
    [a0,a1] = coupled_dynamics(0,angle,0,0,args{:});
    assert(max(abs([a0 a1]))<1e-10,'Static equilibrium failed.');
end
[~,above] = coupled_dynamics(0,pi+0.01,0,0,args{:});
[~,below] = coupled_dynamics(0,pi-0.01,0,0,args{:});
assert(above<0 && below>0,'Gravity direction failed.');
[a0,a1] = coupled_dynamics(3,pi,0,0,args{:});
assert(a0>0 && a1>0,'Powered coupling direction failed.');
[coast0,coast1] = coupled_dynamics(0,pi,0,0,args{:});
assert(max(abs([coast0 coast1]))<1e-10,'Coasting assumption failed.');

data = load_bigben_coupled_data();
assert(numel(fieldnames(data))==7,'Expected seven experiments.');
prepare_experiments;
load_system(fullfile(folder,'BigBen_Coupled_ID.slx'));
ws = get_param('BigBen_Coupled_ID','ModelWorkspace');
names = fieldnames(p);
for k = 1:numel(names)
    assert(hasVariable(ws,names{k}),'Missing model workspace parameter.');
end
assert(strcmp(get_param('BigBen_Coupled_ID/theta1','InitialCondition'),'pi'));
set_param('BigBen_Coupled_ID','SimulationCommand','Update');
trial = data.test_3V;
in = Simulink.SimulationInput('BigBen_Coupled_ID');
in = in.setExternalInput(trial.input);
out = sim(in);
y = out.yout;
signals = {'arm_position','arm_velocity','pendulum_position','pendulum_velocity'};
figure('Visible','off','Color','w');
for k = 1:4
    subplot(2,2,k);
    measured = trial.(signals{k});
    simulated = y.getElement(k).Values;
    assert(all(isfinite(simulated.Data)),'Nonfinite simulation output.');
    plot(measured.Time,measured.Data,'k',simulated.Time,simulated.Data,'b');
    title(strrep(signals{k},'_',' '));
    xlabel('Time (s)');
    if any(k==[1 3]), ylabel('rad'); else, ylabel('rad/s'); end
    legend('Measured','Initial model'); grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
end
saveas(gcf,fullfile(folder,'baseline_3V.png'));
close(gcf);
fprintf('Baseline checks and +3 V simulation passed. Minimum det(M): %.3g\n', ...
    min(determinants));
close_system('BigBen_Coupled_ID',0);
end
