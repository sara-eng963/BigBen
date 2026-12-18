% Run from the repository root in a fresh MATLAB session.
start_bigben
disp(which('BigBen_Plant'))
for name={'Direct_Arm.STL','Direct_Base.STL','Pendulum_Link.STL'}
 path=which(name{1});disp(path);assert(startsWith(path,bigBenRoot))
end
assert(abs(bigBenUpright)<1e-9)
assert(abs(SU_Etarget-0.022428703)<1e-8)
mdl='BigBen_Controller_Test';load_system(mdl);
in=Simulink.SimulationInput(mdl);
in=in.setVariable('bigBenReleaseDeg',0);
in=in.setBlockParameter([mdl '/Controller'],'Value','4');
in=in.setModelParameter('StopTime','0.05','ReturnWorkspaceOutputs','on');
out=sim(in); fields={'q0','qd0','q1','qd1'};
for i=1:4
 ts=out.logsout.get(fields{i}).Values;
 x0(i,1)=ts.Data(1); dx(i,1)=(ts.Data(end)-ts.Data(1))/(ts.Time(end)-ts.Time(1));
 dr(i,1)=max(abs(ts.Data-ts.Data(1)));
end
assert(max(abs(out.logsout.get('Voltage').Values.Data))<1e-10)
disp('Observed initial state, mean derivative over 50 ms and peak drift');disp([x0 dx dr])
assert(max(abs(x0))<1e-9 && max(abs(dx))<1e-8)
disp('EQUILIBRIUM VERIFIED')
robot=importrobot(fullfile(bigBenRoot,'URDF','BigBen','urdf','BigBen.urdf'),'MeshPath',fullfile(bigBenRoot,'URDF'));
robot.DataFormat='column';robot.Gravity=[0 0 -9.80665];
M=massMatrix(robot,[0;0]);disp('URDF mass matrix');disp(M)
F=@(q,v,u) forwardDynamics(robot,q,v,[(u-motor.Ke*v(1))*motor.Kt/motor.Rm;0]);
h=0.001;z=zeros(2,1);
A2=[0 1 0 0;0 0 0 0;0 0 0 1;0 0 0 0];
for i=1:4
 d=zeros(4,1);d(i)=h;q=d([1 3]);v=d([2 4]);
 A2([2 4],i)=(F(q,v,0)-F(-q,-v,0))/(2*h);
end
B2=zeros(4,1); B2([2 4])=F(z,z,1)-F(z,z,0);
disp('Direct URDF A and B');disp([A2 B2])
fprintf('Maximum difference from Simscape %g\n',max(abs([A2-A B2-B]),[],'all'))
assert(max(abs([A2-A B2-B]),[],'all')<1e-8)
disp('URDF VERIFIED')

% Balance and Stateflow swing-up with both release signs.
for hybrid=[false true]
 if hybrid
   mdl='BigBen_Hybrid';a0=175;vname='Vm';stop=20;
   load_system(mdl)
   assert(strcmp(get_param([mdl '/From29'],'GotoTag'),'V_pole'))
   assert(strcmp(get_param([mdl '/From7'],'GotoTag'),'q1_corrected'))
 else
   mdl='BigBen_Controller_Test';a0=5;vname='Voltage';stop=10;
   load_system(mdl)
 end
 for c=[3 2 1]
  for angle=[a0 -a0]
   in=Simulink.SimulationInput(mdl);
   in=in.setVariable('bigBenReleaseDeg',angle);
   if hybrid
     in=in.setVariable('SU_stabController',c);
     assert(strcmp(get_param([mdl '/Controller'],'Value'),'6'))
   else
     in=in.setBlockParameter([mdl '/Controller'],'Value',num2str(c));
   end
   in=in.setModelParameter('StopTime',num2str(stop),'ReturnWorkspaceOutputs','on');
   out=sim(in); logs=out.logsout;
   p=logs.get('q1').Values; q=rad2deg(atan2(sin(p.Data),cos(p.Data)));
   r=logs.get('qd1').Values; a=rad2deg(logs.get('q0').Values.Data);
   peak=max(abs(logs.get(vname).Values.Data));last2=max(abs(q(p.Time>=stop-2)));speed=max(abs(r.Data(r.Time>=stop-2)));
   holdOK=true;capture=NaN;
   if hybrid
     mode=logs.get('mode').Values;
     holdOK=mode.Data(end)==2 && ~any(diff(double(mode.Data))<0);
     capture=min([inf;mode.Time(mode.Data==2)]);
   end
   ok=abs(q(1)-angle)<1e-5 && abs(out.tout(end)-stop)<1e-6 && last2<5 && speed<1 && peak<12.00001 && holdOK && abs(a(end))<1;
   fprintf('TEST %s c%d %+d deg pass=%d capture=%.4f last2deg=%.5g last2radps=%.5g peakArm=%.3f endArm=%.4g peakV=%.5g\n',mdl,c,angle,ok,capture,last2,speed,max(abs(a)),a(end),peak)
   assert(ok,'Failed %s controller %d at %+d degrees',mdl,c,angle)
  end
 end
end
disp('All 12 controller cases passed.')
