% Run from the repository root in a fresh MATLAB session.
start_bigben
disp(which('BigBen_Plant'))
for name={'Direct_Arm.STL','Direct_Base.STL','Pendulum_Link.STL'}
 meshFile=which(name{1});disp(meshFile);assert(startsWith(meshFile,bigBenRoot))
end
assert(abs(bigBenUpright)<1e-9)
assert(isequal(fit,bigBenData.plantEvidence.fit))
assert(abs(SU_Etarget-2*fit.m1*fit.g*fit.l1)<1e-12)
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
% The URDF defines the visible geometry. Check the identified dynamics
% independently from the mass matrix and the near-zero friction slopes.
M = [fit.J0+fit.m1*fit.L0^2+fit.J1a, fit.m1*fit.L0*fit.l1;
     fit.m1*fit.L0*fit.l1, fit.J1r+fit.m1*fit.l1^2];
D0 = fit.b0+fit.Fc0/fit.eps0+fit.Kt*fit.Ke/fit.Rm;
D1 = fit.b1+fit.Fc1/fit.eps1;
AB = [0 1 0 0 0; zeros(1,5); 0 0 0 1 0; zeros(1,5)];
AB([2 4],:) = M \ [0 -D0 0 0 fit.Kt/fit.Rm; 0 0 fit.m1*fit.g*fit.l1 -D1 0];
err = max(abs(AB-[A B]),[],'all');
fprintf('Identified linearization max difference %.6g\n',err)
assert(all(abs(AB-[A B]) < 1e-7 + 1e-6*abs(AB),'all'))

% The zero-voltage selector bypasses friction compensation even in motion.
in=in.setVariable('bigBenReleaseDeg',5);
in=in.setModelParameter('StopTime','0.3');
out=sim(in);
assert(max(abs(out.logsout.get('Voltage').Values.Data))<1e-10)
assert(max(abs(out.logsout.get('qd1').Values.Data))>0.01)
assert(max(abs(out.logsout.get('qd0').Values.Data))>1e-6)
disp('Moving zero-voltage test passed.')

% Standalone energy mode should move the arm, with no automatic capture.
in=Simulink.SimulationInput('BigBen_Hybrid');
in=in.setVariable('bigBenReleaseDeg',175);
in=in.setBlockParameter('BigBen_Hybrid/Controller','Value','5');
in=in.setModelParameter('StopTime','1','ReturnWorkspaceOutputs','on');
out=sim(in);
peak=max(abs(out.logsout.get('Vm').Values.Data));
assert(peak>0 && peak<=12.00001 && abs(out.tout(end)-1)<1e-6)
disp('Standalone swing-up smoke test passed.')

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

