function info=CBF_ARPI_RUNTIME_WARMUP(C,mass)
% Run the REAL numerical call paths on disposable synthetic data BEFORE flight.
% No actual obstacle, future reference, true mass or session is read/retained.
% This is latency mitigation/diagnostic, NOT admission of the real state.
info=struct('admission',false,'emptyStep',false,'planeStep',false,'escape',false,'input',false,'elapsedMs',NaN);
tt=tic;
% Check the configured INITIAL uncertainty interval, not just a point mass.
% The true flight evidence/state are not known at Init; a failed synthetic
% check is diagnostic, never a license to use a narrower flight interval.
info.configuredInterval=[];info.configuredIntervalAdmitted=false;
try
 ev=struct('kind','bounded_mass','time',0,'estimate',mass,'errorBound',C.massError);
 I0=CBF_ARPI_INITIAL_MASS(C.design,C.settings.massRate,0,ev);
 if ~isempty(C.settings.massOperatingRange)
  R=C.settings.massOperatingRange(:);I0=[max(I0(1),R(1));min(I0(2),R(2))];
 end
 info.configuredInterval=I0;
 ground=max(cellfun(@(b)b.D.ground,C.banks));p=[0;0;max(1,ground+1)];
 x=[1;0;0;0;zeros(3,1);p;zeros(3,1);0;0;-1;zeros(3,1)];
 u=[(C.design.m+mean(I0))*C.design.g;0;0;0];
 if I0(1)<=I0(2)
  [A0,~,~]=CBF_ARPI_ADMIT_PREPARED(C,I0,x,0,u,false);
  info.configuredIntervalAdmitted=~isempty(A0);
 end
 fprintf('[ARPI Admission Preflight] configured estimate=%.9g interval=[%.9g, %.9g] synthetic hover admitted=%d\n',mass,I0(1),I0(2),info.configuredIntervalAdmitted);
 if ~info.configuredIntervalAdmitted,warning('CBFARPI:AdmissionPreflight','Configured uncertainty interval did not admit synthetic hover. Check mass range and error assumptions before flight.');end
catch ME
 warning('CBFARPI:AdmissionPreflight','Configured uncertainty preflight incomplete: %s',ME.message);
end
try
 I=[];
 if info.configuredIntervalAdmitted,I=info.configuredInterval;end
 for k=1:numel(C.banks)
  if ~isempty(I),break;end
  B=C.banks{k};
  ms=[mass,mean(B.band)];
  for j=1:numel(B.Q),ms(end+1)=mean(B.Q{j}.interval);end %#ok<AGROW>
  for m=ms
   J=[m;m];
   if CBF_ARPI_FLIGHT_HORIZON(B,J)>=C.minTicks&&~isempty(CBF_ARPI_FLIGHT_CELL(B,J))
    I=J;break;
   end
  end
  if ~isempty(I),break;end
 end
 if isempty(I),fprintf('[ARPI Warmup] no synthetic admissible mass; skipped.\n');info.elapsedMs=1000*toc(tt);return;end
 ground=max(cellfun(@(b)b.D.ground,C.banks));p=[0;0;max(1,ground+1)];
 x=[1;0;0;0;zeros(3,1);p;zeros(3,1);0;0;-1;zeros(3,1)];
 u=[(C.design.m+mean(I))*C.design.g;0;0;0];
 [A,~]=CBF_ARPI_ADMIT_PREPARED(C,I,x,0,u,false);info.admission=~isempty(A);
 if isempty(A),info.elapsedMs=1000*toc(tt);return;end
 D=A.B.D;Y=zeros(28,1);Y(1:3)=p;
 directMass=[];if isfield(C,'massSource')&&strcmp(C.massSource,'SIM_TRUTH'),directMass=mean(I);end
 P=[];if C.mode==2,P=CBF_ARPI_HLC_COST(x,Y,mean(I),C.design,C.F1,C.F2,C.F4);end
 O=struct('ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'sensorCenter',p+[0;0;D.L]);
 for j=1:3
  [~,~,r]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(A.S,A.B,x,u,u,Y,O,C.mode,P,[],[],0,directMass);
  info.emptyStep=info.emptyStep||r.ok;
 end
 % Synthetic current-snapshot shapes; intentionally NOT the actual scene.
 % Warm full first-detection path, including eig, intent hull and plane gate.
 O.ids=[1;2];R=D.sensor_radius;rr=max(1e-6,min(.05,R*.01));
 O.c=O.sensorCenter+[0,-.2*R;.82*R,.75*R;0,0];
 O.Q=repmat(rr^2*eye(3),1,1,2);
 Y(2)=p(2)+max(1,2*R);Y(5:7)=[0;1;0];
 for j=1:3
  [~,next,r]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(A.S,A.B,x,u,u,Y,O,C.mode,P,[],[],0,directMass);
  info.planeStep=info.planeStep||r.ok;
  if r.ok
   % Exercise a synthetic stalled passage and its active update.
   opt=C.escapeOptions;opt.dwellSeconds=D.H;
   [~,G,~,di]=CBF_ARPI_LOCAL_ESCAPE(next,D,Y,Y,p,zeros(3,1),[],opt);
   if di.active
    [~,~,~,di2]=CBF_ARPI_LOCAL_ESCAPE(next,D,Y,Y,p,zeros(3,1),G,opt);
    info.escape=info.escape||di2.active;
   end
  end
 end
 B=A.B;B.currentMass=mean(I);cellId=A.S.cell;c=B.C{cellId};
 raw=u;raw(1)=c.hi(1);raw(2:4)=c.hi(2:4);
 for j=1:3
  [~,~,ok]=CBF_ARPI_FLIGHT_INPUT(B,cellId,zeros(16,1),zeros(3,1),raw,u,C.mode,P);
  info.input=info.input||ok;
 end
catch ME
 % An unavailable synthetic test does not alter real admission or safety.
 warning('CBFARPI:Warmup','Synthetic warmup incomplete: %s',ME.message);
end
info.elapsedMs=1000*toc(tt);
fprintf('[ARPI Warmup] admission=%d empty=%d planes=%d escape=%d input=%d (%.3f ms before flight)\n', ...
 info.admission,info.emptyStep,info.planeStep,info.escape,info.input,info.elapsedMs);
end
