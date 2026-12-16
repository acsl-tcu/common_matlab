function report=CBF_REAL_JOINT_SD_PREDEPLOY_SLACK_FOCUSED(logFile,massInterval,duration,compareCOM,rebuildMex)
% Same focused test; continuous steering slack objective; hard gate unchanged.
% No old terminal bank, repeated baselines,
% long prediction, or repeated saving of the large report.
% Default: A/D1 x two mass endpoints, 32 s, direct part coordinates.
% Optional compareCOM=true runs the same four cases with the common coordinate.
if nargin<2||isempty(massInterval),massInterval=[.1;.2];end
if nargin<3||isempty(duration),duration=32;end
if nargin<4||isempty(compareCOM),compareCOM=false;end
if nargin<5||isempty(rebuildMex),rebuildMex=false;end
m=massInterval(:);assert(numel(m)==2&&all(isfinite(m)&m>0)&&m(1)<=m(2));
validateattributes(duration,{'numeric'},{'scalar','finite','positive'});
assert(isscalar(compareCOM)&&isscalar(rebuildMex));
e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
folder=fileparts(mfilename('fullpath'));old=path;cleanup=onCleanup(@()path(old)); %#ok<NASGU>
root=folder;while ~isfolder(fullfile(root,'controller')),n=fileparts(root);assert(~strcmp(root,n),'Project root not found');root=n;end
refRoot=fullfile(root,'reference','WAYPOINT_REFERENCE');sens=fullfile(refRoot,'REFERENCE_OBSTACLE_AVOIDANCE');
addpath(folder,fullfile(folder,'GENERATED'),fullfile(root,'assets'),fullfile(root,'model','substance'), ...
 fullfile(root,'controller','HLC_CBF_CONTROLLER'),fullfile(root,'controller','HLC_CBF_CONTROLLER','CBF_REAL'), ...
 fullfile(folder,'..','..','COMMON'),fullfile(refRoot,'CBF_TRAJECTORY_CORRECTION','COMMON'),sens,fullfile(sens,'SIMULATED_SENSOR'),fullfile(refRoot,'routes'),refRoot,'-begin');
addpath(genpath(fullfile(root,'TRIGGER_LIGHT','TESTS','REFERENCE_DRONE_OBSTACLES','DRONE_OBSTACLES')),'-begin');
report=struct('build',[],'runs',{{}},'summary',table(),'errors',{{}},'errorBounds',e,'massInterval',m, ...
 'onlineApplied',false,'globalRobustCBFCertified',false,'wallClockCertified',false,'roundoffCertified',false, ...
 'deterministicEKFErrorCertified',false,'recursiveFeasibilityCertified',false);
report.traceColumns={'time','selectMs','trajectoryMs','sensorMs','nominalHlcMs','totalMs','hold','certificateScore','initial','physicalSample','fixtureEndpointGap','baseEndpointError','issuedEndpointError','modifiedClipped','jetChanged','observedParts','everDetected','rawSaturated','candidateEvaluations','rawCertificateScore','rawInitial','rawHold','altitudeError','initialPointRefinements','guideActive','guideReturnGate','massLower','massUpper','massNominal','massUpdates','massEstimatorMs','minEndpoint','minCommonPsi1','outwardRows','higherJetsEvaluated','secondOrderRows','steeringPreferred','commonFeasibleCandidates','commonOnlyRows','steeringScore','steeringPenalty','combinedCost'};
report.massScope='Constant unknown mass, causal 20-hold interval intersection using estimated vertical velocity and executed ZOH input; original nominal until first update, then midpoint for nominal HLC and D1, whole interval for gate. No actual EKF or deterministic EKF proof.';
report.scope='Body/cable/ground second-order whole-hold certificate unchanged. All obstacle rows require physical h>=0 and psi1=hdot+2*h>=0 over the whole ZOH, irrespective of velocity sign. High-order deficit is a continuous steering penalty; valid higher-order certificates may tighten the same h and psi1 bounds. Same candidate budget. Failure-only all-input necessary-condition audit. Conditional forward safety, not a recursive feasibility or global target arrival proof. Current sensor only; constant-mass interval and synthetic bounded state errors, not EKF. Existing causal trajectory guide before HLC/CBF.';
outdir=fullfile(folder,'CBF_PREDEPLOY_SLACK_FOCUSED_RESULTS');if ~isfolder(outdir),mkdir(outdir);end
coef=false;files={'results.mat'};
try
 if rebuildMex,report.build=generate_CBF_REAL_JOINT_SAMPLED_DATA(true,false,true);end
 verifyManifest(folder,'CBF_D1_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS');coef=true;
catch ME
 report.errors{end+1}=['D1 MEX not reused; MATLAB coefficients: ' ME.message];
end
report.coefficientMexReused=coef;
try
 S=load(logFile,'log');L=S.log.Data;assert(isfield(S.log,'fExp')&&~S.log.fExp,'CBFFocused:Simulation','Simulation log required.');
 R=L.agent(1).controller.result;t=L.t(:);plant=L.agent(1).plant.result;
 start=9.625;k0=sample(t,start);rr=entry(R,k0);ctx=rr.cbf.candidateCertificate;C=ctx.C;C.offlineCoefficientMex=coef;H=C.H;
 assert(isequal(L.phase(k0),L.phase(k0-1))&&abs(t(k0)-t(k0-1)-H)<1e-7,'CBFFocused:Time','Initial truth alignment failed.');
 tr=entry(plant,k0-1);x0=true19(tr.state);prev=entry(R,k0-1);u0=prev.input(:);
 clear S L R plant rr tr prev
 p=C.p;D=struct('p',p,'H',H,'massInterval',m,'errorBounds',e,'J',p.J(:), ...
  'parts',C.parts,'mu',p.m*p.L,'eta',1./(p.m+m),'referenceOffset',p.m*p.L/(p.m+p.ml));
 Dbase=D;
 route=gen_wp_straight('speed',.5);assert(route.order==6,'CBFFocused:Route','Original sixth-order generator required.');
 report.initialState=x0;report.initialTime=start;report.duration=duration;report.routePoints=route.pointsXYZ;
 report.rowOrder='body angle, cable angle, 3 ground parts, 3 rows per currently observed obstacle. certificateScore uses second-order HOCBF margins for body/cable/ground and whole-hold common psi1 for obstacles. steeringScore is the previous mixed high-order preference, NOT a hard safety condition. commonOnlyRows counts obstacle rows certified without that preference.';
 world=DRONE_OBSTACLES('scene_cylinders_high_side','single_ellipsoid','ground_z0');
 assert(numel(world.parts)==8&&isempty(world.dynamicIndices));
 allO=CBF_REAL_JOINT_SD_FILTER('observed_scene',world); % independent audit only
 scfg=ra_sim_sensor_config(10);
 g=C.gain;pnom=ctx.physicalParameters(:);par=struct('dt',H,'F1',g{1},'F2',g{2},'F3',g{2},'F4',g{3});obj=HLC_SUSPENDED_LOAD_CBF_REAL([],par,0);
 geom=struct('fullCableEllipsoid',true,'droneRadius',p.rQ,'loadRadius',p.rL,'cableRadius',p.rC,'safetyMargin',p.clear);
 hcfg=struct('param',par,'cbfConfig',struct('trajectoryGeometryProvider','COMMON_JOINT_ZOH','jointZoh',struct('geometryOptions',geom)));agent=struct('parameter',struct('cableL',p.L));
 nHolds=round(duration/H);assert(nHolds>=1&&abs(nHolds*H-duration)<1e-8);
 lo=[p.Tmin;-p.tauMax(:)];hi=[p.Tmax;p.tauMax(:)];rows=struct([]);
 % One artificial, geometry-active call for each enabled coordinate; not a
 % bank build or a repeated Monte Carlo regression. Time excluded from flight.
 wp=[1;0;0;0;zeros(3,1);0;0;3;0;.5;0;0;0;-1;zeros(3,1)];
 u=[(p.m+mean(m))*p.g;zeros(3,1)];
 warmO=struct('p',[0;3;3],'Q',.2^2*eye(3),'amin',.2);
 modes=true;if compareCOM,modes=[true false];end
 warmRank=@(U,c,l,h)sum(((U-c)./((h-l)/2)).^2,1);
 report.warmup=cell(1,numel(modes));
 for k=1:numel(modes)
  wc=tic;W=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF_SLACK(D,wp,warmO,u,u,warmRank,modes(k));
  report.warmup{k}=struct('safe',W.safe,'ms',1000*toc(wc));
 end
 for partMode=modes
  for mode=[1 4]
   for mass=unique(m(:).')
    D=Dbase;M=CBF_REAL_JOINT_SD_MASS_INTERVAL('init',D,[],[],[]);pnomTrial=pnom;
    x=x0;up=u0;everSeen=false;firstSeen=NaN;firstModify=NaN;firstGuide=NaN;previousHadObs=false;
    [scene,~]=ra_sim_sensor_detect(world,x(8:10)-p.L*x(14:16),scfg);
    [opts,st,blend]=CBF_TRAJ_MOTION_CORRECTION('init',agent,hcfg,H,scene,'','PROGRESS_RETURN');
    packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3),'returnEligible',false,'status','FIRST_FLIGHT_CYCLE');
    params=zeros(1,21);params([1 6 7 8 9 20 21])=pnom(1:7);params(20)=mass;
    X=nan(19,nHolds+1);X(:,1)=x;U=nan(4,nHolds);Raw=U;J=nan(28,nHolds);baseJets=J;
    trace=nan(nHolds,42);failure=[];done=0;stop='COMPLETE';guideAccepted=0;guideErrors={};
    for j=1:nHolds
     tick=tic;ti=start+(j-1)*H;selectMs=0;trajMs=0;sensorMs=NaN;hlcMs=NaN;estMs=0;O=[];local=[];
     try
      sc=tic;[scene,~]=ra_sim_sensor_detect(world,x(8:10)-p.L*x(14:16),scfg);
      O=CBF_REAL_JOINT_SD_FILTER('observed_scene',scene);parts=guideParts(scene.parts);
      if ~isempty(O)&&~everSeen,firstSeen=ti;everSeen=true;end
      sensorMs=1000*toc(sc);xhat=boundedPerturb(D,x,j);
      mt=tic;M=CBF_REAL_JOINT_SD_MASS_INTERVAL('observe',D,M,xhat,[]);
      D.massInterval=M.massInterval;D.eta=1./(p.m+D.massInterval);
      D.p.ml=min(D.massInterval(2),max(D.massInterval(1),pnom(6)));
      if M.updates>0,D.p.ml=mean(D.massInterval);end
      pnomTrial(6)=D.p.ml;
      estMs=1000*toc(mt);
      trace(j,27:31)=[D.massInterval(:).' D.p.ml M.updates estMs];
      assert(min([mass-D.massInterval(1),D.massInterval(2)-mass])>=-1e-10,'CBFMass:TruthAudit','Trial mass excluded by estimated interval.');
      before=route.evaluate(ti-9.6);before(3)=before(3)-p.L;before=before(:);baseJets(:,j)=before;
      % Match the real motion-reference pipeline: the previous applied
      % physical event changes this tick's reference BEFORE HLC and CBF.
      % The reference is not a physical input; the final input still must
      % pass exactly the same joint safety gate.
      proposal=before;guideChanged=false;ev=struct('active',false,'returnGate',false,'same204',false);
      if everSeen&&packet.valid&&(previousHadObs||st.mode~=0)
       ck=tic;
       try
        evt=CBF_TRAJ_PHYSICAL_EVENT(packet);
        ev.active=evt.active&&previousHadObs;
        ev.returnGate=evt.returnGate&&~ev.active;
        [trial,proposal]=CBF_TRAJ_MOTION_CORRECTION('step',st,ev,xhat(8:10),xhat(11:13),xhat(8:10)-p.L*xhat(14:16),before,parts,blend,opts);
        checkJetShape(before,proposal,H,true);
        guideChanged=~isequaln(proposal,before);st=trial;
       catch ME
        stop=['GUIDE_ERROR:' ME.identifier];
        failure=struct('time',ti,'state',xhat,'error',getReport(ME,'extended','hyperlinks','off'));
        guideErrors{end+1}=failure; %#ok<AGROW>
        trace(j,1:6)=[ti selectMs 1000*toc(ck) sensorMs hlcMs 1000*toc(tick)];
        break;
       end
       trajMs=1000*toc(ck);
      end
      hc=tic;[raw,xd]=nominalHLC(obj,xhat,proposal(:),pnomTrial,par);hlcMs=1000*toc(hc);Raw(:,j)=raw;J(:,j)=xd;issuedRaw=raw;
      clipped=min(hi,max(lo,raw));ranker=makeRanker(D,xhat,raw,up,mode,xd,C);
      ck=tic;local=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF_SLACK(D,xhat,O,raw,up,ranker,partMode);selectMs=1000*toc(ck);
      if ~local.safe
       stop='NO_CERTIFIED_INPUT';failure=struct('time',ti,'state',xhat,'raw',raw,'previous',up,'observed',O,'local',local,'baseJet',before,'issuedJet',xd,'guideEvent',ev);
       trace(j,[1:6 16:22 24:26])=[ti selectMs trajMs sensorMs hlcMs 1000*toc(tick) numel(O) everSeen any(raw<lo|raw>hi) local.evaluations min(local.rawResult.successorRows) min(local.rawResult.initialRows) min(local.rawResult.holdRows) local.result.initialPointRefinements ev.active ev.returnGate];
       trace(j,37:42)=[local.result.guidePreferred local.commonFeasibleCandidates nnz(local.result.commonOnlyRows) local.result.guideScore local.steeringPenalty local.combinedCost];
       % Offline failure diagnostic only: not included in flight timing,
       % does not choose an input or affect the hard gate.
       failure.inputBoxAudit=loadConflictAudit(D,xhat,O);
       break;
      end
      % The selected candidate already passed the same exact gate. No
      % duplicate identical gate execution or per-cycle large struct logging.
      V=local.result;u=V.candidateInput;assert(V.conditionalCandidateSafe&&all(u>=lo&u<=hi));
      auditD=D;auditD.planes=V.planes;ix=(1:numel(V.planes))';auditD.schedules=[ix,ix];
      assert(min(measurementSlack(D,x,xhat))>=-1e-10,'CBFFocused:Measurement','Trial error exceeds bound.');
      checkJetShape(before,J(:,j),H,false);U(:,j)=u;
      mt=tic;Mnext=CBF_REAL_JOINT_SD_MASS_INTERVAL('commit',D,M,xhat,u);estMs=estMs+1000*toc(mt);
      elapsed=1000*toc(tick);
      % Same original non-linear integrator and tolerances. Independent
      % sampled truth audit at start/mid/end; analytic gate covers the hold.
      [~,Z]=ode45(@(~,y)with_load_model_euler_for_HL(y,u,params),[0,H/2,H],state24(x,p.L),odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',H/8));
      phy=Inf;for k=1:size(Z,1),phy=min(phy,physicalSlack(auditD,state19(Z(k,:).')));end
      xn=state19(Z(end,:).');fixture=fixtureGap(auditD,xn,allO);
      target=localPosition(before,H);delta=norm(xn(8:10)-target);issuedDelta=norm(xn(8:10)-localPosition(J(:,j),H));
      modified=~isequal(u,clipped);jetChanged=guideChanged;
      trace(j,:)=[ti selectMs trajMs sensorMs hlcMs elapsed min(V.holdRows) min(V.successorRows) min(V.initialRows) phy fixture delta issuedDelta modified jetChanged numel(O) everSeen any(raw<lo|raw>hi) local.evaluations min(local.rawResult.successorRows) min(local.rawResult.initialRows) min(local.rawResult.holdRows) xn(10)-target(3) V.initialPointRefinements ev.active ev.returnGate D.massInterval(:).' D.p.ml M.updates estMs min(V.endpointRows) min(V.commonPsi1Rows) nnz(V.outwardRows) V.higherJetsEvaluated nnz(V.secondOrderRows) V.guidePreferred local.commonFeasibleCandidates nnz(V.commonOnlyRows) V.guideScore local.steeringPenalty local.combinedCost];
      if phy<-1e-9,stop='NUMERICAL_TRUTH_AUDIT_FAILED';failure=struct('time',ti,'state',xhat,'observed',O,'local',local);break;end
      if modified&&isnan(firstModify),firstModify=ti;end
      if jetChanged,guideAccepted=guideAccepted+1;if isnan(firstGuide),firstGuide=ti;end,end
      previousHadObs=~isempty(O);bounded=min(hi,max(lo,issuedRaw));
      packet=struct('valid',true,'nominal',[bounded zeros(4,2)],'applied',[u zeros(4,2)],'returnEligible',isequal(u,issuedRaw)&&all(issuedRaw>=lo&issuedRaw<=hi),'status','CERTIFIED_PREVIOUS_ZOH');
      M=Mnext;x=xn;up=u;X(:,j+1)=x;done=j;
     catch ME
      stop=['ERROR:' ME.identifier];failure=struct('time',ti,'error',getReport(ME,'extended','hyperlinks','off'),'local',local);
      trace(j,1:6)=[ti selectMs trajMs sensorMs hlcMs 1000*toc(tick)];break;
     end
    end
    ix=1:done;core=sum(trace(:,2:3),2)+trace(:,31);finalErr=NaN;if done>0,finalErr=trace(done,12);end
    rows=[rows;struct('partMode',partMode,'method',mode,'mass',mass,'holds',done,'expected',nHolds,'stop',stop,'firstDetect',firstSeen,'firstModify',firstModify,'firstGuide',firstGuide,'preDetectModifications',nnz(trace(ix,17)==0&trace(ix,14)==1),'preDetectGuides',nnz(trace(ix,17)==0&trace(ix,15)==1),'modified',nnz(trace(ix,14)==1),'guideAccepted',guideAccepted,'maxReferenceError',safeStat(trace(ix,12),true),'finalReferenceError',finalErr,'maxAbsAltitudeError',safeStat(abs(trace(ix,23)),true),'progressY',x(9)-x0(9),'minPhysical',safeStat(trace(ix,10),false),'minHold',safeStat(trace(ix,7),false),'minCertificateScore',safeStat(trace(ix,8),false),'minInitial',safeStat(trace(ix,9),false),'minFixtureGap',safeStat(trace(ix,11),false),'fixtureUnresolvedHolds',nnz(trace(ix,11)<0),'maxCoreMs',safeStat(core,true),'coreOver25',nnz(core>25),'massLower',M.massInterval(1),'massUpper',M.massInterval(2),'massUpdates',M.updates,'massSkipped',M.skipped,'maxMassEstMs',safeStat(trace(:,31),true),'minEndpoint',safeStat(trace(ix,32),false),'minCommonPsi1',safeStat(trace(ix,33),false),'outwardCertifiedRows',sum(trace(ix,34)),'higherJetSelectedHolds',nnz(trace(ix,35)==1),'secondOrderCertifiedRows',sum(trace(ix,36)),'preferredHolds',nnz(trace(ix,37)==1),'commonOnlyHolds',nnz(trace(ix,37)==0),'commonOnlyRows',sum(trace(ix,39)),'maxMs',safeStat(trace(:,6),true),'over25',nnz(trace(:,6)>25))]; %#ok<AGROW>
    report.runs{end+1}=struct('partMode',partMode,'mode',mode,'mass',mass,'trace',trace(1:min(nHolds,done+1),:),'state',X(:,1:done+1),'input',U(:,ix),'rawInput',Raw(:,ix),'issuedJet',J(:,ix),'baseJet',baseJets(:,ix),'failure',failure,'massEstimatorFinal',M,'guideErrors',{guideErrors},'stop',stop);
    report.summary=struct2table(rows);
    fprintf('[SLACK FOCUSED] direct=%d method=%d mass=%.3f holds=%d/%d %s\n',partMode,mode,mass,done,nHolds,stop);
   end
  end
 end
catch ME,report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});end
if ~isempty(report.summary),writetable(report.summary,fullfile(outdir,'closed_loop.csv'));files{end+1}='closed_loop.csv';end
save(fullfile(outdir,'results.mat'),'report','-v7.3');
tmp=[tempname(folder) '.zip'];zip(tmp,files,outdir);dst=fullfile(folder,'CBF_PREDEPLOY_SLACK_FOCUSED_RESULTS.zip');movefile(tmp,dst,'f');fprintf('[SLACK FOCUSED] %s\n',dst);
end

function x=true19(s)
Q=s.getq('compact');Q=Q(:)/norm(Q);q=s.pT(:)/norm(s.pT);w=s.wL(:);w=w-q*(q'*w);x=[Q;s.w(:);s.pL(:);s.vL(:);q;w];
end


function P=guideParts(parts)
% Copy only fields consumed by registered guide kernel; retain scene at
% branch start and append new observation causally. Not a live sensor.
P=struct('center',{},'kind',{},'params',{},'R',{},'obstacleName',{},'componentIndex',{});
for j=1:numel(parts)
 a=parts(j);P(end+1)=struct('center',a.center(:),'kind',char(a.kind),'params',a.params, ...
  'R',getOr(a,'R',eye(3)),'obstacleName',char(getOr(a,'obstacleName',sprintf('OBS%d',j))), ...
  'componentIndex',getOr(a,'componentIndex',1)); %#ok<AGROW>
end
end


function y=oldPerturb(D,x,j)
y=x;y(8:10)=y(8:10)+.8*D.errorBounds(1)*[sin(j);cos(j);0];y(11:13)=y(11:13)+.8*D.errorBounds(2)*[0;sin(j);cos(j)];
y(5:7)=y(5:7)+.8*D.errorBounds(6)/sqrt(D.J(1))*[sin(j);0;0];
end

function y=boundedPerturb(D,x,j)
% Explicit bounded trial errors in all six groups; not calibrated EKF.
y=oldPerturb(D,x,j);e=D.errorBounds;
a=.5*e(3)*cos(j);dq=[cos(a/2);sin(a/2);0;0];q=x(1:4);
y(1:4)=[q(1)*dq(1)-q(2:4)'*dq(2:4);q(1)*dq(2:4)+dq(1)*q(2:4)+cross(q(2:4),dq(2:4))];
n=x(14:16);v=cross(x(17:19),n);b=.5*min(e(4),e(5)/(1+norm(v)))*sin(j);
M=[1 0 0;0 cos(b) -sin(b);0 sin(b) cos(b)];
n=M*n;v=M*v;dir=cross([1;0;0],n);
if norm(dir)>1e-12,v=v+.25*e(5)*cos(j)*dir/norm(dir);end
y(14:16)=n;y(17:19)=cross(n,v);
end

function ranker=makeRanker(D,x,raw,up,mode,xd,C)
% Lazily cache D1 coefficients and normalization in this one selector call.
% A safe raw nominal needs no coefficient generation at all.
prepared=false;P=[];rs=[];zr=[];scale=[];center=[];
ranker=@evaluate;
 function costs=evaluate(U,clipped,lo,hi)
  if ~prepared
   scale=(hi-lo)/2;center=(hi+lo)/2;
   if mode==4
    X=state24(x,D.p.L);
    if isfield(C,'offlineCoefficientMex')&&C.offlineCoefficientMex
     K=CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_MEX(X,D.p,reshape(xd,4,7),C.gain{:});
    else
     K=CBF_REAL_JOINT_SD_HLC_COEFFICIENTS(X,D.p,reshape(xd,4,7),C.gain{:});
    end
    P=K*C.residualInterpolation.physicalToNormalized;
    seed=clipped;if seed(1)<=lo(1),seed(1)=(lo(1)+min(hi(1),max(lo(1),up(1))))/2;end
    if seed(1)<=lo(1),seed(1)=center(1);end
    zr=(raw-center)./scale;rt=P*basis(zr);[~,J]=basis((seed-center)./scale);
    rs=max([sqrt(sum((P*J).^2,2)),abs(rt),1e-8*ones(4,1)],[],2);
   end
   prepared=true;
  end
  if mode==4
   Z=(U-center)./scale;costs=sum(((P*(basis(Z)-basis(zr)))./rs).^2,1)+1e-6*sum((Z-zr).^2,1);
  else
   costs=sum(((U-raw)./scale).^2,1);
  end
 end
end


function [V,J]=basis(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));n=zeros(size(t));Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];V=[Q;t.*Q;t.^2.*Q(1:4,:);t.^3];
if nargout>1,dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];J=[[zeros(10,1);Q;2*t*Q(1:4);3*t^2],[dQ;t*dQ;t^2*dQ(1:4,:);zeros(1,3)]];end
end

function [u,xd]=nominalHLC(obj,x,xd,p,par)
y=state24(x,p(7));yaw=y(6);d=xd(4);a=[cos(d);sin(d);0];b=[cos(yaw);sin(yaw);0];delta=sign(cross(a,b))*acos(max(-1,min(1,a'*b)));xd(4)=yaw-delta(3);
P=p(:).';vf=obj.Vfd_SuspendedLoadxyDst(par.dt,x,xd.',par.F1);vs=obj.Vs_SuspendedLoadxyDst(x,xd.',vf,P,par.F2,par.F3,par.F4);
uf=obj.Uf_SuspendedLoadxyDst(x,xd.',vf,P);beta=obj.Beta2_SuspendedLoadxyDst(x,xd.',vf,P);alpha=obj.V2_alpha2_SuspendedLoadxyDst(x,xd.',vf,vs.',P);u=[uf(1);beta\alpha];assert(all(isfinite(u)),'HLC nonfinite');
end

function [s,geo]=physicalSlack(D,x)
Q=x(1:4);b=[2*(Q(2)*Q(4)+Q(1)*Q(3));2*(Q(3)*Q(4)-Q(1)*Q(2));1-2*(Q(2)^2+Q(3)^2)];q=x(14:16);z=x(8:10)-D.referenceOffset*q;
h=zeros(numel(D.planes),1);for k=1:numel(h),P=D.planes(k);a=P.n'*q;z=x(8:10)-P.coordinateOffset*q;h(k)=P.n'*z-P.offset-P.s*a-P.factor*sqrt(P.base+P.d*a*a);end
geo=min(max(h(D.schedules(:,1)),h(D.schedules(:,2))));s=min([b(3)-cosd(D.p.bodyDeg);-q(3)-cosd(D.p.cableDeg);-b'*q;geo]);
end

function y=state24(x,L)
x=x(:);Q=x(1:4)/norm(x(1:4));v=Q(2:4);R=(Q(1)^2-v'*v)*eye(3)+2*(v*v')+2*Q(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];e=[atan2(R(3,2),R(3,3));atan2(-R(3,1),hypot(R(3,2),R(3,3)));atan2(R(2,1),R(1,1))];q=x(14:16)/norm(x(14:16));qd=cross(x(17:19),q);w=cross(q,qd);y=[x(8:10)-L*q;e;x(11:13)-L*qd;x(5:7);x(8:13);q;w];
end

function x=state19(y)
a=y(4)/2;b=y(5)/2;c=y(6)/2;Q=[cos(a)*cos(b)*cos(c)+sin(a)*sin(b)*sin(c);sin(a)*cos(b)*cos(c)-cos(a)*sin(b)*sin(c);cos(a)*sin(b)*cos(c)+sin(a)*cos(b)*sin(c);cos(a)*cos(b)*sin(c)-sin(a)*sin(b)*cos(c)];q=y(19:21)/norm(y(19:21));w=y(22:24)-q*(q'*y(22:24));x=[Q/norm(Q);y(10:12);y(13:18);q;w];
end

function k=sample(t,ti),k=find(abs(t-ti)<1e-7,1);assert(~isempty(k)&&k>1,'Exact snapshot not found');end

function z=entry(R,k),if iscell(R),z=R{k};else,z=R(k);end,end

function v=getOr(s,n,d),v=d;if isfield(s,n),v=s.(n);end,end


function checkJetShape(base,issued,H,strictYaw)
% Cheap pre-HLC gate. At H<=1 this bound also excludes overflow of the
% seven-term polynomial and derivative evaluations on [0,H].
assert(numel(base)==28&&numel(issued)==28&&isreal(base)&&isreal(issued)&&all(isfinite(issued(:)))&&all(isfinite(base(:)))&&isscalar(H)&&H>0&&H<=1&&max(abs(issued(:)))<=realmax/16,'CBFLocalJet:Invalid','Invalid reference jet or sampling period.');
B=reshape(base,4,7);J=reshape(issued,4,7);
assert(isequaln(J(:,3:7),B(:,3:7))&&isequaln(J(4,2:7),B(4,2:7)),'CBFLocalJet:HigherDerivativesChanged','Reference derivatives required to be preserved were changed.');
if strictYaw,assert(isequaln(J(4,:),B(4,:)),'CBFLocalJet:GuideYawChanged','Guide changed the yaw reference.');end
end


function p=localPosition(jet,H)
J=reshape(jet,4,7);p=J(1:3,:)*(H.^(0:6)./factorial(0:6)).';
end



function verifyManifest(folder,file,name)
g=fullfile(folder,'GENERATED');M=load(fullfile(g,file));
assert(strcmp(M.release,version('-release'))&&strcmp(M.architecture,mexext),'CBFShadow:Manifest','MEX environment mismatch.');
assert(strcmp(M.generatedSource,fileread(fullfile(g,[name '.m'])))&&strcmp(which([name '_MEX']),fullfile(g,[name '_MEX.' mexext])),'CBFShadow:Manifest','MEX source/path mismatch.');
end



function s=measurementSlack(D,x,y)
% Independent truth audit AFTER input selection, never used by controller.
dq=min(norm(x(1:4)-y(1:4)),norm(x(1:4)+y(1:4)));
eq=4*asin(min(1,dq/2));
ec=2*asin(min(1,norm(x(14:16)-y(14:16))/2));
dv=norm(cross(x(17:19),x(14:16))-cross(y(17:19),y(14:16)));
err=[norm(x(8:10)-y(8:10));norm(x(11:13)-y(11:13));eq;ec;dv;norm(sqrt(D.J).*(x(5:7)-y(5:7)))];
s=D.errorBounds-err;
end


function [h,old]=fixtureGap(D,x,O)
% Independent sampled support audit for all fixture parts.
% Optimize a separating direction via bounded Frank-Wolfe on the Minkowski
% difference. Every reported direction is a lower bound; failure unresolved.
h=Inf;old=Inf;q=x(14:16);
for i=1:numel(O)
 for k=1:3
  g=D.parts(k);d=x(8:10)-g.s*q-O(i).p(:);
  if norm(d)<=sqrt(eps),h=-Inf;old=-Inf;continue;end
  n1=d/norm(d);w=O(i).Q\d;n2=w/norm(w);N=[n1,n2,reshape([D.planes.n],3,[])];
  A=O(i).Q;B=g.base(1,1)*eye(3)+g.d*(q*q');
  v=d'*N-sqrt(sum(N.*(A*N),1))-sqrt(sum(N.*(B*N),1))-D.p.clear;
  legacy=max(v);best=legacy;old=min(old,legacy);
  if best<0
   y=d;
   for j=1:24
    if norm(y)<=sqrt(eps),break;end
    n=y/norm(y);a=A*n;b=B*n;
    sp=d-a/sqrt(n'*a)-b/sqrt(n'*b);
    best=max(best,n'*sp-D.p.clear);
    if best>=0,break;end
    delta=sp-y;if delta'*delta<=eps,break;end
    alpha=min(1,max(0,-y'*delta/(delta'*delta)));y=y+alpha*delta;
   end
  end
  h=min(h,best);
 end
end
end


function y=safeStat(x,wantMax)
x=x(~isnan(x));if isempty(x),y=NaN;elseif wantMax,y=max(x);else,y=min(x);end
end



function A=loadConflictAudit(D,x,O)
% Necessary-condition witness, not a solver or an all-directions proof.
% For robust feasibility it is necessary that the exact measured center
% and ONE constant mass inside D.massInterval admit the input.
% Ground load psi2(0)>=0 gives a necessary thrust lower bound.
% Upper-bound psi1(H) for every admissible constant thrust and torque
% respecting that lower bound. A negative upper bound excludes the
% fixed normal; a negative initial h or psi1 also excludes it.
% Exclude both normals only when makeRows would not append extra ones.
% Real arithmetic derivation; floating-point diagnostic, not interval
% rounded machine proof. No future input sequence.
A=struct('scope','Exact center and interval-midpoint mass; load ground psi2(0); fixed proposed normals only', ...
 'massWitness',mean(D.massInterval),'groundThrustLower',NaN,'wholeBoxExcluded',false, ...
 'rows',zeros(0,8),'obstacleExcluded',false(numel(O),1));
p=D.p;H=D.H;eta=1/(p.m+A.massWitness);mu=p.m*p.L;J=D.J(:);
g=find(abs([D.parts.s])<1e-12 & abs([D.parts.d])<1e-12,1);
if isempty(g),return;end
radius=sqrt(D.parts(g).base(1,1));
Q=x(1:4)/norm(x(1:4));a=Q(2:4);
R=(Q(1)^2-a'*a)*eye(3)+2*a*a'+2*Q(1)*[0,-a(3),a(2);a(3),0,-a(1);-a(2),a(1),0];
b=R(:,3);w=x(5:7);q=x(14:16)/norm(x(14:16));qd=cross(x(17:19),q);
cg=eta*(q'*b)*q(3);
dg=-eta*mu*(qd'*qd)*q(3)-p.g+4*x(13)+4*(x(10)-radius);
if cg<=0,return;end
Tg=max(p.Tmin,-dg/cg);A.groundThrustLower=Tg;
if Tg>p.Tmax+1e-8,A.wholeBoxExcluded=true;return;end
W=(norm(sqrt(J).*w)+H*norm(p.tauMax(:)./sqrt(J)))/sqrt(min(J));
Ta=p.Tmax/mu;v0=norm(qd);Z=v0+H*Ta;
d0=acos(max(-1,min(1,-q'*b)));
for k=1:3
 Z=min(Z,v0+H*Ta*sin(min(pi/2,d0+H*(W+Z))));
end
delta=d0+H*(W+Z);qch=2*sin(min(pi,H*Z)/2);
for i=1:numel(O)
 d=x(8:10)-O(i).p(:);if norm(d)<1e-12,continue;end
 f=O(i).Q\d;if norm(f)<1e-12,continue;end
 N=[d/norm(d),f/norm(f)];
 h=d'*N-sqrt(sum(N.*(O(i).Q*N),1))-radius-p.clear;
 if max(h)<0,continue;end % existing makeRows would add other normals
 excluded=false(1,2);
 for j=1:2
  n=N(:,j);v=n'*x(11:13);psi0=v+2*h(j);psiH=Inf;au=Inf;
  qmin=n'*q-qch;
  if delta<pi/2 && qmin>0 && Tg>=0
   au=-Tg*eta*cos(delta)*qmin-p.g*n(3);
   psiH=psi0+H*(au+2*v)+H^2*au;
  end
  excluded(j)=min([h(j),psi0,psiH])<-1e-8;
  A.rows(end+1,:)=[i j h(j) v psi0 au psiH excluded(j)]; %#ok<AGROW>
 end
 A.obstacleExcluded(i)=all(excluded);
end
A.wholeBoxExcluded=any(A.obstacleExcluded);
end
