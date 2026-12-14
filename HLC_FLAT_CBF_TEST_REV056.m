function result=HLC_FLAT_CBF_TEST_REV056(H,custom,nt,scope,trajMethod)
% REV056: lazy score-bound admission, same finite candidate family; no HLC changes.
% REV055: direct receding-obstacle nominal certificate; lazy rotation materialization; no optional normal refinement in detected-set mode.
% REV054: analytic braking-witness arc bound; cache thrust-independent admission geometry.
% Same hard physical constraints, trajectory law and A/D1 costs.
% REV053: extend an existing common certificate to new observed rows before any library search.
% Initial/failed-extension admission: stable score-ordered lazy geometry evaluation.
% Same hard rows, same A/D1 optimizer and existing trajectory correction.
% REV052: detected-set conditional safety; no speculative unseen gate in focused/general.
% New detection: certify admission. Unchanged snapshot: retain existing common
% certificate, or admit a directly certified zero-cost nominal. NO scheduled
% reference-score/prefix library search. A: standard SQP backtracking; D1:
% retain tested REV051 nonlinear residual descent. No online method switching.
% REV051: REV050 batch-dimension correction and scalar/batch preflight only.
% REV050: kinetic-energy endpoint bound; cost-scaled SQP with bounded exact batched descent.
% Same common hard rows, one SQP, original REV046 trajectory correction.
% REV049: fixed-actual-input certificate thrust selection and physical-only release.
% No change to A/D1 cost, hard rows, HLC, or archived REV046 trajectory law.
% REV048: directional ZOH attitude enclosure and actual-thrust cable energy.
% Same terminal invariant family, one SQP, no new constraint or trajectory law.
% REV046: exact archived motion-correction step law, causal previous ZOH event.
% Single-file adapter for current test HLC, geometry and observation. CBF unchanged.
% REV045: independent separating certificate per system part, ONE common real input and successor thrust.
% No new optimization dimensions; incumbent part certificates remain feasible.
% REV044: exact-cost A box projection; shared nominal, score pruning, per-tick prefix context and exact candidate memo.
% Physical and successor inequalities unchanged. Original-source diagnostics separately timed.
% REV043: current sensor snapshot only; direct nominal admission; flexible successor thrust during prefix; tighter angular arc.
% The legacy common attitude tube remains when a direct certificate cannot be admitted.
% Existing attitude admission tube retained; one A/D1 SQP, embedded numeric functions.
% Same physical geometry and input objective; complete alternative certificate rows, never mixed.
% Single-file generated-kernel emulation; no external Generator or paths.
% REV037: tighter cable energy comparison and continuous next-certificate thrust in the same A/D1 SQP. REV036 shapes unchanged. No return controller.
% REV033: common ZOH certificate with cable energy, body angle, ground and native obstacle geometry. Old individual functions retained as diagnostics.
% No claim that intersection of individual invariant sets is invariant.
% Joint33 is a restricted fixed-plane common invariant certificate, not a general guarantee. Legacy scopes retained.
% All six real-ZOH input maps; P12/P25/P26 source retained. Common terminal conditions replace separate ones only in joint scope.
% scope: 'focused_long_multi' (4 long-rope runs; nt=400 for 10s), default 'focused_multi' (8 runs), 'focused_native_multi' (4 runs), 'focused_above' (8 runs); 'focused' (24 runs); 'focused_multi' (default, 8 runs) (oblique/above/multi, A/D1), 'focused_horizontal', 'focused_oblique', 'focused_above'; 'general' (horizontal/above/multi), 'general_all' (+ oblique/downward); 'joint' (legacy X 24 runs), 'joint_y', 'joint_vertical', 'joint_all'; 'regression' (24 runs), 'predecessor_all' (72), 'predecessor' (X), 'predecessor_y', 'predecessor_vertical'; legacy: 'terminal','horizontal','near','far','all','audit'.
if nargin<1||isempty(H),H=.025;end
if nargin<2,custom=[];end
if nargin<3||isempty(nt),nt=32;end
if nargin<4||isempty(scope),scope='focused_multi';end
if nargin<5||isempty(trajMethod),if startsWith(scope,'focused')||startsWith(scope,'general'),trajMethod='HLC_LAYER_DECOUPLED';else,trajMethod='NONE';end;end
trajMethod=validatestring(trajMethod,{'NONE','HLC_LAYER_DECOUPLED','PROGRESS_RETURN','DAMPED_RETURN'});trajOn=~strcmp(trajMethod,'NONE');
if trajOn,assert((startsWith(scope,'focused')||startsWith(scope,'general'))&&abs(H-.025)<1e-10,'Trajectory adapter requires general/focused 25ms scope');end
scope=validatestring(scope,{'all','near','far','horizontal','audit','terminal','predecessor','predecessor_y','predecessor_vertical','predecessor_all','regression','joint','joint_y','joint_vertical','joint_all','general','general_all','focused','focused_horizontal','focused_oblique','focused_above','focused_multi','focused_native_above','focused_native_multi','focused_sensor5_multi','focused_long_multi'});
assert(isscalar(H)&&isfinite(H)&&H>0&&H<=.1&&isscalar(nt)&&nt>=8&&nt==floor(nt));
root=fileparts(mfilename('fullpath'));
% All generated numeric kernels are private local functions at the end of this file.
% Preflight numeric equivalence is checked once per parameter set outside online timing.
p=struct('m',.762,'ml',.0556,'L',.46,'J',[.02237568;.02985236;.0480374],'g',9.81,'Tmin',0,'Tmax',20,'tauMax',[1;1;1],'vz6Max',1000,'rQ',.28,'rL',.28,'rC',.025,'clear',.05,'sensor',10,'bodyDeg',40,'cableDeg',60,'lambda',4,'gamma',1,'angleFactorQ',.5,'angleFactorC',.5,'brakeFactorQ',.5,'brakeFactorC',.5,'rectFactor',1,'energyFactorC',1,'recoveryTime',.50,'recoveryKP',36,'recoveryKD',10,'recoveryCableTilt',30);
p2=p;p2.ml=.14;p2.L=2;sets={p,p2};labels={'ORIGINAL_DEFAULT','REV112_DEFAULT'};
if ismember(scope,{'focused_native_above','focused_native_multi'}),pn=p2;pn.rQ=.30;pn.rL=.50;pn.bodyDeg=35;pn.cableDeg=25;pn.sensor=5;sets={pn};labels={'REV112_NATIVE_GEOMETRY_ANGLES'};end
if strcmp(scope,'focused_sensor5_multi'),for iz=1:numel(sets),sets{iz}.sensor=5;end;end
if strcmp(scope,'focused_long_multi'),sets={p2};labels={'REV112_DEFAULT'};end
if ~isempty(custom),ns=fieldnames(custom);for j=1:numel(ns),assert(isfield(p,ns{j}),'Unknown parameter');p.(ns{j})=custom.(ns{j});end;sets{end+1}=p;labels{end+1}='CUSTOM';end
assert(exist('lqrd','file')~=0,'Control System Toolbox lqrd required');assert(exist('quadprog','file')~=0,'Optimization Toolbox quadprog required');
A2=[0 1;0 0];B2=[0;1];F=lqrd(A2,B2,diag([150,10]),.01,H);F2=lqrd(diag(ones(5,1),1),[zeros(5,1);1],diag([100,150,100,10,1,.1]),.001,H);F4=lqrd(A2,B2,diag([10,1]),.01,H);
result=struct('H',H,'nt',nt,'scope',scope,'params',{sets},'F1',F,'F2',F2,'F4',F4,'certified',false,'deployable',false,'cases',{{}},'failureDetails',{{}},'errors',{{}});
result.trajectoryMethod46=trajMethod;trajRows46=cell(0,31);jetRows46=cell(0,61);calRows46=cell(0,8);eventAudit46=cell(0,3);packetRows46=cell(0,7);
result.methods={'A_REAL','B_MIXED_FLAT_RELIFT_REAL_ZOH','C_CABLE4_YAW2_MIXED_VIRTUAL_ZOH','D_JOINT_REAL_COORD','D_VIRTUAL_LOCAL_JET','D_VIRTUAL_TRUE_ZOH'};
% One sensor radius per parameter set; no legacy/sweep. Explicit custom.sensor is honored.
sensorRows=cell(numel(sets),4);for ib=1:numel(sets),base=labels{ib};labels{ib}=sprintf('%s_R%g_SHAPE_CONTACT',base,sets{ib}.sensor);sensorRows(ib,:)={labels{ib},base,sets{ib}.sensor,'SHAPE_CONTACT'};end
result.sensorConfigurations=tab07(sensorRows,{'Param','BaseParam','Radius_m','DetectionRule'});
% Retain matched REV027 scenes; use one new policy. Full long horizontal/vertical.
plan=zeros(0,5);for geo=1:2
 if ismember(scope,{'all','near'}),plan=[plan;8 8 geo 28 1;9 8 geo 28 1;10 8 geo 28 1;12 8 geo 28 1;25 8 geo 28 1;301 8 geo 28 nt;302 8 geo 28 nt;303 8 geo 28 nt];end
 if ismember(scope,{'all','far','horizontal'}),plan=[plan;304 8 geo 28 max(nt,ceil(3.3/H))];end
 if ismember(scope,{'all','far'}),plan=[plan;305 8 geo 28 max(nt,ceil(4.2/H));306 8 geo 28 8];end
 if ismember(scope,{'all','terminal'}),plan=[plan;307 8 geo 28 nt];end
 if ismember(scope,{'predecessor','predecessor_all','regression'}),plan=[plan;304 8 geo 28 max(nt,ceil(3.3/H))];end
 if ismember(scope,{'predecessor_y','predecessor_all','regression'}),plan=[plan;308 8 geo 28 max(nt,ceil(3.3/H))];end
 if ismember(scope,{'predecessor_vertical','predecessor_all','regression'}),plan=[plan;305 8 geo 28 max(nt,ceil(4.2/H))];end
end
generalMode=startsWith(scope,'general')||startsWith(scope,'focused');jointMode=startsWith(scope,'joint')||generalMode;
result.selectedModes=[1 4]; % stable original indices: A and D1 only
result.angular54=struct('enabled',generalMode,'sameWitness',true,'deadlineCertified',false);
result.admissionPolicy53=struct('extendCurrentCertificate',generalMode,'rankedExactLibrary',generalMode,'conditionalAdmission',true,'deadlineCertified',false);
result.localPolicy52=struct('enabled',generalMode,'observedSetOnly',generalMode,'unseenBoundDiagnosticOnly',generalMode,'fullLibraryOnNewDetectionOnly',generalMode,'standardAlineSearch',generalMode,'retainD1Descent51',true,'conditionalAdmission',true,'deadlineCertified',false);
result.generatorSimulation40=struct('embedded',true,'symbolicOnline',false,'compiled',false,'sourceRevision',39,'controlEquationsChanged',true,'terminalShapeFix41',true,'earlyExit41',true,'statePair42',true,'finitePlaneClock',false,'currentSnapshotOnly43',generalMode,'prefixSuccessorThrust43',true,'tightArc43',true);
if jointMode
 plan=zeros(0,5);for geo=1:2
 if ismember(scope,{'joint','joint_all'}),plan=[plan;304 8 geo 32 max(nt,ceil(3.3/H))];end
 if ismember(scope,{'joint_y','joint_all'}),plan=[plan;308 8 geo 32 max(nt,ceil(3.3/H))];end
 if ismember(scope,{'joint_vertical','joint_all'}),plan=[plan;305 8 geo 32 max(nt,ceil(4.2/H))];end
 end
end
if generalMode
 plan=zeros(0,5);for geo=1:2
 switch scope
 case 'focused',ics=[341 342 343];
 case 'focused_horizontal',ics=304;
 case 'focused_oblique',ics=341;
 case {'focused_above','focused_native_above'},ics=342;
 case {'focused_multi','focused_native_multi','focused_sensor5_multi','focused_long_multi'},ics=343;
 case 'general',ics=[304 342 343];
 otherwise,ics=[304 341 342 343 344];
 end
 for ic=ics,plan=[plan;ic 8 geo 32 max(nt,ceil(5/H))];end
 end
end
cbfRows56=cell(0,12);normalRows55=cell(0,14);admissionRows53=cell(0,18);optRows50=cell(0,16);momentumRows50=cell(0,4);nomRows50=cell(0,14);proofRows49=cell(0,18);nomRows48=cell(0,19);partRows45=cell(0,13);auditRows45=cell(0,3);effRows44=cell(0,18);reuseRows44=cell(0,3);phaseRows40=cell(0,21);generatedAuditRows39=cell(0,10);scheduleRows39=cell(0,12);objectiveRows38=cell(0,15);normalRows38=cell(0,11);flexRows37=cell(0,12);shapeRows36=cell(0,12);deviationRows36=cell(0,10);updateRows=cell(0,14);planeRows35=cell(0,15);passRows=cell(0,10);jointRows=cell(0,24);jointWitnessRows=cell(0,15);result.jointMode=jointMode;
preMode=jointMode||startsWith(scope,'predecessor')||strcmp(scope,'regression');result.predecessorPlans={};sensorCertRows=cell(0,12);chartRows=cell(0,12);flightRows=cell(0,16);preRows=cell(0,16);preTicks=cell(0,13);result.plan=plan;rows=cell(0,44);loopRows=cell(0,47);margins=cell(0,18);runs=cell(0,23);ticks=cell(0,31);prep=cell(0,2);entries=cell(0,17);safety=cell(0,12);sensorAudit=cell(0,5);sceneKeys={};sceneRecords={};reserveRows=cell(0,14);proofRows=cell(0,21);prefixRows=cell(0,17);admissionRows=cell(0,12);guardRows=cell(0,7);result.guardEvents={};
sensorAudit=[checkSensor27();checkSensor43()];result.sensorKernelAudit=tab07(sensorAudit,{'Case','Radius_m','Expected','Actual','Pass'});
for ip=1:numel(sets)
 p=sets{ip};if isequal(size(p.J),[3 3]),assert(isequal(p.J,diag(diag(p.J))));p.J=diag(p.J);end;p.J=p.J(:);p.tauMax=p.tauMax(:);validate(p);assert(p.bodyDeg>0&&p.bodyDeg<90&&p.cableDeg>0&&p.cableDeg<90&&p.lambda>0&&p.gamma>0&&p.gamma<=1&&p.brakeFactorQ>0&&p.brakeFactorC>0&&p.angleFactorQ>0&&p.angleFactorC>0);result.params{ip}=p;
 t=tic;C=prepare04(p,H);C.gain={F,F2,F4};C.kAngle=angleGain08(p);C.mu=mu11(p);C.G16=prepare16(C);C.G17=prepare17(C);C.G18=prepare18(C);C.G23=prepare23(C);C.D25=prepareD25(p);C.O28=prepareObs28(p);C.SD29=prepareSD54(p,H,generalMode);C.joint32=jointMode;C.general34=generalMode;C.generated39=generalMode;C.local52=generalMode;if generalMode,C.qp44=optimoptions('quadprog','Display','off','Algorithm','active-set','MaxIterations',40);end;prep(end+1,:)={labels{ip},1000*toc(t)};
 if generalMode,auditScore56(C);auditNumerics55(C);auditAngular54(C);[n50,e50,z50]=auditMomentum50(C);auditProof49(C);momentumRows50(end+1,:)={labels{ip},n50,e50,z50};generatedAuditRows39(end+1,:)=[{labels{ip}},auditGenerated39(C)];[n44,e44]=auditReuse44(C);reuseRows44(end+1,:)={labels{ip},n44,e44};[n45,e45]=auditParts45(C);auditRows45(end+1,:)={labels{ip},n45,e45};end
 if trajOn
  assert(p.Tmin==0&&p.Tmax==20&&all(p.tauMax==1),'Archived ZOH packet uses the original 0..20 / +/-1 input box');
  [trOpts46,trInit46,trBeta46,trCal46]=initializeMotion46(C,trajMethod);
  calRows46(end+1,:)={labels{ip},trajMethod,trCal46.rank,trCal46.sh,trCal46.sf,trCal46.rho,trCal46.rel,trCal46.ms};
  [na46,ea46]=auditTrajectory46(C,trOpts46,trInit46,trBeta46);eventAudit46(end+1,:)={labels{ip},na46,ea46};
 end
 if ~preMode,[pa,pr,ar]=proofAudit29(C,labels{ip});proofRows=[proofRows;pa];prefixRows=[prefixRows;pr];admissionRows=[admissionRows;ar];end
 for i=1:size(plan,1)
  ic=plan(i,1);legacy=false;task=plan(i,2);geo=plan(i,3);pol=plan(i,4);nTick=plan(i,5);lab=labels{ip};world=[];C.SD29.active=false;
  try
   if task==8
    if ic==307
     [x0,u0,rr0,ref,world,tag]=caseTerminal29(C,geo);
     [visible,~]=observe27(world,x0,p,false);assert(numel(visible)==1,'Terminal test requires initially observed single obstacle');
     C.SD29.active=true;C.SD29.n=(x0(1:3)-visible.p)/norm(x0(1:3)-visible.p);C.SD29.T=p.Tmax;
     % Fix n and T for the entire terminal-set test, not each cycle.
     S=struct('name',sprintf('SD_TERMINAL_H%02d',1+5*(geo-1)),'geo',geo,'idx',[]);
    else
     if generalMode,[x0,u0,rr0,ref,world,tag]=caseGeneral34(C,ic);else,[x0,u0,rr0,ref,world,tag]=caseObs26(C,ic);end;S=struct('name',sprintf('OBSTACLE_H%02d',1+5*(geo-1)),'geo',geo,'idx',[]);if preMode,S.name=sprintf('SD_PREDECESSOR_H%02d',1+5*(geo-1));end;if jointMode,S.name=sprintf('JOINT_COMMON33_H%02d',1+5*(geo-1));end;if generalMode,S.name=sprintf('GENERAL34_H%02d',1+5*(geo-1));end
    end
   else,[x0,u0,rr0,ref,tag]=case10(C,ic);S=task10(task);end
  catch ME,result.errors{end+1}=sprintf('%s case%d construction: %s',lab,ic,getReport(ME,'extended','hyperlinks','off'));continue;end
  % Enforce matched world/reference/initial state across all radii and geometry modes.
  sk=sprintf('%s_%d',sensorRows{ip,2},ic);sr={x0,u0,rr0,ref,world};si=find(strcmp(sceneKeys,sk),1);
  if isempty(si),sceneKeys{end+1}=sk;sceneRecords{end+1}=sr;else,assert(isequaln(sceneRecords{si},sr),'Sensor radius changed physical test scene');end
  result.cases{end+1}=struct('Param',lab,'Case',ic,'Constraint',S.name,'Geometry',geo,'Policy',pol,'SDTerminal',isSD29(C),'x',x0,'up',u0,'rr',rr0,'world',world,'reference',ref,'tag',tag);
  for mode=result.selectedModes
   if strcmp(scope,'regression')&&~regression31(ip,ic,geo,mode),continue;end
   guard29('reset');if preMode,C.SD29=prepareSD54(p,H,generalMode);C.SD29.active=false;C.J33T=jointT33(p);end
   if trajOn,trSt46=trInit46;prev46=[];end
   x=x0;u=u0;ap=0;in0=false;outK=0;viol=0;worldViol=0;worldUnknown=0;miss=0;mx=0;minH=Inf;minW=Inf;minU=Inf;mods=0;maxDiff=0;last='NOT_RUN';prevIDs=[];seenCount=0;prevLB=NaN;activeID=[];
   for k=1:nTick
    try
     tt=tic;
     if strcmp(ref.kind,'INPUT_STRESS'),rr=inputRef13(C,x,ref.command);else,rr=reference10(ref,(k-1)*H);end
     tsensor=tic;[obs,ids]=observe27(world,x,p,legacy);sensor_ms=1000*toc(tsensor);newIDs=setdiff(ids,prevIDs,'stable');newCount=numel(newIDs);prevIDs=ids;seenCount=seenCount+double(~isempty(ids));rawCount=numel(obs);retained=false;S1=S;if task==8,S1.idx=6:(5+3*numel(obs));end
     if trajOn
      trt46=tic;before46=rr(:);event46=CBF_TRAJ_PHYSICAL_DIAG('FIRST_FLIGHT_CYCLE');
      if ~isempty(prev46),packet46=CBF_TRAJ_PHYSICAL_PACKET(prev46,H,struct('inputProfileKind','ZOH','cbfEnabled',true));event46=CBF_TRAJ_PHYSICAL_EVENT(packet46);end
      trParts46=[];if event46.returnGate,trParts46=observedParts46(obs,ids);end
      modeBefore46=trSt46.mode;
      [trSt46,after46,guide46,partial46]=stepMotion(trSt46,struct('active',event46.active,'returnGate',event46.returnGate,'same204',false),x(13:15),x(16:18),x(1:3),before46,trParts46,trBeta46,trOpts46);
      rr=reshape(after46,4,7);assert(all(isfinite(rr(:)))&&isreal(rr),'Nonfinite corrected jet');
      assert(isequal(after46([4,8:28]),before46([4,8:28])),'Archived correction changes only load position and velocity');
      trMs46=1000*toc(trt46);
      trajRows46(end+1,:)={lab,ic,geo,mode,k,modeBefore46,trSt46.mode,event46.valid,event46.active,event46.returnGate,event46.status,event46.returnGateReason,guide46.reason,guide46.blocked,guide46.allowed,trSt46.quiet,norm(after46(1:3)-before46(1:3)),norm(after46(5:7)-before46(5:7)),norm(x(13:15)-before46(1:3)),norm(x(13:15)-after46(1:3)),numel(obs),trMs46,norm(event46.peakDeltaControl,inf),event46.baseline(1),event46.baseline(2),event46.baseline(3),event46.baseline(4),event46.applied(1),event46.applied(2),event46.applied(3),event46.applied(4)};
      jetRows46(end+1,:)=[{lab,ic,geo,mode,k},num2cell(before46(:).'),num2cell(after46(:).')];
     end
     if generalMode
      raw44=nominal44(C,x,rr);tcbf56=tic;
      [C,obs,activeID,ev]=update34(C,x,rr,obs,ids,activeID,geo,k,raw44,mode);retained=numel(obs)>rawCount;
      if ev.new53,admissionRows53(end+1,:)={lab,ic,geo,mode,k,rawCount,ev.extendAttempt53,ev.extended53,ev.library53,ev.ranked53(1),ev.ranked53(2),ev.ok,ev.reason,ev.ms,ev.ranked53(3),ev.ranked53(4),ev.ranked53(5),ev.ranked53(6)};end
      assert(~retained&&isequal(obs,world(ids)),'REV043 current snapshot mismatch'); % test-only boundary assertion
      if ~ev.ok,cbfWall56=1000*toc(tcbf56);cbfRows56(end+1,:)={lab,ic,geo,mode,k,'ADMISSION_UNCERTIFIED',cbfWall56,0,cbfWall56,sensor_ms,raw44.ms,ev.ms};updateRows(end+1,:)={lab,ic,geo,mode,k,rawCount,numel(obs),ev.attempt,ev.changed,ev.reason,ev.ms,ev.B0,ev.score,ev.normalChange_deg};failed44=1000*toc(tt);mx=max(mx,failed44);miss=miss+double(failed44>1000*H);last='GENERAL34_ADMISSION_UNCERTIFIED';result.failureDetails{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'Tick',k,'x',x,'obs',obs,'why',ev.reason);break;end
     elseif preMode&&~isSD29(C)&&~isempty(obs)
      tp=tic;if jointMode,[P,admit,why]=makePlan33(x,C,obs,geo);else,[P,admit,why]=makePlan30(x,C,obs,geo);end;planms=1000*toc(tp);
      preRows(end+1,:)={lab,ic,geo,mode,k,admit,why,planms,P.N,P.dwell,P.T,P.Aend,P.eEnd,P.dEnd,P.B0,P.axisIndex};
      if ~admit,last='PREDECESSOR_ADMISSION_UNCERTIFIED';result.failureDetails{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'Tick',k,'x',x,'obs',obs,'why',why);break;end
      C.SD29.active=true;C.SD29.pre30=true;C.SD29.P30=P;C.SD29.phase30=1;C.SD29.n=P.n;C.SD29.T=P.T;activeID=ids;
      result.predecessorPlans{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'Tick',k,'Plan',P);
     end
     % A static obstacle already admitted to the certificate does not vanish
     % when the range sensor no longer returns it. Retain ONLY its admitted
     % snapshot, not the simulation world. Joint scope can release using the one-hold unseen bound.
     if ~generalMode&&isPre30(C)
      if isempty(obs)
       [~,~,releaseLB]=unseenBound27(C,x);
       if jointMode&&releaseLB>=0&&C.SD29.phase30>C.SD29.P30.N
        C.J33T=C.SD29.P30.T;C.SD29=prepareSD29(p,H);C.SD29.active=false;activeID=[];
       else,obs=C.SD29.P30.O;retained=true;end
      elseif numel(obs)~=1||~isequal(ids,activeID)||~isequaln(obs,C.SD29.P30.O)
       last='PREDECESSOR_NEW_OR_CHANGED_OBJECT_UNCERTIFIED';result.failureDetails{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'Tick',k,'x',x,'observed',obs,'retained',C.SD29.P30.O,'why',last);break;
      end
      S1.idx=6:8;
     elseif ~generalMode&&isSD29(C)&&numel(obs)~=1,last='TERMINAL_OBSERVATION_DOMAIN_EXIT';break;end
     if jointMode,S1.idx=1:(5+3*numel(obs));end
     % All rows are simultaneous in the same actual-input optimizer.
     if generalMode,E=setup09(C,x,u,rr,obs,lab,ic,tag,mode,pol,geo,raw44);else,E=setup09(C,x,u,rr,obs,lab,ic,tag,mode,pol,geo);end
     st=1000*toc(tt);[d,r,mm]=trial09(E,S1,pol,mode,1);
     if generalMode,cbfWall56=1000*toc(tcbf56);cbfOff56=0;if isfield(d,'offlineAudit_ms'),cbfOff56=d.offlineAudit_ms;end;cbfRows56(end+1,:)={lab,ic,geo,mode,k,r{9},cbfWall56,cbfOff56,max(0,cbfWall56-cbfOff56),sensor_ms,raw44.ms,ev.ms};end
     % Test-only source check, AFTER the generated-kernel control computation.
     if generalMode&&mode==4&&E.DOK
      ta44=tic;try,auditDSeed44(E);catch ME,r{9}='D1_SOURCE_AUDIT_FAILED';d.verifyError=getReport(ME,'extended','hyperlinks','off');end;E.sourceAudit44_ms=1000*toc(ta44);
     end
     next46=[];
     if trajOn&&strcmp(r{9},'SAMPLED_IN_K_WITNESS')&&isfield(d,'output')
      tp46=tic;next46=makePacket46(E,d);packetRows46(end+1,:)={lab,ic,geo,mode,k,1000*toc(tp46),next46.cbf.nominalFeasible};
     end
     off38=E.sourceAudit44_ms;if isfield(d,'offlineAudit_ms'),off38=off38+d.offlineAudit_ms;end
     wall44=1000*toc(tt);
     if generalMode
      % One SQP only. The certificate refresh is done before setup; no second solve.
      inv44=0;if isfield(d,'inverseAudit44_ms'),inv44=d.inverseAudit44_ms;end
      mh44=0;if isfield(d,'memoHits44'),mh44=d.memoHits44;end
      bp44=isfield(d,'boxOptimal44')&&d.boxOptimal44;
      nn55=[0 0 0 NaN NaN NaN 0];if isfield(d,'normal55'),nn55=d.normal55;end
      normalRows55(end+1,:)=[{lab,ic,geo,mode,k},num2cell(nn55),num2cell(raw44.stage55)];
      effRows44(end+1,:)={lab,ic,geo,mode,k,raw44.ms,E.sourceAudit44_ms,inv44,mh44,r{34},bp44,ev.pruned44,ev.refreshSkipped44,ev.attempt,wall44,off38,isfield(E,'K39'),floorDiag45(E,d)};
      extraOff38=0;cmp38={false,false,false,strcmp(r{9},'SAMPLED_IN_K_WITNESS'),false,NaN,NaN,NaN,false,0};
      off38=off38+extraOff38;total=max(0,wall44-off38);objectiveRows38(end+1,:)=[{lab,ic,geo,mode,k},cmp38];
      updateRows(end+1,:)={lab,ic,geo,mode,k,rawCount,numel(obs),ev.attempt,ev.changed,ev.reason,ev.ms,ev.B0,ev.score,ev.normalChange_deg};
      if ev.attempt
       for jj35=1:size(ev.plane35,1),a35=ev.plane35(jj35,:);planeRows35(end+1,:)={lab,ic,geo,mode,k,ev.changed,a35(1),a35(2),a35(3),a35(4),a35(5),a35(6),a35(7),a35(8),a35(9)};end
      end
      if ev.changed
       PP=C.SD29.P30;result.predecessorPlans{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'Tick',k,'Plan',PP);
       for io=1:numel(PP.sep),WW=PP.sep{io};[lo36,hi36]=qrange34(WW.n,p.cableDeg);co36=cap30(C,WW,lo36,hi36);if isfield(WW,'cap')&&isfield(WW,'capEnd'),ca36=[WW.cap WW.capEnd];else,ca36=nan(3,1);end;
        for ipart=1:3,shapeRows36(end+1,:)={lab,ic,geo,mode,k,io,ipart,co36(ipart),min(ca36(ipart,:)),max(ca36(ipart,:)),co36(ipart)-min(ca36(ipart,:)),PP.T};end
       end
      end
     else,total=max(0,1000*toc(tt)-off38);end
     if generalMode
      nomRows48(end+1,:)=[{lab,ic,geo,mode,k},nominalAudit48(E,d)];
      aa49=[NaN NaN 0 0 NaN NaN 0];if isfield(d,'proof49'),aa49=d.proof49;end
      proofRows49(end+1,:)=[{lab,ic,geo,mode,k},num2cell([ev.release49,aa49])];
      oo50=nan(1,9);if isfield(d,'optimizer50'),oo50=d.optimizer50;end;mid50=NaN;cost50=NaN;if isfield(d,'u'),mid50=double(isequal(d.u,E.center));end;if isfield(d,'cost'),cost50=d.cost;end;optRows50(end+1,:)=[{lab,ic,geo,mode,k},num2cell([oo50,mid50,cost50])];
      nomRows50(end+1,:)=[{lab,ic,geo,mode,k},nominalAudit50(E,d)];
     end
     last=r{9};ok=ismember(last,{'SAMPLED_IN_K_WITNESS','SAMPLED_RECOVERY','SAMPLED_OUTSIDE_K'})&&isfield(d,'output');if jointMode,ok=strcmp(last,'SAMPLED_IN_K_WITNESS')&&isfield(d,'output');end
     % Test-only phase audit. No diagnostic value feeds the controller.
     if generalMode
      phase40='NO_OBSTACLE_CERT';rem40=0;near40=0;t40=E.C.J33T;num40=0;
      if isPre30(E.C)
       pp40=E.C.SD29.P30;t40=pp40.T;rem40=max(0,pp40.N-E.C.SD29.phase30+1);num40=numel(pp40.sep);
       if num40>0,near40=max(cellfun(@scheduleCount39,pp40.sep));end
       if rem40>0,phase40='ATTITUDE_PREFIX';elseif any(cellfun(@hasPair45,pp40.sep)),phase40='STATE_PAIR';else,phase40='TERMINAL';end
      end
      td40=NaN;cost40=NaN;raw40=NaN;gate40=NaN;next40=NaN;
      if isfield(d,'u')&&numel(d.u)==4,td40=d.u(1);end
      if isfield(d,'cost'),cost40=d.cost;end
      if E.rawOK,raw40=E.raw(1);end
      if isfield(d,'onlineGateMin'),gate40=d.onlineGateMin;end
      if isfield(d,'nextT37'),next40=d.nextT37;end
      [pairCount42,entryTime42]=auditPairState42(E);
      phaseRows40(end+1,:)={lab,ic,geo,mode,k,phase40,rem40,near40,num40,t40,next40,raw40,td40,cost40,gate40,total,ok,isfield(E,'K41'),isfield(d,'earlyExit41')&&d.earlyExit41,pairCount42,entryTime42};
     end

     if preMode
      sensorCertRows(end+1,:)={lab,ic,geo,mode,k,rawCount,numel(obs),retained,mat2str(ids),mat2str(activeID),isPre30(C),ok};
      if mode==6,chartRows(end+1,:)={lab,ic,geo,mode,k,E.trueCondOld31,E.trueCond,E.trueSigma,E.x(21),norm(E.raw,inf),E.exactOK,E.setupError};end
     end
     if k==1,in0=isequal(r{13},true)||isequal(r{13},1);rows(end+1,:)=r;end
     loopRows(end+1,:)=[r,{k,st,ok}];if ~isempty(mm),margins=[margins;mm,repmat({k},size(mm,1),1)];end %#ok<AGROW>
     mx=max(mx,total);miss=miss+(total>1000*H);diff=NaN;wmin=NaN;wok=NaN;bodyEnd=NaN;cableEnd=NaN;groundEnd=NaN;rel=NaN;chart=NaN;worldAuditMs=0;
     if ok
      ap=ap+1;outK=outK+double(~logical(r{13})||~logical(r{44}));viol=viol+double(r{16}<-1e-8||(isfinite(r{17})&&r{17}<-1e-9));if isfinite(r{17}),minH=min(minH,r{17});end;minU=min(minU,r{16});
      diff=norm((d.u-E.raw)./E.scale,inf);mods=mods+(diff>1e-6);maxDiff=max(maxDiff,diff);
      if task==8
       ta=tic;[wmin,wok]=worldAudit26(C,x,d.u,world);worldAuditMs=1000*toc(ta);if isfinite(wmin),minW=min(minW,wmin);end;worldViol=worldViol+double(isfinite(wmin)&&wmin<-1e-9);worldUnknown=worldUnknown+double(~wok);
      end
      xe=d.output.xend;[oth,~]=physicalRows16(xe,C.G16);bodyEnd=oth(1);cableEnd=oth(2);groundEnd=min(oth(3:5));q=xe(19:21);b=rotation03(xe(4:6));rel=-q'*b(:,3);chart=abs(q(3)*(q'*b(:,3)));
     else
      f=compact14(E,d,r,k);f.observedIDs=ids;f.observed=obs;f.world=world;f.obsB28=E.obsB28;f.obsMeta28=E.obsMeta28;f.obsSeed28=E.obsSeed28;result.failureDetails{end+1}=f;
     end
     % Simulation diagnostics only: never pass unobserved world to setup09/trial09.
     for jj=newIDs(:)'
      eLB=NaN;ePsiLB=NaN;if ~legacy&&k>1,eLB=prevLB;[env0,~,~]=unseenBound27(C,x);ePsiLB=p.lambda*eLB-norm(x(7:9))-env0*norm(cross(x(22:24),x(19:21)));end
      try,[eh,ed,~,esc]=h07(x,C,world(jj),geo,6:8);eh=eh(6:8);ed=ed(6:8);esc=esc(6:8);ep=ed+p.lambda*eh;entryOK=all(eh./esc>=-1e-10)&&all(ep./(p.lambda*esc)>=-1e-10);[mh,~]=h07(x,C,world(jj),1,6:8);entries(end+1,:)={lab,ic,geo,mode,k,jj,min(eh),min(ep),min(mh(6:8)),entryOK,norm(x(7:9)),norm(cross(x(22:24),x(19:21))),true,eLB,ePsiLB,entryB28(E,ids,jj),entryB28(E,ids,jj)>=-1e-9&&E.obsValid28};
      catch,entries(end+1,:)={lab,ic,geo,mode,k,jj,NaN,NaN,NaN,false,norm(x(7:9)),norm(cross(x(22:24),x(19:21))),false,eLB,ePsiLB,NaN,false};end
     end
     [env,delta,lb]=unseenBound27(C,x);prevLB=lb;safety(end+1,:)={lab,ic,geo,mode,k,numel(world)-numel(ids),sensor_ms,env,delta,lb,~legacy,ok};
     b0=mn10(E.obsB28);be=NaN;hold=NaN;ev=false;tg=mn10(target18(E.obsB28,C,28));if isfield(d,'output'),be=mn10(d.output.bend);ev=d.output.recoveryOKend;hold=mn10(d.output.planeHold28);end
     reserveRows(end+1,:)={lab,ic,geo,mode,k,last,ok,b0,tg,be,E.obsValid28,ev,hold,numel(ids)};
     ticks(end+1,:)={lab,ic,S.name,geo,pol,mode,k,last,ok,numel(world),rawCount,newCount,st,r{31},r{32},total,worldAuditMs,diff,wmin,wok,bodyEnd,cableEnd,groundEnd,rel,chart,E.groundValid24,E.trueCond,E.expCond,mat2str(ids),min(inputMargin06(E.raw,p)),r{25}}; %#ok<AGROW>
     if isPre30(C)&&~generalMode
      if jointMode,[bb,va,uw,me]=jointCert33(x,C,C.SD29.phase30);br=bb(6:end);[gw,hw]=jointGate33(E,uw);else,[br,va,~,uw,me]=cert30(x,C,C.SD29.phase30);[gw,hw]=gate30(x,uw,C,C.SD29.phase30);end;preTicks(end+1,:)={lab,ic,geo,mode,k,C.SD29.phase30,min(br),va,min(gw),min(hw),ok,me(1,4),me(1,5)};
     end
     if jointMode
      % Offline audit of the SAME common existence input at every attempted tick.
      % Separate physical/terminal margins, even before obstacle detection.
      wrows=nan(4,2);wmn=NaN;wit=E.obsSeed28;Tstar=NaN;phase=0;
      if ~isempty(wit),Tstar=wit(1);try,[wg,~,wrows]=jointGate33(E,wit);wmn=min(wg);catch,end;end
      if isPre30(C),phase=C.SD29.phase30;end
      jointWitnessRows(end+1,:)={lab,ic,geo,mode,k,phase,Tstar,all(E.jointValid32),wmn,wrows(1,2),wrows(2,2),wrows(3,2),wrows(4,2),ok,wmn>=-1e-9};
      % Groupwise diagnostic of common certificate margins.
      j0=E.jointB32;valid0=E.jointValid32;jj=nan(4,2);if ~ok,try,[~,~,jj]=jointGate32(E,S1,E.up,4);catch,end;end
      sel=nan(4,2);if isfield(d,'output'),sel=d.output.jointMargins32;end
      ow=nan(4,2);if ~ok&&~isempty(E.obsSeed28),try,[~,~,ow]=jointGate32(E,S1,E.obsSeed28,4);catch,end;end
      jointRows(end+1,:)={lab,ic,geo,mode,k,last,ok,min(j0(1)),min(j0(2)),min(j0(3:5)),mn10(j0(6:end)),valid0(1),valid0(2),valid0(3),valid0(4),sel(1,1),sel(2,1),sel(3,1),sel(4,1),sel(1,2),sel(2,2),sel(3,2),sel(4,2),mn10(ow(isfinite(ow)))};
      if ~ok&&~isempty(result.failureDetails),result.failureDetails{end}.jointInitialB=j0;result.failureDetails{end}.jointValid=valid0;result.failureDetails{end}.jointPreviousMargins=jj;result.failureDetails{end}.jointObstacleWitnessMargins=ow;end
     end
     if generalMode
      tn=NaN;tf=false;if isfield(d,'nextT37'),tn=d.nextT37;tf=true;end
      flexRows37(end+1,:)={lab,ic,geo,mode,k,phase,Tstar,tn,r{26},tf,ok,r{30}};
      if isfield(d,'nextNormals38'),for io=1:size(d.nextNormals38,2),W38=C.SD29.P30.sep{io};n38=d.nextNormals38(:,io);normalRows38(end+1,:)={lab,ic,geo,mode,k,io,acosd(max(-1,min(1,W38.n'*n38))),n38(1),n38(2),n38(3),ok};end;end
     end
     if generalMode&&isfield(d,'onlineGateMin')&&isPre30(C)&&C.SD29.phase30<=C.SD29.P30.N&&~(isfield(d,'earlyExit41')&&d.earlyExit41)
      for io=1:numel(C.SD29.P30.sep),W39=C.SD29.P30.sep{io};if isfield(W39,'near39'),scheduleRows39(end+1,:)={lab,ic,geo,mode,k,io,0,0,0,true,ok,d.onlineGateMin};end;end
     end
     if generalMode&&isfield(d,'nextSchedules39')
      for io=1:numel(d.nextSchedules39),Wold=C.SD29.P30.sep{io};Wnew=d.nextSchedules39{io};oldM=scheduleCount39(Wold);newM=scheduleCount39(Wnew);scheduleRows39(end+1,:)={lab,ic,geo,mode,k,io,oldM,newM,norm(Wold.n-Wnew.n),hasPair45(Wnew),ok,d.onlineGateMin};end
     end
     if ~ok,break;end
     if generalMode&&isfield(d,'earlyExit41')&&d.earlyExit41,C.SD29.phase30=C.SD29.P30.N+1;end
     if generalMode&&isfield(d,'nextSchedules39'),C=commitSchedules39(C,d.nextSchedules39);
      for io=1:numel(d.nextSchedules39),le=partLeaves45(d.nextSchedules39{io});for ipart45=1:3,W45=le{ipart45};partRows45(end+1,:)={lab,ic,geo,mode,k,activeID(io),ipart45,W45.n(1),W45.n(2),W45.n(3),isfield(W45,'near39'),isfield(d.nextSchedules39{io},'part45'),d.onlineGateMin};end;end
     end
     if generalMode&&isfield(d,'nextT37'),C=commitT37(C,d.nextT37);end
     if generalMode&&isfield(d,'nextNormals38'),C=commitNormals38(C,d.nextNormals38);end
     u=d.u;x=d.output.xend;
     if trajOn,assert(~isempty(next46),'Missing prior-hold packet');next46.physicalApplicationCommitted=true;prev46=next46;end
     if preMode
      % Offline tracking/pass diagnostic only; never feed true world into CBF.
      qf=x(19:21);Rr=rotation03(x(4:6));posL=x(13:15);velL=x(16:18);rf=reference10(ref,k*H);ax=rr(1:3,2);if trajOn,ax=before46(5:7);end;ax=ax/max(norm(ax),eps);op=world(1).p;progress=ax'*(posL-op);if generalMode,progress=min(ax'*(posL-[world.p]));end;
      flightRows(end+1,:)={lab,ic,geo,mode,k,posL(1),posL(2),posL(3),velL(1),velL(2),velL(3),norm(posL-rf(1:3,1)),progress,acosd(max(-1,min(1,Rr(3,3)))),acosd(max(-1,min(1,-qf(3)))),retained};
      if generalMode,ax0=ref.rr(1:3,2);ax0=ax0/max(norm(ax0),eps);err36=posL-rf(1:3,1);perp36=err36-ax0*(ax0'*err36);deviationRows36(end+1,:)={lab,ic,geo,mode,k,norm(perp36),abs(err36(3)),norm(err36),ax0'*err36,norm(velL-rf(1:3,2))};passmargin=Inf;for oj=1:numel(world),for partIndex34=1:3,part=C.parts(partIndex34);Qi=part.base+part.d*qf*qf';hpass=ax0'*(posL-part.s*qf-world(oj).p)-sqrt(ax0'*Qi*ax0)-sqrt(ax0'*world(oj).Q*ax0)-p.clear;passmargin=min(passmargin,hpass);end;end;passRows(end+1,:)={lab,ic,geo,mode,k,passmargin,passmargin>=0,norm(posL-rf(1:3,1)),ax0'*velL,numel(world)};end
     end
     if isPre30(C),C.SD29.phase30=min(C.SD29.P30.N+1,C.SD29.phase30+1);end
    catch ME
     last='ERROR';result.errors{end+1}=sprintf('%s %d %s m%d tick%d: %s',lab,ic,S.name,mode,k,getReport(ME,'extended','hyperlinks','off'));break;
    end
   end
   if isinf(minH),minH=NaN;end;if isinf(minU),minU=NaN;end;if isinf(minW),minW=NaN;end
   poserr=NaN;if ~strcmp(ref.kind,'INPUT_STRESS'),rf=reference10(ref,ap*H);poserr=norm(x(13:15)-rf(1:3,1));end
   runs(end+1,:)={lab,ic,tag,S.name,geo,pol,mode,nTick,ap,last,in0,outK,viol,worldViol,worldUnknown,minH,minW,minU,mods,maxDiff,poserr,mx,miss}; %#ok<AGROW>
   gg=guard29('report');guardRows(end+1,:)={lab,ic,geo,mode,gg.box,gg.invalid,gg.jac};if ~isempty(gg.events),result.guardEvents{end+1}=struct('Param',lab,'Case',ic,'Geometry',geo,'Mode',mode,'events',{gg.events});end
   fprintf('%s case%d %s mode%d %d/%d %s (detected ticks %d)\n',lab,ic,S.name,mode,ap,nTick,last,seenCount);
  end
 end
end
names={'Param','Case','Scenario','Constraint','Geometry','Policy','Mode','Solver','Status','InitialH','InitialPsi','InitialCap','InitialInK','BoundaryRateImpossible','BoundaryAccelImpossible','SelectedInputMargin','MinH','EndH','EndPsi','MinSelectedF','EndCap','MinTestResidual','MinOtherPhysicalH','BodyDomainMin','TensionDiagnostic','T','TauX','TauY','TauZ','Cost','Solve_ms','Verify_ms','Exitflag','Evaluations','SourceInputError','TrueJetError','TrueResidualError','VsError','VirtualTargetError','RefineDiff','InverseFailures','NominalMapError','MaxFInitial','EndInK'};
result.normalNominal55=tab07(normalRows55,{'Param','Case','Geometry','Mode','Tick','Attempt','NewNormals','Accepted','OldMin','NewMin','ProofT_N','Extra_ms','Vfd_ms','FromJet_ms'});
result.optimizer50=tab07(optRows50,{'Param','Case','Geometry','Mode','Tick','SQPIterations','FullStepAccepted','BatchCalls','BatchGateColumns','BatchAccepted','Batch_ms','Stalled','QPDirectionUnavailable','CostDecrease','FinalMidpoint','FinalCost'});
result.nominalAudit50=tab07(nomRows50,{'Param','Case','Geometry','Mode','Tick','RawInBox','Compared','ProofT_N','OldGate','NewGate','OldHold','NewHold','OldBodyEnd','NewBodyEnd'});
result.momentumAudit50=tab07(momentumRows50,{'Param','Cases','MaxNewMinusOld','ZeroTorqueError'});
result.proofSelection49=tab07(proofRows49,{'Param','Case','Geometry','Mode','Tick','ReleaseAttempt','ReleaseOldT_N','ReleaseNewT_N','ReleaseEvaluations','ReleaseCommitted','Release_ms','SelectedProofBefore_N','SelectedProofAfter_N','LowerProofCandidates','LowerProofAccepted','BeforeMinRow','AfterMinRow','Selection_ms'});
result.nominalAudit48=tab07(nomRows48,{'Param','Case','Geometry','Mode','Tick','RawInBox','ActualCorrectionInf','Compared','ProofT_N','OldGateMin','NewGateMin','OldHoldMin','NewHoldMin','OldBodyEnd','OldCableEnd','OldGroundEnd','OldObstacleEnd','NewGroundEnd','NewObstacleEnd'});
result.reuseAudit44=tab07(reuseRows44,{'Param','PrefixCandidates','ExactRowDifference'});
result.partPlane45=tab07(partRows45,{'Param','Case','Geometry','Mode','Tick','ObjectID','PartIndex','Nx','Ny','Nz','Pair','DifferentPartCertificates','GateMin'});result.partAudit45=tab07(auditRows45,{'Param','BatchCandidates','MaxScalarBatchError'});
result.efficiency44=tab07(effRows44,{'Param','Case','Geometry','Mode','Tick','Nominal_ms','SourceAudit_ms','InverseAudit_ms','MemoHits','CandidateEvaluations','BoxProjectionOptimalA','ScorePrunedCandidates','RefreshSkippedAtBoxOptimum','CertificateSearch','WallThroughTrial_ms','ExcludedTestAudit_ms','TerminalGroundCoordinate45','SelectedGroundThrustFloor45_N'});
result.generatedAudit39=tab07(generatedAuditRows39,{'Param','D1SourceRelativeError','D1PolynomialRelativeError','D1JacobianRelativeError','TerminalBatchError','Preflight_ms','BatchCases41','ScalarBrakeCases41','SavedReplayCount41','SavedReplayWitnessMin41'});
result.schedule39=tab07(scheduleRows39,{'Param','Case','Geometry','Mode','Tick','ObjectIndex','PreviousTicks','NextTicks','TailNormalChange','StatePairActive42','Applied','OnlineGateMin'});
result.objectiveSelection38=tab07(objectiveRows38,{'Param','Case','Geometry','Mode','Tick','Eligible','Attempt','Admitted','OldFeasible','NewFeasible','OldCost','NewCost','BoxCostLowerBound','NewSelected','ExtraOnline_ms'});
result.normalDecision38=tab07(normalRows38,{'Param','Case','Geometry','Mode','Tick','ObjectIndex','AngleChange_deg','Nx','Ny','Nz','Applied'});
result.flexCertificate37=tab07(flexRows37,{'Param','Case','Geometry','Mode','Tick','Phase','OldTstar','NextTstar','AppliedT','JointThrustVariable','Applied','Objective'});
result.shapeCertificate36=tab07(shapeRows36,{'Param','Case','Geometry','Mode','Tick','ObjectIndex','PartIndex','OldGlobalCap_m','MinNewCap_m','MaxNewCap_m','MaxReduction_m','Tstar'});
result.deviation36=tab07(deviationRows36,{'Param','Case','Geometry','Mode','Tick','CrossTrack_m','VerticalError_m','PositionError_m','AlongTrackError_m','VelocityError_mps'});
result.planeOptimization35=tab07(planeRows35,{'Param','Case','Geometry','Mode','Tick','CertificateAccepted','ObjectIndex','ReserveBefore_m','ReserveAfter_m','AngleChange_deg','Evaluations','Search_ms','Exitflag','AccelBefore','AccelAfter'});
result.trajectory46=tab07(trajRows46,{'Param','Case','Geometry','Mode','Tick','PreviousMode','CorrectionMode','PreviousPacketValid','PreviousActive','PreviousReturnGate','PhysicalEvent','GateReason','CorrectionReason','ReturnBlocked','ReturnAllowed','QuietCount','PositionCorrection_m','VelocityCorrection_mps','BasePositionError_m','CorrectedPositionError_m','ObservedCount','Trajectory_ms','PreviousPhysicalDeltaInf','PreviousBaselineT','PreviousBaselineTauX','PreviousBaselineTauY','PreviousBaselineTauZ','PreviousAppliedT','PreviousAppliedTauX','PreviousAppliedTauY','PreviousAppliedTauZ'});
result.trajectoryEventAudit46=tab07(eventAudit46,{'Param','Cases','MaxError'});result.trajectoryPacket46=tab07(packetRows46,{'Param','Case','Geometry','Mode','Tick','PacketPrepare_ms','NominalFeasible'});
result.trajectoryJet46=tab07(jetRows46,[{'Param','Case','Geometry','Mode','Tick'},arrayfun(@(j)sprintf('Before%02d',j),1:28,'UniformOutput',false),arrayfun(@(j)sprintf('After%02d',j),1:28,'UniformOutput',false)]);
result.trajectoryCalibration46=tab07(calRows46,{'Param','Method','Rank','NullSensitivity','FirstSensitivity','Rho','DerivativeRefinement','Prepare_ms'});
result.passAudit34=tab07(passRows,{'Param','Case','Geometry','Mode','Tick','FullSystemForwardClearance_m','AllPartsBeyondAllObstacles','PositionError_m','ForwardLoadSpeed_mps','WorldCount'});result.recovery45=recoveryAudit45(result.passAudit34,result.deviation36,H);
result.certificateUpdates34=tab07(updateRows,{'Param','Case','Geometry','Mode','Tick','RawObserved','ActiveObserved','Attempt','Changed','Reason','Update_ms','Reserve','Score','NormalChange_deg'});
result.jointWitness33=tab07(jointWitnessRows,{'Param','Case','Geometry','Mode','Tick','Phase','Tstar','InCommonSet','WitnessMinRow','BodyEndRow','CableEndRow','GroundEndRow','ObstacleEndRow','Applied','WitnessPass'});
result.jointAudit=tab07(jointRows,{'Param','Case','Geometry','Mode','Tick','Status','Applied','BodyB0','CableB0','GroundB0','ObstacleB0','CommonDomainBody','CommonDomainCable','CommonDomainGround','CommonDomainObstacle','BodyHoldLower','CableHoldLower','GroundHoldLower','ObstacleHoldLower_m','BodyEndRow','CableEndRow','GroundEndRow','ObstacleEndRow','CommonWitnessMinOnFailure'});
result.sensorCertificate=tab07(sensorCertRows,{'Param','Case','Geometry','Mode','Tick','RawObservedCount','ActiveCertificateCount','RetainedAfterRangeExit','RawObservedIDs','CertificateID','CertificateActive','Applied'});
result.chartScaling=tab07(chartRows,{'Param','Case','Geometry','Mode','Tick','OldObjectiveScaledCond','ChartScaledCond','ChartSigmaMin','Qz','RawInputInfNorm','ChartAvailable','SetupError'});
result.flightProgress=tab07(flightRows,{'Param','Case','Geometry','Mode','Tick','LoadX','LoadY','LoadZ','LoadVx','LoadVy','LoadVz','PositionError','LoadProgressBeyondObstacleCenter','BodyTilt_deg','CableTilt_deg','RetainedAfterRangeExit'});
result.predecessorAdmission=tab07(preRows,{'Param','Case','Geometry','Mode','DetectionTick','Admitted','Reason','Plan_ms','PrefixTicks','DwellTicks','Tstar','TerminalAccelLower','TerminalRateRadius','TerminalRotationRadius','InitialReserve_m','AxisIndex'});result.predecessorTicks=tab07(preTicks,{'Param','Case','Geometry','Mode','Tick','Phase','Reserve_m','InCertificate','WitnessMinScaledRow','WitnessMinHold_m','Applied','RateError','RotationError'});result.trials=tab07(rows,names);result.loop=tab07(loopRows,[names,{'Tick','SetupSelectedMode_ms','Applied'}]);result.margins=tab07(margins,{'Param','Case','Scenario','ConstraintGroup','Geometry','Policy','Mode','Solver','ConstraintRow','InitialH','InitialRate','MinH','EndH','EndPsi','MinF','EndCap','Scale','Tick'});
result.loopSummary=tab07(runs,{'Param','Case','Scenario','Constraint','Geometry','Policy','Mode','RequestedTicks','AppliedTicks','LastStatus','InitialInK','AppliedOutsideK','PhysicalOrBoxViolations','WorldH01Violations','WorldAuditUnknown','MinAppliedH','MinWorldH01_m','MinAppliedInputMargin','ModifiedTicks','MaxInputDiff','FinalPositionError','MaxTotal_ms','DeadlineMisses'});
result.runtimeAudit=tab07(ticks,{'Param','Case','Constraint','Geometry','Policy','Mode','Tick','Status','Applied','WorldCount','ObservedCount','NewlyObserved','Setup_ms','Solve_ms','Verify_ms','OnlineTotal_ms','WorldAudit_ms','InputDiff','WorldH01_m','WorldAuditOK','BodyEndH','CableEndH','GroundEndMin_m','MinusQdotB_End','HLCChartAbsEnd','GroundCTDomainValid','D3Cond','D2Cond','ObservedIDs','RawInputMargin','TensionMin'});
result.sensorEntries=tab07(entries,{'Param','Case','Geometry','Mode','Tick','ObjectID','EntryH','EntryPsi','EntryH01_m','EntryInP2','BodySpeed_mps','CableRate_radps','AuditOK','EntryH01LowerFromPreviousUnseen_m','EntryH01PsiLowerFromPreviousUnseen_mps','EntryB28_m','EntryInP28'});result.sensorSafety=tab07(safety,{'Param','Case','Geometry','Mode','Tick','UnseenCount','Sensor_ms','EnvelopeRadius_m','BodyTravelUpper_m','UnseenH01Lower_m','ShapeRuleApplicable','Applied'});result.preparation=tab07(prep,{'Param','Prepare_ms'});result.sdTerminalAudit=tab07(proofRows,{'Param','Sample','InitialS','Smax','Rho','AngleReserve','InitialA','EndA','InitialB','EndB','BoundH','NumericMinH','ContractionSlack','InputMargin','TensionLowerDiagnostic','AnalyticRateMargin','AnalyticAccelLower','AnalyticHoldLower','AnalyticEndH','AnalyticEndBrakeMargin','Pass'});result.sdPrefixAudit=tab07(prefixRows,{'Param','Geometry','Tick','Phase','DetectionTick','InitialH','HoldLower','EndH','InitialV','EndV','TerminalA','TerminalB','RotationError','RateError','InputMargin','TensionLowerDiagnostic','Pass'});result.sdAdmission=tab07(admissionRows,{'Param','Geometry','DetectionTick','SteerTicks','InitialEnvelopeH','InitialV','AnalyticMinPrefixH','AnalyticEndH','AnalyticEndVLower','TerminalALower','AnalyticTerminalB','Admitted'});result.guardAudit=tab07(guardRows,{'Param','Case','Geometry','Mode','GrossBoxCandidates','InvalidStates','InvalidJacobianArguments'});result.obstacleReserve=tab07(reserveRows,{'Param','Case','Geometry','Mode','Tick','Status','Applied','InitialB_m','TargetB_m','EndB_m','InitialWitnessDomain','EndWitnessDomain','PlaneHoldLower_m','ObservedCount'});result.phaseAudit40=tab07(phaseRows40,{'Param','Case','Geometry','Mode','Tick','CertificatePhase','AttitudePrefixRemaining','FinitePlaneRemainingMax','CertificateObstacleCount','CurrentTstar','NextTstar','NominalThrust','SelectedThrust','SelectedCost','GateMin','OnlineTotal_ms','Applied','DirectTailTestEligible41','EarlyDirectTailCommitted41','StatePairCount42','MaxDerivedEntry_s42'});out=tempname;mkdir(out);cl=onCleanup(@()clean02(out)); %#ok<NASGU>
result.admission53=tab07(admissionRows53,{'Param','Case','Geometry','Mode','Tick','ObservedCount','ExtensionAttempt','ExtensionAccepted','LibraryCalled','RankedCandidates','GeometryEvaluated','AdmissionOK','Reason','Update_ms','CandidateBuild_ms','GeometryPhase_ms','OrientationBuilds','OrientationCacheHits'});
result.cbfRuntime56=tab07(cbfRows56,{'Param','Case','Geometry','Mode','Tick','Status','CBFWall_ms','ExcludedTrialAudit_ms','CBFOnline_ms','Sensor_ms','HLCNominal_ms','Update_ms'});
result.pathMetrics47=pathMetrics47(result.flightProgress,result.passAudit34,result.cases,H,generalMode);
for n={'cbfRuntime56','normalNominal55','admission53','optimizer50','momentumAudit50','nominalAudit50','proofSelection49','nominalAudit48','pathMetrics47','trajectory46','trajectoryJet46','trajectoryCalibration46','trajectoryEventAudit46','trajectoryPacket46','recovery45','partPlane45','partAudit45','reuseAudit44','efficiency44','phaseAudit40','generatedAudit39','schedule39','objectiveSelection38','normalDecision38','flexCertificate37','shapeCertificate36','deviation36','planeOptimization35','passAudit34','certificateUpdates34','jointWitness33','jointAudit','trials','loop','margins','loopSummary','runtimeAudit','preparation','sensorConfigurations','sensorEntries','sensorSafety','sensorKernelAudit','obstacleReserve','sdTerminalAudit','sdPrefixAudit','sdAdmission','guardAudit','predecessorAdmission','predecessorTicks','sensorCertificate','chartScaling','flightProgress'},writetable(result.(n{1}),fullfile(out,[n{1} '.csv']));end
save(fullfile(out,'result.mat'),'result','-v7.3');fid=fopen(fullfile(out,'status.txt'),'w');assert(fid>=0);fprintf(fid,'REV056: original finite library, conservative quadratic-score lower bound, lazy detailed tube and geometry; ranked count now includes descriptors before tube screening. No HLC/trajectory or hard-row changes; no deadline claim.\n');fprintf(fid,'REV055: only receding obstacle nominal re-certification using analytic cone-constrained normal; strict full gate, same actual input and proof thrust, no added SQP. Lazy rotations and no optional fminsearch refinement in detected-set mode. HLC substage timings. No deadline claim.\n');fprintf(fid,'REV054: tighter analytic angular contraction and arc of the same ZOH witness; reuse thrust-independent candidate rotation data. Ground and obstacle terminal rows retained, no new optimizer or trajectory correction. No deadline claim.\n');fprintf(fid,'REV053: current common certificate extension first; ranked exact library geometry only when admission needs it. No additional online optimizer, no trajectory-law change, no deadline claim.\n');fprintf(fid,'REV052: focused/general detected-set conditional safety only; unseen one-hold bound diagnostic, NOT a global safety claim. Full certificate library only at new detection, direct zero-cost refresh allowed. A standard SQP backtracking; D1 REV051 descent retained. Existing HLC, motion correction, constraints and proof equations unchanged. No deadline guarantee.\n');fprintf(fid,'REV051: corrected elementwise batched momentum work bound; expanded preflight before proof selection. No control-law change from intended REV050.\n');fprintf(fid,'REV050: energy-identity angular momentum endpoint enclosure, same terminal family; cost-conditioned D1 QP and bounded exact nonlinear batched descent (one SQP, no extra solver). No global optimum or deadline theorem.\n');fprintf(fid,'REV049: same applied input and primary objective; bounded lower proof-thrust batch and certified physical-only release; no new hard constraint. REV048: directional ZOH endpoint/hold attitude and actual-thrust cable energy bounds; same terminal set and original REV046 trajectory law. Offline nominalAudit48 uses identical candidate and proof thrust; not global feasibility.\n');fprintf(fid,'REV046 trajectory method %s; archived step law, prior committed ZOH packet, current observed geometry. Trajectory time included online. No tracking or new-obstacle theorem.\n',trajMethod);fprintf(fid,'REV045 %s, H=%g, nt=%d. A/D1 only (original modes 1,4). Conditional common ZOH certificate test, not general joint invariance.\n',scope,H,nt);fprintf(fid,'REV045: terminal independent part planes and exact ground-thrust coordinate; same common input and thrust; no additional decision dimensions. Prefix unchanged. Recovery metrics offline only.\n');fprintf(fid,'REV044: shared nominal, exact A box optimum, score-pruned rejected refreshes, per-tick prefix cache and exact candidate memo. Original-source regression and D1 inverse diagnostics excluded separately; efficiency44 records wall time. No change to hard rows.\n');fprintf(fid,'REV043: current snapshot only in focused/general scopes, direct zero-cost admission, tighter angular arc, direct successor thrust during prefix. REV042: state-dependent two-plane reserve, analytic hold union, no finite-plane clock. Old attitude admission tube remains; direct admission to terminal set allowed. Skip planned refresh if nominal is certified; one SQP, embedded numeric evaluators, no global optimum or progress claim. REV037: candidate-dependent next certificate thrust in terminal phase, cable energy comparison bound, same A/D1 objective. REV036: time-dependent cable-cone shape support and dynamic terminal cone; 1e-6 m geometry buffer (not interval arithmetic). Reference-derived thrust candidate. Unit normal continuous local reserve refinement on best admitted plan; finite proof library remains. Failed admission time in certificateUpdates34 and loopSummary. No global optimality or deadline claim.\n');if generalMode,fprintf(fid,'GENERAL34: shared arbitrary-axis tube and per-object plane; conditional certificate, finite library, no admission/mission progress guarantee.\n');end;if jointMode,fprintf(fid,'Common body/cable energy and ground/obstacle prefix and terminal certificate; old individual P12/P25/P26 are preserved but their distinct terminal targets are not hard rows. Exact-model analytic rows, numerical plant verification.\n');end;fprintf(fid,'10m regression sensor; native geometry and focused_sensor5_multi use 5m. Current snapshot includes whole detected objects. P28 per-object common CT witness, analytic fixed plane ZOH physical bound, numerical terminal B. P28 recursive feasibility still unproved. Legacy SD_PREDECESSOR uses analytic prefix/tail rows in same SQP; single static observed obstacle only. Exact arithmetic theorem, numerical implementation audit. No new hard tension bound.\n');fprintf(fid,'All six input maps retained. D3 obstacle anchor independent of P26; one fixed chart each tick. World audit offline. P12/P25/P26 source retained, not individually imposed in joint33.\n');fprintf(fid,'Focused/general scopes use strictly current observations; only archived legacy scopes may retain snapshots. No unseen admission guarantee. D3 chart scale independent of unchanged nominal objective. Regression is a selected subset, not global proof.\nOne-step rows %d, evaluated ticks %d, runs %d, errors %d.\n',height(result.trials),height(result.loop),height(result.loopSummary),numel(result.errors));for j=1:numel(result.errors),fprintf(fid,'%s\n',result.errors{j});end;fclose(fid);
files=dir(out);z=fullfile(out,'archive.zip');zip(z,{files(~[files.isdir]).name},out);if strcmp(scope,'all'),name='HLC_FLAT_CBF_TEST_REV056_RESULTS.zip';else,name=['HLC_FLAT_CBF_TEST_REV056_' upper(scope) '_RESULTS.zip'];end;name=strrep(name,'_RESULTS.zip',['_TRAJ_' trajMethod '_RESULTS.zip']);dest=fullfile(root,name);[ok,msg]=movefile(z,dest,'f');assert(ok,msg);fprintf('Results: %s\n',dest);
end

function [x,u,rr,ref,world,tag]=caseObs26(C,ic)
p=C.p;if ic<300,[x,u,rr,world,tag]=case07(C,ic,true);else
 [x,u,rr,~,~]=case07(C,1);q=x(19:21);pl=x(13:15);v=zeros(3,1);O=struct('Q',diag([.16,.21,.26].^2),'amin',.16,'p',zeros(3,1),'shift',0,'targetPart',3);
 switch ic
  case 301,tag='LOAD_Z_DOWN_APPROACH';n=[0;0;-1];v=[0;0;-.5];gap=.25;part=3;
  case 302,tag='SENSOR_ENTRY_X';n=[1;0;0];v=[1;0;0];gap=.30;part=1;
  case 303,tag='LOAD_Y_APPROACH';n=[0;1;0];v=[0;.6;0];gap=.25;part=3;
  case 304,tag='FAR_X_4MPS';n=[1;0;0];v=[4;0;0];gap=.25;part=3;
  case 308,tag='FAR_Y_4MPS';n=[0;1;0];v=[0;4;0];gap=.25;part=3;
  case 305,tag='FAR_DOWN_3MPS';n=[0;0;-1];v=[0;0;-3];gap=.25;part=3;x([3 15])=x([3 15])+12.5;pl=x(13:15);
  case 306,tag='FAR_MULTI_SENSOR_COST';n=[1;0;0];v=zeros(3,1);gap=.25;part=1;
  otherwise,error('Unknown obstacle scenario');
 end
 g=C.parts(part);O.targetPart=part;Q=g.base+g.d*q*q';O.p=pl-g.s*q+supportpoint(Q,n)+supportpoint(O.Q,n)+(p.clear+gap)*n;
 if ic==302,O.p=x(1:3)+2.60*n;elseif ic>=304,O.p=x(1:3)+11.20*n;end
 % Synthetic world construction only; never used by optimizer as future information.
 if ~ismember(ic,[302 304 305])
  shift=0;for j=1:3,g=C.parts(j);Q=g.base+g.d*q*q';sp=support(Q,n)+support(O.Q,n);need=max(sp+p.clear,sp*(1+p.clear/(g.amin+O.amin)))+.015;shift=max(shift,need-n'*(O.p-(pl-g.s*q)));end;O.p=O.p+shift*n;O.shift=shift;
 end
 x(7:9)=v;x(16:18)=v;rr(1:3,1)=pl;rr(1:3,2)=v;world=O;
 if ic==306
  % Fixed clutter: 2.5m sees 0, 5m sees 1, 10m sees 3 objects at hover.
  D=[3.5 0 -9.5;0 6.5 0;0 0 0];world=repmat(O,1,3);for j=1:3,world(j).p=x(1:3)+D(:,j);end
 end
end
ref=struct('kind','POLY','rr',rr,'radius',0,'rate',0,'height',0,'center',[0;0]);
end

function [obs,ids]=observe27(world,x,p,legacy)
% Original ra_sim_sensor_detect semantics for each synthetic single-ellipsoid object.
% Q is its full shape matrix; eigenvectors recover axes and SO(3) orientation.
hit=false(1,numel(world));for j=1:numel(world)
 if legacy,hit(j)=norm(world(j).p-x(1:3))<=p.sensor;else,hit(j)=hit27(world(j),x(1:3),p.sensor);end
end
% Native sensor: any approximation part intersects => all parts of that object.
% Synthetic fixtures without objectName are separate one-part objects.
if ~isempty(world)&&isfield(world,'objectName'),names={world.objectName};assert(all(~cellfun(@isempty,names)),'Empty obstacle name');hit=ismember(names,unique(names(hit),'stable'));end
ids=find(hit);ids=reshape(ids,1,[]);if isempty(ids),ids=[];end;obs=world(ids);
end
function hit=hit27(O,pD,radius)
[V,d]=eig((O.Q+O.Q')/2,'vector');assert(all(d>0));a=sqrt(d);if det(V)<0,V(:,1)=-V(:,1);end
radialDistance=norm(O.p-pD);tol=64*eps(max([1;radialDistance;radius;a]));
if radialDistance>radius+max(a)+tol,hit=false;elseif radialDistance<=radius+min(a)+tol,hit=true;else,hit=pointEllipsoid27(pD,O.p,V,a)<=radius+tol;end
end
function rows=checkSensor27()
% Boundary, between enclosing/inscribed spheres, and rotated ellipsoid cases.
a=[.16;.21;.26];R=[cos(.6),-sin(.6),0;sin(.6),cos(.6),0;0,0,1];O=struct('Q',R*diag(a.^2)*R','p',zeros(3,1));rows=cell(0,5);
for rad=[2.5 5 10],for j=1:3,for off=[-1e-4,0,1e-4]
 x=(rad+a(j)+off)*R(:,j);expected=off<=0;actual=hit27(O,x,rad);rows(end+1,:)={sprintf('AXIS%d_%+.4g',j,off),rad,expected,actual,expected==actual};
end,end
 % Outer sphere overlaps, actual narrow-axis ellipse does not.
 x=(rad+.20)*R(:,1);actual=hit27(O,x,rad);rows(end+1,:)={'OUTER_SPHERE_FALSE_POSITIVE',rad,false,actual,~actual};
end
assert(all(cell2mat(rows(:,5))),'Sensor kernel boundary audit failed');
end
function [D,delta,lower]=unseenBound27(C,x)
% Static unseen object at current sample: distance to its solid > R.
% Exact taut unit-q dynamics and actual input box, no validated state-error enclosure.
% Bound body displacement over one hold, and enclose all three parts about pQ.
p=C.p;H=C.H;M=p.m+p.ml;D=max([p.rQ,p.L+p.rL,p.L+p.rC]);
w=norm(cross(x(22:24),x(19:21)))+p.Tmax*H/(p.m*p.L);
A=p.g+p.Tmax/p.m+p.L*p.ml/M*w^2;delta=norm(x(7:9))*H+.5*A*H^2;
lower=p.sensor-D-p.clear-delta;
end

function d = pointEllipsoid27(point, center, R, axesLength)
%RA_SIM_SENSOR_ELLIPSOID_POINT_DISTANCE Euclidean distance point -> solid ellipse.
% Exact convex-distance formula, evaluated by a scalar monotone root.
% Solid E={center+R*diag(a)*u : norm(u)<=1}. No bounding-sphere
% false positive is accepted by this function.
point=double(point(:));center=double(center(:));a=double(axesLength(:));
if numel(point)~=3 || numel(center)~=3 || numel(a)~=3 || ...
        any(~isfinite([point;center;a])) || any(a<=0) || ...
        ~isequal(size(R),[3,3]) || any(~isfinite(R(:)))
    error('RaSensor:InvalidEllipsoid','Invalid point, center, or semiaxes.');
end
if norm(R'*R-eye(3),'fro')>1e-6 || det(R)<0.999999
    error('RaSensor:InvalidRotation','Ellipsoid rotation must be SO(3).');
end
y=R'*(point-center);
if sum((y./a).^2)<=1
    d=0; return
end
b=a.^2;
% Closest point x_i = a_i^2*y_i / (a_i^2+lambda).
% For an outside point, lambda>0 and
% f(lambda)=sum((a_i*y_i/(a_i^2+lambda))^2)-1=0.
lo=0;
hi=max(b);
while sum((a.*y./(b+hi)).^2)>1
    hi=hi*2;
    if ~isfinite(hi)
        error('RaSensor:DistanceOverflow','Ellipsoid distance overflow.');
    end
end
% 65 iterations bring double-precision root error below useful tolerance.
for k=1:65
    mid=lo+(hi-lo)/2;
    if sum((a.*y./(b+mid)).^2)>1
        lo=mid;
    else
        hi=mid;
    end
end
lambda=lo+(hi-lo)/2;
x=b.*y./(b+lambda);
d=norm(y-x);
end


function [mn,ok]=worldAudit26(C,x,u,world)
% Offline sample-only, same H01 clearance (m) for both geometry modes.
mn=NaN;ok=true;if isempty(world),return;end
try
 mn=Inf;n=16;I=6:(5+3*numel(world));for k=0:n,[h,~]=h07(x,C,world,1,I);mn=min(mn,min(h(I)));if k<n,x=stateflow04(x,u,C.P,C.H/n,1);end,end;ok=isfinite(mn);
catch,mn=NaN;ok=false;end
end

function [g,hm]=obstacleRows26(E,S,pol,U,n)
% Same historical numerical P2 rows as flow09, no analytic safety claim.
N=size(U,2);I=S.idx(:);g=zeros(2*numel(I)+8,N);hm=zeros(numel(I),N);
for j=1:N,V=flow09(E,S,pol,1,U(:,j),[],n);g(:,j)=V.g;hm(:,j)=V.hm;end
end

function [x,up,rr,tag,v]=inputCase13(C,ic)
% Commanded jets generated from an explicitly specified real input. This is
% a synthetic reference at t=0; it is not a feasible-input assumption.
p=C.p;[x,up,rr,~,~]=case07(C,1);v=up;tag='';d=ic-200;
if d<=4
 ts=[p.Tmin-.5*(p.Tmax-p.Tmin),p.Tmin+.02*(p.Tmax-p.Tmin),p.Tmax,p.Tmax+.5*(p.Tmax-p.Tmin)];v(1)=ts(d);tag=sprintf('INPUT_T_TARGET_%d',d);
elseif d<=16
 j=ceil((d-4)/4);k=mod(d-5,4)+1;vs=[-1.5,-1,1,1.5];v(j+1)=vs(k)*p.tauMax(j);tag=sprintf('INPUT_TAU%d_TARGET_%d',j,k);
elseif d==17
 v=[p.Tmax*1.2;1.2*p.tauMax.*[1;-1;1]];tag='INPUT_COMBINED_EXCESS';
elseif d==18
 v=[p.Tmin;zeros(3,1)];tag='INPUT_TMIN_TARGET_CHART';
else
 % Stress the extension state itself (not merely the raw HLC target).
 ts=[p.Tmin,p.Tmin+.005*(p.Tmax-p.Tmin),p.Tmax,p.Tmax+.1*(p.Tmax-p.Tmin),p.Tmin-.05*(p.Tmax-p.Tmin),p.Tmin+.05*(p.Tmax-p.Tmin)];up(1)=ts(d-18);tag=sprintf('INPUT_EXTENSION_T_%d',d-18);
end
rr=inputRef13(C,x,v);
end
function rr=inputRef13(C,x,v)
% Test-only commanded real-input jets at the current state. Do not extend
% a sixth-order Taylor polynomial as an artificial flight trajectory.
rr=zeros(4,7);[P,~,R]=series05(x,v,C.p,C.H,6);[~,vv]=actualJet05(P,R,C.H);rr(1:3,:)=P.*(factorial(0:6)./C.H.^(0:6));rr(4,1)=x(6);rr(4,2)=(sin(x(4))*x(11)+cos(x(4))*x(12))/cos(x(5));rr(4,3)=vv(4);
end
function rows=inputRows13(E,mode,tick,d,r)
% Use recorded candidate even when rejected; Status identifies non-applied.
rows=cell(8,18);p=E.C.p;raw=nan(8,1);if isfield(d,'rawInput'),raw=inputMargin06(d.rawInput,p);elseif tick==0,raw=inputMargin06(E.raw,p);end
names={'T_LOW','T_HIGH','TX_HIGH','TY_HIGH','TZ_HIGH','TX_LOW','TY_LOW','TZ_LOW'};
a=nan(8,1);b=a;c=a;t=a;T0=NaN;T1=NaN;
if isfield(d,'fixedInitialThrust'),T0=d.fixedInitialThrust;a(1:2)=[T0-p.Tmin;p.Tmax-T0];end
if isfield(d,'output'),V=d.output;a=V.inputGrid(:,1);b=V.inputMinRows;c=V.inputGrid(:,end);t=1000*V.inputMinTime;T0=V.inputStart(1);T1=V.inputEnd(1);end
for k=1:8,rows(k,:)={E.Param,E.Case,E.tag,mode,tick,r{9},names{k},raw(k),a(k),b(k),c(k),t(k),r{35},r{31},r{32},T0,T1,true};end
end
function [m,tm]=inputExtrema13(g,H,interp)
[m,ii]=min(g,[],2);n=size(g,2)-1;tm=(ii-1)*H/n;
if ~interp||n<2,return;end
% Fit each triplet in local time [-1,1]. Only interior minima of convex
% interpolants; not an enclosure of arbitrary nonlinear flat input.
for j=2:n
 a=(g(:,j-1)+g(:,j+1))/2-g(:,j);b=(g(:,j+1)-g(:,j-1))/2;
 for k=1:size(g,1),if a(k)>0,z=-b(k)/(2*a(k));if abs(z)<1,v=g(k,j)+z*(b(k)+a(k)*z);if v<m(k),m(k)=v;tm(k)=(j-1+z)*H/n;end,end,end,end
end
end
function [m,interior]=hermite13(h0,d0,h1,d1,dt)
% Exact on quadratic h, cubic Hermite numerical extrema otherwise.
% interior excludes start-only equalities, for QP row sensitivity.
m=min(h0,h1);interior=h1;
for k=1:numel(h0)
 a=h0(k);b=h1(k);v=d0(k)*dt;w=d1(k)*dt;
 c3=2*a-2*b+v+w;c2=-3*a+3*b-2*v-w;
 if abs(c3)<1e-13*max(1,abs(c2)),if abs(c2)<1e-15,continue;end;rr=-v/(2*c2);else,disc=4*c2*c2-12*c3*v;if disc<0,continue;end;rr=[(-2*c2+sqrt(disc))/(6*c3);(-2*c2-sqrt(disc))/(6*c3)];end
 for t=rr(:)',if isfinite(t)&&t>0&&t<1&&2*c2+6*c3*t>0,hh=a+t*(v+t*(c2+c3*t));m(k)=min(m(k),hh);interior(k)=min(interior(k),hh);end,end
end
end
function [d,aMax,coeff]=groundAccel13(x,C,I)
% h_i=pLz-s qz-sqrt(base_zz+dgeom*qz^2), exact instantaneous hdd affine in T.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);qz=q(3);dz=qd(3);M=p.m+p.ml;
qdd0=cross(x(22:24),qd);qddT=-(dot(q,q)*b-q*(q'*b))/(p.m*p.L);
pdd0=-p.g-p.m*p.L*(qd'*qd)*qz/M;pddT=(q'*b)*qz/M;
d=zeros(numel(I),1);aMax=d;coeff=d;
for k=1:numel(I),g=C.parts(I(k)-2);r=sqrt(g.base(3,3)+g.d*qz*qz);s=g.s+g.d*qz/r;curv=g.d*g.base(3,3)/r^3;
 d(k)=pdd0-s*qdd0(3)-curv*dz^2;c=pddT-s*qddT(3);coeff(k)=c;aMax(k)=d(k)+max(c*p.Tmin,c*p.Tmax);end
end
function B=cableEnergy13(x,C)
% Under frozen b and fixed T=Tmax: E=.5|qdot|^2+a b.q and
% ell=b.(q cross qdot) conserved. Min boundary effective potential over
% b.q in [slo,shi]. Exact for unit q and fixed b; general state candidate.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);a=p.Tmax/(p.m*p.L);ell=b'*cross(q,qd);c=cosd(p.cableDeg);sh=sind(p.cableDeg)*norm(b(1:2));lo=max(-1,-c*b(3)-sh);hi=min(1,-c*b(3)+sh);
if ell^2<1e-20,s=lo;V=a*s;else
 % Strictly convex effective potential for |s|<1; bisection stationary root.
 l=max(lo,-1+1e-12);r=min(hi,1-1e-12);if l>r,B=-1;return;end
 der=@(z)a+ell^2*z/(1-z*z)^2;val=@(z)a*z+ell^2/(2*(1-z*z));
 if der(l)>=0,s=l;V=val(s);elseif der(r)<=0,s=r;V=val(s);else
  for j=1:32,m=(l+r)/2;if der(m)>0,r=m;else,l=m;end,end
  s=(l+r)/2;V=val(s)-abs(der(s))*(r-l)/2; % tangent lower estimate on root bracket
 end
end
B=(V-(.5*(qd'*qd)+a*(b'*q)))/a;B=min(B,-q(3)-c);
end
function [B,valid]=candidate13(x,C,I,pol,ref) %#ok<INUSD>
I=I(:);valid=true;
if pol==27
 assert(isequal(I,(1:5)'));[bq,vq]=candidate13(x,C,1,12,ref);[bc,vc]=candidate13(x,C,2,25,ref);[bg,vg]=candidate13(x,C,3:5,26,ref);B=[bq;bc;bg];valid=vq&&vc&&vg;return;
elseif pol==25
 assert(isequal(I,2));[b1,v1]=cableBack17(x,C);[b2,v2]=cableCert18(x,C,true);valid=v1||v2;B=max(b1,b2);if ~v1&&v2,B=b2;elseif v1&&~v2,B=b1;end;if ~valid,B=min(B,-1);end;return;
elseif pol==12
 assert(isequal(I,1),'P12 is body only');[B,~,~,valid]=bodyArc12(x,C.p);return;
elseif pol==16
 assert(isequal(I,2));[B,valid]=cableArc15(x,C);return;
elseif pol==18
 assert(isequal(I,2));B=cableWork16(x,C);valid=isfinite(B);return;
elseif ismember(pol,[19 21])
 assert(isequal(I,2));[B,valid]=cableBack17(x,C);return;
elseif pol==26
 assert(all(I>=3&I<=5));[B,valid]=groundCertificate23(x,C,I);return;
elseif pol==23
 assert(all(I>=3&I<=5));[B,valid]=groundCom18(x,C,I);return;
elseif pol==24
 assert(isequal(I,2));[B,valid]=cableCert18(x,C);return;
elseif pol==17
 assert(isequal(I,2));[B,~]=cableLocal15(x,C);valid=isfinite(B);return;
end
assert(ismember(pol,[13 20 22 26])&&all(I>=3&I<=5),'REV025 only algebraic body/cable/ground policies');
[h,hd]=h07(x,C,[],1,I);B=h(I);[~,am]=groundAccel13(x,C,I);v=min(hd(I),0);
if ismember(pol,[22 26])
 % Continuous, bounded-denominator form of the same local stopping set
 % for h>=0: aPlus*h >= vMinus^2/2. No input floor; aPlus can be zero.
 % Unlike P20, no pole as instantaneous upward authority tends to zero.
 aPlus=max(am,0);aRef=max(1e-6,C.p.Tmax/(C.p.m+C.p.ml)-C.p.g);
 B=(aPlus.*B-.5*v.^2)./max(aPlus,aRef);valid=all(isfinite(B));if ~valid,B=-ones(size(B));end;return;
end
for k=1:numel(I)
 if v(k)<0,if am(k)>1e-9,B(k)=B(k)-v(k)^2/(2*am(k));else,B(k)=min(B(k),-abs(v(k))*C.H);end,end
end
valid=all(isfinite(B));if ~valid,B=-ones(size(B));end
end
function g=qpRows13(V,E,mode) %#ok<INUSD>
g=V.g; % constant actual u: only 8 algebraic input margins
end
function [z,ok]=inputSeed13(E,mode,lo,hi)
% Same mapped coordinate witness, not a post-optimization fallback.
p=E.C.p;u=E.up;ok=false;z=[];try
switch mode
 case {1,4},z=(u-E.center)./E.scale;
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(E.x,u,p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
end
ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);if ok,z=min(hi,max(lo,z));end
catch,ok=false;end
end

function T=acceptance12(rows,loops)
% Summary counts separately from initial-set membership; do not silently
% count recovery, impossible initial boundary cases or errors as invariance.
a=cell(0,15);if isempty(rows),T=tab07(a,{'Param','Constraint','Policy','Mode','Trials','InitialInK','InKWitness','RecoveryWitness','OutsideKWitness','InitialImpossible','OtherUnresolved','LoopRuns','LoopComplete','WorstAppliedH','LoopDeadlineMisses'});return;end
rk=[string(rows(:,1)),string(rows(:,4)),string(cell2mat(rows(:,6))),string(cell2mat(rows(:,7)))];keys=unique(rk,'rows','stable');
lk=strings(0,4);if ~isempty(loops),lk=[string(loops(:,1)),string(loops(:,4)),string(cell2mat(loops(:,5))),string(cell2mat(loops(:,6)))];end
for k=1:size(keys,1)
 mask=all(rk==keys(k,:),2);r=rows(mask,:);st=string(r(:,9));
 ik=cellfun(@(v)isscalar(v)&&(isnumeric(v)||islogical(v))&&isfinite(v)&&v~=0,r(:,13));
 witness=st=="SAMPLED_IN_K_WITNESS";rec=st=="SAMPLED_RECOVERY";out=st=="SAMPLED_OUTSIDE_K";
 impossible=ismember(st,["BOUNDARY_OUTWARD_RATE_IMPOSSIBLE","BOUNDARY_ACCEL_IMPOSSIBLE","INITIAL_PHYSICAL_OUTSIDE"]);
 lm=false(size(loops,1),1);if ~isempty(loops),lm=all(lk==keys(k,:),2);end
 l=loops(lm,:);complete=0;worst=NaN;miss=0;if ~isempty(l),complete=sum(cell2mat(l(:,8))==cell2mat(l(:,7)));v=cell2mat(l(:,10));v=v(isfinite(v));if ~isempty(v),worst=min(v);end;miss=sum(cell2mat(l(:,17)));end
 a(end+1,:)={char(keys(k,1)),char(keys(k,2)),str2double(keys(k,3)),str2double(keys(k,4)),size(r,1),sum(ik),sum(witness&ik),sum(rec),sum(out),sum(impossible),sum(~(witness|rec|out|impossible)),size(l,1),complete,worst,miss};
end
T=tab07(a,{'Param','Constraint','Policy','Mode','Trials','InitialInK','InKWitness','RecoveryWitness','OutsideKWitness','InitialImpossible','OtherUnresolved','LoopRuns','LoopComplete','WorstAppliedH','LoopDeadlineMisses'});
end

function S=task10(i)
if i==0,S=struct('name','INPUT_ONLY','geo',1,'idx',[]);elseif i==1,S=struct('name','BODY_ANGLE','geo',1,'idx',1);elseif i==2,S=struct('name','CABLE_ANGLE','geo',1,'idx',2);elseif i==6,S=struct('name','GROUND_ALL_PARTS','geo',1,'idx',3:5);elseif i==7,S=struct('name','JOINT_ALL_PHYSICAL','geo',1,'idx',1:5);else,S=struct('name',sprintf('GROUND_PART_%d',i-2),'geo',1,'idx',i);end
end
function tasks=tasks10(ic)
% Physically independent constraint groups. Input box always active.
if ic<100
 switch ic
  case {2,3,13,22},ids=[0,1];
  case {4,5,14,19,20,21},ids=[0,2];
  case {6,7,15},ids=[0,3:6];
  otherwise,ids=0:6;
 end
elseif ic>=121
 if ismember(ic,[121 123 124]),ids=[0 1];else,ids=[0 2];end
else,ids=0:6;end
for j=1:numel(ids),tasks(j)=task10(ids(j));end
end
function [x,up,rr,ref,tag]=case10(C,ic)
p=C.p;H=C.H;ref=struct('kind','POLY','rr',zeros(4,7),'radius',0,'rate',0,'height',0,'center',[0;0]);
if ic>=200
 [x,up,rr,tag,target]=inputCase13(C,ic);ref.rr=rr;ref.kind='INPUT_STRESS';ref.command=target;return
elseif ic<100
 [x,up,rr,~,tag]=case07(C,ic);ref.rr=rr;return
elseif ic>=141&&ic<=143
 [x,up,rr,tag]=groundCase17(C,ic-10);[B,valid]=groundCertificate23(x,C,3:5);assert(valid,'Boundary stress base outside CT domain');x([3 15])=x([3 15])-B(1);rr(3,1)=rr(3,1)-B(1);tag=['GROUND_B_ZERO_',tag];ref.rr=rr;return
elseif ic>=131
 [x,up,rr,tag]=groundCase17(C,ic);ref.rr=rr;return
elseif ic>=121
 [x,up,rr,tag]=newCase11(C,ic);ref.rr=rr;return
end
% Physically compatible reference jets for constant velocity/acceleration,
% circular flight, and vertical motion. No desired future data used in CBF.
rr=zeros(4,7);rr(1:3,1)=[.1;-.2;3];rr(4,1)=.2;
switch ic
 case 101,tag='BOOST_HOVER_0';
 case 102,tag='BOOST_HOVER_1';rr(1,2)=1;
 case 103,tag='BOOST_HOVER_3';rr(1,2)=3;
 case 104,tag='BOOST_HOVER_6';rr(1,2)=6;
 case 105,tag='BOOST_ACCEL_0';rr(1:2,3)=[2.5;1];
 case 106,tag='BOOST_ACCEL_3';rr(1:2,3)=[2.5;1];rr(1,2)=3;
 case 107,tag='BOOST_ACCEL_6';rr(1:2,3)=[2.5;1];rr(1,2)=6;
 case {108,109}
  ref.kind='CIRCLE';ref.center=[.1;-.2];ref.height=3;ref.radius=4;ref.rate=.75;tag='CIRCLE_3MPS';if ic==109,ref.radius=5;ref.rate=1;tag='CIRCLE_5MPS';end;rr=reference10(ref,0);
 case 110,tag='CLIMB_3MPS';rr(3,2)=3;
 case 111,tag='DESCENT_2MPS_HIGH';rr(3,1)=5;rr(3,2)=-2;
 case 112,tag='DESCENT_2MPS_LOW';rr(3,1)=p.rL+.65;rr(3,2)=-2;
 case 113,tag='CLIMB_NEAR_GROUND';rr(3,1)=p.rL+.06;rr(3,2)=1.5;
 case 114,tag='ACCEL_VERTICAL_UP';rr(3,2)=1;rr(3,3)=3;
 case 115,tag='ACCEL_VERTICAL_DOWN';rr(3,1)=4;rr(3,2)=-1;rr(3,3)=-3;
 case {119,120}
  % Demand higher horizontal speed from a stationary, upright physical
  % state. Unlike the matched boosts, this creates a genuine HLC error.
  [x,up,~,~,~]=case07(C,1);x(15)=3;x(3)=3+p.L;rr(1:3,1)=x(13:15);rr(4,1)=x(6);rr(1,2)=2;tag='SPEED_COMMAND_2MPS';if ic==120,rr(1,2)=5;tag='SPEED_COMMAND_5MPS';end;ref.rr=rr;return
 case {116,117,118}
  % Matched local jets at benign interior attitude, but fast angular motion.
  % Intended to expose barrier conservatism near straight/upright, not a
  % proposed 6th-order reference for sustained flight.
  [x,up,~,~,~]=case07(C,1);x(15)=3;x(3)=3+p.L;
  if ic==116,tag='UPRIGHT_FAST_BODY';x(10:12)=[0;2;0];
  elseif ic==117,tag='VERTICAL_FAST_CABLE';x(22:24)=[0;2;0];x(7:9)=x(16:18)-p.L*cross(x(22:24),x(19:21));
  else,tag='UPRIGHT_FAST_YAW';x(10:12)=[0;0;5];end
  [P,~,R]=series05(x,up,p,H,6);[~,vv]=actualJet05(P,R,H);rr(1:3,:)=P.*(factorial(0:6)./H.^(0:6));rr(4,1)=x(6);rr(4,2)=(sin(x(4))*x(11)+cos(x(4))*x(12))/cos(x(5));rr(4,3)=vv(4);ref.rr=rr;return
 otherwise,error('Unknown case10');
end
if ~strcmp(ref.kind,'CIRCLE'),ref.rr=rr;end
f=flat(rr(1:3,1:6),rr(4,1:2)',[rr(1:3,7);rr(4,3)],p);x=f.x;up=f.u;
end
function rr=reference10(ref,t)
rr=zeros(4,7);
if strcmp(ref.kind,'CIRCLE')
 for j=0:6,rr(1:2,j+1)=ref.radius*ref.rate^j*[cos(ref.rate*t+j*pi/2);sin(ref.rate*t+j*pi/2)];end
 rr(1:2,1)=rr(1:2,1)+ref.center;rr(3,1)=ref.height;rr(4,1)=.2;
else
 for j=0:6,for l=j:6,rr(:,j+1)=rr(:,j+1)+ref.rr(:,l+1)*t^(l-j)/factorial(l-j);end,end
end
end
function r=errorRow10(E,S,pol,mode)
r=repmat({NaN},1,44);r(1:9)={E.Param,E.Case,E.tag,S.name,S.geo,pol,mode,1,'ERROR'};
end
function v=mn10(x)
if isempty(x),v=NaN;else,v=min(x);end
end
function yes=physPass10(V)
yes=V.inputMin>=-1e-8&&all(V.hm>=-1e-9);
end
function name=fail10(V,pol)
% Locate most restrictive actual normalized row. Nonnegative means PASS.
ni=numel(V.hm);names=[repmat({'PHYSICAL_H'},1,ni),repmat({'INPUT_BOX'},1,8)];
if pol>=6,names=[names,repmat({'END_B'},1,ni)];if isCT11(pol),names=[names,repmat({'SAMPLED_BDOT_CBF'},1,ni)];end;elseif pol>=2,names=[names,repmat({'END_PSI'},1,ni)];end
if pol==3,names=[names,repmat({'SAMPLED_F'},1,ni),repmat({'END_MAX_F'},1,ni)];elseif pol==4,names=[names,repmat({'SAMPLED_F'},1,ni)];elseif pol==5,names=[names,repmat({'START_F'},1,ni)];end
[m,j]=min(V.g);if m>=-1e-8,name='PASS';else,name=names{j};if ismember(pol,[21 25])&&strcmp(name,'END_B')&&any(V.b0<0),name='OUTSIDE_K_NONDECREASE';end;if ismember(pol,[20 21 22 23 24 25 26 27])&&strcmp(name,'PHYSICAL_H')&&isfield(V,'hHermite')&&V.hHermite(j)>=-1e-9,if ismember(pol,[21 24 25])||(pol==27&&j==2),name='CABLE_LOWER_ENVELOPE';elseif pol==27&&j==1,name='BODY_LOWER_ENVELOPE';else,name='GROUND_LOWER_ENVELOPE';end;end,end
end
function row=diag10(E,S,pol,mode,tick,d,r,rawAudit)
if nargin<8,rawAudit=true;end
% Recheck raw real HLC independently of each method's nominal coordinate.
% Mapped nominal and actual output are separate; a failed solver's candidate
% is never called applied. "physical pass" means samples only.
p=E.C.p;x=E.x;rawMargin=mn10(inputMargin06(E.raw,p));raw=nan(1,6);rawB=nan(1,4);rawphys=NaN;rawpass=NaN;mp=NaN;mg=NaN;md=NaN;mo=NaN;selDiff=NaN;mod=NaN;sm=NaN;sf=NaN;mf=NaN;ec=NaN;why='NO_OUTPUT';
if E.rawOK&&rawAudit
 try,V=flow09(E,S,pol,1,E.raw,[],32);raw=[mn10(V.hm),mn10(V.psiEnd),mn10(V.F0),mn10(V.fm),mn10(V.endcap),mn10(V.g)];Vraw=V;rawphys=physPass10(V);rawpass=all(V.g>=-1e-8)&&rawphys;if pol>=6,rawB=[mn10(V.b0),mn10(V.bend),mn10(V.bmin),mn10(V.browmin)];end;catch,end
end
if isfield(d,'nominalOK')
 mo=d.nominalOK;
 if mo
  V=d.nominal;mp=physPass10(V);mg=all(V.g>=-1e-8)&&d.nominalInBounds;md=norm((V.u0-E.raw)./E.scale,inf);
 end
end
if isfield(d,'output')
 V=d.output;selDiff=norm((d.u-E.raw)./E.scale,inf);mod=selDiff>1e-6;sm=mn10(V.hm);sf=mn10(V.F0);mf=mn10(V.fm);ec=mn10(V.endcap);why=fail10(V,pol);
 if ~ismember(r{9},{'SAMPLED_IN_K_WITNESS','SAMPLED_RECOVERY','SAMPLED_OUTSIDE_K'})&&strcmp(why,'PASS'),why='OTHER_OUTPUT_OR_INITIAL_CONDITION';end
end
extra=nan(1,15);if pol>=6
 extra(1:4)=rawB;
 if isfield(d,'output'),W=d.output;extra(5:8)=[mn10(W.b0),mn10(W.bend),mn10(W.bmin),mn10(W.browmin)];extra(15)=W.endK;end
 if pol<12,a=angle08(x,E.C,E.up);B=barrier11(x,E.C,E.up,pol,a);i=S.idx;extra(9:14)=[B.maxrow(i),B.weak(i),a.maxdd(i),B.speed(i),max(0,-a.hd(i)),B.deficit(i)];end
end
row={E.Param,E.Case,E.tag,S.name,pol,mode,tick,r{9},norm(x(16:18)),norm(x(16:17)),x(18),norm(E.rr(1:3,2)),norm(x(13:15)-E.rr(1:3,1)),norm(x(16:18)-E.rr(1:3,2)),rawMargin,raw(1),raw(2),raw(3),raw(4),raw(5),raw(6),rawphys,rawpass,mo,mp,mg,md,selDiff,mod,sm,sf,mf,ec,why,r{40},r{43},r{23},r{42}};more=nan(1,4);if pol>=12
 if exist('Vraw','var'),more(1:2)=[Vraw.recoveryOK0,Vraw.recoveryOKend];end
 if isfield(d,'output'),more(3)=d.output.recoveryOKend;end
 if isfield(d,'recoverySeedTested'),more(4)=d.recoverySeedTested;end
end
row=[row,num2cell(extra),num2cell(more)];
end
function [rows,dr,details,su,err]=loop10(E,S,pol,mode,nt)
rows=cell(0,47);dr=cell(0,57);details=cell(0,1);err='';x=E.x;u=E.up;ref=E.ref;H=E.C.H;p=E.C.p;applied=0;minH=Inf;minU=Inf;maxDiff=0;mods=0;maxms=0;miss=0;last='NOT_RUN';committed=[];
for k=1:nt
 try
  tt=tic;if strcmp(ref.kind,'INPUT_STRESS'),rr=inputRef13(E.C,x,ref.command);else,rr=reference10(ref,(k-1)*H);end;F=setup09(E.C,x,u,rr,[],E.Param,E.Case,E.tag,mode);
  setupms=1000*toc(tt);[d,r,~]=trial09(F,S,pol,mode,1);total=1000*toc(tt);if isfield(d,'offlineAudit_ms'),total=max(0,total-d.offlineAudit_ms);end;d.onlineTotal_ms=total;d.selectedSetup_ms=setupms;d.initialX=x;d.reference=rr;d.tick=k;last=r{9};ok=ismember(last,{'SAMPLED_IN_K_WITNESS','SAMPLED_RECOVERY','SAMPLED_OUTSIDE_K'})&&isfield(d,'output');if jointMode,ok=strcmp(last,'SAMPLED_IN_K_WITNESS')&&isfield(d,'output');end
  dg=diag10(F,S,pol,mode,k,d,r,k==1||~ok);rows(end+1,:)=[r,{k,setupms,ok}];dr(end+1,:)=dg;details{end+1,1}=compact14(F,d,r,k); %#ok<AGROW>
  maxms=max(maxms,total);miss=miss+(total>1000*H);
  if ~ok,break;end
  applied=applied+1;minU=min(minU,d.output.inputMin);if ~isempty(S.idx),minH=min(minH,mn10(d.output.hm));end
  if isfinite(dg{28}),maxDiff=max(maxDiff,dg{28});mods=mods+double(dg{29});end
  u=d.u; % actual real ZOH command, all modes
  x=d.output.xend;
 catch ME,err=sprintf('loop %s/%d/%s/p%d/m%d tick%d: %s',E.Param,E.Case,S.name,pol,mode,k,getReport(ME,'extended','hyperlinks','off'));last='ERROR';break;end
end
if isinf(minH),minH=NaN;end;if isinf(minU),minU=NaN;end
if strcmp(ref.kind,'INPUT_STRESS'),poserr=NaN;else,rf=reference10(ref,applied*H);poserr=norm(x(13:15)-rf(1:3,1));end;su={E.Param,E.Case,E.tag,S.name,pol,mode,nt,applied,last,minH,minU,maxDiff,mods,norm(x(16:18)),poserr,maxms,miss};
end
function write10(result,root)
out=tempname;mkdir(out);cl=onCleanup(@()clean02(out)); %#ok<NASGU>
for n={'setup','mapSetup','preparation','trials','margins','diagnostic','loop','loopSummary','oracle','acceptance','inputAudit','generatedAudit','runtimeAudit','cableBackstepAudit','groundLowerAudit','groundCycleAudit','failureReplay','loopGate','candidateAudit','jointCycleAudit','groundReserveAudit','snapshotAudit','groundReplay24','groundBoundary24','fastMapAudit24','dPolynomialAudit'},writetable(result.(n{1}),fullfile(out,[n{1} '.csv']));end
% Compact result: tables + initial states + first rejected tick per failed loop;
% no complete E/V/W histories, no duplicated generated matrices per tick.
save(fullfile(out,'result.mat'),'result','-v7.3');fid=fopen(fullfile(out,'status.txt'),'w');assert(fid>=0);fc=onCleanup(@()fclose(fid));
fprintf(fid,'REV025 ALL REAL INPUT ZOH / NO OBSTACLES / numerical diagnostics only. H=%g, nt=%d\n',result.H,result.nt);
fprintf(fid,'A real, B mixed flat relift, C new z2 / tangent q4 / yaw2 pure virtual coordinates with analytic affine torque inverse (old C fixed extension retained as setup diagnostic only), D1 joint cost, D2 local jet, D3 exact virtual. All actual u ZOH. No clipping final u or artificial thrust floor. HLC/coordinate singularities separately reported.\n');
fprintf(fid,'REV025 D focus (A control): same P26, same hard decay, same ZOH physical/terminal gate. D1/D3 finite polynomial forward/Jacobian and D3 inverse; D2 unchanged. No switching, output clipping or new CBF. See dPolynomialAudit.csv.\n');
fprintf(fid,'Ground whole-hold bound applies to exact initial taut state (unit q, tangent cable rate); no RK4 initial-state enclosure in the repeated simulation. Terminal RK4 states, polynomial roots and floating point are not validated intervals. CT-to-ZOH recursive feasibility not proved. Tension diagnostic only.\n');
fprintf(fid,'See groundReplay24 (actual REV023 D3 failure replay all six modes), groundBoundary24 (100 deterministic random boundary states per parameter), fastMapAudit24, groundReserveAudit, snapshotAudit, groundCycleAudit, loopGate, runtimeAudit. Joint intentionally empty.\n');
fprintf(fid,'One step %d; loops %d; loop ticks %d. Stress loops max 8; selected physical tests nt. Four SQP iterations maximum. Raw diagnostic roll only at first/failure tick (NaN otherwise). DeadlineMisses and MaxTotal_ms use whole timed reference/setup/solve/actual inverse/gate path minus measured offline plant diagnostic (not just sum of component times). runtimeAudit.csv reports both.\n',height(result.trials),height(result.loopSummary),height(result.loop));
for m=1:6,k=result.trials.Mode==m;st=string(result.trials.Status(k));fprintf(fid,'mode %d %s one-step rows=%d inK=%d recovery=%d noWitness=%d\n',m,result.methods{m},sum(k),sum(st=="SAMPLED_IN_K_WITNESS"),sum(st=="SAMPLED_RECOVERY"),sum(st=="NO_SAMPLED_WITNESS"));end
fprintf(fid,'P26 boundary audit valid=%d pass=%d of %d; numerical only.\n',sum(result.groundBoundary24.CTValid),sum(result.groundBoundary24.WitnessPass),height(result.groundBoundary24));
fprintf(fid,'REV023 failed-state replay pass=%d of %d.\n',sum(string(result.groundReplay24.Status)=="SAMPLED_IN_K_WITNESS"),height(result.groundReplay24));
fprintf(fid,'D polynomial audit: %d rows; max forward %.6g, max Jacobian %.6g, max inverse input %.6g.\n',height(result.dPolynomialAudit),max(result.dPolynomialAudit.ForwardScaledError),max(result.dPolynomialAudit.JacScaledError),max(result.dPolynomialAudit.InverseInputError));
fprintf(fid,'Errors: %d\n',numel(result.errors));for k=1:numel(result.errors),fprintf(fid,'%s\n',result.errors{k});end
clear fc;tmpzip=fullfile(out,'archive.zip');f=dir(out);zip(tmpzip,{f(~[f.isdir]).name},out);dest=fullfile(root,'HLC_FLAT_CBF_TEST_REV025_RESULTS.zip');[ok,msg]=movefile(tmpzip,dest,'f');assert(ok,msg);fprintf('Results: %s\n',dest);
end

function mu=mu11(p)
% Characteristic acceleration at physical tilt boundary, NOT uniform bound.
aQ=min(p.tauMax./p.J)*sind(p.bodyDeg);
aC=p.Tmax/(p.m*p.L)*sind(p.cableDeg)*sind(p.cableDeg-p.bodyDeg);
% When body cone cannot furnish this positive geometric bound, use a
% positive scaling only and report the lost assumption in capacity audit.
if aC<=0,aC=p.Tmax/(p.m*p.L)*sind(p.cableDeg);end
mu=[p.brakeFactorQ*aQ;p.brakeFactorC*aC];
end
function a=energyA11(p)
a=p.energyFactorC*p.Tmax/(p.m*p.L);
end
function yes=isCT11(pol)
yes=ismember(pol,[7 9 11]);
end
function B=barrier11(x,C,u,pol,A)
% All rows are affine in real u at fixed x. No switching off physical h.
% Rectified candidate follows Ong et al. cubic rectifier; braking is our
% positive-safe adaptation of bounded-input braking sets. Energy candidate
% is derived for cable with upright fixed thrust as a reference, NOT a
% certified energy invariant for arbitrary attitude or arbitrary thrust.
p=C.p;k=C.kAngle;hs=[1-cosd(p.bodyDeg);1-cosd(p.cableDeg)];hd=A.hd;h=A.h;
b=h;drift=hd;G=zeros(2,4);active=false(2,1);weak=false(2,1);deficit=nan(2,1);
R=rotation03(x(4:6));q=x(19:21);qd=cross(x(22:24),q);speed=[norm(R*cross(x(10:12),[0;0;1]));norm(qd)];
if ismember(pol,[6 7])
 r=hd+k.*h;rr=min(0,r);c=p.rectFactor./(k.^3.*hs.^2);mult=3*c.*rr.^2;
 b=h+c.*rr.^3;drift=hd+mult.*(A.d+k.*hd);G=diag(mult)*A.G;
 active=r<0;weak=active & (sqrt(sum(A.G.^2,2))<=1e-10);
elseif ismember(pol,[8 9])
 rr=min(0,hd);mult=-rr./C.mu;b=h-rr.^2./(2*C.mu);
 drift=hd+mult.*A.d;G=diag(mult)*A.G;active=hd<0;
 deficit=C.mu-A.maxdd;deficit(~active)=NaN;
elseif ismember(pol,[10 11])
 ae=energyA11(p);b(2)=h(2)-(qd'*qd)/(2*ae);
 % qdd=(omegaCdot x q)+(omegaC x qdot), omegaCdot=-(T/mL)*(q x bvec).
 qdd0=cross(x(22:24),qd);qddT=-cross(cross(q,R(:,3)),q)/(p.m*p.L);
 drift(2)=hd(2)-qd'*qdd0/ae;G(2,1)=-qd'*qddT/ae;active(2)=speed(2)>1e-12;
else,error('Unknown new angle candidate');end
bd=drift+G*u;mx=drift+max(G(:,1)*p.Tmin,G(:,1)*p.Tmax)+abs(G(:,2:4))*p.tauMax;
sc=max([ones(2,1),abs(drift),abs(G)*[p.Tmax;p.tauMax],k.*hs],[],2);
B=struct('b',b,'bd',bd,'maxbd',mx,'row',bd+k.*b,'maxrow',mx+k.*b,'scale',sc,'speed',speed,'weak',weak,'active',active,'deficit',deficit,'G',G);
end
function [x,up,rr,tag]=newCase11(C,ic)
p=C.p;[x,up,rr,~,~]=case07(C,1);x(15)=3;rr(1:3,1)=x(13:15);rr(4,1)=x(6);
th=0;bc=0;qr=0;qt=0;br=0;bt=0;spin=0;sgn=1;
switch ic
 case 121,tag='BODY_UPRIGHT_FAST_HOVER_REF';br=2;
 case 122,tag='CABLE_VERTICAL_FAST_HOVER_REF';qr=2;
 case 123,tag='BODY_NEAR_INWARD_FAST';bc=.90*p.bodyDeg;br=-2;
 case 124,tag='BODY_NEAR_TANGENTIAL_FAST';bc=.90*p.bodyDeg;bt=2;spin=3;
 case 125,tag='CABLE_ALIGNED_THRUST_OUTWARD';th=.75*min(p.bodyDeg,p.cableDeg);bc=th;qr=2;
 case 126,tag='CABLE_ALIGNED_OUTSIDE_BODY_CONE';th=.95*p.cableDeg;bc=th;qr=1;
 case 127,tag='CABLE_NEAR_TANGENT_FAST';th=.98*p.cableDeg;bc=p.bodyDeg;qt=3;sgn=1;
 case 128,tag='CABLE_BOUNDARY_TANGENT_SLOW';th=p.cableDeg;bc=p.bodyDeg;qt=.6;sgn=1;
 case 129,tag='CABLE_NEAR_ADVERSE_BODY';th=.92*p.cableDeg;bc=min(85,1.2*p.cableDeg);qr=.4;sgn=1;
 case 130,tag='CABLE_NEAR_INWARD_TANGENT';th=.92*p.cableDeg;bc=p.bodyDeg;qr=-1;qt=2;sgn=1;
 otherwise,error('Unknown case11');
end
x=state11(x,p,bc,th,br,bt,spin,qr,qt,sgn);rr(1:3,1)=x(13:15);rr(4,1)=x(6);rr(4,2)=0;
end
function x=state11(x,p,bc,th,br,bt,spin,qr,qt,sgn)
% bc/th in degrees; radial rates and tangent direction speeds rad/s.
% q=-[sin(th),0,cos(th)] so positive qr points outward. sgn=+1 tilts
% b toward -q; this weakens cable restoration when b approaches -q.
b=[sgn*sind(bc);0;cosd(bc)];R=orient(b,.2);bd=br*[sgn*cosd(bc);0;-sind(bc)]+[0;bt;0];
q=-[sind(th);0;cosd(th)];qd=qr*[-cosd(th);0;sind(th)]+[0;qt;0];
x(4:6)=eulerR(R);x(10:12)=R'*(cross(b,bd)+spin*b);x(19:21)=q;x(22:24)=cross(q,qd);x(1:3)=x(13:15)-p.L*q;x(7:9)=x(16:18)-p.L*qd;
end
function rows=capacityAudit11(C,lab)
% Analytic boundary audit: construct B=0 exactly, no optimization or HLC.
% Negative maximum derivative at candidate boundary disproves invariance
% (for continuous-time and actual real input box), independent of solver.
p=C.p;[x0,u,~,~,~]=case07(C,1);rows=cell(0,27);
for i=1:2
 lim=p.bodyDeg;if i==2,lim=p.cableDeg;end;pols=[6 8];if i==2,pols=[pols 10];end
 for pol=pols
  for frac=[.02 .15 .4 .65 .85 .98 1]
   th=lim*frac;h=cosd(th)-cosd(lim);k=C.kAngle(i);hs=1-cosd(lim);
   if pol==6,c=p.rectFactor/(k^3*hs^2);rad=(k*h+(max(h,0)/c)^(1/3))/sind(th);
   elseif pol==8,rad=sqrt(2*C.mu(i)*max(h,0))/sind(th);else,rad=NaN;end
   if i==1,bodyTilts=th;signs=1;spins=[0 3];else,bodyTilts=unique([0 p.bodyDeg/2 p.bodyDeg th min(85,1.2*p.cableDeg)]);signs=[-1 1];spins=0;end
   for bc=bodyTilts,for sg=signs,for spin=spins
    tangents=[0 .6 2 3];if pol==10,tangents=[0 .5 1]*sqrt(2*energyA11(p)*max(h,0));end
    for tv=tangents
     rv=rad;if pol==10,rv=sqrt(max(0,2*energyA11(p)*max(h,0)-tv^2));end
     if i==1,x=state11(x0,p,bc,0,rv,tv,spin,0,0,sg);else,x=state11(x0,p,bc,th,0,0,0,rv,tv,sg);end
     A=angle08(x,C,u);B=barrier11(x,C,u,pol,A);assert(abs(B.b(i))<1e-7*(1+abs(h)),'Boundary construction mismatch');
     impossible=abs(A.h(i))<1e-9&&abs(A.hd(i))<1e-8&&A.maxdd(i)<-1e-8;
     q=x(19:21);R=rotation03(x(4:6));chart=-q'*R(:,3);ph=physical04(x,u,p);pm=physical04(x,[p.Tmin;zeros(3,1)],p);px=physical04(x,[p.Tmax;zeros(3,1)],p);
     rows(end+1,:)={lab,i,pol,th,bc,sg,rv,tv,spin,B.speed(i),A.h(i),A.hd(i),B.b(i),B.maxbd(i),B.maxrow(i),A.maxdd(i),C.mu(i),norm(A.G(i,:)),B.weak(i),impossible,B.maxbd(i)<-1e-8,bc<=p.bodyDeg+1e-10,B.active(i),B.bd(i),chart,ph(11),max(pm(11),px(11))};
    end
   end,end,end
  end
 end
end
end

function u=recoveryInput12(x,p,cable,pol)
if nargin<4,pol=12;end
kp=p.recoveryKP;kd=p.recoveryKD;
R=rotation03(x(4:6));b=R(:,3);w=x(10:12);q=x(19:21);qd=cross(x(22:24),q);
if cable
 % Tilt toward cable horizontal displacement and velocity to create restoring
 % and damping tangent acceleration. Limit target tilt, not actual state.
 damp=.35;tilt=p.recoveryCableTilt;ds=.20;if pol==15,damp=.60;tilt=min(55,p.recoveryCableTilt+5);ds=.35;kp=kp*64/36;kd=kd*14/10;end
 a=q(1:2)+damp*qd(1:2);lim=tand(tilt);a=a*min(1,lim/max(norm(a),realmin));bd=[a;1];bd=bd/norm(bd);
 % Smooth thrust modulation avoids amplifying outward acceleration when
 % thrust is adversely aligned; torque turns the thrust direction first.
 score=b(3)-q(3)*(q'*b)+ds*(qd'*b);f=.5+.5*tanh(12*score);T=p.Tmin+(p.Tmax-p.Tmin)*f;
else,bd=[0;0;1];T=p.Tmax;end
err=R'*cross(b,bd);tau=p.J.*(kp*err-kd*w)+cross(w,p.J.*w);
% Saturation defines this hypothetical bounded feedback, NEVER clips the
% optimizer output. The real applied input still obeys hard box rows.
u=[T;min(p.tauMax,max(-p.tauMax,tau))];
end
function [z,ok]=recoverySeed12(E,I,mode,lo,hi,pol)
% One candidate in the same optimization coordinates, not a second controller.
% For pure virtual D, map the seed into delta and use the SAME inverse as
% every other candidate; no direct physical input override.
p=E.C.p;x=E.x;ok=false;z=[];
try
 if isequal(I,1)
  [~,a,~,valid]=bodyArc12(x,p);if ~valid,return;end
  w=x(10:12);tau=zeros(3,1);if norm(w)>1e-10,tau=cross(w,p.J.*w)-a*(p.J.*w)/norm(w);end
  u=[min(p.Tmax,max(p.Tmin,E.raw(1)));tau];
 elseif ismember(pol,[19 21 25])
  [~,g,~,valid]=cableAffine17(x,E.C);u=[];
  if pol==25,[bt,vt,~,ut]=cableCert18(x,E.C,true);[bb,vb]=cableBack17(x,E.C);if vt&&(~vb||bt>bb),u=ut;end,end
  if isempty(u),if ~valid,return;end;u=[p.Tmin;p.tauMax.*sign(g(2:4))];if g(1)>0,u(1)=p.Tmax;end,end
 elseif pol==27
  u=recoveryInput12(x,p,false,pol);
 elseif pol==24
  [~,valid,~,u]=cableCert18(x,E.C);if ~valid,return;end
 elseif pol==23
  [~,a,~,valid]=bodyArc12(x,p);if ~valid,return;end;w=x(10:12);tau=zeros(3,1);if norm(w)>1e-10,tau=cross(w,p.J.*w)-a*(p.J.*w)/norm(w);end;u=[p.Tmax;tau];
 else,u=recoveryInput12(x,p,I(1)==2,pol);end
 switch mode
 case {1,4},z=(u-E.center)./E.scale;
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(x,u,p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
 end
 ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);if ok,z=min(hi,max(lo,z));end
catch,ok=false;end
end
function [B,a,delta,valid]=bodyArc12(x,p)
% For constant body-axis n, speed s(t)=s0-a*t, torque is
% s(t)^2*n x Jn - a*Jn. Box holds throughout iff it holds at both endpoints.
% Then exact R(t)=R0*exp(hat(n)*theta(t)); minimum b_z on arc analytic.
R=rotation03(x(4:6));e=[0;0;1];w=x(10:12);s=norm(w);h=R(3,3)-cosd(p.bodyDeg);a=NaN;delta=0;valid=true;
if s<1e-10,B=h;return;end
n=w/s;j=p.J.*n;g=cross(w,p.J.*w);lo=0;hi=Inf;
for k=1:3
 if abs(j(k))<1e-14
  if abs(g(k))>p.tauMax(k),valid=false;end
 else
  hi=min(hi,p.tauMax(k)/abs(j(k)));z=sort([(g(k)-p.tauMax(k))/j(k),(g(k)+p.tauMax(k))/j(k)]);lo=max(lo,z(1));hi=min(hi,z(2));
 end
end
if ~valid||hi<=0||hi<lo||~isfinite(hi)
 % finite negative exclusion; chart/arc unavailable, not physical impossibility.
 B=-max(1e-6,abs(h));valid=false;return;
end
a=hi;delta=s^2/(2*a);v=R'*e;A=(v'*n)*(n'*e);D=v'*e-A;F=v'*cross(n,e);
vals=[A+D,A+D*cos(delta)+F*sin(delta)];tmin=mod(atan2(F,D)+pi,2*pi);if delta>=tmin,vals(end+1)=A-hypot(D,F);end
B=min(vals)-cosd(p.bodyDeg);
end
function rows=oracle12(C,lab)
% Independent explicit Rodrigues sampling of analytic arc + exact vertical
% ground braking oracle (conditional on upright taut vertical motion).
p=C.p;rows=cell(0,10);[x0,u,~,~,~]=case07(C,1);
for th=p.bodyDeg*[0 .65 .975],for rad=[0 3.04],for tanv=[0 2],for spin=[0 3]
 x=state11(x0,p,th,0,rad,tanv,spin,0,0,1);[B,a,d,ok]=bodyArc12(x,p);if ~ok,continue;end
 R=rotation03(x(4:6));w=x(10:12);v=[0;0;1];s=norm(w);mn=R(3,3);if s>1e-10,n=w/s;for t=linspace(0,min(d,2*pi),401),z=v*cos(t)+cross(n,v)*sin(t)+n*(n'*v)*(1-cos(t));mn=min(mn,R(3,:)*z);end,end
 [h,hd]=h07(x,C,[],1);rows(end+1,:)={lab,'BODY','ANALYTIC_ARC',h(1),hd(1),B,B,a,d,mn-cosd(p.bodyDeg)-B};
end,end,end,end
for d=[.025 .07 .65 3],for v=[-.8 -2 .3]
 x=x0;x(15)=p.rL+d;x(3)=x(15)+p.L;x([9 18])=v;[h,hd]=h07(x,C,[],1);acc=p.Tmax/(p.m+p.ml)-p.g;
 if acc>0,exact=h(5)-min(0,v)^2/(2*acc);else,exact=NaN;end
 b=candidate13(x,C,5,13,4);rows(end+1,:)={lab,'GROUND','VERTICAL_BRAKE_P13',h(5),hd(5),exact,b,acc,NaN,b-exact};
end,end
% Reproduce the known REV012 tick-3 vertical miss with both parameter sets.
for T=[19.0108115292035,p.Tmax]
 x=x0;h0=.0007671089579781;v0=-.145381035761488;x(15)=p.rL+h0;x(3)=x(15)+p.L;x([9 18])=v0;acc=T/(p.m+p.ml)-p.g;
 t=0;if acc>0,t=min(C.H,max(0,-v0/acc));elseif v0<0,t=C.H;end
 exact=min([h0,h0+v0*C.H+.5*acc*C.H^2,h0+v0*t+.5*acc*t^2]);
 Etest=struct('x',x,'C',C,'obs',[],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);V=flow09(Etest,task10(5),1,1,[T;zeros(3,1)],[],4);
 rows(end+1,:)={lab,'GROUND','REV012_TICK3_REPLAY',h0,v0,exact,V.hm,acc,T,V.hm-exact};
end
end

function E=setup09(C,x,up,rr,obs,lab,ic,tag,mode,policy,geo,raw44)
if nargin<9,mode=0;end;if nargin<10,policy=26;end;if nargin<11,geo=1;end
p=C.p;H=C.H;F=C.gain{1};F2=C.gain{2};F4=C.gain{3};
E=struct('x',x,'up',up,'rr',rr,'obs',obs,'tag',tag,'Param',lab,'Case',ic,'C',C,'center',[(p.Tmin+p.Tmax)/2;zeros(3,1)],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax],'raw',nan(4,1),'rawOK',false,'flatOK',false,'DOK',false,'expOK',false,'exactOK',false,'setupError','','expSigma',NaN,'expCond',NaN,'trueSigma',NaN,'trueCond',NaN,'trueNomErr',NaN,'trueCondOld31',NaN,'trueCostWeight31',ones(4,1));
if ismember(policy,[28 32])
 E.groundB24=[];E.groundValid24=NaN;E.groundSeed23=[];
 if policy==32,E.obsB28=[];E.obsValid28=false;E.obsPlanes28=[];E.obsSeed28=[];E.obsMeta28=[];elseif isSD29(C),[E.obsB28,E.obsValid28,E.obsPlanes28,E.obsSeed28,E.obsMeta28]=terminalCertificate29(x,C,obs,geo);else,[E.obsB28,E.obsValid28,E.obsPlanes28,E.obsSeed28,E.obsMeta28]=obsCertificate28(x,C,obs,geo);end
else,[E.groundB24,E.groundValid24,~,E.groundSeed23]=groundCertificate23(x,C,3:5);end
if policy==32
 j=1;if isPre30(C),j=C.SD29.phase30;end
 [E.jointB32,jok,E.obsSeed28,meta]=jointCert33(x,C,j);E.jointValid32=repmat(jok,4,1);
 E.groundB24=E.jointB32(3:5);E.groundValid24=jok;E.obsB28=E.jointB32(6:end);E.obsValid28=jok;E.obsMeta28=meta;
end
if nargin<12,raw44=nominal44(C,x,rr);end
E.raw=raw44.u;E.rawOK=raw44.ok;E.setupError=[E.setupError,raw44.err];E.raw_ms=raw44.ms;E.sourceAudit44_ms=0;
E.mode38=mode;E.BOK=false;E.BnomExact=false;E.B_ms=0;
if ismember(mode,[0 2]),tt=tic;try,E=setupB14(E);catch ME,E.setupError=[E.setupError,' B:',ME.message];end;E.B_ms=1000*toc(tt);end
E.flat_ms=0;E.ClegacyOK=false;E.ClegacyT=NaN;if ismember(mode,[0 3])
t=tic;try
 if mode==0
  try,[P,~,R]=series05(x,up,p,H,6);j=actualJet05(P,R,H);[Y,psi]=lift03(x,j(1:4),p);[wc,G]=map03(Y,psi,p);f0=flat(Y,psi,wc+G*[j(5)/p.vz6Max;up(2:4)./p.tauMax],p);E.ClegacyT=f0.u(1);E.ClegacyOK=norm(f0.x-x,inf)<1e-6&&norm(f0.u-up,inf)<1e-5;catch,end
 end
 E=setupC15(E);
catch ME,E.setupError=[E.setupError,' C:',ME.message];end;E.flat_ms=1000*toc(t);
end
E.D_ms=0;if ismember(mode,[0 4 5 6])
t=tic;try
 assert(E.rawOK,'Raw HLC unavailable');if isGenerated39(C)&&mode==4,E.rt=CBF_REV039_D1_RESIDUAL(x,E.raw,p,H,rr,C.gain{:});else,E.rt=residual06(x,E.raw,p,H,rr,C.gain{:});end;E.seed=min(E.center+E.scale,max(E.center-E.scale,E.raw));
 % Interior positive-thrust seed if box projection lies on zero-thrust chart singularity. Seed ONLY.
 if E.seed(1)<=p.Tmin,E.seed(1)=(p.Tmin+min(p.Tmax,max(p.Tmin,up(1))))/2;end
 if ~all(isfinite(E.seed))||E.seed(1)<=p.Tmin||E.seed(1)>p.Tmax,E.seed(1)=E.center(1);end
 if ismember(mode,[0 4 6]),E.Dpoly25=fitD25(E);[rp,J]=evalD25(E,E.seed);if isGenerated39(C)&&mode==4,E.DseedValue44=rp;else,rd=residual06(x,E.seed,p,H,rr,C.gain{:});Jd=jacResidual06(x,E.seed,diag(E.scale),p,H,rr,C.gain{:});assert(norm(rp-rd,inf)<1e-8*(1+norm(rd,inf))&&norm(J-Jd,inf)<1e-8*(1+norm(Jd,inf)),'D polynomial seed audit mismatch');end;else,J=jacResidual06(x,E.seed,diag(E.scale),p,H,rr,C.gain{:});end;E.rs=max([sqrt(sum(J.^2,2)),abs(E.rt),1e-8*ones(4,1)],[],2);E.DOK=all(isfinite([E.rt;E.rs]));E.Jseed=J;
catch ME,E.setupError=[E.setupError,' joint:',ME.message];end;E.D_ms=1000*toc(t);
end
E.exp_ms=0;if ismember(mode,[0 5])
t=tic;try
 assert(E.DOK,'Joint D setup unavailable');E.es=explicitCoord24(E,E.seed);E.en=explicitCoord24(E,E.raw);J=zeros(4);d=[min(1e-5*E.scale(1),max(1e-12,abs(E.seed(1))/4));0;0;0];J(:,1)=(explicitCoord24(E,E.seed+d)-explicitCoord24(E,E.seed-d))/(2*d(1)/E.scale(1));ee=rr(3,1:2)'-x([15 18]);jet=nativeJet05(F*ee+E.es(1),ee,F);[~,~,BB]=D2base24(E,jet);J(2:4,2:4)=BB*diag(p.tauMax);
 E.ers=max([sqrt(sum(J.^2,2)),abs(E.en-E.es),1e-8*ones(4,1)],[],2);ss=svd(diag(1./E.ers)*J);E.expSigma=ss(end);E.expCond=ss(1)/max(ss(end),realmin);ue=explicitMap24(E,E.es);un=explicitMap24(E,E.en);E.expNomErr=norm(un-E.raw,inf);assert(norm(ue-E.seed,inf)<1e-7*(1+norm(E.seed,inf))&&E.expNomErr<1e-7*(1+norm(E.raw,inf)),'Explicit round trip failed');E.expOK=true;
catch ME,E.setupError=[E.setupError,' explicit:',ME.message];end;E.exp_ms=1000*toc(t);
end
E.exact_ms=0;if ismember(mode,[0 6])
t=tic;try
 assert(E.DOK,'Joint D setup unavailable');
 if ismember(policy,[28 32])
  E.trueSeed=E.seed;if ~isempty(E.obsSeed28),E.trueSeed=E.obsSeed28;end
  if all(inputMargin06(E.raw,p)>=0)&&E.raw(1)>0
   SS=struct('idx',6:(5+3*numel(obs)),'geo',geo);if policy==32,SS.idx=1:(5+3*numel(obs));end;[gn,hn]=rows16(E,SS,policy,E.raw,4);if all(gn>=-1e-9)&&all(hn>=-1e-9),E.trueSeed=E.raw;end
  end
 else
 assert(E.groundValid24,'P26 witness chart unavailable');E.trueSeed=E.groundSeed23;
  % Nominal identity: if the original actual input already satisfies the same
  % hard rows, its exact forward image is the chart origin. Otherwise center
  % once on the P26 witness. Never change branch during the optimization.
  if all(inputMargin06(E.raw,p)>=0)
   Ep=E;Ep.B12idx=(3:5)';Ep.B12=E.groundB24;Ep.B12valid=E.groundValid24;[gn,hn]=rows16(Ep,task10(6),26,E.raw,8);
   if all(gn>=-1e-9)&&all(hn>=-1e-9),E.trueSeed=E.raw;end
  end
  end % policy-specific chart anchor only
  E.ts=residual06(x,E.trueSeed,p,H,rr,C.gain{:});[~,J]=evalD25(E,E.trueSeed);
  E.trueCondOld31=cond(diag(1./E.rs)*J);
  if policy==32||(policy==28&&isPre30(C))
   % Separate numerical coordinate scaling from ORIGINAL cost weighting.
   % A huge nominal residual must not be used to decide local rank.
   costScale=E.rs;chartScale=max(sqrt(sum(J.^2,2)),1e-8);
   E.rs=chartScale;E.trueCostWeight31=chartScale./costScale;
  end
  J=diag(1./E.rs)*J;
  ss=svd(J);E.trueSigma=ss(end);E.trueCond=ss(1)/max(ss(end),realmin);assert(rcond(J)>1e-12,'True virtual witness chart singular');[us,ee]=trueMap09(E,E.ts);assert(ee<2e-9&&norm(us-E.trueSeed,inf)<1e-5*(1+norm(E.trueSeed,inf)),'True local seed round trip failed');E.exactOK=true;if mode==0,try,un=trueMap09(E,E.rt);E.trueNomErr=norm(un-E.raw,inf);catch,end;end
catch ME,E.setupError=[E.setupError,' true:',ME.message];end;E.exact_ms=1000*toc(t);
end
if isGenerated39(C)
 if ~isPre30(C)||C.SD29.phase30>C.SD29.P30.N,E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);
 else
  E.K44prefix=prefixContext44(E);
  % Optional branch only: skip when angular momentum makes next contraction set
  % impossible even with maximal allowed torque. Old prefix is always retained.
  sg=norm(sqrt(p.J).*x(10:12));
  if sg<=C.SD29.smax+H*norm(p.tauMax./sqrt(p.J))
   E.K41=directContext41(E);
  end
 end
end
end

function r=explicitCoord09(E,u)
% Explicit smooth local jet convention, not true ZOH derivatives.
p=E.C.p;F=E.C.gain{1};F2=E.C.gain{2};F4=E.C.gain{3};x=E.x;rr=E.rr;
q=x(19:21);qd=cross(x(22:24),q);b=rotation03(x(4:6))*[0;0;1];az=-p.g+q(3)*(u(1)*(q'*b)-p.m*p.L*(qd'*qd))/(p.m+p.ml);v1=az-rr(3,3);e=rr(3,1:2)'-x([15 18]);jet=nativeJet05(v1,e,F);
[ub,~,B]=fromJet06(x,rr,p,[jet.',0],F2,F4,zeros(3,1));r=[v1-F*e;B*(u(2:4)-ub(2:4))];
end
function [u,j,vs]=explicitMap09(E,r)
F=E.C.gain{1};e=E.rr(3,1:2)'-E.x([15 18]);j=nativeJet05(F*e+r(1),e,F);[u,vs]=fromJet06(E.x,E.rr,E.C.p,[j.',0],E.C.gain{2},E.C.gain{3},r(2:4));
end
function [u,err,niter]=trueMap09(E,target)
% Pure virtual target -> local exact root. Thrust eliminated analytically.
% No clipping, no real-input objective, no hidden fallback; branch anchored
% at E.trueSeed. Newton is a root solver, not a second safety optimization.
p=E.C.p;x=E.x;rr=E.rr;F=E.C.gain{1};q=x(19:21);b=rotation03(x(4:6))*[0;0;1];qd=cross(x(22:24),q);
if isequal(target,E.ts),u=E.trueSeed;err=0;niter=0;return;end % exact chart origin, defined by forward map
az=F*(rr(3,1:2)'-x([15 18]))+target(1)+rr(3,3);T=((p.m+p.ml)*(az+p.g)+p.m*p.L*q(3)*(qd'*qd))/(q(3)*(q'*b));assert(isfinite(T),'Nonfinite target thrust');
% Fix yaw by its affine torque equation; leave two normalized coordinates.
D=diag(E.scale);D=D(:,2:4);u0=[T;zeros(3,1)];f=@(u)evalD25(E,u);r0=f(u0);a=([0,sin(x(4)),cos(x(4))]/cos(x(5))).*(p.tauMax./p.J)'; % exact yaw acceleration torque row
[aa,k]=max(abs(a));assert(aa>1e-12,'Yaw inverse singular');j=setdiff(1:3,k);c=(target(4)-r0(4))/a(k);l=-a(j)'/a(k);y=E.trueSeed(j+1)./p.tauMax(j);map=@(y)expand07(y,j,k,c,l);L=zeros(3,2);L(j,:)=eye(2);L(k,:)=l';
% Horizontal residual is quadratic in torque at fixed T. After eliminating
% yaw, evaluate its six coefficients in one batch at the seed. The exact
% emitted residual is always rechecked. No global inverse claim.
base=u0+D*map(y);r=(f(base)-target)./E.rs;err=norm(r,inf);niter=0;if err<2e-10,u=base;err=norm((residual06(x,u,p,E.C.H,rr,E.C.gain{:})-target)./E.rs,inf);assert(err<2e-9,'D3 polynomial/source mismatch');return;end
DL=D*L;Y=[zeros(2,1),eye(2),-eye(2),[1;1]];K=(f(base+DL*Y)-target)./E.rs;K=K(2:3,:);
c0=K(:,1);K1=(K(:,2:3)-K(:,4:5))/2;K2=(K(:,2:3)+K(:,4:5))/2-c0;K12=K(:,6)-K(:,2)-K(:,3)+c0;
fun=@(z)c0+K1*z+K2*(z.^2)+K12*(z(1)*z(2));z=zeros(2,1);
for niter=1:8
 r=fun(z);er=norm(r,inf);if er<2e-11,break;end
 J=K1+2*K2.*z'+K12*[z(2),z(1)];assert(rcond(J)>1e-12,'True virtual branch Jacobian singular');dz=-J\r;ok=false;
 for kls=0:5,zz=z+2^(-kls)*dz;if all(isfinite(zz))&&norm(zz,inf)<1e6&&norm(fun(zz),inf)<er,z=zz;ok=true;break;end,end
 if ~ok,break;end
end
u=base+DL*z;err=norm((residual06(x,u,p,E.C.H,rr,E.C.gain{:})-target)./E.rs,inf);assert(err<2e-9,'True virtual polynomial inverse did not converge');
end

function [z0,zref,lo,hi]=coords09(E,mode)
p=E.C.p;zraw=(E.raw-E.center)./E.scale;lo=-ones(4,1);hi=-lo;
switch mode
 case {1,4},zref=zraw;z0=min(hi,max(lo,zref));
 case 2,zref=E.Bref;z0=E.Bseed;lo=[-1;-inf(3,1)];hi=[1;inf(3,1)];
 case 3,zref=E.Cref;z0=E.Cseed;lo=[-1;-inf(3,1)];hi=[1;inf(3,1)];
 case 5,zref=(E.en-E.es)./E.ers;z0=zeros(4,1);lo=-inf(4,1);hi=-lo;
 case 6,zref=(E.rt-E.ts)./E.rs;z0=zeros(4,1);lo=-inf(4,1);hi=-lo;
end
if ismember(mode,[5 6])
 % Both virtual coordinates have exactly the same first-layer v1(T).
 % Restrict only this coordinate by the exact real thrust box; remaining
 % virtual components are constrained through their mapped real torques.
 x=E.x;q=x(19:21);qd=cross(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);F=E.C.gain{1};M=p.m+p.ml;
 r1=-p.g+q(3)*(([p.Tmin;p.Tmax]*(q'*b))-p.m*p.L*(qd'*qd))/M-E.rr(3,3)-F*(E.rr(3,1:2)'-x([15 18]));
 if mode==5,ab=sort((r1-E.es(1))/E.ers(1));else,ab=sort((r1-E.ts(1))/E.rs(1));end
 lo(1)=ab(1);hi(1)=ab(2);z0=min(hi,max(lo,z0));
end
end
function [u,w,target]=command09(E,mode,z)
w=[];target=[];p=E.C.p;
switch mode
 case {1,4},u=E.center+E.scale.*z;
 case 2,[u,w]=Bmap14(E,z);
 case 3,u=Cmap15(E,z);
 case 5,target=E.es+E.ers.*z;u=explicitMap24(E,target);
 case 6,target=E.ts+E.rs.*z;u=trueMap09(E,target);
end
assert(all(isfinite(u)),'Nonfinite input');
end
function V=roll09(E,S,pol,mode,z,n)
[u,w,target]=command09(E,mode,z);V=flow09(E,S,pol,mode,u,w,n);V.target=target;
end
function V=flow09(E,S,pol,mode,u0,w,n)
if all(S.idx<=5),E.obs=[];end
p=E.C.p;H=E.C.H;x=E.x;u=u0;I=S.idx(:);ang=~isempty(I)&&all(I<=2);[h0,hd0,nm,sc0]=h07(x,E.C,E.obs,S.geo,I);h0=h0(I);hd0=hd0(I);sc=sc0(I);nm=nm(I);k=p.lambda*ones(size(I));if ang,k=E.C.kAngle(I);end
A0=angle08(x,E.C,u0);psi0=hd0+k.*h0;cap0=nan(size(I));if ang,cap0=A0.maxF(I)./A0.fscale(I);end
hm=inf(size(I));hHermite=hm;psim=hm;fm=hm;hf=hm;F0=nan(size(I));b0=nan(size(I));bend=b0;bmin=b0;browmin=b0;maxb0=b0;im=Inf;other=Inf;body=Inf;tension=Inf;inputScaled=inf(8,1);ugrid=repmat(inputMargin06(u0,p),1,2);umatrix=repmat(u0,1,2);lastH=[];lastHd=[];lastX=[];
for j=0:n
 % All methods hold the SAME selected real u over the tick.
 [hh,dd,~,ss]=h07(x,E.C,E.obs,S.geo,I);h=hh(I);hd=dd(I);psi=hd+k.*h;hm=min(hm,h);hHermite=min(hHermite,h);psim=min(psim,psi);if j>0,hf=min(hf,h);end
 if j>0&&~isempty(I)&&~isequal(I,1)
  [mh,mi]=hermite13(lastH,lastHd,h,hd,H/n);hm=min(hm,mh);hHermite=min(hHermite,mh);hf=min(hf,mi);
  if ismember(pol,[20 21 22 23 24 25 27]),[ml,il]=groundStep17(lastX,u,E.C,I,lastH,lastHd,H/n);hm=min(hm,ml);hf=min(hf,il);end
 end
 lastH=h;lastHd=hd;lastX=x;
 if ang,a=angle08(x,E.C,u);F=a.F(I)./a.fscale(I);fm=min(fm,F);if j==0,F0=F;end;end
 if pol>=6&&pol<12
  B=barrier11(x,E.C,u,pol,a);bend=B.b(I);br=B.row(I)./B.scale(I);
  if j==0,b0=bend;bmin=bend;browmin=br;maxb0=B.maxrow(I);else,bmin=min(bmin,bend);browmin=min(browmin,br);end
 end
 % Actual input box evaluated once outside the state integration.
 oi=setdiff(1:numel(hh),I);if ~isempty(oi),if any(~isfinite(hh(oi))),other=NaN;elseif isfinite(other)||isinf(other),other=min(other,min(hh(oi)./ss(oi)));end;end;body=min(body,hh(1));q=x(19:21);qd=cross(x(22:24),q);bb=rotation03(x(4:6));tension=min(tension,p.ml/(p.m+p.ml)*(p.m*p.L*(qd'*qd)-u(1)*(q'*bb(:,3))));
 if j<n,x=stateflow04(x,u,E.C.P,H/n,1);end
end
% Exact for constant vertical acceleration, Hermite candidate extrema otherwise.
% Ideal flat ZOH: quadratic interpolation on three adjacent input samples.
% It detects between-grid extrema, but is not a rigorous interval bound.
umin=inputMargin06(u0,p);utmin=zeros(8,1);im=min(umin);inputScaled=umin./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];
rec0=NaN;recend=NaN;
if pol>=12
 ref=1;
 if pol==32,b0=E.jointB32;rec0=all(E.jointValid32);[bend,vend]=jointB32(x,endCert37(E),true);recend=all(vend);
 elseif pol==28,b0=E.obsB28;rec0=E.obsValid28;if isPre30(E.C),[bend,recend]=cert30(x,E.C,min(E.C.SD29.P30.N+1,E.C.SD29.phase30+1));elseif isSD29(E.C),[bend,recend]=terminalCertificate29(x,E.C,E.obs,S.geo);else,[bend,recend]=obsCertificate28(x,E.C,E.obs,S.geo);end
 else
 if isfield(E,'B12')&&isequal(E.B12idx,I),b0=E.B12;rec0=E.B12valid;else,[b0,rec0]=candidate13(E.x,E.C,I,pol,ref);end
 [bend,recend]=candidate13(x,E.C,I,pol,ref);end;bmin=min(b0,bend);browmin=nan(size(I));maxb0=nan(size(I));
end
% policy1: only physical h; policy2: h and endpoint psi; policy3 (angle)
% actual HOCBF on sampled points, endpoint psi and max-box capability.
% For outside-psi cases still diagnose recovery, never label invariant.
if pol==26,[ma,hf]=groundHold24(E.x,u0,E.C,I,h0,hd0,H);hm=min(hm,ma);end
planeHold28=[];if pol==32
 [g,jh,jm]=jointGate32(E,S,u0,n,x);hm(1:5)=min(hm(1:5),jh(1:5));planeHold28=jh(6:end);
 elseif pol==28
 if isSD29(E.C),[g,planeHold28]=terminalGate29(E,S,u0);else,[planeHold28,hplane]=obsHold28(E.x,u0,E.C,E.obsPlanes28);g=[hplane/.1;inputScaled];end
 else,g=[hf./sc;inputScaled];end;if ~ang,fm=nan(size(I));end;endcap=nan(size(I));if ang,endcap=a.maxF(I)./a.fscale(I);end
if pol>=6
 if pol==32 % jointGate32 already includes all terminal rows and actual box
 elseif pol==28,if ~isSD29(E.C),bgate=bend;if ~recend,bgate=min(bgate,-.1);end;g=[g;(bgate-target18(b0,E.C,pol))/.1];end;else,g=[g;(bend-target18(b0,E.C,pol))./sc];end;if isCT11(pol),g=[g;browmin];end
elseif pol>=2,g=[g;(psi-(1-p.gamma)*psi0)./(k.*sc)];end
if pol==3,g=[g;fm;endcap];elseif pol==4,g=[g;fm];elseif pol==5,g=[g;F0];end
inK=all(h0./sc>=-1e-10);if pol>=6,inK=inK&&all(b0./sc>=-1e-10);if pol>=12,inK=inK&&rec0;end;elseif pol>=2,inK=inK&&all(psi0./(k.*sc)>=-1e-10);end;if pol==3,inK=inK&&all(cap0>=-1e-10);end
endK=all(h./sc>=-1e-8);if pol>=6,endK=endK&&all(bend./sc>=-1e-8);if pol>=12,endK=endK&&recend;end;elseif pol>=2,endK=endK&&all(psi./(k.*sc)>=-1e-8);end;if pol==3,endK=endK&&all(endcap>=-1e-8);end
V=struct('g',g,'h0',h0,'hd0',hd0,'psi0',psi0,'cap0',cap0,'hm',hm,'hHermite',hHermite,'hend',h,'psiEnd',psi,'psiMin',psim,'fm',fm,'F0',F0,'endcap',endcap,'inK',inK,'endK',endK,'inputMin',im,'other',other,'body',body,'tension',tension,'u0',u0,'xend',x,'scale',sc,'names',{nm},'ok',true,'b0',b0,'bend',bend,'bmin',bmin,'browmin',browmin,'maxb0',maxb0,'recoveryOK0',rec0,'recoveryOKend',recend,'inputGrid',ugrid,'inputMinRows',umin,'inputMinTime',utmin,'inputStart',umatrix(:,1),'inputEnd',umatrix(:,end));
V.planeHold28=planeHold28;if pol==32,V.jointMargins32=jm;end;assert(all(isfinite(g))&&all(isfinite(x)),'Nonfinite constraint evaluation');
end

function [d,row,margin]=trial09(E,S,pol,mode,solver)
if ~isfield(E,'trueCostWeight31'),E.trueCostWeight31=ones(4,1);end
if all(S.idx<=5),E.obs=[];end
p=E.C.p;I=S.idx(:);[h,hd,~,sc]=h07(E.x,E.C,E.obs,S.geo,I);h=h(I);hd=hd(I);sc=sc(I);ang=~isempty(I)&&all(I<=2);a=angle08(E.x,E.C,E.up);k=p.lambda*ones(size(h));if ang,k=E.C.kAngle(I);end;psi=hd+k.*h;cap=NaN;maxF=NaN;if ang,cap=min(a.maxF(I)./a.fscale(I));maxF=min(a.maxF(I));end
bms=0;inK=all(h./sc>=-1e-10);if pol>=12,tB=tic;E.B12idx=I;rf=1;if pol==32,E.B12=E.jointB32;E.B12valid=all(E.jointValid32);elseif pol==26,E.B12=E.groundB24;E.B12valid=E.groundValid24;elseif pol==28,E.B12=E.obsB28;E.B12valid=E.obsValid28;else,[E.B12,E.B12valid]=candidate13(E.x,E.C,I,pol,rf);end;bms=1000*toc(tB);inK=inK&&E.B12valid&&all(E.B12./sc>=-1e-10);elseif pol>=6,B=barrier11(E.x,E.C,E.up,pol,a);inK=inK&&all(B.b(I)./sc>=-1e-10);elseif pol>=2,inK=inK&&all(psi./(k.*sc)>=-1e-10);end;if pol==3,inK=inK&&cap>=-1e-10;end
outRate=any(abs(h./sc)<1e-9&hd./sc< -1e-8);outAcc=false;if ang,outAcc=any(abs(h)<1e-10&abs(hd)<1e-9&a.maxdd(I)<-1e-8);elseif ~isempty(I)&&all(I>=3&I<=5),[~,aa]=groundAccel13(E.x,E.C,I);outAcc=any(abs(h)<1e-10&abs(hd)<1e-9&aa< -1e-8);elseif pol==27,[~,aa]=groundAccel13(E.x,E.C,3:5);outAcc=any(abs(h)<1e-10&abs(hd)<1e-9&[a.maxdd;aa]<-1e-8);end
row=cell(1,44);row(:)={NaN};row(1:15)={E.Param,E.Case,E.tag,S.name,S.geo,pol,mode,solver,'NOT_RUN',mn10(h),mn10(psi),cap,inK,outRate,outAcc};row{43}=maxF;d=struct('case',E.Case,'param',E.Param,'mode',mode,'policy',pol,'solver',solver,'S',S,'inK',inK,'rawInput',E.raw,'previousInput',E.up);margin=cell(0,17);
if any(h./sc< -1e-9),row{9}='INITIAL_PHYSICAL_OUTSIDE';return;end
if pol==32&&~inK,row{9}='JOINT_INITIAL_SET_OUTSIDE';return;end
if isPre30(E.C)&&~inK,row{9}='PREDECESSOR_CERTIFICATE_LOST';return;end
if ismember(pol,[28 32])&&~(isfield(E.C,'local52')&&E.C.local52),[~,~,unseenLB]=unseenBound27(E.C,E.x);if unseenLB<0,row{9}='SENSOR_DOMAIN_UNCERTIFIED';return;end;end
if outRate,row{9}='BOUNDARY_OUTWARD_RATE_IMPOSSIBLE';return;end
if outAcc,row{9}='BOUNDARY_ACCEL_IMPOSSIBLE';return;end
d.setupError=E.setupError;d.trueSigma=E.trueSigma;d.trueCond=E.trueCond;d.expSigma=E.expSigma;d.expCond=E.expCond;
if ~E.rawOK,row{9}='HLC_UNAVAILABLE';return;end
if (mode==2&&~E.BOK)||(mode==3&&~E.flatOK)||(mode==4&&~E.DOK)||(mode==5&&~E.expOK)||(mode==6&&~E.exactOK),row{9}='INPUT_CHART_UNAVAILABLE';return;end
[z0,zref,lo,hi]=coords09(E,mode);flex37=pol==32&&isGeneral34(E.C)&&ismember(mode,[1 4])&&(~isPre30(E.C)||E.C.SD29.phase30>E.C.SD29.P30.N||isfield(E,'K41'));lo4=lo;hi4=hi;oldT37=NaN;nc38=0;N038=[];V38=[];
% Exact coordinate change on terminal branch only. Prefix continuation keeps its original mapping.
floor45=flex37&&isfield(E,'K39')&&(~isPre30(E.C)||E.C.SD29.phase30>E.C.SD29.P30.N);
if flex37
 oldT37=E.C.J33T;if isPre30(E.C),oldT37=E.C.SD29.P30.T;end
 if floor45
  u0=E.center+E.scale.*z0;z0=[z0;max(0,(oldT37-groundFloor45(E,u0))/E.scale(1))];zref=[zref;max(0,(oldT37-groundFloor45(E,E.raw))/E.scale(1))];lo=[lo;0];hi=[hi;2];
 else
  z0=[z0;(oldT37-E.center(1)-E.scale(1)*z0(1))/E.scale(1)];zref=[zref;(oldT37-E.raw(1))/E.scale(1)];lo=[lo;-2];hi=[hi;2];
 end
 if isPre30(E.C)&&~isGenerated39(E.C),nc38=numel(E.C.SD29.P30.sep);[N038,V38]=normalChart38(E.C);end
 z0=[z0;zeros(2*nc38,1)];zref=[zref;zeros(2*nc38,1)];lo=[lo;-inf(2*nc38,1)];hi=[hi;inf(2*nc38,1)];
end
nd=numel(z0);ns=8;nv=32;if isequal(I,1)&&pol==12,ns=4;nv=16;elseif isempty(I),ns=4;nv=8;elseif isequal(I,2)&&ismember(pol,[16 17 18 19]),ns=4;nv=16;end;if ismember(pol,[21 22 23 24 25 26 27]),ns=8;nv=8;end;if ismember(pol,[2 28])&&all(I>=6),ns=2;nv=4;end;if pol==32,ns=4;nv=4;end;ng=numel(I)+8+(pol>=2)*numel(I)+(2*(pol==3)+(pol==4)+(pol==5)+isCT11(pol))*numel(I);cache=[];cached=[];memoZ44=zeros(nd,0);memoV44={};memoHits44=0;boxOptimal44=false;fast44=pol==32&&isGenerated39(E.C)&&ismember(mode,[1 4]);evals=0;bad=0;badReason='';best=[];bestU=[];bv=Inf;br=Inf;bc=Inf;ef=0;recover=(pol==25&&E.B12<0);cachedFirst=NaN;cachedBase=[];cachedBeta=[];cachedY=[];cachedPsi=[];t=tic;opt50=[0 0 0 0 0 0 0 0 0];
% Always test raw nominal if coordinates can represent it. No clipping of objective.
if mode==6,d.trueChartSeed=E.trueSeed;end;d.nominalInBounds=all(zref(1:4)>=lo4)&&all(zref(1:4)<=hi4);if d.nominalInBounds,[V,ok]=evaluate09(zref,true);else,V=struct();ok=false;end;d.nominal=V;d.nominalOK=ok;d.zref=zref;if flex37&&d.nominalInBounds&& (isempty(best)||bv>1e-9)
 zNom37=zref;zNom37(5)=0;[V37,ok37]=evaluate09(zNom37,true);if ok37&&~isempty(best)&&isequal(best,zNom37)&&bv<=1e-9,ok=true;end
end
% Only when both existing nominal proof coordinates fail, try Tstar=u(1)
% projected onto the analytic proof interval. This changes NO actual input.
if fast44&&floor45&&d.nominalInBounds&&(isempty(best)||bv>1e-9)
 zz48=zref;tf48=groundFloor45(E,E.raw);zz48(5)=max(0,(E.raw(1)-tf48)/E.scale(1));
 if zz48(5)>0&&~isequal(zz48,zref)&&tf48+E.scale(1)*zz48(5)<=p.Tmax
  [v48,o48]=evaluate09(zz48,false);if o48&&all(v48.g>=0)&&all(v48.hm>=0),evaluate09(zz48,true);ok=true;end
 end
end
% REV055: test one analytic receding-object normal per failed object, only
% if the already evaluated nominal fails OBSTACLE rows (physical rows pass).
% No new input candidate, objective, solver, future obstacle or route.
d.normal55=[0 0 0 NaN NaN NaN 0];
if fast44&&floor45&&d.nominalInBounds&&~isempty(E.K39.options)&&(isempty(best)||bv>1e-9)&&isfield(E.C,'local52')&&E.C.local52
 t55=tic;ix55=0;val55=-Inf;no55=numel(E.K39.options);ni55=5+3*no55;
 for j55=1:size(memoZ44,2)
  zz55=memoZ44(:,j55);vv55=memoV44{j55};if ~isequal(zz55(1:4),zref(1:4))||any(zz55<lo)||any(zz55>hi),continue;end
  if numel(vv55.g)~=18+6*no55||numel(vv55.hm)~=ni55,continue;end
  if all(vv55.hm(1:5)>=0)&&all(vv55.g([1:5,ni55+(1:13)])>=0)&&all(isfinite(vv55.g))&&all(isfinite(vv55.hm))
   q55=min([vv55.g;vv55.hm/.1]);if q55>val55,ix55=j55;val55=q55;end
  end
 end
 if ix55>0
  zz55=memoZ44(:,ix55);v55=memoV44{ix55};u55=v55.u0;T55=thrust37(zz55,u55);
  [K55,g55,h55,a55]=recedingNominal55(E,u55,T55,v55.g,v55.hm);
  d.normal55=[1,a55(1),a55(2),val55,a55(3),T55,0];
  if a55(2)>0
   % Existing final gate uses this exact same context and commits the winning
   % complete schedules. Discard memoized rows from the old context.
   E.K39=K55;memoZ44=zeros(nd,0);memoV44={};cache=[];cached=[];
   best=zz55;bestU=u55;bv=0;br=0;bc=0;ok=true;
   V=v55;V.g=g55;V.hm=h55;d.nominal=V;d.nominalOK=true;
  end
 end
 d.normal55(7)=1000*toc(t55);
end
if fast44&&mode==1&&~d.nominalInBounds
 % The orthogonal projection in the actual scaled coordinates is the
 % unique minimizer of the A objective on the input box. It is globally
 % optimal on ANY subset of that box if independently hard-certified.
 [vp44,op44]=evaluate09(z0,false);
 if op44&&all(vp44.g>=0)&&all(vp44.hm>=0),evaluate09(z0,true);boxOptimal44=~isempty(best)&&isequal(best,z0);end
 if ~boxOptimal44&&flex37
  zz44=z0;zz44(5)=0;[vp44,op44]=evaluate09(zz44,false);
  if op44&&all(vp44.g>=0)&&all(vp44.hm>=0),evaluate09(zz44,true);boxOptimal44=~isempty(best)&&isequal(best,zz44);end
 end
 if ~boxOptimal44&&floor45
  zz48=z0;uu48=E.center+E.scale.*z0(1:4);tf48=groundFloor45(E,uu48);zz48(5)=max(0,(uu48(1)-tf48)/E.scale(1));
  if zz48(5)>0&&~isequal(zz48,z0)&&tf48+E.scale(1)*zz48(5)<=p.Tmax
   [v48,o48]=evaluate09(zz48,false);if o48&&all(v48.g>=0)&&all(v48.hm>=0),evaluate09(zz48,true);boxOptimal44=~isempty(best)&&isequal(best,zz48);end
  end
 end
end
if boxOptimal44,z=best;ef=1;
elseif ok&&~isempty(best)&&isequal(best(1:4),zref(1:4))&&bv<=1e-9&&br<=1e-10&&all(best>=lo)&&all(best<=hi),z=best;ef=1;
else
 z=z0;evaluate09(z,true);
 if isempty(I)||ismember(mode,[4 6])||ismember(pol,[21 22 23 24 25 26 27 32])
  % Independent bounded witness, passed through the SAME input map.
  [zs,seedOK]=inputSeed13(E,mode,lo4,hi4);if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
  if pol==26
   if mode~=6,[zs,seedOK]=groundSeed23(E,mode,lo,hi);if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end;end
  elseif ismember(mode,[2 3 4 5 6])||(mode==1&&~recover)
   [zs,seedOK]=midSeed14(E,mode,lo4,hi4);if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
  end
 end
 if ismember(pol,[28 32])
  [zs,seedOK]=obsSeed28(E,mode,lo4,hi4);if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
 end
 if pol==32&&~isJoint33(E.C)
  % Individual witnesses are only seeds of ONE common problem.
  for pk=[12 25 26]
   if pk==26,[zs,seedOK]=groundSeed23(E,mode,lo,hi);else,[zs,seedOK]=recoverySeed12(E,1+double(pk==25),mode,lo,hi,pk);end
   if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
  end
 end
 if pol>=12&&~ismember(pol,[25 26 28 32])&&(isempty(best)||bv>1e-9)
  [zs,seedOK]=recoverySeed12(E,I,mode,lo,hi,pol);d.recoverySeedTested=seedOK;
  if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
  if ismember(pol,[16 17 18])
   [zs,seedOK]=arcSeed15(E,mode,lo,hi);if seedOK,evaluate09(zs,true);if ~isempty(best),z=best;end;end
  end
 end
 if flex37
  zTry37=z0;zTry37(5)=0;evaluate09(zTry37,true);if ~isempty(best),z=best;end
 end
 if isempty(I)&&mode==1&&~isempty(best)&&isequal(best,z0)&&bv<=1e-9
  % Exact projection for A. Final actual input still rechecked.
  ef=1;
 elseif solver==1
  if fast44&&isfield(E.C,'qp44'),op=E.C.qp44;else,op=optimoptions('quadprog','Display','off','Algorithm','active-set');if ismember(pol,[21 22 23 24 25 26 27 28 32]),op.MaxIterations=40;end;end
  maxit=4; % fixed bounded SQP budget; no second solver/policy after failure
  for it=1:maxit
   opt50(1)=opt50(1)+1;
   [V,ok]=evaluate09(z,true);if ~ok,ef=-8;break;end
   rr=costres(z);vg=qpRows13(V,E,mode);sel=1:numel(vg);if pol==26&&numel(I)==3,sel=1:12;end;vg=vg(sel);J=zeros(numel(rr),numel(z));G=zeros(numel(vg),numel(z));good=true;
   try
    step=1e-5*ones(nd,1);step(z+step>hi)=-1e-5;
    if mode==6
     [~,Ju]=evalD25(E,V.u0);Ju=diag(1./E.rs)*Ju;assert(rcond(Ju)>1e-12,'D3 local implicit Jacobian singular');Du=diag(E.scale)/Ju;
     UP=V.u0+Du*diag(step);J=diag(E.trueCostWeight31);
    elseif ismember(mode,[1 4])
     UP=V.u0+diag(E.scale.*step(1:4));J=eye(4);
     if mode==4,[~,Jd]=evalD25(E,V.u0);J=[diag(1./E.rs)*Jd;1e-3*eye(4)];end
     if flex37,J=[J,zeros(size(J,1),nd-4)];end
    elseif mode==5
     % At fixed first virtual coordinate remaining torque map is exactly affine.
     commandTrial15(z);BB=cachedBeta;Dtor=BB\diag(E.ers(2:4));UP=V.u0+[[0;zeros(3,1)],[zeros(1,3);Dtor*diag(step(2:4))]];J=eye(4);
     zz=z;zz(1)=zz(1)+step(1);try,UP(:,1)=commandTrial15(zz);catch,step(1)=-step(1);zz=z;zz(1)=zz(1)+step(1);UP(:,1)=commandTrial15(zz);end
    else
     UP=zeros(4,4);J=eye(4);
     for jj=1:4,zz=z;zz(jj)=zz(jj)+step(jj);try,UP(:,jj)=commandTrial15(zz);catch,step(jj)=-step(jj);zz=z;zz(jj)=zz(jj)+step(jj);UP(:,jj)=commandTrial15(zz);end,end
    end
    if flex37
     Z37=repmat(z,1,nd)+diag(step);UP37=E.center+E.scale.*Z37(1:4,:);Ec37=E;Ec37.nextT37=thrust37(Z37,UP37);if nc38>0,Ec37.nextNormals38=decodeNormals38(N038,V38,Z37(6:end,:));end;GG=rows16(Ec37,S,pol,UP37,ns);
    else,GG=rows16(E,S,pol,UP,ns);end;G=(GG(sel,:)-vg)./step';
   catch ME,good=false;badReason=getReport(ME,'extended','hyperlinks','off');end
   if ~good,ef=-8;break;end
   try
    if ismember(pol,[21 22 23 24 25 26 27 28 32])&&min(vg)<-1e-9
     % Elastic restoration is an INTERNAL search direction only. A signed
     % residual variable permits seeking a small interior margin. No slack
     % survives into the actual physical/terminal rows or output gate.
     % The linearized real input box remains hard even in restoration.
     slackMask=ones(numel(vg),1);slackMask(numel(I)+(1:8))=0;
     [zz,~,ef]=quadprog(diag([1e-4*ones(1,nd),2]),[zeros(nd,1);1],[-G,-slackMask],vg,[],[],[lo-z;-1e-4],[hi-z;Inf],[zeros(nd,1);max(0,-min(vg))],op);
     if isempty(zz),dz=[];else,dz=zz(1:nd);end
    elseif recover&&recoveryDeficit(V)>1e-10
     % Same feasible rows. First minimize the outstanding negative B_next,
     % capped at zero; the auxiliary variable is an OBJECTIVE epigraph only.
     % It cannot relax a single physical, box or endpoint row.
     bi=vg(end)+target18(E.B12,E.C,pol)/.1;
     [zz,~,ef]=quadprog(diag([1e-7*ones(1,4),1e-10]),[zeros(4,1);1],[-G,zeros(numel(vg),1);-G(end,:),-1],[vg;bi],[],[],[lo-z;0],[hi-z;Inf],[zeros(4,1);max(0,-bi)],op);
     if isempty(zz),dz=[];else,dz=zz(1:4);end
    else
     Jq=J;rq=rr;
     if fast44&&mode==4,cs50=max(norm(J(:,1:4),'fro'),1e-12);Jq=J/cs50;rq=rr/cs50;end
     [dz,~,ef]=quadprog(2*(Jq'*Jq)+1e-9*eye(numel(z)),2*Jq'*rq,-G,vg,[],[],lo-z,hi-z,zeros(numel(z),1),op);
    end
   catch ME,d.solverError=ME.message;ef=-999;break;end
   % For the generated joint problem use a descent model even if a local
   % QP cannot return a usable direction. This is not a second solver.
   if fast44&&~recover&&~isempty(best)&&bv<=1e-10&&isequal(best,z)&&~(mode==1&&isfield(E.C,'local52')&&E.C.local52)
    if isempty(dz)||ef<=0,dz=[];opt50(8)=opt50(8)+1;end
    prev=z;before50=bc;
    % First try the full SQP step; exact nonlinear rows, as previously.
    if ~isempty(dz)&&all(isfinite(dz)),evaluate09(prev+dz,true);end
    if ~isequal(best,prev),opt50(2)=opt50(2)+1;
    else
     % Projected Cauchy descent for the same local Gauss-Newton model.
     % Auxiliary certificate coordinate remains free along the SQP direction;
     % no additional real-input target or tracking term is introduced.
     Z50=zeros(nd,0);
     if ~isempty(dz)&&all(isfinite(dz)),Z50=prev+dz*[.5 .25 .125 .0625 .03125];end
     jc=J(:,1:4);gc=jc'*rr;L50=sum(jc(:).^2);
     dc=zeros(nd,1);
     if isfinite(L50)&&L50>0&&all(isfinite(gc))
      dc(1:4)=min(hi4,max(lo4,prev(1:4)-gc/L50))-prev(1:4);
      if norm(dc,inf)>0,Z50=[Z50,prev+dc*[1 .25 .0625]];end
     end
     if opt50(3)==0,batchDescent50(Z50);end
    end
    if isequal(best,prev),opt50(7)=opt50(7)+1;break;end
    opt50(9)=opt50(9)+max(0,before50-bc);z=best;
    if norm(z-prev,inf)<1e-7,break;end
    continue;
   end
   if isempty(dz)||ef<=0,break;end
   % Line-search evaluates exact nonlinear candidates, never relaxes hard constraints.
   if recover
    for ls=0:2,zz=z+2^-ls*dz;[W,ok]=evaluate09(zz,true);if ok&&max(0,-min(W.g))<=max(0,-min(V.g))+1e-10,z=zz;break;end,end
   else
    prev=z;for ls=0:2,zz=prev+2^-ls*dz;evaluate09(zz,true);if ~isempty(best)&&~isequal(best,prev),break;end,end
    if isempty(best)||isequal(best,prev),break;end;z=best;
   end
   if norm(dz,inf)<1e-7,break;end
  end
 else
  op=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',22,'MaxFunctionEvaluations',160,'ConstraintTolerance',1e-8,'OptimalityTolerance',1e-7,'StepTolerance',1e-10);
  try,[z,~,ef]=fmincon(@obj,z0,[],[],[],[],lo,hi,@nl,op);evaluate09(z,true);catch ME,d.solverError=ME.message;ef=-999;end
 end
end
d.optimizer50=opt50;d.memoHits44=memoHits44;d.boxOptimal44=boxOptimal44;ms=1000*toc(t)+bms;row(31:34)={ms,NaN,ef,evals};row{41}=bad;d.lastEvaluationError=badReason;if isempty(best),row{9}='NO_VALID_CANDIDATE';return;end;z=best;bc=norm(costres(z))^2;d.z=z;d.cost=bc;tt=tic;
try
 d.preInverseInput=bestU;d.preInverseMargin=min(inputMargin06(bestU,p));d.preInverseMinG=-bv;src=NaN;jeterr=NaN;reserr=NaN;vserr=NaN;terr=NaN;nomerr=NaN;U=bestU;
 % D1 is already in real coordinates; inverse roundtrip is test-only.
 if ismember(mode,[5 6])
  [rv,j,v,vs]=residual06(E.x,U,p,E.C.H,E.rr,E.C.gain{:});
  if mode==5
   target=E.es+E.ers.*z;[uu,jlocal,vslocal]=explicitMap09(E,target);jeterr=norm(j-jlocal,inf);vserr=norm(vs-vslocal,inf);reserr=norm((rv-target)./E.rs,inf);terr=norm((explicitCoord09(E,uu)-target)./E.ers,inf);nomerr=E.expNomErr;
  else
   [uu,vss]=fromJet06(E.x,E.rr,p,[j.',0],E.C.gain{2},E.C.gain{3},v(2:4)-vs);[ru,ju,~,vsu]=residual06(E.x,uu,p,E.C.H,E.rr,E.C.gain{:});jeterr=norm(ju-j,inf);vserr=max(norm(vss-vs,inf),norm(vsu-vs,inf));reserr=norm((ru-rv)./E.rs,inf);if mode==6,terr=norm((ru-(E.ts+E.rs.*z))./E.rs,inf);nomerr=E.trueNomErr;end
  end
  src=norm(uu-U,inf);U=uu;
 elseif mode==2
  [~,w,Y]=Bmap14(E,z);uu=source03(E.x,Y(3,3:6)',w,p,zeros(4,7));src=norm(uu-U,inf);U=uu;
 elseif mode==3
  zz=Ccoord15(E,U);uu=Cmap15(E,zz);src=norm(uu-U,inf);[PP,QQ,~,yy2]=jet16(E.x,uu,p);vv=[PP(3,3);PP(1:2,7);yy2];truth=[E.Cbasis'*QQ(:,5);yy2];qq=E.x(19:21);qd=cross(E.x(22:24),qq);bb=rotation03(E.x(4:6));az=-p.g+qq(3)*(uu(1)*(qq'*bb(:,3))-p.m*p.L*(qd'*qd))/(p.m+p.ml);terr=max([norm(zz-z,inf),norm((truth-E.Canchor)./E.Cscale-z(2:4),inf),abs(vv(1)-az)/(1+abs(az))]);U=uu;
 end
 % Never propagate a grossly out-of-box selected diagnostic as if it were applied.
 if ismember(pol,[28 32])&&(~all(isfinite(U))||min(inputMargin06(U,p))<-1e-8),guard29('box',U,E.x);row{9}='OUT_OF_INPUT_BOX';d.u=U;row{32}=1000*toc(tt);return;end
 % Online final gate: actual output, same generated evaluator and fine grid.
 if flex37,E.nextT37=thrust37(z,U);d.nextT37=E.nextT37;if nc38>0,E.nextNormals38=decodeNormals38(N038,V38,z(6:end));d.nextNormals38=E.nextNormals38;end;end
 if pol==32&&isfield(E,'K41')&&isPre30(E.C)&&E.C.SD29.phase30<=E.C.SD29.P30.N
  [go,ho,~,early,sch]=gatePrefix41(E,U,true);d.earlyExit41=early;
  if early,E.earlyExit41=true;d.nextSchedules39=sch;E.nextSchedules39=sch;
  else,if isfield(E,'nextT37'),E=rmfield(E,'nextT37');d=rmfield(d,'nextT37');end;end
 elseif isGenerated39(E.C)&&flex37&&isPre30(E.C),[go,ho,~,d.nextSchedules39]=CBF_REV039_TERMINAL_EVAL('rows',E,U);E.nextSchedules39=d.nextSchedules39;
 else,[go,ho]=rows16(E,S,pol,U,nv);end
 % Secondary certificate selection at EXACTLY the already selected physical input.
 % The primary cost and four real input coordinates do not change.
 if fast44&&flex37&&isfield(d,'nextT37')&&(floor45||(isfield(d,'earlyExit41')&&d.earlyExit41))
  Et49=E;if ~floor45,Et49.K39=E.K41;end
  [tn49,g49,h49,sch49,a49]=lowerProof49(Et49,U,d.nextT37,go,ho);d.proof49=a49;
  if tn49~=d.nextT37
   E.nextT37=tn49;d.nextT37=tn49;go=g49;ho=h49;
   if isPre30(E.C),E.nextSchedules39=sch49;d.nextSchedules39=sch49;end
   if floor45,z(5)=(tn49-groundFloor45(E,U))/E.scale(1);else,z(5)=(tn49-U(1))/E.scale(1);end
   d.z=z; % same primary coordinates; only auxiliary coordinate changed
  end
 end
 d.onlineGateMin=min(go);d.onlineGatePhysicalMin=mn10(ho);gateOK=all(go>=-1e-8)&&all(ho>=-1e-9)&&min(inputMargin06(U,p))>=-1e-8;row{32}=1000*toc(tt);
 % Test-only plant propagation/diagnostics and independent coarse/fine check.
 toff=tic;d.inverseAudit44_ms=0;if mode==4,ti44=tic;
  [rv,j,v,vs]=residual06(E.x,U,p,E.C.H,E.rr,E.C.gain{:}); %#ok<ASGLU>
  try,[uu,vss]=fromJet06(E.x,E.rr,p,[j.',0],E.C.gain{2},E.C.gain{3},v(2:4)-vs);src=norm(uu-U,inf);[ru,ju,~,vsu]=residual06(E.x,uu,p,E.C.H,E.rr,E.C.gain{:});jeterr=norm(ju-j,inf);vserr=max(norm(vss-vs,inf),norm(vsu-vs,inf));reserr=norm((ru-rv)./E.rs,inf);catch ME,d.verifyError=['D1 real output; virtual inverse unavailable: ',ME.message];end

 d.inverseAudit44_ms=1000*toc(ti44);end;Ea=E;Ea.C=rmfield(E.C,'G16');if ismember(pol,[21 22 23 24 25 26 27 32]),V=flow09(Ea,S,pol,mode,U,[],nv);W=flow09(Ea,S,pol,mode,U,[],2*nv);elseif pol==28,V=flow09(Ea,S,pol,mode,U,[],4);W=flow09(Ea,S,pol,mode,U,[],8);elseif pol==2&&all(I>=6),V=flow09(Ea,S,pol,mode,U,[],8);W=flow09(Ea,S,pol,mode,U,[],16);else,V=flow09(Ea,S,pol,mode,U,[],nv/2);W=flow09(Ea,S,pol,mode,U,[],nv);end;d.V=V;d.W=W;d.refineDiff=norm(W.g-V.g,inf);d.offlineAudit_ms=1000*toc(toff);
 d.output=W;d.u=U;d.srcError=src;d.targetError=terr;
 good=gateOK&&all(V.g>=-1e-8)&&all(W.g>=-1e-8)&&all(W.hm>=-1e-9)&&W.inputMin>=-1e-8;if pol>=12,inK=inK&&W.inK&&W.recoveryOK0;row{13}=inK;good=good&&V.recoveryOKend&&W.recoveryOKend;end
 if ~ismember(mode,[1 4]),good=good&&isfinite(src)&&src<1e-7*(1+norm(U,inf));end;if mode==6,good=good&&terr<2e-8&&reserr<2e-8;end;if ismember(mode,[3 5]),good=good&&terr<2e-8;end
 if pol==32,good=good&&inK&&V.endK&&W.endK;end
 if outRate,st='BOUNDARY_OUTWARD_RATE_IMPOSSIBLE';elseif outAcc,st='BOUNDARY_ACCEL_IMPOSSIBLE';elseif good&&inK&&W.endK,st='SAMPLED_IN_K_WITNESS';elseif good&&W.endK,st='SAMPLED_RECOVERY';elseif good,st='SAMPLED_OUTSIDE_K';else,st='NO_SAMPLED_WITNESS';end
 row{9}=st;row(16:30)={W.inputMin,mn10(W.hm),mn10(W.hend),mn10(W.psiEnd),mn10(W.fm),mn10(W.endcap),min(W.g),W.other,W.body,W.tension,U(1),U(2),U(3),U(4),bc};row(35:44)={src,jeterr,reserr,vserr,terr,d.refineDiff,bad,nomerr,maxF,W.endK};
 for jj=1:numel(I),margin(end+1,:)={E.Param,E.Case,E.tag,S.name,S.geo,pol,mode,solver,W.names{jj},W.h0(jj),W.hd0(jj),W.hm(jj),W.hend(jj),W.psiEnd(jj),W.fm(jj),W.endcap(jj),W.scale(jj)};end
catch ME,d.verifyError=getReport(ME,'extended','hyperlinks','off');row{9}='OUTPUT_OR_VERIFY_UNRESOLVED';if contains(lower(ME.message),'singular'),row{9}='OUTPUT_CHART_SINGULAR';end;end
if ~isfinite(row{32}),row{32}=1000*toc(tt);end
 function batchDescent50(Z)
  if isempty(Z),return;end
  tb50=tic;opt50(3)=opt50(3)+1;
  valid=all(isfinite(Z),1)&all(Z>=lo,1)&all(Z<=hi,1);Z=Z(:,valid);
  if isempty(Z),opt50(6)=opt50(6)+1000*toc(tb50);return;end
  % Exact same cost, vectorized polynomial evaluation. Remove candidates
  % which cannot improve the accepted cost before any safety computation.
  UP=E.center+E.scale.*Z(1:4,:);
  if mode==4,RR=[(evalD25(E,UP)-E.rt)./E.rs;1e-3*(Z(1:4,:)-zref(1:4))];else,RR=Z(1:4,:)-zref(1:4);end
  cc=sum(RR.^2,1);valid=isfinite(cc)&cc<bc;
  if flex37,TT=thrust37(Z,UP);valid=valid&isfinite(TT)&TT>0&TT>=p.Tmin&TT<=p.Tmax;end
  Z=Z(:,valid);UP=UP(:,valid);cc=cc(valid);
  if isempty(Z),opt50(6)=opt50(6)+1000*toc(tb50);return;end
  opt50(4)=opt50(4)+size(Z,2);evals=evals+size(Z,2);
  try
   [gg,hh]=rowsTrial37(Z,UP,nv);
   good=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1);
   [~,ord]=sort(cc,'ascend');oldBest=best;
   for ii50=ord
    if ~good(ii50),continue;end
    % Scalar recheck uses the incumbent candidate-selection and final
    % gate path. No relaxation, no candidate is applied by this helper.
    [v50,ok50]=evaluate09(Z(:,ii50),false);
    if ok50&&all(v50.g>=0)&&all(v50.hm>=0)
     evaluate09(Z(:,ii50),true);
     if ~isequal(best,oldBest),opt50(5)=opt50(5)+1;break;end
    end
   end
  catch ME50,bad=bad+1;badReason=['REV050 batch descent: ',ME50.message];end
  opt50(6)=opt50(6)+1000*toc(tb50);
 end
 function r=costres(z)
  if mode==4,u=E.center+E.scale.*z(1:4);rv=evalD25(E,u);r=[(rv-E.rt)./E.rs;1e-3*(z(1:4)-zref(1:4))];elseif mode==6,r=E.trueCostWeight31.*(z-zref);else,r=z(1:4)-zref(1:4);end
 end
 function f=obj(z)
  try
   if mode==6&&policyScale31(),w=E.trueCostWeight31;wz=w.*z;f=wz'*wz-2*(w.*zref)'*wz; % exact cost minus constant, avoids cancellation
   else,r=costres(z);f=r'*r;end
   if ~isfinite(f),f=1e30;end
  catch,f=1e30;end
 end
 function yes=policyScale31(),yes=pol==32||(pol==28&&isPre30(E.C));end
 function rc=recoveryDeficit(V)
  rc=0;if recover,rc=max(0,-(V.g(end)+target18(E.B12,E.C,pol)/.1));end
 end
 function yes=betterCandidate(vv,rc,cc)
  yes=vv<bv-1e-10||(abs(vv-bv)<=1e-10&&(rc<br-1e-10||(abs(rc-br)<=1e-10&&cc<bc)));
 end
 function tn=thrust37(z,u)
  if floor45,tn=groundFloor45(E,u)+E.scale(1)*z(5,:);else,tn=u(1,:)+E.scale(1)*z(5,:);end
 end
 function [gg,hh]=rowsTrial37(z,u,n)
  Ec=E;if flex37,Ec.nextT37=thrust37(z,u);if nc38>0,Ec.nextNormals38=decodeNormals38(N038,V38,z(6:end));end;end
  [gg,hh]=rows16(Ec,S,pol,u,n);
 end
 function [V,ok]=evaluate09(z,track)
  if flex37&&numel(z)==4
   if floor45,u4=E.center+E.scale.*z;z5=max(0,(oldT37-groundFloor45(E,u4))/E.scale(1));else,z5=(oldT37-E.center(1)-E.scale(1)*z(1))/E.scale(1);end
   z=[z;z5;zeros(2*nc38,1)];
  end
  idx44=[];if fast44&&~isempty(memoZ44),idx44=find(all(memoZ44==z,1),1);end
  if ~isempty(idx44),V=memoV44{idx44};ok=V.ok;memoHits44=memoHits44+1;
  elseif ~isempty(cache)&&isequal(z,cache),V=cached;ok=V.ok;memoHits44=memoHits44+1;else
   evals=evals+1;try
    if isempty(I)
     uu=commandTrial15(z);m=inputMargin06(uu,p);V=struct('g',m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax],'hm',zeros(0,1),'inputMin',min(m),'u0',uu);
    else,uu=commandTrial15(z);[gg,hm]=rowsTrial37(z,uu,ns);V=struct('g',gg,'hm',hm,'inputMin',min(inputMargin06(uu,p)),'u0',uu);end;ok=true;catch ME,V=struct('g',-1e3*ones(ng,1),'ok',false);ok=false;bad=bad+1;badReason=getReport(ME,'extended','hyperlinks','off');end;V.ok=ok;cache=z;cached=V;
   if fast44&&ok&&size(memoZ44,2)<64,memoZ44(:,end+1)=z;memoV44{end+1}=V;end
  end
  if track&&ok&&all(z>=lo-1e-10)&&all(z<=hi+1e-10)
   if flex37,tc=thrust37(z,V.u0);if ~isfinite(tc)||tc<p.Tmin||tc>p.Tmax||tc<=0,return;end;end
   vv=max(0,-min(V.g));if ismember(pol,[21 22 23 24 25 26 27 28 32])&&~isempty(I),vv=max(vv,max(0,-min(V.hm)/.1));end;cc=obj(z);rc=recoveryDeficit(V);
   % Screen promising candidates on the same fine grid as final verification
   % while still inside the single optimization, not after selecting a winner.
   % Deep interior raw candidates avoid unnecessary fine evaluation.
   if ~isempty(I)&&ns~=nv&&vv<=max(bv,1e-6)+1e-5 && (vv>0||min(V.g)<1e-3)
    try,evals=evals+1;[zg,zh]=rowsTrial37(z,V.u0,nv);vv=max([vv,0,-min(zg),-min(zh)]);catch,vv=Inf;end
   end
   if betterCandidate(vv,rc,cc)
    if ismember(mode,[2 6])&&vv<=1e-7
     % The actual HLC inverse must exist for this candidate, not only after optimization.
     try
      if mode==2
       [~,ww,YY]=Bmap14(E,z);uu=source03(E.x,YY(3,3:6)',ww,p,zeros(4,7));
      else
       if pol==32,[~,JJ]=evalD25(E,V.u0);assert(rcond(diag(1./E.rs)*JJ)>1e-12,'D3 candidate outside regular chart');end
       [rv,j,v,vs]=residual06(E.x,V.u0,p,E.C.H,E.rr,E.C.gain{:}); %#ok<ASGLU>
       uu=fromJet06(E.x,E.rr,p,[j.',0],E.C.gain{2},E.C.gain{3},v(2:4)-vs);
      end
      assert(norm(uu-V.u0,inf)<=1e-7*(1+norm(V.u0,inf)),'D output round trip');
     catch ME,bad=bad+1;badReason=['Output inverse: ',ME.message];vv=max(vv,1);end
    end
    if betterCandidate(vv,rc,cc),best=z;bestU=V.u0;bv=vv;br=rc;bc=cc;end
   end
  end
 end
 function u=commandTrial15(z)
  if mode==2
   T=E.center(1)+E.scale(1)*z(1);
   if ~isequal(cachedFirst,T),[cachedY,cachedPsi,cachedBase]=Bbase14(E,T);cachedBeta=flatTorqueMatrix24(E.x,T,p);cachedFirst=T;end
   u=[T;cachedBeta\(E.Banchor+E.Bscale.*z(2:4)-cachedBase([1 2 4]))];assert(all(isfinite(u)),'B analytic inverse nonfinite');return;
  elseif mode==3
   T=E.center(1)+E.scale(1)*z(1);
   if ~isequal(cachedFirst,T),[cachedBase,AA]=Caff15(E,T);cachedBeta=diag(1./E.Cscale)*AA*diag(p.tauMax);assert(rcond(cachedBeta)>1e-12,'C virtual inverse singular');cachedFirst=T;end
   u=[T;p.tauMax.*(cachedBeta\((E.Canchor+E.Cscale.*z(2:4)-cachedBase)./E.Cscale))];assert(all(isfinite(u)),'C nonfinite cached inverse');return;
  elseif mode~=5,[u,~,~]=command09(E,mode,z(1:4));return;end
  % At fixed first-layer correction the generated inverse is affine in
  % remaining 3 virtual corrections. Cache only within this trial.
  target=E.es+E.ers.*z;
  if ~isequal(cachedFirst,target(1))
   F=E.C.gain{1};e=E.rr(3,1:2)'-E.x([15 18]);j=nativeJet05(F*e+target(1),e,F);
   [ub,~,BB]=D2base24(E,j);
   cachedFirst=target(1);cachedBase=ub;cachedBeta=BB;
  end
  u=cachedBase+[0;cachedBeta\target(2:4)];assert(all(isfinite(u)),'Nonfinite cached D2 inverse');
 end
 function [c,ceq]=nl(z),[V,~]=evaluate09(z,true);c=-V.g;ceq=[];end
end

function [r,d]=branch09(E,S,pol,D)
% Offline resultant + bounded local roots; verifies discovered branches.
% Does not claim complete enumeration or alter the applied candidate.
t=tic;target=E.ts+E.rs.*D.z;fun=@(u)residual06(E.x,u,E.C.p,E.C.H,E.rr,E.C.gain{:});[~,info]=inverse07(E,fun,target,E.rs);safe=0;err=NaN;d=struct('target',target,'info',info,'margins',[]);
if ~isempty(info.roots)
 if isfield(D,'u'),err=min(max(abs(info.roots-D.u),[],1));end
 for j=1:size(info.roots,2)
  try,V=flow09(E,S,pol,1,info.roots(:,j),[],32);safe=safe+(all(V.g>=-1e-8)&&V.inputMin>=-1e-8);d.margins(end+1)=min(V.g);catch,d.margins(end+1)=NaN;end
 end
end
r={E.Param,E.Case,S.name,pol,info.status,size(info.roots,2),safe,err,info.bestResidual,info.poly,info.yaw,1000*toc(t)};
end

function row=linearAngle09(E,S)
% Analytic box feasibility of the continuous HOCBF row, then minimum real
% correction QP at t=0. No endpoint or intersample conditions in this QP.
% The true ZOH trajectory is separately checked with policy 3.
i=S.idx;p=E.C.p;a=angle08(E.x,E.C,E.up);exists=a.maxF(i)>=-1e-10;row={E.Param,E.Case,E.tag,S.name,'NOT_RUN',a.h(i),a.psi(i),a.maxF(i),NaN,NaN,NaN,NaN,NaN,NaN,NaN,exists,false};
if ~E.rawOK,row{5}='RAW_HLC_UNAVAILABLE';return;end
if ~exists,row{5}='NO_INSTANTANEOUS_BOX_HOCBF_INPUT';return;end
zraw=(E.raw-E.center)./E.scale;g=a.G(i,:).*E.scale';c=a.d(i)+a.base(i)+a.G(i,:)*E.center;op=optimoptions('quadprog','Display','off','Algorithm','active-set');t=tic;
[z,~,ef]=quadprog(2*eye(4),-2*zraw,-g,c,[],[],-ones(4,1),ones(4,1),min(1,max(-1,zraw)),op);row{15}=1000*toc(t);
if isempty(z)||ef<=0,row{5}='LINEAR_QP_UNRESOLVED';return;end
u=E.center+E.scale.*z;V=flow09(E,S,3,1,u,[],32);F=angle08(E.x,E.C,u);row(9:14)={F.F(i),min(V.hm),min(V.psiEnd),min(V.fm),min(V.endcap),V.inputMin};row{17}=V.endK;
if all(V.g>=-1e-8),row{5}='LINEAR_ROW_AND_ZOH_SAMPLED_PASS';else,row{5}='LINEAR_ROW_ONLY_ZOH_CONDITIONS_NOT_MET';end
end

function T=tab07(c,n)
if isempty(c),c=cell(0,numel(n));end;assert(size(c,2)==numel(n));assert(numel(unique(n))==numel(n)&&~any(ismember(n,{'Row','Variables'})),'Reserved or duplicate table variable name');T=cell2table(c,'VariableNames',n);
end
function [x,up,rr,obs,tag]=case07(C,ic,fullWorld)
if nargin<3,fullWorld=false;end
p=C.p;az=0;rel=0;cb=0;bb=0;cv=0;bv=0;v=zeros(3,1);height=2.5;obs=[];spec=[];delta=[0;0;0];azRate=0;
switch ic
 case 1,tag='HOVER';
 case 2,tag='BODY_NEAR_OUT';bb=p.bodyDeg-1;bv=deg2rad(35);
 case 3,tag='BODY_BOUNDARY_OUT';bb=p.bodyDeg;bv=deg2rad(35);
 case 4,tag='CABLE_NEAR_OUT';cb=p.cableDeg-2;cv=deg2rad(45);bb=15;
 case 5,tag='CABLE_BOUNDARY_OUT';cb=p.cableDeg;cv=deg2rad(30);bb=15;
 case 6,tag='GROUND_DESCEND';height=p.rL+.025;v(3)=-.8;
 case 7,tag='GROUND_ASCEND';height=p.rL+.01;v(3)=.3;
 case 8,tag='LOAD_X_APPROACH';v(1)=.7;spec=[3 1 0 0 .10];delta=[.08;0;0];
 case 9,tag='BODY_Z_APPROACH';v(3)=.6;spec=[1 0 0 1 .07];delta=[0;0;.05];
 case 10,tag='CABLE_OBLIQUE';cb=20;bb=12;cv=.3;v=[.4;.2;0];spec=[2 1 1 0 .12];delta=[.05;.02;0];az=.7;
 case 11,tag='MULTI_GROUND_ANGLES';cb=p.cableDeg-5;bb=p.bodyDeg-4;cv=.35;bv=.25;height=p.rL+.09;v=[.4;0;-.35];spec=[3 1 0 0 .12;1 0 -1 1 .13];delta=[.04;0;-.02];
 case 12,tag='AWAY_OBSTACLE';v(1)=-.4;spec=[3 1 0 0 .10];delta=[-.05;0;0];
 case 13,tag='BODY_INSIDE_B';bb=p.bodyDeg-5;bv=deg2rad(12);
 case 14,tag='CABLE_INSIDE_B';cb=p.cableDeg-5;bb=15;cv=deg2rad(12);
 case 15,tag='GROUND_INSIDE_B';height=p.rL+.07;v(3)=-.15;
 case 16,tag='BOTH_ANGLE_BOUNDARY_IN';bb=p.bodyDeg;cb=p.cableDeg;bv=-deg2rad(15);cv=-deg2rad(15);
 case 17,tag='HLC_NEAR_CHART_BOUNDARY';bb=p.bodyDeg;cb=min(p.cableDeg,max(0,89.9-bb));rel=pi;
 case 18,tag='HLC_CHART_BOUNDARY';bb=p.bodyDeg;cb=min(p.cableDeg,max(0,90-bb));rel=pi;
 case 19,tag='CABLE_TANGENT_BOUNDARY_FAST';cb=p.cableDeg;bb=p.bodyDeg;azRate=3;
 case 20,tag='CABLE_TANGENT_BOUNDARY_SLOW';cb=p.cableDeg;bb=p.bodyDeg;azRate=.6;
 case 21,tag='CABLE_TANGENT_NEAR';cb=p.cableDeg-2;bb=p.bodyDeg-1;azRate=2.5;
 case 22,tag='BODY_TANGENT_BOUNDARY';bb=p.bodyDeg;bv=0;
 case 23,tag='JOINT_INSIDE_MOVING';bb=p.bodyDeg-4;cb=p.cableDeg-5;bv=.12;cv=.12;height=p.rL+.08;v=[.12;0;-.12];spec=[3 1 0 0 .10;1 0 0 1 .10];delta=[.1;0;-.05];
 case 24,tag='JOINT_TIGHT_APPROACH';bb=p.bodyDeg-2;cb=p.cableDeg-3;bv=.22;cv=.2;height=p.rL+.045;v=[.25;0;-.16];spec=[3 1 0 0 .08;1 0 0 1 .08];delta=[.1;0;-.05];
 case 25,tag='JOINT_CABLE_SIDE';bb=20;cb=25;cv=.1;bv=.1;height=p.rL+.10;v=[0;.15;-.1];spec=[2 0 1 0 .10;3 0 -1 0 .12];delta=[0;.08;-.04];
 case 26,tag='JOINT_NARROW_UP_DOWN';bb=p.bodyDeg-4;cb=p.cableDeg-5;bv=.1;cv=.1;height=p.rL+.05;v=[0;0;.12];spec=[1 0 0 1 .07;3 0 1 0 .10];delta=[0;0;.1];
 otherwise,tag='RANDOM';az=2*pi*rand;cb=.9*p.cableDeg*rand;bb=.9*p.bodyDeg*rand;cv=.8*(rand-.5);bv=.8*(rand-.5);v=.6*(2*rand(3,1)-1);height=p.rL+.2+2*rand;spec=[randi(3) randn(1,3) .1+.2*rand];delta=.04*randn(3,1);
end
q=-[sind(cb)*cos(az);sind(cb)*sin(az);cosd(cb)];b=[sind(bb)*cos(az+rel);sind(bb)*sin(az+rel);cosd(bb)];R=orient(b,.2);qdot=cv*[-cosd(cb)*cos(az);-cosd(cb)*sin(az);sind(cb)]+azRate*[-sin(az);cos(az);0];om=R'*([-sin(az);cos(az);0]*bv);if ic==22,om=R'*[0;0;3];end;wl=cross(q,qdot);pl=[.1;-.2;height];x=[pl-p.L*q;eulerR(R);v-p.L*qdot;om;pl;v;q;wl];
up=[min(p.Tmax,max(p.Tmin,(p.m+p.ml)*p.g));zeros(3,1)];rr=zeros(4,7);rr(1:3,1)=pl+delta;rr(1:3,2)=v;rr(4,1)=x(6);rr(4,2)=(sin(x(4))*om(2)+cos(x(4))*om(3))/cos(x(5));
for j=1:size(spec,1)
 g=C.parts(spec(j,1));n=spec(j,2:4)';n=n/norm(n);a=.4*j;R0=[cos(a),-sin(a),0;sin(a),cos(a),0;0,0,1];O.Q=R0*diag([.16,.21,.26].^2)*R0';O.amin=.16;Q=g.base+g.d*(q*q');O.p=pl-g.s*q+supportpoint(Q,n)+supportpoint(O.Q,n)+(p.clear+spec(j,5))*n;
 % Synthetic test construction only: slide the obstacle along its chosen
 % normal until BOTH geometry definitions are initially safe for all parts.
 % This does not provide obstacle information to generate or the controller.
 O.shift=0;O.targetPart=spec(j,1);
 % If the initial pose overlaps another part, move in the normal direction
 % using the support-plane bound of the union. PW scaling is accounted for.
 try,m=inf;for k=1:3,for gg=1:2,m=min(m,geom02(pl,q,C.parts(k),O,gg,C));end,end;catch,m=-Inf;end
 if m<1e-5
  shift=0;for k=1:3
   gk=C.parts(k);Qk=gk.base+gk.d*q*q';sp=support(Qk,n)+support(O.Q,n);c=pl-gk.s*q;
   need=max(sp+p.clear,sp*(1+p.clear/(gk.amin+O.amin)))+.015;
   shift=max(shift,need-n'*(O.p-c));
  end
  O.p=O.p+shift*n;O.shift=shift;
 end
 % Current observations only; use the same obstacle for all parts.
 if fullWorld||norm(O.p-x(1:3))<=p.sensor,if isempty(obs),obs=O;else,obs(end+1)=O;end,end %#ok<AGROW>
end
end
function [u,I]=inverse07(E,fun,target,sc)
% Thrust analytic, yaw affine elimination, two quadratic equations.
p=E.C.p;x=E.x;rr=E.rr;F=E.C.gain{1};q=x(19:21);b=rotation03(x(4:6))*[0;0;1];qd=cross(x(22:24),q);az=F*(rr(3,1:2)'-x([15 18]))+target(1)+rr(3,3);T=((p.m+p.ml)*(az+p.g)+p.m*p.L*q(3)*(qd'*qd))/(q(3)*(q'*b));
u=nan(4,1);I=struct('status','NOT_SOLVED','roots',zeros(4,0),'poly',NaN,'yaw',NaN,'T',T,'bestResidual',Inf);
if ~isfinite(T)||T<p.Tmin-1e-9||T>p.Tmax+1e-9,I.status='THRUST_TARGET_OUTSIDE_BOX';return;end
T=min(p.Tmax,max(p.Tmin,T));f=@(z)fun([T;p.tauMax.*z]);r0=f(zeros(3,1));a=zeros(3,1);for k=1:3,z=zeros(3,1);z(k)=1;v=f(z);a(k)=v(4)-r0(4);end
[av,k]=max(abs(a));j=setdiff(1:3,k);rhs=target(4)-r0(4);if av<1e-12,I.status='YAW_DEGENERATE';return;end
if abs(rhs)>sum(abs(a))+1e-8*max(sc(4),1),I.status='YAW_TARGET_OUTSIDE_BOX';return;end
c=rhs/a(k);l=-a(j)/a(k);map=@(y)expand07(y,j,k,c,l);h=@(y)red07(f,map,y,target,sc);S=[0 0;1 0;-1 0;0 1;0 -1;1 1];V=zeros(6,6);W=zeros(6,2);for n=1:6,V(n,:)=basis07(S(n,:)');W(n,:)=h(S(n,:)')';end;Q=V\W;
I.poly=0;I.yaw=0;for y=[.23 -.46 .67;-.31 .19 .52],z=map(y);f0=f(z);I.poly=max(I.poly,norm(h(y)-Q'*basis07(y)',inf));I.yaw=max(I.yaw,abs(f0(4)-target(4))/sc(4));end
% Algebraic resultant seeds plus deterministic bounded local searches.
% Coefficients are ascending polynomials in y1. y2 is eliminated.
A=Q(6,1);B=Q([3 5],1)';C=Q([1 2 4],1)';D=Q(6,2);E2=Q([3 5],2)';F2=Q([1 2 4],2)';
R1=A*F2-D*C;R2=A*E2-D*B;R3=conv(B,F2)-conv(E2,C);poly=conv(R1,R1)-conv(R2,R3);seeds=zeros(2,0);
if max(abs(poly))>0
 while numel(poly)>1&&abs(poly(end))<1e-12*max(abs(poly)),poly(end)=[];end
 if numel(poly)>1
  xx=roots(fliplr(poly));for t=1:numel(xx),if abs(imag(xx(t)))<1e-6&&abs(real(xx(t)))<=1.001,y1=real(xx(t));co=[A,polyval(fliplr(B),y1),polyval(fliplr(C),y1)];co2=[D,polyval(fliplr(E2),y1),polyval(fliplr(F2),y1)];if norm(co2)>norm(co),co=co2;end;while numel(co)>1&&abs(co(1))<1e-13*max(abs(co)),co(1)=[];end;if numel(co)>1,yy=roots(co);for n=1:numel(yy),if abs(imag(yy(n)))<1e-6&&abs(real(yy(n)))<=1.001,seeds(:,end+1)=[y1;real(yy(n))];end,end,end,end,end
 end
end
L=[l';-l'];bb=[1-c;1+c];opts=optimoptions('fmincon','Display','off','Algorithm','sqp','MaxIterations',25,'MaxFunctionEvaluations',120,'OptimalityTolerance',1e-12,'StepTolerance',1e-12,'ConstraintTolerance',1e-10,'SpecifyObjectiveGradient',true);
for phase=1:2
 if phase==2,if ~isempty(I.roots),break;end;seeds=[0 0;-.6 -.6;.6 .6]';end
 for n=1:size(seeds,2)
 y=seeds(:,n);z=map(y);if any(abs(z)>1+1e-9)||norm(h(y),inf)>1e-10
  try,y=fmincon(@(v)objpoly07(v,Q),min(1,max(-1,y)),L,bb,[],[],[-1;-1],[1;1],[],opts);catch,continue;end
 end
 z=map(y);cand=[T;p.tauMax.*z];re=norm((fun(cand)-target)./sc,inf);if all(abs(z)<=1+1e-8)&&re<I.bestResidual,I.bestResidual=re;u=cand;end
 if re<=1e-9&&all(abs(z)<=1+1e-8)&& (isempty(I.roots)||all(vecnorm((I.roots-cand)./E.scale)>1e-5)),I.roots(:,end+1)=cand;end
 end
end
if isempty(I.roots),I.status='NO_VERIFIED_ROOT_FOUND';else,I.status='TARGET_MATCH';if size(I.roots,2)>1,I.status='MULTIPLE_ROOT_CANDIDATES';end,end
if I.poly>1e-8||I.yaw>1e-8,I.status=['POLYNOMIAL_CHECK_WARNING_' I.status];end
end
function z=expand07(y,j,k,c,l)
z=zeros(3,1);z(j)=y;z(k)=c+l'*y;
end
function a=red07(f,map,y,target,sc)
a=f(map(y))-target;a=a(2:3)./sc(2:3);
end
function b=basis07(y)
b=[1,y(1),y(2),y(1)^2,y(1)*y(2),y(2)^2];
end
function [f,g]=objpoly07(y,Q)
r=Q'*basis07(y)';J=Q'*[0 0;1 0;0 1;2*y(1) 0;y(2) y(1);0 2*y(2)];f=r'*r;g=2*J'*r;
end
function w=commandFlat07(E,mode,z)
if mode==3,z=[0;z];end;w=E.wc+E.G*z;
end
function [h,hd,names,scale]=h07(x,C,obs,geo,selected)
if nargin<5,selected=1:(5+3*numel(obs));end
if isempty(obs)&&isfield(C,'G16'),[h,hd]=physicalRows16(x,C.G16);names={'BODY_ANGLE','CABLE_ANGLE','GROUND_1','GROUND_2','GROUND_3'};scale=.1*ones(5,1);return;end
% Geometry and state-only rate shared by all 4 input modes; no acos.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);pl=x(13:15);v=x(16:18);R=rotation03(x(4:6));b=R(:,3);bd=R*cross(x(10:12),[0;0;1]);h=[b(3)-cosd(p.bodyDeg);-q(3)-cosd(p.cableDeg)];hd=[bd(3);-qd(3)];names={'BODY_ANGLE','CABLE_ANGLE'};scale=[.1;.1];
for k=1:3,g=C.parts(k);Q=g.base+g.d*q*q';a=sqrt(Q(3,3));h(end+1,1)=pl(3)-g.s*q(3)-a;hd(end+1,1)=v(3)-g.s*qd(3)-g.d*q(3)*qd(3)/a;names{end+1}=sprintf('GROUND_%d',k);scale(end+1,1)=.1;end
for j=1:numel(obs),for k=1:3,ii=5+3*(j-1)+k;try,[a,dp,dq]=geom02(pl,q,C.parts(k),obs(j),geo,C);rate=dp*v+dq*qd;catch ME,if ismember(ii,selected),rethrow(ME);end;a=NaN;rate=NaN;end;h(end+1,1)=a;hd(end+1,1)=rate;names{end+1}=sprintf('OBSTACLE_%d_PART_%d',j,k);if geo==1,scale(end+1,1)=.1;else,scale(end+1,1)=1;end,end,end
end
function a=obsShift08(obs)
if isempty(obs),a=0;else,a=sum([obs.shift]);end
end
function k=angleGain08(p)
% Physically scaled starting coefficients, NOT a proof of a feasible set.
% The body reference scale is max angular acceleration over a tilt excursion;
% cable scale is the worst alignment at the two stated angle boundaries.
aQ=min(p.tauMax./p.J);aC=p.Tmax/(p.m*p.L)*max(sind(p.cableDeg-p.bodyDeg),0);
% Custom body>=cable loses the boundary bound: use characteristic scale only.
if aC<=0,aC=p.Tmax/(p.m*p.L);end
k=[p.angleFactorQ*sqrt(aQ/deg2rad(p.bodyDeg));p.angleFactorC*sqrt(aC/deg2rad(p.cableDeg))];
end
function A=angle08(x,C,u)
p=C.p;R=rotation03(x(4:6));b=R(:,3);w=x(10:12);q=x(19:21);qd=cross(x(22:24),q);e=[0;0;1];
w0=-cross(w,p.J.*w)./p.J;dQ=e'*R*(cross(w,cross(w,e))+cross(w0,e));aQ=zeros(1,3);
for j=1:3,v=zeros(3,1);v(j)=1/p.J(j);aQ(j)=e'*R*cross(v,e);end
% Direct derivative of qdot=omegaC cross q, including numerical manifold
% drift. On unit q and omegaC perpendicular q this reduces to qz*|qd|^2.
zc=cross(x(22:24),qd);dC=-zc(3);aC=((q'*q)*b(3)-q(3)*(q'*b))/(p.m*p.L);
A.h=[b(3)-cosd(p.bodyDeg);-q(3)-cosd(p.cableDeg)];A.hd=[e'*R*cross(w,e);-qd(3)];A.d=[dQ;dC];A.G=[0,aQ;aC,0,0,0];
A.maxdd=A.d+[abs(aQ)*p.tauMax;max(aC*p.Tmin,aC*p.Tmax)];A.k=C.kAngle;A.psi=A.hd+A.k.*A.h;A.base=2*A.k.*A.hd+A.k.^2.*A.h;A.maxF=A.maxdd+A.base;A.dd=A.d+A.G*u;A.F=A.dd+A.base;
% Normalization is only numerical; it does not change the sign.
A.fscale=max([ones(2,1),abs(A.d),abs(A.G)*[p.Tmax;p.tauMax],A.k.^2],[],2);
end
function C=prepare04(p,H)
C=struct('p',p,'H',H,'P',plantP(p),'pwTol',2e-13);
a=p.L/2+p.rC;b=sqrt(a*p.rC);C.parts=[struct('s',p.L,'base',p.rQ^2*eye(3),'d',0,'amin',p.rQ),struct('s',p.L/2,'base',b^2*eye(3),'d',a^2-b^2,'amin',b),struct('s',0,'base',p.rL^2*eye(3),'d',0,'amin',p.rL)];
end

function x=stateflow04(x,u,P,H,n)
dt=H/n;for k=1:n,a=with_load_model_euler_for_HL(x,u,P);b=with_load_model_euler_for_HL(x+dt/2*a,u,P);c=with_load_model_euler_for_HL(x+dt/2*b,u,P);d=with_load_model_euler_for_HL(x+dt*c,u,P);x=x+dt/6*(a+2*b+2*c+d);end
end

function m=physical04(x,u,p)
% Analytic expressions, nonconjugating transposes for complex-step.
q=x(19:21);q1=cross(x(22:24),q);b=rotation03(x(4:6))*[0;0;1];T=u(1);tau=u(2:4);a=p.L/2+p.rC;c2=a*p.rC;
lam=p.ml/(p.m+p.ml)*(p.m*p.L*(q1.'*q1)-T*(q.'*b));
m=[T-p.Tmin;p.Tmax-T;p.tauMax-tau;p.tauMax+tau;b(3)-cosd(p.bodyDeg);-q(3)-cosd(p.cableDeg);lam;x(15)+(-p.L*q(3))-p.rQ;x(15)-p.rL;x(15)-p.L*q(3)/2-sqrt(c2+(a*a-c2)*q(3)^2);-q.'*b];
end

function [P,Q,Rot,om,wl,V]=series05(x,u,p,H,N)
% Independent rotation/cable-coordinate Taylor recurrence in theta=t/H.
% No subtraction of endpoint positions. Nonconjugating algebra enables CS.
P=zeros(3,N+1);Q=P;om=P;wl=P;V=P;qd=P;Rot=zeros(3,3,N+1);cc=zeros(1,N+1);
P(:,1)=x(13:15);V(:,1)=x(16:18);Q(:,1)=x(19:21);wl(:,1)=x(22:24);om(:,1)=x(10:12);Rot(:,:,1)=rotation03(x(4:6));
M=p.m+p.ml;mu=p.m*p.L;
for k=0:N-1
 i=1:k+1;j=k+2-i;fac=H/(k+1);b=reshape(Rot(:,3,i),3,[]);br=b(:,end:-1:1);
 qd(:,k+1)=sum(cross(wl(:,i),Q(:,j),1),2);
 cc(k+1)=(u(1)*sum(sum(Q(:,i).*br))-mu*sum(sum(qd(:,i).*qd(:,j))))/M;
 rd=zeros(3);for l=1:k+1,rd=rd+Rot(:,:,l)*hat05(om(:,k+2-l));end
 Rot(:,:,k+2)=fac*rd;
 om(:,k+2)=fac*((k==0)*u(2:4)-sum(cross(om(:,i),p.J.*om(:,j),1),2))./p.J;
 Q(:,k+2)=fac*qd(:,k+1);wl(:,k+2)=-fac*u(1)/mu*sum(cross(Q(:,i),br,1),2);
 P(:,k+2)=fac*V(:,k+1);V(:,k+2)=fac*(sum(Q(:,j).*cc(i),2)-(k==0)*[0;0;p.g]);
end
end

function A=hat05(w)
A=[0,-w(3),w(2);w(3),0,-w(1);-w(2),w(1),0];
end

function [jet,v]=actualJet05(P,R,H)
jet=zeros(5,1);for k=2:6,jet(k-1)=P(3,k+1)*factorial(k)/H^k;end
 a=R(1,1,1);b=R(2,1,1);a1=R(1,1,2)/H;b1=R(2,1,2)/H;a2=2*R(1,1,3)/H^2;b2=2*R(2,1,3)/H^2;d=a*a+b*b;
 y2=(a*b2-b*a2)/d-(a*b1-b*a1)*2*(a*a1+b*b1)/d^2;
 v=[jet(1);720*P(1:2,7)/H^6;y2];
end

function [Y,psi]=lift03(x,z,p)
% Inverse state lift using actual x and committed z derivatives. No target
% flat x is used. This is a local coordinate map, not an observer.
e=x(4:6);q=x(19:21);om=x(10:12);wl=x(22:24);q1=cross(wl,q);R=rotation03(e);b=R(:,3);b1=R*cross(om,[0;0;1]);
assert(abs(norm(q)-1)<1e-5,'Cable manifold drift');assert(-q(3)>1e-8&&-q'*b>1e-8&&b(3)>1e-8,'Outside HLC chart');
M=p.m+p.ml;mu=p.m*p.L;c=(z(1)+p.g)/q(3);assert(c<0,'Nonpositive tension');c1=(z(2)-c*q1(3))/q(3);
T=(M*c+mu*(q1'*q1))/(q'*b);assert(T>0,'Nonpositive thrust');Q=eye(3)-q*q';q2=-T/mu*Q*b-(q1'*q1)*q;
T1=(M*c1+2*mu*q1'*q2-T*(q1'*b+q'*b1))/(q'*b);
q3=-T1/mu*Q*b-T/mu*(Q*b1-(q1*q'+q*q1')*b)-2*(q1'*q2)*q-(q1'*q1)*q1;
c2=(z(3)-2*c1*q1(3)-c*q2(3))/q(3);c3=(z(4)-3*c2*q1(3)-3*c1*q2(3)-c*q3(3))/q(3);
Y=[x(13:15),x(16:18),c*q-[0;0;p.g],c1*q+c*q1,c2*q+2*c1*q1+c*q2,c3*q+3*c2*q1+3*c1*q2+c*q3];psi=[e(3);(sin(e(1))*om(2)+cos(e(1))*om(3))/cos(e(2))];
end


function R=rotation03(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end


function [u,rc]=source03(x,z,w,p,rr)
% Actual original HLC generator calls on actual physical state.
assert(-x(19:21)'*rotation03(x(4:6))*[0;0;1]>1e-8,'Outside chart');
xh=[quatEuler(x(4:6));x(10:12);x(13:18);x(19:24)];xd=reshape(rr,1,28);vf=[z(:)'-rr(3,3:6),w(3)-rr(3,7),0];P=[p.m,p.J',p.g,p.ml,p.L,0,0];
vs=w([1 2 4])-[rr(1,7);rr(2,7);rr(4,3)];uf=Uf_SuspendedLoadxyDst([],xh,xd,vf,P);B=Beta2_SuspendedLoadxyDst([],xh,xd,vf,P);rc=rcond(B);assert(rc>1e-12,'Original HLC singular');a=V2_alpha2_SuspendedLoadxyDst([],xh,xd,vf,vs,P);u=[uf(1);B\a];assert(all(isfinite(u)),'Nonfinite inverse');
end


function [w0,G,rc]=map03(Y,psi,p)
f=flat(Y,psi,zeros(4,1),p);W=zeros(3,4);for j=1:4,v=zeros(4,1);v(j)=100;fj=flat(Y,psi,v,p);W(:,j)=(fj.u(2:4)-f.u(2:4))/100;end
B=W(:,[1 2 4]);rc=rcond(B);assert(rc>1e-12,'Flat map singular');w0=zeros(4,1);w0([1 2 4])=B\(-f.u(2:4));G=zeros(4);G(3,1)=p.vz6Max;G([1 2 4],1)=B\(-W(:,3)*p.vz6Max);G([1 2 4],2:4)=B\diag(p.tauMax);
end


function validate(p)
assert(all(isfinite([p.m;p.ml;p.L;p.J;p.g;p.Tmin;p.Tmax;p.tauMax;p.vz6Max;p.rQ;p.rL;p.rC;p.clear;p.sensor]))&&numel(p.J)==3&&numel(p.tauMax)==3&&min([p.m;p.ml;p.L;p.J;p.g;p.tauMax;p.vz6Max;p.rQ;p.rL;p.rC;p.clear;p.sensor])>0&&p.Tmin>=0&&p.Tmax>p.Tmin);
end


function R=orient(b,yaw)
h=[cos(yaw);sin(yaw);0];r=h-[0;0;1]*(h'*b/b(3));r=r/norm(r);R=[r,cross(b,r),b];
end


function e=eulerR(R)
e=[atan2(R(3,2),R(3,3));atan2(-R(3,1),hypot(R(1,1),R(2,1)));atan2(R(2,1),R(1,1))];
end


function qt=quatEuler(e)
c=cos(e/2);s=sin(e/2);qt=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];
end


function f=at(Y,psi,w,t,p)
YY=[Y,w(1:3)];Z=zeros(3,6);for j=0:5,for k=j:6,Z(:,j+1)=Z(:,j+1)+YY(:,k+1)*t^(k-j)/factorial(k-j);end,end
f=flat(Z,[psi(1)+t*psi(2)+t^2/2*w(4);psi(2)+t*w(4)],w,p);
end


function f=flat(Y,psi,w,p)
% Taylor coefficients (derivative divided by factorial), exact through needed order.
A=[Y(:,3),Y(:,4),Y(:,5)/2,Y(:,6)/6,w(1:3)/24];A(3,1)=A(3,1)+p.g;
[q,a]=unitSeries(-A); % q points from body to load
F=(p.m+p.ml)*A(:,1:3)-p.m*p.L*[2*q(:,3),6*q(:,4),12*q(:,5)];
[b,T]=unitSeries(F);assert(b(3,1)>1e-8,'Body/yaw chart singular');
c=cos(psi(1));s=sin(psi(1));yd=psi(2);ydd=w(4);
h=[c,-s*yd,(-c*yd^2-s*ydd)/2;s,c*yd,(-s*yd^2+c*ydd)/2;0,0,0];
r=h;r(3,:)=-mul(dotSeries(h,b),invSeries(b(3,:)));[r,~]=unitSeries(r);r2=crossSeries(b,r);
R=[r(:,1),r2(:,1),b(:,1)];R1=[r(:,2),r2(:,2),b(:,2)];R2=2*[r(:,3),r2(:,3),b(:,3)];
W=R'*R1;Wd=R'*R2-W*W;omega=vee(W);omegad=vee(Wd);tau=p.J.*omegad+cross(omega,p.J.*omega);
e=eulerR(R);q0=q(:,1);q1=q(:,2);wL=cross(q0,q1);pL=Y(:,1);vL=Y(:,2);
f=struct('x',[pL-p.L*q0;e;vL-p.L*q1;omega;pL;vL;q0;wL],'u',[T(1);tau],'q',q0,'A',A(:,1),'b',b(:,1),'lambda',a(1),'R',R,'T',T(1));
f.xhlc=[quatEuler(e);omega;pL;vL;q0;wL];
end


function [Q,n]=unitSeries(A)
s=dotSeries(A,A);n=zeros(size(s));n(1)=sqrt(s(1));assert(n(1)>1e-10,'Zero vector normalization');
for k=2:numel(s),n(k)=(s(k)-sum(n(2:k-1).*n(k-1:-1:2)))/(2*n(1));end
ni=invSeries(n);Q=zeros(size(A));for j=1:size(A,1),Q(j,:)=mul(A(j,:),ni);end
end


function y=invSeries(x)
y=zeros(size(x));y(1)=1/x(1);for k=2:numel(x),y(k)=-sum(x(2:k).*y(k-1:-1:1))/x(1);end
end


function y=mul(a,b)
z=conv(a,b);y=z(1:numel(a));end


function y=dotSeries(a,b)
y=zeros(1,size(a,2));for j=1:size(a,1),y=y+mul(a(j,:),b(j,:));end
end


function c=crossSeries(a,b)
c=zeros(size(a));for k=1:size(a,2),for j=1:k,c(:,k)=c(:,k)+cross(a(:,j),b(:,k+1-j));end,end
end


function v=vee(A)
v=[A(3,2)-A(2,3);A(1,3)-A(3,1);A(2,1)-A(1,2)]/2;end


function P=plantP(p)
P=zeros(1,21);P(1)=p.m;P(6:8)=p.J';P(9)=p.g;P(20)=p.ml;P(21)=p.L;
end


function [h,dp,dq]=geom02(P,q,g,O,geo,C)
% Original-centre body/load spheres and cable outer ellipsoid. H01 exterior
% support distance using original KKT; H06 original PW root and margin.
r=P-g.s*q-O.p;Q=g.base+g.d*(q*q');[hp,s,res,~]=pw(r,Q,O.Q,C);assert(res<=1e-8,'PW residual');
K=(1-s)*O.Q+s*Q;y=K\r;
if geo==1
 n=unit_or(y,[1;0;0]);
 if hp>0
  [n,d,~,~,stat]=normal_opt(r,Q,O.Q,n,C);assert(strcmp(stat,'EXTERIOR_KKT_OK'),'H01 exterior KKT unresolved');
 else
  % Intersecting sets: negative witness only; not signed-distance claim.
  d=gapfun(r,Q,O.Q,n);
 end
 h=d-C.p.clear;dp=n';dq=-g.s*n'-g.d*(n'*q)*n'/support(Q,n);
else
 h=hp-((1+C.p.clear/(g.amin+O.amin))^2-1);dp=2*s*(1-s)*y';dq=-g.s*dp-2*s^2*(1-s)*g.d*(y'*q)*y';
end
end


function clean02(out)
if exist(out,'dir'),try,rmdir(out,'s');catch ME,warning('REV002:TempCleanup','%s',ME.message);end,end
end

% Original REV112 geometry routines.



function [h,s,res,it]=pw(r,Qs,Qo,C)
if norm(r)==0, h=-1; s=.5; res=0; it=0; return; end
% whiten then diagonalize, strictly concave scalar F. Scaling r avoids
% root criterion becoming meaningless for near-concentric centers.
L=chol(Qo,'lower'); D=L\Qs/L'; D=(D+D')/2; [V,d]=eig(D,'vector'); z=V'*(L\r); zz=z.^2; sc=sum(zz); a=zz/sc;
lo=0; hi=1; s=.5;
for it=1:100
    den=1+(d-1)*s; fp=sum(a.*((1-2*s)-(d-1)*s^2)./den.^2);
    fpp=-2*sum(a.*d./den.^3);
    if fp>0, lo=s; else, hi=s; end
    if abs(fp)<=C.pwTol || hi-lo<=2e-15, break; end
    sn=s-fp/fpp; if ~isfinite(sn)||sn<=lo||sn>=hi, sn=(lo+hi)/2; end
    s=sn;
end
A=(1-s)*Qo+s*Qs; y=A\r; h=s*(1-s)*(r'*y)-1;
res=abs((1-2*s)*(r'*y)-s*(1-s)*(y'*(Qs-Qo)*y))/max(sc,realmin);
end




function [n,d,res,it,status]=normal_opt(r,Qs,Qo,seed,C)
% For exterior, solve KKT: r-supportpoints=d*n, ||n||=1. Positive d
% plus support witness gives global distance (primal and dual coincide).
% For interior, use multi-start ascent on sphere, explicitly approximate.
n=seed; d=gapfun(r,Qs,Qo,n); it=0;
if d>0
    for it=1:40
        [f,J]=normal_res(r,Qs,Qo,n,d); res=norm(f);
        if res<2e-12*(1+norm(r)), break; end
        step=-J\f; a=1; accepted=false;
        for ls=1:25
            nn=n+a*step(1:3); dd=d+a*step(4);
            if norm(nn)>1e-9 && dd>0
                fn=normal_res(r,Qs,Qo,nn,dd);
                if norm(fn)<res, n=nn; d=dd; accepted=true; break; end
            end
            a=a/2;
        end
        if ~accepted, break; end
    end
    n=n/norm(n); d=gapfun(r,Qs,Qo,n); e=r-supportpoint(Qs,n)-supportpoint(Qo,n); res=norm(e-d*n);
    if d>0 && res<=1e-9*(1+norm(r)), status='EXTERIOR_KKT_OK'; else, status='EXTERIOR_KKT_UNRESOLVED'; end
else
    % No global interior signed distance certificate from local search.
    seeds=[seed, -seed, eye(3),-eye(3),unit_or(r,seed)]; best=-inf;
    for j=1:size(seeds,2)
        nn=seeds(:,j); val=gapfun(r,Qs,Qo,nn);
        for k=1:100
            grad=r-supportpoint(Qs,nn)-supportpoint(Qo,nn); grad=grad-nn*(nn'*grad);
            if norm(grad)<1e-10, break; end
            a=1/max(1,norm(r)+sqrt(norm(Qs))+sqrt(norm(Qo))); accepted=false;
            for ls=1:20
                nt=unit_or(nn+a*grad,nn); vt=gapfun(r,Qs,Qo,nt);
                if vt>val+1e-4*a*(grad'*grad), nn=nt; val=vt; accepted=true; break; end
                a=a/2;
            end
            if ~accepted, break; end
        end
        it=it+k;
        if val>best, best=val; n=nn; end
    end
    d=best; res=norm(r-supportpoint(Qs,n)-supportpoint(Qo,n)-d*n); status='INTERIOR_OR_CONTACT_MULTISTART_NOT_GLOBAL';
end
end




function [f,J]=normal_res(r,Qs,Qo,n,d)
a=support(Qs,n); b=support(Qo,n); ys=Qs*n/a; yo=Qo*n/b;
f=[r-ys-yo-d*n; n'*n-1];
if nargout>1, J=[-Qs/a+ys*ys'/a-Qo/b+yo*yo'/b-d*eye(3),-n;2*n',0]; end
end




function v=support(Q,n), v=sqrt(max(0,n'*Q*n)); end




function p=supportpoint(Q,n), p=Q*n/support(Q,n); end




function d=gapfun(r,Qs,Qo,n), d=n'*r-support(Qs,n)-support(Qo,n); end




function q=unit_or(x,f), if norm(x)>0, q=x/norm(x); else, q=f/norm(f); end, end


% Original HLC generated functions and plant RHS (embedded).



function xh=hlcx06(x)
xh=[quatEuler(x(4:6));x(10:12);x(13:18);x(19:24)];
end

function [u,vs,B,a0]=fromJet06(x,rr,p,vf,F2,F4,ds)
xh=hlcx06(x);xd=reshape(rr,1,28);P=[p.m,p.J',p.g,p.ml,p.L,0,0];vs=Vs_SuspendedLoadxyDst([],xh,xd,vf,P,F2,F2,F4);vs=vs(:);B=Beta2_SuspendedLoadxyDst([],xh,xd,vf,P);assert(rcond(B)>1e-12,'D chart singular');uf=Uf_SuspendedLoadxyDst([],xh,xd,vf,P);a=V2_alpha2_SuspendedLoadxyDst([],xh,xd,vf,vs+ds,P);a0=a-vs-ds;u=[uf(1);B\a];assert(all(isfinite(u)),'Nonfinite D input');
end

function jet=nativeJet05(v1,e,F)
% Local smooth extension: v1(t)=F*e(t)+delta; delta constant ONLY for
% this local derivative definition. It is NOT the real-ZOH trajectory.
Ac=[0 1;0 0]-[0;1]*F;de=[e(2);-v1];jet=zeros(5,1);jet(1)=v1;
for k=2:5,jet(k)=F*de;de=Ac*de;end
end

function [r,jet,v,vs]=residualReference16(x,u,p,H,rr,F,F2,F4)
% True right-hand ZOH derivatives, no artificial continuation of delta.
% Independent linear feedback on actual output derivative errors; generated
% Vs is separately crosschecked, not used to define the physical derivatives.
[P,~,R]=series05(x,u,p,H,6);[j,v]=actualJet05(P,R,H);jet=j-rr(3,3:7)';v=v-[rr(3,3);rr(1:2,7);rr(4,3)];
D=P(:,1:6).* (factorial(0:5)./H.^(0:5));a=R(1,1,1);b=R(2,1,1);yd=(a*R(2,1,2)-b*R(1,1,2))/(H*(a*a+b*b));
% Use NONCONJUGATE transpose: D contains imaginary perturbations in the
% reference Jacobian audit. Conjugation reverses the feedback derivative.
vs=[F2*(rr(1,1:6)-D(1,:)).';F2*(rr(2,1:6)-D(2,:)).';F4*(rr(4,1:2)'-[x(6);yd])];e=rr(3,1:2)'-x([15 18]);r=[v(1)-F*e;v(2:4)-vs];
end

function [r,jet,v,vs]=residual06(x,u,p,H,rr,F,F2,F4) %#ok<INUSD>
% Generated-style fixed derivative evaluator, one or multiple input columns.
[P,Q,y1,y2]=jet16(x,u,p); %#ok<ASGLU>
N=size(u,2);D=reshape(P,3,7,N);jet=reshape(D(3,3:7,:),5,N)-rr(3,3:7)';
v=[jet(1,:);reshape(D(1:2,7,:),2,N)-rr(1:2,7);y2-rr(4,3)];
vs=[F2*(rr(1,1:6)'-reshape(D(1,1:6,:),6,N));F2*(rr(2,1:6)'-reshape(D(2,1:6,:),6,N));F4*(rr(4,1:2)'-[repmat(x(6),1,N);y1])];
r=[v(1,:)-F*(rr(3,1:2)'-x([15 18]));v(2:4,:)-vs];
end
function J=jacResidual06(x,u,D,p,H,rr,F,F2,F4)
% Simultaneous complex-step on emitted polynomial kernel (not symbolic Jacobian).
J=imag(residual06(x,u+1i*1e-24*D,p,H,rr,F,F2,F4))/1e-24;
end

function m=inputMargin06(u,p)
m=[u(1)-p.Tmin;p.Tmax-u(1);p.tauMax-u(2:4);p.tauMax+u(2:4)];
end

function E=setupB14(E)
% B mixed flat chart: z1 is normalized vertical acceleration (affine T).
% For each candidate T, reconstruct compatible lower z jet using u=[T;0].
% Remaining controls are physical-unit virtual xy6/yaw2, not real torques.
assert(E.rawOK,'Raw HLC unavailable');p=E.C.p;
T=min(p.Tmax,max(p.Tmin,E.raw(1)));if T<=0,T=min(p.Tmax,max(p.Tmin,E.up(1)));end;if T<=0,T=E.center(1);end
[~,~,w0]=Bbase14(E,T);K=flatTorqueMatrix24(E.x,T,p)*diag(p.tauMax);assert(rcond(K)>1e-12,'B inverse singular');
E.Banchor=w0([1 2 4]);E.Bscale=max(sqrt(sum(K.^2,2)),1e-8);E.Bseed=[(T-E.center(1))/E.scale(1);(K*(min(p.tauMax,max(-p.tauMax,E.raw(2:4)))./p.tauMax))./E.Bscale];
E.Bref=[(E.raw(1)-E.center(1))/E.scale(1);(K*(E.raw(2:4)./p.tauMax))./E.Bscale];
try,E.Bref=Bcoord14(E,E.raw);uu=Bmap14(E,E.Bref);E.BnomExact=norm(uu-E.raw,inf)<1e-6*(1+norm(E.raw,inf));catch,E.BnomExact=false;end
u=Bmap14(E,E.Bseed);us=[T;min(p.tauMax,max(-p.tauMax,E.raw(2:4)))];assert(all(isfinite(u))&&norm(u-us,inf)<1e-6*(1+norm(us,inf)),'B seed round trip failed');E.BOK=true;
end
function [Y,psi,w0]=Bbase14(E,T)
p=E.C.p;assert(T>0,'B chart: nonpositive thrust');
[P,~,~,y2]=jet16(E.x,[T;zeros(3,1)],p);j=P(3,3:7)';v=[j(1);P(1:2,7);y2];[Y,psi]=lift03(E.x,j(1:4),p);w0=[v(2:3);j(5);v(4)];
end
function [u,w,Y]=Bmap14(E,z)
T=E.center(1)+E.scale(1)*z(1);[Y,~,w]=Bbase14(E,T);K=flatTorqueMatrix24(E.x,T,E.C.p);base=w([1 2 4]);w([1 2 4])=E.Banchor+E.Bscale.*z(2:4);u=[T;K\(w([1 2 4])-base)];assert(all(isfinite(u)),'B analytic inverse nonfinite');
end
function z=Bcoord14(E,u)
[~,~,w]=Bbase14(E,u(1));K=flatTorqueMatrix24(E.x,u(1),E.C.p);w([1 2 4])=w([1 2 4])+K*u(2:4);z=[(u(1)-E.center(1))/E.scale(1);(w([1 2 4])-E.Banchor)./E.Bscale];
end
function [z,ok]=midSeed14(E,mode,lo,hi)
z=[];ok=false;u=E.center;try
 switch mode
 case 1,z=zeros(4,1);
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 4,z=zeros(4,1);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(E.x,u,E.C.p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
 end
 ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);
catch,ok=false;end
end
function d=compact14(E,d,r,tick)
% Keep only fields needed by inputAudit and reconstruction of a rejected tick.
keep={'setupError','trueSigma','trueCond','expSigma','expCond','case','param','mode','policy','inK','rawInput','previousInput','fixedInitialThrust','output','u','srcError','targetError','z','lastEvaluationError','verifyError','solverError','preInverseInput','preInverseMargin','preInverseMinG','trueChartSeed','offlineAudit_ms','onlineGateMin','onlineGatePhysicalMin','onlineTotal_ms','selectedSetup_ms','earlyExit41','nextSchedules39'};
for k=fieldnames(d)',if ~ismember(k{1},keep),d=rmfield(d,k{1});end,end
d.initialX=E.x;d.reference=E.rr;d.tick=tick;d.status=r{9};d.row=r;if isfield(E,'trueCondOld31'),d.trueCondOld31=E.trueCondOld31;end
if isfield(d,'output'),V=d.output;V.inputGrid=[inputMargin06(V.inputStart,E.C.p),inputMargin06(V.inputEnd,E.C.p)];d.output=V;end
end
function T=mapSetup14(cases)
a=cell(0,12);for k=1:numel(cases),E=cases{k};a(end+1,:)={E.Param,E.Case,E.Scenario,E.BOK,E.BnomExact,E.B_ms,E.setupError,E.up(1),true,'midpoint of nonempty validated physical box; no HLC/virtual inverse assumed',E.ClegacyOK,E.ClegacyT};end
T=tab07(a,{'Param','Case','Scenario','MixedFlatOK','MixedNominalExact','MixedSetup_ms','SetupError','PreviousT','PhysicalBoxNonempty','PhysicalBoxInterpretation','LegacyFixedCOK','LegacyFixedCT'});
end



function [B,valid,info]=cableArc15(x,C)
% Sufficient continuous-time backup certificate with strict positive margin.
% B=max over current braking endpoint and 1/2 or full upright rotation.
% e=|qdot|^2/(2a)+1+bf.q; ell=bf.(q cross qdot).
% sqrt(e(t)) <= sqrt(e0)+sqrt(a/2)*integral |bf-b(t)| dt;
% |ell(t)| >= max(0,|ell0|-a*integral |bf-b(t)| dt).
% After the attitude arc, omega=0, tau=0, T=Tmax, fixed b: e and ell
% constant exactly, including actual ZOH. The moving arc itself uses
% continuous bounded torque; it is NOT a proof for sampled torque.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);a=p.Tmax/(p.m*p.L);h=-q(3)-cosd(p.cableDeg);info=nan(1,5);
[A,valid]=attitudePlan15(x,p);if ~valid||a<=0||abs(norm(q)-1)>1e-5||abs(q'*x(22:24))>1e-5,B=-max(1e-6,abs(h));valid=false;return;end
[B,info]=energyBound15(q,qd,A.Rf(:,3),A.I,a,p.cableDeg);
for f=[.5 1]
 [M,ok]=uprightArc15(A.Rf,p,f);if ~ok,continue;end
 It=A.I+A.t*norm(M.bt-A.Rf(:,3))+M.angle*M.t/2;[v,j]=energyBound15(q,qd,M.bt,It,a,p.cableDeg);if v>B,B=v;info=j;end
end
valid=isfinite(B);if ~valid,B=-1;end
end
function [A,ok]=attitudePlan15(x,p)
R=rotation03(x(4:6));w=x(10:12);s=norm(w);[~,ab,delta,ok]=bodyArc12(x,p);A=struct('R',R,'Rf',R,'n',[0;0;1],'a',0,'s',s,'t',0,'I',0,'angle',0);if ~ok,return;end
if s>=1e-10,A.n=w/s;A.a=ab;A.t=s/ab;A.angle=delta;A.Rf=R*rotArc15(A.n,delta);A.I=norm(cross(A.n,[0;0;1]))*delta*A.t/3;end
end
function [M,ok]=uprightArc15(R,p,f)
b=R(:,3);theta=atan2(norm(b(1:2)),b(3));M=struct('R',R,'n',[0;0;1],'a',0,'angle',0,'t',0,'bt',b);ok=true;if theta<1e-10,return;end
n=R'*cross(b,[0;0;1]);if norm(n)<1e-10,ok=false;return;end;n=n/norm(n);angle=f*theta;j=p.J.*n;g=cross(n,j);den=abs(j)+angle*abs(g);ix=den>1e-14;ab=min(p.tauMax(ix)./den(ix));if ~isfinite(ab)||ab<=0,ok=false;return;end
% rest-to-rest symmetric bang-bang angular acceleration; torque box via
% |tau_i|<=a*(|Jn_i|+angle*|n cross Jn|_i).
M.n=n;M.a=ab;M.angle=angle;M.t=2*sqrt(angle/ab);D=R*rotArc15(n,angle);M.bt=D(:,3);
end
function R=rotArc15(n,t)
K=hat05(n);R=eye(3)+sin(t)*K+(1-cos(t))*(K*K);
end
function [B,info]=energyBound15(q,qd,bf,I,a,deg)
h=-q(3)-cosd(deg);e0=max(0,1+bf'*q+(qd'*qd)/(2*a));emax=(sqrt(e0)+sqrt(a/2)*I)^2;ell0=bf'*cross(q,qd);ellmin=max(0,abs(ell0)-a*I);
c=cosd(deg);sh=sind(deg)*norm(bf(1:2));lo=max(-1,-c*bf(3)-sh);hi=min(1,-c*bf(3)+sh);
if ellmin==0,V=1+lo;else
 l=max(lo,-1+1e-13);r=min(hi,1-1e-13);
 if l>r,B=-max(1e-6,abs(h));info=nan(1,5);return;end
 d=@(v)1+(ellmin^2/a)*v/(1-v*v)^2;ff=@(v)1+v+ellmin^2/(2*a*(1-v*v));
 if d(l)>=0,V=ff(l)-max(0,d(l))*(l-lo);elseif d(r)<=0,V=ff(r)-max(0,-d(r))*(hi-r);else
  for k=1:24,m=(l+r)/2;if d(m)>0,r=m;else,l=m;end,end
  m=(l+r)/2;V=ff(m)-abs(d(m))*(r-l)/2;
 end
end
B=min(h,V-emax);info=[e0,emax,ellmin,V,I];
end
function [B,maxBd,BE]=cableLocal15(x,C)
% A state-only candidate from vertical effective potential. No assumption
% that actual thrust direction is vertical or future thrust is constant.
% For vertical T=Tmax the energy and vertical angular momentum are
% invariant; in general their derivatives depend on actual current b,T.
% The real ZOH endpoint and physical h are tested, not a backup rollout.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);mu=p.m*p.L;a=p.Tmax/mu;ss=sind(p.cableDeg)^2;
h=-q(3)-cosd(p.cableDeg);hd=-qd(3);ell=q(1)*qd(2)-q(2)*qd(1);
BE=h-(qd'*qd-ell^2/ss)/(2*a);B=min(h,BE);
% Exact derivative on the unit-q tangent manifold. Drift computed from
% the same omegaC state as the generated plant, also handles small drift.
qdd0=cross(x(22:24),qd);qddT=-cross(cross(q,b),q)/mu;
ld0=cross(q,qdd0);ldT=cross(q,qddT);
d=hd-(qd'*qdd0-ell*ld0(3)/ss)/a;g=-(qd'*qddT-ell*ldT(3)/ss)/a;
maxBd=d+max(g*p.Tmin,g*p.Tmax);
if h<BE-1e-12,maxBd=hd;elseif abs(h-BE)<=1e-12,maxBd=min(hd,maxBd);end
end
function rows=cableBoundary15(C,lab)
% Construct BE=0 analytically; maximum derivative uses exact affine T row.
% Negative maxBd is a counterexample for the continuous candidate, NOT
% evidence of no physical safe trajectory under all possible controls.
p=C.p;[x0,u,~,~,~]=case07(C,1);a=p.Tmax/(p.m*p.L);rows=cell(0,12);
for th=p.cableDeg*[.3 .65 .98 1]
 h=cosd(th)-cosd(p.cableDeg);for tv=[0 .6 2]
 r2=2*a*h-tv^2*(1-sind(th)^2/sind(p.cableDeg)^2);if r2< -1e-10,continue;end
 for bc=p.bodyDeg*[0 .5 1],for sg=[-1 1]
 x=state11(x0,p,bc,th,0,0,0,sqrt(max(0,r2)),tv,sg);[B,d]=cableLocal15(x,C);A=angle08(x,C,u);[arc,v]=cableArc15(x,C);
 rows(end+1,:)={lab,th,bc,sg,sqrt(max(0,r2)),tv,h,B,d,A.maxdd(2),arc,v};
 end,end,end
end
end
function [z,ok]=arcSeed15(E,mode,lo,hi)
% Same candidate map; no physical-input override. Continuous arc first input
% is only a seed, held by the real system for H and independently evaluated.
p=E.C.p;w=E.x(10:12);[~,a,~,ok]=bodyArc12(E.x,p);z=[];if ~ok,return;end
if norm(w)<1e-10,tau=zeros(3,1);else,tau=cross(w,p.J.*w)-a*(p.J.*w)/norm(w);end
u=[p.Tmax;tau];try
 switch mode
 case {1,4},z=(u-E.center)./E.scale;
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(E.x,u,p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
 end
 ok=all(isfinite(z))&&all(z>=lo-1e-10)&&all(z<=hi+1e-10);
catch,ok=false;end
end
function E=setupC15(E)
% New C: exact virtual [zL'' ; tangent q'''' (2 components) ; yaw''].
% At fixed T the last three are affine in real torque. This is NOT the old
% fixed-extension flat chart. Normalized first coordinate is affine zL''.
assert(E.rawOK,'Raw HLC unavailable');p=E.C.p;q=E.x(19:21);q=q/norm(q);[~,k]=min(abs(q));e=zeros(3,1);e(k)=1;v=cross(q,e);v=v/norm(v);E.Cbasis=[v,cross(q,v)];
R=rotation03(E.x(4:6));assert(abs(q(3)*(q'*R(:,3)))>1e-12,'C vertical acceleration chart singular');
u=min(E.center+E.scale,max(E.center-E.scale,E.raw));if u(1)<=p.Tmin,u(1)=E.center(1);end
[d,A]=Caff15(E,u(1));assert(rcond(A*diag(p.tauMax))>1e-12,'C tangent/yaw inverse singular');E.Canchor=d;E.Cscale=max(sqrt(sum((A*diag(p.tauMax)).^2,2)),1e-8);E.Cseed=Ccoord15(E,u);
% Forward virtual map exists even at T=0; inverse loses rank there. Keep raw
% objective, use bounded regular seed, no artificial positive floor.
E.Cref=Ccoord15(E,E.raw);uu=Cmap15(E,E.Cseed);assert(norm(uu-u,inf)<1e-8*(1+norm(u,inf)),'C seed roundtrip');E.flatOK=true;
end
function [d,A]=Caff15(E,T)
p=E.C.p;x=E.x;H=E.C.H;q=x(19:21);R=rotation03(x(4:6));e=[0;0;1];a=T/(p.m*p.L);w=x(10:12);wd=-cross(w,p.J.*w)./p.J;ph=x(4);th=x(5);assert(abs(cos(th))>1e-10,'C yaw chart singular');
% q'''' from qdot=wL cross q, exact affine dependence on body tau:
% -a (|q|^2 I-qq') R (tau/J cross e3). Drift from original recurrence.
[~,Q]=jet16(x,[T;zeros(3,1)],p);q4=Q(:,5);
phd=w(1)+tan(th)*(sin(ph)*w(2)+cos(ph)*w(3));thd=cos(ph)*w(2)-sin(ph)*w(3);yd=(sin(ph)*w(2)+cos(ph)*w(3))/cos(th);
ydd=(phd*thd+sin(ph)*wd(2)+cos(ph)*wd(3))/cos(th)+yd*tan(th)*thd;
Aq=a*((q'*q)*eye(3)-q*q')*R*hat05(e)*diag(1./p.J);Ay=([0,sin(ph),cos(ph)]/cos(th))./p.J';
d=[E.Cbasis'*q4;ydd];A=[E.Cbasis'*Aq;Ay];
end
function z=Ccoord15(E,u)
[d,A]=Caff15(E,u(1));z=[(u(1)-E.center(1))/E.scale(1);(d+A*u(2:4)-E.Canchor)./E.Cscale];
end
function u=Cmap15(E,z)
T=E.center(1)+E.scale(1)*z(1);[d,A]=Caff15(E,T);M=diag(1./E.Cscale)*A*diag(E.C.p.tauMax);assert(rcond(M)>1e-12,'C virtual inverse singular');tau=E.C.p.tauMax.*(M\((E.Canchor+E.Cscale.*z(2:4)-d)./E.Cscale));u=[T;tau];assert(all(isfinite(u)),'C nonfinite inverse');
end


function G=prepare16(C)
% Generate/prepare-time constants only. No obstacle/reference/trajectory data.
p=C.p;G=struct('cosQ',cosd(p.bodyDeg),'cosC',cosd(p.cableDeg),'s',[p.L;p.L/2;0],'b2',[p.rQ^2;C.parts(2).base(3,3);p.rL^2],'d',[0;C.parts(2).d;0]);
end
function [h,hd]=physicalRows16(X,G)
% Fixed generated-style vectorized h and Lie derivative; 5 x N.
q=X(19:21,:);v=cross16(X(22:24,:),q);z=q(3,:);zd=v(3,:);ph=X(4,:);th=X(5,:);w=X(10:12,:);
bz=cos(ph).*cos(th);bzd=-sin(th).*w(2,:)-cos(th).*sin(ph).*w(1,:); % check via R third row dot (w cross e3)
% R third row [-sin(th),cos(th)*sin(ph),cos(th)*cos(ph)].
rad=sqrt(G.b2+G.d.*z.^2);
h=[bz-G.cosQ;-z-G.cosC;X(15,:)-G.s.*z-rad];
hd=[bzd;-zd;X(18,:)-G.s.*zd-G.d.*z.*zd./rad];
end
function [g,hm]=rows16(E,S,pol,U,n)
if pol==32&&isGeneral34(E.C)&&~isempty(S.idx),[g,hm]=jointGate34(E,U);return;end
% Batched fixed one-tick evaluator for production-shaped SQP rows.
% P26 physical rows: exact-state whole-hold analytic bound. Terminal RK4 numerical.
% Other policies retain the previous numerical evaluator.
I=S.idx(:);N=size(U,2);p=E.C.p;H=E.C.H;X=repmat(E.x,1,N);m=[U(1,:)-p.Tmin;p.Tmax-U(1,:);p.tauMax-U(2:4,:);p.tauMax+U(2:4,:)];m=m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];
if isempty(I),g=m;hm=zeros(0,N);return;end
if pol==2&&all(I>=6),[g,hm]=obstacleRows26(E,S,pol,U,n);return;end
if pol==32,[g,hm]=jointGate32(E,S,U,n);return;end
if pol==28,if isSD29(E.C),[g,hm]=terminalGate29(E,S,U);else,[g,hm]=obstacleRows28(E,S,U,n);end;return;end
assert(ismember(pol,[12 13 16 17 18 19 20 21 22 23 24 25 26 27]),'REV025 generated rows policy');
[h,d]=physicalRows16(X,E.C.G16);h=h(I,:);d=d(I,:);hm=h;hf=inf(size(h));
if pol==26
 [hm,hf]=groundHold24(X,U,E.C,I,h,d,H);X=stateflow04(X,U,E.C.P,H,n);
else
for j=1:n
 if ismember(pol,[20 21 22 23 24 25 26 27]),[ml,il]=groundStep17(X,U,E.C,I,h,d,H/n);hm=min(hm,ml);hf=min(hf,il);end
 X=stateflow04(X,U,E.C.P,H/n,1);[hn,dn]=physicalRows16(X,E.C.G16);hn=hn(I,:);dn=dn(I,:);hm=min(hm,hn);hf=min(hf,hn);
 if ~isequal(I,1),for k=1:N,[a,b]=hermite13(h(:,k),d(:,k),hn(:,k),dn(:,k),H/n);hm(:,k)=min(hm(:,k),a);hf(:,k)=min(hf(:,k),b);end,end
 h=hn;d=dn;
end
end
if isfield(E,'B12')&&isequal(E.B12idx,I),b0=E.B12;else,b0=candidate13(E.x,E.C,I,pol,1);end
be=zeros(numel(I),N);for k=1:N,[bb,valid]=candidate13(X(:,k),E.C,I,pol,1);be(:,k)=bb;if ~valid&&any(bb>=0),be(:,k)=min(bb,-1);end,end
g=[hf/.1;m;(be-target18(b0,E.C,pol))/.1];assert(all(isfinite(g(:))),'Nonfinite generated rows');
end
function B=cableWork16(x,C)
% Local radial-work candidate. Frozen worst radial tilt and vertical angular
% momentum surrogate: NOT exact for changing b, not a proved invariant set.
% U(theta)=-a*cos(theta-beta)+ell_z^2/(2*sin(theta)^2).
% Rectify inward radial velocity to avoid penalizing motion away from edge.
p=C.p;q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);a=p.Tmax/(p.m*p.L);th=atan2(norm(q(1:2)),-q(3));lim=deg2rad(p.cableDeg);beta=atan2(norm(b(1:2)),b(3));
sn=sin(th);sl=sin(lim);h=-q(3)-cos(lim);
if sn>1e-9,vr=qd(3)/sn;vt2=max(0,qd'*qd-vr^2);else,vr=norm(qd);vt2=0;end
ell2=sn^2*vt2;
work=cos(th-beta)-cos(lim-beta)-(max(vr,0)^2+vt2*(1-sn^2/sl^2))/(2*a);
% For zero radial speed at limit, centrifugal term must not exceed
% restoring radial acceleration in the frozen radial surrogate.
cap=(a*sin(lim-beta)*sl^3/cos(lim)-ell2)/(2*a*sl^2);
B=min([h,work,cap]);
end
function z=cross16(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end
function z=dot16(a,b)
z=sum(a.*b,1);
end
function z=rotMul16(a,b,c,v)
z=a.*v(1,:)+b.*v(2,:)+c.*v(3,:);
end
function [P,Q,y1,y2]=jet16(x,u,p)
% EMITTED finite derivative DAG: Leibniz coefficients expanded offline.
% Physical-time derivatives, no numerical differentiation in time.
% u may be 4 x N (batch input sensitivity); nonconjugate operations.
N=size(u,2);T=u(1,:);R=rotation03(x(4:6));w0=repmat(x(10:12),1,N);l0=repmat(x(22:24),1,N);q0=repmat(x(19:21),1,N);
mu=p.m*p.L;M=p.m+p.ml;
r01=repmat(R(:,1),1,N);e1=zeros(3,1);e1(1)=1;
r02=repmat(R(:,2),1,N);e2=zeros(3,1);e2(2)=1;
r03=repmat(R(:,3),1,N);e3=zeros(3,1);e3(3)=1;
w1=(u(2:4,:)-(cross16(w0,p.J.*w0)))./p.J;
w2=(-(cross16(w0,p.J.*w1)+cross16(w1,p.J.*w0)))./p.J;
w3=(-(cross16(w0,p.J.*w2)+2*cross16(w1,p.J.*w1)+cross16(w2,p.J.*w0)))./p.J;
r11=rotMul16(r01,r02,r03,cross16(w0,e1));
r12=rotMul16(r01,r02,r03,cross16(w0,e2));
r13=rotMul16(r01,r02,r03,cross16(w0,e3));
r21=rotMul16(r01,r02,r03,cross16(w1,e1))+rotMul16(r11,r12,r13,cross16(w0,e1));
r22=rotMul16(r01,r02,r03,cross16(w1,e2))+rotMul16(r11,r12,r13,cross16(w0,e2));
r23=rotMul16(r01,r02,r03,cross16(w1,e3))+rotMul16(r11,r12,r13,cross16(w0,e3));
r31=rotMul16(r01,r02,r03,cross16(w2,e1))+2*rotMul16(r11,r12,r13,cross16(w1,e1))+rotMul16(r21,r22,r23,cross16(w0,e1));
r32=rotMul16(r01,r02,r03,cross16(w2,e2))+2*rotMul16(r11,r12,r13,cross16(w1,e2))+rotMul16(r21,r22,r23,cross16(w0,e2));
r33=rotMul16(r01,r02,r03,cross16(w2,e3))+2*rotMul16(r11,r12,r13,cross16(w1,e3))+rotMul16(r21,r22,r23,cross16(w0,e3));
r41=rotMul16(r01,r02,r03,cross16(w3,e1))+3*rotMul16(r11,r12,r13,cross16(w2,e1))+3*rotMul16(r21,r22,r23,cross16(w1,e1))+rotMul16(r31,r32,r33,cross16(w0,e1));
r42=rotMul16(r01,r02,r03,cross16(w3,e2))+3*rotMul16(r11,r12,r13,cross16(w2,e2))+3*rotMul16(r21,r22,r23,cross16(w1,e2))+rotMul16(r31,r32,r33,cross16(w0,e2));
r43=rotMul16(r01,r02,r03,cross16(w3,e3))+3*rotMul16(r11,r12,r13,cross16(w2,e3))+3*rotMul16(r21,r22,r23,cross16(w1,e3))+rotMul16(r31,r32,r33,cross16(w0,e3));
q1=cross16(l0,q0);
l1=-(T/mu).*(cross16(q0,r03));
q2=cross16(l0,q1)+cross16(l1,q0);
l2=-(T/mu).*(cross16(q0,r13)+cross16(q1,r03));
q3=cross16(l0,q2)+2*cross16(l1,q1)+cross16(l2,q0);
l3=-(T/mu).*(cross16(q0,r23)+2*cross16(q1,r13)+cross16(q2,r03));
q4=cross16(l0,q3)+3*cross16(l1,q2)+3*cross16(l2,q1)+cross16(l3,q0);
l4=-(T/mu).*(cross16(q0,r33)+3*cross16(q1,r23)+3*cross16(q2,r13)+cross16(q3,r03));
q5=cross16(l0,q4)+4*cross16(l1,q3)+6*cross16(l2,q2)+4*cross16(l3,q1)+cross16(l4,q0);
c0=(T.*(dot16(q0,r03))-mu*(dot16(q1,q1)))/M;
p2=q0.*c0-[0;0;p.g];
c1=(T.*(dot16(q0,r13)+dot16(q1,r03))-mu*(dot16(q1,q2)+dot16(q2,q1)))/M;
p3=q0.*c1+q1.*c0;
c2=(T.*(dot16(q0,r23)+2*dot16(q1,r13)+dot16(q2,r03))-mu*(dot16(q1,q3)+2*dot16(q2,q2)+dot16(q3,q1)))/M;
p4=q0.*c2+2*q1.*c1+q2.*c0;
c3=(T.*(dot16(q0,r33)+3*dot16(q1,r23)+3*dot16(q2,r13)+dot16(q3,r03))-mu*(dot16(q1,q4)+3*dot16(q2,q3)+3*dot16(q3,q2)+dot16(q4,q1)))/M;
p5=q0.*c3+3*q1.*c2+3*q2.*c1+q3.*c0;
c4=(T.*(dot16(q0,r43)+4*dot16(q1,r33)+6*dot16(q2,r23)+4*dot16(q3,r13)+dot16(q4,r03))-mu*(dot16(q1,q5)+4*dot16(q2,q4)+6*dot16(q3,q3)+4*dot16(q4,q2)+dot16(q5,q1)))/M;
p6=q0.*c4+4*q1.*c3+6*q2.*c2+4*q3.*c1+q4.*c0;
a=r01(1,:);b=r01(2,:);a1=r11(1,:);b1=r11(2,:);a2=r21(1,:);b2=r21(2,:);d=a.^2+b.^2;
y1=(a.*b1-b.*a1)./d;y2=(a.*b2-b.*a2)./d-(a.*b1-b.*a1).*2.*(a.*a1+b.*b1)./d.^2;
P=cat(2,reshape(repmat(x(13:15),1,N),3,1,N),reshape(repmat(x(16:18),1,N),3,1,N),reshape(p2,3,1,N),reshape(p3,3,1,N),reshape(p4,3,1,N),reshape(p5,3,1,N),reshape(p6,3,1,N));
Q=cat(2,reshape(q0,3,1,N),reshape(q1,3,1,N),reshape(q2,3,1,N),reshape(q3,3,1,N),reshape(q4,3,1,N),reshape(q5,3,1,N));
end
function rows=kernelAudit16(C,lab)
% Offline only: compare exact emitted kernels with retained original series.
% Deterministic independent state set, no environment or trajectory in prepare.
p=C.p;rows=cell(0,13);Cr=rmfield(C,'G16');[x0,u0,rr,~,~]=case07(C,1); %#ok<ASGLU>
for k=1:12
 x=state11(x0,p,p.bodyDeg*(.1+.05*k),p.cableDeg*(.05+.06*k),.03*k,.05*k,.09*k,.07*k,.1*k,(-1)^k);u=[p.Tmin+(p.Tmax-p.Tmin)*k/13;p.tauMax.*[sin(k);cos(k);sin(2*k)]];
 [h,hd]=physicalRows16(x,C.G16);[hr,hdr]=h07(x,Cr,[],1);
 % Independent scalar ground acceleration and exact first backstep identity.
 [~,~,~,ga]=groundStep17(x,u,C,(3:5)',h(3:5),hd(3:5),C.H/8);[gd,~,gc]=groundAccel13(x,C,(3:5)');assert(norm(ga-gd-gc*u(1),inf)<1e-7*(1+norm(ga,inf)),'REV025 ground acceleration kernel mismatch');[~,~,~,ca]=groundStep17(x,u,C,2,h(2),hd(2),C.H/8);ep=1e-5;xp=stateflow04(x,u,C.P,ep,1);xm=stateflow04(x,u,C.P,-ep,1);[~,rp]=h07(xp,Cr,[],1);[~,rm]=h07(xm,Cr,[],1);assert(abs(ca-(rp(2)-rm(2))/(2*ep))<1e-6*(1+abs(ca)),'REV025 cable acceleration kernel mismatch');[~,~,~,ba]=groundStep17(x,u,C,1,h(1),hd(1),C.H/8);assert(abs(ba-(rp(1)-rm(1))/(2*ep))<1e-6*(1+abs(ba)),'REV025 body acceleration kernel mismatch');[~,~,bi,bok]=cableAffine17(x,C);assert(bok&&abs(bi(2))<1e-7,'REV025 backstep derivative identity mismatch');t=tic;[rp,jp]=residualReference16(x,u,p,C.H,rr,C.gain{:});old=1e6*toc(t);t=tic;[r,j]=residual06(x,u,p,C.H,rr,C.gain{:});new=1e6*toc(t);
 Jo=zeros(4);for ii=1:4,du=zeros(4,1);du(ii)=1i*1e-24;Jo(:,ii)=imag(residualReference16(x,u+du,p,C.H,rr,C.gain{:}))/1e-24;end;Jn=jacResidual06(x,u,eye(4),p,C.H,rr,C.gain{:});
 err=[norm(h-hr,inf),norm(hd-hdr,inf),norm((j-jp)./(1+abs(jp)),inf),norm((r-rp)./(1+abs(rp)),inf),max(max(abs(Jn-Jo)./(1+abs(Jo))))];
 if any(~isfinite(err))||max(err)>=1e-7
  error('REV025:KernelMismatch','Emitted kernel source equivalence failed: %s sample %d; H=%0.16g rate=%0.16g jet=%0.16g residual=%0.16g Jacobian=%0.16g (limit 1e-7)',lab,k,err(1),err(2),err(3),err(4),err(5));
 end
 Er=struct('x',x,'C',Cr,'obs',[],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);Eg=Er;Eg.C=C;U=[u,[u(1);-.8*u(2:4)]];e=0;oldR=0;newR=0;
 for spec=[1 12;2 25;6 26]'
  S=task10(spec(1));pol=spec(2);tt=tic;g1=flow09(Er,S,pol,1,U(:,1),[],4);g2=flow09(Er,S,pol,1,U(:,2),[],4);oldR=oldR+1e6*toc(tt);tt=tic;g=rows16(Eg,S,pol,U,4);newR=newR+1e6*toc(tt);gref=[g1.g,g2.g];e=max(e,max(max(abs(g-gref)./(1+abs(gref)))));
 end
 if ~isfinite(e)||e>=1e-7,error('REV025:RowsMismatch','Batched generated row equivalence failed: %s sample %d; relative error=%0.16g (limit 1e-7)',lab,k,e);end
 Y=[zeros(2,1),eye(2),-eye(2),[1;1],[.37;-.29]];D=[zeros(1,2);.2,0;0,.2;.1,-.1];K=residual06(x,u+D*Y,p,C.H,rr,C.gain{:});z=Y(:,7);c0=K(:,1);c1=(K(:,2:3)-K(:,4:5))/2;c2=(K(:,2:3)+K(:,4:5))/2-c0;c12=K(:,6)-K(:,2)-K(:,3)+c0;pr=c0+c1*z+c2*(z.^2)+c12*prod(z);ep=norm((pr-K(:,7))./(1+abs(K(:,7))),inf);if ~isfinite(ep)||ep>=1e-7,error('REV025:QuadraticMismatch','Quadratic source audit failed: %s sample %d; relative error=%0.16g (limit 1e-7)',lab,k,ep);end
 rows(end+1,:)=[{lab,k},num2cell(err),{old,new,e,oldR,newR,ep}];
end
end

function rows=workBoundary16(C,lab)
% Offline boundary audit of P18 (smooth theta,beta charts only). The
% active minimum's directional derivative is a minimum of affine T rows.
% Its max on the actual thrust interval is attained at endpoints or a
% pairwise intersection. No torque or future trajectory assumed.
p=C.p;[x0,~,~,~,~]=case07(C,1);a=p.Tmax/(p.m*p.L);lim=deg2rad(p.cableDeg);sl=sin(lim);rows=cell(0,13);
for th=p.cableDeg*[.3 .65 .98 1],for bc=p.bodyDeg*[.2 .5 1],for vt=[0 .6 2],for sg=[-1 1],for br=[-1 0 1]
 t=deg2rad(th);be=deg2rad(bc);sn=sin(t);r2=2*a*(cos(t-be)-cos(lim-be))-vt^2*(1-sn^2/sl^2);if r2< -1e-10,continue;end
 vr=sqrt(max(0,r2));x=state11(x0,p,bc,th,br,0,0,vr,vt,sg);q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);bd=R*cross16(x(10:12),[0;0;1]);betaDot=-bd(3)/sin(be);
 h=-q(3)-cos(lim);work=cos(t-be)-cos(lim-be)-(vr^2+vt^2*(1-sn^2/sl^2))/(2*a);cap=(a*sin(lim-be)*sl^3/cos(lim)-sn^2*vt^2)/(2*a*sl^2);vals=[h;work;cap];B=min(vals);if B< -1e-9||abs(B)>1e-7,continue;end;active=find(vals<=B+1e-8);F=zeros(3,2);
 for j=1:2
  T=p.Tmin;if j==2,T=p.Tmax;end
  qdd=cross16(x(22:24),qd)-T/(p.m*p.L)*cross16(cross16(q,b),q);vrd=qdd(3)/sn-qd(3)*cos(t)*vr/sn^2;vt2d=2*qd'*qdd-2*vr*vrd;ell2d=2*sn*cos(t)*vr*vt^2+sn^2*vt2d;
  F(:,j)=[-qd(3);-sin(t-be)*(vr-betaDot)-sin(lim-be)*betaDot-(2*vr*vrd+vt2d*(1-sn^2/sl^2)-2*vt^2*sn*cos(t)*vr/sl^2)/(2*a);(-a*cos(lim-be)*betaDot*sl^3/cos(lim)-ell2d)/(2*a*sl^2)];
 end
 A=F(active,1);D=F(active,2)-A;ts=[0 1];for j=1:numel(A),for k=j+1:numel(A),den=D(j)-D(k);if abs(den)>1e-14,z=(A(k)-A(j))/den;if z>0&&z<1,ts(end+1)=z;end,end,end,end
 maxBd=max(min(A+D*ts,[],1));rows(end+1,:)={lab,th,bc,sg,br,vr,vt,h,work,cap,B,maxBd,numel(active)};
end,end,end,end,end
end

function r=runtime16(E,S,pol,mode,tick,d,row)
off=NaN;st=NaN;total=NaN;if isfield(d,'offlineAudit_ms'),off=d.offlineAudit_ms;end;if isfield(d,'selectedSetup_ms'),st=d.selectedSetup_ms;end;if isfield(d,'onlineTotal_ms'),total=d.onlineTotal_ms;end
r={E.Param,E.Case,S.name,pol,mode,tick,row{31},row{32},off,st,total};
end


function G=prepare17(C)
% Offline constants, selected dimensionless gains; NOT certified by tuning.
p=C.p;a=p.Tmax/(p.m*p.L);G=struct('a',a,'c',cosd(p.cableDeg),'ss',sind(p.cableDeg)^2,'kap',.5/sqrt(a),'mu',3,'nu',8*min(p.tauMax./p.J),'k',.2*sqrt(a));
end
function [B,valid,b2,parts]=cableBack17(x,C)
q=x(19:21);v=cross16(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);O=R*x(10:12);
[b2,parts,valid]=backCore17(q,v,b,O,C.G17);h=-q(3)-C.G17.c;B=min(h,b2);if ~valid,B=min(h,-1);end
end
function [B,parts,valid]=backCore17(q,v,b,O,G)
% Analytic state function on S2 x TS2 x SO3. No rollout. Nonconjugate
% products intentionally retained for independent complex-step derivatives.
e=[0;0;1];ell=cross16(q,v);ell=ell(3);w=v-ell/G.ss*cross16(e,q);
r=e+G.kap*w;nr=sqrt(r.'*r);B=-1;parts=nan(15,1);valid=false;
if ~isfinite(nr)||real(nr)<=1e-8,return;end;c=r/nr;d=b.'*c;if real(1+d)<=1e-8,return;end
% Desired direction derivative along fixed reference thrust, used only
% for the STATE FUNCTION. The applied thrust is a free optimizer variable.
vd=-G.a*(b-q*(q.'*b))-(v.'*v)*q;ld=cross16(q,vd);wd=vd-ld(3)/G.ss*cross16(e,q)-ell/G.ss*cross16(e,v);
cd=G.kap*(wd-c*(c.'*wd))/nr;z=cross16(b,c);
D=cross16(c,cd)-G.mu*cross16(w,b+c)/(1+d)+G.k*z;D=D-b*(b.'*D);
err=O-b*(b.'*O)-D;
B0=-q(3)-G.c-(v.'*v-ell^2/G.ss)/(2*G.a);B1=B0-(1-d)/G.mu;B=B1-(err.'*err)/(2*G.nu);
parts=[B0;B1;err;D;w;c;w.'*(c-e)+G.k*(z.'*z)/G.mu+(err.'*z)/G.mu];valid=all(isfinite([B;parts]));
end
function [d,g,info,ok]=cableAffine17(x,C)
% Exact continuous directional derivative on the plant manifold via
% complex-step of emitted algebra (offline audit and at most one seed).
p=C.p;G=C.G17;q=x(19:21);wc=x(22:24);v=cross16(wc,q);R=rotation03(x(4:6));b=R(:,3);om=x(10:12);O=R*om;bd=cross16(O,b);vd0=cross16(wc,v);vdT=-cross16(cross16(q,b),q)/(p.m*p.L);Od0=R*(-cross16(om,p.J.*om)./p.J);OdT=R*diag(1./p.J);
[B,parts,ok]=backCore17(q,v,b,O,G);d=NaN;g=nan(4,1);info=nan(3,1);if ~ok,return;end
step=1e-24;f=@(a,vd,bb,od) imag(backCore17(q+1i*step*a,v+1i*step*vd,b+1i*step*bb,O+1i*step*od,G))/step;
d=f(v,vd0,bd,Od0);g(1)=f(zeros(3,1),vdT,zeros(3,1),zeros(3,1));
% B depends on omega only through tangential error; torque coefficient analytic.
g(2:4)=-OdT.'*parts(3:5)/G.nu;
% Verify first backstep derivative identity at T=Tmax (manifold).
[~,pt]=backCore17(q+1i*step*v,v+1i*step*(vd0+p.Tmax*vdT),b+1i*step*bd,O+1i*step*Od0,G);
info=[B;imag(pt(2))/step-parts(end);norm(g(2:4))];ok=all(isfinite([d;g;info]));
end
function rows=backBoundary17(C,lab)
% Deterministic radial-speed root sweep; only discovered B2=0 points count.
% Not a proof of full bounded-input invariance, no optimization online.
p=C.p;[x0,~,~,~,~]=case07(C,1);rows=cell(0,15);
for th=p.cableDeg*[1/6 .3 .5 .75 11/12 .98],for bc=p.bodyDeg*[0 .5 1],for vt=[0 .6 2],for br=[-1 0 1],for sg=[-1 1]
 fun=@(vr) backRoot17(x0,C,bc,th,br,vr,vt,sg);l=0;r=5;fl=fun(l);fr=fun(r);if ~(fl>0&&fr<0),rows(end+1,:)={lab,th,bc,sg,br,vt,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,false};continue;end
 for k=1:40,m=(l+r)/2;if fun(m)>0,l=m;else,r=m;end,end
 vr=(l+r)/2;x=state11(x0,p,bc,th,br,0,0,vr,vt,sg);[~,valid,B,pt]=cableBack17(x,C);[d,g,info,ok]=cableAffine17(x,C);if ~valid||~ok,continue;end
 ma=d+max(g(1)*p.Tmin,g(1)*p.Tmax)+abs(g(2:4)).'*p.tauMax;mt=d+g(1)*p.Tmax+abs(g(2:4)).'*p.tauMax;
 rows(end+1,:)={lab,th,bc,sg,br,vt,vr,pt(1),pt(2),B,ma,mt,info(3),abs(info(2)),abs(B)<1e-8};
end,end,end,end,end
end
function B=backRoot17(x0,C,bc,th,br,vr,vt,sg)
x=state11(x0,C.p,bc,th,br,0,0,vr,vt,sg);[~,~,B]=cableBack17(x,C);
end
function [m,interior,J,dd,K]=groundStep17(x,u,C,I,h,hd,dt)
% Fixed-size batched local jerk bound for cable angle and ground on unit-q/rotation manifold, real ZOH.
% h(t)>=h0+hd0*t+(.5*hdd0-J*dt/6)*t^2, 0<=t<=dt.
% RK4 nodes are NOT interval-enclosed; this is a local exact-state bound,
% not a proof for numerical propagation across substeps.
p=C.p;T=abs(u(1,:));tau=u(2:4,:);w=x(10:12,:);wc=x(22:24,:);q=x(19:21,:);ph=x(4,:);th=x(5,:);ps=x(6,:);
b=[cos(ps).*sin(th).*cos(ph)+sin(ps).*sin(ph);sin(ps).*sin(th).*cos(ph)-cos(ps).*sin(ph);cos(th).*cos(ph)];a=T/(p.m*p.L);M=p.m+p.ml;
W=(sqrt(sum(p.J.*w.^2,1))+dt*sqrt(sum(tau.^2./p.J,1)))/sqrt(min(p.J));
cg=max(abs([p.J(2)-p.J(3);p.J(3)-p.J(1)])./p.J(1:2));
Wb=min(W,(sqrt(sum(w(1:2,:).^2,1))+dt*sqrt(sum((tau(1:2,:)./p.J(1:2)).^2,1))).*exp(cg*W*dt));
s0=sqrt(sum(cross16(q,b).^2,1));Wc0=sqrt(sum(wc.^2,1));Wc=min(Wc0+a*dt,(Wc0+a*dt.*(s0+dt*Wb)).*exp(a*dt^2));
Ac=a.*min(1,s0+dt*(Wc+Wb));Q2=Ac+Wc.^2;Q3=a.*(Wc+Wb)+2*Ac.*Wc+Wc.*Q2;
P3=(T.*(Wc+Wb)+2*p.m*p.L*Wc.*Q2+(T+p.m*p.L*Wc.^2).*Wc)/M;
% Instantaneous hdd from same generated plant (including q numerical drift).
v=cross16(wc,q);qdd=cross16(wc,v)-u(1,:)/(p.m*p.L).*cross16(cross16(q,b),q);pdd=-p.g+(u(1,:).*sum(q.*b,1)-p.m*p.L*sum(v.^2,1)).*q(3,:)/M;
J=zeros(numel(I),size(x,2));dd=J;
for k=1:numel(I)
 if I(k)==1
  % b_z derivative bound under constant real torque, exact initial state.
  % ||w_dot||<=A_w, ||w_ddot||<=2*Jmax/Jmin*W*A_w.
  ratio=max(p.J)/min(p.J);Aw=sqrt(sum((tau./p.J).^2,1))+ratio*W.^2;Dw=2*ratio*W.*Aw;
  w0=(tau-cross16(w,p.J.*w))./p.J;ee=repmat([0;0;1],1,size(x,2));b3row=[-sin(th);cos(th).*sin(ph);cos(th).*cos(ph)];
  dd(k,:)=sum(b3row.*(cross16(w,cross16(w,ee))+cross16(w0,ee)),1);J(k,:)=W.^3+3*W.*Aw+Dw;
 elseif I(k)==2
  % h_C=-q_z-cos(theta_max), so |h_C'''|<=||q'''||<=Q3.
  dd(k,:)=-qdd(3,:);J(k,:)=Q3;
 else
  g=C.parts(I(k)-2);b2=g.base(3,3);D=g.d;rad=sqrt(b2+D*q(3,:).^2);dd(k,:)=pdd-(g.s+D*q(3,:)./rad).*qdd(3,:)-D*b2./rad.^3.*v(3,:).^2;
  J(k,:)=P3+(abs(g.s)+D/sqrt(b2+D))*Q3+3*D/sqrt(b2)*Wc.*Q2+3*D^2/b2^(3/2)*Wc.^3;
 end
end
A=dd-J*dt/3;interior=h+hd*dt+.5*A*dt^2;
mask=A>0;tt=zeros(size(A));tt(mask)=-hd(mask)./A(mask);mask=mask&tt>0&tt<dt;vv=h+hd.*tt+.5*A.*tt.^2;interior(mask)=min(interior(mask),vv(mask));m=min(h,interior);
if nargout>=5,K=struct('W',W,'Wb',Wb,'Wc',Wc,'Ac',Ac,'Q2',Q2,'Q3',Q3,'a',a,'b',b,'q',q,'v',v,'qdd',qdd,'w',w,'wc',wc,'T',T);end
end
function [x,up,rr,tag]=groundCase17(C,ic)
p=C.p;[x,up,rr,~,~]=case07(C,1);
switch ic
 case 131,tag='GROUND_TILTED_DESCENT';z=[15 20 .3 0 0 .6 .4 1 .12 1 -.5 -.8];
 case 132,tag='GROUND_SWING_DESCENT';z=[25 45 -.3 .4 0 -1 1 1 .16 .5 0 -1];
 case 133,tag='GROUND_NEAR_SWING_OUT';z=[30 35 .2 0 0 .8 .5 1 .08 1 0 -.6];
 case 134,tag='GROUND_TILTED_ASCENT';z=[15 20 -.2 .2 0 -.3 .3 1 .06 .5 0 1.5];
 case 135,tag='GROUND_LOW_LATERAL';z=[8 10 0 0 .3 .1 .2 1 .10 3 1 0];
 otherwise,error('Unknown ground case');
end
x=state11(x,p,z(1),z(2),z(3),z(4),z(5),z(6),z(7),z(8));[h,~]=physicalRows16(x,C.G16);shift=z(9)-min(h(3:5));x([3 15])=x([3 15])+shift;x(16:18)=z(10:12).';x(7:9)=x(16:18)-p.L*cross16(x(22:24),x(19:21));
rr=zeros(4,7);rr(1:3,1)=x(13:15);rr(1:3,2)=x(16:18);rr(4,1)=x(6);
end
function rows=groundAudit17(C,lab)
% Offline direct acceleration difference and local lower envelope against
% 64 fine samples; does not certify numerical error or entire state space.
p=C.p;I=(3:5).';dt=C.H/8;rows=cell(0,13);
for ic=[6 112 131:135]
 [x,up,~,~,tag]=case10(C,ic);[h,hd]=physicalRows16(x,C.G16);h=h(I);hd=hd(I);
 U=[up,[p.Tmax;zeros(3,1)],[(p.Tmin+p.Tmax)/2;.2*p.tauMax.*[1;-1;1]]];
 for j=1:3,u=U(:,j);[lo,~,J,dd]=groundStep17(x,u,C,I,h,hd,dt);ee=1e-5;xp=stateflow04(x,u,C.P,ee,1);xm=stateflow04(x,u,C.P,-ee,1);[~,vp]=physicalRows16(xp,C.G16);[~,vm]=physicalRows16(xm,C.G16);err=abs(dd-(vp(I)-vm(I))/(2*ee));xx=x;hf=h;for k=1:64,xx=stateflow04(xx,u,C.P,dt/64,1);[he,~]=physicalRows16(xx,C.G16);he=he(I);hf=min(hf,he);end;B=candidate13(x,C,I,13,1);
  for k=1:3,rows(end+1,:)={lab,ic,tag,j,k,dd(k),err(k),J(k),lo(k),hf(k),lo(k)-hf(k),he(k),B(k)};end
 end
end
end

function rows=groundCycle17(E,d,r,tick)
% Separate the conservative evaluated bound from sampled Hermite geometry.
rows=cell(3,12);offset=0;if r{6}==27,offset=2;end;for k=1:3,a=NaN;b=NaN;c=NaN;f=NaN;
 if isfield(d,'output'),V=d.output;j=k+offset;a=V.hHermite(j);b=V.hm(j);c=V.b0(j);f=V.bend(j);end
 rows(k,:)={E.Param,E.Case,E.tag,r{6},r{7},tick,r{9},k,a,b,c,f};
end
end

function G=prepare18(C)
% Parameter-only bounding sphere heights around total COM, no route data.
p=C.p;G.k=p.m*p.L/(p.m+p.ml);G.radius=zeros(3,1);
for j=1:3,g=C.parts(j);G.radius(j)=abs(G.k-g.s)+sqrt(g.base(3,3)+g.d);end
end
function t=target18(B,C,pol)
% All original candidate sets are preserved. Ground: exponential condition
% on min_i B_i, NOT independent decay of every nonlimiting part.
rho=exp(-C.p.lambda*C.H);
if pol==27
 t=[0;max(0,rho*B(2));repmat(max(0,rho*min(B(3:5))),3,1)];
elseif pol==26
 t=repmat(max(0,rho*min(B)),size(B));
elseif pol==28
 if isSD29(C),t=zeros(size(B));elseif isempty(B),t=B;else,t=repmat(max(0,rho*min(B)),size(B));end;
elseif ismember(pol,[21 22 23 24 25])
 t=rho*B;if ismember(pol,[21 25]),t(B<0)=B(B<0);else,t(B<0)=0;end
else,t=(1-C.p.gamma)*B;end
end
function [B,valid,info]=groundCom18(x,C,I)
% CT witness: fixed-axis bounded angular braking from bodyArc12, Tmax.
% The remaining arc is a subset of the original arc, so its minimum b_z
% cannot fall under that feedback. COM acceleration is independent of q.
% The body angular stop is a mathematical witness, NOT a flight command.
p=C.p;G=C.G18;[ba,~,~,ok]=bodyArc12(x,p);bzmin=ba+cosd(p.bodyDeg);a=p.Tmax*bzmin/(p.m+p.ml)-p.g;
q=x(19:21);qd=cross16(x(22:24),q);zc=x(15)-G.k*q(3);vc=x(18)-G.k*qd(3);h=zc-G.radius(I-2);valid=ok&&isfinite(a)&&a>1e-9;
if valid,B=h-min(0,vc)^2/(2*a);else,B=min(h,-ones(size(h)));end
info=[a;zc;vc];valid=valid&&all(isfinite(B));
end
function [B,valid,info,u]=cableCert18(x,C,tight)
if nargin<3,tight=false;end
% Sufficient CT invariant subset under a bounded continuous witness.
% Unlike P16, angular deceleration depends ONLY on the fixed body axis n,
% not remaining speed. The final direction bf is therefore identical at
% every point along this witness and the remaining integral decreases.
% No numerical rollout or future reference. Actual input remains optimized.
p=C.p;q=x(19:21);v=cross16(x(22:24),q);R=rotation03(x(4:6));w=x(10:12);s=norm(w);a=p.Tmax/(p.m*p.L);h=-q(3)-cosd(p.cableDeg);I=0;bf=R(:,3);tau=zeros(3,1);valid=true;
if s>0
 n=w/s;j=p.J.*n;ix=abs(j)>0;ab=.5*min(p.tauMax(ix)./abs(j(ix)));tau=cross16(w,p.J.*w)-ab*j;
 valid=all(abs(tau)<=p.tauMax+1e-12)&&isfinite(ab)&&ab>0;
 if valid,delta=s*s/(2*ab);Rf=R*rotArc15(n,delta);bf=Rf(:,3);I=norm(cross16(n,[0;0;1]))*s^3/(6*ab^2);end
end
u=[p.Tmax;tau];info=nan(5,1);B=min(h,-1);
if ~valid||a<=0,valid=false;return;end
E=max(0,1+bf.'*q+(v.'*v)/(2*a));Emax=(sqrt(E)+sqrt(a/2)*I)^2;ell=bf.'*cross16(q,v);ellmin=max(0,abs(ell)-a*I);
c=cosd(p.cableDeg);sh=sind(p.cableDeg)*norm(bf(1:2));lo=max(-1,-c*bf(3)-sh);hi=min(1,-c*bf(3)+sh);z=min(hi,max(lo,0));den=max(1e-12,1-z*z);
% Separable analytic LOWER bound on effective boundary potential; monotone
% in ellmin. Positive strict gap prevents boundary contact/crossing.
Vlo=1+lo+ellmin^2/(2*a*den);if tight,Vlo=max(Vlo,potentialLower19(lo,hi,ellmin^2/(2*a)));end;B=min(h,Vlo-Emax-1e-8);info=[E;Emax;ellmin;Vlo;I];valid=all(isfinite([B;info]));if ~valid,B=min(h,-1);end
end
function rows=replay18(C,lab)
% Actual REV017 A failure snapshots embedded solely as offline regression.
% No future states/commands from these rows are used by the online kernel.
A=[
1 4 19 1 0.49010212423195598 -0.20000000000000001 2.7437628615472742 0.051442091924518617 0.25680941057397749 0.19999999999999998 0.19145090376373569 0 -0.30638549190922143 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0 0 0 -0.84804809615642596 -0 -0.5299192642332049 0 0.78539816339744828 -0 8.0206560000000007 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0.19999999999999998 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
1 21 19 1 0.49010212423195598 -0.20000000000000001 2.7437628615472742 0.12535470292085621 0.67085223463644139 0.20000000000000001 0 -1.1500000000000001 0 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0 0 0 -0.84804809615642596 -0 -0.5299192642332049 1.3247981605830121 0 -2.1201202403910648 8.0206560000000007 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
1 127 19 1 0.49346755967383304 -0.20000000000000001 3.23829242431164 0.12805184770201522 0.68823521937598908 0.20000000000000001 0 -1.3800000000000001 0 0 0 0 0.10000000000000001 -0.20000000000000001 3 0 0 0 -0.8553642601605066 -0 -0.51802700937313029 1.5540810281193909 0 -2.5660927804815197 8.0206560000000007 0 0 0 0.10000000000000001 -0.20000000000000001 3 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
1 130 19 1 0.47772863620150385 -0.20000000000000001 3.2625282411348384 0.12805184770201522 0.68823521937598908 0.20000000000000001 -0.26252824113483852 -0.92000000000000004 0.37772863620150388 0 0 0 0.10000000000000001 -0.20000000000000001 3 0 0 0 -0.82114920913370404 -0 -0.5707135676844316 1.1414271353688632 -0.99999999999999989 -1.6422984182674081 8.0206560000000007 0 0 0 0.10000000000000001 -0.20000000000000001 3 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
1 132 20 25 0.95877683701798189 -0.33917093450105451 0.55767470904582062 -0.32030768810500454 -0.95468281440584624 0.21475720285738525 0.27509263672782913 -0.048454043792763059 -1.2849164828479638 -0.98497321858350728 -3.2660526930689149 -1.0797362904465235 1.3209119177560278 -0.399037448858785 0.28041276834985868 1.2075494954020651 -0.33302189387969428 -0.0055796067116178592 0.78725017551492538 -0.13014459642961454 -0.60274334933928597 -0.73482643590589281 -3.411283370418758 -0.22319971384232426 8.3446215859238748 0.13617851174788795 -0.19719696372310958 -0.22925514090764743 0.40000000000000002 -0.20000000000000001 -0.1599999999999997 0.20000000000000001 0.5 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
1 133 20 5 0.52360294323209788 -0.22308618606011257 0.65812251965759982 0.11827232519808316 0.53272061113799907 0.20123362340831041 1.9052722942165663 -0.23431141842688069 -0.74959888991272061 0.32225738290657874 0.19700234192629648 -0.018933697603542275 0.2360187357816764 -0.20100914159291011 0.29978200041262676 1.7382063934713674 -0.030307365387226951 -0.60295256222712723 -0.62518305967474008 0.047993574928702182 -0.77900112879329519 0.36077710676562547 0.48222896759991501 -0.25982997443455491 10.171136540690419 0.050969271237971299 0.0043210647330785357 -0.0079104005444954693 0.20000000000000001 -0.20000000000000001 0.30000000000000032 0.20000000000000001 1 0 -0.59999999999999998 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 6 20 1 0.10000000000000001 -0.20000000000000001 2.3050000000000002 0 -0 0.19999999999999998 0 0 -0.80000000000000004 0 0 0 0.10000000000000001 -0.20000000000000001 0.30500000000000005 0 0 -0.80000000000000004 -0 -0 -1 0 0 -0 8.8486200000000004 0 0 0 0.10000000000000001 -0.20000000000000001 0.30500000000000005 0.19999999999999998 0 0 -0.80000000000000004 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 131 20 6 1.0650500297123957 -0.35974186152983079 2.1283023031323105 -0.065573705654608377 0.097185436710844647 0.2062221494883256 2.3303500666274659 -1.212957193444347 -1.008282377470975 -0.74990702532853792 -1.5919282488792059 -0.083737689366017012 0.25582789489772417 -0.26395701092266338 0.30183445536714792 1.5685666538186995 -0.54055170911749384 -0.63550918068185647 -0.40461106740733355 0.04789242530358153 -0.91323392388258451 0.31595825568722308 0.42325730814084206 -0.11778952277426283 16.716019445000896 0.28081104659172224 0.36177150148424275 -0.070495915901356676 0.22500000000000001 -0.26250000000000001 0.30000000000000038 0.19999999999999998 1 -0.5 -0.80000000000000004 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 4 19 1 1.796096192312852 -0.20000000000000001 3.5598385284664098 0.051442091924518617 0.25680941057397749 0.19999999999999998 0.8323952337553725 0 -1.3321108343879191 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0 0 0 -0.84804809615642596 -0 -0.5299192642332049 0 0.78539816339744828 -0 8.8486200000000004 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0.19999999999999998 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 21 19 1 1.796096192312852 -0.20000000000000001 3.5598385284664098 0.12535470292085621 0.67085223463644139 0.20000000000000001 0 -5 0 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0 0 0 -0.84804809615642596 -0 -0.5299192642332049 1.3247981605830121 0 -2.1201202403910648 8.8486200000000004 0 0 0 0.10000000000000001 -0.20000000000000001 2.5 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 127 19 1 1.8107285203210133 -0.20000000000000001 4.0360540187462606 0.12805184770201522 0.68823521937598908 0.20000000000000001 0 -6 0 0 0 0 0.10000000000000001 -0.20000000000000001 3 0 0 0 -0.8553642601605066 -0 -0.51802700937313029 1.5540810281193909 0 -2.5660927804815197 8.8486200000000004 0 0 0 0.10000000000000001 -0.20000000000000001 3 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 130 19 1 1.7422984182674082 -0.20000000000000001 4.141427135368863 0.12805184770201522 0.68823521937598908 0.20000000000000001 -1.1414271353688632 -4 1.6422984182674081 0 0 0 0.10000000000000001 -0.20000000000000001 3 0 0 0 -0.82114920913370404 -0 -0.5707135676844316 1.1414271353688632 -0.99999999999999989 -1.6422984182674081 8.8486200000000004 0 0 0 0.10000000000000001 -0.20000000000000001 3 0.20000000000000001 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 132 20 7 1.4178243086759916 -0.4868510638638866 1.922163046316183 -0.21231568176278548 0.40127310907409314 0.19918123777580146 -0.28671968937690284 -1.6252274436635794 0.78840047301218885 -3.2084794253901432 -0.53731072293095716 -0.079055140329072793 0.2819134611679982 -0.20847290951172359 0.29975368068349567 2.0491745950220648 -0.19771503345798491 -0.60211133861584543 -0.56795542375401042 0.13918907717609438 -0.81120468281634572 0.48223034803680048 -1.3423185536385702 -0.56794719283933315 19.619353238418011 -0.79697292366751382 -0.53009722270898407 -0.11914153076456201 0.17500000000000002 -0.20000000000000001 0.29000000000000037 0.20000000000000001 0.5 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0;
2 133 20 5 1.5026165803138785 -0.29816651994523258 1.8460610774298134 -0.00075886625306463432 0.3868501505238206 0.21578106131354899 2.8059430900451412 -0.93197324436718076 -1.4097136359262294 -0.84899879621131957 -1.8749178909355435 0.10024069017220705 0.23683056896345642 -0.20106375843246019 0.3006301255022848 1.8016573588152893 -0.034680406282613416 -0.53077404903608283 -0.63289300567523632 0.048551380756386465 -0.77271547596380263 0.36801289650224184 0.66615092188234581 -0.25956545117049112 14.409268021329577 0.41413861198811047 0.29793787690412898 -0.19412082720477228 0.20000000000000001 -0.20000000000000001 0.30000000000000032 0.20000000000000001 1 0 -0.59999999999999998 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0];
ip=1;if strcmp(lab,'REV112_DEFAULT'),ip=2;end;rows=cell(0,14);
for j=find(A(:,1)==ip).'
 a=A(j,:);ic=a(2);old=a(3);tick=a(4);x=a(5:28).';up=a(29:32).';rr=reshape(a(33:60),4,7);
 if old==19,S=task10(2);pols=[19 21 24];else,S=task10(6);pols=[20 22 23];end
 tt=tic;E=setup09(C,x,up,rr,[],lab,ic,'REPLAY_REV017',1);setupms=1000*toc(tt);
 for pol=pols
  t=tic;[d,r,~]=trial09(E,S,pol,1,1);ms=setupms+1000*toc(t);if isfield(d,'offlineAudit_ms'),ms=max(0,ms-d.offlineAudit_ms);end
  b0=candidate13(x,C,S.idx,pol,1);bt=target18(b0,C,pol);be=NaN;hm=NaN;if isfield(d,'output'),be=mn10(d.output.bend);hm=mn10(d.output.hm);end
  rows(end+1,:)={lab,ic,pol,tick,r{9},r{13},r{10},mn10(b0),mn10(bt),hm,be,r{26},r{16},ms};
 end
end
end
function T=loopGate18(L,S,D)
% Completion alone is not acceptance. Count applied outside-K cycles and
% numerical physical/box failures independently of deadline misses.
a=cell(0,13);
for j=1:height(S)
 lab=string(S.Param(j));name=string(S.Constraint(j));k=string(L.Param)==lab&L.Case==S.Case(j)&string(L.Constraint)==name&L.Policy==S.Policy(j)&L.Mode==S.Mode(j);l=L(k,:);ap=l(l.Applied~=0,:);complete=S.AppliedTicks(j)==S.RequestedTicks(j);out=sum(~ap.InitialInK|~ap.EndInK);phys=sum(ap.MinH<-1e-9|ap.SelectedInputMargin<-1e-8);in0=~isempty(l)&&l.InitialInK(1);allK=complete&&in0&&out==0&&phys==0;dk=string(D.Param)==lab&D.Case==S.Case(j)&string(D.Constraint)==name&D.Policy==S.Policy(j)&D.Mode==S.Mode(j)&D.Tick>0;dg=D(dk,:);diff=NaN;if ~isempty(dg),diff=max(dg.SelectedInputDiff);end
 a(end+1,:)={char(lab),S.Case(j),char(name),S.Policy(j),S.Mode(j),in0,complete,out,phys,allK,S.DeadlineMisses(j),allK&&S.DeadlineMisses(j)==0,diff};
end
T=tab07(a,{'Param','Case','Constraint','Policy','Mode','InitialInK','Completed','AppliedOutsideK','AppliedPhysicalOrBoxViolations','AllTicksInK','DeadlineMisses','NumericalInKAndDeadlinePass','MaxInputDiff'});
end

function v=potentialLower19(lo,hi,k)
% Convex f(s)=1+s+k/(1-s^2). Supporting tangent is a global lower
% bound, even with a finite bisection budget. No optimization over states.
if k==0,v=1+lo;return;end
l=max(lo,-1+1e-12);r=min(hi,1-1e-12);if l>r,v=1+lo;return;end
v=1+lo+k; % simple globally valid lower bound
if abs(lo)<1-1e-12 && 1+2*k*lo/(1-lo*lo)^2>=0
 v=max(v,1+lo+k/(1-lo*lo));v=v-1e-10*(1+abs(v));return;
elseif abs(hi)<1-1e-12 && 1+2*k*hi/(1-hi*hi)^2<=0
 v=max(v,1+hi+k/(1-hi*hi));v=v-1e-10*(1+abs(v));return;
end
for j=1:16
 t=(l+r)/2;d=1+2*k*t/(1-t*t)^2;f=1+t+k/(1-t*t);
 v=max(v,f+min(d*(lo-t),d*(hi-t)));
 if d>0,r=t;else,l=t;end
end
% Include endpoints when nonsingular. At an interior stationary point the
% last tangent is tight; boundary minima are handled by endpoint tangents.
for t=[lo hi]
 if abs(t)<1-1e-12,d=1+2*k*t/(1-t*t)^2;f=1+t+k/(1-t*t);v=max(v,f+min(d*(lo-t),d*(hi-t)));end
end
v=v-1e-10*(1+abs(v)); % floating point guard, not interval certification
end

function rows=jointCycle19(E,d,r,tick)
% All five physical and terminal rows for one COMMON input (no per-row solve).
rows=cell(5,14);
for k=1:5
 a=nan(1,7);if isfield(d,'output'),V=d.output;t=target18(V.b0,E.C,27);a=[V.h0(k),V.hm(k),V.hend(k),V.b0(k),V.bend(k),t(k),V.bend(k)-t(k)];end
 rows(k,:)=[{E.Param,E.Case,E.tag,r{7},tick,r{9},k},num2cell(a)];
end
end

function [B,am,j,Tstar]=groundBrake21(x,C,I)
% SINGLE ground state function; no union, alternative controller or rollout.
% At positive descending authority, h-v_-^2/(2 a_eff) in physical metres.
% a_eff = max(0, max instantaneous hdd + H*min(0,h''' at maximizing T)).
% This is a local trend estimate, NOT a lower bound over braking time.
% For rising parts no downward stopping distance is required; retain h.
% Numerical denominator regularization preserves descending reserve sign.
I=I(:);p=C.p;[h,hd]=h07(x,C,[],1,I);h=h(I);hd=hd(I);
[~,am,c]=groundAccel13(x,C,I);Tstar=p.Tmin+(p.Tmax-p.Tmin)*(c>=0);
j=groundJerk21(x,C,I,Tstar);ap=max(0,am+C.H*min(j,0));
aRef=max(1e-6,p.Tmax/(p.m+p.ml)-p.g);af=.001*aRef;
B=(ap.*h-.5*min(hd,0).^2)./max(ap,af);B(hd>=0)=h(hd>=0);
end

function j=groundJerk21(x,C,I,T)
% Fixed algebra: h''' at constant ACTUAL T. Torque does not enter h''' .
% Tstar is only a state-function evaluation, not a commanded input.
p=C.p;q=x(19:21);wc=x(22:24);R=rotation03(x(4:6));b=R(:,3);bd=R*cross16(x(10:12),[0;0;1]);v=cross16(wc,q);z=q(3);dz=v(3);mu=p.m*p.L;M=p.m+p.ml;j=zeros(numel(I),1);
for k=1:numel(I)
 T0=T(k);a=T0/mu;w1=-a*cross16(q,b);q2=cross16(w1,q)+cross16(wc,v);w2=-a*(cross16(v,b)+cross16(q,bd));q3=cross16(w2,q)+2*cross16(w1,v)+cross16(wc,q2);
 p3=((T0*(v.'*b+q.'*bd)-2*mu*(v.'*q2))*z+(T0*(q.'*b)-mu*(v.'*v))*dz)/M;
 g=C.parts(I(k)-2);r=sqrt(g.base(3,3)+g.d*z*z);s1=g.s+g.d*z/r;cv=g.d*g.base(3,3)/r^3;cp=-3*g.d^2*g.base(3,3)*z/r^5;
 j(k)=p3-s1*q3(3)-3*cv*dz*q2(3)-cp*dz^3;
end
end

function rows=groundReserveAudit21(C,lab)
% Independent derivative check of hdd using the ORIGINAL plant. Each row
% uses its own Tstar solely for the state-function derivative check.
rows=cell(0,12);I=(3:5)';p=C.p;ep=1e-5;
for ic=[1 6 7 111 112 113 131:135]
 [x,~,~,~,~]=case10(C,ic);[h,hd]=physicalRows16(x,C.G16);[B,am,j,T]=groundBrake21(x,C,I);old=candidate13(x,C,I,22,1);
 for k=1:3
  u=[T(k);zeros(3,1)];xp=stateflow04(x,u,C.P,ep,1);xm=stateflow04(x,u,C.P,-ep,1);
  [dp,~,cp]=groundAccel13(xp,C,I(k));[dm,~,cm]=groundAccel13(xm,C,I(k));fd=(dp+cp*T(k)-dm-cm*T(k))/(2*ep);er=abs(j(k)-fd)/(1+abs(fd));
  assert(isfinite(er)&&er<1e-6,'REV025 ground jerk mismatch: case %d part %d',ic,k);
  rows(end+1,:)={lab,ic,k,T(k),h(I(k)),hd(I(k)),am(k),j(k),fd,er,old(k),B(k)};
 end
end
end

function [B,hh,vv,am,j,Tstar]=groundBrake22(x,C,I)
% A single smooth lower envelope of the three physical distances. The
% compact C3 smoothing is exact min away from ties, and never above min.
% The local stopping reserve is NOT a full braking-time acceleration bound.
I=I(:);p=C.p;[h,hd]=h07(x,C,[],1,3:5);h=h(3:5);hd=hd(3:5);
[d,~,c]=groundAccel13(x,C,(3:5)');a0=d+c*p.Tmin;a1=d+c*p.Tmax;
r0=mergeGround22([h';hd';a0';zeros(1,3)],p.rC);r1=mergeGround22([h';hd';a1';zeros(1,3)],p.rC);
Tstar=p.Tmin;if r1(3)>=r0(3),Tstar=p.Tmax;end
jj=groundJerk21(x,C,(3:5)',repmat(Tstar,3,1));r=mergeGround22([h';hd';(d+c*Tstar)';jj'],p.rC);hh=r(1);vv=r(2);am=r(3);j=r(4);
ap=max(0,am+C.H*min(0,j));af=.001*max(1e-6,p.Tmax/(p.m+p.ml)-p.g);
b=(ap*hh-.5*min(vv,0)^2)/max(ap,af);if vv>=0,b=hh;end
% Three identical entries are for legacy logging/validation; only ONE
% terminal row enters SQP. All three individual physical heights remain hard.
B=repmat(b,numel(I),1);
end
function r=groundEnvelopeJet22(x,C,T)
I=(3:5)';[h,hd]=h07(x,C,[],1,I);[d,~,c]=groundAccel13(x,C,I);j=groundJerk21(x,C,I,repmat(T,3,1));
r=mergeGround22([h(I)';hd(I)';(d+c*T)';j'],C.p.rC);
end
function r=mergeGround22(M,delta)
r=smoothMinJet22(smoothMinJet22(M(:,1),M(:,2),delta),M(:,3),delta);
end
function r=smoothMinJet22(a,b,delta)
% convex C3 regularized |d| >= |d|; matches value/derivatives at +/-delta
v=a-b;s=v(1)/delta;
if s<=-1,r=a;return;elseif s>=1,r=b;return;end
f0=delta*(5+15*s^2-5*s^4+s^6)/16;f1=(30*s-20*s^3+6*s^5)/16;
f2=(30-60*s^2+30*s^4)/(16*delta);f3=(-120*s+120*s^3)/(16*delta^2);
r=(a+b-[f0;f1*v(2);f1*v(3)+f2*v(2)^2;f1*v(4)+3*f2*v(2)*v(3)+f3*v(2)^3])/2;
end
function rows=groundReserveAudit22(C,lab)
rows=cell(0,12);ep=1e-6;I=(3:5)';
for ic=[1 6 7 111 112 113 131:135]
 [x,~,~,~,~]=case10(C,ic);[h,~]=h07(x,C,[],1,I);[B,hh,vv,am,j,T]=groundBrake22(x,C,I);old=groundBrake21(x,C,I);
 u=[T;zeros(3,1)];xp=stateflow04(x,u,C.P,ep,1);xm=stateflow04(x,u,C.P,-ep,1);rp=groundEnvelopeJet22(xp,C,T);rm=groundEnvelopeJet22(xm,C,T);fd=(rp(3)-rm(3))/(2*ep);er=abs(j-fd)/(1+abs(fd));
 assert(hh<=min(h(I))+1e-10&&isfinite(er)&&er<1e-5,'REV025 ground envelope audit failed case %d',ic);
 rows(end+1,:)={lab,ic,T,min(h(I)),hh,vv,am,j,fd,er,min(old),B(1)};
end
end
function rows=snapshotAudit22(C)
% OFFLINE regression only; actual rejected states from REV021, never used
% to select an online input. Independent search witnesses are fixed test data.
ids=[133 4 132];ticks=[30 32 24];X=[3.585221732245909 1.420729821765796 0.95669625529211455;-0.96964753764245692 -0.20847137553797326 -0.44719814228772858;0.50134967565242339 2.8936268694384202 0.58799793234806885;0.73793269308711473 0.14265886286667359 -0.091782312921494552;0.91023513273865908 -0.045561621360743723 -0.93444058053387724;0.17599574556530626 0.11992256777490068 0.19876849981764694;8.1480531764059592 2.49126488197704 0.32733957009305775;-3.0883148889218504 -0.10785936500958232 -0.58610784381635461;-0.52795970623383703 0.41439430675491584 -1.2296069855106513;1.1418221717049062 -0.87870109214646608 -0.69103775056302719;0.6336437570981871 -2.1791438479396992 -3.2601621630104463;-0.57622558425422932 1.2219672193917959 -0.29980468874349903;3.2669236804559341 1.4623039598418697 1.3046856013639769;-0.71897346507370241 -0.20403297005647952 -0.41295853800701365;0.28352208426231734 2.4355309277916168 0.28911490418338925;8.1503841447492089 0.3902121699051086 1.3657739574186598;-2.6389067131558299 -0.026913245355575391 -0.73476703485241424;-0.014190838529464051 0.2244991860600615 -0.037588577218763568;-0.69195228649589879 0.090378561120765116 0.75649857840381696;0.54494363602015194 0.0096487076396816751 0.074433922362458979;-0.47353824214518686 -0.99586074240291467 -0.64974571340285125;1.071276157402242 0.17125830524912358 -0.017095796703991445;0.77043421757652608 4.58590948034281 -3.4271272241547099;-0.67878100250826989 0.059974428558332724 -0.41251132874114399];U=[17.807655379152475 20 20 20 20 20;-0.42885416754760697 -0.58873407 -1 -0.87924930999999995 1 1;-0.57986512764788567 -0.81432764999999996 -1 1 1 1;-0.14764178615921958 -0.14958273 1 -1 1 1];
rows=cell(0,12);
for k=1:numel(ids)
 x=X(:,k);I=(3:5)';pol=26;if ids(k)==4,I=2;pol=25;end
 E=struct('x',x,'C',C,'obs',[],'scale',[(C.p.Tmax-C.p.Tmin)/2;C.p.tauMax]);S=struct('idx',I,'geo',1);
 [b0,~]=candidate13(x,C,I,pol,1);old0=b0;if pol==26,old0=groundBrake21(x,C,I);end;t=target18(b0,C,pol);
 for j=1:2
  u=U(:,2*k-2+j);xx=stateflow04(x,u,C.P,C.H,32);be=candidate13(xx,C,I,pol,1);old=be;if pol==26,old=groundBrake21(xx,C,I);end
  [g,hm]=rows16(E,S,pol,u,32);im=min(inputMargin06(u,C.p));rows(end+1,:)={ids(k),ticks(k),j,min(old0),min(old),min(b0),min(be),min(t),min(be-t),min(hm),im,all(g>=-1e-8)&&all(hm>=-1e-9)&&im>=-1e-8};
 end
end
end

function G=prepare23(C)
% Parameter-only precomputation: no route, obstacle, or future state.
p=C.p;G.k=p.m*p.L/(p.m+p.ml);G.M=p.m+p.ml;G.mu=p.m*p.L;G.a=p.Tmax/G.mu;
G.d=[C.parts.s]'-G.k;G.base=arrayfun(@(g)g.base(3,3),C.parts)';G.D=[C.parts.d]';
G.edges=linspace(-1,1,65); % fixed q_z intervals, NOT time samples
end

function [B,valid,info,uSeed]=groundCertificate23(x,C,I)
% SINGLE CT sufficient certificate for all three physical ground shapes.
% Analytical witness only: Tmax and fixed body-axis deceleration, then
% constant attitude. No future reference, rollout, alternate CBF, or
% committed future input. Actual candidate inputs are optimized with ZOH.
p=C.p;G=C.G23;I=I(:);q=x(19:21);v=cross16(x(22:24),q);z=q(3);R=rotation03(x(4:6));w=x(10:12);s=norm(w);e=[0;0;1];a=G.a;T=p.Tmax;bf=R(:,3);bz=bf(3);integ=0;dif=0;uSeed=[T;zeros(3,1)];valid=a>0;
% h_i = COM_z - (d_i q_z + sqrt(base_i+D_i q_z^2)).
zc=x(15)-G.k*z;vc=x(18)-G.k*v(3);rad=sqrt(G.base+G.D*z*z);off=G.d*z+rad;od=(G.d+G.D*z./rad)*v(3);h=zc-off;hd=vc-od;
if s>0&&valid
 n=w/s;jn=p.J.*n;mask=abs(jn)>0;ab=.5*min(p.tauMax(mask)./abs(jn(mask)));g=cross16(n,jn);tau=s*s*g-ab*jn;
 valid=all(abs(tau)<=p.tauMax+1e-12)&&isfinite(ab)&&ab>0;
 if valid
  delta=s*s/(2*ab);Rf=R*rotArc15(n,delta);bf=Rf(:,3);Iperp=norm(cross16(n,e));integ=Iperp*s^3/(6*ab^2);dif=2*sin(min(pi,delta)/2)*Iperp;
  A0=(R(3,:)*n)*n(3);D0=R(3,3)-A0;F0=R(3,:)*cross16(n,e);bz=min(R(3,3),bf(3));tm=mod(atan2(F0,D0)+pi,2*pi);if delta>=tm,bz=min(bz,A0-hypot(D0,F0));end
  % Average the continuous witness over just ONE actual hold for a seed.
  % It is passed through the SAME virtual map, SQP, and hard output gate.
  dt=min(C.H,s/ab);s1=max(0,s-ab*dt);uSeed=[T;dt/C.H*((s*s+s*s1+s1*s1)/3*g-ab*jn)];
 end
end
A=T*bz/G.M-p.g;valid=valid&&A>1e-9&&all(isfinite([A;bf;integ]));info=struct('A',A,'Emax',NaN,'lo',NaN,'hi',NaN,'Vz',NaN,'partB',nan(3,1),'h',h,'vc',vc);
if ~valid,B=repmat(min(min(h),-max(1e-6,abs(A)*C.H^2)),numel(I),1);return;end
% Normalized pendulum energy about the fixed terminal axis.
E=max(0,1+bf.'*q+(v.'*v)/(2*a));Em=(sqrt(E)+sqrt(a/2)*integ)^2;W=sqrt(2*a*Em);c=min(1,max(-1,Em-1));beta=min(1,max(-1,bf(3)));sh=sqrt(max(0,1-beta^2));rr=sqrt(max(0,1-c*c));
lo=-1;if -beta>c,lo=beta*c-sh*rr;end;hi=1;if beta>c,hi=beta*c+sh*rr;end
lo=min(lo,z);hi=max(hi,z);near=min(hi,max(lo,0));S=sqrt(max(0,1-near^2));
% Bound |qdot_z| by energy and exact min bf.q on fixed geometric bins.
l=max(lo,G.edges(1:end-1));r=min(hi,G.edges(2:end));mask=l<=r;l=l(mask);r=r(mask);zz=min(r,max(l,-beta));mn=beta*zz-sh*sqrt(max(0,1-zz.^2));nn=min(r,max(l,0));Vz=min(W*S,sqrt(max([0,2*a*(Em-1-mn).*(1-nn.^2)])));
loRad=sqrt(G.base+G.D*lo^2);hiRad=sqrt(G.base+G.D*hi^2);cap=max(G.d*lo+loRad,G.d*hi+hiRad);dflo=G.d+G.D*lo./loRad;dfhi=G.d+G.D*hi./hiRad;K=max(abs(dflo),abs(dfhi));V=K*Vz;
curv=G.D.*G.base./(G.base+G.D*near^2).^(3/2);Qabs=a*S+W*W*max(abs(lo),abs(hi));Qlo=-Qabs;Qhi=Qabs;cUpper=Em-1+dif;
% Signed tightening is the same interval bound, not an alternate barrier.
if hi<=0&&cUpper<=0,Qlo=-a*min(S,1-(-hi)*(-cUpper));Qhi=a*min(S,max(0,-lo-bz))+W*W*(-lo);end
Cacc=max([dflo*Qlo,dflo*Qhi,dfhi*Qlo,dfhi*Qhi],[],2)+curv*(W*S)^2;
% Global lower bound on load acceleration and its jerk. T is the
% mathematical witness T=Tmax, never an imposed actual command.
aL=-p.g-(T+G.mu*W*W)/G.M;
if hi<=0&&cUpper<=0,aL=-p.g+T*(-hi)*(-cUpper)/G.M;end
rel=sqrt(max(0,1-min(0,cUpper)^2));JL=T/G.M*((3*W+s)*rel*max(abs(lo),abs(hi))+(1+W*W/a)*Vz);
a0=-p.g+(T*(q.'*R(:,3))-G.mu*(v.'*v))*z/G.M;dA=max(0,a0-aL);
part=zeros(3,1);
for k=1:3
 % Lower height = max of the three lower polynomials from COM minus
 % global cap, Lipschitz offset, and signed offset acceleration.
 P=[zc-cap(k),vc,A/2,0;zc-off(k),vc-V(k),A/2,0;zc-off(k),vc-od(k),(A-Cacc(k))/2,0];
 if k==3
  % Integrate the sharper load acceleration lower bound max(aL,a0-JL*t)
  % exactly. Its two pieces are cubic and quadratic, not a time rollout.
  if JL>1e-10&&dA>0
   tc=dA/JL;P0=[P;h(k),hd(k),a0/2,-JL/6];P1=[P;h(k)-dA^3/(6*JL^2),hd(k)+dA^2/(2*JL),aL/2,0];part(k)=min(polyEnvelopeMin23(P0,0,tc),polyEnvelopeMin23(P1,tc,Inf));
  else
   part(k)=polyEnvelopeMin23([P;h(k),hd(k),aL/2,0],0,Inf);
  end
 else
  part(k)=polyEnvelopeMin23(P,0,Inf);
 end
end
bb=min(part);valid=all(isfinite(part));if ~valid,bb=min(min(h),-1);end;B=repmat(bb,numel(I),1);info.Emax=Em;info.lo=lo;info.hi=hi;info.Vz=Vz;info.partB=part;
end

function v=polyEnvelopeMin23(P,l,r)
% Finite algebraic candidates: interval endpoints, stationary points of
% active polynomials, and pairwise intersections. No temporal grid/rollout.
T=l;if isfinite(r),T=[T;r];end;lower=-Inf;
for i=1:size(P,1)
 t=rootsGround23([P(i,2),2*P(i,3),3*P(i,4),0]);t=t(t>=l&t<=r);T=[T;t]; %#ok<AGROW>
 tt=[l;t];if isfinite(r),tt=[tt;r];end
 v0=min(P(i,:)*[ones(1,numel(tt));tt';tt'.^2;tt'.^3]);
 if isinf(r),j=find(P(i,2:4)~=0,1,'last');if ~isempty(j)&&P(i,j+1)<0,v0=-Inf;end,end
 lower=max(lower,v0);
end
v=min(max(P*[ones(1,numel(T));T';T'.^2;T'.^3],[],1));
% When an individual lower polynomial attains the envelope minimum, avoid
% needless pairwise roots (typical vertical/benign case). Return lower side.
if isfinite(lower)&&v<=lower+1e-12*(1+abs(lower)),v=min(v,lower);return;end
for i=2:size(P,1),for j=1:i-1
 t=rootsGround23(P(i,:)-P(j,:));t=t(t>=l&t<=r);if ~isempty(t),v=min(v,min(max(P*[ones(1,numel(t));t';t'.^2;t'.^3],[],1)));end
end,end
end
function t=rootsGround23(c)
% Ascending powers, at most cubic. Stable quadratic formula; cubic only
% arises from one load acceleration bound. Double precision, not intervals.
k=find(c~=0,1,'last');t=zeros(0,1);if isempty(k)||k==1,return;end
if k==2,t=-c(1)/c(2);
elseif k==3
 a=c(3);b=c(2);d=c(1);dis=b*b-4*a*d;if dis<0,return;end
 s=sqrt(dis);if b>=0,q=-.5*(b+s);else,q=-.5*(b-s);end
 if q==0,t=-b/(2*a);else,t=[q/a;d/q];end
else
 z=roots(fliplr(c(1:k)));t=real(z(abs(imag(z))<=1e-8*(1+abs(real(z)))));
end
t=t(isfinite(t));t=t(:);
end

function [z,ok]=groundSeed23(E,mode,lo,hi)
% Fixed same-problem seed, replacing the generic midpoint for ground only.
% Never a controller fallback; no direct real override for virtual modes.
z=[];ok=false;if isfield(E,'groundSeed23'),u=E.groundSeed23;valid=E.B12valid;else,[~,valid,~,u]=groundCertificate23(E.x,E.C,3:5);end;if ~valid,return;end
try
 switch mode
 case {1,4},z=(u-E.center)./E.scale;
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(E.x,u,E.C.p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
 end
 ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);if ok,z=min(hi,max(lo,z));end
catch,ok=false;end
end

function rows=groundReserveAudit23(C,lab)
% Offline only. Translate each valid case to B=0, then check one actual
% ZOH seed (not a proof or imposed online input); record failures honestly.
rows=cell(0,12);I=(3:5)';p=C.p;
for ic=[1 6 7 107 109 111:113 131:135]
 [x,~,~,~,~]=case10(C,ic);[B,valid,info]=groundCertificate23(x,C,I);old=groundBrake22(x,C,I);shift=NaN;be=NaN;hm=NaN;bm=NaN;pass=false;
 assert(all(isfinite(B))&&B(1)<=min(info.h)+1e-9,'Ground certificate height bound failed');
 if valid&&B(1)>=0
  x([3 15])=x([3 15])-B(1);[b0,ok,~,u]=groundCertificate23(x,C,I);shift=b0(1);assert(ok&&abs(shift)<1e-8,'Ground certificate translation audit failed');
  E=struct('x',x,'C',C,'obs',[],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);S=task10(6);[gg,hh]=rows16(E,S,26,u,16);xe=stateflow04(x,u,C.P,C.H,16);b1=groundCertificate23(xe,C,I);be=b1(1);hm=min(hh);bm=min(inputMargin06(u,p));pass=all(gg>=-1e-8)&&hm>=-1e-9&&bm>=-1e-8;
 end
 rows(end+1,:)={lab,ic,min(info.h),old(1),B(1),valid,info.A,shift,be,hm,bm,pass};
end
end

function rows=snapshotAudit23(C,lab)
% Rejected states from REV022, OFFLINE ONLY. Never select a control from this table.
if strcmp(lab,'ORIGINAL_DEFAULT'),ids=[133 132];ticks=[31 28];X=[3.7973025930907731 0.93354825403604458;-1.0444799772735616 -0.50982859062081332;0.48811348873198346 0.44712357115131418;0.76670382684384619 -0.16663772660613493;0.93807027818296196 -1.2713095352860171;0.1793643343779584 0.20536070513053198;8.5211069732743034 -1.0412918410601932;-3.3566872091104041 -0.65882805722769044;-0.5473134933232634 -1.5734169460226644;1.220939252231577 -0.67487619509279473;0.76441058239758308 -3.516840695714111;-0.66700316206919852 -0.55902878998863892;3.4777088694474236 1.3644628927899471;-0.78471421219722948 -0.49232178381770936;0.28321937191845908 0.28710455406284296;8.5361753195545997 -0.44720238513686833;-2.9160718733832485 -0.8511307308009517;-0.012202809820306883 0.0053656394647153818;-0.69476896443725811 0.93677095380095898;0.56470818494916264 0.038058275675522522;-0.44542199306493552 -0.34786742845279184;1.0835677040204832 -0.014804551493986717;0.79362287522454822 -3.6643957385788353;-0.68398930216240683 -0.44076865044385038];U=[18.490328875806373 20;0.007200032836941774 0.53491000441389036;0.070097098122880133 1;-0.16366024783640468 -0.11619455840307884];else
if strcmp(lab,'REV112_DEFAULT'),ids=[6 133];ticks=[1 8];X=[0.10000000000000001 1.7558151517988698;-0.20000000000000001 -0.35714719007103474;2.3050000000000002 1.8075202498242107;0 -0.26520451329270878;-0 0.20677132702321288;0.19999999999999998 0.4117234542084941;0 3.2554910003886395;0 -0.56985061904867762;-0.80000000000000004 -0.55052612487115071;0 -3.1446307653425802;0 -2.9847895789953149;0 2.2805366898858295;0.10000000000000001 0.43445688748832495;-0.20000000000000001 -0.20700968103609196;0.30500000000000005 0.31370932949792141;0 2.7748735345429294;0 -0.1118910597492211;-0.80000000000000004 -0.079365579392649585;-0 -0.66067913215582708;-0 0.075068754517234978;-1 -0.74690546016445547;0 0.18871096534734522;0 0.33513087489093135;-0 -0.13324248482213558];U=[20 20;-8.0001043070805083e-07 1;-4.9407278245891895e-06 1;0 1];else
rows=cell(0,12);return;end;end
rows=cell(0,12);I=(3:5)';p=C.p;S=task10(6);
for j=1:numel(ids)
 x=X(:,j);u=U(:,j);xx=stateflow04(x,u,C.P,C.H,32);old0=groundBrake22(x,C,I);old1=groundBrake22(xx,C,I);b0=groundCertificate23(x,C,I);b1=groundCertificate23(xx,C,I);tar=target18(b0,C,26);E=struct('x',x,'C',C,'obs',[],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);[gg,hh]=rows16(E,S,26,u,32);rows(end+1,:)={lab,ids(j),ticks(j),1,min(old0),min(old1),min(b0),min(b1),min(tar),min(b1-tar),min(hh),all(gg>=-1e-8)&&all(hh>=-1e-9)};
end
end


function [hm,hf]=groundHold24(X,U,C,I,h,hd,H)
% Exact-state, real-ZOH bound over the entire hold, independent of RK4 nodes.
% Taylor h(t)>=h+hd*t+dd*t^2/2+max(-J,h3-S4*r/4)*t^3/6 on t in [l,r].
% The four fixed time slabs only evaluate algebraic polynomials from t=0.
% No simulated intermediate state is used; same hard row for every mode.
I=I(:);assert(all(I>=3&I<=5));p=C.p;N=size(U,2);[~,~,J,dd,K]=groundStep17(X,U,C,I,h,hd,H);
W=K.W;Wb=K.Wb;Wc=K.Wc;Ac=K.Ac;Q2=K.Q2;Q3=K.Q3;a=K.a;T=K.T;q=K.q;v=K.v;b=K.b;w=K.w;wc=K.wc;qdd=K.qdd;M=p.m+p.ml;mu=p.m*p.L;
Aw=sqrt(sum((U(2:4,:)./p.J).^2,1))+max(p.J)/min(p.J)*W.^2;B2=Aw+W.*Wb;
Q4=a.*(Q2+2*Wc.*Wb+B2)+3*a.*(Wc+Wb).*Wc+3*Ac.*Q2+Wc.*Q3;
P4=T/M.*(3*Q2+4*Wc.*Wb+B2+2*(3*Wc+Wb).*Wc)+(T+mu*Wc.^2)/M.*Q2;
bd=zeros(3,N);for j=1:N,R=rotation03(X(4:6,j));bd(:,j)=R*cross16(w(:,j),[0;0;1]);end
cd=-U(1,:)/mu.*cross16(q,b);cdd=-U(1,:)/mu.*(cross16(v,b)+cross16(q,bd));qddd=cross16(cdd,q)+2*cross16(cd,v)+cross16(wc,qdd);
% Identity from exact taut dynamics: qdot.qdd=-(T/mu) qdot.b.
p3=U(1,:)/M.*(3*sum(v.*b,1)+sum(q.*bd,1)).*q(3,:)+(U(1,:).*sum(q.*b,1)-mu*sum(v.^2,1))/M.*v(3,:);
h3=zeros(size(h));S4=h3;
for j=1:numel(I)
 g=C.parts(I(j)-2);D=g.d;B=g.base(3,3);rad=sqrt(B+D*q(3,:).^2);f1=g.s+D*q(3,:)./rad;f2=D*B./rad.^3;f3=-3*D^2*B*q(3,:)./rad.^5;
 h3(j,:)=p3-f1.*qddd(3,:)-3*f2.*v(3,:).*qdd(3,:)-f3.*v(3,:).^3;
 K1=abs(g.s)+D/sqrt(B+D);K2=D/sqrt(B);K3=3*D^2/B^(3/2);K4=K3+15*D^3/B^(5/2);
 S4(j,:)=P4+K1*Q4+4*K2*Wc.*Q3+3*K2*Q2.^2+6*K3*Wc.^2.*Q2+K4*Wc.^4;
end
hf=inf(size(h));
for j=1:4
 l=(j-1)*H/4;r=j*H/4;jlow=max(-J,h3-S4*r/4);f=@(t)h+hd.*t+.5*dd.*t.^2+jlow.*t.^3/6;
 z=f(r);if l>0,z=min(z,f(l));end
 % derivative v+d*t+j*t^2/2; the root with positive second derivative is the local minimum.
 disc=dd.^2-2*jlow.*hd;ok=disc>0;sd=sqrt(max(0,disc));t=nan(size(h));k=ok&dd>=0&(dd+sd)>0;t(k)=-2*hd(k)./(dd(k)+sd(k));k=ok&dd<0&jlow~=0;t(k)=(-dd(k)+sd(k))./jlow(k);
 k=t>l&t<r;val=f(t);z(k)=min(z(k),val(k));hf=min(hf,z);
end
hm=min(h,hf);assert(all(isfinite(hm(:))),'Nonfinite whole hold bound');
end

function B=flatTorqueMatrix24(x,T,p)
% Analytic torque-to-[pLx6,pLy6,yaw2] at fixed smooth vertical jet.
% Same chart as lift03/fromJet06, not true ZOH torque Jacobian.
q=x(19:21);v=cross16(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);z=q(3);c=q'*b;assert(abs(z*c)>1e-12&&abs(cos(x(5)))>1e-12&&isfinite(T),'Analytic HLC chart unavailable');
M=p.m+p.ml;mu=p.m*p.L;azg=(T*c-mu*(v'*v))*z/M;D=-R*hat05([0;0;1])*diag(1./p.J);Bq=-T/mu*(eye(3)-b*q'/c)*D;Dr=eye(3)/z-q*[0 0 1]/z^2;G=azg*Dr*Bq;
B=[G(1:2,:);([0 sin(x(4)) cos(x(4))]/cos(x(5)))./p.J'];assert(rcond(B)>1e-12,'Analytic flat torque matrix singular');
end

function [u,vs,B]=D2base24(E,j)
% Direct analytic HLC drift for the prescribed local vertical jet. No flat
% normalization/positive-thrust condition is imposed on the nominal target.
% The physical box is enforced separately on every actual candidate.
rr=E.rr;p=E.C.p;x=E.x;z=rr(3,3:7)'+j;M=p.m+p.ml;mu=p.m*p.L;q=x(19:21);l=x(22:24);w=x(10:12);R=rotation03(x(4:6));e3=[0;0;1];b=R(:,3);d=q'*b;assert(abs(q(3)*d)>1e-12&&abs(cos(x(5)))>1e-12,'Original D2 chart singular');
% q and b jets at tau=0, with T continuously reconstructed only for
% the LOCAL input coordinate. Actual dynamics always hold real u.
q1=cross(l,q);bd=R*cross(w,e3);wd=-cross(w,p.J.*w)./p.J;bdd=R*(cross(w,cross(w,e3))+cross(wd,e3));
c0=(z(1)+p.g)/q(3);c1=(z(2)-c0*q1(3))/q(3);T=(M*c0+mu*(q1'*q1))/d;l1=-T/mu*cross(q,b);q2=cross(l,q1)+cross(l1,q);
d1=q1'*b+q'*bd;T1=(M*c1+2*mu*(q1'*q2)-T*d1)/d;l2=-(T1*cross(q,b)+T*(cross(q1,b)+cross(q,bd)))/mu;q3=cross(l,q2)+2*cross(l1,q1)+cross(l2,q);
c2=(z(3)-2*c1*q1(3)-c0*q2(3))/q(3);d2=q2'*b+2*q1'*bd+q'*bdd;T2=(M*c2+2*mu*(q2'*q2+q1'*q3)-2*T1*d1-T*d2)/d;
l3=-(T2*cross(q,b)+2*T1*(cross(q1,b)+cross(q,bd))+T*(cross(q2,b)+2*cross(q1,bd)+cross(q,bdd)))/mu;q4=cross(l,q3)+3*cross(l1,q2)+3*cross(l2,q1)+cross(l3,q);
c3=(z(4)-3*c2*q1(3)-3*c1*q2(3)-c0*q3(3))/q(3);c4=(z(5)-4*c3*q1(3)-6*c2*q2(3)-4*c1*q3(3)-c0*q4(3))/q(3);
Y=[x(13:15),x(16:18),c0*q-p.g*e3,c1*q+c0*q1,c2*q+2*c1*q1+c0*q2,c3*q+3*c2*q1+3*c1*q2+c0*q3];p6=c4*q+4*c3*q1+6*c2*q2+4*c1*q3+c0*q4;
R1=R*hat05(w);R2=R*(hat05(w)*hat05(w)+hat05(wd));a=R(1,1);b1=R(2,1);ad=R1(1,1);bd1=R1(2,1);add=R2(1,1);bdd1=R2(2,1);dy=a*a+b1*b1;yd=(a*bd1-b1*ad)/dy;ydd=(a*bdd1-b1*add)/dy-(a*bd1-b1*ad)*2*(a*ad+b1*bd1)/dy^2;
F2=E.C.gain{2};F4=E.C.gain{3};vs=[F2*(rr(1,1:6)-Y(1,:))';F2*(rr(2,1:6)-Y(2,:))';F4*(rr(4,1:2)'-[x(6);yd])];B=flatTorqueMatrix24(x,T,p);u=[T;B\([rr(1:2,7);rr(4,3)]+vs-[p6(1:2);ydd])];assert(all(isfinite(u)),'D2 analytic inverse nonfinite');
end
function r=explicitCoord24(E,u)
p=E.C.p;q=E.x(19:21);v=cross16(E.x(22:24),q);R=rotation03(E.x(4:6));az=-p.g+q(3)*(u(1)*(q'*R(:,3))-p.m*p.L*(v'*v))/(p.m+p.ml);e=E.rr(3,1:2)'-E.x([15 18]);F=E.C.gain{1};v1=az-E.rr(3,3);j=nativeJet05(v1,e,F);[ub,~,B]=D2base24(E,j);r=[v1-F*e;B*(u(2:4)-ub(2:4))];
end
function u=explicitMap24(E,r)
F=E.C.gain{1};e=E.rr(3,1:2)'-E.x([15 18]);j=nativeJet05(F*e+r(1),e,F);[ub,~,B]=D2base24(E,j);u=ub+[0;B\r(2:4)];
end
function rows=fastMapAudit24(C,lab)
% Compare analytical maps to original generated functions, before closed-loop runs.
% Fail closed on mismatch; no alternate input-map path in the controller.
rows=cell(0,7);p=C.p;[x0,~,rr,~,~]=case07(C,1);F=C.gain{1};F2=C.gain{2};F4=C.gain{3};
for k=1:12
 x=state11(x0,p,p.bodyDeg*(.1+.035*k),p.cableDeg*(.05+.035*k),.03*k,.04*k,.06*k,.07*k,.08*k,(-1)^k);T=p.Tmin+(p.Tmax-p.Tmin)*k/13;u=[T;p.tauMax.*[sin(k);cos(k);sin(2*k)]];E=struct('x',x,'C',C,'rr',rr);
 [Y,psi,w0]=Bbase14(E,T);B=flatTorqueMatrix24(x,T,p);wf=w0;wf([1 2 4])=wf([1 2 4])+B*u(2:4);f=flat(Y,psi,wf,p);bErr=norm(f.u-u,inf);
 q=x(19:21);v=cross16(x(22:24),q);R=rotation03(x(4:6));az=-p.g+q(3)*(T*(q'*R(:,3))-p.m*p.L*(v'*v))/(p.m+p.ml);j=nativeJet05(az-rr(3,3),rr(3,1:2)'-x([15 18]),F);[ua,va,Ba]=D2base24(E,j);[uo,vo,Bo]=fromJet06(x,rr,p,[j.',0],F2,F4,zeros(3,1));be=norm(Ba-Bo,inf)/(1+norm(Bo,inf));de=norm(ua-uo,inf)/(1+norm(uo,inf));ve=norm(va-vo,inf)/(1+norm(vo,inf));ds=Ba*(.1*p.tauMax.*[cos(k);sin(k);cos(2*k)]);uu=fromJet06(x,rr,p,[j.',0],F2,F4,ds);pe=norm(ua+[0;Ba\ds]-uu,inf)/(1+norm(uu,inf));
 assert(all(isfinite([be bErr de ve pe]))&&max([be,bErr/(1+norm(u,inf)),de,ve,pe])<1e-7,'REV025 fast map/source audit mismatch');rows(end+1,:)={lab,k,be,bErr,de,ve,pe};
end
end
function rows=boundaryAudit24(C,lab)
% Independent deterministic offline boundary stress; no input used in the closed-loop controller.
old=rng;cl=onCleanup(@()rng(old));rng(24,'twister');p=C.p;[x0,~,~,~,~]=case07(C,1);rows=cell(0,12);I=(3:5)';S=task10(6);
for k=1:100
 bdeg=p.bodyDeg*rand;cdeg=p.cableDeg*rand;z=4*rand(5,1)-2;x=state11(x0,p,bdeg,cdeg,z(1),z(2),z(3),z(4),z(5),2*(rand>.5)-1);x(18)=4*rand-3;x(7:9)=x(16:18)-p.L*cross16(x(22:24),x(19:21));[B,valid]=groundCertificate23(x,C,I);b0=B(1);bt=NaN;be=NaN;hm=NaN;fine=NaN;bm=NaN;ve=false;pass=false;
 if valid
  x([3 15])=x([3 15])-b0;[bb,valid,~,u]=groundCertificate23(x,C,I);bt=bb(1);E=struct('x',x,'C',C,'obs',[],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);[gg,hh]=rows16(E,S,26,u,8);hm=min(hh);bm=min(inputMargin06(u,p));xx=x;fine=Inf;[h,~]=physicalRows16(xx,C.G16);fine=min(fine,min(h(I)));for j=1:64,xx=stateflow04(xx,u,C.P,C.H/64,1);[h,~]=physicalRows16(xx,C.G16);fine=min(fine,min(h(I)));end;[bb,ve]=groundCertificate23(xx,C,I);be=bb(1);pass=valid&&ve&&all(gg>=-1e-8)&&hm>=-1e-9&&be>=-1e-9&&bm>=-1e-8;
 end
 rows(end+1,:)={lab,k,valid,b0,bt,be,hm,fine,hm-fine,bm,ve,pass};
end
end
function rows=replay24(C,lab)
% Exact rejected REV023 state, reference and previous input; no replay data used online.
x=[1.3730303299495397;-0.24979467350432091;1.9291403615573266;0.056108633822099754;0.48763539895178937;0.20133398735072583;2.715665425325358;-0.98452149088693353;-1.2507180353860012;-1.7467513432992159;-1.3432558140397031;0.12245924707596484;0.16378453175799565;-0.20019437625932113;0.3368889963362568;1.5506618304389379;-0.011521424465803074;-0.33563840263658445;-0.60462289909724987;0.024800148622550793;-0.79612568261252503;0.39866222647548705;0.74038369133975046;-0.27970292934167695];up=[15.454415522818177;-0.75500082165882043;-0.98939393313699553;0.11796981207331635];rr=[0.15000000000000002 1 0 0 0 0 0;-0.20000000000000001 0 0 0 0 0 0;0.33000000000000029 -0.59999999999999998 0 0 0 0 0;0.20000000000000001 0 0 0 0 0 0];I=(3:5)';S=task10(6);E=setup09(C,x,up,rr,[],lab,133,'REV023_D3_TICK3_REPLAY');[B,valid,~,u]=groundCertificate23(x,C,I);assert(valid);[gg,hh]=rows16(E,S,26,u,8);xe=stateflow04(x,u,C.P,C.H,16);be=groundCertificate23(xe,C,I);target=target18(B,C,26);rows=cell(0,16);
for mode=1:6
 err=NaN;try,switch mode,case {1,4},um=u;case 2,um=Bmap14(E,Bcoord14(E,u));case 3,um=Cmap15(E,Ccoord15(E,u));case 5,um=explicitMap24(E,explicitCoord24(E,u));case 6,um=trueMap09(E,residual06(x,u,C.p,C.H,rr,C.gain{:}));end;err=norm(um-u,inf);catch,end
 [d,r,~]=trial09(E,S,26,mode,1);eb=NaN;if isfield(d,'output'),eb=min(d.output.bend);end;rows(end+1,:)={lab,133,3,mode,B(1),target(1),be(1),min(hh),min(inputMargin06(u,C.p)),err,all(gg>=-1e-8)&&all(hh>=-1e-9),r{9},eb,r{17},r{22},r{35}};
end
end


function D=prepareD25(p)
% Fixed tensor interpolation basis; parameter-only. Degree <=3 in T,
% total degree <=2 in torque. Not a fitted surrogate: exact polynomial space.
A=[zeros(3,1),eye(3),-eye(3),[1;1;0],[1;0;1],[0;1;1]];
z=[repelem([-1,-.5,.5,1],10);repmat(A,1,4)];V=basisD25(z);
assert(rcond(V)>1e-5,'D polynomial basis ill-conditioned');
D=struct('z',z,'V',V,'invV',V\eye(40),'cond',cond(V),'center',[(p.Tmax+p.Tmin)/2;zeros(3,1)],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
end
function [V,dV]=basisD25(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));n=zeros(size(t));
L=[o;t;t.^2;t.^3];Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
N=size(z,2);V=reshape(reshape(Q,10,1,N).*reshape(L,1,4,N),40,N);
if nargout>1
 assert(N==1,'D polynomial Jacobian expects one point');dV=zeros(40,4);
 dV(:,1)=reshape(Q*[0,1,2*t,3*t^2],40,1);
 dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];
 for k=1:3,dV(:,k+1)=reshape(dQ(:,k)*L.',40,1);end
end
end
function P=fitD25(E)
D=E.C.D25;U=D.center+D.scale.*D.z;
if isGenerated39(E.C),K=CBF_REV039_D1_RESIDUAL(E.x,U,E.C.p,E.C.H,E.rr,E.C.gain{:});else,K=residual06(E.x,U,E.C.p,E.C.H,E.rr,E.C.gain{:});end;
P=K*D.invV;assert(all(isfinite(P(:))),'D polynomial nonfinite');
end
function [r,J]=evalD25(E,U)
if isGenerated39(E.C),if nargout>1,[r,J]=CBF_REV039_D1_POLY(E,U);else,r=CBF_REV039_D1_POLY(E,U);end;return;end
z=(U-E.center)./E.scale;
if nargout>1,[V,dV]=basisD25(z);r=E.Dpoly25*V;J=E.Dpoly25*dV;else,r=E.Dpoly25*basisD25(z);end
end
function rows=polyAudit25(C,lab)
% Independent off-node source and Jacobian checks. Local inverse probes and
% T=0 rank loss diagnosed, never excluded by artificial thrust floor.
p=C.p;D=C.D25;rows=cell(0,12);[x0,~,rr,~,~]=case07(C,1);
for k=1:16
 x=state11(x0,p,p.bodyDeg*(.1+.04*k),p.cableDeg*(.05+.045*k),.04*k,.03*k,.07*k,.06*k,.09*k,(-1)^k);
 E=struct('x',x,'C',C,'rr',rr,'center',D.center,'scale',D.scale);t=tic;E.Dpoly25=fitD25(E);fitus=1e6*toc(t);
 z=[.8*sin(k+.3);.7*cos(k+.6);.6*sin(2*k+.1);.8*cos(3*k+.2)];u=D.center+D.scale.*z;
 U=[u,D.center+D.scale.*[.63;-.17;.31;-.52],D.center+D.scale.*[-.82;.33;-.22;.14]];
 t=tic;direct=residual06(x,U,p,C.H,rr,C.gain{:});directus=1e6*toc(t);t=tic;r=evalD25(E,U);polyus=1e6*toc(t);
 fe=max(abs(r(:)-direct(:))./(1+abs(direct(:))));[r0,J]=evalD25(E,u);Jd=jacResidual06(x,u,diag(D.scale),p,C.H,rr,C.gain{:});je=max(abs(J(:)-Jd(:))./(1+abs(Jd(:))));
 ref=residualReference16(x,u,p,C.H,rr,C.gain{:});re=norm((ref-r0)./(1+abs(ref)),inf);
 E.trueSeed=u;E.ts=direct(:,1);E.rs=max([sqrt(sum(Jd.^2,2)),abs(E.ts),1e-8*ones(4,1)],[],2);assert(rcond(diag(1./E.rs)*Jd)>1e-12,'D audit sample singular');
 ut=u+D.scale.*[.003;-.002;.001;.002];rt=residual06(x,ut,p,C.H,rr,C.gain{:});[ui,ie]=trueMap09(E,rt);ue=norm((ui-ut)./D.scale,inf);
 [~,J0]=evalD25(E,[0;u(2:4)]);zero=norm(J0(2:3,2:4),inf)/(1+norm(Jd,inf));
 assert(all(isfinite([fe je re ue ie zero]))&&max([fe je re ue ie zero])<1e-7,'REV025 D polynomial/source audit mismatch');
 rows(end+1,:)={lab,k,fe,je,re,ue,ie,zero,fitus,directus,polyus,D.cond};
end
end

function beta2 = Beta2_SuspendedLoadxyDst(obj,in2,in3,in4,in5)
%Beta2_SuspendedLoadxyDst
%    BETA2 = Beta2_SuspendedLoadxyDst(OBJ,IN2,IN3,IN4,IN5)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:01:17

V1 = in4(:,1);
cableL = in5(:,7);
d2Xd3 = in3(:,11);
dstx = in5(:,8);
dsty = in5(:,9);
gravity = in5(:,5);
jx = in5(:,2);
jy = in5(:,3);
jz = in5(:,4);
m = in5(:,1);
mL = in5(:,6);
ol1 = in2(17,:);
ol2 = in2(18,:);
ol3 = in2(19,:);
pT1 = in2(14,:);
pT2 = in2(15,:);
pT3 = in2(16,:);
q0 = in2(1,:);
q1 = in2(2,:);
q2 = in2(3,:);
q3 = in2(4,:);
t2 = V1.*pT1;
t3 = V1.*pT2;
t4 = d2Xd3.*pT1;
t5 = d2Xd3.*pT2;
t6 = dstx.*pT3;
t7 = dsty.*pT3;
t8 = gravity.*pT1;
t9 = gravity.*pT2;
t10 = m+mL;
t11 = ol1.*pT2;
t12 = ol2.*pT1;
t13 = ol1.*pT3;
t14 = ol3.*pT1;
t15 = ol2.*pT3;
t16 = ol3.*pT2;
t17 = q0.^2;
t18 = q1.^2;
t19 = q2.^2;
t20 = q3.^2;
t21 = pT1.*q0.*2.0;
t22 = pT1.*q1.*2.0;
t23 = pT2.*q0.*2.0;
t24 = pT1.*q2.*2.0;
t25 = pT2.*q1.*2.0;
t26 = pT3.*q0.*2.0;
t27 = pT1.*q3.*2.0;
t28 = pT2.*q2.*2.0;
t29 = pT3.*q1.*2.0;
t30 = pT2.*q3.*2.0;
t31 = pT3.*q2.*2.0;
t32 = pT3.*q3.*2.0;
t33 = q0.*q1.*2.0;
t34 = q0.*q2.*2.0;
t35 = q0.*q3.*2.0;
t36 = q1.*q2.*2.0;
t37 = q1.*q3.*2.0;
t38 = q2.*q3.*2.0;
t39 = V1+d2Xd3+gravity;
t40 = 1.0./cableL;
t41 = 1.0./jx;
t42 = 1.0./jy;
t43 = 1.0./jz;
t44 = 1.0./m;
t45 = 1.0./pT3;
t70 = pT2.*q0.*q1.*-2.0;
t46 = t45.^2;
t47 = -t12;
t48 = -t14;
t49 = -t16;
t50 = -t25;
t51 = -t26;
t52 = -t27;
t53 = -t29;
t54 = -t31;
t55 = -t38;
t56 = pT3.*t17;
t57 = pT3.*t18;
t58 = pT3.*t19;
t59 = pT3.*t20;
t60 = q2.*t21;
t62 = q3.*t22;
t63 = q3.*t28;
t64 = -t18;
t65 = -t19;
t66 = -t20;
t67 = dstx.*t45;
t68 = dsty.*t45;
t69 = 1.0./t10;
t78 = t21+t30;
t79 = t22+t28;
t80 = t23+t29;
t81 = t24+t26;
t82 = t22+t32;
t83 = t28+t32;
t84 = t34+t37;
t85 = t35+t36;
t102 = t2+t4+t6+t8;
t103 = t3+t5+t7+t9;
t71 = -t57;
t72 = -t58;
t75 = t11+t47;
t76 = t13+t48;
t77 = t15+t49;
t86 = t21+t54;
t87 = t23+t52;
t88 = t24+t50;
t89 = t25+t51;
t90 = t27+t53;
t91 = t30+t54;
t92 = t33+t55;
t96 = t85.^2;
t97 = pT2.*t84;
t98 = pT3.*t84;
t101 = t32+t79;
t105 = t50+t81;
t106 = t52+t80;
t107 = t54+t78;
t108 = t46.*t102;
t109 = t46.*t103;
t110 = t17+t20+t64+t65;
t111 = t17+t18+t65+t66;
t93 = t75.^2;
t94 = t76.^2;
t95 = t77.^2;
t99 = pT1.*t92;
t100 = pT3.*t92;
t112 = pT1.*t110;
t113 = pT2.*t110;
t114 = t111.^2;
t115 = 1.0./t111;
t124 = -pT1.*(t67-t108);
t125 = -pT2.*(t68-t109);
t140 = t56+t59+t60+t62+t63+t70+t71+t72;
t116 = 1.0./t114;
t117 = t97+t99;
t118 = q0.*t115.*2.0;
t119 = q1.*t115.*2.0;
t120 = q2.*t115.*2.0;
t121 = q3.*t115.*2.0;
t126 = t96+t114;
t127 = t39+t124;
t128 = t39+t125;
t129 = t93+t94+t95;
t130 = t100+t113;
t142 = 1.0./t140;
t131 = q0.*t85.*t116.*2.0;
t132 = q1.*t85.*t116.*2.0;
t133 = q2.*t85.*t116.*2.0;
t134 = q3.*t85.*t116.*2.0;
t138 = 1.0./t126;
t139 = cableL.*m.*pT3.*t69.*t129;
t143 = t142.^2;
t136 = -t131;
t137 = -t132;
t141 = t39+t139;
t144 = t118+t134;
t145 = t119+t133;
t146 = t120+t137;
t147 = t121+t136;
t148 = pT1.*t10.*t39.*t40.*t44.*t46.*t78.*t141.*t142;
t149 = pT1.*t10.*t39.*t40.*t44.*t46.*t79.*t141.*t142;
t150 = pT2.*t10.*t39.*t40.*t44.*t46.*t78.*t141.*t142;
t151 = pT2.*t10.*t39.*t40.*t44.*t46.*t79.*t141.*t142;
t152 = pT1.*t10.*t39.*t40.*t44.*t46.*t87.*t141.*t142;
t153 = pT1.*t10.*t39.*t40.*t44.*t46.*t88.*t141.*t142;
t154 = pT2.*t10.*t39.*t40.*t44.*t46.*t87.*t141.*t142;
t155 = pT2.*t10.*t39.*t40.*t44.*t46.*t88.*t141.*t142;
t158 = -pT2.*t10.*t40.*t44.*t45.*t80.*t141.*t142.*(t67-t108);
t159 = -pT1.*t10.*t40.*t44.*t45.*t81.*t141.*t142.*(t68-t109);
t162 = -pT2.*t10.*t40.*t44.*t45.*t89.*t141.*t142.*(t67-t108);
t164 = -pT2.*t10.*t40.*t44.*t45.*t91.*t141.*t142.*(t67-t108);
t166 = pT1.*t10.*t40.*t44.*t45.*t82.*t141.*t142.*(t68-t109);
t167 = pT1.*t10.*t40.*t44.*t45.*t90.*t141.*t142.*(t68-t109);
t168 = t10.*t40.*t44.*t45.*t81.*t127.*t141.*t142;
t169 = t10.*t40.*t44.*t45.*t82.*t127.*t141.*t142;
t170 = t10.*t40.*t44.*t45.*t80.*t128.*t141.*t142;
t171 = t10.*t40.*t44.*t45.*t83.*t128.*t141.*t142;
t172 = pT1.*t10.*t39.*t40.*t44.*t46.*t101.*t117.*t141.*t143;
t173 = pT2.*t10.*t39.*t40.*t44.*t46.*t101.*t117.*t141.*t143;
t174 = t10.*t40.*t44.*t45.*t86.*t127.*t141.*t142;
t175 = t10.*t40.*t44.*t45.*t90.*t127.*t141.*t142;
t176 = t10.*t40.*t44.*t45.*t89.*t128.*t141.*t142;
t177 = t10.*t40.*t44.*t45.*t91.*t128.*t141.*t142;
t178 = pT1.*t10.*t39.*t40.*t44.*t46.*t105.*t117.*t141.*t143;
t179 = pT1.*t10.*t39.*t40.*t44.*t46.*t106.*t117.*t141.*t143;
t180 = pT2.*t10.*t39.*t40.*t44.*t46.*t105.*t117.*t141.*t143;
t181 = pT1.*t10.*t39.*t40.*t44.*t46.*t107.*t117.*t141.*t143;
t182 = pT2.*t10.*t39.*t40.*t44.*t46.*t106.*t117.*t141.*t143;
t183 = pT2.*t10.*t39.*t40.*t44.*t46.*t107.*t117.*t141.*t143;
t192 = pT1.*t10.*t40.*t44.*t45.*t101.*t141.*t143.*(t68-t109).*(t98-t112);
t193 = pT1.*t10.*t40.*t44.*t45.*t105.*t141.*t143.*(t68-t109).*(t98-t112);
t194 = pT2.*t10.*t40.*t44.*t45.*t101.*t130.*t141.*t143.*(t67-t108);
t195 = pT1.*t10.*t40.*t44.*t45.*t106.*t141.*t143.*(t68-t109).*(t98-t112);
t196 = pT1.*t10.*t40.*t44.*t45.*t107.*t141.*t143.*(t68-t109).*(t98-t112);
t197 = pT2.*t10.*t40.*t44.*t45.*t105.*t130.*t141.*t143.*(t67-t108);
t198 = pT2.*t10.*t40.*t44.*t45.*t106.*t130.*t141.*t143.*(t67-t108);
t200 = t10.*t40.*t44.*t45.*t101.*t128.*t130.*t141.*t143;
t202 = t10.*t40.*t44.*t45.*t105.*t128.*t130.*t141.*t143;
t203 = t10.*t40.*t44.*t45.*t106.*t128.*t130.*t141.*t143;
t204 = t10.*t40.*t44.*t45.*t107.*t128.*t130.*t141.*t143;
t208 = t10.*t40.*t44.*t45.*t101.*t127.*t141.*t143.*(t98-t112);
t210 = t10.*t40.*t44.*t45.*t105.*t127.*t141.*t143.*(t98-t112);
t211 = t10.*t40.*t44.*t45.*t106.*t127.*t141.*t143.*(t98-t112);
t156 = -t151;
t157 = -t152;
t184 = -t176;
t185 = -t177;
t214 = t155+t164+t173+t175+t194+t208;
t216 = t150+t162+t169+t182+t198+t211;
t213 = t157+t159+t171+t181+t196+t204;
t215 = t153+t167+t172+t185+t192+t200;
t217 = t148+t166+t179+t184+t195+t203;
t218 = t156+t158+t174+t180+t197+t210;
mt1 = [-t41.*((q0.*t216)./2.0+(q2.*t214)./2.0+(q1.*t218)./2.0-(q3.*(-t154-t168+t183+pT2.*t10.*t40.*t44.*t45.*t83.*t141.*t142.*(t67-t108)+t10.*t40.*t44.*t45.*t107.*t127.*t141.*t143.*(t98-t112)+pT2.*t10.*t40.*t44.*t45.*t107.*t130.*t141.*t143.*(t67-t108)))./2.0),t41.*(q3.*t213.*(-1.0./2.0)+(q0.*t217)./2.0+(q2.*t215)./2.0+(q1.*(-t149-t170+t178+t193+t202+pT1.*t10.*t40.*t44.*t45.*t86.*t141.*t142.*(t68-t109)))./2.0),t41.*((q0.*t114.*t138.*t146)./2.0-(q2.*t114.*t138.*t144)./2.0-(q1.*t114.*t138.*t147)./2.0+(q3.*t114.*t138.*t145)./2.0)];
mt2 = [t42.*((q1.*t214)./2.0+(q3.*t216)./2.0-(q2.*t218)./2.0+(q0.*(-t154-t168+t183+pT2.*t10.*t40.*t44.*t45.*t83.*t141.*t142.*(t67-t108)+t10.*t40.*t44.*t45.*t107.*t127.*t141.*t143.*(t98-t112)+pT2.*t10.*t40.*t44.*t45.*t107.*t130.*t141.*t143.*(t67-t108)))./2.0),-t42.*((q0.*t213)./2.0+(q1.*t215)./2.0+(q3.*t217)./2.0-(q2.*(-t149-t170+t178+t193+t202+pT1.*t10.*t40.*t44.*t45.*t86.*t141.*t142.*(t68-t109)))./2.0),t42.*((q0.*t114.*t138.*t145)./2.0+(q1.*t114.*t138.*t144)./2.0-(q2.*t114.*t138.*t147)./2.0-(q3.*t114.*t138.*t146)./2.0)];
mt3 = [-t43.*(q0.*t214.*(-1.0./2.0)+(q2.*t216)./2.0+(q3.*t218)./2.0+(q1.*(-t154-t168+t183+pT2.*t10.*t40.*t44.*t45.*t83.*t141.*t142.*(t67-t108)+t10.*t40.*t44.*t45.*t107.*t127.*t141.*t143.*(t98-t112)+pT2.*t10.*t40.*t44.*t45.*t107.*t130.*t141.*t143.*(t67-t108)))./2.0),t43.*((q1.*t213)./2.0-(q0.*t215)./2.0+(q2.*t217)./2.0+(q3.*(-t149-t170+t178+t193+t202+pT1.*t10.*t40.*t44.*t45.*t86.*t141.*t142.*(t68-t109)))./2.0),t43.*((q0.*t114.*t138.*t144)./2.0-(q1.*t114.*t138.*t145)./2.0+(q2.*t114.*t138.*t146)./2.0-(q3.*t114.*t138.*t147)./2.0)];
beta2 = reshape([mt1,mt2,mt3],3,3);
end


function U1 = Uf_SuspendedLoadxyDst(obj,in2,in3,in4,in5)
%Uf_SuspendedLoadxyDst
%    U1 = Uf_SuspendedLoadxyDst(OBJ,IN2,IN3,IN4,IN5)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:01:15

V1 = in4(:,1);
cableL = in5(:,7);
d2Xd3 = in3(:,11);
gravity = in5(:,5);
m = in5(:,1);
mL = in5(:,6);
ol1 = in2(17,:);
ol2 = in2(18,:);
ol3 = in2(19,:);
pT1 = in2(14,:);
pT2 = in2(15,:);
pT3 = in2(16,:);
q0 = in2(1,:);
q1 = in2(2,:);
q2 = in2(3,:);
q3 = in2(4,:);
t2 = m+mL;
U1 = [(t2.*(V1+d2Xd3+gravity+(cableL.*m.*pT3.*((ol1.*pT2-ol2.*pT1).^2+(ol1.*pT3-ol3.*pT1).^2+(ol2.*pT3-ol3.*pT2).^2))./t2))./(pT3.*(pT3.*q0.^2-pT3.*q1.^2-pT3.*q2.^2+pT3.*q3.^2+pT1.*q0.*q2.*2.0-pT2.*q0.*q1.*2.0+pT1.*q1.*q3.*2.0+pT2.*q2.*q3.*2.0));0.0;0.0;0.0];
end


function v2_alpha2 = V2_alpha2_SuspendedLoadxyDst(obj,in2,in3,in4,in5,in6)
%V2_alpha2_SuspendedLoadxyDst
%    V2_ALPHA2 = V2_alpha2_SuspendedLoadxyDst(OBJ,IN2,IN3,IN4,IN5,IN6)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:02:46
V1 = in4(:,1);
V2 = in5(1,:);
V3 = in5(2,:);
V4 = in5(3,:);
cableL = in6(:,7);
d2V1 = in4(:,3);
d3V1 = in4(:,4);
d4V1 = in4(:,5);
d2Xd3 = in3(:,11);
d2Xd4 = in3(:,12);
d3Xd3 = in3(:,15);
d4Xd3 = in3(:,19);
d5Xd3 = in3(:,23);
d6Xd1 = in3(:,25);
d6Xd2 = in3(:,26);
d6Xd3 = in3(:,27);
dV1 = in4(:,2);
dstx = in6(:,8);
dsty = in6(:,9);
gravity = in6(:,5);
jx = in6(:,2);
jy = in6(:,3);
jz = in6(:,4);
m = in6(:,1);
mL = in6(:,6);
o1 = in2(5,:);
o2 = in2(6,:);
o3 = in2(7,:);
ol1 = in2(17,:);
ol2 = in2(18,:);
ol3 = in2(19,:);
pT1 = in2(14,:);
pT2 = in2(15,:);
pT3 = in2(16,:);
q0 = in2(1,:);
q1 = in2(2,:);
q2 = in2(3,:);
q3 = in2(4,:);
t2 = V1.*pT1;
t3 = V1.*pT2;
t4 = d2V1+d4Xd3;
t5 = d3V1+d5Xd3;
t6 = d3Xd3+dV1;
t7 = d2V1.*pT1;
t8 = d2V1.*pT2;
t9 = d3V1.*pT1;
t10 = d3V1.*pT2;
t11 = d2Xd3.*pT1;
t12 = d2Xd3.*pT2;
t13 = d3Xd3.*pT1;
t14 = d3Xd3.*pT2;
t15 = d4Xd3.*pT1;
t16 = d4Xd3.*pT2;
t17 = d5Xd3.*pT1;
t18 = d5Xd3.*pT2;
t19 = dV1.*pT1;
t20 = dV1.*pT2;
t21 = dstx.*pT3;
t22 = dsty.*pT3;
t23 = gravity.*pT1;
t24 = gravity.*pT2;
t25 = m+mL;
t26 = ol1.*pT2;
t27 = ol2.*pT1;
t28 = ol1.*pT3;
t29 = ol3.*pT1;
t30 = ol2.*pT3;
t31 = ol3.*pT2;
t32 = ol1.^2;
t33 = ol2.^2;
t34 = ol3.^2;
t35 = pT1.^2;
t36 = pT2.^2;
t37 = pT3.^2;
t38 = q0.^2;
t39 = q1.^2;
t40 = q2.^2;
t41 = q3.^2;
t42 = ol1.*pT1.*2.0;
t46 = ol2.*pT2.*2.0;
t54 = ol3.*pT3.*2.0;
t57 = pT1.*q0.*2.0;
t58 = pT1.*q1.*2.0;
t59 = pT2.*q0.*2.0;
t60 = pT1.*q2.*2.0;
t61 = pT2.*q1.*2.0;
t62 = pT3.*q0.*2.0;
t63 = pT1.*q3.*2.0;
t64 = pT2.*q2.*2.0;
t65 = pT3.*q1.*2.0;
t66 = pT2.*q3.*2.0;
t67 = pT3.*q2.*2.0;
t68 = pT3.*q3.*2.0;
t69 = q0.*q1.*2.0;
t70 = q0.*q2.*2.0;
t71 = q0.*q3.*2.0;
t72 = q1.*q2.*2.0;
t73 = q1.*q3.*2.0;
t74 = q2.*q3.*2.0;
t75 = V1+d2Xd3+gravity;
t76 = jx.*o1.*o2;
t77 = jx.*o1.*o3;
t78 = jy.*o1.*o2;
t79 = jy.*o2.*o3;
t80 = jz.*o1.*o3;
t81 = jz.*o2.*o3;
t82 = 1.0./cableL;
t85 = 1.0./jx;
t86 = 1.0./jy;
t87 = 1.0./jz;
t88 = 1.0./m;
t89 = 1.0./pT3;
t127 = (o1.*q0)./2.0;
t128 = (o1.*q1)./2.0;
t129 = (o2.*q0)./2.0;
t130 = (o1.*q2)./2.0;
t131 = (o2.*q1)./2.0;
t132 = (o3.*q0)./2.0;
t133 = (o1.*q3)./2.0;
t134 = (o2.*q2)./2.0;
t135 = (o3.*q1)./2.0;
t136 = (o2.*q3)./2.0;
t137 = (o3.*q2)./2.0;
t138 = (o3.*q3)./2.0;
t145 = pT2.*q0.*q1.*-2.0;
t43 = t26.*2.0;
t44 = t27.*2.0;
t45 = t28.*2.0;
t47 = t29.*2.0;
t48 = t26.*4.0;
t49 = t27.*4.0;
t50 = t30.*2.0;
t51 = t31.*2.0;
t52 = t28.*4.0;
t53 = t29.*4.0;
t55 = t30.*4.0;
t56 = t31.*4.0;
t90 = 1.0./t37;
t91 = t89.^3;
t93 = t89.^5;
t94 = t32.*2.0;
t95 = t33.*2.0;
t96 = t34.*2.0;
t97 = t35.*2.0;
t98 = t36.*2.0;
t99 = t37.*2.0;
t100 = -t27;
t102 = -t29;
t104 = -t31;
t109 = -t61;
t110 = -t62;
t111 = -t63;
t112 = -t65;
t113 = -t67;
t114 = -t74;
t115 = t6.^2;
t116 = pT3.*t38;
t117 = pT3.*t39;
t118 = pT3.*t40;
t119 = pT3.*t41;
t120 = q2.*t57;
t122 = q3.*t58;
t123 = q3.*t64;
t124 = -t39;
t125 = -t40;
t126 = -t41;
t139 = dstx.*t89;
t140 = dsty.*t89;
t141 = 1.0./t25;
t142 = -t78;
t143 = -t80;
t144 = -t81;
t146 = -t130;
t147 = -t135;
t148 = -t136;
t155 = t7+t15;
t156 = t8+t16;
t157 = t9+t17;
t158 = t10+t18;
t159 = t13+t19;
t160 = t14+t20;
t161 = t4.*t89;
t163 = t5.*t89;
t164 = t6.*t89;
t191 = t42+t46;
t193 = t42+t54;
t194 = t46+t54;
t195 = t57+t66;
t196 = t58+t64;
t197 = t59+t65;
t198 = t60+t62;
t199 = t58+t68;
t200 = t64+t68;
t201 = t70+t73;
t202 = t71+t72;
t203 = ol1.*t75.*t89;
t204 = ol2.*t75.*t89;
t205 = ol3.*t75.*t89;
t207 = pT1.*t75.*t89;
t209 = pT2.*t75.*t89;
t309 = t2+t11+t21+t23;
t310 = t3+t12+t22+t24;
t415 = t128+t134+t138;
t92 = t90.^2;
t103 = -t47;
t105 = -t49;
t107 = -t53;
t108 = -t56;
t149 = dstx.*t90.*2.0;
t150 = dsty.*t90.*2.0;
t151 = dstx.*t91.*6.0;
t152 = dsty.*t91.*6.0;
t153 = -t117;
t154 = -t118;
t162 = t4.*t90;
t165 = t6.*t90;
t166 = -t139;
t167 = -t140;
t172 = t164.*2.0;
t173 = t6.*t91.*2.0;
t174 = ol1.*t161;
t175 = ol2.*t161;
t176 = ol3.*t161;
t177 = ol1.*t164;
t179 = ol2.*t164;
t181 = ol3.*t164;
t183 = pT1.*t161;
t184 = pT2.*t161;
t185 = pT1.*t164;
t187 = pT2.*t164;
t189 = t26+t100;
t190 = t28+t102;
t192 = t30+t104;
t206 = ol3.*t75.*t90;
t208 = pT1.*t75.*t90;
t210 = pT2.*t75.*t90;
t211 = -t161;
t213 = -t164;
t225 = t57+t113;
t226 = t59+t111;
t227 = t60+t109;
t228 = t61+t110;
t229 = t63+t112;
t230 = t66+t113;
t231 = t69+t114;
t232 = ol1.*t75.*t90.*2.0;
t233 = ol2.*t75.*t90.*2.0;
t234 = t205.*2.0;
t235 = ol3.*t75.*t91.*2.0;
t236 = pT1.*t75.*t91.*2.0;
t237 = pT2.*t75.*t91.*2.0;
t241 = t201.^2;
t242 = t202.^2;
t243 = ol1.*ol2.*t75.*t90;
t246 = t29.*t75.*t90;
t247 = t31.*t75.*t90;
t249 = t76+t142;
t250 = t77+t143;
t251 = t79+t144;
t252 = pT2.*t201;
t253 = pT3.*t201;
t254 = t94+t95;
t255 = t94+t96;
t256 = t95+t96;
t257 = t97+t98;
t258 = t97+t99;
t259 = t98+t99;
t269 = -t203;
t270 = -t204;
t272 = -t205;
t274 = t32.*t75.*t90;
t275 = t33.*t75.*t90;
t279 = t43.*t75.*t90;
t296 = q0.*t202.*4.0;
t297 = q1.*t202.*4.0;
t298 = q2.*t202.*4.0;
t299 = q3.*t202.*4.0;
t300 = t90.*t155;
t301 = t90.*t156;
t302 = t90.*t157;
t303 = t90.*t158;
t304 = t90.*t159;
t305 = t90.*t160;
t306 = cableL.*m.*ol3.*t45.*t141;
t308 = t68+t196;
t329 = t75.*t90.*t97;
t330 = t75.*t90.*t98;
t341 = t91.*t155.*2.0;
t342 = t91.*t156.*2.0;
t344 = t91.*t159.*2.0;
t346 = t91.*t160.*2.0;
t347 = cableL.*m.*ol3.*t30.*t141.*-2.0;
t348 = t109+t198;
t349 = t111+t197;
t350 = t113+t195;
t373 = ol1.*t91.*t160.*-2.0;
t377 = pT1.*t91.*t159.*-2.0;
t379 = pT2.*t91.*t159.*-2.0;
t380 = pT1.*t91.*t160.*-2.0;
t381 = pT2.*t91.*t160.*-2.0;
t399 = t90.*t309;
t400 = t90.*t310;
t414 = cableL.*m.*pT3.*t141.*t191;
t423 = t91.*t309.*2.0;
t424 = t91.*t310.*2.0;
t427 = t38+t41+t124+t125;
t428 = t38+t39+t125+t126;
t448 = -cableL.*m.*pT3.*t141.*(t47-t52);
t450 = t131+t132+t146;
t451 = t129+t133+t147;
t452 = t127+t137+t148;
t495 = cableL.*m.*pT3.*t141.*(t51-t55);
t168 = -t149;
t169 = -t150;
t178 = ol1.*t165;
t180 = ol2.*t165;
t182 = ol3.*t165;
t186 = pT1.*t165;
t188 = pT2.*t165;
t212 = -t162;
t214 = -t172;
t215 = -t165;
t216 = -t173;
t219 = t43+t105;
t221 = t45+t107;
t223 = t50+t108;
t238 = t189.^2;
t239 = t190.^2;
t240 = t192.^2;
t244 = ol1.*t208;
t245 = ol2.*t210;
t248 = pT2.*t208;
t263 = -t181;
t266 = -t185;
t273 = t231.^2;
t276 = ol1.*t206.*2.0;
t277 = ol2.*t206.*2.0;
t282 = ol1.*t189.*2.0;
t283 = ol2.*t189.*2.0;
t284 = ol1.*t190.*2.0;
t285 = ol3.*t190.*2.0;
t286 = ol2.*t192.*2.0;
t287 = ol3.*t192.*2.0;
t288 = pT1.*t189.*2.0;
t289 = pT2.*t189.*2.0;
t290 = pT1.*t190.*2.0;
t291 = pT3.*t190.*2.0;
t292 = pT2.*t192.*2.0;
t293 = pT3.*t192.*2.0;
t294 = pT1.*t231;
t295 = pT3.*t231;
t311 = ol1.*t300;
t312 = ol2.*t300;
t313 = ol1.*t301;
t314 = ol2.*t301;
t315 = ol1.*t304;
t316 = ol2.*t304;
t317 = ol1.*t305;
t318 = ol2.*t305;
t319 = pT1.*t300;
t320 = pT2.*t300;
t321 = pT1.*t301;
t322 = pT2.*t301;
t323 = pT1.*t304;
t324 = pT2.*t304;
t325 = pT1.*t305;
t326 = pT2.*t305;
t331 = -t243;
t343 = t304.*2.0;
t345 = t305.*2.0;
t351 = ol1.*t344;
t352 = ol2.*t344;
t353 = ol1.*t346;
t354 = ol2.*t346;
t355 = pT1.*t344;
t356 = pT2.*t344;
t357 = pT1.*t346;
t358 = pT2.*t346;
t359 = t274.*-2.0;
t360 = -t275;
t382 = t308.^2;
t383 = t348.^2;
t384 = t349.^2;
t385 = t350.^2;
t388 = t162.*t189;
t391 = t165.*t189;
t394 = t164.*t192;
t396 = t173.*t189;
t401 = t75.*t90.*t189;
t402 = t75.*t89.*t190;
t403 = t75.*t90.*t190;
t404 = t75.*t89.*t192;
t405 = t75.*t90.*t192;
t419 = t190.*t213;
t421 = t6.*t91.*t189.*-2.0;
t422 = t6.*t91.*t190.*-2.0;
t425 = t92.*t309.*6.0;
t426 = t92.*t310.*6.0;
t430 = t75.*t91.*t189.*2.0;
t433 = t75.*t91.*t190.*2.0;
t436 = t75.*t91.*t192.*2.0;
t437 = t75.*t92.*t189.*6.0;
t444 = t189.*t208;
t445 = t189.*t210;
t446 = t190.*t208;
t447 = t192.*t210;
t465 = t190.*t232;
t469 = ol1.*t75.*t91.*t190.*4.0;
t471 = t192.*t233;
t473 = ol2.*t75.*t91.*t192.*4.0;
t474 = t189.*t236;
t475 = t189.*t237;
t477 = t192.*t237;
t478 = pT1.*t427;
t479 = pT2.*t427;
t480 = t427.^2;
t481 = t428.^2;
t482 = t190.*t304;
t483 = t192.*t305;
t484 = cableL.*m.*pT3.*t141.*t254;
t492 = pT2.*t75.*t91.*t189.*-2.0;
t498 = q0.*t428.*4.0;
t499 = q1.*t428.*4.0;
t500 = q2.*t428.*4.0;
t501 = q3.*t428.*4.0;
t502 = 1.0./t428;
t505 = t189.*t341;
t507 = t189.*t344;
t509 = t92.*t159.*t189.*6.0;
t510 = t92.*t160.*t189.*6.0;
t518 = t91.*t156.*t189.*-2.0;
t520 = t91.*t160.*t189.*-2.0;
t524 = t189.*t377;
t553 = t166+t399;
t554 = t167+t400;
t568 = -ol1.*(t139-t399);
t570 = -ol3.*(t139-t399);
t571 = -ol1.*(t140-t400);
t572 = -ol2.*(t140-t400);
t573 = -ol3.*(t140-t400);
t574 = -pT1.*(t139-t399);
t575 = -pT2.*(t140-t400);
t576 = ol1.*(t139-t399).*-2.0;
t577 = -ol1.*(t149-t423);
t580 = -ol1.*(t150-t424);
t581 = -ol2.*(t150-t424);
t587 = ol1.*(t140-t400);
t588 = pT1.*(t139-t399);
t589 = pT2.*(t140-t400);
t592 = -t27.*(t149-t423);
t596 = -t27.*(t150-t424);
t601 = pT1.*pT2.*(t150-t424).*-2.0;
t649 = -t189.*(t150-t424);
t650 = -t192.*(t150-t424);
t662 = t192.*(t140-t400);
t680 = pT1.*t189.*(t149-t423);
t723 = t116+t119+t120+t122+t123+t145+t153+t154;
t217 = t178.*2.0;
t218 = t180.*2.0;
t262 = -t180;
t267 = -t186;
t268 = -t188;
t278 = t244.*3.0;
t281 = t245.*3.0;
t336 = -t287;
t337 = -t293;
t367 = -t313;
t369 = -t317;
t371 = -t318;
t375 = -t324;
t376 = -t325;
t386 = t6+t323;
t387 = t6+t326;
t406 = t178.*t190;
t407 = t180.*t190;
t408 = t178.*t192;
t409 = t180.*t192;
t410 = t186.*t189;
t416 = t189.*t212;
t417 = t190.*t212;
t418 = t189.*t215;
t420 = t190.*t215;
t429 = t401.*2.0;
t431 = t403.*2.0;
t432 = t403.*3.0;
t434 = t405.*2.0;
t435 = t405.*3.0;
t440 = ol1.*t403;
t441 = ol2.*t403;
t442 = ol1.*t405;
t443 = ol2.*t405;
t453 = -t401;
t456 = -t403;
t457 = -t430;
t458 = -t404;
t459 = -t405;
t462 = -t437;
t464 = t75.*t91.*t282;
t466 = t75.*t91.*t283;
t467 = t75.*t91.*t284;
v2_alpha2 = ft_1({V2,V3,V4,cableL,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,m,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t103,t115,t139,t140,t141,t149,t150,t151,t152,t155,t156,t159,t160,t161,t162,t163,t164,t165,t168,t169,t172,t173,t174,t175,t176,t177,t178,t179,t181,t182,t183,t184,t185,t186,t187,t188,t189,t190,t191,t192,t193,t194,t195,t196,t197,t198,t199,t200,t201,t202,t203,t204,t205,t206,t207,t208,t209,t210,t211,t212,t213,t214,t215,t216,t217,t218,t219,t221,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t234,t235,t236,t237,t238,t239,t240,t241,t242,t243,t244,t245,t246,t247,t248,t249,t25,t250,t251,t252,t253,t255,t256,t257,t258,t259,t26,t262,t263,t266,t267,t268,t269,t27,t270,t272,t273,t274,t275,t276,t277,t278,t279,t281,t282,t283,t284,t285,t286,t288,t289,t29,t290,t291,t292,t294,t295,t296,t297,t298,t299,t300,t301,t302,t303,t304,t305,t306,t308,t309,t31,t310,t311,t312,t313,t314,t315,t316,t317,t318,t319,t320,t321,t322,t324,t325,t329,t330,t331,t336,t337,t341,t342,t343,t344,t345,t346,t347,t348,t349,t35,t350,t351,t352,t353,t354,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t375,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t391,t394,t396,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t414,t415,t416,t417,t418,t419,t420,t421,t422,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t44,t440,t441,t442,t443,t444,t445,t446,t447,t448,t450,t451,t452,t453,t456,t457,t458,t459,t462,t464,t465,t466,t467,t469,t47,t471,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t484,t492,t495,t498,t499,t500,t501,t502,t505,t507,t509,t51,t510,t518,t52,t520,t524,t55,t553,t554,t568,t57,t570,t571,t572,t573,t574,t575,t576,t577,t58,t580,t581,t587,t588,t589,t59,t592,t596,t6,t60,t601,t61,t63,t64,t649,t650,t66,t662,t680,t723,t75,t82,t85,t86,t87,t88,t89,t90,t91,t92,t93,t97,t98});
end

function v2_alpha2 = ft_1(ct)
[V2,V3,V4,cableL,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,m,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t103,t115,t139,t140,t141,t149,t150,t151,t152,t155,t156,t159,t160,t161,t162,t163,t164,t165,t168,t169,t172,t173,t174,t175,t176,t177,t178,t179,t181,t182,t183,t184,t185,t186,t187,t188,t189,t190,t191,t192,t193,t194,t195,t196,t197,t198,t199,t200,t201,t202,t203,t204,t205,t206,t207,t208,t209,t210,t211,t212,t213,t214,t215,t216,t217,t218,t219,t221,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t234,t235,t236,t237,t238,t239,t240,t241,t242,t243,t244,t245,t246,t247,t248,t249,t25,t250,t251,t252,t253,t255,t256,t257,t258,t259,t26,t262,t263,t266,t267,t268,t269,t27,t270,t272,t273,t274,t275,t276,t277,t278,t279,t281,t282,t283,t284,t285,t286,t288,t289,t29,t290,t291,t292,t294,t295,t296,t297,t298,t299,t300,t301,t302,t303,t304,t305,t306,t308,t309,t31,t310,t311,t312,t313,t314,t315,t316,t317,t318,t319,t320,t321,t322,t324,t325,t329,t330,t331,t336,t337,t341,t342,t343,t344,t345,t346,t347,t348,t349,t35,t350,t351,t352,t353,t354,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t375,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t391,t394,t396,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t414,t415,t416,t417,t418,t419,t420,t421,t422,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t44,t440,t441,t442,t443,t444,t445,t446,t447,t448,t450,t451,t452,t453,t456,t457,t458,t459,t462,t464,t465,t466,t467,t469,t47,t471,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t484,t492,t495,t498,t499,t500,t501,t502,t505,t507,t509,t51,t510,t518,t52,t520,t524,t55,t553,t554,t568,t57,t570,t571,t572,t573,t574,t575,t576,t577,t58,t580,t581,t587,t588,t589,t59,t592,t596,t6,t60,t601,t61,t63,t64,t649,t650,t66,t662,t680,t723,t75,t82,t85,t86,t87,t88,t89,t90,t91,t92,t93,t97,t98] = ct{:};
t470 = ol1.*t436;
t472 = t75.*t91.*t286;
t496 = t186+t304;
t497 = t188+t305;
t503 = 1.0./t481;
t504 = t502.^3;
t512 = t91.*t159.*t289;
t514 = t91.*t160.*t289;
t515 = t181+t315;
t516 = t181+t318;
t522 = -t510;
t523 = t502.*2.0;
t525 = t182+t351;
t526 = t182+t354;
t527 = t252+t294;
t540 = t283+t285;
t541 = t284+t286;
t542 = t289+t291;
t543 = t290+t292;
t562 = t168+t423;
t563 = t169+t424;
t582 = -ol1.*(t151-t425);
t585 = -ol2.*(t152-t426);
t594 = pT1.*t580;
t597 = pT2.*t581;
t603 = t242+t481;
t605 = t75+t574;
t606 = t75+t575;
t607 = t238+t239+t240;
t608 = t295+t479;
t621 = t299+t498;
t622 = t298+t499;
t640 = t208+t553;
t641 = t210+t554;
t652 = -t189.*(t152-t426);
t666 = pT1.*t649;
t673 = t205+t568;
t674 = t205+t572;
t677 = t211+t317+t391;
t678 = t206+t577;
t679 = t206+t581;
t681 = t162+t352+t421;
t700 = t212+t353+t396;
t728 = 1.0./t723;
t751 = t213+t401+t571;
t754 = -ol2.*(t213+t401+ol2.*(t139-t399));
t755 = -ol3.*(t213+t401+ol2.*(t139-t399));
t759 = -pT3.*(t213+t401+ol2.*(t139-t399));
t768 = -ol3.*(t215+t430+ol2.*(t149-t423));
t769 = -pT1.*(t215+t430+ol2.*(t149-t423));
t770 = -pT2.*(t215+t430+ol2.*(t149-t423));
t771 = -pT3.*(t215+t430+ol2.*(t149-t423));
t776 = ol2.*(t215+t430+ol2.*(t149-t423)).*-2.0;
t789 = -ol1.*(t179-t300+t507+t192.*t215);
t791 = -ol2.*(t179-t300+t507+t192.*t215);
t793 = -pT1.*(t179-t300+t507+t192.*t215);
t840 = -ol1.*(t232+t346-t433+t189.*(t152-t426));
t845 = -pT2.*(t232+t346-t433+t189.*(t152-t426));
t848 = ol1.*(t270+t304+t405+t189.*(t149-t423));
t849 = pT1.*(t270+t304+t405+t189.*(t149-t423));
t915 = -t189.*(t232+t346-t433+t189.*(t152-t426));
t264 = -t218;
t438 = t190.*t217;
t439 = t192.*t218;
t455 = -t429;
t463 = t189.*t268;
t528 = ol1.*t515;
t529 = ol3.*t515;
t530 = ol2.*t516;
t531 = ol3.*t516;
t532 = pT1.*t515;
t533 = pT3.*t515;
t534 = pT2.*t516;
t535 = pT3.*t516;
t536 = q0.*t523;
t537 = q1.*t523;
t538 = q2.*t523;
t539 = q3.*t523;
t544 = q0.*q1.*t503.*4.0;
t545 = q0.*q2.*t503.*4.0;
t546 = q1.*q3.*t503.*4.0;
t547 = q2.*q3.*t503.*4.0;
t548 = t282+t336;
t549 = t288+t337;
t551 = q0.*q3.*t503.*8.0;
t552 = q1.*q2.*t503.*8.0;
t558 = t38.*t503.*4.0;
t559 = t39.*t503.*4.0;
t560 = t40.*t503.*4.0;
t561 = t41.*t503.*4.0;
t598 = t192.*t496;
t599 = t190.*t497;
t602 = t202.*t503.*2.0;
t613 = cableL.*m.*t141.*t540;
t614 = cableL.*m.*t141.*t542;
t615 = cableL.*m.*t141.*t543;
t616 = t189.*t525;
t617 = t190.*t525;
t618 = t189.*t526;
t619 = t192.*t526;
t623 = q0.*t202.*t503.*-2.0;
t624 = q1.*t202.*t503.*-2.0;
t626 = cableL.*m.*t141.*t541.*2.0;
t628 = cableL.*m.*pT3.*t141.*t541;
t631 = 1.0./t603;
t634 = q0.*q1.*t202.*t504.*8.0;
t635 = q0.*q2.*t202.*t504.*8.0;
t636 = q0.*q3.*t202.*t504.*8.0;
t637 = q1.*q2.*t202.*t504.*8.0;
t638 = q1.*q3.*t202.*t504.*8.0;
t639 = q2.*q3.*t202.*t504.*8.0;
t653 = ol2.*t640;
t654 = ol3.*t640;
t655 = ol1.*t641;
t656 = ol3.*t641;
t657 = pT2.*t640;
t658 = pT1.*t641;
t659 = t236+t562;
t660 = t237+t563;
t671 = pT2.*t652;
t676 = t161+t316+t418;
t682 = ol1.*t673;
t683 = ol3.*t673;
t684 = ol2.*t674;
t685 = ol3.*t674;
t686 = pT1.*t673;
t687 = pT3.*t673;
t688 = pT2.*t674;
t689 = pT3.*t674;
t690 = t235+t582;
t691 = t235+t585;
t692 = ol1.*t677;
t695 = ol3.*t677;
t696 = pT1.*t677;
t699 = pT3.*t677;
t701 = ol2.*t678;
t702 = ol3.*t678;
t703 = ol1.*t679;
t704 = ol3.*t679;
t705 = pT1.*t678;
t706 = pT2.*t678;
t707 = pT3.*t678;
t708 = pT1.*t679;
t709 = pT2.*t679;
t710 = pT3.*t679;
t711 = cableL.*m.*t141.*t607;
t714 = ol1.*t678.*2.0;
t717 = ol2.*t679.*2.0;
t724 = t192.*t640;
t725 = t190.*t641;
t729 = t728.^2;
t730 = t728.^3;
t735 = t189.*t678;
t736 = t190.*t678;
t737 = t189.*t679;
t738 = t192.*t679;
t739 = t189.*t681;
t740 = t192.*t681;
t743 = t189.*t700;
t744 = t190.*t700;
t757 = -ol3.*(t164+t453+t587);
t760 = -pT1.*(t164+t453+t587);
t775 = ol1.*(t164+t453+t587);
t777 = -ol2.*(t165+t457+ol1.*(t150-t424));
t779 = -pT1.*(t165+t457+ol1.*(t150-t424));
t781 = -pT3.*(t165+t457+ol1.*(t150-t424));
t783 = ol1.*(t165+t457+ol1.*(t150-t424)).*-2.0;
t786 = t177+t301+t420+t520;
t788 = t217+t342+t422+t522;
t800 = -t189.*(t165+t457+ol1.*(t150-t424));
t801 = -t190.*(t165+t457+ol1.*(t150-t424));
t803 = -t189.*(t173+t462+ol1.*(t152-t426));
t804 = -t189.*(t218-t341+t509-t6.*t91.*t192.*2.0);
t808 = pT1.*pT2.*t75.*t527.*t728.*2.0;
t809 = t75.*t97.*t527.*t728;
t812 = t25.*t75.*t82.*t88.*t186.*t195.*t728;
t813 = t25.*t75.*t82.*t88.*t186.*t196.*t728;
t814 = t25.*t75.*t82.*t88.*t188.*t195.*t728;
t816 = t25.*t75.*t82.*t88.*t186.*t201.*t728;
t817 = t25.*t75.*t82.*t88.*t188.*t201.*t728;
t822 = t25.*t75.*t82.*t88.*t186.*t227.*t728;
t823 = t25.*t75.*t82.*t88.*t188.*t226.*t728;
t824 = t25.*t75.*t82.*t88.*t188.*t227.*t728;
t826 = t25.*t75.*t82.*t88.*t188.*t231.*t728;
t831 = -ol1.*(t203+t305+t456+t189.*(t150-t424));
t832 = -ol2.*(t203+t305+t456+t189.*(t150-t424));
t835 = -pT1.*(t203+t305+t456+t189.*(t150-t424));
t837 = t25.*t75.*t82.*t88.*t231.*t268.*t728;
t846 = t44.*t203.*t527.*t728;
t847 = t43.*t204.*t527.*t728;
t851 = t97.*t209.*t527.*t728;
t858 = t193.*t207.*t527.*t728;
t859 = t193.*t209.*t527.*t728;
t860 = t194.*t207.*t527.*t728;
t861 = t194.*t209.*t527.*t728;
t862 = t195.*t207.*t540.*t728;
t863 = t196.*t207.*t540.*t728;
t864 = t195.*t209.*t540.*t728;
t865 = t196.*t209.*t540.*t728;
t866 = t201.*t207.*t540.*t728;
t867 = t201.*t209.*t540.*t728;
t868 = t195.*t207.*t542.*t728;
t869 = t196.*t207.*t542.*t728;
t870 = t195.*t209.*t542.*t728;
t871 = t196.*t209.*t542.*t728;
t872 = t195.*t207.*t543.*t728;
t873 = t196.*t207.*t543.*t728;
t874 = t195.*t209.*t543.*t728;
t875 = t196.*t209.*t543.*t728;
t876 = t201.*t207.*t542.*t728;
t877 = t201.*t209.*t542.*t728;
t878 = t201.*t207.*t543.*t728;
t879 = t201.*t209.*t543.*t728;
t880 = t207.*t219.*t527.*t728;
t882 = t209.*t219.*t527.*t728;
t883 = -t209.*t527.*t728.*(t44-t48);
t884 = t207.*t221.*t527.*t728;
t885 = t209.*t221.*t527.*t728;
t886 = t207.*t223.*t527.*t728;
t887 = t209.*t223.*t527.*t728;
t888 = t207.*t226.*t540.*t728;
t889 = t207.*t227.*t540.*t728;
t892 = t209.*t226.*t540.*t728;
t893 = t209.*t227.*t540.*t728;
t896 = t207.*t226.*t542.*t728;
t897 = t207.*t227.*t542.*t728;
t900 = t209.*t226.*t542.*t728;
t901 = t209.*t227.*t542.*t728;
t902 = t207.*t226.*t543.*t728;
t903 = t207.*t227.*t543.*t728;
t906 = t209.*t226.*t543.*t728;
t907 = t209.*t227.*t543.*t728;
t908 = t207.*t231.*t542.*t728;
t910 = t209.*t231.*t542.*t728;
t911 = t207.*t231.*t543.*t728;
t913 = t209.*t231.*t543.*t728;
t939 = t25.*t75.*t82.*t88.*t165.*t527.*t728;
t951 = pT1.*t25.*t75.*t82.*t88.*t173.*t527.*t728;
t952 = pT2.*t25.*t75.*t82.*t88.*t173.*t527.*t728;
t953 = -t25.*t82.*t88.*t187.*t197.*t728.*(t139-t399);
t954 = t25.*t82.*t88.*t198.*t266.*t728.*(t140-t400);
t955 = -t25.*t82.*t88.*t187.*t200.*t728.*(t139-t399);
t957 = t25.*t82.*t88.*t201.*t266.*t728.*(t140-t400);
t960 = -t25.*t82.*t88.*t187.*t228.*t728.*(t139-t399);
t961 = t25.*t82.*t88.*t225.*t266.*t728.*(t140-t400);
t962 = -t25.*t82.*t88.*t187.*t230.*t728.*(t139-t399);
t964 = -t25.*t82.*t88.*t187.*t231.*t728.*(t139-t399);
t965 = t75.*t89.*t527.*t540.*t728;
t966 = t75.*t89.*t527.*t542.*t728;
t967 = t75.*t89.*t527.*t543.*t728;
t968 = t185.*t527.*t540.*t728;
t969 = t187.*t527.*t540.*t728;
t970 = t185.*t527.*t542.*t728;
t971 = t187.*t527.*t542.*t728;
t972 = t185.*t527.*t543.*t728;
t973 = t187.*t527.*t543.*t728;
t974 = pT2.*t6.*t25.*t75.*t82.*t88.*t91.*t608.*t728;
t983 = -pT1.*t6.*t25.*t75.*t82.*t88.*t91.*t728.*(t253-t478);
t984 = t207.*t527.*t540.*t728;
t985 = t209.*t527.*t540.*t728;
t986 = t207.*t527.*t542.*t728;
t987 = t209.*t527.*t542.*t728;
t988 = t207.*t527.*t543.*t728;
t989 = t209.*t527.*t543.*t728;
t990 = t25.*t82.*t88.*t185.*t229.*t728.*(t140-t400);
t1001 = t25.*t82.*t88.*t164.*t198.*t605.*t728;
t1002 = t25.*t82.*t88.*t164.*t199.*t605.*t728;
t1003 = t25.*t82.*t88.*t164.*t197.*t606.*t728;
t1004 = t25.*t82.*t88.*t164.*t200.*t606.*t728;
t1011 = t25.*t82.*t88.*t164.*t225.*t605.*t728;
t1012 = t25.*t82.*t88.*t164.*t229.*t605.*t728;
t1023 = -pT1.*t198.*t540.*t728.*(t140-t400);
t1027 = -pT2.*t197.*t542.*t728.*(t139-t399);
t1028 = -pT2.*t197.*t543.*t728.*(t139-t399);
t1029 = -pT1.*t198.*t542.*t728.*(t140-t400);
t1032 = -pT1.*t198.*t543.*t728.*(t140-t400);
t1035 = -pT1.*t201.*t542.*t728.*(t140-t400);
t1036 = -pT1.*t201.*t543.*t728.*(t140-t400);
t1037 = t25.*t82.*t88.*t213.*t230.*t606.*t728;
t1038 = t25.*t82.*t88.*t213.*t231.*t606.*t728;
t1039 = -pT2.*t228.*t540.*t728.*(t139-t399);
t1041 = -pT1.*t225.*t540.*t728.*(t140-t400);
t1042 = -pT2.*t230.*t540.*t728.*(t139-t399);
t1045 = -pT1.*t229.*t540.*t728.*(t140-t400);
t1047 = -pT2.*t231.*t540.*t728.*(t139-t399);
t1049 = -pT2.*t228.*t542.*t728.*(t139-t399);
t1051 = -pT2.*t228.*t543.*t728.*(t139-t399);
t1053 = -pT2.*t230.*t542.*t728.*(t139-t399);
t1058 = -pT2.*t230.*t543.*t728.*(t139-t399);
t1061 = -pT2.*t231.*t542.*t728.*(t139-t399);
t1062 = -pT2.*t231.*t543.*t728.*(t139-t399);
t1070 = pT1.*t199.*t540.*t728.*(t140-t400);
t1076 = pT1.*t199.*t542.*t728.*(t140-t400);
t1077 = pT1.*t199.*t543.*t728.*(t140-t400);
t1085 = pT1.*t229.*t542.*t728.*(t140-t400);
t1087 = pT1.*t229.*t543.*t728.*(t140-t400);
t1089 = pT2.*t231.*t543.*t728.*(t139-t399);
t1094 = t27.*t587.*t728.*(t253-t478).*2.0;
t1095 = pT2.*pT3.*t588.*t608.*t728.*2.0;
t1096 = pT1.*pT3.*t589.*t728.*(t253-t478).*2.0;
t1101 = t35.*t589.*t728.*(t253-t478).*2.0;
t1102 = pT3.*t35.*t728.*(t140-t400).*(t253-t478).*2.0;
t1103 = t25.*t82.*t88.*t187.*t427.*t728.*(t139-t399);
t1111 = t198.*t540.*t605.*t728;
t1112 = t199.*t540.*t605.*t728;
t1113 = t197.*t540.*t606.*t728;
t1114 = t200.*t540.*t606.*t728;
t1115 = t201.*t540.*t605.*t728;
t1116 = t198.*t542.*t605.*t728;
t1117 = t199.*t542.*t605.*t728;
t1118 = t198.*t543.*t605.*t728;
t1119 = t199.*t543.*t605.*t728;
t1120 = t197.*t542.*t606.*t728;
t1121 = t197.*t543.*t606.*t728;
t1122 = t200.*t542.*t606.*t728;
t1123 = t200.*t543.*t606.*t728;
t1124 = t201.*t542.*t605.*t728;
t1125 = t201.*t543.*t605.*t728;
t1126 = t210.*t542.*t608.*t728;
t1127 = t210.*t543.*t608.*t728;
t1138 = t225.*t540.*t605.*t728;
t1140 = t229.*t540.*t605.*t728;
t1142 = t228.*t540.*t606.*t728;
t1144 = t230.*t540.*t606.*t728;
t1147 = t231.*t540.*t606.*t728;
t1148 = t225.*t542.*t605.*t728;
t1150 = t229.*t542.*t605.*t728;
t1151 = t225.*t543.*t605.*t728;
t1153 = t229.*t543.*t605.*t728;
t1154 = t228.*t542.*t606.*t728;
t1156 = t228.*t543.*t606.*t728;
t1157 = t230.*t542.*t606.*t728;
t1159 = t230.*t543.*t606.*t728;
t1161 = t231.*t542.*t606.*t728;
t1162 = t231.*t543.*t606.*t728;
t1163 = -t208.*t540.*t728.*(t253-t478);
t1166 = -t208.*t543.*t728.*(t253-t478);
t1183 = ol1.*ol2.*t606.*t608.*t728.*2.0;
t1184 = t25.*t82.*t88.*t164.*t427.*t605.*t728;
t1185 = t25.*t82.*t88.*t164.*t427.*t606.*t728;
t1186 = pT1.*pT2.*t606.*t608.*t728.*2.0;
t1187 = pT1.*pT3.*t606.*t608.*t728.*2.0;
t1188 = pT2.*pT3.*t606.*t608.*t728.*2.0;
t1231 = t324.*t540.*t608.*t728;
t1232 = t324.*t542.*t608.*t728;
t1233 = t324.*t543.*t608.*t728;
t1247 = pT1.*pT3.*t605.*t728.*(t253-t478).*2.0;
t1255 = pT2.*t608.*t728.*(t44-t48).*(t139-t399);
t1256 = -pT2.*t221.*t608.*t728.*(t139-t399);
t1257 = pT1.*t193.*t728.*(t140-t400).*(t253-t478);
t1259 = pT1.*t194.*t728.*(t140-t400).*(t253-t478);
t1260 = t376.*t540.*t728.*(t253-t478);
t1262 = t376.*t542.*t728.*(t253-t478);
t1264 = t376.*t543.*t728.*(t253-t478);
t1290 = pT1.*t219.*t728.*(t140-t400).*(t253-t478);
t1292 = pT1.*t221.*t728.*(t140-t400).*(t253-t478);
t1293 = pT1.*t223.*t728.*(t140-t400).*(t253-t478);
t1294 = t375.*t540.*t608.*t728;
t1310 = t478.*t542.*t728.*(t140-t400);
t1311 = pT2.*t219.*t608.*t728.*(t139-t399);
t1326 = t387.*t540.*t608.*t728;
t1327 = t387.*t542.*t608.*t728;
t1328 = t387.*t543.*t608.*t728;
t1329 = t193.*t606.*t608.*t728;
t1330 = t194.*t606.*t608.*t728;
t1340 = -t386.*t540.*t728.*(t253-t478);
t1342 = -t386.*t542.*t728.*(t253-t478);
t1343 = -t386.*t543.*t728.*(t253-t478);
t1351 = t427.*t540.*t606.*t728;
t1352 = t427.*t542.*t605.*t728;
t1353 = t427.*t543.*t605.*t728;
t1354 = t427.*t542.*t606.*t728;
t1355 = t427.*t543.*t606.*t728;
t1358 = t219.*t606.*t608.*t728;
t1360 = t221.*t606.*t608.*t728;
t1361 = t223.*t606.*t608.*t728;
t1391 = t605.*t728.*(t44-t48).*(t253-t478);
t1392 = -t221.*t605.*t728.*(t253-t478);
t1413 = t386.*t540.*t728.*(t253-t478);
t1444 = t219.*t605.*t728.*(t253-t478);
t1461 = t25.*t82.*t88.*t186.*t728.*(t140-t400).*(t253-t478);
t1463 = -t25.*t82.*t88.*t187.*t608.*t728.*(t150-t424);
t1464 = t25.*t82.*t88.*t164.*t608.*t728.*(t139-t399);
t1472 = t25.*t82.*t88.*t185.*t728.*(t150-t424).*(t253-t478);
t1474 = t25.*t82.*t88.*t165.*t606.*t608.*t728;
t1497 = t542.*t728.*(t140-t400).*(t253-t478);
t1498 = t543.*t728.*(t140-t400).*(t253-t478);
t1500 = pT1.*t540.*t728.*(t140-t400).*(t253-t478);
t1507 = -pT2.*t543.*t608.*t728.*(t149-t423);
t1508 = -pT2.*t542.*t608.*t728.*(t150-t424);
t1509 = -pT2.*t543.*t608.*t728.*(t150-t424);
t1527 = pT1.*t540.*t728.*(t149-t423).*(t253-t478);
t1530 = pT1.*t540.*t728.*(t150-t424).*(t253-t478);
t1532 = pT1.*t542.*t728.*(t149-t423).*(t253-t478);
t1534 = pT1.*t543.*t728.*(t149-t423).*(t253-t478);
t1536 = pT1.*t542.*t728.*(t150-t424).*(t253-t478);
t1537 = pT1.*t543.*t728.*(t150-t424).*(t253-t478);
t1549 = t25.*t82.*t88.*t164.*t608.*t641.*t728;
t1569 = t25.*t82.*t88.*t213.*t640.*t728.*(t253-t478);
t1615 = t540.*t606.*t608.*t728;
t1616 = t542.*t606.*t608.*t728;
t1617 = t543.*t606.*t608.*t728;
t1701 = t540.*t608.*t641.*t728;
t1702 = t542.*t608.*t641.*t728;
t1703 = t543.*t608.*t641.*t728;
t1716 = -t542.*t640.*t728.*(t253-t478);
t1717 = -t543.*t640.*t728.*(t253-t478);
t550 = -t547;
t555 = -t529;
t556 = -t530;
t557 = -t531;
t566 = -t558;
t567 = -t559;
t611 = q2.*t602;
t612 = q3.*t602;
t625 = cableL.*m.*t141.*t548;
t627 = cableL.*m.*t141.*t549;
t632 = t631.^2;
t633 = -t616;
t644 = -t634;
t645 = -t636;
t646 = -t637;
t675 = -t655;
t693 = ol2.*t676;
t694 = ol3.*t676;
t697 = pT2.*t676;
t698 = pT3.*t676;
t712 = pT3.*t711;
t715 = -t684;
t716 = -t685;
t718 = -t689;
t719 = -t692;
t720 = -t704;
t727 = t306+t613;
t731 = t192.*t659;
t732 = t190.*t660;
t741 = t189.*t690;
t742 = t189.*t691;
t745 = -t735;
t746 = -t739;
t747 = t414+t615;
t748 = t448+t614;
t749 = t484+t626;
t772 = t538+t624;
t773 = t539+t623;
t790 = ol1.*t786;
t792 = ol2.*t786;
t794 = pT1.*t786;
t796 = pT2.*t786;
t805 = t189.*t788;
t807 = t628+t711;
t811 = -t808;
t854 = t545+t546+t639;
t890 = t195.*t207.*t548.*t728;
t891 = t196.*t207.*t548.*t728;
t894 = t195.*t209.*t548.*t728;
t895 = t196.*t209.*t548.*t728;
t898 = t195.*t207.*t549.*t728;
t899 = t196.*t207.*t549.*t728;
t904 = t195.*t209.*t549.*t728;
t905 = t196.*t209.*t549.*t728;
t909 = t201.*t207.*t549.*t728;
t912 = t201.*t209.*t549.*t728;
t918 = t207.*t226.*t548.*t728;
t919 = t207.*t227.*t548.*t728;
t920 = t209.*t226.*t548.*t728;
t921 = t209.*t227.*t548.*t728;
t923 = t207.*t231.*t548.*t728;
t924 = t209.*t231.*t548.*t728;
t926 = t207.*t226.*t549.*t728;
t927 = t207.*t227.*t549.*t728;
t928 = t209.*t226.*t549.*t728;
t929 = t209.*t227.*t549.*t728;
t930 = -t871;
t931 = -t875;
t932 = t207.*t231.*t549.*t728;
t933 = t209.*t231.*t549.*t728;
t937 = -t885;
t940 = -t889;
t942 = -t896;
t943 = -t902;
t945 = -t908;
t947 = -t913;
t958 = t25.*t75.*t82.*t88.*t186.*t201.*t527.*t729;
t959 = t25.*t75.*t82.*t88.*t188.*t201.*t527.*t729;
t975 = t25.*t75.*t82.*t88.*t186.*t231.*t527.*t729;
t976 = t25.*t75.*t82.*t88.*t188.*t231.*t527.*t729;
t977 = t75.*t89.*t527.*t548.*t728;
t978 = t75.*t89.*t527.*t549.*t728;
t979 = t185.*t527.*t548.*t728;
t980 = t187.*t527.*t548.*t728;
t982 = t187.*t527.*t549.*t728;
t992 = -t966;
t993 = -t967;
t994 = -t973;
t995 = t207.*t527.*t548.*t728;
t996 = t209.*t527.*t548.*t728;
t997 = t207.*t527.*t549.*t728;
t998 = t209.*t527.*t549.*t728;
t1009 = t25.*t75.*t82.*t88.*t186.*t308.*t527.*t729;
v2_alpha2 = ft_2({V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1001,t1002,t1003,t1004,t1009,t1011,t1012,t1023,t1027,t1028,t1029,t103,t1032,t1035,t1036,t1037,t1038,t1039,t1041,t1042,t1045,t1047,t1049,t1051,t1053,t1058,t1061,t1062,t1070,t1076,t1077,t1085,t1087,t1089,t1094,t1095,t1096,t1101,t1102,t1103,t1111,t1112,t1113,t1114,t1115,t1116,t1117,t1118,t1119,t1120,t1121,t1122,t1123,t1124,t1125,t1126,t1127,t1138,t1140,t1142,t1144,t1147,t1148,t115,t1150,t1151,t1153,t1154,t1156,t1157,t1159,t1161,t1162,t1163,t1166,t1183,t1184,t1185,t1186,t1187,t1188,t1231,t1232,t1233,t1247,t1255,t1256,t1257,t1259,t1260,t1262,t1264,t1290,t1292,t1293,t1294,t1310,t1311,t1326,t1327,t1328,t1329,t1330,t1340,t1342,t1343,t1351,t1352,t1353,t1354,t1355,t1358,t1360,t1361,t139,t1391,t1392,t140,t1413,t1444,t1461,t1463,t1464,t1472,t1474,t149,t1497,t1498,t150,t1500,t1507,t1508,t1509,t151,t152,t1527,t1530,t1532,t1534,t1536,t1537,t1549,t155,t156,t1569,t159,t160,t161,t1615,t1616,t1617,t162,t163,t164,t165,t1701,t1702,t1703,t1716,t1717,t172,t173,t174,t175,t176,t178,t179,t183,t184,t185,t186,t187,t188,t189,t190,t191,t192,t193,t194,t195,t196,t197,t198,t199,t200,t201,t202,t203,t204,t205,t207,t208,t209,t210,t211,t212,t213,t214,t215,t216,t217,t218,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t234,t236,t237,t241,t243,t244,t245,t246,t247,t248,t249,t25,t250,t251,t252,t253,t255,t256,t257,t258,t259,t26,t262,t263,t264,t266,t267,t268,t269,t27,t270,t272,t273,t274,t275,t276,t277,t278,t279,t281,t29,t294,t296,t297,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t329,t330,t331,t341,t343,t344,t345,t346,t347,t348,t349,t35,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t375,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t444,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t458,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t495,t496,t497,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t523,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t536,t537,t540,t542,t543,t544,t545,t546,t548,t549,t55,t550,t551,t552,t555,t556,t557,t560,t561,t566,t567,t568,t57,t570,t571,t572,t573,t576,t58,t587,t588,t589,t59,t592,t594,t596,t597,t598,t599,t6,t60,t601,t602,t605,t606,t608,t61,t611,t612,t617,t618,t619,t621,t622,t625,t627,t63,t631,t632,t633,t635,t638,t64,t640,t641,t644,t645,t646,t650,t653,t654,t655,t656,t657,t658,t659,t66,t660,t662,t666,t671,t675,t676,t680,t681,t682,t683,t686,t687,t688,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t712,t714,t715,t716,t717,t718,t719,t720,t724,t725,t727,t728,t729,t730,t731,t732,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t754,t755,t757,t759,t760,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t790,t791,t792,t793,t794,t796,t800,t801,t803,t804,t805,t807,t808,t809,t811,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t849,t85,t851,t854,t858,t859,t86,t860,t861,t862,t863,t864,t865,t866,t867,t868,t869,t87,t870,t872,t873,t874,t876,t877,t878,t879,t88,t880,t882,t883,t884,t886,t887,t888,t89,t890,t891,t892,t893,t894,t895,t897,t898,t899,t90,t900,t901,t903,t904,t905,t906,t907,t909,t91,t910,t911,t912,t915,t918,t919,t92,t920,t921,t923,t924,t926,t927,t928,t929,t93,t930,t931,t932,t933,t937,t939,t940,t942,t943,t945,t947,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t988,t989,t990,t992,t993,t994,t995,t996,t997,t998});
end

function v2_alpha2 = ft_2(ct)
[V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1001,t1002,t1003,t1004,t1009,t1011,t1012,t1023,t1027,t1028,t1029,t103,t1032,t1035,t1036,t1037,t1038,t1039,t1041,t1042,t1045,t1047,t1049,t1051,t1053,t1058,t1061,t1062,t1070,t1076,t1077,t1085,t1087,t1089,t1094,t1095,t1096,t1101,t1102,t1103,t1111,t1112,t1113,t1114,t1115,t1116,t1117,t1118,t1119,t1120,t1121,t1122,t1123,t1124,t1125,t1126,t1127,t1138,t1140,t1142,t1144,t1147,t1148,t115,t1150,t1151,t1153,t1154,t1156,t1157,t1159,t1161,t1162,t1163,t1166,t1183,t1184,t1185,t1186,t1187,t1188,t1231,t1232,t1233,t1247,t1255,t1256,t1257,t1259,t1260,t1262,t1264,t1290,t1292,t1293,t1294,t1310,t1311,t1326,t1327,t1328,t1329,t1330,t1340,t1342,t1343,t1351,t1352,t1353,t1354,t1355,t1358,t1360,t1361,t139,t1391,t1392,t140,t1413,t1444,t1461,t1463,t1464,t1472,t1474,t149,t1497,t1498,t150,t1500,t1507,t1508,t1509,t151,t152,t1527,t1530,t1532,t1534,t1536,t1537,t1549,t155,t156,t1569,t159,t160,t161,t1615,t1616,t1617,t162,t163,t164,t165,t1701,t1702,t1703,t1716,t1717,t172,t173,t174,t175,t176,t178,t179,t183,t184,t185,t186,t187,t188,t189,t190,t191,t192,t193,t194,t195,t196,t197,t198,t199,t200,t201,t202,t203,t204,t205,t207,t208,t209,t210,t211,t212,t213,t214,t215,t216,t217,t218,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t234,t236,t237,t241,t243,t244,t245,t246,t247,t248,t249,t25,t250,t251,t252,t253,t255,t256,t257,t258,t259,t26,t262,t263,t264,t266,t267,t268,t269,t27,t270,t272,t273,t274,t275,t276,t277,t278,t279,t281,t29,t294,t296,t297,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t329,t330,t331,t341,t343,t344,t345,t346,t347,t348,t349,t35,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t375,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t444,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t458,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t495,t496,t497,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t523,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t536,t537,t540,t542,t543,t544,t545,t546,t548,t549,t55,t550,t551,t552,t555,t556,t557,t560,t561,t566,t567,t568,t57,t570,t571,t572,t573,t576,t58,t587,t588,t589,t59,t592,t594,t596,t597,t598,t599,t6,t60,t601,t602,t605,t606,t608,t61,t611,t612,t617,t618,t619,t621,t622,t625,t627,t63,t631,t632,t633,t635,t638,t64,t640,t641,t644,t645,t646,t650,t653,t654,t655,t656,t657,t658,t659,t66,t660,t662,t666,t671,t675,t676,t680,t681,t682,t683,t686,t687,t688,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t712,t714,t715,t716,t717,t718,t719,t720,t724,t725,t727,t728,t729,t730,t731,t732,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t754,t755,t757,t759,t760,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t790,t791,t792,t793,t794,t796,t800,t801,t803,t804,t805,t807,t808,t809,t811,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t849,t85,t851,t854,t858,t859,t86,t860,t861,t862,t863,t864,t865,t866,t867,t868,t869,t87,t870,t872,t873,t874,t876,t877,t878,t879,t88,t880,t882,t883,t884,t886,t887,t888,t89,t890,t891,t892,t893,t894,t895,t897,t898,t899,t90,t900,t901,t903,t904,t905,t906,t907,t909,t91,t910,t911,t912,t915,t918,t919,t92,t920,t921,t923,t924,t926,t927,t928,t929,t93,t930,t931,t932,t933,t937,t939,t940,t942,t943,t945,t947,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t988,t989,t990,t992,t993,t994,t995,t996,t997,t998] = ct{:};
t1010 = t25.*t75.*t82.*t88.*t188.*t308.*t527.*t729;
t1017 = t25.*t75.*t82.*t88.*t186.*t349.*t527.*t729;
t1018 = t25.*t75.*t82.*t88.*t188.*t348.*t527.*t729;
t1019 = t25.*t75.*t82.*t88.*t186.*t350.*t527.*t729;
t1020 = t25.*t75.*t82.*t88.*t188.*t349.*t527.*t729;
t1040 = -pT2.*t197.*t548.*t728.*(t139-t399);
t1043 = -pT1.*t198.*t548.*t728.*(t140-t400);
t1048 = -pT1.*t201.*t548.*t728.*(t140-t400);
t1050 = -pT2.*t197.*t549.*t728.*(t139-t399);
t1054 = -pT1.*t198.*t549.*t728.*(t140-t400);
t1064 = t25.*t75.*t82.*t88.*t268.*t350.*t527.*t729;
t1065 = -pT2.*t228.*t548.*t728.*(t139-t399);
t1066 = -pT1.*t225.*t548.*t728.*(t140-t400);
t1067 = -pT2.*t230.*t548.*t728.*(t139-t399);
t1071 = -pT2.*t231.*t548.*t728.*(t139-t399);
t1072 = -pT2.*t228.*t549.*t728.*(t139-t399);
t1074 = -pT2.*t230.*t549.*t728.*(t139-t399);
t1078 = -pT2.*t231.*t549.*t728.*(t139-t399);
t1083 = pT1.*t199.*t548.*t728.*(t140-t400);
t1086 = pT1.*t199.*t549.*t728.*(t140-t400);
t1092 = t25.*t75.*t82.*t88.*t186.*t427.*t527.*t729;
t1093 = t25.*t75.*t82.*t88.*t188.*t427.*t527.*t729;
t1097 = pT1.*t229.*t548.*t728.*(t140-t400);
t1099 = pT1.*t229.*t549.*t728.*(t140-t400);
t1104 = -t1096;
t1107 = t201.*t207.*t527.*t542.*t729;
t1108 = t201.*t209.*t527.*t542.*t729;
t1109 = t201.*t207.*t527.*t543.*t729;
t1110 = t201.*t209.*t527.*t543.*t729;
t1128 = t207.*t231.*t527.*t540.*t729;
t1129 = t201.*t207.*t527.*t548.*t729;
t1130 = t209.*t231.*t527.*t540.*t729;
t1131 = t201.*t209.*t527.*t548.*t729;
t1132 = t207.*t231.*t527.*t542.*t729;
t1133 = t201.*t207.*t527.*t549.*t729;
t1134 = t209.*t231.*t527.*t542.*t729;
t1135 = t207.*t231.*t527.*t543.*t729;
t1136 = t201.*t209.*t527.*t549.*t729;
t1137 = t209.*t231.*t527.*t543.*t729;
t1139 = t198.*t548.*t605.*t728;
t1141 = t199.*t548.*t605.*t728;
t1143 = t197.*t548.*t606.*t728;
t1145 = t200.*t548.*t606.*t728;
t1146 = t201.*t548.*t605.*t728;
t1149 = t198.*t549.*t605.*t728;
t1152 = t199.*t549.*t605.*t728;
t1155 = t197.*t549.*t606.*t728;
t1158 = t200.*t549.*t606.*t728;
t1160 = t201.*t549.*t605.*t728;
t1164 = t210.*t548.*t608.*t728;
t1167 = t210.*t549.*t608.*t728;
t1168 = t207.*t231.*t527.*t549.*t729;
t1169 = t209.*t231.*t527.*t549.*t729;
t1172 = t225.*t548.*t605.*t728;
t1173 = t229.*t548.*t605.*t728;
t1174 = t228.*t548.*t606.*t728;
t1175 = t230.*t548.*t606.*t728;
t1177 = t231.*t548.*t606.*t728;
t1178 = t225.*t549.*t605.*t728;
t1179 = t229.*t549.*t605.*t728;
t1180 = t228.*t549.*t606.*t728;
t1181 = t230.*t549.*t606.*t728;
t1182 = t231.*t549.*t606.*t728;
t1189 = -t208.*t549.*t728.*(t253-t478);
t1206 = -t1142;
t1208 = -t1154;
t1209 = -t1156;
t1210 = -t1157;
t1211 = -t1159;
t1212 = -t1161;
t1213 = -t1162;
t1218 = -t1188;
t1241 = t207.*t308.*t527.*t540.*t729;
t1242 = t209.*t308.*t527.*t540.*t729;
t1243 = t207.*t308.*t527.*t542.*t729;
t1244 = t209.*t308.*t527.*t542.*t729;
t1245 = t207.*t308.*t527.*t543.*t729;
t1246 = t209.*t308.*t527.*t543.*t729;
t1265 = t207.*t348.*t527.*t540.*t729;
t1266 = t207.*t349.*t527.*t540.*t729;
t1267 = t209.*t348.*t527.*t540.*t729;
t1268 = t207.*t350.*t527.*t540.*t729;
t1269 = t209.*t349.*t527.*t540.*t729;
t1270 = t209.*t350.*t527.*t540.*t729;
t1271 = t207.*t308.*t527.*t548.*t729;
t1272 = t209.*t308.*t527.*t548.*t729;
t1273 = t207.*t348.*t527.*t542.*t729;
t1274 = t207.*t349.*t527.*t542.*t729;
t1275 = t209.*t348.*t527.*t542.*t729;
t1276 = t207.*t350.*t527.*t542.*t729;
t1277 = t207.*t348.*t527.*t543.*t729;
t1278 = t209.*t349.*t527.*t542.*t729;
t1279 = t207.*t349.*t527.*t543.*t729;
t1280 = t209.*t350.*t527.*t542.*t729;
t1281 = t209.*t348.*t527.*t543.*t729;
t1282 = t207.*t308.*t527.*t549.*t729;
t1283 = t207.*t350.*t527.*t543.*t729;
t1284 = t209.*t349.*t527.*t543.*t729;
t1285 = t209.*t308.*t527.*t549.*t729;
t1286 = t209.*t350.*t527.*t543.*t729;
t1295 = t376.*t548.*t728.*(t253-t478);
t1297 = t207.*t348.*t527.*t548.*t729;
t1298 = t207.*t349.*t527.*t548.*t729;
t1299 = t209.*t348.*t527.*t548.*t729;
t1300 = t207.*t350.*t527.*t548.*t729;
t1301 = t209.*t349.*t527.*t548.*t729;
t1302 = t209.*t350.*t527.*t548.*t729;
t1304 = t207.*t348.*t527.*t549.*t729;
t1305 = t207.*t349.*t527.*t549.*t729;
t1306 = t209.*t348.*t527.*t549.*t729;
t1307 = t207.*t350.*t527.*t549.*t729;
t1308 = t209.*t349.*t527.*t549.*t729;
t1309 = t209.*t350.*t527.*t549.*t729;
t1312 = t375.*t548.*t608.*t728;
t1313 = t375.*t549.*t608.*t728;
t1321 = t478.*t548.*t728.*(t140-t400);
t1341 = t387.*t548.*t608.*t728;
t1344 = t387.*t549.*t608.*t728;
t1345 = t207.*t427.*t527.*t540.*t729;
t1346 = t209.*t427.*t527.*t540.*t729;
t1347 = t207.*t427.*t527.*t542.*t729;
t1348 = t209.*t427.*t527.*t542.*t729;
t1349 = t207.*t427.*t527.*t543.*t729;
t1350 = t209.*t427.*t527.*t543.*t729;
t1383 = t207.*t427.*t527.*t548.*t729;
t1384 = t209.*t427.*t527.*t548.*t729;
t1385 = t207.*t427.*t527.*t549.*t729;
t1386 = t209.*t427.*t527.*t549.*t729;
t1387 = t427.*t548.*t605.*t728;
t1388 = t427.*t549.*t605.*t728;
t1389 = t427.*t549.*t606.*t728;
t1436 = t386.*t548.*t728.*(t253-t478);
t1437 = t386.*t549.*t728.*(t253-t478);
t1504 = pT1.*t1497;
t1506 = pT1.*t1498;
t1522 = t548.*t728.*(t140-t400).*(t253-t478);
t1523 = t549.*t728.*(t140-t400).*(t253-t478);
t1526 = -t25.*t82.*t88.*t187.*t201.*t608.*t729.*(t139-t399);
t1531 = -pT2.*t548.*t608.*t728.*(t150-t424);
t1548 = -t1497;
t1551 = t25.*t82.*t88.*t185.*t201.*t729.*(t140-t400).*(t253-t478);
t1552 = pT2.*t548.*t608.*t728.*(t139-t399);
t1553 = pT1.*t548.*t728.*(t149-t423).*(t253-t478);
t1554 = pT1.*t548.*t728.*(t150-t424).*(t253-t478);
t1555 = pT2.*t549.*t608.*t728.*(t139-t399);
t1556 = pT1.*t549.*t728.*(t149-t423).*(t253-t478);
t1557 = pT1.*t549.*t728.*(t150-t424).*(t253-t478);
t1570 = t25.*t82.*t88.*t187.*t201.*t608.*t729.*(t139-t399);
t1571 = t25.*t82.*t88.*t185.*t231.*t729.*(t140-t400).*(t253-t478);
t1593 = t25.*t82.*t88.*t187.*t231.*t608.*t729.*(t139-t399);
t1636 = t548.*t606.*t608.*t728;
t1647 = t549.*t606.*t608.*t728;
t1650 = -t25.*t82.*t88.*t187.*t350.*t608.*t729.*(t139-t399);
t1651 = t25.*t82.*t88.*t185.*t308.*t729.*(t140-t400).*(t253-t478);
t1662 = t25.*t82.*t88.*t164.*t201.*t606.*t608.*t729;
t1681 = t25.*t82.*t88.*t185.*t349.*t729.*(t140-t400).*(t253-t478);
t1682 = t25.*t82.*t88.*t185.*t350.*t729.*(t140-t400).*(t253-t478);
t1683 = t25.*t82.*t88.*t201.*t213.*t605.*t729.*(t253-t478);
t1684 = t25.*t82.*t88.*t164.*t231.*t606.*t608.*t729;
t1700 = t25.*t82.*t88.*t187.*t349.*t608.*t729.*(t139-t399);
t1706 = t548.*t605.*t728.*(t253-t478);
t1707 = t549.*t605.*t728.*(t253-t478);
t1718 = t549.*t608.*t641.*t728;
t1719 = t25.*t82.*t88.*t164.*t201.*t605.*t729.*(t253-t478);
t1723 = -t252.*t549.*t608.*t729.*(t139-t399);
t1725 = pT1.*t201.*t542.*t729.*(t140-t400).*(t253-t478);
t1726 = pT1.*t201.*t543.*t729.*(t140-t400).*(t253-t478);
t1730 = t25.*t82.*t88.*t164.*t308.*t606.*t608.*t729;
t1733 = -t548.*t640.*t728.*(t253-t478);
t1745 = t25.*t82.*t88.*t164.*t231.*t605.*t729.*(t253-t478);
t1746 = t294.*t540.*t729.*(t140-t400).*(t253-t478);
t1747 = pT1.*t201.*t548.*t729.*(t140-t400).*(t253-t478);
t1749 = t252.*t543.*t608.*t729.*(t139-t399);
t1750 = t294.*t542.*t729.*(t140-t400).*(t253-t478);
t1751 = pT1.*t201.*t549.*t729.*(t140-t400).*(t253-t478);
t1752 = t294.*t543.*t729.*(t140-t400).*(t253-t478);
t1758 = t25.*t82.*t88.*t164.*t349.*t606.*t608.*t729;
t1759 = t25.*t82.*t88.*t164.*t350.*t606.*t608.*t729;
t1775 = t294.*t549.*t729.*(t140-t400).*(t253-t478);
t1781 = t25.*t82.*t88.*t213.*t350.*t605.*t729.*(t253-t478);
t1794 = t25.*t82.*t88.*t185.*t427.*t729.*(t140-t400).*(t253-t478);
t1796 = t549.*t640.*t728.*(t253-t478);
t1806 = -pT2.*t348.*t540.*t608.*t729.*(t139-t399);
t1810 = pT1.*t308.*t540.*t729.*(t140-t400).*(t253-t478);
t1818 = pT1.*t308.*t542.*t729.*(t140-t400).*(t253-t478);
t1819 = pT1.*t308.*t543.*t729.*(t140-t400).*(t253-t478);
t1841 = t201.*t542.*t606.*t608.*t729;
t1842 = t201.*t543.*t606.*t608.*t729;
t1846 = t25.*t82.*t88.*t164.*t349.*t605.*t729.*(t253-t478);
t1850 = pT1.*t348.*t540.*t729.*(t140-t400).*(t253-t478);
t1851 = pT2.*t308.*t540.*t608.*t729.*(t139-t399);
t1852 = pT1.*t349.*t540.*t729.*(t140-t400).*(t253-t478);
t1853 = pT1.*t350.*t540.*t729.*(t140-t400).*(t253-t478);
t1854 = pT1.*t308.*t548.*t729.*(t140-t400).*(t253-t478);
t1858 = pT1.*t348.*t542.*t729.*(t140-t400).*(t253-t478);
t1859 = pT2.*t308.*t542.*t608.*t729.*(t139-t399);
t1860 = pT1.*t349.*t542.*t729.*(t140-t400).*(t253-t478);
t1861 = pT1.*t350.*t542.*t729.*(t140-t400).*(t253-t478);
t1862 = pT1.*t348.*t543.*t729.*(t140-t400).*(t253-t478);
t1863 = pT2.*t308.*t543.*t608.*t729.*(t139-t399);
t1864 = pT1.*t349.*t543.*t729.*(t140-t400).*(t253-t478);
t1865 = pT1.*t308.*t549.*t729.*(t140-t400).*(t253-t478);
t1866 = pT1.*t350.*t543.*t729.*(t140-t400).*(t253-t478);
t1883 = t231.*t540.*t606.*t608.*t729;
t1884 = t201.*t548.*t606.*t608.*t729;
t1887 = t231.*t542.*t606.*t608.*t729;
t1888 = t201.*t549.*t606.*t608.*t729;
t1889 = t231.*t543.*t606.*t608.*t729;
t1897 = pT2.*t349.*t540.*t608.*t729.*(t139-t399);
t1898 = pT1.*t348.*t548.*t729.*(t140-t400).*(t253-t478);
t1899 = pT2.*t308.*t548.*t608.*t729.*(t139-t399);
t1900 = pT1.*t349.*t548.*t729.*(t140-t400).*(t253-t478);
t1901 = pT1.*t350.*t548.*t729.*(t140-t400).*(t253-t478);
t1903 = pT2.*t348.*t542.*t608.*t729.*(t139-t399);
t1904 = pT2.*t349.*t542.*t608.*t729.*(t139-t399);
t1905 = pT2.*t348.*t543.*t608.*t729.*(t139-t399);
t1906 = pT2.*t349.*t543.*t608.*t729.*(t139-t399);
t1907 = pT1.*t348.*t549.*t729.*(t140-t400).*(t253-t478);
t1908 = pT2.*t308.*t549.*t608.*t729.*(t139-t399);
t1909 = pT1.*t349.*t549.*t729.*(t140-t400).*(t253-t478);
t1910 = pT1.*t350.*t549.*t729.*(t140-t400).*(t253-t478);
t1922 = -t201.*t549.*t605.*t729.*(t253-t478);
t1924 = t231.*t549.*t606.*t608.*t729;
t1931 = pT2.*t348.*t548.*t608.*t729.*(t139-t399);
t1932 = pT2.*t349.*t548.*t608.*t729.*(t139-t399);
t1935 = pT2.*t348.*t549.*t608.*t729.*(t139-t399);
t1936 = pT2.*t349.*t549.*t608.*t729.*(t139-t399);
t1941 = t25.*t82.*t88.*t164.*t427.*t606.*t608.*t729;
t1946 = t201.*t543.*t605.*t729.*(t253-t478);
t1948 = t308.*t540.*t606.*t608.*t729;
t1949 = t308.*t542.*t606.*t608.*t729;
t1950 = t308.*t543.*t606.*t608.*t729;
t1977 = t348.*t540.*t606.*t608.*t729;
t1978 = t349.*t540.*t606.*t608.*t729;
t1979 = t350.*t540.*t606.*t608.*t729;
t1980 = t308.*t548.*t606.*t608.*t729;
t1983 = t348.*t542.*t606.*t608.*t729;
t1984 = t349.*t542.*t606.*t608.*t729;
t1985 = t350.*t542.*t606.*t608.*t729;
t1986 = t348.*t543.*t606.*t608.*t729;
t1987 = t349.*t543.*t606.*t608.*t729;
t1988 = t308.*t549.*t606.*t608.*t729;
t1989 = t350.*t543.*t606.*t608.*t729;
t2003 = -t479.*t543.*t608.*t729.*(t139-t399);
t2013 = -t348.*t540.*t605.*t729.*(t253-t478);
t2017 = t348.*t548.*t606.*t608.*t729;
t2018 = t349.*t548.*t606.*t608.*t729;
t2019 = t350.*t548.*t606.*t608.*t729;
t2028 = t348.*t549.*t606.*t608.*t729;
t2029 = t349.*t549.*t606.*t608.*t729;
t2030 = t350.*t549.*t606.*t608.*t729;
t2037 = t478.*t540.*t729.*(t140-t400).*(t253-t478);
t2039 = t478.*t542.*t729.*(t140-t400).*(t253-t478);
t2040 = t478.*t543.*t729.*(t140-t400).*(t253-t478);
t2058 = t308.*t540.*t605.*t729.*(t253-t478);
t2064 = t308.*t542.*t605.*t729.*(t253-t478);
t2065 = t308.*t543.*t605.*t729.*(t253-t478);
t2071 = t478.*t548.*t729.*(t140-t400).*(t253-t478);
t2072 = t478.*t549.*t729.*(t140-t400).*(t253-t478);
t2090 = t349.*t540.*t605.*t729.*(t253-t478);
t2091 = t308.*t548.*t605.*t729.*(t253-t478);
t2094 = t348.*t542.*t605.*t729.*(t253-t478);
t2095 = t349.*t542.*t605.*t729.*(t253-t478);
t2096 = t348.*t543.*t605.*t729.*(t253-t478);
t2097 = t349.*t543.*t605.*t729.*(t253-t478);
t2098 = t308.*t549.*t605.*t729.*(t253-t478);
t2111 = t348.*t548.*t605.*t729.*(t253-t478);
t2112 = t349.*t548.*t605.*t729.*(t253-t478);
t2114 = t348.*t549.*t605.*t729.*(t253-t478);
t2115 = t349.*t549.*t605.*t729.*(t253-t478);
t2146 = t427.*t540.*t606.*t608.*t729;
t2147 = t427.*t542.*t606.*t608.*t729;
t2148 = t427.*t543.*t606.*t608.*t729;
t2167 = t427.*t548.*t606.*t608.*t729;
t2169 = -t427.*t543.*t605.*t729.*(t253-t478);
t2170 = t427.*t549.*t606.*t608.*t729;
t2924 = t75+t330+t588+t808+t1095+t1247;
t2925 = t207+t601+t851+t1101+t1186;
t2928 = t248+t658+t809+t1102+t1187;
t726 = t75+t712;
t733 = t347+t625;
t752 = t495+t627;
t765 = t536+t612;
t766 = t537+t611;
t797 = -t790;
t806 = -t805;
t855 = t545+t546+t644;
t856 = t544+t550+t635;
t857 = t544+t550+t638;
t941 = -t895;
t944 = -t905;
t948 = -t918;
t949 = -t923;
t950 = -t926;
t999 = -t977;
t1000 = -t978;
t1105 = t523+t561+t566+t645;
t1106 = t523+t560+t567+t646;
t1204 = -t1136;
t1222 = -t1167;
t1235 = -t1174;
t1236 = -t1175;
t1237 = -t1177;
t1238 = -t1180;
t1239 = -t1181;
t1303 = -t1241;
t1314 = -t1265;
t1322 = -t1297;
t1418 = -t1350;
t1443 = -t1388;
t1528 = pT1.*t1522;
t1533 = pT1.*t1523;
t1561 = -t1522;
t1902 = -t1810;
t1933 = -t1850;
t1954 = -t1898;
t2020 = -t1948;
t2049 = t25.*t82.*t88.*t195.*t208.*t728.*t807;
t2050 = t25.*t82.*t88.*t196.*t208.*t728.*t807;
t2051 = t25.*t82.*t88.*t195.*t210.*t728.*t807;
t2052 = t25.*t82.*t88.*t196.*t210.*t728.*t807;
t2053 = t25.*t82.*t88.*t201.*t208.*t728.*t807;
t2054 = t25.*t82.*t88.*t201.*t210.*t728.*t807;
t2059 = -t1977;
t2079 = t25.*t82.*t88.*t208.*t226.*t728.*t807;
t2080 = t25.*t82.*t88.*t208.*t227.*t728.*t807;
t2081 = t25.*t82.*t88.*t210.*t226.*t728.*t807;
t2082 = t25.*t82.*t88.*t210.*t227.*t728.*t807;
t2083 = t25.*t82.*t88.*t208.*t231.*t728.*t807;
t2084 = t25.*t82.*t88.*t210.*t231.*t728.*t807;
t2092 = -t2017;
t2387 = t25.*t75.*t82.*t88.*t90.*t527.*t728.*t807;
t2405 = t25.*t82.*t88.*t208.*t527.*t728.*t807;
t2406 = t25.*t82.*t88.*t210.*t527.*t728.*t807;
t2418 = t25.*t82.*t88.*t267.*t527.*t728.*t807;
t2505 = -pT2.*t25.*t82.*t88.*t89.*t197.*t728.*t807.*(t139-t399);
t2507 = -pT2.*t25.*t82.*t88.*t89.*t200.*t728.*t807.*(t139-t399);
t2518 = t25.*t82.*t88.*t201.*t208.*t527.*t729.*t807;
t2519 = t25.*t82.*t88.*t201.*t210.*t527.*t729.*t807;
t2520 = -pT2.*t25.*t82.*t88.*t89.*t228.*t728.*t807.*(t139-t399);
t2521 = -pT1.*t25.*t82.*t88.*t89.*t225.*t728.*t807.*(t140-t400);
t2522 = -pT2.*t25.*t82.*t88.*t89.*t230.*t728.*t807.*(t139-t399);
t2523 = -pT1.*t25.*t82.*t88.*t89.*t229.*t728.*t807.*(t140-t400);
t2532 = pT2.*t25.*t75.*t82.*t88.*t91.*t608.*t728.*t807;
t2533 = t25.*t82.*t88.*t208.*t231.*t527.*t729.*t807;
t2534 = t25.*t82.*t88.*t210.*t231.*t527.*t729.*t807;
t2536 = pT1.*t25.*t82.*t88.*t89.*t198.*t728.*t807.*(t140-t400);
t2538 = pT1.*t25.*t82.*t88.*t89.*t199.*t728.*t807.*(t140-t400);
t2543 = -pT1.*t25.*t75.*t82.*t88.*t91.*t728.*t807.*(t253-t478);
t2563 = t25.*t82.*t88.*t208.*t308.*t527.*t729.*t807;
t2564 = t25.*t82.*t88.*t210.*t308.*t527.*t729.*t807;
t2565 = pT1.*t25.*t75.*t82.*t88.*t91.*t728.*t807.*(t253-t478);
t2566 = t25.*t82.*t88.*t89.*t198.*t605.*t728.*t807;
t2567 = t25.*t82.*t88.*t89.*t199.*t605.*t728.*t807;
t2568 = t25.*t82.*t88.*t89.*t197.*t606.*t728.*t807;
t2569 = t25.*t82.*t88.*t89.*t200.*t606.*t728.*t807;
t2570 = pT2.*t25.*t82.*t88.*t91.*t159.*t608.*t728.*t807;
t2577 = t25.*t82.*t88.*t208.*t348.*t527.*t729.*t807;
t2578 = t25.*t82.*t88.*t208.*t349.*t527.*t729.*t807;
t2579 = t25.*t82.*t88.*t210.*t348.*t527.*t729.*t807;
t2580 = t25.*t82.*t88.*t208.*t350.*t527.*t729.*t807;
t2581 = t25.*t82.*t88.*t210.*t349.*t527.*t729.*t807;
t2582 = t25.*t82.*t88.*t210.*t350.*t527.*t729.*t807;
t2587 = t25.*t82.*t88.*t89.*t225.*t605.*t728.*t807;
t2588 = t25.*t82.*t88.*t89.*t229.*t605.*t728.*t807;
t2589 = t25.*t82.*t88.*t89.*t228.*t606.*t728.*t807;
t2590 = t25.*t82.*t88.*t89.*t230.*t606.*t728.*t807;
t2619 = pT1.*t25.*t82.*t88.*t91.*t160.*t728.*t807.*(t253-t478);
t2652 = -t25.*t82.*t88.*t89.*t479.*t728.*t807.*(t139-t399);
t2689 = t25.*t82.*t88.*t89.*t387.*t608.*t728.*t807;
t2700 = -t25.*t82.*t88.*t89.*t386.*t728.*t807.*(t253-t478);
t2712 = t25.*t82.*t88.*t89.*t427.*t605.*t728.*t807;
t2713 = t25.*t82.*t88.*t89.*t427.*t606.*t728.*t807;
t2808 = -t25.*t82.*t88.*t89.*t608.*t728.*t807.*(t139-t399);
t2820 = t25.*t82.*t88.*t89.*t728.*t807.*(t140-t400).*(t253-t478);
t2862 = t25.*t82.*t88.*t89.*t606.*t608.*t728.*t807;
t2868 = -t25.*t82.*t88.*t89.*t605.*t728.*t807.*(t253-t478);
t2877 = -t25.*t82.*t88.*t89.*t252.*t608.*t729.*t807.*(t139-t399);
t2884 = t25.*t82.*t88.*t89.*t608.*t641.*t728.*t807;
t2885 = -pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t729.*t807.*(t139-t399);
t2886 = pT1.*t25.*t82.*t88.*t89.*t201.*t729.*t807.*(t140-t400).*(t253-t478);
t2891 = t25.*t82.*t88.*t89.*t294.*t729.*t807.*(t140-t400).*(t253-t478);
t2899 = -pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t729.*t807.*(t139-t399);
t2900 = pT1.*t25.*t82.*t88.*t89.*t308.*t729.*t807.*(t140-t400).*(t253-t478);
t2901 = t25.*t82.*t88.*t89.*t201.*t606.*t608.*t729.*t807;
t2902 = pT1.*t25.*t82.*t88.*t89.*t348.*t729.*t807.*(t140-t400).*(t253-t478);
t2903 = pT1.*t25.*t82.*t88.*t89.*t349.*t729.*t807.*(t140-t400).*(t253-t478);
t2904 = pT1.*t25.*t82.*t88.*t89.*t350.*t729.*t807.*(t140-t400).*(t253-t478);
t2905 = -t25.*t82.*t88.*t89.*t201.*t605.*t729.*t807.*(t253-t478);
t2906 = t25.*t82.*t88.*t89.*t231.*t606.*t608.*t729.*t807;
t2908 = -t25.*t82.*t88.*t89.*t231.*t605.*t729.*t807.*(t253-t478);
t2913 = t25.*t82.*t88.*t89.*t308.*t606.*t608.*t729.*t807;
t2916 = t25.*t82.*t88.*t89.*t348.*t606.*t608.*t729.*t807;
t2917 = t25.*t82.*t88.*t89.*t349.*t606.*t608.*t729.*t807;
t2918 = t25.*t82.*t88.*t89.*t350.*t606.*t608.*t729.*t807;
t2921 = -t25.*t82.*t88.*t89.*t350.*t605.*t729.*t807.*(t253-t478);
t2926 = t75+t329+t589+t811+t1104+t1218;
t2930 = t266+t444+t458+t688+t760+t988+t1506+t1617;
t2935 = t386+t680+t724+t759+t849+t998+t1555+t1707;
t2938 = t942+t1029+t1122+t1276+t1861+t1985;
t2939 = t943+t1032+t1123+t1283+t1866+t1989;
t2940 = t901+t1053+t1150+t1244+t1859+t2064;
t2941 = t907+t1058+t1153+t1246+t1863+t2065;
t2942 = t897+t1085+t1210+t1243+t1818+t1949;
t2943 = t903+t1087+t1211+t1245+t1819+t1950;
t2944 = t870+t1049+t1117+t1278+t1904+t2095;
t2945 = t874+t1051+t1119+t1284+t1906+t2097;
t2946 = t868+t1076+t1208+t1274+t1860+t1984;
t2947 = t872+t1077+t1209+t1279+t1864+t1987;
t2948 = t930+t1027+t1148+t1275+t1903+t2094;
t2949 = t931+t1028+t1151+t1281+t1905+t2096;
t2954 = t929+t1074+t1179+t1285+t1908+t2098;
t2956 = t904+t1072+t1152+t1308+t1936+t2115;
t2970 = t234+t245+t278+t572+t878+t886+t1135+t1166+t1293+t1355+t1361+t1703+t1752+t1889;
t2971 = t234+t244+t281+t568+t937+t947+t1110+t1127+t1256+t1353+t1392+t1717+t1749+t1946;
t2972 = t204+t597+t656+t709+t860+t945+t992+t1107+t1259+t1310+t1330+t1548+t1725+t1841;
t2977 = t267+t270+t459+t474+t573+t594+t779+t858+t909+t1168+t1189+t1257+t1329+t1389+t1718+t1775+t1924;
t1191 = t25.*t82.*t88.*t248.*t726.*t728.*2.0;
t1192 = t25.*t57.*t75.*t82.*t88.*t90.*t726.*t728;
t1193 = t25.*t58.*t75.*t82.*t88.*t90.*t726.*t728;
t1194 = t25.*t59.*t75.*t82.*t88.*t90.*t726.*t728;
t1195 = t25.*t60.*t75.*t82.*t88.*t90.*t726.*t728;
t1196 = t25.*t61.*t75.*t82.*t88.*t90.*t726.*t728;
t1197 = t25.*t63.*t75.*t82.*t88.*t90.*t726.*t728;
t1199 = t25.*t66.*t75.*t82.*t88.*t90.*t726.*t728;
t1219 = t25.*t82.*t88.*t329.*t726.*t728;
t1220 = t25.*t82.*t88.*t330.*t726.*t728;
t1224 = q0.*t25.*t82.*t88.*t208.*t726.*t728.*-2.0;
t1225 = q1.*t25.*t82.*t88.*t208.*t726.*t728.*-2.0;
t1226 = q0.*t25.*t82.*t88.*t210.*t726.*t728.*-2.0;
t1227 = q1.*t25.*t82.*t88.*t210.*t726.*t728.*-2.0;
t1228 = q2.*t25.*t82.*t88.*t210.*t726.*t728.*-2.0;
t1248 = t25.*t36.*t75.*t82.*t88.*t90.*t726.*t728.*-2.0;
t1331 = t25.*t75.*t82.*t88.*t90.*t195.*t726.*t728;
t1332 = t25.*t75.*t82.*t88.*t90.*t196.*t726.*t728;
t1333 = t25.*t75.*t82.*t88.*t90.*t201.*t726.*t728;
t1334 = t25.*t82.*t88.*t186.*t195.*t726.*t728;
t1335 = t25.*t82.*t88.*t186.*t196.*t726.*t728;
t1336 = t25.*t82.*t88.*t188.*t195.*t726.*t728;
t1338 = t25.*t82.*t88.*t186.*t201.*t726.*t728;
t1339 = t25.*t82.*t88.*t188.*t201.*t726.*t728;
t1362 = t25.*t75.*t82.*t88.*t90.*t226.*t726.*t728;
t1363 = t25.*t75.*t82.*t88.*t90.*t227.*t726.*t728;
t1364 = t25.*t75.*t82.*t88.*t90.*t231.*t726.*t728;
t1366 = t25.*t82.*t88.*t186.*t227.*t726.*t728;
t1367 = t25.*t82.*t88.*t188.*t226.*t726.*t728;
t1368 = t25.*t82.*t88.*t188.*t227.*t726.*t728;
t1370 = t25.*t82.*t88.*t188.*t231.*t726.*t728;
t1371 = t25.*t82.*t88.*t195.*t208.*t726.*t728;
t1372 = t25.*t82.*t88.*t196.*t208.*t726.*t728;
t1373 = pT1.*t25.*t75.*t82.*t88.*t91.*t198.*t726.*t728;
t1374 = t25.*t82.*t88.*t195.*t210.*t726.*t728;
t1375 = t25.*t82.*t88.*t196.*t210.*t726.*t728;
t1376 = pT2.*t25.*t75.*t82.*t88.*t91.*t197.*t726.*t728;
t1377 = pT1.*t25.*t75.*t82.*t88.*t91.*t199.*t726.*t728;
t1378 = pT2.*t25.*t75.*t82.*t88.*t91.*t200.*t726.*t728;
t1379 = t25.*t82.*t88.*t201.*t208.*t726.*t728;
t1380 = t25.*t82.*t88.*t201.*t210.*t726.*t728;
t1397 = t25.*t82.*t88.*t208.*t226.*t726.*t728;
t1398 = t25.*t82.*t88.*t208.*t227.*t726.*t728;
t1399 = pT1.*t25.*t75.*t82.*t88.*t91.*t225.*t726.*t728;
t1400 = t25.*t82.*t88.*t210.*t226.*t726.*t728;
t1401 = t25.*t82.*t88.*t210.*t227.*t726.*t728;
t1402 = pT2.*t25.*t75.*t82.*t88.*t91.*t228.*t726.*t728;
t1403 = pT1.*t25.*t75.*t82.*t88.*t91.*t229.*t726.*t728;
t1407 = t25.*t82.*t88.*t196.*t237.*t726.*t728;
t1408 = pT2.*t25.*t75.*t82.*t88.*t91.*t230.*t726.*t728;
t1409 = t25.*t82.*t88.*t208.*t231.*t726.*t728;
t1410 = t25.*t82.*t88.*t210.*t231.*t726.*t728;
t1411 = pT1.*t25.*t75.*t82.*t88.*t91.*t201.*t726.*t728.*3.0;
t1412 = t25.*t82.*t88.*t201.*t237.*t726.*t728;
t1414 = t25.*t82.*t88.*t208.*t241.*t726.*t729;
t1415 = t25.*t82.*t88.*t210.*t241.*t726.*t729;
t1421 = t25.*t82.*t88.*t231.*t268.*t726.*t728;
t1423 = pT1.*t25.*t75.*t82.*t88.*t91.*t195.*t726.*t728.*-2.0;
t1425 = t25.*t82.*t88.*t227.*t236.*t726.*t728;
t1432 = t25.*t82.*t88.*t231.*t236.*t726.*t728;
t1434 = pT2.*t25.*t75.*t82.*t88.*t91.*t231.*t726.*t728.*3.0;
t1438 = t25.*t82.*t88.*t208.*t273.*t726.*t729;
t1439 = t25.*t82.*t88.*t210.*t273.*t726.*t729;
t1447 = pT1.*t25.*t75.*t82.*t88.*t91.*t226.*t726.*t728.*-2.0;
t1455 = pT2.*t25.*t82.*t88.*t91.*t159.*t197.*t726.*t728;
t1456 = pT1.*t25.*t82.*t88.*t91.*t160.*t198.*t726.*t728;
t1457 = pT1.*t25.*t82.*t88.*t91.*t160.*t199.*t726.*t728;
t1458 = pT2.*t25.*t82.*t88.*t91.*t159.*t200.*t726.*t728;
t1459 = pT1.*t25.*t82.*t88.*t91.*t160.*t201.*t726.*t728;
t1465 = pT2.*t25.*t82.*t88.*t91.*t159.*t228.*t726.*t728;
t1466 = pT1.*t25.*t82.*t88.*t91.*t160.*t225.*t726.*t728;
t1467 = pT1.*t25.*t82.*t88.*t91.*t160.*t229.*t726.*t728;
t1468 = pT2.*t25.*t82.*t88.*t91.*t159.*t230.*t726.*t728;
t1469 = pT2.*t25.*t82.*t88.*t91.*t159.*t231.*t726.*t728;
t1475 = t25.*t82.*t88.*t195.*t201.*t208.*t726.*t729;
t1476 = t25.*t82.*t88.*t196.*t201.*t208.*t726.*t729;
t1477 = t25.*t82.*t88.*t195.*t201.*t210.*t726.*t729;
t1478 = t25.*t82.*t88.*t196.*t201.*t210.*t726.*t729;
t1486 = t25.*t75.*t82.*t88.*t91.*t478.*t726.*t728;
t1487 = t25.*t75.*t82.*t88.*t91.*t479.*t726.*t728;
t1488 = t25.*t82.*t88.*t195.*t208.*t231.*t726.*t729;
t1489 = t25.*t82.*t88.*t196.*t208.*t231.*t726.*t729;
t1490 = t25.*t82.*t88.*t201.*t208.*t226.*t726.*t729;
v2_alpha2 = ft_3({V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1000,t1001,t1002,t1003,t1004,t1009,t1010,t1011,t1012,t1017,t1018,t1019,t1020,t1023,t103,t1035,t1036,t1037,t1038,t1039,t1040,t1041,t1042,t1043,t1045,t1047,t1048,t1050,t1054,t1061,t1062,t1064,t1065,t1066,t1067,t1070,t1071,t1078,t1083,t1086,t1089,t1092,t1093,t1094,t1097,t1099,t1103,t1105,t1106,t1108,t1109,t1111,t1112,t1113,t1114,t1115,t1116,t1118,t1120,t1121,t1124,t1125,t1126,t1128,t1129,t1130,t1131,t1132,t1133,t1134,t1137,t1138,t1139,t1140,t1141,t1143,t1144,t1145,t1146,t1147,t1149,t115,t1155,t1158,t1160,t1161,t1162,t1163,t1164,t1169,t1172,t1173,t1177,t1178,t1182,t1183,t1184,t1185,t1191,t1192,t1193,t1194,t1195,t1196,t1197,t1199,t1204,t1206,t1212,t1213,t1219,t1220,t1222,t1224,t1225,t1226,t1227,t1228,t1231,t1232,t1233,t1235,t1236,t1237,t1238,t1239,t1242,t1248,t1255,t1260,t1262,t1264,t1266,t1267,t1268,t1269,t1270,t1271,t1272,t1273,t1277,t1280,t1282,t1286,t1290,t1292,t1294,t1295,t1298,t1299,t1300,t1301,t1302,t1303,t1304,t1305,t1306,t1307,t1309,t1311,t1312,t1313,t1314,t1321,t1322,t1326,t1327,t1328,t1331,t1332,t1333,t1334,t1335,t1336,t1338,t1339,t1340,t1341,t1342,t1343,t1344,t1345,t1346,t1347,t1348,t1349,t1350,t1351,t1352,t1354,t1358,t1360,t1362,t1363,t1364,t1366,t1367,t1368,t1370,t1371,t1372,t1373,t1374,t1375,t1376,t1377,t1378,t1379,t1380,t1383,t1384,t1385,t1386,t1387,t139,t1391,t1397,t1398,t1399,t140,t1400,t1401,t1402,t1403,t1407,t1408,t1409,t1410,t1411,t1412,t1413,t1414,t1415,t1418,t1421,t1423,t1425,t1432,t1434,t1436,t1437,t1438,t1439,t1443,t1444,t1447,t1455,t1456,t1457,t1458,t1459,t1461,t1463,t1464,t1465,t1466,t1467,t1468,t1469,t1472,t1474,t1475,t1476,t1477,t1478,t1486,t1487,t1488,t1489,t149,t1490,t1498,t150,t1500,t1504,t1506,t1507,t1508,t1509,t151,t152,t1523,t1526,t1527,t1528,t1530,t1531,t1532,t1533,t1534,t1536,t1537,t1549,t155,t1551,t1552,t1553,t1554,t1555,t1556,t1557,t156,t1561,t1569,t1570,t1571,t159,t1593,t160,t161,t1615,t1616,t1617,t162,t163,t1636,t164,t1647,t165,t1650,t1651,t1662,t1681,t1682,t1683,t1684,t1700,t1701,t1702,t1706,t1707,t1716,t1719,t172,t1723,t1726,t173,t1730,t1733,t174,t1745,t1746,t1747,t175,t1750,t1751,t1758,t1759,t176,t178,t1781,t179,t1794,t1796,t1806,t183,t184,t1842,t1846,t185,t1851,t1852,t1853,t1854,t1858,t186,t1862,t1865,t187,t188,t1883,t1884,t1887,t1888,t189,t1897,t1899,t190,t1900,t1901,t1902,t1907,t1909,t191,t1910,t192,t1922,t193,t1931,t1932,t1933,t1935,t194,t1941,t195,t1954,t196,t197,t1978,t1979,t198,t1980,t1983,t1986,t1988,t199,t200,t2003,t201,t2013,t2018,t2019,t202,t2020,t2028,t2029,t203,t2030,t2037,t2039,t204,t2040,t2049,t205,t2050,t2051,t2052,t2053,t2054,t2058,t2059,t207,t2071,t2072,t2079,t208,t2080,t2081,t2082,t2083,t2084,t209,t2090,t2091,t2092,t210,t211,t2111,t2112,t2114,t212,t213,t214,t2146,t2147,t2148,t215,t216,t2167,t2169,t217,t2170,t218,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t236,t237,t2387,t2405,t2406,t241,t2418,t243,t244,t245,t246,t247,t248,t249,t25,t250,t2505,t2507,t251,t2518,t2519,t252,t2520,t2521,t2522,t2523,t253,t2532,t2533,t2534,t2536,t2538,t2543,t255,t256,t2563,t2564,t2565,t2566,t2567,t2568,t2569,t257,t2570,t2577,t2578,t2579,t258,t2580,t2581,t2582,t2587,t2588,t2589,t259,t2590,t26,t2619,t262,t263,t264,t2652,t266,t267,t268,t2689,t269,t27,t270,t2700,t2712,t2713,t272,t273,t274,t275,t276,t277,t279,t2808,t2820,t2862,t2868,t2877,t2884,t2885,t2886,t2891,t2899,t29,t2900,t2901,t2902,t2903,t2904,t2905,t2906,t2908,t2913,t2916,t2917,t2918,t2921,t2924,t2925,t2926,t2928,t2930,t2935,t2938,t2939,t294,t2940,t2941,t2942,t2943,t2944,t2945,t2946,t2947,t2948,t2949,t2954,t2956,t296,t297,t2970,t2971,t2972,t2977,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t329,t331,t341,t343,t344,t345,t346,t348,t349,t35,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t496,t497,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t540,t542,t543,t548,t549,t55,t551,t552,t555,t556,t557,t57,t570,t571,t576,t58,t587,t588,t589,t59,t592,t596,t598,t599,t6,t60,t602,t605,t606,t608,t61,t617,t618,t619,t621,t622,t63,t631,t632,t633,t64,t640,t641,t650,t653,t654,t655,t657,t659,t66,t660,t662,t666,t671,t675,t676,t681,t682,t683,t686,t687,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t714,t715,t716,t717,t718,t719,t720,t725,t726,t727,t728,t729,t730,t731,t732,t733,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t752,t754,t755,t757,t765,t766,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t791,t792,t793,t794,t796,t797,t800,t801,t803,t804,t806,t807,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t85,t854,t855,t856,t857,t859,t86,t861,t862,t863,t864,t865,t866,t867,t869,t87,t873,t876,t877,t879,t88,t880,t882,t883,t884,t887,t888,t89,t890,t891,t892,t893,t894,t898,t899,t90,t900,t906,t91,t910,t911,t912,t915,t919,t92,t920,t921,t924,t927,t928,t93,t932,t933,t939,t940,t941,t944,t948,t949,t950,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t989,t990,t993,t994,t995,t996,t997,t999});
end

function v2_alpha2 = ft_3(ct)
[V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1000,t1001,t1002,t1003,t1004,t1009,t1010,t1011,t1012,t1017,t1018,t1019,t1020,t1023,t103,t1035,t1036,t1037,t1038,t1039,t1040,t1041,t1042,t1043,t1045,t1047,t1048,t1050,t1054,t1061,t1062,t1064,t1065,t1066,t1067,t1070,t1071,t1078,t1083,t1086,t1089,t1092,t1093,t1094,t1097,t1099,t1103,t1105,t1106,t1108,t1109,t1111,t1112,t1113,t1114,t1115,t1116,t1118,t1120,t1121,t1124,t1125,t1126,t1128,t1129,t1130,t1131,t1132,t1133,t1134,t1137,t1138,t1139,t1140,t1141,t1143,t1144,t1145,t1146,t1147,t1149,t115,t1155,t1158,t1160,t1161,t1162,t1163,t1164,t1169,t1172,t1173,t1177,t1178,t1182,t1183,t1184,t1185,t1191,t1192,t1193,t1194,t1195,t1196,t1197,t1199,t1204,t1206,t1212,t1213,t1219,t1220,t1222,t1224,t1225,t1226,t1227,t1228,t1231,t1232,t1233,t1235,t1236,t1237,t1238,t1239,t1242,t1248,t1255,t1260,t1262,t1264,t1266,t1267,t1268,t1269,t1270,t1271,t1272,t1273,t1277,t1280,t1282,t1286,t1290,t1292,t1294,t1295,t1298,t1299,t1300,t1301,t1302,t1303,t1304,t1305,t1306,t1307,t1309,t1311,t1312,t1313,t1314,t1321,t1322,t1326,t1327,t1328,t1331,t1332,t1333,t1334,t1335,t1336,t1338,t1339,t1340,t1341,t1342,t1343,t1344,t1345,t1346,t1347,t1348,t1349,t1350,t1351,t1352,t1354,t1358,t1360,t1362,t1363,t1364,t1366,t1367,t1368,t1370,t1371,t1372,t1373,t1374,t1375,t1376,t1377,t1378,t1379,t1380,t1383,t1384,t1385,t1386,t1387,t139,t1391,t1397,t1398,t1399,t140,t1400,t1401,t1402,t1403,t1407,t1408,t1409,t1410,t1411,t1412,t1413,t1414,t1415,t1418,t1421,t1423,t1425,t1432,t1434,t1436,t1437,t1438,t1439,t1443,t1444,t1447,t1455,t1456,t1457,t1458,t1459,t1461,t1463,t1464,t1465,t1466,t1467,t1468,t1469,t1472,t1474,t1475,t1476,t1477,t1478,t1486,t1487,t1488,t1489,t149,t1490,t1498,t150,t1500,t1504,t1506,t1507,t1508,t1509,t151,t152,t1523,t1526,t1527,t1528,t1530,t1531,t1532,t1533,t1534,t1536,t1537,t1549,t155,t1551,t1552,t1553,t1554,t1555,t1556,t1557,t156,t1561,t1569,t1570,t1571,t159,t1593,t160,t161,t1615,t1616,t1617,t162,t163,t1636,t164,t1647,t165,t1650,t1651,t1662,t1681,t1682,t1683,t1684,t1700,t1701,t1702,t1706,t1707,t1716,t1719,t172,t1723,t1726,t173,t1730,t1733,t174,t1745,t1746,t1747,t175,t1750,t1751,t1758,t1759,t176,t178,t1781,t179,t1794,t1796,t1806,t183,t184,t1842,t1846,t185,t1851,t1852,t1853,t1854,t1858,t186,t1862,t1865,t187,t188,t1883,t1884,t1887,t1888,t189,t1897,t1899,t190,t1900,t1901,t1902,t1907,t1909,t191,t1910,t192,t1922,t193,t1931,t1932,t1933,t1935,t194,t1941,t195,t1954,t196,t197,t1978,t1979,t198,t1980,t1983,t1986,t1988,t199,t200,t2003,t201,t2013,t2018,t2019,t202,t2020,t2028,t2029,t203,t2030,t2037,t2039,t204,t2040,t2049,t205,t2050,t2051,t2052,t2053,t2054,t2058,t2059,t207,t2071,t2072,t2079,t208,t2080,t2081,t2082,t2083,t2084,t209,t2090,t2091,t2092,t210,t211,t2111,t2112,t2114,t212,t213,t214,t2146,t2147,t2148,t215,t216,t2167,t2169,t217,t2170,t218,t223,t225,t226,t227,t228,t229,t230,t231,t232,t233,t236,t237,t2387,t2405,t2406,t241,t2418,t243,t244,t245,t246,t247,t248,t249,t25,t250,t2505,t2507,t251,t2518,t2519,t252,t2520,t2521,t2522,t2523,t253,t2532,t2533,t2534,t2536,t2538,t2543,t255,t256,t2563,t2564,t2565,t2566,t2567,t2568,t2569,t257,t2570,t2577,t2578,t2579,t258,t2580,t2581,t2582,t2587,t2588,t2589,t259,t2590,t26,t2619,t262,t263,t264,t2652,t266,t267,t268,t2689,t269,t27,t270,t2700,t2712,t2713,t272,t273,t274,t275,t276,t277,t279,t2808,t2820,t2862,t2868,t2877,t2884,t2885,t2886,t2891,t2899,t29,t2900,t2901,t2902,t2903,t2904,t2905,t2906,t2908,t2913,t2916,t2917,t2918,t2921,t2924,t2925,t2926,t2928,t2930,t2935,t2938,t2939,t294,t2940,t2941,t2942,t2943,t2944,t2945,t2946,t2947,t2948,t2949,t2954,t2956,t296,t297,t2970,t2971,t2972,t2977,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t329,t331,t341,t343,t344,t345,t346,t348,t349,t35,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t496,t497,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t540,t542,t543,t548,t549,t55,t551,t552,t555,t556,t557,t57,t570,t571,t576,t58,t587,t588,t589,t59,t592,t596,t598,t599,t6,t60,t602,t605,t606,t608,t61,t617,t618,t619,t621,t622,t63,t631,t632,t633,t64,t640,t641,t650,t653,t654,t655,t657,t659,t66,t660,t662,t666,t671,t675,t676,t681,t682,t683,t686,t687,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t714,t715,t716,t717,t718,t719,t720,t725,t726,t727,t728,t729,t730,t731,t732,t733,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t752,t754,t755,t757,t765,t766,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t791,t792,t793,t794,t796,t797,t800,t801,t803,t804,t806,t807,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t85,t854,t855,t856,t857,t859,t86,t861,t862,t863,t864,t865,t866,t867,t869,t87,t873,t876,t877,t879,t88,t880,t882,t883,t884,t887,t888,t89,t890,t891,t892,t893,t894,t898,t899,t90,t900,t906,t91,t910,t911,t912,t915,t919,t92,t920,t921,t924,t927,t928,t93,t932,t933,t939,t940,t941,t944,t948,t949,t950,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t989,t990,t993,t994,t995,t996,t997,t999] = ct{:};
t1491 = t25.*t82.*t88.*t201.*t208.*t227.*t726.*t729;
t1492 = t25.*t82.*t88.*t195.*t210.*t231.*t726.*t729;
t1493 = t25.*t82.*t88.*t196.*t210.*t231.*t726.*t729;
t1494 = t25.*t82.*t88.*t201.*t210.*t226.*t726.*t729;
t1495 = t25.*t82.*t88.*t201.*t210.*t227.*t726.*t729;
t1510 = t25.*t82.*t88.*t89.*t198.*t386.*t726.*t728;
t1511 = t25.*t82.*t88.*t89.*t199.*t386.*t726.*t728;
t1512 = t25.*t82.*t88.*t89.*t197.*t387.*t726.*t728;
t1513 = t25.*t82.*t88.*t89.*t200.*t387.*t726.*t728;
t1514 = t25.*t82.*t88.*t89.*t201.*t386.*t726.*t728;
t1515 = t25.*t82.*t88.*t208.*t226.*t231.*t726.*t729;
t1516 = t25.*t82.*t88.*t208.*t227.*t231.*t726.*t729;
t1517 = t25.*t82.*t88.*t210.*t226.*t231.*t726.*t729;
t1518 = t25.*t82.*t88.*t210.*t227.*t231.*t726.*t729;
t1520 = t25.*t82.*t88.*t201.*t208.*t231.*t726.*t729.*2.0;
t1521 = t25.*t82.*t88.*t201.*t210.*t231.*t726.*t729.*2.0;
t1524 = pT2.*t25.*t82.*t88.*t726.*t728.*(t139-t399).*-2.0;
t1525 = pT1.*t25.*t82.*t88.*t726.*t728.*(t140-t400).*-2.0;
t1541 = t25.*t82.*t88.*t89.*t225.*t386.*t726.*t728;
t1542 = t25.*t82.*t88.*t89.*t229.*t386.*t726.*t728;
t1543 = t25.*t82.*t88.*t89.*t228.*t387.*t726.*t728;
t1544 = t25.*t82.*t88.*t89.*t230.*t387.*t726.*t728;
t1545 = t25.*t82.*t88.*t89.*t231.*t387.*t726.*t728;
t1558 = t25.*t82.*t88.*t91.*t159.*t479.*t726.*t728;
t1559 = t25.*t82.*t88.*t91.*t160.*t478.*t726.*t728;
t1562 = t25.*t82.*t88.*t165.*t527.*t726.*t728;
t1563 = t25.*t82.*t88.*t195.*t208.*t308.*t726.*t729;
t1564 = t25.*t82.*t88.*t196.*t208.*t308.*t726.*t729;
t1565 = t25.*t82.*t88.*t195.*t210.*t308.*t726.*t729;
t1566 = t25.*t82.*t88.*t196.*t210.*t308.*t726.*t729;
t1567 = t25.*t82.*t88.*t201.*t208.*t308.*t726.*t729;
t1568 = t25.*t82.*t88.*t201.*t210.*t308.*t726.*t729;
t1572 = t25.*t75.*t82.*t88.*t90.*t527.*t726.*t728;
t1575 = t25.*t82.*t88.*t195.*t208.*t348.*t726.*t729;
t1576 = t25.*t82.*t88.*t196.*t208.*t349.*t726.*t729;
t1577 = t25.*t82.*t88.*t195.*t210.*t348.*t726.*t729;
t1578 = t25.*t82.*t88.*t195.*t208.*t350.*t726.*t729;
t1579 = t25.*t82.*t88.*t196.*t208.*t350.*t726.*t729;
t1580 = t25.*t82.*t88.*t196.*t210.*t349.*t726.*t729;
t1581 = t25.*t82.*t88.*t208.*t226.*t308.*t726.*t729;
t1582 = t25.*t82.*t88.*t195.*t210.*t350.*t726.*t729;
t1583 = t25.*t82.*t88.*t196.*t210.*t350.*t726.*t729;
t1584 = t25.*t82.*t88.*t210.*t226.*t308.*t726.*t729;
t1585 = t25.*t82.*t88.*t201.*t208.*t348.*t726.*t729;
t1586 = t25.*t82.*t88.*t201.*t208.*t349.*t726.*t729;
t1587 = t25.*t82.*t88.*t201.*t210.*t348.*t726.*t729;
t1588 = t25.*t82.*t88.*t201.*t208.*t350.*t726.*t729;
t1589 = t25.*t82.*t88.*t201.*t210.*t349.*t726.*t729;
t1590 = t25.*t82.*t88.*t208.*t231.*t308.*t726.*t729;
t1591 = t25.*t82.*t88.*t201.*t210.*t350.*t726.*t729;
t1592 = t25.*t82.*t88.*t210.*t231.*t308.*t726.*t729;
t1594 = t25.*t75.*t82.*t88.*t91.*t527.*t726.*t728.*2.0;
t1595 = pT1.*t25.*t82.*t88.*t173.*t527.*t726.*t728;
t1596 = pT2.*t25.*t82.*t88.*t173.*t527.*t726.*t728;
t1598 = t25.*t82.*t88.*t208.*t226.*t348.*t726.*t729;
t1599 = t25.*t82.*t88.*t208.*t227.*t348.*t726.*t729;
t1600 = t25.*t82.*t88.*t208.*t226.*t349.*t726.*t729;
t1601 = t25.*t82.*t88.*t208.*t227.*t349.*t726.*t729;
t1602 = t25.*t82.*t88.*t210.*t226.*t348.*t726.*t729;
t1603 = t25.*t82.*t88.*t210.*t227.*t348.*t726.*t729;
t1604 = t25.*t82.*t88.*t208.*t227.*t350.*t726.*t729;
t1605 = t25.*t82.*t88.*t210.*t226.*t349.*t726.*t729;
t1606 = t25.*t82.*t88.*t210.*t227.*t349.*t726.*t729;
t1607 = t25.*t82.*t88.*t210.*t227.*t350.*t726.*t729;
t1609 = t25.*t82.*t88.*t208.*t231.*t348.*t726.*t729;
t1610 = t25.*t82.*t88.*t208.*t231.*t349.*t726.*t729;
t1611 = t25.*t82.*t88.*t210.*t231.*t348.*t726.*t729;
t1612 = t25.*t82.*t88.*t208.*t231.*t350.*t726.*t729;
t1613 = t25.*t82.*t88.*t210.*t231.*t349.*t726.*t729;
t1614 = t25.*t82.*t88.*t210.*t231.*t350.*t726.*t729;
t1621 = t25.*t82.*t88.*t207.*t527.*t726.*t729.*2.0;
t1622 = t25.*t82.*t88.*t236.*t527.*t726.*t728;
t1623 = t25.*t82.*t88.*t209.*t527.*t726.*t729.*2.0;
t1624 = t25.*t82.*t88.*t237.*t527.*t726.*t728;
t1625 = t25.*t82.*t88.*t605.*t726.*t728.*2.0;
t1626 = t25.*t82.*t88.*t606.*t726.*t728.*2.0;
t1637 = -t25.*t59.*t82.*t88.*t89.*t726.*t728.*(t139-t399);
t1638 = -t25.*t61.*t82.*t88.*t89.*t726.*t728.*(t139-t399);
t1640 = -t25.*t66.*t82.*t88.*t89.*t726.*t728.*(t139-t399);
t1663 = -t25.*t82.*t88.*t89.*t98.*t726.*t728.*(t139-t399);
t1664 = -t25.*t82.*t88.*t89.*t97.*t726.*t728.*(t140-t400);
t1665 = t25.*t82.*t88.*t248.*t527.*t726.*t729.*2.0;
t1666 = t25.*t57.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1667 = t25.*t58.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1668 = t25.*t59.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1669 = t25.*t60.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1671 = t25.*t63.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1672 = t25.*t64.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1673 = t25.*t66.*t75.*t82.*t88.*t90.*t527.*t726.*t729;
t1677 = pT1.*q0.*t25.*t82.*t88.*t89.*t726.*t728.*(t140-t400).*2.0;
t1678 = pT1.*q3.*t25.*t82.*t88.*t89.*t726.*t728.*(t140-t400).*2.0;
t1685 = t25.*t82.*t88.*t329.*t527.*t726.*t729;
t1687 = t25.*t36.*t82.*t88.*t89.*t726.*t728.*(t139-t399).*2.0;
t1688 = t25.*t35.*t82.*t88.*t89.*t726.*t728.*(t140-t400).*2.0;
t1691 = q1.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*-2.0;
t1694 = t25.*t82.*t88.*t195.*t208.*t427.*t726.*t729;
t1695 = t25.*t82.*t88.*t196.*t208.*t427.*t726.*t729;
t1696 = t25.*t82.*t88.*t195.*t210.*t427.*t726.*t729;
t1697 = t25.*t82.*t88.*t196.*t210.*t427.*t726.*t729;
t1698 = t25.*t82.*t88.*t201.*t208.*t427.*t726.*t729;
t1699 = t25.*t82.*t88.*t201.*t210.*t427.*t726.*t729;
t1710 = t25.*t82.*t88.*t208.*t226.*t427.*t726.*t729;
t1711 = t25.*t82.*t88.*t208.*t227.*t427.*t726.*t729;
t1712 = t25.*t82.*t88.*t210.*t226.*t427.*t726.*t729;
t1713 = t25.*t82.*t88.*t210.*t227.*t427.*t726.*t729;
t1714 = t25.*t82.*t88.*t208.*t231.*t427.*t726.*t729;
t1715 = t25.*t82.*t88.*t210.*t231.*t427.*t726.*t729;
t1731 = t25.*t82.*t88.*t89.*t386.*t427.*t726.*t728;
t1732 = t25.*t82.*t88.*t89.*t387.*t427.*t726.*t728;
t1762 = pT1.*t25.*t82.*t88.*t89.*t605.*t726.*t728.*-2.0;
t1763 = pT2.*t25.*t82.*t88.*t89.*t606.*t726.*t728.*-2.0;
t1765 = q1.*t25.*t82.*t88.*t89.*t605.*t726.*t728.*-2.0;
t1766 = q2.*t25.*t82.*t88.*t89.*t605.*t726.*t728.*-2.0;
t1767 = q3.*t25.*t82.*t88.*t89.*t605.*t726.*t728.*-2.0;
t1768 = q1.*t25.*t82.*t88.*t89.*t606.*t726.*t728.*-2.0;
t1769 = q3.*t25.*t82.*t88.*t89.*t606.*t726.*t728.*-2.0;
t1770 = -t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t139-t399);
t1772 = -t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t140-t400);
t1773 = -t25.*t82.*t88.*t89.*t199.*t726.*t728.*(t140-t400);
t1774 = -t25.*t82.*t88.*t89.*t201.*t726.*t728.*(t140-t400);
t1777 = t25.*t82.*t88.*t186.*t201.*t527.*t726.*t729;
t1778 = t25.*t82.*t88.*t188.*t201.*t527.*t726.*t729;
t1789 = -pT1.*t25.*t82.*t88.*t90.*t198.*t726.*t728.*(t140-t400);
t1792 = -pT1.*t25.*t82.*t88.*t90.*t199.*t726.*t728.*(t140-t400);
t1797 = t25.*t75.*t82.*t88.*t90.*t201.*t527.*t726.*t729;
t1798 = -t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t139-t399);
t1799 = -t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t139-t399);
t1802 = -t25.*t82.*t88.*t89.*t231.*t726.*t728.*(t139-t399);
t1804 = t25.*t82.*t88.*t186.*t231.*t527.*t726.*t729;
t1805 = t25.*t82.*t88.*t188.*t231.*t527.*t726.*t729;
t1820 = t25.*t82.*t88.*t201.*t208.*t527.*t726.*t729;
t1821 = t25.*t82.*t88.*t201.*t210.*t527.*t726.*t729;
t1833 = -pT1.*t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t150-t424);
t1836 = -pT1.*t25.*t82.*t88.*t89.*t199.*t726.*t728.*(t150-t424);
t1837 = -pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t150-t424);
t1839 = t25.*t75.*t82.*t88.*t91.*t608.*t726.*t728;
t1840 = pT2.*t6.*t25.*t82.*t88.*t91.*t608.*t726.*t728;
t1843 = t25.*t75.*t82.*t88.*t90.*t231.*t527.*t726.*t729;
t1867 = t25.*t82.*t88.*t208.*t231.*t527.*t726.*t729;
t1868 = t25.*t82.*t88.*t210.*t231.*t527.*t726.*t729;
t1870 = t25.*t82.*t88.*t201.*t237.*t527.*t726.*t729;
t1874 = pT1.*t25.*t82.*t88.*t89.*t199.*t726.*t728.*(t140-t400);
t1877 = -pT2.*t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t150-t424);
t1880 = -t25.*t75.*t82.*t88.*t91.*t726.*t728.*(t253-t478);
t1881 = -pT1.*t6.*t25.*t82.*t88.*t91.*t726.*t728.*(t253-t478);
t1891 = t25.*t82.*t88.*t89.*t225.*t726.*t728.*(t140-t400);
t1892 = t25.*t82.*t88.*t89.*t229.*t726.*t728.*(t140-t400);
t1895 = pT2.*t25.*t75.*t82.*t88.*t92.*t608.*t726.*t728.*3.0;
t1912 = t25.*t82.*t88.*t231.*t236.*t527.*t726.*t729;
t1913 = t25.*t82.*t88.*t231.*t237.*t527.*t726.*t729;
t1918 = -pT2.*t25.*t82.*t88.*t89.*t273.*t726.*t729.*(t139-t399);
t1928 = pT1.*t25.*t75.*t82.*t88.*t92.*t726.*t728.*(t253-t478).*-3.0;
t1930 = t25.*t75.*t82.*t88.*t90.*t308.*t527.*t726.*t729;
t1939 = t25.*t82.*t88.*t186.*t308.*t527.*t726.*t729;
t1940 = t25.*t82.*t88.*t188.*t308.*t527.*t726.*t729;
t1943 = t25.*t75.*t82.*t88.*t91.*t726.*t728.*(t253-t478);
t1944 = t25.*t82.*t88.*t91.*t159.*t608.*t726.*t728;
t1951 = t25.*t75.*t82.*t88.*t90.*t348.*t527.*t726.*t729;
t1952 = t25.*t75.*t82.*t88.*t90.*t349.*t527.*t726.*t729;
t1953 = t25.*t75.*t82.*t88.*t90.*t350.*t527.*t726.*t729;
t1956 = t25.*t82.*t88.*t89.*t198.*t605.*t726.*t728;
t1957 = t25.*t82.*t88.*t90.*t198.*t605.*t726.*t728;
t1958 = t25.*t82.*t88.*t89.*t199.*t605.*t726.*t728;
t1959 = t25.*t82.*t88.*t90.*t199.*t605.*t726.*t728;
t1960 = t25.*t82.*t88.*t89.*t197.*t606.*t726.*t728;
t1961 = t25.*t82.*t88.*t90.*t197.*t606.*t726.*t728;
t1962 = t25.*t82.*t88.*t89.*t200.*t606.*t726.*t728;
t1963 = t25.*t82.*t88.*t90.*t200.*t606.*t726.*t728;
t1964 = t25.*t82.*t88.*t89.*t201.*t605.*t726.*t728;
t1966 = t25.*t82.*t88.*t186.*t349.*t527.*t726.*t729;
t1967 = t25.*t82.*t88.*t188.*t348.*t527.*t726.*t729;
t1968 = t25.*t82.*t88.*t186.*t350.*t527.*t726.*t729;
t1969 = t25.*t82.*t88.*t188.*t349.*t527.*t726.*t729;
t1972 = t25.*t82.*t88.*t208.*t308.*t527.*t726.*t729;
t1973 = t25.*t82.*t88.*t210.*t308.*t527.*t726.*t729;
t1990 = t25.*t82.*t88.*t89.*t225.*t605.*t726.*t728;
t1991 = t25.*t82.*t88.*t90.*t225.*t605.*t726.*t728;
t1992 = t25.*t82.*t88.*t89.*t229.*t605.*t726.*t728;
t1993 = t25.*t82.*t88.*t90.*t229.*t605.*t726.*t728;
t1994 = t25.*t82.*t88.*t89.*t228.*t606.*t726.*t728;
t1995 = t25.*t82.*t88.*t90.*t228.*t606.*t726.*t728;
t1996 = t25.*t82.*t88.*t89.*t230.*t606.*t726.*t728;
t1997 = t25.*t82.*t88.*t90.*t230.*t606.*t726.*t728;
t1998 = pT2.*t25.*t82.*t88.*t92.*t159.*t608.*t726.*t728.*3.0;
t1999 = pT2.*t25.*t82.*t88.*t92.*t160.*t608.*t726.*t728.*2.0;
t2000 = t25.*t82.*t88.*t89.*t231.*t606.*t726.*t728;
t2004 = t25.*t82.*t88.*t208.*t348.*t527.*t726.*t729;
t2005 = t25.*t82.*t88.*t208.*t349.*t527.*t726.*t729;
t2006 = t25.*t82.*t88.*t210.*t348.*t527.*t726.*t729;
t2007 = t25.*t82.*t88.*t208.*t350.*t527.*t726.*t729;
t2008 = t25.*t82.*t88.*t210.*t349.*t527.*t726.*t729;
t2009 = t25.*t82.*t88.*t210.*t350.*t527.*t726.*t729;
t2010 = t25.*t82.*t88.*t236.*t308.*t527.*t726.*t729;
t2034 = pT1.*t25.*t82.*t88.*t92.*t160.*t726.*t728.*(t253-t478).*-3.0;
t2035 = t25.*t82.*t88.*t268.*t350.*t527.*t726.*t729;
t2041 = t25.*t82.*t88.*t236.*t348.*t527.*t726.*t729;
t2044 = t25.*t82.*t88.*t236.*t350.*t527.*t726.*t729;
t2047 = t25.*t82.*t88.*t237.*t350.*t527.*t726.*t729;
t2048 = t25.*t82.*t88.*t89.*t241.*t605.*t726.*t729;
t2075 = pT1.*t25.*t75.*t82.*t88.*t91.*t349.*t527.*t726.*t729.*-2.0;
t2078 = t25.*t82.*t88.*t89.*t273.*t606.*t726.*t729;
t2085 = t25.*t82.*t88.*t89.*t198.*t640.*t726.*t728;
t2086 = t25.*t82.*t88.*t89.*t199.*t640.*t726.*t728;
t2087 = t25.*t82.*t88.*t89.*t197.*t641.*t726.*t728;
t2088 = t25.*t82.*t88.*t89.*t200.*t641.*t726.*t728;
t2093 = t25.*t82.*t88.*t89.*t201.*t640.*t726.*t728;
t2101 = -pT1.*t25.*t82.*t88.*t89.*t198.*t201.*t726.*t729.*(t140-t400);
t2106 = -t2053;
t2107 = t25.*t82.*t88.*t89.*t225.*t640.*t726.*t728;
t2108 = t25.*t82.*t88.*t89.*t229.*t640.*t726.*t728;
t2109 = t25.*t82.*t88.*t89.*t228.*t641.*t726.*t728;
t2110 = t25.*t82.*t88.*t89.*t230.*t641.*t726.*t728;
t2113 = t25.*t82.*t88.*t89.*t231.*t641.*t726.*t728;
t2116 = -pT2.*t25.*t82.*t88.*t89.*t197.*t231.*t726.*t729.*(t139-t399);
t2117 = -t25.*t82.*t88.*t89.*t228.*t252.*t726.*t729.*(t139-t399);
t2118 = -pT1.*t25.*t82.*t88.*t89.*t201.*t225.*t726.*t729.*(t140-t400);
t2119 = -t25.*t82.*t88.*t89.*t198.*t294.*t726.*t729.*(t140-t400);
t2121 = -t25.*t82.*t88.*t89.*t230.*t252.*t726.*t729.*(t139-t399);
t2123 = -pT1.*t25.*t82.*t88.*t89.*t201.*t229.*t726.*t729.*(t140-t400);
t2124 = -t25.*t82.*t88.*t89.*t231.*t252.*t726.*t729.*(t139-t399);
t2125 = -t25.*t82.*t88.*t89.*t201.*t294.*t726.*t729.*(t140-t400);
t2126 = t25.*t75.*t82.*t88.*t90.*t427.*t527.*t726.*t729;
t2127 = t25.*t82.*t88.*t186.*t427.*t527.*t726.*t729;
t2128 = t25.*t82.*t88.*t188.*t427.*t527.*t726.*t729;
t2133 = -t25.*t82.*t88.*t90.*t478.*t726.*t728.*(t140-t400);
t2140 = -pT2.*t25.*t82.*t88.*t89.*t228.*t231.*t726.*t729.*(t139-t399);
t2141 = -t25.*t82.*t88.*t89.*t225.*t294.*t726.*t729.*(t140-t400);
t2142 = -pT2.*t25.*t82.*t88.*t89.*t230.*t231.*t726.*t729.*(t139-t399);
t2145 = pT1.*t25.*t82.*t88.*t89.*t199.*t201.*t726.*t729.*(t140-t400);
t2149 = t25.*t82.*t88.*t208.*t427.*t527.*t726.*t729;
t2150 = t25.*t82.*t88.*t210.*t427.*t527.*t726.*t729;
t2151 = -t25.*t82.*t88.*t89.*t478.*t726.*t728.*(t149-t423);
t2153 = -t25.*t82.*t88.*t89.*t478.*t726.*t728.*(t150-t424);
t2154 = -t25.*t82.*t88.*t89.*t479.*t726.*t728.*(t150-t424);
t2161 = -t25.*t82.*t88.*t89.*t427.*t478.*t726.*t729.*(t140-t400);
t2162 = t25.*t82.*t88.*t201.*t208.*t231.*t527.*t726.*t730.*2.0;
t2163 = t25.*t82.*t88.*t201.*t210.*t231.*t527.*t726.*t730.*2.0;
t2164 = t25.*t82.*t88.*t89.*t199.*t294.*t726.*t729.*(t140-t400);
t2172 = -pT1.*t25.*t75.*t82.*t88.*t91.*t201.*t726.*t729.*(t253-t478);
t2173 = pT2.*t25.*t75.*t82.*t88.*t91.*t231.*t608.*t726.*t729;
t2174 = t25.*t82.*t88.*t89.*t479.*t726.*t728.*(t139-t399);
t2175 = t25.*t82.*t88.*t89.*t478.*t726.*t728.*(t140-t400);
t2178 = t25.*t82.*t88.*t89.*t229.*t294.*t726.*t729.*(t140-t400);
t2181 = -pT2.*t25.*t82.*t88.*t89.*t197.*t308.*t726.*t729.*(t139-t399);
t2183 = -pT2.*t25.*t82.*t88.*t89.*t200.*t308.*t726.*t729.*(t139-t399);
t2185 = -pT1.*t25.*t82.*t88.*t89.*t201.*t308.*t726.*t729.*(t140-t400);
t2186 = t25.*t82.*t88.*t90.*t387.*t608.*t726.*t728;
t2190 = t25.*t82.*t88.*t89.*t198.*t201.*t605.*t726.*t729;
t2191 = t25.*t82.*t88.*t89.*t199.*t201.*t605.*t726.*t729;
t2192 = t25.*t82.*t88.*t89.*t197.*t201.*t606.*t726.*t729;
t2193 = t25.*t82.*t88.*t89.*t200.*t201.*t606.*t726.*t729;
t2194 = t25.*t82.*t88.*t91.*t159.*t252.*t608.*t726.*t729;
t2197 = -pT2.*t25.*t82.*t88.*t89.*t197.*t350.*t726.*t729.*(t139-t399);
t2198 = -pT2.*t25.*t82.*t88.*t89.*t228.*t308.*t726.*t729.*(t139-t399);
t2199 = -pT1.*t25.*t82.*t88.*t89.*t198.*t348.*t726.*t729.*(t140-t400);
t2201 = -pT1.*t25.*t82.*t88.*t89.*t198.*t349.*t726.*t729.*(t140-t400);
t2203 = -pT1.*t25.*t82.*t88.*t89.*t199.*t348.*t726.*t729.*(t140-t400);
t2207 = -pT1.*t25.*t82.*t88.*t89.*t201.*t348.*t726.*t729.*(t140-t400);
t2209 = -pT1.*t25.*t82.*t88.*t89.*t201.*t350.*t726.*t729.*(t140-t400);
t2212 = pT2.*t25.*t75.*t82.*t88.*t91.*t308.*t608.*t726.*t729;
t2213 = t25.*t82.*t88.*t89.*t201.*t225.*t605.*t726.*t729;
t2214 = t25.*t82.*t88.*t89.*t198.*t231.*t605.*t726.*t729;
t2215 = t25.*t82.*t88.*t89.*t199.*t231.*t605.*t726.*t729;
t2216 = t25.*t82.*t88.*t89.*t201.*t229.*t605.*t726.*t729;
t2217 = t25.*t82.*t88.*t89.*t197.*t231.*t606.*t726.*t729;
t2218 = t25.*t82.*t88.*t89.*t201.*t228.*t606.*t726.*t729;
t2219 = t25.*t82.*t88.*t89.*t200.*t231.*t606.*t726.*t729;
t2220 = t25.*t82.*t88.*t89.*t201.*t230.*t606.*t726.*t729;
t2221 = pT2.*t25.*t82.*t88.*t91.*t159.*t231.*t608.*t726.*t729;
t2222 = -pT1.*t25.*t82.*t88.*t91.*t160.*t201.*t726.*t729.*(t253-t478);
t2223 = t25.*t82.*t88.*t89.*t201.*t231.*t605.*t726.*t729;
t2224 = t25.*t82.*t88.*t89.*t201.*t231.*t606.*t726.*t729;
t2225 = t25.*t82.*t88.*t201.*t208.*t308.*t527.*t726.*t730.*2.0;
t2226 = t25.*t82.*t88.*t201.*t210.*t308.*t527.*t726.*t730.*2.0;
t2228 = -pT2.*t25.*t82.*t88.*t89.*t228.*t350.*t726.*t729.*(t139-t399);
t2229 = -pT2.*t25.*t82.*t88.*t89.*t230.*t348.*t726.*t729.*(t139-t399);
t2230 = -pT1.*t25.*t82.*t88.*t89.*t225.*t349.*t726.*t729.*(t140-t400);
t2231 = -pT2.*t25.*t82.*t88.*t89.*t230.*t349.*t726.*t729.*(t139-t399);
t2236 = -pT1.*t25.*t82.*t88.*t89.*t229.*t350.*t726.*t729.*(t140-t400);
t2237 = pT1.*t25.*t82.*t88.*t89.*t198.*t308.*t726.*t729.*(t140-t400);
t2239 = pT1.*t25.*t82.*t88.*t89.*t199.*t308.*t726.*t729.*(t140-t400);
t2242 = -pT2.*t25.*t82.*t88.*t89.*t231.*t350.*t726.*t729.*(t139-t399);
t2244 = t25.*t82.*t88.*t89.*t427.*t605.*t726.*t728;
t2245 = t25.*t82.*t88.*t90.*t427.*t605.*t726.*t728;
t2246 = t25.*t82.*t88.*t89.*t427.*t606.*t726.*t728;
t2247 = t25.*t82.*t88.*t90.*t427.*t606.*t726.*t728;
t2248 = pT2.*t25.*t75.*t82.*t88.*t91.*t348.*t608.*t726.*t729;
t2249 = pT2.*t25.*t75.*t82.*t88.*t91.*t349.*t608.*t726.*t729;
t2250 = -pT1.*t25.*t75.*t82.*t88.*t91.*t308.*t726.*t729.*(t253-t478);
t2251 = pT2.*t25.*t75.*t82.*t88.*t91.*t350.*t608.*t726.*t729;
t2252 = t25.*t82.*t88.*t89.*t225.*t231.*t605.*t726.*t729;
t2253 = t25.*t82.*t88.*t89.*t229.*t231.*t605.*t726.*t729;
t2254 = t25.*t82.*t88.*t89.*t228.*t231.*t606.*t726.*t729;
t2255 = t25.*t82.*t88.*t89.*t230.*t231.*t606.*t726.*t729;
t2257 = -t25.*t82.*t88.*t91.*t160.*t294.*t726.*t729.*(t253-t478);
t2259 = t25.*t82.*t88.*t201.*t208.*t348.*t527.*t726.*t730.*2.0;
t2260 = t25.*t82.*t88.*t201.*t208.*t349.*t527.*t726.*t730.*2.0;
t2261 = t25.*t82.*t88.*t201.*t210.*t348.*t527.*t726.*t730.*2.0;
t2262 = t25.*t82.*t88.*t201.*t208.*t350.*t527.*t726.*t730.*2.0;
t2263 = t25.*t82.*t88.*t201.*t210.*t349.*t527.*t726.*t730.*2.0;
t2264 = t25.*t82.*t88.*t208.*t231.*t308.*t527.*t726.*t730.*2.0;
t2266 = t25.*t82.*t88.*t201.*t210.*t350.*t527.*t726.*t730.*2.0;
t2267 = t25.*t82.*t88.*t210.*t231.*t308.*t527.*t726.*t730.*2.0;
t2269 = pT2.*t25.*t82.*t88.*t89.*t200.*t348.*t726.*t729.*(t139-t399);
t2270 = pT1.*t25.*t82.*t88.*t89.*t199.*t350.*t726.*t729.*(t140-t400);
t2272 = pT1.*t25.*t82.*t88.*t89.*t201.*t349.*t726.*t729.*(t140-t400);
t2274 = -pT1.*t25.*t75.*t82.*t88.*t91.*t349.*t726.*t729.*(t253-t478);
t2275 = -pT1.*t25.*t75.*t82.*t88.*t91.*t350.*t726.*t729.*(t253-t478);
t2276 = t25.*t82.*t88.*t89.*t480.*t605.*t726.*t729;
t2277 = t25.*t82.*t88.*t89.*t480.*t606.*t726.*t729;
t2281 = t25.*t82.*t88.*t208.*t231.*t348.*t527.*t726.*t730.*2.0;
t2283 = t25.*t82.*t88.*t208.*t231.*t349.*t527.*t726.*t730.*2.0;
t2284 = t25.*t82.*t88.*t210.*t231.*t348.*t527.*t726.*t730.*2.0;
t2285 = t25.*t82.*t88.*t208.*t231.*t350.*t527.*t726.*t730.*2.0;
t2287 = t25.*t82.*t88.*t210.*t231.*t349.*t527.*t726.*t730.*2.0;
t2288 = t25.*t82.*t88.*t210.*t231.*t350.*t527.*t726.*t730.*2.0;
t2291 = pT1.*t25.*t82.*t88.*t89.*t229.*t349.*t726.*t729.*(t140-t400);
t2298 = t25.*t82.*t88.*t89.*t198.*t308.*t605.*t726.*t729;
t2299 = t25.*t82.*t88.*t89.*t199.*t308.*t605.*t726.*t729;
t2300 = t25.*t82.*t88.*t89.*t197.*t308.*t606.*t726.*t729;
t2301 = t25.*t82.*t88.*t89.*t200.*t308.*t606.*t726.*t729;
t2302 = pT2.*t25.*t82.*t88.*t91.*t159.*t308.*t608.*t726.*t729;
t2303 = t25.*t82.*t88.*t89.*t201.*t308.*t605.*t726.*t729;
t2306 = pT1.*t25.*t75.*t82.*t88.*t91.*t348.*t726.*t729.*(t253-t478);
t2308 = t25.*t82.*t88.*t89.*t497.*t608.*t726.*t728;
t2309 = t25.*t82.*t88.*t89.*t198.*t348.*t605.*t726.*t729;
t2310 = t25.*t82.*t88.*t89.*t198.*t349.*t605.*t726.*t729;
t2311 = t25.*t82.*t88.*t89.*t199.*t348.*t605.*t726.*t729;
t2312 = t25.*t82.*t88.*t89.*t225.*t308.*t605.*t726.*t729;
t2313 = t25.*t82.*t88.*t89.*t199.*t350.*t605.*t726.*t729;
t2314 = t25.*t82.*t88.*t89.*t197.*t349.*t606.*t726.*t729;
t2315 = t25.*t82.*t88.*t89.*t197.*t350.*t606.*t726.*t729;
t2316 = t25.*t82.*t88.*t89.*t228.*t308.*t606.*t726.*t729;
t2317 = t25.*t82.*t88.*t89.*t200.*t348.*t606.*t726.*t729;
t2318 = t25.*t82.*t88.*t89.*t200.*t349.*t606.*t726.*t729;
t2319 = pT2.*t25.*t82.*t88.*t91.*t159.*t348.*t608.*t726.*t729;
t2320 = pT2.*t25.*t82.*t88.*t91.*t159.*t349.*t608.*t726.*t729;
t2321 = pT2.*t25.*t82.*t88.*t91.*t159.*t350.*t608.*t726.*t729;
t2322 = -pT1.*t25.*t82.*t88.*t91.*t160.*t308.*t726.*t729.*(t253-t478);
t2323 = t25.*t82.*t88.*t89.*t201.*t348.*t605.*t726.*t729;
t2324 = t25.*t82.*t88.*t89.*t201.*t349.*t605.*t726.*t729;
t2325 = t25.*t82.*t88.*t89.*t201.*t350.*t605.*t726.*t729;
t2326 = t25.*t82.*t88.*t89.*t231.*t308.*t606.*t726.*t729;
t2328 = -t25.*t82.*t88.*t89.*t198.*t478.*t726.*t729.*(t140-t400);
t2330 = -t25.*t82.*t88.*t89.*t199.*t478.*t726.*t729.*(t140-t400);
t2332 = -t25.*t82.*t88.*t89.*t496.*t726.*t728.*(t253-t478);
t2333 = t25.*t82.*t88.*t89.*t225.*t349.*t605.*t726.*t729;
t2334 = t25.*t82.*t88.*t89.*t225.*t350.*t605.*t726.*t729;
t2335 = t25.*t82.*t88.*t89.*t229.*t348.*t605.*t726.*t729;
t2336 = t25.*t82.*t88.*t89.*t229.*t349.*t605.*t726.*t729;
t2337 = t25.*t82.*t88.*t89.*t229.*t350.*t605.*t726.*t729;
t2339 = t25.*t82.*t88.*t89.*t228.*t348.*t606.*t726.*t729;
t2340 = t25.*t82.*t88.*t89.*t228.*t350.*t606.*t726.*t729;
t2341 = t25.*t82.*t88.*t89.*t230.*t348.*t606.*t726.*t729;
t2342 = t25.*t82.*t88.*t89.*t230.*t349.*t606.*t726.*t729;
t2343 = t25.*t82.*t88.*t89.*t230.*t350.*t606.*t726.*t729;
t2346 = -pT1.*t25.*t82.*t88.*t91.*t160.*t349.*t726.*t729.*(t253-t478);
t2347 = -pT1.*t25.*t82.*t88.*t91.*t160.*t350.*t726.*t729.*(t253-t478);
t2349 = t25.*t82.*t88.*t89.*t231.*t348.*t606.*t726.*t729;
t2350 = t25.*t82.*t88.*t89.*t231.*t349.*t606.*t726.*t729;
t2351 = t25.*t82.*t88.*t89.*t231.*t350.*t606.*t726.*t729;
t2356 = t25.*t82.*t88.*t208.*t308.*t348.*t527.*t726.*t730.*2.0;
t2357 = t25.*t82.*t88.*t208.*t308.*t349.*t527.*t726.*t730.*2.0;
t2358 = t25.*t82.*t88.*t210.*t308.*t348.*t527.*t726.*t730.*2.0;
t2359 = t25.*t82.*t88.*t208.*t308.*t350.*t527.*t726.*t730.*2.0;
t2360 = t25.*t82.*t88.*t210.*t308.*t349.*t527.*t726.*t730.*2.0;
t2361 = t25.*t82.*t88.*t210.*t308.*t350.*t527.*t726.*t730.*2.0;
t2363 = t25.*t82.*t88.*t89.*t201.*t478.*t726.*t729.*(t140-t400).*-2.0;
t2364 = t25.*t75.*t82.*t88.*t91.*t479.*t608.*t726.*t729;
t2372 = t25.*t82.*t88.*t201.*t208.*t427.*t527.*t726.*t730.*2.0;
t2373 = t25.*t82.*t88.*t201.*t210.*t427.*t527.*t726.*t730.*2.0;
t2374 = t25.*t82.*t88.*t208.*t348.*t349.*t527.*t726.*t730.*2.0;
t2375 = t25.*t82.*t88.*t208.*t348.*t350.*t527.*t726.*t730.*2.0;
t2376 = t25.*t82.*t88.*t210.*t348.*t349.*t527.*t726.*t730.*2.0;
t2378 = t25.*t82.*t88.*t208.*t349.*t350.*t527.*t726.*t730.*2.0;
t2379 = t25.*t82.*t88.*t210.*t348.*t350.*t527.*t726.*t730.*2.0;
t2380 = t25.*t82.*t88.*t210.*t349.*t350.*t527.*t726.*t730.*2.0;
t2382 = t25.*t82.*t88.*t89.*t231.*t479.*t726.*t729.*(t139-t399).*-2.0;
t2383 = -t25.*t75.*t82.*t88.*t91.*t478.*t726.*t729.*(t253-t478);
t2388 = t25.*t82.*t88.*t89.*t201.*t387.*t608.*t726.*t729;
t2391 = t25.*t82.*t88.*t208.*t231.*t427.*t527.*t726.*t730.*2.0;
t2392 = t25.*t82.*t88.*t210.*t231.*t427.*t527.*t726.*t730.*2.0;
t2397 = t25.*t82.*t88.*t89.*t294.*t427.*t726.*t729.*(t140-t400);
t2398 = pT2.*t25.*t82.*t88.*t608.*t726.*t729.*(t139-t399).*-2.0;
t2400 = -t25.*t82.*t88.*t89.*t308.*t478.*t726.*t729.*(t140-t400);
t2402 = -t25.*t82.*t88.*t89.*t201.*t386.*t726.*t729.*(t253-t478);
t2403 = t25.*t82.*t88.*t89.*t231.*t387.*t608.*t726.*t729;
t2407 = pT2.*t25.*t82.*t88.*t608.*t726.*t729.*(t139-t399).*2.0;
t2408 = pT1.*t25.*t82.*t88.*t726.*t729.*(t140-t400).*(t253-t478).*2.0;
t2412 = -t25.*t82.*t88.*t89.*t348.*t478.*t726.*t729.*(t140-t400);
t2419 = t25.*t82.*t88.*t89.*t198.*t427.*t605.*t726.*t729;
t2420 = t25.*t82.*t88.*t89.*t199.*t427.*t605.*t726.*t729;
t2421 = t25.*t82.*t88.*t89.*t197.*t427.*t606.*t726.*t729;
t2422 = t25.*t82.*t88.*t89.*t200.*t427.*t606.*t726.*t729;
t2423 = t25.*t82.*t88.*t91.*t159.*t479.*t608.*t726.*t729;
t2424 = t25.*t82.*t88.*t89.*t201.*t427.*t606.*t726.*t729;
t2425 = t25.*t82.*t88.*t208.*t308.*t427.*t527.*t726.*t730.*2.0;
t2426 = t25.*t82.*t88.*t210.*t308.*t427.*t527.*t726.*t730.*2.0;
t2427 = t25.*t82.*t88.*t89.*t308.*t479.*t726.*t729.*(t139-t399);
t2428 = t25.*t82.*t88.*t89.*t726.*t728.*(t140-t400).*(t253-t478);
t2430 = t25.*t82.*t88.*t90.*t726.*t728.*(t140-t400).*(t253-t478);
t2431 = t25.*t82.*t88.*t89.*t201.*t386.*t726.*t729.*(t253-t478);
t2432 = t25.*t82.*t88.*t89.*t225.*t427.*t605.*t726.*t729;
t2433 = t25.*t82.*t88.*t89.*t229.*t427.*t605.*t726.*t729;
t2434 = t25.*t82.*t88.*t89.*t228.*t427.*t606.*t726.*t729;
t2435 = t25.*t82.*t88.*t89.*t230.*t427.*t606.*t726.*t729;
t2436 = -t25.*t82.*t88.*t91.*t160.*t478.*t726.*t729.*(t253-t478);
t2437 = t25.*t82.*t88.*t89.*t231.*t427.*t605.*t726.*t729;
t2438 = t25.*t82.*t88.*t89.*t201.*t427.*t605.*t726.*t729.*2.0;
t2440 = -t2405;
t2441 = t25.*t82.*t88.*t208.*t348.*t427.*t527.*t726.*t730.*2.0;
t2442 = t25.*t82.*t88.*t208.*t349.*t427.*t527.*t726.*t730.*2.0;
t2443 = t25.*t82.*t88.*t210.*t348.*t427.*t527.*t726.*t730.*2.0;
t2444 = t25.*t82.*t88.*t208.*t350.*t427.*t527.*t726.*t730.*2.0;
t2445 = t25.*t82.*t88.*t210.*t349.*t427.*t527.*t726.*t730.*2.0;
t2447 = t25.*t82.*t88.*t210.*t350.*t427.*t527.*t726.*t730.*2.0;
t2448 = t25.*t82.*t88.*t89.*t348.*t479.*t726.*t729.*(t139-t399);
t2449 = t25.*t82.*t88.*t89.*t349.*t479.*t726.*t729.*(t139-t399);
t2450 = t25.*t82.*t88.*t89.*t349.*t478.*t726.*t729.*(t140-t400);
t2451 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t139-t399);
t2452 = t25.*t82.*t88.*t89.*t726.*t728.*(t150-t424).*(t253-t478);
t2453 = t25.*t82.*t88.*t89.*t231.*t386.*t726.*t729.*(t253-t478);
t2454 = t25.*t82.*t88.*t89.*t231.*t427.*t606.*t726.*t729.*2.0;
t2455 = t25.*t82.*t88.*t89.*t308.*t387.*t608.*t726.*t729;
t2458 = -pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t150-t424);
t2462 = pT2.*t25.*t82.*t88.*t89.*t588.*t608.*t726.*t729.*-2.0;
t2464 = -t25.*t61.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399);
t2471 = t25.*t82.*t88.*t89.*t348.*t387.*t608.*t726.*t729;
t2472 = t25.*t82.*t88.*t89.*t349.*t387.*t608.*t726.*t729;
t2473 = t25.*t82.*t88.*t89.*t350.*t387.*t608.*t726.*t729;
t2474 = pT1.*t25.*t82.*t88.*t89.*t726.*t728.*(t149-t423).*(t253-t478);
t2476 = t25.*t82.*t88.*t606.*t608.*t726.*t729.*2.0;
t2478 = pT2.*t25.*t82.*t88.*t89.*t588.*t608.*t726.*t729.*2.0;
t2479 = pT1.*t25.*t82.*t88.*t89.*t589.*t726.*t729.*(t253-t478).*2.0;
t2490 = -t25.*t82.*t88.*t89.*t350.*t386.*t726.*t729.*(t253-t478);
t2491 = t25.*t82.*t88.*t605.*t726.*t729.*(t253-t478).*-2.0;
t2492 = t25.*t82.*t88.*t89.*t308.*t427.*t605.*t726.*t729;
t2493 = t25.*t82.*t88.*t89.*t308.*t427.*t606.*t726.*t729;
t2494 = t25.*t35.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0;
t2495 = t25.*t82.*t88.*t605.*t726.*t729.*(t253-t478).*2.0;
t2496 = t25.*t82.*t88.*t89.*t348.*t427.*t605.*t726.*t729;
t2497 = t25.*t82.*t88.*t89.*t349.*t427.*t605.*t726.*t729;
t2498 = t25.*t82.*t88.*t89.*t350.*t427.*t605.*t726.*t729;
t2499 = t25.*t82.*t88.*t89.*t348.*t427.*t606.*t726.*t729;
t2500 = t25.*t82.*t88.*t89.*t349.*t427.*t606.*t726.*t729;
t2501 = t25.*t82.*t88.*t89.*t350.*t427.*t606.*t726.*t729;
t2502 = t25.*t82.*t88.*t90.*t606.*t608.*t726.*t728;
t2503 = t25.*t82.*t88.*t89.*t349.*t386.*t726.*t729.*(t253-t478);
t2511 = t25.*t82.*t88.*t89.*t387.*t427.*t608.*t726.*t729;
t2544 = t25.*t82.*t88.*t89.*t608.*t641.*t726.*t728;
t2545 = t25.*t82.*t88.*t90.*t608.*t641.*t726.*t728;
t2553 = t25.*t82.*t88.*t89.*t231.*t726.*t729.*(t140-t400).*(t253-t478);
t2554 = -t25.*t82.*t88.*t89.*t640.*t726.*t728.*(t253-t478);
t2555 = -t25.*t82.*t88.*t90.*t640.*t726.*t728.*(t253-t478);
t2558 = pT1.*t25.*t82.*t88.*t89.*t201.*t726.*t729.*(t140-t400).*(t253-t478);
t2559 = pT1.*t25.*t82.*t88.*t90.*t201.*t726.*t729.*(t140-t400).*(t253-t478);
t2562 = -t2533;
t2571 = t25.*t82.*t88.*t89.*t294.*t726.*t729.*(t140-t400).*(t253-t478);
t2572 = pT1.*t25.*t82.*t88.*t89.*t201.*t726.*t729.*(t149-t423).*(t253-t478);
t2573 = t25.*t82.*t88.*t90.*t294.*t726.*t729.*(t140-t400).*(t253-t478);
t2575 = pT1.*t25.*t82.*t88.*t89.*t201.*t726.*t729.*(t150-t424).*(t253-t478);
t2576 = -pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t150-t424);
t2592 = pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t139-t399);
t2593 = t25.*t82.*t88.*t89.*t294.*t726.*t729.*(t149-t423).*(t253-t478);
t2594 = t25.*t82.*t88.*t89.*t294.*t726.*t729.*(t150-t424).*(t253-t478);
t2599 = t25.*t82.*t88.*t89.*t308.*t726.*t729.*(t140-t400).*(t253-t478);
t2603 = -t2569;
t2605 = -pT2.*t25.*t82.*t88.*t90.*t308.*t608.*t726.*t729.*(t139-t399);
t2607 = -t2580;
t2609 = t25.*t82.*t88.*t89.*t308.*t608.*t726.*t729.*(t139-t399);
t2610 = t25.*t82.*t88.*t89.*t348.*t726.*t729.*(t140-t400).*(t253-t478);
t2611 = t25.*t82.*t88.*t89.*t349.*t726.*t729.*(t140-t400).*(t253-t478);
t2612 = t25.*t82.*t88.*t89.*t350.*t726.*t729.*(t140-t400).*(t253-t478);
t2613 = t25.*t82.*t88.*t89.*t201.*t606.*t608.*t726.*t729;
t2614 = t25.*t82.*t88.*t90.*t201.*t606.*t608.*t726.*t729;
t2617 = -t2589;
t2622 = -pT2.*t25.*t82.*t88.*t90.*t348.*t608.*t726.*t729.*(t139-t399);
t2624 = -pT2.*t25.*t82.*t88.*t90.*t349.*t608.*t726.*t729.*(t139-t399);
t2627 = pT1.*t25.*t82.*t88.*t90.*t308.*t726.*t729.*(t140-t400).*(t253-t478);
t2628 = -pT2.*t25.*t82.*t88.*t89.*t308.*t608.*t726.*t729.*(t149-t423);
t2629 = -pT2.*t25.*t82.*t88.*t89.*t308.*t608.*t726.*t729.*(t150-t424);
t2630 = t25.*t82.*t88.*t89.*t348.*t608.*t726.*t729.*(t139-t399);
t2631 = t25.*t82.*t88.*t89.*t349.*t608.*t726.*t729.*(t139-t399);
t2634 = t25.*t82.*t88.*t89.*t231.*t606.*t608.*t726.*t729;
t2635 = t25.*t82.*t88.*t90.*t231.*t606.*t608.*t726.*t729;
t2639 = pT1.*t25.*t82.*t88.*t90.*t348.*t726.*t729.*(t140-t400).*(t253-t478);
t2640 = -pT2.*t25.*t82.*t88.*t89.*t348.*t608.*t726.*t729.*(t149-t423);
t2643 = pT1.*t25.*t82.*t88.*t90.*t349.*t726.*t729.*(t140-t400).*(t253-t478);
t2644 = -pT2.*t25.*t82.*t88.*t89.*t349.*t608.*t726.*t729.*(t149-t423);
t2645 = pT1.*t25.*t82.*t88.*t89.*t308.*t726.*t729.*(t149-t423).*(t253-t478);
t2646 = pT1.*t25.*t82.*t88.*t90.*t350.*t726.*t729.*(t140-t400).*(t253-t478);
t2648 = -pT2.*t25.*t82.*t88.*t89.*t348.*t608.*t726.*t729.*(t150-t424);
t2650 = pT1.*t25.*t82.*t88.*t89.*t308.*t726.*t729.*(t150-t424).*(t253-t478);
t2651 = -pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t150-t424);
t2661 = pT1.*t25.*t82.*t88.*t89.*t348.*t726.*t729.*(t149-t423).*(t253-t478);
t2662 = pT1.*t25.*t82.*t88.*t89.*t349.*t726.*t729.*(t149-t423).*(t253-t478);
t2663 = pT1.*t25.*t82.*t88.*t89.*t350.*t726.*t729.*(t149-t423).*(t253-t478);
t2664 = pT1.*t25.*t82.*t88.*t89.*t348.*t726.*t729.*(t150-t424).*(t253-t478);
t2667 = pT1.*t25.*t82.*t88.*t89.*t349.*t726.*t729.*(t150-t424).*(t253-t478);
t2668 = pT1.*t25.*t82.*t88.*t89.*t350.*t726.*t729.*(t150-t424).*(t253-t478);
v2_alpha2 = ft_4({V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1000,t1001,t1002,t1003,t1004,t1009,t1010,t1011,t1012,t1017,t1018,t1019,t1020,t1023,t103,t1035,t1036,t1037,t1038,t1039,t1040,t1041,t1042,t1043,t1045,t1047,t1048,t1050,t1054,t1061,t1062,t1064,t1065,t1066,t1067,t1070,t1071,t1078,t1083,t1086,t1089,t1092,t1093,t1094,t1097,t1099,t1103,t1105,t1106,t1108,t1109,t1111,t1112,t1113,t1114,t1115,t1116,t1118,t1120,t1121,t1124,t1125,t1126,t1128,t1129,t1130,t1131,t1132,t1133,t1134,t1137,t1138,t1139,t1140,t1141,t1143,t1144,t1145,t1146,t1147,t1149,t115,t1155,t1158,t1160,t1161,t1162,t1163,t1164,t1169,t1172,t1173,t1177,t1178,t1182,t1183,t1184,t1185,t1191,t1192,t1193,t1194,t1195,t1196,t1197,t1199,t1204,t1206,t1212,t1213,t1219,t1220,t1222,t1224,t1225,t1226,t1227,t1228,t1231,t1232,t1233,t1235,t1236,t1237,t1238,t1239,t1242,t1248,t1255,t1260,t1262,t1264,t1266,t1267,t1268,t1269,t1270,t1271,t1272,t1273,t1277,t1280,t1282,t1286,t1290,t1292,t1294,t1295,t1298,t1299,t1300,t1301,t1302,t1303,t1304,t1305,t1306,t1307,t1309,t1311,t1312,t1313,t1314,t1321,t1322,t1326,t1327,t1328,t1331,t1332,t1333,t1334,t1335,t1336,t1338,t1339,t1340,t1341,t1342,t1343,t1344,t1345,t1346,t1347,t1348,t1349,t1350,t1351,t1352,t1354,t1358,t1360,t1362,t1363,t1364,t1366,t1367,t1368,t1370,t1371,t1372,t1373,t1374,t1375,t1376,t1377,t1378,t1379,t1380,t1383,t1384,t1385,t1386,t1387,t139,t1391,t1397,t1398,t1399,t140,t1400,t1401,t1402,t1403,t1407,t1408,t1409,t1410,t1411,t1412,t1413,t1414,t1415,t1418,t1421,t1423,t1425,t1432,t1434,t1436,t1437,t1438,t1439,t1443,t1444,t1447,t1455,t1456,t1457,t1458,t1459,t1461,t1463,t1464,t1465,t1466,t1467,t1468,t1469,t1472,t1474,t1475,t1476,t1477,t1478,t1486,t1487,t1488,t1489,t149,t1490,t1491,t1492,t1493,t1494,t1495,t1498,t150,t1500,t1504,t1506,t1507,t1508,t1509,t151,t1510,t1511,t1512,t1513,t1514,t1515,t1516,t1517,t1518,t152,t1520,t1521,t1523,t1524,t1525,t1526,t1527,t1528,t1530,t1531,t1532,t1533,t1534,t1536,t1537,t1541,t1542,t1543,t1544,t1545,t1549,t155,t1551,t1552,t1553,t1554,t1555,t1556,t1557,t1558,t1559,t156,t1561,t1562,t1563,t1564,t1565,t1566,t1567,t1568,t1569,t1570,t1571,t1572,t1575,t1576,t1577,t1578,t1579,t1580,t1581,t1582,t1583,t1584,t1585,t1586,t1587,t1588,t1589,t159,t1590,t1591,t1592,t1593,t1594,t1595,t1596,t1598,t1599,t160,t1600,t1601,t1602,t1603,t1604,t1605,t1606,t1607,t1609,t161,t1610,t1611,t1612,t1613,t1614,t1615,t1616,t1617,t162,t1621,t1622,t1623,t1624,t1625,t1626,t163,t1636,t1637,t1638,t164,t1640,t1647,t165,t1650,t1651,t1662,t1663,t1664,t1665,t1666,t1667,t1668,t1669,t1671,t1672,t1673,t1677,t1678,t1681,t1682,t1683,t1684,t1685,t1687,t1688,t1691,t1694,t1695,t1696,t1697,t1698,t1699,t1700,t1701,t1702,t1706,t1707,t1710,t1711,t1712,t1713,t1714,t1715,t1716,t1719,t172,t1723,t1726,t173,t1730,t1731,t1732,t1733,t174,t1745,t1746,t1747,t175,t1750,t1751,t1758,t1759,t176,t1762,t1763,t1765,t1766,t1767,t1768,t1769,t1770,t1772,t1773,t1774,t1777,t1778,t178,t1781,t1789,t179,t1792,t1794,t1796,t1797,t1798,t1799,t1802,t1804,t1805,t1806,t1820,t1821,t183,t1833,t1836,t1837,t1839,t184,t1840,t1842,t1843,t1846,t185,t1851,t1852,t1853,t1854,t1858,t186,t1862,t1865,t1867,t1868,t187,t1870,t1874,t1877,t188,t1880,t1881,t1883,t1884,t1887,t1888,t189,t1891,t1892,t1895,t1897,t1899,t190,t1900,t1901,t1902,t1907,t1909,t191,t1910,t1912,t1913,t1918,t192,t1922,t1928,t193,t1930,t1931,t1932,t1933,t1935,t1939,t194,t1940,t1941,t1943,t1944,t195,t1951,t1952,t1953,t1954,t1956,t1957,t1958,t1959,t196,t1960,t1961,t1962,t1963,t1964,t1966,t1967,t1968,t1969,t197,t1972,t1973,t1978,t1979,t198,t1980,t1983,t1986,t1988,t199,t1990,t1991,t1992,t1993,t1994,t1995,t1996,t1997,t1998,t1999,t200,t2000,t2003,t2004,t2005,t2006,t2007,t2008,t2009,t201,t2010,t2013,t2018,t2019,t202,t2020,t2028,t2029,t203,t2030,t2034,t2035,t2037,t2039,t204,t2040,t2041,t2044,t2047,t2048,t2049,t205,t2050,t2051,t2052,t2053,t2054,t2058,t2059,t207,t2071,t2072,t2075,t2078,t2079,t208,t2080,t2081,t2082,t2083,t2084,t2085,t2086,t2087,t2088,t209,t2090,t2091,t2092,t2093,t210,t2101,t2106,t2107,t2108,t2109,t211,t2110,t2111,t2112,t2113,t2114,t2116,t2117,t2118,t2119,t212,t2121,t2123,t2124,t2125,t2126,t2127,t2128,t213,t2133,t214,t2140,t2141,t2142,t2145,t2146,t2147,t2148,t2149,t215,t2150,t2151,t2153,t2154,t216,t2161,t2162,t2163,t2164,t2167,t2169,t217,t2170,t2172,t2173,t2174,t2175,t2178,t218,t2181,t2183,t2185,t2186,t2190,t2191,t2192,t2193,t2194,t2197,t2198,t2199,t2201,t2203,t2207,t2209,t2212,t2213,t2214,t2215,t2216,t2217,t2218,t2219,t2220,t2221,t2222,t2223,t2224,t2225,t2226,t2228,t2229,t223,t2230,t2231,t2236,t2237,t2239,t2242,t2244,t2245,t2246,t2247,t2248,t2249,t225,t2250,t2251,t2252,t2253,t2254,t2255,t2257,t2259,t226,t2260,t2261,t2262,t2263,t2264,t2266,t2267,t2269,t227,t2270,t2272,t2274,t2275,t2276,t2277,t228,t2281,t2283,t2284,t2285,t2287,t2288,t229,t2291,t2298,t2299,t230,t2300,t2301,t2302,t2303,t2306,t2308,t2309,t231,t2310,t2311,t2312,t2313,t2314,t2315,t2316,t2317,t2318,t2319,t232,t2320,t2321,t2322,t2323,t2324,t2325,t2326,t2328,t233,t2330,t2332,t2333,t2334,t2335,t2336,t2337,t2339,t2340,t2341,t2342,t2343,t2346,t2347,t2349,t2350,t2351,t2356,t2357,t2358,t2359,t2360,t2361,t2363,t2364,t237,t2372,t2373,t2374,t2375,t2376,t2378,t2379,t2380,t2382,t2383,t2387,t2388,t2391,t2392,t2397,t2398,t2400,t2402,t2403,t2406,t2407,t2408,t241,t2412,t2418,t2419,t2420,t2421,t2422,t2423,t2424,t2425,t2426,t2427,t2428,t243,t2430,t2431,t2432,t2433,t2434,t2435,t2436,t2437,t2438,t244,t2440,t2441,t2442,t2443,t2444,t2445,t2447,t2448,t2449,t245,t2450,t2451,t2452,t2453,t2454,t2455,t2458,t246,t2462,t2464,t247,t2471,t2472,t2473,t2474,t2476,t2478,t2479,t248,t249,t2490,t2491,t2492,t2493,t2494,t2495,t2496,t2497,t2498,t2499,t25,t250,t2500,t2501,t2502,t2503,t2505,t2507,t251,t2511,t2518,t2519,t252,t2520,t2521,t2522,t2523,t253,t2532,t2533,t2534,t2536,t2538,t2543,t2544,t2545,t255,t2553,t2554,t2555,t2558,t2559,t256,t2562,t2563,t2564,t2565,t2566,t2567,t2568,t257,t2570,t2571,t2572,t2573,t2575,t2576,t2577,t2578,t2579,t258,t2581,t2582,t2587,t2588,t259,t2590,t2592,t2593,t2594,t2599,t26,t2603,t2605,t2607,t2609,t2610,t2611,t2612,t2613,t2614,t2617,t2619,t262,t2622,t2624,t2627,t2628,t2629,t263,t2630,t2631,t2634,t2635,t2639,t264,t2640,t2643,t2644,t2645,t2646,t2648,t2650,t2651,t2652,t266,t2661,t2662,t2663,t2664,t2667,t2668,t267,t268,t2689,t269,t27,t270,t2700,t2712,t2713,t272,t273,t274,t275,t276,t277,t279,t2808,t2820,t2862,t2868,t2877,t2884,t2885,t2886,t2891,t2899,t29,t2900,t2901,t2902,t2903,t2904,t2905,t2906,t2908,t2913,t2916,t2917,t2918,t2921,t2924,t2925,t2926,t2928,t2930,t2935,t2938,t2939,t294,t2940,t2941,t2942,t2943,t2944,t2945,t2946,t2947,t2948,t2949,t2954,t2956,t296,t297,t2970,t2971,t2972,t2977,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t331,t341,t343,t344,t345,t346,t348,t349,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t496,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t540,t542,t543,t548,t549,t55,t551,t552,t555,t556,t557,t570,t571,t576,t58,t587,t588,t59,t592,t596,t598,t599,t6,t60,t602,t605,t606,t608,t61,t617,t618,t619,t621,t622,t63,t631,t632,t633,t64,t640,t641,t650,t653,t654,t655,t657,t659,t66,t660,t662,t666,t671,t675,t676,t681,t682,t683,t686,t687,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t714,t715,t716,t717,t718,t719,t720,t725,t726,t727,t728,t729,t730,t731,t732,t733,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t752,t754,t755,t757,t765,t766,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t791,t792,t793,t794,t796,t797,t800,t801,t803,t804,t806,t807,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t85,t854,t855,t856,t857,t859,t86,t861,t862,t863,t864,t865,t866,t867,t869,t87,t873,t876,t877,t879,t88,t880,t882,t883,t884,t887,t888,t89,t890,t891,t892,t893,t894,t898,t899,t90,t900,t906,t91,t910,t911,t912,t915,t919,t92,t920,t921,t924,t927,t928,t93,t932,t933,t939,t940,t941,t944,t948,t949,t950,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t989,t990,t993,t994,t995,t996,t997,t999});
end

function v2_alpha2 = ft_4(ct)
[V2,V3,V4,d2Xd4,d4V1,d6Xd1,d6Xd2,d6Xd3,dstx,dsty,o1,o2,o3,ol1,ol2,ol3,pT1,pT2,pT3,q0,q1,q2,q3,t1000,t1001,t1002,t1003,t1004,t1009,t1010,t1011,t1012,t1017,t1018,t1019,t1020,t1023,t103,t1035,t1036,t1037,t1038,t1039,t1040,t1041,t1042,t1043,t1045,t1047,t1048,t1050,t1054,t1061,t1062,t1064,t1065,t1066,t1067,t1070,t1071,t1078,t1083,t1086,t1089,t1092,t1093,t1094,t1097,t1099,t1103,t1105,t1106,t1108,t1109,t1111,t1112,t1113,t1114,t1115,t1116,t1118,t1120,t1121,t1124,t1125,t1126,t1128,t1129,t1130,t1131,t1132,t1133,t1134,t1137,t1138,t1139,t1140,t1141,t1143,t1144,t1145,t1146,t1147,t1149,t115,t1155,t1158,t1160,t1161,t1162,t1163,t1164,t1169,t1172,t1173,t1177,t1178,t1182,t1183,t1184,t1185,t1191,t1192,t1193,t1194,t1195,t1196,t1197,t1199,t1204,t1206,t1212,t1213,t1219,t1220,t1222,t1224,t1225,t1226,t1227,t1228,t1231,t1232,t1233,t1235,t1236,t1237,t1238,t1239,t1242,t1248,t1255,t1260,t1262,t1264,t1266,t1267,t1268,t1269,t1270,t1271,t1272,t1273,t1277,t1280,t1282,t1286,t1290,t1292,t1294,t1295,t1298,t1299,t1300,t1301,t1302,t1303,t1304,t1305,t1306,t1307,t1309,t1311,t1312,t1313,t1314,t1321,t1322,t1326,t1327,t1328,t1331,t1332,t1333,t1334,t1335,t1336,t1338,t1339,t1340,t1341,t1342,t1343,t1344,t1345,t1346,t1347,t1348,t1349,t1350,t1351,t1352,t1354,t1358,t1360,t1362,t1363,t1364,t1366,t1367,t1368,t1370,t1371,t1372,t1373,t1374,t1375,t1376,t1377,t1378,t1379,t1380,t1383,t1384,t1385,t1386,t1387,t139,t1391,t1397,t1398,t1399,t140,t1400,t1401,t1402,t1403,t1407,t1408,t1409,t1410,t1411,t1412,t1413,t1414,t1415,t1418,t1421,t1423,t1425,t1432,t1434,t1436,t1437,t1438,t1439,t1443,t1444,t1447,t1455,t1456,t1457,t1458,t1459,t1461,t1463,t1464,t1465,t1466,t1467,t1468,t1469,t1472,t1474,t1475,t1476,t1477,t1478,t1486,t1487,t1488,t1489,t149,t1490,t1491,t1492,t1493,t1494,t1495,t1498,t150,t1500,t1504,t1506,t1507,t1508,t1509,t151,t1510,t1511,t1512,t1513,t1514,t1515,t1516,t1517,t1518,t152,t1520,t1521,t1523,t1524,t1525,t1526,t1527,t1528,t1530,t1531,t1532,t1533,t1534,t1536,t1537,t1541,t1542,t1543,t1544,t1545,t1549,t155,t1551,t1552,t1553,t1554,t1555,t1556,t1557,t1558,t1559,t156,t1561,t1562,t1563,t1564,t1565,t1566,t1567,t1568,t1569,t1570,t1571,t1572,t1575,t1576,t1577,t1578,t1579,t1580,t1581,t1582,t1583,t1584,t1585,t1586,t1587,t1588,t1589,t159,t1590,t1591,t1592,t1593,t1594,t1595,t1596,t1598,t1599,t160,t1600,t1601,t1602,t1603,t1604,t1605,t1606,t1607,t1609,t161,t1610,t1611,t1612,t1613,t1614,t1615,t1616,t1617,t162,t1621,t1622,t1623,t1624,t1625,t1626,t163,t1636,t1637,t1638,t164,t1640,t1647,t165,t1650,t1651,t1662,t1663,t1664,t1665,t1666,t1667,t1668,t1669,t1671,t1672,t1673,t1677,t1678,t1681,t1682,t1683,t1684,t1685,t1687,t1688,t1691,t1694,t1695,t1696,t1697,t1698,t1699,t1700,t1701,t1702,t1706,t1707,t1710,t1711,t1712,t1713,t1714,t1715,t1716,t1719,t172,t1723,t1726,t173,t1730,t1731,t1732,t1733,t174,t1745,t1746,t1747,t175,t1750,t1751,t1758,t1759,t176,t1762,t1763,t1765,t1766,t1767,t1768,t1769,t1770,t1772,t1773,t1774,t1777,t1778,t178,t1781,t1789,t179,t1792,t1794,t1796,t1797,t1798,t1799,t1802,t1804,t1805,t1806,t1820,t1821,t183,t1833,t1836,t1837,t1839,t184,t1840,t1842,t1843,t1846,t185,t1851,t1852,t1853,t1854,t1858,t186,t1862,t1865,t1867,t1868,t187,t1870,t1874,t1877,t188,t1880,t1881,t1883,t1884,t1887,t1888,t189,t1891,t1892,t1895,t1897,t1899,t190,t1900,t1901,t1902,t1907,t1909,t191,t1910,t1912,t1913,t1918,t192,t1922,t1928,t193,t1930,t1931,t1932,t1933,t1935,t1939,t194,t1940,t1941,t1943,t1944,t195,t1951,t1952,t1953,t1954,t1956,t1957,t1958,t1959,t196,t1960,t1961,t1962,t1963,t1964,t1966,t1967,t1968,t1969,t197,t1972,t1973,t1978,t1979,t198,t1980,t1983,t1986,t1988,t199,t1990,t1991,t1992,t1993,t1994,t1995,t1996,t1997,t1998,t1999,t200,t2000,t2003,t2004,t2005,t2006,t2007,t2008,t2009,t201,t2010,t2013,t2018,t2019,t202,t2020,t2028,t2029,t203,t2030,t2034,t2035,t2037,t2039,t204,t2040,t2041,t2044,t2047,t2048,t2049,t205,t2050,t2051,t2052,t2053,t2054,t2058,t2059,t207,t2071,t2072,t2075,t2078,t2079,t208,t2080,t2081,t2082,t2083,t2084,t2085,t2086,t2087,t2088,t209,t2090,t2091,t2092,t2093,t210,t2101,t2106,t2107,t2108,t2109,t211,t2110,t2111,t2112,t2113,t2114,t2116,t2117,t2118,t2119,t212,t2121,t2123,t2124,t2125,t2126,t2127,t2128,t213,t2133,t214,t2140,t2141,t2142,t2145,t2146,t2147,t2148,t2149,t215,t2150,t2151,t2153,t2154,t216,t2161,t2162,t2163,t2164,t2167,t2169,t217,t2170,t2172,t2173,t2174,t2175,t2178,t218,t2181,t2183,t2185,t2186,t2190,t2191,t2192,t2193,t2194,t2197,t2198,t2199,t2201,t2203,t2207,t2209,t2212,t2213,t2214,t2215,t2216,t2217,t2218,t2219,t2220,t2221,t2222,t2223,t2224,t2225,t2226,t2228,t2229,t223,t2230,t2231,t2236,t2237,t2239,t2242,t2244,t2245,t2246,t2247,t2248,t2249,t225,t2250,t2251,t2252,t2253,t2254,t2255,t2257,t2259,t226,t2260,t2261,t2262,t2263,t2264,t2266,t2267,t2269,t227,t2270,t2272,t2274,t2275,t2276,t2277,t228,t2281,t2283,t2284,t2285,t2287,t2288,t229,t2291,t2298,t2299,t230,t2300,t2301,t2302,t2303,t2306,t2308,t2309,t231,t2310,t2311,t2312,t2313,t2314,t2315,t2316,t2317,t2318,t2319,t232,t2320,t2321,t2322,t2323,t2324,t2325,t2326,t2328,t233,t2330,t2332,t2333,t2334,t2335,t2336,t2337,t2339,t2340,t2341,t2342,t2343,t2346,t2347,t2349,t2350,t2351,t2356,t2357,t2358,t2359,t2360,t2361,t2363,t2364,t237,t2372,t2373,t2374,t2375,t2376,t2378,t2379,t2380,t2382,t2383,t2387,t2388,t2391,t2392,t2397,t2398,t2400,t2402,t2403,t2406,t2407,t2408,t241,t2412,t2418,t2419,t2420,t2421,t2422,t2423,t2424,t2425,t2426,t2427,t2428,t243,t2430,t2431,t2432,t2433,t2434,t2435,t2436,t2437,t2438,t244,t2440,t2441,t2442,t2443,t2444,t2445,t2447,t2448,t2449,t245,t2450,t2451,t2452,t2453,t2454,t2455,t2458,t246,t2462,t2464,t247,t2471,t2472,t2473,t2474,t2476,t2478,t2479,t248,t249,t2490,t2491,t2492,t2493,t2494,t2495,t2496,t2497,t2498,t2499,t25,t250,t2500,t2501,t2502,t2503,t2505,t2507,t251,t2511,t2518,t2519,t252,t2520,t2521,t2522,t2523,t253,t2532,t2533,t2534,t2536,t2538,t2543,t2544,t2545,t255,t2553,t2554,t2555,t2558,t2559,t256,t2562,t2563,t2564,t2565,t2566,t2567,t2568,t257,t2570,t2571,t2572,t2573,t2575,t2576,t2577,t2578,t2579,t258,t2581,t2582,t2587,t2588,t259,t2590,t2592,t2593,t2594,t2599,t26,t2603,t2605,t2607,t2609,t2610,t2611,t2612,t2613,t2614,t2617,t2619,t262,t2622,t2624,t2627,t2628,t2629,t263,t2630,t2631,t2634,t2635,t2639,t264,t2640,t2643,t2644,t2645,t2646,t2648,t2650,t2651,t2652,t266,t2661,t2662,t2663,t2664,t2667,t2668,t267,t268,t2689,t269,t27,t270,t2700,t2712,t2713,t272,t273,t274,t275,t276,t277,t279,t2808,t2820,t2862,t2868,t2877,t2884,t2885,t2886,t2891,t2899,t29,t2900,t2901,t2902,t2903,t2904,t2905,t2906,t2908,t2913,t2916,t2917,t2918,t2921,t2924,t2925,t2926,t2928,t2930,t2935,t2938,t2939,t294,t2940,t2941,t2942,t2943,t2944,t2945,t2946,t2947,t2948,t2949,t2954,t2956,t296,t297,t2970,t2971,t2972,t2977,t300,t302,t303,t304,t305,t308,t309,t31,t310,t311,t312,t313,t314,t319,t320,t321,t322,t324,t325,t331,t341,t343,t344,t345,t346,t348,t349,t350,t353,t355,t356,t357,t358,t359,t36,t360,t367,t369,t371,t373,t376,t379,t38,t380,t381,t382,t383,t384,t385,t386,t387,t388,t39,t394,t399,t4,t40,t400,t401,t402,t403,t405,t406,t407,t408,t409,t41,t410,t415,t416,t417,t418,t419,t421,t423,t424,t425,t426,t427,t428,t429,t43,t430,t431,t432,t433,t434,t435,t436,t437,t438,t439,t44,t440,t441,t442,t443,t445,t446,t447,t450,t451,t452,t453,t455,t456,t457,t459,t462,t463,t464,t465,t466,t467,t469,t47,t470,t471,t472,t473,t474,t475,t477,t478,t479,t48,t480,t481,t482,t483,t492,t496,t498,t499,t500,t501,t504,t505,t507,t509,t51,t512,t514,t515,t518,t52,t524,t525,t526,t527,t528,t529,t532,t533,t534,t535,t540,t542,t543,t548,t549,t55,t551,t552,t555,t556,t557,t570,t571,t576,t58,t587,t588,t59,t592,t596,t598,t599,t6,t60,t602,t605,t606,t608,t61,t617,t618,t619,t621,t622,t63,t631,t632,t633,t64,t640,t641,t650,t653,t654,t655,t657,t659,t66,t660,t662,t666,t671,t675,t676,t681,t682,t683,t686,t687,t690,t691,t693,t694,t695,t696,t697,t698,t699,t701,t702,t703,t704,t705,t706,t707,t708,t709,t710,t714,t715,t716,t717,t718,t719,t720,t725,t726,t727,t728,t729,t730,t731,t732,t733,t736,t737,t738,t739,t740,t741,t742,t743,t744,t745,t746,t747,t748,t749,t75,t751,t752,t754,t755,t757,t765,t766,t768,t769,t770,t771,t772,t773,t775,t776,t777,t779,t781,t783,t786,t788,t789,t791,t792,t793,t794,t796,t797,t800,t801,t803,t804,t806,t807,t812,t813,t814,t816,t817,t82,t822,t823,t824,t826,t831,t832,t835,t837,t840,t845,t846,t847,t848,t85,t854,t855,t856,t857,t859,t86,t861,t862,t863,t864,t865,t866,t867,t869,t87,t873,t876,t877,t879,t88,t880,t882,t883,t884,t887,t888,t89,t890,t891,t892,t893,t894,t898,t899,t90,t900,t906,t91,t910,t911,t912,t915,t919,t92,t920,t921,t924,t927,t928,t93,t932,t933,t939,t940,t941,t944,t948,t949,t950,t951,t952,t953,t954,t955,t957,t958,t959,t960,t961,t962,t964,t965,t966,t967,t968,t969,t97,t970,t971,t972,t974,t975,t976,t977,t978,t979,t98,t980,t982,t983,t984,t985,t986,t987,t989,t990,t993,t994,t995,t996,t997,t999] = ct{:};
t2677 = pT2.*t25.*t82.*t88.*t89.*t349.*t608.*t726.*t729.*(t150-t424);
t2680 = t25.*t82.*t88.*t89.*t201.*t608.*t641.*t726.*t729;
t2681 = t25.*t82.*t88.*t89.*t231.*t605.*t726.*t729.*(t253-t478);
t2683 = t25.*t82.*t88.*t89.*t308.*t606.*t608.*t726.*t729;
t2684 = t25.*t82.*t88.*t90.*t308.*t606.*t608.*t726.*t729;
t2691 = t25.*t82.*t88.*t89.*t427.*t726.*t729.*(t140-t400).*(t253-t478);
t2693 = -t25.*t82.*t88.*t90.*t308.*t605.*t726.*t729.*(t253-t478);
t2694 = t25.*t82.*t88.*t89.*t348.*t606.*t608.*t726.*t729;
t2695 = t25.*t82.*t88.*t89.*t349.*t606.*t608.*t726.*t729;
t2696 = t25.*t82.*t88.*t90.*t348.*t606.*t608.*t726.*t729;
t2697 = t25.*t82.*t88.*t89.*t350.*t606.*t608.*t726.*t729;
t2698 = t25.*t82.*t88.*t90.*t349.*t606.*t608.*t726.*t729;
t2699 = t25.*t82.*t88.*t90.*t350.*t606.*t608.*t726.*t729;
t2701 = t25.*t82.*t88.*t89.*t478.*t726.*t729.*(t140-t400).*(t253-t478);
t2702 = -t25.*t82.*t88.*t89.*t231.*t640.*t726.*t729.*(t253-t478);
t2706 = -t25.*t82.*t88.*t90.*t348.*t605.*t726.*t729.*(t253-t478);
t2708 = -t25.*t82.*t88.*t90.*t349.*t605.*t726.*t729.*(t253-t478);
t2711 = -t2689;
t2714 = t25.*t82.*t88.*t89.*t201.*t294.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2716 = t25.*t82.*t88.*t89.*t308.*t605.*t726.*t729.*(t253-t478);
t2722 = t25.*t82.*t88.*t89.*t308.*t608.*t641.*t726.*t729;
t2723 = t25.*t82.*t88.*t89.*t348.*t605.*t726.*t729.*(t253-t478);
t2724 = t25.*t82.*t88.*t89.*t349.*t605.*t726.*t729.*(t253-t478);
t2727 = -t2713;
t2728 = -t25.*t82.*t88.*t89.*t308.*t640.*t726.*t729.*(t253-t478);
t2729 = t25.*t82.*t88.*t89.*t348.*t608.*t641.*t726.*t729;
t2730 = t25.*t82.*t88.*t89.*t349.*t608.*t641.*t726.*t729;
t2731 = t25.*t82.*t88.*t89.*t350.*t608.*t641.*t726.*t729;
t2733 = t25.*t82.*t88.*t89.*t427.*t606.*t608.*t726.*t729;
t2735 = -t25.*t82.*t88.*t89.*t349.*t640.*t726.*t729.*(t253-t478);
t2736 = -t25.*t82.*t88.*t89.*t350.*t640.*t726.*t729.*(t253-t478);
t2737 = t25.*t82.*t88.*t89.*t252.*t348.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2741 = t25.*t82.*t88.*t89.*t252.*t308.*t608.*t726.*t730.*(t139-t399).*2.0;
t2742 = pT1.*t25.*t82.*t88.*t89.*t201.*t308.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2744 = t25.*t82.*t88.*t89.*t201.*t231.*t606.*t608.*t726.*t730.*2.0;
t2749 = t25.*t82.*t88.*t89.*t252.*t349.*t608.*t726.*t730.*(t139-t399).*2.0;
t2751 = pT2.*t25.*t82.*t88.*t89.*t231.*t308.*t608.*t726.*t730.*(t139-t399).*2.0;
t2752 = pT1.*t25.*t82.*t88.*t89.*t201.*t348.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2753 = pT1.*t25.*t82.*t88.*t89.*t201.*t349.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2754 = pT1.*t25.*t82.*t88.*t89.*t201.*t350.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2755 = t25.*t82.*t88.*t89.*t294.*t308.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2759 = pT2.*t25.*t82.*t88.*t89.*t231.*t348.*t608.*t726.*t730.*(t139-t399).*2.0;
t2760 = pT2.*t25.*t82.*t88.*t89.*t231.*t349.*t608.*t726.*t730.*(t139-t399).*2.0;
t2761 = t25.*t82.*t88.*t89.*t294.*t348.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2763 = t25.*t82.*t88.*t89.*t294.*t349.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2764 = t25.*t82.*t88.*t89.*t294.*t350.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2769 = pT2.*t25.*t82.*t88.*t89.*t308.*t350.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2770 = t25.*t82.*t88.*t89.*t201.*t308.*t606.*t608.*t726.*t730.*2.0;
t2771 = t25.*t82.*t88.*t89.*t427.*t608.*t641.*t726.*t729;
t2773 = pT2.*t25.*t82.*t88.*t89.*t348.*t349.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2775 = pT2.*t25.*t82.*t88.*t89.*t308.*t348.*t608.*t726.*t730.*(t139-t399).*2.0;
t2777 = pT2.*t25.*t82.*t88.*t89.*t308.*t349.*t608.*t726.*t730.*(t139-t399).*2.0;
t2779 = pT1.*t25.*t82.*t88.*t89.*t308.*t348.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2780 = pT1.*t25.*t82.*t88.*t89.*t308.*t349.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2781 = pT1.*t25.*t82.*t88.*t89.*t308.*t350.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2783 = t25.*t82.*t88.*t89.*t201.*t348.*t606.*t608.*t726.*t730.*2.0;
t2784 = t25.*t82.*t88.*t89.*t201.*t349.*t606.*t608.*t726.*t730.*2.0;
t2785 = t25.*t82.*t88.*t89.*t201.*t350.*t606.*t608.*t726.*t730.*2.0;
t2786 = t25.*t82.*t88.*t89.*t231.*t308.*t606.*t608.*t726.*t730.*2.0;
t2788 = -t25.*t82.*t88.*t89.*t427.*t640.*t726.*t729.*(t253-t478);
t2790 = t25.*t82.*t88.*t89.*t201.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2792 = pT2.*t25.*t82.*t88.*t89.*t348.*t350.*t608.*t726.*t730.*(t139-t399).*2.0;
t2793 = pT1.*t25.*t82.*t88.*t89.*t348.*t349.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2794 = pT1.*t25.*t82.*t88.*t89.*t348.*t350.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2796 = pT1.*t25.*t82.*t88.*t89.*t349.*t350.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2798 = t25.*t82.*t88.*t89.*t201.*t348.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2802 = t25.*t82.*t88.*t89.*t201.*t308.*t605.*t726.*t730.*(t253-t478).*2.0;
t2803 = t25.*t82.*t88.*t89.*t231.*t348.*t606.*t608.*t726.*t730.*2.0;
t2805 = t25.*t82.*t88.*t89.*t231.*t349.*t606.*t608.*t726.*t730.*2.0;
t2806 = t25.*t82.*t88.*t89.*t231.*t350.*t606.*t608.*t726.*t730.*2.0;
t2809 = t25.*t82.*t88.*t89.*t294.*t427.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2812 = pT2.*t2808;
t2816 = t25.*t82.*t88.*t89.*t201.*t349.*t605.*t726.*t730.*(t253-t478).*2.0;
t2818 = t25.*t82.*t88.*t89.*t231.*t308.*t605.*t726.*t730.*(t253-t478).*2.0;
t2822 = pT1.*t2820;
t2823 = t25.*t82.*t88.*t89.*t231.*t348.*t605.*t726.*t730.*(t253-t478).*2.0;
t2824 = t25.*t82.*t88.*t89.*t231.*t349.*t605.*t726.*t730.*(t253-t478).*2.0;
t2827 = t25.*t82.*t88.*t89.*t308.*t479.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2828 = t25.*t82.*t88.*t89.*t308.*t348.*t606.*t608.*t726.*t730.*2.0;
t2829 = t25.*t82.*t88.*t89.*t308.*t349.*t606.*t608.*t726.*t730.*2.0;
t2830 = t25.*t82.*t88.*t89.*t308.*t350.*t606.*t608.*t726.*t730.*2.0;
t2832 = t25.*t82.*t88.*t89.*t348.*t479.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2833 = t25.*t82.*t88.*t89.*t349.*t479.*t608.*t726.*t730.*(t139-t399).*-2.0;
t2836 = t25.*t82.*t88.*t89.*t308.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2837 = t25.*t82.*t88.*t89.*t201.*t427.*t606.*t608.*t726.*t730.*2.0;
t2840 = t25.*t82.*t88.*t89.*t308.*t350.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2841 = t25.*t82.*t88.*t89.*t348.*t349.*t606.*t608.*t726.*t730.*2.0;
t2842 = t25.*t82.*t88.*t89.*t348.*t350.*t606.*t608.*t726.*t730.*2.0;
t2844 = t25.*t82.*t88.*t89.*t349.*t350.*t606.*t608.*t726.*t730.*2.0;
t2848 = t25.*t82.*t88.*t89.*t348.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2849 = t25.*t82.*t88.*t89.*t349.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2850 = t25.*t82.*t88.*t89.*t350.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
t2853 = t25.*t82.*t88.*t89.*t231.*t427.*t606.*t608.*t726.*t730.*2.0;
t2854 = t25.*t82.*t88.*t89.*t348.*t349.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2856 = t25.*t82.*t88.*t89.*t308.*t348.*t605.*t726.*t730.*(t253-t478).*2.0;
t2858 = t25.*t82.*t88.*t89.*t308.*t349.*t605.*t726.*t730.*(t253-t478).*2.0;
t2867 = t25.*t82.*t88.*t89.*t348.*t350.*t605.*t726.*t730.*(t253-t478).*2.0;
t2869 = -t2862;
t2870 = t25.*t82.*t88.*t89.*t308.*t427.*t606.*t608.*t726.*t730.*2.0;
t2872 = t25.*t82.*t88.*t89.*t308.*t427.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2873 = t25.*t82.*t88.*t89.*t348.*t427.*t606.*t608.*t726.*t730.*2.0;
t2874 = t25.*t82.*t88.*t89.*t349.*t427.*t606.*t608.*t726.*t730.*2.0;
t2875 = t25.*t82.*t88.*t89.*t350.*t427.*t606.*t608.*t726.*t730.*2.0;
t2878 = t25.*t82.*t88.*t89.*t348.*t427.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2879 = t25.*t82.*t88.*t89.*t349.*t427.*t605.*t726.*t730.*(t253-t478).*-2.0;
t2892 = -t2884;
t2895 = -t2891;
t2910 = -t2904;
t2912 = -t2906;
t2922 = -t2918;
t2933 = t376+t446+t662+t666+t718+t835+t997+t1533+t1647;
t2953 = t950+t1054+t1158+t1307+t1910+t2030;
t2955 = t927+t1099+t1239+t1282+t1865+t1988;
t2957 = t898+t1086+t1238+t1305+t1909+t2029;
t2958 = t944+t1050+t1178+t1306+t1935+t2114;
t1223 = -t1191;
t1394 = -t1331;
t1395 = -t1332;
t1396 = -t1333;
t1420 = -t1362;
t1422 = -t1375;
t1427 = -t1377;
t1446 = -t1397;
t1449 = -t1402;
t1450 = -t1403;
t1451 = -t1408;
t1452 = -t1409;
t1470 = -t1438;
t1473 = -t1467;
t1539 = -t1486;
t1546 = -t1491;
t1547 = -t1493;
t1560 = -t1515;
t1573 = -t1544;
t1574 = -t1545;
t1597 = -t1558;
t1608 = -t1566;
t1618 = -t1572;
t1627 = -t1575;
t1630 = -t1583;
t1632 = -t1585;
t1634 = -t1592;
t1652 = -t1623;
t1654 = -t1625;
t1656 = -t1600;
t1657 = -t1602;
t1658 = -t1604;
t1659 = -t1610;
t1661 = -t1613;
t1689 = -t1665;
t1727 = -t1694;
t1735 = pT1.*t89.*t1625;
t1736 = pT2.*t89.*t1626;
t1737 = q0.*t89.*t1625;
t1739 = q2.*t89.*t1625;
t1740 = q3.*t89.*t1625;
t1741 = q0.*t89.*t1626;
t1742 = q1.*t89.*t1626;
t1743 = q2.*t89.*t1626;
t1753 = -t1710;
t1785 = pT2.*t1770;
t1787 = pT1.*t1772;
t1793 = pT1.*t1774;
t1822 = pT2.*t1798;
t1826 = pT2.*t1799;
t1838 = pT2.*t1802;
t1845 = pT2.*t1839;
t1894 = pT1.*t1880;
t1915 = pT1.*t1892;
t1926 = -t1843;
t2012 = -t1944;
t2031 = -t1952;
t2032 = -t1953;
t2068 = -t1994;
t2069 = -t1996;
t2070 = -t2000;
t2129 = -t2078;
t2138 = -t2086;
t2156 = -t2108;
t2157 = -t2109;
t2158 = -t2110;
t2159 = -t2113;
t2258 = -t2194;
t2265 = -t2225;
t2278 = -t2218;
t2279 = -t2221;
t2282 = -t2259;
t2296 = -t2254;
t2297 = -t2255;
t2304 = -t2281;
t2344 = -t2301;
t2365 = -t2309;
t2367 = -t2316;
t2369 = -t2320;
t2381 = -t2359;
t2384 = -t2340;
t2385 = -t2342;
t2386 = -t2351;
t2394 = -t2374;
t2456 = pT1.*t2430;
t2460 = -t2442;
t2467 = -t2428;
t2475 = pT1.*t2452;
t2480 = q0.*t89.*t2407;
t2481 = q2.*t89.*t2407;
t2482 = q3.*t89.*t2407;
t2483 = q0.*t89.*t2408;
t2484 = q1.*t89.*t2408;
t2485 = q2.*t89.*t2408;
t2486 = q3.*t89.*t2408;
t2510 = -t2499;
t2512 = pT1.*t89.*t2476;
t2513 = pT2.*t89.*t2476;
t2514 = q0.*t89.*t2476;
t2515 = q1.*t89.*t2476;
t2516 = q2.*t89.*t2476;
t2517 = q3.*t89.*t2476;
t2525 = pT1.*t89.*t2491;
t2527 = q0.*t89.*t2491;
t2528 = q1.*t89.*t2491;
t2539 = pT1.*t89.*t2495;
t2540 = q0.*t89.*t2495;
t2541 = q2.*t89.*t2495;
t2542 = q3.*t89.*t2495;
t2583 = -t2553;
t2626 = pT1.*t2599;
t2636 = pT1.*t2610;
t2637 = pT2.*t2609;
t2638 = pT1.*t2611;
t2642 = pT1.*t2612;
t2654 = -t2611;
t2657 = pT2.*t2630;
t2658 = pT2.*t2631;
t2673 = -t2643;
t2688 = -t2667;
t2720 = -t2698;
t2745 = -t2729;
t2756 = -t2742;
t2762 = -t2752;
t2766 = -t2761;
t2787 = -t2770;
t2797 = -t2781;
t2804 = -t2783;
t2810 = -t2793;
t2819 = -t2803;
t2831 = -t2822;
t2845 = -t2830;
t2860 = -t2841;
t2864 = -t2849;
t2883 = -t2874;
t2983 = t442+t515+t745+t755+t848+t996+t1380+t1552+t1572+t1706+t1868+t2174+t2451+t2592+t2681;
t2961 = t1446+t1787+t1962+t2007+t2642+t2697;
t2962 = t1401+t1826+t1973+t1992+t2637+t2716;
t2963 = t1398+t1915+t1972+t2069+t2626+t2683;
t2964 = t1374+t1822+t1958+t2008+t2658+t2724;
t2965 = t1371+t1874+t2005+t2068+t2638+t2695;
t2966 = t1422+t1785+t1990+t2006+t2657+t2723;
t2978 = t1603+t1608+t2181+t2229+t2312+t2335+t2358+t2775+t2856;
t2980 = t1578+t1656+t2201+t2270+t2318+t2378+t2384+t2796+t2844;
t2982 = t263+t371+t441+t737+t757+t832+t984+t1452+t1500+t1615+t1618+t1820+t2175+t2467+t2558+t2613;
t2984 = t161+t369+t418+t443+t465+t716+t800+t831+t995+t1379+t1528+t1636+t1867+t1894+t2246+t2544+t2571+t2634;
t2986 = t1223+t1525+t1563+t1601+t1685+t2239+t2291+t2357+t2367+t2385+t2494+t2512+t2780+t2829;
t2987 = t1248+t1565+t1606+t1654+t1665+t2198+t2231+t2299+t2336+t2360+t2478+t2539+t2777+t2858;
t2991 = t1219+t1576+t1626+t1627+t1665+t2203+t2230+t2314+t2339+t2394+t2479+t2513+t2810+t2860;
t2992 = t1219+t1581+t1626+t1658+t1665+t2236+t2237+t2343+t2344+t2381+t2479+t2513+t2797+t2845;
t2993 = t1220+t1625+t1630+t1657+t1689+t2197+t2269+t2334+t2365+t2379+t2462+t2525+t2792+t2867;
t2995 = t715+t738+t775+t786+t801+t915+t1622+t1793+t2070+t2149+t2440+t2456+t2458+t2475+t2502+t2701+t2733+t2831+t2869;
t2996 = t940+t1045+t1144+t1195+t1303+t1363+t1546+t1590+t1667+t1678+t1892+t1902+t1930+t2020+t2123+t2220+t2265+t2400+t2484+t2515+t2599+t2756+t2787;
t2997 = t863+t1041+t1113+t1225+t1314+t1395+t1476+t1609+t1669+t1677+t1891+t1933+t1951+t2059+t2118+t2192+t2282+t2412+t2485+t2516+t2610+t2762+t2804;
t2999 = t921+t1067+t1173+t1227+t1272+t1363+t1518+t1568+t1640+t1672+t1799+t1899+t1930+t2091+t2142+t2253+t2267+t2427+t2481+t2541+t2609+t2751+t2818;
t3002 = t894+t1065+t1141+t1199+t1301+t1331+t1492+t1589+t1638+t1668+t1798+t1932+t1952+t2112+t2140+t2215+t2287+t2449+t2480+t2540+t2631+t2760+t2824;
t3003 = t941+t1040+t1172+t1228+t1299+t1395+t1547+t1587+t1637+t1691+t1770+t1931+t1951+t2111+t2116+t2252+t2284+t2448+t2464+t2528+t2630+t2759+t2823;
t3004 = t893+t1042+t1140+t1228+t1242+t1451+t1495+t1634+t1691+t1767+t1851+t2058+t2121+t2156+t2212+t2216+t2226+t2464+t2492+t2528+t2728+t2741+t2802;
t3006 = t948+t1043+t1145+t1224+t1300+t1373+t1560+t1588+t1671+t1743+t1901+t2019+t2088+t2119+t2219+t2275+t2285+t2486+t2501+t2517+t2731+t2764+t2806;
t3007 = t864+t1039+t1112+t1226+t1269+t1449+t1477+t1661+t1673+t1765+t1897+t2090+t2117+t2138+t2191+t2249+t2263+t2482+t2497+t2542+t2735+t2749+t2816;
t3010 = t890+t1083+t1197+t1235+t1298+t1427+t1488+t1586+t1666+t1768+t1900+t2018+t2157+t2164+t2274+t2283+t2296+t2483+t2500+t2514+t2730+t2763+t2805;
t3011 = t891+t1066+t1143+t1195+t1322+t1399+t1489+t1632+t1667+t1741+t1954+t2087+t2092+t2141+t2217+t2304+t2306+t2484+t2510+t2515+t2745+t2766+t2819;
t3012 = t262+t276+t466+t703+t777+t846+t866+t949+t999+t1094+t1128+t1129+t1163+t1183+t1321+t1351+t1396+t1414+t1470+t1539+t1561+t1701+t1746+t1747+t1883+t1884+t1926+t1943+t2162+t2172+t2397+t2424+t2583+t2680+t2714+t2744;
t3017 = t1447+t1669+t1677+t1753+t1769+t1789+t1833+t1837+t1963+t2044+t2079+t2209+t2328+t2386+t2422+t2444+t2485+t2516+t2536+t2603+t2607+t2646+t2651+t2668+t2699+t2850+t2875+t2910+t2922;
t3020 = t1423+t1667+t1678+t1727+t1741+t1792+t1836+t1877+t1995+t2049+t2075+t2272+t2330+t2350+t2434+t2460+t2484+t2515+t2538+t2578+t2617+t2673+t2677+t2688+t2720+t2864+t2883+t2903+t2917;
et1 = -t178-t277+t464-t701+t847+t867-t924+t965+t1130+t1131+t1164-t1364+t1387+t1415-t1439+t1487+t1733+t1797+t1839+t2163+t2173+t2437+t2702+ol1.*(t215+t430+ol2.*(t149-t423))+t479.*t540.*t728.*(t139-t399)+t540.*t608.*t728.*(t139-t399)+ol1.*ol2.*t605.*t728.*(t253-t478).*2.0+ol2.*t26.*t608.*t728.*(t139-t399).*2.0+t252.*t548.*t608.*t729.*(t139-t399)+t201.*t548.*t605.*t729.*(t253-t478)+t231.*t540.*t605.*t729.*(t253-t478)+pT2.*t231.*t540.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t427.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t231.*t252.*t608.*t726.*t730.*(t139-t399).*2.0;
et2 = t25.*t82.*t88.*t89.*t201.*t231.*t605.*t726.*t730.*(t253-t478).*2.0;
et3 = t331+t470+t525-t741+t768+t1071-t1146+t1384+t1412-t1553+t1594+t1699+t1802+t1913+t1918-t2054+t2126-t2223-t2387+t2392-t2534-t2593+t2652+t2808+t2885+t2908+t89.*t1552+t89.*t1706+ol1.*(-t233+t344+t436+t189.*(t151-t425))+t210.*t527.*t548.*t728.*2.0+pT2.*t548.*t608.*t728.*(t149-t423)+t479.*t548.*t608.*t729.*(t139-t399)+t427.*t548.*t605.*t729.*(t253-t478)-t25.*t82.*t88.*t210.*t527.*t728.*t733+t25.*t82.*t88.*t90.*t479.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t479.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423)-t25.*t82.*t88.*t89.*t605.*t728.*t733.*(t253-t478);
et4 = -pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t733.*(t139-t399)+t25.*t82.*t88.*t89.*t427.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t90.*t231.*t605.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t427.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t90.*t231.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t89.*t231.*t479.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t231.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et5 = t176+t311+t408+t633+t694+t789+t817+t939+t976+t980+t1103+t1312+t1339+t1436+t1464+t1562+t1593+t1597+t1745+t1805+t2012+t2279+t2453;
et6 = -t451.*(-t920-t1139-t1194+t1302+t1420-t1517+t1591+t1953-t2214+t2288+t2542+pT2.*t200.*t548.*t728.*(t139-t399)+t350.*t548.*t605.*t729.*(t253-t478)+pT2.*t350.*t548.*t608.*t729.*(t139-t399)+t25.*t64.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+q3.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+t25.*t66.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t200.*t231.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t231.*t350.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t231.*t350.*t608.*t726.*t730.*(t139-t399).*2.0);
et7 = -t192.*(et1+et2)-t189.*(et3+et4);
et8 = -t190.*(-t276-t714+t977.*2.0+t1333.*2.0+t1521+t1843.*2.0+t201.*t209.*t548.*t728.*2.0+t209.*t255.*t527.*t728+t479.*t548.*t728.*(t139-t399).*2.0+t255.*t605.*t728.*(t253-t478)+t548.*t608.*t728.*(t139-t399).*2.0+t209.*t231.*t527.*t548.*t729.*2.0+pT2.*t255.*t608.*t728.*(t139-t399)+t231.*t548.*t605.*t729.*(t253-t478).*2.0+pT2.*t231.*t548.*t608.*t729.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t427.*t726.*t728.*(t139-t399).*2.0+t25.*t82.*t88.*t210.*t273.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t231.*t479.*t726.*t729.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t273.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t273.*t608.*t726.*t730.*(t139-t399).*2.0);
et9 = t415.*t3003-t450.*t2999+t452.*t3002-ol1.*(t179-t300+t507+t682-t736+t754+t1624+t1838-t1964+t2150-t2406-t2474+t2812+t2868+t192.*t215+t189.*(-t233+t344+t436+t189.*(t151-t425))+t192.*(t215+t430+ol2.*(t149-t423))+t25.*t82.*t88.*t90.*t605.*t726.*t728.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t427.*t605.*t726.*t729.*(t253-t478));
et10 = ol3.*(t440+t471+t676-t683+t985-t1410+t1821+t1845+t2244+t2554+ol2.*(t270+t304+t405+t189.*(t149-t423))+t189.*(t215+t430+ol2.*(t149-t423))+t540.*t605.*t728.*(t253-t478)+pT2.*t540.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t605.*t726.*t729.*(t253-t478))+t548.*t728.*t2935.*(t253-t478)-t527.*t548.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et11 = -t548.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t269-t654-t705+t859+t912+t978+t1169+ol1.*pT1.*(t149-t423)+t193.*t605.*t728.*(t253-t478)+t479.*t549.*t728.*(t139-t399)+t549.*t608.*t728.*(t139-t399)+pT2.*t193.*t608.*t728.*(t139-t399)+t231.*t549.*t605.*t729.*(t253-t478)+pT2.*t231.*t549.*t608.*t729.*(t139-t399));
et12 = -t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t247+t270+t343+t434-t706+t877+t883+t966+t1134-t1255-t1391+t26.*(t149-t423)+t189.*(t149-t423).*2.0+t479.*t542.*t728.*(t139-t399)+t542.*t608.*t728.*(t139-t399)+t231.*t542.*t605.*t729.*(t253-t478)+pT2.*t231.*t542.*t608.*t729.*(t139-t399))-t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t214+t279+t429+t879+t887+t967+t1137+ol2.*(t139-t399)+t223.*t605.*t728.*(t253-t478)+t479.*t543.*t728.*(t139-t399)+t543.*t608.*t728.*(t139-t399)+pT2.*t223.*t608.*t728.*(t139-t399)+t231.*t543.*t605.*t729.*(t253-t478)+pT2.*t231.*t543.*t608.*t729.*(t139-t399));
et13 = -t25.*t82.*t88.*t89.*t201.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t427.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t231.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et14 = -t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t231.*t726.*t729.*t2935.*(t253-t478);
et15 = t189;
et16 = -t1713+t1765-t1993+t2082+t2303-t2426-t2433+t2522+t2542+t2564+t2588+t2605+t2628+t2645+t2693+t2827+t2872+t25.*t64.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+q3.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t227.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t230.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t229.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t149-t423)+t25.*t66.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t230.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t308.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t308.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t308.*t608.*t729.*t807.*(t139-t399)-pT2.*t25.*t75.*t82.*t88.*t91.*t308.*t527.*t726.*t729.*2.0;
et17 = t824+t962+t1010+t1012+t1368+t1468+t1542+t1940-t2302+t451.*(t1191+t1584-t1607+t2183+t2298-t2337-t2361+t2769+t2840+pT2.*t89.*t2495+pT2.*t25.*t82.*t88.*t726.*t728.*(t139-t399).*2.0+t25.*t36.*t75.*t82.*t88.*t90.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t98.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t230.*t350.*t726.*t729.*(t139-t399))+(o2.*t2964)./2.0-(o3.*t2966)./2.0-t190.*t2999-t192.*t3004+t415.*t2978+t452.*t2987+(o1.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0;
et18 = -t450.*(t1652+t1687+t1762+t2398+t2491+t25.*t82.*t88.*t210.*t227.*t308.*t726.*t729.*2.0+t25.*t82.*t88.*t210.*t382.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t229.*t308.*t605.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t382.*t605.*t726.*t730.*(t253-t478).*2.0-pT2.*t25.*t82.*t88.*t89.*t230.*t308.*t726.*t729.*(t139-t399).*2.0+pT2.*t25.*t82.*t88.*t89.*t382.*t608.*t726.*t730.*(t139-t399).*2.0)+et15.*et16+t25.*t82.*t88.*t187.*t308.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t308.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t726.*t728.*t2954.*(t253-t478)-t25.*t82.*t88.*t89.*t227.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et19 = t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t229.*t726.*t728.*t2935-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2941-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2940-t25.*t82.*t88.*t89.*t308.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et20 = -t25.*t82.*t88.*t89.*t308.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t308.*t386.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t308.*t726.*t729.*t2935.*(t253-t478);
et21 = -t1712+t1737-t1957+t2047+t2081+t2242-t2325-t2419+t2447+t2507+t2541+t2566-t2582-t2663+t2899+t2921+q3.*t89.*t1524+q2.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t226.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t200.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t149-t423)+t25.*t64.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t90.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t350.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t89.*t350.*t479.*t608.*t726.*t730.*(t139-t399).*2.0;
et22 = t25.*t82.*t88.*t89.*t350.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et23 = -t274-t275.*2.0+t467+t473+t681-t702+t1047-t1115+t1346-t1434-t1527-t1715+t1870+t1895-t2048+t2084+t2093+t2124+t2151+t2245+t2276+t2364+t2373-t2519-t2532+t2555-t2572-t2712+t2788+t2877+t2905+ol2.*(-t233+t344+t436+t189.*(t151-t425))+t189.*(t216+t437+ol2.*(t151-t425))-t26.*t205.*t527.*t728.*2.0+t43.*t570.*t608.*t728+t210.*t527.*t540.*t728-ol1.*ol3.*t605.*t728.*(t253-t478).*2.0+pT2.*t540.*t608.*t728.*(t149-t423)+t479.*t540.*t608.*t729.*(t139-t399)+t427.*t540.*t605.*t729.*(t253-t478)-t25.*t82.*t88.*t89.*t659.*t726.*t728.*(t253-t478)+t25.*t82.*t88.*t89.*t640.*t728.*t807.*(t253-t478);
et24 = t25.*t82.*t88.*t90.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t90.*t201.*t605.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t252.*t427.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t201.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et25 = -t1696+t1740-t1959+t2051+t2324-t2420-t2445+t2520+t2567+t2581+t2624+t2644+t2662+t2708+t2833+t2879+q1.*t89.*t2495+t25.*t59.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+q1.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t195.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t228.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t199.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t149-t423)+t25.*t61.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t228.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t349.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t349.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t349.*t608.*t729.*t807.*(t139-t399);
et26 = pT2.*t25.*t75.*t82.*t88.*t91.*t349.*t527.*t726.*t729.*-2.0;
et27 = t218-t341+t509+t714+t776+t2382-t2438-t190.*t690+t192.*(t216+t437+ol2.*(t151-t425))+t189.*(t92.*t159.*6.0+t189.*(dstx.*t92.*2.4e+1-t93.*t309.*2.4e+1)-ol2.*t75.*t91.*6.0+t75.*t92.*t192.*6.0)-t6.*t91.*t192.*2.0+t90.*t231.*t1524+t90.*t427.*t2495+t91.*t1625.*(t253-t478)+t25.*t82.*t88.*t210.*t527.*t728.*t749+t25.*t82.*t88.*t89.*t605.*t728.*t749.*(t253-t478)-t25.*t82.*t88.*t90.*t605.*t728.*t807.*(t253-t478).*2.0-t25.*t82.*t88.*t90.*t201.*t605.*t726.*t728.*2.0+t25.*t82.*t88.*t89.*t201.*t605.*t728.*t807.*2.0+t25.*t82.*t88.*t210.*t480.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t210.*t427.*t527.*t729.*t807.*2.0+pT2.*t25.*t75.*t82.*t88.*t92.*t527.*t726.*t728.*6.0-pT2.*t25.*t75.*t82.*t88.*t91.*t527.*t728.*t807.*4.0+t25.*t75.*t82.*t88.*t91.*t479.*t527.*t726.*t729.*4.0;
et28 = pT1.*t25.*t82.*t88.*t89.*t201.*t726.*t728.*(t149-t423).*2.0-pT2.*t25.*t82.*t88.*t89.*t231.*t726.*t728.*(t149-t423).*2.0+pT2.*t25.*t82.*t88.*t89.*t231.*t728.*t807.*(t139-t399).*2.0+pT2.*t25.*t82.*t88.*t91.*t608.*t726.*t728.*(t139-t399).*2.0+pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t749.*(t139-t399)+pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t149-t423).*2.0+pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t151-t425)-pT2.*t25.*t82.*t88.*t90.*t608.*t728.*t807.*(t139-t399).*2.0-pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t807.*(t149-t423).*2.0+t25.*t82.*t88.*t90.*t479.*t608.*t726.*t729.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t149-t423).*2.0-t25.*t82.*t88.*t89.*t479.*t608.*t729.*t807.*(t139-t399).*2.0;
et29 = t25.*t82.*t88.*t89.*t480.*t605.*t726.*t730.*(t253-t478).*2.0-t25.*t82.*t88.*t89.*t427.*t605.*t729.*t807.*(t253-t478).*2.0-pT1.*t25.*t82.*t88.*t90.*t726.*t728.*(t149-t423).*(t253-t478).*2.0-pT1.*t25.*t82.*t88.*t89.*t726.*t728.*(t151-t425).*(t253-t478)+pT1.*t25.*t82.*t88.*t89.*t728.*t807.*(t149-t423).*(t253-t478).*2.0-t25.*t82.*t88.*t89.*t478.*t726.*t729.*(t149-t423).*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t427.*t479.*t608.*t726.*t730.*(t139-t399).*2.0;
et30 = t450;
et31 = -t1713+t1765-t1993+t2082+t2303-t2426-t2433+t2522+t2542+t2564+t2588+t2605+t2628+t2645+t2693+t2827+t2872+t25.*t64.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+q3.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t227.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t230.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t229.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t149-t423)+t25.*t66.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t230.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t308.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t308.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t308.*t608.*t729.*t807.*(t139-t399)-pT2.*t25.*t75.*t82.*t88.*t91.*t308.*t527.*t726.*t729.*2.0;
et32 = t331+t470+t525-t741+t768+t1071-t1146+t1384+t1412-t1553+t1594+t1699+t1802+t1913+t1918-t2054+t2126-t2223-t2387+t2392-t2534-t2593+t2652+t2808+t2885+t2908+ol1.*(-t233+t344+t436+t189.*(t151-t425))+t51.*t204.*t527.*t728+t210.*t527.*t548.*t728+ol2.*ol3.*t605.*t728.*(t253-t478).*2.0+ol2.*t31.*t608.*t728.*(t139-t399).*2.0+pT2.*t548.*t608.*t728.*(t149-t423)+t479.*t548.*t608.*t729.*(t139-t399)+t427.*t548.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t90.*t479.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t479.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423);
et33 = t25.*t82.*t88.*t89.*t427.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t90.*t231.*t605.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t427.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t90.*t231.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t89.*t231.*t479.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t231.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et34 = t175-t302+t505+t528-t617+t693-t740+t804+t964+t1093+t1469-t1514-t1998+t2128-t2423+t2570+t2700-t451.*(et21+et22)-t192.*(et23+et24)-t452.*(et25+et26)+ol1.*t2983+t192.*t212-t189.*(et27+et28+et29);
et35 = -t415.*(t1407+t1697+t1766-t1991-t2052+t2323-t2432-t2443+t2505+t2540+t2579+t2587+t2622+t2640+t2661+t2706+t2832+t2878+q1.*t89.*t1524+q0.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+pT2.*t25.*t82.*t88.*t90.*t197.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t149-t423)+pT1.*t25.*t82.*t88.*t89.*t225.*t726.*t728.*(t149-t423)+t25.*t59.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t197.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t348.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t348.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t348.*t608.*t729.*t807.*(t139-t399)-pT2.*t25.*t75.*t82.*t88.*t91.*t348.*t527.*t726.*t729.*2.0);
et36 = ol2.*(t440+t471+t676-t683+t985-t1410+t1821+t1845+t2244+t2554+ol2.*(t270+t304+t405+t189.*(t149-t423))+t189.*(t215+t430+ol2.*(t149-t423))+t540.*t605.*t728.*(t253-t478)+pT2.*t540.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t605.*t726.*t729.*(t253-t478))+et30.*et31-t190.*(et32+et33)+t6.*t25.*t82.*t88.*t237.*t527.*t728+t25.*t82.*t88.*t201.*t213.*t605.*t728+t25.*t82.*t88.*t268.*t527.*t728.*t807+t25.*t82.*t88.*t188.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t187.*t608.*t728.*(t149-t423)+t25.*t82.*t88.*t165.*t605.*t728.*(t253-t478)+t25.*t82.*t88.*t266.*t728.*(t149-t423).*(t253-t478);
et37 = t25.*t82.*t88.*t187.*t427.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t427.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t90.*t386.*t726.*t728.*(t253-t478)+t25.*t82.*t88.*t90.*t726.*t728.*t2935.*(t253-t478)-t25.*t82.*t88.*t89.*t728.*t807.*t2935.*(t253-t478);
et38 = t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t213+t355+t401-t653+t731+t771+t1078-t1160+t1386-t1556+pT1.*(-t233+t344+t436+t189.*(t151-t425))+ol2.*(t139-t399)+pT1.*t189.*(t151-t425)+t210.*t527.*t549.*t728-t209.*t527.*t728.*(t51-t55)-t605.*t728.*(t51-t55).*(t253-t478)-pT2.*t608.*t728.*(t51-t55).*(t139-t399)+pT2.*t549.*t608.*t728.*(t149-t423)+t479.*t549.*t608.*t729.*(t139-t399)+t427.*t549.*t605.*t729.*(t253-t478));
et39 = t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t188+t203+t456+t492+t705+t770+t1089+t1125+t1418+t1507+t1534+t2003+t2169+t191.*t209.*t527.*t728-t210.*t527.*t543.*t728+t191.*t605.*t728.*(t253-t478)+pT2.*t191.*t608.*t728.*(t139-t399));
et40 = -t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t205-t245+t356+t477+t576-t707+t1061-t1124+t1348-t1532+pT2.*(-t233+t344+t436+t189.*(t151-t425))+t190.*(t149-t423)+pT2.*t189.*(t151-t425)+t210.*t527.*t542.*t728+t209.*t527.*t728.*(t47-t52)+t605.*t728.*(t47-t52).*(t253-t478)+pT2.*t608.*t728.*(t47-t52).*(t139-t399)+pT2.*t542.*t608.*t728.*(t149-t423)+t479.*t542.*t608.*t729.*(t139-t399)+t427.*t542.*t605.*t729.*(t253-t478));
et41 = -t25.*t82.*t88.*t90.*t527.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t527.*t728.*t807.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t231.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399));
et42 = -t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t608.*t728.*t807.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t201.*t726.*t728.*t2935;
et43 = -t25.*t82.*t88.*t89.*t427.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t427.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+pT2.*t6.*t25.*t82.*t88.*t91.*t527.*t726.*t728.*2.0+pT1.*t25.*t82.*t88.*t92.*t159.*t726.*t728.*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t386.*t427.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t427.*t726.*t729.*t2935.*(t253-t478);
et44 = t953+t1011+t1018+t1455+t1541+t1967-t2319-t452.*(t1191-t1577+t1580-t2311-t2333-t2376+t2773+t2854+pT2.*t89.*t2495+pT2.*t25.*t82.*t88.*t726.*t728.*(t139-t399).*2.0+t25.*t36.*t75.*t82.*t88.*t90.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t98.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t197.*t349.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t228.*t348.*t726.*t729.*(t139-t399))-(o1.*t2964)./2.0+(o3.*t2962)./2.0-t190.*t3003-t450.*t2978-t451.*t2993;
et45 = t189.*(t1407+t1697+t1766-t1991-t2052+t2323-t2432-t2443+t2505+t2540+t2579+t2587+t2622+t2640+t2661+t2706+t2832+t2878+q1.*t89.*t1524+q0.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+pT2.*t25.*t82.*t88.*t90.*t197.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t149-t423)+pT1.*t25.*t82.*t88.*t89.*t225.*t726.*t728.*(t149-t423)+t25.*t59.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t197.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t348.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t348.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t348.*t608.*t729.*t807.*(t139-t399)-pT2.*t25.*t75.*t82.*t88.*t91.*t348.*t527.*t726.*t729.*2.0);
et46 = (o2.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0+t192.*(t865-t1138-t1196-t1267+t1376+t1478+t1611+t1737+t1806+t2013+t2107-t2213-t2248-t2261-t2496+t2541+t2737+t2798+pT2.*t197.*t540.*t728.*(t139-t399)+q2.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t197.*t252.*t726.*t729.*(t139-t399)+t25.*t64.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t348.*t640.*t726.*t729.*(t253-t478));
et47 = -t415.*(t1623+t1663+t1735+t2407+t2495+t25.*t82.*t88.*t196.*t210.*t348.*t726.*t729.*2.0-t25.*t82.*t88.*t210.*t383.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t89.*t225.*t348.*t605.*t726.*t729.*2.0-t25.*t82.*t88.*t89.*t383.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t197.*t348.*t726.*t729.*(t139-t399).*2.0-pT2.*t25.*t82.*t88.*t89.*t383.*t608.*t726.*t730.*(t139-t399).*2.0)+t25.*t75.*t82.*t88.*t196.*t268.*t728+t25.*t82.*t88.*t196.*t268.*t726.*t728+t25.*t82.*t88.*t187.*t348.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t348.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t726.*t728.*t2958.*(t253-t478);
et48 = t25.*t82.*t88.*t89.*t196.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t225.*t726.*t728.*t2935-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2949-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2948;
et49 = -t25.*t82.*t88.*t89.*t348.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t348.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t348.*t386.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t348.*t726.*t729.*t2935.*(t253-t478);
et50 = -t1696+t1740-t1959+t2051+t2324-t2420-t2445+t2520+t2567+t2581+t2624+t2644+t2662+t2708+t2833+t2879+q1.*t89.*t2495+t25.*t59.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+q1.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t195.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t228.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t199.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t149-t423)+t25.*t61.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t228.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t349.*t605.*t729.*t807.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t349.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t349.*t608.*t729.*t807.*(t139-t399);
et51 = pT2.*t25.*t75.*t82.*t88.*t91.*t349.*t527.*t726.*t729.*-2.0;
et52 = t814+t960+t1002+t1020+t1336+t1465+t1511+t1700+t1846+t1969+t2369+t2503-t415.*(t1191-t1577+t1580-t2311-t2333-t2376+t2773+t2854+pT2.*t89.*t2495+pT2.*t25.*t82.*t88.*t726.*t728.*(t139-t399).*2.0+t25.*t36.*t75.*t82.*t88.*t90.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t98.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t197.*t349.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t228.*t348.*t726.*t729.*(t139-t399))+t189.*(et50+et51)-(o2.*t2962)./2.0+(o1.*t2966)./2.0-t190.*t3002-t192.*t3007-t450.*t2987;
et53 = -t451.*(t1582-t1605+t2228-t2310+t2313+t2380+pT2.*t25.*t82.*t88.*t89.*t200.*t349.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t349.*t350.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t349.*t350.*t608.*t726.*t730.*(t139-t399).*2.0)+(o3.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0;
et54 = t452.*(t1623+t1663+t1735+t2407+t2495+t25.*t82.*t88.*t195.*t210.*t349.*t726.*t729.*2.0+t25.*t82.*t88.*t210.*t384.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t199.*t349.*t605.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t384.*t605.*t726.*t730.*(t253-t478).*2.0-pT2.*t25.*t82.*t88.*t89.*t228.*t349.*t726.*t729.*(t139-t399).*2.0+pT2.*t25.*t82.*t88.*t89.*t384.*t608.*t726.*t730.*(t139-t399).*2.0)+t25.*t82.*t88.*t89.*t726.*t728.*t2956.*(t253-t478)-t25.*t82.*t88.*t89.*t195.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et55 = t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t199.*t726.*t728.*t2935-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2945-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2944-t25.*t82.*t88.*t89.*t349.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et56 = -t25.*t82.*t88.*t89.*t349.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t349.*t726.*t729.*t2935.*(t253-t478);
et57 = -t178-t277+t464-t701+t847+t867-t924+t965+t1130+t1131+t1164-t1364+t1387+t1415-t1439+t1487+t1733+t1797+t1839+t2163+t2173+t2437+t2702+ol1.*(t215+t430+ol2.*(t149-t423))+t479.*t540.*t728.*(t139-t399)+t540.*t608.*t728.*(t139-t399)+ol1.*ol2.*t605.*t728.*(t253-t478).*2.0+ol2.*t26.*t608.*t728.*(t139-t399).*2.0+t252.*t548.*t608.*t729.*(t139-t399)+t201.*t548.*t605.*t729.*(t253-t478)+t231.*t540.*t605.*t729.*(t253-t478)+pT2.*t231.*t540.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t427.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t231.*t252.*t608.*t726.*t730.*(t139-t399).*2.0;
et58 = t25.*t82.*t88.*t89.*t201.*t231.*t605.*t726.*t730.*(t253-t478).*2.0;
et59 = -t274-t275.*2.0+t467+t473+t681-t702+t1047-t1115+t1346-t1434-t1527-t1715+t1870+t1895-t2048+t2084+t2093+t2124+t2151+t2245+t2276+t2364+t2373-t2519-t2532+t2555-t2572-t2712+t2788+t2877+t2905+ol2.*(-t233+t344+t436+t189.*(t151-t425))+t189.*(t216+t437+ol2.*(t151-t425))+t210.*t527.*t540.*t728.*2.0+pT2.*t540.*t608.*t728.*(t149-t423)+t89.*t540.*t605.*t728.*(t253-t478)+t479.*t540.*t608.*t729.*(t139-t399)+t427.*t540.*t605.*t729.*(t253-t478)+pT2.*t89.*t540.*t608.*t728.*(t139-t399)-t25.*t82.*t88.*t210.*t527.*t727.*t728-t25.*t82.*t88.*t89.*t605.*t727.*t728.*(t253-t478)+t25.*t82.*t88.*t89.*t640.*t728.*t807.*(t253-t478);
et60 = t25.*t82.*t88.*t89.*t726.*t728.*(t149-t423).*(t253-t478)-pT1.*t25.*t75.*t82.*t88.*t92.*t726.*t728.*(t253-t478).*2.0-pT2.*t25.*t82.*t88.*t89.*t608.*t727.*t728.*(t139-t399)+t25.*t82.*t88.*t90.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t90.*t201.*t605.*t726.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t252.*t427.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t201.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et61 = -t163-t312+t388-t406-t409.*2.0+t529+t739+t826-t969-t974+t1231+t1340+t1370+t1526+t1683-t1731-t1840+t2194+t2402+t190.*(et57+et58)+ol2.*(t179-t300+t507+t192.*t215)+t189.*(et59+et60)+ol3.*t2983+t450.*t3004-t452.*t3007;
et62 = ol2.*(t179-t300+t507+t682-t736+t754+t1624+t1838-t1964+t2150-t2406-t2474+t2812+t2868+t192.*t215+t189.*(-t233+t344+t436+t189.*(t151-t425))+t192.*(t215+t430+ol2.*(t149-t423))+t25.*t82.*t88.*t90.*t605.*t726.*t728.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t427.*t605.*t726.*t729.*(t253-t478));
et63 = t451.*(-t892-t1111-t1199+t1270+t1378-t1494-t1614-t1668+t1739+t2085-t2190+t2251+t2266+t2498+t2527+t2736+q0.*t89.*t2398+pT2.*t200.*t540.*t728.*(t139-t399)+t350.*t540.*t605.*t729.*(t253-t478)+pT2.*t350.*t540.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t252.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t350.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t201.*t350.*t605.*t726.*t730.*(t253-t478).*2.0);
et64 = t415.*(t865-t1138-t1196-t1267+t1376+t1478+t1611+t1737+t1806+t2013+t2107-t2213-t2248-t2261-t2496+t2541+t2737+t2798+pT2.*t197.*t540.*t728.*(t139-t399)+q2.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t197.*t252.*t726.*t729.*(t139-t399)+t25.*t64.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t348.*t640.*t726.*t729.*(t253-t478));
et65 = t192.*(t264+t276-t1521+t1943.*2.0+t2438+ol2.*(t215+t430+ol2.*(t149-t423)).*2.0+ol2.*t75.*t91.*t189.*4.0-t209.*t231.*t540.*t728.*2.0+t209.*t256.*t527.*t728+t210.*t540.*t608.*t728.*2.0+t427.*t540.*t605.*t728.*2.0+t256.*t605.*t728.*(t253-t478)-t540.*t640.*t728.*(t253-t478).*2.0+t201.*t209.*t527.*t540.*t729.*2.0+pT2.*t256.*t608.*t728.*(t139-t399)+t252.*t540.*t608.*t729.*(t139-t399).*2.0+t201.*t540.*t605.*t729.*(t253-t478).*2.0+t25.*t82.*t88.*t210.*t241.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t201.*t237.*t608.*t726.*t729-t25.*t82.*t88.*t89.*t427.*t640.*t726.*t728.*2.0-t25.*t82.*t88.*t89.*t201.*t640.*t726.*t729.*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t241.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t241.*t608.*t726.*t730.*(t139-t399).*2.0);
et66 = -t540.*t728.*t2935.*(t253-t478)+t527.*t540.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t540.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t213.*t427.*t605.*t728+t25.*t82.*t88.*t164.*t640.*t728.*(t253-t478)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t186+t204+t343+t435+t592+t769+t882+t933+t1204+t1222+t1311+t1443+t1444+t1723+t1796+t1922+t189.*(t149-t423).*2.0-pT1.*t75.*t91.*t189.*2.0);
et67 = t25.*t82.*t88.*t89.*t496.*t726.*t728.*(t253-t478)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t203+t268+t403+t475+t861-t910+t1108+t1126+t1352+t1716+ol3.*(t139-t399)+pT2.*(t215+t430+ol2.*(t149-t423))+ol2.*pT2.*(t149-t423)+t194.*t605.*t728.*(t253-t478)+pT2.*t194.*t608.*t728.*(t139-t399)+t252.*t542.*t608.*t729.*(t139-t399)+t201.*t542.*t605.*t729.*(t253-t478))-t25.*t82.*t88.*t89.*t231.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t75.*t82.*t88.*t201.*t268.*t527.*t729+t25.*t82.*t88.*t201.*t268.*t527.*t726.*t729-t25.*t82.*t88.*t89.*t427.*t726.*t728.*t2935;
et68 = t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2971+t25.*t82.*t88.*t89.*t201.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t201.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t201.*t726.*t729.*t2935.*(t253-t478);
et69 = -t1712+t1737-t1957+t2047+t2081+t2242-t2325-t2419+t2447+t2507+t2541+t2566-t2582-t2663+t2899+t2921+q3.*t89.*t1524+q2.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0-pT2.*t25.*t75.*t82.*t88.*t91.*t226.*t726.*t728.*2.0+pT2.*t25.*t82.*t88.*t90.*t200.*t726.*t728.*(t139-t399)+pT1.*t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t149-t423)+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t149-t423)+t25.*t64.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t90.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t350.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t149-t423)+t25.*t82.*t88.*t89.*t350.*t479.*t608.*t726.*t730.*(t139-t399).*2.0;
et70 = t25.*t82.*t88.*t89.*t350.*t427.*t605.*t726.*t730.*(t253-t478).*2.0;
et71 = t823+t955+t1001+t1064+t1367+t1458+t1510+t1650+t1781+t2035+t2321+t2490-t450.*(t1191+t1584-t1607+t2183+t2298-t2337-t2361+t2769+t2840+pT2.*t89.*t2495+pT2.*t25.*t82.*t88.*t726.*t728.*(t139-t399).*2.0+t25.*t36.*t75.*t82.*t88.*t90.*t527.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t98.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t230.*t350.*t726.*t729.*(t139-t399));
et72 = t190.*(-t920-t1139-t1194+t1302+t1420-t1517+t1591+t1953-t2214+t2288+t2542+pT2.*t200.*t548.*t728.*(t139-t399)+t350.*t548.*t605.*t729.*(t253-t478)+pT2.*t350.*t548.*t608.*t729.*(t139-t399)+t25.*t64.*t82.*t88.*t89.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+q3.*t25.*t82.*t88.*t210.*t527.*t726.*t729.*2.0+t25.*t66.*t82.*t88.*t89.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t479.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t200.*t231.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t231.*t350.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t231.*t350.*t608.*t726.*t730.*(t139-t399).*2.0);
et73 = t189.*(et69+et70)+(o1.*t2962)./2.0+(o3.*t2964)./2.0+(o2.*t2966)./2.0-t415.*t2993-t452.*(t1582-t1605+t2228-t2310+t2313+t2380+pT2.*t25.*t82.*t88.*t89.*t200.*t349.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t349.*t350.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t349.*t350.*t608.*t726.*t730.*(t139-t399).*2.0);
et74 = t192.*(-t892-t1111-t1199+t1270+t1378-t1494-t1614-t1668+t1739+t2085-t2190+t2251+t2266+t2498+t2527+t2736+q0.*t89.*t2398+pT2.*t200.*t540.*t728.*(t139-t399)+t350.*t540.*t605.*t729.*(t253-t478)+pT2.*t350.*t540.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t200.*t252.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t350.*t608.*t726.*t730.*(t139-t399).*2.0+t25.*t82.*t88.*t89.*t201.*t350.*t605.*t726.*t730.*(t253-t478).*2.0);
et75 = t451.*(t1623+t1663+t1735+t2407+t2495-t25.*t82.*t88.*t210.*t226.*t350.*t726.*t729.*2.0+t25.*t82.*t88.*t210.*t385.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t89.*t198.*t350.*t605.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t385.*t605.*t726.*t730.*(t253-t478).*2.0+pT2.*t25.*t82.*t88.*t89.*t200.*t350.*t726.*t729.*(t139-t399).*2.0+pT2.*t25.*t82.*t88.*t89.*t385.*t608.*t726.*t730.*(t139-t399).*2.0)-t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(-t928-t1149+t1309+pT2.*t200.*t549.*t728.*(t139-t399)+t350.*t549.*t605.*t729.*(t253-t478)+pT2.*t350.*t549.*t608.*t729.*(t139-t399));
et76 = -t25.*t82.*t88.*t89.*t226.*t726.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(-t906-t1118+t1286+pT2.*t200.*t543.*t728.*(t139-t399)+t350.*t543.*t605.*t729.*(t253-t478)+pT2.*t350.*t543.*t608.*t729.*(t139-t399));
et77 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t900-t1116+t1280+pT2.*t200.*t542.*t728.*(t139-t399)+t350.*t542.*t605.*t729.*(t253-t478)+pT2.*t350.*t542.*t608.*t729.*(t139-t399))+t25.*t82.*t88.*t89.*t198.*t726.*t728.*t2935+t25.*t82.*t88.*t89.*t350.*t527.*t726.*t729.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399));
et78 = -t25.*t82.*t88.*t89.*t350.*t726.*t729.*t2935.*(t253-t478);
et79 = -t320+t482+t512+t533-t971+t1232+t1342+t189.*(t205-t245+t356+t477+t576-t707+t1061-t1124+t1348-t1532+pT2.*(-t233+t344+t436+t189.*(t151-t425))+t190.*(t149-t423)+pT2.*t189.*(t151-t425)+t210.*t527.*t542.*t728.*2.0+pT2.*t542.*t608.*t728.*(t149-t423)+t89.*t542.*t605.*t728.*(t253-t478)+t479.*t542.*t608.*t729.*(t139-t399)+t427.*t542.*t605.*t729.*(t253-t478)+pT2.*t89.*t542.*t608.*t728.*(t139-t399)-t25.*t82.*t88.*t210.*t527.*t728.*t748-t25.*t82.*t88.*t89.*t605.*t728.*t748.*(t253-t478)-pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t748.*(t139-t399))+pT2.*(t179-t300+t507+t192.*t215);
et80 = t451.*(-t900-t1116+t1280+pT2.*t200.*t542.*t728.*(t139-t399)+t350.*t542.*t605.*t729.*(t253-t478)+pT2.*t350.*t542.*t608.*t729.*(t139-t399))+pT3.*t2983+t192.*t268-t415.*t2948+t450.*t2940-t452.*t2944;
et81 = pT2.*(t179-t300+t507+t682-t736+t754+t1624+t1838-t1964+t2150-t2406-t2474+t2812+t2868+t192.*t215+t189.*(-t233+t344+t436+t189.*(t151-t425))+t192.*(t215+t430+ol2.*(t149-t423))+t25.*t82.*t88.*t90.*t605.*t726.*t728.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t427.*t605.*t726.*t729.*(t253-t478));
et82 = t190.*(-t247+t270+t343+t434-t706+t877+t883+t966+t1134-t1255-t1391+t26.*(t149-t423)+t189.*(t149-t423).*2.0+t479.*t542.*t728.*(t139-t399)+t542.*t608.*t728.*(t139-t399)+t231.*t542.*t605.*t729.*(t253-t478)+pT2.*t231.*t542.*t608.*t729.*(t139-t399))+t192.*(t203+t268+t403+t475+t861-t910+t1108+t1126+t1352+t1716+ol3.*(t139-t399)+pT2.*(t215+t430+ol2.*(t149-t423))+ol2.*pT2.*(t149-t423)+t194.*t605.*t728.*(t253-t478)+pT2.*t194.*t608.*t728.*(t139-t399)+t252.*t542.*t608.*t729.*(t139-t399)+t201.*t542.*t605.*t729.*(t253-t478))-t542.*t728.*t2935.*(t253-t478);
et83 = t527.*t542.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t542.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))-t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(-t209+pT1.*pT2.*(t149-t423).*2.0+t36.*t207.*t527.*t728.*2.0+t98.*t588.*t608.*t728+pT1.*pT2.*t605.*t728.*(t253-t478).*2.0);
et84 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(pT3.*(t139-t399).*2.0+t98.*(t149-t423)+t209.*t259.*t527.*t728+t259.*t605.*t728.*(t253-t478)+pT2.*t259.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2924;
et85 = t4+t319+t524+t598+t698+t793+t982+t1313+t1437-t190.*(t269-t654-t705+t859+t912+t978+t1169+ol1.*pT1.*(t149-t423)+t193.*t605.*t728.*(t253-t478)+t479.*t549.*t728.*(t139-t399)+t549.*t608.*t728.*(t139-t399)+pT2.*t193.*t608.*t728.*(t139-t399)+t231.*t549.*t605.*t729.*(t253-t478)+pT2.*t231.*t549.*t608.*t729.*(t139-t399))+t192.*(t186+t204+t343+t435+t592+t769+t882+t933+t1204+t1222+t1311+t1443+t1444+t1723+t1796+t1922-t189.*t659+t189.*(t149-t423));
et86 = -t189.*(t213+t355+t401-t653+t731+t771+t1078-t1160+t1386-t1556+t89.*t1555+t89.*t1707+pT1.*(-t233+t344+t436+t189.*(t151-t425))+ol2.*(t139-t399)+pT1.*t189.*(t151-t425)+t210.*t527.*t549.*t728.*2.0+pT2.*t549.*t608.*t728.*(t149-t423)+t479.*t549.*t608.*t729.*(t139-t399)+t427.*t549.*t605.*t729.*(t253-t478)-t25.*t82.*t88.*t210.*t527.*t728.*t752-t25.*t82.*t88.*t89.*t605.*t728.*t752.*(t253-t478)-pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t752.*(t139-t399))-t451.*(-t928-t1149+t1309+pT2.*t200.*t549.*t728.*(t139-t399)+t350.*t549.*t605.*t729.*(t253-t478)+pT2.*t350.*t549.*t608.*t729.*(t139-t399))+t415.*t2958;
et87 = -t450.*t2954+t452.*t2956-pT1.*(t179-t300+t507+t682-t736+t754+t1624+t1838-t1964+t2150-t2406-t2474+t2812+t2868+t192.*t215+t189.*(-t233+t344+t436+t189.*(t151-t425))+t192.*(t215+t430+ol2.*(t149-t423))+t25.*t82.*t88.*t90.*t605.*t726.*t728.*(t253-t478)+pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t139-t399)+pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t149-t423)+t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t427.*t605.*t726.*t729.*(t253-t478));
et88 = pT3.*(t440+t471+t676-t683+t985-t1410+t1821+t1845+t2244+t2554+ol2.*(t270+t304+t405+t189.*(t149-t423))+t189.*(t215+t430+ol2.*(t149-t423))+t540.*t605.*t728.*(t253-t478)+pT2.*t540.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t605.*t726.*t729.*(t253-t478))+t549.*t728.*t2935.*(t253-t478)-t527.*t549.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399));
et89 = -t549.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(pT3.*t640.*-2.0+t97.*(t149-t423)+t209.*t258.*t527.*t728+t258.*t605.*t728.*(t253-t478)+pT2.*t258.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(-t248-t657+t36.*t75.*t527.*t728.*2.0+pT2.*pT3.*t605.*t728.*(t253-t478).*2.0+pT3.*t98.*t608.*t728.*(t139-t399));
et90 = -t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t209+pT1.*pT2.*(t149-t423).*2.0+t36.*t207.*t527.*t728.*2.0+t98.*t588.*t608.*t728+pT1.*pT2.*t605.*t728.*(t253-t478).*2.0);
et91 = t184+t419+t463+t532+t697+t994+t1233+t1343+t189.*(t268+t269+t403+t475-t705+t1062-t1125+t1350-t1534+pT2.*(t215+t430+ol2.*(t149-t423))+t210.*t527.*t543.*t728.*2.0+pT2.*t543.*t608.*t728.*(t149-t423)+t89.*t543.*t605.*t728.*(t253-t478)+t479.*t543.*t608.*t729.*(t139-t399)+t427.*t543.*t605.*t729.*(t253-t478)+pT2.*t89.*t543.*t608.*t728.*(t139-t399)-t25.*t82.*t88.*t210.*t527.*t728.*t747-t25.*t82.*t88.*t89.*t605.*t728.*t747.*(t253-t478)-pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t747.*(t139-t399))+t451.*(-t906-t1118+t1286+pT2.*t200.*t543.*t728.*(t139-t399)+t350.*t543.*t605.*t729.*(t253-t478)+pT2.*t350.*t543.*t608.*t729.*(t139-t399))+pT1.*t2983+t192.*t2971;
et92 = -t415.*t2949+t450.*t2941-t452.*t2945+pT2.*(t440+t471+t676-t683+t985-t1410+t1821+t1845+t2244+t2554+ol2.*(t270+t304+t405+t189.*(t149-t423))+t189.*(t215+t430+ol2.*(t149-t423))+t540.*t605.*t728.*(t253-t478)+pT2.*t540.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t139-t399)+t25.*t82.*t88.*t89.*t201.*t605.*t726.*t729.*(t253-t478))+t190.*(t214+t279+t429+t879+t887+t967+t1137+ol2.*(t139-t399)+t223.*t605.*t728.*(t253-t478)+t479.*t543.*t728.*(t139-t399)+t543.*t608.*t728.*(t139-t399)+pT2.*t223.*t608.*t728.*(t139-t399)+t231.*t543.*t605.*t729.*(t253-t478)+pT2.*t231.*t543.*t608.*t729.*(t139-t399));
et93 = -t543.*t728.*t2935.*(t253-t478)+t527.*t543.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t543.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t207.*2.0+t209.*t257.*t527.*t728+t257.*t605.*t728.*(t253-t478)+pT2.*t257.*t608.*t728.*(t139-t399));
et94 = t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(-t248-t657+t36.*t75.*t527.*t728.*2.0+pT2.*pT3.*t605.*t728.*(t253-t478).*2.0+pT3.*t98.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2924;
et95 = V2+d6Xd1-t190.*(t176+t311)-t190.*(et5+et6+et7+et8+et9+et10+et11+et12+et13+et14)-t189.*(t175-t302+t505+t192.*t212)-t450.*(et17+et18+et19+et20)-t163.*t192+t189.*t302-t189.*(et34+et35+et36+et37+et38+et39+et40+et41+et42+et43)+t415.*(et44+et45+et46+et47+et48+et49);
et96 = -t189.*(t175-t302+t505+t528-t617+t693-t740+t804+t952+t964+t1093+t1469-t1514+t1596-t1998+t2128-t2423+t2570+t2700+t192.*t212+t25.*t82.*t88.*t201.*t213.*t605.*t728+t25.*t82.*t88.*t268.*t527.*t728.*t807+t25.*t82.*t88.*t188.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t187.*t608.*t728.*(t149-t423)+t25.*t82.*t88.*t165.*t605.*t728.*(t253-t478)+t25.*t82.*t88.*t266.*t728.*(t149-t423).*(t253-t478)+t25.*t82.*t88.*t187.*t427.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t427.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t90.*t386.*t726.*t728.*(t253-t478)+pT1.*t25.*t82.*t88.*t92.*t159.*t726.*t728.*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t386.*t427.*t726.*t729.*(t253-t478));
et97 = -t192.*(t163+t312+t406+t416+t439+t555+t746+t791+t837+t959+t969+t974+t1184+t1294+t1413+t1421+t1569+t1570+t1719+t1731+t1778+t1840+t2258+t2332+t2431)-t192.*(t163+t312+t416)+t452.*(et52+et53+et54+et55+et56)-t89.*(d4V1.*pT1+d6Xd3.*pT1)-t190.*(t176+t311+t408+t633+t694+t789+t817+t939+t976+t980+t1103+t1312+t1339+t1436+t1464+t1562+t1593+t1597+t1745+t1805+t2012+t2279+t2453)+t451.*(t823+t955+t1001+t1064+t1367+t1458+t1510+t1650+t1781+t2035+t2321+t2490)+t452.*(t814+t960+t1002+t1020+t1336+t1465+t1511+t1700+t1846+t1969+t2369+t2503)+t192.*(et61+et62+et63+et64+et65+et66+et67+et68)-t450.*(t824+t962+t1010+t1012+t1368+t1468+t1542+t1940-t2302+t25.*t82.*t88.*t187.*t308.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t308.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t308.*t386.*t726.*t729.*(t253-t478));
et98 = t415.*(t953+t1011+t1018+t1455+t1541+t1967-t2319+t25.*t75.*t82.*t88.*t196.*t268.*t728+t25.*t82.*t88.*t196.*t268.*t726.*t728+t25.*t82.*t88.*t187.*t348.*t608.*t729.*(t139-t399)+t25.*t82.*t88.*t164.*t348.*t605.*t729.*(t253-t478)+t25.*t82.*t88.*t89.*t348.*t386.*t726.*t729.*(t253-t478))+t451.*(et71+et72+et73+et74+et75+et76+et77+et78)+t85.*t251.*((q0.*t2964)./2.0+(q2.*t2962)./2.0+(q1.*t2966)./2.0-(q3.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0);
et99 = t86.*t250.*((q1.*t2962)./2.0+(q3.*t2964)./2.0-(q2.*t2966)./2.0+(q0.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0)+t87.*t249.*(q0.*t2962.*(-1.0./2.0)+(q2.*t2964)./2.0+(q3.*t2966)./2.0+(q1.*(-t1400-t1956+t2009+pT2.*t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t139-t399)+t25.*t82.*t88.*t89.*t350.*t605.*t726.*t729.*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t139-t399)))./2.0);
et100 = t25.*t82.*t88.*t213.*t527.*t728.*(-t187+t402+t445-t686+t989+pT2.*(t213+t401+ol2.*(t139-t399))+t543.*t605.*t728.*(t253-t478)+pT2.*t543.*t608.*t728.*(t139-t399))+t25.*t82.*t88.*t213.*t608.*t728.*(t324+t447-t687+t987+pT2.*(t270+t304+t405+t189.*(t149-t423))+t190.*(t139-t399)+pT2.*t189.*(t149-t423)+t542.*t605.*t728.*(t253-t478)+pT2.*t542.*t608.*t728.*(t139-t399))+t6.*t25.*t82.*t88.*t379.*t608.*t728+t25.*t82.*t88.*t172.*t386.*t728.*(t253-t478)+t25.*t82.*t88.*t184.*t608.*t728.*(t139-t399)+t25.*t82.*t88.*t161.*t605.*t728.*(t253-t478)+t25.*t82.*t88.*t164.*t728.*t2935.*(t253-t478)+t25.*t82.*t88.*t89.*t726.*t728.*(t4+t319).*(t253-t478);
et101 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(et79+et80+et81+et82+et83+et84)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t4+t319+t524+t598+t698+t793+t982+t1313+t1437)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t320+t482+t512+t533-t971+t1232+t1342+pT2.*(t179-t300+t507+t192.*t215)+t192.*t268)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(et85+et86+et87+et88+et89+et90)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t184+t419+t463+t532+t697+t994+t1233+t1343)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(et91+et92+et93+et94)+pT2.*t25.*t82.*t88.*t90.*t115.*t527.*t728.*2.0+pT2.*t25.*t75.*t82.*t88.*t162.*t527.*t728+pT2.*t25.*t82.*t88.*t162.*t527.*t726.*t728-pT2.*t25.*t82.*t88.*t91.*t155.*t608.*t726.*t728;
et102 = t822+t990+t1009+t1037+t1366+t1473+t1573+t1651+t1730+t1939+t2322+t2455-t189.*(t1425-t1671+t1711-t1997+t2010-t2080+t2185-t2326+t2425-t2435+t2523-t2563+t2590+t2627+t2629+t2650+t2684+t2836+t2870-t2900-t2913+t25.*t58.*t82.*t88.*t89.*t726.*t728.*(t140-t400)-q2.*t25.*t82.*t88.*t89.*t606.*t726.*t728.*2.0-q3.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t90.*t229.*t726.*t728.*(t140-t400)+pT1.*t25.*t82.*t88.*t89.*t229.*t726.*t728.*(t150-t424)+pT2.*t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t229.*t478.*t726.*t729.*(t140-t400)-pT1.*q3.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0)+(o1.*t2961)./2.0+(o2.*t2965)./2.0+t192.*t2996+t452.*t2986;
et103 = t451.*t2992-(o3.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0+t415.*(-t1564+t1599-t2300-t2341+t2356+t2779+t2828+pT1.*t25.*t82.*t88.*t89.*t225.*t308.*t726.*t729.*(t140-t400)+pT1.*t25.*t82.*t88.*t89.*t229.*t348.*t726.*t729.*(t140-t400))-t450.*(-t1621+t1664+t1736-t2408-t2476+t25.*t82.*t88.*t208.*t227.*t308.*t726.*t729.*2.0+t25.*t82.*t88.*t208.*t382.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t89.*t230.*t308.*t606.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t382.*t606.*t608.*t726.*t730.*2.0+pT1.*t25.*t82.*t88.*t89.*t229.*t308.*t726.*t729.*(t140-t400).*2.0+pT1.*t25.*t82.*t88.*t89.*t382.*t726.*t730.*(t140-t400).*(t253-t478).*2.0);
et104 = -t190.*(t919+t1097-t1193+t1236+t1271+t1450+t1516+t1567+t1769+t1854+t1980+t2158+t2178+t2250+t2264+t2297+t2493+t2516+t2722+t2755+t2786+q2.*t25.*t82.*t88.*t208.*t527.*t726.*t729.*2.0+t25.*t60.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478))-t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t726.*t728.*t2955.*(t253-t478)-t25.*t82.*t88.*t89.*t227.*t726.*t728.*t2930+t25.*t82.*t88.*t89.*t229.*t726.*t728.*t2933-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2943-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2942-t25.*t82.*t88.*t89.*t308.*t527.*t726.*t729.*t2930;
et105 = t25.*t82.*t88.*t89.*t308.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t308.*t726.*t729.*t2933.*(t253-t478);
et106 = t277+t717-t965.*2.0+t1364.*2.0-t1520-t1797.*2.0-t207.*t231.*t540.*t728.*2.0+t207.*t256.*t527.*t728+t256.*t606.*t608.*t728+t478.*t540.*t728.*(t140-t400).*2.0-t540.*t728.*(t140-t400).*(t253-t478).*2.0+pT1.*t256.*t728.*(t140-t400).*(t253-t478)+t201.*t207.*t527.*t540.*t729.*2.0+t201.*t540.*t606.*t608.*t729.*2.0+pT1.*t201.*t540.*t729.*(t140-t400).*(t253-t478).*2.0-t25.*t82.*t88.*t89.*t427.*t726.*t728.*(t140-t400).*2.0+t25.*t82.*t88.*t208.*t241.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t241.*t606.*t608.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t201.*t478.*t726.*t729.*(t140-t400).*2.0-t25.*t82.*t88.*t89.*t201.*t726.*t729.*(t140-t400).*(t253-t478).*2.0;
et107 = pT1.*t25.*t82.*t88.*t89.*t241.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
et108 = t243+t526-t742+t1147-t1345+t1432-t1530+t1594+t1714+t1774-t2037-t2083+t2126+t2133-t2146+t2153+t2161+t2224-t2372-t2387+t2430+t2452+t2518-t2559-t2575-t2614+t2691-t2790-t2820-t2837+t2886+t2901-t89.*t1500-t89.*t1615+ol2.*(t232+t346-t433+t189.*(t152-t426))+ol3.*(t165+t457+ol1.*(t150-t424))-ol2.*t75.*t91.*t190.*2.0-t208.*t527.*t540.*t728.*2.0+pT1.*t201.*t540.*t728.*(t140-t400)+pT2.*t540.*t608.*t728.*(t150-t424)+t25.*t82.*t88.*t208.*t527.*t727.*t728+t25.*t82.*t88.*t89.*t478.*t728.*t807.*(t140-t400)+t25.*t82.*t88.*t89.*t606.*t608.*t727.*t728+pT1.*t25.*t82.*t88.*t89.*t241.*t726.*t729.*(t140-t400);
et109 = t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t150-t424)+pT1.*t25.*t82.*t88.*t89.*t727.*t728.*(t140-t400).*(t253-t478)-pT1.*t25.*t75.*t82.*t88.*t91.*t201.*t527.*t726.*t729.*2.0;
et110 = -t176-t314+t407+t618+t695-t792+t958+t968+t1260+t1326+t1551-t1559+t1662+t1777+t2222+t2388-t192.*(et106+et107)+t189.*(et108+et109)+t452.*(t862+t1070-t1192+t1206+t1266+t1394+t1475+t1659+t1773+t1852+t1978+t2031+t2145+t2260+t2278+t2450+t2517+t2654+t2753+t2784+q1.*t89.*t1525+q3.*t25.*t82.*t88.*t208.*t527.*t726.*t729.*2.0+t25.*t63.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478))-ol3.*t2984-ol2.*t2995-t190.*t3012-t415.*t2997+t450.*t2996;
et111 = -t451.*(-t888+t1023+t1114-t1197+t1268+t1362-t1490-t1612-t1666+t1853+t1979+t2032+t2101+t2193+t2262-t2612+t2754+t2785+t25.*t60.*t82.*t88.*t89.*t726.*t728.*(t140-t400)+t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t140-t400)-q0.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t350.*t478.*t726.*t729.*(t140-t400)-pT1.*q0.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0)-t527.*t540.*t728.*t2930+t540.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t540.*t728.*t2933.*(t253-t478)+t25.*t75.*t82.*t88.*t231.*t267.*t728;
et112 = t25.*t75.*t82.*t88.*t215.*t527.*t728+t25.*t82.*t88.*t231.*t267.*t726.*t728+t25.*t82.*t88.*t215.*t527.*t726.*t728+t25.*t82.*t88.*t185.*t427.*t728.*(t140-t400)+t25.*t82.*t88.*t213.*t728.*(t140-t400).*(t253-t478)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t203+t246+t345-t431+t596+t708-t880-t932+t1000+t1133-t1290-t1358-t1523+t1751+t1888+t189.*(t150-t424).*2.0+t478.*t549.*t728.*(t140-t400))+t25.*t82.*t88.*t91.*t160.*t726.*t728.*(t253-t478)-t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t172+t455+t587-t884-t911+t993+t1109-t1292-t1360-t1498+t1726+t1842+t27.*t75.*t90.*2.0+t478.*t543.*t728.*(t140-t400))+t25.*t82.*t88.*t89.*t231.*t726.*t728.*t2930;
et113 = t25.*t82.*t88.*t89.*t427.*t726.*t728.*t2933-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2972-t25.*t82.*t88.*t89.*t201.*t527.*t726.*t729.*t2930+t25.*t82.*t88.*t89.*t201.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t201.*t726.*t729.*t2933.*(t253-t478);
et114 = -t717+t788+t2363-t2454+t192.*t691+ol1.*(t165+t457+ol1.*(t150-t424)).*2.0-t190.*(t173+t462+ol1.*(t152-t426))-t189.*(t92.*t160.*6.0+t189.*(dsty.*t92.*2.4e+1-t93.*t310.*2.4e+1)+ol1.*t75.*t91.*6.0-t75.*t92.*t190.*6.0)+t90.*t201.*t1525+t91.*t608.*t1626+t90.*t427.*t2476+t25.*t82.*t88.*t208.*t527.*t728.*t749-t25.*t82.*t88.*t90.*t231.*t606.*t726.*t728.*2.0+t25.*t82.*t88.*t89.*t231.*t606.*t728.*t807.*2.0+t25.*t82.*t88.*t208.*t480.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t208.*t427.*t527.*t729.*t807.*2.0+t25.*t82.*t88.*t89.*t606.*t608.*t728.*t749-t25.*t82.*t88.*t90.*t606.*t608.*t728.*t807.*2.0+pT1.*t25.*t75.*t82.*t88.*t92.*t527.*t726.*t728.*6.0-pT1.*t25.*t75.*t82.*t88.*t91.*t527.*t728.*t807.*4.0+t25.*t75.*t82.*t88.*t91.*t478.*t527.*t726.*t729.*4.0;
et115 = t25.*t82.*t88.*t89.*t480.*t606.*t608.*t726.*t730.*2.0-t25.*t82.*t88.*t89.*t427.*t606.*t608.*t729.*t807.*2.0-pT1.*t25.*t82.*t88.*t89.*t201.*t726.*t728.*(t150-t424).*2.0+pT2.*t25.*t82.*t88.*t89.*t231.*t726.*t728.*(t150-t424).*2.0+pT1.*t25.*t82.*t88.*t89.*t201.*t728.*t807.*(t140-t400).*2.0-pT2.*t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t150-t424).*2.0-pT2.*t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t152-t426)+pT2.*t25.*t82.*t88.*t89.*t608.*t728.*t807.*(t150-t424).*2.0-t25.*t82.*t88.*t89.*t479.*t608.*t726.*t729.*(t150-t424).*2.0+pT1.*t25.*t82.*t88.*t91.*t726.*t728.*(t140-t400).*(t253-t478).*2.0+pT1.*t25.*t82.*t88.*t89.*t728.*t749.*(t140-t400).*(t253-t478);
et116 = pT1.*t25.*t82.*t88.*t90.*t726.*t728.*(t150-t424).*(t253-t478).*2.0+pT1.*t25.*t82.*t88.*t89.*t726.*t728.*(t152-t426).*(t253-t478)-pT1.*t25.*t82.*t88.*t90.*t728.*t807.*(t140-t400).*(t253-t478).*2.0-pT1.*t25.*t82.*t88.*t89.*t728.*t807.*(t150-t424).*(t253-t478).*2.0+t25.*t82.*t88.*t90.*t478.*t726.*t729.*(t140-t400).*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t478.*t726.*t729.*(t150-t424).*(t253-t478).*2.0-t25.*t82.*t88.*t89.*t478.*t729.*t807.*(t140-t400).*(t253-t478).*2.0+t25.*t82.*t88.*t89.*t427.*t478.*t726.*t730.*(t140-t400).*(t253-t478).*2.0;
et117 = t243+t526-t742+t1147-t1345+t1432-t1530+t1594+t1714+t1774-t2037-t2083+t2126+t2133-t2146+t2153+t2161+t2224-t2372-t2387+t2430+t2452+t2518-t2559-t2575-t2614+t2691-t2790-t2820-t2837+t2886+t2901+ol2.*(t232+t346-t433+t189.*(t152-t426))+ol3.*(t165+t457+ol1.*(t150-t424))-ol2.*t75.*t91.*t190.*2.0+t29.*t203.*t527.*t728.*2.0-t208.*t527.*t540.*t728+t103.*t571.*t728.*(t253-t478)+ol1.*ol3.*t606.*t608.*t728.*2.0+pT1.*t201.*t540.*t728.*(t140-t400)+pT2.*t540.*t608.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t478.*t728.*t807.*(t140-t400)+pT1.*t25.*t82.*t88.*t89.*t241.*t726.*t729.*(t140-t400);
et118 = t25.*t82.*t88.*t89.*t252.*t608.*t726.*t729.*(t150-t424)-pT1.*t25.*t75.*t82.*t88.*t91.*t201.*t527.*t726.*t729.*2.0;
et119 = t174+t303+t417+t518+t556+t619+t719+t744+t806+t951+t957+t1038+t1092+t1459+t1461+t1463+t1472+t1474+t1574+t1595+t1794+t1941+t1999+t2034+t2127+t2186+t2418+t2436+t2511+t2619+t2711-t189.*(et114+et115+et116)-t190.*(t162+t359+t360+t373+t421+t469+t472+t720+t803+t840+t1048+t1237+t1383+t1411+t1531+t1554+t1698+t1912+t1928+t2071+t2106+t2125+t2129+t2154+t2159+t2167+t2247+t2277+t2383+t2391+t2545+t2562+t2565+t2573+t2576+t2594+t2635+t2727+t2771+t2809+t2853+t2892+t2895+t2912+t44.*t205.*t527.*t728+t208.*t527.*t548.*t728+ol3.*t27.*t728.*(t140-t400).*(t253-t478).*2.0+ol2.*ol3.*t606.*t608.*t728.*2.0+t25.*t82.*t88.*t89.*t608.*t660.*t726.*t728);
et120 = -t450.*(t1425-t1671+t1711-t1997+t2010-t2080+t2185-t2326+t2425-t2435+t2523-t2563+t2590+t2627+t2629+t2650+t2684+t2836+t2870-t2900-t2913+t25.*t58.*t82.*t88.*t89.*t726.*t728.*(t140-t400)-q2.*t25.*t82.*t88.*t89.*t606.*t726.*t728.*2.0-q3.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t90.*t229.*t726.*t728.*(t140-t400)+pT1.*t25.*t82.*t88.*t89.*t229.*t726.*t728.*(t150-t424)+pT2.*t25.*t82.*t88.*t89.*t230.*t726.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t229.*t478.*t726.*t729.*(t140-t400)-pT1.*q3.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0)+ol2.*t2982+ol1.*t2984-t451.*t3017-t452.*t3020+t192.*(et117+et118);
et121 = t415.*(-t1666-t1695+t1742-t1961+t2041+t2050+t2207-t2349-t2421+t2441+t2521+t2568-t2577+t2639+t2648+t2664+t2696+t2848+t2873-t2902-t2916+t25.*t60.*t82.*t88.*t89.*t726.*t728.*(t140-t400)-pT1.*t25.*t75.*t82.*t88.*t91.*t196.*t726.*t728.*2.0-q0.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t90.*t225.*t726.*t728.*(t140-t400)+pT2.*t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t150-t424)+pT1.*t25.*t82.*t88.*t89.*t225.*t726.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t225.*t478.*t726.*t729.*(t140-t400)-pT1.*q0.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0);
et122 = -t25.*t82.*t88.*t89.*t231.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t90.*t608.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))-t25.*t82.*t88.*t89.*t608.*t728.*t807.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t90.*t726.*t728.*t2933.*(t253-t478)-t25.*t82.*t88.*t89.*t728.*t807.*t2933.*(t253-t478);
et123 = -t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t164+t381+t453+t587+t671+t675+t732+t781+t845+t1035+t1212+t1347+t1508+t1536+t2039+t2147+t208.*t527.*t542.*t728+t207.*t527.*t728.*(t47-t52)+t606.*t608.*t728.*(t47-t52)+pT1.*t728.*(t47-t52).*(t140-t400).*(t253-t478))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t186+t270+t405-t709+t1162-t1349-t1537-t2040-t2148+pT1.*(t165+t457+ol1.*(t150-t424))-pT1.*t75.*t91.*t189.*2.0+t191.*t207.*t527.*t728-t208.*t527.*t543.*t728+t191.*t606.*t608.*t728+pT1.*t191.*t728.*(t140-t400).*(t253-t478)+pT1.*t201.*t543.*t728.*(t140-t400)+pT2.*t543.*t608.*t728.*(t150-t424));
et124 = -t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t244+t272+t357+t650+t710+t1182-t1385-t1557-t2072-t2170+pT1.*(t232+t346-t433+t189.*(t152-t426))+ol2.*(t140-t400).*2.0+pT1.*t189.*(t152-t426)-pT1.*t75.*t91.*t190.*2.0-t208.*t527.*t549.*t728+t207.*t527.*t728.*(t51-t55)+t606.*t608.*t728.*(t51-t55)+pT1.*t728.*(t51-t55).*(t140-t400).*(t253-t478)+pT1.*t201.*t549.*t728.*(t140-t400)+pT2.*t549.*t608.*t728.*(t150-t424))-t25.*t82.*t88.*t89.*t201.*t726.*t728.*t2933-t25.*t82.*t88.*t90.*t527.*t726.*t728.*t2930+t25.*t82.*t88.*t89.*t527.*t728.*t807.*t2930-t25.*t82.*t88.*t89.*t427.*t527.*t726.*t729.*t2930;
et125 = t25.*t82.*t88.*t89.*t427.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t427.*t726.*t729.*t2933.*(t253-t478);
et126 = t954+t1004+t1019+t1456+t1513+t1682+t1759+t1968+t2347+t2473-(o1.*t2963)./2.0-(o3.*t2965)./2.0-t190.*t3006-t189.*t3017+t452.*t2980+t450.*t2992+t415.*(t1191-t1579-t1598-t1685+t2199-t2315+t2317+t2375-t2494+t2794+t2842+pT1.*t25.*t82.*t88.*t726.*t728.*(t140-t400).*2.0-pT1.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t89.*t225.*t350.*t726.*t729.*(t140-t400));
et127 = -t192.*(-t888+t1023+t1114-t1197+t1268+t1362-t1490-t1612-t1666+t1853+t1979+t2032+t2101+t2193+t2262-t2612+t2754+t2785+t25.*t60.*t82.*t88.*t89.*t726.*t728.*(t140-t400)+t25.*t82.*t88.*t89.*t198.*t726.*t728.*(t140-t400)-q0.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t350.*t478.*t726.*t729.*(t140-t400)-pT1.*q0.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0)-(o2.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0;
et128 = -t451.*(t1621+t1688+t1763+t2408+t2476-t25.*t82.*t88.*t208.*t226.*t350.*t726.*t729.*2.0+t25.*t82.*t88.*t208.*t385.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t200.*t350.*t606.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t385.*t606.*t608.*t726.*t730.*2.0-pT1.*t25.*t82.*t88.*t89.*t198.*t350.*t726.*t729.*(t140-t400).*2.0+pT1.*t25.*t82.*t88.*t89.*t385.*t726.*t730.*(t140-t400).*(t253-t478).*2.0)+t25.*t75.*t82.*t88.*t226.*t267.*t728+t25.*t82.*t88.*t226.*t267.*t726.*t728+t25.*t82.*t88.*t89.*t200.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t726.*t728.*t2953.*(t253-t478)-t25.*t82.*t88.*t89.*t198.*t726.*t728.*t2933+t25.*t82.*t88.*t89.*t226.*t726.*t728.*t2930;
et129 = -t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2939-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2938-t25.*t82.*t88.*t89.*t350.*t527.*t726.*t729.*t2930+t25.*t82.*t88.*t89.*t350.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t350.*t726.*t729.*t2933.*(t253-t478);
et130 = t813+t961+t1003+t1335+t1466+t1512-t2471-(o2.*t2961)./2.0+(o1.*t2965)./2.0-(o3.*t2963)./2.0-t192.*t2997-t190.*t3011+t452.*t2991+t451.*(t1191-t1579-t1598-t1685+t2199-t2315+t2317+t2375-t2494+t2794+t2842+pT1.*t25.*t82.*t88.*t726.*t728.*(t140-t400).*2.0-pT1.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t89.*t225.*t350.*t726.*t729.*(t140-t400));
et131 = t189.*(-t1666-t1695+t1742-t1961+t2041+t2050+t2207-t2349-t2421+t2441+t2521+t2568-t2577+t2639+t2648+t2664+t2696+t2848+t2873-t2902-t2916+t25.*t60.*t82.*t88.*t89.*t726.*t728.*(t140-t400)-pT1.*t25.*t75.*t82.*t88.*t91.*t196.*t726.*t728.*2.0-q0.*t25.*t82.*t88.*t89.*t606.*t608.*t726.*t729.*2.0+pT1.*t25.*t82.*t88.*t90.*t225.*t726.*t728.*(t140-t400)+pT2.*t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t150-t424)+pT1.*t25.*t82.*t88.*t89.*t225.*t726.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t225.*t478.*t726.*t729.*(t140-t400)-pT1.*q0.*t25.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478).*2.0);
et132 = t450.*(-t1564+t1599-t2300-t2341+t2356+t2779+t2828+pT1.*t25.*t82.*t88.*t89.*t225.*t308.*t726.*t729.*(t140-t400)+pT1.*t25.*t82.*t88.*t89.*t229.*t348.*t726.*t729.*(t140-t400))+t415.*(t1621+t1688+t1763+t2408+t2476+t25.*t82.*t88.*t196.*t208.*t348.*t726.*t729.*2.0-t25.*t82.*t88.*t208.*t383.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t197.*t348.*t606.*t726.*t729.*2.0-t25.*t82.*t88.*t89.*t383.*t606.*t608.*t726.*t730.*2.0-pT1.*t25.*t82.*t88.*t89.*t225.*t348.*t726.*t729.*(t140-t400).*2.0-pT1.*t25.*t82.*t88.*t89.*t383.*t726.*t730.*(t140-t400).*(t253-t478).*2.0)+t25.*t82.*t88.*t89.*t197.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424));
et133 = t25.*t82.*t88.*t266.*t348.*t729.*(t140-t400).*(t253-t478)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(-t873-t1121+t1277+t1862+t1986+pT1.*t225.*t543.*t728.*(t140-t400))+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t869-t1120+t1273+t1858+t1983+pT1.*t225.*t542.*t728.*(t140-t400))-t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(-t899-t1155+t1304+t1907+t2028+pT1.*t225.*t549.*t728.*(t140-t400))+t25.*t75.*t82.*t88.*t267.*t348.*t527.*t729+t25.*t82.*t88.*t213.*t348.*t606.*t608.*t729+t25.*t82.*t88.*t267.*t348.*t527.*t726.*t729-t25.*t82.*t88.*t89.*t196.*t726.*t728.*t2930-t25.*t82.*t88.*t89.*t225.*t726.*t728.*t2933+t25.*t82.*t88.*t89.*t348.*t527.*t726.*t729.*t2930;
et134 = -t25.*t82.*t88.*t89.*t348.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))-t25.*t82.*t88.*t89.*t348.*t726.*t729.*t2933.*(t253-t478)+pT1.*t25.*t82.*t88.*t91.*t160.*t348.*t726.*t729.*(t253-t478);
et135 = t212+t274.*2.0+t275+t353-t469+t704+t1177-t1383-t1411-t1554-t1698+t2053-t2071+t2078+t2113-t2167-t2247-t2277-t2391+t2533+t2543-t2545-t2573-t2594-t2635+t2713-t2771-t2809-t2853+t2884+t2891+t2906-t89.*t1528-t89.*t1636+ol1.*(t232+t346-t433+t189.*(t152-t426))+t189.*(t173+t462+ol1.*(t152-t426))+t6.*t91.*t189.*2.0-ol2.*t75.*t91.*t192.*2.0-t208.*t527.*t548.*t728.*2.0+pT1.*t201.*t548.*t728.*(t140-t400)+pT2.*t548.*t608.*t728.*(t150-t424)+t25.*t82.*t88.*t208.*t527.*t728.*t733+t25.*t82.*t88.*t89.*t479.*t726.*t728.*(t150-t424);
et136 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t150-t424)+t25.*t82.*t88.*t89.*t606.*t608.*t728.*t733-pT2.*t25.*t75.*t82.*t88.*t92.*t608.*t726.*t728.*2.0-t25.*t75.*t82.*t88.*t91.*t294.*t527.*t726.*t729.*2.0+pT1.*t25.*t75.*t82.*t88.*t92.*t726.*t728.*(t253-t478).*3.0+t25.*t82.*t88.*t89.*t201.*t294.*t726.*t729.*(t140-t400)+t25.*t75.*t82.*t88.*t91.*t478.*t726.*t729.*(t253-t478)+pT1.*t25.*t82.*t88.*t89.*t728.*t733.*(t140-t400).*(t253-t478)+pT2.*t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t150-t424);
et137 = t163+t367+t409+t416+t438+t557+t743+t797+t816+t975+t979+t983+t1185+t1295+t1338+t1341+t1549+t1571+t1684+t1732+t1804+t1881+t2257+t2308+t2403+ol3.*t2982-ol1.*t2995-t192.*t3012-t415.*t3011-t451.*t3006+t452.*t3010+t189.*(et135+et136);
et138 = -t190.*(-t217-t277+t783+t1520+t1839.*2.0+t2454+ol1.*t75.*t91.*t189.*4.0+t201.*t207.*t548.*t728.*2.0+t207.*t255.*t527.*t728+t255.*t606.*t608.*t728+t427.*t548.*t606.*t728.*2.0+t548.*t608.*t641.*t728.*2.0-t208.*t548.*t728.*(t253-t478).*2.0+pT1.*t255.*t728.*(t140-t400).*(t253-t478)+t294.*t548.*t729.*(t140-t400).*(t253-t478).*2.0+t207.*t231.*t527.*t548.*t729.*2.0+t231.*t548.*t606.*t608.*t729.*2.0+t25.*t82.*t88.*t208.*t273.*t527.*t726.*t730.*2.0+t25.*t82.*t88.*t89.*t427.*t641.*t726.*t728.*2.0+t25.*t82.*t88.*t89.*t231.*t608.*t641.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t273.*t606.*t608.*t726.*t730.*2.0-t25.*t75.*t82.*t88.*t91.*t294.*t726.*t729.*(t253-t478).*2.0+pT1.*t25.*t82.*t88.*t89.*t273.*t726.*t730.*(t140-t400).*(t253-t478).*2.0);
et139 = -t450.*(t919+t1097-t1193+t1236+t1271+t1450+t1516+t1567+t1769+t1854+t1980+t2158+t2178+t2250+t2264+t2297+t2493+t2516+t2722+t2755+t2786+q2.*t25.*t82.*t88.*t208.*t527.*t726.*t729.*2.0+t25.*t60.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478))-t527.*t548.*t728.*t2930+t548.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t548.*t728.*t2933.*(t253-t478)+t25.*t82.*t88.*t89.*t427.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t726.*t728.*t2977.*(t253-t478);
et140 = t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t188+t269+t345-t432+t492-t876-t1132-t1354-t1702-t1750-t1887+t26.*(t150-t424)+t189.*(t150-t424).*2.0+pT2.*(t165+t457+ol1.*(t150-t424))+t207.*t527.*t728.*(t44-t48)+t606.*t608.*t728.*(t44-t48)+t208.*t542.*t728.*(t253-t478)+pT1.*t728.*(t44-t48).*(t140-t400).*(t253-t478))-t25.*t82.*t88.*t89.*t201.*t726.*t728.*t2930-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2970-t25.*t82.*t88.*t89.*t231.*t527.*t726.*t729.*t2930;
et141 = t25.*t82.*t88.*t89.*t231.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t231.*t726.*t729.*t2933.*(t253-t478);
et142 = t812+t1017+t1334-t1457-t1543+t1681+t1758+t1966+t2346+t2472-t192.*(t862+t1070-t1192+t1206+t1266+t1394+t1475+t1659+t1773+t1852+t1978+t2031+t2145+t2260+t2278+t2450+t2517+t2654+t2753+t2784+q1.*t89.*t1525+q3.*t25.*t82.*t88.*t208.*t527.*t726.*t729.*2.0+t25.*t63.*t82.*t88.*t89.*t726.*t729.*(t140-t400).*(t253-t478))+(o3.*t2961)./2.0-(o2.*t2963)./2.0-t190.*t3010+t189.*t3020-t415.*t2991-t451.*t2980-t450.*t2986+(o1.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0;
et143 = t452.*(t1621+t1763+t2408+t2476+t25.*t82.*t88.*t89.*t97.*t726.*t728.*(t140-t400)+t25.*t82.*t88.*t195.*t208.*t349.*t726.*t729.*2.0+t25.*t82.*t88.*t208.*t384.*t527.*t726.*t730.*2.0-t25.*t82.*t88.*t89.*t228.*t349.*t606.*t726.*t729.*2.0+t25.*t82.*t88.*t89.*t384.*t606.*t608.*t726.*t730.*2.0+pT1.*t25.*t82.*t88.*t89.*t199.*t349.*t726.*t729.*(t140-t400).*2.0+pT1.*t25.*t82.*t88.*t89.*t384.*t726.*t730.*(t140-t400).*(t253-t478).*2.0)+t25.*t82.*t88.*t213.*t228.*t606.*t728+t25.*t82.*t88.*t185.*t199.*t728.*(t140-t400)-t25.*t82.*t88.*t89.*t228.*t726.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t726.*t728.*t2957.*(t253-t478);
et144 = -t25.*t82.*t88.*t89.*t195.*t726.*t728.*t2930+t25.*t82.*t88.*t89.*t199.*t726.*t728.*t2933-t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2947-t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2946-t25.*t82.*t88.*t89.*t349.*t527.*t726.*t729.*t2930+t25.*t82.*t88.*t89.*t349.*t608.*t726.*t729.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t89.*t349.*t726.*t729.*t2933.*(t253-t478);
et145 = t4+t322-t599-t699+t796-t1327-t415.*(-t869-t1120+t1273+t1858+t1983+pT1.*t225.*t542.*t728.*(t140-t400))+pT3.*t2984+pT2.*t2995+t189.*t381+t192.*t2972+t451.*t2938+t450.*t2942-t452.*t2946-t190.*(t188+t269+t345-t432-t876-t1132-t1354-t1702-t1750-t1887-t189.*t660+t26.*(t150-t424)+t189.*(t150-t424)+pT2.*(t165+t457+ol1.*(t150-t424))+t207.*t527.*t728.*(t44-t48)+t606.*t608.*t728.*(t44-t48)+t208.*t542.*t728.*(t253-t478)+pT1.*t728.*(t44-t48).*(t140-t400).*(t253-t478));
et146 = -t189.*(t358+t655-t732+t751+t1161-t1347-t1536-t2039-t2147-t89.*t1504-t89.*t1616+pT2.*(t232+t346-t433+t189.*(t152-t426))+pT3.*(t165+t457+ol1.*(t150-t424))+pT2.*t189.*(t152-t426)-t208.*t527.*t542.*t728.*2.0+pT1.*t201.*t542.*t728.*(t140-t400)+pT2.*t542.*t608.*t728.*(t150-t424)+t25.*t82.*t88.*t208.*t527.*t728.*t748+t25.*t82.*t88.*t89.*t606.*t608.*t728.*t748+pT1.*t25.*t82.*t88.*t89.*t728.*t748.*(t140-t400).*(t253-t478))+t266.*t527.*t542.*t728+t527.*t542.*t728.*t2930;
et147 = -t542.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t325.*t542.*t728.*(t253-t478)-t542.*t728.*t2933.*(t253-t478)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(pT3.*t641.*2.0-t98.*(t150-t424)+t207.*t259.*t527.*t728+t259.*t606.*t608.*t728+pT1.*t259.*t728.*(t140-t400).*(t253-t478))-t25.*t82.*t88.*t89.*t726.*t728.*t2925.*(t253-t478)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2928;
et148 = t183+t394-t534-t696-t1328-t415.*(-t873-t1121+t1277+t1862+t1986+pT1.*t225.*t543.*t728.*(t140-t400))+t189.*(t204+t267+t459+t474+t709+t779+t1036+t1213+t1349+t1509+t1537+t2040+t2148+t89.*t1506+t89.*t1617+t208.*t527.*t543.*t728.*2.0-t25.*t82.*t88.*t208.*t527.*t728.*t747-t25.*t82.*t88.*t89.*t606.*t608.*t728.*t747-pT1.*t25.*t82.*t88.*t89.*t728.*t747.*(t140-t400).*(t253-t478))+pT2.*t2982+pT1.*t2984+t189.*t267+t190.*t2970+t451.*t2939+t450.*t2943-t452.*t2947+t192.*(t172+t455+t587-t884-t911+t993+t1109-t1292-t1360-t1498+t1726+t1842+t27.*t75.*t90.*2.0+t478.*t543.*t728.*(t140-t400))+t266.*t527.*t543.*t728+t527.*t543.*t728.*t2930;
et149 = -t543.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t325.*t543.*t728.*(t253-t478)-t543.*t728.*t2933.*(t253-t478)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(t209.*-2.0+t207.*t257.*t527.*t728+t257.*t606.*t608.*t728+pT1.*t257.*t728.*(t140-t400).*(t253-t478))-t25.*t82.*t88.*t89.*t726.*t728.*t2926.*(t253-t478)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2928;
et150 = t321+t483+t535+t794-t1344-t415.*(-t899-t1155+t1304+t1907+t2028+pT1.*t225.*t549.*t728.*(t140-t400))+t192.*(t203+t246+t345-t431+t596+t708-t880-t932+t1000+t1133-t1290-t1358-t1523+t1751+t1888+t189.*(t150-t424).*2.0+t478.*t549.*t728.*(t140-t400))-pT3.*t2982+pT1.*t2995+t190.*t267+t189.*t380+t190.*t2977+t451.*t2953+t450.*t2955-t452.*t2957;
et151 = -t189.*(t244+t272+t357+t650+t710+t1182-t1385-t1557-t2072-t2170-t89.*t1533-t89.*t1647+pT1.*(t232+t346-t433+t189.*(t152-t426))+ol2.*(t140-t400).*2.0+pT1.*t189.*(t152-t426)-pT1.*t75.*t91.*t190.*2.0-t208.*t527.*t549.*t728.*2.0+pT1.*t201.*t549.*t728.*(t140-t400)+pT2.*t549.*t608.*t728.*(t150-t424)+t25.*t82.*t88.*t208.*t527.*t728.*t752+t25.*t82.*t88.*t89.*t606.*t608.*t728.*t752+pT1.*t25.*t82.*t88.*t89.*t728.*t752.*(t140-t400).*(t253-t478))+t266.*t527.*t549.*t728+t527.*t549.*t728.*t2930;
et152 = -t549.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t325.*t549.*t728.*(t253-t478)-t549.*t728.*t2933.*(t253-t478)-t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(pT3.*(t140-t400).*-2.0-t97.*(t150-t424)+t207.*t258.*t527.*t728+t258.*t606.*t608.*t728+pT1.*t258.*t728.*(t140-t400).*(t253-t478))+t25.*t82.*t88.*t89.*t527.*t726.*t728.*t2926+t25.*t82.*t88.*t89.*t608.*t726.*t728.*t2925;
et153 = V3+d6Xd2+t192.*(-t176-t314+t407+t618+t695-t792+t958+t968+t1260+t1326+t1551-t1559+t1662+t1777+t2222+t2388+t25.*t75.*t82.*t88.*t231.*t267.*t728+t25.*t75.*t82.*t88.*t215.*t527.*t728+t25.*t82.*t88.*t231.*t267.*t726.*t728+t25.*t82.*t88.*t215.*t527.*t726.*t728+t25.*t82.*t88.*t185.*t427.*t728.*(t140-t400)+t25.*t82.*t88.*t213.*t728.*(t140-t400).*(t253-t478)+t25.*t82.*t88.*t91.*t160.*t726.*t728.*(t253-t478))+t189.*(t174+t303+t417+t518)+t450.*(et102+et103+et104+et105)-t192.*(t176+t314)+t192.*(et110+et111+et112+et113);
et154 = t415.*(t813+t961+t1003+t1335+t1466+t1512-t2471+t25.*t82.*t88.*t266.*t348.*t729.*(t140-t400).*(t253-t478)+t25.*t75.*t82.*t88.*t267.*t348.*t527.*t729+t25.*t82.*t88.*t213.*t348.*t606.*t608.*t729+t25.*t82.*t88.*t267.*t348.*t527.*t726.*t729+pT1.*t25.*t82.*t88.*t91.*t160.*t348.*t726.*t729.*(t253-t478))+t189.*(et119+et120+et121+et122+et123+et124+et125)+t189.*(t174+t303+t417+t518+t556+t619+t719+t744+t806+t951+t957+t1038+t1092+t1459+t1461+t1463+t1472+t1474+t1574+t1595+t1794+t1941+t1999+t2034+t2127+t2186+t2418+t2436+t2511+t2619+t2711)+t163.*t190+t189.*t303+t451.*(et126+et127+et128+et129)+t415.*(et130+et131+et132+et133+et134)+t190.*(et137+et138+et139+et140+et141)+t190.*(t163+t367+t409+t416+t438+t557+t743+t797+t816+t975+t979+t983+t1185+t1295+t1338+t1341+t1549+t1571+t1684+t1732+t1804+t1881+t2257+t2308+t2403)-t89.*(d4V1.*pT2+d6Xd3.*pT2);
et155 = t450.*(t822+t990+t1009+t1037+t1366+t1473+t1573+t1651+t1730+t1939+t2322+t2455)-t452.*(t812+t1017+t1334-t1457-t1543+t1681+t1758+t1966+t2346+t2472+t25.*t82.*t88.*t213.*t228.*t606.*t728+t25.*t82.*t88.*t185.*t199.*t728.*(t140-t400))+t451.*(t954+t1004+t1019+t1456+t1513+t1682+t1759+t1968+t2347+t2473+t25.*t75.*t82.*t88.*t226.*t267.*t728+t25.*t82.*t88.*t226.*t267.*t726.*t728)-t452.*(et142+et143+et144)-t190.*(-t163+t313+t388)-t85.*t251.*(q3.*t2961.*(-1.0./2.0)+(q0.*t2965)./2.0+(q2.*t2963)./2.0+(q1.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0)-t86.*t250.*((q0.*t2961)./2.0+(q1.*t2963)./2.0+(q3.*t2965)./2.0-(q2.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0);
et156 = -t87.*t249.*((q1.*t2961)./2.0-(q0.*t2963)./2.0+(q2.*t2965)./2.0+(q3.*(-t1372-t1960+t2004+t2636+t2694+pT1.*t1891))./2.0)-t25.*t82.*t88.*t164.*t387.*t608.*t728.*2.0+t25.*t82.*t88.*t211.*t606.*t608.*t728+t25.*t82.*t88.*t164.*t527.*t728.*t2930+t25.*t82.*t88.*t213.*t608.*t728.*(t387-t725-t986-t1504-t1616+pT2.*(t203+t305+t456+t189.*(t150-t424))+pT3.*(t164+t453+t587)+pT2.*t189.*(t150-t424))+t25.*t82.*t88.*t213.*t728.*t2933.*(t253-t478)-t25.*t82.*t88.*t183.*t728.*(t140-t400).*(t253-t478)+t25.*t82.*t88.*t89.*t608.*t726.*t728.*(-t4-t322+t514+t599+t699-t796+t970+t1262+t1327)+pT1.*t25.*t82.*t88.*t160.*t173.*t728.*(t253-t478);
et157 = -t25.*t82.*t88.*t89.*t608.*t726.*t728.*(et145+et146+et147)+t25.*t82.*t88.*t89.*t527.*t726.*t728.*(-t183+t410+t534+t696+t972+t1264+t1328+t192.*t213)-t25.*t82.*t88.*t89.*t608.*t726.*t728.*(t4+t322)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(t321+t483+t535+t794-t1344+t190.*t267+t189.*t380+t266.*t527.*t549.*t728+t325.*t549.*t728.*(t253-t478))-t25.*t82.*t88.*t89.*t527.*t726.*t728.*(et148+et149)+t25.*t82.*t88.*t89.*t726.*t728.*(t253-t478).*(et150+et151+et152)-pT1.*t25.*t82.*t88.*t90.*t115.*t527.*t728.*2.0+pT1.*t25.*t75.*t82.*t88.*t212.*t527.*t728+pT1.*t25.*t82.*t88.*t212.*t527.*t726.*t728+pT1.*t25.*t82.*t88.*t91.*t156.*t726.*t728.*(t253-t478);
et158 = V4+d2Xd4+t451.*((o1.*t481.*t631.*t765)./2.0+(o2.*t481.*t631.*t773)./2.0-(o3.*t481.*t631.*t772)./2.0+t450.*t500.*t631.*t765+t451.*t500.*t631.*t766+t452.*t500.*t631.*t772-t415.*t481.*t631.*t856-t450.*t481.*t631.*t854-t452.*t481.*t631.*t1106-t451.*t481.*t631.*(t552+t602+t40.*t202.*t504.*8.0)-q2.*t415.*t428.*t631.*t773.*4.0-t415.*t481.*t632.*t773.*(t297-t500)+t450.*t481.*t632.*t765.*(t297-t500)+t451.*t481.*t632.*t766.*(t297-t500)+t452.*t481.*t632.*t772.*(t297-t500));
et159 = t450.*(o1.*t481.*t631.*t766.*(-1.0./2.0)+(o2.*t481.*t631.*t772)./2.0+(o3.*t481.*t631.*t773)./2.0+t450.*t501.*t631.*t765+t451.*t501.*t631.*t766+t452.*t501.*t631.*t772-t451.*t481.*t631.*t854+t452.*t481.*t631.*t857+t415.*t481.*t631.*t1105-t450.*t481.*t631.*(t551+t602+t41.*t202.*t504.*8.0)-q3.*t415.*t428.*t631.*t773.*4.0-t415.*t481.*t632.*t773.*(t296-t501)+t450.*t481.*t632.*t765.*(t296-t501)+t451.*t481.*t632.*t766.*(t296-t501)+t452.*t481.*t632.*t772.*(t296-t501));
et160 = t452.*(o2.*t481.*t631.*t765.*(-1.0./2.0)+(o3.*t481.*t631.*t766)./2.0+(o1.*t481.*t631.*t773)./2.0+t415.*t499.*t631.*t773-t415.*t481.*t631.*t855+t450.*t481.*t631.*t857-t451.*t481.*t631.*t1106+t452.*t481.*t631.*(t552+t602-t39.*t202.*t504.*8.0)-q1.*t428.*t450.*t631.*t765.*4.0-q1.*t428.*t451.*t631.*t766.*4.0-q1.*t428.*t452.*t631.*t772.*4.0-t415.*t481.*t622.*t632.*t773+t450.*t481.*t622.*t632.*t765+t451.*t481.*t622.*t632.*t766+t452.*t481.*t622.*t632.*t772);
et161 = t415.*((o2.*t481.*t631.*t766)./2.0+(o3.*t481.*t631.*t765)./2.0+(o1.*t481.*t631.*t772)./2.0+t450.*t498.*t631.*t765+t451.*t498.*t631.*t766+t452.*t498.*t631.*t772-t451.*t481.*t631.*t856-t452.*t481.*t631.*t855+t450.*t481.*t631.*t1105+t415.*t481.*t631.*(t551+t602-t38.*t202.*t504.*8.0)-q0.*t415.*t428.*t631.*t773.*4.0+t415.*t481.*t621.*t632.*t773-t450.*t481.*t621.*t632.*t765-t451.*t481.*t621.*t632.*t766-t452.*t481.*t621.*t632.*t772)+t85.*t251.*((q2.*t481.*t631.*t765)./2.0-(q3.*t481.*t631.*t766)./2.0-(q0.*t481.*t631.*t772)./2.0+(q1.*t481.*t631.*t773)./2.0)+t86.*t250.*((q0.*t481.*t631.*t766)./2.0+(q1.*t481.*t631.*t765)./2.0-(q2.*t481.*t631.*t773)./2.0-(q3.*t481.*t631.*t772)./2.0);
et162 = -t87.*t249.*((q0.*t481.*t631.*t765)./2.0-(q1.*t481.*t631.*t766)./2.0+(q2.*t481.*t631.*t772)./2.0-(q3.*t481.*t631.*t773)./2.0);
v2_alpha2 = [et95+et96+et97+et98+et99+et100+et101;et153+et154+et155+et156+et157;et158+et159+et160+et161+et162];
end


function V1 = Vf_SuspendedLoadxyDst(obj,in2,in3,in4)
%Vf_SuspendedLoadxyDst
%    V1 = Vf_SuspendedLoadxyDst(OBJ,IN2,IN3,IN4)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:00:59

Xd3 = in3(:,3);
dXd3 = in3(:,7);
dpl3 = in2(13,:);
f11 = in4(:,1);
f12 = in4(:,2);
pl3 = in2(10,:);
t2 = f11.*f12;
t3 = f11.^2;
t4 = f12.^2;
t5 = -dpl3;
t6 = -pl3;
t7 = f12.*t2;
t8 = f11.*t2;
t10 = -t4;
t11 = dXd3+t5;
t12 = Xd3+t6;
t13 = -t7;
t14 = f11+t10;
t15 = t14.^2;
t16 = f12.*t14;
t17 = t2.*t14;
t19 = t2+t16;
t22 = t8+t17;
t25 = -f12.*(t7-t15);
t21 = f11.*t19;
t24 = f12.*t22;
t27 = t21+t25;
V1 = [f11.*t12+f12.*t11,-t2.*t12+t11.*t14,-t12.*(t3+t13)-t11.*t19,-t11.*(f11.*t14-f12.*t19)+t12.*(t8+f12.*(t3+t13)),t11.*t27-t12.*(t24-f11.*(t3+t13)),-t12.*(f11.*t22-f12.*(t24-f11.*(t3+t13)))-t11.*(f12.*t27+f11.*(t7-t15))];
end


function Vd1 = Vfd_SuspendedLoadxyDst(obj,dt,in3,in4,in5)
%Vfd_SuspendedLoadxyDst
%    Vd1 = Vfd_SuspendedLoadxyDst(OBJ,DT,IN3,IN4,IN5)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:01:00

Xd3 = in4(:,3);
dXd3 = in4(:,7);
dpl3 = in3(13,:);
f11 = in5(:,1);
f12 = in5(:,2);
pl3 = in3(10,:);
t2 = dt.*f12;
t3 = dt.^2;
t4 = -dpl3;
t5 = -pl3;
t6 = dXd3+t4;
t7 = Xd3+t5;
t8 = t2-1.0;
t9 = (f11.*t3)./2.0;
t10 = (dt.*t2)./2.0;
t11 = t8.^2;
t12 = -t10;
t13 = dt.*f11.*t8;
t15 = t9-1.0;
t14 = dt+t12;
t16 = t15.^2;
t17 = dt.*f11.*t15;
t18 = dt.*f11.*t14;
t20 = t8.*t14;
t21 = t14.*t15;
t22 = t13+t17;
t19 = -t18;
t27 = t20+t21;
t23 = t11+t19;
t25 = t16+t19;
t30 = t22.*t27;
t24 = t23.^2;
t26 = t25.^2;
t28 = t22.*t23;
t29 = t22.*t25;
t31 = t23.*t27;
t32 = -t30;
t33 = t25.*t27;
t34 = t24+t32;
t35 = t26+t32;
t36 = t28+t29;
t37 = t31+t33;
Vd1 = [f11.*t7+f12.*t6,-t7.*(f11.*t2+f11.*t15)-t6.*(f12.*t8-f11.*t14),t7.*(f12.*t22+f11.*t25)+t6.*(f12.*t23-f11.*t27),-t7.*(f12.*(t8.*t22+dt.*f11.*t25)-f11.*(t14.*t22-t15.*t25))-t6.*(f12.*(t8.*t23-dt.*f11.*t27)-f11.*(t14.*t23+t15.*t27)),t6.*(f12.*t34-f11.*t37)+t7.*(f11.*t35+f12.*t36),-t6.*(f12.*(t8.*t34-dt.*f11.*t37)-f11.*(t14.*t34+t15.*t37))-t7.*(f12.*(t8.*t36+dt.*f11.*t35)-f11.*(t14.*t36-t15.*t35))];
end


function cV2 = Vs_SuspendedLoadxyDst(obj,in2,in3,in4,in5,in6,in7,in8)
%Vs_SuspendedLoadxyDst
%    cV2 = Vs_SuspendedLoadxyDst(OBJ,IN2,IN3,IN4,IN5,IN6,IN7,IN8)

%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 02:01:02

V1 = in4(:,1);
Xd1 = in3(:,1);
Xd2 = in3(:,2);
Xd4 = in3(:,4);
cableL = in5(:,7);
d2V1 = in4(:,3);
d3V1 = in4(:,4);
d2Xd1 = in3(:,9);
d2Xd2 = in3(:,10);
d2Xd3 = in3(:,11);
d3Xd1 = in3(:,13);
d3Xd2 = in3(:,14);
d3Xd3 = in3(:,15);
d4Xd1 = in3(:,17);
d4Xd2 = in3(:,18);
d4Xd3 = in3(:,19);
d5Xd1 = in3(:,21);
d5Xd2 = in3(:,22);
d5Xd3 = in3(:,23);
dV1 = in4(:,2);
dXd1 = in3(:,5);
dXd2 = in3(:,6);
dXd4 = in3(:,8);
dpl1 = in2(11,:);
dpl2 = in2(12,:);
dstx = in5(:,8);
dsty = in5(:,9);
f21 = in6(:,1);
f22 = in6(:,2);
f23 = in6(:,3);
f24 = in6(:,4);
f25 = in6(:,5);
f26 = in6(:,6);
f31 = in7(:,1);
f32 = in7(:,2);
f33 = in7(:,3);
f34 = in7(:,4);
f35 = in7(:,5);
f36 = in7(:,6);
f41 = in8(:,1);
f42 = in8(:,2);
gravity = in5(:,5);
m = in5(:,1);
mL = in5(:,6);
o1 = in2(5,:);
o2 = in2(6,:);
o3 = in2(7,:);
ol1 = in2(17,:);
ol2 = in2(18,:);
ol3 = in2(19,:);
pT1 = in2(14,:);
pT2 = in2(15,:);
pT3 = in2(16,:);
pl1 = in2(8,:);
pl2 = in2(9,:);
q0 = in2(1,:);
q1 = in2(2,:);
q2 = in2(3,:);
q3 = in2(4,:);
t2 = V1.*pT1;
t3 = V1.*pT2;
t4 = d2V1+d4Xd3;
t5 = d3Xd3+dV1;
t6 = d2V1.*pT1;
t7 = d2V1.*pT2;
t8 = d2Xd3.*pT1;
t9 = d2Xd3.*pT2;
t10 = d3Xd3.*pT1;
t11 = d3Xd3.*pT2;
t12 = d4Xd3.*pT1;
t13 = d4Xd3.*pT2;
t14 = dV1.*pT1;
t15 = dV1.*pT2;
t16 = dstx.*pT3;
t17 = dsty.*pT3;
t18 = gravity.*pT1;
t19 = gravity.*pT2;
t20 = m+mL;
t21 = ol1.*pT2;
t22 = ol2.*pT1;
t23 = ol1.*pT3;
t24 = ol3.*pT1;
t25 = ol2.*pT3;
t26 = ol3.*pT2;
t27 = q0.^2;
t28 = q1.^2;
t29 = q2.^2;
t30 = q3.^2;
t31 = pT1.*q0.*2.0;
t32 = pT1.*q1.*2.0;
t33 = pT2.*q0.*2.0;
t34 = pT1.*q2.*2.0;
t35 = pT2.*q1.*2.0;
t36 = pT3.*q0.*2.0;
t37 = pT1.*q3.*2.0;
t38 = pT2.*q2.*2.0;
t39 = pT3.*q1.*2.0;
t40 = pT2.*q3.*2.0;
t41 = pT3.*q2.*2.0;
t42 = pT3.*q3.*2.0;
t43 = q0.*q1.*2.0;
t44 = q0.*q2.*2.0;
t45 = q0.*q3.*2.0;
t46 = q1.*q2.*2.0;
t47 = q1.*q3.*2.0;
t48 = q2.*q3.*2.0;
t49 = V1+d2Xd3+gravity;
t50 = 1.0./cableL;
t51 = 1.0./m;
t52 = 1.0./pT3;
t76 = (o1.*q0)./2.0;
t77 = (o1.*q1)./2.0;
t78 = (o2.*q0)./2.0;
t79 = (o1.*q2)./2.0;
t80 = (o2.*q1)./2.0;
t81 = (o3.*q0)./2.0;
t82 = (o1.*q3)./2.0;
t83 = (o2.*q2)./2.0;
t84 = (o3.*q1)./2.0;
t85 = (o2.*q3)./2.0;
t86 = (o3.*q2)./2.0;
t87 = (o3.*q3)./2.0;
t91 = pT2.*q0.*q1.*-2.0;
t53 = t52.^2;
t54 = t52.^3;
t56 = -t22;
t57 = -t24;
t58 = -t26;
t59 = -t35;
t60 = -t36;
t61 = -t37;
t62 = -t39;
t63 = -t41;
t64 = -t48;
t65 = pT3.*t27;
t66 = pT3.*t28;
t67 = pT3.*t29;
t68 = pT3.*t30;
t69 = q2.*t31;
t71 = q3.*t32;
t72 = q3.*t38;
t73 = -t28;
t74 = -t29;
t75 = -t30;
t88 = dstx.*t52;
t89 = dsty.*t52;
t90 = 1.0./t20;
t92 = -t79;
t93 = -t84;
t94 = -t85;
t99 = t6+t12;
t100 = t7+t13;
t101 = t10+t14;
t102 = t11+t15;
t103 = t4.*t52;
t104 = t5.*t52;
t116 = t31+t40;
t117 = t32+t38;
t118 = t33+t39;
t119 = t34+t36;
t120 = t32+t42;
t121 = t38+t42;
t122 = t44+t47;
t123 = t45+t46;
t124 = ol1.*t49.*t52;
t125 = ol2.*t49.*t52;
t126 = ol3.*t49.*t52;
t167 = t2+t8+t16+t18;
t168 = t3+t9+t17+t19;
t193 = t77+t83+t87;
t55 = t53.^2;
t95 = dstx.*t53.*2.0;
t96 = dsty.*t53.*2.0;
t97 = -t66;
t98 = -t67;
t105 = t5.*t53;
t106 = -t88;
t107 = -t89;
t110 = ol1.*t104;
t111 = ol2.*t104;
t112 = ol3.*t104;
t113 = t21+t56;
t114 = t23+t57;
t115 = t25+t58;
t127 = ol3.*t49.*t53;
t128 = pT1.*t49.*t53;
t129 = pT2.*t49.*t53;
t130 = -t103;
t131 = -t104;
t133 = t31+t63;
t134 = t33+t61;
t135 = t34+t59;
t136 = t35+t60;
t137 = t37+t62;
t138 = t40+t63;
t139 = t43+t64;
t143 = t123.^2;
t144 = pT2.*t122;
t145 = pT3.*t122;
t162 = t53.*t99;
t163 = t53.*t100;
t164 = t53.*t101;
t165 = t53.*t102;
t166 = t42+t117;
t178 = t59+t119;
t179 = t61+t118;
t180 = t63+t116;
t186 = t53.*t167;
t187 = t53.*t168;
t196 = t54.*t167.*2.0;
t197 = t54.*t168.*2.0;
t198 = t27+t30+t73+t74;
t199 = t27+t28+t74+t75;
t201 = t80+t81+t92;
t202 = t78+t82+t93;
t203 = t76+t86+t94;
t132 = -t105;
t140 = t113.^2;
t141 = t114.^2;
t142 = t115.^2;
t148 = ol1.*t113.*2.0;
t149 = ol2.*t113.*2.0;
t150 = ol1.*t114.*2.0;
t151 = ol3.*t114.*2.0;
t152 = ol2.*t115.*2.0;
t153 = ol3.*t115.*2.0;
t154 = pT1.*t113.*2.0;
t155 = pT2.*t113.*2.0;
t156 = pT1.*t114.*2.0;
t157 = pT3.*t114.*2.0;
t158 = pT2.*t115.*2.0;
t159 = pT3.*t115.*2.0;
t160 = pT1.*t139;
t161 = pT3.*t139;
t169 = ol1.*t164;
t170 = ol2.*t164;
t171 = ol1.*t165;
t172 = ol2.*t165;
t173 = pT1.*t164;
t174 = pT2.*t165;
t182 = -t165;
t183 = t105.*t113;
t188 = t49.*t53.*t113;
t189 = t49.*t52.*t114;
t190 = t49.*t53.*t114;
t191 = t49.*t52.*t115;
t192 = t49.*t53.*t115;
t200 = t49.*t54.*t113.*2.0;
t208 = pT1.*t198;
t209 = pT2.*t198;
t210 = t199.^2;
t211 = 1.0./t199;
t213 = t54.*t101.*t113.*2.0;
t214 = t54.*t102.*t113.*2.0;
t224 = t106+t186;
t225 = t107+t187;
t228 = -ol1.*(t88-t186);
t231 = -ol2.*(t89-t187);
t232 = -pT1.*(t88-t186);
t233 = -pT2.*(t89-t187);
t234 = -ol1.*(t95-t196);
t237 = -ol2.*(t96-t197);
t249 = -t113.*(t96-t197);
t256 = t65+t68+t69+t71+t72+t91+t97+t98;
t175 = -t153;
t176 = -t159;
t194 = t113.*t132;
t195 = t114.*t132;
t204 = -t188;
t205 = -t200;
t206 = -t191;
t212 = 1.0./t210;
t216 = -t214;
t217 = t144+t160;
t218 = t149+t151;
t219 = t150+t152;
t220 = t155+t157;
t221 = t156+t158;
t238 = t143+t210;
t239 = t49+t232;
t240 = t49+t233;
t241 = t140+t141+t142;
t242 = t161+t209;
t246 = t128+t224;
t247 = t129+t225;
t250 = t126+t228;
t251 = t126+t231;
t252 = t127+t234;
t253 = t127+t237;
t258 = 1.0./t256;
t222 = t148+t175;
t223 = t154+t176;
t244 = cableL.*m.*pT3.*t90.*t219;
t245 = 1.0./t238;
t254 = cableL.*m.*t90.*t241;
t259 = t258.^2;
t255 = pT3.*t254;
t264 = t244+t254;
t257 = t49+t255;
t267 = t20.*t49.*t50.*t51.*t53.*t217.*t257.*t258;
et1 = t111-t162+t213+ol1.*t250+t115.*t132-t114.*t252-ol2.*(t131+t188+ol2.*(t88-t186))+t115.*(t132+t200+ol2.*(t95-t196))+t113.*(t54.*t101.*2.0+t113.*(dstx.*t54.*6.0-t55.*t167.*6.0)-ol2.*t49.*t53.*2.0+t49.*t54.*t115.*2.0)-t20.*t50.*t51.*t129.*t217.*t258.*t264+t20.*t50.*t51.*t53.*t239.*t257.*t258.*(t145-t208)-t20.*t50.*t51.*t52.*t239.*t258.*t264.*(t145-t208)-t20.*t50.*t51.*t52.*t122.*t239.*t257.*t258+t20.*t50.*t51.*t129.*t198.*t217.*t257.*t259+pT2.*t20.*t49.*t50.*t51.*t54.*t217.*t257.*t258.*2.0-pT2.*t20.*t50.*t51.*t52.*t139.*t257.*t258.*(t88-t186)+pT2.*t20.*t50.*t51.*t53.*t242.*t257.*t258.*(t88-t186)-pT2.*t20.*t50.*t51.*t52.*t242.*t258.*t264.*(t88-t186);
et2 = pT2.*t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t95-t196)+t20.*t50.*t51.*t52.*t209.*t242.*t257.*t259.*(t88-t186)+t20.*t50.*t51.*t52.*t198.*t239.*t257.*t259.*(t145-t208)-pT1.*t20.*t50.*t51.*t52.*t257.*t258.*(t95-t196).*(t145-t208);
et3 = -d5Xd1+t114.*(t112+t169)-t193.*(-t20.*t50.*t51.*t117.*t129.*t257.*t258+t20.*t50.*t51.*t52.*t133.*t239.*t257.*t258+t20.*t50.*t51.*t129.*t178.*t217.*t257.*t259-pT2.*t20.*t50.*t51.*t52.*t118.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t52.*t178.*t239.*t257.*t259.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t178.*t242.*t257.*t259.*(t88-t186))+t201.*(t20.*t50.*t51.*t129.*t135.*t257.*t258+t20.*t50.*t51.*t52.*t137.*t239.*t257.*t258+t20.*t50.*t51.*t129.*t166.*t217.*t257.*t259-pT2.*t20.*t50.*t51.*t52.*t138.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t52.*t166.*t239.*t257.*t259.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t166.*t242.*t257.*t259.*(t88-t186));
et4 = -t203.*(t20.*t50.*t51.*t116.*t129.*t257.*t258+t20.*t50.*t51.*t52.*t120.*t239.*t257.*t258+t20.*t50.*t51.*t129.*t179.*t217.*t257.*t259-pT2.*t20.*t50.*t51.*t52.*t136.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t52.*t179.*t239.*t257.*t259.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t179.*t242.*t257.*t259.*(t88-t186))+t202.*(-t20.*t50.*t51.*t129.*t134.*t257.*t258-t20.*t50.*t51.*t52.*t119.*t239.*t257.*t258+t20.*t50.*t51.*t129.*t180.*t217.*t257.*t259+pT2.*t20.*t50.*t51.*t52.*t121.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t52.*t180.*t239.*t257.*t259.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t180.*t242.*t257.*t259.*(t88-t186))+t113.*(t111-t162+t213+t115.*t132)+t103.*t115-t113.*t162;
et5 = t115.*(t103+t170+t194+ol1.*t190-ol3.*t250+ol2.*(-t125+t164+t192+t113.*(t95-t196))+t113.*(t132+t200+ol2.*(t95-t196))+t49.*t53.*t152+t218.*t239.*t258.*(t145-t208)+pT2.*t218.*t242.*t258.*(t88-t186)+pT2.*t49.*t52.*t217.*t218.*t258-t20.*t50.*t51.*t129.*t139.*t257.*t258-t20.*t50.*t51.*t52.*t246.*t257.*t258.*(t145-t208)+t20.*t50.*t51.*t122.*t129.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t198.*t239.*t257.*t258+pT2.*t20.*t49.*t50.*t51.*t54.*t242.*t257.*t258+t20.*t50.*t51.*t52.*t144.*t242.*t257.*t259.*(t88-t186)+t20.*t50.*t51.*t52.*t122.*t239.*t257.*t259.*(t145-t208))+t113.*(et1+et2)+t115.*(t103+t170+t194)+t52.*(d3V1.*pT1+d5Xd3.*pT1);
et6 = t114.*(t112+t169+t267+ol1.*t192-t113.*t252+ol1.*(-t125+t164+t192+t113.*(t95-t196))-ol3.*(t131+t188+ol2.*(t88-t186))+t222.*t239.*t258.*(t145-t208)+pT2.*t222.*t242.*t258.*(t88-t186)+pT2.*t49.*t52.*t217.*t222.*t258+t20.*t50.*t51.*t122.*t129.*t257.*t258+t20.*t50.*t51.*t52.*t209.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t88-t186)+t20.*t50.*t51.*t129.*t139.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t139.*t239.*t257.*t259.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t139.*t242.*t257.*t259.*(t88-t186))+t20.*t50.*t51.*t131.*t239.*t258.*(t145-t208);
et7 = t20.*t50.*t51.*t52.*t217.*t257.*t258.*(t189+pT2.*t131-pT1.*t250+t113.*t129+pT2.*(t131+t188+ol2.*(t88-t186))+t221.*t239.*t258.*(t145-t208)+pT2.*t221.*t242.*t258.*(t88-t186)+pT2.*t49.*t52.*t217.*t221.*t258)-t20.*t50.*t51.*t52.*t257.*t258.*(t5+t173).*(t145-t208)+pT2.*t20.*t50.*t51.*t131.*t242.*t258.*(t88-t186)-t20.*t50.*t51.*t52.*t257.*t258.*(t145-t208).*(t5+t173+t115.*t246+pT1.*(-t125+t164+t192+t113.*(t95-t196))-pT3.*(t131+t188+ol2.*(t88-t186))+pT1.*t113.*(t95-t196)+t223.*t239.*t258.*(t145-t208)+pT2.*t223.*t242.*t258.*(t88-t186)+pT2.*t49.*t52.*t217.*t223.*t258);
et8 = t20.*t50.*t51.*t52.*t242.*t257.*t258.*(pT2.*t164-pT3.*t250+t115.*t129+pT2.*(-t125+t164+t192+t113.*(t95-t196))+t114.*(t88-t186)+pT2.*t113.*(t95-t196)+t220.*t239.*t258.*(t145-t208)+pT2.*t220.*t242.*t258.*(t88-t186)+pT2.*t49.*t52.*t217.*t220.*t258)+pT2.*t20.*t49.*t50.*t51.*t132.*t217.*t258+pT2.*t20.*t50.*t51.*t132.*t217.*t257.*t258+pT2.*t20.*t50.*t51.*t54.*t101.*t242.*t257.*t258;
et9 = t110+t163+t195+t216-ol2.*t251+t115.*t253+ol1.*(t104+t204+ol1.*(t89-t187))-t114.*(t105+t205+ol1.*(t96-t197))-t113.*(t54.*t102.*2.0+t113.*(dsty.*t54.*6.0-t55.*t168.*6.0)+ol1.*t49.*t53.*2.0-t49.*t54.*t114.*2.0)-t20.*t50.*t51.*t128.*t217.*t258.*t264-t20.*t50.*t51.*t52.*t139.*t240.*t257.*t258+t20.*t50.*t51.*t53.*t240.*t242.*t257.*t258-t20.*t50.*t51.*t52.*t240.*t242.*t258.*t264+t20.*t50.*t51.*t128.*t198.*t217.*t257.*t259+pT1.*t20.*t49.*t50.*t51.*t54.*t217.*t257.*t258.*2.0+t20.*t50.*t51.*t52.*t198.*t240.*t242.*t257.*t259-pT1.*t20.*t50.*t51.*t52.*t122.*t257.*t258.*(t89-t187)-pT2.*t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t96-t197)+pT1.*t20.*t50.*t51.*t53.*t257.*t258.*(t89-t187).*(t145-t208);
et10 = -pT1.*t20.*t50.*t51.*t52.*t258.*t264.*(t89-t187).*(t145-t208)+pT1.*t20.*t50.*t51.*t52.*t257.*t258.*(t96-t197).*(t145-t208)+t20.*t50.*t51.*t52.*t208.*t257.*t259.*(t89-t187).*(t145-t208);
et11 = -d5Xd2-t113.*(t110+t163+t195+t216)+t115.*(t112+t172)+t193.*(-t20.*t50.*t51.*t117.*t128.*t257.*t258-t20.*t50.*t51.*t52.*t118.*t240.*t257.*t258+t20.*t50.*t51.*t128.*t178.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t178.*t240.*t242.*t257.*t259+pT1.*t20.*t50.*t51.*t52.*t133.*t257.*t258.*(t89-t187)+pT1.*t20.*t50.*t51.*t52.*t178.*t257.*t259.*(t89-t187).*(t145-t208))-t201.*(t20.*t50.*t51.*t128.*t135.*t257.*t258-t20.*t50.*t51.*t52.*t138.*t240.*t257.*t258+t20.*t50.*t51.*t128.*t166.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t166.*t240.*t242.*t257.*t259+pT1.*t20.*t50.*t51.*t52.*t137.*t257.*t258.*(t89-t187)+pT1.*t20.*t50.*t51.*t52.*t166.*t257.*t259.*(t89-t187).*(t145-t208));
et12 = t203.*(t20.*t50.*t51.*t116.*t128.*t257.*t258-t20.*t50.*t51.*t52.*t136.*t240.*t257.*t258+t20.*t50.*t51.*t128.*t179.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t179.*t240.*t242.*t257.*t259+pT1.*t20.*t50.*t51.*t52.*t120.*t257.*t258.*(t89-t187)+pT1.*t20.*t50.*t51.*t52.*t179.*t257.*t259.*(t89-t187).*(t145-t208))-t202.*(-t20.*t50.*t51.*t128.*t134.*t257.*t258+t20.*t50.*t51.*t52.*t121.*t240.*t257.*t258+t20.*t50.*t51.*t128.*t180.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t180.*t240.*t242.*t257.*t259-pT1.*t20.*t50.*t51.*t52.*t119.*t257.*t258.*(t89-t187)+pT1.*t20.*t50.*t51.*t52.*t180.*t257.*t259.*(t89-t187).*(t145-t208))+t114.*t130-t113.*t163;
et13 = -t115.*(-t112-t172-t267+ol2.*t190+t113.*t253-ol2.*(t124+t165-t190+t113.*(t96-t197))-ol3.*(t104+t204+ol1.*(t89-t187))+t218.*t240.*t242.*t258+pT1.*t218.*t258.*(t89-t187).*(t145-t208)+pT1.*t49.*t52.*t217.*t218.*t258-t20.*t50.*t51.*t128.*t139.*t257.*t258+t20.*t50.*t51.*t52.*t208.*t257.*t258.*(t89-t187)-t20.*t50.*t51.*t52.*t257.*t258.*(t89-t187).*(t145-t208)+t20.*t50.*t51.*t122.*t128.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t122.*t240.*t242.*t257.*t259+pT1.*t20.*t50.*t51.*t52.*t122.*t257.*t259.*(t89-t187).*(t145-t208))-t113.*(et9+et10)+t114.*(t130+t171+t183)+t52.*(d3V1.*pT2+d5Xd3.*pT2);
et14 = -t114.*(t103-t171+t194+ol2.*t192-ol3.*t251-ol1.*(t124+t165-t190+t113.*(t96-t197))-t113.*(t105+t205+ol1.*(t96-t197))+t49.*t53.*t150+t222.*t240.*t242.*t258+pT1.*t222.*t258.*(t89-t187).*(t145-t208)+pT1.*t49.*t52.*t217.*t222.*t258+t20.*t50.*t51.*t122.*t128.*t257.*t258+t20.*t50.*t51.*t128.*t139.*t217.*t257.*t259+t20.*t50.*t51.*t52.*t198.*t240.*t257.*t258+t20.*t50.*t51.*t52.*t242.*t247.*t257.*t258+t20.*t50.*t51.*t52.*t139.*t240.*t242.*t257.*t259-pT1.*t20.*t49.*t50.*t51.*t54.*t257.*t258.*(t145-t208)+t20.*t50.*t51.*t52.*t160.*t257.*t259.*(t89-t187).*(t145-t208))+t20.*t50.*t51.*t104.*t240.*t242.*t258;
et15 = -t20.*t50.*t51.*t52.*t217.*t257.*t258.*(t206+pT1.*t131+pT2.*t251+t113.*t128-pT1.*(t104+t204+ol1.*(t89-t187))+t221.*t240.*t242.*t258+pT1.*t221.*t258.*(t89-t187).*(t145-t208)+pT1.*t49.*t52.*t217.*t221.*t258)+t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t5+t174-t114.*t247+pT2.*(t124+t165-t190+t113.*(t96-t197))+pT3.*(t104+t204+ol1.*(t89-t187))+pT2.*t113.*(t96-t197)-t220.*t240.*t242.*t258-pT1.*t220.*t258.*(t89-t187).*(t145-t208)-pT1.*t49.*t52.*t217.*t220.*t258);
et16 = t20.*t50.*t51.*t52.*t257.*t258.*(t145-t208).*(pT1.*t182+pT1.*t249-pT3.*t251+t114.*t128-pT1.*(t124+t165-t190+t113.*(t96-t197))+t115.*(t89-t187)+t223.*t240.*t242.*t258+pT1.*t223.*t258.*(t89-t187).*(t145-t208)+pT1.*t49.*t52.*t217.*t223.*t258)+pT1.*t20.*t50.*t51.*t104.*t258.*(t89-t187).*(t145-t208)+t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t5+t174)+pT1.*t20.*t49.*t50.*t51.*t105.*t217.*t258+pT1.*t20.*t50.*t51.*t105.*t217.*t257.*t258-pT1.*t20.*t50.*t51.*t54.*t102.*t257.*t258.*(t145-t208);
mt1 = [f25.*(d4Xd1-t52.*t99+t115.*t131+t113.*t164-t114.*t250+t113.*(-t125+t164+t192+t113.*(t95-t196))+t115.*(t131+t188+ol2.*(t88-t186))+t20.*t50.*t51.*t129.*t217.*t257.*t258+t20.*t50.*t51.*t52.*t239.*t257.*t258.*(t145-t208)+pT2.*t20.*t50.*t51.*t52.*t242.*t257.*t258.*(t88-t186))-f26.*(et3+et4+et5+et6+et7+et8)-f24.*(-d3Xd1+t191+t52.*t101+t113.*(t88-t186))+f22.*(dXd1-dpl1)+f21.*(Xd1-pl1)+f23.*(d2Xd1-t52.*t167)];
mt2 = [f35.*(d4Xd2-t52.*t100+t104.*t114+t113.*t165-t115.*t251+t113.*(t124+t165-t190+t113.*(t96-t197))+t114.*(t104+t204+ol1.*(t89-t187))-t20.*t50.*t51.*t128.*t217.*t257.*t258-t20.*t50.*t51.*t52.*t240.*t242.*t257.*t258-pT1.*t20.*t50.*t51.*t52.*t257.*t258.*(t89-t187).*(t145-t208))+f32.*(dXd2-dpl2)+f31.*(Xd2-pl2)-f36.*(et11+et12+et13+et14+et15+et16)+f34.*(d3Xd2+t189-t52.*t102-t113.*(t89-t187))+f33.*(d2Xd2-t52.*t168)];
mt3 = [-f42.*(-dXd4-t193.*t210.*t245.*(q3.*t211.*2.0-q0.*t123.*t212.*2.0)+t201.*t210.*t245.*(q0.*t211.*2.0+q3.*t123.*t212.*2.0)+t202.*t210.*t245.*(q1.*t211.*2.0+q2.*t123.*t212.*2.0)+t203.*t210.*t245.*(q2.*t211.*2.0-q1.*t123.*t212.*2.0))+f41.*(Xd4-atan2(q0.*q3.*2.0+q1.*q2.*2.0,t199))];
cV2 = [mt1,mt2,mt3];
end


function dx = with_load_model_euler_for_HL(in1,in2,in3)
%with_load_model_euler_for_HL
%    DX = with_load_model_euler_for_HL(IN1,IN2,IN3)
% Input order:
% in1 (state) = ["", "", "", "roll", "pitch", "yaw", "dp1", "dp2", "dp3", "o1", "o2", "o3", "", "", "", "dpl1", "dpl2", "dpl3", "pT1", "pT2", "pT3", "ol1", "ol2", "ol3"];
% in2 (input) = ["u1", "u2", "u3", "u4"];
% in3 (parameter) = ["mass", "", "", "", "", "jx", "jy", "jz", "gravity", "", "", "", "", "", "", "", "", "", "", "loadmass", "cableL"];
%    This function was generated by the Symbolic Math Toolbox version 24.2.
%    2025/03/15 01:36:11

cableL = in3(:,21);
dp1 = in1(7,:);
dp2 = in1(8,:);
dp3 = in1(9,:);
dpl1 = in1(16,:);
dpl2 = in1(17,:);
dpl3 = in1(18,:);
gravity = in3(:,9);
jx = in3(:,6);
jy = in3(:,7);
jz = in3(:,8);
m = in3(:,1);
mL = in3(:,20);
o1 = in1(10,:);
o2 = in1(11,:);
o3 = in1(12,:);
ol1 = in1(22,:);
ol2 = in1(23,:);
ol3 = in1(24,:);
pT1 = in1(19,:);
pT2 = in1(20,:);
pT3 = in1(21,:);
pitch = in1(5,:);
roll = in1(4,:);
u1 = in2(1,:);
u2 = in2(2,:);
u3 = in2(3,:);
u4 = in2(4,:);
yaw = in1(6,:);
t2 = cos(pitch);
t3 = cos(roll);
t4 = sin(pitch);
t5 = sin(roll);
t6 = m+mL;
t7 = ol1.*pT2;
t8 = ol2.*pT1;
t9 = ol1.*pT3;
t10 = ol3.*pT1;
t11 = ol2.*pT3;
t12 = ol3.*pT2;
t13 = 1.0./cableL;
t14 = -gravity;
t15 = 1.0./jx;
t16 = 1.0./jy;
t17 = 1.0./jz;
t18 = 1.0./m;
t23 = pitch./2.0;
t24 = roll./2.0;
t25 = yaw./2.0;
t19 = 1.0./t2;
t20 = -t8;
t21 = -t10;
t22 = -t12;
t26 = cos(t23);
t27 = cos(t24);
t28 = cos(t25);
t29 = sin(t23);
t30 = sin(t24);
t31 = sin(t25);
t32 = 1.0./t6;
t33 = t7+t20;
t34 = t9+t21;
t35 = t11+t22;
t39 = t26.*t27.*t28;
t40 = t26.*t27.*t31;
t41 = t26.*t28.*t30;
t42 = t27.*t28.*t29;
t43 = t26.*t30.*t31;
t44 = t27.*t29.*t31;
t45 = t28.*t29.*t30;
t46 = t29.*t30.*t31;
t36 = t33.^2;
t37 = t34.^2;
t38 = t35.^2;
t47 = -t44;
t48 = -t45;
t52 = t39+t46;
t53 = t42+t43;
t49 = t36+t37+t38;
t54 = t40+t48;
t55 = t41+t47;
t56 = t52.^2;
t57 = t53.^2;
t62 = t52.*t53.*2.0;
t50 = cableL.*m.*t49;
t58 = t54.^2;
t59 = t55.^2;
t60 = -t57;
t63 = t52.*t55.*2.0;
t64 = t53.*t54.*2.0;
t66 = t54.*t55.*2.0;
t61 = -t59;
t65 = -t64;
t67 = t62+t66;
t68 = t63+t65;
t69 = pT1.*t67.*u1;
t70 = pT2.*t67.*u1;
t71 = pT3.*t67.*u1;
t77 = t56+t58+t60+t61;
t72 = pT1.*t68.*u1;
t73 = pT2.*t68.*u1;
t74 = pT3.*t68.*u1;
t78 = pT1.*t77.*u1;
t79 = pT2.*t77.*u1;
t80 = pT3.*t77.*u1;
t81 = t70+t72;
t82 = t74+t79;
t85 = -pT1.*t32.*(t50-t69+t73-t80);
t86 = -pT2.*t32.*(t50-t69+t73-t80);
t87 = -pT3.*t32.*(t50-t69+t73-t80);
mt1 = [dp1;dp2;dp3;t19.*(o1.*t2+o3.*t3.*t4+o2.*t4.*t5);o2.*t3-o3.*t5;t19.*(o3.*t3+o2.*t5);t85-cableL.*(ol2.*t33+ol3.*t34-pT2.*t13.*t18.*t81-pT3.*t13.*t18.*(t71-t78));t86-cableL.*(-ol1.*t33+ol3.*t35+pT1.*t13.*t18.*t81+pT3.*t13.*t18.*t82);t14+t87+cableL.*(ol1.*t34+ol2.*t35+pT2.*t13.*t18.*t82-pT1.*t13.*t18.*(t71-t78));t15.*u2+t15.*(jy.*o2.*o3-jz.*o2.*o3);t16.*u3-t16.*(jx.*o1.*o3-jz.*o1.*o3);t17.*u4+t17.*(jx.*o1.*o2-jy.*o1.*o2);dpl1;dpl2;dpl3;t85;t86;t14+t87;t35;-t9+t10;t33;-t13.*t18.*t82];
mt2 = [-t13.*t18.*(t71-t78);t13.*t18.*t81];
dx = [mt1;mt2];
end

function G=prepareObs28(p)
% Fixed scalar exponential extrema, independent of world/reference.
G.edges=[0 .25 .5 1 1.5 2 3 4 6 8 Inf];G.lo=zeros(5,10);G.hi=G.lo;
exponents=[0 1;1 1;0 2;1 2;2 2];
for j=1:5
 k=exponents(j,1);r=exponents(j,2);peak=k/r;
 for i=1:10
  l=G.edges(i);h=G.edges(i+1);v=l^k*exp(-r*l);if isfinite(h),v=[v,h^k*exp(-r*h)];else,v=[v,0];end
  if peak>=l&&peak<=h,v=[v,peak^k*exp(-r*peak)];end
  G.lo(j,i)=min(v);G.hi(j,i)=max(v);
 end
end
G.kmax=sqrt(min(p.tauMax)/(max(p.J)*deg2rad(p.bodyDeg)));G.tauBudget=.95*min(p.tauMax);
end

function [B,valid,P,seed,meta]=obsCertificate28(x,C,obs,geo)
% Sufficient per-object FIXED separating-plane CT existence certificate.
% One analytic attitude maneuver and constant thrust for ALL THREE parts,
% chosen from CURRENT state, NOT a future applied input. Distinct objects
% may have different witnesses: multi-object intersection is not proved
% viable. Recomputed planes/gains need not be SD invariant. No rollout.
p=C.p;N=3*numel(obs);if any(~isfinite(x)),guard29('invalid',x,[]);B=-ones(N,1);valid=false;P=[];seed=[];meta=nan(N,6);return;end;M=p.m+p.ml;k=p.m*p.L/M;pl=x(13:15);vl=x(16:18);q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));w=x(10:12);pg=pl-k*q;vg=vl-k*qd;
B=zeros(N,1);P=struct('n',zeros(3,N),'offset',zeros(N,1),'d',zeros(N,1),'base',zeros(N,1),'inflate',ones(N,1),'h',zeros(N,1),'hd',zeros(N,1));rowOK=true(N,1);seeds=nan(4,N);meta=nan(N,6);seed=[];valid=true;
for j=1:numel(obs)
 % One centerline separation direction and one continuous witness for ALL
 % three parts of this object. Closest centerline point, not shifted payload.
 O=obs(j);s0=min(p.L,max(0,(pl-O.p)'*q));r=pl-s0*q-O.p;nr=norm(r);if nr>1e-12,n=r/nr;else,n=[1;0;0];end
 [A,T,kap,acc,Em,umin,ok]=attitudeWitness28(C,q,qd,R,w,n,n'*vg,nargout>=4);
 for i=1:3
 a=3*(j-1)+i;g=C.parts(i);
 sf=1;clear=p.clear;if geo==2,sf=1+p.clear/(g.amin+O.amin);clear=0;end
 base=g.base(1,1);d=g.d;d0=g.s-k;z=n'*q;dz=n'*qd;rad=sqrt(base+d*z*z);off=d0*z+sf*rad;ob=sf*sqrt(n'*O.Q*n)+clear;pos=n'*(pg-O.p)-ob;vel=n'*vg;h=pos-off;df=d0+sf*d*z/rad;
 P.n(:,a)=n;P.offset(a)=d0;P.d(a)=d;P.base(a)=base;P.inflate(a)=sf;P.h(a)=h;P.hd(a)=vel-df*dz;
 if ~ok||nr<=1e-12,B(a)=min(h,-.1);rowOK(a)=false;continue;end
 ac=T/(p.m*p.L);beta=min(1,max(-1,(M*(p.g*[0;0;1]+A*n)/T)'*n));cu=min(1,max(-1,Em-1));ss=sqrt(max(0,(1-beta^2)*(1-cu^2)));zl=-1;zh=1;if -beta>cu,zl=beta*cu-ss;end;if beta>cu,zh=beta*cu+ss;end;zl=min(z,zl);zh=max(z,zh);
 f=@(v)d0*v+sf*sqrt(base+d*v*v);cap=max(f(zl),f(zh));K=abs(d0)+sf*d/sqrt(base+d);W=sqrt(max(0,2*ac*Em));W0=norm(qd);
 tt=C.O28.edges/kap;bb=h;
 for l=1:numel(acc)
  dt=tt(l+1)-tt(l);aa=acc(l);
  if isinf(dt)
   if aa<0||(aa==0&&vel<0),rowOK(a)=false;bb=min(bb,-.1);break;end
   zmin=pos;if aa>0&&vel<0,zmin=pos-vel^2/(2*aa);end;offU=cap;
  else
   pEnd=pos+vel*dt+.5*aa*dt^2;zmin=min(pos,pEnd);if aa>0,t=min(dt,max(0,-vel/aa));zmin=min(zmin,pos+vel*t+.5*aa*t^2);end
   tr=tt(l+1);delta=min([2,W*tr,W0*tr+.5*ac*tr^2]);offU=min(cap,off+K*delta);pos=pEnd;vel=vel+aa*dt;
  end
  bb=min(bb,zmin-offU);
 end
 if ~isfinite(bb),bb=min(h,-.1);rowOK(a)=false;end;B(a)=bb;seeds(:,a)=umin;meta(a,:)=[h,bb,A,kap,Em,acc(end)];
end,end
valid=all(rowOK);if N>0&&nargout>=4,[~,j]=min(B);if rowOK(j)&&all(isfinite(seeds(:,j))),seed=seeds(:,j);end,end
end

function [A,T,kap,acc,Em,u,ok]=attitudeWitness28(C,q,qd,R,w,n,vn,needSeed)
% Choose target COM acceleration A*n with feasible thrust and terminal tilt.
% R=Rd Exp(hat(xi)); xi(t)=(xi0+(c+k*xi0)t) exp(-k*t).
% Torque bound uses exact extrema of the vector linear polynomial times exp.
p=C.p;M=p.m+p.ml;e=[0;0;1];b=R(:,3);g=p.g;nz=n(3);tn=tand(p.bodyDeg);u=nan(4,1);ok=false;kap=NaN;acc=nan(1,10);Em=NaN;
% Half-gravity cap maintains strictly positive target vertical force. This
% is a witness design choice, not a bound on the actual optimized input.
rad=(p.Tmax/M)^2-g*g*(1-nz*nz);A=NaN;T=NaN;if rad<0,return;end
cap=min(.5*g,sqrt(rad)-g*nz);den=norm(n(1:2))-tn*nz;if den>0,cap=min(cap,g*tn/den);end;if cap<=0,return;end
vs=sqrt(g*p.L);demand=sqrt(max(0,-vn)^2+p.L^2*(qd'*qd+w'*w)+vs^2*((q+e)'*(q+e)+(b-e)'*(b-e)));A=cap*min(1,demand/vs);F=M*(g*e+A*n);T=norm(F);if T<p.Tmin||T>p.Tmax+1e-10||T<=0,return;end;bd=F/T;
ax=cross16(b,bd);sn=norm(ax);cs=b'*bd;theta=atan2(sn,cs);if sn>0,axis=ax/sn;else,axis=R(:,1);end
Rd=rotArc15(axis,theta)*R;xi=-theta*R'*axis;
if any(~isfinite([xi;w;Rd(:)]))||norm(xi)>pi+1e-9,guard29('jac',xi,w);return;end
c=rightJacInv29(xi)*w;if any(~isfinite(c)),guard29('jac',xi,w);return;end
% At k=0 the bound is the quadratic rate term. All selected k are verified.
% Bisection preserves a feasible lower endpoint, no monotonicity assertion.
jm=max(p.J);co=jm-.5*min(p.J);budget=C.O28.tauBudget;if co*(c'*c)>=budget,return;end
hi=C.O28.kmax;if torqueBound28(xi,c,hi,jm,co)<=budget,kap=hi;else
 lo=0;for j=1:12,z=(lo+hi)/2;if torqueBound28(xi,c,z,jm,co)<=budget,lo=z;else,hi=z;end,end;kap=lo;
end
if kap<=0||torqueBound28(xi,c,kap,jm,co)>budget+1e-10,return;end
x1=xi+c/kap;ell=cross16(e,Rd'*n);coef=[-ell'*xi,-ell'*x1,.5*(xi'*xi),xi'*x1,.5*(x1'*x1)];def=max(coef,0)*C.O28.hi+min(coef,0)*C.O28.lo;acc=max(A-(T/M)*def,-g*nz-T/M);
ac=T/(p.m*p.L);E0=max(0,1+bd'*q+(qd'*qd)/(2*ac));Em=(sqrt(E0)+sqrt(ac/2)*(norm(xi)+norm(x1))/kap)^2;
if needSeed,[JJ,DJ]=rightJac28(xi,c);wd=JJ*(-2*kap*c-kap^2*xi)+DJ*c;u=[T;p.J.*wd+cross16(w,p.J.*w)];if any(inputMargin06(u,p)<-1e-9),return;end;end
ok=all(isfinite([acc(:);Em;kap]));
end
function v=torqueBound28(x,c,k,jm,co)
d=c+k*x;W=maxLinExp28(c,-d);Q=maxLinExp28(-k*(c+d),k*d);v=jm*Q+co*W^2;
end
function v=maxLinExp28(a,b)
% max_{s>=0} ||a+b*s|| exp(-s). Squared derivative is quadratic.
aa=a'*a;ab=a'*b;bb=b'*b;v=aa;if bb>0
 B=bb-2*ab;disc=B*B+4*bb*(ab-aa);if disc>=0
  r=sqrt(disc);for s=[(B-r)/(2*bb),(B+r)/(2*bb)],if s>0&&isfinite(s),y=(a+s*b)*exp(-s);v=max(v,y'*y);end,end
 end
end
v=sqrt(max(0,v));
end
function [J,DJ]=rightJac28(x,c)
t=norm(x);X=hat05(x);D=hat05(c);if t<1e-3
 A=.5-t^2/24+t^4/720;B=1/6-t^2/120+t^4/5040;Ad=-t/12+t^3/180;Bd=-t/60+t^3/1260;
else,A=(1-cos(t))/t^2;B=(t-sin(t))/t^3;Ad=(t*sin(t)-2*(1-cos(t)))/t^3;Bd=(t*(1-cos(t))-3*(t-sin(t)))/t^4;end
td=0;if t>0,td=x'*c/t;end;J=eye(3)-A*X+B*X*X;DJ=-Ad*td*X-A*D+Bd*td*X*X+B*(D*X+X*D);
end

function [mn,hf]=obsHold28(x,U,C,P)
% Analytic whole-hold lower bound for a fixed separating plane. Exact-state
% taut model, real ZOH. No integration nodes in the physical bound.
p=C.p;H=C.H;M=p.m+p.ml;q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));b=R(:,3);w=x(10:12);T=U(1,:);tau=U(2:4,:);a=abs(T)/(p.m*p.L);N=size(U,2);n=P.n;nr=size(n,2);if nr==0,mn=zeros(0,N);hf=mn;return;end
W=(sqrt(sum(p.J.*w.^2))+H*sqrt(sum(tau.^2./p.J,1)))/sqrt(min(p.J));Wc=norm(qd)+a*H;Q2=a+Wc.^2;Q3=a.*(W+Wc)+2*Wc.*Q2+Wc.^3;
z=n'*q;zd=n'*qd;rad=sqrt(P.base+P.d.*z.^2);df=P.offset+P.inflate.*P.d.*z./rad;ddf=P.inflate.*P.d.*P.base./rad.^3;
qdd=-(b-q*(q'*b))*(T/(p.m*p.L))-q*(qd'*qd)*ones(1,N);dd=n'*(b*(T/M)-p.g*[0;0;1]*ones(1,N))-df.*(n'*qdd)-ddf.*zd.^2;
K=abs(P.offset)+P.inflate.*P.d./sqrt(P.base+P.d);K2=P.inflate.*P.d./sqrt(P.base);K3=3*P.inflate.*P.d.^2./P.base.^(3/2);
J=repmat(abs(T).*W/M,nr,1)+K*Q3+3*K2*(Wc.*Q2)+K3*(Wc.^3);A=dd-J*H/3;
hf=P.h+P.hd*H+.5*A*H^2;v0=repmat(P.hd,1,N);h0=repmat(P.h,1,N);mask=A>0;t=zeros(size(A));t(mask)=min(H,max(0,-v0(mask)./A(mask)));mask=mask&t>0&t<H;v=h0+v0.*t+.5*A.*t.^2;hf(mask)=min(hf(mask),v(mask));mn=min(h0,hf);
end

function [g,hm]=obstacleRows28(E,S,U,n)
% One physical whole-hold bound + one terminal B per part; 8 actual box rows.
% Endpoint numerical RK4, NOT a validated terminal enclosure.
I=S.idx(:);N=size(U,2);p=E.C.p;m=[U(1,:)-p.Tmin;p.Tmax-U(1,:);p.tauMax-U(2:4,:);p.tauMax+U(2:4,:)];m=m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];
% Out-of-box candidate: only box rows are meaningful. Zero placeholders for
% unevaluated rows cannot make it feasible. Tiny stencil extensions retain
% differentiability at a box face; final gate still uses the original box.
hm=zeros(numel(I),N);hf=hm;endrow=hm;finiteU=all(isfinite(U),1);m(:,~finiteU)=-1e6;good=finiteU&all(m>=-1e-3,1);bad=find(~good);
for j=bad(:).',guard29('box',U(:,j),E.x);end
if any(good)
 jj=find(good);[ma,fa]=obsHold28(E.x,U(:,jj),E.C,E.obsPlanes28);hm(:,jj)=ma;hf(:,jj)=fa;X=stateflow04(repmat(E.x,1,numel(jj)),U(:,jj),E.C.P,E.C.H,n);
 for k=1:numel(jj)
  j=jj(k);if any(~isfinite(X(:,k))),guard29('invalid',X(:,k),U(:,j));endrow(:,j)=-1e3;hm(:,j)=-1e3;hf(:,j)=-1e3;continue;end
  [bb,ok]=obsCertificate28(X(:,k),E.C,E.obs,S.geo);if ~ok,bb=min(bb,-.1);end;endrow(:,j)=(bb-target18(E.obsB28,E.C,28))/.1;
 end
end
g=[hf/.1;m;endrow];assert(all(isfinite(g(:))),'Obstacle rows nonfinite');
end
function [z,ok]=obsSeed28(E,mode,lo,hi)
% Same optimizer and chart. Single CT-witness initial point only, never
% applied as a fallback; rowwise witness need not satisfy other rows.
u=E.obsSeed28;z=[];ok=false;if isempty(u),return;end
try
 switch mode
 case {1,4},z=(u-E.center)./E.scale;
 case 2,z=Bcoord14(E,u);
 case 3,z=Ccoord15(E,u);
 case 5,z=(explicitCoord24(E,u)-E.es)./E.ers;
 case 6,z=(residual06(E.x,u,E.C.p,E.C.H,E.rr,E.C.gain{:})-E.ts)./E.rs;
 end
 ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);
catch,ok=false;end
end

function b=entryB28(E,ids,j)
k=find(ids==j,1);if isempty(k),b=NaN;else,b=min(E.obsB28(3*(k-1)+(1:3)));end
end


function G=prepareSD29(p,H)
% Exact-model SD terminal set. Torque held at -J*w_k/H; proof constants.
jmin=min(p.J);jmax=max(p.J);c=(jmax-jmin)/(2*jmin^(3/2));k=1/H;
% E=||sqrt(J)w||. s(t)<=s0*(1+t/H), contraction rho<=c*(7/3)*H*smax.
sbox=min(p.tauMax./(k*sqrt(p.J)));smax=sbox;if c>0,smax=min(smax,0.5/(c*(7/3)*H));end
rho=c*(7/3)*H*smax;D=(1.5*H/sqrt(jmin))/(1-rho);
G=struct('k',k,'c',c,'smax',smax,'rho',rho,'D',D);
end
function [B,A,h,v,s,u,valid]=terminal29(x,C,O,n,T,geo)
% Fixed n,T remain certificate parameters. Only exact taut model, single
% obstacle, no other physical constraints. Full relative shape support bound.
p=C.p;G=C.SD29;R=rotation03(x(4:6));w=x(10:12);q=x(19:21);qd=cross16(x(22:24),q);M=p.m+p.ml;k=p.m*p.L/M;
s=norm(sqrt(p.J).*w);A=T/M*(n'*R(:,3)-G.D*s)-p.g*n(3);v=n'*(x(16:18)-k*qd);h=inf;
for i=1:3
 g=C.parts(i);sf=1;clear=p.clear;if geo==2,sf=1+p.clear/(g.amin+O.amin);clear=0;end
 cap=abs(g.s-k)+sf*sqrt(g.base(1,1)+g.d);
 h=min(h,n'*(x(13:15)-k*q-O.p)-sf*sqrt(n'*O.Q*n)-clear-cap);
end
if A>0,B=h-min(0,v)^2/(2*A);elseif A==0&&v>=0,B=h;else,B=-Inf;end
u=[T;-G.k*p.J.*w];valid=s<=G.smax&&A>=0&&h>=0&&B>=0&&T>=p.Tmin&&T<=p.Tmax;
end
function [rows,info]=terminalRows29(x,u,C,O,n,Tstar,geo)
% Sufficient exact-model, non-integration sampled input rows for K(n,Tstar).
% Their damping witness is feasible at every x in K. No slack, no RK4.
% Used by standalone SD_TERMINAL test in REV029; P28 unchanged.
p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[~,~,h,v,s,~,~]=terminal29(x,C,O,n,Tstar,geo);R=rotation03(x(4:6));w=x(10:12);y=sqrt(p.J).*w;U=u(2:4)./sqrt(p.J);r=norm(U);
splus=norm(y+H*U)+G.c*H*(s*s+s*r*H+r*r*H^2/3);
delta=(s*H+.5*r*H^2)/sqrt(min(p.J));bLower=max(-1,n'*R(:,3)-delta);
aHold=u(1)/M*bLower-p.g*n(3);a1=Tstar/M*(bLower-G.D*splus)-p.g*n(3);
h1=h+v*H+.5*aHold*H^2;v1=v+aHold*H;hm=quadMin29(h,v,aHold,H);
rows=[G.smax-splus;a1;hm;h1;a1*h1-.5*min(v1,0)^2;inputMargin06(u,p)];
info=[splus,delta,aHold,a1,hm,h1,v1];
end
function m=quadMin29(h,v,a,H)
m=min(h,h+v*H+.5*a*H^2);if a>0,t=min(H,max(0,-v/a));m=min(m,h+v*t+.5*a*t^2);end
end
function a=arcAccel29(R,n,axis,l,r,T,p)
% Exact minimum of n'R Exp(axis*theta)e3 on a principal-axis arc.
e=[0;0;1];C=(n'*R*axis)*(axis'*e);D=n'*R*e-C;F=n'*R*cross16(axis,e);z=min(C+D*cos([l r])+F*sin([l r]));t=mod(atan2(F,D)+pi-l,2*pi)+l;if t<=r,z=min(z,C-hypot(D,F));end
a=T/(p.m+p.ml)*z-p.g*n(3);
end
function S=tensionLower29(x,u,C)
% Diagnostic only. |qdot| rate <= |T|/(mL); |q'b|' <= |qdot|+|omega|.
p=C.p;H=C.H;q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));w=x(10:12);T=u(1);a=abs(T)/(p.m*p.L);W=(norm(sqrt(p.J).*w)+H*norm(u(2:4)./sqrt(p.J)))/sqrt(min(p.J));Wc=norm(qd)+a*H;
S=p.ml/(p.m+p.ml)*(p.m*p.L*max(0,norm(qd)-a*H)^2-T*min(1,q'*R(:,3)+(W+Wc)*H));
end
function [rows,prefix,admission]=proofAudit29(C,lab)
% Numerical tests of proof inequalities. NOT a validated integration or
% proof of P28. Exact analytic terminal theorem is independent of the tests.
p=C.p;H=C.H;G=C.SD29;rows=cell(0,21);prefix=cell(0,17);admission=cell(0,12);M=p.m+p.ml;k=p.m*p.L/M;
[x0,~,~,~,O,~]=caseObs26(C,304);O=O(1);n=[-1;0;0];T=p.Tmax;
for i=1:64
 x=x0;beta=deg2rad(25+10*sin(i));R=rotArc15([0;-1;0],beta)*rotation03(x0(4:6));x(4:6)=eulerR(R);d=[sin(i);cos(2*i);sin(3*i)];d=d/norm(d);x(10:12)=(G.smax*(.2+.799999*mod(i,8)/7))*d./sqrt(p.J);
 v=-.5-3.5*mod(i,9)/8;x(16:18)=v*n;x(7:9)=x(16:18)-p.L*cross16(x(22:24),x(19:21));
 geo=1+mod(i,2);[~,A,h,~,~,~,~]=terminal29(x,C,O,n,T,geo);if A<=0,continue;end
 target=v^2/(2*A)+1e-6;shift=(target-h)*n;x(13:15)=x(13:15)+shift;x(1:3)=x(1:3)+shift;
 [B,A,h,v,s,u,valid]=terminal29(x,C,O,n,T,geo);x1=stateflow04(x,u,C.P,H,16);[B1,A1,~,~,s1,~,~]=terminal29(x1,C,O,n,T,geo);lb=quadMin29(h,v,A,H);xx=x;hm=Inf;
 for j=0:16,[~,~,hh,~,~,~,~]=terminal29(xx,C,O,n,T,geo);hm=min(hm,hh);if j<16,xx=stateflow04(xx,u,C.P,H/16,1);end,end
 slack=G.rho*s-s1;im=min(inputMargin06(u,p));pass=valid&&B1>=-1e-7&&A1>=A-1e-7&&hm>=lb-1e-7&&lb>=-1e-7&&slack>=-1e-7&&im>=-1e-8;
 [ar,~]=terminalRows29(x,u,C,O,n,T,geo);pass=pass&&all(ar>=-1e-9);
 rows(end+1,:)={lab,i,s,G.smax,G.rho,G.D*s,A,A1,B,B1,lb,hm,slack,im,tensionLower29(x,u,C),ar(1),ar(2),ar(3),ar(4),ar(5),pass};
end
% Case304, first detection, nominal straight hover motion: exact prefix
% from w=0 about a principal inertia axis; torque sign reverses after N
% samples. The plan is an EXISTENCE certificate, not an applied controller.
for geo=1:2
 x=x0;dtick=1;while ~hit27(O,x(1:3),p.sensor)&&dtick<10000,x(1:3)=x(1:3)+H*x(7:9);x(13:15)=x(13:15)+H*x(16:18);dtick=dtick+1;end
 if dtick>=10000||norm(x(10:12))>1e-10,continue;end
 R0=rotation03(x(4:6));D=[1 0 -1 0;0 1 0 -1;0 0 0 0];theta=deg2rad(p.bodyDeg);score=zeros(1,4);for j=1:4,rr=R0*rotArc15(D(:,j),theta);score(j)=n'*rr(:,3);end;[~,j]=max(score);axis=D(:,j);[~,ii]=max(abs(axis));N=max(1,ceil(sqrt(theta*p.J(ii)/p.tauMax(ii))/H));alpha=theta/(N*H)^2;
 % Initial zero angular velocity, exact principal axis solution and box.
 % Initial admission is computed WITHOUT integrating the plant. The lower
 % states are propagated only by scalar quadratic inequalities.
 [~,~,h0,v0,~,~,~]=terminal29(x,C,O,n,T,geo);hp=h0;vp=v0;mn=hp;ang=0;rate=0;
 for j=1:2*N
  sg=1;if j>N,sg=-1;end;ang1=ang+H*rate+.5*sg*alpha*H^2;rate1=rate+sg*alpha*H;aa=arcAccel29(R0,n,axis,min(ang,ang1),max(ang,ang1),T,p);mn=min(mn,quadMin29(hp,vp,aa,H));hp=hp+vp*H+.5*aa*H^2;vp=vp+aa*H;ang=ang1;rate=rate1;
 end
 Rend=R0*rotArc15(axis,theta);At=T/M*(n'*Rend(:,3))-p.g*n(3);bt=-Inf;if At>0,bt=hp-min(vp,0)^2/(2*At);elseif At==0&&vp>=0,bt=hp;end
 admitted=mn>=0&&bt>=0&&At>=0&&p.J(ii)*alpha<=p.tauMax(ii)+1e-12;
 admission(end+1,:)={lab,geo,dtick,2*N,h0,v0,mn,hp,vp,At,bt,admitted};
 pos=0;vel=0;allOK=true;for j=1:2*N+32
  [B,A,h,v,~,ut,~]=terminal29(x,C,O,n,T,geo);rotErr=NaN;rateErr=NaN;phase='TERMINAL';
  if j<=2*N
   phase='STEER';sg=1;if j>N,sg=-1;end;u=[T;sg*p.J(ii)*alpha*axis];pos1=pos+H*vel+.5*sg*alpha*H^2;vel1=vel+sg*alpha*H;aa=arcAccel29(R0,n,axis,min(pos,pos1),max(pos,pos1),T,p);lb=quadMin29(h,v,aa,H);x1=stateflow04(x,u,C.P,H,32);R1=rotation03(x1(4:6));rotErr=norm(R1-R0*rotArc15(axis,pos1),'fro');rateErr=norm(x1(10:12)-axis*vel1);pos=pos1;vel=vel1;
  else,u=ut;aa=A;lb=quadMin29(h,v,aa,H);x1=stateflow04(x,u,C.P,H,32);end
  [B1,A1,h1,v1,~,~,~]=terminal29(x1,C,O,n,T,geo);im=min(inputMargin06(u,p));pass=lb>=-1e-8&&h1>=h+v*H+.5*aa*H^2-1e-7&&v1>=v+aa*H-1e-7&&im>=-1e-8;
  if j<=2*N,pass=pass&&rotErr<1e-7&&rateErr<1e-7;end;if j>=2*N,pass=pass&&B1>=-1e-7&&A1>=-1e-7;end;allOK=allOK&&pass;
  prefix(end+1,:)={lab,geo,j,phase,dtick,h,lb,h1,v,v1,A1,B1,rotErr,rateErr,im,tensionLower29(x,u,C),pass};x=x1;
 end
end
end
function J=rightJacInv29(x)
% Inverse of SO(3) right Jacobian on ||x||<=pi. No matrix solve or pinv.
t=norm(x);X=hat05(x);if t<1e-3,a=1/12+t^2/720+t^4/30240;else,a=(1-.5*t*cos(.5*t)/sin(.5*t))/t^2;end;J=eye(3)+.5*X+a*(X*X);
end
function r=guard29(action,varargin)
% Record causes, not warnings suppression. Bounded storage, count all events.
persistent G;if isempty(G)||strcmp(action,'reset'),G=struct('box',0,'invalid',0,'jac',0,'events',{{}});end
if ismember(action,{'box','invalid','jac'}),G.(action)=G.(action)+1;if numel(G.events)<12,G.events{end+1}=struct('kind',action,'data',{varargin});end;end;r=G;
end

function yes=isSD29(C)
yes=isfield(C,'SD29')&&isfield(C.SD29,'active')&&C.SD29.active;
end
function [x,u,rr,ref,O,tag]=caseTerminal29(C,geo) %#ok<INUSD>
% Synthetic fixed-plane test, NOT a controller assumption on actual flight.
% Same world and initial state for H01/H06, close to larger envelope boundary.
p=C.p;[x,u,rr,ref,O,~]=caseObs26(C,304);O.p=x(1:3)+[3;0;0];n=[-1;0;0];T=p.Tmax;
R=rotArc15([0;-1;0],deg2rad(min(30,p.bodyDeg)))*rotation03(x(4:6));x(4:6)=eulerR(R);x(10:12)=zeros(3,1);
% A small positive reserve, both geometry metrics. The initial direction is
% subsequently re-derived from the observed obstacle, not the world file.
[b1,~,~,~,~,~,~]=terminal29(x,C,O,n,T,1);[b2,~,~,~,~,~,~]=terminal29(x,C,O,n,T,2);b=min(b1,b2);assert(isfinite(b),'Terminal initial acceleration domain unavailable');
shift=(.025-b)*n;x(1:3)=x(1:3)+shift;x(13:15)=x(13:15)+shift;
assert(n'*(x(1:3)-O.p)>0,'Synthetic terminal plane direction flipped');
rr(1:3,1)=x(13:15);rr(1:3,2)=x(16:18);ref.rr=rr;tag='SD_TERMINAL_NEAR_BOUNDARY_4MPS';
end
function [B,valid,P,seed,meta]=terminalCertificate29(x,C,obs,geo)
if isPre30(C),[B,valid,P,seed,meta]=cert30(x,C,C.SD29.phase30);return;end
assert(numel(obs)==1,'Single observed obstacle required');n=C.SD29.n;T=C.SD29.T;
[b,a,h,v,s,seed,valid]=terminal29(x,C,obs,n,T,geo);if ~isfinite(b),b=-1e3;end
% Roundoff-only tolerance for numerical diagnostic; exact theorem has zero tolerance.
if ~valid,valid=s<=C.SD29.smax+1e-10&&a>=0&&h>=-1e-9&&b>=-1e-9&&T>=C.p.Tmin&&T<=C.p.Tmax;end
B=repmat(b,3,1);P=[];meta=repmat([h,b,a,s,v,T],3,1);
end
function [g,hm]=terminalGate29(E,S,U)
if isPre30(E.C),[g,hm]=gate30(E.x,U,E.C,E.C.SD29.phase30);return;end
% Match existing three physical rows, eight box rows, three terminal rows.
% Same one SQP, same input map, no policy switching or output clipping.
C=E.C;p=C.p;N=size(U,2);g=zeros(14,N);hm=zeros(3,N);
for j=1:N
 u=U(:,j);m=inputMargin06(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];
 if any(~isfinite(u))||any(m<-1e-3),guard29('box',u,E.x);if any(~isfinite(m)),m=-1e6*ones(8,1);end;g(:,j)=[zeros(3,1);m;zeros(3,1)];continue;end
 [ar,~]=terminalRows29(E.x,u,C,E.obs,C.SD29.n,C.SD29.T,S.geo);
 hm(:,j)=ar(3);g(:,j)=[hm(:,j)/.1;m;ar(1)/C.SD29.smax;ar(2)/p.g;ar(5)/(.1*p.g)];
end
end

function yes=isPre30(C)
yes=isSD29(C)&&isfield(C.SD29,'pre30')&&C.SD29.pre30;
end
function [P,ok,why]=makePlan30(x,C,obs,geo)
% Finite ZOH certificate, only CURRENT observed static obstacle. Reference
% principal-axis rotation is a certificate center, not actual plant input.
% No future reference or world information. Candidate may differ inside tube.
p=C.p;H=C.H;G=C.SD29;M=p.m+p.ml;k=p.m*p.L/M;
P=struct('N',0,'dwell',0,'T',NaN,'Aend',NaN,'eEnd',NaN,'dEnd',NaN,'B0',NaN,'axisIndex',0);ok=false;why='SINGLE_STATIC_OBSTACLE_REQUIRED';
if numel(obs)~=1,return;end
O=obs(1);q=x(19:21);qd=cross16(x(22:24),q);pg=x(13:15)-k*q;vg=x(16:18)-k*qd;R=rotation03(x(4:6));y=sqrt(p.J).*x(10:12);
s0=min(p.L,max(0,(x(13:15)-O.p)'*q));rr=x(13:15)-s0*q-O.p;if norm(rr)<1e-10,why='NO_COMMON_DIRECTION';return;end;n=rr/norm(rr);
% Candidate target rotations, chosen once at observation. No fixed actual
% angle/rate restriction outside this certified tube. Zero-angle included.
axes=[zeros(3,1),eye(3,2),-eye(3,2)];theta=deg2rad(p.bodyDeg);best=-Inf;Tstar=NaN;ix=0;ang=0;axis=zeros(3,1);Nturn=0;
for j=1:size(axes,2)
 ax=axes(:,j);th=theta;if j==1,th=0;end;Rf=R*rotArc15(ax,th);bf=Rf(:,3);
 if bf(3)<=.1,continue;end
 T=min(p.Tmax,max(p.Tmin,M*p.g/bf(3)));if n(3)>.25,T=p.Tmax;elseif n(3)<-.25,T=max(p.Tmin,min(p.Tmax,.5*M*p.g));end
 a=T/M*(n'*bf)-p.g*n(3);if T>0&&a>best,best=a;Tstar=T;ix=j;ang=th;axis=ax;end
end
if ix==0||best<=0,why='NO_POSITIVE_TERMINAL_PROJECTION';return;end
if ang>0,[~,i]=max(abs(axis));Nturn=max(1,ceil(sqrt(ang*p.J(i)/(.7*p.tauMax(i)))/H));alpha=ang/(Nturn*H)^2;else,i=1;alpha=0;end
% H06 uses the ORIGINAL PW scalar for each part at admission, not H01 with
% an inflated shape. Any fixed scalar in (0,1) is a valid PW lower witness.
ss=zeros(3,1);for j=1:3,g=C.parts(j);Q=g.base+g.d*q*q';[~,ss(j),~,~]=pw(x(13:15)-g.s*q-O.p,Q,O.Q,C);end
if any(ss<=0|ss>=1),why='PW_SCALAR_DOMAIN';return;end
% angular tube design radii. These are existence-certificate parameters,
% not extra physical constraints or measured actuator bounds.
e0=max(.010,norm(y)+.002);d0=.002;P0=struct('n',n,'O',O,'T',Tstar,'q0',q,'W0',norm(qd),'ac',p.Tmax/(p.m*p.L),'ss',ss,'geo',geo,'axisIndex',ix);
% Try finite dwell lengths in descending order, choose first certified (longest).
% Only scalar prefix sums and exact rotation arcs: no plant rollout.
if Nturn==0,delays=0;else,delays=unique([0: max(1,round(.20/H)):ceil(1.6/H),ceil(1.6/H)]);end
for dwell=fliplr(delays)
 Q=P0;N=dwell+2*Nturn;Q.N=N;Q.dwell=dwell;Q.R=zeros(3,3,N+1);Q.Y=zeros(3,N+1);Q.tau=zeros(3,N);Q.e=zeros(1,N+1);Q.d=Q.e;Q.bmin=zeros(1,N);Q.a=Q.bmin;Q.cap=zeros(3,N);Q.R(:,:,1)=R;Q.e(1)=e0;Q.d(1)=d0;pos=0;rate=0;
 for j=1:N
  aa=0;if j>dwell,aa=alpha;if j>dwell+Nturn,aa=-alpha;end;end
  p1=pos+H*rate+.5*aa*H^2;r1=rate+aa*H;
  Q.tau(:,j)=p.J.*axis*aa;Q.Y(:,j+1)=sqrt(p.J).*axis*r1;Q.R(:,:,j+1)=R*rotArc15(axis,p1);
  Q.bmin(j)=arcAccel29(R,n,axis,min(pos,p1),max(pos,p1),M,p)+p.g*n(3); % T=M => projection
  f=exp(2*G.c*H*max(norm(Q.Y(:,j)),norm(Q.Y(:,j+1))));Q.e(j+1)=Q.e(j)*f;Q.d(j+1)=Q.d(j)+H*Q.e(j+1)/sqrt(min(p.J));
  Q.a(j)=Tstar/M*max(-1,Q.bmin(j)-Q.d(j+1))-p.g*n(3);
  dr=min(2,Q.W0*j*H+.5*Q.ac*(j*H)^2);lo=max(-1,n'*q-dr);hi=min(1,n'*q+dr);Q.cap(:,j)=cap30(C,Q,lo,hi);pos=p1;rate=r1;
 end
 Q.capEnd=cap30(C,Q,-1,1);Q.eEnd=Q.e(end);Q.dEnd=Q.d(end);Q.Aend=Tstar/M*(n'*Q.R(:,3,end)-Q.dEnd-G.D*Q.eEnd)-p.g*n(3);
 Q.dv=[0,cumsum(H*Q.a)];Q.dp=[0,cumsum(H*Q.dv(1:end-1)+.5*H^2*Q.a)];
 if Q.eEnd>G.smax||Q.Aend<=0||any(any(abs(Q.tau)>p.tauMax+1e-12)),continue;end
 B=suffix30(n'*(pg-O.p),n'*vg,Q,1,H);Q.B0=min(B);
 % Positive planning reserve avoids a deliberate floating-point boundary.
 if Q.B0>=.02,P=Q;ok=true;why='ADMITTED';break;end
end
if ~ok,why='NO_CERTIFIED_PREFIX_IN_LIBRARY';end
end
function cap=cap30(C,P,lo,hi)
% Support / PW thresholds on scalar q projection, maximized analytically
% (convex in z). All shapes use original centers; no payload shifting.
p=C.p;k=p.m*p.L/(p.m+p.ml);o=P.n'*P.O.Q*P.n;z=[lo,hi];cap=zeros(3,1);
for i=1:3
 g=C.parts(i);r2=g.base(1,1)+g.d*z.^2;
 if P.geo==1,off=sqrt(r2)+sqrt(o)+p.clear;
 else,s=P.ss(i);sig=1+p.clear/(g.amin+P.O.amin);off=sig*sqrt(((1-s)*o+s*r2)/(s*(1-s)));end
 cap(i)=max((g.s-k)*z+off);
end
end
function B=suffix30(pos,v,P,j,H)
% Scalar lower trajectories for the suffix; the acceleration and geometry
% bounds are fixed certificate data, independent of actual future inputs.
% For j=N+1 this is the terminal brake reserve with Aend.
if j<=P.N
 t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;
 aa=P.a(j:P.N);mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);
 t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
 B=min(mn-P.cap(:,j:P.N),[],2);
else,pe=pos;ve=v;B=inf(3,1);end
B=min(B,pe-P.capEnd-.5*min(ve,0)^2/P.Aend);
end
function [B,valid,Pout,seed,meta]=cert30(x,C,j)
p=C.p;G=C.SD29;P=G.P30;H=C.H;M=p.m+p.ml;k=p.m*p.L/M;q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));y=sqrt(p.J).*x(10:12);pos=P.n'*(x(13:15)-k*q-P.O.p);v=P.n'*(x(16:18)-k*qd);Pout=[];
if j<=P.N
 e=norm(y-P.Y(:,j));d=norm(R-P.R(:,:,j),'fro')/sqrt(2);t=(j-1)*H;qc=norm(q-P.q0);qr=norm(qd);
 B=suffix30(pos,v,P,j,H);valid=e<=P.e(j)+1e-9&&d<=P.d(j)+1e-9&&qc<=min(2,P.W0*t+.5*P.ac*t*t)+1e-8&&qr<=P.W0+P.ac*t+1e-8&&all(B>=-1e-9);seed=[P.T;P.tau(:,j)];A=P.Aend;
else
 e=norm(y);d=0;A=P.T/M*(P.n'*R(:,3)-G.D*e)-p.g*P.n(3);h=pos-P.capEnd;
 if A>0,B=h-.5*min(v,0)^2/A;elseif A==0&&v>=0,B=h;else,B=-1e3*ones(3,1);end
 valid=e<=G.smax+1e-9&&A>=0&&all(h>=-1e-9)&&all(B>=-1e-9);seed=[P.T;-p.J.*x(10:12)/H];
end
meta=[pos-P.capEnd,B,repmat([A,e,d,P.T],3,1)];
end
function [g,hm]=gate30(x,U,C,j)
% Same analytic gate for all six actual input maps. Positive H01 / PW
% threshold residual guarantees physical geometry over complete hold.
p=C.p;G=C.SD29;P=G.P30;H=C.H;M=p.m+p.ml;k=p.m*p.L/M;q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));y=sqrt(p.J).*x(10:12);pos=P.n'*(x(13:15)-k*q-P.O.p);v=P.n'*(x(16:18)-k*qd);N=size(U,2);g=zeros(14,N);hm=zeros(3,N);
for l=1:N
 u=U(:,l);m=inputMargin06(u,p)./[(p.Tmax-p.Tmin)/2;(p.Tmax-p.Tmin)/2;p.tauMax;p.tauMax];
 if any(~isfinite(u))||any(m<-1e-3),guard29('box',u,x);if any(~isfinite(m)),m=-1e6*ones(8,1);end;g(:,l)=[zeros(3,1);m;zeros(3,1)];continue;end
 if j<=P.N
  e=norm(y-P.Y(:,j));d=norm(R-P.R(:,:,j),'fro')/sqrt(2);f=exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1))));ep=f*(e+H*norm((u(2:4)-P.tau(:,j))./sqrt(p.J)));dp=d+H*ep/sqrt(min(p.J));bl=max(-1,P.bmin(j)-dp);ah=u(1)/M*bl-p.g*P.n(3);
  hp=pos+v*H+.5*ah*H^2;vp=v+ah*H;hm(:,l)=quadMin29(pos,v,ah,H)-P.cap(:,j);bn=suffix30(hp,vp,P,j+1,H);
  rest=[(P.e(j+1)-ep)/G.smax;(P.d(j+1)-dp)/.1;min(bn)/.1];
 else
  s=norm(y);a=u(2:4)./sqrt(p.J);r=norm(a);sp=norm(y+H*a)+G.c*H*(s*s+s*r*H+r*r*H^2/3);delta=(s*H+.5*r*H^2)/sqrt(min(p.J));bl=max(-1,P.n'*R(:,3)-delta);ah=u(1)/M*bl-p.g*P.n(3);a1=P.T/M*(bl-G.D*sp)-p.g*P.n(3);h=pos-P.capEnd;h1=h+v*H+.5*ah*H^2;v1=v+ah*H;hm(:,l)=quadMin29(pos,v,ah,H)-P.capEnd;rest=[(G.smax-sp)/G.smax;a1/p.g;min(a1*h1-.5*min(v1,0)^2)/(.1*p.g)];
 end
 g(:,l)=[hm(:,l)/.1;m;rest];
end
end

function yes=regression31(ip,ic,geo,mode)
% 6 previously failed runs + 18 controls (A,C,D1); 24 for default two models.
% Custom params exercise all six; full matched replay via predecessor_all.
if ip>2,yes=true;return;end
if ip==1,yes=ismember(mode,[3 4]);return;end
if mode==1,yes=true;return;end
if ic==304,yes=(mode==6)||(geo==2&&ismember(mode,[2 5]));
elseif ic==308,yes=(mode==5);else,yes=false;end
end


function [B,valid]=jointB32(x,C,isEnd)
if isJoint33(C),j=1;if isPre30(C),j=C.SD29.phase30;if isEnd,j=min(C.SD29.P30.N+1,j+1);end;end;[B,ok]=jointCert33(x,C,j);valid=repmat(ok,4,1);return;end
% Preserve individual candidate functions and exact targets; intersection
% is only a candidate set, not an invariant-set theorem.
[bq,vq]=candidate13(x,C,1,12,1);[bc,vc]=candidate13(x,C,2,25,1);[bg,vg]=candidate13(x,C,3:5,26,1);
bo=zeros(0,1);vo=true;if isPre30(C),j=C.SD29.phase30;if isEnd,j=min(C.SD29.P30.N+1,j+1);end;[bo,vo]=cert30(x,C,j);end
B=[bq;bc;bg;bo(:)];valid=[vq;vc;vg;vo];
end

function [g,hm,diagRows]=jointGate32(E,S,U,n,Xend)
if isJoint33(E.C),[g,hm,diagRows]=jointGate33(E,U);return;end
% A single common actual input u, not concatenated optimizers. Hard rows:
% [body,cable,ground(3),obstacle(0 or 3); real box(8); physical terminal(5); obstacle terminal(0 or 3)].
% P12/P25/P26 endpoint tests are numerical RK4; not validated intervals.
% Whole-hold body/cable from exact-state jerk bound; ground REV024 bound;
% obstacle P30 unchanged. diagRows = group hold lower / scaled terminal min.
C=E.C;if ~isfield(C,'G16'),C.G16=prepare16(C);end;p=C.p;H=C.H;N=size(U,2);no=3*numel(E.obs);ni=5+no;assert(no==0||(no==3&&isPre30(C)),'Joint test currently single static obstacle');
m=[U(1,:)-p.Tmin;p.Tmax-U(1,:);p.tauMax-U(2:4,:);p.tauMax+U(2:4,:)];m=m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];
g=zeros(2*ni+8,N);hm=zeros(ni,N);g(ni+(1:8),:)=m;diagRows=nan(4,2,N);
valid=all(isfinite(U),1)&all(m>=-1e-3,1);for j=find(~valid),guard29('box',U(:,j),E.x);if any(~isfinite(m(:,j))),g(ni+(1:8),j)=-1e6;end;end
ix=find(valid);if isempty(ix),return;end
X=repmat(E.x,1,numel(ix));W=U(:,ix);[hh,dd]=physicalRows16(X,C.G16);
[ha,~]=groundStep17(X,W,C,[1;2],hh(1:2,:),dd(1:2,:),H);
[hg,~]=groundHold24(X,W,C,(3:5)',hh(3:5,:),dd(3:5,:),H);hp=[ha;hg];
if nargin<5,Xend=stateflow04(X,W,C.P,H,n);else,Xend=Xend(:,ix);end
b0=E.jointB32;t=[target18(b0(1),C,12);target18(b0(2),C,25);target18(b0(3:5),C,26)];
for k=1:numel(ix)
 j=ix(k);xx=Xend(:,k);if any(~isfinite(xx)),g(:,j)=-1e6;hm(:,j)=-1e6;continue;end
 [bq,vq]=candidate13(xx,C,1,12,1);[bc,vc]=candidate13(xx,C,2,25,1);[bg,vg]=candidate13(xx,C,3:5,26,1);
 be=[bq;bc;bg];v=[vq;vc;repmat(vg,3,1)];r=(be-t)/.1;r(~v)=min(r(~v),-1);r(~isfinite(r))=-1e6;
 h=hp(:,k);oe=zeros(0,1);ho=zeros(0,1);if no>0,[og,ho]=gate30(E.x,W(:,k),C,C.SD29.phase30);oe=og(12:14);end
 hm(:,j)=[h;ho];g(:,j)=[hm(:,j)/.1;m(:,j);r;oe];
 diagRows(:,:,j)=[h(1),r(1);h(2),r(2);min(h(3:5)),min(r(3:5));mn10(ho),mn10(oe)];
end
assert(all(isfinite(g(:)))&&all(isfinite(hm(:))),'Nonfinite joint gate');
end

function yes=isJoint33(C)
yes=isfield(C,'joint32')&&C.joint32;
end
function t=jointT33(p)
t=min(p.Tmax,max(p.Tmin,1.15*(p.m+p.ml)*p.g));
end
function [q,qd,R,y,pg,vg]=state33(x,C)
p=C.p;k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=cross16(x(22:24),q);R=rotation03(x(4:6));y=sqrt(p.J).*x(10:12);pg=x(13:15)-k*q;vg=x(16:18)-k*qd;
end
function r=energy33(q,qd,R,T,p)
r=sqrt(max(0,1+q'*R(:,3)+p.m*p.L*(qd'*qd)/(2*T)));
end
function a=tilt33(R)
a=atan2(norm(R(1:2,3)),R(3,3));
end
function a=angleEnergy33(r)
% saturation at pi is conservative; membership also checks r<=sqrt(2).
a=acos(max(-1,min(1,1-r^2)));
end
function a=chord33(d)
a=2*asin(min(1,max(0,d/2)));
end
function cap=groundCap33(C)
p=C.p;k=p.m*p.L/(p.m+p.ml);z=[-1,-cosd(p.cableDeg)];cap=zeros(3,1);
for i=1:3,g=C.parts(i);cap(i)=max((g.s-k)*z+sqrt(g.base(1,1)+g.d*z.^2));end
end
function [B,ok,seed,meta]=jointCert33(x,C,j)
if isGeneral34(C),[B,ok,seed,meta]=jointCert34(x,C,j);return;end
p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=state33(x,C);s=norm(y);beta=tilt33(R);cg=groundCap33(C);P=[];if isPre30(C),P=G.P30;T=P.T;else,T=C.J33T;end
if T<=0,B=-ones(5+3*~isempty(P),1);ok=false;seed=[];meta=zeros(3,6);return;end
r=energy33(q,qd,R,T,p);bo=zeros(0,1);A=NaN;ee=s;dd=0;
if ~isempty(P)&&j<=P.N
 ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);bb=P.betaMax(j);cc=bb+angleEnergy33(P.en(j+1));bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-cc;
 bg=suffix30(pg(3),vg(3),P.Ground,j,H);bo=suffix30(P.n'*(pg-P.O.p),P.n'*vg,P,j,H);A=P.Aend;
 okTube=ee<=P.e(j)+1e-10&&dd<=P.d(j)+1e-10&&r<=P.en(j)+1e-10;seed=[T;P.tau(:,j)];
else
 delta=G.D*s;bb=beta+delta;er=r+delta/sqrt(2);bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-bb-angleEnergy33(er);ag=T/M*(R(3,3)-delta)-p.g;
 bg=brake33(pg(3)-cg,vg(3),ag);okTube=s<=G.smax+1e-10&&er<=sqrt(2)&&ag>=1e-9;seed=[T;-p.J.*x(10:12)/H];
 if ~isempty(P),A=T/M*(P.n'*R(:,3)-delta)-p.g*P.n(3);bo=brake33(P.n'*(pg-P.O.p)-P.capEnd,P.n'*vg,A);okTube=okTube&&A>=1e-9;end
end
B=[bq;bc;bg;bo];ok=okTube&&all(isfinite(B))&&all(B>=-1e-9)&&T>=p.Tmin&&T<=p.Tmax;
if isempty(bo),meta=zeros(0,6);else,meta=[P.n'*(pg-P.O.p)-P.capEnd,bo,repmat([A,ee,dd,T],3,1)];end
end
function B=brake33(h,v,A)
if A>0,B=h-.5*min(v,0)^2/A;else,B=-1e3-abs(h);end
end
function [P,ok,why]=makePlan33(x,C,obs,geo)
% One common certificate for angles, ground and native H01/PW. No future world/ref.
p=C.p;H=C.H;G=C.SD29;M=p.m+p.ml;k=p.m*p.L/M;cg=groundCap33(C);
P=struct('N',0,'dwell',0,'T',NaN,'Aend',NaN,'eEnd',NaN,'dEnd',NaN,'B0',NaN,'axisIndex',0);ok=false;why='SINGLE_STATIC_OBSTACLE_REQUIRED';if numel(obs)~=1,return;end
O=obs(1);[q,qd,R,y,pg,vg]=state33(x,C);s0=min(p.L,max(0,(x(13:15)-O.p)'*q));rr=x(13:15)-s0*q-O.p;if norm(rr)<1e-10,why='NO_COMMON_DIRECTION';return;end;n=rr/norm(rr);
ss=zeros(3,1);for i=1:3,g=C.parts(i);[~,ss(i),~,~]=pw(x(13:15)-g.s*q-O.p,g.base+g.d*q*q',O.Q,C);end
if any(ss<=0|ss>=1),why='PW_SCALAR_DOMAIN';return;end
axes=[zeros(3,1),eye(3,2),-eye(3,2)];angles=deg2rad(min(p.bodyDeg,p.cableDeg/2))*[.65,.8,.95];best=-Inf;
for ia=1:size(axes,2)
 axis=axes(:,ia);if ia==1,anglist=0;else,anglist=angles;end
 for ang=anglist
  Rf=R*rotArc15(axis,ang);bf=Rf(:,3);if bf(3)<=0,continue;end
  Tstar=min(p.Tmax,max(p.Tmin,1.15*M*p.g/bf(3)));if Tstar<=0,continue;end
  if Tstar/M*(n'*bf)-p.g*n(3)<=max(0,best),continue;end
  if ang>0,[~,i]=max(abs(axis));Nt=max(1,ceil(sqrt(ang*p.J(i)/(.7*p.tauMax(i)))/H));alpha=ang/(Nt*H)^2;else,Nt=0;alpha=0;end
  e0=max(.002,norm(y)+.0001);d0=.0001;r0=energy33(q,qd,R,Tstar,p)+.0001;
  % Dwell selection is part of the single certificate construction, not a switched controller.
  if Nt==0,delays=0;else,delays=unique([0:max(1,round(.2/H)):ceil(1.6/H),ceil(1.6/H)]);end
  for dwell=fliplr(delays)
   N=dwell+2*Nt;Q=struct('n',n,'O',O,'T',Tstar,'ss',ss,'geo',geo,'axisIndex',ia,'N',N,'dwell',dwell,'angle33',ang,'joint33',true);
   aa=[zeros(1,dwell),alpha*ones(1,Nt),-alpha*ones(1,Nt)];rate=[0,cumsum(H*aa)];pos=[0,cumsum(H*rate(1:end-1)+.5*H^2*aa)];Q.arc=abs(diff(pos));Q.tau=(p.J.*axis)*aa;Q.Y=(sqrt(p.J).*axis)*rate;
   l=min(pos(1:end-1),pos(2:end));r=max(pos(1:end-1),pos(2:end));Q.bmin=arcmin33(R,n,axis,l,r);Q.zmin=arcmin33(R,[0;0;1],axis,l,r);
   yn=vecnorm(Q.Y,2,1);Q.e=e0*exp([0,cumsum(2*G.c*H*max(yn(1:end-1),yn(2:end)))]);Q.d=d0+[0,cumsum(H*Q.e(2:end)/sqrt(min(p.J)))];Q.en=r0+[0,cumsum((Q.arc+H*Q.e(2:end)/sqrt(min(p.J)))/sqrt(2))];
   Q.betaMax=acos(max(-1,min(1,Q.zmin)))+chord33(Q.d(2:end));Q.a=Tstar/M*max(-1,Q.bmin-Q.d(2:end))-p.g*n(3);az=Tstar/M*max(-1,Q.zmin-Q.d(2:end))-p.g;
   Q.capEnd=cap30(C,Q,-1,1);Q.cap=repmat(Q.capEnd,1,N);Q.eEnd=Q.e(end);Q.dEnd=Q.d(end);tail=G.D*Q.eEnd;Rend=R*rotArc15(axis,pos(end));bf=Rend(:,3);Q.Aend=Tstar/M*(n'*bf-Q.dEnd-tail)-p.g*n(3);ag=Tstar/M*(bf(3)-Q.dEnd-tail)-p.g;
   bt=tilt33(Rend)+chord33(Q.dEnd)+tail;en=Q.en(end)+tail/sqrt(2);
   if Q.eEnd>G.smax||Q.Aend<1e-9||ag<1e-9||bt>deg2rad(p.bodyDeg)||en>sqrt(2)||bt+angleEnergy33(en)>deg2rad(p.cableDeg)||any(Q.betaMax>deg2rad(p.bodyDeg))||any(Q.betaMax+acos(max(-1,min(1,1-Q.en(2:end).^2)))>deg2rad(p.cableDeg))||any(any(abs(Q.tau)>p.tauMax+1e-12)),continue;end
   Q.dv=[0,cumsum(H*Q.a)];Q.dp=[0,cumsum(H*Q.dv(1:end-1)+.5*H^2*Q.a)];Z=struct('N',N,'a',az,'cap',repmat(cg,1,N),'capEnd',cg,'Aend',ag);Z.dv=[0,cumsum(H*az)];Z.dp=[0,cumsum(H*Z.dv(1:end-1)+.5*H^2*az)];Q.Ground=Z;
   Q.B0=min([suffix30(n'*(pg-O.p),n'*vg,Q,1,H);suffix30(pg(3),vg(3),Z,1,H)]);
   if Q.B0>=.02
    % Prefer larger available terminal projection; latest certified dwell for each candidate.
    score=Q.Aend;if score>best,best=score;Q.R=zeros(3,3,N+1);for jj=1:N+1,Q.R(:,:,jj)=R*rotArc15(axis,pos(jj));end;P=Q;ok=true;why='JOINT_ADMITTED';end;break;
   end
  end
 end
end
if ~ok,why='NO_JOINT_CERTIFICATE_IN_LIBRARY';end
end
function z=arcmin33(R,n,axis,l,r)
% Batched exact arc projection minimum, including all interior stationary minima.
e=[0;0;1];cc=(n'*R*axis)*(axis'*e);aa=n'*R*e-cc;bb=n'*R*cross16(axis,e);z=min(cc+aa*cos(l)+bb*sin(l),cc+aa*cos(r)+bb*sin(r));t=mod(atan2(bb,aa)+pi-l,2*pi)+l;ii=t<=r;z(ii)=min(z(ii),cc-hypot(aa,bb));
end
function [g,hm,diagRows]=jointGate33(E,U)
if isGeneral34(E.C),[g,hm,diagRows]=jointGate34(E,U);return;end
C=E.C;p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=state33(E.x,C);s=norm(y);beta=tilt33(R);cg=groundCap33(C);P=[];j=1;if isPre30(C),P=G.P30;T=P.T;j=G.phase30;else,T=C.J33T;end
no=3*~isempty(P);ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);diagRows=nan(4,2,N);if T<=0,return;end;r0=energy33(q,qd,R,T,p);
for l=1:N
 u=U(:,l);m=inputMargin06(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),guard29('box',u,E.x);if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 % T>=0 is essential for the projection lower bounds. Reject negative thrust
 % candidates rather than evaluating a bound with a reversed inequality.
 if u(1)<0,continue;end
 dt=abs(u(1)-T)*H/sqrt(2*p.m*p.L*T);
 if ~isempty(P)&&j<=P.N
  ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);f=exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1))));ep=f*(ee+H*norm((u(2:4)-P.tau(:,j))./sqrt(p.J)));dp=dd+H*ep/sqrt(min(p.J));en=r0+dt+(P.arc(j)+H*ep/sqrt(min(p.J)))/sqrt(2);
  betaH=acos(max(-1,min(1,P.zmin(j))))+chord33(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;aN=u(1)/M*max(-1,P.bmin(j)-dp)-p.g*P.n(3);
  rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;
  hg=quadMin29(pg(3),vg(3),aZ,H)-cg;rg=suffix30(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  pn=P.n'*(pg-P.O.p);vn=P.n'*vg;ho=quadMin29(pn,vn,aN,H)-P.cap(:,j);ro=suffix30(pn+vn*H+.5*aN*H^2,vn+aN*H,P,j+1,H)/.1;
 else
  Uj=u(2:4)./sqrt(p.J);ur=norm(Uj);sp=norm(y+H*Uj)+G.c*H*(s*s+s*ur*H+ur*ur*H^2/3);delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));betaH=beta+delta;en=r0+dt+delta/sqrt(2);bt=betaH+G.D*sp;et=en+G.D*sp/sqrt(2);
  rq=min((G.smax-sp)/G.smax,(deg2rad(p.bodyDeg)-bt)/.1);rc=min((sqrt(2)-et)/.1,(deg2rad(p.cableDeg)-bt-angleEnergy33(et))/.1);
  bl=max(-1,R(3,3)-delta);az=u(1)/M*bl-p.g;ag=T/M*(bl-G.D*sp)-p.g;h=pg(3)-cg;h1=h+vg(3)*H+.5*az*H^2;v1=vg(3)+az*H;hg=quadMin29(0,vg(3),az,H)+h;rg=min([repmat((ag-1e-9)/p.g,3,1),h1/.1,(ag*h1-.5*min(v1,0)^2)/(.1*p.g)],[],2);
  ho=zeros(0,1);ro=ho;if ~isempty(P),bl=max(-1,P.n'*R(:,3)-delta);an=u(1)/M*bl-p.g*P.n(3);a1=T/M*(bl-G.D*sp)-p.g*P.n(3);vn=P.n'*vg;h=P.n'*(pg-P.O.p)-P.capEnd;h1=h+vn*H+.5*an*H^2;v1=vn+an*H;ho=quadMin29(0,vn,an,H)+h;ro=min([repmat((a1-1e-9)/p.g,3,1),h1/.1,(a1*h1-.5*min(v1,0)^2)/(.1*p.g)],[],2);end
 end
 % Physical angle margins have native cosine units, not radians.
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+angleEnergy33(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);mn10(ho),mn10(ro)];
end
end

function yes=isGeneral34(C)
yes=isfield(C,'general34')&&C.general34;
end
function [x,u,rr,ref,world,tag]=caseGeneral34(C,ic)
% Scenes only. The controller sees no case number, future reference or world.
[x,u,rr,ref,world,tag]=caseObs26(C,304);O=world(1);p=C.p;d=[1;0;0];speed=4;offs=[];
switch ic
 case 304,tag='HORIZONTAL_PASS';
 case 341,d=[.8;.6;.25];tag='OBLIQUE_PASS';
 case 342,d=[0;0;1];speed=3;tag='OVERHEAD_PASS';
 case 343,d=[.9;.4;.1];tag='MULTI_OBSTACLE_PASS';offs=[0 -1.4 1.8;0 3.0 -2.0;0 2.0 1.0];
 case 344,d=[.7;-.6;-.35];speed=3;tag='DESCENDING_OBLIQUE';x([3 15])=x([3 15])+5;
 otherwise,error('Unknown general test scene');
end
d=d/norm(d);v=speed*d;x(7:9)=v;x(16:18)=v;rr(1:3,1)=x(13:15);rr(1:3,2)=v;ref.rr=rr;
O.p=x(1:3)+11.2*d;world=O;
if ~isempty(offs),world=repmat(O,1,size(offs,2));for j=1:numel(world),world(j).p=O.p+offs(:,j);end;end
end
function [C,obs,activeID,ev]=update34(C,x,rr,obs,ids,activeID,geo,k,raw44,mode)
if nargin<9,raw44=[];end;if nargin<10,mode=0;end
% REV043: no previous obstacle may be inserted into the sensor snapshot.
% Old certificates may be reused ONLY for unchanged currently seen parts.
ev=struct('ok',true,'attempt',false,'changed',false,'reason','UNCHANGED','ms',0,'B0',NaN,'score',NaN,'N',0,'normalChange_deg',NaN,'plane35',zeros(0,9),'pruned44',0,'refreshSkipped44',false,'new53',false,'extendAttempt53',false,'extended53',false,'library53',false,'ranked53',[0 0 NaN NaN 0 0],'release49',[0 NaN NaN 0 0 0]);tt=tic;
old=isPre30(C);oldP=[];oldID=activeID;if old,oldP=C.SD29.P30;end
if ~(isfield(C,'local52')&&C.local52),[~,~,lb]=unseenBound27(C,x);if lb<0,ev.ok=false;ev.reason='CURRENT_SENSOR_DOMAIN_UNCERTIFIED';ev.ms=1000*toc(tt);return;end;end
if old
 [~,ix]=ismember(ids,activeID);new=any(ix==0);
 for i=1:numel(ix),if ix(i)>0&&~isequaln(obs(i),oldP.O(ix(i))),ev.ok=false;ev.reason='CHANGED_STATIC_OBJECT_UNSUPPORTED';ev.ms=1000*toc(tt);return;end;end
 % Project the certificate onto exactly the remaining observed parts. A
 % common witness for all old rows also satisfies any subset of those rows.
 if ~new,P=oldP;P.O=obs;P.sep=P.sep(ix);C.SD29.P30=P;activeID=ids;end
else,new=~isempty(ids);end
ev.new53=new;
% No obstacle left: try the existing physical-only terminal set immediately.
% If it does not admit the state, retain only the physical prefix, not any
% disappeared obstacle or its separating plane.
if old&&~new&&isempty(obs)
 % Only a fully certified physical terminal set may replace the incumbent.
 [Ct,ok,ev.release49]=releasePhysical49(C,x,rr);
 if ok,C=Ct;activeID=[];ev.reason='CURRENT_EMPTY_PHYSICAL_TERMINAL';end
 ev.ms=1000*toc(tt);return;
end
refresh=old&&~new&&~isempty(obs)&&C.SD29.phase30>C.SD29.P30.N&&mod(k-1,max(1,round(.25/C.H)))==0;
if refresh&&nominalSafe42(C,x,rr,raw44,mode),refresh=false;ev.refreshSkipped44=true;ev.reason='BOX_OPTIMUM_CERTIFIED';end
if new||refresh
 ev.attempt=true;
 % First test a DIRECT current-state certificate which passes the nominal
 % itself. No attitude trajectory or future reference is needed in this test.
 % Extend the SAME common witness when new rows can be added. No restart
 % of the attitude prefix, no additional hypothetical motion or reference score.
 phase=1;extended=false;
 [P,ok]=directNominal43(x,C,obs,geo,rr,raw44);direct=ok;
 if ~direct&&new&&old&&isfield(C,'local52')&&C.local52
  ev.extendAttempt53=true;
  [P,ok]=extendCurrent53(x,C,obs,ids,oldID,geo,rr);
  if ok,phase=C.SD29.phase30;extended=true;ev.extended53=true;end
 end
 if direct,why='DIRECT_ZERO_COST_CURRENT_CERTIFICATE';
 elseif extended,why='CURRENT_COMMON_CERTIFICATE_EXTENDED';
 elseif ~new&&isfield(C,'local52')&&C.local52
  % The existing certificate remains valid. Do not optimize a hypothetical
  % future attitude trajectory simply to improve a tracking score. The
  % same common safety filter still optimizes the actual input this tick.
  why='CURRENT_CERTIFICATE_RETAINED_NO_DIRECT_NOMINAL';
 else
  limit44=Inf;if old&&~new,limit44=scorePlan34(x,C,C.SD29.P30,C.SD29.phase30,rr);end
  ev.library53=true;[P,ok,why,ev.pruned44,ev.ranked53]=makePlan34(x,C,obs,geo,rr,limit44);end
 ev.reason=why;if ok,ev.plane35=P.plane35;end
 if ok
  Cnew=C;Cnew.SD29.active=true;Cnew.SD29.pre30=true;Cnew.SD29.P30=P;Cnew.SD29.phase30=phase;Cnew.SD29.T=P.T;
  [~,valid]=jointCert34(x,Cnew,phase);ok=ok&&valid;
 end
 if ok
  change=new||~old||direct;
  if old&&~new&&~direct,change=P.score+0.10<scorePlan34(x,C,C.SD29.P30,C.SD29.phase30,rr);end
  if change
   if old,for i=1:numel(ids),ix=find(oldID==ids(i),1);if ~isempty(ix),v=acosd(max(-1,min(1,oldP.sep{ix}.n'*P.sep{i}.n)));if isnan(ev.normalChange_deg),ev.normalChange_deg=v;else,ev.normalChange_deg=max(ev.normalChange_deg,v);end;end;end;end
   C=Cnew;activeID=ids;ev.changed=true;ev.B0=P.B0;ev.N=P.N;ev.score=P.score;
  end
 elseif new,ev.ok=false;ev.reason=['ADMISSION_UNCERTIFIED:' why];end
end
if ev.ok,assert(isequal(activeID,ids),'Current part IDs differ');if isPre30(C),assert(isequaln(C.SD29.P30.O,obs)&&numel(C.SD29.P30.sep)==numel(obs),'Stale part in certificate');for jj=1:numel(obs),leaf=partLeaves45(C.SD29.P30.sep{jj});for kk=1:3,assert(isequaln(leaf{kk}.O,obs(jj)),'Stale separation geometry');if isfield(leaf{kk},'near39'),assert(isequaln(leaf{kk}.near39.O,obs(jj)),'Stale near geometry');end;end;end;end;end
ev.ms=1000*toc(tt);
end
function [P,ok,why,pruned44,rank53]=makePlan34(x,C,obs,geo,rr,limit44)
if nargin<6,limit44=Inf;end;pruned44=0;rank53=[0 0 NaN NaN 0 0];tbuild54=tic;
% Direction-neutral common prefix + terminal certificate, for any number of
% static objects. Candidate generation is finite, hence admission incomplete.
p=C.p;H=C.H;G=C.SD29;M=p.m+p.ml;[q,qd,R,y,pg,vg]=state33(x,C);
P=struct('N',0,'dwell',0,'T',NaN,'Aend',NaN,'eEnd',NaN,'dEnd',NaN,'B0',NaN,'axisIndex',0,'score',Inf);ok=false;why='NO_COMMON_CERTIFICATE_IN_LIBRARY';
% The only reference information used is the current desired position/rate.
vref=rr(1:3,2);f=vref(1:2);if norm(f)<1e-8,f=rr(1:2,1)-x(13:14);end;if norm(f)<1e-8,f=R(1:2,1);end;if norm(f)<1e-8,f=[1;0];end;f=f/norm(f);F=[f,[-f(2);f(1)]];
% Uniform headings in a basis formed from current reference; no world-axis
% special cases. Tilt levels are certificate-library choices, not limits.
angles=deg2rad(min(p.bodyDeg,p.cableDeg/2))*[.55,.90];bs=[R(:,3),[0;0;1]];
for bta=angles,for theta=(0:7)*pi/4,z=F*[cos(theta);sin(theta)];bs(:,end+1)=[sin(bta)*z;cos(bta)];end;end
cg=groundCap33(C);
% Constant-acceleration minimizer of the existing local tracking score.
tref=1.5;vr=rr(1:3,2);pr=rr(1:3,1)+p.m*p.L/M*[0;0;1]+tref*vr;
ades=(.5*tref^2*(pr-pg-tref*vg)+.2*tref*(vr-vg))/(.25*tref^4+.2*tref^2);
fdes=M*(ades+p.g*[0;0;1]);
if fdes(3)>0&&norm(fdes)>1e-10
 btarg=atan2(norm(fdes(1:2)),fdes(3));btarg=min(btarg,deg2rad(min(p.bodyDeg,p.cableDeg/2)));
 if norm(fdes(1:2))>1e-10,bs(:,end+1)=[sin(btarg)*fdes(1:2)/norm(fdes(1:2));cos(btarg)];end
end
% REV056: branch-and-bound on the ORIGINAL finite library. Only the
% inexpensive affine representative-motion score is evaluated for all
% descriptors. Tube, ground and obstacle geometry are built lazily.
% For the state-derived thrust, relax its value to the physical interval
% to obtain a lower bound; the actual original thrust is computed below.
D56={};desc56=zeros(0,5);ord56=0;
for ii=1:size(bs,2)
 bf=bs(:,ii);b0=R(:,3);ang=atan2(norm(cross16(b0,bf)),b0'*bf);axis=zeros(3,1);
 if ang>1e-10,axis=R'*cross16(b0,bf)/sin(ang);end
 if bf(3)<=0,continue;end
 if ang>1e-10,Nt=max(1,ceil(sqrt(ang*max(abs(p.J.*axis)./p.tauMax)/.55)/H));alpha=ang/(Nt*H)^2;else,Nt=0;alpha=0;end
 dw=unique([0,round(.4/H)]);ix56=zeros(1,numel(dw));
 % Preserve the original heading / thrust / dwell enumeration for ties.
 for id=1:numel(dw)
  dwell=dw(id);N=dwell+2*Nt;aa=[zeros(1,dwell),alpha*ones(1,Nt),-alpha*ones(1,Nt)];rate=[0,cumsum(H*aa)];pos=[0,cumsum(H*rate(1:end-1)+.5*H^2*aa)];l=min(pos(1:end-1),pos(2:end));r=max(pos(1:end-1),pos(2:end));
  Rf=R*rotArc15(axis,pos(end));mid=(pos(1:end-1)+pos(2:end))/2;ba=axisColumns55(R,axis,[mid,pos(end)]);
  bt56=Rf(:,3);if N==0,bt56=R(:,3);end;[aa56,bb56,cc56]=scoreQuadratic56(pg,vg,C,rr,ba(:,1:N),bt56);
  D56{end+1}=struct('N',N,'heading',ii,'dwell',dwell,'aa',aa,'rate',rate,'pos',pos,'l',l,'r',r,'axis',axis,'ang',ang,'bf',bf,'Rf',Rf,'ba',ba,'qscore',[aa56 bb56 cc56]);ix56(id)=numel(D56);
 end
 for margin=[0,1.08,1.15]
  for id=1:numel(dw)
   ord56=ord56+1;Qd=D56{ix56(id)};co=Qd.qscore;T=min(p.Tmax,max(p.Tmin,max(margin,1)*M*p.g/bf(3)));
   if margin==0
    tu=p.Tmax;tl=max(0,p.Tmin);den56=bf(3)-.0001-G.D*(norm(y)+.0001);
    if den56>0,areq56=max(1e-6,.5*min(vg(3),0)^2/max(1e-6,min(pg(3)-cg)));tl=min(tu,max([tl,M*(p.g+areq56)/den56,bf'*fdes])-1e-10*(1+tu));end;tl=max(tl,max(0,p.Tmin));
    if co(1)>0,Ts=min(tu,max(tl,-co(2)/(2*co(1))));else,Ts=tl;if co(2)<0,Ts=tu;end;end
   else,Ts=T;end
   lb=(co(1)*Ts+co(2))*Ts+co(3);
   % Conservative arithmetic padding; this is a score bound, not a safety tolerance.
   pad=1e-9*(1+abs(co(1))*p.Tmax^2+abs(co(2))*p.Tmax+abs(co(3)));
   desc56(end+1,:)=[lb-pad,ord56,ix56(id),margin,T];
  end
 end
end
rank53(1)=size(desc56,1);rank53(3)=1000*toc(tbuild54);rank53(4)=0;
[~,order56]=sortrows(desc56,[1 2]);cache56=cell(size(D56));state56=zeros(size(D56));best56=Inf;bestID56=Inf;
for kkord56=1:numel(order56)
 kk56=order56(kkord56);d56=desc56(kk56,:);if d56(1)>best56||d56(1)+.10>=limit44,pruned44=pruned44+numel(order56)-kkord56+1;break;end
 tb56=tic;id=d56(3);margin=d56(4);T=d56(5);D=D56{id};N=D.N;axis=D.axis;l=D.l;r=D.r;
 if state56(id)<0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 if state56(id)>0,Q=cache56{id};rank53(6)=rank53(6)+1;
 else
  Q=struct('O',obs,'T',T,'N',N,'dwell',D.dwell,'axisIndex',D.heading,'geo',geo,'joint33',true,'arc',abs(diff(D.pos)),'Y',(sqrt(p.J).*axis)*D.rate,'sep',{{}},'angle33',D.ang);
  gy=cross16(axis,p.J.*axis);w2lo=min(D.rate(1:end-1).^2,D.rate(2:end).^2);w2hi=max(D.rate(1:end-1).^2,D.rate(2:end).^2);Q.tau=(p.J.*axis)*D.aa+gy*((w2lo+w2hi)/2);Q.defect=norm(gy./sqrt(p.J))*(w2hi-w2lo)/2;
  rank53(5)=rank53(5)+1;
  if any(any(abs(Q.tau)>p.tauMax+1e-12)),state56(id)=-1;rank53(3)=rank53(3)+1000*toc(tb56);continue;end
  yn=vecnorm(Q.Y,2,1);Q.e=zeros(1,N+1);Q.e(1)=norm(y)+.0001;Q.d=zeros(1,N+1);Q.d(1)=.0001;Q.en=zeros(1,N+1);
  for j=1:N,Q.e(j+1)=exp(2*G.c*H*max(yn(j),yn(j+1)))*(Q.e(j)+H*Q.defect(j));Q.d(j+1)=Q.d(j)+H*Q.e(j+1)/sqrt(min(p.J));end
  Q.zmin=arcmin33(R,[0;0;1],axis,l,r);Q.betaMax=acos(max(-1,min(1,Q.zmin)))+chord33(Q.d(2:end));Q.eEnd=Q.e(end);Q.dEnd=Q.d(end);
  Q.R=cat(3,R,D.Rf);Q.pos55=D.pos;Q.coneAxis=-D.ba;cache56{id}=Q;state56(id)=1;
 end
 Q.T=T;bf=D.bf;
 if margin==0
  den=bf(3)-Q.d(end)-G.D*Q.e(end);if den<=0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
  areq=max(1e-6,.5*min(vg(3),0)^2/max(1e-6,min(pg(3)-cg)));
  T=max([p.Tmin,M*(p.g+areq)/den,bf'*fdes]);if T>p.Tmax,rank53(3)=rank53(3)+1000*toc(tb56);continue;end;Q.T=T;
 end
 if T<=0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.en(1)=energy33(q,qd,R,T,p)+.0001;Q.en(2:end)=Q.en(1)+cumsum((Q.arc+H*Q.e(2:end)/sqrt(min(p.J)))/sqrt(2));
 tail=G.D*Q.eEnd;Rf=Q.R(:,:,end);bf=Rf(:,3);bt=tilt33(Rf)+chord33(Q.dEnd)+tail;en=Q.en(end)+tail/sqrt(2);ag=T/M*(bf(3)-Q.dEnd-tail)-p.g;
 if Q.eEnd>G.smax||ag<1e-9||bt>deg2rad(p.bodyDeg)||en>sqrt(2)||bt+angleEnergy33(en)>deg2rad(p.cableDeg)||any(Q.betaMax>deg2rad(p.bodyDeg))||any(Q.betaMax+acos(max(-1,min(1,1-Q.en(2:end).^2)))>deg2rad(p.cableDeg)),rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.pa=T/M*(-Q.coneAxis(:,1:N))-p.g*[0;0;1];Q.coneRadius=zeros(1,N+1);Q.at=T/M*bf-p.g*[0;0;1];at55=Q.at;if N==0,at55=T/M*R(:,3)-p.g*[0;0;1];end
 Q.score=scoreFromState55(pg,vg,C,Q,1,rr,at55);
 assert(Q.score>=d56(1),'REV056 score lower bound invalid');
 if ~(Q.score+.10<limit44)||~isfinite(Q.score)||Q.score>best56||(Q.score==best56&&d56(2)>=bestID56),pruned44=pruned44+1;rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.coneRadius(1:N)=min(pi,Q.arc/2+chord33(Q.d(2:end))+acos(max(-1,min(1,1-Q.en(2:end).^2))));Q.coneAxis(:,end)=-bf;Q.coneRadius(end)=min(pi,chord33(Q.dEnd)+tail+angleEnergy33(en));Q.axis35=axis;Q.l35=l;Q.r35=r;
 rank53(3)=rank53(3)+1000*toc(tb56);tg56=tic;
 az=T/M*max(-1,Q.zmin-Q.d(2:end))-p.g;caps=cap36(C,[],[0;0;1],Q.coneAxis,Q.coneRadius);
 Q.Ground=finishScalar34(scalarPlan34(N,az,caps(:,end),ag),H);Q.Ground.cap=caps(:,1:N);B0=min(suffix30(pg(3),vg(3),Q.Ground,1,H));if B0<1e-6,rank53(4)=rank53(4)+1000*toc(tg56);continue;end
 rank53(2)=rank53(2)+1;[pp,vv]=nominal34(pg,vg,Q,1,H);good=true;Q.Aend=ag;
 for o=1:numel(obs)
  O=obs(o);[Z,bb,found]=plane34(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr);if ~found,good=false;break;end;Q.sep{o}=Z;B0=min(B0,bb);Q.Aend=min(Q.Aend,Z.Aend);
 end
 if good,Q.R=rotationBatch55(R,axis,Q.pos55);Q=rmfield(Q,'pos55');Q.B0=B0;P=Q;ok=true;why='COMMON_CERTIFICATE_ADMITTED';best56=Q.score;bestID56=d56(2);end
 rank53(4)=rank53(4)+1000*toc(tg56);
end
tgeom54=tic;
if ok
 % Optimize continuous normals once, only for the best admitted common motion.
 % No alteration of the common motion, energy budget or input cost.
 P.plane35=zeros(numel(obs),9);P.B0=min(suffix30(pg(3),vg(3),P.Ground,1,H));P.Aend=P.Ground.Aend;
 for oo=1:numel(obs)
  if isGenerated39(C)&&(isfield(P.sep{oo},'near39')||(isfield(C,'local52')&&C.local52))
   W=P.sep{oo};if isfield(W,'near39'),B=min(CBF_REV039_PREFIX_RESERVE(W,pg,vg,1,H));else,B=min(suffix30(W.n'*(pg-W.O.p),W.n'*vg,W,1,H));end
   log35=[B,B,0,0,0,NaN,W.Aend,W.Aend];
  else,[W,B,log35]=refinePlane35(C,P,obs(oo),pg,vg,P.sep{oo});end;P.sep{oo}=W;P.B0=min(P.B0,B);P.Aend=min(P.Aend,W.Aend);P.plane35(oo,:)=[oo,log35];
 end
end
rank53(4)=rank53(4)+1000*toc(tgeom54);
end
function P=scalarPlan34(N,a,cap,A)
P=struct('N',N,'a',a,'cap',repmat(cap,1,N),'capEnd',cap,'Aend',A);P.dv=zeros(1,N+1); % assigned in finishScalar34 with explicit H.
end
function P=finishScalar34(P,H)
P.dv=[0,cumsum(H*P.a)];P.dp=[0,cumsum(H*P.dv(1:end-1)+.5*H^2*P.a)];
end
function [pp,vv]=nominal34(p,v,P,j,H)
if j>P.N,pp=p;vv=v;return;end;A=P.pa(:,j:P.N);N=size(A,2);vv=[v,v+H*cumsum(A,2)];pp=[p,p+cumsum(H*vv(:,1:N)+.5*H^2*A,2)];
end
function s=scorePlan34(x,C,P,j,rr)
[~,~,~,~,p,v]=state33(x,C);at=P.at;if j>P.N,RR=rotation03(x(4:6));at=P.T/(C.p.m+C.p.ml)*RR(:,3)-C.p.g*[0;0;1];end;s=scoreFromState55(p,v,C,P,j,rr,at);
end
function [Z,B,ok]=plane34(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr,j0)
if nargin<14,j0=1;end
% Each object gets its own separating direction, but all share Q's input.
H=C.H;p=C.p;M=p.m+p.ml;Z=[];B=-Inf;ok=false;at=Q.at;tail=C.SD29.D*Q.eEnd;bf=Q.R(:,3,end);
% Closest points on representative path and a bounded set of tail times.
% These are candidate generators only; analytic suffix below is decisive.
pts=pp-O.p;t=[.25,.5,1,1.5,2,3,4];pts=[pts,pp(:,end)-O.p+vv(:,end)*t+.5*at*t.^2];
[~,ord]=sort(sum(pts.^2,1));ord=ord(1:min(5,numel(ord)));base=[pg-O.p,pts(:,ord),at];
if norm(at)>1e-9,a=at/norm(at);pr=base(:,1)-a*(a'*base(:,1));base=[base,pr+.1*norm(pr)*a,pr+.4*norm(pr)*a,pr+norm(pr)*a];end
% Try nearest path normals and their positive-acceleration perturbations.
if isGenerated39(C)&&isfield(C,'local52')&&C.local52
 % Batched evaluation of the SAME single-plane library. Materialize only
 % the selected complete plane, with the original scalar evaluator.
 nb=sqrt(sum(base.^2,1));N55=base(:,nb>=1e-10)./nb(nb>=1e-10);
 b55=planeBatch55(C,Q,O,R,axis,l,r,pg,vg,geo,N55,j0);
 ii55=find(b55>=1e-6-1e-10);[~,order55]=sortrows([-b55(ii55),ii55],[1 2]);
 for k55=reshape(ii55(order55),1,[])
  [W0,b]=planeValue35(C,Q,O,R,axis,l,r,pg,vg,geo,N55(:,k55),j0);
  if isfinite(b)&&b>=1e-6,Z=W0;B=b;ok=true;break;end
 end
else
 for i=1:size(base,2)
  n=base(:,i);if norm(n)<1e-10,continue;end;n=n/norm(n);A=Q.T/M*(n'*bf-Q.dEnd-tail)-p.g*n(3);if A<=1e-9,continue;end
  [W0,b]=planeValue35(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0);if b>B&&b>=1e-6,B=b;Z=W0;ok=true;end
 end
end
if isGenerated39(C)
 [W39,b39]=prefixPlane39(C,Q,O,R,axis,l,r,pg,vg,geo,rr,j0);
 if ~isempty(W39)&&b39>=1e-6&&b39>B,Z=W39;B=b39;ok=true;end
end
end
function [lo,hi]=qrange34(n,deg)
% Exact extrema of n'q over unit q with angle(q,-e3)<=deg.
a=acos(max(-1,min(1,-n(3))));th=deg2rad(deg);hi=cos(max(0,a-th));lo=cos(min(pi,a+th));
end
function ss=eta34(C,O,n)
% Valid fixed PW scalar; maximizes projected bound at worst shape support.
[lo,hi]=qrange34(n,C.p.cableDeg);o=sqrt(n'*O.Q*n);ss=zeros(3,1);for k=1:3,g=C.parts(k);ri=sqrt(g.base(1,1)+g.d*max(lo^2,hi^2));ss(k)=o/(o+ri);end
end
function [B,ok,seed,meta]=jointCert34(x,C,j)
% Common exact-model family: angles, ground and every admitted object.
if isGenerated39(C)&&(~isPre30(C)||j>C.SD29.P30.N),[B,ok,seed,meta]=CBF_REV039_TERMINAL_EVAL('member',x,C);return;end
p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=state33(x,C);s=norm(y);beta=tilt33(R);cg=groundCap33(C);P=[];if isPre30(C),P=G.P30;T=P.T;else,T=C.J33T;end
if T<=0,B=-ones(5,1);if ~isempty(P),B=-ones(5+3*numel(P.O),1);end;ok=false;seed=[];meta=zeros(0,6);return;end
r=energy33(q,qd,R,T,p);bo=zeros(0,1);meta=zeros(0,6);
if ~isempty(P)&&j<=P.N
 ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);bb=P.betaMax(j);cc=bb+angleEnergy33(P.en(j+1));bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-cc;bg=suffix30(pg(3),vg(3),P.Ground,j,H);okTube=ee<=P.e(j)+1e-10&&dd<=P.d(j)+1e-10&&r<=P.en(j)+1e-10;seed=[T;P.tau(:,j)];
 for i=1:numel(P.sep),W=P.sep{i};if isGenerated39(C)&&isfield(W,'near39'),b=CBF_REV039_PREFIX_RESERVE(W,pg,vg,j,H);else,b=suffix30(W.n'*(pg-W.O.p),W.n'*vg,W,j,H);end;bo=[bo;b];meta=[meta;W.n'*(pg-W.O.p)-W.capEnd,b,repmat([W.Aend,ee,dd,T],3,1)];end
else
 delta=G.D*s;bb=beta+delta;er=r+delta/sqrt(2);bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-bb-angleEnergy33(er);ag=T/M*(R(3,3)-delta)-p.g;cg=cap36(C,[],[0;0;1],-R(:,3),delta+angleEnergy33(er));bg=brake33(pg(3)-cg,vg(3),ag);okTube=s<=G.smax+1e-10&&er<=sqrt(2)&&ag>=1e-9;seed=[T;-p.J.*x(10:12)/H];
 if ~isempty(P),for i=1:numel(P.sep),W=P.sep{i};A=T/M*(W.n'*R(:,3)-delta)-p.g*W.n(3);ce=cap36(C,W,W.n,-R(:,3),delta+angleEnergy33(er));h=W.n'*(pg-W.O.p)-ce;b=brake33(h,W.n'*vg,A);bo=[bo;b];meta=[meta;h,b,repmat([A,s,0,T],3,1)];okTube=okTube&&A>=1e-9;end;end
end
B=[bq;bc;bg;bo];ok=okTube&&all(isfinite(B))&&all(B>=-1e-9)&&T>=p.Tmin&&T<=p.Tmax;
end
function [g,hm,diagRows]=jointGate34(E,U)
if isGenerated39(E.C)
 if isPre30(E.C)&&E.C.SD29.phase30<=E.C.SD29.P30.N,[g,hm,diagRows]=gatePrefix41(E,U,false);else,[g,hm,diagRows]=CBF_REV039_TERMINAL_EVAL('rows',E,U);end;return;end
C=E.C;p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=state33(E.x,C);s=norm(y);beta=tilt33(R);cg=groundCap33(C);P=[];j=1;no=0;if isPre30(C),P=G.P30;T=P.T;j=G.phase30;no=3*numel(P.sep);else,T=C.J33T;end
ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);diagRows=nan(4,2,N);
flex=isfield(E,'nextT37')&&(isempty(P)||j>P.N);if flex,Ts=E.nextT37;assert(numel(Ts)==N,'Certificate parameter/candidate size');else,Ts=repmat(T,1,N);end
for l=1:N
 T=Ts(l);if ~isfinite(T)||T<=0,continue;end;r0=energy33(q,qd,R,T,p);
 u=U(:,l);m=inputMargin06(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),guard29('box',u,E.x);if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 if u(1)<0,continue;end;ho=zeros(0,1);ro=ho;
 if ~isempty(P)&&j<=P.N
  ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);f=exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1))));ep=f*(ee+H*(norm((u(2:4)-P.tau(:,j))./sqrt(p.J))+P.defect(j)));dp=dd+H*ep/sqrt(min(p.J));en=energyBound37(r0,P.arc(j)+H*ep/sqrt(min(p.J)),H,u(1),T,p);
  betaH=acos(max(-1,min(1,P.zmin(j))))+chord33(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;hg=quadMin29(pg(3),vg(3),aZ,H)-P.Ground.cap(:,j);rg=suffix30(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  for i=1:numel(P.sep),W=P.sep{i};aN=u(1)/M*max(-1,W.bmin(j)-dp)-p.g*W.n(3);pn=W.n'*(pg-W.O.p);vn=W.n'*vg;ho=[ho;quadMin29(pn,vn,aN,H)-W.cap(:,j)];ro=[ro;suffix30(pn+vn*H+.5*aN*H^2,vn+aN*H,W,j+1,H)/.1];end
 else
  Uj=u(2:4)./sqrt(p.J);ur=norm(Uj);sp=norm(y+H*Uj)+G.c*H*(s*s+s*ur*H+ur*ur*H^2/3);delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));betaH=beta+delta;en=energyBound37(r0,delta,H,u(1),T,p);bt=betaH+G.D*sp;et=en+G.D*sp/sqrt(2);rq=min((G.smax-sp)/G.smax,(deg2rad(p.bodyDeg)-bt)/.1);rc=min((sqrt(2)-et)/.1,(deg2rad(p.cableDeg)-bt-angleEnergy33(et))/.1);
  if flex,rq=min([rq,(T-max(p.Tmin,M*p.g))/E.scale(1),(p.Tmax-T)/E.scale(1)]);end
  [hg,rg]=brakeGate36(C,[],[0;0;1],pg(3),vg(3),R(:,3),delta,sp,en,et,u(1),T);
  if ~isempty(P),for i=1:numel(P.sep),W=P.sep{i};if flex&&isfield(E,'nextNormals38'),W.n=E.nextNormals38(:,i,l);end;[hh,rr]=brakeGate36(C,W,W.n,W.n'*(pg-W.O.p),W.n'*vg,R(:,3),delta,sp,en,et,u(1),T);ho=[ho;hh];ro=[ro;rr];end;end
 end
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+angleEnergy33(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);mn10(ho),mn10(ro)];
end
end
function [hh,rr]=brakeGate34(h,v,b,delta,sp,U,T,M,grav,H,D,g)
bl=max(-1,b-delta);a=U/M*bl-grav;A=T/M*(bl-D*sp)-grav;h1=h+v*H+.5*a*H^2;v1=v+a*H;hh=quadMin29(0,v,a,H)+h;rr=min([repmat((A-1e-9)/g,3,1),h1/.1,(A*h1-.5*min(v1,0)^2)/(.1*g)],[],2);
end

function [W,B]=planeValue35(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0)
if nargin<12,j0=1;end
% Unit normal from caller; direct exact arc/support/PW projection certificate.
p=C.p;M=p.m+p.ml;H=C.H;W=[];B=-Inf;
if any(~isfinite(n))||abs(norm(n)-1)>1e-10,return;end
A=Q.T/M*(n'*Q.R(:,3,end)-Q.dEnd-C.SD29.D*Q.eEnd)-p.g*n(3);
if ~isfinite(A)||A<=1e-9,return;end
ss=eta34(C,O,n);W=struct('n',n,'O',O,'ss',ss,'geo',geo);caps=cap36(C,W,n,Q.coneAxis,Q.coneRadius);bm=arcmin33(R,n,axis,l,r);a=Q.T/M*max(-1,bm-Q.d(2:end))-p.g*n(3);
W=finishScalar34(scalarPlan34(Q.N,a,caps(:,end),A),H);W.cap=caps(:,1:Q.N);W.n=n;W.O=O;W.ss=ss;W.geo=geo;W.bmin=bm;
B=min(suffix30(n'*(pg-O.p),n'*vg,W,j0,H));if ~isfinite(B),B=-Inf;end
end
function [W,B,log35]=refinePlane35(C,Q,O,pg,vg,W0)
% Continuous 2D local optimization on S^2. No discrete normal quantization.
% The original admitted normal is the feasible incumbent of this optimization.
% Candidate normals are certificate parameters, NOT applied control inputs.
% All candidate plane margins are recomputed analytically for the SAME motion.
tt=tic;n0=W0.n;[~,ix]=min(abs(n0));a=zeros(3,1);a(ix)=1;a=a-n0*(n0'*a);a=a/norm(a);V=[a,cross16(n0,a)];
W=W0;B=min(suffix30(n0'*(pg-O.p),n0'*vg,W0,1,C.H));before=B;count=0;ef=0;
% fminsearch starts with a useful simplex at z=[1;1]. The chart scale 0.5
% is only numerical conditioning; every finite tangent vector is permitted.
% Hard certificate acceptance is independent of the search objective.
opt=optimset('Display','off','MaxIter',12,'MaxFunEvals',26,'TolX',1e-3,'TolFun',1e-5);
try,[~,~,ef]=fminsearch(@objective,[1;1],opt);catch,ef=-99;end
% Recompute final incumbent with the same certificate evaluator before use.
[WW,BB]=planeValue35(C,Q,O,Q.R(:,:,1),Q.axis35,Q.l35,Q.r35,pg,vg,W0.geo,W.n);
if ~isempty(WW)&&isfinite(BB)&&BB>=1e-6&&BB>=before-1e-12,W=WW;B=BB;else,W=W0;B=before;end
ang=acosd(max(-1,min(1,W.n'*n0)));log35=[before,B,ang,count,1000*toc(tt),ef,W0.Aend,W.Aend];
 function val=objective(z)
  count=count+1;w=n0+V*(.5*(z(:)-1));n=w/norm(w);
  [ww,bb]=planeValue35(C,Q,O,Q.R(:,:,1),Q.axis35,Q.l35,Q.r35,pg,vg,W0.geo,n);
  if isempty(ww)||~isfinite(bb),val=1e6;return;end
  val=-bb;
  if bb>=1e-6&&bb>B+1e-12,W=ww;B=bb;end
 end
end


function cap=cap36(C,W,n,axis,radius)
% Project exact sphere/cable-ellipsoid shapes through a certified cable cone.
% axis is the unit CENTER of the cone for q (negative thrust direction).
% Intersect scalar extrema with the physical cable cone. No shape shrinkage.
% H06 uses one fixed valid PW scalar per part for every stage of this certificate.
p=C.p;k=p.m*p.L/(p.m+p.ml);[lo0,hi0]=qrange34(n,p.cableDeg);
rad=min(pi,max(0,radius));a=acos(max(-1,min(1,n'*axis)));
lo=max(lo0,cos(min(pi,a+rad)));hi=min(hi0,cos(max(0,a-rad)));
% Empty projected intersection is inconsistent with physical membership.
% Use the larger physical cone for numerical extension, never a smaller cap.
bad=lo>hi;lo(bad)=lo0;hi(bad)=hi0;cap=zeros(3,numel(rad));
if ~isempty(W),o=n'*W.O.Q*n;end
for i=1:3
 g=C.parts(i);z=[lo;hi];r2=g.base(1,1)+g.d*z.^2;
 if isempty(W),off=sqrt(r2);
 elseif W.geo==1,off=sqrt(r2)+sqrt(o)+p.clear;
 else,ss=W.ss(i);sig=1+p.clear/(g.amin+W.O.amin);off=sig*sqrt(((1-ss)*o+ss*r2)/(ss*(1-ss)));end
 % convex support-plus-centre on scalar interval: maximum at an endpoint.
 cap(i,:)=max((g.s-k)*z+off,[],1)+1e-6;
end
end
function [hh,rr]=brakeGate36(C,W,n,pos,v,b,delta,sp,en,et,U,T)
% Dynamic terminal shape cap: use actual b at tick start, not a fixed
% additional cone constraint. Under the existence input the next cable
% cone is contained in the present cone by the angular budget contraction.
p=C.p;H=C.H;M=p.m+p.ml;D=C.SD29.D;bl=max(-1,n'*b-delta);
a=U/M*bl-p.g*n(3);A=T/M*(bl-D*sp)-p.g*n(3);
ch=cap36(C,W,n,-b,delta+angleEnergy33(en));
cn=cap36(C,W,n,-b,delta+D*sp+angleEnergy33(et));
h1=pos+v*H+.5*a*H^2-cn;v1=v+a*H;hh=quadMin29(pos,v,a,H)-ch;
if A>0,bd=h1-.5*min(v1,0)^2/A;else,bd=-1e6*ones(3,1);end
% Distance-form residual avoids accepting a large distance error merely
% because A is small. Exact feasible set is unchanged for positive A.
rr=min([repmat((A-1e-9)/p.g,3,1),h1/.1,(A*h1-.5*min(v1,0)^2)/(.1*p.g),bd/.1],[],2);
end

function r=energyBound37(r0,ell,H,U,T,p)
% For a=q+b, a'qdot=b'qdot. |b'qdot| <= sqrt(T/(mL))*r^2.
% rdot <= ||bdot||/sqrt(2)+|1-U/T|*sqrt(T/(mL))*r/2.
% Both bounds hold at every t in [0,H]; use the tighter bound. At U=T
% they coincide exactly with the existing certificate existence proof.
v=r0+ell/sqrt(2);d=abs(U-T)*H/sqrt(2*p.m*p.L*T);a=abs(U-T)*H/(2*sqrt(p.m*p.L*T));
r=min(v+d,v*exp(min(a,700)));
% exp overflow cannot create a falsely small bound; if a>700 use additive.
if a>700,r=v+d;end
end
function C=commitT37(C,T)
% Commit ONLY the certified parameter, not an actual future input.
% Stored prefix data are no longer used in the terminal phase.
if isPre30(C)
 assert(C.SD29.phase30>C.SD29.P30.N,'Cannot modify prefix certificate thrust');C.SD29.P30.T=T;
else,C.J33T=T;end
end
function C=endCert37(E)
C=E.C;if isfield(E,'earlyExit41')&&E.earlyExit41,C.SD29.phase30=C.SD29.P30.N+1;end;if isfield(E,'nextT37'),C=commitT37(C,E.nextT37);end;if isfield(E,'nextNormals38'),C=commitNormals38(C,E.nextNormals38);end;if isfield(E,'nextSchedules39'),C=commitSchedules39(C,E.nextSchedules39);end
end


function [N,V]=normalChart38(C)
% Numerical chart around each incumbent unit normal. No change in geometry.
P=C.SD29.P30;N=zeros(3,numel(P.sep));V=zeros(3,2,numel(P.sep));
for i=1:numel(P.sep)
 n=P.sep{i}.n;N(:,i)=n;[~,ix]=min(abs(n));a=zeros(3,1);a(ix)=1;a=a-n*(n'*a);a=a/norm(a);V(:,:,i)=[a,cross16(n,a)];
end
end
function N=decodeNormals38(N0,V,z)
% Zero chart vector reproduces the old witness exactly (no roundoff change).
assert(all(isfinite(z(:))),'Nonfinite normal coordinates');N=repmat(N0,1,1,size(z,2));for j=1:size(z,2),for i=1:size(N0,2)
 w=z(2*i-1:2*i,j);if any(w~=0),n=N0(:,i)+V(:,:,i)*w;N(:,i,j)=n/norm(n);end
end;end
end
function C=commitNormals38(C,N)
% Only a terminal certificate parameter changes. Prefix data no longer used.
assert(isPre30(C)&&C.SD29.phase30>C.SD29.P30.N,'Cannot change a prefix normal');
P=C.SD29.P30;assert(size(N,2)==numel(P.sep)&&all(isfinite(N(:))));
for i=1:numel(P.sep),assert(abs(norm(N(:,i))-1)<1e-10);P.sep{i}.n=N(:,i);end
C.SD29.P30=P;
end
function yes=isGenerated39(C)
yes=isfield(C,'generated39')&&C.generated39;
end
function m=scheduleCount39(W)
m=0;if isfield(W,'ticks39'),m=W.ticks39;end
end
function C=commitSchedules39(C,W)
assert(isPre30(C)&&C.SD29.phase30>C.SD29.P30.N);assert(numel(W)==numel(C.SD29.P30.sep));C.SD29.P30.sep=W;
end
function [W,B]=prefixPlane39(C,Q,O,R,axis,l,r,pg,vg,geo,rr,j0)
if nargin<12,j0=1;end
% One geometric near/tail pair. All inputs, including prefix and tail,
% are common to every obstacle. Only certificate parameters are different.
W=[];B=-Inf;p=C.p;M=p.m+p.ml;H=C.H;bf=Q.R(:,3,end);rad=chord33(Q.dEnd)+C.SD29.D*Q.eEnd;
% Near normal from current relative COM; actual part geometry in all bounds.
n0=pg-O.p;if norm(n0)<1e-9,return;end;n0=n0/norm(n0);
n1=rr(1:3,2);if norm(n1)<1e-9,n1=vg;end;if norm(n1)<1e-9,n1=Q.at;end;if norm(n1)<1e-9,return;end;n1=n1/norm(n1);
if norm(n1-n0)<1e-5,return;end
V1=direction(n1);A=V1.Aend;if A<0,return;end;V0=direction(n0);
% No time schedule: evaluate the projected prefix endpoint in the
% state-dependent pair set. The same formula is used at every subsequent tick.
V1.near39=V0;V1.ticks39=0;BB=CBF_REV039_PREFIX_RESERVE(V1,pg,vg,j0,H);B=min(BB);if all(isfinite(BB))&&B>=1e-6,W=V1;end
 function V=direction(n)
  z=max(-1,min(1,n'*bf));az=acos(z);bl=z*cos(rad)-sqrt(max(0,1-z*z))*sin(rad);if az+rad>=pi,bl=-1;end
  aend=Q.T/M*bl-p.g*n(3); % exact spherical bound for terminal
  bm=arcmin33(R,n,axis,l,r);aa=Q.T/M*max(-1,bm-Q.d(2:end))-p.g*n(3);G=struct('n',n,'O',O,'ss',eta34(C,O,n),'geo',geo);caps=cap36(C,G,n,Q.coneAxis,Q.coneRadius);
  V=finishScalar34(scalarPlan34(Q.N,aa,caps(:,end),aend),H);V.cap=caps(:,1:Q.N);V.n=n;V.O=O;V.ss=G.ss;V.geo=geo;V.bmin=bm;
 end
end

function row=auditGenerated39(C)
% Before flight and outside online timing. Fail fast on generated wiring or
% polynomial/batch mismatch. No access to future reference or obstacle data.
t=tic;p=C.p;H=C.H;[x,up,rr]=case07(C,1);D=C.D25;C.J33T=jointT33(p);C.SD29.active=false;E=struct('C',C,'x',x,'rr',rr,'center',D.center,'scale',D.scale);
U=D.center+D.scale.*[.10 -.35 .45; .12 -.27 .33; -.22 .18 -.17; .14 .29 -.12];R=residual06(x,U,p,H,rr,C.gain{:});RG=CBF_REV039_D1_RESIDUAL(x,U,p,H,rr,C.gain{:});e1=max(abs(R(:)-RG(:))./(1+abs(R(:))));
E.Dpoly25=fitD25(E);RP=CBF_REV039_D1_POLY(E,U);e2=max(abs(RP(:)-R(:))./(1+abs(R(:))));[~,JP]=CBF_REV039_D1_POLY(E,U(:,1));JR=jacResidual06(x,U(:,1),diag(E.scale),p,H,rr,C.gain{:});e3=max(abs(JP(:)-JR(:))./(1+abs(JR(:))));
E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);[gb,hb]=CBF_REV039_TERMINAL_EVAL('rows',E,U);e4=0;for j=1:size(U,2),[gs,hs]=CBF_REV039_TERMINAL_EVAL('rows',E,U(:,j));e4=max([e4;abs(gs-gb(:,j));abs(hs-hb(:,j))]);end
[ex41,nb41,ns41,nr41,w41]=auditTerminal41(C);e4=max(e4,ex41);auditDynamic42();auditSnapshot43(C);assert(all(isfinite([e1 e2 e3 e4]))&&max([e1 e2 e3])<1e-7&&e4<1e-7,'REV041 generated numerical preflight failed');row={e1,e2,e3,e4,1000*toc(t),nb41,ns41,nr41,w41};
end

% ===== EMBEDDED GENERATED NUMERIC KERNELS (REV039 equations) =====

function [r,J]=CBF_REV039_D1_POLY(E,U)
z=(U-E.center)./E.scale;
if nargout>1,[V,dV]=emit40_d1_poly_basisD25(z);r=E.Dpoly25*V;J=E.Dpoly25*dV;else,r=E.Dpoly25*emit40_d1_poly_basisD25(z);end
end

function [V,dV]=emit40_d1_poly_basisD25(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));n=zeros(size(t));
L=[o;t;t.^2;t.^3];Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
N=size(z,2);V=reshape(reshape(Q,10,1,N).*reshape(L,1,4,N),40,N);
if nargout>1
 assert(N==1,'D polynomial Jacobian expects one point');dV=zeros(40,4);
 dV(:,1)=reshape(Q*[0,1,2*t,3*t^2],40,1);
 dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];
 for k=1:3,dV(:,k+1)=reshape(dQ(:,k)*L.',40,1);end
end
end


function [r,jet,v,vs]=CBF_REV039_D1_RESIDUAL(x,u,p,H,rr,F,F2,F4) %#ok<INUSD>
% Generated-style fixed derivative evaluator, one or multiple input columns.
[P,Q,y1,y2]=emit40_d1_residual_jet16(x,u,p); %#ok<ASGLU>
N=size(u,2);D=reshape(P,3,7,N);jet=reshape(D(3,3:7,:),5,N)-rr(3,3:7)';
v=[jet(1,:);reshape(D(1:2,7,:),2,N)-rr(1:2,7);y2-rr(4,3)];
vs=[F2*(rr(1,1:6)'-reshape(D(1,1:6,:),6,N));F2*(rr(2,1:6)'-reshape(D(2,1:6,:),6,N));F4*(rr(4,1:2)'-[repmat(x(6),1,N);y1])];
r=[v(1,:)-F*(rr(3,1:2)'-x([15 18]));v(2:4,:)-vs];
end

function [P,Q,y1,y2]=emit40_d1_residual_jet16(x,u,p)
% EMITTED finite derivative DAG: Leibniz coefficients expanded offline.
% Physical-time derivatives, no numerical differentiation in time.
% u may be 4 x N (batch input sensitivity); nonconjugate operations.
N=size(u,2);T=u(1,:);R=emit40_d1_residual_rotation03(x(4:6));w0=repmat(x(10:12),1,N);l0=repmat(x(22:24),1,N);q0=repmat(x(19:21),1,N);
mu=p.m*p.L;M=p.m+p.ml;
r01=repmat(R(:,1),1,N);e1=zeros(3,1);e1(1)=1;
r02=repmat(R(:,2),1,N);e2=zeros(3,1);e2(2)=1;
r03=repmat(R(:,3),1,N);e3=zeros(3,1);e3(3)=1;
w1=(u(2:4,:)-(emit40_d1_residual_cross16(w0,p.J.*w0)))./p.J;
w2=(-(emit40_d1_residual_cross16(w0,p.J.*w1)+emit40_d1_residual_cross16(w1,p.J.*w0)))./p.J;
w3=(-(emit40_d1_residual_cross16(w0,p.J.*w2)+2*emit40_d1_residual_cross16(w1,p.J.*w1)+emit40_d1_residual_cross16(w2,p.J.*w0)))./p.J;
r11=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w0,e1));
r12=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w0,e2));
r13=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w0,e3));
r21=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w1,e1))+emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w0,e1));
r22=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w1,e2))+emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w0,e2));
r23=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w1,e3))+emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w0,e3));
r31=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w2,e1))+2*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w1,e1))+emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w0,e1));
r32=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w2,e2))+2*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w1,e2))+emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w0,e2));
r33=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w2,e3))+2*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w1,e3))+emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w0,e3));
r41=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w3,e1))+3*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w2,e1))+3*emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w1,e1))+emit40_d1_residual_rotMul16(r31,r32,r33,emit40_d1_residual_cross16(w0,e1));
r42=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w3,e2))+3*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w2,e2))+3*emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w1,e2))+emit40_d1_residual_rotMul16(r31,r32,r33,emit40_d1_residual_cross16(w0,e2));
r43=emit40_d1_residual_rotMul16(r01,r02,r03,emit40_d1_residual_cross16(w3,e3))+3*emit40_d1_residual_rotMul16(r11,r12,r13,emit40_d1_residual_cross16(w2,e3))+3*emit40_d1_residual_rotMul16(r21,r22,r23,emit40_d1_residual_cross16(w1,e3))+emit40_d1_residual_rotMul16(r31,r32,r33,emit40_d1_residual_cross16(w0,e3));
q1=emit40_d1_residual_cross16(l0,q0);
l1=-(T/mu).*(emit40_d1_residual_cross16(q0,r03));
q2=emit40_d1_residual_cross16(l0,q1)+emit40_d1_residual_cross16(l1,q0);
l2=-(T/mu).*(emit40_d1_residual_cross16(q0,r13)+emit40_d1_residual_cross16(q1,r03));
q3=emit40_d1_residual_cross16(l0,q2)+2*emit40_d1_residual_cross16(l1,q1)+emit40_d1_residual_cross16(l2,q0);
l3=-(T/mu).*(emit40_d1_residual_cross16(q0,r23)+2*emit40_d1_residual_cross16(q1,r13)+emit40_d1_residual_cross16(q2,r03));
q4=emit40_d1_residual_cross16(l0,q3)+3*emit40_d1_residual_cross16(l1,q2)+3*emit40_d1_residual_cross16(l2,q1)+emit40_d1_residual_cross16(l3,q0);
l4=-(T/mu).*(emit40_d1_residual_cross16(q0,r33)+3*emit40_d1_residual_cross16(q1,r23)+3*emit40_d1_residual_cross16(q2,r13)+emit40_d1_residual_cross16(q3,r03));
q5=emit40_d1_residual_cross16(l0,q4)+4*emit40_d1_residual_cross16(l1,q3)+6*emit40_d1_residual_cross16(l2,q2)+4*emit40_d1_residual_cross16(l3,q1)+emit40_d1_residual_cross16(l4,q0);
c0=(T.*(emit40_d1_residual_dot16(q0,r03))-mu*(emit40_d1_residual_dot16(q1,q1)))/M;
p2=q0.*c0-[0;0;p.g];
c1=(T.*(emit40_d1_residual_dot16(q0,r13)+emit40_d1_residual_dot16(q1,r03))-mu*(emit40_d1_residual_dot16(q1,q2)+emit40_d1_residual_dot16(q2,q1)))/M;
p3=q0.*c1+q1.*c0;
c2=(T.*(emit40_d1_residual_dot16(q0,r23)+2*emit40_d1_residual_dot16(q1,r13)+emit40_d1_residual_dot16(q2,r03))-mu*(emit40_d1_residual_dot16(q1,q3)+2*emit40_d1_residual_dot16(q2,q2)+emit40_d1_residual_dot16(q3,q1)))/M;
p4=q0.*c2+2*q1.*c1+q2.*c0;
c3=(T.*(emit40_d1_residual_dot16(q0,r33)+3*emit40_d1_residual_dot16(q1,r23)+3*emit40_d1_residual_dot16(q2,r13)+emit40_d1_residual_dot16(q3,r03))-mu*(emit40_d1_residual_dot16(q1,q4)+3*emit40_d1_residual_dot16(q2,q3)+3*emit40_d1_residual_dot16(q3,q2)+emit40_d1_residual_dot16(q4,q1)))/M;
p5=q0.*c3+3*q1.*c2+3*q2.*c1+q3.*c0;
c4=(T.*(emit40_d1_residual_dot16(q0,r43)+4*emit40_d1_residual_dot16(q1,r33)+6*emit40_d1_residual_dot16(q2,r23)+4*emit40_d1_residual_dot16(q3,r13)+emit40_d1_residual_dot16(q4,r03))-mu*(emit40_d1_residual_dot16(q1,q5)+4*emit40_d1_residual_dot16(q2,q4)+6*emit40_d1_residual_dot16(q3,q3)+4*emit40_d1_residual_dot16(q4,q2)+emit40_d1_residual_dot16(q5,q1)))/M;
p6=q0.*c4+4*q1.*c3+6*q2.*c2+4*q3.*c1+q4.*c0;
a=r01(1,:);b=r01(2,:);a1=r11(1,:);b1=r11(2,:);a2=r21(1,:);b2=r21(2,:);d=a.^2+b.^2;
y1=(a.*b1-b.*a1)./d;y2=(a.*b2-b.*a2)./d-(a.*b1-b.*a1).*2.*(a.*a1+b.*b1)./d.^2;
P=cat(2,reshape(repmat(x(13:15),1,N),3,1,N),reshape(repmat(x(16:18),1,N),3,1,N),reshape(p2,3,1,N),reshape(p3,3,1,N),reshape(p4,3,1,N),reshape(p5,3,1,N),reshape(p6,3,1,N));
Q=cat(2,reshape(q0,3,1,N),reshape(q1,3,1,N),reshape(q2,3,1,N),reshape(q3,3,1,N),reshape(q4,3,1,N),reshape(q5,3,1,N));
end

function z=emit40_d1_residual_cross16(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end

function z=emit40_d1_residual_dot16(a,b)
z=sum(a.*b,1);
end

function z=emit40_d1_residual_rotMul16(a,b,c,v)
z=a.*v(1,:)+b.*v(2,:)+c.*v(3,:);
end

function R=emit40_d1_residual_rotation03(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end


function [g,hm,diagRows]=CBF_REV039_PREFIX_EVAL(E,U)
C=E.C;p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;P=G.P30;T=P.T;j=G.phase30;no=3*numel(P.sep);
if isfield(E,'K44prefix'),K=E.K44prefix;else,K=prefixContext44(E);end;pg=K.pg;vg=K.vg;
assert(~isempty(P)&&j<=P.N,'Prefix evaluator domain');ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);diagRows=nan(4,2,N);
flex=isfield(E,'nextT37')&&(isempty(P)||j>P.N);if flex,Ts=E.nextT37;assert(numel(Ts)==N,'Certificate parameter/candidate size');else,Ts=repmat(T,1,N);end
for l=1:N
 T=Ts(l);if ~isfinite(T)||T<=0,continue;end;r0=K.r0;
 u=U(:,l);m=emit40_prefix_eval_inputMargin06(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 if u(1)<0,continue;end;ho=zeros(0,1);ro=ho;
 if ~isempty(P)&&j<=P.N
  ee=K.ee;dd=K.dd;f=K.f;ep=f*(ee+H*(norm((u(2:4)-P.tau(:,j))./sqrt(p.J))+P.defect(j)));dp=dd+H*ep/sqrt(min(p.J));en=emit40_prefix_eval_energyBound37(r0,P.arc(j)+H*ep/sqrt(min(p.J)),H,u(1),T,p);
  betaH=acos(max(-1,min(1,P.zmin(j))))+emit40_prefix_eval_chord33(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;hg=emit40_prefix_eval_quadMin29(pg(3),vg(3),aZ,H)-P.Ground.cap(:,j);rg=emit40_prefix_eval_suffix30(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  for i=1:numel(P.sep)
   W=P.sep{i};aN=u(1)/M*max(-1,W.bmin(j)-dp)-p.g*W.n(3);pn=K.pn(i);vn=K.vn(i);pt=pn+vn*H+.5*aN*H^2;vt=vn+aN*H;
   if isfield(W,'near39')
    V=W.near39;an=u(1)/M*max(-1,V.bmin(j)-dp)-p.g*V.n(3);p0=K.p0(i);v0=K.v0(i);
    ho=[ho;emit40_prefix_eval_quadMin29(p0,v0,an,H)-V.cap(:,j)];ro=[ro;CBF_REV039_PREFIX_RESERVE(W,[],[],j+1,H,[p0+v0*H+.5*an*H^2;v0+an*H;pt;vt])/.1];
   else,ho=[ho;emit40_prefix_eval_quadMin29(pn,vn,aN,H)-W.cap(:,j)];ro=[ro;emit40_prefix_eval_suffix30(pt,vt,W,j+1,H)/.1];end
  end

 end
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+emit40_prefix_eval_angleEnergy33(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);emit40_prefix_eval_mn10(ho),emit40_prefix_eval_mn10(ro)];
end
end

function [q,qd,R,y,pg,vg]=emit40_prefix_eval_state33(x,C)
p=C.p;k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=emit40_prefix_eval_cross16(x(22:24),q);R=emit40_prefix_eval_rotation03(x(4:6));y=sqrt(p.J).*x(10:12);pg=x(13:15)-k*q;vg=x(16:18)-k*qd;
end

function R=emit40_prefix_eval_rotation03(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end

function z=emit40_prefix_eval_cross16(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end

function a=emit40_prefix_eval_tilt33(R)
a=atan2(norm(R(1:2,3)),R(3,3));
end

function cap=emit40_prefix_eval_groundCap33(C)
p=C.p;k=p.m*p.L/(p.m+p.ml);z=[-1,-cosd(p.cableDeg)];cap=zeros(3,1);
for i=1:3,g=C.parts(i);cap(i)=max((g.s-k)*z+sqrt(g.base(1,1)+g.d*z.^2));end
end

function r=emit40_prefix_eval_energy33(q,qd,R,T,p)
r=sqrt(max(0,1+q'*R(:,3)+p.m*p.L*(qd'*qd)/(2*T)));
end

function m=emit40_prefix_eval_inputMargin06(u,p)
m=[u(1)-p.Tmin;p.Tmax-u(1);p.tauMax-u(2:4);p.tauMax+u(2:4)];
end

function r=emit40_prefix_eval_energyBound37(r0,ell,H,U,T,p)
% For a=q+b, a'qdot=b'qdot. |b'qdot| <= sqrt(T/(mL))*r^2.
% rdot <= ||bdot||/sqrt(2)+|1-U/T|*sqrt(T/(mL))*r/2.
% Both bounds hold at every t in [0,H]; use the tighter bound. At U=T
% they coincide exactly with the existing certificate existence proof.
v=r0+ell/sqrt(2);d=abs(U-T)*H/sqrt(2*p.m*p.L*T);a=abs(U-T)*H/(2*sqrt(p.m*p.L*T));
r=min(v+d,v*exp(min(a,700)));
% exp overflow cannot create a falsely small bound; if a>700 use additive.
if a>700,r=v+d;end
end

function a=emit40_prefix_eval_chord33(d)
a=2*asin(min(1,max(0,d/2)));
end

function m=emit40_prefix_eval_quadMin29(h,v,a,H)
m=min(h,h+v*H+.5*a*H^2);if a>0,t=min(H,max(0,-v/a));m=min(m,h+v*t+.5*a*t^2);end
end

function B=emit40_prefix_eval_suffix30(pos,v,P,j,H)
% Scalar lower trajectories for the suffix; the acceleration and geometry
% bounds are fixed certificate data, independent of actual future inputs.
% For j=N+1 this is the terminal brake reserve with Aend.
if j<=P.N
 t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;
 aa=P.a(j:P.N);mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);
 t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
 B=min(mn-P.cap(:,j:P.N),[],2);
else,pe=pos;ve=v;B=inf(3,1);end
B=min(B,pe-P.capEnd-.5*min(ve,0)^2/P.Aend);
end

function a=emit40_prefix_eval_angleEnergy33(r)
% saturation at pi is conservative; membership also checks r<=sqrt(2).
a=acos(max(-1,min(1,1-r^2)));
end

function v=emit40_prefix_eval_mn10(x)
if isempty(x),v=NaN;else,v=min(x);end
end


function B=CBF_REV039_PREFIX_RESERVE(W,pg,vg,j,H,lower)
% Prefix remains an admission certificate, not a scheduled tail. Its endpoint
% belongs to the state-dependent two-plane set. Monotone in position/velocity.
V=W.near39;if nargin<6,lower=[V.n'*(pg-V.O.p);V.n'*vg;W.n'*(pg-W.O.p);W.n'*vg];end
[bn,pn,vn]=emit40_prefix_reserve_finitePrefix(lower(1),lower(2),V,j,H);[~,pt,vt]=emit40_prefix_reserve_finitePrefix(lower(3),lower(4),W,j,H);
b=reservePair42(pn-max(V.capEnd),vn,V.Aend,pt-max(W.capEnd),vt,W.Aend);
B=min(bn,repmat(b,3,1));
end

function [B,pe,ve]=emit40_prefix_reserve_finitePrefix(pos,v,P,j,H)
B=inf(3,1);pe=pos;ve=v;if j>P.N,return;end
t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;aa=P.a(j:P.N);
mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);B=min(mn-P.cap(:,j:P.N),[],2);
t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
end
function m=emit40_prefix_reserve_qmin(h,v,a,t)
m=min(h,h+v*t+.5*a*t*t);if a>0,w=min(t,max(0,-v/a));m=min(m,h+v*w+.5*a*w*w);end
end


function varargout=CBF_REV039_TERMINAL_EVAL(op,varargin)
% Generated numeric common ZOH evaluator. Runtime arguments contain current
% state, parameters, and admitted static geometry only. No plant rollout.
switch op
 case 'prepare',varargout{1}=emit40_terminal_eval_prepare(varargin{1},true);
 case 'member',[varargout{1:nargout}]=emit40_terminal_eval_member(varargin{:});
 case 'rows',[varargout{1:nargout}]=emit40_terminal_eval_rows(varargin{:});
 otherwise,error('Unknown REV039 kernel operation');
end
end
function K=emit40_terminal_eval_prepare(E,propose)
C=E.C;p=C.p;x=E.x;G=C.SD29;k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=cross(x(22:24),q);R=emit40_terminal_eval_rot(x(4:6));b=R(:,3);y=sqrt(p.J).*x(10:12);
K=struct('p',p,'H',C.H,'M',p.m+p.ml,'G',G,'b',b,'beta',atan2(norm(b(1:2)),b(3)),'y',y,'s',norm(y),'pG',x(13:15)-k*q,'vG',x(16:18)-k*qd,'q',q,'qd2',qd'*qd,'R48',R,'w48',x(10:12),'T',C.J33T,'options',{{}});
% State-dependent coefficients of the quadratic attitude enclosure are
% shared across all candidates and every observed shape in this cycle.
w=K.w48;v=cross(w,[0;0;1]);al=-cross(w,p.J.*w)./p.J;
K.bdot48=R*v;K.bddBias48=R*(cross(al,[0;0;1])+cross(w,v));
K.bddMap48=R*[0,1/p.J(2),0;-1/p.J(1),0,0;0,0,0];
K.qSpeed48=sqrt(max(0,K.qd2));K.qAngle48=acos(max(-1,min(1,-q'*b)));
K.ground=emit40_terminal_eval_pack(C,K,[],[0;0;1]);
if isfield(G,'active')&&G.active&&isfield(G,'pre30')&&G.pre30
 P=G.P30;K.T=P.T;K.options=cell(1,numel(P.sep));K.incumbent45=cell(1,numel(P.sep));
 for i=1:numel(P.sep)
  W=P.sep{i};leaves=partLeaves45(W);opts={};inc=zeros(3,1);
  % Keep every incumbent leaf. Equal geometric certificates are evaluated only once.
  for part=1:3,[opts,inc(part)]=addOption45(C,K,opts,leaves{part});end
  % Same two direction proposals as REV044; do not grow a search per part.
  if propose
   W=leaves{1};
   if isfield(W,'near39'),W2=rmfield(W,'near39');W2.ticks39=0;else,W2=emit40_terminal_eval_proposal(C,K,W,E.rr);end
   if ~isempty(W2),[opts,~]=addOption45(C,K,opts,W2);end
   W3=geometricNormal43(C,K,W);if ~isempty(W3),[opts,~]=addOption45(C,K,opts,W3);end
  end
  K.options{i}=opts;K.incumbent45{i}=inc;
 end
end
end
function R=emit40_terminal_eval_rot(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end
function P=emit40_terminal_eval_pack(C,K,W,n)
p=C.p;k=p.m*p.L/K.M;P.n=n;P.dot=max(-1,min(1,n'*K.b));P.az=acos(P.dot);P.aq=acos(max(-1,min(1,-n'*K.b)));az=acos(max(-1,min(1,-n(3))));th=deg2rad(p.cableDeg);P.lo0=cos(min(pi,az+th));P.hi0=cos(max(0,az-th));
P.off=zeros(3,1);P.base=zeros(3,1);P.d=zeros(3,1);P.s=zeros(3,1);P.factor=ones(3,1);P.pos=n'*K.pG;P.v=n'*K.vG;P.grav=p.g*n(3);
if ~isempty(W),P.pos=n'*(K.pG-W.O.p);o=n'*W.O.Q*n;end
for i=1:3
 g=C.parts(i);P.s(i)=g.s-k;P.base(i)=g.base(1,1);P.d(i)=g.d;
 if ~isempty(W)
  if W.geo==1,P.off(i)=sqrt(o)+p.clear;
  else,ss=W.ss(i);P.base(i)=((1-ss)*o+ss*P.base(i))/(ss*(1-ss));P.d(i)=P.d(i)/(1-ss);P.factor(i)=1+p.clear/(g.amin+W.O.amin);end
 end
end
end
function S=emit40_terminal_eval_packSchedule(C,K,W)
S.W=W;S.m=0;S.pair42=isfield(W,'near39');S.tail=emit40_terminal_eval_pack(C,K,W,W.n);S.near=S.tail;
if S.pair42,S.near=emit40_terminal_eval_pack(C,K,W.near39,W.near39.n);end
end

function W=emit40_terminal_eval_withNormal(C,W,n)
W.n=n;az=acos(max(-1,min(1,-n(3))));th=deg2rad(C.p.cableDeg);lo=cos(min(pi,az+th));hi=cos(max(0,az-th));o=sqrt(n'*W.O.Q*n);
for i=1:3,g=C.parts(i);ri=sqrt(g.base(1,1)+g.d*max(lo^2,hi^2));W.ss(i)=o/(o+ri);end
if isfield(W,'ticks39'),W=rmfield(W,'ticks39');end;if isfield(W,'near39'),W=rmfield(W,'near39');end
end
function W2=emit40_terminal_eval_proposal(C,K,W,rr)
% One geometric direction from current requested motion; no planned switch time.
W2=[];n=rr(1:3,2);if norm(n)<1e-9,n=K.vG;end;if norm(n)<1e-9,n=rr(1:3,1)-(K.pG+C.p.m*C.p.L/K.M*K.q);end
if norm(n)<1e-9,return;end;n=n/norm(n);if norm(n-W.n)<1e-5,return;end
W2=emit40_terminal_eval_withNormal(C,W,n);W2.ticks39=0;W2.near39=emit40_terminal_eval_withNormal(C,W,W.n);
end

function r=emit40_terminal_eval_energy(K,T)
r=sqrt(max(0,1+K.q'*K.b+K.p.m*K.p.L*K.qd2./(2*T)));
end
function a=emit40_terminal_eval_angleE(r)
a=acos(max(-1,min(1,1-r.^2)));
end
function A=emit40_terminal_eval_acc(P,T,M,rad)
% Exact extremum of n'b over a spherical angular cap, not n'b-radius.
z=P.dot.*cos(rad)-sqrt(max(0,1-P.dot^2)).*sin(rad);z(P.az+rad>=pi)=-1;A=T./M.*z-P.grav;
end
function c=emit40_terminal_eval_cap(P,rad)
lo=max(P.lo0,cos(min(pi,P.aq+min(pi,max(0,rad)))));hi=min(P.hi0,cos(max(0,P.aq-min(pi,max(0,rad)))));bad=lo>hi;lo(bad)=P.lo0;hi(bad)=P.hi0;
c=max(P.s.*lo+P.off+P.factor.*sqrt(P.base+P.d.*lo.^2),P.s.*hi+P.off+P.factor.*sqrt(P.base+P.d.*hi.^2))+1e-6;
end
function z=emit40_terminal_eval_qmin(h,v,a,t)
a=reshape(a,1,[]);N=numel(a);assert(isscalar(t)&&isfinite(t)&&t>=0);
h=asRow41(h,N);v=asRow41(v,N);z=min(h,h+v.*t+.5*a.*t.^2);ix=a>0;tr=zeros(1,N);
if any(ix),tr(ix)=min(t,max(0,-v(ix)./a(ix)));end
z=min(z,h+v.*tr+.5*a.*tr.^2);
end
function B=emit40_terminal_eval_brake(h,v,A)
% Nonnegative constant acceleration lower bound. A=0 is valid only when
% separating/tangent (v>=0); no divide by zero and no arbitrary positive floor.
A=reshape(A,1,[]);N=numel(A);v=asRow41(v,N);assert(size(h,2)==N,'REV041 brake candidate dimension');
B=h;ix=A>0;
if any(ix),pen=.5*min(v(ix),0).^2./A(ix);B(:,ix)=h(:,ix)-repmat(pen,size(h,1),1);end
bad=A<0|(A==0&v<0)|~isfinite(A)|~isfinite(v);
if any(bad),B(:,bad)=-1e6-abs(h(:,bad));end
end
function [B,A,h]=emit40_terminal_eval_reserve(S,K,T,rad,cone)
P=S.tail;A=emit40_terminal_eval_acc(P,T,K.M,rad);h=P.pos-emit40_terminal_eval_cap(P,cone);
if S.pair42
 P=S.near;an=emit40_terminal_eval_acc(P,T,K.M,rad);hn=P.pos-emit40_terminal_eval_cap(P,cone);
 B=reshape(reservePair42(hn(:).',repmat(P.v,1,3),repmat(an,1,3),h(:).',repmat(S.tail.v,1,3),repmat(A,1,3)),3,1);
else,B=emit40_terminal_eval_brake(h,P.v,A);end
end

function [B,ok,seed,meta]=emit40_terminal_eval_member(x,C)
E=struct('C',C,'x',x);K=emit40_terminal_eval_prepare(E,false);T=K.T;p=K.p;d=K.G.D*K.s;r=emit40_terminal_eval_energy(K,T)+d/sqrt(2);bt=K.beta+d;cone=d+emit40_terminal_eval_angleE(r);bq=deg2rad(p.bodyDeg)-bt;bc=deg2rad(p.cableDeg)-bt-emit40_terminal_eval_angleE(r);
A=emit40_terminal_eval_acc(K.ground,T,K.M,d);bg=emit40_terminal_eval_brake(K.ground.pos-emit40_terminal_eval_cap(K.ground,cone),K.ground.v,A);B=[bq;bc;bg];meta=zeros(0,6);
for i=1:numel(K.options)
 bi=zeros(3,1);hi=bi;ai=bi;inc=K.incumbent45{i};
 for j=unique(inc(:).'),S=K.options{i}{j};[bb,aa,hh]=emit40_terminal_eval_reserve(S,K,T,d,cone);ix=inc==j;bi(ix)=bb(ix);hi(ix)=hh(ix);ai(ix)=aa;end
 B=[B;bi];meta=[meta;hi,bi,ai,repmat([K.s,0,T],3,1)];
end
ok=T>0&&T>=p.Tmin&&T<=p.Tmax&&K.s<=K.G.smax+1e-10&&r<=sqrt(2)&&all(isfinite(B))&&all(B>=-1e-9);seed=[T;-p.J.*x(10:12)/K.H];
end
function [hh,rr]=emit40_terminal_eval_scheduleGate(S,K,U,T,delta,sp,en,et,R48,holdCone48)
% State-dependent analytic whole-hold and successor rows. No timer or rollout.
H=K.H;rad=delta+K.G.D*sp;cone=rad+emit40_terminal_eval_angleE(et);hc=holdCone48;
P=S.tail;[ah,a]=directionalAccel48(P,K,U,T,delta,sp,R48);ch=emit40_terminal_eval_cap(P,hc);cf=emit40_terminal_eval_cap(P,cone);pp=P.pos+P.v*H+.5*ah*H*H;vv=P.v+ah*H;h=pp-cf;
if isfield(S,'pair42')&&S.pair42
 V=S.near;[an,af]=directionalAccel48(V,K,U,T,delta,sp,R48);nh=V.pos-emit40_terminal_eval_cap(V,hc);nf=V.pos+V.v*H+.5*an*H*H-emit40_terminal_eval_cap(V,cone);nv=V.v+an*H;
 % Each part must have its OWN complete hold AND successor certificate.
 % The common rigid-body/cable bound and common actual input are unchanged.
 % Flatten in MATLAB column order: 3 parts per input candidate.
 N=numel(U);rep=@(z)reshape(repmat(asRow41(z,N),3,1),1,[]);
 hh=reshape(holdPair42(nh(:).',rep(V.v),rep(an),reshape(P.pos-ch,1,[]),rep(P.v),rep(ah),H),3,N);
 r=reshape(reservePair42(nf(:).',rep(nv),rep(af),h(:).',rep(vv),rep(a)),3,N);rr=min(r/.1,repmat(a/K.p.g,3,1));
else
 hh=emit40_terminal_eval_qmin(P.pos+zeros(size(U)),P.v+zeros(size(U)),ah,H)-ch;
 rr=min(emit40_terminal_eval_brake(h,vv,a)/.1,repmat(a/K.p.g,3,1));
end
end

function [g,hm,diagRows,chosen]=emit40_terminal_eval_rows(E,U)
if isfield(E,'K39'),K=E.K39;else,K=emit40_terminal_eval_prepare(E,false);end
p=K.p;G=K.G;H=K.H;N=size(U,2);no=numel(K.options);ni=5+3*no;chosen=cell(no,N);
T=repmat(K.T,1,N);if isfield(E,'nextT37'),T=asRow41(E.nextT37,N);end
m=[U(1,:)-p.Tmin;p.Tmax-U(1,:);p.tauMax-U(2:4,:);p.tauMax+U(2:4,:)];m=m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];valid=all(isfinite(U),1)&all(m>=-1e-3,1)&U(1,:)>=0&isfinite(T)&T>0;if any(~valid),T(~valid)=K.T;U(:,~valid)=0;end
y=K.y;uj=U(2:4,:)./sqrt(p.J);
if isfield(G,'tight54')&&G.tight54&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50)
 [sp,delta]=angularEnvelope54(y,uj,H,G.c,min(p.J));
else
 s=K.s;ur=sqrt(sum(uj.^2,1));sp=sqrt(sum((y+H*uj).^2,1))+G.c*H*(s*s+s*ur*H+ur.^2*H^2/3);if ~isfield(E,'legacyBounds48')||~E.legacyBounds48,if ~isfield(E,'legacyMomentum50')||~E.legacyMomentum50,sp=momentumBound50(y,uj,H,G.c);end;end;delta=arcBound43(y,uj,H,G.c,min(p.J));
end
r0=emit40_terminal_eval_energy(K,T);v=r0+delta/sqrt(2);dd=abs(U(1,:)-T)*H./sqrt(2*p.m*p.L*T);ex=abs(U(1,:)-T)*H./(2*sqrt(p.m*p.L*T));en=min(v+dd,v.*exp(min(ex,700)));ix=ex>700;if any(ix),en(ix)=v(ix)+dd(ix);end;et=en+G.D*sp/sqrt(2);
% Existing energy and angular bounds remain valid. Take a minimum only of
% independent sufficient upper bounds; retain the same terminal membership.
R48=[];holdCone48=delta+emit40_terminal_eval_angleE(en);betaH=K.beta+delta;bt=betaH+G.D*sp;
if ~isfield(E,'legacyBounds48')||~E.legacyBounds48
 R48=rotationEnvelope48(K,U);
 [en,holdCone48]=cableEnvelope48(K,U(1,:),T,delta,en);
 et=en+G.D*sp/sqrt(2);
 bt=min(bt,acos(endpointDot48(K.ground,R48))+G.D*sp);
end
rq=min((G.smax-sp)/G.smax,(deg2rad(p.bodyDeg)-bt)/.1);rq=min([rq;(T-p.Tmin)/E.scale(1);(p.Tmax-T)/E.scale(1)],[],1);rc=min((sqrt(2)-et)/.1,(deg2rad(p.cableDeg)-bt-emit40_terminal_eval_angleE(et))/.1);
S=struct('near',K.ground,'tail',K.ground,'m',0);[hg,rg]=emit40_terminal_eval_scheduleGate(S,K,U(1,:),T,delta,sp,en,et,R48,holdCone48);
ho=zeros(3*no,N);ro=ho;
for i=1:no
 opts=K.options{i};ix=3*i-2:3*i;best=-inf(3,N);win=zeros(3,N);
 for j=1:numel(opts)
  S=opts{j};[hh,rr]=emit40_terminal_eval_scheduleGate(S,K,U(1,:),T,delta,sp,en,et,R48,holdCone48);
  % Maximize the minimum of the HOLD and SUCCESSOR rows for each part.
  % No mixing of two infeasible certificates for the same part.
  val=min(hh/.1,rr);pick=val>best;
  if any(pick(:)),best(pick)=val(pick);win(pick)=j;tmp=ho(ix,:);tmp(pick)=hh(pick);ho(ix,:)=tmp;tmp=ro(ix,:);tmp(pick)=rr(pick);ro(ix,:)=tmp;end
 end
 if nargout>=4
  for k=1:N
   if any(win(:,k)==0),continue;end
   leaf=cell(1,3);for part=1:3,leaf{part}=opts{win(part,k)}.W;end
   chosen{i,k}=joinParts45(leaf);
  end
 end
end
hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,K.beta+holdCone48))-cosd(p.cableDeg);hm=[hq;hc;hg;ho];g=[hm/.1;m;rq;rc;rg;ro];invalid=~valid|~all(isfinite(g),1)|~all(isfinite(hm),1);if any(invalid),g(:,invalid)=-1e6;hm(:,invalid)=-1e6;end
diagRows=nan(4,2,N);for k=1:N,diagRows(:,:,k)=[hq(k),rq(k);hc(k),rc(k);min(hg(:,k)),min(rg(:,k));min([NaN;ho(:,k)],[],'omitnan'),min([NaN;ro(:,k)],[],'omitnan')];end
end



% ===== REV041: certificate union and generated shape regression =====
function z=asRow41(z,N)
if isscalar(z),z=repmat(z,1,N);else,assert(isvector(z)&&numel(z)==N,'REV041 candidate count mismatch');z=reshape(z,1,N);end
end

function K=directContext41(E)
% A complete direct next-state certificate may bypass an admission prefix.
% Use the same state-dependent plane set as in ordinary terminal operation.
K=emit40_terminal_eval_prepare(E,true);
end

function [g,hm,dg,early,sch]=gatePrefix41(E,U,preferDirect)
% One SQP, disjunctive constraint: complete old prefix OR complete direct
% tail. Do NOT take componentwise maxima across branches. A common input
% must meet every row of a single branch. Infeasible branch is never committed.
N=size(U,2);early=false(1,N);sch=cell(0,N);
if ~isfield(E,'K41'),[g,hm,dg]=CBF_REV039_PREFIX_EVAL(E,U);return;end
Et=E;Et.K39=E.K41;
if isfield(E,'earlyExit41')&&E.earlyExit41
 if nargout>=5,[g,hm,dg,sch]=CBF_REV039_TERMINAL_EVAL('rows',Et,U);else,[g,hm,dg]=CBF_REV039_TERMINAL_EVAL('rows',Et,U);end;early=true(1,N);return;
end
[g,hm,dg]=CBF_REV039_PREFIX_EVAL(E,U);if nargout>=5,[b,hb,db,sch]=CBF_REV039_TERMINAL_EVAL('rows',Et,U);else,[b,hb,db]=CBF_REV039_TERMINAL_EVAL('rows',Et,U);end
assert(isequal(size(g),size(b))&&isequal(size(hm),size(hb)),'REV041 alternative row size');
pick=chooseCertificate41(g,b,preferDirect);good=all(b>=0,1)&all(hb>=0,1);
if preferDirect,pick=good;else
 % Do not treat a negative new certificate as feasible at the legacy
 % numerical tolerance. Infeasible distant branches can guide restoration.
 bmin=min(b,[],1);pick=pick&~(bmin<0&bmin>=-1e-8);
end
if any(pick),g(:,pick)=b(:,pick);hm(:,pick)=hb(:,pick);dg(:,:,pick)=db(:,:,pick);end
early=pick&good;
end

function pick=chooseCertificate41(g,b,preferDirect)
a0=min(g,[],1);b0=min(b,[],1);pick=b0>a0;
if preferDirect,pick=pick|b0>=0;end
end

function [err,nb,ns,nr,wm]=auditTerminal41(C)
% OFFLINE unit and replay fixtures only. No future geometry/trajectory fed to control.
err=0;nb=0;ns=0;nr=0;wm=NaN;p=C.p;
for A={-2,0,2,[-2 0 2 0 -1],zeros(1,5),-ones(1,5),ones(1,5)}
 aa=A{1};N=numel(aa);h=reshape(1:3*N,3,N)/7;
 for vv={-ones(1,N),zeros(1,N),ones(1,N),linspace(-1,1,N)}
  v=vv{1};B=emit40_terminal_eval_brake(h,v,aa);Q=emit40_terminal_eval_qmin(h(1,:),v,aa,.025);
  for j=1:N
   if aa(j)>0,ref=h(:,j)-.5*min(v(j),0)^2/aa(j);else,ref=h(:,j);if aa(j)<0||v(j)<0,ref=-1e6-abs(ref);end;end
   z=[h(1,j),h(1,j)+v(j)*.025+.5*aa(j)*.025^2];if aa(j)>0,t=min(.025,max(0,-v(j)/aa(j)));z(end+1)=h(1,j)+v(j)*t+.5*aa(j)*t*t;end
   err=max([err;abs(ref-B(:,j));abs(min(z)-Q(j))]);ns=ns+1;
  end
 end
end
% Mutation check: mixing the rows of two infeasible branches is forbidden.
a=[1;-1];b=[-1;1];assert(~all(max(min(a),min(b))>=0)&&~chooseCertificate41(a,b,false));assert(chooseCertificate41(a,[1;1],true));
[x,up,rr,~,world]=caseGeneral34(C,343);C.SD29.active=false;C.J33T=jointT33(p);E=struct('C',C,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
for geo=1:2
 for no=[0 1 3]
  for count=[0 2]
   Ct=C;Ct.SD29.active=no>0;Ct.SD29.pre30=no>0;Ct.SD29.phase30=1;P=struct('N',0,'T',C.J33T,'sep',{{}},'O',world(1:no));
   for i=1:no
    n=([1;0;0]*(2*mod(i,2)-1)+[0;0;1]*.1);n=n/norm(n);O=world(i);W=struct('n',n,'O',O,'ss',eta34(C,O,n),'geo',geo,'ticks39',count);
    if count>0,V=W;V.n=-n;V.ss=eta34(C,O,V.n);W.near39=V;end;P.sep{i}=W;
   end
   Ct.SD29.P30=P;E.C=Ct;E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);
   U=[0 C.J33T p.Tmax C.J33T C.J33T;zeros(3,3),.1*p.tauMax,-.2*p.tauMax];E.nextT37=[C.J33T C.J33T p.Tmax .9*C.J33T 1.1*C.J33T];
   [e,n]=checkBatch41(E,U);err=max(err,e);nb=nb+n;
   if no>0,E.K39=directContext41(E);[e,n]=checkBatch41(E,U);err=max(err,e);nb=nb+n;end
  end
 end
end
% Replay actual eight REV040 terminal failure snapshots when parameter set
% matches. The fixture is not consulted by any controller function.
F=savedFailure41();
if abs(C.H-.025)<1e-12&&abs(p.m-.762)<1e-12&&norm(p.J-[.02237568;.02985236;.0480374],inf)<1e-12&&p.g==9.81&&p.rQ==.28&&p.rL==.28&&p.rC==.025&&p.clear==.05&&p.bodyDeg==40&&p.cableDeg==60&&p.Tmin==0&&p.Tmax==20&&all(p.tauMax==1)
 for k=1:numel(F)
  f=F{k};if abs(f.L-p.L)>1e-12||abs(f.ml-p.ml)>1e-12,continue;end
  Ct=C;Ct.SD29.active=true;Ct.SD29.pre30=true;Ct.SD29.phase30=1;P=struct('N',0,'T',f.T,'sep',{{}});
  for i=1:size(f.n,2)
   O=struct('p',f.pos(:,i),'Q',f.Q(:,:,i),'amin',f.amin(i));P.sep{i}=struct('n',f.n(:,i),'ss',f.ss(:,i),'geo',f.geo,'O',O,'ticks39',0);
  end
  Ct.SD29.P30=P;E.C=Ct;E.x=f.x;E.rr=f.rr;E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);
  U=[f.seed,f.up,f.raw,f.seed+[.001;0;0;0],f.seed+[0;.00001;0;0]];E.nextT37=repmat(f.T,1,size(U,2));[e,n]=checkBatch41(E,U);err=max(err,e);nb=nb+n;
  [g,hh]=CBF_REV039_TERMINAL_EVAL('rows',rmfield(E,'nextT37'),f.seed);vmin=min([g;hh/.1]);assert(isfinite(vmin)&&vmin>=-1e-9,'REV041 saved witness replay failed');if isnan(wm),wm=vmin;else,wm=min(wm,vmin);end;nr=nr+1;
 end
end
end

function [err,n]=checkBatch41(E,U)
[g,h,d,w]=CBF_REV039_TERMINAL_EVAL('rows',E,U);
% OFFLINE preflight: every old fully certified candidate remains certified.
Eold48=E;Eold48.legacyBounds48=true;[g0,h0]=CBF_REV039_TERMINAL_EVAL('rows',Eold48,U);oldOK=all(g0>=0,1)&all(h0>=0,1);assert(all(all(g(:,oldOK)>=-1e-9,1)&all(h(:,oldOK)>=-1e-9,1)),'REV048 old certificate exclusion');
Eold50=E;Eold50.legacyMomentum50=true;[ga50,ha50]=CBF_REV039_TERMINAL_EVAL('rows',Eold50,U);ok50=all(ga50>=0,1)&all(ha50>=0,1);assert(all(all(g(:,ok50)>=-1e-9,1)&all(h(:,ok50)>=-1e-9,1)),'REV050 incumbent certificate exclusion');
N=size(U,2);assert(isequal(size(g),[18+6*numel(E.K39.options),N])&&isequal(size(h),[5+3*numel(E.K39.options),N])&&isequal(size(w),[numel(E.K39.options),N]));assert(all(isfinite(g(:)))&&all(isfinite(h(:))));err=0;n=N;
for j=1:N
 Es=E;if isfield(E,'nextT37'),Es.nextT37=E.nextT37(j);end
 [gs,hs,ds,ws]=CBF_REV039_TERMINAL_EVAL('rows',Es,U(:,j));err=max([err;abs(gs-g(:,j));abs(hs-h(:,j))]);
 assert(isequal(isnan(ds),isnan(d(:,:,j))));mask=isfinite(ds)&isfinite(d(:,:,j));if any(mask(:)),dd=d(:,:,j);err=max([err;abs(ds(mask)-dd(mask))]);end
 assert(isequaln(ws,w(:,j)),'REV041 selected certificate scalar/batch mismatch');
end
end

function F=savedFailure41()
% Original REV040 failureDetails + last saved plan; regression only.
F=cell(1,8);
F{1}=struct('L',[0.46000000000000002],'ml',[0.055599999999999997],'geo',[1],'T',[8.4504834182754092],'x',[7.5493019036953095;2.0427513734865381;3.8348910302993473;0.076074776830516666;-0.27846259332752565;0.1489756655989842;3.9873906012419531;-0.33996615677652808;0.59279521282930214;-0.00017749154443195969;4.7428484867405307e-05;0.010756148480972262;7.5143830034856487;2.2173307917082674;3.4107416497630765;4.6964093042674655;-0.91079684997465604;0.29947062116181961;-0.075910652675002604;0.37952047446792309;-0.92206387092335307;-1.3862283627656018;-1.4696238937260555;-0.49077170448570862],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[8.4504834182754092;0.00015885976003661247;-5.6634088180653419e-05;-0.020667896281594277],'up',[8.4504834182754092;0.20892176388296776;0.45844486713815463;0.00033502305978650094],'raw',[0.57169669457044536;-7.029226895976862;2.0274976662864366;-0.1904953798922806],'n',[-0.32522150990457738 -0.078309422669025727 -0.68386748888711302;-0.94206595220819211 -0.90145638910463621 -0.62229457617796802;-0.082114013331826025 -0.42572762755507765 -0.38088675233291769],'ss',[0.42348139949367092 0.4396068651108474 0.41314859345760785;0.46877925734941167 0.46354988390786678 0.43795566134720415;0.42348139949367092 0.4396068651108474 0.41314859345760785],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;4.0913708498984764 6.0913708498984764 5.0913708498984764],'amin',[0.16 0.16 0.16]);
F{1}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{2}=struct('L',[0.46000000000000002],'ml',[0.055599999999999997],'geo',[1],'T',[8.4222957486371364],'x',[7.5484269526437693;2.0448536631733729;3.8267712780458112;0.076142001424707312;-0.2783309471879184;0.14786883027142536;3.9865272328932284;-0.33423613634445426;0.56964065369860295;0.00046035933029588139;-0.00049136412222820086;0.0041303841558903535;7.5131927800690059;2.2199127536487335;3.4028457329391792;4.6928170689318387;-0.90236390531057153;0.27633096734953039;-0.076596027381241577;0.38056324023565924;-0.92157727216038698;-1.3808620092388564;-1.4638413418800347;-0.48972090950942071],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[8.4222957486371364;-0.00041203412238859782;0.00058673514671361024;-0.0079365166340066903],'up',[8.4222957486371364;0.20884157969094178;0.45849547557043402;0.00033493144742084225],'raw',[1.7830716370128497;-0.56727289415129112;1.8167692964159912;-0.15983774754981384],'n',[-0.33295497261486046 -0.082054529762511916 -0.67728423627462031;-0.93916078034236261 -0.90106183468503742 -0.61129926749508379;-0.084368328641511434 -0.42585751633555469 -0.40938889683756469],'ss',[0.42323488480139343 0.43958513293663132 0.41529967272353069;0.46829355322637262 0.46352524579900106 0.43932736267659428;0.42323488480139343 0.43958513293663132 0.41529967272353069],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;4.0913708498984764 6.0913708498984764 5.0913708498984764],'amin',[0.16 0.16 0.16]);
F{2}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{3}=struct('L',[0.46000000000000002],'ml',[0.055599999999999997],'geo',[2],'T',[8.4504834182754092],'x',[7.5493019036953095;2.0427513734865381;3.8348910302993473;0.076074776830516666;-0.27846259332752565;0.1489756655989842;3.9873906012419531;-0.33996615677652808;0.59279521282930214;-0.00017749154443195969;4.7428484867405307e-05;0.010756148480972262;7.5143830034856487;2.2173307917082674;3.4107416497630765;4.6964093042674655;-0.91079684997465604;0.29947062116181961;-0.075910652675002604;0.37952047446792309;-0.92206387092335307;-1.3862283627656018;-1.4696238937260555;-0.49077170448570862],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[8.4504834182754092;0.00015885976003661247;-5.6634088180653419e-05;-0.020667896281594277],'up',[8.4504834182754092;0.20892176388296776;0.45844486713815463;0.00033502305978650094],'raw',[0.57169669457044536;-7.029226895976862;2.0274976662864366;-0.1904953798922806],'n',[-0.33248550659312964 -0.078309422669025727 -0.68386748888711302;-0.94004807487733766 -0.90145638910463621 -0.62229457617796802;-0.075914457285297193 -0.42572762755507765 -0.38088675233291769],'ss',[0.42315951060035567 0.4396068651108474 0.41314859345760785;0.46910175238975571 0.46354988390786678 0.43795566134720415;0.42315951060035567 0.4396068651108474 0.41314859345760785],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;4.0913708498984764 6.0913708498984764 5.0913708498984764],'amin',[0.16 0.16 0.16]);
F{3}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{4}=struct('L',[0.46000000000000002],'ml',[0.055599999999999997],'geo',[2],'T',[8.4222957486371364],'x',[7.5484269526437693;2.0448536631733729;3.8267712780458112;0.076142001424707312;-0.2783309471879184;0.14786883027142536;3.9865272328932284;-0.33423613634445426;0.56964065369860295;0.00046035933029588139;-0.00049136412222820086;0.0041303841558903535;7.5131927800690059;2.2199127536487335;3.4028457329391792;4.6928170689318387;-0.90236390531057153;0.27633096734953039;-0.076596027381241577;0.38056324023565924;-0.92157727216038698;-1.3808620092388564;-1.4638413418800347;-0.48972090950942071],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[8.4222957486371364;-0.00041203412238859782;0.00058673514671361024;-0.0079365166340066903],'up',[8.4222957486371364;0.20884157969094178;0.45849547557043402;0.00033493144742084225],'raw',[1.7830716370128497;-0.56727289415129112;1.8167692964159912;-0.15983774754981384],'n',[-0.33295497261486046 -0.080186969395009827 -0.67728423627462031;-0.93916078034236261 -0.89998803437274399 -0.61129926749508379;-0.084368328641511434 -0.42847588954937521 -0.40938889683756469],'ss',[0.42323488480139343 0.43973359769809939 0.41529967272353069;0.46829355322637262 0.46362160200521141 0.43932736267659428;0.42323488480139343 0.43973359769809939 0.41529967272353069],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;4.0913708498984764 6.0913708498984764 5.0913708498984764],'amin',[0.16 0.16 0.16]);
F{4}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{5}=struct('L',[2],'ml',[0.14000000000000001],'geo',[1],'T',[9.3228180568547199],'x',[7.5887375321385431;1.9431312082367382;5.3535830576413241;0.07627438155148468;-0.27838806622582046;0.14816353231088603;4.0086758008694652;-0.51304855820548123;0.52455766126895997;-0.0004893274623621012;0.00024822300014817889;-0.0031928800746647353;7.3193605458640647;2.661461051837585;3.5065751326532983;4.1822089639285247;0.35204705045780377;0.8356977192216748;-0.13468849313605935;0.35916492179824588;-0.92350396249883937;0.45533490856416198;-0.05917578907651893;-0.08942272445921684],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[9.3228180568547199;0.0004379613885210568;-0.00029640169442813957;0.0061351062919479905],'up',[9.3228180568547199;0.20892176388296754;0.45844486713815502;0.00033502305978647042],'raw',[-21.083027646461346;2.3468721254748846;1.4484912956841751;-0.11136509583673497],'n',[-0.14606947525757655 -0.015500304290150228 -0.46847554528173696;-0.72968592667669219 -0.77393240133319752 -0.58855365159307926;-0.66799862036380975 -0.63307849334307931 -0.65888941611580876],'ss',[0.45396823193587177 0.4524096129845816 0.44460672504115767;0.1850790288425726 0.18413227813591754 0.17944022329346193;0.45396823193587177 0.4524096129845816 0.44460672504115767],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;5.6313708498984756 7.6313708498984756 6.6313708498984756],'amin',[0.16 0.16 0.16]);
F{5}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{6}=struct('L',[2],'ml',[0.14000000000000001],'geo',[1],'T',[9.2917206033154347],'x',[7.5877871630510789;1.945414369341478;5.3455441014121075;0.075972419322765092;-0.27842136690030933;0.14866933807190907;4.0079016242725825;-0.5071645533889515;0.50143178274618927;0.00092050242582120828;-0.0007862552638999154;0.014590642143647853;7.3187555468305563;2.6627830185040255;3.49811231360952;4.1795793457295778;0.35791001111416437;0.81234482468607394;-0.1345158081090993;0.35868432457911342;-0.92371589390609155;0.45530137955049726;-0.058379360427048159;-0.088972155857050331],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[9.2917206033154347;-0.00082387470877596364;0.0009388630075934111;-0.028035860516450774],'up',[9.2917206033154347;0.2088415796909415;0.45849547557043407;0.0043541088164710346],'raw',[-19.677065820103;2.3963616389425311;1.4220611246541954;-0.11766255990937687],'n',[-0.19031070164783875 -0.02519171851657713 -0.53149376607332544;-0.76446099737036544 -0.77259640662848494 -0.460093134004604;-0.61593929923151791 -0.63439748563730469 -0.71121634167601533],'ss',[0.44967603877531837 0.4524836414570797 0.44587592883026145;0.18247952043761298 0.18417717289483018 0.18019806247902923;0.44967603877531837 0.4524836414570797 0.44587592883026145],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;5.6313708498984756 7.6313708498984756 6.6313708498984756],'amin',[0.16 0.16 0.16]);
F{6}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{7}=struct('L',[2],'ml',[0.14000000000000001],'geo',[2],'T',[9.3228180568547199],'x',[7.5887375321385431;1.9431312082367382;5.3535830576413241;0.07627438155148468;-0.27838806622582046;0.14816353231088603;4.0086758008694652;-0.51304855820548123;0.52455766126895997;-0.0004893274623621012;0.00024822300014817889;-0.0031928800746647353;7.3193605458640647;2.661461051837585;3.5065751326532983;4.1822089639285247;0.35204705045780377;0.8356977192216748;-0.13468849313605935;0.35916492179824588;-0.92350396249883937;0.45533490856416198;-0.05917578907651893;-0.08942272445921684],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[9.3228180568547199;0.0004379613885210568;-0.00029640169442813957;0.0061351062919479905],'up',[9.3228180568547199;0.20892176388296754;0.45844486713815502;0.00033502305978647042],'raw',[-21.083027646461346;2.3468721254748846;1.4484912956841751;-0.11136509583673497],'n',[-0.14606947525757655 -0.015500304290150228 -0.46847554528173696;-0.72968592667669219 -0.77393240133319752 -0.58855365159307926;-0.66799862036380975 -0.63307849334307931 -0.65888941611580876],'ss',[0.45396823193587177 0.4524096129845816 0.44460672504115767;0.1850790288425726 0.18413227813591754 0.17944022329346193;0.45396823193587177 0.4524096129845816 0.44460672504115767],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;5.6313708498984756 7.6313708498984756 6.6313708498984756],'amin',[0.16 0.16 0.16]);
F{7}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
F{8}=struct('L',[2],'ml',[0.14000000000000001],'geo',[2],'T',[9.2917206033154347],'x',[7.5877871630510789;1.945414369341478;5.3455441014121075;0.075972419322765092;-0.27842136690030933;0.14866933807190907;4.0079016242725825;-0.5071645533889515;0.50143178274618927;0.00092050242582120828;-0.0007862552638999154;0.014590642143647853;7.3187555468305563;2.6627830185040255;3.49811231360952;4.1795793457295778;0.35791001111416437;0.81234482468607394;-0.1345158081090993;0.35868432457911342;-0.92371589390609155;0.45530137955049726;-0.058379360427048159;-0.088972155857050331],'rr',[7.1912708627565189 3.6365491603879585 0 0 0 0 0;2.9516759390028979 1.6162440712835373 0 0 0 0 0;3.2879189847507244 0.40406101782088433 0 0 0 0 0;0.19999999999999998 0 0 0 0 0 0],'seed',[9.2917206033154347;-0.00082387470877596364;0.0009388630075934111;-0.028035860516450774],'up',[9.2917206033154347;0.2088415796909415;0.45849547557043407;0.0043541088164710346],'raw',[-19.677065820103;2.3963616389425311;1.4220611246541954;-0.11766255990937687],'n',[-0.19031070164783875 -0.02519171851657713 -0.53149376607332544;-0.76446099737036544 -0.77259640662848494 -0.460093134004604;-0.61593929923151791 -0.63439748563730469 -0.71121634167601533],'ss',[0.44967603877531837 0.4524836414570797 0.44587592883026145;0.18247952043761298 0.18417717289483018 0.18019806247902923;0.44967603877531837 0.4524836414570797 0.44587592883026145],'pos',[10.282337649086283 8.8823376490862831 12.082337649086284;4.3254833995939039 7.3254833995939039 2.3254833995939039;5.6313708498984756 7.6313708498984756 6.6313708498984756],'amin',[0.16 0.16 0.16]);
F{8}.Q=cat(3,[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007],[0.025600000000000001 0 0;0 0.044099999999999993 0;0 0 0.067600000000000007]);
end

% ===== REV042: phase-free scalar pair certificate =====
function [B,t]=reservePair42(hn,vn,an,hf,vf,af)
% hf,hn include the maximum support of ALL three physical parts. Future
% acceleration lower bounds are constant only for the existence witness.
% Earliest entry into the invariant far half-space, not a control schedule.
N=numel(af);hn=asRow41(hn,N);vn=asRow41(vn,N);an=asRow41(an,N);hf=asRow41(hf,N);vf=asRow41(vf,N);af=asRow41(af,N);
B=emit40_terminal_eval_brake(hf,vf,af);t=inf(1,N);
for k=1:N
 h=hf(k);v=vf(k);a=af(k);if ~all(isfinite([h,v,a,hn(k),vn(k),an(k)])),B(k)=-1e6;continue;end
 if B(k)>=0,t(k)=0;continue;end
 if a>0
  disc=v*v-2*a*h;if disc<0,continue;end;r=sqrt(max(0,disc));
  if h<0&&v>=0,tk=-2*h/(v+r);else,tk=(r-v)/a;end
 elseif a==0&&v>0,tk=max(0,-h/v);else,continue;end
 if ~isfinite(tk)||tk<0,continue;end;t(k)=tk;
 b=emit40_terminal_eval_qmin(hn(k),vn(k),an(k),tk);
 if isfinite(b),B(k)=max(B(k),b);end
end
end

function b=holdPair42(hn,vn,an,hf,vf,af,H)
% min over [0,H] of max of two scalar lower-bound parabolas. All minima
% lie at an endpoint, stationary point, or intersection of the parabolas.
% No time grid, plant rollout or optimization. Different planes may certify
% different instants; each plane separately covers the entire rigid shape set.
N=numel(af);hn=asRow41(hn,N);vn=asRow41(vn,N);an=asRow41(an,N);hf=asRow41(hf,N);vf=asRow41(vf,N);af=asRow41(af,N);b=-1e6*ones(1,N);
for k=1:N
 h=[hn(k),hf(k)];v=[vn(k),vf(k)];a=[an(k),af(k)];if ~all(isfinite([h,v,a])),continue;end
 ts=[0,H];for i=1:2,if a(i)~=0,w=-v(i)/a(i);if w>0&&w<H,ts(end+1)=w;end;end;end
 % Normalize t by H for root conditioning, then use cancellation-safe roots.
 A=.5*(a(1)-a(2))*H^2;B=(v(1)-v(2))*H;C=h(1)-h(2);
 sc=max(abs([A B C]));if sc>0
  A=A/sc;B=B/sc;C=C/sc;
  if A==0
   if B~=0,w=-C/B;if w>0&&w<1,ts(end+1)=H*w;end;end
  else
   disc=B*B-4*A*C;
   if disc>=0
    sg=1;if B<0,sg=-1;end;q=-.5*(B+sg*sqrt(disc));
    if q==0,ws=-B/(2*A);else,ws=[q/A,C/q];end
    for w=ws,if w>0&&w<1,ts(end+1)=H*w;end;end
   end
  end
 end
 z1=h(1)+v(1)*ts+.5*a(1)*ts.^2;z2=h(2)+v(2)*ts+.5*a(2)*ts.^2;b(k)=min(max(z1,z2));
end
end

function ok=nominalSafe42(C,x,rr,raw44,mode)
if nargin<4||isempty(raw44),raw44=nominal44(C,x,rr);end;if nargin<5,mode=0;end
% Same HLC nominal, same analytic gate, no second optimizer. A/D1 both have
% zero objective at the nominal. Only called at the existing refresh cadence.
ok=false;p=C.p;try
 u=raw44.u;if ~raw44.ok,return;end
 if mode==1,u=min([p.Tmax;p.tauMax],max([p.Tmin;-p.tauMax],u));end
 if ~all(isfinite(u))||any(inputMargin06(u,p)<0),return;end
 E=struct('C',C,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);
 % Same two proof-thrust coordinates already tested by trial09. A third
 % analytic choice matches the actual applied thrust when feasible.
 [g,h]=CBF_REV039_TERMINAL_EVAL('rows',E,u);if all(g>=0)&&all(h>=0),ok=true;return;end
 tf=groundFloor45(E,u);if tf>p.Tmax,return;end
 Ts=unique([tf,max(tf,u(1))],'stable');Ts=Ts(Ts>0&Ts<=p.Tmax&Ts~=E.K39.T);
 if isempty(Ts),return;end
 E.nextT37=Ts;[g,h]=CBF_REV039_TERMINAL_EVAL('rows',E,repmat(u,1,numel(Ts)));ok=any(all(g>=0,1)&all(h>=0,1));
catch,ok=false;end
end

function [n,t]=auditPairState42(E)
% Offline only: maximum derived entry time among committed part certificates.
n=0;t=NaN;if ~isfield(E,'K39'),return;end;K=E.K39;d=K.G.D*K.s;r=emit40_terminal_eval_energy(K,K.T)+d/sqrt(2);cone=d+emit40_terminal_eval_angleE(r);
for i=1:numel(K.options)
 inc=K.incumbent45{i};count=false;
 for part=1:3
  S=K.options{i}{inc(part)};if ~S.pair42,continue;end;count=true;V=S.near;P=S.tail;an=emit40_terminal_eval_acc(V,K.T,K.M,d);af=emit40_terminal_eval_acc(P,K.T,K.M,d);hn=V.pos-emit40_terminal_eval_cap(V,cone);hf=P.pos-emit40_terminal_eval_cap(P,cone);[~,tt]=reservePair42(hn(part),V.v,an,hf(part),P.v,af);if isnan(t),t=tt;else,t=max(t,tt);end
 end
 n=n+count;
end
end

function auditDynamic42()
% Exact test cases: negative near acceleration, zero far acceleration,
% interior crossover, both planes fail, and scalar/batch agreement.
[b,t]=reservePair42(2,-1,-1,-1,1,0);assert(abs(t-1)<1e-12&&abs(b-.5)<1e-12);
[b,t]=reservePair42(1,-1,-1,-2,1,0);assert(b<0&&t==2);
[b,t]=reservePair42(-10,0,-1,1,0,0);assert(b==1&&t==0);
[b,t]=reservePair42(1,0,0,1,-1,0);assert(b<0&&isinf(t));
assert(abs(holdPair42(.6,-1,0,-.4,1,0,1)-.1)<1e-12);
assert(holdPair42(.4,-1,0,-.6,1,0,1)<0);
a=holdPair42([.6 .4],-1,[0 0],[-.4 -.6],1,[0 0],1);assert(norm(a-[.1 -.1],inf)<1e-12);
end


% ===== REV043: current-state alternatives and sensor boundary =====
function d=arcBound43(y,uj,H,c,jmin)
% ydot = uj + gy(y), y''*gy=0, ||gy|| <= c ||y||^2.
% Energy inequality ||y(t)|| <= s+ur*t, and convexity of norm yields
% integral ||y+t*uj|| <= H/2*(s+||y+H*uj||). Integrate the
% gyro defect bound twice. Both this and the previous bound enclose the
% entire SO(3) path length, so their minimum is an upper bound.
s=norm(y);ur=sqrt(sum(uj.^2,1));e=sqrt(sum((y+H*uj).^2,1));
old=H*s+.5*ur*H^2;
new=.5*H*(s+e)+c*(.5*s*s*H^2+(s*ur)*H^3/3+ur.^2*H^4/12);
d=min(old,new)/sqrt(jmin);
end

function W3=geometricNormal43(C,K,W)
% One state-geometric candidate, not a future reference/rollout. Projection
% of current relative position onto the line normal to current velocity.
W3=[];r=K.pG-W.O.p;v=K.vG;v2=v'*v;if v2<=1e-12,return;end
n=r-v*(r'*v/v2);if norm(n)<=1e-8*max(1,norm(r)),return;end;n=n/norm(n);
if norm(n-W.n)<1e-5,return;end
if isfield(W,'near39')&&norm(n-W.near39.n)<1e-5,return;end
W3=emit40_terminal_eval_withNormal(C,W,n);
end

function [P,ok]=directNominal43(x,C,obs,geo,rr,raw44)
if nargin<6||isempty(raw44),raw44=nominal44(C,x,rr);end
% Only an already safe nominal can select this branch. Thus no trajectory
% score can displace it. If not admitted, the established admission proof
% is still needed; this function makes no assertion of universal viability.
p=C.p;H=C.H;M=p.m+p.ml;P=[];ok=false;
try
 u=raw44.u;if ~raw44.ok,return;end
 if any(~isfinite(u))||any(inputMargin06(u,p)<0),return;end
 [~,~,R,~,pg,vg]=state33(x,C);T0=C.J33T;if isPre30(C),T0=C.SD29.P30.T;end
 for T=unique([u(1),T0],'stable')
  if T<=0||T<p.Tmin||T>p.Tmax,continue;end
  Ct=C;Ct.SD29=prepareSD54(p,H,isGenerated39(C));Ct.SD29.active=false;Ct.J33T=T;
  [bg,valid,uw]=jointCert34(x,Ct,1);if ~valid||any(bg<0),continue;end
  Et=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);K=emit40_terminal_eval_prepare(Et,false);
  rad=K.G.D*K.s;er=emit40_terminal_eval_energy(K,T)+rad/sqrt(2);cone=rad+emit40_terminal_eval_angleE(er);
  Q=struct('O',obs,'T',T,'N',0,'dwell',0,'axisIndex',0,'geo',geo,'joint33',true,'sep',{{}},'B0',min(bg),'score',Inf,'at',T/M*R(:,3)-p.g*[0;0;1],'Aend',emit40_terminal_eval_acc(K.ground,T,M,rad),'eEnd',K.s,'dEnd',0,'plane35',zeros(numel(obs),9));
  allOK=true;
  for i=1:numel(obs)
   O=obs(i);r=pg-O.p;ns=[r,vg,Q.at];if vg'*vg>1e-12,ns(:,end+1)=r-vg*(r'*vg/(vg'*vg));end
   best=-Inf;bestW=[];
   for j=1:size(ns,2)
    n=ns(:,j);if norm(n)<1e-9,continue;end;n=n/norm(n);
    W=struct('n',n,'O',O,'ss',eta34(C,O,n),'geo',geo,'ticks39',0);
    S=emit40_terminal_eval_packSchedule(Ct,K,W);[bi,ai]=emit40_terminal_eval_reserve(S,K,T,rad,cone);b=min(bi);
    if b>=0&&b>best,W.capEnd=emit40_terminal_eval_cap(S.tail,cone);W.cap=zeros(3,0);W.Aend=ai;bestW=W;best=b;end
   end
   if isempty(bestW),allOK=false;break;end
   Q.sep{i}=bestW;Q.B0=min(Q.B0,best);Q.Aend=min(Q.Aend,bestW.Aend);Q.plane35(i,:)=[i,best,best,0,0,0,NaN,bestW.Aend,bestW.Aend];
  end
  if ~allOK,continue;end
  Ct.SD29.active=true;Ct.SD29.pre30=true;Ct.SD29.P30=Q;Ct.SD29.phase30=1;Ct.SD29.T=T;
  [B,valid,uw]=jointCert34(x,Ct,1);if ~valid||any(B<0),continue;end
  Et.C=Ct;Et.K39=CBF_REV039_TERMINAL_EVAL('prepare',Et);[gw,hw]=CBF_REV039_TERMINAL_EVAL('rows',Et,uw);[gn,hn]=CBF_REV039_TERMINAL_EVAL('rows',Et,u);
  if all(gw>=0)&&all(hw>=0)&&all(gn>=0)&&all(hn>=0),Q.score=scorePlan34(x,C,Q,1,rr);P=Q;ok=true;return;end
 end
catch
 % The optional direct admission has not been certified. Do not commit it.
 ok=false;P=[];
end
end

function rows=checkSensor43()
% Same object-group rule as ra_sim_sensor_detect; no retained observations.
p=struct('sensor',5);x=zeros(24,1);Q=.2^2*eye(3);
W=struct('p',{[4;0;0],[9;0;0],[8;0;0]},'Q',{Q,Q,Q},'objectName',{'A','A','B'});
[~,ids]=observe27(W,x,p,false);a=isequal(ids,[1 2]);
x(1)=-20;[~,ids]=observe27(W,x,p,false);b=isempty(ids);
x(1)=9;[~,ids]=observe27(W,x,p,false);c=isequal(ids,[1 2 3]);
rows={'WHOLE_OBJECT_GROUP',5,true,a,a;'CURRENT_ONLY_EXIT',5,true,b,b;'CURRENT_ONLY_REENTRY',5,true,c,c};assert(a&&b&&c,'REV043 current snapshot audit');
end

function auditSnapshot43(C)
% OFFLINE mutation test: a prior obstacle disappears and one remains.
% The geometry is a fixture only; not used by any flight call.
[x,~,rr,~,W]=caseGeneral34(C,343);[~,~,lb]=unseenBound27(C,x);if lb<0,return;end
p=C.p;C.J33T=jointT33(p);C.SD29=prepareSD29(p,C.H);C.SD29.active=true;C.SD29.pre30=true;C.SD29.phase30=1;
P=struct('N',0,'T',C.J33T,'O',W,'sep',{{}});
for i=1:3,n=[1;0;0];P.sep{i}=struct('O',W(i),'n',n,'ss',eta34(C,W(i),n),'geo',1);end
C.SD29.P30=P;[C,obs,ids,ev]=update34(C,x,rr,W([1 3]),[1 3],1:3,1,2);
assert(ev.ok&&isequal(ids,[1 3])&&isequaln(obs,W([1 3]))&&numel(C.SD29.P30.sep)==2,'REV043 removal mutation');
[C,obs,ids,ev]=update34(C,x,rr,W([]),[],ids,1,3);
assert(ev.ok&&isempty(obs)&&isempty(ids),'REV043 empty snapshot mutation');
if isPre30(C),assert(isempty(C.SD29.P30.O)&&isempty(C.SD29.P30.sep),'REV043 empty snapshot stale geometry');end
% Arc formula check: zero and arbitrary batch, old bound inclusion.
y=[.02;-.01;.03];uj=[zeros(3,1),-y/C.H,y/C.H];d=arcBound43(y,uj,C.H,C.SD29.c,min(p.J));
old=(norm(y)*C.H+.5*sqrt(sum(uj.^2,1))*C.H^2)/sqrt(min(p.J));assert(all(d<=old+1e-14)&&all(d>=0));
for i=1:3,assert(abs(d(i)-arcBound43(y,uj(:,i),C.H,C.SD29.c,min(p.J)))<1e-12);end
end


% ===== REV044: current tick exact reuse; never reuse across state or certificate =====
function N=nominal44(C,x,rr)
N=struct('u',nan(4,1),'ok',false,'err','','ms',0,'stage55',[NaN NaN]);t=tic;p=C.p;H=C.H;F=C.gain{1};F2=C.gain{2};F4=C.gain{3};
try
 q=x(19:21);b=rotation03(x(4:6))*[0;0;1];assert(abs(q(3)*(q'*b))>1e-12,'Original thrust chart singular');t55=tic;vf=Vfd_SuspendedLoadxyDst([],H,hlcx06(x),reshape(rr,1,28),F);N.stage55(1)=1000*toc(t55);t55=tic;N.u=fromJet06(x,rr,p,vf,F2,F4,zeros(3,1));N.stage55(2)=1000*toc(t55);N.ok=all(isfinite(N.u));
catch ME,N.err=[' raw:',ME.message];end;N.ms=1000*toc(t);
end

function K=prefixContext44(E)
C=E.C;G=C.SD29;P=G.P30;j=G.phase30;p=C.p;H=C.H;
[q,qd,R,y,pg,vg]=emit40_prefix_eval_state33(E.x,C);
K=struct('pg',pg,'vg',vg,'r0',emit40_prefix_eval_energy33(q,qd,R,P.T,p),'ee',norm(y-P.Y(:,j)),'dd',norm(R-P.R(:,:,j),'fro')/sqrt(2),'f',exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1)))),'pn',zeros(1,numel(P.sep)),'vn',zeros(1,numel(P.sep)),'p0',zeros(1,numel(P.sep)),'v0',zeros(1,numel(P.sep)));
for i=1:numel(P.sep)
 W=P.sep{i};K.pn(i)=W.n'*(pg-W.O.p);K.vn(i)=W.n'*vg;
 if isfield(W,'near39'),V=W.near39;K.p0(i)=V.n'*(pg-V.O.p);K.v0(i)=V.n'*vg;end
end
end

% Original REV043 evaluator, for preflight only.
function [g,hm,diagRows]=referencePrefix44(E,U)
C=E.C;p=C.p;G=C.SD29;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=emit40_prefix_eval_state33(E.x,C);s=norm(y);beta=emit40_prefix_eval_tilt33(R);cg=emit40_prefix_eval_groundCap33(C);P=[];j=1;no=0;P=G.P30;T=P.T;j=G.phase30;no=3*numel(P.sep);
assert(~isempty(P)&&j<=P.N,'Prefix evaluator domain');ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);diagRows=nan(4,2,N);
flex=isfield(E,'nextT37')&&(isempty(P)||j>P.N);if flex,Ts=E.nextT37;assert(numel(Ts)==N,'Certificate parameter/candidate size');else,Ts=repmat(T,1,N);end
for l=1:N
 T=Ts(l);if ~isfinite(T)||T<=0,continue;end;r0=emit40_prefix_eval_energy33(q,qd,R,T,p);
 u=U(:,l);m=emit40_prefix_eval_inputMargin06(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 if u(1)<0,continue;end;ho=zeros(0,1);ro=ho;
 if ~isempty(P)&&j<=P.N
  ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);f=exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1))));ep=f*(ee+H*(norm((u(2:4)-P.tau(:,j))./sqrt(p.J))+P.defect(j)));dp=dd+H*ep/sqrt(min(p.J));en=emit40_prefix_eval_energyBound37(r0,P.arc(j)+H*ep/sqrt(min(p.J)),H,u(1),T,p);
  betaH=acos(max(-1,min(1,P.zmin(j))))+emit40_prefix_eval_chord33(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;hg=emit40_prefix_eval_quadMin29(pg(3),vg(3),aZ,H)-P.Ground.cap(:,j);rg=emit40_prefix_eval_suffix30(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  for i=1:numel(P.sep)
   W=P.sep{i};aN=u(1)/M*max(-1,W.bmin(j)-dp)-p.g*W.n(3);pn=W.n'*(pg-W.O.p);vn=W.n'*vg;pt=pn+vn*H+.5*aN*H^2;vt=vn+aN*H;
   if isfield(W,'near39')
    V=W.near39;an=u(1)/M*max(-1,V.bmin(j)-dp)-p.g*V.n(3);p0=V.n'*(pg-V.O.p);v0=V.n'*vg;
    ho=[ho;emit40_prefix_eval_quadMin29(p0,v0,an,H)-V.cap(:,j)];ro=[ro;CBF_REV039_PREFIX_RESERVE(W,[],[],j+1,H,[p0+v0*H+.5*an*H^2;v0+an*H;pt;vt])/.1];
   else,ho=[ho;emit40_prefix_eval_quadMin29(pn,vn,aN,H)-W.cap(:,j)];ro=[ro;emit40_prefix_eval_suffix30(pt,vt,W,j+1,H)/.1];end
  end

 end
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+emit40_prefix_eval_angleEnergy33(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);emit40_prefix_eval_mn10(ho),emit40_prefix_eval_mn10(ro)];
end
end


function [n,err]=auditReuse44(C)
% Manufactured contexts exercise every cached plane field, not a mission or
% a safety proof. Compare all rows including infeasible inputs, no solver.
[x,~,rr,~,W]=caseGeneral34(C,343);p=C.p;H=C.H;C.J33T=jointT33(p);N=3;
[~,~,R,y]=state33(x,C);n=0;err=0;
raw=nominal44(C,x,rr);assert(raw.ok,'REV044 nominal fixture');
vf=Vfd_SuspendedLoadxyDst([],H,hlcx06(x),reshape(rr,1,28),C.gain{1});ur=fromJet06(x,rr,p,vf,C.gain{2},C.gain{3},zeros(3,1));assert(isequal(raw.u,ur),'REV044 nominal reuse mismatch');
for no=[0 1 3]
 for pairs=0:1
  P=struct('N',N,'T',C.J33T,'Y',repmat(y,1,N+1),'R',repmat(R,1,1,N+1),'tau',zeros(3,N),'defect',zeros(1,N),'arc',zeros(1,N),'zmin',repmat(R(3,3),1,N),'e',.03*ones(1,N+1),'d',.02*ones(1,N+1),'en',.3*ones(1,N+1),'sep',{{}},'O',W(1:no));
  P.Ground=finishScalar34(scalarPlan34(N,ones(1,N),[.3;.6;1],1),H);
  for i=1:no
   v=[-1;.3*i;.2];v=v/norm(v);S=finishScalar34(scalarPlan34(N,[-.1,.2,.3],[.4;.7;1],.5),H);S.O=W(i);S.n=v;S.bmin=repmat(v'*R(:,3),1,N);
   if pairs,V=S;V.n=-v;V.bmin=-S.bmin;V.Aend=-.3;S.near39=V;end;P.sep{i}=S;
  end
  Ct=C;Ct.SD29.active=true;Ct.SD29.pre30=true;Ct.SD29.P30=P;
  for j=1:N
   Ct.SD29.phase30=j;E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
   U=[0 P.T p.Tmax P.T P.T;zeros(3,3),.1*p.tauMax,-.2*p.tauMax];E.K44prefix=prefixContext44(E);
   [a,h,d]=referencePrefix44(E,U);[b,k,e]=CBF_REV039_PREFIX_EVAL(E,U);
   assert(isequaln(a,b)&&isequaln(h,k)&&isequaln(d,e),'REV044 prefix cache mismatch');
   F=rmfield(E,'K44prefix');[b,k,e]=CBF_REV039_PREFIX_EVAL(F,U);assert(isequaln(a,b)&&isequaln(h,k)&&isequaln(d,e),'REV044 uncached prefix mismatch');n=n+size(U,2);
  end
 end
end
% A projection minimizes its scaled real-input squared norm over the box.
zr=[-2;3;.2;-.1];z0=min(1,max(-1,zr));assert(all(z0==[-1;1;.2;-.1]));
for k=1:100,z=sin((1:4)'*k);assert(norm(z-zr)^2>=norm(z0-zr)^2-1e-12);end
end

function auditDSeed44(E)
% Exact same per-state source comparison as REV043, kept out of the control path.
p=E.C.p;H=E.C.H;rd=residual06(E.x,E.seed,p,H,E.rr,E.C.gain{:});Jd=jacResidual06(E.x,E.seed,diag(E.scale),p,H,E.rr,E.C.gain{:});
assert(norm(E.DseedValue44-rd,inf)<1e-8*(1+norm(rd,inf))&&norm(E.Jseed-Jd,inf)<1e-8*(1+norm(Jd,inf)),'D polynomial seed audit mismatch');
end


% ===== REV045: part-wise complete geometric certificates =====
function leaf=partLeaves45(W)
if isfield(W,'part45'),leaf=W.part45;assert(iscell(leaf)&&numel(leaf)==3,'REV045 part count');else,leaf={W,W,W};end
for i=1:3,assert(~isfield(leaf{i},'part45'),'REV045 recursive certificate');end
end
function W=compactPart45(W)
% Only fields needed by the generated terminal evaluator; no rollout data.
W0=struct('O',W.O,'n',W.n,'ss',W.ss,'geo',W.geo,'ticks39',0);
if isfield(W,'near39'),V=W.near39;W0.near39=struct('O',V.O,'n',V.n,'ss',V.ss,'geo',V.geo,'ticks39',0);end
W=W0;
end
function W=joinParts45(leaf)
for i=1:3,leaf{i}=compactPart45(leaf{i});end
W=leaf{1};if ~(isequaln(W,leaf{2})&&isequaln(W,leaf{3})),W.part45=leaf;end
end
function yes=hasPair45(W)
L=partLeaves45(W);yes=any(cellfun(@(a)isfield(a,'near39'),L));
end
function [opts,k]=addOption45(C,K,opts,W)
W=compactPart45(W);
for k=1:numel(opts),if isequaln(opts{k}.W,W),return;end;end
k=numel(opts)+1;opts{k}=emit40_terminal_eval_packSchedule(C,K,W);
end
function [n,err]=auditParts45(C)
% Test that committed distinct certificates are actually read by member and
% scalar/batch rows. Old complete common-plane option remains in the union.
[x,~,rr,~,world]=caseGeneral34(C,343);p=C.p;C.J33T=jointT33(p);C.SD29.active=true;C.SD29.pre30=true;C.SD29.phase30=1;n=0;err=0;
for geo=1:2
 for no=[1,3]
  P=struct('N',0,'T',C.J33T,'O',world(1:no),'sep',{{}});
  for i=1:no
   leaf=cell(1,3);for j=1:3,v=[-1;.12*j;.25*(j-2)];v=v/norm(v);O=world(i);W=struct('O',O,'n',v,'ss',eta34(C,O,v),'geo',geo);if j==2,V=W;V.n=-v;V.ss=eta34(C,O,V.n);W.near39=V;end;leaf{j}=W;end
   P.sep{i}=joinParts45(leaf);
  end
  C.SD29.P30=P;E=struct('C',C,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);K=emit40_terminal_eval_prepare(E,false);E.K39=CBF_REV039_TERMINAL_EVAL('prepare',E);
  for i=1:no,assert(numel(K.options{i})==3&&isequal(K.incumbent45{i},(1:3).'),'REV045 incumbent mapping');end
  [B,~,~,meta]=emit40_terminal_eval_member(x,C);d=K.G.D*K.s;cone=d+emit40_terminal_eval_angleE(emit40_terminal_eval_energy(K,K.T)+d/sqrt(2));
  for i=1:no,for j=1:3,[b,a,h]=emit40_terminal_eval_reserve(K.options{i}{j},K,K.T,d,cone);ix=3*(i-1)+j;assert(isequaln(B(5+ix),b(j))&&isequaln(meta(ix,1:3),[h(j),b(j),a]),'REV045 member leaf mismatch');end;end
  U=[0 C.J33T p.Tmax C.J33T C.J33T;zeros(3,3),.1*p.tauMax,-.2*p.tauMax];E.nextT37=[C.J33T C.J33T p.Tmax .9*C.J33T 1.1*C.J33T];[e,cnt]=checkBatch41(E,U);n=n+cnt;err=max(err,e);
  % Coordinate coverage on every feasible ground-thrust interval.
  tf=groundFloor45(E,U);for k=1:size(U,2),if tf(k)<=p.Tmax,tu=(tf(k)+p.Tmax)/2;z5=(tu-tf(k))/E.scale(1);assert(z5>=0&&z5<=2&&abs(tf(k)+E.scale(1)*z5-tu)<1e-12,'REV045 thrust coordinate');end;end
 end
end
end
function T=recoveryAudit45(P,D,H)
% Offline-only geometric progress, not a controller objective or constraint.
rows=cell(0,15);if ~isempty(P)
 [G,la,ca,ge,mo]=findgroups(P.Param,P.Case,P.Geometry,P.Mode);
 for i=1:numel(la)
  a=P(G==i,:);[~,ix]=sort(a.Tick);a=a(ix,:);[best,j]=max(a.FullSystemForwardClearance_m);hit=find(a.AllPartsBeyondAllObstacles,1);first=NaN;if ~isempty(hit),first=H*a.Tick(hit);end
  fin=a.FullSystemForwardClearance_m(end);vf=a.ForwardLoadSpeed_mps(end);cls='NOT_PASSED_OTHER';if fin>=0,cls='PASSED_AT_END';elseif best>=0,cls='PASSED_THEN_RETURNED';elseif vf<0&&best>fin,cls='RETREAT_AT_END';elseif vf>0,cls='FORWARD_AT_END';end
  lab45=char(string(la(i)));mask=strcmp(D.Param,lab45)&D.Case==ca(i)&D.Geometry==ge(i)&D.Mode==mo(i);dd=D(mask,:);crossm=NaN;vert=NaN;if ~isempty(dd),crossm=max(dd.CrossTrack_m);vert=max(abs(dd.VerticalError_m));end
  rows(end+1,:)={lab45,ca(i),ge(i),mo(i),H*a.Tick(end),first,H*a.Tick(j),best,fin,best-fin,vf,crossm,vert,a.PositionError_m(end),cls};
 end
end
T=tab07(rows,{'Param','Case','Geometry','Mode','Duration_s','FirstPass_s','BestClearanceTime_s','BestClearance_m','FinalClearance_m','RetreatFromBest_m','FinalForwardSpeed_mps','MaxCrossTrack_m','MaxVerticalError_m','FinalPositionError_m','Classification'});
end

function T=groundFloor45(E,U)
% Necessary terminal certificate condition A_z>=0. The lower bound is on
% the proof thrust Tstar only, not the applied thrust. Same angular bound
% and ground projection as the generated row. Other ground braking rows,
% body/cable and obstacle rows are still evaluated unchanged.
K=E.K39;p=K.p;G=K.G;H=K.H;y=K.y;uj=U(2:4,:)./sqrt(p.J);
if isfield(G,'tight54')&&G.tight54&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50)
 [sp,delta]=angularEnvelope54(y,uj,H,G.c,min(p.J));
else
 s=K.s;ur=sqrt(sum(uj.^2,1));sp=sqrt(sum((y+H*uj).^2,1))+G.c*H*(s*s+s*ur*H+ur.^2*H^2/3);if ~isfield(E,'legacyBounds48')||~E.legacyBounds48,if ~isfield(E,'legacyMomentum50')||~E.legacyMomentum50,sp=momentumBound50(y,uj,H,G.c);end;end;delta=arcBound43(y,uj,H,G.c,min(p.J));
end
rad=delta+G.D*sp;
P=K.ground;z=P.dot.*cos(rad)-sqrt(max(0,1-P.dot^2)).*sin(rad);z(P.az+rad>=pi)=-1;
if ~isfield(E,'legacyBounds48')||~E.legacyBounds48
 R48=rotationEnvelope48(K,U);z=max(z,tailDot48(P,K.G.D*sp,R48));
end
% Clip only impossible (>Tmax) floors for numerical conditioning. Such
% candidates still fail the unchanged hard Tstar box/angle/ground rows.
T=max(p.Tmin,min(p.Tmax+2*E.scale(1),K.M*p.g./max(z,1e-12)));
end
function T=floorDiag45(E,d)
T=NaN;if isfield(E,'K39')&&isfield(d,'u')&&numel(d.u)==4,T=groundFloor45(E,d.u);end
end


% ===== REV046 archived trajectory kernel; init/GUI adapter only changed =====
function [opts,st,blend,cal]=initializeMotion46(C,methodName)
H=C.H;cal=struct('rank',NaN,'sh',NaN,'sf',NaN,'rho',NaN,'rel',NaN,'ms',0);
assert(isscalar(H)&&isfinite(H)&&H>0,'CBFTraj:Period','HLC period mismatch.');
% This is the exact 25 ms tested contract; other periods require a separate validation.
assert(abs(H-.025)<1e-10,'CBFTraj:Period','The verified motion correction contract requires a 25 ms period.');
% Select once per flight. Historical internal identifiers are kept only
% to reproduce the previously verified option sets without retuning.
switch char(methodName)
 case 'DAMPED_RETURN'
  method='MOTION_GROUND226';
 case 'PROGRESS_RETURN'
  method='MOTION_PROGRESS_PARTIAL228';
 case 'HLC_LAYER_DECOUPLED'
  method='MOTION_LAYER_BLOCK236';
 otherwise
  error('CBFTraj:Method','Unsupported motion correction method: %s',char(methodName));
end
method219=method;block236=strcmp(method,'MOTION_LAYER_BLOCK236');preflight234=block236||strcmp(method,'MOTION_PREFLIGHT234');hierarchy233=strcmp(method,'MOTION_HIERARCHY233');if hierarchy233||preflight234,method='MOTION_PROGRESS_PARTIAL228';end;issuedGuard231=strcmp(method,'MOTION_ISSUED_PROGRESS231');progressGuard229=issuedGuard231||strcmp(method,'MOTION_GUARDED_PROGRESS229');progressCarry228=progressGuard229||any(strcmp(method,{'MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));ground226=progressGuard229||any(strcmp(method,{'MOTION_GROUND226','MOTION_FINAL227','MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));partial225=progressGuard229||any(strcmp(method,{'MOTION_PARTIAL225','MOTION_FINAL227','MOTION_PROGRESS_PARTIAL228'}));reset224=strcmp(method,'MOTION_RESET224');dwell222=strcmp(method,'MOTION_DWELL222');noGuide219=strcmp(method,'MOTION_DAMP219')||dwell222||reset224||partial225||ground226;if noGuide219,method='GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_TRACK211_HALF';end
opts=directionOptions158();opts.trackingCap=false;opts.returnCap=true;opts.smoothReturn=true;opts.adaptiveCurve=true;opts.detourEnabled=true;opts=stallOptions162(opts,H);opts.relativeDamping=false;opts.geoDamping=contains(method,'GEO')||strcmp(method,'ALL171');opts.returnRamp174=strcmp(method,'GEO_RAMP');opts.stallAssist178=strcmp(method,'GEO_STALL')||startsWith(method,'GEO_STALL_CONT');opts.stallContinuous180=startsWith(method,'GEO_STALL_CONT');opts.freeDamping182=contains(method,'_FREE');opts.levelDetour182=startsWith(method,'GEO_STALL_CONT_FREE_LEVEL');opts.geomDir186=strcmp(method,'GEO_STALL_CONT_FREE_GEOM');opts.damp3d186=false;opts.shapeGuide187=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE187')||startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.commonReturn188=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.dampScale187=1;if endsWith(method,'_HALF'),opts.dampScale187=.5;elseif endsWith(method,'_OFF'),opts.dampScale187=0;end
opts.screen203=0;if contains(method,'_LINEZERO203_'),opts.screen203=1;elseif contains(method,'_SHAPEZERO203_'),opts.screen203=2;end
opts.cont204=contains(method,'_CONT204_');opts.common205=true;opts.chord207=contains(method,'_CHORD207_');opts.mix208=contains(method,'_MIX208_');opts.preview209=contains(method,'_PREVIEW209_');opts.guard210=contains(method,'_GUARD210_');opts.track211=contains(method,'_TRACK211_');
opts.local200=contains(method,'_LOCAL200_')||contains(method,'_BOTH200_');opts.phase200=contains(method,'_PHASE200_')||contains(method,'_BOTH200_');
opts.reserve199=contains(method,'_RESERVE199_');opts.steer198=contains(method,'_STEER198_');opts.keepPlane191=contains(method,'191_');opts.resume191=contains(method,'_RESUME191_');
opts.returnScale195=1;opts.guideScale195=1;opts.progress196=contains(method,'_PROGRESS196_');
if contains(method,'_RET195_')||contains(method,'_BOTH195_'),opts.returnScale195=1.5;end
if contains(method,'_GUIDE195_')||contains(method,'_BOTH195_'),opts.guideScale195=1.5;end
if contains(method,'_GATE191_'),opts.stallAssist178=false;opts.stallContinuous180=false;end
opts.vector189=contains(method,'_RAY');opts.norm189=contains(method,'_RAY_NORM');
opts.motion217=0;if strcmp(method,'CBF_ONLY217'),opts.motion217=1;elseif strcmp(method,'MOTION_ONLY217'),opts.motion217=2;elseif strcmp(method,'MOTION_RETURN217'),opts.motion217=3;elseif strcmp(method,'MOTION_RESUME218'),opts.motion217=4;end
if opts.motion217>0
 % A/B/C share the actual geometry provider and retained recovery scales.
 % No detour, autonomous damping, preview, new HLC or additional input solve.
 opts.geoDamping=false;opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;
 opts.screen203=2;opts.phase200=true;opts.chord207=true;opts.track211=false;
end
% REV228: closed gate uses the existing REV162 longitudinal velocity-error
% demand only. Do not re-enable the geometric damping removed by TRACK211.
opts.progressCarry228=progressCarry228;opts.progressGuard229=progressGuard229;opts.issuedGuard231=issuedGuard231;opts.hierarchy233=hierarchy233;opts.preflight234=preflight234;
if progressCarry228,opts.track211=false;opts.geoDamping=false;end
opts.noGuide219=noGuide219;opts.dwell222=dwell222;opts.reset224=reset224;opts.partial225=partial225;opts.ground226=ground226;method=method219;
if noGuide219,opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;end

if opts.preflight234
 cal=prepareCalibration46(C);opts.calibration234=cal;opts.calibration234.block236=block236;
end
opts.correctionMethod=char(methodName);
opts=geometryAdapter46(opts,C);
st=phaseInit151();blend=-expm1(-H/.15);
end

function [st,after,d,q]=stepMotion(st,evt,p,v,pD,before,parts,blend,o)
% No HLC evaluation or plant advance here. Reject unverified combinations.
assert(o.noGuide219&&~o.progressGuard229&&~o.detourEnabled&&~o.stallAssist178, ...
 'CBFTraj:Policy','Only registered motion correction policies are permitted.');
switch o.correctionMethod
 case 'DAMPED_RETURN'
  assert(o.track211&&~o.preflight234&&~o.partial225,'CBFTraj:Policy','Invalid damped-return configuration.');
 case 'PROGRESS_RETURN'
  assert(~o.track211&&~o.geoDamping&&~o.preflight234&&o.partial225,'CBFTraj:Policy','Invalid progress-return configuration.');
 case 'HLC_LAYER_DECOUPLED'
  assert(o.preflight234&&o.calibration234.block236&&~o.geoDamping&&o.partial225,'CBFTraj:Policy','Invalid layer-decoupled configuration.');
 otherwise
  error('CBFTraj:Policy','Unknown motion correction policy.');
end
assert(isfield(evt,'active')&&isfield(evt,'returnGate')&&~(evt.active&&evt.returnGate),'CBFTraj:Event','Inconsistent physical event.');
assert(numel(before)==28&&all(isfinite(before(:)))&&isreal(before),'CBFTraj:Jet','Invalid reference jet.');
[st,after,d,q]=candidateStep164(st,evt,p,v,pD,before,parts,blend,o,'GUARDED_XYZ');
end

function s=phaseInit151()
s=struct('mode',0,'quiet',0,'age',0,'corr',zeros(3,7),'trackingError',zeros(3,2),'detourAxis',zeros(3,1),'detourName','','detourComponent',NaN,'stallCount',0,'stallLatched',false,'stallName','','stallComponent',NaN,'returnAuthority174',0);
end

function o=directionOptions157()
% Trial guide parameters only. Neither input limits nor CBF settings change.
o=struct('alongReturnCap',.5,'crossReturnCap',.35,'returnGain',.6,'crossDamping',.25,'forwardLook',.75,'backLook',.25,'margin',.15,'quietSamples',16);
end

function o=directionOptions158()
o=directionOptions157();
o.zeroDirectionSpeed=.005;o.fullDirectionSpeed=.05;
o.curveMarginCap=.25;o.lookTimeCap=1.5;o.trackingCap=true;o.returnCap=true;o.smoothReturn=false;o.adaptiveCurve=false;
end

function o=stallOptions162(o,H)
% Trial stall detector, not a speed cap: 10% of the existing cross-return
% speed scale, twice the existing quiet interval. No dependence on route speed.
o.stallSpeed=.1*o.crossReturnCap;o.stallSamples=2*o.quietSamples;o.stallTime=H*o.stallSamples;
end

function [s,after,d,partial]=candidateStep164(s,evt,p,v,pD,before,parts,blend,o,method)
partial=emptyPartial164();
% Single production law from REV162 STALL_GUIDE. No HLC/CBF calls.
after=before;d=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',evt.returnGate, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
if isfield(o,'motion217')&&o.motion217>0
 [s,after,d,partial]=motionStep217(s,evt,p,v,pD,before,parts,blend,o,d,partial);return;
end
useProgress196=isfield(o,'progress196')&&o.progress196;
d.progress196=nan(1,9);progressLow196=false;d.cont204=[0,0,0,s.returnAuthority174,0,0];
if useProgress196
 [s,progressLow196,d.progress196]=progressWindow196(s,p,before(1:3),before(5:7),parts,o);
end
if ~evt.active&&s.mode==0,return;end
vb=before(5:7);ep=p-before(1:3);ev=v-vb;
[n,d.directionWeight,sp]=localDirection(vb,o);w=d.directionWeight;
stallChecked=false;veto210=false;
o.referenceDirection182=n;o.referenceWeight182=w;
continuous=isfield(o,'stallContinuous180')&&o.stallContinuous180;
resume191=isfield(o,'resume191')&&o.resume191;hasPlane191=norm(s.detourAxis)>1e-10&&~isempty(s.detourName);
assist=isfield(o,'stallAssist178')&&o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&(sp>=o.fullDirectionSpeed||(resume191&&hasPlane191))&&(norm(v)<=o.stallSpeed||s.stallLatched);
if useProgress196
 % A complete displacement window is a dwell test in its own right. Keep
 % existing absolute-speed and static-reference behavior, add moving case.
 progressAssist196=o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&sp>o.zeroDirectionSpeed&&(progressLow196||(s.stallLatched&&isfield(s,'progress196')&&s.progress196.activated));
 assist=assist||progressAssist196;d.progress196(9)=double(progressAssist196);
end
d.plane191=nan(1,7);d.return200=nan(1,12);d.chord207=nan(1,7);d.mix208=nan(1,5);d.preview209=nan(1,9);
local200=isfield(o,'local200')&&o.local200;
% Only return-gated corridor/partial checks use the new options. Keep guide
% geometry, outward demand, and active-CBF stall logic unchanged.
og=o;screen203=0;if isfield(o,'screen203')&&evt.returnGate&&~evt.active,screen203=o.screen203;end
if evt.returnGate||assist
    d.blocked=false;
    useCommon=isfield(o,'commonReturn188')&&o.commonReturn188;
    if ~isempty(parts)||useCommon||screen203==2||(local200&&evt.returnGate&&~evt.active)
        gt=tic;
        if useCommon,[o.pairs188,o.ground188,o.normal188]=guideGeometry187(p,pD,parts,o);end
        og=o;
        if screen203>0,og.margin=0;end % remove only extra return reserve; keep curve allowance
        if screen203==2
            if isfield(o,'geometrySpec205'),o.geometryPacket205=geometryFromSpec205(o.geometrySpec205,p,pD,parts);og=o;og.margin=0;end
            [og.pairs188,og.ground188,og.normal188]=guideGeometry187(p,pD,parts,o);
        end
        % REV226: obstacle corridor and physical-plane screen have different
        % semantics. The plane uses the actual selected translation and
        % actual candidate velocity chord, not the artificial tangent strip.
        useGround226=isfield(o,'ground226')&&o.ground226&&isfield(og,'normal188')&&~isempty(og.normal188);
        if useGround226
            og.floorNormal226=og.normal188;og.floorGaps226=og.ground188;
            og.normal188=[]; % obstacle geometry unchanged; explicit plane test below
        end
        [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
        % Alternative only after the existing full transverse corridor blocks.
        % Use the SAME packet and extent; do not allow a short local chord alone.
        if screen203==2&&d.blocked&&isfield(o,'chord207')&&o.chord207&&w>0
            [vc207,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [ok207,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vc207,og);
            if ok207,d.blocked=false;ib=0;end
        end
        if useGround226
            [vc226,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            sf226=groundSlack226(og.floorGaps226,og.floorNormal226,-ep);
            sc226=groundSlack226(og.floorGaps226,og.floorNormal226,partialChord225(vc226,o));
            veto226=sf226< -1e-10||sc226< -1e-10;
            d.ground226=[1,min(og.floorGaps226),sf226,sc226,double(veto226)];
            if veto226,d.blocked=true;if d.chord207(7)==1,d.chord207(7)=0;end;end % vetoed chord not admitted
        end
        % Keep legacy screen for stall-only evaluation. When return gate is
        % open, LOCAL200 replaces it with the actual candidate direction.
        if local200&&evt.returnGate&&~evt.active
            legacyBlocked=d.blocked;
            [B200,h200,n200]=guideGeometry187(p,pD,parts,o);
            [vc200,alpha200]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [clear200,ib,slack200,floor200,delta200]=returnScreen200(B200,h200,n200,vc200,o);
            d.blocked=~clear200;
            d.return200=[double(legacyBlocked),double(d.blocked),slack200,floor200,vc200(:).',delta200(:).',alpha200,norm(vc200)];
        end
        d.geometryMs=1000*toc(gt);
        if d.blocked&&ib>0
            d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;
            if s.mode==1&&~(isfield(o,'noGuide219')&&o.noGuide219)
                dt=tic;stallChecked=true;
                if useProgress196&&isfield(s,'progress196')&&(~strcmp(s.stallName,parts(ib).obstacleName)||~isequal(s.stallComponent,parts(ib).componentIndex)),s.progress196.activated=false;end
                [s,engaged,d.stallStart]=stallGate(s,parts(ib),ep,v,o);
                if useProgress196&&progressLow196&&norm(ep)>.005
                    same196=progressSamePart196(s,parts(ib));d.progress196(7)=double(same196);
                    if same196&&~engaged
                        s.stallCount=o.stallSamples;s.stallLatched=true;engaged=true;d.stallStart=true;d.progress196(8)=1;s.progress196.activated=true;
                    end
                end
                % Resume only a genuinely re-stalled, off-goal encounter with
                % the SAME blocker after an earlier selected orbit. Do not
                % turn ordinary CARRY into guidance at high measured speed.
                canResume191=resume191&&hasPlane191&&strcmp(s.detourName,parts(ib).obstacleName)&&isequal(s.detourComponent,parts(ib).componentIndex)&&norm(v)<=o.stallSpeed&&norm(ep)>.005;
                resumed191=canResume191&&~engaged;
                if resumed191,s.stallLatched=true;s.stallCount=o.stallSamples;engaged=true;end
                d.plane191(5:7)=[canResume191,resumed191,norm(v)];
                if engaged
                    if isfield(o,'shapeGuide187')&&o.shapeGuide187
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186,pa191,d.preview209]=detourGuide187(s,parts,ib,p,pD,ep,v,o);d.plane191(1:4)=pa191;
                    elseif isfield(o,'geomDir186')&&o.geomDir186
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186]=detourGuide186(s,parts,ib,p,pD,ep,v,o);
                    else
                        [d.detourGuide,d.detourWeight,d.detourTangent,s]=detourGuide(s,parts(ib),p,pD,ep,v,o);
                    end
                end
                d.detourMs=1000*toc(dt);
            end
        end
    end
    d.allowed=evt.returnGate&&~d.blocked;
    % REV210: supplement the established corridor; never replace it with a
    % local chord. CHORD207 already applied the same local witness when used.
    % Use the current packet, no dynamics replay or new clearance reserve.
    if screen203==2&&d.allowed&&isfield(o,'guard210')&&o.guard210&&d.chord207(7)~=1
        t210=tic;
        [vc210,a210]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
        [ok210,i210,sl210,fl210,dp210]=returnScreen200(og.pairs188,og.ground188,og.normal188,vc210,og);
        d.return200=[0,double(~ok210),sl210,fl210,vc210(:).',dp210(:).',a210,norm(vc210)];
        veto210=~ok210;
        if veto210
            d.allowed=false;d.blocked=true;
            if i210>0,d.blockerName=parts(i210).obstacleName;d.blockerComponent=parts(i210).componentIndex;end
        end
        d.geometryMs=d.geometryMs+1000*toc(t210);
    end
end
if ~stallChecked,s.stallCount=0;if assist,s.stallLatched=false;end;end
% Only modify the blocked, gated carry demand. Preserve detour precedence and low-speed behavior.
if evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==0&&~veto210&&~strcmp(method,'REV162_BASELINE')
    ts=tic;
    if strcmp(method,'GUARDED_XYZ')
        partial=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif strcmp(method,'LOCAL_XYZ')
        partial=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif w==1
        partial=choosePartial164(parts,p,pD,ep,n,w,d.curveAllowance,og,method);
    end
    partial.ms=1000*toc(ts);
end
% Evaluate partial candidates on top of the actual retained guide demand.
% Only gated CARRY, same full protected shape packet, no new phase transition.
if isfield(o,'mix208')&&o.mix208&&screen203==2&&s.mode==1&&evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==1
 ts=tic;[partial,d.mix208]=guidePartial208(ep,ev,vb,n,w,d.curveAllowance,og,s.trackingError(:,2),blend,d.detourGuide);
 partial.ms=1000*toc(ts);
end
if isfield(o,'geoDamping')&&o.geoDamping&&~evt.returnGate
 raw=geoTerm171(parts,p,pD,ev,n,w,o);scale=1;if isfield(o,'dampScale187'),scale=o.dampScale187;end
 o.geoTerm=scale*raw;d.damp187=[raw(:).',o.geoTerm(:).',scale,norm(v),sp,double(d.detourWeight>0),double(evt.active)];
end
% REV204: only a decaying carry-over of an already requested return.
% The normal gate and CARRY/RETURN state machine remain unchanged.
% Do not change the legacy stall screen or override a selected detour.
o.continue204=false;
if isfield(o,'cont204')&&o.cont204&&isfield(evt,'same204')&&evt.same204&&evt.active&&~evt.returnGate
 d.cont204(1)=1;
 if s.returnAuthority174>eps&&s.mode~=0&&d.detourWeight==0&&~partial.applied
  t204=tic;d.cont204(2)=1;
  o204=o;o204.margin=0;[o204.pairs188,o204.ground188,o204.normal188]=guideGeometry187(p,pD,parts,o);
  [blocked204,~,~]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),o204);
  d.cont204(3)=double(~blocked204);o.continue204=~blocked204;d.cont204(6)=1000*toc(t204);
 end
end
% REV229: constrain ONLY the additional longitudinal demand, not the plant
% velocity or a future trajectory. Current observed geometry, one scalar.
if isfield(o,'progressGuard229')&&o.progressGuard229
 d.progressGuard229=[0,1,NaN];o.progressScale229=1;
 if ~evt.returnGate||evt.active
  da=-.5*w*dot(n,ev);if ~evt.active,da=min(0,da);end
  demand=n*da;
  if any(demand~=0)
   [BG,hG,nG]=guideGeometry187(p,pD,parts,o);
   if isfield(o,'issuedGuard231')&&o.issuedGuard231
     % EXACT same pre-filter anchor as generalCore, including first onset.
     anchor231=s.trackingError(:,2);if s.mode==0,anchor231=-ev;end
     [o.progressScale229,slack229]=issuedProgressScale231(BG,hG,nG,v,anchor231,demand,blend,o);
    else
     [o.progressScale229,slack229]=progressScale229(BG,hG,nG,partialChord225(demand,o));
    end
   d.progressGuard229=[1,o.progressScale229,slack229];
  end
 end
end
[corr,s,d.reason,d.desiredTracking]=generalCore(s,evt.active,evt.returnGate,d.allowed,ep,ev,n,w,blend,o,d.detourGuide-v,d.detourWeight,partial);
if o.continue204,d.cont204(5)=double(s.returnAuthority174>0);end
if s.mode~=1,s.stallCount=0;s.stallLatched=false;end
if useProgress196&&isfield(s,'progress196')&&~s.stallLatched,s.progress196.activated=false;end
if s.mode~=0,after(1:3)=p;after(5:7)=vb+corr(:,2);end
end


function [n,w,speed]=localDirection(vb,o)
% Directional weight is C1 in speed and exactly zero near stationary.
% Neither normalization of zero nor previous/future route orientation needed.
speed=norm(vb);n=zeros(3,1);w=0;
if speed<=o.zeroDirectionSpeed,return;end
n=vb/speed;
a=min(1,(speed-o.zeroDirectionSpeed)/(o.fullDirectionSpeed-o.zeroDirectionSpeed));w=a*a*(3-2*a);
end


function f=returnField(ep,n,w,o)
if isfield(o,'returnScale195'),o.alongReturnCap=o.alongReturnCap*o.returnScale195;o.crossReturnCap=o.crossReturnCap*o.returnScale195;end
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if w==0,f=-smoothSat(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
f=-n*smoothSat(o.returnGain*ea,o.alongReturnCap)-smoothSat(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*smoothSat(o.returnGain*ep,o.alongReturnCap);end
end


function [corr,s,reason,ve]=generalCore(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight,partial)
% Common correction, depends only on current PV reference and physical event.
old=s.mode;oldAuthority200=s.returnAuthority174;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
if old==0&&~active,corr=s.corr;return;end
if old==0,s.mode=1;s.quiet=0;reason='PHYSICAL_INTERVENTION';
elseif old==2
 if ~allowed,s.mode=1;s.quiet=0;if gate,reason='DIRECTIONAL_RETURN_BLOCKED';else,reason='RETURN_GATE_LOST';end,end
else
 if allowed,s.quiet=s.quiet+1;else,s.quiet=0;end
 if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;reason='DIRECTIONAL_QUIET_ELIGIBLE';end
end
if s.mode==1
 along=dot(n,ev);da=-.5*w*along;
 if ~gate&&~active,da=min(0,da);end
 ve=n*da;
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);
 elseif isfield(o,'geoTerm'),ve=ve-o.geoTerm;
 elseif isfield(o,'relativeDamping')&&o.relativeDamping,ve=ve-relativeExcess169(ev-w*n*along,o.crossReturnCap);end
 if (gate&&~allowed||(~gate&&(active||(isfield(o,'stallContinuous180')&&o.stallContinuous180))&&isfield(o,'stallAssist178')&&o.stallAssist178&&detWeight>0))&&detWeight>0,ve=ve+detWeight*(detError-ve);end
 if gate&&~allowed&&partial.applied,ve=ve+partial.P*(-ev+partial.f-ve);end
 % REV211 isolation: with closed return gate and no selected guide, do
 % not request additional reference-relative acceleration/deceleration.
 % ve is desired TRACKING error, not absolute velocity. The existing
 % filter drives it toward zero, preserving its state and physical CBF.
 if isfield(o,'track211')&&o.track211&&~gate&&detWeight==0,ve=zeros(3,1);end
 if isfield(o,'progressScale229')&&~gate&&detWeight==0,ve=o.progressScale229*ve;end
  if isfield(o,'hierarchy233')&&o.hierarchy233&&~gate&&detWeight==0,ve=hierarchyDemand233(n,w,ev,active);end
   if isfield(o,'preflight234')&&o.preflight234&&~gate&&detWeight==0,ve=preflightDemand234(n,w,ev,active,o.calibration234);end
 else
 ve=-ev+returnField(ep,n,w,o);
 if isfield(o,'returnRamp174')&&o.returnRamp174
  % Homotopy from eligible CARRY demand to full RETURN demand. Same existing
  % blend time constant. Low-speed limit exactly preserves legacy demand.
  if old~=2,s.returnAuthority174=0;end
  s.returnAuthority174=s.returnAuthority174+blend*(1-s.returnAuthority174);
  beta=1-w*(1-s.returnAuthority174);
  along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
  ve=(1-beta)*carry+beta*ve;
 else,s.returnAuthority174=1;end
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
if s.mode~=2,s.returnAuthority174=0;end
% PHASE200: during the existing quiet dwell begin gradual return rather
% than waiting for a discrete change of demand. On gate loss the return
% demand is withdrawn; the existing tracking-error filter remains intact.
if isfield(o,'phase200')&&o.phase200
 if allowed&&s.mode~=0&&(~isfield(o,'dwell222')||~o.dwell222||s.mode==2)
  [ve,s.returnAuthority174]=returnDemand200(oldAuthority200,ep,ev,n,w,blend,o);
 else
  s.returnAuthority174=0;
  if isfield(o,'continue204')&&o.continue204&&s.mode==1&&active&&oldAuthority200>eps&&detWeight==0&&~partial.applied
   ret=-ev+returnField(ep,n,w,o);a204=(1-blend)*oldAuthority200;
   % Only retain a component that improves instantaneous commanded error descent relative to carry.
   if a204>eps&&dot(ep,ret-ve)<0
    ve=ve+a204*(ret-ve);s.returnAuthority174=a204;
   end
  end
 end
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);
% REV224 diagnostic candidate: actual previous physical intervention, not
% obstacle detection or QP failure alone. Preserve the original first onset.
% No extra demand/direction. This deliberately removes ALL retained velocity
% tracking residual in already-corrected CARRY after a confirmed intervention.
if isfield(o,'reset224')&&o.reset224&&active&&old~=0,err=zeros(3,1);end
cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;s.returnAuthority174=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
end
s.corr=corr;s.trackingError(:,1)=0;s.trackingError(:,2)=err;if s.mode==0,s.trackingError(:)=0;s.detourAxis(:)=0;s.detourName='';s.detourComponent=NaN;end
end


function [blocked,extra,ib]=returnBlocked(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;
if isfield(o,'pairs188')
 if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
 shift=-ep+w*n*dot(n,ep);
 [clear,ib]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,o.margin+extra,o);
 blocked=~clear;return;
end
if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+segmentSupport194(half,z)+look+o.margin,blocked=true;ib=j;return;end
end
end


function [blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=segmentSupport194(half,n);halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 rn=partSupport194(part,n);
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+segmentSupport194(halfPerp,z)+o.margin,blocked=true;ib=j;return;end
end
end


function y=smoothSat(x,c)
% x and c have speed units; smooth at zero, asymptotic norm c.
y=x*(c/hypot(c,norm(x)));
end


function [extra,tl]=curveAllowance(n,w,speed,ab,o)
extra=0;tl=0;if w==0,return;end
aperp=norm(ab-n*dot(n,ab));D=o.forwardLook;
a=norm(ab);tl=2*D/(speed+hypot(speed,sqrt(2*a*D)));
extra=w*(.5*aperp*tl^2); % local quadratic distance budget, not a future safety proof
end


function [s,engaged,started]=stallGate(s,part,ep,v,o)
% Caller guarantees gated, blocked CARRY. A continuous dwell of nearly
% stationary measured motion is required. Latch avoids on/off at threshold.
key=part.obstacleName;component=part.componentIndex;
if ~strcmp(s.stallName,key)||~isequal(s.stallComponent,component)
 s.stallName=key;s.stallComponent=component;s.stallCount=0;s.stallLatched=false;
end
started=false;
if ~s.stallLatched
 if dot(v,v)<=o.stallSpeed^2&&dot(ep,ep)>.005^2,s.stallCount=s.stallCount+1;else,s.stallCount=0;end
 if s.stallCount>=o.stallSamples,s.stallLatched=true;started=true;end
end
engaged=s.stallLatched;
end


function [guide,weight,tangent,s]=detourGuide(s,part,pL,pD,ep,v,o)
% Same REV161 orbit geometry. Only invoked after sustained actual stall.
% Existing tracking-error blend supplies continuous onset; no new speed cap.
guide=zeros(3,1);tangent=zeros(3,1);weight=1;
mid=.5*(pL+pD);half=.5*(pD-pL);rad=mid-part.center(:);r=norm(rad);goal=-ep;
if r<=1e-12
 % Degenerate center: choose a finite outward direction; no safety claim.
 if norm(goal)>1e-12,rad=goal/norm(goal);else,rad=[1;0;0];end
else,rad=rad/r;end
% Same obstacle component retains the oriented orbit plane. Avoid left/right
% switching near collinearity. A changed component starts a new plane.
key=part.obstacleName;component=part.componentIndex;
axis=s.detourAxis;candidate=cross(axis,rad);
if ~strcmp(s.detourName,key)||~isequal(s.detourComponent,component)||norm(candidate)<=1e-10
 t=goal-rad*dot(rad,goal);
 if norm(t)<=1e-8*max(1,norm(goal)),t=v-rad*dot(rad,v);end
 if norm(t)<=1e-8*max(1,norm(v))
  % Head-on with no useful measured tangential velocity: deterministic
  % horizontal tangent where possible; no arbitrary global path direction.
  t=cross([0;0;1],rad);if norm(t)<=1e-10,t=cross([1;0;0],rad);end
 end
 t=t/norm(t);axis=cross(rad,t);axis=axis/norm(axis);
 s.detourAxis=axis;s.detourName=key;s.detourComponent=component;candidate=cross(axis,rad);
end
tangent=candidate/norm(candidate);
% REV182: task-plane preference only for a defined level reference. Not a
% new constraint or a forced X/Y side. Vertical/oblique tasks retain old guide.
levelTask=isfield(o,'levelDetour182')&&o.levelDetour182&&isfield(o,'referenceWeight182')&&o.referenceWeight182>=1-1e-12&&abs(o.referenceDirection182(3))<=1e-8;
outward=rad;
if levelTask
 h=cross([0;0;1],rad);rh=rad;rh(3)=0;
 if norm(h)>1e-8
  h=h/norm(h);if dot(h,tangent)<-1e-10,h=-h;end
  tangent=h;outward=rh/norm(rh);
  axis=cross(rad,tangent);s.detourAxis=axis/norm(axis);
 end
end
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*outward;
end



function q=emptyPartial164()
q=struct('applied',false,'ms',0,'checks',0,'mask',zeros(3,1),'f',zeros(3,1),'projectedError',zeros(3,1),'P',zeros(3),'localEvaluated',false,'fullEvaluated',false);
end

function q=choosePartial164(parts,p,pD,ep,n,w,extra,o,method)
% Exhaustive tiny projection-set test, NOT physical-input optimization.
% Screen selected displacement of the cable with current orientation and the
% existing short longitudinal lookahead. No new distance/speed cap.
q=emptyPartial164();q.fullEvaluated=true;
if strcmp(method,'PARTIAL_TANGENT_CROSS'),G=cat(3,n*n.',eye(3)-n*n.');m=2;
else,G=zeros(3,3,3);for k=1:3,G(k,k,k)=1;end;m=3;end
best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
for k=1:2^m-1
 mask=zeros(3,1);P=zeros(3);
 for j=1:m,if bitget(k,j),mask(j)=1;P=P+G(:,:,j);end,end
 E=P*ep;if norm(E)<=1e-10,continue;end % numerical zero only
 F=P*returnField(E,n,w,o);score=-dot(ep,F);
 if score<=best,continue;end
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,-E,n,w,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function clear=clearShift164(parts,mid,half,shift,n,w,margin,o)
% Sufficient separation of fixed-orientation cable segment, translation
% segment, and lookahead segment from each observed approximation part.
% The direction chosen here may fail even if disjoint (conservative screen).
% Does not include orientation evolution, tracking dynamics, or unseen parts.
if isfield(o,'pairs188')
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,margin,o);return;
end
clear=true;ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-20,d=d+min(1,max(0,-dot(d,shift)/ss))*shift;end
 r=norm(d);if r<=1e-12,clear=false;return;end
 z=d/r;along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 support=partSupport194(part,z);
 if r<=support+segmentSupport194(half,z)+look+margin,clear=false;return;end
end
end

function q=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% Test the actual composed, smoothed candidate velocity, not the entire
% position error. Reuse the existing forward look DISTANCE, not a new cap
% on velocity or position. This is a frozen-orientation guide only.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
anchor=s.trackingError(:,2);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);score=-dot(ep,F);if score<=best,continue;end
 ve=ve0+P*(-ev+F-ve0);err=anchor+blend*(ve-anchor);
 V=vb+ev+err; % exactly the velocity sent by generalCore in blocked CARRY
 speed=norm(V);if speed<=1e-12,continue;end
 shift=o.forwardLook*V/speed;
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,shift,zeros(3,1),0,o.margin+extra,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end


function s=readUtf8169(f)
id=fopen(f,'rb');assert(id>=0,'CBFTraj:SourceRead','Trajectory correction check failed: SourceRead.');cl=onCleanup(@()fclose(id));s=native2unicode(fread(id,Inf,'*uint8').','UTF-8');
end

function h=hash169(s)
s=strrep(s,char(13),'');d=java.security.MessageDigest.getInstance('SHA-256');d.update(typecast(uint8(unicode2native(s,'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[]));
end

function q=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% No new HLC solve. Compare actual composed smoothed candidate velocity to
% baseline CARRY velocity. Full displacement screen retained at speed;
% smoothly shorten its tested displacement near zero speed. Local screen
% is only a geometric candidate filter, not a physical safety certificate.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);anchor=s.trackingError(:,2);
V0=vb+ev+anchor+blend*(ve0-anchor);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=vb+ev+anchor+blend*(ve-anchor);delta=V-V0;
 score=-dot(ep,delta);if score<=best||dot(ep,V-vb)>=0,continue;end
 if w>0&&dot(n,ep)*dot(n,delta)>1e-12,continue;end
 if isfield(o,'partial225')&&o.partial225
  % Test the displacement actually selected for return, not -w*E (which
  % vanishes at zero nominal speed). Verify selected-component descent.
  if dot(E,V-vb)>=0,continue;end
  shift=-E;chord=partialChord225(V,o);
 else
  if norm(V)<=1e-12,continue;end
  shift=-w*E;chord=o.forwardLook*V/norm(V);
 end
 q.checks=q.checks+1;
 if isfield(o,'floorNormal226')&&~isempty(o.floorNormal226)
  if groundSlack226(o.floorGaps226,o.floorNormal226,-E)< -1e-10|| ...
     groundSlack226(o.floorGaps226,o.floorNormal226,partialChord225(V,o))< -1e-10,continue;end
 end
 if ~clearShift164(parts,mid,half,shift,n,w,margin,o),continue;end
 if ~clearShift164(parts,mid,half,chord,zeros(3,1),0,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function v=relativeExcess169(e,c)
% Relative speed excess, no global flight-speed bound. Continuous radial
% feedback in the transverse subspace (all axes when reference stops).
r=norm(e);v=zeros(3,1);if r>c,v=(1-c/r)*e;end
end


function v=geoTerm171(parts,p,pD,ev,n,w,o)
% Damp only excess relative motion tangent to nearby support normals.
% Local guidance only: not true signed distance, not a braking guarantee.
% All observed nearby normals simultaneously; no prescribed avoidance axis.
v=zeros(3,1);free=isfield(o,'freeDamping182')&&o.freeDamping182;
if free,v=o.crossDamping*(ev-w*n*dot(n,ev));end
if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,v=zeros(3,1);return;end;z=d/r;
 if ~any(strcmp(q.kind,{'ellipsoid','sphere'})),v=zeros(3,1);return;end;sup=partSupport194(q,z);
 gap=r-sup-segmentSupport194(half,z);
 if gap<=o.margin+o.forwardLook,N(:,end+1)=z;end %#ok<AGROW>
end
if isempty(N),return;end
[U,~,~]=svd(N,'econ');r=sum(svd(N)>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';
% Include nominal longitudinal axis when well-defined to avoid changing its progress.
% Project again jointly, not sequentially, to keep every normal orthogonal.
if w>=1-1e-12,[U,~,~]=svd([N,n],'econ');r=sum(svd([N,n])>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';end
v=relativeExcess169(P*ev,o.crossReturnCap);
end


function sh=dtShapes178(P,G,o)
sh=struct('type',{},'f',{},'s',{},'l',{},'ground',{});
if o.cableObstacleEnabled,sh(end+1)=dtShape178('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
if o.droneSphereEnabled,sh(end+1)=dtShape178('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
if o.loadSphereEnabled
 assert(o.offset>=0&&o.offset<P.cableL,'CBFTraj:Offset','Trajectory correction check failed: Offset.');r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
 sh(end+1)=dtShape178(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
end
end

function s=dtShape178(t,f,b,a,g),s=struct('type',t,'f',f,'s',b,'l',a,'ground',g);end

function [c,Q,label]=dtPart178(part,j)
c=part.center(:);kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
switch kind
 case 'sphere',if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end;a=repmat(a,3,1);R=eye(3);
 case 'ellipsoid',if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end;R=eye(3);if isfield(part,'R'),R=part.R;end
 otherwise,error('CBFTraj:PartKind','Unknown part kind');
end
a=a(:);assert(numel(a)==3&&all(a>0)&&all(isfinite(a))&&norm(R.'*R-eye(3),'fro')<=1e-5&&det(R)>0,'CBFTraj:PartDomain','Trajectory correction check failed: PartDomain.');Q=R*diag(a.^2)*R.';
label=sprintf('obstacle%d',j);if isfield(part,'obstacleName'),label=char(part.obstacleName);elseif isfield(part,'name'),label=char(part.name);end
end


function [centers,Q,hg]=guideShapes186(p,pD,o)
% A frozen translation of the configured shapes; not a prediction of rotation.
L=norm(pD-p);assert(L>1e-10,'CBFTraj:CableLength','Trajectory correction check failed: CableLength.');a=(pD-p)/L;
sh=o.shapes186;centers=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));hg=inf;
for j=1:numel(sh)
 centers(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
 if o.floor186,hg=min(hg,centers(3,j)-o.floorZ186-sqrt(Q(3,3,j)));end
end
end


function B=guidePairs186(parts,centers,Q)
% Fixed candidate separating axes with exact ellipsoid support on each axis.
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{});
for k=1:numel(parts)
 [c,Qo]=dtPart178(parts(k),k);
 for j=1:size(centers,2)
  Qs=Q(:,:,j);d=centers(:,j)-c;A=axes186(d,Qo,Qs,zeros(3,1));
  off=sqrt(sum(A.*(Qo*A),1))+sqrt(sum(A.*(Qs*A),1));h=A.'*d-off.';[h0,ii]=max(h);
  B(end+1)=struct('d',d,'Qo',Qo,'Qs',Qs,'A',A,'offset',off(:),'h0',h0,'n',A(:,ii),'partIndex',k); %#ok<AGROW>
 end
end
end


function A=axes186(d,Qo,Qs,shift)
% For each metric, use the closest center on the translation segment.
% These axes need not maximize the separating support globally.
A=zeros(3,0);
for k=1:4
 switch k,case 1,M=eye(3);case 2,M=Qo;case 3,M=Qs;otherwise,M=Qo+Qs;end
 b=M\shift;den=dot(shift,b);t=0;if den>1e-18,t=max(0,min(1,-dot(d,b)/den));end
 a=M\(d+t*shift);r=norm(a);if r>1e-12,A(:,end+1)=a/r;end %#ok<AGROW>
end
if isempty(A),[V,~]=eig(Qo+Qs);A=[V,-V];end
end


function h=chordGap186(B,shift,delta,extraAxes)
% min along the entire straight translation, for each fixed axis, is exact.
% max of separating-axis lower bounds remains a lower bound on clearance.
d=B.d+shift;A=B.A;off=B.offset;
if extraAxes
 C=axes186(d,B.Qo,B.Qs,delta);A=[A,C];
 off=[off;supportMatrix194(B.Qo,C).'+supportMatrix194(B.Qs,C).'];
end
h=max(A.'*d-off+min(0,A.'*delta));
end


function [ok,diag]=guideScore186(B,hg,g,goal,o)
% Reuse the original forward look distance; not a time prediction.
% Preserve at least min(initial support gap, existing geometric margin).
% If already below the reserve, require non-worsening in this screen.
if norm(g)<=1e-12,delta=zeros(3,1);else,delta=o.forwardLook*g/norm(g);end
he=hg+delta(3);hr=min(hg,o.floorReserve186);if ~o.floor186,he=inf;hr=-inf;end
slack=inf;ret=inf;
for j=1:numel(B)
 h=chordGap186(B(j),zeros(3,1),delta,false);slack=min(slack,h-min(B(j).h0,o.margin));
 % Rejoin likelihood: geometric lower bound along the chord from the
 % preview point to the original target. It is a score, not a constraint.
 ret=min(ret,chordGap186(B(j),delta,goal-delta,true));
end
if o.floor186,ret=min(ret,min(he,hg+goal(3)));end
ret=min(ret,o.margin);dist=norm(goal-delta);
ok=slack>=-1e-10&&(~o.floor186||min(hg,he)>=hr-1e-10)&&norm(g)>1e-12;
diag=[hg,he,hr,slack,ret,dist];
end


function [guide,weight,tangent,s,log]=detourGuide186(s,parts,ib,p,pD,ep,v,o)
% No horizontal-task switch. Pick among 16 tangent directions + outward.
% Preserve the selected orbit orientation while its geometric preview is
% admissible, and rescore only on a new obstacle or lost preview admissibility.
[centers,Q,hg]=guideShapes186(p,pD,o);B=guidePairs186(parts,centers,Q);
k=find([B.partIndex]==ib);[~,i]=min([B(k).h0]);bb=B(k(i));normal=bb.n;goal=-ep;
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);vr=smoothSat(o.returnGain*max(0,o.margin-bb.h0),o.crossReturnCap);
weight=1;guide=zeros(3,1);tangent=zeros(3,1);count=0;reuse=0;selected=false;
best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
previous=cross(s.detourAxis,normal);
if strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(previous)>1e-10
 t=previous/norm(previous);g=vt*t+vr*normal;[ok,d]=guideScore186(B,hg,g,goal,o);count=1;
 if ok,guide=g;tangent=t;best=d;reuse=1;selected=true;end
end
if ~selected
 t=goal-normal*dot(normal,goal);
 if norm(t)<1e-10,t=v-normal*dot(normal,v);end
 if norm(t)<1e-10,t=[0;0;1]-normal*normal(3);end
 if norm(t)<1e-10,[~,j]=min(abs(normal));e=zeros(3,1);e(j)=1;t=e-normal*dot(e,normal);end
 t=t/norm(t);b=cross(normal,t);b=b/norm(b);bestRet=-inf;bestDist=inf;
 for j=0:16
  if j<16,tt=cos(j*pi/8)*t+sin(j*pi/8)*b;g=vt*tt+vr*normal;
  else,tt=zeros(3,1);g=vt*normal;end
  count=count+1;[ok,d]=guideScore186(B,hg,g,goal,o);if ~ok,continue;end
  if ~selected||d(5)>bestRet+1e-10||(abs(d(5)-bestRet)<=1e-10&&d(6)<bestDist-1e-10)
   selected=true;bestRet=d(5);bestDist=d(6);guide=g;tangent=tt;best=d;
  end
 end
end
% No admissible guide => zero requested velocity, not a certified safe stop.
s.detourName=key;s.detourComponent=component;
if selected&&norm(tangent)>1e-10,ax=cross(normal,tangent);s.detourAxis=ax/norm(ax);else,s.detourAxis=zeros(3,1);end
log=[double(selected),count,reuse,best,guide(3)];
assert(numel(log)==10&&all(isfinite(guide)),'CBFTraj:GuideDiagnostic','Trajectory correction check failed: GuideDiagnostic.');
end


function [B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg)
% Each column is a center, each page a positive definite shape matrix.
% ng=[] disables ground. Individual ellipsoids, including spheres, are kept.
assert(size(Cs,1)==3&&size(Co,1)==3&&size(Qs,3)==size(Cs,2)&&size(Qo,3)==size(Co,2),'CBFTraj:ShapeSize','Trajectory correction check failed: ShapeSize.');
assert(all(isfinite([Cs(:);Qs(:);Co(:);Qo(:)])),'CBFTraj:ShapeFinite','Trajectory correction check failed: ShapeFinite.');
for k=1:size(Cs,2),q=Qs(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:SystemSPD','Trajectory correction check failed: SystemSPD.');end
for k=1:size(Co,2),q=Qo(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:ObstacleSPD','Trajectory correction check failed: ObstacleSPD.');end
hg=inf(size(Cs,2),1);
if ~isempty(ng)
 ng=ng(:);pg=pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'CBFTraj:GroundNormal','Trajectory correction check failed: GroundNormal.');
 for i=1:size(Cs,2),hg(i)=dot(ng,Cs(:,i)-pg)-supportMatrix194(Qs(:,:,i),ng);end
end
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{},'shapeIndex',{});
for j=1:size(Co,2)
 for i=1:size(Cs,2)
  d=Cs(:,i)-Co(:,j);A=axes186(d,Qo(:,:,j),Qs(:,:,i),zeros(3,1));
  off=supportMatrix194(Qo(:,:,j),A)+supportMatrix194(Qs(:,:,i),A);[h,k]=max(A.'*d-off.');
  B(end+1)=struct('d',d,'Qo',Qo(:,:,j),'Qs',Qs(:,:,i),'A',A,'offset',off(:),'h0',h,'n',A(:,k),'partIndex',j,'shapeIndex',i); %#ok<AGROW>
 end
end
end


function [B,hg,ng]=guideGeometry187(p,pD,parts,o)
% Common consumer receives explicit world-frame geometry; legacy path retained for parity.
if isfield(o,'geometryPacket205')
 [B,hg,ng]=geometryKernel205(o.geometryPacket205);return;
elseif isfield(o,'geometrySpec205')
 [B,hg,ng]=geometryKernel205(geometryFromSpec205(o.geometrySpec205,p,pD,parts));return;
end
[Cs,Qs,~]=guideShapes186(p,pD,o);Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));
for j=1:numel(parts),[Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);end
ng=[];pg=zeros(3,1);if o.floor186,ng=[0;0;1];pg(3)=o.floorZ186;end
[B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg);
end


function [guide,weight,tangent,s,log,audit,previewAudit]=detourGuide187(s,parts,ib,p,pD,ep,v,o)
if isfield(o,'guideScale195'),o.crossReturnCap=o.crossReturnCap*o.guideScale195;end
% Retain original radial orbit and original tangent speed law. Select its
% initial plane using shape-dependent lateral clearance length, not return
% chord clearance maximization. Keep plane unless preview becomes inadmissible.
[B,hgv,ng]=guideGeometry187(p,pD,parts,o);hg=min(hgv);goal=-ep;keep=isfield(o,'keepPlane191')&&o.keepPlane191;audit=[0,NaN,NaN,NaN];previewAudit=nan(1,9);
ids=find([B.partIndex]==ib);assert(~isempty(ids),'CBFTraj:Blocker','Trajectory correction check failed: Blocker.');
rad=(p+pD)/2-parts(ib).center(:);if norm(rad)<1e-12,rad=B(ids(1)).n;else,rad=rad/norm(rad);end
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
% Conservative radial gap of the configured system union against blocker.
gap=inf;for j=ids(:).',b=B(j);gap=min(gap,dot(rad,b.d)-sqrt(rad.'*b.Qs*rad)-sqrt(rad.'*b.Qo*rad));end
vr=smoothSat(o.returnGain*max(0,o.margin-gap),o.crossReturnCap);
% Bound combined orbit demand by existing cross-return speed scale.
% This is a test choice; not a physical speed constraint.
weight=0;guide=zeros(3,1);tangent=zeros(3,1);checked=0;reuse=0;bestCost=inf;best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
oldAxis=s.detourAxis;prev=cross(oldAxis,rad);adjusted198=false;
samePlane=strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(oldAxis)>1e-10;audit(1)=double(samePlane);
if samePlane&&norm(prev)>1e-10
 t=prev/norm(prev);g=smoothGuide187(vt*t+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=1;audit(2)=double(ok);audit(3)=o.forwardLook;
 if ~ok&&keep
  % Use the largest supported local chord up to the original look distance.
  % This is an advisory geometric screen, not a speed constraint or prediction.
  look=previewLength191(B,hg,ng,g,o);audit(3)=look;
  if look>1e-9,oo=o;oo.forwardLook=look;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
 end
 if ~ok&&keep&&isfield(o,'reserve199')&&o.reserve199
  % This fallback relaxes ONLY the trajectory advisory obstacle reserve.
  % The same fixed-direction screen preserves min(h0,0) for each pair.
  % No change to ground reserve, plant, CBF, or retained orbit axis.
  [ok2,d2,L2,n2]=reserveGuide199(B,hg,ng,g,goal,o);checked=checked+n2;
  if ok2,ok=true;d=d2;audit(3)=L2;end
 end
 if ~ok&&keep&&isfield(o,'steer198')&&o.steer198
  % Preserve the oriented side, but allow local steering when the fixed
  % orbit cannot supply even a short screened chord. Reuse angular grid.
  [g2,t2,L2,n2]=sameSide198(B,hg,ng,rad,t,vt,vr,o);checked=checked+n2;
  if L2>1e-9
   oo=o;oo.forwardLook=L2;[ok2,d2]=screen187(B,hg,ng,g2,goal,oo);
   if ok2,g=g2;t=t2;d=d2;ok=true;adjusted198=true;audit(3)=L2;end
  end
 end
 if ok,guide=g;tangent=t;best=d;weight=1;reuse=double(~adjusted198);end
elseif samePlane&&keep
 audit(2:3)=[0,0];
end
if weight==0&&~(keep&&samePlane)
 t=goal-rad*dot(rad,goal);if norm(t)<1e-10,t=v-rad*dot(rad,v);end
 if norm(t)<1e-10
  [U,~]=eig(B(ids(1)).Qo+B(ids(1)).Qs);[~,j]=max(vecnorm(U-rad*(rad.'*U)));t=U(:,j)-rad*dot(rad,U(:,j));
 end
 t=t/norm(t);z=cross(rad,t);z=z/norm(z);
 widths209=nan(1,16);tangents209=nan(3,16);guides209=nan(3,16);details209=nan(6,16);oldChoice209=0;
 for j=0:15
  tt=cos(j*pi/8)*t+sin(j*pi/8)*z;g=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=checked+1;
  if ~ok,continue;end
  % Translation needed to establish a separating plane perpendicular to tt
  % for ALL system shapes against the blocking ellipsoid. Proxy for detour
  % length, not a feasible path or globally shortest route.
  width=0;for k=ids(:).',b=B(k);width=max(width,sqrt(tt.'*b.Qs*tt)+sqrt(tt.'*b.Qo*tt)+o.margin-dot(tt,b.d));end
  shift=width*tt;
  if ~isempty(ng)&&hg+dot(ng,shift)<min(hg,o.floorReserve186)-1e-10,continue;end
  widths209(j+1)=width;tangents209(:,j+1)=tt;guides209(:,j+1)=g;details209(:,j+1)=d(:);
  cost=width+norm(goal-shift);
  if weight==0||cost<bestCost-1e-10
   weight=1;bestCost=cost;guide=g;tangent=tt;best=d;oldChoice209=j+1;
  end
 end
 if weight>0&&isfield(o,'preview209')&&o.preview209
  [choice209,previewAudit]=choosePreview209(widths209,tangents209,oldChoice209,goal,p,vt,o);
  guide=guides209(:,choice209);tangent=tangents209(:,choice209);best=details209(:,choice209).';
 end
end
if weight>0
 ax=cross(rad,tangent);ax=ax/norm(ax);
 if ~(keep&&samePlane)||adjusted198,s.detourAxis=ax;end
 s.detourName=key;s.detourComponent=component;
 if samePlane,audit(4)=dot(oldAxis,s.detourAxis);end
 if ~samePlane,audit(2:3)=[1,o.forwardLook];end
elseif samePlane&&keep
 audit(4)=dot(oldAxis,s.detourAxis);
end
% With no screened guide, do NOT command a zero absolute velocity. Leave
% normal CARRY/partial-return law in charge; log failure to find a guide.
log=[weight,checked,reuse,best,guide(3)];
end


function g=smoothGuide187(g,cap)
r=norm(g);if r>cap,g=g*(cap/r);end
end


function [ok,d]=screen187(B,hg,ng,g,goal,o)
delta=zeros(3,1);if norm(g)>1e-12,delta=o.forwardLook*g/norm(g);end
he=hg;hr=min(hg,o.floorReserve186);if ~isempty(ng),he=hg+dot(ng,delta);end
slack=inf;ret=inf;
for j=1:numel(B)
 b=B(j);slack=min(slack,chordGap186(b,zeros(3,1),delta,false)-min(b.h0,o.margin));
 ret=min(ret,chordGap186(b,delta,goal-delta,true));
end
ok=norm(g)>1e-12&&slack>=-1e-10&&(isempty(ng)||min(hg,he)>=hr-1e-10);
d=[hg,he,hr,slack,min(ret,o.margin),norm(goal-delta)];
end


function [clear,ib,minGap,groundOK]=commonShift188(B,hg,ng,shift,n,w,margin,o)
% Fixed orientation swept shape: translations alpha*shift + beta*n,
% alpha in [0,1], beta in [-w*backLook,w*forwardLook].
% Each fixed unit axis provides a rigorous support separation lower bound
% for this geometric sweep ONLY. No dynamics or intersample guarantee.
clear=true;ib=0;minGap=inf;groundOK=true;
if ~isempty(ng)
 req=min(hg,0);groundOK=all(hg+min(0,dot(ng,shift))>=req-1e-10);
end
for j=1:numel(B)
 b=B(j);A=b.A;
 % Additional axes are candidate witnesses, not exact closest normals.
 A=[A,axes186(b.d,b.Qo,b.Qs,shift)];
 if w>0
  A=[A,axes186(b.d-w*o.backLook*n,b.Qo,b.Qs,shift), ...
       axes186(b.d+w*o.forwardLook*n,b.Qo,b.Qs,shift),n,-n];
 end
 off=supportMatrix194(b.Qo,A)+supportMatrix194(b.Qs,A);
 proj=A.'*n;
 gap=max(A.'*b.d-off.'+min(0,A.'*shift)+ ...
     w*min(-o.backLook*proj,o.forwardLook*proj));
 minGap=min(minGap,gap);
 if gap<=margin
  clear=false;if ib==0,ib=b.partIndex;end
 end
end
if ~groundOK,clear=false;end
end


function L=previewLength191(B,hg,ng,g,o)
% Union of admissible lengths on each fixed support axis; intersect shape pairs.
% A positive result only certifies a frozen geometric chord, not plant safety.
L=0;if norm(g)<=1e-12,return;end;v=g/norm(g);L=o.forwardLook;
for j=1:numel(B)
 b=B(j);start=b.A.'*b.d-b.offset;req=min(b.h0,o.margin);rate=b.A.'*v;
 feasible=start>=req-1e-12;lim=zeros(size(start));
 q=feasible&rate>=0;lim(q)=inf;q=feasible&rate<0;lim(q)=max(0,(start(q)-req)./(-rate(q)));
 L=min(L,max(lim));
end
if ~isempty(ng)&&dot(ng,v)<0,L=min(L,max(0,(hg-min(hg,o.floorReserve186))/(-dot(ng,v))));end
% Tiny inward roundoff offset only, to avoid hitting an exactly active face.
L=max(0,L*(1-1e-10));
end


function h=partSupport194(part,n)
% Existing approximated part only. Unit directions from guide screens.
% Preserve original factored arithmetic; no refitting, no CBF plane input.
switch char(part.kind)
 case 'ellipsoid',h=norm(part.params.axes(:).*(part.R.'*n));
 case 'sphere',h=part.params.radius; % unit n, legacy exact scalar
 otherwise,error('CBFTraj:UnsupportedPart','Unknown observed part kind %s',part.kind);
end
end

function h=segmentSupport194(half,n)
% PSD segment support: exact factored evaluation avoids cancellation in Q.
h=abs(dot(n,half));
end

function h=supportMatrix194(Q,A)
% Generic symmetric PSD shape support for one or many columns.
% Clamping only roundoff at zero; positive-definite physical shapes validated upstream.
h=sqrt(max(0,sum(A.*(Q*A),1)));
end

function [s,low,a]=progressWindow196(s,p,r,vr,parts,o)
% Causal positions at sample instants. No plant forecast or HLC evaluation.
% Window covers W full past intervals, all sample entries were made in CARRY.
% Net displacement is rotation invariant; lateral detour counts as progress.
low=false;a=[0,NaN,NaN,0,NaN,0,0,0,0];W=o.stallSamples;cap=W+1;
if s.mode~=1
 if isfield(s,'progress196'),s=rmfield(s,'progress196');end
 return;
end
if ~isfield(s,'progress196')
 s.progress196=struct('p',zeros(cap,3),'r',zeros(cap,3),'parts',{cell(cap,1)},'index',0,'count',0,'activated',false);
end
b=s.progress196;b.index=mod(b.index,cap)+1;b.count=min(cap,b.count+1);i=b.index;
b.p(i,:)=p(:).';b.r(i,:)=r(:).';
if isempty(parts),b.parts{i}=struct('names',{{}},'components',[]);
else,b.parts{i}=struct('names',{{parts.obstacleName}},'components',[parts.componentIndex]);end
s.progress196=b;
if b.count<cap,return;end
ix=[i+1:cap,1:i];pp=b.p(ix,:);rr=b.r(ix,:);dr=rr(end,:)-rr(1,:);dp=pp(end,:)-pp(1,:);
R=norm(dr);P=norm(dp);a(1:3)=[1,P,R];
if R<=.005||norm(vr)<=o.zeroDirectionSpeed,return;end
% Reject a reversal inside the window, rather than treating cancellation of
% the nominal chord as a stall. Numerical tolerance is not a speed setting.
monotone=all(diff(rr,1,1)*dr.'>=-1e-12)&&dot(vr(:),dr(:))>=-1e-12;a(4)=double(monotone);
ratio=P/R;a(5)=ratio;
low=monotone&&ratio<=o.stallSpeed/o.crossReturnCap;a(6)=double(low);
end


function same=progressSamePart196(s,part)
same=false;if ~isfield(s,'progress196'),return;end
b=s.progress196;if b.count<size(b.p,1),return;end
for j=1:numel(b.parts)
 q=b.parts{j};if isempty(q)||~any(strcmp(q.names,part.obstacleName)&q.components==part.componentIndex),return;end
end
same=true;
end


function [gBest,tBest,LBest,checks]=sameSide198(B,hg,ng,rad,t,vt,vr,o)
% Only called after old guide fails. Candidate angular spacing is the
% original 16-direction grid; explore only positive dot with old tangent.
% Prefer first full-look candidate (smallest turn); otherwise longest chord.
gBest=zeros(3,1);tBest=zeros(3,1);LBest=0;checks=0;
z=cross(rad,t);if norm(z)<=1e-10,return;end;z=z/norm(z);
for j=1:3
 for sign198=[-1,1]
  ang=sign198*j*pi/8;tt=cos(ang)*t+sin(ang)*z;
  gg=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);
  L=previewLength191(B,hg,ng,gg,o);checks=checks+1;
  if L>LBest+1e-12,LBest=L;gBest=gg;tBest=tt;end
  if L>=o.forwardLook*(1-2e-10)&&L>1e-9,return;end
 end
end
end


function [ok,d,L,checks]=reserveGuide199(B,hg,ng,g,goal,o)
% No extra physical prediction: only already computed frozen support axes.
oo=o;oo.margin=0;L=previewLength191(B,hg,ng,g,oo);checks=1;ok=false;d=nan(1,6);
if L>1e-9,oo.forwardLook=L;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
end


function [ve,alpha]=returnDemand200(oldAlpha,ep,ev,n,w,blend,o)
% No separate axis law, new speed limit, or new time constant.
alpha=oldAlpha+blend*(1-oldAlpha);
along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
ret=-ev+returnField(ep,n,w,o);
ve=(1-alpha)*carry+alpha*ret;
end


function [vc,alpha]=returnCandidate200(s,ep,ev,v,n,w,blend,o)
% Hypothetical full return demand for LOCAL; exact proposed demand for BOTH
% conditional on the open gate. This is vector arithmetic, not HLC replay.
if isfield(o,'phase200')&&o.phase200
 [ve,alpha]=returnDemand200(s.returnAuthority174,ep,ev,n,w,blend,o);
else,ve=-ev+returnField(ep,n,w,o);alpha=1;end
anchor=s.trackingError(:,2);if s.mode==0,anchor=-ev;end
vc=v+anchor+blend*(ve-anchor);
end


function [clear,ib,slack,floorSlack,delta]=returnScreen200(B,hg,ng,vc,o)
% Frozen protected geometry: only a local directional screen, NOT a CBF,
% not a time horizon, and not a guarantee of a feasible complete return.
% Reuse existing forward look distance, zero added obstacle reserve.
% If the support witness is already negative, only non-worsening is tested.
delta=zeros(3,1);if norm(vc)>1e-12,delta=o.forwardLook*vc/norm(vc);end
slack=inf;floorSlack=inf;ib=0;
for j=1:numel(B)
 b=B(j);h=chordGap186(b,zeros(3,1),delta,true)-min(b.h0,0);
 slack=min(slack,h);if h< -1e-10&&ib==0,ib=b.partIndex;end
end
if ~isempty(ng),floorSlack=min(hg+min(0,dot(ng,delta))-min(hg,0));end
clear=slack>=-1e-10&&floorSlack>=-1e-10;
end


function G=geometryFromSpec205(spec,p,pD,parts)
% Adapter: existing axisymmetric definitions -> world-frame shape matrices.
% This is the sole shape construction boundary for the new guide/corridor path.
[Cs,Qs]=worldShapes205(spec.systemDefinitions,p,pD);
if isequaln(spec.systemDefinitions,spec.groundDefinitions),Cg=Cs;Qg=Qs;
else,[Cg,Qg]=worldShapes205(spec.groundDefinitions,p,pD);end
Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));ids=strings(numel(parts),1);component=nan(numel(parts),1);
for j=1:numel(parts)
 [Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);
 ids(j)=string(parts(j).obstacleName);component(j)=parts(j).componentIndex;
end
G=struct('Cs',Cs,'Qs',Qs,'Co',Co,'Qo',Qo,'Cg',Cg,'Qg',Qg, ...
 'objectId',ids,'component',component,'ng',spec.groundNormal,'pg',spec.groundPoint);
end


function [C,Q]=worldShapes205(sh,p,pD)
L=norm(pD-p);assert(L>1e-10,'CBFTraj:CableLength','Trajectory correction check failed: CableLength.');a=(pD-p)/L;
C=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));
for j=1:numel(sh)
 C(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
end
end


function [B,hg,ng]=geometryKernel205(G)
% No CBF ID, plane method, gain, shape fitting or added safety margin.
% Ground and obstacle protection lists may be different; adapter currently
% sends the same system list to preserve the existing tested ID3 behavior.
assert(numel(G.objectId)==size(G.Co,2)&&numel(G.component)==size(G.Co,2),'CBFTraj:IdentityCount','Trajectory correction check failed: IdentityCount.');
ng=G.ng;
% Fast path: same protected shapes, as in existing ID3; validate and evaluate once.
if isempty(ng)|| (isequaln(G.Cs,G.Cg)&&isequaln(G.Qs,G.Qg))
 [B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,ng,G.pg);return;
end
[B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,[],zeros(3,1));
ng=ng(:);pg=G.pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'CBFTraj:GroundNormal','Trajectory correction check failed: GroundNormal.');
assert(~isempty(G.Cg)&&size(G.Cg,1)==3&&size(G.Qg,3)==size(G.Cg,2)&&all(isfinite([G.Cg(:);G.Qg(:)])),'CBFTraj:GroundShape','Trajectory correction check failed: GroundShape.');
hg=inf(max(1,size(G.Cg,2)),1);
for i=1:size(G.Cg,2)
 q=G.Qg(:,:,i);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:GroundSPD','Trajectory correction check failed: GroundSPD.');
 hg(i)=dot(ng,G.Cg(:,i)-pg)-supportMatrix194(q,ng);
end
end


function [ok,a]=fullTarget207(B,hg,ng,ep,n,w,extra,vc,o)
% Full translation to the CURRENT reference, not an extrapolated path.
% Same forward/back extent and curvature allowance as the original corridor.
% Local velocity witness is additional, never sufficient by itself.
shift=-ep;[clear,~,gap,ground]=commonShift188(B,hg,ng,shift,n,w,o.margin+extra,o);
if ~isempty(ng)
 proj=dot(ng,n);ground=ground&&all(hg+min(0,dot(ng,shift))+w*min(-o.backLook*proj,o.forwardLook*proj)>=min(hg,0)-1e-10);
end
local=NaN;slack=NaN;ok=false;
if clear&&ground
 [local,~,slack,~,~]=returnScreen200(B,hg,ng,vc,o);ok=local;
end
a=[1,double(clear),gap,double(ground),double(local),slack,double(ok)];
end


function [q,a]=guidePartial208(ep,ev,vb,n,w,extra,o,anchor,blend,guide)
% This is an advisory component selection; not a CBF or input optimization.
% generalCore's gated blocked CARRY uses guide-v, then adds P*(-ev+F-ve).
% Evaluate the EXACT same blended velocity, with no extra HLC or plant call.
q=emptyPartial164();q.localEvaluated=true;v=vb+ev;ve0=guide-v;
V0=v+anchor+blend*(ve0-anchor);rate0=dot(ep,V0-vb);best=0;
a=[1,0,rate0,NaN,NaN];margin=o.margin+extra;
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=v+anchor+blend*(ve-anchor);
 score=dot(ep,V0-V);componentRate=dot(E,V-vb);
 if score<=best||componentRate>=0||norm(V)<=1e-12,continue;end
 % Retain existing longitudinal error guard, as in chooseGuarded169.
 if w>0&&dot(n,ep)*dot(n,V-V0)>1e-12,continue;end
 q.checks=q.checks+1;
 % Full selected error translation (including at a stop), NOT a local-only permission.
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,margin,o);
 if ~clear,continue;end
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,o.forwardLook*V/norm(V),zeros(3,1),0,margin,o);
 if ~clear,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
 a=[1,1,rate0,dot(ep,V-vb),componentRate];
end
end


function [choice,a]=choosePreview209(widths,tangents,oldChoice,goal,p,vt,o)
% Advisory, route-only preview. All candidates were screened at the current
% frozen geometry. Width/speed is a common time scale, NOT a traversal-time
% certificate. The planned generator is sampled, never a future plant state.
valid=find(isfinite(widths));assert(~isempty(valid)&&ismember(oldChoice,valid),'CBFTraj:Candidates','Trajectory correction check failed: Candidates.');
choice=oldChoice;futureGoal=goal;
look=max(0,min(widths(valid)))/max(vt,eps);
t0=min(max(0,o.previewTime209),o.previewEnd209);
t1=min(o.previewEnd209,t0+look);
if t1>t0
 J=o.previewReference209(t1);J=J(:);assert(numel(J)>=3&&all(isfinite(J(1:3))),'CBFTraj:ReferencePreview','Trajectory correction check failed: ReferencePreview.');
 futureGoal=J(1:3)-o.previewOffset209(:)-p;
end
cost=inf(1,numel(widths));
for j=valid
 cost(j)=widths(j)+norm(futureGoal-widths(j)*tangents(:,j));
end
% Preserve the original orientation when preview cannot improve its score.
best=cost(oldChoice);
for j=valid
 if cost(j)<best-1e-10,choice=j;best=cost(j);end
end
a=[1,numel(valid),t1-t0,norm(futureGoal-goal),oldChoice,choice, ...
 dot(tangents(:,oldChoice),tangents(:,choice)),cost(oldChoice),cost(choice)];
end


function [s,after,d,q]=motionStep217(s,evt,p,v,pD,before,parts,beta,o,d,q)
% A/B/C only. Position anchor is a sampled local jet (not integrated xi).
% No detour or artificial velocity from obstacle normal. Only restoring
% demands toward the CURRENT original reference, and actual velocity matching.
after=before;gate=evt.returnGate&&~evt.active;d.allowed=false;
if o.motion217==1||(~evt.active&&s.mode==0),return;end
old=s.mode;ep=p-before(1:3);vb=before(5:7);ev=v-vb;
[n,w,sp]=localDirection(vb,o);d.directionWeight=w;d.reason='NONE';
anchor=s.trackingError(:,2);if old==0,anchor=-ev;s.mode=1;s.quiet=0;d.reason='PHYSICAL_INTERVENTION';end
ve=zeros(3,1);alpha=0;allowed=false;
if o.motion217>=3&&gate
 t217=tic;
 % Provider obtains already configured shapes. The consumer receives B,hg,ng.
 % Same transverse corridor as REV212 and same optional full-current-target
 % corridor, no added obstacle clearance. Existing curvature heuristic kept.
 og=o;og.margin=0;[og.pairs188,og.ground188,og.normal188]=guideGeometry187(p,pD,parts,o);
 [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
 aTry=s.returnAuthority174+beta*(1-s.returnAuthority174);
 f=returnField(ep,n,w,o);ret=-ev+f;vcTry=v+(1-beta)*anchor+beta*aTry*ret;
 if d.blocked&&w>0
  [ok,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vcTry,og);
  if ok,d.blocked=false;ib=0;end
 end
 allowed=~d.blocked;d.allowed=allowed;
 if ib>0,d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;end
 d.geometryMs=1000*toc(t217);
 if allowed
  alpha=aTry;ve=alpha*ret;
 else
  t217=tic;q=partial217(ep,ev,v,n,w,d.curveAllowance,og,anchor,beta);q.ms=1000*toc(t217);
  if q.applied,ve=q.P*(-ev+q.f);end
  % REV218: original reference velocity, not a new detour direction.
  % Only if the prior physical gate is open and both return choices failed.
  [ve,used218]=resumeDemand218(ve,ev,o.motion217==4,gate,d.blocked,q.applied);
  if used218,d.reason='NOMINAL_VELOCITY_RESUME';end
 end
end
% Full-return phase is a dwell/diagnostic, never selects an avoidance direction.
if o.motion217>=3
 if allowed
  if old~=2,s.quiet=s.quiet+1;if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;d.reason='DIRECTIONAL_QUIET_ELIGIBLE';end;else,s.mode=2;end
 else
  s.mode=1;s.quiet=0;
  if old==2,if gate,d.reason='DIRECTIONAL_RETURN_BLOCKED';else,d.reason='RETURN_GATE_LOST';end;end
 end
else
 % B is a negative control: no restoring field, only passive release if the
 % existing residual tolerances happen to hold. It is not a final controller.
 s.mode=1;if gate,s.quiet=s.quiet+1;else,s.quiet=0;end
end
eta=(1-beta)*anchor+beta*ve;cv=ev+eta;
s.returnAuthority174=alpha;d.desiredTracking=ve;
complete=(o.motion217>=3&&s.mode==2&&allowed)||(o.motion217==2&&gate&&s.quiet>=o.quietSamples);
if complete&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s=phaseInit151();d.reason='RESIDUAL_COMPLETE';return;
end
s.corr=[ep,cv,zeros(3,5)];s.trackingError(:,1)=0;s.trackingError(:,2)=eta;
s.stallCount=0;s.stallLatched=false;
after(1:3)=p;after(5:7)=vb+cv;
end


function q=partial217(ep,ev,v,n,w,extra,o,anchor,beta)
% 6 nonempty proper XYZ masks; no additional velocity from a geometric tangent.
% Candidate velocity is the actual filtered demand, not an unfiltered proxy.
% Full selected displacement and local composed velocity BOTH evaluated.
q=emptyPartial164();q.localEvaluated=true;best=0;
base=v+(1-beta)*anchor;vr=v-ev;
for k=1:6
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end
 P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=P*(-ev+F);vc=base+beta*ve;
 score=-dot(ep,vc-base);
 if score<=best||dot(ep,vc-vr)>=0||dot(E,vc-vr)>=0,continue;end
 q.checks=q.checks+1;
 [ok,~,~,ground]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,extra,o);
 if ~isempty(o.normal188)
  z=dot(o.normal188,n);ground=ground&&all(o.ground188+min(0,dot(o.normal188,-E))+w*min(-o.backLook*z,o.forwardLook*z)>=min(o.ground188,0)-1e-10);
 end
 if ~ok||~ground,continue;end
 [ok,~,~,~,~]=returnScreen200(o.pairs188,o.ground188,o.normal188,vc,o);if ~ok,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end


function [ve,use]=resumeDemand218(ve,ev,enabled,gate,blocked,partial)
use=enabled&&gate&&blocked&&~partial;
if use,ve=-ev;end
end


function d=partialChord225(v,o)
% A continuous geometric test segment, NOT a predicted plant displacement.
% Existing spatial and time scales: no new tuning or fixed future input.
sp=norm(v);scale=o.lookTimeCap;if sp>o.forwardLook/o.lookTimeCap,scale=o.forwardLook/sp;end;d=scale*v;
end


function slack=groundSlack226(hg,ng,d)
% Frozen-shape segment minimum, exact for the declared plane and geometry.
% Starting outside: no worsening of existing violation (not recovery proof).
% Starting inside: stay within the plane's safe halfspace over this segment.
slack=inf;if isempty(ng),return;end
slack=min(hg(:)+min(0,dot(ng(:),d(:)))-min(hg(:),0));
end


function [lambda,slack]=progressScale229(B,hg,ng,delta)
% Maximal common fraction for the finite existing separating-axis witnesses.
% A fixed witness must remain valid along the entire incremental chord.
% Preserve min(h0,0), not a new reserve; h0<0 is only a support lower bound.
% No assertion about the actual moving/rotating system or CBF feasibility.
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;req=min(b.h0,0);s=b.A.'*delta;
 ok=g>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&s<0;cap(ix)=min(1,max(0,(g(ix)-req)./(-s(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 s=dot(ng,delta);if s<0,lambda=min(lambda,min(max(hg,0))/(-s));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 slack=min(slack,chordGap186(B(j),zeros(3,1),lambda*delta,false)-min(B(j).h0,0));
end
if ~isempty(ng),slack=min(slack,min(hg+min(0,lambda*dot(ng,delta))-min(hg,0)));end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'CBFTraj:GeometricWitness','Trajectory correction check failed: GeometricWitness.');
end


function [lambda,slack,T,Db,Dd]=issuedProgressScale231(B,hg,ng,v,anchor,demand,beta,o)
% Frozen-shape relative screen on ACTUAL issued velocity, not a prediction.
% v_b is the same-state, same-filter zero-additional-demand comparator;
% not the independently flown J trajectory.
vb=v+(1-beta)*anchor;dv=beta*demand;
sp=max(norm(vb),norm(vb+dv));T=o.lookTimeCap;
if sp>o.forwardLook/T,T=o.forwardLook/sp;end
Db=T*vb;Dd=T*dv;
assert(all(isfinite([Db;Dd]))&&isfinite(beta)&&beta>=0&&beta<=1,'CBFTraj:Finite','Trajectory correction check failed: Finite.');
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 base=g+min(0,x);req=min(0,max(base));
 ok=base>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&y<0;cap(ix)=min(1,max(0,(g(ix)+x(ix)-req)./(-y(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 if y<0,lambda=min(lambda,min(max(0,(hg+x-req)/(-y))));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 req=min(0,max(g+min(0,x)));
 slack=min(slack,max(g+min(0,x+lambda*y))-req);
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 slack=min(slack,min(hg+min(0,x+lambda*y)-req));
end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'CBFTraj:GeometricWitness','Trajectory correction check failed: GeometricWitness.');
assert(norm(Db)<=o.forwardLook+1e-10&&norm(Db+Dd)<=o.forwardLook+1e-10,'CBFTraj:ChordBound','Trajectory correction check failed: ChordBound.');
end


function d=hierarchyDemand233(n,w,e,active)
% Closed-gate CARRY only. Exact first-layer nullspace of this HLC.
% The existing N demand is -0.5*w*n*(n'*e).
% P=I-e3*e3', the nullspace projector of the velocity-to-Vfd map.
% Use minmod to keep a correction along P*n dissipative and no larger
% than the projected N demand; no new bypass direction or gain.
p=n;p(3)=0;
a=dot(n,e);b=dot(p,e);
m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;
if ~active,q=min(0,q);end
d=p*q;
end


function rho=blendWeight234(sh,sf)
assert(isfinite(sh)&&isfinite(sf)&&sh>=0&&sf>=0,'CBFTraj:Scale','Invalid normalized input sensitivity.');
m=hypot(sh,sf);
if m==0,rho=1;else,rho=(sh/m)^2;end
end


function [d,dR,dN,dB]=preflightDemand234(n,w,e,active,cal)
% Closed-gate only. Blend two existing dissipative demands.
% The additional first-layer term is not required to vanish.
% All calibration is frozen for this flight.
p=cal.Pf*n;a=dot(n,e);b=dot(p,e);m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;qn=-.5*w*a;
if ~active,q=min(0,q);qn=min(0,qn);end
dR=p*q;dN=n*qn;
dB=dR;
if isfield(cal,'block236')&&cal.block236
 % Keep both within-layer demands, reduce only cross-layer coupling.
 % Same preflight rho, no new gain, no additional HLC evaluation.
 qf=n-p;
 qh=-.5*w*dot(p,e);qv=-.5*w*dot(qf,e);
 if ~active,qh=min(0,qh);qv=min(0,qv);end
 dB=p*qh+qf*qv;
 d=dB+cal.rho*(dN-dB);
else
 d=dR+cal.rho*(dN-dR);
end
end


function p=CBF_TRAJ_PHYSICAL_DIAG(status)
% Fixed diagnostic schema, including invalid/non-flight samples.
p=struct('valid',false,'active',false,'status',status, ...
    'peakDeltaControl',nan(4,1),'deltaControl',nan(4,1),'baseline',nan(4,1),'applied',nan(4,1), ...
    'T0',NaN,'Tdot0',NaN,'TddotApplied',NaN,'TddotBaseline',NaN, ...
    'TendApplied',NaN,'TendBaseline',NaN,'TdotEndApplied',NaN, ...
    'TdotEndBaseline',NaN,'elapsedMs',NaN,'returnGate',false, ...
    'returnGateReason','INVALID_INTERVAL','comparisonValid',false, ...
    'comparisonStarted',false,'comparisonStatus','NOT_USED', ...
    'comparisonReference28',[], ...
    'modelOffsetPV',nan(6,1),'modelActual',[],'modelNominal',[], ...
    'comparisonThrustEnd',nan(2,1),'comparisonRaw',nan(4,1),'replayRawError',NaN);
end


function d=CBF_TRAJ_PHYSICAL_EVENT(packet)
% Generic normalized-interval physical input polynomial, rows T,tx,ty,tz.
% No optimizer, CBF ID, or dynamic extension data in this common function.
d=CBF_TRAJ_PHYSICAL_DIAG(packet.status);
d.returnGateReason=packet.status;d.comparisonStatus='NOT_USED';
if ~packet.valid||~isequal(size(packet.nominal),[4,3])||~isequal(size(packet.applied),[4,3])|| ...
        any(~isfinite([packet.nominal(:);packet.applied(:)])),return;end
a=packet.applied-packet.nominal;peak=max(abs(a(:,1)),abs(sum(a,2)));
% Endpoint and, only if interior, stationary-point comparison.
for k=1:4
    if a(k,3)~=0
        s=-a(k,2)/(2*a(k,3));
        if s>0&&s<1,peak(k)=max(peak(k),abs(a(k,1)+s*(a(k,2)+s*a(k,3))));end
    end
end
d.valid=true;d.active=any(peak>1e-8);d.peakDeltaControl=peak;
d.baseline=packet.nominal(:,1);d.applied=packet.applied(:,1);d.deltaControl=sum(a,2);
d.returnGate=packet.returnEligible&&~d.active;
if d.active,d.status='PHYSICAL_INTERVENTION';d.returnGateReason='CBF_INTERVENTION';
else,d.status='EQUIVALENT_BOUNDED_ACTUATION';end
end


function packet=CBF_TRAJ_PHYSICAL_PACKET(cr,H,cfg)
% Adapter for existing physical hold kinds. A new CBF only supplies this
% contract (or extends this adapter), not changes to COMMON trajectory law.
% Profiles are physical inputs over normalized s in [0,1], not QP variables.
packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3), ...
    'returnEligible',false,'status','INVALID_INTERVAL','holdDiag',[]);
lo=[0;-1;-1;-1];hi=[20;1;1;1]; % existing applied physical box; not a new constraint
if ~isfield(cfg,'inputProfileKind'),packet.status='UNKNOWN_HOLD_KIND';return;end
if ~isstruct(cr)||~all(isfield(cr,{'tmp','input','cbf'}))||~isstruct(cr.cbf),return;end
% A stateful method publishes completion only after the plant state update.
% Offline fixtures / stateless legacy ZOH have no such field.
if isfield(cr,'physicalApplicationCommitted')&&~isequal(cr.physicalApplicationCommitted,true)
    packet.status='INPUT_INTERVAL_NOT_APPLIED';return
end
raw=double(cr.tmp(:));u=double(cr.input(:));c=cr.cbf;
if numel(raw)~=4||numel(u)~=4||~isreal([raw;u])||any(~isfinite([raw;u]))|| ...
        any(u<lo-1e-8|u>hi+1e-8),return;end
% A future scheme may publish its physical packet directly here. Do not
% infer a nonconstant hold from its first thrust sample alone.
switch char(cfg.inputProfileKind)
    case 'ZOH'
        packet.nominal(:,1)=min(hi,max(lo,raw));packet.applied(:,1)=u;
    case 'QUADRATIC_THRUST'
        if isfield(c,'paperActuatorFallbackRateReset')&&~isempty(c.paperActuatorFallbackRateReset)&&logical(c.paperActuatorFallbackRateReset)
            packet.status='ACTUATOR_RATE_RESET';return
        end
        if ~all(isfield(c,{'paperHold','paperAdmissibleNuAfterViability','paperNominalNuRaw'}))||~isstruct(c.paperHold),return;end
        h=c.paperHold;b=double(c.paperAdmissibleNuAfterViability(:));
        if ~all(isfield(h,{'active','T0','q0','nu','Tend','qEnd','dt'}))||~isscalar(h.active)||~h.active||numel(b)~=2,return;end
        a=[h.T0;h.q0;h.nu;h.Tend;h.qEnd;h.dt;c.paperNominalNuRaw;b];
        if numel(a)~=9||~isreal(a)||any(~isfinite(a))||b(1)>b(2)||abs(h.dt-H)>1e-10|| ...
                abs(u(1)-h.T0)>1e-8||abs(h.Tend-(h.T0+H*h.q0+.5*H^2*h.nu))>1e-8||abs(h.qEnd-(h.q0+H*h.nu))>1e-8,return;end
        if ~isfield(cfg,'paperTorqueBounds')||~isequal(size(cfg.paperTorqueBounds),[3,2]),return;end
        tb=cfg.paperTorqueBounds;
        if any(~isfinite(tb(:)))||any(tb(:,1)>tb(:,2)),return;end
        % Already computed by the CBF on this exact state: do not rerun kernel.
        nb=min(b(2),max(b(1),double(c.paperNominalNuRaw)));
        packet.nominal=[h.T0,H*h.q0,.5*H^2*nb;min(tb(:,2),max(tb(:,1),raw(2:4))),zeros(3,2)];
        packet.applied=[h.T0,H*h.q0,.5*H^2*h.nu;u(2:4),zeros(3,2)];
        packet.holdDiag=[h.T0;h.q0;h.nu;nb;h.Tend;h.T0+H*h.q0+.5*H^2*nb;h.qEnd;h.q0+H*nb];
    otherwise
        packet.status='UNSUPPORTED_PHYSICAL_ADAPTER';return
end
packet.valid=true;packet.status='RAW_INPUT_OUT_OF_BOX';
if any(raw<lo-1e-9|raw>hi+1e-9),return;end
packet.status='CBF_NOT_SUCCESS';if ~flag(c,'success',true),return;end
packet.status='UNCERTIFIED_OR_UNKNOWN';if ~flag(c,'appliedWithoutCertificate',false),return;end
if isfield(cfg,'cbfEnabled')&&~cfg.cbfEnabled,packet.returnEligible=true;packet.status='CBF_OFF';return;end
packet.status='NOMINAL_NOT_FEASIBLE';if ~flag(c,'nominalFeasible',true),return;end
packet.status='CBF_RESIDUAL';if ~isfield(c,'maxViolation')||~isscalar(c.maxViolation)||~isfinite(c.maxViolation)||c.maxViolation>1e-8,return;end
packet.status='CBF_STAGE_NEGATIVE_OR_UNKNOWN';if ~isfield(c,'stageValues')||any(~isfinite(c.stageValues(:))|c.stageValues(:)<-1e-8),return;end
packet.returnEligible=true;packet.status='PREVIOUS_SAMPLE_FEASIBLE';
end
function ok=flag(c,name,want)
ok=isfield(c,name)&&isscalar(c.(name))&&isfinite(c.(name))&&c.(name)==want;
end


function o=geometryAdapter46(o,C)
% Match actual TEST shape descriptor (not hard-coded body/archive dimensions).
p=C.p;sh=struct('type',{},'f',{},'s',{},'l',{},'ground',{});
types={'DRONE_SPHERE','CABLE','LOAD_SPHERE'};gn={'GROUND_BODY','GROUND_CABLE','GROUND_LOAD'};
for k=1:3
 a=C.parts(k);short=sqrt(a.base(3,3));long=sqrt(a.base(3,3)+a.d);
 sh(end+1)=dtShape178(types{k},a.s/p.L,short,long,gn{k});
end
o.shapes186=sh;o.floor186=true;o.floorZ186=0;o.floorReserve186=o.margin;
o.geometrySpec205=struct('systemDefinitions',sh,'groundDefinitions',sh,'groundNormal',[0;0;1],'groundPoint',zeros(3,1));
end

function parts=observedParts46(obs,ids)
% No world input. Convert only current detected SPD ellipsoid components.
parts=struct('center',{},'kind',{},'params',{},'R',{},'obstacleName',{},'componentIndex',{});
for k=1:numel(obs)
 Q=obs(k).Q;[R,D]=eig((Q+Q')/2);a=sqrt(diag(D));assert(all(isfinite(a)&a>0),'Invalid observed shape');if det(R)<0,R(:,1)=-R(:,1);end
 parts(end+1)=struct('center',obs(k).p,'kind','ellipsoid','params',struct('axes',a),'R',R,'obstacleName',sprintf('observed_%d',ids(k)),'componentIndex',1);
 assert(norm(R*diag(a.^2)*R'-Q,'fro')<1e-10*max(1,norm(Q,'fro')),'Observed shape mismatch');
end
end

function cr=makePacket46(E,d)
% Same archived packet contract. Nominal feasible ONLY if the raw input
% can be independently checked using the selected successor certificate.
% Active event remains valid for certified bounded intervention even if raw is out of box.
raw=E.raw(:);u=d.u(:);p=E.C.p;
cr=struct('tmp',raw,'input',u,'cbf',struct('success',true,'appliedWithoutCertificate',false,'nominalFeasible',false,'maxViolation',Inf,'stageValues',NaN),'physicalApplicationCommitted',false);
if any(~isfinite(raw))||any(raw<[p.Tmin;-p.tauMax])||any(raw>[p.Tmax;p.tauMax])||norm(raw-u,inf)>1e-8,return;end
if isequal(raw,u)
 g=d.onlineGateMin;hm=d.onlineGatePhysicalMin;
else
 % Actual raw input (not clipped). Reuse selected successor T; same gate as trial09.
 if isfield(d,'nextT37'),E.nextT37=d.nextT37;end
 if isfield(E,'K41')&&isPre30(E.C)&&E.C.SD29.phase30<=E.C.SD29.P30.N
  [g,hm]=gatePrefix41(E,raw,true);
 else
  [g,hm]=jointGate34(E,raw);
 end
end
cr.cbf.stageValues=[g(:);hm(:)];cr.cbf.maxViolation=max([0;-g(:);-hm(:)]);
cr.cbf.nominalFeasible=all(isfinite(cr.cbf.stageValues))&&all(g>=-1e-8)&&all(hm>=-1e-9);
end

function cal=prepareCalibration46(C)
% Reproduce archived prepareFlight234 algorithm on TEST's embedded HLC,
% at a synthetic rest hover (actual flight starts with scene velocity).
% Not a calibration on the original GUI object. No online reevaluation.
tt=tic;p=C.p;[x,~,rr]=case07(C,1);j=rr(:);j(5:end)=0;
F=C.gain{1};F2=C.gain{2};F4=C.gain{3};H=C.H;
assert(norm(x(16:18))+norm(x(10:12))+norm(x(22:24))<1e-10,'Calibration requires rest');
[u0,rc,vf0]=calMap46(x,j,p,H,F,F2,F4);
head=min(u0-[p.Tmin;-p.tauMax],[p.Tmax;p.tauMax]-u0);
assert(all(isfinite(u0))&&rc>sqrt(eps)&&all(head>0),'Calibration hover headroom');
h=eps^(1/3)*sqrt(p.g*p.L);A=zeros(numel(vf0),3);
for k=1:3
 q=j;q(4+k)=q(4+k)+1;vf=Vfd_SuspendedLoadxyDst([],H,hlcx06(x),q.',F);A(:,k)=vf(:)-vf0(:);
 q=j;q(4+k)=q(4+k)-.5;vm=Vfd_SuspendedLoadxyDst([],H,hlcx06(x),q.',F);
 assert(norm(vm(:)-vf0(:)+.5*A(:,k),inf)<=1e-10*max(1,norm(A(:,k),inf)),'Calibration affine map');
end
[~,S,V]=svd(A,0);sv=diag(S);rk=sum(sv>max(size(A))*eps(max([sv;0])));Pf=eye(3)-V(:,1:rk)*V(:,1:rk).';Pf=(Pf+Pf.')/2;
assert(norm(A*Pf,'fro')<=1e-10*max(1,norm(A,'fro')),'Calibration nullspace');
J1=calJac46(x,j,p,H,F,F2,F4,h);J2=calJac46(x,j,p,H,F,F2,F4,h/2);
G1=diag(1./head)*J1;G=diag(1./head)*J2;rel=norm(G-G1,'fro')/max(1,norm(G,'fro'));
assert(isfinite(rel)&&rel<1e-3,'Calibration derivative refinement');sh=norm(G*Pf,2);sf=norm(G*(eye(3)-Pf),2);rho=blendWeight234(sh,sf);
cal=struct('Pf',Pf,'rho',rho,'A',A,'G',G,'sh',sh,'sf',sf,'rank',rk,'rel',rel,'ms',1000*toc(tt));
end
function [u,rc,vf]=calMap46(x,j,p,H,F,F2,F4)
vf=Vfd_SuspendedLoadxyDst([],H,hlcx06(x),j.',F);[u,~,B]=fromJet06(x,reshape(j,4,7),p,vf,F2,F4,zeros(3,1));rc=rcond(B);
end
function J=calJac46(x,j,p,H,F,F2,F4,h)
J=zeros(4,3);for k=1:3,jp=j;jm=j;jp(4+k)=jp(4+k)+h;jm(4+k)=jm(4+k)-h;[up,rp]=calMap46(x,jp,p,H,F,F2,F4);[um,rm]=calMap46(x,jm,p,H,F,F2,F4);assert(min(rp,rm)>sqrt(eps)&&all(isfinite([up;um])),'Calibration derivative map');J(:,k)=(up-um)/(2*h);end
end


function [n,e]=auditTrajectory46(C,o,st,beta)
% Executed once per parameter set before flight. These are isolated adapter
% tests, not a simulation of tracking or safety for arbitrary states.
H=C.H;cfg=struct('inputProfileKind','ZOH','cbfEnabled',true);
c=struct('success',true,'appliedWithoutCertificate',false,'nominalFeasible',true,'maxViolation',0,'stageValues',1);
u=[(C.p.m+C.p.ml)*C.p.g;0;0;0];
cr=struct('tmp',u,'input',u,'cbf',c,'physicalApplicationCommitted',true);
n=0;e=0;
for j=1:6
 r=cr;active=false;gate=false;valid=true;
 switch j
  case 1,gate=true;
  case 2,r.tmp(1)=25;r.input(1)=20; % saturation only, gate remains closed
  case 3,r.input(2)=.2;active=true;
  case 4,r.cbf.nominalFeasible=false;
  case 5,r.physicalApplicationCommitted=false;valid=false;
  case 6,r.tmp(1)=-5;r.input(1)=1;active=true;
 end
 d=CBF_TRAJ_PHYSICAL_EVENT(CBF_TRAJ_PHYSICAL_PACKET(r,H,cfg));
 assert(d.valid==valid&&d.active==active&&d.returnGate==gate,'REV046 packet/event fixture mismatch');n=n+1;
end
[x,~,rr]=case07(C,1);before=rr(:);before(1:3)=before(1:3)+[.2;.1;0];before(5:7)=[1;.2;0];
% First valid flight cycle and first intervention: test exact archived semantics.
[s,a]=stepMotion(st,struct('active',false,'returnGate',false,'same204',false),x(13:15),x(16:18),x(1:3),before,[],beta,o);
assert(s.mode==0&&isequal(a,before),'REV046 inactive first cycle');n=n+1;
[s,a]=stepMotion(st,struct('active',true,'returnGate',false,'same204',false),x(13:15),x(16:18),x(1:3),before,[],beta,o);
e=max(e,norm(a(1:3)-x(13:15),inf));assert(s.mode==1&&e<1e-12&&isequal(a([4,8:28]),before([4,8:28])),'REV046 first intervention reference');n=n+1;
% Same shape matrices as the actual CBF, for nonvertical cable.
q=[.3;-.4;-sqrt(.75)];pl=[0;0;3];pd=pl-C.p.L*q;
[cc,qq]=worldShapes205(o.shapes186,pl,pd);
for j=1:3
 a=C.parts(j);e=max([e,norm(cc(:,j)-(pl-a.s*q),inf),norm(qq(:,:,j)-(a.base+a.d*q*q'),'fro')]);
end
assert(e<1e-10,'REV046 shape mismatch');n=n+3;
% Observation adapter (ellipsoid with nontrivial rotation).
R=[cos(.4),-sin(.4),0;sin(.4),cos(.4),0;0,0,1];Q=R*diag([.16,.21,.26].^2)*R';
obs=struct('p',[3;4;5],'Q',Q);parts=observedParts46(obs,7);[p1,Q1]=dtPart178(parts(1),1);
e=max([e,norm(p1-obs.p),norm(Q1-Q,'fro')]);assert(e<1e-10&&strcmp(parts.obstacleName,'observed_7'),'REV046 observation shape mismatch');n=n+1;
end

% ===== REV048: rigorous exact-model directional ZOH envelopes =====
function R=rotationEnvelope48(K,U)
% bdot=R(omega x e3); bddot=R(alpha x e3+omega x (omega x e3)).
% Angular kinetic energy gives ||omega(t)|| <= W throughout the hold.
% Subtract midpoint inertia from the gyroscopic cross product:
% ||alpha||<=A, ||alpha_dot||<= (Jmax-Jmin)/Jmin * W*A.
% Taylor's integral remainder then bounds the entire b(t) enclosure.
p=K.p;H=K.H;j0=min(p.J);dj=max(p.J)-j0;
tau=U(2:4,:);uj=tau./sqrt(p.J);
W=(K.s+H*sqrt(sum(uj.^2,1)))/sqrt(j0);
A=(sqrt(sum(tau.^2,1))+.5*dj*W.^2)/j0;
B3=W.^3+(3+dj/j0)*W.*A;
R.d1=K.bdot48;R.d2=K.bddBias48+K.bddMap48*tau;
R.bhat=K.b+H*R.d1+.5*H^2*R.d2;
R.err=H^3/6*B3+1e-12; % numerical cushion, not validated arithmetic
end
function z=endpointDot48(P,R)
z=max(-1,min(1,P.n'*R.bhat-R.err));
end
function z=tailDot48(P,tail,R)
l=endpointDot48(P,R);z=cos(min(pi,acos(l)+tail));
end
function [ah,a]=directionalAccel48(P,K,U,T,delta,sp,R)
% Keep original valid lower bounds, intersect with the directional bounds.
% Whole-hold projection is a quadratic minimum minus the uniform Taylor
% error. Tail projection uses endpoint enclosure + existing witness arc.
ah=emit40_terminal_eval_acc(P,U,K.M,delta);a=emit40_terminal_eval_acc(P,T,K.M,delta+K.G.D*sp);
if isempty(R),return;end
N=numel(U);z=emit40_terminal_eval_qmin(P.dot+zeros(1,N),P.n'*R.d1+zeros(1,N),P.n'*R.d2,K.H)-R.err;
z=max(-1,min(1,z));ah=max(ah,U./K.M.*z-P.grav);
a=max(a,T./K.M.*tailDot48(P,K.G.D*sp,R)-P.grav);
end
function [en,cone]=cableEnvelope48(K,U,T,delta,old)
% q-speed bound ||qd(t)|| <= ||qd0||+t*U/(mL); works even at U=0.
% Actual-thrust energy (U>0) has no thrust mismatch during this ZOH.
% For any time in the hold, E_T <= max(1,U/T)*E_U. No assumption about
% next actual input: T is ONLY the successor witness parameter.
p=K.p;H=K.H;mu=p.m*p.L;qv=K.qSpeed48;alpha=K.qAngle48;
qArc=H*qv+.5*H^2*U/mu;speed=qv+H*U/mu;
rel=min(pi,alpha+qArc+delta);kin=sqrt(max(0,2*sin(rel/2).^2+mu*speed.^2./(2*T)))+1e-12;
en=min(old,kin);cone=min(delta+emit40_terminal_eval_angleE(en),alpha+qArc+1e-12);
ix=U>0;if any(ix)
 r=sqrt(max(0,1+K.q'*K.b+mu*K.qd2./(2*U(ix))))+delta(ix)/sqrt(2);
 conv=sqrt(max(1,U(ix)./T(ix))).*r+1e-12;
 en(ix)=min(en(ix),conv);cone(ix)=min(cone(ix),delta(ix)+emit40_terminal_eval_angleE(r+1e-12));
end
cone=min(cone,delta+emit40_terminal_eval_angleE(en));
end
function row=nominalAudit48(E,d)
% Offline comparison only, using exactly the same current state, raw input,
% available certificate options and selected successor proof thrust.
% A negative result is non-certification, not proof of physical necessity.
p=E.C.p;in=E.rawOK&&all(inputMargin06(E.raw,p)>=0);corr=NaN;if isfield(d,'u'),corr=norm(d.u-E.raw,inf);end
row={in,corr,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN};
if ~in,return;end
try
 T=E.C.J33T;if isPre30(E.C),T=E.C.SD29.P30.T;end;if isfield(d,'nextT37'),T=d.nextT37;end
 E.nextT37=T;F=E;F.legacyBounds48=true;[g0,h0,v0]=jointGate34(F,E.raw);[g1,h1,v1]=jointGate34(E,E.raw);
 row={in,corr,true,T,min(g0),min(g1),min(h0),min(h1),v0(1,2),v0(2,2),v0(3,2),v0(4,2),v1(3,2),v1(4,2)};
catch ME
 % A diagnostic exception must not change actual control. It is recorded as
 % Compared=false; MATLAB preflight and final hard gate remain mandatory.
 warning('REV048:NominalAudit','%s',ME.message);
end
end

function T=pathMetrics47(F,P,cases,H,enabled)
% Offline only. Focused/general reference paths are exactly straight lines.
% Use actual end-of-hold positions, and the true initial state at t=0.
rows=cell(0,20);
if enabled&&~isempty(F)
 [G,la,ca,ge,mo]=findgroups(F.Param,F.Case,F.Geometry,F.Mode);
 for i=1:numel(la)
  lab=char(string(la(i)));a=F(G==i,:);a=sortrows(a,'Tick');
  j=find(cellfun(@(c)strcmp(c.Param,lab)&&c.Case==ca(i)&&c.Geometry==ge(i),cases),1);
  assert(~isempty(j),'Missing original scene');c=cases{j};r=c.reference.rr;
  assert(norm(r(1:3,2))>0&&all(all(r(1:3,3:end)==0)),'Path metric requires straight reference');
  n=r(1:3,2)/norm(r(1:3,2));p0=r(1:3,1);Pperp=eye(3)-n*n';
  pp=[c.x(13:15)';a.LoadX,a.LoadY,a.LoadZ];vv=[c.x(16:18)';a.LoadVx,a.LoadVy,a.LoadVz];
  e=(pp-p0')*Pperp;dist=vecnorm(e,2,2);vr=sum(e.*(vv*Pperp),2)./max(dist,1e-12);tt=[0;H*a.Tick];
  [pk,ip]=max(dist);L=sum(vecnorm(diff(pp),2,2));
  b=P(strcmp(P.Param,lab)&P.Case==ca(i)&P.Geometry==ge(i)&P.Mode==mo(i),:);b=sortrows(b,'Tick');
  k=find(b.AllPartsBeyondAllObstacles,1);passT=NaN;passD=NaN;beforePk=NaN;afterPk=NaN;extra=NaN;passVr=NaN;
  if ~isempty(k),passT=H*b.Tick(k);ipass=find(tt==passT,1);assert(~isempty(ipass));passD=dist(ipass);beforePk=max(dist(1:ipass));afterPk=max(dist(ipass:end));extra=afterPk-passD;passVr=vr(ipass);end
  progress=(pp(end,:)-pp(1,:))*n;alongError=(pp(end,:)-p0')*n-tt(end)*norm(r(1:3,2));
  rows(end+1,:)={lab,ca(i),ge(i),mo(i),tt(end),passT,passD,beforePk,afterPk,extra,pk,tt(ip),dist(end),trapz(tt,dist),L,progress,alongError,max(vr),passVr,vv(end,:)*n};
 end
end
T=tab07(rows,{'Param','Case','Geometry','Mode','Duration_s','FirstPass_s','PathDistanceAtPass_m','MaxBeforePass_m','MaxAfterPass_m','PostPassExtra_m','MaxPathDistance_m','PeakTime_s','FinalPathDistance_m','IntegralPathDistance_ms','SampledFlightLength_m','ForwardProgress_m','AlongTrackTimingError_m','MaxOutwardSpeed_mps','OutwardSpeedAtPass_mps','FinalForwardSpeed_mps'});
end


% ===== REV049: certificate-only secondary selection =====
function Ts=lowerCandidates49(p,T,floorT)
% Existing jointT33 is the preference, NOT a hard constraint. No increase
% is made by this selection. Do not spend time on an already small proof.
% No assumed monotonicity in T for the joint obstacle/cable gate.
ref=max(jointT33(p),floorT);Ts=[];
if isfinite(T)&&isfinite(ref)&&ref>0&&ref<T-1e-9
 Ts=unique([ref,ref+.5*(T-ref),ref+.75*(T-ref)],'stable');
 Ts=Ts(Ts>=p.Tmin&Ts<=p.Tmax&Ts<T-1e-9);
end
end

function [T,g,h,sch,a]=lowerProof49(E,U,T,g,h)
% All candidates share exactly the same actual input and current state.
% A lower parameter is committed only on a complete strict nonnegative
% analytic gate. In particular the winning schedule is from THAT column.
% No second SQP, no primary cost tradeoff, no unchecked parameter reset.
tt=tic;old=T;g0=min([g(:);h(:)/.1]);sch={};n=0;accepted=0;
if isfinite(g0)&&g0>=-1e-9&&T>jointT33(E.C.p)+1e-9
 Ts=lowerCandidates49(E.C.p,T,groundFloor45(E,U));n=numel(Ts);
 if n>0
  Ec=E;Ec.nextT37=Ts;
  [gg,hh,~,ss]=CBF_REV039_TERMINAL_EVAL('rows',Ec,repmat(U,1,n));
  good=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1);
  k=find(good,1,'first');
  if ~isempty(k),T=Ts(k);g=gg(:,k);h=hh(:,k);sch=ss(:,k);accepted=1;end
 end
end
a=[old,T,n,accepted,g0,min([g(:);h(:)/.1]),1000*toc(tt)];
end

function [Ct,ok,a]=releasePhysical49(C,x,rr)
% Remove all departed geometry. A different physical-only terminal witness
% is allowed ONLY if current membership AND its complete hold/next gate pass.
% If not, the caller retains the already valid physical prefix (no obstacles).
tt=tic;p=C.p;old=C.SD29.P30.T;Ct=C;Ct.SD29=prepareSD54(p,C.H,isGenerated39(C));Ct.SD29.active=false;Ct.J33T=old;
E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);K=emit40_terminal_eval_prepare(E,false);
% Exact current-state terminal acceleration floor, not the next-state floor.
rad=K.G.D*K.s;z=cos(min(pi,K.ground.az+rad));fl=K.M*p.g/max(z,1e-12);
Ts=[lowerCandidates49(p,old,fl),old];n=0;ok=false;
for T=Ts
 n=n+1;Ct.J33T=T;[B,valid,uw]=jointCert34(x,Ct,1);
 if ~valid||any(B<0),continue;end
 E.C=Ct;[g,h]=CBF_REV039_TERMINAL_EVAL('rows',E,uw);
 if all(isfinite(g))&&all(isfinite(h))&&all(g>=0)&&all(h>=0),ok=true;break;end
end
if ~ok,Ct=C;end
a=[1,old,Ct.J33T,n,double(ok),1000*toc(tt)];if ~ok,a(3)=old;end
end

function auditProof49(C)
% Offline regression, no obstacle/trajectory look-ahead in online control.
p=C.p;[x,~,rr]=case07(C,1);C.SD29.active=false;C.J33T=p.Tmax;
E=struct('C',C,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);E.K39=emit40_terminal_eval_prepare(E,false);
U=[(p.m+p.ml)*p.g;0;0;0];E.nextT37=p.Tmax;
[g,h]=CBF_REV039_TERMINAL_EVAL('rows',E,U);if all(g>=0)&&all(h>=0)&&jointT33(p)<p.Tmax-1e-9
 [T,gg,hh,~,a]=lowerProof49(E,U,p.Tmax,g,h);
 assert(T<=p.Tmax&&all(gg>=0)&&all(hh>=0),'REV049 fixed-input proof regression');
 if a(4)>0,Ec=E;Ec.nextT37=T;[v,w]=CBF_REV039_TERMINAL_EVAL('rows',Ec,U);assert(norm(v-gg,inf)<1e-9&&norm(w-hh,inf)<1e-9,'REV049 batch/scalar proof regression');end
end
assert(isempty(lowerCandidates49(p,jointT33(p),0)),'REV049 no increase regression');
% Empty-observation transition fixture: old certificate has no remaining
% obstacle rows; test the current membership and its new witness together.
C.SD29.active=true;C.SD29.pre30=true;C.SD29.phase30=1;
C.SD29.P30=struct('N',0,'T',p.Tmax,'sep',{{}},'O',[]);
[Ct,ok,a]=releasePhysical49(C,x,rr);
if ok,assert(~isPre30(Ct)&&Ct.J33T<=p.Tmax&&a(5)==1,'REV049 empty snapshot regression');end
end

% ===== REV050: kinetic energy identity, no extra state/decision variable =====
function sp=momentumBound50(y,uj,H,c)
% ydot=uj+f(y), y'*f(y)=0, ||f(y)||<=c||y||^2.
% d ||y||^2/dt=2 y'*uj and ||y(t)||<=s+ur*t.
% Integrating the discrepancy from y+t*uj gives
% ||y(H)||^2 <= ||y+H*uj||^2 + 2*ur*c*(s^2*H^2/2+s*ur*H^3/3+ur^2*H^4/12).
% All three bounds apply to exactly the same physical motion; their minimum
% is valid. In particular zero torque preserves rotational energy exactly.
s=norm(y);ur=sqrt(sum(uj.^2,1));e2=sum((y+H*uj).^2,1);
old=sqrt(e2)+c*H*(s*s+s*ur*H+ur.^2*H^2/3);
work=sqrt(max(0,e2+2*c*ur.*(.5*s*s*H^2+s*ur*H^3/3+ur.^2*H^4/12)));
sp=min(old,min(s+H*ur,work));
end

function [n,e,z]=auditMomentum50(C)
% Pure algebra, offline; independent nonlinear checks are separate.
p=C.p;G=C.SD29;H=C.H;n=0;e=-Inf;z=0;
for i=1:48
 y=G.smax*[sin(i);cos(2*i);sin(3*i)]/sqrt(3);
 U=[zeros(3,1),p.tauMax./sqrt(p.J).*[sin(i),cos(i);cos(2*i),sin(2*i);sin(3*i),cos(3*i)],-y/H];
 % Cover actual candidate counts: proof selection, SQP differences,
 % descent batches, plus larger arrays. Independent scalar oracle.
 for N=[1 2 3 4 5 8 16 32]
  V=U(:,mod(0:N-1,size(U,2))+1);
  a=momentumBound50(y,V,H,G.c);s=norm(y);ur=sqrt(sum(V.^2,1));old=sqrt(sum((y+H*V).^2,1))+G.c*H*(s*s+s*ur*H+ur.^2*H^2/3);
  ref=zeros(1,N);
  for j=1:N
   uj=V(:,j);r=norm(uj);e2=norm(y+H*uj)^2;
   w=sqrt(max(0,e2+2*r*G.c*(s*s*H^2/2+s*r*H^3/3+r*r*H^4/12)));
   ref(j)=min([sqrt(e2)+G.c*H*(s*s+s*r*H+r*r*H^2/3),s+H*r,w]);
  end
  assert(isequal(size(a),[1 N])&&all(isfinite(a))&&all(a>=0)&&all(a<=old+1e-12)&&abs(a(1)-s)<1e-12,'REV051 momentum enclosure regression');
  assert(max(abs(a-ref))<=1e-12*(1+max(abs(ref))),'REV051 scalar/batch momentum mismatch');
  e=max(e,max(a-old));z=max(z,abs(a(1)-s));n=n+numel(a);
 end
end
end

function row=nominalAudit50(E,d)
% Offline identical raw/selected proof comparison, excluding new optimizer.
p=E.C.p;in=E.rawOK&&all(inputMargin06(E.raw,p)>=0);row={in,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN};
if ~in,return;end
try
 T=E.C.J33T;if isPre30(E.C),T=E.C.SD29.P30.T;end;if isfield(d,'nextT37'),T=d.nextT37;end
 E.nextT37=T;F=E;F.legacyMomentum50=true;[g0,h0,v0]=jointGate34(F,E.raw);[g1,h1,v1]=jointGate34(E,E.raw);
 row={in,true,T,min(g0),min(g1),min(h0),min(h1),v0(1,2),v1(1,2)};
catch ME
 warning('REV050:NominalAudit','%s',ME.message);
end
end

% ===== REV053: extend a current certificate, do not restart a certified motion =====
function [P,ok]=extendCurrent53(x,C,obs,ids,oldID,geo,rr)
P=C.SD29.P30;ok=false;j=C.SD29.phase30;p=C.p;H=C.H;G=C.SD29;
[~,~,R,~,pg,vg]=state33(x,C);[~,ix]=ismember(ids,oldID);
if numel(P.sep)~=numel(oldID)||j<1||j>P.N+1,return;end
oldSep=P.sep;P.sep=cell(1,numel(obs));P.O=obs;P.plane35=zeros(0,9);
% Every unchanged row is preserved exactly; no dropped observed part can
% enter the new certificate. Geometry equality was already checked by update34.
for i=find(ix(:).'>0),P.sep{i}=oldSep{ix(i)};end
if j<=P.N
 if ~all(isfield(P,{'axis35','l35','r35','R','pa','coneAxis','coneRadius','Ground'})),return;end
 [pp,vv]=nominal34(pg,vg,P,j,H);
 % The existing common witness supplies the geometric direction candidates.
 % Use the CURRENT measured velocity, not a future or planned reference.
 rg=rr;rg(1:3,2)=vg;
 for i=find(ix(:).'==0)
  [W,b,found]=plane34(C,P,obs(i),P.R(:,:,1),P.axis35,P.l35,P.r35,pg,vg,pp,vv,geo,rg,j);
  if ~found||~isfinite(b)||b<1e-6,return;end
  P.sep{i}=W;P.plane35(end+1,:)=[i,b,b,0,0,0,NaN,W.Aend,W.Aend];
 end
else
 % Existing terminal certificate: keep its current T and angular witness.
 % Each new object's projected stopping reserve is evaluated directly from
 % the current state; no attitude path is synthesized here.
 Et=struct('C',C,'x',x);K=emit40_terminal_eval_prepare(Et,false);T=P.T;
 if ~isfinite(T)||T<=0,return;end
 rad=G.D*K.s;er=emit40_terminal_eval_energy(K,T)+rad/sqrt(2);cone=rad+emit40_terminal_eval_angleE(er);
 at=T/K.M*R(:,3)-p.g*[0;0;1];
 for i=find(ix(:).'==0)
  O=obs(i);r=pg-O.p;ns=[r,vg,at];if vg'*vg>1e-12,ns(:,end+1)=r-vg*(r'*vg/(vg'*vg));end
  best=-Inf;Wbest=[];
  for k=1:size(ns,2)
   n=ns(:,k);if norm(n)<1e-9,continue;end;n=n/norm(n);
   W=struct('n',n,'O',O,'ss',eta34(C,O,n),'geo',geo,'ticks39',0);
   S=emit40_terminal_eval_packSchedule(C,K,W);[bi,ai]=emit40_terminal_eval_reserve(S,K,T,rad,cone);b=min(bi);
   if isfinite(b)&&b>=1e-6&&b>best,W.capEnd=emit40_terminal_eval_cap(S.tail,cone);W.cap=zeros(3,0);W.Aend=ai;Wbest=W;best=b;end
  end
  if isempty(Wbest),return;end;P.sep{i}=Wbest;P.plane35(end+1,:)=[i,best,best,0,0,0,NaN,Wbest.Aend,Wbest.Aend];
 end
end
% All physical and obstacle rows are checked together, including the SAME
% common witness for the next hold. Never accept independent per-row inputs.
Ct=C;Ct.SD29.P30=P;[B,valid,uw,meta]=jointCert34(x,Ct,j);
if ~valid||any(~isfinite(B))||any(B<0)||any(inputMargin06(uw,p)<0),return;end
E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
[g,h]=jointGate34(E,uw);if any(~isfinite(g))||any(~isfinite(h))||any(g<0)||any(h<0),return;end
P.B0=min(B(3:end));P.score=NaN; % no reference-score-based extension
if ~isempty(meta),P.Aend=min(meta(:,3));end
ok=true;
end

% ===== REV054: common analytic angular envelope, same damping witness =====
function G=prepareSD54(p,H,enabled)
G=prepareSD29(p,H);G.tight54=enabled;if ~enabled,return;end
% For a=-y/H, ||y(t)||<=s(1-t/H)+c*s^2*t <= s (old defect <=s).
% Refined integration of the squared chord bounds the endpoint by rho*s.
% The integral of the chord bounds the total rotation in this hold.
k=G.c*H*G.smax;assert(k<=3/14+1e-12,'REV054 witness domain');
G.rho=k*(1+k+k*k)/3;G.D=(H*(1+k)/(2*sqrt(min(p.J))))/(1-G.rho);
end
function [sp,delta]=angularEnvelope54(y,a,H,c,jmin)
% For arbitrary ZOH input, ||y(t)|| <= s+r*t and
% ||y(t)|| <= chord(s,e,t/H)+c*int_0^t (s+r*v)^2 dv.
% The latter polynomial is convex, hence bounded by its endpoint chord.
% Both imply uniform M. Then ||y(t)|| <= chord(s,e+c*H*M^2,t/H).
% Integrate this nonnegative chord and its square exactly. No future input
% assumption beyond this ZOH; terminal witness is the existing -J*w/H.
s=norm(y);r=sqrt(sum(a.^2,1));e2=sum((y+H*a).^2,1);e=sqrt(e2);
f=c*H*(s*s+s*r*H+r.^2*H^2/3);
w=c*(.5*s*s*H^2+s*r*H^3/3+r.^2*H^4/12);
sp=min(e+f,min(s+H*r,sqrt(max(0,e2+2*r.*w))));
delta=min(H*s+.5*r*H^2,.5*H*(s+e)+w)/sqrt(jmin);
M=min(s+H*r,max(s,e+f));b=e+c*H*M.^2;
sp=min(sp,e+c*H/3*(s*s+s*b+b.^2));
delta=min(delta,H/(2*sqrt(jmin))*(s+b));
end
function auditAngular54(C)
p=C.p;G=C.SD29;H=C.H;if ~isfield(G,'tight54')||~G.tight54,return;end
for i=1:32
 y=G.smax*i/32*[sin(i);cos(i);.3]/sqrt(1.09);
 a=[-y/H,zeros(3,1),p.tauMax./sqrt(p.J).*[sin(i);cos(i);sin(2*i)]];
 [sp,d]=angularEnvelope54(y,a,H,G.c,min(p.J));
 assert(sp(1)<=G.rho*norm(y)+1e-12&&d(1)+G.D*sp(1)<=G.D*norm(y)+1e-12,'REV054 witness contraction');
 for j=1:size(a,2),aj=a(:,j);[sj,dj]=angularEnvelope54(y,aj,H,G.c,min(p.J));assert(abs(sj-sp(j))+abs(dj-d(j))<1e-12,'REV054 batch/scalar mismatch');end
end
end


% ===== REV055: numerical reuse and direct receding-obstacle certificate =====
function A=axisColumns55(R,n,t)
% Rodrigues for R*rot(n,t)*e3 (arbitrary axis, zero axis at zero angle).
e=[0;0;1];K=hat05(n);A=R*e+(R*K*e)*sin(t)+(R*K*K*e)*(1-cos(t));
end
function A=rotationBatch55(R,n,t)
K=hat05(n);L=R*K;M=L*K;A=reshape(R(:)+L(:)*sin(t)+M(:)*(1-cos(t)),3,3,numel(t));
end
function s=scoreFromState55(p,v,C,P,j,rr,at)
H=C.H;horizon=1.5;steps=min(max(0,P.N-j+1),floor(horizon/H));
if steps>0,A=P.pa(:,j:j+steps-1);p=p+steps*H*v+H^2*A*((steps-.5:-1:.5)');v=v+H*sum(A,2);end
t=horizon-H*steps;p=p+t*v+.5*t*t*at;v=v+t*at;
pgref=rr(1:3,1)+C.p.m*C.p.L/(C.p.m+C.p.ml)*[0;0;1];vr=rr(1:3,2);pr=pgref+horizon*vr;s=sum((p-pr).^2)+.2*sum((v-vr).^2);
end
function n=capNormal55(r,a,err)
% Maximize n'*r on ||n||=1 and n'*a>=err. This is a proposal only;
% no feasibility claim is based on this construction. All analytic hard
% rows are checked with the existing evaluator before any commitment.
n=[];nr=norm(r);na=norm(a);if nr<=1e-10||na<=1e-10||~isfinite(err)||err<0||err>=na,return;end
r=r/nr;v=a/na;z=max(-1,min(1,v'*r));k=err/na;
if z>=k,n=r;return;end
w=r-z*v;nw=norm(w);if nw<=1e-10,return;end
n=k*v+sqrt(max(0,1-k*k))*w/nw;n=n/norm(n);
end
function [K,g,h,a]=recedingNominal55(E,U,T,g,h)
% Only same-input, same-proof-thrust admission. A failed proposal is discarded.
% A direction is synthesized from current relative position and velocity,
% and the certified endpoint attitude enclosure. No assumed future target.
K=E.K39;a=[0 0 NaN];no=numel(K.options);ni=5+3*no;
if no==0||T<=0||T>E.C.p.Tmax||any(~isfinite(U))||any(inputMargin06(U,K.p)<0),return;end
[sp,~]=angularEnvelope54(K.y,U(2:4)./sqrt(K.p.J),K.H,K.G.c,min(K.p.J));R=rotationEnvelope48(K,U);ez=[0;0;1];
at=T/K.M*R.bhat-K.p.g*ez;err=T/K.M*(R.err+2*sin(min(pi,K.G.D*sp)/2))+1e-10;
% Candidate generation uses only the measured state and current ZOH.
p1=K.pG+K.H*K.vG+.5*K.H^2*(U(1)/K.M*K.b-K.p.g*ez);
for i=1:no
 ix=3*i-2:3*i;if all(h(5+ix)>=0)&&all(g(ni+13+ix)>=0),continue;end
 opts=K.options{i};W=opts{K.incumbent45{i}(1)}.W;r=K.pG-W.O.p;
 if r'*K.vG<=0,continue;end
 n=capNormal55(p1-W.O.p,at,err);if isempty(n),continue;end
 W=emit40_terminal_eval_withNormal(E.C,W,n);[opts,~]=addOption45(E.C,K,opts,W);
 if numel(opts)>numel(K.options{i}),K.options{i}=opts;a(1)=a(1)+1;end
end
if a(1)==0,return;end
Ec=E;Ec.K39=K;Ec.nextT37=T;[gg,hh]=CBF_REV039_TERMINAL_EVAL('rows',Ec,U);a(3)=min([gg;hh/.1]);
if all(isfinite(gg))&&all(isfinite(hh))&&all(gg>=0)&&all(hh>=0),g=gg;h=hh;a(2)=1;else,K=E.K39;end
end
function auditNumerics55(C)
R=rotation03([.23;-.17;.41]);n=[.7;-.4;.2];n=n/norm(n);t=[0,.01,.2,.5];A=rotationBatch55(R,n,t);B=axisColumns55(R,n,t);
for i=1:numel(t),S=R*rotArc15(n,t(i));assert(norm(A(:,:,i)-S,'fro')<1e-12&&norm(B(:,i)-S(:,3))<1e-12,'REV055 rotation batch');end
for i=1:30
 r=[sin(i);cos(i);.2];a=[cos(2*i);sin(2*i);.1];b=.3*norm(a);n=capNormal55(r,a,b);
 assert(~isempty(n)&&abs(norm(n)-1)<1e-12&&n'*a>=b-1e-12,'REV055 normal proposal');
end
p=[1;2;3];v=[.1;-.2;.3];P=struct('N',12,'pa',reshape(sin(1:36),3,12),'at',[.2;.3;.4]);rr=zeros(4,7);rr(1:3,1)=p;rr(1:3,2)=v;
for j=1:P.N+1
 [pp,vv]=nominal34(p,v,P,j,C.H);pt=p;vt=v;for k=j:P.N,pt=pt+C.H*vt+.5*C.H^2*P.pa(:,k);vt=vt+C.H*P.pa(:,k);end
 assert(norm(pt-pp(:,end))+norm(vt-vv(:,end))<1e-11,'REV055 path arithmetic');
 steps=min(max(0,P.N-j+1),floor(1.5/C.H));pt=p;vt=v;for k=j:j+steps-1,pt=pt+C.H*vt+.5*C.H^2*P.pa(:,k);vt=vt+C.H*P.pa(:,k);end
 t=1.5-C.H*steps;pt=pt+t*vt+.5*t*t*P.at;vt=vt+t*P.at;pr=p+C.p.m*C.p.L/(C.p.m+C.p.ml)*[0;0;1]+1.5*v;
 sc=sum((pt-pr).^2)+.2*sum((vt-v).^2);assert(abs(sc-scoreFromState55(p,v,C,P,j,rr,P.at))<1e-10,'REV055 score arithmetic');
end
% Check vectorized/scalar plane reserve at start and intermediate suffix,
% including the empty prefix and both native geometry forms.
[x,~,~,~,world]=caseGeneral34(C,343);[~,~,R,~,pg,vg]=state33(x,C);axis=[1;0;0];O=world(1);dirs=[cos(1:12);sin(1:12);.2*ones(1,12)];dirs=dirs./sqrt(sum(dirs.^2,1));
for N=[0 1 8 26]
 pos=linspace(0,.12,N+1);if N==0,pos=0;end;l=pos(1:end-1);r=pos(2:end);
 Q=struct('T',min(C.p.Tmax,1.2*(C.p.m+C.p.ml)*C.p.g),'N',N,'d',.001*ones(1,N+1),'dEnd',.001,'eEnd',.001,'R',rotationBatch55(R,axis,pos),'coneAxis',-axisColumns55(R,axis,[(l+r)/2,pos(end)]),'coneRadius',.12*ones(1,N+1));
 for geo=1:2
  for j=unique([1,max(1,ceil(N/2)),N+1])
   z=planeBatch55(C,Q,O,R,axis,l,r,pg,vg,geo,dirs,j);
   for i=1:size(dirs,2),[~,v]=planeValue35(C,Q,O,R,axis,l,r,pg,vg,geo,dirs(:,i),j);assert((isinf(v)&&isinf(z(i)))||(isfinite(v)&&isfinite(z(i))&&abs(v-z(i))<1e-8*(1+abs(v))),'REV055 plane batch/scalar mismatch');end
  end
 end
end
end

function B=planeBatch55(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0)
% Same fixed-plane prefix reserve as planeValue35/suffix30. Rows are
% separating directions, columns are hold intervals. The scalar final
% evaluator and the common current membership gate remain mandatory.
B=-inf(size(n,2),1);if isempty(n),return;end
p=C.p;H=C.H;M=p.m+p.ml;k=p.m*p.L/M;tail=C.SD29.D*Q.eEnd;
aend=Q.T/M*(n'*Q.R(:,3,end)-Q.dEnd-tail)-p.g*n(3,:)';ix=find(isfinite(aend)&aend>1e-9);if isempty(ix),return;end
n=n(:,ix);aend=aend(ix);np=size(n,2);N=Q.N;
% Same fixed PW scalar and convex support maxima as cap36.
az=acos(max(-1,min(1,-n(3,:)')));th=deg2rad(p.cableDeg);lo0=cos(min(pi,az+th));hi0=cos(max(0,az-th));
ang=acos(max(-1,min(1,n'*Q.coneAxis)));rad=min(pi,max(0,Q.coneRadius));
lo=max(lo0,cos(min(pi,ang+rad)));hi=min(hi0,cos(max(0,ang-rad)));bad=lo>hi;
L0=repmat(lo0,1,N+1);H0=repmat(hi0,1,N+1);lo(bad)=L0(bad);hi(bad)=H0(bad);
o=sum(n.*(O.Q*n),1)';o0=sqrt(o);
% Exact arc minimum of projection on each hold, same as arcmin33.
pos=n'*(pg-O.p);v=n'*vg;
if j0<=N
 e=[0;0;1];cc=(n'*R*axis)*(axis'*e);aa=n'*R*e-cc;bb=n'*R*cross16(axis,e);
 z=min(cc+aa*cos(l)+bb*sin(l),cc+aa*cos(r)+bb*sin(r));t=mod(atan2(bb,aa)+pi-l,2*pi)+l;flag=t<=r;vmin=repmat(cc-hypot(aa,bb),1,N);z(flag)=min(z(flag),vmin(flag));
 a=Q.T/M*max(-1,z-Q.d(2:end))-p.g*n(3,:)';a=a(:,j0:N);ns=size(a,2);
 dv=[zeros(np,1),H*cumsum(a,2)];vv=v+dv(:,1:ns);pp=[pos,pos+cumsum(H*vv+.5*H^2*a,2)];
 pe=pp(:,end);ve=v+dv(:,end);pp=pp(:,1:ns);
 mn=min(pp,pp+H*vv+.5*H^2*a);flag=a>0;tr=zeros(size(a));tr(flag)=min(H,max(0,-vv(flag)./a(flag)));mn=min(mn,pp+tr.*vv+.5*a.*tr.^2);
else,pe=pos;ve=v;mn=zeros(np,0);end
reserve=inf(np,1);pen=.5*min(ve,0).^2./aend;
for i=1:3
 part=C.parts(i);rlo=part.base(1,1)+part.d*lo.^2;rhi=part.base(1,1)+part.d*hi.^2;
 if geo==1,ol=sqrt(rlo)+o0+p.clear;oh=sqrt(rhi)+o0+p.clear;
 else
  ss=o0./(o0+sqrt(part.base(1,1)+part.d*max(lo0.^2,hi0.^2)));sig=1+p.clear/(part.amin+O.amin);
  ol=sig*sqrt(((1-ss).*o+ss.*rlo)./(ss.*(1-ss)));oh=sig*sqrt(((1-ss).*o+ss.*rhi)./(ss.*(1-ss)));
 end
 cap=max((part.s-k)*lo+ol,(part.s-k)*hi+oh)+1e-6;
 b=pe-cap(:,end)-pen;if j0<=N,b=min(b,min(mn-cap(:,j0:N),[],2));end;reserve=min(reserve,b);
end
reserve(~isfinite(reserve))=-Inf;B(ix)=reserve;
end

function [a,b,c]=scoreQuadratic56(pg,vg,C,rr,ba,bf)
% Original 1.5 s score, exactly quadratic in certificate thrust T.
H=C.H;M=C.p.m+C.p.ml;tref=1.5;steps=min(size(ba,2),floor(tref/H));t=tref-H*steps;ez=[0;0;1];
p0=pg+tref*vg-.5*C.p.g*tref^2*ez;v0=vg-C.p.g*tref*ez;
vT=zeros(3,1);pT=zeros(3,1);if steps>0,vT=H*sum(ba(:,1:steps),2)/M;pT=H^2*ba(:,1:steps)*((steps-.5:-1:.5)')/M;end;pT=pT+t*vT+.5*t*t*bf/M;vT=vT+t*bf/M;
vr=rr(1:3,2);pr=rr(1:3,1)+C.p.m*C.p.L/M*ez+tref*vr;dp=p0-pr;dv=v0-vr;
a=pT'*pT+.2*(vT'*vT);b=2*(dp'*pT+.2*dv'*vT);c=dp'*dp+.2*(dv'*dv);
end

function auditScore56(C)
% Deterministic startup scalar-vs-quadratic audit including zero and long prefix.
for N=[0 1 2 26 60 75]
 for j=1:8
  pg=[sin(j);cos(j);3];vg=[cos(j);sin(j);.1*j];rr=zeros(4,7);rr(1:3,1)=pg+.2;rr(1:3,2)=vg+.1;
  ba=[sin(1:N);cos(1:N);ones(1,N)];ba=ba./sqrt(sum(ba.^2,1));bf=[.1;.2;sqrt(.95)];
  [a,b,c]=scoreQuadratic56(pg,vg,C,rr,ba,bf);
  for T=[0 C.p.Tmax/2 C.p.Tmax]
   Q=struct('N',N,'pa',T/(C.p.m+C.p.ml)*ba-C.p.g*[0;0;1],'at',T/(C.p.m+C.p.ml)*bf-C.p.g*[0;0;1]);v=scoreFromState55(pg,vg,C,Q,1,rr,Q.at);assert(abs(v-((a*T+b)*T+c))<=1e-9*(1+abs(v)),'REV056 quadratic score audit');
  end
 end
end
end
