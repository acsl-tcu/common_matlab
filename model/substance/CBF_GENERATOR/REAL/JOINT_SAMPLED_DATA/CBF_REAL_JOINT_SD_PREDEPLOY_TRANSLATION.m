function report=CBF_REAL_JOINT_SD_PREDEPLOY_TRANSLATION(logFile,massInterval,doMex)
% Counterfactual avoidance trial. Offline only. Current observations and
% current external reference jet only enter controller; no actual GUI writes.
if nargin<2||isempty(massInterval),massInterval=[.1;.2];end
if nargin<3||isempty(doMex),doMex=true;end
m=massInterval(:);assert(numel(m)==2&&all(isfinite(m)&m>0)&&m(1)<=m(2));
e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
folder=fileparts(mfilename('fullpath'));old=path;cleanup=onCleanup(@()path(old)); %#ok<NASGU>
root=folder;while ~isfolder(fullfile(root,'controller')),n=fileparts(root);assert(~strcmp(root,n),'Project root not found');root=n;end
refRoot=fullfile(root,'reference','WAYPOINT_REFERENCE');sens=fullfile(refRoot,'REFERENCE_OBSTACLE_AVOIDANCE');
addpath(folder,fullfile(folder,'GENERATED'),fullfile(root,'assets'),fullfile(root,'model','substance'), ...
 fullfile(root,'controller','HLC_CBF_CONTROLLER'),fullfile(root,'controller','HLC_CBF_CONTROLLER','CBF_REAL'), ...
 fullfile(folder,'..','..','COMMON'),fullfile(refRoot,'CBF_TRAJECTORY_CORRECTION','COMMON'),sens,fullfile(sens,'SIMULATED_SENSOR'),'-begin');
report=struct('build',[],'runs',{{}},'summary',table(),'entryTrials',table(),'errors',{{}},'errorBounds',e,'massInterval',m, ...
 'onlineApplied',false,'globalRobustCBFCertified',false,'wallClockCertified',false,'roundoffCertified',false,'deterministicEKFErrorCertified',false);
report.armLabels={'DIRECT ARM2 baseline','baseline plus directional hold / analytic thrust proposals','same plus fresh one-hold directional entry'};
 outdir=fullfile(folder,'CBF_PREDEPLOY_TRANSLATION_RESULTS');if ~isfolder(outdir),mkdir(outdir);end
backend=0;coef=false;files={'results.mat'};
try
 report.build=generate_CBF_REAL_JOINT_SAMPLED_DATA(logical(doMex),false,true);
 if report.build.mex.ready,verifyManifest(folder,'CBF_D1_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS');coef=true;end
 if report.build.batchMex.ready,verifyManifest(folder,'CBF_BATCH_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_BATCH_KERNEL');backend=2;end
catch ME,report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');coef=false;backend=0;end
try
 S=load(logFile,'log');L=S.log.Data;assert(isfield(S.log,'fExp')&&~S.log.fExp,'CBFAvoid:Simulation','Simulation log required.');
 R=L.agent(1).controller.result;A=L.agent(1).sensor.result;t=L.t(:);plant=L.agent(1).plant.result;
 [world,firstSeen]=fixtureWorld(A,t);report.fixtureParts=numel(world.parts);
 allFixtureO=CBF_REAL_JOINT_SD_FILTER('observed_scene',world); % audit ONLY, not controller
 starts=[11.2 27.175 28.45 29.1 30.0 91.2];nHolds=160;rows=struct([]);
 k0=sample(t,starts(1));z=entry(R,k0);C=z.cbf.candidateCertificate;F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('extended_bank',C,m,e);bank=F.bank;
 assert(~isempty(bank),'CBFAvoid:Bank','No conditional terminal family.');report.bankTrials=F.extendedTrials;
 G=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_bank',C,m,e);newBank=G.bank;report.directBankTrials=G.directTrials;oldBank=newBank;bank=newBank;
 report.directionalSelftest=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_selftest');
 report.warmupCalls=syntheticWarm(oldBank,C.C,C.C.p,backend,coef,2);
  report.directWarmup=warmDirect(newBank);
 report.directionalWarmup=warmDirectional(newBank);
 report.seedReplay=seedReplay(R,A,t,oldBank,newBank,coef);
 for start=starts
  k0=sample(t,start);z=entry(R,k0);ctx=z.cbf.candidateCertificate;C=ctx.C;C.offlineCoefficientMex=coef;
  assert(isequaln(C.p,bank{1}.p)&&C.H==bank{1}.H&&isequaln(C.parts,bank{1}.parts),'CBFAvoid:Model','Model differs from bank.');
  assert(isequal(L.phase(k0),L.phase(k0-1)),'CBFAvoid:Phase','Start crosses a phase boundary.');
  tr=entry(plant,k0-1);x0=true19(tr.state);sen=entry(A,k0);H=C.H;
  assert(abs(t(k0)-t(k0-1)-H)<1e-7,'CBFAvoid:Time','Truth time alignment failed.');
  scfg=ra_sim_sensor_config(sen.cbfSensorReport.radiusM);g=C.gain;pnom=ctx.physicalParameters(:);
  par=struct('dt',H,'F1',g{1},'F2',g{2},'F3',g{2},'F4',g{3});obj=HLC_SUSPENDED_LOAD_CBF_REAL([],par,0);
  geom=struct('fullCableEllipsoid',true,'droneRadius',C.p.rQ,'loadRadius',C.p.rL,'cableRadius',C.p.rC,'safetyMargin',C.p.clear);
  hcfg=struct('param',par,'cbfConfig',struct('trajectoryGeometryProvider','COMMON_JOINT_ZOH','jointZoh',struct('geometryOptions',geom)));agent=struct('parameter',struct('cableL',C.p.L));
  for mode=[1 4]
   for mass=unique(m(:).')
    scenarios=0;if ismember(start,[27.175 28.45]),scenarios=0:1;end
    for scenario=scenarios
    for arm=1:3
     bank=oldBank;if arm>1,bank=newBank;end
     x=x0;up=entry(R,k0-1);up=up.input(:);D=[];prior=[];known=firstSeen<=k0;scene=world;scene.parts=world.parts(known);
     [opts,st,blend]=CBF_TRAJ_MOTION_CORRECTION('init',agent,hcfg,H,scene,'','PROGRESS_RETURN');
     packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3),'returnEligible',false,'status','FIRST_FLIGHT_CYCLE');
     params=zeros(1,21);params([1 6 7 8 9 20 21])=pnom(1:7);params(20)=mass;
     X=nan(19,nHolds+1);X(:,1)=x;U=nan(4,nHolds);J=nan(28,nHolds);trace=nan(nHolds,27);rawHistory=nan(4,nHolds);witnessHistory=nan(4,nHolds);incumbentHistory=nan(4,nHolds);constraintAudit=cell(nHolds,1);states=cell(nHolds,1);entryRecords={};seedRecords={};baseJets=nan(28,nHolds);
     done=0;stop='COMPLETE';attempts=0;entryHolds=0;localHolds=0;newCount=0;guideAccepted=0;terminalCommits=0;pt=table();
     for j=1:nHolds
      tick=tic;ti=start+(j-1)*H;unusedMs=0;seedMs=0;selectMs=0;trajMs=0;isEntry=false;usedDirection=false;directionEvals=0;local=[];seed=[];sensorMs=NaN;hlcMs=NaN;
      try
       % World fixture is used ONLY in the simulated sensor. Controller sees
       % current + past observed parts; no future logged sensor snapshots.
       sc=tic;[now,~]=ra_sim_sensor_detect(world,x(8:10)-C.p.L*x(14:16),scfg);
       beforeKnown=known;for k=1:numel(now.parts),known=known|matches(world.parts,now.parts(k));end
       added=known&~beforeKnown;newCount=newCount+nnz(added);scene.parts=world.parts(known);
       O=CBF_REAL_JOINT_SD_FILTER('observed_scene',scene);geo=repmat(ctx.geometry,1,numel(O));parts=guideParts(scene.parts);sensorMs=1000*toc(sc);
       xhat=boundedPerturb(bank{1},x,j);
       if scenario==0
        ref=entry(R,k0+j-1);assert(abs(t(k0+j-1)-ti)<1e-7,'CBFAvoid:Reference','Missing reference timestamp.');
        before=ref.xd(:);
       else
        before=analyticJet(x0,entry(R,k0),ti-start);
       end
       baseJets(:,j)=before;hc=tic;[raw,xd]=nominalHLC(obj,xhat,before,pnom,par);hlcMs=1000*toc(hc);J(:,j)=xd;issuedRaw=raw;rawHistory(:,j)=raw;
       % Existing local certificate preferred. No prediction backup.
       if ~isempty(D)&&any(added)
        newScene=world;newScene.parts=world.parts(added);new=CBF_REAL_JOINT_SD_FILTER('observed_scene',newScene);
        ck=tic;ad=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',D,xhat,prior,new,ctx.geometry);seedMs=seedMs+1000*toc(ck);
        if ad.accepted,D=ad.design;prior=ad.prior;else,D=[];prior=[];end
       end
       ranker=makeRanker(bank{1},xhat,raw,up,mode,xd,C);
       if isempty(D)
        ck=tic;
        if arm==3
          seed=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_seed',bank,xhat,O,ctx.geometry,raw,up,ranker);
         else
          seed=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_seed',bank,xhat,O,ctx.geometry,raw,up,ranker,false);
         end
        seedMs=seedMs+1000*toc(ck);
        if isfield(seed,'evaluations')
         attempts=attempts+seed.evaluations;
         seedRecords{end+1}=struct('time',ti,'reason',seed.reason,'families',seed.families,'planeAttempts',seed.planeAttempts,'evaluations',seed.evaluations);
         if ~isempty(seed.rowAudit)
          T=array2table(seed.rowAudit,'VariableNames',{'slot','holdRow','angularRatio','memberMargin','holdMargin','successorMargin','angularSlack','successorRow'});
          T.start=repmat(start,height(T),1);T.method=repmat(mode,height(T),1);T.mass=repmat(mass,height(T),1);T.time=repmat(ti,height(T),1);T.arm=repmat(arm,height(T),1);T.scenario=repmat(scenario,height(T),1);pt=[pt;T];
         end
        end
        if seed.accepted
         D=seed.design;prior=seed.prior;
         if arm>1&&seed.entry,isEntry=true;end
        end
       end
       if ~isempty(D)&&~isEntry
        ck=tic;local=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('select_return',D,xhat,prior,raw,up,ranker,bank,O,geo,[],backend);selectMs=1000*toc(ck);
        if ~local.safe,D=[];prior=[];local=[];end
       end
       if ~isempty(local)
        % Retained LOCALJET ARM3: lazy candidate generation, reset on
        % ordinary rejection, old state on exceptions, no new jet law.
        if ~isequal(local.result.candidateInput,raw(:))
         ck=tic;oldSt=st;
         try
          evt=CBF_TRAJ_PHYSICAL_EVENT(packet);ev=struct('active',evt.active,'returnGate',evt.returnGate,'same204',false);
          [trial,proposal]=CBF_TRAJ_MOTION_CORRECTION('step',st,ev,xhat(8:10),xhat(11:13),xhat(8:10)-C.p.L*xhat(14:16),before,parts,blend,opts);
          checkJetShape(before,proposal,H,true);
          if ~isequaln(proposal,before)
           [guideInput,proposal]=nominalHLC(obj,xhat,proposal(:),pnom,par);checkJetShape(xd,proposal,H,false);
           local=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('append_return_guide',local,xhat,raw,ranker,guideInput,backend);
           if local.guideAccepted,st=trial;J(:,j)=proposal;issuedRaw=guideInput;guideAccepted=guideAccepted+1;else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
          else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
         catch ME
          if startsWith(ME.identifier,'CBFBatch:'),rethrow(ME);end
          st=oldSt;states{j}=getReport(ME,'extended','hyperlinks','off');
         end
         trajMs=1000*toc(ck);
        else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
        incumbentHistory(:,j)=local.result.candidateInput;
         if arm>1
          ck=tic;dr=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_improve',local,xhat,raw,ranker);
          local=dr.selection;usedDirection=dr.used;directionEvals=dr.evaluations;selectMs=selectMs+1000*toc(ck);
         end
         D=local.design;prior=local.prior;u=local.result.candidateInput;
         if usedDirection
          V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_gate',D,xhat,prior,u,false);
         else
          V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,xhat,prior,u);
         end
        assert(isequaln(V,local.result)&&V.conditionalCandidateSafe,'CBFAvoid:Gate','Local gate mismatch.');
        assert(min(truthSlack(D,x,prior))>=-1e-9,'CBFAvoid:Truth','Initial local tube violated.');
        auditD=D;hold=min(V.holdRows);terminal=min(V.successorRows);ang=D.radius-V.candidateAngleEndpointUpper;
       elseif isEntry
        % Direct Pre(K) entry is one hold, not a multi-step backup plan.
        u=seed.result.candidateInput;ck=tic;
        V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_gate',D,xhat,[],u,true);usedDirection=true;
        selectMs=selectMs+1000*toc(ck);
        assert(isequaln(V,seed.result)&&V.conditionalCandidateSafe,'CBFDirect:Gate','Direct entry gate mismatch.');
        auditD=D;hold=min(V.holdRows);terminal=min(V.successorRows);ang=D.radius-V.candidateAngleEndpointUpper;
        st=CBF_TRAJ_MOTION_CORRECTION('reset');
        entryRecords{end+1}=struct('time',ti,'result',V,'planes',D.planes,'prior',prior);
       else
        stop='NO_CERTIFIED_INPUT';
        if ~isempty(seed),stop=seed.reason;end
        trace(j,1:5)=[ti,seedMs,selectMs,trajMs,unusedMs];trace(j,6)=1000*toc(tick);trace(j,16:17)=[sensorMs,hlcMs];break;
       end
       ja=assertLocalJet(before,J(:,j),H,false);U(:,j)=u;elapsed=1000*toc(tick);
        witnessHistory(:,j)=V.witness;
        [~,holdRow]=min(V.holdRows);[~,nextRow]=min(V.successorRows);
        if isEntry
         VR=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_gate',D,xhat,[],raw,true);
        else
         VR=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,xhat,prior,raw);
        end
        constraintAudit{j}=struct('planes',D.planes,'schedules',D.schedules,'witnessAcceleration',D.acceleration, ...
         'rawHold',VR.holdRows,'rawNext',VR.successorRows,'rawAngleSlack',D.radius-VR.candidateAngleEndpointUpper, ...
         'rawBox',VR.candidateInputBox,'acceptedHold',V.holdRows,'acceptedNext',V.successorRows, ...
         'selectedThrust',u(1),'rawThrust',raw(1),'proofThrust',D.proofThrust);
       assert(min(measurementSlack(D,x,xhat))>=-1e-10,'CBFDirect:Measurement','Synthetic error exceeds assumed bounds.');
       [~,Z]=ode45(@(~,y)with_load_model_euler_for_HL(y,u,params),linspace(0,H,17),state24(x,C.p.L),odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',H/8));
       phy=Inf;fixture=Inf;fixtureOld=Inf;
       for ii=1:size(Z,1)
        xs=state19(Z(ii,:).');phy=min(phy,physicalSlack(auditD,xs));
        [fg,fo]=fixtureGap(auditD,xs,allFixtureO);fixture=min(fixture,fg);fixtureOld=min(fixtureOld,fo);
       end
       xn=state19(Z(end,:).');
       post=min(truthSlack(D,xn,V.nextInfo));
       trace(j,:)=[ti,seedMs,selectMs,trajMs,unusedMs,elapsed,hold,terminal,ang,phy,post,norm(xn(8:10)-localPosition(before,H)),norm(xn(8:10)-localPosition(J(:,j),H)),double(isEntry),ja.maxInteriorRelativeError,sensorMs,hlcMs,fixture,fixtureOld,double(usedDirection),directionEvals,D.proofThrust,holdRow,nextRow,raw(1),u(1),incumbentHistory(1,j)];
       if post<-1e-9||phy<-1e-9,stop='NUMERICAL_TRUTH_AUDIT_FAILED';break;end
       % Actual simulated application finished: only now advance metadata.
       if isEntry,entryHolds=entryHolds+1;terminalCommits=terminalCommits+1;else,localHolds=localHolds+1;end
       prior=V.nextInfo;
       lo=[C.p.Tmin;-C.p.tauMax(:)];hi=[C.p.Tmax;C.p.tauMax(:)];bounded=min(hi,max(lo,issuedRaw));
       packet=struct('valid',true,'nominal',[bounded zeros(4,2)],'applied',[u zeros(4,2)],'returnEligible',isequal(u,issuedRaw)&&all(issuedRaw>=lo&issuedRaw<=hi),'status','CERTIFIED_PREVIOUS_ZOH');
       x=xn;up=u;X(:,j+1)=x;done=j;
      catch ME
       stop=['ERROR:' ME.identifier];states{j}=getReport(ME,'extended','hyperlinks','off');trace(j,1:5)=[ti,seedMs,selectMs,trajMs,unusedMs];trace(j,6)=1000*toc(tick);trace(j,16:17)=[sensorMs,hlcMs];break;
      end
     end
     core=sum(trace(:,2:5),2);baseFinal=NaN;progress=NaN;
     if done>0,baseFinal=norm(x(8:10)-localPosition(baseJets(:,done),H));goalDelta=localPosition(baseJets(:,done),H)-baseJets(1:3,1);if norm(goalDelta(1:2))>1e-8,progress=(x(8:9)-x0(8:9))'*goalDelta(1:2)/norm(goalDelta(1:2));end;end
     rows=[rows;struct('start',start,'method',mode,'mass',mass,'arm',arm,'scenario',scenario,'holds',done,'expected',nHolds,'stop',stop,'entryEvaluations',attempts,'entryHolds',entryHolds,'localHolds',localHolds,'entryCommits',terminalCommits,'newParts',newCount,'guideAccepted',guideAccepted, ...
      'maxReferenceError',max(trace(:,12),[],'omitnan'),'finalSpeed',norm(x(11:13)),'maxVerticalSpeed',max(abs(X(13,:)),[],'omitnan'),'displacement',norm(x(8:10)-x0(8:10)),'minPhysical',min(trace(:,10),[],'omitnan'),'minFixtureGap',min(trace(:,18),[],'omitnan'),'fixtureUnresolvedHolds',nnz(trace(:,18)<0),'minTruth',min(trace(:,11),[],'omitnan'),'medianMs',median(trace(:,6),'omitnan'),'maxMs',max(trace(:,6),[],'omitnan'),'over25',nnz(trace(:,6)>25),'unusedMaxMs',max(trace(:,5),[],'omitnan'),'maxCoreMs',max(core,[],'omitnan'),'coreOver25',nnz(core>25),'finalReferenceError',baseFinal,'horizontalProgress',progress,'horizontalDisplacement',norm(x(8:9)-x0(8:9)),'directionalHolds',nnz(trace(:,20)==1),'directionalEvals',sum(trace(:,21),'omitnan'),'minLegacyFixtureGap',min(trace(:,19),[],'omitnan'))]; %#ok<AGROW>
     report.runs{end+1}=struct('start',start,'mode',mode,'mass',mass,'arm',arm,'scenario',scenario,'trace',trace,'state',X,'input',U,'issuedJet',J,'baseJet',baseJets,'nominalInput',rawHistory,'witnessInput',witnessHistory,'incumbentInput',incumbentHistory,'constraintAudit',{constraintAudit},'entryCertificates',{entryRecords},'seedRecords',{seedRecords},'errors',{states},'stop',stop); %#ok<AGROW>
     if ~isempty(pt),report.entryTrials=[report.entryTrials;pt];end
     fprintf('[TRANSLATION] %.3f mode=%d mass=%.3f arm=%d holds=%d/%d entry=%d %s\n',start,mode,mass,arm,done,nHolds,entryHolds,stop);
    end
    end
   end
  end
  report.summary=struct2table(rows);save(fullfile(outdir,'results.mat'),'report','-v7.3');
 end
 report.timingScope='Sensor, nominal HLC, seed, selection, trajectory correction and final gate; excludes truth/constraint audit and ODE integration; not WCET';
 report.traceColumns={'time','seedMs','selectMs','trajectoryMs','unusedMs','totalMs','hold','terminalReserve','terminalAngularSlack','physicalSample','trueTube','baseEndpointError','issuedEndpointError','directEntry','jetRelativeError','sensorMs','nominalHlcMs','fixtureSampleGap','legacyFixtureGap','directionalUsed','directionalEvals','proofThrust','holdRow','nextRow','rawThrust','appliedThrust','incumbentThrust'};
catch ME,report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});end
if ~isempty(report.summary),writetable(report.summary,fullfile(outdir,'closed_loop.csv'));files{end+1}='closed_loop.csv';end
if isfield(report,'seedReplay')&&~isempty(report.seedReplay),writetable(report.seedReplay,fullfile(outdir,'seed_replay.csv'));files{end+1}='seed_replay.csv';end
if ~isempty(report.entryTrials),writetable(report.entryTrials,fullfile(outdir,'entry_trials.csv'));files{end+1}='entry_trials.csv';end
if ~isempty(report.runs)&&isfield(report,'traceColumns')
 TT=table();
 for k=1:numel(report.runs)
  r=report.runs{k};v=r.trace(isfinite(r.trace(:,1)),:);T=array2table(v,'VariableNames',report.traceColumns);
  T.start=repmat(r.start,height(T),1);T.method=repmat(r.mode,height(T),1);T.mass=repmat(r.mass,height(T),1);T.arm=repmat(r.arm,height(T),1);T.scenario=repmat(r.scenario,height(T),1);TT=[TT;T];
 end
 writetable(TT,fullfile(outdir,'cycle_trace.csv'));files{end+1}='cycle_trace.csv';
end
save(fullfile(outdir,'results.mat'),'report','-v7.3');tmp=[tempname(folder) '.zip'];zip(tmp,files,outdir);dst=fullfile(folder,'CBF_PREDEPLOY_TRANSLATION_RESULTS.zip');movefile(tmp,dst,'f');fprintf('[PREDEPLOY TRANSLATION] %s\n',dst);
end

function [world,seen]=fixtureWorld(A,t)
% Reconstruct static TEST environment from recorded observed parts. Does
% not reconstruct unobserved obstacles. Only simulated sensor gets it.
world=[];seen=[];
for k=1:min(numel(A),numel(t))
 if k>1&&t(k)<=t(k-1),continue;end
 a=entry(A,k);if ~isstruct(a)||~isfield(a,'cbfObservedWorld')||isempty(a.cbfObservedWorld),continue;end
 w=a.cbfObservedWorld;if ~isstruct(w)||~isfield(w,'parts'),continue;end
 if isfield(w,'dynamicIndices'),assert(isempty(w.dynamicIndices),'CBFAvoid:Dynamic','Static fixture only.');end
 if isempty(world),world=w;world.parts=w.parts([]);world.objects=struct([]);world.meta=struct([]);world.dynamicIndices=[];end
 for j=1:numel(w.parts)
  p=w.parts(j);if ~any(matches(world.parts,p)),world.parts(end+1)=p;seen(end+1)=k;end %#ok<AGROW>
 end
end
assert(~isempty(world),'CBFAvoid:World','No observed scene in log.');
end
function b=matches(parts,p)
b=false(1,numel(parts));for j=1:numel(parts),q=parts(j);b(j)=strcmp(q.obstacleName,p.obstacleName)&&strcmp(q.kind,p.kind)&&isequaln(q.center,p.center)&&isequaln(q.params,p.params)&&isequaln(q.R,p.R);end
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
function s=truthSlack(D,x,prior)
N=reshape([D.planes.n],3,[]);q=x(14:16);qd=cross(x(17:19),q);Q=x(1:4);r=D.referenceQuaternion;v=r(1)*Q(2:4)-Q(1)*r(2:4)-cross(r(2:4),Q(2:4));if dot(r,Q)<0,v=-v;end
h=D.Rref'*q;dh=D.Rref'*qd;ang=D.radius-norm(D.U*[2*v;x(5:7);h(1:2);dh(1:2)]);
s=[ang;N'*(x(8:10)-D.referenceOffset*q)-prior.lowerPosition;N'*(x(11:13)-D.referenceOffset*qd)-prior.lowerVelocity];
if h(3)>=0,s(1)=-Inf;end
end
function [s,geo]=physicalSlack(D,x)
Q=x(1:4);b=[2*(Q(2)*Q(4)+Q(1)*Q(3));2*(Q(3)*Q(4)-Q(1)*Q(2));1-2*(Q(2)^2+Q(3)^2)];q=x(14:16);z=x(8:10)-D.referenceOffset*q;
h=zeros(numel(D.planes),1);for k=1:numel(h),P=D.planes(k);a=P.n'*q;h(k)=P.n'*z-P.offset-P.s*a-P.factor*sqrt(P.base+P.d*a*a);end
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

function q=assertLocalJet(base,issued,H,strictYaw)
% Derivative-major 4-by-7 jet: rows XYZ/yaw, columns derivative orders 0:6.
% The original guide changes only XYZ position and velocity. Represent
% exactly that local jet by a degree <=6 polynomial in physical time.
% This proves local smoothness of the representative, NOT inter-tick
% continuity or continuous application of HLC between ZOH samples.
checkJetShape(base,issued,H,strictYaw);J=reshape(issued,4,7);
% HLC may choose an equivalent yaw branch (constant offset); its existing
% convention is preserved. Audit all other yaw derivatives exactly.
C=J./factorial(0:6);err0=0;err=0;
for k=0:6
 c=C;for j=1:k,c=c(:,2:end).*(1:size(c,2)-1);end
 err0=max(err0,max(abs(c(:,1)-J(:,k+1))));
 for t=H*[0 .25 .5 .75 1]
  a=c(:,end);for j=size(c,2)-1:-1:1,a=a*t+c(:,j);end
  b=J(:,k+1:end)*(t.^(0:6-k)./factorial(0:6-k)).';
  assert(all(isfinite(a))&&all(isfinite(b)),'CBFLocalJet:NonfinitePolynomial','Local polynomial evaluation is not finite.');
  scale=max(1,sum(abs(J(:,k+1:end)).*(abs(t).^(0:6-k)./factorial(0:6-k)),2));
  err=max(err,max(abs(a-b)./scale));
 end
end
assert(err<=128*eps,'CBFLocalJet:DerivativeIdentity','Local polynomial derivative evaluations disagree.');
q=struct('maxInitialError',err0,'maxInteriorRelativeError',err,'highOrdersExact',true);
end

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


function count=syntheticWarm(bank,C,p,backend,coef,arm)
if nargin<6,arm=1;end
count=0;if isempty(bank),return;end
C=struct('p',C.p,'gain',{C.gain},'residualInterpolation',C.residualInterpolation,'offlineCoefficientMex',coef);
for mode=[1 4]
 for dz=[0 .25 -.25]
  x=[1;0;0;0;zeros(3,1);0;0;4;0;0;dz;0;0;-1;zeros(3,1)];
  xd=zeros(4,7);xd(3,1)=4;xd(1,2)=.1;
  for n=0:2
   parts=repmat(struct('kind','sphere','center',[0;0;1],'params',struct('radius',.2),'obstacleName','synthetic'),n,1);
   for j=1:n,parts(j).center=[.3*(-1)^j;0;1-.2*j];parts(j).obstacleName=sprintf('synthetic%d',j);end
   world=struct('parts',parts,'dynamicIndices',[],'ground',struct('kind','halfspace','normal',[0;0;1],'point',[0;0;0]));
   O=CBF_REAL_JOINT_SD_FILTER('observed_scene',world);
   F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',bank,x,O,1);
   if n>0
    G=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',bank,x,struct([]),1);
    if G.accepted
     CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',G.design,x,G.prior,O,1);
     if arm==3,CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('extended_admit',G.design,x,G.prior,O,1,true);end
    end
   end
   if ~F.accepted,continue;end
   up=[F.design.proofThrust;zeros(3,1)];
   for raw=[up,[p.Tmin;zeros(3,1)],[p.Tmax+.1;.01;0;0]]
    P=struct('D',F.design,'x',x,'prior',F.prior,'raw',raw,'up',up,'xd',xd(:),'C',C,'method',mode,'objects',O,'geo',ones(1,n));
    S=select(P,bank,backend);count=count+double(S.safe);
   end
  end
 end
end
end


function S=select(P,bank,backend)
rankX=P.x;if isfield(P,'rankX'),rankX=P.rankX;end
ranker=makeRanker(P.D,rankX,P.raw,P.up,P.method,P.xd,P.C);
S=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('select_return',P.D,P.x,P.prior,P.raw,P.up,ranker,bank,P.objects,P.geo,[],backend);
end


function q=analyticJet(x,ref,s)
% Fresh independent analytic target, no future log reference.
% Starts at current load position, uses a forward heading and smooth
% transverse/vertical components. Full derivative-major jet (orders 0:6).
old=reshape(ref.xd,4,7);dir=old(1:2,2);
if norm(dir)<1e-6,dir=[1;0];end
dir=dir/norm(dir);crossDir=[-dir(2);dir(1)];J=zeros(4,7);
J(1:3,1)=x(8:10);J(1:2,1)=J(1:2,1)+.5*s*dir;J(1:2,2)=.5*dir;
f=1.1;
for k=0:6
 J(1:2,k+1)=J(1:2,k+1)+.12*f^k*sin(f*s+k*pi/2)*crossDir;
 J(3,k+1)=J(3,k+1)+.08*f^k*sin(f*s+k*pi/2);
end
J(4,1)=old(4,1);q=J(:);
end

function count=warmDirect(bank)
% Warm the actual fresh-plane + one-hold gate, without real flight data.
count=0;ranker=@(U,clipped,lo,hi)sum(((U-clipped)./((hi-lo)/2)).^2,1);
for v=[0 .25 -.25]
 x=[1;0;0;0;zeros(3,1);0;0;4;0;0;v;0;0;-1;zeros(3,1)];
 for d=[.3 1 3]
  O=struct('p',[d;0;4],'Q',.2^2*eye(3),'amin',.2);
  raw=[bank{1}.proofThrust;0;0;0];
  F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_seed',bank,x,O,1,raw,raw,ranker,false);
  if F.accepted&&~F.entry
   CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_gate',F.design,x,raw);
  end
  count=count+1;
 end
end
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
  n1=d/norm(d);w=O(i).Q\d;n2=w/norm(w);N=[n1,n2];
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

function T=seedReplay(R,A,t,oldBank,newBank,coef)
% Fresh-seed timing only on previously problematic intervals and controls.
% No chain claims or actual application. All timestamps are test selection,
% never part of the controller's algorithm.
ix=find((t>=11.2-1e-8&t<=13.625+1e-8)|(t>=29.1-1e-8&t<=30.75+1e-8)|(t>=91.2-1e-8&t<=93.625+1e-8));
ix=unique([ix(:);find(abs(t-27.175)<1e-8);find(abs(t-28.45)<1e-8)]);
rows=struct([]);
for k=reshape(ix,1,[])
 z=entry(R,k);sen=entry(A,k);ctx=z.cbf.candidateCertificate;
 C=ctx.C;C.offlineCoefficientMex=coef;raw=z.cbf.nominalRaw(:);up=entry(R,k-1);up=up.input(:);
 x=z.cbf.certificateState19(:);O=CBF_REAL_JOINT_SD_FILTER('observed_scene',sen.cbfObservedWorld);
 for arm=1:3
  bank=oldBank;if arm>1,bank=newBank;end
  ranker=makeRanker(bank{1},x,raw,up,4,z.xd(:),C);
  tm=tic;accepted=false;entryHold=false;why='UNSET';evals=0;
  try
   if arm==3
     S=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_seed',bank,x,O,ctx.geometry,raw,up,ranker);
    else
     S=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_seed',bank,x,O,ctx.geometry,raw,up,ranker,false);
    end
    entryHold=S.entry;evals=S.evaluations;
   accepted=S.accepted;why=S.reason;
  catch ME
   why=['ERROR:' ME.identifier];
  end
  ms=1000*toc(tm);
  rows=[rows;struct('time',t(k),'arm',arm,'accepted',accepted,'directEntry',entryHold,'evaluations',evals,'reason',why,'ms',ms)]; %#ok<AGROW>
 end
end
T=struct2table(rows);
end

function count=warmDirectional(bank)
% Synthetic only; exercise the new formulas before any recorded state.
count=0;ranker=@(U,r,lo,hi)sum(((U-r)./((hi-lo)/2)).^2,1);
for v=[-.2,0,.2]
 x=[1;0;0;0;zeros(3,1);0;0;4;0;0;v;0;0;-1;zeros(3,1)];
 raw=[.5*bank{1}.proofThrust;0;0;0];up=[bank{1}.proofThrust;0;0;0];
 for d=[.3,1]
  O=struct('p',[d;0;4],'Q',.2^2*eye(3),'amin',.2);
  F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_seed',bank,x,O,1,raw,up,ranker);
  if F.accepted&&~F.entry
   S=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('select_return',F.design,x,F.prior,raw,up,ranker,bank,O,1,[],0);
   CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('directional_improve',S,x,raw,ranker);
  end
  count=count+1;
 end
end
end
