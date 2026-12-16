function report=CBF_REAL_JOINT_SD_PREDEPLOY_PHYSICAL_HOCBF(logFile,massInterval,doMex,duration,include5m)
% Baseline versus physical sampled-data HOCBF: common and direct coordinates.
% Offline flight-phase simulation, not GUI or EKF execution.
if nargin<2||isempty(massInterval),massInterval=[.1;.2];end
if nargin<3||isempty(doMex),doMex=true;end
if nargin<4||isempty(duration),duration=64;end
if nargin<5||isempty(include5m),include5m=false;end
validateattributes(include5m,{'logical','numeric'},{'scalar'});
validateattributes(duration,{'numeric'},{'scalar','finite','positive'});
m=massInterval(:);assert(numel(m)==2&&all(isfinite(m)&m>0)&&m(1)<=m(2));
e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
folder=fileparts(mfilename('fullpath'));old=path;cleanup=onCleanup(@()path(old)); %#ok<NASGU>
root=folder;while ~isfolder(fullfile(root,'controller')),n=fileparts(root);assert(~strcmp(root,n),'Project root not found');root=n;end
refRoot=fullfile(root,'reference','WAYPOINT_REFERENCE');sens=fullfile(refRoot,'REFERENCE_OBSTACLE_AVOIDANCE');
addpath(folder,fullfile(folder,'GENERATED'),fullfile(root,'assets'),fullfile(root,'model','substance'), ...
 fullfile(root,'controller','HLC_CBF_CONTROLLER'),fullfile(root,'controller','HLC_CBF_CONTROLLER','CBF_REAL'), ...
 fullfile(folder,'..','..','COMMON'),fullfile(refRoot,'CBF_TRAJECTORY_CORRECTION','COMMON'),sens,fullfile(sens,'SIMULATED_SENSOR'),fullfile(refRoot,'routes'),refRoot,'-begin');
addpath(genpath(fullfile(root,'TRIGGER_LIGHT','TESTS','REFERENCE_DRONE_OBSTACLES','DRONE_OBSTACLES')),'-begin');
report=struct('build',[],'runs',{{}},'summary',table(),'entryTrials',table(),'errors',{{}},'errorBounds',e,'massInterval',m, ...
 'onlineApplied',false,'globalRobustCBFCertified',false,'wallClockCertified',false,'roundoffCertified',false,'deterministicEKFErrorCertified',false);
 report.traceColumns={'time','seedMs','selectMs','trajectoryMs','sensorMs','totalMs','hold','terminalOrHOCBF','terminalOrPhysicalAngularSlack','physicalSample','trueTube','baseEndpointError','issuedEndpointError','cbfModifiedClipped','jetRelativeError','nominalHlcMs','observedParts','everDetected','sceneChanged','rawInputDifference','rawSaturated','fixtureEndpointGap','altitudeError','jetChanged','clippedBaseSafeInSelectedFamily','clippedBaseAngularSlack','clippedBaseHoldSlack','clippedBaseNextSlack','legacyChartAttemptedUnused','legacyChartAcceptedUnused','subsetRetained','coordinateMode','batchParity'};
outdir=fullfile(folder,'CBF_PREDEPLOY_PHYSICAL_HOCBF_RESULTS');if ~isfolder(outdir),mkdir(outdir);end
backend=0;coef=false;files={'results.mat'};
try
 report.build=generate_CBF_REAL_JOINT_SAMPLED_DATA(logical(doMex),false,true);
 if report.build.mex.ready,verifyManifest(folder,'CBF_D1_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS');coef=true;end
 if report.build.batchMex.ready,verifyManifest(folder,'CBF_BATCH_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_BATCH_KERNEL');backend=2;end
catch ME,report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');coef=false;backend=0;end
try
 S=load(logFile,'log');L=S.log.Data;assert(isfield(S.log,'fExp')&&~S.log.fExp,'CBFCausal:Simulation','Simulation log required.');
 R=L.agent(1).controller.result;t=L.t(:);plant=L.agent(1).plant.result;
 % Use only one initial flight-phase state and physical parameters, never future logged reference/observation.
 start=9.625;k0=sample(t,start);rr=entry(R,k0);ctx=rr.cbf.candidateCertificate;C=ctx.C;C.offlineCoefficientMex=coef;H=C.H;
 assert(isequal(L.phase(k0),L.phase(k0-1))&&abs(t(k0)-t(k0-1)-H)<1e-7,'CBFCausal:Time','Initial truth alignment failed.');
 tr=entry(plant,k0-1);x0=true19(tr.state);prev=entry(R,k0-1);u0=prev.input(:);
 G=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_bank',ctx,m,e);bank=G.bank;assert(~isempty(bank),'CBFCausal:Bank','No conditional family.');
 baseBank=bank;
 report.bankCounts=numel(baseBank);report.bankTrials=G.directTrials;report.robustSource=which('CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL');report.initialState=x0;report.initialTime=start;
 route=gen_wp_straight('speed',.5);
 assert(route.order==6,'CBFCausal:Route','Sixth-order original generator required.');
 report.routePoints=route.pointsXYZ;report.duration=duration;report.scope='ARM1 prior fixed-chart local recursive certificate; ARM2/3 physical HOCBF common/direct coordinates. Physical arms conditional on every hold feasible; no recursive feasibility proof. Current observed static scene only. Synthetic errors; not GUI/EKF.';report.physicalGains=[2 2];report.physicalRowOrder='body angle, cable angle, three ground part rows, three rows per current observed obstacle in observed_scene order';report.physicalRecursiveFeasibilityCertified=false;report.traceSemantics='Column 8 ARM1 terminal reserve, ARM2/3 minimum HOCBF differential bound. Column 9 ARM1 terminal angle margin, ARM2/3 physical angular hold margin. Column 11 NaN for physical arms. Column 26 ARM1 terminal angular, ARM2/3 physical angular hold margin. Column 28 ARM1 terminal reserve, ARM2/3 HOCBF differential bound.';
 fullWorld=DRONE_OBSTACLES('scene_cylinders_high_side','single_ellipsoid','ground_z0');
 farWorld=DRONE_OBSTACLES('CBF_CAUSAL_TEST_FAR_SCENE','single_ellipsoid','ground_z0');
 emptyWorld=struct('parts',fullWorld.parts([]),'objects',struct([]),'meta',struct([]),'ground',fullWorld.ground,'approximation',fullWorld.approximation,'dynamicIndices',[],'staticIndices',[]);
 assert(numel(fullWorld.parts)==8&&isempty(fullWorld.dynamicIndices),'CBFCausal:World','Original static scene must contain eight parts.');
 report.fixtureParts=[0 0 numel(fullWorld.parts) numel(fullWorld.parts) numel(farWorld.parts)];
 report.warmupCalls=syntheticWarm(bank,C,C.p,backend,coef,2);report.directWarmup=warmDirect(bank);report.physicalWarmup=warmPhysical(bank{1});
 g=C.gain;pnom=ctx.physicalParameters(:);par=struct('dt',H,'F1',g{1},'F2',g{2},'F3',g{2},'F4',g{3});obj=HLC_SUSPENDED_LOAD_CBF_REAL([],par,0);
 geom=struct('fullCableEllipsoid',true,'droneRadius',C.p.rQ,'loadRadius',C.p.rL,'cableRadius',C.p.rC,'safetyMargin',C.p.clear);

 hcfg=struct('param',par,'cbfConfig',struct('trajectoryGeometryProvider','COMMON_JOINT_ZOH','jointZoh',struct('geometryOptions',geom)));agent=struct('parameter',struct('cableL',C.p.L));
 nHolds=round(duration/H);assert(nHolds>=1&&abs(nHolds*H-duration)<1e-8,'CBFCausal:Duration','Duration must be an integer multiple of H.');rows=struct([]);
 lo=[C.p.Tmin;-C.p.tauMax(:)];hi=[C.p.Tmax;C.p.tauMax(:)];
 for mode=[1 4]
  for mass=unique(m(:).')
   for arm=1:3
    bank=baseBank;
    controlTrace=[];controlInput=[];controlJet=[];
    scenarios=[0 1 3 4];if include5m,scenarios=0:4;end
    scenarios=scenarios(scenarios>=double(arm>1));
    for scenario=scenarios
    % 0 nominal-only diagnostic (no CBF), 1 base CBF no obstacles,
    % 2/3 original scene 5/10m, 4 far scene 10m.
    if scenario<=1,world=emptyWorld;radius=5;
    elseif scenario==2,world=fullWorld;radius=5;
    elseif scenario==3,world=fullWorld;radius=10;
    else,world=farWorld;radius=10;end
    scfg=ra_sim_sensor_config(radius);allFixtureO=CBF_REAL_JOINT_SD_FILTER('observed_scene',world); % audit only
    x=x0;up=u0;D=[];prior=[];lastO=[];everSeen=false;firstSeen=NaN;firstModify=NaN;firstGuide=NaN;
    [scene,~]=ra_sim_sensor_detect(world,x(8:10)-C.p.L*x(14:16),scfg);
    if scenario==4,assert(isempty(scene.parts),'CBFCausal:Far','Far test must begin outside sensor range.');end
    [opts,st,blend]=CBF_TRAJ_MOTION_CORRECTION('init',agent,hcfg,H,scene,'','PROGRESS_RETURN');
    packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3),'returnEligible',false,'status','FIRST_FLIGHT_CYCLE');
    params=zeros(1,21);params([1 6 7 8 9 20 21])=pnom(1:7);params(20)=mass;
    X=nan(19,nHolds+1);X(:,1)=x;U=nan(4,nHolds);Raw=U;J=nan(28,nHolds);baseJets=J;
    trace=nan(nHolds,33);chartAttempts=0;chartAccepted=0;retentions=0;failure=[];previousHadObs=false;errors=cell(nHolds,1);seenNames=cell(nHolds,1);done=0;stop='COMPLETE';guideAccepted=0;physicalDiagnostics=cell(nHolds,1);
    for j=1:nHolds
     tick=tic;ti=start+(j-1)*H;seedMs=0;selectMs=0;trajMs=0;hlcMs=NaN;sensorMs=NaN;O=[];seed=[];local=[];
     try
      sc=tic;[scene,~]=ra_sim_sensor_detect(world,x(8:10)-C.p.L*x(14:16),scfg);
      O=CBF_REAL_JOINT_SD_FILTER('observed_scene',scene);geo=repmat(ctx.geometry,1,numel(O));parts=guideParts(scene.parts);
      names={scene.parts.obstacleName};seenNames{j}=names;changed=~isequaln(lastO,O);
      oldO=lastO;lastO=O;retained=false;chartTry=false;chartOK=false;
      if ~isempty(O)&&~everSeen,firstSeen=ti;everSeen=true;end
      sensorMs=1000*toc(sc);
      xhat=boundedPerturb(bank{1},x,j);
      before=route.evaluate(ti-9.6);before(3)=before(3)-C.p.L;before=before(:);baseJets(:,j)=before;
      hc=tic;[raw,xd]=nominalHLC(obj,xhat,before,pnom,par);hlcMs=1000*toc(hc);Raw(:,j)=raw;J(:,j)=xd;issuedRaw=raw;
      clipped=min(hi,max(lo,raw));hold=NaN;terminal=NaN;ang=NaN;post=NaN;
      if scenario==0
       % Diagnostic only; no claimed CBF proof. Physical input saturation retained.
       u=clipped;auditD=bank{1};
      else
       % Retain exact unchanged static geometry and its prior.
       if arm==1&&changed&&~isempty(D)
        ck=tic;
        [D,prior,retained]=sceneTransaction(D,prior,xhat,oldO,O,ctx.geometry);
        seedMs=seedMs+1000*toc(ck);retentions=retentions+double(retained);
       end
       ranker=makeRanker(bank{1},xhat,raw,up,mode,xd,C);
       if arm==1&&isempty(D)
        ck=tic;seed=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('direct_seed',bank,xhat,O,ctx.geometry,raw,up,ranker,false);
        seedMs=seedMs+1000*toc(ck);
        if seed.accepted,D=seed.design;prior=seed.prior;end
       end
       if arm>1
        ck=tic;
        local=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(bank{1},xhat,O,raw,up,ranker,arm==3);
        selectMs=1000*toc(ck);
       elseif ~isempty(D)
        ck=tic;
        local=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('select_return',D,xhat,prior,raw,up,ranker,bank,O,geo,[],backend);
        selectMs=1000*toc(ck);
       end
       if arm>1&&~isempty(local),physicalDiagnostics{j}=struct('raw',rmfield(local.rawResult,{'planes','nextInfo'}),'best',rmfield(local.result,{'planes','nextInfo'}),'evaluations',local.evaluations);end
       if isempty(local)||~local.safe
        stop='NO_CERTIFIED_INPUT';if isempty(local)&&~isempty(seed),stop=seed.reason;end
        failure=struct('seed',seed,'local',local,'time',ti,'raw',raw,'state',xhat,'observedNames',{names});
        trace(j,[1:6 16:19])=[ti seedMs selectMs trajMs sensorMs 1000*toc(tick) hlcMs numel(O) double(everSeen) double(changed)];break;
       end
       % Same accepted guide kernel. It cannot start before a certified previous
       % intervention, nor run when no current obstacle is observed.
       if ~isempty(O)&&previousHadObs&&packet.valid&&~isequal(packet.applied,packet.nominal)&&~isequal(local.result.candidateInput,raw(:))
        ck=tic;oldSt=st;
        try
         evt=CBF_TRAJ_PHYSICAL_EVENT(packet);ev=struct('active',evt.active,'returnGate',evt.returnGate,'same204',false);
         [trial,proposal]=CBF_TRAJ_MOTION_CORRECTION('step',st,ev,xhat(8:10),xhat(11:13),xhat(8:10)-C.p.L*xhat(14:16),before,parts,blend,opts);
         checkJetShape(before,proposal,H,true);
         if ~isequaln(proposal,before)
          [guideInput,proposal]=nominalHLC(obj,xhat,proposal(:),pnom,par);checkJetShape(xd,proposal,H,false);
          if arm==1
           local=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('append_return_guide',local,xhat,raw,ranker,guideInput,backend);
          else
           G=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(bank{1},xhat,O,guideInput,up,ranker,arm==3,true);
           if G.safe
            cc=ranker(guideInput,min(hi,max(lo,raw)),lo,hi);
            if cc<local.cost,local.result=G.result;local.cost=cc;local.guideAccepted=true;end
           end
          end
          if local.guideAccepted,st=trial;J(:,j)=proposal;issuedRaw=guideInput;guideAccepted=guideAccepted+1;
          else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
         else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
        catch ME
         if startsWith(ME.identifier,'CBFBatch:'),rethrow(ME);end
         st=oldSt;errors{j}=getReport(ME,'extended','hyperlinks','off');
        end
        trajMs=1000*toc(ck);
       else,st=CBF_TRAJ_MOTION_CORRECTION('reset');end
       D=local.design;prior=local.prior;u=local.result.candidateInput;
       if arm==1
        V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,xhat,prior,u);
        assert(isequaln(V,local.result)&&V.conditionalCandidateSafe,'CBFCausal:Gate','Local gate mismatch.');
        assert(min(truthSlack(D,x,prior))>=-1e-9,'CBFCausal:Truth','Initial tube violated.');
        auditD=D;ang=D.radius-V.candidateAngleEndpointUpper;
       else
        G=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(bank{1},xhat,O,u,up,ranker,arm==3,true);
        V=G.result;assert(G.safe&&isequaln(V,local.result),'CBFPhysical:Gate','Physical gate mismatch.');
        physicalDiagnostics{j}.applied=rmfield(V,{'planes','nextInfo'});
        auditD=D;auditD.planes=V.planes;ix=(1:numel(V.planes))';auditD.schedules=[ix,ix];
        ang=V.angularPhysicalSlack;
       end
       assert(min(measurementSlack(D,x,xhat))>=-1e-10,'CBFCausal:Measurement','Trial error exceeds assumed bounds.');
       hold=min(V.holdRows);terminal=min(V.successorRows);
      end
      modified=~isequal(u,clipped);
      ja=assertLocalJet(before,J(:,j),H,false);U(:,j)=u;elapsed=1000*toc(tick);
      [~,Z]=ode45(@(~,y)with_load_model_euler_for_HL(y,u,params),linspace(0,H,9),state24(x,C.p.L),odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',H/8));
      phy=Inf;fixture=Inf;
      for ii=1:size(Z,1)
       xs=state19(Z(ii,:).');phy=min(phy,physicalSlack(auditD,xs));
       if ii==1||ii==size(Z,1),fixture=min(fixture,fixtureGap(auditD,xs,allFixtureO));end
      end
      xn=state19(Z(end,:).');
      if scenario>0&&arm==1,post=min(truthSlack(D,xn,V.nextInfo));end
      delta=norm(xn(8:10)-localPosition(before,H));issuedDelta=norm(xn(8:10)-localPosition(J(:,j),H));
      trace(j,:)=[ti seedMs selectMs trajMs sensorMs elapsed hold terminal ang phy post delta issuedDelta double(modified) ja.maxInteriorRelativeError hlcMs numel(O) double(everSeen) double(changed) norm(u-raw) double(any(raw<lo|raw>hi)) fixture 0 0 NaN NaN NaN NaN double(chartTry) double(chartOK) double(retained) double(arm==3) NaN];
      % Column 23 is signed altitude error, not an extrapolated prediction.
      target=localPosition(before,H);trace(j,23)=xn(10)-target(3);
      trace(j,24)=double(~isequaln(J(:,j),xd));
      % Diagnostic only: test the clipped base HLC input in the selected family.
      % Not a claim that all other families or the continuous input domain fail.
      if scenario>0&&arm==1&&backend>0&&(j==1||changed)
        check=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('batch_audit',D,xhat,prior,[u,clipped],backend);
        assert(check.same&&check.maxRelativeError<=1e-12,'CBFPart:BatchAudit','Scalar and batch disagree.');
        trace(j,33)=1;
       end
       if scenario>0&&modified
        if arm==1
         B=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,xhat,prior,clipped);
         trace(j,25:28)=[double(B.conditionalCandidateSafe),D.radius-B.candidateAngleEndpointUpper,min(B.holdRows),min(B.successorRows)];
        else
         B=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(bank{1},xhat,O,clipped,up,ranker,arm==3,true);
         trace(j,25:28)=[double(B.safe),B.result.angularPhysicalSlack,min(B.result.holdRows),min(B.result.successorRows)];
        end
       end
      if phy<-1e-9||(scenario>0&&post<-1e-9),stop='NUMERICAL_TRUTH_AUDIT_FAILED';break;end
      if scenario>0,prior=V.nextInfo;end
      if modified&&isnan(firstModify),firstModify=ti;end
      if trace(j,24)==1&&isnan(firstGuide),firstGuide=ti;end
      previousHadObs=~isempty(O);
      bounded=min(hi,max(lo,issuedRaw));
      packet=struct('valid',true,'nominal',[bounded zeros(4,2)],'applied',[u zeros(4,2)],'returnEligible',isequal(u,issuedRaw)&&all(issuedRaw>=lo&issuedRaw<=hi),'status','CERTIFIED_PREVIOUS_ZOH');
      x=xn;up=u;X(:,j+1)=x;done=j;
     catch ME
      stop=['ERROR:' ME.identifier];errors{j}=getReport(ME,'extended','hyperlinks','off');
      trace(j,[1:6 16])=[ti seedMs selectMs trajMs sensorMs 1000*toc(tick) hlcMs];break;
     end
    end
    % Matched counterfactual before first detection against scenario 1.
    % Include failed attempt in timing, exclude unapplied attempt from flight metrics.
    applied=1:done;pre=applied(trace(applied,18)==0);paired=0;preInputDiff=NaN;preJetDiff=NaN;
    if scenario==1,controlTrace=trace;controlInput=U;controlJet=J;controlInput(:,done+1:end)=NaN;end
    if scenario>=2&&~isempty(controlTrace)
     ix=pre(all(isfinite(controlInput(:,pre)),1));paired=numel(ix);
     if paired>0,preInputDiff=max(abs(U(:,ix)-controlInput(:,ix)),[],'all');preJetDiff=max(abs(J(:,ix)-controlJet(:,ix)),[],'all');end
    end
    core=sum(trace(:,2:4),2);finalErr=NaN;if done>0,finalErr=trace(done,12);end
    rows=[rows;struct('arm',arm,'chartAttempts',chartAttempts,'chartAccepted',chartAccepted,'retentions',retentions,'batchAudits',nnz(trace(applied,33)==1),'method',mode,'mass',mass,'scenario',scenario,'radius',radius,'holds',done,'expected',nHolds,'stop',stop,'firstDetect',firstSeen,'firstModify',firstModify,'firstGuide',firstGuide,'noCurrentObsModifications',nnz(trace(applied,17)==0&trace(applied,14)==1),'preDetectModifications',nnz(trace(pre,14)==1),'preDetectGuides',nnz(trace(pre,24)==1),'pairedPreDetect',paired,'preDetectInputDiff',preInputDiff,'preDetectJetDiff',preJetDiff,'guideAccepted',guideAccepted,'maxReferenceError',safeStat(trace(applied,12),true),'finalReferenceError',finalErr,'maxAbsAltitudeError',safeStat(abs(trace(applied,23)),true),'progressY',x(9)-x0(9),'minPhysical',safeStat(trace(applied,10),false),'minHold',safeStat(trace(applied,7),false),'minTerminalOrHocbf',safeStat(trace(applied,8),false),'minFixtureGap',safeStat(trace(applied,22),false),'fixtureUnresolvedHolds',nnz(trace(applied,22)<0),'maxMs',max(trace(:,6),[],'omitnan'),'over25',nnz(trace(:,6)>25),'maxCoreMs',max(core,[],'omitnan'),'coreOver25',nnz(core>25),'rawSaturationHolds',nnz(trace(applied,21)==1))]; %#ok<AGROW>
    report.runs{end+1}=struct('arm',arm,'mode',mode,'mass',mass,'scenario',scenario,'radius',radius,'trace',trace,'state',X,'input',U,'rawInput',Raw,'issuedJet',J,'baseJet',baseJets,'seenNames',{seenNames},'failure',failure,'errors',{errors},'stop',stop,'physicalDiagnostics',{physicalDiagnostics});
    fprintf('[PHYSICAL HOCBF] arm=%d mode=%d mass=%.3f test=%d holds=%d/%d firstDetect=%.3f %s\n',arm,mode,mass,scenario,done,nHolds,firstSeen,stop);
    report.summary=struct2table(rows);save(fullfile(outdir,'results.mat'),'report','-v7.3');
    end
   end
  end
 end
catch ME,report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});end
if ~isempty(report.summary),writetable(report.summary,fullfile(outdir,'closed_loop.csv'));files{end+1}='closed_loop.csv';end
save(fullfile(outdir,'results.mat'),'report','-v7.3');tmp=[tempname(folder) '.zip'];zip(tmp,files,outdir);dst=fullfile(folder,'CBF_PREDEPLOY_PHYSICAL_HOCBF_RESULTS.zip');movefile(tmp,dst,'f');fprintf('[CAUSAL BASELINE] %s\n',dst);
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
a=[D.planes.coordinateOffset]';
s=[ang;N'*x(8:10)-a.*(N'*q)-prior.lowerPosition;N'*x(11:13)-a.*(N'*qd)-prior.lowerVelocity];
if h(3)>=0,s(1)=-Inf;end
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


function [D,P,retained]=sceneTransaction(D,P,x,oldParts,new,geo)
% Exact equality of the static part descriptor, not name-only matching.
% Match in new scene order; remove old-only rows, append newly seen rows.
retained=false;match=zeros(1,numel(new));used=false(1,numel(oldParts));
for j=1:numel(new)
 for k=1:numel(oldParts)
  if ~used(k)&&isequaln(new(j),oldParts(k))
   match(j)=k;used(k)=true;break;
  end
 end
end
assert(size(D.schedules,1)==3+3*numel(oldParts),'CBFPart:SceneMap','Previous scene mapping inconsistent.');
known=find(match>0);add=find(match==0);
if numel(known)~=numel(oldParts)||~isequal(match(known),1:numel(oldParts))
 R=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('retain_observed',D,x,P,match(known));
 if ~R.accepted,D=[];P=[];return;end
 D=R.design;P=R.prior;retained=true;
end
if ~isempty(add)
 A=new(add);
 R=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',D,x,P,A,geo);
 if ~R.accepted,D=[];P=[];return;end
 D=R.design;P=R.prior;
end
order=[known,add];[~,ix]=sort(order);
if ~isequal(ix,1:numel(new))
 R=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('retain_observed',D,x,P,ix);
 if ~R.accepted,D=[];P=[];return;end
 D=R.design;P=R.prior;
end
end

function count=warmPhysical(D)
count=0;ranker=@(U,clipped,lo,hi)sum(((U-clipped)./((hi-lo)/2)).^2,1);
for partMode=[false true]
 for v=[0 .3 -.3]
  x=[1;0;0;0;zeros(3,1);0;0;4;0;0;v;0;0;-1;zeros(3,1)];
  u=[(D.p.m+mean(D.massInterval))*D.p.g;zeros(3,1)];
  for n=0:2
   O=repmat(struct('p',[1;0;2],'Q',.2^2*eye(3),'amin',.2),n,1);
   if n==2,O(2).p=[-1;0;2];end
   S=CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(D,x,O,u,u,ranker,partMode);
   count=count+double(S.safe);
   CBF_REAL_JOINT_SD_PHYSICAL_HOCBF(D,x,O,[-1;zeros(3,1)],u,ranker,partMode);
  end
 end
end
end
