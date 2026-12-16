function report=CBF_REAL_JOINT_SD_PREDEPLOY_COVERAGE(logFile,massInterval,doMex)
% Offline causal replay; never applies a proposed command. No observer change.
if nargin<2||isempty(massInterval),massInterval=[.1;.2];end
if nargin<3||isempty(doMex),doMex=true;end
e=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];
validateattributes(massInterval,{'double'},{'real','finite','positive','numel',2});
assert(massInterval(1)<=massInterval(2),'CBFCoverage:Mass','Invalid mass interval.');
folder=fileparts(mfilename('fullpath'));oldPath=path;restore=onCleanup(@()path(oldPath)); %#ok<NASGU>
root=folder;while ~isfolder(fullfile(root,'controller'))
 next=fileparts(root);assert(~strcmp(next,root),'Project root not found');root=next;
end
addpath(folder,fullfile(folder,'GENERATED'),fullfile(root,'assets'),fullfile(root,'model','substance'),'-begin');
report=struct('build',[],'arms',{{}},'errors',{{}},'massInterval',massInterval(:),'errorBounds',e,'onlineApplied',false,'globalRobustCBFCertified',false,'wallClockCertified',false,'deterministicEKFErrorCertified',false,'roundoffCertified',false);
outdir=fullfile(folder,'CBF_PREDEPLOY_COVERAGE_RESULTS');if ~isfolder(outdir),mkdir(outdir);end
backend=0;coef=false;
try
 report.build=generate_CBF_REAL_JOINT_SAMPLED_DATA(logical(doMex),false,true);
 if report.build.mex.ready,verifyManifest(folder,'CBF_D1_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS');coef=true;end
 if report.build.batchMex.ready,verifyManifest(folder,'CBF_BATCH_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_BATCH_KERNEL');backend=2;end
catch ME
 backend=0;coef=false;report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');
end
files={'results.mat'};
try
 S=load(logFile,'log');L=S.log.Data;
 assert(isfield(S.log,'fExp')&&~S.log.fExp,'CBFCoverage:SimulationOnly','Simulation truth alignment only.');
 for arm=1:3
  fprintf('[COVERAGE] arm %d/3\n',arm);
  try
   R=replayFlight(L,massInterval(:),e,backend,coef,[],[3;3],true,arm);
   report.arms{arm}=R;
   names={sprintf('arm_%02d_cycles.csv',arm),sprintf('arm_%02d_summary.csv',arm),sprintf('arm_%02d_bank.csv',arm)};
   writetable(R.rows,fullfile(outdir,names{1}));writetable(R.summary,fullfile(outdir,names{2}));writetable(R.bankTrials,fullfile(outdir,names{3}));files=[files,names]; %#ok<AGROW>
   if ~isempty(R.extendedTrials)
    name=sprintf('arm_%02d_extended_bank.csv',arm);writetable(R.extendedTrials,fullfile(outdir,name));files{end+1}=name;
   end
  catch ME
   report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});
  end
  save(fullfile(outdir,'results.mat'),'report','-v7.3');
 end
catch ME
 report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});
end
save(fullfile(outdir,'results.mat'),'report','-v7.3');
zipfile=fullfile(folder,'CBF_PREDEPLOY_COVERAGE_RESULTS.zip');tmp=[tempname(folder) '.zip'];zip(tmp,files,outdir);movefile(tmp,zipfile,'f');
fprintf('[PREDEPLOY COVERAGE] %s\n',zipfile);
end

function R=replayFlight(L,m,e,backend,coef,noise,ratePrior,prewarm,arm)
A=L.agent(1);c=A.controller.result;s=A.sensor.result;t=L.t(:);N=min([numel(c),numel(s),numel(t)]);
rows=repmat(emptyRow(),N,1);bank={};bankTrials=table();base=[];D=[];prior=[];pending=[];keys={};O=struct([]);geo=[];episode=0;segment=0;maxMs=-Inf;snapshot=[];up=[];errors={};initMs=NaN;obs=[];obsIndex=0;warmMs=0;coverage=0;prepareWarmup=table();obsCenters=nan(N,19);obsRadii=nan(N,6);obsStarts=false(N,1);seedSnapshot=[];admitSnapshot=[];extendedTrials=table();batchChecks=0;
for k=1:N
 tickClock=tic;r=emptyRow();r.time=t(k);z=entry(c,k);sen=entry(s,k);r.backend=backend;
 try
  % Commit the previous proof only after the actual recorded application
  % serial is confirmed at THIS sample. Never read k+1 during selection.
  if ~isempty(pending)
   confirmed=isstruct(z)&&isfield(z,'lastConfirmedApplicationId')&&z.lastConfirmedApplicationId==pending.id&&abs(t(k)-pending.time-pending.D.H)<1e-7;
   if confirmed
    D=pending.D;prior=pending.prior;rows(pending.index).actualConfirmed=true;r.inherited=true;
   else
    D=[];prior=[];
   end
   pending=[];
  else
   D=[];prior=[];
  end
  if ~isstruct(z)||~isfield(z,'cbf')||~isstruct(z.cbf)||~isfield(z.cbf,'success')||~z.cbf.success
   r.status='NO_SUCCESSFUL_CBF_PACKET';r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;continue;
  end
  if k>1&&t(k)<=t(k-1),r.status='NONINCREASING_TIME_RECORD';r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;continue;end
  b=z.cbf;
  if ~all(isfield(b,{'modelSource','candidateCertificate','certificateState19','nominalRaw','input','inputApplied'}))
   r.status='NO_DETAILED_CBF_PACKET';r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;continue;
  end
  r.packet=true;
  assert(b.modelSource.useTrueState==0,'CBFShadow:Truth','Only estimated-state packets are used for proposals.');
  assert(isfield(b,'certificateState19')&&isequaln(b.certificateState19(:),z.x(:)),'CBFShadow:Estimate','Certificate/estimate mismatch.');
  assert(isstruct(sen)&&isfield(sen,'cbfSensorTime')&&abs(sen.cbfSensorTime-t(k))<1e-7&&isequal(sen.cbfSensorReport.currentOnly,true),'CBFShadow:Sensor','Invalid current-only sensor timestamp.');
  C=b.candidateCertificate;C.C.offlineCoefficientMex=coef;raw=b.nominalRaw(:);x=b.certificateState19(:);rankX=x;xd=z.xd(:);
  assert(numel(xd)==28&&all(isfinite(xd))&&numel(raw)==4&&all(isfinite(raw)),'CBFShadow:Reference','Invalid recorded HLC packet.');
  if isempty(base)
   % Only p, H, parts and declared trial bounds are used by the bank.
   base=struct('physicalParameters',C.physicalParameters,'p',C.C.p,'H',C.C.H,'parts',C.C.parts,'geometry',C.geometry);
   if ~isempty(noise)
    assert(sum(noise(1:2))<base.p.L,'CBFInfo:Noise','Noise does not bound cable direction.');e(4)=asin(sum(noise(1:2))/base.p.L)*(1+1e-12)+1e-15;
   end
   clk=tic;
   if arm==1,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_bank',C,m,e);else,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('extended_bank',C,m,e);extendedTrials=F.extendedTrials;end
   initMs=1000*toc(clk);bank=F.bank;bankTrials=F.trials;
   if prewarm&&~isempty(bank)
    clk=tic;coverage=syntheticWarm(bank,C.C,C.C.p,backend,coef,arm);warmMs=1000*toc(clk);
   end
   r.setupMs=initMs+warmMs;
  else
   assert(isequaln(base.physicalParameters,C.physicalParameters)&&isequaln(base.p,C.C.p)&&isequaln(base.parts,C.C.parts)&&base.H==C.C.H&&base.geometry==C.geometry,'CBFShadow:Model','Model changed: use a separate replay for each flight parameter set.');
  end
  r.method=C.mode;clk=tic;
  [now,nowKeys]=CBF_REAL_JOINT_SD_FILTER('observed_scene',sen.cbfObservedWorld);
  [known,ii]=ismember(nowKeys,keys);
  for j=find(known(:)).'
   assert(isequaln(now(j),O(ii(j))),'CBFShadow:Geometry','Previously observed geometry changed.');
  end
  new=now(~known);r.newObjects=numel(new);
  if isempty(O),O=new(:);else,O=[O(:);new(:)];end
  keys=[keys(:);reshape(nowKeys(~known),[],1)];geo=repmat(C.geometry,1,numel(O));r.objects=numel(O);
  % Update the safety observer only from this measurement and the
  % PREVIOUS confirmed, actually recorded command. Keep scene accumulation
  % even on rejected observer ticks. No truth enters the proposal loop.
  if ~isempty(noise)
   r.prepareMs=1000*toc(clk);oc=tic;consecutive=false;
   if ~isempty(obs)&&obsIndex==k-1
    prev=entry(c,obsIndex);app=entry(A.input,obsIndex);
    consecutive=isfield(prev,'applicationId')&&prev.applicationId>0&&isfield(z,'lastConfirmedApplicationId')&&z.lastConfirmedApplicationId==prev.applicationId&&abs(t(k)-obs.time-base.H)<1e-7&&isequaln(app(:),prev.input(:));
   end
   if consecutive
    try
     obs=CBF_REAL_JOINT_SD_CAUSAL_INFORMATION('advance',obs,sen.output,t(k),app(:));
    catch ME
     r.observerFailure=ME.identifier;obs=[];
    end
   else
    obs=[];
   end
   if isempty(obs)
    obs=CBF_REAL_JOINT_SD_CAUSAL_INFORMATION('init',sen.output,t(k),base.p,m,base.H,noise,ratePrior);obsStarts(k)=true;
   end
   obsIndex=k;r.observerMs=1000*toc(oc);r.observerReady=obs.ready;
   if obs.ready
    x=obs.x;obsCenters(k,:)=x.';obsRadii(k,:)=obs.radius.';r.observerRadius=obs.radius.';r.observerWindows=obs.windows.';r.oneStepRadius=obs.oneStepRadius.';
    r.radiusFits=all(obs.radius<=e);
   end
   if ~r.observerReady||~r.radiusFits||isempty(bank)
    if ~r.observerReady,r.status='OBSERVER_INITIAL_RATE_PRIOR';elseif ~r.radiusFits,r.status='OBSERVER_RADIUS_EXCEEDS_FAMILY_CAP';else,r.status='NO_CERTIFIED_PARAMETER_BANK';end
    r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;D=[];prior=[];continue;
   end
   % Any previous D used this same FIXED error cap. A smaller actual
   % observer radius never silently changes the signature or theorem.
  end
  if isempty(D)
   if arm==1,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',bank,x,O,C.geometry);else,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('extended_seed',bank,x,O,C.geometry,arm==3);r.pairAccepted=F.pairAccepted;r.angularMembers=F.angularMembers;r.bestGround=F.bestGround;r.pairAttempts=F.pairAttempts;end
   r.seedAttempts=F.attempts;r.groundMembers=F.groundMembers;
   if ~F.accepted,r.status=F.reason;r.prepareMs=1000*toc(clk)-r.observerMs;r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;continue;end
   if isempty(seedSnapshot),seedSnapshot=struct('bank',{bank},'x',x,'O',O,'geo',C.geometry,'C',C.C,'world',sen.cbfObservedWorld);end
   D=F.design;prior=F.prior;episode=episode+1;segment=0;r.fresh=true;
  elseif ~isempty(new)
   if isempty(admitSnapshot),admitSnapshot=struct('bank',{bank},'x',x,'O',new,'geo',C.geometry,'C',C.C,'world',sen.cbfObservedWorld,'D',D,'prior',prior);end
   if arm==3,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('extended_admit',D,x,prior,new,C.geometry);r.pairAccepted=F.pairAccepted;else,F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',D,x,prior,new,C.geometry);end
   if ~F.accepted,r.status=['ADMISSION_REJECTED:' F.reason];r.prepareMs=1000*toc(clk)-r.observerMs;r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;D=[];prior=[];continue;end
   D=F.design;prior=F.prior;r.admission=true;
  end
  r.prepareMs=1000*toc(clk)-r.observerMs;r.episode=episode;r.activePairs=nnz(D.schedules(:,1)~=D.schedules(:,2));r.groupWitness=isfield(D,'groupIntegral');
  % Previous applied command is merely an optimization proposal. Use only
  % the recorded predecessor, never a hypothetical shadow command.
  up=raw;if k>1,prev=entry(c,k-1);if isstruct(prev)&&isfield(prev,'input')&&numel(prev.input)==4&&all(isfinite(prev.input)),up=prev.input(:);end;end
  lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];up=min(hi,max(lo,up));
  wc=tic;W=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,x,prior);r.witnessMs=1000*toc(wc);
  if ~eligible(D,W),r.status='CURRENT_WITNESS_REJECTED';r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;D=[];prior=[];continue;end
  r.member=true;
  P=struct('D',D,'x',x,'prior',prior,'raw',raw,'up',up,'xd',xd,'rankX',rankX,'C',C.C,'method',C.mode,'objects',O,'geo',geo);
  clk=tic;sel=select(P,bank,backend);r.selectMs=1000*toc(clk);
  if sel.safe
   r.proposed=true;r.proposal=sel.result.candidateInput(:).';r.minSuccessor=min(sel.result.successorRows);r.angularSlack=sel.design.radius-sel.result.candidateAngleEndpointUpper;r.evaluations=sel.totalCandidateEvaluations;
   r.familySwitch=sel.switched;r.planeSwitch=sel.planeSwitched;
   if arm>1&&batchChecks<12&&(isfield(sel.design,'groupIntegral')||any(sel.design.schedules(:,1)~=sel.design.schedules(:,2)))&&numel(sel.design.planes)<=96&&size(sel.design.schedules,1)<=48
    bc=tic;Qaudit=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('batch_audit',sel.design,x,sel.prior,[raw,up,sel.result.candidateInput],max(1,backend));
    r.batchAuditMs=1000*toc(bc);r.batchAuditDone=true;r.batchAuditSame=Qaudit.same;batchChecks=batchChecks+1;
    assert(Qaudit.same,'CBFCoverage:BatchParity','New family candidate batch disagrees with scalar safety gate.');
   end
   ac=tic;r.witnessSafe=eligible(sel.design,CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',sel.design,x,sel.prior));
   assert(r.witnessSafe,'CBFShadow:Witness','Proposed family lacks its common witness.');
   au=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('arithmetic_audit',sel.design,x,sel.prior,sel.result.candidateInput);r.arithmetic=au.conditionalArithmeticPass;r.auditMs=1000*toc(ac);
   if r.selectMs>maxMs,maxMs=r.selectMs;snapshot=P;end
  end
  r.actual=z.input(:).';r.sameProposal=r.proposed&&isequaln(r.proposal,r.actual);
  % Current input is known after the original controller selected it. An
  % actual-input gate, not the hypothetical proposal, advances the chain.
  % Prefer the proposed family only if it independently certifies actual u.
  cc=tic;E=D;Q=prior;
  if sel.safe
   V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',sel.design,x,sel.prior,z.input(:));
   if eligible(sel.design,V),E=sel.design;Q=sel.prior;end
  end
  V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',E,x,Q,z.input(:));
  r.actualGate=eligible(E,V);r.status='ACTUAL_INPUT_REJECTED';
  r.actualInputBox=V.candidateInputBox;r.actualAngleSlack=E.radius-V.candidateAngleEndpointUpper;r.actualHoldMin=min(V.holdRows);r.actualSuccessorMin=min(V.successorRows);
  if r.actualGate&&isfield(b,'inputApplied')&&b.inputApplied&&isfield(z,'applicationId')&&z.applicationId>0&&isequaln(z.input(:),b.input(:))
   % The saved simulation has agent.input as the actual command vector.
   if isfield(A,'input')&&numel(A.input)>=k
    actual=entry(A.input,k);assert(isnumeric(actual)&&isequaln(actual(:),z.input(:)),'CBFShadow:Input','Logged actuator command mismatch.');
   else
    error('CBFShadow:Input','No recorded actuator command.');
   end
   pending=struct('id',z.applicationId,'time',t(k),'index',k,'D',E,'prior',V.nextInfo);
   segment=segment+1;r.segmentCandidate=segment;r.status='AWAITING_ACTUAL_CONFIRMATION';
  end
  r.actualGateMs=1000*toc(cc);

 catch ME
  r.status=['ERROR:' ME.identifier];D=[];prior=[];pending=[];obs=[];obsIndex=0;
  if numel(errors)<20,errors{end+1}=getReport(ME,'extended','hyperlinks','off');end %#ok<AGROW>
 end
 r.tickMs=1000*toc(tickClock)-r.setupMs;rows(k)=r;
 if mod(k,500)==0,fprintf('[SHADOW] %d/%d proposed=%d confirmed=%d\n',k,N,nnz([rows(1:k).proposed]),nnz([rows(1:k).actualConfirmed]));end
end
% Truth audit is a SEPARATE post-pass for every eligible recorded packet,
% including samples where no local family could be constructed.
for k=1:N
 if rows(k).actualConfirmed,rows(k).status='ACTUAL_HOLD_CONFIRMED';end
 if ~rows(k).packet,continue;end
 try
  z=entry(c,k);b=z.cbf;
   % SimExp.do_calculation calls sensor/controller before plant and logs
   % plant.state AFTER the plant step. The preceding saved plant state
   % is the pre-input state at the current sensor timestamp.
   % Do not align across duplicate times, missing samples or phase changes.
   if k<=1||k-1>numel(A.plant.result),continue;end
   Hk=b.candidateCertificate.C.H;
   if abs(t(k)-t(k-1)-Hk)>=1e-7,continue;end
   if ~isfield(L,'phase')||numel(L.phase)<k||~isequal(L.phase(k),L.phase(k-1)),continue;end
   tr=entry(A.plant.result,k-1);
   if ~isstruct(tr)||~isfield(tr,'state')||~isa(tr.state,'STATE_CLASS'),continue;end
   rows(k).truthAligned=true;
  if b.modelSource.useTrueState~=0,continue;end
  rows(k).observedError=truthError(tr.state,b.certificateState19(:),b.candidateCertificate.C.p).';
  rows(k).errorAudit=true;rows(k).errorWithin=all(rows(k).observedError<=e(:).');
  if ~isempty(noise)
   sen=entry(s,k);y=sen.output(:);Q=tr.state.getq('compact');Q=Q(:)/norm(Q);
   Qm=Eul2Quat(y(4:6));Qm=Qm(:)/norm(Qm);if Q'*Qm<0,Qm=-Qm;end
   er=4*atan2(norm(Q-Qm),norm(Q+Qm));
   rows(k).sensorError=[norm(tr.state.pL(:)-y(7:9)),norm(tr.state.p(:)-y(1:3)),er];
   rows(k).sensorAudit=true;rows(k).sensorWithin=all(rows(k).sensorError<=noise(:).');
   rows(k).cableKinematicResidual=norm(tr.state.pL(:)-tr.state.p(:)-base.p.L*tr.state.pT(:));
    qr=tr.state.pL(:)-tr.state.p(:);qt=tr.state.pT(:);
    if norm(qr)>0&&norm(qt)>0
     rows(k).cableDirectionMismatch=atan2(norm(cross(qr,qt)),qr'*qt);
    end
   if obsStarts(k)
    q=tr.state.pT(:)/norm(tr.state.pT);rows(k).initialRateAudit=true;
    rows(k).initialRateWithin=norm(tr.state.w(:))<=ratePrior(1)&&norm(cross(tr.state.wL(:),q))<=ratePrior(2);
   end
   if rows(k).observerReady
    rows(k).observerTruthError=truthError(tr.state,obsCenters(k,:).',b.candidateCertificate.C.p).';
    rows(k).observerAudit=true;rows(k).observerTruthWithin=all(rows(k).observerTruthError<=obsRadii(k,:));
   end
  end
 catch ME
  if numel(errors)<20,errors{end+1}=['TRUTH AUDIT: ' ME.message];end %#ok<AGROW>
 end
end
% A post-audit prefix is deliberately stricter than a per-tick check.
% It is empirical evidence, never input to the causal replay.
validPrefix=false;
if ~isempty(noise)
 for k=1:N
  if obsStarts(k),validPrefix=rows(k).initialRateAudit&&rows(k).initialRateWithin;end
  if ~rows(k).packet,validPrefix=false;end
  validPrefix=validPrefix&&rows(k).sensorAudit&&rows(k).sensorWithin;
  if rows(k).observerReady,validPrefix=validPrefix&&rows(k).observerAudit&&rows(k).observerTruthWithin;end
  rows(k).sampledAssumptionPrefix=validPrefix;
 end
end
T=struct2table(rows);a=T.actualConfirmed;
% A final unconfirmed hold is deliberately not counted.
maxSegment=0;run=0;prevEpisode=0;
for k=1:height(T)
 if a(k),if T.episode(k)==prevEpisode,run=run+1;else,run=1;end;maxSegment=max(maxSegment,run);else,run=0;end
 prevEpisode=T.episode(k);
end
v=T.prepareMs+T.selectMs+T.observerMs+T.witnessMs;v=v(T.proposed&isfinite(v));
if isempty(v),v=NaN;end
summary=table(N,nnz(T.packet),numel(bank),initMs,nnz(T.member),nnz(T.proposed),nnz(T.actualGate),nnz(a),maxSegment,episode,nnz(T.sameProposal),nnz(T.errorAudit),nnz(T.errorWithin),median(v),max(v),nnz(v>25),backend,coef, ...
 'VariableNames',{'samples','successfulPackets','families','bankInitMs','members','proposed','actualGate','confirmedHolds','longestConfirmedChain','freshEpisodes','sameProposal','truthAuditSamples','trialErrorContained','medianProposedMs','maxProposedMs','proposedOver25','backend','coefficientMex'});
summary.observerReady=nnz(T.observerReady);summary.radiusFits=nnz(T.radiusFits);summary.observerTruthAudit=nnz(T.observerAudit);summary.observerTruthContained=nnz(T.observerTruthWithin);summary.sensorAudit=nnz(T.sensorAudit);summary.sensorContained=nnz(T.sensorWithin);summary.initialRateAudit=nnz(T.initialRateAudit);summary.initialRateContained=nnz(T.initialRateWithin);summary.warmMs=warmMs;allMs=T.prepareMs+T.selectMs+T.observerMs+T.witnessMs+T.auditMs+T.actualGateMs;allMs=allMs(T.proposed&isfinite(allMs));if isempty(allMs),allMs=NaN;end;summary.maxAllMeasuredMs=max(allMs);summary.allMeasuredOver25=nnz(allMs>25);summary.warmCoverage=coverage;summary.confirmedWithSampledPrefix=nnz(T.actualConfirmed&T.sampledAssumptionPrefix);summary.maxCableKinematicResidual=max(T.cableKinematicResidual,[],'omitnan');
 summary.truthAlignedSamples=nnz(T.truthAligned);
 summary.maxCableDirectionMismatch=max(T.cableDirectionMismatch,[],'omitnan');
 % Empirical endpoint evidence only; not a proof of hold-wide model fidelity.
 endpointOK=T.errorAudit&T.errorWithin;nextPrefix=[endpointOK(2:end);false];
 nextAligned=[T.truthAligned(2:end);false];
 consecutive=false(height(T),1);if ~isempty(base)&&height(T)>1,consecutive(1:end-1)=abs(diff(T.time)-base.H)<1e-7;end
 summary.confirmedWithBothSampledEndpoints=nnz(T.actualConfirmed&endpointOK&nextPrefix&T.truthAligned&nextAligned&consecutive);
if false&&prewarm&&~isempty(seedSnapshot)
 try
  prepareWarmup=prepareWarmupTrial(seedSnapshot,backend,coef);
  if ~isempty(admitSnapshot),prepareWarmup=[prepareWarmup;prepareWarmupTrial(admitSnapshot,backend,coef)];end
 catch ME,errors{end+1}=getReport(ME,'extended','hyperlinks','off');end
end
summary.pairAdmissions=nnz(T.pairAccepted);summary.pairTicks=nnz(T.activePairs>0);summary.groupWitnessTicks=nnz(T.groupWitness);summary.newBatchChecks=nnz(T.batchAuditDone);summary.newBatchParity=nnz(T.batchAuditSame);
 ticks=T.tickMs(T.packet&isfinite(T.tickMs));summary.allPacketTickMaxMs=max([0;ticks]);summary.allPacketTickOver25=nnz(ticks>25);summary.allPacketTickP95=NaN;if ~isempty(ticks),st=sort(ticks);summary.allPacketTickP95=st(max(1,ceil(.95*numel(st))));end
R=struct('rows',T,'summary',summary,'bank',{bank},'bankTrials',bankTrials,'extendedTrials',extendedTrials,'snapshot',snapshot,'errors',{errors},'observerCenters',obsCenters,'observerRadii',obsRadii,'noise',noise,'fixedCap',e,'prepareWarmup',prepareWarmup,'timingScope','Proposed time includes observer, current scene parse, seed/admission, current witness and selector. AllMeasured also includes proposal and actual gate audits; excludes setup, truth audit, HLC, serial confirmation and uninstrumented bookkeeping.');disp(summary);
end

function r=emptyRow()
r=struct('time',NaN,'packet',false,'backend',0,'method',NaN,'status','NOT_RUN','newObjects',0,'objects',0,'fresh',false,'inherited',false,'seedAttempts',0,'groundMembers',0,'episode',0,'admission',false,'member',false,'proposed',false,'witnessSafe',false,'arithmetic',false,'actualGate',false,'actualConfirmed',false,'sameProposal',false,'segmentCandidate',0,'proposal',nan(1,4),'actual',nan(1,4),'minSuccessor',NaN,'angularSlack',NaN,'familySwitch',false,'planeSwitch',false,'evaluations',0,'prepareMs',NaN,'selectMs',NaN,'errorAudit',false,'errorWithin',false,'observedError',nan(1,6),'observerMs',0,'witnessMs',0,'auditMs',0,'actualGateMs',0,'observerReady',false,'radiusFits',false,'observerRadius',nan(1,6),'observerWindows',zeros(1,3),'oneStepRadius',nan(1,6),'observerFailure','','observerAudit',false,'observerTruthError',nan(1,6),'observerTruthWithin',false,'sensorAudit',false,'sensorError',nan(1,3),'sensorWithin',false,'initialRateAudit',false,'initialRateWithin',false,'cableKinematicResidual',NaN,'sampledAssumptionPrefix',false,'truthAligned',false,'cableDirectionMismatch',NaN,'pairAccepted',false,'angularMembers',NaN,'bestGround',NaN,'pairAttempts',0,'activePairs',0,'groupWitness',false,'actualInputBox',false,'actualAngleSlack',NaN,'actualHoldMin',NaN,'actualSuccessorMin',NaN,'tickMs',NaN,'setupMs',0,'batchAuditMs',0,'batchAuditDone',false,'batchAuditSame',false);
end

function b=eligible(D,V)
b=V.conditionalCandidateSafe&&D.radius-V.candidateAngleEndpointUpper>=D.candidateAngularGuard;
end

function S=select(P,bank,backend)
rankX=P.x;if isfield(P,'rankX'),rankX=P.rankX;end
ranker=makeRanker(P.D,rankX,P.raw,P.up,P.method,P.xd,P.C);
S=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('select_return',P.D,P.x,P.prior,P.raw,P.up,ranker,bank,P.objects,P.geo,[],backend);
end

function r=truthError(s,x,p)
assert(isa(s,'STATE_CLASS'),'CBFShadow:TruthState','Unsupported truth-state class.');
Q=s.getq('compact');Q=Q(:)/norm(Q);q=s.pT(:)/norm(s.pT);Qh=x(1:4)/norm(x(1:4));qh=x(14:16)/norm(x(14:16));
% atan2 form avoids acos loss of precision near identical unit directions.
if Q'*Qh<0,Qh=-Qh;end
r=[norm(s.pL(:)-x(8:10));norm(s.vL(:)-x(11:13));4*atan2(norm(Q-Qh),norm(Q+Qh));atan2(norm(cross(q,qh)),q'*qh);norm(cross(s.wL(:),q)-cross(x(17:19),qh));norm(sqrt(p.J(:)).*(s.w(:)-x(5:7)))];
end

function verifyManifest(folder,file,name)
g=fullfile(folder,'GENERATED');M=load(fullfile(g,file));
assert(strcmp(M.release,version('-release'))&&strcmp(M.architecture,mexext),'CBFShadow:Manifest','MEX environment mismatch.');
assert(strcmp(M.generatedSource,fileread(fullfile(g,[name '.m'])))&&strcmp(which([name '_MEX']),fullfile(g,[name '_MEX.' mexext])),'CBFShadow:Manifest','MEX source/path mismatch.');
end

function z=entry(A,k)
if iscell(A),z=A{k};else,z=A(k);end
end

function T=prepareWarmupTrial(P,backend,coef)
% Independent cold-vs-warm test for scene read and fresh seed/admission.
% Saved real scene is used ONLY for timed comparison, never warmup.
isAdmit=isfield(P,'D');ref=prepareSaved(P,isAdmit);rows=struct([]);
for j=1:4
 for warm=mod((0:1)+j-1,2)
  clear CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL CBF_REAL_JOINT_SD_FILTER
  wms=0;coverage=0;
  if warm,clk=tic;coverage=syntheticWarm(P.bank,P.C,P.C.p,backend,coef);wms=1000*toc(clk);end
  clk=tic;CBF_REAL_JOINT_SD_FILTER('observed_scene',P.world);sceneMs=1000*toc(clk);
  clk=tic;F=prepareSaved(P,isAdmit);seedMs=1000*toc(clk);
  rows=[rows;struct('repeat',j,'isAdmission',isAdmit,'syntheticWarmup',logical(warm),'warmMs',wms,'coverage',coverage,'sceneMs',sceneMs,'seedMs',seedMs,'parity',isequaln(F,ref))]; %#ok<AGROW>
 end
end
T=struct2table(rows);
end

function F=prepareSaved(P,isAdmit)
if isAdmit
 F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',P.D,P.x,P.prior,P.O,P.geo);
else
 F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',P.bank,P.x,P.O,P.geo);
end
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

function y=state24(x,L)
x=x(:);Q=x(1:4)/norm(x(1:4));v=Q(2:4);R=(Q(1)^2-v'*v)*eye(3)+2*(v*v')+2*Q(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];e=[atan2(R(3,2),R(3,3));atan2(-R(3,1),hypot(R(3,2),R(3,3)));atan2(R(2,1),R(1,1))];q=x(14:16)/norm(x(14:16));qd=cross(x(17:19),q);w=cross(q,qd);y=[x(8:10)-L*q;e;x(11:13)-L*qd;x(5:7);x(8:13);q;w];
end
