function report=CBF_REAL_JOINT_SD_PREDEPLOY_SHADOW(logFile,massInterval,errorBounds,doMex)
% Read-only, causal replay on actual recorded sensor/estimate/command packets.
% No new input is applied; a proposed hold is never propagated as actual.
% The supplied mass/error intervals are assumptions, not EKF guarantees.
if nargin<2||isempty(massInterval),massInterval=[.1;.2];end
if nargin<3||isempty(errorBounds),errorBounds=[1e-3;1e-3;1e-5;1e-5;1e-5;1e-5];end
if nargin<4,doMex=true;end
validateattributes(massInterval,{'double'},{'real','finite','positive','numel',2});
validateattributes(errorBounds,{'double'},{'real','finite','nonnegative','numel',6});
assert(massInterval(1)<=massInterval(2),'CBFShadow:Mass','Invalid mass interval.');
folder=fileparts(mfilename('fullpath'));oldPath=path;restore=onCleanup(@()path(oldPath)); %#ok<NASGU>
root=folder;while ~isfolder(fullfile(root,'controller'))
 next=fileparts(root);assert(~strcmp(next,root),'Project root not found');root=next;
end
addpath(folder,fullfile(folder,'GENERATED'),fullfile(root,'assets'),fullfile(root,'model','substance'),'-begin');
report=struct('build',[],'replay',[],'warmup',[],'errors',{{}},'massInterval',massInterval(:),'errorBounds',errorBounds(:), ...
 'onlineApplied',false,'globalRobustCBFCertified',false,'wallClockCertified',false,'deterministicEKFErrorCertified',false);
outdir=fullfile(folder,'CBF_PREDEPLOY_SHADOW_RESULTS');if ~isfolder(outdir),mkdir(outdir);end
backend=0;coef=false;
try
 report.build=generate_CBF_REAL_JOINT_SAMPLED_DATA(logical(doMex),false,true);
 if report.build.mex.ready,verifyManifest(folder,'CBF_D1_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS');coef=true;end
 if report.build.batchMex.ready,verifyManifest(folder,'CBF_BATCH_MEX_MANIFEST.mat','CBF_REAL_JOINT_SD_BATCH_KERNEL');backend=2;end
catch ME
 backend=0;coef=false;report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');
end
try
 S=load(logFile,'log');L=S.log.Data;
 report.replay=replayFlight(L,massInterval(:),errorBounds(:),backend,coef);
catch ME
 report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});
end
save(fullfile(outdir,'results.mat'),'report','-v7.3');
try
 if ~isempty(report.replay)&&~isempty(report.replay.snapshot)
  report.warmup=warmupTrial(report.replay.snapshot,report.replay.bank,backend,coef);
 end
catch ME
 report.errors{end+1}=getReport(ME,'extended','hyperlinks','off');disp(report.errors{end});
end
save(fullfile(outdir,'results.mat'),'report','-v7.3');files={'results.mat'};
if ~isempty(report.replay)
 writetable(report.replay.rows,fullfile(outdir,'shadow_cycles.csv'));files{end+1}='shadow_cycles.csv';
 writetable(report.replay.bankTrials,fullfile(outdir,'bank_trials.csv'));files{end+1}='bank_trials.csv';
 writetable(report.replay.summary,fullfile(outdir,'shadow_summary.csv'));files{end+1}='shadow_summary.csv';
end
if ~isempty(report.warmup),writetable(report.warmup.rows,fullfile(outdir,'warmup.csv'));files{end+1}='warmup.csv';end
zipfile=fullfile(folder,'CBF_PREDEPLOY_SHADOW_RESULTS.zip');tmp=[tempname(folder) '.zip'];zip(tmp,files,outdir);movefile(tmp,zipfile,'f');
fprintf('[PREDEPLOY SHADOW] %s\n',zipfile);
end

function R=replayFlight(L,m,e,backend,coef)
A=L.agent(1);c=A.controller.result;s=A.sensor.result;t=L.t(:);N=min([numel(c),numel(s),numel(t)]);
rows=repmat(emptyRow(),N,1);bank={};bankTrials=table();base=[];D=[];prior=[];pending=[];keys={};O=struct([]);geo=[];episode=0;segment=0;maxMs=-Inf;snapshot=[];up=[];errors={};initMs=NaN;
for k=1:N
 r=emptyRow();r.time=t(k);z=entry(c,k);sen=entry(s,k);r.backend=backend;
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
   r.status='NO_SUCCESSFUL_CBF_PACKET';rows(k)=r;continue;
  end
  if k>1&&t(k)<=t(k-1),r.status='NONINCREASING_TIME_RECORD';rows(k)=r;continue;end
  b=z.cbf;r.packet=true;
  assert(b.modelSource.useTrueState==0,'CBFShadow:Truth','Only estimated-state packets are used for proposals.');
  assert(isfield(b,'certificateState19')&&isequaln(b.certificateState19(:),z.x(:)),'CBFShadow:Estimate','Certificate/estimate mismatch.');
  assert(isstruct(sen)&&isfield(sen,'cbfSensorTime')&&abs(sen.cbfSensorTime-t(k))<1e-7&&isequal(sen.cbfSensorReport.currentOnly,true),'CBFShadow:Sensor','Invalid current-only sensor timestamp.');
  C=b.candidateCertificate;C.C.offlineCoefficientMex=coef;raw=b.nominalRaw(:);x=b.certificateState19(:);xd=z.xd(:);
  assert(numel(xd)==28&&all(isfinite(xd))&&numel(raw)==4&&all(isfinite(raw)),'CBFShadow:Reference','Invalid recorded HLC packet.');
  if isempty(base)
   % Only p, H, parts and declared trial bounds are used by the bank.
   base=struct('physicalParameters',C.physicalParameters,'p',C.C.p,'H',C.C.H,'parts',C.C.parts,'geometry',C.geometry);
   clk=tic;F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_bank',C,m,e);initMs=1000*toc(clk);bank=F.bank;bankTrials=F.trials;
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
  if isempty(D)
   F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',bank,x,O,C.geometry);
   r.seedAttempts=F.attempts;r.groundMembers=F.groundMembers;
   if ~F.accepted,r.status=F.reason;r.prepareMs=1000*toc(clk);rows(k)=r;continue;end
   D=F.design;prior=F.prior;episode=episode+1;segment=0;r.fresh=true;
  elseif ~isempty(new)
   F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('admit',D,x,prior,new,C.geometry);
   if ~F.accepted,r.status=['ADMISSION_REJECTED:' F.reason];r.prepareMs=1000*toc(clk);rows(k)=r;D=[];prior=[];continue;end
   D=F.design;prior=F.prior;r.admission=true;
  end
  r.prepareMs=1000*toc(clk);r.episode=episode;
  % Previous applied command is merely an optimization proposal. Use only
  % the recorded predecessor, never a hypothetical shadow command.
  up=raw;if k>1,prev=entry(c,k-1);if isstruct(prev)&&isfield(prev,'input')&&numel(prev.input)==4&&all(isfinite(prev.input)),up=prev.input(:);end;end
  lo=[D.p.Tmin;-D.p.tauMax(:)];hi=[D.p.Tmax;D.p.tauMax(:)];up=min(hi,max(lo,up));
  W=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',D,x,prior);
  if ~eligible(D,W),r.status='CURRENT_WITNESS_REJECTED';rows(k)=r;D=[];prior=[];continue;end
  r.member=true;
  P=struct('D',D,'x',x,'prior',prior,'raw',raw,'up',up,'xd',xd,'C',C.C,'method',C.mode,'objects',O,'geo',geo);
  clk=tic;sel=select(P,bank,backend);r.selectMs=1000*toc(clk);
  if sel.safe
   r.proposed=true;r.proposal=sel.result.candidateInput(:).';r.minSuccessor=min(sel.result.successorRows);r.angularSlack=sel.design.radius-sel.result.candidateAngleEndpointUpper;r.evaluations=sel.totalCandidateEvaluations;
   r.familySwitch=sel.switched;r.planeSwitch=sel.planeSwitched;
   r.witnessSafe=eligible(sel.design,CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',sel.design,x,sel.prior));
   assert(r.witnessSafe,'CBFShadow:Witness','Proposed family lacks its common witness.');
   au=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('arithmetic_audit',sel.design,x,sel.prior,sel.result.candidateInput);r.arithmetic=au.conditionalArithmeticPass;
   if r.selectMs>maxMs,maxMs=r.selectMs;snapshot=P;end
  end
  r.actual=z.input(:).';r.sameProposal=r.proposed&&isequaln(r.proposal,r.actual);
  % Current input is known after the original controller selected it. An
  % actual-input gate, not the hypothetical proposal, advances the chain.
  % Prefer the proposed family only if it independently certifies actual u.
  E=D;Q=prior;
  if sel.safe
   V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',sel.design,x,sel.prior,z.input(:));
   if eligible(sel.design,V),E=sel.design;Q=sel.prior;end
  end
  V=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('step',E,x,Q,z.input(:));
  r.actualGate=eligible(E,V);r.status='ACTUAL_INPUT_REJECTED';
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

 catch ME
  r.status=['ERROR:' ME.identifier];D=[];prior=[];pending=[];
  if numel(errors)<20,errors{end+1}=getReport(ME,'extended','hyperlinks','off');end %#ok<AGROW>
 end
 rows(k)=r;
 if mod(k,500)==0,fprintf('[SHADOW] %d/%d proposed=%d confirmed=%d\n',k,N,nnz([rows(1:k).proposed]),nnz([rows(1:k).actualConfirmed]));end
end
% Truth audit is a SEPARATE post-pass for every eligible recorded packet,
% including samples where no local family could be constructed.
for k=1:N
 if rows(k).actualConfirmed,rows(k).status='ACTUAL_HOLD_CONFIRMED';end
 if ~rows(k).packet,continue;end
 try
  z=entry(c,k);b=z.cbf;tr=entry(A.plant.result,k);
  if b.modelSource.useTrueState~=0,continue;end
  rows(k).observedError=truthError(tr.state,b.certificateState19(:),b.candidateCertificate.C.p).';
  rows(k).errorAudit=true;rows(k).errorWithin=all(rows(k).observedError<=e(:).');
 catch ME
  if numel(errors)<20,errors{end+1}=['TRUTH AUDIT: ' ME.message];end %#ok<AGROW>
 end
end
T=struct2table(rows);a=T.actualConfirmed;
% A final unconfirmed hold is deliberately not counted.
maxSegment=0;run=0;prevEpisode=0;
for k=1:height(T)
 if a(k),if T.episode(k)==prevEpisode,run=run+1;else,run=1;end;maxSegment=max(maxSegment,run);else,run=0;end
 prevEpisode=T.episode(k);
end
v=T.prepareMs+T.selectMs;v=v(T.proposed&isfinite(v));
if isempty(v),v=NaN;end
summary=table(N,nnz(T.packet),numel(bank),initMs,nnz(T.member),nnz(T.proposed),nnz(T.actualGate),nnz(a),maxSegment,episode,nnz(T.sameProposal),nnz(T.errorAudit),nnz(T.errorWithin),median(v),max(v),nnz(v>25),backend,coef, ...
 'VariableNames',{'samples','successfulPackets','families','bankInitMs','members','proposed','actualGate','confirmedHolds','longestConfirmedChain','freshEpisodes','sameProposal','truthAuditSamples','trialErrorContained','medianProposedMs','maxProposedMs','proposedOver25','backend','coefficientMex'});
R=struct('rows',T,'summary',summary,'bank',{bank},'bankTrials',bankTrials,'snapshot',snapshot,'errors',{errors},'timingScope','Current scene parse, fresh seed/admission and selector only; independent audits, actual-command confirmation, truth audit and HLC excluded.');disp(summary);
end

function r=emptyRow()
r=struct('time',NaN,'packet',false,'backend',0,'method',NaN,'status','NOT_RUN','newObjects',0,'objects',0,'fresh',false,'inherited',false,'seedAttempts',0,'groundMembers',0,'episode',0,'admission',false,'member',false,'proposed',false,'witnessSafe',false,'arithmetic',false,'actualGate',false,'actualConfirmed',false,'sameProposal',false,'segmentCandidate',0,'proposal',nan(1,4),'actual',nan(1,4),'minSuccessor',NaN,'angularSlack',NaN,'familySwitch',false,'planeSwitch',false,'evaluations',0,'prepareMs',NaN,'selectMs',NaN,'errorAudit',false,'errorWithin',false,'observedError',nan(1,6));
end

function b=eligible(D,V)
b=V.conditionalCandidateSafe&&D.radius-V.candidateAngleEndpointUpper>=D.candidateAngularGuard;
end

function S=select(P,bank,backend)
ranker=makeRanker(P.D,P.x,P.raw,P.up,P.method,P.xd,P.C);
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

function R=warmupTrial(P,bank,backend,coef)
% Both arms clear only the robust selector (not a fresh MATLAB process).
% Synthetic warmup sees parameters and artificial shapes, never P.x or P.xd.
rows=struct([]);ref=select(P,bank,backend);
for rep=1:4
 for warm=mod((0:1)+rep-1,2)
  clear CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL
  wms=0;coverage=0;
  if warm
   clk=tic;coverage=syntheticWarm(bank,P.C,P.D.p,backend,coef);wms=1000*toc(clk);
  end
  clk=tic;S=select(P,bank,backend);ms=1000*toc(clk);
  ok=isequaln(S,ref);
  rows=[rows;struct('repeat',rep,'syntheticWarmup',logical(warm),'warmupMs',wms,'coverage',coverage,'firstSelectorMs',ms,'parity',ok,'backend',backend)]; %#ok<AGROW>
 end
end
R=struct('rows',struct2table(rows),'scope','Parameter-only artificial warmup; robust selector clear only; no deadline proof.');disp(R.rows);
end

function count=syntheticWarm(bank,C,p,backend,coef)
count=0;if isempty(bank),return;end
C.offlineCoefficientMex=coef;
for mode=[1 4]
 for dz=[0 .25 -.25]
  x=[1;0;0;0;zeros(3,1);0;0;4;0;0;dz;0;0;-1;zeros(3,1)];
  xd=zeros(4,7);xd(3,1)=4;xd(1,2)=.1;
  for n=0:2
   O=repmat(struct('p',[0;0;1],'Q',.04*eye(3),'amin',.2),n,1);
   for j=1:n,O(j).p=[.3*(-1)^j;0;1-.2*j];end
   F=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('shadow_seed',bank,x,O,1);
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
