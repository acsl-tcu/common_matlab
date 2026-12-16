function report=CBF_REAL_JOINT_SD_PREDEPLOY_DIAGNOSTIC(logFile,action,varargin)
% Offline-only diagnosis. No writes, no change of generated source, no
% flight, no HLC/EKF/plant modification. Run in a separate MATLAB session.
% runtime: logFile,'runtime',times,repeats
% failure: logFile,'failure',failureTime,state19,previousInput,param9
% geometry: logFile,'geometry',times,repeats
if nargin<2,action='runtime';end
folder=fileparts(mfilename('fullpath'));
addpath(folder,fullfile(folder,'GENERATED'),'-begin');
S=load(logFile,'log');D=S.log.Data;a=D.agent(1);t=D.t(:);
switch char(action)
 case 'runtime'
  times=[9.625 20.075 20.100 27.000 27.025 27.050 27.075 27.175 27.800 28.375];
  repeats=30;if numel(varargin)>=1&&~isempty(varargin{1}),times=varargin{1};end
  if numel(varargin)>=2,repeats=varargin{2};end
  report=runtimeAudit(a,t,times,repeats);
 case 'failure'
  assert(numel(varargin)==4,'Supply failureTime,state19,previousInput,param9.');
  report=failureAudit(a,t,varargin{:});
 case 'geometry'
  times=[28.375 28.400];repeats=30;
  if numel(varargin)>=1&&~isempty(varargin{1}),times=varargin{1};end
  if numel(varargin)>=2,repeats=varargin{2};end
  report=geometryAudit(a,t,times,repeats);
 otherwise
  error('CBFJointSD:PredeployAction','Unknown action.');
end
end

function report=runtimeAudit(a,t,times,repeats)
validateattributes(repeats,{'numeric'},{'scalar','integer','>=',2});
validateattributes(times,{'numeric'},{'vector','finite','real','nonempty'});
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'Generate before replay.');
assertProfilerOff();
c=a.controller.result;s=a.sensor.result;
rows=struct([]);profiles={};raw={};issues=struct('time',{},'fixedWork',{},'message',{});
for ti=times(:).'
 for fixed=[false true]
  try
   k=sampleIndex(t,ti,min(numel(c),numel(s)));assert(k>1,'Previous sample missing.');
   z=entry(c,k);prev=entry(c,k-1);sen=entry(s,k);b=z.cbf;
   ctx=prev.cbf.candidateCertificate;
   assert(b.success&&prev.cbf.success&&abs(t(k)-t(k-1)-ctx.C.H)<1e-7,'Need adjacent successful samples.');
   assert(abs(sen.cbfSensorTime-t(k))<1e-7,'Sensor time mismatch.');
   assert(isequal(ctx.physicalParameters,b.candidateCertificate.physicalParameters),'Physical model changed.');
   assert(numel(z.xd)==28&&numel(b.certificateState19)==19&&numel(prev.input)==4,'Incomplete snapshot.');
   settings=struct('referenceJet',z.xd(:));
   if b.modelSource.useTrueState==1,settings.objectiveStateVector=z.x(:);end
   ctx.C.offlineFixedWorkReplay=fixed;
   args={b.certificateState19(:),b.nominalRaw(:),ctx.physicalParameters,sen.cbfObservedWorld,sen.cbfSensorReport,settings,ctx,prev.input(:)};
   % Timed calls are deliberately separate from profiler calls.
   fields={'admissionMs','membershipMs','inputSelectionMs','residualSetupMs','qpSolveMs','reserveSelectionMs','qpCalls','candidateCacheHits','feasibleRefinementCount'};
   V=nan(repeats,1+numel(fields));ok=false(repeats,1);match=false(repeats,1);proof=match;logged=match;
   work=cell(repeats,1);u0=[];q0=[];
   for j=1:repeats
    tic0=tic;[u,q,info]=CBF_REAL_JOINT_SD_FILTER('step',args{:});V(j,1)=1000*toc(tic0);
    for m=1:numel(fields),V(j,m+1)=numfield(info,fields{m});end
    ok(j)=info.success;
    work{j}=getfieldOr(info,'optimizerStatistics',[]);
    if ok(j)
     assert(~isempty(u)&&all(isfinite(u)),'Successful call with invalid input.');
     if isempty(u0),u0=u;q0=q;end
     match(j)=isequaln(u,u0);proof(j)=sameProof(q,q0);
     logged(j)=norm(u(:)-z.input(:),inf)<=1e-9;
    end
   end
   % Profile only fixed-work calls: instrumentation would change the optional
   % elapsed-clock budget of normal calls. 5 profiled calls, separate results.
   F=table();profileOK=false;
   if fixed
    profile('clear');profile('on');guard=onCleanup(@()profile('off'));
    profileMatches=true;
    for j=1:5
     [up,qp,ip]=CBF_REAL_JOINT_SD_FILTER('step',args{:});
     profileMatches=profileMatches&&ip.success&&isequaln(up,u0)&&sameProof(qp,q0);
    end
    profile('off');P=profile('info');clear guard
    F=profileTable(P);profileOK=profileMatches;
   end
   rem=V(:,1)-sum(V(:,2:4),2); % non-overlapping top-level timers
   selOther=V(:,4)-V(:,5)-V(:,6); % reserve may be within selection, not subtracted twice
   w=V(2:end,1);
   qrow=struct('time',ti,'fixedWork',fixed,'loggedMs',b.elapsedMs,'firstMs',V(1,1),'medianMs',median(w), ...
     'p95Ms',empirical(w,.95),'maxMs',max(w),'over25',nnz(V(:,1)>25),'successCount',nnz(ok), ...
     'sameInputCount',nnz(match),'sameProofCount',nnz(proof),'sameLoggedInputCount',nnz(logged), ...
     'admissionMedian',median(V(2:end,2),'omitnan'),'membershipMedian',median(V(2:end,3),'omitnan'), ...
     'selectionMedian',median(V(2:end,4),'omitnan'),'residualMedian',median(V(2:end,5),'omitnan'), ...
     'qpMedian',median(V(2:end,6),'omitnan'),'reserveMedian',median(V(2:end,7),'omitnan'), ...
     'selectionOtherMedian',median(selOther(2:end),'omitnan'),'outsideTopLevelMedian',median(rem(2:end),'omitnan'), ...
     'maxQpCalls',max(V(:,8),[],'omitnan'),'profileSameInputAndProof',profileOK);
   rows=[rows;qrow]; %#ok<AGROW>
   raw{end+1}=struct('time',ti,'fixedWork',fixed,'values',array2table(V,'VariableNames',[{'wallMs'},fields]), ...
     'success',ok,'sameInput',match,'sameProof',proof,'optimizerStatistics',{work}); %#ok<AGROW>
   profiles{end+1}=F; %#ok<AGROW>
   fprintf('[PREDEPLOY RUNTIME] t=%.3f fixed=%d ok=%d/%d first=%.3f median=%.3f max=%.3f ms\n',ti,fixed,nnz(ok),repeats,V(1,1),median(w),max(w));
   if fixed&&~isempty(F),disp(F(1:min(15,height(F)),:));end
  catch ME
   if exist('guard','var'),clear guard;end
   issues(end+1)=struct('time',ti,'fixedWork',fixed,'message',ME.message); %#ok<AGROW>
  end
 end
end
report=struct('summary',struct2table(rows),'raw',{raw},'profiles',{profiles},'errors',struct2table(issues), ...
 'scope','Fixed-work profiler attribution only; profiled time is NOT real-time. No WCET or speedup claim.');
disp(report.summary);if ~isempty(issues),disp(report.errors);end
end

function report=failureAudit(a,t,tf,x,u,p)
% Require the actual preceding logged certificate and matching held input.
% Never substitute a different successful flight for the failed transition.
validateattributes(x,{'numeric'},{'vector','numel',19,'finite','real'});
validateattributes(u,{'numeric'},{'vector','numel',4,'finite','real'});
validateattributes(p,{'numeric'},{'vector','numel',9,'finite','real'});
c=a.controller.result;
k=sampleIndex(t,tf-.025,numel(c));z=entry(c,k);b=z.cbf;
assert(b.success&&isstruct(b.candidateCertificate),'Previous certificate missing.');
C=b.candidateCertificate;
assert(abs(t(k)+C.C.H-tf)<1e-7,'Not an adjacent hold.');
assert(norm(z.input(:)-u(:),inf)<=1e-9,'Previous input differs: wrong flight log.');
assert(norm(C.physicalParameters(:)-p(:),inf)<=1e-9,'Physical parameters differ: wrong model/log.');
assert(norm(z.input(:)-b.input(:),inf)<=1e-12,'Logged output differs from certified input.');
assert(~isfield(b,'inputApplied')||b.inputApplied,'Previous input was not applied.');
q=CBF_REAL_JOINT_SD_FILTER('audit_transition',b.certificateState19(:),u(:),C,x(:));
ix=(1:numel(q.idealMargins)).';delta=q.observedMargins(:)-q.idealMargins(:);
rowNames=cell(numel(ix),1);rowNames(1:5)={'BODY_ANGLE';'CABLE_ANGLE';'GROUND_DRONE';'GROUND_CABLE';'GROUND_LOAD'};
parts={'DRONE','CABLE','LOAD'};
for j=6:numel(ix),rowNames{j}=sprintf('OBSTACLE_%d_%s',floor((j-6)/3)+1,parts{mod(j-6,3)+1});end
report=struct('previousTime',t(k),'failureTime',tf,'rows',table(ix,rowNames,q.idealMargins(:),q.observedMargins(:),delta, ...
 'VariableNames',{'row','name','ideal','observed','observedMinusIdeal'}),'detail',q, ...
 'previousHoldRows',b.holdLowerBounds,'previousSuccessorRows',b.successorRows,'previousCertificate',C, ...
 'scope','Existing committed certificate under ideal integration vs reported next state; not an admission replay, not proof of EKF or solver error.');
fprintf('[PREDEPLOY FAILURE] idealValid=%d observedValid=%d phase=%s\n',q.idealValid,q.observedValid,q.phase);
disp(report.rows);disp(q.stateDifference);disp(q.idealPlanes);disp(q.observedPlanes);
end

function report=geometryAudit(a,t,times,repeats)
% Real-log snapshot geometry kernel, not complete trajectory-step replay.
assertProfilerOff();
validateattributes(repeats,{'numeric'},{'scalar','integer','>=',2});
c=a.controller.result;s=a.sensor.result;r=a.reference.result;
rows=struct([]);raw={};profiles={};issues=struct('time',{},'message',{});
for ti=times(:).'
 try
  k=sampleIndex(t,ti,min([numel(c),numel(s),numel(r)]));
  z=entry(c,k);b=z.cbf;sen=entry(s,k);tr=entry(r,k);tr=tr.cbfTraj;
  assert(b.success&&isfield(tr,'physicalPrevious')&&tr.physicalPrevious.returnGate,'Not a return-geometry tick.');
  assert(abs(sen.cbfSensorTime-t(k))<1e-7,'Sensor time mismatch.');
  assert(numel(z.x)==19&&numel(tr.before28)==28,'Incomplete geometry inputs.');
  % The actual HLC estimator state, not a truth-state comparison.
  x=z.x(:);p=x(8:10);q=x(14:16);q=q/norm(q);
  C=b.candidateCertificate.C;pd=p-C.p.L*q;
  % Use the registered common joint geometry (full cable + clearance).
  args={p,pd,sen.cbfObservedWorld.parts,C.p,tr.before28(:)};
  V=nan(repeats,3);pass=false(repeats,1);first=[];
  for j=1:repeats
   q=CBF_TRAJ_MOTION_CORRECTION('geometry_snapshot_diagnostic',args{:});
   V(j,:)=[q.totalMs,q.buildMs,q.shiftMs];
   if j==1,first=q;end
   pass(j)=isequaln(q.witness,first.witness);
  end
  profile('clear');profile('on');guard=onCleanup(@()profile('off'));
  for j=1:5,CBF_TRAJ_MOTION_CORRECTION('geometry_snapshot_diagnostic',args{:});end
  profile('off');P=profile('info');clear guard
  F=profileTable(P);w=V(2:end,1);
  rows=[rows;struct('time',ti,'loggedGeometryMs',tr.geometryMs,'firstMs',V(1,1),'medianMs',median(w), ...
    'maxMs',max(w),'buildMedianMs',median(V(2:end,2)),'shiftMedianMs',median(V(2:end,3)), ...
    'sameWitnessCount',nnz(pass),'pairs',first.pairs)]; %#ok<AGROW>
  raw{end+1}=array2table(V,'VariableNames',{'totalMs','buildMs','shiftMs'});profiles{end+1}=F; %#ok<AGROW>
  fprintf('[PREDEPLOY GEOMETRY] t=%.3f pairs=%d median=%.3f ms\n',ti,first.pairs,median(w));
  if ~isempty(F),disp(F(1:min(15,height(F)),:));end
 catch ME
  if exist('guard','var'),clear guard;end
  issues(end+1)=struct('time',ti,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('summary',struct2table(rows),'raw',{raw},'profiles',{profiles},'errors',struct2table(issues), ...
 'scope','Actual-log geometry snapshot, reconstructed common full-cable configuration, one current-reference corridor; not all trajectory correction branches or timing.');
disp(report.summary);if ~isempty(issues),disp(report.errors);end
end

function assertProfilerOff()
P=profile('status');assert(strcmpi(P.ProfilerStatus,'off'),'Stop active profiler before offline diagnosis.');
end
function F=profileTable(P)
T=P.FunctionTable;
if isempty(T),F=table();return;end
name=cell(numel(T),1);calls=zeros(numel(T),1);total=calls;self=calls;
for j=1:numel(T)
 name{j}=T(j).FunctionName;calls(j)=T(j).NumCalls;total(j)=1000*T(j).TotalTime;
 ch=T(j).Children;ct=0;if ~isempty(ch),ct=sum([ch.TotalTime]);end
 self(j)=1000*(T(j).TotalTime-ct);
end
% Inclusive minus direct-child time is an attribution estimate; recursion
% and profiler overhead can affect it. Keep raw inclusive time as well.
F=table(name,calls,total,self,'VariableNames',{'functionName','calls','inclusiveMs','selfEstimateMs'});
F=sortrows(F,'selfEstimateMs','descend');
end
function k=sampleIndex(t,ti,N)
k=find(abs(t(1:min(numel(t),N))-ti)<1e-7,1,'first');assert(~isempty(k)&&ti>0,'No exact logged sample.');
end
function z=entry(v,k)
if iscell(v),z=v{k};else,z=v(k);end
end
function v=numfield(s,n)
v=NaN;if isfield(s,n)&&isnumeric(s.(n))&&isscalar(s.(n)),v=double(s.(n));end
end
function v=getfieldOr(s,n,d)
v=d;if isfield(s,n),v=s.(n);end
end
function yes=sameProof(a,b)
yes=isstruct(a)&&isstruct(b)&&isequaln(a.observedKeys,b.observedKeys)&& ...
 isequaln(a.C.certificateThrust,b.C.certificateThrust)&&isequaln(a.C.angularCertificate,b.C.angularCertificate);
end
function v=empirical(x,p)
x=sort(x(:));v=x(max(1,ceil(p*numel(x))));
end
