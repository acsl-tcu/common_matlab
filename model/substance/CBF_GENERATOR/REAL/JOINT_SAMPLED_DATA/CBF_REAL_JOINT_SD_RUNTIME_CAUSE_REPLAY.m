function report=CBF_REAL_JOINT_SD_RUNTIME_CAUSE_REPLAY(logFile,times,repeats,fixedWork)
% Offline timing replay of identical CURRENT snapshots. No plant/EKF/HLC
% modification, no use of later observations, no live input or MAT autosave.
% First call is not necessarily cold (MATLAB/JIT/cache state is external).
if nargin<2||isempty(times),times=[15.950 15.975 19.600 22.875 22.900 22.925 23.650 24.325 40.425 62.125];end
if nargin<3,repeats=12;end
if nargin<4,fixedWork=false;end
validateattributes(fixedWork,{'logical'},{'scalar'});
validateattributes(times,{'numeric'},{'vector','real','finite','nonempty'});
validateattributes(repeats,{'numeric'},{'scalar','integer','>=',2});
folder=fileparts(mfilename('fullpath'));addpath(folder,fullfile(folder,'GENERATED'),'-begin');
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'Generate the current source first.');
L=load(logFile,'log');D=L.log.Data;a=D.agent(1);t=D.t(:);c=a.controller.result;s=a.sensor.result;
N=min([numel(t),numel(c),numel(s)]);t=t(1:N);
rows=struct([]);issues=struct('time',{},'identifier',{},'message',{});
for ti=times(:).'
 try
  k=find(abs(t-ti)<1e-7,1,'first');assert(~isempty(k)&&k>1,'No exact saved snapshot.');
  z=entry(c,k);prev=entry(c,k-1);sen=entry(s,k);
  b=z.cbf;ctx=prev.cbf.candidateCertificate;
  ctx.C.offlineFixedWorkReplay=fixedWork;
  assert(b.success&&prev.cbf.success&&abs(t(k)-t(k-1)-ctx.C.H)<1e-7,'Adjacent certified samples required.');
  assert(abs(sen.cbfSensorTime-t(k))<1e-7,'Sensor snapshot time mismatch.');
  assert(isequal(ctx.physicalParameters,b.candidateCertificate.physicalParameters),'Model changed.');
  assert(numel(z.xd)==28&&numel(b.certificateState19)==19&&numel(prev.input)==4,'Snapshot incomplete.');
  settings=struct('referenceJet',z.xd(:));
  if b.modelSource.useTrueState==1,settings.objectiveStateVector=z.x(:);end
  elapsed=nan(repeats,1);admission=elapsed;selection=elapsed;residual=elapsed;qp=elapsed;calls=elapsed;delta=elapsed;success=false(repeats,1);sameProof=false(repeats,1);minGate=elapsed;firstU=[];firstProof=[];sameFirstInput=false(repeats,1);sameFirstProof=false(repeats,1);
  for j=1:repeats
   clock=tic;
   [u,next,info]=CBF_REAL_JOINT_SD_FILTER('step',b.certificateState19(:),b.nominalRaw(:),ctx.physicalParameters,sen.cbfObservedWorld,sen.cbfSensorReport,settings,ctx,prev.input(:));
   elapsed(j)=1000*toc(clock);success(j)=info.success;
   admission(j)=getscalar(info,'admissionMs');selection(j)=getscalar(info,'inputSelectionMs');residual(j)=getscalar(info,'residualSetupMs');qp(j)=getscalar(info,'qpSolveMs');calls(j)=getscalar(info,'qpCalls');
   if info.success
    delta(j)=norm(u(:)-z.input(:),inf);minGate(j)=min([info.stageValues(:);info.holdLowerBounds(:);info.successorRows(:)]);
    sameProof(j)=sameCertificate(next,b.candidateCertificate);
    if isempty(firstU),firstU=u(:);firstProof=next;end
    sameFirstInput(j)=isequaln(u(:),firstU);sameFirstProof(j)=sameCertificate(next,firstProof);
   end
  end
  q=struct('time',t(k),'observedParts',b.observedParts,'modified',logical(b.modified),'loggedCBFMs',b.elapsedMs, ...
   'firstReplayMs',elapsed(1),'medianRepeatMs',median(elapsed(2:end)),'maximumRepeatMs',max(elapsed(2:end)), ...
   'firstAdmissionMs',admission(1),'medianAdmissionMs',median(admission(2:end)), ...
   'firstSelectionMs',selection(1),'medianSelectionMs',median(selection(2:end)), ...
   'firstResidualMs',residual(1),'medianResidualMs',median(residual(2:end)), ...
   'firstQpMs',qp(1),'medianQpMs',median(qp(2:end)),'maxQpCalls',max(calls), ...
   'successCount',nnz(success),'sameFirstInputCount',nnz(sameFirstInput),'sameFirstProofCount',nnz(sameFirstProof),'sameLoggedInputCount',nnz(delta<=1e-9), ...
   'sameLoggedProofCount',nnz(sameProof),'maxInputDifference',max(delta,[],'omitnan'),'minGate',min(minGate,[],'omitnan'));
  rows=[rows;q]; %#ok<AGROW>
 catch ME
  issues(end+1)=struct('time',ti,'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('rows',struct2table(rows),'errors',struct2table(issues),'repeats',repeats,'fixedWork',fixedWork, ...
 'scope','Offline identical-current-snapshot diagnostic; wall-clock optional optimizer limits may change selected inputs; not WCET or robust safety proof.');
fprintf('[CBF RUNTIME CAUSE REPLAY] snapshots=%d errors=%d repetitions=%d\n',numel(rows),numel(issues),repeats);
disp(report.rows);if ~isempty(issues),disp(report.errors);end
end
function z=entry(v,k)
if iscell(v),z=v{k};else,z=v(k);end
end
function v=getscalar(s,n)
v=NaN;if isfield(s,n)&&isnumeric(s.(n))&&isscalar(s.(n)),v=double(s.(n));end
end
function yes=sameCertificate(a,b)
% Compare proof data, not timers/options/diagnostic strings.
A=a.C.angularCertificate;B=b.C.angularCertificate;
yes=isequaln(a.observedKeys,b.observedKeys)&&isequaln(a.C.certificateThrust,b.C.certificateThrust)&&isequaln(A,B);
end
