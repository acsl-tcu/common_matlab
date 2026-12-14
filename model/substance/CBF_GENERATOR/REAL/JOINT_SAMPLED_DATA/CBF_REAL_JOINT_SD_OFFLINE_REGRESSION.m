function report=CBF_REAL_JOINT_SD_OFFLINE_REGRESSION(logFile,timeRange,errorBounds)
% Fixed candidate regression on recorded states. No closed-loop replay,
% future observation, re-optimization, runtime mutation or MAT autosave.
% The three archived templates are generated in a temporary folder ONLY.
if nargin<2,timeRange=[-Inf Inf];end
if nargin<3,errorBounds=[1e-4;1e-4;1e-4;1e-4;1e-4;1e-5];end
validateattributes(timeRange,{'numeric'},{'real','vector','numel',2});
validateattributes(errorBounds,{'numeric'},{'real','finite','nonnegative','vector','numel',6});
assert(timeRange(1)<=timeRange(2),'CBFJointSD:AuditRange','Invalid time range.');
folder=fileparts(mfilename('fullpath'));addpath(folder,fullfile(folder,'GENERATED'),'-begin');
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'CBFJointSD:AuditGenerated','Run the generator first.');
tmp=tempname;mkdir(tmp);addpath(tmp,'-begin');cleanup=onCleanup(@()removeAuditFolder(tmp)); %#ok<NASGU>
versions={'MILESTONE02','DIRECT','PACKED'};names=cell(1,4);
source=fileread(fullfile(folder,'CBF_REAL_JOINT_SD_FILTER_SOURCE.m'));
% Copy exactly the same offline harness into each archived version. Their
% own local membership / candidate row functions remain unchanged.
idx=strfind(source,'function out=fixedInputRegression(');assert(isscalar(idx));
stop=strfind(source,'function v=robustCableDotUpper(');assert(isscalar(stop)&&stop>idx);harness=source(idx:stop-1);
for k=1:3
 name=['CBF_SD_ARCHIVE_',versions{k}];names{k}=name;
 txt=fileread(fullfile(folder,'OFFLINE_REFERENCE',[versions{k},'_FILTER_SOURCE.txt']));
 txt=strrep(txt,'CBF_REAL_JOINT_SD_FILTER_SOURCE(action,varargin)',[name,'(action,varargin)']);
 anchor=' case ''audit_transition'',varargout={auditCommittedTransition(varargin{:})};';
 assert(contains(txt,anchor),'CBFJointSD:ArchiveSignature','Archive lacks expected dispatcher.');
 txt=strrep(txt,anchor,[anchor,newline,' case ''fixed_input_regression'',varargout={fixedInputRegression(varargin{:})};']);
 % char conversion avoids MATLAB string-array concatenation in fwrite.
 txt=[char(txt),newline,harness];f=fopen(fullfile(tmp,[name,'.m']),'w','n','UTF-8');assert(f>=0);fwrite(f,txt,'char');fclose(f);
end
names{4}='CBF_REAL_JOINT_SD_FILTER';rehash;
S=load(logFile,'log');D=S.log.Data;agent=D.agent(1);r=agent.controller.result;t=D.t(:);
rowTemplate=struct('time',0,'terminal',false,'candidateCount',0,'maxBatchDelta',0,'maxScalarDelta',0,'membershipDelta',0, ...
 'batchSignMismatch',0,'scalarSignMismatch',0,'currentBatchScalarMismatch',0,'membershipMismatch',false, ...
 'archiveBatchMs',zeros(1,4),'archiveScalarMs',zeros(1,4),'robustMemberTrial',false,'robustHoldZero',false,'robustHoldTrial',false, ...
 'robustMinimumHold',NaN,'robustMinimumSuccessor',NaN);
rows=repmat(rowTemplate,0,1);issues=struct('time',{},'identifier',{},'message',{});skipped=0;robustRows=struct('time',{},'holdZero',{},'holdTrial',{},'minimumHold',{},'minimumSuccessor',{});
for k=2:min(numel(r),numel(t))
 if t(k)<timeRange(1)||t(k)>timeRange(2),continue;end
 a=entry(r,k);b=entry(r,k-1);
 if ~eligible(a)||~eligible(b),skipped=skipped+1;continue;end
 curr=a.cbf.candidateCertificate;prev=b.cbf.candidateCertificate;
 xSafety=certificateState(a);
 if abs(t(k)-t(k-1)-curr.C.H)>1e-7||~isequal(curr.physicalParameters,prev.physicalParameters),skipped=skipped+1;continue;end
 try
  % The selected terminal proof may be audited even on admission ticks;
  % fixed-input parity excludes all certificate admission/rebuild events.
  if terminalContext(curr)
   h0=feval(names{4},'robust_terminal_hold',xSafety,a.input,curr,zeros(6,1));
   h1=feval(names{4},'robust_terminal_hold',xSafety,a.input,curr,errorBounds);
   robustRows(end+1)=struct('time',t(k),'holdZero',h0.commonInputSufficient,'holdTrial',h1.commonInputSufficient, ...
    'minimumHold',min(h1.holdRows),'minimumSuccessor',min(h1.successorMembershipRows)); %#ok<AGROW>
  end
  if a.cbf.admissionAttempted||a.cbf.recertificationAttempted||~isequal(prev.observedKeys,curr.observedKeys),skipped=skipped+1;continue;end
  if ~isequal(a.input(:),a.cbf.input(:)),skipped=skipped+1;continue;end
  p=prev.C.p;nom=a.cbf.nominalRaw(:);u=a.input(:);up=b.input(:);
  % All versions see the exact same coordinates. These are probes, not
  % candidate restrictions in the real optimizer. No route knowledge.
  U=[u,nom,up,.5*(u+nom),.5*(u+up)];
  U=U(:,all(isfinite(U),1)&U(1,:)>=p.Tmin&U(1,:)<=p.Tmax&all(abs(U(2:4,:))<=p.tauMax,1));
  U=unique(U.','rows','stable').';if isempty(U),skipped=skipped+1;continue;end
  T=proofThrust(curr);F=cell(1,4);
  for j=1:4,F{j}=feval(names{j},'fixed_input_regression',xSafety,prev,a.xd,nom,up,U,T);end
  z=rowTemplate;z.time=t(k);z.terminal=terminalContext(prev);z.candidateCount=size(U,2);
  for j=1:4
   q=F{j};ref=F{1};z.maxBatchDelta=max(z.maxBatchDelta,max(abs([q.g(:)-ref.g(:);q.h(:)-ref.h(:)])));
   z.maxScalarDelta=max(z.maxScalarDelta,max(abs([q.scalarG(:)-ref.scalarG(:);q.scalarH(:)-ref.scalarH(:)])));
   z.membershipDelta=max(z.membershipDelta,max(abs(q.membership-ref.membership)));
   z.batchSignMismatch=z.batchSignMismatch+nnz(q.feasible~=ref.feasible);z.scalarSignMismatch=z.scalarSignMismatch+nnz(q.scalarFeasible~=ref.scalarFeasible);
   z.membershipMismatch=z.membershipMismatch||(q.membershipValid~=ref.membershipValid);
   z.archiveBatchMs(j)=q.batchMs;z.archiveScalarMs(j)=q.scalarMs;
  end
  z.currentBatchScalarMismatch=nnz(F{4}.feasible~=F{4}.scalarFeasible);
  if terminalContext(prev),m=feval(names{4},'robust_terminal_membership',xSafety,prev,errorBounds);z.robustMemberTrial=m.robustMembershipSufficient;end
  if terminalContext(curr),z.robustHoldZero=h0.commonInputSufficient;z.robustHoldTrial=h1.commonInputSufficient;z.robustMinimumHold=min(h1.holdRows);z.robustMinimumSuccessor=min(h1.successorMembershipRows);end
  rows(end+1)=z; %#ok<AGROW>
 catch ME
  issues(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('versions',{{'MILESTONE02','DIRECT','PACKED','CURRENT'}},'rows',struct2table(rows), ...
 'robustTerminalRows',struct2table(robustRows),'errors',struct2table(issues),'skipped',skipped,'errorBounds',errorBounds(:));
if isempty(rows),fprintf('[CBF FIXED REGRESSION] No comparable rows, skipped=%d, errors=%d\n',skipped,numel(issues));else
 R=report.rows;fprintf('[CBF FIXED REGRESSION] ticks=%d, probes=%d, batchMismatch=%d, scalarMismatch=%d, currentBatchScalarMismatch=%d, membershipMismatch=%d\n',height(R),sum(R.candidateCount),sum(R.batchSignMismatch),sum(R.scalarSignMismatch),sum(R.currentBatchScalarMismatch),nnz(R.membershipMismatch));
 fprintf('[CBF FIXED REGRESSION] max batch delta=%.9g, scalar=%.9g, membership=%.9g\n',max(R.maxBatchDelta),max(R.maxScalarDelta),max(R.membershipDelta));
 disp(R(R.batchSignMismatch>0|R.scalarSignMismatch>0|R.currentBatchScalarMismatch>0|R.membershipMismatch,:));
end
if ~isempty(robustRows),T=report.robustTerminalRows;fprintf('[CBF ROBUST HOLD] terminal=%d, zero=%d, trial=%d\n',height(T),nnz(T.holdZero),nnz(T.holdTrial));end
if ~isempty(issues),disp(report.errors);end
end
function z=entry(a,k)
if iscell(a),z=a{k};else,z=a(k);end
end
function ok=eligible(a)
ok=isstruct(a)&&all(isfield(a,{'cbf','x','xd','input'}))&&isstruct(a.cbf)&&all(isfield(a.cbf,{'candidateCertificate','success','nominalRaw','input','admissionAttempted','recertificationAttempted'}))&&a.cbf.success&&isstruct(a.cbf.candidateCertificate)&&numel(a.x)==19&&numel(a.xd)==28&&numel(a.input)==4;
end
function ok=terminalContext(ctx)
G=ctx.C.angularCertificate;ok=~(G.active&&G.hasPrefix)||G.prefixIndex>G.obstacleCertificate.N;
end
function T=proofThrust(ctx)
G=ctx.C.angularCertificate;T=ctx.C.certificateThrust;if G.active&&G.hasPrefix,T=G.obstacleCertificate.T;end
end
function removeAuditFolder(folder)
clear CBF_SD_ARCHIVE_MILESTONE02 CBF_SD_ARCHIVE_DIRECT CBF_SD_ARCHIVE_PACKED
rmpath(folder);if isfolder(folder),rmdir(folder,'s');end
end

function x=certificateState(a)
if isfield(a.cbf,'certificateState19'),x=a.cbf.certificateState19(:);else,x=a.x(:);end
end
