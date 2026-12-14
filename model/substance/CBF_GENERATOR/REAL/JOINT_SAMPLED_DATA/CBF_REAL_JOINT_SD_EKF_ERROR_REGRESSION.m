function report=CBF_REAL_JOINT_SD_EKF_ERROR_REGRESSION(logFile,timeRange,risk,method)
% Replay recorded P and actual CBF centers. The EKF state is read from the
% saved object; if unavailable, report the error instead of guessing it.
% No physical truth or future observations are used. No MAT autosave.
if nargin<2,timeRange=[-Inf Inf];end
if nargin<3,risk=.01;end % explicitly illustrative PER-SAMPLE risk
if nargin<4,method='gaussian';end
validateattributes(timeRange,{'numeric'},{'vector','numel',2,'real'});assert(timeRange(1)<=timeRange(2));
validateattributes(risk,{'numeric'},{'scalar','real','finite','>',0,'<',1});
folder=fileparts(mfilename('fullpath'));addpath(folder,'-begin');
S=load(logFile,'log');D=S.log.Data;a=D.agent(1);c=a.controller.result;e=a.estimator.result;t=D.t(:);
% Use generated audit only if already available. No generation or filter
% evaluation in production; this is entirely offline diagnostic code.
gen=fullfile(folder,'GENERATED');if isfolder(gen),addpath(gen,'-begin');end
hasAudit=exist('CBF_REAL_JOINT_SD_FILTER','file')==2;
rows=struct('time',{},'stateBox',{},'initialRadius',{},'endRadius',{},'terminal',{},'conditionalHoldTest',{},'minHold',{},'minSuccessor',{},'mapMs',{},'propagateMs',{});
issues=struct('time',{},'identifier',{},'message',{});skipped=0;
for k=1:min([numel(c),numel(e),numel(t)])
 if t(k)<timeRange(1)||t(k)>timeRange(2),continue;end
 z=entry(c,k);v=entry(e,k);
 if ~isstruct(z)||~isfield(z,'cbf')||~isstruct(z.cbf)||~all(isfield(z.cbf,{'success','candidateCertificate'}))||~z.cbf.success||~isstruct(z.cbf.candidateCertificate)||~isstruct(v)||~all(isfield(v,{'P','state'})),skipped=skipped+1;continue;end
 try
  if isfield(z.cbf,'modelSource')&&z.cbf.modelSource.useTrueState==1,skipped=skipped+1;continue;end
  ctx=z.cbf.candidateCertificate;p=ctx.physicalParameters;
  assert(isequal(string(v.state.list(:)),["p";"q";"v";"w";"pL";"vL";"pT";"wL";"mL"])&&isequal(double(v.state.num_list(:)),[3;3;3;3;3;3;3;3;1]),'CBFJointSD:EKFLogOrder','Unexpected saved EKF coordinate order.');
  x=v.state.get();tm=tic;B=CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS('covariance',x,z.x,v.P,p,risk,method);mapMs=1000*toc(tm);
  tm=tic;F=CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS('propagate',z.x,z.input,p,ctx.C.H,B.reducedRadius);propMs=1000*toc(tm);
  G=ctx.C.angularCertificate;terminal=~(G.active&&G.hasPrefix)||G.prefixIndex>G.obstacleCertificate.N;
  test=NaN;minH=NaN;minS=NaN;
  if terminal&&hasAudit
   H=CBF_REAL_JOINT_SD_FILTER('robust_terminal_hold',z.x,z.input,ctx,B.certificateRadius);
   test=double(H.commonInputSufficient);minH=min(H.holdRows);minS=min(H.successorMembershipRows);
  end
  rows(end+1)=struct('time',t(k),'stateBox',B.stateBox(:).','initialRadius',B.certificateRadius(:).','endRadius',F.certificateEndRadius(:).', ...
   'terminal',terminal,'conditionalHoldTest',test,'minHold',minH,'minSuccessor',minS,'mapMs',mapMs,'propagateMs',propMs); %#ok<AGROW>
 catch ME
  issues(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('rows',struct2table(rows),'errors',struct2table(issues),'skipped',skipped,'riskPerSample',risk,'method',char(method), ...
 'covarianceDominanceEstablished',false,'robustForwardInvarianceCertified',false);
fprintf('[CBF EKF THEORY AUDIT] rows=%d skipped=%d errors=%d riskPerSample=%.9g method=%s\n',numel(rows),skipped,numel(issues),risk,char(method));
if ~isempty(rows)
 R=report.rows;fprintf('Conditional terminal tests: %d/%d (not a safety claim)\n',nnz(R.conditionalHoldTest==1),nnz(isfinite(R.conditionalHoldTest)));
 disp(array2table([median(R.initialRadius,1);max(R.initialRadius,[],1)],'VariableNames',{'pG','vG','attitude','cableAngle','qdot','momentum'},'RowNames',{'median','max'}));
 fprintf('Median offline map %.6g ms, propagation %.6g ms\n',median(R.mapMs),median(R.propagateMs));
end
if ~isempty(issues),disp(report.errors(1:min(5,height(report.errors)),:));end
end
function z=entry(a,k)
if iscell(a),z=a{k};else,z=a(k);end
end
