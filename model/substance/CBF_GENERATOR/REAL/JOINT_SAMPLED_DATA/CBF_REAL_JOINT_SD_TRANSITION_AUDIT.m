function report=CBF_REAL_JOINT_SD_TRANSITION_AUDIT(logFile,timeRange)
% Offline audit of existing MATLAB logs. No generated MAT files or changes
% to the control loop. Run from the project root after regenerating.
% report.details retains both endpoint certificate rows and plane values.
if nargin<2,timeRange=[-Inf Inf];end
validateattributes(timeRange,{'numeric'},{'real','vector','numel',2});
assert(timeRange(1)<=timeRange(2),'CBFJointSD:AuditRange','Invalid time range.');
folder=fileparts(mfilename('fullpath'));
addpath(folder,fullfile(folder,'GENERATED'),fullfile(folder,'..','..','..'),'-begin');
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'CBFJointSD:AuditGenerated','Run the generator before the audit.');
S=load(logFile,'log');D=S.log.Data;agent=D.agent(1);t=D.t(:);r=agent.controller.result;
rows=struct('time',{},'phase',{},'idealValid',{},'observedValid',{}, ...
 'idealMin',{},'observedMin',{},'idealObstacleMin',{},'observedObstacleMin',{}, ...
 'observedWorstRow',{},'positionDifference',{},'velocityDifference',{},'maxIntegrationResidual',{});
details={};skipped=0;errors=struct('time',{},'identifier',{},'message',{});
for k=1:min(numel(r),numel(t))-1
 if t(k)<timeRange(1)||t(k)>timeRange(2),continue;end
 a=entry(r,k);b=entry(r,k+1);
 if ~isstruct(a)||~isstruct(b)||~all(isfield(a,{'cbf','x','input'}))||~isfield(b,'x')||~isstruct(a.cbf)|| ...
    ~all(isfield(a.cbf,{'candidateCertificate','success','input'}))||~a.cbf.success||isempty(a.cbf.candidateCertificate)
  skipped=skipped+1;continue;
 end
 if isfield(a.cbf,'modelSource')&&a.cbf.modelSource.useTrueState==1
  if ~isfield(b,'cbf')||~isstruct(b.cbf)||~isfield(b.cbf,'certificateState19')||~isfield(b.cbf,'modelSource')||b.cbf.modelSource.useTrueState~=1,skipped=skipped+1;continue;end
 end
 C=a.cbf.candidateCertificate;
 if abs(t(k+1)-t(k)-C.C.H)>1e-7||~isequal(a.input(:),a.cbf.input(:))||numel(a.x)~=19||numel(b.x)~=19
  skipped=skipped+1;continue;
 end
 try
  q=CBF_REAL_JOINT_SD_FILTER('audit_transition',certificateState(a),a.input,C,certificateState(b));
  [mn,ix]=min(q.observedMargins);
  d=q.stateDifference;
  rows(end+1)=struct('time',t(k),'phase',q.phase,'idealValid',q.idealValid,'observedValid',q.observedValid, ...
   'idealMin',min(q.idealMargins),'observedMin',mn,'idealObstacleMin',minOrNaN(q.idealMargins(6:end)), ...
   'observedObstacleMin',minOrNaN(q.observedMargins(6:end)),'observedWorstRow',ix, ...
   'positionDifference',norm(d(13:15)),'velocityDifference',norm(d(16:18)), ...
   'maxIntegrationResidual',max(q.integrationResidual)); %#ok<AGROW>
  details{end+1}=q; %#ok<AGROW>
 catch ME
  errors(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('summary',struct2table(rows),'details',{details},'errors',struct2table(errors),'skipped',skipped);
if isempty(rows),fprintf('[CBF TRANSITION AUDIT] No eligible transitions. Errors=%d, skipped=%d\n',numel(errors),skipped);return;end
T=report.summary;
fprintf('[CBF TRANSITION AUDIT] transitions=%d, ideal invalid=%d, observed invalid=%d, errors=%d, skipped=%d\n', ...
 height(T),nnz(~T.idealValid),nnz(~T.observedValid),numel(errors),skipped);
disp(T(~T.idealValid|~T.observedValid,:));
if ~isempty(errors),disp(report.errors);end
end
function z=entry(a,k)
if iscell(a),z=a{k};else,z=a(k);end
end
function z=minOrNaN(x)
if isempty(x),z=NaN;else,z=min(x);end
end

function x=certificateState(a)
if isfield(a,'cbf')&&isstruct(a.cbf)&&isfield(a.cbf,'certificateState19'),x=a.cbf.certificateState19(:);else,x=a.x(:);end
end
