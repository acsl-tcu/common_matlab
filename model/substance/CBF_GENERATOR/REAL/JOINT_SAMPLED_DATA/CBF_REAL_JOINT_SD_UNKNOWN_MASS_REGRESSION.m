function report=CBF_REAL_JOINT_SD_UNKNOWN_MASS_REGRESSION(logFile,massInterval,timeRange,errorBounds)
% Fixed recorded input/certificate audit, NOT a changed-mass flight replay.
% Explicit mass interval supplied by caller; no mass truth read from plant.
% No MAT autosave. Error bounds are optional theoretical/trial radii, not
% automatically justified by the EKF covariance.
if nargin<3,timeRange=[-Inf Inf];end
if nargin<4,errorBounds=zeros(6,1);end
validateattributes(massInterval,{'numeric'},{'vector','numel',2,'positive','real','finite'});assert(massInterval(1)<=massInterval(2));
validateattributes(timeRange,{'numeric'},{'vector','numel',2,'real'});assert(timeRange(1)<=timeRange(2));
validateattributes(errorBounds,{'numeric'},{'vector','numel',6,'nonnegative','finite','real'});
folder=fileparts(mfilename('fullpath'));addpath(folder,fullfile(folder,'GENERATED'),'-begin');
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'CBFJointSD:MassGenerated','Run generator first.');
S=load(logFile,'log');D=S.log.Data;a=D.agent(1);c=a.controller.result;t=D.t(:);
rows=struct('time',{},'member',{},'holdSuccessor',{},'pointMassHold',{},'minHold',{},'minSuccessor',{},'auditMs',{},'nominalMass',{},'estimatedMass',{});
issues=struct('time',{},'identifier',{},'message',{});skipped=0;prefix=0;
for k=1:min(numel(t),numel(c))
 if t(k)<timeRange(1)||t(k)>timeRange(2),continue;end
 if iscell(c),z=c{k};else,z=c(k);end
 if ~isstruct(z)||~isfield(z,'cbf')||~isstruct(z.cbf)||~all(isfield(z.cbf,{'success','candidateCertificate','certificateState19','modelSource'}))||~z.cbf.success||~isstruct(z.cbf.candidateCertificate),skipped=skipped+1;continue;end
 try
  ctx=z.cbf.candidateCertificate;G=ctx.C.angularCertificate;
  if G.active&&isfield(G,'hasPrefix')&&G.hasPrefix&&G.prefixIndex<=G.obstacleCertificate.N,prefix=prefix+1;continue;end
  x=z.cbf.certificateState19(:);u=z.input(:);m=ctx.physicalParameters(6);
  tm=tic;B=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',x,u,ctx,massInterval,errorBounds);ms=1000*toc(tm);
  Z=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',x,u,ctx,[m;m],zeros(6,1));
  rows(end+1)=struct('time',t(k),'member',B.membershipSufficient,'holdSuccessor',B.commonInputSufficient,'pointMassHold',Z.commonInputSufficient, ...
   'minHold',min(B.holdRows),'minSuccessor',min(B.successorRows),'auditMs',ms,'nominalMass',m,'estimatedMass',z.cbf.modelSource.liveEstimatedPayloadMass); %#ok<AGROW>
 catch ME
  issues(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('rows',struct2table(rows),'errors',struct2table(issues),'skipped',skipped,'prefixExcluded',prefix, ...
 'massInterval',massInterval(:),'stateErrorBounds',errorBounds(:),'robustForwardInvarianceCertified',false);
fprintf('[CBF UNKNOWN MASS] interval=[%.9g, %.9g] kg, terminal=%d, prefixExcluded=%d, skipped=%d, errors=%d\n',massInterval(1),massInterval(2),numel(rows),prefix,skipped,numel(issues));
if ~isempty(rows),R=report.rows;fprintf('pointMassHold=%d/%d, intervalMember=%d/%d, intervalHoldSuccessor=%d/%d, medianAuditMs=%.6g\n',nnz(R.pointMassHold),height(R),nnz(R.member),height(R),nnz(R.holdSuccessor),height(R),median(R.auditMs));end
if ~isempty(issues),disp(report.errors);end
end
