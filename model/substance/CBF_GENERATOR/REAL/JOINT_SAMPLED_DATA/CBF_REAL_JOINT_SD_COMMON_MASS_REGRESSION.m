function report=CBF_REAL_JOINT_SD_COMMON_MASS_REGRESSION(logFile,massInterval,timeRange,errorBounds)
% Offline experiment: same recorded state, actual input and selected planes.
% Compare own-model successor versus a SINGLE invariant terminal family.
% Try a finite set of proof thrusts; failure is not an infeasibility proof.
% Do not substitute a witness into the flight or use simulator mass truth.
if nargin<3,timeRange=[-Inf Inf];end
if nargin<4,errorBounds=zeros(6,1);end
validateattributes(massInterval,{'numeric'},{'vector','numel',2,'positive','finite','real'});massInterval=double(massInterval(:));assert(massInterval(1)<=massInterval(2));
validateattributes(timeRange,{'numeric'},{'vector','numel',2,'real'});assert(timeRange(1)<=timeRange(2));
validateattributes(errorBounds,{'numeric'},{'vector','numel',6,'nonnegative','finite','real'});errorBounds=double(errorBounds(:));
folder=fileparts(mfilename('fullpath'));addpath(folder,fullfile(folder,'GENERATED'),'-begin');
assert(exist('CBF_REAL_JOINT_SD_FILTER','file')==2,'CBFJointSD:MassGenerated','Run generator first.');
S=load(logFile,'log');D=S.log.Data;c=D.agent(1).controller.result;t=D.t(:);
rows=struct('time',{},'oldModelwiseHold',{},'commonMemberFixedT',{},'commonHoldFixedT',{},'commonJointFixedT',{}, ...
 'memberAnyT',{},'jointRecordedInputAnyT',{},'witnessTheoremAnyT',{},'genericWitnessGateAnyT',{}, ...
 'storedProofT',{},'selectedProofT',{},'witnessProofT',{},'minFixedMember',{},'minFixedSuccessor',{}, ...
 'fixedGateMs',{},'selectionMs',{},'additionalGateEvaluations',{},'nominalMass',{});
issues=struct('time',{},'identifier',{},'message',{});skipped=0;prefix=0;
for k=1:min(numel(t),numel(c))
 if t(k)<timeRange(1)||t(k)>timeRange(2),continue;end
 if iscell(c),z=c{k};else,z=c(k);end
 if ~isstruct(z)||~isfield(z,'cbf')||~isstruct(z.cbf)||~all(isfield(z.cbf,{'success','candidateCertificate','certificateState19'}))||~z.cbf.success||~isstruct(z.cbf.candidateCertificate),skipped=skipped+1;continue;end
 try
  ctx=z.cbf.candidateCertificate;G=ctx.C.angularCertificate;p=ctx.C.p;
  if G.active&&isfield(G,'hasPrefix')&&G.hasPrefix&&G.prefixIndex<=G.obstacleCertificate.N,prefix=prefix+1;continue;end
  x=z.cbf.certificateState19(:);u=z.input(:);
  old=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',x,u,ctx,massInterval,errorBounds);
  tm=tic;B=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',x,u,ctx,massInterval,errorBounds);ms=1000*toc(tm);
  % Choose proof-thrust candidates from current physical limits, not from
  % a known load or future trajectory. This is a finite OFFLINE diagnostic.
  T0=B.proofThrust;lo=max(p.Tmin,(p.m+massInterval(2))*p.g);hi=p.Tmax;
  Ts=T0;
  if lo<=hi,Ts=unique([T0,linspace(lo,hi,9)],'stable');end
  % Prefer the existing proof parameter; other candidates ordered by
  % smallest change. No claim of complete or globally optimal search.
  [~,ix]=sort(abs(Ts-T0));Ts=Ts(ix);
  memberAny=false;jointAny=false;witnessAny=false;genericWitnessAny=false;selectedT=NaN;witnessT=NaN;nEval=0;
  tm=tic;
  for j=1:numel(Ts)
   if Ts(j)==T0,A=B;else,A=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',x,u,ctx,massInterval,errorBounds,Ts(j));nEval=nEval+1;end
   memberAny=memberAny||A.membershipSufficient;
   if A.exactStateTerminalWitnessTheoremConditions
    if ~witnessAny,witnessT=Ts(j);end;witnessAny=true;
    if ~genericWitnessAny
     W=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',x,A.commonWitness,ctx,massInterval,errorBounds,Ts(j));nEval=nEval+1;
     genericWitnessAny=W.commonInputSufficient;
    end
   end
   if A.membershipSufficient&&A.commonInputSufficient,jointAny=true;selectedT=Ts(j);break;end
  end
  selectionMs=1000*toc(tm);
  rows(end+1)=struct('time',t(k),'oldModelwiseHold',old.commonInputSufficient,'commonMemberFixedT',B.membershipSufficient, ...
   'commonHoldFixedT',B.commonInputSufficient,'commonJointFixedT',B.membershipSufficient&&B.commonInputSufficient, ...
   'memberAnyT',memberAny,'jointRecordedInputAnyT',jointAny,'witnessTheoremAnyT',witnessAny,'genericWitnessGateAnyT',genericWitnessAny, ...
   'storedProofT',T0,'selectedProofT',selectedT,'witnessProofT',witnessT,'minFixedMember',min(B.membershipRows),'minFixedSuccessor',min(B.successorRows), ...
   'fixedGateMs',ms,'selectionMs',selectionMs,'additionalGateEvaluations',nEval,'nominalMass',p.ml); %#ok<AGROW>
 catch ME
  issues(end+1)=struct('time',t(k),'identifier',ME.identifier,'message',ME.message); %#ok<AGROW>
 end
end
report=struct('rows',struct2table(rows),'errors',struct2table(issues),'skipped',skipped,'prefixExcluded',prefix, ...
 'massInterval',massInterval,'stateErrorBounds',errorBounds,'outputFeedbackRecursiveFeasibilityCertified',false,'onlineFlightValidated',false);
fprintf('[CBF COMMON MASS TERMINAL] interval=[%.9g, %.9g] kg, terminal=%d, prefixExcluded=%d, skipped=%d, errors=%d\n',massInterval(1),massInterval(2),numel(rows),prefix,skipped,numel(issues));
if ~isempty(rows)
 R=report.rows;N=height(R);
 fprintf('oldModelwiseHold=%d/%d, commonMemberFixedT=%d/%d, commonHoldFixedT=%d/%d, commonJointFixedT=%d/%d\n',nnz(R.oldModelwiseHold),N,nnz(R.commonMemberFixedT),N,nnz(R.commonHoldFixedT),N,nnz(R.commonJointFixedT),N);
 fprintf('memberAnyT=%d/%d, jointRecordedInputAnyT=%d/%d, exactStateWitnessAnyT=%d/%d, genericWitnessGateAnyT=%d/%d\n',nnz(R.memberAnyT),N,nnz(R.jointRecordedInputAnyT),N,nnz(R.witnessTheoremAnyT),N,nnz(R.genericWitnessGateAnyT),N);
 fprintf('medianFixedGateMs=%.6g, medianOfflineSelectionMs=%.6g\n',median(R.fixedGateMs),median(R.selectionMs));
end
if ~isempty(issues),disp(report.errors);end
end
