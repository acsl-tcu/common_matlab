function varargout=CBF_REAL_JOINT_SAMPLED_DATA_LIFECYCLE(action,varargin)
switch char(action)
 case 'prepare',[varargout{1:3}]=prepare(varargin{:});
 case 'profile',[varargout{1:2}]=profile(varargin{:});
 case 'evaluator',varargout={[]}; % existing physical ZOH plant RHS
 case 'commit',[varargout{1:3}]=commit(varargin{:});
 otherwise,error('CBFJointSD:Lifecycle','Unsupported lifecycle action.');
end
end
function [cfg,result,bypass]=prepare(cfg,result,nominalInput,stateVector,referenceJet,phase,lastAppliedInput)
startTime=tic;bypass=~strcmp(char(phase),'f');
if bypass
 % Keep precomputed parameter-only data; discard observed-set certificate.
 cfg.jointSampledDataContext=cfg.jointSampledDataInitialContext;cfg.jointZoh.referenceJet=[];
 cfg.jointSampledDataPreviousInput=[];
 appliedInput=min(cfg.jointZoh.inputUpperBound,max(cfg.jointZoh.inputLowerBound,nominalInput(:)));
 result.cbf=struct('cbfId',cfg.cbfId,'success',true,'status','JOINT_SD_BYPASS_NON_FLIGHT','nominal',nominalInput(:),'input',appliedInput,'modified',any(appliedInput~=nominalInput(:)),'nominalFeasible',all(appliedInput==nominalInput(:)),'maxViolation',0,'stageValues',[],'observedParts',0,'elapsedMs',0,'cbfOnlyMs',0,'sampledDataObstacleCertified',false,'recursiveFeasibilityCertified',false,'appliedWithoutCertificate',false);
 result.input=appliedInput;result.x=stateVector;result.xd=referenceJet;result.cbfId=cfg.cbfId;
else
 assert(numel(referenceJet)==28&&all(isfinite(referenceJet(:))),'CBFJointSD:Reference','The reference jet must contain 28 finite real values.');
 cfg.jointZoh.referenceJet=referenceJet(:);cfg.jointSampledDataPreviousInput=lastAppliedInput(:);cfg.jointSampledDataPrepareMs=1000*toc(startTime);
end
end
function [inputProfile,info]=profile(cfg,info,appliedInput,phase)
startTime=tic;
if strcmp(phase,'f'),assert(info.success&&isfield(info,'candidateCertificate')&&isequal(info.input,appliedInput(:)),'CBFJointSD:AppliedCandidate','The applied input must match the certified candidate.');end
inputProfile=CBF_REAL_INPUT_PROFILE('zoh',appliedInput,cfg.dt);
if strcmp(phase,'f'),info.profileMs=1000*toc(startTime);info.elapsedMs=info.elapsedMs+info.profileMs;info.cbfOnlyMs=info.elapsedMs;info.deadlineExceeded=info.elapsedMs>1000*cfg.dt;end
end
function [cfg,info,lastAppliedInput]=commit(cfg,info,inputProfile,phase,~)
startTime=tic;lastAppliedInput=CBF_REAL_INPUT_PROFILE('eval',inputProfile,inputProfile.dt);
if strcmp(phase,'f')
 assert(info.success&&isequal(lastAppliedInput,info.input),'CBFJointSD:CommittedInput','The committed input must match the certified input.');
 cfg.jointSampledDataContext=info.candidateCertificate;info=rmfield(info,'candidateCertificate');
else,cfg.jointSampledDataContext=cfg.jointSampledDataInitialContext;end
cfg.jointZoh.referenceJet=[];cfg.jointSampledDataPreviousInput=[];
if strcmp(phase,'f'),info.commitMs=1000*toc(startTime);info.elapsedMs=info.elapsedMs+info.commitMs;info.cbfOnlyMs=info.elapsedMs;info.deadlineExceeded=info.elapsedMs>1000*cfg.dt;end
end
