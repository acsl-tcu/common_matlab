function varargout=CBF_REAL_JOINT_ZOH_INVARIANCE_LIFECYCLE(action,varargin)
switch char(action)
 case 'prepare',[varargout{1:3}]=prepare(varargin{:});
 case 'profile',[varargout{1:2}]=profile(varargin{:});
 case 'evaluator',varargout={[]}; % original physical ZOH RHS, no replacement
 case 'commit',[varargout{1:3}]=commit(varargin{:});
 otherwise,error('CBFJointZOH:Lifecycle','Unsupported lifecycle action.');
end
end
function [cfg,result,bypass]=prepare(cfg,result,nominalInput,stateVector,referenceJet,phase,~)
bypass=~strcmp(char(phase),'f');
if bypass
 cfg.jointZohCertificateCache=[];cfg.jointZoh.referenceJet=[];appliedInput=min(cfg.jointZoh.inputUpperBound,max(cfg.jointZoh.inputLowerBound,nominalInput(:)));
 result.cbf=struct('cbfId',cfg.cbfId,'success',true,'status','JOINT_BYPASS_NON_FLIGHT','nominal',nominalInput(:),'input',appliedInput,'modified',any(appliedInput~=nominalInput(:)),'nominalFeasible',all(appliedInput==nominalInput(:)),'maxViolation',0,'stageValues',[],'observedParts',0,'elapsedMs',0,'sampledDataObstacleCertified',false,'recursiveFeasibilityCertified',false,'appliedWithoutCertificate',false);
 result.input=appliedInput;result.x=stateVector;result.xd=referenceJet;result.cbfId=cfg.cbfId;
else
 assert(numel(referenceJet)==28&&all(isfinite(referenceJet(:))),'CBFJointZOH:Reference');cfg.jointZoh.referenceJet=referenceJet(:);
end
end
function [inputProfile,info]=profile(cfg,info,appliedInput,phase)
if strcmp(phase,'f')
 assert(info.success&&isfield(info,'candidateCertificate')&&isequal(info.input,appliedInput(:)),'CBFJointZOH:AppliedCandidate');
end
inputProfile=CBF_REAL_INPUT_PROFILE('zoh',appliedInput,cfg.dt);
end
function [cfg,info,lastAppliedInput]=commit(cfg,info,inputProfile,phase,~)
lastAppliedInput=CBF_REAL_INPUT_PROFILE('eval',inputProfile,inputProfile.dt);
if strcmp(phase,'f')
 cfg.jointZohCertificateCache=info.candidateCertificate;info=rmfield(info,'candidateCertificate');
else,cfg.jointZohCertificateCache=[];end
cfg.jointZoh.referenceJet=[];
end
