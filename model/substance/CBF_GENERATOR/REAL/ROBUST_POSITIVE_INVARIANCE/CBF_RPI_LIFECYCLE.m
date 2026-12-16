function varargout=CBF_RPI_LIFECYCLE(action,varargin)
switch char(action)
 case 'prepare',[varargout{1:3}]=prepare(varargin{:});
 case 'profile',[varargout{1:2}]=profile(varargin{:});
 case 'evaluator',varargout={[]}; % original physical ZOH model
 case 'commit',[varargout{1:3}]=commit(varargin{:});
 otherwise,error('CBFRPI:Lifecycle');
end
end
function [cfg,result,bypass]=prepare(cfg,result,nominal,x,Y,phase,lastU)
bypass=~strcmp(phase,'f');D=cfg.rpi.D;
if bypass
 cfg=reset(cfg);
 u=min(D.hi,max(D.lo,nominal(:)));
 result.cbf=struct('cbfId',cfg.cbfId,'success',true,'status','RPI_NON_FLIGHT_BYPASS','nominal',nominal(:),'input',u,'modified',any(u~=nominal(:)),'nominalFeasible',all(u==nominal(:)),'maxViolation',0,'stageValues',[],'observedParts',0,'elapsedMs',0,'cbfOnlyMs',0,'sampledDataObstacleCertified',false,'recursiveFeasibilityCertified',false,'appliedWithoutCertificate',false);
 result.input=u;result.x=x;result.xd=Y;result.cbfId=cfg.cbfId;return
end
assert(isequal(size(Y),[28 1])&&all(isfinite(Y)),'CBFRPI:Reference','The reference must be a finite 28-by-1 jet.');
cfg.rpiIssued=Y;cfg.rpiBase=Y;
if ~isempty(cfg.rpiRequest),cfg.rpiBase=cfg.rpiRequest.base(:);end
if isempty(lastU),lastU=min(D.hi,max(D.lo,nominal(:)));end
assert(numel(lastU)==4&&all(isfinite(lastU(:))));cfg.rpiPrevious=lastU(:);
end
function [inputProfile,info]=profile(cfg,info,u,phase)
if strcmp(phase,'f')
 assert(info.success&&isfield(info,'candidateCertificate')&&isequal(u(:),info.input),'CBFRPI:AppliedCandidate','The applied input does not match the certified proposal.');
end
inputProfile=CBF_REAL_INPUT_PROFILE('zoh',u,cfg.dt);
end
function [cfg,info,lastU]=commit(cfg,info,profile,phase,~)
clk=tic;lastU=CBF_REAL_INPUT_PROFILE('eval',profile,profile.dt);
if strcmp(phase,'f')
 assert(info.success&&isequal(lastU,info.input)&&~info.candidateCertificate.certified,'CBFRPI:CommittedInput','The committed input or certificate is inconsistent.');
 % Existing HLC application adapter has confirmed original ODE and projection.
 S=info.candidateCertificate;S.certified=true;cfg.rpiState=S;
 cfg.rpiKeys=info.candidateKeys;cfg.rpiLastTime=info.candidateTime;
 cfg.rpiTrajectoryActive=info.trajectoryActive;cfg.rpiNearCount=info.trajectoryNearCount;cfg.rpiLastTrial=info.trajectoryLastTrial;
 info=rmfield(info,{'candidateCertificate','candidateKeys','candidateTime'});
 info.commitMs=1000*toc(clk);info.elapsedMs=info.elapsedMs+info.commitMs;info.cbfOnlyMs=info.elapsedMs;
else,cfg=reset(cfg);end
cfg.rpiRequest=[];cfg.rpiIssued=[];cfg.rpiBase=[];
end
function cfg=reset(cfg)
cfg.rpiState=[];cfg.rpiKeys={};cfg.rpiLastTime=[];cfg.rpiPrevious=zeros(4,1);
cfg.rpiRequest=[];cfg.rpiIssued=[];cfg.rpiBase=[];
cfg.rpiTrajectoryActive=false;cfg.rpiNearCount=0;cfg.rpiLastTrial=-Inf;
end
