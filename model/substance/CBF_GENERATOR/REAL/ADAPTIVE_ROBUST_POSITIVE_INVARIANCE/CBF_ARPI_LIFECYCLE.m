function varargout=CBF_ARPI_LIFECYCLE(action,varargin)
switch char(action)
 case 'prepare',[varargout{1:3}]=prepare(varargin{:});
 case 'profile',[varargout{1:2}]=profile(varargin{:});
 case 'evaluator',varargout={[]};
 case 'commit',[varargout{1:3}]=commit(varargin{:});
 otherwise,error('CBFARPI:Lifecycle','Unknown action.');
end
end
function [cfg,result,bypass]=prepare(cfg,result,raw,x,Y,phase,lastU)
bypass=~strcmp(phase,'f');d=cfg.arpi.design;
if bypass
 assert(numel(raw)==4&&isreal(raw)&&all(isfinite(raw(:))),'CBFARPI:NonflightInput','Nonflight nominal must be finite.');
 cfg.arpiSession=[];cfg.arpiPrevious=[];cfg.arpiBase=[];cfg.arpiIssued=[];cfg.arpiGuidance=[];
 u=min(d.hi(:),max(d.lo(:),raw(:)));result.cbf=struct('cbfId',9,'success',true,'status','ARPI_NON_FLIGHT_BYPASS','nominal',raw(:),'input',u,'modified',any(u~=raw(:)),'nominalFeasible',all(u==raw(:)),'maxViolation',0,'stageValues',[],'observedParts',0,'elapsedMs',0,'appliedWithoutCertificate',false);
 result.input=u;result.x=x;result.xd=Y;result.cbfId=9;return;
end
assert(numel(lastU)==4&&all(isfinite(lastU(:))),'CBFARPI:PreviousInput','An actual previous held input is required before entering flight.');cfg.arpiPrevious=lastU(:);
end
function [p,info]=profile(cfg,info,u,phase)
if strcmp(phase,'f'),assert(info.success&&isfield(info,'pendingToken')&&isequal(u(:),info.pendingToken.command),'CBFARPI:AppliedCandidate','Applied input changed.');end
p=CBF_REAL_INPUT_PROFILE('zoh',u,cfg.dt);
end
function [cfg,info,lastU]=commit(cfg,info,p,phase,~)
clk=tic;lastU=CBF_REAL_INPUT_PROFILE('eval',p,p.dt);
if strcmp(phase,'f')
 A=cfg.arpiSession;if isempty(A),A=info.pendingSession;end;T=info.pendingToken;cfg.arpiSession=CBF_ARPI_GUI_SESSION('commit',A,T,T.time+cfg.dt,lastU);
 info=rmfield(info,{'pendingSession','pendingToken'});
 info.commitMs=1000*toc(clk);info.elapsedMs=info.elapsedMs+info.commitMs;info.cbfOnlyMs=info.elapsedMs;
else,cfg.arpiSession=[];end
cfg.arpiBase=[];cfg.arpiIssued=[];cfg.arpiGuidance=[];cfg.arpiPrevious=[];
end
