function varargout=CBF_ARPI_GUI_SESSION(action,varargin)
% Transactional adapter for the existing controller/plant lifecycle.
% No future trajectory or global obstacle map. Optional direct mass is SIM-only.
% This is not an automatic replacement of the existing GUI controller.
switch action
 case 'init'
  varargout{1}=init(varargin{:});
 case 'tryinit'
  [varargout{1:nargout}]=init(varargin{:},false);
 case 'propose'
  [varargout{1:nargout}]=propose(varargin{:});
 case 'commit'
  varargout{1}=commit(varargin{:});
 otherwise
  error('CBF:RpiSessionAction','Unknown session action.');
end
end
function [A,ok]=init(B,cfg,I,p,v,a,t0,previous,staticScene,strict)
if nargin<10,strict=true;end
A=[];
assert(isequal(staticScene,true)&&isscalar(t0)&&isfinite(t0),'CBF:RpiSession','Declared static scene and finite initial time required');
assert(isstruct(B)&&isfield(B,'C')&&~isempty(B.C)&&all(cellfun(@(c)CBF_ARPI_JOINT_PARAMETER_MATCH(c,cfg),B.C))&&B.H==cfg.H&&B.D.sensor_radius==cfg.sensorRadius,'CBF:RpiSessionConfig','Bank does not match the active configuration');
assert(numel(previous)==4&&all(isfinite(previous(:))),'CBF:RpiSession','Initial previous command is invalid');
[S,ok]=CBF_ARPI_FLIGHT_INIT(B,I,p,v,a);
if strict,assert(ok,'CBF:RpiSessionInit','Initial reference/observed mass interval is not admitted');end
if ~ok,return;end
A=struct('B',B,'S',S,'registry',[],'t0',t0,'previous',previous(:),'staticScene',true,'lastHold',[]);
end
function [u,T,r]=propose(A,t,xh,raw,Ybase,sensorResult,mode,P,guidance,directMass)
if nargin<9,guidance=[];end
if nargin<10,directMass=[];end
expected=A.t0+A.S.tick*A.B.H;
assert(isscalar(t)&&isfinite(t)&&abs(t-expected)<1e-8,'CBF:RpiSessionClock','Proposal not at next expected sample');
[O,reg]=CBF_ARPI_GUI_PACKET(sensorResult,t,A.B,A.registry,A.staticScene);
T=[];active=A;renewed=false;transferMs=0;
if isfield(A,'family')&&~isempty(A.family)
 tt=tic;[active,renewed,why]=CBF_ARPI_LOCAL_CONSUME(A,xh,directMass);transferMs=1000*toc(tt);
 if isempty(active),u=nan(4,1);r=struct('ok',false,'status',why,'transferMs',transferMs);return;end
 [u,next,r]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(active.S,active.B,xh,raw,A.previous,Ybase,O,mode,P,guidance,active.family,active.bankIndex,directMass);
else
 [u,next,r]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(A.S,A.B,xh,raw,A.previous,Ybase,O,mode,P,guidance,[],0,directMass);
end
r.transferMs=transferMs;r.group=active.B.group;r.sourceGroup=A.B.group;
r.observerUpdate=r.observerUpdate||renewed;r.groupChanged=r.group~=r.sourceGroup;
if r.ok
 T=struct('origin',A.S,'registryBefore',A.registry,'next',next,'registry',reg,'report',r,'time',t,'command',u,'raw',raw(:),'originGroup',A.B.group,'activeGroup',active.B.group);
 if isfield(active,'bankIndex'),T.activeIndex=active.bankIndex;T.originIndex=A.bankIndex;end
end
end
function A=commit(A,T,t,commandApplied)
% Call only after the caller has applied this precise command for one hold.
% No clipping, saturation, or substitute command can be silently committed.
assert(isstruct(T)&&isscalar(t)&&isfinite(t)&&abs(t-(A.t0+(A.S.tick+1)*A.B.H))<1e-8&&abs(T.time-(A.t0+A.S.tick*A.B.H))<1e-8&&isequaln(T.origin,A.S)&&isequaln(T.registryBefore,A.registry),'CBF:RpiSessionCommit','Missing, stale or mismatched hold token');
assert(T.originGroup==A.B.group,'CBF:RpiSessionCommit','Bank identity changed');
if isfield(A,'family')&&~isempty(A.family)
 assert(T.originIndex==A.bankIndex&&T.activeIndex>=1&&T.activeIndex<=numel(A.family.banks)&&A.family.banks{T.activeIndex}.group==T.activeGroup,'CBF:RpiSessionCommit','Local bank identity mismatch');
 if A.S.age==A.B.Q{A.S.cell}.N
  assert(isfield(A.S,'pendingLocal')&&~isempty(A.S.pendingLocal)&&A.S.pendingLocal.target==T.activeIndex,'CBF:RpiSessionCommit','Reservation target differs');
 else,assert(T.activeIndex==A.bankIndex,'CBF:RpiSessionCommit','Switch inside observation window');end
 A.bankIndex=T.activeIndex;A.B=A.family.banks{A.bankIndex};
else,assert(T.activeGroup==A.B.group,'CBF:RpiSessionCommit','Unexpected bank switch');end
assert(isequal(commandApplied(:),T.command(:)),'CBF:RpiSessionCommand','Applied command differs from admitted command');
A.S=CBF_ARPI_ADAPTIVE_FLIGHT_COMMIT(T.next,T.report,commandApplied);
A.registry=T.registry;A.previous=commandApplied(:);
A.lastHold=struct('raw',T.raw,'applied',commandApplied(:),'kind',T.report.kind,'start',T.time,'end',t,'geometryActive',T.report.geometryActive,'nominalObstacleLimited',T.report.nominalObstacleLimited);
end
