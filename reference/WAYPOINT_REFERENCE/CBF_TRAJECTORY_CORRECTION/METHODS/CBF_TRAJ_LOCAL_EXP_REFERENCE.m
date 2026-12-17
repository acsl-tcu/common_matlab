classdef CBF_TRAJ_LOCAL_EXP_REFERENCE < handle
% Current-sample analytic C6 reference. No future route or time retiming.
% Release trial is requested here; HLC verifies and reuses that exact STEP.
properties (SetAccess=private)
 self
 cfg
 returnTime
end
methods
 function obj=CBF_TRAJ_LOCAL_EXP_REFERENCE(agent,cfg)
  assert(cfg.hlc.cbfConfig.legacyRpiReferenceTrial,'CBFTraj:RPIRequired','LOCAL_EXP_C6 requires legacy RPI mode 8.');
  obj.self=agent;obj.cfg=cfg;obj.returnTime=8;
  if isfield(cfg,'returnTime'),obj.returnTime=cfg.returnTime;end
  validateattributes(obj.returnTime,{'numeric'},{'scalar','finite','real','positive'});
  cfg.waypointRef.adaptiveProgress=false;cfg.waypointRef.deferProgressCommand=false;
 end
 function out=do(obj,varargin)
  total=tic;t=double(varargin{1}.t);phase=char(varargin{2});H=obj.cfg.dt;
  sync=tic;obj.cfg.hlc.confirmApplication();syncMs=1000*toc(sync);
  pc=obj.cfg.hlc.cbfConfig;out=obj.self.reference.result;before=double(out.state.xd(:));after=before;
  assert(numel(before)==28&&all(isfinite(before)),'CBFTraj:Reference28Invalid','The original reference must contain 28 finite values.');
  d=CBF_TRAJ_PHYSICAL_DIAG('FIRST_FLIGHT_CYCLE');d.returnGateReason=d.status;
  active=false;near=false;nearCount=0;lastTrial=-Inf;trial=false;stepMs=0;packetMs=0;eventMs=0;copyMs=0;
  previousMode='NOMINAL';reason='NOMINAL_FAST_PATH';
  if strcmp(phase,'f')&&~isempty(pc.rpiState)&&pc.rpiState.certified
   assert(abs(t-pc.rpiLastTime-H)<=1e-8,'CBFTraj:RPIHoldTime','The previous hold time does not match the design period.');
   pkt=tic;packet=CBF_TRAJ_PHYSICAL_PACKET(obj.self.controller.result,H,pc);packetMs=1000*toc(pkt);
   e=tic;d=CBF_TRAJ_PHYSICAL_EVENT(packet);eventMs=1000*toc(e);
   assert(d.valid,'CBFTraj:RPIApplication','Missing previous confirmed hold.');
   active=pc.rpiTrajectoryActive||d.active;
   if pc.rpiTrajectoryActive,previousMode='CARRY';end
   S=pc.rpiState;
   near=norm(S.p-before(1:3))<=.02&&norm(S.v-before(5:7))<=.025&&norm(S.a-before(9:11))<=.02;
   if near,nearCount=pc.rpiNearCount+1;end
   lastTrial=pc.rpiLastTrial;
   if active
    tt=tic;
    if strcmp(pc.rpi.stateSource,'SIM_TRUTH'),p=obj.self.plant.state.pL(:);
    else,p=obj.self.estimator.result.state.pL(:);end
    dv=.6*(S.p-p);dv=dv*min(1,.04/max(norm(dv),1e-15));
    after=CBF_TRAJ_LOCAL_EXP_C6(before,p,S.v+dv,S.a,obj.returnTime);
    stepMs=1000*toc(tt);reason='LOCAL_EXP_C6_CARRY';
    trial=nearCount>=ceil(.5/H)&&t-lastTrial>=.5-1e-10;
    if trial,lastTrial=t;reason='LOCAL_EXP_C6_RELEASE_REQUEST';end
    cc=tic;st=state_copy(out.state);st.xd=after;st.p=after(1:3);st.v=after(5:7);out.state=st;copyMs=1000*toc(cc);
   end
  end
  % HLC may change this request only by accepting a read-only, direct nominal trial.
  out.rpiRequest=struct('time',t,'base',before,'active',active,'trial',trial,'near',near,'nearCount',nearCount,'lastTrial',lastTrial);
  delta=after-before;mode='NOMINAL';if active,mode='CARRY';end
  out.cbfTraj=struct('time',t,'sourceIntervalStart',t-H,'sourceIntervalEnd',t,'sourceStatus',reason,'cbfId',pc.cbfId, ...
   'mode',mode,'previousMode',previousMode,'before28',before,'after28',after,'delta28',delta, ...
   'signedCarryPosition',delta(1:3),'signedCarryVelocity',delta(5:7),'correctionTarget',nan(3,1),'episodeAnchor',zeros(3,1), ...
   'lastIntervalDeltaPV',nan(6,1),'quietCount',nearCount,'quietRequired',ceil(.5/H),'physicalModel','LOCAL_EXP_C6', ...
   'physicalPrevious',d,'interSampleContinuityRequired',false,'safetyCertified',false,'phase',phase,'enabled',true, ...
   'beforeXd',before,'afterXd',after,'referenceMethod',obj.cfg.referenceMethod,'referenceProbe',struct('status','DISABLED','maxErrorByOrder',nan(1,7)), ...
   'correctionLaw','LOCAL_EXP_C6','correctionMethod','LOCAL_EXP_C6','packetMs',packetMs,'eventMs',eventMs,'correctionStepMs',stepMs, ...
   'governorMs',0,'stateCopyMs',copyMs,'returnGeometryBlocked',NaN,'returnAllowed',false,'geometryMs',0,'directionWeight',NaN,'curveAllowanceM',NaN, ...
   'detourMs',0,'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1),'desiredTracking',nan(3,1), ...
   'blockingObstacle','','blockingComponent',NaN,'stallStart',false,'stallDwellSeconds',0,'stallLatched',false, ...
   'governorRate',1,'governorCommand',1,'governorError',NaN,'virtualTime',t,'applicationSyncMs',syncMs, ...
   'trajectoryOnlyMs',stepMs+copyMs,'elapsedMs',1000*toc(total),'releaseTrial',trial,'releaseAccepted',false);
 end
end
end
