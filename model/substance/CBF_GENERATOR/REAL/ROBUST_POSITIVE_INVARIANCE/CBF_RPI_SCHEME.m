function [u,info]=CBF_RPI_SCHEME(agent,cfg,x,raw,P,dt,varargin)
% Only observed geometry and current estimator data enter the verified STEP.
% SIM truth monitor is a falsification check, not an EKF bound proof.
clk=tic;u=[];info=struct('cbfId',cfg.cbfId,'success',false,'status','RPI_NOT_EVALUATED','elapsedMs',NaN,'nominal',raw(:),'modified',false,'observedParts',NaN,'appliedWithoutCertificate',false,'globalRobustCertified',false,'recursiveFeasibilityCertified',false);
D=cfg.rpi.D;R=cfg.rpi.R;
P=double(P(:));x=double(x(:));raw=double(raw(:));
assert(isequal(P([1:5 7]),[D.m;D.J;D.g;D.L])&&all(P(8:9)==0)&&isfinite(P(6))&&P(6)>0&&dt==D.H,'CBFRPI:ModelChanged','Physical model or sampling period changed after initialization.');
sr=agent.sensor.result;assert(isstruct(sr)&&all(isfield(sr,{'cbfObservedWorld','cbfSensorReport','cbfSensorTime'})),'CBFRPI:SensorMissing','Current CBF sensor observation is missing.');
assert(~isempty(varargin)&&isobject(varargin{1})&&isprop(varargin{1},'t'),'CBFRPI:TimeMissing','Current simulation time is missing.');
t=double(varargin{1}.t);assert(isscalar(sr.cbfSensorTime)&&abs(sr.cbfSensorTime-t)<=1e-8,'CBFRPI:SensorTime','Sensor observation timestamp differs from the control time.');
if ~isempty(cfg.rpiLastTime),assert(abs(t-cfg.rpiLastTime-dt)<=1e-8,'CBFRPI:HoldTime','The elapsed hold time differs from the design period.');end
[O,keys]=CBF_RPI_OBSERVATION(sr.cbfObservedWorld,sr.cbfSensorReport,cfg.rpiKeys,cfg.rpi.sensorRadiusM);
info.observedParts=numel(O.ids);
% Current SIM state is read only to detect a violated assumed error contract.
st=agent.plant.state;xt=[st.getq('compact');st.w(:);st.pL(:);st.vL(:);st.pT(:);st.wL(:)];
xh=x;if strcmp(cfg.rpi.stateSource,'SIM_TRUTH'),xh=xt;end
S=cfg.rpiState;
if isempty(S),S=CBF_RPI_BEGIN(xh(8:10),xh(11:13),zeros(3,1),D);end
[zt,~,vt]=CBF_RPI_ERROR_STATE(xt,S.p,S.v,S.a,D);[zh,~,vh]=CBF_RPI_ERROR_STATE(xh,S.p,S.v,S.a,D);
err=abs(zt-zh);info.estimateError=err;info.estimateBound=R.E;info.estimateMargin=min(R.E-err);
if ~vt||~vh||any(~isfinite(err))||any(err>R.E)
 info.status='RPI_ESTIMATION_CONTRACT_VIOLATED';info.elapsedMs=1000*toc(clk);return
end
if S.certified&&cfg.rpi.auditTrueMembership
 info.trueMembershipMargin=1-max(abs(cfg.rpi.M*zt));
 if info.trueMembershipMargin<0,info.status='RPI_TRUE_MEMBERSHIP_VIOLATED';info.elapsedMs=1000*toc(clk);return;end
end
% Static overlap must not move or change shape. New observations are admitted
% by STEP, never ignored. IDs are stable even after disappearing/reappearing.
for i=1:numel(O.ids)
 j=find(S.ids==O.ids(i),1);
 if ~isempty(j)&&(~isequal(O.c(:,i),S.c(:,j))||~isequal(O.Q(:,:,i),S.Q(:,:,j)))
  info.status='RPI_STATIC_OBSTACLE_CHANGED';info.elapsedMs=1000*toc(clk);return
 end
end
Y=cfg.rpiIssued(:);Yb=cfg.rpiBase(:);assert(numel(Y)==28&&numel(Yb)==28);
Yb(4:4:28)=Y(4:4:28);prev=cfg.rpiPrevious;
[u0,next,rep]=CBF_RPI_STEP_mex(S,xh,raw,prev,Yb,Y,O,D,R,cfg.rpi.interval,cfg.rpi.mode,P(6),cfg.rpi.F,cfg.rpi.F2,cfg.rpi.F4,3);
info.stepReport=rep;info.status=sprintf('RPI_STEP_%d',rep.status);
info.elapsedMs=1000*toc(clk);info.cbfOnlyMs=info.elapsedMs;
if ~rep.ok,return;end
assert(~next.certified&&next.tick==S.tick+1&&isequal(u0,rep.proposed),'CBFRPI:Proposal','The pending STEP certificate is inconsistent.');
u=u0;info.success=true;info.input=u;info.physicalNominal=min(D.hi,max(D.lo,raw));
info.modified=any(abs(u-info.physicalNominal)>1e-8);info.nominalFeasible=rep.direct;
info.maxViolation=0;info.stageValues=rep.margin;info.candidateCertificate=next;info.candidateKeys=keys;info.candidateTime=t;
info.sensorNeedM=rep.sensorNeed;info.sensorMarginM=D.sensor_radius-rep.sensorNeed;info.stopPlanHolds=sum(next.planN);info.stopPlanReplaced=rep.planReplaced;info.inputSelection=cfg.rpi.inputSelection;
info.referenceMargin=rep.margin;info.rpiAdmissionSlack=rep.slack;info.rpiInputMode=rep.inputMode;info.massUsedKg=D.center;info.massEstimatorKg=P(6);
info.proofScope='CONDITIONAL_NUMERICAL_SIMULATION_ONLY';info.sampledDataObstacleCertified=false;
info.trajectoryActive=false;info.trajectoryNearCount=0;info.trajectoryLastTrial=-Inf;info.trajectoryReleaseAccepted=false;
end
