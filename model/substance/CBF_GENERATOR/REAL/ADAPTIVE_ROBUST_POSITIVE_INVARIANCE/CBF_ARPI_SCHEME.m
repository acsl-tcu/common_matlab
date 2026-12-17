function [u,info]=CBF_ARPI_SCHEME(agent,cfg,x,raw,P,dt,varargin)
% New mode 9, R6/R7 adaptive safety core. Truth is a SIM falsification monitor only.
clk=tic;cpu0=cputime;u=[];info=struct('cbfId',9,'success',false,'status','ARPI_NOT_EVALUATED','nominal',raw(:), ...
 'modified',false,'elapsedMs',0,'appliedWithoutCertificate',false,'globalRobustCertified',false,'recursiveFeasibilityCertified',false);
C=cfg.arpi;d=C.design;P=P(:);x=x(:);xHlc=x;
assert(numel(P)==9&&isequal(P([1:5,7]),[d.m;d.J(:);d.g;d.L])&&all(P(8:9)==0)&&dt==d.H,'CBFARPI:ModelChanged','Model or period changed after generation.');
assert(~isempty(varargin)&&isprop(varargin{1},'t'),'CBFARPI:Clock','Missing current sample time.');t=double(varargin{1}.t);
st=agent.plant.state;xt=[st.getq('compact');st.w(:);st.pL(:);st.vL(:);st.pT(:);st.wL(:)];
q=double(agent.plant.param(:));assert(numel(q)==21&&isequal(q([1 6 7 8 9 21]),P([1:5,7])),'CBFARPI:PlantContract','Plant model differs from design.');
info.simTrueMassKg=q(20);info.trueMassVariable=C.settings.trueMassVariable;info.massRateLimitKgPerSec=C.settings.massRate; % SIM diagnostics only
if strcmp(C.stateSource,'SIM_TRUTH'),x=xt;end
A=cfg.arpiSession;previous=cfg.arpiPrevious;
assert(numel(previous)==4&&all(isfinite(previous)),'CBFARPI:PreviousInput','Previous actual hold required.');
info.admissionMs=0;
if isempty(A)
 admissionStart=tic;
 ev=struct('kind','bounded_mass','time',t,'estimate',P(6),'errorBound',C.massError);
 [I,massInfo]=CBF_ARPI_INITIAL_MASS(d,C.settings.massRate,t,ev);
 if ~isempty(C.settings.massOperatingRange)
  Pmass=C.settings.massOperatingRange(:);I=[max(I(1),Pmass(1));min(I(2),Pmass(2))];
  assert(I(1)<=I(2),'CBFARPI:MassDomain','Initial evidence contradicts declared physical mass range.');
  massInfo.interval=I;massInfo.width=diff(I);massInfo.physicalDomain=Pmass;
 end
 [A,idx]=CBF_ARPI_ADMIT_PREPARED(C,I,x,t,previous);info.initialMass=massInfo;info.admittedGroup=idx;info.admissionMs=1000*toc(admissionStart);
else
 assert(isequal(previous,A.previous),'CBFARPI:PreviousInput','Last applied input mismatch.');
end
D=A.B.D;D.center=mean(A.S.I);
[zh,~,vh]=CBF_ARPI_ERROR_STATE(x,A.S.p,A.S.v,A.S.a,D);[zt,~,vt]=CBF_ARPI_ERROR_STATE(xt,A.S.p,A.S.v,A.S.a,D);
err=abs(zh-zt);info.estimateMargin=min(A.B.E-err);info.estimateError=err;
if ~vh||~vt||any(~isfinite(err))||any(err>A.B.E),info.status='ARPI_ESTIMATION_CONTRACT_VIOLATED';info.elapsedMs=1000*toc(clk);return;end
if ~A.S.certified && (q(20)<A.S.I(1)||q(20)>A.S.I(2)),info.status='ARPI_INITIAL_MASS_CONTRACT_VIOLATED';info.elapsedMs=1000*toc(clk);return;end
% D1 objective uses precisely the HLC-issued jet and the HLC mass estimate.
Y=cfg.arpiIssued(:);Ybase=cfg.arpiBase(:);assert(numel(Y)==28&&numel(Ybase)==28,'CBFARPI:Jet','Invalid reference.');
coeff=[];if C.mode==2,coeff=@()timedCoefficient(xHlc,Y,P(6),struct('m',d.m,'J',d.J,'g',d.g,'L',d.L),C.F1,C.F2,C.F4);end
guidance=[];if isfield(cfg,'arpiGuidance'),guidance=cfg.arpiGuidance;end
[u0,T,r]=CBF_ARPI_GUI_SESSION('propose',A,t,x,raw,Ybase,agent.sensor.result,C.mode,coeff,guidance);
info.stepReport=r;info.cbfCpuMs=1000*(cputime-cpu0);info.status=['ARPI_' r.status];info.elapsedMs=1000*toc(clk);info.cbfOnlyMs=info.elapsedMs;
if ~r.ok,return;end
% Check SIM truth against the current interval, never use it to pick a cell.
Icurrent=r.mass(:)+C.settings.massRate*max(0,T.next.age-1)*dt*[-1;1];
Icurrent=[max(A.B.physical(1),Icurrent(1));min(A.B.physical(2),Icurrent(2))];
if q(20)<Icurrent(1)-1e-10||q(20)>Icurrent(2)+1e-10,info.status='ARPI_MASS_CONTRACT_VIOLATED';return;end
u=u0;info.success=true;info.input=u;info.nominalFeasible=r.direct;info.modified=any(~isfinite(raw(:)))||any(abs(u-raw(:))>1e-8);
info.maxViolation=0;info.stageValues=r.margin;info.observedParts=numel(T.next.ids);
info.massUsedKg=mean(r.mass);info.massEstimatorKg=P(6);info.massInterval=r.mass;info.massCell=r.cell;info.massObserverUpdate=r.observerUpdate;info.massCellChanged=(r.cell~=A.S.cell);info.massHorizonTicks=r.expiry-T.next.tick;
info.sensorNeedM=r.sensorNeedNext;info.sensorMarginM=D.sensor_radius-r.sensorNeedNext;info.sensorMarginOldM=D.sensor_radius-r.sensorNeedOld;
info.rpiInputMode=r.kind;info.inputSelection=C.mode;info.proofScope='CONDITIONAL_SINGLE_COMMON_TUBE_SIM';
info.currentMassInterval=Icurrent;
info.pendingSession=[];if isempty(cfg.arpiSession),info.pendingSession=A;end;info.pendingToken=T;
info.elapsedMs=1000*toc(clk);info.cbfOnlyMs=info.elapsedMs;info.cbfCpuMs=1000*(cputime-cpu0);
end

function q=timedCoefficient(varargin)
[P,timing]=CBF_ARPI_HLC_COST(varargin{:});q=struct('matrix',P,'timing',timing);
end
