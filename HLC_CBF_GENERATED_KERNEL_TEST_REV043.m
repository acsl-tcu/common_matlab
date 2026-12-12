function result = HLC_CBF_GENERATED_KERNEL_TEST_REV043(custom)
% REV043: unified attitude-steering certificate; current 4-input box, A/D1.
% Same geometry and certificate; cached pose-independent groups, single-pass admission, prepared box, bounded projected GN for D1.
% Local search is incomplete; no hard deadline or global optimality claim.
% Current snapshot only; certificate cache is restricted to the current observed parts.
% Exact-real theorem only, not directed-rounding/deployment certificate.
% Not a production generator; CARRY/RETURN not connected.
% Exact-real proof: one ZOH interval and certified successor in a parameterized K.
% A and D1-like true-ZOH residual difference; weights explicit test settings.
% Exact original component shapes; no replacement COM ball. H01 fixed support
% and H06 PW sufficient witnesses; original H01/H06 source not modified.
% No future input sequence, state rollout in the gate, or fixed commanded path.
if nargin<1,custom=struct();end
root=fileparts(mfilename('fullpath'));base=fullfile(root,'project');
if ~isfolder(fullfile(base,'model')),base=root;end
model=fullfile(base,'model');common=fullfile(model,'substance','CBF_GENERATOR','COMMON');
hlc=fullfile(base,'controller','HLC_CBF_CONTROLLER','@HLC_SUSPENDED_LOAD_CBF_REAL','HLC_SUSPENDED_LOAD_CBF_REAL.m');
assert(isfile(hlc)&&isfile(fullfile(common,'CBF_COMMON_MODEL.m'))&&isfile(fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV043:SourceTree');
oldpath=path;kernelDir=tempname;mkdir(kernelDir);guard=onCleanup(@()cleanup37(oldpath,kernelDir)); %#ok<NASGU>
names={'Vfd_SuspendedLoadxyDst','Vs_SuspendedLoadxyDst','Uf_SuspendedLoadxyDst','Beta2_SuspendedLoadxyDst','V2_alpha2_SuspendedLoadxyDst'};
for i=1:numel(names),copyfile(fullfile(fileparts(hlc),[names{i} '.m']),fullfile(kernelDir,[names{i} '.m']));end
zgen=fullfile(model,'substance','CBF_GENERATOR','REAL','HOCBF_ZOH_THRUST','GENERATED');
addpath(base,model,common,fullfile(base,'assets'),fullfile(base,'mode','SuspendedLoad'),zgen,kernelDir,'-begin');
for i=1:numel(names),assert(strcmp(which(names{i}),fullfile(kernelDir,[names{i} '.m'])),'REV043:GeneratedShadow');end
assert(strcmp(which('CBF_REAL_ZOH_DIAG_EVAL'),fullfile(zgen,'CBF_REAL_ZOH_DIAG_EVAL.m')),'REV043:GeneratedJetMissing');
assert(exist('lqrd','file')~=0,'REV043:ControlToolbox');
assert(strcmp(which('CBF_COMMON_MODEL'),fullfile(common,'CBF_COMMON_MODEL.m'))&&strcmp(which('CBF_COMMON_GEOMETRY'),fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV043:Shadowing');
D=DRONE_PARAM_SUSPENDED_LOAD('CURRENT_INPUT_TEST');P=struct('m',D.mass,'mL',D.loadmass,'cableL',D.cableL,'gravity',D.gravity,'J',[D.jx;D.jy;D.jz]);
PP=[P P];PP(2).mL=.14;PP(2).cableL=2;
cfg=struct('params',PP,'lo',readbox34(fileread(hlc),'low'),'hi',readbox34(fileread(hlc),'high'),'H',.025,'bodyDeg',40,'cableDeg',60,'clear',.05,'geometry',struct(),'ticks',120,'modes',[1 6],'azimuths',[0 .73],'scenes',1:3,'maxIterations',25,'initialTiltDeg',12,'initialSpeed',2.4,'tiltCases',[12 0],'methods',[1 2],'d1Scale',[],'d1Reg',1e-6,'audit',false,'boxSteps',8,'sensorRadius',4.5,'poseEvals',100,'normalEvals',60,'exchangeSteps',12,'fastAdmission',true,'supportSteps',12,'legacyNormal',false,'d1Legacy',false,'d1Steps',8,'d1Backtrack',6);
sensorRoot=fullfile(base,'reference','WAYPOINT_REFERENCE','REFERENCE_OBSTACLE_AVOIDANCE');sensorDir=fullfile(sensorRoot,'SIMULATED_SENSOR');addpath(sensorRoot,sensorDir,'-begin');
assert(strcmp(which('ra_sim_sensor_detect'),fullfile(sensorDir,'ra_sim_sensor_detect.m'))&&strcmp(which('ra_sim_sensor_config'),fullfile(sensorDir,'ra_sim_sensor_config.m'))&&strcmp(which('ra_sim_sensor_ellipsoid_point_distance'),fullfile(sensorDir,'ra_sim_sensor_ellipsoid_point_distance.m'))&&strcmp(which('ra_obstacle_method_info'),fullfile(sensorRoot,'ra_obstacle_method_info.m')),'REV043:SensorSource');
keys=fieldnames(custom);for i=1:numel(keys),assert(isfield(cfg,keys{i}),'REV043:UnknownOption');cfg.(keys{i})=custom.(keys{i});end
if isfield(custom,'initialTiltDeg')&&~isfield(custom,'tiltCases'),cfg.tiltCases=cfg.initialTiltDeg;end
cfg.lo=cfg.lo(:);cfg.hi=cfg.hi(:);assert(numel(cfg.lo)==4&&numel(cfg.hi)==4&&all(isfinite([cfg.lo;cfg.hi]))&&all(cfg.lo<cfg.hi)&&cfg.lo(1)>=0&&all(cfg.lo(2:4)<0)&&all(cfg.hi(2:4)>0));
assert(cfg.H>0&&cfg.bodyDeg>0&&cfg.bodyDeg<90&&cfg.cableDeg>0&&cfg.cableDeg<90&&cfg.clear>=0&&cfg.ticks>=1&&cfg.ticks==floor(cfg.ticks));
assert(cfg.initialTiltDeg>=0&&cfg.initialTiltDeg<cfg.bodyDeg&&cfg.initialSpeed>0&&all(ismember(cfg.modes,[1 6]))&&all(ismember(cfg.scenes,0:3))&&cfg.maxIterations>=1);
assert(all(ismember(cfg.methods,[1 2]))&&all(cfg.tiltCases>=0&cfg.tiltCases<cfg.bodyDeg)&&cfg.d1Reg>0);
assert(isscalar(cfg.audit)&&ismember(cfg.audit,[0 1])&&isscalar(cfg.boxSteps)&&cfg.boxSteps>=1&&cfg.boxSteps==floor(cfg.boxSteps));
assert(isscalar(cfg.supportSteps)&&isfinite(cfg.supportSteps)&&cfg.supportSteps>=1&&cfg.supportSteps==floor(cfg.supportSteps)&&isscalar(cfg.legacyNormal)&&ismember(cfg.legacyNormal,[0 1]));
assert(isscalar(cfg.fastAdmission)&&ismember(cfg.fastAdmission,[0 1]));sensorCfg=ra_sim_sensor_config(cfg.sensorRadius);budgets=[cfg.poseEvals,cfg.normalEvals,cfg.exchangeSteps];assert(numel(budgets)==3&&all(isfinite(budgets)&budgets>=1&budgets==floor(budgets)));
assert(isscalar(cfg.d1Legacy)&&ismember(cfg.d1Legacy,[0 1])&&all(isfinite([cfg.d1Steps cfg.d1Backtrack]))&&all([cfg.d1Steps cfg.d1Backtrack]>=1)&&all(floor([cfg.d1Steps cfg.d1Backtrack])==[cfg.d1Steps cfg.d1Backtrack]));
opt=[];if cfg.d1Legacy,assert(exist('lsqnonlin','file')~=0,'REV043:OptimizationToolbox');opt=optimoptions('lsqnonlin','Display','none','MaxIterations',cfg.maxIterations,'SpecifyObjectiveGradient',true,'FunctionTolerance',1e-10,'StepTolerance',1e-10,'OptimalityTolerance',1e-8);end
% Exact-real equivalence of cover and compact envelope; compare numeric implementation.
rng(35,'twister');reg=zeros(1000*double(cfg.audit),7);
for i=1:size(reg,1)
 d=randn(4,1);v=randn(4,1);a=randn(4,1);H=cfg.H;if mod(i,2)==0,H=inf;end
 m=margin35(d,v,a,H);b=cover34(d,v,a,H,0);f=margin37(d,v,a,H);reg(i,:)=[i,H,m,b,(m>=0)==b,f,abs(m-f)];
end
assert(isempty(reg)||(all(reg(:,5))&&max(reg(:,7))<1e-10),'REV043:CoverRegression');
if cfg.audit
 for i=1:1000
  d=randn(4,1);v=randn(4,1);aa=randn(4,1);cc=abs(randn(4,1));a=struct('P',rand,'R',rand);
  [m,s0]=worst40(d,v,aa,cc,a);[ms,~]=worst41scalar(d,v,aa,cc,a);
  assert(abs(m-ms)<1e-10&&s0>=0&&s0<=1,'REV043:VectorEnvelopeRegression');
 end
 % Empty current scan must remove all previous obstacles.
 [oo,ii]=snapshot41(struct('parts',struct([])),{struct('o',zeros(3,1))},{'old#1'});assert(isempty(oo)&&isempty(ii),'REV043:SnapshotDrop');
 p1=struct('kind','sphere','center',[0;0;0],'params',struct('radius',.2),'R',eye(3),'obstacleName','multi');p2=p1;p2.center=[1;0;0];p3=p1;p3.obstacleName='other';
 [oo,ii]=snapshot41(struct('parts',[p1,p2,p3]),{},{});assert(numel(oo)==3&&numel(unique(ii))==3,'REV043:MultiPartSnapshot');
 [o2,i2]=snapshot41(struct('parts',[p1,p2]),oo,ii);assert(numel(o2)==2&&all(ismember(i2,ii))&&~any(strcmp(i2,'other#1')),'REV043:RemovedPart');
end
% Independent sampled projection checks; not a substitute for analytic proof.
geomReg=zeros(400*double(cfg.audit),4);supportReg=zeros(400*double(cfg.audit),5);
for jj=1:size(geomReg,1)
 b=randn(3,1);b=b/norm(b);n=randn(1,3);n=n/norm(n);r=2*rand;
 v=randn(3,1);v=v-b*(b'*v);v=v/norm(v);ang=2*asin(r/2)*rand;q=-b*cos(ang)+v*sin(ang);
 pt=[2*rand,.01+rand,rand];eta=.05+.9*rand;gr=struct('ground',false,'n',n,'part',pt,'Qo',diag([.2,.4,.6].^2),'eta',eta);
 D=struct('k',rand,'clear',cfg.clear,'mode',1);m1=cap36(gr,b,r,D)-at36(gr,n*q,D);D.mode=6;m6=cap36(gr,b,r,D)-at36(gr,n*q,D);
 geomReg(jj,:)=[jj,r,m1,m6];
 % Independent support equality and membership inequality in a second direction.
 D.bs39=b;D.theta39=rand;D.tol=1e-8;a=struct('Z',r);w=rand;K=rand;n2=randn(3,1);n2=n2/norm(n2);err=zeros(1,2);slack=zeros(1,2);
 for ii=1:2
  if ii==1,D.mode=1;else,D.mode=6;end
  y=support42(gr,a,D,n',eta,w,K);h=w*(cap36(gr,b,r,D)+D.tol)+K*dir39(n,D);err(ii)=abs(n*y-h);
  gr2=gr;gr2.n=n2';h2=w*(cap36(gr2,b,r,D)+D.tol)+K*dir39(n2',D);slack(ii)=h2-n2'*y;
 end
 supportReg(jj,:)=[jj,err,slack];
end
assert(all(all(geomReg(:,3:4)>=-1e-11)),'REV043:SupportBoundRegression');
assert(all(all(supportReg(:,2:3)<=1e-10))&&all(all(supportReg(:,4:5)>=-1e-10)),'REV043:SupportPointRegression');
rows=cell(0,33);logs=cell(0,45);evidence={};jetAudit=zeros(0,4);attempts=cell(0,9);admissions=cell(0,22);negativeAudit=zeros(0,5);
for ip=1:numel(cfg.params)
 P=cfg.params(ip);G=CBF_COMMON_GEOMETRY(P,cfg.geometry);
 par=DRONE_PARAM_SUSPENDED_LOAD('GENERATED_KERNEL_TEST');par.set("loadmass",P.mL);par.set("cableL",P.cableL);
 gain=Controller_HL_Suspended_Load(cfg.H,struct('parameter',par,'plant',struct()));
 % The gains above depend on H and the SIM/EXP choice, not mass/J. Model
 % and HLC generated expressions below use the actual custom P directly.
 for tilt=cfg.tiltCases(:)'
 cfg.initialTiltDeg=tilt;
 for mode=cfg.modes(:)'
  for az=cfg.azimuths(:)'
   for scene=cfg.scenes(:)'
    [x0,C,worldO,Rz]=fixture35(P,G,cfg,mode,az,max(1,scene));if scene==0,worldO={};end;world=world40(worldO);ttInit=tic;[O,ids,pc]=observe40(world,x0,C,sensorCfg,{},{});[D0,init,stat0]=search40(x0,C,O,cfg,[]);initMs=1000*toc(ttInit);upright=nan;targetTilt=nan;firstTorque=nan;if tilt==0,upright=init;end;if init,targetTilt=rad2deg(D0.beta39);firstTorque=norm(witness39torque(x0,D0));end;
    % A minimal separate negative regression: an overlapping new object must
    % never be admitted. A sensor ball smaller than the current occupied
    % extent must also not pass the unseen-space guard. No normal-path cost.
    if cfg.audit&&init&&tilt==cfg.tiltCases(1)&&scene==cfg.scenes(1)&&az==cfg.azimuths(1)
      bad={struct('o',x0(8:10)-C.P.cableL*x0(14:16),'R',eye(3),'axes',[.2;.3;.4],'amin',.2)};
      [badO,badIds,badPc]=observe40(world40(bad),x0,C,sensorCfg,{},{});badD=groups40(D0,badO);[badD,~]=fill40(x0,badD,cfg);
      [~,rb]=unseen40(x0,witness39(x0,D0),C,badPc,sensorCfg.radiusM);[shortOK,~]=unseen40(x0,witness39(x0,D0),C,badPc,rb/2);
      negativeAudit(end+1,:)=[ip,mode,numel(badIds)==1,~member39(x0,badD),~shortOK];
      assert(all(negativeAudit(end,3:5)==1),'REV043:NegativeAdmissionRegression');
    end
    % The 28-component reference jet is a test straight line, not an avoidance route.
    xd0=x0(8:10);xd=reference37(xd0,Rz,cfg.initialSpeed,0);
    % Independent check of batch ZOH kernel against actual generated scalar kernel.
    if cfg.audit&&scene==cfg.scenes(1)&&az==cfg.azimuths(1)&&mode==cfg.modes(1)
      for ii=1:8
       uu=cfg.lo+(cfg.hi-cfg.lo).*rand(4,1);xa=x0;
       if ii==1,uu(1)=0;else
        xa(1:4)=xa(1:4)+.08*randn(4,1);xa(1:4)=xa(1:4)/norm(xa(1:4));xa(5:7)=.3*randn(3,1);
        xa(14:16)=xa(14:16)+.12*randn(3,1);xa(14:16)=xa(14:16)/norm(xa(14:16));ww=.3*randn(3,1);xa(17:19)=ww-xa(14:16)*(xa(14:16)'*ww);
       end
       Xj=jet37(xa,uu,P);GA=G;GA.includeGround=false;Jj=CBF_REAL_ZOH_DIAG_EVAL(xa,uu,struct([]),P,GA,6);
       err=max(abs(Xj(:)-Jj.stateTaylor(:))./(1+abs(Jj.stateTaylor(:))));
       jd=poly37(xa,uu,C,gain,xd);zr=rand(4,1)*2-1;up=(C.hi+C.lo)/2+(C.hi-C.lo)/2.*zr;
       rp=residual37(jet37(xa,up,P),gain,xd);ep=max(abs(jd.coeff*basis37(zr)-rp)./(1+abs(rp)));
       jetAudit(end+1,:)=[ip,tilt,err,ep];assert(err<1e-9&&ep<1e-7,'REV043:JetRegression');
      end
    end
    % Independent runs with identical nominal feedback and initial state.
    % 1=A, 2=D1-like. A and D1 both use the same certificate gate.
    for method=cfg.methods(:)'
     x=x0;D=D0;Oknown=O;idsKnown=ids;done=0;updates=0;interventions=0;fallback=0;solveCount=0;minSep=inf;minInner=inf;maxBody=0;maxCable=0;minTen=inf;minMember=inf;minPW=inf;minActualSupport=inf;minGround=inf;cost=0;ms=nan(cfg.ticks,1);X=x;U=zeros(4,0);UN=zeros(4,0);REF=zeros(28,0);status='COMPLETE';
     admissions(end+1,:)={ip,mode,az,scene,tilt,method,0,numel(Oknown),numel(Oknown),init,initMs,stat0.evals,0,stat0.direct,stat0.solves,stat0.normalCalls,stat0.normalMs,stat0.reused,stat0.poseDirect,stat0.supportCalls,stat0.coverCalls,stat0.envelopeCalls};
     if method~=0&&~init,status='INITIAL_UNCERTIFIED';end
     if strcmp(status,'COMPLETE')
      for j=1:cfg.ticks
       t0=tic;tsensor=tic;
       [Onext,idsNext,pc]=observe40(world,x,C,sensorCfg,Oknown,idsKnown);sensorMs=1000*toc(tsensor);changed=~isequal(idsNext,idsKnown)||~isequal(Onext,Oknown);admitted=false;admitMs=0;
       if changed
        ta0=tic;[candidate,admitted,st]=search40(x,C,Onext,cfg,D);admitMs=1000*toc(ta0);admissions(end+1,:)={ip,mode,az,scene,tilt,method,j,numel(setdiff(idsNext,idsKnown)),numel(idsNext),admitted,admitMs,st.evals,numel(setdiff(idsKnown,idsNext)),st.direct,st.solves,st.normalCalls,st.normalMs,st.reused,st.poseDirect,st.supportCalls,st.coverCalls,st.envelopeCalls};
        if ~admitted,status='UNKNOWN_SENSOR_ADMISSION';attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
        D=candidate;Oknown=Onext;idsKnown=idsNext;
       end
       % The unknown-space guard uses only the current scan center and state.
       % No future truth, no known obstacle omission, no old-map fallback.
       th=tic;xd=reference37(xd0,Rz,cfg.initialSpeed,(j-1)*C.H);[un,xd,why]=nominal37(x,xd,P,gain);hlcms=1000*toc(th);
       if any(~isfinite(un)),status=why;attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
       u=min(C.hi,max(C.lo,un));F=struct('updated',false,'fallback',false,'solved',false,'cost',sum(((u-un)./((C.hi-C.lo)/2)).^2),'margin',nan,'setupMs',0,'solveMs',0,'verifyMs',0,'evals',0,'exitflag',nan,'objective',nan,'polyError',nan,'alpha',nan,'route',0,'d1Iters',0,'d1Evals',0,'d1PolyMs',0,'d1OptMs',0,'d1Initial',nan,'boxAudit',nan,'L',[],'R',[]);new=D;
       if method~=0
        try
        [u,new,F]=choose39(x,un,D,C,Oknown,opt,method,gain,xd,cfg);
       catch ME
        status=['FILTER_ERROR_' ME.identifier];attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;
       end
        if isempty(u),status='UNKNOWN_CURRENT_CERTIFICATE';attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
       end
       % Every unseen shape is disjoint from the current sensor ball. All
       % original components must stay inside that ball over the next hold.
       [sweepOK,sweepR]=unseen40(x,u,C,pc,sensorCfg.radiusM);
       if ~sweepOK,status='UNKNOWN_UNSEEN_SWEEP';attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
       F.updated=changed;ms(j)=1000*toc(t0);attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,ms(j),'APPLIED'}; % includes sensor, admission, HLC, setup, solve, verification; excludes plant and audit
       [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,C.H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
       ta=tic;gap=inf;inner=inf;safe=nan;oldGate=nan;
       if cfg.audit
       if method~=0&&~isempty(F.L),F.boxAudit=box39(x,F.L,F.R,new);else,F.boxAudit=nan;end
       safe=true;oldGate=nan;if method~=0,if F.route==3,oldGate=member39(x,new)&&norm(u-witness39(x,new))<=1e-10;else,oldGate=box39(x,u,u,new);end;end;
       if method==2
        pp=poly37(x,un,C,gain,xd);if ~isempty(cfg.d1Scale),pp.scale=cfg.d1Scale(:);end
        zz=(u-(C.lo+C.hi)/2)./((C.hi-C.lo)/2);rr=residual37(jet37(x,u,P),gain,xd);F.polyError=max(abs((pp.coeff*basis37(zz)-rr)./pp.scale));
       end % baseline inner-sphere overlap is positive evidence of collision, absence is not safety proof
       for l=1:size(Y,1)
        z=Y(l,:)';a=state34(z,new);q=z(14:16);qd=cross(z(17:19),q);cab=acos(max(-1,min(1,-q(3))));ten=P.mL/C.M*(-u(1)*(q'*a.b)+C.mu*(qd'*qd));
        [sg,pw,gg,proofGap]=audit36(z,new,Oknown);gap=min(gap,proofGap);minActualSupport=min(minActualSupport,sg);minPW=min(minPW,pw);minGround=min(minGround,gg);
        for ig=1:numel(worldO),oo=worldO{ig};inner=min([inner,norm(z(8:10)-oo.o)-G.loadRadius-oo.amin,norm(z(8:10)-P.cableL*q-oo.o)-G.droneRadius-oo.amin]);end
        maxBody=max(maxBody,a.beta);maxCable=max(maxCable,cab);minTen=min(minTen,ten);safe=safe&&a.beta<=C.body+1e-9&&cab<=C.cab+1e-9&&gap>=-1e-9&&gg>=-1e-9&&sg>=-1e-9&&pw>=1-1e-8;
       end
       end % optional development-only sampled geometry
       xn=Y(end,:)';mem=nan;
       if cfg.audit,if method~=0,mem=member39(xn,new);minMember=min(minMember,min(rows39(xn,new)));end;end
       auditMs=1000*toc(ta);if ~cfg.audit,auditMs=0;end
       minSep=min(minSep,gap);minInner=min(minInner,inner);done=j;updates=updates+F.updated;interventions=interventions+(norm(u-un)>1e-8);fallback=fallback+F.fallback;solveCount=solveCount+F.solved;cost=cost+F.cost;
       if ~cfg.audit,minActualSupport=nan;minPW=nan;end
       a=state34(xn,new);loc=Rz'*(a.p-[0;0;4]);logs(end+1,:)={ip,mode,az,scene,method,j,mem,safe,F.updated,F.fallback,F.solved,F.cost,F.margin,loc(1),loc(2),loc(3),ms(j),minActualSupport,minPW,tilt,hlcms,F.setupMs,F.solveMs,F.verifyMs,F.evals,F.exitflag,F.objective,F.polyError,any(un<C.lo|un>C.hi),F.alpha,F.route,oldGate,auditMs,ms(j)-hlcms,sweepR,sensorCfg.radiusM,numel(idsKnown),sensorMs,admitMs,F.d1Iters,F.d1Evals,F.boxAudit,F.d1PolyMs,F.d1OptMs,F.d1Initial}; %#ok<AGROW>
       X(:,end+1)=xn;U(:,end+1)=u;UN(:,end+1)=un;REF(:,end+1)=xd;x=xn;D=new; %#ok<AGROW>
       if cfg.audit&&method~=0&&(~mem||~safe||~oldGate||F.boxAudit==0),status='NUMERICAL_REGRESSION_FAILED';break;end
      end
     end
     if ~cfg.audit,minSep=nan;minInner=nan;minMember=nan;minActualSupport=nan;minPW=nan;minGround=nan;maxBody=nan;maxCable=nan;minTen=nan;end
     a=state34(x,D);loc=Rz'*(a.p-[0;0;4]);if isempty(worldO),passed=nan;else,front=max(cellfun(@(o)Rz(:,1)'*(o.o-[0;0;4]),worldO));passed=loc(1)>front;end
     mm=ms(1:done);if isempty(mm),tm=nan;tx=nan;np=0;else,tm=mean(mm);tx=max(mm);np=sum(mm>1000*C.H);end
     rows(end+1,:)={ip,mode,az,scene,method,init,upright,done,updates,interventions,fallback,solveCount,loc(1),loc(2),loc(3),passed,minSep,minInner,minMember,cost,tm,tx,np,minActualSupport,minPW,minGround,status,tilt,norm(x(8:10)-referencePos37(xd0,Rz,cfg.initialSpeed,done*C.H)),sum(isfinite(ms)),initMs,targetTilt,firstTorque}; %#ok<AGROW>
     evidence{end+1}=struct('X',X,'U',U,'Unom',UN,'Ref',REF,'initialCertificate',D0,'finalCertificate',D,'O',{Oknown},'worldO',{worldO},'observedIDs',{idsKnown},'status',status,'maxBodyDeg',rad2deg(maxBody),'maxCableDeg',rad2deg(maxCable),'minTensionDiagnosticN',minTen,'deadlineMisses',np,'ms',mm); %#ok<AGROW>
    end
   end
  end
 end
 end % tilt
end
result=struct();result.summary=cell2table(rows,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','InitialMember','UprightMember','Ticks','ProofUpdates','Interventions','WitnessUsed','BoxSolverCalls','AdvanceM','LateralM','RiseM','PassedCenter','MinProjectionM','MinInnerSphereGapM','MinMemberMargin','TotalCost','MeanMs','MaxMs','DeadlineMisses','MinActualSupportM','MinPWLower','MinGroundM','Status','InitialTiltDeg','TerminalTrackingErrorM','TimedTicks','InitialSearchMs','ProofTargetTiltDeg','InitialWitnessTorqueNorm'});
result.loop=cell2table(logs,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','Tick','NextMember','SampledProjectionSafe','ProofUpdated','WitnessUsed','BoxSolverCalled','Cost','GateMargin','AdvanceM','LateralM','RiseM','OnlineMs','RunningMinActualSupportM','RunningMinPWLower','InitialTiltDeg','HLCMs','SetupMs','SolveMs','VerifyMs','ConstraintEvaluations','ExitFlag','MethodObjective','D1PolynomialScaledError','RawHLCOutsideBox','CertifiedBoxAlpha','RouteCode','CurrentCertificateAudit','AuditMs','NonHLCOnlineMs','UnknownSweepRadiusM','SensorRadiusM','KnownParts','SensorMs','AdmissionMs','D1Iterations','D1ResidualEvaluations','LegacyWholeBoxAudit','D1PolynomialMs','D1OptimizerMs','D1InitialObjective'});
result.supportRegression=array2table(supportReg,'VariableNames',{'ID','H01EqualityError','H06EqualityError','H01SecondDirectionSlack','H06SecondDirectionSlack'});result.coverRegression=array2table(reg,'VariableNames',{'ID','Horizon','Margin','IntervalCover','Agreement','FastMargin','AbsDifference'});result.geometryRegression=array2table(geomReg,'VariableNames',{'ID','ChordRadius','H01UpperSlack','H06UpperSlack'});result.jetAudit=array2table(jetAudit,'VariableNames',{'Fixture','TiltDeg','GeneratedJetError','PolynomialError'});result.attempts=cell2table(attempts,'VariableNames',{'Fixture','HMode','Yaw','Scene','TiltDeg','Method','Tick','OnlineMs','Status'});result.admissions=cell2table(admissions,'VariableNames',{'Fixture','HMode','Yaw','Scene','TiltDeg','Method','Tick','NewParts','KnownParts','Admitted','AdmissionMs','PoseEvaluations','RemovedParts','DirectNormals','NormalSolverCalls','NormalObjectiveCalls','NormalMs','ReusedGroups','DirectPoseAccepted','SupportPointCalls','AdmissionCoverCalls','AdmissionEnvelopeCalls'});result.negativeAudit=array2table(negativeAudit,'VariableNames',{'Fixture','HMode','OverlapDetected','RejectedOverlapAdmission','RejectedShortSweep'});result.cfg=cfg;result.evidence=evidence;result.sourceFiles=[{hlc,fullfile(common,'CBF_COMMON_MODEL.m'),fullfile(common,'CBF_COMMON_GEOMETRY.m'),fullfile(zgen,'CBF_REAL_ZOH_DIAG_EVAL.m'),which('Controller_HL_Suspended_Load'),which('ra_sim_sensor_detect'),which('ra_sim_sensor_config'),which('ra_sim_sensor_ellipsoid_point_distance'),which('ra_obstacle_method_info')},cellfun(@(n)fullfile(fileparts(hlc),[n '.m']),names,'UniformOutput',false)];result.sourceSHA256=cellfun(@hash37,result.sourceFiles,'UniformOutput',false);result.certified=false;result.deployable=false;
result.status='CONTINUOUS_SEARCH_AND_SENSOR_ADMISSION_TEST__CONDITIONAL_NOT_DEPLOYABLE';
active=result.summary.Method~=0; if any(~strcmp(result.summary.Status(active),'COMPLETE')),result.status='CONTINUOUS_SEARCH_OR_ADMISSION_INCOMPLETE__CHECK_PER_CASE_STATUS';end
work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
writetable(result.supportRegression,fullfile(work,'supportRegression.csv'));writetable(result.summary,fullfile(work,'summary.csv'));writetable(result.loop,fullfile(work,'loop.csv'));writetable(result.coverRegression,fullfile(work,'coverRegression.csv'));writetable(result.geometryRegression,fullfile(work,'geometryRegression.csv'));writetable(table(result.sourceFiles(:),result.sourceSHA256(:),'VariableNames',{'Source','SHA256'}),fullfile(work,'sourceHashes.csv'));writetable(result.jetAudit,fullfile(work,'jetAudit.csv'));writetable(result.attempts,fullfile(work,'attempts.csv'));writetable(result.admissions,fullfile(work,'admissions.csv'));writetable(result.negativeAudit,fullfile(work,'negativeAudit.csv'));save(fullfile(work,'evidence.mat'),'result');
fid=fopen(fullfile(work,'status.txt'),'w');fprintf(fid,'%s\nMethod 0=clipped source HLC, 1=A point/box, 2=D1-like point/box (active modes 1,2 only).\nAudit optional; non-audit sampled metrics are NaN/Inf (not verified). RouteCode: 1 point, 2 certified box, 3 theorem witness. Initial and changed-snapshot admission search recorded separately; admission time is ALSO included in online time. Current snapshot only; retained proof rows only for matching current parts. Removed parts dropped. No independent world map. Default: component-centered direct normal and convex support-point separation, no inner fminsearch; legacyNormal=true is comparison only. Measured attitude trial before remaining outer search; failed one-shot displacement proposal not included. SupportPointCalls counted separately. Search remains incomplete. Current scan free-ball sweep guard; no universal admission theorem. Test sensor radius is configurable. H01/H06 directional sufficient witnesses on unchanged original shapes. H06 uses fixed eta lower bounds, not original optimized H06 evaluator. Extra cfg.clear is inherited REV035 comparison clearance. Actual generated HLC; batch ZOH kernel checked against generated DIAG in audit mode. D1 normalization is test-only. No MATLAB rounding or global optimality certificate; no CARRY/RETURN integration. Source sensor called each tick; test world not passed to filter. UnknownSweepRadiusM includes shape extents and continuous hold motion bound. SensorMs/AdmissionMs separate; included in OnlineMs. No global guarantee of admission. REV043: pose-independent shape groups constructed once per search; single-pass admission uses same resource and cover tests; envelope score only for uncovered groups. AdmissionCoverCalls/AdmissionEnvelopeCalls count those evaluations. Prepared box caches state and fixed geometry terms; LegacyWholeBoxAudit checks original gate in audit only. D1 default projected damped Gauss-Newton, bounded iteration count, monotone objective inside certified box; no global optimality claim. D1Iterations/D1ResidualEvaluations exclude initial polynomial construction and outer objective comparison; D1PolynomialMs and D1OptimizerMs are separate; D1InitialObjective is min of starting witness and clipped nominal costs; legacy D1 optional separate run. ExitFlag default D1: 1 projected gradient small, 0 iteration budget, 2 no improving step, -2 nonfinite. HLC unchanged. fastAdmission=false only affects normal legacy branch, not REV042 restoration.\n',result.status);for i=1:numel(evidence),fprintf(fid,'%d %s deadlineMisses=%d\n',i,evidence{i}.status,evidence{i}.deadlineMisses);end;fclose(fid);
if ~cfg.fastAdmission||cfg.legacyNormal,suffix='_LEGACY_SEARCH';else,suffix='';end;if cfg.d1Legacy,suffix=[suffix '_LEGACY_D1'];end;if cfg.audit,fn='HLC_CBF_GENERATED_KERNEL_TEST_REV043_AUDIT_RESULTS.zip';else,fn='HLC_CBF_GENERATED_KERNEL_TEST_REV043_RESULTS.zip';end;fn=strrep(fn,'_RESULTS.zip',[suffix '_RESULTS.zip']);out=fullfile(root,fn);zip(out,{'supportRegression.csv','summary.csv','loop.csv','coverRegression.csv','geometryRegression.csv','jetAudit.csv','attempts.csv','admissions.csv','negativeAudit.csv','sourceHashes.csv','evidence.mat','status.txt'},work);disp(result.summary);disp(result.status);
end

function [x,C,O,Rz]=fixture35(P,G,cfg,mode,az,scene)
J=P.J(:);H=cfg.H;M=P.m+P.mL;mu=P.m*P.cableL;k=mu/M;g=P.gravity;
assert(numel(J)==3&&all(isfinite([J;P.m;P.mL;P.cableL;P.gravity]))&&all(J>0)&&P.m>0&&P.mL>=0&&P.cableL>0&&g>0&&~isfield(P,'dstx')&&~isfield(P,'dsty'));
c=(max(J)-min(J))/(2*min(J)^1.5);smax=min(H*min(-cfg.lo(2:4),cfg.hi(2:4))./sqrt(J));if c>0,smax=min(smax,.5/((7/3)*c*H));end
rho=(7/3)*c*H*smax;D=1.5*H/(sqrt(min(J))*(1-rho));assert(rho<1&&smax>0);
Rz=[cos(az),-sin(az),0;sin(az),cos(az),0;0,0,1];e3=[0;0;1];tilt=deg2rad(cfg.initialTiltDeg);Q=qmul34([cos(az/2);0;0;sin(az/2)],[cos(tilt/2);-sin(tilt/2);0;0]);b=b34(Q);
Tstar=M*g/b(3)*1.025;p=[0;0;4];v=cfg.initialSpeed*Rz(:,1);x=[Q;zeros(3,1);p-k*e3;v;-e3;zeros(3,1)];
parts=[P.cableL,G.droneSafetyRadius^2,0;G.cableCenterFromLoad*P.cableL,G.cableAxisShort^2,G.cableAxisLong^2-G.cableAxisShort^2;0,G.loadSafetyRadius^2,0];assert(all(parts(:,2)>0)&&all(parts(:,3)>=0));
baseG={};if G.includeGround
 for ii=1:size(parts,1)
  pt=parts(ii,:);z=[-1,-cosd(cfg.cableDeg)];capG=max((pt(1)-k)*z+sqrt(pt(2)+pt(3)*z.^2));
  baseG{end+1}=struct('n',e3','cap',capG,'o',[0;0;G.groundZ],'ground',true,'part',pt,'Qo',zeros(3),'eta',1);
 end
end;O={};centers=[5,0,0;6,2,0;0,0,3.7]';if scene==1,ids=1;elseif scene==2,ids=2;else,ids=[1 3];end
for j=ids,O{end+1}=struct('o',p+Rz*centers(:,j),'R',Rz,'amin',.4,'axes',[.4;.7;.5]);end %#ok<AGROW>
C=struct('P',P,'M',M,'mu',mu,'k',k,'J',J,'g',g,'H',H,'Tstar',Tstar,'c',c,'smax',smax,'D',D,'groups',{baseG},'baseG',{baseG},'parts',parts,'clear',cfg.clear,'mode',mode,'lo',cfg.lo,'hi',cfg.hi,'body',deg2rad(cfg.bodyDeg),'cab',deg2rad(cfg.cableDeg),'tol',1e-8);
end
function m=margin35(d,v,a,H)
% min over compact time of max of quadratic lower envelopes. No time grid.
% t=H*s for finite; t=(1 second)*s/(1-s) for infinite horizon.
if any(~isfinite([d;v;a])),m=-inf;return;end
C=d(:);if isinf(H),B=v(:)-2*C;A=C-v(:)+.5*a(:);else,B=H*v(:);A=.5*H^2*a(:);end
n=numel(C);ts=[0;1];
for i=1:n
 if A(i)~=0,ts(end+1,1)=-B(i)/(2*A(i));end %#ok<AGROW>
 for j=1:i-1,ts=[ts;roots35(A(i)-A(j),B(i)-B(j),C(i)-C(j))];end %#ok<AGROW>
end
ts=ts(isfinite(ts)&ts>=0&ts<=1);m=min(max(A.*(ts'.^2)+B.*ts'+C,[],1));
end
function z=roots35(A,B,C)
if A==0,if B==0,z=zeros(0,1);else,z=-C/B;end;return;end
d=B^2-4*A*C;if d<0||~isfinite(d),z=zeros(0,1);return;end
if d==0,z=-B/(2*A);return;end
sg=1;if B<0,sg=-1;end;t=-.5*(B+sg*sqrt(d));if t==0,z=[(-B-sqrt(d))/(2*A);(-B+sqrt(d))/(2*A)];else,z=[t/A;C/t];end
end

function cap=cap36(gr,b,radius,D)
% q belongs to the unit sphere intersected with ||q+b||<=radius.
% Exact projection endpoints of that spherical cap, in exact arithmetic.
if gr.ground,cap=gr.cap;return;end
if ~isfinite(radius)||radius<0,cap=inf(size(gr.n,1),1);return;end
c=max(-1,min(1,1-radius^2/2));z=max(-1,min(1,-gr.n*b));
s=sqrt(max(0,(1-z.^2)*(1-c^2)));zlo=z*c-s;zhi=z*c+s;
zlo(-z>=c)=-1;zhi(z>=c)=1;zlo=max(-1,min(1,zlo));zhi=max(-1,min(1,zhi));
cap=max(at36(gr,zlo,D),at36(gr,zhi,D));
end
function a=at36(gr,z,D)
pt=gr.part;qi=pt(2)+pt(3)*z.^2;qo=sum((gr.n*gr.Qo).*gr.n,2);
if D.mode==1,r=sqrt(qi)+sqrt(qo);else,r=sqrt(qi./gr.eta+qo./(1-gr.eta));end
a=(pt(1)-D.k)*z+r+D.clear;
end
function [sg,pw,gg,gap]=audit36(x,D,O) %#ok<INUSD>
% Direct instantaneous original shape support and PW lower bound, distinct
% from cone upper bounds in the proof. Numerical audit only (sampled).
a=state34(x,D);q=x(14:16);sg=inf;pw=inf;gg=inf;gap=inf;
for ii=1:numel(D.groups)
 gr=D.groups{ii};pt=gr.part;z=gr.n*q;qi=pt(2)+pt(3)*z.^2;d=gr.n*(a.p-gr.o)+(D.k-pt(1))*z;
 if gr.ground,gg=min(gg,min(d-sqrt(qi)));gap=min(gap,min(d-sqrt(qi)));continue;end
 qo=sum((gr.n*gr.Qo).*gr.n,2);h=d-sqrt(qi)-sqrt(qo);sg=min(sg,max(h));
 if D.mode==6
  g=d-sqrt(qi./gr.eta+qo./(1-gr.eta));gap=min(gap,max(g));
  % Cauchy-Schwarz gives lower bound on true PW contact value for each eta.
  pw=min(pw,max((max(d,0).^2)./(qi./gr.eta+qo./(1-gr.eta))));
 else,gap=min(gap,max(h));end
end
end
function a=state34(x,C)
b=b34(x(1:4));q=x(14:16);qd=cross(x(17:19),q);w=x(5:7);y=sqrt(C.J).*w;
a=struct('b',b,'w',w,'y',y,'s',norm(y),'p',x(8:10)-C.k*q,'v',x(11:13)-C.k*qd,'E',sqrt(max(0,0.5*sum((b+q).^2)+C.mu*(qd'*qd)/(2*C.Tstar))),'beta',acos(max(-1,min(1,b(3)))));
end
function ok=angle34(beta,E,C)
ok=isfinite(beta)&&isfinite(E)&&beta<=C.body&&E<=sqrt(2)&&E>=0&&beta+2*asin(min(1,E/sqrt(2)))<=C.cab;
end
function ok=cover34(d,v,a,H,tol)
% Exact-real criterion: union of polynomial nonnegative intervals covers [0,H].
% Double precision implementation is NOT a directed-rounding certificate.
if any(~isfinite([d(:);v(:);a(:)])),ok=false;return;end
I=zeros(0,2);for j=1:numel(d),I=[I;interval34(.5*a(j),v(j),d(j)-tol)];end %#ok<AGROW>
I=sortrows(I,1);last=0;ok=false;
for j=1:size(I,1),if I(j,1)>last,return;end;last=max(last,I(j,2));if last>=H,ok=true;return;end,end
end
function I=interval34(A,B,C)
I=zeros(0,2);
if A==0
 if B==0,if C>=0,I=[0,inf];end;return;end
 z=-C/B;if B>0,I=[max(0,z),inf];elseif z>=0,I=[0,z];end;return;
end
dis=B^2-4*A*C;if ~isfinite(dis),return;end
if dis<=0
 if A>0,I=[0,inf];elseif dis==0,z=-B/(2*A);if z>=0,I=[z,z];end,end
 return;
end
sg=1;if B<0,sg=-1;end;t=-.5*(B+sg*sqrt(dis));if t==0,z=sort([(-B-sqrt(dis))/(2*A),(-B+sqrt(dis))/(2*A)]);else,z=sort([t/A,C/t]);end
if A>0,raw=[-inf,z(1);z(2),inf];else,raw=z;end
for j=1:size(raw,1),l=max(0,raw(j,1));if raw(j,2)>=l,I(end+1,:)=[l,raw(j,2)];end,end %#ok<AGROW>
end
function b=b34(q)
b=[2*(q(2)*q(4)+q(1)*q(3));2*(q(3)*q(4)-q(1)*q(2));q(1)^2-q(2)^2-q(3)^2+q(4)^2];
end
function q=qmul34(a,b),q=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];end
function R=rot34(v),s=norm(v);K=[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];R=eye(3)+sin(s)/s*K+(1-cos(s))/s^2*K*K;end
function v=readbox34(raw,n),s=regexp(raw,['(?m)^\s*' n '\s*=\s*\[([^\]]+)\]'],'tokens','once');assert(~isempty(s),'REV034:InputBox','Input bounds not found in original HLC');v=sscanf(strrep(s{1},';',' '),'%f');assert(numel(v)==4);end

function D=cert40(x,C,O,qt,T,R,k)
% Certificate constants, not an additional control mode. Scalar rectangular
% resources bound arbitrary SO(3) axis and rate with actual ZOH torques.
D=C;D.valid39=false;H=C.H;J=C.J;gm=(max(J)-min(J))/(2*min(J));W=1.25*k*2*R;L=2*gm*W;den=1-L*H;h=k*H;
if ~(T>0&&T>=C.lo(1)&&T<=C.hi(1)&&R>0&&k>0&&h<1&&den>0),return;end
cw=L*H/(2*den);cd=h*(.5+L*H/(6*den));th=R*(1+cd);if th>=pi/2||k*(2+cw)*R>=W,return;end
loglip=th/(2*sin(th/2));A=[1-h,cd;h,loglip*cd+cw];rrow=[1,2*cd];
if any(A*ones(2,1)>=1)||any(rrow*A>rrow),return;end
p=H*rrow/(eye(2)-A);if any(p<=0)||any(J*(k*R/H+gm*(2*k*R)^2)>min(-C.lo(2:4),C.hi(2:4))),return;end
D.Tstar=T;D.qs39=qt;D.bs39=b34(qt);D.beta39=acos(max(-1,min(1,D.bs39(3))));D.gain39=k;D.rad39=R;D.W39=W;D.L39=L;D.den39=den;D.theta39=th;D.loglip39=loglip;D.A39=A;D.rrow39=rrow;D.p39=p;D.valid39=true;
if ~isempty(O),D=groups40(D,O);end
end
function D=groups40(D,O)
% Geometry exactly the original component shapes. No preselected normals.
D.groups=D.baseG;
for j=1:numel(O)
 for ii=1:size(D.parts,1)
  pt=D.parts(ii,:);Qo=O{j}.R*diag(O{j}.axes.^2)*O{j}.R';
  D.groups{end+1}=struct('n',zeros(0,3),'o',O{j}.o,'ground',false,'part',pt,'Qo',Qo,'rmin',min(O{j}.axes),'eta',zeros(0,1));
 end
end
end

function [D,ok,stat]=search40(x,C,O,cfg,old)
% First try retaining old witness parameters on the current sensor snapshot.
% If not certified, optimize a continuous SO(3) chart and thrust.
% Budget limits are solver limits, not certificates of infeasibility.
D=C;D.valid39=false;ok=false;stat=struct('evals',0,'margin',-inf,'direct',0,'solves',0,'normalCalls',0,'normalMs',0,'reused',0,'poseDirect',0,'supportCalls',0,'coverCalls',0,'envelopeCalls',0);
template=groups40(C,O);
if ~isempty(old)&&isfield(old,'valid39')&&old.valid39
 dc=old;dc.groups=template.groups;matched=false(1,numel(dc.groups));
 for j=1:numel(dc.groups)
  g=dc.groups{j};
  for jj=1:numel(old.groups)
   h=old.groups{jj};
   if isequal(g.ground,h.ground)&&isequal(g.o,h.o)&&isequal(g.part,h.part)&&isequal(g.Qo,h.Qo)
    dc.groups{j}=h;matched(j)=true;break;
   end
  end
 end
 stat.reused=nnz(matched);
 % First attempt only missing proof rows. Matched rows are verified once
 % by the unchanged final membership test, not re-optimized.
 [dc,m,fs,pass]=fill43(x,dc,cfg,~matched);
 addstats(fs);stat.evals=1;stat.margin=m;
 if pass,D=dc;ok=true;return;end
end
q0=x(1:4);b=b34(q0);T0=min(C.hi(1),max(C.lo(1),1.025*C.M*C.g/max(b(3),.2)));
% Normalized unconstrained chart: rotation-vector exponential covers SO(3),
% thrust mapped by box clamp. No array of preferred direction/tilt candidates.
opts=optimset('Display','off','MaxFunEvals',cfg.poseEvals,'MaxIter',cfg.poseEvals,'TolX',1e-4,'TolFun',1e-7,'OutputFcn',@stop);
% First certify the measured attitude directly; no search if it works.
haveFirst=false;firstValue=nan;seed=ones(4,1);
y0=obj(seed);firstValue=y0;haveFirst=true;if ok,stat.poseDirect=1;return;end
% Still a local feasibility search for a COMMON proof attitude, not measured
% attitude estimation. No inner fminsearch in the default support algorithm.
fminsearch(@obj,seed,opts);
 function stopNow=stop(~,~,~),stopNow=ok;end
 function addstats(fs)
  stat.direct=stat.direct+fs.direct;stat.solves=stat.solves+fs.solves;stat.normalCalls=stat.normalCalls+fs.normalCalls;stat.normalMs=stat.normalMs+fs.normalMs;stat.supportCalls=stat.supportCalls+fs.supportCalls;stat.coverCalls=stat.coverCalls+fs.coverCalls;stat.envelopeCalls=stat.envelopeCalls+fs.envelopeCalls;
 end
 function y=obj(z)
  if ok,y=-max(stat.margin,0);return;end
  if haveFirst&&isequal(z,ones(4,1)),y=firstValue;return;end
  stat.evals=stat.evals+1;v=z(1:3)-1;theta=norm(v);if theta==0,dq=[1;0;0;0];else,dq=[cos(theta/2);sin(theta/2)*v/theta];end
  qt=qmul34(dq,q0);qt=qt/norm(qt);T=min(C.hi(1),max(C.lo(1),T0+2*(z(4)-1)));
  e=log39(qt,q0);k=8;R=.03;
  for h=1:8,R=max(.03,1.01*max(norm(e),norm(x(5:7)+k*e)/k));k=min(8,.75*C.H/(max(C.J)*R));end
  R=max(.03,1.01*max(norm(e),norm(x(5:7)+k*e)/k));
  dc=cert40(x,template,{},qt,T,R,k);
  if ~dc.valid39,y=10+R;return;end
  [dc,m,fs,pass]=fill43(x,dc,cfg);addstats(fs);if ~isfinite(m),y=10+R;return;end
  y=-m;if m>stat.margin,stat.margin=m;end
  if pass,D=dc;ok=true;stat.margin=m;end
 end
end

function [D,m,fs,ok]=fill43(x,D,cfg,allowNew)
% One exact-real membership pass. Uncovered rows alone need envelope margin.
% Covered row margins are nonnegative, so ignoring their positive values
% cannot change the negative minimum on an unsuccessful pose (exact real).
if nargin<4,allowNew=true(1,numel(D.groups));end
fs=struct('direct',0,'solves',0,'normalCalls',0,'normalMs',0,'supportCalls',0,'coverCalls',0,'envelopeCalls',0);
ok=false;m=-inf;if ~D.valid39||any(~isfinite(x)),return;end
a=state39(x,D);rr=resources39(a,D);m=min(rr);if any(~isfinite(rr)|rr<0),return;end
ok=true;
for j=1:numel(D.groups)
 gr=D.groups{j};ss=0;mg=-inf;covered=false;
 if ~isempty(gr.n)
  [d,v,A,c]=coef40(gr,a,D);covered=gate(d,v,A,c);
  if ~covered,[mg,ss]=score(d,v,A,c);end
 end
 if ~covered&&~gr.ground&&allowNew(j)
  for it=1:cfg.exchangeSteps
   tn=tic;[n,eta,val,ns]=normal40(gr,a,D,ss,cfg);fs.normalMs=fs.normalMs+1000*toc(tn);
   fs.direct=fs.direct+ns.direct;fs.solves=fs.solves+ns.solves;fs.normalCalls=fs.normalCalls+ns.calls;fs.supportCalls=fs.supportCalls+ns.support;
   if ~isfinite(val),break;end
   if ~isempty(gr.n)&&any(vecnorm(gr.n-n,2,2)<1e-9 & abs(gr.eta-eta)<1e-9),break;end
   gr.n(end+1,:)=n;gr.eta(end+1,1)=eta;
   [d,v,A,c]=coef40(gr,a,D);covered=gate(d,v,A,c);if covered,break;end
   [mg,ss]=score(d,v,A,c);if val<0&&it>1,break;end
  end
 end
 D.groups{j}=gr;
 if ~covered,ok=false;m=min(m,mg);end
end
if ok,m=0;end % acceptance is Boolean; this is not a quantitative margin
 function pass=gate(d,v,A,c)
  fs.coverCalls=fs.coverCalls+1;pass=cover34([d;d],[v-c*a.P;v],[A;A-c*a.R],inf,0);
 end
 function [v0,s0]=score(d,v,A,c)
  fs.envelopeCalls=fs.envelopeCalls+1;[v0,s0]=worst40(d,v,A,c,a);
 end
end

function [D,m,fs]=fill40(x,D,cfg,mask,needMargin)
if nargin<4,mask=true(1,numel(D.groups));end
if nargin<5,needMargin=true;end
fs=struct('direct',0,'solves',0,'normalCalls',0,'normalMs',0,'supportCalls',0);
a=state39(x,D);rr=resources39(a,D);m=min(rr);if any(~isfinite(rr))||m<0,return;end
for j=reshape(find(mask),1,[])
 gr=D.groups{j};
 if gr.ground,[d,v,A,c]=coef40(gr,a,D);[mg,~]=worst40(d,v,A,c,a);m=min(m,mg);continue;end
 ss=0;mg=-inf;
 if ~isempty(gr.n)
  [d,v,A,c]=coef40(gr,a,D);
  if cfg.fastAdmission&&~needMargin&&cover34([d;d],[v-c*a.P;v],[A;A-c*a.R],inf,0),continue;end
  [mg,ss]=worst40(d,v,A,c,a);
  if cover34([d;d],[v-c*a.P;v],[A;A-c*a.R],inf,0),m=min(m,mg);continue;end
 end
 for it=1:cfg.exchangeSteps
  tn=tic;[n,eta,val,ns]=normal40(gr,a,D,ss,cfg);fs.normalMs=fs.normalMs+1000*toc(tn);
  fs.direct=fs.direct+ns.direct;fs.solves=fs.solves+ns.solves;fs.normalCalls=fs.normalCalls+ns.calls;fs.supportCalls=fs.supportCalls+ns.support;
  if ~isfinite(val),break;end
  if ~isempty(gr.n)&&any(vecnorm(gr.n-n,2,2)<1e-9 & abs(gr.eta-eta)<1e-9),break;end
  gr.n(end+1,:)=n;gr.eta(end+1,1)=eta;
  [d,v,A,c]=coef40(gr,a,D);
  covered=cover34([d;d],[v-c*a.P;v],[A;A-c*a.R],inf,0);
  if cfg.fastAdmission&&covered&&~needMargin,mg=0;break;end
  [mg,ss]=worst40(d,v,A,c,a);
  if covered,break;end
  if val<0 && it>1,break;end
 end
 D.groups{j}=gr;m=min(m,mg);

end
end
function [d,v,A,c]=coef40(gr,a,D)
n=gr.n;c=D.Tstar/D.M*dir39(n,D);d=n*(a.p-gr.o)-cap36(gr,D.bs39,a.Z,D)-D.tol;v=n*a.v;A=D.Tstar/D.M*(n*D.bs39)-D.g*n(:,3);
end
function [m,s]=worst40(d,v,A,c,a)
if isempty(d),m=-inf;s=0;return;end
C=[d;d];B=[v-c*a.P;v]-2*C;Q=C-[v-c*a.P;v]+.5*[A;A-c*a.R];
[i,j]=find(tril(true(numel(C)),-1));aa=Q(i)-Q(j);bb=B(i)-B(j);cc=C(i)-C(j);
lin=aa==0&bb~=0;quad=aa~=0;disc=bb.^2-4*aa.*cc;dr=quad&disc==0;pos=quad&disc>0&isfinite(disc);
ap=aa(pos);bp=bb(pos);cp=cc(pos);sg=ones(size(bp));sg(bp<0)=-1;t=-.5*(bp+sg.*sqrt(disc(pos)));nz=t~=0;
if any(~nz),[m,s]=worst41scalar(d,v,A,c,a);return;end
st=Q~=0;ts=[0;1;-B(st)./(2*Q(st));-cc(lin)./bb(lin);-bb(dr)./(2*aa(dr));t(nz)./ap(nz);cp(nz)./t(nz)];
ts=ts(isfinite(ts)&ts>=0&ts<=1);[m,k]=min(max(Q.*ts'.^2+B.*ts'+C,[],1));s=ts(k);
end
function [m,s]=worst41scalar(d,v,A,c,a)
% Compact time exact-real lower envelope: endpoints, stationary points and
% pairwise intersections. Time scale is 1 second. No fixed time grid.
if isempty(d),m=-inf;s=0;return;end
C=[d;d];B=[v-c*a.P;v]-2*C;Q=C-[v-c*a.P;v]+.5*[A;A-c*a.R];ts=[0;1];
for i=1:numel(C)
 if Q(i)~=0,ts(end+1,1)=-B(i)/(2*Q(i));end
 for j=1:i-1,ts=[ts;roots35(Q(i)-Q(j),B(i)-B(j),C(i)-C(j))];end
end
ts=ts(isfinite(ts)&ts>=0&ts<=1);[m,i]=min(max(Q.*ts'.^2+B.*ts'+C,[],1));s=ts(i);
end
function [n,eta,val,ns]=normal40(gr,a,D,s,cfg)
% Convex support-point separation at ONE compact time, no generic optimizer.
% For fixed eta the cap is a support function of a convex hull; FW iterates
% are feasible points of that hull. Only positive gap is a certificate.
if cfg.legacyNormal,[n,eta,val,ns]=legacyNormal42(gr,a,D,s,cfg);return;end
ns=struct('direct',0,'solves',0,'calls',0,'support',0);
w=(1-s)^2;z=(a.p-gr.o)*w+a.v*s*(1-s)+.5*(D.Tstar/D.M*D.bs39-D.g*[0;0;1])*s^2;
K=D.Tstar/D.M*min(.5*a.R*s^2,a.P*s*(1-s));b=D.bs39;
% Include the original component center, not the COM alone.
z0=z+w*(gr.part(1)-D.k)*b;
if norm(z0)==0,z0=z;end;if norm(z0)==0,z0=b;end
n=z0'/norm(z0);eta=eta42(gr,a,D,n);val=gap42(n,eta,gr,a,D,s);
if val>0,ns.direct=1;return;end
% q=-b belongs to the certified cone; cap >= its spherical inner support.
% This bound only rejects a proof parameter at this time, never a physical state.
upper=norm(z0)-w*(sqrt(gr.part(2))+gr.rmin+D.clear+D.tol);
if upper<0,return;end
% eta held fixed in each convex hull iteration. A second eta is proposed
% analytically from the best direction; each accepted row is still verified.
for pass=1:1+(D.mode==6)
 et=eta42(gr,a,D,n);nn=n';y=support42(gr,a,D,nn,et,w,K);ns.support=ns.support+1;
 for it=1:cfg.supportSteps
  r=z-y;nr=norm(r);if nr==0,break;end;nn=r/nr;
  h=support42(gr,a,D,nn,et,w,K);ns.support=ns.support+1;
  v=gap42(nn',et,gr,a,D,s);if v>val,n=nn';eta=et;val=v;end
  if val>0,return;end
  d=h-y;dd=d'*d;if dd==0,break;end
  alpha=max(0,min(1,(r'*d)/dd));if alpha==0,break;end;y=y+alpha*d;
 end
end
end
function eta=eta42(gr,a,D,n)
eta=.5;if D.mode~=6,return;end
[zl,zh]=coneEnds42(n',D.bs39,a.Z);qi=gr.part(2)+gr.part(3)*max(zl^2,zh^2);qo=n*gr.Qo*n';eta=sqrt(qi)/(sqrt(qi)+sqrt(qo));
end
function [zl,zh]=coneEnds42(n,b,Z)
c=max(-1,min(1,1-Z^2/2));zz=max(-1,min(1,-n'*b));ss=sqrt(max(0,(1-zz^2)*(1-c^2)));zl=zz*c-ss;zh=zz*c+ss;if -zz>=c,zl=-1;end;if zz>=c,zh=1;end;zl=max(-1,min(1,zl));zh=max(-1,min(1,zh));
end
function y=support42(gr,a,D,n,eta,w,K)
% Exact-real support point of the compact Minkowski body, fixed eta.
b=D.bs39;pt=gr.part;[zl,zh]=coneEnds42(n,b,a.Z);g=gr;g.n=n';g.eta=eta;
if at36(g,zl,D)>at36(g,zh,D),zz=zl;else,zz=zh;end
c=max(-1,min(1,1-a.Z^2/2));p=-b;t=p-n*(n'*p);
if norm(t)<=32*eps,[~,ii]=min(abs(n));t=zeros(3,1);t(ii)=1;t=t-n*(n'*t);end;t=t/norm(t);
q=zz*n+sqrt(max(0,1-zz^2))*t; % maximizes p dot q at selected projection
qi=pt(2)*n+pt(3)*q*(q'*n);qo=gr.Qo*n;
if D.mode==1,shape=qi/sqrt(n'*qi)+qo/sqrt(n'*qo);else,Qn=qi/eta+qo/(1-eta);shape=Qn/sqrt(n'*Qn);end
perp=n-b*(b'*n);if norm(perp)>0,perp=perp/norm(perp);else,perp=zeros(3,1);end
% For n parallel to b, zero is an admissible support point of the disk.
y=w*((pt(1)-D.k)*q+shape+(D.clear+D.tol)*n)+K*(perp+sign(n'*b)*D.theta39/2*b);
end
function v=gap42(n,eta,gr,a,D,s)
g=gr;g.n=n;g.eta=eta;[d,v0,A,c]=coef40(g,a,D);v=d*(1-s)^2+v0*s*(1-s)+.5*A*s^2-c*min(.5*a.R*s^2,a.P*s*(1-s));
end

function [n,eta,val,ns]=legacyNormal42(gr,a,D,s,cfg)
% continuous S^2 chart via sphere exponential; eta in (0,1).
% Geometric starting point only, not a finite list of acceptable normals.
z=(a.p-gr.o)*(1-s)^2+a.v*s*(1-s)+.5*(D.Tstar/D.M*D.bs39-D.g*[0;0;1])*s^2;
if norm(z)==0,z=D.bs39;end;n0=z/norm(z);
ns=struct('direct',0,'solves',0,'calls',0,'support',0);
if cfg.fastAdmission
 % Continuous geometric proposal; no fixed preferred directions. H06 eta
 % minimizes the radius term for the larger endpoint qi. It need not
 % minimize the full cap, and is accepted only by the unchanged proof.
 n=n0';eta=.5;
 if D.mode==6
  r=max(-1,min(1,1-a.Z^2/2));zz=max(-1,min(1,-n*D.bs39));ss=sqrt(max(0,(1-zz^2)*(1-r^2)));
  zl=zz*r-ss;zh=zz*r+ss;if -zz>=r,zl=-1;end;if zz>=r,zh=1;end
  zl=max(-1,min(1,zl));zh=max(-1,min(1,zh));qi=gr.part(2)+gr.part(3)*max(zl^2,zh^2);qo=n*gr.Qo*n';
  eta=sqrt(qi)/(sqrt(qi)+sqrt(qo));
 end
 g=gr;g.n=n;g.eta=eta;[d,v,A,c]=coef40(g,a,D);
 val=d*(1-s)^2+v*s*(1-s)+.5*A*s^2-c*min(.5*a.R*s^2,a.P*s*(1-s));
 if isfinite(val)&&val>0,ns.direct=1;return;end
end
B=null(n0');
opts=optimset('Display','off','MaxFunEvals',cfg.normalEvals,'MaxIter',cfg.normalEvals,'TolX',1e-5,'TolFun',1e-8);
% Shift chart coordinates so MATLAB default simplex has useful initial scale.
p0=ones(2+(D.mode==6),1);[y,f,~,out]=fminsearch(@obj,p0,opts);[n,eta]=decode(y);val=-f;ns.solves=1;ns.calls=out.funcCount;
 function [nn,ee]=decode(y)
  r=y(1:2)-1;h=norm(r);if h==0,nn=n0';else,nn=(cos(h)*n0+sin(h)/h*B*r)';end
  nn=nn/norm(nn);if D.mode==6,ee=1/(1+exp(-max(-30,min(30,2*(y(3)-1)))));else,ee=.5;end
 end
 function f=obj(y)
  [nn,ee]=decode(y);g=gr;g.n=nn;g.eta=ee;[d,v,A,c]=coef40(g,a,D);f=-(d*(1-s)^2+v*s*(1-s)+.5*A*s^2-c*min(.5*a.R*s^2,a.P*s*(1-s)));
 end
end

function world=world40(O)
% Test-only simulator world. No world object reaches the filter.
parts=repmat(struct('kind','ellipsoid','center',zeros(3,1),'params',struct('axes',ones(3,1)),'R',eye(3),'obstacleName',''),1,numel(O));
for j=1:numel(O),parts(j).center=O{j}.o;parts(j).params.axes=O{j}.axes;parts(j).R=O{j}.R;parts(j).obstacleName=sprintf('static_%d',j);end
world=struct('parts',parts,'approximation','single_ellipsoid');
end
function [O,ids,pc]=observe40(world,x,C,sensorCfg,oldO,oldIds)
% Test harness only. Production consumes agent.sensor.result directly.
pc=x(8:10)-C.P.cableL*x(14:16);[obs,report]=ra_sim_sensor_detect(world,pc,sensorCfg);
pc=report.centerTrue;[O,ids]=snapshot41(obs,oldO,oldIds);
end
function [O,ids]=snapshot41(obs,oldO,oldIds)
% Current sensor result only; no persistent obstacle map. Full object parts
% returned by the sensor are kept. Object name alone is NOT a part ID.
assert(isstruct(obs)&&isfield(obs,'parts')&&isstruct(obs.parts),'REV043:Snapshot');
if isfield(obs,'dynamicIndices'),assert(isempty(obs.dynamicIndices),'REV043:StaticOnly');end
O=cell(1,numel(obs.parts));ids=O;names=O;
for i=1:numel(obs.parts)
 p=obs.parts(i);names{i}=char(p.obstacleName);id=sprintf('%s#%d',names{i},nnz(strcmp(names(1:i),names{i})));
 if strcmp(p.kind,'sphere'),ax=repmat(p.params.radius,3,1);else,assert(strcmp(p.kind,'ellipsoid'),'REV043:Shape');ax=p.params.axes(:);end
 o=struct('o',p.center(:),'R',p.R,'axes',ax,'amin',min(ax));ix=find(strcmp(oldIds,id),1);
 if ~isempty(ix),assert(isequal(oldO{ix},o),'REV043:StaticSnapshotChanged');end
 O{i}=o;ids{i}=id;
end
[ids,ix]=sort(ids);O=O(ix);
end
function [ok,r]=unseen40(x,u,C,pc,R)
% Sufficient whole-hold containment in the current observed-free sensor ball.
% qdot=wL x q, |wLdot|<=T/mu; pCOMddot=T/M*b-g*e3.
% Does not assert any next-map membership. Exact-real arithmetic only.
a=state34(x,C);H=C.H;T=u(1);q=x(14:16);p0=a.p;
move=norm(a.v)*H+.5*(T/C.M+C.g)*H^2;dq=min(2,H*norm(x(17:19))+.5*T/C.mu*H^2);
r=0;for i=1:size(C.parts,1),pt=C.parts(i,:);p=p0+(C.k-pt(1))*q;r=max(r,norm(p-pc)+move+abs(C.k-pt(1))*dq+sqrt(pt(2)+pt(3))+C.clear);end
ok=isfinite(r)&&r<R;
end
function e=log39(qs,q)
a=qmul34([qs(1);-qs(2:4)],q);if a(1)<0,a=-a;end;v=norm(a(2:4));if v==0,e=zeros(3,1);else,e=2*atan2(v,a(1))/v*a(2:4);end
end
function a=state39(x,D)
a=state34(x,D);a.e=log39(D.qs39,x(1:4));a.vr=a.w+D.gain39*a.e;a.r=[norm(a.e);norm(a.vr)/D.gain39];q=x(14:16);qd=cross(x(17:19),q);a.z=sqrt(sum((q+D.bs39).^2)+D.mu/D.Tstar*(qd'*qd));a.P=D.p39*a.r;a.R=D.rrow39*a.r;a.Z=a.z+sqrt(D.Tstar/D.mu)*a.P;
end
function u=witness39(x,D),u=[D.Tstar;witness39torque(x,D)];end
function u=witness39torque(x,D),w=x(5:7);e=log39(D.qs39,x(1:4));u=cross(w,D.J.*w)-D.J.*(w+D.gain39*e)/D.H;end
function c=dir39(N,D),b=D.bs39;z=N*b;c=sqrt(max(0,1-z.^2))+abs(z)*D.theta39/2;end
function r=resources39(a,D),r=[D.rad39-a.r;D.body-D.beta39-D.theta39;2-a.Z;D.cab-D.beta39-2*asin(max(0,min(1,a.Z/2)))];end
function m=rows39(x,D)
if ~isfield(D,'valid39')||~D.valid39||any(~isfinite(x)),m=-inf;return;end
a=state39(x,D);m=resources39(a,D);if any(m<0),return;end
for j=1:numel(D.groups),gr=D.groups{j};n=gr.n;c=dir39(n,D);d=n*(a.p-gr.o)-cap36(gr,D.bs39,a.Z,D)-D.tol;v=n*a.v;A=D.Tstar/D.M*(n*D.bs39)-D.g*n(:,3);c=D.Tstar/D.M*c;m(end+1,1)=margin37([d;d],[v-c*a.P;v],[A;A-c*a.R],inf);end
end
function ok=member39(x,D)
% Exact-real certificate membership; numerical roots not outward rounded.
ok=false;if ~isfield(D,'valid39')||~D.valid39||any(~isfinite(x)),return;end
a=state39(x,D);rr=resources39(a,D);if any(~isfinite(rr)|rr<0),return;end
for j=1:numel(D.groups),gr=D.groups{j};n=gr.n;c=D.Tstar/D.M*dir39(n,D);d=n*(a.p-gr.o)-cap36(gr,D.bs39,a.Z,D)-D.tol;v=n*a.v;A=D.Tstar/D.M*(n*D.bs39)-D.g*n(:,3);if ~cover34([d;d],[v-c*a.P;v],[A;A-c*a.R],inf,0),return;end,end
ok=true;
end
function ok=box39(x,l,r,D)
% Whole-input-box proof: nonlinear gyro error, SO(3) log, cable energy,
% and unchanged physical shape constraints. No future input search.
ok=false;if ~isfield(D,'valid39')||~D.valid39||any(~isfinite([x;l;r]))||any(l>r|l<D.lo|r>D.hi),return;end
a=state39(x,D);H=D.H;k=D.gain39;g0=-cross(a.w,D.J.*a.w)./D.J;al=l(2:4)./D.J+g0;ar=r(2:4)./D.J+g0;
nb=@(x,y)norm(max(abs(x),abs(y)));B=nb(al,ar);V=nb(a.vr+H*al,a.vr+H*ar);de=D.L39*B*H^2/(2*D.den39);di=D.L39*B*H^3/(6*D.den39);dd=H/2*(k*a.r(2)+V)+di;th=a.r(1)+dd;
if max(norm(a.w),nb(a.w+H*al,a.w+H*ar))+de>=D.W39||th>D.theta39||D.beta39+D.theta39>D.body,return;end
ap=[(1-k*H)*a.r(1)+dd;V/k+k*H*a.r(1)+D.loglip39*dd+de/k];if any(ap>D.rad39),return;end
pp=D.p39*ap;rp=D.rrow39*ap;zp=a.z+sqrt(D.Tstar/D.mu)*H*(max(abs([l(1),r(1)]/D.Tstar-1))+r(1)/D.Tstar*th);Z=zp+sqrt(D.Tstar/D.mu)*pp;
if Z>2||D.beta39+2*asin(Z/2)>D.cab,return;end
for j=1:numel(D.groups)
 gr=D.groups{j};n=gr.n;c=dir39(n,D);d=n*(a.p-gr.o)-cap36(gr,D.bs39,Z,D)-D.tol;v=n*a.v;b=n*D.bs39-c*th;
 ah=min(l(1)*b,r(1)*b)/D.M-D.g*n(:,3);A=D.Tstar/D.M*(n*D.bs39)-D.g*n(:,3);c=D.Tstar/D.M*c;
 if ~cover34(d,v,ah,H,0),return;end
 dh=d+v*H+.5*ah*H^2;vh=v+ah*H;if ~cover34([dh;dh],[vh-c*pp;vh],[A;A-c*rp],inf,0),return;end
end
ok=true;
end
function K=prepare43(x,D)
K.a=state39(x,D);K.groups=cell(size(D.groups));
for j=1:numel(D.groups)
 gr=D.groups{j};n=gr.n;nb=n*D.bs39;
 K.groups{j}=struct('c',dir39(n,D),'d',n*(K.a.p-gr.o),'v',n*K.a.v,'nb',nb,'A',D.Tstar/D.M*nb-D.g*n(:,3));
end
end
function ok=box43(x,l,r,D,K)
% Whole-input-box proof: nonlinear gyro error, SO(3) log, cable energy,
% and unchanged physical shape constraints. No future input search.
ok=false;if ~isfield(D,'valid39')||~D.valid39||any(~isfinite([x;l;r]))||any(l>r|l<D.lo|r>D.hi),return;end
a=K.a;H=D.H;k=D.gain39;g0=-cross(a.w,D.J.*a.w)./D.J;al=l(2:4)./D.J+g0;ar=r(2:4)./D.J+g0;
nb=@(x,y)norm(max(abs(x),abs(y)));B=nb(al,ar);V=nb(a.vr+H*al,a.vr+H*ar);de=D.L39*B*H^2/(2*D.den39);di=D.L39*B*H^3/(6*D.den39);dd=H/2*(k*a.r(2)+V)+di;th=a.r(1)+dd;
if max(norm(a.w),nb(a.w+H*al,a.w+H*ar))+de>=D.W39||th>D.theta39||D.beta39+D.theta39>D.body,return;end
ap=[(1-k*H)*a.r(1)+dd;V/k+k*H*a.r(1)+D.loglip39*dd+de/k];if any(ap>D.rad39),return;end
pp=D.p39*ap;rp=D.rrow39*ap;zp=a.z+sqrt(D.Tstar/D.mu)*H*(max(abs([l(1),r(1)]/D.Tstar-1))+r(1)/D.Tstar*th);Z=zp+sqrt(D.Tstar/D.mu)*pp;
if Z>2||D.beta39+2*asin(Z/2)>D.cab,return;end
for j=1:numel(D.groups)
 gr=D.groups{j};q=K.groups{j};n=gr.n;c=q.c;d=q.d-cap36(gr,D.bs39,Z,D)-D.tol;v=q.v;b=q.nb-c*th;
 ah=min(l(1)*b,r(1)*b)/D.M-D.g*n(:,3);A=q.A;c=D.Tstar/D.M*c;
 if ~cover34(d,v,ah,H,0),return;end
 dh=d+v*H+.5*ah*H^2;vh=v+ah*H;if ~cover34([dh;dh],[vh-c*pp;vh],[A;A-c*rp],inf,0),return;end
end
ok=true;
end
function [u,D,F]=choose39(x,un,D0,C,O,opt,method,gain,xd,cfg) %#ok<INUSD>
% One certified set, one current-input optimization. The target proof is
% held between current sensor snapshot changes. No future input sequence or mode switch.
t0=tic;D=D0;u=[];F=struct('updated',false,'fallback',false,'solved',false,'cost',nan,'margin',nan,'setupMs',0,'solveMs',0,'verifyMs',0,'evals',0,'exitflag',nan,'objective',nan,'polyError',nan,'alpha',0,'route',0,'d1Iters',0,'d1Evals',0,'d1PolyMs',0,'d1OptMs',0,'d1Initial',nan,'boxAudit',nan,'L',[],'R',[]);
mid=(C.lo+C.hi)/2;sc=(C.hi-C.lo)/2;zn=(un-mid)./sc;
if ~member39(x,D),return;end;w=witness39(x,D);if any(~isfinite(w)|w<C.lo|w>C.hi),return;end;zw=(w-mid)./sc;uc=min(C.hi,max(C.lo,un));K=prepare43(x,D);
if method==1||all(abs(zn)<=1)
 F.evals=F.evals+1;if box43(x,uc,uc,D,K),F.L=uc;F.R=uc;u=uc;F.route=1;F.cost=sum(((u-un)./sc).^2);F.objective=F.cost;F.setupMs=1000*toc(t0);return;end
end
% Retain theorem witness as feasible even if conservative box gate rejects
% the degenerate box. No safety slack or elapsed-time termination.
a=0;b=1;L=w;R=w;for j=1:cfg.boxSteps,if j==1,t=1;else,t=(a+b)/2;end;l=(1-t)*w+t*C.lo;r=(1-t)*w+t*C.hi;F.evals=F.evals+1;if box43(x,l,r,D,K),a=t;L=l;R=r;if t==1,break;end;else,b=t;end,end
F.alpha=a;if a>0,F.L=L;F.R=R;end;F.setupMs=1000*toc(t0);ts=tic;u=w;F.route=3;
if a>0
 zl=(L-mid)./sc;zh=(R-mid)./sc;z=min(zh,max(zl,zn));
 if method==1,u=min(R,max(L,un));F.objective=sum(((u-un)./sc).^2);F.route=2;
 else
  tp=tic;pol=poly37(x,un,C,gain,xd);if ~isempty(cfg.d1Scale),pol.scale=cfg.d1Scale(:);end;F.d1PolyMs=1000*toc(tp);
  if numel(pol.scale)==4&&all(isfinite(pol.scale)&pol.scale>0)&&all(isfinite([pol.coeff(:);pol.raw]))
   [rw,~]=res(zw);[rz,~]=res(z);F.d1Initial=min(sum(rw.^2),sum(rz.^2));if sum(rw.^2)<sum(rz.^2),z=zw;end;F.solved=true;to=tic;
   if cfg.d1Legacy
    try,[zz,~,~,ef]=lsqnonlin(@res,z,zl,zh,opt);F.exitflag=ef;if all(isfinite(zz)&zz>=zl&zz<=zh)&&sum(res(zz).^2)<=sum(res(z).^2),z=zz;end;catch,F.exitflag=-999;end
   else
    [z,F.exitflag,F.d1Iters,F.d1Evals]=projectedGN43(@res,z,zl,zh,cfg.d1Steps,cfg.d1Backtrack);
   end
   F.d1OptMs=1000*toc(to);u=min(R,max(L,mid+sc.*z));F.objective=sum(res((u-mid)./sc).^2);if ~isfinite(F.objective)||F.objective>sum(rw.^2),u=w;F.objective=sum(rw.^2);F.route=3;else,F.route=2;end
  end
 end
end
F.solveMs=1000*toc(ts);tv=tic;if any(~isfinite(u)|u<C.lo|u>C.hi|u<L|u>R),u=[];return;end;F.cost=sum(((u-un)./sc).^2);F.fallback=isequal(u,w);F.verifyMs=1000*toc(tv);
 function [r,J]=res(z),[phi,Jphi]=basisGrad37(z);r=[(pol.coeff*phi-pol.raw)./pol.scale;sqrt(cfg.d1Reg)*(z-zn)];J=[(pol.coeff*Jphi)./pol.scale;sqrt(cfg.d1Reg)*eye(4)];end
end

function [z,flag,iters,evals]=projectedGN43(fun,z,l,h,steps,backs)
% A bounded numerical optimizer, not the safety proof. Each iterate is in
% the already certified box. Keep best monotone iterate, including start.
z=min(h,max(l,z));[r,J]=fun(z);evals=1;iters=0;flag=0;f=r'*r;
if ~isfinite(f)||any(~isfinite(J(:))),flag=-2;return;end
for k=1:steps
 g=J'*r;B=J'*J;scale=max(1,max(diag(B)));if any(~isfinite([g;B(:);scale])),flag=-2;return;end
 pg=z-min(h,max(l,z-g/scale));if norm(pg,inf)<=1e-8,flag=1;return;end
 free=(h>l)&~((z<=l&g>=0)|(z>=h&g<=0));d=zeros(size(z));
 if any(free),d(free)=-(B(free,free)+1e-8*scale*eye(nnz(free)))\g(free);end
 iters=k;accepted=false;
 for kind=1:2
  if kind==2,d=-g/scale;end
  for j=0:backs-1
   zz=min(h,max(l,z+2^(-j)*d));if isequal(zz,z)||any(~isfinite(zz)),continue;end
   [rr,JJ]=fun(zz);evals=evals+1;ff=rr'*rr;
   if isfinite(ff)&&all(isfinite(JJ(:)))&&ff<f,z=zz;r=rr;J=JJ;f=ff;accepted=true;break;end
  end
  if accepted,break;end
 end
 if ~accepted,flag=2;return;end
end
end

function m=margin37(d,v,a,H)
% Same candidates as REV036, vectorized pair roots; final old gate retained.
if any(~isfinite([d;v;a])),m=-inf;return;end
C=d(:);if isinf(H),B=v(:)-2*C;A=C-v(:)+.5*a(:);else,B=H*v(:);A=.5*H^2*a(:);end
[i,j]=find(tril(true(numel(C)),-1));aa=A(i)-A(j);bb=B(i)-B(j);cc=C(i)-C(j);
lin=aa==0&bb~=0;quad=aa~=0;disc=bb.^2-4*aa.*cc;doubleRoot=quad&disc==0;pos=quad&disc>0&isfinite(disc);ap=aa(pos);bp=bb(pos);cp=cc(pos);sg=ones(size(bp));sg(bp<0)=-1;t=-.5*(bp+sg.*sqrt(disc(pos)));nz=t~=0;
stat=A~=0;ts=[0;1;-B(stat)./(2*A(stat));-cc(lin)./bb(lin);-bb(doubleRoot)./(2*aa(doubleRoot));t(nz)./ap(nz);cp(nz)./t(nz)];
% t==0 is impossible in exact arithmetic when disc>0; guard underflow by scalar roots.
if any(~nz),m=margin35(d,v,a,H);return;end
ts=ts(isfinite(ts)&ts>=0&ts<=1);m=min(max(A.*(ts'.^2)+B.*ts'+C,[],1));
end
function xd=reference37(p,R,s,t)
xd=zeros(28,1);xd(1:3)=referencePos37(p,R,s,t);xd(4)=atan2(R(2,1),R(1,1));xd(5:7)=s*R(:,1);
end
function v=referencePos37(p,R,s,t),v=p+s*t*R(:,1);end
function [u,xd,why]=nominal37(x,xd,P,g)
u=nan(4,1);why='HLC_NONFINITE_OR_SINGULAR';q=x(1:4);yaw=atan2(2*(q(1)*q(4)+q(2)*q(3)),q(1)^2+q(2)^2-q(3)^2-q(4)^2);xd(4)=yaw-atan2(sin(yaw-xd(4)),cos(yaw-xd(4)));d=xd(:)';par=[P.m,P.J(:)',P.gravity,P.mL,P.cableL,0,0];
try
 vf=Vfd_SuspendedLoadxyDst([],g.dt,x,d,g.F1);vs=Vs_SuspendedLoadxyDst([],x,d,vf,par,g.F2,g.F3,g.F4);uf=Uf_SuspendedLoadxyDst([],x,d,vf,par);beta=Beta2_SuspendedLoadxyDst([],x,d,vf,par);if rcond(beta)<1e-12,return;end
 va=V2_alpha2_SuspendedLoadxyDst([],x,d,vf,vs',par);u=[uf(1);beta\va];if all(isfinite(u))&&isreal(u),why='SOURCE_HLC';else,u=nan(4,1);end
catch ME,why=['HLC_ERROR_' ME.identifier];u=nan(4,1);end
end
function p=poly37(x,un,C,g,xd)
% Fixed 40-node exact polynomial representation (degree T<=3, total tau<=2).
% Input basis is independent of obstacles, reference and physical parameters.
persistent nodes Vi
if isempty(nodes)
 E=eye(3);q=[zeros(3,1),E,-E,E(:,1)+E(:,2),E(:,1)+E(:,3),E(:,2)+E(:,3)];nodes=zeros(4,40);n=0;
 for t=[-1,-.5,.5,1],nodes(:,n+(1:10))=[t*ones(1,10);q];n=n+10;end
 V=basis37(nodes);Vi=V\eye(40);
end
mid=(C.lo+C.hi)/2;sc=(C.hi-C.lo)/2;U=[mid+sc.*nodes,un];r=residual37(jet37(x,U,C.P),g,xd);
p.coeff=r(:,1:40)*Vi;p.raw=r(:,41);
% Explicit test normalization: maximum sampled residual change per row,
% floor at one in corresponding derivative units. Not original REV033 weights.
p.scale=max(1,max(abs(r(:,1:40)-p.raw),[],2));
end
function V=basis37(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);q=[ones(size(t));a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];V=[q;q.*t;q.*t.^2;q.*t.^3];
end
function [phi,J]=basisGrad37(z)
% Analytic monomial Jacobian: never finite-difference the D1 objective.
t=z(1);a=z(2);b=z(3);c=z(4);q=[1;a;b;c;a*a;b*b;c*c;a*b;a*c;b*c];
D=[0 0 0;1 0 0;0 1 0;0 0 1;2*a 0 0;0 2*b 0;0 0 2*c;b a 0;c 0 a;0 c b];
phi=[q;t*q;t^2*q;t^3*q];J=[zeros(10,1),D;q,t*D;2*t*q,t^2*D;3*t^2*q,t^3*D];
end
function r=residual37(X,g,xd)
% True right-sided ZOH output jets; no derivatives of sampled Vfd values.
n=size(X,3);D=reshape(X(8:10,:,:),3,7,n).*reshape(factorial(0:6),1,7,1);ref=reshape(xd,4,7);err=D-ref(1:3,:);
% MATLAB implicit expansion of reference along input columns.
r=zeros(4,n);r(1,:)=reshape(err(3,3,:)+sum(reshape(g.F1,1,2,1).*err(3,1:2,:),2),1,n);
r(2,:)=reshape(err(1,7,:)+sum(reshape(g.F2,1,6,1).*err(1,1:6,:),2),1,n);
r(3,:)=reshape(err(2,7,:)+sum(reshape(g.F3,1,6,1).*err(2,1:6,:),2),1,n);
q=X(1:4,:,:);A=zeros(3,n);B=A;
for k=0:2
 A(k+1,:)=2*(conv37(q(1,:,:),q(4,:,:),k)+conv37(q(2,:,:),q(3,:,:),k));
 B(k+1,:)=conv37(q(1,:,:),q(1,:,:),k)+conv37(q(2,:,:),q(2,:,:),k)-conv37(q(3,:,:),q(3,:,:),k)-conv37(q(4,:,:),q(4,:,:),k);
end
az=atan2(A(1,:),B(1,:));den=A(1,:).^2+B(1,:).^2;assert(all(den>0),'REV043:YawSingular');num=B(1,:).*A(2,:)-A(1,:).*B(2,:);dy=num./den;ddy=(2*(B(1,:).*A(3,:)-A(1,:).*B(3,:))-dy.*2.*(A(1,:).*A(2,:)+B(1,:).*B(2,:)))./den;
r(4,:)=ddy-ref(4,3)+g.F4(1)*(az-ref(4,1))+g.F4(2)*(dy-ref(4,2));
end
function X=jet37(x,U,P)
% Fixed-size vectorized copy of the polynomial coefficient recurrence in
% generated CBF_REAL_ZOH_DIAG_EVAL. No state propagation or finite differences.
n=size(U,2);X=zeros(19,7,n);X(:,1,:)=repmat(x,1,1,n);T=U(1,:);J=P.J(:);
for k=0:5
 q=X(1:4,:,:);w=X(5:7,:,:);p=X(14:16,:,:);v=X(17:19,:,:);f=zeros(19,n);
 f(1,:)=-.5*(conv37(q(2,:,:),w(1,:,:),k)+conv37(q(3,:,:),w(2,:,:),k)+conv37(q(4,:,:),w(3,:,:),k));
 f(2,:)=.5*(conv37(q(1,:,:),w(1,:,:),k)+conv37(q(3,:,:),w(3,:,:),k)-conv37(q(4,:,:),w(2,:,:),k));
 f(3,:)=.5*(conv37(q(1,:,:),w(2,:,:),k)+conv37(q(4,:,:),w(1,:,:),k)-conv37(q(2,:,:),w(3,:,:),k));
 f(4,:)=.5*(conv37(q(1,:,:),w(3,:,:),k)+conv37(q(2,:,:),w(2,:,:),k)-conv37(q(3,:,:),w(1,:,:),k));
 f(5:7,:)=-cross37(w,J.*w,k)./J;if k==0,f(5:7,:)=f(5:7,:)+U(2:4,:)./J;end
 f(8:10,:)=reshape(X(11:13,k+1,:),3,n);b=zeros(3,k+1,n);qd=b;
 for j=0:k
  b(:,j+1,:)=reshape([2*(conv37(q(2,:,:),q(4,:,:),j)+conv37(q(1,:,:),q(3,:,:),j));2*(conv37(q(3,:,:),q(4,:,:),j)-conv37(q(1,:,:),q(2,:,:),j));conv37(q(1,:,:),q(1,:,:),j)-conv37(q(2,:,:),q(2,:,:),j)-conv37(q(3,:,:),q(3,:,:),j)+conv37(q(4,:,:),q(4,:,:),j)],3,1,n);
  qd(:,j+1,:)=reshape(cross37(v,p,j),3,1,n);
 end
 for j=0:k
  a=T.*dot37(p,b,j)-P.m*P.cableL*dot37(qd,qd,j);f(11:13,:)=f(11:13,:)+reshape(p(:,k-j+1,:),3,n).*a/(P.m+P.mL);
 end
 if k==0,f(13,:)=f(13,:)-P.gravity;end
 f(14:16,:)=reshape(qd(:,k+1,:),3,n);f(17:19,:)=-cross37(p,b,k).*T/(P.m*P.cableL);
 X(:,k+2,:)=reshape(f/(k+1),19,1,n);
end
end
function z=conv37(a,b,k)
n=size(a,3);z=zeros(1,n);for j=0:k,z=z+reshape(a(:,j+1,:),1,n).*reshape(b(:,k-j+1,:),1,n);end
end
function z=dot37(a,b,k)
n=size(a,3);z=zeros(1,n);for j=0:k,z=z+sum(reshape(a(:,j+1,:),3,n).*reshape(b(:,k-j+1,:),3,n),1);end
end
function z=cross37(a,b,k)
n=size(a,3);z=zeros(3,n);for j=0:k,z=z+cross(reshape(a(:,j+1,:),3,n),reshape(b(:,k-j+1,:),3,n),1);end
end
function cleanup37(p,d),path(p);if isfolder(d),rmdir(d,'s');end,end

function h=hash37(p)
f=fopen(p,'rb');assert(f>=0);g=onCleanup(@()fclose(f));b=fread(f,inf,'*uint8');m=java.security.MessageDigest.getInstance('SHA-256');m.update(typecast(b(:),'int8'));h=lower(reshape(dec2hex(typecast(m.digest(),'uint8'),2).',1,[]));
end
