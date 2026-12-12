function result = HLC_CBF_GENERATED_KERNEL_TEST_REV038(custom)
% REV038: certified input-box inner approximation, A/D1; audit is optional.
% Exact-real theorem only, not directed-rounding/deployment certificate.
% Not a production generator or REV033 replacement; no sensor/CARRY/RETURN integration.
% Exact-real proof: one ZOH interval and certified successor in union of K.
% A and D1-like true-ZOH residual difference; weights explicit test settings.
% Exact original component shapes; no replacement COM ball. H01 fixed support
% and H06 PW sufficient witnesses; original H01/H06 source not modified.
% No future input sequence, state rollout in the gate, or fixed commanded path.
if nargin<1,custom=struct();end
root=fileparts(mfilename('fullpath'));base=fullfile(root,'project');
if ~isfolder(fullfile(base,'model')),base=root;end
model=fullfile(base,'model');common=fullfile(model,'substance','CBF_GENERATOR','COMMON');
hlc=fullfile(base,'controller','HLC_CBF_CONTROLLER','@HLC_SUSPENDED_LOAD_CBF_REAL','HLC_SUSPENDED_LOAD_CBF_REAL.m');
assert(isfile(hlc)&&isfile(fullfile(common,'CBF_COMMON_MODEL.m'))&&isfile(fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV038:SourceTree');
assert(exist('lsqnonlin','file')~=0,'REV038:OptimizationToolbox');
oldpath=path;kernelDir=tempname;mkdir(kernelDir);guard=onCleanup(@()cleanup37(oldpath,kernelDir)); %#ok<NASGU>
names={'Vfd_SuspendedLoadxyDst','Vs_SuspendedLoadxyDst','Uf_SuspendedLoadxyDst','Beta2_SuspendedLoadxyDst','V2_alpha2_SuspendedLoadxyDst'};
for i=1:numel(names),copyfile(fullfile(fileparts(hlc),[names{i} '.m']),fullfile(kernelDir,[names{i} '.m']));end
zgen=fullfile(model,'substance','CBF_GENERATOR','REAL','HOCBF_ZOH_THRUST','GENERATED');
addpath(base,model,common,fullfile(base,'assets'),fullfile(base,'mode','SuspendedLoad'),zgen,kernelDir,'-begin');
for i=1:numel(names),assert(strcmp(which(names{i}),fullfile(kernelDir,[names{i} '.m'])),'REV038:GeneratedShadow');end
assert(strcmp(which('CBF_REAL_ZOH_DIAG_EVAL'),fullfile(zgen,'CBF_REAL_ZOH_DIAG_EVAL.m')),'REV038:GeneratedJetMissing');
assert(exist('lqrd','file')~=0,'REV038:ControlToolbox');
assert(strcmp(which('CBF_COMMON_MODEL'),fullfile(common,'CBF_COMMON_MODEL.m'))&&strcmp(which('CBF_COMMON_GEOMETRY'),fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV038:Shadowing');
D=DRONE_PARAM_SUSPENDED_LOAD('CURRENT_INPUT_TEST');P=struct('m',D.mass,'mL',D.loadmass,'cableL',D.cableL,'gravity',D.gravity,'J',[D.jx;D.jy;D.jz]);
PP=[P P];PP(2).mL=.14;PP(2).cableL=2;
cfg=struct('params',PP,'lo',readbox34(fileread(hlc),'low'),'hi',readbox34(fileread(hlc),'high'),'H',.025,'bodyDeg',40,'cableDeg',60,'clear',.05,'geometry',struct(),'ticks',120,'modes',[1 6],'azimuths',[0 .73],'scenes',1:3,'maxIterations',25,'initialTiltDeg',12,'initialSpeed',2.4,'tiltCases',[12 0],'methods',[1 2],'d1Scale',[],'d1Reg',1e-6,'audit',false,'boxSteps',8);
keys=fieldnames(custom);for i=1:numel(keys),assert(isfield(cfg,keys{i}),'REV038:UnknownOption');cfg.(keys{i})=custom.(keys{i});end
if isfield(custom,'initialTiltDeg')&&~isfield(custom,'tiltCases'),cfg.tiltCases=cfg.initialTiltDeg;end
cfg.lo=cfg.lo(:);cfg.hi=cfg.hi(:);assert(numel(cfg.lo)==4&&numel(cfg.hi)==4&&all(isfinite([cfg.lo;cfg.hi]))&&all(cfg.lo<cfg.hi)&&cfg.lo(1)>=0&&all(cfg.lo(2:4)<0)&&all(cfg.hi(2:4)>0));
assert(cfg.H>0&&cfg.bodyDeg>0&&cfg.bodyDeg<90&&cfg.cableDeg>0&&cfg.cableDeg<90&&cfg.clear>=0&&cfg.ticks>=1&&cfg.ticks==floor(cfg.ticks));
assert(cfg.initialTiltDeg>=0&&cfg.initialTiltDeg<cfg.bodyDeg&&cfg.initialSpeed>0&&all(ismember(cfg.modes,[1 6]))&&all(ismember(cfg.scenes,0:3))&&cfg.maxIterations>=1);
assert(all(ismember(cfg.methods,[0 1 2]))&&all(cfg.tiltCases>=0&cfg.tiltCases<cfg.bodyDeg)&&cfg.d1Reg>0);
assert(isscalar(cfg.audit)&&ismember(cfg.audit,[0 1])&&isscalar(cfg.boxSteps)&&cfg.boxSteps>=1&&cfg.boxSteps==floor(cfg.boxSteps));
opt=optimoptions('lsqnonlin','Display','none','MaxIterations',cfg.maxIterations,'SpecifyObjectiveGradient',true,'FunctionTolerance',1e-10,'StepTolerance',1e-10,'OptimalityTolerance',1e-8);
% Exact-real equivalence of cover and compact envelope; compare numeric implementation.
rng(35,'twister');reg=zeros(1000*double(cfg.audit),7);
for i=1:size(reg,1)
 d=randn(4,1);v=randn(4,1);a=randn(4,1);H=cfg.H;if mod(i,2)==0,H=inf;end
 m=margin35(d,v,a,H);b=cover34(d,v,a,H,0);f=margin37(d,v,a,H);reg(i,:)=[i,H,m,b,(m>=0)==b,f,abs(m-f)];
end
assert(isempty(reg)||(all(reg(:,5))&&max(reg(:,7))<1e-10),'REV038:CoverRegression');
% Independent sampled projection checks; not a substitute for analytic proof.
geomReg=zeros(400*double(cfg.audit),4);
for jj=1:size(geomReg,1)
 b=randn(3,1);b=b/norm(b);n=randn(1,3);n=n/norm(n);r=2*rand;
 v=randn(3,1);v=v-b*(b'*v);v=v/norm(v);ang=2*asin(r/2)*rand;q=-b*cos(ang)+v*sin(ang);
 pt=[2*rand,.01+rand,rand];eta=.05+.9*rand;gr=struct('ground',false,'n',n,'part',pt,'Qo',diag([.2,.4,.6].^2),'eta',eta);
 D=struct('k',rand,'clear',cfg.clear,'mode',1);m1=cap36(gr,b,r,D)-at36(gr,n*q,D);D.mode=6;m6=cap36(gr,b,r,D)-at36(gr,n*q,D);
 geomReg(jj,:)=[jj,r,m1,m6];
end
assert(all(all(geomReg(:,3:4)>=-1e-11)),'REV038:SupportBoundRegression');
rows=cell(0,30);logs=cell(0,34);evidence={};jetAudit=zeros(0,4);attempts=cell(0,9);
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
    [x0,C,O,Rz]=fixture35(P,G,cfg,mode,az,max(1,scene));if scene==0,O={};C=certificate35(x0,C,O,C.Tstar);end;D0=C;init=member38(x0,D0);xu=x0;xu(1:4)=[cos(az/2);0;0;sin(az/2)];Cu=certificate35(xu,C,O,C.M*C.g*1.025);upright=member38(xu,Cu);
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
       jetAudit(end+1,:)=[ip,tilt,err,ep];assert(err<1e-9&&ep<1e-7,'REV038:JetRegression');
      end
    end
    % Independent runs with identical nominal feedback and initial state.
    % 0=clipped nominal, 1=A, 2=D1-like. A and D1 both use the union gate.
    for method=cfg.methods(:)'
     x=x0;D=D0;done=0;updates=0;interventions=0;fallback=0;solveCount=0;minSep=inf;minInner=inf;maxBody=0;maxCable=0;minTen=inf;minMember=inf;minPW=inf;minActualSupport=inf;minGround=inf;cost=0;ms=nan(cfg.ticks,1);X=x;U=zeros(4,0);UN=zeros(4,0);REF=zeros(28,0);status='COMPLETE';
     if method~=0&&~init,status='INITIAL_UNCERTIFIED';end
     if strcmp(status,'COMPLETE')
      for j=1:cfg.ticks
       t0=tic;th=tic;xd=reference37(xd0,Rz,cfg.initialSpeed,(j-1)*C.H);[un,xd,why]=nominal37(x,xd,P,gain);hlcms=1000*toc(th);
       if any(~isfinite(un)),status=why;attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
       u=min(C.hi,max(C.lo,un));F=struct('updated',false,'fallback',false,'solved',false,'cost',sum(((u-un)./((C.hi-C.lo)/2)).^2),'margin',nan,'setupMs',0,'solveMs',0,'verifyMs',0,'evals',0,'exitflag',nan,'objective',nan,'polyError',nan,'alpha',nan,'route',0);new=D;
       if method~=0
        try
        [u,new,F]=choose38(x,un,D,C,O,opt,method,gain,xd,cfg);
       catch ME
        status=['FILTER_ERROR_' ME.identifier];attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;
       end
        if isempty(u),status='UNKNOWN_CURRENT_CERTIFICATE';attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,1000*toc(t0),status};break;end
       end
       ms(j)=1000*toc(t0);attempts(end+1,:)={ip,mode,az,scene,tilt,method,j,ms(j),'APPLIED'}; % includes HLC, setup, solve, verification; excludes plant and audit
       [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,C.H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
       ta=tic;gap=inf;inner=inf;safe=nan;oldGate=nan;
       if cfg.audit
       safe=true;oldGate=gate35(x,u,new);
       if method==2
        pp=poly37(x,un,C,gain,xd);if ~isempty(cfg.d1Scale),pp.scale=cfg.d1Scale(:);end
        zz=(u-(C.lo+C.hi)/2)./((C.hi-C.lo)/2);rr=residual37(jet37(x,u,P),gain,xd);F.polyError=max(abs((pp.coeff*basis37(zz)-rr)./pp.scale));
       end % baseline inner-sphere overlap is positive evidence of collision, absence is not safety proof
       for l=1:size(Y,1)
        z=Y(l,:)';a=state34(z,new);q=z(14:16);qd=cross(z(17:19),q);cab=acos(max(-1,min(1,-q(3))));ten=P.mL/C.M*(-u(1)*(q'*a.b)+C.mu*(qd'*qd));
        [sg,pw,gg,proofGap]=audit36(z,new,O);gap=min(gap,proofGap);minActualSupport=min(minActualSupport,sg);minPW=min(minPW,pw);minGround=min(minGround,gg);
        for ig=1:numel(O),oo=O{ig};inner=min([inner,norm(z(8:10)-oo.o)-G.loadRadius-oo.amin,norm(z(8:10)-P.cableL*q-oo.o)-G.droneRadius-oo.amin]);end
        maxBody=max(maxBody,a.beta);maxCable=max(maxCable,cab);minTen=min(minTen,ten);safe=safe&&a.beta<=C.body+1e-9&&cab<=C.cab+1e-9&&gap>=-1e-9&&gg>=-1e-9&&sg>=-1e-9&&pw>=1-1e-8;
       end
       end % optional development-only sampled geometry
       xn=Y(end,:)';mem=nan;
       if cfg.audit,mem=member38(xn,new);if method~=0,minMember=min(minMember,min(memberRows35(xn,new)));end;end
       auditMs=1000*toc(ta);if ~cfg.audit,auditMs=0;end
       minSep=min(minSep,gap);minInner=min(minInner,inner);done=j;updates=updates+F.updated;interventions=interventions+(norm(u-un)>1e-8);fallback=fallback+F.fallback;solveCount=solveCount+F.solved;cost=cost+F.cost;
       if ~cfg.audit,minActualSupport=nan;minPW=nan;end
       a=state34(xn,new);loc=Rz'*(a.p-[0;0;4]);logs(end+1,:)={ip,mode,az,scene,method,j,mem,safe,F.updated,F.fallback,F.solved,F.cost,F.margin,loc(1),loc(2),loc(3),ms(j),minActualSupport,minPW,tilt,hlcms,F.setupMs,F.solveMs,F.verifyMs,F.evals,F.exitflag,F.objective,F.polyError,any(un<C.lo|un>C.hi),F.alpha,F.route,oldGate,auditMs,ms(j)-hlcms}; %#ok<AGROW>
       X(:,end+1)=xn;U(:,end+1)=u;UN(:,end+1)=un;REF(:,end+1)=xd;x=xn;D=new; %#ok<AGROW>
       if cfg.audit&&method~=0&&(~mem||~safe),status='NUMERICAL_REGRESSION_FAILED';break;end
      end
     end
     if ~cfg.audit,minSep=nan;minInner=nan;minMember=nan;minActualSupport=nan;minPW=nan;minGround=nan;maxBody=nan;maxCable=nan;minTen=nan;end
     a=state34(x,D);loc=Rz'*(a.p-[0;0;4]);if isempty(O),passed=nan;else,front=max(cellfun(@(o)Rz(:,1)'*(o.o-[0;0;4]),O));passed=loc(1)>front;end
     mm=ms(1:done);if isempty(mm),tm=nan;tx=nan;np=0;else,tm=mean(mm);tx=max(mm);np=sum(mm>1000*C.H);end
     rows(end+1,:)={ip,mode,az,scene,method,init,upright,done,updates,interventions,fallback,solveCount,loc(1),loc(2),loc(3),passed,minSep,minInner,minMember,cost,tm,tx,np,minActualSupport,minPW,minGround,status,tilt,norm(x(8:10)-referencePos37(xd0,Rz,cfg.initialSpeed,done*C.H)),sum(isfinite(ms))}; %#ok<AGROW>
     evidence{end+1}=struct('X',X,'U',U,'Unom',UN,'Ref',REF,'initialCertificate',D0,'finalCertificate',D,'O',{O},'status',status,'maxBodyDeg',rad2deg(maxBody),'maxCableDeg',rad2deg(maxCable),'minTensionDiagnosticN',minTen,'deadlineMisses',np,'ms',mm); %#ok<AGROW>
    end
   end
  end
 end
 end % tilt
end
result=struct();result.summary=cell2table(rows,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','InitialMember','UprightMember','Ticks','ProofUpdates','Interventions','WitnessUsed','BoxSolverCalls','AdvanceM','LateralM','RiseM','PassedCenter','MinProjectionM','MinInnerSphereGapM','MinMemberMargin','TotalCost','MeanMs','MaxMs','DeadlineMisses','MinActualSupportM','MinPWLower','MinGroundM','Status','InitialTiltDeg','TerminalTrackingErrorM','TimedTicks'});
result.loop=cell2table(logs,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','Tick','NextMember','SampledProjectionSafe','ProofUpdated','WitnessUsed','BoxSolverCalled','Cost','GateMargin','AdvanceM','LateralM','RiseM','OnlineMs','RunningMinActualSupportM','RunningMinPWLower','InitialTiltDeg','HLCMs','SetupMs','SolveMs','VerifyMs','ConstraintEvaluations','ExitFlag','MethodObjective','D1PolynomialScaledError','RawHLCOutsideBox','CertifiedBoxAlpha','RouteCode','LegacyPointGateAudit','AuditMs','CBFMs'});
result.coverRegression=array2table(reg,'VariableNames',{'ID','Horizon','Margin','IntervalCover','Agreement','FastMargin','AbsDifference'});result.geometryRegression=array2table(geomReg,'VariableNames',{'ID','ChordRadius','H01UpperSlack','H06UpperSlack'});result.jetAudit=array2table(jetAudit,'VariableNames',{'Fixture','TiltDeg','GeneratedJetError','PolynomialError'});result.attempts=cell2table(attempts,'VariableNames',{'Fixture','HMode','Yaw','Scene','TiltDeg','Method','Tick','OnlineMs','Status'});result.cfg=cfg;result.evidence=evidence;result.sourceFiles=[{hlc,fullfile(common,'CBF_COMMON_MODEL.m'),fullfile(common,'CBF_COMMON_GEOMETRY.m'),fullfile(zgen,'CBF_REAL_ZOH_DIAG_EVAL.m'),which('Controller_HL_Suspended_Load')},cellfun(@(n)fullfile(fileparts(hlc),[n '.m']),names,'UniformOutput',false)];result.sourceSHA256=cellfun(@hash37,result.sourceFiles,'UniformOutput',false);result.certified=false;result.deployable=false;
result.status='CERTIFIED_INPUT_BOX_TEST__EXACT_REAL_CONDITIONAL__TRAJECTORY_CORRECTION_OPEN';
active=result.summary.Method~=0; if any(~strcmp(result.summary.Status(active),'COMPLETE')),result.status='SHAPE_PRESERVING_TEST_INCOMPLETE__CHECK_PER_CASE_STATUS';end
work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
writetable(result.summary,fullfile(work,'summary.csv'));writetable(result.loop,fullfile(work,'loop.csv'));writetable(result.coverRegression,fullfile(work,'coverRegression.csv'));writetable(result.geometryRegression,fullfile(work,'geometryRegression.csv'));writetable(table(result.sourceFiles(:),result.sourceSHA256(:),'VariableNames',{'Source','SHA256'}),fullfile(work,'sourceHashes.csv'));writetable(result.jetAudit,fullfile(work,'jetAudit.csv'));writetable(result.attempts,fullfile(work,'attempts.csv'));save(fullfile(work,'evidence.mat'),'result');
fid=fopen(fullfile(work,'status.txt'),'w');fprintf(fid,'%s\nMethod 0=clipped source HLC, 1=A point/box, 2=D1-like point/box.\nAudit optional; non-audit sampled metrics are NaN/Inf (not verified). RouteCode: 1 point, 2 certified box, 3 theorem witness. H01/H06 directional sufficient witnesses on unchanged original shapes. H06 uses fixed eta lower bounds, not original optimized H06 evaluator. Extra cfg.clear is inherited REV035 comparison clearance. Actual generated HLC; batch ZOH kernel checked against generated DIAG in audit mode. D1 normalization is test-only. No MATLAB rounding or global optimality certificate; no sensor or CARRY/RETURN integration.\n',result.status);for i=1:numel(evidence),fprintf(fid,'%d %s deadlineMisses=%d\n',i,evidence{i}.status,evidence{i}.deadlineMisses);end;fclose(fid);
if cfg.audit,fn='HLC_CBF_GENERATED_KERNEL_TEST_REV038_AUDIT_RESULTS.zip';else,fn='HLC_CBF_GENERATED_KERNEL_TEST_REV038_RESULTS.zip';end;out=fullfile(root,fn);zip(out,{'summary.csv','loop.csv','coverRegression.csv','geometryRegression.csv','jetAudit.csv','attempts.csv','sourceHashes.csv','evidence.mat','status.txt'},work);disp(result.summary);disp(result.status);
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
C=certificate35(x,C,O,Tstar);
end
function D=certificate35(x,C,O,T)
% Proof directions per ORIGINAL component; no commanded direction.
D=C;D.Tstar=T;D.groups=C.baseG;a=state34(x,C);q=x(14:16);qd=cross(x(17:19),q);e=[0;0;1];
for j=1:numel(O)
 for ii=1:size(C.parts,1)
  pt=C.parts(ii,:);z=a.p+(C.k-pt(1))*q-O{j}.o;v=a.v+(C.k-pt(1))*qd;
  Qo=O{j}.R*diag(O{j}.axes.^2)*O{j}.R';Qi=pt(2)*eye(3)+pt(3)*(q*q');
  V=[z,(Qi+Qo)\z,v,-v,z-v*(z'*v)/max(v'*v,1e-20),a.b,-a.b,e,-e,a.b-e*(a.b'*e),z-e*(z'*e)];N=zeros(0,3);
  for i=1:size(V,2)
   if norm(V(:,i))<=1e-12,continue;end;n=(V(:,i)/norm(V(:,i)))';if isempty(N)||all(sqrt(sum((N-n).^2,2))>1e-9),N(end+1,:)=n;end %#ok<AGROW>
  end
  si=sqrt(sum((N*Qi).*N,2));so=sqrt(sum((N*Qo).*N,2));eta=si./(si+so);
  D.groups{end+1}=struct('n',N,'o',O{j}.o,'ground',false,'part',pt,'Qo',Qo,'eta',eta); %#ok<AGROW>
 end
end
end
function ok=member35(x,D)
if D.Tstar<=0||D.Tstar<D.lo(1)||D.Tstar>D.hi(1),ok=false;return;end
r=memberRows35(x,D);ok=all(isfinite(r))&&all(r>=0);
end
function r=memberRows35(x,D)
a=state34(x,D);r=resource35(a.s,a.beta+D.D*a.s,a.E+D.D*a.s/sqrt(2),D);radius=sqrt(2)*a.E+2*D.D*a.s;
for ig=1:numel(D.groups),gr=D.groups{ig};d=gr.n*(a.p-gr.o)-cap36(gr,a.b,radius,D)-D.tol;v=gr.n*a.v;A=D.Tstar/D.M*(gr.n*a.b-D.D*a.s)-D.g*gr.n(:,3);r(end+1,1)=margin35(d,v,A,inf);end
end
function r=resource35(s,beta,e,D),r=[D.smax-s;D.body-beta;sqrt(2)-e;D.cab-beta-2*asin(max(0,min(1,e/sqrt(2))))];end
function [r,Q]=gateRows35(x,u,D)
Q={};if any(~isfinite([x;u]))||D.Tstar<=0||D.Tstar<D.lo(1)||D.Tstar>D.hi(1),r=-inf;return;end
% Input box enforced by solver and independent final check (not scaled into min).
a=state34(x,D);U=u(2:4)./sqrt(D.J);rr=norm(U);H=D.H;sp=norm(a.y+H*U)+D.c*H*(a.s^2+a.s*rr*H+rr^2*H^2/3);ell=(a.s*H+.5*rr*H^2)/sqrt(min(D.J));e=a.E+ell/sqrt(2)+H*abs(u(1)-D.Tstar)/sqrt(2*D.mu*D.Tstar)+D.D*sp/sqrt(2);
r=resource35(sp,a.beta+ell+D.D*sp,e,D);
% radius contains current holding path AND all successor proof cable directions.
radius=sqrt(2)*e+ell+D.D*sp;
for ig=1:numel(D.groups)
 gr=D.groups{ig};d=gr.n*(a.p-gr.o)-cap36(gr,a.b,radius,D)-D.tol;v=gr.n*a.v;ah=u(1)/D.M*(gr.n*a.b-ell)-D.g*gr.n(:,3);an=D.Tstar/D.M*(gr.n*a.b-ell-D.D*sp)-D.g*gr.n(:,3);
 q={d,v,ah,d+v*H+.5*ah*H^2,v+ah*H,an};Q{end+1}=q; %#ok<AGROW>
 r(end+1:end+2,1)=[margin35(q{1},q{2},q{3},H);margin35(q{4},q{5},q{6},inf)];
end
end
function ok=gate35(x,u,D)
if any(u<D.lo|u>D.hi),ok=false;return;end
[r,Q]=gateRows35(x,u,D);ok=all(isfinite(r))&&all(r>=0);if ~ok,return;end
for i=1:numel(Q),q=Q{i};if ~cover34(q{1},q{2},q{3},D.H,0)||~cover34(q{4},q{5},q{6},inf,0),ok=false;return;end,end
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

function [r,Q]=gateRows37(x,u,D)
Q={};if any(~isfinite([x;u]))||D.Tstar<=0||D.Tstar<D.lo(1)||D.Tstar>D.hi(1),r=-inf;return;end
% Input box enforced by solver and independent final check (not scaled into min).
a=state34(x,D);U=u(2:4)./sqrt(D.J);rr=norm(U);H=D.H;sp=norm(a.y+H*U)+D.c*H*(a.s^2+a.s*rr*H+rr^2*H^2/3);ell=(a.s*H+.5*rr*H^2)/sqrt(min(D.J));e=a.E+ell/sqrt(2)+H*abs(u(1)-D.Tstar)/sqrt(2*D.mu*D.Tstar)+D.D*sp/sqrt(2);
r=resource35(sp,a.beta+ell+D.D*sp,e,D);
% radius contains current holding path AND all successor proof cable directions.
radius=sqrt(2)*e+ell+D.D*sp;
for ig=1:numel(D.groups)
 gr=D.groups{ig};d=gr.n*(a.p-gr.o)-cap36(gr,a.b,radius,D)-D.tol;v=gr.n*a.v;ah=u(1)/D.M*(gr.n*a.b-ell)-D.g*gr.n(:,3);an=D.Tstar/D.M*(gr.n*a.b-ell-D.D*sp)-D.g*gr.n(:,3);
 q={d,v,ah,d+v*H+.5*ah*H^2,v+ah*H,an};Q{end+1}=q; %#ok<AGROW>
 r(end+1:end+2,1)=[margin37(q{1},q{2},q{3},H);margin37(q{4},q{5},q{6},inf)];
end
end

function [u,D,F]=choose38(x,un,D0,C,O,opt,method,gain,xd,cfg)
% Normal kernel. One member proof; point/box certificates are authoritative.
% All box members satisfy the original real-arithmetic gate. No old duplicate
% gate, sampled integration or diagnostic polynomial comparison here.
setup=tic;D=D0;u=[];F=struct('updated',false,'fallback',false,'solved',false,'cost',nan,'margin',nan,'setupMs',0,'solveMs',0,'verifyMs',0,'evals',0,'exitflag',nan,'objective',nan,'polyError',nan,'alpha',0,'route',0);
mid=(C.lo+C.hi)/2;sc=(C.hi-C.lo)/2;zn=(un-mid)./sc;w=[D0.Tstar;-C.J.*x(5:7)/C.H];zw=(w-mid)./sc;
if ~member38(x,D0)||any(~isfinite(w)|w<C.lo|w>C.hi),return;end
zc=max(-1,min(1,zn));uc=min(C.hi,max(C.lo,un));Dnew=certificate35(x,C,O,D0.Tstar);
% A's box-projected nominal is a global minimizer if certified. D1 only
% takes the exact nominal shortcut (zero objective), not clipped nominal.
if method==1||all(abs(zn)<=1)
 dc=Dnew; % Refresh directions first, retaining the old proof thrust.
 F.evals=F.evals+1;ok=box38(x,uc,uc,dc);
 if ok,D=dc;F.updated=true;else,F.evals=F.evals+1;ok=box38(x,uc,uc,D0);D=D0;end
 if ~ok&&uc(1)>0,dc.Tstar=uc(1);F.evals=F.evals+1;ok=box38(x,uc,uc,dc);if ok,D=dc;F.updated=true;end;end
 if ok,u=uc;F.route=1;F.cost=sum(((u-un)./sc).^2);F.objective=F.cost;F.fallback=isequal(u,w);F.setupMs=1000*toc(setup);return;end
end
% Nested boxes about the proved witness. Positive alpha only accepted after
% checking all inputs in the box. Alpha=0 uses the membership theorem.
a=0;b=1;L=w;R=w;
for j=1:cfg.boxSteps
 if j==1,t=1;else,t=(a+b)/2;end
 l=(1-t)*w+t*C.lo;r=(1-t)*w+t*C.hi;
 F.evals=F.evals+1;
 if box38(x,l,r,D0),a=t;L=l;R=r;if t==1,break;end;else,b=t;end
end
F.alpha=a;F.setupMs=1000*toc(setup);ts=tic;u=w;D=D0;F.route=3;
if a>0
 zl=(L-mid)./sc;zh=(R-mid)./sc;z=min(zh,max(zl,zn));
 if method==1
  u=min(R,max(L,un));F.objective=sum(((u-un)./sc).^2);F.route=2;
 else
  pol=poly37(x,un,C,gain,xd);if ~isempty(cfg.d1Scale),pol.scale=cfg.d1Scale(:);end
  if numel(pol.scale)==4&&all(isfinite(pol.scale)&pol.scale>0)&&all(isfinite([pol.coeff(:);pol.raw]))
   [rw,~]=res(zw);[rz,~]=res(z);if sum(rw.^2)<sum(rz.^2),z=zw;end
   F.solved=true;
   try
    [zz,~,~,ef]=lsqnonlin(@res,z,zl,zh,opt);F.exitflag=ef;
    if all(isfinite(zz)&zz>=zl&zz<=zh)&&sum(res(zz).^2)<=sum(res(z).^2),z=zz;end
   catch, F.exitflag=-999;end
   u=min(R,max(L,mid+sc.*z));
   % Exact same polynomial objective (up to floating arithmetic). Direct
   % cost check is optional audit; feasibility follows from box containment.
   F.objective=sum(res((u-mid)./sc).^2);if F.objective>sum(rw.^2),u=w;F.objective=sum(rw.^2);F.route=3;else,F.route=2;end
  end
 end
end
F.solveMs=1000*toc(ts);tv=tic;
if any(~isfinite(u)|u<C.lo|u>C.hi|u<L|u>R),u=[];return;end
% Optional certificate renewal, using a single point certificate for next K.
dc=Dnew;F.evals=F.evals+1;if box38(x,u,u,dc),D=dc;F.updated=true;end
F.cost=sum(((u-un)./sc).^2);F.fallback=isequal(u,w);F.verifyMs=1000*toc(tv);
 function [r,J]=res(z)
  [phi,Jphi]=basisGrad37(z);r=[(pol.coeff*phi-pol.raw)./pol.scale;sqrt(cfg.d1Reg)*(z-zn)];J=[(pol.coeff*Jphi)./pol.scale;sqrt(cfg.d1Reg)*eye(4)];
 end
end
function ok=member38(x,D)
% One authoritative real-arithmetic interval-cover predicate. No compact
% endpoint cancellation. Numeric roots are not outward rounded.
ok=false;if any(~isfinite(x))||D.Tstar<=0||D.Tstar<D.lo(1)||D.Tstar>D.hi(1),return;end
a=state34(x,D);r=resource35(a.s,a.beta+D.D*a.s,a.E+D.D*a.s/sqrt(2),D);
if any(~isfinite(r)|r<0),return;end
rad=sqrt(2)*a.E+2*D.D*a.s;
for j=1:numel(D.groups),gr=D.groups{j};d=gr.n*(a.p-gr.o)-cap36(gr,a.b,rad,D)-D.tol;v=gr.n*a.v;A=D.Tstar/D.M*(gr.n*a.b-D.D*a.s)-D.g*gr.n(:,3);if ~cover34(d,v,A,inf,0),return;end;end
ok=true;
end
function ok=box38(x,l,r,D)
% Uniform REV036 gate for the entire input box [l,r]. No sampled inputs.
ok=false;if any(~isfinite([x;l;r]))||any(l>r|l<D.lo|r>D.hi)||D.Tstar<=0||D.Tstar<D.lo(1)||D.Tstar>D.hi(1),return;end
a=state34(x,D);H=D.H;Ul=l(2:4)./sqrt(D.J);Ur=r(2:4)./sqrt(D.J);
rr=norm(max(abs(Ul),abs(Ur)));sp=norm(max(abs(a.y+H*Ul),abs(a.y+H*Ur)))+D.c*H*(a.s^2+a.s*rr*H+rr^2*H^2/3);
ell=(a.s*H+.5*rr*H^2)/sqrt(min(D.J));dt=max(abs([l(1),r(1)]-D.Tstar));
e=a.E+ell/sqrt(2)+H*dt/sqrt(2*D.mu*D.Tstar)+D.D*sp/sqrt(2);
r0=resource35(sp,a.beta+ell+D.D*sp,e,D);if any(~isfinite(r0)|r0<0),return;end
rad=sqrt(2)*e+ell+D.D*sp;
for j=1:numel(D.groups)
 gr=D.groups{j};d=gr.n*(a.p-gr.o)-cap36(gr,a.b,rad,D)-D.tol;v=gr.n*a.v;b=gr.n*a.b-ell;
 ah=min(l(1)*b,r(1)*b)/D.M-D.g*gr.n(:,3);an=D.Tstar/D.M*(b-D.D*sp)-D.g*gr.n(:,3);
 if ~cover34(d,v,ah,H,0)||~cover34(d+v*H+.5*ah*H^2,v+ah*H,an,inf,0),return;end
end
ok=true;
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
az=atan2(A(1,:),B(1,:));den=A(1,:).^2+B(1,:).^2;assert(all(den>0),'REV038:YawSingular');num=B(1,:).*A(2,:)-A(1,:).*B(2,:);dy=num./den;ddy=(2*(B(1,:).*A(3,:)-A(1,:).*B(3,:))-dy.*2.*(A(1,:).*A(2,:)+B(1,:).*B(2,:)))./den;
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
