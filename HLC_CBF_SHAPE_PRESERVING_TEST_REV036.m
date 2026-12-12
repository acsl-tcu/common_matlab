function result = HLC_CBF_SHAPE_PRESERVING_TEST_REV036(custom)
% Shape-preserving independent current-input test. NOT REV033 replacement; no CARRY/RETURN/D1.
% Exact-real proof: one ZOH interval and certified successor in union of K.
% A-style objective (test half-box normalization), not original REV033 cost.
% Exact original component shapes; no replacement COM ball. H01 fixed support
% and H06 PW sufficient witnesses; original H01/H06 source not modified.
% No future input sequence, state rollout in the gate, or fixed commanded path.
if nargin<1,custom=struct();end
root=fileparts(mfilename('fullpath'));base=fullfile(root,'project');
if ~isfolder(fullfile(base,'model')),base=root;end
model=fullfile(base,'model');common=fullfile(model,'substance','CBF_GENERATOR','COMMON');
hlc=fullfile(base,'controller','HLC_CBF_CONTROLLER','@HLC_SUSPENDED_LOAD_CBF_REAL','HLC_SUSPENDED_LOAD_CBF_REAL.m');
assert(isfile(hlc)&&isfile(fullfile(common,'CBF_COMMON_MODEL.m'))&&isfile(fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV036:SourceTree');
assert(exist('fmincon','file')~=0,'REV036:OptimizationToolbox');
oldpath=path;guard=onCleanup(@()path(oldpath)); %#ok<NASGU>
addpath(base,model,common,fullfile(base,'assets'),'-begin');
assert(strcmp(which('CBF_COMMON_MODEL'),fullfile(common,'CBF_COMMON_MODEL.m'))&&strcmp(which('CBF_COMMON_GEOMETRY'),fullfile(common,'CBF_COMMON_GEOMETRY.m')),'REV036:Shadowing');
D=DRONE_PARAM_SUSPENDED_LOAD('CURRENT_INPUT_TEST');P=struct('m',D.mass,'mL',D.loadmass,'cableL',D.cableL,'gravity',D.gravity,'J',[D.jx;D.jy;D.jz]);
PP=[P P];PP(2).mL=.14;PP(2).cableL=2;
cfg=struct('params',PP,'lo',readbox34(fileread(hlc),'low'),'hi',readbox34(fileread(hlc),'high'),'H',.025,'bodyDeg',40,'cableDeg',60,'clear',.05,'geometry',struct(),'ticks',120,'modes',[1 6],'azimuths',[0 .73],'scenes',1:3,'maxIterations',25,'initialTiltDeg',12,'initialSpeed',2.4);
keys=fieldnames(custom);for i=1:numel(keys),assert(isfield(cfg,keys{i}),'REV036:UnknownOption');cfg.(keys{i})=custom.(keys{i});end
cfg.lo=cfg.lo(:);cfg.hi=cfg.hi(:);assert(numel(cfg.lo)==4&&numel(cfg.hi)==4&&all(isfinite([cfg.lo;cfg.hi]))&&all(cfg.lo<cfg.hi)&&cfg.lo(1)>=0&&all(cfg.lo(2:4)<0)&&all(cfg.hi(2:4)>0));
assert(cfg.H>0&&cfg.bodyDeg>0&&cfg.bodyDeg<90&&cfg.cableDeg>0&&cfg.cableDeg<90&&cfg.clear>=0&&cfg.ticks>=1&&cfg.ticks==floor(cfg.ticks));
assert(cfg.initialTiltDeg>=0&&cfg.initialTiltDeg<cfg.bodyDeg&&cfg.initialSpeed>0&&all(ismember(cfg.modes,[1 6]))&&all(ismember(cfg.scenes,1:3))&&cfg.maxIterations>=1);
opt=optimoptions('fmincon','Algorithm','sqp','Display','none','MaxIterations',cfg.maxIterations,'ConstraintTolerance',1e-10,'OptimalityTolerance',1e-8,'StepTolerance',1e-10);
% Exact-real equivalence of cover and compact envelope; compare numeric implementation.
rng(35,'twister');reg=zeros(500,5);
for i=1:size(reg,1)
 d=randn(4,1);v=randn(4,1);a=randn(4,1);H=cfg.H;if mod(i,2)==0,H=inf;end
 m=margin35(d,v,a,H);b=cover34(d,v,a,H,0);reg(i,:)=[i,H,m,b,(m>=0)==b];
end
assert(all(reg(:,5)),'REV036:CoverRegression');
% Independent sampled projection checks; not a substitute for analytic proof.
geomReg=zeros(400,4);
for jj=1:size(geomReg,1)
 b=randn(3,1);b=b/norm(b);n=randn(1,3);n=n/norm(n);r=2*rand;
 v=randn(3,1);v=v-b*(b'*v);v=v/norm(v);ang=2*asin(r/2)*rand;q=-b*cos(ang)+v*sin(ang);
 pt=[2*rand,.01+rand,rand];eta=.05+.9*rand;gr=struct('ground',false,'n',n,'part',pt,'Qo',diag([.2,.4,.6].^2),'eta',eta);
 D=struct('k',rand,'clear',cfg.clear,'mode',1);m1=cap36(gr,b,r,D)-at36(gr,n*q,D);D.mode=6;m6=cap36(gr,b,r,D)-at36(gr,n*q,D);
 geomReg(jj,:)=[jj,r,m1,m6];
end
assert(all(all(geomReg(:,3:4)>=-1e-11)),'REV036:SupportBoundRegression');
rows=cell(0,27);logs=cell(0,19);evidence={};
for ip=1:numel(cfg.params)
 P=cfg.params(ip);G=CBF_COMMON_GEOMETRY(P,cfg.geometry);
 for mode=cfg.modes(:)'
  for az=cfg.azimuths(:)'
   for scene=cfg.scenes(:)'
    [x0,C,O,Rz]=fixture35(P,G,cfg,mode,az,scene);D0=C;init=member35(x0,D0);xu=x0;xu(1:4)=[cos(az/2);0;0;sin(az/2)];Cu=certificate35(xu,C,O,C.M*C.g*1.025);upright=member35(xu,Cu);
    % Independent runs with identical nominal feedback and initial state.
    % baseline: clipped nominal; fixed: same certificate throughout;
    % union: admissible successor certificate may be changed each cycle.
    for method=0:2
     x=x0;D=D0;done=0;updates=0;interventions=0;fallback=0;solveCount=0;minSep=inf;minInner=inf;maxBody=0;maxCable=0;minTen=inf;minMember=inf;minPW=inf;minActualSupport=inf;minGround=inf;cost=0;ms=nan(cfg.ticks,1);X=x;U=zeros(4,0);status='COMPLETE';
     if method~=0&&~init,status='INITIAL_UNCERTIFIED';end
     if strcmp(status,'COMPLETE')
      for j=1:cfg.ticks
       t0=tic;un=nom35(x,(j-1)*C.H,Rz,C,cfg.initialSpeed);u=min(C.hi,max(C.lo,un));F=struct('updated',false,'fallback',false,'solved',false,'cost',sum(((u-un)./((C.hi-C.lo)/2)).^2),'margin',nan);new=D;
       if method~=0
        [u,new,F]=choose35(x,un,D,C,O,method==2,opt);
        if isempty(u),status='UNKNOWN_CURRENT_CERTIFICATE';break;end
       end
       ms(j)=1000*toc(t0); % nominal test law + geometry + solver + gate, not ODE/diagnostics
       [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,C.H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
       gap=inf;inner=inf;safe=true; % baseline inner-sphere overlap is positive evidence of collision, absence is not safety proof
       for l=1:size(Y,1)
        z=Y(l,:)';a=state34(z,new);q=z(14:16);qd=cross(z(17:19),q);cab=acos(max(-1,min(1,-q(3))));ten=P.mL/C.M*(-u(1)*(q'*a.b)+C.mu*(qd'*qd));
        [sg,pw,gg,proofGap]=audit36(z,new,O);gap=min(gap,proofGap);minActualSupport=min(minActualSupport,sg);minPW=min(minPW,pw);minGround=min(minGround,gg);
        for ig=1:numel(O),oo=O{ig};inner=min([inner,norm(z(8:10)-oo.o)-G.loadRadius-oo.amin,norm(z(8:10)-P.cableL*q-oo.o)-G.droneRadius-oo.amin]);end
        maxBody=max(maxBody,a.beta);maxCable=max(maxCable,cab);minTen=min(minTen,ten);safe=safe&&a.beta<=C.body+1e-9&&cab<=C.cab+1e-9&&gap>=-1e-9&&gg>=-1e-9&&sg>=-1e-9&&pw>=1-1e-8;
       end
       xn=Y(end,:)';mem=member35(xn,new);if method~=0,minMember=min(minMember,min(memberRows35(xn,new)));end
       minSep=min(minSep,gap);minInner=min(minInner,inner);done=j;updates=updates+F.updated;interventions=interventions+(norm(u-un)>1e-8);fallback=fallback+F.fallback;solveCount=solveCount+F.solved;cost=cost+F.cost;
       a=state34(xn,new);loc=Rz'*(a.p-[0;0;4]);logs(end+1,:)={ip,mode,az,scene,method,j,mem,safe,F.updated,F.fallback,F.solved,F.cost,F.margin,loc(1),loc(2),loc(3),ms(j),minActualSupport,minPW}; %#ok<AGROW>
       X(:,end+1)=xn;U(:,end+1)=u;x=xn;D=new; %#ok<AGROW>
       if method~=0&&(~mem||~safe),status='NUMERICAL_REGRESSION_FAILED';break;end
      end
     end
     a=state34(x,D);loc=Rz'*(a.p-[0;0;4]);front=max(cellfun(@(o)Rz(:,1)'*(o.o-[0;0;4]),O));passed=loc(1)>front;
     mm=ms(1:done);if isempty(mm),tm=nan;tx=nan;np=0;else,tm=mean(mm);tx=max(mm);np=sum(mm>1000*C.H);end
     rows(end+1,:)={ip,mode,az,scene,method,init,upright,done,updates,interventions,fallback,solveCount,loc(1),loc(2),loc(3),passed,minSep,minInner,minMember,cost,tm,tx,np,minActualSupport,minPW,minGround,status}; %#ok<AGROW>
     evidence{end+1}=struct('X',X,'U',U,'initialCertificate',D0,'finalCertificate',D,'O',{O},'status',status,'maxBodyDeg',rad2deg(maxBody),'maxCableDeg',rad2deg(maxCable),'minTensionDiagnosticN',minTen,'deadlineMisses',np,'ms',mm); %#ok<AGROW>
    end
   end
  end
 end
end
result=struct();result.summary=cell2table(rows,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','InitialMember','UprightMember','Ticks','ProofUpdates','Interventions','WitnessUsed','SQPCalls','AdvanceM','LateralM','RiseM','PassedCenter','MinProjectionM','MinInnerSphereGapM','MinMemberMargin','TotalCost','MeanMs','MaxMs','DeadlineMisses','MinActualSupportM','MinPWLower','MinGroundM','Status'});
result.loop=cell2table(logs,'VariableNames',{'Fixture','HMode','Yaw','Scene','Method','Tick','NextMember','SampledProjectionSafe','ProofUpdated','WitnessUsed','SQPCalled','Cost','GateMargin','AdvanceM','LateralM','RiseM','OnlineMs','RunningMinActualSupportM','RunningMinPWLower'});
result.coverRegression=array2table(reg,'VariableNames',{'ID','Horizon','Margin','IntervalCover','Agreement'});result.geometryRegression=array2table(geomReg,'VariableNames',{'ID','ChordRadius','H01UpperSlack','H06UpperSlack'});result.cfg=cfg;result.evidence=evidence;result.certified=false;result.deployable=false;
result.status='CONDITIONAL_SHAPE_PRESERVING_TERMINAL_TEST__SYNTHETIC_NOMINAL__D1_HLC_INTEGRATION_OPEN';
active=result.summary.Method~=0; if any(~strcmp(result.summary.Status(active),'COMPLETE')),result.status='SHAPE_PRESERVING_TEST_INCOMPLETE__CHECK_PER_CASE_STATUS';end
work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
writetable(result.summary,fullfile(work,'summary.csv'));writetable(result.loop,fullfile(work,'loop.csv'));writetable(result.coverRegression,fullfile(work,'coverRegression.csv'));writetable(result.geometryRegression,fullfile(work,'geometryRegression.csv'));save(fullfile(work,'evidence.mat'),'result');
fid=fopen(fullfile(work,'status.txt'),'w');fprintf(fid,'%s\nMethod 0=clipped nominal, 1=fixed certificate, 2=union.\nH01/H06 directional sufficient witnesses on unchanged original shapes. H06 uses fixed eta lower bounds, not original optimized H06 evaluator. Extra cfg.clear is inherited REV035 comparison clearance. No MATLAB rounding or global optimality certificate; no HLC, D1, sensor, CARRY/RETURN integration.\n',result.status);for i=1:numel(evidence),fprintf(fid,'%d %s deadlineMisses=%d\n',i,evidence{i}.status,evidence{i}.deadlineMisses);end;fclose(fid);
out=fullfile(root,'HLC_CBF_SHAPE_PRESERVING_TEST_REV036_RESULTS.zip');zip(out,{'summary.csv','loop.csv','coverRegression.csv','geometryRegression.csv','evidence.mat','status.txt'},work);disp(result.summary);disp(result.status);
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
function u=nom35(x,t,Rz,C,speed)
% Test-only COM/attitude tracking law. Not source HLC or D1. Reference is
% unchanged across scenes, so different inputs are attributable to feedback/safety.
a=state34(x,C);p=Rz'*(a.p-[0;0;4]);v=Rz'*a.v;acc=[2*(speed-v(1))+.6*(speed*t-p(1));-2*v(2)-.6*p(2);-2*v(3)-.6*p(3)];bd=acc+[0;0;C.g];bd=bd/norm(bd);rd=cross([0;0;1],bd);rd=rd*acos(max(-1,min(1,bd(3))))/max(norm(rd),1e-12);
az=atan2(Rz(2,1),Rz(1,1));qr=qmul34([cos(az/2);0;0;-sin(az/2)],x(1:4));if qr(1)<0,qr=-qr;end;rv=qr(2:4)*2*atan2(norm(qr(2:4)),qr(1))/max(norm(qr(2:4)),1e-12);
u=[C.M*(C.g+acc(3))/max(a.b(3),.1);C.J.*(40*(rd-rv)-10*x(5:7))+cross(x(5:7),C.J.*x(5:7))];
end
function [u,D,F]=choose35(x,un,D0,C,O,adapt,opt)
% Single four-variable SQP over union gate. Certificate changes are proof
% changes, not input-method changes. No candidate applied without final gate.
D=D0;u=[];F=struct('updated',false,'fallback',false,'solved',false,'cost',nan,'margin',nan);
if ~member35(x,D0)||any(~isfinite(un)),return;end
w=[D0.Tstar;-C.J.*x(5:7)/C.H];mid=(C.lo+C.hi)/2;sc=(C.hi-C.lo)/2;zw=(w-mid)./sc;zn=(un-mid)./sc;zc=max(-1,min(1,zn));
if ~gate35(x,w,D0),return;end % old certificate witness must pass independently
Dnew=D0;if adapt,Dnew=certificate35(x,C,O,D0.Tstar);end;obj=@(z)sum((z-zn).^2);
uc=mid+sc.*zc;[mc,~,~]=union35(x,uc,D0,Dnew,adapt);z=zc;
if mc<0
 F.solved=true;z=zw;
 try
  [zz,~,~]=fmincon(obj,zw,[],[],[],[],-ones(4,1),ones(4,1),@(zz)con35(zz,x,mid,sc,D0,Dnew,adapt),opt);
  if all(isfinite(zz))&&all(abs(zz)<=1)&&obj(zz)<=obj(zw)&&union35(x,mid+sc.*zz,D0,Dnew,adapt)>=0,z=zz;end
 catch ME
  % A solver exception does not certify an unsafe candidate. Witness is
  % retained and reported; no time guarantee or optimum claim.
  warning('REV036:Solver','%s',ME.message);
 end
 F.fallback=isequal(z,zw);
end
uc=mid+sc.*z;[m,~,mn]=union35(x,uc,D0,Dnew,adapt);if m<0,return;end
if adapt&&mn>=0,D=Dnew;D.Tstar=uc(1);F.updated=true;m=mn;else,m=min(gateRows35(x,uc,D0));end
% independent binary interval-cover check, using exactly selected certificate.
if ~gate35(x,uc,D),if ~gate35(x,w,D0),return;end;uc=w;D=D0;F.updated=false;F.fallback=true;m=union35(x,w,D0,Dnew,false);end
u=uc;F.cost=obj((u-mid)./sc);F.margin=m;
end
function [c,ceq]=con35(z,x,mid,sc,D0,Dnew,adapt),c=-union35(x,mid+sc.*z,D0,Dnew,adapt);ceq=[];end
function [m,mo,mn]=union35(x,u,D0,Dnew,adapt)
mo=min(gateRows35(x,u,D0));mn=-inf;if adapt&&u(1)>0,Dnew.Tstar=u(1);mn=min(gateRows35(x,u,Dnew));end;m=max(mo,mn);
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
a=struct('b',b,'w',w,'y',y,'s',norm(y),'p',x(8:10)-C.k*q,'v',x(11:13)-C.k*qd,'E',sqrt(max(0,1+b'*q+C.mu*(qd'*qd)/(2*C.Tstar))),'beta',acos(max(-1,min(1,b(3)))));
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
sg=1;if B<0,sg=-1;end;t=-.5*(B+sg*sqrt(dis));z=sort([t/A,C/t]);
if A>0,raw=[-inf,z(1);z(2),inf];else,raw=z;end
for j=1:size(raw,1),l=max(0,raw(j,1));if raw(j,2)>=l,I(end+1,:)=[l,raw(j,2)];end,end %#ok<AGROW>
end
function b=b34(q)
b=[2*(q(2)*q(4)+q(1)*q(3));2*(q(3)*q(4)-q(1)*q(2));q(1)^2-q(2)^2-q(3)^2+q(4)^2];
end
function q=qmul34(a,b),q=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];end
function R=rot34(v),s=norm(v);K=[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];R=eye(3)+sin(s)/s*K+(1-cos(s))/s^2*K*K;end
function v=readbox34(raw,n),s=regexp(raw,['(?m)^\s*' n '\s*=\s*\[([^\]]+)\]'],'tokens','once');assert(~isempty(s),'REV034:InputBox','Input bounds not found in original HLC');v=sscanf(strrep(s{1},';',' '),'%f');assert(numel(v)==4);end
