function report=CBF_ID3_ANGLE_FOCUS_TEST_REV140(horizontal,ascent,fastflight)
% Independent cable / fixed body angle audit. No obstacle or ground evaluation.
% REV140: REV139 implementation fix only; unchanged interval Psi bound, signed fourth-order terminal Taylor with fifth-order integral remainder; same reserve and body131.
% Simultaneous affine cable rows (absolute nu and terminal rate), no retry/fallback.
root=fileparts(mfilename('fullpath')); work=tempname;mkdir(work);cl=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
output=fullfile(root,'CBF_ID3_ANGLE_FOCUS_REV140_RESULTS.zip');
if nargin<1||isempty(horizontal),horizontal='fa_Log(27-Nov-2026_16_39_41).mat';end
if nargin<2||isempty(ascent),ascent='fea_Log(27-Nov-2026_16_46_23).mat';end
if nargin<3||isempty(fastflight),fastflight='fajio_Log(27-Nov-2026_18_24_25).mat';end
D={};A={};E={};R={};logaudit={}; roll={};rs={}; pairs={}; completed=0; wall=tic;
try
 P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2,'dstx',0,'dsty',0);
 c=cfg124();c.lambda=8;c.prune=true;c.reserve=.1;c.centered=true;opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);
 % Preflight all schemas and exact same model/bounds on benign state.
 testprune136();testcenter137();
 a=synthetic132(P,.025,0,0,0,8.84862,0,0);
 % First call builds the persistent Bernstein cache; repeat with identical
 % inputs and verify the full coefficient structure is exactly unchanged.
 [Lc,Ec]=cable139(a,c);[Lw,Ew]=cable139(a,c);
 assert(isequaln(Lc,Lw)&&isequaln(Ec,Ew),'REV140:ColdWarmMismatch');
 acheck=synthetic132(P,.025,45,.4,15,8.84862,.3,1);acheck.y(5:7)=[.1;-.2;.3];acheck.tz=.2;
 [Ls,Es]=cable139(acheck,c);[Ls2,Es2]=cable139(acheck,c);
 assert(isequaln(Ls,Ls2)&&isequaln(Es,Es2)&&all(isfinite([Ls.E40,Ls.E4A,Ls.M5c,Ls.M5r,Ls.M5n])),'REV140:DerivativePreflight');
 [u,L,Q]=decide132(a,c,true,opt);assert(u.ok&&u.calls==0,'REV132:Hover');
 fid=fopen(fullfile(work,'PREFLIGHT.txt'),'w');fprintf(fid,'REV140 cold/warm cache consistency, nonzero angular velocity and yaw torque derivative evaluation, hover decision: PASS\n');fclose(fid);
 pre=fullfile(work,'schema_preflight');mkdir(pre);save132(pre,record132('PREFLIGHT',0,0,a,u,L,Q,c),dense132('PREFLIGHT',0,0,a,u,L,Q,c),E,R);rmdir(pre,'s');
 replay139(work,P,c,opt);save132(work,D,A,E,R);writelog139(work,logaudit); labels={'HORIZONTAL25','ASCENT25','HORIZONTAL5'};paths={horizontal,ascent,fastflight};
 for f=1:3
  path=findlog126(paths{f},root,labels{f});fprintf('[REV140] %s: %s\n',labels{f},path);x=load(path,'log');data=x.log.Data;clear x;ag=data.agent(1); rr=ag.controller.result; n=numel(rr);
  for k=1:n
   t=NaN;try
    cr=at126(rr,k);if ~isstruct(cr)||~isfield(cr,'cbf'),continue;end;cb=cr.cbf;
    if ~isstruct(cb)||~isfield(cb,'paperAngleSDMode')||~isfield(cb,'paperInputLower')||isempty(cb.paperInputLower)||double(at126(data.phase,k))~=102,continue;end
    t=double(at126(data.t,k));st=tic;a=logged132(cr,cb,P);a.P.mL=mass127(ag,k,P.mL);prep=1000*toc(st);
    [e,b,hL,hQ]=values132(a,c); ix=cellstr(string(cb.constraintNames(:)));i=find(strcmp(ix,'CABLE_TILT'));j=find(strcmp(ix,'BODY_TILT'));assert(numel(i)==1&&numel(j)==1,'REV132:MissingAngles');
    er=max(abs([e-double(cb.paperAllStages{i}(1)),b-double(cb.paperAllStages{j}(1))]));assert(er<1e-7,'REV132:SavedAngleMismatch');
    R(end+1,:)={labels{f},k,t,a.H,prep,er}; %#ok<AGROW>
    for joint=mod((0:1)+k,2)
     [u,L,Q]=decide132(a,c,logical(joint),opt);D(end+1,:)=record132(labels{f},k,t,a,u,L,Q,c); %#ok<AGROW>
     if ~u.ok||u.calls>0
      logaudit(end+1,:)=[{labels{f},k,t,a.H,u.scope,u.status,a.tz,a.P.m,a.P.mL,a.P.cableL},num2cell(a.y.'),num2cell(a.wn.'),num2cell(a.lo.'),num2cell(a.hi.'),num2cell(a.S.'),num2cell(a.W.')]; %#ok<AGROW>
     end
     if u.ok&&(u.calls>0||mod(k,250)==0),A(end+1,:)=dense132(labels{f},k,t,a,u,L,Q,c);end
     if u.ok&&u.calls>0,A(end+1,:)=densebranch133(labels{f},k,t,a,u,L,Q,c,u.box,'BOX_PAIRED');end %#ok<AGROW>
    end
   catch ME,E(end+1,:)={labels{f},k,t,ME.identifier,ME.message};end %#ok<AGROW>
   if mod(k,2000)==0,fprintf('[REV140] %s %d/%d\n',labels{f},k,n);end
  end
  completed=completed+1;save132(work,D,A,E,R);writelog139(work,logaudit);
 end
 % Deterministic stress: near E=0, inward/outward speed, low/hover/high thrust,
 % signed rate in the current exact actuator viability set, two periods.
 % No geometry or obstacle rows. All synthetic cases labelled, not flight data.
 k=0;for H=[.025,.005]
  for theta=[0,30,45,55,58,59.5,59.9]
   for frac=[0,.5,.9,.99,1,1.01]
    for sgn=[-1,1]
     for T=[3,8.84862,16]
      for rateFrac=[-.7,0,.7]
       k=k+1;try
        vd=sgn*frac*sqrt(max(0,cosd(theta)-cosd(60))/c.cL);
        a=synthetic132(P,H,theta,vd,0,T,rateFrac,sgn);
        for joint=0:1
         [u,L,Q]=decide132(a,c,logical(joint),opt);D(end+1,:)=record132('BOUNDARY',k,NaN,a,u,L,Q,c); %#ok<AGROW>
         if u.calls>0,pairs(end+1,:)=compare136('BOUNDARY',k,NaN,a,u,logical(joint),c,opt);end %#ok<AGROW>
         % Independent dense check of all accepted true angular interventions
         % and a fixed subsample of benign/failed cases (box nominal for fail).
         if u.calls>0||mod(k,29)==0,A(end+1,:)=dense132('BOUNDARY',k,NaN,a,u,L,Q,c);end
         if u.ok&&u.calls>0,A(end+1,:)=densebranch133('BOUNDARY',k,NaN,a,u,L,Q,c,u.box,'BOX_PAIRED');end %#ok<AGROW>
        end
       catch ME,E(end+1,:)={'BOUNDARY',k,NaN,ME.identifier,ME.message};end %#ok<AGROW>
      end
     end
    end
   end
  end
 end
 % Coupled angle stress: body near 40 deg, nonzero body angular speed.
 for H=[.025,.005],for theta=[50,58,59.5],for frac=[.5,.95,.995],for tilt=[-39,35,39],for omega=[-.4,.4]
  k=k+1;try
   a=synthetic132(P,H,theta,frac*sqrt((cosd(theta)-.5)/c.cL),tilt,8.84862,0,1);a.y(6)=omega;
   for joint=0:1
    [u,L,Q]=decide132(a,c,logical(joint),opt);D(end+1,:)=record132('COUPLED',k,NaN,a,u,L,Q,c); %#ok<AGROW>
    if u.calls>0,pairs(end+1,:)=compare136('COUPLED',k,NaN,a,u,logical(joint),c,opt);end %#ok<AGROW>
    if u.calls>0||mod(k,7)==0,A(end+1,:)=dense132('COUPLED',k,NaN,a,u,L,Q,c);end
    if u.ok&&u.calls>0,A(end+1,:)=densebranch133('COUPLED',k,NaN,a,u,L,Q,c,u.box,'BOX_PAIRED');end %#ok<AGROW>
   end
  catch ME,E(end+1,:)={'COUPLED',k,NaN,ME.identifier,ME.message};end %#ok<AGROW>
 end,end,end,end,end
 save132(work,D,A,E,R);
 writepairs136(work,pairs,'QP_COMPARE_STRESS.csv');
 [roll,rs]=rolling137(P,c,opt,work);
 summary132(work,D);readiness139(work);fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV140 completed logs %d/3; records %d; dense %d; errors %d; rolling branches %d/480; rolling records %d; wall %.6g s\n',completed,size(D,1),size(A,1),size(E,1),size(rs,1),size(roll,1),toc(wall));fclose(fid);
catch ME
 fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV140 PARTIAL/FATAL %s\n%s\n',ME.identifier,getReport(ME,'extended','hyperlinks','off'));fclose(fid);save(fullfile(work,'CHECKPOINT.mat'),'D','A','E','R','logaudit','roll','rs','completed','-v7.3');
end
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['REV140: REV139 cache-variable collision fixed; same E, Psi=Edot+8E, fixed body131, exact physical box, same ell=.1 terminal reserve. REV138 interval Psi coefficients unchanged. Terminal reserve now uses signed exact affine E4(0) and a fifth derivative bound M5c+M5r*abs(Tdot(s))+M5n*abs(nu), integrated against positive Taylor kernels with the exact rate chord. No terminal condition change, no recursive feasibility claim. Terminal rows always kept; Psi-only hull pruning with convex-combination full-box witness. Same 3-variable centered QP, at most one call, no fallback, no local restriction.\n',...
 'FAILURE_REPLAY: all 34 REV138 stop snapshots (decimal CSV), primary full rows and Psi-only diagnostic LP; neither diagnostic LP nor offline full-row QP is applied. LOG_INTERVENTION_STATE records all log intervention/failure snapshots. Original padded rows verified independently after exact box clipping, with normalized positive guard, not directed rounding.\n',...
 'Rolling 60 initial conditions, 480 branches, constant/varying reference, original/damped nominal, box baseline/angles. Sampled slack and angle violation stop, ANGLES stops before uncertified input. No obstacle/ground/HLC, no motor-identified derivative bounds. Taut unit-manifold frozen model assumptions; no general closed-loop safety or recursive feasibility established.\n',...
 'DecisionMs excludes snapshot, kernel, numerical integration, diagnostic LP and offline QP comparisons; CableBuildMs includes terminal derivation; KernelMs separate. READINESS.csv reports test criteria and raw counts, not a formal safety certification.\n']);fclose(fid);
q=dir(fullfile(work,'*'));q=q(~[q.isdir]);files={q.name};z=[tempname(work),'.zip'];zip(z,files,work);movefile(z,output,'f');report=struct('output',output,'completedFlights',completed,'records',size(D,1),'errors',size(E,1));disp(report);
end

function a=logged132(cr,cb,P)
x=double(cr.x(:));assert(numel(x)==19&&all(isfinite(x)));assert(abs(norm(x(1:4))-1)<.01&&abs(norm(x(14:16))-1)<.01,'REV132:Manifold');x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));raw=double(cb.nominalRaw(:));
a=struct('y',[x;cb.paperThrust0;cb.paperRate0],'P',P,'H',cb.paperHold.dt,'tz',double(cb.input(4)),'S',double(cb.paperControlScale(:)),'W',double(cb.paperObjectiveWeight(:)),'wn',[cb.paperNominalNuRaw;raw(2:3)],'lo',double(cb.paperInputLower(:)),'hi',double(cb.paperInputUpper(:)),'o',struct('bodyDeg',40,'cableDeg',60));
assert(all(isfinite([a.y;a.wn;a.lo;a.hi;a.S;a.W;a.H;a.tz]))&&a.H>0&&all(a.lo<=a.hi)&&all(a.S>0)&&all(a.W>0),'REV132:Snapshot');
end
function a=synthetic132(P,H,theta,vd,tilt,T,rateFrac,sgn)
q=[sind(theta);0;-cosd(theta)];ol=[0;-vd;0];Q=[cosd(tilt/2);0;sind(tilt/2);0];if rateFrac>=0,rate=rateFrac*2*(20-T)/H;else,rate=rateFrac*2*T/H;end
K=kernel132(T,rate,H,[0;20]);assert(K.ok,'REV132:ActuatorKernel');
a=struct('y',[Q;zeros(3,1);0;0;1;zeros(3,1);q;ol;T;rate],'P',P,'H',H,'tz',0,'S',[100;1;1],'W',ones(3,1),'wn',[-2*rate/H;0;sgn],'lo',[K.nu(1);-1;-1],'hi',[K.nu(2);1;1],'o',struct('bodyDeg',40,'cableDeg',60));
end
function [e,b,hL,hQ,ten]=values132(a,c)
y=a.y;R=rot119(y(1:4));q=y(14:16);v=cross(y(17:19),q);hL=-q(3)-cosd(a.o.cableDeg);hQ=R(3,3)-cosd(a.o.bodyDeg);e=hL-c.cL*dot(v,v);b=hQ-c.cQ*dot(y(5:6),y(5:6));P=a.P;ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*dot(v,v)-dot(q,y(20)*R(:,3)));
end
function [u,L,Q]=decide132(a,c,joint,opt)
st=tic;u=struct('scope','CABLE_ONLY','initial',false,'ok',false,'calls',0,'flag',NaN,'status','INITIAL_INVALID','kind','FAIL','w',nan(3,1),'candidate',nan(3,1),'box',min(a.hi,max(a.lo,a.wn)),'ms',0,'cableMs',0,'bodyMs',0,'aggregateMs',0,'solveMs',0,'checkMs',0,'boxCable',NaN,'boxBody',NaN,'raw',NaN,'res',NaN,'cost',NaN,'diag',NaN,'rows',0,'rowsFull',0,'pruneMs',0,'removed',0,'minWitness',NaN,'psiLB',NaN,'clipMax',NaN);if joint,u.scope='ANGLES';end
% Exact original dynamics; input-dependent remainder on whole physical box.
tt=tic;[L,e]=cable139(a,c);u.cableMs=1000*toc(tt);Q=[];b=inf;if joint,tt=tic;[Q,b]=body131(a,c);u.bodyMs=1000*toc(tt);end
if e<0,u.status='INITIAL_E_NEGATIVE';u.ms=1000*toc(st);return;end
if L.psi0<0,u.status='INITIAL_PSI_NEGATIVE';u.ms=1000*toc(st);return;end
if b<0,u.status='INITIAL_BODY_NEGATIVE';u.ms=1000*toc(st);return;end;u.initial=true;
tt=tic;A=L.A;B=L.b;nc=numel(B);if joint,A=[A;Q.A];B=[B;Q.b];end
S=a.S;sc=max([abs(B),sum(abs(A).*max(abs([a.lo,a.hi]),[],2).',2),1e-12*ones(size(B))],[],2);pad=1e-7*sc;AA=(A.*S.')./sc;bb=(B-pad)./sc;z0=a.wn./S;w=u.box;z=w./S;
u.boxCable=min(AA(1:nc,:)*z+bb(1:nc));if joint,u.boxBody=AA(end,:)*z+bb(end);end
% Same padded full rows. Fast exact box projection needs no row reduction.
const=all(AA==0,2);u.rowsFull=nnz(~const);u.rows=u.rowsFull;
if any(bb(const)<0),u.status='CONSTANT_ROW_NEGATIVE';u.aggregateMs=1000*toc(tt);u.ms=1000*toc(st);return;end
Ap=AA(~const,:);bp=bb(~const);zlo=a.lo./S;zhi=a.hi./S;
if any(sum(max(Ap.*zlo.',Ap.*zhi.'),2)+bp<0),u.status='ROW_BOX_INFEASIBLE';u.aggregateMs=1000*toc(tt);u.ms=1000*toc(st);return;end
needsQP=any(AA*z+bb<0);u.aggregateMs=1000*toc(tt);
if needsQP
 if c.prune
  pt=tic;gamma=repmat(L.gamma,nc/numel(L.gamma),1);g=gamma./sc(1:nc);
  [keep,u.minWitness]=prune136(AA,bb,g,nc,const,zlo,zhi);
  Ap=AA(keep,:);bp=bb(keep);u.rows=size(Ap,1);u.removed=u.rowsFull-u.rows;u.pruneMs=1000*toc(pt);
 end
 tt=tic;u.calls=1;try
  if c.centered
   [z,u.flag]=center137(Ap,bp,zlo,zhi,z0,a.W,z,opt);
  else % offline replay of REV136 coordinates only; never selected by primary test
   [z,~,u.flag]=quadprog(diag(a.W),-a.W.*z0,-Ap,bp,[],[],zlo,zhi,[],opt);
  end
 catch ME,u.status=['QP_EXCEPTION:',ME.identifier];u.solveMs=1000*toc(tt);u.ms=1000*toc(st);return;end;u.solveMs=1000*toc(tt);
 if numel(z)~=3||any(~isfinite(z)),u.status='QP_NO_FINITE_CANDIDATE';u.ms=1000*toc(st);return;end
 w=S.*z; if any(~isfinite(w)),u.status='QP_NO_FINITE_CANDIDATE';u.ms=1000*toc(st);return;end; clipped=min(a.hi,max(a.lo,w));u.clipMax=max(abs((clipped-w)./S));w=clipped;
end
tt=tic;u.candidate=w;raw=B+A*w;u.raw=min(raw);u.res=min((raw-pad)./sc);u.ok=all(isfinite(w))&&all(w>=a.lo&w<=a.hi)&&all(raw>=5e-8*sc)&&(u.calls==0||u.clipMax<=1e-8);u.checkMs=1000*toc(tt);
if u.ok,u.w=w;u.psiLB=min([L.psi0;raw(find(L.psiMask))]);u.cost=.5*sum(a.W.*((w-a.wn)./S).^2);u.status='CERTIFIED';if u.calls>0&&u.flag<=0,u.status='CERTIFIED_FEASIBLE_NONOPTIMAL';end
 if u.calls>0,u.kind='ANGLE_QP';elseif isequal(w,a.wn),u.kind='NO_MOD';else,u.kind='BOX_ONLY';end
else,u.status='FINAL_REJECT';if u.calls>0&&u.clipMax>1e-8,u.status='BOX_NUMERIC_REJECT';end;end
u.ms=1000*toc(st);
end
function r=record132(label,k,t,a,u,L,Q,c)
[e,b,hL,hQ,ten]=values132(a,c);A=L.A;B=L.b;sc=max([abs(B),sum(abs(A).*max(abs([a.lo,a.hi]),[],2).',2),1e-12*ones(size(B))],[],2);pad=1e-7*sc;
m=min((B+sum(max(A.*a.lo.',A.*a.hi.'),2)-pad)./sc);lb=NaN;bl=NaN;if u.ok,lb=e*exp(-c.lambda*a.H);if ~isempty(Q),bl=min([b;Q.b+Q.A*u.w]);end,end
r={label,k,t,a.H,u.scope,acosd(max(-1,min(1,hL+cosd(60)))),acosd(max(-1,min(1,hQ+cosd(40)))),norm(cross(a.y(17:19),a.y(14:16))),a.y(20),a.y(21),a.lo(1),a.hi(1),ten,e,b,L.E1,L.E2,L.M4,logical(u.initial),logical(u.ok),u.kind,u.status,u.calls,u.flag,u.ms,u.cableMs,u.bodyMs,u.solveMs,u.checkMs,u.boxCable,u.boxBody,m,u.raw,u.res,lb,bl,u.cost,a.wn(1),a.wn(2),a.wn(3),u.box(1),u.box(2),u.box(3),u.candidate(1),u.candidate(2),u.candidate(3),u.w(1),u.w(2),u.w(3),e<=1e-12&&e>=-1e-12&&L.E1<0,L.psi0,L.E2+c.lambda*L.E1,u.psiLB,u.aggregateMs,u.rows,.5*a.H^2*(u.w(1)-u.box(1)),a.H*(u.w(1)-u.box(1)),L.M0,L.Mnu,L.M0+L.Mr*max(abs(a.y(21)),abs(a.y(21)+a.H*u.w(1)))+(abs(L.Cn)+L.Mnu)*abs(u.w(1)),L.Mr,u.clipMax,u.rowsFull,u.removed,u.pruneMs,u.minWitness,L.reserve0,reservelb137(L,a,u.w),L.Cn,L.Dmax,L.D1max,L.CnLo,L.CnHi,L.E40,L.E4A(1),L.E4A(2),L.E4A(3),L.M5c,L.M5r,L.M5n};
end
function row=dense132(label,k,t,a,u,L,Q,c)
w=u.w;kind='ACCEPTED';if ~u.ok,w=u.box;kind='BOX_DIAGNOSTIC_NOT_APPLIED';end
row=densebranch133(label,k,t,a,u,L,Q,c,w,kind);
end
function row=densebranch133(label,k,t,a,u,L,Q,c,w,kind)
ss=linspace(0,a.H,81);[~,Y]=ode45(@(~,y)rhs127(y,a.P,w,a.tz),ss,a.y,odeset('RelTol',1e-11,'AbsTol',1e-13));v=zeros(numel(ss),7);gapQ=nan(numel(ss),1);gapL=gapQ;gapPsi=gapQ;
for j=1:numel(ss),aa=a;aa.y=norm127(Y(j,:).');[e,b,hL,hQ,ten]=values132(aa,c);psi=psi133(aa,c,e);v(j,:)=[e,b,hL,hQ,ten,aa.y(20),psi];s=ss(j);rho=s/a.H;gapL(j)=e-L.B0*exp(-c.lambda*s);gapPsi(j)=psi-(L.p+L.pa*w-L.pr*abs(w(1))-L.prate*abs(a.y(21)+a.H*w(1))).'*rho.^(0:5).';if ~isempty(Q),gapQ(j)=b-(Q.B0+s*(Q.B1+Q.BA*w)-s^2/2*Q.M2);end,end
aa=a;aa.y=norm127(Y(end,:).');reserveEnd=reserveval137(aa,c);reserveLB=reservelb137(L,a,w);accepted=strcmp(kind,'ACCEPTED');row={label,k,t,a.H,u.scope,kind,min(v(:,1)),min(v(:,2)),min(v(:,3)),min(v(:,4)),min(v(:,5)),min(v(:,6)),max(v(:,6)),v(end,1),min(gapL),min(gapQ),accepted&&min(gapL)<-1e-8,accepted&&~isempty(Q)&&min(gapQ)<-1e-8,accepted&&min(v(:,1))<-1e-8,accepted&&~isempty(Q)&&min(v(:,2))<-1e-8,min(v(:,7)),v(end,7),min(gapPsi),accepted&&min(gapPsi)<-1e-8,accepted&&min(v(:,7))<-1e-8,reserveEnd,reserveLB,reserveEnd-reserveLB,accepted&&c.reserve>0&&reserveEnd<-1e-8,accepted&&reserveEnd-reserveLB<-1e-8};
end
function psi=psi133(a,c,e)
y=a.y;q=y(14:16);ol=y(17:19);v=cross(ol,q);R=rot119(y(1:4));l1=-cross(q,y(20)*R(:,3))/(a.P.m*a.P.cableL);ac=cross(l1,q)+cross(ol,v);psi=-v(3)-2*c.cL*dot(v,ac)+c.lambda*e;
end
function save132(work,D,A,E,R)
files={'DETAIL.csv','DENSE.csv','ERRORS.csv','REPLAY.csv'};data={D,A,E,R};names={{'Flight','Index','Time','H','Scope','CableDeg','BodyDeg','CableSpeed','T0','Tdot0','NuLo','NuHi','Tension0','CableE','BodyB','Edot','Eddot','M4','InitialOK','Success','InputKind','Status','QPCalls','SolverFlag','DecisionMs','CableBuildMs','BodyBuildMs','SolveMs','CheckMs','BoxCableResidual','BoxBodyResidual','CableMinRowBoxMax','MinRaw','MinNormalized','CableLB','BodyLB','Cost','NomNu','NomX','NomY','BoxNu','BoxX','BoxY','CandidateNu','CandidateX','CandidateY','Nu','TauX','TauY','NearBoundaryOutward','Psi0','PsiDot0','PsiLB','AggregateMs','QPConstraintRows','DeltaTEnd','DeltaRateEnd','M4Constant','M4ResidualPerAbsNu','M4Selected','M4PerAbsRate','ScaledBoxClipMax','FullConstraintRows','RemovedRows','PruneMs','MinWitnessMargin','Reserve0','TerminalReserveLB','SignedNuCoeff','AlignmentMax','AlignmentRateMax','SignedNuLo','SignedNuHi','E4AtZero','E4ANu','E4AX','E4AY','M5Constant','M5PerAbsRate','M5PerAbsNu'}, {'Flight','Index','Time','H','Scope','Evaluation','MinE','MinB','MinCableH','MinBodyH','MinTension','MinT','MaxT','EndE','MinCableTaylorGap','MinBodyTaylorGap','CableBoundViolation','BodyBoundViolation','CableViolation','BodyViolation','MinPsi','EndPsi','MinPsiTaylorGap','PsiBoundViolation','PsiViolation','TerminalReserve','TerminalReserveLB','TerminalReserveGap','TerminalReserveViolation','TerminalReserveBoundViolation'}, {'Flight','Index','Time','Identifier','Message'}, {'Flight','Index','Time','H','SetupMs','ReplayError'}};
for i=1:numel(files),T=tab126(data{i},names{i});writetable(T,fullfile(work,files{i}));end
save(fullfile(work,'CHECKPOINT.mat'),'D','A','E','R','-v7.3');
end
function summary132(work,D)
T=readtable(fullfile(work,'DETAIL.csv'),'TextType','char');rows={};
for f=unique(T.Flight).',for s=unique(T.Scope).',for h=unique(T.H).'
 z=strcmp(T.Flight,f{1})&strcmp(T.Scope,s{1})&T.H==h;if ~any(z),continue;end
 for kind={'ALL','NO_MOD','BOX_ONLY','ANGLE_QP','FAIL','SOLVER_CALLED'}
  if strcmp(kind{1},'ALL'),m=z;elseif strcmp(kind{1},'SOLVER_CALLED'),m=z&T.QPCalls>0;else,m=z&strcmp(T.InputKind,kind{1});end
  for phase={'DecisionMs','CableBuildMs','BodyBuildMs','AggregateMs','PruneMs','SolveMs','CheckMs'},x=T.(phase{1});rows(end+1,:)=[{f{1},s{1},h,kind{1},phase{1}},timrow131(x(m),T.H(m))];end %#ok<AGROW>
 end
end,end,end
U=tab126(rows,{'Flight','Scope','H','InputKind','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt'});writetable(U,fullfile(work,'TIMING.csv'));
% Successful publication has all raw CSVs; temporary checkpoint need not leave machine.
if isfile(fullfile(work,'CHECKPOINT.mat')),delete(fullfile(work,'CHECKPOINT.mat'));end
end

function [L,E]=cable139(a,c)
% E=h-cL||qdot||^2. Exact original derivatives to third order.
% Uniform fourth derivative bound using full physical actuator box, no local radius.
y=a.y;P=a.P;H=a.H;q=y(14:16);ol=y(17:19);om=y(5:7);R=rot119(y(1:4));ez=[0;0;1];J=P.J;mL=P.m*P.cableL;T=y(20);Td=y(21);b=R(:,3);
f=T*b;bd=R*cross(om,ez);fd=Td*b+T*bd;
od=([0;0;a.tz]-cross(om,J.*om))./J;bdd=R*(cross(om,cross(om,ez))+cross(od,ez));fdd=2*Td*bd+T*bdd;fA=[b,-T*R(:,2)/J(1),T*R(:,1)/J(2)];
v=cross(ol,q);l1=-cross(q,f)/mL;ac=cross(l1,q)+cross(ol,v);l2=-(cross(v,f)+cross(q,fd))/mL;qjerk=cross(l2,q)+2*cross(l1,v)+cross(ol,ac);l3=-(cross(ac,f)+2*cross(v,fd)+cross(q,fdd))/mL;snap=cross(l3,q)+3*cross(l2,v)+3*cross(l1,ac)+cross(ol,qjerk);snapA=-(eye(3)-q*q.')*fA/mL;
E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=-v(3)-2*c.cL*dot(v,ac);E2=-ac(3)-2*c.cL*(dot(ac,ac)+dot(v,qjerk));E3=-qjerk(3)-2*c.cL*(3*dot(ac,qjerk)+dot(v,snap));EA=-2*c.cL*v.'*snapA;
[O,Od,Odd]=bodybounds131(a);[tl,th,dl,dh]=thrusttube122(T,Td,H,a.lo(1),a.hi(1));F0=max(abs([tl,th]));TdM=max(abs([dl,dh]));Nu=max(abs([a.lo(1),a.hi(1)]));
b1=O;b2=O^2+Od;b3=O^3+3*O*Od+Odd;F1=TdM+F0*b1;
% F2 and F3 are affine upper bounds in abs(nu), not the maximum nu.
F2c=2*TdM*b1+F0*b2;F3c=3*TdM*b2+F0*b3;
% Alignment-aware bound on the entire physical box. d = q cross b.
d0=cross(q,b);d10=cross(v,b)+cross(q,bd);
% REV137 global majorants are valid seeds; refine only by minima.
L1=F0/mL;L0=norm(ol)+H*L1;L1=min(L1,(norm(cross(q,f))+H*(L0*F0+F1))/mL);L0=min(L0,norm(ol)+H*L1);
Q1=L0;Q2=L1+L0*Q1;L2=(Q1*F0+F1)/mL;Q3=L2+2*L1*Q1+L0*Q2;
% Refine derivative norm bounds using exact initial derivatives and the
% global bounds, in a fixed acyclic sequence (not adaptive search).
Q4g=(Q2*F0+2*Q1*F1+F2c+Nu)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
L2=(Q1*F0+F1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Fixed acyclic refinements: all right-hand bounds already valid.
for it=1:2
 D2=Q2+2*Q1*b1+b2;
 D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
 D1=min(Q1+b1,norm(d10)+H*D2);
 L1=min(L1,F0*D/mL);L0=min(L0,norm(ol)+H*L1);
 Q1=min(Q1,L0);Q2=min(Q2,L1+L0*Q1);
 L2=(TdM*D+F0*D1)/mL;
 Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
 Q4g=(Nu*D+2*TdM*D1+F0*D2)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
 Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
end
D2=Q2+2*Q1*b1+b2;
D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
D1=min(Q1+b1,norm(d10)+H*D2);
L2=(TdM*D+F0*D1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Exact cable angular acceleration -T*d/mL, differentiated twice.
% q'''' = ol''' cross q + 3 ol'' cross q' + 3 ol' cross q'' + ol cross q'''.
Q4c=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3;
Q4r=(2*D1+3*D*Q1)/mL;Q4n=D/mL;
F1c=F0*b1;F2c0=F0*b2;F3c0=F0*b3;
kf=2*c.cL/mL;G=min(1+kf*F0,norm(kf*f-ez)+kf*(max(abs([tl-T,th-T]))+F0*H*O));
M0=G*Q4c+kf*(3*Q3*F1c+3*Q2*F2c0+Q1*F3c0);
Mr=G*Q4r+kf*(3*Q3+6*Q2*b1+3*Q1*b2);
Mnu=G*Q4n+kf*(3*Q2+3*Q1*b1);
% Exact coefficient of nu in E4 (all other terms retained in M0,Mr).
% Cn = (d x q)_z/mL - 4*kf*T*||d||^2/mL
%      + 3*kf*((ol x v)'*b + v'*bd).
% Cn is independent of the instantaneous torque. Bound its variation via
% exact initial values and global derivative norm majorants, then intersect
% the resulting interval with the symmetric absolute majorant.
dz=cross(d0,q);Cn0=(dz(3)-4*kf*T*dot(d0,d0))/mL+3*kf*(dot(cross(ol,v),b)+dot(v,bd));
dT=max(abs([tl-T,th-T]));
DeltaCn=H*(D1+D*Q1)/mL+4*kf/mL*(dT*D^2+abs(T)*(D+norm(d0))*H*D1)+3*kf*H*(L1*Q1+L0*Q2+L0*Q1*b1+Q2*b1+Q1*b2);
pg=512*eps(max([1,abs(Cn0),DeltaCn,Mnu]));
clo=max(-Mnu,Cn0-DeltaCn)-pg;chi=min(Mnu,Cn0+DeltaCn)+pg;
assert(isfinite(clo)&&isfinite(chi)&&clo<=chi,'REV140:SignedInterval');
Cn=clo+(chi-clo)/2;Mnu=max(Cn-clo,chi-Cn);
% E4 >= Cn*nu - M0 - Mr*abs(Tdot(s)) - Mnu*abs(nu).
M0=M0+128*eps(max(1,M0));Mr=Mr+128*eps(max(1,Mr));Mnu=Mnu+128*eps(max(1,Mnu));M4=M0+Mr*TdM+(abs(Cn)+Mnu)*Nu;
% Exact |Tdot(s)| convex chord. Integrate its affine-in-time bound in
% the Taylor integral remainder for E and Eprime separately.
% E lower: cubic Taylor plus Cn*nu*s^4/24 minus (M0+Mr*r0+Mnu*n)*s^4/24
%          minus Mr*(r1-r0)*s^5/(120*H).
r0=abs(Td);pe=[E;H*E1;H^2/2*E2;H^3/6*E3;-H^4/24*(M0+Mr*r0);H^4/120*Mr*r0];
ge=[0;0;0;H^3/6;0;0];re=[0;0;0;0;H^4/24*Mnu;0];rt=[0;0;0;0;0;H^4/120*Mr];
p=c.lambda*pe+[pe(2:6).*(1:5)'/H;0];g=c.lambda*ge+[ge(2:6).*(1:5)'/H;0];pr=c.lambda*re+[re(2:6).*(1:5)'/H;0];prate=c.lambda*rt+[rt(2:6).*(1:5)'/H;0];
gne=[0;0;0;0;H^4/24*Cn;0];gn=c.lambda*gne+[gne(2:6).*(1:5)'/H;0];pa=g*EA+gn*[1,0,0];psi0=E1+c.lambda*E;
% Degree-five Bernstein on four fixed subintervals, omitting duplicate
% endpoints. Nonnegative coefficients of remainder absolute-value terms.
C=bernstein140();
bb0=C*p;gamma=C*g;AA0=C*pa;rr=C*pr;rrt=C*prate;nPsi=numel(bb0);
% E, Eprime and Esecond are bounded by the same integrated E4 envelope
% and its first/second derivatives, respectively (nonnegative kernels).
% The terminal reserve is Psi(H)+ell*PsiDot(H), ell fixed for all snapshots.
% This is a terminal margin condition, not a proof of next-step feasibility.
% R = lambda E + (1+ell*lambda) Eprime + ell Esecond.
% E4 at the initial state is affine in the held input, since T third derivative = 0
% and body angular acceleration and its time derivative are affine in torque.
G0=kf*f-ez;odd0=-(cross(od,J.*om)+cross(om,J.*od))./J;
bddd0=R*(cross(om,cross(om,cross(om,ez)))+cross(od,cross(om,ez))+2*cross(om,cross(od,ez))+cross(odd0,ez));
f3=3*Td*bdd+T*bddd0;f3A=zeros(3,3);f3A(:,1)=3*bd;
for ii=1:2
 odA=zeros(3,1);odA(ii)=1/J(ii);oddA=-(cross(odA,J.*om)+cross(om,J.*odA))./J;
 bddA=R*cross(odA,ez);bdddA=R*(cross(odA,cross(om,ez))+2*cross(om,cross(odA,ez))+cross(oddA,ez));
 f3A(:,ii+1)=3*Td*bddA+T*bdddA;
end
assert(isequal(size(qjerk),[3,1])&&isequal(size(fd),[3,1])&&isequal(size(snap),[3,1])&&isequal(size(f3),[3,1]),'REV140:DerivativeShape');
E40=dot(snap,G0)+kf*(3*dot(qjerk,fd)+3*dot(ac,fdd)+dot(v,f3));
E4A=G0.'*snapA+kf*(3*ac.'*fA+v.'*f3A);
% Bound |E5| <= M5c + M5r*|Tdot(s)| + M5n*|nu|.
% Product rule E5 uses coefficients 1,4,6,4,1.
% q4 norm <= Q4c+Q4r*|Tdot|+Q4n*|nu| (REV138).
% q5 norm uses derivatives of ol'=-T*d/mL, d=q cross b.
gJ=(J([2 3 1])-J([3 1 2]))./J;Oddd=2*norm(gJ)*(Od^2+O*Odd);
b4=O^4+6*O^2*Od+3*Od^2+4*O*Odd+Oddd;
D3=Q3+3*Q2*b1+3*Q1*b2+b3;
Q5c=(F0*D3+4*F0*D2*Q1+6*F0*D1*Q2)/mL+4*L1*Q3+L0*Q4c;
Q5r=(3*D2+8*D1*Q1+6*D*Q2)/mL+L0*Q4r;
Q5n=(3*D1+4*D*Q1)/mL+L0*Q4n;
% Bound rate^2 by TdM*|rate| and |nu|*|rate| by TdM*|nu|.
M5c=G*Q5c+kf*(4*Q4c*F0*b1+6*Q3*F0*b2+4*Q2*F0*b3+Q1*F0*b4);
M5r=G*Q5r+kf*(4*(Q4c+Q4r*(F0*b1+TdM))+12*Q3*b1+12*Q2*b2+4*Q1*b3);
M5n=G*Q5n+kf*(4*Q4n*(F0*b1+TdM)+6*Q3+12*Q2*b1+6*Q1*b2);
M5c=M5c+128*eps(max(1,M5c));M5r=M5r+128*eps(max(1,M5r));M5n=M5n+128*eps(max(1,M5n));
ell=c.reserve;lam=c.lambda;
k0=lam*H^5/120+(1+ell*lam)*H^4/24+ell*H^3/6;
k1=lam*H^5/720+(1+ell*lam)*H^4/120+ell*H^3/24;
g3=lam*H^3/6+(1+ell*lam)*H^2/2+ell*H;
g4=lam*H^4/24+(1+ell*lam)*H^3/6+ell*H^2/2;
reserveP=lam*(E+H*E1+H^2/2*E2+H^3/6*E3+H^4/24*E40)+(1+ell*lam)*(E1+H*E2+H^2/2*E3+H^3/6*E40)+ell*(E2+H*E3+H^2/2*E40)-k0*M5c-(k0-k1)*M5r*r0;
reserveA=g3*EA+g4*E4A;reserveNu=k0*M5n;reserveRate=k1*M5r;
% Terminal rows have a different torque direction. Set gamma=0 to
% keep them explicitly (only Psi rows participate in the hull pruning).
if c.reserve>0,bb0=[bb0;reserveP];gamma=[gamma;0];AA0=[AA0;reserveA];rr=[rr;reserveNu];rrt=[rrt;reserveRate];end
assert(all(isfinite([E40,E4A,M5c,M5r,M5n,reserveP,reserveA,reserveNu,reserveRate]))&&all([M5c,M5r,M5n]>=0),'REV140:TerminalBound');
assert(all(rr>=0)&&all(rrt>=0),'REV140:RemainderSigns');
% abs(nu) and abs(Td+H*nu): exact simultaneous sign expansion. A sign
% can be removed only when its argument has that sign throughout box.
sn=[-1,1];if a.lo(1)>=0,sn=1;elseif a.hi(1)<=0,sn=-1;end
sr=[-1,1];if Td+H*a.lo(1)>64*eps(max([1,abs(Td),abs(H*a.lo(1))])),sr=1;elseif Td+H*a.hi(1)<-64*eps(max([1,abs(Td),abs(H*a.hi(1))])),sr=-1;end
AA=zeros(numel(bb0)*numel(sn)*numel(sr),3);bb=zeros(size(AA,1),1);ix=0;
for signNu=sn,for signRate=sr,idx=ix+(1:numel(bb0));AA(idx,:)=AA0-(signNu*rr+signRate*H*rrt)*[1,0,0];bb(idx)=bb0-signRate*Td*rrt;ix=ix+numel(bb0);end,end
bb=bb-128*eps(max(1,abs(bb)));
L=struct('B0',E,'b',bb,'A',AA,'p',p,'pa',pa,'pr',pr,'prate',prate,'M4',M4,'M0',M0,'Mr',Mr,'Mnu',Mnu,'Cn',Cn,'Dmax',D,'D1max',D1,'CnLo',clo,'CnHi',chi,'E1',E1,'E2',E2,'E3',E3,'EA',EA,'psi0',psi0,'gamma',gamma,'psiMask',repmat((1:numel(bb0))'<=nPsi,numel(sn)*numel(sr),1),'reserveP',reserveP,'reserveA',reserveA,'reserveNu',reserveNu,'reserveRate',reserveRate,'reserve0',psi0+c.reserve*(E2+c.lambda*E1),'E40',E40,'E4A',E4A,'M5c',M5c,'M5r',M5r,'M5n',M5n);
assert(all(isfinite([bb;AA(:);M4;psi0;M0;Mr;Mnu])),'REV140:CableBound');
end

function C=bernstein140()
% Separate workspace: cache initialization must never overwrite dynamics.
persistent cache
if isempty(cache)
 cache=zeros(24,6);
 for seg=0:3
  for ib=0:5
   for ip=0:5
    for ik=0:min(ib,ip)
     cache(6*seg+ib+1,ip+1)=cache(6*seg+ib+1,ip+1)+nchoosek(ip,ik)*(seg/4)^(ip-ik)*(1/4)^ik*nchoosek(ib,ik)/nchoosek(5,ik);
    end
   end
  end
 end
 cache=cache([2:6,8:12,14:18,20:24],:);
end
C=cache;
end

function [Q,B0]=body131(a,c)
y=a.y;R=rot119(y(1:4));om=y(5:7);J=a.P.J;H=a.H;ez=[0;0;1];bd=R*cross(om,ez);od=([0;0;a.tz]-cross(om,J.*om))./J;
B0=R(3,3)-cosd(a.o.bodyDeg)-c.cQ*dot(om(1:2),om(1:2));B1=bd(3)-2*c.cQ*dot(om(1:2),od(1:2));BA=[0,-2*c.cQ*om(1)/J(1),-2*c.cQ*om(2)/J(2)];
[O,Od,Odd]=bodybounds131(a);M2=O^2+Od+2*c.cQ*(Od^2+O*Odd);M2=M2+128*eps(max(1,M2));v=B0+H*B1-.5*H^2*M2;v=v-128*eps(max(1,abs(v)));Q=struct('B0',B0,'A',H*BA,'b',v,'B1',B1,'BA',BA,'M2',M2);assert(all(isfinite([v;BA(:);M2])),'REV131:BodyBound');
end

function [O,Od,Odd]=bodybounds131(a)
J=a.P.J;om=a.y(5:7);tm=[max(abs([a.lo(2:3),a.hi(2:3)]),[],2);abs(a.tz)];g=(J([2 3 1])-J([3 1 2]))./J;
O=(sqrt(sum(J.*om.^2))+a.H*sqrt(sum(tm.^2./J)))/sqrt(min(J));Od=norm(tm./J)+norm(g)*O^2/2;Odd=2*norm(g)*O*Od;
end

function [l,h,dl,dh]=thrusttube122(T,Td,H,ul,uh)
% For s>=0, T(s,u) monotonically increases with u. Exact real-arithmetic
% extrema of two endpoint quadratics, including the stationary time.
vl=[T,T+H*Td+.5*H^2*ul];vh=[T,T+H*Td+.5*H^2*uh];
if ul~=0,s=-Td/ul;if s>0&&s<H,vl(end+1)=T+s*Td+.5*s^2*ul;end,end
if uh~=0,s=-Td/uh;if s>0&&s<H,vh(end+1)=T+s*Td+.5*s^2*uh;end,end
p=64*eps(max([1,abs(T),abs(H*Td),abs(H^2*ul),abs(H^2*uh)]));
l=min(vl)-p;h=max(vh)+p;pd=64*eps(max([1,abs(Td),abs(H*ul),abs(H*uh)]));
dl=min(Td,Td+H*ul)-pd;dh=max(Td,Td+H*uh)+pd;
end

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

function dx=rhs127(y,P,w,tz)
Q=y(1:4);om=y(5:7);q=y(14:16);ol=y(17:19);R=rot119(Q);f=y(20)*R(:,3);v=cross(ol,q);J=P.J;
dx=zeros(21,1);dx(1:4)=.5*[-dot(Q(2:4),om);Q(1)*om+cross(Q(2:4),om)];dx(5:7)=([w(2:3);tz]-cross(om,J.*om))./J;dx(8:10)=y(11:13);
dx(11:13)=((dot(q,f)-P.m*P.cableL*dot(v,v))/(P.m+P.mL))*q-[0;0;P.gravity];dx(14:16)=v;dx(17:19)=-cross(q,f)/(P.m*P.cableL);dx(20:21)=[y(21);w(1)];
end

function y=norm127(y)
y=y(:);y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));
end

function c=cfg124()
% Fixed as tested (P0); Tref uses actual m*l/(2*cL) in each hold.
c=struct('kind','NEW','cableKind','BACK','cQ',.0105,'kQ',4, ...
 'cL',.762*2/(2*(.762+.14)*9.81),'mu',.25,'nuB',.005,'kap',.1,'kb',4,'guard',32);
end

function path=findlog126(request,root,label)
% Exact-name search only: never substitute a different flight or newest log.
request=char(request);
if isfile(request),[ok,at]=fileattrib(request);assert(ok);path=at.Name;return;end
[folder,stem,ext]=fileparts(request);name=[stem,ext];
if ~isempty(folder)
 candidate=fullfile(root,request);
 if isfile(candidate),[ok,at]=fileattrib(candidate);assert(ok);path=at.Name;return;end
 error('REV126:ExplicitLogMissing','%s log path not found: %s',label,request);
end
% Prefer the same root used by LOGGER, then script/current parent Data roots.
roots={fullfile(pwd,'Data'),fullfile(root,'Data')};
loggerPath=which('LOGGER');
if ~isempty(loggerPath),roots{end+1}=fullfile(fileparts(fileparts(fileparts(loggerPath))),'Data');end
for start={root,pwd}
 parent=start{1};
 for k=1:4
  roots{end+1}=fullfile(parent,'Data'); %#ok<AGROW>
  next=fileparts(parent);if strcmp(next,parent)||isempty(next),break;end;parent=next;
 end
end
roots=unique(roots,'stable');hits={};
if isfile(fullfile(root,name)),hits{end+1}=fullfile(root,name);end
for k=1:numel(roots)
 if ~isfolder(roots{k}),continue;end
 for sub={'Sim_data','Exp_data',''}
  candidate=fullfile(roots{k},sub{1},name);
  if isfile(candidate),hits{end+1}=candidate;end %#ok<AGROW>
 end
 % Also support nested Data layouts, still requiring the exact filename.
 d=dir(fullfile(roots{k},'**',name));
 for j=1:numel(d),if ~d(j).isdir,hits{end+1}=fullfile(d(j).folder,d(j).name);end;end %#ok<AGROW>
end
for k=1:numel(hits),[ok,at]=fileattrib(hits{k});if ok,hits{k}=at.Name;end;end
if ispc,[~,ii]=unique(lower(string(hits)),'stable');hits=hits(ii);else,hits=unique(hits,'stable');end
if numel(hits)==1,path=hits{1};return;end
if numel(hits)>1,error('REV126:AmbiguousLog','%s exact-name log occurs in multiple locations. Pass the intended absolute path:\n%s',label,strjoin(hits,newline));end
error('REV126:LogNotFound','%s log %s not found. Searched Data roots:\n%s\nPlace the exact log in Data/Sim_data or pass its absolute path.',label,name,strjoin(roots,newline));
end

function x=at126(a,k),if iscell(a),x=a{k};else,x=a(k);end,end

function m=mass127(L,k,default)
% Read per-record estimator mass; fallback is allowed only if exact replay passes.
m=default;try,es=at126(L.estimator.result,k);v=double(es.state.mL);if isscalar(v)&&isfinite(v)&&v>0,m=v;end;catch,end
end

function r=timrow131(x,h)
x=x(:);h=h(:);ix=isfinite(x);x=x(ix);h=h(ix);p=nan(1,5);if ~isempty(x),p=[mean(x),median(x),quant131(x,.95),quant131(x,.99),max(x)];end
r=[{numel(x)},num2cell(p),{nnz(x>3),nnz(x>1000*h)}];
end

function v=quant131(x,p),x=sort(x);j=1+(numel(x)-1)*p;v=x(floor(j))+(j-floor(j))*(x(ceil(j))-x(floor(j)));end

function t=tab126(x,n),if isempty(x),x=cell(0,numel(n));end;assert(~any(ismember(n,{'Row','Variables'}))&&numel(unique(n))==numel(n),'REV130:ReservedColumn');t=cell2table(x,'VariableNames',n);end

function K=kernel132(T,q,H,B,varargin)
% REV60: ideal constant-ddT quadratic hold, one-cycle stopping set.
% Bernstein control points b0=T, b1=T+H*q/2, b2=T+H*q+H^2*nu/2.
% b3=b2+H*(q+H*nu)/2. All in [Tmin,Tmax] => hold and stop set.
% Within K_T the two endpoint linear constraints are necessary and sufficient.
% Bounds are conservatively rounded in floating point. No motor bandwidth claim.
validateattributes([T;q;H],{'numeric'},{'real','finite','numel',3});
validateattributes(B,{'numeric'},{'real','finite','numel',2,'nonnegative'});
assert(H>0&&B(2)>B(1),'CBF60:InputBounds','Invalid H or thrust limits');
B=double(B(:));T=double(T);q=double(q);H=double(H);
if ~isempty(varargin)
    validateattributes(varargin{1},{'numeric'},{'scalar','real','finite'});
    K=chain(T,q,H,B,double(varargin{1}));return;
end
K=struct('ok',false,'status','INITIAL_STOP_SET_UNCERTIFIED','hold',[Inf;-Inf], ...
 'nu',[Inf;-Inf],'qRange',[-2*(T-B(1))/H;2*(B(2)-T)/H], ...
 'startMargin',[T+H*q/2-B(1);B(2)-T-H*q/2], 'stop',-q/H);
if T<B(1)||T>B(2),return;end
b1=ia(iv(T),im(iv(.5),im(iv(H),iv(q))));
if b1(1)<B(1)||b1(2)>B(2),return;end
% For initial K_T, b0,b1 inside; hold iff b2 inside (quadratic Bezier).
lo=2*(B(1)-T-H*q)/H^2;hi=2*(B(2)-T-H*q)/H^2;
K.hold=[lo;hi];
lo=max(lo,(B(1)-T)/H^2-1.5*q/H);
hi=min(hi,(B(2)-T)/H^2-1.5*q/H);
stop=K.stop;
if ~all(isfinite([lo;hi;stop]))||lo>hi||~chain(T,q,H,B,stop)
 K.status='STOP_WITNESS_NOT_CERTIFIED';return;end
% Round both ends toward a certified witness. Convexity proves interval.
for side=1:2
 if side==1,a=lo;else,a=hi;end
 if ~chain(T,q,H,B,a)
  bad=a;good=stop;
  for k=1:32
   v=a+sign(stop-a)*eps(max(abs(a),realmin));
   if v==a||abs(v-stop)>abs(a-stop),break;end
   a=v;if chain(T,q,H,B,a),good=a;break;end;bad=a;
  end
  if good==stop
   for k=1:64
    mid=bad+(good-bad)/2;if mid==bad||mid==good,break;end
    if chain(T,q,H,B,mid),good=mid;else,bad=mid;end
   end
  end
  a=good;
 end
 if side==1,lo=a;else,hi=a;end
end
K.nu=[lo;hi];K.ok=lo<=hi;K.status='OK';
end
function ok=chain(T,q,H,B,v)
% Certify the actual binary64 terminal state admits a stopping input, too.
if ~cert(T,q,H,B,v),ok=false;return;end
te=T+H*q+.5*H^2*v;qe=q+H*v;
ok=cert(te,qe,H,B,-qe/H);
end
function ok=cert(T,q,H,B,v)
t=iv(T);q0=iv(q);h=iv(H);nu=iv(v);half=iv(.5);
b1=ia(t,im(half,im(h,q0)));b2=ia(ia(t,im(h,q0)),im(half,im(im(h,h),nu)));
qe=ia(q0,im(h,nu));b3=ia(b2,im(half,im(h,qe)));z=[t;b1;b2;b3];
ok=all(z(:,1)>=B(1)&z(:,2)<=B(2));
end
function r=iv(x),x=double(x(:));r=[x,x];end

function r=out(l,h)
if any(~isfinite([l(:);h(:)]))||any(l(:)>h(:)),error('SD52:Interval','Invalid interval arithmetic');end
% One outward ulp at the computed value (at least realmin*eps relative
% to normal scale; avoids relying on exact directed hardware rounding).
r=[l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin))];
if any(~isfinite(r(:))),error('SD52:Interval','Overflow');end
end

function r=ia(a,b)
l=a(:,1)+b(:,1);h=a(:,2)+b(:,2);r=out(l,h);
% All ia callers supply the same row counts. Exact zero is identity.
z=all(a==0,2);r(z,:)=b(z,:);z=all(b==0,2);r(z,:)=a(z,:);
end

function r=isub(a,b),r=ia(a,-flip(b,2));end

function r=im(a,b)
c=[a(:,1).*b(:,1),a(:,1).*b(:,2),a(:,2).*b(:,1),a(:,2).*b(:,2)];r=out(min(c,[],2),max(c,[],2));z=all(a==0,2)|all(b==0,2);r(z,:)=0;
end


function [D,S]=rolling137(P,c,opt,work)
% Paired closed-loop numerical stress, not actual HLC or real flight.
D={};S={};pairs={};fstate={};frows={};id=0;horizon=1.5;odeopt=odeset('RelTol',1e-9,'AbsTol',1e-11);
for H=[.025,.005],for theta=[0,30,45,55,58],for frac=[0,.45,.85],for cmd=[0,-30]
 id=id+1;vd=frac*sqrt(max(0,cosd(theta)-.5)/c.cL);base=synthetic132(P,H,theta,vd,0,8.84862,0,1);
 for refMode=0:1,for policy=0:1,for mode=0:1
  a=base;branch='BOX_BASELINE';if mode,branch='ANGLES';end;if policy,branch=[branch,'_DAMPED'];end;if refMode,branch=[branch,'_VARYING'];end
  stop='HORIZON';steps=0;minh=inf;minb=inf;mine=inf;minpsi=inf;mint=inf;maxnu=0;maxrate=0;maxdT=0;maxdq=0;nqp=0;
  for k=1:round(horizon/H)
   t=(k-1)*H;tt=tic;K=kernel132(a.y(20),a.y(21),H,[0;20]);kernelMs=1000*toc(tt);
   if ~K.ok,stop='ACTUATOR_KERNEL_INVALID';break;end
   a.lo=[K.nu(1);-1;-1];a.hi=[K.nu(2);1;1];
   % Synthetic PD (same law both branches, own current state); smoothly return attitude command.
   tilt=cmd*(1-tanh((t-.7)/.15))/2;Qd=[cosd(tilt/2);0;sind(tilt/2);0];Q=a.y(1:4);
   qe=[Qd(1)*Q(1)+dot(Qd(2:4),Q(2:4));Qd(1)*Q(2:4)-Q(1)*Qd(2:4)-cross(Qd(2:4),Q(2:4))];
   tau=-2*.6*sign(qe(1))*qe(2:4)-.16*a.y(5:7);Tref=(P.m+P.mL)*P.gravity+refMode*2*sin(2*pi*2*t);a.tz=max(-1,min(1,tau(3)));rho=.25*policy;nuNom=(2*(Tref-a.y(20))/H^2-(2+4*rho)*a.y(21)/H)/(1+4*rho);a.wn=[nuNom;tau(1:2)];
   [e,b,hL,hQ,ten]=values132(a,c);psi=psi133(a,c,e);box=min(a.hi,max(a.lo,a.wn));w=box;decision=NaN;calls=0;kind='BASELINE';status='BOX_BASELINE';lb=NaN;psilb=NaN;cb=NaN;bb=NaN;ag=NaN;sol=NaN;chk=NaN;extra={NaN,NaN,NaN,NaN,NaN,NaN};
   if ten<=0,stop='INITIAL_SLACK';break;end
   if mode
    [u,L,Q]=decide132(a,c,true,opt);decision=u.ms;calls=u.calls;kind=u.kind;status=u.status;cb=u.cableMs;bb=u.bodyMs;ag=u.aggregateMs;sol=u.solveMs;chk=u.checkMs;nqp=nqp+calls;extra={u.rowsFull,u.rows,u.removed,u.pruneMs,NaN,NaN};
    if u.calls>0,pairs(end+1,:)=compare136(branch,id,t,a,u,true,c,opt);end %#ok<AGROW>
    if ~u.ok,stop=status;[fs,fr]=failure136(branch,id,k,t,a,u,L,Q);fstate(end+1,:)=fs;frows=[frows;fr];D(end+1,:)=[{id,branch,H,theta,frac,cmd,k,t,status,kind,false,decision,calls,kernelMs,cb,bb,ag,sol,chk,e,b,psi,hL,hQ,ten,a.y(20),a.y(21)},num2cell(nan(1,15)),{Tref,u.flag,u.candidate(1),u.candidate(2),u.candidate(3),u.raw,u.res,u.clipMax},extra];break;end
    w=u.w;lb=e*exp(-c.lambda*H);psilb=u.psiLB;
   end
   ss=linspace(0,H,17);[~,Y]=ode45(@(~,y)rhs127(y,P,w,a.tz),ss,a.y,odeopt);v=zeros(numel(ss),7);
   for j=1:numel(ss),aa=a;aa.y=norm127(Y(j,:).');[ee,be,hh,hq,te]=values132(aa,c);v(j,:)=[ee,be,psi133(aa,c,ee),hh,hq,te,aa.y(20)];end
   mm=min(v,[],1);mxT=max(v(:,7));endrate=a.y(21)+H*w(1);dt=.5*H^2*(w(1)-box(1));dq=H*(w(1)-box(1));steps=steps+1;minh=min(minh,mm(4));minb=min(minb,mm(5));mine=min(mine,mm(1));minpsi=min(minpsi,mm(3));mint=min(mint,mm(6));maxnu=max(maxnu,abs(w(1)));maxrate=max([maxrate,abs(a.y(21)),abs(endrate)]);maxdT=max(maxdT,abs(dt));maxdq=max(maxdq,abs(dq));
   if mode,aa=a;aa.y=norm127(Y(end,:).');extra(5:6)={reserveval137(aa,c),reservelb137(L,a,w)};end
   row={id,branch,H,theta,frac,cmd,k,t,status,kind,true,decision,calls,kernelMs,cb,bb,ag,sol,chk,e,b,psi,hL,hQ,ten,a.y(20),a.y(21),w(1),w(2),w(3),dt,dq,mm(1),mm(2),mm(3),mm(4),mm(5),mm(6),mm(7),mxT,lb,psilb,Tref,NaN,NaN,NaN,NaN,NaN,NaN,NaN};if mode,row(end-6:end)={u.flag,u.candidate(1),u.candidate(2),u.candidate(3),u.raw,u.res,u.clipMax};end;D(end+1,:)=[row,extra]; %#ok<AGROW>
   a.y=norm127(Y(end,:).');
   if mm(6)<=0,stop='SAMPLED_SLACK';break;end
   if mm(4)<-1e-8||mm(5)<-1e-8,stop='PHYSICAL_ANGLE_VIOLATION';break;end
   if mode&&(mm(1)<-1e-8||mm(2)<-1e-8||mm(3)<-1e-8||extra{5}<-1e-8||extra{5}-extra{6}<-1e-8),stop='NUMERIC_CERTIFICATE_VIOLATION';break;end
  end
  if steps==0,minh=NaN;minb=NaN;mine=NaN;minpsi=NaN;mint=NaN;maxnu=NaN;maxrate=NaN;maxdT=NaN;maxdq=NaN;end
  S(end+1,:)={id,branch,H,theta,frac,cmd,steps,steps*H,stop,minh,minb,mine,minpsi,mint,maxnu,maxrate,maxdT,maxdq,nqp}; %#ok<AGROW>
 end,end,end
 if mod(id,5)==0,writeroll136(work,D,S);writepairs136(work,pairs,'QP_COMPARE_ROLL.csv');writefails136(work,fstate,frows);fprintf('[REV140] rolling %d/60\n',id);end
end,end,end,end
writeroll136(work,D,S);writepairs136(work,pairs,'QP_COMPARE_ROLL.csv');writefails136(work,fstate,frows);
end
function writeroll136(work,D,S)
n={'CaseID','Branch','H','Theta0','SpeedFraction','CommandTilt','Step','Time','Status','InputKind','Applied','DecisionMs','QPCalls','KernelMs','CableBuildMs','BodyBuildMs','AggregateMs','SolveMs','CheckMs','E0','B0','Psi0','CableH0','BodyH0','Tension0','T0','Rate0','Nu','TauX','TauY','DeltaTEnd','DeltaRateEnd','MinE','MinB','MinPsi','MinCableH','MinBodyH','MinTension','MinT','MaxT','CableLB','PsiLB','Tref','SolverFlag','CandidateNu','CandidateX','CandidateY','MinRaw','MinNormalized','ScaledBoxClipMax','FullConstraintRows','QPConstraintRows','RemovedRows','PruneMs','TerminalReserve','TerminalReserveLB'};
writetable(tab126(D,n),fullfile(work,'ROLL_DETAIL.csv'));writetable(tab126(S,{'CaseID','Branch','H','Theta0','SpeedFraction','CommandTilt','AppliedSteps','AppliedSeconds','Termination','MinCableH','MinBodyH','MinE','MinPsi','MinTension','MaxAbsNu','MaxAbsRate','MaxAbsDeltaT','MaxAbsDeltaRate','QPCalls'}),fullfile(work,'ROLL_SUMMARY.csv'));
T=readtable(fullfile(work,'ROLL_DETAIL.csv'),'TextType','char');T.DecisionPlusKernelMs=T.DecisionMs+T.KernelMs;rows={};for branch={'ANGLES','ANGLES_DAMPED','ANGLES_VARYING','ANGLES_DAMPED_VARYING'},for h=unique(T.H).',for kind={'ALL','NO_MOD','BOX_ONLY','ANGLE_QP','FAIL','SOLVER_CALLED'}
 z=strcmp(T.Branch,branch{1})&T.H==h;if strcmp(kind{1},'SOLVER_CALLED'),z=z&T.QPCalls>0;elseif ~strcmp(kind{1},'ALL'),z=z&strcmp(T.InputKind,kind{1});end
 for phase={'DecisionMs','KernelMs','DecisionPlusKernelMs','CableBuildMs','BodyBuildMs','AggregateMs','PruneMs','SolveMs','CheckMs'},x=T.(phase{1});rows(end+1,:)=[{branch{1},h,kind{1},phase{1}},timrow131(x(z),T.H(z))];end
end,end,end
writetable(tab126(rows,{'Branch','H','InputKind','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt'}),fullfile(work,'ROLL_TIMING.csv'));
end

function [keep,minWitness]=prune136(A,b,g,nc,const,lo,hi)
% A*z+b >= 0 are the actual padded, normalized QP rows.
% Positive gamma permits division by g=gamma/scale. Every deletion is
% independently certified by a convex combination of ALWAYS-KEPT rows.
% Hull proposals alone are never a deletion certificate.
keep=~const;minWitness=NaN;ix=find(~const(1:nc)&isfinite(g)&g>0);
if numel(ix)<2,return;end
U=A(ix,:)./g(ix);V=b(ix)./g(ix);
if any(~isfinite([U(:);V])),return;end
sl=-U(:,1)*(hi(1)-lo(1));in=-U(:,1)*lo(1)-V;
if any(~isfinite([sl;in])),return;end
% Increasing slopes, max intercept first for exact duplicate slopes.
[~,ord]=sortrows([sl,-in],[1,2]);so=sl(ord);ord=ord([true;diff(so)>0]);
% Upper hull on the entire real line (outside-box lines can remain).
h=zeros(numel(ord),1);start=zeros(numel(ord),1);n=0;
for jj=1:numel(ord)
 i=ord(jj);x=-inf;
 while n>0
  j=h(n);x=(in(j)-in(i))/(sl(i)-sl(j));
  if ~isfinite(x),return;end
  if x>start(n),break;end
  n=n-1;
 end
 if n==0,x=-inf;end;n=n+1;h(n)=i;start(n)=x;
end
h=h(1:n);start=start(1:n);finish=[start(2:end);inf];
% Keep lines active on [0,1]. Guard boundary roundoff by retaining ties.
h=h(start<=1+1e-10 & finish>=-1e-10);if isempty(h),return;end
candidate=setdiff((1:numel(ix)).',h,'stable');if isempty(candidate),return;end
% Interpolate neighboring retained slopes; at edges use nearest single row.
sh=sl(h);k=sum(sl(candidate)>=sh.',2);l=h(max(1,min(numel(h),k)));r=h(max(1,min(numel(h),k+1)));
t=zeros(size(candidate));nz=r~=l;t(nz)=(sl(candidate(nz))-sl(l(nz)))./(sl(r(nz))-sl(l(nz)));t=max(0,min(1,t));
% Actual scaled 3D row arithmetic, NOT the assumed common torque direction.
% d(z) = row_i(z) - [(1-t)row_l(z)+t row_r(z)].
% If min_box d(z)>0, kept rows imply row_i on the full box.
left=(1-t).*U(l,:);right=t.*U(r,:);bl=(1-t).*V(l);br=t.*V(r);
dA=U(candidate,:)-left-right;db=V(candidate)-bl-br;
mag=abs(V(candidate))+abs(bl)+abs(br)+sum((abs(U(candidate,:))+abs(left)+abs(right)).*max(abs(lo),abs(hi)).',2);
margin=db+sum(min(dA.*lo.',dA.*hi.'),2);guard=4096*eps(max(1,mag));
ok=isfinite(margin)&isfinite(guard)&margin>guard;
keep(ix(candidate(ok)))=false;if any(ok),minWitness=min(margin(ok)-guard(ok));end
end

function row=compare136(label,k,t,a,u,joint,c,opt)
% Independent timed full-row benchmark AFTER primary input decision.
% Neither its candidate nor its status can affect the applied control.
c.prune=false;[v,L,Q]=decide132(a,c,joint,opt);diffW=NaN;diffCost=NaN;lpFlag=NaN;lpMargin=NaN;lpResidual=NaN;
if ~u.ok||~v.ok
 [lpFlag,lpMargin,lpResidual]=margin136(a,L,Q);
end
if u.ok&&v.ok,diffW=max(abs((u.w-v.w)./a.S));diffCost=u.cost-v.cost;end
row={label,k,t,a.H,u.scope,u.ok,v.ok,u.status,v.status,u.flag,v.flag,u.rowsFull,u.rows,u.removed,u.pruneMs,u.ms,v.ms,u.solveMs,v.solveMs,u.res,v.res,diffW,diffCost,lpFlag,lpMargin,lpResidual};
end
function writepairs136(work,D,name)
writetable(tab126(D,{'CaseLabel','Index','Time','H','Scope','ReducedSuccess','FullSuccess','ReducedStatus','FullStatus','ReducedFlag','FullFlag','FullRows','ReducedRows','RemovedRows','PruneMs','ReducedDecisionMs','FullDecisionMs','ReducedSolveMs','FullSolveMs','ReducedResidual','FullResidual','ScaledInputDifference','CostDifference','DiagnosticLPFlag','DiagnosticLPMaxMargin','DiagnosticLPCandidateMargin'}),fullfile(work,name));
end

function [flag,margin,res]=margin136(a,L,Q)
% OFFLINE DIAGNOSTIC ONLY. No candidate from this LP is applied.
A=L.A;B=L.b;if ~isempty(Q),A=[A;Q.A];B=[B;Q.b];end
sc=max([abs(B),sum(abs(A).*max(abs([a.lo,a.hi]),[],2).',2),1e-12*ones(size(B))],[],2);A=(A.*a.S.')./sc;B=B./sc-1e-7;
flag=NaN;margin=NaN;res=NaN;
try
 opt=optimoptions('linprog','Display','none');[z,~,flag]=linprog([0;0;0;-1],[-A,ones(size(B))],B,[],[],[a.lo./a.S;-inf],[a.hi./a.S;inf],opt);
 if numel(z)==4&&all(isfinite(z)),margin=z(4);res=min(A*z(1:3)+B);end
catch
 % MATLAB version/diagnostic failure is explicitly NaN, not infeasibility.
end
end
function [state,rows]=failure136(branch,id,k,t,a,u,L,Q)
% Record exact state and full (unpruned) row coefficients at rolling stop.
[flag,margin,res]=margin136(a,L,Q);
state=[{branch,id,k,t,a.H,u.status,u.flag,u.rowsFull,u.rows,flag,margin,res,a.tz,a.P.m,a.P.mL,a.P.cableL},num2cell(a.y.'),num2cell(a.wn.'),num2cell(a.lo.'),num2cell(a.hi.'),num2cell(a.S.'),num2cell(a.W.')];
A=L.A;B=L.b;nc=numel(B);if ~isempty(Q),A=[A;Q.A];B=[B;Q.b];end
sc=max([abs(B),sum(abs(A).*max(abs([a.lo,a.hi]),[],2).',2),1e-12*ones(size(B))],[],2);
rows=cell(numel(B),11);for i=1:numel(B),typ='CABLE';if i>nc,typ='BODY';end;rows(i,:)={branch,id,k,t,i,typ,A(i,1),A(i,2),A(i,3),B(i),sc(i)};end
end
function writefails136(work,D,R)
n=[{'Branch','CaseID','Step','Time','H','Status','SolverFlag','FullRows','ReducedRows','DiagnosticLPFlag','DiagnosticLPMaxMargin','DiagnosticLPCandidateMargin','TauZ','Mass','LoadMass','CableLength'},arrayfun(@(i)sprintf('Y%d',i),1:21,'UniformOutput',false),{'NomNu','NomX','NomY','LoNu','LoX','LoY','HiNu','HiX','HiY','ScaleNu','ScaleX','ScaleY','WeightNu','WeightX','WeightY'}];
writetable(tab126(D,n),fullfile(work,'ROLL_FAILURE_STATE.csv'));writetable(tab126(R,{'Branch','CaseID','Step','Time','RowID','ConstraintType','ANu','AX','AY','B','Scale'}),fullfile(work,'ROLL_FAILURE_ROWS.csv'));
end
function testprune136()
% Row 3 is implied by a strict convex combination of rows 1/2.
% Row 4 is a separate noncable constraint and must never be pruned.
A=[0,1,0;-2,1,0;-1,1,0;0,0,1];b=[0;1;.6;0];lo=[0;-2;-1];hi=[1;2;1];
[k,m]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(isequal(k,[true;true;false;true])&&m>0,'REV140:PruningSelfTest');
% Break common torque direction: proposed deletion must now fail witness.
A(3,3)=1;[k,~]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(k(3)&&k(4),'REV140:PruningMutation');
end

function [z,flag]=center137(A,b,lo,hi,z0,W,anchor,opt)
% z=anchor+D.*x, anchor is the physical box projection. Bijective on box,
% including fixed coordinates via D=1 and xlo=xhi=0. Original objective
% is exactly reproduced up to an additive constant and positive scale.
D=max(anchor-lo,hi-anchor);D(D==0)=1;
xl=(lo-anchor)./D;xh=(hi-anchor)./D;
C=A.*D.';d=b+A*anchor;
rs=max([sum(abs(C),2),abs(d),realmin*ones(size(d))],[],2);
C=C./rs;d=d./rs;
q=W.*D.^2;f=W.*D.*(anchor-z0);os=max([q;abs(f);realmin]);
[x,~,flag]=quadprog(diag(q/os),f/os,-C,d,[],[],xl,xh,[],opt);
if numel(x)~=numel(anchor)||any(~isfinite(x)),z=nan(size(anchor));else,z=anchor+D.*x;end
end
function testcenter137()
% Analytic solution of a weighted projection with an active constraint.
% Min (z1-8)^2 + 4*(z2-1)^2, z1+z2<=4, z1 in [0,10], z2 in [-2,2].
% Exact face solution: (8+1-4)/(1+1/4)=4 -> z=[4;0].
opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);
[z,flag]=center137([-1,-1],4,[0;-2],[10;2],[8;1],[1;4],[8;1],opt);
assert(flag>0&&norm(z-[4;0],inf)<1e-6,'REV140:CenterSelfTest');
end
function r=reservelb137(L,a,w)
r=L.reserveP+L.reserveA*w-L.reserveNu*abs(w(1))-L.reserveRate*abs(a.y(21)+a.H*w(1));
end
function r=reserveval137(a,c)
y=a.y;P=a.P;q=y(14:16);ol=y(17:19);R=rot119(y(1:4));f=y(20)*R(:,3);fd=y(21)*R(:,3)+y(20)*R*cross(y(5:7),[0;0;1]);v=cross(ol,q);l1=-cross(q,f)/(P.m*P.cableL);ac=cross(l1,q)+cross(ol,v);
kf=2*c.cL/(P.m*P.cableL);E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=dot(v,kf*f-[0;0;1]);E2=dot(ac,kf*f-[0;0;1])+kf*dot(v,fd);r=E1+c.lambda*E+c.reserve*(E2+c.lambda*E1);
end
function replay139(work,P,c,opt)
% Offline replay of ALL 34 REV138 stops, reconstructed from saved decimal CSV.
% Compare margins of the new full condition and the new Psi-only diagnostic.
% The latter is NEVER applied to input selection; not a fallback.
M=[
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.97510636234594605 0 0.22173764252480099 0 0 -1.0102274587634701 0 -0.96229665960740995 0 1.7420759654353599 -2.8473324794794301 0 0.0026241515470467 0.79177802461732705 0 -0.61080893881236198 0 0.0078646440331263997 0 10.84862 15.0810780101326 -1519.7245365216199 0 -0.30188476845784001 -18262.656680607899 -1 -1 13737.343319391999 1 1 100 1 1 1 1 1 -0.023675748417745699;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.98298583879311496 0 0.18368135651773701 0 0 -2.0238440462357801 0 -1.1325717012089001 0 1.7520660929113201 -3.03868679959775 0 -0.33020737339737699 0.79391789435166304 0 -0.60802498059555299 0 0.27944611431698702 0 6.0552781855314004 -375.63638776471203 28888.442976368398 0 -0.048683355314571401 12849.7381690325 -1 -1 44849.738169032396 1 1 100 1 1 1 1 1 -0.25900401087649899;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99998630217150497 0 0.0052340681462641004 0 0 0.83745472717616398 0 -0.0134892462295106 0 0.98169123990138496 -0.36598144121793202 0 -0.485545315086999 0.82905812921892996 0 -0.55916242575481501 0 -0.038247087674834701 0 10.3346174502783 19.994357822279699 -1177.03170267323 0 -0.140273638123703 -17735.049389782002 -1 -1 14264.9506102179 1 1 100 1 1 1 1 1 -0.13998023020789199;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99998031731277404 0 -0.0062741522968128996 0 0 -0.48371773501647802 0 -0.0059726890293857002 0 0.991867225712325 -0.23956320392007699 0 -0.325741914402007 0.82756177880149995 0 -0.56137465410089404 0 -0.174679124373012 0 9.4666539887499006 49.442719099991599 -2171.30067732716 0 -0.225857121734579 -18113.209527999301 -1 -1 13886.790472000601 1 1 100 1 1 1 1 1 -3.5918606150067298e-05;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084225173403 0 0.020934838581002299 0 0 1.6749094479354201 0 -0.0065855891881497 0 0.99223329153378803 -0.26051935793938202 0 -0.31474864368453198 0.83773441865835796 0 -0.54607787337992597 0 -0.53498052432389098 0 10.1287292578708 86.379060110239905 -11006.674434005799 0 -0.29310731796687001 -21388.710419207699 -1 -1 10611.2895807923 1 1 100 1 1 1 1 1 -0.20973063999920599;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084225173403 0 0.020934838581008398 0 0 1.6749094479364 0 -0.0065855891881497 0 0.99223329153378803 -0.26051935793937803 0 -0.31474864368453498 0.83773441865835796 0 -0.54607787337992597 0 -0.53498052432389498 0 10.128729257870001 86.379060110174294 -7230.9184192024604 0 -0.29310731796703399 -21388.710419202402 -1 -1 10611.2895807975 1 1 100 1 1 1 1 1 -0.209730639999201;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084225173303 0 0.020934838581081801 0 0 1.6749094479481399 0 -0.0065855891881494997 0 0.99223329153378803 -0.26051935793934 0 -0.31474864368455902 0.83773441865835796 0 -0.54607787337992597 0 -0.53498052432392396 0 10.128729257862901 86.379060109602804 -7244.8488192575496 0 -0.29310731796900102 -21388.710419156701 -1 -1 10611.2895808432 1 1 100 1 1 1 1 1 -0.20973063999931599;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084225173103 0 0.0209348385811449 0 0 1.67490944795825 0 -0.0065855891881493999 0 0.99223329153378703 -0.26051935793932302 0 -0.31474864368457001 0.83773441865835796 0 -0.54607787337992597 0 -0.53498052432392995 0 10.128729257860799 86.379060109439493 -5350.00561180777 0 -0.293107317970693 -21388.710419143699 -1 -1 10611.289580856301 1 1 100 1 1 1 1 1 -0.20973063999969599;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084224920905 0 0.020934838701609702 0 0 1.6749094543704901 0 -0.0065855891844112998 0 0.99223329153126905 -0.26051935775446 0 -0.31474864380860501 0.837734418660249 0 -0.54607787337702596 0 -0.53498052447969702 0 10.128729265983999 86.3790625782175 -11006.6746574061 0 -0.60271415040535503 -21388.710580267401 -1 -1 10611.2894197326 1 1 100 1 1 1 1 1 -0.20973064196671401;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084224920805 0 0.020934838701661001 0 0 1.67490945437869 0 -0.0065855891844111003 0 0.99223329153126905 -0.26051935775443302 0 -0.314748643808622 0.837734418660249 0 -0.54607787337702596 0 -0.534980524479719 0 10.1287292659788 86.379062577805499 -7230.91858023444 0 -0.60271415040672605 -21388.710580234401 -1 -1 10611.2894197655 1 1 100 1 1 1 1 1 -0.20973064196678601;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084224921104 0 0.020934838701520402 0 0 1.67490945435619 0 -0.0065855891844114004 0 0.99223329153126905 -0.26051935775447499 0 -0.31474864380859402 0.837734418660249 0 -0.54607787337702596 0 -0.53498052447969802 0 10.128729265984999 86.379062578298502 -7244.8490427440001 0 -0.60271415040296505 -21388.710580273899 -1 -1 10611.289419726099 1 1 100 1 1 1 1 1 -0.20973064196605401;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99978084224920605 0 0.020934838701733599 0 0 1.67490945439032 0 -0.0065855891844105998 0 0.99223329153126905 -0.26051935775434498 0 -0.31474864380868001 0.837734418660249 0 -0.54607787337702496 0 -0.53498052447980604 0 10.1287292659591 86.379062576231405 -5350.0057727726098 0 -0.60271415040867005 -21388.710580108502 -1 -1 10611.2894198915 1 1 100 1 1 1 1 1 -0.20973064196605201;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99957767859365099 0 -0.029059670633490301 0 0 -1.9349860606725 0 -0.0125819760523903 0 0.98031223401272305 -0.33118114729890002 0 -0.52673993191920498 0.84071175975379597 0 -0.54148290555813094 0 0.350519203734733 0 5.4753795410060997 -280.62607767363801 38422.1644466711 0 0.032902926268338198 8076.9573948084999 -1 -1 40076.957394808502 1 1 100 1 1 1 1 1 -0.207870761340297;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99957767884111404 0 -0.029059662121424301 0 0 -1.9349856064945801 0 -0.0125819763095819 0 0.98031223417737201 -0.33118119192470102 0 -0.526739903290803 0.84071175959141597 0 -0.54148290581024405 0 0.35051925054370398 0 5.4753898609511902 -280.62525072857602 24823.537648192501 0 0.032902843656435997 8076.8912661926797 -1 -1 40076.891266192601 1 1 100 1 1 1 1 1 -0.207868868257577;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.999992839265612 0 0.0037843648740193002 0 0 0.60549982511826295 0 -0.0013951470940024001 0 0.99780239482952404 -0.110995529385173 0 -0.176321605413057 0.85073404003648401 0 -0.525596416581394 0 -0.141740614836527 0 8.8486201499616399 1.19969311869568e-05 -0.0014396317301498 0 -0.101421209867745 -14157.792959754501 -1 -1 17842.207040245499 1 1 100 1 1 1 1 1 -0.0871393758763572;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.999992839265612 0 0.0037843648740193002 0 0 0.60549982511826295 0 -0.0013951470940024001 0 0.99780239482952404 -0.110995529385173 0 -0.176321605413057 0.85073404003648401 0 -0.525596416581394 0 -0.141740614836527 0 8.8486201499616399 1.19969311869568e-05 -0.00095975448881399996 0 -0.101421209867745 -14157.792959754501 -1 -1 17842.207040245499 1 1 100 1 1 1 1 1 -0.0871393758763572;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.999992839265612 0 0.0037843648740193002 0 0 0.60549982511826295 0 -0.0013951470940024001 0 0.99780239482952404 -0.110995529385173 0 -0.176321605413057 0.85073404003648401 0 -0.525596416581394 0 -0.141740614836527 0 8.8486201499616399 1.19969311869568e-05 1977.7073243679299 0 -0.101421209867745 -14157.792959754501 -1 -1 17842.207040245499 1 1 100 1 1 1 1 1 -0.0871393758763572;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.999992839265612 0 0.0037843648740193002 0 0 0.60549982511826295 0 -0.0013951470940024001 0 0.99780239482952404 -0.110995529385173 0 -0.176321605413057 0.85073404003648401 0 -0.525596416581394 0 -0.141740614836527 0 8.8486201499616399 1.19969311869568e-05 988.85342224534304 0 -0.101421209867745 -14157.792959754501 -1 -1 17842.207040245499 1 1 100 1 1 1 1 1 -0.0871393758763572;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99999283926441596 0 0.0037843651900912999 0 0 0.60549987569013697 0 -0.0013951470937127999 0 0.99780239482934396 -0.110995529338797 0 -0.176321605441775 0.85073404003646502 0 -0.52559641658142497 0 -0.14174061483065101 0 8.8486201477933495 1.1823468232817601e-05 -0.0014188161871605 0 -0.41180970294765401 -14157.7929458774 -1 -1 17842.2070541225 1 1 100 1 1 1 1 1 -0.087139381816341802;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99999283926441596 0 0.0037843651900912999 0 0 0.60549987569013697 0 -0.0013951470937127999 0 0.99780239482934396 -0.110995529338797 0 -0.176321605441775 0.85073404003646502 0 -0.52559641658142497 0 -0.14174061483065101 0 8.8486201477933495 1.1823468232817601e-05 -0.00094587745823659995 0 -0.41180970294765401 -14157.7929458774 -1 -1 17842.2070541225 1 1 100 1 1 1 1 1 -0.087139381816341802;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99999283926441596 0 0.0037843651900912999 0 0 0.60549987569013697 0 -0.0013951470937127999 0 0.99780239482934396 -0.110995529338797 0 -0.176321605441775 0.85073404003646502 0 -0.52559641658142497 0 -0.14174061483065101 0 8.8486201477933495 1.1823468232817601e-05 1977.7073451834799 0 -0.41180970294765401 -14157.7929458774 -1 -1 17842.2070541225 1 1 100 1 1 1 1 1 -0.087139381816341802;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99999283926441596 0 0.0037843651900912999 0 0 0.60549987569013697 0 -0.0013951470937127999 0 0.99780239482934396 -0.110995529338797 0 -0.176321605441775 0.85073404003646502 0 -0.52559641658142497 0 -0.14174061483065101 0 8.8486201477933495 1.1823468232817601e-05 988.85343612237295 0 -0.41180970294765401 -14157.7929458774 -1 -1 17842.2070541225 1 1 100 1 1 1 1 1 -0.087139381816341802;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0.31055602284054601 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0.31055602284054601 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0.31055602284054601 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 0 0 1 0 0 0 0.84804809615642596 0 -0.52991926423320501 0 -0.50101954374935898 0 8.8486200000000004 0 0 0 -0.31055602284054601 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1 -0.28077261495182598;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99999741290682798 0 0.002274682318763 0 0 0.49794223976029101 0 -0.015438266748171701 0 0.97802624336916999 -0.39125771214050897 0 -0.54822018875853595 0.86014961994055195 0 -0.51004179369550096 0 -0.066103141871209095 0 10.8402999659332 158.21893536302599 -87529.503339546194 0 -0.082400377144162304 -481077.67924623599 -1 -1 318922.32075376302 1 1 100 1 1 1 1 1 -0.31046528699335102;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.015364222214575 0 0.97798094408243297 -0.38922414049951898 0 -0.54946162708563595 0.86019456619881995 0 -0.50996598737761301 0 -0.068891534217669401 0 10.4281502371507 15.401500639663601 -255.425637767252 0 -0 -421746.45967792801 -1 -1 378253.540322071 1 1 100 1 1 1 1 1 -0.036911877341604303;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99995637403318205 0 -0.0093407724740360003 0 0 -0.0952297394714747 0 -0.015563860513277201 0 0.97810165976789998 -0.39686169200993998 0 -0.54487573717311699 0.86017680233409599 0 -0.50999594971557405 0 -0.068988871843579103 0 10.466653988749901 20.538321397906401 -2565.57957883172 0 -0.284427412228204 -424827.65596936701 -1 -1 375172.344030632 1 1 100 1 1 1 1 1 -0.026168247268688501;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99989436466994397 0 -0.014534768704323299 0 0 -0.67110687810403102 0 -0.015495671395173501 0 0.97805983329602897 -0.39581992600712501 0 -0.545528864791478 0.86022262793260496 0 -0.50991865075982801 0 -0.071650436687626703 0 10.4281502371507 15.401500639663601 -255.425637767322 0 -0.18624728924397899 -421746.45967792801 -1 -1 378253.540322071 1 1 100 1 1 1 1 1 -0.020811976084018899;];
branches={'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING'};ids=[6 6 21 22 23 23 23 23 24 24 24 24 26 26 27 27 27 27 28 28 28 28 29 29 29 29 30 30 30 30 59 59 60 60];steps=[27 29 4 3 3 3 3 3 3 3 3 3 4 4 2 2 2 2 2 2 2 2 1 1 1 1 1 1 1 1 17 17 17 17];D={};
for i=1:size(M,1)
 r=M(i,:);p=P;p.m=r(3);p.mL=r(4);p.cableL=r(5);a=struct('H',r(1),'tz',r(2),'P',p,'y',r(6:26).','wn',r(27:29).','lo',r(30:32).','hi',r(33:35).','S',r(36:38).','W',r(39:41).','o',struct('bodyDeg',40,'cableDeg',60));
 [u,L,Q]=decide132(a,c,true,opt);[lf,lm,lr]=margin136(a,L,Q);
 Lp=L;Lp.A=L.A(L.psiMask,:);Lp.b=L.b(L.psiMask);[pf,pm,pr]=margin136(a,Lp,Q);
 D(end+1,:)={branches{i},ids(i),steps(i),a.H,r(42),u.ok,u.status,u.flag,u.calls,u.ms,u.solveMs,u.rows,u.res,u.clipMax,lf,lm,lr,pf,pm,pr,u.candidate(1),u.candidate(2),u.candidate(3),L.reserve0,reservelb137(L,a,u.w),L.Cn,L.Dmax,L.D1max};
end
writetable(tab126(D,{'Branch','CaseID','Step','H','REV138LPMargin','Success','Status','SolverFlag','QPCalls','DecisionMs','SolveMs','Rows','Residual','Clip','LPFlag','LPMargin','LPResidual','PsiOnlyLPFlag','PsiOnlyLPMargin','PsiOnlyLPResidual','CandidateNu','CandidateX','CandidateY','Reserve0','TerminalReserveLB','SignedNuCoeff','AlignmentMax','AlignmentRateMax'}),fullfile(work,'FAILURE_REPLAY.csv'));
end

function writelog139(work,D)
n=[{'Flight','Index','Time','H','Scope','Status','TauZ','Mass','LoadMass','CableLength'},arrayfun(@(i)sprintf('Y%d',i),1:21,'UniformOutput',false),{'NomNu','NomX','NomY','LoNu','LoX','LoY','HiNu','HiX','HiY','ScaleNu','ScaleX','ScaleY','WeightNu','WeightX','WeightY'}];
writetable(tab126(D,n),fullfile(work,'LOG_INTERVENTION_STATE.csv'));
end

function readiness139(work)
% Test gates only. A pass is not a certificate of recursive feasibility.
T=readtable(fullfile(work,'DETAIL.csv'),'TextType','char');U=readtable(fullfile(work,'DENSE.csv'),'TextType','char');S=readtable(fullfile(work,'ROLL_SUMMARY.csv'),'TextType','char');R=readtable(fullfile(work,'ROLL_DETAIL.csv'),'TextType','char');
logmask=ismember(T.Flight,{'HORIZONTAL25','ASCENT25','HORIZONTAL5'});a=strcmp(T.Scope,'ANGLES');logmask=logmask&a;
accepted=strcmp(U.Evaluation,'ACCEPTED');controlled=startsWith(S.Branch,'ANGLES');critical=controlled&ismember(S.CaseID,[6,36]);
viol=U.CableBoundViolation|U.BodyBoundViolation|U.CableViolation|U.BodyViolation|U.PsiBoundViolation|U.PsiViolation|U.TerminalReserveViolation|U.TerminalReserveBoundViolation;
D={};D(end+1,:)={'LOG_SUCCESS',nnz(logmask&T.Success==1),nnz(logmask),nnz(logmask)==26614&&all(T.Success(logmask)==1)};
D(end+1,:)={'LOG_NO_ANGLE_QP',nnz(logmask&T.QPCalls==0),nnz(logmask),nnz(logmask)==26614&&all(T.QPCalls(logmask)==0)};
D(end+1,:)={'CRITICAL_COMPLETED',nnz(critical&strcmp(S.Termination,'HORIZON')),nnz(critical),nnz(critical)==8&&all(strcmp(S.Termination(critical),'HORIZON'))};
D(end+1,:)={'ACCEPTED_DENSE_CERTIFICATE',nnz(accepted&~viol),nnz(accepted),any(accepted)&&~any(accepted&viol)};
% Initial-slack synthetic states are outside the taut model, not evidence
% that an accepted input caused slack. Match by unique replay keys.
tkey=string(T.Flight)+"|"+string(T.Index)+"|"+string(T.Scope);
ukey=string(U.Flight)+"|"+string(U.Index)+"|"+string(U.Scope);
[matched,loc]=ismember(ukey,tkey);assert(all(matched),'REV140:DenseKeyMismatch');
taut0=T.Tension0(loc)>0;valid=accepted&taut0;
D(end+1,:)={'ACCEPTED_DENSE_TAUT_IF_INITIAL_TAUT',nnz(valid&U.MinTension>0),nnz(valid),any(valid)&&all(U.MinTension(valid)>0)};
D(end+1,:)={'ACCEPTED_INITIAL_TAUT_COUNT',nnz(valid),nnz(accepted),any(accepted)&&all(taut0(accepted))};
D(end+1,:)={'ROLL_COMPLETED',nnz(controlled&strcmp(S.Termination,'HORIZON')),nnz(controlled),nnz(controlled)==240&&all(strcmp(S.Termination(controlled),'HORIZON'))};
for H=[.025,.005]
 m=startsWith(R.Branch,'ANGLES')&R.Applied==1&strcmp(R.InputKind,'ANGLE_QP')&R.H==H;
 x=R.DecisionMs(m)+R.KernelMs(m);p=NaN;if ~isempty(x),p=quant131(x,.95);end
 D(end+1,:)={sprintf('QP_PLUS_KERNEL_P95_MS_H%g',H),p,3,isfinite(p)&&p<=3};
end
writetable(tab126(D,{'Criterion','Observed','TargetOrCount','Pass'}),fullfile(work,'READINESS.csv'));
end
