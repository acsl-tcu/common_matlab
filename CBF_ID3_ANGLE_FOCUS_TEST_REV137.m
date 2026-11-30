function report=CBF_ID3_ANGLE_FOCUS_TEST_REV137(horizontal,ascent,fastflight)
% Independent cable / fixed body angle audit. No obstacle or ground evaluation.
% REV137: terminal braking reserve and affine box-centered QP; fixed body131.
% Simultaneous affine cable rows (absolute nu and terminal rate), no retry/fallback.
root=fileparts(mfilename('fullpath')); work=tempname;mkdir(work);cl=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
output=fullfile(root,'CBF_ID3_ANGLE_FOCUS_REV137_RESULTS.zip');
if nargin<1||isempty(horizontal),horizontal='fa_Log(27-Nov-2026_16_39_41).mat';end
if nargin<2||isempty(ascent),ascent='fea_Log(27-Nov-2026_16_46_23).mat';end
if nargin<3||isempty(fastflight),fastflight='fajio_Log(27-Nov-2026_18_24_25).mat';end
D={};A={};E={};R={}; roll={};rs={}; pairs={}; completed=0; wall=tic;
try
 P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2,'dstx',0,'dsty',0);
 c=cfg124();c.lambda=8;c.prune=true;c.reserve=.1;c.centered=true;opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);
 % Preflight all schemas and exact same model/bounds on benign state.
 testprune136();testcenter137();
 a=synthetic132(P,.025,0,0,0,8.84862,0,0);[u,L,Q]=decide132(a,c,true,opt);assert(u.ok&&u.calls==0,'REV132:Hover');
 pre=fullfile(work,'schema_preflight');mkdir(pre);save132(pre,record132('PREFLIGHT',0,0,a,u,L,Q,c),dense132('PREFLIGHT',0,0,a,u,L,Q,c),E,R);rmdir(pre,'s');
 replay137(work,P,c,opt);save132(work,D,A,E,R); labels={'HORIZONTAL25','ASCENT25','HORIZONTAL5'};paths={horizontal,ascent,fastflight};
 for f=1:3
  path=findlog126(paths{f},root,labels{f});fprintf('[REV137] %s: %s\n',labels{f},path);x=load(path,'log');data=x.log.Data;clear x;ag=data.agent(1); rr=ag.controller.result; n=numel(rr);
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
     if u.ok&&(u.calls>0||mod(k,250)==0),A(end+1,:)=dense132(labels{f},k,t,a,u,L,Q,c);end
     if u.ok&&u.calls>0,A(end+1,:)=densebranch133(labels{f},k,t,a,u,L,Q,c,u.box,'BOX_PAIRED');end %#ok<AGROW>
    end
   catch ME,E(end+1,:)={labels{f},k,t,ME.identifier,ME.message};end %#ok<AGROW>
   if mod(k,2000)==0,fprintf('[REV137] %s %d/%d\n',labels{f},k,n);end
  end
  completed=completed+1;save132(work,D,A,E,R);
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
 summary132(work,D);fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV137 completed logs %d/3; records %d; dense %d; errors %d; rolling branches %d/480; rolling records %d; wall %.6g s\n',completed,size(D,1),size(A,1),size(E,1),size(rs,1),size(roll,1),toc(wall));fclose(fid);
catch ME
 fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV137 PARTIAL/FATAL %s\n%s\n',ME.identifier,getReport(ME,'extended','hyperlinks','off'));fclose(fid);save(fullfile(work,'CHECKPOINT.mat'),'D','A','E','R','roll','rs','completed','-v7.3');
end
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['REV137: same E and Psi=Edot+8E, unchanged body131, exact physical box. Additional fixed terminal reserve Psi(H)+0.1*PsiDot(H)>=0 via differentiated integral Taylor lower bounds, not recursive feasibility. Both sign expansions in same QP. No reserve initial-set gate. Box-centered affine QP coordinates and objective scaling preserve original minimizer in real arithmetic. FAILURE_REPLAY compares old/new solver on old saved rows independently, plus new reserve on same state; none affects the primary decision.  E4 bound M0+Mr*abs(Tdot(s))+Mnu*abs(nu); convex chord abs(Tdot(s)) <= (1-s/H)*abs(Tdot0)+(s/H)*abs(Tdot0+H*nu). Taylor integral remainders produce degree-5 lower Psi polynomial; four fixed Bernstein subintervals, both absolute values expanded simultaneously in one 3-variable QP (at most 84 cable rows + body). No retry, fallback or restricted input domain. Sign rows removed only when exact box sign is known. Per-row box maxima are necessary only. For actual QP calls, propose an upper hull of cable affine lines in scaled nu and discard a row only if a convex combination of retained rows implies it over the entire physical 3D box with positive numerical guard. Original padded rows are preserved for final independent verification. No pruning on exact box-projection path.\n',...
 'Finite solver candidate is clipped to exact physical box and ALL original rows independently rechecked with positive normalized raw margin. Scaled clipping >1e-8 rejects the candidate as a numerical failure. Solve margin 1e-7, final margin 5e-8. This is not formal floating-point interval rounding. Taut model, unit q, frozen parameters, exact arithmetic required; no recursive feasibility guarantee.\n',...
 'Logged nominal and objective unchanged. Rolling: same 60 initial cases, constant and sinusoidally varying thrust reference (hover+2*sin(2*pi*2*t) N), each paired original or rho=.25 damped nominal, box baseline or angles (480 branches). No switching/fallback. Both stop on sampled slack/angle violation; ANGLES stops before uncertified input.\n',...
 'DecisionMs excludes snapshot, physical box, ODE and diagnostics; cable and body build separate; KernelMs separate; PruneMs separately measured. QP_COMPARE files are offline paired full-row benchmark only, never used for decision or fallback. Diagnostic LP maximizes normalized full-row margin for failed QP comparisons and rolling stops, outside timing; numerical diagnostic, not proof. ROLL_FAILURE_STATE/ROWS save exact stop snapshots. Witness arithmetic uses guard, not directed rounding. No obstacle/ground/HLC. No motor-identified bounds.\n']);fclose(fid);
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
tt=tic;[L,e]=cable137(a,c);u.cableMs=1000*toc(tt);Q=[];b=inf;if joint,tt=tic;[Q,b]=body131(a,c);u.bodyMs=1000*toc(tt);end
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
r={label,k,t,a.H,u.scope,acosd(max(-1,min(1,hL+cosd(60)))),acosd(max(-1,min(1,hQ+cosd(40)))),norm(cross(a.y(17:19),a.y(14:16))),a.y(20),a.y(21),a.lo(1),a.hi(1),ten,e,b,L.E1,L.E2,L.M4,logical(u.initial),logical(u.ok),u.kind,u.status,u.calls,u.flag,u.ms,u.cableMs,u.bodyMs,u.solveMs,u.checkMs,u.boxCable,u.boxBody,m,u.raw,u.res,lb,bl,u.cost,a.wn(1),a.wn(2),a.wn(3),u.box(1),u.box(2),u.box(3),u.candidate(1),u.candidate(2),u.candidate(3),u.w(1),u.w(2),u.w(3),e<=1e-12&&e>=-1e-12&&L.E1<0,L.psi0,L.E2+c.lambda*L.E1,u.psiLB,u.aggregateMs,u.rows,.5*a.H^2*(u.w(1)-u.box(1)),a.H*(u.w(1)-u.box(1)),L.M0,L.Mnu,L.M0+L.Mr*max(abs(a.y(21)),abs(a.y(21)+a.H*u.w(1)))+L.Mnu*abs(u.w(1)),L.Mr,u.clipMax,u.rowsFull,u.removed,u.pruneMs,u.minWitness,L.reserve0,reservelb137(L,a,u.w)};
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
files={'DETAIL.csv','DENSE.csv','ERRORS.csv','REPLAY.csv'};data={D,A,E,R};names={{'Flight','Index','Time','H','Scope','CableDeg','BodyDeg','CableSpeed','T0','Tdot0','NuLo','NuHi','Tension0','CableE','BodyB','Edot','Eddot','M4','InitialOK','Success','InputKind','Status','QPCalls','SolverFlag','DecisionMs','CableBuildMs','BodyBuildMs','SolveMs','CheckMs','BoxCableResidual','BoxBodyResidual','CableMinRowBoxMax','MinRaw','MinNormalized','CableLB','BodyLB','Cost','NomNu','NomX','NomY','BoxNu','BoxX','BoxY','CandidateNu','CandidateX','CandidateY','Nu','TauX','TauY','NearBoundaryOutward','Psi0','PsiDot0','PsiLB','AggregateMs','QPConstraintRows','DeltaTEnd','DeltaRateEnd','M4Constant','M4PerAbsNu','M4Selected','M4PerAbsRate','ScaledBoxClipMax','FullConstraintRows','RemovedRows','PruneMs','MinWitnessMargin','Reserve0','TerminalReserveLB'}, {'Flight','Index','Time','H','Scope','Evaluation','MinE','MinB','MinCableH','MinBodyH','MinTension','MinT','MaxT','EndE','MinCableTaylorGap','MinBodyTaylorGap','CableBoundViolation','BodyBoundViolation','CableViolation','BodyViolation','MinPsi','EndPsi','MinPsiTaylorGap','PsiBoundViolation','PsiViolation','TerminalReserve','TerminalReserveLB','TerminalReserveGap','TerminalReserveViolation','TerminalReserveBoundViolation'}, {'Flight','Index','Time','Identifier','Message'}, {'Flight','Index','Time','H','SetupMs','ReplayError'}};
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

function [L,E]=cable137(a,c)
% E=h-cL||qdot||^2. Exact original derivatives to third order.
% Uniform fourth derivative bound using full physical actuator box, no local radius.
y=a.y;P=a.P;H=a.H;q=y(14:16);ol=y(17:19);om=y(5:7);R=rot119(y(1:4));ez=[0;0;1];J=P.J;mL=P.m*P.cableL;T=y(20);Td=y(21);b=R(:,3);
f=T*b;bd=R*cross(om,ez);fd=Td*b+T*bd;
od=([0;0;a.tz]-cross(om,J.*om))./J;bdd=R*(cross(om,cross(om,ez))+cross(od,ez));fdd=2*Td*bd+T*bdd;fA=[b,-T*R(:,2)/J(1),T*R(:,1)/J(2)];
v=cross(ol,q);l1=-cross(q,f)/mL;ac=cross(l1,q)+cross(ol,v);l2=-(cross(v,f)+cross(q,fd))/mL;j=cross(l2,q)+2*cross(l1,v)+cross(ol,ac);l3=-(cross(ac,f)+2*cross(v,fd)+cross(q,fdd))/mL;snap=cross(l3,q)+3*cross(l2,v)+3*cross(l1,ac)+cross(ol,j);snapA=-(eye(3)-q*q.')*fA/mL;
E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=-v(3)-2*c.cL*dot(v,ac);E2=-ac(3)-2*c.cL*(dot(ac,ac)+dot(v,j));E3=-j(3)-2*c.cL*(3*dot(ac,j)+dot(v,snap));EA=-2*c.cL*v.'*snapA;
[O,Od,Odd]=bodybounds131(a);[tl,th,dl,dh]=thrusttube122(T,Td,H,a.lo(1),a.hi(1));F0=max(abs([tl,th]));TdM=max(abs([dl,dh]));Nu=max(abs([a.lo(1),a.hi(1)]));
b1=O;b2=O^2+Od;b3=O^3+3*O*Od+Odd;F1=TdM+F0*b1;
% F2 and F3 are affine upper bounds in abs(nu), not the maximum nu.
F2c=2*TdM*b1+F0*b2;F3c=3*TdM*b2+F0*b3;
L1=F0/mL;L0=norm(ol)+H*L1;L1=min(L1,(norm(cross(q,f))+H*(L0*F0+F1))/mL);L0=min(L0,norm(ol)+H*L1);
Q1=L0;Q2=L1+L0*Q1;L2=(Q1*F0+F1)/mL;Q3=L2+2*L1*Q1+L0*Q2;
% Refine derivative norm bounds using exact initial derivatives and the
% global bounds, in a fixed acyclic sequence (not adaptive search).
Q4g=(Q2*F0+2*Q1*F1+F2c+Nu)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
Q3=min(Q3,norm(j)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
L2=(Q1*F0+F1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Keep the full-box Q1,Q2,Q3,L0,L1 and G bounds for products, but
% retain the exact candidate-specific rate in every force derivative.
% For r=|Tdot(s)|, n=|nu|: F1<=F0*b1+r,
% F2<=F0*b2+2*b1*r+n, F3<=F0*b3+3*b2*r+3*b1*n.
% L2<= (Q1*F0+F0*b1+r)/mL, hence Q4 affine in (r,n).
F1c=F0*b1;F2c0=F0*b2;F3c0=F0*b3;L2c=(Q1*F0+F1c)/mL;
Q4c=(Q2*F0+2*Q1*F1c+F2c0)/mL+3*L2c*Q1+3*L1*Q2+L0*Q3;
kf=2*c.cL/mL;G=min(1+kf*F0,norm(kf*f-ez)+kf*(max(abs([tl-T,th-T]))+F0*H*O));
M0=G*Q4c+kf*(3*Q3*F1c+3*Q2*F2c0+Q1*F3c0);
Mr=G*(5*Q1+2*b1)/mL+kf*(3*Q3+6*Q2*b1+3*Q1*b2);
Mnu=G/mL+kf*(3*Q2+3*Q1*b1);
M0=M0+128*eps(max(1,M0));Mr=Mr+128*eps(max(1,Mr));Mnu=Mnu+128*eps(max(1,Mnu));M4=M0+Mr*TdM+Mnu*Nu;
% Exact |Tdot(s)| convex chord. Integrate its affine-in-time bound in
% the Taylor integral remainder for E and Eprime separately.
% E lower: cubic Taylor minus (M0+Mr*r0+Mnu*n)*s^4/24
%          minus Mr*(r1-r0)*s^5/(120*H).
r0=abs(Td);pe=[E;H*E1;H^2/2*E2;H^3/6*E3;-H^4/24*(M0+Mr*r0);H^4/120*Mr*r0];
ge=[0;0;0;H^3/6;0;0];re=[0;0;0;0;H^4/24*Mnu;0];rt=[0;0;0;0;0;H^4/120*Mr];
p=c.lambda*pe+[pe(2:6).*(1:5)'/H;0];g=c.lambda*ge+[ge(2:6).*(1:5)'/H;0];pr=c.lambda*re+[re(2:6).*(1:5)'/H;0];prate=c.lambda*rt+[rt(2:6).*(1:5)'/H;0];
pa=g*EA;psi0=E1+c.lambda*E;
% Degree-five Bernstein on four fixed subintervals, omitting duplicate
% endpoints. Nonnegative coefficients of remainder absolute-value terms.
persistent C;if isempty(C),C=zeros(24,6);for j=0:3,for i=0:5,for m=0:5
 for k=0:min(i,m),C(6*j+i+1,m+1)=C(6*j+i+1,m+1)+nchoosek(m,k)*(j/4)^(m-k)*(1/4)^k*nchoosek(i,k)/nchoosek(5,k);end
end,end,end;C=C([2:6,8:12,14:18,20:24],:);end
bb0=C*p;gamma=C*g;rr=C*pr;rrt=C*prate;nPsi=numel(bb0);
% E, Eprime and Esecond are bounded by the same integrated E4 envelope
% and its first/second derivatives, respectively (nonnegative kernels).
% The terminal reserve is Psi(H)+ell*PsiDot(H), ell fixed for all snapshots.
% This is a terminal margin condition, not a proof of next-step feasibility.
d=1+(c.reserve/H)*(0:5);reserveP=d*p;reserveA=(d*g)*EA;reserveNu=d*pr;reserveRate=d*prate;
if c.reserve>0,bb0=[bb0;reserveP];gamma=[gamma;d*g];rr=[rr;reserveNu];rrt=[rrt;reserveRate];end
AA0=gamma*EA;
assert(all(rr>=0)&&all(rrt>=0),'REV137:RemainderSigns');
% abs(nu) and abs(Td+H*nu): exact simultaneous sign expansion. A sign
% can be removed only when its argument has that sign throughout box.
sn=[-1,1];if a.lo(1)>=0,sn=1;elseif a.hi(1)<=0,sn=-1;end
sr=[-1,1];if Td+H*a.lo(1)>64*eps(max([1,abs(Td),abs(H*a.lo(1))])),sr=1;elseif Td+H*a.hi(1)<-64*eps(max([1,abs(Td),abs(H*a.hi(1))])),sr=-1;end
AA=zeros(numel(bb0)*numel(sn)*numel(sr),3);bb=zeros(size(AA,1),1);ix=0;
for i=sn,for j=sr,idx=ix+(1:numel(bb0));AA(idx,:)=AA0-(i*rr+j*H*rrt)*[1,0,0];bb(idx)=bb0-j*Td*rrt;ix=ix+numel(bb0);end,end
bb=bb-128*eps(max(1,abs(bb)));
L=struct('B0',E,'b',bb,'A',AA,'p',p,'pa',pa,'pr',pr,'prate',prate,'M4',M4,'M0',M0,'Mr',Mr,'Mnu',Mnu,'E1',E1,'E2',E2,'E3',E3,'EA',EA,'psi0',psi0,'gamma',gamma,'psiMask',repmat((1:numel(bb0))'<=nPsi,numel(sn)*numel(sr),1),'reserveP',reserveP,'reserveA',reserveA,'reserveNu',reserveNu,'reserveRate',reserveRate,'reserve0',psi0+c.reserve*(E2+c.lambda*E1));
assert(all(isfinite([bb;AA(:);M4;psi0;M0;Mr;Mnu])),'REV137:CableBound');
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
 if mod(id,5)==0,writeroll136(work,D,S);writepairs136(work,pairs,'QP_COMPARE_ROLL.csv');writefails136(work,fstate,frows);fprintf('[REV137] rolling %d/60\n',id);end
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
[k,m]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(isequal(k,[true;true;false;true])&&m>0,'REV137:PruningSelfTest');
% Break common torque direction: proposed deletion must now fail witness.
A(3,3)=1;[k,~]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(k(3)&&k(4),'REV137:PruningMutation');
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
assert(flag>0&&norm(z-[4;0],inf)<1e-6,'REV137:CenterSelfTest');
end
function r=reservelb137(L,a,w)
r=L.reserveP+L.reserveA*w-L.reserveNu*abs(w(1))-L.reserveRate*abs(a.y(21)+a.H*w(1));
end
function r=reserveval137(a,c)
y=a.y;P=a.P;q=y(14:16);ol=y(17:19);R=rot119(y(1:4));f=y(20)*R(:,3);fd=y(21)*R(:,3)+y(20)*R*cross(y(5:7),[0;0;1]);v=cross(ol,q);l1=-cross(q,f)/(P.m*P.cableL);ac=cross(l1,q)+cross(ol,v);
kf=2*c.cL/(P.m*P.cableL);E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=dot(v,kf*f-[0;0;1]);E2=dot(ac,kf*f-[0;0;1])+kf*dot(v,fd);r=E1+c.lambda*E+c.reserve*(E2+c.lambda*E1);
end
function replay137(work,P,c,opt)
% Offline replay of 19 exact stop snapshots printed in REV136 CSV.
% New/old solver on OLD constraints, and new reserve on same snapshot.
% None is applied to the main log/rolling trajectory; no fallback.
M=[
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98883946731263295 0 -0.148984925025552 0 0 -1.1558411405923099 0 -0.17741761333862599 0 1.3121025730807201 -1.5392238011614701 0 1.60682232348655 0.58105135183906298 0 -0.81386689730323702 0 -1.67436113162744 0 8.8486200000000004 0 0 -0 0.052597654558896902 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98883946731263295 0 -0.148984925025552 0 0 -1.1558411405923099 0 -0.17741761333862599 0 1.3121025730807201 -1.5392238011614701 0 1.60682232348655 0.58105135183906298 0 -0.81386689730323702 0 -1.67436113162744 0 8.8486200000000004 0 0 -0 0.052597654558896902 -14157.791999999999 -1 -1 17842.207999999999 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98883946731263195 0 -0.148984925025552 0 0 -1.1558411405923099 0 -0.191091239066737 0 1.36634253532698 -1.5994399084064499 0 1.8786463181559201 0.57583532748454702 0 -0.81756570110344295 0 -1.6418464172190499 0 7.6730494954150501 -45.843223070663299 2251.57469632522 -0 0.052597654558896999 -9526.2858084242798 -1 -1 22473.714191575698 1 1 100 1 1 1 1 1;
0.025000000000000001 4.8493784717710396e-18 0.76200000000000001 0.14000000000000001 2 0.98699442491510903 5.9740107395003899e-17 -0.160754487298157 9.3709379582354402e-18 9.6754966569012811e-15 -0.75029853895696497 1.66682053253411e-17 -0.233893068503774 -8.2086387269200907e-24 1.40948361067605 -1.7983735352168 -1.9464824917128201e-21 1.89137849888382 0.60848048022452506 3.15747243610685e-20 -0.79356884086116397 4.0016389295764801e-18 -1.59747963020446 3.0047540626352898e-18 7.4521979969110204 -17.668119880322799 250.98154561724701 -1.6202538790943701e-15 0.0027488414194108998 -10863.4296022382 -1 -1 21136.570397761701 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -2.4217411824297699 0 -0.52409758986757804 -4.5976275988027604 0 -0.167465818789443 -0.19733646694965201 0 -0.98033581940671199 0 2.3160609492025501 0 6.8975634837048503 3.9154786963876802 297.90732228915198 -0 -0 -11271.030295711 -1 -1 20728.969704289 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.0535118158163208 0 0.92281247363034202 -0.75503635026446903 0 -0.999627214475172 0.83746022086582295 0 -0.54649828770762598 0 0.56051354935216302 0 10.84862 25.341510451925402 -2340.5591318650499 -0 -0 -18878.282627115499 -1 -1 13121.717372884499 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.023444993131581701 0 0.96519330818555205 -0.47605027837330299 0 -0.69451191299772697 0.86072185086312103 0 -0.50907553019838203 0 0.031934129812289498 0 10.466653988749901 40.236876566383302 -2309.8971850213402 -0 -0 -19160.858975982799 -1 -1 12839.141024017101 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.036451056048198802 0 0.94541461546008099 -0.59543442749229103 0 -0.86912869974070395 0.85966153442193805 0 -0.51086401931954295 0 0.17013530637777199 0 10.608693510670101 11.363161753616399 -297.90732228915101 -0 -0 -17655.6993222891 -1 -1 14344.3006777108 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.99973796017592198 0 -0.0228912861868221 0 0 -0.82961135224340699 0 -0.0237679977769505 0 0.96538594399606803 -0.48898518429527199 0 -0.686844787021196 0.86079076893403605 0 -0.50895898864049105 0 0.0264878193503033 0 10.466653988749901 40.236876566383302 -2309.8971850213402 -0 -0.151127749120327 -19160.858975982799 -1 -1 12839.141024017101 1 1 100 1 1 1 1 1;
0.025000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.999420203446858 0 -0.034047862520868603 0 0 -0.95617400015493503 0 -0.037220537376495298 0 0.94587123312421495 -0.61994943475963304 0 -0.85464571873094397 0.85982748804681597 0 -0.51058465585943902 0 0.159639536503556 0 10.608693510670101 11.3631617536166 -297.90732228915601 -0 -0.117806468734377 -17655.6993222891 -1 -1 14344.3006777108 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98496188380667504 0 -0.17277177850565001 0 0 0.27828668467894402 0 -0.32703593024070599 0 1.4428653734768799 -2.2479517070498298 0 1.6880292227748599 0.67867962488868006 0 -0.73443445368593696 0 -1.4905722929819201 0 11.144353602430501 -1246.4392398370701 314917.00774038403 -0 -0.14416599434910499 -71842.372146100693 -1 -1 728157.62785389798 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98696151783976804 0 -0.16095639876507101 0 0 0.77065805668891096 0 -0.45285454674591102 0 1.5288525093210401 -2.78052663068756 0 1.7345854879165199 0.72873251411167195 0 -0.68479845420129404 0 -1.32528648986732 0 11.258953007354799 -964.13320294190305 192826.64058838101 -0 -0.23178484185612 -161118.15941161901 -1 -1 638881.84058838 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98718645754007095 0 -0.15957098122617799 0 0 -0.92154534360308504 0 -0.23982934865944999 0 1.42795130034639 -1.7781824713444201 0 1.8442926882236199 0.61428537094581503 0 -0.78908395183400004 0 -1.59678346354255 0 7.0522281139379199 9.3784455548947392 -15013.3331175726 -0 0.028915301163002501 -284902.658223985 -1 -1 515097.34177601401 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.98758437753655304 0 -0.15708945618894801 0 0 -1.08903628904257 0 -0.23129003007466301 0 1.41800615830546 -1.7464690878497899 0 1.8503482508367599 0.60788579816770005 0 -0.79402446837992202 0 -1.60296290956778 0 7.0140164616457303 -9.9797733688925092 293.55224122633399 -0 0.052514379176488303 -277566.726455161 -1 -1 522433.27354483801 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.061433615627600503 0 0.92157598686165398 -0.85509632706283301 0 -0.95732007691952903 0.81168778034533995 0 -0.58409155723914996 0 0.866474293778558 0 10.750733032590301 -32.910013056395798 9759.2003574540304 -0 -0 -420156.31738669297 -1 -1 379843.68261330598 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.99999964933481 0 -0.00083745462930870005 0 0 -0.33498189087897901 0 -0.0700151621436296 0 0.91155440739303994 -0.91942224272003703 0 -1.0086224686270999 0.80660877373107398 0 -0.59108568426248798 0 0.92056623920835201 0 10.5819008501716 -19.078419428918501 6496.8262253210796 -0 0.054602048095807099 -417552.508178188 -1 -1 382447.49182181101 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.999994389361886 0 -0.0033498126439135 0 0 -0.66996378175795801 0 -2.2564160911283699 0 0.15092358892375099 -3.6841618217617502 0 1.1384729868809 -0.36164084819335901 0 -0.93231748718877305 0 2.1877373404424199 0 8.4694919378768194 -2844.4900809144701 1013152.97155506 -0 0.11121398025397 514567.34675926802 -1 -1 1314567.3467592699 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -2.1813507678443198 0 0.12905848173401099 -3.8005778820954799 0 1.0165054944826299 -0.320024913276237 0 -0.94740912750645201 0 2.2259281192392901 0 6.8584785702572502 -2.36481084551757 315.100443365243 -0 -0 -273629.69955663499 -1 -1 526370.30044336501 1 1 100 1 1 1 1 1;
0.0050000000000000001 -0 0.76200000000000001 0.14000000000000001 2 0.999994389361886 0 -0.0033498126439135 0 0 -0.66996378175795801 0 -0.067659425601835493 0 0.90727985754870799 -0.84212484013778299 0 -1.1119693819332499 0.85181195568124701 0 -0.52384768030267204 0 0.44406351526742799 0 10.1575248318596 -12.074985832809199 40326.676591373798 -0 0.11121398025397 -402678.49752454099 -1 -1 397321.50247545802 1 1 100 1 1 1 1 1];
branches={'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES';'ANGLES_DAMPED';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING'};ids=[6 6 6 6 23 27 29 29 30 30 36 36 36 36 55 55 57 57 59];steps=[14 14 14 15 38 7 5 6 5 6 82 92 72 71 32 34 180 176 34];D={};
for i=1:size(M,1)
 r=M(i,:);p=P;p.m=r(3);p.mL=r(4);p.cableL=r(5);a=struct('H',r(1),'tz',r(2),'P',p,'y',r(6:26).','wn',r(27:29).','lo',r(30:32).','hi',r(33:35).','S',r(36:38).','W',r(39:41).','o',struct('bodyDeg',40,'cableDeg',60));
 for method=1:3
  cc=c;cc.reserve=0;cc.centered=method~=1;if method==3,cc.reserve=c.reserve;end
  [u,L,Q]=decide132(a,cc,true,opt);[lf,lm,lr]=margin136(a,L,Q);
  D(end+1,:)={branches{i},ids(i),steps(i),a.H,method,u.ok,u.status,u.flag,u.calls,u.ms,u.solveMs,u.rows,u.res,u.clipMax,lf,lm,lr,u.candidate(1),u.candidate(2),u.candidate(3),L.reserve0,reservelb137(L,a,u.w)};
 end
end
writetable(tab126(D,{'Branch','CaseID','Step','H','Method','Success','Status','SolverFlag','QPCalls','DecisionMs','SolveMs','Rows','Residual','Clip','LPFlag','LPMargin','LPResidual','CandidateNu','CandidateX','CandidateY','Reserve0','TerminalReserveLB'}),fullfile(work,'FAILURE_REPLAY.csv'));
end
