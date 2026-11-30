function report=CBF_ID3_ANGLE_FOCUS_TEST_REV143(horizontal,ascent,fastflight)
% Fixed 1/2/4 subinterval comparison. Only cable Bernstein map differs.
% No run-time switching; each branch independently simulates its own state.
if nargin<1,horizontal=[];end
if nargin<2,ascent=[];end
if nargin<3,fastflight=[];end
root=fileparts(mfilename('fullpath'));work=tempname;mkdir(work);cl=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
output=fullfile(root,'CBF_ID3_ANGLE_FOCUS_REV143_RESULTS.zip');
res={};fatal='';
try
 testbern143();
 for n=[1,2,4]
  d=fullfile(work,sprintf('N%d',n));mkdir(d);
  r=run143(horizontal,ascent,fastflight,n,d);res{end+1}=r; %#ok<AGROW>
 end
 summary143(work);
catch ME
 fatal=getReport(ME,'extended','hyperlinks','off');
end
fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV143 fixed subdivision comparison, %d/3 modes returned.\n%s\n',numel(res),fatal);for i=1:numel(res),r=res{i};fprintf(fid,'N=%d complete=%d logs=%d/3 records=%d errors=%d fatal=%s\n',r.subdivision,r.complete,r.completedFlights,r.records,r.errors,r.fatal);end;fclose(fid);
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['Three independent full REV142 test suites, N=1/2/4. Only cable power-to-Bernstein transform changes; same model, terminal secants, body, QP, numerical margins and kernel. All subinterval conditions simultaneous. No state integrations or extra input updates in online decision. N=4 is the REV142 reference.\n',...
 'Same-state paired rolling microbenchmark: on N4 QP/stop states, three repeats of each fixed design, rotated order; diagnostic only, outside primary timer. No extra QP in actual decision. Kernel excluded from paired timing, included separately in rolling totals.\n',...
 'All logs, boundary/coupled tests, rolling 480 branches per N (240 controlled). No obstacle, ground or HLC. Raw unpadded feasible sets are nested; row-dependent floating point margins can cause tiny exceptions. No recursive feasibility or worst-case timing guarantee.\n']);fclose(fid);
q=dir(work);names={q.name};names=names(~ismember(names,{'.','..'}));z=[tempname(work),'.zip'];zip(z,names,work);movefile(z,output,'f');
report=struct('output',output,'modes',{res},'fatal',fatal);disp(report);
end

function report=run143(horizontal,ascent,fastflight,nseg,work)
% Independent cable / fixed body angle audit. No obstacle or ground evaluation.
% REV142: fixed interval Psi/body; discrete terminal Psi contraction; certified box and group row pruning.
% Simultaneous affine cable rows (absolute nu and terminal rate), no retry/fallback.
root=fileparts(mfilename('fullpath'));
assert(ismember(nseg,[1,2,4]),'REV143:BadSubdivision');
if isempty(horizontal),horizontal='fa_Log(27-Nov-2026_16_39_41).mat';end
if isempty(ascent),ascent='fea_Log(27-Nov-2026_16_46_23).mat';end
if isempty(fastflight),fastflight='fajio_Log(27-Nov-2026_18_24_25).mat';end
D={};A={};E={};R={};logaudit={}; roll={};rs={}; pairs={}; completed=0; fatalMode=''; wall=tic;
try
 P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2,'dstx',0,'dsty',0);
 c=cfg124();c.subdiv=nseg;c.lambda=8;c.prune=true;c.reserve=.1;c.centered=true;opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);
 % Preflight all schemas and exact same model/bounds on benign state.
 testprune136();testprune142();testcenter137();testterminal141();testbern143();
 assert(isequal(cross142([1;2;3],[-4;5;-6]),cross([1;2;3],[-4;5;-6])),'REV142:CrossSelfTest');
 a=synthetic132(P,.025,0,0,0,8.84862,0,0);
 % First call builds the persistent Bernstein cache; repeat with identical
 % inputs and verify the full coefficient structure is exactly unchanged.
 [Lc,Ec]=cable142(a,c);[Lw,Ew]=cable142(a,c);
 assert(isequaln(Lc,Lw)&&isequaln(Ec,Ew),'REV142:ColdWarmMismatch');
 acheck=synthetic132(P,.025,45,.4,15,8.84862,.3,1);acheck.y(5:7)=[.1;-.2;.3];acheck.tz=.2;
 [Ls,Es]=cable142(acheck,c);[Ls2,Es2]=cable142(acheck,c);
 assert(isequaln(Ls,Ls2)&&isequaln(Es,Es2)&&all(isfinite([Ls.E40,Ls.E4A,Ls.M5c,Ls.M5r,Ls.M5n])),'REV142:DerivativePreflight');
 [u,L,Q]=decide132(a,c,true,opt);assert(u.ok&&u.calls==0,'REV132:Hover');
 fid=fopen(fullfile(work,'PREFLIGHT.txt'),'w');fprintf(fid,'REV143 N=%d fixed subdivision; REV142 discrete terminal, box/group pruning, secant upper bound, cold/warm cache consistency, nonzero angular velocity and yaw torque derivative evaluation, hover decision: PASS\n',nseg);fclose(fid);
 pre=fullfile(work,'schema_preflight');mkdir(pre);save132(pre,record132('PREFLIGHT',0,0,a,u,L,Q,c),dense132('PREFLIGHT',0,0,a,u,L,Q,c),E,R);rmdir(pre,'s');
 replay142(work,P,c,opt);save132(work,D,A,E,R);writelog139(work,logaudit); labels={'HORIZONTAL25','ASCENT25','HORIZONTAL5'};paths={horizontal,ascent,fastflight};
 for f=1:3
  path=findlog126(paths{f},root,labels{f});fprintf('[REV143 N=%d] %s: %s\n',nseg,labels{f},path);x=load(path,'log');data=x.log.Data;clear x;ag=data.agent(1); rr=ag.controller.result; n=numel(rr);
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
   if mod(k,2000)==0,fprintf('[REV143 N=%d] %s %d/%d\n',nseg,labels{f},k,n);end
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
 summary132(work,D);readiness139(work);fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV143 N=%d completed logs %d/3; records %d; dense %d; errors %d; rolling branches %d/480; rolling records %d; wall %.6g s\n',nseg,completed,size(D,1),size(A,1),size(E,1),size(rs,1),size(roll,1),toc(wall));fclose(fid);
catch ME
 fatalMode=ME.identifier;
 fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV143 PARTIAL/FATAL %s\n%s\n',ME.identifier,getReport(ME,'extended','hyperlinks','off'));fclose(fid);save(fullfile(work,'CHECKPOINT.mat'),'D','A','E','R','logaudit','roll','rs','completed','-v7.3');
end
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,'REV143 fixed Bernstein subdivisions: %d. No extra state prediction, hold or QP.\n',nseg);fprintf(fid,['REV142: unchanged E, Psi=Edot+8E, body131, physical kernel and ell=.1 s. Same continuous interval Psi certificate. NEW sampled terminal condition Psi(H)-exp(-H/ell)*Psi(0)>=0 (not equivalent to old derivative reserve R). Signed E4 and fifth-derivative lower bound as REV141, but kernel K=lambda*(H-s)^4/24+(H-s)^3/6. All absolute and quadratic terms handled by full-domain affine secants; no restricted input domain.\n',...
 'Decision: same 3-variable centered QP, maximum one call; skip redundant work when box-projected nominal already satisfies full padded rows. QP path removes cable rows proven redundant on full physical box and separately applies witnessed hull pruning to Psi and terminal groups. Every original row rechecked. Body formula unchanged; shared physical kernel unchanged. No fallback/retry.\n',...
 'FAILURE_REPLAY: all six REV141 stop states, decimal CSV snapshots; LP diagnostics and independently integrated sampled terminal margin. Prior branch completion counts six branches. Old and new terminal margins are different quantities.\n',...
 'Rolling 60 initial conditions, 480 branches, constant/varying references and original/damped nominal. Taut frozen model assumptions; sampled tension is diagnostic, no tension constraint. No recursive feasibility, directed rounding or motor bounds proven. No obstacle/ground/HLC.\n',...
 'DecisionMs excludes snapshot/kernel/integration/diagnostic LP/offline full-row QP; KernelMs separate. FullConstraintRows counts original nonconstant rows; QPConstraintRows counts rows after pruning for solve calls. Readiness is a test gate, not a safety certificate.\n']);fclose(fid);
report=struct('subdivision',nseg,'completedFlights',completed,'records',size(D,1),'errors',size(E,1),'fatal',fatalMode,'complete',completed==3&&size(rs,1)==480&&isempty(fatalMode));disp(report);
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
tt=tic;[L,e]=cable142(a,c);u.cableMs=1000*toc(tt);Q=[];b=inf;if joint,tt=tic;[Q,b]=body131(a,c);u.bodyMs=1000*toc(tt);end
if e<0,u.status='INITIAL_E_NEGATIVE';u.ms=1000*toc(st);return;end
if L.psi0<0,u.status='INITIAL_PSI_NEGATIVE';u.ms=1000*toc(st);return;end
if b<0,u.status='INITIAL_BODY_NEGATIVE';u.ms=1000*toc(st);return;end;u.initial=true;
tt=tic;A=L.A;B=L.b;nc=numel(B);if joint,A=[A;Q.A];B=[B;Q.b];end
S=a.S;sc=max([abs(B),sum(abs(A).*max(abs([a.lo,a.hi]),[],2).',2),1e-12*ones(size(B))],[],2);pad=1e-7*sc;AA=(A.*S.')./sc;bb=(B-pad)./sc;z0=a.wn./S;w=u.box;z=w./S;
boxRows=AA*z+bb;u.boxCable=min(boxRows(1:nc));if joint,u.boxBody=boxRows(end);end
% Same padded full rows. Fast exact box projection needs no row reduction.
const=all(AA==0,2);u.rowsFull=nnz(~const);u.rows=u.rowsFull;
% If box projection satisfies the SAME padded full rows, its weighted
% distance is globally optimal. No pruning/box extrema calculations needed.
needsQP=any(boxRows<0);u.aggregateMs=1000*toc(tt);
if needsQP
 tt=tic;zlo=a.lo./S;zhi=a.hi./S;
 if any(bb(const)<0),u.status='CONSTANT_ROW_NEGATIVE';u.aggregateMs=u.aggregateMs+1000*toc(tt);u.ms=1000*toc(st);return;end
 Ap=AA(~const,:);bp=bb(~const);
 if any(sum(max(Ap.*zlo.',Ap.*zhi.'),2)+bp<0),u.status='ROW_BOX_INFEASIBLE';u.aggregateMs=u.aggregateMs+1000*toc(tt);u.ms=1000*toc(st);return;end
 u.aggregateMs=u.aggregateMs+1000*toc(tt);
 if c.prune
  pt=tic;[keep,u.minWitness]=prune142(AA,bb,L.gamma,sc,nc,const,L.psiMask,zlo,zhi);
  Ap=AA(keep,:);bp=bb(keep);u.rows=size(Ap,1);u.removed=u.rowsFull-u.rows;u.pruneMs=1000*toc(pt);
 end
 assert(~isempty(bp),'REV142:EmptyActiveRows');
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
r={label,k,t,a.H,u.scope,acosd(max(-1,min(1,hL+cosd(60)))),acosd(max(-1,min(1,hQ+cosd(40)))),norm(cross(a.y(17:19),a.y(14:16))),a.y(20),a.y(21),a.lo(1),a.hi(1),ten,e,b,L.E1,L.E2,L.M4,logical(u.initial),logical(u.ok),u.kind,u.status,u.calls,u.flag,u.ms,u.cableMs,u.bodyMs,u.solveMs,u.checkMs,u.boxCable,u.boxBody,m,u.raw,u.res,lb,bl,u.cost,a.wn(1),a.wn(2),a.wn(3),u.box(1),u.box(2),u.box(3),u.candidate(1),u.candidate(2),u.candidate(3),u.w(1),u.w(2),u.w(3),e<=1e-12&&e>=-1e-12&&L.E1<0,L.psi0,L.E2+c.lambda*L.E1,u.psiLB,u.aggregateMs,u.rows,.5*a.H^2*(u.w(1)-u.box(1)),a.H*(u.w(1)-u.box(1)),L.M0,L.Mnu,L.M0+L.Mr*max(abs(a.y(21)),abs(a.y(21)+a.H*u.w(1)))+(abs(L.Cn)+L.Mnu)*abs(u.w(1)),L.Mr,u.clipMax,u.rowsFull,u.removed,u.pruneMs,u.minWitness,L.reserve0,reservelb137(L,a,u.w),L.Cn,L.Dmax,L.D1max,L.CnLo,L.CnHi,L.E40,L.E4A(1),L.E4A(2),L.E4A(3),L.M5c,L.M5r,L.M5n,L.M5rr,L.M5rnMid,L.M5rnRad,L.reserveQuad,nnz(~L.psiMask)};
end
function row=dense132(label,k,t,a,u,L,Q,c)
w=u.w;kind='ACCEPTED';if ~u.ok,w=u.box;kind='BOX_DIAGNOSTIC_NOT_APPLIED';end
row=densebranch133(label,k,t,a,u,L,Q,c,w,kind);
end
function row=densebranch133(label,k,t,a,u,L,Q,c,w,kind)
ss=linspace(0,a.H,81);[~,Y]=ode45(@(~,y)rhs127(y,a.P,w,a.tz),ss,a.y,odeset('RelTol',1e-11,'AbsTol',1e-13));v=zeros(numel(ss),7);gapQ=nan(numel(ss),1);gapL=gapQ;gapPsi=gapQ;
for j=1:numel(ss),aa=a;aa.y=norm127(Y(j,:).');[e,b,hL,hQ,ten]=values132(aa,c);psi=psi133(aa,c,e);v(j,:)=[e,b,hL,hQ,ten,aa.y(20),psi];s=ss(j);rho=s/a.H;gapL(j)=e-L.B0*exp(-c.lambda*s);gapPsi(j)=psi-(L.p+L.pa*w-L.pr*abs(w(1))-L.prate*abs(a.y(21)+a.H*w(1))).'*rho.^(0:5).';if ~isempty(Q),gapQ(j)=b-(Q.B0+s*(Q.B1+Q.BA*w)-s^2/2*Q.M2);end,end
aa=a;aa.y=norm127(Y(end,:).');reserveEnd=reserveval142(aa,c,L.psiTarget);reserveLB=reservelb137(L,a,w);accepted=strcmp(kind,'ACCEPTED');row={label,k,t,a.H,u.scope,kind,min(v(:,1)),min(v(:,2)),min(v(:,3)),min(v(:,4)),min(v(:,5)),min(v(:,6)),max(v(:,6)),v(end,1),min(gapL),min(gapQ),accepted&&min(gapL)<-1e-8,accepted&&~isempty(Q)&&min(gapQ)<-1e-8,accepted&&min(v(:,1))<-1e-8,accepted&&~isempty(Q)&&min(v(:,2))<-1e-8,min(v(:,7)),v(end,7),min(gapPsi),accepted&&min(gapPsi)<-1e-8,accepted&&min(v(:,7))<-1e-8,reserveEnd,reserveLB,reserveEnd-reserveLB,accepted&&c.reserve>0&&reserveEnd<-1e-8,accepted&&reserveEnd-reserveLB<-1e-8};
end
function psi=psi133(a,c,e)
y=a.y;q=y(14:16);ol=y(17:19);v=cross(ol,q);R=rot119(y(1:4));l1=-cross(q,y(20)*R(:,3))/(a.P.m*a.P.cableL);ac=cross(l1,q)+cross(ol,v);psi=-v(3)-2*c.cL*dot(v,ac)+c.lambda*e;
end
function save132(work,D,A,E,R)
files={'DETAIL.csv','DENSE.csv','ERRORS.csv','REPLAY.csv'};data={D,A,E,R};names={{'Flight','Index','Time','H','Scope','CableDeg','BodyDeg','CableSpeed','T0','Tdot0','NuLo','NuHi','Tension0','CableE','BodyB','Edot','Eddot','M4','InitialOK','Success','InputKind','Status','QPCalls','SolverFlag','DecisionMs','CableBuildMs','BodyBuildMs','SolveMs','CheckMs','BoxCableResidual','BoxBodyResidual','CableMinRowBoxMax','MinRaw','MinNormalized','CableLB','BodyLB','Cost','NomNu','NomX','NomY','BoxNu','BoxX','BoxY','CandidateNu','CandidateX','CandidateY','Nu','TauX','TauY','NearBoundaryOutward','Psi0','PsiDot0','PsiLB','AggregateMs','QPConstraintRows','DeltaTEnd','DeltaRateEnd','M4Constant','M4ResidualPerAbsNu','M4Selected','M4PerAbsRate','ScaledBoxClipMax','FullConstraintRows','RemovedRows','PruneMs','MinWitnessMargin','TerminalMarginAtStart','DiscreteTerminalLB','SignedNuCoeff','AlignmentMax','AlignmentRateMax','SignedNuLo','SignedNuHi','E4AtZero','E4ANu','E4AX','E4AY','M5Constant','M5PerAbsRate','M5PerAbsNu','M5RateSquaredPenalty','M5NuRateMid','M5NuRateRadius','ReserveQuadraticPenalty','TerminalRows'}, {'Flight','Index','Time','H','Scope','Evaluation','MinE','MinB','MinCableH','MinBodyH','MinTension','MinT','MaxT','EndE','MinCableTaylorGap','MinBodyTaylorGap','CableBoundViolation','BodyBoundViolation','CableViolation','BodyViolation','MinPsi','EndPsi','MinPsiTaylorGap','PsiBoundViolation','PsiViolation','DiscreteTerminalMargin','DiscreteTerminalLB','DiscreteTerminalGap','DiscreteTerminalViolation','DiscreteTerminalBoundViolation'}, {'Flight','Index','Time','Identifier','Message'}, {'Flight','Index','Time','H','SetupMs','ReplayError'}};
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

function [L,E]=cable142(a,c)
% E=h-cL||qdot||^2. Exact original derivatives to third order.
% Uniform fourth derivative bound using full physical actuator box, no local radius.
y=a.y;P=a.P;H=a.H;q=y(14:16);ol=y(17:19);om=y(5:7);R=rot119(y(1:4));ez=[0;0;1];J=P.J;mL=P.m*P.cableL;T=y(20);Td=y(21);b=R(:,3);
f=T*b;bd=R*cross142(om,ez);fd=Td*b+T*bd;
od=([0;0;a.tz]-cross142(om,J.*om))./J;bdd=R*(cross142(om,cross142(om,ez))+cross142(od,ez));fdd=2*Td*bd+T*bdd;fA=[b,-T*R(:,2)/J(1),T*R(:,1)/J(2)];
v=cross142(ol,q);l1=-cross142(q,f)/mL;ac=cross142(l1,q)+cross142(ol,v);l2=-(cross142(v,f)+cross142(q,fd))/mL;qjerk=cross142(l2,q)+2*cross142(l1,v)+cross142(ol,ac);l3=-(cross142(ac,f)+2*cross142(v,fd)+cross142(q,fdd))/mL;snap=cross142(l3,q)+3*cross142(l2,v)+3*cross142(l1,ac)+cross142(ol,qjerk);snapA=-(eye(3)-q*q.')*fA/mL;
E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=-v(3)-2*c.cL*dot(v,ac);E2=-ac(3)-2*c.cL*(dot(ac,ac)+dot(v,qjerk));E3=-qjerk(3)-2*c.cL*(3*dot(ac,qjerk)+dot(v,snap));EA=-2*c.cL*v.'*snapA;
[O,Od,Odd]=bodybounds131(a);[tl,th,dl,dh]=thrusttube122(T,Td,H,a.lo(1),a.hi(1));F0=max(abs([tl,th]));TdM=max(abs([dl,dh]));Nu=max(abs([a.lo(1),a.hi(1)]));
b1=O;b2=O^2+Od;b3=O^3+3*O*Od+Odd;F1=TdM+F0*b1;
% F2 and F3 are affine upper bounds in abs(nu), not the maximum nu.
F2c=2*TdM*b1+F0*b2;F3c=3*TdM*b2+F0*b3;
% Alignment-aware bound on the entire physical box. d = q cross b.
d0=cross142(q,b);d10=cross142(v,b)+cross142(q,bd);
% REV137 global majorants are valid seeds; refine only by minima.
L1=F0/mL;L0=norm(ol)+H*L1;L1=min(L1,(norm(cross142(q,f))+H*(L0*F0+F1))/mL);L0=min(L0,norm(ol)+H*L1);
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
dz=cross142(d0,q);Cn0=(dz(3)-4*kf*T*dot(d0,d0))/mL+3*kf*(dot(cross142(ol,v),b)+dot(v,bd));
dT=max(abs([tl-T,th-T]));
DeltaCn=H*(D1+D*Q1)/mL+4*kf/mL*(dT*D^2+abs(T)*(D+norm(d0))*H*D1)+3*kf*H*(L1*Q1+L0*Q2+L0*Q1*b1+Q2*b1+Q1*b2);
pg=512*eps(max([1,abs(Cn0),DeltaCn,Mnu]));
clo=max(-Mnu,Cn0-DeltaCn)-pg;chi=min(Mnu,Cn0+DeltaCn)+pg;
assert(isfinite(clo)&&isfinite(chi)&&clo<=chi,'REV142:SignedInterval');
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
% Degree-five Bernstein on N fixed subintervals, omitting duplicate
% endpoints. Nonnegative coefficients of remainder absolute-value terms.
C=bernstein143(c.subdiv);
bb0=C*p;gamma=C*g;AA0=C*pa;rr=C*pr;rrt=C*prate;nPsi=numel(bb0);
% Terminal condition is now discrete: Psi(H)-exp(-H/ell)*Psi(0)>=0.
% Unlike REV141's endpoint derivative reserve, this is a sampled decay
% condition, NOT an equivalent transformation or a recursive feasibility proof.
% The continuous-time Psi>=0 certificate above remains mandatory.
% E4 at the initial state is affine in the held input, since T third derivative = 0
% and body angular acceleration and its time derivative are affine in torque.
G0=kf*f-ez;odd0=-(cross142(od,J.*om)+cross142(om,J.*od))./J;
bddd0=R*(cross142(om,cross142(om,cross142(om,ez)))+cross142(od,cross142(om,ez))+2*cross142(om,cross142(od,ez))+cross142(odd0,ez));
f3=3*Td*bdd+T*bddd0;f3A=zeros(3,3);f3A(:,1)=3*bd;
for ii=1:2
 odA=zeros(3,1);odA(ii)=1/J(ii);oddA=-(cross142(odA,J.*om)+cross142(om,J.*odA))./J;
 bddA=R*cross142(odA,ez);bdddA=R*(cross142(odA,cross142(om,ez))+2*cross142(om,cross142(odA,ez))+cross142(oddA,ez));
 f3A(:,ii+1)=3*Td*bddA+T*bdddA;
end
assert(isequal(size(qjerk),[3,1])&&isequal(size(fd),[3,1])&&isequal(size(snap),[3,1])&&isequal(size(f3),[3,1]),'REV142:DerivativeShape');
E40=dot(snap,G0)+kf*(3*dot(qjerk,fd)+3*dot(ac,fdd)+dot(v,f3));
E4A=G0.'*snapA+kf*(3*ac.'*fA+v.'*f3A);
% REV142 terminal only. Keep Q3 and Q4 dependence on signed rate magnitude
% rather than substituting the full-box TdM into every product.
gJ=(J([2 3 1])-J([3 1 2]))./J;Oddd=2*norm(gJ)*(Od^2+O*Odd);
b4=O^4+6*O^2*Od+3*Od^2+4*O*Odd+Oddd;
Q3c=F0*D1/mL+2*L1*Q1+L0*Q2;Q3r=D/mL;
Q4cc=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3c;
Q4rr=Q4r+L0*Q3r;Q4nn=Q4n;
D3c=Q3c+3*Q2*b1+3*Q1*b2+b3;
Q5c=(F0*D3c+4*F0*D2*Q1+6*F0*D1*Q2)/mL+4*L1*Q3c+L0*Q4cc;
Q5r=(3*D2+8*D1*Q1+6*D*Q2+F0*Q3r)/mL+4*L1*Q3r+L0*Q4rr;
Q5n=(3*D1+4*D*Q1)/mL+L0*Q4nn;
% E5 = q5'*G + 4*q4'*G1 + 6*q3'*G2 + 4*q2'*G3 + q1'*G4.
% The remaining constant, rate and nu coefficients are bounded absolutely.
% The ONLY rate^2 and rate*nu coefficients are treated separately below.
M5c=G*Q5c+kf*(4*Q4cc*F0*b1+6*Q3c*F0*b2+4*Q2*F0*b3+Q1*F0*b4);
M5r=G*Q5r+kf*(4*(Q4cc+Q4rr*F0*b1)+6*(2*Q3c*b1+Q3r*F0*b2)+12*Q2*b2+4*Q1*b3);
M5n=G*Q5n+kf*(4*Q4nn*F0*b1+6*Q3c+12*Q2*b1+6*Q1*b2);
% At a fixed angular state, coefficients of rate in q3,q4 are
% -(d x q)/mL and -(2*d1 x q + 3*d x v)/mL + ol x q3_rate;
% nu in q4 is -(d x q)/mL.
% Scalar triple product identities give EXACT E5 coefficients:
% rate^2: kf*(-20*d'*d1+4*(q'*b)*(v'*b))/mL;
% rate*nu: -10*kf*||d||^2/mL.
CrrAbs=kf*(4*Q4rr+12*Q3r*b1);
CrrSigned=20*kf/mL*(dot(d0,d10)+H*(D1^2+D*D2))-4*kf/mL*(dot(q,b)*dot(v,b)-H*((Q1+b1)*Q1+Q2+Q1*b1));
Crr=max(0,min(CrrAbs,CrrSigned));
% d'*d1 has derivative ||d1||^2+d'*d2, bounded above by D1^2+D*D2.
% Norm enclosure for d(s), intersection with the existing alignment bound.
dlo=max(0,norm(d0)-H*D1);dlo=max(0,dlo-128*eps(max(1,dlo)));
dhi=D+128*eps(max(1,D));cl=10*kf/mL*dlo^2;ch=10*kf/mL*dhi^2;
cl=max(0,cl-128*eps(max(1,cl)));ch=ch+128*eps(max(1,ch));
assert(cl<=ch,'REV142:AlignmentInterval');cm=cl+(ch-cl)/2;cd=max(cm-cl,ch-cm);
M5c=M5c+128*eps(max(1,M5c));M5r=M5r+128*eps(max(1,M5r));M5n=M5n+128*eps(max(1,M5n));
Crr=Crr+128*eps(max(1,Crr));cd=cd+128*eps(max(1,cd));
% E5 >= -M5c-M5r*|r|-M5n*|nu|-Crr*r^2-cm*r*nu-cd*|r*nu|.
% For Psi(H)=lambda*E(H)+Eprime(H), the nonnegative kernel is
% K(s)=lambda*(H-s)^4/24+(H-s)^3/6. Its moments integrate (s/H)^j.
ell=c.reserve;lam=c.lambda;assert(ell>0,'REV142:TerminalTimeConstant');
psiTarget=exp(-H/ell)*psi0;
k0=lam*H^5/120+H^4/24;
k1=lam*H^5/720+H^4/120;
k2=lam*H^5/2520+H^4/360;
g3=lam*H^3/6+H^2/2;
g4=lam*H^4/24+H^3/6;
% Exact signed products and same absolute-value bounds as REV141.
reserveP=lam*(E+H*E1+H^2/2*E2+H^3/6*E3+H^4/24*E40)+(E1+H*E2+H^2/2*E3+H^3/6*E40)-psiTarget-k0*M5c-(k0-k1)*M5r*r0-k0*Crr*Td^2;
reserveA=g3*EA+g4*E4A-[2*H*k1*Crr*Td+cm*k0*Td,0,0];
reserveNu=k0*M5n+cd*k0*r0;reserveRate=k1*M5r;reserveQuad=Crr*H^2*k2+(cm+cd)*H*k1;
% This convex scalar penalty is upper bounded by a full-domain secant
% envelope. All segments are imposed simultaneously, no local trust region.
[termA,termB]=terminal141(reserveP,reserveA,reserveNu,reserveRate,reserveQuad,Td,H,a.lo(1),a.hi(1),a.wn(1));
assert(all(isfinite([E40,E4A,M5c,M5r,M5n,Crr,cm,cd,reserveP,reserveA,reserveNu,reserveRate,reserveQuad]))&&all([M5c,M5r,M5n,Crr,cm,cd,reserveNu,reserveRate,reserveQuad]>=0),'REV142:TerminalBound');
assert(all(rr>=0)&&all(rrt>=0),'REV142:RemainderSigns');
% abs(nu) and abs(Td+H*nu): exact simultaneous sign expansion. A sign
% can be removed only when its argument has that sign throughout box.
sn=[-1,1];if a.lo(1)>=0,sn=1;elseif a.hi(1)<=0,sn=-1;end
sr=[-1,1];if Td+H*a.lo(1)>64*eps(max([1,abs(Td),abs(H*a.lo(1))])),sr=1;elseif Td+H*a.hi(1)<-64*eps(max([1,abs(Td),abs(H*a.hi(1))])),sr=-1;end
AA=zeros(numel(bb0)*numel(sn)*numel(sr),3);bb=zeros(size(AA,1),1);ix=0;
for signNu=sn,for signRate=sr,idx=ix+(1:numel(bb0));AA(idx,:)=AA0-(signNu*rr+signRate*H*rrt)*[1,0,0];bb(idx)=bb0-signRate*Td*rrt;ix=ix+numel(bb0);end,end
% Interval rows use gamma/EA; terminal rows have their own common direction.
np=numel(bb);gamma=repmat(gamma,numel(sn)*numel(sr),1);
if c.reserve>0,AA=[AA;termA];bb=[bb;termB];gamma=[gamma;zeros(size(termB))];end
psiMask=(1:numel(bb))'<=np;
bb=bb-128*eps(max(1,abs(bb)));
L=struct('B0',E,'b',bb,'A',AA,'p',p,'pa',pa,'pr',pr,'prate',prate,'M4',M4,'M0',M0,'Mr',Mr,'Mnu',Mnu,'Cn',Cn,'Dmax',D,'D1max',D1,'CnLo',clo,'CnHi',chi,'E1',E1,'E2',E2,'E3',E3,'EA',EA,'psi0',psi0,'gamma',gamma,'psiMask',psiMask,'reserveP',reserveP,'reserveA',reserveA,'reserveNu',reserveNu,'reserveRate',reserveRate,'reserve0',psi0-psiTarget,'psiTarget',psiTarget,'E40',E40,'E4A',E4A,'M5c',M5c,'M5r',M5r,'M5n',M5n,'M5rr',Crr,'M5rnMid',cm,'M5rnRad',cd,'reserveQuad',reserveQuad);
assert(all(isfinite([bb;AA(:);M4;psi0;M0;Mr;Mnu])),'REV142:CableBound');
end

function z=cross142(x,y)
% Both operands are known 3x1 vectors. Identical component formula.
z=[x(2)*y(3)-x(3)*y(2);x(3)*y(1)-x(1)*y(3);x(1)*y(2)-x(2)*y(1)];
end

function [A,b]=terminal141(p,ra,cn,cr,c2,Td,H,lo,hi,nom)
% phi(nu)=cn*|nu|+cr*|Td+H*nu|+c2*nu^2 is convex. On each segment,
% the quadratic secant is (x+y)*nu-x*y. The absolute values are affine
% between their knots. The maximum of all segment affine upper bounds
% dominates phi on the WHOLE physical interval (not a restricted search).
assert(H>0&&lo<=hi&&all([cn,cr,c2]>=0)&&all(isfinite([p,ra,cn,cr,c2,Td,H,lo,hi,nom])),'REV142:TerminalInput');
N=max(abs([lo,hi]));knots=unique(min(hi,max(lo,[lo;hi;0;-Td/H;N*[-.5;-.1;-.01;.01;.1;.5];nom])));
if numel(knots)==1
 A=ra;b=p-cn*abs(lo)-cr*abs(Td+H*lo)-c2*lo^2;return;
end
x=knots(1:end-1);z=knots(2:end);mid=x+(z-x)/2;
sn=sign(mid);sr=sign(Td+H*mid);rx=Td+H*x;rz=Td+H*z;
sl=cn*sn+cr*H*sr+c2*(x+z);
% Protect the absolute-value segments even when a floating-point knot
% is infinitesimally off a sign change: convex gap max at endpoints.
gapN=max(0,max(abs(x)-sn.*x,abs(z)-sn.*z));
gapR=max(0,max(abs(rx)-sr.*rx,abs(rz)-sr.*rz));
inter=cr*sr*Td-c2*x.*z+cn*gapN+cr*gapR;
mag=abs(p)+sum(abs(ra))*max(1,N)+cn*N+cr*(abs(Td)+H*N)+c2*N^2;
inter=inter+512*eps(max(1,mag));
A=ra-sl*[1,0,0];b=p-inter;
assert(all(isfinite([A(:);b])),'REV142:TerminalRows');
end

function testterminal141()
% Cold-start exact partition tests; no extra solver and no persistent state.
for i=1:4
 switch i
  case 1,lo=-321234;hi=251234;Td=13;H=.005;nom=-2500;
  case 2,lo=2;hi=2;Td=-.05;H=.025;nom=100;
  case 3,lo=-10.0000001;hi=-10;Td=.25;H=.025;nom=-10.00000005;
  case 4,lo=-1000;hi=30000;Td=-15;H=.025;nom=4000;
 end
 p=.4;ra=[1e-5,.3,-.2];cn=2e-5;cr=3e-4;c2=2e-10;
 [A,b]=terminal141(p,ra,cn,cr,c2,Td,H,lo,hi,nom);
 for v=linspace(lo,hi,101)
  w=[v;.1;-.2];exact=p+ra*w-cn*abs(v)-cr*abs(Td+H*v)-c2*v^2;
  assert(min(b+A*w)<=exact+1e-9*max(1,abs(exact)),'REV142:SecantSelfTest');
 end
end
end

function C=bernstein143(n)
% Each fixed N is an independent test design, never a runtime retry.
% Cache exactly the same power-to-Bernstein transform as REV142 for N=4.
persistent cache
if isempty(cache),cache=cell(1,4);end
assert(ismember(n,[1,2,4]),'REV143:BadSubdivision');
if isempty(cache{n})
 M=zeros(6*n,6);
 for seg=0:n-1
  for ib=0:5
   for ip=0:5
    for ik=0:min(ib,ip)
     M(6*seg+ib+1,ip+1)=M(6*seg+ib+1,ip+1)+nchoosek(ip,ik)*(seg/n)^(ip-ik)*(1/n)^ik*nchoosek(ib,ik)/nchoosek(5,ik);
    end
   end
  end
 end
 ix=reshape(1:6*n,6,n);ix=ix(2:6,:);cache{n}=M(ix(:),:);
end
C=cache{n};
end

function testbern143()
% Check power->Bernstein identities, positivity and refinement nesting.
% Initial coefficient is tested separately by decide132 (Psi0>=0).
prev=[];
for n=[1,2,4]
 C=bernstein143(n);assert(isequal(size(C),[5*n,6])&&all(C(:)>=0),'REV143:BernsteinShape');
 for seg=0:n-1
  if seg==0,b0=[1,zeros(1,5)];else,b0=C(5*seg,:);end
  M=[b0;C(5*seg+(1:5),:)];
  for t=[0,.125,.5,.875,1]
   B=arrayfun(@(i)nchoosek(5,i)*t^i*(1-t)^(5-i),0:5);
   assert(max(abs(B*M-((seg+t)/n).^(0:5)))<1e-13,'REV143:BernsteinIdentity');
  end
 end
 if ~isempty(prev)
  % Explicit de Casteljau at 1/2; all coefficients convex combinations.
  out=zeros(5*n,6);
  for seg=0:n/2-1
   if seg==0,b0=[1,zeros(1,5)];else,b0=prev(5*seg,:);end
   M=[b0;prev(5*seg+(1:5),:)];left=M(1,:);right=M(end,:);
   for k=1:5,M=(M(1:end-1,:)+M(2:end,:))/2;left=[left;M(1,:)];right=[M(end,:);right];end
   out(10*seg+(1:10),:)=[left(2:end,:);right(2:end,:)];
  end
  assert(max(abs(out(:)-C(:)))<1e-13,'REV143:RefinementIdentity');
 end
 prev=C;
end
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
D={};S={};pairs={};fstate={};frows={};matched={};id=0;horizon=1.5;odeopt=odeset('RelTol',1e-9,'AbsTol',1e-11);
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
    if c.subdiv==4&&(u.calls>0||~u.ok),matched=[matched;matched143(a,c,opt,id,branch,k,t)];end %#ok<AGROW>
    if ~u.ok,stop=status;[fs,fr]=failure136(branch,id,k,t,a,u,L,Q);fstate(end+1,:)=fs;frows=[frows;fr];D(end+1,:)=[{id,branch,H,theta,frac,cmd,k,t,status,kind,false,decision,calls,kernelMs,cb,bb,ag,sol,chk,e,b,psi,hL,hQ,ten,a.y(20),a.y(21)},num2cell(nan(1,15)),{Tref,u.flag,u.candidate(1),u.candidate(2),u.candidate(3),u.raw,u.res,u.clipMax},extra];break;end
    w=u.w;lb=e*exp(-c.lambda*H);psilb=u.psiLB;
   end
   ss=linspace(0,H,17);[~,Y]=ode45(@(~,y)rhs127(y,P,w,a.tz),ss,a.y,odeopt);v=zeros(numel(ss),7);
   for j=1:numel(ss),aa=a;aa.y=norm127(Y(j,:).');[ee,be,hh,hq,te]=values132(aa,c);v(j,:)=[ee,be,psi133(aa,c,ee),hh,hq,te,aa.y(20)];end
   mm=min(v,[],1);mxT=max(v(:,7));endrate=a.y(21)+H*w(1);dt=.5*H^2*(w(1)-box(1));dq=H*(w(1)-box(1));steps=steps+1;minh=min(minh,mm(4));minb=min(minb,mm(5));mine=min(mine,mm(1));minpsi=min(minpsi,mm(3));mint=min(mint,mm(6));maxnu=max(maxnu,abs(w(1)));maxrate=max([maxrate,abs(a.y(21)),abs(endrate)]);maxdT=max(maxdT,abs(dt));maxdq=max(maxdq,abs(dq));
   if mode,aa=a;aa.y=norm127(Y(end,:).');extra(5:6)={reserveval142(aa,c,L.psiTarget),reservelb137(L,a,w)};end
   row={id,branch,H,theta,frac,cmd,k,t,status,kind,true,decision,calls,kernelMs,cb,bb,ag,sol,chk,e,b,psi,hL,hQ,ten,a.y(20),a.y(21),w(1),w(2),w(3),dt,dq,mm(1),mm(2),mm(3),mm(4),mm(5),mm(6),mm(7),mxT,lb,psilb,Tref,NaN,NaN,NaN,NaN,NaN,NaN,NaN};if mode,row(end-6:end)={u.flag,u.candidate(1),u.candidate(2),u.candidate(3),u.raw,u.res,u.clipMax};end;D(end+1,:)=[row,extra]; %#ok<AGROW>
   a.y=norm127(Y(end,:).');
   if mm(6)<=0,stop='SAMPLED_SLACK';break;end
   if mm(4)<-1e-8||mm(5)<-1e-8,stop='PHYSICAL_ANGLE_VIOLATION';break;end
   if mode&&(mm(1)<-1e-8||mm(2)<-1e-8||mm(3)<-1e-8||extra{5}<-1e-8||extra{5}-extra{6}<-1e-8),stop='NUMERIC_CERTIFICATE_VIOLATION';break;end
  end
  if steps==0,minh=NaN;minb=NaN;mine=NaN;minpsi=NaN;mint=NaN;maxnu=NaN;maxrate=NaN;maxdT=NaN;maxdq=NaN;end
  S(end+1,:)={id,branch,H,theta,frac,cmd,steps,steps*H,stop,minh,minb,mine,minpsi,mint,maxnu,maxrate,maxdT,maxdq,nqp}; %#ok<AGROW>
 end,end,end
 if mod(id,5)==0,writeroll136(work,D,S);writepairs136(work,pairs,'QP_COMPARE_ROLL.csv');writefails136(work,fstate,frows);if c.subdiv==4,writematched143(work,matched);end;fprintf('[REV143 N=%d] rolling %d/60\n',c.subdiv,id);end
end,end,end,end
writeroll136(work,D,S);writepairs136(work,pairs,'QP_COMPARE_ROLL.csv');writefails136(work,fstate,frows);if c.subdiv==4,writematched143(work,matched);end
end
function writeroll136(work,D,S)
n={'CaseID','Branch','H','Theta0','SpeedFraction','CommandTilt','Step','Time','Status','InputKind','Applied','DecisionMs','QPCalls','KernelMs','CableBuildMs','BodyBuildMs','AggregateMs','SolveMs','CheckMs','E0','B0','Psi0','CableH0','BodyH0','Tension0','T0','Rate0','Nu','TauX','TauY','DeltaTEnd','DeltaRateEnd','MinE','MinB','MinPsi','MinCableH','MinBodyH','MinTension','MinT','MaxT','CableLB','PsiLB','Tref','SolverFlag','CandidateNu','CandidateX','CandidateY','MinRaw','MinNormalized','ScaledBoxClipMax','FullConstraintRows','QPConstraintRows','RemovedRows','PruneMs','DiscreteTerminalMargin','DiscreteTerminalLB'};
writetable(tab126(D,n),fullfile(work,'ROLL_DETAIL.csv'));writetable(tab126(S,{'CaseID','Branch','H','Theta0','SpeedFraction','CommandTilt','AppliedSteps','AppliedSeconds','Termination','MinCableH','MinBodyH','MinE','MinPsi','MinTension','MaxAbsNu','MaxAbsRate','MaxAbsDeltaT','MaxAbsDeltaRate','QPCalls'}),fullfile(work,'ROLL_SUMMARY.csv'));
T=readtable(fullfile(work,'ROLL_DETAIL.csv'),'TextType','char');T.DecisionPlusKernelMs=T.DecisionMs+T.KernelMs;rows={};for branch={'ANGLES','ANGLES_DAMPED','ANGLES_VARYING','ANGLES_DAMPED_VARYING'},for h=unique(T.H).',for kind={'ALL','NO_MOD','BOX_ONLY','ANGLE_QP','FAIL','SOLVER_CALLED'}
 z=strcmp(T.Branch,branch{1})&T.H==h;if strcmp(kind{1},'SOLVER_CALLED'),z=z&T.QPCalls>0;elseif ~strcmp(kind{1},'ALL'),z=z&strcmp(T.InputKind,kind{1});end
 for phase={'DecisionMs','KernelMs','DecisionPlusKernelMs','CableBuildMs','BodyBuildMs','AggregateMs','PruneMs','SolveMs','CheckMs'},x=T.(phase{1});rows(end+1,:)=[{branch{1},h,kind{1},phase{1}},timrow131(x(z),T.H(z))];end
end,end,end
writetable(tab126(rows,{'Branch','H','InputKind','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt'}),fullfile(work,'ROLL_TIMING.csv'));
end

function [keep,minWitness]=prune142(A,b,gamma,sc,nc,const,psiMask,lo,hi)
% All operations use the actual normalized and padded QP rows.
% An always-positive cable row is implied by the physical box alone.
keep=~const;minWitness=NaN;ii=(1:nc).';
mag=abs(b(ii))+sum(abs(A(ii,:)).*max(abs(lo),abs(hi)).',2);
mn=b(ii)+sum(min(A(ii,:).*lo.',A(ii,:).*hi.'),2);
guard=4096*eps(max(1,mag));drop=~const(ii)&isfinite(mn)&mn>guard;
keep(ii(drop))=false;if any(drop),minWitness=min(mn(drop)-guard(drop));end
% Separately prune Psi rows and terminal rows using the same existing
% convex-combination witness. No cross-group dominance assumption.
for group=1:2
 if group==1,jj=find(psiMask & keep(ii) & gamma>0);g=gamma(jj)./sc(jj);
 else,jj=find(~psiMask & keep(ii));g=1./sc(jj);end
 if numel(jj)<2,continue;end
 [kk,m]=prune136(A(jj,:),b(jj),g,numel(jj),false(numel(jj),1),lo,hi);
 keep(jj(~kk))=false;
 if isfinite(m),if isnan(minWitness),minWitness=m;else,minWitness=min(minWitness,m);end,end
end
end

function testprune142()
% Full-box redundant row, interval hull row, terminal group hull row,
% and fixed body row. Mutations of the torque direction must be retained.
A=[0,1,0;-2,1,0;-1,1,0;0,1,0;-2,1,0;-1,1,0;0,0,1;0,0,1];
b=[0;1;.6;0;1;.6;3;3];lo=[0;-2;-1];hi=[1;2;1];
psi=[true;true;true;false;false;false;false];g=[ones(3,1);zeros(4,1)];
[k,~]=prune142(A,b,g,ones(8,1),7,false(8,1),psi,lo,hi);
assert(isequal(k,[true;true;false;true;true;false;false;true]),'REV142:GroupPruneTest');
A(6,3)=1;[k,~]=prune142(A,b,g,ones(8,1),7,false(8,1),psi,lo,hi);
assert(k(6)&&k(8),'REV142:GroupPruneMutation');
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
rows=cell(numel(B),11);for i=1:numel(B),typ='BODY';if i<=nc,typ='CABLE_PSI';if ~L.psiMask(i),typ='CABLE_TERMINAL';end;end;rows(i,:)={branch,id,k,t,i,typ,A(i,1),A(i,2),A(i,3),B(i),sc(i)};end
end
function writefails136(work,D,R)
n=[{'Branch','CaseID','Step','Time','H','Status','SolverFlag','FullRows','ReducedRows','DiagnosticLPFlag','DiagnosticLPMaxMargin','DiagnosticLPCandidateMargin','TauZ','Mass','LoadMass','CableLength'},arrayfun(@(i)sprintf('Y%d',i),1:21,'UniformOutput',false),{'NomNu','NomX','NomY','LoNu','LoX','LoY','HiNu','HiX','HiY','ScaleNu','ScaleX','ScaleY','WeightNu','WeightX','WeightY'}];
writetable(tab126(D,n),fullfile(work,'ROLL_FAILURE_STATE.csv'));writetable(tab126(R,{'Branch','CaseID','Step','Time','RowID','ConstraintType','ANu','AX','AY','B','Scale'}),fullfile(work,'ROLL_FAILURE_ROWS.csv'));
end
function testprune136()
% Row 3 is implied by a strict convex combination of rows 1/2.
% Row 4 is a separate noncable constraint and must never be pruned.
A=[0,1,0;-2,1,0;-1,1,0;0,0,1];b=[0;1;.6;0];lo=[0;-2;-1];hi=[1;2;1];
[k,m]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(isequal(k,[true;true;false;true])&&m>0,'REV142:PruningSelfTest');
% Break common torque direction: proposed deletion must now fail witness.
A(3,3)=1;[k,~]=prune136(A,b,ones(3,1),3,false(4,1),lo,hi);assert(k(3)&&k(4),'REV142:PruningMutation');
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
assert(flag>0&&norm(z-[4;0],inf)<1e-6,'REV142:CenterSelfTest');
end
function r=reservelb137(L,a,w)
r=NaN;if any(~L.psiMask)&&all(isfinite(w)),r=min(L.b(~L.psiMask)+L.A(~L.psiMask,:)*w);end
end
function r=reserveval142(a,c,target)
% Actual endpoint margin, independently evaluated on integrated state.
[e,~,~,~]=values132(a,c);r=psi133(a,c,e)-target;
end
function replay142(work,P,c,opt)
% Exact decimal snapshots exported by REV141, all six rolling stops.
M=[
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99998630217150397 0 0.0052340681463860003 0 0 0.83745472719567404 0 -0.0131082101022923 0 0.980415907972644 -0.35444412005696202 0 -0.52121448528258796 0.86019867206032496 0 -0.50995906167618399 0 -0.108094776809536 0 10.6594842109095 45.983698672777599 -4295.7526047329702 0 -0.140273638126971 -19814.1966578219 -1 -1 12185.8033421781 1 1 100 1 1 1 1 1 -0.96838238273925004;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 1 0 0 0 0 0 0 -0.0129959984160221 0 0.98034872243176996 -0.34651247490549097 0 -0.52595140765932602 0.86026873192546804 0 -0.50984086622332203 0 -0.118491513508424 0 9.7454222466674203 22.301460633402002 -184.116850672162 0 -0 -16930.763232672001 -1 -1 15069.236767328 1 1 100 1 1 1 1 1 -0.51120422387926001;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99997489034590503 0 -0.0070865137900224997 0 0 0.35373699218041199 0 -0.0132100711881035 0 0.98047711409306204 -0.36002863557706399 0 -0.51788148932647304 0.86021963061871898 0 -0.50992370713489499 0 -0.11017836373600901 0 10.6960649043956 48.910154151666099 -4646.9272621995897 0 -0.35888585729929501 -20048.313096132901 -1 -1 11951.686903866999 1 1 100 1 1 1 1 1 -0.91205838966882402;
0.025000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99990883828260102 0 -0.0135024117970979 0 0 -0.67286284928431095 0 -0.0130949199960537 0 0.98040817398084301 -0.351824121853682 0 -0.52278088606959605 0.86028985028107896 0 -0.50980523094938801 0 -0.120711123196152 0 9.7454222466674203 22.301460633402002 -184.11685067216499 0 -0.18717250959184001 -16930.763232672001 -1 -1 15069.236767328 1 1 100 1 1 1 1 1 -0.56631412969748796;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.999999978083425 0 0.00020936367867460001 0 0 0.167490944163325 0 -0.0173739566088752 0 0.97514871547400395 -0.41469826319145398 0 -0.58341439214969903 0.86033257127305196 0 -0.50973313293006495 0 -0.0393349550403847 0 10.5189355336184 20.912617947412201 -2981.8723254515498 0 -0.027049787480541501 -427031.20672895998 -1 -1 372968.79327103897 1 1 100 1 1 1 1 1 -0.35052057405421599;
0.0050000000000000001 0 0.76200000000000001 0.14000000000000001 2 0.99986793848629196 0 -0.016251325705091 0 0 -0.70230161266504798 0 -0.017541585908822901 0 0.97524916046917698 -0.42259617178629799 0 -0.57871218778032396 0.86036835132443401 0 -0.50967273817546399 0 -0.042663804010752399 0 10.501964919877 14.124372450827 -266.57412681753698 0 -0.17925281523450101 -424315.90853032598 -1 -1 375684.09146967297 1 1 100 1 1 1 1 1 -0.46477357244058498;];
branches={'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_DAMPED_VARYING';'ANGLES_DAMPED_VARYING'};ids=[29 29 30 30 59 60];steps=[4 4 4 4 18 18];D={};
for i=1:size(M,1)
 r=M(i,:);p=P;p.m=r(3);p.mL=r(4);p.cableL=r(5);a=struct('H',r(1),'tz',r(2),'P',p,'y',r(6:26).','wn',r(27:29).','lo',r(30:32).','hi',r(33:35).','S',r(36:38).','W',r(39:41).','o',struct('bodyDeg',40,'cableDeg',60));
 [u,L,Q]=decide132(a,c,true,opt);[lf,lm,lr]=margin136(a,L,Q);
 Lp=L;Lp.A=L.A(L.psiMask,:);Lp.b=L.b(L.psiMask);[pf,pm,pr]=margin136(a,Lp,Q);
 Lt=L;Lt.A=L.A(~L.psiMask,:);Lt.b=L.b(~L.psiMask);[tf,tm,tr]=margin136(a,Lt,[]);
 [~,Y]=ode45(@(~,y)rhs127(y,a.P,u.box,a.tz),[0,a.H],a.y,odeset('RelTol',1e-11,'AbsTol',1e-13));aa=a;aa.y=norm127(Y(end,:).');actualBox=reserveval142(aa,c,L.psiTarget);
 D(end+1,:)={branches{i},ids(i),steps(i),a.H,r(42),u.ok,u.status,u.flag,u.calls,u.ms,u.solveMs,u.rows,u.res,u.clipMax,lf,lm,lr,pf,pm,pr,u.candidate(1),u.candidate(2),u.candidate(3),L.reserve0,reservelb137(L,a,u.w),L.Cn,L.Dmax,L.D1max,tf,tm,tr,reservelb137(L,a,u.box),actualBox};
end
writetable(tab126(D,{'Branch','CaseID','Step','H','REV141LPMargin','Success','Status','SolverFlag','QPCalls','DecisionMs','SolveMs','Rows','Residual','Clip','LPFlag','LPMargin','LPResidual','PsiOnlyLPFlag','PsiOnlyLPMargin','PsiOnlyLPResidual','CandidateNu','CandidateX','CandidateY','TerminalMarginAtStart','DiscreteTerminalLB','SignedNuCoeff','AlignmentMax','AlignmentRateMax','TerminalLPFlag','TerminalLPMargin','TerminalLPResidual','BoxReserveLB','BoxActualReserve'}),fullfile(work,'FAILURE_REPLAY.csv'));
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
viol=U.CableBoundViolation|U.BodyBoundViolation|U.CableViolation|U.BodyViolation|U.PsiBoundViolation|U.PsiViolation|U.DiscreteTerminalViolation|U.DiscreteTerminalBoundViolation;
D={};D(end+1,:)={'LOG_SUCCESS',nnz(logmask&T.Success==1),nnz(logmask),nnz(logmask)==26614&&all(T.Success(logmask)==1)};
D(end+1,:)={'LOG_NO_ANGLE_QP',nnz(logmask&T.QPCalls==0),nnz(logmask),nnz(logmask)==26614&&all(T.QPCalls(logmask)==0)};
D(end+1,:)={'CRITICAL_COMPLETED',nnz(critical&strcmp(S.Termination,'HORIZON')),nnz(critical),nnz(critical)==8&&all(strcmp(S.Termination(critical),'HORIZON'))};
D(end+1,:)={'ACCEPTED_DENSE_CERTIFICATE',nnz(accepted&~viol),nnz(accepted),any(accepted)&&~any(accepted&viol)};
% Initial-slack synthetic states are outside the taut model, not evidence
% that an accepted input caused slack. Match by unique replay keys.
tkey=string(T.Flight)+"|"+string(T.Index)+"|"+string(T.Scope);
ukey=string(U.Flight)+"|"+string(U.Index)+"|"+string(U.Scope);
[matched,loc]=ismember(ukey,tkey);assert(all(matched),'REV142:DenseKeyMismatch');
taut0=T.Tension0(loc)>0;valid=accepted&taut0;
D(end+1,:)={'ACCEPTED_DENSE_TAUT_IF_INITIAL_TAUT',nnz(valid&U.MinTension>0),nnz(valid),any(valid)&&all(U.MinTension(valid)>0)};
D(end+1,:)={'ACCEPTED_INITIAL_TAUT_COUNT',nnz(valid),nnz(accepted),any(accepted)&&all(taut0(accepted))};
F=readtable(fullfile(work,'FAILURE_REPLAY.csv'),'TextType','char');prior=ismember(string(S.Branch)+"|"+string(S.CaseID),string(F.Branch)+"|"+string(F.CaseID));
D(end+1,:)={'PRIOR_STOP_BRANCH_COMPLETED',nnz(prior&strcmp(S.Termination,'HORIZON')),nnz(prior),nnz(prior)==6&&all(strcmp(S.Termination(prior),'HORIZON'))};
D(end+1,:)={'ROLL_COMPLETED',nnz(controlled&strcmp(S.Termination,'HORIZON')),nnz(controlled),nnz(controlled)==240&&all(strcmp(S.Termination(controlled),'HORIZON'))};
for H=[.025,.005]
 m=startsWith(R.Branch,'ANGLES')&R.Applied==1&strcmp(R.InputKind,'ANGLE_QP')&R.H==H;
 x=R.DecisionMs(m)+R.KernelMs(m);p=NaN;if ~isempty(x),p=quant131(x,.95);end
 D(end+1,:)={sprintf('QP_PLUS_KERNEL_P95_MS_H%g',H),p,3,isfinite(p)&&p<=3};
end
writetable(tab126(D,{'Criterion','Observed','TargetOrCount','Pass'}),fullfile(work,'READINESS.csv'));
end

function D=matched143(a,c,opt,id,branch,k,t)
% Same state, same physical input box, same original objective.
% Rotate run order; one decision per test and repeat, never used for control.
D=cell(9,20);ix=0;N=[1,2,4];
for rep=1:3
 order=circshift(N,[0,mod(rep+k+id,3)]);
 for n=order
  cc=c;cc.subdiv=n;[u,L,~]=decide132(a,cc,true,opt);ix=ix+1;
  D(ix,:)={id,branch,k,t,a.H,rep,n,u.ok,u.kind,u.status,u.calls,u.ms,u.cableMs,u.pruneMs,u.solveMs,u.rowsFull,u.rows,nnz(L.psiMask),nnz(~L.psiMask),u.cost};
 end
end
end
function writematched143(work,D)
n={'CaseID','Branch','Step','Time','H','Repeat','Subdivisions','Success','InputKind','Status','QPCalls','DecisionMs','CableBuildMs','PruneMs','SolveMs','FullRows','ReducedRows','PsiRows','TerminalRows','Cost'};
writetable(tab126(D,n),fullfile(work,'ROLL_MATCHED_DECISIONS.csv'));
end
function summary143(work)
D={};T={};M={};J={};stress=cell(1,4);
for n=[1,2,4]
 d=fullfile(work,sprintf('N%d',n));
 if ~all(isfile(fullfile(d,{'DETAIL.csv','DENSE.csv','ROLL_SUMMARY.csv','ROLL_DETAIL.csv','READINESS.csv'}))),continue;end
 A=readtable(fullfile(d,'DETAIL.csv'),'TextType','char');
 U=readtable(fullfile(d,'DENSE.csv'),'TextType','char');
 S=readtable(fullfile(d,'ROLL_SUMMARY.csv'),'TextType','char');
 R=readtable(fullfile(d,'ROLL_DETAIL.csv'),'TextType','char');
 for h=[.025,.005],for scope={'CABLE_ONLY','ANGLES'},for f={'LOG','BOUNDARY','COUPLED'}
  if strcmp(f{1},'LOG'),q=ismember(A.Flight,{'HORIZONTAL25','ASCENT25','HORIZONTAL5'});else,q=strcmp(A.Flight,f{1});end
  q=q&A.H==h&strcmp(A.Scope,scope{1});q0=q&A.InitialOK==1;q1=q&A.Success==1;
  D(end+1,:)={n,h,scope{1},f{1},nnz(q),nnz(q0),nnz(q1),nnz(q1&A.QPCalls>0),nnz(q&A.QPCalls>0),nnz(q&~(A.Success==1))}; %#ok<AGROW>
 end,end,end
 controlled=startsWith(S.Branch,'ANGLES');critical=controlled&ismember(S.CaseID,[6,36]);acc=strcmp(U.Evaluation,'ACCEPTED');
 viol=U.CableBoundViolation|U.BodyBoundViolation|U.CableViolation|U.BodyViolation|U.PsiBoundViolation|U.PsiViolation|U.DiscreteTerminalViolation|U.DiscreteTerminalBoundViolation;
 J(end+1,:)={n,nnz(controlled),nnz(controlled&strcmp(S.Termination,'HORIZON')),nnz(critical),nnz(critical&strcmp(S.Termination,'HORIZON')),nnz(acc),nnz(acc&viol),nnz(acc&U.MinTension<=0)}; %#ok<AGROW>
 R.DecisionPlusKernelMs=R.DecisionMs+R.KernelMs;
 q=ismember(A.Flight,{'BOUNDARY','COUPLED'});stress{n}=A(q,{'Flight','Index','Scope','H','Success','QPCalls','DecisionMs','CableBuildMs','PruneMs','SolveMs'});
 for h=[.025,.005],for scope={'CABLE_ONLY','ANGLES','ROLL_ANGLES'},for kind={'NO_MOD','BOX_ONLY','ANGLE_QP','SOLVER_CALLED','FAIL'}
  if strcmp(scope{1},'ROLL_ANGLES'),X=R;q=X.H==h&startsWith(X.Branch,'ANGLES');ph={'DecisionMs','DecisionPlusKernelMs','KernelMs','CableBuildMs','BodyBuildMs','AggregateMs','PruneMs','SolveMs','CheckMs'};
  else,X=A;q=X.H==h&strcmp(X.Scope,scope{1});ph={'DecisionMs','CableBuildMs','BodyBuildMs','AggregateMs','PruneMs','SolveMs','CheckMs'};end
  if strcmp(kind{1},'SOLVER_CALLED'),q=q&X.QPCalls>0;else,q=q&strcmp(X.InputKind,kind{1});end
  for p=ph,x=X.(p{1});T(end+1,:)=[{n,h,scope{1},kind{1},p{1}},timrow131(x(q),X.H(q)),{nnz(x(q)>1)}];end %#ok<AGROW>
  q=q&X.QPCalls>0;if any(q),M(end+1,:)={n,h,scope{1},kind{1},nnz(q),median(X.FullConstraintRows(q)),median(X.QPConstraintRows(q)),max(X.QPConstraintRows(q))};end %#ok<AGROW>
 end,end,end
end
writetable(tab126(D,{'Subdivisions','H','Scope','Population','N','InitialOK','Success','SuccessfulQP','QPCalls','Failure'}),fullfile(work,'SUBDIVISION_SUCCESS.csv'));
writetable(tab126(T,{'Subdivisions','H','Scope','InputKind','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt','Over1ms'}),fullfile(work,'SUBDIVISION_TIMING.csv'));
writetable(tab126(M,{'Subdivisions','H','Scope','InputKind','N','MedianFullRows','MedianReducedRows','MaxReducedRows'}),fullfile(work,'SUBDIVISION_ROWS.csv'));
writetable(tab126(J,{'Subdivisions','ControlledTrials','Completed','CriticalTrials','CriticalCompleted','AcceptedDense','DenseViolations','AcceptedDenseNonpositiveTension'}),fullfile(work,'SUBDIVISION_ROLL.csv'));
% Same synthetic state and scope, not mode-specific success populations.
Kstress={};
if all(~cellfun(@isempty,stress([1,2,4])))
 good=[];
 for n=[1,2,4]
  X=stress{n};key=string(X.Flight)+"|"+string(X.Index)+"|"+string(X.Scope);g=key(X.Success==1&X.QPCalls>0);
  if n==1,good=g;else,good=intersect(good,g);end
 end
 for n=[1,2,4],for h=[.025,.005],for scope={'CABLE_ONLY','ANGLES'}
  X=stress{n};key=string(X.Flight)+"|"+string(X.Index)+"|"+string(X.Scope);q=ismember(key,good)&X.H==h&strcmp(X.Scope,scope{1});
  for phase={'DecisionMs','CableBuildMs','PruneMs','SolveMs'},x=X.(phase{1});Kstress(end+1,:)=[{n,h,scope{1},phase{1}},timrow131(x(q),X.H(q)),{nnz(x(q)>1)}];end %#ok<AGROW>
 end,end,end
end
writetable(tab126(Kstress,{'Subdivisions','H','Scope','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt','Over1ms'}),fullfile(work,'MATCHED_STRESS_TIMING.csv'));
% Pair exact state and repeat; common successful-QP set prevents comparing
% easier subsets selected by different designs. Keep failed cases separately.
p=fullfile(work,'N4','ROLL_MATCHED_DECISIONS.csv');K={};
if isfile(p)
 V=readtable(p,'TextType','char');key=string(V.CaseID)+"|"+string(V.Branch)+"|"+string(V.Step)+"|"+string(V.Repeat);
 good=key(V.Subdivisions==1&V.Success==1&V.QPCalls>0);good=intersect(good,key(V.Subdivisions==2&V.Success==1&V.QPCalls>0));good=intersect(good,key(V.Subdivisions==4&V.Success==1&V.QPCalls>0));
 for n=[1,2,4],for h=[.025,.005],for pop={'ALL_MATCHED','COMMON_SUCCESSFUL_QP','ALL_QP_CALLS'}
  q=V.Subdivisions==n&V.H==h;
  if strcmp(pop{1},'COMMON_SUCCESSFUL_QP'),q=q&ismember(key,good);elseif strcmp(pop{1},'ALL_QP_CALLS'),q=q&V.QPCalls>0;end
  for phase={'DecisionMs','CableBuildMs','PruneMs','SolveMs'},x=V.(phase{1});K(end+1,:)=[{n,h,pop{1},phase{1}},timrow131(x(q),V.H(q)),{nnz(x(q)>1)}];end %#ok<AGROW>
 end,end,end
end
writetable(tab126(K,{'Subdivisions','H','Population','Phase','N','MeanMs','MedianMs','P95Ms','P99Ms','MaxMs','Over3ms','OverActualDt','Over1ms'}),fullfile(work,'MATCHED_ROLL_TIMING.csv'));
end
