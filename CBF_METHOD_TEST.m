function report=CBF_METHOD_TEST()
% REV011 independent method research, not a commonization patch.
% Place at common_matlab root. Run CBF_METHOD_TEST. Only result ZIP remains.
% No INIT, DISPATCH, generated files, HLC or trajectory changes.
root=fileparts(mfilename('fullpath')); proj=root;
if ~isfolder(fullfile(proj,'model','substance','CBF_GENERATOR')),proj=fullfile(root,'project');end
g=fullfile(proj,'model','substance','CBF_GENERATOR');
assert(isfolder(g),'CBFMethod:Root','Place this file at common_matlab root');
oldpath=path;oldrng=rng;oldpwd=pwd;work=tempname;mkdir(work);
cleanup=onCleanup(@()finish(work,oldpath,oldrng,oldpwd)); %#ok<NASGU>
addpath(fullfile(g,'COMMON'),fullfile(g,'REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED'),'-begin');
assert(strcmp(which('CBF_COMMON_MODEL'),fullfile(g,'COMMON','CBF_COMMON_MODEL.m')),'CBFMethod:ModelPath');
assert(strcmp(which('CBF_REAL_D2T_JET'),fullfile(g,'REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED','CBF_REAL_D2T_JET.m')),'CBFMethod:JetPath');
rng(20261201,'twister');P=struct('m',.762,'mL',.14,'cableL',2,'gravity',9.81,'J',[.02237568;.02985236;.0480374],'dstx',0,'dsty',0);H=.025;
rows=cell(0,5); data=struct; logs={};
tests={ 'geometry','REV010 shifted and COM vs directional COM',@()geometry_test(P,H); ...
 'ct_joint','CT COM rows and whole-input-box feasibility',@()ct_test(P,H); ...
 'ct_shift','Fixed-plane shifted ellipsoid and cable fourth-order jets',@()shift_jet_test(P); ...
 'tube','REV010 ZOH tube vs independent ODE; mutation tests',@()tube_test(P,H); ...
 'dt_active','Real ZOH input optimization and active constraints',@()dt_active_test(P,H); ...
 'coordinate','R1 / tension / flatness consistency',@()coordinate_test(P); ...
 'iccbf','Raw-input ICCBF b2 and kink counterexample',@()iccbf_test(P); ...
 'backstepping','ROM authority / DRD and rectification blockers',@()rom_test(P); ...
 'invariant','R5 sampled nonlinear hover terminal set',@()invariant_test(P,H); ...
 'prediction','Multi-step tube with distinct held inputs',@()prediction_test(P,H)};
for k=1:size(tests,1)
 t=tic;name=tests{k,1};try
  d=tests{k,3}();data.(name)=d;status='PASS_CHECK';if ~d.passed,status='FAIL_CHECK';end
  rows(end+1,:)={name,tests{k,2},status,1000*toc(t),d.scope}; %#ok<AGROW>
  fprintf('%s %s\n',name,status);
 catch ME
  logs{end+1}=getReport(ME,'extended','hyperlinks','off'); %#ok<AGROW>
  rows(end+1,:)={name,tests{k,2},'ERROR',1000*toc(t),ME.message}; %#ok<AGROW>
  fprintf('%s ERROR: %s\n',name,ME.message);
 end
end
summary=cell2table(rows,'VariableNames',{'Method','Test','Status','Ms','Scope'});
report=struct('revision','REV011','summary',summary,'data',data,'P',P,'dt',H,'matlab',version,'globalSafetyCertified',false);
for nm=fieldnames(data)'
 a=data.(nm{1});if isfield(a,'cases'),writetable(a.cases,fullfile(work,[nm{1} '.csv']));end
end
writetable(summary,fullfile(work,'summary.csv'));save(fullfile(work,'report.mat'),'report','-v7');
fid=fopen(fullfile(work,'errors.txt'),'w');assert(fid>=0);for k=1:numel(logs),fprintf(fid,'%s\n\n',logs{k});end;fclose(fid);
fid=fopen(fullfile(work,'README.txt'),'w');fprintf(fid,['REV011. PASS_CHECK means only named check passed, including expected counterexamples.\n' ...
 'No global safety claim. R5 certificate is local, exact-model real-arithmetic conditional.\n' ...
 'Geometry tests use embedded REV010 descriptors, not registered production runtime.\n' ...
 'CT joint test covers geometry rows only, not a full controller. Tube tests use embedded REV010 evaluator and research variant.\n' ...
 'Unimplemented: full Backstepping, DRD, Rectified, ICCBF, tension controller, flatness controller, global backup/predictive filter.\n']);fclose(fid);
files=dir(work);files={files(~[files.isdir]).name};tmp=fullfile(root,'CBF_METHOD_TEST_RESULTS.zip');
if isfile(tmp),delete(tmp);end;zip(tmp,files,work);fprintf('Results: %s\n',tmp);disp(summary);
end
function finish(w,p,r,d)
cd(d);path(p);rng(r);if isfolder(w),rmdir(w,'s');end
end
function x=hover(P)
x=[1;0;0;0;zeros(3,1);0;0;2;zeros(3,1);0;0;-1;zeros(3,1)];
end
function x=sample(P,k)
x=hover(P);if k==1,return;end
 a=.25*randn(3,1);a=a*min(1,.28/max(norm(a),eps));x(1:4)=[sqrt(1-a'*a);a];x(5:7)=.5*randn(3,1);x(11:13)=.5*randn(3,1);
 th=.7*rand;az=2*pi*rand;x(14:16)=[sin(th)*cos(az);sin(th)*sin(az);-cos(th)];
 w=.7*randn(3,1);q=x(14:16);x(17:19)=w-q*(q'*w);
end
function p=obs(c,r)
p=struct('kind','sphere','center',c(:),'R',eye(3),'params',struct('radius',r));
end
function o=opts()
o=struct('substeps',12,'decay',4,'bodyDeg',40,'cableDeg',60,'bodyRatePenalty',.0105,'tensionMin',.05,'groundZ',0,'margin',1e-9);
end
function G=geometry(P)
G=CBF_COMMON_GEOMETRY(P);G.cableAxisShort=.2;G.cableAxisLong=P.cableL/2+.02;G.cableCenterFromLoad=.5;
end
function [mn,mx]=cone(n,deg)
% Exact extrema of n'*q on the closed downward unit cone.
a=acos(max(-1,min(1,-n(3))));b=deg*pi/180;
mx=cos(max(0,a-b));mn=-cos(max(0,pi-a-b));
end
function v=offset_min(n,c,deg)
[a,b]=cone(n,deg);v=min(c*a,c*b);
end
function d=directional_offset(n,P,G,deg)
f=P.m/(P.m+P.mL);L=P.cableL;
a=offset_min(n,(f-1)*L,deg);b=offset_min(n,f*L,deg);
d=[a-G.droneSafetyRadius;min(a,b)-G.cableSafetyRadius;b-G.loadSafetyRadius];
end
function r=geometry_test(P,H) %#ok<INUSD>
G=geometry(P);o=struct('cableEnabled',true,'cableDeg',60,'cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',.1);
s=shift_shapes(P,G,o);c=com_shapes(P,G,o);f=P.m/(P.m+P.mL);L=P.cableL;
minShift=inf;minCom=inf;minDir=inf;dirVsSphere=inf;ground=zeros(3,3);x=hover(P);pG=x(8:10)-f*L*x(14:16);
for k=1:1500
 th=pi/3*rand;az=2*pi*rand;q=[sin(th)*cos(az);sin(th)*sin(az);-cos(th)];n=randn(3,1);n=n/norm(n);pL=zeros(3,1);pG0=pL-f*L*q;
 % descriptor order: cable, drone, load; compare load / drone balls and true capsule
 trueMin=[min(n'*(pL-L*q),n'*pL)-G.cableSafetyRadius;n'*(pL-L*q)-G.droneSafetyRadius;n'*pL-G.loadSafetyRadius];
 for j=1:3
  aa=s(j);bb=c(j);a=n'*(pL-aa.fraction*L*q+aa.worldOffset)-sqrt(aa.short^2+(aa.long^2-aa.short^2)*(n'*q)^2);
  b=n'*(pL-bb.fraction*L*q+bb.worldOffset)-bb.short;
  % ID4 cable ellipse may not contain full *safety* capsule near endpoints; union with balls is a separate check.
  if j~=1,minShift=min(minShift,trueMin(j)-a);end
  if j~=1,minCom=min(minCom,trueMin(j)-b);end
 end
 dd=directional_offset(n,P,G,60);dd=dd([2 1 3]);minDir=min(minDir,min(trueMin-n'*pG0-dd));
 for j=1:3
  bb=c(j);old=n'*(pG0+bb.worldOffset)-bb.short;dirVsSphere=min(dirVsSphere,n'*pG0+dd(j)-old);
 end
end
n=[0;0;1];dd=directional_offset(n,P,G,60);dd=dd([2 1 3]);
for j=1:3
 aa=s(j);bb=c(j);q=x(14:16);ground(j,:)=[n'*(x(8:10)-aa.fraction*L*q+aa.worldOffset)-aa.long,n'*(pG+bb.worldOffset)-bb.short,n'*pG+dd(j)];
end
r=struct('passed',min([minShift,minCom,minDir])>=-1e-10,'scope','Support inequalities (finite probes); full capsule directional analytic bound; old cable ellipse endpoints excluded from individual-ball tests','minShift',minShift,'minCom',minCom,'minDirectional',minDir,'minDirectionalImprovement',dirVsSphere,'ground',ground,'groundOrder',{{'cable','drone','load'}});
r.cases=table({'cable';'drone';'load'},ground(:,1),ground(:,2),ground(:,3),'VariableNames',{'Body','Shifted','COMSphere','COMDirectional'});
end
function h=ct_rows(x,T,Td,w,P,n,offset)
J=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);X=J.stateTaylor;f=P.m/(P.m+P.mL);
z=n'*(X(8:10,:)-f*P.cableL*X(14:16,:));z(1)=z(1)+offset;
% coefficients are ordinary Taylor coefficients; (D+lambda_i) recursion.
h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for i=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(i)*z(1:end-1);h(i+1)=z(1);end
end
function r=ct_test(P,H)
G=geometry(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,8);maxErr=0;
for k=1:20
 x=sample(P,k);if k<=5,x=hover(P);x(11:13)=[.25*k;0;0];end
 n=[-1;0;0];if k>5,n=randn(3,1);n=n/norm(n);end
 d=directional_offset(n,P,G,60);f=P.m/(P.m+P.mL);pG=x(8:10)-f*P.cableL*x(14:16);
 % Set 3 positive but close clearances; all share same normal. Add ground.
 N=[repmat(n,1,3),repmat([0;0;1],1,3)];off=[(.03*k-n'*pG)*ones(3,1);directional_offset([0;0;1],P,G,60)];
 % first three offsets imply specified synthetic fixed-plane clearances,
 % not a single obstacle geometry. record as a feasibility stress test.
 A=zeros(6,3);b=zeros(6,1);lower=zeros(6,4);w=[123;.3;-.6];
 for j=1:6
  a=ct_rows(x,mg,0,zeros(3,1),P,N(:,j),off(j));b(j)=a(5);lower(j,:)=a(1:4);
  for l=1:3,e=zeros(3,1);e(l)=1;v=ct_rows(x,mg,0,e,P,N(:,j),off(j));A(j,l)=v(5)-a(5);end
  v=ct_rows(x,mg,0,w,P,N(:,j),off(j));maxErr=max(maxErr,abs(v(5)-b(j)-A(j,:)*w)/(1+abs(v(5))));
 end
 % Physical Bernstein box for constant ddT, zero initial Tdot.
 lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];
 rho=NaN;u=nan(3,1);flag=NaN;scale=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));
 if exist('linprog','file')==2
  % normalized physical input coordinates prevent scale-induced conditioning.
  S=diag(max(abs(lo),abs(hi)));AA=A*S;
  [v,~,flag]=linprog([0;0;0;-1],[-AA./scale,ones(6,1)],b./scale,[],[],[lo./diag(S);-Inf],[hi./diag(S);Inf],optimoptions('linprog','Display','none'));
  if flag>0,rho=v(4);u=S*v(1:3);end
 end
 rows(end+1,:)={k,min(lower,[],'all'),min(b),min(vecnorm(A,2,2)),rho,flag,norm(u(2:3)),min(A*u+b)}; %#ok<AGROW>
end
r=struct('passed',maxErr<1e-7,'scope','CT geometric rows only; not full angle/tension QP or intersample proof','affineError',maxErr,'cases',cell2table(rows,'VariableNames',{'Case','LowerMin','NominalLastMin','MinRowNorm','JointMargin','LPFlag','TorqueNorm','AppliedLastMin'}));
end
function [z,be]=blockerr(a,b)
z=a-b;be=[norm(z(1:4));norm(z(5:7));norm(z(8:10));norm(z(11:13));norm(z(14:16));norm(z(17:19))];
end
function r=tube_test(P,H)
o=opts();mg=(P.m+P.mL)*P.gravity;rows=cell(0,10);bad=false;accepted=0;
for k=1:40
 x=sample(P,k);u=[mg+4*(2*rand-1);.8*(2*rand(3,1)-1)];p=obs([4;0;3],.4);
 if k==1,u=[mg;0;0;0];end
 if k==2,x=hover(P);u=[21;0;0;0];end
 if k==3,x=hover(P);u=[mg;1.1;0;0];end
 if k==4,x=hover(P);p=obs(x(8:10),.4);end
 if k==5,x=hover(P);x(11)=1.5;p=obs([.98;0;2],.4);end
 t=tic;a=rev010_tube(x,u,P,H,p,o);ms=1000*toc(t);b=research_tube(x,u,P,H,p,o,zeros(6,1),true);
 ok=all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1]);ee=NaN;iv=NaN;ev=NaN;
 if a.tubeValid
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,H,101),x,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,e]=blockerr(X(end,:)',a.endCenter);ee=max(e-a.endRadius);
  vals=zeros(size(X,1),numel(a.names));for j=1:size(X,1),vals(j,:)=gaps(X(j,:)',zeros(6,1),u,P,CBF_COMMON_GEOMETRY(P),a.planes,o)';end
  iv=min(min(vals,[],1)'-a.intervalLower);ev=min(vals(end,:)'-a.terminalLower);
  bad=bad||ee>1e-8||iv<-1e-8||ev<-1e-8;
 end
 if b.passed,accepted=accepted+1;end
 if ~ok||k==4,bad=bad||b.passed;end
 rows(end+1,:)={k,ok,a.passed,b.passed,a.tubeValid,ee,iv,ev,ms,min(a.residual)}; %#ok<AGROW>
end
r=struct('passed',~bad&&accepted>0,'scope','REV010 evaluator alone not input gate; research variant adds gate; finite independent ODE tests','cases',cell2table(rows,'VariableNames',{'Case','InputBox','OldEvaluatorPassed','NewEvaluatorPassed','TubeValid','EndErrorExcess','IntervalGapExcess','EndGapExcess','EvalMs','MinResidual'}));
end
function [F,q,B,b3,Bt]=force_data(x,T,P)
[~,a]=CBF_COMMON_MODEL(x,[T;0;0;0],P);b3=a.b3;q=x(14:16);v=x(1:4);s=v(1);z=v(2:4);R=(s*s-z'*z)*eye(3)+2*z*z'+2*s*[0 -z(3) z(2);z(3) 0 -z(1);-z(2) z(1) 0];Bt=[-R(:,2)/P.J(1),R(:,1)/P.J(2)];B=[b3,T*Bt];F=T*b3;
end
function r=coordinate_test(P)
err=0;minsv=inf;minsv6=inf;minT=inf;M=P.m+P.mL;L=P.cableL;T=M*P.gravity;
for k=1:100
 x=sample(P,k);[F,q,B,b3,Bt]=force_data(x,T,P);[dx,a]=CBF_COMMON_MODEL(x,[T;0;0;0],P);qd=a.pTdot;qdd=cross(dx(17:19),q)+cross(x(17:19),qd);
 eta=(P.m*L*(qd'*qd)-q'*F)/M;Frec=M*(a.aLoad+[0;0;P.gravity])-P.m*L*qdd;
 Trec=(P.m*L*(qd'*qd)-M*eta)/(q'*b3);qrec=-(a.aLoad+[0;0;P.gravity])/eta;
 err=max(err,max([norm(F-Frec),abs(T-Trec),norm(q-qrec)]));E=null(q');D=[-q'/M;-E'/(P.m*L)]*B;minsv=min(minsv,min(svd(D)));
 C=-T/(P.m*L)*(eye(3)-b3*q'/(q'*b3))*Bt;B6=[-q,-eta*C];minsv6=min(minsv6,min(svd(B6)));minT=min(minT,eta*P.mL);
end
r=struct('passed',err<1e-9&&minsv>0&&minsv6>0&&minT>0,'scope','R1 exact coordinate and flatness acceleration/force reconstruction; tension 6 coefficient rank; no controller','maxError',err,'minSingularR1',minsv,'minSingularTension6',minsv6,'minTension',minT);
end
function b=icb2(x,n,c,P)
% b0=n'*p-c, b1=n'*v+lambda0*b0. exact inf over raw thrust box.
M=P.m+P.mL;L=P.cableL;[~,a]=CBF_COMMON_MODEL(x,zeros(4,1),P);h=n'*x(8:10)-c;v=n'*x(11:13);q=x(14:16);b0=h;b1=v+2*h;
D=(n'*q)*(q'*a.b3)/M;b2=n'*a.aLoad+2*v+4*b1+min(0,20*D);b=[b0;b1;b2];
end
function r=iccbf_test(P)
x=hover(P);n=[1;0;0];h=.3;c=-h;err=0;
for k=1:100
 z=sample(P,k);b=icb2(z,n,c,P);vv=zeros(21,1);for j=0:20,[~,a]=CBF_COMMON_MODEL(z,[j;0;0;0],P);vv(j+1)=n'*a.aLoad+2*n'*z(11:13)+4*b(2);end;err=max(err,abs(b(3)-min(vv)));
end
e=1e-6;xp=x;xm=x;xp(14:16)=[e;0;-sqrt(1-e^2)];xm(14:16)=[-e;0;-sqrt(1-e^2)];b=icb2(x,n,c,P);bp=icb2(xp,n,c,P);bm=icb2(xm,n,c,P);left=(b(3)-bm(3))/e;right=(bp(3)-b(3))/e;
r=struct('passed',err<1e-10&&abs(left-right)>1,'scope','Exact raw-input b2; EXPECTED kink at n*q=0 prohibits naive smooth recursive Lie derivatives','maxInfError',err,'leftDerivative',left,'rightDerivative',right);
end
function r=rom_test(P)
x=hover(P);q=x(14:16);n=[1;0;0];M=P.m+P.mL;L=P.cableL;h=.1;x(11)=-1;
% H1 = n*v + 2 h, derivative+4H1: F coefficient exactly zero at horizontal hover.
A=(n'*q)*q'/M;b=-P.gravity*n(3)-P.m*L/M*(n'*q)*norm(cross(x(17:19),q))^2+2*n'*x(11:13)+4*(n'*x(11:13)+2*h);
% Even unrestricted F cannot repair this particular HOCBF condition.
r=struct('passed',norm(A)<1e-12&&b<0,'scope','EXPECTED counterexample: naive ROM distance/velocity CBF not valid on geometric safe set; Backstepping/DRD require a different certified H0; Rectified must check drift at degeneracy','h',h,'H1',n'*x(11:13)+2*h,'forceRow',A,'lastDrift',b);
end

function sh=shift_shapes(P,G,o)
% Generated descriptor: center=pL-fraction*L*q+worldOffset.
sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{},'worldOffset',{});
if o.cableObstacleEnabled,sh(end+1)=shift_shapes_mk('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE',zeros(3,1));end
if o.droneSphereEnabled,sh(end+1)=shift_shapes_mk('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY',zeros(3,1));end
if o.loadSphereEnabled
    s=o.offset;r=G.loadSafetyRadius;assert(s>0&&s<P.cableL&&r>0,'CBFGeometry:Shift');
    sh(end+1)=shift_shapes_mk('LOAD_PROTECT_ELLIPSOID',s/P.cableL,sqrt(r*(r+s)),r+s,'GROUND_LOAD',zeros(3,1));
end
end
function s=shift_shapes_mk(t,f,b,a,g,v)
s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g,'worldOffset',v);
end

function sh=com_shapes(P,G,o)
% Generated descriptor: center=pL-fraction*L*q+worldOffset.
sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{},'worldOffset',{});
% Fixed-orientation envelopes relative to system COM. For any q in
% the configured downward cone, ||q+e3||<=2 sin(theta/2).
% Cable uses its circumscribed sphere; conservative but exact containment.
assert(o.cableEnabled && o.cableDeg>0 && o.cableDeg<90,'CBFGeometry:ConeRequired');
f=P.m/(P.m+P.mL);L=P.cableL;d=2*sind(o.cableDeg/2);
if o.cableObstacleEnabled,sh(end+1)=env('COM_CABLE',G.cableCenterFromLoad,G.cableAxisLong,'GROUND_CABLE',f,L,d);end
if o.droneSphereEnabled,sh(end+1)=env('COM_DRONE',1,G.droneSafetyRadius,'GROUND_BODY',f,L,d);end
if o.loadSphereEnabled,sh(end+1)=env('COM_LOAD',0,G.loadSafetyRadius,'GROUND_LOAD',f,L,d);end
end
function s=com_shapes_mk(t,f,b,a,g,v)
s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g,'worldOffset',v);
end
function s=env(t,f0,r,g,f,L,d)
c=(f-f0)*L;rr=r+abs(c)*d;s=com_shapes_mk(t,f,rr,rr,g,[0;0;-c]);
end

function out=rev010_tube(x,u,P,dt,parts,opt)
% One-step barrier decay and full interval enclosure, real-arithmetic proof.
% Block radii: quaternion, omega, load p, load v, cable q, cable omega.
% Exact quaternion and q are unit; numerical centers projected to unit.
% Obstacles static during hold. No estimator or numerical roundoff proof.
N=opt.substeps;h=dt/N;z=x(:);u=u(:);r0=zeros(6,1);
assert(abs(norm(z(1:4))-1)<1e-10 && abs(norm(z(14:16))-1)<1e-10,'CBFDT:UnitState');
assert(P.m>0 && P.mL>0 && P.cableL>0 && P.gravity>0 && all(P.J>0),'CBFDT:Parameters');
z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=blocknorm(z-x(:));
G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(z,P,G,parts,opt);
[g0,names]=gaps(z,r0,u,P,G,planes,opt);ng=numel(g0);
% Last row is tension (input-dependent): enforce positivity, no decay.
stateRows=1:ng-1;target=zeros(ng,1);target(stateRows)=exp(-opt.decay*dt)*g0(stateRows);
minTube=inf(ng,1);valid=true;maxRadius=zeros(6,1);
for k=1:N
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 % Find a verified supersolution of the first-exit tube inequality.
 for it=1:18
  need=r0+h*(v+variation(z,u,P,r))+1e-12;
  if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<r0+h*(v+variation(z,u,P,r))+1e-12)
  valid=false;break
 end
 minTube=min(minTube,gaps(z,r,u,P,G,planes,opt));maxRadius=max(maxRadius,r);
 % Integrate error of derivative relative to f(z); exact solution exists in tube.
 r0=r0+h*variation(z,u,P,r);zn=z+h*f;
 a=zn(1:4);q=zn(14:16);if min(norm(a),norm(q))<1e-12,valid=false;break;end
 zn(1:4)=a/norm(a);zn(14:16)=q/norm(q);
 r0=r0+blocknorm(zn-(z+h*f));z=zn;
end
if valid
 gEnd=gaps(z,r0,u,P,G,planes,opt);res=[g0;minTube;gEnd-target]-opt.margin;
else
 gEnd=-1e6*ones(ng,1);res=-1e6*ones(3*ng,1);
end
out=struct('residual',res,'initial',g0,'intervalLower',minTube,'terminalLower',gEnd, ...
 'terminalTarget',target,'names',{names},'tubeValid',valid,'endCenter',z,'endRadius',r0, ...
 'maxRadius',maxRadius,'planes',{planes},'passed',valid&&all(res>=0),'recursiveFeasible',false);
end
function v=blocknorm(x)
v=[norm(x(1:4));norm(x(5:7));norm(x(8:10));norm(x(11:13));norm(x(14:16));norm(x(17:19))];
end
function D=variation(z,u,P,r)
% Difference of exact vector field at any unit state in block ball and center.
[~,a]=CBF_COMMON_MODEL(z,u,P);q=z(14:16);w=z(5:7);wc=z(17:19);T=abs(u(1));M=P.m+P.mL;L=P.cableL;
% ||b3(Q)-b3(Qc)|| <= 2||Q-Qc|| for unit quaternions.
db=2*r(1);dqdot=r(6)+norm(wc)*r(5);
S=u(1)*dot(q,a.b3)-P.m*L*dot(a.pTdot,a.pTdot);
dS=T*(r(5)+db)+P.m*L*(2*norm(a.pTdot)+dqdot)*dqdot;
D=[.5*(r(2)+norm(w)*r(1)); ...
 (max(P.J)-min(P.J))/min(P.J)*(2*norm(w)+r(2))*r(2); ...
 r(4);(dS+abs(S)*r(5))/M;dqdot;T/(P.m*L)*(r(5)+db)];
end
function planes=makeplanes(z,P,G,parts,opt)
q=z(14:16);pL=z(8:10);pQ=pL-P.cableL*q;pc=[pQ,(pQ+pL)/2,pL];
planes=struct('n',{},'c',{},'support',{},'body',{},'name',{});
for j=1:numel(parts)
 a=parts(j);c=a.center(:);assert(numel(c)==3&&all(isfinite(c)),'CBFDT:ObstacleCenter');
 switch char(a.kind)
 case 'sphere',ax=repmat(a.params.radius,3,1);R=eye(3);
 case 'ellipsoid',ax=a.params.axes(:);R=a.R;
 otherwise,error('CBFDT:ObstacleKind','Unsupported obstacle kind');
 end
 assert(numel(ax)==3&&all(isfinite(ax))&&all(ax>0)&&isequal(size(R),[3 3])&&all(isfinite(R(:)))&&norm(R'*R-eye(3),'fro')<1e-8,'CBFDT:ObstacleShape');
 for b=1:3
  pt=pc(:,b);if b==2,t=min(1,max(0,dot(c-pQ,pL-pQ)/P.cableL^2));pt=pQ+t*(pL-pQ);end
  n=pt-c;if norm(n)<1e-12,n=[1;0;0];else,n=n/norm(n);end
  planes(end+1)=struct('n',n,'c',c,'support',norm(ax.*(R'*n)),'body',b,'name',sprintf('OBS%d_BODY%d',j,b)); %#ok<AGROW>
 end
end
for b=1:3,planes(end+1)=struct('n',[0;0;1],'c',[0;0;opt.groundZ],'support',0,'body',b,'name',sprintf('GROUND%d',b));end
end
function [v,names]=gaps(z,r,u,P,G,planes,opt)
[~,a]=CBF_COMMON_MODEL(z,u,P);q=z(14:16);L=P.cableL;w=z(5:7);wc=z(17:19);v=zeros(numel(planes)+3,1);names=cell(size(v));
for j=1:numel(planes)
 p=planes(j);n=p.n;dL=dot(n,a.pLoad-p.c)-r(3);dQ=dot(n,a.pDrone-p.c)-r(3)-L*r(5);
 switch p.body
 case 1,v(j)=dQ-G.droneSafetyRadius-p.support;
 case 2,v(j)=min(dL,dQ)-G.cableSafetyRadius-p.support;
 case 3,v(j)=dL-G.loadSafetyRadius-p.support;
 end
 names{j}=p.name;
end
% State-only energy-like barriers imply pure angle bounds.
k=numel(planes);cl=P.m*L/(2*(P.m+P.mL)*P.gravity);dqdot=r(6)+norm(wc)*r(5);
v(k+1)=a.b3(3)-2*r(1)-cosd(opt.bodyDeg)-opt.bodyRatePenalty*(norm(w(1:2))+r(2))^2;
v(k+2)=-q(3)-r(5)-cosd(opt.cableDeg)-cl*(norm(a.pTdot)+dqdot)^2;
% Tension lower: centripetal term nonnegative; retain certified lower square.
v(k+3)=P.mL/(P.m+P.mL)*(P.m*L*max(0,norm(a.pTdot)-dqdot)^2-u(1)*(dot(q,a.b3)+r(5)+2*r(1)))-opt.tensionMin;
names(k+1:k+3)={'BODY_ENERGY';'CABLE_ENERGY';'TENSION'};
end

function out=research_tube(x,u,P,dt,parts,opt,initialRadius,doDecay)
% Same real-arithmetic tube inequality as REV010. Accept a certified initial
% block radius for concatenating distinct ZOH intervals. Do not reset error.
% Bound inputs here as well as in an eventual optimizer; fail closed.
x=x(:);u=u(:);initialRadius=initialRadius(:);assert(numel(initialRadius)==6&&all(isfinite(initialRadius))&&all(initialRadius>=0));
assert(numel(u)==4&&all(isfinite(u))&&dt>0&&opt.substeps>=1&&mod(opt.substeps,1)==0);
if any(u<[0;-1;-1;-1])||any(u>[20;1;1;1])
 out=struct('passed',false,'tubeValid',false,'status','INPUT_BOX_REJECTED','residual',-ones(3*(3*numel(parts)+6),1));return
end
assert(abs(norm(x(1:4))-1)<1e-10&&abs(norm(x(14:16))-1)<1e-10,'CBFMethod:UnitCenter');
assert(P.m>0&&P.mL>0&&P.cableL>0&&P.gravity>0&&all(P.J>0));
N=opt.substeps;h=dt/N;z=x;z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=initialRadius+blocknorm(z-x);
G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(z,P,G,parts,opt);[g0,names]=gaps(z,r0,u,P,G,planes,opt);ng=numel(g0);
target=zeros(ng,1);
if doDecay
 % For uncertain initial states use an upper bound on the same fixed-plane
 % gap, not a lower bound. Quadratic rate penalties have symmetric upper
 % deviation bounded by their one-sided lower deviation.
 gc=gaps(z,zeros(6,1),u,P,G,planes,opt);upper=2*gc-g0;
 target(1:ng-1)=exp(-opt.decay*dt)*upper(1:ng-1);
end
minTube=inf(ng,1);maxRadius=zeros(6,1);valid=true;
for k=1:N
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 for it=1:18
  need=r0+h*(v+variation(z,u,P,r))+1e-12;
  if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<r0+h*(v+variation(z,u,P,r))+1e-12),valid=false;break;end
 minTube=min(minTube,gaps(z,r,u,P,G,planes,opt));maxRadius=max(maxRadius,r);
 r0=r0+h*variation(z,u,P,r);zn=z+h*f;
 if min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,valid=false;break;end
 zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));
 r0=r0+blocknorm(zn-(z+h*f));z=zn;
end
if valid,gEnd=gaps(z,r0,u,P,G,planes,opt);res=[g0;minTube;gEnd-target]-opt.margin;
else,gEnd=-1e6*ones(ng,1);res=-1e6*ones(3*ng,1);end
out=struct('residual',res,'initial',g0,'intervalLower',minTube,'terminalLower',gEnd,'terminalTarget',target,'names',{names},'tubeValid',valid,'endCenter',z,'endRadius',r0,'maxRadius',maxRadius,'planes',{planes},'passed',valid&&all(res>=0),'recursiveFeasible',false);
end

function [A,B]=hover_linear(P)
% Reduced 16-dimensional chart: attitude vector, body omega, load position,
% load velocity, cable xy, cable angular velocity xy; physical wc*q=0.
A=zeros(16);B=zeros(16,4);M=P.m+P.mL;T=M*P.gravity;
A(1:3,4:6)=.5*eye(3);A(7:9,10:12)=eye(3);A(10:11,13:14)=-P.gravity*eye(2);
B(12,1)=1/M;B(4:6,2:4)=diag(1./P.J);
J2=[0 -1;1 0];A(13:14,15:16)=J2;A(15:16,1:2)=2*T/(P.m*P.cableL)*eye(2);A(15:16,13:14)=T/(P.m*P.cableL)*J2;
end
function x=unchart(z,p)
a=z(1:3);q=z(13:14);c=z(15:16);assert(norm(a)<1&&norm(q)<1);
qz=-sqrt(1-q'*q);x=[sqrt(1-a'*a);a;z(4:6);p+z(7:9);z(10:12);q;qz;c;-q'*c/qz];
end
function z=chart(x,p)
z=[x(2:4);x(5:7);x(8:10)-p;x(11:13);x(14:15);x(17:18)];
end
function f=chart_rhs(z,u,P,p)
d=CBF_COMMON_MODEL(unchart(z,p),u,P);f=[d(2:4);d(5:7);d(8:10);d(11:13);d(14:15);d(17:18)];
end
function [K,S]=riccati(Ad,Bd)
Q=diag([4*ones(1,3),.5*ones(1,3),4*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);R=diag([.2 1 1 1]);
if exist('dlqr','file')==2
 [K,S]=dlqr(Ad,Bd,Q,R);K=-K;
else
 S=Q;
 for k=1:30000
  N=Q+Ad'*S*Ad-Ad'*S*Bd*((R+Bd'*S*Bd)\(Bd'*S*Ad));N=(N+N')/2;
  if norm(N-S,'fro')<=1e-12*(1+norm(S,'fro')),S=N;break;end
  S=N;
 end
 K=-(R+Bd'*S*Bd)\(Bd'*S*Ad);
end
S=(S+S')/2;
end
function c=local_set(P,H,p)
% Conditional analytic invariant set under actual ZOH feedback u=u0+K*z_k.
% Not a grid certificate. The bound applies to all states in the chart ball.
assert(P.dstx==0&&P.dsty==0,'CBFMethod:DisturbanceUnsupported');
[A,B]=hover_linear(P);M=P.m+P.mL;T=M*P.gravity;L=P.cableL;
E=expm([A B;zeros(4,20)]*H);Ad=E(1:16,1:16);Bd=E(1:16,17:20);[K,S]=riccati(Ad,Bd);C=chol(S);Ci=C\eye(16);D=Ad+Bd*K;
con=norm(C*D*Ci,2);assert(con<1,'CBFMethod:NoContraction');Ap=C*A*Ci;mu=max(eig((Ap+Ap')/2));ex=exp(H*max(0,mu));beta=1+H*ex*norm(C*(A+B*K)*Ci,2);bTube=beta+.1;
idx={1:3,4:6,7:9,10:12,13:14,15:16};k=zeros(6,1);for j=1:6,k(j)=bTube*norm(Ci(idx{j},:),2);end
kg=vecnorm(K*Ci,2,2);a=k(1);w=k(2);q=k(5);wc=k(6);U=kg(1);
% Bound each residual block by coeff*s^2, for ||C z(t)||<=bTube*s,
% initial norm s, chart |a|,|q_xy|<=.5, admissible T<=20.
coef=[.75*a*w; (max(P.J)-min(P.J))/min(P.J)*w*w;0; ...
 P.gravity*q*q+2*U*q/M+(40*(q+a)^2+4*P.m*L*wc*wc)/M; ...
 1.5*q*wc; (20*(3*a*a+q*q+4*q*a)+2*U*(q+a))/(P.m*L)];
Cnl=0;for j=1:6,Cnl=Cnl+norm(C(:,idx{j}),2)*coef(j);end
 gain=H*ex*Cnl;
% Strict first-exit and contraction; chart and physical input box.
limits=[(bTube-beta)/max(gain,eps);(1-con)/max(gain,eps);.5/a;.5/q;min(T,20-T)/max(U,eps);1./max(kg(2:4),eps)];
assert(T>0&&T<20);R=.5*min(limits);G=CBF_COMMON_GEOMETRY(P);o=opts();
% Physical geometry along entire tube, static obstacle in a halfspace x=3.6.
% All hover centers share x=0, use n=[-1;0;0] for sphere [4,0,3], r=.4.
for i=1:30
 tlo=T-U*R;bb=1-2*(a*R)^2-cosd(o.bodyDeg)-o.bodyRatePenalty*(w*R)^2;
 cl=P.m*L/(2*M*P.gravity);ee=1-(q*R)^2-cosd(o.cableDeg)-cl*(2*wc*R)^2;
 ten=P.mL/M*tlo*(1-2*((a+q)*R)^2)-o.tensionMin;
 dispL=k(3)*R;dispQ=dispL+2*L*q*R;
 ground=min([p(3)-dispL-G.loadSafetyRadius,p(3)+L-dispQ-G.droneSafetyRadius,p(3)-max(dispL,dispQ)-G.cableSafetyRadius]);
 side=3.6-max([dispL+G.loadSafetyRadius,dispQ+G.droneSafetyRadius,max(dispL,dispQ)+G.cableSafetyRadius]);
 if min([bb,ee,ten,ground,side])>0,break;end;R=R/2;
end
passed=R>0&&min([bb,ee,ten,ground,side])>0&&con+gain*R<1&&beta+gain*R<bTube;
c=struct('passed',passed,'R',R,'S',S,'C',C,'K',K,'u0',[T;0;0;0],'p',p,'A',A,'B',B,'Ad',Ad,'Bd',Bd,'contractionLinear',con,'contractionBound',con+gain*R,'beta',beta,'tubeFactor',bTube,'nonlinearGain',gain,'blockFactors',k,'inputFactors',kg,'positionRadius',R*norm(Ci(7:9,:),2),'margins',[bb,ee,ten,ground,side]);
end
function r=invariant_test(P,H)
rows=cell(0,9);sets=cell(3,1);bad=false;
for m=1:3
 Q=P;masses=[.01 .14 .30];Q.mL=masses(m);p=[0;0;2];c=local_set(Q,H,p);sets{m}=c;
 % Verify linearization against the exact source (not used for proof).
 J=zeros(16,16);U=zeros(16,4);d=1e-6;
 for i=1:16,z=zeros(16,1);z(i)=d;J(:,i)=(chart_rhs(z,c.u0,Q,p)-chart_rhs(-z,c.u0,Q,p))/(2*d);end
 for i=1:4,u=zeros(4,1);u(i)=d;U(:,i)=(chart_rhs(zeros(16,1),c.u0+u,Q,p)-chart_rhs(zeros(16,1),c.u0-u,Q,p))/(2*d);end
 err=max(norm(J-c.A,inf),norm(U-c.B,inf));worst=0;maxTube=0;
 for i=1:12
  z=randn(16,1);z=c.C\(z/norm(z))*c.R;u=c.u0+c.K*z;x=unchart(z,p);
  [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,Q),linspace(0,H,21),x,odeset('RelTol',1e-10,'AbsTol',1e-14));
  ratio=zeros(size(X,1),1);for j=1:size(X,1),ratio(j)=norm(c.C*chart(X(j,:)',p))/c.R;end
  worst=max(worst,ratio(end));maxTube=max(maxTube,max(ratio));
  bad=bad||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);
 end
 bad=bad||~c.passed||err>1e-7||worst>c.contractionBound+1e-5||maxTube>c.tubeFactor+1e-5;
 rows(end+1,:)={Q.mL,c.R,c.positionRadius,c.contractionLinear,c.contractionBound,worst,maxTube,err,min(c.margins)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Analytic local R5 invariant ellipsoid on physical wc*q=0 chart, zero disturbance, specified static environment, real arithmetic; not a usable global obstacle set; sample ODE cross-check','sets',{sets},'cases',cell2table(rows,'VariableNames',{'LoadMass','MetricRadius','PositionOuterRadiusM','LinearContraction','ProvedContractionBound','ODEEndRatio','ODEMaxRatio','LinearizationError','MinSafetyMargin'}));
end
function r=prediction_test(P,H)
% Future inputs intentionally differ. Propagate certified block radius;
% exact state feedback is not falsely simulated by resetting center error.
o=opts();x=hover(P);p=obs([4;0;3],.4);mg=(P.m+P.mL)*P.gravity;
U=[mg mg+.2 mg-.1 mg;0 .01 -.02 0;0 -.015 .01 .01;0 0 .005 0];
z=x;rad=zeros(6,1);actual=x;rows=cell(0,6);ok=true;
for i=1:size(U,2)
 u=U(:,i);b=research_tube(z,u,P,H,p,o,rad,false);
 if ~b.tubeValid,ok=false;rows(end+1,:)={i,false,NaN,NaN,NaN,NaN};break;end
 [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,P),[0 H],actual,odeset('RelTol',1e-11,'AbsTol',1e-13));actual=X(end,:)';[~,be]=blockerr(actual,b.endCenter);e=max(be-b.endRadius);
 ok=ok&&b.passed&&e<=1e-8;rows(end+1,:)={i,b.passed,max(rad),max(b.endRadius),e,min(b.residual)}; %#ok<AGROW>
 z=b.endCenter;rad=b.endRadius;
end
c=local_set(P,H,[0;0;2]);upper=norm(c.C*chart(z,c.p));ix={1:3,4:6,7:9,10:12,13:14,15:16};for j=1:6,upper=upper+norm(c.C(:,ix{j}),2)*rad(j);end
r=struct('passed',ok,'scope','Finite multi-step open-loop candidate, distinct input sequence with propagated error; terminal inclusion evaluated but NOT required for test pass; not backup or recursive predictive filter','inputs',U,'terminalUpper',upper,'terminalRadius',c.R,'terminalContained',ok&&upper<=c.R&&z(1)>rad(1)&&z(16)<-rad(5),'cases',cell2table(rows,'VariableNames',{'Step','IntervalPassed','InitialRadiusMax','EndRadiusMax','EndErrorExcess','MinResidual'}));
end

function r=dt_active_test(P,H)
% Actual 4-variable bounded nonlinear optimization, not registered as a method.
% All final candidates reevaluated; solver convergence is distinct from safety.
o=opts();mg=(P.m+P.mL)*P.gravity;xf=hover(P);xt=xf;xt(1:4)=[cosd(39/2);0;sind(39/2);0];
xc=xf;xc(11)=1.5;xs=xf;xs(14:16)=[sind(45);0;-cosd(45)];xs(17:19)=[0;-.6;0];
far=obs([4;0;3],.4);near=obs([.98;0;2],.4);two=[obs([1.15;0;3],.4),obs([0;1.15;2],.4)];
sc={'tilt_torque',xt,[mg;0;1;0],far;'zero_thrust',xf,[0;0;0;0],far; ...
    'high_torque',xf,[mg;1;-1;0],far;'load_approach',xc,[mg;0;0;0],near; ...
    'two_obstacles_swing',xs,[mg;.7;-.7;0],two};
rows=cell(0,14);details=cell(size(sc,1),1);bad=false;lo=[0;-1;-1;-1];hi=[20;1;1;1];weights=[.1;1;1;1];nMod=0;nTorque=0;
for i=1:size(sc,1)
 x=sc{i,2};nom=sc{i,3};p=sc{i,4};fun=@(v)research_tube(x,v,P,H,p,o,zeros(6,1),true);objective=@(v)sum((weights.*(v-nom)).^2);
 t=tic;a=fun(nom);best=[];bestJ=inf;bestCert=[];flag=NaN;solved=false;solverErr='';
 % Deterministic candidates, not domain restriction. Optimizer may search entire box.
 seeds=[nom,[mg;0;0;0],[mg;0;-1;0],[mg;-1;0;0]];
 for j=1:size(seeds,2)
  v=seeds(:,j);b=fun(v);if b.passed&&objective(v)<bestJ,best=v;bestJ=objective(v);bestCert=b;end
 end
 if ~a.passed&&exist('fmincon','file')==2
  start=nom;if ~isempty(best),start=best;end
  try
   solved=true;[v,~,flag]=fmincon(objective,start,[],[],[],[],lo,hi,@(v)tube_nlc(fun,v),optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',35,'ConstraintTolerance',1e-10));
   v=min(max(v,lo),hi);b=fun(v);if b.passed&&objective(v)<bestJ,best=v;bestJ=objective(v);bestCert=b;end
  catch ME,solverErr=ME.message;
  end
 end
 ms=1000*toc(t);success=~isempty(best);mod=false;torque=NaN;T=NaN;err=NaN;gap=NaN;res=NaN;
 if success
  b=fun(best);mod=norm(best-nom)>1e-8;torque=norm(best(2:4)-nom(2:4));T=best(1);res=min(b.residual);nMod=nMod+mod;nTorque=nTorque+(torque>1e-8);
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,best,P),linspace(0,H,101),x,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,be]=blockerr(X(end,:)',b.endCenter);err=max(be-b.endRadius);
  vv=zeros(size(X,1),numel(b.names));for j=1:size(X,1),vv(j,:)=gaps(X(j,:)',zeros(6,1),best,P,CBF_COMMON_GEOMETRY(P),b.planes,o)';end
  gap=min(min(vv,[],1)'-b.intervalLower);bad=bad||~b.passed||err>1e-8||gap<-1e-8;
 end
 rows(end+1,:)={sc{i,1},a.passed,success,mod,T,torque,solved,flag,ms,err,gap,res,bestJ,solverErr}; %#ok<AGROW>
 details{i}=struct('nominal',a,'candidate',best,'certificate',bestCert);
end
r=struct('passed',~bad&&nMod>0,'scope','Actual independent ZOH optimization; feasible seeds + full-box fmincon, final checks; missing feasible candidate is NOT physical infeasibility; no recursive guarantee','modifiedCount',nMod,'torqueModifiedCount',nTorque,'details',{details},'cases',cell2table(rows,'VariableNames',{'Case','NominalPassed','CandidatePassed','Modified','Thrust','TorqueChangeNorm','SolverUsed','ExitFlag','SearchMs','EndErrorExcess','IntervalGapExcess','MinResidual','Cost','SolverError'}));
end
function [c,e]=tube_nlc(fun,v)
a=fun(v);c=-a.residual;e=[];
end

function h=shape_jet(x,T,Td,w,P,n,s)
J=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);X=J.stateTaylor;
cc=X(8:10,:)-s.fraction*P.cableL*X(14:16,:);cc(:,1)=cc(:,1)+s.worldOffset;
t=n'*X(14:16,:);tt=conv(t,t);rr=(s.long^2-s.short^2)*tt(1:5);rr(1)=rr(1)+s.short^2;
% sqrt of support-radius Taylor series, using rho^2=rr.
y=zeros(1,5);y(1)=sqrt(rr(1));for k=1:4,y(k+1)=(rr(k+1)-sum(y(2:k).*y(k:-1:2)))/(2*y(1));end
z=n'*cc-y;h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for k=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(k)*z(1:end-1);h(k+1)=z(1);end
end
function r=shift_jet_test(P)
G=geometry(P);o=struct('cableEnabled',true,'cableDeg',60,'cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',.1);
s=shift_shapes(P,G,o);T=(P.m+P.mL)*P.gravity;M=P.m+P.mL;L=P.cableL;rows=cell(0,6);err=0;minRank=inf;
for k=1:40
 x=sample(P,k);[~,q,B]=force_data(x,T,P);n=randn(3,1);n=n/norm(n);if k==1,n=[1;0;0];end
 allS=s;z=s(3);z.type='ORIGINAL_LOAD';z.fraction=0;z.short=G.loadSafetyRadius;z.long=z.short;allS(end+1)=z;
 for i=1:numel(allS)
  z=allS(i);aa=shape_jet(x,T,.1,zeros(3,1),P,n,z);A=zeros(1,3);
  for j=1:3,w=zeros(3,1);w(j)=1;v=shape_jet(x,T,.1,w,P,n,z);A(j)=v(5)-aa(5);end
  Pq=eye(3)-q*q';rho=sqrt(z.short^2+(z.long^2-z.short^2)*(n'*q)^2);
  expect=n'*(q*q'/M+(z.fraction*L+(z.long^2-z.short^2)*(n'*q)/rho)*Pq/(P.m*L))*B;
  w=[250;.3;-.4];v=shape_jet(x,T,.1,w,P,n,z);e=max(norm(A-expect,inf)/(1+norm(expect,inf)),abs(v(5)-aa(5)-A*w)/(1+abs(v(5))));err=max(err,e);
  if i<=3,minRank=min(minRank,norm(A));end
  rows(end+1,:)={k,z.type,norm(A),norm(expect),e,A(1)}; %#ok<AGROW>
 end
end
r=struct('passed',err<1e-7&&minRank>0,'scope','Actual D2T jet + analytic fixed-normal shape support derivatives; original load horizontal row expected zero; no intersample guarantee','maxError',err,'minProtectedRowNorm',minRank,'cases',cell2table(rows,'VariableNames',{'Case','Shape','RowNorm','AnalyticNorm','RelativeError','ThrustCoefficient'}));
end
