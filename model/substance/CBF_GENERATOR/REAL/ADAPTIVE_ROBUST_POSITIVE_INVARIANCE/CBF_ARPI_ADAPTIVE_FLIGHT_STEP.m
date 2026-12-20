function [u,next,report]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(S,B,xh,raw,previous,Ybase,O,mode,P,guidance,family,bankIndex,directMass)
% Conditional single-common-tube safety filter. No search across tubes here.
% Inputs: xh=[q(4);body rate(3);load p(3);load v(3);cable down(3);cable rate(3)].
% O: complete static detections with stable IDs, exact sensorCenter. Ybase:
% time-tagged nominal 28 jet. mode 1=A, 2=D1 with supplied polynomial cost.
% Never use a rejected command. Caller commits ONLY after applying u under ZOH.
u=nan(4,1);next=S;report=struct('ok',false,'status','contract','kind',0,'cell',S.cell,'expiry',S.expiry,'mass',S.I,'margin',NaN,'direct',false,'planReplaced',false,'observerUpdate',false,'inputDiag',[],'proposed',nan(4,1));
if nargin<10,guidance=[];end
if nargin<11,family=[];bankIndex=0;end
if nargin<13,directMass=[];end
report.renewalMs=0;report.renewalTarget=0;report.renewalRepair=false;report.renewalMargin=NaN;
stage=tic;report.stageMs=nan(1,4);report.guideRow=0;report.geometryActive=false;report.nominalObstacleLimited=false;report.referenceMargin=NaN;report.sensorNeedOld=NaN;report.sensorNeedNext=NaN;
xh=xh(:);raw=raw(:);previous=previous(:);Ybase=Ybase(:);ids=O.ids(:);c=O.c;Q=O.Q;
if numel(xh)~=19||numel(raw)~=4||numel(previous)~=4||numel(Ybase)~=28||any(~isfinite([xh;Ybase;ids;c(:);Q(:);O.sensorCenter(:)]))||numel(O.sensorCenter)~=3||numel(unique(ids))~=numel(ids)||any(ids<=0)||any(ids~=floor(ids))||size(c,1)~=3||size(c,2)~=numel(ids)||size(Q,1)~=3||size(Q,2)~=3||size(Q,3)~=numel(ids)||abs(norm(xh(1:4))-1)>1e-9||abs(norm(xh(14:16))-1)>1e-9,return;end
if ~S.certified&&S.tick~=0,report.status='missing_commit';return;end
% Use measured velocity and integrated force bounds of the preceding holds.
I=S.I;cellId=S.cell;age=S.age;v0=S.v0;Blo=S.Blo;Bhi=S.Bhi;q=B.Q{cellId};expiry=S.expiry;
useRuntimeNative=isfield(B,'inputBackend')&&strcmp(B.inputBackend,'mex')&&isfield(B,'runtimeKernel')&&B.runtimeKernel;
if ~isempty(directMass)
 if isfield(S,'lastDirectMass')&&abs(directMass-S.lastDirectMass)>B.rate*B.H+32*eps(max([1;abs(directMass);abs(S.lastDirectMass)]))
  report.status='direct_mass_rate_contract';return;
 end
 % Read every sample, but retain the certified trim for the complete window.
 % Exact samples do not imply a constant mass within a ZOH hold.
 [directInterval,st]=CBF_ARPI_DIRECT_MASS_SAMPLE(I,q,age,directMass);
 if st~=1,report.status='direct_mass_contract';return;end
end
if age==q.N
 if isempty(directMass)
  [I,st]=CBF_ARPI_CAPACITY_OBSERVE(I,q,xh(13)-v0,Blo,Bhi,useRuntimeNative);
 else
  I=directInterval;st=1;
 end
 if st~=1,report.status='observer_contract';return;end
 cellId=CBF_ARPI_FLIGHT_CELL(B,I);if isempty(cellId),report.status='mass_domain';return;end
 q=B.Q{cellId};age=0;report.observerUpdate=true;
 n=CBF_ARPI_FLIGHT_HORIZON(B,I);if n>=1,expiry=max(expiry,S.tick+n);end
elseif age>q.N,return;end
if age==0,v0=xh(13);Blo=zeros(q.N,1);Bhi=Blo;end
report.cell=cellId;report.mass=I;report.expiry=expiry;
if S.tick>=expiry,report.status='certified_horizon_expired';return;end
report.stageMs(1)=1000*toc(stage);stage=tic;
D=B.D;D.nativeStop3D=isfield(B,'inputBackend')&&strcmp(B.inputBackend,'mex');D.remainingTicks=expiry-S.tick-1;
p=S.p;v=S.v;a=S.a;rg=tic;report.regionCacheHit=false;
% Only the exact already-committed state/plan/design can reuse its own checked
% region. Current sensor center, current geometry and next horizon remain checked.
if S.certified&&isfield(S,'regionCache')&&~isempty(S.regionCache)
 rc=S.regionCache;
 report.regionCacheHit=isequaln(rc.key,{p,v,a,S.planN,S.planEnd,B.D});
end
if report.regionCacheHit,margin=rc.margin;V=rc.V;report.sensorNeedOld=rc.need;
else,[margin,V,report.sensorNeedOld]=CBF_ARPI_STOP_REGION(p,v,a,S.planN,S.planEnd,D);end
report.regionOldMs=1000*toc(rg);
if margin<0||~isfinite(margin)||norm(O.sensorCenter(:)-(p+[0;0;D.L]))>D.ep+D.L*2*sin(D.theta_cable/2)+1e-10,report.status='old_geometry';return;end
planeStart=tic;refresh=(isfield(S,'forcePlaneRefresh')&&S.forcePlaneRefresh)||~isequal(ids,S.ids)||~isequal(c,S.c)||~isequal(Q,S.Q)||mod(S.tick,10)==0;
N=S.N;b=S.b;report.planeRefresh=refresh;report.planeIntentMs=0;report.planeRowsMs=0;report.planeEigenMs=0;report.planeNormalMs=0;report.planeSupportMs=0;
if refresh,
 Vintent=[];ti=tic;if ~isempty(ids)
  intent=nominalAcceleration(p,v,a,Ybase,D);d0=intent-a;intent=a+d0*min(1,max(0,D.Jmax*D.H-1e-9)/max(norm(d0),1e-15));
  pp=p+D.H*v+.5*D.H^2*a;vv=v+D.H*a;
  if D.nativeStop3D
   % Only the performance tie-break hull. The old and proposed certified
   % hulls still pass the original full MATLAB safety gates below.
   params=[D.H;D.Jmax;D.Amax;D.AZ;D.L;D.ep;D.theta_cable;D.clear;D.sensor_radius;D.ground];
   Vintent=CBF_ARPI_STOP3D_MEX(pp,vv,intent,params,D.parts);
  else
   [go,ni,ei]=CBF_ARPI_STOP_PLAN_DIRECT(vv,intent,D);
   if ~go,[go,ni,ei]=CBF_ARPI_STOP_PLAN(vv,intent,D);end
   if go,[~,Vintent]=CBF_ARPI_STOP_REGION(pp,vv,intent,ni,ei,D);end
  end
 end
 report.planeIntentMs=1000*toc(ti);tr=tic;
 [good,N,b,timing]=makeRows(V,ids,c,Q,S,D,Vintent);report.planeRowsMs=1000*toc(tr);report.planeEigenMs=timing.eig;report.planeNormalMs=timing.normal;report.planeSupportMs=timing.support;
 if ~good,report.status='planes';return;end;end
% Every detected cover part must have a witness for EACH physical part.
% Never accept a truncated row list (even if its remaining inequalities pass).
report.observedPartCount=numel(ids);report.planeCount=size(N,1);report.observedIds=ids;
if ~isequal(size(N),[3*numel(ids),3])||~isequal(size(b),[3*numel(ids),1])||any(~isfinite([N(:);b(:)]))
 report.status='plane_count_contract';return;
end
oldMargins=min(N*V-b,[],2);
report.oldPlaneMarginByPart=min(reshape(oldMargins,3,numel(ids)),[],1);
if any(oldMargins<0),report.status='old_plane';return;end
report.planeWallMs=1000*toc(planeStart);report.stageMs(2)=1000*toc(stage);stage=tic;
% The trajectory layer may propose a next acceleration. It has no
% authority to alter safety rows or the retained feasible stopping suffix.
% Without trajectory guidance, track the original nominal route, and
% solve the 3D safety projection without specifying a detour direction.
guideRow=0;
if isempty(guidance)
 des=nominalAcceleration(p,v,a,Ybase,D);
else
 if ~isstruct(guidance)||~all(isfield(guidance,{'tick','desiredAcceleration','row'}))|| ...
    ~isscalar(guidance.tick)||guidance.tick~=S.tick|| ...
    ~isscalar(guidance.row)||~isfinite(guidance.row)||guidance.row<1||guidance.row~=floor(guidance.row)|| ...
    numel(guidance.desiredAcceleration)~=3||~isreal(guidance.desiredAcceleration)||any(~isfinite(guidance.desiredAcceleration(:)))
  report.status='trajectory_proposal_contract';return;
 end
 des=guidance.desiredAcceleration(:);guideRow=guidance.row;
end
[good,pn,vn,an,nn,ee,margin,replaced,report.sensorNeedNext,blocked,nextMargins,searchDiag,region]=CBF_ARPI_STOP_UPDATE_TRACKING(p,v,a,S.planN,S.planEnd,des,N,b,D);
report.stopSearch=searchDiag;
if ~good,report.status='stop_suffix';return;end
report.nextPlaneMarginByPart=min(reshape(nextMargins,3,numel(ids)),[],1);
report.nominalObstacleLimited=blocked&&guideRow==0;
report.referenceObstacleLimited=blocked;report.guidanceRequested=guideRow>0;
report.geometryActive=blocked||guideRow>0;
report.guideRow=guideRow;report.referenceMargin=margin;report.stageMs(3)=1000*toc(stage);stage=tic;
D.center=mean(I);
if useRuntimeNative
 [status,prep]=CBF_ARPI_RUNTIME_KERNEL_MEX(3,xh,p,v,a,D.g,D.m,D.center,B.C{cellId}.K);
 z=prep(1:16);valid=status==1&&all(isfinite(prep));
else
 [z,~,valid]=CBF_ARPI_ERROR_STATE(xh,p,v,a,D);
end
if ~valid,report.status='chart';return;end
if ~S.certified&&max(abs(B.M*z)+B.ME)>1-1e-7,report.status='initial_state';return;end
% No need to recheck the complete estimate box for the fallback at every tick:
% the inductive certificate is for the true state, not a newly enlarged box.
B.currentMass=mean(I);
it=tic;[u,kind,ok,diag,inputTiming]=CBF_ARPI_FLIGHT_INPUT(B,cellId,z,a,raw,previous,mode,P);
report.inputWallMs=1000*toc(it);report.inputTiming=inputTiming;
if ~ok,report.status='input';return;end
reservation=[];
if ~isempty(family)&&age+1==q.N
 tr=tic;
 [reservation,uc,rd]=CBF_ARPI_LOCAL_RESERVE(family,bankIndex,cellId,I,z,a,u,pn,vn,an,nn,ee,N,b,O,S.tick,@makeRows);
 report.renewalMs=1000*toc(tr);report.renewalDetail=rd;
 if isempty(reservation),u(:)=NaN;report.status='local_successor_unavailable';return;end
 report.renewalTarget=reservation.target;report.renewalMargin=reservation.stateMargin;
 if ~isequal(uc,u),u=uc;kind=4;report.renewalRepair=true;diag(1:2)=reservation.sourceMargin(1:2);diag(3:end)=NaN;end
end
if isempty(directMass)
qb=xh(1:4);rv=qb(2:4);R=(qb(1)^2-rv'*rv)*eye(3)+2*rv*rv'+2*qb(1)*[0,-rv(3),rv(2);rv(3),0,-rv(1);-rv(2),rv(1),0];
[lo,hi,valid]=CBF_ARPI_CAPACITY_FORCE_BOUNDS(u(1),R(:,3),xh(14:16),B.C{cellId},q);
if ~valid,u(:)=NaN;report.status='force_contract';return;end
Blo(age+1)=lo;Bhi(age+1)=hi;
end
next=S;next.p=pn;next.v=vn;next.a=an;next.planN=nn;next.planEnd=ee;next.lastJ=(an-a)/D.H;region.key={pn,vn,an,nn,ee,B.D};next.regionCache=region;next.tick=S.tick+1;next.certified=false;next.ids=ids;next.c=c;next.Q=Q;next.N=N;next.b=b;next.sensorCenter=O.sensorCenter(:);next.I=I;next.age=age+1;next.cell=cellId;next.expiry=expiry;next.v0=v0;next.Blo=Blo;next.Bhi=Bhi;
if ~isempty(directMass),next.lastDirectMass=directMass;end
next.pendingLocal=reservation;next.forcePlaneRefresh=false;
report.ok=true;report.status='admitted';report.kind=kind;report.direct=kind==1;report.planReplaced=replaced;report.margin=margin;report.inputDiag=diag;report.proposed=u;report.stageMs(4)=1000*toc(stage);
end
function des=nominalAcceleration(p,v,a,Y,D)
% Same original non-obstacle reference feedback. Its result is a
% proposal, not an applied acceleration or a safety certificate.
lambda=.65;vel=Y(5:7);acc=Y(9:11);jerk=Y(13:15);
target=vel+lambda/3*(Y(1:3)-p);
target=target*min(1,1.8/max(norm(target),1e-15));
if norm(vel)<1e-8&&norm(acc)<1e-8
 sp=.75*(.98*D.Jmax*norm(Y(1:3)-p)^2)^(1/3);
 target=target*min(1,sp/max(norm(target),1e-15));
end
des=a+D.H*(jerk+3*lambda^2*(target-v)+3*lambda*(acc-a));
des(3)=min(D.AZ,max(-D.AZ,des(3)));
des=des*min(1,D.Amax/max(norm(des),1e-15));
end
function [ok,N,b,timing]=makeRows(V,ids,c,Q,S,D,Vintent)
timing=struct('eig',0,'normal',0,'support',0);
N=zeros(3*numel(ids),3);b=zeros(3*numel(ids),1);ok=false;
dq=2*sin(D.theta_cable/2);
for i=1:numel(ids)
 A=Q(:,:,i);if norm(A-A','fro')>1e-12,return;end
 te=tic;[W,L]=eig(A);timing.eig=timing.eig+1000*toc(te);if any(imag(W(:))~=0)||any(imag(L(:))~=0),return;end
 W=real(W);lam=real(diag(L));if any(lam<=0),return;end
 oi=find(S.ids==ids(i),1);if isempty(oi),oi=0;end
 if oi>0&&(any(S.c(:,oi)~=c(:,i))||any(any(S.Q(:,:,oi)~=A))),return;end
 for k=1:3
  si=D.parts(k,1);base=D.parts(k,2);d=D.parts(k,3);
  tn=tic;ds=chooseVectors(V+[0;0;si]-c(:,i),W,lam);
  if ~isempty(Vintent),ds=[ds,chooseVectors(Vintent+[0;0;si]-c(:,i),W,lam)];end
  if S.tick>0&&oi==0,ds=[ds,S.sensorCenter-c(:,i)];end
  Ns=zeros(2*size(ds,2),3);
  if D.nativeStop3D
   Ns(1:size(ds,2),:)=CBF_ARPI_STOP3D_MEX(ds,W,lam).';
  else
   for j=1:size(ds,2),Ns(j,:)=normal(ds(:,j),A,W,lam)';end
  end
  lens=sqrt(sum(ds.^2,1));un=zeros(size(ds));valid=lens>1e-14;un(:,valid)=ds(:,valid)./lens(valid);Ns(size(ds,2)+1:end,:)=un.';
  if oi>0&&size(S.N,1)>=3*oi,Ns=[S.N(3*(oi-1)+k,:);Ns];end
  Ns=Ns(abs(sqrt(sum(Ns.^2,2))-1)<=1e-8,:);if isempty(Ns),return;end
  timing.normal=timing.normal+1000*toc(tn);ts=tic;
  [m,nsel,bsel]=bestPlane(Ns,V,A,c(:,i),si,base,d,dq,D,Vintent);timing.support=timing.support+1000*toc(ts);
  if ~isfinite(m)||m<0,return;end
  q=3*(i-1)+k;N(q,:)=nsel;b(q)=bsel;
 end
end
ok=true;
end
function ds=chooseVectors(dif,W,lam)
[~,j1]=min(sum(dif.^2,1));[~,j2]=min(sum((W'*dif).^2./lam,1));ds=dif(:,[1,j1,j2]);
end
function [m,nsel,bsel]=bestPlane(Ns,V,A,c,si,base,d,dq,D,Vintent)
nxy=sqrt(sum(Ns(:,1:2).^2,2));nz=Ns(:,3);ss=sin(D.theta_cable);cc=1-cos(D.theta_cable);
old=si*dq+sqrt(base+d*min(1,abs(nz)+dq).^2);
cable=si*(ss*nxy+cc*max(nz,0));r=sqrt(base+d);rh=sqrt(base+d*ss^2);
rad=D.ep+D.clear+min(old,cable+min(r,rh*nxy+r*abs(nz)));
off=Ns*c+sqrt(sum((Ns*A).*Ns,2))+rad-Ns(:,3)*si;
mar=min(Ns*V-off,[],2);[m,j]=max(mar);
% Intent is a performance tie-break: old hull must remain separated.
if ~isempty(Vintent)
 feasible=mar>=1.05e-8;
 if any(feasible),obj=min(Ns*Vintent-off,[],2);obj(~feasible)=-Inf;[~,j]=max(obj);m=mar(j);end
end
nsel=Ns(j,:);bsel=off(j);
end
function n=normal(d,A,W,lam)
z=W'*d;
if sum(z.^2./lam)<=1,n=unit(A\d);return;end
lo=0;hi=norm(d)*sqrt(max(lam));
for k=1:35
 md=(lo+hi)/2;
 if sum(lam.*z.^2./(lam+md).^2)>1,lo=md;else,hi=md;end
end
t=(lo+hi)/2;n=unit(W*(t*z./(lam+t)));
end
function n=unit(d)
s=norm(d);if s>1e-14,n=d/s;else,n=zeros(3,1);end
end
