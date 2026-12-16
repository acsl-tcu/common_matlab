function [u,next,report] = CBF_RPI_STEP(S,xh,raw,previous,Ybase,Yissued,O,D,R,interval,mode,mass,F,F2,F4,policy)
%#codegen
% Research predeploy proposal. Caller MUST commit next ONLY after exact ZOH u.
% S.certified may only come from a successful previous committed proposal.
% O.ids unique stable positive IDs; O.c 3xN; O.Q 3x3xN; STATIC shapes.
% D fixed compatible design throughout a flight. D1 DAG is evaluated lazily
% inside this core; no function-handle or MATLAB callback crosses MEX.
% Never apply u if report.ok=false. This is not a live GUI replacement.
u=NaN(4,1);next=S;report=struct('ok',false,'status',uint8(1),'margin',NaN, ...
 'direct',false,'slack',NaN,'cost',NaN,'entry',false,'proposed',NaN(4,1),'guideRow',0,'projectionSelected',false,'inputMode',0,'rawStatus',0,'evaluated',0,'planReplaced',false,'sensorNeed',NaN);
xh=xh(:);raw=raw(:);previous=previous(:);Ybase=Ybase(:);Yissued=Yissued(:);interval=interval(:);
ids=O.ids(:);c=O.c;Q=O.Q;
if numel(xh)~=19 || numel(raw)~=4 || numel(previous)~=4 || numel(Ybase)~=28 || numel(Yissued)~=28 ...
 || numel(interval)~=2 || any(~isfinite([xh;raw;previous;Ybase;Yissued;interval;ids;c(:);Q(:);O.sensorCenter(:)])) ...
 || policy~=3 || ~ismember(mode,[1,4]) || numel(unique(ids))~=numel(ids) || any(ids<=0) || any(ids~=floor(ids)) ...
 || size(c,1)~=3 || size(c,2)~=numel(ids) || size(Q,1)~=3 || size(Q,2)~=3 || size(Q,3)~=numel(ids)
 return;
end
if R.center~=D.center || R.H~=D.H || interval(1)>interval(2) || interval(1)<D.center-D.width/2 || interval(2)>D.center+D.width/2
 report.status=uint8(2);return;
end
if S.center~=D.center || any(~isfinite([S.p;S.v;S.a])) || ...
 abs(norm(xh(1:4))-1)>1e-9 || abs(norm(xh(14:16))-1)>1e-9
 report.status=uint8(3);return;
end
% Policy 2 accepts a complete analytic XYZ jet; yaw remains identical.
if (policy~=2 && policy~=3 && ~isequal(Ybase(9:28),Yissued(9:28))) || ~isequal(Ybase(4:4:28),Yissued(4:4:28))
 report.status=uint8(4);return;
end
p=S.p;v=S.v;a=S.a;
[margin,V]=CBF_RPI_STOP_REGION(p,v,a,S.planN,S.planEnd,D);
% Actual sensor center, not a future obstacle oracle.
if norm(O.sensorCenter-(p+[0;0;D.L]))>D.ep+D.L*2*sin(D.theta_cable/2)+1e-10
 report.status=uint8(16);return;
end
if ~isfinite(margin)||margin<0
 report.status=uint8(5);return;
end
% With changed IDs/shapes or periodic refresh, reconstruct admissible planes.
% Unchanged rows stay fixed: no need to find new planes to retain a witness.
refresh=~isequal(ids,S.ids) || ~isequal(c,S.c) || ~isequal(Q,S.Q) || mod(S.tick,10)==0;
N=S.N;b=S.b;
if refresh
 [good,N,b]=makeRows(V,ids,c,Q,S,D);
 if ~good,report.status=uint8(6);return;end
end
if size(N,1)~=3*numel(ids) || numel(b)~=size(N,1)
 report.status=uint8(7);return;
end
for j=1:size(N,1)
 if any(N(j,:)*V-b(j)<0)
  report.status=uint8(8);return;
 end
end
[des,report.guideRow]=CBF_RPI_PASSAGE_PREFERENCE(p,v,a,Ybase,D,c,Q);
[ok,pn,vn,an,nn,ee,margin,replaced,need]=CBF_RPI_STOP_UPDATE_TRACKING(p,v,a,S.planN,S.planEnd,des,N,b,D);
report.margin=margin;report.planReplaced=replaced;report.sensorNeed=need;
if ~ok || margin<0,report.status=uint8(9);return;end
[zh,trim,valid]=errorState(xh,p,v,a,D);
if ~valid,report.status=uint8(10);return;end
% Single conditional safety contract. R is the audited new P, not old M.
% Exact held commanded input + bounded actuator error DU. No use of DU
% as an additional freely selectable command box. The direct gate includes DU.
[good,ud,im,info]=CBF_RPI_INPUT_SELECT(zh,raw-trim,a,an,R,S.certified);
report.rawStatus=info(1);report.evaluated=1;
if ~good,report.status=uint8(12);return;end
report.entry=~S.certified;
u=trim+ud;report.inputMode=im;report.slack=info(6);
if im==1
 % preserve nominal command bit-for-bit after successful direct admission.
 u=raw;report.direct=true;report.cost=0;
else
 % Preference only: candidate commands are individually admitted by the
 % SAME robust gate. The proven backup is always retained. No optimizer
 % success flag, old certificate, or unverified interpolation is accepted.
 uw=u;scale=(R.hi-R.lo)/2;lb=max(R.lo+R.DU,trim-R.ct+R.DU);ub=min(R.hi-R.DU,trim+R.ct-R.DU);
 box=min(ub,max(lb,raw));U=[uw,box,(uw+box)/2,min(ub,max(lb,previous))];
 if mode==4
  P=CBF_RPI_HLC_COST(xh,Yissued,mass,D,F,F2,F4);
  if ~isequal(size(P),[4,25])||any(~isfinite(P(:))),report.status=uint8(13);return;end
  r0=P*basis(raw);J=basisJac(box);rs=max([sqrt(sum((P*J.*scale').^2,2)),abs(r0),1e-8*ones(4,1)],[],2);
  costs=sum(((P*basis(U)-r0)./rs).^2,1)+1e-6*sum(((U-raw)./scale).^2,1);
 else
  costs=sum(((U-raw)./scale).^2,1);
 end
 report.cost=costs(1);
 for j=2:4
  if costs(j)+1e-12>=report.cost,continue;end
  [pass,gi]=CBF_RPI_ADMISSION(zh,U(:,j)-trim,a,an,R);report.evaluated=report.evaluated+1;
  if pass,u=U(:,j);report.cost=costs(j);report.slack=gi(6);report.inputMode=3;end
 end
end
if any(~isfinite(u))||any(u-R.DU<R.lo)||any(u+R.DU>R.hi)
 u=NaN(4,1);report.status=uint8(14);return;
end
% Pending state only. It is not a certificate of an unexecuted input.
next.p=pn;next.v=vn;next.a=an;next.ids=ids;next.c=c;next.Q=Q;
next.N=N;next.b=b;next.planN=nn;next.planEnd=ee;next.sensorCenter=O.sensorCenter;next.tick=S.tick+1;next.certified=false;next.center=S.center;
report.ok=true;report.proposed=u;report.status=uint8(15);
end

function [ok,N,b]=makeRows(V,ids,c,Q,S,D)
N=zeros(3*numel(ids),3);b=zeros(3*numel(ids),1);ok=false;
% Symmetric 3-D set of normals; prior row is the guaranteed witness.
grid=zeros(26,3);ig=0;
for ix=-1:1,for iy=-1:1,for iz=-1:1
 d=[ix;iy;iz];if any(d),ig=ig+1;grid(ig,:)=unit(d)';end
end,end,end
dq=2*sin(D.theta_cable/2);
for i=1:numel(ids)
 A=Q(:,:,i);
 if norm(A-A','fro')>1e-12,return;end
 [W,L]=eig(A);
 if any(imag(W(:))~=0)||any(imag(L(:))~=0),return;end
 W=real(W);lam=real(diag(L));
 if any(lam<=0),return;end
 oi=0;
 for j=1:numel(S.ids)
  if S.ids(j)==ids(i),oi=j;break;end
 end
 if oi>0 && (any(S.c(:,oi)~=c(:,i))||any(any(S.Q(:,:,oi)~=A))),return;end
 for k=1:3
  si=D.parts(k,1);base=D.parts(k,2);d=D.parts(k,3);
  dif=V+[0;0;si]-c(:,i);Ns=zeros(33,3);
  [~,j1]=min(sum(dif.^2,1));[~,j2]=min(sum(dif.*(A\dif),1));
  J=[1,j1,j2];
  for j=1:3
   Ns(j,:)=normal(dif(:,J(j)),A,W,lam)';
   Ns(j+3,:)=unit(dif(:,J(j)))';
  end
  Ns(7:32,:)=grid;
  Ns(33,:)=Ns(1,:);
  % For a new static part, the previous complete sensor ball separates it
  % from the retained swept cover. Its closest-point normal is a witness.
  if S.tick>0&&oi==0,Ns(33,:)=normal(S.sensorCenter-c(:,i),A,W,lam)';end
  if oi>0 && size(S.N,1)>=3*oi
   [m,nsel,bsel]=bestPlane([S.N(3*(oi-1)+k,:);Ns],V,A,c(:,i),si,base,d,dq,D);
  else
   [m,nsel,bsel]=bestPlane(Ns,V,A,c(:,i),si,base,d,dq,D);
  end
  if m<0,return;end
  q=3*(i-1)+k;N(q,:)=nsel;b(q)=bsel;
 end
end
ok=true;
end
function [m,nsel,bsel]=bestPlane(Ns,V,A,c,si,base,d,dq,D)
rad=D.ep+si*dq+sqrt(base+d*min(1,abs(Ns(:,3))+dq).^2)+D.clear;
off=Ns*c+sqrt(sum((Ns*A).*Ns,2))+rad-Ns(:,3)*si;
mar=min(Ns*V-off,[],2);
[m,j]=max(mar);nsel=Ns(j,:);bsel=off(j);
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
s=norm(d);if s>1e-14,n=d/s;else,n=[1;0;0];end
end
function [z,trim,valid]=errorState(x,p,v,a,D)
s=a+[0;0;D.g];ge=norm(s);q=[ge+s(3);-s(2);s(1);0];q=q/norm(q);
r=q(2:4);R=(q(1)^2-r'*r)*eye(3)+2*r*r'+2*q(1)*[0,-r(3),r(2);r(3),0,-r(1);-r(2),r(1),0];
b=x(1:4);q0=q(1)*b(1)+r'*b(2:4);qv=q(1)*b(2:4)-b(1)*r-cross(r,b(2:4));
if q0<0,q0=-q0;qv=-qv;end
c=R'*x(14:16);cd=R'*cross(x(17:19),x(14:16));
valid=q0>.5 && c(3)<-.5; % reject wrong chart, with large reserve vs bounded error
z=[R'*(x(8:10)-p);R'*(x(11:13)-v);2*qv;x(5:7);c(1:2);cd(1:2)];
trim=[(D.m+D.center)*ge;0;0;0];
end
function V=basis(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));
Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
V=[Q;t.*Q;t.^2.*Q(1:4,:);t.^3];
end
function J=basisJac(z)
t=z(1);a=z(2);b=z(3);c=z(4);o=1;n=0;
Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];
J=[[zeros(10,1);Q;2*t*Q(1:4);3*t^2],[dQ;t*dQ;t^2*dQ(1:4,:);zeros(1,3)]];
end
