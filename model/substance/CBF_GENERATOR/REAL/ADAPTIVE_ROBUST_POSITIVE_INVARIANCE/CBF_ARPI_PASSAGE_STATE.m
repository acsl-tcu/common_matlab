function [des,row,G,target]=CBF_ARPI_PASSAGE_STATE(p,v,a,Y,D,c,Q,N,b,ids,G)
% Performance preference for the trajectory layer ONLY. Not a safety gate.
% Observations are the last committed sensor packet, never a global map.
% Candidates depend on relative geometry and motion, not a fixed angular grid.
if isempty(G),G=struct('active',false,'axis',zeros(3,1),'lane',zeros(3,1));end
p=p(:);v=v(:);a=a(:);ref=Y(1:3);vel=Y(5:7);acc=Y(9:11);jerk=Y(13:15);
lambda=.65;J=.98*D.Jmax;row=0;target=vel+lambda/3*(ref-p);
if norm(vel)>1e-5,e=vel/norm(vel);
elseif G.active,e=G.axis;
elseif norm(ref-p)>.01,e=(ref-p)/norm(ref-p);
else,e=zeros(3,1);end
if norm(e)>.5&&~isempty(ids)
 dirs=zeros(3,0);
 for k=1:size(c,2)
  dirs=appendDirection(dirs,p-c(:,k),e);
  dirs=appendDirection(dirs,ref-c(:,k),e);
  dirs=appendDirection(dirs,cross(e,p-c(:,k)),e);
 end
 dirs=appendDirection(dirs,v,e);dirs=appendDirection(dirs,ref-p,e);
 if G.active,dirs=appendDirection(dirs,G.lane,e);end
 % Gravity is a physical direction, not an x/y/z obstacle-specific route.
 dirs=appendDirection(dirs,[0;0;1],e);
 dirs=appendDirection(dirs,cross(e,[0;0;1]),e);
 % Exact vertical rotational symmetry has no unique tangent direction.
 % Deterministic tie break only in this degenerate case.
 if isempty(dirs),[~,k]=min(abs(e));q=zeros(3,1);q(k)=1;dirs=appendDirection(dirs,q,e);end
 offs=-inf(1,size(dirs,2));front=inf(1,size(dirs,2));
 for i=1:numel(ids)
  A=Q(:,:,i);ci=c(:,i);
  fi=-support(-e,ci,A,D)-e'*p;rear=support(e,ci,A,D)-e'*p;
  if rear<=0,continue;end
  oi=zeros(1,size(dirs,2));
  for j=1:size(dirs,2),oi(j)=support(dirs(:,j),ci,A,D);end
  if max(ref'*dirs-oi)>=.05,continue;end
  if row==0,row=3*(i-1)+1;end
  offs=max(offs,oi);
  for j=1:size(dirs,2),if oi(j)+.12>dirs(:,j)'*p,front(j)=min(front(j),fi);end,end
 end
 if row>0
  best=Inf;sel=1;gaps=N*p-b;
  for j=1:size(dirs,2)
   d=dirs(:,j);dist=max(0,offs(j)+.12-d'*p);side=p+dist*d;
   violation=sum(max(0,b-N*side));near=sum(max(0,-N*d).*exp(-max(0,gaps)/.3));
   % Performance cost only: penalize absolute deviation from the nominal
   % corridor, not just distance from the CURRENT, possibly displaced state.
   cost=(32*dist/J)^(1/3)+1.5*max(0,-d'*v)+.3*dist+3*max(0,offs(j)+.12-d'*ref)+50*max(0,D.ground-side(3))+2*violation+near;
   if G.active,cost=cost+.35*(1-max(-1,min(1,d'*G.lane)));end
   if cost<best,best=cost;sel=j;end
  end
  d=dirs(:,sel);G.active=true;G.axis=e;G.lane=d;
  lat=offs(sel)+.12-d'*p;
  lv=sign(lat)*min(.75*(J*lat^2)^(1/3),lambda/3*abs(lat)+.05);
  if abs(lat)<1e-5,lv=0;end
  fw=e'*target;
  % This is a trajectory preference, NOT a speed constraint in the CBF.
  if lat>.02,fw=min(fw,max(0,front(sel))/(max(1,(32*lat/J)^(1/3))*.65));end
  target=fw*e+lv*d;target=target*min(1,1.8/max(norm(target),1e-15));
  des=a+D.H*(3*lambda^2*(target-v)-3*lambda*a);
  des(3)=min(D.AZ,max(-D.AZ,des(3)));des=des*min(1,D.Amax/max(norm(des),1e-15));return;
 end
end
G.active=false;G.axis=zeros(3,1);G.lane=zeros(3,1);
target=target*min(1,1.8/max(norm(target),1e-15));
if norm(vel)<1e-8&&norm(acc)<1e-8
 sp=.75*(.98*D.Jmax*norm(ref-p)^2)^(1/3);target=target*min(1,sp/max(norm(target),1e-15));
end
j=jerk+3*lambda^2*(target-v)+3*lambda*(acc-a);
des=a+D.H*j;des(3)=min(D.AZ,max(-D.AZ,des(3)));des=des*min(1,D.Amax/max(norm(des),1e-15));
end
function dirs=appendDirection(dirs,q,e)
q=q-e*(e'*q);
if norm(q)<=1e-8,return;end
q=q/norm(q);
for s=[1,-1]
 d=s*q;
 if isempty(dirs)||~any(d'*dirs>1-1e-8),dirs(:,end+1)=d;end %#ok<AGROW>
end
end
function s=support(d,c,A,D)
% Conservative geometric support used by the unchanged safety gate.
dq=2*sin(D.theta_cable/2);ss=sin(D.theta_cable);cc=1-cos(D.theta_cable);
nz=d(3);nxy=norm(d(1:2));r=-Inf;
for k=1:size(D.parts,1)
 si=D.parts(k,1);base=D.parts(k,2);delta=D.parts(k,3);
 old=si*dq+sqrt(base+delta*min(1,abs(nz)+dq)^2);
 rad=sqrt(base+delta);rh=sqrt(base+delta*ss^2);
 cable=si*(ss*nxy+cc*max(nz,0));
 rr=D.ep+D.clear+min(old,cable+min(rad,rh*nxy+rad*abs(nz)))-si*nz;
 r=max(r,rr);
end
s=d'*c+sqrt(max(0,d'*A*d))+r;
end
