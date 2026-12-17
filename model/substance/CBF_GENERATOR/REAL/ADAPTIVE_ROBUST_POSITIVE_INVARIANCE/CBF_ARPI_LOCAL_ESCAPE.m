function [Y,G,proposal,diag]=CBF_ARPI_LOCAL_ESCAPE(S,D,before,corrected,pMeasured,vMeasured,G,opts)
% Passage episode proposal ONLY. All safety witnesses are checked by CBF.
% The committed geometry is one sample old; no map/truth/future obstacle use.
% The returned translational jet is a single cubic on [0,H]; yaw is unchanged.
Y=corrected(:);proposal=[];diag=struct('active',false,'planned',false,'goal',nan(3,1),'direction',nan(3,1),'distance',NaN,'dwell',0,'jet',zeros(3,7),'law','LOCAL_PASSAGE_QUINTIC','front',NaN,'sideRemaining',NaN,'lateralHorizon',NaN,'lateralPlanFeasible',false);
% Default options preserve compatibility with the existing isolated tests.
opts=defaults(opts);D.nativeGuidance=opts.native;
if isempty(G),G=struct('count',0,'active',false,'goal',zeros(3,1),'direction',zeros(3,1),'axis',zeros(3,1),'front',-Inf,'initialSide',0,'timeLeft',0);end
if ~isfield(G,'ids'),G.ids=zeros(0,1);G.returning=false;G.returnIds=zeros(0,1);G.lastAttemptTick=-Inf;end
forcePlan=false;
p=S.p(:);v=S.v(:);a=S.a(:);H=D.H;
% Use the most recent nonzero tangent of the original timed trajectory.
% Retain that tangent for a local waypoint episode, not a global axis.
if ~G.active&&norm(before(5:7))>=1e-8
 G.axis=before(5:7)/norm(before(5:7));
end
e=G.axis;
if norm(e)<1e-8,e=before(1:3)-p;end
if norm(e)<1e-8||isempty(S.ids),G.active=false;G.count=0;G.returning=false;G.ids=S.ids(:);return;end
e=e/norm(e);
% Return is performance-only; a changed sensed set invalidates the latch.
if opts.corridorReturn&&G.returning
 if isequal(S.ids(:),G.returnIds)&&returnCorridor(p,v,before,e,S,D),return;end
 G.returning=false;
end
% Re-evaluate only on newly observed objects while still shifting sideways.
% An already acquired lane is retained; no periodic angle re-optimization.
if opts.reselectOnDetection&&G.active&&~isequal(S.ids(:),G.ids)
 if any(~ismember(S.ids(:),G.ids))&&G.direction'*(G.goal-p)>D.ep
  G.active=false;forcePlan=true;
 end
 G.ids=S.ids(:);
end
% A passage is not complete merely because a lateral waypoint is reached.
% Keep its lateral clearance while passing the observed blocker(s).
% All supports are computed from geometry already observed; this episode
% only proposes motion. Current CBF rows still independently gate it.
if G.active
 d=G.direction;side=d'*G.goal;front=G.front;
 h=supportAll([e,-e,d,-d],S,D);leading=min(-h(2,:));
 if D.nativeGuidance
  vf=max([0,e'*v,e'*before(5:7)]);
  r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(3,h,[side;front;e'*p;d'*p;vf;D.H;D.Jmax;D.Amax;D.ep;double(opts.previewPassage)]);
  side=r(1);front=r(2);leading=r(6);
 else
  for ii=1:numel(S.ids)
   hi=h(1,ii);lo=-h(2,ii);dh=h(3,ii);dl=-h(4,ii);
   if hi<=e'*p,continue;end
   if lo>front+D.ep
    if ~opts.previewPassage,continue;end
    delta=max(0,dh+.6*D.ep-d'*p);
    T=max([D.H,(60*delta/(.9*D.Jmax))^(1/3),sqrt((10/sqrt(3))*delta/D.Amax)]);
    if lo-e'*p>max([0,e'*v,e'*before(5:7)])*T,continue;end
   end
   if dl<=side&&side<=dh+D.ep,side=max(side,dh+.6*D.ep);front=max(front,hi);end
  end
 end
 G.goal=G.goal+d*(side-d'*G.goal);G.front=front;
 % Same-side passage can continue; release only if the local return
 % corridor opens after acquiring the lateral clearance. No global route.
 if opts.corridorReturn&&d'*(G.goal-p)<=D.ep&&e'*p>=leading&&returnCorridor(p,v,before,e,S,D)
  G.active=false;G.count=0;G.returning=true;G.returnIds=S.ids(:);return;
 end
 if e'*p>=front
  G.active=false;G.count=0;
 else
  % Smoothly recover forward progress as side clearance is acquired.
  % The side coordinate remains held; no repeated centimetre waypoint.
  [j,G,feasible]=naturalJerk(p,v,a,before,D,G);
  diag.lateralHorizon=G.timeLeft+D.H;diag.lateralPlanFeasible=feasible;
  [Y,proposal,diag]=makeProposal(Y,S,D,p,v,a,j,G,diag,1);
  return;
 end
end
% No geometric search in ordinary non-stalled flight. Preserve the axis update.
stalled=norm(vMeasured)<opts.speedThreshold&&norm(before(1:3)-pMeasured)>opts.positionThreshold;
early=opts.earlyIntervention&&opts.geometryLimited&&e'*(before(1:3)-p)>0;
if ~G.active&&~stalled&&~early&&~forcePlan,G.count=0;return;end
% Full certified shape support, including all three physical parts.
rel=relevant(p,e,S,D);
if isempty(rel),G.active=false;G.count=0;return;end
if stalled,G.count=G.count+1;else,G.count=0;end
dwell=max(1,ceil(opts.dwellSeconds/H));diag.dwell=G.count*H;
retry=dwell;
if forcePlan||G.count>=retry||(early&&S.tick-G.lastAttemptTick>=retry)
 prev=[];if norm(G.direction)>.5,prev=G.direction;end
 [ok,goal,d]=chooseGoal(p,v,e,before(1:3),S,D,rel,prev);
 G.count=0;diag.planned=true;G.lastAttemptTick=S.tick;
 if ok
  G.active=true;G.goal=goal;G.direction=d;G.axis=e;G.ids=S.ids(:);G.returning=false;
  G.front=-Inf;
  for ii=rel(:)',G.front=max(G.front,support(e,S.c(:,ii),S.Q(:,:,ii),D));end
  G.initialSide=max(d'*(goal-p),D.ep);G.timeLeft=0;
 end
end
if ~G.active,return;end
% Generate a bounded next-acceleration proposal without jumping the HLC jet.
% Position/velocity/acceleration at the CURRENT reference are not jumped
% to the distant waypoint. A bounded jerk encodes the proposal instead.
[j,G,feasible]=naturalJerk(p,v,a,before,D,G);
diag.lateralHorizon=G.timeLeft+D.H;diag.lateralPlanFeasible=feasible;
[Y,proposal,diag]=makeProposal(Y,S,D,p,v,a,j,G,diag,3*(rel(1)-1)+1);
end

function [j,G,feasible]=naturalJerk(p,v,a,before,D,G)
% Receding quintic: lateral position, velocity and acceleration match the
% committed state; terminal lateral position is the support goal, with v=a=0.
% This is a performance proposal, NOT the certified ZOH stopping witness.
d=G.direction;e=G.axis;H=D.H;
if D.nativeGuidance
 out=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(6,p,v,a,before(1:3),before(5:7),d,e,G.goal,[H;D.Jmax;D.Amax;D.AZ;max(G.initialSide,D.ep);G.timeLeft]);
 j=out(1:3);G.timeLeft=out(4);feasible=logical(out(5));return;
end
rem=d'*(G.goal-p);vd=d'*v;ad=d'*a;
L=max(G.initialSide,D.ep);lambda=min(.65,(D.Jmax/L)^(1/3));
% Bounded fallback if the scalar polynomial cannot meet the limits.
jd=lambda^3*rem-3*lambda^2*vd-3*lambda*ad;
T=max(4*H,G.timeLeft);feasible=false;
for k=1:40
 c3=(10*rem-6*vd*T-1.5*ad*T*T)/T^3;
 c4=(-15*rem+8*vd*T+1.5*ad*T*T)/T^4;
 c5=(6*rem-3*vd*T-.5*ad*T*T)/T^5;
 % j(s)=A*s^2+B*s+C, s=t/T; evaluate exact scalar extrema.
 A=60*c5*T*T;B=24*c4*T;C=6*c3;
 jm=max(abs(C),abs(A+B+C));am=max(abs(ad),abs(ad+T*(C+B/2+A/3)));
 if abs(A)>1e-18
  r=-B/(2*A);if r>0&&r<1,jm=max(jm,abs((A*r+B)*r+C));end
  disc=B*B-4*A*C;
  if disc>=0
   sg=1;if B<0,sg=-1;end
   q=-.5*(B+sg*sqrt(disc));
   if abs(q)>1e-30,am=max([am,accAt(q/A),accAt(C/q)]);else,am=max(am,accAt(-B/(2*A)));end
  end
 elseif abs(B)>1e-18
  am=max(am,accAt(-C/B));
 end
 if isfinite(jm)&&isfinite(am)&&jm<=.9*D.Jmax&&am<=D.Amax
  feasible=true;jd=C;break;
 end
 T=T*1.25;
end
if feasible,G.timeLeft=max(4*H,T-H);else,G.timeLeft=0;end
jd=min(D.Jmax,max(-D.Jmax,jd));
f=min(1,max(0,1-max(0,rem)/L));beta=f*f*(3-2*f);
forward=max(0,e'*(before(5:7)+.65/3*(before(1:3)-p)));
target=e*(beta*min(1.8,forward));
% Allocate the residual Euclidean jerk budget to the orthogonal motion.
jo=3*.65^2*(target-v)-3*.65*a;jo=jo-d*(d'*jo);
jo=jo*min(1,sqrt(max(0,D.Jmax^2-jd^2))/max(norm(jo),1e-15));
j=d*jd+jo;
 function z=accAt(r)
 z=0;if r>0&&r<1,z=abs(ad+T*r*(C+r*(B/2+r*A/3)));end
 end
end

function [Y,proposal,diag]=makeProposal(Y,S,D,p,v,a,j,G,diag,row)
H=D.H;
des=a+H*j;des(3)=min(D.AZ,max(-D.AZ,des(3)));
des=des*min(1,D.Amax/max(norm(des),1e-15));
d=des-a;d=d*min(1,max(0,D.Jmax*H-1e-9)/max(norm(d),1e-15));j=d/H;
% The issued HLC jet is separately replaced by the committed cubic in
% CBF_ARPI_MOTION_REFERENCE. This jet encodes a proposal, not an applied hold.
jet=[p,v,a,j,zeros(3,3)];
for k=0:6,Y(4*k+(1:3))=jet(:,k+1);end
proposal=struct('tick',S.tick,'row',row,'desiredAcceleration',a+H*j);
diag.active=true;diag.goal=G.goal;diag.direction=G.direction;
diag.distance=abs(G.direction'*(G.goal-p));diag.jet=jet;diag.front=G.front;diag.sideRemaining=G.direction'*(G.goal-p);
end

function ix=relevant(p,e,S,D)
if D.nativeGuidance
 ix=find(CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(4,S.c,reshape(S.Q,9,[]),D.parts.',p,e,[D.ep;D.clear;D.theta_cable])>0);return;
end
ix=zeros(0,1);
for i=1:numel(S.ids)
 c=S.c(:,i);Q=S.Q(:,:,i);
 if support(e,c,Q,D)<=e'*p,continue;end
 r=p-c-e*(e'*(p-c));
 if norm(r)>1e-8
  d=r/norm(r);
  if d'*p>support(d,c,Q,D)+D.ep,continue;end
 end
 ix(end+1,1)=i; %#ok<AGROW>
end
end

function [ok,goal,d]=chooseGoal(p,v,e,ref,S,D,ix,prev)
% Numerical angular brackets are solver seeds, not allowed flight directions.
% Use physical geometry and motion to define the basis, with a deterministic
% coordinate tie break only if the problem is exactly axially symmetric.
P=eye(3)-e*e';seeds=P*[p-S.c(:,ix),v,[0;0;1]];
for k=ix(:)'
 [U,~]=eig(P*S.Q(:,:,k)*P);seeds=[seeds,P*U]; %#ok<AGROW>
end
[~,k]=max(sum(seeds.^2,1));q=seeds(:,k);
if norm(q)<1e-10,[~,k]=min(abs(e));q=P(:,k);end
q=q/norm(q);w=cross(e,q);w=w/norm(w);
if D.nativeGuidance
 use=~isempty(prev);if ~use,prev=zeros(3,1);end
 r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(2,q,w,S.c(:,ix),reshape(S.Q(:,:,ix),9,[]),D.parts.',[D.ep;D.clear;D.theta_cable;D.Amax;D.ground],p,v,ref,S.N.',S.b,prev,double(use));
 ok=isfinite(r(1))&&r(1)<1e6;goal=r(2:4);d=r(5:7);return;
end
% Bounded work: 32 vectorized coarse evaluations and at most 4 refined
% continuous local minima. This is not a global optimality certificate.
theta=(0:31)*(2*pi/32)-pi;f=cost(theta);
ixm=find(f<=circshift(f,[0 1])&f<=circshift(f,[0 -1]));
if isempty(ixm),[~,ixm]=min(f);end
[~,ord]=sort(f(ixm));ixm=ixm(ord(1:min(4,numel(ord))));
lo=theta(ixm)-2*pi/32;hi=theta(ixm)+2*pi/32;
g=(sqrt(5)-1)/2;
for k=1:12
 x=hi-g*(hi-lo);y=lo+g*(hi-lo);
 choose=cost(x)<=cost(y);hi(choose)=y(choose);lo(~choose)=x(~choose);
end
% Refine the continuous variable; include boundary seeds for non-smooth costs.
[ff,gg,dd]=cost([theta(ixm),(lo+hi)/2]);[fbest,k]=min(ff);
ok=isfinite(fbest)&&fbest<1e6;goal=zeros(3,1);d=goal;
if ok,goal=gg(:,k);d=dd(:,k);end

 function [f,goals,dirs]=cost(th)
 dirs=q*cos(th(:)')+w*sin(th(:)');
 off=-inf(1,size(dirs,2));
 for i=ix(:)',off=max(off,support(dirs,S.c(:,i),S.Q(:,:,i),D));end
 dist=max(0,off+.6*D.ep-p'*dirs);goals=p+dirs.*dist;
 % Existing planes are performance penalties here, not duplicated safety
 % constraints. Future intent is not required to lie in today's stop set.
 viol=sum(max(0,S.b-S.N*goals),1);
 f=dist+2*max(0,off+.6*D.ep-ref'*dirs)+2*viol+max(0,-v'*dirs).^2/(2*max(D.Amax,1e-12));
 if ~isempty(prev),f=f+.65*(1-prev'*dirs);end
 f(goals(3,:)<D.ground|dist<1e-8)=1e6;
 end
end

function h=support(n,c,Q,D)
% Identical to CBF_ARPI_ADAPTIVE_FLIGHT_STEP/bestPlane's support bound.
% n is 3 x number of unit normals.
nz=n(3,:);nxy=sqrt(sum(n(1:2,:).^2,1));
dq=2*sin(D.theta_cable/2);ss=sin(D.theta_cable);cc=1-cos(D.theta_cable);
r=-inf(1,size(n,2));
for k=1:size(D.parts,1)
 si=D.parts(k,1);base=D.parts(k,2);delta=D.parts(k,3);
 old=si*dq+sqrt(base+delta*min(1,abs(nz)+dq).^2);
 rad=sqrt(base+delta);rh=sqrt(base+delta*ss^2);
 cable=si*(ss*nxy+cc*max(nz,0));
 r=max(r,D.ep+D.clear+min(old,cable+min(rad,rh*nxy+rad*abs(nz)))-si*nz);
end
h=c'*n+sqrt(max(0,sum(n.*(Q*n),1)))+r;
end

function h=supportAll(n,S,D)
if D.nativeGuidance
 h=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(1,n,S.c,reshape(S.Q,9,[]),D.parts.',[D.ep;D.clear;D.theta_cable]);
else
 h=zeros(size(n,2),numel(S.ids));for i=1:numel(S.ids),h(:,i)=support(n,S.c(:,i),S.Q(:,:,i),D).';end
end
end
function ok=returnCorridor(p,v,Y,e,S,D)
% Segment separation is only a return proposal, not a dynamic certificate.
if D.nativeGuidance
 r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(5,S.c,reshape(S.Q,9,[]),D.parts.',p,v,Y(1:3),Y(5:7),e,[D.H;D.Jmax;D.Amax;D.sensor_radius;D.ep;D.clear;D.theta_cable]);ok=r(1)==1;return;
end
off=Y(1:3)-p;off=off-e*(e'*off);dist=norm(off);
T=max([D.H,(60*dist/(.9*D.Jmax))^(1/3),sqrt((10/sqrt(3))*dist/D.Amax)]);
reach=min(D.sensor_radius,max([0,e'*v,e'*Y(5:7)])*T);goal=p+off+e*reach;seg=goal-p;ss=seg'*seg;ok=false;
for i=1:numel(S.ids)
 c=S.c(:,i);t=min(1,max(0,seg'*(c-p)/max(ss,1e-30)));n=p+t*seg-c;
 if norm(n)<1e-12,return;end
 n=n/norm(n);if min(n'*p,n'*goal)<=support(n,c,S.Q(:,:,i),D)+.6*D.ep,return;end
end
ok=true;
end
function o=defaults(o)
% Old call sites use the old MATLAB guide unless new options are explicit.
for name={'native','earlyIntervention','reselectOnDetection','previewPassage','corridorReturn','geometryLimited'}
 if ~isfield(o,name{1}),o.(name{1})=false;end
end
end
