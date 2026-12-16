function [ok,angle,hold,next]=CBF_REAL_JOINT_SD_BATCH_KERNEL_SOURCE(D,P,U,firstOnly)
% Offline candidate batch trial. D/P are immutable packed numerical inputs.
% No truth, future route, geometry search or candidate acceptance here.
n=size(U,2);m=size(D.schedules,1);ok=false(1,n);angle=inf(1,n);
hold=-inf(m,n);next=hold;
% Candidate-independent quantities once per batch, identical association.
angles=zeros(2,size(D.planes,2));
for k=1:size(D.planes,2)
 angles(1,k)=acos(clamp(-D.planes(1:3,k)'*D.bref));
 angles(2,k)=acos(clamp(D.planes(1:3,k)'*D.bref));
end
UM=abs(D.U)*D.M;
for j=1:n
 u=U(:,j);
 if ~P.membership||~all(isfinite(u))||u(1)<=0||u(1)<D.p.Tmin||u(1)>D.p.Tmax||any(abs(u(2:4))>D.p.tauMax),continue;end
 if all(u==P.witness)
  W=D.witnessHold;angle(j)=D.angularEndpointUpper;ah=D.acceleration;cap=D.cap;
 else
  [W,ae]=candidateAngular(D,P.initial,P.xh,u,UM);angle(j)=ae;
  if ~W.valid,continue;end
  ah=accelerationBounds(D,W,u(1),angles);cap=supportBounds(D,W.cableAngle,angles);
 end
 if ~W.valid||~W.physical||angle(j)>D.radius,continue;end
 hold(:,j)=scheduleHold(D.schedules,P.lp-cap,P.lv,ah,D.H);
 lpn=P.lp+D.H*P.lv+.5*D.H^2*ah;lvn=P.lv+D.H*ah;
 next(:,j)=scheduleReserve(D.schedules,lpn-D.cap,lvn,D.acceleration);
 ok(j)=all(hold(:,j)>=0)&&all(next(:,j)>=0)&&D.radius-angle(j)>=D.candidateAngularGuard;
 if ok(j)&&firstOnly,break;end
end
end

function W=holdBounds(D,initial,acc,T,UM)
% Bootstrap on true group norms. Strict containment of the integrated
% derivative bounds proves the chart remains valid throughout [0,H].
Ta=T/D.mu;H=D.H;h=initial;closed=false;W=struct('valid',false,'groups',zeros(4,1),'bodyAngle',0,'cableAngle',0,'qAcceleration',0,'remainder',0,'physical',false);
for it=1:48
 t=h(1);w=h(2);c=h(3);d=h(4);
 if t>=2||c>=1||any(~isfinite(h)),return;end
 rhs=initial+H*[w;acc+D.gyro*w^2;d;Ta*(t+c)+d^2*c/(1-c^2)];
 if all(rhs<h),closed=true;break;end
 h=1.02*max(h,rhs)+1e-14;
end
if ~closed,return;end
t=h(1);w=h(2);c=h(3);d=h(4);s=sqrt(1-t^2/4);theta=2*asin(t/2);gamma=asin(c);
qd2=d^2/(1-c^2);qChord=2*sin(gamma/2);
% Exact nonlinear remainder w.r.t. the fixed proof-thrust linearization.
% |q'b+1|=||q+b||^2/2; ||b-bref||<=||theta_chart||.
n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+Ta*((1-s)*t+.5*t^2+.5*c*(qChord+t)^2)+abs(Ta-D.Ta)*(t+c)];
nb=[repmat(n(1),3,1);repmat(n(2),3,1);zeros(2,1);repmat(n(4),2,1)];
rem=norm(UM*nb);
W=struct('valid',true,'groups',h,'bodyAngle',theta,'cableAngle',gamma,'qAcceleration',hypot(qd2,Ta*sin(min(pi/2,theta+gamma))), ...
 'remainder',rem,'physical',D.beta+theta<=deg2rad(D.p.bodyDeg)&&D.beta+gamma<=deg2rad(D.p.cableDeg)&&theta+gamma<pi/2&&T>0);
end

function cap=supportBounds(D,gamma,angles)
cap=zeros(size(D.planes,2),1);
for j=1:numel(cap)
 S=D.planes(:,j);az=angles(1,j);z=[cos(min(pi,az+gamma)),cos(max(0,az-gamma))];
 % Linear plus sqrt(base+d*z^2) is convex, so both endpoints suffice.
 cap(j)=S(4)+max(S(5)*z+S(8)*sqrt(S(6)+S(7)*z.^2))+1e-6;
 cap(j)=cap(j)+D.clearanceGuard;
end
end
function a=accelerationBounds(D,W,T,angles)
a=zeros(size(D.planes,2),1);
for j=1:numel(a)
 n=D.planes(1:3,j);z=cos(min(pi,angles(2,j)+W.bodyAngle));
 a(j)=min(T*D.eta*z-abs(D.mu*D.eta-D.planes(9,j))*W.qAcceleration)-D.p.g*n(3);
end
end

function [W,angleEnd]=candidateAngular(D,initial,xh,u,UM)
% For T<=Tstar, |A(T)|<=|A(Tstar)| entrywise. The existing nonnegative
% integral M majorizes the matched linearization's integral remainder.
% No frozen-thrust assumption beyond this actual ZOH hold.
a=u(2:4)./D.J;
W=holdBounds(D,initial,norm(a),u(1),UM);angleEnd=Inf;
if ~W.valid,return;end
angleEnd=norm(D.U*(D.F*xh+D.G*a))+D.errFreeEndpoint+W.remainder;
if ~D.candidateMatchedThrust||u(1)>D.proofThrust,return;end
% Already accepted angular candidates need no extra computation.
guard=D.candidateAngularGuard;
if D.radius-angleEnd>=guard,return;end
[F,G]=matchedMap(u(1)/D.mu,D.H);
e=0;
e=e+norm(D.U*F(:,1:3),2)*D.eg(1);
e=e+norm(D.U*F(:,4:6),2)*D.eg(2);
e=e+norm(D.U*F(:,7:8),2)*D.eg(3);
e=e+norm(D.U*F(:,9:10),2)*D.eg(4);
rem=matchedRemainder(D,W,u(1),UM);
bound=norm(D.U*(F*xh+G*a))+e+rem;
% Keep the original bound if it is already tighter. The physical
% bootstrap is identical; neither additional integration nor bisection.
if bound<angleEnd,W.remainder=rem;angleEnd=bound;end
end

function rem=matchedRemainder(D,W,T,UM)
% Same nonlinear remainder, with only the thrust-linearization mismatch
% removed. The certified bootstrap groups already computed are reused.
h=W.groups;t=h(1);w=h(2);c=h(3);d=h(4);
s=sqrt(1-t^2/4);qChord=2*sin(asin(c)/2);qd2=d^2/(1-c^2);
Ta=T/D.mu;
n=[(1-s+.5*t)*w;D.gyro*w^2;0;qd2*c+Ta*((1-s)*t+.5*t^2+.5*c*(qChord+t)^2)];
nb=[repmat(n(1),3,1);repmat(n(2),3,1);zeros(2,1);repmat(n(4),2,1)];
rem=norm(UM*nb);
end

function [F,G]=matchedMap(k,H)
% Exact linear ZOH from y=c+C*t, y''=-k*y+C*a, t''=a.
C=[0 1 0;-1 0 0];w=sqrt(k);s=sin(w*H)/w;c=cos(w*H);
d=2*sin(w*H/2)^2/k;cm=-k*d;
F=eye(10);G=zeros(10,3);F(1:3,4:6)=H*eye(3);
G(1:3,:)=.5*H^2*eye(3);G(4:6,:)=H*eye(3);
F(7:8,:)=0;F(9:10,:)=0;
F(7:8,1:3)=cm*C;F(7:8,4:6)=(s-H)*C;
F(7:8,7:8)=c*eye(2);F(7:8,9:10)=s*eye(2);
F(9:10,1:3)=-k*s*C;F(9:10,4:6)=cm*C;
F(9:10,7:8)=-k*s*eye(2);F(9:10,9:10)=c*eye(2);
G(7:8,:)=(d-.5*H^2)*C;G(9:10,:)=(s-H)*C;
end

function B=scheduleReserve(pairs,h,v,a)
% For each pair: near plane until the tail polynomial is safe forever.
% All quantities are lower bounds and use the same fixed certificate.
B=-Inf(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);b=brake(h(t),v(t),a(t));
 if t==n||b>=0,B(k)=b;continue;end
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te),B(k)=quadraticMin(h(n),v(n),a(n),te);end
end
end
function B=scheduleHold(pairs,h,v,a,H)
% Sufficient union hold bound: full near, full tail, or certified switch
% to a tail polynomial which is nonnegative after its permanent entry.
B=zeros(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);bt=quadraticMin(h(t),v(t),a(t),H);
 if t==n,B(k)=bt;continue;end
 bn=quadraticMin(h(n),v(n),a(n),H);B(k)=max(bt,bn);
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te)&&te<=H
  B(k)=max(B(k),min(0,quadraticMin(h(n),v(n),a(n),te)));
 end
end
end
function t=permanentEntry(h,v,a)
% Smallest time after which h+v*t+a*t^2/2 is nonnegative forever.
if brake(h,v,a)>=0,t=0;return;end
t=Inf;
if a>0
 d=v^2-2*a*h;if d<0,return;end
 if v>=0,t=-2*h/(v+sqrt(d));else,t=(-v+sqrt(d))/a;end
 t=max(0,t);
elseif a==0&&v>0,t=max(0,-h/v);
end
end
function B=brake(h,v,a)
B=h;ii=a>0;B(ii)=h(ii)-min(0,v(ii)).^2./(2*a(ii));B(a<0|(a==0&v<0))=-Inf;
end
function h=quadraticMin(h0,v,a,H)
h=min(h0,h0+H*v+.5*H^2*a);ii=a>0;t=min(H,max(0,-v(ii)./a(ii)));h(ii)=min(h(ii),h0(ii)+v(ii).*t+.5*a(ii).*t.^2);
end
function v=clamp(v),v=max(-1,min(1,v));end
