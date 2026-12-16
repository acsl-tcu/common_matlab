function out=CBF_REAL_JOINT_SD_CAUSAL_INFORMATION(action,varargin)
% Conditional deterministic set observer for original taut cable, fixed mass
% interval, known applied ZOH, synchronous bounded measurements. No EKF P,
% truth, future data, disturbance or numerical roundoff certification.
switch char(action)
 case 'init',out=initialize(varargin{:});
 case 'advance',out=advance(varargin{:});
 case 'selftest',out=selftest();
 otherwise,error('CBFInfo:Action','Unknown action.');
end
end
function S=initialize(y,t,p,m,H,noise,rates)
validateattributes(noise,{'numeric'},{'vector','numel',3,'finite','nonnegative','real'});
validateattributes(rates,{'numeric'},{'vector','numel',2,'finite','nonnegative','real'});
validateattributes(m,{'numeric'},{'vector','numel',2,'positive','finite','real'});
assert(m(1)<=m(2)&&p.m>0&&p.L>0&&all(p.J>0)&&H>0,'CBFInfo:Parameters','Invalid physical parameters.');
assert(sum(noise(1:2))<p.L&&noise(3)<pi/4,'CBFInfo:Noise','Measurement error does not ensure a valid chart.');
S=struct('p',p,'m',m(:),'H',H,'noise',noise(:),'rates',rates(:),'time',t,'M',measurement(y,p,noise), ...
 'holds',struct([]),'ready',false,'x',nan(19,1),'radius',inf(6,1),'windows',zeros(3,1),'oneStepRadius',inf(6,1),'maxWindow',32,'conditionalOnly',true);
end
function M=measurement(y,p,noise)
validateattributes(y,{'numeric'},{'vector','numel',12,'finite','real'});y=y(:);
Q=eulerQuat(y(4:6));q=y(7:9)-y(1:3);assert(norm(q)>0,'CBFInfo:Cable','Degenerate cable measurement.');q=q/norm(q);
% For true relative position L*q, perturbation norm <= d < L implies
% the ray angle <= asin(d/L), from distance to the measured ray.
angle=asin(sum(noise(1:2))/p.L);
M=struct('pL',y(7:9),'pQ',y(1:3),'Q',Q,'q',q,'b',axis3(Q),'eqAngle',angle,'eq',2*sin(angle/2));
end
function S=advance(S,y,t,u)
p=S.p;H=S.H;N=S.noise;J=p.J(:);g=p.g;u=u(:);
assert(abs(t-S.time-H)<1e-7,'CBFInfo:Clock','The applied interval must equal the controller period.');
validateattributes(u,{'numeric'},{'vector','numel',4,'real','finite'});assert(u(1)>=0,'CBFInfo:Thrust','Negative thrust is outside the model.');
M0=S.M(end);M=measurement(y,p,N);er=N(3);eq=M.eq;ep=N(1);Ta=u(1)/(p.m*p.L);a=u(2:4)./J;
gyro=(max(J)-min(J))/(2*min(J));eta=1./(p.m+S.m);kap=p.m*p.L*eta;
% Energy and tangential cable speed give hold-wide bounds from the prior.
W=(sqrt(max(J))*S.rates(1)+H*norm(u(2:4)./sqrt(J)))/sqrt(min(J));V=S.rates(2)+H*Ta;
sec=angularSecant(M0.Q,M.Q,H);ds=(M.q-M0.q)/H;
% Every tightening is an upper bound on the same actual hold-wide speed.
% Quaternion vector chart derivative = (s I + [v]_x) omega.
for j=1:5
 delta=er+H*W;assert(delta+er<pi,'CBFInfo:Chart','Rotation chart cannot be certified.');
 cw=(1-cos(delta/2)+sin(delta/2))*W+2*er/H;
 W=min(W,norm(sec)+cw+H/2*(norm(a)+gyro*W^2));
end
bd=min(2,er+H*W);
for j=1:5
 qd=min(2,eq+H*V);Aq=V^2+Ta*min(1,norm(M.q+M.b)+qd+bd);
 V=min(V,norm(ds)+2*eq/H+H/2*Aq);
end
qd=min(2,eq+H*V);Aq=V^2+Ta*min(1,norm(M.q+M.b)+qd+bd);dd=H/2*Aq+2*eq/H;
% qdd = -|qdot|^2 q - Ta (I-qq') b. Approximate with measured endpoints
% and the measured secant; bound every residual for the entire hold.
qdd=-norm(ds)^2*M.q-Ta*(M.b-M.q*(M.q'*M.b));
qe=(V+norm(ds))*dd+norm(ds)^2*qd+Ta*(bd+2*qd);
% pLdd = T/(mQ+mL)*b - g*e3 + k(mL)*qdd. Mass is constant in range.
acc=u(1)*mean(eta)*M.b-[0;0;g]+mean(kap)*qdd;
ae=u(1)*(max(eta)*bd+(max(eta)-min(eta))/2)+max(kap)*qe+(max(kap)-min(kap))/2*norm(qdd);
F=struct('a',a,'gyroResidual',gyro*W^2,'W',W,'V',V,'qdd',qdd,'qe',qe,'acc',acc,'ae',ae);
S.M(end+1)=M;if isempty(S.holds),S.holds=F;else,S.holds(end+1)=F;end
if numel(S.holds)>S.maxWindow,S.holds=S.holds(end-S.maxWindow+1:end);S.M=S.M(end-S.maxWindow:end);end
% For f''(s) in a ball about known piecewise a_j:
% f'(t) = (f(t)-f(t-D))/D + integral((s-t+D)*f''(s)/D ds).
% The weight is nonnegative. Each candidate is a sound ball; choosing the
% smallest radius separately for each block preserves the product bound.
best=[Inf;Inf;Inf];one=best;om=zeros(3,1);dc=om;v=om;wins=zeros(3,1);
for n=[1 2 4 8 16 32]
 if n>numel(S.holds),continue;end
 F=S.holds(end-n+1:end);Mold=S.M(end-n);D=n*H;w=H*((1:n)-.5)/n;
 delta=er+H*sum([F.W]);
 if delta+er<pi
  % Relative quaternion chart around CURRENT measured quaternion. Every
  % true endpoint uses the same hemisphere. Bound integral chart residual
  % by a common chart angle and the actual per-hold speed bounds.
  as=angularSecant(Mold.Q,M.Q,D);ec=(1-cos(delta/2)+sin(delta/2))*mean([F.W])+2*er/D;
  omj=as+reshape([F.a],3,n)*w(:);ej=ec+[F.gyroResidual]*w(:);
  if ej<best(1),best(1)=ej;om=omj;wins(1)=n;end
 end
 dj=(M.q-Mold.q)/D+reshape([F.qdd],3,n)*w(:);dj=dj-M.q*(M.q'*dj);
 ej=2*eq/D+[F.qe]*w(:)+V*eq;
 if ej<best(2),best(2)=ej;dc=dj;wins(2)=n;end
 vj=(M.pL-Mold.pL)/D+reshape([F.acc],3,n)*w(:);ej=2*ep/D+[F.ae]*w(:);
 if ej<best(3),best(3)=ej;v=vj;wins(3)=n;end
 if n==1,one=best;end
end
assert(all(isfinite(best)),'CBFInfo:NoChart','No valid window.');
S.rates=[min(W,norm(om)+best(1));min(V,norm(dc)+best(2))];S.time=t;
S.x=[M.Q;om;M.pL;v;M.q;cross(M.q,dc)];S.radius=[ep;best(3);er;M.eqAngle;best(2);sqrt(max(J))*best(1)];S.windows=wins;S.oneStepRadius=[ep;one(3);er;M.eqAngle;one(2);sqrt(max(J))*one(1)];S.ready=true;
end
function s=angularSecant(Q0,Q1,H)
r=qp([Q1(1);-Q1(2:4)],Q0);if r(1)<0,r=-r;end;s=-2*r(2:4)/H;
end
function Q=eulerQuat(e)
c=cos(e(:)/2);s=sin(e(:)/2);Q=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];Q=Q/norm(Q);
end
function b=axis3(Q)
s=Q(1);v=Q(2:4);b=[2*(v(1)*v(3)+s*v(2));2*(v(2)*v(3)-s*v(1));s*s-v(1)^2-v(2)^2+v(3)^2];
end
function c=qp(a,b)
c=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
function R=selftest()
% Exact hover and constant vertical acceleration with unknown fixed mass.
p=struct('m',.762,'L',2,'J',[.022;.03;.048],'g',9.81);m=[.1;.2];H=.025;T=10;M=.15;a=T/(p.m+M)-p.g;v0=.2;
y=@(t)[0;0;4+v0*t+.5*a*t*t;zeros(3,1);0;0;2+v0*t+.5*a*t*t;0;0;-1];
S=initialize(y(0),0,p,m,H,[1e-6;1e-6;1e-6],[3;3]);worst=Inf;
for k=1:40
 S=advance(S,y(k*H),k*H,[T;zeros(3,1)]);e=abs(S.x(13)-(v0+a*k*H));worst=min(worst,S.radius(2)-e);
 assert(e<=S.radius(2)&&norm(S.x(5:7))<=S.radius(6)/sqrt(max(p.J)),'CBFInfo:Selftest','Analytic trajectory not enclosed.');
end
rejected=false;try,advance(S,y(41*H),42*H,[T;zeros(3,1)]);catch ME,rejected=strcmp(ME.identifier,'CBFInfo:Clock');end
assert(rejected,'CBFInfo:Selftest','An invalid time interval was not rejected.');
R=struct('passed',true,'timeMutationRejected',rejected,'cycles',40,'minVelocitySlack',worst,'maxWindow',max(S.windows),'conditionalOnly',true);
end
