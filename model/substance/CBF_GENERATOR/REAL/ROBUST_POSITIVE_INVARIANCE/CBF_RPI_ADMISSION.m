function [ok,info] = CBF_RPI_ADMISSION(zh,ud,a,an,D)
%#codegen
% Research-only one-hold sufficient condition for new candidate Z_N.
% NOT a standalone safety filter: no obstacle/region/COMMIT, no live flag.
% D is generated from NEW Minkowski candidate, never from legacy M.
% Local error components and continuous-time remainder assumptions are conditional.
ok=false;info=zeros(12,1);info(1)=-1;info(2:6)=-Inf;
if any(~isfinite([zh;ud;a;an])) || norm(a)>D.Amax || norm(an)>D.Amax || abs(a(3))>D.AZ || abs(an(3))>D.AZ || norm(an-a)>D.H*D.Jmax,return;end
[ge,qa]=trimQ(a,D.g);[~,qb]=trimQ(an,D.g);
u=ud+[(D.m+D.center)*ge;0;0;0];
% ct bounds the K-feedback proof, not every admissible command.
% For a fresh command the hold enclosure, local remainder/jump checks, and
% successor witness below are all mandatory, including physical DU.
if any(u-D.DU<D.lo)||any(u+D.DU>D.hi),info(1)=-2;return;end
qd=qmult([qb(1);-qb(2:4)],qa);if qd(1)<0,qd=-qd;end;dv=2*qd(2:4);
if norm(dv)>D.l(1),info(1)=-3;return;end
% Current true-state uncertainty inclusion, constructive inner-zonotope witness.
[cur,cs,ci]=witness(zh,D.currentReserve,D);info(2)=cs;info(7)=ci;
if ~cur,info(1)=-4;return;end
% Bootstrap using global candidate remainder. A strict hold enclosure inside the
% candidate box is required before using local remainder; do not clip unsafe r.
w=D.A*zh+D.B*ud;
h=abs(zh)+D.E+D.tail*(norm(w,Inf)+D.AEinf+D.BDUinf);
for k=1:9,h=h+abs(D.Q(:,:,k)*w)+D.QAE(:,k)+D.QBDU(:,k);end
h=h+D.Qabs*D.r+D.tail*sum(D.r);
info(3)=min((D.h-h)./max(D.h,1e-14));
if info(3)<1e-9,info(1)=-5;return;end
rl=remFixed(h,abs(ud)+D.DU,D,ge);jl=jumpFixed(h,norm(dv));
% Use a global envelope independently evaluated at all allowed trim accelerations
% in the generator. Local bounds must fit it, no assumed truncation of violation.
info(4)=min(D.r-rl);info(5)=min(D.j-jl);
if any(~isfinite([rl;jl]))||any(rl>D.r)||any(jl>D.j),info(1)=-6;return;end
c=D.F*zh+D.G*ud+D.Ls*dv;
reserve=D.errReserve+D.duReserve+D.resMap*rl+D.jumpMap*jl;
% Certificate includes reconstruction residual and inverse-map residual allowance.
[good,sl,it]=witness(c,reserve,D);info(6)=sl;info(8)=it;
info(9)=min(1-abs(D.R*c)-reserve);info(10)=min(1-abs(D.R*zh)-D.currentReserve);
info(11)=norm(h,Inf);info(12)=norm(rl,Inf);
if ~good,info(1)=-7;return;end
ok=true;info(1)=1;
end
function [ok,sl,it]=witness(c,reserve,D)
% Alternating projection between coefficient box and affine equality.
% Last iterate is NEVER accepted just because the iteration ended.
% Exact-arithmetic residual bound: right inverse R*(C*R)^(-1).
y=D.R*c;target=c./D.scale;lim=1-reserve-1e-6;
ok=false;sl=-Inf;it=0;if any(lim<=0),return;end
for k=0:256
 residual=target-D.Cs*y;
 sl=min(1-reserve-abs(y)-D.repairRow*norm(residual,Inf));
 if sl>=1e-8,ok=true;it=k;return;end
 if k==256,it=k;return;end
 y=min(lim,max(-lim,y));y=y+D.Rs*(target-D.Cs*y);
end
end
function [ge,Q]=trimQ(a,g)
s=a+[0;0;g];ge=norm(s);Q=[ge+s(3);-s(2);s(1);0];Q=Q/norm(Q);
end
function q=qmult(a,b)
q=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
function r=remFixed(z,ctrl,D,ge)
a=norm(z(7:9));q=norm(z(13:14));dd=norm(z(15:16));
if a>=1||q>=1,r=Inf(16,1);return;end
eta0=1/(D.m+D.center);etamax=1/(D.m+D.center-D.width/2);
etad=max(abs(1./(D.m+D.center+[-D.width;D.width]/2)-eta0));
% Global acceleration range used consistently with candidate generation.
ge=max(ge,sqrt((D.g+D.AZ)^2+D.Amax^2));dg=max(ge-D.g,D.AZ);
dt=ctrl(1);T0=(D.m+D.center)*ge;T=T0+dt;
q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);qd=dd/qz;
dotb=1-cos(min(pi,2*asin(a/2)+asin(q)));
fdev=etad*T0+etamax*(dt+T*dotb+D.mu*qd^2)+dg;
vert=etad*T+etamax*(T*dotb+D.mu*qd^2)+etamax*(T+D.mu*qd^2)*(1-qz);
ac=z(7:9);wc=z(10:12);
att=(1-q0)*wc+.5*(ac([3,1,2]).*wc([2,3,1])+ac([2,3,1]).*wc([3,1,2]));
gy=abs(D.J([3,1,2])-D.J([2,3,1]))./D.J.*wc([3,1,2]).*wc([2,3,1]);
bhe=(1-q0)*ac([2,1])+.5*ac(1:2)*ac(3);
qdd=qd^2*z(13:14)+T/D.mu*(bhe+dotb*z(13:14))+(dt+(D.m+D.center)*dg)/D.mu*(ac([2,1])+z(13:14));
r=[zeros(3,1);fdev*z(13:14);vert;att;gy;zeros(2,1);qdd];
end
function j=jumpFixed(z,s)
q=norm(z(13:14));a=norm(z(7:9));if q>=1||a>=1||s>=2,j=Inf(16,1);return;end
qd=norm(z(15:16))/sqrt(1-q*q);delta=2*asin(s/2);q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);
atterr=(1-cos(delta/2))*a+(1-q0)*s+.5*s*a;
qerr=(1-cos(delta/2))*s+.5*s*s+s*sqrt(q*q+(1-qz)^2);
j=[repmat(s*norm(z(1:3)),3,1);repmat(s*norm(z(4:6)),3,1);repmat(atterr,3,1);zeros(3,1);repmat(qerr,2,1);repmat(s*qd,2,1)];
end
