function [pass,M,stats]=CBF_RPI_POLYTOPE_AUDIT(D,P,limits)
% Offline audit in float64, NOT directed-rounding or independent nonlinear proof.
N=size(P.hs,2);n=size(P.base,1);M=zeros(N*n,16);Ac=D.F+D.G*D.K;K=D.K;A=D.A;B=D.B;
W=[D.G*K*diag(D.E),D.G*diag(D.DU)];base=[eye(16);K;A+B*K];
for k=1:9,W=[W,D.Q(:,:,k)*diag(D.r)];base=[base;D.Q(:,:,k)*(A+B*K)];end %#ok<AGROW>
W=[W,eye(16)*D.tail*sum(D.r),D.Ls*diag(D.l),diag(D.j)];
res=max([max(abs(W-P.W),[],'all'),max(abs(base-P.base),[],'all'),max(abs(Ac-P.Ac),[],'all')]);
T=base;shift=Inf;inner=Inf;terminal=-Inf;coord=min(P.h0-P.hs(1:16,1));
for k=1:N
 h=P.hs(:,k);w=sum(abs(T*W),2);inner=min(inner,min(h-sum(abs(T*D.C),2)));M((k-1)*n+(1:n),:)=T./h;
 T=T*Ac;
 if k<N,shift=min(shift,min(h-P.hs(:,k+1)-w));else,terminal=min(h-abs(T)*P.h0-w);end
end
s=P.hs(:,1);ct=s(17:20)+abs(K)*D.E+D.DU;f=s(21:36)+abs(B)*(abs(K)*D.E+D.DU);eh=zeros(16,1);qbound=zeros(16,1);
for k=1:9,eh=eh+abs(D.Q(:,:,k)*B*K)*D.E+abs(D.Q(:,:,k)*B)*D.DU;qbound=qbound+s(36+(k-1)*16+(1:16));end
h=s(1:16)+qbound+eh+D.tail*sum(f)+D.Qabs*D.r+D.tail*sum(D.r);
r=remFixed(h,ct,D,sqrt((D.g+D.AZ)^2+D.Amax^2));j=jumpFixed(h,D.l(1));
body=atan2(D.Amax,D.g-D.AZ)+2*asin(norm(h(7:9))/2);cable=atan2(D.Amax,D.g-D.AZ)+asin(norm(h(13:14)));
inputSlack=min([[(D.m+D.center)*(D.g-D.AZ);0;0;0]-ct-D.lo;D.hi-[(D.m+D.center)*sqrt((D.g+D.AZ)^2+D.Amax^2);0;0;0]-ct]);
stats=[res,coord,shift,terminal,inner,min(D.h-h),min(D.ct-ct),min(D.r-r),min(D.j-j),inputSlack,limits(1)-body,limits(2)-cable];
pass=res<1e-12&&all(isfinite(stats))&&all(P.hs(:)>0)&&min(stats(2:end))>0;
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
