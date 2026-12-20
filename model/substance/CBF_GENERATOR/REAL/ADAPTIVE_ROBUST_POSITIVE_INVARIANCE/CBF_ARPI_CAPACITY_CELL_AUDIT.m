function [M,stats]=CBF_ARPI_CAPACITY_CELL_AUDIT(d)
% Independently reconstruct the nominal matrices, hold remainder and finite
% preimage polytope. Float64 audit, not directed rounding.
H=d.H;m=d.m;g=d.g;L=d.L;c=mean(d.interval);J=d.J;
assert(numel(J)==3&&all(isfinite(J))&&all(J>0)&&min([H,m,g,L])>0&&all(isfinite([H,m,g,L])));
assert(numel(d.interval)==2&&d.interval(1)>=0&&d.interval(2)>d.interval(1)&&d.interval(2)<=d.hi(1)/g-m+1e-12);
assert(all(isfinite(d.E))&&all(d.E>=0)&&all(isfinite(d.DU))&&all(d.DU>=0)&&all(d.lo<d.hi));
assert(d.Amax>0&&d.AZ>=0&&d.AZ<g&&d.AZ<=d.Amax&&d.Jmax>0);
A=zeros(16);B=zeros(16,4);Ls=zeros(16,3);
A(1:3,4:6)=eye(3);A(4:5,13:14)=-g*eye(2);A(7:9,10:12)=eye(3);A(13:14,15:16)=eye(2);k=(m+c)*g/(m*L);A(15,8)=-k;A(16,7)=k;A(15:16,13:14)=-k*eye(2);B(6,1)=1/(m+c);B(10:12,2:4)=diag(1./J);Ls(7:9,:)=eye(3);Ls(13,2)=-1;Ls(14,1)=1;
Z=expm(H*[A,B;zeros(4,20)]);F=Z(1:16,1:16);G=Z(1:16,17:20);Q=zeros(16,16,9);
for i=1:9,Q(:,:,i)=A^(i-1)*H^i/factorial(i);end
x=H*norm(A,inf);assert(x<11);tail=H*x^9/factorial(10)/(1-x/11);s=d.Jmax*H/(g-d.AZ)*sqrt(2/(1+(g-d.AZ)/hypot(g-d.AZ,d.Amax)));
res=max(abs([A(:)-d.A(:);B(:)-d.B(:);F(:)-d.F(:);G(:)-d.G(:);Q(:)-d.Q(:);Ls(:)-d.Ls(:);tail-d.tail;s-d.l]));assert(res<1e-11);
% Use the supplied, independently checked coefficients for the finite row audit.
A=d.A;B=d.B;F=d.F;G=d.G;Q=d.Q;K=d.K;Ac=F+G*K;base=[eye(16);K;A+B*K];W=[G*K*diag(d.E),G*diag(d.DU)];
for k=1:9,base=[base;Q(:,:,k)*(A+B*K)];W=[W,Q(:,:,k)*diag(d.r)];end %#ok<AGROW>
W=[W,eye(16)*d.tail*sum(d.r),d.Ls*diag(d.l),diag(d.j)];wr=max(abs([W(:)-d.W(:);base(:)-d.base(:)]));assert(wr<1e-11);
n=size(d.hs,2);nr=size(base,1);M=zeros(n*nr,16);T=base;shift=Inf;terminal=-Inf;
for k=1:n
 h=d.hs(:,k);w=sum(abs(T*W),2);M((k-1)*nr+(1:nr),:)=T./h;T=T*Ac;
 if k<n,shift=min(shift,min(h-d.hs(:,k+1)-w));else,terminal=min(h-abs(T)*d.h0-w);end
end
coord=min(d.h0-d.hs(1:16,1));sup=d.hs(:,1);ct=sup(17:20)+abs(K)*d.E+d.DU;f=sup(21:36)+abs(B)*(abs(K)*d.E+d.DU);eh=zeros(16,1);qb=eh;
for k=1:9,eh=eh+abs(Q(:,:,k)*B*K)*d.E+abs(Q(:,:,k)*B)*d.DU;qb=qb+sup(36+(k-1)*16+(1:16));end
h=sup(1:16)+qb+eh+d.tail*sum(f)+sum(abs(Q),3)*d.r+d.tail*sum(d.r);assert(max(abs(h-d.h))<1e-10&&max(abs(ct-d.ct))<1e-10);
r=remAdaptive(h,ct,d);j=jumpBound(h,d.l(1));ge=hypot(g+d.AZ,d.Amax);input=min([[(m+d.interval(1))*(g-d.AZ);0;0;0]-ct-d.lo;d.hi-[(m+d.interval(2))*ge;0;0;0]-ct]);body=d.bodyLimit-atan2(d.Amax,g-d.AZ)-2*asin(norm(h(7:9))/2);cable=d.cableLimit-atan2(d.Amax,g-d.AZ)-asin(norm(h(13:14)));
% Rows redundant over the first 16 coordinate constraints may be omitted.
keep=abs(M)*sup(1:16)>1-1e-8;keep(1:16)=true;M=M(keep,:);stats=[res,wr,coord,shift,terminal,min(d.r-r),min(d.j-j),input,body,cable,size(M,1)];assert(all(isfinite(stats))&&all(stats(3:10)>0));
end
function r=remAdaptive(z,ct,D)
a=norm(z(7:9));q=norm(z(13:14));dd=norm(z(15:16));assert(a<1&&q<1);m=D.m;c=mean(D.interval);eta0=1/(m+c);etamax=1/(m+D.interval(1));etad=max(abs(1./(m+D.interval)-eta0));mu=m*D.L;ge=hypot(D.g+D.AZ,D.Amax);dg=max(ge-D.g,D.AZ);dt=ct(1);T=(m+D.interval(2))*ge+dt;q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);qd=dd/qz;dotb=1-cos(min(pi,2*asin(a/2)+asin(q)));
fdev=etamax*(D.eps*ge+dt+T*dotb+mu*qd^2)+dg;vert=etamax*D.eps*ge+etad*dt+etamax*(T*dotb+mu*qd^2)+etamax*(T+mu*qd^2)*(1-qz);ac=z(7:9);wc=z(10:12);J=D.J;att=(1-q0)*wc+.5*(ac([3,1,2]).*wc([2,3,1])+ac([2,3,1]).*wc([3,1,2]));gy=abs(J([3,1,2])-J([2,3,1]))./J.*wc([3,1,2]).*wc([2,3,1]);bhe=(1-q0)*ac([2,1])+.5*ac(1:2)*ac(3);qdd=qd^2*z(13:14)+T/mu*(bhe+dotb*z(13:14))+(dt+(m+D.interval(2))*dg+diff(D.interval)/2*D.g)/mu*(ac([2,1])+z(13:14));r=[zeros(3,1);fdev*z(13:14);vert;att;gy;zeros(2,1);qdd];
end
function j=jumpBound(z,s)
q=norm(z(13:14));a=norm(z(7:9));assert(q<1&&a<1&&s<2);qd=norm(z(15:16))/sqrt(1-q*q);delta=2*asin(s/2);q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);at=(1-cos(delta/2))*a+(1-q0)*s+.5*s*a;qe=(1-cos(delta/2))*s+.5*s*s+s*sqrt(q*q+(1-qz)^2);j=[repmat(s*norm(z(1:3)),3,1);repmat(s*norm(z(4:6)),3,1);repmat(at,3,1);zeros(3,1);repmat(qe,2,1);repmat(s*qd,2,1)];
end
