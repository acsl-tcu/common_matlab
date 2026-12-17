function [stats,M,Fs,Ws] = CBF_ARPI_MASS_JOINT_TUBE_AUDIT(t,C,rate)
% Float64 verification of a shared robust preimage polytope. Never a live bank.
% Python MAT files can encode discrete metadata as int64. Convert BEFORE
% colon/index arithmetic and BEFORE concatenating the floating-point report.
if nargin<3,rate=.004;end
assert(isscalar(rate)&&isfinite(rate)&&rate>=0);
ids=double(t.ids(:)');N=double(t.N);
assert(isscalar(N)&&isfinite(N)&&N>=1&&N==fix(N));
n=numel(ids);assert(n>=2&&all(isfinite(ids))&&all(ids==fix(ids))&&all(ids>=1)&&all(ids<=numel(C))&&all(diff(ids)==1));
C=C(ids);c0=C(1);H=c0.H;
assert(isa(t.F0,'double')&&isa(t.base,'double')&&isa(t.hs,'double')&&isa(t.h0,'double'));
B=eye(16);F0=t.F0;h0=t.h0(:);hs=t.hs;Amax=t.Amax;AZ=t.AZ;Jmax=t.Jmax;
assert(all(isfinite(hs(:)))&&all(hs(:)>0)&&all(isfinite(h0))&&all(h0>0));
assert(Amax>0&&AZ>0&&Jmax>0&&AZ<=Amax&&AZ<c0.g);
Fs=cell(1,n);Ws=cell(1,n);obs=cell(1,n);mr=Inf;mj=Inf;mi=Inf;mb=Inf;mc=Inf;
l=Jmax*H/(c0.g-AZ)*sqrt(2/(1+(c0.g-AZ)/hypot(c0.g-AZ,Amax)));
for k=1:n
 c=C(k);assert(c.H==H&&c.m==c0.m&&c.g==c0.g&&c.L==c0.L&&isequal(c.J,c0.J)&&isequal(c.E,c0.E)&&isequal(c.DU,c0.DU)&&isequal(c.parts,c0.parts)&&c.clearance==c0.clearance&&isequal(c.lo,c0.lo)&&isequal(c.hi,c0.hi)&&c.bodyLimit==c0.bodyLimit&&c.cableLimit==c0.cableLimit);
 assert(Amax<=c.Amax+1e-14&&AZ<=c.AZ+1e-14&&Jmax<=c.Jmax+1e-14);
 B=[B;c.base]; %#ok<AGROW>
 s=hs(16+(k-1)*180+(1:180),1);K=c.K;G=c.G;Q=c.Q;E=c.E;DU=c.DU;r=t.r(:,k);j=t.j(:,k);
 ct=s(17:20)+abs(K)*E+DU;fb=s(21:36)+abs(c.B)*(abs(K)*E+DU);eh=zeros(16,1);terms=eh;
 for q=1:9,eh=eh+abs(Q(:,:,q)*c.B*K)*E+abs(Q(:,:,q)*c.B)*DU;terms=terms+s(36+(q-1)*16+(1:16));end
 h=s(1:16)+terms+eh+c.tail*sum(fb)+sum(abs(Q),3)*r+c.tail*sum(r);
 assert(max(abs(h-t.hold(:,k)))<1e-10&&max(abs(ct-t.ct(:,k)))<1e-10);
 c.Amax=Amax;c.AZ=AZ;c.Jmax=Jmax;c.h=h;c.ct=ct;
 mr=min(mr,min(r-remAdaptive(h,ct,c)));mj=min(mj,min(j-jumpBound(h,l)));
 Fs{k}=c.F+G*K;W=[G*K*diag(E),G*diag(DU)];for q=1:9,W=[W,Q(:,:,q)*diag(r)];end %#ok<AGROW>
 Ws{k}=[W,eye(16)*c.tail*sum(r),c.Ls*diag(repmat(l,3,1)),diag(j)];
 iv=c.interval;g=c.g;m=c.m;ge=hypot(g+AZ,Amax);
 mi=min(mi,min([[(m+iv(1))*(g-AZ);0;0;0]-ct-c.lo;c.hi-[(m+iv(2))*ge;0;0;0]-ct]));
 mb=min(mb,c.bodyLimit-atan2(Amax,g-AZ)-2*asin(norm(h(7:9))/2));mc=min(mc,c.cableLimit-atan2(Amax,g-AZ)-asin(norm(h(13:14))));
 obs{k}=CBF_ARPI_MASS_CAPACITY_CONTRACT(c,rate,1);assert(obs{k}.valid);
end
assert(isequal(B,t.base)&&isequal(size(hs),[size(B,1),N]));assert(max(abs(F0-Fs{floor(n/2)+1}),[],'all')<1e-13);
% For each direction d, max_i |d(F_i-F0)| is componentwise.  The bound
% max_i support(W_i,d) + max_i |d(F_i-F0)| h0 covers all modes.
blocks={[1,4,8,11,13,15],[2,5,7,10,14,16],[3,6],[9,12]};nr=size(B,1);D=B;M=zeros(nr*N,16);sl=Inf;
for q=1:4
 b=blocks{q};assert(all(all(F0(b,setdiff(1:16,b))==0)));for k=1:n,assert(all(all(Fs{k}(b,setdiff(1:16,b))==0)));end
end
for j=1:N
 ds=zeros(nr,1);df=zeros(nr,16);
 for k=1:n
  su=zeros(nr,1);W=Ws{k};
  for q=1:4,b=blocks{q};idx=any(D(:,b)~=0,2);wb=W(b,any(W(b,:)~=0,1));su(idx)=su(idx)+sum(abs(D(idx,b)*wb),2);end
  ds=max(ds,su);df=max(df,abs(D*(Fs{k}-F0)));
 end
 dist=ds+df*h0;
 rows=(j-1)*nr+(1:nr);M(rows,:)=D./hs(:,j);D=D*F0;
 if j<N,nxt=hs(:,j+1);else,nxt=abs(D)*h0;end
 sl=min(sl,min(hs(:,j)-nxt-dist));
end
sl=min(sl,min(h0-hs(1:16,1)));assert(min([sl,mr,mj,mi,mb,mc])>0);
width=0;for k=1:n,width=max(width,obs{k}.W);end
lower=zeros(1,n);upper=lower;renew=Inf;
for k=1:n,q=obs{k};rad=width/2+q.rate*q.dt;lower(k)=q.interval(1)+rad;upper(k)=q.interval(2)-rad;renew=min(renew,q.eps-rad);end
gap=max(lower(2:end)-upper(1:end-1));assert(renew>0&&gap<0&&all(upper>lower));
stats=[ids(1),ids(end),n,size(M,1),Amax,AZ,Jmax,sl,mr,mj,mi,mb,mc,width,renew,gap,lower(1),upper(end)];
assert(isa(stats,'double')&&all(isfinite(stats))&&numel(stats)==18);
end
function r=remAdaptive(z,ct,D)
a=norm(z(7:9));q=norm(z(13:14));dd=norm(z(15:16));assert(a<1&&q<1);m=D.m;c=mean(D.interval);eta0=1/(m+c);etamax=1/(m+D.interval(1));etad=max(abs(1./(m+D.interval)-eta0));mu=m*D.L;ge=hypot(D.g+D.AZ,D.Amax);dg=max(ge-D.g,D.AZ);dt=ct(1);T=(m+D.interval(2))*ge+dt;q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);qd=dd/qz;dotb=1-cos(min(pi,2*asin(a/2)+asin(q)));
fdev=etamax*(D.eps*ge+dt+T*dotb+mu*qd^2)+dg;vert=etamax*D.eps*ge+etad*dt+etamax*(T*dotb+mu*qd^2)+etamax*(T+mu*qd^2)*(1-qz);ac=z(7:9);wc=z(10:12);J=D.J;att=(1-q0)*wc+.5*(ac([3,1,2]).*wc([2,3,1])+ac([2,3,1]).*wc([3,1,2]));gy=abs(J([3,1,2])-J([2,3,1]))./J.*wc([3,1,2]).*wc([2,3,1]);bhe=(1-q0)*ac([2,1])+.5*ac(1:2)*ac(3);qdd=qd^2*z(13:14)+T/mu*(bhe+dotb*z(13:14))+(dt+(m+D.interval(2))*dg+diff(D.interval)/2*D.g)/mu*(ac([2,1])+z(13:14));r=[zeros(3,1);fdev*z(13:14);vert;att;gy;zeros(2,1);qdd];
end
function j=jumpBound(z,s)
q=norm(z(13:14));a=norm(z(7:9));assert(q<1&&a<1&&s<2);qd=norm(z(15:16))/sqrt(1-q*q);delta=2*asin(s/2);q0=sqrt(1-a*a/4);qz=sqrt(1-q*q);at=(1-cos(delta/2))*a+(1-q0)*s+.5*s*a;qe=(1-cos(delta/2))*s+.5*s*s+s*sqrt(q*q+(1-qz)^2);j=[repmat(s*norm(z(1:3)),3,1);repmat(s*norm(z(4:6)),3,1);repmat(at,3,1);zeros(3,1);repmat(qe,2,1);repmat(s*qd,2,1)];
end
