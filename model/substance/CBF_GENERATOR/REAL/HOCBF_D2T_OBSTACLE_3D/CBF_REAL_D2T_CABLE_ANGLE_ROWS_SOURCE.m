function L=CBF_REAL_D2T_CABLE_ANGLE_ROWS_SOURCE(a)
% Fixed one-interval sampled-data cable angle constraint.
% E=h-cL*||qdot||^2, Psi=Edot+8*E, terminal Psi decay time .1s.
% All returned rows A*w+b >= 0; valid over the given physical input box.
% No state prediction, time subdivision, local search, or solver.
% Conditional ideal taut-cable model certificate; not recursive feasibility.
c=struct('cL',.762*2/(2*(.762+.14)*9.81),'lambda',8,'reserve',.1);
assert(isequal(size(a.y),[21,1])&&isequal(size(a.lo),[3,1])&&isequal(size(a.hi),[3,1])&&isequal(size(a.wn),[3,1]),'CBFD2TCable:Dimensions');
assert(all(isfinite([a.y;a.lo;a.hi;a.wn;a.H;a.tz]))&&all(a.lo<=a.hi)&&a.H>0,'CBFD2TCable:Inputs');
validateattributes(a.o.cableDeg,{'numeric'},{'scalar','real','finite','>',0,'<',90});
% E=h-cL||qdot||^2. Exact original derivatives to third order.
% Uniform fourth derivative bound using full physical actuator box, no local radius.
y=a.y;P=a.P;H=a.H;q=y(14:16);ol=y(17:19);om=y(5:7);R=rotation_matrix(y(1:4));ez=[0;0;1];J=P.J;mL=P.m*P.cableL;T=y(20);Td=y(21);b=R(:,3);
f=T*b;bd=R*cross3(om,ez);fd=Td*b+T*bd;
od=([0;0;a.tz]-cross3(om,J.*om))./J;bdd=R*(cross3(om,cross3(om,ez))+cross3(od,ez));fdd=2*Td*bd+T*bdd;fA=[b,-T*R(:,2)/J(1),T*R(:,1)/J(2)];
v=cross3(ol,q);l1=-cross3(q,f)/mL;ac=cross3(l1,q)+cross3(ol,v);l2=-(cross3(v,f)+cross3(q,fd))/mL;qjerk=cross3(l2,q)+2*cross3(l1,v)+cross3(ol,ac);l3=-(cross3(ac,f)+2*cross3(v,fd)+cross3(q,fdd))/mL;snap=cross3(l3,q)+3*cross3(l2,v)+3*cross3(l1,ac)+cross3(ol,qjerk);snapA=-(eye(3)-q*q.')*fA/mL;
E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=-v(3)-2*c.cL*dot(v,ac);E2=-ac(3)-2*c.cL*(dot(ac,ac)+dot(v,qjerk));E3=-qjerk(3)-2*c.cL*(3*dot(ac,qjerk)+dot(v,snap));EA=-2*c.cL*v.'*snapA;
[O,Od,Odd]=body_norm_bounds(a);[tl,th,dl,dh]=thrust_hold_bounds(T,Td,H,a.lo(1),a.hi(1));F0=max(abs([tl,th]));TdM=max(abs([dl,dh]));Nu=max(abs([a.lo(1),a.hi(1)]));
b1=O;b2=O^2+Od;b3=O^3+3*O*Od+Odd;F1=TdM+F0*b1;
% F2 and F3 are affine upper bounds in abs(nu), not the maximum nu.
F2c=2*TdM*b1+F0*b2;F3c=3*TdM*b2+F0*b3;
% Alignment-aware bound on the entire physical box. d = q cross b.
d0=cross3(q,b);d10=cross3(v,b)+cross3(q,bd);
% Global majorants are valid seeds; refine only by minima.
L1=F0/mL;L0=norm(ol)+H*L1;L1=min(L1,(norm(cross3(q,f))+H*(L0*F0+F1))/mL);L0=min(L0,norm(ol)+H*L1);
Q1=L0;Q2=L1+L0*Q1;L2=(Q1*F0+F1)/mL;Q3=L2+2*L1*Q1+L0*Q2;
% Refine derivative norm bounds using exact initial derivatives and the
% global bounds, in a fixed acyclic sequence (not adaptive search).
Q4g=(Q2*F0+2*Q1*F1+F2c+Nu)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
L2=(Q1*F0+F1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Fixed acyclic refinements: all right-hand bounds already valid.
for it=1:2
 D2=Q2+2*Q1*b1+b2;
 D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
 D1=min(Q1+b1,norm(d10)+H*D2);
 L1=min(L1,F0*D/mL);L0=min(L0,norm(ol)+H*L1);
 Q1=min(Q1,L0);Q2=min(Q2,L1+L0*Q1);
 L2=(TdM*D+F0*D1)/mL;
 Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
 Q4g=(Nu*D+2*TdM*D1+F0*D2)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
 Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
end
D2=Q2+2*Q1*b1+b2;
D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
D1=min(Q1+b1,norm(d10)+H*D2);
L2=(TdM*D+F0*D1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Exact cable angular acceleration -T*d/mL, differentiated twice.
% q'''' = ol''' cross q + 3 ol'' cross q' + 3 ol' cross q'' + ol cross q'''.
Q4c=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3;
Q4r=(2*D1+3*D*Q1)/mL;Q4n=D/mL;
F1c=F0*b1;F2c0=F0*b2;F3c0=F0*b3;
kf=2*c.cL/mL;G=min(1+kf*F0,norm(kf*f-ez)+kf*(max(abs([tl-T,th-T]))+F0*H*O));
M0=G*Q4c+kf*(3*Q3*F1c+3*Q2*F2c0+Q1*F3c0);
Mr=G*Q4r+kf*(3*Q3+6*Q2*b1+3*Q1*b2);
Mnu=G*Q4n+kf*(3*Q2+3*Q1*b1);
% Exact coefficient of nu in E4 (all other terms retained in M0,Mr).
% Cn = (d x q)_z/mL - 4*kf*T*||d||^2/mL
%      + 3*kf*((ol x v)'*b + v'*bd).
% Cn is independent of the instantaneous torque. Bound its variation via
% exact initial values and global derivative norm majorants, then intersect
% the resulting interval with the symmetric absolute majorant.
dz=cross3(d0,q);Cn0=(dz(3)-4*kf*T*dot(d0,d0))/mL+3*kf*(dot(cross3(ol,v),b)+dot(v,bd));
dT=max(abs([tl-T,th-T]));
DeltaCn=H*(D1+D*Q1)/mL+4*kf/mL*(dT*D^2+abs(T)*(D+norm(d0))*H*D1)+3*kf*H*(L1*Q1+L0*Q2+L0*Q1*b1+Q2*b1+Q1*b2);
pg=512*eps(max([1,abs(Cn0),DeltaCn,Mnu]));
clo=max(-Mnu,Cn0-DeltaCn)-pg;chi=min(Mnu,Cn0+DeltaCn)+pg;
assert(isfinite(clo)&&isfinite(chi)&&clo<=chi,'CBFD2TCable:SignedInterval');
Cn=clo+(chi-clo)/2;Mnu=max(Cn-clo,chi-Cn);
% E4 >= Cn*nu - M0 - Mr*abs(Tdot(s)) - Mnu*abs(nu).
M0=M0+128*eps(max(1,M0));Mr=Mr+128*eps(max(1,Mr));Mnu=Mnu+128*eps(max(1,Mnu));M4=M0+Mr*TdM+(abs(Cn)+Mnu)*Nu;
% Exact |Tdot(s)| convex chord. Integrate its affine-in-time bound in
% the Taylor integral remainder for E and Eprime separately.
% E lower: cubic Taylor plus Cn*nu*s^4/24 minus (M0+Mr*r0+Mnu*n)*s^4/24
%          minus Mr*(r1-r0)*s^5/(120*H).
r0=abs(Td);pe=[E;H*E1;H^2/2*E2;H^3/6*E3;-H^4/24*(M0+Mr*r0);H^4/120*Mr*r0];
ge=[0;0;0;H^3/6;0;0];re=[0;0;0;0;H^4/24*Mnu;0];rt=[0;0;0;0;0;H^4/120*Mr];
p=c.lambda*pe+[pe(2:6).*(1:5)'/H;0];g=c.lambda*ge+[ge(2:6).*(1:5)'/H;0];pr=c.lambda*re+[re(2:6).*(1:5)'/H;0];prate=c.lambda*rt+[rt(2:6).*(1:5)'/H;0];
gne=[0;0;0;0;H^4/24*Cn;0];gn=c.lambda*gne+[gne(2:6).*(1:5)'/H;0];pa=g*EA+gn*[1,0,0];psi0=E1+c.lambda*E;
% Degree-five Bernstein on the ONE actual control interval, omitting
% the initial coefficient (checked separately). Nonnegative coefficients of remainder absolute-value terms.
C=bernstein_one_interval();
bb0=C*p;gamma=C*g;AA0=C*pa;rr=C*pr;rrt=C*prate;nPsi=numel(bb0);
% Terminal condition is now discrete: Psi(H)-exp(-H/ell)*Psi(0)>=0.
% Unlike an endpoint derivative reserve, this is a sampled decay
% condition, NOT an equivalent transformation or a recursive feasibility proof.
% The continuous-time Psi>=0 certificate above remains mandatory.
% E4 at the initial state is affine in the held input, since T third derivative = 0
% and body angular acceleration and its time derivative are affine in torque.
G0=kf*f-ez;odd0=-(cross3(od,J.*om)+cross3(om,J.*od))./J;
bddd0=R*(cross3(om,cross3(om,cross3(om,ez)))+cross3(od,cross3(om,ez))+2*cross3(om,cross3(od,ez))+cross3(odd0,ez));
f3=3*Td*bdd+T*bddd0;f3A=zeros(3,3);f3A(:,1)=3*bd;
for ii=1:2
 odA=zeros(3,1);odA(ii)=1/J(ii);oddA=-(cross3(odA,J.*om)+cross3(om,J.*odA))./J;
 bddA=R*cross3(odA,ez);bdddA=R*(cross3(odA,cross3(om,ez))+2*cross3(om,cross3(odA,ez))+cross3(oddA,ez));
 f3A(:,ii+1)=3*Td*bddA+T*bdddA;
end
assert(isequal(size(qjerk),[3,1])&&isequal(size(fd),[3,1])&&isequal(size(snap),[3,1])&&isequal(size(f3),[3,1]),'CBFD2TCable:DerivativeShape');
E40=dot(snap,G0)+kf*(3*dot(qjerk,fd)+3*dot(ac,fdd)+dot(v,f3));
E4A=G0.'*snapA+kf*(3*ac.'*fA+v.'*f3A);
% Terminal bound. Keep Q3 and Q4 dependence on signed rate magnitude
% rather than substituting the full-box TdM into every product.
gJ=(J([2 3 1])-J([3 1 2]))./J;Oddd=2*norm(gJ)*(Od^2+O*Odd);
b4=O^4+6*O^2*Od+3*Od^2+4*O*Odd+Oddd;
Q3c=F0*D1/mL+2*L1*Q1+L0*Q2;Q3r=D/mL;
Q4cc=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3c;
Q4rr=Q4r+L0*Q3r;Q4nn=Q4n;
D3c=Q3c+3*Q2*b1+3*Q1*b2+b3;
Q5c=(F0*D3c+4*F0*D2*Q1+6*F0*D1*Q2)/mL+4*L1*Q3c+L0*Q4cc;
Q5r=(3*D2+8*D1*Q1+6*D*Q2+F0*Q3r)/mL+4*L1*Q3r+L0*Q4rr;
Q5n=(3*D1+4*D*Q1)/mL+L0*Q4nn;
% E5 = q5'*G + 4*q4'*G1 + 6*q3'*G2 + 4*q2'*G3 + q1'*G4.
% The remaining constant, rate and nu coefficients are bounded absolutely.
% The ONLY rate^2 and rate*nu coefficients are treated separately below.
M5c=G*Q5c+kf*(4*Q4cc*F0*b1+6*Q3c*F0*b2+4*Q2*F0*b3+Q1*F0*b4);
M5r=G*Q5r+kf*(4*(Q4cc+Q4rr*F0*b1)+6*(2*Q3c*b1+Q3r*F0*b2)+12*Q2*b2+4*Q1*b3);
M5n=G*Q5n+kf*(4*Q4nn*F0*b1+6*Q3c+12*Q2*b1+6*Q1*b2);
% At a fixed angular state, coefficients of rate in q3,q4 are
% -(d x q)/mL and -(2*d1 x q + 3*d x v)/mL + ol x q3_rate;
% nu in q4 is -(d x q)/mL.
% Scalar triple product identities give EXACT E5 coefficients:
% rate^2: kf*(-20*d'*d1+4*(q'*b)*(v'*b))/mL;
% rate*nu: -10*kf*||d||^2/mL.
CrrAbs=kf*(4*Q4rr+12*Q3r*b1);
CrrSigned=20*kf/mL*(dot(d0,d10)+H*(D1^2+D*D2))-4*kf/mL*(dot(q,b)*dot(v,b)-H*((Q1+b1)*Q1+Q2+Q1*b1));
Crr=max(0,min(CrrAbs,CrrSigned));
% d'*d1 has derivative ||d1||^2+d'*d2, bounded above by D1^2+D*D2.
% Norm enclosure for d(s), intersection with the existing alignment bound.
dlo=max(0,norm(d0)-H*D1);dlo=max(0,dlo-128*eps(max(1,dlo)));
dhi=D+128*eps(max(1,D));cl=10*kf/mL*dlo^2;ch=10*kf/mL*dhi^2;
cl=max(0,cl-128*eps(max(1,cl)));ch=ch+128*eps(max(1,ch));
assert(cl<=ch,'CBFD2TCable:AlignmentInterval');cm=cl+(ch-cl)/2;cd=max(cm-cl,ch-cm);
M5c=M5c+128*eps(max(1,M5c));M5r=M5r+128*eps(max(1,M5r));M5n=M5n+128*eps(max(1,M5n));
Crr=Crr+128*eps(max(1,Crr));cd=cd+128*eps(max(1,cd));
% E5 >= -M5c-M5r*|r|-M5n*|nu|-Crr*r^2-cm*r*nu-cd*|r*nu|.
% For Psi(H)=lambda*E(H)+Eprime(H), the nonnegative kernel is
% K(s)=lambda*(H-s)^4/24+(H-s)^3/6. Its moments integrate (s/H)^j.
ell=c.reserve;lam=c.lambda;assert(ell>0,'CBFD2TCable:TerminalTimeConstant');
psiTarget=exp(-H/ell)*psi0;
k0=lam*H^5/120+H^4/24;
k1=lam*H^5/720+H^4/120;
k2=lam*H^5/2520+H^4/360;
g3=lam*H^3/6+H^2/2;
g4=lam*H^4/24+H^3/6;
% Exact signed products and absolute-value bounds.
reserveP=lam*(E+H*E1+H^2/2*E2+H^3/6*E3+H^4/24*E40)+(E1+H*E2+H^2/2*E3+H^3/6*E40)-psiTarget-k0*M5c-(k0-k1)*M5r*r0-k0*Crr*Td^2;
reserveA=g3*EA+g4*E4A-[2*H*k1*Crr*Td+cm*k0*Td,0,0];
reserveNu=k0*M5n+cd*k0*r0;reserveRate=k1*M5r;reserveQuad=Crr*H^2*k2+(cm+cd)*H*k1;
% This convex scalar penalty is upper bounded by a full-domain secant
% envelope. All segments are imposed simultaneously, no local trust region.
[termA,termB]=terminal_secant_rows(reserveP,reserveA,reserveNu,reserveRate,reserveQuad,Td,H,a.lo(1),a.hi(1),a.wn(1));
assert(all(isfinite([E40,E4A,M5c,M5r,M5n,Crr,cm,cd,reserveP,reserveA,reserveNu,reserveRate,reserveQuad]))&&all([M5c,M5r,M5n,Crr,cm,cd,reserveNu,reserveRate,reserveQuad]>=0),'CBFD2TCable:TerminalBound');
assert(all(rr>=0)&&all(rrt>=0),'CBFD2TCable:RemainderSigns');
% abs(nu) and abs(Td+H*nu): exact simultaneous sign expansion. A sign
% can be removed only when its argument has that sign throughout box.
sn=[-1,1];if a.lo(1)>=0,sn=1;elseif a.hi(1)<=0,sn=-1;end
sr=[-1,1];if Td+H*a.lo(1)>64*eps(max([1,abs(Td),abs(H*a.lo(1))])),sr=1;elseif Td+H*a.hi(1)<-64*eps(max([1,abs(Td),abs(H*a.hi(1))])),sr=-1;end
AA=zeros(numel(bb0)*numel(sn)*numel(sr),3);bb=zeros(size(AA,1),1);ix=0;
for signNu=sn,for signRate=sr,idx=ix+(1:numel(bb0));AA(idx,:)=AA0-(signNu*rr+signRate*H*rrt)*[1,0,0];bb(idx)=bb0-signRate*Td*rrt;ix=ix+numel(bb0);end,end
% Interval rows use gamma/EA; terminal rows have their own common direction.
np=numel(bb);gamma=repmat(gamma,numel(sn)*numel(sr),1);
AA=[AA;termA];bb=[bb;termB];gamma=[gamma;zeros(size(termB))];
psiMask=(1:numel(bb))'<=np;
bb=bb-128*eps(max(1,abs(bb)));
L=struct('B0',E,'b',bb,'A',AA,'p',p,'pa',pa,'pr',pr,'prate',prate,'M4',M4,'M0',M0,'Mr',Mr,'Mnu',Mnu,'Cn',Cn,'Dmax',D,'D1max',D1,'CnLo',clo,'CnHi',chi,'E1',E1,'E2',E2,'E3',E3,'EA',EA,'psi0',psi0,'gamma',gamma,'psiMask',psiMask,'reserveP',reserveP,'reserveA',reserveA,'reserveNu',reserveNu,'reserveRate',reserveRate,'reserve0',psi0-psiTarget,'psiTarget',psiTarget,'E40',E40,'E4A',E4A,'M5c',M5c,'M5r',M5r,'M5n',M5n,'M5rr',Crr,'M5rnMid',cm,'M5rnRad',cd,'reserveQuad',reserveQuad);
assert(all(isfinite([bb;AA(:);M4;psi0;M0;Mr;Mnu])),'CBFD2TCable:CableBound');
end

function z=cross3(x,y)
% Both operands are known 3x1 vectors. Identical component formula.
z=[x(2)*y(3)-x(3)*y(2);x(3)*y(1)-x(1)*y(3);x(1)*y(2)-x(2)*y(1)];
end

function [A,b]=terminal_secant_rows(p,ra,cn,cr,c2,Td,H,lo,hi,nom)
% phi(nu)=cn*|nu|+cr*|Td+H*nu|+c2*nu^2 is convex. On each segment,
% the quadratic secant is (x+y)*nu-x*y. The absolute values are affine
% between their knots. The maximum of all segment affine upper bounds
% dominates phi on the WHOLE physical interval (not a restricted search).
assert(H>0&&lo<=hi&&all([cn,cr,c2]>=0)&&all(isfinite([p,ra,cn,cr,c2,Td,H,lo,hi,nom])),'CBFD2TCable:TerminalInput');
N=max(abs([lo,hi]));knots=unique(min(hi,max(lo,[lo;hi;0;-Td/H;N*[-.5;-.1;-.01;.01;.1;.5];nom])));
if numel(knots)==1
 A=ra;b=p-cn*abs(lo)-cr*abs(Td+H*lo)-c2*lo^2;return;
end
x=knots(1:end-1);z=knots(2:end);mid=x+(z-x)/2;
sn=sign(mid);sr=sign(Td+H*mid);rx=Td+H*x;rz=Td+H*z;
sl=cn*sn+cr*H*sr+c2*(x+z);
% Protect the absolute-value segments even when a floating-point knot
% is infinitesimally off a sign change: convex gap max at endpoints.
gapN=max(0,max(abs(x)-sn.*x,abs(z)-sn.*z));
gapR=max(0,max(abs(rx)-sr.*rx,abs(rz)-sr.*rz));
inter=cr*sr*Td-c2*x.*z+cn*gapN+cr*gapR;
mag=abs(p)+sum(abs(ra))*max(1,N)+cn*N+cr*(abs(Td)+H*N)+c2*N^2;
inter=inter+512*eps(max(1,mag));
A=ra-sl*[1,0,0];b=p-inter;
assert(all(isfinite([A(:);b])),'CBFD2TCable:TerminalRows');
end

function C=bernstein_one_interval()
% b_i = sum_{j=0}^i p_j * choose(i,j)/choose(5,j), i=1,...,5.
% Exactly the N=1 power-to-Bernstein transform, no time subdivision.
persistent M
if isempty(M)
 M=zeros(5,6);
 for i=1:5
  for j=0:i,M(i,j+1)=nchoosek(i,j)/nchoosek(5,j);end
 end
end
C=M;
end

function [O,Od,Odd]=body_norm_bounds(a)
J=a.P.J;om=a.y(5:7);tm=[max(abs([a.lo(2:3),a.hi(2:3)]),[],2);abs(a.tz)];g=(J([2 3 1])-J([3 1 2]))./J;
O=(sqrt(sum(J.*om.^2))+a.H*sqrt(sum(tm.^2./J)))/sqrt(min(J));Od=norm(tm./J)+norm(g)*O^2/2;Odd=2*norm(g)*O*Od;
end

function [l,h,dl,dh]=thrust_hold_bounds(T,Td,H,ul,uh)
% For s>=0, T(s,u) monotonically increases with u. Exact real-arithmetic
% extrema of two endpoint quadratics, including the stationary time.
vl=[T,T+H*Td+.5*H^2*ul];vh=[T,T+H*Td+.5*H^2*uh];
if ul~=0,s=-Td/ul;if s>0&&s<H,vl(end+1)=T+s*Td+.5*s^2*ul;end,end
if uh~=0,s=-Td/uh;if s>0&&s<H,vh(end+1)=T+s*Td+.5*s^2*uh;end,end
p=64*eps(max([1,abs(T),abs(H*Td),abs(H^2*ul),abs(H^2*uh)]));
l=min(vl)-p;h=max(vh)+p;pd=64*eps(max([1,abs(Td),abs(H*ul),abs(H*uh)]));
dl=min(Td,Td+H*ul)-pd;dh=max(Td,Td+H*uh)+pd;
end

function R=rotation_matrix(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

