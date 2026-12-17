function Q=CBF_ARPI_MASS_CAPACITY_CONTRACT(c,rate,maxWindow)
% Numerical conditional certificate; c must independently pass local RPI audit.
% Uses true mass bounds ONLY as validated design-domain parameters, never truth.
% Observation is inertial vertical load velocity, with deterministic bound.
if nargin<3,maxWindow=1;end
assert(isfinite(rate)&&rate>=0&&isfinite(maxWindow)&&maxWindow>=c.H);
[P,cap,hoverOK]=CBF_ARPI_MASS_PHYSICAL_LIMIT(c.m,c.g,c.hi(1),c.DU(1));
iv=c.interval(:);H=c.H;assert(numel(iv)==2&&iv(1)>=P(1)&&iv(2)<=P(2)+1e-12&&iv(2)>iv(1)&&c.eps>0);
% c.ct includes K*z, state estimation and actuator errors. No extra DU
% subtraction from available thrust. The command +/- DU bounds are covered.
Tlo=(c.m+iv(1))*(c.g-c.AZ)-c.ct(1);
Thi=(c.m+iv(2))*hypot(c.g+c.AZ,c.Amax)+c.ct(1);
assert(c.ct(1)>=c.DU(1)&&Tlo>0&&Thi<c.hi(1)&&Tlo>c.lo(1));
assert(c.cableLimit>0&&c.bodyLimit>0&&c.cableLimit+c.bodyLimit<pi/2);
a=norm(c.h(7:9))+norm(c.E(7:9));q=norm(c.h(13:14))+norm(c.E(13:14));assert(a<1&&q<1);
qd=norm(c.h(15:16))/sqrt(1-norm(c.h(13:14))^2);wc=norm(c.h(10:12));
ba=4*asin(min(1,norm(c.E(7:9))/(4*sqrt(1-a*a/4))));bc=2*asin(min(1,norm(c.E(13:14))/(2*sqrt(1-q*q))));
dc=bc+H*qd;da=ba+bc+H*(qd+wc);Cmin=cos(c.cableLimit)*cos(c.bodyLimit+c.cableLimit);
dC=min(1-Cmin,2*sin(c.cableLimit)*dc+2*sin(c.bodyLimit+c.cableLimit)*da);
forceMin=Tlo*Cmin;forceGap=Thi*dC+2*c.DU(1)+c.m*c.L*qd^2;
ev=norm(c.E(4:6));Mmin=c.m+iv(1);Mmax=c.m+iv(2);
% For two compatible endpoint masses x<=y, lower(x)-upper(y)<=4ev.
% At age<=dt and y-x>2 rate dt the inverse-mass difference is at
% least (y-x-2 rate dt)/Mmax^2. Use forceMin and forceGap uniformly.
Nmax=floor(maxWindow/H+1e-12);best=Inf;W=Inf;n=0;
for k=1:Nmax
 dt=k*H;w=min(diff(iv),2*rate*dt+Mmax^2/(dt*forceMin)*(4*ev+dt*forceGap/Mmin));
 % When the physical mass is constant, the admitted prior width is
 % invariant under intersection. No assumption of future excitation or
 % independent observer contraction is needed. CAPACITY_OBSERVE checks
 % the subset relation and width at every completed observation window.
 if rate==0,w=min(w,2*c.eps*(1-1e-3));end
 need=w/2+rate*dt;
 if need<best||(rate==0&&need==best),best=need;W=w;n=k;end
end
Q=struct('m',c.m,'g',c.g,'physical',P,'hoverCap',cap,'hoverPossible',hoverOK,'interval',iv,'eps',c.eps,'rate',rate,'H',H,'N',n,'dt',n*H,'W',W,'renewMargin',c.eps-best,'ev',ev,'Tlo',Tlo,'Thi',Thi,'Tavailable',c.hi(1)-c.ct(1),'forceMin',forceMin,'forceGap',forceGap,'ba',ba,'bc',bc,'dc',dc,'da',da,'qd',qd,'bodyLimit',c.bodyLimit,'cableLimit',c.cableLimit,'valid',isfinite(best)&&best<c.eps);
end
