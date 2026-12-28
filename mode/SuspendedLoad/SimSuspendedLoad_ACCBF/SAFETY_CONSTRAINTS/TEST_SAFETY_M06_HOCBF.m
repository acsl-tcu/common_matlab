function TEST_SAFETY_M06_HOCBF(N)
% M06水平目標値14成分のアフィン写像と条件付き4階残差。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(46);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();E=zeros(N,4);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);B=[.1*randn(2,1);1];B=B/norm(B);w=(eye(3)-q*q')*.1*randn(3,1);v=(eye(3)-B*B')*.1*randn(3,1);x=[randn(6,1);q;w;B;v];r=zeros(4,7);r(1:3,1)=x(1:3)+p(21)*q;r(1:3,2)=x(4:6)+p(21)*w;r=r(:);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));l=.5+rand(4,1);df=randn;ddf=randn;
 [A,b,psi,I]=SAFETY_M06_HOCBF(x,r,p,K,c,o,l,df,ddf);dr=zeros(28,1);idx=[1:4:25,2:4:26];dr(idx)=.1*randn(14,1);
 [d,y]=SYSTEM_MODEL(6,x,r+dr,p,K);u=d(16:18)+B*(v'*v);f=B'*y.F;
 E(k,1)=norm(u-I.u0-I.J*dr,inf);E(k,2)=abs(f-I.f);
 [P,Q]=SAFETY_M03_JETS(x,[f;df;ddf],u,p);H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);T=H;for j=1:4,T=T(:,2:end)+l(j)*T(:,1:end-1);end
 E(k,3)=norm(A*dr-b-T,inf);E(k,4)=norm(H(:,1:4)-I.H(:,1:4),inf);
end
disp(array2table(max(E,[],1),'VariableNames',{'DirectionError','ThrustError','ConstraintError','LowerJetError'}));assert(all(max(E,[],1)<1e-7));
end
