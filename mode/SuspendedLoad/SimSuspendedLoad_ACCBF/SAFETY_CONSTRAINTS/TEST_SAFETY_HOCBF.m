function TEST_SAFETY_HOCBF(N)
% 4階制約の直接評価、下位条件、共通関数の2階対応を検証。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(45);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();c=SYSTEM_GEOMETRY_CONFIG();E=zeros(N,4);
for k=1:N
 q=[.2*randn(2,1);-1];q=q/norm(q);b0=[.2*randn(2,1);1];b0=b0/norm(b0);w=(eye(3)-q*q')*randn(3,1);v=(eye(3)-b0*b0')*randn(3,1);x=[randn(6,1);q;w;b0;v];f=(p(1)+p(20))*p(9);df=randn;u=randn(4,1);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));l=.5+rand(4,1);
 [A,b,psi,H]=SAFETY_M03_HOCBF(x,f,df,p,c,o,l);
 [P,Q]=SAFETY_M03_JETS(x,[f;df;u(1)],u(2:4),p);V=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);
 T=V;for j=1:4,T=T(:,2:end)+l(j)*T(:,1:end-1);end
 E(k,1)=norm(A*u-b-T,inf);E(k,2)=norm(V(:,1:4)-H(:,1:4),inf);
 T=V;for j=1:3,T=T(:,2:end)+l(j)*T(:,1:end-1);E(k,3)=max(E(k,3),norm(T(:,1)-psi(:,j+1),inf));end
 [A2,b2]=SAFETY_HOCBF_AFFINE(H(:,1:3),zeros(size(H,1),4),l(1:2));E(k,4)=norm(A2*u-b2-(H(:,3)+sum(l(1:2))*H(:,2)+prod(l(1:2))*H(:,1)),inf);
end
disp(array2table(max(E,[],1),'VariableNames',{'ConstraintError','LowerJetError','LowerBarrierError','SecondOrderError'}));assert(all(max(E,[],1)<1e-7));
end
