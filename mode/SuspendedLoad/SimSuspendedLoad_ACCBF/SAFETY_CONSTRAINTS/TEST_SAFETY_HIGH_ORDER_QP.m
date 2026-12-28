function TEST_SAFETY_HIGH_ORDER_QP(N,useMex)
% 三次元高階QP接続試験。結果保存なし。実飛行試験ではない。
if nargin<1,N=100;end
if nargin<2,useMex=false;end
old=rng;guard=onCleanup(@()rng(old));rng(49);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();c.UseSafetyMex=useMex;
E=zeros(N,2);T=E;count=zeros(2,1);reject=zeros(2,1);
for k=1:N
 q=[0;0;-1];B=[0;0;1];x=[0;0;5;zeros(3,1);q;zeros(3,1);B;zeros(3,1)];r=zeros(4,7);r(1:3,1)=x(1:3)+p(21)*q;r=r(:);
 % 遠方の複数球。上下・斜めを含むランダム配置。
 V=randn(4,3);V=V./sqrt(sum(V.^2,2));o=struct('Center',x(1:3)'+100*V,'Radius',ones(4,1));bad=struct('Center',x(1:3)','Radius',1);
 f=(p(1)+p(20))*p(9);lambda=ones(4,1);
 for j=1:2
  if j==1,mode=3;jet=[f;0];n=4;else,mode=6;jet=[0;0];n=21;end
  % 公称点を除外する小さな入力下限でQP経路を必ず試験する。
  % 試験専用であり実飛行の追加制約ではない。
  lb=-inf(n,1);ub=inf(n,1);lb(1)=1e-4;
  [u,I]=SAFETY_HIGH_ORDER_QP(mode,x,r,p,K,c,o,lambda,jet,zeros(n,1),ones(n,1),lb,ub);
  assert(I.Accepted&&I.Solved&&~isempty(u),'QP connection failed');
  count(j)=count(j)+1;E(k,j)=max(0,-I.MinResidual);T(k,j)=1000*I.Time;
  [u,I]=SAFETY_HIGH_ORDER_QP(mode,x,r,p,K,c,bad,lambda,jet,zeros(n,1),ones(n,1));
  assert(isempty(u)&&~I.Accepted&&strcmp(I.Status,'lower_barrier_rejected'));reject(j)=reject(j)+1;
 end
end
disp(table([3;6],count,reject,max(E,[],1)',median(T,1)',max(T,[],1)','VariableNames',{'Mode','Accepted','RejectedOverlap','Violation','MedianMs','MaxMs'}));
end
