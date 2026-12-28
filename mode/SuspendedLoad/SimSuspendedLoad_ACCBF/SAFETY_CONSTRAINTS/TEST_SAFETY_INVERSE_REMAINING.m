function TEST_SAFETY_INVERSE_REMAINING(N)
% 実HLC生成関数による瞬時逆変換試験。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(53);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));
E=zeros(N,2);reject=0;
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*.1*randn(3,1);pos=[randn(2,1);4];v=.1*randn(3,1);z=[pos;.05*randn(3,1);v;.05*randn(3,1);pos+p(21)*q;v+p(21)*w;q;cross(q,w)];
 r=zeros(4,7);r(1:3,1)=z(13:15);r(1:3,2)=z(16:18);r(4,1)=z(6);r=r(:);raw=SAFETY_TEST_RAW_HLC(z,r,p,K);assert(raw(1)>0);
 u=raw+[.05*raw(1)*randn; .01*randn(3,1)];u(1)=max(.5*raw(1),u(1));
 [rt,I]=SAFETY_INPUT_TO_REF(0,u,r,z,p,K,@SAFETY_TEST_RAW_HLC);assert(I.Success,I.Message);E(k,1)=norm(SAFETY_TEST_RAW_HLC(z,rt,p,K)-u);
 x=[pos;v;q;w];F=SYSTEM_MODEL_THRUST_VECTOR(z,u(1));[~,y]=SYSTEM_MODEL(2,x,F,p);[~,y0]=SYSTEM_MODEL(0,z,raw,p,K);P=eye(3)-q*q';u5=[y.aL(3)-y0.aL(3);P*F];
 [rt,I]=SAFETY_INPUT_TO_REF(5,u5,r,z,p,K,@SAFETY_TEST_RAW_HLC);assert(I.Success,I.Message);actual=SAFETY_TEST_RAW_HLC(z,rt,p,K);E(k,2)=norm(SYSTEM_MODEL_THRUST_VECTOR(z,actual(1))-F);
 B=SYSTEM_MODEL_THRUST_VECTOR(z,1);Fbad=F+cross(B,[1;0;0]);[~,yb]=SYSTEM_MODEL(2,x,Fbad,p);[~,I]=SAFETY_INPUT_TO_REF(5,[yb.aL(3)-y0.aL(3);P*Fbad],r,z,p,K,@SAFETY_TEST_RAW_HLC);reject=reject+~I.Success;
end
disp(table(max(E(:,1)),max(E(:,2)),reject,'VariableNames',{'M00Error','M05Error','RejectedNonparallel'}));assert(all(E(:)<1e-7)&&reject==N);
end
