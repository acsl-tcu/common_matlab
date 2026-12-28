function TEST_SAFETY_M03_M06(N)
% 実HLCとの比較、逆変換、2階CBF制約。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(43);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();gamma=1;E=zeros(N,4);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*.1*randn(3,1);pos=[randn(2,1);4];v=.1*randn(3,1);z=[pos;.05*randn(3,1);v;.05*randn(3,1);pos+p(21)*q;v+p(21)*w;q;cross(q,w)];r=zeros(4,7);r(1:3,1)=z(13:15);r(1:3,2)=z(16:18);r(4,1)=z(6);r=r(:);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 raw=SAFETY_TEST_RAW_HLC(z,r,p,K);[dx,~]=SYSTEM_MODEL(0,z,raw,p,K);[B,db]=SYSTEM_MODEL_BODY_DIRECTION(z,dx);x=[pos;v;q;w;B;db];u=SAFETY_REF_TO_INPUT(3,z,r,p,K,@SAFETY_TEST_RAW_HLC);[d3,~]=SYSTEM_MODEL(3,x,u,p);[d6,~]=SYSTEM_MODEL(6,x,r,p,K);E(k,1)=norm(d3-d6,inf);
 ut=u+[.05*u(1);(eye(3)-B*B')*randn(3,1)];[~,info]=SAFETY_INPUT_TO_REF(3,ut,r,z,p,K,@SAFETY_TEST_RAW_HLC);assert(info.Success,info.Message);E(k,2)=info.Residual;
 [A,b,h,dh]=SAFETY_M03_CONSTRAINT(x,p,c,o,gamma);[~,y]=SYSTEM_MODEL(3,x,ut,p);[~,~,ddh]=SAFETY_GEOMETRY(y,c,o);E(k,3)=norm(A*ut-b-SAFETY_CBF_SECOND_ORDER(h,dh,ddh,gamma),inf);
 [A,b,h,dh]=SAFETY_M06_CONSTRAINT(x,r,p,K,c,o,gamma);dr=zeros(28,1);dr(11)=.01*randn;dr(25:26)=randn(2,1);[~,y]=SYSTEM_MODEL(6,x,r+dr,p,K);[~,~,ddh]=SAFETY_GEOMETRY(y,c,o);E(k,4)=norm(A*dr-b-SAFETY_CBF_SECOND_ORDER(h,dh,ddh,gamma),inf);
end
disp(array2table(max(E,[],1),'VariableNames',{'ModelError','InverseError','M03CBFError','M06CBFError'}));assert(all(max(E,[],1)<1e-7));
end
