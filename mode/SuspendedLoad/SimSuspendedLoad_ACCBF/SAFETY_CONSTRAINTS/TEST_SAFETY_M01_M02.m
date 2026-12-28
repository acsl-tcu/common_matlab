function TEST_SAFETY_M01_M02(N)
% 順変換、入力アフィン制約、実現可能な逆変換、実現不能入力の拒否。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(42);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();gamma=1;E=zeros(N,2,3);reject=zeros(1,2);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*.1*randn(3,1);pos=[randn(2,1);4];v=.1*randn(3,1);z=[pos;.05*randn(3,1);v;.05*randn(3,1);pos+p(21)*q;v+p(21)*w;q;cross(q,w)];x=[pos;v;q;w];r=zeros(4,7);r(1:3,1)=z(13:15);r(1:3,2)=z(16:18);r(4,1)=z(6);r=r(:);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 raw=SAFETY_TEST_RAW_HLC(z,r,p,K);assert(raw(1)>0);[~,y0]=SYSTEM_MODEL(0,z,raw,p,K);
 for m=1:2
 [u,~]=SAFETY_REF_TO_INPUT(m,z,r,p,K,@SAFETY_TEST_RAW_HLC);[~,y]=SYSTEM_MODEL(m,x,u,p);E(k,m,1)=norm([y.aQ-y0.aQ;y.aL-y0.aL]);
 [A,b,h,dh]=SAFETY_AFFINE_SECOND_ORDER(m,x,p,c,o,gamma);ut=u+randn(3,1);[~,yt]=SYSTEM_MODEL(m,x,ut,p);[~,~,ddh]=SAFETY_GEOMETRY(yt,c,o);E(k,m,2)=norm(A*ut-b-SAFETY_CBF_SECOND_ORDER(h,dh,ddh,gamma),inf);
 F=SYSTEM_MODEL_THRUST_VECTOR(z,raw(1)*1.05);[~,yf]=SYSTEM_MODEL(2,x,F,p);if m==1,target=yf.aQ;else,target=F;end
 [~,info]=SAFETY_INPUT_TO_REF(m,target,r,z,p,K,@SAFETY_TEST_RAW_HLC);assert(info.Success,info.Message);E(k,m,3)=info.Residual;
 F=F+cross(SYSTEM_MODEL_THRUST_VECTOR(z,1),[1;0;0]);[~,yf]=SYSTEM_MODEL(2,x,F,p);if m==1,target=yf.aQ;else,target=F;end
 [~,info]=SAFETY_INPUT_TO_REF(m,target,r,z,p,K,@SAFETY_TEST_RAW_HLC);reject(m)=reject(m)+~info.Success;
 end
end
D=reshape(max(E,[],1),2,3);disp(array2table([D,reject(:)],'VariableNames',{'ForwardError','CBFError','InverseError','Rejected'},'RowNames',{'M01','M02'}));assert(all(D(:)<1e-7)&&all(reject==N));
end
