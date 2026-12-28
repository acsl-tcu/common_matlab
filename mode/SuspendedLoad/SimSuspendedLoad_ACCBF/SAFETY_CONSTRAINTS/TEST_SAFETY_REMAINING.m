function TEST_SAFETY_REMAINING(N)
% M00/M05の厳密アフィン性とM04の局所線形化を確認。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(48);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();E=zeros(N,5);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*.1*randn(3,1);pos=[randn(2,1);4];v=.1*randn(3,1);z=[pos;.05*randn(3,1);v;.05*randn(3,1);pos+p(21)*q;v+p(21)*w;q;cross(q,w)];x=[pos;v;q;w];r=zeros(4,7);r(1:3,1)=z(13:15);r(1:3,2)=z(16:18);r=r(:);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 [A,b,h,dh]=SAFETY_M00_CONSTRAINT(z,p,c,o,1);u=[10+randn;randn(3,1)];[~,y]=SYSTEM_MODEL(0,z,u,p);[~,~,ddh]=SAFETY_GEOMETRY(y,c,o);E(k,1)=norm(A*u-b-SAFETY_CBF_SECOND_ORDER(h,dh,ddh,1),inf);
 [A,b,h,dh]=SAFETY_M05_CONSTRAINT(x,r,p,K,c,o,1);u=randn(4,1);rt=r;rt(11)=rt(11)+u(1);[~,y]=SYSTEM_MODEL(5,x,struct('ref',rt,'Fperp',u(2:4)),p,K);[~,~,ddh]=SAFETY_GEOMETRY(y,c,o);E(k,2)=norm(A*u-b-SAFETY_CBF_SECOND_ORDER(h,dh,ddh,1),inf);
 X=.1*randn(2,6);X(:,1)=z(13:14);X(:,2)=z(16:17);x4=[X(:);z(15);z(18)];[A,b,idx]=SAFETY_M04_CONSTRAINT(x4,r,p,K,c,o,1);d=1e-4*randn(21,1);rt=r;rt(idx)=r(idx)+d;E(k,3)=norm(SAFETY_M04_RESIDUAL(x4,rt,p,K,c,o,1)-(A*d-b),inf);rt(idx)=r(idx)+d/2;E(k,4)=norm(SAFETY_M04_RESIDUAL(x4,rt,p,K,c,o,1)-(A*d/2-b),inf);
 E(k,5)=rank([(p(1)+p(20))/q(3)*q,eye(3)-q*q']);
end
D=max(E(:,1:4),[],1);disp(array2table([D,min(E(:,5))],'VariableNames',{'M00Error','M05Error','M04LinearError','M04HalfError','M05MinRank'}));assert(all(D(1:2)<1e-7)&&all(E(:,5)==3));
end
