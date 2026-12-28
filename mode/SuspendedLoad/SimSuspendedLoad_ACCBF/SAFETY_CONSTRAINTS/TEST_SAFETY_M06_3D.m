function TEST_SAFETY_M06_3D(N)
% xyz同時修正の局所近似と非線形残差の比較。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(46);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));c=SYSTEM_GEOMETRY_CONFIG();E=zeros(N,3);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);B=[.1*randn(2,1);1];B=B/norm(B);w=(eye(3)-q*q')*.1*randn(3,1);v=(eye(3)-B*B')*.1*randn(3,1);x=[randn(6,1);q;w;B;v];r=zeros(4,7);r(1:3,1)=x(1:3)+p(21)*q;r(1:3,2)=x(4:6)+p(21)*w;r=r(:);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));l=.5+rand(4,1);df=randn;ddf=randn;
 [A,b,I]=SAFETY_M06_3D(x,r,p,K,c,o,l,df,ddf);
 v=randn(21,1);v=v/norm(v);e=zeros(28,1);e(I.Index)=v;
 g0=-b;g1=SAFETY_M06_3D_RESIDUAL(x,r+1e-4*e,p,K,c,o,l,df,ddf);
 g2=SAFETY_M06_3D_RESIDUAL(x,r+5e-5*e,p,K,c,o,l,df,ddf);
 E(k,1)=norm(g1-g0-1e-4*A*v,inf);E(k,2)=norm(g2-g0-5e-5*A*v,inf);
 [Ah,~,~,~]=SAFETY_M06_HOCBF(x,r,p,K,c,o,l,df,ddf);ix=I.Index(mod(I.Index-1,4)<2);mask=mod(I.Index-1,4)<2;
 E(k,3)=norm(A(:,mask)-Ah(:,ix),inf);
end
disp(array2table(max(E,[],1),'VariableNames',{'LinearError','HalfStepError','HorizontalJacobianError'}));
end
