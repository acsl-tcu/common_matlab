function TEST_SAFETY_MEX(N)
% 同一状態・入力でMATLAB/MEXの安全制約を比較。結果保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(52);
par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();K=Controller_HL_Suspended_Load(.025,struct('parameter',par,'plant',[]));
c=SYSTEM_GEOMETRY_CONFIG();c.UseSafetyMex=false;cm=c;cm.UseSafetyMex=true;E=zeros(N,3);T=zeros(N,2);
for k=1:N
 q=[.1*randn(2,1);-1];q=q/norm(q);B=[.1*randn(2,1);1];B=B/norm(B);w=(eye(3)-q*q')*.1*randn(3,1);v=(eye(3)-B*B')*.1*randn(3,1);x=[0;0;5;.1*randn(3,1);q;w;B;v];r=zeros(4,7);r(1:3,1)=x(1:3)+p(21)*q;r=r(:);o=struct('Center',randn(5,3),'Radius',.2+rand(5,1));f=(p(1)+p(20))*p(9);jet=[f;randn(2,1)];[P,Q]=SAFETY_M03_JETS(x,jet,randn(3,1),p);
 H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);Hm=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),cm,o);E(k,1)=max(abs(H(:)-Hm(:)))/max(1,max(abs(H(:))));
 t=tic;[A,b]=SAFETY_M06_3D(x,r,p,K,c,o,1,jet(2),jet(3));T(k,1)=toc(t)*1000;
 t=tic;[Am,bm]=SAFETY_M06_3D(x,r,p,K,cm,o,1,jet(2),jet(3));T(k,2)=toc(t)*1000;
 E(k,2)=max(abs(A(:)-Am(:)))/max(1,max(abs(A(:))));E(k,3)=max(abs(b(:)-bm(:)))/max(1,max(abs(b(:))));
end
 disp(array2table(max(E,[],1),'VariableNames',{'GeometryError','JacobianError','ResidualError'}));disp(table(["MATLAB";"MEX"],median(T,1)',max(T,[],1)','VariableNames',{'Mode','MedianMs','MaxMs'}));assert(all(max(E,[],1)<1e-6));
end
