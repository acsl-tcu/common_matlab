function TEST_SAFETY_FOURTH(N)
% 既存2階式との一致、4階アフィン性、球面Taylor条件。保存なし。
if nargin<1,N=1000;end
old=rng;guard=onCleanup(@()rng(old));rng(44);par=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");par.set("loadmass",.14);par.set("cableL",2);p=par.get();c=SYSTEM_GEOMETRY_CONFIG();E=zeros(N,4);
for k=1:N
 q=[.2*randn(2,1);-1];q=q/norm(q);b=[.2*randn(2,1);1];b=b/norm(b);w=(eye(3)-q*q')*randn(3,1);v=(eye(3)-b*b')*randn(3,1);x=[randn(6,1);q;w;b;v];f=[(p(1)+p(20))*p(9);randn(2,1)];u=randn(3,1);o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 [P,Q]=SAFETY_M03_JETS(x,f,u,p);H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);[dx,y]=SYSTEM_MODEL(3,x,[f(1);u],p);[h,dh,ddh]=SAFETY_GEOMETRY(y,c,o);E(k,1)=norm(H(:,1:3)-[h,dh,ddh],inf);E(k,2)=norm([2*P(:,3)-dx(4:6);2*Q(:,3)-dx(10:12)],inf);
 [C,d]=SAFETY_M03_FOURTH(x,f,p,c,o);E(k,3)=norm(C*u+d-H(:,5),inf);
 for n=1:4,s=0;for j=0:n,s=s+Q(:,j+1)'*Q(:,n-j+1);end;E(k,4)=max(E(k,4),abs(s));end
end
 disp(array2table(max(E,[],1),'VariableNames',{'GeometryError','DynamicsError','AffineError','SphereError'}));assert(all(max(E,[],1)<1e-7));
end
