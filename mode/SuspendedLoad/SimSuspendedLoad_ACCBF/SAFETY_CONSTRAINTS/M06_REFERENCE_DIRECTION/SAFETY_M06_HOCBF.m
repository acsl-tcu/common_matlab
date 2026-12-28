function [A,b,psi,info]=SAFETY_M06_HOCBF(x,r,p,K,c,o,lambda,df,ddf)
% 水平目標値14成分の条件付き4階制約 A*delta_r>=b。
% df,ddfは外部指定の真の推力微分。HLC形式微分で代用しない。
% 鉛直目標値は固定。実ZOHの安全保証ではない。
x=x(:);r=r(:);q=x(7:9);B=x(13:15);w=x(16:18);
assert(numel(r)==28 && isscalar(df)&&isscalar(ddf)&&all(isfinite([df,ddf])));
if isfield(c,'UseSafetyMex') && c.UseSafetyMex
 [d,y]=SYSTEM_MODEL_MEX(6,x,r,p,K);
else
 [d,y]=SYSTEM_MODEL(6,x,r,p,K);
end
f=B'*y.F;alpha=(y.aL(3)+p(9))/q(3);
assert(isfinite(alpha*f)&&alpha*f~=0 && q'*B~=0 && q(3)~=0);
Pb=eye(3)-B*B';Pq=eye(3)-q*q';
G=zeros(2,28);G(1,1:4:21)=K.F2(:)';G(2,2:4:22)=K.F3(:)';G(1,25)=1;G(2,26)=1;
J=-p(1)*p(21)/(alpha*f)*Pb*Pq(:,1:2)*G;
u0=d(16:18)+B*(w'*w);
[C,~,H0]=SAFETY_M03_FOURTH(x,[f;df;ddf],p,c,o);
H=H0;H(:,5)=H(:,5)+C*u0;
[A,b,psi]=SAFETY_HOCBF_AFFINE(H,C*J,lambda);
info=struct('f',f,'u0',u0,'J',J,'H',H,'ActiveIndex',find(any(G~=0,1)),'Conditional',true);
end
