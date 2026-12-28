function [A,b,info]=SAFETY_M06_3D(x,r,p,K,c,o,lambda,df,ddf)
% 水平解析感度・鉛直中心差分による全xyz局所線形化。推力微分は外部指定。安全保証ではない。
r=r(:);idx=reshape(reshape(1:28,4,7),4,7);idx=idx(1:3,:);idx=idx(:);
[Ah,bh,~,Ih]=SAFETY_M06_HOCBF(x,r,p,K,c,o,lambda,df,ddf);
g=-bh;H=Ih.H;
A=zeros(numel(g),21);
mask=mod(idx-1,4)<2;
A(:,mask)=Ah(:,idx(mask));
for j=find(~mask).'
 e=zeros(28,1);e(idx(j))=1e-5*max(1,abs(r(idx(j))));
 gp=SAFETY_M06_3D_RESIDUAL(x,r+e,p,K,c,o,lambda,df,ddf);
 gm=SAFETY_M06_3D_RESIDUAL(x,r-e,p,K,c,o,lambda,df,ddf);
 A(:,j)=(gp-gm)/(2*e(idx(j)));
end
b=-g;info=struct('Index',idx,'Residual',g,'H',H,'Conditional',true);
end
