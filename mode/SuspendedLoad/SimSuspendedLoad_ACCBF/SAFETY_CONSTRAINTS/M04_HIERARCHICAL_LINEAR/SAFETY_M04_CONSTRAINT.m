function [A,b,idx,h,dh]=SAFETY_M04_CONSTRAINT(x,r,p,K,c,o,gamma,step)
% 全xyz目標値21成分の局所線形化。A*delta>=b。
if nargin<8,step=1e-5;end
r=r(:);
I=reshape(1:28,4,7);idx=reshape(I(1:3,:),[],1);
[v,h,dh]=SAFETY_M04_RESIDUAL(x,r,p,K,c,o,gamma);b=-v;A=zeros(numel(v),21);
for k=1:21
 e=zeros(28,1);e(idx(k))=step;
 A(:,k)=(SAFETY_M04_RESIDUAL(x,r+e,p,K,c,o,gamma)-SAFETY_M04_RESIDUAL(x,r-e,p,K,c,o,gamma))/(2*step);
end
end
