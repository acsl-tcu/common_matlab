function [A,b,h,dh,C,d]=SAFETY_AFFINE_SECOND_ORDER(mode,x,p,c,o,gamma)
% M01/M02の入力アフィン性を利用した係数抽出（差分近似ではない）。
assert(ismember(mode,[1 2]) && isscalar(gamma) && gamma>0);
[~,y]=SYSTEM_MODEL(mode,x,zeros(3,1),p);[h,dh,d]=SAFETY_GEOMETRY(y,c,o);
C=zeros(numel(h),3);
for k=1:3
 u=zeros(3,1);u(k)=1;[~,y]=SYSTEM_MODEL(mode,x,u,p);[~,~,v]=SAFETY_GEOMETRY(y,c,o);C(:,k)=v-d;
end
w=h./(1+dh.^2);A=w.*C;b=-w.*d-(atan(dh)+pi/2).*(dh+gamma*h);
end
