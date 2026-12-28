function [x1,y]=PM04_HLC_STEP(x,r,p,K,h,E)
% 水平理想誤差系を維持し、鉛直加速度を周期内一定とする比較モデル。
[x1,r1]=PM04_STEP(x,r,h,E);R=reshape(r,4,7);v=PM04_HLC_VERTICAL(x,r,K);a=R(3,3)+v(1);
x1(13:14)=x(13:14)+[h*x(14)+h^2*a/2;h*a];y=PM04_HLC_OUTPUT(x1,r1,p,K);
end
