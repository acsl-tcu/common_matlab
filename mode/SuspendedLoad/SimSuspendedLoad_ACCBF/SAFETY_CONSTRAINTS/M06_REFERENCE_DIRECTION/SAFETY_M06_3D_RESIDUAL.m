function [g,H]=SAFETY_M06_3D_RESIDUAL(x,r,p,K,c,o,lambda,df,ddf)
% 指定推力jetでの非線形4階残差。実時間の推力jet生成は別途必要。
x=x(:);r=r(:);B=x(13:15);w=x(16:18);
if isfield(c,'UseSafetyMex') && c.UseSafetyMex
 [d,y]=SYSTEM_MODEL_MEX(6,x,r,p,K);
else
 [d,y]=SYSTEM_MODEL(6,x,r,p,K);
end
f=B'*y.F;u=d(16:18)+B*(w'*w);
[P,Q]=SAFETY_M03_JETS(x,[f;df;ddf],u,p);
H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);
[~,b]=SAFETY_HOCBF_AFFINE(H,zeros(size(H,1),0),lambda);g=-b;
end
