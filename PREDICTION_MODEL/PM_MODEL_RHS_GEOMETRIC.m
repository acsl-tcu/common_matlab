function [d,y]=PM_MODEL_RHS_GEOMETRIC(mode,x,u,p,K,c)
% STEP15候補。M03/M04は維持。M05/M06のみ目標推力方向を変更。
if mode==5
 F=PM_HLC_REF_FORCE_GEOMETRIC(x,u,p,K,c);[d,y]=PM_DYNAMICS(2,x,F,p);
elseif mode==6
 b=x(13:15)/norm(x(13:15));[~,~,bd,az]=PM_HLC_REF_FORCE_GEOMETRIC(x(1:12),u,p,K,c);
 D=PM_HLC_DOMAIN(x(7:9),x(10:12),b,az,p);assert(D.regular,'鉛直逆力学特異点');
 [a,y]=PM_DYNAMICS(2,x(1:12),D.f*b,p);d=[a;(eye(3)-b*b')*bd/c.Tb];
else
 [d,y]=PM_MODEL_RHS_HLC(mode,x,u,p,K,c);
end
end
