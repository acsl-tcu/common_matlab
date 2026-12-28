function [d,y]=PM_MODEL_RHS_SECOND(mode,x,u,p,K,c)
% M03/M06 二階候補。状態末尾は b, db (各3成分)。
assert(numel(x)==18,'18成分状態が必要'); b=x(13:15); w=x(16:18);
if mode==3
 f=u(1); bd=u(2:4)/norm(u(2:4));
elseif mode==6
 [~,~,bd,az]=PM_HLC_REF_FORCE_GEOMETRIC(x(1:12),u,p,K,c);
 D=PM_HLC_DOMAIN(x(7:9),x(10:12),b,az,p);assert(D.regular,'HLC特異点');f=D.f;
else,error('M03/M06のみ');end
[a,y]=PM_DYNAMICS(2,x(1:12),f*b,p);
[v,acc]=PM_DIRECTION_SECOND(b,w,bd,c.DirectionPD);d=[a;v;acc];
end
