function [d,y]=PM_MODEL_RHS_ACCEL(mode,x,u,p,K,c)
% M03/M06の方向加速度入力型候補。18格納成分、14独立状態。
% M03: u=[f; a(3)]。M06: u.ref=28成分、u.a=接線加速度入力。
% M06は参照のみでは閉じない。追加入力の必要性を明示する比較用。
assert(numel(x)==18,'18成分状態が必要');b=x(13:15);w=x(16:18);
if mode==3
 f=u(1);a=u(2:4);
elseif mode==6
 r=reshape(u.ref,4,7);q=x(7:9);v=x(10:12);L=p(21);
 e=r(1:3,1)-x(1:3)-L*q;ev=r(1:3,2)-x(4:6)-L*v;
 az=r(3,3)+K.F1*[e(3);ev(3)];D=PM_HLC_DOMAIN(q,v,b,az,p);
 assert(D.regular,'HLC特異点');f=D.f;a=u.a;
else,error('M03/M06のみ');end
[dx,y]=PM_DYNAMICS(2,x(1:12),f*b,p);
[db,ddb]=PM_DIRECTION_ACCEL(b,w,a);d=[dx;db;ddb];
end
