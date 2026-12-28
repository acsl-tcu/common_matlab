function [F,f,b,az,D]=PM_HLC_REF_FORCE_FF(x,r,p,K,c)
% 実索の接空間で方向追従を構成する低次元近似。HLC水平6階系とは非等価。
R=reshape(r,4,7); q=x(7:9); w=x(10:12); m=p(1); ml=p(20); L=p(21); g=p(9);
e=R(1:3,1)-x(1:3)-L*q; v=R(1:3,2)-x(4:6)-L*w;
az=R(3,3)+K.F1*[e(3);v(3)];
% 参照索方向は公称加速度と水平位置速度補正から決定。
a=R(1:3,3); a(1:2)=a(1:2)+c.PD(1)*e(1:2)+c.PD(2)*v(1:2);
s=[0;0;-g]-a; n=norm(s); assert(n>0 && q(3)~=0,'索方向または鉛直逆力学特異点');
qd=s/n; P=eye(3)-q*q';
% 公称jerkを方向速度のフィードフォワードに使用。補正の微分は近似。
wd=-(eye(3)-qd*qd')*R(1:3,4)/n;
% 独立した方向追従ゲイン（試験では既存PD値を初期値として使用）。
if isfield(c,'CablePD'), k=c.CablePD; else, k=c.PD; end
% 公称軌道の接線推力を加える。補正加速度の高階逆算は行わない。
Fnom=PM_TARGET_FORCE(r,p);
acc=P*(k(1)*qd+k(2)*(wd-w)-Fnom/(m*L));
A=(m+ml)*(az+g)/q(3)+m*L*(w'*w);
F=-m*L*acc+A*q; f=norm(F); assert(f>0 && isfinite(f),'推力方向未定義'); b=F/f;
D=PM_HLC_DOMAIN(q,w,b,az,p);
end
