function [F,f,b,az]=PM_HLC_REF_FORCE(x,r,p,K,c,b)
% M05/M06共通候補。鉛直は既存HLCの第一層、水平は明示的な低次元PD近似。
% 高階項は理想誤差系の時間微分。Vfdの仮想入力列とは区別する。
R=reshape(r,4,7); q=x(7:9); w=x(10:12); L=p(21);
e=R(1:3,1)-x(1:3)-L*q; v=R(1:3,2)-x(4:6)-L*w;
kp=[c.PD(1);c.PD(1);K.F1(1)]; kv=[c.PD(2);c.PD(2);K.F1(2)];
ea=-kp.*e-kv.*v; ej=-kp.*v-kv.*ea;
R(1:3,3)=R(1:3,3)-ea; R(1:3,4)=R(1:3,4)-ej;
R(1:3,5)=R(1:3,5)+kp.*ea+kv.*ej;
Fd=PM_TARGET_FORCE(R(:),p); az=R(3,3);
if nargin<6, b=Fd/norm(Fd); else, b=b/norm(b); end
% 実索方向に対する鉛直加速度の逆力学。飽和は追加しない。
den=q(3)*(q'*b); assert(abs(den)>1e-8,'鉛直逆力学の特異点');
f=((p(1)+p(20))*(az+p(9))+p(1)*L*q(3)*(w'*w))/den;
F=f*b;
end
