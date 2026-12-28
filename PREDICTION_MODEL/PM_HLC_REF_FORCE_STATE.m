function [F,f,b,az,D]=PM_HLC_REF_FORCE_STATE(x,r,p,K,c)
% M05候補: 平坦性推力の接線成分と実索方向の鉛直逆力学を合成。
% 負張力・特異点を隠さない。入力飽和なし。
R=reshape(r,4,7);q=x(7:9);w=x(10:12);L=p(21);m=p(1);ml=p(20);g=p(9);
e=R(1:3,1)-x(1:3)-L*q;v=R(1:3,2)-x(4:6)-L*w;
kp=[c.PD(1);c.PD(1);K.F1(1)];kv=[c.PD(2);c.PD(2);K.F1(2)];
ea=-kp.*e-kv.*v;ej=-kp.*v-kv.*ea;
R(1:3,3)=R(1:3,3)-ea;R(1:3,4)=R(1:3,4)-ej;R(1:3,5)=R(1:3,5)+kp.*ea+kv.*ej;
az=R(3,3);assert(q(3)~=0,'鉛直逆力学特異点');
Fd=PM_TARGET_FORCE(R(:),p);A=(m+ml)*(az+g)/q(3)+m*L*(w'*w);
F=(eye(3)-q*q')*Fd+A*q;f=norm(F);assert(f>0 && isfinite(f),'推力方向未定義');b=F/f;
D=PM_HLC_DOMAIN(q,w,b,az,p);
end
