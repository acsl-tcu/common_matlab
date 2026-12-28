function [dx,y]=MODEL_HLC_TANGENTIAL_FORCE(x,r,p,K,Fperp)
% M05の厳密な入力付き10自由度力学。参照のみで閉じるとは仮定しない。
% Fperp は任意の3成分入力。索接平面へ射影する。
x=x(:);r=reshape(r,4,7);q=x(7:9);w=x(10:12);L=p(21);mQ=p(1);mL=p(20);
pL=x(1:3)+L*q;vL=x(4:6)+L*w;
az=r(3,3)+K.F1*[r(3,1)-pL(3);r(3,2)-vL(3)];
assert(q(3)~=0,'HLC vertical singularity');
A=(mQ+mL)*(az+p(9))/q(3)+mQ*L*(w'*w);
F=(eye(3)-q*q')*Fperp(:)+A*q;
[dx,y]=SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(2,x,F,p);
end
