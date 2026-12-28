function [u,raw,vf,vs,F] = PM_HLC_INPUT(z,xd,p,K)
% 既存HLCの生成関数をそのまま呼ぶ。推定誤差なしの比較用。
e=z(4:6); c=cos(e/2); s=sin(e/2);
quat=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];
x=[quat;z(10:12);z(13:24)]; xd=xd(:).'; xd(4)=e(3)+atan2(sin(xd(4)-e(3)),cos(xd(4)-e(3)));
P=[p([1 6 7 8 9 20 21]),0,0];
vf=Vfd_SuspendedLoadxyDst([],K.dt,x,xd,K.F1);
vs=Vs_SuspendedLoadxyDst([],x,xd,vf,P,K.F2,K.F3,K.F4);
f=Uf_SuspendedLoadxyDst([],x,xd,vf,P);
B=Beta2_SuspendedLoadxyDst([],x,xd,vf,P);
a=V2_alpha2_SuspendedLoadxyDst([],x,xd,vf,vs',P);
raw=[f(1);B\a]; u=min([20;1;1;1],max([0;-1;-1;-1],raw));
F=PM_FORCE(z,u(1));
end
