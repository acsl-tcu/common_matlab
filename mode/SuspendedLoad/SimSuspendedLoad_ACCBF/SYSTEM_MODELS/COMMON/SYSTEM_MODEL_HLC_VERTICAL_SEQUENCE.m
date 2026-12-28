function [v,A]=SYSTEM_MODEL_HLC_VERTICAL_SEQUENCE(x,r,K)
% 元のVfd生成式の鉛直仮想入力列を直接計算する。
% v(2:6)は生成式の値であり、真の時間微分とは仮定しない。
R=reshape(r,4,7); e=R(3,1:2)'-x(13:14); h=K.dt;
A=[1 h;0 1]-[h^2/2;h]*K.F1;
v=zeros(1,6); for j=1:6,v(j)=K.F1*e;e=A*e;end
end
