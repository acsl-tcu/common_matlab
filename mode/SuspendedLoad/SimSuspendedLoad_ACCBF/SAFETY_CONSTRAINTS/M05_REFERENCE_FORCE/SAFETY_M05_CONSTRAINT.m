function [A,b,h,dh,C,d]=SAFETY_M05_CONSTRAINT(x,r,p,K,c,o,gamma)
% 入力は [鉛直加速度目標の補正; 接平面力の3成分]。
% r は公称参照。接平面力は絶対値で指定する。
q=x(7:9);P=eye(3)-q*q';assert(q(3)~=0);
[~,y]=SYSTEM_MODEL(5,x,struct('ref',r,'Fperp',zeros(3,1)),p,K);
[~,~,h,dh,Cf,df]=SAFETY_M02_CONSTRAINT(x,p,c,o,gamma);
C=Cf*[(p(1)+p(20))/q(3)*q,P];d=df+Cf*y.F;
cfg=CONFIG_M05();[A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,gamma,cfg.UseMex);
end
