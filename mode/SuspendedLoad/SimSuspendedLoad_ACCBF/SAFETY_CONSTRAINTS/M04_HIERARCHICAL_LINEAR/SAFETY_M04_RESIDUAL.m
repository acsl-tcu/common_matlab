function [v,h,dh]=SAFETY_M04_RESIDUAL(x,r,p,K,c,o,gamma)
% 理想モデルの復元幾何に対する残差。実状態の瞬時変化ではない。
cfg=CONFIG_M04();
[~,y]=SYSTEM_MODEL(4,x,r,p,K);[h,dh,ddh]=SAFETY_GEOMETRY(y,c,o,cfg.UseMex);
v=SAFETY_CBF_SECOND_ORDER(h,dh,ddh,gamma);
end
