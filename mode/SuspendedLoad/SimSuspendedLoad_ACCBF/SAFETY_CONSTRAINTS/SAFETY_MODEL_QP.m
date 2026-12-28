function [u,info]=SAFETY_MODEL_QP(mode,x,u0,r,p,K,c,o,gamma,W,lb,ub)
% 全7方式の基礎2階制約を共通QPに接続。入力座標は方式ごとに異なる。
% M00/01/02/03:絶対入力、M05:[鉛直加速度補正;接平面力]。
% M04:xyz21参照補正、M06:28参照補正（2階では鉛直のみ有効）。
if nargin<11,lb=[];end
if nargin<12,ub=[];end
res=[];r=r(:);
switch mode
 case 0,[A,b]=SAFETY_M00_CONSTRAINT(x,p,c,o,gamma);
 case 1,[A,b]=SAFETY_M01_CONSTRAINT(x,p,c,o,gamma);
 case 2,[A,b]=SAFETY_M02_CONSTRAINT(x,p,c,o,gamma);
 case 3,[A,b]=SAFETY_M03_CONSTRAINT(x,p,c,o,gamma);
 case 4
  [A,b,idx]=SAFETY_M04_CONSTRAINT(x,r,p,K,c,o,gamma);
  res=@(d)SAFETY_M04_RESIDUAL(x,apply(d),p,K,c,o,gamma);
 case 5,[A,b]=SAFETY_M05_CONSTRAINT(x,r,p,K,c,o,gamma);
 case 6,[A,b]=SAFETY_M06_CONSTRAINT(x,r,p,K,c,o,gamma);
 otherwise,error('Unknown mode');
end
[u,info]=SAFETY_QP(A,b,u0,W,lb,ub,res);
 function rt=apply(d)
 rt=r;rt(idx)=rt(idx)+d;
 end
end
