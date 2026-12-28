function [d,y]=PM_MODEL_RHS_HLC(mode,x,u,p,K,c)
% STEP12比較候補。既存APIとMEXは変更しない。瞬時状態方程式のみ。
switch mode
 case 3
  [d,y]=PM_MODEL_RHS(3,x,u,p,K,c);
 case 4
  [d,y]=PM_MODEL_RHS(4,x,u,p,K,c);
 case 5
  F=PM_HLC_REF_FORCE(x,u,p,K,c); [d,y]=PM_DYNAMICS(2,x,F,p);
 case 6
  b=x(13:15)/norm(x(13:15)); [~,~,bd]=PM_HLC_REF_FORCE(x(1:12),u,p,K,c);
  F=PM_HLC_REF_FORCE(x(1:12),u,p,K,c,b);
  [a,y]=PM_DYNAMICS(2,x(1:12),F,p); d=[a;(eye(3)-b*b')*bd/c.Tb];
 otherwise
  [d,y]=PM_MODEL_RHS(mode,x,u,p,K,c);
end
end
