function [x1,y]=PM_MODEL_STEP_FAST(mode,x,u,p,K,c,h,E)
% MEXは予測積分のみ。出力復元は既存MATLAB式を共用する。
if nargin<8,E=PM04_TRANSITION(K,h);end
if any(mode==[1 2 3 5 6]) && exist('PM_PREDICT_MEX','file')==3
 x1=PM_PREDICT_MEX(mode,x,u,p,K.F1,c.Tb,c.PD,h);
 if nargout>1
  if any(mode==[5 6]),u=PM_REF_SHIFT(u,h);end
  [~,y]=PM_MODEL_RHS(mode,x1,u,p,K,c);
 end
else
 [x1,y]=PM_MODEL_STEP(mode,x,u,p,K,c,h,E);
end
end
