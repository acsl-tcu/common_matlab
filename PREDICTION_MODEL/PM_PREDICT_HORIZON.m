function [x,y]=PM_PREDICT_HORIZON(mode,x,u,p,K,c,H,N,E)
% M01/M02は従来と同じ周期・積分刻みで終端のみ復元する。
% M04は理想連続誤差系を直接伝播する。参照は同一Taylor多項式。
% EはM04の場合、必ず予測時間N*Hに対応する遷移行列を渡す。
assert(isscalar(N)&&N>=1&&N==fix(N)&&H>0);
assert(any(mode==[1 2 4]));
if mode==4
 if nargin<9,E=PM04_TRANSITION(K,N*H);end
 [x,r]=PM04_STEP(x,u,N*H,E);
 if nargout>1,y=PM04_OUTPUT(x,r,p,K);end
else
 if exist('PM_PREDICT_MEX','file')==3
  for i=1:N,x=PM_PREDICT_MEX(mode,x,u,p,K.F1,c.Tb,c.PD,H);end
 else
  for i=1:N,x=PM_MODEL_STEP(mode,x,u,p,K,c,H,[]);end
 end
 if nargout>1,[~,y]=PM_MODEL_RHS(mode,x,u,p,K,c);end
end
end
