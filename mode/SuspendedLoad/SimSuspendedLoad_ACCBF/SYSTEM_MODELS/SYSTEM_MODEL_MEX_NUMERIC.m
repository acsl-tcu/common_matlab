function [dx,z]=SYSTEM_MODEL_MEX_NUMERIC(mode,x,u,p,K)
% 高速数値出力。z は28成分。自動フォールバックなし。
if nargin<5,K=[];end
x=x(:);p=p(:);
switch mode
 case 0
  [dx,z]=PM_FULL_MODEL_MEX(x,u(:),p);
  F=SYSTEM_MODEL_THRUST_VECTOR(x,u(1));
  z=[z;F;p(20)*x(19:21)'*([0;0;-p(9)]-dx(16:18))];
 case {1,2,3,5}
  k=zeros(2,1);
  if mode==5,k=K.F1(:);u=[u.ref(:);u.Fperp(:)];end
  [dx,z]=PM_INPUT_MODELS_MEX(mode,x,u(:),p,k);
 case {4,6}
  [dx,z]=PM_HLC_MODELS_MEX(mode,x,u(:),p,[K.F1(:);K.F2(:);K.F3(:)],K.dt);
 otherwise,error('モデル番号不正');
end
end
