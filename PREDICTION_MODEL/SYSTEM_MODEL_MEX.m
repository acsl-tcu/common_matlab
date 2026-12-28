function [dx,y]=SYSTEM_MODEL_MEX(mode,x,u,p,K)
% SYSTEM_MODEL と同じ入力・構造体出力。自動フォールバックなし。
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
y=struct('pQ',z(1:3),'vQ',z(4:6),'aQ',z(7:9),'pL',z(10:12),'vL',z(13:15),'aL',z(16:18),'q',z(19:21),'dq',z(22:24),'F',z(25:27),'Tension',z(28));
end
