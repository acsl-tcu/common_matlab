function [X,Y]=PM_PREDICT_PATH(mode,x,u,p,K,c,H,N)
% 全予測点を保持。M01/M02は物理入力一定、M04は同一Taylor参照。
assert(isscalar(N)&&N>=1&&N==fix(N)&&H>0);
assert(any(mode==[1 2 4]));
x=x(:);u=u(:);Y.t=(0:N)*H;
if mode==4
 X=zeros(14,N+1); X(:,1)=x; E=PM04_TRANSITION(K,H);
 Y.pL=zeros(3,N+1);Y.pQ=Y.pL; r=u;
 for i=1:N+1
  z=PM04_OUTPUT(X(:,i),r,p,K);Y.pQ(:,i)=z.pQ;Y.pL(:,i)=z.pL;
  if i<=N,[X(:,i+1),r]=PM04_STEP(X(:,i),r,H,E);end
 end
else
 if exist('PM_PATH_MEX','file')==3
  X=PM_PATH_MEX(mode,x,u,p,K.F1,c.Tb,c.PD,H,N);
 else
  X=zeros(12,N+1);X(:,1)=x;
  for i=1:N,X(:,i+1)=PM_MODEL_STEP_FAST(mode,X(:,i),u,p,K,c,H,[]);end
 end
 Y.pQ=X(1:3,:);Y.pL=Y.pQ+p(21)*X(7:9,:);
end
end
