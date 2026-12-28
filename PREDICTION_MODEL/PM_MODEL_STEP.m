function [x1,y]=PM_MODEL_STEP(mode,x,u,p,K,c,h,E)
% 参照入力モデルは周期内Taylor参照を評価する。物理入力は保持する。
if mode==4
 if nargin<8,E=PM04_TRANSITION(K,h);end
 [x1,r1]=PM04_STEP(x,u,h,E);y=PM04_OUTPUT(x1,r1,p,K);return;
end
x1=x; dt=h/5;
for j=1:5
 t=(j-1)*dt;
 if any(mode==[5 6])
  a=PM_REF_SHIFT(u,t); b=PM_REF_SHIFT(u,t+dt/2); d=PM_REF_SHIFT(u,t+dt);
  k1=PM_MODEL_RHS(mode,x1,a,p,K,c);k2=PM_MODEL_RHS(mode,x1+dt*k1/2,b,p,K,c);
  k3=PM_MODEL_RHS(mode,x1+dt*k2/2,b,p,K,c);k4=PM_MODEL_RHS(mode,x1+dt*k3,d,p,K,c);
  x1=x1+dt*(k1+2*k2+2*k3+k4)/6;
 else
  x1=PM_RK4(@(v)PM_MODEL_RHS(mode,v,u,p,K,c),x1,dt);
 end
end
if any(mode==[3 6]),x1(13:15)=x1(13:15)/norm(x1(13:15));end
if any(mode==[5 6]),u=PM_REF_SHIFT(u,h);end
[~,y]=PM_MODEL_RHS(mode,x1,u,p,K,c);
end
