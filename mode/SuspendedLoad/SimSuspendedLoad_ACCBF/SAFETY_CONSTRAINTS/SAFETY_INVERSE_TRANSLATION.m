function [r,info]=SAFETY_INVERSE_TRANSLATION(mode,u,r0,z,p,K,rawHLC,tol)
% 現姿勢で実現可能な推力への厳密な瞬時逆変換。姿勢追従は別設計。
if nargin<8,tol=1e-8;end
r=r0(:);u=u(:);q=z(19:21);w=cross(z(22:24),q);x=[z(1:3);z(7:9);q;w];
[~,y]=SYSTEM_MODEL(mode,x,u,p);F=y.F;B=SYSTEM_MODEL_THRUST_VECTOR(z,1);f=B'*F;
info=struct('Implemented',true,'Success',false,'Residual',norm(F-f*B),'Message','現姿勢で実現不能');
if info.Residual>tol*max(1,norm(F)) || f<=0,return;end
% HLC鉛直目標加速度と推力のアフィン関係を利用。
if abs(q(3))<=eps || abs(q'*B)<=eps,info.Message='HLC特異点';return;end
raw=rawHLC(z,r,p,K);slope=(p(1)+p(20))/(q(3)*(q'*B));
r(11)=r(11)+(f-raw(1))/slope;
[actual,~]=SAFETY_REF_TO_INPUT(mode,z,r,p,K,rawHLC);info.Residual=norm(actual-u);info.Success=info.Residual<=tol*max(1,norm(u));
if info.Success,info.Message='瞬時入力一致';else,r=r0(:);info.Message='再評価不一致';end
end
