function [r,info]=SAFETY_M05_INVERSE(u,r0,z,p,K,rawHLC,tol)
% QP座標 [鉛直加速度補正; 接平面力] を実姿勢で再現可能か確認。
if nargin<7,tol=1e-8;end
r=r0(:);u=u(:);info=struct('Implemented',true,'Success',false,'Residual',inf,'Message','入力不正');
if numel(u)~=4||any(~isfinite(u)),return;end
q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];
t=r;t(11)=t(11)+u(1);
[~,y]=SYSTEM_MODEL(5,x,struct('ref',t,'Fperp',u(2:4)),p,K);
[r,info]=SAFETY_INVERSE_TRANSLATION(2,y.F,r,z,p,K,rawHLC,tol);
end
