function [r,info]=SAFETY_M03_INVERSE(u,r0,z,p,K,rawHLC,tol)
% 推力と方向加速度を鉛直2階・水平6階目標値へ逆変換。
if nargin<7,tol=1e-8;end
r=r0(:);u=u(:);info=struct('Implemented',true,'Success',false,'Residual',inf,'Message','入力不正');
B=SYSTEM_MODEL_THRUST_VECTOR(z,1);q=z(19:21);raw=rawHLC(z,r,p,K);[dx,~]=SYSTEM_MODEL(0,z,raw,p,K);[~,db]=SYSTEM_MODEL_BODY_DIRECTION(z,dx);
if numel(u)~=4 || any(~isfinite(u)) || u(1)<=0 || abs(q(3)*(q'*B))<1e-10,return;end
if abs(B'*u(2:4)+db'*db)>tol*max(1,norm(u(2:4))),info.Message='方向加速度の球面条件不一致';return;end
r(11)=r(11)+(u(1)-raw(1))*q(3)*(q'*B)/(p(1)+p(20));
v=SAFETY_REF_TO_INPUT(3,z,r,p,K,rawHLC);D=zeros(3,2);
for j=1:2
 t=r;t(24+j)=t(24+j)+1;w=SAFETY_REF_TO_INPUT(3,z,t,p,K,rawHLC);D(:,j)=w(2:4)-v(2:4);
end
if rank(D)<2, r=r0(:);info.Message='水平逆変換特異';return;end
r(25:26)=r(25:26)+D\(u(2:4)-v(2:4));
w=SAFETY_REF_TO_INPUT(3,z,r,p,K,rawHLC);info.Residual=norm(w-u);info.Success=info.Residual<=tol*max(1,norm(u));
if info.Success,info.Message='瞬時入力一致';else,r=r0(:);info.Message='再評価不一致';end
end
