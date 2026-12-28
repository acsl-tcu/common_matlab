function [r,info]=SAFETY_M00_INVERSE(u,r0,z,p,K,rawHLC,tol)
% 飽和前HLCの瞬時逆変換。鉛直2階、水平6階、yaw2階を使用。
if nargin<7,tol=1e-8;end
r=r0(:);u=u(:);info=struct('Implemented',true,'Success',false,'Residual',inf,'Message','入力不正');
if numel(u)~=4||any(~isfinite(u))||u(1)<=0,return;end
q=z(19:21);B=SYSTEM_MODEL_THRUST_VECTOR(z,1);den=q(3)*(q'*B);
if abs(den)<1e-10,info.Message='HLC特異点';return;end
v=rawHLC(z,r,p,K);r(11)=r(11)+(u(1)-v(1))*den/(p(1)+p(20));
v=rawHLC(z,r,p,K);idx=[25 26 12];D=zeros(3);
for j=1:3
 t=r;t(idx(j))=t(idx(j))+1;w=rawHLC(z,t,p,K);D(:,j)=w(2:4)-v(2:4);
end
if any(~isfinite(D(:)))||rcond(D)<1e-12,r=r0(:);info.Message='逆変換特異';return;end
r(idx)=r(idx)+D\(u(2:4)-v(2:4));w=rawHLC(z,r,p,K);
info.Residual=norm(w-u);info.Success=isfinite(info.Residual)&&info.Residual<=tol*max(1,norm(u));
if info.Success,info.Message='瞬時入力一致';else,r=r0(:);info.Message='再評価不一致';end
end
