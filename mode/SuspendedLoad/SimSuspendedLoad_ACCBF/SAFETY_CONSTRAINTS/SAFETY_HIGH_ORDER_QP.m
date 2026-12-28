function [u,info]=SAFETY_HIGH_ORDER_QP(mode,x,r,p,K,c,o,lambda,jet,u0,W,lb,ub)
% M03: jet=[f;df], u=[ddf;ub(3)]。M06: jet=[df;ddf], u=xyz21参照補正。
% 真の推力微分を外部指定する条件付きモデル。実HLCへの適用は未実装。
if nargin<12,lb=[];end
if nargin<13,ub=[];end
u=[];t=tic;jet=jet(:);r=r(:);assert(numel(jet)==2&&all(isfinite(jet)));
switch mode
 case 3
  [A,b,psi]=SAFETY_M03_HOCBF(x,jet(1),jet(2),p,c,o,lambda);
  residual=@(z)direct3(z);
 case 6
  [A,b,I]=SAFETY_M06_3D(x,r,p,K,c,o,lambda,jet(1),jet(2));
  [~,~,psi]=SAFETY_HOCBF_AFFINE(I.H,zeros(size(I.H,1),0),lambda);
  residual=@(z)direct6(z);
 otherwise,error('Only M03 and M06 supported');
end
info=struct('Accepted',false,'Status','lower_barrier_rejected','Time',0,'MinLower',min([inf;psi(:)]),'Conditional',true);
if any(psi(:)<-1e-8),info.Time=toc(t);return;end
[u,qinfo]=SAFETY_QP(A,b,u0,W,lb,ub,residual);
info=qinfo;info.Conditional=true;info.MinLower=min([inf;psi(:)]);info.Time=toc(t);
 function g=direct3(z)
 [P,Q]=SAFETY_M03_JETS(x,[jet;z(1)],z(2:4),p);
 H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);
 g=check(H);
 end
 function g=direct6(z)
 rt=r;rt(I.Index)=rt(I.Index)+z;
 [~,H]=SAFETY_M06_3D_RESIDUAL(x,rt,p,K,c,o,lambda,jet(1),jet(2));
 g=check(H);
 end
 function g=check(H)
 [~,rhs,L]=SAFETY_HOCBF_AFFINE(H,zeros(size(H,1),0),lambda);
 g=-rhs;if any(L(:)<-1e-8),g(:)=NaN;end
 end
end
