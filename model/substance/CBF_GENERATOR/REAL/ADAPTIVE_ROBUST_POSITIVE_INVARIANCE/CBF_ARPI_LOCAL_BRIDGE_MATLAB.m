function [code,u,d]=CBF_ARPI_LOCAL_BRIDGE_MATLAB(M,b,Fz,G,nom,lo,hi,scale)
% Same bounded row projection as the research bridge; no infeasibility claim.
code=0;u=max(lo,min(hi,nom));d=[-Inf;0;0];limit=1-1e-7-1e-9;
for k=0:12
 x=Fz+G*u;v=M*x;ratio=abs(v)+b+1e-12*(1+abs(M)*abs(x)+b);
 [worst,j]=max(ratio);d=[1-worst;k;(k+1)*size(M,1)];
 if ~isfinite(worst),return;end
 if worst<=limit,code=1+double(k>0);return;end
 if k==12,return;end
 a=(2*double(v(j)>=0)-1)*(M(j,:)*G).';den=sum((a.*scale).^2);
 if den<=1e-30,return;end
 u=max(lo,min(hi,u-(worst-limit+1e-8)/den*a.*scale.^2));
end
end
