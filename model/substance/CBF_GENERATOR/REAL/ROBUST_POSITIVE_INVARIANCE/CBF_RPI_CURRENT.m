function [ok,sl,it]=CBF_RPI_CURRENT(z,D)
%#codegen
if any(~isfinite(z)),ok=false;sl=-Inf;it=0;return;end
[ok,sl,it]=witness(z,D.currentReserve,D);
end
function [ok,sl,it]=witness(c,reserve,D)
% Alternating projection between coefficient box and affine equality.
% Last iterate is NEVER accepted just because the iteration ended.
% Exact-arithmetic residual bound: right inverse R*(C*R)^(-1).
y=D.R*c;target=c./D.scale;lim=1-reserve-1e-6;
ok=false;sl=-Inf;it=0;if any(lim<=0),return;end
for k=0:256
 residual=target-D.Cs*y;
 sl=min(1-reserve-abs(y)-D.repairRow*norm(residual,Inf));
 if sl>=1e-8,ok=true;it=k;return;end
 if k==256,it=k;return;end
 y=min(lim,max(-lim,y));y=y+D.Rs*(target-D.Cs*y);
end
end
