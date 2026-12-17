function [lo,hi,ok]=CBF_ARPI_CAPACITY_FORCE_BOUNDS(u,bhat,qhat,c,Q)
% Integrated vertical force factor from actual command and bounded observations.
% bhat is inertial unit thrust direction; qhat is inertial cable direction down.
lo=NaN;hi=NaN;ok=false;bhat=bhat(:);qhat=qhat(:);
if ~Q.valid||numel(bhat)~=3||numel(qhat)~=3||any(~isfinite([u;bhat;qhat]))||abs(norm(bhat)-1)>1e-8||abs(norm(qhat)-1)>1e-8,return;end
if u-c.DU(1)<Q.Tlo-1e-10||u+c.DU(1)>Q.Thi+1e-10,return;end
% Clamp only the cosine evaluation, not the observation's consistency guard.
tc=acos(max(-1,min(1,-qhat(3))));ta=acos(max(-1,min(1,-bhat'*qhat)));
cl=max(0,tc-Q.dc);ch=min(c.cableLimit,tc+Q.dc);al=max(0,ta-Q.da);ah=min(c.bodyLimit+c.cableLimit,ta+Q.da);
if cl>ch||al>ah,return;end
lo=c.H*(u-c.DU(1))*cos(ch)*cos(ah);
hi=c.H*((u+c.DU(1))*cos(cl)*cos(al)+c.m*c.L*Q.qd^2*cos(cl));
ok=isfinite(lo)&&isfinite(hi)&&lo>0&&hi>=lo&&lo>=c.H*Q.forceMin-1e-10&&hi-lo<=c.H*Q.forceGap+1e-10;
end
