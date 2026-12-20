function [J,status]=CBF_ARPI_DIRECT_MASS_SAMPLE(I,Q,age,m)
% SIM-only exact endpoint sample. Never extrapolate a future measurement.
% Check the previously certified rate-expanded interval and cell. Return a
% point observation ONLY at a boundary (caller owns the window schedule).
J=I(:);status=-1;
if numel(J)~=2||any(~isfinite(J))||J(1)>J(2)||~isscalar(age)||~isfinite(age)||age<0||age>Q.N||age~=fix(age)||~isscalar(m)||~isreal(m)||~isfinite(m),return;end
G=CBF_ARPI_MASS_HORIZON_GUARD(J,Q,Q.N);
if ~G.finiteOK,return;end
pad=32*eps(max([1;abs(J);abs(m)]));
lo=max(Q.physical(1),J(1)-Q.rate*age*Q.H);
hi=min(Q.physical(2),J(2)+Q.rate*age*Q.H);
if m<Q.physical(1)||m>Q.physical(2)||m<Q.interval(1)||m>Q.interval(2)||m<lo-pad||m>hi+pad,return;end
J=[m;m];status=1;
end
