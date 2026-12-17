function cap=CBF_ARPI_RAY_CAP(lz,U,b,v0,direction)
% Largest alpha in [0,1] satisfying the affine endpoint rows, assuming
% alpha=0 is feasible. A nonfinite result requests the original R3 search.
cap=NaN;
y=lz+U*v0;d=U*direction;r=1-1e-7-b;
if any(~isfinite([y;d;r]))||any(abs(y)>r+1e-12),return;end
p=d>0;n=d<0;
cap=min([1;(r(p)-y(p))./d(p);(-r(n)-y(n))./d(n)]);
cap=max(0,min(1,cap));
end
