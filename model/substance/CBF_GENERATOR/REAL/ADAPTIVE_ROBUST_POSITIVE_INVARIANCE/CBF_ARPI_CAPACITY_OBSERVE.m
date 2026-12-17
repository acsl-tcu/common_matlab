function [Inew,status]=CBF_ARPI_CAPACITY_OBSERVE(I,Q,dv,Blo,Bhi)
% Call at end of a complete certified observation window, never narrow to a
% design cell unless the prior's complete rate-expanded path fits that cell.
Inew=I(:);status=-2;Blo=Blo(:);Bhi=Bhi(:);
G=CBF_ARPI_MASS_HORIZON_GUARD(I,Q,Q.N);
if ~G.finiteOK||numel(Blo)~=Q.N||numel(Bhi)~=Q.N||any(~isfinite([dv;Blo;Bhi]))||any(Blo<Q.H*Q.forceMin-1e-10)||any(Bhi<Blo)||any(Bhi-Blo>Q.H*Q.forceGap+1e-10),return;end
% The cell is a valid bound on the whole past window by the preceding guard.
% The true mass cannot have left it; no clipping by an uncertified estimate.
% Both the cell (certified for the complete past window) and the declared
% physical operating range bound the true mass. Their intersection is
% valid evidence, unlike clipping to an arbitrary candidate interval.
physical=[max(Q.interval(1),Q.physical(1));min(Q.interval(2),Q.physical(2))];
[J,st]=CBF_ARPI_ADAPTIVE_MASS_WINDOW(I,physical,Q.rate,Q.H,Q.m,Q.g,dv,2*Q.ev,Blo,Bhi);
if st~=1,status=st;return;end
if diff(J)>Q.W+1e-8||J(1)<G.forecast(1)-1e-10||J(2)>G.forecast(2)+1e-10,status=-3;return;end
Inew=J;status=1;
end
