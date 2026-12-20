function n=CBF_ARPI_FLIGHT_HORIZON(B,I)
% Guaranteed finite horizon from the current interval, not from mass truth.
% Physical prior remains full. Band is a certified operating domain, NOT a prior.
I=I(:);n=-1;
if numel(I)~=2||any(~isfinite(I))||I(1)>I(2)||diff(I)>B.W+1e-12,return;end
if I(1)<B.physical(1)||I(2)>B.physical(2),return;end
% The band is a worst-width MIDPOINT band, not a physical interval.
% For a constant payload the observed interval can only shrink. An actual
% compatible cell therefore certifies mass/trim indefinitely; no second
% erosion by B.W/2 is needed. Keep all cell guards and the observer width.
if B.rate==0
 if ~isempty(CBF_ARPI_FLIGHT_CELL(B,I)),n=Inf;end
 return;
end
sl=min(I(1)-B.band(1),B.band(2)-I(2));if sl<0,return;end
% When a declared physical range is contained in the connected common
% tube band, even the worst allowed mass evolution cannot leave it.
% In other cases only the sides that are not physically capped consume
% the finite horizon. No assumption of a future measurement is used.
left=I(1)-B.band(1);right=B.band(2)-I(2);
if B.physical(1)>=B.band(1),left=Inf;end
if B.physical(2)<=B.band(2),right=Inf;end
if isfield(B,'localTransfer')&&B.localTransfer
 % From the observation tick, n counts the remaining holds. With the
 % next shift, remaining suffix n-1 <= expiry-tick-1; no extra hold.
 % A positive mass-domain pad handles floating-point boundaries.
 n=max(0,floor((min(left,right)-1e-9)/(B.rate*B.H)));
else
 n=max(0,floor(min(left,right)/(B.rate*B.H))-1);
end
end
