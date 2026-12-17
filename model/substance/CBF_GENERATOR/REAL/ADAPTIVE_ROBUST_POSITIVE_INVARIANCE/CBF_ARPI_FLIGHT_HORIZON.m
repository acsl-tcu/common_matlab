function n=CBF_ARPI_FLIGHT_HORIZON(B,I)
% Guaranteed finite horizon from the current interval, not from mass truth.
% Physical prior remains full. Band is a certified operating domain, NOT a prior.
I=I(:);n=-1;
if numel(I)~=2||any(~isfinite(I))||I(1)>I(2)||diff(I)>B.W+1e-12,return;end
if I(1)<B.physical(1)||I(2)>B.physical(2),return;end
sl=min(I(1)-B.band(1),B.band(2)-I(2));if sl<0,return;end
if B.rate==0,n=Inf;return;end
% When a declared physical range is contained in the connected common
% tube band, even the worst allowed mass evolution cannot leave it.
% In other cases only the sides that are not physically capped consume
% the finite horizon. No assumption of a future measurement is used.
left=I(1)-B.band(1);right=B.band(2)-I(2);
if B.physical(1)>=B.band(1),left=Inf;end
if B.physical(2)<=B.band(2),right=Inf;end
n=max(0,floor(min(left,right)/(B.rate*B.H))-1);
end
