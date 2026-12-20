function G=CBF_ARPI_MASS_HORIZON_GUARD(I,Q,horizonTicks)
% At an observation-window boundary. No future shrinkage assumption.
% Guarantees the mass/trim part only, not state admission, obstacle safety,
% or existence of a successor cell. Physical prior remains 0..ideal limit.
I=I(:);assert(numel(I)==2&&all(isfinite(I))&&I(1)<=I(2)&&I(1)>=Q.physical(1)&&I(2)<=Q.physical(2)&&isscalar(horizonTicks)&&isfinite(horizonTicks)&&horizonTicks>=0&&horizonTicks==floor(horizonTicks));
ticks=max(Q.N,ceil(horizonTicks/Q.N)*Q.N);T=ticks*Q.H;F=[max(Q.physical(1),I(1)-Q.rate*T);min(Q.physical(2),I(2)+Q.rate*T)];
if Q.rate>0,Fend=Q.physical;else,Fend=I;end
start=Q.eps-diff(I)/2-Q.rate*Q.dt;
ms=rangeSlack(F,Q);msEnd=rangeSlack(Fend,Q);
% For every future valid window, width <= Q.W. Midpoint compensation then
% remains within eps over the complete next window. Mass range is checked
% without using any hypothetical future narrowing. No projection to cell.
G=struct('horizon',T,'forecast',F,'terminalForecast',Fend,'startSlack',start,'renewSlack',Q.renewMargin,'rangeSlack',ms,'enduringRangeSlack',msEnd,'finiteOK',Q.valid&&start>=0&&ms>=0,'enduringOK',Q.valid&&start>=0&&msEnd>=0);
end

function s=rangeSlack(F,Q)
% At an independently declared physical endpoint, equality is safe.
% Only the capped side is removed; an interior cell edge still needs slack.
left=F(1)-Q.interval(1);right=Q.interval(2)-F(2);
if Q.physical(1)>=Q.interval(1)&&F(1)>=Q.physical(1),left=Inf;end
if Q.physical(2)<=Q.interval(2)&&F(2)<=Q.physical(2),right=Inf;end
s=min(left,right);
end
