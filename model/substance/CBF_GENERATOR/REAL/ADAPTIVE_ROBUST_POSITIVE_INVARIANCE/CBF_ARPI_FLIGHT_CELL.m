function idx=CBF_ARPI_FLIGHT_CELL(B,I)
% Choose a compatible controller within the SAME common invariant tube.
idx=[];score=-Inf;I=I(:);
if numel(I)~=2||any(~isfinite(I))||I(1)>I(2)||I(1)<B.physical(1)||I(2)>B.physical(2)||diff(I)>B.W+1e-10,return;end
for j=1:numel(B.Q)
 q=B.Q{j};
 % In the constant case the admitted width must also fit this cell's
 % observer contract, so a future subset need not contract any further.
 if B.rate==0&&diff(I)>q.W+1e-10,continue;end
 G=CBF_ARPI_MASS_HORIZON_GUARD(I,q,q.N);s=min([G.startSlack,G.rangeSlack,G.renewSlack]);
 if G.finiteOK&&s>1e-10&&s>score,idx=j;score=s;end
end
end
