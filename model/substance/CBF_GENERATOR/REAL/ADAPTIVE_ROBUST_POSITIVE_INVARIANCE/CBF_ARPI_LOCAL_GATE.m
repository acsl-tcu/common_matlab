function [ok,margin,exactRows]=CBF_ARPI_LOCAL_GATE(M,b,block,bb,x,gs)
% Independent MATLAB verification of every row, via certified block upper
% bounds or explicit dot products. Bound on the margin, not exact margin.
ok=false;margin=-Inf;exactRows=0;limit=1-1e-7;
if numel(x)~=16||any(~isfinite(x)),return;end
ub=block.'*abs(x)+bb;pad=1e-12*(1+ub);ub=ub+pad;
if any(~isfinite(ub)),return;end
bad=find(ub>limit);bound=max([0;ub(ub<=limit)]);
for j=bad(:).'
 ix=(j-1)*gs+1:min(j*gs,size(M,1));v=abs(M(ix,:)*x)+b(ix)+pad(j);exactRows=exactRows+numel(ix);
 if any(~isfinite(v))||max(v)>limit,return;end
 bound=max(bound,max(v));
end
margin=1-bound;ok=true;
end
