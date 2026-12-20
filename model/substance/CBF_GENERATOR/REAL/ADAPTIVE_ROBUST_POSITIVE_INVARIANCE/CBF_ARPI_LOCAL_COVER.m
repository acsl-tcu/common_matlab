function ok=CBF_ARPI_LOCAL_COVER(B,L,U,w,n)
% Every possible next observation interval J subset [L,U], width<=w.
% Extend J to a maximal interval of width w. Check the continuous union
% of admissible centres, not a sampled or predicted next measurement.
ok=false;pad=1e-9;
if ~all(isfinite([L,U,w,n]))||L>U||w<0||w>U-L+1e-12||w>B.W+1e-12||n<0||n~=floor(n)||L<B.physical(1)||U>B.physical(2)||L<B.band(1)||U>B.band(2),return;end
h=max(max(cellfun(@(q)q.dt,B.Q)),max(1,n)*B.H);r=B.rate;
a=L+w/2;b=max(a,U-w/2);
if B.physical(1)<B.band(1),a0=B.band(1)+w/2+r*h+pad;else,a0=-Inf;end
if B.physical(2)>B.band(2),b0=B.band(2)-w/2-r*h-pad;else,b0=Inf;end
rs=zeros(0,2);
for j=1:numel(B.Q)
 q=B.Q{j};rad=w/2+r*q.dt;
 if ~q.valid||min(q.eps-rad,q.renewMargin)<=pad,continue;end
 lo=a0;hi=b0;
 if B.physical(1)<q.interval(1),lo=max(lo,q.interval(1)+rad+pad);end
 if B.physical(2)>q.interval(2),hi=min(hi,q.interval(2)-rad-pad);end
 if lo<=hi,rs(end+1,:)=[lo,hi];end %#ok<AGROW>
end
rs=sortrows(rs,1);edge=a;
for j=1:size(rs,1)
 if rs(j,2)<edge,continue;end
 if rs(j,1)>edge,return;end
 edge=max(edge,rs(j,2));if edge>=b,ok=true;return;end
end
end
