function band=CBF_ARPI_LOCAL_BAND(B,P)
if nargin<2,P=B.physical;end
P=P(:);
% Same width-W connected-core construction as research mass_band_certificate.
W=B.W;lo=zeros(numel(B.Q),1);hi=lo;pad=1e-7;
for j=1:numel(B.Q)
 q=B.Q{j};rad=W/2+q.rate*q.dt;
 assert(q.valid&&q.eps>rad+pad&&q.renewMargin>pad,'CBFARPI:LocalBand','Invalid observation core');
 lo(j)=q.interval(1)+rad+pad;hi(j)=q.interval(2)-rad-pad;
 % A certified cell that contains a known physical cap needs no padding
 % on that side. The full forecast remains inside the actual cell.
 if q.interval(1)<=P(1),lo(j)=-Inf;end
 if q.interval(2)>=P(2),hi(j)=Inf;end
end
assert(all(lo<=hi),'CBFARPI:LocalBand','Empty observation core');
cores=sortrows([lo,hi],1);edge=cores(1,2);
for j=2:size(cores,1),assert(cores(j,1)<=edge,'CBFARPI:LocalBand','Disconnected core');edge=max(edge,cores(j,2));end
band=[max(P(1),cores(1,1)-W/2);min(P(2),edge+W/2)];
assert(band(1)<=band(2),'CBFARPI:LocalBand','No overlap with physical domain.');
end
