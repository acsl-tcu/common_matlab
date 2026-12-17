function [S,ok]=CBF_ARPI_FLIGHT_INIT(B,I,p,v,a)
S=[];ok=false;I=I(:);p=p(:);v=v(:);a=a(:);if any(~isfinite([I;p;v;a]))||numel(p)~=3||numel(v)~=3||numel(a)~=3,return;end
n=CBF_ARPI_FLIGHT_HORIZON(B,I);cellId=CBF_ARPI_FLIGHT_CELL(B,I);if isempty(cellId)||n<1,return;end
[good,nn,ee]=CBF_ARPI_STOP_PLAN(v,a,B.D);if ~good||sum(nn)>=n,return;end
[margin,~]=CBF_ARPI_STOP_REGION(p,v,a,nn,ee,B.D);if margin<0,return;end
S=struct('p',p,'v',v,'a',a,'planN',nn,'planEnd',ee,'lastJ',zeros(3,1),'regionCache',[],'tick',0,'certified',false,'ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'N',zeros(0,3),'b',zeros(0,1),'sensorCenter',zeros(3,1),'I',I,'age',0,'cell',cellId,'expiry',n,'v0',NaN,'Blo',zeros(0,1),'Bhi',zeros(0,1));ok=true;
end
