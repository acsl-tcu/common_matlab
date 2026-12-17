function [ok,n,e]=CBF_ARPI_STOP_PLAN(v,a,D)
%#codegen
% Finite, piecewise arithmetic acceleration schedule. Exact arithmetic:
% a(k+1)=a(k)+(endpoint-a(k))/remaining. Tail is independently checked.
n=zeros(4,1);e=zeros(3,4);ok=false;
H=D.H;J=.98*D.Jmax;A=D.Amax;
if any(~isfinite([v;a]))||H<=0||J<=0||A<=0||D.AZ<=0,return;end
if norm(v)>1.8||norm(a)>A||abs(a(3))>D.AZ,return;end
n(1)=ceil(norm(a)/(J*H));
w=v;
if n(1)>0,w=v+H*(n(1)+1)*a/2;end
s=norm(w);
if s<=1e-13,ok=true;return;end
d=w/s;
A=min(A,D.AZ/max(abs(d(3)),1e-15));
% Find a discrete triangular/trapezoidal profile with impulse H*peak*(N-r).
% The bounded integer search is offline-size arithmetic, not integration.
maxN=4096;nr=ceil(A/(J*H));
N=max(2,ceil(2*sqrt(s/(J*H^2))));
if N>maxN,return;end
cap=@(k)H*min(J*H*min(floor(k/2),nr),A)*(k-min(floor(k/2),nr));
if cap(maxN)<s,return;end
lo=2;hi=maxN;
while lo<hi
 mid=floor((lo+hi)/2);if cap(mid)>=s,hi=mid;else,lo=mid+1;end
end
N=lo;
r=min(floor(N/2),nr);pk=s/(H*(N-r));
n(2:4)=[r;N-2*r;r];e(:,2)=-pk*d;e(:,3)=e(:,2);
ok=all(n>=0)&&sum(n)<=maxN;
end
