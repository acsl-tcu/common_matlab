function [an,nn,ee]=CBF_ARPI_STOP_SHIFT(v,a,n,e,D)
%#codegen
% Shift exactly one acceleration hold of the committed backup schedule.
nn=n;ee=e;
for i=1:4
 if n(i)>0
  an=a+(e(:,i)-a)/n(i);nn(i)=n(i)-1;
  if nn(i)==0,an=e(:,i);end
  return;
 end
end
l=.22;l2=(1-(1-D.H*l)^2)/D.H;w=(a+l2*v)/(l2-l);
an=-l*(1-D.H*l)*w-l2*(1-D.H*l2)*(v-w);
end
