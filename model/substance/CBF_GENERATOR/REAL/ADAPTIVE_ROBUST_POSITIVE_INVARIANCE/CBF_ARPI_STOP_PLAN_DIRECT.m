function [ok,n,e]=CBF_ARPI_STOP_PLAN_DIRECT(v,a,D)
%#codegen
% Direct three-phase braking proposal; exact impulse, not a safety certificate.
% Region/hold/geometry/jerk conditions must still be checked by caller.
n=zeros(4,1);e=zeros(3,4);ok=false;
H=D.H;J=.98*D.Jmax;A=D.Amax;s=norm(v);
if any(~isfinite([v;a]))||H<=0||J<=0||A<=0||s<1e-9,return;end
u=v/s;ap=u'*a;
b=min([A,D.AZ/max(abs(u(3)),1e-15),sqrt(J*s+.5*ap^2)]);
if b<1e-12||ap+b<0,return;end
r=max(1,ceil(norm(a+b*u)/(J*H)));f=max(1,ceil(b/(J*H)));
p=max(0,ceil((s/H+(r+1)*ap/2)/b-(r+f)/2));
scales=[1,1.03,1.08,1.15];
for k=1:4
 n1=ceil(r*scales(k));n3=ceil(f*scales(k));n2=p;
 if n1+n2+n3>4096,continue;end
 q=(v/H+(n1+1)*a/2)/((n1+n3)/2+n2);
 if norm(q)>A||abs(q(3))>D.AZ||norm(q+a)>J*H*n1||norm(q)>J*H*n3,continue;end
 n=[n1;n2;n3;0];e(:,1)=-q;e(:,2)=-q;ok=true;return;
end
end
