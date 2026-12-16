function [margin,V,need,stats]=CBF_RPI_STOP_REGION(p,v,a,n,e,D)
%#codegen
% Convex hull of sampled cubic position and middle hold control points.
% All 25 ms parabolic hold segments are included. At phase shifts both
% cubic curves restrict to suffix intervals (de Casteljau property).
% Fixed-size 4 phases * 8 + 5 tail points, no time-grid rollout.
V=repmat(p,1,37);margin=-Inf;need=Inf;stats=-inf(6,1);
if any(~isfinite([p;v;a;n;e(:)]))||any(n<0)||any(n~=floor(n))||sum(n)>4096,return;end
H=D.H;bound=zeros(4,1);p0=p;
for i=1:4
 q=n(i);if q==0,continue;end
 a1=e(:,i);d=(a1-a)/q;
 [p1,v1,P,M,B]=phase(p,v,a,d,q,H);
 V(:,8*(i-1)+(1:4))=P;V(:,8*(i-1)+(5:8))=M;
 bound=max(bound,[B;norm(d)/H]);p=p1;v=v1;a=a1;
end
% Residual tail includes any numerical terminal residual; no silent reset.
lam=.22;rr=1-H*lam;lam2=(1-rr^2)/H;C1=(1-H*lam/2)/lam;C2=(1-H*lam2/2)/lam2;
w=(a+lam2*v)/(lam2-lam);z=v-w;pi=p+C1*w+C2*z;
V(:,33:37)=[pi,pi-C1*w/2,p,pi-(C1-H/2)*w/2,p+H*v/2];
bound=max(bound,[max(norm(w)/2,norm(v));max(lam*norm(w)/2,norm(a));max(lam*abs(w(3))/2,abs(a(3)));max(lam^2*norm(w)/2,norm(lam^2*w+lam2^2*z))]);
% Unused phase columns must not expand the shifted suffix hull. Replace
% placeholders by current start (which belongs to the current hull).
for i=1:4
 if n(i)==0,V(:,8*(i-1)+(1:8))=repmat(p0,1,8);end
end
% Translation-invariant, rotation-invariant in horizontal plane, monotone
% under set inclusion. This avoids adding vertical offsets to horizontal reach.
xy2=0;for i=1:37,xy2=max(xy2,max(sum((V(1:2,:)-V(1:2,i)).^2,1)));end
zspan=max(V(3,:))-min(V(3,:));dq=2*sin(D.theta_cable/2);si=D.parts(:,1);
required=sqrt(xy2+(zspan+abs(si-D.L)).^2)+2*D.ep+(D.L+si)*dq+sqrt(D.parts(:,2)+D.parts(:,3))+D.clear;
% A newly selected next plan is also covered by the CURRENT sensor sphere.
% H*1.8 bounds the current reference displacement; include conservative
% acceleration term, plus engineering reserve (not interval arithmetic).
need=max(required)+H*1.8+.5*H^2*D.Amax+1e-6;
stats=[1.8-bound(1);D.Amax-bound(2);D.AZ-bound(3);D.Jmax-bound(4);D.sensor_radius-need;min(V(3,:))-D.ground];
margin=min(stats);
end
function [p1,v1,P,M,B]=phase(p,v,a,d,n,H)
% p(k)=p+H*k*v+H^2*(k^2*a/2+k*(k-1)*(2*k-1)*d/12)
c0=p;c1=H*v+H^2*d/12;c2=H^2*(a/2-d/4);c3=H^2*d/6;
b0=v;b1=H*(a-d/2);b2=H*d/2;
p1=poly(c0,c1,c2,c3,n);v1=b0+n*b1+n^2*b2;
P=controls(c0,c1,c2,c3,n);
M=controls(c0+H*b0/2,c1+H*b1/2,c2+H*b2/2,c3,n-1);
B=[max(sqrt(sum([b0,b0+n*b1/2,v1].^2,1)));max(norm(a),norm(a+n*d));max(abs(a(3)),abs(a(3)+n*d(3)))];
end
function y=poly(c0,c1,c2,c3,k),y=c0+k*(c1+k*(c2+k*c3));end
function P=controls(c0,c1,c2,c3,n)
pn=poly(c0,c1,c2,c3,n);dn=c1+2*n*c2+3*n^2*c3;
P=[c0,c0+n*c1/3,pn-n*dn/3,pn];
end
