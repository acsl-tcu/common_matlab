function [I,status]=CBF_ARPI_ADAPTIVE_MASS_WINDOW(prior,physical,rate,H,m,g,dv,ev,Blo,Bhi)
% Set-membership interval for ENDPOINT mass. Bounds are integrated over each
% completed hold. Requires deterministic error and mass rate contracts.
% No EKF covariance claim; contradiction status is not certification.
prior=prior(:);physical=physical(:);Blo=Blo(:);Bhi=Bhi(:);N=numel(Blo);I=physical;status=-2;
if numel(prior)~=2||numel(physical)~=2||N<1||numel(Bhi)~=N||any(~isfinite([prior;physical;rate;H;m;g;dv;ev;Blo;Bhi]))||rate<0||H<=0||m<=0||g<=0||ev<0||any(Blo<0)||any(Bhi<Blo)||physical(1)<0||physical(2)<physical(1)||prior(1)<physical(1)||prior(2)>physical(2)||prior(1)>prior(2),return;end
age=H*(N:-1:1)';dt=N*H;L=max(physical(1),prior(1)-rate*dt);U=min(physical(2),prior(2)+rate*dt);I=[L;U];
yl=dv+g*dt-ev;yu=dv+g*dt+ev;tol=1e-12*(1+abs(yl)+abs(yu)+sum(Bhi)/m);
if lower(U,physical,m,rate,age,Blo)>yu+tol||upper(L,physical,m,rate,age,Bhi)<yl-tol,status=-1;return;end
lo=L;hi=U;
if lower(L,physical,m,rate,age,Blo)>yu+tol
 for j=1:48,mid=(lo+hi)/2;if lower(mid,physical,m,rate,age,Blo)>yu+tol,lo=mid;else,hi=mid;end,end
 L=lo;
end
lo=L;hi=U;
if upper(U,physical,m,rate,age,Bhi)<yl-tol
 for j=1:48,mid=(lo+hi)/2;if upper(mid,physical,m,rate,age,Bhi)<yl-tol,hi=mid;else,lo=mid;end,end
 U=hi;
end
if L>U,status=-1;return;end
I=[L;U];status=1;
end
function y=lower(x,p,m,r,a,B),y=sum(B./(m+min(p(2),x+r*a)));end
function y=upper(x,p,m,r,a,B),y=sum(B./(m+max(p(1),x-r*a)));end
