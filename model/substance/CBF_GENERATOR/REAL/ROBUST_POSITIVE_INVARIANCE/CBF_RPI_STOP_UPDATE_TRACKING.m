function [ok,pn,vn,an,nn,ee,margin,replaced,need]=CBF_RPI_STOP_UPDATE_TRACKING(p,v,a,n,e,des,N,b,D)
%#codegen
% Retain the feasible suffix, then prefer new fully checked schedules.
% New schedule search is not assumed convex and cannot bypass the witness.
H=D.H;pn=p+H*v+.5*H^2*a;vn=v+H*a;
[aw,nn,ee]=CBF_RPI_STOP_SHIFT(v,a,n,e,D);an=aw;
[margin,need]=evaluate(pn,vn,aw,nn,ee,a,N,b,D);
ok=isfinite(margin)&&margin>=0;replaced=false;
if ~ok,return;end
% Small strict margin for newly generated schedules. No relaxation of witness.
d=des-a;des=a+d*min(1,max(0,D.Jmax*H-1e-9)/max(norm(d),1e-15));
steps=[1,.75,.5,.25,.125];
for j=1:5
 cand=aw+steps(j)*(des-aw);
 % Direct braking from current acceleration avoids neutralizing braking first.
 [good,nt,et]=CBF_RPI_STOP_PLAN_DIRECT(vn,cand,D);
 if good
  [m,r]=evaluate(pn,vn,cand,nt,et,a,N,b,D);
  if m>=1e-8,an=cand;nn=nt;ee=et;margin=m;need=r;replaced=true;return;end
 end
 % Retain the original constructive candidate as an additional proposal.
 [good,nt,et]=CBF_RPI_STOP_PLAN(vn,cand,D);
 if ~good,continue;end
 [m,r]=evaluate(pn,vn,cand,nt,et,a,N,b,D);
 if m>=1e-8,an=cand;nn=nt;ee=et;margin=m;need=r;replaced=true;return;end
end
end
function [m,need]=evaluate(p,v,an,n,e,a,N,b,D)
[m,V,need]=CBF_RPI_STOP_REGION(p,v,an,n,e,D);
m=min(m,D.Jmax*D.H-norm(an-a));
for i=1:size(N,1),m=min(m,min(N(i,:)*V-b(i)));end
end
