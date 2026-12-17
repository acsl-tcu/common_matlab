function [ok,pn,vn,an,nn,ee,margin,replaced,need,obstacleLimited,planeMargins,searchDiag,region]=CBF_ARPI_STOP_UPDATE_TRACKING(p,v,a,n,e,des,N,b,D)
% Native proposal with independent full MATLAB gate; old constructive suffix retained.
% Retain the feasible suffix, then prefer new fully checked schedules.
% New schedule search is not assumed convex and cannot bypass the witness.
searchDiag=struct('nativeUsed',false,'nativeRejected',false,'nativeWallMs',0,'kernelMs',NaN,'candidates',NaN,'projections',NaN,'independentMs',NaN,'mexMs',NaN);region=[];
if isfield(D,'nativeStop3D')&&D.nativeStop3D
 t=tic;[accepted,P]=CBF_ARPI_STOP3D_PROPOSAL(p,v,a,n,e,des,N,b,D);searchDiag.nativeWallMs=1000*toc(t);
 if accepted
  ok=true;pn=P.p;vn=P.v;an=P.a;nn=P.n;ee=P.e;margin=P.margin;replaced=P.replaced;need=P.need;obstacleLimited=P.obstacleLimited;planeMargins=P.planeMargins;
  searchDiag.nativeUsed=true;searchDiag.kernelMs=P.nativeDiag(16);searchDiag.candidates=P.nativeDiag(17);searchDiag.projections=P.nativeDiag(18);searchDiag.independentMs=P.independentMs;searchDiag.mexMs=P.mexMs;region=struct('V',P.regionV,'margin',P.regionMargin,'need',P.need);return;
 end
 searchDiag.nativeRejected=true;
end
H=D.H;pn=p+H*v+.5*H^2*a;vn=v+H*a;
[aw,nn,ee]=CBF_ARPI_STOP_SHIFT(v,a,n,e,D);an=aw;
[margin,need,~,planeMargins,region]=evaluate(pn,vn,aw,nn,ee,a,N,b,D);
ok=isfinite(margin)&&margin>=0;replaced=false;obstacleLimited=false;
if ~ok,return;end
% Small strict margin for newly generated schedules. No relaxation of witness.
d=des-a;des=a+d*min(1,max(0,D.Jmax*H-1e-9)/max(norm(d),1e-15));
steps=[1,.75,.5,.25,.125];
for j=1:5
 cand=aw+steps(j)*(des-aw);
 % Direct braking from current acceleration avoids neutralizing braking first.
 [good,nt,et]=CBF_ARPI_STOP_PLAN_DIRECT(vn,cand,D);
 if good
  [m,r,blocked,pm,rc]=evaluate(pn,vn,cand,nt,et,a,N,b,D);
  obstacleLimited=obstacleLimited||blocked;
  if m>=1e-8,an=cand;nn=nt;ee=et;margin=m;need=r;planeMargins=pm;region=rc;replaced=true;obstacleLimited=obstacleLimited&&j>1;return;end
 end
 % Retain the original constructive candidate as an additional proposal.
 [good,nt,et]=CBF_ARPI_STOP_PLAN(vn,cand,D);
 if ~good,continue;end
 [m,r,blocked,pm,rc]=evaluate(pn,vn,cand,nt,et,a,N,b,D);
  obstacleLimited=obstacleLimited||blocked;
 if m>=1e-8,an=cand;nn=nt;ee=et;margin=m;need=r;planeMargins=pm;region=rc;replaced=true;obstacleLimited=obstacleLimited&&j>1;return;end
end
end
function [m,need,blocked,planeMargins,region]=evaluate(p,v,an,n,e,a,N,b,D)
[m,V,need]=CBF_ARPI_STOP_REGION(p,v,an,n,e,D);region=struct('V',V,'margin',m,'need',need);blocked=false;planeMargins=min(N*V-b,[],2);
if isfield(D,'remainingTicks')&&sum(n)>D.remainingTicks,m=-Inf;return;end
m=min(m,D.Jmax*D.H-norm(an-a));
geo=min([Inf;planeMargins]);
% Classify only when the non-obstacle conditions permit the proposal.
blocked=m>=1e-8&&geo<1e-8;
m=min(m,geo);
end
