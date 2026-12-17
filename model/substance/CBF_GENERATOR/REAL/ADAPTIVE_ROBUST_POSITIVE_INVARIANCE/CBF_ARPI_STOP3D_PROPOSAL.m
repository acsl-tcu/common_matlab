function [accepted,proposal]=CBF_ARPI_STOP3D_PROPOSAL(p,v,a,n,e,des,N,b,D)
% Native proposal, checked independently using the production MATLAB gate.
% Uses the original MATLAB full region gate as a separate check.
% Caller must retain the independently certified suffix on rejection.
accepted=false;proposal=[];
p=p(:);v=v(:);a=a(:);n=n(:);des=des(:);b=b(:);
if size(N,2)~=3||size(N,1)~=numel(b)||mod(numel(b),3)~=0,return;end
params=[D.H;D.Jmax;D.Amax;D.AZ;D.L;D.ep;D.theta_cable;D.clear;D.sensor_radius;D.ground];
horizon=double(intmax('int32'));if isfield(D,'remainingTicks'),horizon=min(horizon,D.remainingTicks);end
if horizon<0||~isfinite(horizon)||horizon~=floor(horizon),return;end
tm=tic;[status,y,nn,ee,diag]=CBF_ARPI_STOP3D_MEX(p,v,a,n,e,des,N,b,params,D.parts,horizon);mexMs=1000*toc(tm);
if status~=1||any(~isfinite([y;nn;ee(:);diag]))||any(nn<0)||any(nn~=floor(nn))||sum(nn)>min(4096,horizon),return;end
pn=p+D.H*v+.5*D.H^2*a;vn=v+D.H*a;an=y(7:9);
% Use original current-hold update, not a floating-point-native substitution.
if norm(y(1:3)-pn,inf)>1e-12||norm(y(4:6)-vn,inf)>1e-12,return;end
ta=tic;[m,V,need]=CBF_ARPI_STOP_REGION(pn,vn,an,nn,ee,D);
pm=min(N*V-b,[],2);margin=min([m;D.Jmax*D.H-norm(an-a);pm]);
% Do not import the Python -1e-10 acceptance tolerance into MATLAB flight.
[aw,nw,ew]=CBF_ARPI_STOP_SHIFT(v,a,n,e,D);
replaced=~(isequal(nn,nw)&&isequal(ee,ew)&&norm(an-aw,inf)<=1e-14);
if ~isfinite(margin)||margin<1e-8*double(replaced)||~isfinite(need)||any(~isfinite(V(:)))||any(~isfinite(pm)),return;end
independentMs=1000*toc(ta);
accepted=true;proposal=struct('p',pn,'v',vn,'a',an,'n',nn,'e',ee,'margin',margin,'need',need,'planeMargins',pm,'nativeDiag',diag,'mexMs',mexMs,'independentMs',independentMs,'regionV',V,'regionMargin',m,'replaced',replaced,'obstacleLimited',logical(y(12)));
end
