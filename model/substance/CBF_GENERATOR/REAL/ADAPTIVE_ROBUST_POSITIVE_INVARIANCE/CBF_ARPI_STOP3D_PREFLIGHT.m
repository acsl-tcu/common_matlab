function CBF_ARPI_STOP3D_PREFLIGHT()
% Synthetic tests only: no future scene, not a flight certificate.
D=struct('H',.025,'Jmax',.1125,'Amax',.24375,'AZ',.05625,'L',2,'ep',.202,'theta_cable',.08311268367444874,'clear',.05,'sensor_radius',5,'ground',.8,'remainingTicks',4096);
D.parts=[2,.09,0;1,.015225,1.015^2-.015225;0,.25,0];
p=[0;0;2];v=zeros(3,1);a=v;[ok,n,e]=CBF_ARPI_STOP_PLAN(v,a,D);assert(ok);
W=eye(3);lam=[1;2;3];q=CBF_ARPI_STOP3D_MEX([2;0;0],W,lam);assert(norm(q-[1;0;0])<1e-12,'CBFARPI:NormalSmoke','Native normal orientation mismatch.');
for k=1:16
 th=k*.618033988749895;des=.002*[cos(th);sin(th);0];
 N=[repmat([1,0,0],3,1);repmat([0,-1,0],3,1)];b=-ones(6,1);
 [good,P]=CBF_ARPI_STOP3D_PROPOSAL(p,v,a,n,e,des,N,b,D);
 assert(good&&numel(P.planeMargins)==6&&all(P.planeMargins>=0),'CBFARPI:Stop3DSmoke','Native proposal failed independent all-plane test.');
end
% Check the new performance-only intent hull against the original functions.
params=[D.H;D.Jmax;D.Amax;D.AZ;D.L;D.ep;D.theta_cable;D.clear;D.sensor_radius;D.ground];
for k=1:32
 th=k*.618033988749895;vi=.03*k*[cos(th);sin(th);.02*sin(2*th)];ai=.04*[sin(th);cos(th);.1];
 [okI,ni,ei]=CBF_ARPI_STOP_PLAN_DIRECT(vi,ai,D);if ~okI,[okI,ni,ei]=CBF_ARPI_STOP_PLAN(vi,ai,D);end
 Vi=CBF_ARPI_STOP3D_MEX(p,vi,ai,params,D.parts);
 if okI,[~,Vr]=CBF_ARPI_STOP_REGION(p,vi,ai,ni,ei,D);assert(isequal(size(Vi),[3,37])&&max(abs(Vi(:)-Vr(:)))<1e-9,'CBFARPI:IntentSmoke','Native intent hull differs from MATLAB.');else,assert(isempty(Vi),'CBFARPI:IntentSmoke','Unexpected intent plan.');end
end
% Deliberate second-cover violation must never be accepted.
b(4:6)=1;[good,~]=CBF_ARPI_STOP3D_PROPOSAL(p,v,a,n,e,des,N,b,D);assert(~good,'CBFARPI:Stop3DSmoke','Second cover ignored.');
fprintf('[ARPI Stop3D] 16 native proposal / original full geometry comparisons passed.\n');
end
