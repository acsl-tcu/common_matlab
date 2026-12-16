function stats=CBF_RPI_GEOMETRY_AUDIT(D,R)
% Parameter-only envelope screen. Physical cover dimensions are explicit inputs.
assert(isequal([D.m;D.J;D.g;D.L;D.H;D.center;D.width],[R.m;R.J;R.g;R.L;R.H;R.center;R.width]),'CBFRPI:ModelMismatch','Geometry and RPI model parameters must match exactly.');
assert(isequal([D.H,D.Amax,D.AZ,D.Jmax],[.025,.5,.15,.1])&&isequal([R.H,R.Amax,R.AZ,R.Jmax],[.025,.5,.15,.1]),'CBFRPI:ReferenceContract','Reference dynamics must match the audited design.');
assert(isequal(D.lo,R.lo)&&isequal(D.hi,R.hi)&&isequal(D.lo,[0;-1;-1;-1])&&isequal(D.hi,[20;1;1;1]),'CBFRPI:InputContract','Physical input bounds differ from the audited design.');
assert(isequal(size(D.parts),[3 3])&&all(isfinite(D.parts(:)))&&all(D.parts(:,2)>0)&&all(D.parts(:,3)>=0)&&D.clear>=0);
assert(norm(D.parts(:,1)-[D.L;D.L/2;0],Inf)<=1e-12,'CBFRPI:GeometryOffsets','Geometry offsets do not match cable length.');
th0=atan2(R.Amax,R.g-R.AZ);
ep=norm(R.h(1:3));tc=th0+asin(norm(R.h(13:14)));tb=th0+2*asin(norm(R.h(7:9))/2);
dq=2*sin(D.theta_cable/2);
ground=max(D.ep+sqrt(D.parts(:,2)+D.parts(:,3))+D.clear-D.parts(:,1)*cos(D.theta_cable));
% The finite-stop STEP certifies the full directional swept region each hold.
% Static initialization checks only the hover observation minimum.
[~,~,sensor]=CBF_RPI_STOP_REGION([0;0;D.ground+1],zeros(3,1),zeros(3,1),zeros(4,1),zeros(3,4),D);
stats=[D.ep-ep,D.theta_body-tb,D.theta_cable-tc,D.ground-ground,D.sensor_radius-sensor];
assert(all(isfinite(stats))&&all(stats(1:3)>0)&&stats(4)>=-1e-12&&stats(5)>0,'CBFRPI:GeometryEnvelope','Geometry envelope or sensor margin is insufficient.');
end
