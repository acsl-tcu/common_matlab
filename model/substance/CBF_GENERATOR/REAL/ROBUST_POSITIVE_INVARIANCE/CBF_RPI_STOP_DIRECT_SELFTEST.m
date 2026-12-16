function stats=CBF_RPI_STOP_DIRECT_SELFTEST(D)
% Independent finite-impulse and suffix falsification screen before MEX.
old=rng;cleanup=onCleanup(@()rng(old));rng(542,'twister');
p=[0;0;4];count=0;valid=0;minMargin=Inf;maxResidual=0;maxSupport=0;
for i=1:400
 D.sensor_radius=5+2*mod(i,3);v=.6*(2*rand(3,1)-1);a=.08*(2*rand(3,1)-1);
 [ok,n,e]=CBF_RPI_STOP_PLAN_DIRECT(v,a,D);if ~ok,continue;end
 count=count+1;vf=v;af=a;
 for ph=1:4
  if n(ph)==0,continue;end
  d=(e(:,ph)-af)/n(ph);
  vf=vf+D.H*(n(ph)*af+n(ph)*(n(ph)-1)*d/2);af=e(:,ph);
 end
 res=norm(vf)+norm(af);assert(res<1e-10,'Direct stop impulse mismatch');maxResidual=max(maxResidual,res);
 [m,V,r]=CBF_RPI_STOP_REGION(p,v,a,n,e,D);if m<1e-8,continue;end
 [an,nn,ee]=CBF_RPI_STOP_SHIFT(v,a,n,e,D);
 [m2,V2,r2]=CBF_RPI_STOP_REGION(p+D.H*v+.5*D.H^2*a,v+D.H*a,an,nn,ee,D);
 dirs=randn(3,20);dirs=dirs./sqrt(sum(dirs.^2,1));
 ds=max(max(dirs'*V2,[],2)-max(dirs'*V,[],2));
 assert(m2>=0&&r2<=r+1e-10&&ds<=1e-10,'Direct plan suffix screen failed');
 valid=valid+1;minMargin=min(minMargin,m2);maxSupport=max(maxSupport,ds);
end
assert(count>0&&valid>0,'No direct plan cases');stats=[count,valid,minMargin,maxResidual,maxSupport];
end
