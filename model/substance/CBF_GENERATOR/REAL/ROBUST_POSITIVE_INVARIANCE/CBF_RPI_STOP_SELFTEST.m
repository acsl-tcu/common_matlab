function stats=CBF_RPI_STOP_SELFTEST(D)
% Pre-MEX deterministic algebra/geometry falsification; not interval proof.
old=rng;cleanup=onCleanup(@()rng(old));rng(381,'twister');
D.sensor_radius=5;p=[0;0;4];a=zeros(3,1);v=[0;1;0];
[ok,n,e]=CBF_RPI_STOP_PLAN(v,a,D);assert(ok,'Stop plan generation failed');
[m,~,req]=CBF_RPI_STOP_REGION(p,v,a,n,e,D);assert(m>0,'Nominal 5 m / 1 m/s screen failed');
count=0;minm=Inf;maxsupport=0;maxradius=0;
for i=1:400
 D.sensor_radius=5+2*mod(i,3);v=.6*(2*rand(3,1)-1);a=.08*(2*rand(3,1)-1);
 [ok,n,e]=CBF_RPI_STOP_PLAN(v,a,D);if ~ok,continue;end
 [m,V,r]=CBF_RPI_STOP_REGION(p,v,a,n,e,D);if m<1e-8,continue;end
 [an,nn,ee]=CBF_RPI_STOP_SHIFT(v,a,n,e,D);
 [m2,V2,r2]=CBF_RPI_STOP_REGION(p+D.H*v+.5*D.H^2*a,v+D.H*a,an,nn,ee,D);
 dirs=randn(3,20);dirs=dirs./sqrt(sum(dirs.^2,1));
 ds=max(max(dirs'*V2,[],2)-max(dirs'*V,[],2));
 assert(m2>=0&&r2<=r+1e-10&&ds<=1e-10,'Backup suffix screen failed');
 count=count+1;minm=min(minm,m2);maxradius=max(maxradius,r2-r);maxsupport=max(maxsupport,ds);
end
assert(count>0,'No feasible random selftest cases');stats=[req,count,minm,maxradius,maxsupport];
end
