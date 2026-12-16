function CBF_RPI_FAST_SMOKE(data,F1,F2,F4)
% Generator-time smoke and exact saved closed-loop release proposals.
% Synthetic checks do not simulate or certify the physical plant.
D=data.geometry(5);R=data.designs(5);iv=D.center+[-1;1]*D.width/2;
for rad=[5 10]
 D.sensor_radius=rad;CBF_RPI_GEOMETRY_AUDIT(D,R);
 p=[0;0;max(2,D.ground+1)];v=[0;1;0];if rad==10,v(2)=1.7;end
 a=zeros(3,1);x=[1;0;0;0;a;p;v;0;0;-1;a];
 S=CBF_RPI_BEGIN(p,v,a,D);Y=zeros(28,1);Y(1:3)=p;Y(5:7)=v;
 u0=[(D.m+D.center)*D.g;0;0;0];
 % Actual observation adapter also receives the current sensor centre.
 % Empty world, then synthetic static obstacle well to the side of the path.
 O=struct('ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'sensorCenter',p+[0;0;D.L]);
 for obs=0:1
  if obs==1,O.ids=1;O.c=p+[4;0;D.L];O.Q=reshape(.04*eye(3),3,3,1);end
  for mode=[1 4]
   args={S,x,u0,u0,Y,Y,O,D,R,iv,mode,D.center,F1,F2,F4,3};
   [u,n,r]=CBF_RPI_STEP(args{:});[um,nm,rm]=CBF_RPI_STEP_mex(args{:});
   assert(r.ok&&rm.ok&&same(u,n,r,um,nm,rm)&&r.sensorNeed<=rad,'CBFRPI:FastSmoke','Moving-state smoke radius %g, mode %g, obstacle %d.',rad,mode,obs);
  end
 end
end
% Exact released data, not new fixture assumptions. Both accepted and rejected nominal trials.
here=fileparts(mfilename('fullpath'));q=load(fullfile(here,'DESIGN_DATA','CBF_RPI_FAST_REPLAY_DATA.mat'));
assert(numel(q.trials)==240,'CBFRPI:ReplayCount','Expected 240 saved nominal release trials.');
for k=1:numel(q.trials)
 t=q.trials{k};D=data.geometry(t.designIndex);R=data.designs(t.designIndex);
 if ismember(t.scenario,[1 3 4 6]),D.sensor_radius=5;else,D.sensor_radius=10;end
 args={t.S,t.xh,t.raw,t.previous,t.Ybase,t.Yissued,t.O,D,R,t.interval,t.mode,t.mass,q.F,q.F2,q.F4,t.policy};
 [u,n,r]=CBF_RPI_STEP(args{:});[um,nm,rm]=CBF_RPI_STEP_mex(args{:});
 assert(same(u,n,r,um,nm,rm)&&same(u,n,r,t.u,t.pending,t.report),'CBFRPI:FastReplay','Saved trial %d, scenario %d, arm %d.',k,t.scenario,t.arm);
end
fprintf('[CBF RPI] 240 saved fast-flight release proposals matched.\n');
end
function ok=same(u,a,t,v,b,s)
% Same tolerances as the measured standalone parity check.
ok=t.ok==s.ok&&t.status==s.status&&t.direct==s.direct&&t.entry==s.entry&&t.guideRow==s.guideRow&&t.projectionSelected==s.projectionSelected&&t.inputMode==s.inputMode&&t.rawStatus==s.rawStatus;
if ~t.ok||~s.ok,ok=ok&&isequaln(u,v);return;end
ok=ok&&max(abs(u-v))<1e-5&&max(abs([a.p-b.p;a.v-b.v;a.a-b.a]))<1e-5&&isequal(a.ids,b.ids)&&isequal(size(a.N),size(b.N))&&max([0;abs(a.N(:)-b.N(:));abs(a.b(:)-b.b(:))])<1e-7&&scalar(t.margin,s.margin)&&abs(t.margin-s.margin)<1e-7&&scalar(t.cost,s.cost)&&scalar(t.slack,s.slack)&&a.certified==b.certified&&a.tick==b.tick&&isequal(a.planN,b.planN)&&max(abs(a.planEnd(:)-b.planEnd(:)))<1e-7&&max(abs(a.sensorCenter-b.sensorCenter))<1e-10&&t.planReplaced==s.planReplaced&&scalar(t.sensorNeed,s.sensorNeed);
end
function ok=scalar(a,b)
if isfinite(a)&&isfinite(b),ok=abs(a-b)<=1e-7*(1+abs(a));else,ok=isequaln(a,b);end
end
