function results=TEST_M01_ASCENT(speeds,gammas)
% 独立閉ループ比較。mainGUI/Sim/HLCを起動しない。結果保存なし。
% 既存パス設定済みのMATLABで実行。Optimization Toolboxが必要。
if nargin<1||isempty(speeds),speeds=.2;end
if nargin<2||isempty(gammas),gammas=[1 2];end

assert(all(isfinite(speeds)&speeds>0)&&all(isfinite(gammas)&gammas>0));
parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");
parameter.set("loadmass",0.14);parameter.set("cableL",2);p=parameter.get();
c=SYSTEM_GEOMETRY_CONFIG();c.CableNumSpheres=1; % 今回の実測ログの保護球3個に合わせる
sensor=OBSTACLE_SENSOR_CONFIG();o=struct('Center',[-.3 0 15],'Radius',1);layout='single ascent sphere';
H=.025; sub=5; kp=.8; kd=1.3; % 論文の公称機体PDゲインを比較用に採用
fprintf('layout=%s L=%g mL=%g spheres=%d sensor=%g H=%g\n',layout,p(21),p(20),c.CableNumSpheres+2,sensor.Radius,H);
results=struct([]);
for v=speeds(:)'
 for gamma=gammas(:)'
  for mode=1:2
   R=run_case(mode,v,gamma);results=[results;R]; %#ok<AGROW>
   fprintf('%s v=%g gamma=%g status=%s t=%.3f z=%.3f minGap=%.6g maxAccel=%.6g active=%d minResidual=%.6g minTension=%.6g\n',R.Model,v,gamma,R.Status,R.t(end),R.pQ(end,3),min(R.gap),max(R.acc),R.Active,min(R.residual),min(R.tension));
  end
  a=results(end-1);b=results(end);n=min(numel(a.t),numel(b.t));
  fprintf('paired max position error=%.6g m, acceleration norm difference=%.6g\n',max(vecnorm(a.pQ(1:n,:)-b.pQ(1:n,:),2,2)),max(abs(a.acc(1:n)-b.acc(1:n))));
 end
end
figure('Name','M01 independent closed loop');tiledlayout(2,2);
ax=nexttile;hold(ax,'on');grid(ax,'on');axis(ax,'equal');xlabel(ax,'x');ylabel(ax,'y');zlabel(ax,'z');view(ax,3);title(ax,'UAV and load');
for j=1:numel(o.Radius),[X,Y,Z]=sphere(12);surf(ax,o.Center(j,1)+o.Radius(j)*X,o.Center(j,2)+o.Radius(j)*Y,o.Center(j,3)+o.Radius(j)*Z,'FaceAlpha',.08,'EdgeColor','none','HandleVisibility','off');end
ag=nexttile;hold(ag,'on');grid(ag,'on');title(ag,'Minimum sphere gap [m]');xlabel(ag,'t [s]');yline(ag,0,'k:','HandleVisibility','off');
aa=nexttile;hold(aa,'on');grid(aa,'on');title(aa,'Requested acceleration norm [m/s^2]');xlabel(aa,'t [s]');
ar=nexttile;hold(ar,'on');grid(ar,'on');title(ar,'QP residual');xlabel(ar,'t [s]');yline(ar,0,'k:','HandleVisibility','off');
for j=1:numel(results)
 R=results(j);label=sprintf('%s v=%g g=%g',R.Model,R.Speed,R.Gamma);
 l=plot3(ax,R.pQ(:,1),R.pQ(:,2),R.pQ(:,3),'DisplayName',label);plot3(ax,R.pL(:,1),R.pL(:,2),R.pL(:,3),'--','Color',l.Color,'HandleVisibility','off');
 plot(ag,R.t,R.gap,'DisplayName',label);plot(aa,R.t,R.acc,'DisplayName',label);plot(ar,R.t,R.residual,'DisplayName',label);
end
legend(ax,'Location','best');
figure('Name','Ascent input comparison');tiledlayout(numel(results),1);
for j=1:numel(results)
 R=results(j);nexttile;plot(R.t,[R.u0(:,1),R.u(:,1),R.u0(:,3),R.u(:,3)]);grid on;legend('nom x','CBF x','nom z','CBF z');title(sprintf('%s gamma=%g',R.Model,R.Gamma));
end
 function R=run_case(mode,v,gamma)
  % 等速進入から開始。離陸・EKF・姿勢・軌道修正は含めない。
  z=[0;0;3;0;0;v;0;0;-1;0;0;0];
  if mode==1, state=z;name='M01';else,state=[z(1:6);zeros(4,1)];name='PaperEq6';end
  N=ceil((20/v+10)/H)+1;T=nan(N,1);P=nan(N,3);PL=P;G=T;U=T;E=T;TN=T;UN=nan(N,3);UC=UN;active=0;status='timeout';
  for k=1:N
   t=(k-1)*H;x=to_vector(state,mode);[~,y]=SYSTEM_MODEL(1,x,zeros(3,1),p);
   T(k)=t;P(k,:)=y.pQ';PL(k,:)=y.pL';G(k)=gap(x);U(k)=0;E(k)=NaN;TN(k)=NaN;
   if G(k)<=0,status='sphere_overlap';break;end
   if x(3)<=0||y.pL(3)<=0,status='ground_center_crossing';break;end
   if x(3)>=19.9,status='route_end';break;end
   ref=[0;0;min(3+v*t,20)];vr=[0;0;v*(3+v*t<20)];u0=kp*(ref-x(1:3))+kd*(vr-x(4:6));
   UN(k,:)=u0';
   ids=sum((o.Center-x(1:3)').^2,2)<=(sensor.Radius+o.Radius(:)).^2;
   if any(ids)
    obs=struct('Center',o.Center(ids,:),'Radius',o.Radius(ids));
    [A,b]=SAFETY_AFFINE_SECOND_ORDER(1,x,p,c,obs,gamma);
    [u,Q]=SAFETY_QP(A,b,u0,ones(3,1));
    if ~Q.Accepted,status=Q.Status;E(k)=min(A*u0-b);U(k)=NaN;break;end
    E(k)=min(A*u-b);active=active+(norm(u-u0)>1e-8);
   else,u=u0;end
   UC(k,:)=u';U(k)=norm(u);[~,yy]=SYSTEM_MODEL(1,x,u,p);TN(k)=yy.Tension;
   if TN(k)<=0,status='nonpositive_tension';break;end
   % ZOH、RK4。サブステップの球間隙は数値検査であり連続時間証明ではない。
   dt=H/sub;
   for j=1:sub
    f1=rhs(state,u,mode);f2=rhs(state+dt*f1/2,u,mode);f3=rhs(state+dt*f2/2,u,mode);f4=rhs(state+dt*f3,u,mode);
    state=state+dt*(f1+2*f2+2*f3+f4)/6;
    if any(~isfinite(state)),status='nonfinite';break;end
    if mode==1,q=state(7:9);q=q/norm(q);state(7:9)=q;state(10:12)=state(10:12)-q*(q'*state(10:12));
    elseif any(abs(state(7:8))>=pi/2-1e-6),status='paper_angle_chart_exit';break;end
    xx=to_vector(state,mode);G(k)=min(G(k),gap(xx));[~,yy]=SYSTEM_MODEL(1,xx,u,p);TN(k)=min(TN(k),yy.Tension);
    if G(k)<=0,status='sphere_overlap_substep';break;end
    if TN(k)<=0,status='nonpositive_tension_substep';break;end
    if xx(3)<=0||yy.pL(3)<=0,status='ground_center_crossing';break;end
   end
   if ~strcmp(status,'timeout'),break;end
  end
  R=struct('Model',name,'Speed',v,'Gamma',gamma,'Status',status,'Active',active,'t',T(1:k),'pQ',P(1:k,:),'pL',PL(1:k,:),'gap',G(1:k),'acc',U(1:k),'residual',E(1:k),'tension',TN(1:k),'u0',UN(1:k,:),'u',UC(1:k,:));
 end
 function d=rhs(s,u,mode)
  if mode==1,d=SYSTEM_MODEL(1,s,u,p);return;end
  ax=s(7);ay=s(8);vx=s(9);vy=s(10);sx=sin(ax);cx=cos(ax);sy=sin(ay);cy=cos(ay);a=[u(1:2);-u(3)];L=p(21);g=p(9);
  ddx=(sx*sy*a(1)-cx*a(2)+sx*cy*a(3)-g*sx*cy)/L-vy^2*sx*cx;
  ddy=(-cy*a(1)+sy*a(3)-g*sy)/(L*cx)+2*vx*vy*tan(ax);
  d=[s(4:6);u;vx;vy;ddx;ddy];
 end
 function x=to_vector(s,mode)
  if mode==1,x=s;return;end
  ax=s(7);ay=s(8);sx=sin(ax);cx=cos(ax);sy=sin(ay);cy=cos(ay);S=diag([1 1 -1]);
  n=[cx*sy;sx;cx*cy];J=[-sx*sy,cx*cy;cx,0;-sx*cy,-cx*sy];x=[s(1:6);S*n;S*J*s(9:10)];
 end
 function d=gap(x)
  s=SYSTEM_GEOMETRY_SPHERES(x(1:3),x(1:3)+p(21)*x(7:9),c);
  [J,I]=ndgrid(1:numel(s.Radius),1:numel(o.Radius));J=J(:);I=I(:);
  d=min([inf;vecnorm(s.Center(J,:)-o.Center(I,:),2,2)-reshape(s.Radius(J),[],1)-reshape(o.Radius(I),[],1)]);
 end
end
