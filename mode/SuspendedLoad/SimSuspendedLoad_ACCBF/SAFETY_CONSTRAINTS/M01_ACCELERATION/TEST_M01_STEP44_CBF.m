function results=TEST_M01_STEP44_CBF()
% 実HLC生成関数＋既存非線形plantの閉ループ試験。真状態を使用（EKF未接続）。保存なし。
c=SYSTEM_GEOMETRY_CONFIG();
sensor=OBSTACLE_SENSOR_CONFIG();
Ls=[2]; C={};
for Ltest=Ls
 for speed=[.5 1 1.5]
  for layout=0:4
   for delta=.05
    for method={'nominal','approach05','approach05j1','approach05direct'}
    C(end+1,:)={sprintf('L%g_v%g_layout%d_%s',Ltest,speed,layout,method{1}),delta,layout,Ltest,method{1},speed};
    end
   end
  end
 end
end
% STEP36の複数障害物失敗を再現する微小行の回帰試験。
[ut,okt]=project3([0 0 0;0 0 2.64e-13;1 0 0],[-.9358;-.9358;-4],zeros(3,1));
assert(okt && norm(ut)==0,'Nominal feasible regression failed');
[ut,okt]=project3([1 0 0;0 1 0;0 0 1],[1;2;3],zeros(3,1));
assert(okt && norm(ut-[1;2;3])<1e-5,'Projection regression failed');
results=struct([]);
for i=1:size(C,1)
 R=run(C{i,:});results=[results;R]; %#ok<AGROW>
 fprintf('%s status=%s t=%.3f gap=%.6g physicalGap=%.6g maxAccel=%.6g minTension=%.6g firstActive=%.3f arctanRowError=%.3g\n',R.Name,R.Status,R.t(end),min(R.gap,[],'omitnan'),min(R.physicalGap,[],'omitnan'),max(R.acc,[],'omitnan'),min(R.tension,[],'omitnan'),R.FirstActive,R.RowError);
end
% 結果はコマンドウィンドウに表示する。保存なし。
 function R=run(name,delta,layout,Ltest,method,speed)
  exponential=startsWith(method,'exp');withTension=false;refmode=0;H=.025;
  p0=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");p0.set("loadmass",.14);p0.set("cableL",Ltest);pp=p0.get();L=pp(21);
  start=[0;0;1+L];ss=SYSTEM_GEOMETRY_SPHERES(start,start-[0;0;L],c);l=(start(3)-ss.Center(:,3))/L;r=ss.Radius(:);
  if true, l(end)=1-delta/L;r(end)=c.LoadRadius+delta; if numel(l)==3, le=L-c.DroneRadius-c.LoadRadius-2*delta; l(2)=(c.DroneRadius+le/2)/L;r(2)=le/2;end;end
  % 物理間隙は元の機体・吊荷球と直線索を使用。
  rad=[c.DroneRadius;c.LoadRadius];
  g=[0;0;-pp(9)];gamma=2;v=speed;Tmin=.01;
  x=[start;0;0;v;0;0;-1;zeros(3,1)];O=[-.3,0,15];rr=1;duration=110; direction=[0;0;1]; distance=17;
  if layout==1 || layout==2, direction=[0;1;0]; O=[-.3,5,2]; distance=10;duration=70;end
  if layout==2,O=[-1.2,5,2];end
  if layout==3,direction=[1;0;0];O=[2.5,0,1];distance=5;duration=40;end
  % 障害物の相対高さを維持。上昇は機体基準、水平は索中点基準、真横は吊荷基準。
  if layout==0,O(3)=start(3)+12;elseif layout==1 || layout==2,O(3)=1+L/2;end
  if layout==4,direction=[0;1;0];O=[-.3,5,2;1.2,8,2;-.8,11,1];rr=ones(3,1);distance=15;duration=90;end
  fprintf('%s lambda=%s radius=%s obstacle=%s\n',name,mat2str(l'),mat2str(r'),mat2str(O));
  % 全速度で同じ配置を使い、接近速度条件を満たす遠方から開始。
  if layout==3,start=start-4*direction;distance=distance+4;end
  x(1:3)=start;x(4:6)=v*direction;
  agent=struct('parameter',p0,'plant',struct()); Khl=Controller_HL_Suspended_Load(H,agent);
  zfull=[start;zeros(3,1);v*direction;zeros(3,1);start+[0;0;-L];v*direction;0;0;-1;zeros(3,1)];
  % 水平飛行の初期yawを公称参照に一致させる（初期旋回を分離）。
  if norm(direction(1:2))>0,zfull(6)=atan2(direction(2),direction(1));end
  rawHLC=@TEST_SYSTEM_MODEL_RAW_HLC;
  N=ceil(duration/H)+1;P=nan(N,3);PL=P;U=P;U0=P;T=nan(N,1);G=T;PG=T;TN=T;AC=T;E=T;K=T;REF=P;VR=P;Q=P;DQ=P;VN=P;VT=P;AN=P;AT=P;PS=nan(N,numel(l));AUTH=nan(N,numel(l)*numel(rr));RES=AUTH;VN=PS;VT=PS;AN=PS;AT=PS;QT=nan(N,1);SL=nan(N,2);ANG=nan(N,2);EN=nan(N,1);APP=nan(N,1);VM=nan(N,1);prev=zeros(3,1);firstPsi=NaN;first=NaN;err=NaN;minPsi=inf;status='timeout';
  actualU=nan(N,3);actualL=actualU;rawLog=nan(N,4);appliedLog=rawLog;nomLog=rawLog;actualRes=nan(N,1);actualApproach=actualRes;trackError=actualRes;bridgeMs=actualRes;inverseError=actualRes;directionError=actualRes;
  for k=1:N
   t=(k-1)*H;T(k)=t;P(k,:)=x(1:3)';PL(k,:)=(x(1:3)+L*x(7:9))';[G(k),PG(k)]=gaps(x);
   
   if G(k)<=0,status='sphere_overlap';break;end
   if PG(k)<=0,status='physical_overlap';break;end
   ref=start+direction*min(v*t,distance);vr=direction*v*(v*t<distance);done=direction'*(x(1:3)-start)>=distance-.1 && direction'*(x(1:3)+L*x(7:9)-start)>=max(direction'*(O'-start)+rr'+max(rad));
   if done && norm(x(1:3)-(start+direction*distance))<=.5,status='route_end';break;end
   ep=ref-x(1:3);
   r0=zeros(28,1);r0(1:3)=ref+[0;0;-L];r0(5:7)=vr;
   if norm(direction(1:2))>0,r0(4)=atan2(direction(2),direction(1));end
   nominal=rawHLC(zfull,r0,pp,Khl);nomLog(k,:)=nominal';
   if any(~isfinite(nominal)),status='nominal_nonfinite';break;end
   [~,yn]=SYSTEM_MODEL(0,zfull,nominal,pp);u0=yn.aQ;U0(k,:)=u0';REF(k,:)=ref';VR(k,:)=vr';Q(k,:)=x(7:9)';DQ(k,:)=x(10:12)';
   for jj=1:numel(l),d=x(1:3)+l(jj)*L*x(7:9)-O(1,:)';vv=x(4:6)+l(jj)*L*x(10:12);nn=d/norm(d);VN(k,jj)=nn'*vv;VT(k,jj)=norm(vv-nn*(nn'*vv));PS(k,jj)=d'*vv+gamma*(d'*d-(r(jj)+rr(1))^2)/2;end
   if exponential && any(PS(k,:)<0) && isnan(firstPsi),firstPsi=t;fprintf('%s first negative psi t=%.6f values=%s\n',name,t,mat2str(PS(k,:),8));end
   ids=find(sum((O-x(1:3)').^2,2)<=(sensor.Radius+rr).^2);
   [A,b]=rows(x,ids);kap=gamma;if ~isempty(A),AUTH(k,1:size(A,1))=vecnorm(A,2,2)';end
   % 新配置の独立CBF行と共通関数を全条件で照合。
   if ~exponential && ~isempty(ids) && abs(delta-.05)<1e-12
    obs=struct('Center',O(ids,:),'Radius',rr(ids));[aa,bb]=SAFETY_AFFINE_SECOND_ORDER(1,x,pp,c,obs,gamma);err=max([err;abs(A(:)-aa(:));abs(b-bb)],[],'omitnan');
   end
   cfg=CONFIG_M01(); cfg.BodyAngle.Enable=true; cfg.CableAngle.Enable=true;
   cfg.BodyAngle.MaxDeg=30;cfg.CableAngle.MaxDeg=40;
   [B,vv]=angleRows(x,pp,cfg);
   cfg.BodyAngle.MaxDeg=60;cfg.CableAngle.MaxDeg=89;
   [Bh,vh]=angleRows(x,pp,cfg);
   Ao=A;bo=b;A=[Ao;Bh];b=[bo;-vh];timerQP=tic;
   kd=1;if startsWith(method,'approach05'),kd=.5;end
   [Av,bv,APP(k)]=approachRows(x,ids,kd);
   VM(k)=norm(x(4:6));
   if k==1 && startsWith(method,'approach')
    [~,~,initialMargin]=approachRows(x,1:size(O,1),kd);
    fprintf('  initial approach margin=%.9g\n',initialMargin);
    if initialMargin < -1e-9,status='initial_outside_approach_set';break;end
   end
   if startsWith(method,'approach'),A=[A;Av];b=[b;bv];end
   if strcmp(method,'nominal'),u=u0;ok=true;reason='ok';sl=[0;0];
   elseif strcmp(method,'hard30')
    A=[A;B];b=[b;-vv];[u,ok,reason]=project3(A,b,u0);sl=[0;0];
   else
    [u,sl,ok,reason]=softQP(A,b,B,-vv,u0,prev,x(7:9),x(10:12),g,L,H,method);
   end
   SL(k,:)=sl';
   QT(k)=toc(timerQP)*1000;
   if ~ok,status=reason;fprintf('  failed hard rows [A b nominalResidual]:\n');disp([A,b,A*u0-b]);break;end
   if strcmp(reason,'hard_feasible_fallback'),fprintf('  hard-feasible fallback t=%.3f\n',t);end
   prev=u;
   U(k,:)=u';if ~isempty(A),if ~isempty(ids),RES(k,1:size(Ao,1))=(Ao*u-bo)';end;end;AC(k)=norm(u);K(k)=kap; if AC(k)>50 && ~strcmp(method,'nominal'),status='excessive_accel_diagnostic';break;end;if ~isempty(A),E(k)=min(A*u-b);end
   if isnan(first)&&norm(u-u0)>1e-8,first=t;end
   % STEP16の既存参照逆変換を使用。公称参照そのものは変更しない。
   tb=tic;
   if strcmp(method,'approach05direct')
    [raw,I]=directForce(u,zfull,pp,nominal);rt=[];
   elseif norm(u-u0)<=1e-8,rt=r0;I=struct('Success',true,'Residual',0,'Message','nominal');
   else,[rt,I]=SAFETY_TRACK_FORCE_REF(1,u,r0,zfull,pp,pp,Khl,rawHLC);end
   inverseError(k)=I.Residual;
   if ~I.Success,status='tracking_conversion_failed';fprintf('  bridge: %s\n',I.Message);break;end
   if ~strcmp(method,'approach05direct'),raw=rawHLC(zfull,rt,pp,Khl);end;bridgeMs(k)=toc(tb)*1000;
   if any(~isfinite(raw)),status='corrected_nonfinite';break;end
   applied=min([20;1;1;1],max([0;-1;-1;-1],raw));rawLog(k,:)=raw';appliedLog(k,:)=applied';
   [~,y]=SYSTEM_MODEL(0,zfull,applied,pp);actualU(k,:)=y.aQ';actualL(k,:)=y.aL';trackError(k)=norm(y.aQ-u);
   [~,yd]=SYSTEM_MODEL(1,x,u,pp);directionError(k)=acosd(max(-1,min(1,(y.F'*yd.F)/(max(eps,norm(y.F)*norm(yd.F))))));
   actualRes(k)=min([inf;Ao*y.aQ-bo]);actualApproach(k)=min([inf;Av*y.aQ-bv]);
   q=x(7:9);dq=x(10:12);EN(k)=.5*pp(20)*L^2*(dq'*dq)+pp(20)*pp(9)*L*(1+q(3));
   TN(k)=y.Tension;ANG(k,:)=[acosd(max(-1,min(1,cos(zfull(4))*cos(zfull(5))))),acosd(max(-1,min(1,-q(3))))];
   if TN(k)<=0,status='nonpositive_tension';break;end
   if any(ANG(k,:)>[60 89]+1e-6),status='hard_angle_observed';break;end
   dt=H/5;
   for j=1:5
    f=@(zz) with_load_model_euler_for_HL(zz,applied,pp(:).');
    a=f(zfull);bb=f(zfull+dt*a/2);cc=f(zfull+dt*bb/2);dd=f(zfull+dt*cc);zfull=zfull+dt*(a+2*bb+2*cc+dd)/6;
    if any(~isfinite(zfull)),status='plant_nonfinite';break;end
    q=zfull(19:21);q=q/norm(q);zfull(19:21)=q;w=zfull(22:24);zfull(22:24)=w-q*(q'*w);
    dq=cross(zfull(22:24),q);zfull(13:15)=zfull(1:3)+L*q;zfull(16:18)=zfull(7:9)+L*dq;
    x=[zfull(1:3);zfull(7:9);q;dq];
    [gg,pg]=gaps(x);G(k)=min(G(k),gg);PG(k)=min(PG(k),pg);[~,y]=SYSTEM_MODEL(0,zfull,applied,pp);TN(k)=min(TN(k),y.Tension);
    ANG(k,:)=max(ANG(k,:),[acosd(max(-1,min(1,cos(zfull(4))*cos(zfull(5))))),acosd(max(-1,min(1,-q(3))))]);
    if gg<=0,status='sphere_overlap_substep';break;end
    if pg<=0,status='physical_overlap_substep';break;end
    if TN(k)<=0,status='nonpositive_tension_substep';break;end
    if any(ANG(k,:)>[60 89]+1e-6),status='hard_angle_observed_substep';break;end
   end
   if ~strcmp(status,'timeout'),break;end
  end
  R=struct('Name',name,'Length',L,'Speed',speed,'Method',method,'Delta',delta,'Layout',layout,'Status',status,'t',T(1:k),'pQ',P(1:k,:),'pL',PL(1:k,:),'gap',G(1:k),'physicalGap',PG(1:k),'acc',AC(1:k),'tension',TN(1:k),'residual',E(1:k),'u0',U0(1:k,:),'u',U(1:k,:),'kappa',K(1:k),'FirstActive',first,'RowError',err,'MinPsi',minPsi,'FirstPsi',firstPsi,'ref',REF(1:k,:),'vr',VR(1:k,:),'q',Q(1:k,:),'dq',DQ(1:k,:),'normalV',VN(1:k,:),'tangentV',VT(1:k,:),'normalA',AN(1:k,:),'tangentA',AT(1:k,:),'psi',PS(1:k,:),'authority',AUTH(1:k,:),'rowResidual',RES(1:k,:),'obstacle',O,'QPms',QT(1:k),'Slack',SL(1:k,:),'Angles',ANG(1:k,:),'Energy',EN(1:k),'ApproachMargin',APP(1:k),'VehicleSpeed',VM(1:k));
  fprintf('  final position=%s target=%s final velocity=%s\n',mat2str(x(1:3)',6),mat2str((start+direction*distance)',6),mat2str(x(4:6)',6));
  R.ActualAcceleration=actualU(1:k,:);R.ActualLoadAcceleration=actualL(1:k,:);R.RawInput=rawLog(1:k,:);R.AppliedInput=appliedLog(1:k,:);R.NominalInput=nomLog(1:k,:);R.ActualResidual=actualRes(1:k);R.ActualApproachResidual=actualApproach(1:k);R.TrackingError=trackError(1:k);R.BridgeMs=bridgeMs(1:k);R.InverseError=inverseError(1:k);R.DirectionError=directionError(1:k);
  aj=vecnorm(diff(actualU(1:k,:),1,1)/H,2,2);aj=aj(isfinite(aj));R.ActualJerk=aj;
  fprintf('  actual accel max=%.6g load accel max=%.6g tracking error max=%.6g direction error max=%.6g deg\n',max(vecnorm(actualU(1:k,:),2,2),[],'omitnan'),max(vecnorm(actualL(1:k,:),2,2),[],'omitnan'),max(trackError(1:k),[],'omitnan'),max(directionError(1:k),[],'omitnan'));
  fprintf('  actual obstacle residual min=%.6g approach residual min=%.6g negative cycles=[%d %d]\n',min(actualRes(1:k),[],'omitnan'),min(actualApproach(1:k),[],'omitnan'),sum(actualRes(1:k)<-1e-7),sum(actualApproach(1:k)<-1e-7));
  fprintf('  nominal raw abs max=%s\n',mat2str(max(abs(nomLog(1:k,:)),[],1,'omitnan')));
  fprintf('  saturation cycles=%s raw abs max=%s inverse error max=%.6g\n',mat2str(sum(abs(rawLog(1:k,:)-appliedLog(1:k,:))>1e-8,1)),mat2str(max(abs(rawLog(1:k,:)),[],1,'omitnan')),max(inverseError(1:k),[],'omitnan'));
  fprintf('  QP+bridge median=%.6g max=%.6g ms\n',median(QT(1:k)+bridgeMs(1:k),'omitnan'),max(QT(1:k)+bridgeMs(1:k),[],'omitnan'));
  if ~isempty(aj),fprintf('  actual jerk max=%.6g rms=%.6g\n',max(aj),sqrt(mean(aj.^2)));end
  last=k;if strcmp(status,'excessive_accel_diagnostic'),last=k-1;end
  du=diff(U(1:last,:),1,1)/H; jerk=vecnorm(du,2,2); jerk=jerk(isfinite(jerk));
  R.Jerk=jerk;R.MaxJerk=NaN;R.RmsJerk=NaN;
  if ~isempty(jerk),R.MaxJerk=max(jerk);R.RmsJerk=sqrt(mean(jerk.^2));end
  fprintf('  max jerk=%.6g rms jerk=%.6g m/s^3\n',R.MaxJerk,R.RmsJerk);
  fprintf('  min approach margin=%.6g max vehicle speed=%.6g m/s\n',min(APP(1:k),[],'omitnan'),max(VM(1:k),[],'omitnan'));
  fprintf('  max angles=%s max slack=%s max energy=%.6g\n',mat2str(max(ANG(1:k,:),[],1,'omitnan')),mat2str(max(SL(1:k,:),[],1,'omitnan')),max(EN(1:k),[],'omitnan'));
  fprintf('  QP time median=%.6g max=%.6g ms\n',median(QT(1:k),'omitnan'),max(QT(1:k),[],'omitnan'));
  fprintf('  gamma max=%.6g adjusted cycles=%d / %d\n',max(K(1:k),[],'omitnan'),sum(K(1:k)>2+1e-6),sum(isfinite(K(1:k))));
  fprintf('  physical overlap observed=%d (diagnostic only)\n',any(PG(1:k)<=0));
  function [row_A,row_b]=rows(z,ids)
   row_q=z(7:9);row_dq=z(10:12);row_Pq=eye(3)-row_q*row_q';row_A=zeros(numel(l)*numel(ids),3);row_b=zeros(size(row_A,1),1);row_n=0;
   for row_ii=ids(:)',for row_jj=1:numel(l),row_n=row_n+1;row_d=z(1:3)+l(row_jj)*L*row_q-O(row_ii,:)';row_vel=z(4:6)+l(row_jj)*L*row_dq;row_h=(row_d'*row_d-(r(row_jj)+rr(row_ii))^2)/2;row_dh=row_d'*row_vel;if exponential,minPsi=min(minPsi,row_dh+gamma*row_h);end;row_B=eye(3)-l(row_jj)*row_Pq;row_dr=l(row_jj)*(row_Pq*g-L*(row_dq'*row_dq)*row_q);if exponential
    row_A(row_n,:)=row_d'*row_B;row_b(row_n)=-(row_vel'*row_vel+row_d'*row_dr)-2*gamma*row_dh-gamma^2*row_h;
   else
    row_w=row_h/(1+row_dh^2);row_A(row_n,:)=row_w*row_d'*row_B;row_b(row_n)=-row_w*(row_vel'*row_vel+row_d'*row_dr)-(atan(row_dh)+pi/2)*(row_dh+gamma*row_h);
   end;end,end
  end
  function [av,bv,margin]=approachRows(z,det,kd)
   % 距離余裕 d、接近速度条件 psi=dot(d)+kd*d。
   % dot(psi)+2*psi>=0。既存障害物CBFは残す。
   aq=z(7:9);adq=z(10:12);ap=eye(3)-aq*aq';
   av=zeros(numel(det)*numel(l),3);bv=zeros(size(av,1),1);margin=inf;idx=0;
   for ai=det(:)',for aj=1:numel(l)
    idx=idx+1;dr=z(1:3)+l(aj)*L*aq-O(ai,:)';rho=norm(dr);nn=dr/rho;
    vel=z(4:6)+l(aj)*L*adq;dist=rho-r(aj)-rr(ai);dv=nn'*vel;
    psi=dv+kd*dist;margin=min(margin,psi);
    mat=eye(3)-l(aj)*ap;bias=l(aj)*(ap*g-L*(adq'*adq)*aq);
    av(idx,:)=nn'*mat;
    bv(idx)=-(vel'*vel-dv^2)/rho-nn'*bias-(kd+2)*dv-2*kd*dist;
   end,end
  end
  function [gap_a,gap_b]=gaps(z)
   gap_a=inf;gap_b=inf;gap_pQ=z(1:3);gap_q=z(7:9);gap_pL=gap_pQ+L*gap_q;
   for gap_ii=1:numel(rr),gap_a=min([gap_a;vecnorm(z(1:3)'+l*L*z(7:9)'-O(gap_ii,:),2,2)-r-rr(gap_ii)]);gap_tau=max(0,min(L,gap_q'*(O(gap_ii,:)'-gap_pQ)));gap_b=min([gap_b;norm(gap_pQ-O(gap_ii,:)')-rad(1)-rr(gap_ii);norm(gap_pL-O(gap_ii,:)')-rad(2)-rr(gap_ii);norm(gap_pQ+gap_tau*gap_q-O(gap_ii,:)')-rr(gap_ii)]);end
  end
 end
end

function [u,ok,reason]=project3(A,b,u0)
% 公称入力が可行なら厳密な最適解。微小行を過剰に拡大しない。
u=u0;ok=false;reason='joint_qp_failed';tol=1e-7;
if any(~isfinite([A(:);b(:);u0(:)])),reason='invalid_qp_data';return;end
if all(A*u0>=b-tol),ok=true;return;end
sc=max([vecnorm(A,2,2),abs(b-A*u0),ones(size(b))],[],2);
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
[d,~,ef]=quadprog(eye(3),zeros(3,1),-A./sc,(A*u0-b)./sc,[],[],[],[],[],opts);
if ~isempty(d),u=u0+d;end
ok=ef>0 && ~isempty(d) && all(A*u>=b-tol);
if ~ok
 % 3次元の独立な活性制約を列挙し、元の全制約で確認する。
 best=inf; An=A./sc; bn=(b-A*u0)./sc;
 for n=1:min(3,size(A,1))
  J=nchoosek(1:size(A,1),n);
  for j=1:size(J,1)
   M=An(J(j,:),:); [Q,R]=qr(M',0);
   if rcond(R)<1e-12,continue;end
   d=Q*(R'\bn(J(j,:))); candidate=u0+d;
   if all(A*candidate>=b-tol) && norm(d)<best,best=norm(d);u=candidate;ok=true;end
  end
 end
end
if ok,reason='ok';end
end

function [B,v]=angleRows(x,p,cfg)
v=SAFETY_ANGLE_ROWS(1,x,zeros(3,1),zeros(28,1),p,[],cfg);B=zeros(numel(v),3);
for j=1:3,e=zeros(3,1);e(j)=1;B(:,j)=SAFETY_ANGLE_ROWS(1,x,e,zeros(28,1),p,[],cfg)-v;end
end

function [u,sl,ok,reason]=softQP(A,b,B,d,u0,prev,q,dq,g,L,H,method)
% 正定値の変数変換。使用しない補助変数は生成しない。
S=[ones(8,1),zeros(8,1);0,1];
we=5*any(strcmp(method,{'energy','combined'}));
ws=0;if endsWith(method,'j01'),ws=.1;elseif endsWith(method,'j1'),ws=1;end
P=eye(3)-q*q';
W=(1+ws)*eye(3); f=ws*(u0-prev);
if strcmp(method,'angular')
 % 次周期索角速度の一次近似を評価（制約や予測器の追加なし）。
 D=-H*P/L; a=dq+H*(-(dq'*dq)*q+P*(g-u0)/L);
 W=W+100*(D'*D); f=f+100*D'*a;
elseif strcmp(method,'loadacc') || startsWith(method,'approach')
 D=q*q'; a=D*u0+P*g-L*(dq'*dq)*q;
 W=W+D'*D; f=f+D'*a;
end
M=[A,zeros(size(A,1),2);B,S];rhs=[b-A*u0;d-B*u0];
W=blkdiag(W,100*eye(2));f=[f;0;0];
if we>0
 M=[M,zeros(size(M,1),1);dq',0,0,1];rhs=[rhs;-dq'*u0];
 W=blkdiag(W,we);f=[f;0];
end
n=size(W,1); lb=[-inf(3,1);zeros(n-3,1)];
% 白色化してヘッセ行列を単位行列にする。
R=chol(W); M2=M/R; f2=R'\f;
% 非負制約も行に変換するため変数変換後も等価。
N=[M2;[zeros(n-3,3),eye(n-3)]/R]; r=[rhs;zeros(n-3,1)];
sc=max([vecnorm(N,2,2),abs(r),ones(size(r))],[],2);
u=u0;sl=[NaN;NaN];ok=false;reason='joint_qp_failed';tol=1e-7;
if norm(f)==0 && all(rhs<=tol),sl=[0;0];ok=true;reason='ok';return;end
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-9);
[y,~,ef]=quadprog(eye(n),f2,-N./sc,-r./sc,[],[],[],[],[],opts);
if ef>0 && ~isempty(y) && all(isfinite(y))
 z=R\y;u=u0+z(1:3);sl=max(0,[max(d(1:8)-B(1:8,:)*u);d(9)-B(9,:)*u]);
 ok=all(A*u>=b-tol)&&all(N*y>=r-tol);
end
if ok,reason='ok';return;end
% 数値失敗時のみハード制約を満たす入力を再計算する。
[u,ok]=project3(A,b,u0);
if ok
 sl=max(0,[max(d(1:8)-B(1:8,:)*u);d(9)-B(9,:)*u]);
 reason='hard_feasible_fallback';
else,reason='joint_qp_failed';end
end

function [raw,I]=directForce(u,z,p,nominal)
% 診断専用。STEP16と同じ方向追従則を逆変換なしで適用。
q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];
[~,y]=SYSTEM_MODEL(1,x,u,p);F=y.F;f=norm(F);
I=struct('Success',isfinite(f)&&f>eps,'Residual',0,'Message','direct diagnostic');raw=nan(4,1);
if ~I.Success,return;end
[dz,~]=SYSTEM_MODEL(0,z,nominal,p);[b,db]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);
a=z(4);t=z(5);s=z(6);
R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
w=z(10:12);e=[0;0;1];J=diag(p(6:8));
acc=(eye(3)-b*b')*(4*(F/f-b)-4*db)-b*(db'*db);
wd=cross(e,R'*acc-cross(w,cross(w,e)));wd(3)=dz(12);
raw=[f;J*wd+cross(w,J*w)];I.Success=all(isfinite(raw));
end
