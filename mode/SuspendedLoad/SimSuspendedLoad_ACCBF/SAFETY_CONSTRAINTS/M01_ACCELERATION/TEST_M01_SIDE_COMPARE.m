function results=TEST_M01_SIDE_COMPARE()
% 独立比較。既存制御・幾何設定を変更しない。保存なし。
p0=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");p0.set("loadmass",.14);p0.set("cableL",2);p=p0.get();
c=SYSTEM_GEOMETRY_CONFIG();c.CableNumSpheres=1;
sensor=OBSTACLE_SENSOR_CONFIG();
s=SYSTEM_GEOMETRY_SPHERES([0;0;3],[0;0;1],c);
lam=(3-s.Center(:,3))/2;rad=s.Radius(:);
fprintf('Actual test geometry: lambda=%s radius=%s sensor=%g\n',mat2str(lam'),mat2str(rad'),sensor.Radius);
% 同一の真横接近条件で保護球配置だけを比較。物理間隙は常に現行3球。
% geometry: 0=現行, 1=論文比率, 2=機体のみ, 3=機体+索, 4=論文比率+吊荷
C={'A_current',0,0; 'B_paper_ratio',1,0; 'C_drone',2,0; 'D_drone_cable',3,0; 'E_paper_plus_load',4,0; 'F_current_offset',0,.1; 'G_paper_offset',1,.1};
results=struct([]);
for i=1:size(C,1)
 R=run(C{i,:});results=[results;R]; %#ok<AGROW>
 fprintf('%s status=%s t=%.3f gap=%.6g physicalGap=%.6g maxAccel=%.6g minTension=%.6g firstActive=%.3f arctanRowError=%.3g\n',R.Name,R.Status,R.t(end),min(R.gap,[],'omitnan'),min(R.physicalGap,[],'omitnan'),max(R.acc,[],'omitnan'),min(R.tension,[],'omitnan'),R.FirstActive,R.RowError);
end
figure('Name','STEP26 side geometry comparison');tiledlayout(2,2);
a=nexttile;hold(a,'on');grid(a,'on');title(a,'x-z');xlabel(a,'x');ylabel(a,'z');
b=nexttile;hold(b,'on');grid(b,'on');title(b,'Tension (N)');xlabel(b,'t');
d=nexttile;hold(d,'on');grid(d,'on');title(d,'Physical gap (m)');xlabel(d,'t');
e=nexttile;hold(e,'on');grid(e,'on');title(e,'Acceleration norm');xlabel(e,'t');
for i=1:numel(results),R=results(i);plot(a,R.pQ(:,1),R.pQ(:,3),'DisplayName',R.Name);plot(a,R.pL(:,1),R.pL(:,3),'--','HandleVisibility','off');plot(b,R.t,R.tension,'DisplayName',R.Name);plot(d,R.t,R.physicalGap,'DisplayName',R.Name);plot(e,R.t,R.acc,'DisplayName',R.Name);end
legend(a);legend(b);legend(d);legend(e);
for i=1:numel(results),R=results(i);figure('Name',R.Name);tiledlayout(3,2);nexttile;plot3(R.pQ(:,1),R.pQ(:,2),R.pQ(:,3),R.pL(:,1),R.pL(:,2),R.pL(:,3),R.ref(:,1),R.ref(:,2),R.ref(:,3),'--');hold on;[xx,yy,zz]=sphere(24);surf(xx+R.obstacle(1),yy+R.obstacle(2),zz+R.obstacle(3),'FaceAlpha',.2,'EdgeColor','none');axis equal;grid on;title('Q / L / reference');nexttile;plot(R.t,[R.u0,R.u]);title('nominal xyz / applied xyz');nexttile;plot(R.t,[R.normalV,R.tangentV]);title('normal / tangent velocity');nexttile;plot(R.t,[R.normalA,R.tangentA]);title('normal / tangent acceleration');nexttile;plot(R.t,R.authority);title('CBF row norms (geometry order)');nexttile;plot(R.t,R.psi);title('psi (geometry order)');end
 function R=run(name,geometry,offset)
  exponential=false;withTension=false;layout=3;refmode=0;H=.025;
  pp=p;L=pp(21);l=lam;r=rad;g=[0;0;-pp(9)];gamma=2;v=.2; Tmin=.01;
  x=[0;0;3;0;0;v;0;0;-1;zeros(3,1)];O=[-.3,0,15];rr=1;duration=110; start=[0;0;3]; direction=[0;0;1]; distance=17;
  if layout==1 || layout==2, direction=[0;1;0]; O=[-.3,5,2]; distance=10;duration=70;end
  if layout==2,O=[-1.2,5,2];end
  if layout==3,direction=[1;0;0];O=[2.5,0,1];distance=5;duration=40;end
  O(2)=offset;
  switch geometry
   case 1,l=[.25;.75];r=[.25;.25];
   case 2,l=lam(1);r=rad(1);
   case 3,l=lam(1:end-1);r=rad(1:end-1);
   case 4,l=[.25;.75;1];r=[.25;.25;rad(end)];
  end
  fprintf('%s lambda=%s radius=%s obstacle=%s\n',name,mat2str(l'),mat2str(r'),mat2str(O));
  x(4:6)=v*direction;
  N=ceil(duration/H)+1;P=nan(N,3);PL=P;U=P;U0=P;T=nan(N,1);G=T;PG=T;TN=T;AC=T;E=T;K=T;REF=P;VR=P;Q=P;DQ=P;VN=P;VT=P;AN=P;AT=P;PS=nan(N,numel(l));AUTH=PS;RES=PS;VN=PS;VT=PS;AN=PS;AT=PS;firstPsi=NaN;first=NaN;err=0;minPsi=inf;status='timeout';
  for k=1:N
   t=(k-1)*H;T(k)=t;P(k,:)=x(1:3)';PL(k,:)=(x(1:3)+L*x(7:9))';[G(k),PG(k)]=gaps(x);
   
   if G(k)<=0,status='sphere_overlap';break;end
   ref=start+direction*min(v*t,distance);vr=direction*v*(v*t<distance);done=direction'*(x(1:3)-start)>=distance-.1 && direction'*(x(1:3)+L*x(7:9)-start)>=direction'*(O'-start)+rr+max(rad);
   if done,status='route_end';break;end
   ep=ref-x(1:3);if refmode==1,ep=zeros(3,1);elseif refmode==2,ep=direction*(direction'*ep);end
   u0=.8*ep+1.3*(vr-x(4:6));U0(k,:)=u0';REF(k,:)=ref';VR(k,:)=vr';Q(k,:)=x(7:9)';DQ(k,:)=x(10:12)';
   for jj=1:numel(l),d=x(1:3)+l(jj)*L*x(7:9)-O';vv=x(4:6)+l(jj)*L*x(10:12);nn=d/norm(d);VN(k,jj)=nn'*vv;VT(k,jj)=norm(vv-nn*(nn'*vv));PS(k,jj)=d'*vv+gamma*(d'*d-(r(jj)+rr)^2)/2;end
   if exponential && any(PS(k,:)<0) && isnan(firstPsi),firstPsi=t;fprintf('%s first negative psi t=%.6f values=%s\n',name,t,mat2str(PS(k,:),8));end
   ids=find(sum((O-x(1:3)').^2,2)<=(sensor.Radius+rr).^2);
   [A,b]=rows(x,ids);kap=NaN;if ~isempty(A),AUTH(k,:)=vecnorm(A,2,2)';end
   if geometry==0 && ~exponential && ~isempty(ids)
    obs=struct('Center',O(ids,:),'Radius',rr(ids));[aa,bb]=SAFETY_AFFINE_SECOND_ORDER(1,x,pp,c,obs,gamma);err=max([err;abs(A(:)-aa(:));abs(b-bb)]);
   end
   if withTension,q=x(7:9);dq=x(10:12);A=[A;-q'];b=[b;Tmin/pp(20)-q'*g-L*(dq'*dq)];end
   [u,ok,reason]=project3(A,b,u0);
   if ~ok,status=reason;E(k)=min(A*u0-b);fprintf('  %s failed rows [A b nominalResidual]:\n',name);disp([A,b,A*u0-b]);fprintf('q=%s dq=%s rowNorm=%s\n',mat2str(x(7:9)',16),mat2str(x(10:12)',16),mat2str(vecnorm(A,2,2)',16));break;end
   U(k,:)=u';if ~isempty(A),RES(k,:)=(A*u-b)';end;AC(k)=norm(u);K(k)=kap;if ~isempty(A),E(k)=min(A*u-b);end
   if isnan(first)&&norm(u-u0)>1e-8,first=t;end
   [~,y]=SYSTEM_MODEL(1,x,u,pp);q=x(7:9);dq=x(10:12);Pq=eye(3)-q*q';for jj=1:numel(l),d=x(1:3)+l(jj)*L*q-O';nn=d/norm(d);aa=(eye(3)-l(jj)*Pq)*u+l(jj)*(Pq*g-L*(dq'*dq)*q);AN(k,jj)=nn'*aa;AT(k,jj)=norm(aa-nn*(nn'*aa));end;TN(k)=y.Tension;if TN(k)<=0,status='nonpositive_tension';break;end
   dt=H/5;
   for j=1:5
    f=@(z) SYSTEM_MODEL(1,z,u,pp);a=f(x);bb=f(x+dt*a/2);cc=f(x+dt*bb/2);dd=f(x+dt*cc);x=x+dt*(a+2*bb+2*cc+dd)/6;q=x(7:9);q=q/norm(q);x(7:9)=q;x(10:12)=x(10:12)-q*(q'*x(10:12));
    [gg,pg]=gaps(x);G(k)=min(G(k),gg);PG(k)=min(PG(k),pg);[~,y]=SYSTEM_MODEL(1,x,u,pp);TN(k)=min(TN(k),y.Tension);
    if gg<=0,status='sphere_overlap_substep';break;end
    
    if TN(k)<=0,status='nonpositive_tension_substep';break;end
   end
   if ~strcmp(status,'timeout'),break;end
  end
  R=struct('Name',name,'Status',status,'t',T(1:k),'pQ',P(1:k,:),'pL',PL(1:k,:),'gap',G(1:k),'physicalGap',PG(1:k),'acc',AC(1:k),'tension',TN(1:k),'residual',E(1:k),'u0',U0(1:k,:),'u',U(1:k,:),'kappa',K(1:k),'FirstActive',first,'RowError',err,'MinPsi',minPsi,'FirstPsi',firstPsi,'ref',REF(1:k,:),'vr',VR(1:k,:),'q',Q(1:k,:),'dq',DQ(1:k,:),'normalV',VN(1:k,:),'tangentV',VT(1:k,:),'normalA',AN(1:k,:),'tangentA',AT(1:k,:),'psi',PS(1:k,:),'authority',AUTH(1:k,:),'rowResidual',RES(1:k,:),'obstacle',O);
  fprintf('  physical overlap observed=%d (diagnostic only)\n',any(PG(1:k)<=0));
  function [A,b]=rows(z,ids)
   q=z(7:9);dq=z(10:12);Pq=eye(3)-q*q';A=zeros(numel(l)*numel(ids),3);b=zeros(size(A,1),1);n=0;
   for ii=ids(:)',for jj=1:numel(l),n=n+1;d=z(1:3)+l(jj)*L*q-O(ii,:)';vel=z(4:6)+l(jj)*L*dq;h=(d'*d-(r(jj)+rr(ii))^2)/2;dh=d'*vel;if exponential,minPsi=min(minPsi,dh+gamma*h);end;B=eye(3)-l(jj)*Pq;dr=l(jj)*(Pq*g-L*(dq'*dq)*q);if exponential
    A(n,:)=d'*B;b(n)=-(vel'*vel+d'*dr)-2*gamma*dh-gamma^2*h;
   else
    w=h/(1+dh^2);A(n,:)=w*d'*B;b(n)=-w*(vel'*vel+d'*dr)-(atan(dh)+pi/2)*(dh+gamma*h);
   end;end,end
  end
  function [a,b]=gaps(z)
   a=inf;b=inf;ss=SYSTEM_GEOMETRY_SPHERES(z(1:3),z(1:3)+L*z(7:9),c);
   for ii=1:numel(rr),a=min([a;vecnorm(z(1:3)'+l*L*z(7:9)'-O(ii,:),2,2)-r-rr(ii)]);b=min([b;vecnorm(ss.Center-O(ii,:),2,2)-ss.Radius(:)-rr(ii)]);end
  end
 end
end

function [u,ok,reason]=project3(A,b,u0)
% 独立3次元QP検証。最大3行の活性集合を列挙。
u=[];ok=false;reason='independent_qp_failed';best=inf;if isempty(b),u=u0;ok=true;return;end; A0=A;b0=b;scale=vecnorm(A,2,2);
tol=1e-12;
if any(scale<=tol & b>1e-10),reason='near_zero_authority';return;end
keep=scale>tol;A=A(keep,:)./scale(keep);b=b(keep)./scale(keep);n=size(A,1);
if all(A*u0>=b-1e-9)&&all(A0*u0>=b0-1e-8),u=u0;ok=true;return;end
for k=1:min(3,n)
 I=nchoosek(1:n,k);
 for j=1:size(I,1)
  M=A(I(j,:),:);if rank(M)<k,continue;end
  d=lsqminnorm(M,b(I(j,:))-M*u0);v=u0+d;
  if all(isfinite(v))&&all(A*v>=b-1e-9)&&all(A0*v>=b0-1e-8)&&norm(d)^2<best
   best=norm(d)^2;u=v;ok=true;
  end
 end
end
end
