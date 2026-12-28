function results=TEST_M01_CBF_TENSION()
% 独立比較。既存制御・幾何設定を変更しない。保存なし。
p0=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");p0.set("loadmass",.14);p0.set("cableL",2);p=p0.get();
c=SYSTEM_GEOMETRY_CONFIG();c.CableNumSpheres=1;
sensor=OBSTACLE_SENSOR_CONFIG();
s=SYSTEM_GEOMETRY_SPHERES([0;0;3],[0;0;1],c);
lam=(3-s.Center(:,3))/2;rad=s.Radius(:);
fprintf('Actual test geometry: lambda=%s radius=%s sensor=%g\n',mat2str(lam'),mat2str(rad'),sensor.Radius);
% 全条件で現在の保護球、25 ms、独立QPを使用する。
C={'A_arctan',false,false; 'B_arctan_tension',false,true; 'C_exponential',true,false; 'D_exponential_tension',true,true};
results=struct([]);
for i=1:size(C,1)
 R=run(C{i,:});results=[results;R]; %#ok<AGROW>
 fprintf('%s status=%s t=%.3f gap=%.6g physicalGap=%.6g maxAccel=%.6g minTension=%.6g firstActive=%.3f arctanRowError=%.3g\n',R.Name,R.Status,R.t(end),min(R.gap),min(R.physicalGap),max(R.acc),min(R.tension),R.FirstActive,R.RowError);
end
figure('Name','STEP24 CBF comparison');tiledlayout(2,2);
a=nexttile;hold(a,'on');grid(a,'on');title(a,'x-z');xlabel(a,'x');ylabel(a,'z');
b=nexttile;hold(b,'on');grid(b,'on');title(b,'Tension (N)');xlabel(b,'t');
d=nexttile;hold(d,'on');grid(d,'on');title(d,'Physical gap (m)');xlabel(d,'t');
e=nexttile;hold(e,'on');grid(e,'on');title(e,'Acceleration norm');xlabel(e,'t');
for i=1:numel(results),R=results(i);plot(a,R.pQ(:,1),R.pQ(:,3),'DisplayName',R.Name);plot(a,R.pL(:,1),R.pL(:,3),'--','HandleVisibility','off');plot(b,R.t,R.tension,'DisplayName',R.Name);plot(d,R.t,R.physicalGap,'DisplayName',R.Name);plot(e,R.t,R.acc,'DisplayName',R.Name);end
legend(a);legend(b);legend(d);legend(e);
 function R=run(name,exponential,withTension)
  pp=p;L=pp(21);l=lam;r=rad;H=.025;g=[0;0;-pp(9)];gamma=2;v=.2; Tmin=.01;
  x=[0;0;3;0;0;v;0;0;-1;zeros(3,1)];O=[-.3,0,15];rr=1;duration=110;
  N=ceil(duration/H)+1;P=nan(N,3);PL=P;U=P;U0=P;T=nan(N,1);G=T;PG=T;TN=T;AC=T;E=T;K=T;first=NaN;err=0;minPsi=inf;status='timeout';
  for k=1:N
   t=(k-1)*H;T(k)=t;P(k,:)=x(1:3)';PL(k,:)=(x(1:3)+L*x(7:9))';[G(k),PG(k)]=gaps(x);
   if PG(k)<=0,status='physical_overlap';break;end
   if G(k)<=0,status='sphere_overlap';break;end
   ref=[0;0;min(3+v*t,20)];vr=[0;0;v*(3+v*t<20)];done=x(3)>=19.9 && x(3)+L*x(9)>=16.5;
   if done,status='route_end';break;end
   u0=.8*(ref-x(1:3))+1.3*(vr-x(4:6));U0(k,:)=u0';
   ids=find(sum((O-x(1:3)').^2,2)<=(sensor.Radius+rr).^2);
   [A,b]=rows(x,ids);kap=NaN;
   if ~exponential && ~isempty(ids)
    obs=struct('Center',O(ids,:),'Radius',rr(ids));[aa,bb]=SAFETY_AFFINE_SECOND_ORDER(1,x,pp,c,obs,gamma);err=max([err;abs(A(:)-aa(:));abs(b-bb)]);
   end
   if withTension,q=x(7:9);dq=x(10:12);A=[A;-q'];b=[b;Tmin/pp(20)-q'*g-L*(dq'*dq)];end
   [u,ok]=project3(A,b,u0);
   if ~ok,status='independent_qp_failed';E(k)=min(A*u0-b);fprintf('  %s failed rows [A b nominalResidual]:\n',name);disp([A,b,A*u0-b]);break;end
   U(k,:)=u';AC(k)=norm(u);K(k)=kap;if ~isempty(A),E(k)=min(A*u-b);end
   if isnan(first)&&norm(u-u0)>1e-8,first=t;end
   [~,y]=SYSTEM_MODEL(1,x,u,pp);TN(k)=y.Tension;if TN(k)<=0,status='nonpositive_tension';break;end
   dt=H/5;
   for j=1:5
    f=@(z) SYSTEM_MODEL(1,z,u,pp);a=f(x);bb=f(x+dt*a/2);cc=f(x+dt*bb/2);dd=f(x+dt*cc);x=x+dt*(a+2*bb+2*cc+dd)/6;q=x(7:9);q=q/norm(q);x(7:9)=q;x(10:12)=x(10:12)-q*(q'*x(10:12));
    [gg,pg]=gaps(x);G(k)=min(G(k),gg);PG(k)=min(PG(k),pg);[~,y]=SYSTEM_MODEL(1,x,u,pp);TN(k)=min(TN(k),y.Tension);
    if gg<=0,status='sphere_overlap_substep';break;end
    if pg<=0,status='physical_overlap_substep';break;end
    if TN(k)<=0,status='nonpositive_tension_substep';break;end
   end
   if ~strcmp(status,'timeout'),break;end
  end
  R=struct('Name',name,'Status',status,'t',T(1:k),'pQ',P(1:k,:),'pL',PL(1:k,:),'gap',G(1:k),'physicalGap',PG(1:k),'acc',AC(1:k),'tension',TN(1:k),'residual',E(1:k),'u0',U0(1:k,:),'u',U(1:k,:),'kappa',K(1:k),'FirstActive',first,'RowError',err,'MinPsi',minPsi);
  fprintf('  min(dh+alpha*h) at detected sample states=%g (Inf for arctan)\n',minPsi);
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

function [u,ok]=project3(A,b,u0)
% 独立3次元QP検証。最大3行の活性集合を列挙。
u=[];ok=false;best=inf;if isempty(b),u=u0;ok=true;return;end; A0=A;b0=b;scale=vecnorm(A,2,2);
if any(scale==0 & b>0),return;end
keep=scale>0;A=A(keep,:)./scale(keep);b=b(keep)./scale(keep);n=size(A,1);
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
