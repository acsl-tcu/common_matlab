function results=TEST_M01_QP_COMPARE()
% 独立比較。既存制御・幾何設定を変更しない。保存なし。
p0=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");p0.set("loadmass",.14);p0.set("cableL",2);p=p0.get();
c=SYSTEM_GEOMETRY_CONFIG();c.CableNumSpheres=1;
sensor=OBSTACLE_SENSOR_CONFIG();
s=SYSTEM_GEOMETRY_SPHERES([0;0;3],[0;0;1],c);
lam=(3-s.Center(:,3))/2;rad=s.Radius(:);
fprintf('Actual test geometry: lambda=%s radius=%s sensor=%g\n',mat2str(lam'),mat2str(rad'),sensor.Radius);
% epsilon は論文に数値記載なし。delta=epsilon-gamma/2 を感度比較。
% B は配置のみ比較。L=2 のため論文半径 .25 では全体を包含しない。
% C は式48の余裕のみ。D は周期のみ。E は論文条件に近い代理試験。
C={'A_base',.025,lam,rad,2,0,false; 'B_paper_centers',.025,[.25;.75],[.25;.25],2,0,false; 'C_margin_1',.025,lam,rad,2,1,false; 'C_margin_10',.025,lam,rad,2,10,false; 'D_10ms',.01,lam,rad,2,0,false; 'E_paper_proxy',.01,[.25;.75],[.25;.25],1,0,true; 'E_proxy_margin',.01,[.25;.75],[.25;.25],1,1,true};
results=struct([]);
C=C([1 2 5 6],:);
for i=1:size(C,1)
 R=run(C{i,:});results=[results;R]; %#ok<AGROW>
 fprintf('%s status=%s t=%.3f gap=%.6g physicalGap=%.6g maxAccel=%.6g minTension=%.6g firstActive=%.3f rowError=%.3g\n',R.Name,R.Status,R.t(end),min(R.gap),min(R.physicalGap),max(R.acc),min(R.tension),R.FirstActive,R.RowError);
end
figure('Name','STEP22 comparison');tiledlayout(2,2);
a=nexttile;hold(a,'on');grid(a,'on');title(a,'Ascent x-z (A-D)');xlabel(a,'x');ylabel(a,'z');
b=nexttile;hold(b,'on');grid(b,'on');title(b,'Horizontal proxy x-y (E)');
d=nexttile;hold(d,'on');grid(d,'on');title(d,'Physical gap');xlabel(d,'t');
e=nexttile;hold(e,'on');grid(e,'on');title(e,'Acceleration norm');xlabel(e,'t');
for i=1:numel(results),R=results(i);if i<=3,plot(a,R.pQ(:,1),R.pQ(:,3),'DisplayName',R.Name);else,plot(b,R.pQ(:,1),R.pQ(:,2),'DisplayName',R.Name);end;plot(d,R.t,R.physicalGap,'DisplayName',R.Name);plot(e,R.t,R.acc,'DisplayName',R.Name);end
legend(a);legend(b);legend(d);legend(e);
 function R=run(name,H,l,r,L,delta,proxy)
  pp=p;pp(21)=L;g=[0;0;-pp(9)];gamma=2;v=.2;
  if proxy,pp(1)=1.7;pp(20)=.3;x=[-2;0;1.5;zeros(3,1);0;0;-1;zeros(3,1)];O=[-.5,.35,1; .5,-.35,1];rr=[.3;.3];duration=35;
  else,x=[0;0;3;0;0;v;0;0;-1;zeros(3,1)];O=[-.3,0,15];rr=1;duration=110;end
  N=ceil(duration/H)+1;P=nan(N,3);PL=P;U=P;U0=P;T=nan(N,1);G=T;PG=T;TN=T;AC=T;E=T;K=T;first=NaN;err=0;status='timeout';
  for k=1:N
   t=(k-1)*H;T(k)=t;P(k,:)=x(1:3)';PL(k,:)=(x(1:3)+L*x(7:9))';[G(k),PG(k)]=gaps(x);
   if PG(k)<=0 && ~strcmp(name,'B_paper_centers') && ~proxy,status='physical_overlap';break;end
   if G(k)<=0,status='sphere_overlap';break;end
   if proxy,ref=[min(-2+v*t,2);0;1.5];vr=[v*(t<20);0;0];done=x(1)>=1.95;else,ref=[0;0;min(3+v*t,20)];vr=[0;0;v*(3+v*t<20)];done=x(3)>=19.9;end
   if done,status='route_end';break;end
   u0=.8*(ref-x(1:3))+1.3*(vr-x(4:6));U0(k,:)=u0';
   ids=find(proxy | sum((O-x(1:3)').^2,2)<=(sensor.Radius+rr).^2);
   [A,b]=rows(x,ids);kap=NaN;
   if ~proxy && isequal(l,lam) && ~isempty(ids)
    obs=struct('Center',O(ids,:),'Radius',rr(ids));[aa,bb]=SAFETY_AFFINE_SECOND_ORDER(1,x,pp,c,obs,gamma);err=max([err;abs(A(:)-aa(:));abs(b-bb)]);
   end
   if isempty(ids),u=u0;ok=true;elseif delta==0,[u,Q]=SAFETY_QP(A,b,u0,ones(3,1));ok=Q.Accepted; if ~ok
     [ua,found]=project3(A,b,u0); fprintf('quadprog exit=%g independent=%d\n',Q.ExitFlag,found);
     if found, fprintf('independent residual=%.12g u=%s\n',min(A*ua-b),mat2str(ua',12));u=ua;ok=true;end
    end;else
    m=sum(A.^2,2)/(4*delta);[w,Q]=SAFETY_QP([A,-m],b,[u0;1],[1;1;1;.2],[-inf(3,1);.01],[]);ok=Q.Accepted;if ok,u=w(1:3);kap=w(4);end
   end
   if ~ok,status=Q.Status;E(k)=min(A*u0-b);fprintf('  %s failed rows [A b nominalResidual]:\n',name);disp([A,b,A*u0-b]);break;end
   U(k,:)=u';AC(k)=norm(u);K(k)=kap;if ~isempty(A),E(k)=min(A*u-b);end
   if isnan(first)&&norm(u-u0)>1e-8,first=t;end
   [~,y]=SYSTEM_MODEL(1,x,u,pp);TN(k)=y.Tension;if TN(k)<=0,status='nonpositive_tension';break;end
   dt=H/5;
   for j=1:5
    f=@(z) SYSTEM_MODEL(1,z,u,pp);a=f(x);bb=f(x+dt*a/2);cc=f(x+dt*bb/2);dd=f(x+dt*cc);x=x+dt*(a+2*bb+2*cc+dd)/6;q=x(7:9);q=q/norm(q);x(7:9)=q;x(10:12)=x(10:12)-q*(q'*x(10:12));
    [gg,pg]=gaps(x);G(k)=min(G(k),gg);PG(k)=min(PG(k),pg);[~,y]=SYSTEM_MODEL(1,x,u,pp);TN(k)=min(TN(k),y.Tension);
    if gg<=0,status='sphere_overlap_substep';break;end
    if pg<=0 && ~strcmp(name,'B_paper_centers') && ~proxy,status='physical_overlap_substep';break;end
    if TN(k)<=0,status='nonpositive_tension_substep';break;end
   end
   if ~strcmp(status,'timeout'),break;end
  end
  R=struct('Name',name,'Status',status,'t',T(1:k),'pQ',P(1:k,:),'pL',PL(1:k,:),'gap',G(1:k),'physicalGap',PG(1:k),'acc',AC(1:k),'tension',TN(1:k),'residual',E(1:k),'u0',U0(1:k,:),'u',U(1:k,:),'kappa',K(1:k),'FirstActive',first,'RowError',err);
  function [A,b]=rows(z,ids)
   q=z(7:9);dq=z(10:12);Pq=eye(3)-q*q';A=zeros(numel(l)*numel(ids),3);b=zeros(size(A,1),1);n=0;
   for ii=ids(:)',for jj=1:numel(l),n=n+1;d=z(1:3)+l(jj)*L*q-O(ii,:)';vel=z(4:6)+l(jj)*L*dq;h=(d'*d-(r(jj)+rr(ii))^2)/2;dh=d'*vel;B=eye(3)-l(jj)*Pq;dr=l(jj)*(Pq*g-L*(dq'*dq)*q);w=h/(1+dh^2);A(n,:)=w*d'*B;b(n)=-w*(vel'*vel+d'*dr)-(atan(dh)+pi/2)*(dh+gamma*h);end,end
  end
  function [a,b]=gaps(z)
   a=inf;b=inf;ss=SYSTEM_GEOMETRY_SPHERES(z(1:3),z(1:3)+L*z(7:9),c);
   for ii=1:numel(rr),a=min([a;vecnorm(z(1:3)'+l*L*z(7:9)'-O(ii,:),2,2)-r-rr(ii)]);b=min([b;vecnorm(ss.Center-O(ii,:),2,2)-ss.Radius(:)-rr(ii)]);end
  end
 end
end

function [u,ok]=project3(A,b,u0)
% 独立3次元QP検証。最大3行の活性集合を列挙。
u=[];ok=false;best=inf; A0=A;b0=b;scale=vecnorm(A,2,2);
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
