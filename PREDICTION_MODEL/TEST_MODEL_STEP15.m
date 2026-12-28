function TEST_MODEL_STEP15(parameter,K,c)
% 瞬時力学の検証。予測・MPC・CBFは使用しない。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
rng(12); rows=[]; domains=[]; errors={};
for j=1:5
 p=p0;G=K;C=c;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;C.Tb=.8*C.Tb;end
 for i=1:100
  q=[.15*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*(.15*randn(3,1));x=[0;0;4;.2*randn(3,1);q;w];
  r=zeros(28,1);r(1:3)=x(1:3)+p(21)*q+.1*randn(3,1);r(5:7)=x(4:6)+p(21)*w+.1*randn(3,1);r(9:11)=.2*randn(3,1);r(13:15)=.1*randn(3,1);r(17:19)=.1*randn(3,1);
  b=[.1*randn(2,1);1];b=b/norm(b); az=r(11)+G.F1*[r(3)-x(3)-p(21)*q(3);r(7)-x(6)-p(21)*w(3)];
  for m=3:6
   try
    switch m
     case 3,xx=[x;b];u=[(p(1)+p(20))*p(9);0;0;1];
     case 4, R=reshape(r,4,7); X=R(1:2,1:6); X(:,1)=x(1:2)+p(21)*q(1:2);X(:,2)=x(4:5)+p(21)*w(1:2);xx=[X(:);x(3)+p(21)*q(3);x(6)+p(21)*w(3)];u=r;
     case 5,xx=x;u=r;
     case 6,xx=[x;b];u=r;
    end
    [d,y]=PM_MODEL_RHS_GEOMETRIC(m,xx,u,p,G,C);[~,a]=PM_DYNAMICS(2,[y.pQ;y.vQ;y.q;y.dq],y.F,p);
    ze=NaN;if m>=4,ze=abs(y.aL(3)-az);end
    be=NaN;if m==3||m==6,be=abs(b'*d(13:15));end
    if m==5||m==6
     [~,f,bd]=PM_HLC_REF_FORCE_GEOMETRIC(x,r,p,G,C); if m==6,bd=b;end
     D=PM_HLC_DOMAIN(q,w,bd,az,p);
     % 元のUf生成関数を独立に評価。姿勢は推力方向を実現する一例。
     if bd(3)>-1
      quat=[1+bd(3);-bd(2);bd(1);0];quat=quat/norm(quat);
      z=[quat;zeros(3,1);x(1:3)+p(21)*q;x(4:6)+p(21)*w;q;cross(q,w)];
      P=[p([1 6 7 8 9 20 21]),0,0];vf=Vfd_SuspendedLoadxyDst([],G.dt,z,r',G.F1);
      uf=Uf_SuspendedLoadxyDst([],z,r',vf,P);B=Beta2_SuspendedLoadxyDst([],z,r',vf,P);
      rc=NaN;if all(isfinite(B(:))),rc=rcond(B);end
      domains(end+1,:)=[j,i,m,D.qz,D.qb,D.den,D.azg,D.f,D.T,y.Tension,abs(D.T-y.Tension),uf(1),abs(uf(1)-D.f),rc,D.taut,D.thrustNonnegative];
     end
    end
    rows(end+1,:)=[j,i,m,ze,be,norm(a.aL-y.aL),norm(a.aQ-y.aQ),abs(norm(y.q)-1),abs(y.q'*y.dq),y.Tension];
   catch ME,errors{end+1}=sprintf('%d,%d,%d: %s',j,i,m,ME.message);end
  end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP15_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv',['case,sample,model,vertical_error,direction_tangent_error,load_accel_residual,drone_accel_residual,q_norm_error,q_tangent_error,tension' newline sprintf([repmat('%.16g,',1,9),'%.16g\n'],rows')]);put(s,'domain.csv',['case,sample,model,qz,qb,den,az_plus_g,force,tension_formula,tension_model,tension_error,original_Uf,force_error,beta_rcond,taut,nonnegative_thrust' newline sprintf([repmat('%.16g,',1,15),'%.16g\n'],domains')]);put(s,'summary.txt',sprintf('expected=2000 actual=%d errors=%d\n%s',size(rows,1),numel(errors),strjoin(errors,newline)));clear guard;disp(target);
end
function put(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
