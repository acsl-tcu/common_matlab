function TEST_MODEL_STEP9(parameter,K,c)
% 実HLC閉ループを基準とする予測時間別・パラメータ別比較。
% 結果は配置フォルダのZIPのみ。既存モデルは変更しない。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP9_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
lines={'4=original M04; 7=matched M04; 10=HLC vertical sequence and held vertical acceleration candidate. HLC sequence is not assumed to be physical derivatives.'}; audit=zeros(0,4);rows=zeros(0,14);fit=zeros(0,6);
for j=1:5
 p=p0;G=K;C=c;H=K.dt;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,H=.8*H;G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;C.Tb=.8*C.Tb;C.PD=1.2*C.PD;end
 G.dt=H;G.P=p;E=PM04_TRANSITION(G,H);steps=unique(max(1,round([H .05 .1 .25 .5 1]/H)));N=round(4/H);A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]};
 lines{end+1}=sprintf('case=%d p=%s H=%g F1=%s F2=%s F3=%s Tb=%g PD=%s',j,mat2str(p,16),H,mat2str(G.F1),mat2str(G.F2),mat2str(G.F3),C.Tb,mat2str(C.PD));
 for k=1:5
  z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)];base=z(13:15);Z=zeros(24,N+1);Z(:,1)=z;
  try
   for i=1:N
    r=ref((i-1)*H,base,A{k});[u,~,~,~,F]=PM_HLC_INPUT(z,r,p,G);zn=PM_MODEL_STEP(0,z,u,p,G,C,H,E);
    b=PM_FORCE(z,1);bn=PM_FORCE(zn,1);fd=PM_TARGET_FORCE(r,p);bd=fd/norm(fd);v=(eye(3)-b*b')*bd;db=(bn-b)/H;
    fit(end+1,:)=[j,k,i,v'*v,v'*db,db'*db];Z(:,i+1)=zn;z=zn;
   end
  catch ME,lines{end+1}=sprintf('baseline ERROR case%d motion%d %s',j,k,ME.message);continue;end
  if k<=3,continue;end
  train=fit(fit(:,1)==j & fit(:,2)<=3,:); alpha=sum(train(:,5))/sum(train(:,4));
  for i=1:8:N+1-max(steps)
   z=Z(:,i);r=ref((i-1)*H,base,A{k});[u,~,vf,~,F]=PM_HLC_INPUT(z,r,p,G);[~,y0]=PM_FULL(z,u,p);
   for variant=[4 7 10]
    m=variant; D=C;
    if variant==7 || variant==10,m=4;end
    
    try
     x=PM_MODEL_INIT(m,z,r,p,G);if variant==7,x=PM04_INIT_MATCH(z,r,p,G);end;switch m,case 1,v=y0.aQ;case 2,v=F;case 3,fd=PM_TARGET_FORCE(r,p);v=[norm(F);fd/norm(fd)];otherwise,v=r;end
     [~,y]=PM_MODEL_RHS(m,x,v,p,G,D);if variant==10, y=PM04_HLC_OUTPUT(x,r,p,G);vv0=PM04_HLC_VERTICAL(x,r,G);audit(end+1,:)=[j,k,i,max(abs(vv0(:)-vf(:)))];end;init=[norm(y.pQ-z(1:3)),norm(y.vQ-z(7:9)),norm(y.pL-z(13:15)),norm(y.vL-z(16:18))];
     % ウォームアップ後に予測時間を測定。各予測区間で同じ初期状態。
     PM_MODEL_STEP_FAST(m,x,v,p,G,D,H,E);
     for n=steps
      xx=x;vv=v;tt=tic;
      for l=1:n
       if variant==10,[xx,yy]=PM04_HLC_STEP(xx,vv,p,G,H,E);else,[xx,yy]=PM_MODEL_STEP_FAST(m,xx,vv,p,G,D,H,E);end
       if m>=4,vv=PM_REF_SHIFT(vv,H);end
      end
      elapsed=toc(tt);truth=Z(:,i+n);rows(end+1,:)=[j,k,i,variant,n*H,init,norm(yy.pQ-truth(1:3)),norm(yy.pL-truth(13:15)),norm(yy.vQ-truth(7:9)),norm(yy.vL-truth(16:18)),elapsed];
     end
    catch ME,lines{end+1}=sprintf('prediction ERROR case%d motion%d start%d model%d %s',j,k,i,m,ME.message);end
   end
  end
 end
end
% 方向応答の最小二乗同定。後半2運動は独立検証。正の係数が得られない場合は不採用。
for j=1:5
 a=fit(fit(:,1)==j & fit(:,2)<=3,:);b=fit(fit(:,1)==j & fit(:,2)>3,:);
 if ~isempty(a)&&sum(a(:,4))>0
  alpha=sum(a(:,5))/sum(a(:,4));lines{end+1}=sprintf('direction fit case%d alpha=%g 1/s',j,alpha);
  if alpha>0 && ~isempty(b),lines{end+1}=sprintf('Tb=%g holdout derivative RMSE=%g',1/alpha,sqrt(max(0,mean(b(:,6)-2*alpha*b(:,5)+alpha^2*b(:,4)))));end
 end
end
put(s,'summary.txt',strjoin(lines,newline));put(s,'prediction.csv',['case,motion,start,model,horizon_s,initial_pQ,initial_vQ,initial_pL,initial_vL,pQ_error,pL_error,vQ_error,vL_error,seconds' newline sprintf([repmat('%.16g,',1,13),'%.16g\n'],rows')]);put(s,'direction_fit.csv',['case,motion,step,vv,vdb,dbdb' newline sprintf([repmat('%.16g,',1,5),'%.16g\n'],fit')]);put(s,'vertical_audit.csv',['case,motion,start,max_vfd_error' newline sprintf('%.16g,%.16g,%.16g,%.16g\n',audit')]);clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
