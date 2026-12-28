function TEST_MODEL_STEP11(parameter,K,c)
% 実HLC閉ループを基準とする予測時間別・パラメータ別比較。
% 結果は配置フォルダのZIPのみ。既存モデルは変更しない。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP11_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
lines={'M01 M02 M04: repeated prediction versus full path prediction; same input and Taylor reference.'};rows=zeros(0,10);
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
    Z(:,i+1)=zn;z=zn;
   end
  catch ME,lines{end+1}=sprintf('baseline ERROR case%d motion%d %s',j,k,ME.message);continue;end
  if k<=3,continue;end
  for i=1:8:N+1-max(steps)
   z=Z(:,i);r=ref((i-1)*H,base,A{k});[u,~,~,~,F]=PM_HLC_INPUT(z,r,p,G);[~,y0]=PM_FULL(z,u,p);
   for m=[1 2 4]
    x=PM_MODEL_INIT(m,z,r,p,G);
    switch m,case 1,v=y0.aQ;case 2,v=F;otherwise,v=r;end
    for n=steps
     try
      PM_PREDICT_PATH(m,x,v,p,G,C,H,n);
      xx=x;vv=v;Xold=zeros(numel(x),n+1);Xold(:,1)=x;
      [~,yy]=PM_MODEL_RHS(m,x,v,p,G,C);Q=yy.pQ;L=yy.pL;
      tt=tic;
      for l=1:n
       [xx,yy]=PM_MODEL_STEP_FAST(m,xx,vv,p,G,C,H,E);
       Xold(:,l+1)=xx;Q(:,l+1)=yy.pQ;L(:,l+1)=yy.pL;
       if m==4,vv=PM_REF_SHIFT(vv,H);end
      end
      old=toc(tt);tt=tic;[xf,yf]=PM_PREDICT_PATH(m,x,v,p,G,C,H,n);fast=toc(tt);
      tt=tic;S=PM_PATH_GEOMETRY(yf,SYSTEM_GEOMETRY_CONFIG());geo=toc(tt);
      rows(end+1,:)=[j,k,i,m,n*H,max(abs(Xold(:)-xf(:))),max(vecnorm(Q-yf.pQ)+vecnorm(L-yf.pL)),old,fast,geo];
     catch ME,lines{end+1}=sprintf('ERROR case%d model%d %s',j,m,ME.message);end
    end
   end
  end
 end
end
put(s,'summary.txt',strjoin(lines,newline));put(s,'comparison.csv',['case,motion,start,model,horizon_s,state_error,position_error,old_seconds,fast_seconds,geometry_seconds' newline sprintf([repmat('%.16g,',1,9),'%.16g\n'],rows')]);clear guard;disp(target);
end

function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
