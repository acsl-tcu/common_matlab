function TEST_MODEL_STEP33(parameter,K)
% モデル単体の MATLAB / MATLAB Coder MEX 比較。予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
G=struct('F1',K.F1,'F2',K.F2,'F3',K.F3,'dt',K.dt);
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP33_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
% コンパイル生成物は一時領域のみ。終了時に削除。
tmp=tempname;mkdir(tmp);old=pwd;guard=onCleanup(@()cleanup(old,tmp));cd(tmp);
rows=[];notes={};rng(33);N=200;
for mode=0:6
 name=sprintf('PM33_M%d_mex',mode);entry=sprintf('PM33_M%d',mode);fun=str2func(entry);
 [x,u]=sample(mode,p,0);ok=false;
 try
  cfg=coder.config('mex');cfg.GenerateReport=false;
  codegen('-config',cfg,entry,'-args',{x,u,p,G},'-o',name);ok=true;
 catch ME,notes{end+1}=sprintf('M%d MEX build: %s',mode,ME.message);end
 if ok,mexfun=str2func(name);end
 for j=1:5
  pp=p;GG=G;switch j,case 2,pp(20)=1.5*p(20);case 3,pp(21)=.75*p(21);case 4,pp(1)=1.2*p(1);pp(9)=.98*p(9);case 5,GG.F1=1.1*G.F1;GG.F2=.9*G.F2;GG.F3=1.1*G.F3;end
  for i=1:N
   [x,u]=sample(mode,pp,.03*randn);try
    [d,y]=fun(x,u,pp,GG);tm=0;tx=NaN;err=NaN;
    if ok,[e,v]=mexfun(x,u,pp,GG);err=max(abs(d-e));fields=fieldnames(y);for k=1:numel(fields),f=fields{k};yy=y.(f);vv=v.(f);err=max(err,max(abs(yy(:)-vv(:))));end;end
    for k=1:10,t=tic;[d,y]=fun(x,u,pp,GG);tm=tm+toc(t);end
    if ok,tx=0;for k=1:10,t=tic;[e,v]=mexfun(x,u,pp,GG);tx=tx+toc(t);end;end
    rows(end+1,:)=[mode,j,i,tm*100,tx*100,err];
   catch ME,notes{end+1}=sprintf('M%d case %d/%d: %s',mode,j,i,ME.message);end
  end
 end
 if ok,clear mexfun;end
end
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));g=onCleanup(@()s.close());put(s,'timing.csv',['model,case,sample,matlab_ms,mex_ms,max_abs_error' newline sprintf('%g,%g,%g,%.16g,%.16g,%.16g\n',rows')]);put(s,'summary.txt',sprintf('rows=%d\n%s',size(rows,1),strjoin(notes,newline)));clear g;clear guard;disp(target);
end
function [x,u]=sample(mode,p,a)
L=p(21);q=[sin(a);0;-cos(a)];w=zeros(3,1);b=[0;0;1];x0=[[0;0;4];zeros(3,1);q;w];r=zeros(28,1);r(1:3)=x0(1:3)+L*q;f=(p(1)+p(20))*p(9);
switch mode
case 0,x=[x0(1:3);zeros(6,1);zeros(3,1);r(1:3);zeros(3,1);q;zeros(3,1)];u=[f;0;0;0];
case 1,x=x0;u=zeros(3,1);
case 2,x=x0;u=f*b;
case 3,x=[x0;b;w];u=[f;w];
case 4,x=zeros(14,1);x(13)=r(3);u=r;
case 5,x=x0;u=struct('ref',r,'Fperp',zeros(3,1));
case 6,x=[x0;b;w];u=r;
end
end
function put(s,n,v),s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();end
function cleanup(old,tmp),cd(old);clear mex;try,rmdir(tmp,'s');catch ME,warning('%s',ME.message);end;end
