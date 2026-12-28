function TEST_MODEL_STEP5(parameter,K)
% 全モデルの共通APIと状態復元を検証。結果ZIP以外は作成しない。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p=parameter(:).';if nargin<2,agent=struct('parameter',struct('get',@()p),'plant',[]);K=Controller_HL_Suspended_Load(.025,agent);end
H=K.dt;E=PM04_TRANSITION(K,H);c=struct('Tb',.5,'PD',[2 2]);
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP5_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
lines={'M00-M06 common API; M03 direction command; M04 exact ideal error propagation; M05/M06 consistent PD jets and time-varying Taylor reference.',sprintf('Tb=%g PD=%s parameter=%s',c.Tb,mat2str(c.PD),mat2str(p,16))};
A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]}; rows=[];
for j=1:numel(A)
 z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)];base=z(13:15);
 for i=0:round(4/H)-1
  r=ref(i*H,base,A{j});[u,~,~,~,F]=PM_HLC_INPUT(z,r,p,K);[~,y0]=PM_FULL(z,u,p);zn=PM_MODEL_STEP(0,z,u,p,K,c,H,E);
  for m=0:6
   try
    x=PM_MODEL_INIT(m,z,r,p,K);switch m,case 0,v=u;case 1,v=y0.aQ;case 2,v=F;case 3,fd=PM_TARGET_FORCE(r,p);v=[norm(F);fd/norm(fd)];otherwise,v=r;end
    [~,y]=PM_MODEL_RHS(m,x,v,p,K,c);[~,yn]=PM_MODEL_STEP(m,x,v,p,K,c,H,E);tt=tic;[~,yn]=PM_MODEL_STEP(m,x,v,p,K,c,H,E);elapsed=toc(tt);
    rows(end+1,:)=[j,i,m,norm(y.pQ-z(1:3)),norm(y.vQ-z(7:9)),norm(y.pL-z(13:15)),norm(y.vL-z(16:18)),norm(yn.pQ-zn(1:3)),norm(yn.pL-zn(13:15)),elapsed];
   catch ME,lines{end+1}=sprintf('case%d step%d model%d ERROR %s',j,i,m,ME.message);end
  end
  z=zn;
 end
end
lines{end+1}='columns: case,step,model,initial_pQ_error,initial_vQ_error,initial_pL_error,initial_vL_error,next_pQ_error,next_pL_error,seconds';
for m=0:6,a=rows(rows(:,3)==m,:);if ~isempty(a),lines{end+1}=sprintf('M%02d count=%d max_errors=%s median_seconds=%g',m,size(a,1),mat2str(max(a(:,4:9),[],1),8),median(a(:,10)));end,end
put(s,'summary.txt',strjoin(lines,newline));put(s,'comparison.csv',sprintf([repmat('%.16g,',1,9),'%.16g\n'],rows'));clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,a)
s.putNextEntry(java.util.zip.ZipEntry(n));b=typecast(unicode2native(a,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
