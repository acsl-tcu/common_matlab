function TEST_MODEL_STEP19(parameter,K,c)
% 実HLCの運動履歴から同一状態で瞬時微分を比較。候補モデルの未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
reg=zeros(0,11); rows=zeros(0,14); comparison=zeros(0,9);fit=zeros(0,7);audit=zeros(0,10);errors={};direction=zeros(0,6);
for j=1:5
 p=p0;G=K;C=c;H=K.dt;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;C.Tb=.8*C.Tb;end
 G.P=p; A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]};
 for k=1:5
  z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)];base=z(13:15);
  for i=1:round(4/H)
   r=ref((i-1)*H,base,A{k});
   try
    [u,raw]=PM_HLC_INPUT(z,r,p,G);[dz,y0]=PM_FULL(z,raw,p);[b,db,ddb]=PM_BODY_DIRECTION(z,dz); F0=raw(1)*b;
    zn=PM_MODEL_STEP(0,z,u,p,G,C,H);
    % 比較は飽和前入力。履歴生成だけ既存比較用の飽和入力。
    x0=PM_MODEL_INIT(2,z,r,p,G);[~,a0]=PM_DYNAMICS(2,x0,F0,p);qdd0=(y0.aL-y0.aQ)/p(21);
    audit(end+1,:)=[j,k,i,norm(b-PM_FORCE(z,1)),norm(a0.aQ-y0.aQ),norm(a0.aL-y0.aL),norm(raw-u),norm(db),norm(ddb),a0.Tension];
   catch ME,errors{end+1}=sprintf('baseline %d,%d,%d: %s',j,k,i,ME.message);break;end
   try
    x=PM_MODEL_INIT(4,z,r,p,G);
    ys={PM04_OUTPUT(x,r,p,G),PM04_HLC_OUTPUT(x,r,p,G),PM04_OUTPUT(PM04_INIT_MATCH(z,r,p,G),r,p,G)};
    for m=1:3
     y=ys{m}; rows(end+1,:)=[j,k,i,m,norm(y.pQ-y0.pQ),norm(y.vQ-y0.vQ),norm(y.q-y0.q),norm(y.dq-y0.dq),norm(y.aQ-y0.aQ),norm(y.aL-y0.aL),norm((y.aL-y.aQ)/p(21)-qdd0),norm(y.F-F0),NaN,y.Tension];
    end
   catch ME,errors{end+1}=sprintf('M04 %d,%d,%d: %s',j,k,i,ME.message);end
   z=zn;
  end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP19_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv','case,motion,step,model,pQ_error,vQ_error,q_error,dq_error,aQ_error,aL_error,qdd_error,F_error,db_error,tension',rows);
put(s,'baseline.csv','case,motion,step,b_error,aQ_error,aL_error,saturation_difference,db_norm,ddb_norm,tension',audit);
s.putNextEntry(java.util.zip.ZipEntry('summary.txt'));b=typecast(unicode2native(sprintf('rows=%d baseline=%d errors=%d\n%s',size(rows,1),size(audit,1),numel(errors),strjoin(errors,newline)),'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,h,a)
s.putNextEntry(java.util.zip.ZipEntry(n));v=h;if ~isempty(a),v=[h newline sprintf([repmat('%.16g,',1,size(a,2)-1),'%.16g\n'],a')];end;b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
