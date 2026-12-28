function TEST_MODEL_STEP23(parameter,K,c)
% 実HLCの運動履歴から同一状態で瞬時微分を比較。候補モデルの未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
rows=zeros(0,12);errors={};
for j=1:5
 p=p0;G=K;C=c;H=K.dt;
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;end
 G.P=p; A={[.35;0;0],[0;.35;0],[0;0;.25],[.25;-.2;.15],[-.3;.2;0]};
 for k=1:5
  z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)];base=z(13:15);
  for i=1:round(4/H)
   r=ref((i-1)*H,base,A{k});
   try
    [u,raw]=PM_HLC_INPUT(z,r,p,G);[dz,y0]=PM_FULL(z,raw,p);[b,db,ddb]=PM_BODY_DIRECTION(z,dz);
    zn=PM_MODEL_STEP(0,z,u,p,G,C,H);x=[PM_MODEL_INIT(2,z,r,p,G);b;db];a=(eye(3)-b*b')*ddb;
   catch ME,errors{end+1}=sprintf('baseline %d,%d,%d: %s',j,k,i,ME.message);break;end
   for m=6
    try
     e=z(4:6);a1=e(1);a2=e(2);a3=e(3);
     R=[cos(a3),-sin(a3),0;sin(a3),cos(a3),0;0,0,1]*[cos(a2),0,sin(a2);0,1,0;-sin(a2),0,cos(a2)]*[1,0,0;0,cos(a1),-sin(a1);0,sin(a1),cos(a1)];
     xx=[x(1:12);R(:);z(10:12)];[d,y,ur]=PM_ATTITUDE_HLC(xx,r,p,G);
     rows(end+1,:)=[j,k,i,m,norm(y.aQ-y0.aQ),norm(y.aL-y0.aL),norm(ur-raw),norm(y.db-db),norm(y.ddb-ddb),norm(d(22:24)-dz(10:12)),norm(R'*reshape(d(13:21),3,3)+reshape(d(13:21),3,3)'*R,'fro'),y.Tension];
    catch ME,errors{end+1}=sprintf('model %d,%d,%d,%d: %s',j,k,i,m,ME.message);end
   end
   z=zn;
  end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP23_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv','case,motion,step,model,aQ_error,aL_error,input_error,db_error,ddb_error,omega_derivative_error,rotation_tangent_error,tension',rows);
s.putNextEntry(java.util.zip.ZipEntry('summary.txt'));b=typecast(unicode2native(sprintf('rows=%d errors=%d\n%s',size(rows,1),numel(errors),strjoin(errors,newline)),'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,h,a)
s.putNextEntry(java.util.zip.ZipEntry(n));v=h;if ~isempty(a),v=[h newline sprintf([repmat('%.16g,',1,size(a,2)-1),'%.16g\n'],a')];end;b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
