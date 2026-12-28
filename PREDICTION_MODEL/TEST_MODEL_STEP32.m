function TEST_MODEL_STEP32(parameter,K,c)
% 実HLCの運動履歴から同一状態で瞬時微分を比較。候補モデルの未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
rows=zeros(0,8);errors={};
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
   try
    [d6,y6]=PM06_HLC_FINAL(x,r,p,G);
    x0=x(1:12); x4=PM_MODEL_INIT(4,z,r,p,G);
    inputs={raw,y0.aQ,PM_FORCE(z,raw(1)),[raw(1);a],r,struct('ref',r,'Fperp',y6.F),r};
    states={z,x0,x0,x,x4,x0,x};
    for mode=0:6
     [d,y]=PM_FINAL_RHS(mode,states{mode+1},inputs{mode+1},p,G);
     if mode==4
      % 理想連続系の出力を比較。実HLC等価性は要求しない。
      [dr,yr]=PM04_MODEL(x4,r,p,G,'continuous');
     elseif mode==0
      dr=dz;yr=y0;
     elseif mode==6
      dr=d6;yr=y6;
     else
      dr=d6(1:12);yr=y6;
      if mode==3,dr=[dr;db;ddb];end
     end
     rows(end+1,:)=[j,k,i,mode,norm(d-dr),norm(y.aQ-yr.aQ),norm(y.aL-yr.aL),y.Tension];
    end
   catch ME,errors{end+1}=sprintf('constraint %d,%d,%d: %s',j,k,i,ME.message);end
   z=zn;
  end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP32_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv','case,motion,step,model,rhs_error,aQ_error,aL_error,tension',rows);
s.putNextEntry(java.util.zip.ZipEntry('summary.txt'));b=typecast(unicode2native(sprintf('rows=%d errors=%d\n%s',size(rows,1),numel(errors),strjoin(errors,newline)),'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,h,a)
s.putNextEntry(java.util.zip.ZipEntry(n));v=h;if ~isempty(a),v=[h newline sprintf([repmat('%.16g,',1,size(a,2)-1),'%.16g\n'],a')];end;b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
