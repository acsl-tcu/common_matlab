function TEST_MODEL_STEP24(parameter,K,c)
% 実HLCの運動履歴から同一状態で瞬時微分を比較。候補モデルの未来予測なし。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,c=struct('Tb',.5,'PD',[2 2]);end
rows=zeros(0,11);errors={};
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
     % 同じ低次元状態を保ったまま隠れた自由度を変える。
     for kind=1:3
      for delta=[-.2,.2]
       zz=z;
       switch kind
        case 1,zz(22:24)=z(22:24)+delta*z(19:21);
        case 2,zz(12)=z(12)+delta;
        case 3
         RR=R*[cos(delta),-sin(delta),0;sin(delta),cos(delta),0;0,0,1];
         zz(4:6)=[atan2(RR(3,2),RR(3,3));atan2(-RR(3,1),hypot(RR(3,2),RR(3,3)));atan2(RR(2,1),RR(1,1))];
         zz(10:12)=RR'*R*z(10:12);
       end
       [~,uu]=PM_HLC_INPUT(zz,r,p,G);[dd,yy]=PM_FULL(zz,uu,p);[bb,ww,aa]=PM_BODY_DIRECTION(zz,dd);
       rows(end+1,:)=[j,k,i,kind,delta,norm(bb-b),norm(ww-db),norm(aa-ddb),norm(uu-raw),norm(yy.aQ-y0.aQ),norm(yy.aL-y0.aL)];
      end
     end
    catch ME,errors{end+1}=sprintf('model %d,%d,%d,%d: %s',j,k,i,m,ME.message);end
   end
   z=zn;
  end
 end
end
folder=fileparts(mfilename('fullpath'));target=fullfile(folder,['MODEL_RESULT_STEP24_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);s=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target));guard=onCleanup(@()s.close());
put(s,'instantaneous.csv','case,motion,step,kind,delta,b_error,db_error,ddb_difference,input_difference,aQ_difference,aL_difference',rows);
s.putNextEntry(java.util.zip.ZipEntry('summary.txt'));b=typecast(unicode2native(sprintf('rows=%d errors=%d\n%s',size(rows,1),numel(errors),strjoin(errors,newline)),'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();clear guard;disp(target);
end
function r=ref(t,b,A)
w=2*pi/4;r=zeros(28,1);r(1:3)=b+A*(1-cos(w*t));for n=1:6,r(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2);end
end
function put(s,n,h,a)
s.putNextEntry(java.util.zip.ZipEntry(n));v=h;if ~isempty(a),v=[h newline sprintf([repmat('%.16g,',1,size(a,2)-1),'%.16g\n'],a')];end;b=typecast(unicode2native(v,'UTF-8'),'int8');s.write(b,0,numel(b));s.closeEntry();
end
