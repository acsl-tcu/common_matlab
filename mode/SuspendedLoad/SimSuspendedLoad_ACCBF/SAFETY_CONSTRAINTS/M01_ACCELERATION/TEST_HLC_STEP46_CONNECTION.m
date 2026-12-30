function results=TEST_HLC_STEP46_CONNECTION()
% 障害物なし。公称HLCとモデル別入力接続の瞬時・閉ループ診断。保存なし。
H=.025; P=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");P.set("loadmass",.14);P.set("cableL",2);p=P.get();p=p(:).';L=p(21);
assert(isrow(p)&&numel(p)>=21,'plant parameter must be 1 x >=21');
K=Controller_HL_Suspended_Load(H,struct('parameter',P,'plant',struct()));
results=struct([]);
for speed=[.5 1 1.5]
 for direction=eye(3)
  for mode=[0 1 2 3 4 5 6]
   z=[[0;0;1+L];zeros(3,1);speed*direction;zeros(3,1);[0;0;1];speed*direction;0;0;-1;zeros(3,1)];
   if norm(direction(1:2))>0,z(6)=atan2(direction(2),direction(1));end
   assert(isequal(size(z),[24 1]));
   origin=z(13:15); yaw=z(6); E=nan(201,6);status='complete';
   for k=1:201
    t=(k-1)*H;r=zeros(28,1);r(1:3)=origin+speed*t*direction;r(4)=yaw;r(5:7)=speed*direction;
    try
     raw0=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);raw0=raw0(:);assert(numel(raw0)==4);[dz,y0]=SYSTEM_MODEL(0,z,raw0,p);[b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);
     q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];x6=[x;b;db];
     % 第1段階：零補正で公称HLCとの代数整合性を検証。
     a=zeros(3,1); timer=tic;
     switch mode
      case 0,raw=raw0;target=y0.aQ;
      case 1,[~,y]=SYSTEM_MODEL(1,x,y0.aQ+a,p);target=y.aQ;raw=forceBridge(y.F,z,b,db,dz,p,raw0,y0.F);
      case 2,[~,y]=SYSTEM_MODEL(2,x,y0.F+p(1)*a,p);target=y.aQ;raw=forceBridge(y.F,z,b,db,dz,p,raw0,y0.F);
      case 3,acc=ddb+(eye(3)-b*b')*a;f=raw0(1);[~,y]=SYSTEM_MODEL(3,x6,[f;acc],p);target=y.aQ;raw=torqueBridge(f,acc,z,dz,p);
      case 4,raw=raw0;target=nan(3,1); % 理想M04の一致は主張しない
      case 5,r(11)=r(11)+a(3);[~,y]=SYSTEM_MODEL(5,x,struct('ref',r,'Fperp',y0.F+p(1)*a),p,K);target=y.aQ;raw=forceBridge(y.F,z,b,db,dz,p,raw0,y0.F);
      case 6,r(9:11)=r(9:11)+a;[~,y]=SYSTEM_MODEL(6,x6,r,p,K);target=y.aQ;raw=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);
     end
     elapsed=toc(timer)*1000;raw=raw(:);assert(numel(raw)==4);applied=min([20;1;1;1],max([0;-1;-1;-1],raw));[~,ya]=SYSTEM_MODEL(0,z,applied,p);
     E(k,:)=[norm(ya.aQ-target),norm(z(13:15)-r(1:3)),norm(z(7:9)),elapsed,norm(raw-applied),norm(raw-raw0)];
     if any(~isfinite(raw))||ya.Tension<=0,status='invalid_input_or_tension';break;end
     for j=1:5
      h=H/5;fun=@(zz)plantChecked(zz,applied,p);a1=fun(z);a1=a1(:);a2=fun(z+h*a1/2);a2=a2(:);a3=fun(z+h*a2/2);a3=a3(:);a4=fun(z+h*a3);a4=a4(:);z=z+h*(a1+2*a2+2*a3+a4)/6;
      q=z(19:21);q=q/norm(q);z(19:21)=q;w=z(22:24);z(22:24)=w-q*(q'*w);z(13:15)=z(1:3)+L*q;z(16:18)=z(7:9)+L*cross(z(22:24),q);
     end
     if any(~isfinite(z)),status='plant_nonfinite';break;end
    catch ME,status=['exception: ' ME.message];fprintf('%s\n',getReport(ME,'extended','hyperlinks','off'));break;end
   end
   R=struct('Mode',mode,'Speed',speed,'Direction',direction,'Status',status,'Metrics',E(1:k,:));results=[results;R]; %#ok<AGROW>
   fprintf('M%02d v=%.1f dir=%s %s max [accErr posErr speed ms saturation rawMismatch]=%s\n',mode,speed,mat2str(direction'),status,mat2str(max(E(1:k,:),[],1,'omitnan'),6));
  end
 end
end
end
function raw=forceBridge(F,z,b,db,dz,p,raw0,F0)
% 零補正の厳密な接続確認。非零方向指令の追従則は未導入。
assert(norm(F-F0)<=1e-8*max(1,norm(F0)),'nominal force mismatch');
raw=raw0;
end
function raw=torqueBridge(f,acc,z,dz,p)
a=z(4);t=z(5);s=z(6);R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];w=z(10:12);e=[0;0;1];J=diag(p(6:8));wd=cross(e,R'*acc-cross(w,cross(w,e)));wd(3)=dz(12);raw=[f;J*wd+cross(w,J*w)];
end

function dx=plantChecked(z,u,p)
assert(isequal(size(z),[24 1])&&isequal(size(u),[4 1])&&isrow(p)&&numel(p)>=21,'plant input shape mismatch');
dx=with_load_model_euler_for_HL(z,u,p);
assert(isequal(size(dx),[24 1])&&all(isfinite(dx)),'plant derivative invalid');
end
