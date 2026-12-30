function results=TEST_HLC_STEP49_CONNECTION()
% 共通の滑らかな吊荷参照による閉ループ比較。結果保存なし。
H=.025; P=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");P.set("loadmass",.14);P.set("cableL",2);p=P.get();p=p(:).';L=p(21);
K=Controller_HL_Suspended_Load(H,struct('parameter',P,'plant',struct()));
results=struct([]); T=4; A=.5; N=round(8/H)+1;
% 端点で6階まで零となる正規化多項式。
c=conv([1 zeros(1,7)],poly(ones(1,7)));c=c/polyval(c,.5);
for v=[.5 1 1.5]
 for dir=eye(3)
  for d=[eye(3),-eye(3)]
   for mode=0:6
    z=[[0;0;3+L];zeros(3,1);v*dir;zeros(3,1);[0;0;3];v*dir;0;0;-1;zeros(3,1)];
    if norm(dir(1:2))>0,z(6)=atan2(dir(2),dir(1));end
    origin=z(13:15);yaw=z(6); E=nan(N,12);status='complete';
    for k=1:N
     t=(k-1)*H;r=zeros(28,1);r(1:3)=origin+v*t*dir;r(4)=yaw;r(5:7)=v*dir;
     active=t>=1&&t<1+T; jet=zeros(7,1);
     if active,cc=c;for j=0:6,jet(j+1)=A*polyval(cc,(t-1)/T)/T^j;cc=polyder(cc);end,end
     rr=r;for j=0:6,rr(4*j+(1:3))=rr(4*j+(1:3))+d*jet(j+1);end
     try
      % 理想張力方向の2階微分から共通の機体加速度目標を生成。
      g=[0;0;-p(9)];w=g-d*jet(3);wd=-d*jet(4);wdd=-d*jet(5);n=norm(w);qd=w/n;nd=qd'*wd;qd1=(wd-qd*nd)/n;ndd=qd1'*wd+qd'*wdd;qd2=(wdd-qd*ndd-2*qd1*nd)/n;target=d*jet(3)-L*qd2;
      timer=tic;raw0=TEST_SYSTEM_MODEL_RAW_HLC(z,rr,p,K);raw0=raw0(:);[dz,y0]=SYSTEM_MODEL(0,z,raw0,p);[b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];
      base=rr;
      if ~active,raw=raw0;else
       switch mode
        case 0,u=raw0;
        case 1,u=target;
        case 2,[~,ym]=SYSTEM_MODEL(1,x,target,p);u=ym.F;
        case 3,u=[raw0(1);ddb];
        case 4,base(25:26)=r(25:26);base(11)=r(11);u=[rr(25:26)-base(25:26);rr(11)-base(11)];
        case 5,[~,ym]=SYSTEM_MODEL(1,x,target,p);r5=rr;r5(11)=r5(11)+ym.aL(3)-y0.aL(3);u=struct('ref',r5,'Fperp',ym.F);
        case 6,u=rr;
       end
       [raw,~]=SAFETY_CONNECT_STEP48(mode,z,base,p,K,u,H);
      end
      ms=toc(timer)*1000;raw=raw(:);applied=min([20;1;1;1],max([0;-1;-1;-1],raw));[~,ya]=SYSTEM_MODEL(0,z,applied,p);
      E(k,:)=[t,norm(ya.aQ-target),norm(z(13:15)-rr(1:3)),norm(z(16:18)-rr(5:7)),norm(z(7:9)),ms,norm(raw-applied),ya.Tension,acosd(max(-1,min(1,b(3)))),acosd(max(-1,min(1,-q(3)))),max(abs(raw(2:4))),raw(1)];
      if ya.Tension<=0,status='nonpositive_tension';break;end
      if k==N,break;end
      for j=1:5
       h=H/5;fun=@(zz)plantChecked(zz,applied,p);a1=fun(z);a2=fun(z+h*a1/2);a3=fun(z+h*a2/2);a4=fun(z+h*a3);z=z+h*(a1+2*a2+2*a3+a4)/6;
       q=z(19:21);q=q/norm(q);z(19:21)=q;w=z(22:24);z(22:24)=w-q*(q'*w);z(13:15)=z(1:3)+L*q;z(16:18)=z(7:9)+L*cross(z(22:24),q);
      end
      if any(~isfinite(z)),status='plant_nonfinite';break;end
     catch ME,status=['exception: ' ME.message];fprintf('%s\n',getReport(ME,'extended','hyperlinks','off'));break;end
    end
    E=E(1:k,:);good=isfinite(E(:,1));B=E(good,:);if isempty(B),B=nan(1,12);end;on=B(:,1)>=1&B(:,1)<5;off=B(:,1)>=5;
    rmsA=nan;recovery=nan;if any(on),rmsA=sqrt(mean(B(on,2).^2));end;if any(off),recovery=B(end,3);end
    fprintf('M%02d v=%.1f dir=%s correction=%s %s RMSactiveAcc=%.6g finalRecoveryPos=%.6g satCycles=%d medianMs=%.6g max [acc pos vel speed ms sat body cable torque thrust]=%s minT=%.6g\n',mode,v,mat2str(dir'),mat2str(d'),status,rmsA,recovery,sum(B(:,7)>1e-9),median(B(:,6)),mat2str(max(B(:,[2:7 9:12]),[],1),6),min(B(:,8)));
    R=struct('Mode',mode,'Speed',v,'Direction',dir,'Correction',d,'Status',status,'Metrics',E);results=[results;R]; %#ok<AGROW>
   end
  end
 end
end
end
function dx=plantChecked(z,u,p)
assert(isequal(size(z),[24 1])&&isequal(size(u),[4 1])&&isrow(p)&&numel(p)>=21,'plant input shape mismatch');
dx=with_load_model_euler_for_HL(z,u,p);
assert(isequal(size(dx),[24 1])&&all(isfinite(dx)),'plant derivative invalid');
end
