function TEST_MODEL_STEP2(parameter,K)
% 既存パス設定後に実行。結果は本フォルダのZIPのみ。
if nargin<1
 o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE"); o.set("loadmass",0.14); o.set("cableL",2); parameter=o.get;
end
p=parameter(:).'; H=.025;
if nargin<2
 % 既存Controller関数のシミュレーション分岐を直接利用。
 agent=struct('parameter',struct('get',@() p),'plant',[]);
 K=Controller_HL_Suspended_Load(H,agent);
end
H=K.dt; t=0:H:4; cases={ [0.35;0;0], [0;0.35;0], [0;0;0.25], [0.25;-0.2;0.15], [-0.3;0.2;0]};
D=cell(1,numel(cases)); logs=cell(size(D)); status=cell(size(D));
for j=1:numel(cases)
 try
  z=[0;0;4;zeros(9,1);0;0;4-p(21);zeros(3,1);0;0;-1;zeros(3,1)]; base=z(13:15); rows=[]; data=[];
  for k=1:numel(t)
   xd=reference(t(k),base,cases{j}); timer=tic; [u,raw,vf,vs,F]=PM_HLC_INPUT(z,xd,p,K); elapsed=toc(timer);
   [~,y]=PM_FULL(z,u,p); x=[z(1:3);z(7:9);z(19:21);y.dq];
   % HLCの実鉛直加速度と参照の関係を検査する。
   ez=y.aL(3)-(vf(1)+xd(11));
   % 平坦性に基づく参照推力は独立した候補入力。HLCの内部出力ではない。
   Fd=flatforce(t(k),base,cases{j},p);
   [~,yy]=PM_DYNAMICS(2,x,F,p);
   rows(end+1,:)=[t(k),z',xd(1:3)',u',raw',F',Fd',ez,yy.Tension,elapsed,vs(:)']; %#ok<AGROW>
   data(end+1,:)=[t(k),x',F',Fd']; %#ok<AGROW>
   if any(~isfinite(rows(end,:))) || yy.Tension<=0, error('非有限値または索張力非正'); end
   if k<numel(t)
    for n=1:5, z=PM_RK4(@(s) PM_FULL(s,u,p),z,H/5); end
   end
  end
  status{j}='complete';
 catch ME
  status{j}=ME.message;
 end
 D{j}=data; logs{j}=rows;
end
% 学習ケース1,2,3のみで時定数を選択。4,5は独立評価。
Ts=logspace(log10(.025),log10(1),40); score=inf(size(Ts));
for i=1:numel(Ts)
 e=[]; for j=1:3, if strcmp(status{j},'complete'), a=forcefit(D{j},Ts(i)); e=[e;a(:)]; end, end %#ok<AGROW>
 if ~isempty(e), score(i)=mean(e.^2); end
end
[best,ix]=min(score); T=Ts(ix); if ~isfinite(best), T=NaN; end
folder=fileparts(mfilename('fullpath')); target=fullfile(folder,['MODEL_RESULT_STEP2_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
stream=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target)); guard=onCleanup(@() stream.close());
lines={sprintf('parameter=%s',mat2str(p,16)),sprintf('dt=%g',H),sprintf('F1=%s F2=%s F3=%s F4=%s',mat2str(K.F1),mat2str(K.F2),mat2str(K.F3),mat2str(K.F4)),sprintf('fitted_T=%g training_MSE=%g',T,best),'M03 target is flatness feedforward, not HLC internal target. Cases 4,5 held out.'};
for j=1:numel(cases)
 lines{end+1}=sprintf('case%d: %s',j,status{j}); %#ok<AGROW>
 if ~isempty(logs{j}), put(stream,sprintf('case%d.csv',j),csv(logs{j},'t,z1,z2,z3,z4,z5,z6,z7,z8,z9,z10,z11,z12,z13,z14,z15,z16,z17,z18,z19,z20,z21,z22,z23,z24,refx,refy,refz,f,tx,ty,tz,rawf,rawtx,rawty,rawtz,Fx,Fy,Fz,Fdx,Fdy,Fdz,z_accel_error,tension,hlc_seconds,vsx,vsy,vsyaw')); end
 if strcmp(status{j},'complete') && isfinite(T)
  a=D{j}; [e,Fhat]=forcefit(a,T); x=[a(1,2:13)';a(1,14:16)']; pred=zeros(size(a,1),7);
  for k=1:size(a,1)
   [~,y]=PM_DYNAMICS(2,x(1:12),x(13:15),p); pred(k,:)=[a(k,1),y.pQ',y.pL'];
   if k<size(a,1), for n=1:5, x=PM_RK4(@(s) M03_FORCE_RESPONSE(s,a(k,17:19)',p,T),x,H/5); end, end
  end
  actualL=a(:,2:4)+p(21)*a(:,8:10); err=sqrt(sum((pred(:,5:7)-actualL).^2,2));
  lines{end+1}=sprintf('case%d force_RMSE=%g load_max_error=%g',j,sqrt(mean(e(:).^2)),max(err)); %#ok<AGROW>
  put(stream,sprintf('prediction%d.csv',j),csv([pred,actualL,Fhat,e],'t,pQx,pQy,pQz,pLx,pLy,pLz,actualLx,actualLy,actualLz,Fhatx,Fhaty,Fhatz,Ferrx,Ferry,Ferrz'));
 end
end
put(stream,'summary.txt',strjoin(lines,newline)); clear guard; disp(target); disp(lines');
end
function xd=reference(t,b,A)
% 全階微分が連続な正弦参照。初期位置一致。
w=2*pi/4; xd=zeros(28,1); xd(1:3)=b+A*(1-cos(w*t));
for n=1:6, xd(4*n+(1:3))=-A*w^n*cos(w*t+n*pi/2); end
end
function F=flatforce(t,b,A,p)
% 吊荷加速度から索方向とその2階微分を解析的に再構成。
r=reference(t,b,A); g=[0;0;-p(9)]; s=g-r(9:11); sd=-r(13:15); sdd=-r(17:19); n=norm(s); q=s/n; nd=q'*sd; qd=(sd-q*nd)/n; ndd=qd'*sd+q'*sdd; qdd=(sdd-q*ndd-2*qd*nd)/n;
aQ=r(9:11)-p(21)*qdd; T=p(20)*n; F=p(1)*(aQ-g)-T*q;
end
function [e,f]=forcefit(a,T)
f=zeros(size(a,1),3); f(1,:)=a(1,14:16);
for k=2:size(a,1), alpha=exp(-(a(k,1)-a(k-1,1))/T); f(k,:)=alpha*f(k-1,:)+(1-alpha)*a(k-1,17:19); end
e=f-a(:,14:16);
end
function s=csv(a,h)
fmt=[repmat('%.16g,',1,size(a,2)-1),'%.16g\n']; s=[h newline sprintf(fmt,a.')];
end
function put(stream,name,s)
stream.putNextEntry(java.util.zip.ZipEntry(name)); bytes=typecast(unicode2native(s,'UTF-8'),'int8'); stream.write(bytes,0,numel(bytes)); stream.closeEntry();
end
