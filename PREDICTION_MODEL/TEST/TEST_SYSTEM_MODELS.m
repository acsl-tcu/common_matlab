function TEST_SYSTEM_MODELS(parameter,K,N)
% 保存・パス変更なし。実力学と瞬時比較、理想M04は独立に検証。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2,a=struct('parameter',struct('get',@()p0),'plant',[]);K=Controller_HL_Suspended_Load(.025,a);end
if nargin<3,N=200;end
old=rng;guard=onCleanup(@()rng(old));rng(42);
required={'SYSTEM_MODEL','with_load_model_euler_for_HL','Vfd_SuspendedLoadxyDst','Vs_SuspendedLoadxyDst','Uf_SuspendedLoadxyDst','Beta2_SuspendedLoadxyDst','V2_alpha2_SuspendedLoadxyDst'};
for i=1:numel(required),assert(exist(required{i},'file')~=0,['未配置: ' required{i}]);end
E=nan(5*N,7);T=E; B=E; C=E;count=0;skip=0;fail=0;
for j=1:5
 p=p0;G=struct('F1',K.F1,'F2',K.F2,'F3',K.F3,'F4',K.F4,'dt',K.dt);
 switch j,case 2,p(20)=1.5*p(20);case 3,p(21)=.75*p(21);case 4,p(1)=1.2*p(1);p(9)=.98*p(9);case 5,G.F1=1.1*G.F1;G.F2=.9*G.F2;G.F3=1.1*G.F3;end
 for i=1:N
  q=[.35*randn(2,1);-1];q=q/norm(q);w=(eye(3)-q*q')*.2*randn(3,1);
  pos=[randn(2,1);4];vel=.5*randn(3,1);z=[pos;.2*randn(2,1);pi*(2*rand-1);vel;.3*randn(3,1);pos+p(21)*q;vel+p(21)*w;q;cross(q,w)];
  r=zeros(4,7);r(1:3,1)=z(13:15)+.005*randn(3,1);r(1:3,2)=z(16:18)+.005*randn(3,1);r(1:3,3:7)=.01*randn(3,5);r(4,1)=z(6);r=r(:);
  try
   raw=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,G);[d0,y0]=SYSTEM_MODEL(0,z,raw,p,G);[b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,d0);
   if y0.Tension<=0||raw(1)<=0||abs(q'*b)<1e-8,skip=skip+1;continue;end
   x=[pos;vel;q;w];x6=[x;b;db];x4=zeros(14,1);x4(1:2)=z(13:14);x4(3:4)=z(16:17);x4(13:14)=[z(15);z(18)];
   X={z,x,x,x6,x4,x,x6};U={raw,y0.aQ,y0.F,[raw(1);ddb],r,struct('ref',r,'Fperp',y0.F),r};
   target=[vel;y0.aQ;w;(y0.aL-y0.aQ)/p(21)];count=count+1;
   for m=0:6
    [d,y]=SYSTEM_MODEL(m,X{m+1},U{m+1},p,G);
    [dm,ym]=SYSTEM_MODEL_MEX(m,X{m+1},U{m+1},p,G);
    C(count,m+1)=max(abs([d-dm;pack(y)-pack(ym)]));
    if m==4
     % 理想モデルの運動学整合性（中央差分、参照も時間移動）。
     h=1e-6;R=reshape(r,4,7);rp=R;rm=R;rp(:,1:6)=R(:,1:6)+h*R(:,2:7);rm(:,1:6)=R(:,1:6)-h*R(:,2:7);
     [~,yp]=SYSTEM_MODEL(4,x4+h*d,rp(:),p,G);[~,ym]=SYSTEM_MODEL(4,x4-h*d,rm(:),p,G);
     E(count,m+1)=norm((yp.pQ-ym.pQ)/(2*h)-y.vQ);
    elseif m==0,E(count,m+1)=norm(d-d0);
    else
     ref=target;if m==3||m==6,ref=[ref;db;ddb];end
     E(count,m+1)=norm(d-ref);
    end
    t=tic;for k=1:10,[d,y]=SYSTEM_MODEL(m,X{m+1},U{m+1},p,G);end;T(count,m+1)=100*toc(t);
    t=tic;for k=1:10,[dm,ym]=SYSTEM_MODEL_MEX(m,X{m+1},U{m+1},p,G);end;B(count,m+1)=100*toc(t);
   end
  catch ME,fail=fail+1;fprintf(2,'case %d/%d: %s\n',j,i,ME.message);end
 end
end
fprintf('対象=%d 除外=%d 例外=%d\n',count,skip,fail);
for m=0:6,fprintf('M%02d 有効=%d 最大誤差=%.6g 中央時間=%.6g ms 最大時間=%.6g ms\n',m,sum(isfinite(E(:,m+1))),max(E(:,m+1),[],'omitnan'),median(T(:,m+1),'omitnan'),max(T(:,m+1),[],'omitnan'));end
disp(table((0:6)',max(C,[],1,'omitnan')',median(T,1,'omitnan')'*1000,median(B,1,'omitnan')'*1000,'VariableNames',{'Mode','MaxMexError','MATLAB_us','MEX_us'}));
assert(count>0 && fail==0 && all(isfinite(C(1:count,:)),'all') && all(C(1:count,:)<1e-7,'all'),'統合比較失敗');
figure('Name','SYSTEM MODELS: 瞬時比較');subplot(2,1,1);bar(0:6,median(T,1,'omitnan'));ylabel('中央値 [ms]');xlabel('モデル番号');subplot(2,1,2);bar(0:6,max(E,[],1,'omitnan'));ylabel('最大誤差（M04は運動学）');xlabel('モデル番号');
end

function z=pack(y)
z=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq;y.F;y.Tension];
end
