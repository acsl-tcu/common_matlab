function TEST_SYSTEM_MODELS_FINAL(parameter,K,N)
% 保存・パス変更なし。実力学と瞬時比較、理想M04は独立に検証。
if nargin<1,o=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");o.set("loadmass",0.14);o.set("cableL",2);parameter=o.get;end
p0=parameter(:).';if nargin<2
 if nargin>=1 && ~exist('o','var'),a=struct('parameter',struct('get',@()p0),'plant',[]);else,a=struct('parameter',o,'plant',[]);end
 K=Controller_HL_Suspended_Load(.025,a);
end
if nargin<3,N=200;end
old=rng;guard=onCleanup(@()rng(old));rng(42);
root=fileparts(mfilename('fullpath'));
required={'MODEL_FULL_NONLINEAR','MODEL_UAV_ACCELERATION','MODEL_VIRTUAL_FORCE','MODEL_THRUST_DIRECTION_ACCELERATION','MODEL_HIERARCHICAL_LINEARIZED','MODEL_HLC_TANGENTIAL_FORCE','MODEL_HLC_REDUCED_NONLINEAR','SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS','SYSTEM_MODEL_HLC_VERTICAL_SEQUENCE','SYSTEM_MODEL_BODY_DIRECTION','SYSTEM_MODEL_THRUST_VECTOR'};
for i=1:numel(required),assert(exist(required{i},'file')~=0,['未配置: ' required{i}]);end
names={'PM_FULL_MODEL_MEX','PM_INPUT_MODELS_MEX','PM_HLC_MODELS_MEX'};
for i=1:numel(names),assert(exist(names{i},'file')==3,['先に BUILD_SYSTEM_MODELS_MEX を実行: ' names{i}]);end
external={'with_load_model_euler_for_HL','Vfd_SuspendedLoadxyDst','Vs_SuspendedLoadxyDst','Uf_SuspendedLoadxyDst','Beta2_SuspendedLoadxyDst','V2_alpha2_SuspendedLoadxyDst'};
for i=1:numel(external),assert(exist(external{i},'file')~=0,['既存関数未配置: ' external{i}]);end
E=nan(5*N,7);T=E; B=E; C=E; D=E; F=E;count=0;skip=0;fail=0;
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
    [dn,zn]=SYSTEM_MODEL_MEX_NUMERIC(m,X{m+1},U{m+1},p,G);
    D(count,m+1)=max(abs([dn-dm;zn-pack(ym)]));
    t=tic;for k=1:10,[dn,zn]=SYSTEM_MODEL_MEX_NUMERIC(m,X{m+1},U{m+1},p,G);end;F(count,m+1)=100*toc(t);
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
disp(table((0:6)',max(D,[],1,'omitnan')',median(F,1,'omitnan')'*1000,'VariableNames',{'Mode','NumericError','Numeric_us'}));
assert(count>0 && all(isfinite(D(1:count,:)),'all') && all(D(1:count,:)<1e-10,'all'),'数値出力不一致');
assert(count>0 && fail==0 && all(isfinite(C(1:count,:)),'all') && all(C(1:count,:)<1e-7,'all'),'統合比較失敗');
figure('Name','SYSTEM MODELS: 瞬時比較');subplot(2,1,1);bar(0:6,median(T,1,'omitnan'));ylabel('中央値 [ms]');xlabel('モデル番号');subplot(2,1,2);bar(0:6,max(E,[],1,'omitnan'));ylabel('最大誤差（M04は運動学）');xlabel('モデル番号');
end

function z=pack(y)
z=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq;y.F;y.Tension];
end

function [raw,vf,vs] = TEST_SYSTEM_MODEL_RAW_HLC(z,xd,p,K)
% 既存HLCの生成関数をそのまま呼ぶ。推定誤差なしの比較用。
e=z(4:6); c=cos(e/2); s=sin(e/2);
quat=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];
x=[quat;z(10:12);z(13:24)]; xd=xd(:).'; xd(4)=e(3)+atan2(sin(xd(4)-e(3)),cos(xd(4)-e(3)));
P=[p([1 6 7 8 9 20 21]),0,0];
vf=Vfd_SuspendedLoadxyDst([],K.dt,x,xd,K.F1);
vs=Vs_SuspendedLoadxyDst([],x,xd,vf,P,K.F2,K.F3,K.F4);
f=Uf_SuspendedLoadxyDst([],x,xd,vf,P);
B=Beta2_SuspendedLoadxyDst([],x,xd,vf,P);
a=V2_alpha2_SuspendedLoadxyDst([],x,xd,vf,vs',P);
raw=[f(1);B\a];

end
