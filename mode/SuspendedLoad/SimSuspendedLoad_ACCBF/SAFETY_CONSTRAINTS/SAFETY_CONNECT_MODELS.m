function [raw,info]=SAFETY_CONNECT_MODELS(mode,z,r,p,K,u,H)
% モデル別接続。u は各モデルの絶対入力。ただし M04 は最高階入力の増分。
% M01/02/05 は既存HLCの水平4階参照を補正する候補。
z=z(:);r=r(:);p=p(:).';assert(numel(z)==24&&numel(r)==28&&numel(p)>=21&&H>0);
rOriginal=r;raw0=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);raw0=raw0(:);
[dz,y0]=SYSTEM_MODEL(0,z,raw0,p);[b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);
q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];xx=[x;b;db];
info=struct('ref',r,'targetAQ',nan(3,1),'targetDDB',nan(3,1),'forceError',nan,'rawNominal',raw0);
switch mode
 case 0
  raw=u(:);[~,y]=SYSTEM_MODEL(0,z,raw,p);info.targetAQ=y.aQ;
 case 1
  [~,y]=SYSTEM_MODEL(1,x,u,p);raw=forceConnect(y.F);info.targetAQ=y.aQ;
 case 2
  [~,y]=SYSTEM_MODEL(2,x,u,p);raw=forceConnect(y.F);info.targetAQ=y.aQ;
 case 3
  [d,y]=SYSTEM_MODEL(3,xx,u,p);raw=directionConnect(u(1),d(16:18));info.targetAQ=y.aQ;info.targetDDB=d(16:18);
 case 4
  % 固定状態で水平6階・鉛直2階の理想入力増分を厳密に反映。
  u=u(:);assert(numel(u)==3);r(25:26)=r(25:26)+u(1:2);r(11)=r(11)+u(3);
  raw=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);info.ref=r;
  [~,~,J0]=MODEL_HLC_FORMAL_JETS(xx,rOriginal,p,K);
  [~,~,J1]=MODEL_HLC_FORMAL_JETS(xx,r,p,K);
  % M04 は形式状態を固定した理想入力と実HLCの形式状態変化を区別。
  [~,ym]=SYSTEM_MODEL(4,J0.state,r,p,K);info.targetAQ=ym.aQ;
  info.formalStateShift=norm(J1.state-J0.state);
 case 5
  [~,y]=SYSTEM_MODEL(5,x,u,p,K);raw=forceConnect(y.F);info.targetAQ=y.aQ;
 case 6
  r=u(:);[d,y]=SYSTEM_MODEL(6,xx,r,p,K);raw=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);info.ref=r;info.targetAQ=y.aQ;info.targetDDB=d(16:18);
 otherwise,error('invalid mode');
end
raw=raw(:);assert(numel(raw)==4&&all(isfinite(raw)),'invalid raw');
[da,ya]=SYSTEM_MODEL(0,z,raw,p);[~,~,dda]=SYSTEM_MODEL_BODY_DIRECTION(z,da);
info.actualAQ=ya.aQ;info.actualDDB=dda;info.accError=norm(ya.aQ-info.targetAQ);info.directionError=norm(dda-info.targetDDB);
 function out=forceConnect(F)
  % 鉛直加速度を一致させた後、残る接線力を形式4階参照へ写像。
  F=F(:);[~,yd]=SYSTEM_MODEL(2,x,F,p);
  rr=r;rr(11)=rr(11)+yd.aL(3)-y0.aL(3);
  rv=TEST_SYSTEM_MODEL_RAW_HLC(z,rr,p,K);[~,yv]=SYSTEM_MODEL(0,z,rv,p);
  alpha=(yd.aL(3)+p(9))/q(3);
  deltaQdd=-(eye(3)-q*q')*(F-yv.F)/(p(1)*p(21));
  deltaSnap=alpha*deltaQdd;
  rr(17:18)=rr(17:18)+deltaSnap(1:2);
  out=TEST_SYSTEM_MODEL_RAW_HLC(z,rr,p,K);info.ref=rr;
  info.forceError=norm(out(1)*b-F);
  info.snapCorrection=deltaSnap;

 end
 function out=directionConnect(f,acc)
  a=z(4);t=z(5);s=z(6);R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
  w=z(10:12);e=[0;0;1];J=diag(p(6:8));wd=cross(e,R'*acc-cross(w,cross(w,e)));wd(3)=dz(12);out=[f;J*wd+cross(w,J*w)];
 end
end
