function [raw,info]=SAFETY_CONNECT_STEP47(mode,z,r,p,K,u,H)
% モデル別接続。u は各モデルの絶対入力。ただし M04 は最高階入力の増分。
% M01/02/05 の方向接続は一周期局所近似。飽和前の診断用。
z=z(:);r=r(:);p=p(:).';assert(numel(z)==24&&numel(r)==28&&numel(p)>=21&&H>0);
raw0=TEST_SYSTEM_MODEL_RAW_HLC(z,r,p,K);raw0=raw0(:);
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
  % 公称入力を保持し、力の差分のみを反映。方向変化は接平面上の局所Taylor式。
  F=F(:);f=norm(F);assert(f>0,'zero target force');
  delta=(eye(3)-b*b')*(F/f-b);acc=ddb+2*delta/H^2;
  out=directionConnect(f,acc);info.forceError=norm(f*b-F);
 end
 function out=directionConnect(f,acc)
  a=z(4);t=z(5);s=z(6);R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
  w=z(10:12);e=[0;0;1];J=diag(p(6:8));wd=cross(e,R'*acc-cross(w,cross(w,e)));wd(3)=dz(12);out=[f;J*wd+cross(w,J*w)];
 end
end
