function v=SAFETY_ANGLE_ROWS(mode,x,u,r,p,K,cfg)
% 角度制約の残差。推力方向は内接正八角錐で制限する。
u=u(:);r=r(:);e=[0;0;1];
switch mode
 case {0,1,2,3},[dx,y]=SYSTEM_MODEL(mode,x,u,p,K);
 case 4
  idx=reshape(1:28,4,7);idx=reshape(idx(1:3,:),[],1);r(idx)=r(idx)+u;
  [dx,y]=SYSTEM_MODEL(4,x,r,p,K);
 case 5
  r(11)=r(11)+u(1);[dx,y]=SYSTEM_MODEL(5,x,struct('ref',r,'Fperp',u(2:4)),p,K);
 case 6,[dx,y]=SYSTEM_MODEL(6,x,r+u,p,K);
end
v=zeros(0,1);
if cfg.BodyAngle.Enable
 if mode==0
  [B,dB,ddB]=SYSTEM_MODEL_BODY_DIRECTION(x,dx);
 elseif ismember(mode,[3 6])
  B=x(13:15);dB=x(16:18);ddB=dx(16:18);
 else
  F=y.F(:);a=(0:7)'*pi/4;
  v=[v;tan(cfg.BodyAngle.MaxDeg*pi/180)*cos(pi/8)*F(3)-[cos(a),sin(a)]*F(1:2)];
  B=[];
 end
 if ~isempty(B)
  h=B(3)-cosd(cfg.BodyAngle.MaxDeg);dh=dB(3);ddh=ddB(3);
  v=[v;anglecbf(h,dh,ddh,cfg.BodyAngle.Gamma)];
 end
end
if cfg.CableAngle.Enable
 h=-y.q(3)-cosd(cfg.CableAngle.MaxDeg);dh=-y.dq(3);ddh=-(y.aL(3)-y.aQ(3))/p(21);
 v=[v;anglecbf(h,dh,ddh,cfg.CableAngle.Gamma)];
end
 function g=anglecbf(h,dh,ddh,k)
 % 指数型2階CBF。初期h>=0かつdh+k*h>=0が必要。
 g=ddh+2*k*dh+k*k*h;
 end
end
