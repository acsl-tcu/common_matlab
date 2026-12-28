function [r,I]=SAFETY_TRACK_FORCE_REF(mode,u,r0,z,p,pH,K,rawHLC)
% 仮想力を瞬時に一致させず、姿勢応答を介して追従させる試験用変換。
q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];
if mode==5
 t=r0;t(11)=t(11)+u(1);
 [~,y]=SYSTEM_MODEL(5,x,struct('ref',t,'Fperp',u(2:4)),p,K);
else
 [~,y]=SYSTEM_MODEL(mode,x,u,p);
end
F=y.F;f=norm(F);r=[];I=struct('Success',false,'Message','invalid force','Residual',inf);
if ~isfinite(f)||f<=eps,return;end
raw=rawHLC(z,r0,p,K);[dz,~]=SYSTEM_MODEL(0,z,raw,p,K);
[b,db]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);bd=F/f;
% 暫定方向追従ゲイン（固有角周波数2 rad/s、臨界減衰）。
% 機体軸まわりの公称角加速度成分は維持する。
a=z(4);t=z(5);s=z(6);
R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
w=z(10:12);e=[0;0;1];J=diag(pH(6:8));
acc=(eye(3)-b*b')*(4*(bd-b)-4*db)-b*(db'*db);
wd=cross(e,R'*acc-cross(w,cross(w,e)));wd(3)=dz(12);
tau=J*wd+cross(w,J*w);
[r,I]=SAFETY_M00_INVERSE([f;tau],r0,z,pH,K,rawHLC);
I.ForceResidual=norm(F-f*b);
if I.Success,I.Message='dynamic force tracking';end
end
