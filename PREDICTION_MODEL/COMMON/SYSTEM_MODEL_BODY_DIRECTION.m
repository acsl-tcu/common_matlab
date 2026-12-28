function [b,db,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dz)
% ZYX姿勢と機体系角速度から推力方向の瞬時微分を計算。
a=z(4);t=z(5);s=z(6);
R=[cos(s),-sin(s),0;sin(s),cos(s),0;0,0,1]*[cos(t),0,sin(t);0,1,0;-sin(t),0,cos(t)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
e=[0;0;1];w=z(10:12);b=R*e;db=R*cross(w,e);ddb=R*(cross(dz(10:12),e)+cross(w,cross(w,e)));
end
