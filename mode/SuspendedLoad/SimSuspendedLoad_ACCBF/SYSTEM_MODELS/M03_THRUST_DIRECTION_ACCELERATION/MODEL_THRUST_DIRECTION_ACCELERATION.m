function [dx,y]=MODEL_THRUST_DIRECTION_ACCELERATION(x,u,p)
% u=[f; 世界座標方向加速度入力3成分]。
x=x(:);u=u(:);b=x(13:15);w=x(16:18);
[d,y]=SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(2,x(1:12),u(1)*b,p);
dx=[d;w;u(2:4)-b*(b'*u(2:4)+w'*w)];
end
