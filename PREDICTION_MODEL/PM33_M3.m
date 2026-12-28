function [d,y]=PM33_M3(x,u,p,K)
% モデル単体の固定型比較入口
[d,y]=PM_DYNAMICS(2,x(1:12),u(1)*x(13:15),p);[db,ddb]=PM_DIRECTION_ACCEL(x(13:15),x(16:18),u(2:4));d=[d;db;ddb];
end
