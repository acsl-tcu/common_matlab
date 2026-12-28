function [dx,y]=MODEL_UAV_ACCELERATION(x,u,p)
% 独立10状態、格納12成分。
[dx,y]=SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(1,x,u,p);
end
