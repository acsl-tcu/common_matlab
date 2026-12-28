function [dx,y]=MODEL_VIRTUAL_FORCE(x,u,p)
% 独立10状態、格納12成分。
[dx,y]=SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(2,x,u,p);
end
