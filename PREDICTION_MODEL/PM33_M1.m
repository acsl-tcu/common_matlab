function [d,y]=PM33_M1(x,u,p,K)
% モデル単体の固定型比較入口
[d,y]=PM_DYNAMICS(1,x,u,p);
end
