function [d,y]=PM33_M0(x,u,p,K)
% モデル単体の固定型比較入口
[d,y]=PM_FULL(x,u,p);y.F=PM_FORCE(x,u(1));y.Tension=p(20)*(y.q' *([0;0;-p(9)]-y.aL));
end
