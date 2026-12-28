function [d,y]=PM33_M5(x,u,p,K)
% モデル単体の固定型比較入口
[d,y]=PM05_FORCE_INPUT(x,u.ref,p,K,u.Fperp);
end
