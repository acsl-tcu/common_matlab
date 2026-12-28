function [d,y]=PM33_M4(x,u,p,K)
% モデル単体の固定型比較入口
d=M04_HIERARCHICAL(x,u,K);y=PM04_OUTPUT(x,u,p,K);
end
