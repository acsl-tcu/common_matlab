function [d,y]=MODEL_HIERARCHICAL_LINEARIZED(x,r,p,K)
% 理想階層線形化の14状態。実ZOH力学と同一とは仮定しない。
R=reshape(r,4,7); X=reshape(x(1:12),2,6); dX=[X(:,2:6),R(1:2,7)+[K.F2*(R(1,1:6)-X(1,:))';K.F3*(R(2,1:6)-X(2,:))']];
d=[dX(:);x(14);R(3,3)+K.F1*(R(3,1:2)'-x(13:14))];
y=SYSTEM_MODEL_HIERARCHICAL_OUTPUT(x,r,p,K);
end
