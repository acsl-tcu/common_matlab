function E=PM04_TRANSITION(K,h)
% 理想連続誤差系の厳密離散化。周期ごとに再計算する必要はない。
E=cell(1,3); G={K.F2,K.F3,K.F1};
for i=1:3
 n=numel(G{i}); A=diag(ones(n-1,1),1); A(end,:)=-G{i}; E{i}=expm(h*A);
end
end
