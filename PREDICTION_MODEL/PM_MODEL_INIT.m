function x=PM_MODEL_INIT(mode,z,r,p,K)
% 共通の実状態から各モデルの初期状態へ変換。
[~,y]=PM_FULL(z,[0;0;0;0],p); a=[z(1:3);z(7:9);z(19:21);y.dq];
switch mode
 case 0,x=z(:);
 case {1,2,5},x=a;
 case {3,6},x=[a;PM_FORCE(z,1)];
 case 4,J=PM_JETS(z,r,p,K); X=J(1:2,:);x=[X(:);J(3,1:2)'];
 otherwise,error('未知モデル');
end
end
