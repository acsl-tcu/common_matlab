function x=PM04_INIT_MATCH(z,r,p,K)
% M04の初期加速度・jerkを実索方向・速度に整合させる比較候補。
% 鉛直誤差系と水平4,5階は変更しない。厳密なHLC等価性は主張しない。
x=PM_MODEL_INIT(4,z,r,p,K); X=reshape(x(1:12),2,6);
[~,a]=PM_FULL(z,[0;0;0;0],p); q=z(19:21); w=a.dq;
y=PM04_OUTPUT(x,r,p,K); g=[0;0;-p(9)];
assert(abs(q(3))>sqrt(eps),'鉛直復元特異点');
n=(g(3)-y.aL(3))/q(3); assert(n>0,'張力正のモデル適用範囲外');
R=reshape(r,4,7); e=R(3,1:2)'-x(13:14); A=[0 1;-K.F1];
jz=R(3,4)+K.F1*A*e; nd=(-jz-n*w(3))/q(3);
al=g-n*q; jl=-n*w-nd*q;
X(:,3)=al(1:2); X(:,4)=jl(1:2); x(1:12)=X(:);
end
