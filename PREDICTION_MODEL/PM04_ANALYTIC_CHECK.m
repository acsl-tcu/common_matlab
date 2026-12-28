function [ep,ev,n,scale]=PM04_ANALYTIC_CHECK(x,r,p,K)
% 連続M04の出力写像の解析的方向微分。有限差分を使用しない。
X=reshape(x(1:12),2,6); R=reshape(r,4,7); d=M04_HIERARCHICAL(x,r,K); D=reshape(d(1:12),2,6);
e=R(3,1:2)'-x(13:14); ed=R(3,2:3)'-d(13:14); A=[0 1;-K.F1];
s=[0;0;-p(9)]-[X(:,3);R(3,3)+K.F1*e];
t=-[X(:,4);R(3,4)+K.F1*A*e];
sd=-[D(:,3);R(3,4)+K.F1*ed]; td=-[D(:,4);R(3,5)+K.F1*A*ed];
n=norm(s); assert(n>0,'張力方向特異点'); q=s/n; P=eye(3)-q*q'; nd=q'*sd; qd=P*sd/n;
% w=P*t/n の積・商の微分
wd=(-(qd*q'+q*qd')*t+P*td)/n-P*t*nd/n^2;
y=PM04_OUTPUT(x,r,p,K);
ep=norm([D(:,1);d(13)]-p(21)*qd-y.vQ);
ev=norm([D(:,2);d(14)]-p(21)*wd-y.aQ);
scale=max(1,norm(y.aQ));
end
