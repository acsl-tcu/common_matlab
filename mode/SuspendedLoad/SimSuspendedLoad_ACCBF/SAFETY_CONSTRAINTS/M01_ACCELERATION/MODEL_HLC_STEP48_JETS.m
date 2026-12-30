function [dx,y,info]=MODEL_HLC_STEP48_JETS(x,r,p,K)
% 姿勢復元なしの形式微分モデル。HLC生成列は真の時間微分ではない。
x=x(:);r=reshape(r,4,7);q=x(7:9);b=x(13:15);w=x(16:18);
m=p(1);ml=p(20);L=p(21);g=p(9);
v=SYSTEM_MODEL_HLC_VERTICAL_SEQUENCE([zeros(12,1);x(3)+L*q(3);x(6)+L*x(12)],r(:),K);
z=r(3,3:7)+v(1:5);z(1)=z(1)+g;
% 形式Taylor係数（階乗で除した値）
z=z./factorial(0:4);P=eye(3)-b*b';rad=-dot(w,w)*b;
[f0,a]=jets(rad);
% 6階形式微分の方向加速度係数を解析的に計算する。
D=-(z(1)/q(3))*f0/(m*L)*(eye(3)-q*[0 0 1]/q(3))*(eye(3)-b*q'/(q'*b))*P;
J=[x(1:2)+L*q(1:2),x(4:5)+L*x(10:11),a(1:2,1:4).*factorial(0:3)];
vs=[K.F2(:)'*(r(1,1:6)-J(1,:))';K.F3(:)'*(r(2,1:6)-J(2,:))'];
M=[D(1:2,:);b']; eta=r(1:2,7)+vs-24*a(1:2,5);
assert(q(3)~=0 && q'*b~=0 && z(1)*f0~=0 && all(isfinite(M(:))),'形式微分の逆力学が特異');
% 接平面の逆写像。MEXと同じ解析式。
acc=rad-(m*L*q(3)/(z(1)*f0))*P*(eye(3)-q*q')*[eta;0];
f=f0;[d,y]=SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(2,x(1:12),f*b,p);dx=[d;w;acc];
if nargout>2,info=struct('rcond',rcond(M),'state',[J(:);x(3)+L*q(3);x(6)+L*x(12)],'vs',vs,'f',f,'inverseResidual',norm(M*(acc-rad)-[eta;0],inf));end

 function [f0,al]=jets(acc)
  Q=zeros(3,5);Q(:,1)=q;Q(:,2)=x(10:12);B=[b,w,acc/2];F=zeros(1,3);al=zeros(3,5);
  for n=0:4
   % aL+g e3 = (az+g) q/qz
   for j=0:n,al(:,n+1)=al(:,n+1)+z(j+1)*Q(:,n-j+1);end
   for j=1:n,al(:,n+1)=al(:,n+1)-Q(3,j+1)*al(:,n-j+1);end
   al(:,n+1)=al(:,n+1)/q(3);
   if n>2,continue;end
   W=Q(:,2:n+2).*(1:n+1);s=0;
   for j=0:n,s=s+W(:,j+1)'*W(:,n-j+1);end
   % A = (m+ml)*z/qz + m*L*|dq|².
   Z=zeros(1,n+1);for k=0:n,Z(k+1)=z(k+1);for j=1:k,Z(k+1)=Z(k+1)-Q(3,j+1)*Z(k-j+1);end;Z(k+1)=Z(k+1)/q(3);end
   num=(m+ml)*Z(end)+m*L*s;
   for j=1:n,D=0;for k=0:j,D=D+Q(:,k+1)'*B(:,j-k+1);end;num=num-D*F(n-j+1);end
   F(n+1)=num/(q'*b);
   % qdd = -|dq|²q - (F b - A q)/(m L)
   c=zeros(3,1);for j=0:n,c=c+F(j+1)*B(:,n-j+1);end
   % cancellation of |dq|² terms gives qdd = ((m+ml)*al - F b)/(m L)
   Q(:,n+3)=((m+ml)*al(:,n+1)-c)/(m*L*(n+1)*(n+2));
  end
  al(3,1)=al(3,1)-g;f0=F(1);
 end
end
