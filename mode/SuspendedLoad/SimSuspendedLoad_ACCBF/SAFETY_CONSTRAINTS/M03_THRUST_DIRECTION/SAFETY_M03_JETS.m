function [P,Q]=SAFETY_M03_JETS(x,fjet,u,p)
% 固定索長モデルの真の局所Taylor係数。fjet=[f;df;ddf]を明示。
% uは方向加速度の接線入力。列k+1はk階微分/k!。
x=x(:);fjet=fjet(:);u=u(:);m=p(1);ml=p(20);L=p(21);g=[0;0;-p(9)];
b=x(13:15);w=x(16:18);B=[b,w,((eye(3)-b*b')*u-b*(w'*w))/2];
F=zeros(3,3);for n=0:2,for j=0:n,F(:,n+1)=F(:,n+1)+B(:,j+1)*fjet(n-j+1)/factorial(n-j);end,end
P=zeros(3,5);Q=P;P(:,1:2)=[x(1:3),x(4:6)];Q(:,1:2)=[x(7:9),x(10:12)];
for n=0:2
 W=Q(:,2:n+2).*(1:n+1);s=zeros(1,n+1);t=s;
 for k=0:n,for j=0:k,s(k+1)=s(k+1)+W(:,j+1)'*W(:,k-j+1);t(k+1)=t(k+1)+Q(:,j+1)'*F(:,k-j+1);end,end
 a=F(:,n+1)/m;d=-F(:,n+1)/(m*L);
 for j=0:n
  a=a+Q(:,j+1)*(-ml*t(n-j+1)/(m*(m+ml))+ml*L*s(n-j+1)/(m+ml));
  d=d+Q(:,j+1)*(t(n-j+1)/(m*L)-s(n-j+1));
 end
 if n==0,a=a+g;end
 P(:,n+3)=a/((n+1)*(n+2));Q(:,n+3)=d/((n+1)*(n+2));
end
end
