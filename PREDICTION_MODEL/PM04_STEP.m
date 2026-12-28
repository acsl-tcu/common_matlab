function [x1,r1]=PM04_STEP(x,r,h,E)
% 周期内参照は6次Taylor多項式。誤差系を厳密に伝播する。
R=reshape(r,4,7); S=zeros(4,7);
for i=0:6
 for j=i:6,S(:,i+1)=S(:,i+1)+R(:,j+1)*h^(j-i)/factorial(j-i);end
end
X=reshape(x(1:12),2,6);
for i=1:2,X(i,:)=S(i,1:6)+(E{i}*(X(i,:)-R(i,1:6))')';end
x1=[X(:);S(3,1:2)'+E{3}*(x(13:14)-R(3,1:2)')];r1=S(:);
end
