function r1=PM_REF_SHIFT(r,h)
% 位置・yawの6次Taylor参照を時刻hへ移す。
R=reshape(r,4,7); S=zeros(4,7);
for i=0:6
 for j=i:6,S(:,i+1)=S(:,i+1)+R(:,j+1)*h^(j-i)/factorial(j-i);end
end
r1=S(:);
end
