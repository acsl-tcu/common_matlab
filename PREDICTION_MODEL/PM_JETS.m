function J=PM_JETS(z,r,p,K,vf)
% HLC生成式のゲインを単位ベクトルに置換し、水平0～5階の誤差を抽出。
e=z(4:6); c=cos(e/2); s=sin(e/2);
quat=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];
x=[quat;z(10:12);z(13:24)]; r=r(:).'; P=[p([1 6 7 8 9 20 21]),0,0];
if nargin<5, vf=Vfd_SuspendedLoadxyDst([],K.dt,x,r,K.F1); end
R=reshape(r,4,7); J=zeros(3,6); J(3,1:2)=[z(15),z(18)]; J(3,3:6)=R(3,3:6)+vf(1:4);
for n=1:6
 g=zeros(1,6); g(n)=1; v=Vs_SuspendedLoadxyDst([],x,r,vf,P,g,g,[0 0]); J(1:2,n)=R(1:2,n)-v(1:2).';
end
end
