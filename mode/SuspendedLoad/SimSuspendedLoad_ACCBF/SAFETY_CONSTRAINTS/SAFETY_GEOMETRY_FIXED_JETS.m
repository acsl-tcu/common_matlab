function [H,pair]=SAFETY_GEOMETRY_FIXED_JETS(P,Q,L,c,o)
% 固定索長の被覆球。H(:,k+1)は安全関数のk階微分。
s=SYSTEM_GEOMETRY_SPHERES(P(:,1),P(:,1)+L*Q(:,1),c);R=s.Radius(:);N=numel(R);lambda=[0;1];
if N>2,t=((1:N-2)'-.5)/(N-2);lambda=[0;(c.DroneRadius+t*(L-c.DroneRadius-c.LoadRadius))/L;1];end
[J,I]=ndgrid(1:N,1:numel(o.Radius));pair=[J(:),I(:)];H=zeros(numel(J),5);
% MEXは明示的に有効化する。MATLAB版も比較用に保持。
if isfield(c,'UseSafetyMex') && c.UseSafetyMex
 H=SAFETY_FIXED_JETS_MEX(P,Q,L,lambda,R,o.Center,o.Radius(:));return;
end
for i=1:size(pair,1)
 j=pair(i,1);k=pair(i,2);D=P+lambda(j)*L*Q;D(:,1)=D(:,1)-o.Center(k,:)';
 for n=0:4,for a=0:n,H(i,n+1)=H(i,n+1)+.5*factorial(n)*(D(:,a+1)'*D(:,n-a+1));end,end
 H(i,1)=H(i,1)-.5*(R(j)+o.Radius(k))^2;
end
end
