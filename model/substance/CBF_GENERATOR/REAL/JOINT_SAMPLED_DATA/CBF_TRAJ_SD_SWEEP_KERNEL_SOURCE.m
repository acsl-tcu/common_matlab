function [packed,count]=CBF_TRAJ_SD_SWEEP_KERNEL_SOURCE(D,Qo,Qs,shift)
%#codegen
% Fixed three centers, four witnesses per center. Empty uses original MATLAB eig fallback.
% Same four metric witnesses as axes186, in the same center/metric order.
% A single factorization/solve per metric for the three shifted centers.
N=3;packed=zeros(3,4,3);count=zeros(1,3);
for k=1:4
 switch k,case 1,M=eye(3);case 2,M=Qo;case 3,M=Qs;otherwise,M=Qo+Qs;end
 t=zeros(1,N);
 if any(shift~=0)
  % One factorization per SPD metric for all RHS, exact linear identity.
  if k==1,b=shift;V=D;else,Y=M\[shift,D];b=Y(:,1);V=Y(:,2:end);end
  den=dot(shift,b);
  if den>1e-18,t=max(0,min(1,-(b.'*D)/den));end
  A=V+b*t;
  % Cancellation near a zero witness: use original solve for that column.
  if k~=1
   near=vecnorm(A,2,1)<=1e-9*max(1,vecnorm(V,2,1)+norm(b)*abs(t));
   if any(near),A(:,near)=M\(D(:,near)+shift*t(near));end
  else,A=D+shift*t;end
 else
  if k==1,A=D;else,A=M\D;end
 end
 for j=1:N
  r=norm(A(:,j));if r>1e-12,count(j)=count(j)+1;packed(:,count(j),j)=A(:,j)/r;end %#ok<AGROW>
 end
end
end


