function z=CBF_RPI_PROJECT_REFERENCE(pn,vn,a,des,N,b,D)
%#codegen
% Bounded preference projection: exact affine dependence of the three
% nonconstant stopping-region vertices on the next reference acceleration.
% This routine is NOT a certificate or a converged QP solver. The caller
% must re-run the unmodified reference witness and all its constraints.
lam=[.18;.36];C=(1-D.H*lam/2)./lam;dl=lam(2)-lam(1);
v10=lam(2)*vn/dl;v20=vn-v10;
V0=[pn+C(1)*v10,pn+C(2)*v20,pn+C(1)*v10+C(2)*v20];
al=[C(1)/dl;-C(2)/dl;(C(1)-C(2))/dl];
z=des;
for sweep=1:3
 for j=1:size(N,1)+1
  if j<=size(N,1),n=N(j,:);off=b(j);else,n=[0,0,1];off=D.ground;end
  for k=1:3
   m=al(k)*n;rhs=off-n*V0(:,k)+1e-7;err=rhs-m*z;
   if err>0,z=z+(err/(m*m'))*m';end
  end
 end
 d=z-a;z=a+d*min(1,max(0,D.Jmax*D.H-1e-7)/max(norm(d),1e-15));
end
end
