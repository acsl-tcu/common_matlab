function [Yout,C]=CBF_TRAJ_LOCAL_EXP_C6(Y,p,v,a,T)
% Local analytic correction, not a dynamics inverse or safety certificate.
% A fresh local curve at each sample is allowed. No past/future issued jet
% continuity requirement. p is measured position; v,a are reference values.
% r(tau)=r_nom(t+tau)+exp(-tau/T)*(C0+C1*tau+C2*tau^2/2).
% No future target evaluation needed to compute the jet at tau=0.
assert(isequal(size(Y),[28,1])&&isequal(size(p),[3,1])&&isequal(size(v),[3,1])&&isequal(size(a),[3,1]));
assert(isreal([Y;p;v;a;T])&&all(isfinite([Y;p;v;a;T]))&&isscalar(T)&&T>0);
J=reshape(Y,4,7);h=-1/T;
d0=p-J(1:3,1);d1=v-J(1:3,2);d2=a-J(1:3,3);
c0=d0;c1=d1-h*c0;c2=d2-2*h*c1-h^2*c0;C=[c0,c1,c2];
J(1:3,1:3)=[p,v,a];
for k=3:6
    J(1:3,k+1)=J(1:3,k+1)+h^k*c0+k*h^(k-1)*c1+(k*(k-1)/2)*h^(k-2)*c2;
end
Yout=J(:);assert(all(isfinite(Yout)),'CBFTraj:InvalidLocalJet','Nonfinite analytic correction jet.');
end
