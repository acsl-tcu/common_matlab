function F=PM_TARGET_FORCE(r,p,x,k)
% 平坦性参照推力。kは位置・速度補正ゲイン。高階項は公称のままの近似。
R=reshape(r,4,7); g=[0;0;-p(9)]; a=R(1:3,3);
if nargin>=4
 a=a+k(1)*(R(1:3,1)-x(1:3)-p(21)*x(7:9))+k(2)*(R(1:3,2)-x(4:6)-p(21)*x(10:12));
end
s=g-a; sd=-R(1:3,4); sdd=-R(1:3,5); n=norm(s); if n<1e-8,error('張力方向特異点');end
q=s/n; nd=q'*sd; qd=(sd-q*nd)/n; ndd=qd'*sd+q'*sdd; qdd=(sdd-q*ndd-2*qd*nd)/n;
F=p(1)*(a-p(21)*qdd-g)-p(20)*n*q;
end
