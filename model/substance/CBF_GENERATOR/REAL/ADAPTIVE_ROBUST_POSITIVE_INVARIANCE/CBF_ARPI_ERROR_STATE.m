function [z,trim,valid]=CBF_ARPI_ERROR_STATE(x,p,v,a,D)
s=a+[0;0;D.g];ge=norm(s);q=[ge+s(3);-s(2);s(1);0];q=q/norm(q);
r=q(2:4);R=(q(1)^2-r'*r)*eye(3)+2*r*r'+2*q(1)*[0,-r(3),r(2);r(3),0,-r(1);-r(2),r(1),0];
b=x(1:4);q0=q(1)*b(1)+r'*b(2:4);qv=q(1)*b(2:4)-b(1)*r-cross(r,b(2:4));
if q0<0,q0=-q0;qv=-qv;end
c=R'*x(14:16);cd=R'*cross(x(17:19),x(14:16));
valid=q0>.5 && c(3)<-.5; % reject wrong chart, with large reserve vs bounded error
z=[R'*(x(8:10)-p);R'*(x(11:13)-v);2*qv;x(5:7);c(1:2);cd(1:2)];
trim=[(D.m+D.center)*ge;0;0;0];
end
