function P=CBF_RPI_HLC_COST(x,Y,mass,D,F,F2,F4)
%#codegen
% Adapter from the original 19-state convention to generated 24-state D1 DAG.
% Fixed-call generated coefficient DAG (same source as validated adapter).
x=x(:);q=x(1:4)/norm(x(1:4));v=q(2:4);
R=(q(1)^2-v'*v)*eye(3)+2*v*v'+2*q(1)*[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
e=[atan2(R(3,2),R(3,3));atan2(-R(3,1),hypot(R(3,2),R(3,3)));atan2(R(2,1),R(1,1))];
q=x(14:16)/norm(x(14:16));qd=cross(x(17:19),q);w=cross(q,qd);
X=[x(8:10)-D.L*q;e;x(11:13)-D.L*qd;x(5:7);x(8:13);q;w];
Y=reshape(Y,4,7);Y(4,1)=e(3)-atan2(sin(e(3)-Y(4,1)),cos(e(3)-Y(4,1)));
p=struct('m',D.m,'ml',mass,'J',D.J,'g',D.g,'L',D.L);
P=CBF_RPI_HLC_COEFFICIENTS(X,p,Y,F(:)',F2(:)',F4(:)');
end
