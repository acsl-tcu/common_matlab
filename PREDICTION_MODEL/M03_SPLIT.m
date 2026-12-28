function [d,F]=M03_SPLIT(x,r,p,K,T,k)
% 推力方向は球面上の一次遅れ、推力大きさはHLC鉛直線形化式。
q=x(7:9); w=x(10:12); b=x(13:15); b=b/norm(b); R=reshape(r,4,7);
az=R(3,3)+K.F1*[R(3,1)-x(3)-p(21)*q(3);R(3,2)-x(6)-p(21)*w(3)];
den=q(3)*(q'*b); if abs(den)<1e-8,error('鉛直線形化特異点');end
f=((p(1)+p(20))*(az+p(9))+p(1)*p(21)*q(3)*(w'*w))/den;
F=min(20,max(0,f))*b; target=PM_TARGET_FORCE(r,p,x(1:12),k); bd=target/norm(target);
d=[PM_DYNAMICS(2,x(1:12),F,p);(eye(3)-b*b')*bd/T];
end
