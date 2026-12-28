function [dx,y] = SYSTEM_MODEL_TRANSLATIONAL_DYNAMICS(mode,x,u,p)
% 状態: [機体位置;機体速度;索方向;索方向速度]。z上向き。
x=x(:); u=u(:); q=x(7:9); w=x(10:12); Q=q*q'; P=eye(3)-Q;
g=[0;0;-p(9)]; m=p(1); ml=p(20); L=p(21);
if mode==1
    a=u;
    T=ml*(q'*(g-a)+L*(w'*w));
    F=m*(a-g)-T*q;
elseif mode==2
    F=u;
    a=g+(P/m+Q/(m+ml))*F+ml*L/(m+ml)*(w'*w)*q;
    T=ml*(q'*(g-a)+L*(w'*w));
else
    error('未対応モデル');
end
b=-(w'*w)*q+P*(g-a)/L;
dx=[x(4:6);a;w;b];
y=struct('pQ',x(1:3),'vQ',x(4:6),'aQ',a,'pL',x(1:3)+L*q,'vL',x(4:6)+L*w,'aL',a+L*b,'q',q,'dq',w,'F',F,'Tension',T);
end
