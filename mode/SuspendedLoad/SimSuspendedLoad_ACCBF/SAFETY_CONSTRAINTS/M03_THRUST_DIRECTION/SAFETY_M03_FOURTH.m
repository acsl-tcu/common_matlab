function [C,d,H]=SAFETY_M03_FOURTH(x,fjet,p,c,o)
% f,df,ddf固定時の h''''=C*u+d。CBF保証そのものではない。
[P,Q]=SAFETY_M03_JETS(x,fjet,zeros(3,1),p);H=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);d=H(:,5);C=zeros(size(H,1),3);
for j=1:3,u=zeros(3,1);u(j)=1;[P,Q]=SAFETY_M03_JETS(x,fjet,u,p);V=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);C(:,j)=V(:,5)-d;end
end
