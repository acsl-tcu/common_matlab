function [A,b,psi,H,C]=SAFETY_M03_HOCBF(x,f,df,p,c,o,lambda)
% 動的拡張: f,dfを状態とみなし、入力=[ddf;u_b]。
% 実HLC/ZOHへの接続は別途必要。下位条件を隠さず返す。
[D,~,H]=SAFETY_M03_FOURTH(x,[f;df;0],p,c,o);
[P,Q]=SAFETY_M03_JETS(x,[f;df;1],zeros(3,1),p);
V=SAFETY_GEOMETRY_FIXED_JETS(P,Q,p(21),c,o);
C=[V(:,5)-H(:,5),D];
[A,b,psi]=SAFETY_HOCBF_AFFINE(H,C,lambda);
end
