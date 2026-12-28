function [d,y]=PM_MODEL_RHS(mode,x,u,p,K,c)
% M01: 加速度、M02: 推力、M03: [推力大きさ;目標方向]。
% M04/M05/M06: 28成分参照。M00: 実4入力。
% c.Tb, c.PD は設計パラメータ。入力飽和はモデルに追加しない。
switch mode
 case 0,[d,y]=PM_FULL(x,u,p);
 case {1,2},[d,y]=PM_DYNAMICS(mode,x,u,p);
 case 3
  b=x(13:15)/norm(x(13:15)); bd=u(2:4)/norm(u(2:4));
  [a,y]=PM_DYNAMICS(2,x(1:12),u(1)*b,p);d=[a;(eye(3)-b*b')*bd/c.Tb];
 case 4,d=M04_HIERARCHICAL(x,u,K);y=PM04_OUTPUT(x,u,p,K);
 case 5,F=PM05_FORCE(u,p,x,c.PD);[d,y]=PM_DYNAMICS(2,x,F,p);
 case 6
  b=x(13:15)/norm(x(13:15)); F=PM05_FORCE(u,p,x(1:12),c.PD); bd=F/norm(F);
  q=x(7:9);w=x(10:12);R=reshape(u,4,7);az=R(3,3)+K.F1*[R(3,1)-x(3)-p(21)*q(3);R(3,2)-x(6)-p(21)*w(3)];
  den=q(3)*(q'*b);assert(abs(den)>1e-8,'鉛直線形化特異点');
  f=((p(1)+p(20))*(az+p(9))+p(1)*p(21)*q(3)*(w'*w))/den;
  [a,y]=PM_DYNAMICS(2,x(1:12),f*b,p);d=[a;(eye(3)-b*b')*bd/c.Tb];
 otherwise,error('未知モデル');
end
end
