function [A,b,h,dh,C,d]=SAFETY_M01_CONSTRAINT(x,p,c,o,gamma)
% A*u>=b。公称arctan型CBF。
[A,b,h,dh,C,d]=SAFETY_AFFINE_SECOND_ORDER(1,x,p,c,o,gamma);
end
