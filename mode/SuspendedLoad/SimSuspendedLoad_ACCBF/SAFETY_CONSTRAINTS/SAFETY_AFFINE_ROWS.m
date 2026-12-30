function [A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,gamma,useMex)
% 障害物CBFのアフィン係数を構築する。
if useMex && exist('SAFETY_AFFINE_ROWS_MEX','file')==3
 [A,b]=SAFETY_AFFINE_ROWS_MEX(h,dh,C,d,gamma);return;
end
w=h./(1+dh.^2);A=w.*C;b=-w.*d-(atan(dh)+pi/2).*(dh+gamma*h);
end
