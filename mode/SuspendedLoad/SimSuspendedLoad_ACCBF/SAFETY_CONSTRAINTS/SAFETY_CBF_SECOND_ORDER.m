function g=SAFETY_CBF_SECOND_ORDER(h,dh,ddh,gamma)
% 添付論文の公称・静的障害物用残差。g>=0 が制約。
assert(isscalar(gamma)&&gamma>0);
g=h.*ddh./(1+dh.^2)+(atan(dh)+pi/2).*(dh+gamma*h);
end
