function [A,b,h,dh,C,d]=SAFETY_M00_CONSTRAINT(x,p,c,o,gamma)
% 実入力4成分。2階ではトルク列は零。
[~,y]=SYSTEM_MODEL(0,x,zeros(4,1),p);[h,dh,d]=SAFETY_GEOMETRY(y,c,o);
[~,y]=SYSTEM_MODEL(0,x,[1;0;0;0],p);[~,~,v]=SAFETY_GEOMETRY(y,c,o);
C=[v-d,zeros(numel(h),3)];w=h./(1+dh.^2);A=w.*C;b=-w.*d-(atan(dh)+pi/2).*(dh+gamma*h);
end
