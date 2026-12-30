function [A,b,h,dh,C,d]=SAFETY_M00_CONSTRAINT(x,p,c,o,gamma)
% 実入力4成分。2階ではトルク列は零。
[~,y]=SYSTEM_MODEL(0,x,zeros(4,1),p);[h,dh,d]=SAFETY_GEOMETRY(y,c,o,CONFIG_M00_MEX());
[~,y]=SYSTEM_MODEL(0,x,[1;0;0;0],p);[~,~,v]=SAFETY_GEOMETRY(y,c,o,CONFIG_M00_MEX());
C=[v-d,zeros(numel(h),3)];cfg=CONFIG_M00();[A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,gamma,cfg.UseMex);
end
function v=CONFIG_M00_MEX()
c=CONFIG_M00();v=c.UseMex;
end
