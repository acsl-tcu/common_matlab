function [A,b,h,dh,C,d]=SAFETY_M03_CONSTRAINT(x,p,c,o,gamma)
% 2階制約。方向加速度列は厳密にゼロ。
[~,y]=SYSTEM_MODEL(3,x,zeros(4,1),p);[h,dh,d]=SAFETY_GEOMETRY(y,c,o,CONFIG_M03_MEX());
[~,y]=SYSTEM_MODEL(3,x,[1;0;0;0],p);[~,~,v]=SAFETY_GEOMETRY(y,c,o,CONFIG_M03_MEX());
C=[v-d,zeros(numel(h),3)];cfg=CONFIG_M03();[A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,gamma,cfg.UseMex);
end
function v=CONFIG_M03_MEX()
c=CONFIG_M03();v=c.UseMex;
end
