function [A,b,h,dh,C,d]=SAFETY_AFFINE_SECOND_ORDER(mode,x,p,c,o,gamma)
% M01/M02の入力アフィン性を利用した係数抽出（差分近似ではない）。
assert(ismember(mode,[1 2]) && isscalar(gamma) && gamma>0);
cfg=SAFETY_MODE_CONFIG(mode);
[~,y]=SYSTEM_MODEL(mode,x,zeros(3,1),p);[h,dh,d]=SAFETY_GEOMETRY(y,c,o,cfg.UseMex);
C=zeros(numel(h),3);
for k=1:3
 u=zeros(3,1);u(k)=1;[~,y]=SYSTEM_MODEL(mode,x,u,p);[~,~,v]=SAFETY_GEOMETRY(y,c,o,cfg.UseMex);C(:,k)=v-d;
end
[A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,gamma,cfg.UseMex);
end
