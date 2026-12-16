function S=CBF_RPI_BEGIN(p,v,a,D)
% Start with NO inherited membership. STEP must prove a direct entry hold.
S=struct('p',p(:),'v',v(:),'a',a(:),'ids',zeros(0,1),'c',zeros(3,0), ...
 'Q',zeros(3,3,0),'N',zeros(0,3),'b',zeros(0,1),'tick',0,'certified',false,'center',D.center);
end
