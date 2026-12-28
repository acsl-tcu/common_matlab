function s = SYSTEM_GEOMETRY_SPHERES(p,pL,c)
% 機体球、露出索球、移動・拡大した吊荷球を共通生成する。
p=p(:).'; pL=pL(:).'; d=pL-p; L=norm(d);
[a,R,part]=SYSTEM_GEOMETRY_LAYOUT(L,c);
if L>0, C=p+(a/L).*d; else, C=repmat(p,numel(R),1); end
s.Center=C; s.Radius=R; s.PartID=part;
end
