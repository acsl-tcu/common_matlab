function s = SYSTEM_GEOMETRY_SPHERES(p,pL,c)
% 推定された両端間の直線索を包含する。索長の推定ずれにも対応。
p = p(:).'; pL = pL(:).'; d = pL-p; L = norm(d);
a = c.DroneRadius;
b = c.LoadRadius;
Le = max(0,L-(a+b)); n = c.CableNumSpheres;
if Le > 0
    alpha = (a+((1:n)'-.5)*Le/n)/L;
    C = p+alpha.*d;
    R = repmat(Le/(2*n),n,1);
else
    C = zeros(0,3); R = zeros(0,1);
end
s.Center = [p;C;pL];
s.Radius = [c.DroneRadius;R;c.LoadRadius];
s.PartID = [1;2*ones(size(R));3]; % 1:機体、2:索、3:吊荷
end
