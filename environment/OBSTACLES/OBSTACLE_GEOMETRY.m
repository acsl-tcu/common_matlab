function [V,F] = OBSTACLE_GEOMETRY(o,outer)
% 描画用内接メッシュ、または数学的に外接する凸多面体。
% 円周は正多角形の外接半径、楕円体は外接球多面体の線形変換。
n=32; t=(0:n-1)'*2*pi/n; ring=[cos(t),sin(t)];
if outer, ring=ring/cos(pi/n); end
switch lower(o.Type)
 case {'sphere','ellipsoid'}
  [x,y,z]=sphere(16); V=unique([x(:),y(:),z(:)],'rows');
  V=V./sqrt(sum(V.^2,2)); V=unique(round(V*1e12)/1e12,'rows');
  if outer
   F=convhulln(V); A=V(F(:,1),:); B=V(F(:,2),:); C=V(F(:,3),:);
   N=cross(B-A,C-A,2); d=abs(sum(N.*A,2))./sqrt(sum(N.^2,2));
   assert(all(isfinite(d)) && min(d)>0,'外接多面体の構築に失敗しました');
   V=V/min(d)*(1+1e-10);
  end
  if strcmpi(o.Type,'Sphere'), V=V*o.Radius; else, V=V.*o.SemiAxes; end
 case 'cylinder'
  V=[ring*o.Radius,ones(n,1)*(-o.Height/2);ring*o.Radius,ones(n,1)*(o.Height/2)];
 case 'cone', V=[ring*o.Radius,zeros(n,1);0 0 o.Height];
 case 'cuboid'
  [x,y,z]=ndgrid([-1 1]); V=[x(:),y(:),z(:)].*o.Size/2;
 case 'pyramid'
  [x,y]=ndgrid([-1 1]); V=[x(:)*o.Size(1)/2,y(:)*o.Size(2)/2,zeros(4,1);0 0 o.Size(3)];
 case 'convexpolyhedron', V=o.Vertices;
end
F=convhulln(V); V=V(unique(F(:)),:); F=convhulln(V);
end
