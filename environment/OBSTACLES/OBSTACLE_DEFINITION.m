function o = OBSTACLE_DEFINITION(varargin)
% 静的障害物の共通定義。長さ[m]、姿勢[deg]。
p=inputParser; addParameter(p,'Type','Sphere'); addParameter(p,'Position',[0 0 0]);
addParameter(p,'RPY',[0 0 0]); addParameter(p,'Radius',[]); addParameter(p,'Height',[]);
addParameter(p,'Size',[]); addParameter(p,'SemiAxes',[]); addParameter(p,'Vertices',[]);
addParameter(p,'NumSpheres',1); parse(p,varargin{:}); o=p.Results;
validateattributes(o.Position,{'numeric'},{'real','finite','numel',3});
validateattributes(o.RPY,{'numeric'},{'real','finite','numel',3});
validateattributes(o.NumSpheres,{'numeric'},{'scalar','integer','positive','finite'});
o.Position=double(o.Position(:)'); o.RPY=double(o.RPY(:)'); o.Type=char(o.Type);
switch lower(o.Type)
 case 'sphere', positive(o.Radius,1);
 case {'cylinder','cone'}, positive(o.Radius,1); positive(o.Height,1);
 case {'cuboid','pyramid'}, positive(o.Size,3); o.Size=o.Size(:)';
 case 'ellipsoid', positive(o.SemiAxes,3); o.SemiAxes=o.SemiAxes(:)';
 case 'convexpolyhedron'
  validateattributes(o.Vertices,{'numeric'},{'real','finite','2d','ncols',3});
  assert(size(o.Vertices,1)>=4 && rank(o.Vertices-o.Vertices(1,:))==3,'三次元の凸包が必要です');
 otherwise, error('未対応の障害物形状: %s',o.Type);
end
x=o.RPY(1); y=o.RPY(2); z=o.RPY(3);
o.Rotation=[cosd(z) -sind(z) 0;sind(z) cosd(z) 0;0 0 1]*[cosd(y) 0 sind(y);0 1 0;-sind(y) 0 cosd(y)]*[1 0 0;0 cosd(x) -sind(x);0 sind(x) cosd(x)];
end
function positive(x,n)
validateattributes(x,{'numeric'},{'real','finite','positive','numel',n});
end
