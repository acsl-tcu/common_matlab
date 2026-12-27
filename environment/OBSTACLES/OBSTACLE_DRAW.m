function OBSTACLE_DRAW(ax,Obstacles,mode)
% mode: real=実形状、sphere=包含球、both=両方、none=非表示。
if nargin<3, mode='real'; end
assert(any(strcmp(mode,{'real','sphere','both','none'})),'表示モードが不正です');
if strcmp(mode,'none'), return; end
hold(ax,'on'); bounds=zeros(0,3);
if any(strcmp(mode,{'real','both'}))
 for j=1:Obstacles.NumObjects
  o=Obstacles.Objects(j); [V,F]=OBSTACLE_GEOMETRY(o,false); V=V*o.Rotation'+o.Position;
  patch(ax,'Vertices',V,'Faces',F,'FaceColor',[.55 .55 .55],'EdgeColor','none','FaceAlpha',.65); bounds=[bounds;V];
 end
end
if any(strcmp(mode,{'sphere','both'}))
 [x,y,z]=sphere(24);
 for j=1:Obstacles.NumSpheres
  c=Obstacles.Spheres.Center(j,:); r=Obstacles.Spheres.Radius(j);
  surf(ax,c(1)+r*x,c(2)+r*y,c(3)+r*z,'FaceColor',[.2 .5 .9],'EdgeColor','none','FaceAlpha',.18); bounds=[bounds;c-r;c+r];
 end
end
if ~isempty(bounds)
 xlim(ax,[min([ax.XLim(1);bounds(:,1)]) max([ax.XLim(2);bounds(:,1)])]);
 ylim(ax,[min([ax.YLim(1);bounds(:,2)]) max([ax.YLim(2);bounds(:,2)])]);
 zlim(ax,[min([ax.ZLim(1);bounds(:,3)]) max([ax.ZLim(2);bounds(:,3)])]);
end
end
