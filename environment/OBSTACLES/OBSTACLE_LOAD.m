function Obstacles=OBSTACLE_LOAD(name)
% 配置名から初期化。静的障害物のため毎周期呼び出さない。
name=char(name); assert(isvarname(name),'配置名が不正です');
folder=fullfile(fileparts(mfilename('fullpath')),'LAYOUTS');
assert(isfile(fullfile(folder,[name '.m'])),'配置ファイルがありません');
fn=str2func(name);
assert(strcmp(which(name),fullfile(folder,[name '.m'])),'配置名の競合');
O=fn(); C=zeros(0,3); R=zeros(0,1); ID=zeros(0,1);
for j=1:numel(O)
 [c,r,info]=OBSTACLE_SPHERE_APPROX(O(j));
 O(j).LocalSphereCenters=c; O(j).SphereRadii=r; O(j).Approximation=info;
 C=[C;c*O(j).Rotation'+O(j).Position]; R=[R;r]; ID=[ID;repmat(j,numel(r),1)];
end
Obstacles=struct('LayoutName',name,'Objects',O,'NumObjects',numel(O),'NumSpheres',numel(R));
Obstacles.Spheres=struct('Center',C,'Radius',R,'ObjectID',ID,'Velocity',zeros(size(C)),'Acceleration',zeros(size(C)),'IsDynamic',false(size(R)));
end
