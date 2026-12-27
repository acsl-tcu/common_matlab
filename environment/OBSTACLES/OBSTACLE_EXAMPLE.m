function Objects = OBSTACLE_EXAMPLE()
% 障害物設定の記述例（全7形状）
% OBSTACLE_DEFINITION のインターフェースを示す。
% Position: ローカル原点の世界座標 [x,y,z] [m]
% RPY: [roll,pitch,yaw] [deg]、回転は Rz*Ry*Rx を使用
% NumSpheres: 回避用包含球の指定数（正整数）
% 原点は球・楕円体・柱では中心、錐では底面中心とする。
% 凸多面体の頂点はローカル座標で指定する。
% 以下の座標・寸法は説明用の仮値。

%% 1. 球体：Radius = 半径 [m]
Objects(1) = OBSTACLE_DEFINITION( ...
    'Type','Sphere', 'Position',[0,5,2], 'RPY',[0,0,0], ...
    'Radius',1, 'NumSpheres',1);

%% 2. 円柱：Radius = 底面半径、Height = 高さ [m]
Objects(2) = OBSTACLE_DEFINITION( ...
    'Type','Cylinder', 'Position',[3,5,2], 'RPY',[0,30,0], ...
    'Radius',0.5, 'Height',4, 'NumSpheres',4);

%% 3. 四角柱：Size = [幅(x),奥行き(y),高さ(z)] [m]
Objects(3) = OBSTACLE_DEFINITION( ...
    'Type','Cuboid', 'Position',[6,5,2], 'RPY',[10,20,30], ...
    'Size',[2,1,4], 'NumSpheres',5);

%% 4. 円錐：Radius = 底面半径、Height = 高さ [m]
Objects(4) = OBSTACLE_DEFINITION( ...
    'Type','Cone', 'Position',[9,5,0], 'RPY',[0,0,0], ...
    'Radius',1, 'Height',3, 'NumSpheres',3);

%% 5. 四角錐：Size = [底面幅(x),底面奥行き(y),高さ(z)] [m]
Objects(5) = OBSTACLE_DEFINITION( ...
    'Type','Pyramid', 'Position',[12,5,0], 'RPY',[0,0,30], ...
    'Size',[2,2,3], 'NumSpheres',4);

%% 6. 楕円体：SemiAxes = [x,y,z] 各軸の半径 [m]（直径ではない）
Objects(6) = OBSTACLE_DEFINITION( ...
    'Type','Ellipsoid', 'Position',[15,5,2], 'RPY',[0,45,0], ...
    'SemiAxes',[1,0.5,2], 'NumSpheres',3);

%% 7. 凸多面体：Vertices = N行3列のローカル頂点座標 [m]
% 指定頂点の凸包を実障害物とする。頂点の並び順は任意。
Vertices = [-1,-1,0; 1,-1,0; 1,1,0; -1,1,0; 0.3,0.2,3];
Objects(7) = OBSTACLE_DEFINITION( ...
    'Type','ConvexPolyhedron', 'Position',[18,5,0], 'RPY',[0,0,20], ...
    'Vertices',Vertices, 'NumSpheres',4);
end
