function Objects=a()
% 配置例。Position=[x,y,z] [m]、RPY=[roll,pitch,yaw] [deg]。
% Radius=半径[m]、Height=高さ[m]、NumSpheres=包含球数。
Objects(1)=OBSTACLE_DEFINITION('Type','Cylinder', ...
 'Position',[0.2,10,2],'RPY',[0,0,0],'Radius',1,'Height',4,'NumSpheres',3);
% Size=[幅,奥行き,高さ] [m]。
Objects(2)=OBSTACLE_DEFINITION('Type','Cuboid', ...
 'Position',[-1.8,15,3],'RPY',[0,20,30],'Size',[2,3,6],'NumSpheres',5);
Objects(3)=OBSTACLE_DEFINITION('Type','Sphere', ...
 'Position',[-0.3,17,2],'Radius',1,'NumSpheres',1);
end
