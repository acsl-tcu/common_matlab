
function objects = scene_cylinders_3d_vertical()

% Vertical flight (+Z)
% Arbitrarily oriented 3-D static obstacles
% name, center [m], radius [m], height [m], RPY [deg]

objects(1) = obs_cylinder('V1', ...
    [0.5,0.3,10], 1.0,5.0,[20,75,25]);

objects(2) = obs_cylinder('V2', ...
    [-1.6,0.8,14], 0.9,5.5,[75,25,-30]);

objects(3) = obs_cylinder('V3', ...
    [1.5,-1.2,15.5], 0.9,4.0,[50,-40,45]);

objects(4) = obs_cylinder('V4', ...
    [-0.3,-0.5,20], 1.1,5.5,[65,55,30]);

objects(5) = obs_cylinder('V5', ...
    [-1.2,-1.7,24], 1.0,5.0,[35,70,-45]);

objects(6) = obs_cylinder('V6', ...
    [1.4,1.5,25], 1.0,5.5,[70,-25,60]);

end
