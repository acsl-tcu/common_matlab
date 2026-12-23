
function objects = scene_cylinders_3d_horizontal()

% Horizontal flight (+Y)
% Arbitrarily oriented 3-D static obstacles
% name, center [m], radius [m], height [m], RPY [deg]

objects(1) = obs_cylinder('H1', ...
    [0.6,10,2.8], 1.0,5.0,[15,25,20]);

objects(2) = obs_cylinder('H2', ...
    [-1.4,14,4.8], 0.9,5.5,[20,75,35]);

objects(3) = obs_cylinder('H3', ...
    [1.8,15.5,2.3], 0.9,4.0,[-25,30,45]);

objects(4) = obs_cylinder('H4', ...
    [-0.5,20,3.5], 1.1,5.5,[45,-35,30]);

objects(5) = obs_cylinder('H5', ...
    [-2.0,24,2.8], 1.0,5.0,[25,20,-45]);

objects(6) = obs_cylinder('H6', ...
    [1.0,25,5.0], 1.0,5.5,[70,30,60]);

end
