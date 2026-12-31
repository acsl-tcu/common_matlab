function [w, q] = body_rates_from_xd(xd, opts)
% World z is up; xB,yB,zB are body axes expressed in world coordinates.
arguments
    xd (:,1) double {mustBeReal,mustBeFinite}
    opts.gravity (1,1) double {mustBePositive,mustBeFinite} = 9.81
    opts.drag (3,1) double {mustBeNonnegative,mustBeFinite} = zeros(3,1)
    opts.useYawFromPYaw (1,1) logical = true
end
gravity = opts.gravity;
drag = opts.drag;
useYaw = opts.useYawFromPYaw;
if numel(xd) < 15
    error("gen_ref_for_rigid_body:InsufficientDerivatives", ...
        "xd must include jerk at 13:15 (derivative order >= 3).");
end
v = xd(5:7);
a = xd(9:11);
jerk = xd(13:15);
yaw = xd(4);
yawRate = xd(8);
if ~useYaw
    yaw = 0;
    yawRate = 0;
end
dx = drag(1); dy = drag(2); dz = drag(3);
xC = [cos(yaw);sin(yaw);0];
yC = [-sin(yaw);cos(yaw);0];
% Eqs. (11)-(14): reconstruct attitude from acceleration and heading.
alpha = a+[0;0;gravity]+dx*v;
beta = a+[0;0;gravity]+dy*v;
xB = normalize_axis(cross(yC,alpha));
yB = normalize_axis(cross(beta,xB));
zB = cross(xB,yB);
c = dot(zB,a+[0;0;gravity]+dz*v);
% Eqs. (17),(18),(25), solved simultaneously for body rates [wx;wy;wz].
constraints = [0, c-(dz-dx)*dot(zB,v), -(dx-dy)*dot(yB,v); ...
    c+(dy-dz)*dot(zB,v), 0, (dx-dy)*dot(xB,v); ...
    0, -dot(yC,zB), norm(cross(yC,zB))];
rhs = [dot(xB,jerk)+dx*dot(xB,a); ...
    -dot(yB,jerk)-dy*dot(yB,a); yawRate*dot(xC,xB)];
if rcond(constraints) < 1e-10
    error("gen_ref_for_rigid_body:SingularFlatness", ...
        "The p/yaw trajectory does not define unique body rates.");
end
w = constraints \ rhs;
if nargout > 1
    % STATE_CLASS uses [roll; pitch; yaw] for the body-to-world rotation.
    q = Quat2Eul(R2q([xB,yB,zB]));
end
end

function axis = normalize_axis(vector)
lengthValue = norm(vector);
if lengthValue <= 1e-10
    error("gen_ref_for_rigid_body:SingularFlatness", ...
        "The p/yaw trajectory has degenerate thrust/heading axes.");
end
axis = vector/lengthValue;
end
