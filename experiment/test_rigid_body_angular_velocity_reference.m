% Synthetic data only; no experiment logs or flight hardware.
repoRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repoRoot,'reference'),fullfile(repoRoot,'reference','functions'), ...
    fullfile(repoRoot,'assets'));

% Position-only jerk must generate pitch rate even though legacy q is zero.
reference = gen_ref_for_rigid_body(@(t) [t^3/6;0;1;0],3);
xd = reference.pYaw(0.7);
q = reference.q(0.7);
assert(norm(q(1:3)) == 0);
assert(norm(reference.w(xd)-[0;9.81/(9.81^2+0.7^2);0]) < 1e-12);
assert(~isfield(reference,'dw'));
% Explicit zero Euler angles must not suppress the p/yaw flatness rates.
explicit = gen_ref_for_rigid_body(struct('pYaw',@(t)[t^3/6;0;1;0], ...
    'q',[0;0;0]),3);
assert(norm(explicit.w(xd)-reference.w(xd)) < 1e-12);

hover = gen_ref_for_rigid_body(@(t)[0;0;1;t^2/5],3);
assert(norm(hover.w(hover.pYaw(0.7))-[0;0;0.28]) < 1e-12);
noYaw = gen_ref_for_rigid_body(@(t)[0;0;1;t^2],3,useYawFromPYaw=false);
assert(norm(noYaw.w(noYaw.pYaw(1))) < 1e-12);

% Independent finite differences of the flatness attitude, with and without
% anisotropic rotor drag, must satisfy Rdot = R*hat(w).
trajectory = @(t)[sin(t);cos(2*t)/3;1+sin(3*t)/10;t^2/5];
for coefficients = {[0;0;0],[0.2;0.35;0.1]}
    drag = coefficients{1};
    reference = gen_ref_for_rigid_body(trajectory,3,drag=drag);
    for sampleTime = [0,0.4,1.2]
        step = 1e-5;
        xd = reference.pYaw(sampleTime);
        R = flat_rotation(xd,9.81,drag);
        before = flat_rotation(reference.pYaw(sampleTime-step),9.81,drag);
        after = flat_rotation(reference.pYaw(sampleTime+step),9.81,drag);
        numericalDerivative = (after-before)/(2*step);
        w = reference.w(xd);
        assert(norm(R*hat_vector(w)-numericalDerivative,'fro') < 1e-9);
        assert(norm(R.'*R-eye(3),'fro') < 1e-12);
    end
end

% Fail explicitly when derivatives are missing or the attitude is undefined.
try
    reference.w(zeros(12,1));
    error('test:MissingError','Expected missing derivatives error.');
catch exception
    assert(strcmp(exception.identifier,'gen_ref_for_rigid_body:InsufficientDerivatives'));
end
freeFall = gen_ref_for_rigid_body(@(t)[0;0;-9.81*t^2/2;0],3);
try
    freeFall.w(freeFall.pYaw(0));
    error('test:MissingError','Expected degenerate attitude error.');
catch exception
    assert(strcmp(exception.identifier,'gen_ref_for_rigid_body:SingularFlatness'));
end

% Integration: do() must use the already evaluated xd, including modifications.
estimatedState = STATE_CLASS(struct('state_list',["p","q","v"],'num_list',[3,3,3]));
estimatedState.set_state(zeros(9,1));
self.estimator.result.state = estimatedState;
timeReference = TIME_VARYING_REFERENCE(self, ...
    {'gen_ref_circle',{},3,struct('gravity',9.8,'drag',[0.2;0.3;0.1])});
assert(isprop(timeReference.result.state,'w'));
assert(~isprop(timeReference.result.state,'dw'));
timeReference.do(struct('t',2),'f');
result = timeReference.do(struct('t',2.4),'f');
assert(norm(result.state.w-timeReference.ref.w(result.state.xd)) < 1e-12);
assert(norm(result.state.w) > 1e-6);
originalRate = result.state.w;
modifiedXd = result.state.xd;
modifiedXd(13:15) = modifiedXd(13:15)+[1;2;3];
timeReference.func = @(t)modifiedXd;
result = timeReference.do(struct('t',2.5),'f');
assert(norm(result.state.w-timeReference.ref.w(modifiedXd)) < 1e-12);
assert(norm(result.state.w-originalRate) > 1e-3);
assert(numel(result.state.xd) == 16);
assert(isequal(result.state.list,["xd","p","q","v","w"]));
lowOrder = TIME_VARYING_REFERENCE(self,{'gen_ref_circle',{},2});
assert(~isprop(lowOrder.result.state,'w'));
legacy = TIME_VARYING_REFERENCE(self,{'gen_ref_circle',{}});
legacy.do(struct('t',0),'s');
assert(~isprop(legacy.result.state,'w'));
fprintf('PASS: synthetic p/yaw body rates, position jerk, rotor drag and xd integration.\n');

function R = flat_rotation(xd,gravity,drag)
yC = [-sin(xd(4));cos(xd(4));0];
alpha = xd(9:11)+[0;0;gravity]+drag(1)*xd(5:7);
beta = xd(9:11)+[0;0;gravity]+drag(2)*xd(5:7);
xB = cross(yC,alpha); xB = xB/norm(xB);
yB = cross(beta,xB); yB = yB/norm(yB);
R = [xB,yB,cross(xB,yB)];
end

function matrix = hat_vector(vector)
matrix = [0,-vector(3),vector(2); vector(3),0,-vector(1); -vector(2),vector(1),0];
end
