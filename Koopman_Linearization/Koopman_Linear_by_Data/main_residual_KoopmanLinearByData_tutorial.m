function results = main_residual_KoopmanLinearByData_tutorial(method,saveFile)
% Run with 'KL', 'LYKL' or 'both'. Optional second argument saves results.
% A,B,P use normalized coordinates. A_original,B_original use centered z,dU.
% Compensation: u = u_nominal + delta_u. Logged result.input already includes it.
arguments
    method (1,1) string {mustBeMember(method,["KL","LYKL","both"])} = "both"
    saveFile (1,1) string = ""
end
%% Initialize settings
folder = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(folder));
addpath(folder,fullfile(folder,'ObservableFunctions'),fullfile(root,'assets'));
files = dir(fullfile(root,'datasets','*.mat'));
assert(numel(files)==15,'Expected 15 trajectories.');
F = @quaternions_all;
origin = F(zeros(12,1));
keep = [1:15 17:26];
assert(numel(origin)==26 && origin(16)==1);
%% Build snapshots separately before concatenation
parts = cell(3,numel(files));
for trial = 1:numel(files)
    data = load(fullfile(files(trial).folder,files(trial).name),'log');
    agent = data.log.Data.agent;
    flight = find(data.log.Data.phase==102);
    pairs = find(diff(flight)==1);
    assert(~isempty(pairs),'No consecutive flight samples in %s',files(trial).name);
    z = zeros(25,numel(flight));
    du = zeros(4,numel(flight));
    for sample = 1:numel(flight)
        k = flight(sample);
        err = state_vector(agent.estimator.result{k}.state) - ...
              state_vector(agent.reference.result{k}.state);
        err(4:6) = wrap_angles(err(4:6));
        lifted = F(err)-origin;
        z(:,sample) = lifted(keep);
        du(:,sample) = agent.controller.result{k}.delta_u(:);
    end
    parts(:,trial) = {z(:,pairs);du(:,pairs);z(:,pairs+1)};
    fprintf('%02d: %d pairs\n',trial,numel(pairs));
end
Z = [parts{1,:}];
dU = [parts{2,:}];
Znext = [parts{3,:}];
results.files = {files.name};
results.pairs = cellfun(@(x)size(x,2),parts(1,:));
results.origin = origin;
results.keep = keep;
%% RMS scaling without shifting the equilibrium
sz = sqrt(mean(Z.^2,2));
su = sqrt(mean(dU.^2,2));
assert(all([sz;su]>0) && all(isfinite([sz;su])));
X = Z./sz;
U = dU./su;
Y = Znext./sz;
fprintf('Regression rank %d/29\n',rank([X;U]));
%% Identification and one-step simulation on the selected trajectories
methods = method;
if method=="both"
    methods = ["KL","LYKL"];
end
for name = methods
    if name=="KL"
        est = residual_KL(X,U,Y);
    else
        est = residual_LYKL(X,U,Y);
    end
    est.scaleZ = sz;
    est.scaleU = su;
    est.A_original = (sz.*est.A)./sz';
    est.B_original = (sz.*est.B)./su';
    prediction = est.A_original*Z + est.B_original*dU;
    residual = prediction(1:12,:)-Znext(1:12,:);
    residual(4:6,:) = wrap_angles(residual(4:6,:));
    est.stateRMSE = sqrt(mean(residual.^2,2));
    results.(name) = est;
    fprintf('%s spectral radius %.10g; RMSE [p q v w]\n',name,est.max_abs_eig);
    fprintf('%.9g %.9g %.9g\n',est.stateRMSE);
end
if saveFile~=""
    assert(endsWith(saveFile,".mat") && ~isfile(saveFile),'Specify a new .mat file.');
    save(saveFile,'results');
end
end

function x = state_vector(state)
x = [state.p(:);state.q(:);state.v(:);state.w(:)];
end

function angles = wrap_angles(angles)
angles = atan2(sin(angles),cos(angles));
end
