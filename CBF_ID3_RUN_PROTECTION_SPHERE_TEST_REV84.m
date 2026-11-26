
function CBF_ID3_RUN_PROTECTION_SPHERE_TEST_REV84(projectRoot,varargin)
here=fileparts(mfilename('fullpath'));
if nargin<1 || isempty(projectRoot)
    projectRoot='';
end
if isempty(projectRoot)
    cand={pwd,fullfile(pwd,'project'),fullfile(here,'project'),fullfile(here,'..','project')};
    for i=1:numel(cand)
        if exist(fullfile(cand{i},'mode','SuspendedLoad','SimSuspendedLoadCBFTrajectoryIntegrated.m'),'file')
            projectRoot=cand{i};
            break;
        end
    end
end
if isempty(projectRoot) || ~exist(projectRoot,'dir')
    error('REV84:ProjectRoot','Project root not found. Pass the extracted project folder.');
end
if exist(fullfile(projectRoot,'mode','SuspendedLoad','SimSuspendedLoadCBFTrajectoryIntegrated.m'),'file')~=2
    if exist(fullfile(projectRoot,'project','mode','SuspendedLoad','SimSuspendedLoadCBFTrajectoryIntegrated.m'),'file')==2
        projectRoot=fullfile(projectRoot,'project');
    else
        error('REV84:ProjectRoot','SimSuspendedLoadCBFTrajectoryIntegrated.m not found under projectRoot.');
    end
end
addpath(genpath(projectRoot),'-end');
addpath(here,'-begin');
rehash;
user=struct('paperPayloadProtectMode','INCLUSION_SPHERE', ...
    'paperPayloadProtectOffsetM',0.10, ...
    'paperCableObstacleEnabled',true, ...
    'paperDroneSphereEnabled',true, ...
    'paperLoadSphereEnabled',false, ...
    'paperGroundFollowObstacleShapes',true, ...
    'paperVisualizationOverlayEnabled',true, ...
    'paperVisualizationApproxAlpha',0.18);
if mod(numel(varargin),2)~=0
    error('REV84:Args','Name-value pairs are required after projectRoot.');
end
for i=1:2:numel(varargin)
    user.(char(varargin{i}))=varargin{i+1};
end
setappdata(0,'CBF_REV84_USER_CFG',user);
fprintf('[REV84] override path added: %s\n',here);
fprintf('[REV84] project root      : %s\n',projectRoot);
disp(user);
SimSuspendedLoadCBFTrajectoryIntegrated;
end
