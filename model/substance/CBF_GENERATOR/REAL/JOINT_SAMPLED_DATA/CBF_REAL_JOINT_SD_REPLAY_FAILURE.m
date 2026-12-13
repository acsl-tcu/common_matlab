function [selectedInput,candidateContext,info] = CBF_REAL_JOINT_SD_REPLAY_FAILURE(failureFile)
% Reproduce the exact rejected CBF call, without HLC or plant propagation.
% Do not regenerate or change parameters before replaying the saved state.
sourceFolder=fileparts(mfilename('fullpath'));
if nargin<1||isempty(failureFile),failureFile=fullfile(sourceFolder,'CBF_JOINT_SD_LAST_FAILURE.mat');end
assert(isfile(failureFile),'CBFJointSD:MissingSnapshot','Failure snapshot not found: %s',failureFile);
addpath(fullfile(sourceFolder,'GENERATED'),fullfile(sourceFolder,'..','..','COMMON'),'-begin');
clear CBF_REAL_JOINT_SD_FILTER
saved=load(failureFile,'snapshot');s=saved.snapshot;
if ~strcmp(fileread(which('CBF_REAL_JOINT_SD_FILTER')),s.filterSource)
    warning('CBFJointSD:ReplaySourceChanged','Current generated source differs from the failed call.');
end
fprintf('[CBF JOINT SD REPLAY] sample t=%.9g, original status=%s\n',s.sampleTime,s.info.status);
[selectedInput,candidateContext,info]=CBF_REAL_JOINT_SD_FILTER('step',s.stateVector,s.nominalInput, ...
    s.physicalParameters,s.observedWorld,s.sensorReport,s.settings,s.previousContext,s.previousInput);
disp(info);
if isfield(info,'errorDetail'),fprintf(2,'%s\n',info.errorDetail);end
end
