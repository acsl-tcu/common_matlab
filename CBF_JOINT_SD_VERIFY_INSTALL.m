function CBF_JOINT_SD_VERIFY_INSTALL()
% Offline install check. Run from the project root after restarting MATLAB.
% Does not change controller settings or save logs. Generates CBF files only.
root=fileparts(mfilename('fullpath'));
assert(strcmp(canonical(pwd),canonical(root)),'CBFInstall:Root','Run from the project root: %s',root);
src=fullfile(root,'model','substance','CBF_GENERATOR','REAL','JOINT_SAMPLED_DATA');
common=fullfile(root,'model','substance','CBF_GENERATOR','COMMON');
ctl=fullfile(root,'controller','HLC_CBF_CONTROLLER');
cbf=fullfile(ctl,'CBF_REAL');
scheme=fullfile(cbf,'SCHEMES');
traj=fullfile(root,'reference','WAYPOINT_REFERENCE','CBF_TRAJECTORY_CORRECTION','COMMON');
addpath(ctl,cbf,scheme,src,common,traj,'-begin');
rehash;
checkPath('HLC_SUSPENDED_LOAD_CBF_REAL',fullfile(ctl,'@HLC_SUSPENDED_LOAD_CBF_REAL'));
checkPath('CBF_REAL_INIT',cbf);
checkPath('CBF_REAL_DISPATCH',cbf);
checkPath('CBF_REAL_SCHEME_JOINT_SAMPLED_DATA',scheme);
checkPath('CBF_TRAJ_MOTION_CORRECTION',traj);
names={'CBF_REAL_JOINT_SAMPLED_DATA_INIT','CBF_REAL_JOINT_SAMPLED_DATA_LIFECYCLE', ...
 'CBF_REAL_JOINT_SAMPLED_DATA_SELFTEST','CBF_REAL_JOINT_SD_MODEL_SOURCE', ...
 'CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS','CBF_REAL_JOINT_SD_EKF_ERROR_REGRESSION', ...
 'CBF_REAL_JOINT_SD_OFFLINE_REGRESSION','CBF_REAL_JOINT_SD_TRANSITION_AUDIT', ...
 'CBF_REAL_JOINT_SD_MASS_INTERVAL_TRACKER','CBF_REAL_JOINT_SD_UNKNOWN_MASS_REGRESSION', ...
 'CBF_REAL_JOINT_SD_COMMON_MASS_REGRESSION','CBF_REAL_JOINT_SD_SIM_NUMERICS','CBF_REAL_JOINT_SD_INFORMATION_TUBE', ...
 'generate_CBF_REAL_JOINT_SAMPLED_DATA'};
for k=1:numel(names),checkPath(names{k},src);end
init=fileread(fullfile(src,'CBF_REAL_JOINT_SAMPLED_DATA_INIT.m'));
assert(contains(init,'useTrueState')&&contains(init,'useTruePayloadMass')&&contains(init,'nominalPayloadMass'),'CBFInstall:OldInit','INIT is missing model-source flags.');
text=fileread(fullfile(scheme,'CBF_REAL_SCHEME_JOINT_SAMPLED_DATA.m'));
assert(contains(text,'info.modelSource=sourceInfo')&&contains(text,'info.certificateState19'),'CBFInstall:OldAdapter','Adapter lacks model-source diagnostics.');
CBF_REAL_JOINT_SD_MODEL_SOURCE('selftest');
CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS('selftest');
CBF_REAL_JOINT_SAMPLED_DATA_SELFTEST(); % regenerates all three functions
for name={'CBF_REAL_JOINT_SD_FILTER','CBF_REAL_JOINT_SD_HLC_RESIDUAL','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS'}
 n=name{1};gen=fullfile(src,'GENERATED');checkPath(n,gen);
 expected=strrep(fileread(fullfile(src,[n '_SOURCE.m'])),[n '_SOURCE'],n);
 actual=fileread(fullfile(gen,[n '.m']));
 assert(strcmp(strrep(expected,char(13),''),strrep(actual,char(13),'')),'CBFInstall:GeneratedMismatch','Generated mismatch: %s',n);
end
fprintf('\n[CBF INSTALL] PATH / SOURCE / GENERATED / SELFTEST PASS\n');
fprintf('CBF runtime-only patch: no EKF or plant configuration changes.\n');
fprintf('Start mainGUI; confirm [CBF JOINT SD SOURCE] and save the new log manually.\n');
end
function checkPath(name,folder)
expected=fullfile(folder,[name '.m']);found=which(name);
assert(isfile(expected),'CBFInstall:Missing','Missing %s',expected);
assert(~isempty(found)&&strcmp(canonical(found),canonical(expected)),'CBFInstall:Shadowed','%s resolves to %s; expected %s',name,found,expected);
fprintf('[CBF INSTALL] %s -> %s\n',name,found);
end
function p=canonical(p)
p=char(p);p=strrep(p,'/',filesep);p=strrep(p,'\',filesep);
if ispc,p=lower(p);end
end
