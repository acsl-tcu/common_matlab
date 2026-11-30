%% Initialize settings
% set path
clear all
cf = pwd;

if contains(mfilename('fullpath'), "mainGUI")
    cd(fileparts(mfilename('fullpath')));
else
    tmp = matlab.desktop.editor.getActive;
    cd(fileparts(tmp.Filename));
end

[~, tmp] = regexp(genpath('.'), '\.\\\.git.*?;', 'match', 'split');
cellfun(@(xx) addpath(xx), tmp, 'UniformOutput', false);
addpath(pwd, '-begin'); % select this repository's @SimExp class
close all hidden; clear; clear classes; rehash; clc;
userpath('clear');
%%
% each method's arguments : app.time,app.cha,app.logger,app.env,app.agent,i
clc
SimBaseMode = ["SimNMPC","SimHL_MPC","SimSuspendedLoad","SimVoronoi", ...
    "SimHL","SimPointMass", "SimVehicle", "SimSuspendedLoad", ...
    "SimFHL", "SimFHL_Servo", "SimLiDAR", "SimFT", ...
    "SimMPC_Koopman_komatsu", "SimMPC_KMC_kyo","SimKQ_LMPC","SimKQ_LMPC_EDMD"];
ExpBaseMode = ["ExpHL_MPC","ExpSuspendedLoad","ExpSuspendedLoadCoop","ExpTestMotiveConnection", "ExpHL", "ExpFHL", "ExpFHL_Servo", "ExpFT", "ExpEL", "ExpMPC_Koopman","ExpMPC_Koopman_kyo","ExpKQ_LMPC","ExpKQ_LMPC_EDMD"];

Setting.fDebug = 1; % 1: active : for debug function
Setting.PInterval = 0.6; % sec : poling interval for emergency stop
Setting.trajectory_seed = 1; % seed for SimHL's spline reference
Setting.fAutoSimulation = true; % automatically run and save simulation trials
Setting.nAutoTrials = 1; % number of trials (seed increments for each trial)


Setting.mode = SimBaseMode(5); % SimHL
% Setting.mode = SimBaseMode(15); % SimFHL

% Setting.mode = ExpBaseMode(5); % Exp
% Setting.mode = ExpBaseMode(13); % Exp
if contains(Setting.mode,"Exp")
    Setting.fExp = 1;
else
    Setting.fExp = 0;
end
app = SimExp(Setting);

% Experiments always use the manual Start/key controls.
if ~Setting.fExp && startsWith(string(Setting.mode), "Sim") && Setting.fAutoSimulation
    app.run_auto_trials(Setting.nAutoTrials, string(Setting.mode), ...
        firstSeed=Setting.trajectory_seed);
end
