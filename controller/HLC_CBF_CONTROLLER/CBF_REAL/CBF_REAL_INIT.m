function cfg = CBF_REAL_INIT(cbfId,hlcParam,varargin)
% CBF_REAL_INIT  飛行開始時にCBF方式を1つだけ確定する。
%
%   cbfId = 0 : CBFを使用しない（従来HLCと同じ入力制限）
%   cbfId = 1 : 機体球・吊り荷球・紐楕円体 + 実入力4変数同時最適化
%   cbfId = 2 : 3D attitude-dependent cable ellipsoid only, tauX/tauY adjusted
%   cbfId = 3 : Liu-2026 CT-4 HOCBF, dynamic thrust extension + XY torques (Sim only)
%
%   cbfId = 4 : JOINT_ZOH_INVARIANCE_A (opt-in simulation)
%   cbfId = 5 : JOINT_ZOH_INVARIANCE_D1 (opt-in simulation)
%   cbfId = 6 : JOINT_SAMPLED_DATA_A (new common sampled-data certificate)
%   cbfId = 7 : JOINT_SAMPLED_DATA_D1 (new common sampled-data certificate)
%
%   cbfId = 8 : Legacy RPI, A/D1 selected in CBF_RPI_INIT
%   cbfId = 9 : Adaptive mass RPI, A/D1 selected in CBF_ARPI_INIT
% 方式固有設定は各生成器フォルダの INIT、数式と実行処理は既存 SCHEMES が管理。
% 01 uses analytic ZOH jets only; prior experimental HOCBF and joint filter
% are NOT called. No dynamic thrust extension is used.
% 飛行中にこの関数を呼び直さない。初期化時以外はパス変更しない。
if nargin < 1 || isempty(cbfId)
    cbfId=0;
end
validateattributes(cbfId,{'numeric'}, ...
    {'scalar','integer','nonnegative','finite'});
validateattributes(hlcParam.dt,{'numeric'}, ...
    {'scalar','real','finite','positive'});

cfg=struct('cbfId',double(cbfId),'dt',double(hlcParam.dt), ...
    'failurePolicy','stop','lifecycleFcn',[],'sourceTemplateGenerated',false,'requiredSource',{{}},'executeInSource',false,'legacyRpiReferenceTrial',false,'referenceFcn',[],'staticSceneRequired',false); % Generic HLC policy; each scheme may configure it
if cbfId==0
    cfg.name='OFF_NOMINAL_HLC';
    cfg.inputProfileKind='ZOH';cfg.cbfEnabled=false;cfg.executeFcn='';
    fprintf('[CBF REAL INIT] id=0 OFF (nominal HLC + original clipping)\n');
    return
end

classDir = fileparts(fileparts(mfilename('fullpath')));
cbfDir = fullfile(classDir,'CBF_REAL');
schemeDir = fullfile(cbfDir,'SCHEMES');

% CBF_GENERATORはこのclassと別場所にあるので、初期化時に1度探す。
ancestor = cbfDir;
generatorRoot='';
for depth=1:9
    locations={fullfile(ancestor,'CBF_GENERATOR'), ...
        fullfile(ancestor,'model','substance','CBF_GENERATOR'), ...
        fullfile(ancestor,'substance','CBF_GENERATOR')};
    for j=1:numel(locations)
        if isfile(fullfile(locations{j},'COMMON','CBF_COMMON_MODEL.m'))
            generatorRoot=locations{j};
            break
        end
    end
    if ~isempty(generatorRoot),break;end
    parent=fileparts(ancestor);
    if strcmp(parent,ancestor),break;end
    ancestor=parent;
end
if isempty(generatorRoot)
    error('CBFReal:GeneratorMissing', ...
        'Cannot find CBF_GENERATOR under common_matlab from %s',cbfDir);
end

% New RPI schemes own their own generated MEX/data and lifecycle.
if cbfId==8
    assert(numel(varargin)==3,'CBFRPI:PrepareArguments','The RPI preparation requires the expected arguments.');
    sourceDir=fullfile(generatorRoot,'REAL','ROBUST_POSITIVE_INVARIANCE');
    assert(isfolder(sourceDir),'CBFRPI:SourceMissing','The RPI source folder is missing.');
    addpath(cbfDir,sourceDir,'-begin');
    cfg=CBF_RPI_INIT(cfg,hlcParam,varargin{1},varargin{2},varargin{3});
    cfg.generatorRoot=generatorRoot;return
end
if cbfId==9
    assert(numel(varargin)==3,'CBFARPI:PrepareArguments','Mode 9 requires agent and physical parameters.');
    sourceDir=fullfile(generatorRoot,'REAL','ADAPTIVE_ROBUST_POSITIVE_INVARIANCE');
    addpath(cbfDir,sourceDir,'-begin');
    cfg=CBF_ARPI_INIT(cfg,hlcParam,varargin{1},varargin{2},varargin{3});
    cfg.generatorRoot=generatorRoot;return
end

% One registration line per scheme. Config and generated requirements belong to it.
switch cbfId
    case 1, folder='HOCBF_ZOH_THRUST'; initName='CBF_REAL_ZOH_INIT';
    case 2, folder='XY'; initName='CBF_REAL_XY_INIT';
    case 3, folder='HOCBF_D2T_OBSTACLE_3D'; initName='CBF_REAL_D2T_INIT';
    case {4,5}, folder='JOINT_ZOH_INVARIANCE'; initName='CBF_REAL_JOINT_ZOH_INVARIANCE_INIT';
    case {6,7}, folder='JOINT_SAMPLED_DATA'; initName='CBF_REAL_JOINT_SAMPLED_DATA_INIT';
    otherwise, error('CBFReal:UnknownCBF','Unknown cbfId=%d.',cbfId);
end
sourceDir=fullfile(generatorRoot,'REAL',folder);
commonDir=fullfile(generatorRoot,'COMMON');generatedDir=fullfile(sourceDir,'GENERATED');
assert(isfolder(sourceDir)&&isfolder(generatedDir),'CBFReal:NotGenerated','Missing scheme or GENERATED folder: %s',sourceDir);
addpath(cbfDir,schemeDir,sourceDir,commonDir,generatedDir,'-begin');
if ismember(cbfId,[6 7])
    assert(numel(varargin)==3,'CBFJointSD:PrepareArguments','ID6/7 require the agent for explicit model-source selection.');
    cfg.schemeOptions=varargin{2};
end
check_file(initName,sourceDir);cfg=feval(initName,cfg);
if isfield(cfg,'jointZoh')
    % Input box from the existing physical HLC source, once at initialization.
    h=fileread(fullfile(classDir,'@HLC_SUSPENDED_LOAD_CBF_REAL','HLC_SUSPENDED_LOAD_CBF_REAL.m'));
    cfg.jointZoh.inputLowerBound=readHlcInputBound(h,'low');cfg.jointZoh.inputUpperBound=readHlcInputBound(h,'high');
    if ~ismember(cbfId,[6 7]),assert(all(cfg.jointZoh.inputLowerBound==[0;-1;-1;-1])&&all(cfg.jointZoh.inputUpperBound==[20;1;1;1]),'CBFJointZOH:DispatchBoundsMismatch','The configured bounds differ from the dispatch bounds.');end
    cfg.jointZoh.hlcGains=struct('F1',hlcParam.F1,'F2',hlcParam.F2,'F3',hlcParam.F3,'F4',hlcParam.F4);
end
[~,fn]=fileparts(cfg.schemeFile);
executeDir=schemeDir;if cfg.executeInSource,executeDir=sourceDir;end
check_file(fn,executeDir);cfg.executeFcn=str2func(fn);
for k=1:numel(cfg.requiredGenerated)
    [~,fn]=fileparts(cfg.requiredGenerated{k});check_file(fn,generatedDir);
    % ID3 uses source-template generation. Detect old generated copies at INIT only.
    if cfg.sourceTemplateGenerated
        source=fullfile(sourceDir,[fn '_SOURCE.m']);assert(isfile(source),'CBFReal:MissingSource','%s',source);
        expected=strrep(fileread(source),[fn '_SOURCE'],fn);actual=fileread(fullfile(generatedDir,[fn '.m']));
        assert(strcmp(strrep(expected,char(13),''),strrep(actual,char(13),'')),'CBFReal:GeneratedMismatch','Run matching generate for %s',fn);
    end
end
for k=1:numel(cfg.requiredSource)
    [~,fn]=fileparts(cfg.requiredSource{k});check_file(fn,sourceDir);
end
if ~isempty(cfg.lifecycleFcn)
    assert(isa(cfg.lifecycleFcn,'function_handle'),'CBFReal:LifecycleRegistration','The lifecycle callback must be a function handle.');
    check_file(func2str(cfg.lifecycleFcn),sourceDir);
end
if ismember(cbfId,[6 7])
    % Prepare only parameter-dependent numeric data, before GUI preview/flight.
    [physicalParameters,massSource]=CBF_REAL_JOINT_SD_MODEL_SOURCE('init',varargin{3},varargin{1},cfg.jointZoh);
    cfg.jointZoh.massSource=massSource;
    cfg.jointSampledDataInitialContext=CBF_REAL_JOINT_SD_FILTER('prepare',physicalParameters,cfg.jointZoh);
    fprintf('[CBF JOINT SD SOURCE] trueState=%d truePayloadMass=%d massSource=%s fixedNominalMass=%.9g kg\n', ...
        cfg.jointZoh.useTrueState,cfg.jointZoh.useTruePayloadMass,massSource,physicalParameters(6));
    cfg.jointSampledDataContext=cfg.jointSampledDataInitialContext;
end
cfg.generatorRoot=generatorRoot;cfg.cbfEnabled=true;
fprintf('[CBF REAL INIT] id=%d %s / dt=%.6g s\n',cfg.cbfId,cfg.name,cfg.dt);
end
function check_file(fn,folder)
wanted=fullfile(folder,[fn '.m']);found=which(fn);
assert(isfile(wanted),'CBFReal:NotGenerated','Missing %s',wanted);
a=strrep(char(found),'/',filesep);b=strrep(char(wanted),'/',filesep);
if ispc,ok=strcmpi(a,b);else,ok=strcmp(a,b);end
assert(ok,'CBFReal:PathShadowed','%s -> %s; expected %s',fn,found,wanted);
end

function inputBound=readHlcInputBound(sourceText,boundName)
matchedTokens=regexp(sourceText,['(?m)^\s*' boundName '\s*=\s*\[([^\]]+)\]'],'tokens');
assert(numel(matchedTokens)==1,'CBFJointZOH:InputBoundsSource','The physical input bounds could not be read from the source.');inputBound=sscanf(strrep(matchedTokens{1}{1},';',' '),'%f');assert(numel(inputBound)==4&&all(isfinite(inputBound)),'CBFJointZOH:InputBoundsSource','The physical input bounds could not be read from the source.');
end
