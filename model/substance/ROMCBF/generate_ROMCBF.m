function report=generate_ROMCBF()
% 添付の生成方式と同様に、実行コードだけをステージング生成する。
% 機体値、質量、HLCゲイン、障害物、証明銀行は読み込まない。
here=fileparts(mfilename('fullpath'));
oldpath=path;oldpwd=pwd;restore=onCleanup(@()restoreEnv(oldpath,oldpwd)); %#ok<NASGU>
addpath(here,'-begin');stage=tempname(here);mkdir(stage);clean=onCleanup(@()cleanupStage(stage)); %#ok<NASGU>
cd(stage);
cfg=coder.config('mex');cfg.TargetLang='C++';
cfg.CustomInclude={here};
cfg.CustomSource={fullfile(here,'ROMCBF170.cpp'),fullfile(here,'mean167.cpp'), ...
    fullfile(here,'geometry167.cpp'),fullfile(here,'hlc167.cpp')};
cfg.EnableDynamicMemoryAllocation=false;
args={int32(0),zeros(81,1),zeros(24,1),zeros(6,1),zeros(2,1),zeros(12,64),int32(0), ...
    zeros(9,1),zeros(16,1),zeros(19,1),zeros(28,1),zeros(4,1),zeros(4,1),zeros(24,1), ...
    int32(0),zeros(4,24),int32(0),zeros(53,256),int32(0),zeros(195,1)};
codegen -config cfg ROMCBF_step -args args -o ROMCBF_step_mex -report
name=['ROMCBF_step_mex.',mexext];assert(isfile(fullfile(stage,name)),'MEX生成失敗');
% パラメータ非依存manifest。Flight初期化時に別途数値認証。
addpath(stage,'-begin');rehash;
assert(strcmpi(which('ROMCBF_step_mex'),fullfile(stage,name)),'MEXパス競合');
assert(ROMCBF_step_mex(int32(-1),args{2:end})==-1,'MEX入口の照合失敗');
clear ROMCBF_step_mex
rmpath(stage);
schemaVersion=170;matlabRelease=version('-release');mexExtension=mexext;
sourceSignature=ROMCBF_SOURCE_SIGNATURE(here);mexHash=ROMCBF_FILE_HASH(fullfile(stage,name));
save(fullfile(stage,'ROMCBF_GENERATED_MANIFEST.mat'),'schemaVersion','matlabRelease','mexExtension','sourceSignature','mexHash');
clear ROMCBF_step_mex
cd(here);out=fullfile(here,'GENERATED');if ~isfolder(out),mkdir(out);end
[ok,msg]=copyfile(fullfile(stage,name),out,'f');assert(ok,msg);
[ok,msg]=copyfile(fullfile(stage,'ROMCBF_GENERATED_MANIFEST.mat'),out,'f');assert(ok,msg);
report=struct('generated',true,'parameterIndependent',true,'runtimeBankPrepared',false,'folder',out);
disp(report)
end
function restoreEnv(p,d)
cd(d);path(p);
end
function cleanupStage(stage)
if isfolder(stage),rmdir(stage,'s');end
end
