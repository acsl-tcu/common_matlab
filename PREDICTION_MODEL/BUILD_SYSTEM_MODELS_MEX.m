function BUILD_SYSTEM_MODELS_MEX
% 既存パス設定を変更せず3個のMEXをビルド。
f=fullfile(fileparts(mfilename('fullpath')),'MEX');
names={'PM_FULL_MODEL_MEX','PM_INPUT_MODELS_MEX','PM_HLC_MODELS_MEX'};
for i=1:numel(names)
 mex('-R2018a','-outdir',f,fullfile(f,[names{i} '.cpp']));
end
end
