function BUILD_PM_MEX
% 管理者権限不要。配置先にMEXバイナリを生成する。
f=fileparts(mfilename('fullpath'));
mex('-R2018a','-outdir',f,fullfile(f,'PM_PREDICT_MEX.cpp'));
end
