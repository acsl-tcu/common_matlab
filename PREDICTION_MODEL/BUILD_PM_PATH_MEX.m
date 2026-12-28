function BUILD_PM_PATH_MEX
% 既存MEXを上書きしない。
f=fileparts(mfilename('fullpath'));
mex('-R2018a','-outdir',f,fullfile(f,'PM_PATH_MEX.cpp'));
end
