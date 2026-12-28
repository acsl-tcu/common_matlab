function BUILD_PM_INPUT_MODELS_MEX
f=fileparts(mfilename('fullpath'));
mex('-R2018a','-outdir',f,fullfile(f,'PM_INPUT_MODELS_MEX.cpp'));
end
