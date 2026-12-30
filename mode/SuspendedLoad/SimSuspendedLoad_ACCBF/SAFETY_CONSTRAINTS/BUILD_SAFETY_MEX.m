function BUILD_SAFETY_MEX()
% 既存パスを変更せず、MEXを同じフォルダに生成する。
f=fullfile(fileparts(mfilename('fullpath')),'MEX');
mex('-R2018a','-outdir',f,fullfile(f,'SAFETY_FIXED_JETS_MEX.cpp'));
mex('-R2018a','-outdir',f,fullfile(f,'SAFETY_PAIR_MEX.cpp'));
mex('-R2018a','-outdir',f,fullfile(f,'SAFETY_AFFINE_ROWS_MEX.cpp'));
end
