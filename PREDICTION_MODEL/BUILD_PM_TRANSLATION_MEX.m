function BUILD_PM_TRANSLATION_MEX
% 明示的なビルドのみ。検索パス・カレントフォルダを変更しない。
f=fileparts(mfilename('fullpath'));
mex('-R2018a','-outdir',f,fullfile(f,'PM_TRANSLATION_MEX.cpp'));
end
