function BUILD_PM_RHS_COMPARE_MEX
% 現在の検索パスからソースを取得し、同じ場所にMEXを生成する。
src=which('PM_RHS_COMPARE_MEX.cpp');
assert(~isempty(src),'PM_RHS_COMPARE_MEX.cpp が検索パスにありません');
mex('-R2018a','-outdir',fileparts(src),src);
end
