function BUILD_OBSTACLE_SENSOR_MEX()
% mex -setup C++ を事前に実行する。検索パスは変更しない。
f=fileparts(mfilename('fullpath'));
mex('-R2018a','-outdir',f,fullfile(f,'OBSTACLE_SENSOR_MEX.cpp'));
end
