function info=CBF_ARPI_BUILD_MEX(outDir)
% Optional native kernel. Build outside flight; no MATLAB Coder required.
root=fileparts(mfilename('fullpath'));old=pwd;cl=onCleanup(@()cd(old));cd(root);
if nargin<1,outDir=fullfile(root,'GENERATED');end
if ~isfolder(outDir),mkdir(outDir);end
clear CBF_ARPI_GATE_MEX
addpath(outDir,'-begin');pathCleanup=onCleanup(@()rmpath(outDir));
info=struct('available',false,'message','','mexext',mexext);
try
 mex('-R2017b','-O','CBF_ARPI_GATE_MEX.cpp','-outdir',outDir);
 rehash;assert(exist('CBF_ARPI_GATE_MEX','file')==3,'CBF:RpiMexBuild','MEX binary not found');
 % Smoke test before selecting backend. Full bank checks follow in qualify.
 d=CBF_ARPI_GATE_MEX(zeros(4,1),zeros(16,1),zeros(16,4),zeros(16,1),0,zeros(16,16,9),ones(16,1),zeros(2,1),zeros(2,4),zeros(2,1));
 assert(abs(CBF_ARPI_GATE_MEX(0,[2,0,0,0],0,zeros(4,1),[1;0;0;0])-(1-1e-7)/2)<1e-12,'CBF:RpiMexBuild','Ray smoke test failed');
 assert(isequal(d,[1;1]),'CBF:RpiMexBuild','Smoke test failed');
 info.available=true;info.message='Compiled and smoke-tested';
catch ME
 info.message=getReport(ME,'extended','hyperlinks','off');
end
disp(info);
end
