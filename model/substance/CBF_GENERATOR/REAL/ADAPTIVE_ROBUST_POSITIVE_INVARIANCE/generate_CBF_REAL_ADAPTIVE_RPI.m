function report=generate_CBF_REAL_ADAPTIVE_RPI(pythonCommand)
% Mode 9: generate parameter-independent executable code only.
% The actual Sim parameters are read by CBF_ARPI_INIT. Numerical RPI banks
% are synthesized/audited before flight, never at a control tick.
if nargin<1||isempty(pythonCommand),pythonCommand='python';end
assert((ischar(pythonCommand)&&isrow(pythonCommand))||(isstring(pythonCommand)&&isscalar(pythonCommand)), ...
 'CBFARPI:Python','Specify the Python executable (not a shell command).');
pythonCommand=char(pythonCommand);
assert(~isempty(strtrim(pythonCommand))&&~any(ismember(pythonCommand,[char(34),char(10),char(13)])), ...
 'CBFARPI:Python','Invalid Python executable.');
here=fileparts(mfilename('fullpath'));
oldpath=path;restorePath=onCleanup(@()path(oldpath));addpath(here,'-begin');
stage=tempname(here);mkdir(stage);cl=onCleanup(@()cleanupStage(stage));
% Validated parametric D1 expression: no vehicle, gains or mass substituted.
fn=fullfile(stage,'CBF_ARPI_HLC_COEFFICIENTS.m');
txt=fileread(fullfile(here,'CBF_ARPI_HLC_COEFFICIENTS_SOURCE.m'));
txt=strrep(txt,'CBF_ARPI_HLC_COEFFICIENTS_SOURCE','CBF_ARPI_HLC_COEFFICIENTS');
fid=fopen(fn,'w');assert(fid>=0,'CBFARPI:IO','Cannot write %s',fn);
fwrite(fid,txt,'char');fclose(fid);
% Exact source/header binding. Regenerate the header if the DAG changes.
header=fileread(fullfile(here,'CBF_ARPI_D1_CORE.hpp'));
expected=regexp(header,'Source SHA256: ([0-9a-f]{64})','tokens','once');
assert(~isempty(expected)&&strcmp(expected{1},CBF_ARPI_FILE_HASH(fullfile(here,'CBF_ARPI_HLC_COEFFICIENTS_SOURCE.m'))), ...
 'CBFARPI:D1Source','Native coefficient DAG does not match MATLAB source.');
info=CBF_ARPI_BUILD_MEX(stage);
assert(info.available,'CBFARPI:Mex','%s',info.message);
clear CBF_ARPI_D1_MEX CBF_ARPI_HLC_COEFFICIENTS CBF_ARPI_STOP3D_MEX
mex('-R2017b','-O',fullfile(here,'CBF_ARPI_D1_MEX.cpp'),'-outdir',stage);
mex('-R2017b','-O',fullfile(here,'CBF_ARPI_STOP3D_MEX.cpp'),'-outdir',stage);
CBF_ARPI_BUILD_NATIVE_KERNELS(here,stage);
CBF_ARPI_BUILD_RUNTIME_KERNEL(here,stage);
addpath(stage,'-begin');rehash;
CBF_ARPI_NATIVE_PREFLIGHT(stage);
CBF_ARPI_RUNTIME_PREFLIGHT(stage);
assert(strcmpi(strrep(which('CBF_ARPI_D1_MEX'),'\','/'),strrep(fullfile(stage,['CBF_ARPI_D1_MEX.',mexext]),'\','/'))&& ...
 strcmpi(strrep(which('CBF_ARPI_HLC_COEFFICIENTS'),'\','/'),strrep(fn,'\','/')),'CBFARPI:D1Path','Build path shadow.');
CBF_ARPI_D1_PREFLIGHT();
assert(strcmpi(strrep(which('CBF_ARPI_STOP3D_MEX'),'\','/'),strrep(fullfile(stage,['CBF_ARPI_STOP3D_MEX.',mexext]),'\','/')),'CBFARPI:StopPath','Build path shadow.');
CBF_ARPI_STOP3D_PREFLIGHT();
rmpath(stage);
stopName=['CBF_ARPI_STOP3D_MEX.',mexext];stopHash=CBF_ARPI_FILE_HASH(fullfile(stage,stopName));
d1Name=['CBF_ARPI_D1_MEX.',mexext];d1Hash=CBF_ARPI_FILE_HASH(fullfile(stage,d1Name));
sourceSignature=CBF_ARPI_SOURCE_SIGNATURE(here);
mexName=['CBF_ARPI_GATE_MEX.',mexext];
mexHash=CBF_ARPI_FILE_HASH(fullfile(stage,mexName));
coeffHash=CBF_ARPI_FILE_HASH(fn);
matlabRelease=version('-release');mexExtension=mexext;schemaVersion=6;
inputName=['CBF_ARPI_INPUT_SELECTION_MEX.',mexext];guideName=['CBF_ARPI_TRAJECTORY_GUIDANCE_MEX.',mexext];
inputHash=CBF_ARPI_FILE_HASH(fullfile(stage,inputName));guideHash=CBF_ARPI_FILE_HASH(fullfile(stage,guideName));
runtimeName=['CBF_ARPI_RUNTIME_KERNEL_MEX.',mexext];runtimeHash=CBF_ARPI_FILE_HASH(fullfile(stage,runtimeName));
save(fullfile(stage,'CBF_ARPI_GENERATED_MANIFEST.mat'),'sourceSignature','mexHash','coeffHash','d1Hash','stopHash', ...
 'matlabRelease','mexExtension','schemaVersion','pythonCommand','inputHash','guideHash','runtimeHash');
% Publish manifest last. Init rejects an interrupted mixed publication.
clear CBF_ARPI_GATE_MEX CBF_ARPI_HLC_COEFFICIENTS CBF_ARPI_D1_MEX CBF_ARPI_STOP3D_MEX CBF_ARPI_INPUT_SELECTION_MEX CBF_ARPI_TRAJECTORY_GUIDANCE_MEX CBF_ARPI_RUNTIME_KERNEL_MEX
out=fullfile(here,'GENERATED');if ~isfolder(out),mkdir(out);end
files={mexName,d1Name,stopName,inputName,guideName,runtimeName,'CBF_ARPI_HLC_COEFFICIENTS.m','CBF_ARPI_GENERATED_MANIFEST.mat'};
for k=1:numel(files)
 [ok,msg]=copyfile(fullfile(stage,files{k}),out,'f');
 assert(ok,'CBFARPI:Publish','%s',msg);
end
report=struct('generated',true,'mexAvailable',true,'parameterIndependent',true, ...
 'runtimeBankPrepared',false,'folder',out,'pythonCommand',pythonCommand);
disp(report);
fprintf('[ARPI Generate] Code generated. Numerical banks are prepared at Sim Init.\n');
end
function cleanupStage(stage)
if isfolder(stage),rmdir(stage,'s');end
end
