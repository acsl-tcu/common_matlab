function ok=CBF_ARPI_GENERATED_CURRENT(root)
% Exact generated source/binary contract. No numerical bank cache search here.
ok=false;gd=fullfile(root,'GENERATED');f=fullfile(gd,'CBF_ARPI_GENERATED_MANIFEST.mat');
if ~isfile(f),return;end
try
 m=load(f);fields={'schemaVersion','sourceSignature','matlabRelease','mexExtension','mexHash','coeffHash','d1Hash','stopHash','inputHash','guideHash','runtimeHash','pythonCommand'};
 if ~all(isfield(m,fields))||~isequal(m.schemaVersion,6)||~strcmp(m.matlabRelease,version('-release'))||~strcmp(m.mexExtension,mexext),return;end
 names={['CBF_ARPI_GATE_MEX.',mexext],'CBF_ARPI_HLC_COEFFICIENTS.m',['CBF_ARPI_D1_MEX.',mexext],['CBF_ARPI_STOP3D_MEX.',mexext],['CBF_ARPI_INPUT_SELECTION_MEX.',mexext],['CBF_ARPI_TRAJECTORY_GUIDANCE_MEX.',mexext],['CBF_ARPI_RUNTIME_KERNEL_MEX.',mexext]};
 hashes={m.mexHash,m.coeffHash,m.d1Hash,m.stopHash,m.inputHash,m.guideHash,m.runtimeHash};
 for i=1:numel(names)
  p=fullfile(gd,names{i});if ~isfile(p)||~strcmp(hashes{i},CBF_ARPI_FILE_HASH(p)),return;end
 end
 ok=isequal(m.sourceSignature,CBF_ARPI_SOURCE_SIGNATURE(root));
catch
 ok=false; % Invalid or partially published generation must never be used.
end
end
