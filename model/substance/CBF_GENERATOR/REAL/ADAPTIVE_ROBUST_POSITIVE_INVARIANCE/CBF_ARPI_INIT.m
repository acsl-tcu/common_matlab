function cfg=CBF_ARPI_INIT(cfg,hlcParam,raw,opts,agent)
% Mode 9 user settings (A/D1 switch here, not in Sim).
inputSelection=2; % 1=A, 2=D1
explicitPassageGuide=false; % no fixed-direction passage guide
localEscapeEnabled=true; % A: only when existing motion correction stalls
% Performance detector thresholds (not safety limits). User-tunable, no axis.
escapeOptions=struct('dwellSeconds',1,'speedThreshold',.08,'positionThreshold',.5);
stateSource='ESTIMATE'; % SIM_TRUTH only for isolation; no truth mass selection
initialMassErrorBound=0.005; % kg: explicit conditional SIM assumption, not EKF proof
minimumAdmissionSeconds=1.5;
assert(cfg.cbfId==9&&ismember(inputSelection,[1 2]),'CBFARPI:Selection','Select A or D1.');
assert(isa(agent.plant,'MODEL_CLASS')&&strcmp(func2str(agent.plant.method),'with_load_model_euler_for_HL'), ...
 'CBFARPI:SimulationOnly','Original suspended-load SIM plant required.');
assert(isfield(opts,'sensorRadiusM'),'CBFARPI:Sensor','Common sensor radius required.');
raw=double(raw(:));[design,settings]=CBF_ARPI_DESIGN_SETTINGS(raw,cfg.dt,hlcParam,opts.sensorRadiusM);
assert(isequal(hlcParam.F2(:),hlcParam.F3(:)),'CBFARPI:Gains','D1 requires equal xy gains.');
root=fileparts(mfilename('fullpath'));gd=fullfile(root,'GENERATED');
file=fullfile(gd,'CBF_ARPI_GENERATED_MANIFEST.mat');mexfile=fullfile(gd,['CBF_ARPI_GATE_MEX.',mexext]);
coeffFile=fullfile(gd,'CBF_ARPI_HLC_COEFFICIENTS.m');
d1File=fullfile(gd,['CBF_ARPI_D1_MEX.',mexext]);stopFile=fullfile(gd,['CBF_ARPI_STOP3D_MEX.',mexext]);
assert(isfile(file)&&isfile(mexfile)&&isfile(coeffFile)&&isfile(d1File)&&isfile(stopFile),'CBFARPI:NotGenerated', ...
 'Run generate_CBF_REAL_ADAPTIVE_RPI first (parameter-independent code generation).');
manifest=load(file);
assert(isfield(manifest,'schemaVersion')&&manifest.schemaVersion==4&&isfield(manifest,'d1Hash')&&isfield(manifest,'stopHash')&&strcmp(manifest.stopHash,CBF_ARPI_FILE_HASH(stopFile))&& ...
 isequal(manifest.sourceSignature,CBF_ARPI_SOURCE_SIGNATURE(root))&& ...
 strcmp(manifest.d1Hash,CBF_ARPI_FILE_HASH(d1File))&&strcmp(manifest.mexHash,CBF_ARPI_FILE_HASH(mexfile))&&strcmp(manifest.coeffHash,CBF_ARPI_FILE_HASH(coeffFile))&& ...
 strcmp(manifest.matlabRelease,version('-release'))&&strcmp(manifest.mexExtension,mexext), ...
 'CBFARPI:StaleGenerated','Regenerate changed sources or MEX.');
addpath(gd,'-begin');rehash;
assert(strcmpi(strrep(which('CBF_ARPI_GATE_MEX'),'\','/'),strrep(mexfile,'\','/'))&&strcmpi(strrep(which('CBF_ARPI_HLC_COEFFICIENTS'),'\','/'),strrep(coeffFile,'\','/')), ...
 'CBFARPI:PathShadow','Generated MEX or coefficients shadowed.');
assert(strcmpi(strrep(which('CBF_ARPI_D1_MEX'),'\','/'),strrep(d1File,'\','/')),'CBFARPI:D1Path','Native D1 MEX shadowed.');
% Run even on a numerical-bank cache hit. No obstacle or route knowledge.
assert(strcmpi(strrep(which('CBF_ARPI_STOP3D_MEX'),'\','/'),strrep(stopFile,'\','/')),'CBFARPI:StopPath','Native stop MEX shadowed.');
CBF_ARPI_D1_PREFLIGHT(design,raw(6),hlcParam);
CBF_ARPI_STOP3D_PREFLIGHT();
q=CBF_ARPI_RUNTIME_BANK(root,design,settings,hlcParam,manifest);
CBF_ARPI_SCREEN_PREFLIGHT(q.banks);
assert(q.conditionalNumericalOnly&&~q.deployable&&isequaln(q.design,design)&&isequaln(q.settings,settings), ...
 'CBFARPI:DesignMismatch','The numerical bank does not match current Sim parameters.');
assert(~isempty(q.banks)&&all(cellfun(@(b)~isempty(b.C)&&all(cellfun(@(c)CBF_ARPI_JOINT_PARAMETER_MATCH(c,design),b.C)),q.banks)), ...
 'CBFARPI:Bank','No audited generated common tubes.');
assert(ismember(string(stateSource),["ESTIMATE","SIM_TRUTH"])&&isfinite(initialMassErrorBound)&&initialMassErrorBound>=0, ...
 'CBFARPI:InitialEvidence','Invalid state or mass evidence settings.');
cfg.name='ADAPTIVE_RPI_A';if inputSelection==2,cfg.name='ADAPTIVE_RPI_D1';end
cfg.cbfEnabled=true;cfg.inputProfileKind='ZOH';cfg.failurePolicy='stop';
cfg.executeFcn=@CBF_ARPI_SCHEME;cfg.lifecycleFcn=@CBF_ARPI_LIFECYCLE;cfg.referenceFcn=@CBF_ARPI_REFERENCE;
cfg.privateInfoFields={'pendingSession','pendingToken'};cfg.acceptNonfiniteNominal=true;
cfg.schemeFile='CBF_ARPI_SCHEME.m';cfg.staticSceneRequired=true;
cfg.allowedTrajectoryMethods=["NONE","ADAPTIVE_RPI_LAYER_DECOUPLED"];
cfg.trajectoryGeometryProvider='RPI_CERTIFIED_COVERS';cfg.rpiParts=design.parts;cfg.trajectoryPacketFcn=@CBF_ARPI_HOLD_PACKET;
cfg.arpi=struct('design',design,'settings',settings,'banks',{q.banks},'mode',inputSelection, ...
 'explicitPassageGuide',explicitPassageGuide,'localEscapeEnabled',localEscapeEnabled,'escapeOptions',escapeOptions,'stateSource',stateSource,'massError',initialMassErrorBound,'minTicks',ceil(minimumAdmissionSeconds/cfg.dt), ...
 'F1',hlcParam.F1,'F2',hlcParam.F2,'F4',hlcParam.F4);
% Warm actual numerical call paths on synthetic disposable data, not the flight.
cfg.arpi.warmup=CBF_ARPI_RUNTIME_WARMUP(cfg.arpi,raw(6));
cfg.arpiSession=[];cfg.arpiBase=[];cfg.arpiIssued=[];cfg.arpiPrevious=[];
% Original state projection, same as legacy mode 8, installed once.
CBF_ARPI_INSTALL_STATE_PROJECTION(agent);
fprintf('[CBF ADAPTIVE RPI] mode 9 %s / %d audited groups / sensor %.3g m / mass rate %.4g kg/s / conditional SIM only\n',cfg.name,numel(q.banks),design.sensorRadius,settings.massRate);
end
