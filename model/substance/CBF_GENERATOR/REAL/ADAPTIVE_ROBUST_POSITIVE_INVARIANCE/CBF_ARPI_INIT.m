function cfg=CBF_ARPI_INIT(cfg,hlcParam,raw,opts,agent)
% Mode 9 user settings (A/D1 switch here, not in Sim).
inputSelection=2; % 1=A (実入力の修正量), 2=D1 (仮想入力側の修正量)
enableLocalMassTransfer=true; % SIM candidate: observation-boundary local tube transitions
trueMassVariable=false; % legacy setting: used only when massModeSelection=[]
massModeSelection=3; % 1=fixed estimate, 2=variable estimate, 3=fixed SIM truth, 4=variable SIM truth; [] preserves legacy
fixedMassGridRangeKg=[]; % optional fixed-mass generation range [kg]; [] = around nominal mass
variableMassRateKgPerSec=0.004; % true のときの |dmL/dt| 上限 [kg/s]
variableMassRangeKg=[0.12,0.16]; % true のときの全飛行中の物理質量範囲 [kg]
simulateTrueMassVariation=true; % trueMassVariable=true のSIMで真の質量を実際に変化させる。false: 外部の質量モデル用
simMassAmplitudeKg=0.018; % SIM専用：初期真質量からの正弦波振幅 [kg]（推定モードでは制御器に渡さない）
simMassPeriodSeconds=30; % SIM専用：正弦波周期 [s]。2*pi*振幅/周期 <= 変化率上限
useNativeInputSelection=true; % true: A/D1一体型MEXの候補 + 独立MATLAB判定 / false: 従来の入力選択
useConsolidatedRuntimeKernel=true; % SIM比較用: 新しい直接終端判定・質量窓・座標変換のみ切替
useNativeTrajectoryGuidance=true; % true: 軌道修正幾何・五次多項式のMEX / false: 同じ誘導則のMATLAB版
autoGenerateCode=true; % true: MEX/ソースが未生成・不一致ならInitでGenerate / false: 手動Generate要求
pythonExecutable='python'; % OFFLINE数値生成用Python実行ファイル（パスも可）
explicitPassageGuide=false; % 旧固定方向ガイドは使用しない（互換フィールド）
localEscapeEnabled=true; % true: 障害物による進行制限・停滞時の通過支援 / false: 通過支援なし
% Performance detector thresholds (not safety limits). User-tunable, no axis.
escapeOptions=struct('dwellSeconds',1,'speedThreshold',.08,'positionThreshold',.5); % 停滞検出 [s,m/s,m]
escapeOptions.native=useNativeTrajectoryGuidance; % true: MEX / false: MATLAB同一誘導則
escapeOptions.earlyIntervention=true; % true: 障害物由来の進行制限から早期介入 / false: 停滞検出のみ
escapeOptions.reselectOnDetection=true; % true: 横移動中の新規検知で方向再評価 / false: 初回方向維持
escapeOptions.previewPassage=true; % true: 検知済みの近接障害物を連続通過 / false: 現在の連結群のみ
escapeOptions.corridorReturn=true; % true: 局所復帰区間が開けば解除 / false: 障害物後端まで保持
stateSource='SIM_TRUTH'; % ESTIMATE: 推定状態 / SIM_TRUTH: CBF状態真値での切分け専用（HLC状態は従来どおり）
initialMassErrorBound=0.005; % 初期質量推定誤差の仮定 [kg]（EKFによる証明ではない）
minimumAdmissionSeconds=1.5; % 初期に要求する保証時間 [s]（有限保証の場合）
assert(cfg.cbfId==9&&ismember(inputSelection,[1 2]),'CBFARPI:Selection','Select A or D1.');
assert(isa(agent.plant,'MODEL_CLASS')&&strcmp(func2str(agent.plant.method),'with_load_model_euler_for_HL'), ...
 'CBFARPI:SimulationOnly','Original suspended-load SIM plant required.');
assert(isfield(opts,'sensorRadiusM'),'CBFARPI:Sensor','Common sensor radius required.');
raw=double(raw(:));
assert(isempty(massModeSelection)||(isscalar(massModeSelection)&&ismember(massModeSelection,1:4)),'CBFARPI:MassMode','Select 1..4 or [].');
massSource='ESTIMATE';
if ~isempty(massModeSelection)
 trueMassVariable=ismember(massModeSelection,[2 4]);
 if ismember(massModeSelection,[3 4]),massSource='SIM_TRUTH';end
end
if strcmp(massSource,'SIM_TRUTH')
 qp=double(agent.plant.param(:));
 assert(numel(qp)==21&&isfinite(qp(20))&&qp(20)>=0,'CBFARPI:DirectMass','Invalid initial plant mass.');
 raw(6)=qp(20); % generation grid and warmup use the actual initial sample
end
assert(islogical(trueMassVariable)&&isscalar(trueMassVariable)&&islogical(simulateTrueMassVariation)&&isscalar(simulateTrueMassVariation),'CBFARPI:MassMode','Logical flags required.');
massMode=struct('trueMassVariable',trueMassVariable,'massRate',0,'massOperatingRange',[]);
if trueMassVariable,massMode.massRate=variableMassRateKgPerSec;massMode.massOperatingRange=variableMassRangeKg;end
[design,settings]=CBF_ARPI_DESIGN_SETTINGS(raw,cfg.dt,hlcParam,opts.sensorRadiusM,massMode);
settings.localTransfer=trueMassVariable&&enableLocalMassTransfer;
assert(~strcmp(massSource,'SIM_TRUTH')||~trueMassVariable||settings.localTransfer, ...
 'CBFARPI:MassMode','Variable direct mass requires enabled local transfer.');
if ~trueMassVariable&&~isempty(fixedMassGridRangeKg)
 R=double(fixedMassGridRangeKg(:).');top=design.hi(1)/design.g-design.m;
 assert(numel(R)==2&&all(isfinite(R))&&0<=R(1)&&R(1)<R(2)&&R(2)<=top,'CBFARPI:MassGrid','Invalid fixed mass grid range.');
 settings.massGridRange=R;
end
assert(isequal(hlcParam.F2(:),hlcParam.F3(:)),'CBFARPI:Gains','D1 requires equal xy gains.');
root=fileparts(mfilename('fullpath'));gd=fullfile(root,'GENERATED');
file=fullfile(gd,'CBF_ARPI_GENERATED_MANIFEST.mat');mexfile=fullfile(gd,['CBF_ARPI_GATE_MEX.',mexext]);
coeffFile=fullfile(gd,'CBF_ARPI_HLC_COEFFICIENTS.m');
d1File=fullfile(gd,['CBF_ARPI_D1_MEX.',mexext]);stopFile=fullfile(gd,['CBF_ARPI_STOP3D_MEX.',mexext]);
% Source/binary changes: rebuild code before flight. Numerical parameters
% are handled separately by RUNTIME_BANK (identity keyed synthesis).
if ~CBF_ARPI_GENERATED_CURRENT(root)
 assert(autoGenerateCode,'CBFARPI:NotGenerated','Run generate_CBF_REAL_ADAPTIVE_RPI first.');
 generate_CBF_REAL_ADAPTIVE_RPI(pythonExecutable);
end
assert(CBF_ARPI_GENERATED_CURRENT(root),'CBFARPI:StaleGenerated','Generated files do not match current source.');
manifest=load(file);
% A Python executable change need not rebuild parameter-independent MEX.
assert((ischar(pythonExecutable)&&isrow(pythonExecutable))||(isstring(pythonExecutable)&&isscalar(pythonExecutable)),'CBFARPI:Python','Specify a Python executable.');
manifest.pythonCommand=char(pythonExecutable);
assert(~isempty(strtrim(manifest.pythonCommand))&&~any(ismember(manifest.pythonCommand,[char(34),char(10),char(13)])),'CBFARPI:Python','Invalid Python executable.');
addpath(gd,'-begin');rehash;
assert(strcmpi(strrep(which('CBF_ARPI_GATE_MEX'),'\','/'),strrep(mexfile,'\','/'))&&strcmpi(strrep(which('CBF_ARPI_HLC_COEFFICIENTS'),'\','/'),strrep(coeffFile,'\','/')), ...
 'CBFARPI:PathShadow','Generated MEX or coefficients shadowed.');
assert(strcmpi(strrep(which('CBF_ARPI_D1_MEX'),'\','/'),strrep(d1File,'\','/')),'CBFARPI:D1Path','Native D1 MEX shadowed.');
% Run even on a numerical-bank cache hit. No obstacle or route knowledge.
assert(strcmpi(strrep(which('CBF_ARPI_STOP3D_MEX'),'\','/'),strrep(stopFile,'\','/')),'CBFARPI:StopPath','Native stop MEX shadowed.');
CBF_ARPI_D1_PREFLIGHT(design,raw(6),hlcParam);
CBF_ARPI_STOP3D_PREFLIGHT();
CBF_ARPI_NATIVE_PREFLIGHT(gd);
CBF_ARPI_RUNTIME_PREFLIGHT(gd);
q=CBF_ARPI_RUNTIME_BANK(root,design,settings,hlcParam,manifest);
CBF_ARPI_SCREEN_PREFLIGHT(q.banks);
if useNativeInputSelection
 for k=1:numel(q.banks)
  q.banks{k}.nativeInputBank=CBF_ARPI_PACK_INPUT_BANK(q.banks{k});
  q.banks{k}.runtimeKernel=useConsolidatedRuntimeKernel;
 end
end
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
 'explicitPassageGuide',explicitPassageGuide,'localEscapeEnabled',localEscapeEnabled,'escapeOptions',escapeOptions,'stateSource',stateSource,'massSource',massSource,'massError',initialMassErrorBound,'minTicks',ceil(minimumAdmissionSeconds/cfg.dt), ...
 'F1',hlcParam.F1,'F2',hlcParam.F2,'F4',hlcParam.F4);
cfg.arpi.localFamily=[];
if settings.localTransfer
 CBF_ARPI_LOCAL_PREFLIGHT();cfg.arpi.localFamily=CBF_ARPI_LOCAL_FAMILY(q.banks);
end
% Warm actual numerical call paths on synthetic disposable data, not the flight.
warmMass=raw(6);
if strcmp(massSource,'SIM_TRUTH')
 qp=agent.plant.param(:);warmMass=qp(20);cfg.arpi.massError=0;
end
cfg.arpi.warmup=CBF_ARPI_RUNTIME_WARMUP(cfg.arpi,warmMass);
cfg.arpiSession=[];cfg.arpiBase=[];cfg.arpiIssued=[];cfg.arpiPrevious=[];
% Original state projection, same as legacy mode 8, installed once.
CBF_ARPI_INSTALL_STATE_PROJECTION(agent);
if trueMassVariable&&simulateTrueMassVariation
 CBF_ARPI_INSTALL_SIM_MASS_PROFILE(agent,settings,simMassAmplitudeKg,simMassPeriodSeconds);
end
fprintf('[ARPI Init] massSource=%s stateSource=%s\\n',massSource,stateSource);
fprintf('[ARPI Init] runtimeKernel=%d (SIM qualification only)\n',useConsolidatedRuntimeKernel&&useNativeInputSelection);
fprintf('[ARPI Init] trueMassVariable=%d / simMassVariation=%d / nativeInput=%d / nativeGuidance=%d\n',trueMassVariable,trueMassVariable&&simulateTrueMassVariation,useNativeInputSelection,useNativeTrajectoryGuidance);
fprintf('[CBF ADAPTIVE RPI] mode 9 %s / %d audited groups / sensor %.3g m / mass rate %.4g kg/s / conditional SIM only\n',cfg.name,numel(q.banks),design.sensorRadius,settings.massRate);
end
